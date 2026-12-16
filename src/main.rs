//! See README.md for most of the details. This file initializes both cores and runs a set of
//! async loops on each core, using the Embassy framework.

#![no_std]
#![no_main]

extern crate uom;

use crate::communication::sdcard::sd_logging_loop;
use crate::config::board::{GpsConfig, ServoConfig};
use crate::config::board::{I2cConfig, IndicatorsConfig, InterruptConfig, PeripheralConfig, SdConfig};
use crate::control::control_loop;
use crate::navigation::ahrs::ahrs_loop;
use crate::navigation::gps::{gps_loop, gps_rx_task, init_gps_uart};
use crate::sensors::sensor_loops;
use crate::state::{FlightState, state_machine_loop};
use crate::utils::errors::{Subsystem, mark_init_complete};
use communication::indication::indicator_loop;
use core::cell::RefCell;
use core::future::pending;
use defmt_rtt as _;
use embassy_executor::{Executor, InterruptExecutor, SpawnError, SpawnToken, Spawner};
use embassy_rp::gpio::Input;
use embassy_rp::i2c;
use embassy_rp::interrupt;
use embassy_rp::interrupt::{InterruptExt, Priority};
use embassy_rp::multicore::{Stack, spawn_core1};
use embassy_rp::peripherals::{DMA_CH0, I2C0, PIO0, PIO1};
use embassy_rp::{bind_interrupts, dma, pio};
use embassy_sync::mutex::Mutex;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex};
use embassy_sync::watch::Watch;
use static_cell::StaticCell;

mod config;
mod navigation;
mod communication;
mod sensors;
pub mod control;
pub mod utils;
pub mod state;

// 8 KiB of stack for core 1. Lives in SCRATCH_X (see memory.x) so it doesn't
// share cache lines with the AHRS data on core 0. If a panic-probe trace shows
// core 1 stack overflow, bump this — there's 4 KiB of headroom in SCRATCH_X
// minus the linker-reserved bits.
#[unsafe(link_section = ".core1_stack")]
static mut CORE1_STACK: Stack<4096> = Stack::new();

// Bind the interrupt handler with the peripheral
bind_interrupts!(struct Irqs {
    PIO0_IRQ_0 => pio::InterruptHandler<PIO0>; // PIO for NeoPixels
    DMA_IRQ_0 => dma::InterruptHandler<DMA_CH0>; // DMA for NeoPixels
    PIO1_IRQ_0 => pio::InterruptHandler<PIO1>; // PIO UART for GPS
    I2C0_IRQ => i2c::InterruptHandler<I2C0>; // I2C for sensors
}); // TODO: Extract these types to config.rs
// TODO: Add interrupt handlers for the sensors

static EXECUTOR0: StaticCell<Executor> = StaticCell::new();
static EXECUTOR1: StaticCell<Executor> = StaticCell::new();
/// High-priority executor on core 1 for work that the thread executor's blocking code
/// must not starve. Currently just draining the GPS PIO UART.
static EXECUTOR1_HIGH: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn SWI_IRQ_0() {
    // SAFETY: Supposed to be called only by the interrupt handler (which this is) and only
    //  after start() has been called on the interrupt (this interrupt handler isn't enabled
    //  until after the executor is started).
    unsafe { EXECUTOR1_HIGH.on_interrupt() }
}

pub static FLIGHT_STATE: Watch<CriticalSectionRawMutex, FlightState, 5> = Watch::new();

// TODO: Move this I2C0 out into a type variable
pub static I2C_BUS_CELL: StaticCell<Mutex<NoopRawMutex, i2c::I2c<I2C0, i2c::Async>>> = StaticCell::new();

#[embassy_executor::main]
async fn main(_spawner: Spawner) -> ! {
    let p = embassy_rp::init(Default::default());
    let hw = take_hardware!(p);

    // spawn core 1 (the secondary core with the slow stuff)
    // This needs to run first because core 0 is the one starting it, and if we start the main
    // task on core 0 first, it will be busy and won't ever start core 1.
    spawn_core1(
        p.CORE1,
        // Needs to be unsafe because we're manually defining a chunk of memory to be the stack
        unsafe { &mut *core::ptr::addr_of_mut!(CORE1_STACK) },
        move || {
            spawn_core(
                EXECUTOR1.init(Executor::new()),
                core1_main(hw.sd, hw.gps, hw.indicators, hw.peripherals),
            )
        },
    );

    // spawn core 0 (the main core with everything fast)
    spawn_core(
        EXECUTOR0.init(Executor::new()),
        core0_main(hw.i2c, hw.interrupts, hw.servos),
    );
}

fn spawn_core(
    executor: &'static mut Executor,
    core: Result<SpawnToken<impl Sized>, SpawnError>,
) -> ! {
    executor.run(|spawner| spawner.spawn(expect_spawned(core)));
}

/// Unwraps a task's spawn token. Spawning only fails if the task's pool is exhausted, which for
/// these once-at-boot tasks means a programming error, so there's no recovering.
fn expect_spawned<S>(token: Result<SpawnToken<S>, SpawnError>) -> SpawnToken<S> {
    token.unwrap_or_else(|e| {
        defmt::error!("failed to spawn task: {:?}", e);
        defmt::panic!("task spawn failed");
    })
}

/// Core 0: everything fast and time-sensitive
#[embassy_executor::task]
async fn core0_main(
    i2c_config: I2cConfig,
    interrupt_config: InterruptConfig,
    servos_config: ServoConfig,
) {
    defmt::info!("core 0: avionics task starting");

    embassy_futures::join::join4(
        state_machine_loop(),
        control_loop(servos_config),
        sensor_loops(i2c_config, interrupt_config),
        ahrs_loop(),
    ).await;
    defmt::panic!("core 1 failed all loops"); // if somehow none of them run, we have no way to recover
}

/// Core 1: everything slow or where timing is unimportant
#[embassy_executor::task]
async fn core1_main(
    sd_config: SdConfig,
    gps_config: GpsConfig,
    indicators_config: IndicatorsConfig,
    peripheral_config: PeripheralConfig,
) {
    defmt::info!("core 1: I/O task starting");

    // NVIC (interrupt controller) state is per-core, so both the high-priority executor
    // and the PIO interrupt it depends on must both be set up from core 1 (the core we're
    // using it on). The priority must be set before start is called.
    interrupt::SWI_IRQ_0.set_priority(Priority::P1);
    let high_priority = EXECUTOR1_HIGH.start(interrupt::SWI_IRQ_0);
    // The high-priority executor is currently only used for the GPS UART, but it can also
    // be used for other peripherals in the future.
    let (gps_rx, gps_tx) = init_gps_uart(gps_config).await;
    high_priority.spawn(expect_spawned(gps_rx_task(gps_rx)));

    embassy_futures::join::join4(
        indicator_loop(indicators_config),
        sd_logging_loop(sd_config),
        gps_loop(gps_tx),
        supervisor_loop(peripheral_config),
    ).await;
    // not panicking here because these aren't quite as vital
}

// TODO: Move this function to a separate file after deciding if we actually want it
async fn supervisor_loop(peripheral_config: PeripheralConfig) -> ! {
    defmt::info!("initializing GPIO");
    let mut eject_button = Input::new(peripheral_config.eject_button, embassy_rp::gpio::Pull::Up);
    defmt::info!("GPIO initialized");

    mark_init_complete(Subsystem::SUPERVISOR);

    // TODO: make a loop here
    //  Should handle eject button, battery monitoring, SD card full, etc.
    pending().await
}