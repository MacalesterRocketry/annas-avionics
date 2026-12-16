//! Sensor I/O stuff. Each chip has a file wrapping its driver, which provides a struct
//! with `init()` and `read()` methods that uses an I2c bus type. These structs are then
//! owned by the `Sensors` struct, and failed reads go through a debouncer that decides
//! when a chip is considered faulted.

#![allow(dead_code, unused_variables)]

pub mod adxl375;
pub mod bmp390;
pub mod health;
pub mod lsm6dsox;

use crate::config::G;
use crate::config::board::{I2cConfig, InterruptConfig};
use crate::sensors::health::{FaultDebouncer, SensorFault};
use crate::utils::errors::{Subsystem, SubsystemError, mark_init_complete, report_init_error};
use crate::utils::math::{AngularVec3, Vec3};
use crate::{I2C_BUS_CELL, Irqs};
use core::future::pending;
use defmt::info;
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_futures::select::{Either, select};
use embassy_rp::gpio::{Input, Pull};
use embassy_rp::i2c;
use embassy_sync::blocking_mutex::raw::RawMutex;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Instant, Timer};
use embedded_hal_async::i2c::I2c;

#[derive(Clone, Copy)]
pub struct TimedSample<T> {
    pub value: T,
    pub sampled_at: Instant,
    pub stale: bool, // TODO: try to make all sensors return an error if they have no new data, so this can be changed to mark if it's from the interrupt
}

/// Owns every sensor driver instance sharing the I²C bus, plus the debouncer
/// deciding when that chip's read failures amount to a fault.
///
/// A driver is `None` when it failed to initialize.
pub struct Sensors<I2C: I2c> {
    adxl: Option<adxl375::Adxl<I2C>>,
    adxl_health: FaultDebouncer, // TODO: Maybe integrate these health values into the actual sensor reading?
    lsm: Option<lsm6dsox::Lsm<I2C>>,
    lsm_health: FaultDebouncer,
    bmp: Option<bmp390::Bmp<I2C>>,
    bmp_health: FaultDebouncer,
}

/// A failure attributable to one chip, which carries the driver's own error so defmt can actually
/// log what went wrong.
#[derive(Debug, defmt::Format)]
pub enum SensorError {
    Adxl(adxl375::Error),
    Lsm(lsm6dsox::Error),
    Bmp(bmp390::Error),
}

impl SubsystemError for SensorError {
    fn subsystem(&self) -> Subsystem {
        Subsystem::SENSORS
    }
}

pub async fn init_adxl<M: RawMutex, BUS: I2c>(int1: Input<'static>, int2: Input<'static>, mutex: &'static Mutex<M, BUS>) -> Option<adxl375::Adxl<I2cDevice<'static, M, BUS>>> {
    let adxl_bus = I2cDevice::new(mutex);
    match adxl375::Adxl::init(adxl_bus, int1, int2).await {
        Ok(driver) => Some(driver),
        Err(e) => {
            report_init_error(SensorError::Adxl(e));
            health::mark_faulted(SensorFault::ADXL);
            None
        }
    }
}
pub async fn init_lsm<M: RawMutex, BUS: I2c>(int1: Input<'static>, int2: Input<'static>, mutex: &'static Mutex<M, BUS>) -> Option<lsm6dsox::Lsm<I2cDevice<'static, M, BUS>>> {
    let lsm_bus = I2cDevice::new(mutex);
    match lsm6dsox::Lsm::init(lsm_bus, int1, int2).await {
        Ok(driver) => Some(driver),
        Err(e) => {
            report_init_error(SensorError::Lsm(e));
            health::mark_faulted(SensorFault::LSM);
            None
        }
    }
}
pub async fn init_bmp<M: RawMutex, BUS: I2c>(int: Input<'static>, mutex: &'static Mutex<M, BUS>) -> Option<bmp390::Bmp<I2cDevice<'static, M, BUS>>> {
    let bmp_bus = I2cDevice::new(mutex);
    match bmp390::Bmp::init(bmp_bus, int).await {
        Ok(driver) => Some(driver),
        Err(e) => {
            report_init_error(SensorError::Bmp(e));
            health::mark_faulted(SensorFault::BMP);
            None
        }
    }
}

/// Attempt to initialize every sensor on the shared I²C bus. Errors are marked individually,
/// but the overall sensor system can still be used even if some chips aren't working.
pub async fn init_all<M: RawMutex, BUS: I2c>(interrupt_config: InterruptConfig, mutex: &'static Mutex<M, BUS>) -> Sensors<I2cDevice<'static, M, BUS>> {
    let adxl_int1 = Input::new(interrupt_config.adxl_int1, Pull::Down);
    let adxl_int2 = Input::new(interrupt_config.adxl_int2, Pull::Down);
    let lsm_int1 = Input::new(interrupt_config.lsm_int1, Pull::Down);
    let lsm_int2 = Input::new(interrupt_config.lsm_int2, Pull::Down);
    let bmp_int = Input::new(interrupt_config.bmp_int, Pull::Down);

    info!("initializing ADXL375");
    let adxl = init_adxl(adxl_int1, adxl_int2, mutex).await;
    info!("initializing LSM6DSOX");
    let lsm = init_lsm(lsm_int1, lsm_int2, mutex).await;
    info!("initializing BMP390");
    let bmp = init_bmp(bmp_int, mutex).await;

    if health::faults().is_empty() {
        mark_init_complete(Subsystem::SENSORS);
    }

    Sensors {
        adxl,
        adxl_health: FaultDebouncer::new(SensorFault::ADXL),
        lsm,
        lsm_health: FaultDebouncer::new(SensorFault::LSM),
        bmp,
        bmp_health: FaultDebouncer::new(SensorFault::BMP),
    }
}

pub trait Sensor {
    type Bus: I2c;
    type Reading;
    type Error;

    async fn wait_for_interrupt(&mut self) -> Result<Instant, Self::Error> where Self: Sized;
    /// Read the sensor, returning a bias-corrected reading in the body frame, generally in SI units.
    /// Returns `None` if the chip is not responding.
    async fn read(&mut self, time: Instant) -> Result<TimedSample<Self::Reading>, Self::Error> where Self: Sized;
    async fn read_on_interrupt(&mut self) -> Result<TimedSample<Self::Reading>, Self::Error> where Self: Sized {
        let time = self.wait_for_interrupt().await?;
        self.read(time).await
    }
    async fn read_on_interrupt_or(&mut self, deadline: Duration) -> Result<TimedSample<Self::Reading>, Self::Error> where Self: Sized {
        match select(
            self.wait_for_interrupt(),
            Timer::after(deadline),
        ).await {
            Either::First(time) => self.read(time.unwrap_or(Instant::now())).await,
            Either::Second(_) => {
                self.read(Instant::now()).await.map(|mut sample| {
                    sample.stale = true;
                    sample
                })
            }
        }
    }
    async fn sensor_loop(&mut self) -> !;
}

async fn run_sensor<S: Sensor>(sensor: Option<S>) -> ! {
    match sensor {
        None => pending().await,
        Some(mut sensor) => sensor.sensor_loop().await,
    }
}

// TODO: Rearrange this file and split things up between files; this is the most important function.
pub async fn sensor_loops(i2c_config: I2cConfig, interrupt_config: InterruptConfig) -> ! {
    info!("initializing I²C bus");
    let mut config = i2c::Config::default();
    config.frequency = 400_000;
    let i2c = i2c::I2c::new_async(i2c_config.bus, i2c_config.scl, i2c_config.sda, Irqs, config);
    info!("I²C bus initialized");

    info!("initializing sensors");
    // `init_all` handles sensor errors itself, and some missing sensors are
    // tolerable, so we don't need any error handling on this. Each sensor
    // consumer handles missing data instead.
    let i2c_mutex = I2C_BUS_CELL.init(Mutex::new(i2c));
    let sensors = init_all(interrupt_config, i2c_mutex).await;
    info!("sensors initialized");

    // This weird match is because join3 returns (!, !, !), while we need to return !. The match
    // handles each never individually and returns never, so the type checker accepts it.
    match embassy_futures::join::join3(
        run_sensor(sensors.adxl),
        run_sensor(sensors.lsm),
        run_sensor(sensors.bmp),
    ).await {}
}

pub trait AccelerometerReading {
    fn saturation_threshold_g(&self) -> f64;
    /// Return the body-frame linear acceleration (m/s²), bias-subtracted.
    fn accel(&self) -> Vec3;
    fn is_accel_saturated(&self) -> bool {
        self.accel().mag() >= (self.saturation_threshold_g() * 0.99 * G)
    }
}
pub trait GyroscopeReading {
    /// Return the body-frame angular rate (rad/s), bias-subtracted.
    fn gyro(&self) -> AngularVec3;
}
pub trait MagnetometerReading {
    /// Return the body-frame magnetic field (µT), bias-subtracted.
    fn mag(&self) -> Vec3;
}
pub trait TemperatureReading {
    /// Return the die temperature or outside temperature (°C).
    fn temperature(&self) -> f32;
}
pub trait PressureReading {
    /// Return the barometric pressure (Pa).
    fn pressure(&self) -> f32;
}
pub trait AltitudeReading {
    /// Return the barometric altitude (m).
    fn altitude(&self) -> f32;
}

pub(crate) fn transform_sensor_axes(raw: Vec3) -> Vec3 {
    Vec3 {
        x: -raw.x,
        y: -raw.z,
        z: -raw.y,
    }
}
