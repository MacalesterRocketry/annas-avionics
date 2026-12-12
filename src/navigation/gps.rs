//! This module provides a driver for the u-blox MAX-M10S GPS/GNSS module, which is used to
//! obtain position, velocity, and time information.
//!
//! TODO: Note: This is untested. We don't have the GPS module yet.

#![allow(dead_code, unused_variables)]

use crate::Irqs;
use crate::config::board::GpsConfig;
use crate::utils::errors::{Subsystem, SubsystemError, mark_init_complete, report_runtime_error};
use crate::utils::time::{BootTime, WallTime};
use chrono::prelude::*;
use core::sync::atomic::{AtomicU32, Ordering};
use defmt::{Format, warn};
use embassy_rp::peripherals::PIO1;
use embassy_rp::pio;
use embassy_rp::pio_programs::uart::{PioUartRx, PioUartRxProgram, PioUartTx, PioUartTxProgram};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Timer};
use embedded_io_async::Write;
use postcard::experimental::max_size::MaxSize;
use postcard_schema::Schema;
use serde::{Deserialize, Serialize};
use ublox::cfg_msg::CfgMsgSinglePortBuilder;
use ublox::cfg_prt::{CfgPrtUartBuilder, UartMode, UartPortId};
use ublox::cfg_rate::{AlignmentToReferenceTime, CfgRateBuilder};
use ublox::nav_pvt::common::NavPvtFlags;
use ublox::nav_pvt::proto33::{NavPvt, NavPvtRef};
use ublox::packetref_proto33::PacketRef;
use ublox::{FixedBuffer, Parser, UbxPacket, UbxParserIter};

pub static GPS_STATE: Watch<CriticalSectionRawMutex, GpsState, 3> = Watch::new();

const GPS_BAUD: u32 = 115200;

// TODO: extract this PIO1 into a type alias
pub type GpsRx = PioUartRx<'static, PIO1, 0>;
pub type GpsTx = PioUartTx<'static, PIO1, 1>;

/// The raw bytes from the GPS module, which are read by `gps_rx_task` and put into the pipe for
/// `gps_loop` to consume. Set to `CriticalSectionRawMutex` because the writer (`gps_rx_task`) runs
/// on an interrupt executor that preempts the `gps_loop`'s thread executor on the same core.
static GPS_RX_PIPE: Pipe<CriticalSectionRawMutex, 1024> = Pipe::new();
/// Bytes `gps_rx_task` dropped because `GPS_RX_PIPE` was full. Reset by `gps_loop` when reported.
static GPS_RX_DROPPED: AtomicU32 = AtomicU32::new(0);

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Format, MaxSize, Schema)]
pub struct GpsState {
    pub packet_boottime: Option<BootTime>,
    pub packet_walltime: Option<WallTime>,
    pub last_fix_time: Option<BootTime>,
    pub has_fix: bool,
    pub latitude: Option<f64>,
    pub longitude: Option<f64>,
    pub altitude_sealevel: Option<f32>,
    pub vel_down: Option<f32>,
    pub vel_east: Option<f32>,
    pub vel_north: Option<f32>,
    pub satellites: Option<u8>,
}

impl GpsState {
    pub fn new() -> Self {
        Self {
            packet_boottime: None,
            packet_walltime: None,
            last_fix_time: None,
            has_fix: false,
            latitude: None,
            longitude: None,
            altitude_sealevel: None,
            vel_down: None,
            vel_east: None,
            vel_north: None,
            satellites: None,
        }
    }

    fn update(&mut self, nav_pvt: &NavPvtRef) {
        let now = BootTime::now();
        let has_fix = nav_pvt.flags().contains(NavPvtFlags::GPS_FIX_OK);
        *self = Self {
            packet_boottime: Some(now),
            packet_walltime: get_datetime(nav_pvt),
            has_fix,
            last_fix_time: if has_fix { Some(now) } else { self.last_fix_time },
            latitude: Some(nav_pvt.latitude()),
            longitude: Some(nav_pvt.longitude()),
            altitude_sealevel: Some(nav_pvt.height_msl() as f32),
            vel_down: Some(nav_pvt.vel_down() as f32),
            vel_east: Some(nav_pvt.vel_east() as f32),
            vel_north: Some(nav_pvt.vel_north() as f32),
            satellites: Some(nav_pvt.num_satellites()),
        };
        GPS_STATE.sender().send(*self);
    }

    fn process_packets<const N: usize>(&mut self, it: &mut UbxParserIter<FixedBuffer<N>>) {
        loop {
            match it.next() {
                Some(Ok(UbxPacket::Proto33(p))) => {
                    self.process_valid_packet(p);
                },
                Some(Err(e)) => {
                    report_runtime_error(GpsError::MalformedPacket(e));
                },
                None => {
                    // The internal buffer is now empty
                    break;
                },
            }
        }
    }

    fn process_valid_packet(&mut self, p: PacketRef) {
        if let PacketRef::NavPvt(nav_pvt) = p {
            // TODO: I'm not confident that every one of these packets
            //  will include all the data we need. How can I find if it
            //  does or not?
            self.update(&nav_pvt);
        }
    }
}

/// sets up the PIO UART and initializes the GPS module to the new baud rate
pub async fn init_gps_uart(mut gps_config: GpsConfig) -> (GpsRx, GpsTx) {
    // make an initial temporary UART to update the baud rate
    {
        let temp_tx_pio = gps_config.pio.reborrow();
        let temp_tx_pin = gps_config.tx.reborrow();

        let pio::Pio { common: mut temp_common, sm1: temp_sm1, .. } = pio::Pio::new(temp_tx_pio, Irqs);
        let temp_tx_program = PioUartTxProgram::new(&mut temp_common);
        let mut temp_tx = PioUartTx::new(9600, &mut temp_common, temp_sm1, temp_tx_pin, &temp_tx_program);

        init_gps_module(&mut temp_tx).await;
    }

    // re-initialize the UART at the new baud rate
    let pio::Pio { mut common, sm0, sm1, .. } = pio::Pio::new(gps_config.pio, Irqs);

    let rx_program = PioUartRxProgram::new(&mut common);
    let tx_program = PioUartTxProgram::new(&mut common);
    let rx = PioUartRx::new(GPS_BAUD, &mut common, sm0, gps_config.rx, &rx_program);
    let tx = PioUartTx::new(GPS_BAUD, &mut common, sm1, gps_config.tx, &tx_program);
    (rx, tx)
}

/// Drains the PIO RX FIFO into `GPS_RX_PIPE`. The FIFO only holds 8 bytes, so this runs on a
/// high-priority interrupt executor where blocking work on the thread executor can't starve it.
/// It does nothing else, to keep the time spent at that priority minimal.
#[embassy_executor::task]
pub async fn gps_rx_task(mut rx: GpsRx) -> ! {
    loop {
        let byte = rx.read_u8().await;
        // Never wait on the consumer at this priority. A dropped byte only corrupts one UBX frame,
        // which the parser's checksum rejects.
        if GPS_RX_PIPE.try_write(&[byte]).is_err() {
            GPS_RX_DROPPED.fetch_add(1, Ordering::Relaxed);
        }
    }
}

pub async fn gps_loop(mut tx: impl Write) {
    configure_gps(&mut tx).await;

    // this buffer size only affects how much the parser gets at any one time, since the parser
    // has its own buffer for partial packets
    let mut rx_buffer = [0u8; 256];
    let mut parser = Parser::<FixedBuffer<1024>, ublox::proto33::Proto33>::new_fixed();

    let mut state = GpsState::new();

    mark_init_complete(Subsystem::GPS);
    loop {
        let bytes_read = GPS_RX_PIPE.read(&mut rx_buffer).await;
        // TODO: handle if there have been no successful packets after maybe 5 seconds since startup
        let mut it = parser.consume_ubx(&rx_buffer[..bytes_read]);
        state.process_packets(&mut it);

        let dropped = GPS_RX_DROPPED.swap(0, Ordering::Relaxed);
        if dropped > 0 {
            report_runtime_error(GpsError::GpsRxPipeFull(dropped));
        }
    }
}

#[derive(Debug)]
pub enum GpsError {
    GpsRxPipeFull(u32),
    MalformedPacket(ublox::ParserError),
}

impl Format for GpsError {
    fn format(&self, f: defmt::Formatter) {
        use ublox::ParserError as E;
        match self {
            GpsError::GpsRxPipeFull(n) => defmt::write!(f, "GPS RX pipe full: dropped {} bytes", n),
            GpsError::MalformedPacket(e) => match e {
                E::InvalidChecksum { expect, got } =>
                    defmt::write!(f, "malformed packet: checksum expected {=u16:#x}, got {=u16:#x}", expect, got),
                E::InvalidField { packet, field } =>
                    defmt::write!(f, "malformed packet: invalid field {} of {}", field, packet),
                E::InvalidPacketLen { packet, expect, got } =>
                    defmt::write!(f, "malformed packet: {} length expected {}, got {}", packet, expect, got),
                E::OutOfMemory { required_size } =>
                    defmt::write!(f, "malformed packet: parser buffer too small, need {}", required_size),
            },
        }
    }
}

impl SubsystemError for GpsError {
    fn subsystem(&self) -> Subsystem {
        Subsystem::GPS
    }
}

async fn configure_gps(tx: &mut impl Write) {
    // Set UBX-CFG-RATE to 100ms
    tx.write(
        &CfgRateBuilder {
            measure_rate_ms: 100, // measure every 100ms
            nav_rate: 1, // produce a navigation solution every 1 measurement
            time_ref: AlignmentToReferenceTime::Utc,
        }.into_packet_bytes()
    ).await.expect("Could not configure UBX-CFG-RATE");
    Timer::after(Duration::from_millis(50)).await;
    // Set UBX-CFG-MSG to enable NAV-PVT on UART1
    tx.write(
        &CfgMsgSinglePortBuilder::set_rate_for::<NavPvt>(1).into_packet_bytes()
    ).await.expect("Could not configure UBX-CFG-MSG for NAV-PVT");
    Timer::after(Duration::from_millis(50)).await;
}

async fn init_gps_module<'d>(tx: &mut impl Write) {
    // TODO: apparently CfgPrt is legacy, figure out if this supports it
    tx.write(
        &CfgPrtUartBuilder {
            portid: UartPortId::Uart1,
            reserved0: 0,
            tx_ready: 0,
            mode: UartMode::new(ublox::cfg_prt::DataBits::Eight, ublox::cfg_prt::Parity::None, ublox::cfg_prt::StopBits::One),
            baud_rate: GPS_BAUD,
            in_proto_mask: ublox::cfg_prt::InProtoMask::UBLOX,
            out_proto_mask: ublox::cfg_prt::OutProtoMask::UBLOX, // disable NMEA
            flags: 0,
            reserved5: 0,
        }.into_packet_bytes()
    ).await.expect("Could not configure UBX-CFG-PRT-UART");
    // Wait a bit for the module to initialize
    Timer::after(Duration::from_millis(200)).await;
}

fn get_datetime(nav_pvt: &NavPvtRef) -> Option<WallTime> {
    let date = NaiveDate::from_ymd_opt(
        nav_pvt.year() as i32,
        nav_pvt.month() as u32,
        nav_pvt.day() as u32
    )?;

    let time = date.and_hms_nano_opt(
        nav_pvt.hour() as u32,
        nav_pvt.min() as u32,
        nav_pvt.sec() as u32,
        nav_pvt.nanosec() as u32
    )?;

    Some(WallTime(time.and_utc()))
}
