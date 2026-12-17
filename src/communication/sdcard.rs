use crate::config::board::SdConfig;
use crate::utils::errors::{Subsystem, mark_init_complete};
use crate::utils::errors::{SubsystemError, report_init_error, report_runtime_error};
use crate::utils::unwrap_infallible;
use chrono::{DateTime, Datelike, Timelike};
use core::fmt::Write;
use core::ops::ControlFlow;
use defmt::Format;
use embassy_futures::select::{Either, select};
use embassy_rp::gpio::{Level, Output};
use embassy_rp::peripherals::SPI0;
use embassy_rp::spi;
use embassy_rp::spi::{Blocking, Spi};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Delay, Duration, Instant, Timer};
use embedded_hal_bus::spi::ExclusiveDevice;
use embedded_sdmmc::Mode::ReadWriteCreate;
use embedded_sdmmc::{Directory, File, SdCard, SdCardError, TimeSource, Timestamp, VolumeManager};
use heapless::{String, Vec};
use postcard::ser_flavors::{Flavor, Slice};
use postcard::{BufferFull, SerializerError};
use postcard_cobs::{Cobs, FinalizeError, to_slice_cobs};
use postcard_schema::Schema;
use postcard_schema_table::schema_table_bytes;
use serde::{Deserialize, Serialize};

/// Everything that can go wrong in the SD card logging subsystem.
///
/// `embedded_sdmmc::Error` is not `Copy`, so neither is this.
#[derive(Debug, Clone, Format)]
pub enum SdError {
    /// The card or its FAT filesystem reported an error.
    Fs(embedded_sdmmc::Error<SdCardError>),
    /// A `LogPacket` or the log file header could not be serialized or COBS-encoded into its
    /// scratch buffer.
    Serialize,
    /// Every log filename permitted by FAT 8.3 (`LOG0.BIN`..`LOG99999.BIN`) is
    /// taken, so there is nowhere left to write.
    LogDirFull,
    /// The SD card channel is full and cannot accept new log packets.
    LogChannelFull,
    /// The SD write buffer is full. This is fully a bug and should not ever happen.
    WriteBufferFull,
}

impl From<embedded_sdmmc::Error<SdCardError>> for SdError {
    fn from(err: embedded_sdmmc::Error<SdCardError>) -> Self {
        Self::Fs(err)
    }
}

impl<PushErr, FinErr> From<SerializerError<PushErr, FinErr>> for SdError {
    fn from(_: SerializerError<PushErr, FinErr>) -> Self {
        Self::Serialize
    }
}

impl From<BufferFull> for SdError {
    fn from(_: BufferFull) -> Self {
        Self::Serialize
    }
}

impl<PushErr, FinErr> From<FinalizeError<PushErr, FinErr>> for SdError {
    fn from(_: FinalizeError<PushErr, FinErr>) -> Self {
        Self::Serialize
    }
}

impl From<heapless::CapacityError> for SdError {
    fn from(_: heapless::CapacityError) -> Self {
        Self::WriteBufferFull
    }
}

impl SubsystemError for SdError {
    fn subsystem(&self) -> Subsystem {
        Subsystem::SD_CARD
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Format, Schema)]
pub enum LogEntry {
    GPS(crate::navigation::gps::GpsState),
    State(crate::state::FlightState),
    // Sensors(crate::sensors::SensorReadings),
    AHRS(crate::navigation::ahrs::AhrsState),
    Control(crate::state::ControlSetpoint),
    // TODO: Add some way to note PID, fin, and servo outputs (desired angular acceleration, desired deflection angle, and actual deflection angle).
    // Error(crate::utils::errors::SubsystemError)
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Format, Schema)]
pub struct LogPacket {
    pub timestamp_us: u64,
    pub entry: LogEntry,
}

pub fn log_packet(entry: LogEntry) {
    let packet = LogPacket {
        timestamp_us: Instant::now().as_micros(),
        entry,
    };
    match SD_LOGGING_CHANNEL.sender().try_send(packet) {
        Ok(_) => {}
        Err(_) => {
            SD_LOGGING_CHANNEL.sender().clear();
            // TODO: Maybe just clear the sensor values, not the system logs, and then clear the system logs if it's still full. System logs are more important.
            report_runtime_error(SdError::LogChannelFull); // TODO: Make sure this logs somehow to the SD.
        }
    }
    // TODO: Handle full channel. Maybe delete some packets? But should definitely mark that that's happened.
}

struct SDTimeSource {
    now: Instant,
    datetime: Option<DateTime<chrono::Utc>>,
}

impl TimeSource for SDTimeSource {
    fn get_timestamp(&self) -> Timestamp {
        // TODO: this is a placeholder
        let _test = self.now;
        match self.datetime {
            Some(datetime) =>
                Timestamp::from_calendar(
                    datetime.year() as u16,
                    datetime.month() as u8,
                    datetime.day() as u8,
                    datetime.hour() as u8,
                    datetime.minute() as u8,
                    datetime.second() as u8
                ).expect("Invalid date/time"),
            None => Timestamp::from_calendar(2026, 8, 29, 11, 08, 16).expect("Invalid date/time")
        }
    }
}

pub static SD_LOGGING_CHANNEL: Channel<CriticalSectionRawMutex, LogPacket, 256> = Channel::new();

const WRITE_BUFFER_SIZE: usize = 512;
pub async fn sd_logging_loop(sd_config: SdConfig) {
    let sd_receiver = SD_LOGGING_CHANNEL.receiver();

    let sd_card = init_sd_card(sd_config);
    let vol_mgr: RocketVolumeManager = VolumeManager::new(sd_card, SDTimeSource { now: Instant::now(), datetime: None });
    let file = match open_log_file(&vol_mgr) {
        Ok(file) => file,
        Err(e) => {
            // TODO: Do I need to unmount it or something here?
            report_init_error(e);
            return;
        }
    };

    let mut write_buffer = Vec::<u8, WRITE_BUFFER_SIZE>::new();

    if let Err(e) = write_file_header(&file) {
        report_init_error(e);
        return;
    }

    mark_init_complete(Subsystem::SD_CARD);

    let mut last_flush = Instant::now();
    loop {
        match select(
            sd_receiver.receive(),
            Timer::at(last_flush + Duration::from_secs(5))
        ).await {
            Either::First(packet) => { // got a new packet to write
                write_packet(&file, &mut write_buffer, &packet);
            }
            Either::Second(_) => { // time to flush out the buffer to the SD
                last_flush = Instant::now();
                // write out any remaining data in the buffer
                if !write_buffer.is_empty() {
                    write_chunk(&file, &mut write_buffer);
                }
                if let Err(e) = file.flush() {
                    report_runtime_error(SdError::from(e));
                }
            }
        };
    }
}

fn write_file_header(file: &RocketFile) -> Result<(), SdError> {
    const MAGIC: &[u8] = b"RCKT";
    const LOG_FORMAT_VERSION: &[u8; 3] = &[0, 1, 0]; // major, minor, patch
    const SCHEMA_BYTES: &[u8] = &schema_table_bytes!(LogPacket);
    /// Everything inside the header's COBS frame, in order. The frame buffer is sized from this
    /// list, so adding a field here can't overflow it.
    const FRAME_FIELDS: &[&[u8]] = &[LOG_FORMAT_VERSION, SCHEMA_BYTES];
    const FRAME_MAX: usize = postcard_cobs::max_frame_len(total_len(FRAME_FIELDS));

    const fn total_len(fields: &[&[u8]]) -> usize {
        let mut total = 0;
        let mut i = 0;
        while i < fields.len() {
            total += fields[i].len();
            i += 1;
        }
        total
    }

    let frame_buffer = &mut [0u8; FRAME_MAX];
    let mut cobs = Cobs::try_new(Slice::new(frame_buffer))?;
    for field in FRAME_FIELDS {
        cobs.try_extend(field)?;
    }
    let frame = cobs.finalize()?;

    file.write(MAGIC)?;
    file.write(frame)?;
    Ok(())
}

fn write_packet(file: &RocketFile, write_buffer: &mut Vec<u8, WRITE_BUFFER_SIZE>, packet: &LogPacket) {
    // TODO: refactor to make async
    // TODO: when adding host tests, use verify::verify_all(&[some list of packets]) to make sure the schema is correct
    // TODO: add ability to close SD card

    // since this is const, it gets evaluated at compile time
    const PACKET_MAX: usize = match LogPacket::SCHEMA.max_size() {
        Some(n) => n,
        None => panic!("LogPacket has no bounded serialized size"),
    };
    // an extra u32 for the CRC, plus the COBS frame
    // const FRAME_MAX: usize = postcard_cobs::max_frame_len(PACKET_MAX + size_of::<u32>());
    // TODO: for now, I'm disabling CRCs because Postcard v2 doesn't yet support them.
    //  However, it apparently will soon: https://github.com/jamesmunns/postcard/issues/117
    const FRAME_MAX: usize = postcard_cobs::max_frame_len(PACKET_MAX);

    let packet_buffer = &mut [0u8; FRAME_MAX];
    // COBS permits reading the packets even if some are corrupted
    match to_slice_cobs(packet, packet_buffer) {
        Ok(serialized_packet) => {
            write_bytes(file, write_buffer, serialized_packet);
        }
        Err(e) => {
            report_runtime_error(SdError::from(e));
            // TODO: Should probably add some packet saying there was an error (though who knows if it can be logged)
        }
    }
}

/// Takes a slice of bytes and writes them to the provided buffer, flushing it to the provided file
/// when the buffer is full.
fn write_bytes(file: &RocketFile, write_buffer: &mut Vec<u8, WRITE_BUFFER_SIZE>, mut bytes_to_write: &[u8]) {
    while !bytes_to_write.is_empty() {
        let buffer_space_left = write_buffer.capacity() - write_buffer.len();
        let chunk_size = bytes_to_write.len().min(buffer_space_left); // how much can be written before either the buffer is full or the packet is finished

        write_buffer.extend_from_slice(&bytes_to_write[..chunk_size])
                    .unwrap_or_else(|e| report_runtime_error(SdError::from(e)));

        bytes_to_write = &bytes_to_write[chunk_size..]; // chop off the part that's been written to the buffer

        // If buffer is full, flush it and reset so we can log the rest of the packet
        if write_buffer.is_full() {
            // TODO: This doesn't write by blocks, since it's in a file. Figure out what's most efficient.
            // TODO: Should we write multiple blocks at once? Would require a small refactor.
            write_chunk(file, write_buffer);
        }
    }
}

fn write_chunk(file: &RocketFile, write_buffer: &mut Vec<u8, WRITE_BUFFER_SIZE>) {
    if let Err(e) = file.write(write_buffer) {
        report_runtime_error(SdError::from(e));
    }
    write_buffer.clear();
}

type RocketSdCard<'a> = SdCard<ExclusiveDevice<Spi<'a, SPI0, Blocking>, Output<'a>, Delay>, Delay>;
type RocketVolumeManager<'a> = VolumeManager<RocketSdCard<'a>, SDTimeSource>;
type RocketFile<'a, 'd> = File<'a, RocketSdCard<'d>, SDTimeSource, 4, 4, 1>;
fn open_log_file<'a, 'd>(vol_mgr: &'a RocketVolumeManager<'d>) -> Result<RocketFile<'a, 'd>, SdError> {
    let vol = vol_mgr.open_volume(embedded_sdmmc::VolumeIdx(0))?;
    let root_dir = vol.open_root_dir()?;

    let filename = choose_filename(&root_dir)?;

    // TODO: better handle if the file already exists somehow (maybe switch to using UUID or something)
    let file = root_dir.open_file_in_dir(
        filename.as_str(),
        ReadWriteCreate,
    )?;
    Ok(file)
}

fn init_sd_card<'d>(sd_config: SdConfig) -> RocketSdCard<'d> {
    let mut spi_config = spi::Config::default();
    spi_config.frequency = 50_000_000; // 50MHz
    // TODO: Needs to init a lot slower then move up. Look at SdCard docs.
    let spi = Spi::new_blocking(sd_config.spi, sd_config.sclk, sd_config.mosi, sd_config.miso, spi_config);
    let sd_cs = Output::new(sd_config.cs, Level::High);
    let spi_device = unwrap_infallible(ExclusiveDevice::new(spi, sd_cs, Delay));
    SdCard::new(spi_device, Delay)
}

fn choose_filename(root_dir: &Directory<RocketSdCard<'_>, SDTimeSource, 4, 4, 1>) -> Result<String<12>, SdError> {
    let mut highest_file_id: i32 = -1;

    root_dir.iterate_dir(|entry| {
        // 12 chars long; FAT stores 11 chars excluding the . for the extension
        let mut name_buf: String<12> = String::new();

        // Write the filename we're checking into the String buffer
        if write!(&mut name_buf, "{}", entry.name).is_ok() {

            // Capitalized because FAT is case-insensitive and stores everything as uppercase
            if name_buf.starts_with("LOG") && name_buf.ends_with(".BIN") {
                // Slice out the numeric portion (everything after "LOG" and before ".BIN")
                let number_slice = &name_buf[3..(name_buf.len() - 4)];

                if let Ok(val) = number_slice.parse::<i32>()
                    && val > highest_file_id {
                    highest_file_id = val;
                }
            }
        }
        ControlFlow::Continue(())
    })?;

    let next_file_id = (highest_file_id + 1) as u32;

    let mut filename: String<12> = String::new();
    write!(&mut filename, "LOG{}.BIN", next_file_id).map_err(|_| SdError::LogDirFull)?;
    Ok(filename)
}
