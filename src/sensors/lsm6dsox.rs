//! LSM6DSOX is the low-G accelerometer (up to 16 g) and gyroscope.

use crate::config::{G, LAUNCH_ACCEL_THRESHOLD_G, LSM_ACCEL_BIAS, LSM_GYRO_BIAS};
use crate::sensors::health::SensorFault;
use crate::sensors::{AccelerometerReading, GyroscopeReading, Sensor, SensorError, TimedSample, health, transform_sensor_axes};
use crate::utils::errors::report_runtime_error;
use crate::utils::math::{AngularVec3, Vec3};
use embassy_rp::gpio::Input;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::watch::Watch;
use embassy_time::{Delay, Duration, Instant};
use embedded_hal::i2c::I2c;
use lsm6dsox::*;
use serde::{Deserialize, Serialize};

#[derive(Default, Debug, Clone, Copy, PartialEq, Serialize, Deserialize, defmt::Format)]
pub struct LsmReading {
    /// Body-frame linear acceleration (m/s²), bias-subtracted.
    pub accel: Vec3,
    /// Body-frame angular rate (rad/s), bias-subtracted.
    pub gyro: AngularVec3,
}

pub static LSM_LATEST: Watch<CriticalSectionRawMutex, TimedSample<LsmReading>, 2> = Watch::new();
pub static LAUNCH_DETECTED: Signal<CriticalSectionRawMutex, bool> = Signal::new();

impl AccelerometerReading for LsmReading {
    fn saturation_threshold_g(&self) -> f64 { 16.0 }
    fn accel(&self) -> Vec3 { self.accel }
}
impl GyroscopeReading for LsmReading {
    fn gyro(&self) -> AngularVec3 {
        self.gyro
    }
}

#[derive(Debug, defmt::Format)]
pub enum Error {
    Init(LsmError),
    Read(LsmError),
}
#[derive(Debug, defmt::Format)]
pub enum LsmError {
    /// An error occured during a I2C write operation
    I2cWriteError,
    /// An error occured during a I2C read operation
    I2cReadError,
    /// Reset of the LSM6DSOX failed
    ResetFailed,
    /// No data was ready to be read
    NoDataReady,
    /// Invalid or unexpected data was read
    InvalidData,
    /// A parameter was incorrect
    InvalidInput,
    /// Operation or configuration not supported
    NotSupported,
}
type DriverError<I2C: I2c> = lsm6dsox::Error<I2C::Error>;

impl<E: embedded_hal::i2c::Error> From<&lsm6dsox::Error<E>> for LsmError {
    fn from(error: &lsm6dsox::Error<E>) -> Self {
        match error {
            lsm6dsox::Error::I2cWriteError(_) => LsmError::I2cWriteError,
            lsm6dsox::Error::I2cReadError(_) => LsmError::I2cReadError,
            lsm6dsox::Error::ResetFailed => LsmError::ResetFailed,
            lsm6dsox::Error::NoDataReady => LsmError::NoDataReady,
            lsm6dsox::Error::InvalidData => LsmError::InvalidData,
            lsm6dsox::Error::InvalidInput => LsmError::InvalidInput,
            lsm6dsox::Error::NotSupported => LsmError::NotSupported,
        }
    }
}
impl<E: embedded_hal::i2c::Error> From<lsm6dsox::Error<E>> for LsmError {
    fn from(err: lsm6dsox::Error<E>) -> Self { (&err).into() }
}

trait LsmResultExt<T> {
    fn init_err(self) -> Result<T, Error>;
    fn read_err(self) -> Result<T, Error>;
}

/// Blanket implementation for any Result that has an error convertable to LsmError
impl<T, E: Into<LsmError>> LsmResultExt<T> for Result<T, E> {
    fn init_err(self) -> Result<T, Error> {
        self.map_err(|e| Error::Init(e.into()))
    }
    fn read_err(self) -> Result<T, Error> {
        self.map_err(|e| Error::Read(e.into()))
    }
}

const ACCEL_SCALE: AccelerometerScale = AccelerometerScale::Accel16g;
const GYRO_SCALE: GyroscopeScale = GyroscopeScale::Dps2000;

/// Accelerometer sensitivity (g/LSB) from the datasheet. Not using the crate's
/// `AccelerometerScale::to_factor`, which gives 0.0006714 for 16 g instead of 0.000488.
const fn accel_g_per_lsb(scale: AccelerometerScale) -> f64 {
    match scale {
        AccelerometerScale::Accel2g => 0.000061,
        AccelerometerScale::Accel4g => 0.000122,
        AccelerometerScale::Accel8g => 0.000244,
        AccelerometerScale::Accel16g => 0.000488,
    }
}

/// Configure LSM to use DRDY interrupt for INT1 in pulsed mode, which means it sends a 75μs pulse
/// when new data is ready instead of being latched high. The library doesn't support this, so this
/// function does it manually.
fn route_pulsed_accel_drdy_to_int1<I2C: I2c>(driver: &mut Lsm6dsox<I2C, Delay>) -> Result<(), DriverError<I2C>> {
    // SAFETY: `register_access` is unsafe because raw writes can desync the driver's config
    // (ODR and full-scale). Neither register written here is tracked in it.
    let registers = unsafe { driver.register_access() };

    // makes the DRDY interrupt send 75μs pulse when new data is ready instead of being latched high
    const DATAREADY_PULSED: u8 = 1 << 7;
    registers.update_reg(PrimaryRegister::COUNTER_BDR_REG1, DATAREADY_PULSED, DATAREADY_PULSED)?;

    // Send accelerometer DRDY to INT1. Since the gyro is going at the same rate,
    // we can use this as a proxy for the gyroscope as well.
    const INT1_DRDY_XL: u8 = 1 << 0;
    registers.update_reg(PrimaryRegister::INT1_CTRL, INT1_DRDY_XL, INT1_DRDY_XL)
}

pub struct Lsm<I2C: I2c> {
    driver: Lsm6dsox<I2C, Delay>,
    int1: Input<'static>,
    int2: Input<'static>,
}

/// `STATUS_REG.XLDA`: a new accelerometer sample is available
const XLDA_MASK: u8 = 1 << 0;
/// `STATUS_REG.GDA`: a new gyroscope sample is available
const GDA_MASK: u8 = 1 << 1;

impl<I2C: I2c> Sensor for Lsm<I2C> {
    type Bus = I2C;
    type Reading = LsmReading;
    type Error = Error;

    async fn wait_for_interrupt(&mut self) -> Result<Instant, Self::Error> {
        // INT1 is in pulsed DRDY mode, so wait for the edge, not the level.
        self.int1.wait_for_rising_edge().await;
        Ok(Instant::now())
    }

    fn read(&mut self, time: Instant) -> Result<TimedSample<Self::Reading>, Self::Error> {
        // SAFETY: only reads here, which can't desync the driver's cached config
        let registers = unsafe { self.driver.register_access() };

        // make sure both the accelerometer and gyroscope have new data, since they should be
        // running at the same rate
        // TODO: consider skipping this if this is called from an interrupt, since we then know it's new
        let status = registers.read_reg(PrimaryRegister::STATUS_REG).read_err()?;
        if (status & XLDA_MASK) == 0 || (status & GDA_MASK) == 0 {
            return Err(Error::Read(LsmError::NoDataReady));
        }

        // The sensor stores the gyroscope x, y, z, then the accelerometer x, y, z, all in
        // little-endian i16s, so we can read them all at once for speed.
        let mut raw = [0u8; 12];
        registers.read_regs(PrimaryRegister::OUTX_L_G, &mut raw).read_err()?;
        let data = |i: usize| f64::from(i16::from_le_bytes([raw[2 * i], raw[2 * i + 1]]));

        let rad_per_lsb = f64::from(GYRO_SCALE.to_factor()).to_radians();
        let g_per_lsb = accel_g_per_lsb(ACCEL_SCALE) * G;
        let raw_gyro = AngularVec3 { pitch: data(0), yaw: data(1), roll: data(2) } * rad_per_lsb;
        let raw_accel = Vec3 { x: data(3), y: data(4), z: data(5) } * g_per_lsb;
        // The sensor is mounted in a different orientation than we want, so we need
        // to transform the axes.
        let gyro: AngularVec3 = transform_sensor_axes(raw_gyro.into()).into();
        let accel = transform_sensor_axes(raw_accel);

        Ok(TimedSample {
            value: LsmReading {
                accel: accel - LSM_ACCEL_BIAS,
                gyro: gyro - LSM_GYRO_BIAS,
            },
            sampled_at: time,
            stale: false,
        })
    }

    async fn sensor_loop(&mut self) -> ! {
        const MAX_DRDY_GAP: Duration = Duration::from_millis(3);

        // TODO: Add a validity flag so the control loop disarms itself
        loop {
            match self.read_on_interrupt_or(MAX_DRDY_GAP).await {
                Ok(sample) => {
                    // TODO: Use a ring buffer instead
                    // LSM sends launch detection because it has fewer fluctuations than ADXL
                    if sample.value.accel.mag() / G > LAUNCH_ACCEL_THRESHOLD_G {
                        LAUNCH_DETECTED.signal(true);
                        defmt::info!("LAUNCH DETECTED");
                    }
                    LSM_LATEST.sender().send(sample);

                    if cfg!(feature = "log-lsm-accel") {
                        defmt::info!("lsm: accel={}", sample.value.accel);
                    }
                    if cfg!(feature = "log-lsm-gyro") {
                        defmt::info!("lsm: gyro={}", sample.value.gyro);
                    }

                    // TODO: Handle stale data; we don't actually know whether or not it's correct
                    //  maybe just check if it's different from the previous value somehow?
                }
                Err(e) => {
                    report_runtime_error(SensorError::Lsm(e));
                    health::mark_faulted(SensorFault::LSM);
                }
            }
        }
    }
}

impl<I2C: I2c> Lsm<I2C> {
    pub fn init(i2c: I2C, int_pin1: Input<'static>, int_pin2: Input<'static>) -> Result<Self, Error> {
        let mut driver = Lsm6dsox::new(i2c, SlaveAddress::Low, Delay);

        driver.setup().init_err()?;
        driver.set_accel_sample_rate(DataRate::Freq416Hz).init_err()?; // TODO: tune based on loop speed
        driver.set_gyro_sample_rate(DataRate::Freq416Hz).init_err()?;
        driver.set_accel_scale(ACCEL_SCALE).init_err()?;
        driver.set_gyro_scale(GYRO_SCALE).init_err()?;
        // TODO: enable low-pass filter (unless it's being fed into the EKF)
        route_pulsed_accel_drdy_to_int1(&mut driver).init_err()?;
        Ok(Self {
            driver,
            int1: int_pin1,
            int2: int_pin2,
        })
    }

}