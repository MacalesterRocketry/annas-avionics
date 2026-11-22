//! LSM6DSOX is the low-G accelerometer (up to 16 g) and gyroscope.

use crate::config::{G, LAUNCH_ACCEL_THRESHOLD_G, LSM_ACCEL_BIAS, LSM_GYRO_BIAS};
use crate::sensors::{transform_sensor_axes, AccelerometerReading, GyroscopeReading, Sensor, SensorError, TemperatureReading, TimedSample, health};
use crate::utils::math::{AngularVec3, Vec3};
use accelerometer::Accelerometer;
use defmt::*;
use embassy_rp::gpio::Input;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_sync::watch::Watch;
use embassy_time::{Delay, Duration, Instant};
use embedded_hal::i2c::I2c;
use lsm6dsox::*;
use lsm6dsox::accelerometer::vector::F32x3;
use measurements::AngularVelocity;
use serde::{Deserialize, Serialize};
use crate::sensors::health::SensorFault;
use crate::utils::errors::report_runtime_error;
use byteorder::{ByteOrder, LittleEndian};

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

    // Accelerometer-specific errors from the `accelerometer` crate
    /// Error in the underlying communications bus (e.g. I2C, SPI)
    AccelBus,
    /// Device invalid or other hardware error
    AccelDevice,
    /// Device is in an invalid mode to complete the requested operation
    AccelMode,
    /// Invalid parameter
    AccelParam,
}
type DriverError<I2C: I2c> = lsm6dsox::Error<I2C::Error>;
type AccelError<I2C> = accelerometer::Error<DriverError<I2C>>;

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

impl<E: embedded_hal::i2c::Error> From<accelerometer::Error<lsm6dsox::Error<E>>> for LsmError {
    fn from(error: accelerometer::Error<lsm6dsox::Error<E>>) -> Self {
        if let Some(cause) = error.cause() {
            return cause.into();
        }

        // Fallback to the generic error kind
        match error.kind() {
            accelerometer::ErrorKind::Bus => LsmError::AccelBus,
            accelerometer::ErrorKind::Device => LsmError::AccelDevice,
            accelerometer::ErrorKind::Mode => LsmError::AccelMode,
            accelerometer::ErrorKind::Param => LsmError::AccelParam,
        }
    }
}

trait LsmResultExt<T> {
    fn init_err(self) -> Result<T, Error>;
    fn read_err(self) -> Result<T, Error>;
}

// Blanket implementation for any Result that has an error convertable to LsmError
impl<T, E: Into<LsmError>> LsmResultExt<T> for Result<T, E> {
    fn init_err(self) -> Result<T, Error> {
        self.map_err(|e| Error::Init(e.into()))
    }
    fn read_err(self) -> Result<T, Error> {
        self.map_err(|e| Error::Read(e.into()))
    }
}

pub struct Lsm<I2C: I2c> {
    driver: Lsm6dsox<I2C, Delay>,
    int1: Input<'static>,
    int2: Input<'static>,
}

impl<I2C: I2c> Sensor for Lsm<I2C> {
    type Bus = I2C;
    type Reading = LsmReading;
    type Error = Error;

    async fn wait_for_interrupt(&mut self) -> Result<(), Self::Error> {
        self.int1.wait_for_high().await;
        Ok(())
    }

    fn read(&mut self) -> Result<TimedSample<Self::Reading>, Self::Error> {
        // // First read the status register to determine if data is available,
        // // if so, read the six bytes of data and convert it.
        // let data_rdy = unsafe { self.driver.register_access().read_reg(PrimaryRegister::STATUS_REG)? };
        // let accel_rdy = (data_rdy & 0b0000_0001) != 0;
        // let gyro_rdy = (data_rdy & 0b0000_0010) != 0;
        //
        // let mut data_raw: [u8; 12] = [0; 12];
        // unsafe { self.driver.register_access().read_regs(PrimaryRegister::OUTX_L_G, &mut data_raw)? };
        //
        // let mut data: [f32; 3] = [0.0; 3];
        // let factor = 0.070;
        // for i in 0..3 {
        //     data[i] = LittleEndian::read_i16(&data_raw[i * 2..i * 2 + 2]) as f32 * factor;
        // }
        //
        // let g = AngularRate {
        //     x: AngularVelocity::from_hertz((data[0] / 360.0).into()),
        //     y: AngularVelocity::from_hertz((data[1] / 360.0).into()),
        //     z: AngularVelocity::from_hertz((data[2] / 360.0).into()),
        // };
        //
        //
        // let mut data: [f32; 3] = [0.0; 3];
        // let factor = 0.0006714;
        // // Now convert the raw i16 values to f32 engineering units
        // for i in 3..6 {
        //     data[i] = LittleEndian::read_i16(&data_raw[i * 2..i * 2 + 2]) as f32 * factor
        // }
        //
        // let a = F32x3::new(data[0], data[1], data[2]);










        let raw_accel: Vec3 = self.driver.accel_norm().read_err()?.into();
        // The sensor is mounted in a different orientation than we want, so we need to transform the axes.
        let transformed_accel = transform_sensor_axes(raw_accel * G);
        let gyro: AngularVec3 = self.driver.angular_rate().read_err()?.into();
        Ok(TimedSample {
            value: LsmReading {
                accel: transformed_accel - LSM_ACCEL_BIAS,
                gyro: gyro - LSM_GYRO_BIAS,
            },
            sampled_at: Instant::now(),
            stale: false,// !accel_rdy || !gyro_rdy,
        })
    }

    async fn sensor_loop(&mut self) -> ! {
        const MAX_DRDY_GAP: Duration = Duration::from_millis(3);

        // TODO: Add a validity flag so the control loop disarms itself
        loop {
            let data = self.read_on_interrupt_or(MAX_DRDY_GAP).await;
            let test = match data {
                Ok(sample) => {
                    // TODO: Use a ring buffer instead
                    // LSM sends launch detection because it has fewer fluctuations than ADXL
                    if sample.value.accel.mag() / G > LAUNCH_ACCEL_THRESHOLD_G {
                        LAUNCH_DETECTED.signal(true)
                    }
                    LSM_LATEST.sender().send(sample);
                    // TODO: Handle stale data; we don't actually know whether or not it's correct
                    //  maybe just check if it's different from the previous value somehow?
                }
                Err(e) => {
                    report_runtime_error(SensorError::Lsm(e));
                    health::mark_faulted(SensorFault::LSM);
                }
            };
        }
    }
}

impl<I2C: I2c> Lsm<I2C> {
    pub fn init(i2c: I2C, int_pin1: Input<'static>, int_pin2: Input<'static>) -> Result<Self, Error> {
        let mut driver = Lsm6dsox::new(i2c, SlaveAddress::Low, Delay);

        // TODO: set up DATA_READY interrupt
        driver.setup().init_err()?;
        driver.set_accel_sample_rate(DataRate::Freq416Hz).init_err()?; // TODO: tune based on loop speed
        driver.set_gyro_sample_rate(DataRate::Freq416Hz).init_err()?;
        driver.set_accel_scale(AccelerometerScale::Accel16g).init_err()?;
        driver.set_gyro_scale(GyroscopeScale::Dps2000).init_err()?;
        driver.enable_interrupts(true).init_err()?;
        // TODO: enable low-pass filter (unless it's being fed into the EKF)
        driver.map_interrupt(InterruptSource::EmbeddedFunctions, InterruptLine::INT1, true).init_err()?;
        if let Ok(reading) = driver.accel_norm() {
            info!("Acceleration: {:?}", Debug2Format(&reading));
        }
        Ok(Self {
            driver,
            int1: int_pin1,
            int2: int_pin2,
        })
    }

}