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
use embassy_time::{Duration, Instant};
use embedded_hal_async::i2c::I2c;
use imu_sensors::{AccSensitivity, AccUnits, AxisOrder, GyroSensitivity, GyroUnits, Imu, ImuError, ImuI2cBus, Lsm6ds};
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
    Init(#[defmt(Debug2Format)] ImuError),
    Read(#[defmt(Debug2Format)] ImuError),
}

pub struct Lsm<I2C: I2c> {
    driver: Lsm6ds<ImuI2cBus<I2C>>,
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

    async fn read(&mut self, time: Instant) -> Result<TimedSample<Self::Reading>, Self::Error> {
        // TODO: make it so that this returns an error if the sensor is not ready
        let result = self.driver.read_acc_gyro().await.map_err(|e| Error::Read(e))?;
        let raw_gyro: AngularVec3 = result.0.into();
        let raw_accel: Vec3 = result.1.into();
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
    pub async fn init(i2c: I2C, int_pin1: Input<'static>, int_pin2: Input<'static>) -> Result<Self, Error> {
        let imu_bus = ImuI2cBus::new(i2c);
        let mut driver = Lsm6ds::new(imu_bus, AxisOrder::XPOS_YPOS_ZPOS);

        // the library finds the closest greater-or-equal output data rate
        let target_output_data_rate_hz = 400;
        // this init function routes the DRDY to INT1 in pulsed mode
        let (acc_odr, gyro_odr) = driver
            .init(target_output_data_rate_hz, GyroSensitivity::Max, GyroUnits::Rps, AccSensitivity::Max, AccUnits::Mps2)
            .await.map_err(|e| Error::Init(e))?;
        // TODO: enable low-pass filter (unless it's being fed into the EKF)

        Ok(Self {
            driver,
            int1: int_pin1,
            int2: int_pin2,
        })
    }
}