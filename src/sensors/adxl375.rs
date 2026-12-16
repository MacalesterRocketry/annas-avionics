//! ADXL375 is the high-G accelerometer; supports up to 200g
//! It's less precise and has larger fluctuations than the LSM6DSOX (the low-G accelerometer),
//! so it should only be used if that's already saturated.

use crate::config::{ADXL_BIAS, G};
use crate::sensors::health::SensorFault;
use crate::sensors::{AccelerometerReading, Sensor, SensorError, TimedSample, health, transform_sensor_axes};
use crate::utils::errors::report_runtime_error;
use crate::utils::math::Vec3;
use adxl3xx::asynch::{ Adxl375 as Adxl3xxDriver, AdxlBusI2c };
use embassy_rp::gpio::Input;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Duration, Instant};
use embedded_hal_async::i2c::I2c;
use serde::{Deserialize, Serialize};

pub static ADXL_LATEST: Watch<CriticalSectionRawMutex, TimedSample<AdxlReading>, 2> = Watch::new();

#[derive(Default, Debug, Clone, Copy, PartialEq, Serialize, Deserialize, defmt::Format)]
pub struct AdxlReading {
    /// Body-frame high-G acceleration (m/s²), bias-subtracted.
    pub accel: Vec3,
}

impl AccelerometerReading for AdxlReading {
    fn saturation_threshold_g(&self) -> f64 { 200.0 }
    fn accel(&self) -> Vec3 { self.accel }
}

#[derive(Debug, defmt::Format)]
pub enum Error {
    Init,
    Calibration,
    Read, // TODO: map this like what LSM does so we get more details
}

pub struct Adxl<I2C: I2c> {
    driver: Adxl3xxDriver<AdxlBusI2c<I2C>>,
    int1: Input<'static>,
    int2: Input<'static>,
}

impl<I2C: I2c> Sensor for Adxl<I2C> {
    type Bus = I2C;
    type Reading = AdxlReading;
    type Error = Error;

    async fn wait_for_interrupt(&mut self) -> Result<Instant, Self::Error>
        where
            Self: Sized,
    {
        self.int1.wait_for_high().await; // TODO: Decide if we want this.
        Ok(Instant::now())
    }

    /// Read the high-G accelerometer immediately (not waiting for a new value).
    /// Returns a bias-corrected value that's already been transformed to the correct orientation.
    /// Units of m/s².
    async fn read(&mut self, time: Instant) -> Result<TimedSample<Self::Reading>, Self::Error> {
        let raw: Vec3 = self.driver.read_axis().await.map_err(|_| Error::Read)?.into();
        // The sensor is mounted in a different orientation than we want, so we need to transform the axes.
        let transformed = transform_sensor_axes(raw * G);
        Ok(TimedSample {
            value: AdxlReading {
                accel: transformed - ADXL_BIAS,
            },
            sampled_at: time,
            stale: false,
        })
    }

    async fn sensor_loop(&mut self) -> ! {
        const MAX_DRDY_GAP: Duration = Duration::from_millis(5);

        // TODO: Add a validity flag so the control loop disarms itself
        loop {
            let data = self.read_on_interrupt_or(MAX_DRDY_GAP).await;
            match data {
                Ok(sample) => {
                    ADXL_LATEST.sender().send(sample);

                    if cfg!(feature = "log-adxl") {
                        defmt::info!("adxl: accel={}", sample.value.accel);
                    }

                    // TODO: Handle stale data; we don't actually know whether or not it's correct
                    //  maybe just check if it's different from the previous value somehow?
                }
                Err(e) => {
                    report_runtime_error(SensorError::Adxl(e));
                    health::mark_faulted(SensorFault::ADXL);
                }
            }
        }
    }
}

impl<I2C: I2c> Adxl<I2C> {
    pub(crate) async fn init(i2c: I2C, int_pin1: Input<'static>, int_pin2: Input<'static>) -> Result<Self, Error> where Self: Sized {
        let bus = AdxlBusI2c { i2c, addr: adxl3xx::reg::ADXL_ADDR };
        let mut driver = Adxl3xxDriver::new(bus).await.map_err(|_| Error::Init)?;

        driver.init_defaults().await.map_err(|_| Error::Init)?;
        // TODO: figure out if we want to auto calibrate on launchpad somehow
        // driver.calibrate_axis_offsets().await.map_err(|_| Error::Calibration)?;
        // TODO: set up DATA_READY interrupt

        Ok(Self {
            driver,
            int1: int_pin1,
            int2: int_pin2,
        })
    }
}