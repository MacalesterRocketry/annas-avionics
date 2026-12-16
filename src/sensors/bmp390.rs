//! BMP390 pressure, temperature, and altitude sensor

use crate::sensors::health::SensorFault;
use crate::sensors::{AltitudeReading, PressureReading, Sensor, SensorError, TemperatureReading, TimedSample, health};
use crate::utils::errors::report_runtime_error;
use bmp390::interfaces::{I2cInterface, Polling};
use bmp390::registers::*;
use bmp390::{Bmp390, ConfigurationBuilder};
use core::future::pending;
use embassy_rp::gpio::Input;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Delay, Duration, Instant};
use embedded_hal_async::i2c::I2c;
use serde::{Deserialize, Serialize};

pub static BMP_LATEST: Watch<CriticalSectionRawMutex, TimedSample<BmpReading>, 2> = Watch::new();

#[derive(Default, Debug, Clone, Copy, PartialEq, Serialize, Deserialize, defmt::Format)]
pub struct BmpReading {
    pub pressure: f32,    // Pa
    pub temperature: f32, // °C
    pub altitude: f32,    // m
}

impl PressureReading for BmpReading {
    fn pressure(&self) -> f32 {
        self.pressure
    }
}

impl AltitudeReading for BmpReading {
    fn altitude(&self) -> f32 {
        self.altitude
    }
}

impl TemperatureReading for BmpReading {
    fn temperature(&self) -> f32 {
        self.temperature
    }
}

#[derive(Debug, defmt::Format)]
pub enum Error {
    Init,
    Read,
}

pub struct Bmp<I2C: I2c> {
    driver: Bmp390<Polling<I2cInterface<I2C>, Delay>>,
}

impl<I2C: I2c> Sensor for Bmp<I2C> {
    type Bus = I2C;
    type Reading = BmpReading;
    type Error = Error;

    async fn wait_for_interrupt(&mut self) -> Result<Instant, Self::Error> where Self: Sized {
        pending().await
        // TODO: actually set up the interrupt
    }

    async fn read(&mut self, time: Instant) -> Result<TimedSample<Self::Reading>, Self::Error> {
        let measurement = self.driver.measure_async().await.map_err(|_| Error::Read)?; // TODO: handle error better
        // TODO: wait for interrupt
        Ok(TimedSample {
            value: BmpReading {
                // TODO: use uom throughout everything
                pressure: measurement.pressure.get::<uom::si::pressure::pascal>(),
                temperature: measurement.temperature.get::<uom::si::thermodynamic_temperature::degree_celsius>(),
                altitude: measurement.altitude.get::<uom::si::length::meter>(),
            },
            sampled_at: time,
            stale: false,
        })
    }

    async fn sensor_loop(&mut self) -> ! {
        const MAX_DRDY_GAP: Duration = Duration::from_millis(10);

        // TODO: Add a validity flag so the control loop disarms itself
        loop {
            let data = self.read_on_interrupt_or(MAX_DRDY_GAP).await;
            match data {
                Ok(sample) => {
                    BMP_LATEST.sender().send(sample);

                    if cfg!(feature = "log-bmp-pressure") {
                        defmt::info!("bmp: pressure={}", sample.value.pressure);
                    }
                    if cfg!(feature = "log-bmp-temperature") {
                        defmt::info!("bmp: temperature={}", sample.value.temperature);
                    }
                    if cfg!(feature = "log-bmp-altitude") {
                        defmt::info!("bmp: altitude={}", sample.value.altitude);
                    }

                    // TODO: Handle stale data; we don't actually know whether or not it's correct
                    //  maybe just check if it's different from the previous value somehow?
                }
                Err(e) => {
                    report_runtime_error(SensorError::Bmp(e));
                    health::mark_faulted(SensorFault::BMP);
                }
            }
        }
    }
}

impl<I2C: I2c> Bmp<I2C> {
    pub async fn init(i2c: I2C, int_pin: Input<'static>) -> Result<Self, Error>
        where
            Self: Sized
    {
        let interface = Polling {
            interface: I2cInterface {
                bus: i2c,
                address: bmp390::interfaces::Sdo::Up,
            },
            delay: Delay,
        };
        let mut driver = Bmp390::new(interface);

        // read event and interrupt status registers to clear any pending interrupts
        driver.event_async().await.map_err(|_| Error::Init)?;
        driver.device().int_status().read_async().await.map_err(|_| Error::Init)?;

        // configure
        let builder = ConfigurationBuilder::new()
            .output_data_rate(OutputDataRate::Hz100)
            .oversampling(OversamplingConfig {
                pressure: Oversampling::X2,
                temperature: Oversampling::X1,
            })
            .power_control(PowerControl {
                pressure_enabled: true,
                temperature_enabled: true,
                mode: PowerMode::Normal,
            });

        driver.configure_async(builder).await.map_err(|_| Error::Init)?; // TODO: Can this error be handled better?

        // check for errors after writing config
        let err_reg = driver.error_async().await.map_err(|_| Error::Init)?;
        if err_reg.configuration {
            return Err(Error::Init);
        }

        let measurement = driver.measure_async().await.map_err(|_| Error::Init)?; // TODO: Can this error be handled better?
        // sets the altitude so we're going from AGL, not MSL
        driver.set_reference_altitude(measurement.altitude);

        Ok(Self { driver })
    }
}