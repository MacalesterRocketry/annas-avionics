//! BMP390 pressure, temperature, and altitude sensor

use core::future::pending;
use bmp390::{Bmp390, ConfigurationBuilder};
use bmp390::interfaces::{I2cInterface, Polling};
use bmp390::registers::*;
use defmt::{error, info, Debug2Format};
use crate::sensors::{health, AltitudeReading, PressureReading, Sensor, SensorError, SensorResult, TemperatureReading, TimedSample};
use embassy_rp::gpio::Input;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::watch::Watch;
use embassy_time::{Delay, Duration, Instant};
use embedded_hal::i2c::I2c;
use serde::{Deserialize, Serialize};
use crate::sensors::health::SensorFault;
use crate::utils::errors::report_runtime_error;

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

    async fn wait_for_interrupt(&mut self) -> Result<(), Self::Error> where Self: Sized {
        pending().await
        // TODO: actually set up the interrupt
    }

    fn read(&mut self) -> Result<TimedSample<Self::Reading>, Self::Error> {
        let measurement = self.driver.measure().map_err(|_| Error::Read)?; // TODO: handle error better
        // TODO: wait for interrupt
        Ok(TimedSample {
            value: BmpReading {
                // TODO: use uom throughout everything
                pressure: measurement.pressure.get::<uom::si::pressure::pascal>(),
                temperature: measurement.temperature.get::<uom::si::thermodynamic_temperature::degree_celsius>(),
                altitude: measurement.altitude.get::<uom::si::length::meter>(),
            },
            sampled_at: Instant::now(),
            stale: false,
        })
    }

    async fn sensor_loop(&mut self) -> ! {
        const MAX_DRDY_GAP: Duration = Duration::from_millis(20);

        // TODO: Add a validity flag so the control loop disarms itself
        loop {
            let data = self.read_on_interrupt_or(MAX_DRDY_GAP).await;
            match data {
                SensorResult::Ok(sample) => {
                    BMP_LATEST.sender().send(sample);
                }
                SensorResult::Stale(mut sample) => {
                    sample.stale = true;
                    BMP_LATEST.sender().send(sample);
                    // TODO: Handle stale data; we don't actually know for sure that it's not new
                }
                SensorResult::Err(e) => {
                    report_runtime_error(SensorError::Bmp(e));
                    health::mark_faulted(SensorFault::BMP);
                }
            }
        }
    }
}

impl<I2C: I2c> Bmp<I2C> {
    pub fn init(i2c: I2C, int_pin: Input<'static>) -> Result<Self, Error>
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
        driver.device().event().read().map_err(|_| Error::Init)?;
        driver.device().int_status().read().map_err(|_| Error::Init)?;

        // configure
        let builder = ConfigurationBuilder::new()
            .iir_filter(FilterCoefficient::Coefficient3)
            .output_data_rate(OutputDataRate::Hz100)
            .oversampling(OversamplingConfig {
                pressure: Oversampling::X8,
                temperature: Oversampling::X4,
            })
            .power_control(PowerControl {
                pressure_enabled: false,//true,
                temperature_enabled: false,//true,
                mode: PowerMode::Normal,
            });

        driver.configure(builder).map_err(|_| Error::Init)?; // TODO: Can this error be handled better?

        // check for errors after writing config
        let err_reg = driver.device().err_reg().read().map_err(|_| Error::Init)?;
        if err_reg.conf_err() {
            return Err(Error::Init);
        }

        let result = driver.execute(Command::SoftReset).map_err(|_| Error::Init)?;

        info!("Soft reset: {:?}", result);

        let measurement = driver.measure().map_err(|_| Error::Init)?; // TODO: Can this error be handled better?
        // sets the altitude so we're going from AGL, not MSL
        driver.set_reference_altitude(measurement.altitude);

        Ok(Self { driver })
    }
}