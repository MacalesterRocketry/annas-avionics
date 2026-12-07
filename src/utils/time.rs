use chrono::{DateTime, Utc};
use defmt::Format;
use embassy_time::Instant;
use postcard::experimental::max_size::MaxSize;
use postcard_schema::Schema;
use postcard_schema::schema::DataModelType;
use serde::{Deserialize, Deserializer, Serialize, Serializer};

#[derive(Clone, Copy, Debug, Format, PartialEq, Eq, PartialOrd, Ord)]
pub struct BootTime(pub Instant);

impl BootTime {
    pub fn now() -> Self {
        Self(Instant::now())
    }
}

impl Serialize for BootTime {
    fn serialize<S>(&self, s: S) -> Result<S::Ok, S::Error>
    where
        S: Serializer,
    {
        self.0.as_micros().serialize(s)
    }
}

impl<'de> Deserialize<'de> for BootTime {
    fn deserialize<D>(d: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        u64::deserialize(d).map(Instant::from_micros).map(BootTime)
    }
}

impl Schema for BootTime {
    const SCHEMA: &'static DataModelType = &DataModelType::U64;
}

impl MaxSize for BootTime {
    const POSTCARD_MAX_SIZE: usize = u64::POSTCARD_MAX_SIZE;
}

#[derive(Clone, Copy, Debug, Format, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize, Schema)]
pub struct WallTime(#[serde(with = "chrono::serde::ts_microseconds")] pub DateTime<Utc>);
impl MaxSize for WallTime {
    const POSTCARD_MAX_SIZE: usize = i64::POSTCARD_MAX_SIZE;
}
