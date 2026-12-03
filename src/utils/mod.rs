use embassy_time::Duration;

pub(crate) mod errors;
pub(crate) mod flags;
pub mod math;
mod hardware_macro;
pub(crate) mod panic_handler;
pub(crate) mod time;

pub const fn duration_to_seconds(dt: Duration) -> f64 {
    dt.as_nanos() as f64 * 1e-9 // convert to seconds
}

pub fn unwrap_infallible<T>(result: Result<T, !>) -> T {
    match result {
        Ok(v) => v
    }
}