// The following code is modified from embassy-stm32
// https://github.com/embassy-rs/embassy/tree/main/embassy-stm32
// Special thanks to the Embassy Project and its contributors for their work!

use core::cell::Cell;

pub(crate) struct AlarmState {
    pub(crate) timestamp: Cell<u64>,
}

unsafe impl Send for AlarmState {}

impl AlarmState {
    pub(crate) const fn new() -> Self {
        Self {
            timestamp: Cell::new(u64::MAX),
        }
    }
}

#[path = "time_driver_tim.rs"]
mod driver;
pub(crate) use driver::*;
