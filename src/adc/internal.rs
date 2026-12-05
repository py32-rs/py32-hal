// The following code is modified from embassy-stm32
// https://github.com/embassy-rs/embassy/tree/main/embassy-stm32
// Special thanks to the Embassy Project and its contributors for their work!

//! Internal ADC channels.
//!
//! Each internal source is a zero-sized token implementing [`AdcChannel`] for the ADC instances
//! that have it connected, with the channel number of the source on that instance. The tokens are
//! obtained from the `enable_*` methods of [`Adc`], which switch the source on.

use super::{Adc, AdcChannel, Instance, InternalChannel, Resolution, SealedAdcChannel};
use crate::mode::Mode;
use crate::peripherals::ADC1;

/// Trait implemented by the internal channel tokens.
pub(crate) trait SpecialChannel {}

/// `T` can convert internal channel `C`, on hardware channel `CHANNEL`.
pub(crate) trait ConverterFor<C: SpecialChannel> {
    const CHANNEL: u8;
}

/// ADC instances that have the internal channel `C`.
#[allow(private_bounds)]
pub trait HasInternalChannel<C: SpecialChannel>: ConverterFor<C> {}
impl<C: SpecialChannel, T: ConverterFor<C>> HasInternalChannel<C> for T {}

impl<'d, C: SpecialChannel, T: Instance + ConverterFor<C>> AdcChannel<'d, T> for C {}
impl<C: SpecialChannel, T: Instance + ConverterFor<C>> SealedAdcChannel<T> for C {
    fn channel(&self) -> u8 {
        T::CHANNEL
    }
}

macro_rules! token {
    ($(#[$m:meta])* $name:ident) => {
        $(#[$m])*
        pub struct $name;
        impl SpecialChannel for $name {}
    };
}

token!(
    /// Internal voltage reference channel.
    VrefInt
);
token!(
    /// Internal temperature sensor channel.
    Temperature
);
impl<'d, T: Instance, M: Mode> Adc<'d, T, M> {
    /// Enable the internal voltage reference channel.
    pub fn enable_vrefint(&mut self) -> VrefInt
    where
        T: HasInternalChannel<VrefInt>,
    {
        self.enable_internal(InternalChannel::VrefInt);
        VrefInt
    }

    /// Enable the internal temperature sensor channel.
    ///
    /// The sensor needs a long sample time (see the datasheet for `ts_temp`).
    pub fn enable_temperature(&mut self) -> Temperature
    where
        T: HasInternalChannel<Temperature>,
    {
        self.enable_internal(InternalChannel::Temperature);
        Temperature
    }
}

impl ConverterFor<VrefInt> for ADC1 {
    #[cfg(adc_v1)]
    const CHANNEL: u8 = 12;
    #[cfg(adc_v1b)]
    const CHANNEL: u8 = 9;
    #[cfg(adc_v2)]
    const CHANNEL: u8 = 17;
}

impl ConverterFor<Temperature> for ADC1 {
    #[cfg(adc_v1)]
    const CHANNEL: u8 = 11;
    #[cfg(adc_v1b)]
    const CHANNEL: u8 = 8;
    #[cfg(adc_v2)]
    const CHANNEL: u8 = 16;
}

/// Default ADC reference voltage in millivolts.
pub const VREF_DEFAULT_MV: u32 = 3300;

/// Convert a raw ADC sample acquired at `resolution` to millivolts using `vdda_mv`.
#[inline]
pub const fn raw_to_mv(sample: u32, resolution: Resolution, vdda_mv: u32) -> u32 {
    raw_count_to_mv(sample, resolution.max_count(), vdda_mv)
}

#[inline]
const fn raw_count_to_mv(sample: u32, max_count: u32, vdda_mv: u32) -> u32 {
    if max_count == 0 {
        return 0;
    }
    ((sample as u64 * vdda_mv as u64) / max_count as u64) as u32
}
