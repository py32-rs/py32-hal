// The following code is modified from embassy-stm32
// https://github.com/embassy-rs/embassy/tree/main/embassy-stm32
// Special thanks to the Embassy Project and its contributors for their work!

use core::sync::atomic::Ordering;

use super::blocking_delay_us;
use super::{
    AdcRegs, Clock, Config, ConversionMode, InternalChannel, Resolution, State, WatchdogChannels,
};
use crate::pac::RCC;
use crate::pac::adc::Adc;
use crate::pac::adc::regs::{Sqr1, Sqr2, Sqr3, Sr};
use crate::pac::adc::vals::{Awdsgl, Extsel};
use crate::pac::rcc::vals::Adcdiv;
use crate::time::Hertz;

const MAX_ADC_CLOCK: u32 = 16_000_000;
const F07X_ADC_LIMITS: bool = cfg!(any(py32f071, py32f072));

/// ADC clock divider from PCLK.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Prescaler {
    /// Divide by 2.
    Div2 = 0,
    /// Divide by 4.
    Div4 = 1,
    /// Divide by 6.
    Div6 = 2,
    /// Divide by 8.
    Div8 = 3,
}

impl Prescaler {
    fn auto(clock: Hertz) -> Self {
        [Self::Div2, Self::Div4, Self::Div6, Self::Div8]
            .into_iter()
            .find(|divider| clock.0 <= MAX_ADC_CLOCK * divider.divisor())
            .expect("PCLK is too fast for the ADC")
    }

    fn divisor(self) -> u32 {
        2 * (self as u32 + 1)
    }

    fn apply(self) {
        critical_section::with(|_| {
            RCC.cr()
                .modify(|w| w.set_adc_div(Adcdiv::from_bits(self as u8)))
        });
    }
}

impl AdcRegs for Adc {
    const MAX_SEQUENCE_LEN: usize = 16;

    fn init(self, kernel_clock: Hertz, config: &Config) {
        let divider = match config.clock {
            Clock::Auto => Prescaler::auto(kernel_clock),
            Clock::Async(divider) => divider,
        };
        assert!(
            kernel_clock.0 <= MAX_ADC_CLOCK * divider.divisor(),
            "ADC clock is too fast"
        );

        // AN1033: with SYSCLK at 8 MHz, calibration requires a divider other than /2.
        let sys = unsafe { crate::rcc::get_freqs() }.sys.to_hertz().unwrap();
        let calibration_divider =
            if F07X_ADC_LIMITS && sys.0 == 8_000_000 && divider == Prescaler::Div2 {
                Prescaler::Div4
            } else {
                divider
            };
        calibration_divider.apply();

        // Calibration requires at least two ADC clocks with ADON clear.
        let clock = self.clock(kernel_clock);
        blocking_delay_us(2_000_000u32.div_ceil(clock.0));
        self.cr2().modify(|w| w.set_cal(true));
        while self.cr2().read().cal() {}
        if calibration_divider != divider {
            divider.apply();
        }

        self.cr2().modify(|w| w.set_extsel(Extsel::SWSTART));
        if let Some(resolution) = config.resolution {
            self.set_resolution(resolution);
        }
        self.enable();
    }

    fn clock(self, kernel_clock: Hertz) -> Hertz {
        let divider = (u32::from(RCC.cr().read().adc_div().to_bits()) + 1) * 2;
        kernel_clock / divider
    }

    fn power_down(self) {
        self.cr2().modify(|w| w.set_adon(false));
        while self.cr2().read().adon() {}
    }

    fn enable(self) {
        if !self.cr2().read().adon() {
            self.cr2().modify(|w| w.set_adon(true));
            blocking_delay_us(20);
        }
    }

    fn set_resolution(self, res: Resolution) {
        self.power_down();
        critical_section::with(|_| self.cr1().modify(|w| w.set_res(res.into())));
    }

    fn resolution(self) -> Resolution {
        self.cr1().read().res().into()
    }

    fn configure_sequence(self, sequence: impl ExactSizeIterator<Item = (u8, Self::SampleTime)>) {
        let len = sequence.len();
        assert!(
            (1..=Self::MAX_SEQUENCE_LEN).contains(&len),
            "invalid ADC sequence length"
        );

        self.power_down();

        let mut sqr1 = Sqr1::default();
        let mut sqr2 = Sqr2::default();
        let mut sqr3 = Sqr3::default();
        let mut smpr1 = self.smpr1().read();
        let mut smpr2 = self.smpr2().read();
        let mut smpr3 = self.smpr3().read();

        sqr1.set_l((len - 1) as u8);
        let mut sample_times = [None; 24];
        for (i, (channel, sample_time)) in sequence.enumerate() {
            let channel_index = usize::from(channel);
            let previous = &mut sample_times[channel_index];
            assert!(
                previous.is_none_or(|time| time == sample_time),
                "a channel has only one sample time"
            );
            *previous = Some(sample_time);

            match i {
                0..=5 => sqr3.set_sq(i, channel),
                6..=11 => sqr2.set_sq(i - 6, channel),
                _ => sqr1.set_sq(i - 12, channel),
            }
        }
        if F07X_ADC_LIMITS {
            // AN1033: match the sampling time of the preceding channel for each sampled
            // internal channel. Channel 16 also shares its sampling time with channel 0.
            let requested = sample_times;
            for (channel, sample_time) in requested.iter().enumerate().skip(16) {
                if let Some(sample_time) = *sample_time {
                    set_shared_sample_time(&mut sample_times[channel - 1], sample_time);
                    if channel == 16 {
                        set_shared_sample_time(&mut sample_times[0], sample_time);
                    }
                }
            }
        }
        for (channel, sample_time) in sample_times.into_iter().enumerate() {
            if let Some(sample_time) = sample_time {
                match channel {
                    0..=9 => smpr3.set_smp(channel, sample_time),
                    10..=19 => smpr2.set_smp(channel - 10, sample_time),
                    _ => smpr1.set_smp(channel - 20, sample_time),
                }
            }
        }

        self.sqr1().write_value(sqr1);
        self.sqr2().write_value(sqr2);
        self.sqr3().write_value(sqr3);

        self.smpr1().write_value(smpr1);
        self.smpr2().write_value(smpr2);
        self.smpr3().write_value(smpr3);

        critical_section::with(|_| {
            self.cr1().modify(|w| {
                w.set_scan(len > 1);
                w.set_discen(false);
            })
        });
    }

    fn configure_dma(self, mode: ConversionMode) {
        if F07X_ADC_LIMITS && matches!(mode, ConversionMode::Repeated(Some((0..=5, _)))) {
            assert!(
                RCC.cr().read().adc_div() != Adcdiv::DIV8,
                "ADC timer triggers require an ADC divider other than /8"
            );
        }
        self.cr2().modify(|w| {
            w.set_exttrig(false);
            w.set_extsel(Extsel::SWSTART);
            w.set_dma(!matches!(mode, ConversionMode::NoDma));
            w.set_cont(matches!(mode, ConversionMode::Repeated(None)));
            if let ConversionMode::Repeated(Some((trigger, _))) = mode {
                w.set_extsel(Extsel::from_bits(trigger));
            }
        });
    }

    fn start(self, eoc_interrupt: bool) {
        self.enable();
        self.clear_flags(|w| {
            w.set_eoc(false);
            w.set_strt(false);
            w.set_ovr(false);
        });

        self.set_eoc_interrupt(eoc_interrupt);
        self.cr2().modify(|w| {
            w.set_exttrig(true);
            w.set_swstart(w.extsel() == Extsel::SWSTART);
        });
    }

    fn stop(self) {
        if !self.cr2().read().exttrig() {
            return;
        }

        self.cr2().modify(|w| w.set_exttrig(false));
        if self.cr2().read().adon() {
            critical_section::with(|_| self.cr1().modify(|w| w.set_adstp(true)));
            while self.cr1().read().adstp() {}
        }
    }

    fn done(self) -> bool {
        self.sr().read().eoc()
    }

    #[cfg(dma)]
    fn overrun(self) -> bool {
        self.sr().read().ovr()
    }

    fn data(self) -> *mut u16 {
        self.dr().as_ptr() as *mut u16
    }

    fn set_eoc_interrupt(self, enable: bool) {
        critical_section::with(|_| self.cr1().modify(|w| w.set_eocie(enable)));
    }

    fn on_interrupt(self, state: &State) {
        let sr = self.sr().read();
        let cr1 = self.cr1().read();

        if cr1.eocie() && sr.eoc() {
            self.set_eoc_interrupt(false);
            state.waker.wake();
        }
        if cr1.awdie() && sr.awd() {
            if state.awd_monitoring.load(Ordering::Acquire) {
                self.stop();
            }
            self.set_awd_interrupt(0, false);
            self.clear_flags(|w| w.set_awd(false));
            state.awd_triggered.store(true, Ordering::Release);
            state.awd_waker.wake();
        }
    }

    fn enable_internal(self, channel: InternalChannel, enable: bool) {
        // One switch enables both internal sources.
        self.cr2().modify(|w| w.set_tsvrefe(enable));
        if enable {
            let delay_us = match channel {
                InternalChannel::VrefInt if F07X_ADC_LIMITS => 15,
                InternalChannel::Temperature if F07X_ADC_LIMITS => 120,
                _ => 10,
            };
            blocking_delay_us(delay_us);
        }
    }

    fn configure_awd(self, _index: usize, channels: WatchdogChannels, low: u32, high: u32) {
        let (channel, selection) = super::watchdog::selection(channels);
        let (low, high) = super::watchdog::thresholds(self.resolution(), low, high);
        self.ltr().write(|w| w.set_lt(low));
        self.htr().write(|w| w.set_ht(high));
        self.clear_awd_flag(0);
        critical_section::with(|_| {
            self.cr1().modify(|w| {
                w.set_awdch(channel);
                w.set_awdsgl(match selection {
                    true => Awdsgl::SINGLECHANNEL,
                    false => Awdsgl::ALLCHANNELS,
                });
                w.set_awden(true);
            })
        });
    }

    fn disable_awd(self, _index: usize) {
        critical_section::with(|_| {
            self.cr1().modify(|w| {
                w.set_awden(false);
            })
        });
    }

    fn set_awd_interrupt(self, _index: usize, enable: bool) {
        critical_section::with(|_| self.cr1().modify(|w| w.set_awdie(enable)));
    }

    fn clear_awd_flag(self, _index: usize) -> bool {
        let triggered = self.sr().read().awd();
        if triggered {
            self.clear_flags(|w| w.set_awd(false));
        }
        triggered
    }

    fn set_continuous(self, enable: bool) {
        self.cr2().modify(|w| w.set_cont(enable));
    }
}

fn set_shared_sample_time(sample: &mut Option<super::SampleTime>, time: super::SampleTime) {
    assert!(
        sample.is_none_or(|previous| previous == time),
        "these ADC channels must use the same sample time"
    );
    *sample = Some(time);
}

trait Status {
    fn clear_flags(self, clear: impl FnOnce(&mut Sr));
}

impl Status for Adc {
    fn clear_flags(self, clear: impl FnOnce(&mut Sr)) {
        // SR flags are cleared by writing zero to the selected bits.
        self.sr().write(|w| {
            w.0 = 0x3f;
            clear(w);
        });
    }
}
