// The following code is modified from embassy-stm32
// https://github.com/embassy-rs/embassy/tree/main/embassy-stm32
// Special thanks to the Embassy Project and its contributors for their work!

use core::sync::atomic::Ordering;

use super::blocking_delay_us;
use super::{
    AdcRegs, Clock, Config, ConversionMode, InternalChannel, Resolution, State, WatchdogChannels,
};
use crate::pac::adc::Adc;
use crate::pac::adc::vals::{Awdsgl, Ckmode, Exten, Scandir};
use crate::time::Hertz;

#[cfg(adc_v1)]
const MAX_ADC_CLOCK: u32 = 16_000_000;
#[cfg(adc_v1b)]
const MAX_ADC_CLOCK: u32 = 12_000_000;
#[cfg(adc_v1)]
const AUTO_ADC_CLOCK: u32 = MAX_ADC_CLOCK;
#[cfg(adc_v1b)]
const AUTO_ADC_CLOCK: u32 = 6_000_000;

fn mode_frequency(mode: Ckmode, pclk: Hertz) -> Hertz {
    let bits = mode.to_bits();
    let source = if bits & 8 == 0 {
        pclk
    } else {
        unsafe { crate::rcc::get_freqs() }
            .hsi
            .to_hertz()
            .expect("HSI clock is disabled")
    };
    source / (1u32 << (bits & 7))
}

impl AdcRegs for Adc {
    #[cfg(dma)]
    const MAX_SEQUENCE_LEN: usize = 12;

    fn init(self, kernel_clock: Hertz, config: &Config) {
        let mode = match config.clock {
            Clock::Auto => (0..=6)
                .map(Ckmode::from_bits)
                .find(|&mode| mode_frequency(mode, kernel_clock).0 <= AUTO_ADC_CLOCK)
                .unwrap(),
            Clock::Manual(mode) => mode,
        };
        assert!(
            mode_frequency(mode, kernel_clock).0 <= MAX_ADC_CLOCK,
            "ADC clock is too fast"
        );

        // Software calibration uses PCLK with no division and must run with ADEN clear.
        self.cfgr2().modify(|w| w.set_ckmode(Ckmode::PCLK));
        #[cfg(dma)]
        self.cfgr1().modify(|w| w.set_dmaen(false));
        self.cr().modify(|w| w.set_adcal(true));
        while self.cr().read().adcal() {}
        // Keep ADEN clear for four ADC clocks after calibration.
        blocking_delay_us(4_000_000u32.div_ceil(kernel_clock.0));

        self.cfgr2().modify(|w| w.set_ckmode(mode));
        if let Some(resolution) = config.resolution {
            self.set_resolution(resolution);
        }
    }

    fn clock(self, kernel_clock: Hertz) -> Hertz {
        mode_frequency(self.cfgr2().read().ckmode(), kernel_clock)
    }

    fn power_down(self) {
        #[cfg(adc_v1b)]
        self.disable();
        // On v1 ADEN is cleared by hardware when a conversion completes or is stopped.
    }

    fn enable(self) {
        // ADEN is asserted immediately before setting ADSTART.
    }

    fn set_resolution(self, res: Resolution) {
        #[cfg(adc_v1b)]
        self.disable();
        self.cfgr1().modify(|w| w.set_res(res.into()));
    }

    fn resolution(self) -> Resolution {
        self.cfgr1().read().res().into()
    }

    fn configure_sequence(
        self,
        mut sequence: impl ExactSizeIterator<Item = (u8, Self::SampleTime)>,
    ) {
        let (first, sample_time) = sequence.next().expect("ADC sequence cannot be empty");
        let mut mask = 1u32 << first;
        let mut previous = first;
        let mut ascending = true;
        let mut descending = true;

        for (channel, time) in sequence {
            assert!(
                time == sample_time,
                "this ADC uses one sample time for the whole sequence"
            );
            ascending &= previous < channel;
            descending &= previous > channel;
            previous = channel;
            mask |= 1u32 << channel;
        }

        assert!(
            ascending || descending,
            "ADC channels must be strictly ascending or descending"
        );
        #[cfg(adc_v1b)]
        self.disable();
        self.chselr().write(|w| w.0 = mask);
        self.smpr().modify(|w| w.set_smp(sample_time));
        self.cfgr1().modify(|w| {
            w.set_scandir(if ascending {
                Scandir::UPWARD
            } else {
                Scandir::BACKWARD
            });
        });
    }

    fn configure_dma(self, _mode: ConversionMode) {
        self.cfgr1().modify(|w| {
            w.set_discen(false);
            w.set_cont(false);
            w.set_exten(Exten::DISABLED);
            #[cfg(dma)]
            {
                use crate::pac::adc::vals::{Dmacfg, Ovrmod};

                w.set_dmaen(!matches!(_mode, ConversionMode::NoDma));
                let repeated = matches!(_mode, ConversionMode::Repeated(_));
                w.set_dmacfg(if repeated {
                    Dmacfg::CIRCULAR
                } else {
                    Dmacfg::ONESHOT
                });
                // Keep the most recent ADC result in overwrite mode.
                w.set_ovrmod(if repeated {
                    Ovrmod::OVERWRITTEN
                } else {
                    Ovrmod::PRESERVED
                });
                w.set_cont(matches!(_mode, ConversionMode::Repeated(None)));
                if let ConversionMode::Repeated(Some((trigger, edge))) = _mode {
                    w.set_extsel(trigger);
                    w.set_exten(Exten::from_bits(edge as u8));
                }
            }
        });
    }

    fn start(self, eoc_interrupt: bool) {
        self.isr().write(|w| {
            w.set_eoc(true);
            w.set_eoseq(true);
            w.set_eosmp(true);
            w.set_ovr(true);
        });

        // ADC_IER is writable only while ADSTART is clear.
        self.set_eoc_interrupt(eoc_interrupt);

        if !self.cr().read().aden() {
            self.cr().modify(|w| w.set_aden(true));
            // AN1011 requires more than eight ADC clocks from ADEN to ADSTART.
            let pclk = unsafe { crate::rcc::get_freqs() }.pclk1.to_hertz().unwrap();
            let adc_clock = self.clock(pclk);
            blocking_delay_us(9_000_000u32.div_ceil(adc_clock.0));
        }
        self.cr().modify(|w| w.set_adstart(true));
    }

    fn stop(self) {
        if self.cr().read().adstart() {
            self.cr().modify(|w| w.set_adstp(true));
            while self.cr().read().adstp() || self.cr().read().adstart() {}
        }
    }

    fn done(self) -> bool {
        self.isr().read().eoseq()
    }

    #[cfg(dma)]
    fn overrun(self) -> bool {
        self.isr().read().ovr()
    }

    fn data(self) -> *mut u16 {
        self.dr().as_ptr() as *mut u16
    }

    fn set_eoc_interrupt(self, enable: bool) {
        critical_section::with(|_| self.ier().modify(|w| w.set_eoseqie(enable)));
    }

    fn on_interrupt(self, state: &State) {
        let isr = self.isr().read();
        let ier = self.ier().read();

        if ier.eoseqie() && isr.eoseq() {
            self.set_eoc_interrupt(false);
            state.waker.wake();
        }
        if ier.awdie() && isr.awd() {
            if state.awd_monitoring.load(Ordering::Acquire) {
                // The continuous conversion must stop before AWDIE can be cleared.
                self.stop();
            }
            self.set_awd_interrupt(0, false);
            self.isr().write(|w| w.set_awd(true));
            state.awd_triggered.store(true, Ordering::Release);
            state.awd_waker.wake();
        }
    }

    fn enable_internal(self, channel: InternalChannel, enable: bool) {
        self.ccr().modify(|w| match channel {
            InternalChannel::VrefInt => w.set_vrefen(enable),
            InternalChannel::Temperature => w.set_tsen(enable),
        });
        if enable {
            blocking_delay_us(10);
        }
    }

    fn configure_awd(self, _index: usize, channels: WatchdogChannels, low: u32, high: u32) {
        let (channel, selection) = super::watchdog::selection(channels);
        #[cfg(adc_v1b)]
        assert!(
            !selection || channel != 0,
            "channel 0 cannot be watched individually"
        );
        // On F002B, AWDCH starts at physical channel 1, encoded as 0.
        #[cfg(py32f002b)]
        let channel = if selection { channel - 1 } else { channel };
        let (low, high) = super::watchdog::thresholds(self.resolution(), low, high);
        self.tr().write(|w| {
            w.set_lt(low);
            w.set_ht(high);
        });
        self.clear_awd_flag(0);
        self.cfgr1().modify(|w| {
            w.set_awdch(channel);
            w.set_awdsgl(match selection {
                true => Awdsgl::SINGLECHANNEL,
                false => Awdsgl::ALLCHANNELS,
            });
            w.set_awden(true);
        });
    }

    fn disable_awd(self, _index: usize) {
        self.cfgr1().modify(|w| w.set_awden(false));
    }

    fn set_awd_interrupt(self, _index: usize, enable: bool) {
        critical_section::with(|_| self.ier().modify(|w| w.set_awdie(enable)));
    }

    fn clear_awd_flag(self, _index: usize) -> bool {
        let triggered = self.isr().read().awd();
        if triggered {
            self.isr().write(|w| w.set_awd(true));
        }
        triggered
    }

    fn set_continuous(self, enable: bool) {
        self.cfgr1().modify(|w| w.set_cont(enable));
    }
}

#[cfg(adc_v1b)]
trait Disable {
    fn disable(self);
}

#[cfg(adc_v1b)]
impl Disable for Adc {
    fn disable(self) {
        if self.cr().read().aden() {
            self.cr().modify(|w| w.set_addis(true));
            while self.cr().read().aden() {}
        }
    }
}
