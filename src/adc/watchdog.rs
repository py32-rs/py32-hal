//! Analog watchdogs.

use core::future::poll_fn;
use core::marker::PhantomData;
use core::mem::DropGuard;
use core::sync::atomic::{Ordering, compiler_fence};
use core::task::Poll;

use super::{
    Adc, AdcChannel, AdcRegs, BorrowedChannel, ClockLease, ConversionMode, Instance, SampleTimeOf,
};
use crate::atomic::AtomicClear;
use crate::mode::{Async, Mode};

/// Select which of the hardware analog watchdogs to use.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum WatchdogIndex {
    /// First analog watchdog (AWD1), available on every ADC.
    ///
    /// Monitors [`WatchdogChannels::All`] or [`WatchdogChannels::Single`].
    Awd1,
    /// Second analog watchdog (AWD2).
    ///
    /// Monitors [`WatchdogChannels::Single`] or [`WatchdogChannels::Channels`].
    Awd2,
    /// Third analog watchdog (AWD3).
    ///
    /// Monitors [`WatchdogChannels::Single`] or [`WatchdogChannels::Channels`].
    Awd3,
}

impl WatchdogIndex {
    pub(crate) fn index(self) -> usize {
        match self {
            WatchdogIndex::Awd1 => 0,
            WatchdogIndex::Awd2 => 1,
            WatchdogIndex::Awd3 => 2,
        }
    }
}

/// Channel selection passed into [`Adc::enable_watchdog`].
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum WatchdogChannels {
    /// Monitor all channels in the regular sequence.
    ///
    /// Only valid with [`WatchdogIndex::Awd1`].
    All,
    /// Monitor a single specific channel.
    ///
    /// Valid for all watchdogs.
    Single(u8),
    /// Monitor a bitmask of channels (bit N = channel N).
    ///
    /// Only valid with [`WatchdogIndex::Awd2`] and [`WatchdogIndex::Awd3`].
    Channels(u32),
}

impl WatchdogChannels {
    /// Monitor `channel`.
    pub fn from_channel<'d, T>(channel: &impl AdcChannel<'d, T>) -> Self {
        Self::Single(channel.channel())
    }

    /// Also monitor `channel`.
    pub fn add_channel<'d, T>(self, channel: &impl AdcChannel<'d, T>) -> Self {
        WatchdogChannels::Channels(
            (match self {
                WatchdogChannels::All => panic!("cannot add channels to `All`"),
                WatchdogChannels::Single(ch) => 1 << ch,
                WatchdogChannels::Channels(ch) => ch,
            }) | 1 << channel.channel(),
        )
    }
}

/// A driver for an ADC analog watchdog.
///
/// Created by [`Adc::enable_watchdog`]. The guard can detect threshold crossings while another
/// ADC operation is running.
///
/// For self-contained single-pin monitoring that drives its own continuous conversion, use
/// [`Self::monitor`], which temporarily borrows the [`Adc`].
///
/// Dropping the guard disables the watchdog and its interrupt.
pub struct AnalogWatchdog<'d, T: Instance, M: Mode> {
    index: usize,
    _clock_lease: ClockLease<T::Regs>,
    _marker: PhantomData<(&'d mut T, M)>,
}

impl<'d, T: Instance, M: Mode> Adc<'d, T, M> {
    /// Enable an analog watchdog and return a guard.
    ///
    /// `watchdog` selects which of the hardware watchdogs to use. `channels` controls which ADC
    /// channels are monitored; see [`WatchdogChannels`] for which variants are valid for each
    /// watchdog. `low_threshold` and `high_threshold` are raw ADC counts in the **same space as
    /// the data register** for the currently configured resolution and oversampling. The
    /// watchdog fires when a sample falls **outside** `[low_threshold, high_threshold]`.
    ///
    ///
    /// Poll the flag while conversions run, or use [`AnalogWatchdog::monitor`]
    /// for self-contained single-pin monitoring.
    ///
    /// # Panics
    ///
    /// Panics if `low_threshold > high_threshold`, if the ADC does not have the requested
    /// watchdog, or if a channel selection variant is used that is not supported by the chosen
    /// watchdog.
    #[must_use]
    pub fn enable_watchdog(
        &mut self,
        watchdog: WatchdogIndex,
        channels: WatchdogChannels,
        low_threshold: u32,
        high_threshold: u32,
    ) -> AnalogWatchdog<'d, T, M> {
        assert!(
            low_threshold <= high_threshold,
            "low_threshold must be <= high_threshold"
        );
        let index = watchdog.index();
        assert!(index == 0, "this ADC has one analog watchdog");

        critical_section::with(|cs| {
            let active = T::state().watchdog_active.borrow(cs);
            assert!(!active.replace(true), "analog watchdog is already in use");
        });

        let watchdog = AnalogWatchdog {
            index,
            _clock_lease: self.clock_lease.share(),
            _marker: PhantomData,
        };
        T::state().awd_triggered.store(false, Ordering::Release);
        T::regs().configure_awd(index, channels, low_threshold, high_threshold);
        watchdog
    }
}

impl<T: Instance, M: Mode> AnalogWatchdog<'_, T, M> {
    /// Whether the watchdog has fired since the last call (or since it was enabled). Clears the
    /// flag.
    pub fn is_triggered(&mut self) -> bool {
        T::state().awd_triggered.clear() | T::regs().clear_awd_flag(self.index)
    }
}

impl<T: Instance> AnalogWatchdog<'_, T, Async> {
    /// Wait for the watchdog to trigger.
    ///
    /// This method assumes conversions are already being performed externally (for example by DMA
    /// or another task running concurrently). For typical single-pin monitoring driven entirely
    /// by the watchdog driver, prefer [`Self::monitor`].
    #[cfg(adc_v2)]
    pub async fn wait(&mut self) {
        self.start_awd();
        let _disarm = DropGuard::new((), |()| T::regs().set_awd_interrupt(self.index, false));

        poll_fn(|cx| {
            T::state().awd_waker.register(cx.waker());

            if T::state().awd_triggered.clear() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
    }

    /// Continuously convert `channel` and read the ADC when the analog watchdog triggers.
    ///
    /// Thresholds and watchdog channel selection are configured in [`Adc::enable_watchdog`]. When
    /// using [`WatchdogChannels::Single`], pass the same physical channel here.
    ///
    /// This method takes exclusive access to the [`Adc`] for the duration of the operation
    /// because it stops any in-progress conversion and starts its own.
    ///
    /// # Cancel safety
    ///
    /// Dropping this future stops the continuous conversion.
    pub async fn monitor<'a>(
        &mut self,
        _adc: &mut Adc<'_, T, Async>,
        channel: impl BorrowedChannel<'a, T>,
        sample_time: SampleTimeOf<T>,
    ) -> u16 {
        let channel = channel.reborrow_adc();
        let r = T::regs();

        r.stop();
        r.configure_sequence([(channel.get_hw_channel(), sample_time)].into_iter());
        r.enable();
        r.configure_dma(ConversionMode::NoDma);
        r.set_continuous(true);

        r.clear_awd_flag(self.index);
        T::state().awd_monitoring.store(true, Ordering::Release);
        self.start_awd();
        let _stop = DropGuard::new((), |()| {
            r.stop();
            r.set_awd_interrupt(self.index, false);
            r.set_continuous(false);
            T::state().awd_monitoring.store(false, Ordering::Release);
        });
        r.start(false);

        poll_fn(|cx| {
            T::state().awd_waker.register(cx.waker());
            compiler_fence(Ordering::SeqCst);

            if T::state().awd_triggered.clear() {
                Poll::Ready(unsafe { core::ptr::read_volatile(r.data()) })
            } else {
                Poll::Pending
            }
        })
        .await
    }

    fn start_awd(&mut self) {
        T::state().awd_triggered.store(false, Ordering::Release);
        T::regs().set_awd_interrupt(self.index, true);
    }
}

impl<T: Instance, M: Mode> Drop for AnalogWatchdog<'_, T, M> {
    fn drop(&mut self) {
        T::regs().set_awd_interrupt(self.index, false);
        T::regs().disable_awd(self.index);

        critical_section::with(|cs| T::state().watchdog_active.borrow(cs).set(false));
    }
}

pub(super) fn selection(channels: WatchdogChannels) -> (u8, bool) {
    match channels {
        WatchdogChannels::All => (0, false),
        WatchdogChannels::Single(channel) => {
            assert!(channel < 24, "invalid ADC channel");
            (channel, true)
        }
        WatchdogChannels::Channels(_) => panic!("this ADC can monitor one channel or all channels"),
    }
}

pub(super) fn thresholds(resolution: super::Resolution, low: u32, high: u32) -> (u16, u16) {
    assert!(
        high <= resolution.max_count(),
        "watchdog threshold exceeds ADC resolution"
    );
    // F002B and F030 compare unshifted counts, as does the ranked ADC.
    // The other bitmap ADCs specify left-aligned thresholds.
    let shift = if cfg!(any(adc_v2, py32f002b, py32f030)) {
        0
    } else {
        12 - resolution.bits()
    };
    ((low << shift) as u16, (high << shift) as u16)
}
