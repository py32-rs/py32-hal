//! Analog to Digital Converter (ADC).

// Adapted from embassy-stm32.
// https://github.com/embassy-rs/embassy/tree/153b9b2c/embassy-stm32/src/adc

#![macro_use]

#[cfg(dma)]
mod configured_sequence;

mod internal;
#[cfg(dma)]
mod ringbuffered;
#[cfg(any(adc_v1, adc_v1b))]
mod v1;
#[cfg(adc_v2)]
mod v2;
mod watchdog;

use core::cell::Cell;
use core::marker::PhantomData;
use core::sync::atomic::AtomicBool;

use core::mem::DropGuard;
use embassy_sync::waitqueue::AtomicWaker;

#[cfg(dma)]
pub use configured_sequence::ConfiguredSequence;

pub use internal::*;
#[cfg(dma)]
pub use ringbuffered::{OverrunError, RingBufferedAdc};
pub use watchdog::{AnalogWatchdog, WatchdogChannels, WatchdogIndex};

use crate::interrupt::typelevel::Interrupt;
use crate::mode::{Async, Blocking, Mode};
pub use crate::pac::adc::vals;
pub use crate::pac::adc::vals::SampleTime;
use crate::time::Hertz;
use crate::{Peri, interrupt, peripherals, rcc};

#[cfg(dma)]
dma_trait!(RxDma, Instance);

/// Only the resolutions of this chip's ADCs exist.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Resolution {
    /// 6-bit.
    Bits6,
    /// 8-bit.
    Bits8,
    /// 10-bit.
    Bits10,
    /// 12-bit.
    Bits12,
}

impl Resolution {
    /// Number of bits.
    pub const fn bits(self) -> u8 {
        match self {
            Self::Bits6 => 6,
            Self::Bits8 => 8,
            Self::Bits10 => 10,
            Self::Bits12 => 12,
        }
    }

    /// The maximum reading at this resolution, `2**bits - 1`.
    pub const fn max_count(self) -> u32 {
        (1 << self.bits()) - 1
    }
}

/// Get the maximum reading value for this resolution.
///
/// This is `2**n - 1`.
pub const fn resolution_to_max_count(res: Resolution) -> u32 {
    res.max_count()
}

impl From<Resolution> for vals::Res {
    fn from(resolution: Resolution) -> Self {
        match resolution {
            Resolution::Bits12 => Self::BITS12,
            Resolution::Bits10 => Self::BITS10,
            Resolution::Bits8 => Self::BITS8,
            Resolution::Bits6 => Self::BITS6,
        }
    }
}

impl From<vals::Res> for Resolution {
    fn from(resolution: vals::Res) -> Self {
        match resolution {
            vals::Res::BITS12 => Self::Bits12,
            vals::Res::BITS10 => Self::Bits10,
            vals::Res::BITS8 => Self::Bits8,
            vals::Res::BITS6 => Self::Bits6,
        }
    }
}

#[cfg(adc_v2)]
pub use v2::Prescaler;

#[cfg(any(adc_v1, adc_v1b))]
pub use vals::Ckmode;

/// ADC clock selection.
#[derive(Copy, Clone, PartialEq, Eq, Default)]
pub enum Clock {
    /// Use the peripheral clock with a divider chosen for the ADC clock limit.
    /// On F002B the divider also allows operation at the lowest supported supply voltage.
    #[default]
    Auto,
    /// Select the ADC clock source and divider. Check the datasheet for the maximum
    /// ADC clock at the reference and supply voltages in use.
    #[cfg(any(adc_v1, adc_v1b))]
    Manual(Ckmode),
    /// Select the ADC clock divider in RCC.
    #[cfg(adc_v2)]
    Async(Prescaler),
}

/// ADC configuration.
#[derive(Copy, Clone, Default)]
#[non_exhaustive]
pub struct Config {
    /// Conversion resolution. The hardware default is 12 bits.
    pub resolution: Option<Resolution>,
    /// ADC clock selection.
    pub clock: Clock,
}

/// External ADC trigger edge.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Exten {
    /// Select the software trigger.
    Disabled = 0,
    /// Trigger on a rising edge.
    RisingEdge = 1,
    /// Trigger on a falling edge.
    #[cfg(any(adc_v1, adc_v1b))]
    FallingEdge = 2,
    /// Trigger on either edge.
    #[cfg(any(adc_v1, adc_v1b))]
    BothEdges = 3,
}

/// External trigger source for regular conversions.
#[derive(Copy, Clone)]
#[repr(u8)]
#[cfg(dma)]
pub enum RegularTrigger {
    /// TIM1 trigger output.
    #[cfg(any(adc_v1, adc_v1b))]
    Tim1Trgo = 0,
    /// TIM1 capture/compare channel 4.
    #[cfg(any(adc_v1, adc_v1b))]
    Tim1Ch4 = 1,
    /// TIM2 trigger output.
    #[cfg(all(adc_v1, py32f031, peri_tim2))]
    Tim2Trgo = 2,
    /// TIM3 trigger output.
    #[cfg(all(adc_v1, not(py32f031), peri_tim3))]
    Tim3Trgo = 3,
    /// EXTI line 11 event.
    #[cfg(all(adc_v1, py32f031))]
    Exti11 = 7,
    /// TIM1 capture/compare channel 1.
    #[cfg(adc_v2)]
    Tim1Ch1 = 0,
    /// TIM1 capture/compare channel 2.
    #[cfg(adc_v2)]
    Tim1Ch2 = 1,
    /// TIM1 capture/compare channel 3.
    #[cfg(adc_v2)]
    Tim1Ch3 = 2,
    /// TIM2 capture/compare channel 2.
    #[cfg(all(adc_v2, peri_tim2))]
    Tim2Ch2 = 3,
    /// TIM3 trigger output.
    #[cfg(all(adc_v2, peri_tim3))]
    Tim3Trgo = 4,
    /// TIM15 trigger output.
    #[cfg(all(adc_v2, peri_tim15))]
    Tim15Trgo = 5,
    /// EXTI line 11 event.
    #[cfg(adc_v2)]
    Exti11 = 6,
}

/// External trigger for regular conversions.
#[cfg(dma)]
pub struct RegularAdcTrigger<T: Instance> {
    trigger: u8,
    edge: Exten,
    _marker: PhantomData<T>,
}

#[cfg(dma)]
impl<T: Instance> RegularAdcTrigger<T> {
    /// Build a trigger from a trigger source and an edge.
    pub fn from(trigger: RegularTrigger, edge: Exten) -> Self {
        assert!(
            edge != Exten::Disabled,
            "use None to select software triggering"
        );
        Self {
            trigger: trigger as u8,
            edge,
            _marker: PhantomData,
        }
    }
}

/// How the ADC and the DMA are configured for a set of conversions.
#[derive(Copy, Clone)]
pub(crate) enum ConversionMode {
    /// Software-started, no DMA, one sequence per start.
    NoDma,
    /// Software-started, DMA requests, one sequence per start.
    #[cfg(dma)]
    Singular,
    /// DMA requests, sequences repeat: continuously when there is no trigger, or once per trigger
    /// event.
    #[cfg(dma)]
    Repeated(Option<(u8, Exten)>),
}

// ----------------------------------------------------------------------------------------------
// Register abstraction implemented by each ADC generation

/// Interrupt state shared between the driver and the interrupt handler.
pub struct State {
    users: critical_section::Mutex<Cell<usize>>,
    pub(crate) watchdog_active: critical_section::Mutex<Cell<bool>>,
    pub(crate) waker: AtomicWaker,

    pub(crate) awd_waker: AtomicWaker,
    pub(crate) awd_triggered: AtomicBool,
    pub(crate) awd_monitoring: AtomicBool,
}

impl Default for State {
    fn default() -> Self {
        Self::new()
    }
}

impl State {
    /// Create a new state.
    pub const fn new() -> Self {
        Self {
            users: critical_section::Mutex::new(Cell::new(0)),
            watchdog_active: critical_section::Mutex::new(Cell::new(false)),
            waker: AtomicWaker::new(),

            awd_waker: AtomicWaker::new(),
            awd_triggered: AtomicBool::new(false),
            awd_monitoring: AtomicBool::new(false),
        }
    }
}

/// Which internal channel to switch on.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) enum InternalChannel {
    VrefInt,
    Temperature,
}

/// Register block of an ADC instance: the sample time type of the ADC.
pub trait BasicAdcRegs: Copy + 'static {
    /// The sample time selection of this ADC.
    type SampleTime: Copy;
}

/// ADC operations implemented by each PAC register block.
pub(crate) trait AdcRegs: BasicAdcRegs {
    /// Maximum number of conversions in a regular sequence.
    #[cfg(dma)]
    const MAX_SEQUENCE_LEN: usize;

    /// Power up, calibrate and enable the ADC, and apply the configuration.
    ///
    /// `kernel_clock` is the RCC clock feeding the ADC.
    fn init(self, kernel_clock: Hertz, config: &Config);
    /// The ADC clock after `init`.
    fn clock(self, kernel_clock: Hertz) -> Hertz;
    /// Stop conversions and fully power down the ADC.
    fn power_down(self);
    /// Enable the ADC if it is not already enabled.
    fn enable(self);

    fn set_resolution(self, res: Resolution);
    fn resolution(self) -> Resolution;

    /// Program a regular sequence. Must be called with conversions stopped. May
    /// disable the ADC if the hardware requires it; callers re-enable it with `enable`.
    fn configure_sequence(self, sequence: impl ExactSizeIterator<Item = (u8, Self::SampleTime)>);
    /// Configure DMA, continuous mode and the regular trigger.
    fn configure_dma(self, mode: ConversionMode);
    /// Clear old flags, set the completion interrupt and start regular conversions.
    fn start(self, eoc_interrupt: bool);
    /// Stop regular conversions while retaining the sequence configuration.
    fn stop(self);
    /// Whether the conversion started with `start` has completed.
    fn done(self) -> bool;
    /// Whether the ADC missed a DMA request.
    #[cfg(dma)]
    fn overrun(self) -> bool;
    /// The data register, read as `u16`.
    fn data(self) -> *mut u16;
    /// Enable or disable the end-of-conversion interrupt used by the async single read.
    fn set_eoc_interrupt(self, enable: bool);
    /// Interrupt handler body.
    fn on_interrupt(self, state: &State);

    /// Switch an internal channel on or off.
    fn enable_internal(self, channel: InternalChannel, enable: bool);

    /// Configure and enable analog watchdog `index` (0-based). The thresholds are in the
    /// same units as data register readings; the implementation scales them for the
    /// hardware comparison.
    fn configure_awd(self, index: usize, channels: WatchdogChannels, low: u32, high: u32);
    fn disable_awd(self, index: usize);
    fn set_awd_interrupt(self, index: usize, enable: bool);
    /// Read and clear the watchdog `index` flag.
    fn clear_awd_flag(self, index: usize) -> bool;
    /// Set continuous conversion mode (used by the watchdog monitor).
    fn set_continuous(self, enable: bool);
}

/// The register block type of an ADC instance.
#[allow(private_bounds)]
pub trait BasicInstance {
    /// Register block.
    type Regs: AdcRegs;
}

trait SealedInstance: BasicInstance {
    fn regs() -> Self::Regs;
    fn state() -> &'static State;
}

/// ADC instance.
#[allow(private_bounds)]
pub trait Instance:
    SealedInstance + BasicInstance + crate::PeripheralType + rcc::RccPeripheral
{
    /// Interrupt for this instance.
    type Interrupt: interrupt::typelevel::Interrupt;
}

/// Interrupt handler.
pub struct InterruptHandler<T: Instance> {
    _marker: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        T::regs().on_interrupt(T::state());
    }
}

pub(crate) trait SealedAdcChannel<T> {
    fn setup(&mut self) {}

    fn channel(&self) -> u8;
}

/// ADC channel.
#[allow(private_bounds)]
pub trait AdcChannel<'d, T>: SealedAdcChannel<T> + Sized {
    /// Type-erase the channel. The pin (if any) is configured for the ADC once, here.
    fn degrade_adc(mut self) -> BorrowedAdcChannel<'d, T> {
        self.setup();

        BorrowedAdcChannel {
            channel: self.channel(),
            _marker: PhantomData,
        }
    }

    /// Borrow the channel, type-erased. The pin (if any) is configured for the ADC.
    #[allow(unused_mut)]
    fn reborrow_adc<'a>(&'a mut self) -> BorrowedAdcChannel<'a, T> {
        self.setup();

        BorrowedAdcChannel {
            channel: self.channel(),
            _marker: PhantomData,
        }
    }
}

/// A type-erased borrowed channel for a given ADC instance.
pub struct BorrowedAdcChannel<'a, T> {
    channel: u8,
    _marker: PhantomData<&'a mut T>,
}

impl<'a, T: Instance> BorrowedAdcChannel<'a, T> {
    /// The hardware channel number.
    #[inline]
    pub fn get_hw_channel(&self) -> u8 {
        self.channel
    }
}

impl<'a, T: Instance> SealedAdcChannel<T> for BorrowedAdcChannel<'a, T> {
    fn channel(&self) -> u8 {
        self.channel
    }
}

impl<'a, T: Instance> AdcChannel<'a, T> for BorrowedAdcChannel<'a, T> {
    fn degrade_adc(self) -> BorrowedAdcChannel<'a, T> {
        self
    }

    #[inline]
    fn reborrow_adc<'b>(&'b mut self) -> BorrowedAdcChannel<'b, T> {
        Self { ..*self }
    }
}

trait SealedBorrowedChannel<'a, T> {
    fn reborrow_adc(self) -> BorrowedAdcChannel<'a, T>;
}

/// Anything that can be turned into a [`BorrowedAdcChannel`]: a `&mut` to a channel, or a
/// borrowed channel itself.
#[allow(private_bounds)]
pub trait BorrowedChannel<'a, T>: SealedBorrowedChannel<'a, T> {}
impl<'a, T, C: SealedBorrowedChannel<'a, T>> BorrowedChannel<'a, T> for C {}

impl<'a, 'd, T, C: AdcChannel<'d, T>> SealedBorrowedChannel<'a, T> for &'a mut C {
    #[inline]
    fn reborrow_adc(self) -> BorrowedAdcChannel<'a, T> {
        AdcChannel::reborrow_adc(self)
    }
}

impl<'a, T> SealedBorrowedChannel<'a, T> for BorrowedAdcChannel<'a, T> {
    fn reborrow_adc(self) -> BorrowedAdcChannel<'a, T> {
        self
    }
}

macro_rules! impl_adc_pin {
    ($inst:ident, $pin:ident, $ch:expr) => {
        impl<'d> crate::adc::AdcChannel<'d, peripherals::$inst>
            for crate::Peri<'d, crate::peripherals::$pin>
        {
        }
        impl crate::adc::SealedAdcChannel<peripherals::$inst>
            for crate::Peri<'_, crate::peripherals::$pin>
        {
            fn setup(&mut self) {
                <crate::peripherals::$pin as crate::gpio::SealedPin>::pin_number(self)
                    .set_as_analog();
            }

            fn channel(&self) -> u8 {
                $ch
            }
        }
    };
}

// DMA streams and watchdogs can keep the ADC clock alive.
struct ClockLease<R: AdcRegs> {
    regs: R,
    info: &'static rcc::RccInfo,
    state: &'static State,
}

impl<R: AdcRegs> ClockLease<R> {
    fn new<T: Instance<Regs = R>>() -> Self {
        let state = T::state();
        critical_section::with(|cs| {
            let users = state.users.borrow(cs);
            assert_eq!(users.get(), 0, "ADC is still in use");
            T::RCC_INFO.enable_and_reset_with_cs(cs);
            users.set(1);
        });
        Self {
            regs: T::regs(),
            info: &T::RCC_INFO,
            state,
        }
    }

    fn share(&self) -> Self {
        critical_section::with(|cs| {
            let users = self.state.users.borrow(cs);
            users.set(users.get() + 1);
        });
        Self {
            regs: self.regs,
            info: self.info,
            state: self.state,
        }
    }
}

impl<R: AdcRegs> Drop for ClockLease<R> {
    fn drop(&mut self) {
        critical_section::with(|cs| {
            let users = self.state.users.borrow(cs);
            let remaining = users.get() - 1;
            if remaining == 0 {
                self.regs.power_down();
                self.info.disable_with_cs(cs);
            }
            users.set(remaining);
        });
    }
}

/// Analog to Digital driver.
pub struct Adc<'d, T: Instance, M: Mode> {
    _adc: Peri<'d, T>,
    clock_lease: ClockLease<T::Regs>,
    _mode: PhantomData<M>,
}

/// Sample time type of an ADC instance.
pub type SampleTimeOf<T> = <<T as BasicInstance>::Regs as BasicAdcRegs>::SampleTime;

impl<'d, T: Instance> Adc<'d, T, Blocking> {
    /// Create a new ADC driver without an interrupt binding.
    ///
    /// DMA reads still work; the interrupt-driven single [`read`](Adc::read) and the
    /// asynchronous watchdog need [`Adc::new`].
    pub fn new_blocking(adc: Peri<'d, T>, config: Config) -> Self {
        Self::new_inner(adc, config)
    }
}

impl<'d, T: Instance> Adc<'d, T, Async> {
    /// Create a new ADC driver with its interrupt bound.
    pub fn new(
        adc: Peri<'d, T>,
        _irqs: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>> + 'd,
        config: Config,
    ) -> Self {
        let s = Self::new_inner(adc, config);
        T::Interrupt::unpend();
        unsafe { T::Interrupt::enable() };
        s
    }

    /// Read a channel once, waiting for the end-of-conversion interrupt.
    pub async fn read<'a>(
        &mut self,
        channel: impl BorrowedChannel<'a, T>,
        sample_time: SampleTimeOf<T>,
    ) -> u16 {
        use core::future::poll_fn;
        use core::sync::atomic::{Ordering, compiler_fence};
        use core::task::Poll;

        let channel = channel.reborrow_adc();

        let r = T::regs();
        r.stop();
        r.configure_sequence([(channel.channel(), sample_time)].into_iter());
        r.enable();
        r.configure_dma(ConversionMode::NoDma);
        let _stop = DropGuard::new((), |()| {
            r.stop();
            r.set_eoc_interrupt(false);
        });
        r.start(true);

        poll_fn(|cx| {
            T::state().waker.register(cx.waker());
            compiler_fence(Ordering::SeqCst);
            if r.done() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;

        unsafe { core::ptr::read_volatile(r.data()) }
    }
}

impl<'d, T: Instance, M: Mode> Adc<'d, T, M> {
    fn new_inner(adc: Peri<'d, T>, config: Config) -> Self {
        let clock_lease = ClockLease::new::<T>();
        let kernel_clock = T::frequency();
        T::regs().init(kernel_clock, &config);
        trace!("adc: clock {}", T::regs().clock(kernel_clock));
        Self {
            _adc: adc,
            clock_lease,
            _mode: PhantomData,
        }
    }

    /// The ADC clock frequency.
    pub fn clock(&self) -> Hertz {
        T::regs().clock(T::frequency())
    }

    /// Set the conversion resolution.
    pub fn set_resolution(&mut self, resolution: Resolution) {
        T::regs().stop();
        T::regs().set_resolution(resolution);
    }

    /// The currently configured resolution.
    pub fn resolution(&self) -> Resolution {
        T::regs().resolution()
    }

    /// Pick the shortest sample time that samples for at least `us` microseconds.
    pub fn sample_time_for_us(&self, us: u32) -> SampleTimeOf<T>
    where
        T::Regs: SampleTimes,
    {
        let clock = self.clock();
        let wanted_half_cycles = (u64::from(us) * 2 * u64::from(clock.0)).div_ceil(1_000_000);
        let wanted_half_cycles = u32::try_from(wanted_half_cycles).unwrap_or(u32::MAX);
        T::Regs::sample_time_for_half_cycles(wanted_half_cycles)
    }

    /// Read a channel once, busy-waiting for the conversion.
    pub fn blocking_read<'a>(
        &mut self,
        channel: impl BorrowedChannel<'a, T>,
        sample_time: SampleTimeOf<T>,
    ) -> u16 {
        let channel = channel.reborrow_adc();

        let r = T::regs();
        r.stop();
        r.configure_sequence([(channel.channel(), sample_time)].into_iter());
        r.enable();
        r.configure_dma(ConversionMode::NoDma);
        r.start(false);
        while !r.done() {}

        unsafe { core::ptr::read_volatile(r.data()) }
    }

    /// Read one or more ADC sequences into a DMA buffer.
    ///
    /// The buffer length must be a nonzero multiple of the sequence length.
    /// Pass no trigger to run the sequences back to back.
    #[cfg(dma)]
    #[inline]
    pub async fn read_sequence<'a, 'ch: 'a, D: RxDma<T>>(
        &mut self,
        rx_dma: Peri<'a, D>,
        irq: impl interrupt::typelevel::Binding<D::Interrupt, crate::dma::InterruptHandler<D>> + 'a,
        sequence: impl ExactSizeIterator<Item = (BorrowedAdcChannel<'ch, T>, SampleTimeOf<T>)>,
        trigger: Option<RegularAdcTrigger<T>>,
        readings: &mut [u16],
    ) {
        check_dma_len::<T>(sequence.len(), Some(readings.len()));

        let r = T::regs();
        r.stop();
        r.configure_sequence(sequence.map(|(channel, sample_time)| (channel.channel, sample_time)));
        r.enable();
        r.configure_dma(ConversionMode::Repeated(
            trigger.map(|t| (t.trigger, t.edge)),
        ));

        let mut dma_channel = new_dma!(rx_dma, irq).unwrap();

        let transfer = unsafe { dma_channel.read(r.data(), readings, Default::default()) };

        // Stop conversions even if the future is dropped.
        let _stop_adc = DropGuard::new((), |()| r.stop());
        r.start(false);

        transfer.await;
    }

    /// Configure an ADC sequence once for repeated DMA writes to a peripheral data register.
    ///
    /// Use [`Adc::configure_sequence`] instead if you don't want to pipe the results directly
    /// to a peripheral.
    ///
    /// # Safety
    ///
    /// `dst` must be a valid peripheral data register for the lifetime of the returned value.
    ///
    /// # Notes
    /// - The channel sequence is programmed into the ADC sequence registers once here and
    ///   remains fixed for the lifetime of the returned [`ConfiguredTransfer`].
    /// - Call this method AFTER the targeted peripheral is ready to begin receiving the transfer.
    #[cfg(dma)]
    pub unsafe fn configure_transfer<'adc, 'ch, D: RxDma<T>, W: crate::dma::word::Word>(
        &'adc mut self,
        rx_dma: Peri<'adc, D>,
        irq: impl interrupt::typelevel::Binding<D::Interrupt, crate::dma::InterruptHandler<D>> + 'adc,
        sequence: impl ExactSizeIterator<Item = (BorrowedAdcChannel<'ch, T>, SampleTimeOf<T>)>,
        trigger: RegularAdcTrigger<T>,
        dst: *mut W,
    ) -> ConfiguredTransfer<'adc, T::Regs>
    where
        'ch: 'adc,
    {
        check_dma_len::<T>(sequence.len(), None);

        let r = T::regs();
        r.stop();
        r.configure_sequence(sequence.map(|(channel, sample_time)| (channel.channel, sample_time)));
        r.enable();
        r.configure_dma(ConversionMode::Repeated(Some((
            trigger.trigger,
            trigger.edge,
        ))));

        let mut dma_channel = new_dma!(rx_dma, irq).unwrap();

        let transfer = unsafe {
            dma_channel
                .read_raw_repeated(
                    dst,
                    1,
                    r.data(),
                    crate::dma::TransferOptions {
                        circular: true,
                        ..Default::default()
                    },
                )
                .unchecked_extend_lifetime()
        };

        r.start(false);

        ConfiguredTransfer {
            _transfer: transfer,
            regs: r,
        }
    }

    /// Configure an ADC channel sequence once and return a [`ConfiguredSequence`] for repeated
    /// DMA reads without reprogramming the sequence each time.
    ///
    /// Use [`Adc::read_sequence`] instead if you only need a single one-shot transfer.
    ///
    /// # Parameters
    /// - `rx_dma`: The DMA channel to use for transfers.
    /// - `sequence`: Iterator of channels and sample times.
    ///
    /// # Returns
    /// A [`ConfiguredSequence`] whose [`read`](ConfiguredSequence::read) method triggers one
    /// DMA conversion of the pre-configured sequence per call.
    #[cfg(dma)]
    pub fn configure_sequence<'adc, 'ch, D: RxDma<T>>(
        &'adc mut self,
        rx_dma: Peri<'adc, D>,
        sequence: impl ExactSizeIterator<Item = (BorrowedAdcChannel<'ch, T>, SampleTimeOf<T>)>,
        irq: impl interrupt::typelevel::Binding<D::Interrupt, crate::dma::InterruptHandler<D>> + 'adc,
    ) -> ConfiguredSequence<'adc, T::Regs>
    where
        'ch: 'adc,
    {
        check_dma_len::<T>(sequence.len(), None);

        let len = sequence.len();

        let r = T::regs();
        r.stop();
        r.configure_sequence(sequence.map(|(channel, sample_time)| (channel.channel, sample_time)));
        r.enable();
        r.configure_dma(ConversionMode::Singular);

        ConfiguredSequence::new(self, rx_dma, len, irq)
    }

    /// Configures the ADC to use a DMA ring buffer for continuous data acquisition.
    ///
    /// Use the [`RingBufferedAdc::read`] method to retrieve measurements from the DMA ring buffer.
    /// The read buffer should be exactly half the size of `dma_buf`. When using triggered mode, it
    /// is recommended to configure `dma_buf` as a double buffer so that one half can be read while
    /// the other half is being filled by the DMA, preventing data loss. The trigger period of the
    /// ADC effectively defines the period at which the buffer should be read.
    ///
    /// If continuous conversion mode is selected (no trigger), the provided `dma_buf` must be
    /// large enough to prevent DMA buffer overruns. Its length should be a multiple of the number
    /// of ADC channels being measured. For example, if 3 channels are measured and you want to
    /// store 40 samples per channel, the buffer length should be `3 * 40 = 120`.
    ///
    /// On the bitmap sequencer, channels must be in strictly increasing or decreasing order and
    /// share a sample time.
    #[cfg(dma)]
    pub fn into_ring_buffered<'a, 'ch, D: RxDma<T>>(
        self,
        dma: Peri<'a, D>,
        dma_buf: &'a mut [u16],
        irq: impl interrupt::typelevel::Binding<D::Interrupt, crate::dma::InterruptHandler<D>> + 'a,
        sequence: impl ExactSizeIterator<Item = (BorrowedAdcChannel<'ch, T>, SampleTimeOf<T>)>,
        trigger: Option<RegularAdcTrigger<T>>,
    ) -> RingBufferedAdc<'a, T::Regs>
    where
        'd: 'a,
        'ch: 'a,
    {
        let sequence_len = sequence.len();

        check_dma_len::<T>(sequence_len, Some(dma_buf.len()));

        let r = T::regs();
        r.stop();
        r.configure_sequence(sequence.map(|(channel, sample_time)| (channel.channel, sample_time)));
        r.enable();
        r.configure_dma(ConversionMode::Repeated(
            trigger.map(|t| (t.trigger, t.edge)),
        ));

        RingBufferedAdc::new::<T, D>(dma, irq, dma_buf, sequence_len, self.clock_lease.share())
    }

    fn enable_internal(&mut self, channel: InternalChannel) {
        T::regs().enable_internal(channel, true);
    }
}

impl<'d, T: Instance, M: Mode> Drop for Adc<'d, T, M> {
    fn drop(&mut self) {
        T::regs().stop();
        T::regs().set_eoc_interrupt(false);
    }
}

/// Sample-time lookup for [`Adc::sample_time_for_us`].
pub trait SampleTimes: BasicAdcRegs {
    #[doc(hidden)]
    fn sample_time_for_half_cycles(half_cycles: u32) -> Self::SampleTime;
}

#[cfg(dma)]
/// An ADC with a pre-configured channel sequence for repeated DMA to peripheral reads.
///
/// Just like [`Adc::configure_sequence`], this type programs the ADC channel sequence
/// registers. However, while `ConfiguredSequence` is targeted at ADC to mem transfers,
/// `ConfiguredTransfer` is designed for ADC to peripheral transfers such as to FMAC or CORDIC
///
/// Obtain via [`Adc::configure_transfer`].
#[allow(private_bounds)]
pub struct ConfiguredTransfer<'adc, R: AdcRegs> {
    _transfer: crate::dma::Transfer<'adc>,
    regs: R,
}

#[cfg(dma)]
fn check_dma_len<T: Instance>(sequence_len: usize, dma_len: Option<usize>) {
    assert!(
        sequence_len != 0,
        "Asynchronous read sequence cannot be empty"
    );
    assert!(
        sequence_len <= T::Regs::MAX_SEQUENCE_LEN,
        "Asynchronous read sequence cannot be more than {} in length",
        T::Regs::MAX_SEQUENCE_LEN
    );
    if let Some(dma_len) = dma_len {
        assert!(dma_len != 0 && dma_len <= 0xFFFF);
        assert!(
            dma_len % sequence_len == 0,
            "Readings length must be a multiple of sequence length"
        );
    }
}

#[cfg(dma)]
impl<R: AdcRegs> Drop for ConfiguredTransfer<'_, R> {
    fn drop(&mut self) {
        self.regs.stop();
    }
}
foreach_adc!(
    ($inst:ident, $common_inst:ident, $clock:ident) => {
        impl crate::adc::BasicInstance for peripherals::$inst {
            type Regs = crate::pac::adc::Adc;
        }

        impl crate::adc::SealedInstance for peripherals::$inst {
            fn regs() -> Self::Regs {
                crate::pac::$inst
            }

            fn state() -> &'static State {
                static STATE: State = State::new();
                &STATE
            }
        }

        impl crate::adc::Instance for peripherals::$inst {
            type Interrupt = crate::_generated::peripheral_interrupts::$inst::GLOBAL;
        }
    };
);

impl BasicAdcRegs for crate::pac::adc::Adc {
    type SampleTime = SampleTime;
}

impl SampleTimes for crate::pac::adc::Adc {
    fn sample_time_for_half_cycles(half_cycles: u32) -> SampleTime {
        #[cfg(any(adc_v1, adc_v1b))]
        const SAMPLE_TIME_HALF_CYCLES: [u32; 8] = [7, 11, 15, 27, 57, 83, 143, 479];
        #[cfg(adc_v2)]
        const SAMPLE_TIME_HALF_CYCLES: [u32; 8] = [7, 11, 15, 27, 57, 83, 269, 479];

        let i = SAMPLE_TIME_HALF_CYCLES
            .iter()
            .position(|c| *c >= half_cycles)
            .unwrap_or(SAMPLE_TIME_HALF_CYCLES.len() - 1);
        SampleTime::from_bits(i as u8)
    }
}

/// Busy-wait for a hardware stabilization interval. This can run without a time driver.
fn blocking_delay_us(us: u32) {
    let freq = unsafe { rcc::get_freqs() }.sys.to_hertz().unwrap().0;
    let cycles = (u64::from(freq) * u64::from(us)).div_ceil(1_000_000);
    cortex_m::asm::delay(u32::try_from(cycles).unwrap_or(u32::MAX));
}
