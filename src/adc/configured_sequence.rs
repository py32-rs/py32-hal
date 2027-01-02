// The following code is modified from embassy-stm32
// https://github.com/embassy-rs/embassy/tree/main/embassy-stm32
// Special thanks to the Embassy Project and its contributors for their work!

use core::sync::atomic::{Ordering, compiler_fence};

use core::mem::DropGuard;
use embassy_hal_internal::Peri;

use super::{AdcRegs, ConversionMode};
use crate::adc::{Instance, RxDma};
use crate::dma::ChannelAndRequest;
use crate::mode::Mode;

/// An ADC with a pre-configured channel sequence for repeated DMA reads.
///
/// Unlike [`super::Adc::read`], this type programs the ADC channel sequence registers
/// only once at construction. Each call to [`read`](ConfiguredSequence::read)
/// reuses the existing hardware sequence configuration, avoiding the per-call
/// overhead of reprogramming the sequence registers.
///
/// Obtain via [`super::Adc::configure_sequence`].
#[allow(private_bounds)]
pub struct ConfiguredSequence<'adc, R: AdcRegs> {
    regs: R,
    len: usize,
    dma: ChannelAndRequest<'adc>,
}

#[allow(private_bounds)]
impl<'adc, R: AdcRegs> ConfiguredSequence<'adc, R> {
    pub(crate) fn new<'d, T: Instance<Regs = R>, M: Mode, D: RxDma<T>>(
        _adc: &'adc mut super::Adc<'d, T, M>,
        rx_dma: Peri<'adc, D>,
        len: usize,
        irq: impl crate::interrupt::typelevel::Binding<D::Interrupt, crate::dma::InterruptHandler<D>>
        + 'adc,
    ) -> Self {
        Self {
            regs: T::regs(),
            len,
            dma: new_dma!(rx_dma, irq).unwrap(),
        }
    }

    /// Trigger one DMA conversion of the pre-configured channel sequence and
    /// wait for it to complete.
    ///
    /// Returns a slice over the results in the same channel order as the
    /// sequence passed to [`super::Adc::configure_sequence`].
    ///
    /// The channel sequence stays programmed between calls. Each read arms
    /// a DMA transfer and starts one scan.
    pub async fn read(&mut self, buf: &mut [u16]) {
        assert!(
            buf.len() == self.len,
            "the buffer must have exactly one entry per channel of the sequence"
        );

        self.regs.configure_dma(ConversionMode::Singular);
        let mut transfer = unsafe { self.dma.read(self.regs.data(), buf, Default::default()) };

        let regs = self.regs;
        let _stop = DropGuard::new((), |()| {
            regs.stop();
            // An aborted scan can leave a pending ADC request. Deassert it
            // before dropping the transfer so it cannot enter the next scan.
            regs.configure_dma(ConversionMode::NoDma);
        });
        regs.start(false);
        (&mut transfer).await;
    }
}

impl<R: AdcRegs> Drop for ConfiguredSequence<'_, R> {
    fn drop(&mut self) {
        self.regs.stop();
        compiler_fence(Ordering::SeqCst);
    }
}
