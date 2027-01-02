// The following code is modified from embassy-stm32
// https://github.com/embassy-rs/embassy/tree/main/embassy-stm32
// Special thanks to the Embassy Project and its contributors for their work!

use core::sync::atomic::{Ordering, compiler_fence};

use embassy_hal_internal::Peri;

use super::{AdcRegs, ClockLease};
use crate::adc::{Instance, RxDma};
use crate::dma::Channel;
use crate::dma::ReadableRingBuffer;

/// The DMA ring buffer was not read fast enough and samples were lost.
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct OverrunError;

/// ADC streaming samples into a circular DMA buffer, created by [`Adc::into_ring_buffered`](crate::adc::Adc::into_ring_buffered).
#[allow(private_bounds)]
pub struct RingBufferedAdc<'d, R: AdcRegs> {
    regs: R,
    ring_buf: ReadableRingBuffer<'d, u16>,
    _clock_lease: ClockLease<R>,
}

#[allow(private_bounds)]
impl<'d, R: AdcRegs> RingBufferedAdc<'d, R> {
    pub(super) fn new<T: Instance<Regs = R>, D: RxDma<T>>(
        dma: Peri<'d, D>,
        irq: impl crate::interrupt::typelevel::Binding<D::Interrupt, crate::dma::InterruptHandler<D>>
        + 'd,
        dma_buf: &'d mut [u16],
        sequence_len: usize,
        clock_lease: ClockLease<R>,
    ) -> Self {
        let opts = Default::default();

        // Safety: the clock lease keeps the ADC enabled until this DMA channel is stopped.
        let request = dma.request();

        let mut ring_buf = unsafe {
            ReadableRingBuffer::new(
                Channel::new(dma, irq),
                request,
                T::regs().data(),
                dma_buf,
                opts,
            )
        };

        // Align reads to the scan sequence boundary so that channel assignments
        // never shift after an overrun recovery.
        ring_buf.set_alignment(sequence_len);

        Self {
            regs: T::regs(),
            ring_buf,
            _clock_lease: clock_lease,
        }
    }

    /// Turns on ADC if it is not already turned on and starts continuous DMA transfer.
    ///
    /// Can be called after [`stop`](Self::stop) to resume a suspended scan without repeating the
    /// full channel/DMA configuration — the ring buffer and sequence are preserved.
    pub fn start(&mut self) {
        compiler_fence(Ordering::SeqCst);
        if !self.ring_buf.is_running() {
            self.ring_buf.start();
            self.regs.start(false);
        }
    }

    /// Stop the scan and discard buffered samples. The sequence configuration is retained.
    pub fn stop(&mut self) {
        // Stop ADC requests before pausing the DMA channel.
        self.regs.stop();

        self.ring_buf.reset_transfer();

        compiler_fence(Ordering::SeqCst);
    }

    /// Discard all buffered samples and restart at the beginning of the scan sequence.
    pub fn clear(&mut self) {
        let running = self.ring_buf.is_running();
        self.stop();
        if running {
            self.start();
        }
    }

    /// Set the number of samples per frame used for overrun recovery.
    pub fn set_alignment(&mut self, alignment: usize) {
        self.ring_buf.set_alignment(alignment);
    }

    /// Reads measurements from the DMA ring buffer.
    ///
    /// This method fills the provided `measurements` array with ADC readings from the DMA buffer.
    /// The length of the `measurements` array should be exactly half of the DMA buffer length.
    /// Because interrupts are only generated if half or full DMA transfer completes.
    ///
    /// Each call to `read` will populate the `measurements` array in the same order as the channels
    /// defined with `sequence`. There will be many sequences worth of measurements in this array
    /// because it only returns if at least half of the DMA buffer is filled. For example if 2
    /// channels are sampled `measurements` contain: `[sq0 sq1 sq0 sq1 sq0 sq1 ..]`.
    ///
    /// Note that the ADC Datarate can be very fast, it is suggested to use DMA mode inside tightly
    /// running tasks. Otherwise, you'll see constant Overrun errors occurring, this means that
    /// you're sampling too quickly for the task to handle, and you may need to increase the buffer size.
    pub async fn read(&mut self, measurements: &mut [u16]) -> Result<usize, OverrunError> {
        assert_eq!(
            self.ring_buf.capacity() / 2,
            measurements.len(),
            "Buffer size must be half the size of the ring buffer"
        );

        if !self.ring_buf.is_running() {
            self.start();
        }

        if self.regs.overrun() {
            self.stop();
            return Err(OverrunError);
        }

        let result = self.ring_buf.read_exact(measurements).await;
        match result {
            Ok(remaining) if !self.regs.overrun() => Ok(remaining),
            _ => {
                self.stop();
                Err(OverrunError)
            }
        }
    }

    /// Read the most recent ADC measurements, discarding any older data.
    ///
    /// Returns the number of samples actually read into `measurements`. Unlike [`read`](Self::read),
    /// this method **never returns an overrun error**. If the DMA has lapped the consumer
    /// (e.g. because the task was not scheduled quickly enough), old data is silently
    /// discarded and only the most recent samples are returned.
    ///
    /// This is ideal for use cases like ADC oversampling where the consumer only cares about
    /// the latest values and stale data can be safely ignored.
    pub fn read_latest(&mut self, measurements: &mut [u16]) -> usize {
        if !self.ring_buf.is_running() {
            self.start();
        }

        if self.regs.overrun() {
            self.stop();
            self.start();
            return 0;
        }

        let len = self.ring_buf.read_latest(measurements);
        if self.regs.overrun() {
            self.stop();
            return 0;
        }
        len
    }

    /// Read available samples, busy-waiting until at least one sample is ready.
    ///
    /// Starts the ADC if needed. Call again after an error to resume sampling.
    pub fn blocking_read(&mut self, buf: &mut [u16]) -> Result<usize, OverrunError> {
        if buf.is_empty() {
            return Ok(0);
        }
        if !self.ring_buf.is_running() {
            self.start();
        }

        loop {
            if self.regs.overrun() {
                self.stop();
                return Err(OverrunError);
            }
            match self.ring_buf.read(buf) {
                Ok((0, _)) => {}
                Ok((len, _)) => {
                    return Ok(len);
                }
                Err(_) => {
                    self.stop();

                    return Err(OverrunError);
                }
            }
        }
    }
}

impl<R: AdcRegs> Drop for RingBufferedAdc<'_, R> {
    fn drop(&mut self) {
        self.regs.stop();
        self.ring_buf.stop();
        compiler_fence(Ordering::SeqCst);
    }
}
