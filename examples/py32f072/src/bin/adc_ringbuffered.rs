#![no_std]
#![no_main]

// WARN
//
//
// py32f072 RingBuffered ADC Example
// Although DMA RingBuffer and ADC are functioning correctly,
// even with ADC clock divider set to 8 and CPU clock at 72MHz,
// the CPU read speed cannot keep up with the ADC data generation rate,
// resulting in Overrun errors.
// Therefore, this example code is not recommended for direct use.

use cortex_m::singleton;
use defmt::*;
use embassy_executor::Spawner;
use embassy_time::Instant;
use py32_hal::adc::{Adc, AdcChannel, Clock, Config as AdcConfig, Prescaler, SampleTime};
use py32_hal::rcc::{HsiFs, Pll, PllMul, PllSource, Sysclk};
use py32_hal::{Peripherals, bind_interrupts, peripherals};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    DMA1_CHANNEL1 => py32_hal::dma::InterruptHandler<peripherals::DMA1_CH1>;
});

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let mut cfg: py32_hal::Config = Default::default();
    cfg.rcc.hsi = Some(HsiFs::HSI_24MHZ);
    cfg.rcc.pll = Some(Pll {
        src: PllSource::HSI,
        mul: PllMul::MUL3,
    });
    cfg.rcc.sys = Sysclk::PLL;
    let p = py32_hal::init(cfg);

    spawner.spawn(adc_task(p).unwrap());
}

#[embassy_executor::task]
async fn adc_task(p: Peripherals) {
    const ADC_BUF_SIZE: usize = 500;
    let adc_data: &mut [u16; ADC_BUF_SIZE] =
        singleton!(ADCDAT : [u16; ADC_BUF_SIZE] = [0u16; ADC_BUF_SIZE]).unwrap();

    let mut config = AdcConfig::default();
    config.clock = Clock::Async(Prescaler::Div8);
    let mut adc = Adc::new_blocking(p.ADC1, config);
    let vrefint = adc.enable_vrefint();

    let sequence = [
        (p.PA0.degrade_adc(), SampleTime::CYCLES239_5),
        (p.PA2.degrade_adc(), SampleTime::CYCLES239_5),
        (p.PA1.degrade_adc(), SampleTime::CYCLES239_5),
        (p.PA3.degrade_adc(), SampleTime::CYCLES239_5),
        (vrefint.degrade_adc(), SampleTime::CYCLES239_5),
    ]
    .into_iter();
    let mut adc = adc.into_ring_buffered(p.DMA1_CH1, adc_data, Irqs, sequence, None);

    // Note that overrun is a big consideration in this implementation. Whatever task is running the adc.read() calls absolutely must circle back around
    // to the adc.read() call before the DMA buffer is wrapped around > 1 time. At this point, the overrun is so significant that the context of
    // what channel is at what index is lost. The buffer must be cleared and reset. This *is* handled here, but allowing this to happen will cause
    // a reduction of performance as each time the buffer is reset, the adc & dma buffer must be restarted.

    // An interrupt executor with a higher priority than other tasks may be a good approach here, allowing this task to wake and read the buffer most
    // frequently.
    let mut tic = Instant::now();
    let mut buffer = [0u16; ADC_BUF_SIZE / 2];
    adc.start();
    loop {
        match adc.read(&mut buffer).await {
            Ok(_data) => {
                let toc = Instant::now();
                info!(
                    "\n adc1: {} dt = {}, n = {}",
                    buffer[0..16],
                    (toc - tic).as_micros(),
                    _data
                );
                tic = toc;
            }
            Err(e) => {
                warn!("Error: {:?}", e);
                buffer = [0u16; ADC_BUF_SIZE / 2];
                adc.start();
            }
        }
    }
}
