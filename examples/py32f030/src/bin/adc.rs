#![no_std]
#![no_main]

use defmt::*;
use embassy_executor::Spawner;
use embassy_time::Timer;
use py32_hal::adc::{Adc, Config as AdcConfig, SampleTime};
use py32_hal::peripherals::ADC1;
use py32_hal::{adc, bind_interrupts};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    ADC_COMP => adc::InterruptHandler<ADC1>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = py32_hal::init(Default::default());
    info!("Hello World!");

    let mut adc = Adc::new(p.ADC1, Irqs, AdcConfig::default());
    let mut pin = p.PA1;

    let mut vrefint = adc.enable_vrefint();

    loop {
        let vrefint_sample = adc.read(&mut vrefint, SampleTime::CYCLES71_5).await;
        let convert_to_millivolts = |sample| {
            const VREFINT_MV: u32 = 1200; // mV

            (u32::from(sample) * VREFINT_MV / u32::from(vrefint_sample)) as u16
        };

        let v = adc.read(&mut pin, SampleTime::CYCLES71_5).await;
        info!("vrefint_sample: {}", vrefint_sample);
        info!("--> {} - {} mV", v, convert_to_millivolts(v));
        Timer::after_millis(500).await;
    }
}
