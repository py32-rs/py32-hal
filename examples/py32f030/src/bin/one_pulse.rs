#![no_std]
#![no_main]

use defmt::*;
use embassy_executor::Spawner;
use py32_hal::gpio::Pull;
use py32_hal::time::khz;
use py32_hal::timer::low_level::InputCaptureMode;
use py32_hal::timer::one_pulse::{OnePulse, TriggerPin};
use py32_hal::{bind_interrupts, peripherals, timer};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    TIM1_CC => timer::CaptureCompareInterruptHandler<peripherals::TIM1>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = py32_hal::init(Default::default());

    let mut pulse = OnePulse::new_ch1(
        p.TIM1,
        TriggerPin::new(p.PA3, Pull::Down),
        Irqs,
        khz(1000),
        50_000,
        Default::default(),
        InputCaptureMode::Rising,
    );
    let mut ch = pulse.ch2();
    ch.set_pulse_delay(10_000);
    info!(
        "OnePulse ready on PA3 (end={}, delay={}, width={})",
        ch.pulse_end(),
        ch.pulse_delay(),
        ch.pulse_width()
    );

    loop {
        ch.wait_for_pulse_start().await;
        info!("OnePulse trigger & compare delay elapsed");
    }
}
