#![no_std]
#![no_main]

use defmt::*;
use embassy_executor::Spawner;
use embassy_time::Timer;
use py32_hal::gpio::OutputType;
use py32_hal::time::khz;
use py32_hal::timer::simple_pwm::{PwmPin, SimplePwm};
use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = py32_hal::init(Default::default());
    info!("Hello World!");

    // Note: `time-driver-tim1` reserves TIM1, so this example uses TIM14.
    // To use TIM1 for PWM/QEI/Hall on PY32F002B, switch to `time-driver-systick`.
    let ch1_pin = PwmPin::new(p.PB7, OutputType::PushPull);
    let mut pwm = SimplePwm::new(
        p.TIM14,
        Some(ch1_pin),
        None,
        None,
        None,
        khz(10),
        Default::default(),
    );
    let mut ch1 = pwm.ch1();
    ch1.enable();

    info!("PWM initialized, max duty {}", ch1.max_duty_cycle());

    loop {
        ch1.set_duty_cycle_fully_off();
        Timer::after_millis(300).await;
        ch1.set_duty_cycle_fraction(1, 4);
        Timer::after_millis(300).await;
        ch1.set_duty_cycle_fraction(1, 2);
        Timer::after_millis(300).await;
        ch1.set_duty_cycle(ch1.max_duty_cycle() - 1);
        Timer::after_millis(300).await;
    }
}
