#![no_std]
#![no_main]

use defmt::info;
use embassy_executor::Spawner;
use py32_hal::gpio::OutputType;
use py32_hal::time::khz;
use py32_hal::timer::Channel;
use py32_hal::timer::complementary_pwm::{ComplementaryPwm, ComplementaryPwmPin};
use py32_hal::timer::simple_pwm::PwmPin;
use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = py32_hal::init(Default::default());

    let ch1 = PwmPin::new(p.PA3, OutputType::PushPull);
    let ch1n = ComplementaryPwmPin::new(p.PA0, OutputType::PushPull);

    let mut pwm = ComplementaryPwm::new(
        p.TIM1,
        Some(ch1),
        Some(ch1n),
        None,
        None,
        None,
        None,
        None,
        None,
        khz(10),
        Default::default(),
    );

    let max = pwm.get_max_duty();
    info!("Complementary PWM max duty: {}", max);

    pwm.set_duty(Channel::Ch1, max / 4);
    pwm.enable(Channel::Ch1);
    pwm.set_dead_time(8);
    info!("Complementary PWM running on PA3 (CH1) and PA0 (CH1N)");

    core::future::pending::<()>().await;
}
