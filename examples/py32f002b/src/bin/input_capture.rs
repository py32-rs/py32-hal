#![no_std]
#![no_main]

use defmt::*;
use embassy_executor::Spawner;
use py32_hal::gpio::Pull;
use py32_hal::time::khz;
use py32_hal::{bind_interrupts, peripherals, timer};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    TIM14 => timer::CaptureCompareInterruptHandler<peripherals::TIM14>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = py32_hal::init(Default::default());
    info!("TIM14 input capture ready on PB5");

    let mut ic = timer::input_capture::InputCapture::new(
        p.TIM14,
        timer::input_capture::CaptureInput::from_pin(p.PB5, Pull::Down),
        None,
        None,
        None,
        Irqs,
        khz(10),
        Default::default(),
    );

    loop {
        let rise = ic.wait_for_rising_edge(timer::Channel::Ch1).await;
        let fall = ic.wait_for_falling_edge(timer::Channel::Ch1).await;
        info!("Pulse high width: {} ticks (at 10 kHz)", fall.wrapping_sub(rise));
    }
}
