#![no_std]
#![no_main]

use defmt::*;
use embassy_executor::Spawner;
use py32_hal::exti::{self, ExtiInput};
use py32_hal::gpio::Pull;
use py32_hal::{bind_interrupts, peripherals};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    EXTI0_1 => exti::InterruptHandler<peripherals::EXTI0>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = py32_hal::init(Default::default());
    info!("Hello World!");

    let mut button = ExtiInput::new_async(p.PB0, p.EXTI0, Pull::Up, Irqs);

    info!("Press the USER button...");

    loop {
        button.wait_for_falling_edge().await;
        info!("Pressed!");
        button.wait_for_rising_edge().await;
        info!("Released!");
    }
}
