#![no_std]
#![no_main]

use defmt::*;
use embassy_executor::Spawner;
use py32_hal::gpio::OutputType;
use py32_hal::time::khz;
use py32_hal::timer::simple_pwm::{PwmPin, SimplePwm};
use py32_hal::{bind_interrupts, dma, peripherals};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    DMA_CHANNEL1 => dma::InterruptHandler<peripherals::DMA1_CH1>;
});

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = py32_hal::init(Default::default());

    let mut pwm = SimplePwm::new(
        p.TIM1,
        None,
        None,
        None,
        Some(PwmPin::new(p.PA1, OutputType::PushPull)),
        khz(1),
        Default::default(),
    );
    let max = pwm.max_duty_cycle() as u16;
    info!("Ring-buffered PWM initialized, max duty: {}", max);

    static mut BUFFER: [u16; 64] = [0; 64];
    let buffer = unsafe { &mut *core::ptr::addr_of_mut!(BUFFER) };
    let mut ring = pwm.ch4().into_ring_buffered_channel(p.DMA1_CH1, buffer, Irqs);

    let values = [max / 4, max / 2, max * 3 / 4, max / 2];
    let block: [u16; 32] = core::array::from_fn(|i| values[i % values.len()]);

    ring.write(&block).unwrap();
    ring.enable();
    ring.start();

    loop {
        let remaining = ring.write_exact(&block).await.unwrap();
        trace!("Ring write complete, remaining buffer: {}", remaining);
    }
}
