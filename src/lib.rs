#![cfg_attr(not(test), no_std)]
#![allow(async_fn_in_trait)]
#![allow(unsafe_op_in_unsafe_fn)]

// This must go FIRST so that all the other modules see its macros.
mod fmt;
include!(concat!(env!("OUT_DIR"), "/_macros.rs"));

mod macros;
mod atomic;
#[cfg(dma)]
use embassy_hal_internal::interrupt::Priority;
pub use py32_metapac as pac;

/// Operating modes for peripherals.
pub mod mode {
    use core::marker::PhantomData;

    use crate::interrupt::typelevel::{Binding, Handler, Interrupt};

    /// Interrupt Handler with bindings autoimplemented for all Irq structs.
    #[derive(Clone, Copy)]
    pub struct NoHandler<I: Interrupt> {
        _marker: PhantomData<I>,
    }

    impl<I: Interrupt> Handler<I> for NoHandler<I> {
        unsafe fn on_interrupt() {}
    }

    unsafe impl<T: Copy, I: Interrupt> Binding<I, NoHandler<I>> for T {}

    pub(crate) trait SealedMode {
        #[allow(dead_code)]
        const ASYNC: bool;
        /// `T` in blocking mode, `()` in async mode.
        #[allow(dead_code)]
        type IfBlocking<T>;
        /// `T` in async mode, `()` in blocking mode.
        #[allow(dead_code)]
        type IfAsync<T>;
        /// `Some(v)` in async mode, `None` in blocking mode.
        #[allow(dead_code)]
        fn if_async_ref<T>(v: &Self::IfAsync<T>) -> Option<&T>;
    }

    /// Operating mode for a peripheral.
    #[allow(private_bounds)]
    pub trait Mode: SealedMode {}

    macro_rules! impl_mode {
        ($name:ident, $async: expr, $if_blocking:ty, $if_async:ty, |$v:ident| $if_async_ref:expr) => {
            impl SealedMode for $name {
                const ASYNC: bool = $async;
                type IfBlocking<T> = $if_blocking;
                type IfAsync<T> = $if_async;
                fn if_async_ref<T>($v: &Self::IfAsync<T>) -> Option<&T> {
                    $if_async_ref
                }
            }
            impl Mode for $name {}
        };
    }

    /// Blocking mode.
    #[derive(Clone, Copy)]
    pub struct Blocking;
    /// Async mode.
    #[derive(Clone, Copy)]
    pub struct Async;

    impl_mode!(Blocking, false, T, (), |_v| None);
    impl_mode!(Async, true, (), T, |v| Some(v));
}

#[cfg(adc)]
pub mod adc;
#[cfg(crc)]
pub mod crc;
#[cfg(dac)]
pub mod dac;
#[cfg(dma)]
pub mod dma;
#[cfg(div)]
pub mod div;
pub mod flash;
pub mod gpio;
pub mod i2c;
pub mod rcc;
pub mod timer;
pub mod uid;
pub mod usart;
#[cfg(any(iwdg, wwdg))]
pub mod wdg;

#[cfg(any(feature = "embassy-usb-driver-impl", feature = "usb-device-impl"))]
pub mod usb;

#[cfg(feature = "exti")]
pub mod exti;

pub mod embassy;
pub mod time;
#[cfg(feature = "time-driver-systick")]
pub use embassy::systick_time_driver;
#[cfg(all(feature = "_time-driver", not(feature = "time-driver-systick")))]
pub use embassy::time_driver;

#[cfg(feature = "time-driver-systick")]
use cortex_m::peripheral::SYST;

/// `py32-hal` global configuration.
#[non_exhaustive]
#[derive(Clone, Copy)]
pub struct Config {
    /// RCC config.
    pub rcc: rcc::Config,
    /// Enable debug during sleep and stop.
    ///
    /// May increase power consumption. Defaults to true.
    #[cfg(dbgmcu)]
    pub enable_debug_during_sleep: bool,

    // /// BDMA interrupt priority.
    // ///
    // /// Defaults to P0 (highest).
    // #[cfg(bdma)]
    // pub bdma_interrupt_priority: Priority,
    /// DMA interrupt priority.
    ///
    /// Defaults to P0 (highest).
    #[cfg(dma)]
    pub dma_interrupt_priority: Priority,
    // /// GPDMA interrupt priority.
    // ///
    // /// Defaults to P0 (highest).
    // #[cfg(gpdma)]
    // pub gpdma_interrupt_priority: Priority,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            rcc: Default::default(),
            #[cfg(dbgmcu)]
            enable_debug_during_sleep: true,
            // #[cfg(any(stm32l4, stm32l5, stm32u5))]
            // enable_independent_io_supply: true,
            // #[cfg(bdma)]
            // bdma_interrupt_priority: Priority::P0,
            #[cfg(dma)]
            dma_interrupt_priority: Priority::P0,
            // #[cfg(gpdma)]
            // gpdma_interrupt_priority: Priority::P0,
        }
    }
}

/// Initialize the `embassy-stm32` HAL with the provided configuration.
///
/// This returns the peripheral singletons that can be used for creating drivers.
///
/// This should only be called once at startup, otherwise it panics.
pub fn init(config: Config, #[cfg(feature = "time-driver-systick")] systick: SYST) -> Peripherals {
    critical_section::with(|cs| {
        let p = Peripherals::take_with_cs(cs);

        rcc::enable_and_reset_with_cs::<peripherals::DBGMCU>(cs);
        crate::pac::DBGMCU.cr().modify(|cr| {
            #[cfg(dbgmcu_f072)]
            cr.set_dbg_sleep(config.enable_debug_during_sleep);
            cr.set_dbg_stop(config.enable_debug_during_sleep);
        });

        unsafe {
            rcc::init(config.rcc);
            crate::_generated::init_syscfg();

            gpio::init(cs);

            // must be after rcc init
            #[cfg(all(feature = "_time-driver", not(feature = "time-driver-systick")))]
            time_driver::init(cs);

            #[cfg(feature = "time-driver-systick")]
            systick_time_driver::init(cs, systick);

            #[cfg(feature = "exti")]
            exti::init(cs);

            #[cfg(dma)]
            dma::init(cs, config.dma_interrupt_priority);
        };
        rcc::enable_and_reset_with_cs::<peripherals::FLASH>(cs);

        p
    })
}

// This must go last, so that it sees all the impl_foo! macros defined earlier.
pub(crate) mod _generated {
    #![allow(dead_code)]
    #![allow(unused_imports)]
    #![allow(non_snake_case)]
    #![allow(missing_docs)]

    include!(concat!(env!("OUT_DIR"), "/_generated.rs"));
}

pub use crate::_generated::interrupt;

pub use _generated::{peripherals, triggers, Peripherals};
pub use embassy_hal_internal::{impl_peripheral, Peri, PeripheralType};

// developer note: this macro can't be in `embassy-hal-internal` due to the use of `$crate`.
#[macro_export]
macro_rules! bind_interrupts {
    ($vis:vis struct $name:ident {
        $(
            $(#[cfg($cond_irq:meta)])?
            $irq:ident => $(
                $(#[cfg($cond_handler:meta)])?
                $handler:ty
            ),*;
        )*
    }) => {
        #[derive(Copy, Clone)]
        $vis struct $name;

        $(
            #[allow(non_snake_case)]
            #[unsafe(no_mangle)]
            $(#[cfg($cond_irq)])?
            unsafe extern "C" fn $irq() {
                $(
                    $(#[cfg($cond_handler)])?
                    <$handler as $crate::interrupt::typelevel::Handler<$crate::interrupt::typelevel::$irq>>::on_interrupt();

                )*
            }
            $(#[cfg($cond_irq)])?
            $crate::bind_interrupts!(@inner
                $(
                    $(#[cfg($cond_handler)])?
                    unsafe impl $crate::interrupt::typelevel::Binding<$crate::interrupt::typelevel::$irq, $handler> for $name {}
                )*
            );
        )*
    };
    (@inner $($t:tt)*) => {
        $($t)*
    }
}
