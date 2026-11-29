// The following code is modified from embassy-stm32
// https://github.com/embassy-rs/embassy/tree/main/embassy-stm32
// Special thanks to the Embassy Project and its contributors for their work!

#![macro_use]

macro_rules! peri_trait {
    (
        $(irqs: [$($irq:ident),*],)?
    ) => {
        #[allow(private_interfaces)]
        pub(crate) trait SealedInstance {
            #[allow(unused)]
            fn info() -> &'static Info;
            #[allow(unused)]
            fn state() -> &'static State;
        }

        /// Peripheral instance trait.
        #[allow(private_bounds)]
        pub trait Instance: crate::PeripheralType + SealedInstance + crate::rcc::RccPeripheral {
            $($(
                /// Interrupt for this peripheral.
                type $irq: crate::interrupt::typelevel::Interrupt;
            )*)?
        }
    };
}

#[allow(unused)]
macro_rules! peri_trait_impl {
    ($instance:ident, $info:expr) => {
        #[allow(private_interfaces)]
        impl SealedInstance for crate::peripherals::$instance {
            fn info() -> &'static Info {
                static INFO: Info = $info;
                &INFO
            }
            fn state() -> &'static State {
                static STATE: State = State::new();
                &STATE
            }
        }
        impl Instance for crate::peripherals::$instance {}
    };
}

macro_rules! pin_trait {
    ($signal:ident, $instance:path $(, $mode:path)?) => {
        #[doc = concat!(stringify!($signal), " pin trait")]
        pub trait $signal<T: $instance $(, M: $mode)?>: crate::gpio::Pin {
            #[doc = concat!("Get the AF number needed to use this pin as ", stringify!($signal))]
            fn af_num(&self) -> u8;
        }
    };
}

macro_rules! pin_trait_impl {
    (crate::$mod:ident::$trait:ident$(<$mode:ident>)?, $instance:ident, $pin:ident, $af:expr) => {
        impl crate::$mod::$trait<crate::peripherals::$instance $(, crate::$mod::$mode)?> for crate::peripherals::$pin {
            fn af_num(&self) -> u8 {
                $af
            }
        }
    };
}

#[allow(unused)]
macro_rules! trigger_trait {
    ($signal:ident, $instance:path$(, $mode:path)?) => {
        #[doc = concat!(stringify!($signal), " trigger trait")]
        pub trait $signal<T: $instance $(, M: $mode)?> {
            #[doc = concat!("Get the signal number needed to use this trigger as `", stringify!($signal), "`.")]
            fn signal(&self) -> u8;
        }
    };
}

#[allow(unused)]
macro_rules! trigger_trait_impl {
    (crate::$mod:ident::$trait:ident$(<$mode:ident>)?, $instance:ident, $trigger:ident, $signal:expr) => {
        impl crate::$mod::$trait<crate::peripherals::$instance $(, crate::$mod::$mode)?> for crate::triggers::$trigger {
            fn signal(&self) -> u8 {
                $signal
            }
        }
    };
}

// ====================

#[cfg(dma)]
macro_rules! dma_trait {
    ($signal:ident, $instance:path$(, $mode:path)?) => {
        #[doc = concat!(stringify!($signal), " DMA request trait")]
        pub trait $signal<T: $instance $(, M: $mode)?>: crate::dma::ChannelInstance {
            #[doc = concat!("Get the DMA request number needed to use this channel as", stringify!($signal))]
            /// Note: in some chips, ST calls this the "channel", and calls channels "streams".
            /// `embassy-stm32` always uses the "channel" and "request number" names.
            fn request(&self) -> crate::dma::Request;
        }
    };
}

#[allow(unused)]
macro_rules! dma_trait_impl {
    (crate::$mod:ident::$trait:ident$(<$mode:ident>)?, $instance:ident, $channel:ident, $request:expr) => {
        impl crate::$mod::$trait<crate::peripherals::$instance $(, crate::$mod::$mode)?> for crate::peripherals::$channel {
            fn request(&self) -> crate::dma::Request {
                $request
            }
        }
    };
}

#[cfg(dma)]
#[allow(unused)]
macro_rules! new_dma {
    ($name:ident, $irqs:expr) => {{
        Some(crate::dma::ChannelAndRequest::new(
            $name.request(),
            $name,
            $irqs,
        ))
    }};
}

macro_rules! new_pin {
    ($name:ident, $af_type:expr) => {
        Some(set_as_af!($name, $af_type))
    };
}

/// Macro to configure a pin for alternate function use, returning it as a [`Flex`](crate::gpio::Flex).
///
/// The optional third argument is called with the `&mut Flex` before the AF is configured.
macro_rules! set_as_af {
    ($pin:expr, $af_type:expr) => {
        set_as_af!($pin, $af_type, |_| {})
    };
    ($pin:expr, $af_type:expr, $before:expr) => {{
        let pin = $pin;
        let af_num = pin.af_num();
        let mut pin = crate::gpio::Flex::new(pin);
        ($before)(&mut pin);
        pin.set_as_af(af_num, $af_type);
        pin
    }};
}
