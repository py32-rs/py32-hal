// The following code is modified from embassy-stm32
// https://github.com/embassy-rs/embassy/tree/main/embassy-stm32
// Special thanks to the Embassy Project and its contributors for their work!

//! Low-level EXTI (External Interrupt) functionality
//!
//! This module provides low-level functions for configuring and controlling
//! the External Interrupt (EXTI) lines on PY32 microcontrollers.

use super::{cpu_regs, exticr_regs};
use crate::gpio::Input;
use crate::pac::EXTI;
use crate::pac::exti::regs::Lines;

/// Defines the edge triggering mode for EXTI interrupts
///
/// This enum specifies which signal edges should trigger an EXTI interrupt:
/// - `Falling`: Only falling edges (high to low transitions) trigger interrupts
/// - `Rising`: Only rising edges (low to high transitions) trigger interrupts
/// - `Any`: Both rising and falling edges trigger interrupts
pub enum TriggerEdge {
    /// Detect only falling edges (high to low transitions)
    Falling,
    /// Detect only rising edges (low to high transitions)
    Rising,
    /// Detect both rising and falling edges
    Any,
}

/// Configures an EXTI line for a specific GPIO pin
pub(super) fn configure_exti_pin(pin: u8, port: u8, trigger_edge: TriggerEdge) {
    critical_section::with(|_| {
        let pin_num = pin as usize;
        // GPIOF has a compact EXTI selector, unlike its GPIO port number.
        let port = if port == 5 {
            crate::_generated::EXTI_PORT_F
        } else {
            port
        };
        exticr_regs()
            .exticr(pin_num / 4)
            .modify(|w| w.set_exti(pin_num % 4, port as _));

        let (rising, falling) = match trigger_edge {
            TriggerEdge::Falling => (false, true),
            TriggerEdge::Rising => (true, false),
            TriggerEdge::Any => (true, true),
        };

        EXTI.rtsr().modify(|w| w.set_line(pin_num, rising));
        EXTI.ftsr().modify(|w| w.set_line(pin_num, falling));

        clear_exti_pending(pin);
    });
}

/// EXTI interrupt state
pub enum InterruptState {
    /// Interrupt enabled
    Enabled,
    /// Interrupt disabled
    Disabled,
}

impl From<InterruptState> for bool {
    fn from(state: InterruptState) -> bool {
        matches!(state, InterruptState::Enabled)
    }
}

/// Enables the EXTI interrupt for a specific pin
pub(super) fn set_exti_interrupt_enabled(pin: u8, state: InterruptState) {
    critical_section::with(|_| {
        let pin = pin as usize;
        cpu_regs().imr().modify(|w| w.set_line(pin, state.into()));
    });
}

/// Enables or disables the EXTI event output for a specific pin
pub(super) fn set_exti_event_enabled(pin: u8, enabled: bool) {
    critical_section::with(|_| {
        let pin = pin as usize;
        cpu_regs().emr().modify(|w| w.set_line(pin, enabled));
    });
}

/// Configures and enables an EXTI line from a GPIO Input in a single critical section
pub(super) fn configure_and_enable_exti(pin: &Input, trigger_edge: TriggerEdge) {
    let pin_num = pin.pin.pin.pin();
    let port_num = pin.pin.pin.port();

    critical_section::with(|_| {
        configure_exti_pin(pin_num, port_num, trigger_edge);
        set_exti_interrupt_enabled(pin_num, InterruptState::Enabled);
    });
}

/// Clears any pending EXTI interrupt flag for a specific bit mask
pub(super) fn clear_exti_pending_mask(mask: u32) {
    EXTI.pr().write_value(Lines(mask));
}

/// Clears the pending EXTI interrupt flag for a specific pin
pub(super) fn clear_exti_pending(pin: u8) {
    let mask = 1u32 << pin;

    critical_section::with(|_| {
        clear_exti_pending_mask(mask);
    });
}

/// Checks if an EXTI interrupt is pending for a specific pin
///
/// # Returns
/// `true` if an interrupt is pending, `false` otherwise
pub(super) fn is_exti_pending(pin: u8) -> bool {
    let pin = pin as usize;

    EXTI.pr().read().line(pin)
}
