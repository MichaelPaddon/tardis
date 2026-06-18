#![cfg(target_os = "espidf")]
//! PPS rising-edge ISR.
//!
//! On every rising edge of the GPS PPS line we latch
//! `esp_timer_get_time()` into [`clock::PPS_LATEST_US`] and bump
//! [`clock::PPS_COUNTER`]. The ISR re-enables the interrupt itself
//! (the esp-idf-hal `subscribe` path disables it on each fire to be
//! safe against level interrupts; for edge-triggered PPS that's
//! over-defensive, so we toggle it back on inside the same callback).

use core::sync::atomic::Ordering;

use esp_idf_svc::hal::gpio::{Gpio16, Input, InterruptType, PinDriver, Pull};
use esp_idf_svc::sys::{esp_timer_get_time, gpio_intr_enable};
use portable_atomic::AtomicI64;
use tardis::clock_core::pps_interval_plausible;

use crate::clock;

const PPS_GPIO_NUM: i32 = 16;

static mut PPS_PIN_DRIVER: Option<PinDriver<'static, Input>> = None;
/// Monotonic timestamp of the last *accepted* edge, for the glitch filter.
static LAST_ACCEPT_US: AtomicI64 = AtomicI64::new(0);

/// Install the PPS ISR on GPIO16 (UEXT pin 5). The pin driver is leaked into a
/// static so the subscription stays live for the lifetime of the firmware.
pub fn install(pin: Gpio16<'static>) -> anyhow::Result<()> {
    let mut driver = PinDriver::input(pin, Pull::Floating)?;
    driver.set_interrupt_type(InterruptType::PosEdge)?;

    // SAFETY: the boxed closure has 'static lifetime — it borrows nothing.
    unsafe {
        driver.subscribe(|| {
            let ts = esp_timer_get_time();
            // Glitch filter: drop edges arriving implausibly soon after the last
            // accepted one (measured against the last accepted edge).
            let last = LAST_ACCEPT_US.load(Ordering::Relaxed);
            if last != 0 && !pps_interval_plausible(ts - last) {
                clock::PPS_GLITCHES.fetch_add(1, Ordering::Relaxed);
            } else {
                LAST_ACCEPT_US.store(ts, Ordering::Relaxed);
                clock::PPS_LATEST_US.store(ts, Ordering::Release);
                clock::PPS_COUNTER.fetch_add(1, Ordering::Release);
                clock::PPS_ISR_FIRED.fetch_add(1, Ordering::Relaxed);
            }
            // Re-arm: esp-idf-hal's handler disables on entry; toggle back on
            // so the next rising edge fires without a non-ISR round-trip.
            // gpio_intr_enable is IRAM-safe per ESP-IDF docs.
            let _ = gpio_intr_enable(PPS_GPIO_NUM);
        })?;
    }
    driver.enable_interrupt()?;

    // SAFETY: single-threaded init from main before any other thread looks here.
    unsafe {
        PPS_PIN_DRIVER = Some(driver);
    }

    log::info!("PPS ISR installed on GPIO{} (rising-edge)", PPS_GPIO_NUM);
    Ok(())
}
