#![cfg(target_os = "espidf")]
//! Hardware PPS timestamping via the MCPWM capture unit (Phase C).
//!
//! The PPS rising edge is latched by hardware into a free-running 80 MHz
//! capture timer with **zero software latency** — far better than the GPIO ISR
//! in `crate::pps`, whose timestamp carries interrupt-entry jitter. This module
//! feeds the same `PPS_LATEST_US` / `PPS_COUNTER` statics the clock model
//! consumes, so `clock_core` is unchanged; it just gets a cleaner anchor (and a
//! jitter-free frequency measurement, since the rate is derived from these
//! timestamps).
//!
//! ## Timebase
//! The capture timer counts APB ticks; the NTP serve path reads `esp_timer` µs
//! for T2/T4. Both derive from the same crystal, so the relationship is a
//! near-constant offset. We recover the edge time on the `esp_timer` timeline as
//! `cap_us + offset`, where `offset` is tracked by a **leaky minimum** of
//! `(esp_read_in_callback − cap_us)`: callback latency only ever *adds* to that
//! difference, so the minimum rejects it. The small leak lets the offset follow
//! slow inter-clock drift. Residual: a stable bias of ~the minimum MCPWM-ISR
//! latency (~1–2 µs) — constant, and far below the GPIO path's per-edge jitter.
//!
//! `esp-idf-hal` does not wrap MCPWM capture, so this calls the raw IDF driver
//! via `esp-idf-sys`.

use std::sync::atomic::{AtomicU32, Ordering};
use std::thread;
use std::time::Duration;

use portable_atomic::{AtomicI64, AtomicU64};

use esp_idf_svc::sys::*;
use tardis::clock_core::{
    pps_interval_plausible, PPS_COUNTER, PPS_GLITCHES, PPS_ISR_FIRED, PPS_LATEST_US,
};

/// PPS input pin (UEXT pin 5).
const PPS_GPIO: i32 = 16;

/// Max per-edge upward tracking of the cap→esp offset (µs). Lets the offset
/// follow slow inter-clock drift while still snapping down to low-latency
/// callback samples.
const OFFSET_LEAK_US: i64 = 2;

/// Capture-timer resolution (ticks/sec), filled in at install.
static RES_HZ: AtomicU32 = AtomicU32::new(0);
/// Count of processed capture events.
static CAP_COUNT: AtomicU32 = AtomicU32::new(0);
/// Previous raw (u32, wrapping) capture value, for delta accumulation.
static LAST_RAW: AtomicU32 = AtomicU32::new(0);
/// Monotonic 64-bit accumulation of capture ticks (u32 wraps every ~53.7 s).
static TOTAL_TICKS: AtomicU64 = AtomicU64::new(0);
/// Tracked offset (µs) mapping cap-time onto the `esp_timer` timeline.
static CAP_ESP_OFFSET: AtomicI64 = AtomicI64::new(0);

/// Capture event callback — runs in MCPWM ISR context. Converts the
/// hardware-latched edge to an `esp_timer`-aligned µs timestamp and publishes
/// it as the PPS anchor.
unsafe extern "C" fn on_cap(
    _chan: mcpwm_cap_channel_handle_t,
    edata: *const mcpwm_capture_event_data_t,
    _user: *mut core::ffi::c_void,
) -> bool {
    let res = RES_HZ.load(Ordering::Relaxed) as i64;
    if res == 0 {
        return false; // not initialised yet — skip (no count perturbation)
    }
    let raw = (*edata).cap_value;
    let now = esp_timer_get_time();

    // The callback is non-reentrant, so plain load/store is safe and lets us
    // leave all state untouched when we reject a glitch.
    let count = CAP_COUNT.load(Ordering::Relaxed);
    let prev = LAST_RAW.load(Ordering::Relaxed);

    // Glitch filter: drop edges that arrive implausibly soon after the last
    // accepted one (EMI / contact bounce). Measured against the last *accepted*
    // edge, so a glitch doesn't shift the reference for the next real edge.
    if count > 0 {
        let interval_us = raw.wrapping_sub(prev) as i64 * 1_000_000 / res;
        if !pps_interval_plausible(interval_us) {
            PPS_GLITCHES.fetch_add(1, Ordering::Relaxed);
            return false;
        }
    }

    // Accept this edge. 64-bit monotonic tick count (u32 capture value wraps).
    let total = if count == 0 {
        0
    } else {
        TOTAL_TICKS
            .load(Ordering::Relaxed)
            .wrapping_add(raw.wrapping_sub(prev) as u64)
    };
    TOTAL_TICKS.store(total, Ordering::Relaxed);
    LAST_RAW.store(raw, Ordering::Relaxed);
    CAP_COUNT.store(count + 1, Ordering::Relaxed);

    // Edge time in cap-derived µs (i128 to avoid overflow on long uptimes).
    let cap_us = (total as i128 * 1_000_000 / res as i128) as i64;

    // Leaky-minimum offset onto the esp_timer timeline.
    let off_sample = now - cap_us;
    let offset = if count == 0 {
        off_sample
    } else {
        let leaked = CAP_ESP_OFFSET.load(Ordering::Relaxed) + OFFSET_LEAK_US;
        if off_sample < leaked {
            off_sample
        } else {
            leaked
        }
    };
    CAP_ESP_OFFSET.store(offset, Ordering::Relaxed);

    // Publish the jitter-free anchor for the clock model.
    PPS_LATEST_US.store(cap_us + offset, Ordering::Release);
    PPS_COUNTER.fetch_add(1, Ordering::Release);
    PPS_ISR_FIRED.fetch_add(1, Ordering::Relaxed);
    false
}

fn check(err: esp_err_t, what: &str) -> anyhow::Result<()> {
    if err != ESP_OK {
        anyhow::bail!("{what} failed: esp_err {err}");
    }
    Ok(())
}

/// Stand up the MCPWM capture channel on GPIO16 as the PPS source.
pub fn install() -> anyhow::Result<()> {
    unsafe {
        let timer_cfg = mcpwm_capture_timer_config_t {
            group_id: 0,
            clk_src: soc_periph_mcpwm_capture_clk_src_t_MCPWM_CAPTURE_CLK_SRC_DEFAULT as _,
            resolution_hz: 80_000_000,
            flags: Default::default(),
        };
        let mut cap_timer: mcpwm_cap_timer_handle_t = core::ptr::null_mut();
        check(
            mcpwm_new_capture_timer(&timer_cfg, &mut cap_timer),
            "mcpwm_new_capture_timer",
        )?;

        // Resolution must be known before any edge is processed.
        let mut res = 0u32;
        check(
            mcpwm_capture_timer_get_resolution(cap_timer, &mut res),
            "capture_timer_get_resolution",
        )?;
        RES_HZ.store(res, Ordering::Release);

        let mut chan_cfg = mcpwm_capture_channel_config_t {
            gpio_num: PPS_GPIO,
            intr_priority: 0,
            prescale: 1,
            flags: Default::default(),
        };
        chan_cfg.flags.set_pos_edge(1); // rising edge only
        let mut chan: mcpwm_cap_channel_handle_t = core::ptr::null_mut();
        check(
            mcpwm_new_capture_channel(cap_timer, &chan_cfg, &mut chan),
            "mcpwm_new_capture_channel",
        )?;

        let cbs = mcpwm_capture_event_callbacks_t { on_cap: Some(on_cap) };
        check(
            mcpwm_capture_channel_register_event_callbacks(chan, &cbs, core::ptr::null_mut()),
            "register_event_callbacks",
        )?;
        check(
            mcpwm_capture_channel_enable(chan),
            "mcpwm_capture_channel_enable",
        )?;
        check(mcpwm_capture_timer_enable(cap_timer), "capture_timer_enable")?;
        check(mcpwm_capture_timer_start(cap_timer), "capture_timer_start")?;

        log::info!("PPS source: MCPWM hardware capture on GPIO{PPS_GPIO}, resolution {res} Hz");
        // Handles point at driver-owned objects; we never tear capture down.
    }

    spawn_diag();
    Ok(())
}

/// Light diagnostic: log the tracked cap→esp offset and capture count so the
/// timebase mapping can be sanity-checked in the field.
fn spawn_diag() {
    let _ = thread::Builder::new()
        .name("capdiag".into())
        .stack_size(4096)
        .spawn(|| loop {
            thread::sleep(Duration::from_secs(30));
            log::info!(
                "ppscap: edges={} offset={} us",
                CAP_COUNT.load(Ordering::Relaxed),
                CAP_ESP_OFFSET.load(Ordering::Relaxed)
            );
        });
}
