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
//! `cap_us + offset`, where `offset` is the **minimum of `(esp_read_in_callback
//! − cap_us)` over a sliding window** of recent edges: callback latency only
//! ever *adds* to that difference, so the per-window minimum rejects it, while
//! recomputing the minimum each window lets the offset track inter-clock drift
//! in **either** direction (an earlier leaky-min could only chase upward drift
//! at a fixed cap, and would lag — and eventually break pairing — if the clocks
//! ever drifted apart faster than the leak). Residual: a stable bias of ~the
//! minimum MCPWM-ISR latency (~1–2 µs) — far below the GPIO path's per-edge
//! jitter — with µs-scale steps at most once per window.
//!
//! `esp-idf-hal` does not wrap MCPWM capture, so this calls the raw IDF driver
//! via `esp-idf-sys`.

use std::sync::atomic::{AtomicU32, Ordering};
use std::thread;
use std::time::Duration;

use portable_atomic::{AtomicI64, AtomicU64};

use esp_idf_svc::sys::*;
use tardis::clock_core::{pps_interval_plausible, PPS_GLITCHES};

use crate::clock;

/// PPS input pin (UEXT pin 5).
const PPS_GPIO: i32 = 16;

/// Window length (edges ≈ seconds) over which the cap→esp offset is the minimum
/// latency sample. Each window the offset is recomputed from scratch, so it
/// tracks inter-clock drift in both directions; ~64 s is long enough to almost
/// always capture a near-zero-latency edge yet short enough that the offset
/// stays current.
const OFFSET_WINDOW: u32 = 64;

/// Capture-timer resolution (ticks/sec), filled in at install.
static RES_HZ: AtomicU32 = AtomicU32::new(0);
/// Count of processed capture events.
static CAP_COUNT: AtomicU32 = AtomicU32::new(0);
/// Previous raw (u32, wrapping) capture value, for delta accumulation.
static LAST_RAW: AtomicU32 = AtomicU32::new(0);
/// Monotonic 64-bit accumulation of capture ticks (u32 wraps every ~53.7 s).
static TOTAL_TICKS: AtomicU64 = AtomicU64::new(0);
/// Committed offset (µs) mapping cap-time onto the `esp_timer` timeline — the
/// minimum latency sample from the *previous* full window, used for publishing.
static CAP_ESP_OFFSET: AtomicI64 = AtomicI64::new(0);
/// Running minimum latency sample within the window currently being filled.
static CAP_OFF_WIN_MIN: AtomicI64 = AtomicI64::new(0);
/// Edges accumulated into the current offset window.
static CAP_OFF_WIN_CNT: AtomicU32 = AtomicU32::new(0);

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

    // Windowed-minimum offset onto the esp_timer timeline. Track the minimum
    // latency sample over OFFSET_WINDOW edges; at the end of each window commit
    // it as the published offset and start a fresh window from this sample. The
    // first edge seeds both the committed offset and the new window.
    let off_sample = now - cap_us;
    if count == 0 {
        CAP_ESP_OFFSET.store(off_sample, Ordering::Relaxed);
        CAP_OFF_WIN_MIN.store(off_sample, Ordering::Relaxed);
        CAP_OFF_WIN_CNT.store(0, Ordering::Relaxed);
    } else {
        let win_min = CAP_OFF_WIN_MIN.load(Ordering::Relaxed).min(off_sample);
        let win_cnt = CAP_OFF_WIN_CNT.load(Ordering::Relaxed) + 1;
        if win_cnt >= OFFSET_WINDOW {
            CAP_ESP_OFFSET.store(win_min, Ordering::Relaxed); // commit window min
            CAP_OFF_WIN_MIN.store(off_sample, Ordering::Relaxed); // start next window
            CAP_OFF_WIN_CNT.store(0, Ordering::Relaxed);
        } else {
            CAP_OFF_WIN_MIN.store(win_min, Ordering::Relaxed);
            CAP_OFF_WIN_CNT.store(win_cnt, Ordering::Relaxed);
        }
    }
    let offset = CAP_ESP_OFFSET.load(Ordering::Relaxed);

    // Publish the jitter-free anchor for the clock model.
    clock::publish_pps_edge(cap_us + offset);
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

        let cbs = mcpwm_capture_event_callbacks_t {
            on_cap: Some(on_cap),
        };
        check(
            mcpwm_capture_channel_register_event_callbacks(chan, &cbs, core::ptr::null_mut()),
            "register_event_callbacks",
        )?;
        check(
            mcpwm_capture_channel_enable(chan),
            "mcpwm_capture_channel_enable",
        )?;
        check(
            mcpwm_capture_timer_enable(cap_timer),
            "capture_timer_enable",
        )?;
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
