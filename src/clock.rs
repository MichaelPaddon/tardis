//! Hardware shell over the pure clock arithmetic in [`tardis::clock_core`].
//!
//! Holds the PPS atomics that the ISR writes, and provides convenience
//! wrappers that read `esp_timer_get_time()` and delegate to the pure `_at`
//! methods. Also owns `discipline_kernel`, which is the only method that
//! touches the kernel wallclock via `settimeofday`/`adjtime`.

#![cfg(target_os = "espidf")]

use core::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, MutexGuard};

use esp_idf_svc::sys::{
    adjtime, esp_timer_get_time, gettimeofday, settimeofday, timeval, timezone,
};

pub use tardis::clock_core::{
    ClockModel, IMPLAUSIBLE_DATE, KOD_SENT, PPS_COUNTER, PPS_GLITCHES, PPS_ISR_FIRED, PPS_LATEST_US,
    REQUESTS_SERVED, VALID_RMC,
};

/// Has `discipline_kernel` ever stepped the kernel wallclock? After the first
/// step we never *step* again — only slew (gradually, via `adjtime`) in either
/// direction, so the kernel clock can correct a kernel-ahead error too.
static KERNEL_STEPPED: AtomicBool = AtomicBool::new(false);

/// Cap on a single slew adjustment (µs). `adjtime` applies the offset gradually,
/// so a bound just limits how far one disciplining cycle can pull the kernel
/// clock if the model ever reports a bad time; legitimate post-step deltas are
/// sub-millisecond and never reach this.
const MAX_SLEW_US: i64 = 500_000;

/// Lock the shared clock model, recovering the guard if the mutex was poisoned
/// (a panic in one thread must not wedge the time service).
pub fn lock(clock: &Mutex<ClockModel>) -> MutexGuard<'_, ClockModel> {
    clock.lock().unwrap_or_else(|p| p.into_inner())
}

/// Publish an accepted PPS edge (`esp_timer` µs) to the clock model's atomics.
/// Shared by both edge sources — the hardware capture (`pps_capture`) and the
/// software GPIO ISR fallback (`pps`).
pub fn publish_pps_edge(esp_us: i64) {
    PPS_LATEST_US.store(esp_us, Ordering::Release);
    PPS_COUNTER.fetch_add(1, Ordering::Release);
    PPS_ISR_FIRED.fetch_add(1, Ordering::Relaxed);
}

/// Read live PPS atomics and try to pair the supplied NMEA timestamp.
pub fn pair(model: &mut ClockModel, unix_seconds: i64, recv_monotonic_us: i64) -> bool {
    let pps_counter = PPS_COUNTER.load(Ordering::Acquire);
    let pps_us = PPS_LATEST_US.load(Ordering::Acquire);
    model.pair_with_pps(unix_seconds, recv_monotonic_us, pps_counter, pps_us)
}

/// Convenience wrapper: microseconds since the latest PPS edge.
pub fn pps_age_us(model: &ClockModel) -> Option<i64> {
    let now_us = unsafe { esp_timer_get_time() };
    model.pps_age_at(now_us)
}

/// Convenience wrapper: are we serving (fresh lock or within holdover)?
pub fn is_synchronized(model: &ClockModel) -> bool {
    let now_us = unsafe { esp_timer_get_time() };
    model.is_synchronized_at(now_us)
}

/// Convenience wrapper: current advertised root dispersion (NTP 16.16 short).
pub fn root_dispersion_short(model: &ClockModel) -> u32 {
    let now_us = unsafe { esp_timer_get_time() };
    model.root_dispersion_short_at(now_us)
}

/// Measured local-oscillator frequency offset (signed ppm), and whether the
/// estimate has converged. Diagnostic for the status log.
pub fn frequency_ppm(model: &ClockModel) -> (i64, bool) {
    (model.frequency_ppm(), model.freq_converged())
}

/// Discipline the kernel wallclock toward the model: one initial step on the
/// first call if the kernel is more than a second out, thereafter a bounded
/// `adjtime` slew (forward *or* backward — `adjtime` never jumps, so backward
/// correction stays monotonic by slowing the clock rather than stepping it).
pub fn discipline_kernel(model: &mut ClockModel) {
    let now_us = unsafe { esp_timer_get_time() };
    let Some((model_secs, model_frac_us)) = model.now_unix_at(now_us) else {
        return;
    };

    let mut kernel_tv = timeval {
        tv_sec: 0,
        tv_usec: 0,
    };
    let r = unsafe { gettimeofday(&mut kernel_tv, core::ptr::null_mut::<core::ffi::c_void>()) };
    if r != 0 {
        return;
    }

    let kernel_secs = kernel_tv.tv_sec as i64;
    let kernel_us = kernel_tv.tv_usec as i64;
    let delta_us =
        (model_secs - kernel_secs) * 1_000_000 + (model_frac_us as i64 - kernel_us);

    if !KERNEL_STEPPED.load(Ordering::Acquire) {
        if delta_us.abs() > 1_000_000 {
            let tv = timeval {
                tv_sec: model_secs as _,
                tv_usec: model_frac_us as _,
            };
            unsafe {
                settimeofday(&tv, core::ptr::null::<timezone>());
            }
        }
        KERNEL_STEPPED.store(true, Ordering::Release);
        return;
    }

    // After the initial step, slew toward the model in either direction.
    // adjtime applies the offset gradually (it never steps), so a backward
    // correction just slows the clock — monotonic. Bound the per-cycle pull so a
    // single bad model reading can't yank the kernel clock far.
    if delta_us != 0 {
        let bounded = delta_us.clamp(-MAX_SLEW_US, MAX_SLEW_US);
        let tv = timeval {
            tv_sec: (bounded / 1_000_000) as _,
            tv_usec: (bounded % 1_000_000) as _,
        };
        unsafe {
            adjtime(&tv, core::ptr::null_mut::<timeval>());
        }
    }
}
