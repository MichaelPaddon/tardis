#![cfg(target_os = "espidf")]
//! Liveness supervisor backed by the ESP-IDF Task Watchdog (TWDT).
//!
//! Panics already reboot the device (the build is `panic_abort`), so the gap
//! this closes is a silent *hang*: a thread that's alive but wedged (deadlock,
//! stuck driver) stops doing its job without crashing. Each monitored loop bumps
//! a heartbeat counter; this supervisor reboots if one stops advancing.
//!
//! The supervisor subscribes *itself* to the TWDT and feeds it every cycle, so
//! if the supervisor hangs the watchdog reboots us as a backstop.
//!
//! PPS stalls (GPS signal loss) are intentionally NOT monitored here — oscillator
//! holdover handles those gracefully, and rebooting would discard the lock.

use core::sync::atomic::{AtomicU32, Ordering};
use std::thread;
use std::time::Duration;

use esp_idf_svc::sys::{esp_restart, esp_task_wdt_add, esp_task_wdt_reset};

/// Heartbeats, bumped once per iteration by the monitored loops.
pub static NTP_BEAT: AtomicU32 = AtomicU32::new(0);
pub static NMEA_BEAT: AtomicU32 = AtomicU32::new(0);

/// How often the supervisor checks liveness and feeds the watchdog. Must be well
/// under the TWDT timeout (default 5 s).
const CHECK_INTERVAL: Duration = Duration::from_secs(2);
/// Consecutive checks with no heartbeat progress before declaring a hang
/// (~30 s). Generous, so transient scheduling never triggers a false reboot.
const STALL_CHECKS: u32 = 15;

pub fn spawn() -> anyhow::Result<()> {
    thread::Builder::new()
        .name("supervise".into())
        .stack_size(4096)
        .spawn(supervisor_loop)?;
    Ok(())
}

fn supervisor_loop() {
    // Subscribe the current task to the watchdog (NULL = current task). The TWDT
    // is auto-initialised by default; if subscription fails we still run the
    // heartbeat checks, just without the self-protection backstop.
    let r = unsafe { esp_task_wdt_add(core::ptr::null_mut()) };
    if r == 0 {
        log::info!("supervisor: watchdog-monitored; checking thread liveness");
    } else {
        log::warn!("supervisor: esp_task_wdt_add returned {r}; running unguarded");
    }

    const N: usize = 2;
    let monitored: [(&str, &AtomicU32); N] = [("ntp", &NTP_BEAT), ("nmea", &NMEA_BEAT)];
    let mut last = [0u32; N];
    let mut stalled = [0u32; N];
    for (i, (_, beat)) in monitored.iter().enumerate() {
        last[i] = beat.load(Ordering::Relaxed);
    }

    loop {
        thread::sleep(CHECK_INTERVAL);
        unsafe { esp_task_wdt_reset() };

        for (i, (name, beat)) in monitored.iter().enumerate() {
            let now = beat.load(Ordering::Relaxed);
            if now == last[i] {
                stalled[i] += 1;
                if stalled[i] >= STALL_CHECKS {
                    log::error!("supervisor: '{name}' thread stalled — rebooting");
                    unsafe { esp_restart() };
                }
            } else {
                stalled[i] = 0;
                last[i] = now;
            }
        }
    }
}
