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
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use esp_idf_svc::sys::{esp_restart, esp_task_wdt_add, esp_task_wdt_reset};
use tardis::clock_core::{ClockModel, VALID_RMC};

use crate::clock;

/// Heartbeats, bumped once per iteration by the monitored loops.
pub static NTP_BEAT: AtomicU32 = AtomicU32::new(0);
pub static NMEA_BEAT: AtomicU32 = AtomicU32::new(0);

/// How often the supervisor checks liveness and feeds the watchdog. Must be well
/// under the TWDT timeout (default 5 s).
const CHECK_INTERVAL: Duration = Duration::from_secs(2);
/// Consecutive checks with no heartbeat progress before declaring a hang
/// (~30 s). Generous, so transient scheduling never triggers a false reboot.
const STALL_CHECKS: u32 = 15;

/// Reboot if the GPS keeps delivering valid fixes (VALID_RMC advancing) yet we
/// stay unsynchronized for this long (~10 min — far beyond the 60 s holdover, so
/// a brief glitch never trips it). This is the catch-all for *stuck-despite-fix*
/// faults that no heartbeat sees: a wedged capture ISR (PPS frozen), a UART that
/// streams parseable RMC but never pairs, a persistent pairing-window miss, or
/// any future pairing bug. A reboot recovers all of them. Crucially, if the GPS
/// goes quiet (genuine signal loss) VALID_RMC freezes, so this never fires — that
/// case is graceful holdover, not a reboot.
const SYNC_LOST_REBOOT: Duration = Duration::from_secs(600);

pub fn spawn(clock: Arc<Mutex<ClockModel>>) -> anyhow::Result<()> {
    thread::Builder::new()
        .name("supervise".into())
        .stack_size(4096)
        .spawn(move || supervisor_loop(clock))?;
    Ok(())
}

fn supervisor_loop(clock: Arc<Mutex<ClockModel>>) {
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

    // State for the stuck-despite-fix watchdog.
    let mut last_valid_rmc = VALID_RMC.load(Ordering::Relaxed);
    let mut unsynced_with_fix = Duration::ZERO;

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

        // Stuck-despite-fix: the GPS is giving us valid time (VALID_RMC advanced)
        // but we are still not synchronized. Accumulate; if it persists past the
        // budget, the pairing path is wedged — reboot to recover. A frozen
        // VALID_RMC (no valid fix) resets the timer, so genuine signal loss falls
        // through to holdover instead.
        let valid_rmc = VALID_RMC.load(Ordering::Relaxed);
        let rmc_flowing = valid_rmc != last_valid_rmc;
        last_valid_rmc = valid_rmc;
        let synced = {
            let model = clock::lock(&clock);
            clock::is_synchronized(&model)
        };
        if rmc_flowing && !synced {
            unsynced_with_fix += CHECK_INTERVAL;
            if unsynced_with_fix >= SYNC_LOST_REBOOT {
                log::error!(
                    "supervisor: GPS fix present but unsynchronized for {}s — rebooting",
                    unsynced_with_fix.as_secs()
                );
                unsafe { esp_restart() };
            }
        } else {
            unsynced_with_fix = Duration::ZERO;
        }
    }
}
