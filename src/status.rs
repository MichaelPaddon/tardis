#![cfg(target_os = "espidf")]
//! Periodic status logger.

use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use tardis::clock_core::ClockModel;

use crate::clock::{self, PPS_COUNTER, PPS_GLITCHES, PPS_ISR_FIRED, REQUESTS_SERVED};

pub fn spawn(clock_state: Arc<Mutex<ClockModel>>) -> anyhow::Result<()> {
    thread::Builder::new()
        .name("status".into())
        .stack_size(4 * 1024)
        .spawn(move || loop {
            thread::sleep(Duration::from_secs(10));
            log_once(&clock_state);
        })?;
    Ok(())
}

fn log_once(clock_state: &Arc<Mutex<ClockModel>>) {
    let model = match clock_state.lock() {
        Ok(g) => g,
        Err(p) => p.into_inner(),
    };
    let synced = clock::is_synchronized(&model);
    let pps_age_ms = clock::pps_age_us(&model)
        .map(|us| format!("{} ms", us / 1000))
        .unwrap_or_else(|| "n/a".into());
    // Root dispersion as milliseconds (NTP 16.16 short → ms): grows in holdover.
    let disp_ms = (clock::root_dispersion_short(&model) as u64 * 1000) >> 16;
    // Measured oscillator offset (ppm) and whether the estimate has converged.
    let (ppm, ppm_ok) = clock::frequency_ppm(&model);
    let pps_total = PPS_COUNTER.load(Ordering::Relaxed);
    let pps_isr = PPS_ISR_FIRED.load(Ordering::Relaxed);
    let glitches = PPS_GLITCHES.load(Ordering::Relaxed);
    let req = REQUESTS_SERVED.load(Ordering::Relaxed);
    log::info!(
        "status: sync={} fix={} sats={} pps_age={} disp={} ms freq={}{} ppm pps_total={} pps_isr={} glitches={} ntp_req={}",
        synced,
        model.fix_valid,
        model.satellites,
        pps_age_ms,
        disp_ms,
        ppm,
        if ppm_ok { "" } else { "?" },
        pps_total,
        pps_isr,
        glitches,
        req
    );
}
