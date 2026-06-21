#![cfg(target_os = "espidf")]
//! mDNS responder. Advertises `<hostname>.local` and an `_ntp._udp` service, and
//! publishes live device health in that service's TXT record (refreshed every
//! 30 s). This reuses the already-running mDNS responder — no new inbound
//! listener — so health is visible over the LAN with `avahi-browse -rt _ntp._udp`
//! (or any zeroconf browser). Note: mDNS TXT is resolver-cached, so values may
//! read stale until their TTL expires — fine for a glance, not for fast polling.

use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use esp_idf_svc::mdns::EspMdns;
use esp_idf_svc::sys::esp_timer_get_time;
use tardis::clock_core::ClockModel;

use crate::clock::{self, IMPLAUSIBLE_DATE, KOD_SENT, PPS_GLITCHES, REQUESTS_SERVED};

const TXT_REFRESH: Duration = Duration::from_secs(30);

pub fn start(hostname: &str, clock: Arc<Mutex<ClockModel>>) -> anyhow::Result<()> {
    let mut mdns = EspMdns::take()?;
    mdns.set_hostname(hostname)?;
    let instance = format!("{hostname} (Stratum-1 NTP)");
    mdns.set_instance_name(&instance)?;
    mdns.add_service(Some(&instance), "_ntp", "_udp", 123, &[("source", "GPS")])?;
    log::info!("mDNS: {hostname}.local, _ntp._udp on port 123");

    // The updater thread owns the EspMdns handle (keeping the responder alive)
    // and refreshes the TXT record with current health. First update is
    // immediate so the fields populate within seconds.
    thread::Builder::new()
        .name("mdns".into())
        .stack_size(4096)
        .spawn(move || loop {
            let pairs = health_txt(&clock);
            let refs: Vec<(&str, &str)> = pairs.iter().map(|(k, v)| (*k, v.as_str())).collect();
            if let Err(e) = mdns.set_service_txt("_ntp", "_udp", &refs) {
                log::warn!("mDNS TXT update failed: {e:?}");
            }
            thread::sleep(TXT_REFRESH);
        })?;
    Ok(())
}

/// Snapshot the same health fields the status log reports, as mDNS TXT pairs.
fn health_txt(clock: &Arc<Mutex<ClockModel>>) -> Vec<(&'static str, String)> {
    let (synced, fix, sats, disp_us, ppm, pps_age_ms) = {
        let model = clock::lock(clock);
        let synced = clock::is_synchronized(&model);
        let disp_us = (clock::root_dispersion_short(&model) as u64 * 1_000_000) >> 16;
        let (ppm, _converged) = clock::frequency_ppm(&model);
        let pps_age_ms = clock::pps_age_us(&model)
            .map(|us| (us / 1000).to_string())
            .unwrap_or_else(|| "n/a".into());
        (
            synced,
            model.fix_valid,
            model.satellites,
            disp_us,
            ppm,
            pps_age_ms,
        )
    };
    let up_s = unsafe { esp_timer_get_time() } / 1_000_000;

    vec![
        ("source", "GPS".to_string()),
        ("sync", synced.to_string()),
        ("stratum", (if synced { "1" } else { "16" }).to_string()),
        ("fix", fix.to_string()),
        ("sats", sats.to_string()),
        ("disp_us", disp_us.to_string()),
        ("ppm", ppm.to_string()),
        ("pps_age_ms", pps_age_ms),
        ("glitches", PPS_GLITCHES.load(Ordering::Relaxed).to_string()),
        (
            "ntp_req",
            REQUESTS_SERVED.load(Ordering::Relaxed).to_string(),
        ),
        ("kod", KOD_SENT.load(Ordering::Relaxed).to_string()),
        (
            "bad_date",
            IMPLAUSIBLE_DATE.load(Ordering::Relaxed).to_string(),
        ),
        ("up_s", up_s.to_string()),
    ]
}
