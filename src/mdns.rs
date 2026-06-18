#![cfg(target_os = "espidf")]
//! mDNS responder. Hostname `<hostname>` → `<hostname>.local`, advertising
//! `_ntp._udp` on 123. Clients browse the `_ntp._udp` service type to discover
//! every unit on the network; the per-device instance name keeps them distinct.

use esp_idf_svc::mdns::EspMdns;

pub fn start(hostname: &str) -> anyhow::Result<EspMdns> {
    let mut mdns = EspMdns::take()?;
    mdns.set_hostname(hostname)?;
    let instance = format!("{hostname} (Stratum-1 NTP)");
    mdns.set_instance_name(&instance)?;
    mdns.add_service(Some(&instance), "_ntp", "_udp", 123, &[("source", "GPS")])?;
    log::info!("mDNS: {hostname}.local, _ntp._udp on port 123");
    Ok(mdns)
}
