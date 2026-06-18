#![cfg(target_os = "espidf")]
//! mDNS responder. Hostname "ntp" → `ntp.local`, advertising `_ntp._udp` on 123.

use esp_idf_svc::mdns::EspMdns;

pub fn start() -> anyhow::Result<EspMdns> {
    let mut mdns = EspMdns::take()?;
    mdns.set_hostname("ntp")?;
    mdns.set_instance_name("Tardis Stratum-1 NTP")?;
    mdns.add_service(Some("Tardis"), "_ntp", "_udp", 123, &[("source", "GPS")])?;
    log::info!("mDNS: ntp.local, _ntp._udp on port 123");
    Ok(mdns)
}
