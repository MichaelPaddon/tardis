#[cfg(target_os = "espidf")]
mod clock;
#[cfg(target_os = "espidf")]
mod eth;
#[cfg(target_os = "espidf")]
mod gps;
#[cfg(target_os = "espidf")]
mod mdns;
#[cfg(target_os = "espidf")]
mod ntp;
#[cfg(target_os = "espidf")]
mod pps;
#[cfg(target_os = "espidf")]
mod pps_capture;
#[cfg(target_os = "espidf")]
mod status;
#[cfg(target_os = "espidf")]
mod supervise;

#[cfg(not(target_os = "espidf"))]
fn main() {
    eprintln!("Tardis is ESP32 firmware. Build with --target xtensa-esp32-espidf.");
    std::process::exit(1);
}

#[cfg(target_os = "espidf")]
fn main() -> anyhow::Result<()> {
    use std::sync::{Arc, Mutex};

    use esp_idf_svc::eventloop::EspSystemEventLoop;
    use esp_idf_svc::hal::peripherals::Peripherals;
    use esp_idf_svc::nvs::EspDefaultNvsPartition;
    use tardis::clock_core::ClockModel;

    // Link runtime patches and wire the `log` crate to ESP's logger.
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    log::info!("Tardis: Stratum-1 NTP/SNTP server starting");
    log::info!("Reset reason: {}", reset_reason_str());

    let peripherals = Peripherals::take()?;
    let sysloop = EspSystemEventLoop::take()?;

    // Device name: an explicit name provisioned in NVS (namespace "tardis", key
    // "device_name") is used verbatim; otherwise auto-generate "ntp-<mac>" from
    // the Ethernet MAC so units never collide on one network. NVS is read-only
    // here and entirely optional — take() failing just means the auto name.
    let nvs = EspDefaultNvsPartition::take().ok();
    let hostname = device_name(nvs.as_ref());
    log::info!("Device name: {hostname}");

    // Bring up Ethernet + IPv4 (DHCP) + IPv6 (link-local + SLAAC + DHCPv6 stateless).
    let eth_pins = eth::EthPins {
        mac: peripherals.mac,
        gpio17: peripherals.pins.gpio17,
        gpio25: peripherals.pins.gpio25,
        gpio26: peripherals.pins.gpio26,
        gpio27: peripherals.pins.gpio27,
        gpio23: peripherals.pins.gpio23,
        gpio22: peripherals.pins.gpio22,
        gpio21: peripherals.pins.gpio21,
        gpio19: peripherals.pins.gpio19,
        gpio18: peripherals.pins.gpio18,
        gpio12: peripherals.pins.gpio12,
    };
    let eth_state = eth::bring_up(eth_pins, sysloop, &hostname)?;
    core::mem::forget(eth_state);

    // Shared clock model.
    let clock = Arc::new(Mutex::new(ClockModel::new()));

    // mDNS: <hostname>.local + live device health in the _ntp._udp TXT record.
    // The updater thread owns the mDNS handle, so no forget is needed.
    mdns::start(&hostname, clock.clone())?;

    // PPS on GPIO16 (UEXT pin 5). Prefer hardware MCPWM capture (jitter-free
    // edge timestamps); fall back to the software GPIO ISR if capture init
    // fails, so the time server still works on any hardware quirk.
    match pps_capture::install() {
        Ok(()) => drop(peripherals.pins.gpio16),
        Err(e) => {
            log::warn!("HW PPS capture unavailable ({e:?}); using software GPIO ISR");
            pps::install(peripherals.pins.gpio16)?;
        }
    }

    // Spawn NMEA reader (UART1, RX=GPIO36, TX=GPIO4).
    gps::spawn(
        peripherals.uart1,
        peripherals.pins.gpio36,
        peripherals.pins.gpio4,
        clock.clone(),
    )?;

    // NTP server (dual-stack on [::]:123).
    ntp::spawn(clock.clone())?;

    // Periodic status log.
    status::spawn(clock.clone())?;

    // Liveness supervisor + Task Watchdog (reboots on a thread hang, or if the
    // GPS keeps a fix yet we stay unsynchronized — a wedged pairing path).
    supervise::spawn(clock.clone())?;

    log::info!("Tardis: all subsystems up; main thread idle.");
    loop {
        std::thread::sleep(std::time::Duration::from_secs(3600));
    }
}

/// Human-readable reason for the most recent reset. Useful for diagnosing
/// reboots — notably the supervisor/Task-Watchdog ones (panic / task watchdog).
#[cfg(target_os = "espidf")]
fn reset_reason_str() -> &'static str {
    use esp_idf_svc::sys::*;
    #[allow(non_upper_case_globals)]
    match unsafe { esp_reset_reason() } {
        esp_reset_reason_t_ESP_RST_POWERON => "power-on",
        esp_reset_reason_t_ESP_RST_SW => "software",
        esp_reset_reason_t_ESP_RST_PANIC => "panic",
        esp_reset_reason_t_ESP_RST_INT_WDT => "interrupt watchdog",
        esp_reset_reason_t_ESP_RST_TASK_WDT => "task watchdog",
        esp_reset_reason_t_ESP_RST_WDT => "other watchdog",
        esp_reset_reason_t_ESP_RST_BROWNOUT => "brownout",
        esp_reset_reason_t_ESP_RST_EXT => "external",
        esp_reset_reason_t_ESP_RST_DEEPSLEEP => "deep-sleep wake",
        _ => "unknown",
    }
}

/// Resolve the device name. A non-empty string provisioned in NVS (namespace
/// `tardis`, key `device_name`) is used verbatim; otherwise auto-generate
/// `ntp-<mac>` from the low three Ethernet-MAC octets. Every failure path
/// (no partition, namespace absent, read error) degrades to the auto name.
#[cfg(target_os = "espidf")]
fn device_name(nvs: Option<&esp_idf_svc::nvs::EspDefaultNvsPartition>) -> String {
    use esp_idf_svc::nvs::EspNvs;
    use esp_idf_svc::sys::{esp_mac_type_t_ESP_MAC_ETH, esp_read_mac};

    let mut mac = [0u8; 6];
    unsafe { esp_read_mac(mac.as_mut_ptr(), esp_mac_type_t_ESP_MAC_ETH) };

    let mut buf = [0u8; 64];
    let override_name = nvs.and_then(|p| {
        EspNvs::new(p.clone(), "tardis", false).ok().and_then(|ns| {
            ns.get_str("device_name", &mut buf)
                .ok()
                .flatten()
                .map(str::to_string)
        })
    });

    tardis::naming::resolve_name(override_name.as_deref(), mac)
}
