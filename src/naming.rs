//! Device-name resolution (pure logic). The hardware shell in `main.rs` reads
//! the optional NVS override and the MAC, then delegates here.

/// Resolve the device name: an explicit override (e.g. from NVS), trimmed and
/// non-empty, is used **verbatim** as the exact name; otherwise auto-generate a
/// unique `ntp-<mac6>` from the low three MAC octets.
pub fn resolve_name(override_name: Option<&str>, mac: [u8; 6]) -> String {
    if let Some(name) = override_name {
        let name = name.trim();
        if !name.is_empty() {
            return name.to_string(); // operator's exact choice, used as-is
        }
    }
    auto_name(mac)
}

/// Auto name from the low three MAC octets, e.g. `ntp-4ef63f`.
pub fn auto_name(mac: [u8; 6]) -> String {
    format!("ntp-{:02x}{:02x}{:02x}", mac[3], mac[4], mac[5])
}

#[cfg(test)]
mod tests {
    use super::*;

    const MAC: [u8; 6] = [0x00, 0x11, 0x22, 0x4e, 0xf6, 0x3f];

    #[test]
    fn auto_name_uses_ntp_prefix_and_low_octets() {
        assert_eq!(auto_name(MAC), "ntp-4ef63f");
    }

    #[test]
    fn override_used_verbatim() {
        assert_eq!(resolve_name(Some("rack3-gps"), MAC), "rack3-gps");
    }

    #[test]
    fn override_is_trimmed() {
        assert_eq!(resolve_name(Some("  rack3-gps \n"), MAC), "rack3-gps");
    }

    #[test]
    fn empty_or_whitespace_override_falls_back_to_auto() {
        assert_eq!(resolve_name(Some(""), MAC), "ntp-4ef63f");
        assert_eq!(resolve_name(Some("   "), MAC), "ntp-4ef63f");
    }

    #[test]
    fn no_override_falls_back_to_auto() {
        assert_eq!(resolve_name(None, MAC), "ntp-4ef63f");
    }
}
