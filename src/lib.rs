//! Tardis pure-logic library.
//!
//! Contains the platform-independent portions of the firmware: clock-model
//! arithmetic, NTP wire-format assembly, and NMEA sentence-to-unix-seconds
//! conversion. These modules carry no `esp-idf-svc` dependencies and are
//! exercised by host-side unit tests via `cargo hosttest`.
//!
//! The hardware shells (`clock.rs`, `ntp.rs`, `gps.rs`, `eth.rs`, `pps.rs`,
//! `mdns.rs`, `status.rs`, `main.rs`) live alongside in the binary crate and
//! delegate to these modules.

#![cfg_attr(not(target_os = "espidf"), allow(dead_code))]

pub mod clock_core;
pub mod naming;
pub mod ntp_wire;
pub mod nmea_parse;
pub mod ratelimit;

#[cfg(test)]
mod integration_tests {
    //! Cross-module integration: pair a clock → query NTP timestamp → assemble
    //! a server reply → verify byte-exact layout. Catches seam bugs that
    //! per-module tests miss (e.g. wrong epoch, swapped endian, off-by-one
    //! between fractional µs and NTP 32.32 conversion).

    use crate::clock_core::{ClockModel, NTP_UNIX_EPOCH_OFFSET};
    use crate::ntp_wire::{build_ntp_reply, NtpReplyInputs};

    #[test]
    fn end_to_end_synced_reply_bytes() {
        // Anchor: unix=1_700_000_000 at mono=1_000_000. Query mono=1_500_000
        // (anchor + 500_000 µs) and assemble a server reply. We expect:
        //   T2 NTP timestamp seconds  = (1_700_000_000 + NTP_UNIX_EPOCH_OFFSET)
        //   T2 NTP timestamp fraction = 0x8000_0000  (half-second)
        let mut model = ClockModel::new();
        assert!(model.pair_with_pps(1_700_000_000, 1_050_000, 1, 1_000_000));

        let query_mono = 1_500_000i64;
        let t2_ntp = model.ntp_at_monotonic(query_mono).expect("synced");
        let ref_ntp = model.reference_ntp().expect("synced");
        let root_dispersion = model.root_dispersion_short_at(query_mono);

        let originate = [0xDE, 0xAD, 0xBE, 0xEF, 0x12, 0x34, 0x56, 0x78];
        let reply = build_ntp_reply(&NtpReplyInputs {
            originate_ts: originate,
            client_poll: 6,
            t2_ntp,
            t4_ntp: t2_ntp, // same here for the test
            ref_ntp,
            synced: true,
            root_dispersion,
        });

        // Header bytes.
        assert_eq!(reply[0], 0x24, "LI=0 VN=4 Mode=4");
        assert_eq!(reply[1], 0x01, "Stratum=1");
        assert_eq!(reply[2], 6, "Poll echoed");
        assert_eq!(reply[3], (-20i8) as u8, "Precision=-20");
        assert_eq!(&reply[12..16], b"GPS\0", "RefID");

        // Compute the expected receive-timestamp bytes from first principles
        // (so this test fails if epoch arithmetic or endianness regresses).
        let expected_secs: u64 = 1_700_000_000u64 + NTP_UNIX_EPOCH_OFFSET;
        let expected_frac: u64 = 0x8000_0000; // exactly 0.5 s
        let expected_ntp: u64 = (expected_secs << 32) | expected_frac;
        assert_eq!(
            &reply[32..40],
            &expected_ntp.to_be_bytes(),
            "T2 (Receive Timestamp) byte layout"
        );

        // Originate must be byte-identical to client's Transmit Timestamp.
        assert_eq!(&reply[24..32], &originate);

        // Reference Timestamp = anchor unix seconds (no fraction) encoded
        // as NTP big-endian.
        let expected_ref: u64 = (1_700_000_000u64 + NTP_UNIX_EPOCH_OFFSET) << 32;
        assert_eq!(&reply[16..24], &expected_ref.to_be_bytes(), "RefTS");
    }
}
