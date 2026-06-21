//! NTP/SNTPv4 server-response wire-format assembly (pure).
//!
//! Builds a 48-byte server (Mode 4) reply per RFC 5905 §7.3.

pub const NTP_PACKET_LEN: usize = 48;
const REFID_GPS: [u8; 4] = *b"GPS\0";

/// Inputs needed to assemble an NTP server response.
#[derive(Debug, Clone, Copy)]
pub struct NtpReplyInputs {
    /// Client's Transmit Timestamp (bytes 40–47 of the request) → echoes into
    /// the response's Originate Timestamp field unchanged.
    pub originate_ts: [u8; 8],
    /// Client's Poll field — we echo back, clamped to [4, 10].
    pub client_poll: i8,
    /// T2: NTP timestamp captured immediately after `recv_from`.
    pub t2_ntp: u64,
    /// T4: NTP timestamp captured immediately before `send_to`.
    pub t4_ntp: u64,
    /// Reference Timestamp — NTP encoding of our last PPS pairing.
    pub ref_ntp: u64,
    /// Are we synchronized (incl. oscillator holdover)? Drives LI / Stratum / RefID.
    pub synced: bool,
    /// Root Dispersion (NTP 16.16 fixed-point seconds), computed by the caller
    /// — small when freshly PPS-locked, growing during holdover, large when
    /// unsynchronized. Written verbatim to bytes 8–11.
    pub root_dispersion: u32,
}

/// Assemble the 48-byte NTP server response.
pub fn build_ntp_reply(inputs: &NtpReplyInputs) -> [u8; NTP_PACKET_LEN] {
    let mut reply = [0u8; NTP_PACKET_LEN];

    // Byte 0: LI(2) | VN(3) | Mode(3). VN=4, Mode=4 (server).
    // LI = 0 when synced, 3 (unsynchronized) when not.
    let li: u8 = if inputs.synced { 0 } else { 3 };
    reply[0] = (li << 6) | (4 << 3) | 4;

    // Byte 1: Stratum. 1 for primary (synced), 16 (unsynchronized) otherwise.
    reply[1] = if inputs.synced { 1 } else { 16 };

    // Byte 2: Poll, clamped to [4, 10].
    reply[2] = inputs.client_poll.clamp(4, 10) as u8;

    // Byte 3: Precision = -20 (≈ 1 µs) in two's complement.
    reply[3] = (-20i8) as u8;

    // Bytes 4-7: Root Delay (16.16 fixed) — 0 for direct GPS.
    // Bytes 8-11: Root Dispersion — supplied by the caller (grows in holdover).
    reply[8..12].copy_from_slice(&inputs.root_dispersion.to_be_bytes());

    // Bytes 12-15: Reference ID. ASCII "GPS\0" when synced; zeros otherwise.
    if inputs.synced {
        reply[12..16].copy_from_slice(&REFID_GPS);
    }

    // Bytes 16-23: Reference Timestamp.
    reply[16..24].copy_from_slice(&inputs.ref_ntp.to_be_bytes());

    // Bytes 24-31: Originate Timestamp (echo of client's Transmit Timestamp).
    reply[24..32].copy_from_slice(&inputs.originate_ts);

    // Bytes 32-39: Receive Timestamp (T2).
    reply[32..40].copy_from_slice(&inputs.t2_ntp.to_be_bytes());

    // Bytes 40-47: Transmit Timestamp (T4).
    reply[40..48].copy_from_slice(&inputs.t4_ntp.to_be_bytes());

    reply
}

/// Assemble a Kiss-o'-Death (KoD) reply (RFC 5905 §7.4): a Mode-4 server packet
/// with **stratum 0** and a 4-character ASCII kiss code in the Reference ID
/// field. We send `RATE` to tell an over-eager client to back off its polling.
/// Only the client's Transmit Timestamp is echoed (as Originate); the other
/// timestamps are left zero, which is normal for a KoD.
pub fn build_kod_reply(originate_ts: [u8; 8], code: [u8; 4]) -> [u8; NTP_PACKET_LEN] {
    let mut reply = [0u8; NTP_PACKET_LEN];
    // LI=0, VN=4, Mode=4 (server).
    reply[0] = (4 << 3) | 4;
    // Stratum 0 = "kiss-o'-death"; the client reads bytes 12-15 as the kiss code.
    reply[1] = 0;
    reply[3] = (-20i8) as u8; // precision, harmless
    reply[12..16].copy_from_slice(&code);
    reply[24..32].copy_from_slice(&originate_ts);
    reply
}

/// The `RATE` kiss code: "rate exceeded, reduce polling interval".
pub const KISS_RATE: [u8; 4] = *b"RATE";

#[cfg(test)]
mod tests {
    use super::*;

    fn synced_inputs() -> NtpReplyInputs {
        NtpReplyInputs {
            originate_ts: [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88],
            client_poll: 6,
            t2_ntp: 0xAABBCCDD_11223344,
            t4_ntp: 0xAABBCCDD_55667788,
            ref_ntp: 0xAABBCCDD_00000000,
            synced: true,
            root_dispersion: 0x0000_0010,
        }
    }

    #[test]
    fn synced_header_bytes() {
        let r = build_ntp_reply(&synced_inputs());
        assert_eq!(r[0], 0x24, "LI=0, VN=4, Mode=4");
        assert_eq!(r[1], 0x01, "Stratum=1");
        assert_eq!(r[3], (-20i8) as u8, "Precision=-20");
    }

    #[test]
    fn synced_refid_is_gps_ascii() {
        let r = build_ntp_reply(&synced_inputs());
        assert_eq!(&r[12..16], b"GPS\0");
    }

    #[test]
    fn unsynced_response_signals_unsync() {
        let mut inputs = synced_inputs();
        inputs.synced = false;
        let r = build_ntp_reply(&inputs);
        // LI in bits 7-6 = 0b11 (unsynchronized). VN=4, Mode=4 in lower bits.
        assert_eq!((r[0] >> 6) & 0b11, 0b11, "LI=3 (unsync)");
        assert_eq!(r[1], 16, "Stratum=16 when unsynced");
        assert_eq!(&r[12..16], &[0, 0, 0, 0], "RefID zero when unsynced");
    }

    #[test]
    fn root_dispersion_written_verbatim() {
        // Dispersion is now caller-supplied, not derived from `synced`.
        let mut inputs = synced_inputs();
        inputs.root_dispersion = 0x0001_0000;
        let r = build_ntp_reply(&inputs);
        assert_eq!(&r[8..12], &0x0001_0000u32.to_be_bytes());
    }

    #[test]
    fn synced_root_dispersion_small() {
        let r = build_ntp_reply(&synced_inputs());
        assert_eq!(&r[8..12], &0x0000_0010u32.to_be_bytes());
    }

    #[test]
    fn originate_timestamp_echoed_verbatim() {
        let inputs = synced_inputs();
        let r = build_ntp_reply(&inputs);
        assert_eq!(&r[24..32], &inputs.originate_ts);
    }

    #[test]
    fn t2_and_t4_at_correct_offsets() {
        let inputs = synced_inputs();
        let r = build_ntp_reply(&inputs);
        assert_eq!(&r[32..40], &inputs.t2_ntp.to_be_bytes());
        assert_eq!(&r[40..48], &inputs.t4_ntp.to_be_bytes());
    }

    #[test]
    fn poll_clamp_low() {
        let mut inputs = synced_inputs();
        inputs.client_poll = 0;
        let r = build_ntp_reply(&inputs);
        assert_eq!(r[2], 4, "poll=0 clamps to 4");
    }

    #[test]
    fn poll_clamp_high() {
        let mut inputs = synced_inputs();
        inputs.client_poll = 100;
        let r = build_ntp_reply(&inputs);
        assert_eq!(r[2], 10, "poll=100 clamps to 10");
    }

    #[test]
    fn poll_passthrough() {
        let mut inputs = synced_inputs();
        inputs.client_poll = 7;
        let r = build_ntp_reply(&inputs);
        assert_eq!(r[2], 7);
    }

    #[test]
    fn reply_is_48_bytes() {
        let r = build_ntp_reply(&synced_inputs());
        assert_eq!(r.len(), 48);
    }

    #[test]
    fn kod_reply_is_stratum0_with_kiss_code() {
        let originate = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
        let r = build_kod_reply(originate, KISS_RATE);
        assert_eq!(r.len(), 48);
        assert_eq!(r[0] & 0b0000_0111, 4, "Mode=4 (server)");
        assert_eq!((r[0] >> 3) & 0b0000_0111, 4, "VN=4");
        assert_eq!(r[1], 0, "Stratum=0 signals KoD");
        assert_eq!(&r[12..16], b"RATE", "kiss code in RefID");
        assert_eq!(
            &r[24..32],
            &originate,
            "client Transmit echoed as Originate"
        );
    }
}
