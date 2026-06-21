//! Pure ClockModel arithmetic.
//!
//! No platform dependencies — all timer values are passed in as parameters.
//! The hardware shell `crate::clock` (binary-only) calls
//! `esp_timer_get_time()` and forwards the value to the `_at` methods here.

use core::sync::atomic::AtomicU32;
use portable_atomic::{AtomicI64, AtomicU64};

/// Offset from Unix epoch (1970-01-01) to NTP epoch (1900-01-01) in seconds.
pub const NTP_UNIX_EPOCH_OFFSET: u64 = 2_208_988_800;

/// Maximum allowed gap between a PPS edge and the arrival of the NMEA sentence
/// that labels it, in microseconds.
///
/// Accuracy derives from the PPS edge timestamp, not from when the sentence
/// arrives — the sentence only supplies the integer UTC second. So a late
/// sentence is still usable, *provided* it arrived within the same one-second
/// interval as its edge (i.e. before the next edge fires); beyond ~1 s we can
/// no longer be sure which edge the second belongs to and risk a 1 s mispair.
///
/// The full per-second NMEA burst can take 500–700+ ms to clock out at
/// 9600 baud when many satellites are tracked (GSV scales with sat count, and
/// RMC trails the GSV block), so a tight window silently drops sync exactly
/// when the fix is *good*. 900 ms accepts those late bursts while staying
/// clear of the 1 s ambiguity boundary.
const MAX_PAIR_GAP_US: i64 = 900_000;

/// Minimum plausible interval between consecutive PPS edges (µs). PPS is exactly
/// 1 Hz, so anything well under 1 s is a glitch (EMI, contact bounce, a noisy
/// line). A *missed* edge produces a longer interval, which is fine. 900 ms
/// leaves margin for jitter while rejecting spurious early edges.
pub const MIN_PPS_INTERVAL_US: i64 = 900_000;

/// True if `interval_us` between two PPS edges is physically plausible for a
/// 1 Hz signal (i.e. not a glitch). Used by the edge sources to drop spurious
/// edges before they reach the clock model.
pub fn pps_interval_plausible(interval_us: i64) -> bool {
    interval_us >= MIN_PPS_INTERVAL_US
}

/// Upper sanity headroom (~50 yr) above the build-date floor used by
/// [`date_plausible`] — rejects a wild forward date as well as the backward
/// rollover.
pub const DATE_SANITY_FUTURE_SECS: i64 = 50 * 365 * 86_400;

/// True if a GPS-provided UTC second is plausible for firmware built at
/// `build_floor` (unix seconds). Firmware cannot run before it was built, so a
/// date below the floor means the receiver's 10-bit GPS week number rolled over
/// (reporting a date ~19.6 yr in the past); a date absurdly far in the future is
/// likewise bogus. Rejecting these keeps the server from anchoring to a wrong
/// year and serving catastrophically wrong time. `build_floor == 0` disables the
/// guard (fail-open), so a missing build-epoch env never bricks synchronization.
pub fn date_plausible(unix_seconds: i64, build_floor: i64) -> bool {
    build_floor == 0
        || (unix_seconds >= build_floor && unix_seconds <= build_floor + DATE_SANITY_FUTURE_SECS)
}

/// How long we keep serving stratum 1 after the last PPS pairing, coasting on
/// the free-running `esp_timer` oscillator. A brief GPS outage (antenna knock,
/// momentary loss of sky) is ridden out instead of immediately dropping the
/// whole network's time. Beyond this budget we report unsynchronized and let
/// NTP clients fail over to their other servers.
const HOLDOVER_BUDGET_US: i64 = 60_000_000;

/// Conservative bound on ESP32 oscillator frequency error, in parts-per-million.
/// Used to grow the reported root dispersion during holdover *before* the
/// frequency estimator has converged, so clients see honest, increasing
/// uncertainty (~`age * ppm` of accumulated error).
const HOLDOVER_DRIFT_PPM: i64 = 50;

/// Nominal local-clock rate: `esp_timer` microseconds per one real second.
const NOMINAL_FREQ_US_PER_SEC: i64 = 1_000_000;

/// EMA smoothing for the frequency estimate: each new per-second sample is
/// folded in by `1 / 2^shift`. Shift 5 (≈ 1/32) smooths PPS/ISR jitter
/// (~1–2 ppm per sample) down to sub-ppm while still tracking slow temperature
/// drift over tens of seconds.
const FREQ_EMA_SHIFT: u32 = 5;

/// Number of accepted frequency samples after which the estimate is treated as
/// converged (the anchor is seeded from the first sample, so this is just a few
/// seconds of smoothing, not warm-up from nominal).
const FREQ_CONVERGED_SAMPLES: u32 = 16;

/// Residual frequency uncertainty (ppm) to advertise once the estimator has
/// converged — what's left after correcting the measured offset (short-term
/// crystal/temperature stability). Drives holdover dispersion ~25× slower than
/// the pre-convergence [`HOLDOVER_DRIFT_PPM`] bound.
const RESIDUAL_DRIFT_PPM: i64 = 2;

/// Reject frequency samples further than this from nominal (ppm) — they signal a
/// missed pairing, a clock jump, or a glitch rather than real oscillator drift.
const FREQ_PLAUSIBLE_PPM: i64 = 500;

/// Root dispersion (NTP 16.16 fixed-point seconds) attributed to the PPS anchor
/// itself, freshly paired: ~244 µs, covering PPS jitter and pairing latency.
const BASE_DISPERSION_SHORT: u32 = 0x0000_0010;

/// Root dispersion reported when we have no usable time (no pairing, or past the
/// holdover budget): ~1 s, signalling "do not trust".
const UNSYNCED_DISPERSION_SHORT: u32 = 0x0001_0000;

/// Latched monotonic timestamp at the most recent PPS rising edge.
///
/// On device: written by the GPIO ISR in `crate::pps`.
/// On host loopback: written by the fake-PPS driver thread.
pub static PPS_LATEST_US: AtomicI64 = AtomicI64::new(0);

/// Monotonically increasing PPS edge counter. Same write conventions as above.
pub static PPS_COUNTER: AtomicU32 = AtomicU32::new(0);

/// NTP requests served since boot — updated by the NTP server loop.
pub static REQUESTS_SERVED: AtomicU64 = AtomicU64::new(0);

/// Kiss-o'-Death replies sent to rate-limited clients since boot.
pub static KOD_SENT: AtomicU64 = AtomicU64::new(0);

/// Total PPS ISR firings — diagnostic counter, device-only.
pub static PPS_ISR_FIRED: AtomicU32 = AtomicU32::new(0);

/// PPS edges rejected as glitches (interval < [`MIN_PPS_INTERVAL_US`]).
pub static PPS_GLITCHES: AtomicU32 = AtomicU32::new(0);

/// Valid (fix-bearing) RMC/ZDA sentences seen since boot — bumped by the NMEA
/// reader on every valid UTC time. The supervisor uses this as a "GPS is
/// healthy" liveness signal: if it keeps advancing yet we stay unsynchronized,
/// the pairing path is wedged and a reboot is warranted (whereas a *frozen*
/// counter means genuine signal loss, which holdover handles — no reboot).
pub static VALID_RMC: AtomicU32 = AtomicU32::new(0);

/// GPS sentences dropped for an implausible date (receiver week-number rollover
/// suspect — see [`date_plausible`]). Diagnostic counter, surfaced in status.
pub static IMPLAUSIBLE_DATE: AtomicU32 = AtomicU32::new(0);

#[derive(Debug, Clone)]
pub struct ClockModel {
    pub(crate) pps_monotonic_us: i64,
    pub(crate) pps_unix_seconds: i64,
    pub(crate) pps_counter_paired: u32,

    pub fix_valid: bool,
    pub satellites: u8,

    pub(crate) has_pairing: bool,

    /// Fixed-point EMA accumulator for the local-clock rate, scaled by
    /// `2^FREQ_EMA_SHIFT`. The estimate (esp_timer µs per real second) is
    /// `freq_acc >> FREQ_EMA_SHIFT`; the low bits retain the fractional residual
    /// so the filter neither ratchets nor has a dead zone. Seeded to nominal.
    pub(crate) freq_acc: i64,
    /// Count of accepted frequency samples (for convergence gating).
    pub(crate) freq_samples: u32,
}

impl Default for ClockModel {
    fn default() -> Self {
        Self {
            pps_monotonic_us: 0,
            pps_unix_seconds: 0,
            pps_counter_paired: 0,
            fix_valid: false,
            satellites: 0,
            has_pairing: false,
            freq_acc: NOMINAL_FREQ_US_PER_SEC << FREQ_EMA_SHIFT,
            freq_samples: 0,
        }
    }
}

impl ClockModel {
    pub fn new() -> Self {
        Self::default()
    }

    /// Attach a unix-seconds value to the most recent PPS edge.
    ///
    /// Caller passes:
    /// - `unix_seconds` decoded from the NMEA sentence (UTC seconds-since-epoch).
    /// - `recv_monotonic_us` = `esp_timer_get_time()` at the moment the sentence
    ///   finished arriving.
    /// - `pps_counter` = current value of the PPS edge counter.
    /// - `pps_monotonic_us` = `esp_timer_get_time()` latched at the most recent
    ///   PPS rising edge.
    ///
    /// Returns true iff the model committed a new pair (i.e. clock model
    /// just refreshed). Returns false in these cases:
    /// - `pps_counter == 0` (no PPS observed yet),
    /// - `pps_counter == self.pps_counter_paired` (already paired this edge),
    /// - gap between PPS edge and sentence arrival is negative or exceeds
    ///   [`MAX_PAIR_GAP_US`] (sentence belongs to a different second),
    /// - the PPS counter advanced by *more* edges than the UTC clock advanced
    ///   seconds since the last pairing (the sentence slipped past an edge, or a
    ///   glitch edge fired — committing would anchor the second to the wrong
    ///   edge and serve time off by a second).
    pub fn pair_with_pps(
        &mut self,
        unix_seconds: i64,
        recv_monotonic_us: i64,
        pps_counter: u32,
        pps_monotonic_us: i64,
    ) -> bool {
        if pps_counter == 0 {
            return false;
        }
        if pps_counter == self.pps_counter_paired {
            return false;
        }
        let gap = recv_monotonic_us.saturating_sub(pps_monotonic_us);
        if !(0..=MAX_PAIR_GAP_US).contains(&gap) {
            return false;
        }

        // Off-by-one guard: between two pairings the number of PPS edges must
        // not exceed the number of UTC seconds. If it does, this sentence
        // crossed an edge (or a spurious edge fired) and pairing it would
        // anchor the second to the wrong edge. A *missed* edge (fewer counter
        // ticks than seconds) is harmless and still accepted.
        if self.has_pairing {
            let edges = (pps_counter.wrapping_sub(self.pps_counter_paired)) as i64;
            let seconds = unix_seconds - self.pps_unix_seconds;
            if edges > seconds {
                // More PPS edges than UTC seconds since the last anchor: a
                // spurious edge slipped through, or UTC stalled/jumped. Don't
                // commit (it would mispair by a second), but RE-BASELINE the
                // counter/UTC reference so a clean later second can re-anchor.
                // Without this the frozen reference keeps edges>seconds forever,
                // wedging the server at stratum 16 until reboot.
                self.pps_counter_paired = pps_counter;
                self.pps_unix_seconds = unix_seconds;
                return false;
            }
        }

        // Discipline the local-clock rate from this interval before moving the
        // anchor (uses the *old* anchor as the interval start).
        self.update_frequency(unix_seconds, pps_monotonic_us);

        self.pps_monotonic_us = pps_monotonic_us;
        self.pps_unix_seconds = unix_seconds;
        self.pps_counter_paired = pps_counter;
        self.has_pairing = true;
        true
    }

    /// Fold one PPS interval into the frequency estimate. PPS edges are exactly
    /// 1 s apart in real (GPS) time, so `Δ esp_timer µs / Δ real seconds` is a
    /// direct measurement of the local oscillator's rate. Implausible samples
    /// (missed pairing, jump, glitch) are rejected; the first good sample seeds
    /// the estimate, subsequent ones refine it via an EMA.
    fn update_frequency(&mut self, unix_seconds: i64, pps_monotonic_us: i64) {
        if !self.has_pairing {
            return;
        }
        let dm = pps_monotonic_us - self.pps_monotonic_us;
        let ds = unix_seconds - self.pps_unix_seconds;
        if ds <= 0 || dm <= 0 {
            return;
        }
        let sample = dm / ds; // esp_timer µs per real second
        if (sample - NOMINAL_FREQ_US_PER_SEC).abs() > FREQ_PLAUSIBLE_PPM {
            return;
        }
        if self.freq_samples == 0 {
            self.freq_acc = sample << FREQ_EMA_SHIFT; // seed near truth
        } else {
            // Accumulator-form EMA: add the *full* error (no per-step shift), so
            // there is no rounding ratchet and no dead zone — the fractional
            // residual lives in the low bits of freq_acc.
            self.freq_acc += sample - self.freq_us_per_sec();
        }
        self.freq_samples = self.freq_samples.saturating_add(1);
    }

    /// Current rate estimate (esp_timer µs per real second), rounded.
    fn freq_us_per_sec(&self) -> i64 {
        (self.freq_acc + (1 << (FREQ_EMA_SHIFT - 1))) >> FREQ_EMA_SHIFT
    }

    /// Measured oscillator offset in ppm (signed): `freq µs/s − nominal`.
    pub fn frequency_ppm(&self) -> i64 {
        self.freq_us_per_sec() - NOMINAL_FREQ_US_PER_SEC
    }

    /// Has the frequency estimate accumulated enough samples to be trusted?
    pub fn freq_converged(&self) -> bool {
        self.freq_samples >= FREQ_CONVERGED_SAMPLES
    }

    /// Frequency-corrected real microseconds elapsed since the anchor. `None`
    /// before any pairing or for a query before the anchor.
    fn corrected_elapsed_us(&self, now_us: i64) -> Option<i64> {
        if !self.has_pairing {
            return None;
        }
        let raw = now_us.saturating_sub(self.pps_monotonic_us);
        if raw < 0 {
            return None;
        }
        // Scale measured esp_timer µs into real µs by the measured rate.
        Some(raw.saturating_mul(NOMINAL_FREQ_US_PER_SEC) / self.freq_us_per_sec())
    }

    /// Has the model ever committed a pairing?
    pub fn has_pairing(&self) -> bool {
        self.has_pairing
    }

    /// Microseconds since the latched PPS edge.
    pub fn pps_age_at(&self, now_us: i64) -> Option<i64> {
        if !self.has_pairing {
            return None;
        }
        Some(now_us.saturating_sub(self.pps_monotonic_us))
    }

    /// True while we are serving authoritative time: either freshly PPS-locked
    /// or within the oscillator-holdover budget after the last pairing.
    pub fn is_synchronized_at(&self, now_us: i64) -> bool {
        match self.pps_age_at(now_us) {
            Some(age) => age < HOLDOVER_BUDGET_US,
            None => false,
        }
    }

    /// Root dispersion to advertise (NTP 16.16 fixed-point seconds).
    ///
    /// Fresh out of a PPS pairing this is [`BASE_DISPERSION_SHORT`]; during
    /// holdover it grows with `age * HOLDOVER_DRIFT_PPM` to reflect the
    /// accumulating uncertainty of coasting on the local oscillator. With no
    /// pairing, or once past [`HOLDOVER_BUDGET_US`], it is the large
    /// [`UNSYNCED_DISPERSION_SHORT`].
    pub fn root_dispersion_short_at(&self, now_us: i64) -> u32 {
        let Some(age_us) = self.pps_age_at(now_us) else {
            return UNSYNCED_DISPERSION_SHORT;
        };
        if !(0..HOLDOVER_BUDGET_US).contains(&age_us) {
            return UNSYNCED_DISPERSION_SHORT;
        }
        // Accumulated oscillator error in microseconds, then µs → 16.16 short.
        // Once the rate is disciplined, only the small residual remains.
        let ppm = if self.freq_converged() {
            RESIDUAL_DRIFT_PPM
        } else {
            HOLDOVER_DRIFT_PPM
        };
        let drift_us = age_us * ppm / 1_000_000;
        let drift_short = ((drift_us << 16) / 1_000_000) as u32;
        BASE_DISPERSION_SHORT.saturating_add(drift_short)
    }

    /// Current authoritative wallclock as `(unix_seconds, microseconds_of_second)`.
    pub fn now_unix_at(&self, now_us: i64) -> Option<(i64, u32)> {
        let elapsed_us = self.corrected_elapsed_us(now_us)?;
        let secs = self.pps_unix_seconds + elapsed_us / 1_000_000;
        let frac_us = (elapsed_us % 1_000_000) as u32;
        Some((secs, frac_us))
    }

    /// NTP timestamp (1900 epoch, 32.32 fixed) for an arbitrary
    /// `esp_timer_get_time()` reading. Computed directly from the PPS anchor —
    /// no second timer read needed.
    pub fn ntp_at_monotonic(&self, mono_us: i64) -> Option<u64> {
        let elapsed_us = self.corrected_elapsed_us(mono_us)?;
        let secs = self.pps_unix_seconds + elapsed_us / 1_000_000;
        if secs < 0 {
            return None;
        }
        let frac_us = (elapsed_us % 1_000_000) as u64;
        let ntp_secs = (secs as u64).wrapping_add(NTP_UNIX_EPOCH_OFFSET);
        let ntp_frac = (frac_us << 32) / 1_000_000;
        Some((ntp_secs << 32) | (ntp_frac & 0xffff_ffff))
    }

    /// NTP timestamp at our last PPS pairing — used for the "Reference Timestamp" field.
    pub fn reference_ntp(&self) -> Option<u64> {
        if !self.has_pairing {
            return None;
        }
        let ntp_secs = (self.pps_unix_seconds as u64).wrapping_add(NTP_UNIX_EPOCH_OFFSET);
        Some(ntp_secs << 32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a model with one committed pair anchored at (unix=1_700_000_000, mono=1_000_000).
    fn anchored() -> ClockModel {
        let mut m = ClockModel::new();
        // PPS counter advances from 0 to 1; gap = 50ms (within the 500ms window).
        let ok = m.pair_with_pps(1_700_000_000, 1_050_000, 1, 1_000_000);
        assert!(ok);
        m
    }

    #[test]
    fn pair_with_pps_accepts_fresh_edge() {
        let mut m = ClockModel::new();
        assert!(m.pair_with_pps(1_700_000_000, 1_050_000, 1, 1_000_000));
        assert!(m.has_pairing());
        assert_eq!(m.pps_unix_seconds, 1_700_000_000);
        assert_eq!(m.pps_monotonic_us, 1_000_000);
        assert_eq!(m.pps_counter_paired, 1);
    }

    #[test]
    fn pair_with_pps_rejects_zero_counter() {
        let mut m = ClockModel::new();
        assert!(!m.pair_with_pps(1_700_000_000, 100, 0, 0));
        assert!(!m.has_pairing());
    }

    #[test]
    fn pair_with_pps_rejects_already_paired_edge() {
        let mut m = anchored();
        // Same pps_counter as before → should reject.
        assert!(!m.pair_with_pps(1_700_000_001, 1_100_000, 1, 1_000_000));
    }

    #[test]
    fn pair_with_pps_accepts_long_burst_within_window() {
        let mut m = ClockModel::new();
        // Gap = 600ms — a long multi-satellite NMEA burst at 9600 baud. This
        // used to be rejected by the old 500ms window; it must now pair.
        assert!(m.pair_with_pps(1_700_000_000, 1_600_000, 1, 1_000_000));
        assert!(m.has_pairing());
    }

    #[test]
    fn pair_with_pps_rejects_stale_sentence() {
        let mut m = ClockModel::new();
        // Gap = 950ms > 900ms threshold (approaching the 1s edge ambiguity).
        assert!(!m.pair_with_pps(1_700_000_000, 1_950_000, 1, 1_000_000));
        assert!(!m.has_pairing());
    }

    #[test]
    fn pair_with_pps_rejects_negative_gap() {
        let mut m = ClockModel::new();
        // recv_monotonic_us is BEFORE pps_monotonic_us — defensive guard.
        assert!(!m.pair_with_pps(1_700_000_000, 900_000, 1, 1_000_000));
        assert!(!m.has_pairing());
    }

    #[test]
    fn ntp_at_monotonic_none_before_pairing() {
        let m = ClockModel::new();
        assert_eq!(m.ntp_at_monotonic(1_500_000), None);
    }

    #[test]
    fn ntp_at_monotonic_correct_value_at_half_second() {
        let m = anchored();
        // Anchor: unix 1_700_000_000 at mono 1_000_000.
        // Query mono 1_500_000 = anchor + 500_000us = unix 1_700_000_000 + 0.5s.
        let ntp = m.ntp_at_monotonic(1_500_000).expect("synced");
        let secs = (ntp >> 32) as u32;
        let frac = (ntp & 0xffff_ffff) as u32;
        assert_eq!(
            secs as u64,
            1_700_000_000 + NTP_UNIX_EPOCH_OFFSET,
            "seconds part"
        );
        // 0.5s = 2^31 in NTP fraction units; (500_000 * 2^32) / 1_000_000 = 2^31.
        assert_eq!(frac, 0x8000_0000, "half-second fraction");
    }

    #[test]
    fn ntp_at_monotonic_none_before_anchor() {
        let m = anchored();
        // mono before pps_monotonic_us → no extrapolation backwards.
        assert_eq!(m.ntp_at_monotonic(999_999), None);
    }

    #[test]
    fn now_unix_at_advances_seconds_correctly() {
        let m = anchored();
        // Anchor at mono 1_000_000 / unix 1_700_000_000.
        // Query mono 3_750_000 = +2.75s → unix 1_700_000_002, frac 750_000.
        let (secs, frac_us) = m.now_unix_at(3_750_000).expect("synced");
        assert_eq!(secs, 1_700_000_002);
        assert_eq!(frac_us, 750_000);
    }

    #[test]
    fn is_synchronized_at_window() {
        let m = anchored();
        // Anchor at mono 1_000_000. We serve through the 60s holdover budget.
        assert!(m.is_synchronized_at(1_000_000)); // exactly at PPS, age 0
        assert!(m.is_synchronized_at(10_000_000)); // age 9s — well inside holdover
        assert!(m.is_synchronized_at(60_999_999)); // age 59.999s
        assert!(!m.is_synchronized_at(61_000_000)); // age 60s — budget boundary
        assert!(!m.is_synchronized_at(120_000_000)); // long gone
    }

    #[test]
    fn root_dispersion_unsynced_without_pairing() {
        let m = ClockModel::new();
        assert_eq!(
            m.root_dispersion_short_at(1_000_000),
            UNSYNCED_DISPERSION_SHORT
        );
    }

    #[test]
    fn root_dispersion_base_when_fresh() {
        let m = anchored();
        // Age 0 → just the base PPS dispersion.
        assert_eq!(m.root_dispersion_short_at(1_000_000), BASE_DISPERSION_SHORT);
    }

    #[test]
    fn root_dispersion_grows_during_holdover() {
        let m = anchored();
        // Age 30s — still inside holdover, dispersion strictly above base.
        let d = m.root_dispersion_short_at(31_000_000);
        assert!(d > BASE_DISPERSION_SHORT, "dispersion should grow: {d:#x}");
        assert!(
            d < UNSYNCED_DISPERSION_SHORT,
            "but stay below unsynced: {d:#x}"
        );
    }

    #[test]
    fn root_dispersion_unsynced_past_holdover() {
        let m = anchored();
        // Age 60s — at/over the budget.
        assert_eq!(
            m.root_dispersion_short_at(61_000_000),
            UNSYNCED_DISPERSION_SHORT
        );
    }

    #[test]
    fn pair_with_pps_rejects_edge_overrun_then_recovers() {
        let mut m = anchored(); // unix 1_700_000_000, counter 1, mono 1_000_000
        assert!(m.pair_with_pps(1_700_000_001, 2_050_000, 2, 2_000_000)); // clean second
                                                                          // Spurious edge: +1 UTC second but the counter jumped +2. Reject (would
                                                                          // mispair by 1s) — but the reference re-baselines and the time anchor
                                                                          // stays put, so we are NOT wedged forever.
        assert!(!m.pair_with_pps(1_700_000_002, 3_050_000, 4, 3_000_000));
        assert_eq!(m.pps_counter_paired, 4, "counter reference re-baselined");
        assert_eq!(
            m.pps_unix_seconds, 1_700_000_002,
            "utc reference re-baselined"
        );
        assert_eq!(
            m.pps_monotonic_us, 2_000_000,
            "rejected pairing must not move the time anchor"
        );
        // Regression: the next clean second must re-anchor (previously stuck at
        // stratum 16 forever).
        assert!(m.pair_with_pps(1_700_000_003, 4_050_000, 5, 4_000_000));
        assert_eq!(m.pps_counter_paired, 5);
        assert_eq!(m.pps_monotonic_us, 4_000_000);
    }

    #[test]
    fn pair_with_pps_recovers_after_repeated_utc_second() {
        let mut m = anchored();
        assert!(m.pair_with_pps(1_700_000_001, 2_050_000, 2, 2_000_000));
        // RMC repeats the same UTC second while a PPS edge fired (seconds delta 0).
        assert!(!m.pair_with_pps(1_700_000_001, 3_050_000, 3, 3_000_000));
        // Must recover on the next clean second, not lock out.
        assert!(m.pair_with_pps(1_700_000_002, 4_050_000, 4, 4_000_000));
        assert_eq!(m.pps_counter_paired, 4);
    }

    // Build floor = 1 Jan 2025 UTC for the date-guard tests.
    const FLOOR_2025: i64 = 1_735_689_600;

    #[test]
    fn date_plausible_accepts_now_and_floor() {
        assert!(
            date_plausible(FLOOR_2025, FLOOR_2025),
            "exactly at the floor is OK"
        );
        assert!(
            date_plausible(1_750_000_000, FLOOR_2025),
            "a date after the floor is OK"
        );
    }

    #[test]
    fn date_plausible_rejects_rollover_into_past() {
        // A GPS week rollover reports a date ~19.6 yr earlier — well below floor.
        let rolled_back = FLOOR_2025 - 19 * 365 * 86_400;
        assert!(!date_plausible(rolled_back, FLOOR_2025));
        assert!(
            !date_plausible(FLOOR_2025 - 1, FLOOR_2025),
            "one second below floor rejected"
        );
    }

    #[test]
    fn date_plausible_rejects_far_future() {
        assert!(!date_plausible(
            FLOOR_2025 + DATE_SANITY_FUTURE_SECS + 1,
            FLOOR_2025
        ));
    }

    #[test]
    fn date_plausible_fail_open_when_floor_zero() {
        // Missing build-epoch env (floor 0) disables the guard — never bricks sync.
        assert!(date_plausible(0, 0));
        assert!(date_plausible(-1, 0));
        assert!(date_plausible(i64::MAX, 0));
    }

    #[test]
    fn pair_with_pps_accepts_missed_edge() {
        let mut m = anchored(); // unix 1_700_000_000, counter 1, mono 1_000_000
                                // Clock advanced 2s but only 1 new edge was counted (a PPS ISR was
                                // missed). Fewer edges than seconds is harmless → accept.
        assert!(m.pair_with_pps(1_700_000_002, 3_050_000, 2, 3_000_000));
        assert_eq!(m.pps_unix_seconds, 1_700_000_002);
        assert_eq!(m.pps_counter_paired, 2);
    }

    #[test]
    fn reference_ntp_seconds_only_no_fraction() {
        let m = anchored();
        let r = m.reference_ntp().expect("synced");
        // Fraction must be zero (we anchor on the second boundary).
        assert_eq!(r & 0xffff_ffff, 0);
        assert_eq!(r >> 32, 1_700_000_000 + NTP_UNIX_EPOCH_OFFSET);
    }

    #[test]
    fn reference_ntp_none_before_pairing() {
        let m = ClockModel::new();
        assert_eq!(m.reference_ntp(), None);
    }

    #[test]
    fn pair_with_pps_accepts_exact_max_gap() {
        let mut m = ClockModel::new();
        // gap = exactly 900_000 µs; the check is `gap > MAX_PAIR_GAP_US` so this accepts.
        assert!(m.pair_with_pps(1_700_000_000, 1_900_000, 1, 1_000_000));
        // gap = 900_001 µs — should reject.
        let mut m2 = ClockModel::new();
        assert!(!m2.pair_with_pps(1_700_000_000, 1_900_001, 1, 1_000_000));
    }

    #[test]
    fn consecutive_pairings_advance_anchor() {
        let mut m = ClockModel::new();
        // First pairing on edge 1.
        assert!(m.pair_with_pps(1_700_000_000, 1_050_000, 1, 1_000_000));
        assert_eq!(m.pps_unix_seconds, 1_700_000_000);
        assert_eq!(m.pps_counter_paired, 1);
        // Second pairing on edge 2 (1 second later).
        assert!(m.pair_with_pps(1_700_000_001, 2_050_000, 2, 2_000_000));
        assert_eq!(m.pps_unix_seconds, 1_700_000_001);
        assert_eq!(m.pps_monotonic_us, 2_000_000);
        assert_eq!(m.pps_counter_paired, 2);
    }

    #[test]
    fn ntp_at_monotonic_exact_pps_edge_has_zero_fraction() {
        let m = anchored();
        // Query at exactly the PPS edge — fraction must be zero.
        let ntp = m.ntp_at_monotonic(1_000_000).expect("synced");
        assert_eq!(ntp & 0xffff_ffff, 0, "fraction is zero at PPS edge");
        assert_eq!(ntp >> 32, 1_700_000_000 + NTP_UNIX_EPOCH_OFFSET);
    }

    /// Drive `n` one-second pairings from a clock running `ppm` fast (so the
    /// local timer ticks `1_000_000 + ppm` µs per real second).
    fn disciplined(ppm: i64, n: u32) -> ClockModel {
        let mut m = ClockModel::new();
        let freq = NOMINAL_FREQ_US_PER_SEC + ppm;
        let base_unix = 1_700_000_000i64;
        let base_mono = 1_000_000i64;
        for k in 0..n as i64 {
            let unix = base_unix + k;
            let mono = base_mono + k * freq;
            let recv = mono + 100_000; // 100 ms after the edge — well inside the window
            assert!(m.pair_with_pps(unix, recv, (k + 1) as u32, mono));
        }
        m
    }

    #[test]
    fn frequency_converges_to_offset() {
        let m = disciplined(50, 20);
        // Every interval is identical, so the seed-then-EMA lands exactly on it.
        assert_eq!(m.frequency_ppm(), 50);
        assert!(m.freq_converged());
    }

    #[test]
    fn fresh_model_reports_nominal_unconverged() {
        let m = ClockModel::new();
        assert_eq!(m.frequency_ppm(), 0);
        assert!(!m.freq_converged());
    }

    #[test]
    fn corrected_extrapolation_removes_offset() {
        // Clock 50 ppm fast; after convergence, one real second of *fast* ticks
        // must extrapolate to exactly +1 s / 0 µs (the 50 µs offset is removed).
        let m = disciplined(50, 20);
        let freq = NOMINAL_FREQ_US_PER_SEC + 50;
        let query = m.pps_monotonic_us + freq; // one real second of local ticks
        assert_eq!(m.now_unix_at(query), Some((m.pps_unix_seconds + 1, 0)));
    }

    #[test]
    fn holdover_dispersion_uses_residual_after_convergence() {
        let converged = disciplined(50, 20);
        let age = 30_000_000; // 30 s into holdover, inside the budget
        let d_conv = converged.root_dispersion_short_at(converged.pps_monotonic_us + age);

        // A model with a single pairing has not converged → uses the 50 ppm bound.
        let fresh = anchored();
        let d_fresh = fresh.root_dispersion_short_at(fresh.pps_monotonic_us + age);

        assert!(!fresh.freq_converged());
        assert!(d_conv > BASE_DISPERSION_SHORT, "still grows: {d_conv:#x}");
        assert!(
            d_conv < d_fresh,
            "converged {d_conv:#x} < unconverged {d_fresh:#x}"
        );
    }

    #[test]
    fn implausible_frequency_sample_rejected() {
        let mut m = ClockModel::new();
        // Seed the anchor (no frequency update on the first pairing).
        assert!(m.pair_with_pps(1_700_000_000, 1_100_000, 1, 1_000_000));
        // Next edge is +1 s of UTC but +1.002 s of local ticks = 2000 ppm — a
        // jump/glitch, not real drift. Pairing still commits, but the frequency
        // sample must be rejected.
        assert!(m.pair_with_pps(1_700_000_001, 2_102_000, 2, 2_002_000));
        assert_eq!(m.freq_samples, 0, "implausible sample must not count");
        assert_eq!(m.frequency_ppm(), 0, "estimate stays nominal");
    }

    #[test]
    fn pps_interval_plausibility() {
        assert!(!pps_interval_plausible(500_000), "0.5 s = glitch, reject");
        assert!(!pps_interval_plausible(899_999), "just under the floor");
        assert!(pps_interval_plausible(900_000), "exactly the floor accepts");
        assert!(pps_interval_plausible(1_000_000), "a normal 1 s edge");
        assert!(
            pps_interval_plausible(2_000_000),
            "a missed edge (2 s) is fine"
        );
    }

    #[test]
    fn frequency_ema_does_not_ratchet_under_jitter() {
        // Regression guard: a true offset of -1 ppm with symmetric ±4 µs jitter
        // must NOT drift the estimate. The old `>> shift` EMA rounded toward
        // -inf and ratcheted the estimate steadily downward; the accumulator
        // form must stay put.
        let mut m = ClockModel::new();
        let base_unix = 1_700_000_000i64;
        let mut mono = 1_000_000i64;
        assert!(m.pair_with_pps(base_unix, mono + 100_000, 1, mono)); // seed anchor
        let true_freq = 999_999i64; // -1 ppm
        for k in 1..300i64 {
            let jitter = if k % 2 == 0 { 4 } else { -4 };
            mono += true_freq + jitter;
            assert!(m.pair_with_pps(base_unix + k, mono + 100_000, (k + 1) as u32, mono));
        }
        let ppm = m.frequency_ppm();
        assert!((ppm + 1).abs() <= 1, "freq drifted to {ppm} ppm (ratchet?)");
    }
}
