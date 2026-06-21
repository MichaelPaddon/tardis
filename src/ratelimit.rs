//! Fixed-memory per-source token-bucket rate limiter for the NTP server.
//!
//! A direct-mapped table keyed by a per-client `u64` (the caller hashes the
//! client IP). Each client gets a token bucket: up to `capacity` requests may be
//! served back-to-back — covering NTP `iburst`/`burst` startup, which fires a
//! handful of packets quickly — and the bucket refills one token every
//! `refill_interval_us` for the sustained rate. Memory is bounded to [`RL_SLOTS`]
//! entries, O(1) lookup, no per-request allocation.
//!
//! Hash collisions can let two clients share a slot — at worst one client's
//! bucket is reset by another mapping to the same slot. Acceptable for a LAN
//! appliance, and keeps the structure allocation-free.

pub const RL_SLOTS: usize = 64;

pub struct RateLimiter {
    keys: [u64; RL_SLOTS],
    tokens: [u32; RL_SLOTS],
    last_us: [i64; RL_SLOTS],
    capacity: u32,
    refill_interval_us: i64,
}

impl RateLimiter {
    /// `capacity` = burst size (tokens available back-to-back); a token is added
    /// every `refill_interval_us` up to `capacity`.
    pub fn new(capacity: u32, refill_interval_us: i64) -> Self {
        Self {
            keys: [0; RL_SLOTS],
            tokens: [0; RL_SLOTS],
            last_us: [0; RL_SLOTS],
            capacity,
            refill_interval_us,
        }
    }

    /// Returns `true` if a token was available for `key` at `now_us` (request
    /// allowed), `false` if its bucket is empty (rate-limited). `key` must be
    /// non-zero (0 is the empty-slot sentinel).
    pub fn allow(&mut self, key: u64, now_us: i64) -> bool {
        let slot = (key % RL_SLOTS as u64) as usize;

        if self.keys[slot] != key {
            // New client (or a collision claiming the slot): start with a full
            // bucket and consume one token for this request.
            self.keys[slot] = key;
            self.tokens[slot] = self.capacity.saturating_sub(1);
            self.last_us[slot] = now_us;
            return self.capacity > 0;
        }

        // Refill by whole elapsed intervals, carrying the sub-interval remainder
        // forward (don't reset last_us to now, or refill would be too slow).
        let elapsed = now_us.saturating_sub(self.last_us[slot]);
        if self.refill_interval_us > 0 && elapsed >= self.refill_interval_us {
            let added = elapsed / self.refill_interval_us;
            if added >= self.capacity as i64 {
                self.tokens[slot] = self.capacity;
                self.last_us[slot] = now_us;
            } else {
                self.tokens[slot] = (self.tokens[slot] + added as u32).min(self.capacity);
                self.last_us[slot] += added * self.refill_interval_us;
            }
        }

        if self.tokens[slot] > 0 {
            self.tokens[slot] -= 1;
            true
        } else {
            false
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn burst_up_to_capacity_then_denied() {
        let mut rl = RateLimiter::new(4, 1_000_000);
        let t = 5_000_000;
        // 4 back-to-back at the same instant are served (covers iburst).
        for i in 0..4 {
            assert!(rl.allow(9, t), "burst packet {i} should be served");
        }
        assert!(!rl.allow(9, t), "5th back-to-back is rate-limited");
    }

    #[test]
    fn refills_one_token_per_interval() {
        let mut rl = RateLimiter::new(4, 1_000_000);
        let t = 5_000_000;
        for _ in 0..4 {
            assert!(rl.allow(9, t));
        }
        assert!(!rl.allow(9, t), "bucket drained");
        assert!(rl.allow(9, t + 1_000_000), "one token after 1 s");
        assert!(!rl.allow(9, t + 1_000_000), "and immediately empty again");
        assert!(
            rl.allow(9, t + 2_000_000),
            "another token after another second"
        );
    }

    #[test]
    fn idle_refills_to_full_burst() {
        let mut rl = RateLimiter::new(4, 1_000_000);
        let t = 5_000_000;
        for _ in 0..4 {
            rl.allow(9, t);
        }
        // Idle 10 s: bucket should be full again and allow a fresh 4-burst.
        let t2 = t + 10_000_000;
        for i in 0..4 {
            assert!(rl.allow(9, t2 + i), "post-idle burst packet {i}");
        }
        assert!(!rl.allow(9, t2 + 4), "drained again after the burst");
    }

    #[test]
    fn distinct_clients_independent() {
        let mut rl = RateLimiter::new(4, 1_000_000);
        let t = 5_000_000;
        for _ in 0..4 {
            assert!(rl.allow(1, t));
        }
        assert!(!rl.allow(1, t), "client 1 drained");
        assert!(rl.allow(2, t), "client 2 has its own bucket");
    }

    #[test]
    fn partial_interval_does_not_refill() {
        let mut rl = RateLimiter::new(4, 1_000_000);
        let t = 5_000_000;
        for _ in 0..4 {
            rl.allow(9, t);
        }
        assert!(!rl.allow(9, t + 999_999), "0.999 s — no whole token yet");
        assert!(rl.allow(9, t + 1_000_000), "1.0 s — exactly one token");
    }
}
