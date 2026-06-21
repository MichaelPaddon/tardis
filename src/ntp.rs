//! NTP/SNTP server (UDP 123). Hardware shell over `tardis::ntp_wire`.

#![cfg(target_os = "espidf")]

use std::io::ErrorKind;
use std::net::{IpAddr, SocketAddr, UdpSocket};
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::sys::esp_timer_get_time;
use tardis::clock_core::ClockModel;
use tardis::ntp_wire::{
    build_kod_reply, build_ntp_reply, NtpReplyInputs, KISS_RATE, NTP_PACKET_LEN,
};
use tardis::ratelimit::RateLimiter;

use crate::clock::{self, KOD_SENT, REQUESTS_SERVED};
use crate::supervise::NTP_BEAT;

// Generously sized so we don't silently truncate larger datagrams
// (e.g. NTPv4 + symmetric-key MAC, ~68 bytes).
const RECV_BUF_LEN: usize = 512;

// Per-client token-bucket rate limit. A burst of RL_BURST requests is served
// back-to-back (covers NTP `iburst`/`burst` startup), then one reply per
// RL_REFILL_INTERVAL_US sustained. Well-behaved clients (polling every
// 16-1024 s) never run dry; a flood from one source drains its bucket and gets
// a RATE KoD until it refills. No response amplification (reply == request size).
const RL_BURST: u32 = 8;
const RL_REFILL_INTERVAL_US: i64 = 1_000_000;

pub fn spawn(clock: Arc<Mutex<ClockModel>>) -> anyhow::Result<()> {
    let socket = UdpSocket::bind("[::]:123")?;
    // Wake the serve loop periodically even with no traffic, so it can advance
    // its supervisor heartbeat during idle.
    socket.set_read_timeout(Some(Duration::from_secs(2)))?;
    log::info!("NTP server listening on [::]:123 (dual-stack)");

    // Pin the serve loop to APP_CPU (Core 1). The Ethernet driver, lwIP/tcpip
    // task, and the main task all live on PRO_CPU (Core 0); isolating the
    // request/timestamp path on the other core cuts scheduling jitter in the
    // T2/T4 captures. Set the pin only for this spawn, then restore the default
    // so other threads aren't affected. (Reversible — see Phase B notes.)
    ThreadSpawnConfiguration {
        pin_to_core: Some(Core::Core1),
        ..Default::default()
    }
    .set()?;

    let spawned = thread::Builder::new()
        .name("ntp".into())
        .stack_size(8 * 1024)
        .spawn(move || serve_loop(socket, clock));

    // Restore default affinity regardless of spawn outcome.
    ThreadSpawnConfiguration::default().set()?;
    spawned?;

    Ok(())
}

fn serve_loop(socket: UdpSocket, clock: Arc<Mutex<ClockModel>>) {
    let mut buf = [0u8; RECV_BUF_LEN];
    let mut limiter = RateLimiter::new(RL_BURST, RL_REFILL_INTERVAL_US);
    loop {
        // Heartbeat for the supervisor — bumped every iteration, including the
        // idle read-timeout wakeups below.
        NTP_BEAT.fetch_add(1, Ordering::Relaxed);
        let (n, peer) = match socket.recv_from(&mut buf) {
            Ok(v) => v,
            // Idle read-timeout: no traffic, just loop (and heartbeat).
            Err(e) if e.kind() == ErrorKind::WouldBlock || e.kind() == ErrorKind::TimedOut => {
                continue;
            }
            Err(e) => {
                log::warn!("recv_from error: {:?}", e);
                continue;
            }
        };
        let t2_us = unsafe { esp_timer_get_time() };

        if n < NTP_PACKET_LEN {
            continue;
        }
        let mode = buf[0] & 0b0000_0111;
        if mode != 3 {
            continue;
        }
        let client_poll = buf[2] as i8;
        let mut originate_ts = [0u8; 8];
        originate_ts.copy_from_slice(&buf[40..48]);

        // Per-source rate limit: an over-eager client gets a RATE Kiss-o'-Death
        // (telling it to back off) instead of a full reply, and we skip the
        // clock work entirely.
        if !limiter.allow(ip_key(&peer), t2_us) {
            let kod = build_kod_reply(originate_ts, KISS_RATE);
            let _ = socket.send_to(&kod, peer);
            KOD_SENT.fetch_add(1, Ordering::Relaxed);
            continue;
        }

        // Take a single consistent snapshot of the clock model, then compute
        // every timestamp from it lock-free. This keeps the lock held for the
        // minimum time and, crucially, means no lock sits between the T4 read
        // and the actual send (lock contention would otherwise add asymmetry).
        let model = clock::lock(&clock).clone();
        let synced = model.is_synchronized_at(t2_us);
        let t2_ntp = model.ntp_at_monotonic(t2_us).unwrap_or(0);
        let ref_ntp = model.reference_ntp().unwrap_or(0);
        let root_dispersion = model.root_dispersion_short_at(t2_us);

        // Build the reply with a placeholder transmit timestamp...
        let mut reply = build_ntp_reply(&NtpReplyInputs {
            originate_ts,
            client_poll,
            t2_ntp,
            t4_ntp: 0,
            ref_ntp,
            synced,
            root_dispersion,
        });

        // ...then stamp T4 as the very last thing before send: read the timer,
        // convert, patch the Transmit Timestamp field (bytes 40–47) in place.
        let t4_us = unsafe { esp_timer_get_time() };
        let t4_ntp = model.ntp_at_monotonic(t4_us).unwrap_or(t2_ntp);
        reply[40..48].copy_from_slice(&t4_ntp.to_be_bytes());

        if let Err(e) = socket.send_to(&reply, peer) {
            log::warn!("send_to {peer:?} error: {e:?}");
            continue;
        }
        REQUESTS_SERVED.fetch_add(1, Ordering::Relaxed);
    }
}

/// Stable non-zero rate-limiter key for a client, derived from its IP only
/// (port ignored, so retries from the same host share a bucket). The high tag
/// bits guarantee the key is never the limiter's 0 empty-slot sentinel.
fn ip_key(addr: &SocketAddr) -> u64 {
    match addr.ip() {
        IpAddr::V4(a) => 0x4000_0000_0000_0000 | u32::from_be_bytes(a.octets()) as u64,
        IpAddr::V6(a) => {
            let o = a.octets();
            let hi = u64::from_be_bytes(o[0..8].try_into().unwrap());
            let lo = u64::from_be_bytes(o[8..16].try_into().unwrap());
            0x8000_0000_0000_0000 | (hi ^ lo)
        }
    }
}
