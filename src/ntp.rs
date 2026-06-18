//! NTP/SNTP server (UDP 123). Hardware shell over `tardis::ntp_wire`.

#![cfg(target_os = "espidf")]

use std::io::ErrorKind;
use std::net::UdpSocket;
use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::Duration;

use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::sys::esp_timer_get_time;
use tardis::clock_core::ClockModel;
use tardis::ntp_wire::{build_ntp_reply, NtpReplyInputs, NTP_PACKET_LEN};

use crate::clock::REQUESTS_SERVED;
use crate::supervise::NTP_BEAT;

// Generously sized so we don't silently truncate larger datagrams
// (e.g. NTPv4 + symmetric-key MAC, ~68 bytes).
const RECV_BUF_LEN: usize = 512;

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

        // Take a single consistent snapshot of the clock model, then compute
        // every timestamp from it lock-free. This keeps the lock held for the
        // minimum time and, crucially, means no lock sits between the T4 read
        // and the actual send (lock contention would otherwise add asymmetry).
        let model = {
            let m = lock_clock(&clock);
            m.clone()
        };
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

#[inline]
fn lock_clock(clock: &Arc<Mutex<ClockModel>>) -> std::sync::MutexGuard<'_, ClockModel> {
    match clock.lock() {
        Ok(g) => g,
        Err(p) => p.into_inner(),
    }
}
