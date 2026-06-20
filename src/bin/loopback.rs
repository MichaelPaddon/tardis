//! Host-side loopback NTP server for end-to-end validation.
//!
//! Runs the firmware's clock / NTP / NMEA logic on Linux, with synthetic GPS
//! data (1 Hz fake PPS + RMC sentences derived from system time).
//!
//! Run:    `cargo loopback` (alias for `cargo run --bin tardis-loopback ...`)
//! Probe:  `sntp -K /dev/null -p 12123 ::1`

#[cfg(target_os = "espidf")]
fn main() {
    eprintln!("tardis-loopback is for the host; the device runs the `tardis` binary.");
}

#[cfg(not(target_os = "espidf"))]
fn main() -> std::io::Result<()> {
    host::run()
}

#[cfg(not(target_os = "espidf"))]
mod host {
    use std::net::UdpSocket;
    use std::sync::atomic::Ordering;
    use std::sync::{Arc, Mutex, OnceLock};
    use std::thread;
    use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

    use tardis::clock_core::{
        ClockModel, PPS_COUNTER, PPS_LATEST_US, REQUESTS_SERVED,
    };
    use tardis::nmea_parse::{parse_to_unix_time, NmeaTime};
    use tardis::ntp_wire::{build_ntp_reply, NtpReplyInputs, NTP_PACKET_LEN};

    const DEFAULT_PORT: u16 = 12123;
    const RECV_BUF_LEN: usize = 512;

    static START: OnceLock<Instant> = OnceLock::new();

    fn monotonic_us() -> i64 {
        START.get_or_init(Instant::now).elapsed().as_micros() as i64
    }

    pub fn run() -> std::io::Result<()> {
        // Initialize the monotonic clock origin before any thread reads it.
        START.get_or_init(Instant::now);

        let port: u16 = std::env::var("LOOPBACK_PORT")
            .ok()
            .and_then(|s| s.parse().ok())
            .unwrap_or(DEFAULT_PORT);

        let clock = Arc::new(Mutex::new(ClockModel::new()));

        // Driver thread: fakes PPS + emits NMEA every wall-clock second.
        {
            let clock = clock.clone();
            thread::Builder::new()
                .name("driver".into())
                .spawn(move || driver_loop(clock))
                .expect("spawn driver");
        }

        let socket = UdpSocket::bind(("::", port))?;
        eprintln!("tardis-loopback listening on [::]:{}", port);
        ntp_loop(socket, clock);
        Ok(())
    }

    fn driver_loop(clock: Arc<Mutex<ClockModel>>) {
        loop {
            // Sleep to the next wall-clock second boundary so the fake PPS
            // aligns with system time. This matters because `sntp` probes
            // compare our response against the client's own SystemTime.
            sleep_to_next_second();

            // 1. Fire fake PPS.
            let pps_us = monotonic_us();
            PPS_LATEST_US.store(pps_us, Ordering::Release);
            PPS_COUNTER.fetch_add(1, Ordering::Release);

            // 2. ~50 ms later, generate an RMC for the current UTC second.
            thread::sleep(Duration::from_millis(50));
            let unix_seconds = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_secs() as i64)
                .unwrap_or(0);
            let sentence = format_gprmc(unix_seconds);
            let recv_us = monotonic_us();

            match parse_to_unix_time(&sentence) {
                NmeaTime::Valid(s) => {
                    let mut m = clock.lock().unwrap_or_else(|p| p.into_inner());
                    let pps_counter = PPS_COUNTER.load(Ordering::Acquire);
                    let pps_us_now = PPS_LATEST_US.load(Ordering::Acquire);
                    let paired = m.pair_with_pps(s, recv_us, pps_counter, pps_us_now);
                    m.fix_valid = true;
                    if paired {
                        eprintln!("pps_pair: counter={} unix={}", pps_counter, s);
                    }
                }
                NmeaTime::Invalid => {
                    clock.lock().unwrap_or_else(|p| p.into_inner()).fix_valid = false;
                }
                NmeaTime::Ignored => {}
            }
        }
    }

    fn ntp_loop(socket: UdpSocket, clock: Arc<Mutex<ClockModel>>) {
        let mut buf = [0u8; RECV_BUF_LEN];
        loop {
            let (n, peer) = match socket.recv_from(&mut buf) {
                Ok(v) => v,
                Err(e) => {
                    eprintln!("recv_from: {}", e);
                    continue;
                }
            };
            let t2_us = monotonic_us();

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

            let (t2_ntp, ref_ntp, synced, root_dispersion) = {
                let m = clock.lock().unwrap_or_else(|p| p.into_inner());
                let synced = m.is_synchronized_at(t2_us);
                let t2 = m.ntp_at_monotonic(t2_us).unwrap_or(0);
                let r = m.reference_ntp().unwrap_or(0);
                let disp = m.root_dispersion_short_at(t2_us);
                (t2, r, synced, disp)
            };

            let t4_us = monotonic_us();
            let t4_ntp = {
                let m = clock.lock().unwrap_or_else(|p| p.into_inner());
                m.ntp_at_monotonic(t4_us).unwrap_or(t2_ntp)
            };

            let reply = build_ntp_reply(&NtpReplyInputs {
                originate_ts,
                client_poll,
                t2_ntp,
                t4_ntp,
                ref_ntp,
                synced,
                root_dispersion,
            });

            if let Err(e) = socket.send_to(&reply, peer) {
                eprintln!("send_to {peer}: {e}");
                continue;
            }
            REQUESTS_SERVED.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Sleep until the next wall-clock second boundary (so fake PPS is aligned).
    fn sleep_to_next_second() {
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default();
        let micros_into_second = now.subsec_micros() as u64;
        let sleep_us = 1_000_000 - micros_into_second;
        thread::sleep(Duration::from_micros(sleep_us));
    }

    /// Build a valid `$GPRMC` sentence for the given unix-seconds value.
    fn format_gprmc(unix_seconds: i64) -> String {
        let dt = chrono::DateTime::<chrono::Utc>::from_timestamp(unix_seconds, 0)
            .expect("timestamp in range");
        let time = dt.format("%H%M%S.000");
        let date = dt.format("%d%m%y");
        let body = format!(
            "GPRMC,{},A,0000.0000,N,00000.0000,W,0.0,0.0,{},,",
            time, date
        );
        let cs = body.bytes().fold(0u8, |a, b| a ^ b);
        format!("${}*{:02X}", body, cs)
    }
}
