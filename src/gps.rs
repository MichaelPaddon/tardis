//! NMEA reader thread (hardware shell). Pure parsing lives in `tardis::nmea_parse`.

#![cfg(target_os = "espidf")]

use std::sync::atomic::Ordering;
use std::sync::{Arc, Mutex};
use std::thread;

use esp_idf_svc::hal::gpio::{Gpio36, OutputPin};
use esp_idf_svc::hal::uart::{config, UartDriver, UART1};
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::sys::esp_timer_get_time;
use tardis::clock_core::{date_plausible, ClockModel};
use tardis::nmea_parse::{nmea_command, parse_sentence, NmeaTime};

use crate::clock;
use crate::supervise::NMEA_BEAT;

const RX_BUF_LEN: usize = 256;
const LINE_BUF_LEN: usize = 128;

/// PMTK314 (SET_NMEA_OUTPUT): emit only RMC (field 1) and GGA (field 3) once
/// per fix; disable everything else (GLL/VTG/GSA/GSV/…). Trimming the per-second
/// burst keeps RMC arriving promptly after its PPS edge so PPS↔NMEA pairing
/// stays inside its window even with many satellites — GSV would otherwise grow
/// the burst past the window at 9600 baud. RMC carries time+date; GGA carries
/// the satellite count.
const PMTK_OUTPUT_RMC_GGA: &str = "PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0";

/// Build-time unix epoch (from `build.rs`), used as the date floor for the GPS
/// rollover guard. Falls back to 0 (guard disabled) if the env is somehow unset.
fn build_floor() -> i64 {
    env!("TARDIS_BUILD_EPOCH").parse().unwrap_or(0)
}

pub fn spawn(
    uart: UART1<'static>,
    rx: Gpio36<'static>,
    tx: impl OutputPin + 'static,
    clock_state: Arc<Mutex<ClockModel>>,
) -> anyhow::Result<()> {
    let config = config::Config::new()
        .baudrate(Hertz(9_600))
        .data_bits(config::DataBits::DataBits8)
        .stop_bits(config::StopBits::STOP1)
        .parity_none();

    let driver = UartDriver::new(
        uart,
        tx,
        rx,
        Option::<esp_idf_svc::hal::gpio::AnyIOPin>::None,
        Option::<esp_idf_svc::hal::gpio::AnyIOPin>::None,
        &config,
    )?;

    configure_module(&driver);

    thread::Builder::new()
        .name("nmea".into())
        .stack_size(8 * 1024)
        .spawn(move || reader_loop(driver, clock_state))?;

    log::info!("NMEA reader thread spawned (UART1 @ 9600 baud, RX=GPIO36)");
    Ok(())
}

/// Push our NMEA-output preferences to the GPS module. Best-effort: if the
/// ESP TX line isn't wired to the module's RX, this is simply ignored and we
/// fall back to whatever the module emits by default (the wider pairing window
/// in `clock_core` still tolerates the longer default burst).
fn configure_module(uart: &UartDriver<'static>) {
    let cmd = nmea_command(PMTK_OUTPUT_RMC_GGA);
    match uart.write(cmd.as_bytes()) {
        Ok(_) => log::info!("GPS configured: NMEA output trimmed to RMC + GGA"),
        Err(e) => log::warn!("GPS config write failed: {:?}", e),
    }
}

fn reader_loop(uart: UartDriver<'static>, clock_state: Arc<Mutex<ClockModel>>) {
    let mut rx_buf = [0u8; RX_BUF_LEN];
    let mut line = [0u8; LINE_BUF_LEN];
    let mut line_len = 0usize;

    loop {
        // Heartbeat for the supervisor — the 100-tick read timeout means this
        // advances roughly every 100 ms even when the GPS sends nothing.
        NMEA_BEAT.fetch_add(1, Ordering::Relaxed);
        let n = match uart.read(&mut rx_buf, 100) {
            Ok(n) => n,
            Err(e) => {
                log::warn!("UART read error: {:?}", e);
                continue;
            }
        };
        for &b in &rx_buf[..n] {
            if b == b'\n' || b == b'\r' {
                if line_len > 0 {
                    let recv_us = unsafe { esp_timer_get_time() };
                    if let Ok(s) = core::str::from_utf8(&line[..line_len]) {
                        process_sentence(s, recv_us, &clock_state);
                    }
                    line_len = 0;
                }
            } else if line_len < line.len() {
                line[line_len] = b;
                line_len += 1;
            } else {
                line_len = 0; // overflow — discard line
            }
        }
    }
}

fn process_sentence(sentence: &str, recv_us: i64, clock_state: &Arc<Mutex<ClockModel>>) {
    let update = parse_sentence(sentence);

    // Nothing for us in this sentence — avoid taking the lock.
    if update.satellites.is_none() && update.time == NmeaTime::Ignored {
        return;
    }

    let mut model = clock::lock(clock_state);

    if let Some(sats) = update.satellites {
        model.satellites = sats;
    }

    match update.time {
        NmeaTime::Valid(unix_seconds) => {
            if !date_plausible(unix_seconds, build_floor()) {
                // Fail-safe: the receiver reported a date earlier than this
                // firmware was built (or absurdly far ahead) — almost certainly a
                // GPS week-number rollover. Anchoring to it would serve time
                // ~19.6 yr wrong, so drop it and let the unit go unsynchronized.
                // Deliberately do NOT bump VALID_RMC: a permanently rolled-over
                // receiver streams status-valid RMC forever, and counting it
                // would make the supervisor reboot-loop on a fault a reboot can't
                // fix. Frozen VALID_RMC → no reboot → clean stratum 16.
                model.fix_valid = false;
                clock::IMPLAUSIBLE_DATE.fetch_add(1, Ordering::Relaxed);
                log::warn!(
                    "GPS date {unix_seconds} implausible (< build floor {}) — receiver week rollover? ignoring",
                    build_floor()
                );
            } else {
                model.fix_valid = true;
                // Liveness for the supervisor: the GPS is delivering valid UTC.
                clock::VALID_RMC.fetch_add(1, Ordering::Relaxed);
                if clock::pair(&mut model, unix_seconds, recv_us) {
                    clock::discipline_kernel(&mut model);
                }
            }
        }
        NmeaTime::Invalid => {
            model.fix_valid = false;
        }
        NmeaTime::Ignored => {}
    }
}
