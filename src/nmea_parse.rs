//! NMEA sentence → unix-seconds conversion using the stateless
//! `nmea::parse_str()` API.

use nmea::sentences::rmc::RmcStatusOfFix;
use nmea::{parse_str, ParseResult};

/// Result of parsing a single NMEA sentence in our context.
#[derive(Debug, PartialEq, Eq)]
pub enum NmeaTime {
    /// Sentence carried a usable UTC second; here is the unix timestamp.
    Valid(i64),
    /// RMC reported status 'V' (void / no fix). Don't treat as a usable time
    /// source, but do mark the model's `fix_valid` flag false.
    Invalid,
    /// Sentence parsed but is not one we use (GSV, VTG, …), or it failed
    /// to parse, or required fields were absent (e.g. ZDA without year).
    Ignored,
}

/// Everything we extract from a single NMEA sentence in one parse pass.
#[derive(Debug, PartialEq, Eq)]
pub struct NmeaUpdate {
    /// UTC timestamp, if this sentence carried one (RMC/ZDA).
    pub time: NmeaTime,
    /// Satellites used in the fix, if this sentence reported it (GGA).
    pub satellites: Option<u8>,
}

/// Parse a single NMEA sentence once, extracting both the UTC timestamp
/// (from RMC/ZDA) and the satellite count (from GGA). A given sentence
/// carries at most one of these.
pub fn parse_sentence(sentence: &str) -> NmeaUpdate {
    let parsed = match parse_str(sentence) {
        Ok(p) => p,
        Err(_) => {
            return NmeaUpdate {
                time: NmeaTime::Ignored,
                satellites: None,
            }
        }
    };

    match parsed {
        ParseResult::RMC(rmc) => {
            let time = if rmc.status_of_fix == RmcStatusOfFix::Invalid {
                NmeaTime::Invalid
            } else {
                match rmc
                    .fix_date
                    .and_then(|d| rmc.fix_time.map(|t| d.and_time(t)))
                {
                    Some(dt) => NmeaTime::Valid(dt.and_utc().timestamp()),
                    None => NmeaTime::Ignored,
                }
            };
            NmeaUpdate {
                time,
                satellites: None,
            }
        }
        ParseResult::ZDA(zda) => {
            let time = match zda.utc_date_time() {
                Some(dt) => NmeaTime::Valid(dt.and_utc().timestamp()),
                None => NmeaTime::Ignored,
            };
            NmeaUpdate {
                time,
                satellites: None,
            }
        }
        ParseResult::GGA(gga) => NmeaUpdate {
            time: NmeaTime::Ignored,
            satellites: gga.fix_satellites.map(|n| n.min(u8::MAX as u32) as u8),
        },
        _ => NmeaUpdate {
            time: NmeaTime::Ignored,
            satellites: None,
        },
    }
}

/// Try to extract a UTC timestamp from a single NMEA sentence.
pub fn parse_to_unix_time(sentence: &str) -> NmeaTime {
    parse_sentence(sentence).time
}

/// NMEA checksum: XOR of every byte of `body` (the text between `$` and `*`),
/// formatted as two uppercase hex digits.
pub fn nmea_checksum(body: &str) -> String {
    format!("{:02X}", body.bytes().fold(0u8, |acc, b| acc ^ b))
}

/// Assemble a complete `$<body>*CS\r\n` NMEA command sentence, e.g. an MTK
/// `PMTK` configuration command. `body` is the text between `$` and `*`.
pub fn nmea_command(body: &str) -> String {
    format!("${}*{}\r\n", body, nmea_checksum(body))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rmc(body: &str) -> String {
        format!("${}*{}", body, nmea_checksum(body))
    }

    #[test]
    fn nmea_command_appends_checksum_and_crlf() {
        // PMTK314 enabling RMC + GGA only. Checksum is the XOR of the body;
        // verify the full framed command byte-for-byte.
        let body = "PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0";
        let cmd = nmea_command(body);
        assert!(cmd.starts_with('$'));
        assert!(cmd.ends_with("\r\n"));
        let expected = format!("${}*{}\r\n", body, nmea_checksum(body));
        assert_eq!(cmd, expected);
        // Round-trip: the checksum we appended must validate.
        assert_eq!(
            nmea_checksum(body),
            cmd[1..cmd.len() - 2].split('*').nth(1).unwrap()
        );
    }

    #[test]
    fn rmc_status_a_yields_unix_seconds() {
        // 26 January 2024, 12:00:00 UTC. Unix epoch seconds = 1_706_270_400.
        let body = "GPRMC,120000.000,A,5321.6802,N,00630.3372,W,0.0,0.0,260124,,";
        let s = rmc(body);
        assert_eq!(parse_to_unix_time(&s), NmeaTime::Valid(1_706_270_400));
    }

    #[test]
    fn rmc_status_v_reports_invalid() {
        let body = "GPRMC,120000.000,V,,,,,,,260124,,";
        let s = rmc(body);
        assert_eq!(parse_to_unix_time(&s), NmeaTime::Invalid);
    }

    #[test]
    fn zda_yields_unix_seconds() {
        // ZDA: 12:34:56 on 15 May 2026. Unix = 1_778_589_296.
        let body = "GPZDA,123456.00,15,05,2026,00,00";
        let s = rmc(body);
        let result = parse_to_unix_time(&s);
        // Compute expected via chrono for clarity.
        use chrono::{NaiveDate, NaiveTime};
        let expected = NaiveDate::from_ymd_opt(2026, 5, 15)
            .unwrap()
            .and_time(NaiveTime::from_hms_opt(12, 34, 56).unwrap())
            .and_utc()
            .timestamp();
        assert_eq!(result, NmeaTime::Valid(expected));
    }

    #[test]
    fn vtg_is_ignored() {
        let body = "GPVTG,054.7,T,034.4,M,005.5,N,010.2,K";
        let s = rmc(body);
        assert_eq!(parse_to_unix_time(&s), NmeaTime::Ignored);
    }

    #[test]
    fn garbage_is_ignored() {
        assert_eq!(parse_to_unix_time("this is not nmea"), NmeaTime::Ignored);
        assert_eq!(parse_to_unix_time(""), NmeaTime::Ignored);
    }

    #[test]
    fn rmc_without_date_is_ignored() {
        // Status 'A' but date field empty.
        let body = "GPRMC,120000.000,A,5321.6802,N,00630.3372,W,0.0,0.0,,,";
        let s = rmc(body);
        assert_eq!(parse_to_unix_time(&s), NmeaTime::Ignored);
    }

    #[test]
    fn gga_reports_satellite_count() {
        // GGA with 8 satellites used in the fix.
        let body = "GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,";
        let s = rmc(body);
        let update = parse_sentence(&s);
        assert_eq!(update.satellites, Some(8));
        // GGA carries no date, so it yields no usable time for us.
        assert_eq!(update.time, NmeaTime::Ignored);
    }

    #[test]
    fn rmc_carries_no_satellite_count() {
        let body = "GPRMC,120000.000,A,5321.6802,N,00630.3372,W,0.0,0.0,260124,,";
        let s = rmc(body);
        assert_eq!(parse_sentence(&s).satellites, None);
    }

    #[test]
    fn gnrmc_multi_constellation_yields_unix_seconds() {
        // Multi-constellation talker prefix "GN". The PA1616D emits these
        // when a fix uses GPS + GLONASS. Should parse identically to GPRMC.
        let body = "GNRMC,120000.000,A,5321.6802,N,00630.3372,W,0.0,0.0,260124,,";
        let s = rmc(body);
        assert_eq!(parse_to_unix_time(&s), NmeaTime::Valid(1_706_270_400));
    }
}
