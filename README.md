# tardis

A stratum-1 NTP/SNTP server: ESP32 firmware that disciplines its clock to a
GPS pulse-per-second (PPS) signal and serves time over Ethernet.

- **Board:** Olimex ESP32-PoE-ISO (LAN8710A PHY, isolated PoE)
- **GPS:** PA1616-class module (NMEA over UART + 1 Hz PPS)
- **Language:** Rust on `esp-idf` (`std`)

## Features

- **PPS-disciplined clock.** The integer UTC second from NMEA (RMC) is paired to
  the precise PPS edge; NTP timestamps extrapolate from that anchor.
- **Hardware edge timestamping.** The PPS edge is latched by the MCPWM capture
  unit (~12.5 ns jitter), with a software GPIO ISR as automatic fallback.
- **Oscillator frequency disciplining.** The local clock's ppm error is measured
  from PPS intervals and corrected, so time between edges stays accurate.
- **Holdover.** On GPS loss the server keeps serving stratum 1 for 60 s on the
  local oscillator with honestly-growing root dispersion, then reports
  unsynchronized so clients fail over.
- **Glitch rejection.** Spurious PPS edges (< 0.9 s apart) are dropped at the
  source.
- **Dual-stack NTP** on `[::]:123` (IPv4 + IPv6).
- **mDNS:** advertises `<name>.local` and an `_ntp._udp` service for discovery;
  the default `ntp-<mac>` name keeps multiple units unique on one network.
- **Self-supervision:** a watchdog/heartbeat supervisor reboots on a thread hang;
  the reset reason is logged at boot.

## Build & flash

Requires the Espressif Rust toolchain (`espup`) and `ldproxy`/`espflash`.

```bash
cargo run            # build, flash, and open the serial monitor
espflash monitor     # attach to a running device
```

By default the device appears on the network as `ntp-<mac>.local`. Query it by name:

```bash
sntp -d ntp-<mac>.local
```

### Device name

The name defaults to `ntp-<mac>` (low three MAC octets, e.g. `ntp-4ef63f`). To
pin an exact name, provision an NVS string in namespace `tardis`, key
`device_name` — when set, it is used verbatim (no MAC suffix). Build an NVS image
from a CSV and flash it to the `nvs` partition:

```csv
key,type,encoding,value
tardis,namespace,,
device_name,data,string,ntp-rack3
```

```bash
python $IDF_PATH/components/nvs_flash/nvs_partition_generator/nvs_partition_gen.py \
    generate name.csv name.bin 0x6000
espflash write-bin <nvs-offset> name.bin
```

## Tests

Pure-logic modules (clock model, NTP wire format, NMEA parsing) have host-side
unit tests that run without hardware:

```bash
cargo hosttest       # alias: cargo test --lib --target x86_64-unknown-linux-gnu
```

## Pinout (ESP32-PoE-ISO)

| Function | GPIO |
|---|---|
| RMII MDC / MDIO | 23 / 18 |
| RMII TXD0 / TXD1 / TX_EN | 19 / 22 / 21 |
| RMII RXD0 / RXD1 / CRS_DV | 25 / 26 / 27 |
| RMII 50 MHz REF_CLK (EMAC output) | 17 |
| PHY power enable | 12 |
| GPS UART RX / TX (UART1, 9600) | 36 / 4 |
| GPS PPS (UEXT pin 5) | 16 |

## Layout

- `src/lib.rs` + `clock_core.rs`, `ntp_wire.rs`, `nmea_parse.rs` — pure,
  platform-independent logic, exercised by `cargo hosttest`.
- `src/main.rs` and the device shells (`eth.rs`, `gps.rs`, `pps.rs`,
  `pps_capture.rs`, `ntp.rs`, `clock.rs`, `mdns.rs`, `status.rs`, `supervise.rs`)
  — `esp-idf` hardware integration.
- `enclosure/` — 3D-printable case (CAD source + renders).
