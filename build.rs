fn main() {
    // Build epoch (unix seconds) — used as a date floor by the GPS rollover
    // fail-safe guard. Firmware cannot legitimately run before it was built, so
    // any GPS date earlier than this is implausible (receiver week-number
    // rollover). Cargo caches build-script output, so this advances on a clean
    // rebuild rather than every incremental build — fine for a rollback floor.
    let epoch = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    println!("cargo:rustc-env=TARDIS_BUILD_EPOCH={epoch}");

    // Only emit ESP-IDF sysenv outputs when building for the espidf target.
    // For host builds (e.g. `cargo hosttest`) this is a no-op.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("espidf") {
        embuild::espidf::sysenv::output();
    }
}
