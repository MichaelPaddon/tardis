fn main() {
    // Only emit ESP-IDF sysenv outputs when building for the espidf target.
    // For host builds (e.g. `cargo hosttest`) this is a no-op.
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("espidf") {
        embuild::espidf::sysenv::output();
    }
}
