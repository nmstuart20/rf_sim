//! Regenerate the operator protocol schema with cargo xtask schema.
#![forbid(unsafe_code)]
fn main() -> std::io::Result<()> {
    std::fs::write(
        std::env::args_os().nth(1).expect("output path"),
        iqsim_contracts::control::schema_json(),
    )
}
