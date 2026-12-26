// Rust guideline compliant 2026-12-26
#![forbid(unsafe_code)]

use std::process::ExitCode;

fn main() -> ExitCode {
    eprintln!("tempo CLI is scaffolded; commands are introduced in Stage 3.");
    ExitCode::SUCCESS
}
