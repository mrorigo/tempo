#![no_main]

use std::fs;
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

use libfuzzer_sys::fuzz_target;

static NEXT_INPUT: AtomicU64 = AtomicU64::new(0);

fuzz_target!(|data: &[u8]| {
    let Ok(binary) = std::env::var("TEMPO_CLI_BIN") else {
        return;
    };
    if data.len() > 16 * 1024 * 1024 {
        return;
    }
    let serial = NEXT_INPUT.fetch_add(1, Ordering::Relaxed);
    let path = std::env::temp_dir().join(format!(
        "tempo-cli-fuzz-{}-{serial}.json",
        std::process::id()
    ));
    if fs::write(&path, data).is_err() {
        return;
    }
    let output = Command::new(binary).arg("validate").arg(&path).output();
    let _ = fs::remove_file(path);
    if let Ok(output) = output {
        assert!(
            matches!(output.status.code(), Some(0 | 2 | 3 | 4 | 5)),
            "CLI returned an unexpected process status"
        );
    }
});
