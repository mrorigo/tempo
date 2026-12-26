use std::fs;
use std::process::Command;
use std::time::{SystemTime, UNIX_EPOCH};

fn fixture_path(label: &str) -> std::path::PathBuf {
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .expect("system clock after Unix epoch")
        .as_nanos();
    std::env::temp_dir().join(format!(
        "tempo-cli-{}-{label}-{stamp}.json",
        std::process::id()
    ))
}

fn request_json() -> &'static str {
    r#"{
      "schema_version": 1,
      "frame": "warehouse",
      "length_unit": "m",
      "vehicle": {"kind": "holonomic"},
      "seconds_per_tick": "1/1",
      "heading": ["1/1", "0/1"],
      "path": [{"line": [["0/1", "0/1"], ["10/1", "0/1"]]}],
      "limits": {
        "linear_speed": "2/1",
        "linear_acceleration": "1/1",
        "linear_jerk": "1/1",
        "angular_speed": "2/1",
        "angular_acceleration": "2/1",
        "angular_jerk": "2/1"
      },
      "timing": {"mode": "exact_ticks", "ticks": "10"},
      "budget": {
        "arithmetic": "100000",
        "subdivision": "10000",
        "sqrt_refinement": "10000",
        "candidates": "100",
        "max_depth": "24"
      }
    }"#
}

#[test]
fn parameterized_candidate_round_trips_through_independent_cli_verify() {
    let request_path = fixture_path("request");
    let candidate_path = fixture_path("candidate");
    fs::write(&request_path, request_json()).expect("write request fixture");

    let parameterized = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("parameterize")
        .arg(&request_path)
        .output()
        .expect("run parameterize");
    assert!(
        parameterized.status.success(),
        "{}",
        String::from_utf8_lossy(&parameterized.stderr)
    );
    let output: serde_json::Value =
        serde_json::from_slice(&parameterized.stdout).expect("parse parameterize output");
    assert_eq!(output["status"], "certified");
    fs::write(
        &candidate_path,
        serde_json::to_vec(&output["candidate"]).expect("serialize candidate fixture"),
    )
    .expect("write candidate fixture");

    let verified = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("verify")
        .arg(&request_path)
        .arg(&candidate_path)
        .output()
        .expect("run verify");
    assert!(
        verified.status.success(),
        "{}",
        String::from_utf8_lossy(&verified.stderr)
    );
    let verified_json: serde_json::Value =
        serde_json::from_slice(&verified.stdout).expect("parse verify output");
    assert_eq!(verified_json["status"], "certified");

    let _ = fs::remove_file(request_path);
    let _ = fs::remove_file(candidate_path);
}

#[test]
fn request_parser_rejects_unknown_fields_and_noncanonical_rationals() {
    let request_path = fixture_path("invalid-request");
    let unknown_field = request_json().replace("\"frame\":", "\"surprise\": true, \"frame\":");
    fs::write(&request_path, unknown_field).expect("write invalid request");
    let unknown_result = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("validate")
        .arg(&request_path)
        .output()
        .expect("run validate");
    assert_eq!(unknown_result.status.code(), Some(4));

    let noncanonical = request_json().replace("\"10/1\"", "\"010/1\"");
    fs::write(&request_path, noncanonical).expect("write noncanonical request");
    let canonical_result = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("validate")
        .arg(&request_path)
        .output()
        .expect("run validate");
    assert_eq!(canonical_result.status.code(), Some(4));
    let _ = fs::remove_file(request_path);
}
