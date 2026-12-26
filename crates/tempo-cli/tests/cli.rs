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
        "candidates": "10000",
        "max_depth": "24"
      }
    }"#
}

#[test]
fn parameterized_candidate_round_trips_through_independent_cli_verify() {
    let request_path = fixture_path("request");
    let candidate_path = fixture_path("candidate");
    let times_path = fixture_path("times");
    let export_config_path = fixture_path("export-config");
    let export_path = fixture_path("export");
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

    let mut tampered_candidate = output["candidate"].clone();
    tampered_candidate["frame"] = serde_json::json!("other-frame");
    fs::write(
        &candidate_path,
        serde_json::to_vec(&tampered_candidate).expect("serialize tampered candidate"),
    )
    .expect("write tampered candidate");
    let tampered = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("verify")
        .arg(&request_path)
        .arg(&candidate_path)
        .output()
        .expect("verify candidate with changed frame");
    assert_eq!(tampered.status.code(), Some(5));
    assert!(String::from_utf8_lossy(&tampered.stderr).contains("identity does not match"));
    fs::write(
        &candidate_path,
        serde_json::to_vec(&output["candidate"]).expect("serialize original candidate"),
    )
    .expect("restore candidate fixture");

    fs::write(
        &times_path,
        r#"{"schema_version":1,"times":["0/1","5/1","10/1"]}"#,
    )
    .expect("write times fixture");
    let sampled = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("sample")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&times_path)
        .output()
        .expect("run sample");
    assert!(
        sampled.status.success(),
        "{}",
        String::from_utf8_lossy(&sampled.stderr)
    );
    let sampled_json: serde_json::Value =
        serde_json::from_slice(&sampled.stdout).expect("parse sample output");
    assert_eq!(sampled_json["source_verified"], true);
    assert_eq!(sampled_json["samples"][1]["position"][0], "5/1");

    fs::write(&times_path, r#"{"schema_version":1,"times":["5/1","0/1"]}"#)
        .expect("write unsorted times fixture");
    let unsorted = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("sample")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&times_path)
        .output()
        .expect("run sample");
    assert_eq!(unsorted.status.code(), Some(4));

    fs::write(
        &export_config_path,
        r#"{
          "schema_version":1,
          "max_position_error":"1/100",
          "max_angle_error":"1/100",
          "max_pieces":"64",
          "chart_resolution":"64",
          "max_depth":"12"
        }"#,
    )
    .expect("write export config fixture");
    let exported = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("export")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&export_config_path)
        .output()
        .expect("run export");
    assert!(
        exported.status.success(),
        "{}",
        String::from_utf8_lossy(&exported.stderr)
    );
    let exported_json: serde_json::Value =
        serde_json::from_slice(&exported.stdout).expect("parse export output");
    assert_eq!(exported_json["schema_version"], 1);
    assert!(
        !exported_json["pieces"]
            .as_array()
            .expect("piece list")
            .is_empty()
    );
    fs::write(&export_path, &exported.stdout).expect("write export fixture");

    let stop_path = fixture_path("stop-request");
    let request_value: serde_json::Value =
        serde_json::from_str(request_json()).expect("parse request fixture");
    let stop_value = serde_json::json!({
        "schema_version": 1,
        "request": request_value,
        "authorized_stop": {"segment": "0", "u": "1/1"},
        "initial_progress_rate": "1/10",
        "initial_progress_acceleration": "0/1",
        "duration_ticks": "10",
    });
    fs::write(
        &stop_path,
        serde_json::to_vec(&stop_value).expect("serialize stop request"),
    )
    .expect("write stop request");
    let stopped = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("stop")
        .arg(&stop_path)
        .output()
        .expect("run stop");
    assert!(
        stopped.status.success(),
        "{}",
        String::from_utf8_lossy(&stopped.stderr)
    );
    let stopped_json: serde_json::Value =
        serde_json::from_slice(&stopped.stdout).expect("parse stop output");
    assert_eq!(stopped_json["status"], "certified");
    assert!(stopped_json["candidate"]["boundaries"].is_object());
    fs::write(
        &candidate_path,
        serde_json::to_vec(&stopped_json["candidate"]).expect("serialize stop candidate"),
    )
    .expect("write stop candidate");
    let stopped_verified = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("verify")
        .arg(&request_path)
        .arg(&candidate_path)
        .output()
        .expect("verify stop candidate");
    assert!(
        stopped_verified.status.success(),
        "{}",
        String::from_utf8_lossy(&stopped_verified.stderr)
    );
    fs::write(&times_path, r#"{"schema_version":1,"times":["0/1"]}"#)
        .expect("write stop sample time");
    let stop_sample = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("sample")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&times_path)
        .output()
        .expect("sample stop candidate");
    assert!(
        stop_sample.status.success(),
        "{}",
        String::from_utf8_lossy(&stop_sample.stderr)
    );
    let stop_sample_json: serde_json::Value =
        serde_json::from_slice(&stop_sample.stdout).expect("parse stop sample");
    assert_eq!(stop_sample_json["source_verified"], true);
    assert_eq!(stop_sample_json["samples"][0]["velocity"][0], "1/1");

    let _ = fs::remove_file(request_path);
    let _ = fs::remove_file(candidate_path);
    let _ = fs::remove_file(times_path);
    let _ = fs::remove_file(export_config_path);
    let _ = fs::remove_file(export_path);
    let _ = fs::remove_file(stop_path);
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

#[test]
fn cli_parameterization_enforces_optional_signed_axis_limits() {
    let request_path = fixture_path("axis-request");
    let mut request: serde_json::Value =
        serde_json::from_str(request_json()).expect("parse request fixture");
    request["axis_limits"] = serde_json::json!({
        "velocity_x": {"lower": "-2/1", "upper": "2/1"},
        "velocity_y": {"lower": "0/1", "upper": "0/1"},
        "acceleration_x": {"lower": "-1/1", "upper": "1/1"},
        "acceleration_y": {"lower": "0/1", "upper": "0/1"},
        "jerk_x": {"lower": "-1/1", "upper": "1/1"},
        "jerk_y": {"lower": "0/1", "upper": "0/1"}
    });
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize axis request"),
    )
    .expect("write axis request");
    let accepted = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("parameterize")
        .arg(&request_path)
        .output()
        .expect("parameterize within axis limits");
    assert!(
        accepted.status.success(),
        "{}",
        String::from_utf8_lossy(&accepted.stderr)
    );

    request["axis_limits"]["velocity_x"]["upper"] = serde_json::json!("1/1");
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize restrictive axis request"),
    )
    .expect("write restrictive axis request");
    let rejected = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("parameterize")
        .arg(&request_path)
        .output()
        .expect("parameterize outside axis limits");
    assert_eq!(rejected.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&rejected.stderr).contains("AxisLimitViolation"));
    let _ = fs::remove_file(request_path);
}

#[test]
fn cli_accepts_and_validates_configured_numeric_limits() {
    let request_path = fixture_path("numeric-request");
    let mut request: serde_json::Value =
        serde_json::from_str(request_json()).expect("parse request fixture");
    request["numeric_limits"] = serde_json::json!({
        "max_input_component_bits": "8",
        "max_intermediate_component_bits": "64",
        "max_raw_component_bits": "128"
    });
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize numeric request"),
    )
    .expect("write numeric request");
    let accepted = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("validate")
        .arg(&request_path)
        .output()
        .expect("validate numeric request");
    assert!(
        accepted.status.success(),
        "{}",
        String::from_utf8_lossy(&accepted.stderr)
    );

    request["numeric_limits"]["max_input_component_bits"] = serde_json::json!("0");
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize invalid numeric request"),
    )
    .expect("write invalid numeric request");
    let rejected = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("validate")
        .arg(&request_path)
        .output()
        .expect("validate invalid numeric request");
    assert_eq!(rejected.status.code(), Some(4));
    assert!(String::from_utf8_lossy(&rejected.stderr).contains("invalid numeric limits"));
    let _ = fs::remove_file(request_path);
}

#[test]
fn cli_parameterize_verify_and_sample_affine_heading_laws() {
    let request_path = fixture_path("heading-request");
    let candidate_path = fixture_path("heading-candidate");
    let times_path = fixture_path("heading-times");
    let mut request: serde_json::Value =
        serde_json::from_str(request_json()).expect("parse request fixture");
    request["heading_laws"] = serde_json::json!([{
        "start": ["1/1", "0/1"],
        "end": ["0/1", "1/1"]
    }]);
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize heading request"),
    )
    .expect("write heading request");

    let parameterized = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("parameterize")
        .arg(&request_path)
        .output()
        .expect("parameterize heading request");
    assert!(
        parameterized.status.success(),
        "{}",
        String::from_utf8_lossy(&parameterized.stderr)
    );
    let output: serde_json::Value =
        serde_json::from_slice(&parameterized.stdout).expect("parse parameterize output");
    assert_eq!(output["candidate"]["heading_laws"][0]["end"][0], "0/1");
    fs::write(
        &candidate_path,
        serde_json::to_vec(&output["candidate"]).expect("serialize candidate"),
    )
    .expect("write candidate");

    let verified = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("verify")
        .arg(&request_path)
        .arg(&candidate_path)
        .output()
        .expect("verify heading candidate");
    assert!(
        verified.status.success(),
        "{}",
        String::from_utf8_lossy(&verified.stderr)
    );

    fs::write(&times_path, r#"{"schema_version":1,"times":["5/1"]}"#).expect("write times fixture");
    let sampled = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("sample")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&times_path)
        .output()
        .expect("sample heading candidate");
    assert!(
        sampled.status.success(),
        "{}",
        String::from_utf8_lossy(&sampled.stderr)
    );
    let sampled_json: serde_json::Value =
        serde_json::from_slice(&sampled.stdout).expect("parse sample output");
    assert_eq!(
        sampled_json["samples"][0]["heading"],
        serde_json::json!(["1/2", "1/2"])
    );
    assert_eq!(sampled_json["samples"][0]["angular_velocity"], "3/8");
    let _ = fs::remove_file(request_path);
    let _ = fs::remove_file(candidate_path);
    let _ = fs::remove_file(times_path);
}

#[test]
fn cli_parameterize_verify_and_sample_explicit_holds() {
    let request_path = fixture_path("hold-request");
    let candidate_path = fixture_path("hold-candidate");
    let times_path = fixture_path("hold-times");
    let export_config_path = fixture_path("hold-export-config");
    let mut request: serde_json::Value =
        serde_json::from_str(request_json()).expect("parse request fixture");
    request["timing"] = serde_json::json!({"mode": "any_within", "max_ticks": "20"});
    request["holds"] = serde_json::json!([{
        "after_segment": "0",
        "duration_ticks": "3/1",
        "heading": ["1/1", "0/1"]
    }]);
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize hold request"),
    )
    .expect("write hold request");

    let parameterized = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("parameterize")
        .arg(&request_path)
        .output()
        .expect("parameterize hold request");
    assert!(
        parameterized.status.success(),
        "{}",
        String::from_utf8_lossy(&parameterized.stderr)
    );
    let output: serde_json::Value =
        serde_json::from_slice(&parameterized.stdout).expect("parse parameterize output");
    assert_eq!(output["duration_ticks"], "19/1");
    assert_eq!(output["bounds"][1]["speed_squared"], "0/1");
    fs::write(
        &candidate_path,
        serde_json::to_vec(&output["candidate"]).expect("serialize candidate"),
    )
    .expect("write candidate");

    let verified = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("verify")
        .arg(&request_path)
        .arg(&candidate_path)
        .output()
        .expect("verify hold candidate");
    assert!(
        verified.status.success(),
        "{}",
        String::from_utf8_lossy(&verified.stderr)
    );
    fs::write(&times_path, r#"{"schema_version":1,"times":["17/1"]}"#)
        .expect("write times fixture");
    let sampled = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("sample")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&times_path)
        .output()
        .expect("sample hold candidate");
    assert!(
        sampled.status.success(),
        "{}",
        String::from_utf8_lossy(&sampled.stderr)
    );
    let sampled_json: serde_json::Value =
        serde_json::from_slice(&sampled.stdout).expect("parse sample output");
    assert_eq!(sampled_json["samples"][0]["is_hold"], true);
    assert_eq!(sampled_json["samples"][0]["position"][0], "10/1");
    fs::write(
        &export_config_path,
        r#"{"schema_version":1,"max_position_error":"1/100","max_angle_error":"1/100","max_pieces":"64","chart_resolution":"64","max_depth":"12"}"#,
    )
    .expect("write export config");
    let exported = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("export")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&export_config_path)
        .output()
        .expect("export hold candidate");
    assert!(
        exported.status.success(),
        "{}",
        String::from_utf8_lossy(&exported.stderr)
    );
    let export_json: serde_json::Value =
        serde_json::from_slice(&exported.stdout).expect("parse export output");
    assert!(
        export_json["pieces"]
            .as_array()
            .expect("export pieces")
            .iter()
            .any(|piece| {
                piece["time_end"] == "19/1"
                    && piece["translation"][0][0] == "10/1"
                    && piece["translation"][3][0] == "10/1"
                    && piece["time_start"] == "16/1"
            })
    );
    let _ = fs::remove_file(request_path);
    let _ = fs::remove_file(candidate_path);
    let _ = fs::remove_file(times_path);
    let _ = fs::remove_file(export_config_path);
}

#[test]
fn cli_parameterize_verify_and_sample_explicit_rotation() {
    let request_path = fixture_path("rotation-request");
    let candidate_path = fixture_path("rotation-candidate");
    let times_path = fixture_path("rotation-times");
    let export_config_path = fixture_path("rotation-export-config");
    let mut request: serde_json::Value =
        serde_json::from_str(request_json()).expect("parse request fixture");
    request["timing"] = serde_json::json!({"mode": "any_within", "max_ticks": "20"});
    request["limits"]["angular_jerk"] = serde_json::json!("3/1");
    request["budget"]["candidates"] = serde_json::json!("100000");
    request["heading_laws"] = serde_json::json!([{
        "start": ["0/1", "1/1"],
        "end": ["0/1", "1/1"]
    }]);
    request["rotations"] = serde_json::json!([{
        "start": ["1/1", "0/1"],
        "end": ["0/1", "1/1"],
        "progress_controls": ["0/1", "0/1", "0/1", "1/1", "1/1", "1/1"],
        "duration_ticks": "4/1"
    }]);
    request["knot_constraints"] = serde_json::json!([{
        "stop_policy": "required",
        "turn_allowed": true
    }]);
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize rotation request"),
    )
    .expect("write rotation request");

    let parameterized = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("parameterize")
        .arg(&request_path)
        .output()
        .expect("parameterize rotation request");
    assert!(
        parameterized.status.success(),
        "{}",
        String::from_utf8_lossy(&parameterized.stderr)
    );
    let output: serde_json::Value =
        serde_json::from_slice(&parameterized.stdout).expect("parse parameterize output");
    assert_eq!(output["duration_ticks"], "20/1");
    fs::write(
        &candidate_path,
        serde_json::to_vec(&output["candidate"]).expect("serialize candidate"),
    )
    .expect("write candidate");

    let verified = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("verify")
        .arg(&request_path)
        .arg(&candidate_path)
        .output()
        .expect("verify rotation candidate");
    assert!(
        verified.status.success(),
        "{}",
        String::from_utf8_lossy(&verified.stderr)
    );
    fs::write(&times_path, r#"{"schema_version":1,"times":["2/1"]}"#).expect("write times fixture");
    let sampled = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("sample")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&times_path)
        .output()
        .expect("sample rotation candidate");
    assert!(
        sampled.status.success(),
        "{}",
        String::from_utf8_lossy(&sampled.stderr)
    );
    let sampled_json: serde_json::Value =
        serde_json::from_slice(&sampled.stdout).expect("parse sample output");
    assert_eq!(sampled_json["samples"][0]["is_rotate"], true);
    assert_eq!(
        sampled_json["samples"][0]["heading"],
        serde_json::json!(["1/2", "1/2"])
    );
    fs::write(
        &export_config_path,
        r#"{"schema_version":1,"max_position_error":"1/100","max_angle_error":"1/100","max_pieces":"64","chart_resolution":"256","max_depth":"12"}"#,
    )
    .expect("write export config");
    let exported = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("export")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&export_config_path)
        .output()
        .expect("export rotation candidate");
    assert!(
        exported.status.success(),
        "{}",
        String::from_utf8_lossy(&exported.stderr)
    );
    let export_json: serde_json::Value =
        serde_json::from_slice(&exported.stdout).expect("parse export output");
    assert_eq!(export_json["request"]["frame"], "warehouse");
    assert_eq!(export_json["request"]["length_unit"], "m");
    assert_eq!(export_json["request"]["limits"]["angular_jerk"], "3/1");
    assert_eq!(export_json["candidate"]["vehicle"]["kind"], "holonomic");
    assert!(
        export_json["pieces"]
            .as_array()
            .expect("export pieces")
            .iter()
            .any(|piece| piece["z0"] != piece["z1"])
    );
    let _ = fs::remove_file(request_path);
    let _ = fs::remove_file(candidate_path);
    let _ = fs::remove_file(times_path);
    let _ = fs::remove_file(export_config_path);
}

#[test]
fn cli_no_stop_constraint_selects_compatible_flythrough_candidate() {
    let request_path = fixture_path("no-stop-request");
    let candidate_path = fixture_path("no-stop-candidate");
    let times_path = fixture_path("no-stop-times");
    let mut request: serde_json::Value =
        serde_json::from_str(request_json()).expect("parse request fixture");
    request["path"] = serde_json::json!([
        {"line": [["0/1", "0/1"], ["10/1", "0/1"]]},
        {"line": [["10/1", "0/1"], ["20/1", "0/1"]]}
    ]);
    request["timing"] = serde_json::json!({"mode": "any_within", "max_ticks": "20"});
    request["knot_constraints"] = serde_json::json!([{
        "after_segment": "0",
        "stop_policy": "forbidden",
        "turn_allowed": false
    }]);
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize no-stop request"),
    )
    .expect("write no-stop request");
    let parameterized = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("parameterize")
        .arg(&request_path)
        .output()
        .expect("parameterize no-stop request");
    assert!(
        parameterized.status.success(),
        "{}",
        String::from_utf8_lossy(&parameterized.stderr)
    );
    let output: serde_json::Value =
        serde_json::from_slice(&parameterized.stdout).expect("parse no-stop output");
    assert_eq!(output["status"], "certified");
    fs::write(
        &candidate_path,
        serde_json::to_vec(&output["candidate"]).expect("serialize no-stop candidate"),
    )
    .expect("write no-stop candidate");
    fs::write(&times_path, r#"{"schema_version":1,"times":["10/1"]}"#)
        .expect("write no-stop sample time");
    let sampled = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("sample")
        .arg(&request_path)
        .arg(&candidate_path)
        .arg(&times_path)
        .output()
        .expect("sample fly-through knot");
    assert!(
        sampled.status.success(),
        "{}",
        String::from_utf8_lossy(&sampled.stderr)
    );
    let sampled_json: serde_json::Value =
        serde_json::from_slice(&sampled.stdout).expect("parse no-stop sample");
    assert_ne!(sampled_json["samples"][0]["velocity"][0], "0/1");
    let _ = fs::remove_file(request_path);
    let _ = fs::remove_file(candidate_path);
    let _ = fs::remove_file(times_path);
}

#[test]
fn cli_differential_drive_parameterization_and_verification_include_wheel_bounds() {
    let request_path = fixture_path("drive-request");
    let candidate_path = fixture_path("drive-candidate");
    let mut request: serde_json::Value =
        serde_json::from_str(request_json()).expect("parse request fixture");
    request["vehicle"] = serde_json::json!({
        "kind": "differential_drive",
        "track_width": "1/2",
        "wheel_radius": "1/10",
        "direction": "forward"
    });
    request["wheel_limits"] = serde_json::json!({
        "left_speed": "19/1",
        "right_speed": "19/1",
        "left_acceleration": "10/1",
        "right_acceleration": "10/1",
        "left_jerk": "10/1",
        "right_jerk": "10/1"
    });
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize drive request"),
    )
    .expect("write drive request");
    let parameterized = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("parameterize")
        .arg(&request_path)
        .output()
        .expect("parameterize differential drive request");
    assert!(
        parameterized.status.success(),
        "{}",
        String::from_utf8_lossy(&parameterized.stderr)
    );
    let output: serde_json::Value =
        serde_json::from_slice(&parameterized.stdout).expect("parse parameterization output");
    assert_eq!(output["wheel_bounds"][0]["left_speed_squared"], "5625/16");
    fs::write(
        &candidate_path,
        serde_json::to_vec(&output["candidate"]).expect("serialize candidate"),
    )
    .expect("write candidate");
    let verified = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("verify")
        .arg(&request_path)
        .arg(&candidate_path)
        .output()
        .expect("verify differential drive candidate");
    assert!(
        verified.status.success(),
        "{}",
        String::from_utf8_lossy(&verified.stderr)
    );
    let verified_json: serde_json::Value =
        serde_json::from_slice(&verified.stdout).expect("parse verification output");
    assert_eq!(
        verified_json["wheel_bounds"][0]["right_speed_squared"],
        "5625/16"
    );
    request["wheel_limits"]["left_speed"] = serde_json::json!("18/1");
    fs::write(
        &request_path,
        serde_json::to_vec(&request).expect("serialize restrictive wheel request"),
    )
    .expect("write restrictive wheel request");
    let rejected = Command::new(env!("CARGO_BIN_EXE_tempo"))
        .arg("verify")
        .arg(&request_path)
        .arg(&candidate_path)
        .output()
        .expect("verify against restrictive wheel limit");
    assert_eq!(rejected.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&rejected.stderr).contains("WheelLimitViolation"));
    let _ = fs::remove_file(request_path);
    let _ = fs::remove_file(candidate_path);
}

#[test]
fn parameterization_replays_byte_for_byte_for_the_same_request() {
    let request_path = fixture_path("replay-request");
    fs::write(&request_path, request_json()).expect("write replay request");
    let run = || {
        Command::new(env!("CARGO_BIN_EXE_tempo"))
            .arg("parameterize")
            .arg(&request_path)
            .output()
            .expect("run parameterize")
    };
    let first = run();
    let second = run();
    assert!(
        first.status.success(),
        "{}",
        String::from_utf8_lossy(&first.stderr)
    );
    assert!(
        second.status.success(),
        "{}",
        String::from_utf8_lossy(&second.stderr)
    );
    assert_eq!(first.stdout, second.stdout);
    assert_eq!(first.stderr, second.stderr);
    let _ = fs::remove_file(request_path);
}
