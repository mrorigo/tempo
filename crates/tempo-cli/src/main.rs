// Rust guideline compliant 2026-12-26
#![forbid(unsafe_code)]

use std::io::{self, Read};
use std::process::ExitCode;

use num_bigint::BigInt;
use serde::{Deserialize, Serialize};
use tempo::{
    AxisLimits, BoundaryConditions, BoundaryState, Direction2, DurationRequest, ExportCheckOutcome,
    ExportConfig, ExportIdentity, ExportOutcome, FrameId, GenerateRequest, HeadingLaw,
    LengthConfig, LengthUnit, MotionLimits, NumericLimits, Path, PathLocation, Point2, Rational,
    Segment, SignedLimit, StopOutcome, StopRequest, TickScale, Trajectory, TranslationPhase,
    VerificationConfig, VerifyFailure, VerifyOutcome, WorkBudget, arc_length_bounds,
    check_pose_approximation, export_trajectory, parameterize, plan_stop, verify_trajectory,
    verify_trajectory_with_axis_limits, verify_trajectory_with_boundaries,
};

const MAX_INPUT_BYTES: u64 = 16 * 1024 * 1024;
const MAX_PATH_SEGMENTS: usize = 4096;
const MAX_BUDGET: u64 = 10_000_000;
const MAX_SUBDIVISION_DEPTH: u32 = 64;

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct RequestDto {
    schema_version: u32,
    frame: String,
    length_unit: String,
    vehicle: VehicleDto,
    seconds_per_tick: Rat,
    heading: [Rat; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    heading_laws: Option<Vec<HeadingLawDto>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    holds: Option<Vec<HoldDto>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    rotations: Option<Vec<RotateDto>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    knot_constraints: Option<Vec<KnotConstraintDto>>,
    path: Vec<SegmentDto>,
    limits: LimitsDto,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    numeric_limits: Option<NumericLimitsDto>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    axis_limits: Option<AxisLimitsDto>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    wheel_limits: Option<WheelLimitsDto>,
    timing: TimingDto,
    budget: BudgetDto,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(tag = "kind", deny_unknown_fields)]
enum VehicleDto {
    #[serde(rename = "holonomic")]
    Holonomic,
    #[serde(rename = "differential_drive")]
    DifferentialDrive {
        track_width: Rat,
        wheel_radius: Rat,
        direction: String,
    },
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct LimitsDto {
    linear_speed: Rat,
    linear_acceleration: Rat,
    linear_jerk: Rat,
    angular_speed: Rat,
    angular_acceleration: Rat,
    angular_jerk: Rat,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct NumericLimitsDto {
    #[serde(with = "u64_string")]
    max_input_component_bits: u64,
    #[serde(with = "u64_string")]
    max_intermediate_component_bits: u64,
    #[serde(with = "u64_string")]
    max_raw_component_bits: u64,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct AxisLimitsDto {
    velocity_x: SignedRangeDto,
    velocity_y: SignedRangeDto,
    acceleration_x: SignedRangeDto,
    acceleration_y: SignedRangeDto,
    jerk_x: SignedRangeDto,
    jerk_y: SignedRangeDto,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct WheelLimitsDto {
    left_speed: Rat,
    right_speed: Rat,
    left_acceleration: Rat,
    right_acceleration: Rat,
    left_jerk: Rat,
    right_jerk: Rat,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct SignedRangeDto {
    lower: Rat,
    upper: Rat,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(tag = "mode", deny_unknown_fields)]
enum TimingDto {
    #[serde(rename = "exact_ticks")]
    Exact {
        #[serde(with = "u64_string")]
        ticks: u64,
    },
    #[serde(rename = "at_least")]
    AtLeast {
        #[serde(with = "u64_string")]
        min_ticks: u64,
        #[serde(with = "u64_string")]
        max_ticks: u64,
    },
    #[serde(rename = "any_within")]
    AnyWithin {
        #[serde(with = "u64_string")]
        max_ticks: u64,
    },
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct BudgetDto {
    #[serde(with = "u64_string")]
    arithmetic: u64,
    #[serde(with = "u64_string")]
    subdivision: u64,
    #[serde(with = "u64_string")]
    sqrt_refinement: u64,
    #[serde(with = "u64_string")]
    candidates: u64,
    #[serde(with = "u64_string")]
    max_depth: u64,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(untagged)]
enum SegmentDto {
    Line(LineDto),
    Cubic(CubicDto),
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct LineDto {
    line: [[Rat; 2]; 2],
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct CubicDto {
    cubic: [[Rat; 2]; 4],
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct HeadingLawDto {
    start: [Rat; 2],
    end: [Rat; 2],
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct HoldDto {
    /// Omitted for a hold at the route start; otherwise a canonical segment index.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    after_segment: Option<String>,
    duration_ticks: Rat,
    heading: [Rat; 2],
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct RotateDto {
    /// Omitted for a turn at the route start; otherwise a canonical segment index.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    after_segment: Option<String>,
    start: [Rat; 2],
    end: [Rat; 2],
    progress_controls: Vec<Rat>,
    duration_ticks: Rat,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct KnotConstraintDto {
    /// Omitted for the route start; otherwise a canonical segment index.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    after_segment: Option<String>,
    stop_policy: KnotStopPolicyDto,
    turn_allowed: bool,
}

#[derive(Clone, Copy, Debug, Deserialize, Serialize, PartialEq)]
enum KnotStopPolicyDto {
    #[serde(rename = "allowed")]
    Allowed,
    #[serde(rename = "required")]
    Required,
    #[serde(rename = "forbidden")]
    Forbidden,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct CandidateDto {
    schema_version: u32,
    frame: String,
    length_unit: String,
    vehicle: VehicleDto,
    seconds_per_tick: Rat,
    heading: [Rat; 2],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    heading_laws: Option<Vec<HeadingLawDto>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    holds: Option<Vec<HoldDto>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    rotations: Option<Vec<RotateDto>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    knot_constraints: Option<Vec<KnotConstraintDto>>,
    path: Vec<SegmentDto>,
    phases: Vec<PhaseDto>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    boundaries: Option<BoundaryConditionsDto>,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct BoundaryConditionsDto {
    start: BoundaryStateDto,
    end: BoundaryStateDto,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct BoundaryStateDto {
    velocity_x: Rat,
    velocity_y: Rat,
    acceleration_x: Rat,
    acceleration_y: Rat,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct StopDto {
    schema_version: u32,
    request: RequestDto,
    authorized_stop: PathLocationDto,
    initial_progress_rate: Rat,
    initial_progress_acceleration: Rat,
    #[serde(with = "u64_string")]
    duration_ticks: u64,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct PathLocationDto {
    #[serde(with = "u64_string")]
    segment: u64,
    u: Rat,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct TimesDto {
    schema_version: u32,
    times: Vec<Rat>,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct ExportConfigDto {
    schema_version: u32,
    max_position_error: Rat,
    max_angle_error: Rat,
    #[serde(with = "u64_string")]
    max_pieces: u64,
    #[serde(with = "u64_string")]
    chart_resolution: u64,
    #[serde(with = "u64_string")]
    max_depth: u64,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct ExportDto {
    schema_version: u32,
    request: RequestDto,
    candidate: CandidateDto,
    pieces: Vec<ExportPieceDto>,
    global_position_error: Rat,
    global_angle_error: Rat,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct ExportPieceDto {
    time_start: Rat,
    time_end: Rat,
    translation: [[Rat; 2]; 4],
    #[serde(with = "u64_string")]
    quadrant: u64,
    z0: Rat,
    z1: Rat,
    position_error_bound: Rat,
    angle_error_bound: Rat,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct PhaseDto {
    #[serde(with = "u64_string")]
    segment: u64,
    duration_ticks: Rat,
    progress_controls: Vec<Rat>,
}

#[derive(Clone, Debug, Deserialize, Serialize, PartialEq)]
#[serde(transparent)]
struct Rat(String);

mod u64_string {
    use serde::{Deserialize, Deserializer, Serializer, de::Error};

    pub fn serialize<S: Serializer>(value: &u64, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&value.to_string())
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(deserializer: D) -> Result<u64, D::Error> {
        let value = String::deserialize(deserializer)?;
        let parsed = value.parse::<u64>().map_err(D::Error::custom)?;
        if parsed.to_string() != value {
            return Err(D::Error::custom(
                "unsigned integer must be canonical decimal",
            ));
        }
        Ok(parsed)
    }
}

impl Rat {
    fn parse(&self, limits: NumericLimits) -> Result<Rational, String> {
        let (numerator, denominator) = self
            .0
            .split_once('/')
            .ok_or_else(|| format!("rational {:?} must use n/d form", self.0))?;
        let numerator = BigInt::parse_bytes(numerator.as_bytes(), 10)
            .ok_or_else(|| format!("invalid rational numerator {:?}", numerator))?;
        let denominator = BigInt::parse_bytes(denominator.as_bytes(), 10)
            .ok_or_else(|| format!("invalid rational denominator {:?}", denominator))?;
        let value = Rational::new(numerator, denominator, limits)
            .map_err(|error| format!("invalid rational: {error:?}"))?;
        if value.canonical_string() != self.0 {
            return Err(format!("rational {:?} is not canonical", self.0));
        }
        Ok(value)
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err((code, message)) => {
            eprintln!("{message}");
            ExitCode::from(code)
        }
    }
}

fn run() -> Result<(), (u8, String)> {
    let mut args = std::env::args().skip(1);
    let command = args.next().ok_or_else(usage)?;
    let first = args.next().ok_or_else(usage)?;
    let second = args.next();
    let third = args.next();
    if args.next().is_some() {
        return Err(usage());
    }
    match command.as_str() {
        "validate" if second.is_none() && third.is_none() => {
            let request = read_json::<RequestDto>(&first)?;
            let _ = build_request(&request)?;
            print_json(&serde_json::json!({"schema_version": 1, "status": "valid"}))
        }
        "length" if second.is_none() && third.is_none() => {
            let request = read_json::<RequestDto>(&first)?;
            validate_budget(request.budget)?;
            let (path, _, _) = build_geometry(&request)?;
            let limits = request_numeric_limits(&request)?;
            let tolerance = Rational::new(BigInt::from(1), BigInt::from(1000), limits)
                .map_err(|error| model_error(format!("{error:?}")))?;
            let mut budget = make_budget(request.budget);
            let result = arc_length_bounds(
                &path,
                &LengthConfig {
                    absolute_tolerance: tolerance,
                    max_depth: request.budget.max_depth as u32,
                    sqrt_refinement_steps: request.budget.sqrt_refinement,
                },
                limits,
                &mut budget,
            )
            .map_err(|error| (3, format!("length unresolved: {error:?}")))?;
            print_json(&serde_json::json!({
                "schema_version": 1,
                "lower": result.lower.canonical_string(),
                "upper": result.upper.canonical_string(),
                "tolerance_met": result.tolerance_met,
                "work": budget.usage(),
            }))
        }
        "parameterize" if second.is_none() && third.is_none() => {
            let request_dto = read_json::<RequestDto>(&first)?;
            let request = build_request(&request_dto)?;
            let holds = build_holds(&request_dto, request.numeric_limits)?;
            let rotations = build_rotations(&request_dto, request.numeric_limits)?;
            let hold_duration = holds
                .iter()
                .try_fold(
                    Rational::zero(request.numeric_limits).map_err(|error| {
                        model_error(format!("invalid numeric limits: {error:?}"))
                    })?,
                    |sum, hold| sum.checked_add(&hold.duration_ticks, request.numeric_limits),
                )
                .map_err(|error| {
                    model_error(format!("hold duration arithmetic failed: {error:?}"))
                })?;
            let fixed_duration = rotations
                .iter()
                .try_fold(hold_duration, |sum, rotate| {
                    sum.checked_add(&rotate.duration_ticks, request.numeric_limits)
                })
                .map_err(|error| {
                    model_error(format!("fixed phase duration arithmetic failed: {error:?}"))
                })?;
            let mut generation_request = request.clone();
            generation_request.duration = movement_duration_request(
                request.duration,
                &fixed_duration,
                request.numeric_limits,
            )?;
            let mut budget = make_budget(request_dto.budget);
            match parameterize_with_knot_policy(&generation_request, &request_dto, &mut budget) {
                tempo::GenerationOutcome::Certified {
                    trajectory,
                    duration_ticks,
                    candidates_attempted,
                    bounds,
                } => {
                    let trajectory = trajectory.trajectory();
                    let candidate = CandidateDto {
                        schema_version: 1,
                        frame: request_dto.frame.clone(),
                        length_unit: request_dto.length_unit.clone(),
                        vehicle: request_dto.vehicle.clone(),
                        seconds_per_tick: request_dto.seconds_per_tick.clone(),
                        heading: request_dto.heading.clone(),
                        heading_laws: request_dto.heading_laws.clone(),
                        holds: request_dto.holds.clone(),
                        rotations: request_dto.rotations.clone(),
                        knot_constraints: request_dto.knot_constraints.clone(),
                        path: request_dto.path.clone(),
                        phases: trajectory
                            .phases()
                            .iter()
                            .map(|phase| PhaseDto {
                                segment: phase.segment as u64,
                                duration_ticks: Rat(phase.duration_ticks.canonical_string()),
                                progress_controls: phase
                                    .progress
                                    .controls()
                                    .iter()
                                    .map(|value| Rat(value.canonical_string()))
                                    .collect(),
                            })
                            .collect(),
                        boundaries: None,
                    };
                    let mut bounds = bounds;
                    let mut wheel_bounds = Vec::new();
                    let total_duration = duration_ticks
                        .checked_add(&fixed_duration, request.numeric_limits)
                        .map_err(|error| {
                            model_error(format!("total duration overflow: {error:?}"))
                        })?;
                    if request_dto.axis_limits.is_some()
                        || request_dto.heading_laws.is_some()
                        || request_dto.holds.is_some()
                        || request_dto.rotations.is_some()
                        || request_dto.knot_constraints.is_some()
                        || matches!(request_dto.vehicle, VehicleDto::DifferentialDrive { .. })
                    {
                        let candidate_trajectory =
                            build_candidate(&request_dto, &candidate, request.numeric_limits)?;
                        match verify_candidate(
                            &candidate_trajectory,
                            &candidate,
                            &request,
                            &request_dto,
                            &mut budget,
                            &mut wheel_bounds,
                        )? {
                            VerifyOutcome::Certified {
                                bounds: verified_bounds,
                                ..
                            } => bounds = verified_bounds,
                            VerifyOutcome::Rejected { reason } => {
                                return Err((
                                    2,
                                    format!("request verification rejected candidate: {reason:?}"),
                                ));
                            }
                            VerifyOutcome::Undetermined { reason, work } => {
                                return Err((
                                    3,
                                    format!(
                                        "request verification unresolved ({reason:?}): {work:?}"
                                    ),
                                ));
                            }
                        }
                    }
                    let output = serde_json::json!({
                        "schema_version": 1,
                        "status": "certified",
                        "duration_ticks": total_duration.canonical_string(),
                        "candidates_attempted": candidates_attempted.to_string(),
                        "bounds": bounds.iter().map(|bound| serde_json::json!({
                            "phase": bound.phase.to_string(),
                            "speed_squared": bound.speed_squared.canonical_string(),
                            "acceleration_squared": bound.acceleration_squared.canonical_string(),
                            "jerk_squared": bound.jerk_squared.canonical_string(),
                            "angular_speed_squared": bound.angular_speed_squared.canonical_string(),
                            "angular_acceleration_squared": bound.angular_acceleration_squared.canonical_string(),
                            "angular_jerk_squared": bound.angular_jerk_squared.canonical_string(),
                        })).collect::<Vec<_>>(),
                        "wheel_bounds": wheel_bounds.iter().map(|bound| serde_json::json!({
                            "phase": bound.phase.to_string(),
                            "left_speed_squared": bound.left_speed_squared.canonical_string(),
                            "right_speed_squared": bound.right_speed_squared.canonical_string(),
                            "left_acceleration_squared": bound.left_acceleration_squared.canonical_string(),
                            "right_acceleration_squared": bound.right_acceleration_squared.canonical_string(),
                            "left_jerk_squared": bound.left_jerk_squared.canonical_string(),
                            "right_jerk_squared": bound.right_jerk_squared.canonical_string(),
                        })).collect::<Vec<_>>(),
                        "candidate": candidate,
                        "work": budget.usage().map(|value| value.to_string()),
                    });
                    print_json(&output)
                }
                tempo::GenerationOutcome::NoCertifiedTrajectory { reason, .. } => {
                    Err((2, format!("no certified candidate: {reason:?}")))
                }
                tempo::GenerationOutcome::BudgetExhausted { work } => {
                    Err((3, format!("work budget exhausted: {work:?}")))
                }
            }
        }
        "verify" => {
            if third.is_some() {
                return Err(usage());
            }
            let Some(candidate_path) = second else {
                return Err(usage());
            };
            let request_dto = read_json::<RequestDto>(&first)?;
            let candidate = read_json::<CandidateDto>(&candidate_path)?;
            let request = build_request(&request_dto)?;
            let trajectory = build_candidate(&request_dto, &candidate, request.numeric_limits)?;
            let mut budget = make_budget(request_dto.budget);
            let mut wheel_bounds = Vec::new();
            match verify_candidate(
                &trajectory,
                &candidate,
                &request,
                &request_dto,
                &mut budget,
                &mut wheel_bounds,
            )? {
                VerifyOutcome::Certified { bounds, .. } => print_json(&serde_json::json!({
                    "schema_version": 1,
                    "status": "certified",
                    "bounds": bounds.iter().map(|bound| serde_json::json!({
                        "phase": bound.phase.to_string(),
                        "speed_squared": bound.speed_squared.canonical_string(),
                        "acceleration_squared": bound.acceleration_squared.canonical_string(),
                        "jerk_squared": bound.jerk_squared.canonical_string(),
                        "angular_speed_squared": bound.angular_speed_squared.canonical_string(),
                        "angular_acceleration_squared": bound.angular_acceleration_squared.canonical_string(),
                        "angular_jerk_squared": bound.angular_jerk_squared.canonical_string(),
                    })).collect::<Vec<_>>(),
                    "wheel_bounds": wheel_bounds.iter().map(|bound| serde_json::json!({
                        "phase": bound.phase.to_string(),
                        "left_speed_squared": bound.left_speed_squared.canonical_string(),
                        "right_speed_squared": bound.right_speed_squared.canonical_string(),
                        "left_acceleration_squared": bound.left_acceleration_squared.canonical_string(),
                        "right_acceleration_squared": bound.right_acceleration_squared.canonical_string(),
                        "left_jerk_squared": bound.left_jerk_squared.canonical_string(),
                        "right_jerk_squared": bound.right_jerk_squared.canonical_string(),
                    })).collect::<Vec<_>>(),
                    "work": budget.usage().map(|value| value.to_string()),
                })),
                VerifyOutcome::Rejected { reason } => {
                    Err((2, format!("candidate rejected: {reason:?}")))
                }
                VerifyOutcome::Undetermined { reason, work } => {
                    Err((3, format!("verification unresolved ({reason:?}): {work:?}")))
                }
            }
        }
        "sample" => {
            let Some(candidate_path) = second else {
                return Err(usage());
            };
            let Some(times_path) = third else {
                return Err(usage());
            };
            let request_dto = read_json::<RequestDto>(&first)?;
            let candidate = read_json::<CandidateDto>(&candidate_path)?;
            let times = read_json::<TimesDto>(&times_path)?;
            if times.schema_version != 1 || times.times.len() > 10_000 {
                return Err(model_error(
                    "times schema_version must be 1 and at most 10000 times are accepted",
                ));
            }
            let request = build_request(&request_dto)?;
            let trajectory = build_candidate(&request_dto, &candidate, request.numeric_limits)?;
            let mut budget = make_budget(request_dto.budget);
            let verification = match verify_candidate(
                &trajectory,
                &candidate,
                &request,
                &request_dto,
                &mut budget,
                &mut Vec::new(),
            )? {
                VerifyOutcome::Certified { .. } => "certified",
                VerifyOutcome::Rejected { .. } => "rejected",
                VerifyOutcome::Undetermined { .. } => "undetermined",
            };
            let parsed_times = times
                .times
                .iter()
                .map(|time| time.parse(request.numeric_limits).map_err(model_error))
                .collect::<Result<Vec<_>, _>>()?;
            if parsed_times.windows(2).any(|pair| pair[0] > pair[1]) {
                return Err(model_error(
                    "sample times must be sorted in nondecreasing order",
                ));
            }
            let mut samples = Vec::with_capacity(times.times.len());
            for at_ticks in &parsed_times {
                let state = trajectory
                    .sample(at_ticks, request.numeric_limits)
                    .map_err(|error| model_error(format!("cannot sample candidate: {error:?}")))?;
                samples.push(serde_json::json!({
                    "at_ticks": state.at_ticks.canonical_string(),
                    "phase": state.phase_index.to_string(),
                    "segment": state.segment.to_string(),
                                "is_hold": state.is_hold,
                    "is_rotate": state.is_rotate,
                    "progress": state.progress.canonical_string(),
                    "position": [state.position.x.canonical_string(), state.position.y.canonical_string()],
                    "velocity": [state.velocity_x.canonical_string(), state.velocity_y.canonical_string()],
                    "acceleration": [state.acceleration_x.canonical_string(), state.acceleration_y.canonical_string()],
                    "jerk": [state.jerk_x.canonical_string(), state.jerk_y.canonical_string()],
                    "angular_velocity": state.angular_velocity.canonical_string(),
                    "angular_acceleration": state.angular_acceleration.canonical_string(),
                    "angular_jerk": state.angular_jerk.canonical_string(),
                    "heading": [state.heading.x.canonical_string(), state.heading.y.canonical_string()],
                }));
            }
            print_json(&serde_json::json!({
                "schema_version": 1,
                "status": "sampled",
                "source_verified": verification == "certified",
                "verification": verification,
                "samples": samples,
                "work": budget.usage().map(|value| value.to_string()),
            }))
        }
        "export" => {
            let Some(candidate_path) = second else {
                return Err(usage());
            };
            let Some(config_path) = third else {
                return Err(usage());
            };
            let request_dto = read_json::<RequestDto>(&first)?;
            let candidate = read_json::<CandidateDto>(&candidate_path)?;
            let config_dto = read_json::<ExportConfigDto>(&config_path)?;
            let request = build_request(&request_dto)?;
            let trajectory = build_candidate(&request_dto, &candidate, request.numeric_limits)?;
            let mut budget = make_budget(request_dto.budget);
            let certified = match verify_candidate(
                &trajectory,
                &candidate,
                &request,
                &request_dto,
                &mut budget,
                &mut Vec::new(),
            )? {
                VerifyOutcome::Certified { trajectory, .. } => trajectory,
                VerifyOutcome::Rejected { reason } => {
                    return Err((2, format!("candidate rejected: {reason:?}")));
                }
                VerifyOutcome::Undetermined { reason, work } => {
                    return Err((3, format!("verification unresolved ({reason:?}): {work:?}")));
                }
            };
            let config = build_export_config(&config_dto, request.numeric_limits)?;
            let identity = build_export_identity(&request_dto)?;
            let approximation = match export_trajectory(
                &certified,
                &identity,
                &config,
                request.numeric_limits,
                &mut budget,
            ) {
                ExportOutcome::Certified(approximation) => approximation,
                ExportOutcome::Uncertified(reason) => {
                    return Err((2, format!("export is uncertified: {reason:?}")));
                }
                ExportOutcome::BudgetExhausted { work } => {
                    return Err((3, format!("export budget exhausted: {work:?}")));
                }
            };
            if check_pose_approximation(
                &certified,
                &approximation,
                &identity,
                &config,
                request.numeric_limits,
                &mut budget,
            ) != ExportCheckOutcome::Certified
            {
                return Err((5, "export failed independent recheck".to_owned()));
            }
            let output = ExportDto {
                schema_version: 1,
                request: request_dto,
                candidate,
                pieces: approximation
                    .pieces
                    .iter()
                    .map(|piece| ExportPieceDto {
                        time_start: Rat(piece.time_start.canonical_string()),
                        time_end: Rat(piece.time_end.canonical_string()),
                        translation: piece.translation.clone().map(|point| {
                            [
                                Rat(point.x.canonical_string()),
                                Rat(point.y.canonical_string()),
                            ]
                        }),
                        quadrant: u64::from(piece.rotation.quadrant),
                        z0: Rat(piece.rotation.z0.canonical_string()),
                        z1: Rat(piece.rotation.z1.canonical_string()),
                        position_error_bound: Rat(piece.position_error_bound.canonical_string()),
                        angle_error_bound: Rat(piece.angle_error_bound.canonical_string()),
                    })
                    .collect(),
                global_position_error: Rat(approximation.global_position_error.canonical_string()),
                global_angle_error: Rat(approximation.global_angle_error.canonical_string()),
            };
            print_json(
                &serde_json::to_value(output)
                    .map_err(|error| (5, format!("cannot serialize certified export: {error}")))?,
            )
        }
        "stop" if second.is_none() && third.is_none() => {
            let stop_dto = read_json::<StopDto>(&first)?;
            if stop_dto.schema_version != 1 {
                return Err(model_error("unsupported stop schema_version"));
            }
            if stop_dto.request.heading_laws.is_some()
                || stop_dto.request.holds.is_some()
                || stop_dto.request.rotations.is_some()
                || stop_dto.request.knot_constraints.is_some()
                || matches!(
                    stop_dto.request.vehicle,
                    VehicleDto::DifferentialDrive { .. }
                )
            {
                return Err(model_error(
                    "planned stop currently supports the constant heading field and no hold phases",
                ));
            }
            let request = build_request(&stop_dto.request)?;
            let limits = request.numeric_limits;
            let segment = usize::try_from(stop_dto.authorized_stop.segment)
                .map_err(|_| model_error("authorized stop segment is out of range"))?;
            let stop = StopRequest {
                path: request.path.clone(),
                authorized_stop: PathLocation {
                    segment,
                    u: stop_dto
                        .authorized_stop
                        .u
                        .parse(limits)
                        .map_err(model_error)?,
                },
                heading: request.heading.clone(),
                tick_scale: request.tick_scale.clone(),
                initial_progress_rate: stop_dto
                    .initial_progress_rate
                    .parse(limits)
                    .map_err(model_error)?,
                initial_progress_acceleration: stop_dto
                    .initial_progress_acceleration
                    .parse(limits)
                    .map_err(model_error)?,
                duration_ticks: stop_dto.duration_ticks,
                limits: request.limits.clone(),
                verification: request.verification,
                numeric_limits: limits,
            };
            let mut budget = make_budget(stop_dto.request.budget);
            let (certified, bounds) = match plan_stop(&stop, &mut budget) {
                StopOutcome::Certified { trajectory, bounds } => (trajectory, bounds),
                StopOutcome::NoCertifiedTrajectory { reason } => {
                    return Err((2, format!("planned stop was not certified: {reason:?}")));
                }
                StopOutcome::BudgetExhausted { work } => {
                    return Err((3, format!("planned stop budget exhausted: {work:?}")));
                }
            };
            let motion = certified.trajectory();
            let candidate = CandidateDto {
                schema_version: 1,
                frame: stop_dto.request.frame.clone(),
                length_unit: stop_dto.request.length_unit.clone(),
                vehicle: stop_dto.request.vehicle.clone(),
                seconds_per_tick: stop_dto.request.seconds_per_tick.clone(),
                heading: stop_dto.request.heading.clone(),
                heading_laws: None,
                holds: None,
                rotations: None,
                knot_constraints: None,
                path: stop_dto.request.path.clone(),
                phases: motion
                    .phases()
                    .iter()
                    .map(|phase| PhaseDto {
                        segment: phase.segment as u64,
                        duration_ticks: Rat(phase.duration_ticks.canonical_string()),
                        progress_controls: phase
                            .progress
                            .controls()
                            .iter()
                            .map(|value| Rat(value.canonical_string()))
                            .collect(),
                    })
                    .collect(),
                boundaries: Some(boundaries_to_dto(certified.boundaries())),
            };
            if stop_dto.request.axis_limits.is_some() {
                let candidate_trajectory = build_candidate(&stop_dto.request, &candidate, limits)?;
                match verify_candidate(
                    &candidate_trajectory,
                    &candidate,
                    &request,
                    &stop_dto.request,
                    &mut budget,
                    &mut Vec::new(),
                )? {
                    VerifyOutcome::Certified { .. } => {}
                    VerifyOutcome::Rejected { reason } => {
                        return Err((2, format!("axis verification rejected stop: {reason:?}")));
                    }
                    VerifyOutcome::Undetermined { reason, work } => {
                        return Err((
                            3,
                            format!("axis verification unresolved ({reason:?}): {work:?}"),
                        ));
                    }
                }
            }
            print_json(&serde_json::json!({
                "schema_version": 1,
                "status": "certified",
                "duration_ticks": stop.duration_ticks.to_string(),
                "candidate": candidate,
                "bounds": bounds.iter().map(|bound| serde_json::json!({
                    "phase": bound.phase.to_string(),
                    "speed_squared": bound.speed_squared.canonical_string(),
                    "acceleration_squared": bound.acceleration_squared.canonical_string(),
                    "jerk_squared": bound.jerk_squared.canonical_string(),
                    "angular_speed_squared": bound.angular_speed_squared.canonical_string(),
                    "angular_acceleration_squared": bound.angular_acceleration_squared.canonical_string(),
                    "angular_jerk_squared": bound.angular_jerk_squared.canonical_string(),
                })).collect::<Vec<_>>(),
                "work": budget.usage().map(|value| value.to_string()),
            }))
        }
        _ => Err(usage()),
    }
}

fn parameterize_with_knot_policy(
    request: &GenerateRequest,
    dto: &RequestDto,
    budget: &mut WorkBudget,
) -> tempo::GenerationOutcome {
    let Some(constraints) = &dto.knot_constraints else {
        return parameterize(request, budget);
    };
    let has_no_stop = constraints
        .iter()
        .any(|constraint| constraint.stop_policy == KnotStopPolicyDto::Forbidden);
    let has_required_stop = constraints
        .iter()
        .any(|constraint| constraint.stop_policy == KnotStopPolicyDto::Required);
    if !has_no_stop
        || has_required_stop
        || dto.heading_laws.is_some()
        || dto.holds.is_some()
        || dto.rotations.is_some()
        || matches!(dto.vehicle, VehicleDto::DifferentialDrive { .. })
    {
        return parameterize(request, budget);
    }
    if budget.charge(tempo::BudgetKind::Candidate).is_err() {
        return tempo::GenerationOutcome::BudgetExhausted {
            work: budget.usage(),
        };
    }
    let total_ticks = match request.duration {
        DurationRequest::ExactTicks { ticks } => ticks,
        DurationRequest::AnyCertifiedWithin { max_ticks }
        | DurationRequest::AtLeast { max_ticks, .. } => max_ticks,
    };
    let segment_count = match u64::try_from(request.path.len()) {
        Ok(value) if value > 0 => value,
        _ => {
            return tempo::GenerationOutcome::NoCertifiedTrajectory {
                candidates_attempted: 1,
                reason: tempo::GenerationFailure::CandidateFamilyNotCertified,
            };
        }
    };
    if total_ticks < segment_count {
        return tempo::GenerationOutcome::NoCertifiedTrajectory {
            candidates_attempted: 1,
            reason: tempo::GenerationFailure::NoCandidateWithinDuration,
        };
    }
    let ticks_per_segment = total_ticks / segment_count;
    let remainder = total_ticks % segment_count;
    let base_ticks = (0..segment_count)
        .map(|index| ticks_per_segment + u64::from(index < remainder))
        .collect::<Vec<_>>();
    let candidate = match tempo::flythrough_candidate(
        &request.path,
        request.heading.clone(),
        request.tick_scale.clone(),
        &base_ticks,
        request.numeric_limits,
    ) {
        Ok(candidate) => candidate,
        Err(_) => {
            return tempo::GenerationOutcome::NoCertifiedTrajectory {
                candidates_attempted: 1,
                reason: tempo::GenerationFailure::CandidateFamilyNotCertified,
            };
        }
    };
    let knot_constraints = match build_knot_constraints(dto, request.numeric_limits) {
        Ok(value) => value,
        Err(_) => {
            return tempo::GenerationOutcome::NoCertifiedTrajectory {
                candidates_attempted: 1,
                reason: tempo::GenerationFailure::CandidateFamilyNotCertified,
            };
        }
    };
    let candidate = Trajectory::new_with_knot_constraints(
        candidate.path().clone(),
        candidate.heading().clone(),
        candidate.heading_laws().to_vec(),
        Vec::new(),
        Vec::new(),
        knot_constraints,
        candidate.tick_scale().clone(),
        candidate.phases().to_vec(),
    );
    match verify_trajectory(
        &candidate,
        &request.limits,
        request.verification,
        request.numeric_limits,
        budget,
    ) {
        VerifyOutcome::Certified { trajectory, bounds } => {
            let duration_ticks =
                match Rational::from_integer(BigInt::from(total_ticks), request.numeric_limits) {
                    Ok(value) => value,
                    Err(_) => {
                        return tempo::GenerationOutcome::NoCertifiedTrajectory {
                            candidates_attempted: 1,
                            reason: tempo::GenerationFailure::CandidateFamilyNotCertified,
                        };
                    }
                };
            tempo::GenerationOutcome::Certified {
                trajectory,
                duration_ticks,
                candidates_attempted: 1,
                bounds,
            }
        }
        VerifyOutcome::Rejected { reason } => tempo::GenerationOutcome::NoCertifiedTrajectory {
            candidates_attempted: 1,
            reason: tempo::GenerationFailure::Structural(Box::new(reason)),
        },
        VerifyOutcome::Undetermined {
            reason: tempo::UnknownReason::BudgetExhausted,
            work,
        } => tempo::GenerationOutcome::BudgetExhausted { work },
        VerifyOutcome::Undetermined { .. } => tempo::GenerationOutcome::NoCertifiedTrajectory {
            candidates_attempted: 1,
            reason: tempo::GenerationFailure::CandidateFamilyNotCertified,
        },
    }
}

fn build_request(dto: &RequestDto) -> Result<GenerateRequest, (u8, String)> {
    validate_budget(dto.budget)?;
    if dto.schema_version != 1 {
        return Err(model_error("unsupported schema_version"));
    }
    if dto.frame.trim().is_empty() {
        return Err(model_error("frame must not be empty"));
    }
    if !matches!(dto.length_unit.as_str(), "m" | "mm" | "ft" | "in") {
        return Err(model_error("length_unit must be m, mm, ft, or in"));
    }
    let limits = request_numeric_limits(dto)?;
    validate_vehicle_request(dto, limits)?;
    let heading_laws = build_heading_laws(dto, limits)?;
    let holds = build_holds(dto, limits)?;
    let rotations = build_rotations(dto, limits)?;
    let _ = build_knot_constraints(dto, limits)?;
    if holds.iter().any(|hold| {
        rotations
            .iter()
            .any(|rotate| rotate.after_segment == hold.after_segment)
    }) {
        return Err(model_error(
            "a path knot cannot contain both a hold and a rotation",
        ));
    }
    for hold in &holds {
        let law_index = hold.after_segment.unwrap_or(0);
        let law = heading_laws
            .get(law_index)
            .ok_or_else(|| model_error("hold location has no adjacent translation"))?;
        let before = match hold.after_segment {
            None => &law.start,
            Some(_) => &law.end,
        };
        if !directions_match(before, &hold.heading, limits)? {
            return Err(model_error(
                "hold heading must match the adjacent translation",
            ));
        }
        if hold.after_segment.is_some() {
            if let Some(next_law) = heading_laws.get(law_index + 1) {
                if !directions_match(&next_law.start, &hold.heading, limits)? {
                    return Err(model_error(
                        "hold heading must match the adjacent translation",
                    ));
                }
            }
        }
    }
    if let Some(axis_limits) = &dto.axis_limits {
        let _ = build_axis_limits(axis_limits, limits)?;
    }
    let (path, heading, tick_scale) = build_geometry(dto)?;
    let motion_limits = MotionLimits {
        linear_speed: dto.limits.linear_speed.parse(limits).map_err(model_error)?,
        linear_acceleration: dto
            .limits
            .linear_acceleration
            .parse(limits)
            .map_err(model_error)?,
        linear_jerk: dto.limits.linear_jerk.parse(limits).map_err(model_error)?,
        angular_speed: dto
            .limits
            .angular_speed
            .parse(limits)
            .map_err(model_error)?,
        angular_acceleration: dto
            .limits
            .angular_acceleration
            .parse(limits)
            .map_err(model_error)?,
        angular_jerk: dto.limits.angular_jerk.parse(limits).map_err(model_error)?,
    };
    motion_limits
        .validate()
        .map_err(|error| model_error(format!("invalid limits: {error:?}")))?;
    let duration = match dto.timing.clone() {
        TimingDto::Exact { ticks } => {
            if ticks == 0 {
                return Err(model_error("exact duration must be positive"));
            }
            DurationRequest::ExactTicks { ticks }
        }
        TimingDto::AtLeast {
            min_ticks,
            max_ticks,
        } => {
            if min_ticks == 0 || max_ticks < min_ticks {
                return Err(model_error("at_least duration range is invalid"));
            }
            DurationRequest::AtLeast {
                min_ticks,
                max_ticks,
            }
        }
        TimingDto::AnyWithin { max_ticks } => {
            if max_ticks == 0 {
                return Err(model_error("maximum duration must be positive"));
            }
            DurationRequest::AnyCertifiedWithin { max_ticks }
        }
    };
    Ok(GenerateRequest {
        path,
        heading,
        tick_scale,
        limits: motion_limits,
        duration,
        verification: VerificationConfig {
            max_depth: dto.budget.max_depth as u32,
        },
        numeric_limits: limits,
    })
}

fn validate_vehicle_request(dto: &RequestDto, limits: NumericLimits) -> Result<(), (u8, String)> {
    match &dto.vehicle {
        VehicleDto::Holonomic => {
            if dto.wheel_limits.is_some() {
                return Err(model_error(
                    "wheel_limits require differential_drive vehicle kind",
                ));
            }
        }
        VehicleDto::DifferentialDrive {
            track_width,
            wheel_radius,
            direction,
        } => {
            if !matches!(direction.as_str(), "forward" | "reverse") {
                return Err(model_error(
                    "differential-drive direction must be forward or reverse",
                ));
            }
            let drive = tempo::DifferentialDrive::new(
                track_width.parse(limits).map_err(model_error)?,
                wheel_radius.parse(limits).map_err(model_error)?,
            )
            .map_err(|error| {
                model_error(format!("invalid differential-drive geometry: {error:?}"))
            })?;
            let _ = drive;
            build_wheel_limits(dto.wheel_limits.as_ref(), limits)?;
        }
    }
    Ok(())
}

fn build_wheel_limits(
    dto: Option<&WheelLimitsDto>,
    limits: NumericLimits,
) -> Result<tempo::WheelLimits, (u8, String)> {
    let dto = dto.ok_or_else(|| model_error("differential-drive requests require wheel_limits"))?;
    let parse = |value: &Rat| value.parse(limits).map_err(model_error);
    let wheel_limits = tempo::WheelLimits {
        left_speed: parse(&dto.left_speed)?,
        right_speed: parse(&dto.right_speed)?,
        left_acceleration: parse(&dto.left_acceleration)?,
        right_acceleration: parse(&dto.right_acceleration)?,
        left_jerk: parse(&dto.left_jerk)?,
        right_jerk: parse(&dto.right_jerk)?,
    };
    wheel_limits
        .validate()
        .map_err(|error| model_error(format!("invalid wheel limits: {error:?}")))?;
    Ok(wheel_limits)
}

fn build_geometry(dto: &RequestDto) -> Result<(Path, Direction2, TickScale), (u8, String)> {
    if dto.path.is_empty() || dto.path.len() > MAX_PATH_SEGMENTS {
        return Err(model_error(format!(
            "path must contain between 1 and {MAX_PATH_SEGMENTS} segments"
        )));
    }
    let limits = request_numeric_limits(dto)?;
    let segments = dto
        .path
        .iter()
        .map(|segment| match segment {
            SegmentDto::Line(line) => {
                let points = parse_points(&line.line, limits)?;
                Ok(Segment::Line([points[0].clone(), points[1].clone()]))
            }
            SegmentDto::Cubic(cubic) => {
                let points = parse_points(&cubic.cubic, limits)?;
                Ok(Segment::CubicBezier([
                    points[0].clone(),
                    points[1].clone(),
                    points[2].clone(),
                    points[3].clone(),
                ]))
            }
        })
        .collect::<Result<Vec<_>, (u8, String)>>()?;
    let path = Path::new(segments, limits)
        .map_err(|error| model_error(format!("invalid path: {error:?}")))?;
    let heading = Direction2::new(
        dto.heading[0].parse(limits).map_err(model_error)?,
        dto.heading[1].parse(limits).map_err(model_error)?,
    )
    .map_err(|error| model_error(format!("invalid heading: {error:?}")))?;
    let tick = dto.seconds_per_tick.parse(limits).map_err(model_error)?;
    let tick_scale = TickScale::new(tick.numerator().clone(), tick.denominator().clone(), limits)
        .map_err(|error| model_error(format!("invalid tick scale: {error:?}")))?;
    Ok((path, heading, tick_scale))
}

fn build_heading_laws(
    dto: &RequestDto,
    limits: NumericLimits,
) -> Result<Vec<HeadingLaw>, (u8, String)> {
    if dto.path.is_empty() || dto.path.len() > MAX_PATH_SEGMENTS {
        return Err(model_error(format!(
            "path must contain between 1 and {MAX_PATH_SEGMENTS} segments"
        )));
    }
    let laws = match &dto.heading_laws {
        Some(configured) => {
            if configured.len() != dto.path.len() {
                return Err(model_error(
                    "heading_laws must contain exactly one entry per path segment",
                ));
            }
            configured
                .iter()
                .map(|law| {
                    let start = Direction2::new(
                        law.start[0].parse(limits).map_err(model_error)?,
                        law.start[1].parse(limits).map_err(model_error)?,
                    )
                    .map_err(|error| model_error(format!("invalid heading law: {error:?}")))?;
                    let end = Direction2::new(
                        law.end[0].parse(limits).map_err(model_error)?,
                        law.end[1].parse(limits).map_err(model_error)?,
                    )
                    .map_err(|error| model_error(format!("invalid heading law: {error:?}")))?;
                    let heading_law = HeadingLaw { start, end };
                    heading_law
                        .validate(limits)
                        .map_err(|error| model_error(format!("invalid heading law: {error:?}")))?;
                    Ok(heading_law)
                })
                .collect::<Result<Vec<_>, (u8, String)>>()?
        }
        None => {
            let heading = Direction2::new(
                dto.heading[0].parse(limits).map_err(model_error)?,
                dto.heading[1].parse(limits).map_err(model_error)?,
            )
            .map_err(|error| model_error(format!("invalid heading: {error:?}")))?;
            vec![HeadingLaw::constant(heading); dto.path.len()]
        }
    };
    let reference = Direction2::new(
        dto.heading[0].parse(limits).map_err(model_error)?,
        dto.heading[1].parse(limits).map_err(model_error)?,
    )
    .map_err(|error| model_error(format!("invalid heading: {error:?}")))?;
    let has_start_rotation = dto.rotations.as_ref().is_some_and(|rotations| {
        rotations
            .iter()
            .any(|rotate| rotate.after_segment.is_none())
    });
    if let Some(first) = laws.first() {
        if !has_start_rotation && !directions_match(&reference, &first.start, limits)? {
            return Err(model_error(
                "heading must match the first heading law direction",
            ));
        }
    }
    for (index, pair) in laws.windows(2).enumerate() {
        let rotation_at_knot = dto.rotations.as_ref().is_some_and(|rotations| {
            rotations
                .iter()
                .any(|rotate| rotate.after_segment.as_deref() == Some(index.to_string().as_str()))
        });
        if !rotation_at_knot && !directions_match(&pair[0].end, &pair[1].start, limits)? {
            return Err(model_error(
                "adjacent heading laws must agree at the path knot",
            ));
        }
    }
    Ok(laws)
}

fn directions_match(
    left: &Direction2,
    right: &Direction2,
    limits: NumericLimits,
) -> Result<bool, (u8, String)> {
    let cross = left
        .x
        .checked_mul(&right.y, limits)
        .and_then(|value| value.checked_sub(&left.y.checked_mul(&right.x, limits)?, limits))
        .map_err(|error| model_error(format!("heading comparison failed: {error:?}")))?;
    let dot = left
        .x
        .checked_mul(&right.x, limits)
        .and_then(|value| value.checked_add(&left.y.checked_mul(&right.y, limits)?, limits))
        .map_err(|error| model_error(format!("heading comparison failed: {error:?}")))?;
    Ok(cross.is_zero() && dot.numerator().sign() == num_bigint::Sign::Plus)
}

fn build_holds(
    dto: &RequestDto,
    limits: NumericLimits,
) -> Result<Vec<tempo::HoldPhase>, (u8, String)> {
    let Some(configured) = &dto.holds else {
        return Ok(Vec::new());
    };
    if configured.len() > dto.path.len() + 1 {
        return Err(model_error("holds exceed the number of path knots"));
    }
    let holds = configured
        .iter()
        .map(|hold| {
            let after_segment = hold
                .after_segment
                .as_deref()
                .map(|value| {
                    let parsed = value
                        .parse::<u64>()
                        .map_err(|_| model_error("hold segment must be a canonical u64 string"))?;
                    if parsed.to_string() != value {
                        return Err(model_error("hold segment must be a canonical u64 string"));
                    }
                    let index = usize::try_from(parsed)
                        .map_err(|_| model_error("hold segment index is out of range"))?;
                    if index >= dto.path.len() {
                        return Err(model_error("hold segment index is out of range"));
                    }
                    Ok(index)
                })
                .transpose()?;
            let duration_ticks = hold.duration_ticks.parse(limits).map_err(model_error)?;
            if duration_ticks.numerator().sign() != num_bigint::Sign::Plus {
                return Err(model_error("hold duration must be positive"));
            }
            let heading = Direction2::new(
                hold.heading[0].parse(limits).map_err(model_error)?,
                hold.heading[1].parse(limits).map_err(model_error)?,
            )
            .map_err(|error| model_error(format!("invalid hold heading: {error:?}")))?;
            Ok(tempo::HoldPhase {
                after_segment,
                duration_ticks,
                heading,
            })
        })
        .collect::<Result<Vec<_>, (u8, String)>>()?;
    let mut previous_slot = None;
    for hold in &holds {
        let slot = hold.after_segment.map_or(0, |index| index + 1);
        if previous_slot.is_some_and(|previous| previous >= slot) {
            return Err(model_error("holds must use unique increasing path knots"));
        }
        previous_slot = Some(slot);
    }
    Ok(holds)
}

fn build_rotations(
    dto: &RequestDto,
    limits: NumericLimits,
) -> Result<Vec<tempo::RotatePhase>, (u8, String)> {
    let Some(configured) = &dto.rotations else {
        return Ok(Vec::new());
    };
    if configured.len() > dto.path.len() + 1 {
        return Err(model_error("rotations exceed the number of path knots"));
    }
    let rotations = configured
        .iter()
        .map(|rotate| {
            let after_segment = rotate
                .after_segment
                .as_deref()
                .map(|value| parse_knot_index(value, dto.path.len(), "rotation"))
                .transpose()?;
            let duration_ticks = rotate.duration_ticks.parse(limits).map_err(model_error)?;
            if duration_ticks.numerator().sign() != num_bigint::Sign::Plus {
                return Err(model_error("rotation duration must be positive"));
            }
            let start = Direction2::new(
                rotate.start[0].parse(limits).map_err(model_error)?,
                rotate.start[1].parse(limits).map_err(model_error)?,
            )
            .map_err(|error| model_error(format!("invalid rotation start heading: {error:?}")))?;
            let end = Direction2::new(
                rotate.end[0].parse(limits).map_err(model_error)?,
                rotate.end[1].parse(limits).map_err(model_error)?,
            )
            .map_err(|error| model_error(format!("invalid rotation end heading: {error:?}")))?;
            if directions_match(&start, &end, limits)? {
                return Err(model_error("rotation start and end headings must differ"));
            }
            let controls = rotate
                .progress_controls
                .iter()
                .map(|value| value.parse(limits).map_err(model_error))
                .collect::<Result<Vec<_>, _>>()?;
            Ok(tempo::RotatePhase {
                after_segment,
                heading_law: HeadingLaw { start, end },
                progress: tempo::BernsteinPolynomial::new(controls),
                duration_ticks,
            })
        })
        .collect::<Result<Vec<_>, (u8, String)>>()?;
    let mut previous_slot = None;
    for rotate in &rotations {
        let slot = rotate.after_segment.map_or(0, |index| index + 1);
        if previous_slot.is_some_and(|previous| previous >= slot) {
            return Err(model_error(
                "rotations must use unique increasing path knots",
            ));
        }
        previous_slot = Some(slot);
    }
    Ok(rotations)
}

fn build_knot_constraints(
    dto: &RequestDto,
    _limits: NumericLimits,
) -> Result<Vec<tempo::KnotConstraint>, (u8, String)> {
    let Some(configured) = &dto.knot_constraints else {
        return Ok(Vec::new());
    };
    if configured.len() > dto.path.len() + 1 {
        return Err(model_error(
            "knot_constraints exceed the number of path knots",
        ));
    }
    let constraints = configured
        .iter()
        .map(|constraint| {
            let after_segment = constraint
                .after_segment
                .as_deref()
                .map(|value| parse_knot_index(value, dto.path.len(), "constraint"))
                .transpose()?;
            let stop_policy = match constraint.stop_policy {
                KnotStopPolicyDto::Allowed => tempo::KnotStopPolicy::Allowed,
                KnotStopPolicyDto::Required => tempo::KnotStopPolicy::Required,
                KnotStopPolicyDto::Forbidden => tempo::KnotStopPolicy::Forbidden,
            };
            Ok(tempo::KnotConstraint {
                after_segment,
                stop_policy,
                turn_allowed: constraint.turn_allowed,
            })
        })
        .collect::<Result<Vec<_>, (u8, String)>>()?;
    let mut previous_slot = None;
    for constraint in &constraints {
        let slot = constraint.after_segment.map_or(0, |index| index + 1);
        if previous_slot.is_some_and(|previous| previous >= slot) {
            return Err(model_error(
                "knot_constraints must use unique increasing path knots",
            ));
        }
        previous_slot = Some(slot);
    }
    Ok(constraints)
}

fn parse_knot_index(value: &str, segment_count: usize, label: &str) -> Result<usize, (u8, String)> {
    let parsed = value
        .parse::<u64>()
        .map_err(|_| model_error(format!("{label} segment must be a canonical u64 string")))?;
    if parsed.to_string() != value {
        return Err(model_error(format!(
            "{label} segment must be a canonical u64 string"
        )));
    }
    let index = usize::try_from(parsed)
        .map_err(|_| model_error(format!("{label} segment index is out of range")))?;
    if index >= segment_count {
        return Err(model_error(format!(
            "{label} segment index is out of range"
        )));
    }
    Ok(index)
}

fn movement_duration_request(
    requested: DurationRequest,
    fixed_holds: &Rational,
    limits: NumericLimits,
) -> Result<DurationRequest, (u8, String)> {
    let remaining = |ticks: u64| {
        Rational::from_integer(BigInt::from(ticks), limits)
            .and_then(|total| total.checked_sub(fixed_holds, limits))
            .map_err(|error| {
                model_error(format!("hold duration exceeds numeric limits: {error:?}"))
            })
    };
    match requested {
        DurationRequest::ExactTicks { ticks } => {
            let movement = remaining(ticks)?;
            if movement.denominator() != &BigInt::from(1) {
                return Err(model_error(
                    "fixed hold durations must leave an integer movement duration for exact_ticks",
                ));
            }
            let movement = u64::try_from(movement.numerator().clone())
                .map_err(|_| model_error("fixed holds leave no positive movement duration"))?;
            if movement == 0 {
                return Err(model_error(
                    "fixed holds leave no positive movement duration",
                ));
            }
            Ok(DurationRequest::ExactTicks { ticks: movement })
        }
        DurationRequest::AnyCertifiedWithin { max_ticks } => {
            let movement = floor_positive_ticks(&remaining(max_ticks)?)?;
            if movement == 0 {
                return Err(model_error(
                    "fixed holds leave no positive movement duration",
                ));
            }
            Ok(DurationRequest::AnyCertifiedWithin {
                max_ticks: movement,
            })
        }
        DurationRequest::AtLeast {
            min_ticks,
            max_ticks,
        } => {
            let movement_min = ceil_positive_ticks(&remaining(min_ticks)?)?.max(1);
            let movement_max = floor_positive_ticks(&remaining(max_ticks)?)?;
            if movement_max < movement_min {
                return Err(model_error(
                    "fixed holds do not fit the requested duration range",
                ));
            }
            Ok(DurationRequest::AtLeast {
                min_ticks: movement_min,
                max_ticks: movement_max,
            })
        }
    }
}

fn floor_positive_ticks(value: &Rational) -> Result<u64, (u8, String)> {
    if value.numerator().sign() != num_bigint::Sign::Plus {
        return Ok(0);
    }
    u64::try_from(value.numerator() / value.denominator())
        .map_err(|_| model_error("movement duration is out of range"))
}

fn ceil_positive_ticks(value: &Rational) -> Result<u64, (u8, String)> {
    if value.numerator().sign() != num_bigint::Sign::Plus {
        return Ok(0);
    }
    let quotient = value.numerator() / value.denominator();
    let remainder = value.numerator() % value.denominator();
    let rounded = if remainder == BigInt::from(0) {
        quotient
    } else {
        quotient + BigInt::from(1)
    };
    u64::try_from(rounded).map_err(|_| model_error("movement duration is out of range"))
}

fn validate_budget(budget: BudgetDto) -> Result<(), (u8, String)> {
    if [
        budget.arithmetic,
        budget.subdivision,
        budget.sqrt_refinement,
        budget.candidates,
    ]
    .into_iter()
    .any(|value| value > MAX_BUDGET)
    {
        return Err(model_error(format!(
            "each budget field must be at most {MAX_BUDGET}"
        )));
    }
    if budget.max_depth > u64::from(MAX_SUBDIVISION_DEPTH) {
        return Err(model_error(format!(
            "max_depth must be at most {MAX_SUBDIVISION_DEPTH}"
        )));
    }
    Ok(())
}

fn parse_points<const N: usize>(
    points: &[[Rat; 2]; N],
    limits: NumericLimits,
) -> Result<Vec<Point2>, (u8, String)> {
    points
        .iter()
        .map(|point| {
            Ok(Point2::new(
                point[0].parse(limits).map_err(model_error)?,
                point[1].parse(limits).map_err(model_error)?,
            ))
        })
        .collect()
}

fn build_candidate(
    request: &RequestDto,
    candidate: &CandidateDto,
    limits: NumericLimits,
) -> Result<Trajectory, (u8, String)> {
    if candidate.schema_version != 1
        || candidate.frame != request.frame
        || candidate.length_unit != request.length_unit
        || candidate.vehicle != request.vehicle
        || candidate.seconds_per_tick.0 != request.seconds_per_tick.0
        || candidate.heading != request.heading
        || candidate.heading_laws != request.heading_laws
        || candidate.holds != request.holds
        || candidate.rotations != request.rotations
        || candidate.knot_constraints != request.knot_constraints
        || candidate.path != request.path
    {
        return Err((5, "candidate identity does not match request".to_owned()));
    }
    let phases = candidate
        .phases
        .iter()
        .map(|phase| {
            let duration_ticks = phase.duration_ticks.parse(limits).map_err(model_error)?;
            let controls = phase
                .progress_controls
                .iter()
                .map(|value| value.parse(limits).map_err(model_error))
                .collect::<Result<Vec<_>, _>>()?;
            Ok(TranslationPhase {
                segment: usize::try_from(phase.segment)
                    .map_err(|_| model_error("phase segment index is out of range"))?,
                progress: tempo::BernsteinPolynomial::new(controls),
                duration_ticks,
            })
        })
        .collect::<Result<Vec<_>, (u8, String)>>()?;
    let (path, heading, tick_scale) = build_geometry(request)?;
    let heading_laws = build_heading_laws(request, limits)?;
    let holds = build_holds(request, limits)?;
    let rotations = build_rotations(request, limits)?;
    let knot_constraints = build_knot_constraints(request, limits)?;
    Ok(Trajectory::new_with_knot_constraints(
        path,
        heading,
        heading_laws,
        holds,
        rotations,
        knot_constraints,
        tick_scale,
        phases,
    ))
}

fn verify_candidate(
    trajectory: &Trajectory,
    candidate: &CandidateDto,
    request: &GenerateRequest,
    request_dto: &RequestDto,
    budget: &mut WorkBudget,
    wheel_bounds: &mut Vec<tempo::WheelPhaseBounds>,
) -> Result<VerifyOutcome, (u8, String)> {
    wheel_bounds.clear();
    let boundaries = match &candidate.boundaries {
        Some(boundaries) => BoundaryConditions {
            start: boundary_state_from_dto(&boundaries.start, request.numeric_limits)?,
            end: boundary_state_from_dto(&boundaries.end, request.numeric_limits)?,
        },
        None => rest_boundaries(request.numeric_limits)?,
    };
    if let VehicleDto::DifferentialDrive {
        track_width,
        wheel_radius,
        direction,
    } = &request_dto.vehicle
    {
        if candidate.boundaries.is_some() {
            return Ok(VerifyOutcome::Rejected {
                reason: VerifyFailure::Structural(tempo::TrajectoryError::BoundaryStateMismatch),
            });
        }
        let drive = tempo::DifferentialDrive::new(
            track_width
                .parse(request.numeric_limits)
                .map_err(model_error)?,
            wheel_radius
                .parse(request.numeric_limits)
                .map_err(model_error)?,
        )
        .map_err(|error| model_error(format!("invalid drive geometry: {error:?}")))?;
        let direction = match direction.as_str() {
            "forward" => tempo::DriveDirection::Forward,
            "reverse" => tempo::DriveDirection::Reverse,
            _ => return Err(model_error("direction must be forward or reverse")),
        };
        let wheel_limits =
            build_wheel_limits(request_dto.wheel_limits.as_ref(), request.numeric_limits)?;
        let differential = tempo::verify_differential_drive_trajectory(
            trajectory,
            &request.limits,
            &drive,
            direction,
            &wheel_limits,
            request.verification,
            request.numeric_limits,
            budget,
        );
        let (certified, kinematic_bounds) = match differential {
            tempo::DifferentialDriveVerifyOutcome::Certified {
                trajectory,
                kinematic_bounds,
                wheel_bounds: verified_wheel_bounds,
            } => {
                wheel_bounds.extend(verified_wheel_bounds);
                (trajectory, kinematic_bounds)
            }
            tempo::DifferentialDriveVerifyOutcome::Rejected { reason } => {
                return Ok(VerifyOutcome::Rejected {
                    reason: map_differential_failure(reason),
                });
            }
            tempo::DifferentialDriveVerifyOutcome::Undetermined { reason, work } => {
                return Ok(VerifyOutcome::Undetermined { reason, work });
            }
        };
        if let Some(axis_dto) = &request_dto.axis_limits {
            let axis_limits = build_axis_limits(axis_dto, request.numeric_limits)?;
            return Ok(verify_trajectory_with_axis_limits(
                certified.trajectory(),
                &request.limits,
                &axis_limits,
                &boundaries,
                request.verification,
                request.numeric_limits,
                budget,
            ));
        }
        return Ok(VerifyOutcome::Certified {
            trajectory: certified,
            bounds: kinematic_bounds,
        });
    }
    if let Some(axis_dto) = &request_dto.axis_limits {
        let axis_limits = build_axis_limits(axis_dto, request.numeric_limits)?;
        Ok(verify_trajectory_with_axis_limits(
            trajectory,
            &request.limits,
            &axis_limits,
            &boundaries,
            request.verification,
            request.numeric_limits,
            budget,
        ))
    } else if candidate.boundaries.is_some() {
        Ok(verify_trajectory_with_boundaries(
            trajectory,
            &request.limits,
            &boundaries,
            request.verification,
            request.numeric_limits,
            budget,
        ))
    } else {
        Ok(verify_trajectory(
            trajectory,
            &request.limits,
            request.verification,
            request.numeric_limits,
            budget,
        ))
    }
}

fn map_differential_failure(reason: tempo::DifferentialDriveVerifyFailure) -> VerifyFailure {
    match reason {
        tempo::DifferentialDriveVerifyFailure::Kinematics(reason) => reason,
        tempo::DifferentialDriveVerifyFailure::UnsupportedPhase { phase } => {
            VerifyFailure::UnsupportedDrivePhase { phase }
        }
        tempo::DifferentialDriveVerifyFailure::WheelLimitExceeded {
            phase,
            wheel,
            quantity,
            at,
            value_squared,
            limit_squared,
        } => VerifyFailure::WheelLimitViolation {
            phase,
            wheel,
            quantity,
            at,
            value_squared,
            limit_squared,
        },
        tempo::DifferentialDriveVerifyFailure::InvalidWheelLimits => {
            VerifyFailure::Structural(tempo::TrajectoryError::NonPositiveLimit)
        }
        tempo::DifferentialDriveVerifyFailure::InvalidDriveGeometry => {
            VerifyFailure::Structural(tempo::TrajectoryError::NonPositiveDriveGeometry)
        }
        tempo::DifferentialDriveVerifyFailure::DirectionCount { .. } => {
            VerifyFailure::Structural(tempo::TrajectoryError::InvalidDirectionCount)
        }
        tempo::DifferentialDriveVerifyFailure::LongitudinalLimitExceeded {
            phase,
            quantity,
            at,
            value,
            lower,
            upper,
        } => VerifyFailure::LongitudinalLimitViolation {
            phase,
            quantity,
            at,
            value,
            lower,
            upper,
        },
    }
}

fn build_axis_limits(
    dto: &AxisLimitsDto,
    limits: NumericLimits,
) -> Result<AxisLimits, (u8, String)> {
    let parse = |range: &SignedRangeDto| {
        SignedLimit::new(
            range.lower.parse(limits).map_err(model_error)?,
            range.upper.parse(limits).map_err(model_error)?,
            limits,
        )
        .map_err(|error| model_error(format!("invalid signed axis limit: {error:?}")))
    };
    Ok(AxisLimits {
        velocity_x: parse(&dto.velocity_x)?,
        velocity_y: parse(&dto.velocity_y)?,
        acceleration_x: parse(&dto.acceleration_x)?,
        acceleration_y: parse(&dto.acceleration_y)?,
        jerk_x: parse(&dto.jerk_x)?,
        jerk_y: parse(&dto.jerk_y)?,
    })
}

fn request_numeric_limits(dto: &RequestDto) -> Result<NumericLimits, (u8, String)> {
    let Some(configured) = dto.numeric_limits else {
        return Ok(NumericLimits::spec_default());
    };
    let convert = |value: u64| {
        u16::try_from(value).map_err(|_| model_error("numeric bit limits must fit in u16"))
    };
    let limits = NumericLimits {
        max_input_component_bits: convert(configured.max_input_component_bits)?,
        max_intermediate_component_bits: convert(configured.max_intermediate_component_bits)?,
        max_raw_component_bits: convert(configured.max_raw_component_bits)?,
    };
    Rational::zero(limits)
        .map_err(|error| model_error(format!("invalid numeric limits: {error:?}")))?;
    Ok(limits)
}

fn rest_boundaries(limits: NumericLimits) -> Result<BoundaryConditions, (u8, String)> {
    let zero = Rational::zero(limits).map_err(|error| model_error(format!("{error:?}")))?;
    let rest = BoundaryState {
        velocity_x: zero.clone(),
        velocity_y: zero.clone(),
        acceleration_x: zero.clone(),
        acceleration_y: zero,
    };
    Ok(BoundaryConditions {
        start: rest.clone(),
        end: rest,
    })
}

fn boundary_state_from_dto(
    state: &BoundaryStateDto,
    limits: NumericLimits,
) -> Result<BoundaryState, (u8, String)> {
    Ok(BoundaryState {
        velocity_x: state.velocity_x.parse(limits).map_err(model_error)?,
        velocity_y: state.velocity_y.parse(limits).map_err(model_error)?,
        acceleration_x: state.acceleration_x.parse(limits).map_err(model_error)?,
        acceleration_y: state.acceleration_y.parse(limits).map_err(model_error)?,
    })
}

fn boundaries_to_dto(boundaries: &BoundaryConditions) -> BoundaryConditionsDto {
    let convert = |state: &BoundaryState| BoundaryStateDto {
        velocity_x: Rat(state.velocity_x.canonical_string()),
        velocity_y: Rat(state.velocity_y.canonical_string()),
        acceleration_x: Rat(state.acceleration_x.canonical_string()),
        acceleration_y: Rat(state.acceleration_y.canonical_string()),
    };
    BoundaryConditionsDto {
        start: convert(&boundaries.start),
        end: convert(&boundaries.end),
    }
}

fn build_export_config(
    dto: &ExportConfigDto,
    limits: NumericLimits,
) -> Result<ExportConfig, (u8, String)> {
    if dto.schema_version != 1 {
        return Err(model_error("unsupported export config schema_version"));
    }
    let max_pieces =
        usize::try_from(dto.max_pieces).map_err(|_| model_error("max_pieces is out of range"))?;
    let chart_resolution = u32::try_from(dto.chart_resolution)
        .map_err(|_| model_error("chart_resolution is out of range"))?;
    let max_depth = u32::try_from(dto.max_depth)
        .map_err(|_| model_error("export max_depth is out of range"))?;
    if max_pieces > 10_000 || chart_resolution > 10_000 || max_depth > 64 {
        return Err(model_error("export limits exceed CLI caps"));
    }
    Ok(ExportConfig {
        max_position_error: dto.max_position_error.parse(limits).map_err(model_error)?,
        max_angle_error: dto.max_angle_error.parse(limits).map_err(model_error)?,
        max_pieces,
        chart_resolution,
        max_depth,
    })
}

fn build_export_identity(dto: &RequestDto) -> Result<ExportIdentity, (u8, String)> {
    let frame = FrameId::new(dto.frame.clone())
        .map_err(|error| model_error(format!("invalid frame identity: {error:?}")))?;
    let length_unit = match dto.length_unit.as_str() {
        "m" => LengthUnit::Meter,
        "mm" => LengthUnit::Millimeter,
        "ft" => LengthUnit::Foot,
        "in" => LengthUnit::Inch,
        _ => return Err(model_error("length_unit must be m, mm, ft, or in")),
    };
    Ok(ExportIdentity { frame, length_unit })
}

fn make_budget(dto: BudgetDto) -> WorkBudget {
    WorkBudget::new(
        dto.arithmetic,
        dto.subdivision,
        dto.sqrt_refinement,
        dto.candidates,
    )
}

fn read_json<T: for<'de> Deserialize<'de>>(path: &str) -> Result<T, (u8, String)> {
    let mut file =
        std::fs::File::open(path).map_err(|error| (4, format!("cannot open {path}: {error}")))?;
    let mut bytes = Vec::new();
    file.by_ref()
        .take(MAX_INPUT_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(|error| (4, format!("cannot read {path}: {error}")))?;
    if bytes.len() as u64 > MAX_INPUT_BYTES {
        return Err((4, format!("input {path} exceeds {MAX_INPUT_BYTES} bytes")));
    }
    serde_json::from_slice(&bytes).map_err(|error| (4, format!("invalid JSON in {path}: {error}")))
}

fn print_json(value: &serde_json::Value) -> Result<(), (u8, String)> {
    serde_json::to_writer_pretty(io::stdout().lock(), value)
        .map_err(|error| (4, format!("cannot write JSON output: {error}")))?;
    println!();
    Ok(())
}

fn model_error(error: impl std::fmt::Display) -> (u8, String) {
    (4, format!("invalid request: {error}"))
}

fn usage() -> (u8, String) {
    (4, "usage: tempo validate REQUEST | tempo length REQUEST | tempo parameterize REQUEST | tempo stop STOP_REQUEST | tempo verify REQUEST CANDIDATE | tempo sample REQUEST CANDIDATE TIMES | tempo export REQUEST CANDIDATE CONFIG".to_owned())
}
