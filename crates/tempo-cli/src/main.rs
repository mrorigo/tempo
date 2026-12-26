// Rust guideline compliant 2026-12-26
#![forbid(unsafe_code)]

use std::io::{self, Read};
use std::process::ExitCode;

use num_bigint::BigInt;
use serde::{Deserialize, Serialize};
use tempo::{
    Direction2, DurationRequest, GenerateRequest, LengthConfig, MotionLimits, NumericLimits, Path,
    Point2, Rational, Segment, TickScale, Trajectory, TranslationPhase, VerificationConfig,
    VerifyOutcome, WorkBudget, arc_length_bounds, parameterize, verify_trajectory,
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
    path: Vec<SegmentDto>,
    limits: LimitsDto,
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
struct CandidateDto {
    schema_version: u32,
    frame: String,
    length_unit: String,
    vehicle: VehicleDto,
    seconds_per_tick: Rat,
    heading: [Rat; 2],
    path: Vec<SegmentDto>,
    phases: Vec<PhaseDto>,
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
    if args.next().is_some() {
        return Err(usage());
    }
    match command.as_str() {
        "validate" if second.is_none() => {
            let request = read_json::<RequestDto>(&first)?;
            let _ = build_request(&request)?;
            print_json(&serde_json::json!({"schema_version": 1, "status": "valid"}))
        }
        "length" if second.is_none() => {
            let request = read_json::<RequestDto>(&first)?;
            validate_budget(request.budget)?;
            let (path, _, _) = build_geometry(&request)?;
            let limits = NumericLimits::spec_default();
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
        "parameterize" if second.is_none() => {
            let request_dto = read_json::<RequestDto>(&first)?;
            let request = build_request(&request_dto)?;
            let mut budget = make_budget(request_dto.budget);
            match parameterize(&request, &mut budget) {
                tempo::GenerationOutcome::Certified {
                    trajectory,
                    duration_ticks,
                    candidates_attempted,
                    bounds,
                } => {
                    let trajectory = trajectory.trajectory();
                    let candidate = CandidateDto {
                        schema_version: 1,
                        frame: request_dto.frame,
                        length_unit: request_dto.length_unit,
                        vehicle: request_dto.vehicle,
                        seconds_per_tick: request_dto.seconds_per_tick,
                        heading: request_dto.heading,
                        path: request_dto.path,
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
                    };
                    let output = serde_json::json!({
                        "schema_version": 1,
                        "status": "certified",
                        "duration_ticks": duration_ticks.canonical_string(),
                        "candidates_attempted": candidates_attempted.to_string(),
                        "bounds": bounds.iter().map(|bound| serde_json::json!({
                            "phase": bound.phase.to_string(),
                            "speed_squared": bound.speed_squared.canonical_string(),
                            "acceleration_squared": bound.acceleration_squared.canonical_string(),
                            "jerk_squared": bound.jerk_squared.canonical_string(),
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
            let Some(candidate_path) = second else {
                return Err(usage());
            };
            let request_dto = read_json::<RequestDto>(&first)?;
            let candidate = read_json::<CandidateDto>(&candidate_path)?;
            let request = build_request(&request_dto)?;
            let trajectory = build_candidate(&request_dto, &candidate, request.numeric_limits)?;
            let mut budget = make_budget(request_dto.budget);
            match verify_trajectory(
                &trajectory,
                &request.limits,
                request.verification,
                request.numeric_limits,
                &mut budget,
            ) {
                VerifyOutcome::Certified { bounds, .. } => print_json(&serde_json::json!({
                    "schema_version": 1,
                    "status": "certified",
                    "bounds": bounds.iter().map(|bound| serde_json::json!({
                        "phase": bound.phase.to_string(),
                        "speed_squared": bound.speed_squared.canonical_string(),
                        "acceleration_squared": bound.acceleration_squared.canonical_string(),
                        "jerk_squared": bound.jerk_squared.canonical_string(),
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
        _ => Err(usage()),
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
    if !matches!(&dto.vehicle, VehicleDto::Holonomic) {
        return Err(model_error(
            "differential-drive requests are not supported by this build",
        ));
    }
    let limits = NumericLimits::spec_default();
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

fn build_geometry(dto: &RequestDto) -> Result<(Path, Direction2, TickScale), (u8, String)> {
    if dto.path.is_empty() || dto.path.len() > MAX_PATH_SEGMENTS {
        return Err(model_error(format!(
            "path must contain between 1 and {MAX_PATH_SEGMENTS} segments"
        )));
    }
    let limits = NumericLimits::spec_default();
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
    Ok(Trajectory::new(path, heading, tick_scale, phases))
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
    (4, "usage: tempo validate REQUEST | tempo length REQUEST | tempo parameterize REQUEST | tempo verify REQUEST CANDIDATE".to_owned())
}
