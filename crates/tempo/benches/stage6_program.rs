use std::time::Instant;

use num_bigint::BigInt;
use tempo::{
    DifferentialDrive, Direction2, DriveDirection, DurationRequest, ExportConfig, ExportIdentity,
    ExportOutcome, FrameId, GenerateRequest, LengthUnit, MotionLimits, NumericLimits, Path, Point2,
    Rational, Segment, TickScale, VerificationConfig, WheelLimits, WorkBudget,
    check_pose_approximation, export_trajectory, parameterize,
    verify_differential_drive_trajectory,
};

fn q(numerator: i64, denominator: i64) -> Rational {
    Rational::new(
        BigInt::from(numerator),
        BigInt::from(denominator),
        NumericLimits::spec_default(),
    )
    .expect("benchmark rational")
}

fn request(segments: usize, cubic: bool) -> GenerateRequest {
    let limits = NumericLimits::spec_default();
    let segment_count = segments;
    let segments = if cubic {
        vec![Segment::CubicBezier([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(0, 1), q(1, 1)),
            Point2::new(q(1, 1), q(1, 1)),
            Point2::new(q(1, 1), q(0, 1)),
        ])]
    } else {
        (0..segments)
            .map(|index| {
                let x = i64::try_from(index).expect("bounded index");
                Segment::Line([
                    Point2::new(q(x, 1), q(0, 1)),
                    Point2::new(q(x + 1, 1), q(0, 1)),
                ])
            })
            .collect()
    };
    let path = Path::new(segments, limits).expect("benchmark path");
    GenerateRequest {
        path,
        heading: Direction2::new(q(1, 1), q(0, 1)).expect("benchmark heading"),
        tick_scale: TickScale::new(BigInt::from(1), BigInt::from(1), limits)
            .expect("benchmark tick scale"),
        limits: MotionLimits {
            linear_speed: q(2, 1),
            linear_acceleration: q(1, 1),
            linear_jerk: q(1, 1),
            angular_speed: q(2, 1),
            angular_acceleration: q(2, 1),
            angular_jerk: q(2, 1),
        },
        duration: DurationRequest::ExactTicks {
            ticks: u64::try_from(segment_count).expect("segment count") * 10,
        },
        verification: VerificationConfig { max_depth: 20 },
        numeric_limits: limits,
    }
}

fn main() {
    for (name, segments, iterations, cubic) in [
        ("line_1", 1, 1_000_u64, false),
        ("line_10", 10, 300, false),
        ("line_100", 100, 30, false),
        ("cubic_1", 1, 300, true),
    ] {
        let input = request(segments, cubic);
        let mut latency_ns = Vec::with_capacity(iterations as usize);
        let mut certified = 0_u64;
        let mut unresolved = 0_u64;
        let mut total_work = [0_u128; 4];
        let mut total_duration_ticks = 0_u128;
        let started_all = Instant::now();
        let mut first_certified = None;
        for _ in 0..iterations {
            let started = Instant::now();
            let mut budget = WorkBudget::new(0, 100_000, 0, 8);
            let outcome = parameterize(&input, &mut budget);
            latency_ns.push(started.elapsed().as_nanos());
            for (total, used) in total_work.iter_mut().zip(budget.usage()) {
                *total += u128::from(used);
            }
            match outcome {
                tempo::GenerationOutcome::Certified {
                    duration_ticks,
                    trajectory,
                    ..
                } => {
                    certified += 1;
                    total_duration_ticks += duration_ticks
                        .numerator()
                        .to_string()
                        .parse::<u128>()
                        .unwrap_or(0);
                    if first_certified.is_none() {
                        first_certified = Some(trajectory);
                    }
                }
                tempo::GenerationOutcome::BudgetExhausted { .. } => unresolved += 1,
                tempo::GenerationOutcome::NoCertifiedTrajectory { .. } => {}
            }
        }
        latency_ns.sort_unstable();
        let percentile = |percent: usize| latency_ns[((latency_ns.len() - 1) * percent) / 100];
        let elapsed = started_all.elapsed().as_nanos();
        if let Some(source) = first_certified {
            let mut differential_latency_ns = Vec::new();
            let mut differential_certified = 0_u64;
            let mut differential_rejected = 0_u64;
            let mut differential_undetermined = 0_u64;
            let differential_drive = DifferentialDrive::new(q(1, 2), q(1, 10))
                .expect("benchmark differential-drive geometry");
            let wheel_limits = WheelLimits {
                left_speed: q(100, 1),
                right_speed: q(100, 1),
                left_acceleration: q(100, 1),
                right_acceleration: q(100, 1),
                left_jerk: q(1_000, 1),
                right_jerk: q(1_000, 1),
            };
            let drive_trials = iterations.min(100);
            for _ in 0..drive_trials {
                let started = Instant::now();
                match verify_differential_drive_trajectory(
                    source.trajectory(),
                    &input.limits,
                    &differential_drive,
                    DriveDirection::Forward,
                    &wheel_limits,
                    input.verification,
                    NumericLimits::spec_default(),
                    &mut WorkBudget::new(0, 100_000, 0, 0),
                ) {
                    tempo::DifferentialDriveVerifyOutcome::Certified { .. } => {
                        differential_certified += 1;
                    }
                    tempo::DifferentialDriveVerifyOutcome::Rejected { .. } => {
                        differential_rejected += 1;
                    }
                    tempo::DifferentialDriveVerifyOutcome::Undetermined { .. } => {
                        differential_undetermined += 1;
                    }
                }
                differential_latency_ns.push(started.elapsed().as_nanos());
            }
            differential_latency_ns.sort_unstable();
            let drive_percentile = |percent: usize| {
                differential_latency_ns[((differential_latency_ns.len() - 1) * percent) / 100]
            };
            println!(
                "case={name}_differential_drive trials={drive_trials} certified={differential_certified} rejected={differential_rejected} unresolved={differential_undetermined} p50_ns={} p95_ns={} p99_ns={} max_ns={}",
                drive_percentile(50),
                drive_percentile(95),
                drive_percentile(99),
                differential_latency_ns.last().copied().unwrap_or(0),
            );
            let sample_started = Instant::now();
            for index in 0..=100_i64 {
                let at_ticks = q(index * i64::try_from(segments).unwrap_or(1) / 10, 10);
                let _ = source
                    .trajectory()
                    .sample(&at_ticks, NumericLimits::spec_default());
            }
            let sample_total_ns = sample_started.elapsed().as_nanos();
            let identity = ExportIdentity {
                frame: FrameId::new(String::from("benchmark/map")).expect("benchmark frame"),
                length_unit: LengthUnit::Meter,
            };
            for tolerance in [q(1, 10), q(1, 100), q(1, 1_000)] {
                let config = ExportConfig {
                    max_position_error: tolerance.clone(),
                    max_angle_error: tolerance.clone(),
                    max_pieces: 8_192,
                    chart_resolution: 8,
                    max_depth: 16,
                };
                let mut export_budget = WorkBudget::new(0, 1_000_000, 0, 100_000);
                let export_started = Instant::now();
                let (result, piece_count) = match export_trajectory(
                    &source,
                    &identity,
                    &config,
                    NumericLimits::spec_default(),
                    &mut export_budget,
                ) {
                    ExportOutcome::Certified(approximation) => {
                        let checked = matches!(
                            check_pose_approximation(
                                &source,
                                &approximation,
                                &identity,
                                &config,
                                NumericLimits::spec_default(),
                                &mut WorkBudget::new(0, 1_000_000, 0, 100_000),
                            ),
                            tempo::ExportCheckOutcome::Certified
                        );
                        (
                            if checked {
                                "certified"
                            } else {
                                "checker_rejected"
                            },
                            approximation.pieces.len(),
                        )
                    }
                    ExportOutcome::Uncertified(reason) => (
                        match reason {
                            tempo::ExportFailure::PieceLimit => "piece_limit",
                            _ => "uncertified",
                        },
                        0,
                    ),
                    ExportOutcome::BudgetExhausted { .. } => ("budget_exhausted", 0),
                };
                println!(
                    "case={name}_export tolerance={} result={result} pieces={piece_count} elapsed_ns={}",
                    tolerance.canonical_string(),
                    export_started.elapsed().as_nanos(),
                );
            }
            println!(
                "case={name}_sampling sample_count=101 total_ns={sample_total_ns} mean_sample_ns={}",
                sample_total_ns / 101
            );
        }
        println!(
            "case={name} segments={segments} iterations={iterations} certified={certified} rejected={} unresolved={unresolved} cert_rate_ppm={} p50_ns={} p95_ns={} p99_ns={} max_ns={} throughput_per_s={} mean_subdivision_work={} mean_duration_ticks={}",
            iterations - certified - unresolved,
            certified * 1_000_000 / iterations,
            percentile(50),
            percentile(95),
            percentile(99),
            latency_ns.last().copied().unwrap_or(0),
            (u128::from(iterations) * 1_000_000_000) / elapsed.max(1),
            total_work[1] / u128::from(iterations),
            total_duration_ticks / u128::from(certified.max(1)),
        );
    }
}
