use std::time::Instant;

use num_bigint::BigInt;
use tempo::{
    CanonicalNodePose, DifferentialDrive, Direction2, DriveDirection, DurationRequest,
    EdgeTemplate, ExportConfig, ExportIdentity, ExportOutcome, FlyThroughError, FrameId,
    GenerateRequest, LengthUnit, MotionLimits, NumericLimits, Path, Point2, ProfileId, Rational,
    Segment, TickScale, VerificationConfig, WheelLimits, WorkBudget, check_pose_approximation,
    export_trajectory, flythrough_candidate, parameterize, verify_differential_drive_trajectory,
};

fn q(numerator: i64, denominator: i64) -> Rational {
    Rational::new(
        BigInt::from(numerator),
        BigInt::from(denominator),
        NumericLimits::spec_default(),
    )
    .expect("benchmark rational")
}

fn request(segments: usize, shape: &str) -> GenerateRequest {
    let limits = NumericLimits::spec_default();
    let segments = match shape {
        "cubic" => vec![Segment::CubicBezier([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(0, 1), q(1, 1)),
            Point2::new(q(1, 1), q(1, 1)),
            Point2::new(q(1, 1), q(0, 1)),
        ])],
        "high_curvature" => vec![Segment::CubicBezier([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(1, 3), q(10, 1)),
            Point2::new(q(2, 3), q(-10, 1)),
            Point2::new(q(1, 1), q(0, 1)),
        ])],
        "warehouse" => vec![
            Segment::Line([Point2::new(q(0, 1), q(0, 1)), Point2::new(q(1, 1), q(0, 1))]),
            Segment::Line([Point2::new(q(1, 1), q(0, 1)), Point2::new(q(1, 1), q(1, 1))]),
            Segment::Line([Point2::new(q(1, 1), q(1, 1)), Point2::new(q(2, 1), q(1, 1))]),
        ],
        _ => (0..segments)
            .map(|index| {
                let x = i64::try_from(index).expect("bounded index");
                Segment::Line([
                    Point2::new(q(x, 1), q(0, 1)),
                    Point2::new(q(x + 1, 1), q(0, 1)),
                ])
            })
            .collect(),
    };
    let segment_count = segments.len();
    let path = Path::new(segments, limits).expect("benchmark path");
    let ticks_per_segment = if shape == "high_curvature" { 100 } else { 10 };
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
            ticks: u64::try_from(segment_count).expect("segment count") * ticks_per_segment,
        },
        verification: VerificationConfig { max_depth: 20 },
        numeric_limits: limits,
    }
}

fn main() {
    let limits = NumericLimits::spec_default();
    let rejected_join_path = Path::new(
        vec![
            Segment::Line([Point2::new(q(0, 1), q(0, 1)), Point2::new(q(1, 1), q(0, 1))]),
            Segment::Line([Point2::new(q(1, 1), q(0, 1)), Point2::new(q(1, 1), q(1, 1))]),
        ],
        limits,
    )
    .expect("benchmark rejected-join path");
    let rejected_heading = Direction2::new(q(1, 1), q(0, 1)).expect("benchmark heading");
    let rejected_scale =
        TickScale::new(BigInt::from(1), BigInt::from(1), limits).expect("benchmark tick scale");
    let mut rejected_join_latencies = Vec::with_capacity(1_000);
    let mut rejected_join_count = 0_u64;
    for _ in 0..10_000 {
        let started = Instant::now();
        if matches!(
            flythrough_candidate(
                &rejected_join_path,
                rejected_heading.clone(),
                rejected_scale.clone(),
                &[1, 1],
                limits,
            ),
            Err(FlyThroughError::IncompatibleJoin { boundary: 0 })
        ) {
            rejected_join_count += 1;
        }
        rejected_join_latencies.push(started.elapsed().as_nanos());
    }
    rejected_join_latencies.sort_unstable();
    let join_percentile = |percent: usize| {
        rejected_join_latencies[((rejected_join_latencies.len() - 1) * percent) / 100]
    };
    println!(
        "case=mandatory_incompatible_join trials=1000 rejected={rejected_join_count} p50_ns={} p95_ns={} p99_ns={} max_ns={}",
        join_percentile(50),
        join_percentile(95),
        join_percentile(99),
        rejected_join_latencies.last().copied().unwrap_or(0),
    );

    for (name, segments, iterations, shape) in [
        ("line_1", 1, 1_000_u64, "line"),
        ("line_10", 10, 300, "line"),
        ("line_100", 100, 30, "line"),
        ("cubic_1", 1, 300, "cubic"),
        ("high_curvature_1", 1, 100, "high_curvature"),
        ("warehouse_3", 3, 100, "warehouse"),
    ] {
        let input = request(segments, shape);
        let total_ticks = u64::try_from(input.path.len()).expect("path segment count")
            * if shape == "high_curvature" { 100 } else { 10 };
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
                let at_ticks = q(
                    index * i64::try_from(total_ticks).expect("benchmark duration"),
                    100,
                );
                let _ = source
                    .trajectory()
                    .sample(&at_ticks, NumericLimits::spec_default());
            }
            let sample_total_ns = sample_started.elapsed().as_nanos();
            let identity = ExportIdentity {
                frame: FrameId::new(String::from("benchmark/map")).expect("benchmark frame"),
                length_unit: LengthUnit::Meter,
            };
            let mut template_export = None;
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
                        if tolerance == q(1, 100) && checked {
                            template_export = Some((*approximation).clone());
                        }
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
            if let Some(approximation) = template_export {
                let first = approximation
                    .pieces
                    .first()
                    .expect("export has a first piece");
                let last = approximation
                    .pieces
                    .last()
                    .expect("export has a last piece");
                let from_pose = CanonicalNodePose {
                    position: first.translation[0].clone(),
                    rotation: first.rotation.clone(),
                };
                let to_pose = CanonicalNodePose {
                    position: last.translation[3].clone(),
                    rotation: last.rotation.clone(),
                };
                let duration_ticks = total_ticks;
                let template_config = ExportConfig {
                    max_position_error: q(1, 100),
                    max_angle_error: q(1, 100),
                    max_pieces: 8_192,
                    chart_resolution: 8,
                    max_depth: 16,
                };
                let profile =
                    ProfileId::new(String::from("benchmark-profile")).expect("benchmark profile");
                for template_count in [1_usize, 10, 100] {
                    let started = Instant::now();
                    let mut templates = Vec::with_capacity(template_count);
                    for _ in 0..template_count {
                        templates.push(
                            EdgeTemplate::new(
                                profile.clone(),
                                identity.clone(),
                                from_pose.clone(),
                                to_pose.clone(),
                                duration_ticks,
                                (*source).clone(),
                                approximation.clone(),
                                &template_config,
                                NumericLimits::spec_default(),
                                &mut WorkBudget::new(0, 1_000_000, 0, 100_000),
                            )
                            .expect("verified benchmark edge template"),
                        );
                    }
                    let precompute_elapsed_ns = started.elapsed().as_nanos();
                    let schedule_started = Instant::now();
                    let mut scheduled_edges = 0_u64;
                    let mut interval_checksum = 0_u128;
                    for _ in 0..10_000 {
                        let mut reservations = Vec::with_capacity(100);
                        for index in 0..100 {
                            let template = &templates[index % templates.len()];
                            let template = std::hint::black_box(template);
                            let departure = u64::try_from(index)
                                .expect("bounded mock schedule index")
                                .checked_mul(template.duration_ticks())
                                .expect("bounded mock departure");
                            let arrival = departure
                                .checked_add(template.duration_ticks())
                                .expect("bounded mock arrival");
                            reservations.push(std::hint::black_box((departure, arrival)));
                        }
                        assert!(reservations.iter().all(|(start, end)| start < end));
                        assert!(reservations.windows(2).all(|pair| pair[0].1 <= pair[1].0));
                        scheduled_edges += u64::try_from(reservations.len())
                            .expect("bounded mock schedule length");
                        interval_checksum += reservations
                            .iter()
                            .map(|(_, end)| u128::from(*end))
                            .sum::<u128>();
                        std::hint::black_box(&reservations);
                    }
                    println!(
                        "case={name}_template_precompute templates={} profiles=1 elapsed_ns={} mock_schedule_repetitions=10000 mock_schedule_edges={scheduled_edges} mock_schedule_edges_per_batch=100 mock_schedule_mean_ns={} checksum={interval_checksum}",
                        templates.len(),
                        precompute_elapsed_ns,
                        schedule_started.elapsed().as_nanos() / 10_000,
                    );
                }
            }
            println!(
                "case={name}_sampling sample_count=101 total_ns={sample_total_ns} mean_sample_ns={}",
                sample_total_ns / 101
            );
        }
        println!(
            "case={name} segments={segments} iterations={iterations} certified={certified} rejected={} unresolved={unresolved} cert_rate_ppm={} p50_ns={} p95_ns={} p99_ns={} max_ns={} throughput_per_s={} mean_candidate_work={} mean_subdivision_work={} mean_duration_ticks={}",
            iterations - certified - unresolved,
            certified * 1_000_000 / iterations,
            percentile(50),
            percentile(95),
            percentile(99),
            latency_ns.last().copied().unwrap_or(0),
            (u128::from(iterations) * 1_000_000_000) / elapsed.max(1),
            total_work[3] / u128::from(iterations),
            total_work[1] / u128::from(iterations),
            total_duration_ticks / u128::from(certified.max(1)),
        );
        if name == "line_10" {
            let mut search_request = input.clone();
            search_request.duration = DurationRequest::AnyCertifiedWithin { max_ticks: 100 };
            let mut search_latencies_ns = Vec::with_capacity(100);
            let mut search_certified = 0_u64;
            let mut search_rejected = 0_u64;
            let mut search_unresolved = 0_u64;
            let mut search_candidates = 0_u128;
            let mut search_duration_ticks = 0_u128;
            for _ in 0..100 {
                let mut budget = WorkBudget::new(0, 100_000, 0, 8);
                let started = Instant::now();
                match parameterize(&search_request, &mut budget) {
                    tempo::GenerationOutcome::Certified {
                        candidates_attempted,
                        duration_ticks,
                        ..
                    } => {
                        search_certified += 1;
                        search_candidates += u128::from(candidates_attempted);
                        search_duration_ticks += duration_ticks
                            .numerator()
                            .to_string()
                            .parse::<u128>()
                            .unwrap_or(0);
                    }
                    tempo::GenerationOutcome::NoCertifiedTrajectory {
                        candidates_attempted,
                        ..
                    } => {
                        search_rejected += 1;
                        search_candidates += u128::from(candidates_attempted);
                    }
                    tempo::GenerationOutcome::BudgetExhausted { .. } => {
                        search_unresolved += 1;
                    }
                }
                search_latencies_ns.push(started.elapsed().as_nanos());
            }
            search_latencies_ns.sort_unstable();
            let search_percentile = |percent: usize| {
                search_latencies_ns[((search_latencies_ns.len() - 1) * percent) / 100]
            };
            println!(
                "case=line_10_duration_search trials=100 max_ticks=100 certified={search_certified} rejected={search_rejected} unresolved={search_unresolved} mean_candidates={} mean_certified_duration_ticks={} p50_ns={} p95_ns={} p99_ns={} max_ns={}",
                search_candidates / 100,
                search_duration_ticks / u128::from(search_certified.max(1)),
                search_percentile(50),
                search_percentile(95),
                search_percentile(99),
                search_latencies_ns.last().copied().unwrap_or(0),
            );
        }
    }
}
