use num_bigint::BigInt;
use tempo::{
    BoundarySide, Direction2, DurationRequest, GenerateRequest, GenerationOutcome, MotionLimits,
    NumericLimits, Path, PathLocation, Point2, Rational, Segment, StopOutcome, StopRequest,
    TickScale, VerificationConfig, VerifyOutcome, WorkBudget, dilate_rest_phase_block,
    flythrough_candidate, flythrough_line_candidate, parameterize, plan_stop,
    uniformly_dilate_candidate, verify_trajectory,
};

fn limits() -> NumericLimits {
    NumericLimits::spec_default()
}

fn q(numerator: i64, denominator: i64) -> Rational {
    Rational::new(BigInt::from(numerator), BigInt::from(denominator), limits())
        .expect("valid rational fixture")
}

fn request(duration: DurationRequest) -> GenerateRequest {
    GenerateRequest {
        path: Path::new(
            vec![Segment::Line([
                Point2::new(q(0, 1), q(0, 1)),
                Point2::new(q(10, 1), q(0, 1)),
            ])],
            limits(),
        )
        .expect("valid line path"),
        heading: Direction2::new(q(1, 1), q(0, 1)).expect("heading"),
        tick_scale: TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        limits: MotionLimits {
            linear_speed: q(2, 1),
            linear_acceleration: q(1, 1),
            linear_jerk: q(1, 1),
            angular_speed: q(1, 1),
            angular_acceleration: q(1, 1),
            angular_jerk: q(1, 1),
        },
        duration,
        verification: VerificationConfig { max_depth: 20 },
        numeric_limits: limits(),
    }
}

#[test]
fn exact_duration_candidate_is_independently_certified() {
    let request = request(DurationRequest::ExactTicks { ticks: 10 });
    let mut budget = WorkBudget::new(0, 100_000, 0, 10);
    let result = parameterize(&request, &mut budget);
    assert!(matches!(
        result,
        GenerationOutcome::Certified {
            candidates_attempted: 1,
            ..
        }
    ));
}

#[test]
fn bounded_duration_search_reaches_first_certified_quintic() {
    let request = request(DurationRequest::AnyCertifiedWithin { max_ticks: 10 });
    let mut budget = WorkBudget::new(0, 100_000, 0, 10);
    let result = parameterize(&request, &mut budget);
    assert!(matches!(
        result,
        GenerationOutcome::Certified {
            duration_ticks,
            candidates_attempted: 5,
            ..
        } if duration_ticks == q(10, 1)
    ));
}

#[test]
fn generation_does_not_claim_infeasibility_for_failed_fixed_profile() {
    let request = request(DurationRequest::ExactTicks { ticks: 1 });
    let mut budget = WorkBudget::new(0, 100_000, 0, 10);
    let result = parameterize(&request, &mut budget);
    assert!(matches!(
        result,
        GenerationOutcome::NoCertifiedTrajectory { .. }
    ));
}

#[test]
fn compatible_collinear_join_has_exact_nonzero_velocity_and_continuous_acceleration() {
    let path = Path::new(
        vec![
            Segment::Line([Point2::new(q(0, 1), q(0, 1)), Point2::new(q(1, 1), q(0, 1))]),
            Segment::Line([Point2::new(q(1, 1), q(0, 1)), Point2::new(q(2, 1), q(0, 1))]),
        ],
        limits(),
    )
    .expect("connected lines");
    let heading = Direction2::new(q(1, 1), q(0, 1)).expect("heading");
    let scale = TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("scale");
    let candidate = flythrough_line_candidate(&path, heading, scale, &[1, 1], limits())
        .expect("compatible fly-through candidate");
    let join = candidate.sample(&q(1, 1), limits()).expect("join state");
    assert_eq!(join.position.x, q(1, 1));
    assert_eq!(join.velocity_x, q(1, 4));
    assert_eq!(join.acceleration_x, q(0, 1));
    let left = candidate
        .sample_with_side(&q(1, 1), BoundarySide::Left, limits())
        .expect("left join state");
    let right = candidate
        .sample_with_side(&q(1, 1), BoundarySide::Right, limits())
        .expect("right join state");
    assert_eq!(left.velocity_x, right.velocity_x);
    assert_eq!(left.acceleration_x, right.acceleration_x);
    assert_eq!(left.phase_index, 0);
    assert_eq!(right.phase_index, 1);
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    let result = verify_trajectory(
        &candidate,
        &MotionLimits {
            linear_speed: q(2, 1),
            linear_acceleration: q(6, 1),
            linear_jerk: q(100, 1),
            angular_speed: q(1, 1),
            angular_acceleration: q(1, 1),
            angular_jerk: q(1, 1),
        },
        VerificationConfig { max_depth: 20 },
        limits(),
        &mut budget,
    );
    assert!(
        matches!(result, VerifyOutcome::Certified { .. }),
        "{result:?}"
    );
}

#[test]
fn noncollinear_mandatory_flythrough_is_rejected_without_geometry_repair() {
    let path = Path::new(
        vec![
            Segment::Line([Point2::new(q(0, 1), q(0, 1)), Point2::new(q(1, 1), q(0, 1))]),
            Segment::Line([Point2::new(q(1, 1), q(0, 1)), Point2::new(q(1, 1), q(1, 1))]),
        ],
        limits(),
    )
    .expect("connected corner");
    let heading = Direction2::new(q(1, 1), q(0, 1)).expect("heading");
    let scale = TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("scale");
    assert!(flythrough_line_candidate(&path, heading, scale, &[1, 1], limits()).is_err());
}

#[test]
fn cubic_join_solves_exact_tangent_and_acceleration_continuity() {
    let path = Path::new(
        vec![
            Segment::CubicBezier([
                Point2::new(q(0, 1), q(0, 1)),
                Point2::new(q(1, 3), q(0, 1)),
                Point2::new(q(2, 3), q(1, 3)),
                Point2::new(q(1, 1), q(1, 1)),
            ]),
            Segment::CubicBezier([
                Point2::new(q(1, 1), q(1, 1)),
                Point2::new(q(4, 3), q(5, 3)),
                Point2::new(q(5, 3), q(8, 3)),
                Point2::new(q(2, 1), q(4, 1)),
            ]),
        ],
        limits(),
    )
    .expect("connected cubic path");
    let heading = Direction2::new(q(1, 1), q(0, 1)).expect("heading");
    let scale = TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("scale");
    let candidate = flythrough_candidate(&path, heading, scale, &[1, 1], limits())
        .expect("compatible cubic join");
    let left = candidate
        .sample_with_side(&q(1, 1), BoundarySide::Left, limits())
        .expect("left join state");
    let right = candidate
        .sample_with_side(&q(1, 1), BoundarySide::Right, limits())
        .expect("right join state");
    assert_eq!(left.velocity_x, right.velocity_x);
    assert_eq!(left.velocity_y, right.velocity_y);
    assert_eq!(left.acceleration_x, right.acceleration_x);
    assert_eq!(left.acceleration_y, right.acceleration_y);
    assert_eq!(left.velocity_x, q(1, 4));
    assert_eq!(left.velocity_y, q(1, 2));
    assert_eq!(left.acceleration_x, q(0, 1));
    assert_eq!(left.acceleration_y, q(1, 8));

    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    let result = verify_trajectory(
        &candidate,
        &MotionLimits {
            linear_speed: q(10, 1),
            linear_acceleration: q(100, 1),
            linear_jerk: q(1000000, 1),
            angular_speed: q(1, 1),
            angular_acceleration: q(1, 1),
            angular_jerk: q(1, 1),
        },
        VerificationConfig { max_depth: 50 },
        limits(),
        &mut budget,
    );
    let VerifyOutcome::Certified {
        trajectory: certified,
        ..
    } = result
    else {
        panic!("cubic fly-through candidate should certify: {result:?}")
    };
    assert!(matches!(
        dilate_rest_phase_block(&certified, 0, 0, 2, limits()),
        Err(tempo::FlyThroughError::NonRestDilationBoundary)
    ));
    let dilated = dilate_rest_phase_block(&certified, 0, 1, 2, limits())
        .expect("whole rest-to-rest path is a valid block");
    let dilated_left = dilated
        .sample_with_side(&q(2, 1), BoundarySide::Left, limits())
        .expect("dilated left join state");
    let dilated_right = dilated
        .sample_with_side(&q(2, 1), BoundarySide::Right, limits())
        .expect("dilated right join state");
    assert_eq!(dilated_left.velocity_x, q(1, 8));
    assert_eq!(dilated_left.velocity_y, q(1, 4));
    assert_eq!(dilated_left.acceleration_y, q(1, 32));
    assert_eq!(dilated_left.velocity_x, dilated_right.velocity_x);
    assert_eq!(dilated_left.acceleration_y, dilated_right.acceleration_y);
    assert!(matches!(
        uniformly_dilate_candidate(&candidate, 0, limits()),
        Err(tempo::FlyThroughError::InvalidDilation)
    ));
}

#[test]

fn cubic_join_rejects_mismatched_endpoint_curvature() {
    let segments = vec![
        Segment::CubicBezier([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(1, 3), q(0, 1)),
            Point2::new(q(2, 3), q(1, 3)),
            Point2::new(q(1, 1), q(1, 1)),
        ]),
        Segment::CubicBezier([
            Point2::new(q(1, 1), q(1, 1)),
            Point2::new(q(4, 3), q(5, 3)),
            Point2::new(q(5, 3), q(3, 1)),
            Point2::new(q(2, 1), q(4, 1)),
        ]),
    ];
    let path = Path::new(segments, limits()).expect("connected cubic path");
    let heading = Direction2::new(q(1, 1), q(0, 1)).expect("heading");
    let scale = TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("scale");
    assert!(matches!(
        flythrough_candidate(&path, heading, scale, &[1, 1], limits()),
        Err(tempo::FlyThroughError::IncompatibleJoin { boundary: 0 })
    ));
}

#[test]
fn rest_phase_block_dilation_preserves_unscaled_neighbor_join() {
    let mut request = request(DurationRequest::ExactTicks { ticks: 20 });
    request.path = Path::new(
        vec![
            Segment::Line([Point2::new(q(0, 1), q(0, 1)), Point2::new(q(1, 1), q(0, 1))]),
            Segment::Line([Point2::new(q(1, 1), q(0, 1)), Point2::new(q(2, 1), q(0, 1))]),
        ],
        limits(),
    )
    .expect("two segment path");
    request.limits = MotionLimits {
        linear_speed: q(2, 1),
        linear_acceleration: q(1, 1),
        linear_jerk: q(1, 1),
        angular_speed: q(1, 1),
        angular_acceleration: q(1, 1),
        angular_jerk: q(1, 1),
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 10);
    let GenerationOutcome::Certified { trajectory, .. } = parameterize(&request, &mut budget)
    else {
        panic!("rest-to-rest baseline should certify")
    };
    let dilated = dilate_rest_phase_block(&trajectory, 0, 0, 2, limits())
        .expect("rest-bounded block should dilate");
    assert_eq!(dilated.phases()[0].duration_ticks, q(20, 1));
    assert_eq!(dilated.phases()[1].duration_ticks, q(10, 1));
    let join = dilated
        .sample(&q(20, 1), limits())
        .expect("shared rest join");
    assert_eq!(join.position.x, q(1, 1));
    assert_eq!(join.velocity_x, q(0, 1));
    assert_eq!(join.acceleration_x, q(0, 1));
    assert!(matches!(
        dilate_rest_phase_block(&trajectory, 0, 1, 0, limits()),
        Err(tempo::FlyThroughError::InvalidDilation)
    ));
}

#[test]
fn planned_stop_preserves_nonrest_initial_state_and_exact_duration() {
    let request = StopRequest {
        path: Path::new(
            vec![Segment::Line([
                Point2::new(q(0, 1), q(0, 1)),
                Point2::new(q(2, 1), q(0, 1)),
            ])],
            limits(),
        )
        .expect("stop path"),
        authorized_stop: PathLocation {
            segment: 0,
            u: q(1, 1),
        },
        heading: Direction2::new(q(1, 1), q(0, 1)).expect("heading"),
        tick_scale: TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        initial_progress_rate: q(1, 2),
        initial_progress_acceleration: q(0, 1),
        duration_ticks: 2,
        limits: MotionLimits {
            linear_speed: q(5, 1),
            linear_acceleration: q(20, 1),
            linear_jerk: q(100, 1),
            angular_speed: q(2, 1),
            angular_acceleration: q(2, 1),
            angular_jerk: q(2, 1),
        },
        verification: VerificationConfig { max_depth: 20 },
        numeric_limits: limits(),
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 1);
    let StopOutcome::Certified { trajectory, .. } = plan_stop(&request, &mut budget) else {
        panic!("expected a certified planned stop");
    };
    assert!(!trajectory.is_rest_to_rest());
    let initial = trajectory
        .trajectory()
        .sample(&q(0, 1), limits())
        .expect("initial sample");
    assert_eq!(initial.velocity_x, q(1, 1));
    let final_state = trajectory
        .trajectory()
        .sample(&q(2, 1), limits())
        .expect("final sample");
    assert_eq!(final_state.velocity_x, q(0, 1));
    assert_eq!(final_state.acceleration_x, q(0, 1));
}
