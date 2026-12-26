use num_bigint::BigInt;
use tempo::{
    BernsteinPolynomial, BoundarySide, DifferentialDrive, DifferentialDriveVerifyFailure,
    DifferentialDriveVerifyOutcome, Direction2, DriveDirection, DurationRequest,
    ExportCheckOutcome, ExportConfig, ExportIdentity, ExportOutcome, FrameId, GenerateRequest,
    GenerationOutcome, HeadingLaw, HoldPhase, KnotConstraint, KnotStopPolicy, LengthUnit,
    MotionLimits, NumericLimits, Path, PathLocation, Point2, Rational, RotatePhase, Segment,
    StopOutcome, StopRequest, TickScale, Trajectory, TranslationPhase, VerificationConfig,
    VerifyOutcome, WheelLimits, WorkBudget, check_pose_approximation, dilate_rest_phase_block,
    export_trajectory, flythrough_candidate, flythrough_line_candidate, parameterize, plan_stop,
    uniformly_dilate_candidate, verify_differential_drive_trajectory, verify_trajectory,
};

fn limits() -> NumericLimits {
    NumericLimits::spec_default()
}

fn q(numerator: i64, denominator: i64) -> Rational {
    Rational::new(BigInt::from(numerator), BigInt::from(denominator), limits())
        .expect("valid rational fixture")
}

fn export_identity() -> ExportIdentity {
    ExportIdentity {
        frame: FrameId::new(String::from("warehouse")).expect("frame"),
        length_unit: LengthUnit::Meter,
    }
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

fn rest_progress() -> BernsteinPolynomial {
    BernsteinPolynomial::new(vec![q(0, 1), q(0, 1), q(0, 1), q(1, 1), q(1, 1), q(1, 1)])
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
fn differential_drive_verifier_proves_straight_wheel_limits_continuously() {
    let request = request(DurationRequest::ExactTicks { ticks: 10 });
    let candidate = Trajectory::new(
        request.path.clone(),
        request.heading.clone(),
        request.tick_scale.clone(),
        vec![TranslationPhase {
            segment: 0,
            progress: rest_progress(),
            duration_ticks: q(10, 1),
        }],
    );
    let drive = DifferentialDrive::new(q(1, 2), q(1, 10)).expect("drive dimensions");
    let wheel_limits = WheelLimits {
        left_speed: q(19, 1),
        right_speed: q(19, 1),
        left_acceleration: q(10, 1),
        right_acceleration: q(10, 1),
        left_jerk: q(10, 1),
        right_jerk: q(10, 1),
    };
    let result = verify_differential_drive_trajectory(
        &candidate,
        &request.limits,
        &drive,
        DriveDirection::Forward,
        &wheel_limits,
        request.verification,
        limits(),
        &mut WorkBudget::new(0, 200_000, 0, 0),
    );
    match result {
        DifferentialDriveVerifyOutcome::Certified { wheel_bounds, .. } => {
            assert_eq!(wheel_bounds.len(), 1);
            assert!(wheel_bounds[0].left_speed_squared <= q(361, 1));
            assert_eq!(wheel_bounds[0].left_speed_squared, q(5625, 16));
            assert_eq!(wheel_bounds[0].right_speed_squared, q(5625, 16));
        }
        other => panic!("expected wheel profile to certify, got {other:?}"),
    }

    let too_slow_wheels = WheelLimits {
        left_speed: q(18, 1),
        right_speed: q(19, 1),
        ..wheel_limits.clone()
    };
    let rejected = verify_differential_drive_trajectory(
        &candidate,
        &request.limits,
        &drive,
        DriveDirection::Forward,
        &too_slow_wheels,
        request.verification,
        limits(),
        &mut WorkBudget::new(0, 200_000, 0, 0),
    );
    assert!(matches!(
        rejected,
        DifferentialDriveVerifyOutcome::Rejected {
            reason: DifferentialDriveVerifyFailure::WheelLimitExceeded {
                wheel: tempo::WheelSide::Left,
                quantity: tempo::WheelQuantity::Speed,
                ..
            }
        }
    ));

    let wrong_direction = verify_differential_drive_trajectory(
        &candidate,
        &request.limits,
        &drive,
        DriveDirection::Reverse,
        &wheel_limits,
        request.verification,
        limits(),
        &mut WorkBudget::new(0, 200_000, 0, 0),
    );
    assert!(matches!(
        wrong_direction,
        DifferentialDriveVerifyOutcome::Rejected {
            reason: DifferentialDriveVerifyFailure::UnsupportedPhase { phase: 0 }
        }
    ));

    let reverse_heading = Direction2::new(q(-1, 1), q(0, 1)).expect("reverse heading");
    let reverse_candidate = Trajectory::new(
        candidate.path().clone(),
        reverse_heading,
        candidate.tick_scale().clone(),
        candidate.phases().to_vec(),
    );
    assert!(matches!(
        verify_differential_drive_trajectory(
            &reverse_candidate,
            &request.limits,
            &drive,
            DriveDirection::Reverse,
            &wheel_limits,
            request.verification,
            limits(),
            &mut WorkBudget::new(0, 200_000, 0, 0),
        ),
        DifferentialDriveVerifyOutcome::Certified { .. }
    ));
}

#[test]
fn differential_drive_verifier_proves_explicit_spins_with_opposite_wheel_rates() {
    let path = Path::new(
        vec![Segment::Line([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(10, 1), q(0, 1)),
        ])],
        limits(),
    )
    .expect("valid line path");
    let east = Direction2::new(q(1, 1), q(0, 1)).expect("east heading");
    let north = Direction2::new(q(0, 1), q(1, 1)).expect("north heading");
    let candidate = Trajectory::new_with_knot_constraints(
        path,
        east.clone(),
        vec![HeadingLaw::constant(east.clone())],
        Vec::new(),
        vec![RotatePhase {
            after_segment: Some(0),
            heading_law: HeadingLaw {
                start: east,
                end: north,
            },
            progress: rest_progress(),
            duration_ticks: q(4, 1),
        }],
        vec![KnotConstraint {
            after_segment: Some(0),
            stop_policy: KnotStopPolicy::Required,
            turn_allowed: true,
        }],
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![TranslationPhase {
            segment: 0,
            progress: rest_progress(),
            duration_ticks: q(10, 1),
        }],
    );
    let mut motion = request(DurationRequest::ExactTicks { ticks: 10 }).limits;
    motion.angular_jerk = q(10, 1);
    let wheel_limits = WheelLimits {
        left_speed: q(19, 1),
        right_speed: q(19, 1),
        left_acceleration: q(10, 1),
        right_acceleration: q(10, 1),
        left_jerk: q(10, 1),
        right_jerk: q(10, 1),
    };
    let result = verify_differential_drive_trajectory(
        &candidate,
        &motion,
        &DifferentialDrive::new(q(1, 2), q(1, 10)).expect("drive dimensions"),
        DriveDirection::Forward,
        &wheel_limits,
        VerificationConfig { max_depth: 24 },
        limits(),
        &mut WorkBudget::new(0, 200_000, 0, 0),
    );
    match result {
        DifferentialDriveVerifyOutcome::Certified { wheel_bounds, .. } => {
            assert_eq!(wheel_bounds.len(), 2);
            assert_eq!(wheel_bounds[0].left_speed_squared, q(5625, 16));
            assert_eq!(wheel_bounds[1].left_speed_squared, q(361, 1));
            assert_eq!(wheel_bounds[1].right_speed_squared, q(361, 1));
        }
        other => panic!("expected spin wheel limits to certify, got {other:?}"),
    }
}

#[test]
fn rest_block_dilation_scales_an_internal_rotation_with_its_translations() {
    let path = Path::new(
        vec![
            Segment::Line([
                Point2::new(q(0, 1), q(0, 1)),
                Point2::new(q(10, 1), q(0, 1)),
            ]),
            Segment::Line([
                Point2::new(q(10, 1), q(0, 1)),
                Point2::new(q(10, 1), q(10, 1)),
            ]),
        ],
        limits(),
    )
    .expect("connected right angle path");
    let east = Direction2::new(q(1, 1), q(0, 1)).expect("east heading");
    let north = Direction2::new(q(0, 1), q(1, 1)).expect("north heading");
    let candidate = Trajectory::new_with_knot_constraints(
        path,
        east.clone(),
        vec![
            HeadingLaw::constant(east.clone()),
            HeadingLaw::constant(north.clone()),
        ],
        Vec::new(),
        vec![RotatePhase {
            after_segment: Some(0),
            heading_law: HeadingLaw {
                start: east,
                end: north,
            },
            progress: rest_progress(),
            duration_ticks: q(4, 1),
        }],
        vec![KnotConstraint {
            after_segment: Some(0),
            stop_policy: KnotStopPolicy::Required,
            turn_allowed: true,
        }],
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![
            TranslationPhase {
                segment: 0,
                progress: rest_progress(),
                duration_ticks: q(2, 1),
            },
            TranslationPhase {
                segment: 1,
                progress: rest_progress(),
                duration_ticks: q(2, 1),
            },
        ],
    );
    let motion = MotionLimits {
        linear_speed: q(10, 1),
        linear_acceleration: q(20, 1),
        linear_jerk: q(100, 1),
        angular_speed: q(2, 1),
        angular_acceleration: q(2, 1),
        angular_jerk: q(10, 1),
    };
    let certified = match verify_trajectory(
        &candidate,
        &motion,
        VerificationConfig { max_depth: 24 },
        limits(),
        &mut WorkBudget::new(0, 200_000, 0, 0),
    ) {
        VerifyOutcome::Certified { trajectory, .. } => trajectory,
        other => panic!("expected turning route to certify, got {other:?}"),
    };
    let dilated = dilate_rest_phase_block(&certified, 0, 1, 2, limits())
        .expect("dilate connected rest block");
    assert_eq!(dilated.phases()[0].duration_ticks, q(4, 1));
    assert_eq!(dilated.phases()[1].duration_ticks, q(4, 1));
    assert_eq!(dilated.rotations()[0].duration_ticks, q(8, 1));
    assert_eq!(
        dilated.duration_ticks(limits()).expect("duration"),
        q(16, 1)
    );
    assert!(
        dilated
            .sample(&q(6, 1), limits())
            .expect("rotation sample")
            .is_rotate
    );
}

#[test]
fn explicit_knot_hold_is_sampled_verified_and_keeps_fixed_duration_when_dilated() {
    let path = Path::new(
        vec![
            Segment::Line([
                Point2::new(q(0, 1), q(0, 1)),
                Point2::new(q(10, 1), q(0, 1)),
            ]),
            Segment::Line([
                Point2::new(q(10, 1), q(0, 1)),
                Point2::new(q(20, 1), q(0, 1)),
            ]),
        ],
        limits(),
    )
    .expect("two connected route segments");
    let heading = Direction2::new(q(1, 1), q(0, 1)).expect("heading");
    let candidate = Trajectory::new_with_phases(
        path,
        heading.clone(),
        vec![
            HeadingLaw::constant(heading.clone()),
            HeadingLaw::constant(heading.clone()),
        ],
        vec![HoldPhase {
            after_segment: Some(0),
            duration_ticks: q(3, 1),
            heading,
        }],
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![
            TranslationPhase {
                segment: 0,
                progress: rest_progress(),
                duration_ticks: q(2, 1),
            },
            TranslationPhase {
                segment: 1,
                progress: rest_progress(),
                duration_ticks: q(2, 1),
            },
        ],
    );
    assert_eq!(
        candidate.duration_ticks(limits()).expect("duration"),
        q(7, 1)
    );
    let hold_state = candidate.sample(&q(3, 1), limits()).expect("hold sample");
    assert!(hold_state.is_hold);
    assert_eq!(hold_state.phase_index, 1);
    assert_eq!(hold_state.position.x, q(10, 1));
    assert_eq!(hold_state.velocity_x, q(0, 1));

    let mut motion = request(DurationRequest::ExactTicks { ticks: 10 }).limits;
    motion.linear_speed = q(10, 1);
    motion.linear_acceleration = q(20, 1);
    motion.linear_jerk = q(100, 1);
    let mut budget = WorkBudget::new(0, 200_000, 0, 0);
    let verified = verify_trajectory(
        &candidate,
        &motion,
        VerificationConfig { max_depth: 24 },
        limits(),
        &mut budget,
    );
    let certified = match verified {
        VerifyOutcome::Certified { trajectory, bounds } => {
            assert_eq!(bounds.len(), 3);
            assert_eq!(bounds[1].phase, 1);
            assert_eq!(bounds[1].speed_squared, q(0, 1));
            trajectory
        }
        other => panic!("expected explicit hold to certify, got {other:?}"),
    };
    let export = export_trajectory(
        &certified,
        &export_identity(),
        &ExportConfig {
            max_position_error: q(1, 100),
            max_angle_error: q(1, 100),
            max_pieces: 64,
            chart_resolution: 64,
            max_depth: 12,
        },
        limits(),
        &mut WorkBudget::new(0, 100_000, 0, 100_000),
    );
    let approximation = match export {
        ExportOutcome::Certified(approximation) => approximation,
        other => panic!("expected hold occupancy export, got {other:?}"),
    };
    assert!(approximation.pieces.iter().any(|piece| {
        piece.time_start == q(2, 1)
            && piece.time_end == q(5, 1)
            && piece.translation[0].x == q(10, 1)
            && piece.translation[3].x == q(10, 1)
    }));
    assert!(matches!(
        check_pose_approximation(
            &certified,
            &approximation,
            &export_identity(),
            &ExportConfig {
                max_position_error: q(1, 100),
                max_angle_error: q(1, 100),
                max_pieces: 64,
                chart_resolution: 64,
                max_depth: 12,
            },
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 100_000),
        ),
        ExportCheckOutcome::Certified
    ));

    let dilated = uniformly_dilate_candidate(&candidate, 2, limits()).expect("dilate motion");
    assert_eq!(
        dilated.duration_ticks(limits()).expect("dilated duration"),
        q(11, 1)
    );
    assert_eq!(dilated.holds()[0].duration_ticks, q(3, 1));
}

#[test]
fn explicit_in_place_rotation_is_sampled_and_continuously_verified() {
    let path = Path::new(
        vec![Segment::Line([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(10, 1), q(0, 1)),
        ])],
        limits(),
    )
    .expect("valid line path");
    let east = Direction2::new(q(1, 1), q(0, 1)).expect("east heading");
    let north = Direction2::new(q(0, 1), q(1, 1)).expect("north heading");
    let candidate = Trajectory::new_with_knot_constraints(
        path,
        east.clone(),
        vec![HeadingLaw {
            start: north.clone(),
            end: north,
        }],
        Vec::new(),
        vec![RotatePhase {
            after_segment: None,
            heading_law: HeadingLaw {
                start: east,
                end: Direction2::new(q(0, 1), q(1, 1)).expect("north heading"),
            },
            progress: rest_progress(),
            duration_ticks: q(4, 1),
        }],
        vec![KnotConstraint {
            after_segment: None,
            stop_policy: KnotStopPolicy::Required,
            turn_allowed: true,
        }],
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![TranslationPhase {
            segment: 0,
            progress: rest_progress(),
            duration_ticks: q(10, 1),
        }],
    );
    assert_eq!(
        candidate.duration_ticks(limits()).expect("duration"),
        q(14, 1)
    );
    let middle = candidate
        .sample(&q(2, 1), limits())
        .expect("rotation midpoint");
    assert!(middle.is_rotate);
    assert_eq!(middle.position.x, q(0, 1));
    assert_eq!(middle.heading.x, q(1, 2));
    assert_eq!(middle.heading.y, q(1, 2));
    assert_eq!(middle.angular_velocity, q(15, 16));

    let mut motion = request(DurationRequest::ExactTicks { ticks: 10 }).limits;
    motion.linear_speed = q(2, 1);
    motion.angular_speed = q(2, 1);
    motion.angular_acceleration = q(2, 1);
    motion.angular_jerk = q(10, 1);
    let verified = verify_trajectory(
        &candidate,
        &motion,
        VerificationConfig { max_depth: 24 },
        limits(),
        &mut WorkBudget::new(0, 200_000, 0, 0),
    );
    match verified {
        VerifyOutcome::Certified { trajectory, bounds } => {
            assert_eq!(bounds.len(), 2);
            assert_eq!(bounds[0].phase, 0);
            assert_eq!(bounds[0].speed_squared, q(0, 1));
            assert_eq!(bounds[1].phase, 1);
            let end = trajectory
                .trajectory()
                .sample_with_side(&q(4, 1), BoundarySide::Left, limits())
                .expect("rotation end");
            assert_eq!(end.heading.x, q(0, 1));
            assert_eq!(end.heading.y, q(1, 1));
            assert_eq!(end.angular_velocity, q(0, 1));
            let exported = export_trajectory(
                &trajectory,
                &export_identity(),
                &ExportConfig {
                    max_position_error: q(1, 100),
                    max_angle_error: q(1, 100),
                    max_pieces: 64,
                    chart_resolution: 256,
                    max_depth: 12,
                },
                limits(),
                &mut WorkBudget::new(0, 100_000, 0, 100_000),
            );
            let ExportOutcome::Certified(approximation) = exported else {
                panic!("expected a certified rotation export, got {exported:?}");
            };
            assert!(approximation.global_angle_error <= q(1, 100));
            let checked = check_pose_approximation(
                &trajectory,
                &approximation,
                &export_identity(),
                &ExportConfig {
                    max_position_error: q(1, 100),
                    max_angle_error: q(1, 100),
                    max_pieces: 64,
                    chart_resolution: 256,
                    max_depth: 12,
                },
                limits(),
                &mut WorkBudget::new(0, 100_000, 0, 0),
            );
            assert_eq!(checked, ExportCheckOutcome::Certified);
        }
        other => panic!("expected explicit rotation to certify, got {other:?}"),
    }

    let mut invalid_rotations = candidate.rotations().to_vec();
    invalid_rotations[0].heading_law.end = invalid_rotations[0].heading_law.start.clone();
    let stationary_rotation = Trajectory::new_with_knot_constraints(
        candidate.path().clone(),
        candidate.heading().clone(),
        candidate.heading_laws().to_vec(),
        candidate.holds().to_vec(),
        invalid_rotations,
        candidate.knot_constraints().to_vec(),
        candidate.tick_scale().clone(),
        candidate.phases().to_vec(),
    );
    let rejected = verify_trajectory(
        &stationary_rotation,
        &motion,
        VerificationConfig { max_depth: 24 },
        limits(),
        &mut WorkBudget::new(0, 200_000, 0, 0),
    );
    assert!(matches!(
        rejected,
        VerifyOutcome::Rejected {
            reason: tempo::VerifyFailure::Structural(tempo::TrajectoryError::InvalidRotation)
        }
    ));
    let denied_turn = Trajectory::new_with_knot_constraints(
        candidate.path().clone(),
        candidate.heading().clone(),
        candidate.heading_laws().to_vec(),
        candidate.holds().to_vec(),
        candidate.rotations().to_vec(),
        vec![KnotConstraint {
            after_segment: None,
            stop_policy: KnotStopPolicy::Required,
            turn_allowed: false,
        }],
        candidate.tick_scale().clone(),
        candidate.phases().to_vec(),
    );
    assert!(matches!(
        verify_trajectory(
            &denied_turn,
            &motion,
            VerificationConfig { max_depth: 24 },
            limits(),
            &mut WorkBudget::new(0, 200_000, 0, 0),
        ),
        VerifyOutcome::Rejected {
            reason: tempo::VerifyFailure::Structural(tempo::TrajectoryError::InvalidKnotConstraint)
        }
    ));
}

#[test]
fn mandatory_no_stop_rejects_a_profile_that_stops_at_the_knot() {
    let path = Path::new(
        vec![
            Segment::Line([
                Point2::new(q(0, 1), q(0, 1)),
                Point2::new(q(10, 1), q(0, 1)),
            ]),
            Segment::Line([
                Point2::new(q(10, 1), q(0, 1)),
                Point2::new(q(20, 1), q(0, 1)),
            ]),
        ],
        limits(),
    )
    .expect("connected route");
    let heading = Direction2::new(q(1, 1), q(0, 1)).expect("heading");
    let candidate = Trajectory::new_with_knot_constraints(
        path,
        heading.clone(),
        vec![HeadingLaw::constant(heading.clone()); 2],
        Vec::new(),
        Vec::new(),
        vec![KnotConstraint {
            after_segment: Some(0),
            stop_policy: KnotStopPolicy::Forbidden,
            turn_allowed: false,
        }],
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![
            TranslationPhase {
                segment: 0,
                progress: rest_progress(),
                duration_ticks: q(10, 1),
            },
            TranslationPhase {
                segment: 1,
                progress: rest_progress(),
                duration_ticks: q(10, 1),
            },
        ],
    );
    let mut motion = request(DurationRequest::ExactTicks { ticks: 10 }).limits;
    motion.linear_speed = q(2, 1);
    motion.linear_acceleration = q(1, 1);
    motion.linear_jerk = q(1, 1);
    assert!(matches!(
        verify_trajectory(
            &candidate,
            &motion,
            VerificationConfig { max_depth: 24 },
            limits(),
            &mut WorkBudget::new(0, 200_000, 0, 0),
        ),
        VerifyOutcome::Rejected {
            reason: tempo::VerifyFailure::Structural(tempo::TrajectoryError::InvalidKnotConstraint)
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
