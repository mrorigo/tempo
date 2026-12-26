use num_bigint::BigInt;
use tempo::{
    AxisLimits, AxisQuantity, BoundaryConditions, BoundarySide, BoundaryState, CoordinateAxis,
    DerivativeTriplet, DifferentialDrive, Direction2, ExportConfig, ExportIdentity, ExportOutcome,
    FrameId, HeadingLaw, LengthUnit, MotionLimits, NumericLimits, Path, Point2, Rational, Segment,
    SignedLimit, TickScale, Trajectory, TranslationPhase, VerificationConfig, VerifyFailure,
    VerifyOutcome, WorkBudget, export_trajectory, quintic_hermite_progress, verify_trajectory,
    verify_trajectory_with_axis_limits,
};

fn limits() -> NumericLimits {
    NumericLimits::spec_default()
}

fn signed(lower: i64, upper: i64) -> SignedLimit {
    SignedLimit::new(q(lower, 1), q(upper, 1), limits()).expect("valid signed interval")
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

fn path(distance: i64) -> Path {
    Path::new(
        vec![Segment::Line([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(distance, 1), q(0, 1)),
        ])],
        limits(),
    )
    .expect("valid path")
}

fn smoothstep() -> tempo::BernsteinPolynomial {
    tempo::BernsteinPolynomial::new(vec![q(0, 1), q(0, 1), q(0, 1), q(1, 1), q(1, 1), q(1, 1)])
}

fn trajectory(distance: i64, duration_ticks: i64) -> Trajectory {
    Trajectory::new(
        path(distance),
        Direction2::new(q(1, 1), q(0, 1)).expect("heading"),
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![TranslationPhase {
            segment: 0,
            progress: smoothstep(),
            duration_ticks: q(duration_ticks, 1),
        }],
    )
}

fn motion_limits(speed: i64, acceleration: i64, jerk: i64) -> MotionLimits {
    MotionLimits {
        linear_speed: q(speed, 1),
        linear_acceleration: q(acceleration, 1),
        linear_jerk: q(jerk, 1),
        angular_speed: q(1, 1),
        angular_acceleration: q(1, 1),
        angular_jerk: q(1, 1),
    }
}

#[test]
fn quintic_line_state_sampling_is_exact() {
    let candidate = trajectory(10, 10);
    let state = candidate
        .sample(&q(5, 1), limits())
        .expect("midpoint state");
    assert_eq!(state.position.x, q(5, 1));
    assert_eq!(state.velocity_x, q(15, 8));
    assert_eq!(state.acceleration_x, q(0, 1));
    assert_eq!(state.jerk_x, q(-3, 10));
    assert_eq!(state.angular_velocity, q(0, 1));
    assert_eq!(state.angular_acceleration, q(0, 1));
    assert_eq!(state.angular_jerk, q(0, 1));
}

#[test]
fn verifier_certifies_a_continuous_quintic_line_profile() {
    let candidate = trajectory(10, 10);
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    let result = verify_trajectory(
        &candidate,
        &motion_limits(2, 1, 1),
        VerificationConfig { max_depth: 20 },
        limits(),
        &mut budget,
    );
    let VerifyOutcome::Certified { bounds, .. } = result else {
        panic!("constant-heading trajectory should certify")
    };
    assert_eq!(bounds[0].angular_speed_squared, q(0, 1));
    assert_eq!(bounds[0].angular_acceleration_squared, q(0, 1));
    assert_eq!(bounds[0].angular_jerk_squared, q(0, 1));
}

#[test]
fn verifier_returns_exact_speed_violation_witness() {
    let candidate = trajectory(10, 10);
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    let result = verify_trajectory(
        &candidate,
        &motion_limits(1, 10, 10),
        VerificationConfig { max_depth: 20 },
        limits(),
        &mut budget,
    );
    assert!(matches!(
        result,
        VerifyOutcome::Rejected {
            reason: VerifyFailure::LimitViolation {
                quantity: tempo::KinematicQuantity::LinearSpeed,
                ..
            }
        }
    ));
}

#[test]
fn verifier_certifies_signed_axis_limits_and_returns_exact_violation_witness() {
    let candidate = trajectory(10, 10);
    let zero = q(0, 1);
    let boundaries = BoundaryConditions {
        start: BoundaryState {
            velocity_x: zero.clone(),
            velocity_y: zero.clone(),
            acceleration_x: zero.clone(),
            acceleration_y: zero.clone(),
        },
        end: BoundaryState {
            velocity_x: zero.clone(),
            velocity_y: zero.clone(),
            acceleration_x: zero.clone(),
            acceleration_y: zero,
        },
    };
    let axis_limits = AxisLimits {
        velocity_x: signed(0, 2),
        velocity_y: signed(0, 0),
        acceleration_x: signed(-1, 1),
        acceleration_y: signed(0, 0),
        jerk_x: signed(-1, 1),
        jerk_y: signed(0, 0),
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    let result = verify_trajectory_with_axis_limits(
        &candidate,
        &motion_limits(2, 1, 1),
        &axis_limits,
        &boundaries,
        VerificationConfig { max_depth: 20 },
        limits(),
        &mut budget,
    );
    assert!(
        matches!(result, VerifyOutcome::Certified { .. }),
        "{result:?}"
    );

    let too_slow = AxisLimits {
        velocity_x: signed(0, 1),
        velocity_y: signed(0, 0),
        acceleration_x: signed(-1, 1),
        acceleration_y: signed(0, 0),
        jerk_x: signed(-1, 1),
        jerk_y: signed(0, 0),
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    let result = verify_trajectory_with_axis_limits(
        &candidate,
        &motion_limits(2, 1, 1),
        &too_slow,
        &boundaries,
        VerificationConfig { max_depth: 20 },
        limits(),
        &mut budget,
    );
    assert!(matches!(
        result,
        VerifyOutcome::Rejected {
            reason: VerifyFailure::AxisLimitViolation {
                axis: CoordinateAxis::X,
                quantity: AxisQuantity::Velocity,
                at,
                value,
                ..
            }
        } if at == q(1, 2) && value == q(15, 8)
    ));
}

#[test]
fn differential_drive_wheel_rates_match_forward_reverse_and_spin_references() {
    let drive = DifferentialDrive::new(q(1, 2), q(1, 10)).expect("positive geometry");
    let angular_zero = DerivativeTriplet {
        value: q(0, 1),
        derivative: q(0, 1),
        second_derivative: q(0, 1),
    };
    let forward = DerivativeTriplet {
        value: q(2, 1),
        derivative: q(1, 1),
        second_derivative: q(3, 1),
    };
    let forward_wheels = drive
        .wheel_kinematics(&forward, &angular_zero, limits())
        .expect("forward wheel state");
    assert_eq!(forward_wheels.left.value, q(20, 1));
    assert_eq!(forward_wheels.right.value, q(20, 1));
    assert_eq!(forward_wheels.left.derivative, q(10, 1));
    assert_eq!(forward_wheels.right.second_derivative, q(30, 1));

    let reverse = DerivativeTriplet {
        value: q(-2, 1),
        derivative: q(-1, 1),
        second_derivative: q(-3, 1),
    };
    let reverse_wheels = drive
        .wheel_kinematics(&reverse, &angular_zero, limits())
        .expect("reverse wheel state");
    assert_eq!(reverse_wheels.left.value, q(-20, 1));
    assert_eq!(reverse_wheels.right.value, q(-20, 1));

    let spin = DerivativeTriplet {
        value: q(4, 1),
        derivative: q(2, 1),
        second_derivative: q(6, 1),
    };
    let stopped_axle = DerivativeTriplet {
        value: q(0, 1),
        derivative: q(0, 1),
        second_derivative: q(0, 1),
    };
    let spin_wheels = drive
        .wheel_kinematics(&stopped_axle, &spin, limits())
        .expect("spin wheel state");
    assert_eq!(spin_wheels.left.value, q(-10, 1));
    assert_eq!(spin_wheels.right.value, q(10, 1));
    assert_eq!(spin_wheels.left.derivative, q(-5, 1));
    assert_eq!(spin_wheels.right.second_derivative, q(15, 1));
}

#[test]
fn affine_heading_samples_and_continuously_verifies_angular_limits() {
    let heading_start = Direction2::new(q(1, 1), q(0, 1)).expect("start heading");
    let heading_end = Direction2::new(q(0, 1), q(1, 1)).expect("end heading");
    let candidate = Trajectory::new_with_heading_laws(
        path(10),
        heading_start,
        vec![HeadingLaw {
            start: Direction2::new(q(1, 1), q(0, 1)).expect("start heading law"),
            end: heading_end,
        }],
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![TranslationPhase {
            segment: 0,
            progress: smoothstep(),
            duration_ticks: q(10, 1),
        }],
    );
    let midpoint = candidate
        .sample(&q(5, 1), limits())
        .expect("midpoint state");
    assert_eq!(midpoint.heading.x, q(1, 2));
    assert_eq!(midpoint.heading.y, q(1, 2));
    assert_eq!(midpoint.angular_velocity, q(3, 8));
    assert_eq!(midpoint.angular_acceleration, q(0, 1));
    assert_eq!(midpoint.angular_jerk, q(-1059, 6400));
    let quarter = candidate.sample(&q(5, 2), limits()).expect("quarter state");
    assert!(!quarter.angular_acceleration.is_zero());

    let mut limits_ok = motion_limits(2, 1, 1);
    limits_ok.angular_speed = q(1, 2);
    limits_ok.angular_acceleration = q(20, 1);
    limits_ok.angular_jerk = q(100, 1);
    let mut budget = WorkBudget::new(0, 200_000, 0, 0);
    let verified = verify_trajectory(
        &candidate,
        &limits_ok,
        VerificationConfig { max_depth: 24 },
        limits(),
        &mut budget,
    );
    let certified = match verified {
        VerifyOutcome::Certified { trajectory, .. } => trajectory,
        other => panic!("expected a certified affine-heading profile, got {other:?}"),
    };
    let export = export_trajectory(
        &certified,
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
    let ExportOutcome::Certified(approximation) = export else {
        panic!("expected a certified affine-heading export, got {export:?}");
    };
    assert!(approximation.global_angle_error <= q(1, 100));

    limits_ok.angular_speed = q(1, 4);
    let mut budget = WorkBudget::new(0, 200_000, 0, 0);
    let rejected = verify_trajectory(
        &candidate,
        &limits_ok,
        VerificationConfig { max_depth: 24 },
        limits(),
        &mut budget,
    );
    assert!(matches!(
        rejected,
        VerifyOutcome::Rejected {
            reason: VerifyFailure::LimitViolation {
                quantity: tempo::KinematicQuantity::AngularSpeed,
                at,
                ..
            }
        } if at == q(1, 2)
    ));
}

#[test]
fn heading_law_that_crosses_zero_is_rejected() {
    let candidate = Trajectory::new_with_heading_laws(
        path(10),
        Direction2::new(q(1, 1), q(0, 1)).expect("reference heading"),
        vec![HeadingLaw {
            start: Direction2::new(q(1, 1), q(0, 1)).expect("start heading"),
            end: Direction2::new(q(-1, 1), q(0, 1)).expect("opposite end heading"),
        }],
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![TranslationPhase {
            segment: 0,
            progress: smoothstep(),
            duration_ticks: q(10, 1),
        }],
    );
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    let result = verify_trajectory(
        &candidate,
        &motion_limits(2, 1, 1),
        VerificationConfig { max_depth: 20 },
        limits(),
        &mut budget,
    );
    assert!(matches!(
        result,
        VerifyOutcome::Rejected {
            reason: VerifyFailure::Structural(tempo::TrajectoryError::InvalidHeadingLaw)
        }
    ));
}

#[test]
fn angular_acceleration_discontinuity_rejects_affine_heading_join() {
    let path = Path::new(
        vec![
            Segment::Line([Point2::new(q(0, 1), q(0, 1)), Point2::new(q(1, 1), q(0, 1))]),
            Segment::Line([Point2::new(q(1, 1), q(0, 1)), Point2::new(q(2, 1), q(0, 1))]),
        ],
        limits(),
    )
    .expect("two connected lines");
    let zero = q(0, 1);
    let rate = q(1, 4);
    let left_progress = quintic_hermite_progress(&zero, &zero, &rate, &zero, limits())
        .expect("left phase progress");
    let right_progress = quintic_hermite_progress(&rate, &zero, &zero, &zero, limits())
        .expect("right phase progress");
    let candidate = Trajectory::new_with_heading_laws(
        path,
        Direction2::new(q(1, 1), q(-1, 1)).expect("reference heading"),
        vec![
            HeadingLaw {
                start: Direction2::new(q(1, 1), q(-1, 1)).expect("left start heading"),
                end: Direction2::new(q(1, 1), q(0, 1)).expect("join heading"),
            },
            HeadingLaw {
                start: Direction2::new(q(1, 1), q(0, 1)).expect("join heading"),
                end: Direction2::new(q(2, 1), q(1, 1)).expect("right end heading"),
            },
        ],
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![
            TranslationPhase {
                segment: 0,
                progress: left_progress,
                duration_ticks: q(1, 1),
            },
            TranslationPhase {
                segment: 1,
                progress: right_progress,
                duration_ticks: q(1, 1),
            },
        ],
    );
    let left_join = candidate
        .sample_with_side(&q(1, 1), BoundarySide::Left, limits())
        .expect("left join state");
    let right_join = candidate
        .sample_with_side(&q(1, 1), BoundarySide::Right, limits())
        .expect("right join state");
    assert_eq!(left_join.angular_velocity, q(1, 4));
    assert_eq!(right_join.angular_velocity, q(1, 4));
    assert_eq!(left_join.angular_acceleration, q(0, 1));
    assert_eq!(right_join.angular_acceleration, q(-1, 8));

    let mut motion = motion_limits(2, 1, 1);
    motion.linear_acceleration = q(1000, 1);
    motion.linear_jerk = q(10_000, 1);
    motion.angular_speed = q(10, 1);
    motion.angular_acceleration = q(10, 1);
    motion.angular_jerk = q(100, 1);
    let mut budget = WorkBudget::new(0, 300_000, 0, 0);
    let result = verify_trajectory(
        &candidate,
        &motion,
        VerificationConfig { max_depth: 24 },
        NumericLimits::spec_default(),
        &mut budget,
    );
    assert!(
        matches!(
            result,
            VerifyOutcome::Rejected {
                reason: VerifyFailure::Structural(tempo::TrajectoryError::DiscontinuousJoin)
            }
        ),
        "unexpected verifier result: {result:?}"
    );
}
