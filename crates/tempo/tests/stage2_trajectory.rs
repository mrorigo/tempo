use num_bigint::BigInt;
use tempo::{
    AxisLimits, AxisQuantity, BoundaryConditions, BoundaryState, CoordinateAxis, Direction2,
    MotionLimits, NumericLimits, Path, Point2, Rational, Segment, SignedLimit, TickScale,
    Trajectory, TranslationPhase, VerificationConfig, VerifyFailure, VerifyOutcome, WorkBudget,
    verify_trajectory, verify_trajectory_with_axis_limits,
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
