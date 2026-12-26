use num_bigint::BigInt;
use tempo::{
    BernsteinPolynomial, DifferentialDrive, DifferentialDriveVerifyFailure,
    DifferentialDriveVerifyOutcome, Direction2, DriveDirection, MotionLimits, NumericLimits, Path,
    Point2, Rational, Segment, SignedLimit, TickScale, Trajectory, TranslationPhase,
    VerificationConfig, WheelLimits, WorkBudget,
    verify_differential_drive_trajectory_with_phase_directions,
    verify_differential_drive_trajectory_with_phase_directions_and_longitudinal_limits,
};

fn limits() -> NumericLimits {
    NumericLimits::spec_default()
}

fn q(numerator: i64, denominator: i64) -> Rational {
    Rational::new(BigInt::from(numerator), BigInt::from(denominator), limits())
        .expect("valid rational fixture")
}

fn stopped_progress() -> BernsteinPolynomial {
    BernsteinPolynomial::new(vec![q(0, 1), q(0, 1), q(0, 1), q(1, 1), q(1, 1), q(1, 1)])
}

fn candidate() -> Trajectory {
    let path = Path::new(
        vec![
            Segment::Line([Point2::new(q(0, 1), q(0, 1)), Point2::new(q(1, 1), q(0, 1))]),
            Segment::Line([Point2::new(q(1, 1), q(0, 1)), Point2::new(q(0, 1), q(0, 1))]),
        ],
        limits(),
    )
    .expect("valid path");
    Trajectory::new(
        path,
        Direction2::new(q(1, 1), q(0, 1)).expect("heading"),
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("tick scale"),
        vec![
            TranslationPhase {
                segment: 0,
                progress: stopped_progress(),
                duration_ticks: q(10, 1),
            },
            TranslationPhase {
                segment: 1,
                progress: stopped_progress(),
                duration_ticks: q(10, 1),
            },
        ],
    )
}

fn verify(directions: &[DriveDirection]) -> tempo::DifferentialDriveVerifyOutcome {
    let motion_limits = MotionLimits {
        linear_speed: q(10, 1),
        linear_acceleration: q(10, 1),
        linear_jerk: q(10, 1),
        angular_speed: q(10, 1),
        angular_acceleration: q(10, 1),
        angular_jerk: q(10, 1),
    };
    let drive = DifferentialDrive::new(q(1, 1), q(1, 1)).expect("drive geometry");
    let wheel_limits = WheelLimits {
        left_speed: q(100, 1),
        right_speed: q(100, 1),
        left_acceleration: q(100, 1),
        right_acceleration: q(100, 1),
        left_jerk: q(100, 1),
        right_jerk: q(100, 1),
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    verify_differential_drive_trajectory_with_phase_directions(
        &candidate(),
        &motion_limits,
        &drive,
        directions,
        &wheel_limits,
        VerificationConfig { max_depth: 20 },
        limits(),
        &mut budget,
    )
}

#[test]
fn differential_drive_certifies_explicit_forward_then_reverse_phases() {
    let outcome = verify(&[DriveDirection::Forward, DriveDirection::Reverse]);
    let DifferentialDriveVerifyOutcome::Certified { trajectory, .. } = outcome else {
        panic!("opposite stopped phase directions should certify")
    };
    let tempo::CertificationModel::DifferentialDrive(model) = trajectory.certification_model()
    else {
        panic!("differential drive certification should be attached")
    };
    assert_eq!(
        model.phase_directions,
        vec![DriveDirection::Forward, DriveDirection::Reverse]
    );
}

#[test]
fn differential_drive_rejects_a_direction_count_mismatch() {
    assert!(matches!(
        verify(&[DriveDirection::Forward]),
        DifferentialDriveVerifyOutcome::Rejected {
            reason: DifferentialDriveVerifyFailure::DirectionCount {
                expected: 2,
                actual: 1,
            }
        }
    ));
}

#[test]
fn differential_drive_proves_signed_longitudinal_intervals() {
    let motion_limits = MotionLimits {
        linear_speed: q(10, 1),
        linear_acceleration: q(10, 1),
        linear_jerk: q(10, 1),
        angular_speed: q(10, 1),
        angular_acceleration: q(10, 1),
        angular_jerk: q(10, 1),
    };
    let drive = DifferentialDrive::new(q(1, 1), q(1, 1)).expect("drive geometry");
    let wheel_limits = WheelLimits {
        left_speed: q(100, 1),
        right_speed: q(100, 1),
        left_acceleration: q(100, 1),
        right_acceleration: q(100, 1),
        left_jerk: q(100, 1),
        right_jerk: q(100, 1),
    };
    let axle_limits = tempo::LongitudinalLimits {
        velocity: SignedLimit::new(q(0, 1), q(1, 1), limits()).expect("velocity interval"),
        acceleration: SignedLimit::new(q(-10, 1), q(10, 1), limits())
            .expect("acceleration interval"),
        jerk: SignedLimit::new(q(-10, 1), q(10, 1), limits()).expect("jerk interval"),
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    assert!(matches!(
        verify_differential_drive_trajectory_with_phase_directions_and_longitudinal_limits(
            &candidate(),
            &motion_limits,
            &drive,
            &[DriveDirection::Forward, DriveDirection::Reverse],
            &wheel_limits,
            Some(&axle_limits),
            VerificationConfig { max_depth: 20 },
            limits(),
            &mut budget,
        ),
        DifferentialDriveVerifyOutcome::Rejected {
            reason: DifferentialDriveVerifyFailure::LongitudinalLimitExceeded {
                quantity: tempo::AxisQuantity::Velocity,
                ..
            }
        }
    ));
}
