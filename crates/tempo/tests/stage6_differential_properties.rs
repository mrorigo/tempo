use num_bigint::BigInt;
use tempo::{
    BernsteinPolynomial, DerivativeTriplet, DifferentialDrive, DifferentialDriveVerifyOutcome,
    Direction2, DriveDirection, MotionLimits, NumericLimits, Path, Point2, Rational, Segment,
    TickScale, Trajectory, TranslationPhase, VerificationConfig, WheelLimits, WorkBudget,
    verify_differential_drive_trajectory,
};

fn q(numerator: i64, denominator: i64) -> Rational {
    Rational::new(
        BigInt::from(numerator),
        BigInt::from(denominator),
        NumericLimits::spec_default(),
    )
    .expect("bounded property rational")
}

#[test]
fn varied_straight_drive_profiles_match_exact_wheel_derivatives() {
    let limits = NumericLimits::spec_default();
    let zero = q(0, 1);
    let one = q(1, 1);
    let motion_limits = MotionLimits {
        linear_speed: q(1_000, 1),
        linear_acceleration: q(1_000, 1),
        linear_jerk: q(10_000, 1),
        angular_speed: q(1_000, 1),
        angular_acceleration: q(1_000, 1),
        angular_jerk: q(10_000, 1),
    };
    let wheel_limits = WheelLimits {
        left_speed: q(10_000, 1),
        right_speed: q(10_000, 1),
        left_acceleration: q(10_000, 1),
        right_acceleration: q(10_000, 1),
        left_jerk: q(100_000, 1),
        right_jerk: q(100_000, 1),
    };

    for case in 0..96_i64 {
        let length = 1 + (case * 37 % 31);
        let duration = 8 + (case * 11 % 19);
        let radius = q(1 + case % 7, 3);
        let track_width = q(1 + case % 9, 2);
        let drive = DifferentialDrive::new(track_width, radius.clone()).expect("positive drive");
        let path = Path::new(
            vec![Segment::Line([
                Point2::new(zero.clone(), zero.clone()),
                Point2::new(q(length, 1), zero.clone()),
            ])],
            limits,
        )
        .expect("nonconstant line");
        let candidate = Trajectory::new(
            path,
            Direction2::new(one.clone(), zero.clone()).expect("forward heading"),
            TickScale::new(BigInt::from(1), BigInt::from(1), limits).expect("tick scale"),
            vec![TranslationPhase {
                segment: 0,
                progress: BernsteinPolynomial::new(vec![
                    zero.clone(),
                    zero.clone(),
                    zero.clone(),
                    one.clone(),
                    one.clone(),
                    one.clone(),
                ]),
                duration_ticks: q(duration, 1),
            }],
        );
        let certified = match verify_differential_drive_trajectory(
            &candidate,
            &motion_limits,
            &drive,
            DriveDirection::Forward,
            &wheel_limits,
            VerificationConfig { max_depth: 12 },
            limits,
            &mut WorkBudget::new(0, 100_000, 0, 0),
        ) {
            DifferentialDriveVerifyOutcome::Certified { trajectory, .. } => trajectory,
            other => panic!("case {case} should certify: {other:?}"),
        };

        for numerator in 0..=4_i64 {
            let at_ticks = q(duration * numerator, 4);
            let state = certified
                .trajectory()
                .sample(&at_ticks, limits)
                .expect("sample stays in the trajectory domain");
            let longitudinal = DerivativeTriplet {
                value: state.velocity_x.clone(),
                derivative: state.acceleration_x.clone(),
                second_derivative: state.jerk_x.clone(),
            };
            let angular = DerivativeTriplet {
                value: state.angular_velocity,
                derivative: state.angular_acceleration,
                second_derivative: state.angular_jerk,
            };
            let wheels = drive
                .wheel_kinematics(&longitudinal, &angular, limits)
                .expect("wheel derivatives fit numeric limits");
            assert_eq!(wheels.left, wheels.right, "case {case}, t={at_ticks:?}");
            assert_eq!(
                wheels.left.value,
                state
                    .velocity_x
                    .checked_div(&radius, limits)
                    .expect("bounded wheel speed"),
                "case {case}, t={at_ticks:?}"
            );
            assert_eq!(
                wheels.left.derivative,
                state
                    .acceleration_x
                    .checked_div(&radius, limits)
                    .expect("bounded wheel acceleration"),
                "case {case}, t={at_ticks:?}"
            );
            assert_eq!(
                wheels.left.second_derivative,
                state
                    .jerk_x
                    .checked_div(&radius, limits)
                    .expect("bounded wheel jerk"),
                "case {case}, t={at_ticks:?}"
            );
        }
    }
}
