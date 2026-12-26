use std::time::Instant;

use num_bigint::BigInt;
use tempo::{
    Direction2, DurationRequest, GenerateRequest, MotionLimits, NumericLimits, Path, Point2,
    Rational, Segment, TickScale, VerificationConfig, WorkBudget, parameterize,
};

fn q(numerator: i64, denominator: i64) -> Rational {
    Rational::new(
        BigInt::from(numerator),
        BigInt::from(denominator),
        NumericLimits::spec_default(),
    )
    .expect("benchmark rational")
}

fn main() {
    let numeric_limits = NumericLimits::spec_default();
    let path = Path::new(
        vec![Segment::Line([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(10, 1), q(0, 1)),
        ])],
        numeric_limits,
    )
    .expect("benchmark path");
    let request = GenerateRequest {
        path,
        heading: Direction2::new(q(1, 1), q(0, 1)).expect("benchmark heading"),
        tick_scale: TickScale::new(BigInt::from(1), BigInt::from(1), numeric_limits)
            .expect("benchmark tick scale"),
        limits: MotionLimits {
            linear_speed: q(2, 1),
            linear_acceleration: q(1, 1),
            linear_jerk: q(1, 1),
            angular_speed: q(2, 1),
            angular_acceleration: q(2, 1),
            angular_jerk: q(2, 1),
        },
        duration: DurationRequest::ExactTicks { ticks: 10 },
        verification: VerificationConfig { max_depth: 20 },
        numeric_limits,
    };
    let iterations = 1_000_u64;
    let started = Instant::now();
    for _ in 0..iterations {
        let mut budget = WorkBudget::new(0, 100_000, 0, 8);
        let outcome = parameterize(&request, &mut budget);
        assert!(matches!(
            outcome,
            tempo::GenerationOutcome::Certified { .. }
        ));
    }
    let elapsed = started.elapsed();
    println!(
        "case=straight_line iterations={iterations} elapsed_ns={} mean_ns={}",
        elapsed.as_nanos(),
        elapsed.as_nanos() / u128::from(iterations)
    );
}
