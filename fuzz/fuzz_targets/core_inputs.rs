#![no_main]

use libfuzzer_sys::fuzz_target;
use num_bigint::BigInt;
use tempo::{
    Direction2, ExportConfig, ExportIdentity, FrameId, LengthUnit, MotionLimits, NumericLimits,
    Path, Point2, Rational, Segment, TickScale, Trajectory, TranslationPhase,
    VerificationConfig, VerifyOutcome, WorkBudget, check_pose_approximation, export_trajectory,
    verify_trajectory,
};

fn rational(value: i64, limits: NumericLimits) -> Option<Rational> {
    Rational::new(BigInt::from(value), BigInt::from(1), limits).ok()
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 12 {
        return;
    }
    let limits = NumericLimits::spec_default();
    let read = |offset: usize| i64::from(i8::from_ne_bytes([data[offset]]));
    let Some(x) = rational(read(0), limits) else { return };
    let Some(y) = rational(read(1), limits) else { return };
    let Some(dx) = rational(read(2), limits) else { return };
    let Some(dy) = rational(read(3), limits) else { return };
    let Some(sum) = x.checked_add(&y, limits).ok() else { return };
    let _ = sum.checked_mul(&dx, limits);
    let _ = sum.checked_sub(&dy, limits);

    let start = Point2::new(x, y);
    let end = Point2::new(dx.clone(), dy.clone());
    let Ok(path) = Path::new(vec![Segment::Line([start, end])], limits) else {
        return;
    };
    let Ok(heading) = Direction2::new(dx, dy) else {
        return;
    };
    let duration = u64::from(data[4] % 16) + 1;
    let Ok(tick_scale) = TickScale::new(BigInt::from(1), BigInt::from(1), limits) else {
        return;
    };
    let Ok(zero) = Rational::zero(limits) else {
        return;
    };
    let Ok(one) = Rational::one(limits) else {
        return;
    };
    let progress = tempo::BernsteinPolynomial::new(vec![
        zero.clone(),
        zero.clone(),
        zero,
        one.clone(),
        one.clone(),
        one.clone(),
    ]);
    let Ok(duration_ticks) = Rational::from_integer(BigInt::from(duration), limits) else {
        return;
    };
    let candidate = Trajectory::new(
        path,
        heading,
        tick_scale,
        vec![TranslationPhase {
            segment: 0,
            progress,
            duration_ticks,
        }],
    );
    let Some(limit_1024) = rational(1024, limits) else {
        return;
    };
    let Some(limit_4096) = rational(4096, limits) else {
        return;
    };
    let motion = MotionLimits {
        linear_speed: limit_1024.clone(),
        linear_acceleration: limit_1024.clone(),
        linear_jerk: limit_4096.clone(),
        angular_speed: limit_1024.clone(),
        angular_acceleration: limit_1024,
        angular_jerk: limit_4096,
    };
    let mut budget = WorkBudget::new(50_000, 50_000, 100, 100);
    let VerifyOutcome::Certified { trajectory, .. } = verify_trajectory(
        &candidate,
        &motion,
        VerificationConfig { max_depth: 8 },
        limits,
        &mut budget,
    ) else {
        return;
    };
    let Ok(frame) = FrameId::new(String::from("fuzz-frame")) else {
        return;
    };
    let identity = ExportIdentity {
        frame,
        length_unit: LengthUnit::Meter,
    };
    let config = ExportConfig {
        max_position_error: one.clone(),
        max_angle_error: one,
        max_pieces: 16,
        chart_resolution: 8,
        max_depth: 6,
    };
    if let tempo::ExportOutcome::Certified(approximation) =
        export_trajectory(&trajectory, &identity, &config, limits, &mut budget)
    {
        assert!(matches!(
            check_pose_approximation(
            &trajectory,
            &approximation,
            &identity,
            &config,
            limits,
            &mut WorkBudget::new(50_000, 50_000, 100, 100),
            ),
            tempo::ExportCheckOutcome::Certified
        ));
        let mut tampered = *approximation;
        if let Some(piece) = tampered.pieces.first_mut() {
            piece.time_end = piece.time_start.clone();
            assert!(!matches!(
                check_pose_approximation(
                    &trajectory,
                    &tampered,
                    &identity,
                    &config,
                    limits,
                    &mut WorkBudget::new(50_000, 50_000, 100, 100),
                ),
                tempo::ExportCheckOutcome::Certified
            ));
        }
    }
});
