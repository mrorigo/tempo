use num_bigint::BigInt;
use tempo::{
    CanonicalNodePose, Direction2, EdgeTemplate, ExportCheckOutcome, ExportConfig, ExportOutcome,
    MotionLimits, NumericLimits, Path, Point2, ProfileId, Rational, Segment, TickScale, Trajectory,
    TranslationPhase, VerificationConfig, VerifyOutcome, WorkBudget, check_pose_approximation,
    export_trajectory, verify_trajectory,
};

fn limits() -> NumericLimits {
    NumericLimits::spec_default()
}

fn q(numerator: i64, denominator: i64) -> Rational {
    Rational::new(BigInt::from(numerator), BigInt::from(denominator), limits())
        .expect("valid rational fixture")
}

fn certified_heading(x: i64, y: i64) -> tempo::CertifiedTrajectory {
    let path = Path::new(
        vec![Segment::Line([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(1, 1), q(0, 1)),
        ])],
        limits(),
    )
    .expect("valid line path");
    let candidate = Trajectory::new(
        path,
        Direction2::new(q(x, 1), q(y, 1)).expect("heading"),
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("scale"),
        vec![TranslationPhase {
            segment: 0,
            progress: tempo::BernsteinPolynomial::new(vec![
                q(0, 1),
                q(0, 1),
                q(0, 1),
                q(1, 1),
                q(1, 1),
                q(1, 1),
            ]),
            duration_ticks: q(2, 1),
        }],
    );
    let motion_limits = MotionLimits {
        linear_speed: q(2, 1),
        linear_acceleration: q(2, 1),
        linear_jerk: q(10, 1),
        angular_speed: q(2, 1),
        angular_acceleration: q(2, 1),
        angular_jerk: q(2, 1),
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    match verify_trajectory(
        &candidate,
        &motion_limits,
        VerificationConfig { max_depth: 20 },
        limits(),
        &mut budget,
    ) {
        VerifyOutcome::Certified { trajectory, .. } => *trajectory,
        other => panic!("source should certify: {other:?}"),
    }
}

#[test]
fn exporter_covers_time_with_proven_cubic_position_error() {
    let source = certified_heading(1, 0);
    let config = ExportConfig {
        max_position_error: q(1, 100),
        max_angle_error: q(0, 1),
        max_pieces: 256,
        chart_resolution: 8,
        max_depth: 12,
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 1000);
    let result = export_trajectory(&source, &config, limits(), &mut budget);
    let ExportOutcome::Certified(approximation) = result else {
        panic!("expected a certified approximation: {result:?}");
    };
    assert!(approximation.global_position_error <= q(1, 100));
    assert_eq!(approximation.global_angle_error, q(0, 1));
    assert_eq!(
        approximation.pieces.first().expect("piece").time_start,
        q(0, 1)
    );
    assert_eq!(
        approximation.pieces.last().expect("piece").time_end,
        q(2, 1)
    );
    for pair in approximation.pieces.windows(2) {
        assert_eq!(pair[0].time_end, pair[1].time_start);
        assert_eq!(pair[0].translation[3], pair[1].translation[0]);
        assert_eq!(pair[0].rotation, pair[1].rotation);
    }
    let mut check_budget = WorkBudget::new(0, 100_000, 0, 0);
    assert_eq!(
        check_pose_approximation(
            &source,
            &approximation,
            &config,
            limits(),
            &mut check_budget
        ),
        ExportCheckOutcome::Certified
    );

    let mut tampered = approximation.clone();
    tampered.pieces[0].position_error_bound = q(0, 1);
    let mut check_budget = WorkBudget::new(0, 100_000, 0, 0);
    assert!(matches!(
        check_pose_approximation(&source, &tampered, &config, limits(), &mut check_budget),
        ExportCheckOutcome::Rejected(_)
    ));
}

#[test]
fn chart_search_proves_irrational_heading_with_finite_rational_grid() {
    let source = certified_heading(1, 1);
    let config = ExportConfig {
        max_position_error: q(1, 10),
        max_angle_error: q(1, 100),
        max_pieces: 256,
        chart_resolution: 256,
        max_depth: 8,
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 10_000);
    let result = export_trajectory(&source, &config, limits(), &mut budget);
    assert!(matches!(result, ExportOutcome::Certified(_)));
}

#[test]
fn zero_error_does_not_accept_non_cubic_quintic_time_law() {
    let source = certified_heading(1, 0);
    let config = ExportConfig {
        max_position_error: q(0, 1),
        max_angle_error: q(0, 1),
        max_pieces: 128,
        chart_resolution: 8,
        max_depth: 8,
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 1000);
    assert!(matches!(
        export_trajectory(&source, &config, limits(), &mut budget),
        ExportOutcome::Uncertified(_)
    ));
}

#[test]
fn edge_template_binds_integer_duration_and_exact_node_endpoints() {
    let source = certified_heading(1, 0);
    let config = ExportConfig {
        max_position_error: q(1, 100),
        max_angle_error: q(0, 1),
        max_pieces: 256,
        chart_resolution: 8,
        max_depth: 12,
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 1000);
    let ExportOutcome::Certified(approximation) =
        export_trajectory(&source, &config, limits(), &mut budget)
    else {
        panic!("expected a certified approximation");
    };
    let first = approximation.pieces.first().expect("first export piece");
    let last = approximation.pieces.last().expect("last export piece");
    let from = CanonicalNodePose {
        position: first.translation[0].clone(),
        rotation: first.rotation.clone(),
    };
    let to = CanonicalNodePose {
        position: last.translation[3].clone(),
        rotation: last.rotation.clone(),
    };
    let mut budget = WorkBudget::new(0, 100_000, 0, 0);
    let edge = EdgeTemplate::new(
        ProfileId::new(String::from("warehouse-robot")).expect("profile id"),
        from.clone(),
        to.clone(),
        2,
        source.clone(),
        *approximation.clone(),
        &config,
        limits(),
        &mut budget,
    )
    .expect("valid edge template");
    assert_eq!(edge.duration_ticks(), 2);
    assert_eq!(edge.from_pose(), &from);
    assert_eq!(edge.to_pose(), &to);
}
