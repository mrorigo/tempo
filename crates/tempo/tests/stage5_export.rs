use num_bigint::BigInt;
use tempo::{
    BernsteinPolynomial, BoundaryConditions, BoundaryState, CanonicalNodePose, Direction2,
    EdgeTemplate, ExportCheckFailure, ExportCheckOutcome, ExportConfig, ExportFailure,
    ExportIdentity, ExportOutcome, ExportRotation, FrameId, LengthUnit, MotionLimits,
    NumericLimits, Path, Point2, ProfileId, Rational, Segment, TemplateError, TickScale,
    Trajectory, TranslationPhase, VerificationConfig, VerifyOutcome, WorkBudget,
    check_pose_approximation, export_trajectory, verify_trajectory,
    verify_trajectory_with_boundaries,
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

fn certified_linear_nonrest_line() -> tempo::CertifiedTrajectory {
    let path = Path::new(
        vec![Segment::Line([
            Point2::new(q(0, 1), q(0, 1)),
            Point2::new(q(2, 1), q(0, 1)),
        ])],
        limits(),
    )
    .expect("valid line path");
    let direction = Direction2::new(q(3, 1), q(4, 1)).expect("heading");
    let candidate = Trajectory::new(
        path,
        direction,
        TickScale::new(BigInt::from(1), BigInt::from(1), limits()).expect("scale"),
        vec![TranslationPhase {
            segment: 0,
            progress: BernsteinPolynomial::new(vec![q(0, 1), q(1, 1)]),
            duration_ticks: q(2, 1),
        }],
    );
    let state = BoundaryState {
        velocity_x: q(1, 1),
        velocity_y: q(0, 1),
        acceleration_x: q(0, 1),
        acceleration_y: q(0, 1),
    };
    let boundaries = BoundaryConditions {
        start: state.clone(),
        end: state,
    };
    let motion_limits = MotionLimits {
        linear_speed: q(2, 1),
        linear_acceleration: q(2, 1),
        linear_jerk: q(2, 1),
        angular_speed: q(2, 1),
        angular_acceleration: q(2, 1),
        angular_jerk: q(2, 1),
    };
    match verify_trajectory_with_boundaries(
        &candidate,
        &motion_limits,
        &boundaries,
        VerificationConfig { max_depth: 16 },
        limits(),
        &mut WorkBudget::new(0, 100_000, 0, 0),
    ) {
        VerifyOutcome::Certified { trajectory, .. } => *trajectory,
        other => panic!("expected a certified non-rest reference: {other:?}"),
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
    let result = export_trajectory(&source, &export_identity(), &config, limits(), &mut budget);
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
            &export_identity(),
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
        check_pose_approximation(
            &source,
            &tampered,
            &export_identity(),
            &config,
            limits(),
            &mut check_budget,
        ),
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
    let result = export_trajectory(&source, &export_identity(), &config, limits(), &mut budget);
    assert!(matches!(result, ExportOutcome::Certified(_)));
}

#[test]
fn e01_zero_error_does_not_accept_non_cubic_quintic_time_law() {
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
        export_trajectory(&source, &export_identity(), &config, limits(), &mut budget),
        ExportOutcome::Uncertified(_)
    ));
}

#[test]
fn export_rejects_unbounded_recursive_configuration() {
    let source = certified_heading(1, 0);
    let config = ExportConfig {
        max_position_error: q(1, 100),
        max_angle_error: q(0, 1),
        max_pieces: 1,
        chart_resolution: 8,
        max_depth: 65,
    };
    assert_eq!(
        export_trajectory(
            &source,
            &export_identity(),
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 100),
        ),
        ExportOutcome::Uncertified(ExportFailure::InvalidConfig)
    );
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
        export_trajectory(&source, &export_identity(), &config, limits(), &mut budget)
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
        export_identity(),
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
    assert_eq!(edge.identity(), &export_identity());
    assert_eq!(
        EdgeTemplate::new(
            ProfileId::new(String::from("warehouse-robot")).expect("profile id"),
            export_identity(),
            from,
            to,
            1,
            source,
            *approximation,
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 0),
        )
        .expect_err("committed duration must match the source domain"),
        TemplateError::DurationMismatch
    );
}

#[test]
fn e02_exact_linear_reference_has_zero_position_and_rational_chart_error() {
    let source = certified_linear_nonrest_line();
    let config = ExportConfig {
        max_position_error: q(0, 1),
        max_angle_error: q(0, 1),
        max_pieces: 1,
        chart_resolution: 2,
        max_depth: 0,
    };
    let ExportOutcome::Certified(approximation) = export_trajectory(
        &source,
        &export_identity(),
        &config,
        limits(),
        &mut WorkBudget::new(0, 100_000, 0, 100),
    ) else {
        panic!("expected exact linear export");
    };
    assert_eq!(approximation.global_position_error, q(0, 1));
    assert_eq!(approximation.global_angle_error, q(0, 1));
    assert_eq!(approximation.pieces[0].rotation.quadrant, 0);
    assert_eq!(approximation.pieces[0].rotation.z0, q(1, 2));
    assert_eq!(approximation.pieces[0].rotation.z1, q(1, 2));
    assert_eq!(approximation.pieces[0].translation[1].x, q(2, 3));
    assert_eq!(approximation.pieces[0].translation[2].x, q(4, 3));
    let from = CanonicalNodePose {
        position: approximation.pieces[0].translation[0].clone(),
        rotation: approximation.pieces[0].rotation.clone(),
    };
    let to = CanonicalNodePose {
        position: approximation.pieces[0].translation[3].clone(),
        rotation: approximation.pieces[0].rotation.clone(),
    };
    assert_eq!(
        EdgeTemplate::new(
            ProfileId::new(String::from("warehouse-robot")).expect("profile"),
            export_identity(),
            from,
            to,
            2,
            source,
            *approximation,
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 0),
        )
        .expect_err("non-rest references cannot become scheduler edges"),
        TemplateError::NonRestMotion
    );
}

#[test]
fn e03_irrational_exact_angle_is_not_fabricated() {
    let source = certified_heading(1, 1);
    let config = ExportConfig {
        max_position_error: q(1, 10),
        max_angle_error: q(0, 1),
        max_pieces: 16,
        chart_resolution: 256,
        max_depth: 8,
    };
    assert!(matches!(
        export_trajectory(
            &source,
            &export_identity(),
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 100_000)
        ),
        ExportOutcome::Uncertified(_)
    ));
}

#[test]
fn e04_angle_error_uses_a_conservative_cross_dot_ratio() {
    let source = certified_heading(1, 1);
    let config = ExportConfig {
        max_position_error: q(1, 10),
        max_angle_error: q(1, 7),
        max_pieces: 16,
        chart_resolution: 5,
        max_depth: 8,
    };
    let ExportOutcome::Certified(approximation) = export_trajectory(
        &source,
        &export_identity(),
        &config,
        limits(),
        &mut WorkBudget::new(0, 100_000, 0, 100),
    ) else {
        panic!("expected the exact 3/5, 4/5 chart orientation");
    };
    let mut forced_orientation = approximation.as_ref().clone();
    for piece in &mut forced_orientation.pieces {
        piece.rotation = ExportRotation {
            quadrant: 0,
            z0: q(1, 2),
            z1: q(1, 2),
        };
        piece.angle_error_bound = q(1, 7);
    }
    forced_orientation.global_angle_error = q(1, 7);
    assert_eq!(
        check_pose_approximation(
            &source,
            &forced_orientation,
            &export_identity(),
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 0),
        ),
        ExportCheckOutcome::Certified
    );
    let mut tight_config = config.clone();
    tight_config.max_angle_error = q(1, 100);
    assert_eq!(
        check_pose_approximation(
            &source,
            &forced_orientation,
            &export_identity(),
            &tight_config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 0),
        ),
        ExportCheckOutcome::Rejected(ExportCheckFailure::AngularError { piece: 0 })
    );
    assert!(matches!(
        export_trajectory(
            &source,
            &export_identity(),
            &tight_config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 100),
        ),
        ExportOutcome::Uncertified(_)
    ));
}

#[test]
fn e05_checker_accepts_equivalent_shared_chart() {
    let source = certified_heading(1, 0);
    let config = ExportConfig {
        max_position_error: q(1, 100),
        max_angle_error: q(0, 1),
        max_pieces: 256,
        chart_resolution: 8,
        max_depth: 12,
    };
    let ExportOutcome::Certified(approximation) = export_trajectory(
        &source,
        &export_identity(),
        &config,
        limits(),
        &mut WorkBudget::new(0, 100_000, 0, 1000),
    ) else {
        panic!("expected constant heading export");
    };
    assert!(approximation.pieces.len() > 1);

    let mut equivalent = approximation.as_ref().clone();
    equivalent.pieces[0].rotation = ExportRotation {
        quadrant: 1,
        z0: q(-1, 1),
        z1: q(-1, 1),
    };
    assert_eq!(
        check_pose_approximation(
            &source,
            &equivalent,
            &export_identity(),
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 0),
        ),
        ExportCheckOutcome::Certified
    );
    let wrong_identity = ExportIdentity {
        frame: FrameId::new(String::from("different-frame")).expect("frame"),
        length_unit: LengthUnit::Meter,
    };
    assert_eq!(
        check_pose_approximation(
            &source,
            &equivalent,
            &wrong_identity,
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 0),
        ),
        ExportCheckOutcome::Rejected(ExportCheckFailure::IdentityMismatch)
    );
    let alternate_limits = MotionLimits {
        linear_speed: q(3, 1),
        linear_acceleration: q(2, 1),
        linear_jerk: q(10, 1),
        angular_speed: q(2, 1),
        angular_acceleration: q(2, 1),
        angular_jerk: q(2, 1),
    };
    let VerifyOutcome::Certified {
        trajectory: alternate_source,
        ..
    } = verify_trajectory(
        source.trajectory(),
        &alternate_limits,
        VerificationConfig { max_depth: 20 },
        limits(),
        &mut WorkBudget::new(0, 100_000, 0, 0),
    )
    else {
        panic!("expected alternate certified model");
    };
    assert_eq!(
        check_pose_approximation(
            &alternate_source,
            &equivalent,
            &export_identity(),
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 0),
        ),
        ExportCheckOutcome::Rejected(ExportCheckFailure::SourceMismatch)
    );

    equivalent.pieces[0].rotation = ExportRotation {
        quadrant: 0,
        z0: q(1, 1),
        z1: q(1, 1),
    };
    assert!(matches!(
        check_pose_approximation(
            &source,
            &equivalent,
            &export_identity(),
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 0),
        ),
        ExportCheckOutcome::Rejected(ExportCheckFailure::AngularError { piece: 0 })
    ));
}

#[test]
fn e06_checker_rejects_missing_export_interval() {
    let source = certified_heading(1, 0);
    let config = ExportConfig {
        max_position_error: q(1, 100),
        max_angle_error: q(0, 1),
        max_pieces: 256,
        chart_resolution: 8,
        max_depth: 12,
    };
    let ExportOutcome::Certified(approximation) = export_trajectory(
        &source,
        &export_identity(),
        &config,
        limits(),
        &mut WorkBudget::new(0, 100_000, 0, 1000),
    ) else {
        panic!("expected export");
    };
    let mut tampered = approximation.as_ref().clone();
    tampered.pieces.remove(1);
    assert_eq!(
        check_pose_approximation(
            &source,
            &tampered,
            &export_identity(),
            &config,
            limits(),
            &mut WorkBudget::new(0, 100_000, 0, 0),
        ),
        ExportCheckOutcome::Rejected(ExportCheckFailure::TimeCoverage)
    );
}
