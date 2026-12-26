// Rust guideline compliant 2026-12-26
use alloc::{boxed::Box, vec::Vec};

use num_bigint::BigInt;
use num_traits::Signed;

use crate::{
    BernsteinPolynomial, BudgetKind, CertifiedTrajectory, Direction2, NumericLimits, Point2,
    Polynomial, Rational, Trajectory, WorkBudget,
};

/// Finite position, angular, chart-grid, and subdivision settings for export.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExportConfig {
    /// Maximum Euclidean position error at each exported time.
    pub max_position_error: Rational,
    /// Maximum angular error in radians for constant heading.
    pub max_angle_error: Rational,
    /// Maximum number of emitted cubic pieces.
    pub max_pieces: usize,
    /// Number of rational chart subdivisions per half-turn.
    pub chart_resolution: u32,
    /// Maximum error-subdivision depth per source phase.
    pub max_depth: u32,
}

/// Rational rotation-chart representation for an exported piece.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExportRotation {
    /// Quarter-turn chart index in `[0, 3]`.
    pub quadrant: u8,
    /// Constant rational chart coordinate in `[-1, 1]`.
    pub z: Rational,
}

/// A same-time cubic translation and constant rational rotation approximation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExportPiece {
    /// Inclusive local start time in ticks.
    pub time_start: Rational,
    /// Inclusive local end time in ticks.
    pub time_end: Rational,
    /// Exact cubic Bézier translation controls.
    pub translation: [Point2; 4],
    /// Rational unit rotation chart value.
    pub rotation: ExportRotation,
    /// Certified same-time Euclidean position error upper bound.
    pub position_error_bound: Rational,
    /// Certified angular error upper bound in radians.
    pub angle_error_bound: Rational,
}

/// Complete approximation covering one certified source trajectory.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PoseApproximation {
    /// Immutable exact source trajectory.
    pub source: Trajectory,
    /// Complete ordered export pieces over the source time domain.
    pub pieces: Vec<ExportPiece>,
    /// Maximum certified position error across all pieces.
    pub global_position_error: Rational,
    /// Maximum certified angular error across all pieces.
    pub global_angle_error: Rational,
}

/// Certified export outcome.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ExportOutcome {
    /// A complete same-time approximation passed all configured error bounds.
    Certified(Box<PoseApproximation>),
    /// The finite approximation policy could not meet a requested bound.
    Uncertified(ExportFailure),
    /// A finite shared work budget was exhausted.
    BudgetExhausted {
        /// Completed operation counts by category.
        work: [u64; 4],
    },
}

/// Export failure reason.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ExportFailure {
    /// The exporter supports only a constant rational heading per trajectory.
    UnsupportedHeadingLaw,
    /// The exporter does not yet include in-place rotation intervals.
    UnsupportedRotationPhase,
    /// No rational chart grid point met the requested angle error.
    AngularTolerance,
    /// Position tolerance remained unresolved at the depth limit.
    PositionTolerance,
    /// The maximum piece count would be exceeded.
    PieceLimit,
    /// Numeric or structural arithmetic failed.
    Numeric(crate::ScalarError),
}

/// Independent validation result for a caller-supplied pose approximation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ExportCheckOutcome {
    /// Full time coverage, continuity, source identity, and error proofs passed.
    Certified,
    /// An exact structural or error-bound mismatch was found.
    Rejected(ExportCheckFailure),
    /// Numeric or work limits prevented complete checking.
    Undetermined,
}

/// Exact mismatch found by the interchange checker.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum ExportCheckFailure {
    /// Approximation is bound to a different source trajectory.
    SourceMismatch,
    /// The checker does not support a variable source heading.
    UnsupportedHeadingLaw,
    /// The checker does not yet include in-place rotation intervals.
    UnsupportedRotationPhase,
    /// Piece times do not cover the source domain contiguously.
    TimeCoverage,
    /// Piece endpoint position or rotation is discontinuous.
    BoundaryDiscontinuity,
    /// A piece's same-time position error exceeds its declared/configured bound.
    PositionError { piece: usize },
    /// A piece's angular error exceeds its declared/configured bound.
    AngularError { piece: usize },
}

/// Builds a certified piecewise cubic/chart approximation for a trajectory.
///
/// The supported source has a constant rational direction heading. Translation
/// approximation error is proved on every time cell from exact Bernstein error
/// coefficients; angle error is proved by rational dot/cross inequalities.
pub fn export_trajectory(
    source: &CertifiedTrajectory,
    config: &ExportConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> ExportOutcome {
    match export_inner(source.trajectory(), config, limits, budget) {
        Ok(approximation) => ExportOutcome::Certified(Box::new(approximation)),
        Err(ExportError::Uncertified(reason)) => ExportOutcome::Uncertified(reason),
        Err(ExportError::Budget) => ExportOutcome::BudgetExhausted {
            work: budget.usage(),
        },
    }
}

/// Rechecks a supplied approximation against its exact certified source.
///
/// This checker reconstructs each source time polynomial, verifies complete
/// ordered time coverage and shared endpoints, recomputes the cubic position
/// error enclosure, and repeats the rational chart dot/cross proof.
pub fn check_pose_approximation(
    source: &CertifiedTrajectory,
    approximation: &PoseApproximation,
    config: &ExportConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> ExportCheckOutcome {
    match check_export_inner(source.trajectory(), approximation, config, limits, budget) {
        Ok(()) => ExportCheckOutcome::Certified,
        Err(CheckError::Rejected(reason)) => ExportCheckOutcome::Rejected(reason),
        Err(CheckError::Undetermined) => ExportCheckOutcome::Undetermined,
    }
}

enum CheckError {
    Rejected(ExportCheckFailure),
    Undetermined,
}

fn check_export_inner(
    source: &Trajectory,
    approximation: &PoseApproximation,
    config: &ExportConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(), CheckError> {
    if source.has_rotations() {
        return Err(CheckError::Rejected(
            ExportCheckFailure::UnsupportedRotationPhase,
        ));
    }
    if !source.has_constant_heading() {
        return Err(CheckError::Rejected(
            ExportCheckFailure::UnsupportedHeadingLaw,
        ));
    }
    if approximation.source != *source {
        return Err(CheckError::Rejected(ExportCheckFailure::SourceMismatch));
    }
    if approximation.pieces.is_empty() || approximation.pieces.len() > config.max_pieces {
        return Err(CheckError::Rejected(ExportCheckFailure::TimeCoverage));
    }
    let zero = Rational::zero(limits).map_err(|_| CheckError::Undetermined)?;
    let total = source
        .duration_ticks(limits)
        .map_err(|_| CheckError::Undetermined)?;
    if approximation.pieces[0].time_start != zero
        || approximation.pieces.last().map(|piece| &piece.time_end) != Some(&total)
    {
        return Err(CheckError::Rejected(ExportCheckFailure::TimeCoverage));
    }
    let mut maximum_position_error = zero.clone();
    let mut maximum_angle_error = zero.clone();
    for (index, piece) in approximation.pieces.iter().enumerate() {
        budget
            .charge(BudgetKind::Subdivision)
            .map_err(|_| CheckError::Undetermined)?;
        if piece.time_start >= piece.time_end
            || (index > 0 && approximation.pieces[index - 1].time_end != piece.time_start)
        {
            return Err(CheckError::Rejected(ExportCheckFailure::TimeCoverage));
        }
        if index > 0 {
            let previous = &approximation.pieces[index - 1];
            if previous.translation[3] != piece.translation[0]
                || previous.rotation != piece.rotation
            {
                return Err(CheckError::Rejected(
                    ExportCheckFailure::BoundaryDiscontinuity,
                ));
            }
        }
        if piece.rotation.quadrant > 3
            || piece.rotation.z
                < Rational::new(BigInt::from(-1), BigInt::from(1), limits)
                    .map_err(|_| CheckError::Undetermined)?
            || piece.rotation.z > Rational::one(limits).map_err(|_| CheckError::Undetermined)?
        {
            return Err(CheckError::Rejected(ExportCheckFailure::AngularError {
                piece: index,
            }));
        }
        let (source_x, source_y, local_start, local_end) =
            source_cell_polynomials(source, piece, limits).map_err(|_| CheckError::Undetermined)?;
        let cubic_x = BernsteinPolynomial::new(
            piece
                .translation
                .iter()
                .map(|point| point.x.clone())
                .collect(),
        )
        .to_power(limits)
        .map_err(|_| CheckError::Undetermined)?;
        let cubic_y = BernsteinPolynomial::new(
            piece
                .translation
                .iter()
                .map(|point| point.y.clone())
                .collect(),
        )
        .to_power(limits)
        .map_err(|_| CheckError::Undetermined)?;
        let source_x = source_x
            .restrict(&local_start, &local_end, limits)
            .map_err(|_| CheckError::Undetermined)?;
        let source_y = source_y
            .restrict(&local_start, &local_end, limits)
            .map_err(|_| CheckError::Undetermined)?;
        if source_x
            .evaluate(&zero, limits)
            .map_err(|_| CheckError::Undetermined)?
            != piece.translation[0].x
            || source_y
                .evaluate(&zero, limits)
                .map_err(|_| CheckError::Undetermined)?
                != piece.translation[0].y
            || source_x
                .evaluate(
                    &Rational::one(limits).map_err(|_| CheckError::Undetermined)?,
                    limits,
                )
                .map_err(|_| CheckError::Undetermined)?
                != piece.translation[3].x
            || source_y
                .evaluate(
                    &Rational::one(limits).map_err(|_| CheckError::Undetermined)?,
                    limits,
                )
                .map_err(|_| CheckError::Undetermined)?
                != piece.translation[3].y
        {
            return Err(CheckError::Rejected(
                ExportCheckFailure::BoundaryDiscontinuity,
            ));
        }
        let error_x = source_x
            .checked_sub(&cubic_x, limits)
            .map_err(|_| CheckError::Undetermined)?;
        let error_y = source_y
            .checked_sub(&cubic_y, limits)
            .map_err(|_| CheckError::Undetermined)?;
        let position_error = max_abs_bernstein(&error_x, limits)
            .map_err(|_| CheckError::Undetermined)?
            .checked_add(
                &max_abs_bernstein(&error_y, limits).map_err(|_| CheckError::Undetermined)?,
                limits,
            )
            .map_err(|_| CheckError::Undetermined)?;
        if position_error > piece.position_error_bound
            || position_error > config.max_position_error
            || piece.position_error_bound > config.max_position_error
        {
            return Err(CheckError::Rejected(ExportCheckFailure::PositionError {
                piece: index,
            }));
        }
        let (rotation_x, rotation_y) =
            rotation_vector(&piece.rotation, limits).map_err(|_| CheckError::Undetermined)?;
        let dot = source
            .heading()
            .x
            .checked_mul(&rotation_x, limits)
            .and_then(|value| {
                value.checked_add(
                    &source.heading().y.checked_mul(&rotation_y, limits)?,
                    limits,
                )
            })
            .map_err(|_| CheckError::Undetermined)?;
        let cross = source
            .heading()
            .x
            .checked_mul(&rotation_y, limits)
            .and_then(|value| {
                value.checked_sub(
                    &source.heading().y.checked_mul(&rotation_x, limits)?,
                    limits,
                )
            })
            .and_then(|value| value.checked_abs(limits))
            .map_err(|_| CheckError::Undetermined)?;
        if !dot.numerator().is_positive() {
            return Err(CheckError::Rejected(ExportCheckFailure::AngularError {
                piece: index,
            }));
        }
        let angle_error = cross
            .checked_div(&dot, limits)
            .map_err(|_| CheckError::Undetermined)?;
        if angle_error > piece.angle_error_bound
            || angle_error > config.max_angle_error
            || piece.angle_error_bound > config.max_angle_error
        {
            return Err(CheckError::Rejected(ExportCheckFailure::AngularError {
                piece: index,
            }));
        }
        maximum_position_error = maximum_position_error.max(piece.position_error_bound.clone());
        maximum_angle_error = maximum_angle_error.max(piece.angle_error_bound.clone());
    }
    if approximation.global_position_error != maximum_position_error
        || approximation.global_angle_error != maximum_angle_error
    {
        return Err(CheckError::Rejected(ExportCheckFailure::PositionError {
            piece: approximation.pieces.len() - 1,
        }));
    }
    Ok(())
}

fn source_cell_polynomials(
    source: &Trajectory,
    piece: &ExportPiece,
    limits: NumericLimits,
) -> Result<(Polynomial, Polynomial, Rational, Rational), crate::TrajectoryError> {
    let mut phase_start = Rational::zero(limits)?;
    let zero = Rational::zero(limits)?;
    let one = Rational::one(limits)?;
    for scheduled in export_schedule(source) {
        let duration = scheduled.duration_ticks();
        let phase_end = phase_start.checked_add(duration, limits)?;
        if piece.time_start >= phase_start && piece.time_end <= phase_end {
            match scheduled {
                ExportPhase::Translation(phase) => {
                    let local_start = piece
                        .time_start
                        .checked_sub(&phase_start, limits)?
                        .checked_div(duration, limits)?;
                    let local_end = piece
                        .time_end
                        .checked_sub(&phase_start, limits)?
                        .checked_div(duration, limits)?;
                    let segment = source
                        .path()
                        .segments()
                        .get(phase.segment)
                        .ok_or(crate::TrajectoryError::InvalidProgress)?;
                    let controls = segment.controls();
                    let path_x = BernsteinPolynomial::new(
                        controls.iter().map(|point| point.x.clone()).collect(),
                    )
                    .to_power(limits)?;
                    let path_y = BernsteinPolynomial::new(
                        controls.iter().map(|point| point.y.clone()).collect(),
                    )
                    .to_power(limits)?;
                    let progress = phase.progress.to_power(limits)?;
                    return Ok((
                        path_x.compose(&progress, limits)?,
                        path_y.compose(&progress, limits)?,
                        local_start,
                        local_end,
                    ));
                }
                ExportPhase::Hold(_) => {
                    let state = source.sample(&phase_start, limits)?;
                    return Ok((
                        Polynomial::new(alloc::vec![state.position.x]),
                        Polynomial::new(alloc::vec![state.position.y]),
                        zero,
                        one,
                    ));
                }
            }
        }
        phase_start = phase_end;
    }
    Err(crate::TrajectoryError::TimeOutOfRange)
}

enum ExportPhase<'a> {
    Translation(&'a crate::TranslationPhase),
    Hold(&'a crate::HoldPhase),
}

impl ExportPhase<'_> {
    fn duration_ticks(&self) -> &Rational {
        match self {
            Self::Translation(phase) => &phase.duration_ticks,
            Self::Hold(hold) => &hold.duration_ticks,
        }
    }
}

fn export_schedule(source: &Trajectory) -> Vec<ExportPhase<'_>> {
    let mut schedule = Vec::with_capacity(source.phases().len() + source.holds().len());
    schedule.extend(
        source
            .holds()
            .iter()
            .filter(|hold| hold.after_segment.is_none())
            .map(ExportPhase::Hold),
    );
    for (index, phase) in source.phases().iter().enumerate() {
        schedule.push(ExportPhase::Translation(phase));
        schedule.extend(
            source
                .holds()
                .iter()
                .filter(|hold| hold.after_segment == Some(index))
                .map(ExportPhase::Hold),
        );
    }
    schedule
}

fn rotation_vector(
    rotation: &ExportRotation,
    limits: NumericLimits,
) -> Result<(Rational, Rational), crate::ScalarError> {
    let one = Rational::one(limits)?;
    let z_squared = rotation.z.checked_mul(&rotation.z, limits)?;
    let denominator = one.checked_add(&z_squared, limits)?;
    let cosine = one
        .checked_sub(&z_squared, limits)?
        .checked_div(&denominator, limits)?;
    let sine = rotation
        .z
        .checked_mul(&Rational::from_integer(BigInt::from(2), limits)?, limits)?
        .checked_div(&denominator, limits)?;
    match rotation.quadrant {
        0 => Ok((cosine, sine)),
        1 => Ok((sine.checked_neg(limits)?, cosine)),
        2 => Ok((cosine.checked_neg(limits)?, sine.checked_neg(limits)?)),
        3 => Ok((sine, cosine.checked_neg(limits)?)),
        _ => Err(crate::ScalarError::InvalidNumericLimits),
    }
}

enum ExportError {
    Uncertified(ExportFailure),
    Budget,
}

fn export_inner(
    source: &Trajectory,
    config: &ExportConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<PoseApproximation, ExportError> {
    if source.has_rotations() {
        return Err(ExportError::Uncertified(
            ExportFailure::UnsupportedRotationPhase,
        ));
    }
    if !source.has_constant_heading() {
        return Err(ExportError::Uncertified(
            ExportFailure::UnsupportedHeadingLaw,
        ));
    }
    if config.max_pieces == 0 || config.chart_resolution == 0 {
        return Err(ExportError::Uncertified(ExportFailure::PieceLimit));
    }
    if config.max_position_error < Rational::zero(limits).map_err(numeric_error)?
        || config.max_angle_error < Rational::zero(limits).map_err(numeric_error)?
    {
        return Err(ExportError::Uncertified(ExportFailure::AngularTolerance));
    }
    let (rotation, angle_error) = choose_rotation(
        source.heading(),
        &config.max_angle_error,
        config.chart_resolution,
        limits,
        budget,
    )?;
    let mut pieces = Vec::new();
    let mut phase_start = Rational::zero(limits).map_err(numeric_error)?;
    for scheduled in export_schedule(source) {
        match scheduled {
            ExportPhase::Translation(phase) => {
                let progress = phase.progress.to_power(limits).map_err(|error| {
                    ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
                })?;
                let segment = source
                    .path()
                    .segments()
                    .get(phase.segment)
                    .ok_or(ExportError::Uncertified(ExportFailure::PositionTolerance))?;
                let controls = segment.controls();
                let path_x = BernsteinPolynomial::new(
                    controls.iter().map(|point| point.x.clone()).collect(),
                )
                .to_power(limits)
                .map_err(|error| {
                    ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
                })?;
                let path_y = BernsteinPolynomial::new(
                    controls.iter().map(|point| point.y.clone()).collect(),
                )
                .to_power(limits)
                .map_err(|error| {
                    ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
                })?;
                let x = path_x.compose(&progress, limits).map_err(|error| {
                    ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
                })?;
                let y = path_y.compose(&progress, limits).map_err(|error| {
                    ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
                })?;
                export_cell(
                    &x,
                    &y,
                    &phase_start,
                    &phase.duration_ticks,
                    &rotation,
                    &angle_error,
                    &config.max_position_error,
                    0,
                    config,
                    limits,
                    budget,
                    &mut pieces,
                )?;
                phase_start = phase_start
                    .checked_add(&phase.duration_ticks, limits)
                    .map_err(numeric_error)?;
            }
            ExportPhase::Hold(hold) => {
                let state = source
                    .sample(&phase_start, limits)
                    .map_err(|_| ExportError::Uncertified(ExportFailure::PositionTolerance))?;
                let x = Polynomial::new(alloc::vec![state.position.x]);
                let y = Polynomial::new(alloc::vec![state.position.y]);
                export_cell(
                    &x,
                    &y,
                    &phase_start,
                    &hold.duration_ticks,
                    &rotation,
                    &angle_error,
                    &config.max_position_error,
                    0,
                    config,
                    limits,
                    budget,
                    &mut pieces,
                )?;
                phase_start = phase_start
                    .checked_add(&hold.duration_ticks, limits)
                    .map_err(numeric_error)?;
            }
        }
    }
    let global_position_error = pieces
        .iter()
        .map(|piece| piece.position_error_bound.clone())
        .max()
        .ok_or(ExportError::Uncertified(ExportFailure::PieceLimit))?;
    Ok(PoseApproximation {
        source: source.clone(),
        pieces,
        global_position_error,
        global_angle_error: angle_error,
    })
}

#[allow(clippy::too_many_arguments)]
fn export_cell(
    x: &Polynomial,
    y: &Polynomial,
    phase_start: &Rational,
    phase_duration: &Rational,
    rotation: &ExportRotation,
    angle_error: &Rational,
    max_position_error: &Rational,
    depth: u32,
    config: &ExportConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
    pieces: &mut Vec<ExportPiece>,
) -> Result<(), ExportError> {
    budget
        .charge(BudgetKind::Subdivision)
        .map_err(|_| ExportError::Budget)?;
    let zero = Rational::zero(limits).map_err(numeric_error)?;
    let one = Rational::one(limits).map_err(numeric_error)?;
    let restricted_x = x
        .restrict(&zero, &one, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let restricted_y = y
        .restrict(&zero, &one, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let derivative_x = restricted_x
        .derivative(limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let derivative_y = restricted_y
        .derivative(limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let three = Rational::from_integer(BigInt::from(3), limits).map_err(numeric_error)?;
    let x0 = restricted_x
        .evaluate(&zero, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let x1 = restricted_x
        .evaluate(&one, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let y0 = restricted_y
        .evaluate(&zero, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let y1 = restricted_y
        .evaluate(&one, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let controls = [
        Point2::new(x0.clone(), y0.clone()),
        Point2::new(
            x0.checked_add(
                &derivative_x
                    .evaluate(&zero, limits)
                    .map_err(|error| {
                        ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
                    })?
                    .checked_div(&three, limits)
                    .map_err(numeric_error)?,
                limits,
            )
            .map_err(numeric_error)?,
            y0.checked_add(
                &derivative_y
                    .evaluate(&zero, limits)
                    .map_err(|error| {
                        ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
                    })?
                    .checked_div(&three, limits)
                    .map_err(numeric_error)?,
                limits,
            )
            .map_err(numeric_error)?,
        ),
        Point2::new(
            x1.checked_sub(
                &derivative_x
                    .evaluate(&one, limits)
                    .map_err(|error| {
                        ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
                    })?
                    .checked_div(&three, limits)
                    .map_err(numeric_error)?,
                limits,
            )
            .map_err(numeric_error)?,
            y1.checked_sub(
                &derivative_y
                    .evaluate(&one, limits)
                    .map_err(|error| {
                        ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
                    })?
                    .checked_div(&three, limits)
                    .map_err(numeric_error)?,
                limits,
            )
            .map_err(numeric_error)?,
        ),
        Point2::new(x1, y1),
    ];
    let cubic_x = BernsteinPolynomial::new(controls.iter().map(|point| point.x.clone()).collect())
        .to_power(limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let cubic_y = BernsteinPolynomial::new(controls.iter().map(|point| point.y.clone()).collect())
        .to_power(limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let error_x = restricted_x
        .checked_sub(&cubic_x, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let error_y = restricted_y
        .checked_sub(&cubic_y, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let bound_x = max_abs_bernstein(&error_x, limits)?;
    let bound_y = max_abs_bernstein(&error_y, limits)?;
    let position_error = bound_x
        .checked_add(&bound_y, limits)
        .map_err(numeric_error)?;
    if position_error <= *max_position_error {
        if pieces.len() >= config.max_pieces {
            return Err(ExportError::Uncertified(ExportFailure::PieceLimit));
        }
        pieces.push(ExportPiece {
            time_start: phase_start.clone(),
            time_end: phase_start
                .checked_add(phase_duration, limits)
                .map_err(numeric_error)?,
            translation: controls,
            rotation: rotation.clone(),
            position_error_bound: position_error,
            angle_error_bound: angle_error.clone(),
        });
        return Ok(());
    }
    if depth >= config.max_depth {
        return Err(ExportError::Uncertified(ExportFailure::PositionTolerance));
    }
    let midpoint =
        Rational::new(BigInt::from(1), BigInt::from(2), limits).map_err(numeric_error)?;
    let (left_x, right_x) = x
        .restrict(&zero, &midpoint, limits)
        .and_then(|left| Ok((left, x.restrict(&midpoint, &one, limits)?)))
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let (left_y, right_y) = y
        .restrict(&zero, &midpoint, limits)
        .and_then(|left| Ok((left, y.restrict(&midpoint, &one, limits)?)))
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let half_duration = phase_duration
        .checked_div(
            &Rational::from_integer(BigInt::from(2), limits).map_err(numeric_error)?,
            limits,
        )
        .map_err(numeric_error)?;
    let left_start = phase_start.clone();
    let right_start = phase_start
        .checked_add(&half_duration, limits)
        .map_err(numeric_error)?;
    export_cell(
        &left_x,
        &left_y,
        &left_start,
        &half_duration,
        rotation,
        angle_error,
        max_position_error,
        depth + 1,
        config,
        limits,
        budget,
        pieces,
    )?;
    export_cell(
        &right_x,
        &right_y,
        &right_start,
        &half_duration,
        rotation,
        angle_error,
        max_position_error,
        depth + 1,
        config,
        limits,
        budget,
        pieces,
    )
}

fn max_abs_bernstein(
    polynomial: &Polynomial,
    limits: NumericLimits,
) -> Result<Rational, ExportError> {
    let degree = polynomial.degree().unwrap_or(0).max(3);
    let bernstein = polynomial
        .to_bernstein(degree, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    bernstein.controls().iter().try_fold(
        Rational::zero(limits).map_err(numeric_error)?,
        |maximum, coefficient| {
            Ok(maximum.max(coefficient.checked_abs(limits).map_err(numeric_error)?))
        },
    )
}

fn choose_rotation(
    heading: &Direction2,
    max_angle_error: &Rational,
    resolution: u32,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(ExportRotation, Rational), ExportError> {
    let one = Rational::one(limits).map_err(numeric_error)?;
    let mut best: Option<(ExportRotation, Rational, Rational)> = None;
    let resolution = i64::from(resolution);
    for quadrant in 0..4_u8 {
        for numerator in -resolution..=resolution {
            budget
                .charge(BudgetKind::Candidate)
                .map_err(|_| ExportError::Budget)?;
            let z = Rational::new(BigInt::from(numerator), BigInt::from(resolution), limits)
                .map_err(numeric_error)?;
            let z_squared = z.checked_mul(&z, limits).map_err(numeric_error)?;
            let denominator = one.checked_add(&z_squared, limits).map_err(numeric_error)?;
            let cosine = one
                .checked_sub(&z_squared, limits)
                .map_err(numeric_error)?
                .checked_div(&denominator, limits)
                .map_err(numeric_error)?;
            let sine = z
                .checked_mul(
                    &Rational::from_integer(BigInt::from(2), limits).map_err(numeric_error)?,
                    limits,
                )
                .map_err(numeric_error)?
                .checked_div(&denominator, limits)
                .map_err(numeric_error)?;
            let (x, y) = match quadrant {
                0 => (cosine, sine),
                1 => (sine.checked_neg(limits).map_err(numeric_error)?, cosine),
                2 => (
                    cosine.checked_neg(limits).map_err(numeric_error)?,
                    sine.checked_neg(limits).map_err(numeric_error)?,
                ),
                _ => (sine, cosine.checked_neg(limits).map_err(numeric_error)?),
            };
            let dot = heading
                .x
                .checked_mul(&x, limits)
                .map_err(numeric_error)?
                .checked_add(
                    &heading.y.checked_mul(&y, limits).map_err(numeric_error)?,
                    limits,
                )
                .map_err(numeric_error)?;
            if !dot.numerator().is_positive() {
                continue;
            }
            let cross = heading
                .x
                .checked_mul(&y, limits)
                .map_err(numeric_error)?
                .checked_sub(
                    &heading.y.checked_mul(&x, limits).map_err(numeric_error)?,
                    limits,
                )
                .map_err(numeric_error)?
                .checked_abs(limits)
                .map_err(numeric_error)?;
            if cross
                > max_angle_error
                    .checked_mul(&dot, limits)
                    .map_err(numeric_error)?
            {
                continue;
            }
            if best.as_ref().is_none_or(|(_, best_dot, _)| dot > *best_dot) {
                best = Some((ExportRotation { quadrant, z }, dot, cross));
            }
        }
    }
    let (rotation, dot, cross) =
        best.ok_or(ExportError::Uncertified(ExportFailure::AngularTolerance))?;
    let error = cross.checked_div(&dot, limits).map_err(numeric_error)?;
    Ok((rotation, error))
}

fn numeric_error(error: crate::ScalarError) -> ExportError {
    ExportError::Uncertified(ExportFailure::Numeric(error))
}

trait PolyScalarError {
    fn into_scalar(self) -> crate::ScalarError;
}

impl PolyScalarError for crate::PolyError {
    fn into_scalar(self) -> crate::ScalarError {
        match self {
            crate::PolyError::Scalar(error) => error,
            _ => crate::ScalarError::IntermediateLimitExceeded,
        }
    }
}
