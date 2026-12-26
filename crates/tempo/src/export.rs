// Rust guideline compliant 2026-12-26
use alloc::{boxed::Box, vec::Vec};

use num_bigint::BigInt;
use num_traits::Signed;

use crate::{
    BernsteinPolynomial, BudgetKind, CertifiedTrajectory, Direction2, FrameId, LengthUnit,
    NumericLimits, Point2, Polynomial, Rational, Trajectory, WorkBudget,
};

/// Finite position, angular, chart-grid, and subdivision settings for export.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExportConfig {
    /// Maximum Euclidean position error at each exported time.
    pub max_position_error: Rational,
    /// Maximum angular error in radians across every source phase.
    pub max_angle_error: Rational,
    /// Maximum number of emitted cubic pieces.
    pub max_pieces: usize,
    /// Number of rational chart subdivisions per half-turn.
    pub chart_resolution: u32,
    /// Maximum error-subdivision depth per source phase.
    pub max_depth: u32,
}

/// Rational rotation-chart law for an exported piece.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExportRotation {
    /// Quarter-turn chart index in `[0, 3]`.
    pub quadrant: u8,
    /// Rational chart coordinate at the piece's start.
    pub z0: Rational,
    /// Rational chart coordinate at the piece's end.
    pub z1: Rational,
}

impl ExportRotation {
    /// Returns the exact rational unit direction at this chart's start.
    ///
    /// # Errors
    ///
    /// Returns a scalar error when chart evaluation exceeds `limits` or the
    /// quadrant is invalid.
    pub fn start_direction(
        &self,
        limits: NumericLimits,
    ) -> Result<(Rational, Rational), crate::ScalarError> {
        rotation_vector_at(self, &self.z0, limits)
    }

    /// Returns the exact rational unit direction at this chart's end.
    ///
    /// # Errors
    ///
    /// Returns a scalar error when chart evaluation exceeds `limits` or the
    /// quadrant is invalid.
    pub fn end_direction(
        &self,
        limits: NumericLimits,
    ) -> Result<(Rational, Rational), crate::ScalarError> {
        rotation_vector_at(self, &self.z1, limits)
    }
}

/// Coordinate identity supplied by the validated request that owns an export.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExportIdentity {
    /// Stable caller-defined right-handed Cartesian frame.
    pub frame: FrameId,
    /// Unit used by every source and exported position coordinate.
    pub length_unit: LengthUnit,
}

/// A same-time cubic translation and rational rotation-chart approximation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ExportPiece {
    /// Inclusive local start time in ticks.
    pub time_start: Rational,
    /// Inclusive local end time in ticks.
    pub time_end: Rational,
    /// Exact cubic Bézier translation controls.
    pub translation: [Point2; 4],
    /// Rational unit rotation chart with a linear parameter over this piece.
    pub rotation: ExportRotation,
    /// Certified same-time Euclidean position error upper bound.
    pub position_error_bound: Rational,
    /// Certified angular error upper bound in radians.
    pub angle_error_bound: Rational,
}

/// Complete approximation covering one certified source trajectory.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PoseApproximation {
    /// Immutable exact source trajectory and the model used to certify it.
    pub source: CertifiedTrajectory,
    /// Frame and length unit from the validated source request.
    pub identity: ExportIdentity,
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
    /// Export settings exceed the finite supported resource bounds.
    InvalidConfig,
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
    /// Export settings exceed the finite supported resource bounds.
    InvalidConfig,
    /// Approximation is bound to a different source trajectory.
    SourceMismatch,
    /// Approximation frame or coordinate unit differs from the checked request.
    IdentityMismatch,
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
/// Translation and heading laws are approximated over the same time cells.
/// Their errors are proved from exact polynomial Bernstein coefficients and
/// rational dot/cross inequalities.
pub fn export_trajectory(
    source: &CertifiedTrajectory,
    identity: &ExportIdentity,
    config: &ExportConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> ExportOutcome {
    match export_inner(source, identity, config, limits, budget) {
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
    identity: &ExportIdentity,
    config: &ExportConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> ExportCheckOutcome {
    match check_export_inner(source, approximation, identity, config, limits, budget) {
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
    source: &CertifiedTrajectory,
    approximation: &PoseApproximation,
    identity: &ExportIdentity,
    config: &ExportConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(), CheckError> {
    if !valid_export_config(config) {
        return Err(CheckError::Rejected(ExportCheckFailure::InvalidConfig));
    }
    let trajectory = source.trajectory();
    if approximation.source != *source {
        return Err(CheckError::Rejected(ExportCheckFailure::SourceMismatch));
    }
    if approximation.identity != *identity {
        return Err(CheckError::Rejected(ExportCheckFailure::IdentityMismatch));
    }
    if approximation.pieces.is_empty() || approximation.pieces.len() > config.max_pieces {
        return Err(CheckError::Rejected(ExportCheckFailure::TimeCoverage));
    }
    let zero = Rational::zero(limits).map_err(|_| CheckError::Undetermined)?;
    let total = trajectory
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
                || !same_rotation(&previous.rotation, true, &piece.rotation, false, limits)
                    .map_err(|_| CheckError::Undetermined)?
            {
                return Err(CheckError::Rejected(
                    ExportCheckFailure::BoundaryDiscontinuity,
                ));
            }
        }
        let chart_min = Rational::new(BigInt::from(-1), BigInt::from(1), limits)
            .map_err(|_| CheckError::Undetermined)?;
        let chart_max = Rational::one(limits).map_err(|_| CheckError::Undetermined)?;
        if piece.rotation.quadrant > 3
            || piece.rotation.z0 < chart_min
            || piece.rotation.z0 > chart_max
            || piece.rotation.z1 < chart_min
            || piece.rotation.z1 > chart_max
        {
            return Err(CheckError::Rejected(ExportCheckFailure::AngularError {
                piece: index,
            }));
        }
        let (source_x, source_y, heading_x, heading_y, local_start, local_end) =
            source_cell_polynomials(trajectory, piece, limits)
                .map_err(|_| CheckError::Undetermined)?;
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
        let heading_x = heading_x
            .restrict(&local_start, &local_end, limits)
            .map_err(|_| CheckError::Undetermined)?;
        let heading_y = heading_y
            .restrict(&local_start, &local_end, limits)
            .map_err(|_| CheckError::Undetermined)?;
        let angle_error = rotation_error_bound(&heading_x, &heading_y, &piece.rotation, limits)
            .map_err(|_| CheckError::Undetermined)?
            .ok_or(CheckError::Rejected(ExportCheckFailure::AngularError {
                piece: index,
            }))?;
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
) -> Result<
    (
        Polynomial,
        Polynomial,
        Polynomial,
        Polynomial,
        Rational,
        Rational,
    ),
    crate::TrajectoryError,
> {
    let mut phase_start = Rational::zero(limits)?;
    for scheduled in export_schedule(source) {
        let duration = scheduled.duration_ticks();
        let phase_end = phase_start.checked_add(duration, limits)?;
        if piece.time_start >= phase_start && piece.time_end <= phase_end {
            let local_start = piece
                .time_start
                .checked_sub(&phase_start, limits)?
                .checked_div(duration, limits)?;
            let local_end = piece
                .time_end
                .checked_sub(&phase_start, limits)?
                .checked_div(duration, limits)?;
            match scheduled {
                ExportPhase::Translation(phase) => {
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
                    let law = source
                        .heading_laws()
                        .get(phase.segment)
                        .ok_or(crate::TrajectoryError::InvalidHeadingLaw)?;
                    let (heading_x, heading_y) = heading_polynomials(law, &progress, limits)?;
                    return Ok((
                        path_x.compose(&progress, limits)?,
                        path_y.compose(&progress, limits)?,
                        heading_x,
                        heading_y,
                        local_start,
                        local_end,
                    ));
                }
                ExportPhase::Hold(hold) => {
                    let state = source.sample(&phase_start, limits)?;
                    return Ok((
                        Polynomial::new(alloc::vec![state.position.x]),
                        Polynomial::new(alloc::vec![state.position.y]),
                        Polynomial::new(alloc::vec![hold.heading.x.clone()]),
                        Polynomial::new(alloc::vec![hold.heading.y.clone()]),
                        local_start,
                        local_end,
                    ));
                }
                ExportPhase::Rotation(rotation) => {
                    let state = source.sample(&phase_start, limits)?;
                    let progress = rotation.progress.to_power(limits)?;
                    let (heading_x, heading_y) =
                        heading_polynomials(&rotation.heading_law, &progress, limits)?;
                    return Ok((
                        Polynomial::new(alloc::vec![state.position.x]),
                        Polynomial::new(alloc::vec![state.position.y]),
                        heading_x,
                        heading_y,
                        local_start,
                        local_end,
                    ));
                }
            }
        }
        phase_start = phase_end;
    }
    Err(crate::TrajectoryError::TimeOutOfRange)
}

fn heading_polynomials(
    law: &crate::HeadingLaw,
    progress: &Polynomial,
    limits: NumericLimits,
) -> Result<(Polynomial, Polynomial), crate::TrajectoryError> {
    let delta_x = law.end.x.checked_sub(&law.start.x, limits)?;
    let delta_y = law.end.y.checked_sub(&law.start.y, limits)?;
    Ok((
        progress
            .checked_mul(&Polynomial::new(alloc::vec![delta_x]), limits)?
            .checked_add(&Polynomial::new(alloc::vec![law.start.x.clone()]), limits)?,
        progress
            .checked_mul(&Polynomial::new(alloc::vec![delta_y]), limits)?
            .checked_add(&Polynomial::new(alloc::vec![law.start.y.clone()]), limits)?,
    ))
}

enum ExportPhase<'a> {
    Translation(&'a crate::TranslationPhase),
    Hold(&'a crate::HoldPhase),
    Rotation(&'a crate::RotatePhase),
}

impl ExportPhase<'_> {
    fn duration_ticks(&self) -> &Rational {
        match self {
            Self::Translation(phase) => &phase.duration_ticks,
            Self::Hold(hold) => &hold.duration_ticks,
            Self::Rotation(rotation) => &rotation.duration_ticks,
        }
    }
}

fn export_schedule(source: &Trajectory) -> Vec<ExportPhase<'_>> {
    let mut schedule =
        Vec::with_capacity(source.phases().len() + source.holds().len() + source.rotations().len());
    push_stationary_phase(source, None, &mut schedule);
    for (index, phase) in source.phases().iter().enumerate() {
        schedule.push(ExportPhase::Translation(phase));
        push_stationary_phase(source, Some(index), &mut schedule);
    }
    schedule
}

fn push_stationary_phase<'a>(
    source: &'a Trajectory,
    after_segment: Option<usize>,
    schedule: &mut Vec<ExportPhase<'a>>,
) {
    if let Some(hold) = source
        .holds()
        .iter()
        .find(|hold| hold.after_segment == after_segment)
    {
        schedule.push(ExportPhase::Hold(hold));
    }
    if let Some(rotation) = source
        .rotations()
        .iter()
        .find(|rotation| rotation.after_segment == after_segment)
    {
        schedule.push(ExportPhase::Rotation(rotation));
    }
}

fn rotation_vector_at(
    rotation: &ExportRotation,
    z: &Rational,
    limits: NumericLimits,
) -> Result<(Rational, Rational), crate::ScalarError> {
    let one = Rational::one(limits)?;
    let z_squared = z.checked_mul(z, limits)?;
    let denominator = one.checked_add(&z_squared, limits)?;
    let cosine = one
        .checked_sub(&z_squared, limits)?
        .checked_div(&denominator, limits)?;
    let sine = z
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

fn same_rotation(
    left: &ExportRotation,
    left_end: bool,
    right: &ExportRotation,
    right_end: bool,
    limits: NumericLimits,
) -> Result<bool, crate::ScalarError> {
    let left_z = if left_end { &left.z1 } else { &left.z0 };
    let right_z = if right_end { &right.z1 } else { &right.z0 };
    Ok(rotation_vector_at(left, left_z, limits)? == rotation_vector_at(right, right_z, limits)?)
}

fn chart_between(
    start: &ExportRotation,
    end: &ExportRotation,
    limits: NumericLimits,
) -> Result<ExportRotation, ExportError> {
    let start_vector = rotation_vector_at(start, &start.z0, limits).map_err(numeric_error)?;
    let end_vector = rotation_vector_at(end, &end.z0, limits).map_err(numeric_error)?;
    for quadrant in 0..4_u8 {
        if let (Some(z0), Some(z1)) = (
            chart_coordinate(quadrant, &start_vector.0, &start_vector.1, limits)
                .map_err(numeric_error)?,
            chart_coordinate(quadrant, &end_vector.0, &end_vector.1, limits)
                .map_err(numeric_error)?,
        ) {
            return Ok(ExportRotation { quadrant, z0, z1 });
        }
    }
    Err(ExportError::Uncertified(ExportFailure::AngularTolerance))
}

fn chart_coordinate(
    quadrant: u8,
    x: &Rational,
    y: &Rational,
    limits: NumericLimits,
) -> Result<Option<Rational>, crate::ScalarError> {
    let (cosine, sine) = match quadrant {
        0 => (x.clone(), y.clone()),
        1 => (y.clone(), x.checked_neg(limits)?),
        2 => (x.checked_neg(limits)?, y.checked_neg(limits)?),
        3 => (y.checked_neg(limits)?, x.clone()),
        _ => return Ok(None),
    };
    let denominator = Rational::one(limits)?.checked_add(&cosine, limits)?;
    if !denominator.numerator().is_positive() {
        return Ok(None);
    }
    let z = sine.checked_div(&denominator, limits)?;
    let one = Rational::one(limits)?;
    if z < one.checked_neg(limits)? || z > one {
        return Ok(None);
    }
    Ok(Some(z))
}

fn choose_chart_coordinate(
    heading: &Direction2,
    quadrant: u8,
    max_angle_error: &Rational,
    resolution: u32,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Rational, Rational), ExportError> {
    let resolution = i64::from(resolution);
    let mut best: Option<(Rational, Rational)> = None;
    for numerator in -resolution..=resolution {
        budget
            .charge(BudgetKind::Candidate)
            .map_err(|_| ExportError::Budget)?;
        let z = Rational::new(BigInt::from(numerator), BigInt::from(resolution), limits)
            .map_err(numeric_error)?;
        let rotation = ExportRotation {
            quadrant,
            z0: z.clone(),
            z1: z.clone(),
        };
        let (x, y) = rotation_vector_at(&rotation, &z, limits).map_err(numeric_error)?;
        let dot = heading
            .x
            .checked_mul(&x, limits)
            .and_then(|value| value.checked_add(&heading.y.checked_mul(&y, limits)?, limits))
            .map_err(numeric_error)?;
        if !dot.numerator().is_positive() {
            continue;
        }
        let cross = heading
            .x
            .checked_mul(&y, limits)
            .and_then(|value| value.checked_sub(&heading.y.checked_mul(&x, limits)?, limits))
            .and_then(|value| value.checked_abs(limits))
            .map_err(numeric_error)?;
        let error = cross.checked_div(&dot, limits).map_err(numeric_error)?;
        if error > *max_angle_error {
            continue;
        }
        if best
            .as_ref()
            .is_none_or(|(_, best_error)| error < *best_error)
        {
            best = Some((z, error));
        }
    }
    let result = best.ok_or(ExportError::Uncertified(ExportFailure::AngularTolerance))?;
    Ok(result)
}

fn rotation_error_bound(
    heading_x: &Polynomial,
    heading_y: &Polynomial,
    rotation: &ExportRotation,
    limits: NumericLimits,
) -> Result<Option<Rational>, crate::PolyError> {
    let z_delta = rotation.z1.checked_sub(&rotation.z0, limits)?;
    let z = Polynomial::new(alloc::vec![rotation.z0.clone(), z_delta]);
    let z_squared = z.checked_mul(&z, limits)?;
    let one = Rational::one(limits)?;
    let two = Rational::from_integer(BigInt::from(2), limits)?;
    let cosine_numerator =
        Polynomial::new(alloc::vec![one.clone()]).checked_sub(&z_squared, limits)?;
    let sine_numerator = z.checked_mul(&Polynomial::new(alloc::vec![two]), limits)?;
    let (rotation_x, rotation_y) = match rotation.quadrant {
        0 => (cosine_numerator, sine_numerator),
        1 => (
            Polynomial::new(Vec::new()).checked_sub(&sine_numerator, limits)?,
            cosine_numerator,
        ),
        2 => (
            Polynomial::new(Vec::new()).checked_sub(&cosine_numerator, limits)?,
            Polynomial::new(Vec::new()).checked_sub(&sine_numerator, limits)?,
        ),
        3 => (
            sine_numerator,
            Polynomial::new(Vec::new()).checked_sub(&cosine_numerator, limits)?,
        ),
        _ => return Ok(None),
    };
    let dot = heading_x
        .checked_mul(&rotation_x, limits)?
        .checked_add(&heading_y.checked_mul(&rotation_y, limits)?, limits)?;
    let cross = heading_x
        .checked_mul(&rotation_y, limits)?
        .checked_sub(&heading_y.checked_mul(&rotation_x, limits)?, limits)?;
    let degree = dot.degree().unwrap_or(0).max(cross.degree().unwrap_or(0));
    let dot_controls = dot.to_bernstein(degree, limits)?;
    let cross_controls = cross.to_bernstein(degree, limits)?;
    let mut lower_dot: Option<Rational> = None;
    let mut upper_cross = Rational::zero(limits)?;
    for (dot_control, cross_control) in dot_controls
        .controls()
        .iter()
        .zip(cross_controls.controls())
    {
        if !dot_control.numerator().is_positive() {
            return Ok(None);
        }
        lower_dot = Some(lower_dot.map_or_else(
            || dot_control.clone(),
            |current| current.min(dot_control.clone()),
        ));
        upper_cross = upper_cross.max(cross_control.checked_abs(limits)?);
    }
    let Some(lower_dot) = lower_dot else {
        return Ok(None);
    };
    Ok(Some(upper_cross.checked_div(&lower_dot, limits)?))
}

enum ExportError {
    Uncertified(ExportFailure),
    Budget,
}

fn export_inner(
    source: &CertifiedTrajectory,
    identity: &ExportIdentity,
    config: &ExportConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<PoseApproximation, ExportError> {
    let trajectory = source.trajectory();
    if !valid_export_config(config) {
        return Err(ExportError::Uncertified(ExportFailure::InvalidConfig));
    }
    if config.max_position_error < Rational::zero(limits).map_err(numeric_error)?
        || config.max_angle_error < Rational::zero(limits).map_err(numeric_error)?
    {
        return Err(ExportError::Uncertified(ExportFailure::AngularTolerance));
    }
    let mut pieces = Vec::new();
    let mut global_angle_error = Rational::zero(limits).map_err(numeric_error)?;
    let mut phase_start = Rational::zero(limits).map_err(numeric_error)?;
    for scheduled in export_schedule(trajectory) {
        let duration = scheduled.duration_ticks();
        let (x, y, heading_x, heading_y) =
            phase_polynomials(trajectory, &scheduled, &phase_start, limits).map_err(|error| {
                ExportError::Uncertified(ExportFailure::Numeric(match error {
                    crate::TrajectoryError::Scalar(error) => error,
                    crate::TrajectoryError::Polynomial(error) => error.into_scalar(),
                    _ => crate::ScalarError::IntermediateLimitExceeded,
                }))
            })?;
        let zero = Rational::zero(limits).map_err(numeric_error)?;
        let one = Rational::one(limits).map_err(numeric_error)?;
        let heading_start = Direction2::new(
            heading_x.evaluate(&zero, limits).map_err(|error| {
                ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
            })?,
            heading_y.evaluate(&zero, limits).map_err(|error| {
                ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
            })?,
        )
        .map_err(|_| ExportError::Uncertified(ExportFailure::AngularTolerance))?;
        let heading_end = Direction2::new(
            heading_x.evaluate(&one, limits).map_err(|error| {
                ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
            })?,
            heading_y.evaluate(&one, limits).map_err(|error| {
                ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
            })?,
        )
        .map_err(|_| ExportError::Uncertified(ExportFailure::AngularTolerance))?;
        let (start_rotation, _) = choose_rotation(
            &heading_start,
            &config.max_angle_error,
            config.chart_resolution,
            limits,
            budget,
        )?;
        let (end_rotation, _) = choose_rotation(
            &heading_end,
            &config.max_angle_error,
            config.chart_resolution,
            limits,
            budget,
        )?;
        let rotation = chart_between(&start_rotation, &end_rotation, limits)?;
        export_cell(
            &x,
            &y,
            &heading_x,
            &heading_y,
            &phase_start,
            duration,
            &rotation,
            &config.max_angle_error,
            &config.max_position_error,
            0,
            config,
            limits,
            budget,
            &mut pieces,
        )?;
        phase_start = phase_start
            .checked_add(duration, limits)
            .map_err(numeric_error)?;
    }
    let global_position_error = pieces
        .iter()
        .map(|piece| piece.position_error_bound.clone())
        .max()
        .ok_or(ExportError::Uncertified(ExportFailure::PieceLimit))?;
    for piece in &pieces {
        global_angle_error = global_angle_error.max(piece.angle_error_bound.clone());
    }
    Ok(PoseApproximation {
        source: source.clone(),
        identity: identity.clone(),
        pieces,
        global_position_error,
        global_angle_error,
    })
}

fn valid_export_config(config: &ExportConfig) -> bool {
    (1..=10_000).contains(&config.max_pieces)
        && (1..=10_000).contains(&config.chart_resolution)
        && config.max_depth <= 64
}

fn phase_polynomials(
    source: &Trajectory,
    phase: &ExportPhase<'_>,
    phase_start: &Rational,
    limits: NumericLimits,
) -> Result<(Polynomial, Polynomial, Polynomial, Polynomial), crate::TrajectoryError> {
    match phase {
        ExportPhase::Translation(translation) => {
            let segment = source
                .path()
                .segments()
                .get(translation.segment)
                .ok_or(crate::TrajectoryError::InvalidProgress)?;
            let controls = segment.controls();
            let path_x =
                BernsteinPolynomial::new(controls.iter().map(|point| point.x.clone()).collect())
                    .to_power(limits)?;
            let path_y =
                BernsteinPolynomial::new(controls.iter().map(|point| point.y.clone()).collect())
                    .to_power(limits)?;
            let progress = translation.progress.to_power(limits)?;
            let law = source
                .heading_laws()
                .get(translation.segment)
                .ok_or(crate::TrajectoryError::InvalidHeadingLaw)?;
            let (heading_x, heading_y) = heading_polynomials(law, &progress, limits)?;
            Ok((
                path_x.compose(&progress, limits)?,
                path_y.compose(&progress, limits)?,
                heading_x,
                heading_y,
            ))
        }
        ExportPhase::Hold(hold) => {
            let state = source.sample(phase_start, limits)?;
            Ok((
                Polynomial::new(alloc::vec![state.position.x]),
                Polynomial::new(alloc::vec![state.position.y]),
                Polynomial::new(alloc::vec![hold.heading.x.clone()]),
                Polynomial::new(alloc::vec![hold.heading.y.clone()]),
            ))
        }
        ExportPhase::Rotation(rotation) => {
            let state = source.sample(phase_start, limits)?;
            let progress = rotation.progress.to_power(limits)?;
            let (heading_x, heading_y) =
                heading_polynomials(&rotation.heading_law, &progress, limits)?;
            Ok((
                Polynomial::new(alloc::vec![state.position.x]),
                Polynomial::new(alloc::vec![state.position.y]),
                heading_x,
                heading_y,
            ))
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn export_cell(
    x: &Polynomial,
    y: &Polynomial,
    heading_x: &Polynomial,
    heading_y: &Polynomial,
    phase_start: &Rational,
    phase_duration: &Rational,
    rotation: &ExportRotation,
    max_angle_error: &Rational,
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
    let restricted_heading_x = heading_x
        .restrict(&zero, &one, limits)
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let restricted_heading_y = heading_y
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
    let angle_error = rotation_error_bound(
        &restricted_heading_x,
        &restricted_heading_y,
        rotation,
        limits,
    )
    .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    if position_error <= *max_position_error {
        if let Some(certified_angle_error) =
            angle_error.clone().filter(|error| error <= max_angle_error)
        {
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
                angle_error_bound: certified_angle_error,
            });
            return Ok(());
        }
    }
    if depth >= config.max_depth {
        return Err(ExportError::Uncertified(
            if angle_error
                .as_ref()
                .is_none_or(|error| error > max_angle_error)
            {
                ExportFailure::AngularTolerance
            } else {
                ExportFailure::PositionTolerance
            },
        ));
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
    let (left_heading_x, right_heading_x) = heading_x
        .restrict(&zero, &midpoint, limits)
        .and_then(|left| Ok((left, heading_x.restrict(&midpoint, &one, limits)?)))
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let (left_heading_y, right_heading_y) = heading_y
        .restrict(&zero, &midpoint, limits)
        .and_then(|left| Ok((left, heading_y.restrict(&midpoint, &one, limits)?)))
        .map_err(|error| ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar())))?;
    let heading_mid = Direction2::new(
        heading_x.evaluate(&midpoint, limits).map_err(|error| {
            ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
        })?,
        heading_y.evaluate(&midpoint, limits).map_err(|error| {
            ExportError::Uncertified(ExportFailure::Numeric(error.into_scalar()))
        })?,
    )
    .map_err(|_| ExportError::Uncertified(ExportFailure::AngularTolerance))?;
    let (z_mid, _) = choose_chart_coordinate(
        &heading_mid,
        rotation.quadrant,
        max_angle_error,
        config.chart_resolution,
        limits,
        budget,
    )?;
    let left_rotation = ExportRotation {
        quadrant: rotation.quadrant,
        z0: rotation.z0.clone(),
        z1: z_mid.clone(),
    };
    let right_rotation = ExportRotation {
        quadrant: rotation.quadrant,
        z0: z_mid,
        z1: rotation.z1.clone(),
    };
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
        &left_heading_x,
        &left_heading_y,
        &left_start,
        &half_duration,
        &left_rotation,
        max_angle_error,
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
        &right_heading_x,
        &right_heading_y,
        &right_start,
        &half_duration,
        &right_rotation,
        max_angle_error,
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
                best = Some((
                    ExportRotation {
                        quadrant,
                        z0: z.clone(),
                        z1: z,
                    },
                    dot,
                    cross,
                ));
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
