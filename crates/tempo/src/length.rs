// Rust guideline compliant 2026-12-26
use alloc::vec::Vec;
use core::cmp::{max, min};

use num_bigint::BigInt;

use crate::{BudgetKind, GeometryError, NumericLimits, Path, Point2, Rational, WorkBudget};

/// Bounded work and tolerance settings for certified path-length estimates.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct LengthConfig {
    /// Requested maximum width of the complete path length enclosure.
    pub absolute_tolerance: Rational,
    /// Maximum exact midpoint subdivision depth per segment.
    pub max_depth: u32,
    /// Maximum square-root bisection rounds for each chord/control edge.
    pub sqrt_refinement_steps: u64,
}

/// A certified lower and upper path-length enclosure.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct LengthBounds {
    /// Sum of segment lower bounds.
    pub lower: Rational,
    /// Sum of segment upper bounds.
    pub upper: Rational,
    /// Whether the requested absolute tolerance was reached.
    pub tolerance_met: bool,
    /// Per-segment enclosures in original path order.
    pub segments: Vec<SegmentLengthBounds>,
}

/// A certified length enclosure for one original segment.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SegmentLengthBounds {
    /// Lower length bound.
    pub lower: Rational,
    /// Upper length bound.
    pub upper: Rational,
    /// Whether this segment reached its assigned share of tolerance.
    pub tolerance_met: bool,
}

/// Computes certified chord/control-polygon bounds for a complete path.
///
/// Cubic lengths are not represented as exact values. The routine recursively
/// restricts control points and intersects each refined enclosure with its
/// parent enclosure so reported bounds never widen during refinement.
///
/// # Errors
///
/// Returns [`LengthError::NegativeTolerance`] for a negative tolerance or a
/// geometry, scalar, or budget error for bounded computation failures.
pub fn arc_length_bounds(
    path: &Path,
    config: &LengthConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<LengthBounds, LengthError> {
    if config.absolute_tolerance < Rational::zero(limits)? {
        return Err(LengthError::NegativeTolerance);
    }
    let segment_count = Rational::from_integer(BigInt::from(path.len()), limits)?;
    let per_segment_tolerance = config
        .absolute_tolerance
        .checked_div(&segment_count, limits)?;
    let mut segments = Vec::with_capacity(path.len());
    for segment in path.segments() {
        segments.push(segment_bounds(
            segment.controls().to_vec(),
            &per_segment_tolerance,
            0,
            config,
            limits,
            budget,
        )?);
    }
    let mut lower = Rational::zero(limits)?;
    let mut upper = Rational::zero(limits)?;
    let mut tolerance_met = true;
    for segment in &segments {
        lower = lower.checked_add(&segment.lower, limits)?;
        upper = upper.checked_add(&segment.upper, limits)?;
        tolerance_met &= segment.tolerance_met;
    }
    Ok(LengthBounds {
        lower,
        upper,
        tolerance_met,
        segments,
    })
}

/// Errors produced while computing path length enclosures.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LengthError {
    /// Requested absolute tolerance is negative.
    NegativeTolerance,
    /// Geometry validation or arithmetic failed.
    Geometry(GeometryError),
    /// Scalar arithmetic failed.
    Scalar(crate::ScalarError),
    /// Rational interval arithmetic failed.
    Interval(crate::IntervalError),
    /// Bounded work was exhausted.
    Budget(crate::WorkError),
}

impl From<GeometryError> for LengthError {
    fn from(value: GeometryError) -> Self {
        Self::Geometry(value)
    }
}

impl From<crate::ScalarError> for LengthError {
    fn from(value: crate::ScalarError) -> Self {
        Self::Scalar(value)
    }
}

impl From<crate::WorkError> for LengthError {
    fn from(value: crate::WorkError) -> Self {
        Self::Budget(value)
    }
}

impl From<crate::IntervalError> for LengthError {
    fn from(value: crate::IntervalError) -> Self {
        Self::Interval(value)
    }
}

fn segment_bounds(
    controls: Vec<Point2>,
    tolerance: &Rational,
    depth: u32,
    config: &LengthConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<SegmentLengthBounds, LengthError> {
    budget.charge(BudgetKind::Subdivision)?;
    let (parent_lower, parent_upper) =
        control_bounds(&controls, config.sqrt_refinement_steps, limits, budget)?;
    let width = parent_upper.checked_sub(&parent_lower, limits)?;
    if width <= *tolerance {
        return Ok(SegmentLengthBounds {
            lower: parent_lower,
            upper: parent_upper,
            tolerance_met: true,
        });
    }
    if depth >= config.max_depth {
        return Ok(SegmentLengthBounds {
            lower: parent_lower,
            upper: parent_upper,
            tolerance_met: false,
        });
    }
    let midpoint = Rational::new(BigInt::from(1), BigInt::from(2), limits)?;
    let (left_controls, right_controls) = split_point_controls(&controls, &midpoint, limits)?;
    let half_tolerance =
        tolerance.checked_div(&Rational::from_integer(BigInt::from(2), limits)?, limits)?;
    let left = segment_bounds(
        left_controls,
        &half_tolerance,
        depth + 1,
        config,
        limits,
        budget,
    )?;
    let right = segment_bounds(
        right_controls,
        &half_tolerance,
        depth + 1,
        config,
        limits,
        budget,
    )?;
    let refined_lower = left.lower.checked_add(&right.lower, limits)?;
    let refined_upper = left.upper.checked_add(&right.upper, limits)?;
    Ok(SegmentLengthBounds {
        lower: max(parent_lower, refined_lower),
        upper: min(parent_upper, refined_upper),
        tolerance_met: left.tolerance_met && right.tolerance_met,
    })
}

fn control_bounds(
    controls: &[Point2],
    sqrt_refinement_steps: u64,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Rational, Rational), LengthError> {
    let first = controls
        .first()
        .ok_or(LengthError::Geometry(GeometryError::Internal))?;
    let last = controls
        .last()
        .ok_or(LengthError::Geometry(GeometryError::Internal))?;
    let chord = distance_bounds(first, last, sqrt_refinement_steps, limits, budget)?;
    let mut polygon_upper = Rational::zero(limits)?;
    for pair in controls.windows(2) {
        let edge = distance_bounds(&pair[0], &pair[1], sqrt_refinement_steps, limits, budget)?;
        polygon_upper = polygon_upper.checked_add(&edge.1, limits)?;
    }
    Ok((chord.0, polygon_upper))
}

fn distance_bounds(
    left: &Point2,
    right: &Point2,
    sqrt_refinement_steps: u64,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Rational, Rational), LengthError> {
    let dx = right.x.checked_sub(&left.x, limits)?;
    let dy = right.y.checked_sub(&left.y, limits)?;
    let squared = dx
        .checked_mul(&dx, limits)?
        .checked_add(&dy.checked_mul(&dy, limits)?, limits)?;
    let bracket = crate::RationalInterval::point(squared).sqrt_bracket(
        sqrt_refinement_steps,
        limits,
        budget,
    )?;
    Ok((bracket.lower, bracket.upper))
}

fn split_point_controls(
    controls: &[Point2],
    t: &Rational,
    limits: NumericLimits,
) -> Result<(Vec<Point2>, Vec<Point2>), LengthError> {
    let x = crate::BernsteinPolynomial::new(controls.iter().map(|point| point.x.clone()).collect());
    let y = crate::BernsteinPolynomial::new(controls.iter().map(|point| point.y.clone()).collect());
    let (lx, rx) = x
        .split(t, limits)
        .map_err(|error| LengthError::Geometry(GeometryError::Polynomial(error)))?;
    let (ly, ry) = y
        .split(t, limits)
        .map_err(|error| LengthError::Geometry(GeometryError::Polynomial(error)))?;
    let make = |xs: &[Rational], ys: &[Rational]| {
        xs.iter()
            .zip(ys)
            .map(|(x, y)| Point2::new(x.clone(), y.clone()))
            .collect()
    };
    Ok((
        make(lx.controls(), ly.controls()),
        make(rx.controls(), ry.controls()),
    ))
}
