// Rust guideline compliant 2026-12-26
use alloc::vec::Vec;

use num_bigint::BigInt;
use num_traits::Signed;

use crate::{
    BernsteinPolynomial, BudgetKind, NumericLimits, PolyError, Polynomial, Rational, ScalarError,
    StructureLimits, WorkBudget, WorkError,
};

/// A point in a declared right-handed planar coordinate frame.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Point2 {
    /// Horizontal coordinate.
    pub x: Rational,
    /// Vertical coordinate.
    pub y: Rational,
}

impl Point2 {
    /// Creates a point from exact coordinates.
    #[must_use]
    pub const fn new(x: Rational, y: Rational) -> Self {
        Self { x, y }
    }
}

/// One line or cubic Bézier segment on the parameter domain `[0, 1]`.
#[derive(Clone, Debug, Eq, PartialEq)]
// Control arrays remain inline to avoid a second allocation for each path segment.
#[allow(clippy::large_enum_variant)]
pub enum Segment {
    /// A line from the first point to the second point.
    Line([Point2; 2]),
    /// A cubic Bézier curve in standard Bernstein control-point order.
    CubicBezier([Point2; 4]),
}

impl Segment {
    /// Returns the segment's start point.
    #[must_use]
    pub fn start(&self) -> &Point2 {
        match self {
            Self::Line(points) => &points[0],
            Self::CubicBezier(points) => &points[0],
        }
    }

    /// Returns the segment's end point.
    #[must_use]
    pub fn end(&self) -> &Point2 {
        match self {
            Self::Line(points) => &points[1],
            Self::CubicBezier(points) => &points[3],
        }
    }

    /// Returns the exact control points in Bernstein order.
    #[must_use]
    pub fn controls(&self) -> &[Point2] {
        match self {
            Self::Line(points) => points,
            Self::CubicBezier(points) => points,
        }
    }

    /// Evaluates this segment at an exact parameter in `[0, 1]`.
    ///
    /// # Errors
    ///
    /// Returns [`GeometryError::ParameterOutOfRange`] outside the segment or a
    /// bounded arithmetic error.
    pub fn evaluate(&self, u: &Rational, limits: NumericLimits) -> Result<Point2, GeometryError> {
        check_parameter(u, limits)?;
        let controls = self.controls();
        let x = BernsteinPolynomial::new(controls.iter().map(|point| point.x.clone()).collect());
        let y = BernsteinPolynomial::new(controls.iter().map(|point| point.y.clone()).collect());
        Ok(Point2::new(x.evaluate(u, limits)?, y.evaluate(u, limits)?))
    }

    /// Restricts the segment to a positive rational subinterval of `[0, 1]`.
    ///
    /// Returned control points describe exactly the same geometry over a
    /// normalized local parameter. Endpoints are not rounded or snapped.
    ///
    /// # Errors
    ///
    /// Returns [`GeometryError::InvalidRestriction`] for an empty, reversed, or
    /// out-of-range interval, or a bounded arithmetic error.
    pub fn restrict(
        &self,
        from: &Rational,
        to: &Rational,
        limits: NumericLimits,
    ) -> Result<Self, GeometryError> {
        check_parameter(from, limits)?;
        check_parameter(to, limits)?;
        if from >= to {
            return Err(GeometryError::InvalidRestriction);
        }
        let mut restricted = self.controls().to_vec();
        if to < &Rational::one(limits)? {
            let (left, _) = split_controls(&restricted, to, limits)?;
            restricted = left;
        }
        if !from.is_zero() {
            let local = from.checked_div(to, limits)?;
            let (_, right) = split_controls(&restricted, &local, limits)?;
            restricted = right;
        }
        Self::from_controls(restricted)
    }

    /// Computes the exact derivative polynomials in the segment parameter.
    ///
    /// # Errors
    ///
    /// Returns a scalar or polynomial resource error.
    pub fn derivative_polynomials(
        &self,
        limits: NumericLimits,
    ) -> Result<(Polynomial, Polynomial), GeometryError> {
        let x = BernsteinPolynomial::new(
            self.controls()
                .iter()
                .map(|point| point.x.clone())
                .collect(),
        )
        .to_power(limits)?;
        let y = BernsteinPolynomial::new(
            self.controls()
                .iter()
                .map(|point| point.y.clone())
                .collect(),
        )
        .to_power(limits)?;
        Ok((x.derivative(limits)?, y.derivative(limits)?))
    }

    /// Computes endpoint-deflated derivative polynomials and proves regularity
    /// when the subdivision budget is sufficient.
    ///
    /// # Arguments
    ///
    /// * `limits` - Exact arithmetic limits.
    /// * `budget` - Shared subdivision work budget.
    /// * `max_depth` - Maximum midpoint subdivision depth.
    ///
    /// # Errors
    ///
    /// Returns a structural error for a constant segment or arithmetic failure.
    /// Unresolved regularity and a rationally witnessed interior cusp are
    /// represented in the returned proof status.
    pub fn regularity(
        &self,
        limits: NumericLimits,
        budget: &mut WorkBudget,
        max_depth: u32,
    ) -> Result<RegularityResult, GeometryError> {
        let (mut dx, mut dy) = self.derivative_polynomials(limits)?;
        if dx.degree().is_none() && dy.degree().is_none() {
            return Err(GeometryError::ConstantSegment);
        }
        let start_multiplicity = common_start_multiplicity(&dx, &dy);
        for _ in 0..start_multiplicity {
            dx = divide_by_u(&dx);
            dy = divide_by_u(&dy);
        }
        let end_multiplicity = common_end_multiplicity(&dx, &dy, limits)?;
        for _ in 0..end_multiplicity {
            dx = divide_by_one_minus_u(&dx, limits)?;
            dy = divide_by_one_minus_u(&dy, limits)?;
        }
        let q = dx
            .checked_mul(&dx, limits)?
            .checked_add(&dy.checked_mul(&dy, limits)?, limits)?;
        let bernstein = q.to_bernstein(q.degree().unwrap_or(0), limits)?;
        let proof = certify_positive(&bernstein, limits, budget, 0, max_depth)?;
        Ok(RegularityResult {
            derivative_x: dx,
            derivative_y: dy,
            start_multiplicity,
            end_multiplicity,
            proof,
        })
    }

    fn from_controls(controls: Vec<Point2>) -> Result<Self, GeometryError> {
        match controls.len() {
            2 => Ok(Self::Line([controls[0].clone(), controls[1].clone()])),
            4 => Ok(Self::CubicBezier([
                controls[0].clone(),
                controls[1].clone(),
                controls[2].clone(),
                controls[3].clone(),
            ])),
            _ => Err(GeometryError::Internal),
        }
    }
}

/// A path location identified by segment index and exact local parameter.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PathLocation {
    /// Zero-based segment index.
    pub segment: usize,
    /// Exact parameter in `[0, 1]`.
    pub u: Rational,
}

/// A nonempty ordered collection of exactly connected movement segments.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Path {
    segments: Vec<Segment>,
}

impl Path {
    /// Validates and stores a nonempty ordered path.
    ///
    /// Adjacent endpoints must be exactly equal. Constant segments are rejected
    /// as movement geometry.
    ///
    /// # Errors
    ///
    /// Returns a path structural error if the path is empty, disconnected, or
    /// contains a constant segment.
    pub fn new(segments: Vec<Segment>, limits: NumericLimits) -> Result<Self, GeometryError> {
        Self::new_bounded(segments, limits, StructureLimits::spec_default())
    }

    /// Validates and stores a path under caller-configured structural limits.
    ///
    /// This checks the segment count and the fixed control count of each
    /// supported line/cubic segment before polynomial validation begins.
    ///
    /// # Errors
    ///
    /// Returns [`GeometryError::PathLimitExceeded`] or
    /// [`GeometryError::PolynomialLimitExceeded`] when configured structural
    /// bounds are exceeded, or a path/numeric error for invalid geometry.
    pub fn new_bounded(
        segments: Vec<Segment>,
        limits: NumericLimits,
        structure_limits: StructureLimits,
    ) -> Result<Self, GeometryError> {
        if segments.is_empty() {
            return Err(GeometryError::EmptyPath);
        }
        if segments.len() > structure_limits.max_path_segments {
            return Err(GeometryError::PathLimitExceeded {
                supplied: segments.len(),
                maximum: structure_limits.max_path_segments,
            });
        }
        for segment in &segments {
            if segment.controls().len() > structure_limits.max_polynomial_coefficients {
                return Err(GeometryError::PolynomialLimitExceeded {
                    supplied: segment.controls().len(),
                    maximum: structure_limits.max_polynomial_coefficients,
                });
            }
            if segment.start() == segment.end()
                && segment
                    .controls()
                    .iter()
                    .all(|point| point == segment.start())
            {
                return Err(GeometryError::ConstantSegment);
            }
            let (dx, dy) = segment.derivative_polynomials(limits)?;
            if dx.degree().is_none() && dy.degree().is_none() {
                return Err(GeometryError::ConstantSegment);
            }
        }
        if segments
            .windows(2)
            .any(|pair| pair[0].end() != pair[1].start())
        {
            return Err(GeometryError::DiscontinuousPath);
        }
        Ok(Self { segments })
    }

    /// Returns path segments in their original order.
    #[must_use]
    pub fn segments(&self) -> &[Segment] {
        &self.segments
    }

    /// Returns the number of segments.
    #[must_use]
    pub fn len(&self) -> usize {
        self.segments.len()
    }

    /// Returns whether this path contains no segments.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.segments.is_empty()
    }

    /// Evaluates an exact path location.
    ///
    /// # Errors
    ///
    /// Returns [`GeometryError::SegmentOutOfRange`] when the segment index is
    /// invalid, or a parameter/arithmetic error.
    pub fn evaluate(
        &self,
        location: &PathLocation,
        limits: NumericLimits,
    ) -> Result<Point2, GeometryError> {
        self.segments
            .get(location.segment)
            .ok_or(GeometryError::SegmentOutOfRange)?
            .evaluate(&location.u, limits)
    }
}

/// The result of endpoint deflation and continuous regularity analysis.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RegularityResult {
    /// Deflated x derivative polynomial.
    pub derivative_x: Polynomial,
    /// Deflated y derivative polynomial.
    pub derivative_y: Polynomial,
    /// Common multiplicity factored at `u = 0`.
    pub start_multiplicity: usize,
    /// Common multiplicity factored at `u = 1`.
    pub end_multiplicity: usize,
    /// Continuous-domain proof status.
    pub proof: RegularityProof,
}

/// Continuous regularity proof status for an endpoint-deflated segment.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum RegularityProof {
    /// A strictly positive lower bound for `Dx² + Dy²` was established.
    Regular,
    /// A rational interior parameter with a zero derivative was found.
    UnsupportedInteriorCusp { at: Rational },
    /// The configured work or depth limit prevented a proof or witness.
    UnknownRegularity,
}

/// Errors produced while validating paths and segments.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum GeometryError {
    /// A path has no segments.
    EmptyPath,
    /// A path exceeds its configured segment count.
    PathLimitExceeded {
        /// Number of supplied path segments.
        supplied: usize,
        /// Configured maximum segment count.
        maximum: usize,
    },
    /// A segment exceeds its configured control/coefficient count.
    PolynomialLimitExceeded {
        /// Number of supplied control points.
        supplied: usize,
        /// Configured maximum control count.
        maximum: usize,
    },
    /// A path has adjacent segments with unequal endpoints.
    DiscontinuousPath,
    /// A path segment is constant and cannot represent movement.
    ConstantSegment,
    /// A path segment index is invalid.
    SegmentOutOfRange,
    /// A segment parameter is outside `[0, 1]`.
    ParameterOutOfRange,
    /// A restriction is empty, reversed, or outside the parameter interval.
    InvalidRestriction,
    /// A bounded proof or arithmetic invariant failed internally.
    Internal,
    /// Polynomial arithmetic failed.
    Polynomial(PolyError),
    /// Scalar arithmetic failed.
    Scalar(ScalarError),
    /// A shared work budget was exhausted.
    Budget(WorkError),
}

impl From<PolyError> for GeometryError {
    fn from(value: PolyError) -> Self {
        Self::Polynomial(value)
    }
}

impl From<ScalarError> for GeometryError {
    fn from(value: ScalarError) -> Self {
        Self::Scalar(value)
    }
}

impl From<WorkError> for GeometryError {
    fn from(value: WorkError) -> Self {
        Self::Budget(value)
    }
}

fn check_parameter(value: &Rational, limits: NumericLimits) -> Result<(), GeometryError> {
    if value < &Rational::zero(limits)? || value > &Rational::one(limits)? {
        return Err(GeometryError::ParameterOutOfRange);
    }
    Ok(())
}

fn split_controls(
    controls: &[Point2],
    t: &Rational,
    limits: NumericLimits,
) -> Result<(Vec<Point2>, Vec<Point2>), GeometryError> {
    let x = BernsteinPolynomial::new(controls.iter().map(|point| point.x.clone()).collect());
    let y = BernsteinPolynomial::new(controls.iter().map(|point| point.y.clone()).collect());
    let (left_x, right_x) = x.split(t, limits)?;
    let (left_y, right_y) = y.split(t, limits)?;
    let left = left_x
        .controls()
        .iter()
        .zip(left_y.controls())
        .map(|(x, y)| Point2::new(x.clone(), y.clone()))
        .collect();
    let right = right_x
        .controls()
        .iter()
        .zip(right_y.controls())
        .map(|(x, y)| Point2::new(x.clone(), y.clone()))
        .collect();
    Ok((left, right))
}

fn common_start_multiplicity(dx: &Polynomial, dy: &Polynomial) -> usize {
    let x = dx
        .coefficients()
        .iter()
        .position(|coefficient| !coefficient.is_zero());
    let y = dy
        .coefficients()
        .iter()
        .position(|coefficient| !coefficient.is_zero());
    match (x, y) {
        (Some(x), Some(y)) => x.min(y),
        (Some(x), None) => x,
        (None, Some(y)) => y,
        (None, None) => 0,
    }
}

fn common_end_multiplicity(
    dx: &Polynomial,
    dy: &Polynomial,
    limits: NumericLimits,
) -> Result<usize, GeometryError> {
    let one = Rational::one(limits)?;
    let mut x = dx.clone();
    let mut y = dy.clone();
    let mut count = 0;
    loop {
        let x_zero = x.evaluate(&one, limits)?.is_zero();
        let y_zero = y.evaluate(&one, limits)?.is_zero();
        if !x_zero || !y_zero || (x.degree().is_none() && y.degree().is_none()) {
            return Ok(count);
        }
        x = divide_by_one_minus_u(&x, limits)?;
        y = divide_by_one_minus_u(&y, limits)?;
        count += 1;
    }
}

fn divide_by_u(polynomial: &Polynomial) -> Polynomial {
    Polynomial::new(polynomial.coefficients().iter().skip(1).cloned().collect())
}

fn divide_by_one_minus_u(
    polynomial: &Polynomial,
    limits: NumericLimits,
) -> Result<Polynomial, GeometryError> {
    let coefficients = polynomial.coefficients();
    if coefficients.len() <= 1 {
        return Ok(Polynomial::new(Vec::new()));
    }
    let mut quotient = Vec::with_capacity(coefficients.len() - 1);
    quotient.push(coefficients[0].clone());
    for coefficient in coefficients.iter().skip(1).take(coefficients.len() - 2) {
        quotient.push(
            coefficient.checked_add(quotient.last().ok_or(GeometryError::Internal)?, limits)?,
        );
    }
    Ok(Polynomial::new(quotient))
}

fn certify_positive(
    polynomial: &BernsteinPolynomial,
    limits: NumericLimits,
    budget: &mut WorkBudget,
    depth: u32,
    max_depth: u32,
) -> Result<RegularityProof, GeometryError> {
    budget.charge(BudgetKind::Subdivision)?;
    if polynomial
        .controls()
        .iter()
        .all(|coefficient| coefficient.numerator().is_positive())
    {
        return Ok(RegularityProof::Regular);
    }
    let midpoint = Rational::new(BigInt::from(1), BigInt::from(2), limits)?;
    if polynomial.evaluate(&midpoint, limits)?.is_zero() {
        return Ok(RegularityProof::UnsupportedInteriorCusp { at: midpoint });
    }
    if depth >= max_depth {
        return Ok(RegularityProof::UnknownRegularity);
    }
    let (left, right) = polynomial.split(&midpoint, limits)?;
    let left_result = certify_positive(&left, limits, budget, depth + 1, max_depth)?;
    if !matches!(left_result, RegularityProof::Regular) {
        return Ok(left_result);
    }
    certify_positive(&right, limits, budget, depth + 1, max_depth)
}
