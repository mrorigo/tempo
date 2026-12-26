// Rust guideline compliant 2026-12-26
use core::cmp::max;

use num_bigint::BigInt;
use num_traits::Signed;

use crate::{BudgetKind, NumericLimits, Rational, ScalarError, WorkBudget, WorkError};

/// A closed rational interval with ordered endpoints.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RationalInterval {
    lower: Rational,
    upper: Rational,
}

impl RationalInterval {
    /// Creates an interval when `lower <= upper`.
    ///
    /// # Errors
    ///
    /// Returns [`IntervalError::ReversedEndpoints`] when the endpoints are
    /// unordered.
    pub fn new(lower: Rational, upper: Rational) -> Result<Self, IntervalError> {
        if lower > upper {
            return Err(IntervalError::ReversedEndpoints);
        }
        Ok(Self { lower, upper })
    }

    /// Creates a singleton interval.
    #[must_use]
    pub fn point(value: Rational) -> Self {
        Self {
            lower: value.clone(),
            upper: value,
        }
    }

    /// Returns the lower endpoint.
    #[must_use]
    pub fn lower(&self) -> &Rational {
        &self.lower
    }

    /// Returns the upper endpoint.
    #[must_use]
    pub fn upper(&self) -> &Rational {
        &self.upper
    }

    /// Returns whether this interval contains zero.
    #[must_use]
    pub fn contains_zero(&self) -> bool {
        !self.lower.numerator().is_positive() && !self.upper.numerator().is_negative()
    }

    /// Adds two closed intervals using exact endpoint arithmetic.
    ///
    /// # Errors
    ///
    /// Returns a scalar resource error when a result exceeds `limits`.
    pub fn checked_add(&self, other: &Self, limits: NumericLimits) -> Result<Self, IntervalError> {
        Ok(Self {
            lower: self.lower.checked_add(&other.lower, limits)?,
            upper: self.upper.checked_add(&other.upper, limits)?,
        })
    }

    /// Subtracts two closed intervals using exact endpoint arithmetic.
    ///
    /// # Errors
    ///
    /// Returns a scalar resource error when a result exceeds `limits`.
    pub fn checked_sub(&self, other: &Self, limits: NumericLimits) -> Result<Self, IntervalError> {
        Ok(Self {
            lower: self.lower.checked_sub(&other.upper, limits)?,
            upper: self.upper.checked_sub(&other.lower, limits)?,
        })
    }

    /// Multiplies two closed intervals using exact endpoint extrema.
    ///
    /// # Errors
    ///
    /// Returns a scalar resource error when a product exceeds `limits`.
    pub fn checked_mul(&self, other: &Self, limits: NumericLimits) -> Result<Self, IntervalError> {
        let products = [
            self.lower.checked_mul(&other.lower, limits)?,
            self.lower.checked_mul(&other.upper, limits)?,
            self.upper.checked_mul(&other.lower, limits)?,
            self.upper.checked_mul(&other.upper, limits)?,
        ];
        let lower = products.iter().min().ok_or(IntervalError::Internal)?;
        let upper = products.iter().max().ok_or(IntervalError::Internal)?;
        Ok(Self {
            lower: lower.clone(),
            upper: upper.clone(),
        })
    }

    /// Divides by an interval that does not contain zero.
    ///
    /// # Errors
    ///
    /// Returns [`IntervalError::DivisionByZeroInterval`] when the divisor
    /// contains zero, or a scalar resource error for bounded arithmetic failure.
    pub fn checked_div(&self, other: &Self, limits: NumericLimits) -> Result<Self, IntervalError> {
        if other.contains_zero() {
            return Err(IntervalError::DivisionByZeroInterval);
        }
        let one = Rational::one(limits)?;
        let reciprocal = Self {
            lower: one.checked_div(&other.upper, limits)?,
            upper: one.checked_div(&other.lower, limits)?,
        };
        let reciprocal = if reciprocal.lower <= reciprocal.upper {
            reciprocal
        } else {
            Self {
                lower: reciprocal.upper,
                upper: reciprocal.lower,
            }
        };
        self.checked_mul(&reciprocal, limits)
    }

    /// Computes a deterministic rational bracket for the square root of this
    /// nonnegative interval.
    ///
    /// The returned endpoints satisfy `lower² <= input.lower` and
    /// `upper² >= input.upper`. Refinement stops after the supplied number of
    /// bisection steps.
    ///
    /// # Errors
    ///
    /// Returns [`IntervalError::NegativeSquareRoot`] if the interval is negative
    /// or [`IntervalError::Budget`] when the shared budget is exhausted.
    pub fn sqrt_bracket(
        &self,
        refinement_steps: u64,
        limits: NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<SqrtBracket, IntervalError> {
        if self.lower < Rational::zero(limits)? {
            return Err(IntervalError::NegativeSquareRoot);
        }
        let (lower, _) = sqrt_rational(&self.lower, refinement_steps, limits, budget)?;
        let (_, upper) = sqrt_rational(&self.upper, refinement_steps, limits, budget)?;
        Ok(SqrtBracket {
            lower,
            upper,
            refinement_steps,
        })
    }
}

/// A conservative square-root enclosure with rational endpoints.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SqrtBracket {
    /// Certified lower bound.
    pub lower: Rational,
    /// Certified upper bound.
    pub upper: Rational,
    /// Number of completed bisection rounds for each endpoint.
    pub refinement_steps: u64,
}

/// Errors produced by exact interval operations.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IntervalError {
    /// Interval lower endpoint exceeds its upper endpoint.
    ReversedEndpoints,
    /// A divisor interval includes zero.
    DivisionByZeroInterval,
    /// Square root was requested for an interval with negative values.
    NegativeSquareRoot,
    /// Shared work budget was exhausted.
    Budget(WorkError),
    /// Scalar arithmetic failed.
    Scalar(ScalarError),
    /// An internal interval invariant could not be established.
    Internal,
}

impl From<ScalarError> for IntervalError {
    fn from(value: ScalarError) -> Self {
        Self::Scalar(value)
    }
}

impl From<WorkError> for IntervalError {
    fn from(value: WorkError) -> Self {
        Self::Budget(value)
    }
}

fn sqrt_rational(
    value: &Rational,
    refinement_steps: u64,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(Rational, Rational), IntervalError> {
    if value.is_zero() {
        let zero = Rational::zero(limits)?;
        return Ok((zero.clone(), zero));
    }
    let numerator = value.numerator().abs();
    let denominator = value.denominator().clone();
    let numerator_root = numerator.sqrt();
    let denominator_root = denominator.sqrt();
    if &numerator_root * &numerator_root == numerator
        && &denominator_root * &denominator_root == denominator
    {
        let exact = Rational::new(numerator_root, denominator_root, limits)?;
        return Ok((exact.clone(), exact));
    }
    let upper_integer = max(numerator, denominator);
    let mut lower = Rational::zero(limits)?;
    let mut upper = Rational::from_integer(upper_integer, limits)?;
    for _ in 0..refinement_steps {
        budget.charge(BudgetKind::SqrtRefinement)?;
        let midpoint = lower
            .checked_add(&upper, limits)?
            .checked_div(&Rational::from_integer(BigInt::from(2), limits)?, limits)?;
        let square = midpoint.checked_mul(&midpoint, limits)?;
        match square.cmp(value) {
            core::cmp::Ordering::Less => lower = midpoint,
            core::cmp::Ordering::Equal => return Ok((midpoint.clone(), midpoint)),
            core::cmp::Ordering::Greater => upper = midpoint,
        }
    }
    Ok((lower, upper))
}
