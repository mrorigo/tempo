// Rust guideline compliant 2026-12-26
use alloc::vec::Vec;

use num_bigint::BigInt;

use crate::{NumericLimits, Rational, ScalarError};

/// Caller-controlled limits for polynomial coefficients and path segments.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct StructureLimits {
    /// Maximum number of coefficients in a power or Bernstein representation.
    pub max_polynomial_coefficients: usize,
    /// Maximum number of ordered segments in a path.
    pub max_path_segments: usize,
}

impl StructureLimits {
    /// Returns conservative structural limits for the initial implementation.
    #[must_use]
    pub const fn spec_default() -> Self {
        Self {
            max_polynomial_coefficients: 1024,
            max_path_segments: 4096,
        }
    }
}

/// A univariate polynomial in ascending power-basis coefficient order.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Polynomial {
    coefficients: Vec<Rational>,
}

impl Polynomial {
    /// Creates a polynomial and removes trailing zero coefficients.
    ///
    /// # Arguments
    ///
    /// * `coefficients` - Power-basis coefficients from constant term upward.
    ///
    /// An empty coefficient vector represents the zero polynomial.
    #[must_use]
    pub fn new(mut coefficients: Vec<Rational>) -> Self {
        while coefficients.last().is_some_and(Rational::is_zero) {
            coefficients.pop();
        }
        Self { coefficients }
    }

    /// Creates a power-basis polynomial after checking its input coefficient count.
    ///
    /// The count is checked before trailing zero coefficients are removed, so a
    /// caller cannot bypass the input allocation bound with a padded vector.
    ///
    /// # Errors
    ///
    /// Returns [`PolyError::CoefficientLimitExceeded`] when the supplied vector
    /// is larger than the caller's configured bound.
    pub fn new_bounded(
        coefficients: Vec<Rational>,
        structure_limits: StructureLimits,
    ) -> Result<Self, PolyError> {
        if coefficients.len() > structure_limits.max_polynomial_coefficients {
            return Err(PolyError::CoefficientLimitExceeded {
                supplied: coefficients.len(),
                maximum: structure_limits.max_polynomial_coefficients,
            });
        }
        Ok(Self::new(coefficients))
    }

    /// Returns the polynomial degree, or `None` for the zero polynomial.
    #[must_use]
    pub fn degree(&self) -> Option<usize> {
        self.coefficients.len().checked_sub(1)
    }

    /// Returns the power-basis coefficients in ascending order.
    #[must_use]
    pub fn coefficients(&self) -> &[Rational] {
        &self.coefficients
    }

    /// Evaluates this polynomial with exact Horner evaluation.
    ///
    /// # Errors
    ///
    /// Returns a scalar error when any arithmetic operation exceeds `limits`.
    pub fn evaluate(&self, x: &Rational, limits: NumericLimits) -> Result<Rational, PolyError> {
        let mut result = Rational::zero(limits)?;
        for coefficient in self.coefficients.iter().rev() {
            result = result
                .checked_mul(x, limits)?
                .checked_add(coefficient, limits)?;
        }
        Ok(result)
    }

    /// Differentiates the polynomial with respect to its variable.
    ///
    /// # Errors
    ///
    /// Returns a scalar error if a derivative coefficient exceeds `limits`.
    pub fn derivative(&self, limits: NumericLimits) -> Result<Self, PolyError> {
        let coefficients = self
            .coefficients
            .iter()
            .enumerate()
            .skip(1)
            .map(|(degree, coefficient)| {
                Ok::<Rational, PolyError>(
                    coefficient.checked_mul(&integer(degree, limits)?, limits)?,
                )
            })
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Self::new(coefficients))
    }

    /// Adds two polynomials coefficient-wise.
    ///
    /// # Errors
    ///
    /// Returns a scalar error if a result coefficient exceeds `limits`.
    pub fn checked_add(&self, other: &Self, limits: NumericLimits) -> Result<Self, PolyError> {
        let length = self.coefficients.len().max(other.coefficients.len());
        let zero = Rational::zero(limits)?;
        let mut result = Vec::with_capacity(length);
        for index in 0..length {
            let left = self.coefficients.get(index).unwrap_or(&zero);
            let right = other.coefficients.get(index).unwrap_or(&zero);
            result.push(left.checked_add(right, limits)?);
        }
        Ok(Self::new(result))
    }

    /// Subtracts two polynomials coefficient-wise.
    ///
    /// # Errors
    ///
    /// Returns a scalar error if a result coefficient exceeds `limits`.
    pub fn checked_sub(&self, other: &Self, limits: NumericLimits) -> Result<Self, PolyError> {
        let negative = Self::new(
            other
                .coefficients
                .iter()
                .map(|coefficient| coefficient.checked_neg(limits))
                .collect::<Result<Vec<_>, _>>()?,
        );
        self.checked_add(&negative, limits)
    }

    /// Multiplies two polynomials by exact convolution.
    ///
    /// # Errors
    ///
    /// Returns a scalar error if a product or accumulated coefficient exceeds
    /// `limits`.
    pub fn checked_mul(&self, other: &Self, limits: NumericLimits) -> Result<Self, PolyError> {
        if self.coefficients.is_empty() || other.coefficients.is_empty() {
            return Ok(Self::new(Vec::new()));
        }
        let length = self
            .coefficients
            .len()
            .checked_add(other.coefficients.len())
            .and_then(|sum| sum.checked_sub(1))
            .ok_or(PolyError::DegreeOverflow)?;
        let zero = Rational::zero(limits)?;
        let mut result = alloc::vec![zero; length];
        for (left_index, left) in self.coefficients.iter().enumerate() {
            for (right_index, right) in other.coefficients.iter().enumerate() {
                let index = left_index + right_index;
                result[index] =
                    result[index].checked_add(&left.checked_mul(right, limits)?, limits)?;
            }
        }
        Ok(Self::new(result))
    }

    /// Composes this polynomial with an inner polynomial.
    ///
    /// # Errors
    ///
    /// Returns a scalar error if any exact intermediate exceeds `limits`.
    pub fn compose(&self, inner: &Self, limits: NumericLimits) -> Result<Self, PolyError> {
        let mut result = Self::new(Vec::new());
        for coefficient in self.coefficients.iter().rev() {
            result = result.checked_mul(inner, limits)?;
            result = result.checked_add(&Self::new(alloc::vec![coefficient.clone()]), limits)?;
        }
        Ok(result)
    }

    /// Restricts the polynomial to `[from, to]` and maps that range onto
    /// `[0, 1]` exactly.
    ///
    /// # Errors
    ///
    /// Returns [`PolyError::InvalidRestriction`] for an empty, reversed, or
    /// out-of-range interval, or a scalar resource error.
    pub fn restrict(
        &self,
        from: &Rational,
        to: &Rational,
        limits: NumericLimits,
    ) -> Result<Self, PolyError> {
        check_unit_parameter(from, limits)?;
        check_unit_parameter(to, limits)?;
        if from >= to {
            return Err(PolyError::InvalidRestriction);
        }
        let width = to.checked_sub(from, limits)?;
        let affine = Self::new(alloc::vec![from.clone(), width]);
        self.compose(&affine, limits)
    }

    /// Converts the polynomial to Bernstein form over the unit interval.
    ///
    /// The requested degree must be at least the power-basis degree. Degree
    /// elevation is exact.
    ///
    /// # Errors
    ///
    /// Returns [`PolyError::DegreeTooSmall`] or a scalar resource error.
    pub fn to_bernstein(
        &self,
        degree: usize,
        limits: NumericLimits,
    ) -> Result<BernsteinPolynomial, PolyError> {
        if self.degree().is_some_and(|actual| actual > degree) {
            return Err(PolyError::DegreeTooSmall);
        }
        if self.coefficients.is_empty() {
            return Ok(BernsteinPolynomial::new(alloc::vec![
                Rational::zero(limits)?;
                degree.checked_add(1).ok_or(PolyError::DegreeOverflow)?
            ]));
        }
        let mut controls = Vec::with_capacity(degree + 1);
        for k in 0..=degree {
            let mut value = Rational::zero(limits)?;
            for i in 0..=k.min(self.coefficients.len().saturating_sub(1)) {
                let ratio = binomial_ratio(k, i, degree, i, limits)?;
                value = value
                    .checked_add(&self.coefficients[i].checked_mul(&ratio, limits)?, limits)?;
            }
            controls.push(value);
        }
        Ok(BernsteinPolynomial { controls })
    }
}

/// A polynomial represented by Bernstein control coefficients on `[0, 1]`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BernsteinPolynomial {
    controls: Vec<Rational>,
}

impl BernsteinPolynomial {
    /// Creates a Bernstein polynomial from its control coefficients.
    #[must_use]
    pub fn new(controls: Vec<Rational>) -> Self {
        Self { controls }
    }

    /// Creates a Bernstein polynomial after checking its control count.
    ///
    /// # Errors
    ///
    /// Returns [`PolyError::CoefficientLimitExceeded`] when the supplied vector
    /// is larger than the caller's configured bound.
    pub fn new_bounded(
        controls: Vec<Rational>,
        structure_limits: StructureLimits,
    ) -> Result<Self, PolyError> {
        if controls.len() > structure_limits.max_polynomial_coefficients {
            return Err(PolyError::CoefficientLimitExceeded {
                supplied: controls.len(),
                maximum: structure_limits.max_polynomial_coefficients,
            });
        }
        Ok(Self::new(controls))
    }

    /// Returns the control coefficients.
    #[must_use]
    pub fn controls(&self) -> &[Rational] {
        &self.controls
    }

    /// Returns the polynomial degree, or `None` when no controls are supplied.
    #[must_use]
    pub fn degree(&self) -> Option<usize> {
        self.controls.len().checked_sub(1)
    }

    /// Evaluates this polynomial using exact de Casteljau interpolation.
    ///
    /// # Errors
    ///
    /// Returns [`PolyError::ParameterOutOfRange`] outside the unit interval or a
    /// scalar resource error.
    pub fn evaluate(&self, t: &Rational, limits: NumericLimits) -> Result<Rational, PolyError> {
        check_unit_parameter(t, limits)?;
        if self.controls.is_empty() {
            return Ok(Rational::zero(limits)?);
        }
        let one = Rational::one(limits)?;
        let complement = one.checked_sub(t, limits)?;
        let mut work = self.controls.clone();
        while work.len() > 1 {
            work = work
                .windows(2)
                .map(|pair| {
                    pair[0]
                        .checked_mul(&complement, limits)?
                        .checked_add(&pair[1].checked_mul(t, limits)?, limits)
                })
                .collect::<Result<Vec<_>, _>>()?;
        }
        Ok(work.remove(0))
    }

    /// Splits the polynomial at an exact parameter into left and right pieces.
    ///
    /// # Errors
    ///
    /// Returns [`PolyError::ParameterOutOfRange`] outside `[0, 1]` or a scalar
    /// resource error.
    pub fn split(&self, t: &Rational, limits: NumericLimits) -> Result<(Self, Self), PolyError> {
        check_unit_parameter(t, limits)?;
        if self.controls.is_empty() {
            return Ok((Self::new(Vec::new()), Self::new(Vec::new())));
        }
        let one = Rational::one(limits)?;
        let complement = one.checked_sub(t, limits)?;
        let mut row = self.controls.clone();
        let mut left = Vec::with_capacity(row.len());
        let mut right = Vec::with_capacity(row.len());
        left.push(row[0].clone());
        right.push(row[row.len() - 1].clone());
        while row.len() > 1 {
            row = row
                .windows(2)
                .map(|pair| {
                    pair[0]
                        .checked_mul(&complement, limits)?
                        .checked_add(&pair[1].checked_mul(t, limits)?, limits)
                })
                .collect::<Result<Vec<_>, _>>()?;
            left.push(row[0].clone());
            right.push(row[row.len() - 1].clone());
        }
        right.reverse();
        Ok((Self::new(left), Self::new(right)))
    }

    /// Restricts Bernstein controls to a positive subinterval of `[0, 1]`.
    ///
    /// # Errors
    ///
    /// Returns [`PolyError::InvalidRestriction`] for an empty, reversed, or
    /// out-of-range interval, or a scalar resource error.
    pub fn restrict(
        &self,
        from: &Rational,
        to: &Rational,
        limits: NumericLimits,
    ) -> Result<Self, PolyError> {
        check_unit_parameter(from, limits)?;
        check_unit_parameter(to, limits)?;
        if from >= to {
            return Err(PolyError::InvalidRestriction);
        }
        let mut restricted = self.clone();
        if to < &Rational::one(limits)? {
            restricted = restricted.split(to, limits)?.0;
        }
        if !from.is_zero() {
            let local = from.checked_div(to, limits)?;
            restricted = restricted.split(&local, limits)?.1;
        }
        Ok(restricted)
    }

    /// Elevates this polynomial's Bernstein degree without changing its value.
    ///
    /// # Errors
    ///
    /// Returns a scalar resource error if any exact coefficient exceeds
    /// `limits`.
    pub fn elevate_degree(&self, limits: NumericLimits) -> Result<Self, PolyError> {
        if self.controls.is_empty() {
            return Ok(Self::new(Vec::new()));
        }
        let degree = self.controls.len() - 1;
        let elevated_degree = degree.checked_add(1).ok_or(PolyError::DegreeOverflow)?;
        let denominator = integer(elevated_degree, limits)?;
        let one = Rational::one(limits)?;
        let mut elevated = Vec::with_capacity(elevated_degree + 1);
        elevated.push(self.controls[0].clone());
        for index in 1..=degree {
            let weight = integer(index, limits)?.checked_div(&denominator, limits)?;
            let complement = one.checked_sub(&weight, limits)?;
            elevated.push(
                self.controls[index - 1]
                    .checked_mul(&weight, limits)?
                    .checked_add(
                        &self.controls[index].checked_mul(&complement, limits)?,
                        limits,
                    )?,
            );
        }
        elevated.push(self.controls[degree].clone());
        Ok(Self::new(elevated))
    }

    /// Returns the exact Bernstein control hull.
    #[must_use]
    pub fn hull(&self) -> Option<(&Rational, &Rational)> {
        let minimum = self.controls.iter().min()?;
        let maximum = self.controls.iter().max()?;
        Some((minimum, maximum))
    }

    /// Converts this Bernstein polynomial to ascending power-basis form.
    ///
    /// # Errors
    ///
    /// Returns a scalar resource error when a coefficient exceeds `limits`.
    pub fn to_power(&self, limits: NumericLimits) -> Result<Polynomial, PolyError> {
        let degree = self.controls.len().saturating_sub(1);
        let mut result = alloc::vec![Rational::zero(limits)?; self.controls.len()];
        for (k, control) in self.controls.iter().enumerate() {
            let scale = big_integer(BigInt::from(binomial(degree, k)?), limits)?;
            for j in 0..=degree - k {
                let sign = if j % 2 == 0 { 1_i8 } else { -1_i8 };
                let factor = big_integer(BigInt::from(binomial(degree - k, j)?), limits)?
                    .checked_mul(&integer_signed(sign, limits)?, limits)?
                    .checked_mul(&scale, limits)?;
                let index = k + j;
                result[index] =
                    result[index].checked_add(&control.checked_mul(&factor, limits)?, limits)?;
            }
        }
        Ok(Polynomial::new(result))
    }
}

/// Errors produced by exact polynomial operations.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PolyError {
    /// A polynomial representation exceeds its configured coefficient count.
    CoefficientLimitExceeded {
        /// Number of supplied coefficients or controls.
        supplied: usize,
        /// Configured maximum number of coefficients or controls.
        maximum: usize,
    },
    /// A polynomial was requested at a degree below its actual degree.
    DegreeTooSmall,
    /// A Bernstein parameter lies outside `[0, 1]`.
    ParameterOutOfRange,
    /// A polynomial restriction is empty, reversed, or outside `[0, 1]`.
    InvalidRestriction,
    /// Polynomial degree arithmetic overflowed `usize`.
    DegreeOverflow,
    /// The scalar operation exceeded a numeric bound.
    Scalar(ScalarError),
}

impl From<ScalarError> for PolyError {
    fn from(value: ScalarError) -> Self {
        Self::Scalar(value)
    }
}

fn check_unit_parameter(value: &Rational, limits: NumericLimits) -> Result<(), PolyError> {
    if value < &Rational::zero(limits)? || value > &Rational::one(limits)? {
        return Err(PolyError::ParameterOutOfRange);
    }
    Ok(())
}

fn integer(value: usize, limits: NumericLimits) -> Result<Rational, PolyError> {
    big_integer(BigInt::from(value), limits)
}

fn big_integer(value: BigInt, limits: NumericLimits) -> Result<Rational, PolyError> {
    Ok(Rational::from_integer(value, limits)?)
}

fn integer_signed(value: i8, limits: NumericLimits) -> Result<Rational, PolyError> {
    Ok(Rational::from_integer(BigInt::from(value), limits)?)
}

fn binomial_ratio(
    top_n: usize,
    top_k: usize,
    bottom_n: usize,
    bottom_k: usize,
    limits: NumericLimits,
) -> Result<Rational, PolyError> {
    let numerator = BigInt::from(binomial(top_n, top_k)?);
    let denominator = BigInt::from(binomial(bottom_n, bottom_k)?);
    Ok(Rational::new(numerator, denominator, limits)?)
}

fn binomial(n: usize, k: usize) -> Result<u128, PolyError> {
    let k = k.min(n.saturating_sub(k));
    (1..=k).try_fold(1_u128, |value, index| {
        value
            .checked_mul((n + 1 - index) as u128)
            .map(|product| product / index as u128)
            .ok_or(PolyError::Scalar(ScalarError::RawLimitExceeded))
    })
}
