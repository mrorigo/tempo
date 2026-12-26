// Rust guideline compliant 2026-12-26
use alloc::string::String;

use core::cmp::Ordering;
use num_bigint::BigInt;
use num_integer::Integer;
use num_rational::BigRational;
use num_traits::{One, Signed, Zero};

/// Resource limits for canonical rational construction and arithmetic.
///
/// Input values use `max_input_component_bits`; intermediate normalized values
/// use `max_intermediate_component_bits`. Raw arithmetic products are checked
/// against `max_raw_component_bits` before normalization. Limits are explicit
/// because bounded exact arithmetic can fail without making a rounded result.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct NumericLimits {
    /// Maximum bit length of each input numerator and denominator.
    pub max_input_component_bits: u16,
    /// Maximum bit length of each normalized arithmetic result component.
    pub max_intermediate_component_bits: u16,
    /// Maximum bit length of a raw arithmetic temporary component.
    pub max_raw_component_bits: u16,
}

impl NumericLimits {
    /// Returns the specification's initial numeric policy.
    ///
    /// Inputs are limited to 64 bits and normalized intermediate components to
    /// 512 bits. Raw temporaries are limited to 1024 bits to bound cross-products
    /// before reduction.
    #[must_use]
    pub const fn spec_default() -> Self {
        Self {
            max_input_component_bits: 64,
            max_intermediate_component_bits: 512,
            max_raw_component_bits: 1024,
        }
    }

    fn validate(self) -> Result<Self, ScalarError> {
        if self.max_input_component_bits == 0
            || self.max_intermediate_component_bits == 0
            || self.max_raw_component_bits == 0
            || self.max_input_component_bits > self.max_raw_component_bits
            || self.max_intermediate_component_bits > self.max_raw_component_bits
        {
            return Err(ScalarError::InvalidNumericLimits);
        }
        Ok(self)
    }
}

/// A reduced rational with a positive denominator.
///
/// The representation is backed by arbitrary-precision integers, but all
/// construction and arithmetic is checked against a caller-supplied policy.
/// Zero is always represented as `0/1`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Rational(BigRational);

impl PartialOrd for Rational {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Rational {
    fn cmp(&self, other: &Self) -> Ordering {
        self.0.cmp(&other.0)
    }
}

impl Rational {
    /// Constructs and reduces a rational from signed integer components.
    ///
    /// # Arguments
    ///
    /// * `numerator` - Signed numerator.
    /// * `denominator` - Nonzero signed denominator.
    /// * `limits` - Resource limits applied before and after reduction.
    ///
    /// # Errors
    ///
    /// Returns an error for a zero denominator, invalid limits, or components
    /// exceeding the configured input or raw temporary bounds.
    pub fn new(
        numerator: BigInt,
        denominator: BigInt,
        limits: NumericLimits,
    ) -> Result<Self, ScalarError> {
        let limits = limits.validate()?;
        if denominator.is_zero() {
            return Err(ScalarError::ZeroDenominator);
        }
        if bit_len(&numerator) > u64::from(limits.max_input_component_bits)
            || bit_len(&denominator) > u64::from(limits.max_input_component_bits)
        {
            return Err(ScalarError::InputLimitExceeded);
        }
        Self::normalize(numerator, denominator, limits, false)
    }

    /// Constructs a rational integer under the supplied numeric policy.
    ///
    /// # Arguments
    ///
    /// * `value` - Integer value.
    /// * `limits` - Resource limits applied to the input.
    ///
    /// # Errors
    ///
    /// Returns an error when the limits are invalid or the value is too large.
    pub fn from_integer(value: BigInt, limits: NumericLimits) -> Result<Self, ScalarError> {
        Self::new(value, BigInt::one(), limits)
    }

    /// Returns the canonical numerator.
    #[must_use]
    pub fn numerator(&self) -> &BigInt {
        self.0.numer()
    }

    /// Returns the canonical positive denominator.
    #[must_use]
    pub fn denominator(&self) -> &BigInt {
        self.0.denom()
    }

    /// Returns whether this rational is zero.
    #[must_use]
    pub fn is_zero(&self) -> bool {
        self.0.is_zero()
    }

    /// Returns the nonnegative magnitude of this rational within the supplied
    /// result bound.
    ///
    /// # Errors
    ///
    /// Returns an error if limits are invalid or the result exceeds the
    /// configured normalized bound.
    pub fn checked_abs(&self, limits: NumericLimits) -> Result<Self, ScalarError> {
        if self.numerator().is_negative() {
            self.checked_neg(limits)
        } else {
            Self::normalize(
                self.numerator().clone(),
                self.denominator().clone(),
                limits.validate()?,
                true,
            )
        }
    }

    /// Returns the canonical `numerator/denominator` representation.
    #[must_use]
    pub fn canonical_string(&self) -> String {
        alloc::format!("{}/{}", self.numerator(), self.denominator())
    }

    /// Adds two rationals with checked raw and normalized component sizes.
    ///
    /// # Arguments
    ///
    /// * `other` - Addend.
    /// * `limits` - Resource limits for this operation.
    ///
    /// # Errors
    ///
    /// Returns an error if limits are invalid or an intermediate/result exceeds
    /// its configured bound.
    pub fn checked_add(&self, other: &Self, limits: NumericLimits) -> Result<Self, ScalarError> {
        let limits = limits.validate()?;
        ensure_raw_bound(
            bit_len(self.numerator())
                .max(bit_len(other.numerator()))
                .saturating_add(bit_len(self.denominator()).max(bit_len(other.denominator())))
                .saturating_add(1),
            limits,
        )?;
        ensure_raw_bound(
            bit_len(self.denominator()).saturating_add(bit_len(other.denominator())),
            limits,
        )?;
        let numerator =
            self.numerator() * other.denominator() + other.numerator() * self.denominator();
        let denominator = self.denominator() * other.denominator();
        Self::normalize(numerator, denominator, limits, true)
    }

    /// Multiplies two rationals with checked raw and normalized component sizes.
    ///
    /// # Arguments
    ///
    /// * `other` - Factor.
    /// * `limits` - Resource limits for this operation.
    ///
    /// # Errors
    ///
    /// Returns an error if limits are invalid or an intermediate/result exceeds
    /// its configured bound.
    pub fn checked_mul(&self, other: &Self, limits: NumericLimits) -> Result<Self, ScalarError> {
        let limits = limits.validate()?;
        ensure_raw_bound(
            bit_len(self.numerator()).saturating_add(bit_len(other.numerator())),
            limits,
        )?;
        ensure_raw_bound(
            bit_len(self.denominator()).saturating_add(bit_len(other.denominator())),
            limits,
        )?;
        let numerator = self.numerator() * other.numerator();
        let denominator = self.denominator() * other.denominator();
        Self::normalize(numerator, denominator, limits, true)
    }

    /// Subtracts two rationals with checked raw and normalized component sizes.
    ///
    /// # Arguments
    ///
    /// * `other` - Subtrahend.
    /// * `limits` - Resource limits for this operation.
    ///
    /// # Errors
    ///
    /// Returns an error when the operation exceeds a configured numeric bound.
    pub fn checked_sub(&self, other: &Self, limits: NumericLimits) -> Result<Self, ScalarError> {
        let negative = Self(-other.0.clone());
        self.checked_add(&negative, limits)
    }

    /// Divides by a nonzero rational with checked raw and normalized sizes.
    ///
    /// # Arguments
    ///
    /// * `other` - Nonzero divisor.
    /// * `limits` - Resource limits for this operation.
    ///
    /// # Errors
    ///
    /// Returns [`ScalarError::ZeroDenominator`] for a zero divisor or an error
    /// when a configured numeric bound is exceeded.
    pub fn checked_div(&self, other: &Self, limits: NumericLimits) -> Result<Self, ScalarError> {
        if other.is_zero() {
            return Err(ScalarError::ZeroDenominator);
        }
        let limits = limits.validate()?;
        ensure_raw_bound(
            bit_len(self.numerator()).saturating_add(bit_len(other.denominator())),
            limits,
        )?;
        ensure_raw_bound(
            bit_len(self.denominator()).saturating_add(bit_len(other.numerator())),
            limits,
        )?;
        let numerator = self.numerator() * other.denominator();
        let denominator = self.denominator() * other.numerator();
        Self::normalize(numerator, denominator, limits, true)
    }

    /// Returns the exact additive inverse within the supplied result bound.
    ///
    /// # Arguments
    ///
    /// * `limits` - Resource limits for the result.
    ///
    /// # Errors
    ///
    /// Returns an error if limits are invalid or the result exceeds the
    /// configured normalized bound.
    pub fn checked_neg(&self, limits: NumericLimits) -> Result<Self, ScalarError> {
        Self::normalize(
            -self.numerator(),
            self.denominator().clone(),
            limits.validate()?,
            true,
        )
    }

    /// Returns an exact zero under the supplied numeric policy.
    ///
    /// # Errors
    ///
    /// Returns an error if the numeric policy is invalid.
    pub fn zero(limits: NumericLimits) -> Result<Self, ScalarError> {
        Self::from_integer(BigInt::zero(), limits)
    }

    /// Returns an exact one under the supplied numeric policy.
    ///
    /// # Errors
    ///
    /// Returns an error if the numeric policy is invalid.
    pub fn one(limits: NumericLimits) -> Result<Self, ScalarError> {
        Self::from_integer(BigInt::one(), limits)
    }

    fn normalize(
        mut numerator: BigInt,
        mut denominator: BigInt,
        limits: NumericLimits,
        intermediate: bool,
    ) -> Result<Self, ScalarError> {
        if denominator.is_zero() {
            return Err(ScalarError::ZeroDenominator);
        }
        let raw_limit = u64::from(limits.max_raw_component_bits);
        if bit_len(&numerator) > raw_limit || bit_len(&denominator) > raw_limit {
            return Err(ScalarError::RawLimitExceeded);
        }
        if denominator.is_negative() {
            numerator = -numerator;
            denominator = -denominator;
        }
        let gcd = numerator.gcd(&denominator);
        numerator /= &gcd;
        denominator /= gcd;
        let component_limit = if intermediate {
            limits.max_intermediate_component_bits
        } else {
            limits.max_input_component_bits
        };
        if bit_len(&numerator) > u64::from(component_limit)
            || bit_len(&denominator) > u64::from(component_limit)
        {
            return Err(if intermediate {
                ScalarError::IntermediateLimitExceeded
            } else {
                ScalarError::InputLimitExceeded
            });
        }
        Ok(Self(BigRational::new(numerator, denominator)))
    }
}

/// Errors produced by exact scalar construction and arithmetic.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ScalarError {
    /// The denominator was zero.
    ZeroDenominator,
    /// One or more configured numeric limits were inconsistent or zero.
    InvalidNumericLimits,
    /// An input component exceeded its configured bit limit.
    InputLimitExceeded,
    /// A raw arithmetic temporary exceeded its configured bit limit.
    RawLimitExceeded,
    /// A normalized arithmetic result exceeded its configured bit limit.
    IntermediateLimitExceeded,
}

fn ensure_raw_bound(bits: u64, limits: NumericLimits) -> Result<(), ScalarError> {
    if bits > u64::from(limits.max_raw_component_bits) {
        return Err(ScalarError::RawLimitExceeded);
    }
    Ok(())
}

fn bit_len(value: &BigInt) -> u64 {
    value.magnitude().bits()
}
