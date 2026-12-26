// Rust guideline compliant 2026-12-26
use alloc::string::String;

use num_bigint::BigInt;
use num_traits::Signed;

use crate::{NumericLimits, Rational};

/// A caller-defined right-handed Cartesian frame identity.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct FrameId(String);

impl FrameId {
    /// Creates a nonempty frame identity.
    ///
    /// # Arguments
    ///
    /// * `value` - Stable caller-defined frame name.
    ///
    /// # Errors
    ///
    /// Returns [`UnitError::EmptyFrame`] when the name is empty or whitespace.
    pub fn new(value: String) -> Result<Self, UnitError> {
        if value.trim().is_empty() {
            return Err(UnitError::EmptyFrame);
        }
        Ok(Self(value))
    }

    /// Returns the frame name.
    #[must_use]
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// A declared unit used for all planar coordinates in one request.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum LengthUnit {
    /// Meter.
    Meter,
    /// Millimeter.
    Millimeter,
    /// Foot.
    Foot,
    /// Inch.
    Inch,
}

/// A positive exact number of physical seconds per trajectory tick.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TickScale(Rational);

impl TickScale {
    /// Creates a tick scale from a positive rational value.
    ///
    /// # Arguments
    ///
    /// * `seconds_per_tick` - Exact positive number of seconds represented by
    ///   one tick.
    /// * `limits` - Numeric limits used to validate the rational value.
    ///
    /// # Errors
    ///
    /// Returns [`UnitError::NonPositiveTickScale`] for zero or negative values,
    /// or [`UnitError::Scalar`] when rational validation fails.
    pub fn new(
        numerator: BigInt,
        denominator: BigInt,
        limits: NumericLimits,
    ) -> Result<Self, UnitError> {
        let value = Rational::new(numerator, denominator, limits).map_err(UnitError::Scalar)?;
        if !value.numerator().is_positive() {
            return Err(UnitError::NonPositiveTickScale);
        }
        Ok(Self(value))
    }

    /// Returns the exact number of seconds per tick.
    #[must_use]
    pub fn seconds_per_tick(&self) -> &Rational {
        &self.0
    }
}

/// Errors produced while validating frame and time units.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum UnitError {
    /// A frame identity was empty or only whitespace.
    EmptyFrame,
    /// A tick scale was zero or negative.
    NonPositiveTickScale,
    /// Rational construction failed.
    Scalar(crate::ScalarError),
}
