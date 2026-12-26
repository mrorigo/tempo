// Rust guideline compliant 2026-12-26
use num_traits::Signed;

use crate::{NumericLimits, Rational, TrajectoryError};

/// Signed longitudinal travel direction for a differential-drive translation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DriveDirection {
    /// Vehicle moves along its body heading.
    Forward,
    /// Vehicle moves opposite its body heading.
    Reverse,
}

/// Symmetric per-wheel angular speed, acceleration, and jerk magnitude limits.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct WheelLimits {
    /// Maximum absolute left wheel angular speed.
    pub left_speed: Rational,
    /// Maximum absolute right wheel angular speed.
    pub right_speed: Rational,
    /// Maximum absolute left wheel angular acceleration.
    pub left_acceleration: Rational,
    /// Maximum absolute right wheel angular acceleration.
    pub right_acceleration: Rational,
    /// Maximum absolute left wheel angular jerk.
    pub left_jerk: Rational,
    /// Maximum absolute right wheel angular jerk.
    pub right_jerk: Rational,
}

impl WheelLimits {
    /// Validates that every wheel magnitude limit is strictly positive.
    ///
    /// # Errors
    ///
    /// Returns [`TrajectoryError::NonPositiveLimit`] for zero or negative
    /// limits.
    pub fn validate(&self) -> Result<(), TrajectoryError> {
        if [
            &self.left_speed,
            &self.right_speed,
            &self.left_acceleration,
            &self.right_acceleration,
            &self.left_jerk,
            &self.right_jerk,
        ]
        .iter()
        .any(|value| value.numerator().is_negative() || value.is_zero())
        {
            return Err(TrajectoryError::NonPositiveLimit);
        }
        Ok(())
    }
}

/// Optional signed longitudinal velocity, acceleration, and jerk intervals.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct LongitudinalLimits {
    /// Signed axle velocity interval.
    pub velocity: crate::SignedLimit,
    /// Signed axle acceleration interval.
    pub acceleration: crate::SignedLimit,
    /// Signed axle jerk interval.
    pub jerk: crate::SignedLimit,
}

/// Conservative squared wheel-rate bounds for one scheduled phase.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct WheelPhaseBounds {
    /// Scheduled phase index, including holds and rotations.
    pub phase: usize,
    /// Upper bound for left wheel angular speed squared.
    pub left_speed_squared: Rational,
    /// Upper bound for right wheel angular speed squared.
    pub right_speed_squared: Rational,
    /// Upper bound for left wheel angular acceleration squared.
    pub left_acceleration_squared: Rational,
    /// Upper bound for right wheel angular acceleration squared.
    pub right_acceleration_squared: Rational,
    /// Upper bound for left wheel angular jerk squared.
    pub left_jerk_squared: Rational,
    /// Upper bound for right wheel angular jerk squared.
    pub right_jerk_squared: Rational,
}

/// Wheel quantity named by a continuous wheel-limit witness.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WheelQuantity {
    /// Wheel angular speed.
    Speed,
    /// Wheel angular acceleration.
    Acceleration,
    /// Wheel angular jerk.
    Jerk,
}

/// Wheel named by a continuous wheel-limit witness.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WheelSide {
    /// Left wheel.
    Left,
    /// Right wheel.
    Right,
}

/// Positive geometry parameters for an ideal differential-drive vehicle.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DifferentialDrive {
    /// Distance between wheel contact centers, in length units.
    pub track_width: Rational,
    /// Wheel radius, in length units.
    pub wheel_radius: Rational,
}

impl DifferentialDrive {
    /// Creates differential-drive geometry with strictly positive dimensions.
    ///
    /// # Arguments
    ///
    /// * `track_width` - Positive distance between wheel contact centers.
    /// * `wheel_radius` - Positive wheel radius.
    ///
    /// # Errors
    ///
    /// Returns [`TrajectoryError::NonPositiveDriveGeometry`] when either
    /// dimension is zero or negative.
    pub fn new(track_width: Rational, wheel_radius: Rational) -> Result<Self, TrajectoryError> {
        if track_width.numerator().is_negative()
            || track_width.is_zero()
            || wheel_radius.numerator().is_negative()
            || wheel_radius.is_zero()
        {
            return Err(TrajectoryError::NonPositiveDriveGeometry);
        }
        Ok(Self {
            track_width,
            wheel_radius,
        })
    }

    /// Converts signed axle speed and angular rates to exact wheel rates.
    ///
    /// The sign convention is `left = (v - b*omega/2)/r` and
    /// `right = (v + b*omega/2)/r`. Reverse travel uses negative `v`; a
    /// positive counterclockwise spin produces a negative left and positive
    /// right wheel rate.
    ///
    /// # Arguments
    ///
    /// * `longitudinal` - Signed speed, acceleration, and jerk at the axle.
    /// * `angular` - Angular speed, acceleration, and jerk.
    /// * `limits` - Exact arithmetic resource policy.
    ///
    /// # Errors
    ///
    /// Returns a scalar arithmetic error when a result exceeds `limits`.
    pub fn wheel_kinematics(
        &self,
        longitudinal: &DerivativeTriplet,
        angular: &DerivativeTriplet,
        limits: NumericLimits,
    ) -> Result<WheelKinematics, TrajectoryError> {
        let half_track = self.track_width.checked_div(
            &Rational::from_integer(2.into(), limits).map_err(TrajectoryError::Scalar)?,
            limits,
        )?;
        let left = wheel_triplet(
            longitudinal,
            angular,
            &half_track,
            &self.wheel_radius,
            false,
            limits,
        )?;
        let right = wheel_triplet(
            longitudinal,
            angular,
            &half_track,
            &self.wheel_radius,
            true,
            limits,
        )?;
        Ok(WheelKinematics { left, right })
    }
}

/// Exact value, first derivative, and second derivative of a scalar motion.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DerivativeTriplet {
    /// Value: speed, acceleration, or jerk depending on the quantity.
    pub value: Rational,
    /// First derivative of `value`.
    pub derivative: Rational,
    /// Second derivative of `value`.
    pub second_derivative: Rational,
}

/// Exact wheel speed, acceleration, and jerk triplets.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct WheelKinematics {
    /// Left wheel angular derivatives in radians per second powers.
    pub left: DerivativeTriplet,
    /// Right wheel angular derivatives in radians per second powers.
    pub right: DerivativeTriplet,
}

fn wheel_triplet(
    longitudinal: &DerivativeTriplet,
    angular: &DerivativeTriplet,
    half_track: &Rational,
    wheel_radius: &Rational,
    add_turn: bool,
    limits: NumericLimits,
) -> Result<DerivativeTriplet, TrajectoryError> {
    let combine = |linear: &Rational, turn: &Rational| {
        let turn = half_track.checked_mul(turn, limits)?;
        let axle_rate = if add_turn {
            linear.checked_add(&turn, limits)?
        } else {
            linear.checked_sub(&turn, limits)?
        };
        axle_rate
            .checked_div(wheel_radius, limits)
            .map_err(TrajectoryError::Scalar)
    };
    Ok(DerivativeTriplet {
        value: combine(&longitudinal.value, &angular.value)?,
        derivative: combine(&longitudinal.derivative, &angular.derivative)?,
        second_derivative: combine(&longitudinal.second_derivative, &angular.second_derivative)?,
    })
}
