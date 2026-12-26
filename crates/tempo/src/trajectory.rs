// Rust guideline compliant 2026-12-26
use alloc::{boxed::Box, vec::Vec};

use num_bigint::BigInt;
use num_traits::Signed;

use crate::{
    BernsteinPolynomial, BudgetKind, GeometryError, NumericLimits, Path, Point2, PolyError,
    Polynomial, Rational, ScalarError, TickScale, WorkBudget,
};

/// A nonzero rational planar direction vector.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Direction2 {
    /// Horizontal component.
    pub x: Rational,
    /// Vertical component.
    pub y: Rational,
}

impl Direction2 {
    /// Creates a direction after rejecting the zero vector.
    ///
    /// # Errors
    ///
    /// Returns [`TrajectoryError::ZeroDirection`] for `(0, 0)`.
    pub fn new(x: Rational, y: Rational) -> Result<Self, TrajectoryError> {
        if x.is_zero() && y.is_zero() {
            return Err(TrajectoryError::ZeroDirection);
        }
        Ok(Self { x, y })
    }
}

/// Positive translational and angular magnitude limits.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct MotionLimits {
    /// Maximum linear speed in length units per second.
    pub linear_speed: Rational,
    /// Maximum linear acceleration in length units per second squared.
    pub linear_acceleration: Rational,
    /// Maximum linear jerk in length units per second cubed.
    pub linear_jerk: Rational,
    /// Maximum angular speed in radians per second.
    pub angular_speed: Rational,
    /// Maximum angular acceleration in radians per second squared.
    pub angular_acceleration: Rational,
    /// Maximum angular jerk in radians per second cubed.
    pub angular_jerk: Rational,
}

impl MotionLimits {
    /// Validates that every required magnitude limit is strictly positive.
    ///
    /// # Errors
    ///
    /// Returns [`TrajectoryError::NonPositiveLimit`] for zero or negative limits.
    pub fn validate(&self) -> Result<(), TrajectoryError> {
        if [
            &self.linear_speed,
            &self.linear_acceleration,
            &self.linear_jerk,
            &self.angular_speed,
            &self.angular_acceleration,
            &self.angular_jerk,
        ]
        .iter()
        .any(|value| !value.numerator().is_positive())
        {
            return Err(TrajectoryError::NonPositiveLimit);
        }
        Ok(())
    }
}

/// A closed signed rational interval that includes zero.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct SignedLimit {
    lower: Rational,
    upper: Rational,
}

impl SignedLimit {
    /// Creates a finite signed limit interval containing zero.
    ///
    /// # Errors
    ///
    /// Returns [`TrajectoryError::InvalidSignedLimit`] when the interval is
    /// reversed or does not contain zero.
    pub fn new(
        lower: Rational,
        upper: Rational,
        limits: NumericLimits,
    ) -> Result<Self, TrajectoryError> {
        let zero = Rational::zero(limits)?;
        if lower > upper || lower > zero || upper < zero {
            return Err(TrajectoryError::InvalidSignedLimit);
        }
        Ok(Self { lower, upper })
    }

    /// Returns the inclusive lower bound.
    #[must_use]
    pub const fn lower(&self) -> &Rational {
        &self.lower
    }

    /// Returns the inclusive upper bound.
    #[must_use]
    pub const fn upper(&self) -> &Rational {
        &self.upper
    }
}

/// Signed world-axis velocity, acceleration, and jerk limits.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct AxisLimits {
    /// Signed x velocity limit.
    pub velocity_x: SignedLimit,
    /// Signed y velocity limit.
    pub velocity_y: SignedLimit,
    /// Signed x acceleration limit.
    pub acceleration_x: SignedLimit,
    /// Signed y acceleration limit.
    pub acceleration_y: SignedLimit,
    /// Signed x jerk limit.
    pub jerk_x: SignedLimit,
    /// Signed y jerk limit.
    pub jerk_y: SignedLimit,
}

/// Cartesian axis named by an exact signed-limit witness.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CoordinateAxis {
    /// World-frame x coordinate.
    X,
    /// World-frame y coordinate.
    Y,
}

/// Derivative order named by an exact signed-limit witness.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AxisQuantity {
    /// Linear velocity component.
    Velocity,
    /// Linear acceleration component.
    Acceleration,
    /// Linear jerk component.
    Jerk,
}

/// A translation phase over one full original path segment.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TranslationPhase {
    /// Original path segment index.
    pub segment: usize,
    /// Monotone progress law in Bernstein form over normalized phase time.
    pub progress: BernsteinPolynomial,
    /// Positive duration measured in the trajectory's ticks.
    pub duration_ticks: Rational,
}

/// Affine rational direction-vector heading over one translation phase.
///
/// The vector is interpolated from `start` to `end` using the phase progress
/// polynomial and normalized only when interpreted as an orientation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct HeadingLaw {
    /// Nonzero rational direction at progress zero.
    pub start: Direction2,
    /// Nonzero rational direction at progress one.
    pub end: Direction2,
}

/// Explicit stationary occupancy at a path endpoint or segment knot.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct HoldPhase {
    /// Path knot where the hold occurs; `None` is the route start.
    pub after_segment: Option<usize>,
    /// Positive duration measured in the trajectory's ticks.
    pub duration_ticks: Rational,
    /// Constant nonzero rational heading during the hold.
    pub heading: Direction2,
}

/// Explicit rest-to-rest in-place rotation at a path endpoint or segment knot.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct RotatePhase {
    /// Path knot where rotation occurs; `None` is the route start.
    pub after_segment: Option<usize>,
    /// Affine rational direction-vector rotation law.
    pub heading_law: HeadingLaw,
    /// Monotone rest-to-rest progress law over normalized phase time.
    pub progress: BernsteinPolynomial,
    /// Positive duration measured in the trajectory's ticks.
    pub duration_ticks: Rational,
}

/// Stop requirement at an annotated path knot.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum KnotStopPolicy {
    /// A stop is permitted but not required.
    Allowed,
    /// Translation must be at rest at this knot.
    Required,
    /// Translation must pass through this knot with nonzero velocity.
    Forbidden,
}

/// Caller-supplied stop and turn policy for one path knot.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct KnotConstraint {
    /// Path knot; `None` is the route start, `Some(i)` follows segment `i`.
    pub after_segment: Option<usize>,
    /// Whether a stop is allowed, required, or forbidden at the knot.
    pub stop_policy: KnotStopPolicy,
    /// Whether an explicit in-place turn is authorized at the knot.
    pub turn_allowed: bool,
}

impl HeadingLaw {
    /// Creates a constant direction law.
    #[must_use]
    pub fn constant(direction: Direction2) -> Self {
        Self {
            start: direction.clone(),
            end: direction,
        }
    }

    /// Validates that affine interpolation never reaches the zero vector.
    ///
    /// # Arguments
    ///
    /// * `limits` - Exact arithmetic resource policy.
    ///
    /// # Errors
    ///
    /// Returns [`TrajectoryError::InvalidHeadingLaw`] for a zero endpoint or
    /// antipodal collinear endpoints, whose affine interpolation crosses zero.
    pub fn validate(&self, limits: NumericLimits) -> Result<(), TrajectoryError> {
        if heading_law_is_nonzero(self, limits)? {
            Ok(())
        } else {
            Err(TrajectoryError::InvalidHeadingLaw)
        }
    }
}

/// Selects the one-sided jerk value at a phase boundary.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BoundarySide {
    /// State/jerk from the phase before the boundary.
    Left,
    /// State/jerk from the phase after the boundary.
    Right,
}

/// A candidate trajectory consisting of ordered translation phases.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Trajectory {
    path: Path,
    heading: Direction2,
    tick_scale: TickScale,
    phases: Vec<TranslationPhase>,
    heading_laws: Vec<HeadingLaw>,
    holds: Vec<HoldPhase>,
    rotations: Vec<RotatePhase>,
    knot_constraints: Vec<KnotConstraint>,
}

impl Trajectory {
    /// Creates an immutable candidate from exact path and phase data.
    ///
    /// This constructor does not imply certification. Pass the candidate to
    /// [`verify_trajectory`] before authorizing any use that requires a proof.
    #[must_use]
    pub fn new(
        path: Path,
        heading: Direction2,
        tick_scale: TickScale,
        phases: Vec<TranslationPhase>,
    ) -> Self {
        let heading_laws = alloc::vec![HeadingLaw::constant(heading.clone()); phases.len()];
        Self::new_with_phases(path, heading, heading_laws, Vec::new(), tick_scale, phases)
    }

    /// Creates a candidate with one affine heading law for each phase.
    ///
    /// A law interpolates its rational direction vectors using that phase's
    /// progress. The verifier rejects an interpolation that crosses the zero
    /// vector. The law count must equal the translation phase count for a
    /// candidate to be certifiable.
    ///
    /// # Arguments
    ///
    /// * `path` - Original ordered path geometry.
    /// * `heading` - Reference direction retained for compatibility and export
    ///   identity checks.
    /// * `heading_laws` - One affine direction law per phase.
    /// * `tick_scale` - Exact physical duration represented by one tick.
    /// * `phases` - Ordered progress laws and durations.
    #[must_use]
    pub fn new_with_heading_laws(
        path: Path,
        heading: Direction2,
        heading_laws: Vec<HeadingLaw>,
        tick_scale: TickScale,
        phases: Vec<TranslationPhase>,
    ) -> Self {
        Self::new_with_phases(path, heading, heading_laws, Vec::new(), tick_scale, phases)
    }

    /// Creates a candidate with affine headings and explicit stationary holds.
    ///
    /// A hold with `after_segment: None` occupies the route start. A hold with
    /// `Some(i)` occupies the knot after segment `i`; each knot may have at most
    /// one hold. Holds are explicit and preserve their fixed duration during
    /// movement dilation.
    ///
    /// # Arguments
    ///
    /// * `path` - Original ordered path geometry.
    /// * `heading` - Initial reference direction.
    /// * `heading_laws` - One affine direction law per translation phase.
    /// * `holds` - Explicit stationary intervals at path knots.
    /// * `tick_scale` - Exact physical duration represented by one tick.
    /// * `phases` - Ordered translation progress laws and durations.
    #[must_use]
    pub fn new_with_phases(
        path: Path,
        heading: Direction2,
        heading_laws: Vec<HeadingLaw>,
        holds: Vec<HoldPhase>,
        tick_scale: TickScale,
        phases: Vec<TranslationPhase>,
    ) -> Self {
        Self::new_with_stationary_phases(
            path,
            heading,
            heading_laws,
            holds,
            Vec::new(),
            tick_scale,
            phases,
        )
    }

    /// Creates a candidate with translations, fixed holds, and rotations.
    ///
    /// Holds and rotations may not occupy the same knot. A rotation is
    /// authorized by its explicit presence and must connect at-rest adjacent
    /// translations with exact heading endpoints.
    ///
    /// # Arguments
    ///
    /// * `path` - Original ordered path geometry.
    /// * `heading` - Initial reference direction.
    /// * `heading_laws` - One affine heading law per translation.
    /// * `holds` - Explicit stationary intervals at path knots.
    /// * `rotations` - Explicit rest-to-rest angular intervals at path knots.
    /// * `tick_scale` - Exact physical duration represented by one tick.
    /// * `phases` - Ordered translation progress laws and durations.
    #[must_use]
    pub fn new_with_stationary_phases(
        path: Path,
        heading: Direction2,
        heading_laws: Vec<HeadingLaw>,
        holds: Vec<HoldPhase>,
        rotations: Vec<RotatePhase>,
        tick_scale: TickScale,
        phases: Vec<TranslationPhase>,
    ) -> Self {
        Self {
            path,
            heading,
            tick_scale,
            phases,
            heading_laws,
            holds,
            rotations,
            knot_constraints: Vec::new(),
        }
    }

    /// Creates a candidate with explicit knot stop and turn policies.
    ///
    /// When annotations are present, every rotation must have a matching knot
    /// annotation with `turn_allowed: true`. Unannotated knots retain their
    /// prior behavior for stopping; no-stop and mandatory-stop constraints are
    /// applied only at listed knots.
    ///
    /// # Arguments
    ///
    /// * `path` - Original ordered path geometry.
    /// * `heading` - Initial reference direction.
    /// * `heading_laws` - One affine direction law per translation phase.
    /// * `holds` - Explicit stationary intervals at path knots.
    /// * `rotations` - Explicit in-place turns at path knots.
    /// * `knot_constraints` - Ordered stop and turn policies.
    /// * `tick_scale` - Exact physical seconds represented by one tick.
    /// * `phases` - Ordered translation progress laws and durations.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn new_with_knot_constraints(
        path: Path,
        heading: Direction2,
        heading_laws: Vec<HeadingLaw>,
        holds: Vec<HoldPhase>,
        rotations: Vec<RotatePhase>,
        knot_constraints: Vec<KnotConstraint>,
        tick_scale: TickScale,
        phases: Vec<TranslationPhase>,
    ) -> Self {
        let mut candidate = Self::new_with_stationary_phases(
            path,
            heading,
            heading_laws,
            holds,
            rotations,
            tick_scale,
            phases,
        );
        candidate.knot_constraints = knot_constraints;
        candidate
    }

    /// Returns the original ordered spatial path.
    #[must_use]
    pub const fn path(&self) -> &Path {
        &self.path
    }

    /// Returns the reference rational heading direction.
    ///
    /// For phase-specific orientation, inspect [`Trajectory::heading_laws`]
    /// or use [`Trajectory::sample`] to obtain the instantaneous direction.
    #[must_use]
    pub const fn heading(&self) -> &Direction2 {
        &self.heading
    }

    /// Returns the physical seconds represented by one tick.
    #[must_use]
    pub const fn tick_scale(&self) -> &TickScale {
        &self.tick_scale
    }

    /// Returns translation phases in trajectory order.
    #[must_use]
    pub fn phases(&self) -> &[TranslationPhase] {
        &self.phases
    }

    /// Returns the affine heading laws in phase order.
    #[must_use]
    pub fn heading_laws(&self) -> &[HeadingLaw] {
        &self.heading_laws
    }

    /// Returns explicit stationary holds in their supplied order.
    #[must_use]
    pub fn holds(&self) -> &[HoldPhase] {
        &self.holds
    }

    /// Returns explicit rotations in their supplied order.
    #[must_use]
    pub fn rotations(&self) -> &[RotatePhase] {
        &self.rotations
    }

    /// Returns explicit stop and turn policies in knot order.
    #[must_use]
    pub fn knot_constraints(&self) -> &[KnotConstraint] {
        &self.knot_constraints
    }

    /// Returns whether every phase uses the stored constant reference heading.
    #[must_use]
    pub fn has_constant_heading(&self) -> bool {
        self.heading_laws
            .iter()
            .all(|law| law.start == self.heading && law.end == self.heading)
    }

    /// Returns whether the trajectory contains explicit stationary holds.
    #[must_use]
    pub fn has_holds(&self) -> bool {
        !self.holds.is_empty()
    }

    /// Returns whether the trajectory contains explicit in-place rotations.
    #[must_use]
    pub fn has_rotations(&self) -> bool {
        !self.rotations.is_empty()
    }

    /// Returns the exact total duration in ticks.
    ///
    /// # Errors
    ///
    /// Returns a scalar arithmetic error if the sum exceeds `limits`.
    pub fn duration_ticks(&self, limits: NumericLimits) -> Result<Rational, TrajectoryError> {
        self.phases
            .iter()
            .try_fold(Rational::zero(limits)?, |sum, phase| {
                sum.checked_add(&phase.duration_ticks, limits)
                    .map_err(TrajectoryError::Scalar)
            })?
            .checked_add(
                &self
                    .holds
                    .iter()
                    .try_fold(Rational::zero(limits)?, |sum, hold| {
                        sum.checked_add(&hold.duration_ticks, limits)
                            .map_err(TrajectoryError::Scalar)
                    })?,
                limits,
            )
            .and_then(|sum| {
                self.rotations.iter().try_fold(sum, |sum, rotate| {
                    sum.checked_add(&rotate.duration_ticks, limits)
                })
            })
            .map_err(TrajectoryError::Scalar)
    }

    /// Returns the start tick of one translation phase, including earlier holds.
    ///
    /// # Errors
    ///
    /// Returns [`TrajectoryError::InvalidProgress`] for an out-of-range phase
    /// index or a scalar arithmetic error when the accumulated time exceeds
    /// `limits`.
    pub fn translation_start_ticks(
        &self,
        phase_index: usize,
        limits: NumericLimits,
    ) -> Result<Rational, TrajectoryError> {
        if phase_index >= self.phases.len() {
            return Err(TrajectoryError::InvalidProgress);
        }
        let mut start = Rational::zero(limits)?;
        for hold in self
            .holds
            .iter()
            .filter(|hold| hold.after_segment.is_none())
        {
            start = start.checked_add(&hold.duration_ticks, limits)?;
        }
        for rotate in self
            .rotations
            .iter()
            .filter(|rotate| rotate.after_segment.is_none())
        {
            start = start.checked_add(&rotate.duration_ticks, limits)?;
        }
        for (index, phase) in self.phases.iter().enumerate() {
            if index == phase_index {
                return Ok(start);
            }
            start = start.checked_add(&phase.duration_ticks, limits)?;
            for hold in self
                .holds
                .iter()
                .filter(|hold| hold.after_segment == Some(index))
            {
                start = start.checked_add(&hold.duration_ticks, limits)?;
            }
            for rotate in self
                .rotations
                .iter()
                .filter(|rotate| rotate.after_segment == Some(index))
            {
                start = start.checked_add(&rotate.duration_ticks, limits)?;
            }
        }
        Err(TrajectoryError::InvalidProgress)
    }

    fn schedule(&self) -> Vec<ScheduledPhase<'_>> {
        let mut schedule =
            Vec::with_capacity(self.phases.len() + self.holds.len() + self.rotations.len());
        schedule.extend(
            self.holds
                .iter()
                .filter(|hold| hold.after_segment.is_none())
                .map(ScheduledPhase::Hold),
        );
        schedule.extend(
            self.rotations
                .iter()
                .enumerate()
                .filter(|(_, rotate)| rotate.after_segment.is_none())
                .map(|(index, rotate)| ScheduledPhase::Rotate(index, rotate)),
        );
        for (index, phase) in self.phases.iter().enumerate() {
            schedule.push(ScheduledPhase::Translation(index, phase));
            schedule.extend(
                self.holds
                    .iter()
                    .filter(|hold| hold.after_segment == Some(index))
                    .map(ScheduledPhase::Hold),
            );
            schedule.extend(
                self.rotations
                    .iter()
                    .enumerate()
                    .filter(|(_, rotate)| rotate.after_segment == Some(index))
                    .map(|(rotation_index, rotate)| ScheduledPhase::Rotate(rotation_index, rotate)),
            );
        }
        schedule
    }

    fn hold_location(
        &self,
        after_segment: Option<usize>,
        limits: NumericLimits,
    ) -> Result<(usize, Rational, Point2), TrajectoryError> {
        let (segment_index, at_end) = match after_segment {
            Some(index) => (index, true),
            None => (0, false),
        };
        let segment = self
            .path
            .segments()
            .get(segment_index)
            .ok_or(TrajectoryError::InvalidHold)?;
        let point = if at_end {
            segment
                .controls()
                .last()
                .cloned()
                .ok_or(TrajectoryError::InvalidHold)?
        } else {
            segment
                .controls()
                .first()
                .cloned()
                .ok_or(TrajectoryError::InvalidHold)?
        };
        let progress = if at_end {
            Rational::one(limits)?
        } else {
            Rational::zero(limits)?
        };
        Ok((segment_index, progress, point))
    }

    /// Samples exact position and translation derivatives at a tick time.
    ///
    /// At an internal boundary the phase on the right is selected. Jerk is
    /// returned from that selected phase and can differ on the two sides.
    ///
    /// # Errors
    ///
    /// Returns a typed error for times outside the trajectory or arithmetic
    /// resource failure.
    pub fn sample(
        &self,
        at_ticks: &Rational,
        limits: NumericLimits,
    ) -> Result<StateAt, TrajectoryError> {
        self.sample_with_side(at_ticks, BoundarySide::Right, limits)
    }

    /// Samples exact state and derivatives with explicit one-sided boundary
    /// selection.
    ///
    /// Position, velocity, and acceleration must agree at internal joins for a
    /// verified trajectory. Jerk may differ, so callers select `Left` or
    /// `Right` to retrieve the applicable one-sided value.
    ///
    /// # Errors
    ///
    /// Returns a typed error for times outside the trajectory or arithmetic
    /// resource failure.
    pub fn sample_with_side(
        &self,
        at_ticks: &Rational,
        side: BoundarySide,
        limits: NumericLimits,
    ) -> Result<StateAt, TrajectoryError> {
        let total = self.duration_ticks(limits)?;
        if at_ticks < &Rational::zero(limits)? || at_ticks > &total {
            return Err(TrajectoryError::TimeOutOfRange);
        }
        let schedule = self.schedule();
        let mut start = Rational::zero(limits)?;
        for (phase_index, scheduled) in schedule.iter().enumerate() {
            let duration = scheduled.duration_ticks();
            let end = start.checked_add(duration, limits)?;
            let is_last = phase_index + 1 == schedule.len();
            if at_ticks < &end || (at_ticks == &end && (side == BoundarySide::Left || is_last)) {
                if duration <= &Rational::zero(limits)? {
                    return Err(TrajectoryError::NonPositiveDuration);
                }
                let local = at_ticks.checked_sub(&start, limits)?;
                let x = local.checked_div(duration, limits)?;
                return match scheduled {
                    ScheduledPhase::Translation(translation_index, phase) => {
                        let heading_law = self
                            .heading_laws
                            .get(*translation_index)
                            .ok_or(TrajectoryError::InvalidHeadingLaw)?;
                        let polynomials = phase_polynomials(
                            &self.path,
                            phase,
                            heading_law,
                            &self.tick_scale,
                            limits,
                        )?;
                        Ok(StateAt {
                            at_ticks: at_ticks.clone(),
                            phase_index,
                            segment: phase.segment,
                            is_hold: false,
                            is_rotate: false,
                            progress: phase.progress.evaluate(&x, limits)?,
                            position: Point2::new(
                                polynomials.position_x.evaluate(&x, limits)?,
                                polynomials.position_y.evaluate(&x, limits)?,
                            ),
                            velocity_x: polynomials.velocity_x.evaluate(&x, limits)?,
                            velocity_y: polynomials.velocity_y.evaluate(&x, limits)?,
                            acceleration_x: polynomials.acceleration_x.evaluate(&x, limits)?,
                            acceleration_y: polynomials.acceleration_y.evaluate(&x, limits)?,
                            jerk_x: polynomials.jerk_x.evaluate(&x, limits)?,
                            jerk_y: polynomials.jerk_y.evaluate(&x, limits)?,
                            angular_velocity: polynomials.angular.velocity_at(&x, limits)?,
                            angular_acceleration: polynomials
                                .angular
                                .acceleration_at(&x, limits)?,
                            angular_jerk: polynomials.angular.jerk_at(&x, limits)?,
                            heading: Direction2::new(
                                polynomials.heading_x.evaluate(&x, limits)?,
                                polynomials.heading_y.evaluate(&x, limits)?,
                            )?,
                        })
                    }
                    ScheduledPhase::Hold(hold) => {
                        let (segment, progress, position) =
                            self.hold_location(hold.after_segment, limits)?;
                        let zero = Rational::zero(limits)?;
                        Ok(StateAt {
                            at_ticks: at_ticks.clone(),
                            phase_index,
                            segment,
                            is_hold: true,
                            is_rotate: false,
                            progress,
                            position,
                            velocity_x: zero.clone(),
                            velocity_y: zero.clone(),
                            acceleration_x: zero.clone(),
                            acceleration_y: zero.clone(),
                            jerk_x: zero.clone(),
                            jerk_y: zero.clone(),
                            angular_velocity: zero.clone(),
                            angular_acceleration: zero.clone(),
                            angular_jerk: zero,
                            heading: hold.heading.clone(),
                        })
                    }
                    ScheduledPhase::Rotate(_, rotate) => {
                        let (segment, _at, position) =
                            self.hold_location(rotate.after_segment, limits)?;
                        let progress_power = rotate.progress.to_power(limits)?;
                        let seconds = rotate
                            .duration_ticks
                            .checked_mul(self.tick_scale.seconds_per_tick(), limits)?;
                        let heading_law = heading_law_polynomials(
                            &rotate.heading_law,
                            &progress_power,
                            &seconds,
                            limits,
                        )?;
                        let zero = Rational::zero(limits)?;
                        Ok(StateAt {
                            at_ticks: at_ticks.clone(),
                            phase_index,
                            segment,
                            is_hold: false,
                            is_rotate: true,
                            progress: rotate.progress.evaluate(&x, limits)?,
                            position,
                            velocity_x: zero.clone(),
                            velocity_y: zero.clone(),
                            acceleration_x: zero.clone(),
                            acceleration_y: zero.clone(),
                            jerk_x: zero.clone(),
                            jerk_y: zero.clone(),
                            angular_velocity: heading_law.2.velocity_at(&x, limits)?,
                            angular_acceleration: heading_law.2.acceleration_at(&x, limits)?,
                            angular_jerk: heading_law.2.jerk_at(&x, limits)?,
                            heading: Direction2::new(
                                heading_law.0.evaluate(&x, limits)?,
                                heading_law.1.evaluate(&x, limits)?,
                            )?,
                        })
                    }
                };
            }
            start = end;
        }
        Err(TrajectoryError::TimeOutOfRange)
    }
}

/// An exact sampled trajectory state.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct StateAt {
    /// Requested local time in ticks.
    pub at_ticks: Rational,
    /// Selected phase index.
    pub phase_index: usize,
    /// Original path segment index.
    pub segment: usize,
    /// Whether this sample lies in an explicit stationary hold.
    pub is_hold: bool,
    /// Whether this sample lies in an explicit in-place rotation.
    pub is_rotate: bool,
    /// Segment progress parameter.
    pub progress: Rational,
    /// Exact planar position.
    pub position: Point2,
    /// x velocity in length units per second.
    pub velocity_x: Rational,
    /// y velocity in length units per second.
    pub velocity_y: Rational,
    /// x acceleration in length units per second squared.
    pub acceleration_x: Rational,
    /// y acceleration in length units per second squared.
    pub acceleration_y: Rational,
    /// x jerk in length units per second cubed.
    pub jerk_x: Rational,
    /// y jerk in length units per second cubed.
    pub jerk_y: Rational,
    /// Angular velocity in radians per second.
    pub angular_velocity: Rational,
    /// Angular acceleration in radians per second squared.
    pub angular_acceleration: Rational,
    /// Angular jerk in radians per second cubed.
    pub angular_jerk: Rational,
    /// Nonzero rational direction vector at the requested time.
    pub heading: Direction2,
}

enum ScheduledPhase<'a> {
    Translation(usize, &'a TranslationPhase),
    Hold(&'a HoldPhase),
    Rotate(usize, &'a RotatePhase),
}

impl ScheduledPhase<'_> {
    fn duration_ticks(&self) -> &Rational {
        match self {
            Self::Translation(_, phase) => &phase.duration_ticks,
            Self::Hold(phase) => &phase.duration_ticks,
            Self::Rotate(_, phase) => &phase.duration_ticks,
        }
    }
}

/// Exact planar translational velocity and acceleration at a boundary.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BoundaryState {
    /// x velocity in length units per second.
    pub velocity_x: Rational,
    /// y velocity in length units per second.
    pub velocity_y: Rational,
    /// x acceleration in length units per second squared.
    pub acceleration_x: Rational,
    /// y acceleration in length units per second squared.
    pub acceleration_y: Rational,
}

impl BoundaryState {
    /// Returns whether all translational derivatives are exactly zero.
    #[must_use]
    pub fn is_rest(&self) -> bool {
        self.velocity_x.is_zero()
            && self.velocity_y.is_zero()
            && self.acceleration_x.is_zero()
            && self.acceleration_y.is_zero()
    }
}

/// Exact requested start and end translational states.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct BoundaryConditions {
    /// Requested state at local time zero.
    pub start: BoundaryState,
    /// Requested state at the exact final time.
    pub end: BoundaryState,
}

/// Verification configuration for bounded continuous polynomial checks.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct VerificationConfig {
    /// Maximum midpoint subdivision depth per phase and quantity.
    pub max_depth: u32,
}

/// An opaque trajectory returned only after complete supported verification.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CertifiedTrajectory {
    trajectory: Trajectory,
    boundaries: BoundaryConditions,
    model: CertificationModel,
}

/// Kinematic model and limits used to certify one trajectory.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CertificationModel {
    /// Holonomic planar model with magnitude and optional signed axis limits.
    Holonomic(Box<HolonomicCertification>),
    /// Differential-drive model with its verified wheel constraints.
    DifferentialDrive(Box<DifferentialDriveCertification>),
}

/// Limits proved for a holonomic trajectory.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct HolonomicCertification {
    /// Continuous translational and angular magnitude limits.
    pub motion_limits: MotionLimits,
    /// Optional signed world-axis limits also proved for this source.
    pub axis_limits: Option<AxisLimits>,
}

/// Geometry and limits proved for a differential-drive trajectory.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DifferentialDriveCertification {
    /// Continuous translational and angular magnitude limits.
    pub motion_limits: MotionLimits,
    /// Track width and wheel radius used for the proof.
    pub drive: crate::DifferentialDrive,
    /// Direction used by the uniform-direction verification entry point, or
    /// the first translation phase's direction for per-phase verification.
    pub direction: crate::DriveDirection,
    /// Longitudinal direction proved for each translation phase, in phase order.
    pub phase_directions: Vec<crate::DriveDirection>,
    /// Optional signed axle limits proved for every translation phase.
    pub longitudinal_limits: Option<crate::LongitudinalLimits>,
    /// Per-wheel continuous limits used for the proof.
    pub wheel_limits: crate::WheelLimits,
}

impl CertifiedTrajectory {
    /// Returns the verified immutable trajectory.
    #[must_use]
    pub const fn trajectory(&self) -> &Trajectory {
        &self.trajectory
    }

    /// Returns the exact translational boundary states that were verified.
    #[must_use]
    pub const fn boundaries(&self) -> &BoundaryConditions {
        &self.boundaries
    }

    /// Returns the exact kinematic model and limits used for certification.
    #[must_use]
    pub const fn certification_model(&self) -> &CertificationModel {
        &self.model
    }

    /// Returns whether both verified translational endpoints are at rest.
    #[must_use]
    pub fn is_rest_to_rest(&self) -> bool {
        self.boundaries.start.is_rest() && self.boundaries.end.is_rest()
    }
}

/// A continuous-domain verification result.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum VerifyOutcome {
    /// Every supported requested quantity was proven within limits.
    Certified {
        /// Opaque trajectory that passed the verifier.
        trajectory: Box<CertifiedTrajectory>,
        /// Per-phase conservative squared magnitude bounds.
        bounds: Vec<PhaseBounds>,
    },
    /// An exact structural failure or rational witness rejected the candidate.
    Rejected {
        /// Failure evidence.
        reason: VerifyFailure,
    },
    /// Proof work ended without a complete result.
    Undetermined {
        /// Cause of unresolved verification.
        reason: UnknownReason,
        /// Number of completed budget operations by category.
        work: [u64; 4],
    },
}

/// Result of kinematic and continuous wheel-limit verification.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DifferentialDriveVerifyOutcome {
    /// Kinematics and all supported continuous wheel limits were proven.
    Certified {
        /// Opaque trajectory that passed both verifiers.
        trajectory: Box<CertifiedTrajectory>,
        /// Bounds for the ordinary kinematic constraints.
        kinematic_bounds: Vec<PhaseBounds>,
        /// Bounds for both wheel rates on each scheduled phase.
        wheel_bounds: Vec<crate::WheelPhaseBounds>,
    },
    /// A structural condition or exact wheel-limit witness rejected the candidate.
    Rejected {
        /// Failure evidence.
        reason: DifferentialDriveVerifyFailure,
    },
    /// Proof work ended without a complete result.
    Undetermined {
        /// Cause of unresolved verification.
        reason: UnknownReason,
        /// Number of completed budget operations by category.
        work: [u64; 4],
    },
}

/// Failure from differential-drive trajectory verification.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum DifferentialDriveVerifyFailure {
    /// The holonomic kinematic verifier rejected the candidate.
    Kinematics(VerifyFailure),
    /// A translation phase does not have constant heading or moves laterally.
    UnsupportedPhase {
        /// Scheduled phase containing the unsupported motion.
        phase: usize,
    },
    /// The per-phase direction list does not match the translation phase count.
    DirectionCount {
        /// Required number of phase directions.
        expected: usize,
        /// Supplied number of phase directions.
        actual: usize,
    },
    /// A signed longitudinal interval was exceeded at a rational witness.
    LongitudinalLimitExceeded {
        /// Scheduled phase containing the exact witness.
        phase: usize,
        /// Longitudinal derivative order that exceeded its interval.
        quantity: AxisQuantity,
        /// Rational normalized phase time.
        at: Rational,
        /// Exact signed longitudinal value at the witness.
        value: Rational,
        /// Inclusive lower interval limit.
        lower: Rational,
        /// Inclusive upper interval limit.
        upper: Rational,
    },
    /// A continuous wheel magnitude exceeded its configured limit.
    WheelLimitExceeded {
        /// Scheduled phase containing the exact witness.
        phase: usize,
        /// Wheel that exceeded its limit.
        wheel: crate::WheelSide,
        /// Derivative order that exceeded its limit.
        quantity: crate::WheelQuantity,
        /// Rational normalized phase time.
        at: Rational,
        /// Exact squared wheel magnitude at the witness.
        value_squared: Rational,
        /// Exact squared wheel magnitude limit.
        limit_squared: Rational,
    },
    /// A wheel limit is zero or negative.
    InvalidWheelLimits,
    /// Track width or wheel radius is zero or negative.
    InvalidDriveGeometry,
}

/// Conservative squared magnitude bounds for a verified scheduled phase.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PhaseBounds {
    /// Scheduled phase index, including holds and rotations.
    pub phase: usize,
    /// Upper bound for linear speed squared.
    pub speed_squared: Rational,
    /// Upper bound for linear acceleration squared.
    pub acceleration_squared: Rational,
    /// Upper bound for linear jerk squared.
    pub jerk_squared: Rational,
    /// Exact upper bound for angular speed squared.
    pub angular_speed_squared: Rational,
    /// Exact upper bound for angular acceleration squared.
    pub angular_acceleration_squared: Rational,
    /// Exact upper bound for angular jerk squared.
    pub angular_jerk_squared: Rational,
}

/// Exact candidate verification failures.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum VerifyFailure {
    /// Number/order of phases does not cover the original path exactly once.
    PathCoverage,
    /// A phase has a nonpositive duration.
    InvalidDuration { phase: usize },
    /// Progress endpoint or monotonicity contract failed.
    InvalidProgress { phase: usize },
    /// A rational-time witness exceeded a squared magnitude limit.
    LimitViolation {
        /// Phase containing the witness.
        phase: usize,
        /// Quantity that exceeded its limit.
        quantity: KinematicQuantity,
        /// Rational normalized phase time.
        at: Rational,
        /// Exact squared magnitude at the witness.
        value_squared: Rational,
        /// Exact squared magnitude limit.
        limit_squared: Rational,
    },
    /// A rational-time witness exceeded a signed world-axis interval.
    AxisLimitViolation {
        /// Phase containing the witness.
        phase: usize,
        /// World-frame axis being checked.
        axis: CoordinateAxis,
        /// Derivative order being checked.
        quantity: AxisQuantity,
        /// Rational normalized phase time.
        at: Rational,
        /// Exact signed component at the witness.
        value: Rational,
        /// Inclusive lower limit.
        lower: Rational,
        /// Inclusive upper limit.
        upper: Rational,
    },
    /// A signed axle velocity, acceleration, or jerk interval was exceeded.
    LongitudinalLimitViolation {
        /// Scheduled phase containing the exact witness.
        phase: usize,
        /// Longitudinal derivative order that exceeded its interval.
        quantity: AxisQuantity,
        /// Rational normalized phase time.
        at: Rational,
        /// Exact signed longitudinal value at the witness.
        value: Rational,
        /// Inclusive lower interval limit.
        lower: Rational,
        /// Inclusive upper interval limit.
        upper: Rational,
    },
    /// Path geometry contains an unsupported interior cusp.
    UnsupportedInteriorCusp {
        /// Phase containing the cusp.
        phase: usize,
    },
    /// A supported exact structural condition failed.
    Structural(TrajectoryError),
    /// A differential-drive translation phase violated its requested direction
    /// or contains lateral motion.
    UnsupportedDrivePhase {
        /// Scheduled phase containing the unsupported motion.
        phase: usize,
    },
    /// A continuous per-wheel magnitude limit was exceeded.
    WheelLimitViolation {
        /// Scheduled phase containing the exact witness.
        phase: usize,
        /// Wheel that exceeded its limit.
        wheel: crate::WheelSide,
        /// Wheel derivative order that exceeded its limit.
        quantity: crate::WheelQuantity,
        /// Rational normalized phase time.
        at: Rational,
        /// Exact squared wheel magnitude at the witness.
        value_squared: Rational,
        /// Exact squared wheel magnitude limit.
        limit_squared: Rational,
    },
}

/// A quantity checked by the continuous verifier.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum KinematicQuantity {
    /// Translational speed magnitude.
    LinearSpeed,
    /// Translational acceleration magnitude.
    LinearAcceleration,
    /// Translational jerk magnitude.
    LinearJerk,
    /// Angular speed magnitude.
    AngularSpeed,
    /// Angular acceleration magnitude.
    AngularAcceleration,
    /// Angular jerk magnitude.
    AngularJerk,
}

/// Reasons a proof could not be completed.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum UnknownReason {
    /// The configured interval subdivision depth was reached.
    RefinementLimit,
    /// Shared work budget was exhausted.
    BudgetExhausted,
    /// Exact arithmetic exceeded its configured numeric bound.
    NumericLimit,
    /// This stage does not implement the requested vehicle/heading behavior.
    UnsupportedModel,
}

/// Typed candidate construction, sampling, and verification errors.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TrajectoryError {
    /// Heading direction is `(0, 0)`.
    ZeroDirection,
    /// Heading interpolation crosses the zero direction or is missing.
    InvalidHeadingLaw,
    /// Hold location, duration, or knot authorization is invalid.
    InvalidHold,
    /// Rotation location, duration, or endpoint authorization is invalid.
    InvalidRotation,
    /// Knot annotations are duplicated, out of range, or conflict with phases.
    InvalidKnotConstraint,
    /// A mandatory positive magnitude limit is zero or negative.
    NonPositiveLimit,
    /// Differential-drive track width or wheel radius is zero or negative.
    NonPositiveDriveGeometry,
    /// Per-phase differential-drive direction count does not match translation phases.
    InvalidDirectionCount,
    /// A signed interval is reversed or does not contain zero.
    InvalidSignedLimit,
    /// A requested sample lies outside `[0, duration]`.
    TimeOutOfRange,
    /// Phase duration is zero or negative.
    NonPositiveDuration,
    /// Required exact progress properties did not hold.
    InvalidProgress,
    /// Scalar arithmetic failed.
    Scalar(ScalarError),
    /// Polynomial arithmetic failed.
    Polynomial(PolyError),
    /// Geometry evaluation failed.
    Geometry(GeometryError),
    /// Adjacent phases do not have matching position, velocity, and acceleration.
    DiscontinuousJoin,
    /// Exact requested start or end state does not match the candidate.
    BoundaryStateMismatch,
}

impl From<ScalarError> for TrajectoryError {
    fn from(value: ScalarError) -> Self {
        Self::Scalar(value)
    }
}

impl From<PolyError> for TrajectoryError {
    fn from(value: PolyError) -> Self {
        Self::Polynomial(value)
    }
}

impl From<GeometryError> for TrajectoryError {
    fn from(value: GeometryError) -> Self {
        Self::Geometry(value)
    }
}

/// Independently verifies path coverage and continuous holonomic limits.
///
/// Translation and explicit stationary phases use exact heading laws and
/// continuous rational or polynomial bounds. Use
/// [`verify_differential_drive_trajectory`] to add supported wheel checks.
pub fn verify_trajectory(
    candidate: &Trajectory,
    motion_limits: &MotionLimits,
    config: VerificationConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> VerifyOutcome {
    let zero = match Rational::zero(limits) {
        Ok(value) => value,
        Err(_) => {
            return VerifyOutcome::Undetermined {
                reason: UnknownReason::NumericLimit,
                work: budget.usage(),
            };
        }
    };
    let rest = BoundaryState {
        velocity_x: zero.clone(),
        velocity_y: zero.clone(),
        acceleration_x: zero.clone(),
        acceleration_y: zero,
    };
    let boundaries = BoundaryConditions {
        start: rest.clone(),
        end: rest,
    };
    verify_trajectory_with_boundaries(
        candidate,
        motion_limits,
        &boundaries,
        config,
        limits,
        budget,
    )
}

/// Verifies straight fixed-heading differential-drive motion and in-place spins.
///
/// Translating phases must have a constant heading and zero lateral velocity.
/// Curved tangent-following phases are reported as unsupported until their
/// algebraic wheel-rate expressions are implemented. Wheel magnitude bounds are
/// proved continuously for both wheels over every scheduled phase.
///
/// # Arguments
///
/// * `candidate` - Exact path and phase candidate.
/// * `motion_limits` - Translational and angular limits.
/// * `drive` - Positive track width and wheel radius.
/// * `direction` - Longitudinal direction applied to every translation phase.
/// * `wheel_limits` - Positive per-wheel speed, acceleration, and jerk limits.
/// * `config` - Continuous proof subdivision policy.
/// * `limits` - Exact arithmetic resource policy.
/// * `budget` - Shared finite proof-work budget.
///
/// # Returns
///
/// Returns a certified trajectory only when both the ordinary kinematic
/// verifier and continuous wheel-limit proofs succeed.
#[allow(clippy::too_many_arguments)]
pub fn verify_differential_drive_trajectory(
    candidate: &Trajectory,
    motion_limits: &MotionLimits,
    drive: &crate::DifferentialDrive,
    direction: crate::DriveDirection,
    wheel_limits: &crate::WheelLimits,
    config: VerificationConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> DifferentialDriveVerifyOutcome {
    let directions = alloc::vec![direction; candidate.phases.len()];
    verify_differential_drive_trajectory_with_phase_directions(
        candidate,
        motion_limits,
        drive,
        &directions,
        wheel_limits,
        config,
        limits,
        budget,
    )
}

/// Verifies a differential-drive candidate with an explicit direction per translation phase.
///
/// Every moving phase must be straight and match its declared forward or reverse
/// direction. Holds and explicit spins retain their existing semantics. The
/// direction list must contain exactly one entry for each translation phase.
/// This supports paths whose requested travel direction changes between
/// separately stopped phases without allowing the verifier to choose a
/// direction on the caller's behalf.
///
/// # Errors
///
/// This function returns outcomes rather than `Result`; malformed direction
/// counts are represented by [`DifferentialDriveVerifyFailure::DirectionCount`].
#[allow(clippy::too_many_arguments)]
pub fn verify_differential_drive_trajectory_with_phase_directions(
    candidate: &Trajectory,
    motion_limits: &MotionLimits,
    drive: &crate::DifferentialDrive,
    directions: &[crate::DriveDirection],
    wheel_limits: &crate::WheelLimits,
    config: VerificationConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> DifferentialDriveVerifyOutcome {
    verify_differential_drive_trajectory_with_phase_directions_and_longitudinal_limits(
        candidate,
        motion_limits,
        drive,
        directions,
        wheel_limits,
        None,
        config,
        limits,
        budget,
    )
}

/// Verifies phase directions, wheel magnitudes, and optional signed axle limits.
///
/// Signed longitudinal intervals are proven continuously for translation
/// velocity, acceleration, and jerk. Holds and spins have zero axle motion.
#[allow(clippy::too_many_arguments)]
pub fn verify_differential_drive_trajectory_with_phase_directions_and_longitudinal_limits(
    candidate: &Trajectory,
    motion_limits: &MotionLimits,
    drive: &crate::DifferentialDrive,
    directions: &[crate::DriveDirection],
    wheel_limits: &crate::WheelLimits,
    longitudinal_limits: Option<&crate::LongitudinalLimits>,
    config: VerificationConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> DifferentialDriveVerifyOutcome {
    if directions.len() != candidate.phases.len() {
        return drive_rejected(DifferentialDriveVerifyFailure::DirectionCount {
            expected: candidate.phases.len(),
            actual: directions.len(),
        });
    }
    if wheel_limits.validate().is_err() {
        return DifferentialDriveVerifyOutcome::Rejected {
            reason: DifferentialDriveVerifyFailure::InvalidWheelLimits,
        };
    }
    if crate::DifferentialDrive::new(drive.track_width.clone(), drive.wheel_radius.clone()).is_err()
    {
        return DifferentialDriveVerifyOutcome::Rejected {
            reason: DifferentialDriveVerifyFailure::InvalidDriveGeometry,
        };
    }
    let (mut trajectory, kinematic_bounds) =
        match verify_trajectory(candidate, motion_limits, config, limits, budget) {
            VerifyOutcome::Certified { trajectory, bounds } => (trajectory, bounds),
            VerifyOutcome::Rejected { reason } => {
                return DifferentialDriveVerifyOutcome::Rejected {
                    reason: DifferentialDriveVerifyFailure::Kinematics(reason),
                };
            }
            VerifyOutcome::Undetermined { reason, work } => {
                return DifferentialDriveVerifyOutcome::Undetermined { reason, work };
            }
        };
    let zero = match Rational::zero(limits) {
        Ok(value) => value,
        Err(_) => {
            return DifferentialDriveVerifyOutcome::Undetermined {
                reason: UnknownReason::NumericLimit,
                work: budget.usage(),
            };
        }
    };
    let two = match Rational::from_integer(2.into(), limits) {
        Ok(value) => value,
        Err(_) => {
            return DifferentialDriveVerifyOutcome::Undetermined {
                reason: UnknownReason::NumericLimit,
                work: budget.usage(),
            };
        }
    };
    let half_track = match drive.track_width.checked_div(&two, limits) {
        Ok(value) => value,
        Err(_) => {
            return DifferentialDriveVerifyOutcome::Undetermined {
                reason: UnknownReason::NumericLimit,
                work: budget.usage(),
            };
        }
    };
    let mut wheel_bounds = Vec::with_capacity(
        candidate.phases.len() + candidate.holds.len() + candidate.rotations.len(),
    );
    for (scheduled_index, scheduled) in candidate.schedule().iter().enumerate() {
        let bound = match scheduled {
            ScheduledPhase::Translation(translation_index, phase) => {
                let Some(law) = candidate.heading_laws.get(*translation_index) else {
                    return drive_rejected(DifferentialDriveVerifyFailure::UnsupportedPhase {
                        phase: scheduled_index,
                    });
                };
                match directions_match(&law.start, &law.end, limits) {
                    Ok(true) => {}
                    Ok(false) => {
                        return drive_rejected(DifferentialDriveVerifyFailure::UnsupportedPhase {
                            phase: scheduled_index,
                        });
                    }
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                }
                let polynomials = match phase_polynomials(
                    &candidate.path,
                    phase,
                    law,
                    &candidate.tick_scale,
                    limits,
                ) {
                    Ok(value) => value,
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                };
                let lateral = match polynomials
                    .velocity_x
                    .checked_mul(&Polynomial::new(alloc::vec![law.start.y.clone()]), limits)
                    .and_then(|value| {
                        value.checked_sub(
                            &polynomials.velocity_y.checked_mul(
                                &Polynomial::new(alloc::vec![law.start.x.clone()]),
                                limits,
                            )?,
                            limits,
                        )
                    }) {
                    Ok(value) => value,
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                };
                if lateral
                    .coefficients()
                    .iter()
                    .any(|coefficient| !coefficient.is_zero())
                {
                    return drive_rejected(DifferentialDriveVerifyFailure::UnsupportedPhase {
                        phase: scheduled_index,
                    });
                }
                let longitudinal = match polynomials
                    .velocity_x
                    .checked_mul(&Polynomial::new(alloc::vec![law.start.x.clone()]), limits)
                    .and_then(|value| {
                        value.checked_add(
                            &polynomials.velocity_y.checked_mul(
                                &Polynomial::new(alloc::vec![law.start.y.clone()]),
                                limits,
                            )?,
                            limits,
                        )
                    }) {
                    Ok(value) => value,
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                };
                let longitudinal_bernstein =
                    match longitudinal.to_bernstein(longitudinal.degree().unwrap_or(0), limits) {
                        Ok(value) => value,
                        Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                    };
                if let Some(longitudinal_limits) = longitudinal_limits {
                    let acceleration = match longitudinal_projection(
                        &polynomials.acceleration_x,
                        &polynomials.acceleration_y,
                        &law.start,
                        limits,
                    )
                    .and_then(|value| {
                        value
                            .to_bernstein(value.degree().unwrap_or(0), limits)
                            .map_err(TrajectoryError::Polynomial)
                    }) {
                        Ok(value) => value,
                        Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                    };
                    let jerk = match longitudinal_projection(
                        &polynomials.jerk_x,
                        &polynomials.jerk_y,
                        &law.start,
                        limits,
                    )
                    .and_then(|value| {
                        value
                            .to_bernstein(value.degree().unwrap_or(0), limits)
                            .map_err(TrajectoryError::Polynomial)
                    }) {
                        Ok(value) => value,
                        Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                    };
                    for (polynomial, interval, quantity) in [
                        (
                            &longitudinal_bernstein,
                            &longitudinal_limits.velocity,
                            AxisQuantity::Velocity,
                        ),
                        (
                            &acceleration,
                            &longitudinal_limits.acceleration,
                            AxisQuantity::Acceleration,
                        ),
                        (&jerk, &longitudinal_limits.jerk, AxisQuantity::Jerk),
                    ] {
                        match prove_signed_drive_cell(
                            polynomial,
                            interval,
                            scheduled_index,
                            quantity,
                            0,
                            config.max_depth,
                            limits,
                            budget,
                        ) {
                            Ok(()) => {}
                            Err(error) => return drive_error(error, budget),
                        }
                    }
                }
                let Some(direction) = directions.get(*translation_index) else {
                    return drive_rejected(DifferentialDriveVerifyFailure::DirectionCount {
                        expected: candidate.phases.len(),
                        actual: directions.len(),
                    });
                };
                let direction_matches = match direction {
                    crate::DriveDirection::Forward => longitudinal_bernstein
                        .controls()
                        .iter()
                        .all(|control| control >= &zero),
                    crate::DriveDirection::Reverse => longitudinal_bernstein
                        .controls()
                        .iter()
                        .all(|control| control <= &zero),
                };
                if !direction_matches {
                    return drive_rejected(DifferentialDriveVerifyFailure::UnsupportedPhase {
                        phase: scheduled_index,
                    });
                }
                let speed_squared =
                    match sum_squares(&polynomials.velocity_x, &polynomials.velocity_y, limits) {
                        Ok(value) => value,
                        Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                    };
                let acceleration_squared = match sum_squares(
                    &polynomials.acceleration_x,
                    &polynomials.acceleration_y,
                    limits,
                ) {
                    Ok(value) => value,
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                };
                let jerk_squared =
                    match sum_squares(&polynomials.jerk_x, &polynomials.jerk_y, limits) {
                        Ok(value) => value,
                        Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                    };
                let left_speed = match prove_linear_wheel_bound(
                    &speed_squared,
                    &drive.wheel_radius,
                    &wheel_limits.left_speed,
                    scheduled_index,
                    crate::WheelSide::Left,
                    crate::WheelQuantity::Speed,
                    config,
                    limits,
                    budget,
                ) {
                    Ok(value) => value,
                    Err(error) => return drive_error(error, budget),
                };
                let right_speed = match prove_linear_wheel_bound(
                    &speed_squared,
                    &drive.wheel_radius,
                    &wheel_limits.right_speed,
                    scheduled_index,
                    crate::WheelSide::Right,
                    crate::WheelQuantity::Speed,
                    config,
                    limits,
                    budget,
                ) {
                    Ok(value) => value,
                    Err(error) => return drive_error(error, budget),
                };
                let left_acceleration = match prove_linear_wheel_bound(
                    &acceleration_squared,
                    &drive.wheel_radius,
                    &wheel_limits.left_acceleration,
                    scheduled_index,
                    crate::WheelSide::Left,
                    crate::WheelQuantity::Acceleration,
                    config,
                    limits,
                    budget,
                ) {
                    Ok(value) => value,
                    Err(error) => return drive_error(error, budget),
                };
                let right_acceleration = match prove_linear_wheel_bound(
                    &acceleration_squared,
                    &drive.wheel_radius,
                    &wheel_limits.right_acceleration,
                    scheduled_index,
                    crate::WheelSide::Right,
                    crate::WheelQuantity::Acceleration,
                    config,
                    limits,
                    budget,
                ) {
                    Ok(value) => value,
                    Err(error) => return drive_error(error, budget),
                };
                let left_jerk = match prove_linear_wheel_bound(
                    &jerk_squared,
                    &drive.wheel_radius,
                    &wheel_limits.left_jerk,
                    scheduled_index,
                    crate::WheelSide::Left,
                    crate::WheelQuantity::Jerk,
                    config,
                    limits,
                    budget,
                ) {
                    Ok(value) => value,
                    Err(error) => return drive_error(error, budget),
                };
                let right_jerk = match prove_linear_wheel_bound(
                    &jerk_squared,
                    &drive.wheel_radius,
                    &wheel_limits.right_jerk,
                    scheduled_index,
                    crate::WheelSide::Right,
                    crate::WheelQuantity::Jerk,
                    config,
                    limits,
                    budget,
                ) {
                    Ok(value) => value,
                    Err(error) => return drive_error(error, budget),
                };
                crate::WheelPhaseBounds {
                    phase: scheduled_index,
                    left_speed_squared: left_speed,
                    right_speed_squared: right_speed,
                    left_acceleration_squared: left_acceleration,
                    right_acceleration_squared: right_acceleration,
                    left_jerk_squared: left_jerk,
                    right_jerk_squared: right_jerk,
                }
            }
            ScheduledPhase::Hold(_) => crate::WheelPhaseBounds {
                phase: scheduled_index,
                left_speed_squared: zero.clone(),
                right_speed_squared: zero.clone(),
                left_acceleration_squared: zero.clone(),
                right_acceleration_squared: zero.clone(),
                left_jerk_squared: zero.clone(),
                right_jerk_squared: zero.clone(),
            },
            ScheduledPhase::Rotate(_, rotate) => {
                let progress = match rotate.progress.to_power(limits) {
                    Ok(value) => value,
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                };
                let seconds = match rotate
                    .duration_ticks
                    .checked_mul(candidate.tick_scale.seconds_per_tick(), limits)
                {
                    Ok(value) => value,
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                };
                let angular =
                    match heading_law_polynomials(&rotate.heading_law, &progress, &seconds, limits)
                    {
                        Ok(value) => value.2,
                        Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                    };
                let scale = match drive.wheel_radius.checked_div(&half_track, limits) {
                    Ok(value) => value,
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                };
                let inverse_scale = match half_track.checked_div(&drive.wheel_radius, limits) {
                    Ok(value) => value,
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                };
                let scale_squared = match inverse_scale.checked_mul(&inverse_scale, limits) {
                    Ok(value) => value,
                    Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                };
                let angular_limits = [
                    (
                        &wheel_limits.left_speed,
                        crate::WheelSide::Left,
                        crate::WheelQuantity::Speed,
                    ),
                    (
                        &wheel_limits.right_speed,
                        crate::WheelSide::Right,
                        crate::WheelQuantity::Speed,
                    ),
                    (
                        &wheel_limits.left_acceleration,
                        crate::WheelSide::Left,
                        crate::WheelQuantity::Acceleration,
                    ),
                    (
                        &wheel_limits.right_acceleration,
                        crate::WheelSide::Right,
                        crate::WheelQuantity::Acceleration,
                    ),
                    (
                        &wheel_limits.left_jerk,
                        crate::WheelSide::Left,
                        crate::WheelQuantity::Jerk,
                    ),
                    (
                        &wheel_limits.right_jerk,
                        crate::WheelSide::Right,
                        crate::WheelQuantity::Jerk,
                    ),
                ];
                let mut results = Vec::with_capacity(6);
                for (limit, wheel, quantity) in angular_limits {
                    let scaled_limit = match limit.checked_mul(&scale, limits) {
                        Ok(value) => value,
                        Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                    };
                    let (numerator, denominator) = match quantity {
                        crate::WheelQuantity::Speed => {
                            (&angular.velocity_numerator, &angular.velocity_denominator)
                        }
                        crate::WheelQuantity::Acceleration => (
                            &angular.acceleration_numerator,
                            &angular.acceleration_denominator,
                        ),
                        crate::WheelQuantity::Jerk => {
                            (&angular.jerk_numerator, &angular.jerk_denominator)
                        }
                    };
                    if let Err(error) = prove_rational_upper_bound(
                        numerator,
                        denominator,
                        &scaled_limit,
                        scheduled_index,
                        wheel_quantity(quantity),
                        config.max_depth,
                        limits,
                        budget,
                    ) {
                        return drive_error(
                            map_drive_proof_error(
                                error,
                                scheduled_index,
                                wheel,
                                quantity,
                                &scale_squared,
                                limits,
                            ),
                            budget,
                        );
                    }
                    match limit.checked_mul(limit, limits) {
                        Ok(value) => results.push(value),
                        Err(_) => return drive_unknown(UnknownReason::NumericLimit, budget),
                    }
                }
                crate::WheelPhaseBounds {
                    phase: scheduled_index,
                    left_speed_squared: results[0].clone(),
                    right_speed_squared: results[1].clone(),
                    left_acceleration_squared: results[2].clone(),
                    right_acceleration_squared: results[3].clone(),
                    left_jerk_squared: results[4].clone(),
                    right_jerk_squared: results[5].clone(),
                }
            }
        };
        wheel_bounds.push(bound);
    }
    trajectory.model =
        CertificationModel::DifferentialDrive(Box::new(DifferentialDriveCertification {
            motion_limits: motion_limits.clone(),
            drive: drive.clone(),
            direction: directions
                .first()
                .copied()
                .unwrap_or(crate::DriveDirection::Forward),
            phase_directions: directions.to_vec(),
            longitudinal_limits: longitudinal_limits.cloned(),
            wheel_limits: wheel_limits.clone(),
        }));
    DifferentialDriveVerifyOutcome::Certified {
        trajectory,
        kinematic_bounds,
        wheel_bounds,
    }
}

fn drive_rejected(reason: DifferentialDriveVerifyFailure) -> DifferentialDriveVerifyOutcome {
    DifferentialDriveVerifyOutcome::Rejected { reason }
}

fn drive_unknown(reason: UnknownReason, budget: &WorkBudget) -> DifferentialDriveVerifyOutcome {
    DifferentialDriveVerifyOutcome::Undetermined {
        reason,
        work: budget.usage(),
    }
}

#[allow(clippy::too_many_arguments)]
#[allow(clippy::result_large_err)]
fn prove_linear_wheel_bound(
    magnitude_squared: &Polynomial,
    radius: &Rational,
    wheel_limit: &Rational,
    phase: usize,
    wheel: crate::WheelSide,
    quantity: crate::WheelQuantity,
    config: VerificationConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Rational, DriveProofError> {
    let radius_squared = radius
        .checked_mul(radius, limits)
        .map_err(|_| DriveProofError::Unknown(UnknownReason::NumericLimit))?;
    let inverse_radius_squared = Rational::one(limits)
        .and_then(|one| one.checked_div(&radius_squared, limits))
        .map_err(|_| DriveProofError::Unknown(UnknownReason::NumericLimit))?;
    let linear_limit = wheel_limit
        .checked_mul(radius, limits)
        .map_err(|_| DriveProofError::Unknown(UnknownReason::NumericLimit))?;
    match prove_upper_bound(
        magnitude_squared,
        &linear_limit
            .checked_mul(&linear_limit, limits)
            .map_err(|_| DriveProofError::Unknown(UnknownReason::NumericLimit))?,
        phase,
        wheel_quantity(quantity),
        config.max_depth,
        limits,
        budget,
    ) {
        Ok(bound) => bound
            .checked_mul(&inverse_radius_squared, limits)
            .map_err(|_| DriveProofError::Unknown(UnknownReason::NumericLimit)),
        Err(error) => Err(map_drive_proof_error(
            error,
            phase,
            wheel,
            quantity,
            &inverse_radius_squared,
            limits,
        )),
    }
}

#[allow(clippy::large_enum_variant)]
enum DriveProofError {
    Rejected(DifferentialDriveVerifyFailure),
    Unknown(UnknownReason),
}

fn wheel_quantity(quantity: crate::WheelQuantity) -> KinematicQuantity {
    match quantity {
        crate::WheelQuantity::Speed => KinematicQuantity::LinearSpeed,
        crate::WheelQuantity::Acceleration => KinematicQuantity::LinearAcceleration,
        crate::WheelQuantity::Jerk => KinematicQuantity::LinearJerk,
    }
}

fn map_drive_proof_error(
    error: VerifyError,
    phase: usize,
    wheel: crate::WheelSide,
    quantity: crate::WheelQuantity,
    scale_squared: &Rational,
    limits: NumericLimits,
) -> DriveProofError {
    match error {
        VerifyError::Rejected(VerifyFailure::LimitViolation {
            at,
            value_squared,
            limit_squared,
            ..
        }) => match value_squared
            .checked_mul(scale_squared, limits)
            .and_then(|value_squared| {
                limit_squared
                    .checked_mul(scale_squared, limits)
                    .map(|limit_squared| (value_squared, limit_squared))
            }) {
            Ok((value_squared, limit_squared)) => {
                DriveProofError::Rejected(DifferentialDriveVerifyFailure::WheelLimitExceeded {
                    phase,
                    wheel,
                    quantity,
                    at,
                    value_squared,
                    limit_squared,
                })
            }
            Err(_) => DriveProofError::Unknown(UnknownReason::NumericLimit),
        },
        VerifyError::Rejected(reason) => {
            DriveProofError::Rejected(DifferentialDriveVerifyFailure::Kinematics(reason))
        }
        VerifyError::Unknown(reason) => DriveProofError::Unknown(reason),
    }
}

fn drive_error(error: DriveProofError, budget: &WorkBudget) -> DifferentialDriveVerifyOutcome {
    match error {
        DriveProofError::Unknown(reason) => DifferentialDriveVerifyOutcome::Undetermined {
            reason,
            work: budget.usage(),
        },
        DriveProofError::Rejected(reason) => DifferentialDriveVerifyOutcome::Rejected { reason },
    }
}

#[allow(clippy::result_large_err)]
#[allow(clippy::too_many_arguments)]
fn prove_signed_drive_cell(
    polynomial: &BernsteinPolynomial,
    limit: &SignedLimit,
    phase: usize,
    quantity: AxisQuantity,
    depth: u32,
    max_depth: u32,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(), DriveProofError> {
    budget
        .charge(BudgetKind::Subdivision)
        .map_err(|_| DriveProofError::Unknown(UnknownReason::BudgetExhausted))?;
    let lower = polynomial
        .controls()
        .iter()
        .min()
        .ok_or(DriveProofError::Unknown(UnknownReason::NumericLimit))?;
    let upper = polynomial
        .controls()
        .iter()
        .max()
        .ok_or(DriveProofError::Unknown(UnknownReason::NumericLimit))?;
    if lower >= limit.lower() && upper <= limit.upper() {
        return Ok(());
    }
    let midpoint = Rational::new(BigInt::from(1), BigInt::from(2), limits)
        .map_err(|_| DriveProofError::Unknown(UnknownReason::NumericLimit))?;
    let value = polynomial
        .evaluate(&midpoint, limits)
        .map_err(|_| DriveProofError::Unknown(UnknownReason::NumericLimit))?;
    if value < *limit.lower() || value > *limit.upper() {
        return Err(DriveProofError::Rejected(
            DifferentialDriveVerifyFailure::LongitudinalLimitExceeded {
                phase,
                quantity,
                at: midpoint,
                value,
                lower: limit.lower().clone(),
                upper: limit.upper().clone(),
            },
        ));
    }
    if depth >= max_depth {
        return Err(DriveProofError::Unknown(UnknownReason::RefinementLimit));
    }
    let (left, right) = polynomial
        .split(&midpoint, limits)
        .map_err(|_| DriveProofError::Unknown(UnknownReason::NumericLimit))?;
    prove_signed_drive_cell(
        &left,
        limit,
        phase,
        quantity,
        depth + 1,
        max_depth,
        limits,
        budget,
    )?;
    prove_signed_drive_cell(
        &right,
        limit,
        phase,
        quantity,
        depth + 1,
        max_depth,
        limits,
        budget,
    )
}

fn longitudinal_projection(
    x: &Polynomial,
    y: &Polynomial,
    heading: &Direction2,
    limits: NumericLimits,
) -> Result<Polynomial, TrajectoryError> {
    Ok(
        x.checked_mul(&Polynomial::new(alloc::vec![heading.x.clone()]), limits)?
            .checked_add(
                &y.checked_mul(&Polynomial::new(alloc::vec![heading.y.clone()]), limits)?,
                limits,
            )?,
    )
}

/// Verifies a candidate against exact requested translational boundary states.
///
/// Non-rest boundaries are available for standalone kinematic references.
/// Scheduler edge construction must independently require rest-to-rest state.
pub fn verify_trajectory_with_boundaries(
    candidate: &Trajectory,
    motion_limits: &MotionLimits,
    boundaries: &BoundaryConditions,
    config: VerificationConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> VerifyOutcome {
    match verify_inner(candidate, motion_limits, boundaries, config, limits, budget) {
        Ok(bounds) => VerifyOutcome::Certified {
            trajectory: Box::new(CertifiedTrajectory {
                trajectory: candidate.clone(),
                boundaries: boundaries.clone(),
                model: CertificationModel::Holonomic(Box::new(HolonomicCertification {
                    motion_limits: motion_limits.clone(),
                    axis_limits: None,
                })),
            }),
            bounds,
        },
        Err(VerifyError::Rejected(reason)) => VerifyOutcome::Rejected { reason },
        Err(VerifyError::Unknown(reason)) => VerifyOutcome::Undetermined {
            reason,
            work: budget.usage(),
        },
    }
}

/// Verifies continuous signed world-axis limits in addition to magnitude limits.
///
/// Each component is enclosed over the full phase interval by Bernstein
/// subdivision. A returned `Certified` result has passed both verifiers.
pub fn verify_trajectory_with_axis_limits(
    candidate: &Trajectory,
    motion_limits: &MotionLimits,
    axis_limits: &AxisLimits,
    boundaries: &BoundaryConditions,
    config: VerificationConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> VerifyOutcome {
    let verified = verify_trajectory_with_boundaries(
        candidate,
        motion_limits,
        boundaries,
        config,
        limits,
        budget,
    );
    let VerifyOutcome::Certified {
        mut trajectory,
        bounds,
    } = verified
    else {
        return verified;
    };
    for (phase_index, phase) in candidate.phases.iter().enumerate() {
        let Some(heading_law) = candidate.heading_laws.get(phase_index) else {
            return VerifyOutcome::Rejected {
                reason: VerifyFailure::Structural(TrajectoryError::InvalidHeadingLaw),
            };
        };
        let polynomials = match phase_polynomials(
            &candidate.path,
            phase,
            heading_law,
            &candidate.tick_scale,
            limits,
        ) {
            Ok(value) => value,
            Err(_) => {
                return VerifyOutcome::Undetermined {
                    reason: UnknownReason::NumericLimit,
                    work: budget.usage(),
                };
            }
        };
        let checks = [
            (
                CoordinateAxis::X,
                AxisQuantity::Velocity,
                &polynomials.velocity_x,
                &axis_limits.velocity_x,
            ),
            (
                CoordinateAxis::Y,
                AxisQuantity::Velocity,
                &polynomials.velocity_y,
                &axis_limits.velocity_y,
            ),
            (
                CoordinateAxis::X,
                AxisQuantity::Acceleration,
                &polynomials.acceleration_x,
                &axis_limits.acceleration_x,
            ),
            (
                CoordinateAxis::Y,
                AxisQuantity::Acceleration,
                &polynomials.acceleration_y,
                &axis_limits.acceleration_y,
            ),
            (
                CoordinateAxis::X,
                AxisQuantity::Jerk,
                &polynomials.jerk_x,
                &axis_limits.jerk_x,
            ),
            (
                CoordinateAxis::Y,
                AxisQuantity::Jerk,
                &polynomials.jerk_y,
                &axis_limits.jerk_y,
            ),
        ];
        for (axis, quantity, polynomial, limit) in checks {
            let bernstein = match polynomial.to_bernstein(polynomial.degree().unwrap_or(0), limits)
            {
                Ok(value) => value,
                Err(_) => {
                    return VerifyOutcome::Undetermined {
                        reason: UnknownReason::NumericLimit,
                        work: budget.usage(),
                    };
                }
            };
            if let Err(error) = prove_signed_axis_cell(
                &bernstein,
                limit,
                phase_index,
                axis,
                quantity,
                0,
                config.max_depth,
                limits,
                budget,
            ) {
                return match error {
                    VerifyError::Rejected(reason) => VerifyOutcome::Rejected { reason },
                    VerifyError::Unknown(reason) => VerifyOutcome::Undetermined {
                        reason,
                        work: budget.usage(),
                    },
                };
            }
        }
    }
    trajectory.model = CertificationModel::Holonomic(Box::new(HolonomicCertification {
        motion_limits: motion_limits.clone(),
        axis_limits: Some(axis_limits.clone()),
    }));
    VerifyOutcome::Certified { trajectory, bounds }
}

#[allow(clippy::result_large_err, clippy::too_many_arguments)]
fn prove_signed_axis_cell(
    polynomial: &BernsteinPolynomial,
    limit: &SignedLimit,
    phase: usize,
    axis: CoordinateAxis,
    quantity: AxisQuantity,
    depth: u32,
    max_depth: u32,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(), VerifyError> {
    budget
        .charge(BudgetKind::Subdivision)
        .map_err(|_| VerifyError::Unknown(UnknownReason::BudgetExhausted))?;
    let lower = polynomial
        .controls()
        .iter()
        .min()
        .ok_or(VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let upper = polynomial
        .controls()
        .iter()
        .max()
        .ok_or(VerifyError::Unknown(UnknownReason::NumericLimit))?;
    if lower >= limit.lower() && upper <= limit.upper() {
        return Ok(());
    }
    let midpoint = Rational::new(BigInt::from(1), BigInt::from(2), limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let witness = polynomial
        .evaluate(&midpoint, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    if witness < *limit.lower() || witness > *limit.upper() {
        return Err(VerifyError::Rejected(VerifyFailure::AxisLimitViolation {
            phase,
            axis,
            quantity,
            at: midpoint,
            value: witness,
            lower: limit.lower().clone(),
            upper: limit.upper().clone(),
        }));
    }
    if depth >= max_depth {
        return Err(VerifyError::Unknown(UnknownReason::RefinementLimit));
    }
    let (left, right) = polynomial
        .split(&midpoint, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    prove_signed_axis_cell(
        &left,
        limit,
        phase,
        axis,
        quantity,
        depth + 1,
        max_depth,
        limits,
        budget,
    )?;
    prove_signed_axis_cell(
        &right,
        limit,
        phase,
        axis,
        quantity,
        depth + 1,
        max_depth,
        limits,
        budget,
    )
}

pub(crate) struct PhasePolynomials {
    pub(crate) position_x: Polynomial,
    pub(crate) position_y: Polynomial,
    pub(crate) velocity_x: Polynomial,
    pub(crate) velocity_y: Polynomial,
    pub(crate) acceleration_x: Polynomial,
    pub(crate) acceleration_y: Polynomial,
    pub(crate) jerk_x: Polynomial,
    pub(crate) jerk_y: Polynomial,
    pub(crate) heading_x: Polynomial,
    pub(crate) heading_y: Polynomial,
    pub(crate) angular: AngularPolynomials,
}

#[derive(Clone)]
pub(crate) struct AngularPolynomials {
    velocity_numerator: Polynomial,
    velocity_denominator: Polynomial,
    acceleration_numerator: Polynomial,
    acceleration_denominator: Polynomial,
    jerk_numerator: Polynomial,
    jerk_denominator: Polynomial,
}

impl AngularPolynomials {
    fn velocity_at(
        &self,
        at: &Rational,
        limits: NumericLimits,
    ) -> Result<Rational, TrajectoryError> {
        self.velocity_numerator
            .evaluate(at, limits)?
            .checked_div(&self.velocity_denominator.evaluate(at, limits)?, limits)
            .map_err(TrajectoryError::Scalar)
    }

    fn acceleration_at(
        &self,
        at: &Rational,
        limits: NumericLimits,
    ) -> Result<Rational, TrajectoryError> {
        self.acceleration_numerator
            .evaluate(at, limits)?
            .checked_div(&self.acceleration_denominator.evaluate(at, limits)?, limits)
            .map_err(TrajectoryError::Scalar)
    }

    fn jerk_at(&self, at: &Rational, limits: NumericLimits) -> Result<Rational, TrajectoryError> {
        self.jerk_numerator
            .evaluate(at, limits)?
            .checked_div(&self.jerk_denominator.evaluate(at, limits)?, limits)
            .map_err(TrajectoryError::Scalar)
    }
}

pub(crate) fn phase_polynomials(
    path: &Path,
    phase: &TranslationPhase,
    heading_law: &HeadingLaw,
    tick_scale: &TickScale,
    limits: NumericLimits,
) -> Result<PhasePolynomials, TrajectoryError> {
    let segment = path
        .segments()
        .get(phase.segment)
        .ok_or(TrajectoryError::InvalidProgress)?;
    let controls = segment.controls();
    let path_x = BernsteinPolynomial::new(controls.iter().map(|point| point.x.clone()).collect())
        .to_power(limits)?;
    let path_y = BernsteinPolynomial::new(controls.iter().map(|point| point.y.clone()).collect())
        .to_power(limits)?;
    let progress = phase.progress.to_power(limits)?;
    let position_x = path_x.compose(&progress, limits)?;
    let position_y = path_y.compose(&progress, limits)?;
    let heading_x = affine_progress(&heading_law.start.x, &heading_law.end.x, &progress, limits)?;
    let heading_y = affine_progress(&heading_law.start.y, &heading_law.end.y, &progress, limits)?;
    let seconds = phase
        .duration_ticks
        .checked_mul(tick_scale.seconds_per_tick(), limits)?;
    let velocity_x = divide_polynomial(&position_x.derivative(limits)?, &seconds, limits)?;
    let velocity_y = divide_polynomial(&position_y.derivative(limits)?, &seconds, limits)?;
    let acceleration_x = divide_polynomial(&velocity_x.derivative(limits)?, &seconds, limits)?;
    let acceleration_y = divide_polynomial(&velocity_y.derivative(limits)?, &seconds, limits)?;
    let jerk_x = divide_polynomial(&acceleration_x.derivative(limits)?, &seconds, limits)?;
    let jerk_y = divide_polynomial(&acceleration_y.derivative(limits)?, &seconds, limits)?;
    let angular = angular_polynomials(&heading_x, &heading_y, &seconds, limits)?;
    Ok(PhasePolynomials {
        position_x,
        position_y,
        velocity_x,
        velocity_y,
        acceleration_x,
        acceleration_y,
        jerk_x,
        jerk_y,
        heading_x,
        heading_y,
        angular,
    })
}

fn affine_progress(
    start: &Rational,
    end: &Rational,
    progress: &Polynomial,
    limits: NumericLimits,
) -> Result<Polynomial, TrajectoryError> {
    let delta = end.checked_sub(start, limits)?;
    Polynomial::new(alloc::vec![start.clone()])
        .checked_add(
            &progress.checked_mul(&Polynomial::new(alloc::vec![delta]), limits)?,
            limits,
        )
        .map_err(TrajectoryError::Polynomial)
}

fn angular_polynomials(
    heading_x: &Polynomial,
    heading_y: &Polynomial,
    seconds: &Rational,
    limits: NumericLimits,
) -> Result<AngularPolynomials, TrajectoryError> {
    let derivative_x = heading_x.derivative(limits)?;
    let derivative_y = heading_y.derivative(limits)?;
    let cross = heading_x
        .checked_mul(&derivative_y, limits)?
        .checked_sub(&heading_y.checked_mul(&derivative_x, limits)?, limits)?;
    let norm_squared = sum_squares(heading_x, heading_y, limits)?;
    let norm_derivative = norm_squared.derivative(limits)?;
    let acceleration_numerator = cross
        .derivative(limits)?
        .checked_mul(&norm_squared, limits)?
        .checked_sub(&cross.checked_mul(&norm_derivative, limits)?, limits)?;
    let jerk_numerator = acceleration_numerator
        .derivative(limits)?
        .checked_mul(&norm_squared, limits)?
        .checked_sub(
            &scale_polynomial(
                &acceleration_numerator.checked_mul(&norm_derivative, limits)?,
                &Rational::from_integer(2.into(), limits)?,
                limits,
            )?,
            limits,
        )?;
    let seconds_squared = seconds.checked_mul(seconds, limits)?;
    let seconds_cubed = seconds_squared.checked_mul(seconds, limits)?;
    let norm_squared_twice = norm_squared.checked_mul(&norm_squared, limits)?;
    let norm_squared_thrice = norm_squared_twice.checked_mul(&norm_squared, limits)?;
    Ok(AngularPolynomials {
        velocity_numerator: cross.clone(),
        velocity_denominator: norm_squared
            .checked_mul(&Polynomial::new(alloc::vec![seconds.clone()]), limits)?,
        acceleration_numerator,
        acceleration_denominator: norm_squared_twice
            .checked_mul(&Polynomial::new(alloc::vec![seconds_squared]), limits)?,
        jerk_numerator,
        jerk_denominator: norm_squared_thrice
            .checked_mul(&Polynomial::new(alloc::vec![seconds_cubed]), limits)?,
    })
}

fn heading_law_polynomials(
    heading_law: &HeadingLaw,
    progress: &Polynomial,
    seconds: &Rational,
    limits: NumericLimits,
) -> Result<(Polynomial, Polynomial, AngularPolynomials), TrajectoryError> {
    let heading_x = affine_progress(&heading_law.start.x, &heading_law.end.x, progress, limits)?;
    let heading_y = affine_progress(&heading_law.start.y, &heading_law.end.y, progress, limits)?;
    let angular = angular_polynomials(&heading_x, &heading_y, seconds, limits)?;
    Ok((heading_x, heading_y, angular))
}

fn scale_polynomial(
    polynomial: &Polynomial,
    scalar: &Rational,
    limits: NumericLimits,
) -> Result<Polynomial, TrajectoryError> {
    polynomial
        .coefficients()
        .iter()
        .map(|coefficient| coefficient.checked_mul(scalar, limits))
        .collect::<Result<Vec<_>, _>>()
        .map(Polynomial::new)
        .map_err(TrajectoryError::Scalar)
}

fn divide_polynomial(
    polynomial: &Polynomial,
    divisor: &Rational,
    limits: NumericLimits,
) -> Result<Polynomial, TrajectoryError> {
    let coefficients = polynomial
        .coefficients()
        .iter()
        .map(|coefficient| coefficient.checked_div(divisor, limits))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(Polynomial::new(coefficients))
}

#[allow(clippy::large_enum_variant)]
enum VerifyError {
    Rejected(VerifyFailure),
    Unknown(UnknownReason),
}

#[allow(clippy::result_large_err)]
fn verify_inner(
    candidate: &Trajectory,
    motion_limits: &MotionLimits,
    boundaries: &BoundaryConditions,
    config: VerificationConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Vec<PhaseBounds>, VerifyError> {
    motion_limits
        .validate()
        .map_err(|error| VerifyError::Rejected(VerifyFailure::Structural(error)))?;
    if candidate.phases.len() != candidate.path.len()
        || candidate.heading_laws.len() != candidate.phases.len()
        || candidate
            .phases
            .iter()
            .enumerate()
            .any(|(index, phase)| phase.segment != index)
    {
        return Err(VerifyError::Rejected(VerifyFailure::PathCoverage));
    }
    let zero =
        Rational::zero(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let one =
        Rational::one(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let first_heading =
        candidate
            .heading_laws
            .first()
            .ok_or(VerifyError::Rejected(VerifyFailure::Structural(
                TrajectoryError::InvalidHeadingLaw,
            )))?;
    if !candidate
        .rotations
        .iter()
        .any(|rotate| rotate.after_segment.is_none())
        && !directions_match(&candidate.heading, &first_heading.start, limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
    {
        return Err(VerifyError::Rejected(VerifyFailure::Structural(
            TrajectoryError::InvalidHeadingLaw,
        )));
    }
    let speed_limit = motion_limits
        .linear_speed
        .checked_mul(&motion_limits.linear_speed, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let acceleration_limit = motion_limits
        .linear_acceleration
        .checked_mul(&motion_limits.linear_acceleration, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let jerk_limit = motion_limits
        .linear_jerk
        .checked_mul(&motion_limits.linear_jerk, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let mut bounds = Vec::with_capacity(candidate.phases.len());
    let mut verified_phases = Vec::with_capacity(candidate.phases.len());
    for (phase_index, phase) in candidate.phases.iter().enumerate() {
        if phase.duration_ticks <= zero {
            return Err(VerifyError::Rejected(VerifyFailure::InvalidDuration {
                phase: phase_index,
            }));
        }
        let heading_law = candidate
            .heading_laws
            .get(phase_index)
            .ok_or(VerifyError::Rejected(VerifyFailure::Structural(
                TrajectoryError::InvalidHeadingLaw,
            )))?;
        heading_law.validate(limits).map_err(|error| {
            if error == TrajectoryError::InvalidHeadingLaw {
                VerifyError::Rejected(VerifyFailure::Structural(error))
            } else {
                VerifyError::Unknown(UnknownReason::NumericLimit)
            }
        })?;
        let segment = candidate
            .path
            .segments()
            .get(phase.segment)
            .ok_or(VerifyError::Rejected(VerifyFailure::PathCoverage))?;
        let regularity = match segment.regularity(limits, budget, config.max_depth) {
            Ok(result) => result,
            Err(GeometryError::Budget(_)) => {
                return Err(VerifyError::Unknown(UnknownReason::BudgetExhausted));
            }
            Err(_) => return Err(VerifyError::Unknown(UnknownReason::NumericLimit)),
        };
        match regularity.proof {
            crate::RegularityProof::Regular => {}
            crate::RegularityProof::UnsupportedInteriorCusp { .. } => {
                return Err(VerifyError::Rejected(
                    VerifyFailure::UnsupportedInteriorCusp { phase: phase_index },
                ));
            }
            crate::RegularityProof::UnknownRegularity => {
                return Err(VerifyError::Unknown(UnknownReason::RefinementLimit));
            }
        }
        if phase.progress.degree().unwrap_or(0) > 5
            || phase.progress.controls().first() != Some(&zero)
            || phase.progress.controls().last() != Some(&one)
        {
            return Err(VerifyError::Rejected(VerifyFailure::InvalidProgress {
                phase: phase_index,
            }));
        }
        let progress_power = phase
            .progress
            .to_power(limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let derivative = progress_power
            .derivative(limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let derivative_controls = derivative
            .to_bernstein(derivative.degree().unwrap_or(0), limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        if derivative_controls
            .controls()
            .iter()
            .any(|control| control < &zero)
        {
            return Err(VerifyError::Rejected(VerifyFailure::InvalidProgress {
                phase: phase_index,
            }));
        }
        let polynomials = phase_polynomials(
            &candidate.path,
            phase,
            heading_law,
            &candidate.tick_scale,
            limits,
        )
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let speed_square = sum_squares(&polynomials.velocity_x, &polynomials.velocity_y, limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let acceleration_square = sum_squares(
            &polynomials.acceleration_x,
            &polynomials.acceleration_y,
            limits,
        )
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let jerk_square = sum_squares(&polynomials.jerk_x, &polynomials.jerk_y, limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let speed_bound = prove_upper_bound(
            &speed_square,
            &speed_limit,
            phase_index,
            KinematicQuantity::LinearSpeed,
            config.max_depth,
            limits,
            budget,
        )?;
        let acceleration_bound = prove_upper_bound(
            &acceleration_square,
            &acceleration_limit,
            phase_index,
            KinematicQuantity::LinearAcceleration,
            config.max_depth,
            limits,
            budget,
        )?;
        let jerk_bound = prove_upper_bound(
            &jerk_square,
            &jerk_limit,
            phase_index,
            KinematicQuantity::LinearJerk,
            config.max_depth,
            limits,
            budget,
        )?;
        let angular_speed_bound = prove_rational_upper_bound(
            &polynomials.angular.velocity_numerator,
            &polynomials.angular.velocity_denominator,
            &motion_limits.angular_speed,
            phase_index,
            KinematicQuantity::AngularSpeed,
            config.max_depth,
            limits,
            budget,
        )?;
        let angular_acceleration_bound = prove_rational_upper_bound(
            &polynomials.angular.acceleration_numerator,
            &polynomials.angular.acceleration_denominator,
            &motion_limits.angular_acceleration,
            phase_index,
            KinematicQuantity::AngularAcceleration,
            config.max_depth,
            limits,
            budget,
        )?;
        let angular_jerk_bound = prove_rational_upper_bound(
            &polynomials.angular.jerk_numerator,
            &polynomials.angular.jerk_denominator,
            &motion_limits.angular_jerk,
            phase_index,
            KinematicQuantity::AngularJerk,
            config.max_depth,
            limits,
            budget,
        )?;
        bounds.push(PhaseBounds {
            phase: phase_index,
            speed_squared: speed_bound,
            acceleration_squared: acceleration_bound,
            jerk_squared: jerk_bound,
            angular_speed_squared: angular_speed_bound,
            angular_acceleration_squared: angular_acceleration_bound,
            angular_jerk_squared: angular_jerk_bound,
        });
        verified_phases.push(polynomials);
    }
    validate_holds(candidate, &verified_phases, limits)?;
    validate_knot_constraints(candidate, &verified_phases, limits)?;
    let first = verified_phases
        .first()
        .ok_or(VerifyError::Rejected(VerifyFailure::PathCoverage))?;
    if !matches_boundary(first, &boundaries.start, &zero, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
        || !angular_boundary_is_rest(first, &zero, limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
    {
        return Err(VerifyError::Rejected(VerifyFailure::Structural(
            TrajectoryError::BoundaryStateMismatch,
        )));
    }
    let last = verified_phases
        .last()
        .ok_or(VerifyError::Rejected(VerifyFailure::PathCoverage))?;
    if !matches_boundary(last, &boundaries.end, &one, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
        || !angular_boundary_is_rest(last, &one, limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
    {
        return Err(VerifyError::Rejected(VerifyFailure::Structural(
            TrajectoryError::BoundaryStateMismatch,
        )));
    }
    for (index, pair) in verified_phases.windows(2).enumerate() {
        if candidate
            .rotations
            .iter()
            .any(|rotate| rotate.after_segment == Some(index))
        {
            continue;
        }
        let matches = phase_boundary_matches(&pair[0], &pair[1], limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        if !matches {
            return Err(VerifyError::Rejected(VerifyFailure::Structural(
                TrajectoryError::DiscontinuousJoin,
            )));
        }
    }
    let rotation_bounds = validate_rotations(
        candidate,
        &verified_phases,
        motion_limits,
        config,
        limits,
        budget,
    )?;
    let mut scheduled_bounds = Vec::with_capacity(
        candidate.phases.len() + candidate.holds.len() + candidate.rotations.len(),
    );
    for (phase_index, scheduled) in candidate.schedule().iter().enumerate() {
        match scheduled {
            ScheduledPhase::Translation(translation_index, _) => {
                let mut bound = bounds
                    .get(*translation_index)
                    .cloned()
                    .ok_or(VerifyError::Rejected(VerifyFailure::PathCoverage))?;
                bound.phase = phase_index;
                scheduled_bounds.push(bound);
            }
            ScheduledPhase::Hold(_) => scheduled_bounds.push(PhaseBounds {
                phase: phase_index,
                speed_squared: zero.clone(),
                acceleration_squared: zero.clone(),
                jerk_squared: zero.clone(),
                angular_speed_squared: zero.clone(),
                angular_acceleration_squared: zero.clone(),
                angular_jerk_squared: zero.clone(),
            }),
            ScheduledPhase::Rotate(rotation_index, _) => {
                let mut bound =
                    rotation_bounds
                        .get(*rotation_index)
                        .cloned()
                        .ok_or(VerifyError::Rejected(VerifyFailure::Structural(
                            TrajectoryError::InvalidRotation,
                        )))?;
                bound.phase = phase_index;
                scheduled_bounds.push(bound);
            }
        }
    }
    Ok(scheduled_bounds)
}

#[allow(clippy::result_large_err)]
fn validate_rotations(
    candidate: &Trajectory,
    phases: &[PhasePolynomials],
    motion_limits: &MotionLimits,
    config: VerificationConfig,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Vec<PhaseBounds>, VerifyError> {
    let zero =
        Rational::zero(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let one =
        Rational::one(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let mut prior_slot = None;
    let mut bounds = Vec::with_capacity(candidate.rotations.len());
    for (rotation_index, rotate) in candidate.rotations.iter().enumerate() {
        let invalid =
            || VerifyError::Rejected(VerifyFailure::Structural(TrajectoryError::InvalidRotation));
        let slot = match rotate.after_segment {
            None => 0,
            Some(index) if index < phases.len() => index + 1,
            Some(_) => return Err(invalid()),
        };
        if prior_slot.is_some_and(|previous| previous >= slot)
            || candidate
                .holds
                .iter()
                .any(|hold| hold.after_segment == rotate.after_segment)
            || rotate.duration_ticks <= zero
            || rotate.progress.degree().unwrap_or(0) > 5
            || rotate.progress.controls().first() != Some(&zero)
            || rotate.progress.controls().last() != Some(&one)
        {
            return Err(invalid());
        }
        prior_slot = Some(slot);
        rotate.heading_law.validate(limits).map_err(|_| invalid())?;
        if directions_match(&rotate.heading_law.start, &rotate.heading_law.end, limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
        {
            return Err(invalid());
        }
        let progress = rotate
            .progress
            .to_power(limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let derivative = progress
            .derivative(limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let derivative_controls = derivative
            .to_bernstein(derivative.degree().unwrap_or(0), limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        if derivative_controls
            .controls()
            .iter()
            .any(|control| control < &zero)
        {
            return Err(invalid());
        }
        let seconds = rotate
            .duration_ticks
            .checked_mul(candidate.tick_scale.seconds_per_tick(), limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let (_, _, angular) =
            heading_law_polynomials(&rotate.heading_law, &progress, &seconds, limits)
                .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        if !angular_boundary_is_rest_polys(&angular, &zero, limits)
            .and_then(|start_rest| {
                Ok(start_rest && angular_boundary_is_rest_polys(&angular, &one, limits)?)
            })
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
        {
            return Err(invalid());
        }
        let mut endpoints = Vec::with_capacity(2);
        if let Some(after_segment) = rotate.after_segment {
            endpoints.push((
                phases.get(after_segment).ok_or_else(invalid)?,
                &one,
                &rotate.heading_law.start,
            ));
            if let Some(next) = phases.get(after_segment + 1) {
                endpoints.push((next, &zero, &rotate.heading_law.end));
            }
        } else if let Some(first) = phases.first() {
            if !directions_match(&candidate.heading, &rotate.heading_law.start, limits)
                .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
            {
                return Err(invalid());
            }
            endpoints.push((first, &zero, &rotate.heading_law.end));
        } else {
            return Err(invalid());
        }
        let (_, _, point) = candidate
            .hold_location(rotate.after_segment, limits)
            .map_err(|_| invalid())?;
        for (phase, at, expected_heading) in endpoints {
            if !phase_is_rest_at(phase, at, limits)
                .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
                || phase
                    .position_x
                    .evaluate(at, limits)
                    .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
                    != point.x
                || phase
                    .position_y
                    .evaluate(at, limits)
                    .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
                    != point.y
                || !phase_heading_matches(phase, at, expected_heading, limits)
                    .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
            {
                return Err(invalid());
            }
        }
        let phase_number = candidate.phases.len() + rotation_index;
        let angular_speed_squared = prove_rational_upper_bound(
            &angular.velocity_numerator,
            &angular.velocity_denominator,
            &motion_limits.angular_speed,
            phase_number,
            KinematicQuantity::AngularSpeed,
            config.max_depth,
            limits,
            budget,
        )?;
        let angular_acceleration_squared = prove_rational_upper_bound(
            &angular.acceleration_numerator,
            &angular.acceleration_denominator,
            &motion_limits.angular_acceleration,
            phase_number,
            KinematicQuantity::AngularAcceleration,
            config.max_depth,
            limits,
            budget,
        )?;
        let angular_jerk_squared = prove_rational_upper_bound(
            &angular.jerk_numerator,
            &angular.jerk_denominator,
            &motion_limits.angular_jerk,
            phase_number,
            KinematicQuantity::AngularJerk,
            config.max_depth,
            limits,
            budget,
        )?;
        bounds.push(PhaseBounds {
            phase: phase_number,
            speed_squared: zero.clone(),
            acceleration_squared: zero.clone(),
            jerk_squared: zero.clone(),
            angular_speed_squared,
            angular_acceleration_squared,
            angular_jerk_squared,
        });
    }
    Ok(bounds)
}

fn angular_boundary_is_rest_polys(
    angular: &AngularPolynomials,
    at: &Rational,
    limits: NumericLimits,
) -> Result<bool, TrajectoryError> {
    Ok(
        angular.velocity_at(at, limits)?.is_zero()
            && angular.acceleration_at(at, limits)?.is_zero(),
    )
}

#[allow(clippy::result_large_err)]
fn validate_knot_constraints(
    candidate: &Trajectory,
    phases: &[PhasePolynomials],
    limits: NumericLimits,
) -> Result<(), VerifyError> {
    let zero =
        Rational::zero(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let one =
        Rational::one(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let invalid = || {
        VerifyError::Rejected(VerifyFailure::Structural(
            TrajectoryError::InvalidKnotConstraint,
        ))
    };
    let mut previous_slot = None;
    for constraint in &candidate.knot_constraints {
        let slot = match constraint.after_segment {
            None => 0,
            Some(index) if index < phases.len() => index + 1,
            Some(_) => return Err(invalid()),
        };
        if previous_slot.is_some_and(|previous| previous >= slot) {
            return Err(invalid());
        }
        previous_slot = Some(slot);
        let hold_here = candidate
            .holds
            .iter()
            .any(|hold| hold.after_segment == constraint.after_segment);
        let rotation_here = candidate
            .rotations
            .iter()
            .any(|rotate| rotate.after_segment == constraint.after_segment);
        let mut endpoints = Vec::with_capacity(2);
        match constraint.after_segment {
            Some(index) => {
                endpoints.push((phases.get(index).ok_or_else(invalid)?, &one));
                if let Some(next) = phases.get(index + 1) {
                    endpoints.push((next, &zero));
                }
            }
            None => {
                if let Some(first) = phases.first() {
                    endpoints.push((first, &zero));
                }
            }
        }
        match constraint.stop_policy {
            KnotStopPolicy::Allowed => {}
            KnotStopPolicy::Required => {
                if endpoints.is_empty() {
                    return Err(invalid());
                }
                for (phase, at) in &endpoints {
                    if !phase_is_rest_at(phase, at, limits)
                        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
                    {
                        return Err(invalid());
                    }
                }
            }
            KnotStopPolicy::Forbidden => {
                if hold_here || rotation_here || endpoints.len() != 2 {
                    return Err(invalid());
                }
                for (phase, at) in &endpoints {
                    let vx = phase
                        .velocity_x
                        .evaluate(at, limits)
                        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
                    let vy = phase
                        .velocity_y
                        .evaluate(at, limits)
                        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
                    if vx.is_zero() && vy.is_zero() {
                        return Err(invalid());
                    }
                }
            }
        }
        if rotation_here && !constraint.turn_allowed {
            return Err(invalid());
        }
    }
    if !candidate.knot_constraints.is_empty() {
        for rotate in &candidate.rotations {
            if !candidate.knot_constraints.iter().any(|constraint| {
                constraint.after_segment == rotate.after_segment && constraint.turn_allowed
            }) {
                return Err(invalid());
            }
        }
    }
    Ok(())
}

#[allow(clippy::result_large_err)]
fn validate_holds(
    candidate: &Trajectory,
    phases: &[PhasePolynomials],
    limits: NumericLimits,
) -> Result<(), VerifyError> {
    let zero =
        Rational::zero(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let one =
        Rational::one(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let mut previous_slot = None;
    for hold in &candidate.holds {
        let slot = match hold.after_segment {
            None => 0,
            Some(index) if index < phases.len() => index + 1,
            Some(_) => return Err(invalid_hold()),
        };
        if previous_slot.is_some_and(|previous| previous >= slot)
            || hold.duration_ticks <= zero
            || (hold.heading.x.is_zero() && hold.heading.y.is_zero())
        {
            return Err(invalid_hold());
        }
        previous_slot = Some(slot);

        let (segment_index, progress, point) = candidate
            .hold_location(hold.after_segment, limits)
            .map_err(|_| invalid_hold())?;
        let _ = (segment_index, progress);
        let mut endpoints = Vec::with_capacity(2);
        if let Some(after_segment) = hold.after_segment {
            endpoints.push((phases.get(after_segment).ok_or_else(invalid_hold)?, &one));
            if let Some(next) = phases.get(after_segment + 1) {
                endpoints.push((next, &zero));
            }
        } else if let Some(first) = phases.first() {
            endpoints.push((first, &zero));
        }
        for (phase, at) in endpoints {
            if !phase_is_rest_at(phase, at, limits)
                .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
                || phase
                    .position_x
                    .evaluate(at, limits)
                    .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
                    != point.x
                || phase
                    .position_y
                    .evaluate(at, limits)
                    .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
                    != point.y
                || !phase_heading_matches(phase, at, &hold.heading, limits)
                    .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
            {
                return Err(invalid_hold());
            }
        }
    }
    Ok(())
}

fn invalid_hold() -> VerifyError {
    VerifyError::Rejected(VerifyFailure::Structural(TrajectoryError::InvalidHold))
}

fn phase_is_rest_at(
    phase: &PhasePolynomials,
    at: &Rational,
    limits: NumericLimits,
) -> Result<bool, TrajectoryError> {
    Ok(phase.velocity_x.evaluate(at, limits)?.is_zero()
        && phase.velocity_y.evaluate(at, limits)?.is_zero()
        && phase.acceleration_x.evaluate(at, limits)?.is_zero()
        && phase.acceleration_y.evaluate(at, limits)?.is_zero()
        && phase.angular.velocity_at(at, limits)?.is_zero()
        && phase.angular.acceleration_at(at, limits)?.is_zero())
}

fn phase_heading_matches(
    phase: &PhasePolynomials,
    at: &Rational,
    heading: &Direction2,
    limits: NumericLimits,
) -> Result<bool, TrajectoryError> {
    let direction = Direction2::new(
        phase.heading_x.evaluate(at, limits)?,
        phase.heading_y.evaluate(at, limits)?,
    )?;
    directions_match(&direction, heading, limits)
}

fn matches_boundary(
    polynomials: &PhasePolynomials,
    boundary: &BoundaryState,
    at: &Rational,
    limits: NumericLimits,
) -> Result<bool, TrajectoryError> {
    Ok(
        polynomials.velocity_x.evaluate(at, limits)? == boundary.velocity_x
            && polynomials.velocity_y.evaluate(at, limits)? == boundary.velocity_y
            && polynomials.acceleration_x.evaluate(at, limits)? == boundary.acceleration_x
            && polynomials.acceleration_y.evaluate(at, limits)? == boundary.acceleration_y,
    )
}

fn phase_boundary_matches(
    left: &PhasePolynomials,
    right: &PhasePolynomials,
    limits: NumericLimits,
) -> Result<bool, TrajectoryError> {
    let zero = Rational::zero(limits)?;
    let one = Rational::one(limits)?;
    let left_heading_x = left.heading_x.evaluate(&one, limits)?;
    let left_heading_y = left.heading_y.evaluate(&one, limits)?;
    let right_heading_x = right.heading_x.evaluate(&zero, limits)?;
    let right_heading_y = right.heading_y.evaluate(&zero, limits)?;
    let heading_cross = left_heading_x
        .checked_mul(&right_heading_y, limits)?
        .checked_sub(
            &left_heading_y.checked_mul(&right_heading_x, limits)?,
            limits,
        )?;
    let heading_dot = left_heading_x
        .checked_mul(&right_heading_x, limits)?
        .checked_add(
            &left_heading_y.checked_mul(&right_heading_y, limits)?,
            limits,
        )?;
    let left_values = [
        left.position_x.evaluate(&one, limits)?,
        left.position_y.evaluate(&one, limits)?,
        left.velocity_x.evaluate(&one, limits)?,
        left.velocity_y.evaluate(&one, limits)?,
        left.acceleration_x.evaluate(&one, limits)?,
        left.acceleration_y.evaluate(&one, limits)?,
        left.angular.velocity_at(&one, limits)?,
        left.angular.acceleration_at(&one, limits)?,
    ];
    let right_values = [
        right.position_x.evaluate(&zero, limits)?,
        right.position_y.evaluate(&zero, limits)?,
        right.velocity_x.evaluate(&zero, limits)?,
        right.velocity_y.evaluate(&zero, limits)?,
        right.acceleration_x.evaluate(&zero, limits)?,
        right.acceleration_y.evaluate(&zero, limits)?,
        right.angular.velocity_at(&zero, limits)?,
        right.angular.acceleration_at(&zero, limits)?,
    ];
    Ok(heading_cross.is_zero() && heading_dot > zero && left_values == right_values)
}

fn angular_boundary_is_rest(
    polynomials: &PhasePolynomials,
    at: &Rational,
    limits: NumericLimits,
) -> Result<bool, TrajectoryError> {
    Ok(polynomials.angular.velocity_at(at, limits)?.is_zero()
        && polynomials.angular.acceleration_at(at, limits)?.is_zero())
}

fn heading_law_is_nonzero(
    law: &HeadingLaw,
    limits: NumericLimits,
) -> Result<bool, TrajectoryError> {
    let cross = law
        .start
        .x
        .checked_mul(&law.end.y, limits)?
        .checked_sub(&law.start.y.checked_mul(&law.end.x, limits)?, limits)?;
    if !cross.is_zero() {
        return Ok(true);
    }
    let dot = law
        .start
        .x
        .checked_mul(&law.end.x, limits)?
        .checked_add(&law.start.y.checked_mul(&law.end.y, limits)?, limits)?;
    Ok(dot.numerator().is_positive())
}

fn directions_match(
    left: &Direction2,
    right: &Direction2,
    limits: NumericLimits,
) -> Result<bool, TrajectoryError> {
    let cross = left
        .x
        .checked_mul(&right.y, limits)?
        .checked_sub(&left.y.checked_mul(&right.x, limits)?, limits)?;
    let dot = left
        .x
        .checked_mul(&right.x, limits)?
        .checked_add(&left.y.checked_mul(&right.y, limits)?, limits)?;
    Ok(cross.is_zero() && dot.numerator().is_positive())
}

fn sum_squares(
    x: &Polynomial,
    y: &Polynomial,
    limits: NumericLimits,
) -> Result<Polynomial, TrajectoryError> {
    Ok(x.checked_mul(x, limits)?
        .checked_add(&y.checked_mul(y, limits)?, limits)?)
}

#[allow(clippy::result_large_err)]
fn prove_upper_bound(
    polynomial: &Polynomial,
    limit_squared: &Rational,
    phase: usize,
    quantity: KinematicQuantity,
    max_depth: u32,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Rational, VerifyError> {
    let bernstein = polynomial
        .to_bernstein(polynomial.degree().unwrap_or(0), limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    prove_bernstein_cell(
        &bernstein,
        limit_squared,
        phase,
        quantity,
        0,
        max_depth,
        limits,
        budget,
    )
}

#[allow(clippy::result_large_err, clippy::too_many_arguments)]
fn prove_rational_upper_bound(
    numerator: &Polynomial,
    denominator: &Polynomial,
    limit: &Rational,
    phase: usize,
    quantity: KinematicQuantity,
    max_depth: u32,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Rational, VerifyError> {
    if numerator.coefficients().iter().all(Rational::is_zero) {
        return Rational::zero(limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit));
    }
    let limit_squared = limit
        .checked_mul(limit, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let numerator_squared = numerator
        .checked_mul(numerator, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let denominator_squared = denominator
        .checked_mul(denominator, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let scaled_denominator = scale_polynomial(&denominator_squared, &limit_squared, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let difference = scaled_denominator
        .checked_sub(&numerator_squared, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let degree = difference
        .degree()
        .unwrap_or(0)
        .max(numerator.degree().unwrap_or(0))
        .max(denominator.degree().unwrap_or(0));
    let difference = difference
        .to_bernstein(degree, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let numerator = numerator
        .to_bernstein(degree, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let denominator = denominator
        .to_bernstein(degree, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let zero =
        Rational::zero(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let one =
        Rational::one(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    prove_rational_cell(
        &difference,
        &numerator,
        &denominator,
        &zero,
        &one,
        &limit_squared,
        phase,
        quantity,
        0,
        max_depth,
        limits,
        budget,
    )?;
    Ok(limit_squared)
}

#[allow(clippy::result_large_err, clippy::too_many_arguments)]
fn prove_rational_cell(
    difference: &BernsteinPolynomial,
    numerator: &BernsteinPolynomial,
    denominator: &BernsteinPolynomial,
    start: &Rational,
    end: &Rational,
    limit_squared: &Rational,
    phase: usize,
    quantity: KinematicQuantity,
    depth: u32,
    max_depth: u32,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<(), VerifyError> {
    budget
        .charge(BudgetKind::Subdivision)
        .map_err(|_| VerifyError::Unknown(UnknownReason::BudgetExhausted))?;
    let lower = difference
        .controls()
        .iter()
        .min()
        .ok_or(VerifyError::Unknown(UnknownReason::NumericLimit))?;
    if lower
        >= &Rational::zero(limits).map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?
    {
        return Ok(());
    }
    let half = Rational::new(BigInt::from(1), BigInt::from(2), limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let difference_at_mid = difference
        .evaluate(&half, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    if difference_at_mid.numerator().is_negative() {
        let numerator_at_mid = numerator
            .evaluate(&half, limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let denominator_at_mid = denominator
            .evaluate(&half, limits)
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        if denominator_at_mid.is_zero() {
            return Err(VerifyError::Unknown(UnknownReason::NumericLimit));
        }
        let value_squared = numerator_at_mid
            .checked_div(&denominator_at_mid, limits)
            .and_then(|value| value.checked_mul(&value, limits))
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        let at = start
            .checked_add(
                &end.checked_sub(start, limits)
                    .and_then(|span| span.checked_mul(&half, limits))
                    .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?,
                limits,
            )
            .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
        return Err(VerifyError::Rejected(VerifyFailure::LimitViolation {
            phase,
            quantity,
            at,
            value_squared,
            limit_squared: limit_squared.clone(),
        }));
    }
    if depth >= max_depth {
        return Err(VerifyError::Unknown(UnknownReason::RefinementLimit));
    }
    let (difference_left, difference_right) = difference
        .split(&half, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let (numerator_left, numerator_right) = numerator
        .split(&half, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let (denominator_left, denominator_right) = denominator
        .split(&half, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let middle = start
        .checked_add(
            &end.checked_sub(start, limits)
                .and_then(|span| span.checked_mul(&half, limits))
                .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?,
            limits,
        )
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    prove_rational_cell(
        &difference_left,
        &numerator_left,
        &denominator_left,
        start,
        &middle,
        limit_squared,
        phase,
        quantity,
        depth + 1,
        max_depth,
        limits,
        budget,
    )?;
    prove_rational_cell(
        &difference_right,
        &numerator_right,
        &denominator_right,
        &middle,
        end,
        limit_squared,
        phase,
        quantity,
        depth + 1,
        max_depth,
        limits,
        budget,
    )
}

#[allow(clippy::result_large_err, clippy::too_many_arguments)]
fn prove_bernstein_cell(
    polynomial: &BernsteinPolynomial,
    limit_squared: &Rational,
    phase: usize,
    quantity: KinematicQuantity,
    depth: u32,
    max_depth: u32,
    limits: NumericLimits,
    budget: &mut WorkBudget,
) -> Result<Rational, VerifyError> {
    budget
        .charge(BudgetKind::Subdivision)
        .map_err(|_| VerifyError::Unknown(UnknownReason::BudgetExhausted))?;
    let upper = polynomial
        .controls()
        .iter()
        .max()
        .cloned()
        .ok_or(VerifyError::Unknown(UnknownReason::NumericLimit))?;
    if upper <= *limit_squared {
        return Ok(upper);
    }
    let midpoint = Rational::new(BigInt::from(1), BigInt::from(2), limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let witness = polynomial
        .evaluate(&midpoint, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    if witness > *limit_squared {
        return Err(VerifyError::Rejected(VerifyFailure::LimitViolation {
            phase,
            quantity,
            at: midpoint,
            value_squared: witness,
            limit_squared: limit_squared.clone(),
        }));
    }
    if depth >= max_depth {
        return Err(VerifyError::Unknown(UnknownReason::RefinementLimit));
    }
    let (left, right) = polynomial
        .split(&midpoint, limits)
        .map_err(|_| VerifyError::Unknown(UnknownReason::NumericLimit))?;
    let left_upper = prove_bernstein_cell(
        &left,
        limit_squared,
        phase,
        quantity,
        depth + 1,
        max_depth,
        limits,
        budget,
    )?;
    let right_upper = prove_bernstein_cell(
        &right,
        limit_squared,
        phase,
        quantity,
        depth + 1,
        max_depth,
        limits,
        budget,
    )?;
    Ok(left_upper.max(right_upper))
}
