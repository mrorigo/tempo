// Rust guideline compliant 2026-12-26
use alloc::string::String;

use num_bigint::BigInt;

use crate::{
    CertifiedTrajectory, ExportConfig, ExportRotation, NumericLimits, Point2, PoseApproximation,
    Rational, WorkBudget, check_pose_approximation,
};

/// Caller-bound immutable vehicle/body profile identity.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ProfileId(String);

impl ProfileId {
    /// Creates a nonempty profile identity.
    ///
    /// # Errors
    ///
    /// Returns [`TemplateError::EmptyProfileId`] for an empty or whitespace-only
    /// name.
    pub fn new(value: String) -> Result<Self, TemplateError> {
        if value.trim().is_empty() {
            return Err(TemplateError::EmptyProfileId);
        }
        Ok(Self(value))
    }

    /// Returns the profile identity string.
    #[must_use]
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// A canonical stationary scheduler-node pose in rational interchange form.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct CanonicalNodePose {
    /// Exact reference-point position.
    pub position: Point2,
    /// Rational unit rotation chart value.
    pub rotation: ExportRotation,
}

/// An immutable fixed-duration rest-to-rest movement and occupancy template.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct EdgeTemplate {
    profile_id: ProfileId,
    from_pose: CanonicalNodePose,
    to_pose: CanonicalNodePose,
    duration_ticks: u64,
    certified_motion: CertifiedTrajectory,
    occupancy_approximation: PoseApproximation,
}

impl EdgeTemplate {
    /// Validates and binds a certified motion to its complete occupancy export.
    ///
    /// The duration must be positive and match the exact trajectory duration.
    /// Source and destination positions/rotations must match the exported
    /// endpoints exactly. This constructor does not make a scheduling commitment.
    ///
    /// # Errors
    ///
    /// Returns a typed error for invalid duration, pose, source binding, or an
    /// unverified/mismatched export.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        profile_id: ProfileId,
        from_pose: CanonicalNodePose,
        to_pose: CanonicalNodePose,
        duration_ticks: u64,
        certified_motion: CertifiedTrajectory,
        occupancy_approximation: PoseApproximation,
        export_config: &ExportConfig,
        limits: NumericLimits,
        budget: &mut WorkBudget,
    ) -> Result<Self, TemplateError> {
        if duration_ticks == 0 {
            return Err(TemplateError::InvalidDuration);
        }
        if !certified_motion.is_rest_to_rest() {
            return Err(TemplateError::NonRestMotion);
        }
        let duration = Rational::from_integer(BigInt::from(duration_ticks), limits)
            .map_err(TemplateError::Scalar)?;
        let source = certified_motion.trajectory();
        if source
            .duration_ticks(limits)
            .map_err(TemplateError::Trajectory)?
            != duration
        {
            return Err(TemplateError::DurationMismatch);
        }
        if check_pose_approximation(
            &certified_motion,
            &occupancy_approximation,
            export_config,
            limits,
            budget,
        ) != crate::ExportCheckOutcome::Certified
        {
            return Err(TemplateError::ExportNotCertified);
        }
        let first = occupancy_approximation
            .pieces
            .first()
            .ok_or(TemplateError::ExportNotCertified)?;
        let last = occupancy_approximation
            .pieces
            .last()
            .ok_or(TemplateError::ExportNotCertified)?;
        if first.translation[0] != from_pose.position
            || last.translation[3] != to_pose.position
            || first.rotation != from_pose.rotation
            || last.rotation != to_pose.rotation
        {
            return Err(TemplateError::PoseMismatch);
        }
        Ok(Self {
            profile_id,
            from_pose,
            to_pose,
            duration_ticks,
            certified_motion,
            occupancy_approximation,
        })
    }

    /// Returns the caller-bound profile identity.
    #[must_use]
    pub const fn profile_id(&self) -> &ProfileId {
        &self.profile_id
    }

    /// Returns the canonical source node pose.
    #[must_use]
    pub const fn from_pose(&self) -> &CanonicalNodePose {
        &self.from_pose
    }

    /// Returns the canonical destination node pose.
    #[must_use]
    pub const fn to_pose(&self) -> &CanonicalNodePose {
        &self.to_pose
    }

    /// Returns the immutable positive integer duration in ticks.
    #[must_use]
    pub const fn duration_ticks(&self) -> u64 {
        self.duration_ticks
    }

    /// Returns the authoritative certified mathematical trajectory.
    #[must_use]
    pub const fn certified_motion(&self) -> &CertifiedTrajectory {
        &self.certified_motion
    }

    /// Returns the certified fixed-time occupancy approximation.
    #[must_use]
    pub const fn occupancy_approximation(&self) -> &PoseApproximation {
        &self.occupancy_approximation
    }
}

/// Errors produced while constructing immutable edge templates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TemplateError {
    /// Profile identity is empty.
    EmptyProfileId,
    /// Duration must be positive.
    InvalidDuration,
    /// Exact source duration differs from the declared scheduler duration.
    DurationMismatch,
    /// A scheduler edge must start and finish at rest.
    NonRestMotion,
    /// Export did not pass complete independent validation.
    ExportNotCertified,
    /// Export endpoint does not equal the declared node pose.
    PoseMismatch,
    /// Exact scalar arithmetic failed.
    Scalar(crate::ScalarError),
    /// Source trajectory duration arithmetic failed.
    Trajectory(crate::TrajectoryError),
}
