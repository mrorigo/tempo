// Rust guideline compliant 2026-12-26
use alloc::string::String;

use num_bigint::BigInt;

use crate::{
    CertifiedTrajectory, ExportConfig, ExportIdentity, ExportRotation, NumericLimits, Point2,
    PoseApproximation, Rational, WorkBudget, check_pose_approximation,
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
    identity: ExportIdentity,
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
        identity: ExportIdentity,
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
        if !is_canonical_node_rotation(&from_pose.rotation, limits)
            || !is_canonical_node_rotation(&to_pose.rotation, limits)
        {
            return Err(TemplateError::InvalidNodePose);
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
        if occupancy_approximation.identity != identity {
            return Err(TemplateError::IdentityMismatch);
        }
        if check_pose_approximation(
            &certified_motion,
            &occupancy_approximation,
            &identity,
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
        let first_rotation = first
            .rotation
            .start_direction(limits)
            .map_err(TemplateError::Scalar)?;
        let declared_from_rotation = from_pose
            .rotation
            .start_direction(limits)
            .map_err(TemplateError::Scalar)?;
        let last_rotation = last
            .rotation
            .end_direction(limits)
            .map_err(TemplateError::Scalar)?;
        let declared_to_rotation = to_pose
            .rotation
            .start_direction(limits)
            .map_err(TemplateError::Scalar)?;
        if first.translation[0] != from_pose.position
            || last.translation[3] != to_pose.position
            || first_rotation != declared_from_rotation
            || last_rotation != declared_to_rotation
        {
            return Err(TemplateError::PoseMismatch);
        }
        Ok(Self {
            profile_id,
            from_pose,
            to_pose,
            duration_ticks,
            identity,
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

    /// Returns the frame and length unit bound to this immutable edge.
    #[must_use]
    pub const fn identity(&self) -> &ExportIdentity {
        &self.identity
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

fn is_canonical_node_rotation(rotation: &ExportRotation, limits: NumericLimits) -> bool {
    let one = match Rational::one(limits) {
        Ok(value) => value,
        Err(_) => return false,
    };
    let minus_one = match one.checked_neg(limits) {
        Ok(value) => value,
        Err(_) => return false,
    };
    rotation.quadrant <= 3
        && rotation.z0 == rotation.z1
        && rotation.z0 >= minus_one
        && rotation.z0 <= one
}

/// Errors produced while constructing immutable edge templates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TemplateError {
    /// Profile identity is empty.
    EmptyProfileId,
    /// Duration must be positive.
    InvalidDuration,
    /// A canonical stationary node rotation must be one valid constant chart pose.
    InvalidNodePose,
    /// Exact source duration differs from the declared scheduler duration.
    DurationMismatch,
    /// A scheduler edge must start and finish at rest.
    NonRestMotion,
    /// Export identity differs from the checked source artifact.
    IdentityMismatch,
    /// Export did not pass complete independent validation.
    ExportNotCertified,
    /// Export endpoint does not equal the declared node pose.
    PoseMismatch,
    /// Exact scalar arithmetic failed.
    Scalar(crate::ScalarError),
    /// Source trajectory duration arithmetic failed.
    Trajectory(crate::TrajectoryError),
}
