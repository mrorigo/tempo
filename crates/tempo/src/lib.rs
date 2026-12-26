// Rust guideline compliant 2026-12-26
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;

mod drive;
mod export;
mod geometry;
mod interval;
mod length;
mod planner;
mod polynomial;
mod scalar;
mod template;
mod trajectory;
mod units;
mod work;

pub use drive::{
    DerivativeTriplet, DifferentialDrive, DriveDirection, LongitudinalLimits, WheelKinematics,
    WheelLimits, WheelPhaseBounds, WheelQuantity, WheelSide,
};
pub use export::{
    ExportCheckFailure, ExportCheckOutcome, ExportConfig, ExportFailure, ExportIdentity,
    ExportOutcome, ExportPiece, ExportRotation, PoseApproximation, check_pose_approximation,
    export_trajectory,
};
pub use geometry::{
    GeometryError, Path, PathLocation, Point2, RegularityProof, RegularityResult, Segment,
};
pub use interval::{IntervalError, RationalInterval, SqrtBracket};
pub use length::{LengthBounds, LengthConfig, LengthError, SegmentLengthBounds, arc_length_bounds};
pub use planner::{
    DurationRequest, FlyThroughError, GenerateRequest, GenerationFailure, GenerationOutcome,
    StopFailure, StopOutcome, StopRequest, dilate_rest_phase_block, flythrough_candidate,
    flythrough_line_candidate, parameterize, plan_stop, quintic_hermite_progress,
    uniformly_dilate_candidate,
};
pub use polynomial::{BernsteinPolynomial, PolyError, Polynomial, StructureLimits};
pub use scalar::{NumericLimits, Rational, ScalarError};
pub use template::{CanonicalNodePose, EdgeTemplate, ProfileId, TemplateError};
pub use trajectory::{
    AxisLimits, AxisQuantity, BoundaryConditions, BoundarySide, BoundaryState, CertificationModel,
    CertifiedTrajectory, CoordinateAxis, DifferentialDriveCertification,
    DifferentialDriveVerifyFailure, DifferentialDriveVerifyOutcome, Direction2, HeadingLaw,
    HoldPhase, HolonomicCertification, KinematicQuantity, KnotConstraint, KnotStopPolicy,
    MotionLimits, PhaseBounds, RotatePhase, SignedLimit, StateAt, Trajectory, TrajectoryError,
    TranslationPhase, UnknownReason, VerificationConfig, VerifyFailure, VerifyOutcome,
    verify_differential_drive_trajectory,
    verify_differential_drive_trajectory_with_phase_directions,
    verify_differential_drive_trajectory_with_phase_directions_and_longitudinal_limits,
    verify_trajectory, verify_trajectory_with_axis_limits, verify_trajectory_with_boundaries,
};
pub use units::{FrameId, LengthUnit, TickScale, UnitError};
pub use work::{BudgetKind, WorkBudget, WorkError};
