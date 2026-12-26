// Rust guideline compliant 2026-12-26
use alloc::{boxed::Box, vec::Vec};

use num_bigint::BigInt;
use num_traits::Signed;

use crate::{
    BudgetKind, CertifiedTrajectory, Direction2, MotionLimits, NumericLimits, Path, Rational,
    TickScale, Trajectory, TranslationPhase, VerificationConfig, VerifyFailure, VerifyOutcome,
    WorkBudget, verify_trajectory,
};

/// A finite integer-tick duration request for baseline generation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DurationRequest {
    /// Find a certified trajectory with at most this many total ticks.
    AnyCertifiedWithin {
        /// Maximum total duration in ticks.
        max_ticks: u64,
    },
    /// Find a certified trajectory in the inclusive total-duration range.
    AtLeast {
        /// Minimum total duration in ticks.
        min_ticks: u64,
        /// Maximum total duration in ticks.
        max_ticks: u64,
    },
    /// Verify the baseline profile at exactly this total duration.
    ExactTicks {
        /// Required positive total duration in ticks.
        ticks: u64,
    },
}

/// Complete input for deterministic constant-heading baseline parameterization.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct GenerateRequest {
    /// Exact ordered spatial path.
    pub path: Path,
    /// Constant rational holonomic heading.
    pub heading: Direction2,
    /// Physical seconds represented by one tick.
    pub tick_scale: TickScale,
    /// Required continuous magnitude limits.
    pub limits: MotionLimits,
    /// Requested total duration policy.
    pub duration: DurationRequest,
    /// Continuous verifier subdivision depth.
    pub verification: VerificationConfig,
    /// Numeric resource policy.
    pub numeric_limits: NumericLimits,
}

/// Baseline generation result.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum GenerationOutcome {
    /// A complete trajectory passed the independent verifier.
    Certified {
        /// Opaque verified trajectory.
        trajectory: Box<CertifiedTrajectory>,
        /// Exact total duration in ticks.
        duration_ticks: Rational,
        /// Number of candidate durations tried.
        candidates_attempted: u64,
        /// Continuous derivative bounds from the verifier.
        bounds: Vec<crate::PhaseBounds>,
    },
    /// The finite supported candidate family produced no certified result.
    NoCertifiedTrajectory {
        /// Number of candidate durations tried.
        candidates_attempted: u64,
        /// Final or structural reason.
        reason: GenerationFailure,
    },
    /// A shared finite work budget prevented completion.
    BudgetExhausted {
        /// Completed operation counts by category.
        work: [u64; 4],
    },
}

/// Reasons baseline generation failed without claiming global infeasibility.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum GenerationFailure {
    /// The duration request was malformed.
    InvalidDurationRequest,
    /// No positive-duration profile fit the requested maximum.
    NoCandidateWithinDuration,
    /// The verifier rejected a candidate for a structural reason.
    Structural(Box<VerifyFailure>),
    /// Every attempted candidate failed a limit or remained unresolved.
    CandidateFamilyNotCertified,
}

/// Constructs the exact quintic Bernstein law for supplied normalized endpoint
/// progress derivatives.
///
/// `a0` and `a1` are first derivatives with respect to normalized phase time;
/// `b0` and `b1` are second derivatives in the same variable. Monotonicity is
/// not assumed and must be checked by the trajectory verifier.
///
/// # Errors
///
/// Returns a scalar resource error if any exact coefficient exceeds `limits`.
pub fn quintic_hermite_progress(
    a0: &Rational,
    b0: &Rational,
    a1: &Rational,
    b1: &Rational,
    limits: NumericLimits,
) -> Result<crate::BernsteinPolynomial, crate::ScalarError> {
    let zero = Rational::zero(limits)?;
    let one = Rational::one(limits)?;
    let five = integer(5, limits)?;
    let twenty = integer(20, limits)?;
    let two = integer(2, limits)?;
    let first_control = a0.checked_div(&five, limits)?;
    let second_control = b0
        .checked_div(&twenty, limits)?
        .checked_add(&first_control.checked_mul(&two, limits)?, limits)?;
    let fourth_control = one.checked_sub(&a1.checked_div(&five, limits)?, limits)?;
    let third_control = b1
        .checked_div(&twenty, limits)?
        .checked_add(&fourth_control.checked_mul(&two, limits)?, limits)?
        .checked_sub(&one, limits)?;
    Ok(crate::BernsteinPolynomial::new(alloc::vec![
        zero,
        first_control,
        second_control,
        third_control,
        fourth_control,
        one,
    ]))
}

/// Compatibility entry point for the deterministic line/cubic fly-through
/// candidate builder.
///
/// New code should call [`flythrough_candidate`] directly. The resulting
/// candidate still requires independent certification with
/// [`verify_trajectory`].
///
/// # Errors
///
/// Returns a typed error for incompatible geometry, invalid durations, or exact
/// arithmetic limits.
pub fn flythrough_line_candidate(
    path: &Path,
    heading: Direction2,
    tick_scale: TickScale,
    base_ticks: &[u64],
    limits: NumericLimits,
) -> Result<Trajectory, FlyThroughError> {
    flythrough_candidate(path, heading, tick_scale, base_ticks, limits)
}

/// Constructs a deterministic Hermite fly-through candidate for line and cubic
/// segments with compatible exact endpoint kinematics.
///
/// Every internal join receives a positive rational tangent velocity. The
/// right-side progress acceleration is solved so world acceleration agrees
/// exactly with the left side; the resulting quintics are still candidates
/// and must pass [`verify_trajectory`](crate::verify_trajectory).
///
/// # Errors
///
/// Returns [`FlyThroughError::InvalidDurations`] for invalid timing,
/// [`FlyThroughError::IncompatibleJoin`] for non-collinear tangents or
/// incompatible endpoint curvature, or an arithmetic error.
pub fn flythrough_candidate(
    path: &Path,
    heading: Direction2,
    tick_scale: TickScale,
    base_ticks: &[u64],
    limits: NumericLimits,
) -> Result<Trajectory, FlyThroughError> {
    if base_ticks.len() != path.len() || base_ticks.contains(&0) {
        return Err(FlyThroughError::InvalidDurations);
    }
    let zero = Rational::zero(limits)?;
    let one = Rational::one(limits)?;
    let four = integer(4, limits)?;
    let durations = base_ticks
        .iter()
        .map(|ticks| {
            integer(*ticks, limits)?
                .checked_mul(tick_scale.seconds_per_tick(), limits)
                .map_err(FlyThroughError::from)
        })
        .collect::<Result<Vec<_>, _>>()?;
    let mut start_rates = alloc::vec![zero.clone(); path.len()];
    let mut end_rates = alloc::vec![zero.clone(); path.len()];
    let mut start_accelerations = alloc::vec![zero.clone(); path.len()];
    let mut end_accelerations = alloc::vec![zero.clone(); path.len()];
    for boundary in 0..path.len().saturating_sub(1) {
        let (left_tangent, left_second) =
            endpoint_kinematics(&path.segments()[boundary], &one, limits)?;
        let (right_tangent, right_second) =
            endpoint_kinematics(&path.segments()[boundary + 1], &zero, limits)?;
        if (left_tangent.0.is_zero() && left_tangent.1.is_zero())
            || (right_tangent.0.is_zero() && right_tangent.1.is_zero())
        {
            return Err(FlyThroughError::IncompatibleJoin { boundary });
        }
        let cross = left_tangent
            .0
            .checked_mul(&right_tangent.1, limits)?
            .checked_sub(
                &left_tangent.1.checked_mul(&right_tangent.0, limits)?,
                limits,
            )?;
        let dot = left_tangent
            .0
            .checked_mul(&right_tangent.0, limits)?
            .checked_add(
                &left_tangent.1.checked_mul(&right_tangent.1, limits)?,
                limits,
            )?;
        if !cross.is_zero() || !dot.numerator().is_positive() {
            return Err(FlyThroughError::IncompatibleJoin { boundary });
        }
        let tangent_scale = if !left_tangent.0.is_zero() {
            right_tangent.0.checked_div(&left_tangent.0, limits)?
        } else {
            right_tangent.1.checked_div(&left_tangent.1, limits)?
        };
        if !tangent_scale.numerator().is_positive() {
            return Err(FlyThroughError::IncompatibleJoin { boundary });
        }
        let left_rate_cap =
            one.checked_div(&four.checked_mul(&durations[boundary], limits)?, limits)?;
        let right_rate_cap = tangent_scale
            .checked_div(&four.checked_mul(&durations[boundary + 1], limits)?, limits)?;
        let left_rate = left_rate_cap.min(right_rate_cap);
        let right_rate = left_rate.checked_div(&tangent_scale, limits)?;
        let left_rate_squared = left_rate.checked_mul(&left_rate, limits)?;
        let right_rate_squared = right_rate.checked_mul(&right_rate, limits)?;
        let common_acceleration_x = left_second.0.checked_mul(&left_rate_squared, limits)?;
        let common_acceleration_y = left_second.1.checked_mul(&left_rate_squared, limits)?;
        let progress_acceleration = if !right_tangent.0.is_zero() {
            common_acceleration_x
                .checked_sub(
                    &right_second.0.checked_mul(&right_rate_squared, limits)?,
                    limits,
                )?
                .checked_div(&right_tangent.0, limits)?
        } else {
            common_acceleration_y
                .checked_sub(
                    &right_second.1.checked_mul(&right_rate_squared, limits)?,
                    limits,
                )?
                .checked_div(&right_tangent.1, limits)?
        };
        let right_acceleration_x = right_second
            .0
            .checked_mul(&right_rate_squared, limits)?
            .checked_add(
                &right_tangent
                    .0
                    .checked_mul(&progress_acceleration, limits)?,
                limits,
            )?;
        let right_acceleration_y = right_second
            .1
            .checked_mul(&right_rate_squared, limits)?
            .checked_add(
                &right_tangent
                    .1
                    .checked_mul(&progress_acceleration, limits)?,
                limits,
            )?;
        if right_acceleration_x != common_acceleration_x
            || right_acceleration_y != common_acceleration_y
        {
            return Err(FlyThroughError::IncompatibleJoin { boundary });
        }
        end_rates[boundary] = left_rate;
        start_rates[boundary + 1] = right_rate;
        end_accelerations[boundary] = zero.clone();
        start_accelerations[boundary + 1] = progress_acceleration;
    }
    let mut phases = Vec::with_capacity(path.len());
    for (index, ticks) in base_ticks.iter().enumerate() {
        let normalized_start_rate = start_rates[index].checked_mul(&durations[index], limits)?;
        let normalized_end_rate = end_rates[index].checked_mul(&durations[index], limits)?;
        let duration_squared = durations[index].checked_mul(&durations[index], limits)?;
        let normalized_start_acceleration =
            start_accelerations[index].checked_mul(&duration_squared, limits)?;
        let normalized_end_acceleration =
            end_accelerations[index].checked_mul(&duration_squared, limits)?;
        let progress = quintic_hermite_progress(
            &normalized_start_rate,
            &normalized_start_acceleration,
            &normalized_end_rate,
            &normalized_end_acceleration,
            limits,
        )?;
        phases.push(TranslationPhase {
            segment: index,
            progress,
            duration_ticks: integer(*ticks, limits)?,
        });
    }
    Ok(Trajectory::new(path.clone(), heading, tick_scale, phases))
}

/// Uniformly dilates every phase duration in a connected trajectory by a
/// positive integer factor.
///
/// Geometry, progress laws, phase order, and joins are preserved. Physical
/// velocity, acceleration, and jerk scale by the inverse first, second, and
/// third powers of the factor. The returned candidate is not certified; callers
/// must run the verifier again under the dilated timing request.
///
/// # Errors
///
/// Returns [`FlyThroughError::InvalidDilation`] for factor zero, or an exact
/// arithmetic error when a duration exceeds `limits`.
pub fn uniformly_dilate_candidate(
    candidate: &Trajectory,
    factor: u64,
    limits: NumericLimits,
) -> Result<Trajectory, FlyThroughError> {
    if factor == 0 {
        return Err(FlyThroughError::InvalidDilation);
    }
    let factor = integer(factor, limits)?;
    let phases = candidate
        .phases()
        .iter()
        .map(|phase| {
            Ok(TranslationPhase {
                segment: phase.segment,
                progress: phase.progress.clone(),
                duration_ticks: phase.duration_ticks.checked_mul(&factor, limits)?,
            })
        })
        .collect::<Result<Vec<_>, crate::ScalarError>>()?;
    let rotations = candidate
        .rotations()
        .iter()
        .map(|rotate| {
            Ok(crate::RotatePhase {
                after_segment: rotate.after_segment,
                heading_law: rotate.heading_law.clone(),
                progress: rotate.progress.clone(),
                duration_ticks: rotate.duration_ticks.checked_mul(&factor, limits)?,
            })
        })
        .collect::<Result<Vec<_>, crate::ScalarError>>()?;
    Ok(Trajectory::new_with_stationary_phases(
        candidate.path().clone(),
        candidate.heading().clone(),
        candidate.heading_laws().to_vec(),
        candidate.holds().to_vec(),
        rotations,
        candidate.tick_scale().clone(),
        phases,
    ))
}

/// Dilates one contiguous certified phase block whose two boundaries are at rest.
///
/// Every selected phase receives the same positive integer factor. The function
/// rejects a block that begins or ends at a non-rest state, since that would
/// break continuity with an adjacent phase left at its original duration. The
/// returned trajectory is a candidate and must be independently re-verified.
///
/// # Errors
///
/// Returns [`FlyThroughError::InvalidPhaseBlock`] for invalid indices,
/// [`FlyThroughError::InvalidDilation`] for factor zero, or
/// [`FlyThroughError::NonRestDilationBoundary`] when either block boundary is
/// moving. Arithmetic and sampling failures are returned as typed errors.
pub fn dilate_rest_phase_block(
    certified: &CertifiedTrajectory,
    first_phase: usize,
    last_phase: usize,
    factor: u64,
    limits: NumericLimits,
) -> Result<Trajectory, FlyThroughError> {
    let source = certified.trajectory();
    if first_phase > last_phase || last_phase >= source.phases().len() {
        return Err(FlyThroughError::InvalidPhaseBlock);
    }
    if factor == 0 {
        return Err(FlyThroughError::InvalidDilation);
    }
    let block_start = source.translation_start_ticks(first_phase, limits)?;
    let block_end = source
        .translation_start_ticks(last_phase, limits)?
        .checked_add(&source.phases()[last_phase].duration_ticks, limits)?;
    let start_state = source.sample(&block_start, limits)?;
    let end_state = source.sample(&block_end, limits)?;
    if !state_at_rest(&start_state) || !state_at_rest(&end_state) {
        return Err(FlyThroughError::NonRestDilationBoundary);
    }
    let factor = integer(factor, limits)?;
    let phases = source
        .phases()
        .iter()
        .enumerate()
        .map(|(index, phase)| {
            let duration_ticks = if (first_phase..=last_phase).contains(&index) {
                phase.duration_ticks.checked_mul(&factor, limits)?
            } else {
                phase.duration_ticks.clone()
            };
            Ok(TranslationPhase {
                segment: phase.segment,
                progress: phase.progress.clone(),
                duration_ticks,
            })
        })
        .collect::<Result<Vec<_>, crate::ScalarError>>()?;
    let rotations = source
        .rotations()
        .iter()
        .map(|rotate| {
            let should_scale = rotate
                .after_segment
                .is_some_and(|index| first_phase <= index && index < last_phase);
            Ok(crate::RotatePhase {
                after_segment: rotate.after_segment,
                heading_law: rotate.heading_law.clone(),
                progress: rotate.progress.clone(),
                duration_ticks: if should_scale {
                    rotate.duration_ticks.checked_mul(&factor, limits)?
                } else {
                    rotate.duration_ticks.clone()
                },
            })
        })
        .collect::<Result<Vec<_>, crate::ScalarError>>()?;
    Ok(Trajectory::new_with_stationary_phases(
        source.path().clone(),
        source.heading().clone(),
        source.heading_laws().to_vec(),
        source.holds().to_vec(),
        rotations,
        source.tick_scale().clone(),
        phases,
    ))
}

fn state_at_rest(state: &crate::StateAt) -> bool {
    state.velocity_x.is_zero()
        && state.velocity_y.is_zero()
        && state.acceleration_x.is_zero()
        && state.acceleration_y.is_zero()
        && state.angular_velocity.is_zero()
        && state.angular_acceleration.is_zero()
}

type ExactVector2 = (Rational, Rational);

fn endpoint_kinematics(
    segment: &crate::Segment,
    at: &Rational,
    limits: NumericLimits,
) -> Result<(ExactVector2, ExactVector2), FlyThroughError> {
    let (dx, dy) = segment.derivative_polynomials(limits)?;
    let hx = dx.derivative(limits)?;
    let hy = dy.derivative(limits)?;
    Ok((
        (dx.evaluate(at, limits)?, dy.evaluate(at, limits)?),
        (hx.evaluate(at, limits)?, hy.evaluate(at, limits)?),
    ))
}

/// Errors while constructing a finite line/cubic fly-through candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FlyThroughError {
    /// One or more phase durations are zero or the duration count mismatches path.
    InvalidDurations,
    /// Uniform dilation factor must be positive.
    InvalidDilation,
    /// The requested inclusive phase range is invalid.
    InvalidPhaseBlock,
    /// A selected block boundary is not exactly at rest.
    NonRestDilationBoundary,
    /// Exact trajectory sampling failed while checking a block boundary.
    Trajectory(crate::TrajectoryError),
    /// A non-stop boundary has incompatible tangent direction or curvature.
    IncompatibleJoin {
        /// Boundary index between adjacent segments.
        boundary: usize,
    },
    /// Geometry or exact polynomial evaluation failed.
    Geometry(crate::GeometryError),
    /// Polynomial endpoint evaluation failed.
    Polynomial(crate::PolyError),
    /// Exact arithmetic failed.
    Scalar(crate::ScalarError),
}

/// Explicit fixed-duration candidate for a planned stop at an authorized knot.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct StopRequest {
    /// Exact path span; the current implementation accepts one segment.
    pub path: Path,
    /// Caller-authorized terminal path location.
    pub authorized_stop: crate::PathLocation,
    /// Constant rational heading direction.
    pub heading: Direction2,
    /// Physical seconds represented by one tick.
    pub tick_scale: TickScale,
    /// Known nonnegative initial progress rate in inverse seconds.
    pub initial_progress_rate: Rational,
    /// Known initial progress acceleration in inverse seconds squared.
    pub initial_progress_acceleration: Rational,
    /// Fixed positive movement duration in ticks.
    pub duration_ticks: u64,
    /// Required kinematic magnitude limits.
    pub limits: MotionLimits,
    /// Continuous verifier subdivision depth.
    pub verification: VerificationConfig,
    /// Exact arithmetic policy.
    pub numeric_limits: NumericLimits,
}

/// Outcome of an explicit fixed-duration planned-stop candidate.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum StopOutcome {
    /// The non-rest-to-rest candidate passed complete supported verification.
    Certified {
        /// Opaque verified mathematical trajectory.
        trajectory: Box<CertifiedTrajectory>,
        /// Per-phase conservative squared magnitude bounds.
        bounds: Vec<crate::PhaseBounds>,
    },
    /// The supplied candidate was rejected or unsupported.
    NoCertifiedTrajectory {
        /// Exact structural or candidate evidence.
        reason: StopFailure,
    },
    /// A finite work budget prevented completion.
    BudgetExhausted {
        /// Completed operation counts by category.
        work: [u64; 4],
    },
}

/// Planned-stop candidate failure.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum StopFailure {
    /// Only one source segment is supported by this fixed-span candidate.
    UnsupportedPathShape,
    /// Authorized endpoint does not identify the exact end of the supplied path.
    UnauthorizedEndpoint,
    /// Duration or initial progress rate is invalid.
    InvalidBoundaryRequest,
    /// Continuous verifier rejected the candidate.
    Verification(Box<VerifyFailure>),
    /// Required proof work remained unresolved.
    Undetermined(crate::UnknownReason),
    /// Numeric resource bound prevented candidate construction.
    NumericLimit,
}

/// Generates and verifies one fixed-duration planned stop along one path segment.
///
/// The supplied endpoint must be the exact terminal knot and is treated as an
/// explicit caller authorization. This creates only a kinematic reference; it
/// does not establish physical braking or permit a scheduler lock to shrink.
pub fn plan_stop(request: &StopRequest, budget: &mut WorkBudget) -> StopOutcome {
    if request.path.len() != 1 {
        return StopOutcome::NoCertifiedTrajectory {
            reason: StopFailure::UnsupportedPathShape,
        };
    }
    let zero = match Rational::zero(request.numeric_limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let one = match Rational::one(request.numeric_limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    if request.authorized_stop.segment != 0
        || request.authorized_stop.u != one
        || request.duration_ticks == 0
        || request.initial_progress_rate < zero
    {
        return StopOutcome::NoCertifiedTrajectory {
            reason: if request.authorized_stop.segment != 0 || request.authorized_stop.u != one {
                StopFailure::UnauthorizedEndpoint
            } else {
                StopFailure::InvalidBoundaryRequest
            },
        };
    }
    if budget.charge(BudgetKind::Candidate).is_err() {
        return StopOutcome::BudgetExhausted {
            work: budget.usage(),
        };
    }
    let limits = request.numeric_limits;
    let duration_ticks = match integer(request.duration_ticks, limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let duration_seconds =
        match duration_ticks.checked_mul(request.tick_scale.seconds_per_tick(), limits) {
            Ok(value) => value,
            Err(_) => {
                return StopOutcome::NoCertifiedTrajectory {
                    reason: StopFailure::NumericLimit,
                };
            }
        };
    let duration_squared = match duration_seconds.checked_mul(&duration_seconds, limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let a0 = match duration_seconds.checked_mul(&request.initial_progress_rate, limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let b0 = match duration_squared.checked_mul(&request.initial_progress_acceleration, limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let progress = match quintic_hermite_progress(&a0, &b0, &zero, &zero, limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let phase = TranslationPhase {
        segment: 0,
        progress,
        duration_ticks: duration_ticks.clone(),
    };
    let candidate = Trajectory::new(
        request.path.clone(),
        request.heading.clone(),
        request.tick_scale.clone(),
        alloc::vec![phase],
    );
    let segment = match request.path.segments().first() {
        Some(segment) => segment,
        None => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::UnsupportedPathShape,
            };
        }
    };
    let (gx, gy) = match segment.derivative_polynomials(limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let hx = match gx.derivative(limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let hy = match gy.derivative(limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let gx0 = match gx.evaluate(&zero, limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let gy0 = match gy.evaluate(&zero, limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let hx0 = match hx.evaluate(&zero, limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let hy0 = match hy.evaluate(&zero, limits) {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let rate_squared = match request
        .initial_progress_rate
        .checked_mul(&request.initial_progress_rate, limits)
    {
        Ok(value) => value,
        Err(_) => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let start = match (
        gx0.checked_mul(&request.initial_progress_rate, limits),
        gy0.checked_mul(&request.initial_progress_rate, limits),
        hx0.checked_mul(&rate_squared, limits).and_then(|value| {
            value.checked_add(
                &gx0.checked_mul(&request.initial_progress_acceleration, limits)?,
                limits,
            )
        }),
        hy0.checked_mul(&rate_squared, limits).and_then(|value| {
            value.checked_add(
                &gy0.checked_mul(&request.initial_progress_acceleration, limits)?,
                limits,
            )
        }),
    ) {
        (Ok(vx), Ok(vy), Ok(ax), Ok(ay)) => crate::BoundaryState {
            velocity_x: vx,
            velocity_y: vy,
            acceleration_x: ax,
            acceleration_y: ay,
        },
        _ => {
            return StopOutcome::NoCertifiedTrajectory {
                reason: StopFailure::NumericLimit,
            };
        }
    };
    let end = crate::BoundaryState {
        velocity_x: zero.clone(),
        velocity_y: zero.clone(),
        acceleration_x: zero.clone(),
        acceleration_y: zero,
    };
    let boundaries = crate::BoundaryConditions { start, end };
    match crate::verify_trajectory_with_boundaries(
        &candidate,
        &request.limits,
        &boundaries,
        request.verification,
        limits,
        budget,
    ) {
        VerifyOutcome::Certified { trajectory, bounds } => {
            StopOutcome::Certified { trajectory, bounds }
        }
        VerifyOutcome::Rejected { reason } => StopOutcome::NoCertifiedTrajectory {
            reason: StopFailure::Verification(Box::new(reason)),
        },
        VerifyOutcome::Undetermined { reason, .. } => {
            if reason == crate::UnknownReason::BudgetExhausted {
                StopOutcome::BudgetExhausted {
                    work: budget.usage(),
                }
            } else {
                StopOutcome::NoCertifiedTrajectory {
                    reason: StopFailure::Undetermined(reason),
                }
            }
        }
    }
}

impl From<crate::ScalarError> for FlyThroughError {
    fn from(value: crate::ScalarError) -> Self {
        Self::Scalar(value)
    }
}

impl From<crate::GeometryError> for FlyThroughError {
    fn from(value: crate::GeometryError) -> Self {
        Self::Geometry(value)
    }
}

impl From<crate::PolyError> for FlyThroughError {
    fn from(value: crate::PolyError) -> Self {
        Self::Polynomial(value)
    }
}

impl From<crate::TrajectoryError> for FlyThroughError {
    fn from(value: crate::TrajectoryError) -> Self {
        Self::Trajectory(value)
    }
}

/// Generates fixed-family rest-to-rest quintic profiles and verifies each one.
///
/// This baseline uses one quintic smoothstep per original segment with a stop at
/// each segment boundary. It supports the constant-heading holonomic model
/// currently implemented by the verifier. A failed candidate family does not
/// prove that no other time law is feasible.
pub fn parameterize(request: &GenerateRequest, budget: &mut WorkBudget) -> GenerationOutcome {
    let mut durations = match CandidateDurations::new(request.duration) {
        Some(durations) => durations,
        None => {
            return GenerationOutcome::NoCertifiedTrajectory {
                candidates_attempted: 0,
                reason: GenerationFailure::InvalidDurationRequest,
            };
        }
    };
    let mut candidates_attempted = 0_u64;
    let mut saw_limit_or_unknown = false;
    while let Some(total_ticks) = durations.next() {
        if budget.charge(BudgetKind::Candidate).is_err() {
            return GenerationOutcome::BudgetExhausted {
                work: budget.usage(),
            };
        }
        candidates_attempted = candidates_attempted.saturating_add(1);
        let candidate = match candidate_at_duration(request, total_ticks) {
            Ok(candidate) => candidate,
            Err(_) => {
                return GenerationOutcome::NoCertifiedTrajectory {
                    candidates_attempted,
                    reason: GenerationFailure::NoCandidateWithinDuration,
                };
            }
        };
        match verify_trajectory(
            &candidate,
            &request.limits,
            request.verification,
            request.numeric_limits,
            budget,
        ) {
            VerifyOutcome::Certified { trajectory, bounds } => {
                return GenerationOutcome::Certified {
                    trajectory,
                    duration_ticks: match integer(total_ticks, request.numeric_limits) {
                        Ok(value) => value,
                        Err(_) => {
                            return GenerationOutcome::NoCertifiedTrajectory {
                                candidates_attempted,
                                reason: GenerationFailure::CandidateFamilyNotCertified,
                            };
                        }
                    },
                    candidates_attempted,
                    bounds,
                };
            }
            VerifyOutcome::Rejected {
                reason: VerifyFailure::Structural(reason),
            } => {
                return GenerationOutcome::NoCertifiedTrajectory {
                    candidates_attempted,
                    reason: GenerationFailure::Structural(Box::new(VerifyFailure::Structural(
                        reason,
                    ))),
                };
            }
            VerifyOutcome::Rejected { .. } => saw_limit_or_unknown = true,
            VerifyOutcome::Undetermined {
                reason: crate::UnknownReason::BudgetExhausted,
                ..
            } => {
                return GenerationOutcome::BudgetExhausted {
                    work: budget.usage(),
                };
            }
            VerifyOutcome::Undetermined { .. } => saw_limit_or_unknown = true,
        }
    }
    GenerationOutcome::NoCertifiedTrajectory {
        candidates_attempted,
        reason: if saw_limit_or_unknown {
            GenerationFailure::CandidateFamilyNotCertified
        } else {
            GenerationFailure::NoCandidateWithinDuration
        },
    }
}

fn candidate_at_duration(
    request: &GenerateRequest,
    total_ticks: u64,
) -> Result<Trajectory, crate::TrajectoryError> {
    if total_ticks == 0 || request.path.is_empty() {
        return Err(crate::TrajectoryError::NonPositiveDuration);
    }
    let segment_count =
        u64::try_from(request.path.len()).map_err(|_| crate::TrajectoryError::InvalidProgress)?;
    let phase_duration = integer(total_ticks, request.numeric_limits)
        .map_err(crate::TrajectoryError::Scalar)?
        .checked_div(
            &integer(segment_count, request.numeric_limits)
                .map_err(crate::TrajectoryError::Scalar)?,
            request.numeric_limits,
        )
        .map_err(crate::TrajectoryError::Scalar)?;
    let zero = integer(0, request.numeric_limits).map_err(crate::TrajectoryError::Scalar)?;
    let one = integer(1, request.numeric_limits).map_err(crate::TrajectoryError::Scalar)?;
    let progress = crate::BernsteinPolynomial::new(alloc::vec![
        zero.clone(),
        zero.clone(),
        zero.clone(),
        one.clone(),
        one.clone(),
        one,
    ]);
    let phases = (0..request.path.len())
        .map(|segment| TranslationPhase {
            segment,
            progress: progress.clone(),
            duration_ticks: phase_duration.clone(),
        })
        .collect();
    Ok(Trajectory::new(
        request.path.clone(),
        request.heading.clone(),
        request.tick_scale.clone(),
        phases,
    ))
}

fn integer(value: u64, limits: NumericLimits) -> Result<Rational, crate::ScalarError> {
    Rational::from_integer(BigInt::from(value), limits)
}

enum CandidateDurations {
    Exact {
        ticks: u64,
        emitted: bool,
    },
    Doubling {
        current: u64,
        maximum: u64,
        finished: bool,
    },
    Range {
        current: u64,
        maximum: u64,
        finished: bool,
    },
}

impl CandidateDurations {
    fn new(request: DurationRequest) -> Option<Self> {
        match request {
            DurationRequest::ExactTicks { ticks } if ticks > 0 => Some(Self::Exact {
                ticks,
                emitted: false,
            }),
            DurationRequest::AnyCertifiedWithin { max_ticks } if max_ticks > 0 => {
                Some(Self::Doubling {
                    current: 1,
                    maximum: max_ticks,
                    finished: false,
                })
            }
            DurationRequest::AtLeast {
                min_ticks,
                max_ticks,
            } if min_ticks > 0 && min_ticks <= max_ticks => Some(Self::Range {
                current: min_ticks,
                maximum: max_ticks,
                finished: false,
            }),
            _ => None,
        }
    }

    fn next(&mut self) -> Option<u64> {
        match self {
            Self::Exact { ticks, emitted } => {
                if *emitted {
                    None
                } else {
                    *emitted = true;
                    Some(*ticks)
                }
            }
            Self::Doubling {
                current,
                maximum,
                finished,
            } => {
                if *finished {
                    return None;
                }
                let value = *current;
                if value >= *maximum {
                    *finished = true;
                } else {
                    *current = value.checked_mul(2).unwrap_or(*maximum).min(*maximum);
                }
                Some(value)
            }
            Self::Range {
                current,
                maximum,
                finished,
            } => {
                if *finished {
                    return None;
                }
                let value = *current;
                if value >= *maximum {
                    *finished = true;
                } else if let Some(next) = value.checked_add(1) {
                    *current = next;
                } else {
                    *finished = true;
                }
                Some(value)
            }
        }
    }
}
