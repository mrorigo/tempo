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

/// Builds the deterministic non-stop candidate for connected positively
/// collinear line segments.
///
/// It uses `c = min(||G_i||_1 / B_i) / 4` and zero normalized endpoint
/// accelerations. Every path segment must be a line and every interior join
/// must have the same forward tangent direction. The returned candidate still
/// requires independent certification with [`verify_trajectory`].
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
    if base_ticks.len() != path.len() || base_ticks.contains(&0) {
        return Err(FlyThroughError::InvalidDurations);
    }
    let mut vectors = Vec::with_capacity(path.len());
    let mut l1_lengths = Vec::with_capacity(path.len());
    for (index, segment) in path.segments().iter().enumerate() {
        let points = match segment {
            crate::Segment::Line(points) => points,
            crate::Segment::CubicBezier(_) => {
                return Err(FlyThroughError::UnsupportedSegment { segment: index });
            }
        };
        let dx = points[1].x.checked_sub(&points[0].x, limits)?;
        let dy = points[1].y.checked_sub(&points[0].y, limits)?;
        let l1 = dx
            .checked_abs(limits)?
            .checked_add(&dy.checked_abs(limits)?, limits)?;
        vectors.push((dx, dy));
        l1_lengths.push(l1);
    }
    for index in 0..vectors.len().saturating_sub(1) {
        let (left_x, left_y) = &vectors[index];
        let (right_x, right_y) = &vectors[index + 1];
        let cross = left_x
            .checked_mul(right_y, limits)?
            .checked_sub(&left_y.checked_mul(right_x, limits)?, limits)?;
        let dot = left_x
            .checked_mul(right_x, limits)?
            .checked_add(&left_y.checked_mul(right_y, limits)?, limits)?;
        if !cross.is_zero() || !dot.numerator().is_positive() {
            return Err(FlyThroughError::IncompatibleJoin { boundary: index });
        }
    }
    let mut minimum_rate = None;
    for (length, ticks) in l1_lengths.iter().zip(base_ticks) {
        let rate = length.checked_div(&integer(*ticks, limits)?, limits)?;
        minimum_rate =
            Some(minimum_rate.map_or(rate.clone(), |current: Rational| current.min(rate)));
    }
    let four = integer(4, limits)?;
    let common_speed = minimum_rate
        .ok_or(FlyThroughError::InvalidDurations)?
        .checked_div(&four, limits)?;
    let zero = Rational::zero(limits)?;
    let mut phases = Vec::with_capacity(path.len());
    for (index, (length, ticks)) in l1_lengths.iter().zip(base_ticks).enumerate() {
        let base_duration = integer(*ticks, limits)?;
        let slope = common_speed
            .checked_mul(&base_duration, limits)?
            .checked_div(length, limits)?;
        let start_slope = if index == 0 { &zero } else { &slope };
        let end_slope = if index + 1 == path.len() {
            &zero
        } else {
            &slope
        };
        let progress = quintic_hermite_progress(start_slope, &zero, end_slope, &zero, limits)?;
        phases.push(TranslationPhase {
            segment: index,
            progress,
            duration_ticks: base_duration,
        });
    }
    Ok(Trajectory::new(path.clone(), heading, tick_scale, phases))
}

/// Errors while constructing a finite fly-through line candidate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum FlyThroughError {
    /// One or more phase durations are zero or the duration count mismatches path.
    InvalidDurations,
    /// A cubic segment is not supported by this line-specialized construction.
    UnsupportedSegment {
        /// Original segment index.
        segment: usize,
    },
    /// A non-stop boundary is not positively collinear.
    IncompatibleJoin {
        /// Boundary index between adjacent segments.
        boundary: usize,
    },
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
