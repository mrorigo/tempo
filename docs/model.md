# Implemented motion model

## Geometry

Each path segment is an exact line or cubic Bézier segment on `u ∈ [0, 1]`.
`Path::new` requires a nonempty ordered sequence with exact shared endpoints
and no constant movement segment. Segment restrictions use exact de Casteljau
operations and preserve their original curve.

## Current trajectory subset

A `Trajectory` contains one `TranslationPhase` for each source segment in the
same order. Each phase has a degree-at-most-five Bernstein progress polynomial,
a positive rational tick duration, and one affine rational direction-vector
heading law. The older `Trajectory::new` constructor supplies a constant law;
`Trajectory::new_with_heading_laws` accepts one law per phase. `sample_with_side`
evaluates position and linear/angular derivatives exactly and selects the
requested one-sided jerk at internal phase boundaries.

## Verification

`verify_trajectory` validates phase order, monotone progress, geometric
regularity, rest at the complete trajectory endpoints, and position/velocity/
acceleration continuity at joins. It then proves continuous linear speed,
acceleration, and jerk magnitude limits using squared polynomial Bernstein
hulls and bounded exact subdivision. Angular speed, acceleration, and jerk for
affine heading laws are verified as rational functions by proving their exact
polynomial inequalities over the full phase interval. Rational-time witnesses
can reject a candidate; incomplete proof work returns `Undetermined`.

The current verifier accepts holonomic translation with constant or affine
heading laws whose direction interpolation never crosses zero, plus explicit
stationary holds and rest-to-rest in-place rotations at route endpoints or
knots. Rotation phases prove continuous angular limits and require exact
rest/heading agreement with adjacent translations. Differential-drive
trajectory profiles, continuous wheel limits, and static curvature constraints
remain unimplemented. The separate exact
`DifferentialDrive::wheel_kinematics` mapping is not a trajectory verifier.
`verify_differential_drive_trajectory` additionally proves wheel speed,
acceleration, and jerk limits for straight fixed-heading translations and
explicit spins. It rejects lateral motion and curved tangent-following phases
as unsupported.
The CLI request schema supports per-segment affine heading laws, fixed holds,
explicit rotations, and straight/spin differential-drive verification with
continuous wheel limits. The Rust API offers both a uniform direction and an
explicit direction per translation phase; phase direction changes are supported
when the phases stop at their shared knot. The CLI currently uses one direction
for all translation phases. Curved tangent-following differential-drive phases
remain unsupported. The Rust API also accepts optional signed axle velocity,
acceleration, and jerk intervals for continuous proof. Planned-stop requests
support constant heading and no holds.
Knot annotations can require or forbid translation stops and authorize turns;
annotated candidates are rejected when their stationary phases violate those
policies.
Export supports fixed holds, in-place rotations, and affine heading laws with
piecewise linear rational chart parameters and continuous angle proofs.
