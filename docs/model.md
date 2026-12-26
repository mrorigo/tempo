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
stationary holds at route endpoints or knots where adjacent translation is at
rest. Differential-drive trajectory profiles, in-place rotations, continuous
wheel limits, and static curvature constraints remain unimplemented. The separate exact
`DifferentialDrive::wheel_kinematics` mapping is not a trajectory verifier.
The CLI request schema supports per-segment affine heading laws and fixed holds
at route starts or knots. Planned-stop requests support constant heading and no
holds. Export currently rejects holds and variable heading explicitly.
