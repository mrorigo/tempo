# Implemented motion model

## Geometry

Each path segment is an exact line or cubic Bézier segment on `u ∈ [0, 1]`.
`Path::new` requires a nonempty ordered sequence with exact shared endpoints
and no constant movement segment. Segment restrictions use exact de Casteljau
operations and preserve their original curve.

## Current trajectory subset

A `Trajectory` contains one `TranslationPhase` for each source segment in the
same order. Each phase has a degree-at-most-five Bernstein progress polynomial,
a positive rational tick duration, and shares one constant rational heading
direction. `sample_with_side` evaluates position and linear derivatives exactly
and selects the requested one-sided jerk at internal phase boundaries.

## Verification

`verify_trajectory` validates phase order, monotone progress, geometric
regularity, rest at the complete trajectory endpoints, and position/velocity/
acceleration continuity at joins. It then proves continuous linear speed,
acceleration, and jerk magnitude limits using squared polynomial Bernstein
hulls and bounded exact subdivision. Rational-time witnesses can reject a
candidate; incomplete proof work returns `Undetermined`.

The current verifier accepts only constant-heading holonomic translation.
Angular quantities are zero in that subset. Differential drive, variable
heading, spin/hold phases, wheel limits, axis/signed limits, and static
curvature constraints remain unimplemented.
