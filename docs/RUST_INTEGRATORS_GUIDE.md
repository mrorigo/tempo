# Rust integrators guide

The current library API is exported by the `tempo` crate. Construct exact
`Rational` values under a `NumericLimits` policy, validate a `Path`, and use
`parameterize` or construct `Trajectory` plus `TranslationPhase` values and
call `verify_trajectory`.

Only `CertifiedTrajectory` values may be passed to `export_trajectory` or used
to construct an `EdgeTemplate`. The export checker is available as
`check_pose_approximation`. A successful result covers kinematic and
same-time approximation properties only; it does not establish collision
freedom or authorize execution.

The core verifier and CLI request schema support holonomic translation with
constant or affine rational heading laws and explicit fixed holds at route
knots. The planned-stop CLI supports constant heading without holds; the
exporter currently rejects holds and variable heading. Do not model differential-drive, steering, actuator,
or physical braking behavior as if the current verifier checked it.
`DifferentialDrive::wheel_kinematics` provides the exact axle-to-wheel
derivative map, but the trajectory verifier does not yet certify
differential-drive profiles or wheel limits. The `tempo` CLI provides version 1 JSON
commands for validation, length bounds, parameterization, planned stops,
verification, sampling, and export. Its DTO is intentionally limited and does
not represent the complete interchange schema in the specification. See the
[user guide](USER-GUIDE.md) and [integration status](integration.md).
