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

Current supported motion is constant-heading holonomic translation. Do not
model differential-drive, steering, actuator, or physical braking behavior as
if the current verifier checked it. The CLI and JSON DTO layer are not yet
implemented. See the [user guide](USER-GUIDE.md) and [integration status](integration.md).
