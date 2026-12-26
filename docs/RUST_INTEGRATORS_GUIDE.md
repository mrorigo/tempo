# Rust integrators guide

The current library API is exported by the `tempo` crate. Construct exact
`Rational` values under a `NumericLimits` policy, validate a `Path`, and use
`parameterize` or construct `Trajectory` plus `TranslationPhase` values and
call `verify_trajectory`.

Only `CertifiedTrajectory` values may be passed to `export_trajectory` or used
to construct an `EdgeTemplate`. Bind the validated request's `FrameId` and
`LengthUnit` in `ExportIdentity`; the certified source also retains its exact
kinematic model, limits, and boundary conditions. The export checker is
available as `check_pose_approximation` and requires the same identity. A
successful result covers kinematic and same-time approximation properties
only; it does not establish collision freedom or authorize execution.

The core verifier supports holonomic translation with constant or affine
rational heading laws, explicit fixed holds, and rest-to-rest in-place
rotations at route knots. Rotations receive continuous angular limit proofs
and require exact rest and heading agreement with adjacent translations. The
CLI supports affine heading laws, fixed holds, and explicit rotations. The
planned-stop CLI supports constant heading without holds. The exporter
supports fixed holds, in-place rotations, and affine heading laws with a
same-time rational chart error proof. Do not model differential-drive,
steering, actuator, or physical braking behavior as if the current verifier
checked it.
`DifferentialDrive::wheel_kinematics` provides the exact axle-to-wheel
derivative map. `verify_differential_drive_trajectory` also proves continuous
per-wheel magnitude limits for straight fixed-heading translation and explicit
spins; curved tangent-following profiles are reported unsupported. The Rust
API accepts either one direction for all translation phases or an explicit
direction per phase; direction changes require a stopped join. The CLI also
supports this straight/spin subset with one request-wide forward/reverse
direction. The Rust API can additionally prove signed axle velocity,
acceleration, and jerk intervals through
`verify_differential_drive_trajectory_with_phase_directions_and_longitudinal_limits`.
The CLI does not expose those optional signed axle intervals yet. The `tempo`
CLI provides version 1 JSON
commands for validation, length bounds, parameterization, planned stops,
verification, sampling, and export. Its DTO is intentionally limited and does
not represent the complete interchange schema in the specification. See the
[user guide](USER-GUIDE.md) and [integration status](integration.md).
