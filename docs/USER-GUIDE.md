# User guide

Tempo currently exposes an exact Rust library for validated line/cubic paths,
bounded polynomial arithmetic, constant-heading holonomic translation, and a
limited cubic/chart interchange. The CLI shell does not parse requests yet.

## Current supported path

1. Construct rational coordinates and a nonempty exactly connected `Path`.
2. Create one constant rational `Direction2`, positive `TickScale`, and
   positive `MotionLimits`.
3. Use `parameterize` with a finite `DurationRequest` and `WorkBudget`, or build
   a `Trajectory` candidate directly.
4. Treat only `GenerationOutcome::Certified` or a successful
   `verify_trajectory` result as kinematically certified.
5. Use `export_trajectory` to create same-time cubic translation and rational
   chart approximations, then call `check_pose_approximation` when accepting a
   supplied approximation.

The baseline generator uses one rest-to-rest quintic per original segment and
stops at every segment boundary. A line-only fly-through constructor is
available separately and still requires independent verification.

## Limits

The verifier currently proves translational speed, acceleration, and jerk for
constant-heading holonomic motion. It does not implement differential drive,
varying heading, in-place turns, holds, angular or wheel kinematic checks,
static curvature checks, collision checking, actuator dynamics, or physical
braking. Arc-length bounds are diagnostics and are not used as the authoritative
time law.

There is no CLI JSON schema or serialization format yet. The public Rust types
are the current interface. See [SPEC.md](SPEC.md) for the broader proposed
contract and [PLAN.md](PLAN.md) for missing implementation gates.
