# User guide

Tempo currently exposes an exact Rust library for validated line/cubic paths,
bounded polynomial arithmetic, constant-heading holonomic translation, and a
limited cubic/chart interchange. The CLI accepts version 1 JSON requests for the currently supported constant-heading holonomic model.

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

## CLI

The CLI provides `validate`, `length`, `parameterize`, and `verify`. Every
request and candidate uses canonical rational strings such as `"10/1"` and unsigned integers such as `"10"`; it rejects unknown fields. Inputs are limited to 16 MiB and 4096 path segments; each work-budget field is capped at 10,000,000 and `max_depth` at 64. A request includes
`schema_version`, `frame`, `length_unit`, `vehicle`, `seconds_per_tick`,
`heading`, ordered line/cubic `path`, six `limits`, a `timing` policy, and
finite `budget` fields. `vehicle.kind` must be `holonomic`; differential-drive
requests are recognized and reported as unsupported.

```sh
tempo validate request.json
tempo length request.json
tempo parameterize request.json > result.json
jq .candidate result.json > candidate.json
tempo verify request.json candidate.json
```

`parameterize` writes a certified candidate plus conservative squared
derivative bounds. `verify` checks the candidate again against the request.
Exit codes are 0 for success, 2 for a rejected/no-candidate result, 3 for
budget exhaustion or unresolved proof, and 4 for malformed input or I/O. Code
5 means candidate identity does not match the request. This initial DTO is a
limited CLI schema, not the complete interchange schema in [SPEC.md](SPEC.md).
See [PLAN.md](PLAN.md) for the remaining implementation gates.
