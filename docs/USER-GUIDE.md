# User guide

Tempo currently exposes an exact Rust library for validated line/cubic paths,
bounded polynomial arithmetic, holonomic translation with constant or affine
rational heading laws, and limited constant-heading cubic/chart interchange.
The CLI accepts version 1 JSON requests for holonomic motion with a constant
heading or one affine direction-vector heading law per path segment.

## Current supported path

1. Construct rational coordinates and a nonempty exactly connected `Path`.
2. Create one constant rational `Direction2`, positive `TickScale`, and
   positive `MotionLimits`.
3. Use `parameterize` with a finite `DurationRequest` and `WorkBudget`, or build
   a `Trajectory` candidate directly.
4. Treat only `GenerationOutcome::Certified` or a successful
   `verify_trajectory` result as kinematically certified.
5. Bind the validated request's frame and length unit in `ExportIdentity`, then
   use `export_trajectory` to create same-time cubic translation and rational
   chart approximations. Call `check_pose_approximation` with the same identity
   when accepting a supplied approximation.

Export covers fixed stationary holds as constant-position pieces, in-place
rotations, and affine heading laws. Every exported chart piece has a linear
rational parameter law with an independently checked same-time angular bound.

The baseline generator uses one rest-to-rest quintic per original segment and
stops at every segment boundary. A deterministic line/cubic fly-through constructor is available separately. It
requires compatible tangent direction and endpoint curvature, and still requires
independent verification. `uniformly_dilate_candidate` applies one positive integer factor to every phase
duration. `dilate_rest_phase_block` can scale a selected contiguous block only
when both boundaries are exactly at rest. Both return candidates that require
re-verification.

## Limits

The verifier proves translational magnitude limits, angular magnitude limits,
and optional signed world-axis velocity, acceleration, and jerk intervals for
the supported holonomic heading laws. The Rust API also verifies explicit
stationary holds at route endpoints or knots when adjacent translation is at
rest, plus rest-to-rest in-place rotations with continuous angular limits.
The Rust API also checks per-wheel speed, acceleration, and jerk continuously
for straight fixed-heading translation and explicit spins, and can prove
optional signed longitudinal velocity, acceleration, and jerk intervals. The
CLI supports straight/spin differential-drive verification with one shared
direction. Curved differential-drive profiles, per-phase direction requests in
the CLI, and signed longitudinal limits in the CLI remain unsupported. Static curvature checks, collision
checking, actuator dynamics, or physical braking.
The exact differential-drive wheel mapping is available as a standalone
kinematics primitive. Arc-length bounds are diagnostics and are not used as the
authoritative time law.

## CLI

The CLI provides `validate`, `length`, `parameterize`, `stop`, `verify`, `sample`,
and `export`. Requests and candidates use canonical rational strings such as
`"10/1"` and unsigned integer strings such as `"10"`; unknown fields are
rejected. Inputs are limited to 16 MiB and 4096 path segments. Each work-budget
field is capped at 10,000,000 and `max_depth` at 64. A request includes
`schema_version`, `frame`, `length_unit`, `vehicle`, `seconds_per_tick`,
`heading`, ordered line/cubic `path`, six magnitude `limits`, a `timing` policy,
and finite `budget` fields. Optional `heading_laws` is an array matching the
path segment count; each item has rational `start` and `end` two-vectors. The
interpolated direction must not cross zero. Optional `holds` lists fixed
stationary durations at the route start or after a segment, with an explicit
heading. Hold headings must match adjacent translations, and the verifier
requires rest at each adjacent phase boundary. Fixed holds count toward the
requested total timing. Optional `rotations` lists an authorized in-place turn
at the route start or after a segment. Each turn gives `start` and `end`
rational direction vectors, Bernstein `progress_controls`, and positive
`duration_ticks`. Turns must be monotone, rest-to-rest, and heading-compatible
with adjacent translations; fixed turn durations count toward requested total
timing. Samples identify turn intervals with `is_rotate`. Optional
`knot_constraints` gives explicit `after_segment`, `stop_policy` (`allowed`,
`required`, or `forbidden`), and `turn_allowed` values. Required stops must be
at rest; forbidden stops require nonzero velocity through the knot; a listed
rotation requires `turn_allowed: true`. Constraints are carried into the
candidate and rechecked during verification. For compatible constant-heading
routes, `parameterize` selects the deterministic fly-through profile when a
no-stop constraint is present. Incompatible joins return no certified
candidate. Optional
`numeric_limits` sets the input,
intermediate, and raw rational component bit caps as unsigned integer strings;
when omitted, the specification defaults apply. Optional `axis_limits` gives
signed x/y velocity, acceleration, and jerk intervals; every interval must
contain zero. A `differential_drive` vehicle supplies positive `track_width`,
positive `wheel_radius`, and one `direction` (`forward` or `reverse`) for the
request, plus all six positive `wheel_limits`. The CLI verifies straight
fixed-heading translations and explicit spins with continuous per-wheel
speed, acceleration, and jerk bounds. Curved tangent-following phases are
reported as unsupported.

```sh
tempo validate request.json
tempo length request.json
tempo parameterize request.json > result.json
jq .candidate result.json > candidate.json
tempo stop stop-request.json > stop-result.json
tempo verify request.json candidate.json
printf '{"schema_version":1,"times":["0/1","5/1","10/1"]}\n' > times.json
tempo sample request.json candidate.json times.json
# export-config.json supplies version, tolerances, piece limit, chart resolution, and depth
tempo export request.json candidate.json export-config.json
```

`parameterize` writes a certified candidate plus conservative squared
derivative bounds. `stop` accepts a nested request, an authorized terminal path
location, a nonzero initial progress state, and a fixed duration. Its output
includes the non-rest boundary states needed by `verify` and `sample`. `export` requires a certified source candidate, applies a
bounded export policy, rechecks the generated same-time approximation, and
writes its piece controls and error bounds. `verify` checks the candidate again against the request.
Exit codes are 0 for success, 2 for a rejected/no-candidate result, 3 for
budget exhaustion or unresolved proof, and 4 for malformed input or I/O. Sampling accepts at most 10,000 sorted rational tick times, returns exact state
values, and reports whether the candidate passed verification during that
invocation. Code 5 means candidate identity does not match the request. This
initial DTO is a limited CLI schema, not the complete interchange schema in
[SPEC.md](SPEC.md).
See [PLAN.md](PLAN.md) for the remaining implementation gates.
