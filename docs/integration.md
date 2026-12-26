# Integration contract status

Tempo has no hard dependency on Clearpath, Footprint, Interlock, Swarm, robot
middleware, or a control loop. The current interchange module approximates
constant-heading certified motion, including fixed stationary holds, with
same-time cubic translation and rational rotation-chart pieces. In-place
rotations and variable heading laws remain unsupported. It returns an
in-memory checked artifact. The CLI also has a limited version 1 JSON DTO for
requests, candidates, and export
results; that DTO is not the complete serialized interchange contract.

`check_pose_approximation` reconstructs source phase polynomials, checks exact
time coverage and shared endpoints, recomputes position error bounds, and
rechecks the rational angular dot/cross inequality. The minimal `EdgeTemplate`
binds a certified rest-to-rest source, exact positive integer duration, node
endpoint poses, profile identity, and a checked complete export.

The current edge wrapper does not bind coordinate frame, body geometry,
tracking/calibration uncertainty, scheduler graph identity, or immutable
serialization identity. It makes no collision or reservation claim. Production
adapters must add those contracts and validate against pinned upstream APIs
before use.
