# Integration contract status

Tempo has no hard dependency on Clearpath, Footprint, Interlock, Swarm, robot
middleware, or a control loop. The current interchange module approximates
certified motion, including fixed stationary holds, in-place rotations, and
affine heading laws, with same-time cubic translation and piecewise linear
rational rotation-chart pieces. It returns an in-memory checked artifact. The
CLI also has a limited version 1 JSON DTO for requests, candidates, and export
results; that DTO is not the complete serialized interchange contract.

`check_pose_approximation` reconstructs source phase polynomials, checks exact
time coverage and shared endpoint poses, recomputes position and angle error
bounds, and checks the export identity against the validated request. The
artifact retains the exact certified trajectory and certification model. The
minimal `EdgeTemplate` binds a certified rest-to-rest source, frame and length
unit, exact positive integer duration, node endpoint poses, profile identity,
and a checked complete export.

It does not carry body geometry, tracking/calibration uncertainty, scheduler
graph identity, or immutable serialized proof data. It makes no collision or
reservation claim. Production adapters must add those contracts and validate
against pinned upstream APIs before use.

## Stage 5 integration procedures

These procedures are the external integration cases for the Stage 5 vectors.
They describe plain data and scheduler behavior; they do not claim a live
adapter or physical execution test.

### E07 — integer movement and delayed departure

For a certified ten-tick edge, bind the template duration to ten and retain the
complete export domain `[0, 10]`. A departure at tick 100 maps the resource
interval to `[100, 110)` and the conservative occupancy interval to the
integration's declared endpoint convention. Reject a committed duration change
to nine and reject a shift whose checked endpoint exceeds the scheduler time
range. The matching destination node pose begins at tick 110.

### E08 — shared profile duration

For two otherwise compatible profiles with certified durations eight and
twelve, choose twelve only by explicitly dilating the faster candidate,
reverifying it, and regenerating its export. Bind both templates to twelve and
the same profile identity. Reject either template if its source endpoint is
non-rest or its exact duration differs. Do not stretch an existing template or
silently reconcile durations during insertion.

### E09 — occupancy uncertainty

Add exported position error, tracking error, and calibration error
conservatively: `1/20 + 1/10 + 1/100 = 4/25`. Add angular export error and
tracking error: `1/20 + 1/10 = 3/20` radians. For a body core radius bound of
two, include at least `2 * 3/20 = 3/10` rotational displacement in footprint
inflation, in addition to the position sum and other declared radii. Do not
infer collision freedom from the motion certificate; time jitter requires its
own bound.

### E10 — delayed arrival

If nominal duration has elapsed but the vehicle has not confirmed clearance,
keep the scheduler's live occupancy authorization. A new stop candidate,
phase stretch, or exported occupancy approximation is not a release event.
Release follows only the scheduler's explicit clear confirmation procedure.
