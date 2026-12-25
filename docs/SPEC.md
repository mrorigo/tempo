# Tempo — Certified path-preserving trajectory generation

**Version:** 0.1.0-draft  
**Status:** Proposed normative implementation specification  
**Date:** 2026-12-26  
**Language:** Rust  
**License:** MIT OR Apache-2.0 (proposed)  
**Audience:** Implementers, reviewers, integrators and autonomous coding agents

## 0. Implementation mandate

Implement Tempo as an independent, deterministic Rust library that converts a prescribed planar spatial path into an executable **mathematical motion trajectory** respecting explicitly modeled kinematic limits. Tempo decides how quickly to progress along the given geometry, when to stop, and how to orient supported vehicle models. It must not secretly replace the supplied path with a different one.

The first use case is autonomous mobile robots in a warehouse. The library MUST be useful independently for industrial motion planning, animation, simulation and other planar mechanisms. It MUST NOT have a hard dependency on clearpath, Footprint, Interlock, Swarm, robot middleware or a particular control loop.

Primary deliverables:
1. A validated path and motion model with explicit geometry, time, heading and derivatives.
2. A deterministic, certified-feasible rest-to-rest time-parameterization algorithm, with continuous fly-through where supported by compatible geometry.
3. Independent continuous-domain verification of speed, acceleration, jerk and supported vehicle constraints.
4. Integration-neutral export of time-polynomial translation and conservative orientation/time approximation contracts.
5. Fixed-duration rest-to-rest movement templates suitable for a discrete-time reservation scheduler.

Implement mandatory stages in §20 in order. Optimize only after correctness and independent verification. A successful demonstration, sampled speed profile or visually smooth curve is not evidence that a continuous-time limit holds.

### 0.1 Normative language

MUST, MUST NOT, REQUIRED, SHALL and SHALL NOT denote mandatory requirements. SHOULD denotes a recommendation that may be departed from with documented justification. MAY denotes an option. Rust signatures are conceptual API contracts, not existing code. Explicit future sections are not v0.1 release requirements.

### 0.2 Scope

| Tempo owns | Tempo does not own |
|---|---|
| Parametric geometry validation and derivative bounds | Spatial obstacle-avoidance routing or changing path geometry |
| Path progress time laws, stops, finite duration | Geometric collision detection or swept footprint certification |
| Planar tangent-aligned and holonomic models | Task assignment, traffic reservation or fleet authority |
| Continuous kinematic limit certification | Dynamic torque, friction, mass, stability or actuator control |
| Predictable rest-to-rest motion and in-place turns | Local emergency stops or certified physical braking |
| Exact trajectory sampling and bounded interchange approximations | Localization, tracking, command transport or sensor fusion |
| Local time shifting, duration fitting and integer tick quantization | Changing an already committed schedule without external revalidation |

### 0.3 Assurance boundary

**Invariant T:** A result marked CertifiedTrajectory is a finite, continuous pose trajectory following the prescribed ordered spatial path (except explicitly authorized stationary rotations) whose supported kinematic quantities lie within all declared bounds for every modeled continuous instant, including the applicable one-sided endpoint derivatives.

This is not a guarantee of physical execution, collision freedom, real-time response, reachability under unmodeled dynamics, safety certification or compliance with any safety standard. Wheel commands are mathematical kinematic references, not control outputs. A vehicle with limited torque, traction, steering or tracking may not realize even a certified kinematic reference.

Physical deployment requires appropriate independent local safety systems, verified body shape, uncertainty, actuator dynamics and stopping assumptions. Tempo cannot prove clearance from a path-routing margin alone. A pause is only permissible at a caller-designated location, not any point that happens to lie on a collision-free centerline. Scheduled arrival is an objective, not confirmation of physical arrival.

## 1. Design and packaging

### 1.1 Principles

- Preserve geometry exactly and distinguish a time law from a spatial curve.
- Prefer deterministic conservative sufficient proofs over approximate acceptance.
- Use integer/rational inputs for normative reproducibility; no hidden float epsilon.
- Define stop, continuity, heading, derivative and time-boundary semantics precisely.
- Keep a complete authoritative trajectory, not merely sampled waypoints.
- Report unsupported model, proven infeasibility, bounded-search failure and unverified result separately.
- Separate generation from verification; caller-provided trajectories receive the same checks.
- No hidden runtime or external project dependency; adapters outside the core.

### 1.2 Workspace

```text
tempo/
  Cargo.toml
  SPEC.md
  README.md
  LICENSE-MIT
  LICENSE-APACHE
  crates/
    tempo/
    tempo-cli/
  docs/
    model.md
    numerics.md
    integration.md
    benchmarks.md
    decisions.md
  tests/fixtures/
  examples/
  .github/workflows/ci.yml
```

Core conceptual modules: scalar, polynomial, path, heading, vehicle, limits, profile, trajectory, planner, verifier, export, diagnostics. Internal layout may change; avoid premature crate splitting.

- Rust edition 2024, proposed MSRV 1.85; validate or document a justified adjustment.
- `no_std + alloc` with default features disabled; optional `std` convenience and `serde` validating exchange DTOs. No async runtime.
- `#![forbid(unsafe_code)]` in first-party production crates.
- Pure algorithms: no host clock, random seeds implicitly generated, I/O, global mutable state or background threads.
- Use compatible established exact arithmetic primitives if practical; do not write a general-purpose arbitrary precision package. A checked small-number fast path may be optimized later.
- Core dependency graph excludes all other ecosystem libraries. Integration crates/examples may be developed separately; do not put their mandatory dependencies into Tempo's default build.
- CI tests native, no_std, MSRV and WASM where feasible; claim target properties only after measured verification.

## 2. Numerical and dimensional model

### 2.1 Scalars

Canonical rational numbers n/d with signed integer numerator, positive denominator and gcd reduction; zero is 0/1. All normative input coefficients, times, path parameters, units, limits and proof calculations are exact rationals. Predicates must not depend on float rounding. Square roots used for speed and norms are bounded by certified rational lower/upper endpoints or compared by squaring nonnegative quantities; do not round and accept.

Proposed configurable limits: input numerator magnitude and denominator <=64 bits each, normalized intermediate <=512 bits each, bounded raw temporaries separately. Intermediate numeric limit is a resource bound, not a rounding rule. Allow bounded big integers or checked exact types with documented limits. If computation cannot finish exactly or with rigorously outward bounds, return typed failure or Undetermined; do not substitute a guessed float. Compute comparison and normalization scratch bounds conservatively.

Optional float helpers accept only finite values converted exactly from binary IEEE representation or through a caller-supplied outward uncertainty interval. Reject NaN and infinity. Exact import of clearpath float controls retains their mathematical binary values; any conversion/rounding to simpler coordinates is a geometry change and requires revalidation.

### 2.2 Units and frames

A validated configuration names a right-handed Cartesian frame (x right, y up), length unit and rational positive seconds-per-tick scale h. Continuous physical derivative quantities are per second (or powers thereof), independent of how tick counts are represented. Heading angles in radians, positive counterclockwise. Wheel radius and track width in same length unit. Inputs in mixed frames or time units reject; coordinate transforms explicit outside core.

Local trajectory time tau in rational ticks, domain [0,T_tick] inclusive. Absolute departure d is external. Physical time t=h*tau, duration T=h*T_tick. Fixed scheduler templates have integer total duration L >=1 ticks, with rational internal phase boundaries permitted. Standalone zero-duration identity trajectory MAY be supported as mathematical query only; cannot become movement edge. For v0.1 expose a separate explicit stationary finite hold request (fixed pose, authorized location, positive duration) instead of manufacturing a zero-length path or edge.

Explicit finite tick timestamps bounded by u64::MAX in scheduler profile; checked translation of [0,L] to [d,d+L]. Retime and sample relative to origin, not ambient clock. No implicit tail after trajectory ends. An integration may append a constant pose hold (including Forever) exactly matching the final pose; scheduling ownership is external.

### 2.3 Certified arithmetic primitives

Implement polynomial evaluation, exact differentiation, multiplication, restriction, composition, power/Bernstein conversions, rational interval arithmetic, conservative sqrt brackets and certified comparison. Every interval enclosure has closed ordered endpoints; addition/multiplication/division use exact min/max arithmetic, division forbidden when denominator interval contains zero. Sqrt bracket [lo,hi] with 0<=lo<=hi, lo²<=x and hi²>=x, use deterministic rational bisection or integer square-root scaling. For sqrt of interval [a,b] with a>=0, enclose sqrt(a)..sqrt(b). Explicit subdivision/work and numeric limits.

A polynomial represented by Bernstein coefficients over [0,1] is enclosed by extrema of coefficients. Exact de Casteljau subdivision/restriction yields tighter enclosures. Subdivide before declaring a denominator or limit unprovable if limits permit. An interval overlap with a forbidden value is not a witness of violation. A proof must cover the continuous parameter interval, not only its rational samples.

## 3. Spatial path

### 3.1 Canonical representation

```rust
pub struct Point2 { pub x: Rational, pub y: Rational }
pub enum Segment {
    Line([Point2;2]),
    CubicBezier([Point2;4]),
}
pub struct Path { /* nonempty ordered validated segments */ }
pub struct PathLocation { pub segment: SegmentId, pub u: Rational }
```

Each segment P(u) is defined on u in [0,1]. Line interpolation exact; cubic in standard Bernstein form. Inputs retain original segment order and control points. Adjacent spatial endpoints must coincide exactly. No silent snapping, simplification, corner rounding, resampling, fitting, shortening, reordering or approximate merging. A caller may explicitly split a segment at rational parameter by exact restriction; generated pieces must reference original segment and subinterval. Avoid duplicated/truncated knots.

A wholly constant segment is rejected as a movement segment. Represent waits/turns separately with explicit duration/permission. Nonconstant segments that revisit the same point or self-intersect are permitted if supported regularity holds; path order remains meaningful.

Path can revisit arbitrary geometry; Tempo does not check obstacles, clearance, path optimality or whether a coordinate represents a valid waiting location. A path point is a reference point, not vehicle footprint.

### 3.2 Regularity and endpoint degeneracies

Let G=P', H=P'', J=P''' with derivatives in u. For line G nonzero. For cubic G polynomial degree <=2; endpoint zero derivatives can occur even for a nonconstant segment. Factor common endpoint zeros exactly:

```text
G(u) = f(u) D(u)
f(u) = u^m (1-u)^n,  m,n >=0
D(u) != 0 throughout [0,1]
```

m,n are maximal common endpoint multiplicities (including zero components). For regular segments f=1, D=G. f is nonnegative, strictly positive inside (0,1); any sign from factoring absorbed into D. D provides limiting tangent direction at endpoints where G=0. Certify strictly positive lower bound for Q=D dot D over full closed segment using exact polynomial/interval subdivision. When a regularity proof cannot be established within limits, report UnknownRegularity; exact interior simultaneous zero of both derivative coordinates can be detected algebraically in degree<=2 and reported UnsupportedInteriorCusp. Root checks must account for irrational real roots; interval subdivision alone cannot claim cusp from lack of proof. Identically zero derivative rejected.

v0.1 does not traverse interior cusps in a single motion phase. Caller may explicitly split at a rational cusp, with new stop/turn decisions and full validation. Do not silently skip a cusp. Deflated endpoint handling preserves geometry and avoids division by zero in heading. Curvature can still diverge near endpoints; directional derivative and kinematic bounds are separate.

### 3.3 Arc-length diagnostics

Define length integral of ||P'(u)|| over u∈[0,1]. Provide certified lower and upper length bounds per segment and path using chord lower bound and control polygon length upper bound; each distance itself bounded by rational sqrt brackets. Recursively subdivide to requested absolute error or work/depth bounds, summing child enclosures. Return certified enclosure and whether tolerance was achieved; no invented exact cubic arc length. Line length may be irrational.

Provide path-location → distance bounds; optionally inverse arc-length enclosing parameter interval using monotonic length bounds and bounded search. Degenerate endpoints still yield strictly increasing length in the interior for regular paths. Arc-length is useful for speed reporting and diagnostics; **do not make an approximate arc-length table the authoritative motion law**. v0.1 generation is parameter-space time scaling with exact verification.

### 3.4 Path annotations

Allow explicit:
- mandatory stop at a segment boundary or rational parameter (split exactly);
- permitted stationary wait and permitted in-place turn at named boundary;
- no-stop interior boundary (fly-through required);
- per-segment or rational subinterval limit overrides (more restrictive than global);
- fixed direction forward/reverse for tangent-aligned phases;
- optional required endpoint heading for supported vehicles.

Reject contradictory annotations (mandatory no-stop and stop). Endpoint start/end at rest required by initial scheduler generation profile. Default standalone baseline allows stop at original segment joins; integrations that cannot wait there MUST mark no-stop or reject the generated plan after explicit policy validation. In-place turns require opt-in at that exact knot. A stopped join is zero velocity/acceleration at an instant, not necessarily a positive residence wait; explicit dwell is a separate phase.

Do not insert positive-duration waits or rotate unless authorized. A route with no-stop annotation cannot silently fall back to stopped motion. Split zones exactly; local overrides checked across closed boundaries with both adjacent limits effective at the boundary (including each applicable one-sided jerk value). Point constraints may be modeled separately as stops/headings, not as an empty speed-limit interval.

## 4. Pose and vehicle models

### 4.1 Direction representation

A nonzero rational vector W(q) defines exact physical heading e=W/||W||. It need not have rational normalized coordinates. Use rational direction rather than approximate angle as authoritative representation; units of heading derivatives radians/sec. Equality of directions iff cross=0 and dot>0. A heading π away is not equivalent. Output normalized orientation may be represented as exact algebraic expression or certified rational approximation with stated chord/angle error.

For a polynomial W of argument q, angular derivative w.r.t q:

```text
Q = W.W > 0
K = cross(W,W') / Q
K' = (cross(W,W'') Q - cross(W,W') Q') / Q^2
Q' = 2 W.W'
```

K'' computed by exact polynomial quotient differentiation, or verified interval AD, never finite differences for proof. For progress q(t):
omega=K qdot; alpha=K' qdot² + K qddot; beta=K'' qdot³ + 3 K' qdot qddot + K qdddot.
Angular jerk beta is derivative of angular acceleration. Derive/test sign convention with CCW spin.

### 4.2 Omnidirectional planar model

Translation follows path. Orientation is independent of travel direction:
- constant nonzero rational heading vector;
- prescribed piecewise affine direction-vector law W(u)=(1-u)W0+u W1 per motion segment, with strictly positive norm throughout;
- explicit rotate-in-place phase at permitted knot (see §6).

Normalize W to obtain heading. Interpolation is not constant angular velocity; this is declared model. Adjacent headings must agree exactly at a shared knot. If desired heading changes by 180 degrees, split through a deterministic perpendicular intermediate direction or explicit caller-provided heading, with explicit policy and phase duration. For translating pieces, do not split path geometry approximately to insert a heading law; restrict path exactly.

Limits can include world-frame linear speed, acceleration and jerk magnitudes, angular speed/acceleration/jerk; optional axis limits in world frame, or body-frame velocities if modeled using W normalization. No individual mecanum/omni wheel limit in v0.1 unless an explicitly defined linear mapping is added with proof. A body with unconstrained lateral motion is not a valid proxy for a differential/steered vehicle.

### 4.3 Differential-drive model

Body reference point is axle midpoint. Track width b>0, wheel radius r>0, ideal no-slip kinematics. Each translational phase chooses fixed direction sign sigma=+1 forward or -1 reverse. Heading W=sigma D, where D is deflated P' from §3.2. Longitudinal signed speed v=sigma f sqrt(Q) udot. Body lateral velocity is exactly zero in model. Angular rates follow §4.1 with W; reverse flips heading by pi but does not flip K. Wheel rates in consistent sign convention:

```text
wheel_left  = (v - b*omega/2) / r
wheel_right = (v + b*omega/2) / r
```

Wheel angular acceleration and jerk substitute vdot/alpha and vddot/beta. Verify optional per-wheel asymmetric or symmetric bounds explicitly. Use same derivatives for reverse, no absolute speed sign confusion.

Let g(u)=f(u)*sqrt(Q(u)). For derivatives:
```text
s = sqrt(Q)
s' = Q'/(2s)
s'' = Q''/(2s) - Q'^2/(4s^3)
g' = f' s + f s'
g'' = f'' s + 2 f' s' + f s''
v     = sigma*g*udot
vdot  = sigma*(g' udot^2 + g uddot)
vddot = sigma*(g'' udot^3 + 3 g' udot uddot + g udddot)
```
Here Q for D or W is same; use a strictly positive certified sqrt lower bound. Endpoint f zeros safe; no division by f. Angular acceleration and jerk can remain bounded even when geometric curvature diverges; do not require arbitrary turning radius for differential drive that may spin.

Directional reversals require stop and heading continuity. If a direction change with reverse restores same heading, no in-place turn required; if headings differ, explicit permitted turn or reject. No spontaneous reverse selection to optimize path; caller specifies sign or explicit finite alternative profiles. Differential-drive in-place spin has v=0, wheel rates opposite.

### 4.4 Curvature and other constraints

For interior where ||G||>0, signed curvature kappa=cross(G,H)/||G||³; when using deflation kappa=K/(f sqrt(Q)) for tangent heading. If caller supplies minimum turn radius or maximum curvature constraint, verify geometric curvature throughout all moving path parameters; slowing down cannot satisfy a geometric turning radius violation. Report undefined/unbounded/unknown curvature at endpoints appropriately; never divide by zero. A curvature limit is optional and does not turn differential drive into a car model. Ackermann steering, trailer articulation, wheel slip, torque and minimum nonzero velocity constraints are deferred.

Lateral acceleration relative to path tangent during translation is ||V||*|omega_path|=g*|udot|*|K_D*udot|, with path tangent K_D independent of holonomic heading. This extends continuously through zero speed for supported regular geometry. If body-frame lateral acceleration is requested, compute projection of A onto body lateral axis separately; don't conflate the two.

## 5. Kinematic limits and continuity

### 5.1 Limits

Every generation request supplies finite strictly positive upper magnitudes for translational velocity, acceleration and jerk, angular velocity, acceleration and jerk. Optional constraint fields: signed longitudinal speed/acceleration/jerk (differential drive), per-wheel angular velocity/acceleration/jerk, lateral path acceleration, world-axis velocity/acceleration/jerk, body-frame velocity, static geometric curvature, segment speed caps. An optional signed interval must contain zero (v0.1 uniform dilation/stop semantics), finite endpoints; asymmetric signs allowed including zero bound one direction. Explicit zero rotational or wheel magnitude limit may be modeled as signed interval [0,0] and must be proved exactly, not bypassed by small speed. No omitted mandatory jerk bound.

Units:
- linear speed L/s; acceleration L/s²; jerk L/s³;
- angular velocity rad/s; acceleration rad/s²; jerk rad/s³;
- curvature 1/L.

Every limit refers to model reference-point kinematics, not arbitrary points of a loaded body. Dynamic load constraints must be translated into supplied bounds by caller. Derived quantities whose proof fails are Unknown, not silently untested.

### 5.2 Pose and derivative continuity

A trajectory is a finite ordered sequence of phases with contiguous exact time intervals. At all internal phase boundaries:
- position and physical heading agree exactly;
- world-frame velocity V and acceleration A agree exactly;
- angular velocity omega and angular acceleration alpha agree exactly.
Jerk and angular jerk may jump; bound both one-sided values. The acceleration functions are continuous and piecewise differentiable with bounded derivative, so the resulting jerk constraint applies almost everywhere and excludes acceleration impulses. Do not claim C³ state continuity or snap bounds.

For rest boundaries impose V=A=0, omega=alpha=0; starts and ends of generation templates are rest. For joins not at rest, all derivative continuity checks are mandatory, not just positional C¹. At stops, tangent on each adjacent phase may differ but body heading must still match or rotate with explicit phase. Holonomic may retain heading over a sharp polyline corner; differential drive normally requires explicit in-place turn.

Physical derivative equality for V/A with rational coefficients is exact by component. Heading agreement via cross zero and positive dot. Omega/alpha at phase endpoints are rational via W and derivatives; compare exactly. No float tolerance for continuity. A valid externally supplied trajectory with stricter/nonzero boundary states may be verified by core if all supported invariants hold; v0.1 generation and scheduler export require rest-to-rest.

## 6. Authoritative trajectory representation

### 6.1 Motion phases and time law

Each translate phase references an exact original path segment/subinterval or its exact restricted controls. Normalized phase time x=(tau-start)/(end-start)∈[0,1], physical duration T>0. Progress u(x) is a rational polynomial in Bernstein form, degree <=5 in required v0.1 (higher degree externally supported only if explicit configured extension). Must satisfy u(0)=0, u(1)=1 and u'(x)>=0 throughout; strictly ordered progress except stationary endpoint rates, no reverse parameter traversal. Since polynomial nonconstant monotone, no nonempty constant interior interval. A pause is a separate Hold phase. Proof of monotonicity via Bernstein nonnegative coefficients or certified subdivision/exact bounded root analysis; unresolved = unverified.

Physical translation is P(u(x)), not P(x) unless u=x. Pose heading is W(u(x))/||W||. Exact polynomial derivatives in physical seconds:
```text
udot   = (du/dx)/T
uddot  = (d²u/dx²)/T²
udddot = (d³u/dx³)/T³
V = G(u) udot
A = H(u) udot² + G(u) uddot
J_world = J(u) udot³ + 3 H(u) udot uddot + G(u) uddd
```
Normative world-frame jerk vector named J_world to distinguish from path third derivative. Evaluate expressions exactly or with certified interval bounds. For cubic P and quintic progress, translation degree <=15 in x, not cubic in time. Keep composition/evaluation stable; expanded coefficient representation optional.

### 6.2 Rest-to-rest primitive

Default progress (quintic smoothstep):
```text
u(x)=10x³-15x⁴+6x⁵
u'=30x²(1-x)²
u''=60x(1-x)(1-2x)
u'''=60-360x+360x²
```
u'(0)=u'(1)=u''(0)=u''(1)=0. Bernstein controls [0,0,0,1,1,1]. Bounded one-sided jerk; no claim jerk continuous. This simple primitive is deterministic and physically starts/ends at rest for regular supported W, including deflated endpoint degeneracy.

A generic Hermite quintic time law uses exact endpoint derivatives in normalized phase variable x:
```text
B0=0
B1=a0/5
B2=b0/20 + 2 B1 - B0
B5=1
B4=1-a1/5
B3=b1/20 + 2 B4 - B5
```
a0,a1 are du/dx endpoint values, b0,b1 are d²u/dx² endpoints. Verify monotonicity; do not clamp controls or modify supplied endpoint states silently. The generator may use this family for fly-through (§9).

### 6.3 Hold and rotate phases

Hold: exact fixed pose, positive rational duration, all derivatives zero, explicit permission at knot. Rotate: translation fixed at knot, interpolate nonzero rational direction vectors W0,W1 via affine W(q), with q(x) rest-to-rest quintic. Require positive norm through interval, distinct directions; choose deterministic intermediate perpendicular if opposite directions need split into two turns and caller permits. Default turn follows shorter heading rotation when not antipodal; antipodal default splits CCW via W_mid=(-W0.y,W0.x), caller may specify clockwise via explicit intermediate direction. Normalize rational direction vectors for actual heading; unequal input magnitudes change time law but not orientation endpoints. Spin duration determined by same angular/optional wheel limits. No spin if vehicle or knot disallows. Zero translation of spin means path progress stays at knot, still occupies time/space; never remove from collision model.

### 6.4 Trajectory API sketch

```rust
pub struct Trajectory { /* canonical immutable phases, model, frame, scale */ }
pub enum MotionPhase {
    Translate { /* path span, progress polynomial, heading/profile, times */ },
    Rotate { /* knot, direction rule, progress, times */ },
    Hold { /* knot, pose, times */ },
}
pub struct StateAt {
    pub at: Time,
    pub location: PathLocation, // tagged knot for hold/rotate
    pub position: Point2,
    pub heading_direction: Vector2, // nonzero rational W
    pub velocity: Vector2,
    pub acceleration: Vector2,
    pub angular_velocity: Rational,
    pub angular_acceleration: Rational,
    // Optional bounded algebraic norms, wheel values, jerk side.
}
pub enum BoundarySide { Left, Right }
```

Sampling t inside phase evaluates exact polynomial position, velocity, acceleration and rational heading direction/angular rates. Norms and normalized heading may require intervals; never return f64 as normative exact state. At boundary V/A/pose/omega/alpha agree; choose phase to right except final time, jerk requires explicit side (only one side at start/end). Reject times outside declared domain. Batch sampler uses sorted requested rational times, not autonomous scheduling. Sampling density never establishes validity.

## 7. Continuous-domain verifier

### 7.1 Structural checks

The verifier is independent of generation decisions. Given original path, annotations, model, limits and a candidate trajectory:
1. Validate frame, scale, phase times, positive durations, path and model identities.
2. Reconstruct exact ordered path coverage from phase references; no gaps, backwards traversal, omitted segment, off-path translation or forged controls. Check restricted controls against original exact restriction. Check each positive hold/turn is permitted at that knot, mandatory stops/no-stops, fixed direction and zone limits.
3. Prove progress monotone with exact endpoint values; certify direction/regularity throughout.
4. Verify pose and derivative continuity at every boundary, including requested start/end state. No-stop means strictly positive translational speed at that boundary, not just nonzero progress rate with zero G.
5. Verify every mandatory and requested optional limit over entire closed range of each phase, both sides of boundaries for jerk.
6. Verify requested timing (exact tick count, min/max or fixed candidate window), export requirements if requested. No implicit relaxation.
7. Return certified verdict only if all required proof domains are completed.

An externally supplied trajectory cannot bypass certification through private constructor or by supplying metadata claimed to contain precomputed maxima. It must either be constructed from validated fields and verified or returned as an unverified candidate.

### 7.2 Bound computation

For each phase, subdivide normalized time into closed rational cells. Compute exact restricted Bernstein hulls for u and its derivatives, or for fully composed polynomial positions V,A,J_world. For heading use W(u) and its derivatives and strictly positive Q; tighten by time-cell restriction. Evaluate supported expressions with rational interval arithmetic, plus rigorously bounded sqrt where needed. For polynomial terms prefer directly bounding squared magnitudes (sum of squared components) in Bernstein form over the cell. For vector intervals an upper bound on squared magnitude is sum of max(abs(lo),abs(hi))²; for lower bound use zero component if interval contains zero, otherwise min magnitude². Compare against squared nonnegative limit exactly.

For rational expressions isolate strictly positive denominator; refine if denominator cannot be bounded away from zero. Angular/wheel formulas verified with outward intervals. For supported curvature, certify over path parameter even if timing leaves endpoint at rest; use exact squared comparisons after deflation and prove cancellations if appropriate. Curvature proof is independent of time dilation.

Return per-quantity conservative lower/upper range (or upper magnitude) and proof source, with one-sided boundary evidence. A bound >= actual maximum need not be tight. For a signed interval constraint require the full enclosure subset of allowed interval. For limits exactly zero, symbolic zero or exact nonnegative/zero proof required; repeated scaling does not satisfy a true nonzero against zero bound.

### 7.3 Cell classification and witnesses

A cell is Certified if every requested inequality is proven, Violation if an exact rational-time witness demonstrates an inequality violation (use certified squared/algebraic comparisons), or Undetermined. Interval bound exceeding limit alone does not demonstrate violation. If a checked exact witness violates, return limit kind, phase, local time, requested limit and exact or certified disjoint value range. For structural violations supply exact boundary/phase evidence.

If uncertain, split at midpoint, process left before right; limit depth/minimum width/work. Include endpoints explicitly in reference verification. Adjacent cells share closed boundaries; no hidden epsilon. On budget use Undetermined for unproved coverage, never pass a partially checked candidate. A witness may refute candidate without resolving other cells. A geometrically unsupported heading/curvature/cusp is not a failure of velocity tuning.

### 7.4 Certificates

Optional machine-readable certificate contains exact path/model/limit/time-law identities, canonical phase coverage, cell partition, proof kind and bounds per requested quantity, regularity and join proof records. Independent checker reconstructs using original immutable data and reference arithmetic (no trust in supplied cached bounds), checks partition coverage, all limit types and requested identities. Reject omitted phases/cells/quantities, widened request, wrong timing, forged lower/upper bounds. Verification failure cannot authorize motion. Certificate generation and checking have explicit work/output limits; absence of emitted certificate is permitted if verifier ran and proved all constraints. Truncated certificate must not be presented as complete.

### 7.5 Outcome taxonomy

```rust
pub enum VerifyOutcome {
    Certified { summary: BoundsSummary, certificate: Option<Certificate> },
    Rejected { witness: ViolationWitness },
    Undetermined { reason: UnknownReason, coverage: CoverageSummary },
}
```

Typed construction/validation errors distinguish invalid rational, malformed geometry/time law, incompatible model/units, invalid limits, unsupported kinematics, input limit and internal invariant violation. Unknown includes numerical limit, budget exhaustion and refinement limit. Neither Rejected(candidate) nor Undetermined proves no feasible trajectory exists. A caller must use certified artifacts only when authorizing execution.

## 8. Baseline deterministic time parameterization

### 8.1 Approach

Generation is constructive and conservative, not a time-optimal solver. For each translated geometric piece use the rest-to-rest progress primitive. Build required permitted turn phases for heading continuity; include only requested explicit holds. Determine duration by analytical **time dilation** of a fixed normalized profile so all continuous derivative limits can be certified.

For a fixed phase or connected block with base duration(s) in seconds T0 and original normalized profile, apply uniform positive dilation lambda to every duration in that block:
- position, heading and geometric curvature unchanged;
- velocity and angular velocity divide by lambda;
- acceleration and angular acceleration divide by lambda²;
- jerk and angular jerk divide by lambda³;
- wheel derivatives of corresponding order scale the same;
- path lateral acceleration scales by lambda².

Use nonnegative/signed exact bounds. Scaling entire connected block preserves exact derivative continuity at its internal joins. Independent scaling of phases is only permitted across rest boundaries. Do not apply a derivative scaling formula to a nonuniform time warp without computing new derivative terms.

### 8.2 Algorithm

For each rest-to-rest movement/turn:
1. Choose base duration one tick (positive h seconds). Prove regularity, monotonicity, static constraints and shape; compute certified enclosures of derivative quantities over normalized domain at base duration. Bounds may be refined to improve achievable time but must remain valid.
2. For each bound of order k and corresponding signed or magnitude limit, derive condition on lambda^k. For positive magnitudes U,V require U <= V * lambda^k. For signed interval [L,H] containing zero, independently check positive upper and negative lower magnitude; for bound side zero require proof corresponding derivative is nonpositive/nonnegative or exact zero. A conservative enclosure cannot establish actual sign violation, but may be too weak to certify. Geometric curvature is tested separately and never dilated.
3. Compute a finite integer dilation candidate with checked doubling until all conservative inequalities hold or configured duration bound exceeded, then binary search for smallest positive integer satisfying **these fixed enclosures**. Use integer powers and exact rational comparisons; no floating root. Bounds fixed during search to retain monotonic predicate. If an initially coarse bound fails, deterministic bounded refinement MAY produce tighter bounds; record every attempt.
4. Materialize phase durations in ticks, construct trajectory and independently verify §7. Unexpected witnessed violation after claimed valid proof = InternalInvariantViolation. Verification exhausted/unresolved = no certified result.
5. Concatenate at rest (with permitted spin if needed), add explicit holds, verify full result and requested duration.

This selects minimum integer dilation for fixed proof bounds, not minimum time across all admissible time laws. Bound extraction with interval norms may be conservative. A failed search at duration limit is NoCertifiedTrajectory, not global infeasibility.

### 8.3 Analytical straight-line reference

For straight path length D, constant heading and rest-to-rest quintic, peak progress speed = 15/8; peak absolute progress acceleration = 10*sqrt(3)/3; peak absolute jerk = 60. Therefore reference peak translational magnitudes:

```text
vmax = (15/8) D/T
amax = (10 sqrt(3)/3) D/T²
jmax = 60 D/T³
```

Reference tests may compare these exact algebraic maxima. Production enclosure algorithm can choose longer duration. For straight path with rational D and all constraints simple positive magnitudes, SHOULD implement exact polynomial extrema (rational/squared algebraic proof) or tight analytic specialization to avoid unnecessary conservative stretching. Preserve verification and deterministic counters; no claim optimality beyond fixed quintic family.

### 8.4 Duration requests

Request uses one of:
- AnyCertifiedWithin(max_ticks);
- AtLeast(min_ticks, max_ticks);
- ExactTicks(L), positive integer;
- optionally ranged rational duration for standalone use.

First generate finite certified base schedule under permitted geometry/stops/turns/holds. If request duration exceeds generated duration, uniformly dilate all non-fixed-duration phases by exact rational factor >=1 (respect connected fly-through blocks). Explicit holds with caller-fixed duration remain fixed; any wait marked stretchable may be stretched only by documented policy. Simpler required policy: hold durations fixed, all movement/turn durations uniformly dilated, then reverify. For a hold-only request, exact requested duration equals the fixed hold duration or may stretch only when explicitly authorized stretchable. Do not pad by waiting at an arbitrary route location.

For ExactTicks smaller than certified base, attempt direct construction under that duration when there is one rest-to-rest movement/turn or one uniformly scalable block with no fixed holds; independently verify the requested candidate. For general multiblock requests try alternate deterministic shapes/refinement or duration allocations subject to explicit budget. If not found, NoCertifiedTrajectory. May prove simple lower bounds, e.g. path length lower bound / maximum speed or straight displacement bound / maximum speed, strictly exceeds requested duration; report ProvenInfeasible only with certificate for entire supported problem. Required finite movement can't fit zero duration. No claim time-optimality.

Retiming uniformly after a schedule is committed is forbidden by integration contract; changes produce a new immutable trajectory identity and must be revalidated and recommitted externally. Tempo does not own the reservation.

## 9. Fly-through joins and faster profiles

A baseline that stops at every cubic knot is correct but can be inefficient. v0.1 full release MUST implement a deterministic conservative fly-through candidate family, preserving finite jerk and angular continuity. It need not find every feasible nonzero-speed transition.

### 9.1 Compatible joins

For adjacent translated pieces with no mandated stop:
- Require regular nonzero endpoint G vectors for a nonzero-speed join.
- Require positively collinear G_left(1),G_right(0) so velocity supports same direction of travel.
- Require model headings agree and fixed direction/profile compatible.
- Choose positive rational boundary progress rates so physical velocity matches.
- Solve for endpoint progress accelerations to match world A exactly; if normal acceleration components incompatible, no such candidate at chosen positive speed.
- Verify angular velocity and angular acceleration equality with model W. For tangent heading, geometric curvature continuity alone may not imply angular acceleration continuity; do not assume C² path suffices.
- Prove each resulting quintic monotone and kinematic bounds.
- If a boundary is marked no-stop, failure is NoCertifiedTrajectory for selected family; do not silently stop. If optional stop permitted, fallback rest allowed.

There is no smoothing of geometry to repair incompatible joins. A sharp line corner has no nonzero continuous velocity along both segments; exact proof of incompatible nonzero tangent directions may yield ProvenInfeasible for mandatory no-stop.

### 9.2 Required candidate construction

For a block of translating pieces select positive integer base duration B_i (in ticks per piece). Try deterministic finite choices: all ones; and a length-proportional ratio based on certified upper length bounds U_i, with B_i=max(1,ceil(8*U_i/max_j U_j)). Input/bit bounds checked. More candidates caller-configurable, order explicit; no random search.

At a candidate join between pieces l,r define g_l=||G_l(1)||_1, g_r=||G_r(0)||_1. Choose common positive translational L1 speed per base tick c=min(g_l/B_l,g_r/B_r)/4. Set endpoint normalized slopes a_l=c B_l/g_l and a_r=c B_r/g_r, both <=1/4. Since the directions are positively collinear, vector velocities in base tick units match exactly.

Set left normalized second derivative b_l=0. Solve exact right scalar b_r from

```text
G_r b_r = (B_r/B_l)^2 (H_l a_l^2 + G_l b_l) - H_r a_r^2
```

Pick a nonzero component of G_r (x before y) and check the full vector equality. If unsolvable, try another explicitly declared candidate acceleration policy or reject join. Check W heading and angular derivatives in the same base durations. Rest endpoints slopes and second derivatives zero. Assemble each quintic by §6.2. A phase with two joined ends has independent endpoint constraints; verify monotonicity over full phase.

If a candidate phase fails monotonicity or required join compatibility:
- If optional adjoining joins exist, disable lowest boundary index contributing to failure, set rest derivatives at that join, recompute both adjacent profiles. Repeat bounded by number of optional joins.
- If mandatory nonzero join cannot be preserved, reject candidate family.
- Check every resulting boundary even after fallback (turns may be needed at stopped boundary).
- Any disconnected blocks separated by rest boundaries may dilate independently. Connected non-rest blocks dilate uniformly by integer factor satisfying all phase bounds with base physical duration h B_i.

If a base candidate is certified, compare total duration against certified all-stop candidate if it satisfies annotations. Prefer minimum total ticks among certified attempted candidates, then fewer positive-duration turns/holds (when optional policy admits), then fewer stopped joins, then canonical candidate index. This is explicitly optimal only over the finite explored set of certified candidates, not general time optimal path parameterization. Deterministic work limit and candidate count enforce termination.

### 9.3 Optional enhancements

A later numerical optimizer may propose piecewise parameter profiles with variable speed caps, adaptive subdivisions or jerk-limited on-curve control. Accept only if independently verified using the same continuous-domain contract. Do not use a time-optimal velocity grid profile with discontinuous accelerations while advertising finite jerk.

## 10. Explicit braking / nonzero boundary verification

Tempo is not an emergency controller. It can generate a **modeled planned stop along a known supplied path**, without assuming a real vehicle can brake as commanded.

Support an explicit fixed-duration candidate on one validated path span from known progress derivatives at start to rest at end. Input supplies exact u_dot0>=0 and u_ddot0 in physical seconds (on that span), compatible heading/model, positive rational duration T, and a caller-authorized stopping endpoint. Generate quintic with a0=T*u_dot0, b0=T²*u_ddot0, a1=b1=0. Verify monotonicity, path coverage, start state correspondence, derivative and vehicle limits independently. Reject if remaining span or duration does not admit this candidate. Optional finite caller-provided list of candidate durations/spans may be tried deterministically; no unbounded search or claim shortest braking distance.

Time dilation of a nonzero-boundary profile changes its boundary state; never apply rest-to-rest duration search to this problem without re-solving endpoint constraints. A real stopping envelope must cover latency, uncertainty, actuator/braking physics and disturbances; Tempo planned stop is only a kinematic reference and cannot by itself justify shrinking a live occupancy lock.

Nonzero boundary trajectories may be verified in standalone mode; **do not export as Interlock v0.2 movement edge** unless rest-state endpoint contract independently holds. Future splicing/rolling-horizon replanning requires new scheduler state semantics.

## 11. Work budgets, limits and deterministic outcomes

Explicit caller-controlled finite limits:
- path segments, annotations, phases, polynomial degree, coefficients and numeric bits;
- polynomial/interval operations and sqrt refinement steps;
- bound/regularity/verification cells, subdivision depth, minimum rational width;
- candidate shapes, duration search comparisons, optional join removals;
- certificate size, export piece count and error-certification work.

Use u64 counters checked before operation; zero = no work of that kind, not infinite. Counters reflect completed operations, including rejected candidate work; all candidate attempts and re-verification share operation budget. Cache keys exact model, numeric policy and input; deterministic cache hits accounted. Specify detailed operation accounting and limits in docs/numerics.md. Validation, allocation and sorting have separately documented input bounds; no hard real-time/OOM recovery claim.

```rust
pub enum GenerationOutcome {
    Certified { trajectory: CertifiedTrajectory, quality: Quality, stats: Stats },
    NoCertifiedTrajectory { reasons: Vec<FailureReason>, stats: Stats },
    ProvenInfeasible { proof: InfeasibilityWitness, stats: Stats },
    BudgetExhausted { stats: Stats },
    // invalid/unsupported/numeric/internal errors via Result
}
```

Quality records selected profile family, occurrence of stops/turns, duration, bound summaries, whether requested exact timing achieved, candidates attempted and any documented conservative choices. On budget exhaustion, may return previously fully verified result only with explicit SearchTruncated quality flag and no claim best over unsearched candidates; if requested constraint not certified, return BudgetExhausted. Do not publish partially verified trajectory as certified.

No wall-time timeout drives logical algorithm outcome. External cancellation discards incomplete work. Fixed iteration ordering, canonical rationals, tie-breaking and versioned algorithms support deterministic logical outputs and counters. Verify across supported platforms before making cross-target bit/replay claims.

## 12. Public API contract

```rust
pub struct GenerateRequest {
    pub path: Path,
    pub annotations: PathAnnotations,
    pub vehicle: VehicleProfile,
    pub limits: MotionLimits,
    pub tick_scale: TickScale,
    pub timing: DurationRequest,
    pub options: ProfileOptions,
    pub budget: WorkBudget,
}
pub fn parameterize(req: &GenerateRequest) -> Result<GenerationOutcome, TempoError>;
pub fn verify(req: &VerificationRequest, candidate: &Trajectory,
              budget: &mut WorkBudget) -> Result<VerifyOutcome, TempoError>;
pub fn plan_stop(req: &StopRequest, budget: &mut WorkBudget)
    -> Result<GenerationOutcome, TempoError>;
pub fn arc_length_bounds(path: &Path, config: &LengthConfig,
                         budget: &mut WorkBudget) -> Result<LengthBounds, TempoError>;
impl CertifiedTrajectory {
    pub fn trajectory(&self) -> &Trajectory;
    pub fn sample(&self, time: Time, side: BoundarySide)
        -> Result<StateAt, TempoError>;
    pub fn duration(&self) -> Time;
    pub fn fit_duration(&self, request: DurationRequest,
                        budget: &mut WorkBudget) -> Result<GenerationOutcome, TempoError>;
}
```

API sketches omit detailed constructors, lifetime and result storage choices. All externally supplied state validated. CertifiedTrajectory is an immutable opaque type constructible only by successful full verifier; serde deserialization of an artifact reconstructs unverified candidate and requires verification with bound request/model before promotion. Original path/profile/limits/tick scale retained or exact immutable identity bound; externally chosen ID alone cannot prove equality.

Pure library returns diagnostics/counters, does not send commands or install reservation. Standalone profile export can expose exact time-polynomial translation and exact direction function per phase for consumers with compatible models. Integration-neutral export below covers narrower cubic/rotation-chart consumers.

## 13. Certified cubic-time and rational rotation-chart export

### 13.1 Why a special bridge is required

A geometric cubic P(u) under quintic u(t) is a polynomial of degree up to 15 in time. Footprint v0.1 supports only piecewise linear/cubic translation and rational constant rotation or chart with **linear chart parameter in time**. Directly passing original cubic controls to Footprint would model the wrong motion. Likewise normalized tangent directions may have irrational cos/sin; approximate heading must be accompanied by a proven angular error.

Tempo core MUST produce an integration-neutral interchange artifact that accurately bounds the difference between authoritative motion and a narrower exported pose law at **the same absolute/local times**, not merely Hausdorff distance between geometric traces. This is a conservative alternate occupancy approximation, not a replacement executable path. The exact Tempo trajectory remains the reference for controls and certification.

### 13.2 Export model

```rust
pub struct ExportConfig {
    pub max_position_error: Rational,
    pub max_angle_error: Rational,
    pub max_pieces: usize,
    pub chart_resolution: u32,
    pub max_depth: u32,
    // native work and numeric limits
}
pub enum ExportRotation {
    Constant { cos: Rational, sin: Rational },
    Chart { quadrant: u8, z0: Rational, z1: Rational },
}
pub struct ExportPiece {
    pub time_start: Time,
    pub time_end: Time,
    pub cubic: [Point2;4],
    pub rotation: ExportRotation,
    pub position_error_bound: Rational,
    pub angle_error_bound: Rational,
}
pub struct PoseApproximation {
    // exact source/model/units identity
    pub pieces: Vec<ExportPiece>,
    pub global_position_error: Rational,
    pub global_angle_error: Rational,
}
```

All pieces cover exact original [0,T_tick], positive rational durations, ordered contiguous boundaries, exact translation continuity and exact rational unit orientation continuity. No time resampling/rounding of boundary positions. Global maxima are conservative maxima over all pieces, appropriate for Footprint's fixed uncertainty profile. Export exact constant holds; separate shape data outside Tempo. Known extra tracking/calibration/time errors not included; caller adds them conservatively.

### 13.3 Translation approximation proof

For any rational time subinterval [a,b] within one trajectory phase, authoritative position F(y) in normalized cell y∈[0,1] is exact polynomial degree <=15 or constant. Form cubic Hermite approximation C(y) with exact endpoints and first derivatives in y:
```text
C0 = F(0)
C1 = F(0) + F'(0)/3
C2 = F(1) - F'(1)/3
C3 = F(1)
```
For holds/spins all controls same. Elevate cubic degree to degree of exact F (or elevate both to max degree), compute exact Bernstein coefficients of error E(y)=F(y)-C(y). Let Ex=max_j |E_j.x|, Ey=max_j |E_j.y|. For all real y, ||E(y)||_2 <= Ex+Ey. Alternative squared norm proof permitted. If bound <= requested max position error, certified for cell; else subdivide exactly or unknown. Adjacent cubic pieces share exact authoritative endpoint positions; no path rounding/snap. Proof is per-time alignment, not spatial envelope only.

This approximation need not independently satisfy Tempo kinematic limits and must never be treated as replacement command trajectory without full separate path and kinematic verification. It may go outside clearpath centerline margin; Footprint must use inflation/error to cover authoritative path and revalidate against all modeled obstacles.

### 13.4 Rational orientation approximation

Footprint's chart is
```text
R(z)=Q_q ((1-z²)/(1+z²), 2z/(1+z²)), q∈{0,1,2,3}, z∈[-1,1]
z(y) = (1-y) z0 + y z1
```
where Q_q applies quarter-turn. Unit direction exactly rational (cos,sin). For constant direction, exact unit rational if available; otherwise approximate with deterministic rational grid or bounded rational search. Use finite grid z=k/M, -M<=k<=M, integer M=chart_resolution>0, all quadrants, maximize dot with authoritative rational W (normalized ranking unnecessary since W fixed and chart candidates unit). Tie by (q,k) canonical. Dedup identical orientations; use exact rational angle-free selection. Grid search optimization via monotonicity may be added with proof. Charge work and bound M.

To ensure composition across cells/edges, choose **one deterministic exact rational orientation for each boundary** based on validated authoritative direction and export policy. Preserve value across adjacent pieces regardless of which quadrant represents it. If integrating scheduler profiles, caller may supply fixed canonical rational node orientation override; validate error and chart representability, reject mismatch. At shared external node two profiles cannot independently pick differing approximations; bind one validated node pose in the profile. For rotation chart piece choose lowest q such that both rational endpoint directions can be represented in that chart with z in [-1,1]. Compute z=S/(1+C) after applying inverse Q_q, denominator nonzero on semicircle. If no shared chart, split cell; never change endpoint orientation to force fit. A constant unit rotation is permitted if endpoints equal and full angular error proof passes.

For each cell, authoritative W(y) nonzero polynomial. Let R(y) rational chart unit direction as above. Write D(y)=W dot R and X(y)=cross(W,R). Prove D>0 on full cell and |X| <= epsilon D for rational epsilon>=0. Denominator 1+z² positive; multiply throughout by it, use exact polynomial Bernstein inequalities. Then true angle difference theta satisfies |theta|<pi/2 and |theta| <= tan(|theta|)=|X|/D <= epsilon. This establishes angular error in radians without trig rounding or normalizing W. Use conservative ratio bound from interval numerator/positive denominator or prove inequalities directly. If epsilon=0 exact collinearity with positive dot required. If proof fails, split or report unknown. A deliberately enabled fallback angular bound >=pi can cover arbitrary orientation, but required default is requested tolerance; never silently enlarge it. User must explicitly allow a larger bound; no special hardcoded pi approximation needed if using safe bound 4 radians.

For every cell test both position and orientation proof before acceptance. Split at deterministic midpoint, preserve boundary orientation cache exactly. If a node approximation itself violates tolerance, subdivision cannot fix endpoint mismatch; report ExportUncertified rather than indefinitely subdividing. Increase resolution only via explicit configured finite policy and restart with consistent boundary orientations, not independently per piece. Include exact endpoints and verify shared orientation/translation continuity.

### 13.5 Output and independent checker

Return ExportCertified only when all pieces cover full duration, errors are bounded and exact time/pose continuity holds. Otherwise typed ExportUncertified/ExportBudgetExhausted with unresolved ranges; partial prefix not complete artifact. Independent checker recomputes translation error coefficients, angular inequalities, shape/frame/time identity and coverage. Do not accept user-supplied error radii without proof. Cache or proof certificate optional, never bypass validation.

Export may be exact for constant-speed linear or cubic-in-time trajectories with compatible rotation; otherwise positive approximation tolerance necessary. Exact zero tolerance request may correctly fail for degree>3 or irrational heading. Footprint's numeric limits must be validated on converted canonical rationals; smaller representation by rounding requires new error proof, exact shared endpoint continuity, and actual importer support. No automatic lossy conversion.

## 14. Ecosystem adapter contracts (no hard dependencies)

This section defines data/assumption boundaries sufficient for independent implementation. It does not specify exact current upstream Rust symbols. Integration work must inspect and pin actual upstream versions and test adapters against them. Do not copy upstream APIs into Tempo or claim compile-tested interoperability before adapters are built.

### 14.1 Clearpath → Tempo

Compatibility target: clearpath's normative docs/SPEC.md (reviewed 2026-12-26; blob 52486c08da1745dea5aea7813e0bc9fa5339fbcc), which describes planar chains of cubic Bézier segments, C¹ (optionally C²) continuity, and rectilinear polylines. It explicitly treats curvature and arc-length parameterization as separate concerns.

Reference: https://github.com/mrorigo/clearpath/blob/main/docs/SPEC.md

An integration adapter shall:
1. Extract ordered cubic control points or polyline vertices, retain exact segment identity and input coordinate frame.
2. Convert each finite input scalar losslessly to canonical rational where representable. If input is binary float, preserve exact binary value. If exact representation exceeds configured input limits, increase limits explicitly or reject; do not round silently.
3. Translate each polyline leg to line segment; retain corner boundaries. Reject or explicitly resolve zero-length/duplicate legs using adapter policy and records. Tempo does not fabricate curvature-smoothing repairs.
4. Preserve source/goal and all control coordinates exactly. Check path continuity, regularity, supported heading and motion constraints. C¹/C² labels from router are not proof for a particular timing law; compute derivative and angular continuity requirements.
5. Supply stop/turn permissions from actual environment and vehicle policy. Absence of a geometric obstacle along centerline does not mean safe parking or arbitrary rotation at every knot.
6. Carry routing provenance for auditing but do not reinterpret a configured geometric clearance margin as body collision guarantee.

If the route cannot meet limits while preserving geometry (e.g. minimum curvature radius or non-stop incompatible corner), report reason to upstream route planner. If user chooses modified geometry, that is a new path requiring clearpath/geometry and motion revalidation. No shortcut in Tempo.

### 14.2 Tempo → Footprint

Compatibility target: Footprint standalone SPEC v0.1.0-draft dated 2026-12-25, with convex core + disk dilation, compound shape, continuous closed-time segments, rational linear/cubic translation, rational rotation charts and immutable uncertainty profile. Footprint certifies continuous occupancy and departure windows; Tempo does not duplicate that functionality.

The adapter builds a Footprint motion from certified §13 pieces. Convert exact rational times in the same tick unit, exact cubic controls and rotation chart values. Validate continuity, numeric limits and declared frame. Body footprint is supplied independently, expressed relative to same reference origin as Tempo. For differential drive this is axle midpoint or an explicitly transformed shape; never place a vehicle center at a different origin without conversion.

Minimum uncertainty contract:
```text
e_total >= e_tracking + e_calibration + e_other + e_export_position
alpha_total >= alpha_tracking + alpha_calibration + alpha_other + alpha_export_angle
```
All terms conservative nonnegative bounds with same spatial units/radians. Time-alignment error is included only when a caller has separately bounded its position/orientation effect at the same time (e.g. certified speed and angular speed times a bounded timing error on a fully defined extended trajectory), or provides explicit occupancy guard model. No implicit guarantee from putting movements on integer ticks. Do not apply a margin twice or remove an upstream physical uncertainty to pay for approximation error.

For a Footprint part with core radius bound R_K, its inflation includes the position term and rotational displacement term R_K*min(alpha_total,2), as specified by Footprint. The inequality is meaningful only if actual body/model motion lies within its assumed uncertainty. Clearance certified for this conservative exported occupancy therefore implies clearance for the authoritative Tempo pose model + included modeled uncertainties. Unknown in Footprint is not clearance; Tempo's own kinematic proof is not a collision result.

For scheduler integration, bind one immutable vehicle/body profile and conservative uncertainty profile covering **every node and edge template using that profile**. Compute declared global export position/angular allowances >= all corresponding export bounds, including node heading approximation errors, or use explicit new profiles/domain with appropriate validation. The same canonical rational node pose is used in holds and neighboring movement endpoints; no per-edge endpoint rotation discrepancy. A more generous profile may reduce throughput but cannot weaken the protected coverage.

Footprint motion for translation/turn/hold is an occupancy approximation, not executable command trajectory. Keep authoritative Tempo artifact separately bound to exactly corresponding export ID and times. A retimed or regenerated exact trajectory invalidates its old export even if spatial path is unchanged.

### 14.3 Tempo → Interlock v0.2 and Footprint bridge

Compatibility target: Interlock SPEC v0.1.0-draft and IL-CR-001 extensible conflict-model abstraction (v0.2 target), both dated 2026-12-25. Relevant constraints are fixed-duration graph edges, integer ticks, stationary hold at nodes, minimum one-tick dwell, indefinite terminal occupancy and immutable relative-time occupancy templates. Additional geometry is a separate constraint, not a substitute for resource capacity.

Produce a validated **EdgeTemplate** artifact, not a plan commitment:
```rust
pub struct EdgeTemplate {
    pub profile_id: ProfileId, // caller-bound identity, not proof by itself
    pub from_pose: CanonicalNodePose,
    pub to_pose: CanonicalNodePose,
    pub duration_ticks: NonZeroU64,
    pub tick_scale: TickScale,
    pub certified_motion: CertifiedTrajectory,
    pub occupancy_approximation: PoseApproximation,
}
```
Validate:
- local exact domain [0,L], L a positive integer tick count;
- start/end pose correspond to fixed node pose definitions and exact stationary velocity/acceleration/angular rest states (both ends);
- edge's duration matches Interlock graph duration **exactly**;
- no unmodeled occupancy between translation/rotation/hold pieces; every phase covered including endpoints;
- authoritative exact heading may differ from rational exported canonical node rotation only within verified orientation allowance;
- frame, scale, profile and exact immutable model identity consistently bound;
- all motion limits independently certified and all requested uncertainty/export bounds proven.

Same edge template can be shifted by arbitrary integer departure d such that checked d+L representable: physical derivatives unchanged under time translation; all timed occupancy pieces shift consistently. It cannot change duration or geometry as a function of d, previous edge, later edge or arrival time; current SIPP state does not carry velocity. Footprint adapter computes departure-safe spans against already scheduled occupancies. Tempo does not compute reservation conflicts, select departure or authorize a robot.

Interlock's hybrid graph may have heterogeneous profiles but fixed duration per edge. If profiles need different times, choose shared explicitly certified duration >= all required generated times and retime each **before** finalizing immutable graph/profile templates. If unable to certify same duration, use caller-supported distinct graph/domain model or reject; do not silently publish profile-dependent durations on fixed-duration graph. Existing named resource constraints remain in force alongside optional geometric proof.

Interlock plans resources over [d,d+L) and Footprint checks geometry on closed [d,d+L]. Arrival/dwell/terminal waits belong to scheduler, not hidden padding in Tempo. Hold/rotate included inside edge only if authorized at relevant internal knot and included in fixed template. At destination no movement after exact end unless a new plan/grant; externally appended constant hold begins at matching final pose, potentially Forever, and must be checked by Interlock/Footprint. Do not assume time expiration equals physical clearance.

### 14.4 Execution and live-lock obligations

A certified rest-to-rest trajectory is not execution permission. Schedule/grant identity binds exact Tempo artifact, exact Footprint export, fixed profile, source/destination, duration and graph/model version. Host sends command only after relevant authority grants; actual feedback/clearance evidence external. Any delayed departure, changed trajectory or time stretch requires new model validation and scheduler decision; never change time law under an existing fixed movement reservation.

Interlock live lock should encompass a complete untimed swept envelope of the authorized motion, plus integration-supplied stopping/tracking/uncertainty envelopes. Even if two nominal timed moves don't collide, late execution may make them incompatible. Tempo does not certify physical stopping envelope from kinematic limits alone. A planned stop reference from §10 cannot automatically free or shrink an active lock. Actual unknown/excessive deviation requires independent intervention and trusted reconciliation; no automatic release on elapsed time.

## 15. Serialization, CLI and replay

Optional serde feature supplies validated DTO conversion, not unchecked deserialization of certified objects. Schema version 1:
- rational scalars canonical decimal string "n/d", incl. "/1" for integers, no leading zeros or negative zero;
- IDs/ticks/counters canonical unsigned decimal strings;
- enums explicitly tagged; unknown fields/variants rejected in version 1;
- path order retained; limits/annotations canonical order with duplicate checks;
- exact frame/units/h, vehicle profile, candidate policies, budgets and source identities;
- output includes logical decision version (initially 1), canonical trajectory coefficients, per-phase bound summaries, outcome quality, unresolved reasons and checked counters.
- export DTO includes exact cubic controls and chart values, proof identity, error bounds and source trajectory association. File representation cannot itself authorize motion.

Minimal input example (conceptual v1 DTO; exact final schema documented alongside implementation; no external schemas needed):

```json
{
  "schema_version": 1,
  "frame": "warehouse",
  "length_unit": "m",
  "seconds_per_tick": "1/1",
  "path": [{"line":[["0/1","0/1"],["10/1","0/1"]]}],
  "vehicle": {
    "kind":"differential_drive",
    "track_width":"1/2",
    "wheel_radius":"1/10",
    "direction":"forward"
  },
  "limits": {
    "linear_speed":"2/1",
    "linear_acceleration":"1/1",
    "linear_jerk":"1/1",
    "angular_speed":"2/1",
    "angular_acceleration":"2/1",
    "angular_jerk":"2/1"
  },
  "timing":{"exact_ticks":"10"},
  "annotations":{"stops":[],"no_stops":[],"turn_allowed":[],"hold_allowed":[]}
}
```

Reference quintic straight-line motion duration10 s has peak v=15/8, a=sqrt(3)/3, jerk=3/5, angular quantities zero, start/end rest. Expected Certified for the specified profile with sufficiently tight proof and work budget. CLI may require explicit budget flags or a companion field; do not choose unlimited defaults. If generation with coarse bounds cannot find within10 ticks, direct verification of exact quintic candidate MUST be able to certify with adequate refinement.

CLI:
- `tempo validate request.json` validates path/model/request without generation;
- `tempo parameterize request.json` generates and verifies;
- `tempo verify request.json trajectory.json` independently checks candidate;
- `tempo sample trajectory.json times.json` evaluates exact state (reports whether source verified);
- `tempo length request.json` reports length enclosure;
- `tempo export request.json trajectory.json export-config.json` verifies source then produces certified approximation;
- `tempo stop stop-request.json` generates planned stop candidate(s).
Use structured stdout, diagnostics stderr; document exits: 0 certified/valid query, 2 infeasible/no certified candidate or witnessed verification failure, 3 budget/unknown, 4 malformed model/I/O, 5 invariant or forged certificate failure. No GUI/network/robot command in v0.1.

Logical replay uses same validated inputs/algorithm version/limits; compare semantic JSON (not arbitrary serializer byte order). Host elapsed time, memory address, random thread ordering excluded from deterministic decisions.

## 16. Normative conformance vectors

All arithmetic exact rationals unless algebraic expression indicated. Assume generous work/numeric limits and positive mandatory angular limits, zero angle error where heading exact, identity frame, h=1 s/tick unless stated. Verify both generator and independent verifier where applicable. Some fixtures intentionally allow unknown under constrained proof budgets; never accept an unproved bound.

### 16.1 Geometry and numerics

**G01 — exact path:** line (0,0)→(3,4), length=5 exactly. Cubic controls (0,0),(0,4),(4,4),(4,0): midpoint (2,3). Restrict exactly at u=1/2; concatenated restrictions preserve ordered path. Arc-length enclosure contains actual length and refines without exceeding previous valid bound after intersection. Discontinuous endpoints reject.

**G02 — endpoint degeneracy:** cubic (0,0),(0,0),(1,0),(2,0): G(0)=0, D after exact u factor nonzero on [0,1], forward limiting heading +x, valid rest profile. Cubic (0,0),(1,0),(-1,0),(0,0) has interior zero derivatives (irrational roots); reject unsupported interior cusp or typed unknown if limited proof. Constant controls reject.

**G03 — curvature not speed:** cubic (0,0),(1,0),(1,1),(2,1) has at start G=(3,0), H=(-6,6), kappa=2/3. Max curvature 1/2 rejects with exact witness at start irrespective of duration. No false claim slower travel satisfies geometric turning radius.

**G04 — scalar import:** exact finite binary 0.1 conversion is rational binary value, not 1/10. If bit limit too small, typed invalid/limit rather than silent rounding. NaN, infinity, denominator0 reject. Square-root bracket for 2 verifies lo²<=2<=hi² with nonnegative lo/hi.

### 16.2 Motion and timing

**T01 — quintic endpoints:** u evaluated at x=0,1/2,1 gives 0,1/2,1. At all endpoints u'=u''=0; at midpoint u'=15/8, u''=0, u'''=-30. One-sided endpoint u'''=60. Progress Bernstein controls canonical [0,0,0,1,1,1].

**T02 — analytical straight line:** D=10, T=10. x=1/2 position (5,0), velocity (15/8,0), acceleration0, jerk(-3/10,0). Peak v=15/8, a=sqrt(3)/3, |j|=3/5. Limits v<=2,a<=1,j<=1 certify. v<=1 with same candidate rejects witness at midpoint. Generation with larger timing permitted can dilate but fixed candidate cannot be accepted.

**T03 — uniform dilation:** stretch T02 by factor2: at corresponding normalized x velocity /2, acceleration /4, jerk /8, positions and heading identical; total20 ticks. All physical derivatives scale; with h=1/10 and L=100 ticks physical trajectory same as T02 (proof independent of tick count).

**T04 — deadline:** path length10, v limit2, exact duration4 s: displacement/speed lower bound 5 s establishes ProvenInfeasible for whole request. At duration6 s, no quintic may meet v bound, but do not infer global infeasibility from failed profile family alone.

**T05 — full path coverage:** two connected cubics, candidate omits one or substitutes nearly equal endpoint/control, repeats a span or reverses u. Verifier rejects; no rounding tolerance. Monotonicity failure witness for progress that decreases inside.

**T06 — partial budgets:** budget exhausted before final cell or unsupported unknown denominator: no CertifiedTrajectory. If earlier complete valid candidate retained while additional optional optimization exhausted, mark SearchTruncated and retain exact certified outcome; not globally best.

**T07 — waits:** exact duration larger than baseline path schedule, no intermediate hold allowed. Generator may uniformly stretch all movement phases, cannot add unapproved wait. With explicit fixed 3-tick hold, preserve exactly3 and scale remaining phases. Hold-only request valid only at explicitly named authorized location and requested timing; reject no path disguised as motion.

**T08 — repeatability:** identical validated inputs, limits, candidate policy and budgets across repeated runs produce same result and counters. Invalid phase timestamps, arithmetic limit and incompatible tick scale never yield partial verified artifact.

### 16.3 Vehicle and join cases

**V01 — differential straight:** forward at v=2, b=1/2, r=1/10, omega0 => both wheel angular velocities20. Reverse with same world motion speed2 but body heading -x => both -20. A wheel magnitude limit19 rejects this instantaneous state. Body lateral velocity exactly0.

**V02 — angular derivatives:** W(u)=(1-u,u), Q=(1-u)^2+u², cross(W,W')=1. K(1/2)=2, K'(1/2)=0. With q=u at physical qdot=1, qddot0: omega2, alpha0; qdot=0 at rest makes omega0. Verify angular jerk formula by exact differentiation/independent rational reference.

**V03 — differential spin:** at origin, W0=(1,0), W1=(0,1), W affine in progress, quintic law. At midpoint W=(1/2,1/2), K=2, qdot=15/(8T), omega=15/(4T). v=0, wheel_left=-b*omega/(2r), wheel_right opposite. All endpoint derivatives V,A,omega,alpha zero. Spin only when permitted.

**V04 — sharp corner:** path (0,0)→(1,0)→(1,1), differential forward both, no in-place turn permission: incompatible heading at knot, no certified trajectory. Turn allowed: rest at knot, explicit certified spin, resume. Holonomic constant heading: stop-and-go translation valid without spin. Mandatory non-stop corner is proven incompatible with continuous nonzero velocity.

**V05 — compatible non-stop:** equal consecutive +x lines length1, constant heading, chosen base durations1. c=1/4,a_l=a_r=1/4,b_l=b_r=0. Left endpoint and right start physical speed1/4 at join, acceleration/omega/alpha zero. Both Hermite polynomials monotone. Uniform block dilation preserves equality; independently scaling sides differently breaks join and verifier rejects (unless rest).

**V06 — C¹ not enough:** left cubic controls (-1,0),(-2/3,0),(-1/3,0),(0,0); right cubic (0,0),(1/3,0),(2/3,1/3),(1,1). G left end=G right start=(1,0), H left=0, H right=(0,2). At positive common rate, normal acceleration mismatch cannot be canceled by tangential progress acceleration. No non-stop feasible join with continuous A. Optional stop allowed with matching tangent headings; positive angular/linear constraints certified by rest profiles.

**V07 — signed limit:** differential reverse along straight, requested signed v interval [0,2] prohibits all negative speed. No time dilation can repair sign; exact witness rejects candidate; if entire required reverse motion unambiguously impossible under limit, prove infeasibility. Do not convert signed limit to magnitude.

**V08 — angular continuity:** use two +x unit lines, holonomic heading on left W_l(u)=(1,u-1) and on right W_r(u)=(1+u,u). At the join both W=(1,0), K=1, equal progress rate 1/4, progress acceleration0; world V/A and omega=1/4 match. K' left=0, right=-2, hence angular accelerations 0 and -1/8. Verifier rejects the join even with generous individual limits. For tangent-aligned paths independently derive K,K' endpoint equality given parameter rates; never infer angular continuity from C² position alone.

**V09 — planned stop:** line (0,0)→(2,0), initial progress rate 1/2 s^-1, initial acceleration0, T=2 s, a0=1,b0=0,a1=b1=0. Bernstein controls [0,1/5,2/5,1,1,1], monotone. Initial world speed1, terminal rest, sufficiently generous limits certify. Stretch time by2 without re-solving boundary states => initial speed1/2, reject against same stop request. No scheduler-edge export while initial non-rest.

### 16.4 Export and integration

**E01 — noncubic time:** line length1 quintic progress, one full-interval cubic Hermite approximation at zero tolerance. Endpoints derivative zero => controls [0,0,1,1] along x; differs from quintic (e.g. x=1/4). Cannot certify one piece at zero tolerance. Positive tolerance and adaptive subdivision produce verified error enclosures; compare exact polynomial differences independently.

**E02 — translation exact:** externally verified line with linear u=x and matching nonzero boundary conditions, cubic Hermite representation exact (degree elevation), zero position error. This example not a rest-to-rest scheduling template. A stationary turn/hold exported translation exactly constant.

**E03 — rational orientation:** W=(3,4), exact normalized unit (3/5,4/5), chart q=0,z=1/2. With M even, grid can choose exact orientation, zero angle error. W=(1,1) irrational normalized unit, exact zero angular tolerance impossible for a rational chart constant; fail or typed unknown, never fake exact. Positive tolerance sufficiently high relative to selected grid certifies.

**E04 — angle error proof:** W=(1,1), R=(3/5,4/5), dot7/5, cross1/5, ratio1/7. Certified angle bound1/7 rad. Request 1/100 rad with this forced node override cannot be satisfied by subdivision; reject. For opposite W,R dot negative; don't use tangent ratio to claim small angle.

**E05 — shared rotations:** adjacent pieces with same authoritative boundary direction, chart choices possibly different, exact (cos,sin) endpoints identical. Alter one across shared boundary or node override; checker rejects. Rational node approximation shared across adjacent scheduler edges, with declared global uncertainty covers all.

**E06 — certificate tamper:** discard middle interval, alter duration, control, bound or chart endpoint, omit angular error proof. Independent export checker rejects. Unknown cell or output limit no complete approximation.

**E07 — integer movement:** certified rest-to-rest duration10 ticks, export exactly [0,10]. Shift departure at tick100 -> [100,110]; velocity/accel/jerk unchanged. Interlock resource interval [100,110), Footprint closed [100,110]; node occupancy at110 begins matching pose, indefinite hold separate. Duration changed to9 after commitment invalidates template. Depart beyond MAX-10 rejects checked shift.

**E08 — profile compatibility:** two profiles need certified durations8 and12. One fixed graph edge may use shared duration12 only after explicit dilation/reverify of faster template and both exports; no implicit per-owner duration. A candidate non-rest endpoint (V!=0) or incomplete terminal pose mapping cannot become scheduler template.

**E09 — occupancy uncertainty:** exported position bound1/20, tracking1/10, calibration1/100 -> e_total>=4/25 (0.16). angular bound1/20 plus tracking1/10 -> alpha_total>=3/20. A footprint part R_K=2 needs included rotation error contribution 3/10 in Footprint inflation (in addition to e_total and other declared radii). Never assume export approximation is commanded trajectory. Time jitter not automatically covered.

**E10 — delayed arrival:** after grant nominal duration expired but agent not confirmed clear: integration example retains live occupancy authorization externally. A new Tempo stop candidate or stretched phase not a release event. No physical actuator/control test required by this spec.

## 17. Verification strategy and CI

- Unit: canonical rationals, interval/sqrt bounds, exact derivatives, Bernstein conversion/restriction/degree elevation, time scaling, polynomial monotonicity and continuity.
- Independent reference for static polynomial evaluation using power form vs production Bernstein, exact derivatives vs interval calculation, analytical straight-line/quintic maxima, affine-direction angular rate formulas, wheel kinematics. Avoid reference sharing same core derivative implementation where possible.
- Randomized small rational paths/control points and time laws, regular and endpoint-degenerate geometry, heading direction profiles; compare exact sampled states to proven continuous enclosures. Samples aid bug detection, never replace domain proofs.
- Differential proof tests for simple low-degree polynomial extrema using independent exact root isolation/sign checks or algebraic squared comparison. For candidate constraints with known analytical violations ensure verifier never certifies. Validate all witnessed violations.
- Join tests randomized positively collinear slopes, noncollinear corners, curvature jumps, angular acceleration disagreement, independent stretch and zero-dwell positive joins.
- Time-dilation metamorphic tests: uniform scaling exponents1/2/3, unchanged spatial curvature and shape, exact time mapping and preserved rest state.
- Export tests independent polynomial degree-elevation/error reconstruction, angular dot/cross polynomials, continuous bound checker, certificate corruption, deterministic chart ties. Use both exact and approximate cases; verify error at irrational-time domains by proof coverage, not just sample grid.
- At least 10,000 seeded bounded differential/property cases in extended CI; shrink/store regressions. Fuzz DTOs, numeric resource limits, malformed paths/candidates, certificate and export validators. No panic from bounded malformed input.
- no_std builds without default features and with serde where supported, no first-party unsafe, MSRV check, Linux/native debug and release, WASM compile/tests where toolchain permits, repeated deterministic result replay.
- Integration contract fixtures compile without clearpath/Footprint/Interlock dependencies using local plain-data imports/exports. Actual upstream adapters tested separately against pinned versions; do not assert tested integration merely because schema designed.

Minimum CI commands:
```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo test --workspace --all-features
cargo test --workspace --release --all-features
cargo test -p tempo --no-default-features
cargo check -p tempo --no-default-features --features serde
cargo doc --workspace --all-features --no-deps
```
Document unavailable targets or intentional limitations. All normative vectors become executable tests or explicit documented integration procedures. No disabled invariant checks to pass benchmark.

## 18. Benchmark programme

Measure separately geometry validation, arc length bounds, derivative certificate construction, candidate search and duration dilation, final verification, sampling and export/certificate verification. Release builds; record hardware, compiler/features, allocator, seeds, numeric bit lengths, tick scale, model, proof budgets, repetitions, p50/p95/p99/max latency, throughput, memory/allocations, bound tightness, duration, number of stops and turns, certified/no-candidate/unknown rates. Do not conflate an early budget failure with successful fast parameterization.

Workloads:
1. Straight lines (small/large scale), known reference durations, differential and holonomic models; compare conservative vs analytical bounds.
2. Chains of 1/10/100/1,000 cubic segments, mildly curved and difficult high-curvature, endpoint-degenerate, incompatible join geometry, varying lengths. Compare rest-to-rest baseline and fly-through quality/latency; include rejected no-stop routes.
3. Rectilinear warehouse routes, with explicit corner-turn permissions and fixed heading; compare spin vs holonomic stop policy, wheel limit impacts.
4. Different kinematic bounds, tight duration requests, signed constraints, sparse speed zones and multiple candidate families. Report no-certified candidate causes and proof tightness.
5. Sampling long trajectories at many rational times, proof-free evaluation vs certificate generation costs. Do not claim real-time operation unless empirically characterized under defined target.
6. Footprint-compatible export, 1/10/100 segments, varied position/angular tolerance and chart grid size; compare piece count, error bounds, numeric limits, proof throughput, fixed-duration consistency. Reject falsely small approximations.
7. Precompute many fixed edge templates for a warehouse graph with multiple vehicle profiles and aligned durations; reuse immutable artifacts in a mock scheduling workload. Measure precomputation and storage separately from scheduling.

Proposed nonbinding initial target: p99 <5 ms for a well-conditioned ten-line/regular-cubic rest-to-rest route with a documented simple vehicle model, bounded proof workload and typical constraints on a defined workstation. Report actual certification fraction, not just successful fast samples. Exact rational reference may be slower; optimize exact small-number fast path, coefficient caching, interval derivative formulas and analytic bounds only with differential confirmation. Full solver need not run at controller tick rate; typical use precomputes edge templates or plans offline.

## 19. Future work (not v0.1 requirements)

- General time-optimal path parameterization with velocity/acceleration constraints and jerk-aware constructive profiles; certified adaptive numerical candidates and objective bounds.
- Higher-order/snap-limited progress laws; more flexible non-rest joins, path reparameterization preserving geometry, dynamic limits and safe explicitly modeled waits along segments.
- General nonzero-boundary-state planning, path splicing, receding-horizon references, online motion generation with actuator-aware braking and separate proofs.
- Ackermann/steered vehicle models, trailer articulation, omni wheel kinematics, 3D orientation, torque/traction/dynamics constraints. Require explicit physical model and new invariants.
- Rotation chart or time-polynomial formats matching future Footprint extensions to eliminate approximation when possible; rigorous outward-rounded faster arithmetic backends.
- Actual adapter crates pinned to independent releases, not dependency leakage into Tempo core.
- Integrate with reservation-aware optimization only through explicitly richer Interlock state model; no silent violation of fixed-duration stationary-edge assumptions.

## 20. Staged implementation and release acceptance

### Stage 0 — scaffold

Create Cargo workspace, README, licensing, MSRV/CI/no_std, decisions log, validated scalar/units/budget types and fixture infrastructure. Select compatible exact arithmetic primitive dependency and document input/intermediate resource limits. No other ecosystem dependency.

### Stage 1 — spatial geometry and polynomial arithmetic

Implement exact line/cubic path, restrictions, regularity and endpoint deflation, arc-length bounds, Bernstein operations and rational interval/sqrt proof. G01–G04; independent reference arithmetic and property tests.

**Exit gate:** exact geometry and bounded arithmetic verified; no hidden rounding; arc-length enclosures sound; no_std build.

### Stage 2 — trajectory model and continuous verification

Implement heading, holonomic/differential-drive profiles, kinematic derivatives, supported limits, progress/trajectory/holds/rotate model, exact joins, state sampling and independent verifier. T01–T06, V01–V04, V06–V08; analytical reference checks and proof coverage tests. Build certificate checker.

**Exit gate:** every CertifiedTrajectory has complete continuous proof, all declared limits checked, invalid/unknown never accepted, no acceleration impulses at joins.

### Stage 3 — baseline generation and duration fitting

Implement quintic primitives, integer dilation, exact timed requests, mandatory/optional stops and explicit turns/waits. T07–T08, duration fixtures, planned-stop candidate (§10) V09. CLI generation/verify/length/stop. Independent final verification and explicit error taxonomy.

**Exit gate:** complete path coverage, rest-to-rest timing, supported standalone stop request, never report global infeasibility from heuristic failure.

### Stage 4 — fly-through candidates

Implement deterministic finite join construction and uniform block dilation, fallback policy, optimize certified candidate selection. V05–V08, randomized join oracle and metamorphic scaling tests.

**Exit gate:** compatible non-stop fixture succeeds, invalid joins fail, mandatory no-stop never relaxed, candidate quality honestly documented.

### Stage 5 — certified interchange and scheduler templates

Implement exact time-polynomial interchange, cubic/chart export, error proof and independent checker, canonical node poses, fixed integer-duration rest templates. E01–E10, standalone integration examples and versioned DTOs. No dependency on other libraries; actual adapters separate.

**Exit gate:** error-bounded same-time continuous export, exact boundary identities, reference path untouched, unknown/refinement failure cannot become a scheduler template; timing and scope match declared contracts.

### Stage 6 — hardening and publication

Complete extended CI, fuzzing, benchmarks and actual measured results, API docs, README quick start and integration cookbook. Verify package content/license, cross-platform claims with evidence. Report remaining limitations.

**Full v0.1 checklist:**
- [ ] All mandatory stages and vectors implemented as executable tests or named integration procedures.
- [ ] All certified results require independent continuous-domain verification of path coverage, timing, derivative bounds and exact joins.
- [ ] Rest-to-rest plus permitted fly-through and standalone non-rest planned stop implemented; no hidden geometry changes.
- [ ] Supported vehicle models/constraints explicit, unsupported dynamics not inferred.
- [ ] Footprint-compatible export covers whole time domain with verified position and angular error; exact endpoint continuity.
- [ ] Fixed integer-duration templates, no schedule mutation, no hard dependency on clearpath, Footprint, Interlock or Swarm.
- [ ] Unknown, exhausted, invalid and proven infeasible outcomes distinct; no false optimum or physical safety claims.
- [ ] no_std + alloc supported, no first-party unsafe, all applicable quality gates pass.
- [ ] Benchmarks include actual certificate rates, duration, work, latency and unknowns; targets clearly provisional.
- [ ] No mandatory placeholder modules or unimplemented functions; API documentation, reproducible fixtures, decisions and adapter contracts complete.

## 21. Codex handoff instructions

Read this document in full. Inspect and preserve legitimate existing repository work. Treat normative invariants and stage gates as source of truth; proposed API names are negotiable if behavior preserved. Write independent reference/oracle tests before optimization. Make coherent incremental commits where supported; record implementation decisions in docs/decisions.md and version logical changes. If a desired shortcut would weaken path preservation, continuous proof, derivative continuity, uncertainty or scheduling invariants, stop that part, document alternatives and request review rather than silently relaxing.

Final handoff includes working source, runnable CLI, documented API/DTOs, examples, CI, fixtures/test seeds, benchmark commands and measured outputs with environment, known limitations and intentional deviations. Do not claim production-ready physical motion control. Test actual upstream adapter API compatibility only after pinning real versions; the specification defines interoperability contracts, not finished adapters.

## Appendix A — deliberate choices

| Choice | Reason | Tradeoff |
|---|---|---|
| Parameter-space exact progress law | Preserves original spatial path and permits exact proof | Not initially globally time optimal |
| Rational arithmetic, certified sqrt intervals | Determinism and reliable predicates | Arithmetic cost and numeric budget constraints |
| Normalized direction-vector heading | No approximate trig inside core proof | Irrational normalized orientations need certified export |
| Continuous acceleration and bounded one-sided jerk | Excludes impulsive acceleration at joins | Rejects some smooth-looking C¹/C² paths |
| Rest endpoints for scheduler edges | Compatible with stationary SIPP state | Lower throughput than moving-state scheduler |
| Optional certified fly-through inside edge | Improves motion quality without changing scheduler state | Requires compatible geometry and orientation derivatives |
| Separate cubic/chart approximation | Works with Footprint v0.1 without changing its model | Conservative error inflation; extra pieces |
| Explicit timing, fixed profile identity | Stable Interlock occupancy templates | Retiming requires new commitment |
| Planned stop not physical braking | Clear safety boundary | Independent control and stopping model required |

## Appendix B — example system flow (informative)

```text
Clearpath -> exact spatial path/control points
Tempo -> certified exact time law, motion limits, rest-state duration
Tempo export -> cubic-time pose law + conservative same-time errors
Footprint -> inflated occupancy, continuous collision/departure checks
Interlock -> resource + geometric schedule, commit and live authorization
Host/controller -> approved trajectory execution and trustworthy observations
```

Each algorithmic library is independently valuable. The host chooses how to compose them; no library assumes the others are part of its correctness boundary. These requirements and benchmark targets are engineering proposals, not evidence of an implemented or validated product.

