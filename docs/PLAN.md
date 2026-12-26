# Tempo implementation plan

This plan turns the normative requirements in [SPEC.md](SPEC.md) §20 into reviewable implementation slices. The specification remains authoritative. Proposed API names and internal module boundaries may change when implementation evidence supports it, but a stage cannot weaken a normative invariant to pass its exit gate.

## Working rules

- Keep `tempo` a deterministic, integration-neutral Rust library. Build the core with `no_std + alloc`; add `std`, serialization, and CLI support as explicit features or separate workspace crates.
- Preserve the supplied ordered path exactly. Time parameterization may change progress over that path, but must not alter its geometry.
- Treat exact rational arithmetic and conservative continuous-domain proofs as correctness requirements. Use typed `Undetermined`/budget outcomes whenever proof work or numeric limits prevent a conclusion.
- Keep generation and verification independent. A candidate becomes `CertifiedTrajectory` only after complete verification against the request.
- Implement and document the assurance boundary: kinematic certification is not collision checking, physical reachability, braking assurance, or execution authority.
- Make deterministic work budgets, ordering, and outcomes explicit. Do not rely on wall-clock time or unbounded search.
- Update the Warmplane skill and user/integrator/architecture docs when the relevant capabilities or public behavior change, as required by `AGENTS.md`.

## Stage 0 — workspace and numeric foundation

**Status:** Implemented on 2026-12-26. The RustSec advisory database check remains pending because this environment could not access the network.

**Scope**

- Replace the single-file stub with the workspace/package structure needed for the core and CLI, without splitting the core prematurely.
- Establish edition/MSRV, license files, `no_std + alloc` feature policy, CI skeleton, README, fixture layout, and `docs/decisions.md`.
- Select and document an established exact-arithmetic primitive. Define canonical rational construction, checked operations, bit/resource limits, typed errors, units/frame/tick-scale types, and caller-controlled work budgets.
- Forbid unsafe code in first-party production crates and establish deterministic operation accounting.

**Exit gate**

- Core builds without default features and has no undeclared ecosystem dependency.
- Rational normalization, invalid input handling, overflow/resource-limit behavior, and budget accounting have executable tests.
- MSRV and dependency choice are recorded with rationale; unsupported target claims are not made.

## Stage 1 — polynomial and spatial geometry

**Status:** Implemented core slice. Exact polynomial conversion/restriction, intervals, square-root brackets, line/cubic paths, endpoint deflation, and bounded arc-length enclosures are present. Caller-configurable coefficient and path-segment limits are available through bounded constructors; default path construction also applies structural caps. Irrational interior cusp detection may remain `UnknownRegularity`, and static curvature checks are not implemented.

**Scope**

- Implement exact polynomial arithmetic, differentiation, composition, Bernstein conversion/restriction/elevation, de Casteljau subdivision, rational intervals, and certified square-root brackets.
- Add validated line/cubic segments, ordered paths, exact restrictions, path locations, and exact endpoint continuity checks.
- Implement regularity checks and exact common endpoint derivative deflation; distinguish unsupported interior cusps from unresolved regularity.
- Implement certified arc-length lower/upper bounds from chord/control-polygon bounds with bounded refinement and explicit tolerance status.

**Exit gate**

- Geometry/numeric vectors G01–G04 pass, including irrational-root cusp handling and exact binary-float import behavior if float helpers are included.
- Bounds are conservative, refinements preserve soundness, and unresolved proofs remain unresolved.
- The core still builds `no_std`; no hidden rounding or geometry repair is present.

## Stage 2 — trajectory representation and independent verifier

**Status:** Partial. Exact sampling and continuous linear/angular magnitude plus signed world-axis checks support holonomic translation with constant or affine rational heading laws. Explicit fixed holds and rest-to-rest in-place rotations are verified at route endpoints and knots; angular limits are proved continuously for rotations. The version 1 CLI carries affine heading laws, fixed holds, explicit rotations, and straight/spin differential-drive requests through parameterize, verify, and sample. Continuous wheel limits cover straight fixed-heading translation and explicit spins. The Rust API accepts and records one explicit forward/reverse direction per translation phase, including direction changes between separately stopped phases, and can continuously prove optional signed axle velocity, acceleration, and jerk intervals. Curved differential-drive tangent profiles, asymmetric signed wheel intervals, and independent certificate records remain open. The CLI does not yet expose the per-phase direction or signed axle-limit APIs.

**Scope**

- Add rational direction headings, holonomic and differential-drive profiles, explicit limits, annotated path spans, progress polynomials, and translate/hold/rotate phases.
- Implement exact state evaluation and physical-time derivatives through jerk, angular jerk, and supported wheel quantities.
- Validate path coverage, monotone progress, model compatibility, exact pose/derivative continuity, stop/no-stop semantics, and both one-sided jerk bounds.
- Implement continuous-domain verification with deterministic subdivision, witnesses, conservative bounds, and `Certified`/`Rejected`/`Undetermined` outcomes. Add an independent checker for emitted proof records if certificates are emitted.
- Keep supported constraints explicit; return typed unsupported or unknown results instead of silently omitting derived quantities.

**Exit gate**

- T01–T06 and V01–V04/V06–V08 pass, including independent reference checks for derivatives and proof coverage.
- No candidate can become certified from samples, cached maxima, or caller-supplied certificate claims alone.
- Joins prove exact pose, velocity, acceleration, angular velocity, and angular acceleration continuity; jerk is checked on both sides.

## Stage 3 — conservative rest-to-rest generation

**Status:** Partial. The quintic stop-at-each-segment baseline and bounded integer duration attempts use the independent verifier. A fixed-duration planned-stop candidate accepts a non-rest initial state and explicit terminal boundary state. Core and CLI support fixed-duration holds and rotations at path knots with rest and heading continuity checks, plus required-stop, no-stop, and turn-permission annotations. CLI parameterization subtracts fixed hold/turn time from the movement budget and rechecks the full schedule; compatible constant-heading no-stop requests select the existing deterministic fly-through family. General annotated duration allocation, mixed stop/turn/fly-through generation, and proven-infeasible witnesses remain absent. Planned stop remains constant-heading and hold-free.

**Scope**

- Implement the canonical quintic smoothstep and the validated Hermite quintic family.
- Generate baseline rest-to-rest translation, permitted in-place turns, and explicitly requested holds without adding implicit waits.
- Determine duration using fixed conservative bounds and checked integer dilation; implement timing requests and deterministic bounded search/refinement.
- Independently verify every materialized candidate before returning it. Preserve distinct invalid, unsupported, no-certified-candidate, budget-exhausted, and proven-infeasible outcomes.
- Add the standalone planned-stop candidate with caller-supplied nonzero start state and fixed duration; do not treat it as a scheduler edge.
- Add CLI commands for validate, parameterize, verify, length, and stop with bounded budgets and structured output.

**Exit gate**

- T07–T08, duration fixtures, and V09 pass; T02 straight-line behavior agrees with the analytical reference within certified bounds.
- Full path coverage, exact requested timing semantics, permitted stop/turn behavior, and final independent verification are enforced.
- Heuristic/profile failure is never reported as global infeasibility without a proof covering the supported problem.

## Stage 4 — deterministic fly-through profiles

**Status:** Partial. A deterministic line/cubic candidate solves exact tangent-speed and world-acceleration continuity at joins with compatible endpoint curvature; incompatible joins are rejected. Uniform integer dilation is available for a whole trajectory or a contiguous certified block whose boundaries are at rest; non-rest block boundaries are rejected. CLI no-stop generation selects this family for constant-heading compatible routes. General candidate ordering, optional-stop fallback, and wider duration search remain absent.

**Scope**

- Implement the finite candidate family for compatible non-stop joins: endpoint slopes, solved endpoint accelerations, monotonicity checks, and exact continuity checks.
- Add declared candidate ordering, optional-join fallback, uniform dilation of connected blocks, bounded candidate accounting, and honest selection quality.
- Retain stop-at-join fallback only where annotations permit it. Never relax a mandatory no-stop annotation or repair geometry.

**Exit gate**

- V05–V08 and randomized join/reference tests pass.
- Compatible joins can be certified; incompatible mandatory joins are rejected or proven infeasible only when the proof is complete.
- Uniform block dilation preserves joins; independently scaling a non-rest join is rejected.

## Stage 5 — certified export and scheduler templates

**Status:** Implemented on 2026-12-26. Time-aligned cubic translation and piecewise linear rational chart export covers fixed holds, affine heading laws, and explicit in-place rotations. The independent checker proves same-time position and angular errors, exact full-domain coverage, and shared endpoint poses. Exports bind the exact certified trajectory and certification model plus validated frame and length-unit identity. The CLI carries the validated request and candidate in its version 1 export DTO and rechecks every output. E01–E06 are executable core vectors; E07–E10 are named scheduler and occupancy integration procedures in [integration.md](integration.md). Ecosystem adapters and collision/reservation claims remain outside this stage.

**Scope**

- Export authoritative time-polynomial trajectories to piecewise cubic translation and rational rotation-chart approximations with same-time position and angle error proofs.
- Add exact coverage/continuity checks and an independent export checker. Bind each export to its source trajectory, model, frame, units, and time domain.
- Define canonical node poses and immutable positive integer-duration rest-to-rest edge templates. Check endpoint rest state, profile identity, duration identity, and complete occupancy coverage.
- Add versioned validated DTOs and CLI support for sampling and export. Deserialization yields unverified candidates requiring validation.
- Keep Clearpath, Footprint, Interlock, and Swarm out of core dependencies; provide plain-data examples/contracts only until separately pinned adapters exist.

**Exit gate**

- E01–E10 pass as executable vectors or explicitly named integration procedures.
- Every accepted approximation covers the full time domain with verified same-time error bounds and exact shared endpoints.
- Unknown, partial, retimed, or non-rest artifacts cannot become scheduler templates.

## Stage 6 — hardening and v0.1 publication

**Status:** Partial. Added a 10,000-case deterministic rational arithmetic oracle and a 96-case straight differential-drive derivative property sweep, sanitizer fuzz targets for core trajectory/export input and CLI JSON input (including valid-certificate acceptance and tampered-certificate rejection assertions), bounded fuzz smoke CI, WebAssembly and Linux musl core checks, package metadata/license review, a release changelog, and measured straight, cubic, high-curvature, warehouse-route, incompatible-join, bounded duration-search, differential-drive rejection/certification, sampling, tolerance-sweep export/check, and single-profile template-precomputation workloads. The CLI replay regression remains active. The full SPEC §18 workload matrix, allocation measurements, multi-profile graph and scheduler measurements, and completion of partial Stage 2–4 requirements remain open. Peak RSS for the final benchmark process was 79,151,104 bytes. A fresh RustSec scan on 2026-12-26 checked 1,691 advisories, reported zero findings, and identified a database update from 2026-12-24. Both package archives verified locally; CLI verification used a local crates.io patch for the unpublished core package. Local Rust 1.85 cross-target checks could not run because those targets are not installed for that toolchain; CI checks those targets on stable.

**Scope**

- Complete extended property/differential tests, malformed-input and certificate fuzzing, deterministic replay checks, and target/build checks.
- Measure the benchmark program in SPEC.md §18 and record environment, work, latency, memory, certification rates, duration, and unresolved outcomes.
- Finish API/CLI docs, integration cookbook, fixtures/seeds, package/license review, and documented deviations/limitations.
- Verify all normative conformance vectors are executable tests or named integration procedures.

**Exit gate**

- **Not met yet.** Stage 2–4 statuses above still list required implementation gaps. SPEC §18 multi-profile graph/storage, scheduler throughput, allocation, and remaining workload cases remain unmeasured.
- The implemented local quality gates pass; CI now includes MSRV/stable checks, release tests, docs, no-default-feature checks, target builds, and bounded nightly fuzz smoke runs. The fresh RustSec scan found no advisories for the current lockfile.
- Core and CLI package manifests and license contents were reviewed. Both archives pass local Cargo package verification; CLI verification uses a local patch for the not-yet-published core dependency.
- no_std + alloc, limited CLI serde, and production `forbid(unsafe_code)` are present. Release notes and user docs state the physical, collision, and optimality assurance boundaries.

## Cross-stage review checklist

For each implementation slice, review these questions before merging it into the next stage:

1. Does it preserve the exact ordered spatial path and all source identities?
2. Are every requested continuous quantity and both applicable boundary sides either proven or reported unknown?
3. Are arithmetic, allocation, subdivision, candidate, and output work bounded and accounted for?
4. Are unsupported behavior, proof failure, infeasibility, and a violated candidate represented distinctly?
5. Does any public behavior change require updates to the Warmplane skill, user guide, integrator guides, or whitepaper/architecture docs?

## Initial repository state

At plan creation, the repository contains a minimal Cargo package and `src/main.rs` stub. No existing library architecture or implementation is assumed. The first implementation slice should therefore establish Stage 0 and retain the spec as the normative source; it should not attempt to implement the full scope in one change.
