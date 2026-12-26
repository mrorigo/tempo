# Changelog

## Unreleased

### Added

- Stage 6 deterministic rational arithmetic oracle coverage and bounded core and
  CLI fuzz targets with seed inputs.
- Differential-drive property checks compare sampled speed, acceleration, and
  jerk with exact wheel kinematics over 96 varied straight trajectories.
- CI checks for WebAssembly and Linux musl core builds and nightly fuzz smoke
  runs.
- A release benchmark for straight, cubic, high-curvature and warehouse paths,
  rejected joins, differential-drive verification, exact sampling, export
  tolerance scaling, and fixed edge template precomputation. Results are in
  `docs/benchmarks.md`.

### Changed

- Package metadata and per-crate MIT/Apache license files now make the core and
  CLI package contents explicit.
- README capability statements now match the implemented heading, hold, turn,
  export, and differential-drive support.

### Release limitations

- The core package was assembled locally. The CLI package was assembled using a
  local crates.io patch for the unpublished `tempo` 0.1.0 dependency. Both
  packages verified locally; publication and registry-backed CLI verification
  remain pending.
- A fresh RustSec audit checked 1,691 advisories and found no vulnerabilities.
  The database update is dated 2026-12-24.
- Benchmark allocation counts and several SPEC.md §18 workloads remain
  unmeasured. Peak RSS was 79,151,104 bytes for the measured workload. See
  `docs/benchmarks.md`.
