# Tempo

Tempo is a deterministic Rust library for exact planar path geometry,
time-polynomial motion, continuous translational and angular kinematic checks,
and conservative cubic/chart interchange. It preserves path geometry and separates
mathematical kinematic guarantees from collision checking, physical
reachability, and execution authority. See [docs/USER-GUIDE.md](docs/USER-GUIDE.md)
for the supported request formats and [docs/PLAN.md](docs/PLAN.md) for stage status.

## Workspace

- `crates/tempo` is the integration-neutral core library. It defaults to
  `no_std + alloc` and forbids unsafe code.
- `crates/tempo-cli` is a standard-library command line tool with version 1
  JSON support for `validate`, `length`, `parameterize`, `stop`, `verify`,
  `sample`, and `export`. Requests support holonomic translation with constant
  or per-segment affine heading laws, fixed holds and explicit in-place turns.
  Export supports the certified heading and stationary phase forms implemented
  by the core. Differential-drive verification currently supports straight
  fixed-heading translation and explicit spins; curved-drive profiles are not
  implemented.
  See the [user guide](docs/USER-GUIDE.md) for the schema and current limits.

The core's initial numeric policy accepts rational numerator and denominator
components up to 64 bits, normalized intermediate components up to 512 bits,
and raw arithmetic temporaries up to 1024 bits. Callers can supply different
finite limits. Arithmetic returns typed errors when a bound is exceeded; it
does not round to fit.

## Build

```sh
cargo check --workspace
cargo check -p tempo --no-default-features
cargo test --workspace
cargo run -p tempo-cli -- validate request.json
```

The workspace targets Rust 1.85 or newer. The exact arithmetic dependency
selection and numeric policy are recorded in [docs/decisions.md](docs/decisions.md).

## License

Licensed under either of Apache License, Version 2.0 or MIT license, at your
option. See [LICENSE-APACHE](LICENSE-APACHE) and [LICENSE-MIT](LICENSE-MIT).
