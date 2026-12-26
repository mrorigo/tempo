# Tempo

Tempo is a deterministic Rust library for exact planar path geometry,
time-polynomial motion, continuous translational kinematic checks, and
conservative cubic/chart interchange. It preserves path geometry and separates
mathematical kinematic guarantees from collision checking, physical
reachability, and execution authority. The implementation is an incomplete
subset of the normative draft; see [docs/PLAN.md](docs/PLAN.md) for current
stage status and [docs/USER-GUIDE.md](docs/USER-GUIDE.md) for supported use.

## Workspace

- `crates/tempo` is the integration-neutral core library. It defaults to
  `no_std + alloc` and forbids unsafe code.
- `crates/tempo-cli` is a standard-library shell; request parsing and user
  commands are not implemented yet.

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
```

The workspace targets Rust 1.85 or newer. The exact arithmetic dependency
selection and numeric policy are recorded in [docs/decisions.md](docs/decisions.md).

## License

Licensed under either of Apache License, Version 2.0 or MIT license, at your
option. See [LICENSE-APACHE](LICENSE-APACHE) and [LICENSE-MIT](LICENSE-MIT).
