# Tempo

Tempo is a deterministic Rust library for certified time parameterization of a
prescribed planar path. It preserves path geometry and separates mathematical
kinematic guarantees from collision checking, physical reachability, and
execution authority. See [docs/SPEC.md](docs/SPEC.md) for the normative draft
and [docs/PLAN.md](docs/PLAN.md) for staged implementation work.

## Workspace

- `crates/tempo` is the integration-neutral core library. It defaults to
  `no_std + alloc` and forbids unsafe code.
- `crates/tempo-cli` is the standard-library command-line shell. User-facing
  commands are added in Stage 3.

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
