# Implementation decisions

## D-0001 — Exact rational representation

**Status:** Accepted for Stage 0

Use `num-rational` with its `num-bigint` backend, backed by `num-bigint`,
`num-integer`, and `num-traits`. These established crates provide normalized
arbitrary-precision integer/rational primitives and have no default `std`
requirement in this workspace configuration, supporting the core's initial
`no_std + alloc` build. The core wraps the rational type so every construction
and arithmetic result can be checked against Tempo's explicit numeric policy.

The initial limits follow SPEC.md §2.1: 64-bit input numerator/denominator
components and 512-bit normalized intermediate components. Raw temporary
components have an explicit 1024-bit cap so cross-products are bounded before
reduction. These are resource limits, not precision or rounding rules. A
request that exceeds them returns a typed error.

Cargo version requirements are constrained to the compatible 0.4 line for
`num-rational` and `num-bigint`, 0.1 for `num-integer`, and 0.2 for
`num-traits`; `Cargo.lock` records the resolved versions. The initial local
registry contains `num-rational 0.4.2` and `num-bigint 0.4.8`. Revisit the
choice if a later arithmetic proof needs a primitive that these crates cannot
provide, and record any replacement before using it.

The initial `cargo audit` attempt could not fetch the RustSec advisory database
because network DNS is unavailable in this environment. No advisory result is
claimed; rerun the audit when the database can be reached.

## D-0002 — Workspace and MSRV

**Status:** Accepted for Stage 0

Use a two-member Cargo workspace with the core library and a standard-library
CLI shell. Set edition 2024 and MSRV 1.85, matching SPEC.md §1.2. The initial
CLI shell was later extended with a limited version 1 JSON interface for
validation, length bounds, parameterization, planned stops, verification,
sampling, and export. The core defaults to `no_std + alloc`, exposes an opt-in
`std` feature, and forbids unsafe code.
