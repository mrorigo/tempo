# Benchmarks

## Available microbenchmark

Run the bounded straight-line generation and verification microbenchmark with:

```sh
cargo bench -p tempo --bench line_parameterization
```

It reports iteration count, elapsed nanoseconds, and mean nanoseconds for the
exact 10-unit rest-to-rest quintic reference case. It measures the current
implementation of candidate generation plus independent continuous verification.
It is a microbenchmark, not evidence of real-time behavior or a fleet-planning
throughput guarantee.

## Current gaps

## Recorded run

One run on 2026-12-26 used `rustc 1.99.1 (58cf8f9c3 2026-10-13)` on macOS
Darwin 27.0, arm64. The command above reported 1,000 successful exact
straight-line generations in 180,138,292 ns total, or 180,138 ns mean per
iteration. This is one aggregate run and does not provide a percentile or
allocation measurement.

The broader workload programme in SPEC.md §18 is not implemented yet. In
particular, the repository does not currently measure cubic-chain scaling,
proof-bound tightness, allocator use, p50/p95/p99 distributions, certificate
rates across varied models, or export piece-count tradeoffs. Do not treat the
single straight-line benchmark as satisfying the full v0.1 benchmark gate.
