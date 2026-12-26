# Benchmarks

## Reproduction

Run the supported-workload programme in an optimized build:

```sh
cargo bench -p tempo --bench stage6_program
```

The executable measures rest-to-rest straight-line chains with 1, 10, and 100
segments plus a single cubic curve. It reports parameterization and differential
drive verification latency separately, with p50/p95/p99/max, certification
counts, work, and duration. It also samples the first certified trajectory at
101 rational times and exports/checks it with position and angle tolerances
`1/100`, chart resolution 8, and a 2,048 piece ceiling.

## Recorded run

Environment: `rustc 1.99.1 (58cf8f9c3 2026-10-13)`, macOS 27.0.0, arm64
Apple M5. This is one local optimized run; latency and throughput are
observations, not guarantees.

| Workload | Trials | Certified | p50 | p95 | p99 | max |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 line, holonomic parameterization | 1,000 | 1,000 (100%) | 107,667 ns | 196,750 ns | 234,000 ns | 309,625 ns |
| 10 lines, holonomic parameterization | 300 | 300 (100%) | 941,833 ns | 986,750 ns | 1.03 ms | 1.05 ms |
| 100 lines, holonomic parameterization | 30 | 30 (100%) | 9.67 ms | 9.84 ms | 9.92 ms | 9.94 ms |
| 1 cubic, holonomic parameterization | 300 | 300 (100%) | 1.67 ms | 1.79 ms | 1.79 ms | 1.83 ms |
| 1 line, differential-drive verification | 100 | 100 (100%) | 201,041 ns | 224,458 ns | 228,667 ns | 237,667 ns |
| 10 lines, differential-drive verification | 100 | 100 (100%) | 2.11 ms | 2.22 ms | 2.25 ms | 2.29 ms |
| 100 lines, differential-drive verification | 30 | 30 (100%) | 20.62 ms | 21.14 ms | 21.15 ms | 21.96 ms |
| 1 cubic, differential-drive verification | 100 | 0 (unsupported/rejected) | 1.78 ms | 1.92 ms | 2.03 ms | 2.04 ms |

| Path | Mean subdivision work | Duration | Sampling 101 times | Export plus independent check | Export pieces |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 line | 4 | 10 ticks | 4.41 ms | 1.01 ms | 4 |
| 10 lines | 40 | 100 ticks | 5.13 ms | 10.07 ms | 40 |
| 100 lines | 400 | 1,000 ticks | 5.76 ms | 101.35 ms | 400 |
| 1 cubic | 6 | 10 ticks | 23.72 ms | 12.81 ms | 8 |

Straight differential-drive verification certified each line-chain trial.
Cubic differential-drive verification rejected all trials, consistent
with the current straight/spin-only supported drive profile. All holonomic
exports passed the independent checker.

Peak memory and allocation counts are not reported. `/usr/bin/time -l` failed
when the sandbox denied its `kern.clockrate` query. A second attempt to sample
RSS with `ps` was denied by the sandbox. The benchmark still omits high-curvature
paths, rejected join families, warehouse corners, varied duration-search
policies, tolerance sweeps, and scheduler template precomputation. These results
do not support real-time or physical execution claims and do not satisfy every
SPEC.md §18 workload.
