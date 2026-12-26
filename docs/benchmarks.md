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
101 rational times and exports/checks it with equal position and angle tolerances `1/10`, `1/100`, and `1/1000`,
chart resolution 8, and an 8,192 piece ceiling.

## Recorded run

Environment: `rustc 1.99.1 (58cf8f9c3 2026-10-13)`, macOS 27.0.0, arm64
Apple M5. This is one local optimized run; latency and throughput are
observations, not guarantees.

| Workload | Trials | Certified | p50 | p95 | p99 | max |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 line, holonomic parameterization | 1,000 | 1,000 (100%) | 99,541 ns | 168,209 ns | 171,917 ns | 207,167 ns |
| 10 lines, holonomic parameterization | 300 | 300 (100%) | 963,167 ns | 994,000 ns | 1.02 ms | 1.02 ms |
| 100 lines, holonomic parameterization | 30 | 30 (100%) | 9.80 ms | 9.86 ms | 9.94 ms | 10.45 ms |
| 1 cubic, holonomic parameterization | 300 | 300 (100%) | 1.78 ms | 1.95 ms | 2.03 ms | 2.08 ms |
| 1 line, differential-drive verification | 100 | 100 (100%) | 208,250 ns | 218,709 ns | 220,875 ns | 230,500 ns |
| 10 lines, differential-drive verification | 100 | 100 (100%) | 2.07 ms | 2.11 ms | 2.14 ms | 2.18 ms |
| 100 lines, differential-drive verification | 30 | 30 (100%) | 21.42 ms | 23.63 ms | 24.12 ms | 24.73 ms |
| 1 cubic, differential-drive verification | 100 | 0 (100 rejected) | 1.87 ms | 2.00 ms | 2.01 ms | 2.02 ms |

| Path | Mean subdivision work | Duration | Sampling 101 times | Export pieces at tolerances 1/10, 1/100, 1/1000 | Export/check times at same tolerances |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 line | 4 | 10 ticks | 4.45 ms | 2/4/8 pieces at 1/10, 1/100, 1/1000 | 0.59/0.99/1.85 ms |
| 10 lines | 40 | 100 ticks | 4.86 ms | 20/40/80 pieces | 5.75/9.84/18.71 ms |
| 100 lines | 400 | 1,000 ticks | 6.10 ms | 200/400/800 pieces | 60.33/104.79/200.88 ms |
| 1 cubic | 6 | 10 ticks | 24.56 ms | 4/8/14 pieces | 5.97/14.38/27.25 ms |

Straight differential-drive verification certified each line-chain trial.
Cubic differential-drive verification rejected all trials, consistent
with the current straight/spin-only supported drive profile. All holonomic
exports passed the independent checker.

Peak resident set size was 4,947,968 bytes (about 4.72 MiB), reported by
`/usr/bin/time -l` around the complete benchmark process. Allocation counts are
not reported. The benchmark still omits high-curvature
paths, rejected join families, warehouse corners, varied duration-search
policies, and scheduler template precomputation. These results
do not support real-time or physical execution claims and do not satisfy every
SPEC.md §18 workload.
