# Benchmarks

## Reproduction

Run the supported-workload programme in an optimized build:

```sh
cargo bench -p tempo --bench stage6_program
```

The executable measures rest-to-rest straight-line chains with 1, 10, and 100
segments, a cubic curve, a high-curvature cubic, and a three-segment rectilinear
warehouse route. It reports holonomic parameterization and differential-drive
verification latency separately, with p50/p95/p99/max, certification counts,
work, and duration. It samples each certified trajectory at 101 rational times.
Export checks use equal position and angle tolerances `1/10`, `1/100`, and
`1/1000`, chart resolution 8, and an 8,192 piece ceiling. It also measures a
rejected mandatory incompatible join and constructs/validates 1, 10, and 100
copies of each certified edge template for one profile. It also measures 10,000
repetitions of a 100-edge interval-vector mock insertion over the precomputed
template pool; this mock does not implement a scheduler.

## Recorded run

Environment: `rustc 1.99.1 (58cf8f9c3 2026-10-13)`, macOS 27.0.0, arm64
Apple M5. This is one local optimized run under `/usr/bin/time -l`; latency and
throughput are observations, not guarantees.

| Workload | Trials | Certified | p50 | p95 | p99 | max |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 line, holonomic parameterization | 1,000 | 1,000 (100%) | 99,875 ns | 169,333 ns | 174,042 ns | 239,458 ns |
| 10 lines, holonomic parameterization | 300 | 300 (100%) | 951,375 ns | 981,041 ns | 993,542 ns | 1.04 ms |
| 100 lines, holonomic parameterization | 30 | 30 (100%) | 9.88 ms | 10.31 ms | 10.33 ms | 10.48 ms |
| 1 cubic, holonomic parameterization | 300 | 300 (100%) | 1.71 ms | 1.75 ms | 1.85 ms | 2.16 ms |
| 1 high-curvature cubic, holonomic parameterization | 100 | 100 (100%) | 2.23 ms | 2.28 ms | 2.39 ms | 2.44 ms |
| 3-segment warehouse route, holonomic parameterization | 100 | 100 (100%) | 294,584 ns | 303,208 ns | 322,041 ns | 323,792 ns |
| 1 line, differential-drive verification | 100 | 100 (100%) | 201,333 ns | 210,791 ns | 226,917 ns | 230,333 ns |
| 10 lines, differential-drive verification | 100 | 100 (100%) | 2.05 ms | 2.20 ms | 2.22 ms | 2.47 ms |
| 100 lines, differential-drive verification | 30 | 30 (100%) | 21.06 ms | 21.71 ms | 21.76 ms | 21.88 ms |
| 1 cubic, differential-drive verification | 100 | 0 (100 rejected) | 1.82 ms | 1.86 ms | 1.88 ms | 1.89 ms |
| 1 high-curvature cubic, differential-drive verification | 100 | 0 (100 rejected) | 2.32 ms | 2.37 ms | 2.38 ms | 2.38 ms |
| 3-segment warehouse route, differential-drive verification | 100 | 0 (100 rejected) | 428,000 ns | 448,125 ns | 466,166 ns | 476,625 ns |
| Mandatory incompatible fly-through join | 1,000 | 0 (1,000 rejected) | 12,042 ns | 12,417 ns | 12,666 ns | 16,833 ns |
| 10-line bounded duration search | 100 | 100 (100%) | 1.93 ms | 2.08 ms | 2.16 ms | 2.22 ms |

| Path | Mean subdivision work | Duration | Sampling 101 times | Export pieces at tolerances 1/10, 1/100, 1/1000 | Export/check time at same tolerances |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 line | 4 | 10 ticks | 4.68 ms | 2/4/8 | 0.59/0.97/1.82 ms |
| 10 lines | 40 | 100 ticks | 4.13 ms | 20/40/80 | 5.58/9.55/18.10 ms |
| 100 lines | 400 | 1,000 ticks | 5.61 ms | 200/400/800 | 58.46/101.44/190.91 ms |
| 1 cubic | 6 | 10 ticks | 24.73 ms | 4/8/14 | 5.52/13.14/26.14 ms |
| 1 high-curvature cubic | 22 | 100 ticks | 21.46 ms | 8/16/24 | 11.97/26.76/46.14 ms |
| 3-segment warehouse route | 12 | 30 ticks | 4.84 ms | 6/12/24 | 1.77/2.97/5.60 ms |

| Path | 1 template | 10 templates | 100 templates | Mock 100-edge batch |
| --- | ---: | ---: | ---: |
| 1 line | 0.23 ms | 2.33 ms | 22.39 ms | about 0.20 µs |
| 10 lines | 2.26 ms | 22.33 ms | 223.48 ms | about 0.20 µs |
| 100 lines | 26.67 ms | 267.61 ms | 2,663.98 ms | about 0.20 µs |
| 1 cubic | 4.18 ms | 40.65 ms | 407.94 ms | about 0.20 µs |
| 1 high-curvature cubic | 8.07 ms | 83.14 ms | 824.88 ms | about 0.20 µs |
| 3-segment warehouse route | 0.68 ms | 6.77 ms | 67.77 ms | about 0.20 µs |

The bounded duration search certified all 100 trials with a mean of 7 candidates
and a certified duration of 64 ticks. Straight differential-drive verification
certified each line-chain trial.
Cubic and warehouse differential-drive verification rejected all trials,
consistent with the current straight/spin-only supported drive profile. Every
holonomic export passed the independent checker. Template precomputation repeats
one certified edge and one profile. The mock insertion only checks positive,
nonoverlapping integer intervals in a vector; it does not model graph conflicts,
resource capacity, storage, or a scheduler implementation.

Peak resident set size was 79,151,104 bytes (about 75.48 MiB), reported by
`/usr/bin/time -l` around the complete benchmark process. Allocation counts are
not reported. The benchmark still omits multi-profile graphs, template storage,
scheduler throughput, varied duration-search policies, and several other SPEC.md
§18 cases. These results do not support real-time or physical execution claims
and do not satisfy every SPEC.md §18 workload.
