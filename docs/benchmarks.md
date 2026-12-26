# Benchmarks

## Reproduction

Run the current supported-workload programme in an optimized build:

```sh
cargo bench -p tempo --bench stage6_program
```

The executable measures rest-to-rest straight-line chains with 1, 10, and 100
segments. Parameterization latency is sampled per request and reported as
p50/p95/p99/max, alongside certification rate, throughput, mean subdivision
work, and generated duration. It also samples the first certified trajectory
at 101 rational times and exports/checks it with position tolerance `1/100`,
angle tolerance `1/100`, chart resolution 8, and a 2,048 piece ceiling.

## Recorded run

Environment: `rustc 1.99.1 (58cf8f9c3 2026-10-13)`, macOS 27.0.0, arm64
Apple M5. This is one local optimized run; latency and throughput are
observations, not guarantees.

| Workload | Parameterization trials | Certified | p50 | p95 | p99 | max | Mean subdivision work | Duration | Export/check | Pieces |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 straight segment | 1,000 | 1,000 (100%) | 101,250 ns | 107,000 ns | 110,375 ns | 173,583 ns | 4 | 10 ticks | 1.07 ms | 4 |
| 10 straight segments | 300 | 300 (100%) | 1.04 ms | 1.07 ms | 1.13 ms | 1.14 ms | 40 | 100 ticks | 10.62 ms | 40 |
| 100 straight segments | 30 | 30 (100%) | 10.49 ms | 10.61 ms | 10.62 ms | 10.74 ms | 400 | 1,000 ticks | 107.83 ms | 400 |

Sampling 101 exact times took 4.62 ms, 5.20 ms, and 6.30 ms respectively
(about 45.8, 51.5, and 62.4 microseconds per sample). All three export results
passed the independent checker. The 100-segment export emitted 400 pieces.

Peak memory and allocation counts are not reported. `/usr/bin/time -l` could
run the benchmark but the sandbox denied its `kern.clockrate` query and exited
before reporting resident memory. The benchmark does not yet cover cubic or
high-curvature geometry, differential-drive profiles, rejected join families,
warehouse corners, duration-search distributions, or scheduler template
precomputation. These results do not satisfy those unmeasured SPEC.md §18
workloads and do not support real-time or physical execution claims.
