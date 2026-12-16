# Benchmarking Ro-Physics

The Criterion suite measures body-count scaling, high-velocity CCD, constraint-heavy scenes, polygon collision, primitive collision pairs, and spatial queries. Sources are in [`stress.rs`](stress.rs).

## Run

From the repository root:

```bash
cargo bench -p ro_physics --bench stress
```

Criterion writes detailed results and estimates under `target/criterion/`. To compare runs, preserve that directory or use Criterion's baseline support:

```bash
cargo bench -p ro_physics --bench stress -- --save-baseline before
# Make a change, then:
cargo bench -p ro_physics --bench stress -- --baseline before
```

Run the same command on the same machine and toolchain for comparisons. Avoid running other CPU-heavy tasks at the same time; connect to power, use a consistent performance mode, and let the machine cool between sustained runs. Expect variance from OS scheduling, CPU frequency scaling, thermal throttling, and background work. Criterion estimates are not portable promises of application frame rate.

## What each group measures

- `stress_many_bodies` / `bench_scaling`: world stepping with increasingly large body populations; the scaling group includes 100, 1,000, and 10,000 bodies.
- `stress_high_velocity`: stepping scenes with fast bodies to exercise continuous collision detection.
- `stress_constraints`: constraint-heavy articulated scenes.
- `stress_polygons`: polygon collision workloads.
- `bench_collision`: isolated circle-circle, circle-polygon, and polygon-polygon narrow-phase calls.
- `bench_queries`: point, AABB, ray, and all-hit ray queries.

The stress scene setup and input distributions are part of the benchmark source. Some setup code is intentionally outside the timed loop so the reported sample focuses on stepping or the named operation.

## Publishing a baseline

No timing baseline is published yet. Before adding one to the README or a release note, include:

- CPU model and core/thread count; memory amount if relevant.
- OS and version, Rust compiler version (`rustc -Vv`), target triple, and build profile.
- Exact command, Criterion output, and whether turbo/power-management settings were changed.
- The commit tested and whether the values are medians, estimates, or a before/after comparison.

Do not infer or hand-enter timings from a different machine. CI benchmark runs are useful regression signals, but shared virtual runners are noisy and should not be presented as a stable hardware baseline without qualification.
