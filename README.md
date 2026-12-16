# Ro-Physics

A 2D rigid-body physics engine built from scratch in Rust, with an interactive WGPU demo.

[![CI](https://github.com/TheronRadley/ro-physics/actions/workflows/ci.yml/badge.svg)](https://github.com/TheronRadley/ro-physics/actions/workflows/ci.yml)
[![Crates.io](https://img.shields.io/crates/v/ro_physics.svg)](https://crates.io/crates/ro_physics)
[![Docs.rs](https://docs.rs/ro_physics/badge.svg)](https://docs.rs/ro_physics)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](LICENSE-MIT)

![Illustration of the Ro-Physics Stress Lab scene: a box pyramid, circles, polygons, a jointed ragdoll, and fast projectiles](assets/stress-lab-preview.svg)

*Stress Lab scene illustration based on the demo setup; this is not a captured runtime screenshot.*

## Why Ro-Physics?

Ro-Physics is for Rust developers who want a compact, inspectable 2D engine they can learn from, experiment with, or embed alongside a custom renderer. The collision detection, contact solver, constraints, broad phase, and spatial queries are implemented in this repository rather than hidden behind a binding; the included WGPU demo makes the simulation visible and easy to explore. It aims for repeatable results for identical inputs on the same build and platform, but does **not** promise cross-platform bitwise determinism. If you need a broad, mature production feature set, compare it with established engines such as [Rapier](https://rapier.rs/) and choose based on your requirements.

## Features

- Static, dynamic, and kinematic rigid bodies
- Convex polygons, circles, SAT collision detection, and contact manifolds
- Distance, revolute, and motor joints
- Coulomb friction and per-collider restitution
- Sleeping and continuous collision detection
- AABB-tree broad phase and point, AABB, and ray queries
- Fixed-step simulation and interactive WGPU debug visualization

See [CAPABILITIES.md](CAPABILITIES.md) for supported features and limitations.

## Quick example

```rust
use ro_physics::prelude::*;

let mut world = World::with_gravity(Vec2::new(0.0, -9.81));
let ground = world.create_static_body(Transform::identity());
let _ = world.add_box(ground, Vec2::new(10.0, 0.5), 0.0);

let ball = world.create_dynamic_body(Transform::new(
    Vec2::new(0.0, 5.0),
    Rot2::identity(),
));
let _ = world.add_circle(ball, 0.5, 1.0);

world.step(1.0 / 60.0);
```

## Interactive demo

Clone the repository and run the demo workspace member:

```bash
git clone https://github.com/TheronRadley/ro-physics.git
cd ro-physics
cargo run -p ro_demo
```

The demo needs a working graphics backend and windowing environment. Scene selection: `1` Gravity, `2` Stacking, `3` Dominoes, `4` Bouncy, `5` Polygons, `6` Ragdoll, `7` Stress Lab.

| Key | Action |
| --- | --- |
| Space | Pause / resume |
| R | Reload scene |
| T | Single step |
| 1–7 | Switch scene |
| D / C / V / S | Toggle AABBs / colliders / velocities / sleeping |
| + / - | Zoom in / out |
| Arrow keys | Pan camera |

## Benchmarks

Criterion benchmarks cover large body counts, high-velocity CCD, constraint-heavy scenes, polygon collisions, and spatial queries. To run them locally and record a comparable baseline, see [`crates/ro_physics/benches/README.md`](crates/ro_physics/benches/README.md).

| Baseline | Hardware / software | Status |
| --- | --- | --- |
| No published timing yet | Not measured in a reproducible environment | Results intentionally omitted rather than estimated |

Timings depend on CPU, OS, compiler, power mode, and thermal conditions. A useful public baseline should include those details and raw Criterion output; see the benchmark guide for the recording checklist.

## Physics validation

The checked-in tests are executable evidence, not a formal proof. Inspect and run them with `cargo test -p ro_physics --all-features`:

| Validation area | Evidence |
| --- | --- |
| Linear and angular momentum; elastic and inelastic energy behavior | [`crates/ro_physics/tests/conservation.rs`](crates/ro_physics/tests/conservation.rs) |
| Analytic shape properties, transforms, AABBs, finite states, deterministic replay, lifecycle and long-run stability | [`crates/ro_physics/tests/properties.rs`](crates/ro_physics/tests/properties.rs) |
| Unit and subsystem regressions | `#[cfg(test)]` modules across [`crates/ro_physics/src`](crates/ro_physics/src) |
| OS coverage | CI tests Linux, macOS, and Windows; see [the CI workflow](.github/workflows/ci.yml) |

These tests do not establish universal physical correctness; see [known limitations](CAPABILITIES.md#limitations).

## Installation

```toml
[dependencies]
ro_physics = "0.1"
```

Optional serialization backends can be enabled with the `serialization` feature. For local development in this repository:

```toml
[dependencies]
ro_physics = { path = "crates/ro_physics" }
```

## Contributing and security

Bug reports, feature proposals, and pull requests are welcome. Please read [CONTRIBUTING.md](CONTRIBUTING.md), follow the [Code of Conduct](CODE_OF_CONDUCT.md), and report security issues according to [SECURITY.md](SECURITY.md).

## License

Dual-licensed under [MIT](LICENSE-MIT) or [Apache License 2.0](LICENSE-APACHE), at your option.
