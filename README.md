# Aeth Physics

A BeamNG.drive-inspired soft-body car physics game for Windows, written in Rust.

The project is split so that the simulation stays headless and testable:

| Path                   | Contents                                                       |
| ---------------------- | -------------------------------------------------------------- |
| `crates/aeth_physics`  | Physics library: no graphics, no I/O, `#![forbid(unsafe_code)]` |
| `crates/aeth_game`     | Game binary: window, input and rendering (macroquad)            |
| `vehicles/`            | Vehicle definitions (reserved for later tasks)                  |
| `docs/`                | Design and technical documentation (reserved for later tasks)   |

`knowledge.md` in the repository root holds the rules the project is developed
under.

## Requirements

- Windows 10 or 11
- Rust 1.99 or newer (`rustc`, `cargo`) with the `x86_64-pc-windows-msvc` default toolchain
- Build tools for MSVC (Visual Studio Build Tools with the C++ workload)

The rendering layer needs an OpenGL 3.3 capable GPU and driver.

## Build

```sh
cargo build            # debug build of the whole workspace
cargo build --release  # optimized build
```

## Run

```sh
cargo run --release -p aeth_game
```

A 1280x720 window opens and shows a slowly rotating cube with an FPS counter in
the top-left corner. Press `Esc` to quit.

## Physics core

`crates/aeth_physics` is a headless, deterministic soft-body solver. Every
simulation quantity is `f64` (`glam::DVec3`), there are no threads, no SIMD or
fast-math flags, and the crate forbids `unsafe`.

- **Nodes** are point masses with a velocity, force accumulator, fixed flag,
  ground radius and Coulomb friction coefficient.
- **Beams** are spring-dampers along their axis: `F = k(L - L0)` plus damping on
  the relative velocity projected on the axis. Beams strained past
  `yield_strain` plastically move `rest_len` towards the current length (a
  permanent dent); beams strained past `break_strain` stop applying force.
- **Stepping** is semi-implicit Euler at a fixed `DT = 1/2000 s`.
  `World::step_fixed()` runs exactly one step; `World::step(dt)` splits any
  `dt` into equal substeps no longer than `DT`, so results do not depend on the
  caller's frame time.
- **Ground contact** is a plane at `World::ground_y`: penetrating nodes are
  projected back out (positionally, so fast nodes cannot tunnel), the closing
  normal velocity is cancelled with an impulse, and the tangential velocity is
  reduced by a Coulomb friction impulse limited by `mu * |Jn|`.
- **Stability** is reported by `World::max_stable_dt()`, a per-node bound
  `min(2/sqrt(2*sum(k)/m), 2/(2*sum(c)/m))` over incident beams;
  `World::timestep_is_stable(dt)` checks a step against it.
- **Diagnostics**: `kinetic_energy`, `potential_energy`, `spring_energy`,
  `total_energy`, `has_nan`, `max_node_speed`, `lowest_node_y`, `max_strain`.
- `build_test_cube(side, total_mass, stiffness, damping)` returns an elastic
  cube: 8 corner nodes, 12 edges, 12 face diagonals and 4 space diagonals
  (28 beams), resting on `y = 0`. The tuned defaults are 1 m, 100 kg,
  2e5 N/m and 200 Ns/m.

### Physics examples

```sh
cargo run --release -p aeth_physics --example telemetry   # one row per 0.1 s simulated
cargo run --release -p aeth_physics --example bench       # 300 nodes / 1000 beams, steps per second
```

On the development machine (AMD Ryzen 7 6800H, 8 cores) the bench mesh runs at
about 50,000 steps/s, against a 20,000 steps/s target.

## Checks

```sh
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test --release
cargo build --release
```

## Dependencies

- [`macroquad`](https://crates.io/crates/macroquad) `=0.4.16` (MIT/Apache-2.0) — windowing, input and 3D/2D drawing for `aeth_game`.
- [`glam`](https://crates.io/crates/glam) `=0.27.0` (MIT/Apache-2.0) — `f64` vector math (`DVec3`) for `aeth_physics`.

Both are pinned to exact versions in their `Cargo.toml`.

## License

MIT. See [LICENSE](LICENSE).
