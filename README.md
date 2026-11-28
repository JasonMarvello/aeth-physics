# Aeth Physics

A BeamNG.drive-inspired soft-body car physics game for Windows, written in Rust.

The project is split so that the simulation stays headless and testable:

| Path                   | Contents                                                       |
| ---------------------- | -------------------------------------------------------------- |
| `crates/aeth_physics`  | Physics library: no graphics, no I/O, `#![forbid(unsafe_code)]` |
| `crates/aeth_vehicle`  | Vehicle JSON format, loader and the generated sedan chassis     |
| `crates/aeth_game`     | Game binary: window, input and rendering (macroquad)            |
| `vehicles/`            | Vehicle definitions: `sedan.json`, written by the generator      |
| `docs/`                | Documentation, including [`docs/vehicle-format.md`](docs/vehicle-format.md) and screenshots |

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

A 1280x720 window opens with the elastic cube dropped from 2 m, drawn as a
strain-coloured truss over a ground grid, with a debug HUD in the top-left
corner. Press `Esc` to quit.

### Controls

| Input | Action |
| --- | --- |
| `Esc` | quit |
| `Space` | pause / resume |
| `N` | single fixed step (while paused) |
| `[` / `]` | slower / faster time scale (`1.0`, `0.5`, `0.25`, `0.1`, `0.05`) |
| `1` | spawn the elastic cube, dropped from 2 m |
| `2` | spawn the soft plastic cube, dropped from 10 m |
| `3` | spawn the sedan chassis, dropped from 0.5 m |
| `K` | shove every node `+5 m/s` along `+x` |
| `R` | reset the current preset |
| `Tab` | cycle view mode: lines+nodes, lines, nodes |
| `F1` | toggle the HUD |
| `F` | toggle camera follow of the body centre of mass |
| Right mouse drag | orbit the camera |
| Mouse wheel | zoom (1 to 200 m) |

Spawning (`1`, `2`, `3`) and resetting (`R`) frame the camera on the whole drop
extent, ground to spawn height, so the 10 m soft cube stays in view. The framing
also pulls back for the body's bounding radius, which is what keeps the 5 m
sedan chassis fully visible; the cube presets keep their previous distances. It
keeps the current orbit angles, and the mouse drag and wheel then move it freely.

### Debug view

- Beams are coloured by axial strain: blue in compression, grey at rest, red in
tension, reaching full colour at +-5 % strain. Broken beams are not drawn.
- Nodes are 0.04 m spheres; pinned nodes are amber instead of white.
- The ground grid is drawn at `y = 0` with the axes highlighted.
- The HUD shows FPS, simulated time, real-time factor, steps and physics
milliseconds per frame, kinetic / potential / spring / total energy, maximum
node speed, maximum strain, broken beam count, node and beam counts, the current
time scale, and a red `SIM BEHIND` warning when a frame hit the 100-step cap.

The simulation runs in fixed steps of 1/2000 s. Each frame converts real time
into whole steps through an accumulator that carries the remainder, caps at 100
steps (dropping the excess and flagging `SIM BEHIND`), and can be paused,
slowed or single-stepped.

### Screenshots

```sh
cargo run --release -p aeth_game -- --auto-shots
```

Runs a scripted session driven by simulated time only and writes 1280x720 PNGs
to `docs/screenshots/`: `cube_t0.png` (t = 0 s), `cube_impact.png` (0.65 s),
`cube_rest.png` (3.0 s), `soft_spawn.png` (0 s, whole drop extent framed),
`soft_impact.png` (1.44 s), `soft_rest.png` (5.0 s), `sedan_spawn.png` (0 s) and
`sedan_rest.png` (4.0 s). Each shot prints its telemetry (sim time, max strain,
max node speed, lowest node y, broken beams) and pixel statistics.
`soft_spawn.png` additionally prints the projected normalised device
coordinates of the ground origin and the body centre; the two sedan shots
project **every** node and print the worst `|ndc.x|`, the worst `|ndc.y|` and
the number of nodes outside the viewport. The process exits with code 1 if any
frame has under 0.5 % non-background pixels, if a framed point falls outside
`[-1, 1]` in x or y, or if any sedan node leaves the viewport.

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

## Vehicle data

`crates/aeth_vehicle` owns the vehicle format: a version 1 JSON document of
named nodes, beams and beam types that the loader validates and turns into a
`World`. The full schema, the unit and axis conventions (`+x` forward, `+y` up,
`+z` right), the validation errors and the measured stability are documented in
[`docs/vehicle-format.md`](docs/vehicle-format.md).

The game embeds `vehicles/sedan.json` with `include_str!`, so the binary works
from any working directory. That file is generated, never edited by hand:

```sh
cargo run -p aeth_vehicle --example gen_sedan              # rewrite vehicles/sedan.json
cargo run --release -p aeth_vehicle --example bench_sedan # 45 nodes / 296 beams, steps per second
```

The sedan is a 5 x 3 x 3 lattice: 45 nodes, 296 beams (96 `frame` edges and 200
`brace` diagonals), 1000 kg with the two front stations carrying the engine at
1.4x the per-node mass. `max_stable_dt()` is 2.4468 ms against the fixed 0.5 ms
step, and the bench chassis runs at about 16,500 steps/s on the development
machine. A test compares the generator's output with the committed file byte
for byte, so the two cannot drift apart.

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
- [`serde`](https://crates.io/crates/serde) `=1.0.229` (MIT/Apache-2.0) with the `derive` feature, and [`serde_json`](https://crates.io/crates/serde_json) `=1.0.154` (MIT/Apache-2.0) — vehicle JSON for `aeth_vehicle` only.

Both are pinned to exact versions in their `Cargo.toml`.

## License

MIT. See [LICENSE](LICENSE).
