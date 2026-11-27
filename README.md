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

## Checks

```sh
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo build --release
```

## Dependencies

- [`macroquad`](https://crates.io/crates/macroquad) (MIT/Apache-2.0) — windowing, input and 3D/2D drawing for `aeth_game`.

## License

MIT. See [LICENSE](LICENSE).
