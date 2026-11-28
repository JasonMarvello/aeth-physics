# Vehicle format (version 1)

A vehicle is a JSON document describing a soft-body lattice of nodes and beams.
The crate `aeth_vehicle` loads it, validates it and builds an
`aeth_physics::World` from it. The repository ships one vehicle,
`vehicles/sedan.json`, which is generated rather than handwritten.

## Axes and units

Vehicle-local axes follow the direction the car drives in:

| Axis | Meaning  |
| ---- | -------- |
| `+x` | forward  |
| `+y` | up       |
| `+z` | right side of the car |

Lengths are metres, masses kilograms, stiffness newtons per metre, damping
newton-seconds per metre, and `friction` is a dimensionless Coulomb coefficient.

`VehicleDef::build(origin)` adds `origin` to every node position and does
nothing else: it never rotates, so vehicle-local axes are world axes.

## Document

```json
{
  "name": "sedan",
  "version": 1,
  "beam_types": {
    "frame": {
      "stiffness": 400000.0,
      "damping": 300.0,
      "yield_strain": 0.03,
      "break_strain": 0.15
    }
  },
  "nodes": [
    {
      "name": "x0_y0_z0",
      "pos": [-2.0, 0.25, -0.8],
      "mass": 19.157088,
      "friction": 0.8,
      "radius": 0.05
    }
  ],
  "beams": [{ "a": "x0_y0_z0", "b": "x1_y0_z0", "type": "frame" }]
}
```

| Field        | Type                        | Meaning                                    |
| ------------ | --------------------------- | ------------------------------------------ |
| `name`       | string                      | Human readable name, e.g. `"sedan"`        |
| `version`    | integer                     | Must be `1`; any other value is rejected    |
| `beam_types` | object of id → beam type    | Spring parameters shared by beams          |
| `nodes`      | array of nodes              | Added to the world in this order            |
| `beams`      | array of beams              | Added to the world in this order            |

Every object rejects unknown fields: a misspelled key is an error, never an
ignored value.

### Beam type

| Field          | Type            | Meaning                                          |
| -------------- | --------------- | ------------------------------------------------ |
| `stiffness`    | number          | Axial stiffness in N/m, finite and non-negative  |
| `damping`      | number          | Axial damping in Ns/m, finite and non-negative   |
| `yield_strain` | number or `null`| Strain above which the beam deforms permanently; `null` means never |
| `break_strain` | number or `null`| Strain above which the beam breaks; `null` means never |

`null` is stored as `f64::INFINITY` in the physics beam. A present value must be
positive and not NaN; values above 1 are allowed but never reached by a chassis
that is still intact.

### Node

| Field      | Type             | Meaning                                            |
| ---------- | ---------------- | -------------------------------------------------- |
| `name`     | string           | Unique inside the document                         |
| `pos`      | `[x, y, z]`      | Vehicle-local position, finite metres              |
| `mass`     | number           | Kilograms, finite and greater than zero            |
| `friction` | number           | Coulomb coefficient, finite and non-negative       |
| `radius`   | number           | Ground contact radius in metres, finite and non-negative |

### Beam

| Field  | Type   | Meaning                                  |
| ------ | ------ | ---------------------------------------- |
| `a`    | string | Name of the first node                   |
| `b`    | string | Name of the second node                  |
| `type` | string | Id of a beam type in `beam_types`        |

The rest length is not stored: `build` computes it from the two node positions,
so a beam can never start pre-strained.

## Validation

`VehicleDef::from_json_str` parses, checks the version and runs
`VehicleDef::validate`. `VehicleError` has one variant per failure:

| Variant                       | Cause                                                     |
| ----------------------------- | --------------------------------------------------------- |
| `Json`                        | Not JSON, wrong shape, unknown field, missing field, number out of range |
| `UnsupportedVersion`          | `version` is not `1`                                      |
| `NoNodes`                     | `nodes` is empty                                          |
| `DuplicateNodeName`           | Two nodes share a name                                    |
| `UnknownNode`                 | A beam names a node that does not exist                   |
| `UnknownBeamType`             | A beam names a beam type that does not exist              |
| `SelfLoop`                    | A beam connects a node to itself                          |
| `DuplicateBeam`               | The same node pair is connected twice, in either order     |
| `InvalidMass`                 | Mass is zero, negative, NaN or infinite                   |
| `InvalidPosition`             | A position, or the `build` origin, is not finite          |
| `InvalidFriction`             | Friction is negative or not finite                        |
| `InvalidRadius`               | Radius is negative or not finite                          |
| `ZeroLengthBeam`              | Both endpoints sit at exactly the same position           |
| `InvalidBeamType`             | Stiffness/damping negative or not finite, strain limit not positive |
| `Physics`                     | `aeth_physics` rejected a beam that passed validation     |

NaN and infinity cannot be written in JSON, so those cases are reachable only
through a hand-built in-memory definition; the tests cover them that way.

## Ordering and determinism

Node and beam order in the document is the order used in the `World`, and it is
part of the format's meaning: two builds of the same document are bit-identical.
Name lookups go through a hash map, but no iteration ever depends on it.

## API

```rust
use aeth_physics::DVec3;
use aeth_vehicle::VehicleDef;

let text = std::fs::read_to_string("vehicles/sedan.json")?;
let def = VehicleDef::from_json_str(&text)?;
let vehicle = def.build(DVec3::new(0.0, 0.25, 0.0))?;

assert_eq!(vehicle.world.node_count(), def.nodes.len());
assert_eq!(vehicle.node_names.len(), def.nodes.len());
```

`Vehicle` holds the `World`, the node names in world-node order, and the
definition's name and version. `VehicleDef::to_json_string` writes the document
back as pretty JSON with a trailing newline; `VehicleDef::lowest_node_y` reports
the lowest local `y`, which is how a caller places a vehicle on the ground.

## The sedan chassis

`vehicles/sedan.json` is generated by `aeth_vehicle::sedan::definition`:

| Property      | Value                                                          |
| ------------- | -------------------------------------------------------------- |
| Lattice       | `x ∈ {-2, -1, 0, 1, 2}`, `y ∈ {0.25, 0.75, 1.25}`, `z ∈ {-0.8, 0, 0.8}` |
| Nodes         | 45, named `x{station}_y{layer}_z{column}`, radius 0.05 m, friction 0.8 |
| Beams         | 296: 96 `frame` edges and 200 `brace` diagonals                 |
| Mass          | 1000 kg, the two front stations (`x = +2`, `x = +1`) at 1.4× the rest |
| Dimensions    | 4.0 m long, 1.0 m tall, 1.6 m wide                              |
| `frame` type  | stiffness 4e5 N/m, damping 300 Ns/m, yield 0.03, break 0.15     |
| `brace` type  | stiffness 2e5 N/m, damping 200 Ns/m, yield 0.03, break 0.15     |

The per-cell rule (12 edges, 12 face diagonals, 4 space diagonals, de-duplicated
across shared faces) resolves to 96 edges, 136 face diagonals and 64 space
diagonals for this 4 × 2 × 2 cell lattice.

Measured on the development machine:

- `max_stable_dt()` is **2.4468 ms**, against the fixed step of 0.5 ms, so
  `timestep_is_stable(DT)` holds with a 2.45× margin over the required 1 ms.
- Dropped from 0.5 m and simulated 4 s: max node speed 0.000001 m/s, max
  |strain| 0.0018 (0.18 %), no broken beams, lowest node settled exactly on its
  contact height (0.0500 m). The bounding box changed by +0.016 % (length),
  −0.121 % (height) and +0.037 % (width).

## Commands

```sh
cargo run -p aeth_vehicle --example gen_sedan          # rewrite vehicles/sedan.json
cargo run --release -p aeth_vehicle --example bench_sedan
cargo test --release -p aeth_vehicle                    # loader, generator, determinism, drop
```

`gen_sedan` is deterministic, and a test compares its output with the committed
file byte for byte, so the checked-in chassis cannot drift from the code that
made it. Regenerating the file must therefore leave the working tree clean.
