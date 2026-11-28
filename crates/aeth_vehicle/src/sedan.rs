//! Deterministic generator for the sedan chassis in `vehicles/sedan.json`.
//!
//! The chassis is a 5 x 3 x 3 lattice of 45 point masses: five stations along
//! the vehicle `x` axis (forward), three layers along `y` (up) and three
//! columns along `z` (right). Every lattice cell contributes its 12 edges, its
//! 12 face diagonals and its 4 space diagonals, de-duplicated across shared
//! faces, which gives 296 beams: 96 edges and 200 diagonals.
//!
//! The two front stations (`x = +2.0` and `x = +1.0`) carry the engine, so
//! their nodes weigh [`ENGINE_MASS_FACTOR`] times the others; all masses are
//! normalised so the sum is exactly [`TOTAL_MASS`] kilograms.
//!
//! The same code produces the committed file and the tests, so the file cannot
//! drift from the generator.

use std::collections::{BTreeMap, HashSet};

use crate::error::VehicleError;
use crate::format::{BeamDef, BeamTypeDef, NodeDef, VehicleDef, WheelDef, VERSION};

/// Stations along the vehicle `x` axis (forward), in metres.
pub const STATIONS_X: [f64; 5] = [-2.0, -1.0, 0.0, 1.0, 2.0];
/// Layers along the vehicle `y` axis (up), in metres.
pub const LAYERS_Y: [f64; 3] = [0.25, 0.75, 1.25];
/// Columns along the vehicle `z` axis (right), in metres.
pub const COLUMNS_Z: [f64; 3] = [-0.8, 0.0, 0.8];
/// Total mass of the chassis in kilograms.
pub const TOTAL_MASS: f64 = 1000.0;
/// Per-node mass multiplier at the two front (engine) stations.
pub const ENGINE_MASS_FACTOR: f64 = 1.4;
/// Coulomb friction coefficient of every node.
pub const FRICTION: f64 = 0.8;
/// Ground contact radius of every node, in metres.
pub const RADIUS: f64 = 0.05;
/// Stiffness of the lattice edges, in newtons per metre.
pub const FRAME_STIFFNESS: f64 = 4.0e5;
/// Damping of the lattice edges, in newton-seconds per metre.
pub const FRAME_DAMPING: f64 = 300.0;
/// Stiffness of the face and space diagonals, in newtons per metre.
pub const BRACE_STIFFNESS: f64 = 2.0e5;
/// Damping of the face and space diagonals, in newton-seconds per metre.
pub const BRACE_DAMPING: f64 = 200.0;
/// Absolute strain where the chassis starts to yield.
pub const YIELD_STRAIN: f64 = 0.03;
/// Absolute strain where the chassis breaks.
pub const BREAK_STRAIN: f64 = 0.15;
/// Decimals every position and mass is rounded to.
pub const DECIMALS: i32 = 6;

/// Beam type id of the lattice edges.
pub const FRAME_ID: &str = "frame";
/// Beam type id of the face and space diagonals.
pub const BRACE_ID: &str = "brace";
/// Beam type id of the suspension springs.
pub const SUSPENSION_ID: &str = "suspension";
/// Beam type id of the tyre ring and its spokes.
pub const TYRE_ID: &str = "tyre";
/// Beam type id of the steering arm and the tie rod.
pub const STEER_ID: &str = "steer";

/// Front axle position along `x`, in metres.
pub const FRONT_AXLE_X: f64 = 1.5;
/// Rear axle position along `x`, in metres.
pub const REAR_AXLE_X: f64 = -1.5;
/// Distance from the centre line to either wheel plane, in metres.
pub const WHEEL_Z: f64 = 0.9;
/// Tyre radius in metres: hub to ring node.
pub const TYRE_RADIUS: f64 = 0.33;
/// Nodes in one tyre ring.
pub const RING_NODES: usize = 12;
/// Ground contact radius of a ring node, in metres.
pub const RING_RADIUS: f64 = 0.03;
/// Hub height above the ground with an unloaded tyre, in metres.
pub const HUB_HEIGHT: f64 = TYRE_RADIUS + RING_RADIUS;
/// Height of the suspension mount on the chassis, in metres.
pub const MOUNT_HEIGHT: f64 = 0.75;
/// Distance from the hub back to the steering knuckle, in metres.
pub const KNUCKLE_OFFSET: f64 = 0.12;
/// Distance from the wheel plane inboard to the tie-rod anchor, in metres.
pub const STEER_LINK_INSET: f64 = 0.45;

/// Mass of one suspension mount node, in kilograms.
pub const MOUNT_MASS: f64 = 12.0;
/// Mass of one tie-rod anchor node, in kilograms.
pub const RACK_MASS: f64 = 6.0;
/// Mass of one steering knuckle node, in kilograms.
pub const KNUCKLE_MASS: f64 = 2.5;
/// Mass of one hub node, in kilograms.
pub const HUB_MASS: f64 = 12.0;
/// Mass of one tyre ring node, in kilograms.
pub const RING_MASS: f64 = 2.0;
/// Coulomb friction of a ring node; every other wheel node is frictionless.
pub const TYRE_FRICTION: f64 = 0.9;

/// Suspension spring stiffness, in newtons per metre.
pub const SUSPENSION_STIFFNESS: f64 = 1.5e5;
/// Suspension spring damping, in newton-seconds per metre.
pub const SUSPENSION_DAMPING: f64 = 4000.0;
/// Tyre ring and spoke stiffness, in newtons per metre.
pub const TYRE_STIFFNESS: f64 = 6.0e5;
/// Tyre ring and spoke damping, in newton-seconds per metre.
pub const TYRE_DAMPING: f64 = 150.0;
/// Strain at which a tyre beam breaks (the rubber lets go, it does not yield).
pub const TYRE_BREAK_STRAIN: f64 = 0.5;
/// Steering arm and tie-rod stiffness, in newtons per metre.
pub const STEER_STIFFNESS: f64 = 6.0e5;
/// Steering arm and tie-rod damping, in newton-seconds per metre.
pub const STEER_DAMPING: f64 = 200.0;

/// The four wheels in build order: name, axle `x`, side `z`.
pub const WHEELS: [(&str, f64, f64); 4] = [
    ("front_left", FRONT_AXLE_X, -WHEEL_Z),
    ("front_right", FRONT_AXLE_X, WHEEL_Z),
    ("rear_left", REAR_AXLE_X, -WHEEL_Z),
    ("rear_right", REAR_AXLE_X, WHEEL_Z),
];

/// Name of the lattice node at the given station, layer and column indices.
#[must_use]
pub fn node_name(station: usize, layer: usize, column: usize) -> String {
    format!("x{station}_y{layer}_z{column}")
}

/// The sedan chassis definition, built in a fixed order.
#[must_use]
pub fn definition() -> VehicleDef {
    let mut beam_types = BTreeMap::new();
    beam_types.insert(
        FRAME_ID.to_owned(),
        BeamTypeDef {
            stiffness: FRAME_STIFFNESS,
            damping: FRAME_DAMPING,
            yield_strain: Some(YIELD_STRAIN),
            break_strain: Some(BREAK_STRAIN),
        },
    );
    beam_types.insert(
        BRACE_ID.to_owned(),
        BeamTypeDef {
            stiffness: BRACE_STIFFNESS,
            damping: BRACE_DAMPING,
            yield_strain: Some(YIELD_STRAIN),
            break_strain: Some(BREAK_STRAIN),
        },
    );
    beam_types.insert(
        SUSPENSION_ID.to_owned(),
        BeamTypeDef {
            stiffness: SUSPENSION_STIFFNESS,
            damping: SUSPENSION_DAMPING,
            yield_strain: None,
            break_strain: None,
        },
    );
    beam_types.insert(
        TYRE_ID.to_owned(),
        BeamTypeDef {
            stiffness: TYRE_STIFFNESS,
            damping: TYRE_DAMPING,
            yield_strain: None,
            break_strain: Some(TYRE_BREAK_STRAIN),
        },
    );
    beam_types.insert(
        STEER_ID.to_owned(),
        BeamTypeDef {
            stiffness: STEER_STIFFNESS,
            damping: STEER_DAMPING,
            yield_strain: None,
            break_strain: None,
        },
    );

    let masses = node_masses();
    let mut nodes = Vec::with_capacity(masses.len());
    for (station, x) in STATIONS_X.iter().enumerate() {
        for (layer, y) in LAYERS_Y.iter().enumerate() {
            for (column, z) in COLUMNS_Z.iter().enumerate() {
                let index = nodes.len();
                nodes.push(NodeDef {
                    name: node_name(station, layer, column),
                    pos: [rounded(*x), rounded(*y), rounded(*z)],
                    mass: masses[index],
                    friction: FRICTION,
                    radius: RADIUS,
                });
            }
        }
    }

    let mut beams = lattice_beams();
    let mut wheels = Vec::with_capacity(WHEELS.len());
    for (name, axle_x, side_z) in WHEELS {
        let steerable = axle_x > 0.0;
        wheels.push(add_wheel(
            name, axle_x, side_z, steerable, &mut nodes, &mut beams,
        ));
    }

    VehicleDef {
        name: "sedan".to_owned(),
        version: VERSION,
        beam_types,
        nodes,
        beams,
        wheels,
    }
}

/// The sedan definition serialised exactly as `vehicles/sedan.json` stores it.
///
/// # Errors
///
/// Returns [`VehicleError::Json`] if a value cannot be written, which cannot
/// happen for the values this module produces.
pub fn json() -> Result<String, VehicleError> {
    definition().to_json_string()
}

/// Adds one wheel's nodes and beams and returns its document entry.
///
/// The wheel is built at rest: hub at [`HUB_HEIGHT`], tyre ring in the `x`/`y`
/// plane of the wheel, suspension mount directly above the hub, knuckle
/// [`KNUCKLE_OFFSET`] behind it and the tie-rod anchor [`STEER_LINK_INSET`]
/// inboard. The mount hangs from the four lattice nodes of its own column at
/// two stations, and the anchor from the four lattice nodes of the bottom layer
/// at the same stations.
fn add_wheel(
    name: &str,
    axle_x: f64,
    side_z: f64,
    steerable: bool,
    nodes: &mut Vec<NodeDef>,
    beams: &mut Vec<BeamDef>,
) -> WheelDef {
    let inboard = if side_z > 0.0 { -1.0 } else { 1.0 };
    let mount_name = format!("{name}_mount");
    let rack_name = format!("{name}_rack");
    let knuckle_name = format!("{name}_knuckle");
    let hub_name = format!("{name}_hub");
    let ring_names: Vec<String> = (0..RING_NODES)
        .map(|index| format!("{name}_ring{index}"))
        .collect();

    nodes.push(NodeDef {
        name: mount_name.clone(),
        pos: [rounded(axle_x), rounded(MOUNT_HEIGHT), rounded(side_z)],
        mass: MOUNT_MASS,
        friction: 0.0,
        radius: 0.0,
    });
    nodes.push(NodeDef {
        name: rack_name.clone(),
        pos: [
            rounded(axle_x - KNUCKLE_OFFSET),
            rounded(HUB_HEIGHT),
            rounded(side_z + inboard * STEER_LINK_INSET),
        ],
        mass: RACK_MASS,
        friction: 0.0,
        radius: 0.0,
    });
    nodes.push(NodeDef {
        name: knuckle_name.clone(),
        pos: [
            rounded(axle_x - KNUCKLE_OFFSET),
            rounded(HUB_HEIGHT),
            rounded(side_z),
        ],
        mass: KNUCKLE_MASS,
        friction: 0.0,
        radius: 0.0,
    });
    nodes.push(NodeDef {
        name: hub_name.clone(),
        pos: [rounded(axle_x), rounded(HUB_HEIGHT), rounded(side_z)],
        mass: HUB_MASS,
        friction: 0.0,
        radius: 0.0,
    });
    for (index, ring_name) in ring_names.iter().enumerate() {
        let angle = std::f64::consts::TAU * index as f64 / RING_NODES as f64;
        nodes.push(NodeDef {
            name: ring_name.clone(),
            pos: [
                rounded(axle_x + TYRE_RADIUS * angle.cos()),
                rounded(HUB_HEIGHT + TYRE_RADIUS * angle.sin()),
                rounded(side_z),
            ],
            mass: RING_MASS,
            friction: TYRE_FRICTION,
            radius: RING_RADIUS,
        });
    }

    let (near_station, far_station) = stations_around(axle_x);
    let column = if side_z > 0.0 { COLUMNS_Z.len() - 1 } else { 0 };
    for station in [near_station, far_station] {
        for layer in [1, 2] {
            beams.push(BeamDef {
                a: mount_name.clone(),
                b: node_name(station, layer, column),
                beam_type: FRAME_ID.to_owned(),
            });
        }
    }
    for station in [near_station, far_station] {
        for stay_column in [column, 1] {
            beams.push(BeamDef {
                a: rack_name.clone(),
                b: node_name(station, 0, stay_column),
                beam_type: FRAME_ID.to_owned(),
            });
        }
    }

    beams.push(BeamDef {
        a: mount_name.clone(),
        b: hub_name.clone(),
        beam_type: SUSPENSION_ID.to_owned(),
    });
    beams.push(BeamDef {
        a: hub_name.clone(),
        b: knuckle_name.clone(),
        beam_type: STEER_ID.to_owned(),
    });
    beams.push(BeamDef {
        a: knuckle_name.clone(),
        b: rack_name.clone(),
        beam_type: STEER_ID.to_owned(),
    });
    for index in 0..RING_NODES {
        beams.push(BeamDef {
            a: ring_names[index].clone(),
            b: ring_names[(index + 1) % RING_NODES].clone(),
            beam_type: TYRE_ID.to_owned(),
        });
    }
    for ring_name in &ring_names {
        beams.push(BeamDef {
            a: hub_name.clone(),
            b: ring_name.clone(),
            beam_type: TYRE_ID.to_owned(),
        });
    }

    WheelDef {
        name: name.to_owned(),
        hub: hub_name,
        mount: mount_name,
        knuckle: knuckle_name,
        steer_link: rack_name,
        radius: TYRE_RADIUS,
        steerable,
        ring: ring_names,
    }
}

/// The two station indices that bracket `x` in [`STATIONS_X`].
fn stations_around(x: f64) -> (usize, usize) {
    let last = STATIONS_X.len() - 2;
    let mut lower = 0;
    for (index, station) in STATIONS_X[..=last].iter().enumerate() {
        if x >= *station {
            lower = index;
        }
    }
    (lower, lower + 1)
}

/// Splits [`TOTAL_MASS`] over the nodes: the two front stations carry
/// [`ENGINE_MASS_FACTOR`] times the rest.
///
/// Masses are rounded to [`DECIMALS`] decimals and the last node absorbs the
/// residual so the whole vector sums to exactly [`TOTAL_MASS`] in `f64`.
fn node_masses() -> Vec<f64> {
    let weights: Vec<f64> = (0..node_count())
        .map(|index| {
            if is_engine_station(index) {
                ENGINE_MASS_FACTOR
            } else {
                1.0
            }
        })
        .collect();
    let total_weight: f64 = weights.iter().sum();
    let mut masses: Vec<f64> = weights
        .iter()
        .map(|weight| rounded(TOTAL_MASS / total_weight * weight))
        .collect();
    let Some(last) = masses.len().checked_sub(1) else {
        return masses;
    };
    let head: f64 = masses[..last].iter().sum();
    masses[last] = TOTAL_MASS - head;
    masses
}

/// Whether the node at `index` sits on one of the two front stations.
fn is_engine_station(index: usize) -> bool {
    station_of(index) >= STATIONS_X.len() - 2
}

/// Number of lattice nodes.
fn node_count() -> usize {
    STATIONS_X.len() * LAYERS_Y.len() * COLUMNS_Z.len()
}

/// Station index of a flat node index.
fn station_of(index: usize) -> usize {
    index / (LAYERS_Y.len() * COLUMNS_Z.len())
}

/// Layer index of a flat node index.
fn layer_of(index: usize) -> usize {
    (index / COLUMNS_Z.len()) % LAYERS_Y.len()
}

/// Column index of a flat node index.
fn column_of(index: usize) -> usize {
    index % COLUMNS_Z.len()
}

/// Every edge, face diagonal and space diagonal of every lattice cell, in cell
/// order and then in corner-pair order, each node pair kept once.
fn lattice_beams() -> Vec<BeamDef> {
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    let mut beams = Vec::new();

    for station in 0..(STATIONS_X.len() - 1) {
        for layer in 0..(LAYERS_Y.len() - 1) {
            for column in 0..(COLUMNS_Z.len() - 1) {
                for a in 0..8_usize {
                    for b in (a + 1)..8_usize {
                        let first = corner_index(station, layer, column, a);
                        let second = corner_index(station, layer, column, b);
                        let pair = if first < second {
                            (first, second)
                        } else {
                            (second, first)
                        };
                        if !seen.insert(pair) {
                            continue;
                        }
                        let beam_type = if (a ^ b).count_ones() == 1 {
                            FRAME_ID
                        } else {
                            BRACE_ID
                        };
                        beams.push(BeamDef {
                            a: name_of(pair.0),
                            b: name_of(pair.1),
                            beam_type: beam_type.to_owned(),
                        });
                    }
                }
            }
        }
    }

    beams
}

/// Flat node index of corner `bits` of the cell at `(station, layer, column)`.
///
/// Bit 0 steps one station forward, bit 1 one layer up and bit 2 one column
/// right.
fn corner_index(station: usize, layer: usize, column: usize, bits: usize) -> usize {
    let s = station + (bits & 1);
    let l = layer + ((bits >> 1) & 1);
    let c = column + ((bits >> 2) & 1);
    (s * LAYERS_Y.len() + l) * COLUMNS_Z.len() + c
}

/// Node name for a flat node index.
fn name_of(index: usize) -> String {
    node_name(station_of(index), layer_of(index), column_of(index))
}

/// Rounds to [`DECIMALS`] decimals so the generated file is byte stable.
fn rounded(value: f64) -> f64 {
    let factor = 10.0_f64.powi(DECIMALS);
    (value * factor).round() / factor
}
