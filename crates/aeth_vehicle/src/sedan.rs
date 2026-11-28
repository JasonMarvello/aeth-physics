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
use crate::format::{BeamDef, BeamTypeDef, NodeDef, VehicleDef, VERSION};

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

    VehicleDef {
        name: "sedan".to_owned(),
        version: VERSION,
        beam_types,
        nodes,
        beams: lattice_beams(),
        wheels: Vec::new(),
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
