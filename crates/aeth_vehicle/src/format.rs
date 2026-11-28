//! The version 1 JSON schema of a vehicle definition, plus its validation.

use std::collections::hash_map::Entry;
use std::collections::{BTreeMap, HashMap, HashSet};

use aeth_physics::DVec3;
use serde::{Deserialize, Serialize};

use crate::error::VehicleError;

/// The only document version this crate reads.
pub const VERSION: u32 = 1;

/// A complete vehicle definition: beam types, nodes and the beams between them.
///
/// Node and beam order is the order the world is built in, so it is part of the
/// format's meaning.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleDef {
    /// Human readable name, for example `"sedan"`.
    pub name: String,
    /// Document version. Must be exactly [`VERSION`].
    pub version: u32,
    /// Beam types by id, referenced by [`BeamDef::beam_type`].
    pub beam_types: BTreeMap<String, BeamTypeDef>,
    /// Nodes in the order they are added to the world.
    pub nodes: Vec<NodeDef>,
    /// Beams in the order they are added to the world.
    pub beams: Vec<BeamDef>,
}

/// Spring parameters shared by every beam of one type.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BeamTypeDef {
    /// Axial stiffness in newtons per metre.
    pub stiffness: f64,
    /// Axial damping in newton-seconds per metre.
    pub damping: f64,
    /// Absolute axial strain at which the beam starts to yield, `null` for
    /// never.
    pub yield_strain: Option<f64>,
    /// Absolute axial strain at which the beam breaks, `null` for never.
    pub break_strain: Option<f64>,
}

impl BeamTypeDef {
    /// Yield strain handed to the solver, with `null` mapped to infinity.
    #[must_use]
    pub fn yield_strain_or_infinite(&self) -> f64 {
        self.yield_strain.unwrap_or(f64::INFINITY)
    }

    /// Break strain handed to the solver, with `null` mapped to infinity.
    #[must_use]
    pub fn break_strain_or_infinite(&self) -> f64 {
        self.break_strain.unwrap_or(f64::INFINITY)
    }
}

/// One point mass of a vehicle.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NodeDef {
    /// Unique name of the node inside the document.
    pub name: String,
    /// Vehicle-local position in metres: `[x, y, z]`.
    pub pos: [f64; 3],
    /// Mass in kilograms. Finite and greater than zero.
    pub mass: f64,
    /// Coulomb ground friction coefficient. Non-negative.
    pub friction: f64,
    /// Ground contact radius in metres. Non-negative.
    pub radius: f64,
}

impl NodeDef {
    /// Vehicle-local position as a physics vector.
    #[must_use]
    pub fn position(&self) -> DVec3 {
        DVec3::new(self.pos[0], self.pos[1], self.pos[2])
    }
}

/// One spring beam between two named nodes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BeamDef {
    /// Name of the first node.
    pub a: String,
    /// Name of the second node.
    pub b: String,
    /// Id of the beam type this beam uses.
    #[serde(rename = "type")]
    pub beam_type: String,
}

impl VehicleDef {
    /// Parses and validates a version 1 vehicle document.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::Json`] when the text is not JSON or does not
    /// match the schema, [`VehicleError::UnsupportedVersion`] for any version
    /// other than [`VERSION`], and the validation errors listed on
    /// [`VehicleDef::validate`].
    pub fn from_json_str(json: &str) -> Result<Self, VehicleError> {
        let def: Self = serde_json::from_str(json)?;
        def.validate()?;
        Ok(def)
    }

    /// Serialises the definition as pretty JSON followed by one newline, so the
    /// generated file is byte stable.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::Json`] when a number cannot be written.
    pub fn to_json_string(&self) -> Result<String, VehicleError> {
        let mut text = serde_json::to_string_pretty(self)?;
        text.push('\n');
        Ok(text)
    }

    /// Checks the whole document.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::UnsupportedVersion`] for a version other than
    /// [`VERSION`], [`VehicleError::NoNodes`] for an empty node list,
    /// [`VehicleError::DuplicateNodeName`] for repeated names, and the per-node
    /// errors `InvalidMass`, `InvalidPosition`, `InvalidFriction` and
    /// `InvalidRadius`. Beam problems are `UnknownNode`, `UnknownBeamType`,
    /// `SelfLoop`, `DuplicateBeam` and `ZeroLengthBeam`; beam type values are
    /// checked by `InvalidBeamType`.
    pub fn validate(&self) -> Result<(), VehicleError> {
        if self.version != VERSION {
            return Err(VehicleError::UnsupportedVersion {
                found: self.version,
                supported: VERSION,
            });
        }
        if self.nodes.is_empty() {
            return Err(VehicleError::NoNodes);
        }

        // Lookups only: iteration over nodes always follows the vector.
        let mut indices: HashMap<&str, usize> = HashMap::with_capacity(self.nodes.len());
        for (index, node) in self.nodes.iter().enumerate() {
            match indices.entry(node.name.as_str()) {
                Entry::Occupied(_) => {
                    return Err(VehicleError::DuplicateNodeName(node.name.clone()));
                }
                Entry::Vacant(slot) => {
                    slot.insert(index);
                }
            }
            if !node.pos.iter().all(|value| value.is_finite()) {
                return Err(VehicleError::InvalidPosition {
                    node: node.name.clone(),
                });
            }
            if !node.mass.is_finite() || node.mass <= 0.0 {
                return Err(VehicleError::InvalidMass {
                    node: node.name.clone(),
                    value: node.mass,
                });
            }
            if !node.friction.is_finite() || node.friction < 0.0 {
                return Err(VehicleError::InvalidFriction {
                    node: node.name.clone(),
                    value: node.friction,
                });
            }
            if !node.radius.is_finite() || node.radius < 0.0 {
                return Err(VehicleError::InvalidRadius {
                    node: node.name.clone(),
                    value: node.radius,
                });
            }
        }

        for (id, beam_type) in &self.beam_types {
            check_beam_type(id, "stiffness", beam_type.stiffness, false)?;
            check_beam_type(id, "damping", beam_type.damping, false)?;
            if let Some(value) = beam_type.yield_strain {
                check_beam_type(id, "yield_strain", value, true)?;
            }
            if let Some(value) = beam_type.break_strain {
                check_beam_type(id, "break_strain", value, true)?;
            }
        }

        let mut seen: HashSet<(usize, usize)> = HashSet::with_capacity(self.beams.len());
        for (beam_index, beam) in self.beams.iter().enumerate() {
            let Some(&a) = indices.get(beam.a.as_str()) else {
                return Err(VehicleError::UnknownNode {
                    beam: beam_index,
                    name: beam.a.clone(),
                });
            };
            let Some(&b) = indices.get(beam.b.as_str()) else {
                return Err(VehicleError::UnknownNode {
                    beam: beam_index,
                    name: beam.b.clone(),
                });
            };
            if a == b {
                return Err(VehicleError::SelfLoop {
                    beam: beam_index,
                    node: beam.a.clone(),
                });
            }
            if !self.beam_types.contains_key(beam.beam_type.as_str()) {
                return Err(VehicleError::UnknownBeamType {
                    beam: beam_index,
                    id: beam.beam_type.clone(),
                });
            }
            let pair = if a < b { (a, b) } else { (b, a) };
            if !seen.insert(pair) {
                return Err(VehicleError::DuplicateBeam {
                    beam: beam_index,
                    a: beam.a.clone(),
                    b: beam.b.clone(),
                });
            }
            let length = (self.nodes[b].position() - self.nodes[a].position()).length();
            if length == 0.0 {
                return Err(VehicleError::ZeroLengthBeam {
                    beam: beam_index,
                    a: beam.a.clone(),
                    b: beam.b.clone(),
                });
            }
        }

        Ok(())
    }

    /// Lowest node `y` in vehicle-local coordinates, or `None` for a document
    /// without nodes.
    ///
    /// Used to place a freshly built vehicle so its lowest node clears the
    /// ground by a chosen height.
    #[must_use]
    pub fn lowest_node_y(&self) -> Option<f64> {
        self.nodes.iter().map(|node| node.pos[1]).reduce(f64::min)
    }
}

/// Rejects a beam type value that the physics crate would refuse.
///
/// `positive` selects the strain rule (positive or infinite) instead of the
/// stiffness rule (finite and non-negative).
fn check_beam_type(
    id: &str,
    field: &'static str,
    value: f64,
    positive: bool,
) -> Result<(), VehicleError> {
    let valid = if positive {
        !value.is_nan() && value > 0.0
    } else {
        value.is_finite() && value >= 0.0
    };
    if valid {
        Ok(())
    } else {
        Err(VehicleError::InvalidBeamType {
            id: id.to_owned(),
            field,
            value,
        })
    }
}
