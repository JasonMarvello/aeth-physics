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
    /// Wheels bolted to the chassis, in the order they are built. Optional, so
    /// a chassis-only document stays valid.
    #[serde(default)]
    pub wheels: Vec<WheelDef>,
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

/// One wheel: a tyre ring around a hub, hung from a chassis mount node, with a
/// steering arm and a tie rod.
///
/// The beams a wheel needs are looked up by node pair, so they must be present
/// in [`VehicleDef::beams`]: `mount`-`hub` (suspension), `hub`-`knuckle`
/// (steering arm), `knuckle`-`steer_link` (tie rod), each pair of neighbours in
/// `ring` including the wrap from the last node back to the first, and
/// `hub`-ring for every ring node (spokes).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WheelDef {
    /// Unique wheel name, for example `"front_left"`.
    pub name: String,
    /// Node at the centre of the wheel.
    pub hub: String,
    /// Chassis node the suspension spring hangs from.
    pub mount: String,
    /// Node at the end of the steering arm, offset from the hub.
    pub knuckle: String,
    /// Chassis node the tie rod pulls the knuckle towards.
    pub steer_link: String,
    /// Tyre radius in metres: the distance from the hub to each ring node.
    pub radius: f64,
    /// Whether the steering system may change this wheel's tie rod rest length.
    #[serde(default)]
    pub steerable: bool,
    /// Ring node names in angular order; the ring closes from the last node
    /// back to the first.
    pub ring: Vec<String>,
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

        self.validate_wheels(&indices, &seen)?;
        Ok(())
    }

    /// Checks every wheel against the node and beam tables.
    ///
    /// # Errors
    ///
    /// Returns [`VehicleError::DuplicateWheelName`] for a repeated wheel name,
    /// [`VehicleError::InvalidWheelRadius`] for a radius that is not finite and
    /// positive, [`VehicleError::UnknownWheelNode`] for a name that does not
    /// exist, [`VehicleError::InvalidWheelRing`] when a wheel reuses a node or
    /// its ring is too short, and [`VehicleError::MissingWheelBeam`] when one of
    /// the beams the wheel needs is absent.
    fn validate_wheels(
        &self,
        indices: &HashMap<&str, usize>,
        pairs: &HashSet<(usize, usize)>,
    ) -> Result<(), VehicleError> {
        let mut names: HashSet<&str> = HashSet::with_capacity(self.wheels.len());
        for wheel in &self.wheels {
            if !names.insert(wheel.name.as_str()) {
                return Err(VehicleError::DuplicateWheelName(wheel.name.clone()));
            }
            if !wheel.radius.is_finite() || wheel.radius <= 0.0 {
                return Err(VehicleError::InvalidWheelRadius {
                    wheel: wheel.name.clone(),
                    value: wheel.radius,
                });
            }

            let Some(&hub) = indices.get(wheel.hub.as_str()) else {
                return Err(VehicleError::UnknownWheelNode {
                    wheel: wheel.name.clone(),
                    name: wheel.hub.clone(),
                });
            };
            let Some(&mount) = indices.get(wheel.mount.as_str()) else {
                return Err(VehicleError::UnknownWheelNode {
                    wheel: wheel.name.clone(),
                    name: wheel.mount.clone(),
                });
            };
            let Some(&knuckle) = indices.get(wheel.knuckle.as_str()) else {
                return Err(VehicleError::UnknownWheelNode {
                    wheel: wheel.name.clone(),
                    name: wheel.knuckle.clone(),
                });
            };
            let Some(&link) = indices.get(wheel.steer_link.as_str()) else {
                return Err(VehicleError::UnknownWheelNode {
                    wheel: wheel.name.clone(),
                    name: wheel.steer_link.clone(),
                });
            };

            let mut members: HashSet<usize> = HashSet::with_capacity(wheel.ring.len() + 4);
            for index in [hub, mount, knuckle, link] {
                if !members.insert(index) {
                    return Err(VehicleError::InvalidWheelRing {
                        wheel: wheel.name.clone(),
                        reason:
                            "the hub, mount, knuckle and steer link must be four different nodes",
                    });
                }
            }

            if wheel.ring.len() < 3 {
                return Err(VehicleError::InvalidWheelRing {
                    wheel: wheel.name.clone(),
                    reason: "a tyre ring needs at least three nodes",
                });
            }
            let mut ring: Vec<(usize, &str)> = Vec::with_capacity(wheel.ring.len());
            for name in &wheel.ring {
                let Some(&index) = indices.get(name.as_str()) else {
                    return Err(VehicleError::UnknownWheelNode {
                        wheel: wheel.name.clone(),
                        name: name.clone(),
                    });
                };
                if !members.insert(index) {
                    return Err(VehicleError::InvalidWheelRing {
                        wheel: wheel.name.clone(),
                        reason: "ring nodes must be unique and separate from the hub and linkage",
                    });
                }
                ring.push((index, name.as_str()));
            }

            require_wheel_beam(pairs, wheel, mount, hub, &wheel.mount, &wheel.hub)?;
            require_wheel_beam(pairs, wheel, hub, knuckle, &wheel.hub, &wheel.knuckle)?;
            require_wheel_beam(
                pairs,
                wheel,
                knuckle,
                link,
                &wheel.knuckle,
                &wheel.steer_link,
            )?;
            for (position, (index, name)) in ring.iter().enumerate() {
                let (next_index, next_name) = ring[(position + 1) % ring.len()];
                require_wheel_beam(pairs, wheel, *index, next_index, name, next_name)?;
                require_wheel_beam(pairs, wheel, hub, *index, &wheel.hub, name)?;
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

/// Rejects a wheel whose required beam between `a` and `b` is missing.
fn require_wheel_beam(
    pairs: &HashSet<(usize, usize)>,
    wheel: &WheelDef,
    a: usize,
    b: usize,
    a_name: &str,
    b_name: &str,
) -> Result<(), VehicleError> {
    let key = if a < b { (a, b) } else { (b, a) };
    if pairs.contains(&key) {
        return Ok(());
    }
    Err(VehicleError::MissingWheelBeam {
        wheel: wheel.name.clone(),
        a: a_name.to_owned(),
        b: b_name.to_owned(),
    })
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
