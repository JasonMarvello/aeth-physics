//! A built vehicle: a physics world plus the node names that address it.

use std::collections::HashMap;

use aeth_physics::{DVec3, Node, World};

use crate::error::VehicleError;
use crate::format::VehicleDef;
use crate::wheel::{self, Wheel};

/// A vehicle that is ready to simulate.
#[derive(Clone, Debug)]
pub struct Vehicle {
    /// Physics world built from the definition.
    pub world: World,
    /// Node names in the same order as `world.nodes`.
    pub node_names: Vec<String>,
    /// Name of the definition that produced this vehicle.
    pub name: String,
    /// Document version of the definition.
    pub version: u32,
    /// Wheels resolved against `world`, in document order.
    pub wheels: Vec<Wheel>,
}

impl VehicleDef {
    /// Builds a world from this definition, translated so the definition's
    /// origin lands at `origin`.
    ///
    /// Nodes and beams are added in document order, so two builds of the same
    /// definition are bit-identical. Only translation is applied: vehicle-local
    /// axes map straight onto world axes.
    ///
    /// # Errors
    ///
    /// Returns any [`VehicleDef::validate`] error, [`VehicleError::InvalidPosition`]
    /// when `origin` is not finite, [`VehicleError::InvalidMass`] if a node is
    /// rejected by the physics crate, and [`VehicleError::Physics`] if a beam is
    /// rejected there.
    pub fn build(&self, origin: DVec3) -> Result<Vehicle, VehicleError> {
        self.validate()?;

        let mut world = World::new();
        let mut indices: HashMap<&str, usize> = HashMap::with_capacity(self.nodes.len());

        for (index, node) in self.nodes.iter().enumerate() {
            let pos = node.position() + origin;
            if !pos.is_finite() {
                return Err(VehicleError::InvalidPosition {
                    node: node.name.clone(),
                });
            }
            let Some(built) = Node::at(pos, node.mass) else {
                return Err(VehicleError::InvalidMass {
                    node: node.name.clone(),
                    value: node.mass,
                });
            };
            world.add_node(built.with_friction(node.friction).with_radius(node.radius));
            indices.insert(node.name.as_str(), index);
        }

        let mut beam_pairs: HashMap<(usize, usize), usize> =
            HashMap::with_capacity(self.beams.len());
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
            let Some(beam_type) = self.beam_types.get(beam.beam_type.as_str()) else {
                return Err(VehicleError::UnknownBeamType {
                    beam: beam_index,
                    id: beam.beam_type.clone(),
                });
            };
            let slot = world.connect(
                a,
                b,
                beam_type.stiffness,
                beam_type.damping,
                beam_type.yield_strain_or_infinite(),
                beam_type.break_strain_or_infinite(),
            )?;
            let key = if a < b { (a, b) } else { (b, a) };
            beam_pairs.insert(key, slot);
        }

        let wheels = wheel::resolve(self, &world, &indices, &beam_pairs)?;

        Ok(Vehicle {
            world,
            node_names: self.nodes.iter().map(|node| node.name.clone()).collect(),
            name: self.name.clone(),
            version: self.version,
            wheels,
        })
    }
}
