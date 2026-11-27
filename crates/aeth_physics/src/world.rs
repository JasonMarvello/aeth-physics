//! The simulation world: nodes, beams, gravity and the ground plane.

use glam::DVec3;

use crate::beam::{Beam, BeamError};
use crate::node::Node;

/// A soft-body world: nodes connected by spring beams, simulated above a ground
/// plane at `y = ground_y`.
#[derive(Clone, Debug)]
pub struct World {
    /// Nodes, addressed by their index in this vector.
    pub nodes: Vec<Node>,
    /// Beams, addressed by their index in this vector.
    pub beams: Vec<Beam>,
    /// Uniform acceleration applied to every non-fixed node, in m/s^2.
    pub gravity: DVec3,
    /// Simulated time in seconds.
    pub time: f64,
    /// Height of the ground plane along the Y axis, in metres.
    pub ground_y: f64,
}

impl Default for World {
    fn default() -> Self {
        Self::new()
    }
}

impl World {
    /// Creates an empty world with Earth gravity `(0, -9.81, 0)` and the ground
    /// at `y = 0`.
    #[must_use]
    pub fn new() -> Self {
        Self {
            nodes: Vec::new(),
            beams: Vec::new(),
            gravity: DVec3::new(0.0, -9.81, 0.0),
            time: 0.0,
            ground_y: 0.0,
        }
    }

    /// Adds a node and returns its index.
    pub fn add_node(&mut self, node: Node) -> usize {
        self.nodes.push(node);
        self.nodes.len() - 1
    }

    /// Adds a beam after validating it against this world.
    ///
    /// # Errors
    ///
    /// Returns [`BeamError`] if either index is missing, if both indices are
    /// equal, or if `rest_len`, `stiffness`, `damping`, `yield_strain` or
    /// `break_strain` is out of range.
    pub fn add_beam(&mut self, beam: Beam) -> Result<usize, BeamError> {
        beam.validate(self.nodes.len())?;
        self.beams.push(beam);
        Ok(self.beams.len() - 1)
    }

    /// Connects two existing nodes with a beam whose rest length is their
    /// current distance.
    ///
    /// # Errors
    ///
    /// Returns [`BeamError`] for an out-of-range index, coincident nodes (zero
    /// rest length, which keeps the solver free of division by zero), or an out
    /// of range spring parameter.
    pub fn connect(
        &mut self,
        a: usize,
        b: usize,
        stiffness: f64,
        damping: f64,
        yield_strain: f64,
        break_strain: f64,
    ) -> Result<usize, BeamError> {
        let node_count = self.nodes.len();
        let (Some(na), Some(nb)) = (self.nodes.get(a), self.nodes.get(b)) else {
            let index = if a >= node_count { a } else { b };
            return Err(BeamError::IndexOutOfRange { index, node_count });
        };
        let rest_len = (nb.pos - na.pos).length();
        let beam = Beam::new(
            a,
            b,
            rest_len,
            stiffness,
            damping,
            yield_strain,
            break_strain,
        )?;
        self.add_beam(beam)
    }

    /// Number of nodes in the world.
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Number of beams in the world, broken ones included.
    #[must_use]
    pub fn beam_count(&self) -> usize {
        self.beams.len()
    }
}
