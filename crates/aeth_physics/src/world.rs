//! The simulation world: nodes, beams, gravity and the ground plane.

use glam::DVec3;

use crate::beam::{Beam, BeamError};
use crate::node::Node;
use crate::{DT, PLASTIC_FLOW_RATE_PER_S};

/// Beams shorter than this (metres) are skipped by the solver instead of being
/// normalized, which keeps every division finite.
const MIN_BEAM_LEN: f64 = 1e-9;

/// Largest number of substeps a single [`World::step`] call will run (500 s of
/// simulation); larger requests are ignored rather than hanging the caller.
const MAX_SUBSTEPS: usize = 1_000_000;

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

    /// Advances the world by exactly one fixed step of [`DT`] seconds.
    pub fn step_fixed(&mut self) {
        self.substep(DT);
    }

    /// Advances the world by `dt` seconds using equal substeps no longer than
    /// [`DT`].
    ///
    /// A `dt` that is zero, negative, not finite or longer than 500 s of
    /// simulation leaves the world unchanged.
    pub fn step(&mut self, dt: f64) {
        if !dt.is_finite() || dt <= 0.0 {
            return;
        }
        // `dt` is finite and positive, so this is finite and at least one.
        let requested = (dt / DT).ceil();
        if requested > MAX_SUBSTEPS as f64 {
            return;
        }
        let count = requested as usize;
        let h = dt / count as f64;
        for _ in 0..count {
            self.substep(h);
        }
    }

    /// One simulation substep of `h` seconds. Every solver term uses `h`; the
    /// [`DT`] constant is only used by [`World::step_fixed`] and [`World::step`].
    fn substep(&mut self, h: f64) {
        self.clear_forces();
        self.apply_gravity();
        apply_beam_forces(&mut self.nodes, &mut self.beams, h);
        self.integrate(h);
        self.time += h;
    }

    fn clear_forces(&mut self) {
        for node in &mut self.nodes {
            node.force = DVec3::ZERO;
        }
    }

    fn apply_gravity(&mut self) {
        let gravity = self.gravity;
        for node in &mut self.nodes {
            if !node.fixed {
                node.force += gravity * node.mass;
            }
        }
    }

    /// Semi-implicit Euler: `v += F/m*h`, then `x += v*h`.
    fn integrate(&mut self, h: f64) {
        for node in &mut self.nodes {
            if node.fixed {
                node.vel = DVec3::ZERO;
                node.force = DVec3::ZERO;
                continue;
            }
            node.vel += node.force / node.mass * h;
            node.pos += node.vel * h;
        }
    }
}

/// Spring, damping, plastic-flow and breaking pass over every unbroken beam.
///
/// A beam that breaks during this pass still applies its force for this step;
/// it stops acting from the next substep onwards.
fn apply_beam_forces(nodes: &mut [Node], beams: &mut [Beam], h: f64) {
    for beam in beams.iter_mut() {
        if beam.broken {
            continue;
        }
        let (a, b) = (beam.a, beam.b);
        if a >= nodes.len() || b >= nodes.len() {
            continue;
        }

        let pa = nodes[a].pos;
        let pb = nodes[b].pos;
        let va = nodes[a].vel;
        let vb = nodes[b].vel;

        let delta = pb - pa;
        let len = delta.length();
        if !len.is_finite() || len < MIN_BEAM_LEN {
            continue;
        }
        let axis = delta.normalize_or_zero();
        if axis == DVec3::ZERO {
            continue;
        }

        let strain = (len - beam.rest_len) / beam.rest_len;
        let axial_speed = (vb - va).dot(axis);
        let spring = -beam.stiffness * (len - beam.rest_len);
        let damping = -beam.damping * axial_speed;
        let force = axis * (spring + damping);

        nodes[a].force -= force;
        nodes[b].force += force;

        let abs_strain = strain.abs();
        if beam.yield_strain.is_finite() && abs_strain > beam.yield_strain {
            let excess = abs_strain - beam.yield_strain;
            let fraction = (excess * PLASTIC_FLOW_RATE_PER_S * h).min(0.5);
            beam.rest_len += (len - beam.rest_len) * fraction;
        }
        if abs_strain > beam.break_strain {
            beam.broken = true;
        }
    }
}
