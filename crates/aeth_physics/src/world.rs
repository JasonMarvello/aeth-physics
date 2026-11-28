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

    /// Number of beams that have broken and no longer apply any force.
    #[must_use]
    pub fn broken_beam_count(&self) -> usize {
        self.beams.iter().filter(|beam| beam.broken).count()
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
        resolve_ground_contacts(&mut self.nodes, self.ground_y);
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
            if node.mass > 0.0 {
                node.vel += node.force / node.mass * h;
            }
            node.pos += node.vel * h;
        }
    }

    /// Largest substep length this world can integrate before explicit
    /// integration is expected to become unstable, in seconds.
    ///
    /// The bound is per node: for node `i` with incident unbroken beams,
    /// `S_k = 2 * sum(stiffness) / mass` and `S_c = 2 * sum(damping) / mass`,
    /// and its limit is `min(2 / sqrt(S_k), 2 / S_c)`. The result is the minimum
    /// over non-fixed nodes, or `f64::INFINITY` when no unbroken beam exists.
    #[must_use]
    pub fn max_stable_dt(&self) -> f64 {
        let mut sum_k = vec![0.0; self.nodes.len()];
        let mut sum_c = vec![0.0; self.nodes.len()];
        let mut has_beam = false;
        for beam in &self.beams {
            if beam.broken || beam.a >= self.nodes.len() || beam.b >= self.nodes.len() {
                continue;
            }
            sum_k[beam.a] += beam.stiffness;
            sum_k[beam.b] += beam.stiffness;
            sum_c[beam.a] += beam.damping;
            sum_c[beam.b] += beam.damping;
            has_beam = true;
        }
        if !has_beam {
            return f64::INFINITY;
        }

        let mut limit = f64::INFINITY;
        for (index, node) in self.nodes.iter().enumerate() {
            let usable_mass = node.mass.is_finite() && node.mass > 0.0;
            if node.fixed || !usable_mass {
                continue;
            }
            let s_k = 2.0 * sum_k[index] / node.mass;
            let s_c = 2.0 * sum_c[index] / node.mass;
            if s_k > 0.0 {
                limit = limit.min(2.0 / s_k.sqrt());
            }
            if s_c > 0.0 {
                limit = limit.min(2.0 / s_c);
            }
        }
        limit
    }

    /// Whether `dt` is short enough for this world, according to
    /// [`World::max_stable_dt`].
    #[must_use]
    pub fn timestep_is_stable(&self, dt: f64) -> bool {
        dt.is_finite() && dt > 0.0 && dt <= self.max_stable_dt()
    }

    /// Total kinetic energy of all nodes, in joules.
    #[must_use]
    pub fn kinetic_energy(&self) -> f64 {
        self.nodes.iter().map(Node::kinetic_energy).sum()
    }

    /// Gravitational potential energy, in joules, measured from the origin:
    /// `-sum(m * g . pos)`, which is `sum(m * 9.81 * y)` for Earth gravity.
    #[must_use]
    pub fn potential_energy(&self) -> f64 {
        self.nodes
            .iter()
            .map(|node| -node.mass * self.gravity.dot(node.pos))
            .sum()
    }

    /// Elastic energy stored in unbroken beams, in joules.
    #[must_use]
    pub fn spring_energy(&self) -> f64 {
        let mut total = 0.0;
        for beam in &self.beams {
            if beam.broken {
                continue;
            }
            let (Some(a), Some(b)) = (self.nodes.get(beam.a), self.nodes.get(beam.b)) else {
                continue;
            };
            let stretch = (b.pos - a.pos).length() - beam.rest_len;
            total += 0.5 * beam.stiffness * stretch * stretch;
        }
        total
    }

    /// Sum of kinetic, gravitational potential and spring energy, in joules.
    ///
    /// Plastic flow and contact impulses remove energy, so the total can only
    /// decrease for an undamped, non-plastic world.
    #[must_use]
    pub fn total_energy(&self) -> f64 {
        self.kinetic_energy() + self.potential_energy() + self.spring_energy()
    }

    /// Whether any node holds a non-finite (NaN or infinite) position, velocity
    /// or force.
    #[must_use]
    pub fn has_nan(&self) -> bool {
        self.nodes
            .iter()
            .any(|node| !node.pos.is_finite() || !node.vel.is_finite() || !node.force.is_finite())
    }

    /// Fastest node speed, in metres per second (0 for an empty world).
    #[must_use]
    pub fn max_node_speed(&self) -> f64 {
        self.nodes
            .iter()
            .map(|node| node.vel.length())
            .fold(0.0, f64::max)
    }

    /// Lowest node position along Y, in metres (`f64::INFINITY` when empty).
    #[must_use]
    pub fn lowest_node_y(&self) -> f64 {
        self.nodes
            .iter()
            .map(|node| node.pos.y)
            .fold(f64::INFINITY, f64::min)
    }

    /// Velocity of the node at `index`, or `None` if the index is out of range.
    #[must_use]
    pub fn node_velocity(&self, index: usize) -> Option<DVec3> {
        self.nodes.get(index).map(|node| node.vel)
    }

    /// Sets the velocity of the node at `index`.
    ///
    /// Returns `false` and leaves the world unchanged when `index` is out of
    /// range or `vel` is not finite. A fixed node accepts the value but zeroes
    /// it on the next step.
    pub fn set_node_velocity(&mut self, index: usize, vel: DVec3) -> bool {
        if !vel.is_finite() {
            return false;
        }
        let Some(node) = self.nodes.get_mut(index) else {
            return false;
        };
        node.vel = vel;
        true
    }

    /// Sets the rest length of the beam at `index`.
    ///
    /// Returns `false` and leaves the beam unchanged when `index` is out of
    /// range or `rest_len` is not finite and positive, which is the invariant
    /// [`Beam`] enforces. A broken beam is still updated but never applies
    /// force, and a beam never leaves the broken state.
    pub fn set_beam_rest_len(&mut self, index: usize, rest_len: f64) -> bool {
        if !rest_len.is_finite() || rest_len <= 0.0 {
            return false;
        }
        let Some(beam) = self.beams.get_mut(index) else {
            return false;
        };
        beam.rest_len = rest_len;
        true
    }

    /// Current length of the beam at `index`, or `None` if it or its nodes are
    /// missing.
    #[must_use]
    pub fn beam_length(&self, index: usize) -> Option<f64> {
        let beam = self.beams.get(index)?;
        let a = self.nodes.get(beam.a)?;
        let b = self.nodes.get(beam.b)?;
        Some((b.pos - a.pos).length())
    }

    /// Largest absolute axial strain over unbroken beams (0 when there are
    /// none).
    #[must_use]
    pub fn max_strain(&self) -> f64 {
        let mut worst: f64 = 0.0;
        for (index, beam) in self.beams.iter().enumerate() {
            if beam.broken {
                continue;
            }
            if let Some(len) = self.beam_length(index) {
                worst = worst.max(beam.strain(len).abs());
            }
        }
        worst
    }
}

/// Projects every node out of the ground plane and applies a normal plus
/// Coulomb friction impulse to nodes that were moving into it.
///
/// Projection is positional, so a node can never end a substep below the ground
/// regardless of its speed, which is what keeps fast nodes from tunnelling.
fn resolve_ground_contacts(nodes: &mut [Node], ground_y: f64) {
    for node in nodes.iter_mut() {
        let usable_mass = node.mass.is_finite() && node.mass > 0.0;
        if node.fixed || !node.pos.is_finite() || !usable_mass {
            continue;
        }
        let floor = ground_y + node.radius;
        if node.pos.y >= floor {
            continue;
        }
        node.pos.y = floor;

        let normal_speed = node.vel.y;
        if !normal_speed.is_finite() || normal_speed >= 0.0 {
            continue;
        }

        // Impulse that removes the closing speed; momentum-consistent, so the
        // friction budget below equals mu * |Jn|.
        let normal_impulse = -normal_speed * node.mass;
        node.vel.y = 0.0;

        let tangential_speed = node.vel.x.hypot(node.vel.z);
        if tangential_speed <= 0.0 {
            continue;
        }
        let max_dv = node.friction * normal_impulse / node.mass;
        let remaining = (tangential_speed - max_dv).max(0.0);
        let scale = remaining / tangential_speed;
        node.vel.x *= scale;
        node.vel.z *= scale;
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
