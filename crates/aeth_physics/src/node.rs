//! Simulation nodes: point masses with a contact radius and friction.

use glam::DVec3;

/// A point mass that participates in the soft-body simulation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Node {
    /// Position in world space, in metres.
    pub pos: DVec3,
    /// Linear velocity, in metres per second.
    pub vel: DVec3,
    /// Force accumulator in newtons. Cleared at the start of every substep.
    pub force: DVec3,
    /// Mass in kilograms. Always finite and greater than zero.
    pub mass: f64,
    /// When `true` the node never moves; its forces and velocity are ignored.
    pub fixed: bool,
    /// Collision radius against the ground plane, in metres.
    pub radius: f64,
    /// Coulomb friction coefficient used for ground contacts.
    pub friction: f64,
}

impl Node {
    /// Creates a node at the origin with `mass` kilograms.
    ///
    /// Returns `None` if `mass` is not finite and positive.
    pub fn new(mass: f64) -> Option<Self> {
        Self::at(DVec3::ZERO, mass)
    }

    /// Creates a node at `pos` with `mass` kilograms.
    ///
    /// Returns `None` if `mass` is not finite and positive, or if `pos` is not
    /// finite.
    pub fn at(pos: DVec3, mass: f64) -> Option<Self> {
        if !mass.is_finite() || mass <= 0.0 || !pos.is_finite() {
            return None;
        }
        Some(Self {
            pos,
            vel: DVec3::ZERO,
            force: DVec3::ZERO,
            mass,
            fixed: false,
            radius: 0.0,
            friction: 0.0,
        })
    }

    /// Returns the node with its ground collision radius set.
    ///
    /// Negative or non-finite radii are treated as zero.
    #[must_use]
    pub fn with_radius(mut self, radius: f64) -> Self {
        self.radius = if radius.is_finite() && radius > 0.0 {
            radius
        } else {
            0.0
        };
        self
    }

    /// Returns the node with its Coulomb ground friction coefficient set.
    ///
    /// Negative or non-finite coefficients are treated as zero.
    #[must_use]
    pub fn with_friction(mut self, friction: f64) -> Self {
        self.friction = if friction.is_finite() && friction > 0.0 {
            friction
        } else {
            0.0
        };
        self
    }

    /// Returns the node with the given initial velocity; non-finite input is ignored.
    #[must_use]
    pub fn with_velocity(mut self, vel: DVec3) -> Self {
        if vel.is_finite() {
            self.vel = vel;
        }
        self
    }

    /// Returns the node marked as fixed, i.e. immovable.
    #[must_use]
    pub fn pinned(mut self) -> Self {
        self.fixed = true;
        self
    }

    /// Kinetic energy of the node in joules.
    #[must_use]
    pub fn kinetic_energy(&self) -> f64 {
        0.5 * self.mass * self.vel.length_squared()
    }
}
