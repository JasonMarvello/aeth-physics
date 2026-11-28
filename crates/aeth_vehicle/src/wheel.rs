//! Wheels: a tyre ring around a hub, its suspension and its steering linkage.
//!
//! A wheel is described in the document as node names; building the vehicle
//! turns those names into node and beam indices, and the methods here read the
//! wheel's geometry back out of a [`World`].
//!
//! # Steering
//!
//! The wheel hangs from one suspension beam and is yawed by one tie rod: a
//! beam from a chassis node to a knuckle that sits horizontally offset from the
//! hub. Rotating the knuckle about the vertical axis through the hub changes the
//! tie rod's length, so writing a different rest length is a steering command.
//! [`Wheel::tie_rod_length`] computes the length that places the wheel at a
//! given angle, and [`Vehicle::apply_steering`] writes it.

use std::collections::HashMap;

use aeth_physics::{DVec3, World};

use crate::error::VehicleError;
use crate::format::{VehicleDef, WheelDef};
use crate::vehicle::Vehicle;

/// Largest steering angle, in radians: 20 degrees.
pub const MAX_STEER_ANGLE: f64 = 20.0 * std::f64::consts::PI / 180.0;

/// Rate the steering angle moves towards its target, in radians per second:
/// 40 degrees per second, so full lock takes half a second.
pub const STEER_RATE_PER_S: f64 = 40.0 * std::f64::consts::PI / 180.0;

/// A wheel resolved against a built world.
#[derive(Clone, Debug)]
pub struct Wheel {
    /// Name of the wheel in the document.
    pub name: String,
    /// Index of the hub node.
    pub hub: usize,
    /// Index of the chassis node the suspension hangs from.
    pub mount: usize,
    /// Index of the steering-arm node.
    pub knuckle: usize,
    /// Index of the chassis node the tie rod anchors to.
    pub steer_link: usize,
    /// Tyre radius in metres.
    pub radius: f64,
    /// Ring node indices in angular order.
    pub ring: Vec<usize>,
    /// Circumferential ring beams, in ring order.
    pub ring_beams: Vec<usize>,
    /// Spoke beams from the hub to each ring node, in ring order.
    pub spoke_beams: Vec<usize>,
    /// Suspension beam from the mount to the hub.
    pub suspension_beam: usize,
    /// Steering-arm beam from the hub to the knuckle.
    pub arm_beam: usize,
    /// Tie rod from the knuckle to the steer link.
    pub tie_rod_beam: usize,
    /// Whether steering may change this wheel's tie rod.
    pub steerable: bool,
    /// Unit direction from the hub to the knuckle in the world `xz` plane at
    /// build time.
    pub arm_dir: DVec3,
    /// Horizontal distance from the hub to the knuckle at build time, in
    /// metres.
    pub arm_len: f64,
}

impl Wheel {
    /// Signed yaw of the steering arm relative to its build direction, in
    /// radians: positive is a left turn.
    ///
    /// Returns `None` when the hub or knuckle node is missing or the arm has
    /// collapsed onto the vertical axis.
    #[must_use]
    pub fn steer_angle(&self, world: &World) -> Option<f64> {
        let hub = world.nodes.get(self.hub)?.pos;
        let knuckle = world.nodes.get(self.knuckle)?.pos;
        let arm = knuckle - hub;
        let flat = DVec3::new(arm.x, 0.0, arm.z);
        let len = flat.length();
        if !len.is_finite() || len <= 1.0e-9 {
            return None;
        }
        let dir = flat / len;
        let cross = self.arm_dir.cross(dir).y;
        let dot = self.arm_dir.dot(dir);
        Some(cross.atan2(dot))
    }

    /// Tie rod rest length that places this wheel at `angle` radians.
    ///
    /// The knuckle is rotated about the vertical axis through the hub by
    /// `angle`, starting from the arm direction the world was built with, and
    /// the length is measured from the steer link's current position to that
    /// target. Returns `None` for a non-finite angle, a missing node, or a
    /// length that is not positive and finite.
    #[must_use]
    pub fn tie_rod_length(&self, world: &World, angle: f64) -> Option<f64> {
        if !angle.is_finite() {
            return None;
        }
        let hub = world.nodes.get(self.hub)?.pos;
        let link = world.nodes.get(self.steer_link)?.pos;
        let (sin, cos) = angle.sin_cos();
        let direction = DVec3::new(
            self.arm_dir.x * cos + self.arm_dir.z * sin,
            0.0,
            -self.arm_dir.x * sin + self.arm_dir.z * cos,
        );
        let target = hub + direction * self.arm_len;
        let length = (link - target).length();
        if length.is_finite() && length > 0.0 {
            Some(length)
        } else {
            None
        }
    }
}

impl Vehicle {
    /// Index of the node with this document name, or `None`.
    #[must_use]
    pub fn node_index(&self, name: &str) -> Option<usize> {
        self.node_names
            .iter()
            .position(|candidate| candidate == name)
    }

    /// The wheel with this document name, or `None`.
    #[must_use]
    pub fn wheel(&self, name: &str) -> Option<&Wheel> {
        self.wheels.iter().find(|wheel| wheel.name == name)
    }

    /// Writes the tie rod rest length that places every steerable wheel at
    /// `angle` radians.
    ///
    /// Rear links are never touched, so a car whose wheels all share the same
    /// linkage keeps its rear toe exactly. Returns `false` if a wheel had no
    /// usable geometry or the world rejected a rest length.
    pub fn apply_steering(&self, world: &mut World, angle: f64) -> bool {
        apply_steering(&self.wheels, world, angle)
    }
}

/// Writes the tie rod rest length that places every steerable wheel of `wheels`
/// at `angle` radians.
///
/// Wheels that are not steerable keep their rest length untouched. Returns
/// `false` if a wheel had no usable geometry or the world rejected a rest
/// length.
pub fn apply_steering(wheels: &[Wheel], world: &mut World, angle: f64) -> bool {
    let mut ok = true;
    for wheel in wheels.iter().filter(|wheel| wheel.steerable) {
        match wheel.tie_rod_length(world, angle) {
            Some(length) => ok &= world.set_beam_rest_len(wheel.tie_rod_beam, length),
            None => ok = false,
        }
    }
    ok
}

/// A steering command that ramps towards a target angle.
///
/// The angle moves at most [`STEER_RATE_PER_S`] radians per second and never
/// leaves `[-MAX_STEER_ANGLE, MAX_STEER_ANGLE]`, so a step change in input
/// cannot kick the linkage.
#[derive(Clone, Copy, Debug, Default)]
pub struct Steering {
    angle: f64,
}

impl Steering {
    /// Starts centred, at zero steer angle.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Current commanded angle in radians, positive for a left turn.
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }

    /// Moves the angle towards `target` for one `dt` and writes the front tie
    /// rods.
    ///
    /// `target` is clamped to the steering range and a non-finite target means
    /// straight ahead. Returns `false` for a `dt` that is not finite and
    /// positive, or when a tie rod could not be written.
    pub fn update(&mut self, wheels: &[Wheel], world: &mut World, dt: f64, target: f64) -> bool {
        if !dt.is_finite() || dt <= 0.0 {
            return false;
        }
        let target = if target.is_finite() {
            target.clamp(-MAX_STEER_ANGLE, MAX_STEER_ANGLE)
        } else {
            0.0
        };
        let step = STEER_RATE_PER_S * dt;
        let delta = target - self.angle;
        self.angle = if delta.abs() <= step {
            target
        } else {
            self.angle + step * delta.signum()
        };
        apply_steering(wheels, world, self.angle)
    }
}

/// Resolves every wheel of `def` against the world built from it.
///
/// Validation has already proved that all the nodes and beams exist; this
/// returns the matching [`VehicleError`] if that ever stops being true.
pub(crate) fn resolve(
    def: &VehicleDef,
    world: &World,
    indices: &HashMap<&str, usize>,
    beam_pairs: &HashMap<(usize, usize), usize>,
) -> Result<Vec<Wheel>, VehicleError> {
    let mut wheels = Vec::with_capacity(def.wheels.len());
    for wheel in &def.wheels {
        let hub = node_index(indices, wheel, &wheel.hub)?;
        let mount = node_index(indices, wheel, &wheel.mount)?;
        let knuckle = node_index(indices, wheel, &wheel.knuckle)?;
        let steer_link = node_index(indices, wheel, &wheel.steer_link)?;

        let mut ring = Vec::with_capacity(wheel.ring.len());
        for name in &wheel.ring {
            ring.push(node_index(indices, wheel, name)?);
        }

        let suspension_beam = beam_index(beam_pairs, wheel, mount, hub, &wheel.mount, &wheel.hub)?;
        let arm_beam = beam_index(beam_pairs, wheel, hub, knuckle, &wheel.hub, &wheel.knuckle)?;
        let tie_rod_beam = beam_index(
            beam_pairs,
            wheel,
            knuckle,
            steer_link,
            &wheel.knuckle,
            &wheel.steer_link,
        )?;

        let mut ring_beams = Vec::with_capacity(ring.len());
        let mut spoke_beams = Vec::with_capacity(ring.len());
        for (position, index) in ring.iter().enumerate() {
            let next_position = (position + 1) % ring.len();
            ring_beams.push(beam_index(
                beam_pairs,
                wheel,
                *index,
                ring[next_position],
                &wheel.ring[position],
                &wheel.ring[next_position],
            )?);
            spoke_beams.push(beam_index(
                beam_pairs,
                wheel,
                hub,
                *index,
                &wheel.hub,
                &wheel.ring[position],
            )?);
        }

        let (Some(hub_node), Some(knuckle_node)) = (world.nodes.get(hub), world.nodes.get(knuckle))
        else {
            return Err(VehicleError::InvalidWheelRing {
                wheel: wheel.name.clone(),
                reason: "the hub or knuckle node is missing from the built world",
            });
        };
        let arm = knuckle_node.pos - hub_node.pos;
        let flat = DVec3::new(arm.x, 0.0, arm.z);
        let arm_len = flat.length();
        if !arm_len.is_finite() || arm_len <= 1.0e-9 {
            return Err(VehicleError::InvalidWheelRing {
                wheel: wheel.name.clone(),
                reason: "the knuckle must be offset horizontally from the hub",
            });
        }

        wheels.push(Wheel {
            name: wheel.name.clone(),
            hub,
            mount,
            knuckle,
            steer_link,
            radius: wheel.radius,
            ring,
            ring_beams,
            spoke_beams,
            suspension_beam,
            arm_beam,
            tie_rod_beam,
            steerable: wheel.steerable,
            arm_dir: flat / arm_len,
            arm_len,
        });
    }
    Ok(wheels)
}

/// Resolves one wheel node name.
fn node_index(
    indices: &HashMap<&str, usize>,
    wheel: &WheelDef,
    name: &str,
) -> Result<usize, VehicleError> {
    indices
        .get(name)
        .copied()
        .ok_or_else(|| VehicleError::UnknownWheelNode {
            wheel: wheel.name.clone(),
            name: name.to_owned(),
        })
}

/// Resolves one beam between two wheel nodes.
fn beam_index(
    beam_pairs: &HashMap<(usize, usize), usize>,
    wheel: &WheelDef,
    a: usize,
    b: usize,
    a_name: &str,
    b_name: &str,
) -> Result<usize, VehicleError> {
    let key = if a < b { (a, b) } else { (b, a) };
    beam_pairs
        .get(&key)
        .copied()
        .ok_or_else(|| VehicleError::MissingWheelBeam {
            wheel: wheel.name.clone(),
            a: a_name.to_owned(),
            b: b_name.to_owned(),
        })
}
