//! Ready-made geometry used by tests and examples.

use glam::DVec3;

use crate::node::Node;
use crate::world::World;

/// Builds a cube-shaped soft body as a truss.
///
/// Eight corner nodes carry `total_mass / 8` kilograms each and are joined by
/// every edge, every face diagonal and every space diagonal of the cube
/// (12 + 12 + 4 = 28 beams). The cube has edge length `side`, its bottom face
/// rests on `y = 0`, and every beam is purely elastic: `yield_strain` and
/// `break_strain` are `f64::INFINITY`.
///
/// Returns an empty world when a parameter is out of range (non-finite or
/// non-positive `side` or `total_mass`, negative or non-finite `stiffness` or
/// `damping`).
#[must_use]
pub fn build_test_cube(side: f64, total_mass: f64, stiffness: f64, damping: f64) -> World {
    let mut world = World::new();

    let valid = side.is_finite()
        && side > 0.0
        && total_mass.is_finite()
        && total_mass > 0.0
        && stiffness.is_finite()
        && stiffness >= 0.0
        && damping.is_finite()
        && damping >= 0.0;
    if !valid {
        return world;
    }

    let half = side * 0.5;
    let node_mass = total_mass / 8.0;

    // Corner index bits: bit 0 = +x, bit 1 = +y, bit 2 = +z. The bottom layer
    // (bit 1 clear) sits at y = 0 so the cube rests on the ground plane.
    for index in 0..8_usize {
        let x = if index & 1 != 0 { half } else { -half };
        let y = if index & 2 != 0 { side } else { 0.0 };
        let z = if index & 4 != 0 { half } else { -half };
        let Some(node) = Node::at(DVec3::new(x, y, z), node_mass) else {
            return World::new();
        };
        world.add_node(node);
    }

    // Every pair of corners exactly once: a Hamming distance of 1 is an edge,
    // 2 a face diagonal and 3 a space diagonal.
    for a in 0..8_usize {
        for b in (a + 1)..8_usize {
            let connected = world
                .connect(a, b, stiffness, damping, f64::INFINITY, f64::INFINITY)
                .is_ok();
            if !connected {
                return World::new();
            }
        }
    }

    world
}
