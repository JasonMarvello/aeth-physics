//! Core soft-body physics for Aeth Physics.
//!
//! The crate is headless and deterministic: no window, no rendering, no file or
//! network I/O, no threads and no `unsafe`. All simulation math is `f64` using
//! [`glam::DVec3`].
//!
//! # Stepping model
//!
//! The simulation advances in fixed substeps of at most [`DT`] seconds
//! (1/2000 s). [`World::step_fixed`] advances exactly one [`DT`] step, and
//! [`World::step`] splits a caller-supplied `dt` into equal substeps no longer
//! than [`DT`], so results do not depend on the caller's frame time and two
//! runs of the same world stay bit-identical.
//!
//! # Model
//!
//! Nodes are point masses; beams are spring-dampers along their axis that can
//! plastically deform and break. Ground contact is a plane at
//! [`World::ground_y`] resolved by projection plus a Coulomb friction impulse,
//! so no node can end a substep below the ground.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod beam;
mod build;
mod node;
mod world;

pub use beam::{Beam, BeamError};
pub use build::build_test_cube;
pub use glam::DVec3;
pub use node::Node;
pub use world::World;

/// Fixed simulation timestep in seconds: 1/2000 s.
///
/// Substeps never exceed this value, and [`World::step_fixed`] uses exactly it.
pub const DT: f64 = 1.0 / 2000.0;

/// Plastic flow rate in inverse seconds.
///
/// A beam strained past its `yield_strain` moves its rest length towards the
/// current length by `(|strain| - yield_strain) * PLASTIC_FLOW_RATE_PER_S * h`
/// of the remaining gap per substep, capped at half the gap. That makes
/// overloads leave a permanent dent rather than snapping back instantly.
pub const PLASTIC_FLOW_RATE_PER_S: f64 = 200.0;
