//! Vehicle definitions for Aeth Physics.
//!
//! A vehicle is a JSON document (`vehicles/sedan.json` in the repository) that
//! describes a soft-body lattice: named nodes with a position, mass, ground
//! friction and contact radius, joined by beams that reference a named beam
//! type. [`VehicleDef`] loads and validates such a document, and
//! [`VehicleDef::build`] turns it into an [`aeth_physics::World`].
//!
//! # Coordinates and units
//!
//! Vehicle-local axes: `+x` forward, `+y` up, `+z` right side of the car.
//! Lengths are metres, masses kilograms, stiffness newtons per metre, damping
//! newton-seconds per metre, and friction is dimensionless.
//! [`VehicleDef::build`] only translates: it adds `origin` to every node
//! position and never rotates, so the axes stay the same.
//!
//! # Determinism
//!
//! Node and beam order in the document is the order used in the
//! [`aeth_physics::World`], so building the same document twice produces
//! bit-identical worlds. Name lookups use a hash map, but iteration always
//! follows the file.
//!
//! # Format
//!
//! The full schema is described in `docs/vehicle-format.md`. A beam type may set
//! `"yield_strain"` and `"break_strain"` to `null`, which means the beam never
//! yields and never breaks (the physics value [`f64::INFINITY`]).
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod error;
mod format;
pub mod sedan;
mod vehicle;
pub mod wheel;

pub use error::VehicleError;
pub use format::{BeamDef, BeamTypeDef, NodeDef, VehicleDef, WheelDef, VERSION};
pub use vehicle::Vehicle;
pub use wheel::{apply_steering, Steering, Wheel, MAX_STEER_ANGLE, STEER_RATE_PER_S};
