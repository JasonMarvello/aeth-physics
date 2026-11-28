//! The error type returned by loading, validating and building vehicles.

use core::fmt;

use aeth_physics::BeamError;

/// Everything that can go wrong while reading, validating or building a
/// vehicle definition.
#[derive(Debug)]
pub enum VehicleError {
    /// The document is not JSON, does not match the schema, or holds a value
    /// outside the representable range.
    Json(serde_json::Error),
    /// The document version is not the one this crate supports.
    UnsupportedVersion {
        /// Version found in the document.
        found: u32,
        /// Version this crate supports.
        supported: u32,
    },
    /// The document declares no nodes.
    NoNodes,
    /// Two nodes share one name.
    DuplicateNodeName(String),
    /// A beam references a node name that does not exist.
    UnknownNode {
        /// Index of the offending beam in document order.
        beam: usize,
        /// The name that could not be resolved.
        name: String,
    },
    /// A beam references a beam type id that does not exist.
    UnknownBeamType {
        /// Index of the offending beam in document order.
        beam: usize,
        /// The type id that could not be resolved.
        id: String,
    },
    /// A beam connects a node to itself.
    SelfLoop {
        /// Index of the offending beam in document order.
        beam: usize,
        /// Name of the node used twice.
        node: String,
    },
    /// The same node pair is connected by more than one beam.
    DuplicateBeam {
        /// Index of the offending beam in document order.
        beam: usize,
        /// First endpoint of the repeated pair.
        a: String,
        /// Second endpoint of the repeated pair.
        b: String,
    },
    /// A node mass is not finite and positive.
    InvalidMass {
        /// Name of the node.
        node: String,
        /// The rejected mass in kilograms.
        value: f64,
    },
    /// A node position holds a non-finite value.
    InvalidPosition {
        /// Name of the node.
        node: String,
    },
    /// A node friction coefficient is negative or not finite.
    InvalidFriction {
        /// Name of the node.
        node: String,
        /// The rejected coefficient.
        value: f64,
    },
    /// A node contact radius is negative or not finite.
    InvalidRadius {
        /// Name of the node.
        node: String,
        /// The rejected radius in metres.
        value: f64,
    },
    /// Two beam endpoints sit at exactly the same position.
    ZeroLengthBeam {
        /// Index of the offending beam in document order.
        beam: usize,
        /// First endpoint name.
        a: String,
        /// Second endpoint name.
        b: String,
    },
    /// A beam type value is out of range.
    InvalidBeamType {
        /// Beam type id.
        id: String,
        /// Offending field name.
        field: &'static str,
        /// The rejected value.
        value: f64,
    },
    /// The physics crate rejected a beam while the world was being built.
    Physics(BeamError),
    /// Two wheels share one name.
    DuplicateWheelName(String),
    /// A wheel references a node name that does not exist.
    UnknownWheelNode {
        /// Name of the wheel.
        wheel: String,
        /// The name that could not be resolved.
        name: String,
    },
    /// A wheel radius is not finite and positive.
    InvalidWheelRadius {
        /// Name of the wheel.
        wheel: String,
        /// The rejected radius in metres.
        value: f64,
    },
    /// A wheel ring is too short, repeats a node, or overlaps the linkage.
    InvalidWheelRing {
        /// Name of the wheel.
        wheel: String,
        /// Why the ring was rejected.
        reason: &'static str,
    },
    /// A beam the wheel needs is missing from the document.
    MissingWheelBeam {
        /// Name of the wheel.
        wheel: String,
        /// Name of the first endpoint.
        a: String,
        /// Name of the second endpoint.
        b: String,
    },
}

impl fmt::Display for VehicleError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Json(error) => write!(f, "invalid vehicle JSON: {error}"),
            Self::UnsupportedVersion { found, supported } => {
                write!(f, "unsupported version {found}, expected {supported}")
            }
            Self::NoNodes => write!(f, "the vehicle has no nodes"),
            Self::DuplicateNodeName(name) => write!(f, "duplicate node name `{name}`"),
            Self::UnknownNode { beam, name } => {
                write!(f, "beam {beam} references unknown node `{name}`")
            }
            Self::UnknownBeamType { beam, id } => {
                write!(f, "beam {beam} references unknown beam type `{id}`")
            }
            Self::SelfLoop { beam, node } => {
                write!(f, "beam {beam} connects node `{node}` to itself")
            }
            Self::DuplicateBeam { beam, a, b } => {
                write!(f, "beam {beam} repeats the pair `{a}`-`{b}`")
            }
            Self::InvalidMass { node, value } => {
                write!(
                    f,
                    "node `{node}` mass must be finite and positive, got {value}"
                )
            }
            Self::InvalidPosition { node } => {
                write!(f, "node `{node}` position is not finite")
            }
            Self::InvalidFriction { node, value } => write!(
                f,
                "node `{node}` friction must be finite and non-negative, got {value}"
            ),
            Self::InvalidRadius { node, value } => write!(
                f,
                "node `{node}` radius must be finite and non-negative, got {value}"
            ),
            Self::ZeroLengthBeam { beam, a, b } => {
                write!(f, "beam {beam} between `{a}` and `{b}` has zero length")
            }
            Self::InvalidBeamType { id, field, value } => {
                write!(f, "beam type `{id}` has an out of range {field}: {value}")
            }
            Self::Physics(error) => write!(f, "physics rejected a beam: {error}"),
            Self::DuplicateWheelName(name) => write!(f, "duplicate wheel name `{name}`"),
            Self::UnknownWheelNode { wheel, name } => {
                write!(f, "wheel `{wheel}` references unknown node `{name}`")
            }
            Self::InvalidWheelRadius { wheel, value } => write!(
                f,
                "wheel `{wheel}` radius must be finite and positive, got {value}"
            ),
            Self::InvalidWheelRing { wheel, reason } => {
                write!(f, "wheel `{wheel}` has an invalid ring: {reason}")
            }
            Self::MissingWheelBeam { wheel, a, b } => {
                write!(f, "wheel `{wheel}` needs a beam between `{a}` and `{b}`")
            }
        }
    }
}

impl std::error::Error for VehicleError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Json(error) => Some(error),
            Self::Physics(error) => Some(error),
            _ => None,
        }
    }
}

impl From<serde_json::Error> for VehicleError {
    fn from(error: serde_json::Error) -> Self {
        Self::Json(error)
    }
}

impl From<BeamError> for VehicleError {
    fn from(error: BeamError) -> Self {
        Self::Physics(error)
    }
}
