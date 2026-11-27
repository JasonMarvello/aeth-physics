//! Spring beams with plastic deformation and breaking.

use core::fmt;

/// A spring beam between two nodes.
///
/// A beam pulls its endpoints together when longer than `rest_len` and pushes
/// them apart when shorter, and additionally damps their relative velocity
/// along the beam axis. Beams that yield keep a permanently changed
/// `rest_len`; beams that exceed `break_strain` stop applying any force.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Beam {
    /// Index of the first endpoint node.
    pub a: usize,
    /// Index of the second endpoint node.
    pub b: usize,
    /// Rest length in metres. Always finite and positive.
    pub rest_len: f64,
    /// Axial stiffness in newtons per metre. Always finite and non-negative.
    pub stiffness: f64,
    /// Axial damping in newton-seconds per metre. Always finite and non-negative.
    pub damping: f64,
    /// Absolute axial strain above which the rest length yields, i.e. deforms
    /// permanently. `f64::INFINITY` disables yielding.
    pub yield_strain: f64,
    /// Absolute axial strain above which the beam breaks. `f64::INFINITY`
    /// disables breaking.
    pub break_strain: f64,
    /// Whether the beam has broken. Broken beams apply no force.
    pub broken: bool,
}

impl Beam {
    /// Creates and validates a beam between node indices `a` and `b`.
    ///
    /// Node index bounds are checked by [`crate::World::add_beam`], which knows
    /// how many nodes exist.
    ///
    /// # Errors
    ///
    /// Returns [`BeamError::SelfLoop`] when `a == b`, and the matching
    /// [`BeamError`] variant when a numeric parameter is out of range:
    /// `rest_len` must be finite and positive, `stiffness` and `damping`
    /// finite and non-negative, and `yield_strain` / `break_strain` positive
    /// or infinite.
    pub fn new(
        a: usize,
        b: usize,
        rest_len: f64,
        stiffness: f64,
        damping: f64,
        yield_strain: f64,
        break_strain: f64,
    ) -> Result<Self, BeamError> {
        let beam = Self {
            a,
            b,
            rest_len,
            stiffness,
            damping,
            yield_strain,
            break_strain,
            broken: false,
        };
        beam.check_independent()?;
        Ok(beam)
    }

    /// Validates the beam against a world holding `node_count` nodes.
    ///
    /// # Errors
    ///
    /// Returns [`BeamError`] if an index is out of range or any numeric
    /// parameter is out of range.
    pub fn validate(&self, node_count: usize) -> Result<(), BeamError> {
        if self.a >= node_count {
            return Err(BeamError::IndexOutOfRange {
                index: self.a,
                node_count,
            });
        }
        if self.b >= node_count {
            return Err(BeamError::IndexOutOfRange {
                index: self.b,
                node_count,
            });
        }
        self.check_independent()
    }

    /// Signed axial strain for a given current length, relative to `rest_len`.
    ///
    /// Positive means stretched, negative means compressed.
    #[must_use]
    pub fn strain(&self, current_len: f64) -> f64 {
        (current_len - self.rest_len) / self.rest_len
    }

    fn check_independent(&self) -> Result<(), BeamError> {
        if self.a == self.b {
            return Err(BeamError::SelfLoop(self.a));
        }
        if !self.rest_len.is_finite() || self.rest_len <= 0.0 {
            return Err(BeamError::InvalidRestLength(self.rest_len));
        }
        if !self.stiffness.is_finite() || self.stiffness < 0.0 {
            return Err(BeamError::InvalidStiffness(self.stiffness));
        }
        if !self.damping.is_finite() || self.damping < 0.0 {
            return Err(BeamError::InvalidDamping(self.damping));
        }
        if self.yield_strain.is_nan() || self.yield_strain <= 0.0 {
            return Err(BeamError::InvalidYieldStrain(self.yield_strain));
        }
        if self.break_strain.is_nan() || self.break_strain <= 0.0 {
            return Err(BeamError::InvalidBreakStrain(self.break_strain));
        }
        Ok(())
    }
}

/// Reason a beam was rejected.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BeamError {
    /// A node index does not exist in the world.
    IndexOutOfRange {
        /// The offending index.
        index: usize,
        /// Number of nodes in the world.
        node_count: usize,
    },
    /// Both endpoint indices are the same.
    SelfLoop(usize),
    /// Rest length was not finite and positive.
    InvalidRestLength(f64),
    /// Stiffness was negative or not finite.
    InvalidStiffness(f64),
    /// Damping was negative or not finite.
    InvalidDamping(f64),
    /// Yield strain was not positive (NaN is rejected, infinity is allowed).
    InvalidYieldStrain(f64),
    /// Break strain was not positive (NaN is rejected, infinity is allowed).
    InvalidBreakStrain(f64),
    /// A geometry builder received a parameter outside its valid range.
    InvalidBuilderParameter {
        /// Name of the offending parameter.
        name: &'static str,
        /// The rejected value.
        value: f64,
    },
}

impl fmt::Display for BeamError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::IndexOutOfRange { index, node_count } => write!(
                f,
                "node index {index} is out of range for a world with {node_count} nodes"
            ),
            Self::SelfLoop(index) => write!(f, "beam connects node {index} to itself"),
            Self::InvalidRestLength(value) => {
                write!(f, "rest length must be finite and positive, got {value}")
            }
            Self::InvalidStiffness(value) => {
                write!(f, "stiffness must be finite and non-negative, got {value}")
            }
            Self::InvalidDamping(value) => {
                write!(f, "damping must be finite and non-negative, got {value}")
            }
            Self::InvalidYieldStrain(value) => {
                write!(f, "yield strain must be positive or infinite, got {value}")
            }
            Self::InvalidBreakStrain(value) => {
                write!(f, "break strain must be positive or infinite, got {value}")
            }
            Self::InvalidBuilderParameter { name, value } => {
                write!(f, "builder parameter `{name}` is out of range: {value}")
            }
        }
    }
}

impl std::error::Error for BeamError {}
