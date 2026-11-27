//! Scene ownership and the spawn presets selectable with `1` and `2`.

use aeth_physics::{build_test_cube, BeamError, DVec3, World};
use macroquad::prelude::{vec3, Vec3};

/// Edge length of both preset cubes, in metres.
pub const CUBE_SIDE: f64 = 1.0;
/// Total mass of both preset cubes, in kilograms.
pub const CUBE_MASS: f64 = 100.0;
/// Beam stiffness used by both presets, in newtons per metre.
pub const CUBE_STIFFNESS: f64 = 2.0e5;
/// Beam damping used by both presets, in newton-seconds per metre.
pub const CUBE_DAMPING: f64 = 200.0;
/// Height the elastic cube starts at, in metres.
pub const ELASTIC_DROP_HEIGHT: f64 = 2.0;
/// Height the soft cube starts at, in metres.
pub const SOFT_DROP_HEIGHT: f64 = 10.0;
/// Yield strain of the soft preset: it dents easily.
pub const SOFT_YIELD_STRAIN: f64 = 0.02;
/// Break strain of the soft preset.
pub const SOFT_BREAK_STRAIN: f64 = 0.6;
/// Horizontal speed of the `K` shove, in metres per second.
pub const SHOVE_SPEED: f64 = 5.0;

/// Bodies that can be spawned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Preset {
    /// Elastic cube dropped from 2 m: bounces, keeps its shape.
    ElasticCube,
    /// Soft plastic cube dropped from 10 m: dents permanently.
    SoftCube,
}

impl Preset {
    /// Label shown in the HUD and in error messages.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::ElasticCube => "elastic cube (2 m drop)",
            Self::SoftCube => "soft plastic cube (10 m drop)",
        }
    }
}

/// A world plus the preset that produced it.
#[derive(Clone, Debug)]
pub struct Scene {
    /// The simulated world.
    pub world: World,
    /// Preset currently loaded.
    pub preset: Preset,
}

impl Scene {
    /// Builds the given preset, ready to simulate.
    ///
    /// # Errors
    ///
    /// Propagates everything [`build_test_cube`] can return for the preset
    /// constants defined in this module.
    pub fn new(preset: Preset) -> Result<Self, BeamError> {
        let mut world = build_test_cube(CUBE_SIDE, CUBE_MASS, CUBE_STIFFNESS, CUBE_DAMPING)?;
        match preset {
            Preset::ElasticCube => {
                for node in &mut world.nodes {
                    node.pos.y += ELASTIC_DROP_HEIGHT;
                }
            }
            Preset::SoftCube => {
                for beam in &mut world.beams {
                    beam.yield_strain = SOFT_YIELD_STRAIN;
                    beam.break_strain = SOFT_BREAK_STRAIN;
                }
                for node in &mut world.nodes {
                    node.pos.y += SOFT_DROP_HEIGHT;
                }
            }
        }
        Ok(Self { world, preset })
    }

    /// Rebuilds the current preset from scratch.
    ///
    /// # Errors
    ///
    /// Propagates everything [`Scene::new`] can return.
    pub fn reset(&mut self) -> Result<(), BeamError> {
        *self = Self::new(self.preset)?;
        Ok(())
    }

    /// Gives every node the same velocity kick along `+x`.
    pub fn shove(&mut self) {
        for node in &mut self.world.nodes {
            node.vel += DVec3::new(SHOVE_SPEED, 0.0, 0.0);
        }
    }

    /// Mass-weighted centre of the body, as a macroquad vector.
    #[must_use]
    pub fn centre_of_mass(&self) -> Vec3 {
        centre_of_mass(&self.world)
    }

    /// Highest node position along Y, in metres, for the scene as it stands.
    ///
    /// Returns 0 for an empty scene. Used to frame the whole drop extent when a
    /// preset spawns or is reset, before anything has moved.
    #[must_use]
    pub fn highest_node_y(&self) -> f32 {
        let Some(highest) = self
            .world
            .nodes
            .iter()
            .map(|node| node.pos.y)
            .reduce(f64::max)
        else {
            return 0.0;
        };
        highest as f32
    }
}

/// Mass-weighted centre of every node in `world`.
///
/// Returns the origin for an empty body or a body with no usable mass.
#[must_use]
pub fn centre_of_mass(world: &World) -> Vec3 {
    let mut weighted = DVec3::ZERO;
    let mut mass = 0.0;
    for node in &world.nodes {
        if node.mass > 0.0 {
            weighted += node.pos * node.mass;
            mass += node.mass;
        }
    }
    if mass <= 0.0 {
        return Vec3::ZERO;
    }
    let mean = weighted / mass;
    vec3(mean.x as f32, mean.y as f32, mean.z as f32)
}
