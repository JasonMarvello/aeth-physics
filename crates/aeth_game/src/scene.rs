//! Scene ownership and the spawn presets selectable with `1`, `2` and `3`.

use std::fmt;

use aeth_physics::{build_test_cube, BeamError, DVec3, World};
use aeth_vehicle::{VehicleDef, VehicleError};
use macroquad::prelude::{vec3, Vec3};

/// The sedan definition, embedded so the game works from any working
/// directory.
const SEDAN_JSON: &str = include_str!("../../../vehicles/sedan.json");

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
/// Height of the sedan's lowest node above the ground when it spawns, in
/// metres.
pub const SEDAN_CLEARANCE: f64 = 0.5;
/// Horizontal speed of the `K` shove, in metres per second.
pub const SHOVE_SPEED: f64 = 5.0;

/// Bodies that can be spawned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Preset {
    /// Elastic cube dropped from 2 m: bounces, keeps its shape.
    ElasticCube,
    /// Soft plastic cube dropped from 10 m: dents permanently.
    SoftCube,
    /// 45 node / 296 beam sedan chassis dropped from 0.5 m.
    Sedan,
}

impl Preset {
    /// Label shown in the HUD and in error messages.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::ElasticCube => "elastic cube (2 m drop)",
            Self::SoftCube => "soft plastic cube (10 m drop)",
            Self::Sedan => "sedan chassis (0.5 m drop)",
        }
    }
}

/// Why a scene could not be built.
#[derive(Debug)]
pub enum SceneError {
    /// The physics builder rejected one of the cube presets.
    Beam(BeamError),
    /// The embedded vehicle definition was rejected.
    Vehicle(VehicleError),
}

impl fmt::Display for SceneError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Beam(error) => write!(f, "physics: {error}"),
            Self::Vehicle(error) => write!(f, "vehicle: {error}"),
        }
    }
}

impl std::error::Error for SceneError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Beam(error) => Some(error),
            Self::Vehicle(error) => Some(error),
        }
    }
}

impl From<BeamError> for SceneError {
    fn from(error: BeamError) -> Self {
        Self::Beam(error)
    }
}

impl From<VehicleError> for SceneError {
    fn from(error: VehicleError) -> Self {
        Self::Vehicle(error)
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
    /// Returns [`SceneError::Beam`] when the physics builder rejects a cube
    /// preset and [`SceneError::Vehicle`] when the embedded sedan definition is
    /// rejected.
    pub fn new(preset: Preset) -> Result<Self, SceneError> {
        let world = match preset {
            Preset::ElasticCube => cube_world(ELASTIC_DROP_HEIGHT, false)?,
            Preset::SoftCube => cube_world(SOFT_DROP_HEIGHT, true)?,
            Preset::Sedan => sedan_world()?,
        };
        Ok(Self { world, preset })
    }

    /// Rebuilds the current preset from scratch.
    ///
    /// # Errors
    ///
    /// Propagates everything [`Scene::new`] can return.
    pub fn reset(&mut self) -> Result<(), SceneError> {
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

    /// Largest distance from the centre of mass to any node, in metres.
    ///
    /// The camera uses it to pull back far enough for the horizontal size of a
    /// long body such as the sedan.
    #[must_use]
    pub fn bounding_radius(&self) -> f32 {
        let com = self.centre_of_mass();
        self.world
            .nodes
            .iter()
            .map(|node| {
                vec3(
                    node.pos.x as f32 - com.x,
                    node.pos.y as f32 - com.y,
                    node.pos.z as f32 - com.z,
                )
                .length()
            })
            .fold(0.0, f32::max)
    }
}

/// Builds a cube truss and lifts it to `drop_height`.
fn cube_world(drop_height: f64, soft: bool) -> Result<World, BeamError> {
    let mut world = build_test_cube(CUBE_SIDE, CUBE_MASS, CUBE_STIFFNESS, CUBE_DAMPING)?;
    if soft {
        for beam in &mut world.beams {
            beam.yield_strain = SOFT_YIELD_STRAIN;
            beam.break_strain = SOFT_BREAK_STRAIN;
        }
    }
    for node in &mut world.nodes {
        node.pos.y += drop_height;
    }
    Ok(world)
}

/// Builds the embedded sedan chassis with its lowest node [`SEDAN_CLEARANCE`]
/// above the ground.
fn sedan_world() -> Result<World, SceneError> {
    let def = VehicleDef::from_json_str(SEDAN_JSON)?;
    let lowest = def.lowest_node_y().ok_or(VehicleError::NoNodes)?;
    let origin = DVec3::new(0.0, SEDAN_CLEARANCE - lowest, 0.0);
    Ok(def.build(origin)?.world)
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
