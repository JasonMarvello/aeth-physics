//! 3D drawing of the world: ground grid, strain-coloured beams and nodes.

use aeth_physics::{DVec3, World};
use macroquad::prelude::*;

/// Background colour, also used as the reference for screenshot statistics.
pub const CLEAR_COLOR: Color = Color::new(0.05, 0.06, 0.08, 1.0);

const GROUND_SLICES: u32 = 40;
const GROUND_SPACING: f32 = 0.5;
const AXES_COLOR: Color = Color::new(0.42, 0.44, 0.5, 1.0);
const GRID_COLOR: Color = Color::new(0.16, 0.17, 0.2, 1.0);

/// Radius of the sphere drawn for each node, in world units.
pub const NODE_RADIUS: f32 = 0.04;
const NODE_COLOR: Color = Color::new(0.85, 0.9, 1.0, 1.0);
const PINNED_COLOR: Color = Color::new(1.0, 0.72, 0.2, 1.0);

const COMPRESSION_COLOR: Color = Color::new(0.25, 0.55, 1.0, 1.0);
const NEUTRAL_COLOR: Color = Color::new(0.72, 0.75, 0.8, 1.0);
const TENSION_COLOR: Color = Color::new(1.0, 0.3, 0.25, 1.0);

/// Absolute strain at which a beam reaches its full colour.
pub const FULL_STRAIN: f64 = 0.05;

/// Which parts of the world to draw.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViewMode {
    /// Beams and nodes.
    LinesAndNodes,
    /// Beams only.
    LinesOnly,
    /// Nodes only.
    NodesOnly,
}

impl ViewMode {
    /// The next mode in the `Tab` cycle.
    #[must_use]
    pub fn next(self) -> Self {
        match self {
            Self::LinesAndNodes => Self::LinesOnly,
            Self::LinesOnly => Self::NodesOnly,
            Self::NodesOnly => Self::LinesAndNodes,
        }
    }

    /// Short name for the HUD.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::LinesAndNodes => "lines+nodes",
            Self::LinesOnly => "lines",
            Self::NodesOnly => "nodes",
        }
    }
}

/// Colour for an axial strain: blue under compression, grey at rest, red under
/// tension, fully saturated at +-[`FULL_STRAIN`].
#[must_use]
pub fn strain_colour(strain: f64) -> Color {
    if !strain.is_finite() {
        return NEUTRAL_COLOR;
    }
    let t = (strain / FULL_STRAIN).clamp(-1.0, 1.0) as f32;
    if t < 0.0 {
        lerp_colour(NEUTRAL_COLOR, COMPRESSION_COLOR, -t)
    } else {
        lerp_colour(NEUTRAL_COLOR, TENSION_COLOR, t)
    }
}

fn lerp_colour(from: Color, to: Color, t: f32) -> Color {
    Color::new(
        from.r + (to.r - from.r) * t,
        from.g + (to.g - from.g) * t,
        from.b + (to.b - from.b) * t,
        from.a + (to.a - from.a) * t,
    )
}

fn world_vec3(v: DVec3) -> Vec3 {
    vec3(v.x as f32, v.y as f32, v.z as f32)
}

/// Draws the ground grid in the XZ plane at `y = 0`.
pub fn draw_ground() {
    draw_grid(GROUND_SLICES, GROUND_SPACING, AXES_COLOR, GRID_COLOR);
}

/// Draws every unbroken beam and every node in the current 3D camera.
pub fn draw_world(world: &World, mode: ViewMode) {
    if mode != ViewMode::NodesOnly {
        for (index, beam) in world.beams.iter().enumerate() {
            if beam.broken {
                continue;
            }
            let (Some(a), Some(b)) = (world.nodes.get(beam.a), world.nodes.get(beam.b)) else {
                continue;
            };
            let Some(length) = world.beam_length(index) else {
                continue;
            };
            let colour = strain_colour(beam.strain(length));
            draw_line_3d(world_vec3(a.pos), world_vec3(b.pos), colour);
        }
    }

    if mode != ViewMode::LinesOnly {
        for node in &world.nodes {
            let colour = if node.fixed { PINNED_COLOR } else { NODE_COLOR };
            draw_sphere(world_vec3(node.pos), NODE_RADIUS, None, colour);
        }
    }
}
