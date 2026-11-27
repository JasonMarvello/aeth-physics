//! 2D debug overlay showing simulation and renderer statistics.

use macroquad::prelude::*;

/// Everything the overlay prints for one frame.
#[derive(Clone, Debug)]
pub struct HudStats {
    /// Frames per second reported by macroquad.
    pub fps: i32,
    /// Simulated time in seconds.
    pub sim_time: f64,
    /// Simulated seconds per real second over the last frame.
    pub real_time_factor: f32,
    /// Physics steps run this frame.
    pub steps_this_frame: u32,
    /// Wall-clock milliseconds spent stepping physics this frame.
    pub physics_ms: f64,
    /// Kinetic energy, joules.
    pub kinetic: f64,
    /// Gravitational potential energy, joules.
    pub potential: f64,
    /// Elastic spring energy, joules.
    pub spring: f64,
    /// Total mechanical energy, joules.
    pub total: f64,
    /// Fastest node speed, metres per second.
    pub max_speed: f64,
    /// Largest absolute beam strain.
    pub max_strain: f64,
    /// Beams that have broken.
    pub broken_beams: usize,
    /// Nodes in the world.
    pub nodes: usize,
    /// Beams in the world.
    pub beams: usize,
    /// Whether the clock is paused.
    pub paused: bool,
    /// Current time scale.
    pub time_scale: f64,
    /// Whether the step cap was hit this frame.
    pub behind: bool,
    /// Name of the loaded preset.
    pub preset: &'static str,
    /// Name of the active view mode.
    pub view_mode: &'static str,
}

const PANEL_X: f32 = 12.0;
const PANEL_Y: f32 = 12.0;
const PANEL_WIDTH: f32 = 392.0;
const PADDING: f32 = 10.0;
const LINE_HEIGHT: f32 = 18.0;
const FONT_SIZE: f32 = 16.0;

const TEXT_COLOR: Color = Color::new(0.88, 0.9, 0.95, 1.0);
const TITLE_COLOR: Color = Color::new(1.0, 0.85, 0.2, 1.0);
const WARNING_COLOR: Color = Color::new(1.0, 0.25, 0.2, 1.0);
const PANEL_COLOR: Color = Color::new(0.0, 0.0, 0.0, 0.55);

/// Draws the overlay and returns the rectangle it occupies on screen.
///
/// The rectangle is reported so screenshot analysis can exclude the panel from
/// colour statistics; callers that do not need it may ignore the return value.
pub fn draw(stats: &HudStats) -> Rect {
    let mut lines: Vec<(String, Color)> = Vec::with_capacity(10);
    lines.push((format!("Aeth Physics | {}", stats.preset), TITLE_COLOR));
    lines.push((
        format!(
            "FPS {:>3}   sim t {:>6.2} s   realtime x{:.2}",
            stats.fps, stats.sim_time, stats.real_time_factor
        ),
        TEXT_COLOR,
    ));
    lines.push((
        format!(
            "steps/frame {:>3}   physics {:>5.2} ms",
            stats.steps_this_frame, stats.physics_ms
        ),
        TEXT_COLOR,
    ));
    lines.push((
        format!(
            "energy J: ke {:.1}  pe {:.1}  spring {:.1}  total {:.1}",
            stats.kinetic, stats.potential, stats.spring, stats.total
        ),
        TEXT_COLOR,
    ));
    lines.push((
        format!(
            "max speed {:.2} m/s   max strain {:.4}",
            stats.max_speed, stats.max_strain
        ),
        TEXT_COLOR,
    ));
    lines.push((
        format!(
            "nodes {}   beams {}   broken {}",
            stats.nodes, stats.beams, stats.broken_beams
        ),
        TEXT_COLOR,
    ));
    lines.push((format!("view {}", stats.view_mode), TEXT_COLOR));

    let state = if stats.paused {
        format!("PAUSED   time scale x{:.2}", stats.time_scale)
    } else {
        format!("running   time scale x{:.2}", stats.time_scale)
    };
    lines.push((state, TEXT_COLOR));

    if stats.behind {
        lines.push(("SIM BEHIND".to_owned(), WARNING_COLOR));
    }

    let height = lines.len() as f32 * LINE_HEIGHT + PADDING * 2.0;
    draw_rectangle(PANEL_X, PANEL_Y, PANEL_WIDTH, height, PANEL_COLOR);
    for (index, (text, colour)) in lines.iter().enumerate() {
        let y = PANEL_Y + PADDING + LINE_HEIGHT * (index as f32 + 0.8);
        draw_text(text, PANEL_X + PADDING, y, FONT_SIZE, *colour);
    }

    Rect::new(PANEL_X, PANEL_Y, PANEL_WIDTH, height)
}
