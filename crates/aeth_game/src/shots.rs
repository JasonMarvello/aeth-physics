//! Scripted screenshot session used by `--auto-shots`.
//!
//! The session is driven by simulated time only (never by wall-clock time), so
//! the frames are reproducible: each scripted moment is reached by running
//! `time / DT` fixed steps. Every frame is analysed in memory before it is
//! written, which is the evidence that the render is not blank.

use std::time::Instant;

use aeth_physics::DT;
use macroquad::prelude::{
    clear_background, get_fps, get_screen_data, next_frame, set_camera, set_default_camera, Image,
    Rect, Vec3,
};

use crate::camera::{ndc_of, OrbitCamera};
use crate::hud::{self, HudStats};
use crate::render::{self, ViewMode};
use crate::scene::{Preset, Scene};

/// Directory the screenshots are written to.
pub const OUTPUT_DIR: &str = "docs/screenshots";
/// Required screenshot width in pixels.
pub const TARGET_WIDTH: u16 = 1280;
/// Required screenshot height in pixels.
pub const TARGET_HEIGHT: u16 = 720;
/// A shot with a smaller share of non-background pixels is treated as blank.
pub const MIN_CONTENT_FRACTION: f64 = 0.005;

const SHOT_DISTANCE: f32 = 4.5;
const SHOT_PITCH: f32 = 0.32;
const SHOT_YAW: f32 = 0.75;

struct Shot {
    preset: Preset,
    time: f64,
    file: &'static str,
    /// Frame the whole spawn extent with [`OrbitCamera::frame_scene`] instead of
    /// aiming at the body centre of mass.
    frame_spawn: bool,
    /// Project every node and count the shot as badly framed if one falls
    /// outside the viewport.
    check_all_nodes: bool,
}

/// The scripted moments: preset, simulated time and output file.
const SHOTS: [Shot; 8] = [
    Shot {
        preset: Preset::ElasticCube,
        time: 0.0,
        file: "cube_t0.png",
        frame_spawn: false,
        check_all_nodes: false,
    },
    Shot {
        preset: Preset::ElasticCube,
        time: 0.65,
        file: "cube_impact.png",
        frame_spawn: false,
        check_all_nodes: false,
    },
    Shot {
        preset: Preset::ElasticCube,
        time: 3.0,
        file: "cube_rest.png",
        frame_spawn: false,
        check_all_nodes: false,
    },
    Shot {
        preset: Preset::SoftCube,
        time: 0.0,
        file: "soft_spawn.png",
        frame_spawn: true,
        check_all_nodes: false,
    },
    Shot {
        preset: Preset::SoftCube,
        time: 1.44,
        file: "soft_impact.png",
        frame_spawn: false,
        check_all_nodes: false,
    },
    Shot {
        preset: Preset::SoftCube,
        time: 5.0,
        file: "soft_rest.png",
        frame_spawn: false,
        check_all_nodes: false,
    },
    Shot {
        preset: Preset::Sedan,
        time: 0.0,
        file: "sedan_spawn.png",
        frame_spawn: true,
        check_all_nodes: true,
    },
    Shot {
        preset: Preset::Sedan,
        time: 4.0,
        file: "sedan_rest.png",
        frame_spawn: true,
        check_all_nodes: true,
    },
];

/// Colour statistics of a captured frame.
struct PixelAnalysis {
    /// Share of pixels that differ from the clear colour.
    non_background_fraction: f64,
    /// Pixels that are clearly red, outside the HUD panel.
    reddish: usize,
    /// Pixels that are clearly blue, outside the HUD panel.
    bluish: usize,
}

/// Runs the scripted session and returns the process exit code.
pub async fn run() -> i32 {
    if let Err(error) = std::fs::create_dir_all(OUTPUT_DIR) {
        eprintln!("could not create {OUTPUT_DIR}: {error}");
        return 1;
    }

    let mut any_blank = false;
    let mut any_bad_framing = false;
    let mut loaded: Option<Preset> = None;
    let mut scene: Option<Scene> = None;
    let mut steps_run: u64 = 0;

    for shot in SHOTS {
        if loaded != Some(shot.preset) {
            match Scene::new(shot.preset) {
                Ok(fresh) => {
                    scene = Some(fresh);
                    loaded = Some(shot.preset);
                    steps_run = 0;
                }
                Err(error) => {
                    eprintln!("could not build {}: {error}", shot.preset.label());
                    return 1;
                }
            }
        }
        let Some(scene) = scene.as_mut() else {
            eprintln!("no scene is loaded");
            return 1;
        };

        let target_steps = (shot.time / DT).round() as u64;
        let steps_before = steps_run;
        let start = Instant::now();
        while steps_run < target_steps {
            scene.world.step_fixed();
            steps_run += 1;
        }
        let physics_ms = start.elapsed().as_secs_f64() * 1000.0;
        let steps_this_shot = (steps_run - steps_before).min(u64::from(u32::MAX)) as u32;

        let com = scene.centre_of_mass();
        let mut camera = OrbitCamera::new();
        camera.yaw = SHOT_YAW;
        camera.pitch = SHOT_PITCH;
        camera.distance = SHOT_DISTANCE;
        if shot.frame_spawn {
            camera.frame_scene(
                com.x,
                com.z,
                scene.highest_node_y(),
                scene.bounding_radius(),
            );
        } else {
            camera.set_target(com);
        }

        clear_background(render::CLEAR_COLOR);
        set_camera(&camera.to_camera3d());
        render::draw_ground();
        render::draw_world(&scene.world, ViewMode::LinesAndNodes);
        set_default_camera();

        let world = &scene.world;
        let stats = HudStats {
            fps: get_fps(),
            sim_time: world.time,
            real_time_factor: 0.0,
            steps_this_frame: steps_this_shot,
            physics_ms,
            kinetic: world.kinetic_energy(),
            potential: world.potential_energy(),
            spring: world.spring_energy(),
            total: world.total_energy(),
            max_speed: world.max_node_speed(),
            max_strain: world.max_strain(),
            broken_beams: world.broken_beam_count(),
            nodes: world.node_count(),
            beams: world.beam_count(),
            paused: true,
            time_scale: 1.0,
            behind: false,
            preset: shot.preset.label(),
            view_mode: ViewMode::LinesAndNodes.label(),
        };
        let hud_rect = hud::draw(&stats);

        let (image, resampled) = fit_to_target(get_screen_data());
        let analysis = analyse(&image, hud_rect);
        let path = format!("{OUTPUT_DIR}/{}", shot.file);
        image.export_png(&path);
        let bytes = std::fs::metadata(&path).map_or(0, |meta| meta.len());

        println!(
            "wrote {path} ({bytes} bytes) {}x{}{}",
            image.width,
            image.height,
            if resampled {
                " (resampled to target size)"
            } else {
                ""
            }
        );
        println!(
            "  sim {:.2} s | max_strain {:.4} | max_speed {:.2} m/s | lowest_y {:.4} m | broken {}",
            world.time,
            world.max_strain(),
            world.max_node_speed(),
            world.lowest_node_y(),
            world.broken_beam_count()
        );
        println!(
            "  pixels: {:.2}% non-background | reddish {} | bluish {} | 3D region excludes hud x {:.0}..{:.0}, y {:.0}..{:.0}",
            analysis.non_background_fraction * 100.0,
            analysis.reddish,
            analysis.bluish,
            hud_rect.x,
            hud_rect.x + hud_rect.w,
            hud_rect.y,
            hud_rect.y + hud_rect.h
        );

        if analysis.non_background_fraction < MIN_CONTENT_FRACTION {
            any_blank = true;
            eprintln!(
                "  ERROR: {path} is under the {:.1}% content threshold",
                MIN_CONTENT_FRACTION * 100.0
            );
        }

        if shot.frame_spawn {
            let aspect = f32::from(TARGET_WIDTH) / f32::from(TARGET_HEIGHT);
            let origin = ndc_of(&camera, Vec3::ZERO, aspect);
            let centre = ndc_of(&camera, com, aspect);
            println!(
                "  framing: ground origin ndc ({:.3}, {:.3}, {:.3}) | body centre ndc ({:.3}, {:.3}, {:.3}) | aspect {aspect:.4}",
                origin.x, origin.y, origin.z, centre.x, centre.y, centre.z
            );
            if !inside_view(origin) || !inside_view(centre) {
                any_bad_framing = true;
                eprintln!("  ERROR: {path} does not contain the ground origin and the body centre");
            }
        }

        if shot.check_all_nodes {
            let aspect = f32::from(TARGET_WIDTH) / f32::from(TARGET_HEIGHT);
            let mut outside = 0_usize;
            let mut worst_x: f32 = 0.0;
            let mut worst_y: f32 = 0.0;
            for node in &world.nodes {
                let point = Vec3::new(node.pos.x as f32, node.pos.y as f32, node.pos.z as f32);
                let ndc = ndc_of(&camera, point, aspect);
                if !inside_view(ndc) {
                    outside += 1;
                }
                if ndc.is_finite() {
                    worst_x = worst_x.max(ndc.x.abs());
                    worst_y = worst_y.max(ndc.y.abs());
                }
            }
            println!(
                "  all nodes: {} projected | outside view {outside} | worst |ndc.x| {worst_x:.3} | worst |ndc.y| {worst_y:.3}",
                world.nodes.len()
            );
            if outside > 0 {
                any_bad_framing = true;
                eprintln!("  ERROR: {path} has {outside} nodes outside the viewport");
            }
        }

        next_frame().await;
    }

    if any_blank || any_bad_framing {
        eprintln!("auto-shots finished with a blank or badly framed screenshot");
        1
    } else {
        println!(
            "auto-shots complete: {} screenshots in {OUTPUT_DIR}",
            SHOTS.len()
        );
        0
    }
}

/// Whether `ndc` is inside the normalised device coordinate square.
fn inside_view(ndc: Vec3) -> bool {
    ndc.is_finite() && ndc.x.abs() <= 1.0 && ndc.y.abs() <= 1.0
}

/// Returns the image at exactly [`TARGET_WIDTH`] x [`TARGET_HEIGHT`], resampling
/// nearest-neighbour when the framebuffer has a different size.
fn fit_to_target(image: Image) -> (Image, bool) {
    if image.width == TARGET_WIDTH && image.height == TARGET_HEIGHT {
        return (image, false);
    }

    let mut scaled = Image::gen_image_color(TARGET_WIDTH, TARGET_HEIGHT, render::CLEAR_COLOR);
    let source_width = usize::from(image.width);
    let source_height = usize::from(image.height);
    if source_width == 0 || source_height == 0 {
        return (scaled, true);
    }

    for y in 0..usize::from(TARGET_HEIGHT) {
        let source_y = (y * source_height / usize::from(TARGET_HEIGHT)).min(source_height - 1);
        for x in 0..usize::from(TARGET_WIDTH) {
            let source_x = (x * source_width / usize::from(TARGET_WIDTH)).min(source_width - 1);
            let source = (source_y * source_width + source_x) * 4;
            let target = (y * usize::from(TARGET_WIDTH) + x) * 4;
            if source + 4 <= image.bytes.len() && target + 4 <= scaled.bytes.len() {
                scaled.bytes[target..target + 4].copy_from_slice(&image.bytes[source..source + 4]);
            }
        }
    }
    (scaled, true)
}

/// Counts non-background, reddish and bluish pixels.
///
/// Rows from `get_screen_data` are bottom-up, so the screen-space Y used for the
/// HUD exclusion is `height - 1 - row`.
fn analyse(image: &Image, hud: Rect) -> PixelAnalysis {
    let width = usize::from(image.width);
    let height = usize::from(image.height);
    if width == 0 || height == 0 || image.bytes.len() < width * height * 4 {
        return PixelAnalysis {
            non_background_fraction: 0.0,
            reddish: 0,
            bluish: 0,
        };
    }

    let channel = |value: f32| (value * 255.0).round() as i32;
    let background = (
        channel(render::CLEAR_COLOR.r),
        channel(render::CLEAR_COLOR.g),
        channel(render::CLEAR_COLOR.b),
    );
    let hud_x0 = hud.x.floor().max(0.0) as usize;
    let hud_y0 = hud.y.floor().max(0.0) as usize;
    let hud_x1 = (hud.x + hud.w).ceil().max(0.0) as usize;
    let hud_y1 = (hud.y + hud.h).ceil().max(0.0) as usize;

    let mut non_background = 0_usize;
    let mut reddish = 0_usize;
    let mut bluish = 0_usize;

    for row in 0..height {
        let screen_y = height - 1 - row;
        for x in 0..width {
            let offset = (row * width + x) * 4;
            let r = i32::from(image.bytes[offset]);
            let g = i32::from(image.bytes[offset + 1]);
            let b = i32::from(image.bytes[offset + 2]);

            if (r - background.0).abs() > 2
                || (g - background.1).abs() > 2
                || (b - background.2).abs() > 2
            {
                non_background += 1;
            }

            let inside_hud = x >= hud_x0 && x <= hud_x1 && screen_y >= hud_y0 && screen_y <= hud_y1;
            if !inside_hud {
                if r > g + 40 && r > b + 40 {
                    reddish += 1;
                }
                if b > r + 40 && b > g + 40 {
                    bluish += 1;
                }
            }
        }
    }

    PixelAnalysis {
        non_background_fraction: non_background as f64 / (width * height) as f64,
        reddish,
        bluish,
    }
}
