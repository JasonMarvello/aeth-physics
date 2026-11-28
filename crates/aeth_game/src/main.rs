//! Aeth Physics game window: input, fixed-step simulation and the debug view.

mod camera;
mod hud;
mod render;
mod scene;
mod shots;
mod sim_clock;

use std::time::Instant;

use aeth_physics::DT;
use macroquad::prelude::*;

use camera::OrbitCamera;
use hud::HudStats;
use render::ViewMode;
use scene::{Preset, Scene, SceneError};
use sim_clock::SimClock;

/// Title shown in the OS title bar.
const WINDOW_TITLE: &str = "Aeth Physics";
/// Requested window width in logical pixels.
const WINDOW_WIDTH: i32 = 1280;
/// Requested window height in logical pixels.
const WINDOW_HEIGHT: i32 = 720;

fn window_conf() -> Conf {
    Conf {
        window_title: WINDOW_TITLE.to_owned(),
        window_width: WINDOW_WIDTH,
        window_height: WINDOW_HEIGHT,
        // The screenshot mode needs a framebuffer that is exactly 1280x720, so
        // it opts out of DPI-scaled rendering.
        high_dpi: !auto_shots_requested(),
        ..Default::default()
    }
}

/// Whether the process was started with `--auto-shots`.
fn auto_shots_requested() -> bool {
    std::env::args().any(|argument| argument == "--auto-shots")
}

#[macroquad::main(window_conf)]
async fn main() {
    if auto_shots_requested() {
        let code = shots::run().await;
        std::process::exit(code);
    }

    let mut app = match App::new() {
        Ok(app) => app,
        Err(error) => {
            eprintln!("could not create the game: {error}");
            std::process::exit(1);
        }
    };

    loop {
        if is_key_pressed(KeyCode::Escape) {
            break;
        }
        app.handle_input();
        app.update();
        app.draw();
        next_frame().await;
    }
}

/// Owns the runtime state of the game window.
struct App {
    scene: Scene,
    camera: OrbitCamera,
    clock: SimClock,
    view: ViewMode,
    hud_visible: bool,
    steps_this_frame: u32,
    physics_ms: f64,
    real_dt: f64,
}

impl App {
    fn new() -> Result<Self, SceneError> {
        let scene = Scene::new(Preset::ElasticCube)?;
        let mut camera = OrbitCamera::new();
        frame_camera(&mut camera, &scene);
        Ok(Self {
            scene,
            camera,
            clock: SimClock::new(),
            view: ViewMode::LinesAndNodes,
            hud_visible: true,
            steps_this_frame: 0,
            physics_ms: 0.0,
            real_dt: 0.0,
        })
    }

    /// Applies one frame of keyboard and mouse input.
    fn handle_input(&mut self) {
        if is_key_pressed(KeyCode::Space) {
            self.clock.toggle_pause();
        }
        if is_key_pressed(KeyCode::N) {
            self.clock.request_single_step();
        }
        if is_key_pressed(KeyCode::LeftBracket) {
            self.clock.slower();
        }
        if is_key_pressed(KeyCode::RightBracket) {
            self.clock.faster();
        }
        if is_key_pressed(KeyCode::Key1) {
            self.spawn(Preset::ElasticCube);
        }
        if is_key_pressed(KeyCode::Key2) {
            self.spawn(Preset::SoftCube);
        }
        if is_key_pressed(KeyCode::Key3) {
            self.spawn(Preset::Sedan);
        }
        if is_key_pressed(KeyCode::K) {
            self.scene.shove();
        }
        if is_key_pressed(KeyCode::R) {
            match self.scene.reset() {
                Ok(()) => self.frame_camera(),
                Err(error) => eprintln!("could not reset the scene: {error}"),
            }
        }
        if is_key_pressed(KeyCode::Tab) {
            self.view = self.view.next();
        }
        if is_key_pressed(KeyCode::F1) {
            self.hud_visible = !self.hud_visible;
        }
        if is_key_pressed(KeyCode::F) {
            self.camera.toggle_follow();
        }

        if is_mouse_button_down(MouseButton::Right) {
            self.camera.orbit(mouse_delta_position());
        }
        let (_, wheel) = mouse_wheel();
        if wheel != 0.0 {
            self.camera.zoom(wheel);
        }
    }

    fn spawn(&mut self, preset: Preset) {
        match Scene::new(preset) {
            Ok(scene) => {
                self.scene = scene;
                self.frame_camera();
            }
            Err(error) => eprintln!("could not spawn {}: {error}", preset.label()),
        }
    }

    /// Aims the camera at the whole spawn extent, ground included.
    ///
    /// Called after a new scene exists so the 10 m drop is not framed on the
    /// body centre alone, which would push the ground out of the view.
    fn frame_camera(&mut self) {
        frame_camera(&mut self.camera, &self.scene);
    }

    /// Advances the simulation for this frame and times the physics work.
    fn update(&mut self) {
        self.real_dt = f64::from(get_frame_time());
        self.steps_this_frame = self.clock.advance(self.real_dt, DT);

        let start = Instant::now();
        for _ in 0..self.steps_this_frame {
            self.scene.world.step_fixed();
        }
        self.physics_ms = start.elapsed().as_secs_f64() * 1000.0;

        if self.camera.follow {
            self.camera.set_target(self.scene.centre_of_mass());
        }
    }

    fn draw(&self) {
        clear_background(render::CLEAR_COLOR);

        set_camera(&self.camera.to_camera3d());
        render::draw_ground();
        render::draw_world(&self.scene.world, self.view);
        set_default_camera();

        if self.hud_visible {
            hud::draw(&self.stats());
        }
    }

    fn stats(&self) -> HudStats {
        let world = &self.scene.world;
        let real_time_factor = if self.real_dt > 0.0 {
            (f64::from(self.steps_this_frame) * DT / self.real_dt) as f32
        } else {
            0.0
        };
        HudStats {
            fps: get_fps(),
            sim_time: world.time,
            real_time_factor,
            steps_this_frame: self.steps_this_frame,
            physics_ms: self.physics_ms,
            kinetic: world.kinetic_energy(),
            potential: world.potential_energy(),
            spring: world.spring_energy(),
            total: world.total_energy(),
            max_speed: world.max_node_speed(),
            max_strain: world.max_strain(),
            broken_beams: world.broken_beam_count(),
            nodes: world.node_count(),
            beams: world.beam_count(),
            paused: self.clock.is_paused(),
            time_scale: self.clock.time_scale(),
            behind: self.clock.is_behind(),
            preset: self.scene.preset.label(),
            view_mode: self.view.label(),
        }
    }
}

/// Frames `scene` from `[0, highest node + 0.5]` using its centre of mass for
/// the horizontal position and its bounding radius for the horizontal size.
fn frame_camera(camera: &mut OrbitCamera, scene: &Scene) {
    let com = scene.centre_of_mass();
    camera.frame_scene(
        com.x,
        com.z,
        scene.highest_node_y(),
        scene.bounding_radius(),
    );
}
