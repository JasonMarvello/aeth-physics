//! Minimal Aeth Physics client window.
//!
//! This binary is a rendering smoke test: it opens a 1280x720 window, draws a
//! rotating 3D cube and an FPS counter, and closes on Esc. It contains no
//! simulation code; physics will live in the `aeth_physics` crate.

mod camera;
mod sim_clock;

use macroquad::prelude::*;

/// Title shown in the OS title bar.
const WINDOW_TITLE: &str = "Aeth Physics";
/// Requested window width in logical pixels.
const WINDOW_WIDTH: i32 = 1280;
/// Requested window height in logical pixels.
const WINDOW_HEIGHT: i32 = 720;
/// Edge length of the cube, in world units.
const CUBE_SIZE: f32 = 1.5;
/// Distance of the camera from the cube's centre.
const ORBIT_RADIUS: f32 = 4.5;
/// Camera height above the cube's centre.
const ORBIT_HEIGHT: f32 = 2.2;
/// Orbit angular speed in radians per second.
const ORBIT_SPEED_RAD_PER_S: f32 = 0.9;

fn window_conf() -> Conf {
    Conf {
        window_title: WINDOW_TITLE.to_owned(),
        window_width: WINDOW_WIDTH,
        window_height: WINDOW_HEIGHT,
        high_dpi: true,
        ..Default::default()
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    let mut angle: f32 = 0.0;

    loop {
        if is_key_pressed(KeyCode::Escape) {
            break;
        }

        angle += get_frame_time() * ORBIT_SPEED_RAD_PER_S;

        clear_background(Color::new(0.05, 0.06, 0.08, 1.0));

        // macroquad exposes no per-draw model transform, so the cube is made to
        // turn by orbiting the camera around it.
        let camera = Camera3D {
            position: vec3(
                angle.cos() * ORBIT_RADIUS,
                ORBIT_HEIGHT,
                angle.sin() * ORBIT_RADIUS,
            ),
            up: vec3(0.0, 1.0, 0.0),
            target: vec3(0.0, 0.0, 0.0),
            ..Default::default()
        };
        set_camera(&camera);

        let cube_center = vec3(0.0, 0.0, 0.0);
        let cube_dims = vec3(CUBE_SIZE, CUBE_SIZE, CUBE_SIZE);
        draw_cube(
            cube_center,
            cube_dims,
            None,
            Color::new(0.35, 0.55, 0.95, 1.0),
        );
        draw_cube_wires(cube_center, cube_dims, WHITE);

        set_default_camera();

        draw_text(
            format!("FPS: {}", get_fps()),
            12.0,
            30.0,
            30.0,
            Color::new(1.0, 0.85, 0.2, 1.0),
        );
        draw_text("Esc: quit", 12.0, 56.0, 20.0, LIGHTGRAY);

        next_frame().await;
    }
}
