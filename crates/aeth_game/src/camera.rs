//! Orbit camera around a target point.
//!
//! Only vector math plus a `Camera3D` value: no drawing calls, no GPU state, so
//! every function here is unit testable without a window.

use macroquad::prelude::{vec3, Camera3D, Mat4, Vec2, Vec3};

/// Allowed pitch range in radians: `(minimum, maximum)`.
pub const PITCH_RANGE: (f32, f32) = (-1.4, 1.5);

/// Allowed distance-from-target range in metres: `(minimum, maximum)`.
pub const DISTANCE_RANGE: (f32, f32) = (1.0, 200.0);

/// Radians of rotation per pixel of mouse drag.
pub const ORBIT_SENSITIVITY: f32 = 0.005;

/// Metres of distance change per wheel notch.
pub const ZOOM_STEP: f32 = 0.4;

/// Vertical field of view of macroquad's default `Camera3D`, in radians.
///
/// `Camera3D::default()` in macroquad 0.4.16 sets
/// `fovy: 45.0_f32.to_radians()`, and [`OrbitCamera::to_camera3d`] keeps that
/// default, so the framing math and the projection agree.
pub const DEFAULT_FOVY: f32 = 45.0 * std::f32::consts::PI / 180.0;

/// Near and far planes of macroquad's default `Camera3D`, in metres.
const Z_NEAR: f32 = 0.01;
const Z_FAR: f32 = 10_000.0;

/// Closest distance [`frame_vertical_extent`] ever returns, in metres. It is
/// also the default orbit distance.
const MIN_FRAMING_DISTANCE: f32 = 4.5;

/// Target height and orbit distance that keep every `y` in
/// `[0, max_y + 0.5]` inside the vertical field of view.
///
/// The target sits halfway up the range, and the distance leaves 20 % of margin
/// over the exact fit `half / tan(fovy / 2)`, never closer than 4.5 m.
#[must_use]
pub fn frame_vertical_extent(max_y: f32, fovy: f32) -> (f32, f32) {
    let half = (max_y + 0.5) / 2.0;
    let tan_half_fovy = (fovy / 2.0).tan();
    let fitted = if tan_half_fovy > 0.0 {
        1.2 * half / tan_half_fovy
    } else {
        DISTANCE_RANGE.1
    };
    (half, fitted.max(MIN_FRAMING_DISTANCE))
}

/// Projects `point` into normalised device coordinates for `camera`.
///
/// Uses the same matrices as macroquad's `Camera3D`: a right-handed look-at
/// followed by a right-handed OpenGL perspective with [`DEFAULT_FOVY`] and
/// `aspect` as the width / height ratio. A point at or behind the camera comes
/// back non-finite.
#[must_use]
pub fn ndc_of(camera: &OrbitCamera, point: Vec3, aspect: f32) -> Vec3 {
    let view = Mat4::look_at_rh(camera.position(), camera.target, Vec3::Y);
    let projection = Mat4::perspective_rh_gl(DEFAULT_FOVY, aspect, Z_NEAR, Z_FAR);
    let clip = projection * view * point.extend(1.0);
    if clip.w.abs() <= f32::EPSILON {
        return Vec3::splat(f32::INFINITY);
    }
    vec3(clip.x / clip.w, clip.y / clip.w, clip.z / clip.w)
}

/// Camera position for a spherical orbit around `target`.
///
/// `pitch` is the elevation above the XZ plane and `yaw` rotates around the Y
/// axis, so the position is `target + distance * (cos p cos y, sin p, cos p sin y)`.
#[must_use]
pub fn orbit_position(yaw: f32, pitch: f32, distance: f32, target: Vec3) -> Vec3 {
    let (sin_pitch, cos_pitch) = pitch.sin_cos();
    let (sin_yaw, cos_yaw) = yaw.sin_cos();
    target + vec3(cos_pitch * cos_yaw, sin_pitch, cos_pitch * sin_yaw) * distance
}

/// A camera that orbits its target at a fixed distance.
#[derive(Clone, Debug)]
pub struct OrbitCamera {
    /// Rotation around the Y axis, in radians.
    pub yaw: f32,
    /// Elevation above the XZ plane, in radians, clamped to [`PITCH_RANGE`].
    pub pitch: f32,
    /// Distance from the target in metres, clamped to [`DISTANCE_RANGE`].
    pub distance: f32,
    /// Point the camera looks at.
    pub target: Vec3,
    /// Whether the target should follow a moving body.
    pub follow: bool,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self::new()
    }
}

impl OrbitCamera {
    /// Creates a camera at a pleasant three-quarter view of the origin.
    #[must_use]
    pub fn new() -> Self {
        Self {
            yaw: 0.7,
            pitch: 0.35,
            distance: 4.5,
            target: Vec3::ZERO,
            follow: false,
        }
    }

    /// Current camera position.
    #[must_use]
    pub fn position(&self) -> Vec3 {
        orbit_position(self.yaw, self.pitch, self.distance, self.target)
    }

    /// Orbits by a mouse delta in pixels, clamping the pitch.
    pub fn orbit(&mut self, delta: Vec2) {
        self.yaw -= delta.x * ORBIT_SENSITIVITY;
        self.pitch = (self.pitch + delta.y * ORBIT_SENSITIVITY).clamp(PITCH_RANGE.0, PITCH_RANGE.1);
    }

    /// Changes the orbit distance by `wheel` notches, clamping the result.
    pub fn zoom(&mut self, wheel: f32) {
        let next = self.distance - wheel * ZOOM_STEP;
        self.distance = next.clamp(DISTANCE_RANGE.0, DISTANCE_RANGE.1);
    }

    /// Moves the point the camera orbits.
    pub fn set_target(&mut self, target: Vec3) {
        self.target = target;
    }

    /// Frames a whole spawn extent: aims at the middle of `[0, max_y + 0.5]`
    /// above `(com_x, com_z)` and pulls back until the range fits the vertical
    /// field of view.
    ///
    /// `yaw` and `pitch` are left untouched, and the distance is clamped into
    /// [`DISTANCE_RANGE`].
    pub fn frame_scene(&mut self, com_x: f32, com_z: f32, max_y: f32) {
        let (target_y, distance) = frame_vertical_extent(max_y, DEFAULT_FOVY);
        self.target = vec3(com_x, target_y, com_z);
        self.distance = distance.clamp(DISTANCE_RANGE.0, DISTANCE_RANGE.1);
    }

    /// Flips follow mode and returns the new state.
    pub fn toggle_follow(&mut self) -> bool {
        self.follow = !self.follow;
        self.follow
    }

    /// Builds the macroquad camera for this orbit.
    #[must_use]
    pub fn to_camera3d(&self) -> Camera3D {
        Camera3D {
            position: self.position(),
            up: Vec3::Y,
            target: self.target,
            ..Default::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scene::{Preset, Scene};
    use macroquad::prelude::vec2;

    #[test]
    fn pitch_is_clamped_at_both_ends() {
        let mut camera = OrbitCamera::new();
        camera.orbit(vec2(0.0, 10_000.0));
        assert!(
            (camera.pitch - PITCH_RANGE.1).abs() < 1e-6,
            "pitch {} did not clamp to {}",
            camera.pitch,
            PITCH_RANGE.1
        );
        camera.orbit(vec2(0.0, -10_000.0));
        assert!(
            (camera.pitch - PITCH_RANGE.0).abs() < 1e-6,
            "pitch {} did not clamp to {}",
            camera.pitch,
            PITCH_RANGE.0
        );
    }

    #[test]
    fn distance_is_clamped_at_both_ends() {
        let mut camera = OrbitCamera::new();
        for _ in 0..100 {
            camera.zoom(10.0);
        }
        assert!(
            (camera.distance - DISTANCE_RANGE.0).abs() < 1e-6,
            "distance {} did not clamp to {}",
            camera.distance,
            DISTANCE_RANGE.0
        );
        for _ in 0..100 {
            camera.zoom(-10.0);
        }
        assert!(
            (camera.distance - DISTANCE_RANGE.1).abs() < 1e-6,
            "distance {} did not clamp to {}",
            camera.distance,
            DISTANCE_RANGE.1
        );
    }

    #[test]
    fn position_sits_at_the_orbit_distance_from_the_target() {
        let target = vec3(1.0, 2.0, -3.0);
        for yaw in [0.0_f32, 0.7, 2.5, -1.9, 6.0] {
            for pitch in [-1.0_f32, 0.0, 0.5, 1.4] {
                for distance in [1.0_f32, 4.5, 50.0] {
                    let position = orbit_position(yaw, pitch, distance, target);
                    let actual = (position - target).length();
                    assert!(
                        (actual - distance).abs() < 1e-3,
                        "yaw {yaw} pitch {pitch} distance {distance}: measured {actual}"
                    );
                    let expected_y = target.y + distance * pitch.sin();
                    assert!(
                        (position.y - expected_y).abs() < 1e-3,
                        "yaw {yaw} pitch {pitch}: y {} vs expected {expected_y}",
                        position.y
                    );
                }
            }
        }
    }

    #[test]
    fn target_and_follow_are_applied() {
        let mut camera = OrbitCamera::new();
        assert!(!camera.follow);
        assert!(camera.toggle_follow());
        camera.set_target(vec3(5.0, 1.0, 0.0));
        let position = camera.position();
        let distance = (position - camera.target).length();
        assert!((distance - camera.distance).abs() < 1e-3);
        assert!(
            (camera.to_camera3d().target - camera.target)
                .abs()
                .max_element()
                < 1e-6
        );
    }

    #[test]
    fn default_fovy_matches_the_macroquad_camera() {
        let camera = Camera3D::default();
        assert!(
            (camera.fovy - DEFAULT_FOVY).abs() < 1e-6,
            "Camera3D::default().fovy {} does not match DEFAULT_FOVY {}",
            camera.fovy,
            DEFAULT_FOVY
        );
    }

    #[test]
    fn frame_vertical_extent_fits_the_requested_range() {
        let tan_half_fovy = (DEFAULT_FOVY / 2.0).tan();
        for (max_y, minimum_distance) in [(3.0_f32, 4.5_f32), (11.0, 15.0)] {
            let (target_y, distance) = frame_vertical_extent(max_y, DEFAULT_FOVY);
            let half = (max_y + 0.5) / 2.0;
            assert!(
                (target_y - half).abs() < 1e-6,
                "max_y {max_y}: target_y {target_y} is not half {half}"
            );
            assert!(
                distance >= minimum_distance,
                "max_y {max_y}: distance {distance} is below {minimum_distance}"
            );
            assert!(
                half / distance <= tan_half_fovy,
                "max_y {max_y}: half {half} over distance {distance} exceeds tan(fovy/2) {tan_half_fovy}"
            );
        }
    }

    #[test]
    fn frame_scene_keeps_orientation_and_clamps_distance() {
        let mut camera = OrbitCamera::new();
        camera.yaw = 0.75;
        camera.pitch = 0.32;
        camera.follow = true;
        camera.frame_scene(2.0, -3.0, 10.5);

        assert!((camera.yaw - 0.75).abs() < 1e-6, "yaw changed");
        assert!((camera.pitch - 0.32).abs() < 1e-6, "pitch changed");
        assert!(camera.follow, "follow was cleared");
        assert!((camera.target.x - 2.0).abs() < 1e-6, "target x changed");
        assert!((camera.target.z + 3.0).abs() < 1e-6, "target z changed");

        let (target_y, distance) = frame_vertical_extent(10.5, DEFAULT_FOVY);
        assert!((camera.target.y - target_y).abs() < 1e-6);
        assert!(
            (camera.distance - distance.clamp(DISTANCE_RANGE.0, DISTANCE_RANGE.1)).abs() < 1e-6
        );
        assert!(camera.distance >= DISTANCE_RANGE.0 && camera.distance <= DISTANCE_RANGE.1);

        camera.frame_scene(0.0, 0.0, 10_000.0);
        assert!(
            (camera.distance - DISTANCE_RANGE.1).abs() < 1e-6,
            "distance {} did not clamp to {}",
            camera.distance,
            DISTANCE_RANGE.1
        );
    }

    #[test]
    fn both_presets_frame_inside_the_view() {
        let aspect = 16.0 / 9.0;
        for preset in [Preset::ElasticCube, Preset::SoftCube] {
            let scene = match Scene::new(preset) {
                Ok(scene) => scene,
                Err(error) => panic!("could not build {}: {error}", preset.label()),
            };
            let com = scene.centre_of_mass();

            let mut camera = OrbitCamera::new();
            camera.yaw = 0.75;
            camera.pitch = 0.32;
            camera.frame_scene(com.x, com.z, scene.highest_node_y());

            for (name, point) in [("ground origin", Vec3::ZERO), ("body centre", com)] {
                let ndc = ndc_of(&camera, point, aspect);
                assert!(
                    ndc.is_finite() && ndc.z <= 1.0,
                    "{} {name} is not in front of the camera: {ndc:?}",
                    preset.label()
                );
                assert!(
                    ndc.x.abs() <= 1.0 && ndc.y.abs() <= 1.0,
                    "{} {name} is outside the view: ndc ({:.3}, {:.3}, {:.3})",
                    preset.label(),
                    ndc.x,
                    ndc.y,
                    ndc.z
                );
            }
        }
    }
}
