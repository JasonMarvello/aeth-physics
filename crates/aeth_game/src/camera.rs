//! Orbit camera around a target point.
//!
//! Only vector math plus a `Camera3D` value: no drawing calls, no GPU state, so
//! every function here is unit testable without a window.

use macroquad::prelude::{vec3, Camera3D, Vec2, Vec3};

/// Allowed pitch range in radians: `(minimum, maximum)`.
pub const PITCH_RANGE: (f32, f32) = (-1.4, 1.5);

/// Allowed distance-from-target range in metres: `(minimum, maximum)`.
pub const DISTANCE_RANGE: (f32, f32) = (1.0, 200.0);

/// Radians of rotation per pixel of mouse drag.
pub const ORBIT_SENSITIVITY: f32 = 0.005;

/// Metres of distance change per wheel notch.
pub const ZOOM_STEP: f32 = 0.4;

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
}
