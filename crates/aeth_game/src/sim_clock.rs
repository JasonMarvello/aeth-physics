//! Fixed-step simulation clock.
//!
//! Turns real frame time into a whole number of fixed physics steps. Deliberately
//! free of macroquad and of any wall-clock read, so it can be unit tested with
//! exact inputs.

/// Selectable time scales, slowest last. Index 0 is real time.
pub const TIME_SCALES: [f64; 5] = [1.0, 0.5, 0.25, 0.1, 0.05];

/// Hard cap on the physics steps a single frame may run.
///
/// A frame that would need more steps than this drops the excess time and sets
/// the "sim behind" flag instead of spiralling.
pub const MAX_STEPS_PER_FRAME: u32 = 100;

/// Converts real frame time into whole fixed simulation steps.
#[derive(Clone, Debug)]
pub struct SimClock {
    /// Leftover simulated time, measured in steps (so `0.4` means 40 % of one
    /// step has already been paid for).
    accumulator_steps: f64,
    /// Index into [`TIME_SCALES`].
    scale_index: usize,
    paused: bool,
    pending_single_step: bool,
    behind: bool,
}

impl Default for SimClock {
    fn default() -> Self {
        Self::new()
    }
}

impl SimClock {
    /// Creates a clock at real-time scale, running, with no accumulated time.
    #[must_use]
    pub fn new() -> Self {
        Self {
            accumulator_steps: 0.0,
            scale_index: 0,
            paused: false,
            pending_single_step: false,
            behind: false,
        }
    }

    /// Simulated seconds per real second.
    #[must_use]
    pub fn time_scale(&self) -> f64 {
        TIME_SCALES[self.scale_index]
    }

    /// Whether the clock is paused.
    #[must_use]
    pub fn is_paused(&self) -> bool {
        self.paused
    }

    /// Whether the previous frame hit [`MAX_STEPS_PER_FRAME`].
    ///
    /// Cleared by the next frame that does not hit the cap.
    #[must_use]
    pub fn is_behind(&self) -> bool {
        self.behind
    }

    /// Pauses or resumes the clock. Pausing cancels a pending single step.
    pub fn toggle_pause(&mut self) {
        self.paused = !self.paused;
        if self.paused {
            self.pending_single_step = false;
        }
    }

    /// Selects the next slower time scale, wrapping to the fastest.
    pub fn slower(&mut self) {
        self.scale_index = (self.scale_index + 1) % TIME_SCALES.len();
    }

    /// Selects the next faster time scale, wrapping to the slowest.
    pub fn faster(&mut self) {
        self.scale_index = (self.scale_index + TIME_SCALES.len() - 1) % TIME_SCALES.len();
    }

    /// Asks for exactly one step on the next [`SimClock::advance`] while paused.
    ///
    /// Ignored when the clock is running.
    pub fn request_single_step(&mut self) {
        if self.paused {
            self.pending_single_step = true;
        }
    }

    /// Accounts for `real_dt` real seconds and returns how many `fixed_dt` steps
    /// should be simulated this frame.
    ///
    /// Non-finite or negative inputs produce zero steps. When the cap is hit the
    /// excess time is dropped and [`SimClock::is_behind`] becomes true.
    pub fn advance(&mut self, real_dt: f64, fixed_dt: f64) -> u32 {
        if !fixed_dt.is_finite() || fixed_dt <= 0.0 {
            return 0;
        }
        if self.paused {
            self.behind = false;
            if self.pending_single_step {
                self.pending_single_step = false;
                return 1;
            }
            return 0;
        }
        if !real_dt.is_finite() || real_dt < 0.0 {
            self.behind = false;
            return 0;
        }

        self.accumulator_steps += real_dt * self.time_scale() / fixed_dt;
        let whole_steps = self.accumulator_steps.floor();
        if !whole_steps.is_finite() || whole_steps <= 0.0 {
            self.behind = false;
            return 0;
        }

        if whole_steps > MAX_STEPS_PER_FRAME as f64 {
            self.behind = true;
            self.accumulator_steps = 0.0;
            return MAX_STEPS_PER_FRAME;
        }

        self.behind = false;
        self.accumulator_steps -= whole_steps;
        whole_steps as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One fixed physics step, as used by `aeth_physics`.
    const FIXED: f64 = 1.0 / 2000.0;

    #[test]
    fn sixty_hertz_frames_produce_33_or_34_steps_and_total_2000() {
        let mut clock = SimClock::new();
        let mut total = 0_u32;
        for frame in 0..60 {
            let steps = clock.advance(1.0 / 60.0, FIXED);
            assert!(
                steps == 33 || steps == 34,
                "frame {frame} produced {steps} steps, expected 33 or 34"
            );
            total += steps;
        }
        assert!(
            total.abs_diff(2000) <= 1,
            "60 frames produced {total} steps, expected 2000 +/- 1"
        );
    }

    #[test]
    fn half_speed_produces_exactly_1000_steps_in_one_second() {
        let mut clock = SimClock::new();
        clock.slower();
        assert!((clock.time_scale() - 0.5).abs() < f64::EPSILON);

        // 1/64 s is exact in binary, so the total must be exact as well.
        let mut total = 0_u32;
        for _ in 0..64 {
            total += clock.advance(1.0 / 64.0, FIXED);
        }
        assert_eq!(total, 1000, "half speed ran {total} steps, expected 1000");
    }

    #[test]
    fn paused_clock_produces_no_steps() {
        let mut clock = SimClock::new();
        clock.toggle_pause();
        assert!(clock.is_paused());
        for _ in 0..10 {
            assert_eq!(clock.advance(1.0 / 64.0, FIXED), 0);
        }
    }

    #[test]
    fn single_step_produces_exactly_one_step() {
        let mut clock = SimClock::new();
        clock.toggle_pause();
        clock.request_single_step();
        assert_eq!(clock.advance(1.0 / 64.0, FIXED), 1, "first advance");
        assert_eq!(clock.advance(1.0 / 64.0, FIXED), 0, "second advance");
    }

    #[test]
    fn single_step_while_running_is_ignored() {
        let mut clock = SimClock::new();
        clock.request_single_step();
        assert!(!clock.is_paused());
        assert_eq!(clock.advance(0.0, FIXED), 0);
    }

    #[test]
    fn ten_second_frame_hits_the_cap_drops_the_excess_and_flags_behind() {
        let mut clock = SimClock::new();
        let steps = clock.advance(10.0, FIXED);
        assert_eq!(steps, MAX_STEPS_PER_FRAME, "cap not applied");
        assert!(clock.is_behind(), "behind flag was not set");

        let next = clock.advance(1.0 / 64.0, FIXED);
        assert!(
            next == 31 || next == 32,
            "excess time was not dropped, next frame ran {next} steps"
        );
        assert!(!clock.is_behind(), "behind flag did not clear");
    }

    #[test]
    fn time_scale_presets_wrap_in_both_directions() {
        let mut clock = SimClock::new();
        assert!((clock.time_scale() - 1.0).abs() < f64::EPSILON);
        for _ in 0..TIME_SCALES.len() {
            clock.slower();
        }
        assert!((clock.time_scale() - 1.0).abs() < f64::EPSILON);
        clock.faster();
        assert!((clock.time_scale() - TIME_SCALES[TIME_SCALES.len() - 1]).abs() < f64::EPSILON);
    }
}
