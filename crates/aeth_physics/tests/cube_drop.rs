//! Requirement 2: an elastic cube dropped from 2 m settles without exploding and
//! without gaining energy.

use aeth_physics::{build_test_cube, World};

const SIDE: f64 = 1.0;
const MASS: f64 = 100.0;
const STIFFNESS: f64 = 2.0e5;
const DAMPING: f64 = 200.0;
const DROP_HEIGHT: f64 = 2.0;
const SIM_TIME: f64 = 5.0;
const WINDOW: f64 = 0.1;

fn dropped_cube() -> World {
    let mut world =
        build_test_cube(SIDE, MASS, STIFFNESS, DAMPING).expect("cube parameters are valid");
    for node in &mut world.nodes {
        node.pos.y += DROP_HEIGHT;
    }
    world
}

#[test]
fn elastic_cube_drop_is_stable_and_lands_on_the_ground() {
    let mut world = dropped_cube();
    assert_eq!(world.node_count(), 8);
    assert_eq!(world.beam_count(), 28);

    let mut next_sample = WINDOW;
    let mut first_impact: Option<f64> = None;
    let mut previous_energy: Option<f64> = None;
    let mut worst_rise: f64 = 0.0;
    let mut worst_rise_at: f64 = 0.0;

    while world.time < SIM_TIME - 1e-9 {
        world.step_fixed();

        // Detected per step, not at the 0.1 s samples: the contact phase of a
        // bounce is only tens of milliseconds long.
        if first_impact.is_none() && world.lowest_node_y() <= 1e-6 {
            first_impact = Some(world.time);
        }

        if world.time + 1e-12 >= next_sample {
            let energy = world.total_energy();
            if first_impact.is_some() {
                if let Some(previous) = previous_energy {
                    if previous > 0.0 {
                        let rise = (energy - previous) / previous;
                        if rise > worst_rise {
                            worst_rise = rise;
                            worst_rise_at = world.time;
                        }
                    }
                }
                previous_energy = Some(energy);
            }
            next_sample += WINDOW;
        }
    }

    let impact = first_impact.unwrap_or(f64::NAN);
    println!(
        "cube drop: impact at {impact:.3} s, final energy {:.3} J, worst window rise {:.5} % at {worst_rise_at:.2} s",
        world.total_energy(),
        worst_rise * 100.0
    );
    println!(
        "cube drop: max speed {:.3} m/s, lowest y {:.6} m, max |strain| {:.6}",
        world.max_node_speed(),
        world.lowest_node_y(),
        world.max_strain()
    );

    assert!(!world.has_nan(), "simulation produced non-finite values");
    assert!(
        world.max_node_speed() < 50.0,
        "max node speed {} m/s is too high",
        world.max_node_speed()
    );
    assert!(
        first_impact.is_some(),
        "cube never touched the ground within {SIM_TIME} s"
    );

    // Resting on the ground: something touches it and nothing is below it.
    for node in &world.nodes {
        assert!(
            node.pos.y >= -1e-9,
            "node ended below the ground at y = {}",
            node.pos.y
        );
    }
    assert!(
        world.lowest_node_y() <= 1e-6,
        "cube is not resting on the ground, lowest y = {}",
        world.lowest_node_y()
    );

    // Shape kept: every beam within 2 % of its rest length.
    for index in 0..world.beam_count() {
        let beam = world.beams[index];
        let Some(length) = world.beam_length(index) else {
            panic!("beam {index} has a missing node");
        };
        let deviation = (length / beam.rest_len - 1.0).abs();
        assert!(
            deviation < 0.02,
            "beam {index} deviates {:.3} % from rest length",
            deviation * 100.0
        );
    }

    // No energy gain between 0.1 s windows after the first impact.
    assert!(
        worst_rise <= 0.001,
        "total energy rose by {:.4} % in a {WINDOW} s window at {worst_rise_at:.2} s",
        worst_rise * 100.0
    );
}
