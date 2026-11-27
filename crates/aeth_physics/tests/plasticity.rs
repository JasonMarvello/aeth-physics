//! Requirement 5: a soft cube dropped from 30 m keeps permanent deformation.

use aeth_physics::build_test_cube;

const YIELD: f64 = 0.02;
const BREAK: f64 = 0.6;
const DROP_HEIGHT: f64 = 30.0;
const SIM_TIME: f64 = 8.0;

#[test]
fn soft_cube_keeps_a_dent_and_does_not_explode() {
    let mut world = build_test_cube(1.0, 100.0, 2.0e5, 200.0).expect("cube parameters are valid");
    for beam in &mut world.beams {
        beam.yield_strain = YIELD;
        beam.break_strain = BREAK;
    }
    for node in &mut world.nodes {
        node.pos.y += DROP_HEIGHT;
    }
    let rest_before: Vec<f64> = world.beams.iter().map(|beam| beam.rest_len).collect();

    while world.time < SIM_TIME - 1e-9 {
        world.step_fixed();
    }

    let changed = world
        .beams
        .iter()
        .zip(rest_before.iter())
        .filter(|(beam, before)| (beam.rest_len - **before).abs() > 1e-9)
        .count();
    let broken = world.beams.iter().filter(|beam| beam.broken).count();
    assert_eq!(
        broken,
        world.broken_beam_count(),
        "broken_beam_count() disagrees with a manual count"
    );
    let max_rest_change = world
        .beams
        .iter()
        .zip(rest_before.iter())
        .map(|(beam, before)| (beam.rest_len - before).abs())
        .fold(0.0, f64::max);

    println!(
        "plasticity: {changed}/{} rest lengths changed (largest {max_rest_change:.4} m), {broken} beams broken, max speed {:.3} m/s, lowest y {:.4} m",
        world.beam_count(),
        world.max_node_speed(),
        world.lowest_node_y()
    );

    assert!(!world.has_nan(), "simulation produced non-finite values");
    assert!(changed > 0, "no beam kept a permanent deformation");
    assert!(
        world.max_node_speed() < 1000.0,
        "nodes exploded, max speed {:.3} m/s",
        world.max_node_speed()
    );
    for node in &world.nodes {
        assert!(
            node.pos.length() < 1.0e6,
            "node position ran away: {:?}",
            node.pos
        );
        assert!(node.pos.y >= -1e-9, "node ended below the ground");
    }
}
