//! The node velocity and beam rest length accessors used by the vehicle crate.

use aeth_physics::{build_test_cube, DVec3, Node, World, DT};

fn cube() -> World {
    match build_test_cube(1.0, 100.0, 2.0e5, 200.0) {
        Ok(world) => world,
        Err(error) => panic!("the test cube must build: {error}"),
    }
}

#[test]
fn node_velocity_round_trips() {
    let mut world = cube();
    assert_eq!(world.node_velocity(0), Some(DVec3::ZERO));

    let vel = DVec3::new(3.0, -1.5, 0.25);
    assert!(world.set_node_velocity(0, vel));
    assert_eq!(world.node_velocity(0), Some(vel));
    // Only the addressed node changes.
    assert_eq!(world.node_velocity(1), Some(DVec3::ZERO));

    // A single free node keeps the velocity it was given along x, and the
    // position advances by exactly one step of it.
    let mut free = World::new();
    let Some(node) = Node::at(DVec3::new(0.0, 10.0, 0.0), 1.0) else {
        panic!("a valid node must be accepted");
    };
    free.add_node(node);
    assert!(free.set_node_velocity(0, DVec3::new(3.0, 0.0, 0.0)));
    free.step_fixed();
    let Some(after) = free.node_velocity(0) else {
        panic!("node 0 disappeared");
    };
    assert!((after.x - 3.0).abs() < 1e-12);
    assert!((free.nodes[0].pos.x - 3.0 * DT).abs() < 1e-12);
}

#[test]
fn node_velocity_rejects_bad_input() {
    let mut world = cube();
    let before = world.node_velocity(0);

    assert!(!world.set_node_velocity(world.node_count(), DVec3::X));
    assert!(!world.set_node_velocity(0, DVec3::splat(f64::NAN)));
    assert!(!world.set_node_velocity(0, DVec3::new(f64::INFINITY, 0.0, 0.0)));
    assert_eq!(world.node_velocity(0), before);

    assert_eq!(world.node_velocity(world.node_count()), None);

    let empty = World::new();
    assert_eq!(empty.node_velocity(0), None);
}

#[test]
fn set_beam_rest_len_round_trips() {
    let mut world = cube();
    let Some(beam) = world.beams.first().copied() else {
        panic!("the test cube has no beams");
    };
    assert!(beam.rest_len > 0.0);

    let longer = beam.rest_len * 1.10;
    assert!(world.set_beam_rest_len(0, longer));
    assert!((world.beams[0].rest_len - longer).abs() < 1e-12);

    // Stretching the rest length of a beam turns its elasticity into tension
    // pushing the endpoints apart, so the length grows after one step.
    let before = world.beam_length(0).unwrap_or_default();
    world.step_fixed();
    let after = world.beam_length(0).unwrap_or_default();
    assert!(after > before, "{after} should exceed {before}");
}

#[test]
fn set_beam_rest_len_rejects_bad_input() {
    let mut world = cube();
    let original = world.beams[0].rest_len;

    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert!(
            !world.set_beam_rest_len(0, bad),
            "{bad} must be rejected as a rest length"
        );
    }
    assert!(!world.set_beam_rest_len(world.beam_count(), 1.0));
    assert_eq!(world.beams[0].rest_len, original);

    let mut empty = World::new();
    assert!(!empty.set_beam_rest_len(0, 1.0));
}

#[test]
fn a_broken_beam_accepts_a_rest_length_but_stays_broken() {
    let mut world = cube();
    world.beams[0].broken = true;
    assert!(world.set_beam_rest_len(0, 0.5));
    assert!(world.beams[0].broken);
    assert!((world.beams[0].rest_len - 0.5).abs() < 1e-12);
}
