//! Requirement 3: a sliding cube stops after about v^2 / (2 * mu * g) metres.

use aeth_physics::{build_test_cube, DVec3};

const MU: f64 = 0.8;
const SPEED: f64 = 5.0;
const GRAVITY: f64 = 9.81;

fn centre_x(world: &aeth_physics::World) -> f64 {
    let sum: f64 = world.nodes.iter().map(|node| node.pos.x).sum();
    sum / world.nodes.len() as f64
}

#[test]
fn sliding_cube_travels_the_coulomb_distance_and_does_not_tip() {
    let mut world = build_test_cube(1.0, 100.0, 2.0e5, 200.0).expect("cube parameters are valid");
    let top_layer: Vec<usize> = world
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, node)| node.pos.y > 0.5)
        .map(|(index, _)| index)
        .collect();

    for node in &mut world.nodes {
        node.vel = DVec3::new(SPEED, 0.0, 0.0);
        node.friction = MU;
    }

    let start = centre_x(&world);
    let mut stopped_at: Option<f64> = None;
    while world.time < 10.0 - 1e-9 {
        world.step_fixed();
        if world.max_node_speed() < 1e-3 {
            stopped_at = Some(world.time);
            break;
        }
    }

    let distance = centre_x(&world) - start;
    let expected = SPEED * SPEED / (2.0 * MU * GRAVITY);
    println!(
        "friction: stopped after {:?} s, slid {distance:.4} m, expected {expected:.4} m, error {:.2} %",
        stopped_at,
        (distance - expected).abs() / expected * 100.0
    );

    assert!(stopped_at.is_some(), "cube was still moving after 10 s");
    assert!(
        (distance - expected).abs() / expected < 0.10,
        "slid {distance:.4} m, more than 10 % away from {expected:.4} m"
    );

    for index in top_layer {
        let y = world.nodes[index].pos.y;
        assert!(
            y > 0.9,
            "top node {index} dropped to y = {y:.4}, the cube tipped"
        );
    }
    assert!(!world.has_nan(), "simulation produced non-finite values");
}
