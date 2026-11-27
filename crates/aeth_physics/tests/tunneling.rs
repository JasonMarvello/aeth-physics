//! Requirement 6: a fast node never ends a step below the ground.

use aeth_physics::{DVec3, Node, World};

const RADIUS: f64 = 0.5;
const START_CLEARANCE: f64 = 0.01;
const DOWNWARD_SPEED: f64 = 100.0;

#[test]
fn node_thrown_down_at_100_metres_per_second_cannot_tunnel() {
    let mut world = World::new();
    let start_y = RADIUS + START_CLEARANCE;
    let Some(node) = Node::at(DVec3::new(0.0, start_y, 0.0), 1.0) else {
        panic!("node construction failed");
    };
    world.add_node(
        node.with_radius(RADIUS)
            .with_velocity(DVec3::new(0.0, -DOWNWARD_SPEED, 0.0)),
    );

    let mut lowest = start_y;
    for step in 0..2000 {
        world.step_fixed();
        let y = world.nodes[0].pos.y;
        lowest = lowest.min(y);
        assert!(
            y >= RADIUS - 1e-12,
            "node ended step {step} below the ground: y = {y:.9}, floor = {RADIUS}"
        );
    }

    println!(
        "tunneling: lowest y {lowest:.9} m over 2000 steps, final y {:.9} m",
        world.nodes[0].pos.y
    );
    assert!(!world.has_nan(), "simulation produced non-finite values");
}
