//! Requirement 1: a node dropped from 1 m reaches the ground at about 0.4515 s.

use aeth_physics::{DVec3, Node, World, DT};

const GRAVITY: f64 = 9.81;

#[test]
fn single_node_falls_one_metre_in_about_half_a_second() {
    let mut world = World::new();
    let Some(node) = Node::at(DVec3::new(0.0, 1.0, 0.0), 1.0) else {
        panic!("node construction failed");
    };
    world.add_node(node);

    let analytic = (2.0 / GRAVITY).sqrt();
    let mut elapsed = 0.0;
    while elapsed < 2.0 {
        world.step_fixed();
        elapsed += DT;
        if world.nodes[0].pos.y <= 0.0 {
            break;
        }
    }

    let error = (elapsed - analytic).abs() / analytic;
    println!(
        "free fall: landed after {elapsed:.6} s (analytic {analytic:.6} s, error {:.4} %)",
        error * 100.0
    );

    assert!(
        world.nodes[0].pos.y <= 0.0,
        "node never reached the ground within 2 s"
    );
    assert!(
        error < 0.01,
        "free-fall time {elapsed:.6} s is more than 1 % away from {analytic:.6} s"
    );
}
