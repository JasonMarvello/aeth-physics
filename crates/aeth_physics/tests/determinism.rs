//! Requirement 4: two identical runs produce bit-identical state.

use aeth_physics::{build_test_cube, World};

fn dropped_cube() -> World {
    let mut world = build_test_cube(1.0, 100.0, 2.0e5, 200.0).expect("cube parameters are valid");
    for node in &mut world.nodes {
        node.pos.y += 2.0;
    }
    world
}

#[test]
fn identical_runs_are_bit_identical() {
    let mut a = dropped_cube();
    let mut b = dropped_cube();

    for _ in 0..4000 {
        a.step_fixed();
        b.step_fixed();
    }

    assert_eq!(
        a.time.to_bits(),
        b.time.to_bits(),
        "simulated time diverged"
    );
    for (index, (na, nb)) in a.nodes.iter().zip(b.nodes.iter()).enumerate() {
        for (axis, (va, vb)) in [
            (na.pos.x, nb.pos.x),
            (na.pos.y, nb.pos.y),
            (na.pos.z, nb.pos.z),
            (na.vel.x, nb.vel.x),
            (na.vel.y, nb.vel.y),
            (na.vel.z, nb.vel.z),
        ]
        .iter()
        .enumerate()
        {
            assert_eq!(
                va.to_bits(),
                vb.to_bits(),
                "node {index} component {axis} diverged: {va} vs {vb}"
            );
        }
    }
    for (index, (ba, bb)) in a.beams.iter().zip(b.beams.iter()).enumerate() {
        assert_eq!(
            ba.rest_len.to_bits(),
            bb.rest_len.to_bits(),
            "beam {index} rest length diverged"
        );
        assert_eq!(ba.broken, bb.broken, "beam {index} break state diverged");
    }

    println!("determinism: 4000 steps, all node state and beam state bit-identical");
}
