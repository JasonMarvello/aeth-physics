//! Determinism: two builds of the same document must be bit-identical.

use aeth_physics::DVec3;
use aeth_vehicle::VehicleDef;

const SEDAN_JSON: &str = include_str!("../../../vehicles/sedan.json");

fn build(origin: DVec3) -> aeth_physics::World {
    let def = match VehicleDef::from_json_str(SEDAN_JSON) {
        Ok(def) => def,
        Err(error) => panic!("the committed sedan.json does not load: {error}"),
    };
    match def.build(origin) {
        Ok(vehicle) => vehicle.world,
        Err(error) => panic!("the sedan does not build: {error}"),
    }
}

#[test]
fn two_builds_are_bit_identical() {
    let first = build(DVec3::new(0.1, 0.2, -0.3));
    let second = build(DVec3::new(0.1, 0.2, -0.3));

    assert_eq!(first.node_count(), second.node_count());
    assert_eq!(first.beam_count(), second.beam_count());

    for (index, (a, b)) in first.nodes.iter().zip(&second.nodes).enumerate() {
        for (axis, (left, right)) in [(a.pos.x, b.pos.x), (a.pos.y, b.pos.y), (a.pos.z, b.pos.z)]
            .into_iter()
            .enumerate()
        {
            assert_eq!(
                left.to_bits(),
                right.to_bits(),
                "node {index} axis {axis} differs: {left} vs {right}"
            );
        }
        assert_eq!(a.mass.to_bits(), b.mass.to_bits(), "node {index} mass");
        assert_eq!(
            a.friction.to_bits(),
            b.friction.to_bits(),
            "node {index} friction"
        );
        assert_eq!(
            a.radius.to_bits(),
            b.radius.to_bits(),
            "node {index} radius"
        );
    }

    for (index, (a, b)) in first.beams.iter().zip(&second.beams).enumerate() {
        assert_eq!(a.a, b.a, "beam {index} first endpoint");
        assert_eq!(a.b, b.b, "beam {index} second endpoint");
        assert_eq!(
            a.rest_len.to_bits(),
            b.rest_len.to_bits(),
            "beam {index} rest length differs: {} vs {}",
            a.rest_len,
            b.rest_len
        );
        assert_eq!(
            a.stiffness.to_bits(),
            b.stiffness.to_bits(),
            "beam {index} stiffness"
        );
    }
}

#[test]
fn stepping_the_same_world_twice_gives_the_same_state() {
    let mut first = build(DVec3::new(0.0, 0.25, 0.0));
    let mut second = build(DVec3::new(0.0, 0.25, 0.0));
    for _ in 0..400 {
        first.step_fixed();
        second.step_fixed();
    }
    for (index, (a, b)) in first.nodes.iter().zip(&second.nodes).enumerate() {
        assert_eq!(
            a.pos.x.to_bits(),
            b.pos.x.to_bits(),
            "node {index} diverged after 400 steps"
        );
        assert_eq!(a.pos.y.to_bits(), b.pos.y.to_bits(), "node {index} y");
        assert_eq!(a.pos.z.to_bits(), b.pos.z.to_bits(), "node {index} z");
    }
}
