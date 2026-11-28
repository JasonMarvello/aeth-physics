//! The committed `vehicles/sedan.json` must match the generator exactly.

use aeth_vehicle::{sedan, VehicleDef};

/// The file the game embeds and the generator writes.
const SEDAN_JSON: &str = include_str!("../../../vehicles/sedan.json");

#[test]
fn the_committed_file_matches_the_generator_byte_for_byte() {
    let generated = match sedan::json() {
        Ok(json) => json,
        Err(error) => panic!("could not serialise the sedan: {error}"),
    };
    assert_eq!(
        generated, SEDAN_JSON,
        "vehicles/sedan.json drifted from aeth_vehicle::sedan::definition(); \
         run `cargo run -p aeth_vehicle --example gen_sedan`"
    );
    assert_eq!(generated.len(), SEDAN_JSON.len());
}

#[test]
fn the_sedan_has_one_hundred_nine_nodes_and_four_hundred_thirty_six_beams() {
    let def = sedan::definition();
    // 45 chassis lattice + 4 wheels of (mount, rack, knuckle, hub, 12 ring).
    assert_eq!(def.nodes.len(), 109);
    assert_eq!(def.beams.len(), 436);

    let count = |id: &str| def.beams.iter().filter(|beam| beam.beam_type == id).count();
    assert_eq!(
        count(sedan::FRAME_ID),
        128,
        "96 edges + 32 mount and rack stays"
    );
    assert_eq!(count(sedan::BRACE_ID), 200, "136 face + 64 space diagonals");
    assert_eq!(count(sedan::TYRE_ID), 96, "4 x (12 ring + 12 spokes)");
    assert_eq!(count(sedan::SUSPENSION_ID), 4);
    assert_eq!(count(sedan::STEER_ID), 8, "4 arms + 4 tie rods");
    assert_eq!(def.wheels.len(), 4);

    for wheel in &def.wheels {
        assert_eq!(wheel.ring.len(), sedan::RING_NODES);
        assert!((wheel.radius - sedan::TYRE_RADIUS).abs() < 1e-12);
        assert_eq!(wheel.steerable, wheel.name.starts_with("front"));
    }
    // The beam types not used by the chassis are exactly the three new ones.
    for id in [sedan::FRAME_ID, sedan::BRACE_ID] {
        assert!(def.beam_types.contains_key(id));
    }
    assert_eq!(def.beam_types.len(), 5);
}

#[test]
fn the_node_masses_sum_to_the_expected_total() {
    let def = sedan::definition();
    let total: f64 = def.nodes.iter().map(|node| node.mass).sum();
    let wheel_mass = sedan::MOUNT_MASS
        + sedan::RACK_MASS
        + sedan::KNUCKLE_MASS
        + sedan::HUB_MASS
        + sedan::RING_MASS * sedan::RING_NODES as f64;
    assert_eq!(
        total,
        1000.0 + 4.0 * wheel_mass,
        "the chassis still sums to 1000 kg"
    );
    assert!(def.nodes.iter().all(|node| node.mass > 0.0));

    let chassis: f64 = def
        .nodes
        .iter()
        .filter(|node| node.name.starts_with('x'))
        .map(|node| node.mass)
        .sum();
    assert_eq!(chassis, 1000.0, "the lattice alone must stay at 1000 kg");
}

#[test]
fn the_front_stations_carry_the_engine_mass() {
    let def = sedan::definition();
    let mass_at = |x: f64| {
        def.nodes
            .iter()
            .find(|node| node.pos[0] == x && node.pos[1] == 0.75 && node.pos[2] == 0.0)
            .map(|node| node.mass)
    };
    let middle = match mass_at(0.0) {
        Some(mass) => mass,
        None => panic!("no node at the centre station"),
    };
    for x in [1.0, 2.0] {
        let front = match mass_at(x) {
            Some(mass) => mass,
            None => panic!("no node at x = {x}"),
        };
        assert!(
            (front / middle - sedan::ENGINE_MASS_FACTOR).abs() < 1e-5,
            "front station {x} mass {front} is not {} x the middle station {middle}",
            sedan::ENGINE_MASS_FACTOR
        );
    }
    for x in [-1.0, -2.0] {
        let rear = match mass_at(x) {
            Some(mass) => mass,
            None => panic!("no node at x = {x}"),
        };
        assert!(
            (rear / middle - 1.0).abs() < 1e-5,
            "rear station {x} mass {rear} is not 1 x the middle station {middle}"
        );
    }
}

#[test]
fn positions_sit_on_the_rounding_grid() {
    let def = sedan::definition();
    let factor = 10.0_f64.powi(sedan::DECIMALS);
    for node in &def.nodes {
        for value in node.pos {
            assert_eq!(
                (value * factor).round() / factor,
                value,
                "node {} position {value} is not rounded to {} decimals",
                node.name,
                sedan::DECIMALS
            );
        }
    }
    // The lowest point is the bottom of a tyre ring, not the chassis floor.
    let lowest = match def.lowest_node_y() {
        Some(lowest) => lowest,
        None => panic!("the sedan has no nodes"),
    };
    assert!((lowest - (sedan::HUB_HEIGHT - sedan::TYRE_RADIUS)).abs() < 1e-9);
}

#[test]
fn the_committed_file_loads_and_builds() {
    let def = match VehicleDef::from_json_str(SEDAN_JSON) {
        Ok(def) => def,
        Err(error) => panic!("the committed sedan.json does not load: {error}"),
    };
    assert_eq!(def.name, "sedan");
    let vehicle = match def.build(aeth_physics::DVec3::ZERO) {
        Ok(vehicle) => vehicle,
        Err(error) => panic!("the committed sedan.json does not build: {error}"),
    };
    assert_eq!(vehicle.world.node_count(), def.nodes.len());
    assert_eq!(vehicle.world.beam_count(), def.beams.len());
    assert_eq!(vehicle.node_names.len(), def.nodes.len());
    for (name, node) in vehicle.node_names.iter().zip(&def.nodes) {
        assert_eq!(name, &node.name);
    }
}
