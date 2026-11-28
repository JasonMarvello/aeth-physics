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
fn the_sedan_has_forty_five_nodes_and_two_hundred_ninety_six_beams() {
    let def = sedan::definition();
    assert_eq!(def.nodes.len(), 45);
    // 96 edges + 136 face diagonals + 64 space diagonals.
    assert_eq!(def.beams.len(), 296);

    let frame = def
        .beams
        .iter()
        .filter(|beam| beam.beam_type == sedan::FRAME_ID)
        .count();
    let brace = def
        .beams
        .iter()
        .filter(|beam| beam.beam_type == sedan::BRACE_ID)
        .count();
    assert_eq!(frame, 96, "12 edges per cell, de-duplicated");
    assert_eq!(brace, 200, "136 face diagonals + 64 space diagonals");
    assert_eq!(frame + brace, def.beams.len());
}

#[test]
fn the_node_masses_sum_to_exactly_one_thousand_kilograms() {
    let def = sedan::definition();
    let total: f64 = def.nodes.iter().map(|node| node.mass).sum();
    assert_eq!(total, 1000.0, "masses must normalise to exactly 1000 kg");
    assert!(def.nodes.iter().all(|node| node.mass > 0.0));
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
    assert_eq!(def.lowest_node_y(), Some(0.25));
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
