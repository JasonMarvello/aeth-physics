//! Drop test: the sedan chassis dropped from 0.5 m must settle back into its
//! own shape.
//!
//! The measured numbers are printed rather than only asserted, so a run with
//! `--nocapture` shows the actual margins.

use aeth_physics::{DVec3, World, DT};
use aeth_vehicle::{BeamDef, NodeDef, VehicleDef};

/// The file the game embeds.
const SEDAN_JSON: &str = include_str!("../../../vehicles/sedan.json");
/// Height of the lowest node above the ground when the drop starts, in metres.
const DROP_HEIGHT: f64 = 0.5;
/// Simulated time the chassis is allowed to settle, in seconds.
const SETTLE_SECONDS: f64 = 4.0;

fn sedan() -> VehicleDef {
    match VehicleDef::from_json_str(SEDAN_JSON) {
        Ok(def) => def,
        Err(error) => panic!("the committed sedan.json does not load: {error}"),
    }
}

/// The chassis lattice alone.
///
/// Dropping the whole car lets the wheels take the load, which is a different
/// test (`driving.rs`); this one is about the lattice settling in its own shape.
fn chassis_only(def: VehicleDef) -> VehicleDef {
    let nodes: Vec<NodeDef> = def
        .nodes
        .iter()
        .filter(|node| node.name.starts_with('x'))
        .cloned()
        .collect();
    let beams: Vec<BeamDef> = def
        .beams
        .iter()
        .filter(|beam| beam.a.starts_with('x') && beam.b.starts_with('x'))
        .cloned()
        .collect();
    VehicleDef {
        nodes,
        beams,
        wheels: Vec::new(),
        ..def
    }
}

/// Axis-aligned bounding box size of every node, in metres.
fn extents(world: &World) -> DVec3 {
    let mut min = DVec3::splat(f64::INFINITY);
    let mut max = DVec3::splat(f64::NEG_INFINITY);
    for node in &world.nodes {
        min = min.min(node.pos);
        max = max.max(node.pos);
    }
    max - min
}

/// One axis of `value`: 0 is x, 1 is y, anything else is z.
fn axis(value: DVec3, axis: usize) -> f64 {
    match axis {
        0 => value.x,
        1 => value.y,
        _ => value.z,
    }
}

/// Name of one axis for the printed report.
fn axis_name(axis: usize) -> &'static str {
    match axis {
        0 => "length (x)",
        1 => "height (y)",
        _ => "width  (z)",
    }
}

#[test]
fn the_sedan_settles_without_deforming() {
    let def = chassis_only(sedan());
    assert_eq!(def.nodes.len(), 45);
    assert_eq!(def.beams.len(), 296);
    let Some(lowest) = def.lowest_node_y() else {
        panic!("the sedan has no nodes");
    };
    let origin = DVec3::new(0.0, DROP_HEIGHT - lowest, 0.0);
    let mut world = match def.build(origin) {
        Ok(vehicle) => vehicle.world,
        Err(error) => panic!("the sedan does not build: {error}"),
    };

    let start_extents = extents(&world);
    let start_lowest = world.lowest_node_y();

    let steps = (SETTLE_SECONDS / DT).round() as usize;
    for _ in 0..steps {
        world.step_fixed();
    }

    let end_extents = extents(&world);
    let end_lowest = world.lowest_node_y();
    let max_speed = world.max_node_speed();
    let max_strain = world.max_strain();
    let broken = world.broken_beam_count();

    // The ground contact height of the lowest node is the plane plus its own
    // radius; a node can never settle below that.
    let Some(mut lowest_node) = world.nodes.first() else {
        panic!("the world lost its nodes");
    };
    for node in world.nodes.iter().skip(1) {
        if node.pos.y < lowest_node.pos.y {
            lowest_node = node;
        }
    }
    let contact_height = world.ground_y + lowest_node.radius;

    println!("sedan drop test: {SETTLE_SECONDS} s ({steps} fixed steps)");
    println!(
        "  nodes {} | beams {} | broken {}",
        world.node_count(),
        world.beam_count(),
        broken
    );
    println!("  max node speed    {max_speed:.6} m/s");
    println!(
        "  max |strain|      {max_strain:.6} ({:.3} %)",
        max_strain * 100.0
    );
    println!(
        "  lowest node       {end_lowest:.5} m (contact height {contact_height:.5} m, started at {start_lowest:.5} m)"
    );
    for axis_index in 0..3 {
        let before = axis(start_extents, axis_index);
        let after = axis(end_extents, axis_index);
        println!(
            "  bbox {} {before:.4} m -> {after:.4} m ({:+.3} %)",
            axis_name(axis_index),
            (after - before) / before * 100.0
        );
    }

    assert!(
        (start_lowest - DROP_HEIGHT).abs() < 1e-9,
        "the drop must start at {DROP_HEIGHT} m"
    );
    assert!(!world.has_nan(), "the drop produced non-finite values");
    assert!(
        max_speed < 0.01,
        "the chassis is still moving at {max_speed:.6} m/s after {SETTLE_SECONDS} s"
    );
    assert!(
        max_strain < 0.01,
        "the settled chassis strains {max_strain:.6}, above the 1 % limit"
    );
    assert_eq!(broken, 0, "beams broke in a 0.5 m drop");
    assert!(
        (end_lowest - contact_height).abs() <= 0.01,
        "the lowest node ({end_lowest:.5} m) is not within 1 cm of the contact height ({contact_height:.5} m)"
    );
    for axis_index in 0..3 {
        let before = axis(start_extents, axis_index);
        let after = axis(end_extents, axis_index);
        let change = (after - before).abs() / before;
        assert!(
            change <= 0.02,
            "the {} changed by {:.3} %, above the 2 % limit",
            axis_name(axis_index),
            change * 100.0
        );
    }
}
