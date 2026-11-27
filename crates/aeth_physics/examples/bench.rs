//! Solver throughput benchmark on a 300 node / 1000 beam lattice.
//!
//! The mesh is a 10 x 10 x 3 grid of nodes resting on the ground (bottom layer
//! fixed) joined by its axis edges and face diagonals, thinned to exactly 1000
//! beams. After a 0.5 s warm-up the solver runs 3 s of simulated time and the
//! wall-clock steps per second are reported.
//!
//! Run with: `cargo run --release -p aeth_physics --example bench`

use std::time::Instant;

use aeth_physics::{DVec3, Node, World};

const NX: usize = 10;
const NY: usize = 10;
const NZ: usize = 3;
const SPACING: f64 = 0.2;
const NODE_MASS: f64 = 10.0;
const STIFFNESS: f64 = 2.0e5;
const DAMPING: f64 = 200.0;
const TARGET_NODES: usize = 300;
const TARGET_BEAMS: usize = 1000;
const WARMUP_STEPS: usize = 1000;
const TIMED_STEPS: usize = 6000;
const TARGET_STEPS_PER_SECOND: f64 = 20_000.0;

fn main() {
    let mut world = World::new();

    for layer in 0..NZ {
        for row in 0..NY {
            for column in 0..NX {
                let pos = DVec3::new(
                    column as f64 * SPACING,
                    layer as f64 * SPACING,
                    row as f64 * SPACING,
                );
                let Some(node) = Node::at(pos, NODE_MASS) else {
                    eprintln!("could not build node at {pos:?}");
                    return;
                };
                let node = if layer == 0 { node.pinned() } else { node };
                world.add_node(node);
            }
        }
    }
    if world.node_count() != TARGET_NODES {
        eprintln!(
            "mesh has {} nodes, expected {TARGET_NODES}",
            world.node_count()
        );
        return;
    }

    // Candidate beams: every pair no farther apart than a face diagonal, emitted
    // in a fixed index order so the mesh is identical on every run.
    let node_count = world.node_count();
    let max_length = SPACING * 2.0_f64.sqrt() * (1.0 + 1e-9);
    let mut candidates: Vec<(usize, usize)> = Vec::new();
    for a in 0..node_count {
        for b in (a + 1)..node_count {
            let delta = world.nodes[b].pos - world.nodes[a].pos;
            if delta.length() <= max_length {
                candidates.push((a, b));
            }
        }
    }
    if candidates.len() < TARGET_BEAMS {
        eprintln!(
            "mesh has only {} candidate beams, need {TARGET_BEAMS}",
            candidates.len()
        );
        return;
    }

    // Stratified thinning keeps the chosen beams spread over the whole mesh
    // instead of clustered at the lowest indices, and yields exactly
    // TARGET_BEAMS beams because every bucket gets at least one slot.
    let total = candidates.len();
    let mut chosen: Vec<(usize, usize)> = Vec::with_capacity(TARGET_BEAMS);
    for (slot, &(a, b)) in candidates.iter().enumerate() {
        let bucket = slot * TARGET_BEAMS / total;
        let previous_bucket = slot.saturating_sub(1) * TARGET_BEAMS / total;
        if slot == 0 || bucket != previous_bucket {
            chosen.push((a, b));
        }
    }

    for &(a, b) in &chosen {
        let connected = world
            .connect(a, b, STIFFNESS, DAMPING, f64::INFINITY, f64::INFINITY)
            .is_ok();
        if !connected {
            eprintln!("beam {a}-{b} was rejected");
            return;
        }
    }

    println!(
        "mesh: {} nodes, {} beams ({} candidates)",
        world.node_count(),
        world.beam_count(),
        candidates.len()
    );
    println!(
        "max_stable_dt: {:.4} ms, fixed dt: {:.4} ms",
        world.max_stable_dt() * 1000.0,
        aeth_physics::DT * 1000.0
    );

    for _ in 0..WARMUP_STEPS {
        world.step_fixed();
    }
    let simulated_warmup = world.time;

    let start = Instant::now();
    for _ in 0..TIMED_STEPS {
        world.step_fixed();
    }
    let elapsed = start.elapsed();
    let seconds = elapsed.as_secs_f64();
    let steps_per_second = TIMED_STEPS as f64 / seconds;

    println!(
        "warm-up: {WARMUP_STEPS} steps ({simulated_warmup:.2} s simulated), then {TIMED_STEPS} timed steps"
    );
    println!(
        "timed: {TIMED_STEPS} steps in {seconds:.4} s ({:.3} us per step)",
        seconds * 1.0e6 / TIMED_STEPS as f64
    );
    println!("steps/s: {steps_per_second:.0}");
    println!(
        "post-run: has_nan = {}, max_node_speed = {:.3} m/s, simulated {:.2} s",
        world.has_nan(),
        world.max_node_speed(),
        world.time
    );

    if world.has_nan() {
        println!("result: INVALID - the simulation produced non-finite values");
    } else if steps_per_second >= TARGET_STEPS_PER_SECOND {
        println!(
            "result: VALID - {steps_per_second:.0} steps/s is at or above the {TARGET_STEPS_PER_SECOND:.0} steps/s target"
        );
    } else {
        println!(
            "result: BELOW TARGET - {steps_per_second:.0} steps/s is under {TARGET_STEPS_PER_SECOND:.0} steps/s"
        );
    }
}
