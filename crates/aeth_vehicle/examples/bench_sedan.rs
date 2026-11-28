//! Throughput benchmark on the generated sedan chassis.
//!
//! The chassis is built with its lowest node 0.5 m above the ground, warmed up
//! for 1000 fixed steps and then timed for 4000 fixed steps.
//!
//! Run with: `cargo run --release -p aeth_vehicle --example bench_sedan`

use std::time::Instant;

use aeth_physics::{DVec3, DT};
use aeth_vehicle::sedan;

const DROP_CLEARANCE: f64 = 0.5;
const WARMUP_STEPS: usize = 1000;
const TIMED_STEPS: usize = 4000;

fn main() {
    let definition = sedan::definition();
    let Some(lowest) = definition.lowest_node_y() else {
        eprintln!("the sedan has no nodes");
        return;
    };
    let origin = DVec3::new(0.0, DROP_CLEARANCE - lowest, 0.0);
    let mut world = match definition.build(origin) {
        Ok(vehicle) => vehicle.world,
        Err(error) => {
            eprintln!("could not build the sedan: {error}");
            return;
        }
    };

    println!(
        "sedan: {} nodes, {} beams",
        world.node_count(),
        world.beam_count()
    );
    println!(
        "max_stable_dt: {:.4} ms, fixed dt: {:.4} ms, stable: {}",
        world.max_stable_dt() * 1000.0,
        DT * 1000.0,
        world.timestep_is_stable(DT)
    );

    for _ in 0..WARMUP_STEPS {
        world.step_fixed();
    }

    let start = Instant::now();
    for _ in 0..TIMED_STEPS {
        world.step_fixed();
    }
    let seconds = start.elapsed().as_secs_f64();
    let steps_per_second = TIMED_STEPS as f64 / seconds;

    println!(
        "warm-up: {WARMUP_STEPS} steps, then {TIMED_STEPS} timed steps in {seconds:.4} s ({:.3} us per step)",
        seconds * 1.0e6 / TIMED_STEPS as f64
    );
    println!("steps/s: {steps_per_second:.0}");
    println!(
        "post-run: has_nan = {}, max_node_speed = {:.3} m/s, max_strain = {:.4}, simulated {:.2} s",
        world.has_nan(),
        world.max_node_speed(),
        world.max_strain(),
        world.time
    );
}
