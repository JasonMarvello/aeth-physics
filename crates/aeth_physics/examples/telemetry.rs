//! Prints simulation telemetry for the test cube dropped from 2 m.
//!
//! One row every 0.1 s of simulated time:
//! `time_s kinetic_J total_J max_speed_m_s min_y_m`.
//!
//! Run with: `cargo run --release -p aeth_physics --example telemetry`

use aeth_physics::build_test_cube;

const SIDE: f64 = 1.0;
const MASS: f64 = 100.0;
const STIFFNESS: f64 = 2.0e5;
const DAMPING: f64 = 200.0;
const DROP_HEIGHT: f64 = 2.0;
const DURATION: f64 = 3.0;
const REPORT_INTERVAL: f64 = 0.1;

fn main() {
    let mut world = match build_test_cube(SIDE, MASS, STIFFNESS, DAMPING) {
        Ok(world) => world,
        Err(error) => {
            eprintln!("could not build the test cube: {error}");
            return;
        }
    };
    for node in &mut world.nodes {
        node.pos.y += DROP_HEIGHT;
    }

    println!("   time_s   kinetic_J     total_J   max_speed   min_y_m");
    let mut next_report = REPORT_INTERVAL;
    while world.time < DURATION - 1e-9 {
        world.step_fixed();
        if world.time + 1e-12 >= next_report {
            println!(
                "{:>9.2} {:>11.3} {:>11.3} {:>11.3} {:>9.4}",
                world.time,
                world.kinetic_energy(),
                world.total_energy(),
                world.max_node_speed(),
                world.lowest_node_y()
            );
            next_report += REPORT_INTERVAL;
        }
    }
}
