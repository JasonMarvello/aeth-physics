//! Writes `vehicles/sedan.json` from the generator in [`aeth_vehicle::sedan`].
//!
//! Run from the repository root:
//!
//! ```sh
//! cargo run -p aeth_vehicle --example gen_sedan
//! ```

fn main() {
    let definition = aeth_vehicle::sedan::definition();
    let json = match aeth_vehicle::sedan::json() {
        Ok(json) => json,
        Err(error) => {
            eprintln!("could not serialise the sedan: {error}");
            std::process::exit(1);
        }
    };

    let path = "vehicles/sedan.json";
    if let Err(error) = std::fs::write(path, json.as_bytes()) {
        eprintln!("could not write {path}: {error}");
        std::process::exit(1);
    }

    println!(
        "wrote {path}: {} nodes, {} beams, {} bytes",
        definition.nodes.len(),
        definition.beams.len(),
        json.len()
    );
}
