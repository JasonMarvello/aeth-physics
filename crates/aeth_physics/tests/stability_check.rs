//! Amendment F: the timestep stability bound and beam input validation.

use aeth_physics::{build_test_cube, Beam, BeamError, DVec3, Node, World, DT};

#[test]
fn default_cube_is_stable_at_the_fixed_timestep() {
    let world = build_test_cube(1.0, 100.0, 2.0e5, 200.0).expect("cube parameters are valid");
    let limit = world.max_stable_dt();
    println!(
        "stability: max_stable_dt = {limit:.6} s ({:.3} ms), DT = {:.6} s ({:.3} ms)",
        limit * 1000.0,
        DT,
        DT * 1000.0
    );

    assert!(limit.is_finite(), "expected a finite stability bound");
    assert!(limit > DT, "bound {limit} is not above DT {DT}");
    assert!(world.timestep_is_stable(DT));
    assert!(world.timestep_is_stable(limit));
    assert!(!world.timestep_is_stable(limit * 1.001));
}

#[test]
fn very_stiff_cube_is_flagged_unstable() {
    let world = build_test_cube(1.0, 100.0, 1.0e9, 200.0).expect("cube parameters are valid");
    let limit = world.max_stable_dt();
    println!("stability: 1e9 N/m cube max_stable_dt = {limit:.9} s");
    assert!(
        !world.timestep_is_stable(DT),
        "1e9 N/m springs should not be stable at DT"
    );
}

#[test]
fn build_test_cube_rejects_bad_parameters() {
    let zero_side = build_test_cube(0.0, 100.0, 2.0e5, 200.0);
    assert!(
        matches!(
            zero_side,
            Err(BeamError::InvalidBuilderParameter {
                name: "side",
                value: 0.0
            })
        ),
        "expected an InvalidBuilderParameter error for side = 0, got {zero_side:?}"
    );

    let zero_mass = build_test_cube(1.0, 0.0, 2.0e5, 200.0);
    assert!(
        matches!(
            zero_mass,
            Err(BeamError::InvalidBuilderParameter {
                name: "total_mass",
                value: 0.0
            })
        ),
        "expected an InvalidBuilderParameter error for total_mass = 0, got {zero_mass:?}"
    );

    let nan_stiffness = build_test_cube(1.0, 100.0, f64::NAN, 200.0);
    assert!(
        matches!(
            nan_stiffness,
            Err(BeamError::InvalidBuilderParameter {
                name: "stiffness",
                ..
            })
        ),
        "expected an InvalidBuilderParameter error for NaN stiffness, got {nan_stiffness:?}"
    );
}

#[test]
fn empty_world_has_no_timestep_limit() {
    let world = World::new();
    assert!(world.max_stable_dt().is_infinite());
    assert!(world.timestep_is_stable(DT));
}

#[test]
fn add_beam_rejects_invalid_input() {
    let mut world = build_test_cube(1.0, 100.0, 2.0e5, 200.0).expect("cube parameters are valid");
    let before = world.beam_count();

    let infinite = f64::INFINITY;
    let base = Beam {
        a: 0,
        b: 1,
        rest_len: 1.0,
        stiffness: 2.0e5,
        damping: 200.0,
        yield_strain: infinite,
        break_strain: infinite,
        broken: false,
    };

    let bad_index = world.add_beam(Beam { b: 99, ..base });
    assert!(
        matches!(
            bad_index,
            Err(BeamError::IndexOutOfRange {
                index: 99,
                node_count: 8
            })
        ),
        "expected IndexOutOfRange for a missing node, got {bad_index:?}"
    );

    let self_loop = world.add_beam(Beam { b: 0, ..base });
    assert!(
        matches!(self_loop, Err(BeamError::SelfLoop(0))),
        "expected SelfLoop, got {self_loop:?}"
    );

    let zero_rest = world.add_beam(Beam {
        rest_len: 0.0,
        ..base
    });
    assert!(
        matches!(zero_rest, Err(BeamError::InvalidRestLength(_))),
        "expected InvalidRestLength, got {zero_rest:?}"
    );

    let bad_yield = world.add_beam(Beam {
        yield_strain: f64::NAN,
        ..base
    });
    assert!(
        matches!(bad_yield, Err(BeamError::InvalidYieldStrain(_))),
        "expected InvalidYieldStrain, got {bad_yield:?}"
    );

    let negative_stiffness = world.add_beam(Beam {
        stiffness: -1.0,
        ..base
    });
    assert!(
        matches!(negative_stiffness, Err(BeamError::InvalidStiffness(_))),
        "expected InvalidStiffness, got {negative_stiffness:?}"
    );

    assert_eq!(
        world.beam_count(),
        before,
        "a rejected beam was stored anyway"
    );

    let accepted = world.add_beam(base);
    assert!(accepted.is_ok(), "valid beam was rejected: {accepted:?}");
    assert_eq!(world.beam_count(), before + 1);
}

#[test]
fn build_test_cube_has_the_documented_truss() {
    let mut world = build_test_cube(2.0, 80.0, 1.0e5, 100.0).expect("cube parameters are valid");
    assert_eq!(world.node_count(), 8, "cube must have 8 nodes");
    assert_eq!(world.beam_count(), 28, "cube must have 28 beams");

    // 12 edges + 12 face diagonals + 4 space diagonals, classified by length.
    let side = 2.0;
    let mut edges = 0;
    let mut face_diagonals = 0;
    let mut space_diagonals = 0;
    for beam in &world.beams {
        let actual = (world.nodes[beam.b].pos - world.nodes[beam.a].pos).length();
        if (actual - side).abs() < 1e-9 {
            edges += 1;
        } else if (actual - side * 2.0_f64.sqrt()).abs() < 1e-9 {
            face_diagonals += 1;
        } else if (actual - side * 3.0_f64.sqrt()).abs() < 1e-9 {
            space_diagonals += 1;
        }
    }
    assert_eq!(edges, 12, "expected 12 edges");
    assert_eq!(face_diagonals, 12, "expected 12 face diagonals");
    assert_eq!(space_diagonals, 4, "expected 4 space diagonals");

    // Bottom face rests on the ground and mass is split evenly.
    assert!(world.lowest_node_y().abs() < 1e-12);
    assert!(world
        .nodes
        .iter()
        .all(|node| (node.mass - 10.0).abs() < 1e-12));

    let index = world.add_node(Node::at(DVec3::new(0.0, 5.0, 0.0), 1.0).expect("valid node"));
    assert_eq!(index, 8);
}
