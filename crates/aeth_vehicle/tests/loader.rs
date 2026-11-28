//! Loader and validation coverage: every rejection the format promises, plus
//! the round trip and the translation applied by `build`.

use aeth_physics::DVec3;
use aeth_vehicle::{VehicleDef, VehicleError};

/// One beam type with no plastic flow and no breaking.
const FRAME: &str = r#""frame": { "stiffness": 1000.0, "damping": 10.0, "yield_strain": null, "break_strain": null }"#;

fn node(name: &str, pos: [f64; 3], mass: &str, friction: &str, radius: &str) -> String {
    format!(
        r#"{{ "name": "{name}", "pos": [{}, {}, {}], "mass": {mass}, "friction": {friction}, "radius": {radius} }}"#,
        pos[0], pos[1], pos[2]
    )
}

fn beam(a: &str, b: &str, beam_type: &str) -> String {
    format!(r#"{{ "a": "{a}", "b": "{b}", "type": "{beam_type}" }}"#)
}

fn document(nodes: &[String], beams: &[String]) -> String {
    format!(
        r#"{{ "name": "test", "version": 1, "beam_types": {{ {FRAME} }}, "nodes": [{}], "beams": [{}] }}"#,
        nodes.join(", "),
        beams.join(", ")
    )
}

/// Two nodes one metre apart on the `y` axis, joined by one elastic beam.
fn base_document() -> String {
    document(
        &[
            node("a", [0.0, 0.0, 0.0], "1.0", "0.5", "0.01"),
            node("b", [0.0, 1.0, 0.0], "1.0", "0.5", "0.01"),
        ],
        &[beam("a", "b", "frame")],
    )
}

fn base_definition() -> VehicleDef {
    match VehicleDef::from_json_str(&base_document()) {
        Ok(def) => def,
        Err(error) => panic!("the base document must be valid: {error}"),
    }
}

fn expect_error(json: &str) -> VehicleError {
    match VehicleDef::from_json_str(json) {
        Ok(def) => panic!("the document was accepted: {def:?}"),
        Err(error) => error,
    }
}

#[test]
fn a_minimal_document_loads_and_builds() {
    let def = base_definition();
    assert_eq!(def.name, "test");
    assert_eq!(def.version, 1);
    assert_eq!(def.nodes.len(), 2);
    assert_eq!(def.beams.len(), 1);

    let vehicle = match def.build(DVec3::ZERO) {
        Ok(vehicle) => vehicle,
        Err(error) => panic!("build failed: {error}"),
    };
    assert_eq!(vehicle.name, "test");
    assert_eq!(vehicle.version, 1);
    assert_eq!(vehicle.node_names, vec!["a".to_owned(), "b".to_owned()]);
    assert_eq!(vehicle.world.node_count(), 2);
    assert_eq!(vehicle.world.beam_count(), 1);

    let first = vehicle.world.nodes[0];
    assert!((first.pos - DVec3::ZERO).length() < 1e-12);
    assert!((first.mass - 1.0).abs() < 1e-12);
    assert!((first.friction - 0.5).abs() < 1e-12);
    assert!((first.radius - 0.01).abs() < 1e-12);

    // The rest length comes from the node positions, not the document.
    assert!((vehicle.world.beams[0].rest_len - 1.0).abs() < 1e-12);
    assert!(vehicle.world.beams[0].yield_strain.is_infinite());
    assert!(vehicle.world.beams[0].break_strain.is_infinite());
}

#[test]
fn build_translates_by_the_origin() {
    let vehicle = match base_definition().build(DVec3::new(1.0, 2.0, 3.0)) {
        Ok(vehicle) => vehicle,
        Err(error) => panic!("build failed: {error}"),
    };
    assert!((vehicle.world.nodes[0].pos - DVec3::new(1.0, 2.0, 3.0)).length() < 1e-12);
    assert!((vehicle.world.nodes[1].pos - DVec3::new(1.0, 3.0, 3.0)).length() < 1e-12);
    // Translation alone must not change any length.
    assert!((vehicle.world.beams[0].rest_len - 1.0).abs() < 1e-12);
}

#[test]
fn round_trip_preserves_the_definition() {
    let def = base_definition();
    let text = match def.to_json_string() {
        Ok(text) => text,
        Err(error) => panic!("serialising failed: {error}"),
    };
    let again = match VehicleDef::from_json_str(&text) {
        Ok(def) => def,
        Err(error) => panic!("the serialised document must load: {error}"),
    };
    assert_eq!(def, again);
}

#[test]
fn a_trailing_newline_makes_the_serialised_form_stable() {
    let text = match base_definition().to_json_string() {
        Ok(text) => text,
        Err(error) => panic!("serialising failed: {error}"),
    };
    assert!(
        text.ends_with("}\n"),
        "serialised text must end with a newline"
    );
}

#[test]
fn bad_json_is_rejected() {
    let error = expect_error("this is not json");
    assert!(matches!(error, VehicleError::Json(_)), "got {error:?}");
}

#[test]
fn a_missing_required_field_is_rejected() {
    let json = base_document().replace(r#""mass": 1.0, "#, "");
    let error = expect_error(&json);
    assert!(matches!(error, VehicleError::Json(_)), "got {error:?}");
}

#[test]
fn unknown_fields_are_rejected() {
    let root = base_document().replace(r#""name": "test","#, r#""name": "test", "extra": 1,"#);
    assert!(matches!(expect_error(&root), VehicleError::Json(_)));

    let nested = base_document().replace(r#""mass": 1.0,"#, r#""mass": 1.0, "wobble": 2,"#);
    assert!(matches!(expect_error(&nested), VehicleError::Json(_)));
}

#[test]
fn unsupported_version_is_rejected() {
    let json = base_document().replace(r#""version": 1,"#, r#""version": 2,"#);
    let error = expect_error(&json);
    assert!(
        matches!(
            error,
            VehicleError::UnsupportedVersion {
                found: 2,
                supported: 1
            }
        ),
        "got {error:?}"
    );
}

#[test]
fn an_empty_node_list_is_rejected() {
    let error = expect_error(&document(&[], &[]));
    assert!(matches!(error, VehicleError::NoNodes), "got {error:?}");
}

#[test]
fn a_duplicate_node_name_is_rejected() {
    let json = document(
        &[
            node("a", [0.0, 0.0, 0.0], "1.0", "0.5", "0.01"),
            node("a", [0.0, 1.0, 0.0], "1.0", "0.5", "0.01"),
        ],
        &[],
    );
    let error = expect_error(&json);
    assert!(
        matches!(error, VehicleError::DuplicateNodeName(ref name) if name == "a"),
        "got {error:?}"
    );
}

#[test]
fn an_unknown_node_in_a_beam_is_rejected() {
    let json = document(
        &[node("a", [0.0, 0.0, 0.0], "1.0", "0.5", "0.01")],
        &[beam("a", "missing", "frame")],
    );
    let error = expect_error(&json);
    assert!(
        matches!(error, VehicleError::UnknownNode { name: ref unknown, .. } if unknown == "missing"),
        "got {error:?}"
    );
}

#[test]
fn an_unknown_beam_type_is_rejected() {
    let json = base_document().replace(r#""type": "frame""#, r#""type": "wing""#);
    let error = expect_error(&json);
    assert!(
        matches!(error, VehicleError::UnknownBeamType { id: ref unknown, .. } if unknown == "wing"),
        "got {error:?}"
    );
}

#[test]
fn a_self_loop_beam_is_rejected() {
    let json = document(
        &[node("a", [0.0, 0.0, 0.0], "1.0", "0.5", "0.01")],
        &[beam("a", "a", "frame")],
    );
    let error = expect_error(&json);
    assert!(
        matches!(error, VehicleError::SelfLoop { node: ref name, .. } if name == "a"),
        "got {error:?}"
    );
}

#[test]
fn a_duplicate_beam_is_rejected_in_both_orders() {
    for (first, second) in [("a", "b"), ("b", "a")] {
        let json = document(
            &[
                node("a", [0.0, 0.0, 0.0], "1.0", "0.5", "0.01"),
                node("b", [0.0, 1.0, 0.0], "1.0", "0.5", "0.01"),
            ],
            &[beam(first, second, "frame"), beam("a", "b", "frame")],
        );
        let error = expect_error(&json);
        assert!(
            matches!(error, VehicleError::DuplicateBeam { .. }),
            "got {error:?}"
        );
    }
}

#[test]
fn a_zero_mass_is_rejected() {
    let json = base_document().replace(r#""mass": 1.0,"#, r#""mass": 0.0,"#);
    let error = expect_error(&json);
    assert!(
        matches!(error, VehicleError::InvalidMass { value: 0.0, .. }),
        "got {error:?}"
    );
}

#[test]
fn a_negative_mass_is_rejected() {
    let json = base_document().replace(r#""mass": 1.0,"#, r#""mass": -2.0,"#);
    let error = expect_error(&json);
    assert!(
        matches!(error, VehicleError::InvalidMass { value: -2.0, .. }),
        "got {error:?}"
    );
}

#[test]
fn a_nan_mass_is_rejected() {
    // JSON has no NaN literal, so this is checked on an in-memory definition.
    let mut def = base_definition();
    def.nodes[0].mass = f64::NAN;
    let error = match def.validate() {
        Ok(()) => panic!("a NaN mass was accepted"),
        Err(error) => error,
    };
    assert!(
        matches!(error, VehicleError::InvalidMass { ref node, .. } if node == "a"),
        "got {error:?}"
    );
    assert!(matches!(
        def.build(DVec3::ZERO),
        Err(VehicleError::InvalidMass { .. })
    ));
}

#[test]
fn a_non_finite_position_is_rejected() {
    let mut def = base_definition();
    def.nodes[1].pos[1] = f64::INFINITY;
    let error = match def.validate() {
        Ok(()) => panic!("an infinite position was accepted"),
        Err(error) => error,
    };
    assert!(
        matches!(error, VehicleError::InvalidPosition { ref node } if node == "b"),
        "got {error:?}"
    );

    // A non-finite origin is rejected by build even for a valid definition.
    let valid = base_definition();
    let error = match valid.build(DVec3::new(f64::NAN, 0.0, 0.0)) {
        Ok(_) => panic!("a NaN origin was accepted"),
        Err(error) => error,
    };
    assert!(
        matches!(error, VehicleError::InvalidPosition { ref node } if node == "a"),
        "got {error:?}"
    );
}

#[test]
fn a_negative_friction_is_rejected() {
    let json = base_document().replace(r#""friction": 0.5,"#, r#""friction": -0.1,"#);
    let error = expect_error(&json);
    assert!(
        matches!(error, VehicleError::InvalidFriction { value: -0.1, .. }),
        "got {error:?}"
    );
}

#[test]
fn a_negative_radius_is_rejected() {
    let json = base_document().replace(r#""radius": 0.01"#, r#""radius": -0.01"#);
    let error = expect_error(&json);
    assert!(
        matches!(error, VehicleError::InvalidRadius { value: -0.01, .. }),
        "got {error:?}"
    );
}

#[test]
fn a_zero_length_beam_is_rejected() {
    let json = document(
        &[
            node("a", [0.5, 0.5, 0.5], "1.0", "0.5", "0.01"),
            node("b", [0.5, 0.5, 0.5], "1.0", "0.5", "0.01"),
        ],
        &[beam("a", "b", "frame")],
    );
    let error = expect_error(&json);
    assert!(
        matches!(error, VehicleError::ZeroLengthBeam { .. }),
        "got {error:?}"
    );
}

#[test]
fn a_negative_stiffness_is_rejected() {
    let json = base_document().replace(r#""stiffness": 1000.0"#, r#""stiffness": -1000.0"#);
    let error = expect_error(&json);
    assert!(
        matches!(
            error,
            VehicleError::InvalidBeamType {
                field: "stiffness",
                value: -1000.0,
                ..
            }
        ),
        "got {error:?}"
    );
}

#[test]
fn a_non_positive_yield_strain_is_rejected() {
    let json = base_document().replace(r#""yield_strain": null"#, r#""yield_strain": 0.0"#);
    let error = expect_error(&json);
    assert!(
        matches!(
            error,
            VehicleError::InvalidBeamType {
                field: "yield_strain",
                value: 0.0,
                ..
            }
        ),
        "got {error:?}"
    );
}

#[test]
fn a_nan_break_strain_is_rejected() {
    let mut def = base_definition();
    let Some(beam_type) = def.beam_types.get_mut("frame") else {
        panic!("the base definition must declare a frame type");
    };
    beam_type.break_strain = Some(f64::NAN);
    let error = match def.validate() {
        Ok(()) => panic!("a NaN break strain was accepted"),
        Err(error) => error,
    };
    assert!(
        matches!(
            error,
            VehicleError::InvalidBeamType {
                field: "break_strain",
                ..
            }
        ),
        "got {error:?}"
    );
}

#[test]
fn a_negative_damping_is_rejected() {
    let json = base_document().replace(r#""damping": 10.0"#, r#""damping": -10.0"#);
    let error = expect_error(&json);
    assert!(
        matches!(
            error,
            VehicleError::InvalidBeamType {
                field: "damping",
                value: -10.0,
                ..
            }
        ),
        "got {error:?}"
    );
}

#[test]
fn explicit_strain_limits_reach_the_solver() {
    let json = base_document()
        .replace(r#""yield_strain": null"#, r#""yield_strain": 0.03"#)
        .replace(r#""break_strain": null"#, r#""break_strain": 0.15"#);
    let def = match VehicleDef::from_json_str(&json) {
        Ok(def) => def,
        Err(error) => panic!("document rejected: {error}"),
    };
    let vehicle = match def.build(DVec3::ZERO) {
        Ok(vehicle) => vehicle,
        Err(error) => panic!("build failed: {error}"),
    };
    assert!((vehicle.world.beams[0].yield_strain - 0.03).abs() < 1e-12);
    assert!((vehicle.world.beams[0].break_strain - 0.15).abs() < 1e-12);
}

#[test]
fn lowest_node_y_reports_the_lowest_layer() {
    assert_eq!(base_definition().lowest_node_y(), Some(0.0));
    let json = base_document().replace("[0, 1, 0]", "[0, -0.5, 0]");
    let def = match VehicleDef::from_json_str(&json) {
        Ok(def) => def,
        Err(error) => panic!("document rejected: {error}"),
    };
    assert_eq!(def.lowest_node_y(), Some(-0.5));

    let mut empty = base_definition();
    empty.nodes.clear();
    empty.beams.clear();
    assert_eq!(empty.lowest_node_y(), None);
}
