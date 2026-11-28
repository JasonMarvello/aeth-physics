//! The wheel section of the document: parsing, validation and rejection.

use aeth_physics::DVec3;
use aeth_vehicle::{Steering, Vehicle, VehicleDef, VehicleError, MAX_STEER_ANGLE};

/// One beam type with no plastic flow and no breaking.
const FRAME: &str = r#""frame": { "stiffness": 1000.0, "damping": 10.0, "yield_strain": null, "break_strain": null }"#;

/// One wheel: hub at the origin, mount 1 m above it, knuckle 0.12 m behind,
/// tie-rod anchor 0.45 m inboard, and a three-node ring of radius 0.33 m.
const WHEEL: &str = r#"{ "name": "left", "hub": "hub", "mount": "mount", "knuckle": "knuckle", "steer_link": "link", "radius": 0.33, "steerable": true, "ring": ["ring0", "ring1", "ring2"] }"#;

/// Every beam a wheel needs, in the order `validate_wheels` checks them.
const ALL_BEAMS: [(&str, &str); 9] = [
    ("mount", "hub"),
    ("hub", "knuckle"),
    ("knuckle", "link"),
    ("ring0", "ring1"),
    ("ring1", "ring2"),
    ("ring2", "ring0"),
    ("hub", "ring0"),
    ("hub", "ring1"),
    ("hub", "ring2"),
];

fn node(name: &str, pos: [f64; 3]) -> String {
    format!(
        r#"{{ "name": "{name}", "pos": [{}, {}, {}], "mass": 1.0, "friction": 0.0, "radius": 0.03 }}"#,
        pos[0], pos[1], pos[2]
    )
}

fn nodes() -> Vec<String> {
    vec![
        node("hub", [0.0, 0.0, 0.0]),
        node("mount", [0.0, 1.0, 0.0]),
        node("knuckle", [-0.12, 0.0, 0.0]),
        node("link", [-0.12, 0.0, 0.45]),
        node("ring0", [0.33, 0.0, 0.0]),
        node("ring1", [-0.165, 0.2858, 0.0]),
        node("ring2", [-0.165, -0.2858, 0.0]),
    ]
}

/// A document with `beams` and, when given, one `wheels` array.
fn document(beams: &[(&str, &str)], wheels: Option<&str>) -> String {
    let beams: Vec<String> = beams
        .iter()
        .map(|(a, b)| format!(r#"{{ "a": "{a}", "b": "{b}", "type": "frame" }}"#))
        .collect();
    let wheels = wheels.map_or_else(String::new, |wheels| format!(r#", "wheels": [ {wheels} ]"#));
    format!(
        r#"{{ "name": "test", "version": 1, "beam_types": {{ {FRAME} }}, "nodes": [{}], "beams": [{}]{wheels} }}"#,
        nodes().join(", "),
        beams.join(", ")
    )
}

fn valid_document() -> String {
    document(&ALL_BEAMS, Some(WHEEL))
}

fn load(json: &str) -> VehicleDef {
    match VehicleDef::from_json_str(json) {
        Ok(def) => def,
        Err(error) => panic!("the document must be valid: {error}"),
    }
}

fn expect_error(json: &str) -> VehicleError {
    match VehicleDef::from_json_str(json) {
        Ok(def) => panic!("the document was accepted: {def:?}"),
        Err(error) => error,
    }
}

#[test]
fn a_wheel_document_loads_and_builds() {
    let def = load(&valid_document());
    assert_eq!(def.wheels.len(), 1);
    let wheel = &def.wheels[0];
    assert_eq!(wheel.name, "left");
    assert_eq!(wheel.ring.len(), 3);
    assert!(wheel.steerable);

    let vehicle = match def.build(DVec3::new(0.0, 1.0, 0.0)) {
        Ok(vehicle) => vehicle,
        Err(error) => panic!("build failed: {error}"),
    };
    assert_eq!(vehicle.world.node_count(), 7);
    assert_eq!(vehicle.world.beam_count(), 9);
}

#[test]
fn a_chassis_only_document_still_loads() {
    // The field is optional, which keeps every document written before wheels
    // existed valid.
    let def = load(&document(&ALL_BEAMS, None));
    assert!(def.wheels.is_empty());
    assert_eq!(def.nodes.len(), 7);
    let vehicle = match def.build(DVec3::ZERO) {
        Ok(vehicle) => vehicle,
        Err(error) => panic!("build failed: {error}"),
    };
    assert_eq!(vehicle.world.node_count(), 7);
}

#[test]
fn wheels_round_trip_through_json() {
    let def = load(&valid_document());
    let text = match def.to_json_string() {
        Ok(text) => text,
        Err(error) => panic!("serialising failed: {error}"),
    };
    assert_eq!(load(&text), def);
}

#[test]
fn duplicate_wheel_names_are_rejected() {
    let wheels = format!("{WHEEL}, {WHEEL}");
    let error = expect_error(&document(&ALL_BEAMS, Some(&wheels)));
    assert!(
        matches!(error, VehicleError::DuplicateWheelName(ref name) if name == "left"),
        "got {error:?}"
    );
}

#[test]
fn an_unknown_wheel_node_is_rejected() {
    let cases = [
        (r#""hub": "hub""#, r#""hub": "missing""#),
        (r#""mount": "mount""#, r#""mount": "missing""#),
        (r#""knuckle": "knuckle""#, r#""knuckle": "missing""#),
        (r#""steer_link": "link""#, r#""steer_link": "missing""#),
        (r#""ring1""#, r#""missing""#),
    ];
    for (old, new) in cases {
        let wheel = WHEEL.replace(old, new);
        let error = expect_error(&document(&ALL_BEAMS, Some(&wheel)));
        assert!(
            matches!(error, VehicleError::UnknownWheelNode { ref name, .. } if name == "missing"),
            "{old}: got {error:?}"
        );
    }
}

#[test]
fn a_non_positive_wheel_radius_is_rejected() {
    for radius in ["0.0", "-0.33"] {
        let wheel = WHEEL.replace(r#""radius": 0.33"#, &format!(r#""radius": {radius}"#));
        let error = expect_error(&document(&ALL_BEAMS, Some(&wheel)));
        assert!(
            matches!(error, VehicleError::InvalidWheelRadius { .. }),
            "{radius}: got {error:?}"
        );
    }

    // JSON has no NaN literal, so the non-finite case is checked in memory.
    let mut def = load(&valid_document());
    def.wheels[0].radius = f64::NAN;
    let error = match def.validate() {
        Ok(()) => panic!("a NaN wheel radius was accepted"),
        Err(error) => error,
    };
    assert!(matches!(error, VehicleError::InvalidWheelRadius { .. }));
}

#[test]
fn a_short_ring_is_rejected() {
    let wheel = WHEEL.replace(r#"["ring0", "ring1", "ring2"]"#, r#"["ring0", "ring1"]"#);
    let error = expect_error(&document(&ALL_BEAMS, Some(&wheel)));
    assert!(
        matches!(error, VehicleError::InvalidWheelRing { reason, .. } if reason.contains("three")),
        "got {error:?}"
    );
}

#[test]
fn a_ring_that_repeats_a_node_or_the_hub_is_rejected() {
    for ring in [
        r#"["ring0", "ring1", "ring0"]"#,
        r#"["ring0", "ring1", "hub"]"#,
        r#"["ring0", "mount", "ring2"]"#,
    ] {
        let wheel = WHEEL.replace(r#"["ring0", "ring1", "ring2"]"#, ring);
        let error = expect_error(&document(&ALL_BEAMS, Some(&wheel)));
        assert!(
            matches!(error, VehicleError::InvalidWheelRing { .. }),
            "{ring}: got {error:?}"
        );
    }
}

#[test]
fn a_wheel_reusing_one_node_for_its_linkage_is_rejected() {
    let wheel = WHEEL.replace(r#""knuckle": "knuckle""#, r#""knuckle": "hub""#);
    let error = expect_error(&document(&ALL_BEAMS, Some(&wheel)));
    assert!(
        matches!(error, VehicleError::InvalidWheelRing { .. }),
        "got {error:?}"
    );
}

#[test]
fn every_beam_the_wheel_needs_is_required() {
    for (missing, &(a, b)) in ALL_BEAMS.iter().enumerate() {
        let beams: Vec<(&str, &str)> = ALL_BEAMS
            .iter()
            .enumerate()
            .filter(|(index, _)| *index != missing)
            .map(|(_, pair)| *pair)
            .collect();
        let error = expect_error(&document(&beams, Some(WHEEL)));
        assert!(
            matches!(
                error,
                VehicleError::MissingWheelBeam { a: ref missing_a, b: ref missing_b, .. }
                    if missing_a == a && missing_b == b
            ),
            "removing {a}-{b}: got {error:?}"
        );
    }
}

/// The valid document, built at the origin.
fn build() -> Vehicle {
    let def = load(&valid_document());
    match def.build(DVec3::ZERO) {
        Ok(vehicle) => vehicle,
        Err(error) => panic!("build failed: {error}"),
    }
}

#[test]
fn the_built_wheel_resolves_every_handle() {
    let vehicle = build();
    assert_eq!(vehicle.wheels.len(), 1);
    let wheel = &vehicle.wheels[0];
    assert_eq!(wheel.name, "left");
    assert_eq!(Some(wheel.hub), vehicle.node_index("hub"));
    assert_eq!(Some(wheel.mount), vehicle.node_index("mount"));
    assert_eq!(Some(wheel.knuckle), vehicle.node_index("knuckle"));
    assert_eq!(Some(wheel.steer_link), vehicle.node_index("link"));
    assert_eq!(wheel.ring.len(), 3);
    assert_eq!(wheel.ring_beams.len(), 3);
    assert_eq!(wheel.spoke_beams.len(), 3);
    assert!(wheel.steerable);
    assert!((wheel.arm_len - 0.12).abs() < 1e-12);
    assert!((wheel.arm_dir - DVec3::new(-1.0, 0.0, 0.0)).length() < 1e-12);
    assert_eq!(
        vehicle.wheel("left").map(|found| found.hub),
        Some(wheel.hub)
    );
    assert!(vehicle.wheel("right").is_none());

    let mut beams = wheel.ring_beams.clone();
    beams.extend(&wheel.spoke_beams);
    beams.extend([wheel.suspension_beam, wheel.arm_beam, wheel.tie_rod_beam]);
    for index in beams {
        assert!(
            vehicle.world.beams.get(index).is_some(),
            "beam {index} missing"
        );
    }
}

#[test]
fn a_centred_wheel_reports_zero_steer_and_its_built_length() {
    let vehicle = build();
    let wheel = &vehicle.wheels[0];
    let angle = match wheel.steer_angle(&vehicle.world) {
        Some(angle) => angle,
        None => panic!("the steering arm must be usable"),
    };
    assert!(angle.abs() < 1e-12, "a centred wheel reads {angle} rad");

    let neutral = match wheel.tie_rod_length(&vehicle.world, 0.0) {
        Some(length) => length,
        None => panic!("the tie rod length must exist"),
    };
    let rest = vehicle.world.beams[wheel.tie_rod_beam].rest_len;
    assert!(
        (neutral - rest).abs() < 1e-12,
        "the zero angle length {neutral} must equal the built rest length {rest}"
    );
}

#[test]
fn the_tie_rod_changes_length_in_both_steering_directions() {
    let vehicle = build();
    let wheel = &vehicle.wheels[0];
    let neutral = vehicle.world.beams[wheel.tie_rod_beam].rest_len;
    // The link sits behind the hub, so one direction pulls the knuckle towards
    // it and the other pushes it away: a rigid rod has to lengthen one way.
    let left = match wheel.tie_rod_length(&vehicle.world, MAX_STEER_ANGLE) {
        Some(length) => length,
        None => panic!("the tie rod length must exist at full left lock"),
    };
    let right = match wheel.tie_rod_length(&vehicle.world, -MAX_STEER_ANGLE) {
        Some(length) => length,
        None => panic!("the tie rod length must exist at full right lock"),
    };
    assert!(
        left < neutral,
        "left lock must shorten: {left} vs {neutral}"
    );
    assert!(
        right > neutral,
        "right lock must lengthen: {right} vs {neutral}"
    );
    assert!(
        right - neutral < 0.06,
        "a 4 cm move, got {}",
        right - neutral
    );
}

#[test]
fn steering_writes_only_steerable_links() {
    for steerable in [true, false] {
        let wheel = WHEEL.replace(
            r#""steerable": true"#,
            &format!(r#""steerable": {steerable}"#),
        );
        let def = load(&document(&ALL_BEAMS, Some(&wheel)));
        let mut vehicle = match def.build(DVec3::ZERO) {
            Ok(vehicle) => vehicle,
            Err(error) => panic!("build failed: {error}"),
        };
        let tie_rod = vehicle.wheels[0].tie_rod_beam;
        let before = vehicle.world.beams[tie_rod].rest_len;

        let mut steering = Steering::new();
        {
            let Vehicle { wheels, world, .. } = &mut vehicle;
            for _ in 0..1200 {
                steering.update(&wheels[..], world, 1.0 / 2000.0, MAX_STEER_ANGLE);
            }
        }

        let after = vehicle.world.beams[tie_rod].rest_len;
        assert!((steering.angle() - MAX_STEER_ANGLE).abs() < 1e-12);
        if steerable {
            assert!(
                before - after > 1.0e-3,
                "a steerable link must shorten: {before} -> {after}"
            );
        } else {
            assert_eq!(after, before, "a fixed link must keep its rest length");
        }
    }
}

#[test]
fn the_steering_ramp_is_rate_limited_and_clamped() {
    let mut vehicle = build();
    let mut steering = Steering::new();
    let dt: f64 = 1.0 / 2000.0;
    let steps = (0.5 / dt).round() as usize;
    {
        let Vehicle { wheels, world, .. } = &mut vehicle;
        for _ in 0..steps {
            steering.update(&wheels[..], world, dt, MAX_STEER_ANGLE);
        }
    }
    assert!(
        (steering.angle() - MAX_STEER_ANGLE).abs() < 1e-9,
        "half a second should reach full lock, got {}",
        steering.angle()
    );

    {
        let Vehicle { wheels, world, .. } = &mut vehicle;
        steering.update(&wheels[..], world, dt, 90.0 * std::f64::consts::PI / 180.0);
    }
    assert!(
        (steering.angle() - MAX_STEER_ANGLE).abs() < 1e-12,
        "an out of range target must clamp to full lock, got {}",
        steering.angle()
    );

    assert!(!steering.update(&[], &mut vehicle.world, 0.0, 0.0));
    assert!(!steering.update(&[], &mut vehicle.world, -0.01, 0.0));
}
