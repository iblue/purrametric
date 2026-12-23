//! Tests of the mechanical mates in an assembly: the couplings of turns and travels (gear, rack and pinion, screw)
//! from the poses each solve starts from, through drags of several turns, suppression and typed poses; the hinge, the
//! slot, the cam and the universal joint with the degrees of freedom their tables leave; and their errors.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape};
use pm_features::{BaseAxis, BasePlane, FeaturesReference};
use pm_geometry::unroll;
use pm_naming::{Name, Reference};
use pm_numerics::{CONSTRAINT_RESOLUTION, MODEL_SPACING, Transform, Vec3, atan2, cos, sin};
use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

use crate::advanced_tests::{edge, fix};
use crate::solve_tests::{assert_same_pose, component_state, face, on, round_face, solve, state_of, vertex};
use crate::tests::{block, insert, round, two_rounds};
use crate::*;

/// The assembly's z axis.
fn z_axis() -> MateReference {
    MateReference::Assembly(BaseGeometry::Axis(BaseAxis::Z))
}

/// The assembly's plane Top.
fn top() -> MateReference {
    MateReference::Assembly(BaseGeometry::Plane(BasePlane::Top))
}

/// A mate of `kind` with its choices left to the completion.
fn settings(kind: MateKind) -> MateSettings {
    MateSettings {
        kind,
        alignment: None,
        side: None,
        limits: None,
    }
}

/// Adds the mate `kind` makes of the document and regenerates; its name.
fn add(document: &mut AssemblyDocument, kind: impl FnOnce(&AssemblyDocument) -> MateKind) -> Name {
    let name = document.add_mate(settings(kind(document))).expect("the mate is added");
    document.regenerate();
    name
}

/// The stored pose of `name`.
fn stored(document: &AssemblyDocument, name: &Name) -> Pose {
    document.component(name).expect("a component").pose
}

/// The turn of `name` about z: the angle of the image of its definition's x axis.
fn turn(document: &AssemblyDocument, name: &Name) -> f64 {
    let x = stored(document, name).apply_direction(Vec3::X);
    atan2(x.y, x.x)
}

/// The pose turned by `angle` about the line along z through `at`.
fn about_z(angle: f64, at: Vec3) -> Pose {
    Pose::new(
        Transform::from_translation(-at)
            .then(&Transform::from_rotation(Vec3::Z, angle))
            .then(&Transform::from_translation(at)),
    )
}

/// The cylindrical face of `component` whose axis passes through `centre` (in its definition).
fn round_face_at(document: &AssemblyDocument, component: &Name, centre: Vec3) -> MateReference {
    let state = state_of(document, component);
    let world = state.world();
    let name = world
        .faces()
        .iter()
        .find(|(id, _)| match world.shape(Element::Face(*id)) {
            Shape::Cylinder {
                centre: on_axis, axis, ..
            } => {
                let offset = centre - on_axis;
                (offset - axis * offset.dot(axis)).length() < 1e-9
            }
            _ => false,
        })
        .map(|(_, f)| f.name().clone())
        .expect("a cylindrical face there");
    on(component, Reference::new(state, name).expect("the face exists"))
}

/// The gear train of the tests: wheel A of radius 10 about the assembly's z axis, wheel B of radius 20 about a fixed
/// pin at x = 30, both on the plane Top, each with one degree of freedom, their turns coupled by a gear of `ratio`.
/// The document, A, B and the gear.
fn gears(ratio: f64) -> (AssemblyDocument, Name, Name, Name) {
    let mut document = AssemblyDocument::new("Top".into());
    let a = insert(&mut document, round(10.0, 5.0), "A", Pose::IDENTITY);
    let pin = insert(&mut document, round(2.0, 10.0), "P", Pose::translation(Vec3::X * 30.0));
    let b = insert(&mut document, round(20.0, 5.0), "B", Pose::translation(Vec3::X * 30.0));
    fix(&mut document, &pin);
    document.regenerate();
    let pin_axis = round_face(&document, &pin);
    for (wheel, axis) in [(&a, z_axis()), (&b, pin_axis)] {
        add(&mut document, |d| MateKind::Concentric {
            a: round_face(d, wheel),
            b: axis.clone(),
        });
        add(&mut document, |d| MateKind::Coincident {
            a: face(d, wheel, -Vec3::Z),
            b: top(),
        });
    }
    let gear = add(&mut document, |d| MateKind::Gear {
        a: round_face(d, &a),
        b: round_face(d, &b),
        ratio,
        reverse: false,
    });
    (document, a, b, gear)
}

/// The errors of the root's last solve.
fn errors(document: &AssemblyDocument) -> &[MateError] {
    &document
        .mate_solution(document.root())
        .expect("the root is solved")
        .errors
}

#[test]
fn a_gear_holds_at_its_start_and_leaves_one_degree_of_freedom() {
    let (document, a, b, _) = gears(2.0);
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    let solution = document.mate_solution(document.root()).expect("solved");
    assert_eq!(component_state(solution, &a), ComponentState::Free(1));
    assert_eq!(component_state(solution, &b), ComponentState::Free(1));
    assert!(turn(&document, &a).abs() < 1e-12 && turn(&document, &b).abs() < 1e-12);
}

#[test]
fn a_wheel_dragged_through_three_turns_takes_its_partner_through_three_times_the_ratio() {
    let ratio = 2.0;
    let (mut document, a, b, _) = gears(ratio);
    // B's rim pulled around B's axis in steps of 5°, three turns: A turns 2 × 3 turns the other way.
    let step = 5.0_f64.to_radians();
    let frames = 3 * 72;
    let (mut turned_a, mut turned_b) = (0.0, 0.0);
    let (mut last_a, mut last_b) = (turn(&document, &a), turn(&document, &b));
    let grab = Vec3::new(20.0, 0.0, 2.5);
    for k in 1..=frames {
        let angle = step * f64::from(k);
        let target = Vec3::new(30.0 + 20.0 * cos(angle), 20.0 * sin(angle), 2.5);
        document.drag(&b, grab, target).expect("dragged");
        assert!(errors(&document).is_empty(), "frame {k}: {:?}", errors(&document));
        let (now_a, now_b) = (turn(&document, &a), turn(&document, &b));
        turned_a += unroll(now_a - last_a, 0.0, TAU);
        turned_b += unroll(now_b - last_b, 0.0, TAU);
        (last_a, last_b) = (now_a, now_b);
        // The error against the exact turn does not grow with the frames: each solve leaves its rows at the rounding
        // of the model, over the lever of the turns (A's radius, 10 mm).
        let drift = turned_a + ratio * turned_b;
        assert!(
            drift.abs() < MODEL_SPACING / 10.0,
            "frame {k}: A's turn is off by {drift:e} rad"
        );
    }
    assert!((turned_b - 3.0 * TAU).abs() < 1e-3, "B turned {turned_b}");
    let drift = turned_a + ratio * turned_b;
    eprintln!(
        "gear drag: B {turned_b} rad over {frames} frames, A {turned_a} rad, drift {drift:e} rad, {:e} rad per frame",
        drift / f64::from(frames)
    );
    // The poses carry the windings: a solve from them moves nothing, as a file opened solves to its stored poses.
    let (pose_a, pose_b) = (stored(&document, &a), stored(&document, &b));
    let fresh = solve(&document, document.root_assembly().mates());
    assert!(fresh.errors.is_empty(), "{:?}", fresh.errors);
    for (name, before) in [(&a, pose_a), (&b, pose_b)] {
        let after = crate::solve_tests::pose(&fresh, name).unwrap_or(before);
        assert_same_pose(&after, &before);
    }
}

/// The most steps of Gauss-Newton a turned planetary gear takes over its solve: the steps to a solution, a slide or two
/// to the nearest one with their restoring, and the refinement. A solve whose slides do not end takes hundreds.
const PLANETARY_STEPS: u64 = 12;

#[test]
fn a_planetary_gear_turned_by_its_sun_follows_at_its_ratio_in_a_few_steps() {
    // A sun of 12 teeth, a fixed ring of 60 and three planets of 24 on pins locked to the carrier, which turns at
    // 12 / (12 + 60) of the sun. Each planet is geared to both: with three of them two of the couplings are redundant.
    let mut document = AssemblyDocument::new("Top".into());
    let ring = insert(&mut document, round(60.0, 5.0), "Ring", Pose::IDENTITY);
    let sun = insert(&mut document, round(10.0, 5.0), "Sun", Pose::IDENTITY);
    let carrier = insert(&mut document, round(40.0, 2.0), "Carrier", Pose::IDENTITY);
    fix(&mut document, &ring);
    document.regenerate();
    let axis = |name: &Name| MateReference::Base {
        path: OccurrencePath::top(name.clone()),
        base: BaseGeometry::Axis(BaseAxis::Z),
    };
    let plane = |name: &Name| MateReference::Base {
        path: OccurrencePath::top(name.clone()),
        base: BaseGeometry::Plane(BasePlane::Top),
    };
    let on_axis_and_plane = |document: &mut AssemblyDocument, name: &Name, about: &Name| {
        add(document, |_| MateKind::Concentric {
            a: axis(name),
            b: axis(about),
        });
        add(document, |_| MateKind::Coincident {
            a: plane(name),
            b: plane(&ring),
        });
    };
    on_axis_and_plane(&mut document, &sun, &ring);
    on_axis_and_plane(&mut document, &carrier, &ring);
    for k in 0..3 {
        let angle = TAU * f64::from(k) / 3.0;
        let at = Pose::translation(Vec3::new(30.0 * cos(angle), 30.0 * sin(angle), 0.0));
        let pin = insert(&mut document, round(2.0, 10.0), "Pin", at);
        let planet = insert(&mut document, round(20.0, 5.0), "Planet", at);
        document.regenerate();
        add(&mut document, |_| MateKind::Lock {
            a: axis(&pin),
            b: axis(&carrier),
            relative: Pose::IDENTITY,
        });
        on_axis_and_plane(&mut document, &planet, &pin);
        for (a, b, ratio, reverse) in [(&sun, &planet, 2.0, false), (&planet, &ring, 2.5, true)] {
            add(&mut document, |_| MateKind::Gear {
                a: axis(a),
                b: axis(b),
                ratio,
                reverse,
            });
        }
    }
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    let solution = document.mate_solution(document.root()).expect("solved");
    assert_eq!(component_state(solution, &carrier), ComponentState::Free(1));
    let step = 3.0_f64.to_radians();
    for k in 1..=40 {
        let angle = step * f64::from(k);
        let ((), record) = Trace::record(TraceLevel::Spans, "Step 1".to_string(), monotonic_clock, || {
            document.move_by_mates(&sun, about_z(angle, Vec3::ZERO)).expect("moved");
            document.regenerate();
        });
        assert!(errors(&document).is_empty(), "step {k}: {:?}", errors(&document));
        let steps = record.expect("recorded").counters.get(Counter::GaussNewtonSteps);
        assert!(steps <= PLANETARY_STEPS, "step {k}: {steps} steps of Gauss-Newton");
        // The sun is pulled to its pose by the weight of a drag, so the others hold it back by about 10⁻⁴ of a step.
        let (turned, followed) = (turn(&document, &sun), turn(&document, &carrier));
        assert!((turned - angle).abs() < 1e-3 * step, "step {k}: the sun at {turned}");
        assert!(
            (followed - turned / 6.0).abs() < 1e-9,
            "step {k}: the carrier at {followed}"
        );
    }
}

#[test]
fn a_gear_suppressed_turned_and_unsuppressed_keeps_the_new_phase() {
    let (mut document, a, b, gear) = gears(2.0);
    document.suppress_mate(&gear, true).expect("a mate");
    document.regenerate();
    document.move_by_mates(&a, about_z(1.0, Vec3::ZERO)).expect("moved");
    document.regenerate();
    assert!((turn(&document, &a) - 1.0).abs() < 1e-6 && turn(&document, &b).abs() < 1e-9);
    document.suppress_mate(&gear, false).expect("a mate");
    document.regenerate();
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    assert!(
        (turn(&document, &a) - 1.0).abs() < 1e-6 && turn(&document, &b).abs() < 1e-9,
        "nothing moves: the coupling relates the motions from here"
    );
    // From the new phase: A turned on by 0.2 turns B by −0.1.
    document.move_by_mates(&a, about_z(1.2, Vec3::ZERO)).expect("moved");
    let (ta, tb) = (turn(&document, &a), turn(&document, &b));
    assert!(((ta - 1.0) + 2.0 * tb).abs() < 1e-6, "{ta} {tb}");
}

#[test]
fn a_pose_typed_for_a_fixed_wheel_is_taken_as_it_is_and_an_edited_ratio_moves_nothing() {
    let (mut document, a, b, gear) = gears(2.0);
    fix(&mut document, &a);
    document.move_by_mates(&a, about_z(1.0, Vec3::ZERO)).expect("moved");
    document.regenerate();
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    assert!(
        (turn(&document, &a) - 1.0).abs() < 1e-12 && turn(&document, &b).abs() < 1e-9,
        "a fixed component is no unknown: the partner does not follow, the phase is the new one"
    );
    let free = ComponentSettings {
        fixed: Some(false),
        ..ComponentSettings::default()
    };
    document.set_component(&a, free).expect("a component");
    document.regenerate();
    // The ratio edited to 3: nothing moves, and the next turn of A relates by the new ratio.
    let edited = MateSettings {
        kind: MateKind::Gear {
            a: round_face(&document, &a),
            b: round_face(&document, &b),
            ratio: 3.0,
            reverse: false,
        },
        alignment: None,
        side: None,
        limits: None,
    };
    document.edit_mate(&gear, edited).expect("edited");
    document.regenerate();
    assert!((turn(&document, &a) - 1.0).abs() < 1e-9 && turn(&document, &b).abs() < 1e-9);
    document.move_by_mates(&a, about_z(1.3, Vec3::ZERO)).expect("moved");
    let (ta, tb) = (turn(&document, &a), turn(&document, &b));
    assert!(((ta - 1.0) + 3.0 * tb).abs() < 1e-9, "{ta} {tb}");
}

#[test]
fn a_pose_typed_three_quarters_round_is_a_change_of_a_quarter_back() {
    let (mut document, a, b, _) = gears(2.0);
    // A typed at 270°: within half a turn either way that is −90°, and B turns by +45°.
    document
        .move_by_mates(&a, about_z(1.5 * PI, Vec3::ZERO))
        .expect("moved");
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    let (ta, tb) = (turn(&document, &a), turn(&document, &b));
    assert!((ta + FRAC_PI_2).abs() < 1e-3, "{ta}");
    assert!((tb + ta / 2.0).abs() < 1e-6, "{tb} against {ta}");
    assert!(tb > 0.0, "B turns forward, {tb}");
}

#[test]
fn a_planet_on_a_turning_carrier_meshes_with_a_fixed_sun() {
    // Sun A (radius 10) fixed about z; carrier C turning about z with its pin at x = 30; planet P (radius 20) on the
    // pin. The turns are measured from the line of centres, which the carrier turns: the planet turns by
    // (1 + 10/20) times the carrier.
    let mut document = AssemblyDocument::new("Top".into());
    let sun = insert(&mut document, round(10.0, 5.0), "A", Pose::IDENTITY);
    let carrier = insert(
        &mut document,
        two_rounds(2.0, 2.0, 30.0, 5.0),
        "C",
        Pose::translation(Vec3::Z * 5.0),
    );
    let planet = insert(&mut document, round(20.0, 5.0), "P", Pose::translation(Vec3::X * 30.0));
    fix(&mut document, &sun);
    document.regenerate();
    add(&mut document, |d| MateKind::Concentric {
        a: round_face_at(d, &carrier, Vec3::ZERO),
        b: z_axis(),
    });
    add(&mut document, |d| MateKind::Coincident {
        a: face(d, &carrier, -Vec3::Z),
        b: face(d, &sun, Vec3::Z),
    });
    add(&mut document, |d| MateKind::Concentric {
        a: round_face(d, &planet),
        b: round_face_at(d, &carrier, Vec3::X * 30.0),
    });
    add(&mut document, |d| MateKind::Coincident {
        a: face(d, &planet, -Vec3::Z),
        b: top(),
    });
    add(&mut document, |d| MateKind::Gear {
        a: round_face(d, &sun),
        b: round_face(d, &planet),
        ratio: 2.0,
        reverse: false,
    });
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    let solution = document.mate_solution(document.root()).expect("solved");
    assert_eq!(component_state(solution, &planet), ComponentState::Free(1));
    for k in 1..=12 {
        let angle = 0.1 * f64::from(k);
        document
            .move_by_mates(
                &carrier,
                Pose::translation(Vec3::Z * 5.0).then(&about_z(angle, Vec3::ZERO)),
            )
            .expect("moved");
        assert!(errors(&document).is_empty(), "{:?}", errors(&document));
        let (alpha, beta) = (turn(&document, &carrier), turn(&document, &planet));
        assert!(
            unroll(beta - 1.5 * alpha, 0.0, TAU).abs() < 1e-9,
            "the planet at {beta} against the carrier at {alpha}"
        );
    }
}

#[test]
fn a_rack_travels_by_its_distance_per_revolution_and_the_other_way_reversed() {
    for reverse in [false, true] {
        let mut document = AssemblyDocument::new("Top".into());
        let pinion = insert(&mut document, round(10.0, 5.0), "A", Pose::IDENTITY);
        let rack = insert(
            &mut document,
            block(60.0, 5.0, 5.0),
            "R",
            Pose::translation(Vec3::new(-30.0, 10.0, 0.0)),
        );
        let guide = insert(
            &mut document,
            block(80.0, 5.0, 5.0),
            "G",
            Pose::translation(Vec3::new(-40.0, 15.0, 0.0)),
        );
        fix(&mut document, &guide);
        document.regenerate();
        add(&mut document, |d| MateKind::Concentric {
            a: round_face(d, &pinion),
            b: z_axis(),
        });
        add(&mut document, |d| MateKind::Coincident {
            a: face(d, &pinion, -Vec3::Z),
            b: top(),
        });
        // The rack slides along the guide: its back on the guide's front, its bottom on Top, its front edge along x.
        add(&mut document, |d| MateKind::Coincident {
            a: face(d, &rack, Vec3::Y),
            b: face(d, &guide, -Vec3::Y),
        });
        add(&mut document, |d| MateKind::Coincident {
            a: face(d, &rack, -Vec3::Z),
            b: top(),
        });
        let per_revolution = 31.4;
        add(&mut document, |d| MateKind::RackPinion {
            a: round_face(d, &pinion),
            b: edge(d, &rack, Vec3::ZERO, Some(Vec3::X * 60.0)),
            per_revolution,
            reverse,
        });
        let solution = document.mate_solution(document.root()).expect("solved");
        assert_eq!(component_state(solution, &rack), ComponentState::Free(1));
        document
            .move_by_mates(&pinion, about_z(0.5, Vec3::ZERO))
            .expect("moved");
        assert!(errors(&document).is_empty(), "{:?}", errors(&document));
        let travel = stored(&document, &rack).apply_point(Vec3::ZERO).x + 30.0;
        let expected = per_revolution * turn(&document, &pinion) / TAU;
        assert!((travel.abs() - expected).abs() < 1e-6, "{travel} against {expected}");
        // The edge runs along +x or −x; reversed, the rack goes the other way along it.
        let edge_direction = {
            let state = state_of(&document, &rack);
            let world = state.world();
            world
                .edges()
                .iter()
                .find_map(|(id, _)| match world.shape(Element::Edge(id)) {
                    Shape::Line { origin, direction }
                        if origin.y.abs() < 1e-9 && origin.z.abs() < 1e-9 && direction.x.abs() > 0.5 =>
                    {
                        Some(direction.x.signum())
                    }
                    _ => None,
                })
                .expect("the front edge")
        };
        let sign = if reverse { -1.0 } else { 1.0 };
        assert!((travel - sign * edge_direction * expected).abs() < 1e-6, "{travel}");
    }
}

#[test]
fn a_screw_advances_by_its_pitch_per_turn_right_handed_or_left_handed_reversed() {
    for (reverse, sense) in [(false, 1.0), (true, -1.0)] {
        let mut document = AssemblyDocument::new("Top".into());
        let nut = insert(&mut document, round(5.0, 10.0), "N", Pose::IDENTITY);
        let bolt = insert(&mut document, round(3.0, 30.0), "S", Pose::IDENTITY);
        fix(&mut document, &nut);
        document.regenerate();
        add(&mut document, |d| MateKind::Concentric {
            a: round_face(d, &bolt),
            b: round_face(d, &nut),
        });
        let pitch = 2.0;
        add(&mut document, |d| MateKind::Screw {
            a: round_face(d, &bolt),
            b: round_face(d, &nut),
            pitch,
            reverse,
        });
        let solution = document.mate_solution(document.root()).expect("solved");
        assert_eq!(component_state(solution, &bolt), ComponentState::Free(1));
        document
            .move_by_mates(&bolt, about_z(FRAC_PI_2, Vec3::ZERO))
            .expect("moved");
        assert!(errors(&document).is_empty(), "{:?}", errors(&document));
        let advance = stored(&document, &bolt).apply_point(Vec3::ZERO).z;
        let expected = sense * pitch * turn(&document, &bolt) / TAU;
        assert!((advance - expected).abs() < 1e-6, "{advance} against {expected}");
        assert!(turn(&document, &bolt) > 0.1, "the bolt turned");
    }
}

#[test]
fn a_hinge_leaves_the_turn_about_its_axis() {
    let mut document = AssemblyDocument::new("Top".into());
    let frame = insert(&mut document, round(5.0, 5.0), "A", Pose::IDENTITY);
    let leaf = insert(
        &mut document,
        round(5.0, 5.0),
        "B",
        Pose::new(Transform::from_rotation(Vec3::Z, 0.3).then(&Transform::from_translation(Vec3::new(1.0, 2.0, 6.0)))),
    );
    fix(&mut document, &frame);
    document.regenerate();
    let hinge = MateKind::Hinge {
        a: round_face(&document, &leaf),
        b: round_face(&document, &frame),
        a2: face(&document, &leaf, -Vec3::Z),
        b2: face(&document, &frame, Vec3::Z),
        stops: None,
        planes: None,
    };
    let name = add(&mut document, |_| hinge);
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    let solution = document.mate_solution(document.root()).expect("solved");
    assert_eq!(component_state(solution, &leaf), ComponentState::Free(1));
    let MateKind::Hinge { planes, .. } = &document.mate(&name).expect("a mate").kind else {
        unreachable!("a hinge")
    };
    assert_eq!(*planes, Some(Alignment::AntiAligned), "the planes face each other");
    let bottom = stored(&document, &leaf).apply_point(Vec3::ZERO);
    assert!(
        bottom.dist(Vec3::new(0.0, 0.0, 5.0)) < CONSTRAINT_RESOLUTION,
        "{bottom:?}"
    );
}

#[test]
fn a_pin_slides_in_its_slot_between_the_ends_or_stands_where_it_is_told() {
    let mut document = AssemblyDocument::new("Top".into());
    let plate = insert(&mut document, two_rounds(3.0, 3.0, 20.0, 5.0), "Q", Pose::IDENTITY);
    let pin = insert(
        &mut document,
        round(1.0, 10.0),
        "P",
        Pose::translation(Vec3::new(8.0, 2.0, 0.0)),
    );
    fix(&mut document, &plate);
    document.regenerate();
    let slot = |d: &AssemblyDocument, along: Along| MateKind::Slot {
        a: round_face(d, &pin),
        b: round_face_at(d, &plate, Vec3::ZERO),
        b2: round_face_at(d, &plate, Vec3::X * 20.0),
        along,
    };
    let name = add(&mut document, |d| slot(d, Along::Free));
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    let solution = document.mate_solution(document.root()).expect("solved");
    assert_eq!(
        component_state(solution, &pin),
        ComponentState::Free(3),
        "along the slot, about and along its axis"
    );
    let axis = |document: &AssemblyDocument| stored(document, &pin).apply_point(Vec3::ZERO);
    assert!(axis(&document).y.abs() < CONSTRAINT_RESOLUTION, "{:?}", axis(&document));
    // Pulled beyond the second end: the pin stops at its axis.
    document
        .move_by_mates(&pin, Pose::translation(Vec3::new(35.0, 0.0, 0.0)))
        .expect("moved");
    assert!((axis(&document).x - 20.0).abs() < 1e-6, "{:?}", axis(&document));
    // Centred: the share ½.
    let centred = MateSettings {
        kind: slot(&document, Along::Share(0.5)),
        alignment: None,
        side: None,
        limits: None,
    };
    document.edit_mate(&name, centred).expect("edited");
    document.regenerate();
    assert!((axis(&document).x - 10.0).abs() < 1e-6, "{:?}", axis(&document));
}

#[test]
fn ends_of_different_radii_are_no_slot() {
    let mut document = AssemblyDocument::new("Top".into());
    let plate = insert(&mut document, two_rounds(3.0, 4.0, 20.0, 5.0), "Q", Pose::IDENTITY);
    let pin = insert(
        &mut document,
        round(1.0, 10.0),
        "P",
        Pose::translation(Vec3::new(8.0, 2.0, 0.0)),
    );
    fix(&mut document, &plate);
    document.regenerate();
    let error = document
        .add_mate(settings(MateKind::Slot {
            a: round_face(&document, &pin),
            b: round_face_at(&document, &plate, Vec3::ZERO),
            b2: round_face_at(&document, &plate, Vec3::X * 20.0),
            along: Along::Free,
        }))
        .expect_err("no slot");
    assert!(
        matches!(error, AssemblyError::Mate(ref e) if matches!(**e, MateError::NotASlot { .. })),
        "{error:?}"
    );
}

#[test]
fn a_follower_stays_on_its_cam() {
    let mut document = AssemblyDocument::new("Top".into());
    let cam = insert(&mut document, round(10.0, 5.0), "C", Pose::IDENTITY);
    let follower = insert(
        &mut document,
        block(4.0, 4.0, 4.0),
        "F",
        Pose::translation(Vec3::new(10.5, 0.0, 0.0)),
    );
    fix(&mut document, &cam);
    document.regenerate();
    add(&mut document, |d| MateKind::Coincident {
        a: face(d, &follower, -Vec3::Z),
        b: top(),
    });
    add(&mut document, |d| MateKind::Cam {
        a: vertex(d, &follower, Vec3::new(0.0, 0.0, 4.0)),
        b: round_face(d, &cam),
        further: Vec::new(),
    });
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    let solution = document.mate_solution(document.root()).expect("solved");
    assert_eq!(component_state(solution, &follower), ComponentState::Free(2));
    let tip = |document: &AssemblyDocument| stored(document, &follower).apply_point(Vec3::new(0.0, 0.0, 4.0));
    let radial = |p: Vec3| Vec3::new(p.x, p.y, 0.0).length();
    assert!((radial(tip(&document)) - 10.0).abs() < 1e-6, "{:?}", tip(&document));
    // Moved round the cam: the tip follows its face.
    document
        .move_by_mates(
            &follower,
            stored(&document, &follower).then(&about_z(FRAC_PI_4, Vec3::ZERO)),
        )
        .expect("moved");
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    assert!((radial(tip(&document)) - 10.0).abs() < 1e-6, "{:?}", tip(&document));
}

#[test]
fn a_universal_joint_turns_its_output_with_a_varying_ratio_that_comes_round_each_quarter() {
    let beta = 0.5;
    let tilt = Pose::new(Transform::from_rotation(Vec3::X, beta));
    let mut document = AssemblyDocument::new("Top".into());
    let input = insert(&mut document, round(2.0, 20.0), "I", Pose::IDENTITY);
    let bearing = insert(&mut document, round(3.0, 20.0), "T", tilt);
    let output = insert(&mut document, round(2.0, 20.0), "O", tilt);
    fix(&mut document, &bearing);
    document.regenerate();
    add(&mut document, |d| MateKind::Concentric {
        a: round_face(d, &input),
        b: z_axis(),
    });
    add(&mut document, |d| MateKind::Coincident {
        a: face(d, &input, -Vec3::Z),
        b: top(),
    });
    add(&mut document, |d| MateKind::Concentric {
        a: round_face(d, &output),
        b: round_face(d, &bearing),
    });
    add(&mut document, |d| MateKind::Coincident {
        a: face(d, &output, -Vec3::Z),
        b: face(d, &bearing, -Vec3::Z),
    });
    add(&mut document, |d| MateKind::UniversalJoint {
        a: round_face(d, &input),
        b: round_face(d, &output),
        pins: [Vec3::X, Vec3::Y],
    });
    assert!(errors(&document).is_empty(), "{:?}", errors(&document));
    let solution = document.mate_solution(document.root()).expect("solved");
    assert_eq!(component_state(solution, &output), ComponentState::Free(1));
    // The output's turn φ about its tilted axis from the bearing's x, against the input's θ about z: the pins, across
    // both shafts at the start, stay perpendicular where tan φ = cos β · tan θ, the output in the input's quadrant.
    let axis = tilt.apply_direction(Vec3::Z);
    let out_turn = |document: &AssemblyDocument| {
        tilt.apply_direction(Vec3::X)
            .angle_about(stored(document, &output).apply_direction(Vec3::X), axis)
    };
    for k in 1..=36 {
        let angle = 5.0_f64.to_radians() * f64::from(k);
        document
            .move_by_mates(&input, about_z(angle, Vec3::ZERO))
            .expect("moved");
        assert!(errors(&document).is_empty(), "{:?}", errors(&document));
        let (theta, phi) = (turn(&document, &input), out_turn(&document));
        assert!(
            (sin(phi) * cos(theta) - cos(beta) * cos(phi) * sin(theta)).abs() < 1e-9,
            "{phi} against {theta}"
        );
        assert!(unroll(phi - theta, 0.0, TAU).abs() < FRAC_PI_4, "{phi} against {theta}");
    }
    // Half a turn on, the output has turned as far, and halfway between it lags: its ratio varies over the turn.
    assert!(unroll(out_turn(&document) - PI, 0.0, TAU).abs() < 1e-3);
}

#[test]
fn a_ratio_or_a_pitch_that_is_not_positive_is_refused() {
    let (mut document, a, b, _) = gears(2.0);
    let refused =
        |document: &mut AssemblyDocument, kind: MateKind| match document.add_mate(settings(kind)).expect_err("refused")
        {
            AssemblyError::Mate(error) => match *error {
                MateError::Parameter { error, .. } => error,
                other => panic!("a parameter error, got {other:?}"),
            },
            other => panic!("a mate error, got {other:?}"),
        };
    let gear = MateKind::Gear {
        a: round_face(&document, &a),
        b: round_face(&document, &b),
        ratio: 0.0,
        reverse: false,
    };
    assert_eq!(
        refused(&mut document, gear),
        MateParameterError::RatioNotPositive { value: 0.0 }
    );
    let screw = MateKind::Screw {
        a: round_face(&document, &a),
        b: round_face(&document, &b),
        pitch: -1.0,
        reverse: false,
    };
    assert_eq!(
        refused(&mut document, screw),
        MateParameterError::PitchNotPositive { value: -1.0 }
    );
}
