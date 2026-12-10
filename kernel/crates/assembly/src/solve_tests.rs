//! Tests of the solve of mates: the least motion, the states of mates and components, blocks, the degrees of freedom
//! of the standard joints, redundancy and conflict, limits, typed poses and drags, and members derived from a seed.

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape};
use pm_features::{FeaturesReference, State};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, Vec3};

use crate::tests::{along_x, block, elliptic, face_reference, insert, round, turned};
use crate::*;

/// Mate `n` of `kind`, aligned as `alignment`.
pub(crate) fn mate(n: u32, kind: MateKind, alignment: Option<Alignment>) -> Mate {
    Mate {
        name: Name::numbered(None, Token::Mate, n),
        kind,
        alignment,
        side: None,
        limits: None,
        suppressed: false,
    }
}

/// Two poses within the constraint resolution of each other, compared by their images of the corners of a block of
/// 20 mm: where a solve puts a component and where it belongs.
pub(crate) fn assert_same_pose(a: &Pose, b: &Pose) {
    for p in [
        Vec3::ZERO,
        Vec3::new(20.0, 0.0, 0.0),
        Vec3::new(0.0, 20.0, 0.0),
        Vec3::new(0.0, 0.0, 20.0),
    ] {
        assert!(
            a.apply_point(p).dist(b.apply_point(p)) < CONSTRAINT_RESOLUTION,
            "{a:?} against {b:?}"
        );
    }
}

/// The final state of the definition of `component`.
pub(crate) fn state_of<'d>(document: &'d AssemblyDocument, component: &Name) -> &'d State {
    let definition = document.component(component).expect("a component").definition;
    document.state(definition).expect("a part")
}

/// A reference to an object of `state` in the occurrence `occurrence`.
pub(crate) fn on(occurrence: &Name, reference: Reference) -> MateReference {
    MateReference::On(OccurrenceReference {
        path: OccurrencePath::top(occurrence.clone()),
        reference: Some(reference),
    })
}

/// The planar face of `component` whose normal is `normal`, in the occurrence `occurrence` (the component itself or
/// a member derived from it).
pub(crate) fn face_on(document: &AssemblyDocument, component: &Name, occurrence: &Name, normal: Vec3) -> MateReference {
    on(occurrence, face_reference(state_of(document, component), normal))
}

/// The planar face of the component `component` whose normal is `normal`.
pub(crate) fn face(document: &AssemblyDocument, component: &Name, normal: Vec3) -> MateReference {
    face_on(document, component, component, normal)
}

/// The cylindrical face of the component `component`.
pub(crate) fn round_face(document: &AssemblyDocument, component: &Name) -> MateReference {
    let state = state_of(document, component);
    let world = state.world();
    let name = world
        .faces()
        .iter()
        .find(|(id, _)| matches!(world.shape(Element::Face(*id)), Shape::Cylinder { .. }))
        .map(|(_, f)| f.name().clone())
        .expect("a cylindrical face");
    on(component, Reference::new(state, name).expect("the face exists"))
}

/// The vertex of the component `component` at `point` of its definition.
pub(crate) fn vertex(document: &AssemblyDocument, component: &Name, point: Vec3) -> MateReference {
    let state = state_of(document, component);
    let name = state
        .world()
        .vertices()
        .iter()
        .find(|(_, v)| v.point().dist(point) < 1e-9)
        .and_then(|(_, v)| v.name().cloned())
        .expect("a named vertex there");
    on(component, Reference::new(state, name).expect("the vertex exists"))
}

/// Solves `mates` in the root of `document` from the stored poses.
pub(crate) fn solve(document: &AssemblyDocument, mates: &[Mate]) -> MateSolution {
    solve_from(document, mates, Anchor::Stored)
}

/// Solves `mates` in the root of `document` with `anchor`.
pub(crate) fn solve_from(document: &AssemblyDocument, mates: &[Mate], anchor: Anchor<'_>) -> MateSolution {
    document.solve_mates(
        document.root(),
        &SolveRequest {
            mates,
            anchor,
            known: &[],
        },
    )
}

/// The new pose of `component`, none if it keeps its stored pose.
pub(crate) fn pose(solution: &MateSolution, component: &Name) -> Option<Pose> {
    solution.poses.iter().find(|(n, _)| n == component).map(|(_, p)| *p)
}

/// The state of `component`.
pub(crate) fn component_state(solution: &MateSolution, component: &Name) -> ComponentState {
    solution
        .components
        .iter()
        .find(|(n, _)| n == component)
        .map(|(_, s)| *s)
        .expect("a component of the assembly")
}

/// The states of the mates, in their order.
pub(crate) fn statuses(solution: &MateSolution) -> Vec<MateStatus> {
    solution.mates.iter().map(|(_, s)| *s).collect()
}

/// A fixed block A of 20 × 10 × 5 at the origin and a free block B of 10 × 10 × 10 at `pose`.
pub(crate) fn two_blocks(pose: Pose) -> (AssemblyDocument, Name, Name) {
    let mut document = AssemblyDocument::new("Top".into());
    let a = insert(&mut document, block(20.0, 10.0, 5.0), "A", Pose::IDENTITY);
    let b = insert(&mut document, block(10.0, 10.0, 10.0), "B", pose);
    document
        .set_component(
            &a,
            ComponentSettings {
                fixed: Some(true),
                ..ComponentSettings::default()
            },
        )
        .expect("a component");
    document.regenerate();
    (document, a, b)
}

/// B's bottom on A's top.
pub(crate) fn on_top(document: &AssemblyDocument, a: &Name, b: &Name, n: u32) -> Mate {
    let kind = MateKind::Coincident {
        a: face(document, b, -Vec3::Z),
        b: face(document, a, Vec3::Z),
    };
    mate(n, kind, Some(Alignment::AntiAligned))
}

/// B's face of the normal −X on A's face of the normal +X, and B's face −Y on A's face +Y.
pub(crate) fn against_sides(document: &AssemblyDocument, a: &Name, b: &Name) -> [Mate; 2] {
    let side = |n: u32, normal: Vec3| {
        let kind = MateKind::Coincident {
            a: face(document, b, -normal),
            b: face(document, a, normal),
        };
        mate(n, kind, Some(Alignment::AntiAligned))
    };
    [side(2, Vec3::X), side(3, Vec3::Y)]
}

#[test]
fn a_free_block_moves_least_to_lie_on_a_fixed_face() {
    let (document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    let solution = solve(&document, &[on_top(&document, &a, &b, 1)]);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    assert_same_pose(
        &pose(&solution, &b).expect("B moves"),
        &Pose::translation(Vec3::new(30.0, 0.0, 5.0)),
    );
    assert_eq!(statuses(&solution), vec![MateStatus::Holds]);
    assert_eq!(component_state(&solution, &b), ComponentState::Free(3));
    assert_eq!(component_state(&solution, &a), ComponentState::Fixed);
}

#[test]
fn a_point_on_a_free_surface_goes_to_its_nearest_foot_and_not_to_one_from_the_middle_of_the_region() {
    // The side of a bar of elliptic section, semi-axes 10 along x and 4 along y, is a free surface. The corner of B
    // starts beside the end of the long axis: its nearest place on the side is about 1 away, the stationary place
    // across the bar, where a foot started from the middle of the region would stay, more than 20.
    let mut document = AssemblyDocument::new("Top".into());
    let bar = insert(&mut document, elliptic(10.0, 4.0, 10.0), "Bar", Pose::IDENTITY);
    let start = Vec3::new(11.0, 1.0, 5.0);
    let b = insert(&mut document, block(10.0, 10.0, 10.0), "B", Pose::translation(start));
    let fixed = ComponentSettings {
        fixed: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&bar, fixed).expect("a component");
    document.regenerate();
    let state = state_of(&document, &bar);
    let world = state.world();
    let side = world
        .faces()
        .iter()
        .find(|(id, _)| matches!(world.shape(Element::Face(*id)), Shape::Free))
        .map(|(_, f)| f.name().clone())
        .expect("the side is free");
    let kind = MateKind::Coincident {
        a: vertex(&document, &b, Vec3::ZERO),
        b: on(&bar, Reference::new(state, side).expect("the face exists")),
    };
    let solution = solve(&document, &[mate(1, kind, None)]);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    assert_eq!(statuses(&solution), vec![MateStatus::Holds]);
    let p = pose(&solution, &b).expect("B moves").apply_point(Vec3::ZERO);
    let (x, y) = (p.x / 10.0, p.y / 4.0);
    assert!((x * x + y * y - 1.0).abs() < 1e-6, "on the side: {p:?}");
    // The least motion of B turns it a little as it moves, so its corner does not go straight to the nearest place,
    // but it stays on the branch beside the start.
    assert!(p.x > 9.0 && p.dist(start) < 2.0, "the foot beside the start: {p:?}");
}

#[test]
fn mates_that_hold_move_nothing_bit_for_bit() {
    let stored = turned(0.4, Vec3::new(30.0, 0.0, 5.0));
    let (document, a, b) = two_blocks(stored);
    let solution = solve(&document, &[on_top(&document, &a, &b, 1)]);
    assert_eq!(pose(&solution, &b), Some(stored));
}

#[test]
fn the_order_of_the_mates_does_not_change_the_poses() {
    let (document, a, b) = two_blocks(turned(0.3, Vec3::new(25.0, 3.0, 9.0)));
    let [side, _] = against_sides(&document, &a, &b);
    let top = on_top(&document, &a, &b, 1);
    let first = solve(&document, &[top.clone(), side.clone()]);
    let second = solve(&document, &[side, top]);
    let (p, q) = (pose(&first, &b).expect("moves"), pose(&second, &b).expect("moves"));
    for point in [Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0)] {
        assert!(p.apply_point(point).dist(q.apply_point(point)) < CONSTRAINT_TARGET);
    }
    assert_eq!(component_state(&first, &b), ComponentState::Free(1));
    // The block lies against A's side and on its top, turned back square.
    let placed = p.apply_point(Vec3::ZERO);
    assert!(
        (placed.x - 20.0).abs() < 1e-6 && (placed.z - 5.0).abs() < 1e-6,
        "{placed:?}"
    );
    assert!(p.apply_direction(Vec3::X).dist(Vec3::X) < 1e-6);
}

#[test]
fn blocks_solve_alone_and_a_conflict_keeps_only_its_block_where_it_was() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    let c = insert(
        &mut document,
        block(10.0, 10.0, 10.0),
        "C",
        Pose::translation(Vec3::new(-30.0, 0.0, 20.0)),
    );
    document.regenerate();
    let apart = |n: u32, distance: f64| {
        let kind = MateKind::Distance {
            a: face(&document, &c, -Vec3::Z),
            b: face(&document, &a, Vec3::Z),
            distance,
        };
        mate(n, kind, Some(Alignment::AntiAligned))
    };
    let mates = [on_top(&document, &a, &b, 1), apart(2, 10.0), apart(3, 20.0)];
    let solution = solve(&document, &mates);
    assert_eq!(
        statuses(&solution),
        vec![MateStatus::Holds, MateStatus::Conflict, MateStatus::Conflict]
    );
    assert_eq!(component_state(&solution, &c), ComponentState::Conflict);
    assert!(pose(&solution, &c).is_none(), "C keeps its stored pose");
    assert_eq!(component_state(&solution, &b), ComponentState::Free(3));
    assert!(pose(&solution, &b).is_some(), "B's block is solved");
    match &solution.errors[..] {
        [MateError::Conflict { mates, residual }] => {
            assert_eq!(mates, &vec![mates_name(2), mates_name(3)]);
            assert!((residual - 5.0).abs() < 1e-6, "{residual}");
        }
        errors => panic!("one conflict, got {errors:?}"),
    }
}

/// The name of mate `n`.
fn mates_name(n: u32) -> Name {
    Name::numbered(None, Token::Mate, n)
}

#[test]
fn standard_joints_leave_their_degrees_of_freedom_and_none_is_redundant() {
    let (document, a, b) = two_blocks(turned(0.2, Vec3::new(25.0, 3.0, 9.0)));
    let top = on_top(&document, &a, &b, 1);
    let [side, back] = against_sides(&document, &a, &b);
    for (mates, freedom) in [
        (vec![top.clone()], 3),
        (vec![top.clone(), side.clone()], 1),
        (vec![top, side, back], 0),
    ] {
        let solution = solve(&document, &mates);
        assert_eq!(
            component_state(&solution, &b),
            ComponentState::Free(freedom),
            "{mates:?}"
        );
        assert!(statuses(&solution).iter().all(|s| *s == MateStatus::Holds));
    }
    // A ball joint: a vertex on a vertex.
    let ball = MateKind::Coincident {
        a: vertex(&document, &b, Vec3::ZERO),
        b: vertex(&document, &a, Vec3::new(20.0, 10.0, 5.0)),
    };
    let solution = solve(&document, &[mate(1, ball, None)]);
    assert_eq!(component_state(&solution, &b), ComponentState::Free(3));
    // A lock at the stored poses holds there and leaves nothing free.
    let lock = MateKind::Lock {
        a: MateReference::On(OccurrenceReference {
            path: OccurrencePath::top(b.clone()),
            reference: None,
        }),
        b: MateReference::On(OccurrenceReference {
            path: OccurrencePath::top(a.clone()),
            reference: None,
        }),
        relative: document.component(&b).expect("B").pose,
    };
    let solution = solve(&document, &[mate(1, lock, None)]);
    assert_eq!(component_state(&solution, &b), ComponentState::Free(0));
    assert_eq!(pose(&solution, &b), Some(document.component(&b).expect("B").pose));
}

#[test]
fn a_pin_in_a_bore_turns_and_slides_and_a_shoulder_leaves_it_the_turn() {
    let mut document = AssemblyDocument::new("Top".into());
    let bore = insert(&mut document, round(5.0, 20.0), "Bore", Pose::IDENTITY);
    document
        .set_component(
            &bore,
            ComponentSettings {
                fixed: Some(true),
                ..ComponentSettings::default()
            },
        )
        .expect("a component");
    let pin = insert(
        &mut document,
        round(5.0, 30.0),
        "Pin",
        turned(0.1, Vec3::new(1.0, -0.5, 25.0)),
    );
    document.regenerate();
    let concentric = mate(
        1,
        MateKind::Concentric {
            a: round_face(&document, &pin),
            b: round_face(&document, &bore),
        },
        Some(Alignment::Aligned),
    );
    let solution = solve(&document, std::slice::from_ref(&concentric));
    assert_eq!(component_state(&solution, &pin), ComponentState::Free(2));
    let placed = pose(&solution, &pin).expect("the pin moves onto the axis");
    let centre = placed.apply_point(Vec3::ZERO);
    assert!(Vec3::new(centre.x, centre.y, 0.0).length() < 1e-6, "{centre:?}");
    let shoulder = mate(
        2,
        MateKind::Coincident {
            a: face(&document, &pin, -Vec3::Z),
            b: face(&document, &bore, Vec3::Z),
        },
        Some(Alignment::AntiAligned),
    );
    let solution = solve(&document, &[concentric.clone(), shoulder]);
    assert_eq!(component_state(&solution, &pin), ComponentState::Free(1));
    assert_eq!(statuses(&solution), vec![MateStatus::Holds, MateStatus::Holds]);
    let coincident = mate(
        2,
        MateKind::Coincident {
            a: round_face(&document, &pin),
            b: round_face(&document, &bore),
        },
        Some(Alignment::Aligned),
    );
    let solution = solve(&document, &[coincident]);
    assert_eq!(
        component_state(&solution, &pin),
        ComponentState::Free(2),
        "equal cylinders coincide as axes"
    );
}

#[test]
fn a_mate_given_twice_is_redundant_and_allowed() {
    let (document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    let solution = solve(&document, &[on_top(&document, &a, &b, 1), on_top(&document, &a, &b, 2)]);
    assert_eq!(statuses(&solution), vec![MateStatus::Redundant, MateStatus::Redundant]);
    assert_eq!(component_state(&solution, &b), ComponentState::Free(3));
    assert!(solution.errors.is_empty());
}

#[test]
fn a_mate_between_fixed_components_holds_or_is_in_conflict() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 5.0)));
    document
        .set_component(
            &b,
            ComponentSettings {
                fixed: Some(true),
                ..ComponentSettings::default()
            },
        )
        .expect("a component");
    document.regenerate();
    let apart = mate(
        2,
        MateKind::Distance {
            a: face(&document, &b, -Vec3::Z),
            b: face(&document, &a, Vec3::Z),
            distance: 3.0,
        },
        Some(Alignment::AntiAligned),
    );
    let solution = solve(&document, &[on_top(&document, &a, &b, 1), apart]);
    assert_eq!(statuses(&solution), vec![MateStatus::Holds, MateStatus::Conflict]);
    assert!(matches!(&solution.errors[..], [MateError::Conflict { .. }]));
    assert!(solution.poses.is_empty());
}

#[test]
fn a_limit_holds_a_distance_in_its_range_and_moves_only_what_lies_beyond() {
    for (start, end) in [(15.0, Some(11.0)), (9.0, None), (6.0, Some(7.0))] {
        let stored = Pose::translation(Vec3::new(30.0, 0.0, start));
        let (document, a, b) = two_blocks(stored);
        let mut limited = mate(
            1,
            MateKind::Distance {
                a: face(&document, &b, -Vec3::Z),
                b: face(&document, &a, Vec3::Z),
                distance: 4.0,
            },
            Some(Alignment::AntiAligned),
        );
        limited.limits = Some((2.0, 6.0));
        let solution = solve(&document, &[limited]);
        assert_eq!(statuses(&solution), vec![MateStatus::Holds], "from {start}");
        let placed = pose(&solution, &b).expect("solved");
        match end {
            Some(z) => assert_same_pose(&placed, &Pose::translation(Vec3::new(30.0, 0.0, z))),
            None => assert_eq!(placed, stored, "inside its range nothing moves"),
        }
    }
}

#[test]
fn a_typed_pose_is_taken_as_far_as_the_mates_allow() {
    let (document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 5.0)));
    let wanted = Pose::translation(Vec3::new(40.0, 3.0, 20.0));
    let solution = solve_from(
        &document,
        &[on_top(&document, &a, &b, 1)],
        Anchor::Pose {
            component: &b,
            pose: wanted,
        },
    );
    let placed = pose(&solution, &b).expect("moved");
    assert!(
        placed.apply_point(Vec3::ZERO).dist(Vec3::new(40.0, 3.0, 5.0)) < 1e-6,
        "{placed:?}"
    );
    assert!(placed.apply_direction(Vec3::X).dist(Vec3::X) < 1e-6);
}

#[test]
fn a_drag_pulls_the_grabbed_point_as_far_as_the_mates_allow() {
    let (document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 5.0)));
    let solution = solve_from(
        &document,
        &[on_top(&document, &a, &b, 1)],
        Anchor::Grab {
            component: &b,
            grab: Vec3::ZERO,
            target: Vec3::new(50.0, 20.0, 30.0),
        },
    );
    let placed = pose(&solution, &b).expect("moved");
    let corner = placed.apply_point(Vec3::ZERO);
    assert!(
        Vec3::new(corner.x - 50.0, corner.y - 20.0, 0.0).length() < 1e-2,
        "{corner:?}"
    );
    for p in [Vec3::ZERO, Vec3::new(10.0, 10.0, 0.0), Vec3::new(10.0, 0.0, 0.0)] {
        assert!(
            (placed.apply_point(p).z - 5.0).abs() < 1e-6,
            "the block stays on the face"
        );
    }
}

#[test]
fn a_mate_on_a_pattern_instance_moves_its_seed() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(-10.0, 30.0, 12.0)));
    let pattern = document
        .add_pattern(vec![b.clone()], along_x(2, 30.0), vec![None], Vec::new())
        .expect("added");
    document.regenerate();
    let instance = pm_features::CopyOf {
        owner: pattern.clone(),
        instance: Some(pm_features::PatternFeature::instance_name(&pattern, (2, 1))),
    }
    .copied(&b);
    let kind = MateKind::Coincident {
        a: face_on(&document, &b, &instance, -Vec3::Z),
        b: face(&document, &a, Vec3::Z),
    };
    let solution = solve(&document, &[mate(1, kind, Some(Alignment::AntiAligned))]);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    assert_same_pose(
        &pose(&solution, &b).expect("the seed moves"),
        &Pose::translation(Vec3::new(-10.0, 30.0, 5.0)),
    );
    assert_eq!(component_state(&solution, &b), ComponentState::Free(3));
}

#[test]
fn a_mate_that_cannot_be_solved_fails_alone_and_a_suppressed_one_is_not_solved() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    let bar = insert(
        &mut document,
        round(5.0, 20.0),
        "Bar",
        Pose::translation(Vec3::Y * 40.0),
    );
    document.regenerate();
    let unsupported = mate(
        1,
        MateKind::Coincident {
            a: round_face(&document, &bar),
            b: face(&document, &a, Vec3::Z),
        },
        None,
    );
    let same = mate(
        2,
        MateKind::Coincident {
            a: face(&document, &b, Vec3::Z),
            b: face(&document, &b, -Vec3::Z),
        },
        Some(Alignment::AntiAligned),
    );
    let mut suppressed = on_top(&document, &a, &b, 3);
    suppressed.suppressed = true;
    let solution = solve(&document, &[unsupported, same, suppressed]);
    assert_eq!(
        statuses(&solution),
        vec![MateStatus::Failed, MateStatus::Failed, MateStatus::Suppressed]
    );
    assert!(matches!(
        &solution.errors[..],
        [
            MateError::Unsupported {
                kind: MateCode::Coincident,
                a: ElementKind::Cylinder,
                b: ElementKind::Plane,
                ..
            },
            MateError::SameOccurrence { .. }
        ]
    ));
    assert!(solution.poses.is_empty(), "nothing is solved");
    assert_eq!(component_state(&solution, &b), ComponentState::Free(6));
}
