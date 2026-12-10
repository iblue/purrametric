//! Tests of the advanced mates in an assembly: symmetric, width, profile centre, path and linear coupler, each solved
//! with the degrees of freedom its table leaves, and the errors of their further roles.

use pm_analysis::prelude::*;
use pm_analysis::{Element, Shape};
use pm_features::FeaturesReference;
use pm_naming::{Name, Reference};
use pm_numerics::{CONSTRAINT_RESOLUTION, DRAG_WEIGHT, Vec3};

use crate::solve_tests::{
    component_state, face, mate, on, on_top, pose, round_face, solve, solve_from, state_of, statuses, two_blocks,
    vertex,
};
use crate::tests::{block, insert, part_of, round, turned};
use crate::*;

/// The reference to the edge of the component `component` that runs from `p` to `q` (in its definition), or to the
/// circular edge about `p` where `q` is none.
fn edge(document: &AssemblyDocument, component: &Name, p: Vec3, q: Option<Vec3>) -> MateReference {
    let state = state_of(document, component);
    let world = state.world();
    let name = world
        .edges()
        .iter()
        .find(|(id, _)| match (world.shape(Element::Edge(*id)), q) {
            (Shape::Line { origin, direction }, Some(q)) => [p, q]
                .iter()
                .all(|x| (*x - origin - direction * (*x - origin).dot(direction)).length() < 1e-9),
            (Shape::Circle { centre, .. }, None) => centre.dist(p) < 1e-9,
            _ => false,
        })
        .and_then(|(_, e)| e.name().cloned())
        .expect("a named edge there");
    on(component, Reference::new(state, name).expect("the edge exists"))
}

/// The reference to the planar face of the component `component` of normal `normal` through `at` (in its definition).
fn face_at(document: &AssemblyDocument, component: &Name, normal: Vec3, at: Vec3) -> MateReference {
    let state = state_of(document, component);
    let world = state.world();
    let name = world
        .faces()
        .iter()
        .find(|(id, _)| match world.shape(Element::Face(*id)) {
            Shape::Plane { origin, normal: n } => n.dist(normal) < 1e-9 && (at - origin).dot(n).abs() < 1e-9,
            _ => false,
        })
        .map(|(_, f)| f.name().clone())
        .expect("a face there");
    on(component, Reference::new(state, name).expect("the face exists"))
}

/// Fixes the component `name`.
fn fix(document: &mut AssemblyDocument, name: &Name) {
    let fixed = ComponentSettings {
        fixed: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(name, fixed).expect("a component");
}

/// Where the solve puts the point `p` of the component `name` (its stored pose where it does not move it).
fn placed(document: &AssemblyDocument, solution: &MateSolution, name: &Name, p: Vec3) -> Vec3 {
    let stored = document.component(name).expect("a component").pose;
    pose(solution, name).unwrap_or(stored).apply_point(p)
}

/// Asserts that the points `a` and `b` lie within the constraint resolution of each other.
fn assert_near(a: Vec3, b: Vec3) {
    assert!(a.dist(b) < CONSTRAINT_RESOLUTION, "{a:?} against {b:?}");
}

#[test]
fn a_symmetric_mate_puts_the_mirror_image_of_one_side_onto_the_other() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(-25.0, 3.0, 2.0)));
    let c = insert(
        &mut document,
        block(10.0, 10.0, 10.0),
        "C",
        Pose::translation(Vec3::X * 40.0),
    );
    fix(&mut document, &c);
    document.regenerate();
    // About A's face x = 20: B's corner goes to the mirror image of C's corner at x = 40.
    let symmetric = MateKind::Symmetric {
        a: vertex(&document, &b, Vec3::X * 10.0),
        b: vertex(&document, &c, Vec3::ZERO),
        plane: face(&document, &a, Vec3::X),
    };
    let solution = solve(&document, &[mate(1, symmetric, None)]);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    assert_near(placed(&document, &solution, &b, Vec3::X * 10.0), Vec3::ZERO);
    assert_eq!(
        component_state(&solution, &b),
        ComponentState::Free(3),
        "a point on a point"
    );
    // Faces: B's top mirrored in A's face x = 20 lies on C's top, the normals mirrored onto each other.
    let faces = MateKind::Symmetric {
        a: face(&document, &b, Vec3::Z),
        b: face(&document, &c, Vec3::Z),
        plane: face(&document, &a, Vec3::X),
    };
    let solution = solve(&document, &[mate(1, faces, Some(Alignment::Aligned))]);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    let top = pose(&solution, &b).expect("B moves");
    assert!((top.apply_point(Vec3::Z * 10.0).z - 10.0).abs() < CONSTRAINT_RESOLUTION);
    assert!(top.apply_direction(Vec3::Z).dist(Vec3::Z) < 1e-6);
    assert_eq!(component_state(&solution, &b), ComponentState::Free(3));
    // The plane of symmetry is a plane.
    let off = MateKind::Symmetric {
        a: vertex(&document, &b, Vec3::X * 10.0),
        b: vertex(&document, &c, Vec3::ZERO),
        plane: vertex(&document, &a, Vec3::ZERO),
    };
    let solution = solve(&document, &[mate(1, off, None)]);
    assert_eq!(statuses(&solution), vec![MateStatus::Failed]);
    assert!(
        matches!(
            &solution.errors[..],
            [MateError::Unsupported {
                kind: MateCode::Symmetric,
                ..
            }]
        ),
        "{:?}",
        solution.errors
    );
}

#[test]
fn a_plane_of_symmetry_that_moves_goes_half_way_between_its_sides() {
    let (mut document, a, _) = two_blocks(Pose::IDENTITY);
    let c = insert(
        &mut document,
        block(10.0, 10.0, 10.0),
        "C",
        Pose::translation(Vec3::X * 40.0),
    );
    fix(&mut document, &c);
    let mirror = insert(
        &mut document,
        block(10.0, 10.0, 10.0),
        "D",
        turned(0.2, Vec3::new(13.0, -2.0, 1.0)),
    );
    document.regenerate();
    // A's corner at the origin and C's at x = 40: D's face +X becomes the plane x = 20 between them.
    let symmetric = MateKind::Symmetric {
        a: vertex(&document, &a, Vec3::ZERO),
        b: vertex(&document, &c, Vec3::ZERO),
        plane: face(&document, &mirror, Vec3::X),
    };
    let solution = solve(&document, &[mate(1, symmetric, None)]);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    let d = pose(&solution, &mirror).expect("D moves");
    for corner in [
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 10.0, 0.0),
        Vec3::new(10.0, 0.0, 10.0),
    ] {
        assert!(
            (d.apply_point(corner).x - 20.0).abs() < CONSTRAINT_RESOLUTION,
            "{:?}",
            d.apply_point(corner)
        );
    }
    assert_eq!(
        component_state(&solution, &mirror),
        ComponentState::Free(3),
        "the plane's turn and shifts in it"
    );
}

#[test]
fn a_width_centres_a_tab_in_a_groove() {
    // A groove from x = 10 to x = 20 between the two bodies of a fixed part.
    let mut document = AssemblyDocument::new("Top".into());
    let groove = insert(
        &mut document,
        part_of(&[(0.0, 0.0, 10.0, 10.0), (20.0, 0.0, 10.0, 10.0)], 10.0),
        "G",
        Pose::IDENTITY,
    );
    fix(&mut document, &groove);
    let tab = insert(
        &mut document,
        block(6.0, 10.0, 10.0),
        "T",
        turned(0.1, Vec3::new(13.0, 1.0, 12.0)),
    );
    let pin = insert(
        &mut document,
        round(2.0, 10.0),
        "P",
        Pose::translation(Vec3::new(11.0, 5.0, 12.0)),
    );
    document.regenerate();
    let walls = |document: &AssemblyDocument| {
        (
            face_at(document, &groove, Vec3::X, Vec3::X * 10.0),
            face_at(document, &groove, -Vec3::X, Vec3::X * 20.0),
        )
    };
    let (left, right) = walls(&document);
    let width = MateKind::Width {
        a: face(&document, &tab, Vec3::X),
        a2: Some(face(&document, &tab, -Vec3::X)),
        b: left.clone(),
        b2: right.clone(),
    };
    let solution = solve(&document, &[mate(1, width, None)]);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    let t = pose(&solution, &tab).expect("the tab moves");
    let middle = t.apply_point(Vec3::new(3.0, 0.0, 0.0));
    assert!((middle.x - 15.0).abs() < CONSTRAINT_RESOLUTION, "{middle:?}");
    assert!(
        t.apply_direction(Vec3::X).dist(Vec3::X) < 1e-6,
        "the mid-planes coincide"
    );
    assert_eq!(component_state(&solution, &tab), ComponentState::Free(3));
    // A round tab: its axis in the middle of the groove.
    let round_tab = MateKind::Width {
        a: round_face(&document, &pin),
        a2: None,
        b: left.clone(),
        b2: right.clone(),
    };
    let solution = solve(&document, &[mate(1, round_tab, None)]);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    let p = pose(&solution, &pin).expect("the pin moves");
    for along in [Vec3::ZERO, Vec3::Z * 10.0] {
        assert!((p.apply_point(along).x - 15.0).abs() < CONSTRAINT_RESOLUTION);
    }
    assert_eq!(component_state(&solution, &pin), ComponentState::Free(4));
    // Two walls that face the same way bound no groove; the faces of a groove lie in one occurrence.
    let same_way = MateKind::Width {
        a: face(&document, &tab, Vec3::X),
        a2: Some(face(&document, &tab, -Vec3::X)),
        b: left.clone(),
        b2: face_at(&document, &groove, Vec3::X, Vec3::X * 30.0),
    };
    let mixed = MateKind::Width {
        a: face(&document, &tab, Vec3::X),
        a2: None,
        b: left,
        b2: round_face(&document, &pin),
    };
    let solution = solve(&document, &[mate(1, same_way, None), mate(2, mixed, None)]);
    assert!(
        matches!(
            &solution.errors[..],
            [MateError::NotAGroove { .. }, MateError::SidesMixed { .. }]
        ),
        "{:?}",
        solution.errors
    );
}

#[test]
fn a_profile_centre_puts_the_centre_of_one_face_on_the_normal_of_the_other() {
    let (document, a, b) = two_blocks(turned(0.3, Vec3::new(14.0, 2.0, 9.0)));
    for offset in [0.0, 3.0] {
        let centre = MateKind::ProfileCentre {
            a: face(&document, &b, -Vec3::Z),
            b: face(&document, &a, Vec3::Z),
            offset,
        };
        let solution = solve(&document, &[mate(1, centre, Some(Alignment::AntiAligned))]);
        assert!(solution.errors.is_empty(), "{:?}", solution.errors);
        // The centre of B's bottom (5, 5, 0) at the centre of A's top (10, 5, 5), lifted by the offset.
        assert_near(
            placed(&document, &solution, &b, Vec3::new(5.0, 5.0, 0.0)),
            Vec3::new(10.0, 5.0, 5.0 + offset),
        );
        let turned = pose(&solution, &b).expect("B moves");
        assert!(
            turned.apply_direction(Vec3::Z).dist(Vec3::Z) < 1e-6,
            "the faces parallel"
        );
        assert_eq!(
            component_state(&solution, &b),
            ComponentState::Free(1),
            "the turn about the normal"
        );
    }
    // A round face has no planar profile.
    let mut document = document;
    let bar = insert(
        &mut document,
        round(2.0, 10.0),
        "Bar",
        Pose::translation(Vec3::Y * 30.0),
    );
    document.regenerate();
    let round_profile = MateKind::ProfileCentre {
        a: round_face(&document, &bar),
        b: face(&document, &a, Vec3::Z),
        offset: 0.0,
    };
    let solution = solve(&document, &[mate(1, round_profile, None)]);
    assert!(
        matches!(&solution.errors[..], [MateError::NotPlanar { .. }]),
        "{:?}",
        solution.errors
    );
}

/// A's top edges along y = 0 and x = 20: an open path from (0, 0, 5) to (20, 10, 5), 30 mm long.
fn corner_path(document: &AssemblyDocument, a: &Name) -> (MateReference, Vec<MateReference>) {
    (
        edge(document, a, Vec3::new(0.0, 0.0, 5.0), Some(Vec3::new(20.0, 0.0, 5.0))),
        vec![edge(
            document,
            a,
            Vec3::new(20.0, 0.0, 5.0),
            Some(Vec3::new(20.0, 10.0, 5.0)),
        )],
    )
}

#[test]
fn a_point_on_a_path_slides_along_it_to_a_place_and_stops_at_its_ends() {
    let (document, a, b) = two_blocks(Pose::translation(Vec3::new(5.0, -2.0, 9.0)));
    let (first, further) = corner_path(&document, &a);
    let path = |along: PathAlong| MateKind::Path {
        a: vertex(&document, &b, Vec3::ZERO),
        b: first.clone(),
        further: further.clone(),
        along,
    };
    let corner = |solution: &MateSolution| placed(&document, solution, &b, Vec3::ZERO);
    let free = solve(&document, &[mate(1, path(PathAlong::Free), None)]);
    assert!(free.errors.is_empty(), "{:?}", free.errors);
    let on = corner(&free);
    assert!(
        on.y.abs() < CONSTRAINT_RESOLUTION && (on.z - 5.0).abs() < CONSTRAINT_RESOLUTION,
        "{on:?}"
    );
    assert_eq!(
        component_state(&free, &b),
        ComponentState::Free(4),
        "a point on a curve"
    );
    // 25 mm from the start: across the corner, 5 mm along the second edge; half of the path: 15 mm along the first.
    let along = solve(&document, &[mate(1, path(PathAlong::Distance(25.0)), None)]);
    assert!(along.errors.is_empty(), "{:?}", along.errors);
    assert_near(corner(&along), Vec3::new(20.0, 5.0, 5.0));
    assert_eq!(component_state(&along, &b), ComponentState::Free(3));
    let half = solve(&document, &[mate(1, path(PathAlong::Share(0.5)), None)]);
    assert_near(corner(&half), Vec3::new(15.0, 0.0, 5.0));
    // A point beyond the start of the open path comes onto it; dragged beyond the start, it stops there.
    let (document, a, b) = two_blocks(Pose::translation(Vec3::new(-5.0, -1.0, 6.0)));
    let (first, further) = corner_path(&document, &a);
    let beyond = [mate(
        1,
        MateKind::Path {
            a: vertex(&document, &b, Vec3::ZERO),
            b: first,
            further,
            along: PathAlong::Free,
        },
        None,
    )];
    let solution = solve(&document, &beyond);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    let on = placed(&document, &solution, &b, Vec3::ZERO);
    assert!(
        on.y.abs() < CONSTRAINT_RESOLUTION && (on.z - 5.0).abs() < CONSTRAINT_RESOLUTION,
        "{on:?}"
    );
    assert!(on.x > -CONSTRAINT_RESOLUTION, "not beyond the start: {on:?}");
    let pulled = Anchor::Grab {
        component: &b,
        grab: Vec3::ZERO,
        target: Vec3::new(-10.0, -1.0, 5.0),
    };
    let solution = solve_from(&document, &beyond, pulled);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    assert_near(placed(&document, &solution, &b, Vec3::ZERO), Vec3::new(0.0, 0.0, 5.0));
}

/// How far a component typed or dragged to a place may lag behind it: the weight of the anchor against the weights
/// of the unknowns that follow it. The anchor moves by `travel`; a follower that moves `ratio` times as far costs
/// ratio² as much, and the lag is that cost over [`DRAG_WEIGHT`], doubled for the motions of turning that come along.
fn lag(travel: f64, ratio: f64) -> f64 {
    2.0 * (1.0 + ratio * ratio) * travel / DRAG_WEIGHT
}

#[test]
fn a_foot_equally_near_two_places_is_decided_by_the_least_motion_or_is_ambiguous() {
    // A U of A's top edges y = 0, x = 20, y = 10, and a round bar whose bottom centre lies at y, as far from both
    // long sides at y = 5, where the bar is symmetric about the plane between them: both branches move it alike to
    // different poses.
    let u = |y: f64| {
        let (mut document, a, _) = two_blocks(Pose::IDENTITY);
        let bar = insert(
            &mut document,
            round(2.0, 10.0),
            "Bar",
            Pose::translation(Vec3::new(10.0, y, 9.0)),
        );
        document.regenerate();
        let kind = MateKind::Path {
            a: edge(&document, &bar, Vec3::ZERO, None),
            b: edge(&document, &a, Vec3::new(0.0, 0.0, 5.0), Some(Vec3::new(20.0, 0.0, 5.0))),
            further: vec![
                edge(
                    &document,
                    &a,
                    Vec3::new(20.0, 0.0, 5.0),
                    Some(Vec3::new(20.0, 10.0, 5.0)),
                ),
                edge(
                    &document,
                    &a,
                    Vec3::new(20.0, 10.0, 5.0),
                    Some(Vec3::new(0.0, 10.0, 5.0)),
                ),
            ],
            along: PathAlong::Free,
        };
        let solution = solve(&document, &[mate(1, kind, None)]);
        let centre = placed(&document, &solution, &bar, Vec3::ZERO);
        (solution, centre)
    };
    let (solution, _) = u(5.0);
    assert_eq!(statuses(&solution), vec![MateStatus::Unsolved]);
    assert!(
        matches!(&solution.errors[..], [MateError::FootAmbiguous { .. }]),
        "{:?}",
        solution.errors
    );
    assert!(solution.poses.is_empty(), "the bar keeps its pose");
    // Off the middle the nearer side is the one start, and the least motion takes it.
    let (solution, centre) = u(4.0);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    assert!(centre.y.abs() < CONSTRAINT_RESOLUTION, "{centre:?}");
    // On the axis of a circular edge every place of it is as near: no start.
    let mut document = AssemblyDocument::new("Top".into());
    let ring = insert(&mut document, round(4.0, 10.0), "Ring", Pose::IDENTITY);
    fix(&mut document, &ring);
    let b = insert(
        &mut document,
        block(10.0, 10.0, 10.0),
        "B",
        Pose::translation(Vec3::Z * 15.0),
    );
    document.regenerate();
    let centred = MateKind::Path {
        a: vertex(&document, &b, Vec3::ZERO),
        b: edge(&document, &ring, Vec3::Z * 10.0, None),
        further: Vec::new(),
        along: PathAlong::Free,
    };
    let solution = solve(&document, &[mate(1, centred, None)]);
    assert!(
        matches!(&solution.errors[..], [MateError::FootAmbiguous { .. }]),
        "{:?}",
        solution.errors
    );
    // Edges that do not meet are no chain.
    let apart = MateKind::Path {
        a: vertex(&document, &b, Vec3::ZERO),
        b: edge(&document, &ring, Vec3::Z * 10.0, None),
        further: vec![edge(&document, &ring, Vec3::ZERO, None)],
        along: PathAlong::Free,
    };
    let solution = solve(&document, &[mate(1, apart, None)]);
    assert!(
        matches!(&solution.errors[..], [MateError::NotAChain { .. }]),
        "{:?}",
        solution.errors
    );
}

/// The slide of `component` along X on A's top, its face −Y on A's face +Y: mates `n` and `n + 1`.
fn slide(document: &AssemblyDocument, a: &Name, component: &Name, n: u32) -> [Mate; 2] {
    let back = MateKind::Coincident {
        a: face(document, component, -Vec3::Y),
        b: face(document, a, Vec3::Y),
    };
    [
        on_top(document, a, component, n),
        mate(n + 1, back, Some(Alignment::AntiAligned)),
    ]
}

#[test]
fn a_linear_coupler_moves_its_second_side_by_the_ratio_of_the_travel_of_the_first() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(0.0, 10.0, 5.0)));
    let c = insert(
        &mut document,
        block(10.0, 10.0, 10.0),
        "C",
        Pose::translation(Vec3::new(12.0, 10.0, 5.0)),
    );
    document.regenerate();
    let coupler = |a_reference: Option<MateReference>| MateKind::LinearCoupler {
        a: face(&document, &b, Vec3::X),
        b: face(&document, &c, Vec3::X),
        a_reference,
        b_reference: None,
        ratio: 2.0,
    };
    let mut mates: Vec<Mate> = slide(&document, &a, &b, 1)
        .into_iter()
        .chain(slide(&document, &a, &c, 3))
        .collect();
    mates.push(mate(5, coupler(None), None));
    // A coupling holds at every start, whatever the phase of its sides: nothing moves.
    let still = solve(&document, &mates);
    assert!(still.errors.is_empty(), "{:?}", still.errors);
    assert_near(placed(&document, &still, &c, Vec3::ZERO), Vec3::new(12.0, 10.0, 5.0));
    // B typed 3 mm further along X: C goes twice as far; B lags behind its typed pose by what its weight leaves.
    let typed = Anchor::Pose {
        component: &b,
        pose: Pose::translation(Vec3::new(3.0, 10.0, 5.0)),
    };
    let solution = solve_from(&document, &mates, typed);
    assert!(solution.errors.is_empty(), "{:?}", solution.errors);
    let travel_b = placed(&document, &solution, &b, Vec3::ZERO).x;
    let travel_c = placed(&document, &solution, &c, Vec3::ZERO).x - 12.0;
    assert!((travel_b - 3.0).abs() < lag(3.0, 2.0), "{travel_b}");
    assert!(
        (travel_c - 2.0 * travel_b).abs() < CONSTRAINT_RESOLUTION,
        "{travel_c} against {travel_b}"
    );
    assert_eq!(
        component_state(&solution, &c),
        ComponentState::Free(1),
        "B and C move together"
    );
    // A ratio of the wrong sign for the faces: B's travel along +X, C's along its normal −X.
    let mut mates = mates;
    mates[4].kind = MateKind::LinearCoupler {
        a: face(&document, &b, Vec3::X),
        b: face(&document, &c, -Vec3::X),
        a_reference: None,
        b_reference: None,
        ratio: 2.0,
    };
    let solution = solve_from(&document, &mates, typed);
    let travel_b = placed(&document, &solution, &b, Vec3::ZERO).x;
    let travel_c = placed(&document, &solution, &c, Vec3::ZERO).x - 12.0;
    assert!(
        (travel_c + 2.0 * travel_b).abs() < CONSTRAINT_RESOLUTION,
        "{travel_c} against {travel_b}"
    );
}

#[test]
fn a_travel_is_measured_in_its_reference_occurrence() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(0.0, 10.0, 5.0)));
    let c = insert(
        &mut document,
        block(10.0, 10.0, 10.0),
        "C",
        Pose::translation(Vec3::new(12.0, 10.0, 5.0)),
    );
    let carrier = insert(
        &mut document,
        block(10.0, 10.0, 10.0),
        "D",
        Pose::translation(Vec3::new(0.0, 30.0, 0.0)),
    );
    document.regenerate();
    // B and C slide on A, and D carries B by a lock: B's travel measured in D does not change when D carries it.
    let stored = |name: &Name| document.component(name).expect("a component").pose;
    let lock = MateKind::Lock {
        a: on_whole(&b),
        b: on_whole(&carrier),
        relative: stored(&b).then(&stored(&carrier).inverse()),
    };
    let coupler = |a_reference: Option<MateReference>| MateKind::LinearCoupler {
        a: face(&document, &b, Vec3::X),
        b: face(&document, &c, Vec3::X),
        a_reference,
        b_reference: None,
        ratio: 2.0,
    };
    let carried = Anchor::Pose {
        component: &carrier,
        pose: Pose::translation(Vec3::new(4.0, 30.0, 0.0)),
    };
    for (reference, ratio) in [(Some(on_whole(&carrier)), 0.0), (None, 2.0)] {
        let mut mates: Vec<Mate> = slide(&document, &a, &b, 1)
            .into_iter()
            .chain(slide(&document, &a, &c, 3))
            .collect();
        mates.push(mate(5, lock.clone(), None));
        mates.push(mate(6, coupler(reference), None));
        let solution = solve_from(&document, &mates, carried);
        assert!(solution.errors.is_empty(), "{:?}", solution.errors);
        let travel_b = placed(&document, &solution, &b, Vec3::ZERO).x;
        let travel_c = placed(&document, &solution, &c, Vec3::ZERO).x - 12.0;
        assert!((travel_b - 4.0).abs() < lag(4.0, 2.0), "{travel_b}");
        assert!(
            (travel_c - ratio * travel_b).abs() < CONSTRAINT_RESOLUTION,
            "{travel_c} against {travel_b}"
        );
    }
}

/// The occurrence `name` as a whole.
fn on_whole(name: &Name) -> MateReference {
    MateReference::On(OccurrenceReference {
        path: OccurrencePath::top(name.clone()),
        reference: None,
    })
}
