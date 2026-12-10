//! Tests of the placement by mates: the edits of the mates, the completion of alignment, side and lock, the solve at
//! the regeneration (only of what changed, a sub-assembly before its parent), previews, moving and dragging by the
//! mates, and deleting components with or without their mates.

use std::sync::Arc;

use pm_features::FeaturesReference;
use pm_naming::Name;
use pm_numerics::{CONSTRAINT_RESOLUTION, Vec3};

use crate::solve_tests::{assert_same_pose, component_state, face, face_on, round_face, statuses, two_blocks, vertex};
use crate::tests::{along_x, block, canonical, insert, round};
use crate::*;

/// The settings of a mate of `kind` with nothing chosen.
fn settings(kind: MateKind) -> MateSettings {
    MateSettings {
        kind,
        alignment: None,
        side: None,
        limits: None,
    }
}

/// B's bottom coincident with A's top, alignment and side left to the completion.
fn bottom_on_top(document: &AssemblyDocument, a: &Name, b: &Name) -> MateSettings {
    settings(MateKind::Coincident {
        a: face(document, b, -Vec3::Z),
        b: face(document, a, Vec3::Z),
    })
}

/// The stored pose of the component `name` of the root.
fn stored(document: &AssemblyDocument, name: &Name) -> Pose {
    document.component(name).expect("a component").pose
}

/// The solution of the root's mates at the last solve.
fn root_solution(document: &AssemblyDocument) -> &MateSolution {
    document.mate_solution(document.root()).expect("the root is solved")
}

#[test]
fn an_added_mate_is_completed_and_solved_at_the_regeneration() {
    let start = Pose::translation(Vec3::new(30.0, 0.0, 12.0));
    let (mut document, a, b) = two_blocks(start);
    let name = document.add_mate(bottom_on_top(&document, &a, &b)).expect("added");
    let mate = document.mate(&name).expect("the mate");
    assert_eq!(
        mate.alignment,
        Some(Alignment::AntiAligned),
        "the normals point against each other"
    );
    assert_eq!(stored(&document, &b), start, "an edit does not solve");
    document.regenerate();
    assert_same_pose(&stored(&document, &b), &Pose::translation(Vec3::new(30.0, 0.0, 5.0)));
    let solution = root_solution(&document);
    assert_eq!(statuses(solution), vec![MateStatus::Holds]);
    assert_eq!(component_state(solution, &b), ComponentState::Free(3));
}

#[test]
fn the_completion_takes_the_nearer_choice_and_else_the_default_of_the_kind() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    // B's side face +X stands perpendicular to A's top: neither alignment is nearer.
    let side_on_top = |document: &AssemblyDocument, kind: fn(MateReference, MateReference) -> MateKind| {
        settings(kind(face(document, &b, Vec3::X), face(document, &a, Vec3::Z)))
    };
    let coincident = side_on_top(&document, |a, b| MateKind::Coincident { a, b });
    let parallel = side_on_top(&document, |a, b| MateKind::Parallel { a, b });
    let faces = document.add_mate(coincident).expect("added");
    let directions = document.add_mate(parallel).expect("added");
    assert_eq!(
        document.mate(&faces).expect("a mate").alignment,
        Some(Alignment::AntiAligned)
    );
    assert_eq!(
        document.mate(&directions).expect("a mate").alignment,
        Some(Alignment::Aligned)
    );
    // A distance takes the side B lies on: above A's top, and below once B is moved under A.
    let distance = |document: &AssemblyDocument| {
        settings(MateKind::Distance {
            a: face(document, &b, -Vec3::Z),
            b: face(document, &a, Vec3::Z),
            distance: 3.0,
        })
    };
    let above = document.add_mate(distance(&document)).expect("added");
    assert_eq!(document.mate(&above).expect("a mate").side, Some(Side::Positive));
    document
        .move_component(&b, Pose::translation(Vec3::new(30.0, 0.0, -30.0)))
        .expect("moved");
    let below = document.add_mate(distance(&document)).expect("added");
    assert_eq!(document.mate(&below).expect("a mate").side, Some(Side::Negative));
}

#[test]
fn a_lock_keeps_the_relative_pose_its_components_have_when_it_is_added() {
    let start = turned_pose();
    let (mut document, a, b) = two_blocks(start);
    let whole = |name: &Name| {
        MateReference::On(OccurrenceReference {
            path: OccurrencePath::top(name.clone()),
            reference: None,
        })
    };
    let lock = MateKind::Lock {
        a: whole(&b),
        b: whole(&a),
        relative: Pose::IDENTITY,
    };
    let name = document.add_mate(settings(lock)).expect("added");
    let MateKind::Lock { relative, .. } = &document.mate(&name).expect("a mate").kind else {
        panic!("a lock")
    };
    assert_same_pose(relative, &start);
    document.regenerate();
    assert_eq!(stored(&document, &b), start, "the lock holds where it was made");
    assert_eq!(component_state(root_solution(&document), &b), ComponentState::Free(0));
}

/// A pose turned about z and shifted off A.
fn turned_pose() -> Pose {
    crate::tests::turned(0.3, Vec3::new(25.0, 4.0, 9.0))
}

#[test]
fn an_edit_keeps_the_name_and_the_suppression_and_a_refused_edit_changes_nothing() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    let name = document.add_mate(bottom_on_top(&document, &a, &b)).expect("added");
    document.suppress_mate(&name, true).expect("suppressed");
    let distance = |value: f64| {
        settings(MateKind::Distance {
            a: face(&document, &b, -Vec3::Z),
            b: face(&document, &a, Vec3::Z),
            distance: value,
        })
    };
    let (good, bad) = (distance(2.0), distance(-1.0));
    document.edit_mate(&name, good).expect("edited");
    let edited = document.mate(&name).expect("the mate").clone();
    assert!(edited.suppressed && matches!(edited.kind, MateKind::Distance { .. }));
    let refused = document.edit_mate(&name, bad);
    assert!(matches!(
        refused,
        Err(AssemblyError::Mate(ref error))
            if matches!(**error, MateError::Parameter { error: MateParameterError::DistanceNegative { .. }, .. })
    ));
    assert_eq!(document.mate(&name).expect("the mate"), &edited);
    document.regenerate();
    assert_eq!(statuses(root_solution(&document)), vec![MateStatus::Suppressed]);
    let unknown = pm_naming::Name::numbered(None, pm_naming::Token::Mate, 9);
    assert!(matches!(
        document.suppress_mate(&unknown, false),
        Err(AssemblyError::UnknownName { .. })
    ));
    assert!(document.delete_mates(&[name.clone(), unknown]).is_err());
    document.delete_mates(&[name]).expect("deleted");
    assert!(document.root_assembly().mates().is_empty());
}

#[test]
fn a_refused_mate_leaves_the_document_as_it_was() {
    let (mut document, _, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    let counters = document.root_assembly().counters().clone();
    // Two faces of B: both sides lie in one occurrence.
    let same = settings(MateKind::Coincident {
        a: face(&document, &b, -Vec3::Z),
        b: face(&document, &b, Vec3::Z),
    });
    assert!(matches!(
        document.add_mate(same),
        Err(AssemblyError::Mate(ref error)) if matches!(**error, MateError::SameOccurrence { .. })
    ));
    assert!(document.root_assembly().mates().is_empty());
    assert_eq!(document.root_assembly().counters(), &counters, "no name is drawn");
}

#[test]
fn deleting_a_component_takes_its_mates_along_or_leaves_them_lost() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    let third = insert(
        &mut document,
        block(5.0, 5.0, 5.0),
        "C",
        Pose::translation(Vec3::new(-20.0, 0.0, 9.0)),
    );
    let pattern = document
        .add_pattern(vec![third.clone()], along_x(2, 10.0), vec![None], Vec::new())
        .expect("added");
    document.regenerate();
    let on_b = document.add_mate(bottom_on_top(&document, &a, &b)).expect("added");
    let instance = pm_features::CopyOf {
        owner: pattern.clone(),
        instance: Some(pm_features::PatternFeature::instance_name(&pattern, (2, 1))),
    }
    .copied(&third);
    let on_instance = settings(MateKind::Coincident {
        a: face_on(&document, &third, &instance, -Vec3::Z),
        b: face(&document, &a, Vec3::Z),
    });
    let on_c = document.add_mate(on_instance).expect("added");
    assert_eq!(document.mates_on(std::slice::from_ref(&third)), vec![on_c.clone()]);
    assert_eq!(document.mates_on(std::slice::from_ref(&b)), vec![on_b.clone()]);

    let mut without = document.clone();
    without
        .delete_components(std::slice::from_ref(&b), false)
        .expect("deleted");
    without.regenerate();
    assert_eq!(without.root_assembly().mates().len(), 2);
    let solution = root_solution(&without);
    assert_eq!(statuses(solution), vec![MateStatus::Failed, MateStatus::Holds]);
    assert!(matches!(
        solution.errors.as_slice(),
        [MateError::Reference { error, .. }] if matches!(**error, AssemblyError::ComponentLost { .. })
    ));

    document.delete_components(&[b, third], true).expect("deleted");
    assert!(document.root_assembly().mates().is_empty());
}

#[test]
fn moving_a_component_by_its_mates_keeps_them_holding() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    document.add_mate(bottom_on_top(&document, &a, &b)).expect("added");
    document.regenerate();
    document
        .move_by_mates(&b, Pose::translation(Vec3::new(40.0, 3.0, 20.0)))
        .expect("moved");
    assert_same_pose(&stored(&document, &b), &Pose::translation(Vec3::new(40.0, 3.0, 5.0)));
    // The fixed A is put where it is asked to be; B follows it at the regeneration.
    document
        .move_by_mates(&a, Pose::translation(Vec3::new(0.0, 0.0, 2.0)))
        .expect("moved");
    assert_eq!(stored(&document, &a), Pose::translation(Vec3::new(0.0, 0.0, 2.0)));
    document.regenerate();
    assert_same_pose(&stored(&document, &b), &Pose::translation(Vec3::new(40.0, 3.0, 7.0)));
    assert!(matches!(
        document.move_by_mates(&b, Pose::translation(Vec3::X * 1e12)),
        Err(AssemblyError::PoseOutside)
    ));
}

#[test]
fn a_drag_slides_a_block_on_its_face_and_leaves_a_fully_defined_one() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 5.0)));
    document.add_mate(bottom_on_top(&document, &a, &b)).expect("added");
    document.regenerate();
    document
        .drag(&b, Vec3::ZERO, Vec3::new(50.0, 20.0, 30.0))
        .expect("dragged");
    let corner = stored(&document, &b).apply_point(Vec3::ZERO);
    assert!(
        Vec3::new(corner.x - 50.0, corner.y - 20.0, corner.z - 5.0).length() < 1e-2,
        "{corner:?}"
    );
    assert!((stored(&document, &b).apply_point(Vec3::new(10.0, 10.0, 0.0)).z - 5.0).abs() < CONSTRAINT_RESOLUTION);

    // Pinned at a corner and two sides: nothing moves.
    let pinned = settings(MateKind::Coincident {
        a: vertex(&document, &b, Vec3::ZERO),
        b: vertex(&document, &a, Vec3::new(20.0, 10.0, 5.0)),
    });
    document.add_mate(pinned).expect("added");
    let parallel = settings(MateKind::Parallel {
        a: face(&document, &b, Vec3::X),
        b: face(&document, &a, Vec3::X),
    });
    document.add_mate(parallel).expect("added");
    document.regenerate();
    assert_eq!(component_state(root_solution(&document), &b), ComponentState::Free(0));
    let before = stored(&document, &b);
    document
        .drag(&b, Vec3::ZERO, Vec3::new(-50.0, 0.0, 0.0))
        .expect("dragged");
    assert_same_pose(&stored(&document, &b), &before);
}

#[test]
fn a_regeneration_solves_only_assemblies_whose_definitions_changed() {
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 12.0)));
    document.add_mate(bottom_on_top(&document, &a, &b)).expect("added");
    document.regenerate();
    let solved = |document: &AssemblyDocument| {
        document
            .entry(document.root())
            .and_then(|e| e.solved.clone())
            .expect("solved")
    };
    let first = solved(&document);
    document.regenerate();
    assert!(
        Arc::ptr_eq(&first, &solved(&document)),
        "nothing changed: not solved again"
    );
    document
        .move_component(&b, Pose::translation(Vec3::new(30.0, 0.0, 40.0)))
        .expect("moved");
    document.regenerate();
    assert!(!Arc::ptr_eq(&first, &solved(&document)));
    assert_same_pose(&stored(&document, &b), &Pose::translation(Vec3::new(30.0, 0.0, 5.0)));
}

#[test]
fn a_sub_assembly_is_solved_before_the_assembly_that_places_it() {
    // In S: Q (10 high) on the fixed P (5 high).
    let (mut sub, p, q) = two_blocks(Pose::translation(Vec3::new(0.0, 0.0, 12.0)));
    sub.add_mate(bottom_on_top(&sub, &p, &q)).expect("added");
    let mut top = AssemblyDocument::new("Top".into());
    let base = insert(&mut top, block(20.0, 10.0, 5.0), "Base", Pose::IDENTITY);
    let fixed = ComponentSettings {
        fixed: Some(true),
        ..ComponentSettings::default()
    };
    top.set_component(&base, fixed).expect("fixed");
    let at = Pose::translation(Vec3::new(0.0, 0.0, -40.0));
    let s = top
        .insert_component(Incoming::Document(sub), at, &canonical)
        .expect("inserted");
    top.regenerate();
    let sub_id = top.component(&s).expect("S").definition;
    let in_s = |top: &AssemblyDocument, name: &Name| {
        top.definition(sub_id)
            .assembly()
            .expect("an assembly")
            .component(name)
            .expect("a component")
            .clone()
    };
    let q_state = top.state(in_s(&top, &q).definition).expect("a part");
    let q_top = pm_naming::Reference::new(q_state, crate::tests::face(q_state, Vec3::Z)).expect("the face");
    // Q's top touches Base's bottom.
    let kind = MateKind::Coincident {
        a: MateReference::On(OccurrenceReference {
            path: OccurrencePath::new(vec![s.clone(), q.clone()]),
            reference: Some(q_top),
        }),
        b: face(&top, &base, -Vec3::Z),
    };
    top.add_mate(settings(kind)).expect("added");
    top.regenerate();
    // P grows to 8: both S and the root are to be solved again, S first, so that Q's top still touches.
    top.set_part(in_s(&top, &p).definition, block(20.0, 10.0, 8.0))
        .expect("set");
    top.regenerate();
    let q_in_s = in_s(&top, &q).pose;
    assert_same_pose(&q_in_s, &Pose::translation(Vec3::new(0.0, 0.0, 8.0)));
    let q_top_z = stored(&top, &s)
        .apply_point(q_in_s.apply_point(Vec3::new(0.0, 0.0, 10.0)))
        .z;
    assert!(q_top_z.abs() < CONSTRAINT_RESOLUTION, "{q_top_z}");
    assert_eq!(statuses(root_solution(&top)), vec![MateStatus::Holds]);
    assert_eq!(
        statuses(top.mate_solution(sub_id).expect("S is solved")),
        vec![MateStatus::Holds]
    );
}

#[test]
fn a_restored_assembly_refuses_a_mate_that_breaks_its_invariant() {
    let top = MateReference::Assembly(BaseGeometry::Plane(pm_features::BasePlane::Top));
    let mate = Mate {
        name: pm_naming::Name::numbered(None, pm_naming::Token::Mate, 1),
        kind: MateKind::Distance {
            a: top.clone(),
            b: top,
            distance: -2.0,
        },
        alignment: None,
        side: None,
        limits: None,
        suppressed: false,
    };
    let mut counters = pm_naming::NameCounters::new();
    counters.raise(pm_naming::Token::Mate, 2);
    let restored = |mates: Vec<Mate>| {
        Assembly::restore(AssemblyObjects {
            mates,
            counters: counters.clone(),
            ..AssemblyObjects::default()
        })
    };
    assert_eq!(restored(vec![mate.clone()]), Err(Malformed::Mates));
    let mut valid = mate.clone();
    valid.kind = MateKind::Coincident {
        a: MateReference::Assembly(BaseGeometry::Plane(pm_features::BasePlane::Top)),
        b: MateReference::Assembly(BaseGeometry::Plane(pm_features::BasePlane::Front)),
    };
    assert!(restored(vec![valid.clone()]).is_ok());
    assert_eq!(restored(vec![valid.clone(), valid]), Err(Malformed::Names));
    let mut high = mate;
    high.name = pm_naming::Name::numbered(None, pm_naming::Token::Mate, 2);
    high.kind = MateKind::Parallel {
        a: MateReference::Assembly(BaseGeometry::Plane(pm_features::BasePlane::Top)),
        b: MateReference::Assembly(BaseGeometry::Plane(pm_features::BasePlane::Front)),
    };
    assert_eq!(restored(vec![high]), Err(Malformed::Counters));
}

#[test]
fn a_pair_of_references_supports_the_kinds_its_case_tables_have_equations_for() {
    use MateCode::{
        Angle, Coincident, Concentric, Distance, LinearCoupler, Lock, Parallel, Perpendicular, ProfileCentre, Tangent,
    };
    let (mut document, a, b) = two_blocks(Pose::translation(Vec3::new(30.0, 0.0, 5.0)));
    let rod = insert(&mut document, round(4.0, 10.0), "Rod", Pose::IDENTITY);
    // Of another height: the canonical form of a test part tells parts apart by their features, not their sketches.
    let pin = insert(&mut document, round(5.0, 12.0), "Pin", Pose::IDENTITY);
    document.regenerate();
    // Two planar faces: everything with a direction and a distance, the centres of their profiles, a travel along
    // their normals; no axes to share, no touch of round faces, no edge to follow.
    let planes = document
        .mate_kinds(&face(&document, &b, -Vec3::Z), &face(&document, &a, Vec3::Z))
        .expect("resolved");
    assert_eq!(
        planes.kinds,
        [
            Coincident,
            Parallel,
            Perpendicular,
            Distance,
            Angle,
            Lock,
            ProfileCentre,
            LinearCoupler
        ]
    );
    assert_eq!(planes.first, Coincident);
    // Two cylinders of different radii: not onto each other, but on one axis or touching.
    let (rod_face, pin_face) = (round_face(&document, &rod), round_face(&document, &pin));
    let rods = document.mate_kinds(&rod_face, &pin_face).expect("resolved");
    assert!(!rods.kinds.contains(&Coincident), "{rods:?}");
    // A round face has no planar profile.
    assert!(!rods.kinds.contains(&ProfileCentre), "{rods:?}");
    assert!(rods.kinds.contains(&Tangent) && rods.kinds.contains(&Lock), "{rods:?}");
    assert_eq!(rods.first, Concentric);
    // Each kind offered is one a mate can be added with.
    for code in &rods.kinds {
        let mut added = document.clone();
        let kind = code
            .kind(rod_face.clone(), pin_face.clone())
            .expect("a kind offered has the roles of a pair");
        added.add_mate(settings(kind)).expect("a kind the pair supports");
    }
    // One occurrence on both sides: no kind; the error names the mate the pair would be added as.
    let same = document.mate_kinds(&face(&document, &a, Vec3::Z), &face(&document, &a, -Vec3::Z));
    let next = document.root_assembly().next_name(pm_naming::Token::Mate);
    match same {
        Err(AssemblyError::Mate(error)) => {
            assert!(
                matches!(*error, MateError::SameOccurrence { ref mate } if *mate == next),
                "{error:?}"
            );
        }
        other => panic!("{other:?}"),
    }
    // A reference in a suppressed occurrence has no element: every kind of two references, as adding takes any.
    let suppressed = ComponentSettings {
        suppressed: Some(true),
        ..ComponentSettings::default()
    };
    document.set_component(&rod, suppressed).expect("a component");
    document.regenerate();
    let unknown = document.mate_kinds(&rod_face, &pin_face).expect("resolved");
    let pairs: Vec<MateCode> = MateCode::ALL
        .into_iter()
        .filter(|code| code.kind(rod_face.clone(), pin_face.clone()).is_some())
        .collect();
    assert_eq!(unknown.kinds, pairs);
    assert_eq!(unknown.first, Coincident);
}
