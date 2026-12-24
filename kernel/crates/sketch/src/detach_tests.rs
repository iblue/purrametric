//! Tests of the content of a copy of a sketch: what it keeps, what it holds, removes and breaks, the names it takes,
//! and the held derivations it builds into.

use pm_geometry::Frame;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Vec2, Vec3};

use crate::constraint::{GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedEntity, DerivedKey};
use crate::detach::CopyLoss;
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::place::FacesLaidFlat;
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{Mantle, Nowhere, condition, created, dimension, empty, sketch_name};

/// The name of model object `number`, e.g. an edge.
fn model(number: u32) -> Name {
    Name::numbered(None, Token::Import, number)
}

/// The name of the copy, Sketch 7.
fn copy_name() -> Name {
    Name::numbered(None, Token::Sketch, 7)
}

/// The line from (0, 0) to (10, 0) projected from edge 1, with its two ends, as a projection yields it.
fn projected_edge() -> Derived {
    let edge = model(1);
    let mut derived = Derived::in_space(SketchSpace::Planar);
    let start = derived.point(DerivedKey::new(Token::Start, vec![edge.clone()]), Vec3::ZERO);
    let end = derived.point(
        DerivedKey::new(Token::End, vec![edge.clone()]),
        Vec3::new(10.0, 0.0, 0.0),
    );
    derived.entities.push(DerivedEntity {
        key: DerivedKey::new(Token::Projected, vec![edge]),
        geometry: EntityGeometry::Line(LineEntity { start, end }),
    });
    derived
}

/// A planar sketch with the projection of edge 1 and, above it, a triangle of the user on its ends, its apex 5 above
/// the edge: the sketch and the names each edit created.
fn on_an_edge() -> (Sketch, Vec<Vec<Name>>) {
    empty()
        .edit(&[
            SketchEdit::AddDerivation {
                kind: DerivationKind::Convert,
                sources: vec![Reference::restore(EntityKind::Edge, model(1))],
                construction: false,
                derived: projected_edge(),
            },
            SketchEdit::AddPoint {
                position: Vec3::new(4.0, 5.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(0, 2),
                    end: created(1, 0),
                }),
                construction: false,
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(1, 0),
                    end: created(0, 3),
                }),
                construction: false,
            },
            dimension(V::PointLineDistance {
                point: created(1, 0),
                line: created(0, 1),
                value: 5.0,
            }),
        ])
        .expect("the triangle solves")
}

#[test]
fn a_copy_keeps_every_object_of_the_user_and_holds_its_derivations() {
    let (sketch, names) = on_an_edge();
    let (content, lost) = sketch.copy_content();
    assert_eq!(
        lost,
        vec![CopyLoss::Held {
            derivation: names[0][0].clone(),
            kind: DerivationKind::Convert,
            sources: vec![Reference::restore(EntityKind::Edge, model(1))],
        }]
    );
    let original = sketch.content();
    assert_eq!(content.points, original.points, "every point at its position");
    assert_eq!(content.entities, original.entities);
    assert_eq!(content.constraints, original.constraints);
    let held = &content.derivations[0];
    assert!(held.held && held.sources.is_empty());
    assert_eq!(
        (held.name.clone(), held.kind),
        (names[0][0].clone(), DerivationKind::Convert)
    );
}

#[test]
fn a_held_derivation_keeps_what_it_yields_and_the_solve_keeps_every_point() {
    let (sketch, _) = on_an_edge();
    let (content, _) = sketch.copy_content();
    let copy = Sketch::from_content(sketch_name(), Frame::WORLD, content).expect("the copy builds");
    assert!(copy.sources().is_empty(), "nothing outside the sketch");
    assert_eq!(copy.live_derivations().count(), 0);
    // Brought up to date as its feature does: nothing to derive, and the solve keeps every point where it is.
    let solved = copy.with_derived(&[], &Nowhere).expect("the copy solves");
    for ((_, a), (_, b)) in solved.points().zip(sketch.points()) {
        assert_eq!((a.name.clone(), a.position), (b.name.clone(), b.position));
    }
    let names = |s: &Sketch| -> Vec<Name> { s.regions().expect("regions").into_iter().map(|r| r.name).collect() };
    assert_eq!(names(&solved), names(&sketch));
    // What it does no longer changes: it has no sources to derive from.
    let derivation = SketchRef::Name(solved.derivations().next().expect("held").1.name.clone());
    let again = solved.edit(&[SketchEdit::SetDerivationKind {
        derivation: derivation.clone(),
        kind: DerivationKind::Convert,
        derived: projected_edge(),
    }]);
    assert!(matches!(again, Err(SketchError::Held(_))));
    // It is removed as every derivation: the triangle keeps its corners as points of the user.
    let (removed, _) = solved
        .edit(&[SketchEdit::RemoveDerivation { derivation }])
        .expect("removed");
    assert_eq!(removed.derivations().count(), 0);
    assert_eq!(removed.entities().count(), 2);
}

#[test]
fn renamed_the_copy_names_every_object_and_region_after_itself() {
    let (sketch, _) = on_an_edge();
    let (content, _) = sketch.copy_content();
    let renamed = content.renamed(&sketch_name(), &copy_name());
    let copy = Sketch::from_content(copy_name(), Frame::WORLD, renamed).expect("the copy builds");
    for ((_, a), (_, b)) in copy.points().zip(sketch.points()) {
        assert_eq!(a.name, b.name.renamed(&sketch_name(), &copy_name()));
        assert_eq!(a.position, b.position);
    }
    for ((_, a), (_, b)) in copy.constraints().zip(sketch.constraints()) {
        assert_eq!(a.name, b.name.renamed(&sketch_name(), &copy_name()));
    }
    let regions: Vec<Name> = sketch
        .regions()
        .expect("regions")
        .iter()
        .map(|r| r.name.renamed(&sketch_name(), &copy_name()))
        .collect();
    let copied: Vec<Name> = copy
        .regions()
        .expect("regions")
        .iter()
        .map(|r| r.name.clone())
        .collect();
    assert_eq!(copied, regions);
    // The next object of the copy is numbered after the last of the source.
    let (next, line) = copy.add_point(Vec3::new(1.0, 1.0, 0.0)).expect("a point");
    let (_, of_source) = sketch.add_point(Vec3::new(1.0, 1.0, 0.0)).expect("a point");
    assert_eq!(line, of_source.renamed(&sketch_name(), &copy_name()));
    assert!(next.point_id(&line).is_ok());
}

/// The boundary of a mantle as its Faces yield it: the line from (−1, 0) to (1, 0), named after edge 1.
fn mantle_boundary() -> Derived {
    let edge = model(1);
    let mut boundary = Derived::in_space(SketchSpace::Planar);
    let start = boundary.point(
        DerivedKey::new(Token::Start, vec![edge.clone()]),
        Vec3::new(-1.0, 0.0, 0.0),
    );
    let end = boundary.point(
        DerivedKey::new(Token::End, vec![edge.clone()]),
        Vec3::new(1.0, 0.0, 0.0),
    );
    boundary.entities.push(DerivedEntity {
        key: DerivedKey::new(Token::Projected, vec![edge]),
        geometry: EntityGeometry::Line(LineEntity { start, end }),
    });
    boundary
}

/// A Surface Sketch on a mantle of radius 1 with the boundary above and a line of the user from the end of the
/// boundary up to (1, 3), held vertical: the sketch, the boundary, the line and its constraint.
fn on_a_mantle() -> (Sketch, Name, Name, Name) {
    let surface =
        Sketch::new_on_faces(sketch_name(), Frame::WORLD, Mantle::of(1.0), &mantle_boundary()).expect("the boundary");
    let boundary = surface.derivation(surface.boundary().expect("a boundary")).clone();
    let end = boundary.yielded_name(&DerivedKey::new(Token::End, vec![model(1)]));
    let (sketch, names) = surface
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(1.0, 3.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: SketchRef::Name(end),
                    end: created(0, 0),
                }),
                construction: false,
            },
            condition(G::VerticalLine { line: created(1, 0) }),
        ])
        .expect("solves");
    (sketch, boundary.name, names[1][0].clone(), names[2][0].clone())
}

#[test]
fn a_copy_of_a_surface_sketch_removes_its_boundary_and_forgets_its_faces() {
    let (sketch, boundary, line, vertical) = on_a_mantle();
    let (content, lost) = sketch.copy_content();
    assert_eq!(
        lost,
        vec![CopyLoss::Boundary {
            derivation: boundary,
            constraints: Vec::new(),
        }],
        "the vertical holds the line of the user, not the boundary"
    );
    assert!(content.faces.is_none() && content.derivations.is_empty());
    assert!(
        content
            .points
            .iter()
            .all(|p| p.place.is_none() && p.derivations.is_empty())
    );
    // The line keeps its end where the boundary ended, now a point of the user.
    let entity = content
        .entities
        .iter()
        .find(|e| e.name == line)
        .expect("the line stays");
    let start = &entity.geometry.points()[0];
    let point = content.points.iter().find(|p| p.name == *start).expect("its start");
    assert_eq!(point.position, Vec3::new(1.0, 0.0, 0.0));
    assert!(content.constraints.iter().any(|c| c.name == vertical));
    // On a plane the copy is a planar sketch like any other.
    let copy = Sketch::from_content(sketch_name(), Frame::WORLD, content).expect("the copy builds");
    assert!(copy.boundary().is_none() && copy.turn_motion().is_none());
}

#[test]
fn off_its_faces_a_sketch_loses_its_boundary_and_keeps_its_derivations_live() {
    let (sketch, boundary, line, _) = on_a_mantle();
    let (off, lost) = sketch.off_faces();
    assert_eq!(
        lost,
        vec![CopyLoss::Boundary {
            derivation: boundary,
            constraints: Vec::new(),
        }]
    );
    assert!(off.boundary().is_none() && off.content().faces.is_none());
    assert!(off.object(&line).is_ok(), "the line of the user stays");
    // A sketch on no Faces stays as it is: its derivation is live, with its source.
    let (sketch, names) = on_an_edge();
    let (off, lost) = sketch.off_faces();
    assert!(lost.is_empty());
    let (_, derivation) = off.live_derivations().next().expect("the conversion stays live");
    assert_eq!(derivation.name, names[0][0]);
    assert_eq!(derivation.sources, [Reference::restore(EntityKind::Edge, model(1))]);
}

#[test]
fn a_constraint_on_the_boundary_goes_with_it() {
    let (sketch, boundary, _, _) = on_a_mantle();
    let surface_boundary = sketch.derivation(sketch.boundary().expect("a boundary")).clone();
    let edge = surface_boundary.yielded_name(&DerivedKey::new(Token::Projected, vec![model(1)]));
    let (sketch, names) = sketch
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(0.0, 2.0, 0.0),
            },
            dimension(V::PointLineDistance {
                point: created(0, 0),
                line: SketchRef::Name(edge),
                value: 2.0,
            }),
        ])
        .expect("solves");
    let (content, lost) = sketch.copy_content();
    assert_eq!(
        lost,
        vec![CopyLoss::Boundary {
            derivation: boundary,
            constraints: vec![names[1][0].clone()],
        }]
    );
    assert!(content.constraints.iter().all(|c| c.name != names[1][0]));
}

#[test]
fn a_copy_breaks_the_relations_across_turns() {
    // A point and a line from it to its copy one turn on: the copy point stays, as a point of the user.
    let surface = Sketch::new_on_faces(
        sketch_name(),
        Frame::WORLD,
        Mantle::of(1.0),
        &Derived::in_space(SketchSpace::Planar),
    )
    .expect("no boundary to solve");
    let (sketch, names) = surface
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(1.0, 2.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(0, 0),
                    end: SketchRef::OnTurn {
                        of: Box::new(created(0, 0)),
                        turn: 1,
                    },
                }),
                construction: false,
            },
        ])
        .expect("solves");
    let (_, copy_point) = sketch
        .points()
        .find(|(_, p)| p.copy.is_some())
        .expect("the copy point of the ring");
    let copy_point = copy_point.clone();
    let (content, lost) = sketch.copy_content();
    let boundary = sketch.derivation(sketch.boundary().expect("a boundary")).name.clone();
    assert_eq!(
        lost,
        vec![
            CopyLoss::Boundary {
                derivation: boundary,
                constraints: Vec::new(),
            },
            CopyLoss::Turns {
                points: vec![copy_point.name.clone()],
                entities: Vec::new(),
                constraints: Vec::new(),
            },
        ]
    );
    let point = content.points.iter().find(|p| p.name == copy_point.name).expect("kept");
    assert!(point.copy.is_none());
    assert_eq!(point.position, copy_point.position, "where it was, one turn on");
    let copy = Sketch::from_content(sketch_name(), Frame::WORLD, content).expect("builds on a plane");
    let line = copy.entity(copy.entity_id(&names[1][0]).expect("the line"));
    assert_eq!(line.geometry.points().len(), 2);
}

#[test]
fn a_copy_entity_on_another_turn_goes_with_the_constraints_on_it() {
    let surface = Sketch::new_on_faces(
        sketch_name(),
        Frame::WORLD,
        Mantle::of(1.0),
        &Derived::in_space(SketchSpace::Planar),
    )
    .expect("no boundary to solve");
    // A line, and a point held on its copy one turn on.
    let (sketch, names) = surface
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(0.0, 0.0, 0.0),
            },
            SketchEdit::AddPoint {
                position: Vec3::new(0.0, 4.0, 0.0),
            },
            SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(0, 0),
                    end: created(1, 0),
                }),
                construction: false,
            },
            SketchEdit::AddPoint {
                position: Vec3::new(std::f64::consts::TAU, 1.0, 0.0),
            },
            condition(G::PointOnCurve {
                point: created(3, 0),
                curve: SketchRef::OnTurn {
                    of: Box::new(created(2, 0)),
                    turn: 1,
                },
            }),
        ])
        .expect("solves");
    let copy_entity = sketch
        .entities()
        .find(|(_, e)| e.copy.is_some())
        .expect("the copy of the line")
        .1
        .name
        .clone();
    let (content, lost) = sketch.copy_content();
    let CopyLoss::Turns {
        points,
        entities,
        constraints,
    } = lost.last().expect("the turns")
    else {
        panic!("the turns come last, got {lost:?}");
    };
    assert!(points.is_empty(), "the points of the copy line went with it");
    assert_eq!(*entities, vec![copy_entity]);
    assert_eq!(*constraints, vec![names[4][0].clone()]);
    assert!(content.entities.iter().all(|e| e.copy.is_none()));
    assert!(content.points.iter().all(|p| p.copy.is_none()));
}

#[test]
fn laid_on_faces_the_content_gets_a_boundary_its_faces_yield() {
    let (sketch, _) = on_an_edge();
    let (content, _) = sketch.copy_content();
    // Wide enough that the triangle lies on its main turn.
    let mantle = Mantle::of(2.0);
    let on_faces = content
        .renamed(&sketch_name(), &copy_name())
        .on_faces(&copy_name(), mantle.turns().motion());
    let boundary = on_faces.derivations.last().expect("the boundary");
    assert_eq!(boundary.kind, DerivationKind::Boundary);
    assert_eq!(boundary.name, Name::numbered(Some(copy_name()), Token::Boundary, 1));
    let copy = Sketch::from_content(copy_name(), Frame::WORLD, on_faces).expect("a Surface Sketch");
    assert!(copy.boundary().is_some());
    // Laid on its Faces and brought up to date as its feature does: the boundary appears, every point stays.
    let laid = copy.laid_on(Frame::WORLD, mantle);
    let solved = laid.with_derived(&[mantle_boundary()], &Nowhere).expect("solves");
    assert_eq!(solved.entities().count(), sketch.entities().count() + 1);
    for (_, p) in sketch.points() {
        let name = p.name.renamed(&sketch_name(), &copy_name());
        let id = solved.point_id(&name).expect("every point of the source");
        assert_eq!(solved.point(id).position, p.position);
    }
    // The apex of the triangle takes its place on the mantle from where it lies.
    let apex = sketch
        .points()
        .nth(3)
        .expect("the apex")
        .1
        .name
        .renamed(&sketch_name(), &copy_name());
    let place = solved
        .place_of_point(solved.point_id(&apex).expect("the apex"))
        .expect("a place");
    assert_eq!(place.turn, 0);
    assert!((place.place.parameters.uv - Vec2::new(2.0, 5.0)).length() < 1e-12);
}
