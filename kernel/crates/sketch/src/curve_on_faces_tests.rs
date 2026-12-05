//! Tests of the Curve on the Faces a fixed curve of a Surface Sketch keeps: its maps carried to another parameter and
//! to a part of its range, and the Curve carried by the sketch through a derivation, its content and the copies of the
//! curve on other turns.

use std::sync::Arc;

use pm_geometry::{Curve, CurveEval, Cylinder, Frame, Line, Line2, PCurve, Surface};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{Vec2, Vec3};

use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::curve_on_faces::CurveOnFaces;
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SketchRef};
use crate::entity::{EntityGeometry, FixedCurveEntity};
use crate::sketch::{Sketch, SketchSpace};
use crate::test_support::{Mantle, sketch_name};

/// The radius of the mantle the tests lay their curves on.
const RADIUS: f64 = 2.0;

/// The name of the Edge numbered `n` of a model.
fn edge(n: u32) -> Name {
    Name::numbered(None, Token::SideEdge, n)
}

/// A generator of the mantle of radius [`RADIUS`] about z at the angle 0, from the height 0 to 3, as the Curve on the
/// Faces of a fixed curve whose parameter t is twice the height plus 1: the Curve at (t − 1) / 2, and its curve in the
/// parameter plane, the line u = 0 along v, at the same height. Its start crosses the Edge numbered 1 at its parameter
/// 0.25, its end the Edge numbered 2 at 0.75.
fn generator() -> CurveOnFaces {
    let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    CurveOnFaces {
        face: Name::numbered(None, Token::Face, 1),
        surface: Surface::Cylinder(Cylinder::new(axis, RADIUS)),
        curve: Curve::Line(Line::new(Vec3::new(RADIUS, 0.0, 0.0), Vec3::Z)),
        curve_map: (0.5, -0.5),
        pcurve: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y)),
        pcurve_map: (0.5, -0.5),
        range: (1.0, 7.0),
        edge: None,
        ends: [Some((edge(1), 0.25)), Some((edge(2), 0.75))],
    }
}

/// The parameter of the Curve of `kept` at the parameter `t` of the curve it is kept for.
fn on_curve(kept: &CurveOnFaces, t: f64) -> Vec3 {
    kept.curve.eval(kept.curve_map.0 * t + kept.curve_map.1)
}

#[test]
fn a_reparametrized_curve_on_the_faces_gives_the_same_points_at_the_same_places() {
    let kept = generator();
    // A curve along the same one at three times the speed, from 1 on: t = 3 t′ + 1, so t′ runs from 0 to 2.
    let moved = kept.reparametrized(3.0, 1.0);
    assert_eq!(moved.range, (0.0, 2.0));
    assert_eq!(
        moved.ends, kept.ends,
        "the same direction keeps the ends where they are"
    );
    for t in [0.0, 0.5, 1.25, 2.0] {
        assert!(on_curve(&moved, t).coincides(on_curve(&kept, 3.0 * t + 1.0), 1e-12));
        let (s, h) = moved.pcurve_map;
        let (s0, h0) = kept.pcurve_map;
        assert!((s * t + h - (s0 * (3.0 * t + 1.0) + h0)).abs() < 1e-12);
    }
}

#[test]
fn a_reparametrization_against_the_curve_swaps_the_ends_of_its_range() {
    let kept = generator();
    // The same curve run backwards: t = 8 − t′, from 1 to 7.
    let turned = kept.reparametrized(-1.0, 8.0);
    assert_eq!(turned.range, (1.0, 7.0));
    assert_eq!(turned.ends, [kept.ends[1].clone(), kept.ends[0].clone()]);
    // Its start is the old end, at the height 3.
    assert!(on_curve(&turned, 1.0).coincides(Vec3::new(RADIUS, 0.0, 3.0), 1e-12));
}

#[test]
fn a_part_keeps_the_edges_only_at_the_ends_of_the_range_it_shares() {
    let kept = generator();
    let first = kept.within(1.0, 4.0);
    assert_eq!(first.range, (1.0, 4.0));
    assert_eq!(first.ends, [kept.ends[0].clone(), None]);
    let last = kept.within(4.0, 7.0);
    assert_eq!(last.ends, [None, kept.ends[1].clone()]);
    let middle = kept.within(2.0, 5.0);
    assert_eq!(middle.ends, [None, None]);
    assert_eq!(kept.within(1.0, 7.0), kept, "the whole range is the curve as it is");
}

/// A Surface Sketch on the mantle of radius [`RADIUS`] that converts the generator of [`generator`] from Edge 3 of the
/// model, laid into the flat at the angle 0 as the line x = 0 from the height 0 to 3: its fixed curve keeps the
/// generator. The sketch and the name of the fixed curve.
fn converted() -> (Sketch, Name) {
    let kept = generator();
    let mut derived = Derived::in_space(SketchSpace::Planar);
    let key = |role| DerivedKey::new(role, vec![edge(3)]);
    let start = derived.point(key(Token::Start), Vec3::ZERO);
    let end = derived.point(key(Token::End), Vec3::new(0.0, 3.0, 0.0));
    derived.entity(
        key(Token::Projected),
        EntityGeometry::FixedCurve(FixedCurveEntity {
            // The parameter of the line is the height, (t − 1) / 2 of the parameter of the generator's curve.
            curve: Arc::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Y))),
            t0: 0.0,
            t1: 3.0,
            ends: Some([start, end]),
            on_faces: Some(Arc::new(kept.reparametrized(2.0, 1.0))),
        }),
    );
    let sketch = Sketch::new_on_faces(
        sketch_name(),
        Frame::WORLD,
        Mantle::of(RADIUS),
        &Derived::in_space(SketchSpace::Planar),
    )
    .expect("no boundary to solve");
    let (sketch, names) = sketch
        .edit(&[SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![Reference::restore(EntityKind::Edge, edge(3))],
            construction: false,
            derived,
        }])
        .expect("converts");
    (sketch, names[0][1].clone())
}

#[test]
fn the_sketch_carries_the_curve_on_the_faces_of_a_fixed_curve_through_its_content_and_its_copies() {
    let (sketch, curve) = converted();
    let kept = sketch
        .curve_on_faces(&curve)
        .expect("the fixed curve keeps the generator")
        .clone();
    assert_eq!(kept.range, (0.0, 3.0));
    assert!(on_curve(&kept, 1.5).coincides(Vec3::new(RADIUS, 0.0, 1.5), 1e-12));
    // Every other name has none: a point of the derivation, and a name of no object.
    let start = sketch
        .points()
        .nth(1)
        .map(|(_, p)| p.name.clone())
        .expect("a point of the derivation");
    assert!(sketch.curve_on_faces(&start).is_none());
    assert!(sketch.curve_on_faces(&edge(9)).is_none());
    // The content keeps it.
    let restored = Sketch::from_content(sketch_name(), Frame::WORLD, sketch.content()).expect("restores");
    assert_eq!(restored.curve_on_faces(&curve), Some(&kept));
    // A point held on the copy of the curve one turn on: the copy keeps the Curve of its original, which is its image.
    let (with_copy, _) = sketch
        .edit(&[
            SketchEdit::AddPoint {
                position: Vec3::new(std::f64::consts::TAU * RADIUS, 1.0, 0.0),
            },
            SketchEdit::AddConstraint {
                constraint: Constraint::Geometric(G::PointOnCurve {
                    point: SketchRef::Created { edit: 0, index: 0 },
                    curve: SketchRef::OnTurn {
                        of: Box::new(SketchRef::Name(curve.clone())),
                        turn: 1,
                    },
                }),
            },
        ])
        .expect("holds the point on the copy");
    let copies: Vec<&CurveOnFaces> = with_copy
        .entities()
        .filter(|(_, e)| e.copy.is_some())
        .filter_map(|(_, e)| e.geometry.curve_on_faces())
        .collect();
    assert_eq!(copies, vec![&kept]);
}
