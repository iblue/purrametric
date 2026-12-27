//! The fit of a surface between four sides ([`crate::GeometricAlgorithmsSurface::fitted_between`]): against the surface
//! it stands for, on one that folds beyond the sides, and where no such fit exists.

use std::sync::Arc;

use pm_geometry::{
    Curve, Cylinder, FIT_BETWEEN_PLACES, Frame, Line, Line2, LoftBlend, LoftSection, LoftSurface, PCurve, PCurveEval,
    SectionMap, SidePiece, SidesMap, Surface, SurfaceEval,
};
use pm_numerics::{Box2, FIT_ACCURACY, Vec2, Vec3, part_bounds};

use crate::prelude::*;

/// The straight pieces from each point of `through` to the next as one side.
fn side(through: &[Vec2]) -> Vec<SidePiece> {
    let piece = |ends: &[Vec2]| SidePiece {
        curve: PCurve::Line2(Line2::new(ends[0], ends[1] - ends[0])),
        t0: 0.0,
        t1: 1.0,
        reversed: false,
    };
    through.windows(2).map(piece).collect()
}

/// The sides between the corners `c`, straight in the parameter plane, on `surface`.
fn quadrilateral(surface: &Surface, c: [Vec2; 4]) -> SidesMap {
    SidesMap::new(surface, [0, 1, 2, 3].map(|k| side(&[c[k], c[(k + 1) % 4]]))).expect("four sides")
}

/// The ruled surface between the lines from (0, 0) to (10, 0) and from (0, 10) to (2, 2) of the plane z = 0. Its normal
/// S_u × S_v is 100 (1 − 0.8 u − 0.8 v) along z: it folds at u + v = 1.25, in one corner of the unit square.
fn folded_in_a_corner() -> Surface {
    let section = |from: Vec3, to: Vec3| {
        let length = (to - from).length();
        let line = Line::new(from, (to - from).normalized().expect("apart"));
        let map = SectionMap::Affine {
            t_start: 0.0,
            t_end: length,
        };
        LoftSection::new(Curve::Line(line), map)
    };
    let sections = vec![
        section(Vec3::ZERO, Vec3::new(10.0, 0.0, 0.0)),
        section(Vec3::new(0.0, 10.0, 0.0), Vec3::new(2.0, 2.0, 0.0)),
    ];
    Surface::Loft(Arc::new(LoftSurface::new(sections, LoftBlend::new(&[0.0, 1.0]))))
}

/// The corners of a part of [`folded_in_a_corner`] that keeps clear of the fold: u + v is at most 1.1.
const CLEAR: [Vec2; 4] = [
    Vec2::new(0.0, 0.0),
    Vec2::new(1.0, 0.0),
    Vec2::new(0.1, 1.0),
    Vec2::new(0.0, 1.0),
];

#[test]
fn a_surface_that_folds_in_a_corner_of_its_rectangle_is_fitted_between_its_sides() {
    let surface = folded_in_a_corner();
    let rectangle = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    assert!(
        surface.fitted(rectangle, FIT_ACCURACY).is_err(),
        "it is not regular there"
    );
    let map = quadrilateral(&surface, CLEAR);
    let (fitted, deviation) = surface
        .fitted_between(&map, FIT_ACCURACY)
        .expect("regular between the sides");
    assert!(deviation <= FIT_ACCURACY);
    for s in part_bounds(0.0, 1.0, 7) {
        for t in part_bounds(0.0, 1.0, 7) {
            let uv = map.point(s, t);
            let off = fitted.eval(s, t).dist(surface.eval(uv.x, uv.y));
            assert!(off <= FIT_BETWEEN_PLACES * FIT_ACCURACY, "{off} off at ({s}, {t})");
        }
    }
    // The curves of the sides lie on it at their own parameters.
    for side in 0..4 {
        let (own, carried) = (&map.pieces(side)[0].curve, map.carried(side, 0));
        for t in part_bounds(0.0, 1.0, 5) {
            let (uv, st) = (own.eval(t), carried.eval(t));
            assert!(fitted.eval(st.x, st.y).dist(surface.eval(uv.x, uv.y)) <= FIT_BETWEEN_PLACES * FIT_ACCURACY);
        }
    }
}

#[test]
fn sides_that_reach_into_the_fold_are_refused() {
    let surface = folded_in_a_corner();
    let into = [CLEAR[0], CLEAR[1], Vec2::new(0.6, 1.0), CLEAR[3]];
    let map = quadrilateral(&surface, into);
    assert!(surface.fitted_between(&map, FIT_ACCURACY).is_err());
}

#[test]
fn sides_run_the_other_way_round_turn_the_normal() {
    let surface = folded_in_a_corner();
    for (corners, keeps) in [(CLEAR, true), ([CLEAR[0], CLEAR[3], CLEAR[2], CLEAR[1]], false)] {
        let map = quadrilateral(&surface, corners);
        assert_eq!(map.keeps_orientation(), keeps);
        let (fitted, _) = surface
            .fitted_between(&map, FIT_ACCURACY)
            .expect("regular between the sides");
        let uv = map.point(0.4, 0.4);
        let normal = |d: pm_geometry::SurfaceDerivatives| d.at(1, 0).cross(d.at(0, 1)).normalized().expect("regular");
        let (own, new) = (
            normal(surface.derivatives(uv.x, uv.y, 1)),
            normal(fitted.derivatives(0.4, 0.4, 1)),
        );
        let turned = if keeps { new } else { -new };
        assert!(own.dist(turned) < 1e-4, "{own:?} against {new:?}");
    }
}

#[test]
fn a_side_of_two_pieces_in_one_line_is_fitted_from_their_joint() {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let cylinder = Surface::Cylinder(Cylinder::new(frame, 10.0));
    let c = [
        Vec2::new(0.0, 0.0),
        Vec2::new(1.0, 0.0),
        Vec2::new(1.0, 5.0),
        Vec2::new(0.0, 5.0),
    ];
    let joint = Vec2::new(0.75, 5.0);
    let sides = [
        side(&[c[0], c[1]]),
        side(&[c[1], c[2]]),
        side(&[c[2], joint, c[3]]),
        side(&[c[3], c[0]]),
    ];
    let map = SidesMap::new(&cylinder, sides).expect("four sides");
    assert_eq!(map.bends(0).len(), 1);
    let (fitted, deviation) = cylinder.fitted_between(&map, FIT_ACCURACY).expect("smooth");
    assert!(deviation <= FIT_ACCURACY);
    let at = map.bends(0)[0];
    assert!(fitted.eval(at, 1.0).dist(cylinder.eval(joint.x, joint.y)) <= FIT_BETWEEN_PLACES * FIT_ACCURACY);
}
