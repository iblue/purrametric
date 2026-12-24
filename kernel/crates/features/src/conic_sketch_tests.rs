//! Tests of the features on a conic of a sketch: extruded as a solid, a wall and a surface, swept, also as the path,
//! lofted, as a planar sheet, as a rib, refused for a revolution, and taken into another sketch. Measured against the
//! rational quadratic of its four points, written here.

use pm_geometry::CurveEval;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3, atan2};
use pm_sketch::{DerivationKind, Derived, EntityGeometry, LineEntity, OffsetSides, Shape, Sketch, SketchEdit};

use crate::loft_tests::{above_top, loft_as, parallel_to, reference, sheet_areas, sketch_on};
use crate::planar_tests::planar;
use crate::prelude::*;
use crate::tests::{body_reference, circle, created, extrude_with, face_reference, region_reference, solved_sketch};
use crate::thin_tests::{inserted, new_part, polygon, solid_volume};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, Part, PlaneChoice, ProfileResult,
    RevolveExtent, RevolveFeature, RibFeature, SweepFeature, ThinWall, ToolOperation,
};

/// The fullnesses of these tests: an arc of an ellipse, a parabola and a hyperbola.
const FULLNESSES: [f64; 3] = [0.25, 0.5, 0.8];

/// The pieces the integrals along a conic are summed over: enough for 10 digits at the fullnesses here.
const PIECES: usize = 4000;

/// A conic as its triangle and its fullness.
#[derive(Clone, Copy, Debug)]
struct Drawn {
    start: Vec2,
    end: Vec2,
    apex: Vec2,
    rho: f64,
}

/// The conic of most tests, from (0, 0) to (10, 0) with the apex at (3, 8).
fn arch(rho: f64) -> Drawn {
    Drawn {
        start: Vec2::new(0.0, 0.0),
        end: Vec2::new(10.0, 0.0),
        apex: Vec2::new(3.0, 8.0),
        rho,
    }
}

impl Drawn {
    /// The place at the parameter `t` in [0, 1] of the rational quadratic.
    fn at(&self, t: f64) -> Vec2 {
        let w = self.rho / (1.0 - self.rho);
        let (a, b, c) = ((1.0 - t) * (1.0 - t), 2.0 * w * t * (1.0 - t), t * t);
        (self.start * a + self.apex * b + self.end * c) * (1.0 / (a + b + c))
    }

    /// The places at the ends of the pieces.
    fn places(&self, pieces: usize) -> Vec<Vec2> {
        (0..=pieces).map(|k| self.at(k as f64 / pieces as f64)).collect()
    }

    /// A sum over chords, extrapolated from two numbers of pieces: the error of a sum falls with the square.
    fn extrapolated(&self, sum: impl Fn(&[Vec2]) -> f64) -> f64 {
        let (coarse, fine) = (sum(&self.places(PIECES)), sum(&self.places(2 * PIECES)));
        fine + (fine - coarse) / 3.0
    }

    /// The area between the conic and its chord.
    fn area(&self) -> f64 {
        self.extrapolated(|at| {
            at.windows(2)
                .map(|w| (w[0] - at[0]).cross(w[1] - at[0]) * 0.5)
                .sum::<f64>()
                .abs()
        })
    }

    fn length(&self) -> f64 {
        self.extrapolated(|at| at.windows(2).map(|w| (w[1] - w[0]).length()).sum())
    }

    /// The angle by which its tangent turns from the start to the end, positive.
    fn turn(&self) -> f64 {
        let (first, last) = (self.apex - self.start, self.end - self.apex);
        atan2(first.cross(last), first.dot(last)).abs()
    }

    /// How far a place lies from the conic, by the nearest of many of its points and a parabola through three.
    fn distance(&self, p: Vec2) -> f64 {
        let near = |t: f64| (self.at(t.clamp(0.0, 1.0)) - p).length();
        let (mut t, mut step) = (0.0, 1.0 / 400.0);
        for k in 0..=400 {
            let at = f64::from(k) / 400.0;
            if near(at) < near(t) {
                t = at;
            }
        }
        while step > 1e-12 {
            let Some(better) = [t - step, t + step].into_iter().find(|&s| near(s) < near(t)) else {
                step *= 0.5;
                continue;
            };
            t = better;
        }
        near(t)
    }

    /// The edits that draw it: its points (0 to 2), the conic with its shoulder and legs (3).
    fn edits(&self) -> Vec<SketchEdit> {
        let mut edits: Vec<SketchEdit> = [self.start, self.end, self.apex]
            .into_iter()
            .map(|p| SketchEdit::AddPoint {
                position: p.with_z(0.0),
            })
            .collect();
        let middle = (self.start + self.end) * 0.5;
        edits.push(SketchEdit::AddShape {
            shape: Shape::Conic {
                start: created(0),
                end: created(1),
                apex: created(2),
                shoulder: (middle + (self.apex - middle) * self.rho).with_z(0.0),
            },
            construction: false,
        });
        edits
    }

    /// The edits that draw it with its chord (4), a region.
    fn closed(&self) -> Vec<SketchEdit> {
        let mut edits = self.edits();
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1),
                end: created(0),
            }),
            construction: false,
        });
        edits
    }
}

fn blind(length: f64) -> ExtrudeExtent {
    ExtrudeExtent::OneSide(EndCondition::Blind(length))
}

fn assert_near(value: f64, exact: f64, what: &str) {
    assert!(
        (value - exact).abs() < 1e-6 * exact.abs(),
        "{what}: {value} against {exact}"
    );
}

/// The volume of the solids after the last feature of `part`.
fn volume(part: &Part) -> f64 {
    solid_volume(part.state_after(part.features().len() - 1).expect("computed"))
}

/// A part with the conic closed by its chord on Top, extruded by 4 as a solid.
fn prism(conic: &Drawn) -> (Part, Vec<Vec<Name>>) {
    let mut part = new_part();
    let (at, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &conic.closed());
    extrude_with(&mut part, at, blind(4.0), false).expect("it extrudes");
    (part, names)
}

#[test]
fn a_region_of_a_conic_extrudes_to_its_area_times_the_depth() {
    for rho in [0.05, 0.25, 0.5, 0.8, 0.95] {
        let conic = arch(rho);
        let (part, _) = prism(&conic);
        assert_near(volume(&part), 4.0 * conic.area(), &format!("{rho}"));
    }
}

#[test]
fn a_conic_extrudes_to_a_wall_and_to_a_surface() {
    for rho in FULLNESSES {
        let conic = arch(rho);
        let outer = 0.5 * conic.turn();
        // From the start over the apex the conic turns to the right, towards its front: a wall there is shorter.
        for (wall, area) in [
            (ThinWall::Symmetric(0.5), 0.5 * conic.length()),
            (ThinWall::Back(0.5), 0.5 * conic.length() + 0.25 * outer),
            (ThinWall::Front(0.5), 0.5 * conic.length() - 0.25 * outer),
        ] {
            let mut part = new_part();
            let (at, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &conic.edits());
            let profile = vec![reference(&part, at, &names[3][0])];
            let result = ProfileResult::Thin {
                operation: ToolOperation::NewBody,
                wall,
            };
            let name = part.new_feature_name(Token::Extrude);
            let feature = ExtrudeFeature::new(name, profile, blind(4.0), false, result);
            inserted(&mut part, Feature::Extrude(feature)).expect("the wall extrudes");
            assert_near(volume(&part), 4.0 * area, &format!("{rho}, {wall:?}"));
        }
        let mut part = new_part();
        let (at, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &conic.edits());
        let profile = vec![reference(&part, at, &names[3][0])];
        let name = part.new_feature_name(Token::Extrude);
        let feature = ExtrudeFeature::new(name, profile, blind(4.0), false, ProfileResult::Surface);
        let at = inserted(&mut part, Feature::Extrude(feature)).expect("the surface extrudes");
        assert_near(
            sheet_areas(&part, at)[0],
            4.0 * conic.length(),
            &format!("{rho}, a surface"),
        );
    }
}

#[test]
fn a_conic_is_swept_and_is_the_path_of_a_sweep() {
    let solid = ProfileResult::Solid(ToolOperation::NewBody);
    for rho in FULLNESSES {
        // Its region along a line across it: a prism.
        let conic = arch(rho);
        let mut part = new_part();
        let (profile, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &conic.closed());
        let upwards = polygon(&[(0.0, 0.0), (0.0, 6.0)])[..3].to_vec();
        let (path, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &upwards);
        let region = region_reference(&part, profile, 0);
        let line = reference(&part, path, &names[2][0]);
        let name = part.new_feature_name(Token::Sweep);
        let sweep = SweepFeature::new(name, vec![region], vec![line], 0.0, solid.clone());
        inserted(&mut part, Feature::Sweep(sweep)).expect("the region is swept");
        assert_near(volume(&part), 6.0 * conic.area(), &format!("{rho}, along a line"));

        // A circle on Top along a conic on Front that leaves it upright: its middle stays on the path.
        let conic = Drawn {
            start: Vec2::new(0.0, 0.0),
            end: Vec2::new(20.0, 25.0),
            apex: Vec2::new(0.0, 20.0),
            rho,
        };
        let mut part = new_part();
        let (profile, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 1.0));
        let (path, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &conic.edits());
        let region = region_reference(&part, profile, 0);
        let along = reference(&part, path, &names[3][0]);
        let name = part.new_feature_name(Token::Sweep);
        let sweep = SweepFeature::new(name, vec![region], vec![along], 0.0, solid.clone());
        inserted(&mut part, Feature::Sweep(sweep)).expect("a tube along the conic");
        let expected = std::f64::consts::PI * conic.length();
        assert!(
            (volume(&part) - expected).abs() < 1e-4 * expected,
            "{rho}, a tube: {} against {expected}",
            volume(&part)
        );
    }
}

#[test]
fn conics_are_lofted_into_a_frustum_and_from_one_fullness_to_another() {
    let solid = || ProfileResult::Solid(ToolOperation::NewBody);
    let lofted = |lower: &Drawn, upper: &Drawn| {
        let mut part = new_part();
        let (a, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &lower.closed());
        let above = above_top(&mut part, 9.0);
        let (b, _) = sketch_on(&mut part, above, &upper.closed());
        let sections = vec![region_reference(&part, a, 0), region_reference(&part, b, 0)];
        loft_as(&mut part, sections, None, solid()).expect("the sections loft");
        volume(&part)
    };
    for rho in FULLNESSES {
        let lower = arch(rho);
        let upper = Drawn {
            end: lower.end * 0.5,
            apex: lower.apex * 0.5,
            ..lower
        };
        // Areas in the ratio 4 : 1 at a height of 9: 9 / 3 · (4 + 2 + 1) of the smaller.
        assert_near(
            lofted(&lower, &upper),
            21.0 * upper.area(),
            &format!("{rho}, a frustum"),
        );
    }
    let (slim, full) = (arch(0.25), arch(0.75));
    let between = lofted(&slim, &full);
    assert!(9.0 * slim.area() < between && between < 9.0 * full.area(), "{between}");
}

#[test]
fn a_region_of_a_conic_is_a_planar_sheet_of_its_area() {
    for rho in FULLNESSES {
        let conic = arch(rho);
        let mut part = new_part();
        let (at, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &conic.closed());
        let region = region_reference(&part, at, 0);
        let at = planar(&mut part, vec![region]).expect("a sheet");
        assert_near(sheet_areas(&part, at)[0], conic.area(), &format!("{rho}"));
    }
}

#[test]
fn a_rib_follows_a_conic_between_two_walls() {
    // An L on Front, 20 thick, and a conic between its legs, whose inner corner is (8, 8).
    let corners = [
        (0.0, 0.0),
        (60.0, 0.0),
        (60.0, 8.0),
        (8.0, 8.0),
        (8.0, 50.0),
        (0.0, 50.0),
    ];
    for rho in FULLNESSES {
        let mut part = new_part();
        let (at, _) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &polygon(&corners));
        extrude_with(&mut part, at, ExtrudeExtent::Symmetric(20.0), false).expect("the bracket");
        let before = volume(&part);
        let conic = Drawn {
            start: Vec2::new(8.0, 40.0),
            end: Vec2::new(50.0, 8.0),
            apex: Vec2::new(20.0, 16.0),
            rho,
        };
        let (at, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &conic.edits());
        let line = reference(&part, at, &names[3][0]);
        let scope = vec![body_reference(&part, 1)];
        let name = part.new_feature_name(Token::Rib);
        let rib = RibFeature::new(name, vec![line], ThinWall::Symmetric(4.0), false, scope);
        inserted(&mut part, Feature::Rib(rib)).expect("a rib");
        let triangle = 0.5 * 42.0 * 32.0;
        assert_near(
            volume(&part) - before,
            4.0 * (triangle - conic.area()),
            &format!("{rho}"),
        );
    }
}

#[test]
fn a_conic_is_not_revolved() {
    let mut part = new_part();
    let (at, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &arch(0.5).closed());
    let region = region_reference(&part, at, 0);
    let axis = reference(&part, at, &names[4][0]);
    let name = part.new_feature_name(Token::Revolve);
    let feature = RevolveFeature::new(
        name,
        vec![region],
        axis,
        RevolveExtent::OneSide(1.0),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    let refused = inserted(&mut part, Feature::Revolve(feature));
    let text = format!("{refused:?}");
    assert!(matches!(refused, Err(FeatureError::Operation(_))), "{text}");
    assert!(text.contains("Unsupported"), "{text}");
}

/// A sketch on `placement` that derives `sources` by `kind`.
fn derived(part: &mut Part, placement: PlaneChoice, kind: DerivationKind, sources: Vec<Reference>) -> Sketch {
    let edit = SketchEdit::AddDerivation {
        kind,
        sources,
        construction: false,
        derived: Derived::default(),
    };
    let (at, _) = sketch_on(part, placement, &[edit]);
    solved_sketch(part, at)
}

/// Many places of every fixed curve of `sketch`, at least one.
fn places_of_curves(sketch: &Sketch) -> Vec<Vec2> {
    let mut places = Vec::new();
    for (id, e) in sketch.entities() {
        if let EntityGeometry::FixedCurve(_) = e.geometry {
            let c = sketch.entity_curve(id).expect("valid").expect("a curve");
            places.extend((0..=40).map(|k| c.curve.eval(c.t0 + (c.t1 - c.t0) * f64::from(k) / 40.0).xy()));
        }
    }
    assert!(!places.is_empty(), "a fixed curve of the conic");
    places
}

#[test]
fn a_conic_and_what_was_made_of_it_are_taken_into_another_sketch() {
    for rho in FULLNESSES {
        let conic = arch(rho);
        // The entity itself, the region it bounds and the edge of its prism, each into a sketch above.
        for what in 0..3 {
            let (mut part, names) = prism(&conic);
            let source = match what {
                0 => reference(&part, 0, &names[3][0]),
                1 => region_reference(&part, 0, 0),
                _ => face_reference(&part, 1, Token::End),
            };
            let above = above_top(&mut part, 7.0);
            let taken = derived(&mut part, above, DerivationKind::Convert, vec![source.clone()]);
            for p in places_of_curves(&taken) {
                assert!(conic.distance(p) < LINEAR_RESOLUTION, "{rho}, {what}: {p:?}");
            }
            assert_eq!(
                taken.regions().expect("regions").len(),
                usize::from(what > 0),
                "{rho}, {what}"
            );
            // Offset by 0.4 every place lies as far from it.
            let above = above_top(&mut part, 8.0);
            let kind = DerivationKind::offset(0.4, OffsetSides::AwayFromAreas).expect("a distance");
            let offset = derived(&mut part, above, kind, vec![source]);
            for p in places_of_curves(&offset) {
                let off = conic.distance(p);
                assert!((off - 0.4).abs() < 1e-5, "{rho}, {what}: {p:?} lies {off} off");
            }
        }
        // A plane through the prism meets its side in the conic.
        let (mut part, _) = prism(&conic);
        let across = above_top(&mut part, 2.0);
        let side = side_of_conic(&part);
        let cut = derived(&mut part, across, DerivationKind::Convert, vec![side]);
        assert!(
            cut.entities().any(|(_, e)| e.name.to_text().contains("Section")),
            "{rho}"
        );
        for p in places_of_curves(&cut) {
            assert!(conic.distance(p) < LINEAR_RESOLUTION, "{rho}, cut: {p:?}");
        }
    }
}

#[test]
fn a_conic_meets_the_plane_of_another_sketch_in_its_points() {
    for rho in FULLNESSES {
        let conic = arch(rho);
        // Above the chord the conic crosses the plane x = 4 once, the plane y = 1 twice; the normal of Front is −y.
        for (base, distance, axis, at, count) in [
            (BasePlane::Right, 4.0, Vec3::X, 4.0, 1),
            (BasePlane::Front, -1.0, Vec3::Y, 1.0, 2),
        ] {
            let (mut part, names) = prism(&conic);
            let source = reference(&part, 0, &names[3][0]);
            let across = parallel_to(&mut part, base, distance);
            let met = derived(&mut part, across, DerivationKind::Intersection, vec![source]);
            let places: Vec<Vec3> = met
                .points()
                .filter(|(_, p)| p.name.to_text().contains("Pierce("))
                .map(|(_, p)| met.frame().global(p.position))
                .collect();
            assert_eq!(places.len(), count, "{rho}, {base:?}: {places:?}");
            for p in places {
                assert!((p.dot(axis) - at).abs() < LINEAR_RESOLUTION, "{rho}, {base:?}: {p:?}");
                assert!(
                    p.z.abs() < LINEAR_RESOLUTION && conic.distance(p.xy()) < LINEAR_RESOLUTION,
                    "{p:?}"
                );
            }
        }
    }
}

/// The side face over the conic of the prism at the feature 1.
fn side_of_conic(part: &Part) -> Reference {
    let state = part.state_after(1).expect("computed");
    let faces = state.world().faces();
    let name = faces
        .iter()
        .map(|(_, f)| f.name())
        .find(|name| name.to_text().contains("Side") && name.to_text().contains("Conic"))
        .expect("the side over the conic")
        .clone();
    Reference::new(state, name).expect("it exists")
}
