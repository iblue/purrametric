//! Tests of the features on a conic of a sketch: extruded as a solid, a wall and a surface, swept, also as the path,
//! lofted, as a planar sheet, as a rib, revolved and rounded there, and taken into another sketch. Measured against the
//! rational quadratic of its four points, written here.

use std::f64::consts::TAU;

use pm_geometry::CurveEval;
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3, atan2};
use pm_sketch::{
    Constraint, DerivationKind, Derived, EntityGeometry, LineEntity, OffsetSides, Shape, Sketch, SketchEdit, SketchRef,
    ValueConstraint,
};

use crate::loft_tests::{above_top, loft_as, parallel_to, reference, sheet_areas, sketch_on};
use crate::planar_tests::planar;
use crate::prelude::*;
use crate::tests::{body_reference, circle, created, extrude_with, face_reference, region_reference, solved_sketch};
use crate::thin_tests::{inserted, new_part, polygon, solid_volume};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FilletFeature, FilletSet, Part, PlaneChoice,
    ProfileResult, RevolveExtent, RevolveFeature, RibFeature, SketchFeature, State, SweepFeature, ThinWall,
    ToolOperation,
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

/// The state after the last feature of `part`.
fn last_state(part: &Part) -> &State {
    part.state_after(part.features().len() - 1).expect("computed")
}

/// The volume of the solids after the last feature of `part`.
fn volume(part: &Part) -> f64 {
    solid_volume(last_state(part))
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

/// The half of a vase beside the y axis: a line on the axis (6) from (0, 0) to (0, 9), the foot (7) out to (6, 0), the
/// conic (3) from there to (4, 9) with its apex at (9, 5), and the brim (8) back to the axis.
fn vase(rho: f64) -> (Drawn, Vec<SketchEdit>) {
    let conic = Drawn {
        start: Vec2::new(6.0, 0.0),
        end: Vec2::new(4.0, 9.0),
        apex: Vec2::new(9.0, 5.0),
        rho,
    };
    let mut edits = conic.edits();
    for y in [0.0, 9.0] {
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(0.0, y, 0.0),
        });
    }
    for (start, end) in [(4, 5), (4, 0), (1, 5)] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start),
                end: created(end),
            }),
            construction: false,
        });
    }
    (conic, edits)
}

/// The half of a bowl beside the y axis: the conic (3) from (0, 0), across the axis, to (6, 8) with its apex at (7, 0),
/// the brim (5) back to the axis and the line on the axis (6).
fn bowl(rho: f64) -> Vec<SketchEdit> {
    let conic = Drawn {
        start: Vec2::new(0.0, 0.0),
        end: Vec2::new(6.0, 8.0),
        apex: Vec2::new(7.0, 0.0),
        rho,
    };
    let mut edits = conic.edits();
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(0.0, 8.0, 0.0),
    });
    for (start, end) in [(1, 4), (4, 0)] {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start),
                end: created(end),
            }),
            construction: false,
        });
    }
    edits
}

/// Revolves the only region of a sketch on Top about the line of the edit `axis` by `angle` into a new body of a new
/// part; the part and the index of the sketch.
fn revolved(edits: &[SketchEdit], axis: usize, angle: f64) -> (Part, usize) {
    let mut part = new_part();
    let (at, names) = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), edits);
    let region = region_reference(&part, at, 0);
    let axis = reference(&part, at, &names[axis][0]);
    let feature = RevolveFeature::new(
        part.new_feature_name(Token::Revolve),
        vec![region],
        axis,
        RevolveExtent::OneSide(angle),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    inserted(&mut part, Feature::Revolve(feature)).unwrap_or_else(|e| panic!("it revolves: {e:?}"));
    (part, at)
}

/// The names of the Faces of the last state, sorted.
fn faces(part: &Part) -> Vec<Name> {
    let world = last_state(part).world();
    let mut names: Vec<Name> = world.faces().iter().map(|(_, f)| f.name().clone()).collect();
    names.sort();
    names
}

#[test]
fn a_conic_is_revolved_about_its_chord_a_line_beside_it_and_as_a_part_of_a_profile() {
    // The rings a region sweeps about a line: per area 2π times its distance.
    for rho in FULLNESSES {
        for angle in [TAU, 1.0] {
            let conic = arch(rho);
            let about = |distance: f64| {
                conic.extrapolated(|at| {
                    let rings = at.windows(2).map(|w| {
                        let (y, x) = ((w[0].y + w[1].y) / 2.0, w[1].x - w[0].x);
                        x * (y * y / 2.0 + y * distance)
                    });
                    angle * rings.sum::<f64>()
                })
            };
            // From the axis to the axis: a pole at both ends.
            let (part, _) = revolved(&conic.closed(), 4, angle);
            assert_near(volume(&part), about(0.0), &format!("{rho}, {angle}, about the chord"));

            let mut beside = conic.closed();
            for x in [0.0, 10.0] {
                beside.push(SketchEdit::AddPoint {
                    position: Vec3::new(x, -5.0, 0.0),
                });
            }
            beside.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(5),
                    end: created(6),
                }),
                construction: true,
            });
            let (part, _) = revolved(&beside, 7, angle);
            assert_near(volume(&part), about(5.0), &format!("{rho}, {angle}, beside the chord"));

            let (conic, edits) = vase(rho);
            let (part, _) = revolved(&edits, 6, angle);
            let inside = conic.extrapolated(|at| {
                let discs = at.windows(2).map(|w| {
                    let (x, y) = ((w[0].x + w[1].x) / 2.0, w[1].y - w[0].y);
                    y * x * x / 2.0
                });
                angle * discs.sum::<f64>()
            });
            assert_near(volume(&part), inside, &format!("{rho}, {angle}, a vase"));
        }
    }
}

#[test]
fn a_revolved_conic_keeps_the_names_of_its_faces_when_it_becomes_fuller() {
    let (mut part, at) = revolved(&vase(0.4).1, 6, TAU);
    let before = (faces(&part), volume(&part));
    let conic = solved_sketch(&part, at)
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::Conic(_)))
        .map(|(_, e)| e.name.clone())
        .expect("the conic");
    let rho = Constraint::Value(ValueConstraint::Rho {
        conic: SketchRef::Name(conic),
        value: 0.7,
    });
    let (fuller, _) = solved_sketch(&part, at)
        .edit(&[SketchEdit::AddConstraint { constraint: rho }])
        .expect("the conic takes its fullness");
    let name = part.features()[at].name().clone();
    let plane = PlaneChoice::Base(BasePlane::Top);
    part.replace(at, Feature::Sketch(SketchFeature::new(name, plane, false, fuller)));
    part.regenerate(at).expect("the revolution follows");
    assert_eq!(faces(&part), before.0);
    assert!(volume(&part) > before.1 + 1.0, "{} from {}", volume(&part), before.1);
}

#[test]
fn the_round_of_the_rim_of_a_revolved_conic_is_the_turn_of_the_round_in_its_profile() {
    /// The radius of the round, in mm.
    const ROUND: f64 = 0.8;
    for rho in FULLNESSES {
        // The foot of a vase, the larger of its two rims, and the brim of a bowl, whose conic ends on the axis.
        for (what, mut edits, rims, corner) in [("a vase", vase(rho).1, 2, 0), ("a bowl", bowl(rho), 1, 1)] {
            let axis = 6;
            let (mut part, _) = revolved(&edits, axis, TAU);
            let state = last_state(&part);
            let mut found: Vec<(f64, Name)> = state
                .world()
                .edges()
                .iter()
                .map(|(id, e)| {
                    let edge = state.world().edge(id);
                    let at = edge.curve().eval(edge.t0());
                    (at.x * at.x + at.z * at.z, e.name().expect("named").clone())
                })
                .collect();
            found.sort_by(|a, b| b.0.total_cmp(&a.0));
            assert_eq!(found.len(), rims, "{what}, {rho}");
            let set = FilletSet {
                targets: vec![Reference::new(state, found[0].1.clone()).expect("the rim exists")],
                size: ROUND,
                controls: Vec::new(),
            };
            let name = part.new_feature_name(Token::Fillet);
            let fillet = FilletFeature::new(name, vec![set], true);
            inserted(&mut part, Feature::Fillet(fillet)).unwrap_or_else(|e| panic!("{what}, {rho}: {e:?}"));

            edits.push(SketchEdit::Fillet {
                corner: created(corner),
                radius: ROUND,
            });
            let (turned, _) = revolved(&edits, axis, TAU);
            assert_near(volume(&part), volume(&turned), &format!("{what}, {rho}"));
        }
    }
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
