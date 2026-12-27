//! Tests of the Surface Sketch in the features: its placement on Faces laid flat, the checks of the set of Faces, its
//! boundary, the images of its points and curves, and the features that refuse it.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{STRAIN_ACCURACY_SHARE, Turns};
use pm_geometry::{Curve, CurveEval, Line, SurfaceEval};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_sketch::{DerivationKind, EntityGeometry, LineEntity, Sketch, SketchEdit, SketchError, SurfacePlace};
use pm_topology::{EdgeId, FaceId};

use pm_oriented_geometry::prelude::*;

use crate::move_face_tests::edit_faces;
use crate::prelude::*;
use crate::seed_tests::{along_x, mirror, pattern};
use crate::tests::{Collect, circle, created, extrude_with, face_reference, near, sketch_on};
use crate::tool::{ProfileResult, ToolOperation};
use crate::{
    BasePlane, Coordinate, Draft, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature, FaceMotion, Feature,
    FeatureError, HelixFeature, HelixSize, Located, ParameterError, Part, PlaneChoice, ReferenceError, RevolveExtent,
    RevolveFeature, Seed, SketchFeature, SketchPlace, SketchPlacement, SmoothNeighbours, SurfacePlacement,
    resolve_faces,
};

/// The radius of the cylinder of [`cylinder`].
pub(crate) const RADIUS: f64 = 3.0;
/// The height of the cylinder of [`cylinder`].
pub(crate) const HEIGHT: f64 = 4.0;
/// The accuracy of what the flat carries onto the Faces and back: the accuracy of a fitted development.
pub(crate) const CARRIED: f64 = 1e-6;

/// A cylinder of radius [`RADIUS`] about the normal of Top through the origin, [`HEIGHT`] high: the part and the index
/// of its extrusion.
pub(crate) fn cylinder() -> (Part, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, RADIUS));
    let at = extrude_with(
        &mut part,
        at,
        ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT)),
        false,
    )
    .expect("extrudes");
    (part, at)
}

/// The place in the middle of the box of the parameters of the Face of `reference` in the state after `at`.
pub(crate) fn middle_of(part: &Part, at: usize, reference: &Reference, index: u32) -> SurfacePlace {
    let state = part.state_after(at).expect("computed");
    let Some(Located::Face(face)) = state.locate(reference.name()) else {
        panic!("a Face")
    };
    let f = state.world().face(face);
    SurfacePlace {
        face: index,
        parameters: f.surface().carried(f.uv_box().center()),
    }
}

/// Inserts a Surface Sketch on `faces` with its origin at `origin` and the edits `edits` at the marker, and
/// regenerates it: its index and the names of the edits, or the error of its placement or its regeneration.
pub(crate) fn surface_sketch(
    part: &mut Part,
    faces: Vec<Reference>,
    origin: SurfacePlace,
    edits: &[SketchEdit],
) -> Result<(usize, Vec<Vec<Name>>), FeatureError> {
    let input = part.state_after(part.features().len() - 1).expect("computed").clone();
    let placement = Arc::new(SurfacePlacement::new(&input, &resolve_faces(&faces, &input)?, &origin)?);
    let name = part.new_feature_name(Token::Sketch);
    let sketch = Sketch::new_on_faces(name.clone(), placement.frame(), placement.clone(), placement.boundary())
        .expect("the boundary");
    let (sketch, names) = sketch.edit(edits).expect("the edits apply");
    let feature = SketchFeature::placed(name, SketchPlacement::Faces { faces, origin }, sketch);
    let at = part.insert(Feature::Sketch(feature));
    part.regenerate(at).map(|()| (at, names)).map_err(|f| f.error)
}

/// The edits of the points `a` and `b` of the flat and the line between them (edits 0, 1 and 2).
pub(crate) fn line_edits(a: Vec2, b: Vec2) -> Vec<SketchEdit> {
    line_edits_after(0, a, b)
}

/// The edits of [`line_edits`] after `first` edits of the same batch: its points are edits `first` and `first` + 1.
pub(crate) fn line_edits_after(first: usize, a: Vec2, b: Vec2) -> Vec<SketchEdit> {
    vec![
        SketchEdit::AddPoint {
            position: Vec3::new(a.x, a.y, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(b.x, b.y, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(first),
                end: created(first + 1),
            }),
            construction: false,
        },
    ]
}

/// A wall: the profile on Top of the points `corners` and the arcs and lines `curves` between them (an arc by its
/// centre, start, middle and end, a line by its start and end, all indices into `corners`), extruded [`HEIGHT`] high:
/// the part, the index of the extrusion and the Faces of the wall.
fn wall(corners: &[(f64, f64)], curves: &[&[usize]]) -> (Part, usize, Vec<Reference>) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.extend(curves.iter().map(|points| SketchEdit::AddEntity {
        geometry: match *points {
            [center, start, mid, end] => EntityGeometry::Arc(pm_sketch::ArcEntity {
                center: created(*center),
                start: created(*start),
                mid: created(*mid),
                end: created(*end),
            }),
            [start, end] => EntityGeometry::Line(LineEntity {
                start: created(*start),
                end: created(*end),
            }),
            _ => panic!("an arc by four points or a line by two, got {points:?}"),
        },
        construction: false,
    }));
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let at = extrude_with(
        &mut part,
        at,
        ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT)),
        false,
    )
    .expect("extrudes");
    let state = part.state_after(at).expect("computed");
    let wall: Vec<Reference> = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .filter(|n| matches!(n.body(), pm_naming::NameBody::Created { role: Token::Side, .. }))
        .map(|n| Reference::new(state, n).expect("a Face of the wall"))
        .collect();
    assert_eq!(
        wall.len(),
        curves.len(),
        "one Face of the wall per curve of the profile"
    );
    (part, at, wall)
}

/// The radius of the round ends of the slot of [`slot`].
pub(crate) const SLOT_RADIUS: f64 = 2.0;
/// The length of the straight sides of the slot of [`slot`].
pub(crate) const SLOT_LENGTH: f64 = 4.0;

/// A slot on Top, two straight sides [`SLOT_LENGTH`] long between two half circles of radius [`SLOT_RADIUS`], extruded
/// [`HEIGHT`] high: the part, the index of the extrusion and the four Faces of its wall, which go around it: a band of
/// planes and half cylinders joined smoothly.
pub(crate) fn slot() -> (Part, usize, Vec<Reference>) {
    let (r, l) = (SLOT_RADIUS, SLOT_LENGTH);
    let corners = [
        (0.0, 0.0),
        (l, 0.0),
        (l, -r),
        (l + r, 0.0),
        (l, r),
        (0.0, r),
        (-r, 0.0),
        (0.0, -r),
    ];
    wall(&corners, &[&[1, 2, 3, 4], &[4, 5], &[0, 5, 6, 7], &[7, 2]])
}

/// A teardrop on Top: three quarters of a circle of radius [`RADIUS`] about the origin, from +x counterclockwise to
/// −y, closed by two lines tangent to it that meet at a right angle at (R, −R), extruded [`HEIGHT`] high: the part, the
/// index of the extrusion and the three Faces of its wall (the cylinder, the plane y = −R, the plane x = R). They go
/// around, joined smoothly where the lines touch the circle; the Edge at the corner is sharp and tears the flat.
pub(crate) fn teardrop() -> (Part, usize, Vec<Reference>) {
    let r = RADIUS;
    let half = r * std::f64::consts::FRAC_1_SQRT_2;
    let corners = [(0.0, 0.0), (r, 0.0), (-half, half), (0.0, -r), (r, -r)];
    wall(&corners, &[&[0, 1, 2, 3], &[3, 4], &[4, 1]])
}

/// The radius of the hole of [`hole_beside`].
pub(crate) const HOLE: f64 = 0.5;
/// The length of the extrusion of the hole of [`hole_beside`], symmetric about the axis of the cylinder: twice its
/// diameter, through it on both sides.
const HOLE_LENGTH: f64 = 4.0 * RADIUS;

/// The place in space of the origin of the Surface Sketch at `sketch`.
pub(crate) fn origin_of(part: &Part, sketch: usize) -> Vec3 {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    entry.faces().expect("on Faces").frame().origin()
}

/// Cuts a hole of radius [`HOLE`] through the cylinder of [`cylinder`] at half its height, across the axis a quarter
/// turn about it from the direction of `toward`, so that it cuts two windows from the mantle away from what a sketch
/// draws about a place in that direction: the index of its extrusion, at the marker.
pub(crate) fn hole_beside(part: &mut Part, toward: Vec3) -> usize {
    // Front cuts along y, through the mantle a quarter turn from the x axis; Right along x.
    let plane = match toward.x.abs() > toward.y.abs() {
        true => BasePlane::Front,
        false => BasePlane::Right,
    };
    let through = Vec3::new(0.0, 0.0, HEIGHT / 2.0);
    hole_through(part, plane, through, HOLE, ExtrudeExtent::Symmetric(HOLE_LENGTH), false)
}

/// Cuts a hole of radius `radius` from the Body of the part at the marker along the normal of `plane`, about the line
/// through `through` along that normal, by an extrusion of the circle in `plane` with `extent`, reversed where `flip`:
/// the index of its extrusion, at the marker.
pub(crate) fn hole_through(
    part: &mut Part,
    plane: BasePlane,
    through: Vec3,
    radius: f64,
    extent: ExtrudeExtent,
    flip: bool,
) -> usize {
    let local = plane.frame(false).local(through);
    let profile = sketch_on(part, PlaneChoice::Base(plane), &circle(local.x, local.y, radius));
    let body = crate::tests::body_reference(part, profile);
    let region = crate::tests::region_reference(part, profile, 0);
    let name = part.new_feature_name(Token::Extrude);
    let operation = ProfileResult::Solid(ToolOperation::Remove(vec![body]));
    let feature = ExtrudeFeature::new(name, vec![region], extent, flip, operation);
    let at = part.insert(Feature::Extrude(feature));
    part.regenerate(at).expect("the hole is cut");
    at
}

/// The number of holes the tests of Faces changed since a sketch cut across a circle of it, one at every eighth of its
/// range: so that the start of the range lies inside the Face, on the window of a hole and beyond it.
pub(crate) const AROUND: usize = 8;

/// How far a hole of [`CircleOnFace::hole`] reaches from its plane through the origin: twice the radius of the dome,
/// beyond every Face of the cases of [`circles_on_faces`].
const HOLE_REACH: f64 = 2.0 * DOME_RADIUS;

/// A Face of a part, a circle about the middle of it in a Surface Sketch on it, and the holes the tests of Faces
/// changed since the sketch cut across that circle.
pub(crate) struct CircleOnFace {
    /// The kind of Surface of the Face, for the messages of the tests.
    pub(crate) surface: &'static str,
    /// The part with the Face, without the sketch.
    pub(crate) part: Part,
    /// The index of the feature after which the Face is there.
    pub(crate) at: usize,
    /// The reference to the Face.
    pub(crate) face: Reference,
    /// The radius of the circle, about the origin of the sketch in the middle of the parameters of the Face.
    pub(crate) radius: f64,
    /// The radius of the holes.
    pub(crate) hole: f64,
    /// True if the Face lies flat in closed form, so that a hole cut before the sketch leaves its flat as it is.
    pub(crate) exact: bool,
}

/// The circles of the tests of Faces changed since a sketch: on the top of a block, a plane (radius 2, holes 0.4); on
/// the mantle of a cylinder (radius 1, holes 0.3); on a dome, a sphere laid flat strained (radius 3, holes 0.5).
pub(crate) fn circles_on_faces() -> Vec<CircleOnFace> {
    let block = crate::tests::block().part;
    let top = face_reference(&block, 1, Token::End);
    let (cylinder, at) = cylinder();
    let mantle = face_reference(&cylinder, at, Token::Side);
    let (dome, revolve, sphere) = dome();
    vec![
        CircleOnFace {
            surface: "plane",
            part: block,
            at: 1,
            face: top,
            radius: 2.0,
            hole: 0.4,
            exact: true,
        },
        CircleOnFace {
            surface: "cylinder",
            part: cylinder,
            at,
            face: mantle,
            radius: 1.0,
            hole: 0.3,
            exact: true,
        },
        CircleOnFace {
            surface: "sphere",
            part: dome,
            at: revolve,
            face: sphere,
            radius: 3.0,
            hole: 0.5,
            exact: false,
        },
    ]
}

impl CircleOnFace {
    /// Inserts the Surface Sketch of the circle at the marker of `part`, the part of the case or one made from it, and
    /// regenerates it: its index and the names of its edits.
    pub(crate) fn sketch(&self, part: &mut Part) -> (usize, Vec<Vec<Name>>) {
        self.sketch_of(part, &circle(0.0, 0.0, self.radius))
    }

    /// Inserts a Surface Sketch on the Face of the case with the origin of its circle and the edits `edits` at the
    /// marker of `part`, and regenerates it: its index and the names of its edits.
    pub(crate) fn sketch_of(&self, part: &mut Part, edits: &[SketchEdit]) -> (usize, Vec<Vec<Name>>) {
        let origin = middle_of(&self.part, self.at, &self.face, 0);
        surface_sketch(part, vec![self.face.clone()], origin, edits).expect("flat")
    }

    /// The places of [`AROUND`] holes across the circle of the Surface Sketch at `sketch` of `part`: its image in space
    /// at every eighth of its range, from its start.
    pub(crate) fn around(&self, part: &Part, sketch: usize) -> Vec<Vec3> {
        let state = part.state_after(sketch).expect("computed");
        let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
        let regions = entry.regions_on_faces().expect("on Faces");
        let disc = regions
            .regions()
            .iter()
            .min_by_key(|r| r.bounds.len())
            .expect("regions");
        let world = regions.world();
        let lane = world
            .face(disc.faces[0].0)
            .lanes()
            .next()
            .expect("the circle bounds the disc");
        let edge = lane.edge();
        let (t0, t1) = (edge.t0(), edge.t1());
        (0..AROUND)
            .map(|k| edge.curve().eval(t0 + (t1 - t0) * k as f64 / AROUND as f64))
            .collect()
    }

    /// Cuts a hole of the case through `through` at the marker of `part`, along the normal of the base plane most
    /// parallel to the normal of the Face at the origin of the sketch, from that plane through the origin of space
    /// towards `through`: the index of its extrusion.
    pub(crate) fn hole(&self, part: &mut Part, through: Vec3) -> usize {
        let state = self.part.state_after(self.at).expect("computed");
        let Some(Located::Face(face)) = state.locate(self.face.name()) else {
            panic!("the Face")
        };
        let uv = middle_of(&self.part, self.at, &self.face, 0).parameters.uv;
        let normal = state.world().face(face).surface().normal(uv.x, uv.y);
        let plane = [BasePlane::Top, BasePlane::Front, BasePlane::Right]
            .into_iter()
            .max_by(|a, b| {
                let (a, b) = (
                    a.frame(false).z().dot(normal).abs(),
                    b.frame(false).z().dot(normal).abs(),
                );
                a.total_cmp(&b)
            })
            .expect("three planes");
        let flip = plane.frame(false).z().dot(through) < 0.0;
        let extent = ExtrudeExtent::OneSide(EndCondition::Blind(HOLE_REACH));
        hole_through(part, plane, through, self.hole, extent, flip)
    }
}

/// A block with a Surface Sketch on its top holding a circle of radius 1, and the top rebuilt on a Surface of its own
/// after the sketch, a net of [`REBUILT_DEGREE`]: the part, the index of the sketch and that of the rebuild.
pub(crate) fn sketch_on_a_rebuilt_top() -> (Part, usize, usize) {
    let mut part = crate::tests::block().part;
    let top = face_reference(&part, 1, Token::End);
    let origin = middle_of(&part, 1, &top, 0);
    let (sketch, _) = surface_sketch(&mut part, vec![top.clone()], origin, &circle(0.0, 0.0, 1.0)).expect("flat");
    let name = part.new_feature_name(Token::Freeform);
    let net = pm_geometric_algorithms::NetSpace {
        degree: [REBUILT_DEGREE; 2],
        spans: [1; 2],
    };
    let rebuild = crate::FreeformFeature::new(name, vec![top], net.into(), None, Vec::new(), Vec::new());
    let at = part.insert(Feature::Freeform(rebuild));
    part.regenerate(at).expect("the top rebuilt");
    (part, sketch, at)
}

/// The degree of the net of [`sketch_on_a_rebuilt_top`]: any degree rebuilds a plane; that of the tests of the
/// rebuild.
const REBUILT_DEGREE: usize = 5;

/// A Surface Sketch with Faces of a part changed since so that a Face of the part reaches beyond the Faces of the
/// sketch on its Surface: the part after the change, the index of the sketch and that of the change.
pub(crate) struct BeyondTheSketch {
    /// What changed, for the messages of the tests.
    pub(crate) change: &'static str,
    /// The part after the change.
    pub(crate) part: Part,
    /// The index of the sketch.
    pub(crate) sketch: usize,
    /// The index of the change.
    pub(crate) at: usize,
    /// The number of Faces a Split Line of the sketch adds: each Face grown is split into one under each region it
    /// holds a piece of and the part beyond.
    pub(crate) split: usize,
    /// The number of Edges a Split Line of the sketch makes along joins of its Faces: on each Face grown across a join,
    /// the stretches of the join between its ends and the curves of the sketch that cross it, each between a Face under
    /// a region and the part beyond.
    pub(crate) along_joins: usize,
}

/// Half the width of the rectangles across the joins of [`beyond_the_sketch`].
const ACROSS: f64 = 1.5;
/// The radius of the round of the block of [`beyond_the_sketch`].
pub(crate) const ROUND: f64 = 1.0;
/// The radius of the circle on the top of the block of [`beyond_the_sketch`] and of [`circle_with_a_node`].
pub(crate) const ON_TOP: f64 = 2.0;
/// The radius of the holes through the top of the block of [`beyond_the_sketch`] and of [`circle_with_a_node`].
pub(crate) const TOP_HOLE: f64 = 0.4;
/// How far the holes through the top of the block reach from Top: through the block, 5 high, and beyond.
const TOP_HOLE_REACH: f64 = 20.0;

/// The Surface Sketches whose Faces reach beyond their own since:
/// - a block with one rounded Edge, a rectangle across lid, round and side from the middle of the lid to that of the
///   side, and then the round deleted with its hole patched, so that lid and side grow across their joins with it;
/// - the wall of a slot with a rectangle across the join of a round end and a plane, and then a block added flush with
///   the planes that buries the round end, so that the planes grow across their joins with it;
/// - the top of a block with the window of a hole across a circle about its middle, and then the hole closed by
///   deleting its wall with the windows patched, so that the top grows across the window;
/// - a zone of a sphere joined smoothly to a zone of a torus, a rectangle across the join, and then the torus deleted
///   with its hole patched, so that the sphere grows across its join with it;
/// - a cylinder joined smoothly to a plane, a rectangle across the join, and then the plane deleted with its hole
///   patched, so that the cylinder grows on around its axis across its join with it.
pub(crate) fn beyond_the_sketch() -> Vec<BeyondTheSketch> {
    use crate::surface_regions_tests::polygon;
    let mut cases = Vec::new();
    let (mut part, at, faces) = rounded_block(ROUND);
    let sketch = across_the_faces(&mut part, at, &faces);
    let at = delete_patched(&mut part, vec![faces[1].clone()]);
    cases.push(BeyondTheSketch {
        change: "the round deleted",
        part,
        sketch,
        at,
        split: 4,
        along_joins: 6,
    });
    let (mut part, at, wall) = slot();
    let origin = middle_of(&part, at, &wall[0], 0);
    let corners = [(-1.0, -1.0), (5.0, -1.0), (5.0, 1.0), (-1.0, 1.0)].map(|(x, y)| Vec2::new(x, y));
    let (sketch, _) = surface_sketch(&mut part, wall, origin, &polygon(0, &corners)).expect("flat");
    let (r, l) = (SLOT_RADIUS, SLOT_LENGTH);
    let profile = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &crate::tests::rectangle(l - 1.0, -r, r + 2.0, 2.0 * r),
    );
    let body = crate::tests::body_reference(&part, profile);
    let region = crate::tests::region_reference(&part, profile, 0);
    let name = part.new_feature_name(Token::Extrude);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT));
    let add = ProfileResult::Solid(ToolOperation::Add(vec![body]));
    let at = part.insert(Feature::Extrude(ExtrudeFeature::new(
        name,
        vec![region],
        extent,
        false,
        add,
    )));
    part.regenerate(at).expect("the block buries the round end");
    cases.push(BeyondTheSketch {
        change: "the round end buried",
        part,
        sketch,
        at,
        split: 3,
        along_joins: 4,
    });
    let mut part = crate::tests::block().part;
    let top = face_reference(&part, 1, Token::End);
    let origin = middle_of(&part, 1, &top, 0);
    let through = top_middle(&part) + Vec3::new(ON_TOP, 0.0, 0.0);
    let hole = top_hole(&mut part, through);
    let (sketch, _) = surface_sketch(&mut part, vec![top], origin, &circle(0.0, 0.0, ON_TOP)).expect("flat");
    let wall = {
        let state = part.state_after(hole).expect("computed");
        let world = state.world();
        let wall = world
            .faces()
            .iter()
            .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
            .map(|(_, f)| f.name().clone())
            .expect("the wall of the hole");
        Reference::new(state, wall).expect("the wall exists")
    };
    let at = delete_patched(&mut part, vec![wall]);
    cases.push(BeyondTheSketch {
        change: "the window closed",
        part,
        sketch,
        at,
        split: 2,
        along_joins: 0,
    });
    let (mut part, at, faces) = sphere_and_torus();
    let sketch = across_the_faces(&mut part, at, &faces);
    let at = delete_patched(&mut part, vec![faces[1].clone()]);
    cases.push(BeyondTheSketch {
        change: "the torus deleted",
        part,
        sketch,
        at,
        split: 2,
        along_joins: 3,
    });
    let (mut part, at, faces) = quarter_round();
    let sketch = across_the_faces(&mut part, at, &faces);
    let at = delete_patched(&mut part, vec![faces[1].clone()]);
    cases.push(BeyondTheSketch {
        change: "the plane beside the cylinder deleted",
        part,
        sketch,
        at,
        split: 2,
        along_joins: 3,
    });
    cases
}

#[test]
fn of_the_pieces_of_a_source_a_sketch_on_faces_takes_those_on_its_faces() {
    // Two walls of a prism on an L of two lines and their opposites: the sketch lies on the first alone.
    let corners = [(0.0, 0.0), (6.0, 0.0), (6.0, 5.0), (0.0, 5.0)];
    let (part, at, walls) = wall(&corners, &[&[0, 1], &[1, 2], &[2, 3], &[3, 0]]);
    let input = part.state_after(at).expect("computed");
    let faces = resolve_faces(&walls, input).expect("resolved");
    let origin = middle_of(&part, at, &walls[0], 0);
    let placement = SurfacePlacement::new(input, &faces[..1], &origin).expect("a plane lies flat");
    let world = input.world();
    let bounds = |id: EdgeId, face: FaceId| world.edge(id).lanes().any(|lane| lane.face().id() == face);
    let edges = |on: bool| -> Vec<Located> {
        let of_all = world.edges().iter().map(|(id, _)| id);
        of_all
            .filter(|&id| bounds(id, faces[0][0]) == on)
            .map(Located::Edge)
            .collect()
    };
    let (here, elsewhere) = (edges(true), edges(false));
    assert_eq!((here.len(), elsewhere.len()), (4, 8));
    let mixed = vec![elsewhere[0], here[0], elsewhere[1], here[1]];
    assert_eq!(input.taken_of(mixed.clone(), Some(&placement)), [here[0], here[1]]);
    // Everything where nothing lies there, for one object, and in a plane.
    assert_eq!(input.taken_of(elsewhere.clone(), Some(&placement)), elsewhere);
    assert_eq!(input.taken_of(vec![elsewhere[0]], Some(&placement)), [elsewhere[0]]);
    assert_eq!(input.taken_of(mixed.clone(), None), mixed);
    // Faces and Vertices likewise.
    let of_two = |hits: [Located; 2]| input.taken_of(hits.to_vec(), Some(&placement));
    let [first, second] = [faces[0][0], faces[1][0]].map(Located::Face);
    assert_eq!(of_two([second, first]), [first]);
    let ends = |edge: Located| match edge {
        Located::Edge(edge) => Located::Vertex(world.edge(edge).start().expect("a vertex").id()),
        other => panic!("an Edge, not {other:?}"),
    };
    let is_off = |&edge: &Located| match ends(edge) {
        Located::Vertex(v) => !world.vertex(v).edges().any(|e| bounds(e.id(), faces[0][0])),
        _ => false,
    };
    let off = elsewhere
        .iter()
        .copied()
        .find(is_off)
        .expect("an Edge that starts beside the wall");
    assert_eq!(of_two([ends(off), ends(here[0])]), [ends(here[0])]);
}

/// The middle of the join of the sphere and the torus of [`sphere_and_torus`] in the flat of a Surface Sketch on both
/// Faces `faces` after `at` with its origin `origin`.
pub(crate) fn middle_of_the_join(part: &Part, at: usize, faces: &[Reference], origin: &SurfacePlace) -> Vec2 {
    let input = part.state_after(at).expect("computed");
    let resolved = resolve_faces(faces, input).expect("resolved");
    let placement = SurfacePlacement::new(input, &resolved, origin).expect("the Faces lie flat");
    // The join on the profile, turned half the revolve about the y axis of Top.
    let (sin, cos) = pm_numerics::sin_cos(SPHERE_TO_TORUS);
    let (turn_sin, turn_cos) = pm_numerics::sin_cos(REVOLVED / 2.0);
    let middle = Vec3::new(SPHERE * sin * turn_cos, SPHERE * cos, -SPHERE * sin * turn_sin);
    let place = SurfacePlacement::place_near(input, &resolved, 0, middle);
    placement.flattening().point(0, place.parameters.uv)
}

/// How far the plane y = R of the wall of [`quarter_round`] reaches beyond the axis of its cylinder.
const BEYOND_THE_AXIS: f64 = 2.0;

/// A wall around a quarter of a circle of radius [`RADIUS`] about the origin of Top, from +x to +y, joined smoothly to
/// the line from +y on in −x to [`BEYOND_THE_AXIS`] beyond the axis and to the line down from +x; from the end of the
/// first line a line turns up and back at half a right angle, one unit in x, so that the cylinder grown on around its
/// axis meets it beyond its end; lines close the wall as far below the axis. Extruded [`HEIGHT`] high: the part, the
/// index of the extrusion, and the Faces on the cylinder and on the plane y = R it is joined to.
fn quarter_round() -> (Part, usize, [Reference; 2]) {
    let (r, l) = (RADIUS, BEYOND_THE_AXIS);
    let half = r * std::f64::consts::FRAC_1_SQRT_2;
    let corners = [
        (0.0, 0.0),
        (r, 0.0),
        (half, half),
        (0.0, r),
        (-l, r),
        (-l - 1.0, r + 1.0),
        (-l - 1.0, -l),
        (r, -l),
    ];
    let curves: [&[usize]; 6] = [&[0, 1, 2, 3], &[3, 4], &[4, 5], &[5, 6], &[6, 7], &[7, 1]];
    let (part, at, wall) = wall(&corners, &curves);
    let state = part.state_after(at).expect("computed");
    let surface = |reference: &Reference| {
        let Some(Located::Face(face)) = state.locate(reference.name()) else {
            panic!("a Face of the wall")
        };
        state.world().face(face).surface().clone()
    };
    let cylinder = wall
        .iter()
        .find(|w| matches!(surface(w), pm_geometry::Surface::Cylinder(_)))
        .expect("the cylinder")
        .clone();
    let beside = wall
        .iter()
        .find(|w| match surface(w) {
            pm_geometry::Surface::Plane(p) => p.frame().z().y.abs() > 0.99 && p.frame().origin().y > 0.0,
            _ => false,
        })
        .expect("the plane y = R")
        .clone();
    (part, at, [cylinder, beside])
}

/// Inserts a Surface Sketch on `faces` of `part` after `at`, with its origin at the middle of the first, holding a
/// rectangle [`ACROSS`] wide on either side of the line from the origin to the middle of the last: its index.
fn across_the_faces(part: &mut Part, at: usize, faces: &[Reference]) -> usize {
    use crate::surface_regions_tests::polygon;
    let origin = middle_of(part, at, &faces[0], 0);
    let input = part.state_after(at).expect("computed").clone();
    let placement = SurfacePlacement::new(&input, &resolve_faces(faces, &input).expect("resolved"), &origin)
        .expect("the Faces lie flat");
    let last = faces.len() - 1;
    let middle = middle_of(part, at, &faces[last], u32::try_from(last).expect("few Faces"));
    let target = placement.flattening().point(last, middle.parameters.uv);
    let along = target.normalized().expect("the middles lie apart");
    let across = Vec2::new(-along.y, along.x) * ACROSS;
    let corners = [across, -across, target - across, target + across];
    surface_sketch(part, faces.to_vec(), origin, &polygon(0, &corners))
        .expect("flat")
        .0
}

/// The mantle of the cylinder of [`cylinder`] split by a Split Line along the ring through its middle into two bands on
/// its Surface, a Surface Sketch on both with a circle of radius 1 centred on the old split, and then one band deleted
/// with its hole patched, so that the other grows across their join on their one Surface: the part, the index of the
/// sketch and that of the Delete Face.
pub(crate) fn circle_on_an_old_split() -> (Part, usize, usize) {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let ring = crate::split_line_tests::ring_edits_at(&part, at, &mantle, &origin, 0.0);
    let (ring, _) = surface_sketch(&mut part, vec![mantle], origin, &ring).expect("flat");
    let middle = origin_of(&part, ring);
    let split = crate::split_line_tests::split_line(&mut part, ring).expect("the ring splits the mantle");
    let state = part.state_after(split).expect("computed");
    let bands: Vec<Reference> = state
        .world()
        .faces()
        .iter()
        .filter(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
        .map(|(_, f)| Reference::new(state, f.name().clone()).expect("a band"))
        .collect();
    assert_eq!(bands.len(), 2, "two bands");
    let resolved = resolve_faces(&bands, state).expect("resolved");
    let origin = SurfacePlacement::place_near(state, &resolved, 0, middle);
    let (sketch, _) = surface_sketch(&mut part, bands.clone(), origin, &circle(0.0, 0.0, 1.0)).expect("flat");
    let at = delete_patched(&mut part, vec![bands[1].clone()]);
    (part, sketch, at)
}

/// The radius of the sphere of [`sphere_and_torus`].
const SPHERE: f64 = 10.0;
/// The radius of the tube of the torus of [`sphere_and_torus`].
const TUBE: f64 = 2.0;
/// The angle from the pole at which the sphere of [`sphere_and_torus`] meets its torus.
const SPHERE_TO_TORUS: f64 = PI / 3.0;
/// The angle the profile of [`sphere_and_torus`] is revolved by.
const REVOLVED: f64 = 1.0;

/// A zone of a sphere of radius [`SPHERE`] from its pole to [`SPHERE_TO_TORUS`] joined smoothly along that parallel
/// to a zone of a torus of tube [`TUBE`] down to its widest parallel, closed by a cylinder down to Top and Top: the
/// profile on Top revolved by [`REVOLVED`] about the y axis. The part, the index of the revolve and the Faces on the
/// sphere and on the torus.
pub(crate) fn sphere_and_torus() -> (Part, usize, [Reference; 2]) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let on_circle = |centre: Vec2, radius: f64, angle: f64| {
        let (sin, cos) = pm_numerics::sin_cos(angle);
        centre + Vec2::new(sin, cos) * radius
    };
    let join = on_circle(Vec2::ZERO, SPHERE, SPHERE_TO_TORUS);
    let tube = join * (1.0 - TUBE / SPHERE);
    let widest = on_circle(tube, TUBE, FRAC_PI_2);
    // The centre of the sphere on the axis, its pole, the middle of its arc, the join, the middle of the arc of the
    // tube, its widest point, the foot of the cylinder on Top and the centre of the tube.
    let points = [
        Vec2::ZERO,
        on_circle(Vec2::ZERO, SPHERE, 0.0),
        on_circle(Vec2::ZERO, SPHERE, SPHERE_TO_TORUS / 2.0),
        join,
        on_circle(tube, TUBE, (SPHERE_TO_TORUS + FRAC_PI_2) / 2.0),
        widest,
        Vec2::new(widest.x, 0.0),
        tube,
    ];
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|p| SketchEdit::AddPoint {
            position: p.with_z(0.0),
        })
        .collect();
    let arc = |center: usize, start: usize| SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(pm_sketch::ArcEntity {
            center: created(center),
            start: created(start),
            mid: created(start + 1),
            end: created(start + 2),
        }),
        construction: false,
    };
    let line = |start: usize, end: usize| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(start),
            end: created(end),
        }),
        construction: false,
    };
    // Line 2 lies on the axis, as revolve_about_line_2 takes it.
    edits.extend([arc(0, 1), arc(7, 3), line(5, 6), line(0, 1), line(6, 0)]);
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let at = revolve_about_line_2(&mut part, profile, REVOLVED);
    let state = part.state_after(at).expect("computed");
    let on = |kind: fn(&pm_geometry::Surface) -> bool| {
        let (_, face) = state
            .world()
            .faces()
            .iter()
            .find(|(_, f)| kind(f.surface()))
            .expect("the Face");
        Reference::new(state, face.name().clone()).expect("the Face exists")
    };
    let sphere = on(|s| matches!(s, pm_geometry::Surface::Sphere(_)));
    let torus = on(|s| matches!(s, pm_geometry::Surface::Torus(_)));
    (part, at, [sphere, torus])
}

/// The middle of the top of the block of [`crate::tests::block`], in space.
pub(crate) fn top_middle(part: &Part) -> Vec3 {
    let state = part.state_after(1).expect("computed");
    let top = face_reference(part, 1, Token::End);
    let Some(Located::Face(face)) = state.locate(top.name()) else {
        panic!("the top")
    };
    let f = state.world().face(face);
    let uv = f.uv_box().center();
    f.surface().eval(uv.x, uv.y)
}

/// Inserts a Delete Face of `faces` that patches their holes and regenerates it: its index.
pub(crate) fn delete_patched(part: &mut Part, faces: Vec<Reference>) -> usize {
    let name = part.new_feature_name(Token::DeleteFace);
    let delete = crate::DeleteFaceFeature::new(name, faces, crate::DeleteFaceOption::Patch);
    let at = part.insert(Feature::DeleteFace(delete));
    part.regenerate(at).expect("the neighbours meet across the holes");
    at
}

/// Inserts on the top of the block of [`crate::tests::block`] in `part` (holes cut through it or not) a Surface Sketch
/// holding a circle of radius [`ON_TOP`] about the middle of the top and a line from the point of the circle at
/// `angle` from the x axis of the sketch into the circle, half a right angle to its radius on the side `side` (+1 or
/// −1) of the way the circle runs: so that the circle is one edge of the arrangement over its period, from that point,
/// a node, around to it. The index of the sketch and the names of its edits.
pub(crate) fn sketch_with_a_node(part: &mut Part, angle: f64, side: f64) -> (usize, Vec<Vec<Name>>) {
    let top = face_reference(part, 1, Token::End);
    let origin = middle_of(part, 1, &top, 0);
    let radial = Vec2::new(pm_numerics::cos(angle), pm_numerics::sin(angle));
    let tangent = Vec2::new(-radial.y, radial.x);
    let node = radial * ON_TOP;
    let inward = (tangent * side - radial).normalized().expect("a direction");
    let mut edits = circle(0.0, 0.0, ON_TOP);
    edits.extend(line_edits_after(edits.len(), node, node + inward));
    surface_sketch(part, vec![top], origin, &edits).expect("flat")
}

/// The node of the sketch of [`sketch_with_a_node`] at `angle` in `part`, a sketch at `sketch` on the top without
/// holes, in space, and the direction its circle runs there.
pub(crate) fn node_of(part: &Part, sketch: usize, angle: f64) -> (Vec3, Vec3) {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let in_space = |p: Vec2| entry.place().point_in_space(p.with_z(0.0)).expect("on the top");
    let radial = Vec2::new(pm_numerics::cos(angle), pm_numerics::sin(angle));
    let node = radial * ON_TOP;
    let at = in_space(node);
    (at, in_space(node + Vec2::new(-radial.y, radial.x)) - at)
}

/// Cuts a hole of radius [`TOP_HOLE`] through the block of [`crate::tests::block`] in `part` about the normal of Top
/// through `through`: the index of its extrusion, at the marker.
pub(crate) fn top_hole(part: &mut Part, through: Vec3) -> usize {
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(TOP_HOLE_REACH));
    hole_through(part, BasePlane::Top, through, TOP_HOLE, extent, false)
}

/// The distance of `p` from the axis of the cylinder of [`cylinder`].
pub(crate) fn from_axis(p: Vec3) -> f64 {
    let n = BasePlane::Top.frame(false).z();
    (p - n * p.dot(n)).length()
}

/// The length of the curve over [t0, t1].
pub(crate) fn length(curve: &Curve, t0: f64, t1: f64) -> f64 {
    curve.length(t0, t1).expect("a length")
}

#[test]
fn a_surface_sketch_lies_on_a_cylinder_and_goes_around_it() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let mut edits = line_edits(Vec2::new(0.0, -1.0), Vec2::new(0.0, 1.0));
    edits.extend(line_edits_after(edits.len(), Vec2::new(-1.5, 0.5), Vec2::new(1.5, 0.5)));
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("the mantle lies flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state
        .sketch(part.features()[sketch].name())
        .expect("the sketch is in the state");
    let faces = entry.faces().expect("a Surface Sketch lies on Faces");
    // The frame: the origin on the mantle, z out of the material, x and y in the tangent plane.
    let frame = faces.frame();
    assert!(near(from_axis(frame.origin()), RADIUS));
    assert!(
        near(from_axis(frame.origin() + frame.z()), RADIUS + 1.0),
        "z faces out of the cylinder"
    );
    assert!(
        near(frame.x().dot(BasePlane::Top.frame(false).z()), 0.0),
        "x runs around the cylinder"
    );
    // Its boundary: the two rings unrolled into lines of the length of the circumference, their ends named by the
    // start and the end of their Edges, as fixed curves of the implicit derivation.
    let boundary = faces.boundary();
    assert_eq!(boundary.entities.len(), 2);
    assert_eq!(boundary.points.len(), 4);
    for entity in &boundary.entities {
        let EntityGeometry::Line(line) = &entity.geometry else {
            panic!("a ring unrolls into a line")
        };
        let (a, b) = (boundary.points[line.start].position, boundary.points[line.end].position);
        assert!(near(a.dist(b), TAU * RADIUS), "{a:?} {b:?}");
        assert!(near((a.y - b.y).abs(), 0.0));
        assert_eq!(entity.key.role, Token::Projected);
        let sources = &entity.key.sources;
        let roles: Vec<Token> = [line.start, line.end]
            .iter()
            .map(|&p| boundary.points[p].key.role)
            .collect();
        assert_eq!(roles, [Token::Start, Token::End]);
        assert!(
            [line.start, line.end]
                .iter()
                .all(|&p| boundary.points[p].key.sources == *sources)
        );
    }
    let rings: Vec<f64> = boundary
        .entities
        .iter()
        .map(|e| {
            let EntityGeometry::Line(line) = &e.geometry else {
                unreachable!()
            };
            boundary.points[line.start].position.y
        })
        .collect();
    assert!(near((rings[0] - rings[1]).abs(), HEIGHT), "{rings:?}");
    let boundaries: Vec<_> = entry
        .sketch
        .derivations()
        .filter(|(_, d)| d.kind == DerivationKind::Boundary)
        .collect();
    assert_eq!(boundaries.len(), 1);
    assert_eq!(entry.sketch.boundary(), Some(boundaries[0].0));
    // Points: the origin on the mantle; half the circumference on, the opposite point; once around, the same point.
    let place = entry.place();
    let at = |x: f64, y: f64| place.point_in_space(Vec3::new(x, y, 0.0));
    let start = at(0.0, 0.0).expect("on the mantle");
    assert!(start.coincides(frame.origin(), CARRIED));
    assert!(near(
        at(PI * RADIUS, 0.0).expect("on the mantle").dist(start),
        2.0 * RADIUS
    ));
    for k in [-2.0, 1.0, 3.0] {
        let turned = at(TAU * RADIUS * k, 0.0).expect("on another turn");
        assert!(turned.coincides(start, CARRIED), "turn {k}: {turned:?}");
    }
    assert_eq!(at(0.0, HEIGHT), None, "beyond the rings");
    // Curves: along the axis a line of the same length; around it an arc of the cylinder of the same length.
    let curve_of = |edit: usize| {
        let Some(hit) = state.locate(&names[edit][0]) else {
            panic!("the entity is in the state")
        };
        state.curve_of(hit).expect("an image").expect("one Curve")
    };
    let (along, t0, t1) = curve_of(2);
    assert!(matches!(along, Curve::Line(_)));
    assert!(near(length(&along, t0, t1), 2.0));
    let (around, t0, t1) = curve_of(5);
    let Curve::Circle(arc) = &around else {
        panic!("an arc around the cylinder, got {around:?}")
    };
    assert!(near(arc.radius(), RADIUS));
    assert!(near(length(&around, t0, t1), 3.0));
}

#[test]
fn the_origin_near_a_point_is_the_foot_of_the_point_on_the_face() {
    let (part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let state = part.state_after(at).expect("computed");
    let faces = resolve_faces(&[mantle], state).expect("the mantle");
    // A point outside the cylinder, and one inside, at the height 1 in the direction (3, 4) from the axis.
    let n = BasePlane::Top.frame(false).z();
    let across = BasePlane::Top.frame(false).x() * 0.6 + BasePlane::Top.frame(false).y() * 0.8;
    for distance in [RADIUS + 2.0, RADIUS - 1.0] {
        let point = across * distance + n;
        let place = SurfacePlacement::place_near(state, &faces, 0, point);
        assert_eq!(place.face, 0);
        let face = state.world().face(faces[0][0]);
        let foot = face.surface().eval(place.parameters.uv.x, place.parameters.uv.y);
        assert!((foot - (across * RADIUS + n)).length() < CARRIED, "{foot:?}");
    }
}

#[test]
fn what_leaves_the_faces_is_refused_where_it_is_taken_whole() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let edits = line_edits(Vec2::new(0.0, 1.0), Vec2::new(0.0, HEIGHT));
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("the mantle lies flat");
    let state = part.state_after(sketch).expect("computed");
    let locate = |edit: usize| state.locate(&names[edit][0]).expect("in the state");
    // The point beyond the ring has no place in space; the line across the ring has an image only in part.
    assert!(matches!(state.point_of(locate(0)), Ok(Some(_))));
    assert!(matches!(
        state.point_of(locate(1)),
        Err(FeatureError::Sketch(SketchError::LeavesFaces(name))) if name == names[1][0]
    ));
    assert!(matches!(
        state.curve_of(locate(2)),
        Err(FeatureError::Sketch(SketchError::LeavesFaces(name))) if name == names[2][0]
    ));
    // In pieces, the part on the mantle.
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let line = Curve::Line(Line::new(Vec3::new(0.0, 1.0, 0.0), Vec3::Y));
    let pieces = entry
        .place()
        .curve_in_space(&line, None, 0.0, HEIGHT - 1.0)
        .expect("the image");
    assert_eq!(pieces.len(), 1);
    let (piece, t0, t1) = &pieces[0];
    assert!(near(length(piece, *t0, *t1), HEIGHT / 2.0 - 1.0), "up to the ring");
    // The point for a label lies in the middle of that part: the middle of the line itself lies beyond the ring.
    let placed = entry
        .place()
        .placed_curve(&line, None, 0.0, HEIGHT - 1.0)
        .expect("the image");
    assert!(entry.place().point_in_space(line.eval((HEIGHT - 1.0) / 2.0)).is_none());
    let covered = entry
        .place()
        .point_in_space(line.eval((HEIGHT / 2.0 - 1.0) / 2.0))
        .expect("on the mantle");
    assert!(placed.middle.expect("a point of the image").coincides(covered, CARRIED));
    // Nothing of a line beyond the ring: no piece and no point.
    let beyond = entry
        .place()
        .placed_curve(&line, None, HEIGHT / 2.0, HEIGHT - 1.0)
        .expect("an empty image");
    assert!(beyond.pieces.is_empty() && beyond.middle.is_none());
}

#[test]
fn a_curve_in_a_frame_is_placed_with_the_image_of_its_middle() {
    let frame = pm_geometry::Frame::WORLD;
    let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, 0.0), Vec3::Y));
    let placed = SketchPlace::Frame(&frame)
        .placed_curve(&line, None, 1.0, 5.0)
        .expect("a frame carries every curve");
    assert_eq!(placed.pieces.len(), 1);
    let middle = placed.middle.expect("a point of the curve");
    assert!(
        middle.coincides(Vec3::new(1.0, 5.0, 0.0), LINEAR_RESOLUTION),
        "{middle:?}"
    );
}

/// A block 20 × 10 × 5 with the Edge between its lid and a side rounded with `radius`: the part, the index of the
/// fillet and the lid, the round and the side, in this order.
pub(crate) fn rounded_block(radius: f64) -> (Part, usize, [Reference; 3]) {
    let mut block = crate::tests::block();
    let lid = face_reference(&block.part, 1, Token::End);
    let edge = {
        let state = block.part.state_after(1).expect("computed");
        let Some(Located::Face(lid)) = state.locate(lid.name()) else {
            panic!("the lid")
        };
        let edge = state.world().face(lid).lanes().next().expect("a lane").edge();
        Reference::new(state, edge.name().expect("named").clone()).expect("the edge exists")
    };
    let name = block.part.new_feature_name(Token::Fillet);
    let set = crate::FilletSet {
        targets: vec![edge],
        size: radius,
        controls: Vec::new(),
    };
    let at = block
        .part
        .insert(Feature::Fillet(crate::FilletFeature::new(name, vec![set], true)));
    block.part.regenerate(at).expect("the edge rounds");
    let state = block.part.state_after(at).expect("computed");
    let round = face_reference(&block.part, at, Token::Blend);
    let Some(Located::Face(blend)) = state.locate(round.name()) else {
        panic!("the round")
    };
    let Some(Located::Face(lid_now)) = state.locate(lid.name()) else {
        panic!("the lid")
    };
    // The side: the Face across the smooth Edge of the round that is not the lid.
    let side: FaceId = state
        .world()
        .face(blend)
        .lanes()
        .filter(|l| l.edge().is_smooth())
        .flat_map(|l| l.edge().lanes().map(|other| other.face().id()).collect::<Vec<_>>())
        .find(|&f| f != blend && f != lid_now)
        .expect("a side joins the round");
    let side = Reference::new(state, state.world().face(side).name().clone()).expect("the side exists");
    let lid = Reference::new(state, lid.name().clone()).expect("the lid exists");
    (block.part, at, [lid, round, side])
}

#[test]
fn a_line_across_a_round_is_a_chain_of_images_with_the_length_of_the_line() {
    let (mut part, at, faces) = rounded_block(1.0);
    let origin = middle_of(&part, at, &faces[0], 0);
    // The middle of the side in the flat, from the flattening of the Faces as the sketch will have them.
    let input = part.state_after(at).expect("computed").clone();
    let placement = SurfacePlacement::new(&input, &resolve_faces(&faces, &input).expect("resolved"), &origin)
        .expect("the three Faces lie flat");
    let side = middle_of(&part, at, &faces[2], 2);
    let target = placement.flattening().point(2, side.parameters.uv);
    let (sketch, names) =
        surface_sketch(&mut part, faces.to_vec(), origin, &line_edits(Vec2::ZERO, target)).expect("lies flat");
    let state = part.state_after(sketch).expect("computed");
    let hit = state.locate(&names[2][0]).expect("the line");
    assert!(matches!(state.curve_of(hit), Ok(None)), "a chain is no one Curve");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let line = Curve::Line(Line::new(
        Vec3::ZERO,
        target.with_z(0.0).normalized().expect("a direction"),
    ));
    let pieces = entry
        .place()
        .curve_in_space(&line, None, 0.0, target.length())
        .expect("the image");
    assert_eq!(pieces.len(), 3, "lid, round, side: {pieces:?}");
    assert!(matches!(pieces[1].0, Curve::Circle(_)), "across the round an arc");
    // The point for a label is the image of the middle of the line, whichever of the pieces holds it, and each piece
    // of the image names the point of the line it runs through, whichever way the line runs.
    let back = -target.with_z(0.0).normalized().expect("a direction");
    let back = Curve::Line(Line::new(target.with_z(0.0), back));
    for curve in [&line, &back] {
        let placed = entry
            .place()
            .placed_curve(curve, None, 0.0, target.length())
            .expect("the image");
        let half = entry
            .place()
            .point_in_space(curve.eval(target.length() / 2.0))
            .expect("on the Faces");
        assert!(placed.middle.expect("on the Faces").coincides(half, CARRIED));
        for piece in entry
            .faces()
            .expect("on Faces")
            .curve_image(curve, None, 0.0, target.length())
            .expect("the image")
        {
            let s = (piece.range.0 + piece.range.1) / 2.0;
            let at = entry.place().point_in_space(curve.eval(s)).expect("on the Faces");
            assert!(piece.point_at(s).coincides(at, CARRIED), "{s}");
        }
    }
    let total: f64 = pieces.iter().map(|(c, t0, t1)| length(c, *t0, *t1)).sum();
    assert!(near(total, target.length()), "{total} against {}", target.length());
    // The ends meet on the Edges.
    for w in pieces.windows(2) {
        let (a, b) = (w[0].0.eval(w[0].2), w[1].0.eval(w[1].1));
        assert!(a.coincides(b, LINEAR_RESOLUTION), "{a:?} {b:?}");
    }
    let end = entry.place().point_in_space(target.with_z(0.0)).expect("on the side");
    let surface = state.world().face(match state.locate(faces[2].name()) {
        Some(Located::Face(f)) => f,
        _ => panic!("the side"),
    });
    assert!(end.coincides(
        surface.surface().eval(side.parameters.uv.x, side.parameters.uv.y),
        CARRIED
    ));
}

/// The Face of `reference` in `state`.
fn face_in(state: &crate::State, reference: &Reference) -> FaceId {
    match state.locate(reference.name()) {
        Some(Located::Face(face)) => face,
        other => panic!("{} is a Face, not {other:?}", reference.name().to_text()),
    }
}

#[test]
fn the_faces_offered_next_are_those_joined_along_smooth_edges_nearest_first() {
    let (part, at, faces) = rounded_block(1.0);
    let state = part.state_after(at).expect("computed");
    let [lid, round, side] = faces.each_ref().map(|reference| face_in(state, reference));
    // From the lid the round is adjacent, and the side lies one Edge farther.
    let from_lid = SurfacePlacement::smooth_neighbours(state, &[lid]);
    assert_eq!(from_lid.adjacent, vec![round]);
    assert_eq!(from_lid.reachable, vec![round, side]);
    // From the round both are adjacent, and nothing lies farther.
    let from_round = SurfacePlacement::smooth_neighbours(state, &[round]);
    let mut adjacent = from_round.adjacent.clone();
    adjacent.sort();
    let mut both = vec![lid, side];
    both.sort();
    assert_eq!(adjacent, both);
    assert_eq!(from_round.reachable, from_round.adjacent);
    // A Face of the set is never offered, also when the set reaches it through another: lid and side are joined only
    // through the round.
    let from_ends = SurfacePlacement::smooth_neighbours(state, &[lid, side]);
    assert_eq!(from_ends.adjacent, vec![round]);
    assert_eq!(from_ends.reachable, vec![round]);
    // The chain takes nothing more: every other Edge of the block is sharp. No Faces have no neighbours.
    assert_eq!(
        SurfacePlacement::smooth_neighbours(state, &[lid, round, side]),
        SmoothNeighbours::default()
    );
    assert_eq!(
        SurfacePlacement::smooth_neighbours(state, &[]),
        SmoothNeighbours::default()
    );
}

#[test]
fn every_face_offered_lies_flat_with_the_set_and_a_face_not_offered_across_a_sharp_edge_is_refused() {
    let (part, at, faces) = rounded_block(1.0);
    let state = part.state_after(at).expect("computed");
    let lid = face_in(state, &faces[0]);
    let origin = middle_of(&part, at, &faces[0], 0);
    let offered = SurfacePlacement::smooth_neighbours(state, &[lid]).reachable;
    // The set grown by each Face offered, nearest first, lies flat: the placement joins what was offered.
    for grown in 1..=offered.len() {
        let mut set = vec![vec![lid]];
        set.extend(offered[..grown].iter().map(|&face| vec![face]));
        assert!(
            SurfacePlacement::new(state, &set, &origin).is_ok(),
            "{grown} Faces offered"
        );
    }
    // On a cylinder nothing is offered beside the mantle, and a lid added anyway is refused.
    let (part, at) = cylinder();
    let state = part.state_after(at).expect("computed");
    let mantle = face_reference(&part, at, Token::Side);
    let cap = face_reference(&part, at, Token::End);
    let neighbours = SurfacePlacement::smooth_neighbours(state, &[face_in(state, &mantle)]);
    assert_eq!(neighbours, SmoothNeighbours::default());
    let origin = middle_of(&part, at, &mantle, 0);
    let set = [vec![face_in(state, &mantle)], vec![face_in(state, &cap)]];
    let error = SurfacePlacement::new(state, &set, &origin).expect_err("a sharp Edge");
    assert!(
        matches!(error, FeatureError::Parameter(ParameterError::NotTangent { .. })),
        "{error:?}"
    );
}

#[test]
fn a_face_not_joined_smoothly_to_the_origin_is_refused() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let lid = face_reference(&part, at, Token::End);
    let origin = middle_of(&part, at, &mantle, 0);
    let error = surface_sketch(&mut part, vec![mantle.clone(), lid.clone()], origin, &[]).expect_err("a sharp Edge");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NotTangent { face }) if face == lid.name()),
        "{error:?}"
    );
    // From the lid, the mantle is the one not joined.
    let origin = middle_of(&part, at, &lid, 0);
    let error = surface_sketch(&mut part, vec![lid, mantle.clone()], origin, &[]).expect_err("a sharp Edge");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NotTangent { face }) if face == mantle.name()),
        "{error:?}"
    );
}

#[test]
fn a_face_of_another_body_is_refused() {
    // A second cylinder beside the first, as a body of its own: its mantle is joined to nothing of the first.
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let beside = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &circle(4.0 * RADIUS, 0.0, RADIUS),
    );
    let beside = extrude_with(
        &mut part,
        beside,
        ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT)),
        false,
    )
    .expect("extrudes");
    let state = part.state_after(beside).expect("computed");
    let creator = part.features()[beside].name();
    let other = state
        .world()
        .faces()
        .iter()
        .map(|(_, f)| f.name().clone())
        .find(
            |n| matches!(n.body(), pm_naming::NameBody::Created { creator: c, role: Token::Side, .. } if c == creator),
        )
        .expect("the mantle of the second cylinder");
    let other = Reference::new(state, other).expect("the mantle exists");
    let origin = middle_of(&part, at, &mantle, 0);
    let error = surface_sketch(&mut part, vec![mantle, other.clone()], origin, &[]).expect_err("another Body");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NotTangent { face }) if face == other.name()),
        "{error:?}"
    );
}

#[test]
fn faces_that_meet_only_in_a_vertex_are_not_joined() {
    // A pyramid: a square on Top lofted to a point above its middle. Two opposite sides share no Edge, only the apex,
    // where nothing joins them: the second is refused as not joined, as one across a sharp Edge is.
    use crate::tool_tests::{reference, sketch_on as named_sketch_on};
    use crate::{LoftFeature, LoftPoints, PointChoice};
    let mut part = Part::new(Arc::new(Collect::default()));
    let square = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &crate::tests::rectangle(-2.0, -2.0, 4.0, 4.0),
    );
    let region = crate::tests::region_reference(&part, square, 0);
    let apex = named_sketch_on(
        &mut part,
        BasePlane::Front,
        &[SketchEdit::AddPoint {
            position: Vec3::new(0.0, 3.0, 0.0),
        }],
    );
    let points = LoftPoints {
        first: None,
        last: Some(PointChoice::On(reference(&part, &apex[0][0]))),
    };
    let name = part.new_feature_name(Token::Loft);
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    let loft = LoftFeature::new(name, vec![region], None, Vec::new(), Vec::new(), points, result);
    let at = part.insert(Feature::Loft(loft));
    part.regenerate(at).expect("the pyramid lofts");
    let state = part.state_after(at).expect("computed");
    let pyramid = state.world().body(*state.bodies().last().expect("the pyramid"));
    let sides: Vec<_> = pyramid
        .faces()
        .filter(|face| {
            matches!(
                face.name().body(),
                pm_naming::NameBody::Created { role: Token::Side, .. }
            )
        })
        .collect();
    assert_eq!(sides.len(), 4, "a triangle per line of the square");
    let edges = |face: &pm_topology::FaceRef<'_>| -> Vec<_> { face.edges().map(|edge| edge.id()).collect() };
    let vertices = |face: &pm_topology::FaceRef<'_>| -> Vec<_> {
        face.edges()
            .flat_map(|edge| [edge.start(), edge.end()])
            .flatten()
            .map(|vertex| vertex.id())
            .collect()
    };
    let first = &sides[0];
    let opposite = sides[1..]
        .iter()
        .find(|side| edges(side).iter().all(|edge| !edges(first).contains(edge)))
        .expect("the side across the pyramid shares no Edge with the first");
    let shared: Vec<_> = vertices(opposite)
        .into_iter()
        .filter(|vertex| vertices(first).contains(vertex))
        .collect();
    assert!(!shared.is_empty(), "they share the apex");
    let first = Reference::new(state, first.name().clone()).expect("the Face exists");
    let opposite = Reference::new(state, opposite.name().clone()).expect("the Face exists");
    let origin = middle_of(&part, at, &first, 0);
    let error = surface_sketch(&mut part, vec![first, opposite.clone()], origin, &[]).expect_err("only a Vertex");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NotTangent { face }) if face == opposite.name()),
        "{error:?}"
    );
}

#[test]
fn a_face_lost_upstream_fails_the_sketch_as_a_lost_reference() {
    // The Surface Sketch on the mantle, then the extrusion that made the mantle removed.
    let (mut part, sketch, _) = sketch_on_cylinder();
    let extrusion = sketch - 1;
    assert!(matches!(part.features()[extrusion], Feature::Extrude(_)));
    part.remove(extrusion);
    let error = part.regenerate(sketch - 1).expect_err("the mantle is lost").error;
    assert!(
        matches!(error, FeatureError::Reference(_, ReferenceError::Lost)),
        "{error:?}"
    );
}

/// The box of the Faces of the Surface Sketch at `sketch` in its flat, on the main turn.
fn boundary_box(part: &Part, sketch: usize) -> pm_numerics::Box2 {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let placement = entry.faces().expect("on Faces");
    placement.flattening().extent()
}

/// True if the origin of the Surface Sketch at `sketch` lies on its Faces.
fn origin_is_on_the_faces(part: &Part, sketch: usize) -> bool {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    entry.place().point_in_space(Vec3::ZERO).is_some()
}

#[test]
fn a_sketch_whose_origin_comes_to_lie_beyond_its_face_stays_where_it_was() {
    // The origin halfway up the mantle, then the cylinder a quarter as high.
    let (mut part, sketch, _) = sketch_on_cylinder();
    let before = origin_of(&part, sketch);
    assert!(origin_is_on_the_faces(&part, sketch));
    let Feature::Extrude(extrude) = part.features()[sketch - 1].clone() else {
        panic!("the extrusion of the cylinder")
    };
    let lower = ExtrudeFeature::new(
        extrude.header().name().clone(),
        extrude.profile().to_vec(),
        ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT / 4.0)),
        false,
        extrude.result().clone(),
    );
    part.replace(sketch - 1, Feature::Extrude(lower));
    part.regenerate(sketch - 1)
        .expect("the mantle lies flat about an origin beyond it");
    assert!(origin_of(&part, sketch).coincides(before, LINEAR_RESOLUTION));
    assert!(!origin_is_on_the_faces(&part, sketch));
    // The mantle lies where it is from the origin: from half the old height to a quarter of it on its side.
    let flat = boundary_box(&part, sketch);
    let (near_rim, far_rim) = (
        flat.min.y.abs().min(flat.max.y.abs()),
        flat.min.y.abs().max(flat.max.y.abs()),
    );
    assert!(near(near_rim, HEIGHT / 4.0) && near(far_rim, HEIGHT / 2.0), "{flat:?}");
}

#[test]
fn the_origin_may_lie_in_a_hole_of_its_face() {
    // A plate with a hole in its middle, where the origin is: the flat is the plate about the middle of the hole.
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits = crate::tests::rectangle(0.0, 0.0, 8.0, 6.0);
    let hole = edits.len();
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(4.0, 3.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Circle(pm_sketch::CircleEntity {
            center: created(hole),
            radius: 1.0,
        }),
        construction: false,
    });
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(1.0));
    let at = extrude_with(&mut part, profile, extent, false).expect("the plate extrudes");
    let lid = face_reference(&part, at, Token::End);
    let origin = middle_of(&part, at, &lid, 0);
    let (sketch, _) = surface_sketch(&mut part, vec![lid], origin, &[]).expect("the plate lies flat");
    assert!(!origin_is_on_the_faces(&part, sketch), "the hole");
    let flat = boundary_box(&part, sketch);
    let mut halves = [-flat.min.x, flat.max.x, -flat.min.y, flat.max.y];
    halves.sort_by(f64::total_cmp);
    assert!(
        halves.iter().zip([3.0, 3.0, 4.0, 4.0]).all(|(a, b)| near(*a, b)),
        "{flat:?}"
    );
}

#[test]
fn a_strained_flat_goes_on_to_an_origin_beyond_its_face() {
    // Half a torus with the origin in its middle, then a sixth of one, which ends before the origin.
    let (mut part, at) = torus(PI);
    let tube = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &tube, 0);
    let (sketch, _) = surface_sketch(&mut part, vec![tube], origin, &[]).expect("the half lies flat");
    let before = origin_of(&part, sketch);
    let Feature::Revolve(revolve) = part.features()[at].clone() else {
        panic!("the revolution of the torus")
    };
    let shorter = RevolveFeature::new(
        revolve.header().name().clone(),
        revolve.profile().to_vec(),
        revolve.axis().clone(),
        RevolveExtent::OneSide(PI / 3.0),
        revolve.flip(),
        revolve.result().clone(),
    );
    part.replace(at, Feature::Revolve(shorter));
    part.regenerate(at)
        .expect("the piece lies flat about an origin beyond it");
    assert!(origin_of(&part, sketch).coincides(before, LINEAR_RESOLUTION));
    assert!(!origin_is_on_the_faces(&part, sketch));
    // The piece lies to one side of the origin: along the axis of the tube, which the flat turns to y or to x by how
    // the Surface runs, neither end of it reaches the origin.
    let flat = boundary_box(&part, sketch);
    let beside = |lo: f64, hi: f64| lo > 0.5 || hi < -0.5;
    assert!(
        beside(flat.min.x, flat.max.x) || beside(flat.min.y, flat.max.y),
        "{flat:?}"
    );
}

#[test]
fn an_origin_at_the_apex_of_a_cone_or_beyond_it_is_lost() {
    let mut part = Part::new(Arc::new(Collect::default()));
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, RADIUS));
    let region = crate::tests::region_reference(&part, profile, 0);
    let name = part.new_feature_name(Token::Extrude);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT));
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    let draft = Draft {
        angle: 0.3,
        outward: false,
    };
    let at = part.insert(Feature::Extrude(
        ExtrudeFeature::new(name, vec![region], extent, false, result).with_drafts(Some(draft), None),
    ));
    part.regenerate(at).expect("a frustum");
    let mantle = face_reference(&part, at, Token::Side);
    let state = part.state_after(at).expect("computed").clone();
    let faces = resolve_faces(std::slice::from_ref(&mantle), &state).expect("the mantle");
    let surface = state.world().face(faces[0][0]).surface();
    let (middle, apex) = (middle_of(&part, at, &mantle, 0), surface.poles()[0].at);
    let along = middle.parameters.uv.y;
    let placed = |v: f64| {
        let parameters = surface.carried(Vec2::new(0.3, v));
        SurfacePlacement::new(&state, &faces, &SurfacePlace { face: 0, parameters })
    };
    assert!(
        placed((along + apex) / 2.0).is_ok(),
        "above the frustum, short of the apex"
    );
    for v in [apex, 2.0 * apex - along] {
        let error = placed(v).expect_err("no place of the flat");
        assert!(
            matches!(error, FeatureError::Reference(0, ReferenceError::Lost)),
            "at v = {v}: {error:?}"
        );
    }
}

#[test]
fn an_origin_beyond_the_data_of_a_round_is_lost() {
    // Half a cylinder whose lid is tilted: the round along its rim, half an ellipse, has data only as far as the rim
    // goes. A place kept by the values of its parameters, from a round over another range, can lie beyond them.
    let corners = [(0.0, 0.0), (RADIUS, 0.0), (0.0, RADIUS), (-RADIUS, 0.0)];
    let (mut part, at, wall) = wall(&corners, &[&[0, 1, 2, 3], &[3, 1]]);
    let state = part.state_after(at).expect("computed");
    let is_mantle = |reference: &&Reference| {
        let Some(Located::Face(face)) = state.locate(reference.name()) else {
            panic!("a Face of the wall")
        };
        matches!(state.world().face(face).surface(), pm_geometry::Surface::Cylinder(_))
    };
    let mantle = wall.iter().find(is_mantle).expect("the cylinder").name().clone();
    let lid = face_reference(&part, at, Token::End).name().clone();
    // About an axis in the plane of the lid; the neutral axis is its normal.
    let tilt = FaceMotion {
        axis: Coordinate::X,
        angle: 0.2,
        ..FaceMotion::NEUTRAL
    };
    edit_faces(&mut part, std::slice::from_ref(&lid), 0.0, tilt).expect("the lid tilts");
    let set = crate::FilletSet {
        targets: vec![crate::tool_tests::reference(&part, &Name::edge(vec![lid, mantle]))],
        size: 0.5,
        controls: Vec::new(),
    };
    let name = part.new_feature_name(Token::Fillet);
    let at = part.insert(Feature::Fillet(crate::FilletFeature::new(name, vec![set], true)));
    part.regenerate(at).expect("the rim rounds");
    let round = face_reference(&part, at, Token::Blend);
    let middle = middle_of(&part, at, &round, 0);
    let data = middle.parameters.ranges[0].expect("the data of the round end with the rim");
    let beyond = Vec2::new(data.hi() + (data.hi() - data.lo()), middle.parameters.uv.y);
    let origin = SurfacePlace {
        parameters: pm_geometry::CarriedParameters::values(beyond),
        ..middle
    };
    let error = surface_sketch(&mut part, vec![round], origin, &[]).expect_err("no place of the round");
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::Lost)),
        "{error:?}"
    );
}

#[test]
fn a_revolve_and_a_planar_surface_refuse_a_surface_sketch() {
    let (mut part, sketch, names) = sketch_on_cylinder();
    // The disc inside the circle on the mantle, revolved about a line of Top: it has no plane to revolve in.
    let axis = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &line_edits(Vec2::new(-10.0, 10.0), Vec2::new(10.0, 10.0)),
    );
    let axis = Name::numbered(Some(part.features()[axis].name().clone()), Token::Line, 1);
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let axis = Reference::new(state, axis).expect("the line");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let regions = entry.regions_on_faces().expect("on Faces").regions();
    let disc = regions.iter().min_by_key(|r| r.bounds.len()).expect("two regions");
    let disc = Reference::new(state, disc.name.clone()).expect("the disc");
    let circle_ref = Reference::new(state, names[1][0].clone()).expect("the circle");
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![disc],
        axis,
        RevolveExtent::OneSide(TAU),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    let error = part.regenerate(at).expect_err("a profile on Faces").error;
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
    part.remove(at);
    // The circle as the boundary of a planar surface: it lies in no plane.
    let name = part.new_feature_name(Token::PlanarSurface);
    let at = part.insert(Feature::PlanarSurface(crate::PlanarSurfaceFeature::new(
        name,
        vec![circle_ref],
    )));
    let error = part.regenerate(at).expect_err("a boundary on Faces").error;
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
}

/// The half axis of the apple torus of [`an_apple_torus_has_no_smooth_cover_at_its_poles`]: its profile, a circle
/// about (3, 0) of Top through (0, ±4), meets the axis there at an angle.
const APPLE_POLE: f64 = 4.0;

#[test]
fn an_apple_torus_has_no_smooth_cover_at_its_poles() {
    // The arc of radius 5 about (3, 0) of Top from (0, −4) through (8, 0) to (0, 4), closed by its chord on the y axis
    // of Top and turned about it: the outer part of a spindle torus, whose profile meets the axis at an angle, so the
    // Surface has a tip at both poles.
    let mut part = Part::new(Arc::new(Collect::default()));
    let corners = [
        Vec2::new(3.0, 0.0),
        Vec2::new(0.0, -APPLE_POLE),
        Vec2::new(8.0, 0.0),
        Vec2::new(0.0, APPLE_POLE),
    ];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|c| SketchEdit::AddPoint {
            position: c.with_z(0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(pm_sketch::ArcEntity {
            center: created(0),
            start: created(1),
            mid: created(2),
            end: created(3),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(3),
            end: created(1),
        }),
        construction: false,
    });
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let axis = Name::numbered(Some(part.features()[profile].name().clone()), Token::Line, 1);
    let state = part.state_after(profile).expect("computed");
    let axis = Reference::new(state, axis).expect("the chord on the axis exists");
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(&part, profile, 0)],
        axis,
        RevolveExtent::OneSide(TAU),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("the apple regenerates");
    let state = part.state_after(at).expect("computed");
    let apple = state
        .world()
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Torus(_)))
        .map(|(_, f)| f.name().clone())
        .expect("a Face on a torus");
    let apple = Reference::new(state, apple).expect("the apple exists");
    let origin = middle_of(&part, at, &apple, 0);
    let poles = [-APPLE_POLE, APPLE_POLE].map(|y| BasePlane::Top.frame(false).global(Vec3::new(0.0, y, 0.0)));
    let error = surface_sketch(&mut part, vec![apple.clone()], origin, &[]).expect_err("the tips");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NoSmoothCover { face, point })
            if face == apple.name() && poles.iter().any(|p| point.coincides(*p, LINEAR_RESOLUTION))),
        "{error:?}"
    );
}

/// A body revolved by `angle` from a circle of radius 1 around (5, 0) of Top about the y axis of Top: a torus, or a
/// piece of one with two plane caps. The part and the index of the revolution.
fn torus(angle: f64) -> (Part, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let mut edits = circle(5.0, 0.0, 1.0);
    edits.extend(line_edits_after(edits.len(), Vec2::new(0.0, -2.0), Vec2::new(0.0, 2.0)));
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let sketch = part.features()[profile].name().clone();
    let state = part.state_after(profile).expect("computed");
    let axis = state
        .sketch(&sketch)
        .expect("the profile")
        .sketch
        .entities()
        .find(|(_, e)| matches!(e.geometry, EntityGeometry::Line(_)))
        .map(|(_, e)| e.name.clone())
        .expect("the axis");
    let axis = Reference::new(state, axis).expect("the axis exists");
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(&part, profile, 0)],
        axis,
        RevolveExtent::OneSide(angle),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("revolves");
    (part, at)
}

#[test]
fn a_band_of_double_curvature_lies_flat_strained_and_a_whole_torus_has_no_flat() {
    // Half a torus (R = 5, r = 1): a band around the tube, of double curvature. Its tube circles are as long as each
    // other, so it lies flat beside itself; along the axis it is narrower inside than outside by a fifth either way of
    // the middle, which the flat evens out.
    let (mut part, at) = torus(PI);
    let tube = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &tube, 0);
    let input = part.state_after(part.features().len() - 1).expect("computed").clone();
    let faces = resolve_faces(std::slice::from_ref(&tube), &input).expect("the tube");
    let placement = SurfacePlacement::new(&input, &faces, &origin).expect("a band lies flat");
    assert!(matches!(placement.flattening().turns(), Turns::Beside(_)));
    let largest = placement.flattening().largest_change().expect("strained").length;
    assert!(largest > 0.1 && largest < 0.4, "largest strain {largest}");
    surface_sketch(&mut part, vec![tube.clone()], origin, &[]).expect("a Surface Sketch on the band");
    // A whole torus is closed in itself: no boundary, no flat.
    let (mut part, at) = torus(TAU);
    let tube = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &tube, 0);
    let error = surface_sketch(&mut part, vec![tube.clone()], origin, &[]).expect_err("closed in itself");
    assert!(
        matches!(
            &error,
            FeatureError::Parameter(ParameterError::NoFlattening(faces)) if faces == &[tube.name().clone()]
        ),
        "{error:?}"
    );
}

#[test]
fn a_cone_up_to_its_apex_has_no_smooth_cover() {
    // The triangle (0, 0), (10, 0), (0, 10) on Top turned about its side on the y axis: a cone with its apex at
    // (0, 10) of Top.
    let mut part = Part::new(Arc::new(Collect::default()));
    let corners = [Vec2::ZERO, Vec2::new(10.0, 0.0), Vec2::new(0.0, 10.0)];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|c| SketchEdit::AddPoint {
            position: c.with_z(0.0),
        })
        .collect();
    for i in 0..3 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % 3),
            }),
            construction: false,
        });
    }
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let axis = Name::numbered(Some(part.features()[profile].name().clone()), Token::Line, 3);
    let state = part.state_after(profile).expect("computed");
    let axis = Reference::new(state, axis).expect("the side on the axis exists");
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(&part, profile, 0)],
        axis,
        RevolveExtent::OneSide(TAU),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("the cone regenerates");
    // The base and the mantle are both swept sides: the mantle is the one on a cone.
    let state = part.state_after(at).expect("computed");
    let cone = state
        .world()
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Cone(_)))
        .map(|(_, f)| f.name().clone())
        .expect("a Face on a cone");
    let mantle = Reference::new(state, cone).expect("the mantle exists");
    let origin = middle_of(&part, at, &mantle, 0);
    let apex = BasePlane::Top.frame(false).global(Vec3::new(0.0, 10.0, 0.0));
    let error = surface_sketch(&mut part, vec![mantle.clone()], origin, &[]).expect_err("the apex");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NoSmoothCover { face, point })
            if face == mantle.name() && point.coincides(apex, LINEAR_RESOLUTION)),
        "{error:?}"
    );
}

/// A cylinder with a Surface Sketch on its mantle holding a circle of radius 1 about (0, 0) of the flat: the part, the
/// index of the sketch and the names of the edits of the circle.
pub(crate) fn sketch_on_cylinder() -> (Part, usize, Vec<Vec<Name>>) {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &circle(0.0, 0.0, 1.0)).expect("flat");
    (part, sketch, names)
}

#[test]
fn what_needs_a_plane_or_a_frame_refuses_a_surface_sketch() {
    let (mut part, sketch, names) = sketch_on_cylinder();
    let state = part.state_after(sketch).expect("computed");
    let circle_ref = Reference::new(state, names[1][0].clone()).expect("the circle");
    let center_ref = Reference::new(state, names[0][0].clone()).expect("the center");
    // A helix on the circle: its base circle has no plane.
    let name = part.new_feature_name(Token::Helix);
    let size = HelixSize::PitchRevolutions {
        pitch: 1.0,
        revolutions: 2.0,
    };
    let helix = HelixFeature::new(name, circle_ref, size, 0.0, false, 0.0, false);
    let at = part.insert(Feature::Helix(helix));
    let error = part.regenerate(at).expect_err("no base circle").error;
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
    part.remove(at);
    // A hole at the centre: it goes along the normal of its sketch.
    let name = part.new_feature_name(Token::Hole);
    let body = crate::tests::body_reference(&part, 1);
    let hole = crate::hole_tests::through_at(name, vec![center_ref], vec![body]);
    let at = part.insert(Feature::Hole(hole));
    let error = part.regenerate(at).expect_err("no normal").error;
    assert!(
        matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)),
        "{error:?}"
    );
}

#[test]
fn a_surface_sketch_circle_extrudes_along_the_normal_at_the_sketch_origin() {
    let (mut part, sketch, names) = sketch_on_cylinder();
    // The image of the circle wraps around the cylinder and lies in no plane.
    let state = part.state_after(sketch).expect("computed");
    let circle_ref = Reference::new(state, names[1][0].clone()).expect("the circle");
    let name = part.new_feature_name(Token::Extrude);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(1.0));
    let extrude = ExtrudeFeature::new(name, vec![circle_ref], extent, false, ProfileResult::Surface);
    let at = part.insert(Feature::Extrude(extrude));
    part.regenerate(at).expect("a sheet through the lifted circle");
    let state = part.state_after(at).expect("computed");
    let normal = state
        .sketch(part.features()[sketch].name())
        .expect("the sketch")
        .faces()
        .expect("on Faces")
        .frame()
        .z();
    let sheet = state.world().body(*state.bodies().last().expect("the new sheet"));
    assert_eq!(sheet.kind(), pm_topology::BodyKind::Sheet);
    assert_eq!(sheet.faces().count(), 1);
    let face = sheet.faces().next().expect("the extruded circle");
    let pm_geometry::Surface::Extrusion(surface) = face.surface() else {
        panic!("the spatial Curve sweeps an extrusion");
    };
    assert!(surface.direction().coincides(normal, pm_numerics::ANGULAR_RESOLUTION));
}

#[test]
fn copying_a_feature_that_needs_a_surface_sketch_is_refused() {
    let (mut part, sketch, names) = sketch_on_cylinder();
    // A boss beside the cylinder up to the height of the centre of the circle, which lies on the mantle: it builds,
    // and a copy of it, which would need the sketch on the images of the Faces, is refused.
    let boss = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(10.0, 0.0, 1.0));
    let state = part.state_after(boss).expect("computed");
    let centre = Reference::new(state, names[0][0].clone()).expect("the centre");
    let extent = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(centre)));
    let boss = extrude_with(&mut part, boss, extent, false).expect("up to the centre");
    let bodies = part
        .state_after(boss)
        .expect("computed")
        .world()
        .bodies()
        .iter()
        .count();
    assert_eq!(bodies, 2, "the cylinder and the boss");
    let seed = Seed::Features(vec![part.features()[boss].name().clone()]);
    let surface = part.features()[sketch].name().clone();
    let refused = |result: Result<usize, FeatureError>| {
        assert!(
            matches!(
                &result,
                Err(FeatureError::Parameter(ParameterError::SketchOnFaces { sketch })) if *sketch == surface
            ),
            "{result:?}"
        );
    };
    refused(pattern(&mut part, along_x(5.0, 2), seed.clone()));
    part.remove(part.features().len() - 1);
    refused(mirror(&mut part, seed));
}

#[test]
fn the_boundary_follows_the_faces_and_its_points_stay_where_they_are_named() {
    let (mut part, sketch, _) = sketch_on_cylinder();
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let before = entry.faces().expect("on Faces").boundary().clone();
    // A taller cylinder: the rings move apart, the names of the boundary stay.
    let extrusion = 1;
    let taller = crate::ExtrudeFeature::new(
        part.features()[extrusion].name().clone(),
        vec![crate::tests::region_reference(&part, 0, 0)],
        ExtrudeExtent::OneSide(EndCondition::Blind(2.0 * HEIGHT)),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    );
    part.replace(extrusion, Feature::Extrude(taller));
    part.regenerate(extrusion).expect("regenerates");
    let state = part.state_after(sketch).expect("computed");
    let after = state
        .sketch(part.features()[sketch].name())
        .expect("the sketch")
        .faces()
        .expect("on Faces")
        .boundary()
        .clone();
    let keys = |d: &pm_sketch::Derived| d.entities.iter().map(|e| e.key.clone()).collect::<Vec<_>>();
    assert_eq!(keys(&before), keys(&after));
    let spread = |d: &pm_sketch::Derived| {
        let ys: Vec<f64> = d.points.iter().map(|p| p.position.y).collect();
        ys.iter().copied().fold(f64::NEG_INFINITY, f64::max) - ys.iter().copied().fold(f64::INFINITY, f64::min)
    };
    assert!(near(spread(&before), HEIGHT) && near(spread(&after), 2.0 * HEIGHT));
}

#[test]
fn every_point_of_the_boundary_has_its_place_on_the_edges_of_the_faces() {
    // On walls joined by a round, on a mantle that goes around and on a strained band of a torus.
    let rounded = {
        let (mut part, at, faces) = rounded_block(2.0);
        let origin = middle_of(&part, at, &faces[0], 0);
        let (sketch, _) = surface_sketch(&mut part, faces.to_vec(), origin, &[]).expect("the walls lie flat");
        (part, sketch)
    };
    let mantle = {
        let (part, sketch, _) = sketch_on_cylinder();
        (part, sketch)
    };
    let strained = {
        let (mut part, at) = torus(PI);
        let tube = face_reference(&part, at, Token::Side);
        let origin = middle_of(&part, at, &tube, 0);
        let (sketch, _) = surface_sketch(&mut part, vec![tube], origin, &[]).expect("the half lies flat");
        (part, sketch)
    };
    for (part, sketch) in [rounded, mantle, strained] {
        let state = part.state_after(sketch).expect("computed");
        let entry = state.sketches().last().expect("the sketch");
        let edges = state.world().edges();
        let mut count = 0;
        for (_, end) in entry.sketch.points().filter(|(_, p)| p.is_taken()) {
            let at = entry.place().point_in_space(end.position);
            let at = at.unwrap_or_else(|| panic!("{} at {:?} is nowhere", end.name.to_text(), end.position));
            let is_on = |e: &pm_topology::Edge| e.curve().project(at, e.t0(), e.t1()).1 < 2.0 * LINEAR_RESOLUTION;
            assert!(edges.iter().any(|(_, e)| is_on(e)), "{} at {at:?}", end.name.to_text());
            count += 1;
        }
        assert!(count > 0, "the boundary has points");
    }
}

#[test]
fn an_edge_that_bounds_the_flat_on_both_sides_is_a_curve_of_the_boundary_on_each() {
    // The teardrop's wall goes around, torn at its sharp corner: that Edge bounds the flat at both its ends, a curve
    // of the boundary at each, ranked; every other Edge of the boundary (the rims) once.
    let (mut part, at, wall) = teardrop();
    let origin = middle_of(&part, at, &wall[0], 0);
    let (sketch, _) = surface_sketch(&mut part, wall, origin, &[]).expect("lies flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let boundary = entry.faces().expect("on Faces").boundary();
    let keys: Vec<String> = boundary.entities.iter().map(|e| format!("{:?}", e.key)).collect();
    assert_eq!(keys.len(), 8, "two rims per Face and the corner twice: {keys:#?}");
    let ranked: Vec<&pm_sketch::DerivedEntity> = boundary
        .entities
        .iter()
        .filter(|e| e.key.rank != pm_naming::NO_RANK)
        .collect();
    assert_eq!(ranked.len(), 2, "{keys:#?}");
    assert_eq!(ranked[0].key.sources, ranked[1].key.sources, "the same Edge");
    assert_ne!(ranked[0].key.rank, ranked[1].key.rank);
    // Both lie in the sketch, at the two ends of the flat, as long as the wall is high.
    let sketch = &entry.sketch;
    let derived: Vec<_> = sketch
        .entities()
        .filter(|(_, e)| e.is_taken() && e.name.to_text().contains("Rank"))
        .map(|(id, _)| sketch.entity_curve(id).expect("a curve").expect("a curve"))
        .collect();
    assert_eq!(derived.len(), 2);
    for curve in &derived {
        assert!(near(length(&curve.curve, curve.t0, curve.t1), HEIGHT));
    }
    let apart = derived[0].middle().dist(derived[1].middle());
    let around = 1.5 * PI * RADIUS + 2.0 * RADIUS;
    assert!(near(apart, around), "{apart} against {around}");
}

/// The point named `name` of `sketch`.
fn point_named(sketch: &Sketch, name: &Name) -> pm_sketch::SketchPointId {
    match sketch.object(name) {
        Ok(pm_sketch::SketchObject::Point(id)) => id,
        found => panic!("{name:?} is no point: {found:?}"),
    }
}

/// The positions in space of the points `points` (by name) of the Surface Sketch at `sketch` in `part`.
fn points_in_space(part: &Part, sketch: usize, points: &[Name]) -> Vec<Vec3> {
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    points
        .iter()
        .map(|name| {
            let position = entry.sketch.point(point_named(&entry.sketch, name)).position;
            entry.place().point_in_space(position).expect("on the Faces")
        })
        .collect()
}

#[test]
fn a_wider_cylinder_keeps_the_angle_the_height_and_the_turn_of_every_point() {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    // A point on the main turn, and one a turn on.
    let turn = TAU * RADIUS;
    let edits = line_edits(Vec2::new(1.0, 0.5), Vec2::new(turn + 2.0, -0.5));
    let (sketch, names) = surface_sketch(&mut part, vec![mantle], origin, &edits).expect("the mantle lies flat");
    let points = [names[0][0].clone(), names[1][0].clone()];
    let before = points_in_space(&part, sketch, &points);
    // The circle of the cylinder with the radius 5.
    let wider = 5.0;
    let name = part.features()[0].name().clone();
    let (circle_sketch, _) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&circle(0.0, 0.0, wider))
        .expect("a circle");
    part.replace(
        0,
        Feature::Sketch(SketchFeature::new(
            name,
            PlaneChoice::Base(BasePlane::Top),
            false,
            circle_sketch,
        )),
    );
    part.regenerate(0).expect("regenerates");
    let after = points_in_space(&part, sketch, &points);
    let n = BasePlane::Top.frame(false).z();
    for (p, q) in before.iter().zip(&after) {
        assert!(near(from_axis(*q), wider), "{q:?} on the wider mantle");
        assert!(near(p.dot(n), q.dot(n)), "the height of {p:?} kept: {q:?}");
        let (a, b) = (*p - n * p.dot(n), *q - n * q.dot(n));
        assert!(near(
            a.normalized()
                .expect("off the axis")
                .dot(b.normalized().expect("off the axis")),
            1.0
        ));
    }
    // In the flat: x scales with the radius, the turn stays.
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let x = |name: &Name| entry.sketch.point(point_named(&entry.sketch, name)).position.x;
    assert!(near(x(&points[0]), wider / RADIUS));
    assert!(near(x(&points[1]), TAU * wider + 2.0 * wider / RADIUS));
}

#[test]
fn a_point_on_a_round_keeps_its_place_across_the_round_when_the_radius_changes() {
    let (mut part, at, faces) = rounded_block(1.0);
    let round = faces[1].clone();
    let origin = middle_of(&part, at, &round, 0);
    // Within the round of radius 1 along and across it, whichever way the flat lays it.
    let edits = line_edits(Vec2::new(0.3, 0.4), Vec2::new(-0.5, -0.6));
    let (sketch, names) = surface_sketch(&mut part, vec![round], origin, &edits).expect("the round lies flat");
    let points = [names[0][0].clone(), names[1][0].clone()];
    let before = points_in_space(&part, sketch, &points);
    let Feature::Fillet(fillet) = &part.features()[at] else {
        panic!("the fillet")
    };
    let wider = 2.0;
    let fillet = fillet.with_size(wider);
    part.replace(at, Feature::Fillet(fillet));
    part.regenerate(at).expect("regenerates");
    let after = points_in_space(&part, sketch, &points);
    // The planes of the lid and the side; the round runs along their meeting.
    let state = part.state_after(at).expect("computed");
    let plane = |reference: &Reference| {
        let Some(Located::Face(face)) = state.locate(reference.name()) else {
            panic!("a Face")
        };
        let pm_geometry::Surface::Plane(plane) = state.world().face(face).surface() else {
            panic!("a planar Face")
        };
        (plane.frame().origin(), plane.frame().z())
    };
    let (lid, side) = (plane(&faces[0]), plane(&faces[2]));
    let along = lid.1.cross(side.1).normalized().expect("the planes meet");
    // The angle about the axis of the round, from the lid towards the side, as a share of the quarter turn.
    let across = |p: Vec3, r: f64| {
        let (to_lid, to_side) = ((lid.0 - p).dot(lid.1).abs(), (side.0 - p).dot(side.1).abs());
        let (c, s) = (1.0 - to_lid / r, 1.0 - to_side / r);
        pm_numerics::atan2(s, c) / (PI / 2.0)
    };
    for (p, q) in before.iter().zip(&after) {
        assert!(
            near(across(*p, 1.0), across(*q, wider)),
            "{p:?} and {q:?} across the round"
        );
        assert!(near(p.dot(along), q.dot(along)), "{p:?} and {q:?} along the round");
    }
}

#[test]
fn a_point_on_the_wall_of_a_hole_keeps_its_angle_and_its_height_when_the_hole_widens() {
    // The wall of a pocket faces into its axis: its Surface is the cylinder of the circle, the Face reversed on it
    // (facing inward), and its flat is the mirror image of that of the mantle of a boss.
    let mut block = crate::tests::block();
    let top = face_reference(&block.part, 1, Token::End);
    let pocket_sketch = sketch_on(&mut block.part, PlaneChoice::On(top.clone()), &circle(5.0, 5.0, 2.0));
    let scope = vec![crate::tests::body_reference(&block.part, 1)];
    let blind = ExtrudeExtent::OneSide(EndCondition::Blind(2.0));
    let at = crate::tests::extrude_into(
        &mut block.part,
        pocket_sketch,
        &[0],
        blind,
        true,
        ToolOperation::Remove(scope),
    )
    .expect("the pocket is cut");
    let mut part = block.part;
    let wall = {
        let state = part.state_after(at).expect("computed");
        let (_, face) = state
            .world()
            .faces()
            .iter()
            .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
            .expect("the wall of the pocket");
        Reference::new(state, face.name().clone()).expect("the wall exists")
    };
    let origin = middle_of(&part, at, &wall, 0);
    let edits = line_edits(Vec2::new(0.5, 0.3), Vec2::new(-1.0, -0.4));
    let (sketch, names) = surface_sketch(&mut part, vec![wall.clone()], origin, &edits).expect("the wall lies flat");
    let points = [names[0][0].clone(), names[1][0].clone()];
    // The cylinder of the wall: its axis, and the angle and the height of a point about it.
    let axis = |part: &Part| {
        let state = part.state_after(at).expect("computed");
        let Some(Located::Face(face)) = state.locate(wall.name()) else {
            panic!("the wall")
        };
        let face = state.world().face(face);
        assert_eq!(
            face.facing(),
            pm_topology::Facing::Inward,
            "the wall faces into the hole"
        );
        let pm_geometry::Surface::Cylinder(cylinder) = face.surface() else {
            panic!("a cylindrical wall")
        };
        *cylinder.frame()
    };
    let about = |frame: &pm_geometry::Frame, p: Vec3| {
        let local = p - frame.origin();
        let (x, y, z) = (local.dot(frame.x()), local.dot(frame.y()), local.dot(frame.z()));
        (pm_numerics::atan2(y, x), z, Vec2::new(x, y).length())
    };
    let before_frame = axis(&part);
    let before = points_in_space(&part, sketch, &points);
    // The pocket widens to the radius 3.
    let name = part.features()[pocket_sketch].name().clone();
    let (wider, _) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&circle(5.0, 5.0, 3.0))
        .expect("a circle");
    part.replace(
        pocket_sketch,
        Feature::Sketch(SketchFeature::new(name, PlaneChoice::On(top), false, wider)),
    );
    part.regenerate(pocket_sketch).expect("regenerates");
    let after_frame = axis(&part);
    let after = points_in_space(&part, sketch, &points);
    for (p, q) in before.iter().zip(&after) {
        let ((a, h, r), (b, k, s)) = (about(&before_frame, *p), about(&after_frame, *q));
        assert!(near(r, 2.0) && near(s, 3.0), "{p:?} at the radius {r}, {q:?} at {s}");
        assert!(
            near(a, b) && near(h, k),
            "{p:?} and {q:?} at the angles {a} and {b}, the heights {h} and {k}"
        );
    }
}

#[test]
fn the_faces_laid_flat_give_back_the_point_of_every_place_on_every_turn() {
    use pm_sketch::FacesLaidFlat;
    let (part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let input = part.state_after(at).expect("computed").clone();
    let origin = middle_of(&part, at, &mantle, 0);
    let placement = SurfacePlacement::new(&input, &resolve_faces(&[mantle], &input).expect("resolved"), &origin)
        .expect("the mantle lies flat");
    let r = placement.turns().motion().expect("the mantle goes around");
    let turn = TAU * RADIUS;
    // On the main turn, on the turns before and after it, and beyond the rings on the Surface of the mantle.
    for (p, expected) in [
        (Vec2::new(0.5, 1.0), 0),
        (Vec2::new(-2.0, -1.0), 0),
        (Vec2::new(0.5 + turn, 1.0), 1),
        (Vec2::new(0.5 - 2.0 * turn, 0.0), -2),
        (Vec2::new(1.0, HEIGHT), 0),
    ] {
        let place = placement.place_of(p).expect("a place");
        assert_eq!((place.place.face, place.turn), (0, expected), "{p:?}");
        let back = placement.point_at(&place.place).expect("a point");
        assert!(
            (r.power(place.turn).apply(back) - p).length() < 1e-9,
            "{p:?} came back at {back:?}"
        );
    }
}

/// The metric of the Faces in the flat of a placement: on a Face, the first fundamental form of its Surface pulled
/// back through Ψ (g = J⁻ᵀ·G·J⁻¹, J the derivatives of Φ, turned by the turn of the point); beyond the Faces the flat's
/// own. Its derivatives are not given: the tests measure lengths with it, not their gradients.
#[derive(Debug)]
struct MetricOfFaces(SurfacePlacement);

impl pm_geometry::PlaneMetric for MetricOfFaces {
    fn form(&self, p: Vec2) -> pm_geometry::MetricForm {
        let flattening = self.0.flattening();
        let Some(place) = flattening.place_of(p, None).filter(|place| place.on_patch) else {
            return pm_geometry::MetricForm::FLAT;
        };
        let turn = flattening
            .turns()
            .motion()
            .map_or(pm_numerics::Motion2::IDENTITY, |r| r.power(place.turn));
        let [ju, jv] = flattening.jacobian(place.patch, place.uv).map(|j| turn.apply_vector(j));
        let s = flattening.patches()[place.patch]
            .surface
            .derivatives(place.uv.x, place.uv.y, 1);
        let (su, sv) = (s.at(1, 0), s.at(0, 1));
        // J⁻¹ by its rows: the steps in (u, v) per step in x and in y.
        let det = ju.x * jv.y - jv.x * ju.y;
        let (du, dv) = (
            Vec2::new(jv.y, -jv.x) * (1.0 / det),
            Vec2::new(-ju.y, ju.x) * (1.0 / det),
        );
        // The step in space per step in x and in y.
        let (sx, sy) = (su * du.x + sv * dv.x, su * du.y + sv * dv.y);
        pm_geometry::MetricForm {
            value: pm_geometry::SymmetricForm2 {
                xx: sx.dot(sx),
                xy: sx.dot(sy),
                yy: sy.dot(sy),
            },
            by_x: pm_geometry::SymmetricForm2::ZERO,
            by_y: pm_geometry::SymmetricForm2::ZERO,
        }
    }
}

#[test]
fn on_developable_faces_the_lengths_in_the_metric_of_the_faces_are_the_lengths_of_the_flat() {
    use pm_geometry::MetricLength;
    let target = LINEAR_RESOLUTION / 100.0;
    // The general integral in the metric of the Faces against the planar formulas: segments and arcs on the mantle of
    // a cylinder (also across the end of the main turn), and on a lid, its round and a side.
    let (part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let input = part.state_after(at).expect("computed").clone();
    let origin = middle_of(&part, at, &mantle, 0);
    let on_cylinder = SurfacePlacement::new(&input, &resolve_faces(&[mantle], &input).expect("resolved"), &origin)
        .expect("the mantle lies flat");
    let (part, at, faces) = rounded_block(1.0);
    let input = part.state_after(at).expect("computed").clone();
    let origin = middle_of(&part, at, &faces[0], 0);
    let on_block = SurfacePlacement::new(&input, &resolve_faces(&faces, &input).expect("resolved"), &origin)
        .expect("the three Faces lie flat");
    let side = on_block
        .flattening()
        .point(2, middle_of(&part, at, &faces[2], 2).parameters.uv);
    let turn = TAU * RADIUS;
    for (placement, segments) in [
        (
            on_cylinder,
            vec![
                (Vec2::new(-1.0, -1.5), Vec2::new(2.0, 1.0)),
                (Vec2::new(turn / 2.0 - 1.0, 0.0), Vec2::new(turn / 2.0 + 1.0, 0.5)),
            ],
        ),
        (on_block, vec![(Vec2::ZERO, side), (Vec2::new(0.5, -1.0), side * 0.8)]),
    ] {
        let metric = MetricOfFaces(placement);
        for (a, b) in segments {
            let measured = metric.length_of_segment(a, b, target).expect("converges");
            assert!(near(measured.length, (b - a).length()), "{a:?} to {b:?}: {measured:?}");
            // The arc over the segment as its chord, bulging by a third of its half.
            let (middle, half) = ((a + b) * 0.5, (b - a) * 0.5);
            let across = Vec2::new(-half.y, half.x);
            let radius = (half.length() * half.length() + across.length() * across.length() / 9.0)
                / (2.0 * across.length() / 3.0);
            let center = middle + across * ((across.length() / 3.0 - radius) / across.length());
            let (from, to) = (a - center, b - center);
            let start = pm_numerics::atan2(from.y, from.x);
            let sweep = {
                let s = pm_numerics::atan2(to.y, to.x) - start;
                if s < -PI {
                    s + TAU
                } else if s > PI {
                    s - TAU
                } else {
                    s
                }
            };
            let arc = |t: f64| {
                let theta = start + t * sweep;
                let (c, s) = (pm_numerics::cos(theta), pm_numerics::sin(theta));
                pm_geometry::CurveJet::<0> {
                    point: center + Vec2::new(c, s) * radius,
                    tangent: Vec2::new(-s, c) * (radius * sweep),
                    point_by: [],
                    tangent_by: [],
                }
            };
            let measured = metric.length_of_curve(arc, 0.0, 1.0, target).expect("converges");
            assert!(
                near(measured.length, radius * sweep.abs()),
                "the arc over {a:?} to {b:?}: {measured:?}"
            );
        }
    }
}

/// The chord and the angle of the meshes of the tests of the Faces laid flat.
pub(crate) const LAID_QUALITY: (f64, f64) = (0.01, 0.2);

/// The Faces of `placement` laid flat, from the meshes of `state`.
fn laid_on(placement: &SurfacePlacement, state: &crate::State) -> crate::LaidFaces {
    placement.laid_faces(state, pm_analysis::MeshQuality::new(LAID_QUALITY.0, LAID_QUALITY.1))
}

/// The area of the triangles of `face` in the flat, each of which turns counterclockwise seen from the side the
/// normal of the Faces faces, as the triangles of the mesh do.
fn flat_area(face: &crate::LaidFace) -> f64 {
    face.triangles
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| {
            let [a, b, c] = [0, 1, 2].map(|k| face.flat[t[k] as usize]);
            let area = (b - a).cross(c - a) / 2.0;
            assert!(area > -1e-12, "a triangle turns clockwise in the flat: {area}");
            area
        })
        .sum()
}

/// The length of a polyline of the flat.
fn polyline_length(points: &[Vec2]) -> f64 {
    points.windows(2).map(|w| (w[1] - w[0]).length()).sum()
}

#[test]
fn the_mantle_laid_into_the_flat_covers_one_turn_and_is_cut_where_the_next_begins() {
    let (part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let state = part.state_after(at).expect("computed");
    let placement = SurfacePlacement::new(state, &resolve_faces(&[mantle], state).expect("resolved"), &origin)
        .expect("the mantle lies flat");
    let laid = laid_on(&placement, state);
    assert_eq!(laid.faces.len(), 1);
    let face = &laid.faces[0];
    // The mantle unrolls exactly: the triangles of the flat hold its area once.
    let area = flat_area(face);
    assert!((area - TAU * RADIUS * HEIGHT).abs() < 1e-9, "{area}");
    // Every corner lies on the mantle within the chord of the mesh, and its point in the flat is the point of its
    // place on it; corners on the rings lie on the boundary, where the place continues the Surface.
    let surface = &placement.flattening().patches()[0].surface;
    for (k, p) in face.points.iter().enumerate() {
        assert!((from_axis(*p) - RADIUS).abs() < LAID_QUALITY.0, "{p:?}");
        let place = placement.flattening().place_of(face.flat[k], None).expect("a place");
        let on_faces = surface.eval(place.uv.x, place.uv.y);
        assert!(on_faces.coincides(*p, LAID_QUALITY.0), "{on_faces:?} against {p:?}");
        assert!(face.normals[k].dot((*p - Vec3::new(0.0, 0.0, p.z)).normalized().expect("off the axis")) > 0.99);
    }
    // The normal at the middle of every side of every laid triangle, also of the pieces cut at the window, is that of
    // the mantle there: away from the axis, between the normals of the side's ends, in the order of the sides.
    assert_eq!(face.side_normals.len(), face.triangles.len());
    for (t, corners) in face.triangles.as_chunks::<3>().0.iter().enumerate() {
        for i in 0..3 {
            let n = face.side_normals[3 * t + i];
            let ends = face.normals[corners[i] as usize] + face.normals[corners[(i + 1) % 3] as usize];
            let between = ends.normalized().expect("neighbouring normals");
            assert!(n.z.abs() < 1e-12 && (n.length() - 1.0).abs() < 1e-12, "{n:?}");
            assert!(
                n.cross(between).length() < 1e-3,
                "triangle {t}, side {i}: {n:?} against {between:?}"
            );
        }
    }
    // The main turn ends at both ends of the window, along the height of the mantle; nothing joins inside.
    assert_eq!(laid.ends.len(), 2);
    for end in &laid.ends {
        assert!(near(polyline_length(end), HEIGHT), "{}", polyline_length(end));
    }
    assert!(laid.joins.is_empty());
    // The outline, filled even-odd, holds the same area.
    let outline: f64 = face
        .outline
        .iter()
        .map(|chain| {
            chain
                .windows(2)
                .map(|w| face.flat[w[0] as usize].cross(face.flat[w[1] as usize]) / 2.0)
                .sum::<f64>()
        })
        .sum();
    assert!((outline.abs() - area).abs() < 1e-9, "{outline} against {area}");
}

#[test]
fn faces_joined_inside_the_main_turn_are_laid_beside_each_other_with_their_edges_between_them() {
    let (part, at, faces) = rounded_block(1.0);
    let origin = middle_of(&part, at, &faces[0], 0);
    let state = part.state_after(at).expect("computed");
    let placement = SurfacePlacement::new(state, &resolve_faces(&faces, state).expect("resolved"), &origin)
        .expect("the three Faces lie flat");
    let laid = laid_on(&placement, state);
    assert_eq!(laid.faces.len(), 3);
    for face in &laid.faces {
        assert!(flat_area(face) > 0.0);
    }
    // Two Edges join the round to the lid and to the side, each drawn once; the flat does not go around.
    assert_eq!(laid.joins.len(), 2, "{:?}", laid.joins.len());
    assert!(laid.ends.is_empty());
    // Each Edge lies on the outlines of both its Faces: its ends are corners of both.
    for join in &laid.joins {
        for end in [join[0], join[join.len() - 1]] {
            let holding = laid
                .faces
                .iter()
                .filter(|f| f.flat.iter().any(|c| c.coincides(end, LINEAR_RESOLUTION)))
                .count();
            assert_eq!(holding, 2, "{end:?}");
        }
    }
}

/// The point of the flat `p` laid into the plane of the sketch of `placement`.
fn in_plane(placement: &SurfacePlacement, p: Vec2) -> Vec3 {
    let frame = placement.frame();
    frame.origin() + frame.x() * p.x + frame.y() * p.y
}

/// The stages the tests look at, the ends included.
const STAGES: [f64; 5] = [0.0, 0.2, 0.5, 0.85, 1.0];

/// Checks the Faces `laid` of `placement` at stages between the Faces and the flat with the turns `turns` (see
/// [`SurfacePlacement::bent_stage`]): on the Faces at the start, in the plane of the sketch at the end, on every turn
/// at its place in the flat, and every corner on a turn where the corner of the main turn goes by R_sᵏ.
fn check_stages(placement: &SurfacePlacement, laid: &crate::LaidFaces, turns: &[i32]) {
    let start = placement.bent_stage(laid, turns, 0.0);
    let end = placement.bent_stage(laid, turns, 1.0);
    let flattening = placement.flattening();
    let up = placement.frame().z();
    for (i, face) in laid.faces.iter().enumerate() {
        for (c, &point) in face.points.iter().enumerate() {
            // On the Faces within the chord of the mesh, and in the plane of the sketch as the flat.
            assert!(
                start.faces[i].points[c].coincides(point, LAID_QUALITY.0),
                "corner {c} at the start"
            );
            assert!(
                start.faces[i].normals[c].dot(face.normals[c]) > 0.99,
                "normal {c} at the start"
            );
            assert!(
                end.faces[i].points[c].coincides(in_plane(placement, face.flat[c]), 1e-9),
                "corner {c} at the end"
            );
            assert!(end.faces[i].normals[c].coincides(up, 1e-9), "normal {c} at the end");
            for (t, &k) in turns.iter().enumerate() {
                assert!(
                    start.faces[i].on_turns[t][c].coincides(point, LAID_QUALITY.0),
                    "turn {k} at the start"
                );
                let moved = in_plane(placement, flattening.turns().power(k).apply(face.flat[c]));
                assert!(
                    end.faces[i].on_turns[t][c].coincides(moved, 1e-7),
                    "turn {k} at the end"
                );
            }
        }
        assert!(end.faces[i].side_normals.iter().all(|n| n.coincides(up, 1e-9)));
    }
    let bending = flattening.bending().expect("closed forms");
    for stage in STAGES {
        let shown = placement.bent_stage(laid, turns, stage);
        let bent = bending.at(stage);
        for (i, face) in laid.faces.iter().enumerate() {
            let shown = &shown.faces[i];
            assert_eq!(shown.points.len(), face.points.len());
            assert_eq!(shown.normals.len(), face.normals.len());
            assert_eq!(shown.side_normals.len(), face.side_normals.len());
            assert_eq!(shown.on_turns.len(), turns.len());
            for (c, &uv) in face.uvs.iter().enumerate() {
                // A corner laid on another turn is moved onto the main turn by the power of R_s.
                let point = bent.point(face.face, uv);
                match face.turns[c] {
                    0 => assert_eq!(shown.points[c], point),
                    k => {
                        let r = bent.next_turn().expect("a corner on another turn goes around").power(k);
                        assert!(
                            shown.points[c].coincides(r.apply_point(point), 1e-12),
                            "corner {c} on turn {k}"
                        );
                    }
                }
                for (t, &k) in turns.iter().enumerate() {
                    let r = bent.next_turn().expect("the flat goes around").power(k);
                    assert!(shown.on_turns[t][c].coincides(r.apply_point(shown.points[c]), 1e-12));
                }
            }
        }
    }
}

#[test]
fn the_mantle_bends_from_the_cylinder_into_the_plane_of_the_sketch_and_its_turns_beside_it() {
    let (part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let state = part.state_after(at).expect("computed");
    let placement = SurfacePlacement::new(state, &resolve_faces(&[mantle], state).expect("resolved"), &origin)
        .expect("the mantle lies flat");
    let laid = laid_on(&placement, state);
    check_stages(&placement, &laid, &[-1, 1]);
    check_stages(&placement, &laid, &[]);
}

#[test]
fn a_lid_a_round_and_a_side_bend_into_the_plane_of_the_sketch_joined() {
    let (part, at, faces) = rounded_block(1.0);
    let origin = middle_of(&part, at, &faces[0], 0);
    let state = part.state_after(at).expect("computed");
    let placement = SurfacePlacement::new(state, &resolve_faces(&faces, state).expect("resolved"), &origin)
        .expect("the three Faces lie flat");
    let laid = laid_on(&placement, state);
    check_stages(&placement, &laid, &[]);
    // Corners of two Faces at one point of the flat stay at one point at every stage.
    for stage in STAGES {
        let shown = placement.bent_stage(&laid, &[], stage);
        for (i, a) in laid.faces.iter().enumerate() {
            for (j, b) in laid.faces.iter().enumerate().skip(i + 1) {
                for (c, p) in a.flat.iter().enumerate() {
                    let Some(d) = b.flat.iter().position(|q| q.coincides(*p, LINEAR_RESOLUTION)) else {
                        continue;
                    };
                    let (x, y) = (shown.faces[i].points[c], shown.faces[j].points[d]);
                    assert!(x.coincides(y, 1e-7), "stage {stage}: {x:?} against {y:?}");
                }
            }
        }
    }
}

#[test]
fn faces_whose_development_is_computed_move_straight_into_the_flat() {
    // The mantle of an extruded ellipse: its development is computed.
    let mut part = Part::new(Arc::new(Collect::default()));
    let ellipse = vec![
        SketchEdit::AddPoint { position: Vec3::ZERO },
        SketchEdit::AddPoint {
            position: Vec3::new(3.0, 0.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(0.0, 2.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Ellipse(pm_sketch::EllipseEntity {
                center: created(0),
                major: created(1),
                minor: created(2),
            }),
            construction: false,
        },
    ];
    let at = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &ellipse);
    let at = extrude_with(
        &mut part,
        at,
        ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT)),
        false,
    )
    .expect("extrudes");
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let state = part.state_after(at).expect("computed");
    let placement = SurfacePlacement::new(state, &resolve_faces(&[mantle], state).expect("resolved"), &origin)
        .expect("the mantle lies flat");
    assert!(placement.flattening().development(0).grid().is_some());
    assert!(placement.flattening().bending().is_none());
    let laid = laid_on(&placement, state);
    let turns = [-1, 1];
    let frame = placement.frame();
    for stage in STAGES {
        let shown = placement.bent_stage(&laid, &turns, stage);
        let face = &laid.faces[0];
        for (c, &point) in face.points.iter().enumerate() {
            // From the point on the Faces straight to the point in the flat, on every turn to its place there.
            let straight = |to: Vec3| point * (1.0 - stage) + to * stage;
            assert!(shown.faces[0].points[c].coincides(straight(in_plane(&placement, face.flat[c])), 1e-12));
            for (t, &k) in turns.iter().enumerate() {
                let on_turn = in_plane(&placement, placement.flattening().turns().power(k).apply(face.flat[c]));
                assert!(shown.faces[0].on_turns[t][c].coincides(straight(on_turn), 1e-12));
            }
            // The normal turns from the Face's to the plane's.
            let normal = shown.faces[0].normals[c];
            assert!((normal.length() - 1.0).abs() < 1e-12);
            let expected = (face.normals[c] * (1.0 - stage) + frame.z() * stage)
                .normalized()
                .expect("not opposite");
            assert!(normal.coincides(expected, 1e-12));
        }
        assert_eq!(shown.faces[0].side_normals.len(), face.side_normals.len());
    }
    // At the start it lies where the laid Faces have it, exactly on their mesh.
    let start = placement.bent_stage(&laid, &turns, 0.0);
    assert_eq!(start.faces[0].points, laid.faces[0].points);
    for (n, m) in start.faces[0].normals.iter().zip(&laid.faces[0].normals) {
        assert!(n.coincides(*m, 1e-15), "{n:?} against {m:?}");
    }
}

#[test]
#[should_panic(expected = "has no turns")]
fn faces_that_do_not_go_around_have_no_turns_to_bend_onto() {
    let (part, at, faces) = rounded_block(1.0);
    let origin = middle_of(&part, at, &faces[0], 0);
    let state = part.state_after(at).expect("computed");
    let placement = SurfacePlacement::new(state, &resolve_faces(&faces, state).expect("resolved"), &origin)
        .expect("the three Faces lie flat");
    placement.bent_stage(&laid_on(&placement, state), &[1], 0.5);
}

/// Whether the piece `piece` of an image is the Curve `curve` over [t0, t1], in its direction or against it: the same
/// Curve (reversed where it runs against), its range within the parameter resolution.
pub(crate) fn is_curve_over(piece: &(Curve, f64, f64), curve: &Curve, (t0, t1): (f64, f64)) -> bool {
    let (image, a, b) = piece;
    let same = |p: f64, q: f64| pm_numerics::same_parameter(p, q);
    (*image == *curve && same(*a, t0) && same(*b, t1)) || (*image == curve.reversed() && same(*a, -t1) && same(*b, -t0))
}

#[test]
fn a_rim_whose_curve_on_the_cylinder_is_a_sinusoid_comes_into_the_flat_as_its_fit_and_keeps_itself_as_its_image() {
    // A cylinder about z ended by the slanted side of a wedge, the plane x + z = 10: its upper rim is an ellipse, a
    // sinusoid on the cylinder, and so a sinusoid in the flat, which no kind of curve of a sketch holds.
    let mut part = Part::new(Arc::new(Collect::default()));
    let slanted = crate::extrude_up_to_tests::wedge(&mut part);
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(3.0, 6.0, 1.5));
    let up = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Face(PlaneChoice::On(slanted))));
    let at = crate::tests::extrude_into(&mut part, sketch, &[0], up, false, ToolOperation::NewBody).expect("extrudes");
    let state = part.state_after(at).expect("computed");
    let (mantle, rim) = state
        .world()
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)))
        .map(|(id, f)| {
            let rim = state
                .world()
                .face(id)
                .lanes()
                .find(|lane| matches!(lane.pcurve(), pm_geometry::PCurve::Sinusoid2(_)))
                .map(|lane| lane.edge().id())
                .expect("the slanted rim is a sinusoid on the cylinder");
            (f.name().clone(), rim)
        })
        .expect("the mantle");
    let mantle = Reference::new(state, mantle).expect("the mantle exists");
    let origin = middle_of(&part, at, &mantle, 0);
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &[]).expect("lies flat");
    // The rim is a fixed curve of the boundary, fitted, that keeps the rim: its image is the ellipse of the rim, the
    // image of its curve in the flat, the general case, runs along the rim within the fit.
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let placement = entry.faces().expect("on Faces");
    let edge = state.world().edge(rim);
    let fixed: Vec<_> = entry
        .sketch
        .entities()
        .filter(|(_, e)| matches!(e.geometry, EntityGeometry::FixedCurve(_)))
        .collect();
    assert_eq!(fixed.len(), 1, "the rim comes in as one fixed curve");
    let (e, entity) = fixed[0];
    let curve = entry.sketch.entity_curve(e).expect("a curve").expect("not degenerate");
    let kept = entity.geometry.curve_on_faces().expect("the rim keeps its Edge");
    let image = entry
        .place()
        .curve_in_space(&curve.curve, Some(kept), curve.t0, curve.t1)
        .expect("an image");
    assert_eq!(image.len(), 1);
    assert!(matches!(image[0].0, Curve::Ellipse(_)));
    assert!(
        is_curve_over(&image[0], edge.curve(), (edge.t0(), edge.t1())),
        "{image:?}"
    );
    let general = placement
        .curve_image(&curve.curve, None, curve.t0, curve.t1)
        .expect("an image");
    for piece in &general {
        for k in 0..=8 {
            let p = piece.curve.eval(piece.t0 + (piece.t1 - piece.t0) * f64::from(k) / 8.0);
            let (r0, r1) = (edge.t0(), edge.t1());
            let start = (0..32)
                .map(|j| r0 + (r1 - r0) * f64::from(j) / 32.0)
                .min_by(|a, b| edge.curve().eval(*a).dist(p).total_cmp(&edge.curve().eval(*b).dist(p)))
                .expect("samples");
            let foot = edge.curve().foot_near(p, r0, r1, start);
            assert!(p.dist(foot.at) < CARRIED, "{p:?} off the rim by {}", p.dist(foot.at));
        }
    }
    // Where the Curve kept does not lie under the curve on these Faces, the curve is one of the flat like any other: a
    // Face of another name, and a Curve whose middle lies elsewhere in the flat.
    let elsewhere = [
        pm_sketch::CurveOnFaces {
            face: Name::numbered(None, Token::Face, 1),
            ..kept.clone()
        },
        pm_sketch::CurveOnFaces {
            pcurve_map: (
                kept.pcurve_map.0,
                kept.pcurve_map.1 + kept.pcurve_map.0 * (curve.t1 - curve.t0) / 4.0,
            ),
            ..kept.clone()
        },
    ];
    for other in &elsewhere {
        let flat = placement
            .curve_image(&curve.curve, Some(other), curve.t0, curve.t1)
            .expect("an image");
        assert_eq!(flat, general);
    }
    assert_eq!(entry.regions_on_faces().expect("on Faces").regions().len(), 1);
}

/// The radius of the dome of [`dome`].
pub(crate) const DOME_RADIUS: f64 = 10.0;

/// A dome: a quarter disc of radius [`DOME_RADIUS`] on Top revolved about its side on the y axis, a hemisphere whose
/// pole lies on the axis: the part, the index of the revolve and the Face on the sphere.
pub(crate) fn dome() -> (Part, usize, Reference) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let corners = [
        Vec2::ZERO,
        Vec2::new(DOME_RADIUS, 0.0),
        Vec2::new(
            DOME_RADIUS * std::f64::consts::FRAC_1_SQRT_2,
            DOME_RADIUS * std::f64::consts::FRAC_1_SQRT_2,
        ),
        Vec2::new(0.0, DOME_RADIUS),
    ];
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|c| SketchEdit::AddPoint {
            position: c.with_z(0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0),
            end: created(1),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(pm_sketch::ArcEntity {
            center: created(0),
            start: created(1),
            mid: created(2),
            end: created(3),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(3),
            end: created(0),
        }),
        construction: false,
    });
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    revolved_ball(part, profile)
}

/// The place of the pole of the dome of [`dome`] on its Face `dome` after `at`, the first Face of a sketch, with
/// u = 0.3 on the pole line, and those parameters.
pub(crate) fn pole_of_dome(part: &Part, at: usize, dome: &Reference) -> (SurfacePlace, Vec2) {
    let state = part.state_after(at).expect("computed");
    let Some(Located::Face(id)) = state.locate(dome.name()) else {
        panic!("the dome")
    };
    let face = state.world().face(id);
    let pole_uv = face
        .surface()
        .poles()
        .into_iter()
        .map(|pole| Vec2::new(0.3, pole.at))
        .min_by(|a, b| {
            let middle = face.uv_box().center().y;
            (a.y - middle).abs().total_cmp(&(b.y - middle).abs())
        })
        .expect("the sphere has poles; the dome reaches the nearer");
    let place = SurfacePlace {
        face: 0,
        parameters: face.surface().carried(pole_uv),
    };
    (place, pole_uv)
}

/// Revolves the region of the sketch at `profile`, bounded by an arc about the origin of Top and by its second line
/// on the y axis, once about that line: the part, the index of the revolve and the Face on the sphere.
fn revolved_ball(mut part: Part, profile: usize) -> (Part, usize, Reference) {
    let at = revolve_about_line_2(&mut part, profile, TAU);
    let state = part.state_after(at).expect("computed");
    let ball = state
        .world()
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Sphere(_)))
        .map(|(_, f)| f.name().clone())
        .expect("a Face on a sphere");
    let ball = Reference::new(state, ball).expect("the Face exists");
    (part, at, ball)
}

/// Inserts a Revolve of the region of the profile at `profile` in `part` by `angle` about its Line 2, a new solid, and
/// regenerates it: its index.
fn revolve_about_line_2(part: &mut Part, profile: usize, angle: f64) -> usize {
    let axis = Name::numbered(Some(part.features()[profile].name().clone()), Token::Line, 2);
    let state = part.state_after(profile).expect("computed");
    let axis = Reference::new(state, axis).expect("the side on the axis exists");
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(part, profile, 0)],
        axis,
        RevolveExtent::OneSide(angle),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(at).expect("the revolve regenerates");
    at
}

/// A ball of radius [`DOME_RADIUS`] cut flat at the angle `cap` from its pole, beyond its equator: the piece of a
/// disc on Top between the y axis, the arc from the pole to that angle and the line from there back to the axis,
/// revolved about the axis. The part, the index of the revolve and the Face on the sphere, a cap of that angle.
///
/// # Preconditions
/// `cap` lies between a quarter and half a revolution.
fn ball(cap: f64) -> (Part, usize, Reference) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let on_circle = |angle: f64| {
        let (sin, cos) = pm_numerics::sin_cos(angle);
        Vec2::new(sin, cos) * DOME_RADIUS
    };
    // The centre, the foot of the cut on the axis, the end of the arc, its middle and the pole.
    let (rim, pole) = (on_circle(cap), on_circle(0.0));
    let points = [Vec2::ZERO, Vec2::new(0.0, rim.y), rim, on_circle(cap / 2.0), pole];
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|p| SketchEdit::AddPoint {
            position: p.with_z(0.0),
        })
        .collect();
    let line = |start: usize, end: usize| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(start),
            end: created(end),
        }),
        construction: false,
    };
    edits.push(line(1, 2));
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(pm_sketch::ArcEntity {
            center: created(0),
            start: created(2),
            mid: created(3),
            end: created(4),
        }),
        construction: false,
    });
    edits.push(line(4, 1));
    let profile = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    revolved_ball(part, profile)
}

#[test]
fn a_ball_cut_beyond_its_equator_lies_flat_strained_and_one_cut_far_beyond_it_folds() {
    // The sphere of a ball cut 115 degrees from its pole lies flat, strained by more than half. Cut 137 degrees from
    // it, turning over toward its rim strains it less than lying flat: the least strain folds it, and the sketch is
    // refused, naming the Face.
    let (mut part, at, sphere) = ball(2.0);
    let origin = middle_of(&part, at, &sphere, 0);
    let (sketch, _) = surface_sketch(&mut part, vec![sphere], origin, &[]).expect("the cap lies flat");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let strained = entry
        .faces()
        .expect("on Faces")
        .flattening()
        .largest_change()
        .expect("a strained Face");
    assert!(strained.length > 0.5 && strained.length < 0.6, "{strained:?}");

    let (mut part, at, sphere) = ball(2.4);
    let origin = middle_of(&part, at, &sphere, 0);
    let error = surface_sketch(&mut part, vec![sphere.clone()], origin, &[]).expect_err("it folds");
    assert!(
        matches!(
            &error,
            FeatureError::Parameter(ParameterError::FlatteningFolds(faces)) if faces == &[sphere.name().clone()]
        ),
        "{error:?}"
    );
}

#[test]
fn a_dome_lies_flat_over_its_pole_and_a_line_through_its_pole_halves_it() {
    // With its origin in the middle of the Face the dome lies flat, closed at its pole.
    let (mut part, at, dome) = dome();
    let origin = middle_of(&part, at, &dome, 0);
    surface_sketch(&mut part, vec![dome.clone()], origin, &[]).expect("the dome lies flat");

    // With its origin at the pole: the sketch's origin is the pole, and its x axis the limit of S_u along the u of
    // the origin from the side of the Face, in space as in the flat.
    let (mut part, at, dome) = self::dome();
    let input = part.state_after(at).expect("computed").clone();
    let Some(Located::Face(id)) = input.locate(dome.name()) else {
        panic!("the dome")
    };
    let face = input.world().face(id);
    let (pole, pole_uv) = pole_of_dome(&part, at, &dome);
    let placement = SurfacePlacement::new(
        &input,
        &resolve_faces(std::slice::from_ref(&dome), &input).expect("resolved"),
        &pole,
    )
    .expect("the dome lies flat from its pole");
    let top = Vec3::new(0.0, DOME_RADIUS, 0.0);
    let frame = placement.frame();
    assert!(frame.origin().coincides(top, LINEAR_RESOLUTION), "{:?}", frame.origin());
    let x = face
        .surface()
        .u_direction(pole_uv, face.uv_box().center(), LINEAR_RESOLUTION)
        .expect("a limit at the pole");
    assert!(frame.x().coincides(x, 1e-12), "{:?} against {x:?}", frame.x());
    // A short step along x in the flat goes along x on the dome: the chord turns from the tangent by half the step
    // over the radius, and the map by as much again; and the solved map is accurate to a share of its size, which its
    // directions miss by about as much.
    let step = 1e-3;
    let (along, _) = placement.point(Vec2::new(step, 0.0)).expect("on the dome");
    let direction = (along - top).normalized().expect("a step");
    assert!(
        direction.angle(frame.x()) < step / DOME_RADIUS + STRAIN_ACCURACY_SHARE,
        "{direction:?} against {:?}",
        frame.x()
    );

    // A line through the pole from rim to rim cuts the dome into two regions.
    let (sketch, _) = surface_sketch(
        &mut part,
        vec![dome],
        pole,
        &line_edits(Vec2::new(-2.0 * DOME_RADIUS, 0.0), Vec2::new(2.0 * DOME_RADIUS, 0.0)),
    )
    .expect("the line lies on the dome");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    assert_eq!(entry.regions_on_faces().map(|r| r.regions().len()), Some(2));
}

#[test]
fn a_dimensioned_segment_with_its_ends_on_the_rim_of_a_strained_face_holds_its_length_on_the_face() {
    // The dome lies flat strained. A segment whose ends are held on its rim, the boundary of the Face, with its length
    // dimensioned: the solve converges with the ends on the boundary, where the metric of the sketch passes from the
    // Face's own into the flat's continuously, and the image of the segment on the dome is as long as the dimension
    // says, while the segment in the flat is not.
    const LENGTH: f64 = 20.0;
    let (mut part, at, dome) = dome();
    let origin = middle_of(&part, at, &dome, 0);
    let input = part.state_after(at).expect("computed").clone();
    let faces = resolve_faces(std::slice::from_ref(&dome), &input).expect("resolved");
    let placement = Arc::new(SurfacePlacement::new(&input, &faces, &origin).expect("the dome lies flat"));
    assert!(
        placement.flattening().largest_change().is_some(),
        "the dome is strained"
    );
    let name = part.new_feature_name(Token::Sketch);
    let fresh = Sketch::new_on_faces(name.clone(), placement.frame(), placement.clone(), placement.boundary())
        .expect("the boundary");
    let (rim_id, rim) = fresh.entities().next().expect("the rim, the one curve of the boundary");
    let curve = fresh.entity_curve(rim_id).expect("known").expect("a curve");
    let at_fraction = |s: f64| curve.curve.eval(curve.t0 + (curve.t1 - curve.t0) * s);
    let on_rim = |position: Vec3, edit: usize| {
        [
            SketchEdit::AddPoint { position },
            SketchEdit::AddConstraint {
                constraint: pm_sketch::Constraint::Geometric(pm_sketch::GeometricConstraint::PointOnCurve {
                    point: created(edit),
                    curve: pm_sketch::SketchRef::Name(rim.name.clone()),
                }),
            },
        ]
    };
    let mut edits: Vec<SketchEdit> = on_rim(at_fraction(0.1), 0)
        .into_iter()
        .chain(on_rim(at_fraction(0.45), 2))
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(0),
            end: created(2),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddConstraint {
        constraint: pm_sketch::Constraint::Value(pm_sketch::ValueConstraint::PointPointDistance {
            a: created(0),
            b: created(2),
            value: LENGTH,
        }),
    });
    let (edited, names) = fresh.edit(&edits).expect("the edits apply");
    let feature = SketchFeature::placed(
        name,
        SketchPlacement::Faces {
            faces: vec![dome],
            origin,
        },
        edited,
    );
    let sketch = part.insert(Feature::Sketch(feature));
    part.regenerate(sketch).expect("the dimensioned segment solves");
    let state = part.state_after(sketch).expect("computed");
    let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
    let solved = &entry.sketch;
    let position = |name: &Name| solved.point(point_named(solved, name)).position;
    let (a, b) = (position(&names[0][0]), position(&names[2][0]));
    // In the flat the segment is not as long as the dimension: the flat strains the dome.
    assert!(((b - a).length() - LENGTH).abs() > 1e-3, "{}", (b - a).length());
    // On the dome it is, and its ends lie on the rim, the circle y = 0 of radius 10.
    let line = Curve::Line(Line::new(a, (b - a).normalized().expect("a direction")));
    let pieces = entry
        .place()
        .curve_in_space(&line, None, 0.0, (b - a).length())
        .expect("the image");
    let on_face: f64 = pieces.iter().map(|(c, t0, t1)| length(c, *t0, *t1)).sum();
    assert!((on_face - LENGTH).abs() < 1e-4, "{on_face}");
    for end in [
        pieces[0].0.eval(pieces[0].1),
        pieces[pieces.len() - 1].0.eval(pieces[pieces.len() - 1].2),
    ] {
        assert!(
            end.y.abs() < 1e-5 && (end.length() - DOME_RADIUS).abs() < 1e-5,
            "{end:?}"
        );
    }
}

#[test]
fn a_lid_with_the_round_of_its_rim_is_refused_naming_each_join_of_the_round_with_a_developable_face() {
    // The cylinder with the Edge of its lid rounded: the round is a quarter torus, which cannot be unrolled, joined to
    // the lid and to the mantle, which can. A Surface Sketch on the lid and the round, and on all three, is refused
    // with DevelopmentsDoNotFit naming the Faces of each such join.
    let (mut part, at) = cylinder();
    let lid = face_reference(&part, at, Token::End);
    let mantle = face_reference(&part, at, Token::Side);
    let edge = {
        let state = part.state_after(at).expect("computed");
        let Some(Located::Face(lid)) = state.locate(lid.name()) else {
            panic!("the lid")
        };
        let edge = state.world().face(lid).lanes().next().expect("a lane").edge();
        Reference::new(state, edge.name().expect("named").clone()).expect("the edge exists")
    };
    let name = part.new_feature_name(Token::Fillet);
    let set = crate::FilletSet {
        targets: vec![edge],
        size: 1.0,
        controls: Vec::new(),
    };
    let at = part.insert(Feature::Fillet(crate::FilletFeature::new(name, vec![set], true)));
    part.regenerate(at).expect("the rim rounds");
    let round = face_reference(&part, at, Token::Blend);
    let state = part.state_after(at).expect("computed").clone();
    let Some(Located::Face(round_id)) = state.locate(round.name()) else {
        panic!("the round")
    };
    assert!(matches!(
        state.world().face(round_id).surface(),
        pm_geometry::Surface::Torus(_)
    ));
    let lid = Reference::new(&state, lid.name().clone()).expect("the lid exists");
    let mantle = Reference::new(&state, mantle.name().clone()).expect("the mantle exists");
    let origin = middle_of(&part, at, &lid, 0);
    let refused = |faces: &[Reference]| {
        SurfacePlacement::new(&state, &resolve_faces(faces, &state).expect("resolved"), &origin)
            .expect_err("a round between developable Faces")
    };
    let name_of = |r: &Reference| r.name().clone();
    let error = refused(&[lid.clone(), round.clone()]);
    assert!(
        matches!(
            &error,
            FeatureError::Parameter(ParameterError::DevelopmentsDoNotFit(paths))
                if paths == &[vec![name_of(&lid), name_of(&round)]]
        ),
        "{error:?}"
    );
    let FeatureError::Parameter(ParameterError::DevelopmentsDoNotFit(paths)) =
        refused(&[lid.clone(), round.clone(), mantle.clone()])
    else {
        panic!("DevelopmentsDoNotFit")
    };
    assert_eq!(paths.len(), 2, "{paths:?}");
    for path in &paths {
        assert!(path.contains(&name_of(&round)), "{paths:?}");
    }
    assert!(paths.iter().any(|p| p.contains(&name_of(&lid))) && paths.iter().any(|p| p.contains(&name_of(&mantle))));
}

#[test]
fn a_torus_with_a_hole_closes_over_a_handle_and_has_no_flat() {
    // The torus of `torus` (the tube of radius 1 at 5 about the y axis), with a hole drilled up through the outer half
    // of its tube from the plane z = 0: its one Face is a torus with a hole, of genus one, whose two ways around both
    // go around. Refused with NoFlattening before anything is laid out.
    let (mut part, at) = torus(TAU);
    let drill = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &circle(5.5, 0.0, 0.3));
    let scope = vec![crate::tests::body_reference(&part, at)];
    let at = crate::tests::extrude_into(
        &mut part,
        drill,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
        false,
        ToolOperation::Remove(scope),
    )
    .expect("the hole is drilled");
    let state = part.state_after(at).expect("computed").clone();
    let (id, tube) = state
        .world()
        .faces()
        .iter()
        .find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Torus(_)))
        .map(|(id, f)| (id, f.name().clone()))
        .expect("the tube");
    assert_eq!(state.world().face(id).loops().count(), 1, "one hole in the tube");
    let tube = Reference::new(&state, tube).expect("the tube exists");
    let origin = middle_of(&part, at, &tube, 0);
    let error = SurfacePlacement::new(
        &state,
        &resolve_faces(std::slice::from_ref(&tube), &state).expect("the tube"),
        &origin,
    )
    .expect_err("a handle has no flat");
    let named = |faces: &[Name]| faces == [tube.name().clone()];
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NoFlattening(faces)) if named(faces)),
        "{error:?}"
    );
}

#[test]
fn the_faces_around_two_corners_whose_blends_are_left_out_go_around_twice_and_have_no_flat() {
    // The block with the edges of its lid and its four upright edges rounded: the lid, the sides and the twelve
    // rounds that are cylinders, without the blends at the four corners, leave a hole at each corner. Around a corner
    // the layout comes back turned by a quarter turn about that corner, so the ways around two corners go around by
    // different motions: NoFlattening. With the blends, which are of double curvature beside developable Faces, the
    // sketch is refused as DevelopmentsDoNotFit (section 2).
    let mut block = crate::tests::block();
    let bottom = face_reference(&block.part, 1, Token::Start);
    let edges: Vec<Reference> = {
        let state = block.part.state_after(1).expect("computed");
        let Some(Located::Face(bottom)) = state.locate(bottom.name()) else {
            panic!("the bottom")
        };
        let on_bottom: Vec<_> = state.world().face(bottom).edges().map(|e| e.id()).collect();
        let body = *state.bodies().last().expect("the block");
        let mut found: Vec<Reference> = Vec::new();
        for face in state.world().body(body).faces() {
            for edge in face.edges() {
                let name = edge.name().expect("named").clone();
                if !on_bottom.contains(&edge.id()) && !found.iter().any(|r| r.name() == &name) {
                    found.push(Reference::new(state, name).expect("the edge exists"));
                }
            }
        }
        found
    };
    assert_eq!(edges.len(), 8, "four edges of the lid and four upright ones");
    let name = block.part.new_feature_name(Token::Fillet);
    let set = crate::FilletSet {
        targets: edges,
        size: 1.0,
        controls: Vec::new(),
    };
    let at = block
        .part
        .insert(Feature::Fillet(crate::FilletFeature::new(name, vec![set], true)));
    block.part.regenerate(at).expect("the edges round");
    let part = block.part;
    let state = part.state_after(at).expect("computed").clone();
    let lid = face_reference(&part, 1, Token::End);
    let lid = Reference::new(&state, lid.name().clone()).expect("the lid exists");
    let body = *state.bodies().last().expect("the block");
    let bottom_now = match state.locate(bottom.name()) {
        Some(Located::Face(f)) => f,
        _ => panic!("the bottom"),
    };
    // The lid first: the origin lies on the first Face.
    let mut developable: Vec<Reference> = vec![lid.clone()];
    let mut blends: Vec<Reference> = Vec::new();
    for face in state.world().body(body).faces() {
        if face.id() == bottom_now || face.name() == lid.name() {
            continue;
        }
        let reference = Reference::new(&state, face.name().clone()).expect("the face exists");
        match face.surface() {
            pm_geometry::Surface::Plane(_) | pm_geometry::Surface::Cylinder(_) => developable.push(reference),
            _ => blends.push(reference),
        }
    }
    assert_eq!(developable.len(), 13, "the lid, four sides and eight rounds");
    assert_eq!(blends.len(), 4, "a blend at each corner of the lid");
    let origin = middle_of(&part, at, &lid, 0);
    let refused = |faces: &[Reference]| {
        SurfacePlacement::new(&state, &resolve_faces(faces, &state).expect("resolved"), &origin).expect_err("no flat")
    };
    let error = refused(&developable);
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::NoFlattening(_))),
        "{error:?}"
    );
    let mut all = developable.clone();
    all.extend(blends);
    let error = refused(&all);
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::DevelopmentsDoNotFit(_))),
        "{error:?}"
    );
}

#[test]
fn a_line_around_a_ring_of_faces_has_the_same_image_wherever_the_ring_closes() {
    // The wall of the slot, a ring of two planes and two half cylinders, with a line from the turn before the main
    // turn to the turn after it. The main turn is centred on the origin, so the images do not depend on the order of
    // the Faces, which decides along which join the layout of the ring closes.
    let (a, b) = (Vec2::new(-14.0, -1.0), Vec2::new(14.0, 1.0));
    let around = 2.0 * SLOT_LENGTH + TAU * SLOT_RADIUS;
    assert!(
        a.x < -around / 2.0 && b.x > around / 2.0,
        "the line leaves the main turn at both ends"
    );
    let images = |first: usize| -> (Vec<Vec3>, f64) {
        let (mut part, at, wall) = slot();
        // The same Faces from the Face `first` on around; the origin stays in the middle of the first Face of the wall.
        let faces: Vec<Reference> = (0..wall.len())
            .map(|k| wall[(first + k) % wall.len()].clone())
            .collect();
        let index = (wall.len() - first) % wall.len();
        let origin = middle_of(&part, at, &wall[0], index as u32);
        let (sketch, names) = surface_sketch(&mut part, faces, origin, &line_edits(a, b)).expect("the wall lies flat");
        let ends = points_in_space(&part, sketch, &[names[0][0].clone(), names[1][0].clone()]);
        let state = part.state_after(sketch).expect("computed");
        let entry = state.sketch(part.features()[sketch].name()).expect("the sketch");
        let line = Curve::Line(Line::new(
            a.with_z(0.0),
            (b - a).with_z(0.0).normalized().expect("a direction"),
        ));
        let pieces = entry
            .place()
            .curve_in_space(&line, None, 0.0, (b - a).length())
            .expect("the image");
        (ends, pieces.iter().map(|(c, t0, t1)| length(c, *t0, *t1)).sum())
    };
    let (ends, total) = images(0);
    assert!(near(total, (b - a).length()), "{total}");
    assert!(ends[0].dist(ends[1]) > 1.0, "the ends lie apart on the wall");
    for first in 1..4 {
        let (other, other_total) = images(first);
        for (p, q) in ends.iter().zip(&other) {
            assert!(p.coincides(*q, CARRIED), "from Face {first} on: {p:?} against {q:?}");
        }
        assert!(
            near(other_total, total),
            "from Face {first} on: {other_total} against {total}"
        );
    }
}

/// The height a flight of [`screw_flight`] rises per revolution.
const FLIGHT_PITCH: f64 = 2.0;

/// A part with the flight of a screw as a sheet: a line on Front from 1 to 2 out from the origin, swept along the y
/// axis over `revolutions` of [`FLIGHT_PITCH`] each and turned about it by as many, a helicoid; the part, the index
/// of the sweep and the Face of the flight.
fn screw_flight(revolutions: f64) -> (Part, usize, Reference) {
    use crate::surface_tests::{polyline, swept};
    use crate::tool_tests::{reference, sketch_on};
    let mut part = Part::new(Arc::new(Collect::default()));
    let line = sketch_on(&mut part, BasePlane::Front, &polyline(&[(1.0, 0.0), (2.0, 0.0)]));
    let axis = sketch_on(
        &mut part,
        BasePlane::Top,
        &polyline(&[(0.0, 0.0), (0.0, revolutions * FLIGHT_PITCH)]),
    );
    let (profile, path) = (reference(&part, &line[2][0]), reference(&part, &axis[2][0]));
    let at = swept(
        &mut part,
        vec![profile],
        vec![path],
        revolutions * TAU,
        ProfileResult::Surface,
    )
    .expect("the flight sweeps");
    let state = part.state_after(at).expect("computed");
    let sheet = state.world().body(*state.bodies().last().expect("the flight"));
    let faces: Vec<Name> = sheet.faces().map(|face| face.name().clone()).collect();
    assert_eq!(faces.len(), 1, "the flight is one Face");
    let face = Reference::new(state, faces[0].clone()).expect("the Face exists");
    (part, at, face)
}

#[test]
fn a_screw_flight_lies_flat_short_of_a_revolution_and_is_refused_where_it_curls_over_itself() {
    // The outer edge of a flight is longer than its inner one, so laid flat it curls, by nearly a revolution per
    // revolution of the screw. Short of one it lies beside itself, and a line on it has an image on the helicoid.
    let (mut part, at, flight) = screw_flight(0.9);
    let origin = middle_of(&part, at, &flight, 0);
    let (sketch, names) = surface_sketch(
        &mut part,
        vec![flight],
        origin,
        &line_edits(Vec2::new(-0.2, 0.0), Vec2::new(0.2, 0.0)),
    )
    .expect("the flight lies flat");
    // The ends of the line lie on the flight, between its radii about the axis of the screw, as far apart as in the
    // flat within the strain of the helicoid.
    let ends = points_in_space(&part, sketch, &[names[0][0].clone(), names[1][0].clone()]);
    let axis = BasePlane::Top.frame(false).y();
    for end in &ends {
        let radius = (*end - axis * end.dot(axis)).length();
        assert!(radius > 1.0 && radius < 2.0, "{radius}");
    }
    let apart = ends[0].dist(ends[1]);
    assert!((apart - 0.4).abs() < 0.01 * 0.4, "{apart}");
    // Over one and a half revolutions, and over three, the flat comes to lie over itself: refused, naming the Face.
    for revolutions in [1.5, 3.0] {
        let (mut part, at, flight) = screw_flight(revolutions);
        let origin = middle_of(&part, at, &flight, 0);
        let error = surface_sketch(&mut part, vec![flight.clone()], origin, &[]).expect_err("it curls over itself");
        assert!(
            matches!(
                &error,
                FeatureError::Parameter(ParameterError::FlatteningOverlaps(faces)) if faces == &[flight.name().clone()]
            ),
            "{revolutions} revolutions: {error:?}"
        );
    }
}
