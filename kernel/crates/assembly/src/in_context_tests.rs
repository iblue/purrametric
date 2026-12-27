//! Tests of what a sketch of a part takes from the components around it: every kind of object, in every way, against
//! where the object lies in the assembly, computed from the other part alone, and after everything that can become of
//! the other component.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_6, PI};

use pm_features::{BasePlane, Feature, FeaturesReference, Located, Part, PlaneChoice, SketchFeature, State};
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CubicEnds, Curve, CurveEval, Frame};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{SplitMix64, Transform, Vec3};
use pm_sketch::{
    ArcEntity, CircleEntity, Constraint, DerivationId, DerivationKind, EllipseEntity, EntityGeometry, FIRST_YIELDED,
    GeometricConstraint, InterpolatingSplineEntity, LineEntity, OffsetSides, Sketch, SketchEdit, SketchObject,
    SketchRef, SketchSpace, SnapKind, ValueConstraint,
};
use pm_topology::EdgeRef;

use crate::tests::{along_x, block, canonical, extruded, face_reference, insert, round, turned};
use crate::*;

/// How far what a sketch takes may lie from where the object lies: images are fitted within the linear resolution.
const NEAR: f64 = 2e-6;

fn point(edit: usize) -> SketchRef {
    SketchRef::Created { edit, index: 0 }
}

/// A part with an edge of every kind: a body bounded by a line, an arc and a spline, a round and an elliptic one, each
/// `height` high.
fn of_every_kind(height: f64) -> Part {
    let at = [
        (0.0, 0.0),
        (40.0, 0.0),
        (40.0, 10.0),
        (40.0, 20.0),
        (50.0, 10.0),
        (25.0, 32.0),
        (8.0, 18.0),
        (70.0, 0.0),
        (100.0, 5.0),
        (112.0, 5.0),
        (100.0, 11.0),
    ];
    let mut edits: Vec<SketchEdit> = at
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    let geometries = [
        EntityGeometry::Line(LineEntity {
            start: point(0),
            end: point(1),
        }),
        EntityGeometry::Arc(ArcEntity {
            center: point(2),
            start: point(1),
            mid: point(4),
            end: point(3),
        }),
        EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: vec![point(3), point(5), point(6), point(0)],
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
        EntityGeometry::Circle(CircleEntity {
            center: point(7),
            radius: 9.0,
        }),
        EntityGeometry::Ellipse(EllipseEntity {
            center: point(8),
            major: point(9),
            minor: point(10),
        }),
    ];
    edits.extend(geometries.map(|geometry| SketchEdit::AddEntity {
        geometry,
        construction: false,
    }));
    extruded(&edits, 3, height)
}

/// `part` with an empty sketch in space, or on `placement`.
fn with_sketch(mut part: Part, placement: Option<PlaneChoice>) -> (Part, usize) {
    let name = part.new_feature_name(Token::Sketch);
    let feature = match placement {
        Some(on) => SketchFeature::new(name.clone(), on, false, Sketch::new(name, Frame::WORLD)),
        None => SketchFeature::spatial(name.clone(), Sketch::new_spatial(name, Frame::WORLD)),
    };
    let at = part.insert(Feature::Sketch(feature));
    part.update().expect("an empty sketch regenerates");
    (part, at)
}

/// An assembly of a part with a sketch, edited in context, and another component.
struct Context {
    document: AssemblyDocument,
    other: OccurrencePath,
    edited: OccurrencePath,
    /// The feature of the sketch.
    at: usize,
}

impl Context {
    /// The part `edited` with a sketch beside `other`, each at its pose.
    fn new(other: (Part, Pose), edited: (Part, Pose), placement: Option<PlaneChoice>) -> Context {
        let mut document = AssemblyDocument::new("Top".into());
        let other = insert(&mut document, other.0, "Other", other.1);
        let (part, at) = with_sketch(edited.0, placement);
        let edited = insert(&mut document, part, "Edited", edited.1);
        document.regenerate();
        Context {
            document,
            other: OccurrencePath::top(other),
            edited: OccurrencePath::top(edited),
            at,
        }
    }

    fn definition(&self) -> DefinitionId {
        self.document.part_occurrence(&self.edited).expect("a part").0
    }

    fn part(&self) -> &Part {
        self.document.definition(self.definition()).part().expect("a part")
    }

    /// The sketch as the part has it, on its own.
    fn stored(&self) -> Sketch {
        let mut part = self.part().clone();
        part.update().expect("the part regenerates");
        let placed = part.edited_sketch_in_place(self.at).expect("computed");
        placed.expect("placed").0
    }

    /// The sketch as it opens in context.
    fn opened(&self) -> Sketch {
        let around = Surroundings::new(&self.document, &self.edited).expect("a part");
        around.sketch_in_context(&self.stored())
    }

    /// Ends the edit of the sketch.
    fn finish(&mut self, sketch: &Sketch) {
        let (definition, mut part) = (self.definition(), self.part().clone());
        let followed = AssemblyDocument::set_edited_sketch(&mut part, self.at, sketch);
        self.document.set_part(definition, part).expect("a part");
        self.document.follow(definition, sketch, &followed, &self.edited);
        self.document.regenerate();
        assert!(self.stored().sources().is_empty(), "the part stands on its own");
    }

    /// The state of the part at `path`.
    fn state(&self, path: &OccurrencePath) -> &State {
        let (definition, _) = self.document.part_occurrence(path).expect("a part");
        self.document.state(definition).expect("built")
    }

    /// The name by which a sketch knows an object of the part at `path`.
    fn known(&self, path: &OccurrencePath, object: Located) -> Name {
        self.state(path).name_of(object).of_component(path.names())
    }

    /// The names by which a sketch knows the edges of the part at `path`.
    fn edges(&self, path: &OccurrencePath) -> Vec<Name> {
        let edges = self.state(path).world().edges().iter();
        edges.map(|(id, _)| self.known(path, Located::Edge(id))).collect()
    }

    /// The names by which a sketch knows the vertices of the part at `path`.
    fn vertices(&self, path: &OccurrencePath) -> Vec<Name> {
        let vertices = self.state(path).world().vertices().iter();
        vertices.map(|(id, _)| self.known(path, Located::Vertex(id))).collect()
    }

    /// The edge of the part at `path` whose middle lies nearest to `near`, in the coordinates of that part.
    fn edge_at(&self, path: &OccurrencePath, near: Vec3) -> Name {
        let world = self.state(path).world();
        let away = |id| {
            let edge = world.edge(id);
            edge.curve().eval((edge.t0() + edge.t1()) * 0.5).dist(near)
        };
        let edges = world.edges().iter().map(|(id, _)| (away(id), id));
        let nearest = edges.min_by(|a, b| a.0.partial_cmp(&b.0).expect("finite"));
        self.known(path, Located::Edge(nearest.expect("an edge").1))
    }

    /// The vertex of the part at `path` at `at`, in the coordinates of that part.
    fn vertex_at(&self, path: &OccurrencePath, at: Vec3) -> Name {
        let mut vertices = self.state(path).world().vertices().iter();
        let (id, _) = vertices
            .find(|(_, v)| v.point().dist(at) < NEAR)
            .expect("a vertex there");
        self.known(path, Located::Vertex(id))
    }

    /// `sketch` with a derivation of `kind` from the objects `known` around, with the names it creates.
    fn take(
        &self,
        sketch: &Sketch,
        kind: DerivationKind,
        known: &[Name],
    ) -> Result<(Sketch, Vec<Name>), AssemblyError> {
        let around = Surroundings::new(&self.document, &self.edited)?;
        let neighbour = around.neighbour_of(known)?;
        let sources = known
            .iter()
            .map(|name| neighbour.reference(name))
            .collect::<Result<Vec<Reference>, _>>()?;
        let derived = neighbour.derived(kind, &sources, sketch, None)?;
        let edit = SketchEdit::AddDerivation {
            kind,
            sources,
            construction: true,
            derived,
        };
        let (sketch, mut created) = sketch.edit(&[edit]).expect("nothing contradicts what is taken");
        Ok((sketch, created.swap_remove(0)))
    }

    /// Sample points of the object a sketch knows by `known`, where it lies in the assembly, as the sketch sees them:
    /// computed from the part of its component and the poses alone.
    fn seen(&self, sketch: &Sketch, known: &Name) -> Vec<Vec3> {
        const PIECES: u32 = 8;
        let (path, own) = known.component_object().expect("an object of a component");
        let state = self.state(&OccurrencePath::new(path));
        let world = state.world();
        let points: Vec<Vec3> = match state.locate(&own).expect("there") {
            Located::Vertex(v) => vec![world.vertex(v).point()],
            Located::Edge(e) => samples(world.edge(e), PIECES),
            other => panic!("no samples of {other:?}"),
        };
        points.into_iter().map(|p| self.in_sketch(sketch, known, p)).collect()
    }

    /// The point `p` of the part of the component that the object `known` belongs to, as the sketch sees it.
    fn in_sketch(&self, sketch: &Sketch, known: &Name, p: Vec3) -> Vec3 {
        let (path, _) = known.component_object().expect("an object of a component");
        let (_, pose) = self
            .document
            .part_occurrence(&OccurrencePath::new(path))
            .expect("placed");
        let (_, edited) = self.document.part_occurrence(&self.edited).expect("placed");
        let there = edited.inverse().apply_point(pose.apply_point(p));
        let local = sketch.frame().local(there);
        match sketch.space() {
            SketchSpace::Planar => local.xy().with_z(0.0),
            SketchSpace::Spatial => local,
        }
    }

    /// The place that halves the length of the edge a sketch knows by `known`, and the centre of the circle or the
    /// ellipse it lies on, both as the sketch sees them and computed from the part of its component alone.
    fn middle_and_center(&self, sketch: &Sketch, known: &Name) -> (Vec3, Option<Vec3>) {
        // Chords so short that their lengths are those of their pieces of the curve far within `NEAR`.
        const PIECES: u32 = 1 << 14;
        let (path, own) = known.component_object().expect("an object of a component");
        let state = self.state(&OccurrencePath::new(path));
        let Some(Located::Edge(edge)) = state.locate(&own) else {
            panic!("an edge");
        };
        let edge = state.world().edge(edge);
        let points = samples(edge, PIECES);
        let chords: Vec<f64> = points.windows(2).map(|ends| ends[0].dist(ends[1])).collect();
        let mut left = chords.iter().sum::<f64>() / 2.0;
        let mut at = 0;
        while left > chords[at] {
            left -= chords[at];
            at += 1;
        }
        let middle = points[at] + (points[at + 1] - points[at]) * (left / chords[at]);
        let center = match edge.curve() {
            Curve::Circle(circle) => Some(circle.frame().origin()),
            Curve::Ellipse(ellipse) => Some(ellipse.frame().origin()),
            _ => None,
        };
        let seen = |p: Vec3| self.in_sketch(sketch, known, p);
        (seen(middle), center.map(seen))
    }

    /// How far what the derivation `of` has in `sketch` lies from where the object `known`, its only source, lies now.
    fn apart(&self, sketch: &Sketch, of: &Name, known: &Name) -> f64 {
        let id = derivation(sketch, of);
        let entities = sketch.entities().filter(|(_, e)| e.derivations.contains(&id));
        // An edge seen end on is a point.
        let curves: Vec<_> = entities
            .filter_map(|(e, _)| sketch.entity_curve(e).expect("a valid curve"))
            .collect();
        let points = sketch.points().filter(|(_, p)| p.derivations.contains(&id));
        let points: Vec<Vec3> = points.map(|(_, p)| p.position).collect();
        let to_image = |p: Vec3| {
            let to_curve = curves.iter().map(|c| c.curve.project(p, c.t0, c.t1).1);
            let to_point = points.iter().map(|q| q.dist(p));
            match curves.is_empty() {
                true => to_point.fold(f64::INFINITY, f64::min),
                false => to_curve.fold(f64::INFINITY, f64::min),
            }
        };
        self.seen(sketch, known).into_iter().map(to_image).fold(0.0, f64::max)
    }

    fn move_other(&mut self, pose: Pose) {
        let name = self.other.first().clone();
        self.document.move_component(&name, pose).expect("moved");
        self.document.regenerate();
    }

    fn update(&mut self) -> Vec<AssemblyError> {
        let lost = self.document.update_in_context(self.definition()).expect("a part");
        self.document.regenerate();
        lost
    }
}

/// The ends of `pieces` pieces of an edge that are alike in its parameter.
fn samples(edge: EdgeRef<'_>, pieces: u32) -> Vec<Vec3> {
    let (t0, t1) = (edge.t0(), edge.t1());
    let at = |k: u32| edge.curve().eval(t0 + (t1 - t0) * f64::from(k) / f64::from(pieces));
    (0..=pieces).map(at).collect()
}

fn derivation(sketch: &Sketch, name: &Name) -> DerivationId {
    match sketch.object(name) {
        Ok(SketchObject::Derivation(id)) => id,
        other => panic!("{} is no derivation: {other:?}", name.to_text()),
    }
}

fn some_pose(random: &mut SplitMix64) -> Pose {
    let mut coordinate = |reach: f64| random.between(-reach, reach);
    let axis = Vec3::new(coordinate(1.0), coordinate(1.0), coordinate(1.0) + 1.5);
    let turn = Transform::from_rotation(axis.normalized().expect("not zero"), coordinate(PI));
    let shift = Vec3::new(coordinate(60.0), coordinate(60.0), coordinate(60.0));
    Pose::new(turn.then(&Transform::from_translation(shift)))
}

/// Why a value could not be brought up to date.
fn reason(lost: &AssemblyError) -> &AssemblyError {
    match lost {
        AssemblyError::InContextLost { error, .. } => error,
        other => panic!("{other:?}"),
    }
}

/// The features that held a value whose source was lost.
fn lost_by(lost: &[AssemblyError]) -> Vec<&Name> {
    lost.iter()
        .map(|error| match error {
            AssemblyError::InContextLost { feature, .. } => feature,
            other => panic!("{other:?}"),
        })
        .collect()
}

#[test]
fn every_edge_and_vertex_around_is_taken_where_it_lies_and_follows_its_component() {
    let mut random = SplitMix64::new(11);
    for round in 0..24 {
        // The plane Top of the part, its upper face, and space.
        let edited = block(30.0, 30.0, 5.0);
        let on = match round % 3 {
            0 => Some(PlaneChoice::Base(BasePlane::Top)),
            1 => Some(PlaneChoice::On(face_reference(edited.current(), Vec3::Z))),
            _ => None,
        };
        // Every other time the components lie parallel, so that edges are seen edge on and end on.
        let pose = |random: &mut SplitMix64| match round % 2 {
            0 => some_pose(random),
            _ => turned(FRAC_PI_6, Vec3::new(random.between(-9.0, 9.0), 4.0, 2.0)),
        };
        let other = (of_every_kind(12.0), pose(&mut random));
        let mut context = Context::new(other, (edited, pose(&mut random)), on);
        let mut sketch = context.opened();
        let mut taken = Vec::new();
        let mut known = context.edges(&context.other);
        known.extend(context.vertices(&context.other));
        for name in &known {
            let (now, created) = context
                .take(&sketch, DerivationKind::Convert, std::slice::from_ref(name))
                .expect("every edge and vertex is taken");
            sketch = now;
            taken.push((created[0].clone(), name.clone()));
        }
        let far = |context: &Context, sketch: &Sketch| {
            let apart = taken.iter().map(|(of, name)| context.apart(sketch, of, name));
            apart.fold(0.0, f64::max)
        };
        assert!(far(&context, &sketch) < NEAR, "taken: {}", far(&context, &sketch));
        let points = sketch.points().count();
        context.finish(&sketch);
        assert!(far(&context, &context.stored()) < NEAR);
        // The part keeps what it has until it is told.
        context.move_other(some_pose(&mut random));
        assert!(far(&context, &context.stored()) > 1.0);
        assert!(context.update().is_empty());
        let stored = context.stored();
        assert!(far(&context, &stored) < NEAR, "followed: {}", far(&context, &stored));
        assert_eq!(context.opened().live_derivations().count(), taken.len());
        if on_space(&stored) {
            assert_eq!(stored.points().count(), points, "in space nothing falls together");
        }
        // Up to date, nothing changes.
        assert!(context.update().is_empty());
        for ((_, a), (_, b)) in context.stored().points().zip(stored.points()) {
            assert!(a.position.dist(b.position) < NEAR && a.name == b.name);
        }
    }
}

fn on_space(sketch: &Sketch) -> bool {
    sketch.space() == SketchSpace::Spatial
}

#[test]
fn a_sketch_in_space_is_offered_the_middles_and_centres_around_and_takes_them_where_they_lie() {
    let mut random = SplitMix64::new(29);
    for _ in 0..8 {
        let other = (of_every_kind(12.0), some_pose(&mut random));
        let edited = (block(30.0, 30.0, 5.0), some_pose(&mut random));
        let context = Context::new(other, edited, None);
        let sketch = context.opened();
        let around = Surroundings::new(&context.document, &context.edited).expect("a part");
        let neighbour = around.neighbour(&context.other).expect("a component around");
        let (mut middles, mut centers) = (0, 0);
        for curve in neighbour.snap_curves(sketch.frame(), sketch.space()) {
            let (middle, center) = context.middle_and_center(&sketch, &curve.name);
            let source = neighbour.reference(&curve.name).expect("an edge");
            let derived = neighbour
                .derived(DerivationKind::Convert, &[source], &sketch, None)
                .expect("taken");
            for point in &curve.points {
                assert!(
                    point.seen.dist(point.position) < NEAR,
                    "in space a point is where it is seen"
                );
                let place = match &point.kind {
                    SnapKind::Center { .. } => {
                        centers += 1;
                        let taken = neighbour.point_in_role(&curve.name, Token::Center, &derived);
                        assert_eq!(derived.points[taken.expect("a centre")].position, point.position);
                        center.expect("a circle or an ellipse")
                    }
                    SnapKind::Midpoint { .. } | SnapKind::ArcMiddle { .. } => {
                        middles += 1;
                        middle
                    }
                    other => panic!("a point of a plane: {other:?}"),
                };
                assert!(point.position.dist(place) < NEAR, "{:?}, not {place:?}", point.kind);
            }
        }
        // At the bottom and at the top a line, an arc and a spline have middles, an arc, a circle and an ellipse
        // centres; three edges go up.
        assert_eq!((middles, centers), (9, 6));
    }
}

#[test]
fn what_the_user_hangs_on_an_edge_around_goes_along_with_it() {
    let other = (block(20.0, 10.0, 5.0), turned(0.4, Vec3::new(8.0, 3.0, 1.0)));
    let edited = (block(60.0, 60.0, 5.0), turned(-0.3, Vec3::new(-10.0, 0.0, 1.0)));
    let mut context = Context::new(other, edited, Some(PlaneChoice::Base(BasePlane::Top)));
    let edge = context.edge_at(&context.other, Vec3::new(10.0, 0.0, 5.0));
    let corner = context.vertex_at(&context.other, Vec3::new(20.0, 0.0, 5.0));
    let (sketch, line) = context
        .take(&context.opened(), DerivationKind::Convert, std::slice::from_ref(&edge))
        .expect("taken");
    let (sketch, vertex) = context
        .take(&sketch, DerivationKind::Convert, std::slice::from_ref(&corner))
        .expect("taken");
    assert!(
        line[FIRST_YIELDED..].contains(&vertex[FIRST_YIELDED]),
        "the corner is one point"
    );
    // A line of the user from the corner, 7 long, perpendicular to the edge.
    let end = context.seen(&sketch, &corner)[0] + Vec3::new(1.0, 7.0, 0.0);
    let corner_ref = || SketchRef::Name(vertex[FIRST_YIELDED].clone());
    let edits = [
        SketchEdit::AddPoint { position: end },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: corner_ref(),
                end: point(0),
            }),
            construction: false,
        },
        SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(GeometricConstraint::Perpendicular {
                curve_a: SketchRef::Name(line[FIRST_YIELDED].clone()),
                curve_b: point(1),
            }),
        },
        SketchEdit::AddConstraint {
            constraint: Constraint::Value(ValueConstraint::PointPointDistance {
                a: corner_ref(),
                b: point(0),
                value: 7.0,
            }),
        },
    ];
    let (sketch, created) = sketch.edit(&edits).expect("solves");
    context.finish(&sketch);
    let check = |context: &Context| {
        let sketch = context.stored();
        let Ok(SketchObject::Point(end)) = sketch.object(&created[0][0]) else {
            panic!("the end is a point")
        };
        let end = sketch.point(end).position;
        let at = context.seen(&sketch, &corner)[0];
        let along = context.seen(&sketch, &edge);
        let along = along[along.len() - 1] - along[0];
        assert!((end.dist(at) - 7.0).abs() < NEAR, "{end:?} from {at:?}");
        assert!((end - at).dot(along).abs() < NEAR * along.length() * 10.0);
    };
    check(&context);
    for angle in [0.9, 2.0, -1.4] {
        context.move_other(turned(angle, Vec3::new(20.0 * angle, 12.0, 3.0)));
        assert!(context.update().is_empty());
        check(&context);
    }
    // The part itself moves: what it took lies where the other component lies as seen from it.
    let name = context.edited.first().clone();
    context
        .document
        .move_component(&name, turned(1.1, Vec3::new(5.0, 5.0, 0.0)))
        .expect("moved");
    context.document.regenerate();
    assert!(context.update().is_empty());
    check(&context);
}

#[test]
fn every_way_to_take_an_object_follows_as_the_part_itself_would() {
    let other = (round(6.0, 20.0), turned(0.0, Vec3::new(8.0, 3.0, -9.0)));
    let edited = (block(60.0, 60.0, 5.0), Pose::IDENTITY);
    let mut context = Context::new(other, edited, Some(PlaneChoice::Base(BasePlane::Top)));
    let state = context.state(&context.other);
    let side = {
        let world = state.world();
        let mut faces = world.faces().iter();
        let side = faces.find(|(_, f)| matches!(f.surface(), pm_geometry::Surface::Cylinder(_)));
        context.known(&context.other, Located::Face(side.expect("the side").0))
    };
    let rim = context.edge_at(&context.other, Vec3::new(-6.0, 0.0, 20.0));
    let offset = DerivationKind::offset(2.0, OffsetSides::LeftOfOrder).expect("a distance");
    let ways = [
        (DerivationKind::Convert, &rim),
        (offset, &rim),
        (DerivationKind::Silhouette, &side),
        (DerivationKind::Convert, &side),
    ];
    let mut sketch = context.opened();
    let mut centers = Vec::new();
    for (kind, source) in ways {
        let (now, created) = context
            .take(&sketch, kind, std::slice::from_ref(source))
            .expect("taken");
        sketch = now;
        centers.push(created[0].clone());
    }
    context.finish(&sketch);
    let check = |context: &Context, at: Vec3| {
        let sketch = context.stored();
        for name in &centers {
            let id = derivation(&sketch, name);
            let circles = sketch.entities().filter(|(_, e)| e.derivations.contains(&id));
            let mut circles = circles.map(|(_, e)| match e.geometry {
                EntityGeometry::Circle(ref c) => (sketch.point(c.center).position, c.radius),
                ref other => panic!("{other:?}"),
            });
            let (center, radius) = circles.next().expect("a circle");
            assert!(center.dist(at) < NEAR, "{center:?}, not {at:?}");
            assert!([4.0, 6.0, 8.0].iter().any(|r| (radius - r).abs() < NEAR), "{radius}");
        }
    };
    check(&context, Vec3::new(8.0, 3.0, 0.0));
    context.move_other(turned(0.0, Vec3::new(-4.0, 11.0, -9.0)));
    assert!(context.update().is_empty());
    check(&context, Vec3::new(-4.0, 11.0, 0.0));
    // An axis that leans crosses the plane in an ellipse: the cut follows as another curve.
    let leaning =
        Transform::from_rotation(Vec3::X, FRAC_PI_6).then(&Transform::from_translation(Vec3::new(0.0, 0.0, -9.0)));
    context.move_other(Pose::new(leaning));
    let lost = context.update();
    let sketch = context.stored();
    let id = derivation(&sketch, &centers[0]);
    let mut entities = sketch.entities().filter(|(_, e)| e.derivations.contains(&id));
    assert!(matches!(
        entities.next().expect("the rim").1.geometry,
        EntityGeometry::Ellipse(_)
    ));
    for name in lost_by(&lost) {
        assert!(centers.contains(name));
    }
}

#[test]
fn a_component_that_is_gone_keeps_what_was_taken_and_is_told_by_name() {
    let other = (block(20.0, 10.0, 5.0), turned(0.4, Vec3::new(8.0, 3.0, 1.0)));
    let edited = (block(60.0, 60.0, 5.0), Pose::IDENTITY);
    let mut context = Context::new(other, edited, Some(PlaneChoice::Base(BasePlane::Top)));
    let edge = context.edge_at(&context.other, Vec3::new(10.0, 0.0, 5.0));
    let (sketch, created) = context
        .take(&context.opened(), DerivationKind::Convert, std::slice::from_ref(&edge))
        .expect("taken");
    context.finish(&sketch);
    let before = context.stored();
    let is_as_before = |context: &Context| {
        let stored = context.stored();
        assert_eq!(stored.content(), before.content());
    };
    let other = context.other.first().clone();
    let suppressed = |suppressed: bool| ComponentSettings {
        suppressed: Some(suppressed),
        ..ComponentSettings::default()
    };
    context.document.set_component(&other, suppressed(true)).expect("set");
    context.document.regenerate();
    let lost = context.update();
    assert_eq!(lost_by(&lost), [&created[0]]);
    assert!(matches!(reason(&lost[0]), AssemblyError::Suppressed { .. }));
    assert_eq!(lost_by(&context.document.lost_links()), [&created[0]]);
    is_as_before(&context);
    // It is taken up again where it went on.
    context.document.set_component(&other, suppressed(false)).expect("set");
    context.move_other(turned(1.0, Vec3::new(1.0, 2.0, 3.0)));
    assert!(context.update().is_empty() && context.document.lost_links().is_empty());
    assert!(context.apart(&context.stored(), &created[0], &edge) < NEAR);
    let before = context.stored();
    // The part of the component is another one, which has the edge as well; then one that has it no longer.
    let replace = |context: &mut Context, part: Part| {
        let incoming = Incoming::Part {
            part: Box::new(part),
            label: "New".into(),
            source: None,
        };
        let name = context.other.first().clone();
        // No two contents are the same.
        let place = |content: &Content| format!("{content:p}").into_bytes();
        context
            .document
            .replace_definition(&name, incoming, &place)
            .expect("replaced");
        context.document.regenerate();
    };
    replace(&mut context, block(33.0, 12.0, 5.0));
    assert!(context.update().is_empty());
    assert!(context.apart(&context.stored(), &created[0], &edge) < NEAR);
    replace(&mut context, round(4.0, 5.0));
    let kept = context.stored();
    assert_ne!(kept.content(), before.content());
    assert_eq!(lost_by(&context.update()), [&created[0]]);
    assert_eq!(context.stored().content(), kept.content());
    // Deleted: the same, and the link stays, as the deletion may be undone.
    context.document.delete_components(&[other], true).expect("deleted");
    context.document.regenerate();
    let lost = context.update();
    assert!(matches!(reason(&lost[0]), AssemblyError::ComponentLost { .. }));
    assert_eq!(context.stored().content(), kept.content());
}

#[test]
fn of_two_links_the_one_whose_edge_is_gone_stays_and_the_other_follows() {
    let other = (of_every_kind(12.0), turned(0.4, Vec3::new(8.0, 3.0, 1.0)));
    let edited = (block(60.0, 60.0, 5.0), Pose::IDENTITY);
    let mut context = Context::new(other, edited, Some(PlaneChoice::Base(BasePlane::Top)));
    // The straight edge and the arc of the first body share a corner.
    let line = context.edge_at(&context.other, Vec3::new(20.0, 0.0, 12.0));
    let arc = context.edge_at(&context.other, Vec3::new(50.0, 10.0, 12.0));
    let (sketch, of_line) = context
        .take(&context.opened(), DerivationKind::Convert, std::slice::from_ref(&line))
        .expect("taken");
    let (sketch, of_arc) = context
        .take(&sketch, DerivationKind::Convert, std::slice::from_ref(&arc))
        .expect("taken");
    let points = sketch.points().count();
    context.finish(&sketch);
    // The link of the arc leads to an edge the part does not have.
    let gone = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Import, 99));
    let links = context.document.root_mut().links_mut();
    let link = links.iter_mut().find(|l| l.feature == of_arc[0]).expect("linked");
    link.source.reference = Some(gone);
    let was = context.stored();
    let arc_was = positions(&was, &of_arc[0]);
    context.move_other(turned(-0.4, Vec3::new(-8.0, 13.0, 1.0)));
    let lost = context.update();
    assert_eq!(lost_by(&lost), [&of_arc[0]]);
    let now = context.stored();
    assert!(context.apart(&now, &of_line[0], &line) < NEAR);
    assert_eq!(positions(&now, &of_arc[0]), arc_was, "what is lost stays");
    assert_eq!(now.points().count(), points + 1, "the corner is of each its own");
}

/// The places of the points a derivation has.
fn positions(sketch: &Sketch, of: &Name) -> Vec<Vec3> {
    let id = derivation(sketch, of);
    let mut points: Vec<_> = sketch.points().filter(|(_, p)| p.derivations.contains(&id)).collect();
    points.sort_by(|a, b| a.1.name.cmp(&b.1.name));
    points.into_iter().map(|(_, p)| p.position).collect()
}

#[test]
fn a_sketch_that_cannot_follow_stays_and_says_why() {
    let other = (block(20.0, 10.0, 5.0), Pose::IDENTITY);
    let edited = (block(60.0, 60.0, 5.0), Pose::IDENTITY);
    let mut context = Context::new(other, edited, Some(PlaneChoice::Base(BasePlane::Top)));
    let corners = [Vec3::ZERO, Vec3::new(20.0, 0.0, 0.0)].map(|at| context.vertex_at(&context.other, at));
    let mut sketch = context.opened();
    let mut points = Vec::new();
    for corner in &corners {
        let (now, created) = context
            .take(&sketch, DerivationKind::Convert, std::slice::from_ref(corner))
            .expect("taken");
        sketch = now;
        points.push(created[FIRST_YIELDED].clone());
    }
    // A line of the user between both corners that is to stay horizontal.
    let edits = [
        SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: SketchRef::Name(points[0].clone()),
                end: SketchRef::Name(points[1].clone()),
            }),
            construction: false,
        },
        SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(GeometricConstraint::HorizontalLine { line: point(0) }),
        },
    ];
    let sketch = match sketch.edit(&edits) {
        Ok((sketch, _)) => sketch,
        // Between two fixed points the relation says nothing new; the sketch takes it only if it allows that.
        Err(error) => panic!("{error:?}"),
    };
    context.finish(&sketch);
    let before = context.stored();
    context.move_other(turned(0.0, Vec3::new(3.0, 4.0, 0.0)));
    assert!(context.update().is_empty(), "shifted, it stays horizontal");
    let shifted = context.stored();
    assert_ne!(shifted.content(), before.content());
    context.move_other(turned(FRAC_PI_3, Vec3::ZERO));
    let lost = context.update();
    let feature = context.part().features()[context.at].name().clone();
    assert_eq!(lost_by(&lost), [&feature], "the sketch as a whole");
    assert!(matches!(reason(&lost[0]), AssemblyError::Sketch(_)));
    assert_eq!(context.stored().content(), shifted.content(), "and stays as it was");
}

#[test]
fn two_occurrences_of_one_part_and_one_deep_in_a_subassembly_are_told_apart() {
    let part = block(20.0, 10.0, 5.0);
    // A subassembly that holds the part twice, in a pattern.
    let mut inner = AssemblyDocument::new("Inner".into());
    let held = insert(&mut inner, part.clone(), "Deep", turned(0.3, Vec3::new(1.0, 2.0, 3.0)));
    inner
        .add_pattern(vec![held.clone()], along_x(2, 30.0), vec![None], Vec::new())
        .expect("a pattern");
    inner.regenerate();
    let edited = (block(60.0, 60.0, 5.0), turned(0.2, Vec3::new(0.0, 5.0, 0.0)));
    let mut context = Context::new(
        (part, turned(-0.5, Vec3::new(9.0, 0.0, 0.0))),
        edited,
        Some(PlaneChoice::Base(BasePlane::Top)),
    );
    let sub = context
        .document
        .insert_component(
            Incoming::Document(inner),
            turned(1.2, Vec3::new(-5.0, 7.0, 2.0)),
            &canonical,
        )
        .expect("inserted");
    context.document.regenerate();
    let occurrences = context.document.occurrences().list;
    let deep: Vec<OccurrencePath> = occurrences
        .into_iter()
        .map(|o| o.path)
        .filter(|path| path.names().len() == 2)
        .collect();
    assert_eq!(deep.len(), 2, "the seed and its copy");
    let mut paths = vec![context.other.clone()];
    paths.extend(deep);
    let mut sketch = context.opened();
    let mut taken = Vec::new();
    for path in &paths {
        let edge = context.edge_at(path, Vec3::new(10.0, 0.0, 5.0));
        let (now, created) = context
            .take(&sketch, DerivationKind::Convert, std::slice::from_ref(&edge))
            .expect("taken");
        sketch = now;
        taken.push((created[0].clone(), edge));
    }
    context.finish(&sketch);
    let check = |context: &Context| {
        let stored = context.stored();
        for (of, edge) in &taken {
            assert!(context.apart(&stored, of, edge) < NEAR);
        }
    };
    check(&context);
    context
        .document
        .move_component(&sub, turned(-2.0, Vec3::new(4.0, 4.0, 4.0)))
        .expect("moved");
    context.move_other(turned(2.5, Vec3::new(0.0, 30.0, 0.0)));
    assert!(context.update().is_empty());
    check(&context);
    // Objects of different components are not taken together, nor with one of the part itself.
    let mixed = [taken[0].1.clone(), taken[1].1.clone()];
    let refused = context.take(&sketch, DerivationKind::Convert, &mixed);
    assert!(matches!(refused, Err(AssemblyError::InContextMixed)));
    let own = context.known(
        &context.edited,
        Located::Edge(
            context
                .state(&context.edited)
                .world()
                .edges()
                .iter()
                .next()
                .expect("an edge")
                .0,
        ),
    );
    let (_, own) = own.component_object().expect("of the edited part");
    let refused = context.take(&sketch, DerivationKind::Convert, &[taken[0].1.clone(), own.clone()]);
    assert!(matches!(refused, Err(AssemblyError::InContextMixed)));
    let itself = own.of_component(context.edited.names());
    let refused = context.take(&sketch, DerivationKind::Convert, &[itself]);
    assert!(matches!(refused, Err(AssemblyError::InContextItself)));
}

#[test]
fn a_sketch_on_a_plane_taken_in_context_follows_the_plane_first() {
    let other = (block(20.0, 10.0, 5.0), turned(0.4, Vec3::new(8.0, 3.0, 1.0)));
    let edited = (block(60.0, 60.0, 5.0), turned(-0.3, Vec3::new(-10.0, 0.0, 1.0)));
    let mut context = Context::new(other, edited, None);
    let source = OccurrenceReference {
        path: context.other.clone(),
        reference: Some(face_reference(context.state(&context.other), Vec3::Z)),
    };
    let plane = context
        .document
        .add_in_context_plane(&context.edited, &source)
        .expect("a plane");
    context.document.regenerate();
    let definition = context.definition();
    let mut part = context.part().clone();
    part.update().expect("regenerates");
    let on = Reference::new(part.current(), plane).expect("the plane");
    let (part, at) = with_sketch(part, Some(PlaneChoice::On(on)));
    context.document.set_part(definition, part).expect("a part");
    context.document.regenerate();
    context.at = at;
    let edge = context.edge_at(&context.other, Vec3::new(10.0, 0.0, 5.0));
    let (sketch, created) = context
        .take(&context.opened(), DerivationKind::Convert, std::slice::from_ref(&edge))
        .expect("taken");
    context.finish(&sketch);
    let turn = Transform::from_rotation(Vec3::X, FRAC_PI_2 * 0.7).then(&Transform::from_translation(Vec3::Y * 9.0));
    context.move_other(Pose::new(turn));
    assert!(context.update().is_empty());
    let stored = context.stored();
    assert!(context.apart(&stored, &created[0], &edge) < NEAR);
    // On the plane the edge lies in, its image is as long as it is.
    let ends = positions(&stored, &created[0]);
    assert!((ends[0].dist(ends[1]) - 20.0).abs() < NEAR);
}

#[test]
fn links_go_with_what_holds_them_and_with_the_occurrence_they_were_made_for() {
    let other = (block(20.0, 10.0, 5.0), turned(0.4, Vec3::new(8.0, 3.0, 1.0)));
    let edited = (block(60.0, 60.0, 5.0), Pose::IDENTITY);
    let mut context = Context::new(other, edited, Some(PlaneChoice::Base(BasePlane::Top)));
    let edges = context.edges(&context.other);
    let (sketch, first) = context
        .take(&context.opened(), DerivationKind::Convert, &edges[..3])
        .expect("taken");
    let (sketch, second) = context
        .take(&sketch, DerivationKind::Convert, &edges[3..4])
        .expect("taken");
    context.finish(&sketch);
    let links = |context: &Context| context.document.root_assembly().links().len();
    assert_eq!(links(&context), 4, "one per object");
    let followed = context
        .document
        .followed(context.definition(), &context.stored(), &context.edited);
    assert_eq!(followed[0].sources.len(), 3);
    assert_eq!(followed[0].sources[1].name(), &edges[1]);

    // From another occurrence of the part the sketch opens with everything held.
    let second_place = context
        .document
        .insert_component(
            Incoming::Existing(context.definition()),
            turned(1.0, Vec3::X * 90.0),
            &canonical,
        )
        .expect("inserted");
    context.document.regenerate();
    let there = OccurrencePath::top(second_place.clone());
    let from_there = context
        .document
        .followed(context.definition(), &context.stored(), &there);
    assert!(from_there.is_empty());
    let link_of = |context: &Context, from: &OccurrencePath, sketch: &Sketch| {
        let around = Surroundings::new(&context.document, from).expect("a part");
        around.link_of(sketch.derivation(derivation(sketch, &second[0])))
    };
    let link = |from: Option<&OccurrencePath>| {
        Some(SketchLink {
            component: context.other.clone(),
            from: from.cloned(),
        })
    };
    assert_eq!(link_of(&context, &context.edited, &context.opened()), link(None));
    assert_eq!(
        link_of(&context, &there, &context.stored()),
        link(Some(&context.edited))
    );
    let (here, unchanged) = (context.edited.clone(), context.stored());
    context.edited = there;
    context.finish(&unchanged);
    assert_eq!(links(&context), 4, "an edit from there leaves them alone");
    context.edited = here;

    // The link of a derivation that is broken, or removed with its derivation, goes.
    let break_link = [SketchEdit::HoldDerivation {
        derivation: SketchRef::Name(second[0].clone()),
    }];
    let (broken, _) = context.opened().edit(&break_link).expect("held");
    assert_eq!(link_of(&context, &context.edited, &broken), None);
    let mut alone = Context {
        document: context.document.clone(),
        other: context.other.clone(),
        edited: context.edited.clone(),
        at: context.at,
    };
    alone.finish(&broken);
    assert_eq!(links(&alone), 3);
    let remove = [SketchEdit::RemoveDerivation {
        derivation: SketchRef::Name(first[0].clone()),
    }];
    let (removed, _) = alone.opened().edit(&remove).expect("removed");
    alone.finish(&removed);
    assert_eq!(links(&alone), 0);

    // A part that goes its own way takes its links along; the other occurrence keeps the geometry without them.
    let name = context.edited.first().clone();
    let shared = context.definition();
    let own = context.document.make_independent(&name).expect("independent");
    context.document.regenerate();
    assert!(
        context
            .document
            .root_assembly()
            .links()
            .iter()
            .all(|l| l.definition == own)
    );
    assert_eq!(links(&context), 4);
    context.move_other(turned(1.4, Vec3::new(3.0, 3.0, 1.0)));
    assert!(context.document.update_in_context(shared).expect("a part").is_empty());
    assert!(context.update().is_empty());
    assert!(context.apart(&context.stored(), &second[0], &edges[3]) < NEAR);
    // Another part in its place has none of it.
    let incoming = Incoming::Existing(shared);
    context
        .document
        .replace_definition(&name, incoming, &canonical)
        .expect("replaced");
    assert_eq!(links(&context), 0);
}
