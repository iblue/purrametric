//! The Hollow of bent tubes on a flat bottom past the thickness at which the line between the bottom and an open end of
//! a tube is gone: the walls on both sides of that thickness, and the same walls after an edit there and back. The same
//! tubes with their walls outside, where the rim of the slanted end runs far from the old one.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::FaceIndex;
use pm_face_algorithms::prelude::*;
use pm_features::prelude::*;
use pm_features::{
    BasePlane, CutWithSurfaceFeature, Feature, FilletFeature, FilletSet, HollowFeature, HollowSide, Part, PlaneChoice,
    PlaneDefinition, PlaneFeature, PointChoice, State, TrimKeep, TrimTool,
};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{AtDistance, CornerLoss, MeetingPoint, PROJECTION_TARGET};
use pm_geometry::{CurveEval, Surface, SurfaceEval};
use pm_naming::{Name, Reference, Token};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec3, part_bound};
use pm_oriented_geometry::prelude::*;
use pm_testing::{BugFiles, repository_parts};
use pm_topology::{BodyRef, EdgeRef, FaceId, FaceRef, VertexRef};

/// The part, below `parts/`. Its last feature is the Hollow, with four Faces open.
const PART: &str = "bugs/hollow-2-of-bent-tubes-past-the-line-between-their-bottom-and-an-end";

/// The Faces, Edges and Vertices of the walls with the line between the bottom and the end of the tube inside.
const WITH_THE_LINE: [usize; 3] = [16, 48, 32];

/// Those without it: the line is gone, the inner rim of the end is a ring without a Vertex, and the two curves of the
/// inner bottom and the inner tube meet in one Vertex.
const WITHOUT_THE_LINE: [usize; 3] = [16, 47, 31];

/// The part as read from its file, computed.
fn read() -> Part {
    let file = repository_parts().join(format!("{PART}.part.json"));
    let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-hollow-past-a-line-test"),
        "hollow-past-a-line".to_string(),
    ));
    let opened = pm_api::file::read_part(&content, &pm_font::NoFonts).expect("the part reads");
    let mut part = Part::restore(
        sink,
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply");
    part.regenerate(0)
        .unwrap_or_else(|failure| panic!("{PART} builds: {failure:?}"));
    part
}

/// Gives the last feature of `part`, the Hollow, walls of `thickness` on its side and computes it.
fn rewall(part: &mut Part, thickness: f64) {
    let Some(Feature::Hollow(hollow)) = part.features().last() else {
        panic!("the last feature of {PART} is a Hollow");
    };
    let side = hollow.side();
    rewall_on(part, thickness, side);
}

/// Gives the last feature of `part`, the Hollow, walls of `thickness` on `side` and computes it.
fn rewall_on(part: &mut Part, thickness: f64, side: HollowSide) {
    let last = part.features().len() - 1;
    let Feature::Hollow(hollow) = &part.features()[last] else {
        panic!("the last feature of {PART} is a Hollow");
    };
    let changed = HollowFeature::new(
        hollow.header().name().clone(),
        hollow.faces().to_vec(),
        hollow.bodies().to_vec(),
        thickness,
        side,
    );
    part.replace(last, Feature::Hollow(changed));
    part.update()
        .unwrap_or_else(|failure| panic!("walls of {thickness}: {failure:?}"));
}

/// Whether `face` is the image of a Face that stays closed: an inner wall with the walls inside, an outer one with the
/// walls outside.
fn is_moved(face: FaceRef<'_>) -> bool {
    face.name().to_text().contains("Offset(")
}

/// Calls `f` with the one Body of the last state of `part`.
fn with_body<T>(part: &Part, f: impl FnOnce(BodyRef<'_>) -> T) -> T {
    let state = part.current();
    let &[body] = state.bodies() else {
        panic!("one Body, got {}", state.bodies().len());
    };
    f(state.world().body(body))
}

/// The largest difference of the thickness of a wall from that asked for: ten times the linear resolution, for the
/// tolerance of the offset of a tube and of the Edges on it.
const THICKNESS_TOLERANCE: f64 = 10.0 * LINEAR_RESOLUTION;

/// The parts of an Edge at whose ends the thickness is measured: on the longest Edge of the part a point every 6 mm.
const EDGE_POINTS: usize = 64;

/// The one Vertex of `body` at which two Edges end and no more, and those Edges: there the two curves in which the inner
/// bottom meets the inner tube run on into each other.
fn smooth_vertex(body: BodyRef<'_>) -> (VertexRef<'_>, [EdgeRef<'_>; 2]) {
    let mut found = body.vertices().filter_map(|vertex| {
        let edges: Vec<EdgeRef<'_>> = vertex.edges().collect();
        Some((vertex, <[EdgeRef<'_>; 2]>::try_from(edges).ok()?))
    });
    let (Some(one), None) = (found.next(), found.next()) else {
        panic!("one Vertex with two Edges");
    };
    one
}

/// The unit tangent of `edge` at its end `vertex`.
fn tangent_at(edge: EdgeRef<'_>, vertex: VertexRef<'_>) -> Vec3 {
    let starts = edge.start().is_some_and(|start| start.id() == vertex.id());
    let t = if starts { edge.t0() } else { edge.t1() };
    let along = edge.curve().derivatives(t, 1).at(1);
    along.normalized().expect("an Edge has a tangent at its ends")
}

/// The rings of `body` between an inner wall and an open end.
fn rims(body: BodyRef<'_>) -> Vec<EdgeRef<'_>> {
    let between = |edge: &EdgeRef<'_>| edge.faces().any(is_moved) && !edge.faces().all(is_moved);
    body.edges().filter(|edge| edge.is_ring()).filter(between).collect()
}

/// The Faces of the one solid of `before`, the state before the Hollow, that stay closed: the open ones are the planes
/// across x.
fn closed_faces(before: &State) -> impl Iterator<Item = FaceRef<'_>> {
    let &[solid] = before.bodies() else {
        panic!("one Body before the Hollow");
    };
    let faces = before.world().body(solid).faces();
    faces.filter(|face| face.normal(face.inner_point()).x.abs() < 1.0 - LINEAR_RESOLUTION)
}

/// The volume of the walls of `part` and the area of its moved walls.
fn walls(part: &Part) -> (f64, f64) {
    with_body(part, |body| {
        let volume = body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume;
        let inner = body.faces().filter(|&face| is_moved(face));
        (volume, inner.map(|face| face.area().expect("converges")).sum())
    })
}

/// The Faces, Edges and Vertices of `part` by their names, the Edges with their middles and the Vertices with their
/// Points to the last bit, in an order that depends on nothing else.
fn cells(part: &Part) -> Vec<String> {
    with_body(part, |body| {
        let mut cells: Vec<String> = body.faces().map(|f| format!("Face {}", f.name().to_text())).collect();
        cells.extend(body.edges().map(|e| {
            let middle = e.curve().eval((e.t0() + e.t1()) / 2.0);
            format!("Edge {:?} through {middle:?}", e.name().map(|n| n.to_text()))
        }));
        cells.extend(
            body.vertices()
                .map(|v| format!("Vertex {:?} at {:?}", v.name().map(|n| n.to_text()), v.point())),
        );
        cells.sort();
        cells
    })
}

/// Checks the walls of `part`, `thickness` thick, by what a wall is: every point of the moved walls and of their Edges
/// lies as far as that from the Faces of the solid that stayed closed. The Body has `counts` Faces, Edges and Vertices.
fn check_walls(part: &Part, thickness: f64, counts: [usize; 3]) {
    let before = part.state_after(part.features().len() - 2).expect("computed");
    let closed: Vec<FaceId> = closed_faces(before).map(|face| face.id()).collect();
    let outside = FaceIndex::of_faces(before.world(), closed.clone());
    let holds = |point: Vec3| {
        let (nearest, _) = outside.distance(before.world(), point, 0.0);
        assert!(
            nearest > thickness - THICKNESS_TOLERANCE,
            "{point:?}: {nearest} of {thickness}"
        );
        if nearest < thickness + THICKNESS_TOLERANCE {
            return;
        }
        // The place of the outer Face across the wall lies beyond an Edge of it, at a slanted end or where the
        // next Face cuts it off: its surface is as far off as the wall is thick.
        let across = closed.iter().any(|&face| {
            let face = before.world().face(face);
            let surface = face.surface();
            let near = surface.project(point, face.uv_box()).0;
            let region = surface.domain(Box2::unbounded()).range;
            surface
                .foot(point, near, region, PROJECTION_TARGET)
                .is_ok_and(|foot| (surface.eval(foot.x, foot.y).dist(point) - thickness).abs() < THICKNESS_TOLERANCE)
        });
        assert!(
            across,
            "{point:?}: no Face as far off as {thickness}, the nearest {nearest}"
        );
    };
    with_body(part, |body| {
        assert_eq!(body.world().deep_check(Some(body.id())), vec![], "walls of {thickness}");
        let got = [body.faces().count(), body.edges().count(), body.vertices().count()];
        assert_eq!(got, counts, "walls of {thickness}");
        let moved: Vec<FaceId> = body.faces().filter(|&f| is_moved(f)).map(|f| f.id()).collect();
        assert_eq!(moved.len(), 6, "a moved wall per closed Face");
        let quality = pm_analysis::MeshQuality::new(0.05, 0.2);
        for mesh in body.world().meshes(&moved, quality) {
            mesh.points.iter().for_each(|&point| holds(point));
        }
        // Along every Edge of the moved walls, the two that meet where the line was and the rim of the end among
        // them.
        for edge in body.edges().filter(|edge| edge.faces().any(is_moved)) {
            for place in 0..=EDGE_POINTS {
                holds(edge.curve().eval(part_bound(edge.t0(), edge.t1(), EDGE_POINTS, place)));
            }
        }
    });
}

#[test]
fn walls_past_the_line_between_the_bottom_and_an_end_are_as_thick_everywhere() {
    let mut part = read();
    for (thickness, counts) in [
        (1.0, WITH_THE_LINE),
        (1.55, WITH_THE_LINE),
        (1.6, WITHOUT_THE_LINE),
        (2.0, WITHOUT_THE_LINE),
        (3.0, WITHOUT_THE_LINE),
    ] {
        rewall(&mut part, thickness);
        check_walls(&part, thickness, counts);
        with_body(&part, |body| {
            if counts == WITHOUT_THE_LINE {
                let (vertex, edges) = smooth_vertex(body);
                let [a, b] = edges.map(|edge| tangent_at(edge, vertex));
                assert!(
                    a.cross(b).length() < 1e-5,
                    "the two Edges run on into each other: {a:?}, {b:?}"
                );
                assert_eq!(rims(body).len(), 1, "the end of the tube has a ring for its inner rim");
            }
        });
    }
}

/// The halvings of an interval in [`thickness_without`]: a line of 100 mm to 1e-10 mm.
const HALVINGS: usize = 40;

/// The thickness at which nothing is left of the line in which the plane of `floor`, moved into the solid by the
/// thickness, crosses the plane of `end`, which stays: where the deepest point of that line lies only as deep below the
/// surface of `side` as the floor has moved. Reckoned from that alone, without a corner.
///
/// # Preconditions
/// `line` is the straight Edge between the two planes, and its two ends lie on `side`. The depth has one greatest value
/// along the line, and the line is gone at a thickness below `most`.
fn thickness_without(line: EdgeRef<'_>, [floor, end, side]: [FaceRef<'_>; 3], most: f64) -> f64 {
    let ends = [line.start(), line.end()].map(|vertex| vertex.expect("a line has two ends").point());
    let outward = |face: FaceRef<'_>, at: Vec3| {
        let foot = face
            .surface()
            .project(at, face.surface().domain(Box2::unbounded()).range)
            .0;
        (
            face.surface().eval(foot.x, foot.y),
            face.surface().normal(foot.x, foot.y) * face.facing().normal_sign(),
        )
    };
    let [(_, down), (_, out)] = [floor, end].map(|face| outward(face, ends[0]));
    // In the plane of the end, across the line, by as much as lifts the floor by 1.
    let share = down.dot(out);
    let lift = (out * share - down) * (1.0 / (1.0 - share * share));
    let depth = |thickness: f64, along: f64| {
        let at = ends[0] + (ends[1] - ends[0]) * along + lift * thickness;
        let (foot, normal) = outward(side, at);
        (foot - at).dot(normal)
    };
    let deepest = |thickness: f64| {
        let (mut from, mut to) = (0.0, 1.0);
        // A third is cut off at each step, which is more than half in two of them.
        for _ in 0..2 * HALVINGS {
            let third = (to - from) / 3.0;
            if depth(thickness, from + third) < depth(thickness, to - third) {
                from += third;
            } else {
                to -= third;
            }
        }
        depth(thickness, 0.5 * (from + to))
    };
    let (mut with, mut without) = (0.0, most);
    assert!(deepest(without) < without, "the line is gone at {most}");
    for _ in 0..HALVINGS {
        let middle = 0.5 * (with + without);
        if deepest(middle) > middle {
            with = middle;
        } else {
            without = middle;
        }
    }
    0.5 * (with + without)
}

#[test]
fn both_ends_of_the_line_between_the_bottom_and_an_end_go_where_nothing_is_left_of_it() {
    /// Beyond the thickness at which the line is gone.
    const THICKNESS: f64 = 2.0;
    /// The way of a corner is followed in steps down to a 1024th of it: the end is known to one such step.
    const NEAR: f64 = THICKNESS / 1000.0;
    let part = read();
    let before = part.state_after(part.features().len() - 2).expect("computed");
    let body = before.world().body(before.bodies()[0]);
    let open = |face: FaceRef<'_>| closed_faces(before).all(|closed| closed.id() != face.id());
    let mut gone = Vec::new();
    // Where a round runs into its wall the two have one normal: such a corner has no turn of three normals to follow.
    let sharp = body
        .vertices()
        .filter(|vertex| !vertex.edges().any(|edge| edge.is_smooth()));
    for vertex in sharp {
        let faces: Vec<FaceRef<'_>> = vertex.faces().collect();
        let Ok(faces) = <[FaceRef<'_>; 3]>::try_from(faces) else {
            continue;
        };
        let sides = faces.map(|face| AtDistance {
            surface: face.surface(),
            distance: if open(face) {
                0.0
            } else {
                -THICKNESS * face.facing().normal_sign()
            },
            near: face.surface().project(vertex.point(), face.uv_box()).0,
        });
        if let Err(CornerLoss::Ends { at }) = MeetingPoint::followed_corner(sides, vertex.point()) {
            gone.push((vertex, faces, at * THICKNESS));
        }
    }
    let [(first, faces, _), (second, others, _)] = gone[..] else {
        panic!("the two ends of the line, got {gone:?}");
    };
    let line = first
        .edges()
        .find(|edge| second.edges().any(|other| other.id() == edge.id()))
        .expect("an Edge between the two");
    let plane = |face: &FaceRef<'_>| matches!(face.surface(), Surface::Plane(_));
    let floor = faces
        .iter()
        .find(|face| plane(face) && !open(**face))
        .expect("the bottom");
    let end = faces.iter().find(|face| plane(face) && open(**face)).expect("the end");
    let side = faces.iter().find(|face| !plane(face)).expect("the tube");
    assert!(
        others.iter().any(|face| face.id() == side.id()),
        "one tube at both ends"
    );
    let expected = thickness_without(line, [*floor, *end, *side], THICKNESS);
    for (vertex, _, at) in gone {
        assert!(
            (at - expected).abs() < NEAR,
            "{:?}: {at}, expected {expected}",
            vertex.id()
        );
    }
}

/// The thicknesses at which the walls outside are measured. From 3.6 on, not yet at 3.5, the curve followed for the rim of
/// the slanted end reaches one end of its Edge the other way around the tube before it closes. At 7.5 and at 8 different
/// Faces at a Vertex of the slanted end would find the other of the two points their offsets share.
const OUTSIDE: [f64; 10] = [0.5, 1.0, 2.0, 3.5, 3.6, 5.0, 7.0, 7.5, 8.0, 18.0];

#[test]
fn walls_outside_a_slanted_end_are_as_thick_everywhere() {
    // The new rim of the slanted end leaves the old one by more than twice the thickness between the places at which
    // it is known beforehand.
    let mut part = read();
    for thickness in OUTSIDE {
        rewall_on(&mut part, thickness, HollowSide::Outside);
        check_walls(&part, thickness, WITH_THE_LINE);
    }
}

#[test]
fn the_volume_of_the_walls_outside_is_the_area_of_the_outer_ones_over_the_thickness() {
    let mut part = read();
    let closed: f64 = {
        let before = part.state_after(part.features().len() - 2).expect("computed");
        closed_faces(before).map(|face| face.area().expect("converges")).sum()
    };
    let mut at = |thickness: f64| {
        rewall_on(&mut part, thickness, HollowSide::Outside);
        walls(&part)
    };
    let [middle, whole] = [1.0, 2.0].map(&mut at);
    let by_hand = 2.0 / 6.0 * (closed + 4.0 * middle.1 + whole.1);
    assert!(
        (whole.0 - by_hand).abs() < 1e-5 * whole.0,
        "{} against {by_hand} from {closed}, {} and {}",
        whole.0,
        middle.1,
        whole.1
    );
}

#[test]
fn the_volume_of_the_walls_is_the_area_of_the_inner_ones_over_the_thickness() {
    // The volume of the walls is the integral of the area of the inner ones over the thickness, from the area of the
    // Faces of the solid that stay closed: by the rule of Simpson below and above the thickness of 1.597 at which the
    // line is gone, and by the trapezium across it.
    let mut part = read();
    let closed: f64 = {
        let before = part.state_after(part.features().len() - 2).expect("computed");
        closed_faces(before).map(|face| face.area().expect("converges")).sum()
    };
    let mut at = |thickness: f64| {
        rewall(&mut part, thickness);
        walls(&part)
    };
    let [b, c, d, e, f] = [0.79, 1.58, 1.6, 1.8, 2.0].map(&mut at);
    let simpson = |width: f64, areas: [f64; 3]| width / 6.0 * (areas[0] + 4.0 * areas[1] + areas[2]);
    let by_hand = simpson(1.58, [closed, b.1, c.1]) + 0.02 / 2.0 * (c.1 + d.1) + simpson(0.4, [d.1, e.1, f.1]);
    assert!((f.0 - by_hand).abs() < 1e-5 * f.0, "{} against {by_hand}", f.0);
}

#[test]
fn walls_have_the_same_names_after_an_edit_there_and_back() {
    let mut part = read();
    let thick = cells(&part);
    rewall(&mut part, 1.0);
    let thin = cells(&part);
    rewall(&mut part, 2.0);
    assert_eq!(cells(&part), thick);
    rewall(&mut part, 1.0);
    assert_eq!(cells(&part), thin);
}

/// The reference to the object named `name` in the last state of `part`.
fn reference(part: &Part, name: Name) -> Reference {
    Reference::new(part.current(), name).expect("the object exists")
}

/// Adds `feature` at the end of `part`, computes it and checks the one Body it leaves; its volume.
fn followed_by(part: &mut Part, feature: Feature, what: &str) -> f64 {
    let at = part.insert(feature);
    part.regenerate(at)
        .unwrap_or_else(|failure| panic!("{what}: {failure:?}"));
    with_body(part, |body| {
        assert_eq!(body.world().deep_check(Some(body.id())), vec![], "{what}");
        body.mass_properties(LINEAR_RESOLUTION).expect("converges").volume
    })
}

#[test]
fn a_fillet_runs_along_the_ring_of_the_end_and_over_the_vertex_where_the_line_was() {
    const RADIUS: f64 = 0.5;
    type Chosen = fn(BodyRef<'_>) -> Name;
    let ring: Chosen = |body| rims(body)[0].name().expect("named").clone();
    let over: Chosen = |body| smooth_vertex(body).1[0].name().expect("named").clone();
    for (what, chosen, fills) in [("the ring", ring, false), ("over the smooth Vertex", over, true)] {
        let mut part = read();
        let before = walls(&part).0;
        let target = reference(&part, with_body(&part, chosen));
        let name = part.new_feature_name(Token::Fillet);
        let set = FilletSet {
            targets: vec![target],
            size: RADIUS,
            controls: Vec::new(),
        };
        let after = followed_by(
            &mut part,
            Feature::Fillet(FilletFeature::new(name, vec![set], true)),
            what,
        );
        // The rim of the end is a convex Edge, and the Edges between the inner bottom and the inner tube are concave.
        assert_eq!(after > before, fills, "{what}: {after} against {before}");
    }
}

#[test]
fn a_cut_through_the_vertex_where_the_line_was_parts_the_walls() {
    // The planes across y and across x through the Vertex: the one crosses both Edges there, the other touches them.
    for base in [BasePlane::Front, BasePlane::Right] {
        let mut kept = 0.0;
        let mut whole = 0.0;
        for keep in [TrimKeep::Front, TrimKeep::Behind] {
            let mut part = read();
            whole = walls(&part).0;
            let vertex = with_body(&part, |body| smooth_vertex(body).0.name().expect("named").clone());
            let target = with_body(&part, |body| body.name().clone());
            let through = PlaneDefinition::ThroughPoint {
                base: PlaneChoice::Base(base),
                point: PointChoice::On(reference(&part, vertex)),
            };
            let plane = part.new_feature_name(Token::Plane);
            followed_by(
                &mut part,
                Feature::Plane(PlaneFeature::new(plane.clone(), through, false)),
                "the plane",
            );
            let tool = TrimTool::Plane(PlaneChoice::On(reference(&part, plane)));
            let targets = vec![reference(&part, target)];
            let name = part.new_feature_name(Token::CutWithSurface);
            let at = part.insert(Feature::CutWithSurface(CutWithSurfaceFeature::new(
                name, targets, tool, keep,
            )));
            part.regenerate(at)
                .unwrap_or_else(|failure| panic!("{base:?} {keep:?}: {failure:?}"));
            let state = part.current();
            assert_eq!(state.world().deep_check(None), vec![], "{base:?} {keep:?}");
            // The walls may fall apart into several pieces on one side of the plane.
            kept += state
                .bodies()
                .iter()
                .map(|&id| {
                    state
                        .world()
                        .body(id)
                        .mass_properties(LINEAR_RESOLUTION)
                        .expect("converges")
                        .volume
                })
                .sum::<f64>();
        }
        assert!((kept - whole).abs() < 1e-6 * whole, "{base:?}: {kept} of {whole}");
    }
}
