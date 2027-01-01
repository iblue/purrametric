//! The steps of the raw offset over the edges beside a face that takes no part ([`stepped_edges`], [`stand`]).
//!
//! A face turned inside out by its distance has no image, but it sweeps a wall: up to the centres about which it bends.
//! Where it goes on smoothly into a face that stays, these centres lie on the normals over the edge between the two,
//! and the wall ends on them, as at a step between two images. So a step stands over that edge, from the edge itself up
//! to the distance. Which part of it bounds the result follows from the choice: the part up to the centres, where no
//! other image passes. Beside a face that moves there is none: its image goes on past the face turned inside out.

use pm_analysis::prelude::*;
use pm_geometry::{Curve, CurveEval, Line, PCurveEval};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, compare_exact, exceeds_local_tolerance, larger_tolerance};
use pm_topology::{EdgeId, FaceId, ShellId, VertexId, World};
use std::cmp::Ordering;
use std::collections::BTreeMap;

use super::super::super::edge::image;
use super::super::super::kind::{EdgeKind, kind_along};
use super::super::super::moving::Moving;
use super::super::super::needed::{Needed, face_plan};
use super::super::super::rim::goes_outward;
use super::super::super::{FaceImage, SkinCell, SkinFace};
use super::super::{Moved, Unarranged};
use super::Builder;
use super::sheet::Sheet;
use crate::ruled::{Run, SideFace, SideImage};

/// The edges of the solid over which a step stands though only one of their faces takes part (is one of `taking`), each
/// with the distance up to which it does, positive towards the side the face faces: the smooth ones between a face that
/// stays and one turned inside out.
///
/// # Cost
/// [`kind_along`] per edge between a face that stays and one that takes no part.
pub(super) fn stepped_edges(world: &World, moved: &Moved, taking: &BTreeMap<FaceId, usize>) -> BTreeMap<EdgeId, f64> {
    let stays = |k: usize| goes_outward(moved.moving[k].distance).is_none();
    let mut steps = BTreeMap::new();
    for (&face, _) in taking.iter().filter(|&(_, &k)| stays(k)) {
        for lane in world.face(face).lanes() {
            let across = lane.partner().map(|other| other.face().id());
            let Some(across) = across.filter(|across| !taking.contains_key(across)) else {
                continue;
            };
            if kind_along(lane.edge(), &moved.index, &moved.moving) != Some(EdgeKind::Sharp) {
                steps.insert(lane.edge().id(), moved.moving[moved.index[&across]].distance);
            }
        }
    }
    steps
}

/// What stands over a vertex of a sheet: the vertex at the distance of the steps there, and the edge up to it, a line
/// that begins at the vertex of the sheet. The steps on both sides of the vertex share them.
#[derive(Clone, Copy)]
struct Rise {
    top: VertexId,
    line: EdgeId,
}

/// The edge over which a step ends: its curve over its range, and how far it may lie from the distance.
struct Top {
    curve: Curve,
    range: (f64, f64),
    deviation: f64,
}

/// Adds the steps over the edges of `sheet`, a sheet of faces that stay, that have one ([`stepped_edges`]) to its shell
/// `shell`. With what each of them is.
///
/// # Preconditions
/// The sheet lives in `world`.
///
/// # Errors
/// [`Unarranged::NoImage`] with the face beside a step that is no face: whose edge has no image at its distance, or
/// closes in a corner, or whose boundary crosses itself.
///
/// # Cost
/// Per step the image of the edge, its side face ([`SideFace::plan`]) and a check of that.
pub(super) fn stand(
    builder: &Builder<'_>,
    world: &mut World,
    sheet: &Sheet,
    shell: ShellId,
) -> Result<Vec<(FaceId, SkinFace)>, Unarranged> {
    let origin: BTreeMap<FaceId, FaceId> = sheet.faces.iter().map(|&(face, new)| (new, face)).collect();
    let mut rises: BTreeMap<VertexId, Rise> = BTreeMap::new();
    let mut made = Vec::new();
    for (&base, &edge) in &sheet.edges {
        let Some(&distance) = builder.steps.get(&edge) else {
            continue;
        };
        let lane = world
            .edge(base)
            .lanes()
            .next()
            .expect("an edge of a sheet bounds a face of it");
        let face = origin[&lane.face().id()];
        let no_image = Unarranged::NoImage(face);
        let top = top_of(world, base, distance).ok_or(no_image.clone())?;
        let name = (builder.name)(SkinCell::Step(edge, builder.read.edge(edge).name()));
        let new = one_step(world, shell, base, distance, &top, name, &mut rises).ok_or(no_image)?;
        made.push((new, SkinFace::Step(edge)));
    }
    Ok(made)
}

/// The edge over which the step over `base`, an edge of a sheet, ends at the distance `distance`: the points at the
/// distance on the normals of the face. None where that has no surface at the distance.
fn top_of(world: &World, base: EdgeId, distance: f64) -> Option<Top> {
    let edge = world.edge(base);
    let lane = edge.lanes().next()?;
    let range = (edge.t0(), edge.t1());
    let moving = Moving::of(lane.face(), &FaceImage::offset(distance));
    let needed = Needed::over(lane.pcurve().bounding_box(range.0, range.1));
    let plan = face_plan(lane.face().id(), &moving, &needed).ok()?;
    let (curve, off) = image(
        edge.curve(),
        range,
        &moving.surface,
        &plan,
        &plan.carried(lane.pcurve()),
    );
    Some(Top {
        curve,
        range,
        deviation: larger_tolerance(off, plan.deviation),
    })
}

/// The step over the edge `base` of a sheet up to `top` at the distance `distance`, a new face of `shell` with the name
/// `name`, whose normal points out of the result. None where it is no face.
fn one_step(
    world: &mut World,
    shell: ShellId,
    base: EdgeId,
    distance: f64,
    top: &Top,
    name: Name,
    rises: &mut BTreeMap<VertexId, Rise>,
) -> Option<FaceId> {
    let edge = world.edge(base);
    let lane = edge.lanes().next()?;
    let is_in_front = compare_exact(distance, 0.0, "a distance as given, whose sign is the side") == Ordering::Greater;
    let on_base = SideImage::keeping(edge.curve(), (edge.t0(), edge.t1()));
    let on_top = SideImage::keeping(&top.curve, top.range);
    let images = if is_in_front {
        [on_top, on_base]
    } else {
        [on_base, on_top]
    };
    let side = SideFace::plan(lane, images, |vertex, _| {
        let is_start = edge.start().is_some_and(|start| start.id() == vertex);
        let tol = edge.world().vertex(vertex).tolerance();
        let [in_front, behind] = images.map(|image| {
            (
                image.curve.eval(if is_start { image.range.0 } else { image.range.1 }),
                tol,
            )
        });
        Some(vec![Run::straight(vertex, behind, in_front)?])
    })
    .ok()?;
    // It faces away from the face beside it. So does the result where the wall on the other side ends at it and is
    // taken away from the solid; the other way round where the wall is added.
    let side = if is_in_front { side.turned() } else { side };
    let tol = [edge.tolerance(), top.deviation, side.deviation]
        .into_iter()
        .fold(LINEAR_RESOLUTION, larger_tolerance);
    let ends = edge.ends();
    let mut above = [None, None];
    for end in 0..2 {
        let Some(below) = ends[end] else {
            continue;
        };
        // Along an edge that closes in its vertex the step is a band without a line.
        let is_band = ends[0] == ends[1];
        above[end] = match rises.get(&below) {
            Some(rise) => {
                // The step beside it stood first. The line lies on both, on each within the tolerance of that one.
                world.edge_mut(rise.line).raise_tol(tol);
                Some(rise.top)
            }
            None if is_band && end == 1 => above[0],
            None => {
                let at = top.curve.eval([top.range.0, top.range.1][end]);
                let top = world.add_vertex(at, Some(tol), None);
                if !is_band {
                    let [from, to] = if is_in_front { [below, top] } else { [top, below] };
                    let (line, length) = Line::from_to(world.vertex(from).point(), world.vertex(to).point())?;
                    let line = Curve::Line(line);
                    let line = world.add_edge(line, 0.0, length, Some(from), Some(to), Some(tol), None);
                    rises.insert(below, Rise { top, line });
                }
                Some(top)
            }
        };
    }
    let [start, end] = above;
    let over = world.add_edge(top.curve.clone(), top.range.0, top.range.1, start, end, Some(tol), None);
    for vertex in ends.into_iter().chain(above).flatten() {
        let deviation = world.vertex(vertex).deviation();
        if exceeds_local_tolerance(larger_tolerance(deviation, tol)) {
            return None;
        }
        world.vertex_mut(vertex).raise_tol(deviation);
    }
    let edges = if is_in_front {
        [[over], [base]]
    } else {
        [[base], [over]]
    };
    let new = side.build(
        world,
        shell,
        name,
        edges.each_ref().map(<[_; 1]>::as_slice),
        |_, vertex| rises[&vertex].line,
    );
    world.check_faces(&[new]).is_empty().then_some(new)
}

#[cfg(test)]
mod tests {
    use pm_naming::Token;
    use pm_numerics::Vec3;

    use super::*;
    use crate::loft::tests::{polygon, sheet};

    #[test]
    fn the_line_that_two_steps_share_holds_what_the_coarser_of_them_is_known_to() {
        // The square [0, 10]² with steps of 2 over two sides that meet in (10, 0, 0). The edge over one of them is
        // known to 10⁻⁴ mm only: over the side whose step stands first, then over the other one.
        for coarse in 0..2 {
            let mut world = World::new();
            let square = polygon(&[(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)], 0.0);
            let body = sheet(&mut world, &[square], 0.0, false);
            let shell = world.body(body).shells().next().expect("a shell").id();
            let between = |world: &World, ends: [Vec3; 2]| {
                let is_there = |edge: &pm_topology::EdgeRef<'_>| {
                    ends.iter()
                        .all(|&end| edge.vertices().any(|vertex| vertex.point().dist(end) < 1e-9))
                };
                world.body(body).edges().find(is_there).expect("a side").id()
            };
            let corner = Vec3::new(10.0, 0.0, 0.0);
            let sides = [Vec3::ZERO, Vec3::new(10.0, 10.0, 0.0)].map(|far| between(&world, [corner, far]));
            let mut rises = BTreeMap::new();
            for (k, base) in sides.into_iter().enumerate() {
                let mut top = top_of(&world, base, 2.0).expect("a plane has an offset");
                if k == coarse {
                    top.deviation = 1e-4;
                }
                let name = Name::numbered(None, Token::Side, k as u32);
                one_step(&mut world, shell, base, 2.0, &top, name, &mut rises).expect("a step");
            }
            let shared = world
                .vertices()
                .iter()
                .map(|(vertex, _)| vertex)
                .find(|&vertex| world.vertex(vertex).point().dist(corner) < 1e-9)
                .expect("the corner");
            let line = world.edge(rises[&shared].line);
            assert_eq!(line.lanes().count(), 2, "both steps end at the line");
            assert_eq!(line.tolerance(), 1e-4, "the coarse step stands as number {coarse}");
        }
    }
}
