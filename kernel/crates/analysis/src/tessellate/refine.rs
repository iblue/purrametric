//! The refinement of the triangulation of a face: the points for the quality and for the shape, and the halvings of
//! the rim.
//!
//! The refinement looks at every triangle the triangulation changed and decides by one table:
//!
//! - A triangle that misses the quality gets a point at the middle of its side that misses the quality most; if none
//!   of its sides does, of its longest side. A side inside the face gets the point; a side of the rim is halved.
//! - A free triangle that is not well shaped and is wider than the chord gets a point off the middle of its shortest
//!   side, on the perpendicular bisector: the centre of its circle, or nearer where the new triangle on the shortest
//!   side then has exactly the bound; all in the chart of the steps, where the triangulation is Delaunay and the
//!   point of a triangle lies near it. The point is put where it lies inside the face in the way of no side of the
//!   rim; where it lies on or beyond a side of the rim, or in the way of one, that side is halved.
//!
//! A point is in the way of a side of the rim if it would make with that side a triangle that nothing can mend: it
//! sees the side at more than a right angle and one of its ends at less than the bound above the side. A side of the
//! mesh (along a pole, along the end of the surface) is halved at once; a side on a lane is halved through its edge,
//! for every face at it: the refinement names it ([`Mesher::refine`]) and goes on with its other triangles, and its
//! owner leads it through the new sample when the edge has it ([`Mesher::bend`]). A side no longer than twice the
//! chord is not halved for the shape.
//!
//! The rim comes first: before any triangle is looked at, every side of the rim meets the quality, a side on a lane
//! by the samples its face asks of its edge before it is triangulated, a side of the mesh by its halvings
//! ([`Mesher::new`]). Then the triangles that miss the quality, the longest side in space first; then the triangles
//! that are not well shaped, the shortest side first; equal ones by the number of the triangle. The mesh is a function
//! of the face and its samples.
//!
//! A triangle is well shaped if none of its angles in the chart of true angles is below the bound, arctan(1/2); where
//! the steps of the two directions differ, once the direction of the longer step is compressed by some factor between
//! the ratio of the steps and 1 ([`Lay::compressed`]). A triangle is forced, and left as it is, where its smallest
//! angle lies between two sides of the rim that are no more than twice as long as each other, where it is narrower
//! than the chord, and on a side of the rim no longer than twice the chord that stands in the way.

use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

use pm_geometric_algorithms::{Polygon, Sheet, Side, Triangulation, TriangulationError, Walk};
use pm_geometry::{ParameterAxis, Surface, SurfaceEval, periods_between, representative_from};
use pm_numerics::{
    Box2, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, equal_exact, larger_exact, largest_exact, orient, sqrt,
    total_order_key,
};

use super::handler::{Handler, side_error};
use super::lattice::{Row, Rows};
use super::lay::Lay;
use super::rim::{Chain, RimPoint, RimSide};
use super::{Corner, MESH_MAX_POINTS, Meshed, Patch, beyond_chord, misses_quality, same_uv};
use crate::mesh::MeshQuality;

/// The tangent of the bound of the shape: no free triangle keeps an angle below arctan(1/2) ≈ 26.57°, the bound of
/// Chew's second algorithm, the strictest for which the refinement of a plane region is known to end. A smallest
/// angle at the bound is a stretch (longest side over the height on it) of 4.
const BOUND_TANGENT: f64 = 0.5;

/// The largest square of the product of the two longer sides of a well shaped triangle over the square of twice its
/// area: 1 / sin² of the bound, 5 for arctan(1/2). The sine of the smallest angle, which lies between the two longer
/// sides, is twice the area over their product. Depends on [`BOUND_TANGENT`].
const SHAPE_BOUND: f64 = 5.0;

/// How far off the middle of a side the point lies from which the side is seen at the bound, in halves of the side:
/// 1 / tan of half the bound, 2 + √5 for arctan(1/2). The triangle of the side and that point has exactly the bound
/// as its smallest angle. Depends on [`BOUND_TANGENT`].
const OFF_CENTRE_REACH: f64 = 4.236_067_977_499_79;

/// How near to a point of the mesh a point of a lattice may come, in distances of the points of its row: the base of
/// the triangle with two sides of that distance and the bound between them, 2·sin of half the bound. Nearer, the
/// triangle of the two points and a neighbour in the row had an angle below the bound. Depends on [`BOUND_TANGENT`].
const LATTICE_CLEARANCE: f64 = 0.459_505_841_994_539;

/// How many times the chord a side of the rim is long at most that is not halved for the shape: its halves were
/// shorter than the chord, below what the quality resolves.
const SHAPE_FLOOR: f64 = 2.0;

/// How many times as long as the other one of the two sides of the rim at a corner may be before it is halved: up to
/// there the triangle in the corner is as well shaped as the corner allows.
const CORNER_RATIO: f64 = 2.0;

/// A triangle waiting to be looked at: the larger key first, then the smaller number.
///
/// Ordered by its fields in their order, all integers, so that the heap compares without floating point.
#[derive(PartialEq, Eq, PartialOrd, Ord)]
struct Waiting {
    key: i64,
    triangle: Reverse<u32>,
    version: u32,
}

/// A triangle that is not well shaped waiting for its turn: the shortest side first, then the smaller number. As
/// [`Waiting`], with the key reversed.
#[derive(PartialEq, Eq, PartialOrd, Ord)]
struct Misshapen {
    key: Reverse<i64>,
    triangle: Reverse<u32>,
    version: u32,
}

/// What became of a side that was to be halved.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Halved {
    /// The side is halved: the triangulation changed.
    Done,
    /// The side lies on a lane, and its halving is asked of its owner.
    Asked,
    /// The side stays as it is: too short to be halved for the shape, or without a middle between its ends.
    Left,
}

/// Where a vertex the triangulation just made lies.
#[derive(Clone, Copy)]
enum Placed {
    /// Inside the face, or on a side inside it.
    Inside,
    /// On a lane, at the (u, v) of its sample.
    OnLane(Vec2),
    /// On the side of the mesh between two vertices of the rim.
    OnMeshSide(u32, u32),
}

/// A triangle as the refinement looks at it: its number, its vertices, its corners placed on their sheets, and
/// which of its corners lie on a pole.
struct View {
    triangle: u32,
    vertices: [u32; 3],
    corners: [Corner; 3],
    on_pole: [bool; 3],
}

/// The triangulation of a face or of a rectangle of a surface with what the refinement keeps of it (see the module).
///
/// Invariant: `uvs`, `points`, `normals`, `rim` and `poles` have one entry per vertex of `tri`, and an entry once
/// there stays; a (u, v) lies in the first period of every direction in which the face closes; every triangle changed
/// since it was looked at waits once: in `coarse`, or, on a surface every triangle of which meets the quality
/// ([`Handler::MEETS_ALWAYS`]), in `thin` if it is to be refined for its shape. Established by [`Mesher::new`] and
/// kept by its methods.
///
/// # Cost
/// Per point of the mesh its (u, v), point and normal and about two triangles, each with the errors of its sides.
pub(crate) struct Mesher<M: Meshed, H: Handler> {
    on: M,
    handler: H,
    quality: MeshQuality,
    lay: Lay,
    tri: Triangulation,
    uvs: Vec<Vec2>,
    points: Vec<Vec3>,
    normals: Vec<Vec3>,
    /// Per vertex: a point of the rim.
    rim: Vec<bool>,
    /// Per vertex on a pole: the pole, as its index among the poles of the surface, and the coordinate that says
    /// nothing there ([`Surface::pole_at`]).
    poles: Vec<Option<(usize, ParameterAxis)>>,
    /// The triangles to look at, the longest side in space first.
    coarse: BinaryHeap<Waiting>,
    /// The triangles that are not well shaped, the shortest side first.
    thin: BinaryHeap<Misshapen>,
    /// The sides on lanes asked to be halved since the last call of [`Mesher::refine`]: from a vertex to a vertex on
    /// a sheet against it.
    asked: Vec<(u32, u32, Sheet)>,
    /// The triangles that wait for a side on a lane to be halved, each with its version.
    held: Vec<(u32, u32)>,
    cavity: Vec<(u32, Sheet)>,
    /// False while the triangulation is begun (the rim, the lattice, the halvings of the sides of the mesh): no
    /// triangle waits then, and all of them wait once when it is done.
    begun: bool,
    complete: bool,
}

impl<M: Meshed, H: Handler> Mesher<M, H> {
    /// The triangulation of the rim `chains` in the lay `lay`, with the points of the lattice of the handler, every
    /// triangle waiting to be looked at.
    ///
    /// # Preconditions
    /// The chains are those of a rim of `on` whose lay is `lay`; a face that closes along both directions without a
    /// chain is the whole of its surface.
    ///
    /// # Errors
    /// As for [`Triangulation::closing`]: the chains cross, or bound no region.
    ///
    /// # Cost
    /// O(points of the rim · log) for the triangulation, one evaluation per point of the rim, and the lattice: per
    /// point a way from its neighbour in the row and one evaluation.
    pub(crate) fn new(
        on: M,
        handler: H,
        quality: MeshQuality,
        lay: Lay,
        chains: &[Chain],
    ) -> Result<Mesher<M, H>, TriangulationError> {
        Mesher::begin(on, handler, quality, lay, chains, true)
    }

    /// [`Mesher::new`] with the triangulation found by search also where the rim is a strip of rows: the general
    /// case, which the strip built row by row is tested against.
    #[cfg(test)]
    pub(crate) fn by_search(
        on: M,
        handler: H,
        quality: MeshQuality,
        lay: Lay,
        chains: &[Chain],
    ) -> Result<Mesher<M, H>, TriangulationError> {
        Mesher::begin(on, handler, quality, lay, chains, false)
    }

    /// [`Mesher::new`]; with `strips` a rim that is a strip of rows is triangulated row by row.
    fn begin(
        on: M,
        handler: H,
        quality: MeshQuality,
        lay: Lay,
        chains: &[Chain],
        strips: bool,
    ) -> Result<Mesher<M, H>, TriangulationError> {
        // A lattice of more points than a mesh may have is not laid: the refinement, which takes the coarsest
        // triangles first, then gives the evenest mesh that many points allow.
        let on_rim: usize = chains.iter().map(|chain| chain.points.len()).sum();
        let rows = handler.rows(&lay, quality).filter(|rows| {
            let closes = lay.uv_periods()[rows.along].is_some();
            rows.fits(lay.region(), closes, MESH_MAX_POINTS.saturating_sub(on_rim))
        });
        // A row around a period begins at the first point of the rim, so that the mesh does not turn with the
        // parametrization.
        let first = rows.as_ref().map(|rows| {
            let from = lay.region().min.component(rows.along);
            let at = chains
                .iter()
                .find_map(|chain| chain.points.first())
                .map_or(from, |point| point.uv.component(rows.along));
            // In the period of the face, on whichever sheet the rim begins.
            lay.uv_periods()[rows.along].map_or(at, |period| representative_from(at, from, period))
        });
        let (tri, uvs, rim, by_rows) = triangulate(on.surface(), &lay, chains, rows.as_ref().zip(first), strips)?;
        let count = uvs.len();
        let poles: Vec<_> = uvs
            .iter()
            .map(|&uv| on.surface().pole_at(uv, LINEAR_RESOLUTION))
            .collect();
        let mut points = Vec::with_capacity(count);
        let mut normals = Vec::with_capacity(count);
        for (&uv, pole) in uvs.iter().zip(&poles) {
            let (point, normal) = on.place_vertex(uv, pole.is_some());
            points.push(point);
            normals.push(normal);
        }
        let mut mesher = Mesher {
            on,
            handler,
            quality,
            lay,
            tri,
            uvs,
            points,
            normals,
            rim,
            poles,
            coarse: BinaryHeap::new(),
            thin: BinaryHeap::new(),
            asked: Vec::new(),
            held: Vec::new(),
            cavity: Vec::new(),
            begun: false,
            complete: true,
        };
        if let (Some(rows), Some(first), false) = (&rows, first, by_rows) {
            mesher.put_lattice(rows, first);
        }
        mesher.refine_rim();
        // Every triangle waits once.
        mesher.begun = true;
        let all: Vec<u32> = mesher.tri.triangles().collect();
        for t in all {
            mesher.wait(t);
        }
        Ok(mesher)
    }

    /// The triangulation.
    pub(crate) fn triangulation(&self) -> &Triangulation {
        &self.tri
    }

    /// The lay of the face.
    pub(crate) fn lay(&self) -> &Lay {
        &self.lay
    }

    /// The (u, v) of every vertex, in the first period of every direction in which the face closes.
    pub(crate) fn uvs(&self) -> &[Vec2] {
        &self.uvs
    }

    /// The point of every vertex.
    pub(crate) fn points(&self) -> &[Vec3] {
        &self.points
    }

    /// The normal at every vertex.
    pub(crate) fn normals(&self) -> &[Vec3] {
        &self.normals
    }

    /// Per vertex the pole of the surface it lies on, as the index of the pole.
    pub(crate) fn poles(&self) -> impl Iterator<Item = Option<usize>> + '_ {
        self.poles.iter().map(|pole| pole.map(|(index, _)| index))
    }

    /// False if the refinement stopped at the most points a mesh may have with a triangle still missing the quality.
    pub(crate) fn complete(&self) -> bool {
        self.complete
    }

    /// Refines until no triangle is left to look at: every triangle then meets the quality and every free triangle
    /// is well shaped, but for those that wait for a side on a lane to be halved. Returns those sides, each once,
    /// from a vertex to a vertex on a sheet against it, in the order asked; the refinement goes on when its owner
    /// has led them through their new samples ([`Mesher::bend`]) and calls this again.
    ///
    /// # Cost
    /// O(points · log points); per point, side and triangle a closed form or one evaluation of the surface.
    pub(crate) fn refine(&mut self) -> Vec<(u32, u32, Sheet)> {
        loop {
            if let Some(Waiting {
                triangle: Reverse(t),
                version,
                ..
            }) = self.coarse.pop()
            {
                if self.is_current(t, version) {
                    self.look(t);
                }
                continue;
            }
            let Some(Misshapen {
                triangle: Reverse(t),
                version,
                ..
            }) = self.thin.pop()
            else {
                break;
            };
            if self.is_current(t, version) {
                self.shape(t);
            }
        }
        let mut asked = std::mem::take(&mut self.asked);
        let mut seen = std::collections::BTreeSet::new();
        asked.retain(|side| seen.insert(*side));
        asked
    }

    /// Leads the side on a lane from the vertex `from` to the vertex `to`, which lies on the sheet `sheet` against
    /// `from`, through the new sample of its edge at `uv` (on any sheet), and lets the triangles look again that
    /// waited for a halving. Returns the vertex of the sample and its sheet against `from`.
    ///
    /// A point of the mesh that lies between the side and the lane, where the lane runs inside the side, lies beyond
    /// the face from then on and is left out of its mesh.
    ///
    /// # Preconditions
    /// The side is a side of the rim on a lane, or was until another lane at the same place of the face led it through
    /// the same sample; `uv` is the point of the lane at a parameter between its ends.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] if the sample lies beyond another side of the rim, or a point of the mesh on
    /// one of the two new sides: the loops of the face lie closer than the chord of its edges. The mesher must not be
    /// used after that.
    ///
    /// # Cost
    /// As [`Triangulation::bend_side`], and one evaluation.
    pub(crate) fn bend(
        &mut self,
        from: u32,
        to: u32,
        sheet: Sheet,
        uv: Vec2,
    ) -> Result<(u32, Sheet), TriangulationError> {
        let Some((t, i)) = self.tri.rim_side_between(from, to, sheet) else {
            // Another lane of the same edge at the same place of the face (a slit, whose loop runs out along the edge
            // and back) has led the side through this sample already: the sample is the point it made.
            return Ok(self
                .tri
                .rim_sides_from(from)
                .find(|&(end, _)| {
                    let there = self.uvs[end as usize];
                    same_uv(self.next_to(uv, there), there)
                })
                .expect("a side on a lane is a side of the rim until it is led through its sample"));
        };
        // The sample on the sheet next to the start of the side.
        let start = self.tri.placed(t)[(i + 1) % 3];
        let near = self.next_to(uv, self.lay.to_uv(start));
        let (v, on_sheet) = self.tri.bend_side(t, i, self.lay.to_plane(near))?;
        // The (u, v) of the lane, moved into the period of the vertex.
        let inner = self.next_to(uv, self.lay.to_uv(self.tri.point(v)));
        self.take(v, Placed::OnLane(inner));
        let held = std::mem::take(&mut self.held);
        for (t, version) in held {
            if self.is_current(t, version) {
                self.wait(t);
            }
        }
        Ok((v, on_sheet))
    }

    /// Halves every side of the mesh on the rim (along a pole, along the end of the surface) that misses the quality,
    /// and its halves, until each meets it: the rim comes before the triangles. A side on a lane meets the quality
    /// of its face by the samples of its edge before the face is triangulated; a side of the mesh is halved here,
    /// after the lattice has put the ends of its rows on it.
    ///
    /// A side along a pole is one point of the surface and has no length; its ends are the pole seen from two
    /// directions, and it misses the quality where the normals of the surface there differ by more than the angle
    /// ([`Mesher::turn_along_pole`]). About the pole of a sphere they are one normal; about the apex of a cone the
    /// points on the pole come as close as the normal turns.
    ///
    /// Without it a side of the rim that misses the quality stays as long as its triangle has a side that misses it
    /// more, and has one for ever: the middles of the sides from its ends to the third corner come nearer and nearer
    /// to it, and none of them lies on it.
    ///
    /// # Cost
    /// One look at every triangle with a side of the mesh, and per halving at those it made.
    fn refine_rim(&mut self) {
        let mut waiting: Vec<u32> = self.tri.triangles().collect();
        while let Some(t) = waiting.pop() {
            if self.is_full() {
                return;
            }
            if !self.tri.contains(t) {
                continue;
            }
            let view = self.view(t);
            let mut missing = None;
            for i in 0..3 {
                if self.tri.side(t, i) != Side::Splittable {
                    continue;
                }
                let (x, y) = Triangulation::side_ends(view.vertices, i);
                let misses = if self.is_along_a_pole(x, y) {
                    misses_quality(self.turn_along_pole(x, y))
                } else {
                    Mesher::<M, H>::has_middle(&view, i) && misses_quality(self.side_error(&view, i))
                };
                if misses {
                    missing = Some(i);
                    break;
                }
            }
            if let Some(i) = missing
                && self.halve(t, i, false) == Halved::Done
            {
                waiting.extend_from_slice(self.tri.changed());
            }
        }
    }

    /// `uv` moved by whole periods of the surface next to `near`.
    fn next_to(&self, uv: Vec2, near: Vec2) -> Vec2 {
        let (pu, pv) = self.on.surface().periods();
        let by = |from: f64, to: f64, period: Option<f64>| period.map_or(0.0, |p| periods_between(from, to, p) * p);
        Vec2::new(uv.x + by(uv.x, near.x, pu), uv.y + by(uv.y, near.y, pv))
    }

    /// True if triangle `t` is still there as it was at `version`.
    fn is_current(&self, t: u32, version: u32) -> bool {
        self.tri.contains(t) && self.tri.version(t) == version
    }

    /// True if the mesh has the most points it may have.
    fn is_full(&self) -> bool {
        self.points.len() >= MESH_MAX_POINTS
    }

    /// Lets triangle `t` wait to be looked at, the longest side in space first. On a surface every triangle of which
    /// meets the quality nothing is looked at: the triangle waits for its shape at once, if it is to be refined for
    /// it.
    fn wait(&mut self, t: u32) {
        if H::MEETS_ALWAYS {
            self.wait_for_shape(t);
            return;
        }
        let c = self.tri.corners(t);
        let longest = largest_exact(
            (0..3).map(|i| {
                let (a, b) = Triangulation::side_ends(c, i);
                self.points[a as usize].dist(self.points[b as usize])
            }),
            0.0,
            "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
        );
        self.coarse.push(Waiting {
            key: total_order_key(longest),
            triangle: Reverse(t),
            version: self.tri.version(t),
        });
    }

    /// Lets the triangles of the last insertion that are still there wait to be looked at, each once: the
    /// triangulation lists a number as often as the insertion wrote it. Nothing waits while the triangulation is
    /// begun.
    ///
    /// # Cost
    /// O(triangles the insertion wrote · their number), a few.
    fn wait_changed(&mut self) {
        if !self.begun {
            return;
        }
        for k in 0..self.tri.changed().len() {
            let t = self.tri.changed()[k];
            if self.tri.contains(t) && !self.tri.changed()[..k].contains(&t) {
                self.wait(t);
            }
        }
    }

    /// Takes the vertex `v` just made by the triangulation, which lies as `placed` says: its (u, v), its point and
    /// normal, and lets the triangles the insertion changed wait.
    ///
    /// The (u, v) of a vertex is that of its point in the chart, but for two kinds of vertices. One on a lane has the
    /// (u, v) of its sample. One on a side of the mesh keeps the coordinate that side lies at: a side of the mesh lies
    /// along a parameter line (a pole, the end of the surface), and the chart gives that coordinate back only to its
    /// rounding, beyond the line as often as before it. Beyond a pole the normal of the surface points the other way,
    /// and beyond the end of a surface it is not evaluated.
    fn take(&mut self, v: u32, placed: Placed) {
        assert_eq!(
            v as usize,
            self.uvs.len(),
            "the triangulation numbers its vertices in order"
        );
        let in_chart = self.lay.to_uv(self.tri.point(v));
        let uv = match placed {
            Placed::Inside => in_chart,
            Placed::OnLane(uv) => uv,
            Placed::OnMeshSide(x, y) => {
                let (a, b) = (self.uvs[x as usize], self.uvs[y as usize]);
                // Along a pole the coordinate that contracts there says nothing; the other one is that of the pole.
                let across_pole = match (self.poles[x as usize], self.poles[y as usize]) {
                    (Some((one, axis)), Some((other, _))) if one == other => Some(1 - axis.index()),
                    _ => None,
                };
                let mut uv = in_chart;
                for d in 0..2 {
                    let shared = equal_exact(
                        &a.component(d),
                        &b.component(d),
                        "a coordinate of the two ends of a side of the mesh, the same number where the side lies along \
                         a parameter line",
                    );
                    if shared || across_pole == Some(d) {
                        uv = uv.with_component(d, a.component(d));
                    }
                }
                uv
            }
        };
        let on_rim = !matches!(placed, Placed::Inside);
        let pole = self.on.surface().pole_at(uv, LINEAR_RESOLUTION);
        let (point, normal) = self.on.place_vertex(uv, pole.is_some());
        self.uvs.push(uv);
        self.points.push(point);
        self.normals.push(normal);
        self.rim.push(on_rim);
        self.poles.push(pole);
        self.wait_changed();
    }

    /// Triangle `t` as the refinement looks at it: the (u, v), points and normals of its corners on their sheets, a
    /// corner on a pole moved along the pole to the mean of the coordinate of the others that says nothing there,
    /// with the normal there. A pole is one point for every value of that coordinate; the triangle at it lies along
    /// the others, and measured at the value it was made with (the end of a side along the pole), its middle in
    /// (u, v) lay far beside the triangle in space.
    fn view(&self, t: u32) -> View {
        let vertices = self.tri.corners(t);
        let sheets = self.tri.sheets(t);
        let mut corners = [0, 1, 2].map(|k| {
            let v = vertices[k] as usize;
            Corner {
                uv: self
                    .lay
                    .on_sheet(self.uvs[v], [i32::from(sheets[k][0]), i32::from(sheets[k][1])]),
                point: self.points[v],
                normal: self.normals[v],
            }
        });
        let on_pole = vertices.map(|v| self.poles[v as usize].is_some());
        for k in 0..3 {
            let Some((_, axis)) = self.poles[vertices[k] as usize] else {
                continue;
            };
            let d = axis.index();
            let (mut sum, mut others) = (0.0, 0);
            for j in 0..3 {
                if !on_pole[j] {
                    sum += corners[j].uv.component(d);
                    others += 1;
                }
            }
            if others > 0 {
                corners[k].uv = corners[k].uv.with_component(d, sum / f64::from(others));
                corners[k].normal = self.on.normal(corners[k].uv);
            }
        }
        View {
            triangle: t,
            vertices,
            corners,
            on_pole,
        }
    }

    /// How far side `i` of the triangle `view` misses the quality, as a multiple of it ([`side_error`]). Kept with
    /// the side ([`Triangulation::keep_for_side`]), so that a side is measured once, whichever of its triangles
    /// looks at it first and however often one looks again.
    ///
    /// The error of a side depends on its ends alone: their (u, v), points and normals, which a vertex keeps as long
    /// as the mesh lives, besides the face and the quality of the refinement. Not so a side with an end on a pole,
    /// whose (u, v) and normal there are taken from the rest of its triangle: such a side is not kept.
    fn side_error(&mut self, view: &View, i: usize) -> f64 {
        let (x, y) = ((i + 1) % 3, (i + 2) % 3);
        let kept = !(view.on_pole[x] || view.on_pole[y]);
        if kept && let Some(error) = self.tri.kept_for_side(view.triangle, i) {
            return error;
        }
        let error = side_error(
            &self.handler,
            &self.on,
            self.quality,
            &view.corners[x],
            &view.corners[y],
        );
        if kept {
            self.tri.keep_for_side(view.triangle, i, error);
        }
        error
    }

    /// True if the middle of side `i` of the triangle `view` is another point than its ends in (u, v), beyond the
    /// parameter resolution.
    fn has_middle(view: &View, i: usize) -> bool {
        let (a, b) = (view.corners[(i + 1) % 3].uv, view.corners[(i + 2) % 3].uv);
        !same_uv((a + b) * 0.5, a)
    }

    /// The length in space of side `i` of the triangle `view`.
    fn length(view: &View, i: usize) -> f64 {
        view.corners[(i + 1) % 3].point.dist(view.corners[(i + 2) % 3].point)
    }

    /// Looks at triangle `t`: where it misses the quality, its side that misses it most is halved, or its longest
    /// side if none of its sides does; where it meets it and is not well shaped, it waits for its turn among those.
    fn look(&mut self, t: u32) {
        let view = self.view(t);
        let halves = [0, 1, 2].map(|i| Mesher::<M, H>::has_middle(&view, i));
        let errors = [0, 1, 2].map(|i| if halves[i] { self.side_error(&view, i) } else { 0.0 });
        let worst = (1..3).fold(0, |w, i| {
            if compare_exact(
                errors[i],
                errors[w],
                "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
            ) == Ordering::Greater
            {
                i
            } else {
                w
            }
        });
        if misses_quality(errors[worst]) {
            if self.is_full() {
                self.complete = false;
                return;
            }
            if self.halve(t, worst, false) != Halved::Done {
                self.hold(t);
            }
            return;
        }
        if !self.handler.triangle_meets(&self.on, self.quality, &view.corners) {
            if self.is_full() {
                self.complete = false;
                return;
            }
            let longest = (0..3).filter(|&i| halves[i]).max_by(|&x, &y| {
                compare_exact(
                    Mesher::<M, H>::length(&view, x),
                    Mesher::<M, H>::length(&view, y),
                    "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
                )
                .then(y.cmp(&x))
            });
            if let Some(i) = longest
                && self.halve(t, i, false) != Halved::Done
            {
                self.hold(t);
            }
            return;
        }
        self.wait_for_shape(t);
    }

    /// Lets triangle `t`, which meets the quality, wait for its turn among the triangles that are not well shaped,
    /// if it is to be refined for its shape ([`Mesher::misshapen`]).
    fn wait_for_shape(&mut self, t: u32) {
        if let Some(shortest) = self.misshapen(t) {
            self.thin.push(Misshapen {
                key: Reverse(total_order_key(shortest)),
                triangle: Reverse(t),
                version: self.tri.version(t),
            });
        }
    }

    /// Halves side `i` of triangle `t`: an inner side and a side of the mesh at its middle in the chart, at once; a
    /// side on a lane is asked of its owner. For the shape (`for_shape`) a side of the rim no longer in space than
    /// [`SHAPE_FLOOR`] chords is left as it is.
    fn halve(&mut self, t: u32, i: usize, for_shape: bool) -> Halved {
        let kind = self.tri.side(t, i);
        let (x, y) = Triangulation::side_ends(self.tri.corners(t), i);
        if for_shape && kind != Side::Interior {
            let length = self.points[x as usize].dist(self.points[y as usize]);
            let short = compare_exact(
                length,
                SHAPE_FLOOR * self.quality.chord(),
                "the length of a side against the floor of the halving for the shape, which is the decision",
            ) != Ordering::Greater;
            if short {
                return Halved::Left;
            }
        }
        match kind {
            Side::Fixed => {
                let sheets = self.tri.sheets(t);
                let (sx, sy) = (sheets[(i + 1) % 3], sheets[(i + 2) % 3]);
                self.asked.push((x, y, [sy[0] - sx[0], sy[1] - sx[1]]));
                Halved::Asked
            }
            Side::Interior | Side::Splittable => match self.tri.split_side(t, i) {
                Some(v) => {
                    let placed = if kind == Side::Splittable {
                        Placed::OnMeshSide(x, y)
                    } else {
                        Placed::Inside
                    };
                    self.take(v, placed);
                    Halved::Done
                }
                None => Halved::Left,
            },
        }
    }

    /// Holds triangle `t` until a side on a lane is led through a new sample ([`Mesher::bend`]), after which it looks
    /// again.
    fn hold(&mut self, t: u32) {
        if self.tri.contains(t) {
            self.held.push((t, self.tri.version(t)));
        }
    }

    /// The square of the shortest side of triangle `t` in the chart of the steps if the triangle is to be refined for
    /// its shape: not well shaped at any compression the steps allow, and wider in space than the chord, below which
    /// the quality resolves nothing. A triangle with a corner in the zone of a pole is never refined for its shape:
    /// the chart has no true angles there ([`Lay::is_at_a_pole`]).
    fn misshapen(&self, t: u32) -> Option<f64> {
        let vertices = self.tri.corners(t);
        if vertices.iter().any(|&v| self.lay.is_at_a_pole(self.uvs[v as usize])) {
            return None;
        }
        let placed = self.tri.placed(t);
        if is_well_shaped(placed.map(|q| self.lay.true_angles(q)), self.lay.compressed()) {
            return None;
        }
        let (_, width) = Vec3::longest_side_and_width(vertices.map(|v| self.points[v as usize]));
        if !beyond_chord(width, self.quality) {
            return None;
        }
        let (_, shortest) = shortest_side(placed);
        Some(shortest)
    }

    /// Refines triangle `t` for its shape, by the table of the module.
    fn shape(&mut self, t: u32) {
        if self.is_full() {
            return;
        }
        // In the chart of the steps, where the triangulation is Delaunay: the point of a triangle is then one of its
        // own circle, near it, and the triangle on its shortest side well shaped at the compression of that chart.
        let p = self.tri.placed(t);
        let (i, shortest) = shortest_side(p);
        // The smallest angle lies opposite the shortest side, between the other two. Where both are sides of the rim,
        // the corner forces the triangle: the longer one is halved while it is more than twice as long as the other.
        let (first, second) = ((i + 1) % 3, (i + 2) % 3);
        if self.tri.side(t, first) != Side::Interior && self.tri.side(t, second) != Side::Interior {
            let c = self.tri.corners(t);
            let in_space = |side: usize| {
                let (a, b) = Triangulation::side_ends(c, side);
                self.points[a as usize].dist(self.points[b as usize])
            };
            let (long, short) = match compare_exact(
                in_space(first),
                in_space(second),
                "the lengths of the two sides at a corner of the rim, of which the longer is halved; a tie halves \
                 neither",
            ) {
                Ordering::Greater => (first, second),
                Ordering::Less | Ordering::Equal => (second, first),
            };
            let uneven = compare_exact(
                in_space(long),
                CORNER_RATIO * in_space(short),
                "the ratio of the sides at a corner of the rim against its bound, which is the decision",
            ) == Ordering::Greater;
            if uneven && self.halve(t, long, true) == Halved::Asked {
                self.hold(t);
            }
            return;
        }
        // The point off the middle of the shortest side, on its perpendicular bisector towards the third corner: the
        // centre of the circle of the triangle, or nearer where the side is seen at the bound from.
        let (a, b) = (p[first], p[second]);
        let Some(centre) = Vec2::circumcentre(p[i], a, b) else {
            return;
        };
        let middle = (a + b) * 0.5;
        let Some(across) = (b - a).perpendicular().normalized() else {
            return;
        };
        let to_centre = (centre - middle).dot(across);
        let reach = OFF_CENTRE_REACH * sqrt(shortest) * 0.5;
        let off = match compare_exact(
            to_centre,
            reach,
            "the distance of the centre of a circle against the reach of the point off it, the nearer of which is \
             taken; a tie changes nothing",
        ) {
            Ordering::Greater => reach,
            Ordering::Less | Ordering::Equal => to_centre,
        };
        match self.tri.walk(t, middle + across * off) {
            // Beyond a side of the rim: that side is halved.
            Walk::Blocked(k, j) => self.halve_for(t, k, j),
            Walk::Reached(k, at) => match self.stopped_by(k, at) {
                Some((n, j)) => self.halve_for(t, n, j),
                None => {
                    if let Some((v, placed)) = self.put(k, at) {
                        self.take(v, placed);
                    }
                }
            },
        }
    }

    /// Halves side `j` of triangle `k`, a side of the rim, for the shape of triangle `t`, which looks again once the
    /// side is halved: at once, or when a side on a lane has been led through its sample. A side that stays as it is
    /// leaves the triangle as it is: it is forced.
    fn halve_for(&mut self, t: u32, k: u32, j: usize) {
        let version = self.tri.version(t);
        match self.halve(k, j, true) {
            Halved::Done => {
                // Where the halving replaced the triangle, what took its place waits already.
                if self.is_current(t, version) {
                    self.wait(t);
                }
            }
            Halved::Asked => self.hold(t),
            Halved::Left => {}
        }
    }

    /// The side of the rim that keeps the point `at` (among the corners of triangle `k`, which holds it) from being
    /// put: the first one among the triangles its insertion would replace that it stands in the way of, or the one
    /// it lies on; as its triangle and its index.
    fn stopped_by(&mut self, k: u32, at: Vec2) -> Option<(u32, usize)> {
        let mut cavity = std::mem::take(&mut self.cavity);
        self.tri.cavity(k, at, &mut cavity);
        let in_the_way = cavity.iter().find_map(|&(n, shift)| {
            let corners = self.tri.placed_from(n, shift);
            let vertices = self.tri.corners(n);
            (0..3)
                .find(|&j| {
                    let (a, b) = ((j + 1) % 3, (j + 2) % 3);
                    self.tri.side(n, j) != Side::Interior
                        && !self.is_along_a_pole(vertices[a], vertices[b])
                        && is_in_the_way(at, corners[a], corners[b])
                })
                .map(|j| (n, j))
        });
        self.cavity = cavity;
        // A point that falls on a side of the rim halves that side, as one beyond it does.
        in_the_way.or_else(|| {
            let f = self.tri.placed(k);
            (0..3)
                .find(|&j| {
                    self.tri.side(k, j) != Side::Interior
                        && orient(f[(j + 1) % 3], f[(j + 2) % 3], at) == Ordering::Equal
                })
                .map(|j| (k, j))
        })
    }

    /// True if the point `seen` (among the corners of the first triangle of `cavity`) stands in the way of a side of
    /// the rim among the triangles of `cavity`. A side along a pole has no length on the surface and bounds no
    /// triangle of it: no point stands in its way.
    fn is_in_the_way_of_the_rim(&self, cavity: &[(u32, Sheet)], seen: Vec2) -> bool {
        cavity.iter().any(|&(n, shift)| {
            let corners = self.tri.placed_from(n, shift);
            let vertices = self.tri.corners(n);
            (0..3).any(|j| {
                let (a, b) = ((j + 1) % 3, (j + 2) % 3);
                self.tri.side(n, j) != Side::Interior
                    && !self.is_along_a_pole(vertices[a], vertices[b])
                    && is_in_the_way(seen, corners[a], corners[b])
            })
        })
    }

    /// How far the normal of the surface turns between the vertices `a` and `b` on one pole, as a multiple of the
    /// angle of the quality: the two are one point, each with the normal the surface has there seen from its
    /// direction.
    fn turn_along_pole(&self, a: u32, b: u32) -> f64 {
        self.normals[a as usize].angle(self.normals[b as usize]) / self.quality.angle()
    }

    /// True if the vertices `a` and `b` lie on one pole of the surface: a side between them runs along the pole.
    fn is_along_a_pole(&self, a: u32, b: u32) -> bool {
        match (self.poles[a as usize], self.poles[b as usize]) {
            (Some((one, _)), Some((other, _))) => one == other,
            _ => false,
        }
    }

    /// Puts the point `at` into triangle `k`, which holds it among its corners: inside it, or on one of its sides that
    /// is no side on a lane. Returns its vertex and where it lies; none if it lies on a corner or on a lane.
    fn put(&mut self, k: u32, at: Vec2) -> Option<(u32, Placed)> {
        if let Some(v) = self.tri.insert_in(k, at) {
            return Some((v, Placed::Inside));
        }
        let f = self.tri.placed(k);
        let side = (0..3).find(|&j| orient(f[(j + 1) % 3], f[(j + 2) % 3], at) == Ordering::Equal)?;
        let placed = match self.tri.side(k, side) {
            Side::Fixed => return None,
            Side::Interior => Placed::Inside,
            Side::Splittable => {
                let (x, y) = Triangulation::side_ends(self.tri.corners(k), side);
                Placed::OnMeshSide(x, y)
            }
        };
        let v = self.tri.put_on_side(k, side, at)?;
        Some((v, placed))
    }

    /// Puts the points of the lattice `rows` into the triangulation, row by row in the order of [`Rows::order`], each
    /// point found from the one before. A point is left out where it lies outside the face, where it stands in the
    /// way of a side of the rim, and where it comes nearer to a point of the mesh than [`LATTICE_CLEARANCE`] of the
    /// distance of the points of its row; a point on a side of the mesh is put on that side. A row around a period
    /// begins at the coordinate `start`.
    fn put_lattice(&mut self, rows: &Rows, start: f64) {
        let region = self.lay.region();
        let along = rows.along;
        let closes = self.lay.uv_periods()[along].is_some();
        let Some(mut from) = self.tri.triangles().next() else {
            return;
        };
        for index in rows.order() {
            let row = rows.rows[index];
            let uvs = rows.points(row, region, closes, start);
            let places: Vec<Vec2> = uvs.iter().map(|&uv| self.lay.to_plane(uv)).collect();
            for (k, &place) in places.iter().enumerate() {
                if self.is_full() {
                    return;
                }
                // The distance to the neighbour in the row, in the plane.
                let neighbour = if k + 1 < places.len() {
                    k + 1
                } else {
                    k.saturating_sub(1)
                };
                let apart = (place - places[neighbour]).length();
                // The point on the sheet next to the triangle the way begins in.
                let corner = self.tri.placed(from)[0];
                let near = self.plane_next_to(place, corner);
                let Some((holding, at)) = self.tri.find(from, near) else {
                    continue;
                };
                from = holding;
                let mut cavity = std::mem::take(&mut self.cavity);
                self.tri.cavity(holding, at, &mut cavity);
                let blocked = self.is_in_the_way_of_the_rim(&cavity, at);
                let least = LATTICE_CLEARANCE * apart;
                let crowded = cavity.iter().any(|&(n, shift)| {
                    self.tri.placed_from(n, shift).iter().any(|&corner| {
                        compare_exact(
                            (corner - at).length(),
                            least,
                            "a distance to a point of the mesh against the clearance of a lattice, which is the \
                             decision",
                        ) == Ordering::Less
                    })
                });
                self.cavity = cavity;
                // On a side of the mesh the point belongs to the rim, however near its ends lie.
                let f = self.tri.placed(holding);
                let on_mesh_side = (0..3).any(|j| {
                    self.tri.side(holding, j) == Side::Splittable
                        && orient(f[(j + 1) % 3], f[(j + 2) % 3], at) == Ordering::Equal
                });
                if (blocked || crowded) && !on_mesh_side {
                    continue;
                }
                if let Some((v, placed)) = self.put(holding, at) {
                    self.take(v, placed);
                    if let Some(&changed) = self.tri.changed().iter().find(|&&c| self.tri.contains(c)) {
                        from = changed;
                    }
                }
            }
        }
    }

    /// The point `q` of the plane moved by whole periods next to `near`.
    fn plane_next_to(&self, q: Vec2, near: Vec2) -> Vec2 {
        let periods = self.lay.plane_periods();
        let by = |from: f64, to: f64, period: Option<f64>| period.map_or(0.0, |p| ((to - from) / p).round() * p);
        Vec2::new(q.x + by(q.x, near.x, periods[0]), q.y + by(q.y, near.y, periods[1]))
    }
}

/// The polygon of the chain `chain` in the plane of `lay`: its points in the first period of every direction in which
/// the face closes, each with the sheet it lies on.
fn polygon_of(lay: &Lay, chain: &Chain) -> Polygon {
    let placed: Vec<(Vec2, [i32; 2])> = chain.points.iter().map(|point| lay.place(point.uv)).collect();
    Polygon {
        points: placed.iter().map(|&(q, _)| q).collect(),
        splittable: chain.points.iter().map(|point| point.side == RimSide::Mesh).collect(),
        sheets: chain
            .points
            .iter()
            .zip(&placed)
            .map(|(point, &(_, k))| [point.sheet[0] + k[0], point.sheet[1] + k[1]])
            .collect(),
        turns: chain.turns,
    }
}

/// The triangulation of the rim `chains` in the lay `lay`, with the (u, v) of its vertices, each in the first period of
/// every direction in which the face closes, and per vertex whether it is a point of the rim. The (u, v) of the rim
/// are those given, not taken back from the chart, so that the points on the rim are exactly those of the lanes.
///
/// A face that closes along both directions without a rim begins at the corner of its region.
///
/// With `rows`, the rows of the lattice of the face and the coordinate at which a row around a period begins: where
/// the rim is a strip of rows ([`strip_of`]) and `strips` allows it, the triangulation is built row by row with the
/// points of the lattice ([`Triangulation::between_rows`]), and the last value says so; otherwise the lattice is left
/// to its caller. A special case of the search, which gives the same triangles but for the diagonal chosen among four
/// points on one circle.
///
/// # Errors
/// As for [`Triangulation::closing`]: the chains cross, or bound no region.
///
/// # Cost
/// O(points of the rim · log) for the triangulation, O(points) for a strip of rows; two allocations per chain.
pub(crate) fn triangulate(
    surface: &Surface,
    lay: &Lay,
    chains: &[Chain],
    rows: Option<(&Rows, f64)>,
    strips: bool,
) -> Result<(Triangulation, Vec<Vec2>, Vec<bool>, bool), TriangulationError> {
    let polygons: Vec<Polygon> = chains.iter().map(|chain| polygon_of(lay, chain)).collect();
    let periods = lay.plane_periods();
    let strip = strips.then(|| strip_of(surface, lay, chains, rows)).flatten();
    let by_rows = strip.is_some();
    let tri = match strip {
        Some((along, between)) => {
            let period = periods[along].expect("a strip closes around a period");
            Triangulation::between_rows(period, along, [&polygons[0], &polygons[1]], &between)
        }
        None => {
            let seed = (periods.iter().all(|p| p.is_some()) && polygons.iter().all(|p| p.points.is_empty()))
                .then(|| lay.place(lay.region().min).0);
            Triangulation::closing(periods, &polygons, seed)?
        }
    };
    let mut uvs: Vec<Vec2> = tri.points().iter().map(|&q| lay.to_uv(q)).collect();
    let mut rim = vec![false; uvs.len()];
    for (c, chain) in chains.iter().enumerate() {
        for (i, point) in chain.points.iter().enumerate() {
            let v = tri.input_vertices()[c][i] as usize;
            let on_sheet = tri.input_sheets()[c][i];
            uvs[v] = lay.on_sheet(point.uv, [point.sheet[0] - on_sheet[0], point.sheet[1] - on_sheet[1]]);
            rim[v] = true;
        }
    }
    Ok((tri, uvs, rim, by_rows))
}

/// The rows of a face whose rim is a strip of rows, for [`Triangulation::between_rows`]: the direction along which
/// the face closes, and the points of the rows of its lattice between its two rims, in the plane, from the rim that
/// runs forwards to the other. None for any other face.
///
/// A rim is a strip of rows if the face closes along one direction only, its rim is two chains, each once around
/// that period on one parameter line with its points in order along it, and the rows of its lattice, if it has one,
/// run along that direction. A ring of sides of the mesh serves as a rim on a pole, where the lattice has no row, and
/// anywhere on a face without a lattice; elsewhere the lattice puts its last row on the ring, which a search does.
fn strip_of(
    surface: &Surface,
    lay: &Lay,
    chains: &[Chain],
    rows: Option<(&Rows, f64)>,
) -> Option<(usize, Vec<Vec<Vec2>>)> {
    let periods = lay.uv_periods();
    let along = match periods {
        [Some(_), None] => 0,
        [None, Some(_)] => 1,
        _ => return None,
    };
    let across = 1 - along;
    let period = periods[along]?;
    if chains.len() != 2 || rows.is_some_and(|(rows, _)| rows.along != along) {
        return None;
    }
    // Per chain the direction it runs in and its coordinate across, if it is a row.
    let mut levels = [0.0; 2];
    let mut forwards = None;
    for (c, chain) in chains.iter().enumerate() {
        let direction = chain.turns[along];
        if direction.abs() != 1 || chain.turns[across] != 0 || chain.points.is_empty() {
            return None;
        }
        let level = chain.points[0].uv.component(across);
        let at = |point: &RimPoint| point.uv.component(along) + f64::from(point.sheet[along]) * period;
        let on_line = chain.points.iter().all(|point| {
            compare_exact(
                point.uv.component(across),
                level,
                "the coordinates across of the points of one chain, the same number where it lies on a parameter line",
            ) == Ordering::Equal
        });
        let in_order = chain.points.windows(2).all(|w| {
            compare_exact(
                (at(&w[1]) - at(&w[0])) * f64::from(direction),
                0.0,
                "the way from a point of a chain to the next along the period, whose sign is its direction",
            ) == Ordering::Greater
        });
        let within = compare_exact(
            (at(&chain.points[chain.points.len() - 1]) - at(&chain.points[0])).abs(),
            period,
            "the way along a chain against the period, within which a row lies",
        ) == Ordering::Less;
        let mesh = chain.points.iter().any(|point| point.side == RimSide::Mesh);
        let ring_serves = !mesh || rows.is_none() || surface.is_pole(chain.points[0].uv, LINEAR_RESOLUTION);
        if !(on_line && in_order && within && ring_serves) {
            return None;
        }
        levels[c] = level;
        if direction == 1 {
            forwards = Some(c);
        }
    }
    let forwards = forwards?;
    if chains[1 - forwards].turns[along] != -1 {
        return None;
    }
    // The face lies left of the rim that runs forwards: at the larger coordinate across along u, at the smaller one
    // along v.
    let (from, to) = (levels[forwards], levels[1 - forwards]);
    let ascending = along == 0;
    let order = compare_exact(
        from,
        to,
        "the coordinates across of the two rims of a strip, which lie apart",
    );
    if order != (if ascending { Ordering::Less } else { Ordering::Greater }) {
        return None;
    }
    let Some((rows, first)) = rows else {
        return Some((along, Vec::new()));
    };
    let region = lay.region();
    let (low, high) = if ascending { (from, to) } else { (to, from) };
    let inner = |row: &&Row| {
        compare_exact(
            row.across,
            low,
            "the coordinate of a row against that of a rim, which is a row itself",
        ) == Ordering::Greater
            && compare_exact(
                row.across,
                high,
                "the coordinate of a row against that of a rim, which is a row itself",
            ) == Ordering::Less
    };
    let mut between: Vec<Vec<Vec2>> = rows
        .rows
        .iter()
        .filter(inner)
        .map(|&row| {
            rows.points(row, region, true, first)
                .into_iter()
                .map(|uv| lay.to_plane(uv))
                .collect()
        })
        .collect();
    if !ascending {
        between.reverse();
    }
    Some((along, between))
}

/// The index of the shortest side of the triangle with the corners `p` (side i opposite corner i), the first of equal
/// ones, and the square of its length.
fn shortest_side(p: [Vec2; 3]) -> (usize, f64) {
    let squares = [0, 1, 2].map(|i| {
        let side = p[(i + 2) % 3] - p[(i + 1) % 3];
        side.dot(side)
    });
    let i = (1..3).fold(0, |m, i| {
        if compare_exact(
            squares[i],
            squares[m],
            "measures of the sides of one triangle, of which the smallest is chosen; a tie keeps the first",
        ) == Ordering::Less
        {
            i
        } else {
            m
        }
    });
    (i, squares[i])
}

/// True if the point `p` stands in the way of the side from `a` to `b` of the rim, which has the face on its left: it
/// sees the side at more than a right angle, and one of its ends at less than the bound above the side. With that side
/// it made a triangle with an angle below the bound whose own point lies beyond the side, which nothing can mend. A
/// point that sees the side at less than a right angle is put: the triangle it makes has its own point inside the
/// face.
fn is_in_the_way(p: Vec2, a: Vec2, b: Vec2) -> bool {
    let obtuse = compare_exact(
        (a - p).dot(b - p),
        0.0,
        "the rule of a point in the way of a side: at a right angle the point is put, and a rounding to either side \
         leaves a valid refinement",
    ) == Ordering::Less;
    // The angle at an end between the side and the way to the point is below the bound if its tangent is: the cross
    // product of the two against their dot product, which is positive where the side is seen at more than a right
    // angle.
    let low = |end: Vec2, other: Vec2| {
        let (along, to) = (other - end, p - end);
        compare_exact(
            along.cross(to).abs(),
            BOUND_TANGENT * along.dot(to),
            "the tangent of an angle at an end of a side against that of the bound, which is the decision",
        ) == Ordering::Less
    };
    obtuse && (low(a, b) || low(b, a))
}

/// True if the triangle with the corners `p` in the chart of true angles is well shaped: none of its angles is below
/// the bound, where `compressed` names an axis and a least factor, once its coordinates along that axis are
/// multiplied by some factor between that one and 1.
///
/// With the squares of the sides aᵢ = xᵢ² + t·yᵢ² at the factor √t along y and the area √t times the area at 1, the
/// triangle is well shaped at t if for every two of its sides the product of their squares is at most
/// [`SHAPE_BOUND`]·t times the square of twice the area: a condition of the second order in t per pair, whose
/// solutions are an interval. It is well shaped if the three intervals and [least², 1] have a point in common.
fn is_well_shaped(p: [Vec2; 3], compressed: Option<(usize, f64)>) -> bool {
    let (axis, least) = compressed.unwrap_or((1, 1.0));
    let sides = [0, 1, 2].map(|i| p[(i + 2) % 3] - p[(i + 1) % 3]);
    let fixed = sides.map(|s| s.component(1 - axis) * s.component(1 - axis));
    let scaled = sides.map(|s| s.component(axis) * s.component(axis));
    let twice_area = Vec2::double_area(p[0], p[1], p[2]);
    let bound = SHAPE_BOUND * twice_area * twice_area;
    let (mut from, mut to) = (least * least, 1.0);
    for (i, j) in [(0, 1), (1, 2), (2, 0)] {
        // (fᵢ + t·sᵢ)·(fⱼ + t·sⱼ) ≤ bound·t.
        let second = scaled[i] * scaled[j];
        let first = fixed[i] * scaled[j] + fixed[j] * scaled[i] - bound;
        let none = fixed[i] * fixed[j];
        let Some((low, high)) = non_positive_between(second, first, none) else {
            return false;
        };
        from = larger_exact(
            from,
            low,
            "bounds of the factors at which a triangle is well shaped, the largest lower one of which holds",
        );
        to = pm_numerics::smaller_exact(
            to,
            high,
            "bounds of the factors at which a triangle is well shaped, the smallest upper one of which holds",
        );
    }
    compare_exact(
        from,
        to,
        "the bounds of the factors at which a triangle is well shaped: at the bound it is",
    ) != Ordering::Greater
}

/// The interval of t ≥ 0 over which a·t² + b·t + c is not positive, for a ≥ 0 and c ≥ 0; none if it is positive
/// everywhere there.
fn non_positive_between(a: f64, b: f64, c: f64) -> Option<(f64, f64)> {
    let sign = |x: f64| {
        compare_exact(
            x,
            0.0,
            "a coefficient of the condition of the shape, whose sign is the decision; at the bound a triangle is well \
             shaped",
        )
    };
    // With a and c not negative the form is positive for every t ≥ 0 unless b is negative.
    if sign(b) != Ordering::Less {
        return (sign(c) == Ordering::Equal).then_some((0.0, 0.0));
    }
    if sign(a) == Ordering::Equal {
        return Some((c / -b, f64::INFINITY));
    }
    // Without a constant part the form is t·(a·t + b): not positive from 0 to −b / a. Taken apart from the roots
    // below, whose smaller one is a quotient of two numbers that both vanish here.
    if sign(c) == Ordering::Equal {
        return Some((0.0, -b / a));
    }
    let discriminant = b * b - 4.0 * a * c;
    if sign(discriminant) == Ordering::Less {
        return None;
    }
    let root = sqrt(discriminant);
    // The larger root first, without cancellation; the smaller from the product of the roots, c / a.
    let high = (-b + root) / (2.0 * a);
    let low = c / (a * high);
    Some((low, high))
}

/// The mesh of the rectangle `uv` of `surface` with the handler `handler` ([`super::mesh_patch`]): its four sides are
/// sides of the mesh, so the refinement runs to its end at once.
pub(crate) fn patch<H: Handler>(surface: &Surface, handler: H, uv: Box2, quality: MeshQuality) -> Patch {
    let corner = |uv: Vec2| RimPoint {
        uv,
        sheet: [0, 0],
        side: RimSide::Mesh,
    };
    let rectangle = Chain {
        points: [
            uv.min,
            Vec2::new(uv.max.x, uv.min.y),
            uv.max,
            Vec2::new(uv.min.x, uv.max.y),
        ]
        .map(corner)
        .to_vec(),
        turns: [0, 0],
    };
    let lay = Lay::new(surface, uv, quality, [false, false]);
    let mut mesher =
        Mesher::new(surface.clone(), handler, quality, lay, &[rectangle]).expect("a rectangle does not cross itself");
    let asked = mesher.refine();
    assert!(asked.is_empty(), "a rectangle of a surface has no side on a lane");
    let triangles = mesher.tri.triangles().flat_map(|t| mesher.tri.corners(t)).collect();
    Patch {
        points: mesher.points,
        normals: mesher.normals,
        triangles,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn corners(points: [(f64, f64); 3]) -> [Vec2; 3] {
        points.map(|(x, y)| Vec2::new(x, y))
    }

    /// The smallest angle of a triangle, by its tangents: the general measure the bound is tested against.
    fn smallest_angle(p: [Vec2; 3]) -> f64 {
        (0..3)
            .map(|i| {
                let (a, b) = (p[(i + 1) % 3] - p[i], p[(i + 2) % 3] - p[i]);
                pm_numerics::atan2(a.cross(b).abs(), a.dot(b))
            })
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    fn a_triangle_is_well_shaped_if_its_smallest_angle_is_at_least_the_bound() {
        let bound = pm_numerics::atan(BOUND_TANGENT);
        // Triangles on the base from (0, 0) to (1, 0) with the third corner over a grid: the condition by the
        // products of the sides against the angles themselves.
        let mut decided = [0, 0];
        for i in -20..=40 {
            for j in 1..=40 {
                let p = corners([(0.0, 0.0), (1.0, 0.0), (f64::from(i) * 0.05, f64::from(j) * 0.05)]);
                let angle = smallest_angle(p);
                if (angle - bound).abs() < 1e-9 {
                    continue;
                }
                assert_eq!(is_well_shaped(p, None), angle > bound, "{p:?}");
                decided[usize::from(angle > bound)] += 1;
            }
        }
        assert!(
            decided[0] > 100 && decided[1] > 100,
            "both kinds are among them: {decided:?}"
        );
        // The triangle with two angles of the bound at its longest side lies on the bound: a stretch of 4.
        assert!(is_well_shaped(corners([(0.0, 0.0), (4.0, 0.0), (2.0, 1.0)]), None));
        assert!(!is_well_shaped(corners([(0.0, 0.0), (4.0, 0.0), (2.0, 0.99)]), None));
    }

    #[test]
    fn a_triangle_long_along_the_straighter_direction_is_well_shaped_at_its_best_compression() {
        // A strip triangle of a cylinder: one step wide, a hundred long along the axis (y).
        let strip = corners([(0.0, 0.0), (1.0, 0.0), (0.5, 100.0)]);
        assert!(!is_well_shaped(strip, None));
        assert!(is_well_shaped(strip, Some((1, 0.0))));
        // The general case: some factor between the least and 1 makes it well shaped without compression.
        let at = |p: [Vec2; 3], factor: f64| p.map(|q| Vec2::new(q.x, q.y * factor));
        let some_factor = |p: [Vec2; 3], least: f64| {
            (0..=1000)
                .map(|k| least + (1.0 - least) * f64::from(k) / 1000.0)
                .any(|factor| factor > 0.0 && is_well_shaped(at(p, factor), None))
        };
        assert!(some_factor(strip, 0.0));
        // Not below the ratio of the steps: at a ratio of a half it stays a needle.
        assert!(!is_well_shaped(strip, Some((1, 0.5))));
        assert!(!some_factor(strip, 0.5));
        // Two corners close together on one ruling and the third far away around: at no compression.
        let across = corners([(0.0, 0.0), (0.0, 0.1), (10.0, 0.05)]);
        assert!(!is_well_shaped(across, Some((1, 0.0))));
        assert!(!some_factor(across, 0.0));
        // Along x the same triangles the other way round.
        let turned = |p: [Vec2; 3]| [p[0], p[2], p[1]].map(|q| Vec2::new(q.y, q.x));
        assert!(is_well_shaped(turned(strip), Some((0, 0.0))));
        assert!(!is_well_shaped(turned(across), Some((0, 0.0))));
        // Over a sweep of triangles and ratios the intervals decide as the factors tried do.
        for i in 1..12 {
            for j in 1..12 {
                let p = corners([(0.0, 0.0), (1.0, 0.3), (0.1 * f64::from(i), 0.7 * f64::from(j))]);
                for least in [0.0, 0.1, 0.5, 1.0] {
                    let tried = some_factor(p, least);
                    let decided = is_well_shaped(p, Some((1, least)));
                    // Near the bound a factor between two of those tried may serve.
                    assert!(decided || !tried, "{p:?} at {least}: the factors tried find one");
                }
            }
        }
    }

    #[test]
    fn a_form_without_a_constant_part_is_not_positive_from_zero_to_its_other_root() {
        // t·(2·t − 6): from 0 to 3, as the roots of the general case give it.
        assert_eq!(non_positive_between(2.0, -6.0, 0.0), Some((0.0, 3.0)));
        // With coefficients at the smallest numbers of the machine, where the square of b and the product of a with
        // a root vanish, the interval is still one of numbers.
        let (a, b) = (1e-323, -5e-324);
        let (low, high) = non_positive_between(a, b, 0.0).expect("b is negative");
        assert_eq!(low, 0.0);
        assert!(high > 0.0 && high.is_finite(), "{high}");
        // A triangle between three points of a rim that lie within such numbers of each other is judged without a
        // number that is none: whatever the answer, it is narrower than any chord.
        let tiny = corners([
            (2.097_976_130_846_064_7, 3.083_406_238_155_562_2e-148),
            (2.097_976_130_846_065_6, 3.501_779_775_978_289_2e-15),
            (2.097_976_130_846_064_7, 1.233_362_495_262_224_9e-147),
        ]);
        let _ = is_well_shaped(tiny, Some((1, 0.55)));
    }

    #[test]
    fn a_point_is_in_the_way_of_a_side_it_sees_at_more_than_a_right_angle_and_low_over_an_end() {
        let (a, b) = (Vec2::new(0.0, 0.0), Vec2::new(4.0, 0.0));
        // Low over the middle: both ends at less than the bound.
        assert!(is_in_the_way(Vec2::new(2.0, 0.5), a, b));
        // High over the middle, still inside the circle over the side: both ends at 40°, above the bound. The triangle
        // with the side is well shaped but for its angle at the point, which the next point mends.
        assert!(!is_in_the_way(Vec2::new(2.0, 1.7), a, b));
        // Outside the circle over the side: seen at less than a right angle.
        assert!(!is_in_the_way(Vec2::new(2.0, 2.1), a, b));
        assert!(!is_in_the_way(Vec2::new(0.1, 1.0), a, b));
        // Near one end and low over the other.
        assert!(is_in_the_way(Vec2::new(0.6, 0.9), a, b));
        // The circles over the four sides of a rectangle cover it, yet its centre is in the way of none of them.
        let rectangle = [(0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (0.0, 3.0)].map(|(x, y)| Vec2::new(x, y));
        let centre = Vec2::new(2.0, 1.5);
        for k in 0..4 {
            assert!(!is_in_the_way(centre, rectangle[k], rectangle[(k + 1) % 4]));
        }
    }
}

#[cfg(test)]
mod lattice_tests {
    use std::f64::consts::TAU;

    use pm_geometry::{AnalyticSurface, Frame, Sphere, Torus};

    use super::*;

    /// A handler without its lattice: the refinement alone.
    #[derive(Clone)]
    struct Alone<H: Handler>(H);

    impl<H: Handler> Handler for Alone<H> {
        fn side_error<M: Meshed>(&self, on: &M, quality: MeshQuality, a: &Corner, b: &Corner) -> f64 {
            self.0.side_error(on, quality, a, b)
        }

        fn triangle_meets<M: Meshed>(&self, on: &M, quality: MeshQuality, corners: &[Corner; 3]) -> bool {
            self.0.triangle_meets(on, quality, corners)
        }
    }

    struct Both(Surface, Box2, MeshQuality);

    impl crate::tessellate::handler::WithHandler for Both {
        type Output = (Patch, Patch);

        fn with<H: Handler + 'static>(self, handler: H) -> (Patch, Patch) {
            (
                patch(&self.0, handler.clone(), self.1, self.2),
                patch(&self.0, Alone(handler), self.1, self.2),
            )
        }
    }

    /// The smallest angle of the triangle `p` in space.
    fn smallest_angle(p: [Vec3; 3]) -> f64 {
        (0..3)
            .map(|i| (p[(i + 1) % 3] - p[i]).angle(p[(i + 2) % 3] - p[i]))
            .fold(f64::INFINITY, f64::min)
    }

    /// Checks the lattice of `surface` over `region` against the refinement alone: both meshes meet the quality and
    /// the bound of the shape, the one with the lattice with no more triangles. A triangle well shaped at the least
    /// factor by which the straighter direction of the surface may be compressed ([`Lay::compressed`], 1 where the
    /// steps are equal) has in space no angle below 2·arctan(factor · tan(bound / 2)).
    fn check_lattice(surface: Surface, region: Box2, distance: impl Fn(Vec3) -> f64) {
        let quality = MeshQuality::new(0.01, 0.2);
        let (with, alone) = crate::tessellate::handler::of(&surface, Both(surface.clone(), region, quality));
        let compression = Lay::new(&surface, region, quality, [false; 2])
            .compressed()
            .map_or(1.0, |(_, factor)| factor);
        let half = pm_numerics::tan(pm_numerics::atan(BOUND_TANGENT) * 0.5);
        let bound = 2.0 * pm_numerics::atan(compression * half);
        for (mesh, what) in [(&with, "with the lattice"), (&alone, "alone")] {
            let mut below = 0;
            for triangle in mesh.triangles.chunks(3) {
                let p = [0, 1, 2].map(|k| mesh.points[triangle[k] as usize]);
                let centre = (p[0] + p[1] + p[2]) * (1.0 / 3.0);
                assert!(
                    distance(centre) <= quality.chord() * 1.0001,
                    "{what}: a facet beyond the chord"
                );
                for i in 0..3 {
                    let middle = (p[i] + p[(i + 1) % 3]) * 0.5;
                    assert!(
                        distance(middle) <= quality.chord() * 1.0001,
                        "{what}: a side beyond the chord"
                    );
                }
                // The bound holds in the chart, whose angles are those of the surface, not of the facets: a few
                // hundredths of a radian apart at this quality. A triangle narrower than the chord is left as it is.
                let (_, width) = Vec3::longest_side_and_width(p);
                below += usize::from(width > quality.chord() && smallest_angle(p) < bound - 0.05);
            }
            assert_eq!(below, 0, "{what}: triangles below the bound of the shape");
        }
        assert!(
            with.triangles.len() <= alone.triangles.len(),
            "the lattice takes {} triangles, the refinement alone {}",
            with.triangles.len() / 3,
            alone.triangles.len() / 3
        );
        assert!(with.triangles.len() > 300, "the region takes a lattice of some rows");
    }

    #[test]
    fn the_lattice_of_a_sphere_meets_the_quality_with_no_more_triangles_than_the_refinement_alone() {
        let frame = Frame::new(Vec3::new(1.0, 0.0, -1.0), Vec3::Z, Vec3::X).expect("not parallel");
        let sphere = Sphere::new(frame, 3.0);
        let distance = move |p: Vec3| sphere.signed_distance(p).0.abs();
        check_lattice(
            Surface::Sphere(sphere),
            Box2::new(Vec2::new(0.4, -0.9), Vec2::new(2.6, 1.0)),
            distance,
        );
    }

    #[test]
    fn the_lattice_of_a_torus_meets_the_quality_with_no_more_triangles_than_the_refinement_alone() {
        let frame = Frame::new(Vec3::new(1.0, 0.0, -1.0), Vec3::Z, Vec3::X).expect("not parallel");
        let torus = Torus::new(frame, 6.0, 1.5);
        let distance = move |p: Vec3| torus.signed_distance(p).0.abs();
        check_lattice(
            Surface::Torus(torus),
            Box2::new(Vec2::new(0.3, 0.2), Vec2::new(1.5, TAU - 0.4)),
            distance,
        );
    }
}

#[cfg(test)]
mod strip_tests {
    use std::f64::consts::{FRAC_PI_4, TAU};

    use pm_geometry::{Circle, Curve, Frame, Line2, PCurve, Sphere};
    use pm_topology::{BodyKind, Direction, FaceId, FaceRef, Facing, LaneSpec, LoopSpec, World};

    use super::*;
    use crate::tessellate::edges::{SpanSamples, edge_samples};
    use crate::tessellate::handler::WithHandler;
    use crate::tessellate::rim::Outline;
    use crate::tests::{mantle, name, solid_ball};

    /// A triangle in space, its coordinates in nanometres, from its smallest corner on; and whether one of the corners
    /// across its sides lies on the circle through its own in the chart, so that the side between them could as well
    /// be the other diagonal of the four.
    type InSpace = ([[i64; 3]; 3], bool);

    /// The triangles in space of the mesh of a face triangulated row by row and of the one found by search, each
    /// refined to its end, in order.
    struct BothWays<'w>(FaceRef<'w>, MeshQuality);

    impl WithHandler for BothWays<'_> {
        type Output = [Vec<InSpace>; 2];

        fn with<H: Handler + 'static>(self, handler: H) -> Self::Output {
            let (face, quality) = (self.0, self.1);
            let outline = Outline::new(face);
            let rim =
                outline.rim(|lane| edge_samples(lane.edge(), quality.chord(), quality.angle(), SpanSamples::Every));
            let lay = Lay::new(face.surface(), outline.region(), quality, outline.closes());
            let by_rows = Mesher::new(face, handler.clone(), quality, lay.clone(), &rim.chains).expect("a face");
            let by_search = Mesher::by_search(face, handler, quality, lay, &rim.chains).expect("a face");
            [by_rows, by_search].map(|mut mesher| {
                mesher.refine();
                assert!(mesher.complete());
                let tri = mesher.triangulation();
                // True if the corner across a side of t lies on the circle of t within the rounding of the chart: the
                // corners of the triangle across, moved by the whole periods that put its side on the side of t. The
                // rings mirror each other only to the rounding of their angles, and a triangle placed one period on
                // rounds otherwise.
                let on_circle = |t: u32| {
                    let f = tri.placed(t);
                    let Some(centre) = Vec2::circumcentre(f[0], f[1], f[2]) else {
                        return false;
                    };
                    let radius = (f[0] - centre).length();
                    (0..3).any(|i| {
                        tri.side(t, i) == Side::Interior
                            && tri.across(t, i).is_some_and(|(n, j)| {
                                let g = tri.placed(n);
                                let far = g[j] + (f[(i + 1) % 3] - g[(j + 2) % 3]);
                                ((far - centre).length() - radius).abs() < 1e-9 * radius
                            })
                    })
                };
                let mut all: Vec<InSpace> = tri
                    .triangles()
                    .map(|t| {
                        let p = tri.corners(t).map(|v| {
                            let q = mesher.points()[v as usize];
                            [q.x, q.y, q.z].map(|x| (x * 1e9).round() as i64)
                        });
                        let first = (0..3).min_by_key(|&k| p[k]).expect("three corners");
                        ([p[first], p[(first + 1) % 3], p[(first + 2) % 3]], on_circle(t))
                    })
                    // The triangles along a pole have no area in space.
                    .filter(|(p, _)| p[0] != p[1] && p[1] != p[2] && p[2] != p[0])
                    .collect();
                all.sort_unstable();
                all
            })
        }
    }

    fn both_ways(world: &World, face: FaceId) -> [Vec<InSpace>; 2] {
        let face = world.face(face);
        crate::tessellate::handler::of(face.surface(), BothWays(face, MeshQuality::new(0.01, 0.2)))
    }

    /// The triangles of `a` that are not among those of `b`.
    fn missing<'a>(a: &'a [InSpace], b: &[InSpace]) -> Vec<&'a InSpace> {
        a.iter()
            .filter(|(t, _)| b.binary_search_by(|(other, _)| other.cmp(t)).is_err())
            .collect()
    }

    #[test]
    fn a_mantle_built_row_by_row_has_the_triangles_of_the_search() {
        // The top circle starts off the bottom one, so that no four points of the rims lie on one circle of the chart.
        let mut world = World::new();
        let face = mantle(&mut world, 0.37);
        let [by_rows, by_search] = both_ways(&world, face);
        assert!(by_rows.len() > 60);
        assert_eq!(by_rows, by_search);
    }

    /// The cap of the unit sphere about z above its circle at the latitude π/4, as a sheet: the circle a ring edge,
    /// the pole inside the face.
    fn cap(world: &mut World) -> FaceId {
        let body = world.add_body(BodyKind::Sheet, name(4));
        let shell = world.add_shell(body);
        let frame = |z: f64| Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
        let (r, z) = (pm_numerics::cos(FRAC_PI_4), pm_numerics::sin(FRAC_PI_4));
        let ring = world.add_edge(
            Curve::Circle(Circle::new(frame(z), r)),
            0.0,
            TAU,
            None,
            None,
            None,
            None,
        );
        let lanes = vec![LaneSpec {
            edge: ring,
            direction: Direction::Along,
            pcurve: PCurve::Line2(Line2::new(Vec2::new(0.0, FRAC_PI_4), Vec2::new(1.0, 0.0))),
        }];
        let sphere = Surface::Sphere(Sphere::new(frame(0.0), 1.0));
        world.add_face(shell, sphere, Facing::Outward, name(13), None, vec![LoopSpec { lanes }])
    }

    /// Leads the first side of the ring of a cap through a point far inside the cap, past points of its lattice, and
    /// gives the points of the mesher and the mesh written from it.
    struct LedPast<'w>(FaceRef<'w>, MeshQuality);

    impl WithHandler for LedPast<'_> {
        /// How many vertices of the mesher no triangle of the face takes, and the mesh.
        type Output = (usize, crate::mesh::FaceMesh);

        fn with<H: Handler + 'static>(self, handler: H) -> Self::Output {
            let (face, quality) = (self.0, self.1);
            let outline = Outline::new(face);
            let rim =
                outline.rim(|lane| edge_samples(lane.edge(), quality.chord(), quality.angle(), SpanSamples::Every));
            let lay = Lay::new(face.surface(), outline.region(), quality, outline.closes());
            let mut mesher = Mesher::new(face, handler, quality, lay, &rim.chains).expect("a cap");
            let tri = mesher.triangulation();
            let (from, to) = (tri.input_vertices()[0][0], tri.input_vertices()[0][1]);
            let (on_from, on_to) = (tri.input_sheets()[0][0], tri.input_sheets()[0][1]);
            let sheet = [0, 1].map(|d| i8::try_from(on_to[d] - on_from[d]).expect("neighbours on the ring"));
            let middle = (mesher.uvs()[from as usize] + mesher.uvs()[to as usize]) * 0.5;
            // As if the lane ran far inside its chord there: the rim moves into the face, past points of the mesh.
            mesher
                .bend(from, to, sheet, middle + Vec2::new(0.0, 0.35))
                .expect("no side of the rim lies between");
            mesher.refine();
            assert!(mesher.complete());
            let tri = mesher.triangulation();
            let taken: std::collections::BTreeSet<u32> = tri.triangles().flat_map(|t| tri.corners(t)).collect();
            (
                mesher.points().len() - taken.len(),
                crate::tessellate::unroll::face_mesh(face, &mesher, &[]),
            )
        }
    }

    #[test]
    fn a_point_that_a_side_on_a_lane_is_led_past_is_no_point_of_the_mesh() {
        let mut world = World::new();
        let id = cap(&mut world);
        let face = world.face(id);
        let (beyond, mesh) = crate::tessellate::handler::of(face.surface(), LedPast(face, MeshQuality::new(0.01, 0.2)));
        // Some vertices lie beyond the rim now; the mesh has none of them: every one of its points is a corner of a
        // triangle.
        assert!(beyond > 0, "the rim was led past points of the mesh");
        let used: std::collections::BTreeSet<u32> = mesh.triangles.iter().copied().collect();
        assert_eq!(used.len(), mesh.points.len());
        // No triangle reaches beyond the rim: below the latitude of the ring, less the sagitta of a side of it.
        let lowest = mesh.points.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
        assert!(lowest > pm_numerics::sin(FRAC_PI_4) - 1e-9, "{lowest}");
    }

    #[test]
    fn a_sphere_built_row_by_row_has_the_triangles_of_the_search() {
        // A whole sphere between the rings of sides along its poles, and a cap between a circle and a pole.
        let mut world = World::new();
        let ball = solid_ball(&mut world, Vec3::new(0.5, 0.0, 0.0), 1.5);
        let whole = world.body(ball).faces().next().expect("the sphere").id();
        let cap = cap(&mut world);
        for face in [whole, cap] {
            let [by_rows, by_search] = both_ways(&world, face);
            assert!(by_rows.len() > 200, "{}", by_rows.len());
            assert_eq!(by_rows.len(), by_search.len());
            // The same triangles, but for the diagonal chosen among four points on one circle of the chart: every
            // ring begins at one meridian, so the rings mirror each other in it, and the four points of two rings
            // next to it are such. A triangle that only one of the two has is one of those.
            for (ours, theirs) in [(&by_rows, &by_search), (&by_search, &by_rows)] {
                let alone = missing(ours, theirs);
                assert!(
                    alone.len() * 4 <= ours.len(),
                    "{} of {} differ",
                    alone.len(),
                    ours.len()
                );
                let unexplained: Vec<_> = alone.iter().filter(|&&&(_, on_circle)| !on_circle).collect();
                assert!(
                    unexplained.is_empty(),
                    "a triangle of one way alone is no choice among four points on one circle: {unexplained:?}"
                );
            }
        }
    }
}
