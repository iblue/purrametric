//! The refinement of the triangulation of a face: the points for the quality and the halvings of the rim.
//!
//! The refinement looks at every triangle the triangulation changed. A triangle that misses the quality gets a point
//! at the middle of its side that misses the quality most; if none of its sides does, of its longest side. A side
//! inside the face gets the point; a side of the rim is halved. A triangle that meets the quality but is turned against
//! the surface ([`facing`]) gets a point at the middle of its longest side as well, where that turns it back. Any other
//! triangle that meets the quality stays, whatever its shape: the triangulation is Delaunay in the chart of the steps,
//! which gives the triangles the best shape their points allow, and no point is put for a shape.
//!
//! A side of the mesh (along a pole, along the end of the surface) is halved at once; a side on a lane is halved
//! through its edge, for every face at it: the refinement names it ([`Mesher::refine`]) and goes on with its other
//! triangles, and its owner leads it through the new sample when the edge has it ([`Mesher::bend`]).
//!
//! The rim comes first: before any triangle is looked at, every side of the rim meets the quality, a side on a lane
//! by the samples its face asks of its edge before it is triangulated, a side of the mesh by its halvings
//! ([`Mesher::new`]). Then the triangles that miss the quality, the longest side in space first; equal ones by the
//! number of the triangle. The mesh is a function of the face and its samples.

use std::cmp::{Ordering, Reverse};
use std::collections::BinaryHeap;

use pm_geometric_algorithms::{Polygon, Sheet, Side, Triangulation, TriangulationError};
use pm_geometry::{ParameterAxis, Surface, SurfaceEval, periods_between, representative_from};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, compare_exact, equal_exact, largest_exact, orient, total_order_key,
};

use super::handler::{Handler, side_error};
use super::lattice::{Row, Rows};
use super::lay::Lay;
use super::rim::{Chain, RimPoint, RimSide};
use super::{Corner, MESH_MAX_POINTS, Meshed, Patch, facing, misses_quality, same_uv};
use crate::mesh::MeshQuality;

/// How near to a point of the mesh or to a side of the rim a point of a lattice may come, in distances of the points
/// of its row: half. Nearer, the triangle between the point and what it comes near to were less than half as high as
/// the triangles of the lattice are wide, and nothing mends it afterwards. Depends on nothing else.
const LATTICE_CLEARANCE: f64 = 0.5;

/// A triangle waiting to be looked at: the larger key first, then the smaller number.
///
/// Ordered by its fields in their order, all integers, so that the heap compares without floating point.
#[derive(PartialEq, Eq, PartialOrd, Ord)]
struct Waiting {
    key: i64,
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
    /// The side stays as it is: it has no middle between its ends that its triangles could take.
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
/// since it was looked at waits once in `coarse`, but on a surface every triangle of which meets the quality
/// ([`Handler::MEETS_ALWAYS`]), where none waits. Established by [`Mesher::new`] and kept by its methods.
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

    /// Refines until no triangle is left to look at: every triangle then meets the quality, but for those that wait
    /// for a side on a lane to be halved. Returns those sides, each once, from a vertex to a vertex on a sheet against
    /// it, in the order asked; the refinement goes on when its owner has led them through their new samples
    /// ([`Mesher::bend`]) and calls this again.
    ///
    /// # Cost
    /// O(points · log points); per point, side and triangle a closed form or one evaluation of the surface.
    pub(crate) fn refine(&mut self) -> Vec<(u32, u32, Sheet)> {
        while let Some(Waiting {
            triangle: Reverse(t),
            version,
            ..
        }) = self.coarse.pop()
        {
            if self.is_current(t, version) {
                self.look(t);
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
                && self.halve(t, i) == Halved::Done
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
    /// meets the quality nothing is looked at, and nothing waits.
    fn wait(&mut self, t: u32) {
        if H::MEETS_ALWAYS {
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
    /// side if none of its sides does. A triangle that meets it but is turned against the surface gets one at its
    /// longest side where that turns it back ([`Mesher::turning_side`]).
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
            if self.halve(t, worst) != Halved::Done {
                self.hold(t);
            }
            return;
        }
        if !self.handler.triangle_meets(&self.on, self.quality, &view.corners) {
            if self.is_full() {
                self.complete = false;
                return;
            }
            if let Some(i) = Mesher::<M, H>::longest(&view, halves)
                && self.halve(t, i) != Halved::Done
            {
                self.hold(t);
            }
            return;
        }
        if let Some(i) = self.turning_side(&view, halves) {
            if self.is_full() {
                self.complete = false;
                return;
            }
            // A side that cannot take its middle leaves the triangle as it is: it meets the quality.
            if self.halve(t, i) == Halved::Asked {
                self.hold(t);
            }
        }
    }

    /// The longest in space of the sides of the triangle `view` that `halves` gives a middle; empty where none has one.
    fn longest(view: &View, halves: [bool; 3]) -> Option<usize> {
        (0..3).filter(|&i| halves[i]).max_by(|&x, &y| {
            compare_exact(
                Mesher::<M, H>::length(view, x),
                Mesher::<M, H>::length(view, y),
                "measures of the sides of one triangle, of which the largest is chosen; a tie keeps the first",
            )
            .then(y.cmp(&x))
        })
    }

    /// The longest side of the triangle `view`, of those `halves` gives a middle, where the triangle is turned against
    /// the surface ([`facing`]) and that middle turns it back: both triangles it makes of it face as the surface does,
    /// beyond the linear resolution, and so does each it makes across the side at a side of the rim. Empty where the
    /// triangle is not turned, and where the middle does not mend it.
    ///
    /// A triangle the middle turns across the side is looked at in its turn, or a flip takes it away. At a side of the
    /// rim neither helps: on a face as narrow as the chords of its rim are high, a point between a chord and its curve
    /// only makes folds at the chord, and those further points beside them.
    ///
    /// # Cost
    /// O(1) for a triangle that is not turned; one evaluation of the surface for one that is.
    fn turning_side(&self, view: &View, halves: [bool; 3]) -> Option<usize> {
        if facing(&self.on, &view.corners) != Comparison::Less {
            return None;
        }
        let i = Mesher::<M, H>::longest(view, halves)?;
        let [opposite, from, to] = [i, (i + 1) % 3, (i + 2) % 3].map(|k| view.corners[k]);
        let middle = (self.lay.to_plane(from.uv) + self.lay.to_plane(to.uv)) * 0.5;
        let middle = Corner::at(&self.on, self.lay.to_uv(middle));
        let faces = |corners: [Corner; 3]| facing(&self.on, &corners) == Comparison::Greater;
        // The triangle across has the side from its corner j + 1, the end of it here, to its corner j + 2.
        let folds_at_the_rim = self.tri.across(view.triangle, i).is_some_and(|(across, j)| {
            let opposite = self.view(across).corners[j];
            let at_the_rim = |side: usize| self.tri.side(across, side % 3) != Side::Interior;
            (at_the_rim(j + 2) && !faces([opposite, to, middle]))
                || (at_the_rim(j + 1) && !faces([opposite, middle, from]))
        });
        (faces([opposite, from, middle]) && faces([opposite, middle, to]) && !folds_at_the_rim).then_some(i)
    }

    /// Halves side `i` of triangle `t`: an inner side and a side of the mesh at its middle in the chart, at once; a
    /// side on a lane is asked of its owner.
    fn halve(&mut self, t: u32, i: usize) -> Halved {
        let kind = self.tri.side(t, i);
        let (x, y) = Triangulation::side_ends(self.tri.corners(t), i);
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
    /// point found from the one before. A point is left out where it lies outside the face, and where it comes nearer
    /// than [`LATTICE_CLEARANCE`] of the distance of the points of its row to a point of the mesh or to a side of the
    /// rim, among the triangles its insertion would replace; a point on a side of the mesh is put on that side. A
    /// side along a pole has no length on the surface and keeps no point away. A row around a period begins at the
    /// coordinate `start`.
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
                let least = LATTICE_CLEARANCE * apart;
                let near = |distance: f64| {
                    compare_exact(
                        distance,
                        least,
                        "a distance of a point of a lattice against its clearance, which is the decision",
                    ) == Ordering::Less
                };
                let crowded = cavity.iter().any(|&(n, shift)| {
                    let corners = self.tri.placed_from(n, shift);
                    let vertices = self.tri.corners(n);
                    corners.iter().any(|&corner| near((corner - at).length()))
                        || (0..3).any(|j| {
                            let (a, b) = ((j + 1) % 3, (j + 2) % 3);
                            self.tri.side(n, j) != Side::Interior
                                && !self.is_along_a_pole(vertices[a], vertices[b])
                                && near(at.dist_to_segment(corners[a], corners[b]))
                        })
                });
                self.cavity = cavity;
                // On a side of the mesh the point belongs to the rim, however near its ends lie.
                let f = self.tri.placed(holding);
                let on_mesh_side = (0..3).any(|j| {
                    self.tri.side(holding, j) == Side::Splittable
                        && orient(f[(j + 1) % 3], f[(j + 2) % 3], at) == Ordering::Equal
                });
                if crowded && !on_mesh_side {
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
/// The region lies left of every side of the rim, or on neither side of one: where the face is narrower than the chord,
/// two of its lanes can have one line of the plane as their sides, and nothing lies between them. Where the region lies
/// right of a side alone, the loops have changed places though no two sides cross: one of two lanes closer than the
/// chord has a sample that lies beyond the straight side of the other. That is a crossing of the loops as well.
///
/// # Errors
/// As for [`Triangulation::closing`]: the chains cross, or bound no region. [`TriangulationError::Crossing`] also if the
/// region lies right of a side alone.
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
    if (0..chains.len()).any(|c| lies_right_of_a_side(&tri, c, chains[c].turns)) {
        return Err(TriangulationError::Crossing);
    }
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

/// True if the region of `tri` lies right of a side of its polygon `polygon`, which closes `turns` periods on, and not
/// left of it.
///
/// # Cost
/// Per side of the polygon the triangles around its start, and where none lies left of it those around its end.
fn lies_right_of_a_side(tri: &Triangulation, polygon: usize, turns: [i32; 2]) -> bool {
    let (vertices, sheets) = (&tri.input_vertices()[polygon], &tri.input_sheets()[polygon]);
    let n = vertices.len();
    (0..n).any(|i| {
        let j = (i + 1) % n;
        let turned = if j == 0 { turns } else { [0, 0] };
        let between = |d: usize| {
            i8::try_from(sheets[j][d] + turned[d] - sheets[i][d])
                .expect("a side of a polygon spans a few periods at most")
        };
        let (x, y) = (between(0), between(1));
        tri.rim_side_between(vertices[i], vertices[j], [x, y]).is_none()
            && tri.rim_side_between(vertices[j], vertices[i], [-x, -y]).is_some()
    })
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

    /// Checks the lattice of `surface` over `region` against the refinement alone: both meshes meet the quality, the
    /// one with the lattice with no more triangles.
    fn check_lattice(surface: Surface, region: Box2, distance: impl Fn(Vec3) -> f64) {
        let quality = MeshQuality::new(0.01, 0.2);
        let (with, alone) = crate::tessellate::handler::of(&surface, Both(surface.clone(), region, quality));
        for (mesh, what) in [(&with, "with the lattice"), (&alone, "alone")] {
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
            }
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
            let rim = outline.rim(
                |lane| edge_samples(lane.edge(), quality.chord(), quality.angle(), SpanSamples::Every),
                false,
            );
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
            let rim = outline.rim(
                |lane| edge_samples(lane.edge(), quality.chord(), quality.angle(), SpanSamples::Every),
                false,
            );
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
