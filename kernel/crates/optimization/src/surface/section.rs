//! A swept limit surface. The two rims have identical cubic control
//! polygons. A single row spans the extrusion. A separate constrained
//! triangulation fills the caps independently of the volume discretization.

use std::collections::BTreeMap;

use pm_geometric_algorithms::{Polygon, Triangulation};
use pm_numerics::{Vec2, Vec3, smaller_exact};
use pm_topology::FaceId;

use super::chart::Projection;
use super::fit::Run;
use super::{Boundary, Design, Domain, Grid, Net, Patch, SIDES};

/// Reserve half the width of a single cell between opposite fitted
/// crossings, a quarter from either centre towards its exposed side.
const CROSSING_MARGIN: f64 = 0.25;
/// Moving one quarter of the shortest altitude leaves half the separation
/// between opposing collar rows of the two incident caps.
const COLLAR_INSET: f64 = 0.25;

/// A side of the material in the section, oriented with the interior to
/// the left. The observed crossing is between the two sample centres.
struct Side {
    end: usize,
    start: Vec2,
    crossing: Vec2,
    patch: Patch,
    source: Option<FaceId>,
}

/// One rim point and the identity of the outgoing wall.
struct Control {
    point: Vec2,
    patch: Patch,
    source: Option<FaceId>,
    fixed: bool,
}

impl Projection {
    /// Position in the section of a node of the footprint grid.
    fn section_point(&self, grid: &Grid, node: usize) -> Vec2 {
        let width = self.count[0] + 1;
        Vec2::new(grid.at(self.axes[0], node % width), grid.at(self.axes[1], node / width))
    }

    /// The position of a section point in the frame of the fitted brick.
    pub(super) fn lift(&self, p: Vec2, height: f64) -> Vec3 {
        let [u, v, w] = self.axes;
        let mut local = [0.0; 3];
        local[u] = p.x;
        local[v] = p.y;
        local[w] = height;
        Vec3::from(local)
    }

    fn project(&self, point: Vec3) -> Vec2 {
        Vec2::new(point[self.axes[0]], point[self.axes[1]])
    }

    /// The bottom edge of an exposed wall runs with the occupied column on its left.
    fn wall(&self, domain: &Domain, design: &Design, id: usize, layer: usize, s: usize) -> (usize, Side) {
        let grid = &domain.grid;
        let nodes = self.corners(id);
        let corners = SIDES[s];
        let at = (0..corners.len())
            .find(|&j| corners[j] < 4 && corners[(j + 1) % corners.len()] < 4)
            .expect("one bottom edge per wall");
        let first = nodes[corners[at]];
        let end = nodes[corners[(at + 1) % corners.len()]];
        let start = self.section_point(grid, first);
        let other = self.section_point(grid, end);
        let i = self.index(grid, id, layer);
        let side = self.side(s);
        let next = grid.neighbors(i)[side];
        let patch = match domain.patch(i, side, next.is_none()) {
            Patch::Free if grid.block && next.is_none() => Patch::Wall(side),
            label => label,
        };
        let mut crossing = (start + other) * 0.5;
        if let Some(j) = next
            && patch == Patch::Free
            && let Some(t) = design.crossing(i, j)
        {
            let from = self.project(grid.frame.local(domain.centers[i]));
            let to = self.project(grid.frame.local(domain.centers[j]));
            let t = pm_numerics::clamp_exact(
                t,
                CROSSING_MARGIN,
                1.0 - CROSSING_MARGIN,
                "leave at least half the thickness of a material or void cell",
            );
            crossing = from + (to - from) * t;
        }
        (
            first,
            Side {
                end,
                start,
                crossing,
                patch,
                source: domain.interfaces.get(&(i, side)).copied(),
            },
        )
    }
}

/// An exact straight wall needs a control only to bound the aspect ratio
/// of its incident cap polygons. One per eight cells at the coarsest fit.
const STRAIGHT_CELLS: usize = 8;

/// A simple chain of observed sides. A transition to or from a protected
/// wall fixes a control point and starts a separate cubic run.
struct Loop {
    sides: Vec<Side>,
}

impl Loop {
    fn collect(
        domain: &Domain,
        design: &Design,
        projection: Projection,
        columns: &[Option<usize>],
    ) -> Option<Vec<Self>> {
        let mut edges = BTreeMap::new();
        for (i, &height) in columns.iter().enumerate() {
            let Some(layer) = height else { continue };
            for (s, next) in projection.neighbors(i).into_iter().enumerate() {
                if next.is_some_and(|j| columns[j].is_some()) {
                    continue;
                }
                let (node, side) = projection.wall(domain, design, i, layer, s);
                if edges.insert(node, side).is_some() {
                    return None;
                }
            }
        }
        let mut loops = Vec::new();
        while let Some((start, first)) = edges.pop_first() {
            let mut sides = vec![first];
            while sides.last()?.end != start {
                sides.push(edges.remove(&sides.last()?.end)?);
            }
            loops.push(Self { sides });
        }
        Some(loops)
    }

    fn controls(&self, grid: &Grid, projection: Projection, pitch: f64, refinement: usize) -> Option<Vec<Control>> {
        let n = self.sides.len();
        let mut breaks: Vec<_> = (0..n)
            .filter(|&i| self.sides[i].patch != self.sides[(i + n - 1) % n].patch)
            .collect();
        let cyclic = breaks.is_empty();
        if cyclic {
            breaks.push(0);
        }
        breaks.push(breaks[0] + n);
        let mut polygon = Vec::new();
        for pair in breaks.windows(2) {
            let (start, end) = (pair[0], pair[1]);
            let segment = |i: usize| &self.sides[i % n];
            let patch = segment(start).patch;
            if patch != Patch::Free {
                let spans = (end - start).div_ceil(STRAIGHT_CELLS / refinement);
                for k in 0..spans {
                    let j = (k as u64 * (end - start) as u64 / spans as u64) as usize;
                    let s = segment(start + j);
                    polygon.push(Control {
                        point: s.start,
                        patch,
                        source: s.source,
                        fixed: true,
                    });
                }
                continue;
            }
            let mut points = Vec::with_capacity(end - start + 2);
            if !cyclic {
                points.push(segment(start).start);
            }
            points.extend((start..end).map(|i| segment(i).crossing));
            if !cyclic {
                points.push(segment(end).start);
            }
            let mut fitted = Run { points, cyclic }.fit(pitch, refinement)?;
            if !cyclic {
                fitted.pop();
            }
            for (i, p) in fitted.into_iter().enumerate() {
                let fixed = !cyclic && i == 0;
                let point = if fixed {
                    p
                } else {
                    let v = grid.frame.global(projection.lift(p, grid.at(projection.axes[2], 0)));
                    projection.project(grid.frame.local(grid.confine(v, true)))
                };
                polygon.push(Control {
                    point,
                    patch,
                    source: None,
                    fixed,
                });
            }
        }
        (polygon.len() >= 3).then_some(polygon)
    }
}

/// The cap and wall topology for one set of oriented cubic controls.
struct Profile {
    loops: Vec<Vec<Control>>,
}

impl Profile {
    fn build(self, domain: &Domain, projection: Projection) -> Option<Boundary> {
        let grid = &domain.grid;
        let loops: Vec<_> = self
            .loops
            .iter()
            .map(|chain| Polygon::closed(chain.iter().map(|p| p.point).collect(), false))
            .collect();
        let triangles = Triangulation::new(&loops).ok()?;
        let n = triangles.points().len();
        if n != self.loops.iter().map(Vec::len).sum::<usize>() {
            return None;
        }
        let mut widths = vec![f64::INFINITY; n];
        for t in triangles.triangles().filter(|&t| triangles.contains(t)) {
            let ids = triangles.corners(t);
            for j in 0..3 {
                let v = ids[j] as usize;
                let here = triangles.point(ids[j]);
                let d = here.dist_to_segment(triangles.point(ids[(j + 1) % 3]), triangles.point(ids[(j + 2) % 3]));
                widths[v] = smaller_exact(widths[v], d, "nearest opposite side in the fan");
            }
        }
        let mut inner = Vec::with_capacity(n);
        for (chain, indices) in self.loops.iter().zip(triangles.input_vertices()) {
            let m = chain.len();
            for (i, p) in chain.iter().enumerate() {
                let to = (chain[(i + 1) % m].point - p.point).normalized()?;
                let from = (p.point - chain[(i + m - 1) % m].point).normalized()?;
                let normal = (from + to).perpendicular().normalized()?;
                let distance = widths[indices[i] as usize] * COLLAR_INSET;
                inner.push(p.point + normal * distance);
            }
        }
        let mut positions = Vec::with_capacity(4 * n);
        let mut locked = vec![false; 4 * n];
        let axis = projection.axes[2];
        let ends = [grid.at(axis, 0), grid.at(axis, grid.n[axis])];
        for (layer, z) in ends.into_iter().enumerate() {
            for (i, p) in self.loops.iter().flatten().enumerate() {
                positions.push(grid.frame.global(projection.lift(p.point, z)));
                locked[layer * n + i] = p.fixed;
            }
        }
        for z in ends {
            positions.extend(inner.iter().map(|&p| grid.frame.global(projection.lift(p, z))));
        }
        let mut net = Net::default();
        for (chain, indices) in self.loops.iter().zip(triangles.input_vertices()) {
            for (i, p) in chain.iter().enumerate() {
                let a = indices[i] as usize;
                let b = indices[(i + 1) % indices.len()] as usize;
                net.add(vec![b, a, a + 2 * n, b + 2 * n], Patch::Cap, None).ok()?;
                net.add(vec![a + n, b + n, b + 3 * n, a + 3 * n], Patch::Cap, None)
                    .ok()?;
                net.add(vec![a, b, b + n, a + n], p.patch, p.source).ok()?;
            }
        }
        for triangle in triangles.triangles().filter(|&t| triangles.contains(t)) {
            let [a, b, c] = triangles.corners(triangle).map(|v| v as usize + 2 * n);
            net.add(vec![c, b, a], Patch::Cap, None).ok()?;
            net.add(vec![a + n, b + n, c + n], Patch::Cap, None).ok()?;
        }
        net.finish(grid, positions.clone(), positions, &locked, false).ok()
    }
}

impl Domain {
    pub(crate) fn section(&self, design: &Design, refinement: usize) -> Option<Boundary> {
        let grid = &self.grid;
        if !grid.extrude || grid.polar() || design.field().is_empty() || grid.mirror[..2].iter().any(|&v| v) {
            return None;
        }
        let columns: Vec<_> = design.material[..grid.n[0] * grid.n[1]]
            .iter()
            .map(|&m| m.then_some(0))
            .collect();
        Projection::new(grid, 2).sweep(self, design, &columns, refinement)
    }
}

impl Projection {
    /// Build the SubD profile of the occupied columns, with the cap planes at the ends of the stock.
    pub(super) fn sweep(
        &self,
        domain: &Domain,
        design: &Design,
        columns: &[Option<usize>],
        refinement: usize,
    ) -> Option<Boundary> {
        let grid = &domain.grid;
        let width = |a: usize| (grid.at(a, grid.n[a]) - grid.at(a, 0)) / grid.n[a] as f64;
        let pitch = smaller_exact(width(self.axes[0]), width(self.axes[1]), "nominal section spacing");
        let loops = Loop::collect(domain, design, *self, columns)?
            .into_iter()
            .map(|l| l.controls(grid, *self, pitch, refinement))
            .collect::<Option<_>>()?;
        Profile { loops }.build(domain, *self)
    }
}
