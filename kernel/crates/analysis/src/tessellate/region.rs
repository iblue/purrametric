//! A face in the parameter plane of its surface before any refinement: its lanes sampled by their curves alone, its
//! rim and the triangulation of it. The mass properties integrate over its triangles and correct its sides on lanes
//! to the curves of the lanes; they need neither the quality of a mesh nor a shape, so there the region keeps
//! samples of its own and shares none with the faces beside it ([`PlaneRegion::new`]). Whoever needs what several
//! faces cover, each without a point inside, takes their regions with the samples of the edges between them shared
//! ([`regions_among`]).

use std::collections::BTreeMap;

use pm_geometric_algorithms::{Triangulation, TriangulationError};
use pm_geometry::{PCurve, PCurveEval, SurfaceEval, periods_between};
use pm_numerics::{Vec2, same_parameter, smallest_exact, total_order_key};
use pm_oriented_geometry::prelude::*;
use pm_topology::{EdgeId, FaceId, FaceRef, LaneRef, World};
use pm_trace::{Module, map_slots};

use super::edges::{SpanSamples, edge_samples};
use super::lay::Lay;
use super::refine::triangulate;
use super::rim::{Outline, Rim};
use super::{finer_boundary_chord, invalid_face};
use crate::mesh::{BoundaryMesh, MeshQuality};

/// A side of the triangulation of a [`PlaneRegion`] that lies on a lane: the chord from `uv.0` to `uv.1`, whose
/// curve in the parameter plane runs from the parameter `t.0` to `t.1` of the lane, shifted by `shift` (whole periods,
/// so that it meets the chord at `uv.0` up to the rounding by which the curves of two lanes meet at a vertex). The
/// face lies left of the chord in that direction.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LaneSide<'w> {
    pub(crate) lane: LaneRef<'w>,
    pub(crate) t: (f64, f64),
    pub(crate) uv: (Vec2, Vec2),
    pub(crate) shift: Vec2,
}

impl LaneSide<'_> {
    /// Whether the curve of the side is its chord, so that no region lies between them: a line of the parameter plane
    /// whose ends are those of the chord within the parameter resolution. The ends may lie apart at a vertex, where the
    /// chord begins at the point its lanes share.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn is_straight(&self) -> bool {
        let pcurve = self.lane.pcurve();
        let same = |t: f64, end: Vec2| {
            let on_curve = pcurve.eval(t) + self.shift;
            same_parameter(on_curve.x, end.x) && same_parameter(on_curve.y, end.y)
        };
        matches!(pcurve, PCurve::Line2(_)) && same(self.t.0, self.uv.0) && same(self.t.1, self.uv.1)
    }
}

/// A face in the parameter plane of its surface (see the module).
///
/// Invariants: `tri` is the triangulation of `rim` in `lay`, and `uvs` holds the (u, v) of each of its vertices, in
/// the first period of every direction in which the face closes. Established by [`PlaneRegion::new`].
pub(crate) struct PlaneRegion<'w> {
    face: FaceRef<'w>,
    rim: Rim<'w>,
    lay: Lay,
    tri: Triangulation,
    uvs: Vec<Vec2>,
}

impl<'w> PlaneRegion<'w> {
    /// The region of `face`, its lanes sampled to `quality` with only the points the chord and the angle ask for
    /// ([`SpanSamples::AsNeeded`]); where the polygons of two loops cross because the loops lie closer than the chord,
    /// the boundary is sampled at half the chord, and so on until they do not.
    ///
    /// # Preconditions
    /// The face is bounded: where no loop closes it, its surface ends. Loops that still cross when sampled at half the
    /// minimum size, and loops that bound no region, raise [`pm_errors::BugKind::Inconsistent`] with the face.
    ///
    /// # Cost
    /// O(boundary points · log boundary points) for the triangulation, repeated for every halving of the chord.
    pub(crate) fn new(face: FaceRef<'w>, quality: MeshQuality) -> PlaneRegion<'w> {
        let mut chord = quality.chord();
        loop {
            let sampled = PlaneRegion::with_samples(face, quality, |lane| {
                edge_samples(lane.edge(), chord, quality.angle(), SpanSamples::AsNeeded)
            });
            match sampled {
                Ok(region) => return region,
                Err(TriangulationError::Open) => invalid_face(face, "its loops bound no region".to_string()),
                // The polylines of two loops cross because the loops lie closer than the chord: sample the boundary
                // finer.
                Err(TriangulationError::Crossing) => {
                    chord = finer_boundary_chord(chord)
                        .unwrap_or_else(|| invalid_face(face, format!("its loops cross at a chord of {chord}")));
                }
            }
        }
    }

    /// The region of `face` with the samples `samples` gives for the edge of each of its lanes, ascending along the
    /// curve of the edge.
    ///
    /// # Errors
    /// [`TriangulationError::Crossing`] if the polygons of two loops cross with these samples;
    /// [`TriangulationError::Open`] if the loops bound no region.
    ///
    /// # Cost
    /// O(boundary points · log boundary points) for the triangulation.
    fn with_samples(
        face: FaceRef<'w>,
        quality: MeshQuality,
        samples: impl Fn(LaneRef<'w>) -> Vec<f64>,
    ) -> Result<PlaneRegion<'w>, TriangulationError> {
        let outline = Outline::new(face);
        let lay = Lay::new(face.surface(), outline.region(), quality, outline.closes());
        let rim = outline.rim(samples);
        let (tri, uvs, _, _) = triangulate(face.surface(), &lay, &rim.chains, None, true)?;
        Ok(PlaneRegion {
            face,
            rim,
            lay,
            tri,
            uvs,
        })
    }

    /// The triangulation of the region as a mesh of its own ([`BoundaryMesh`]): its triangles in (u, v),
    /// counterclockwise seen from outside the face, with one corner per place of the parameter plane; where the face
    /// closes around a period, a sample is a corner once on every sheet a triangle takes it from.
    ///
    /// # Cost
    /// O(triangles · log triangles), one map of the corners.
    pub(crate) fn boundary_mesh(&self) -> BoundaryMesh {
        let mirrored = self.face.is_uv_mirrored();
        let mut index: BTreeMap<(i64, i64), u32> = BTreeMap::new();
        let mut uvs: Vec<Vec2> = Vec::new();
        let mut triangles = Vec::with_capacity(3 * self.triangle_count());
        for [a, b, c] in self.triangles() {
            // Seen from outside a face that is mirrored against its parameter plane the triangle turns the other way.
            let corners = if mirrored { [a, c, b] } else { [a, b, c] };
            for uv in corners {
                let key = (total_order_key(uv.x), total_order_key(uv.y));
                let at = *index.entry(key).or_insert_with(|| {
                    uvs.push(uv);
                    (uvs.len() - 1) as u32
                });
                triangles.push(at);
            }
        }
        BoundaryMesh { uvs, triangles }
    }

    /// The triangles in the parameter plane, each as its three corners in (u, v), counterclockwise; where the face
    /// closes around a period, each on the sheets on which its corners are a triangle.
    pub(crate) fn triangles(&self) -> impl Iterator<Item = [Vec2; 3]> + '_ {
        self.tri.triangles().map(|t| {
            let (c, sheets) = (self.tri.corners(t), self.tri.sheets(t));
            [0, 1, 2].map(|k| {
                self.lay.on_sheet(
                    self.uvs[c[k] as usize],
                    [i32::from(sheets[k][0]), i32::from(sheets[k][1])],
                )
            })
        })
    }

    /// The number of triangles.
    pub(crate) fn triangle_count(&self) -> usize {
        self.tri.triangles().count()
    }

    /// The sides of the triangulation on lanes, one per pair of neighbouring sampled points of every lane, each on
    /// the sheet of its start.
    pub(crate) fn lane_sides(&self) -> Vec<LaneSide<'w>> {
        let (pu, pv) = self.face.surface().periods();
        let whole = |d: f64, p: Option<f64>| p.map_or(0.0, |p| periods_between(0.0, d, p) * p);
        let mut sides = Vec::new();
        for (l, lane) in self.rim.lanes.iter().enumerate() {
            for j in 0..lane.ts.len() - 1 {
                let place = |j: usize| {
                    let (uv, sheet) = self.rim.sample_point(l, j);
                    self.lay.on_sheet(uv, sheet)
                };
                let uv = (place(j), place(j + 1));
                let t = (lane.ts[j], lane.ts[j + 1]);
                // At a vertex the chord begins at the point every lane there shares, which lies off this curve by
                // the rounding at the vertex; the curve moves by whole periods only.
                let off = uv.0 - lane.lane.pcurve().eval(t.0);
                sides.push(LaneSide {
                    lane: lane.lane,
                    t,
                    uv,
                    shift: Vec2::new(whole(off.x, pu), whole(off.y, pv)),
                });
            }
        }
        sides
    }
}

/// The regions of the faces `asked` of `world`, in their order, each with the chord it samples its boundary from: the
/// edges of these faces are sampled by their curves, every one at the finest chord of the faces among them at it and
/// with the angle of `quality`, so that two of the faces meet at an edge between them in the same points. A face
/// whose loops cross with these samples, because they lie closer than its chord, asks for the finer chord
/// ([`finer_boundary_chord`]), and the regions are made again. No face beside these is asked for anything.
///
/// # Preconditions
/// The faces exist, each once, and are bounded; every chord is positive and at most that of `quality`. Loops that
/// still cross at the finest chord, and loops that bound no region, raise [`pm_errors::BugKind::Inconsistent`] with the
/// face.
///
/// # Cost
/// The samples of the edges of the faces and one triangulation of the boundary per face, spread over the threads; once
/// more for every round in which the loops of a face cross.
pub(crate) fn regions_among<'w>(
    world: &'w World,
    asked: &[(FaceId, f64)],
    quality: MeshQuality,
) -> Vec<PlaneRegion<'w>> {
    let mut chords: BTreeMap<FaceId, f64> = asked.iter().copied().collect();
    loop {
        let mut samples: BTreeMap<EdgeId, Vec<f64>> = BTreeMap::new();
        for &(f, _) in asked {
            for lane in world.face(f).lanes() {
                let edge = lane.edge();
                samples.entry(edge.id()).or_insert_with(|| {
                    let chord = smallest_exact(
                        edge.faces().filter_map(|at| chords.get(&at.id()).copied()),
                        quality.chord(),
                        "chords asked for by the faces at an edge, the finest of which serves all; a tie changes nothing",
                    );
                    edge_samples(edge, chord, quality.angle(), SpanSamples::Every)
                });
            }
        }
        let regions = map_slots(Module::Analysis, asked, |&(f, _)| {
            PlaneRegion::with_samples(world.face(f), quality, |lane| {
                samples
                    .get(&lane.edge().id())
                    .expect("every edge of a face asked is sampled")
                    .clone()
            })
        });
        let mut crossed = false;
        for (&(f, _), region) in asked.iter().zip(&regions) {
            match region {
                Ok(_) => {}
                Err(TriangulationError::Open) => invalid_face(world.face(f), "its loops bound no region".to_string()),
                Err(TriangulationError::Crossing) => {
                    let chord = chords[&f];
                    let finer = finer_boundary_chord(chord).unwrap_or_else(|| {
                        invalid_face(world.face(f), format!("its loops cross at a chord of {chord}"))
                    });
                    chords.insert(f, finer);
                    crossed = true;
                }
            }
        }
        if !crossed {
            return regions
                .into_iter()
                .map(|region| region.unwrap_or_else(|_| unreachable!("no face crossed in this round")))
                .collect();
        }
    }
}
