//! A face in the parameter plane of its surface before any refinement: its lanes sampled by their curves alone, its
//! rim and the triangulation of it. The mass properties integrate over its triangles and correct its sides on lanes
//! to the curves of the lanes; they need neither the quality of a mesh nor a shape, so the region keeps samples of its
//! own and shares none with the faces beside it.

use std::cmp::Ordering;

use pm_geometric_algorithms::{Triangulation, TriangulationError};
use pm_geometry::{PCurveEval, SurfaceEval, periods_between};
use pm_numerics::{Vec2, compare_exact};
use pm_topology::{FaceRef, LaneRef};

use super::edges::{SpanSamples, edge_samples};
use super::lay::Lay;
use super::refine::triangulate;
use super::rim::{Outline, Rim};
use super::{FINEST_BOUNDARY_CHORD, invalid_face};
use crate::mesh::MeshQuality;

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
        let outline = Outline::new(face);
        let lay = Lay::new(face.surface(), outline.region(), quality, outline.closes());
        let mut chord = quality.chord();
        loop {
            let rim = outline.rim(|lane| edge_samples(lane.edge(), chord, quality.angle(), SpanSamples::AsNeeded));
            match triangulate(face.surface(), &lay, &rim.chains, None, true) {
                Ok((tri, uvs, _, _)) => {
                    return PlaneRegion {
                        face,
                        rim,
                        lay,
                        tri,
                        uvs,
                    };
                }
                Err(TriangulationError::Open) => invalid_face(face, "its loops bound no region".to_string()),
                Err(TriangulationError::Crossing) => {
                    // The polylines of two loops cross because the loops lie closer than the chord: sample the
                    // boundary finer.
                    let finest = compare_exact(
                        chord,
                        FINEST_BOUNDARY_CHORD,
                        "a chord halved from the quality against the finest one, which is the bound of the halving: \
                         a chord at it is not halved again",
                    ) != Ordering::Greater;
                    if finest {
                        invalid_face(face, format!("its loops cross at a chord of {chord}"));
                    }
                    chord /= 2.0;
                }
            }
        }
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
