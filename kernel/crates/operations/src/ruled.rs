//! The ruled side of an edge: the surface C(t) + s · n(t) that the normal n of a face sweeps along the curve C of its
//! edge, between two distances along the normal. On it lie the side face of a thickened sheet at a boundary edge
//! ([`crate::thicken`]) and the step face of a skin at a smooth edge between faces that move by different distances
//! ([`crate::skin`]).
//!
//! The side is in general a fit of the ruled surface. Special cases, each taken only where the curves that bound the
//! side lie on it and it meets the ruled surface where that is measured:
//!
//! | Edge | Side surface |
//! |---|---|
//! | its rulings lie in one plane: a line on a flat face, a circle or a ruling of a cylinder | the plane |
//! | a circle whose normal turns with it about its axis | the cylinder or the cone about that axis |
//! | the normal is the same along it: any edge of a flat face | the extrusion of the edge along the normal |

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    Cone, Curve, CurveEval, Cylinder, ExtrusionSurface, Frame, Line, NurbsSurface, PCurve, PCurveEval, Plane, Surface,
    SurfaceEval,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Vec3, atan2, classify, compare_exact, larger_tolerance, part_bound,
};
use pm_topology::{Facing, LaneRef};

/// The places along an edge and across the distances at which a side surface is measured against the ruled surface:
/// four parts, the ends, the middle and the quarters.
const SIDE_PLACES: usize = 4;

/// The line from `from` to `to`, over [0, its length]; none where they coincide.
pub(crate) fn line_between(from: Vec3, to: Vec3) -> Option<(Curve, f64)> {
    let along = (to - from).normalized()?;
    Some((Curve::Line(Line::new(from, along)), to.dist(from)))
}

/// The normal of the face of `lane` at the parameter `t` of its edge, on the side the face faces.
pub(crate) fn normal_along(lane: LaneRef<'_>, t: f64) -> Vec3 {
    let uv = lane.pcurve().eval(t);
    let face = lane.face();
    let sign = match face.facing() {
        Facing::Outward => 1.0,
        Facing::Inward => -1.0,
    };
    face.surface().normal(uv.x, uv.y) * sign
}

/// The kinds of side surfaces, the special cases before the general one ([`candidate`]).
#[derive(Clone, Copy, Debug)]
enum SideKind {
    /// The plane of a ruling and of the tangent of the edge there.
    Plane,
    /// The cylinder or the cone about the axis of a circle.
    AboutAxis,
    /// The extrusion of the edge along its normal.
    Extrusion,
    /// The fit of the ruled surface.
    Fit,
}

impl SideKind {
    /// All kinds, in the order they are tried: the special cases, each the ruled surface where it holds, then the
    /// fit of it, which every edge has.
    const ALL: [SideKind; 4] = [SideKind::Plane, SideKind::AboutAxis, SideKind::Extrusion, SideKind::Fit];
}

/// The side surface of the kind `kind` at the edge of `lane` between the distances `behind` and `front` along the
/// normal, over the parameters [t0, t1] of the edge; none where the edge has none of that kind. A candidate is only a
/// proposal: whoever takes one measures it ([`ruled_side`]).
///
/// # Cost
/// O(1) for the special cases; a fit of a surface for the general one.
fn candidate(kind: SideKind, lane: LaneRef<'_>, (t0, t1): (f64, f64), (behind, front): (f64, f64)) -> Option<Surface> {
    let edge = lane.edge();
    let curve = edge.curve();
    let middle = (t0 + t1) / 2.0;
    let (at, normal) = (curve.eval(middle), normal_along(lane, middle));
    match kind {
        SideKind::Plane => {
            let across = curve.derivatives(middle, 1).at(1).cross(normal).normalized()?;
            Some(Surface::Plane(Plane::new(Frame::new(at, across, normal)?)))
        }
        SideKind::AboutAxis => {
            let Curve::Circle(circle) = curve else {
                return None;
            };
            let frame = circle.frame();
            let outwards = (at - frame.origin()).normalized()?;
            let (lean, rise) = (normal.dot(outwards), normal.dot(frame.z()));
            let thickness = front - behind;
            match (
                classify(lean * thickness, LINEAR_RESOLUTION),
                classify(rise * thickness, LINEAR_RESOLUTION),
            ) {
                // The normal runs along the axis: the cylinder of the circle.
                (Comparison::Within, _) => Some(Surface::Cylinder(Cylinder::new(*frame, circle.radius()))),
                // The normal runs away from the axis: the plane of the circle, which is the kind before.
                (_, Comparison::Within) => None,
                // The normal leans: the cone whose rulings run along it, its axis turned so that it opens the way
                // they lean.
                _ => {
                    let opens = compare_exact(
                        lean * rise,
                        0.0,
                        "the product of the two parts of a direction: its sign tells whether they point one way",
                    ) == Ordering::Greater;
                    let axis = if opens { frame.z() } else { -frame.z() };
                    let about = Frame::new(frame.origin(), axis, frame.x())?;
                    Some(Surface::Cone(Cone::new(
                        about,
                        circle.radius(),
                        atan2(lean.abs(), rise.abs()),
                    )))
                }
            }
        }
        SideKind::Extrusion => Some(Surface::Extrusion(Arc::new(ExtrusionSurface::new(
            curve.clone(),
            normal,
        )))),
        SideKind::Fit => {
            let (us, vs) = (curve.spans(t0, t1), vec![behind, front]);
            let ruled = |t: f64, s: f64| Ok(curve.eval(t) + normal_along(lane, t) * s);
            // Along a ring edge the ruled surface closes over the period of the edge, and so does its fit.
            NurbsSurface::fit(us, vs, [edge.is_ring(), false], ruled)
                .ok()
                .map(|(fitted, _)| Surface::Nurbs(Arc::new(fitted)))
        }
    }
}

/// The curve of `curve` over [t0, t1] in the parameter plane of `surface` and how far the curve lies from it; none
/// where it has none.
pub(crate) fn on_side(surface: &Surface, curve: &Curve, (t0, t1): (f64, f64), closed: bool) -> Option<(PCurve, f64)> {
    let pcurve = match surface {
        // In a plane the curve has its curve in closed form, where it lies in the plane at all.
        Surface::Plane(plane) => curve.in_plane(plane, t0, t1)?.0,
        _ => curve.pcurve_on(surface, t0, t1, closed).ok()?.0,
    };
    let off = curve.deviation_on_surface(surface, &pcurve, t0, t1);
    Some((pcurve, off))
}

/// A side found by [`ruled_side`].
pub(crate) struct RuledSide {
    /// The surface.
    pub(crate) surface: Surface,
    /// Whether the normal of the face on it is that of the surface.
    pub(crate) facing: Facing,
    /// The curves of the images in its parameter plane, in the order given.
    pub(crate) images: Vec<PCurve>,
    /// The curves of the closing curves in its parameter plane, in the order given.
    pub(crate) closing: Vec<PCurve>,
    /// How far the curves may lie from the surface.
    pub(crate) deviation: f64,
}

/// Why no side was found: the images lie on no candidate, or on one but for the closing curve at this index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SideMiss {
    /// No candidate holds the images.
    Images,
    /// A candidate holds the images, but not the closing curve at this index.
    Closing(usize),
}

/// The ruled side at the edge of `lane` over the parameters `along` of the edge, between the distances `behind` and
/// `front` along the normal of its face: the first candidate ([`SideKind::ALL`], [`candidate`]) on which every curve
/// of `images` and of `closing` (each with its range) lies within `tol`, and which meets the ruled surface at
/// [`SIDE_PLACES`] parts along that range and across the distances, and on which `facing` tells the side the face
/// faces over the region of its images. The images run along the edge (closed where the edge is a ring), the
/// closing curves across it.
///
/// # Errors
/// [`SideMiss::Closing`] with the first closing curve that missed a candidate on which the images lie;
/// [`SideMiss::Images`] where no candidate holds the images.
///
/// # Cost
/// Per candidate the curves on it and [`SIDE_PLACES`]² projections; a fit of a surface for the general one.
pub(crate) fn ruled_side(
    lane: LaneRef<'_>,
    along: (f64, f64),
    (behind, front): (f64, f64),
    images: &[(&Curve, (f64, f64))],
    closing: &[(&Curve, (f64, f64))],
    tol: f64,
    facing: impl Fn(&Surface, Box2) -> Option<Facing>,
) -> Result<RuledSide, SideMiss> {
    let edge = lane.edge();
    let range = along;
    let holds = |off: f64| classify(off, tol) != Comparison::Greater;
    let mut missed: Option<usize> = None;
    for kind in SideKind::ALL {
        let Some(surface) = candidate(kind, lane, range, (behind, front)) else {
            continue;
        };
        let closed = edge.is_ring();
        let mut on = Vec::with_capacity(images.len());
        let mut deviation = 0.0;
        for (curve, over) in images {
            let Some((pcurve, off)) = on_side(&surface, curve, *over, closed) else {
                break;
            };
            deviation = larger_tolerance(deviation, off);
            on.push(pcurve);
        }
        if on.len() != images.len() || !holds(deviation) {
            continue;
        }
        let mut across = Vec::with_capacity(closing.len());
        let mut miss = None;
        for (k, (curve, over)) in closing.iter().enumerate() {
            match on_side(&surface, curve, *over, false) {
                Some((pcurve, off)) if holds(off) => {
                    deviation = larger_tolerance(deviation, off);
                    across.push(pcurve);
                }
                _ => {
                    miss = Some(k);
                    break;
                }
            }
        }
        if let Some(k) = miss {
            missed = missed.or(Some(k));
            continue;
        }
        // Against the ruled surface, inside the face: where the surface holds the boundary but bulges between, it
        // is not the side.
        let region = on
            .iter()
            .zip(images)
            .map(|(pcurve, (_, over))| pcurve.bounding_box(over.0, over.1))
            .fold(Box2::empty(), |all, part| all.union(&part))
            .expanded(LINEAR_RESOLUTION);
        let region = surface.domain(region).range;
        let meets = (0..=SIDE_PLACES).all(|i| {
            let t = part_bound(range.0, range.1, SIDE_PLACES, i);
            (0..=SIDE_PLACES).all(|j| {
                let s = part_bound(behind, front, SIDE_PLACES, j);
                let ruled = edge.curve().eval(t) + normal_along(lane, t) * s;
                holds(surface.project(ruled, region).1)
            })
        });
        if !meets {
            continue;
        }
        let Some(facing) = facing(&surface, region) else {
            continue;
        };
        return Ok(RuledSide {
            surface,
            facing,
            images: on,
            closing: across,
            deviation,
        });
    }
    Err(missed.map_or(SideMiss::Images, SideMiss::Closing))
}
