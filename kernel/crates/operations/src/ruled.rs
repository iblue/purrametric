//! The ruled side of an edge between two of its images: the surface whose lines join the points of equal share of
//! the ranges of both images. On it lie the side face of a thickened sheet at a boundary edge ([`crate::thicken`])
//! and the step face of a skin at a smooth edge between faces that move by different distances ([`crate::skin`]).
//! Where both images are the edge moved along the normal n of its face over its own range, it is the surface C(t) +
//! s · n(t) that the normal sweeps along the curve C of the edge; where an image runs on beyond an end of the edge or
//! ends before it, its lines lean, and the line between the ends of the images is the line that bounds it there.
//!
//! The side is in general a fit of that surface. Special cases, each taken only where the curves that bound the side
//! lie on it and it meets the surface between the images where that is measured:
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

/// An image of an edge that bounds its ruled side: the curve, the range of the image on it, whether the curve runs
/// against the edge, and the signed distance along the normal of the face at which the image lies.
#[derive(Clone, Copy)]
pub(crate) struct SideImage<'c> {
    /// The curve of the image.
    pub(crate) curve: &'c Curve,
    /// The range of the image on the curve, ascending.
    pub(crate) range: (f64, f64),
    /// Whether the curve runs against the edge.
    pub(crate) reversed: bool,
    /// The distance of the image along the normal of the face.
    pub(crate) distance: f64,
}

impl SideImage<'_> {
    /// The point of the image at the share `share` of its range, counted in the direction of the edge: 0 at the end of
    /// the image at the start of the edge, 1 at the other.
    fn at(&self, share: f64) -> Vec3 {
        let (from, to) = if self.reversed {
            (self.range.1, self.range.0)
        } else {
            self.range
        };
        self.curve.eval(from + share * (to - from))
    }
}

/// The point of the ruled side between `images` at the share `share` of their ranges and the share `across` of the
/// way from the first image to the second: the line between the points of equal share, from the first at 0 to the
/// second at 1.
fn between(images: &[SideImage<'_>; 2], share: f64, across: f64) -> Vec3 {
    images[0].at(share) * (1.0 - across) + images[1].at(share) * across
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

/// The side surface of the kind `kind` at the edge of `lane` between `images`, over the parameters [t0, t1] of the
/// edge; none where the edge has none of that kind. A candidate is only a proposal: whoever takes one measures it
/// ([`ruled_side`]). The fit has the parameter of the edge along it, t0 at the share 0 of the images and t1 at 1, and
/// across it the share of the way from the first image to the second.
///
/// # Cost
/// O(1) for the special cases; a fit of a surface for the general one.
fn candidate(kind: SideKind, lane: LaneRef<'_>, (t0, t1): (f64, f64), images: &[SideImage<'_>; 2]) -> Option<Surface> {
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
            let thickness = images[1].distance - images[0].distance;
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
            let (us, vs) = (curve.spans(t0, t1), vec![0.0, 1.0]);
            let ruled = |t: f64, across: f64| Ok(between(images, (t - t0) / (t1 - t0), across));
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

/// The ruled side at the edge of `lane` over the parameters `along` of the edge, between its two `images`: the first
/// candidate ([`SideKind::ALL`], [`candidate`]) on which both images (each over its range) and every curve of
/// `closing` (with its range) lie within `tol`, which meets the surface between the images ([`between`]) at
/// [`SIDE_PLACES`] parts along their shares and across, and on which `facing` tells the side the face faces over the
/// region of its images. The images run along the edge (closed where the edge is a ring), the closing curves across
/// it.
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
    images: &[SideImage<'_>; 2],
    closing: &[(&Curve, (f64, f64))],
    tol: f64,
    facing: impl Fn(&Surface, Box2) -> Option<Facing>,
) -> Result<RuledSide, SideMiss> {
    let edge = lane.edge();
    let range = along;
    let holds = |off: f64| classify(off, tol) != Comparison::Greater;
    let mut missed: Option<usize> = None;
    for kind in SideKind::ALL {
        let Some(surface) = candidate(kind, lane, range, images) else {
            continue;
        };
        let closed = edge.is_ring();
        let mut on = Vec::with_capacity(images.len());
        let mut deviation = 0.0;
        for image in images {
            let Some((pcurve, off)) = on_side(&surface, image.curve, image.range, closed) else {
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
        // Against the surface between the images, inside the face: where the surface holds the boundary but bulges
        // between, it is not the side.
        let region = on
            .iter()
            .zip(images)
            .map(|(pcurve, image)| pcurve.bounding_box(image.range.0, image.range.1))
            .fold(Box2::empty(), |all, part| all.union(&part))
            .expanded(LINEAR_RESOLUTION);
        let region = surface.domain(region).range;
        let meets = (0..=SIDE_PLACES).all(|i| {
            let share = part_bound(0.0, 1.0, SIDE_PLACES, i);
            (0..=SIDE_PLACES).all(|j| {
                let across = part_bound(0.0, 1.0, SIDE_PLACES, j);
                holds(surface.project(between(images, share, across), region).1)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_lines_between_two_images_join_their_points_of_equal_share_in_the_direction_of_the_edge() {
        // The edge along x over [0, 10] on the ground, moved up by 2 along its normal: one image along it, one against
        // it, over the same points. Their lines stand upright, as the rulings C(t) + s · n(t) of the moved edge do.
        let along = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 2.0), Vec3::X));
        let against = Curve::Line(Line::new(Vec3::new(10.0, 0.0, 0.0), -Vec3::X));
        let images = [
            SideImage {
                curve: &against,
                range: (0.0, 10.0),
                reversed: true,
                distance: 0.0,
            },
            SideImage {
                curve: &along,
                range: (0.0, 10.0),
                reversed: false,
                distance: 2.0,
            },
        ];
        for (share, across) in [(0.0, 0.0), (0.3, 0.5), (1.0, 1.0)] {
            let expected = Vec3::new(10.0 * share, 0.0, 2.0 * across);
            assert!(
                between(&images, share, across).dist(expected) < 1e-12,
                "{share}, {across}"
            );
        }
        // An image that runs on beyond the end of the edge to x = 12: its lines lean, and the last one joins the ends.
        let longer = SideImage {
            range: (0.0, 12.0),
            ..images[1]
        };
        let leaning = [images[0], longer];
        assert!(between(&leaning, 1.0, 1.0).dist(Vec3::new(12.0, 0.0, 2.0)) < 1e-12);
        assert!(between(&leaning, 1.0, 0.0).dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-12);
        assert!(between(&leaning, 0.5, 1.0).dist(Vec3::new(6.0, 0.0, 2.0)) < 1e-12);
    }
}
