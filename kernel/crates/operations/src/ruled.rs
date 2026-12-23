//! The ruled side of an edge between two of its images: the surface whose lines join the points of equal share of
//! the ranges of both images. On it lie the side face of a thickened sheet at a boundary edge ([`crate::thicken`])
//! and the step face of a skin at a smooth edge between faces that move by different distances ([`crate::skin`]).
//! Where both images are the edge moved along the normal n of its face over its own range, it is the surface C(t) +
//! s · n(t) that the normal sweeps along the curve C of the edge; where an image runs on beyond an end of the edge or
//! ends before it, its lines lean, and the line between the ends of the images is the line that bounds it there.
//! On an analytic side (the special cases below) any curve on it between the ends of the images may bound it there
//! instead: the section of the side with a face beside it that does not hold that line.
//!
//! The side is the ruled loft between the two images ([`ruled_loft`]): exact, with the images as its u lines at v = 0
//! and v = 1 and the lines at the ends of the edge as its v lines at u = 0 and u = 1, so that the curves of all four in
//! its parameter plane come from the construction. Beyond the ends of the edge it runs straight on, each image along
//! its tangent at the end: the images are given over their ranges, and continued each by its own curve they would
//! leave the rulings at different rates, which creases the surface beside the face. Special cases are analytic
//! surfaces that are that loft within the tolerance, taken for the closed forms of what follows; each is taken only
//! where the curves that bound the side lie on it and it meets the loft at [`SIDE_PLACES`] parts along and across:
//!
//! | Edge | Side surface |
//! |---|---|
//! | its rulings lie in one plane: a line on a flat face, a circle or a ruling of a cylinder | the plane |
//! | a circle whose rulings turn with it about its axis | the cylinder or the cone about that axis |
//! | every other edge, and where no special case holds | the ruled loft |

use std::cmp::Ordering;
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    Cone, Curve, CurveEval, Cylinder, Frame, Line, Line2, LoftBlend, LoftSection, LoftSurface, PCurve, PCurveEval,
    Plane, SectionMap, Surface, SurfaceEval,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Range, Vec2, Vec3, atan2, classify, compare_exact, larger_tolerance,
    part_bound,
};
use pm_topology::{Facing, LaneRef};

/// The places along an edge and across the distances at which a side surface is measured against the ruled loft:
/// four parts, the ends, the middle and the quarters.
const SIDE_PLACES: usize = 4;

/// The share of the images, and of the way across from the first to the second, at which the facing of a side is
/// read: the middle of the ruled loft, inside the face.
const MIDDLE_SHARE: f64 = 0.5;

/// The line from `from` to `to`, over [0, its length]; none where they coincide.
pub(crate) fn line_between(from: Vec3, to: Vec3) -> Option<(Curve, f64)> {
    let along = (to - from).normalized()?;
    Some((Curve::Line(Line::new(from, along)), to.dist(from)))
}

/// An image of an edge that bounds its ruled side: the curve, the range of the image on it and whether the curve runs
/// against the edge.
#[derive(Clone, Copy)]
pub(crate) struct SideImage<'c> {
    /// The curve of the image.
    pub(crate) curve: &'c Curve,
    /// The range of the image on the curve, ascending and not empty.
    pub(crate) range: (f64, f64),
    /// Whether the curve runs against the edge.
    pub(crate) reversed: bool,
}

impl SideImage<'_> {
    /// The parameters of the curve at the share 0 and at the share 1 of the range, counted in the direction of the
    /// edge: the end of the image at the start of the edge first.
    fn ends(&self) -> (f64, f64) {
        if self.reversed {
            (self.range.1, self.range.0)
        } else {
            self.range
        }
    }

    /// The point of the image at the share `share` of its range, counted in the direction of the edge: 0 at the end of
    /// the image at the start of the edge, 1 at the other.
    fn at(&self, share: f64) -> Vec3 {
        let (from, to) = self.ends();
        self.curve.eval(from + share * (to - from))
    }
}

/// The end of an edge at which a line closes its side.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SideEnd {
    /// At the start of the edge: the share 0 of the images.
    Start,
    /// At its end: the share 1.
    End,
}

impl SideEnd {
    /// The share of the images at this end.
    fn share(self) -> f64 {
        match self {
            SideEnd::Start => 0.0,
            SideEnd::End => 1.0,
        }
    }
}

/// A curve that closes a ruled side at an end of the edge, from the end of one image there to the end of the other: on
/// the ruled loft its line there, on an analytic side any curve on it.
#[derive(Clone, Copy)]
pub(crate) struct SideClosing<'c> {
    /// The curve: a line ([`Curve::Line`]) on the ruled loft.
    pub(crate) curve: &'c Curve,
    /// Its range, ascending.
    pub(crate) range: (f64, f64),
    /// The end of the edge it closes.
    pub(crate) end: SideEnd,
    /// The image (0 or 1, in the order of the images) at whose end it starts; it ends at the other.
    pub(crate) from: usize,
}

/// The ruled loft between `images`, the general side: the loft of degree 1 between the two curves, each over its
/// range by the share counted in the direction of the edge ([`SectionMap::Affine`]), the first at v = 0 and the second
/// at v = 1. S(u, v) = (1 − v) · I₀(u) + v · I₁(u), the line between the points of equal share u. A ring where both
/// images are, with the period 1 in u.
///
/// Beyond the shares 0 and 1 each image runs on along its tangent at that end, at its speed there
/// ([`LoftSurface::straight_beyond`]): the surface is C1 across the lines that close the side, whatever the curves of
/// the images do beyond their ranges. A ring has no ends and is the loft of its curves throughout.
///
/// # Preconditions
/// The ranges of the images are not empty.
///
/// # Cost
/// The two curves cloned (cheap), the blend of two nodes, and the point and the tangent of each image at its two
/// ends.
pub(crate) fn ruled_loft(images: &[SideImage<'_>; 2]) -> LoftSurface {
    let sections = images
        .iter()
        .map(|image| {
            let (t_start, t_end) = image.ends();
            LoftSection::new(image.curve.clone(), SectionMap::Affine { t_start, t_end })
        })
        .collect();
    LoftSurface::new(sections, LoftBlend::new(&[0.0, 1.0])).straight_beyond(Range::new(0.0, 1.0))
}

/// The curve in the parameter plane of the ruled loft ([`ruled_loft`]) of image `k` of `images`, in the parameter of
/// its curve: the u line at v = k, u = (t − a) / (b − a) with a and b the parameters at the shares 0 and 1. Exact.
fn image_on_loft(images: &[SideImage<'_>; 2], k: usize) -> PCurve {
    let (a, b) = images[k].ends();
    let speed = 1.0 / (b - a);
    let v = if k == 0 { 0.0 } else { 1.0 };
    PCurve::Line2(Line2::new(Vec2::new(-a * speed, v), Vec2::new(speed, 0.0)))
}

/// The curve in the parameter plane of the ruled loft of `images` of the line `closing`, in the parameter of the line,
/// and how far the line lies from the loft: the v line at the share of its end, from the v of the image it starts at
/// to that of the other in proportion to its parameter. Its distance from the ruling there is the larger distance of
/// its two ends from those of the ruling: the difference of two segments is affine along them. None where the curve
/// of `closing` is no line: the loft is closed at an end only by its ruling there.
///
/// # Preconditions
/// The range of `closing` is not empty; `from` is 0 or 1.
fn closing_on_loft(images: &[SideImage<'_>; 2], closing: &SideClosing<'_>) -> Option<(PCurve, f64)> {
    assert!(
        closing.from < 2,
        "a side is closed by a curve from one of its two images, got image {}",
        closing.from
    );
    if !matches!(closing.curve, Curve::Line(_)) {
        return None;
    }
    let share = closing.end.share();
    let (r0, r1) = closing.range;
    let (v_from, v_to) = if closing.from == 0 { (0.0, 1.0) } else { (1.0, 0.0) };
    let rate = (v_to - v_from) / (r1 - r0);
    let pcurve = PCurve::Line2(Line2::new(Vec2::new(share, v_from - r0 * rate), Vec2::new(0.0, rate)));
    let off = larger_tolerance(
        closing.curve.eval(r0).dist(images[closing.from].at(share)),
        closing.curve.eval(r1).dist(images[1 - closing.from].at(share)),
    );
    Some((pcurve, off))
}

/// The special cases of the side, analytic surfaces that are the ruled loft where they hold ([`candidate`]).
#[derive(Clone, Copy, Debug)]
enum SideKind {
    /// The plane of a ruling and of the tangent of the edge there.
    Plane,
    /// The cylinder or the cone about the axis of a circle.
    AboutAxis,
}

impl SideKind {
    /// Both special cases. Where both hold, both are the loft within the tolerance, and the first is taken.
    const ALL: [SideKind; 2] = [SideKind::Plane, SideKind::AboutAxis];
}

/// The analytic surface of the kind `kind` at the edge of `lane` between `images`, over the parameters [t0, t1] of
/// the edge; none where the edge has none of that kind. A candidate is only a proposal: whoever takes one measures it
/// against the ruled loft ([`ruled_side`]).
///
/// The ruling is the line between the points of the two images at the middle of their ranges: along the normal of the
/// face where both images are the edge moved along it (a thickened sheet, a step between faces tangent along the edge),
/// along the move of the face that moved where one image is the edge itself (a step on steps,
/// [`crate::FaceImage::on_steps`]). The plane holds the edge and that ruling; the cylinder or the cone holds a circle
/// and rulings that lean from its axis as that one does.
///
/// The parameters of the surface follow the edge, so that they denote the same place on the side when the edge
/// changes: the cylinder and the cone take the frame of the circle, u its angle from the x axis of the circle and v the
/// height over its plane; the plane lies at the middle of the edge with its axes along the ruling and along the edge.
///
/// # Cost
/// O(1).
fn candidate(kind: SideKind, lane: LaneRef<'_>, (t0, t1): (f64, f64), images: &[SideImage<'_>; 2]) -> Option<Surface> {
    let edge = lane.edge();
    let curve = edge.curve();
    let middle = (t0 + t1) / 2.0;
    let at = curve.eval(middle);
    let ruling = images[1].at(MIDDLE_SHARE) - images[0].at(MIDDLE_SHARE);
    match kind {
        SideKind::Plane => {
            let along = ruling.normalized()?;
            let across = curve.derivatives(middle, 1).at(1).cross(along).normalized()?;
            Some(Surface::Plane(Plane::new(Frame::new(at, across, along)?)))
        }
        SideKind::AboutAxis => {
            let Curve::Circle(circle) = curve else {
                return None;
            };
            let frame = circle.frame();
            let outwards = (at - frame.origin()).normalized()?;
            let (lean, rise) = (ruling.dot(outwards), ruling.dot(frame.z()));
            match (classify(lean, LINEAR_RESOLUTION), classify(rise, LINEAR_RESOLUTION)) {
                // The ruling runs along the axis: the cylinder of the circle.
                (Comparison::Within, _) => Some(Surface::Cylinder(Cylinder::new(*frame, circle.radius()))),
                // The ruling runs away from the axis: the plane of the circle, which is the kind before.
                (_, Comparison::Within) => None,
                // The ruling leans: the cone whose rulings run along it, its axis turned so that it opens the way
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
    /// The curves of the closing lines in its parameter plane, in the order given.
    pub(crate) closing: Vec<PCurve>,
    /// How far the curves may lie from the surface.
    pub(crate) deviation: f64,
}

/// Why no side was found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SideMiss {
    /// The closing line at this index lies farther than the tolerance from the ruling at its end: it does not close
    /// the side.
    Closing(usize),
    /// The normal of the side at its middle runs across the direction that tells its facing: the side has no side it
    /// faces.
    Facing,
}

/// The ruled side at the edge of `lane` over the parameters `along` of the edge, between its two `images` and closed
/// at the ends of the edge by `closing` (none for a ring): a special case ([`SideKind::ALL`], [`candidate`]) on which
/// both images (each over its range) and every closing curve lie within `tol`, which meets the ruled loft at
/// [`SIDE_PLACES`] parts along and across within `tol` and on which `facing` tells the side the face faces; otherwise
/// the ruled loft itself ([`ruled_loft`]), with the curves of the images and of the closing lines in its parameter
/// plane from the construction. `facing` is asked with the surface and the place on it of the middle of the loft.
///
/// # Preconditions
/// The ranges of the images and of the closing curves are not empty.
///
/// # Errors
/// [`SideMiss::Closing`] with the first closing curve that is no line or lies farther than `tol` from the ruling of
/// the loft at its end, where no special case holds; [`SideMiss::Facing`] where `facing` tells no side on the loft.
///
/// # Cost
/// The loft; per special case the curves on it and [`SIDE_PLACES`]² evaluations of the loft and projections onto the
/// analytic surface. No fit of a surface; on the loft no projection and no fit of a curve.
pub(crate) fn ruled_side(
    lane: LaneRef<'_>,
    along: (f64, f64),
    images: &[SideImage<'_>; 2],
    closing: &[SideClosing<'_>],
    tol: f64,
    facing: impl Fn(&Surface, Vec2) -> Option<Facing>,
) -> Result<RuledSide, SideMiss> {
    let holds = |off: f64| classify(off, tol) != Comparison::Greater;
    let loft = ruled_loft(images);
    let closed = lane.edge().is_ring();
    let middle = loft.eval(MIDDLE_SHARE, MIDDLE_SHARE);
    for kind in SideKind::ALL {
        let Some(surface) = candidate(kind, lane, along, images) else {
            continue;
        };
        if let Some(side) = special_side(&surface, &loft, images, closing, closed, middle, &holds, &facing) {
            return Ok(side);
        }
    }
    let mut deviation: f64 = 0.0;
    let mut across = Vec::with_capacity(closing.len());
    for (k, line) in closing.iter().enumerate() {
        let Some((pcurve, off)) = closing_on_loft(images, line).filter(|&(_, off)| holds(off)) else {
            return Err(SideMiss::Closing(k));
        };
        deviation = larger_tolerance(deviation, off);
        across.push(pcurve);
    }
    let surface = lane.face().world().shared_surface(Surface::Loft(Arc::new(loft)));
    let facing = facing(&surface, Vec2::new(MIDDLE_SHARE, MIDDLE_SHARE)).ok_or(SideMiss::Facing)?;
    Ok(RuledSide {
        surface,
        facing,
        images: vec![image_on_loft(images, 0), image_on_loft(images, 1)],
        closing: across,
        deviation,
    })
}

/// The analytic surface of the ruled side at the edge of `lane` over the parameters `along` of the edge between
/// `images`, from the images alone: the first special case ([`SideKind::ALL`], [`candidate`]) on which both images lie
/// within `tol` and which meets the ruled loft at [`SIDE_PLACES`] parts along and across within `tol`; none where the
/// side is the ruled loft. A side on it is closed at the ends of the edge by any curve on it between the ends of the
/// images ([`ruled_side`]), so what closes it may be sought on it.
///
/// # Preconditions
/// The ranges of the images are not empty.
///
/// # Cost
/// The loft; per special case the images on it and [`SIDE_PLACES`]² evaluations of the loft and projections onto it.
pub(crate) fn special_surface(
    lane: LaneRef<'_>,
    along: (f64, f64),
    images: &[SideImage<'_>; 2],
    tol: f64,
) -> Option<Surface> {
    let holds = |off: f64| classify(off, tol) != Comparison::Greater;
    let loft = ruled_loft(images);
    let closed = lane.edge().is_ring();
    SideKind::ALL.into_iter().find_map(|kind| {
        let surface = candidate(kind, lane, along, images)?;
        images_on(&surface, &loft, images, closed, &holds).map(|_| surface)
    })
}

/// The curves of `images` on the analytic `surface`, how far they lie from it and the region of the surface they span,
/// where it is the ruled `loft` of the images within the tolerance (`holds`): both images on it, and the loft meeting it
/// at [`SIDE_PLACES`] parts along and across inside the face, where a surface that holds the boundary may still bulge.
/// None otherwise.
///
/// # Cost
/// The curves of the two images on the surface and [`SIDE_PLACES`]² evaluations of the loft and projections.
fn images_on(
    surface: &Surface,
    loft: &LoftSurface,
    images: &[SideImage<'_>; 2],
    closed: bool,
    holds: &impl Fn(f64) -> bool,
) -> Option<(Vec<PCurve>, f64, Box2)> {
    let mut deviation: f64 = 0.0;
    let mut on = Vec::with_capacity(images.len());
    for image in images {
        let (pcurve, off) = on_side(surface, image.curve, image.range, closed)?;
        if !holds(off) {
            return None;
        }
        deviation = larger_tolerance(deviation, off);
        on.push(pcurve);
    }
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
            holds(surface.project(loft.eval(share, across), region).1)
        })
    });
    meets.then_some((on, deviation, region))
}

/// The side on the analytic `surface` where it is the ruled `loft` of `images` within the tolerance (`holds`): both
/// images on it as [`images_on`] asks, every closing curve on it, and `facing` telling a side at the projection of
/// `middle`, the middle of the loft. None otherwise.
#[allow(
    clippy::too_many_arguments,
    reason = "the candidate, the general case it is measured against, its curves and the two judgements, as one check"
)]
fn special_side(
    surface: &Surface,
    loft: &LoftSurface,
    images: &[SideImage<'_>; 2],
    closing: &[SideClosing<'_>],
    closed: bool,
    middle: Vec3,
    holds: &impl Fn(f64) -> bool,
    facing: &impl Fn(&Surface, Vec2) -> Option<Facing>,
) -> Option<RuledSide> {
    let (on, mut deviation, region) = images_on(surface, loft, images, closed, holds)?;
    let mut across = Vec::with_capacity(closing.len());
    for line in closing {
        let (pcurve, off) = on_side(surface, line.curve, line.range, false)?;
        if !holds(off) {
            return None;
        }
        deviation = larger_tolerance(deviation, off);
        across.push(pcurve);
    }
    let (uv, _) = surface.project(middle, region);
    Some(RuledSide {
        surface: surface.clone(),
        facing: facing(surface, uv)?,
        images: on,
        closing: across,
        deviation,
    })
}

#[cfg(test)]
mod tests {
    use pm_geometry::Circle;
    use pm_topology::World;

    use super::*;

    /// The edge along x over [0, 10] on the ground, moved up by 2 along its normal: one image along it, one against
    /// it, over the same points.
    fn upright() -> (Curve, Curve) {
        (
            Curve::Line(Line::new(Vec3::new(10.0, 0.0, 0.0), -Vec3::X)),
            Curve::Line(Line::new(Vec3::new(0.0, 0.0, 2.0), Vec3::X)),
        )
    }

    #[test]
    fn the_ruled_loft_joins_the_points_of_equal_share_of_its_images_in_the_direction_of_the_edge() {
        // Its lines stand upright, as the rulings C(t) + s · n(t) of the moved edge do.
        let (against, along) = upright();
        let images = [
            SideImage {
                curve: &against,
                range: (0.0, 10.0),
                reversed: true,
            },
            SideImage {
                curve: &along,
                range: (0.0, 10.0),
                reversed: false,
            },
        ];
        let loft = ruled_loft(&images);
        for (share, across) in [(0.0, 0.0), (0.3, 0.5), (1.0, 1.0)] {
            let expected = Vec3::new(10.0 * share, 0.0, 2.0 * across);
            assert!(loft.eval(share, across).dist(expected) < 1e-12, "{share}, {across}");
        }
        // An image that runs on beyond the end of the edge to x = 12: its lines lean, and the last one joins the ends.
        let longer = SideImage {
            range: (0.0, 12.0),
            ..images[1]
        };
        let leaning = ruled_loft(&[images[0], longer]);
        assert!(leaning.eval(1.0, 1.0).dist(Vec3::new(12.0, 0.0, 2.0)) < 1e-12);
        assert!(leaning.eval(1.0, 0.0).dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-12);
        assert!(leaning.eval(0.5, 1.0).dist(Vec3::new(6.0, 0.0, 2.0)) < 1e-12);
    }

    #[test]
    fn the_ruled_loft_runs_straight_on_beyond_the_ends_of_its_images() {
        // A quarter of a circle of radius 2 on the ground and the chord above its ends: within the shares the loft
        // joins the points of equal share; beyond the share 1 the arc runs on along its tangent at (0, 2, 0), −x,
        // at its speed there, where the circle itself would turn on towards −y.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes are not parallel");
        let arc = Curve::Circle(Circle::new(frame, 2.0));
        let chord = Curve::Line(Line::new(
            Vec3::new(2.0, 0.0, 1.0),
            Vec3::new(-1.0, 1.0, 0.0).normalized().expect("not zero"),
        ));
        let quarter = std::f64::consts::FRAC_PI_2;
        let images = [
            SideImage {
                curve: &arc,
                range: (0.0, quarter),
                reversed: false,
            },
            SideImage {
                curve: &chord,
                range: (0.0, 2.0 * std::f64::consts::SQRT_2),
                reversed: false,
            },
        ];
        let loft = ruled_loft(&images);
        assert!(loft.eval(0.5, 0.0).dist(arc.eval(quarter / 2.0)) < 1e-12);
        assert!(loft.eval(0.5, 1.0).dist(Vec3::new(1.0, 1.0, 1.0)) < 1e-12);
        let beyond = 0.25;
        let on_the_tangent = Vec3::new(-2.0 * quarter * beyond, 2.0, 0.0);
        assert!(loft.eval(1.0 + beyond, 0.0).dist(on_the_tangent) < 1e-12);
        assert!(arc.eval(quarter * (1.0 + beyond)).dist(on_the_tangent) > 0.1);
        // Before the share 0 likewise, along +y reversed from (2, 0, 0).
        assert!(
            loft.eval(-beyond, 0.0)
                .dist(Vec3::new(2.0, -2.0 * quarter * beyond, 0.0))
                < 1e-12
        );
        // The chord is straight already and stays itself.
        assert!(loft.eval(1.0 + beyond, 1.0).dist(Vec3::new(-0.5, 2.5, 1.0)) < 1e-12);
        // Across the end the normal does not break: the derivative along u is the same from both sides.
        for across in [0.0, 0.4, 1.0] {
            let (before, behind) = (loft.normal(1.0 - 1e-9, across), loft.normal(1.0 + 1e-9, across));
            assert!(before.dist(behind) < 1e-7, "{across}");
        }
    }

    #[test]
    fn the_curves_of_the_images_and_of_the_closing_lines_on_the_ruled_loft_are_its_parameter_lines() {
        // The general case against the curves themselves: every point of each curve is the point of the loft at its
        // place in the parameter plane, the images exactly, the closing lines within the distance of their ends.
        let (against, along) = upright();
        let longer = SideImage {
            curve: &along,
            range: (-1.0, 12.0),
            reversed: false,
        };
        let images = [
            SideImage {
                curve: &against,
                range: (0.0, 10.0),
                reversed: true,
            },
            longer,
        ];
        let loft = ruled_loft(&images);
        for (k, image) in images.iter().enumerate() {
            let pcurve = image_on_loft(&images, k);
            for i in 0..=SIDE_PLACES {
                let t = part_bound(image.range.0, image.range.1, SIDE_PLACES, i);
                let uv = pcurve.eval(t);
                assert!(
                    loft.eval(uv.x, uv.y).dist(image.curve.eval(t)) < 1e-12,
                    "image {k} at {t}"
                );
            }
        }
        // Down at the end of the edge, from the image at 2 to the one on the ground, its top end 0.001 off the image.
        let (top, bottom) = (Vec3::new(12.0, 0.0, 2.001), Vec3::new(10.0, 0.0, 0.0));
        let (down, length) = line_between(top, bottom).expect("apart");
        let closing = SideClosing {
            curve: &down,
            range: (0.0, length),
            end: SideEnd::End,
            from: 1,
        };
        let (pcurve, off) = closing_on_loft(&images, &closing).expect("a line");
        assert!(
            (off - 0.001).abs() < 1e-12,
            "the larger distance of its ends, got {off}"
        );
        for i in 0..=SIDE_PLACES {
            let uv = pcurve.eval(part_bound(0.0, length, SIDE_PLACES, i));
            assert!((uv.x - 1.0).abs() < 1e-15, "on the v line at u = 1");
        }
        let (uv0, uv1) = (pcurve.eval(0.0), pcurve.eval(length));
        assert!(
            (uv0.y - 1.0).abs() < 1e-12 && uv1.y.abs() < 1e-12,
            "from v = 1 down to v = 0"
        );
        let wrong_end = SideClosing {
            end: SideEnd::Start,
            ..closing
        };
        assert!(
            closing_on_loft(&images, &wrong_end).expect("a line").1 > 1.0,
            "a line at the other end lies far off"
        );
        // The ruling itself at the start, from the image on the ground up: on the loft at every point.
        let (from, to) = (images[0].at(0.0), images[1].at(0.0));
        assert!(to.dist(Vec3::new(-1.0, 0.0, 2.0)) < 1e-12);
        let (up, length) = line_between(from, to).expect("apart");
        let ruling = SideClosing {
            curve: &up,
            range: (0.0, length),
            end: SideEnd::Start,
            from: 0,
        };
        let (pcurve, off) = closing_on_loft(&images, &ruling).expect("a line");
        assert!(off < 1e-12);
        for i in 0..=SIDE_PLACES {
            let tau = part_bound(0.0, length, SIDE_PLACES, i);
            let uv = pcurve.eval(tau);
            assert!(loft.eval(uv.x, uv.y).dist(up.eval(tau)) < 1e-12, "the ruling at {tau}");
        }
    }

    #[test]
    fn a_side_whose_images_lie_in_a_plane_is_that_plane_and_any_curve_on_it_closes_it() {
        // The edge from (0, 0) to (10, 0) of a square on the ground, and its image 1.1 lower, which runs on to where
        // the circle of radius 4 about (14, 0, 0) in the plane y = 0 reaches z = −1.1: x = 14 − √(16 − 1.21). Both lie
        // in the plane y = 0, which is the side; the arc of the circle between the ends of the images closes it at the
        // end of the edge. On the ruled loft an arc closes nothing: its end is its line.
        let mut world = World::new();
        let body = crate::tests::sheet(&mut world, &[crate::tests::rectangle(10.0, 10.0)]);
        let face = world.body(body).faces().next().expect("one face");
        let lane = face
            .lanes()
            .find(|l| l.edge().vertices().all(|v| v.point().y.abs() < 1e-12))
            .expect("the edge y = 0");
        let edge = lane.edge();
        let along = (edge.t0(), edge.t1());
        let reach = 14.0 - pm_numerics::sqrt(16.0 - 1.21);
        let lower = Curve::Line(Line::new(Vec3::new(0.0, 0.0, -1.1), Vec3::X));
        let images = [
            SideImage {
                curve: edge.curve(),
                range: along,
                reversed: edge.curve().eval(along.0).x > 5.0,
            },
            SideImage {
                curve: &lower,
                range: (0.0, reach),
                reversed: false,
            },
        ];
        let tol = 1e-9;
        let Some(Surface::Plane(plane)) = special_surface(lane, along, &images, tol) else {
            panic!("the plane of the images");
        };
        assert!(plane.frame().z().cross(Vec3::Y).length() < 1e-12, "the plane y = 0");
        // About (14, 0, 0) in the plane y = 0 from (10, 0, 0), the angle t at (14 − 4 cos t, 0, 4 sin t).
        let frame = Frame::new(Vec3::new(14.0, 0.0, 0.0), Vec3::Y, -Vec3::X).expect("not parallel");
        let arc = Curve::Circle(Circle::new(frame, 4.0));
        let low = -pm_numerics::asin(1.1 / 4.0);
        assert!(arc.eval(low).dist(Vec3::new(reach, 0.0, -1.1)) < 1e-12);
        let closing = SideClosing {
            curve: &arc,
            range: (low, 0.0),
            end: SideEnd::End,
            from: 1,
        };
        let side = ruled_side(lane, along, &images, &[closing], tol, |_, _| Some(Facing::Outward)).expect("a side");
        assert!(matches!(side.surface, Surface::Plane(_)));
        for i in 0..=SIDE_PLACES {
            let t = part_bound(low, 0.0, SIDE_PLACES, i);
            let uv = side.closing[0].eval(t);
            assert!(side.surface.eval(uv.x, uv.y).dist(arc.eval(t)) < 1e-9, "the arc at {t}");
        }
        assert!(
            closing_on_loft(&images, &closing).is_none(),
            "an arc does not close the loft"
        );
        // The general case: images that lie in no plane and about no axis have the ruled loft as their side.
        let twisted = Curve::Line(Line::new(
            Vec3::new(0.0, 1.0, -1.1),
            Vec3::new(10.0, -2.0, 0.0).normalized().expect("not zero"),
        ));
        let apart = [
            images[0],
            SideImage {
                curve: &twisted,
                range: (0.0, Vec3::new(10.0, -2.0, 0.0).length()),
                reversed: false,
            },
        ];
        assert!(special_surface(lane, along, &apart, tol).is_none());
    }
}
