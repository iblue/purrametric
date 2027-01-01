//! The side of an edge between two of its images: the surface that every point of the edge sweeps on the straight way
//! from its place on the first image to its place on the second. On it lie the side face of a thickened sheet at a
//! boundary edge ([`crate::thicken`]) and the step face of a skin at a smooth edge between faces that move by different
//! distances ([`crate::skin`]). Where both images are the edge moved along the normal n of its face, it is the surface
//! C(t) + s · n(t) that the normal sweeps along the curve C of the edge.
//!
//! Its ways, the **rulings**, belong to the points of the edge, whatever part of the edge an image keeps: an image
//! that ends before an end of the edge, because the offset of a face across cuts the side there, bounds the same
//! surface as one that does not. Any curve on the side from the end of one image to that of the other closes it: the
//! ruling at the end of the edge, or the section of the side with the face across.
//!
//! In general the side is the ruled loft between the two images ([`ruled_loft`]), with an image that keeps the
//! parameter of the edge as its u line at v = 0 or v = 1 and the rulings at the ends of the edge as its v lines at
//! u = 0 and u = 1, so that the curves of those in its parameter plane come from the construction. Beyond the ends of
//! the edge it runs straight on, each image along its tangent at the end: continued each by its own curve they would
//! leave the rulings at different rates, which creases the surface beside the face. Special cases are analytic
//! surfaces that are that loft within the tolerance, taken for the closed forms of what follows; each is taken only
//! where both images and what closes the side at the ends of the edge lie on it and it meets the loft at
//! [`SIDE_PLACES`] parts along and across:
//!
//! | Edge | Side surface |
//! |---|---|
//! | its rulings lie in one plane: a line on a flat face, a circle or a ruling of a cylinder | the plane |
//! | a circle whose rulings turn with it about its axis | the cylinder or the cone about that axis |
//! | every other edge whose rulings are one vector (a curve of a flat face) | the first image extruded along it |
//! | every other edge, and where no special case holds | the ruled loft |

use std::cmp::Ordering;
use std::sync::Arc;

use pm_face_algorithms::prelude::*;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{
    Cone, Curve, CurveEval, Cylinder, Frame, Line2, LoftBlend, LoftSection, LoftSurface, NurbsCurve, PCurve,
    PCurveEval, Plane, SectionMap, Surface, SurfaceEval,
};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Range, Vec2, Vec3, atan2, classify, compare_exact, compare_parameters,
    larger_tolerance, part_bound, part_bounds,
};
use pm_topology::{Facing, LaneRef};

pub(crate) use face::{NoSideFace, Run, SideFace, out_of};

mod face;

/// The places along an edge and across the distances at which a side surface is measured against the ruled loft, and
/// per span of an edge at which the curve of an image is measured against the places of the points of the edge: four
/// parts, the ends, the middle and the quarters.
const SIDE_PLACES: usize = 4;

/// The share of the edge, and of the way across from the first image to the second, at which the facing of a side is
/// read: the middle of the ruled loft, inside the face.
const MIDDLE_SHARE: f64 = 0.5;

/// An image of an edge that bounds its side: the curve and the range of the image on it.
#[derive(Clone, Copy)]
pub(crate) struct SideImage<'c> {
    /// The curve of the image.
    pub(crate) curve: &'c Curve,
    /// The range of the image on the curve, ascending and not empty.
    pub(crate) range: (f64, f64),
    /// Which point of the edge a point of the image is.
    pub(crate) places: ImagePlaces<'c>,
}

/// Where the points of an edge lie on an image of it.
#[derive(Clone, Copy)]
pub(crate) enum ImagePlaces<'c> {
    /// The curve of the image keeps the parameter of the edge: the point of the edge at t is that of the curve at t, so
    /// it runs the way the edge does, over the whole range of the edge. The image may end before an end of the edge, or
    /// run on beyond it.
    SameParameter,
    /// The curve has a parameter of its own. The image is that of the whole edge.
    Own {
        /// Whether the curve runs against the edge.
        reversed: bool,
        /// Where the point of the edge at a parameter lies on the image.
        at: &'c dyn Fn(f64) -> Vec3,
    },
}

impl<'c> SideImage<'c> {
    /// The image over `range` of a curve that keeps the parameter of the edge.
    pub(crate) fn keeping(curve: &'c Curve, range: (f64, f64)) -> SideImage<'c> {
        SideImage {
            curve,
            range,
            places: ImagePlaces::SameParameter,
        }
    }

    /// Whether the curve runs against the edge.
    pub(crate) fn is_reversed(&self) -> bool {
        match self.places {
            ImagePlaces::SameParameter => false,
            ImagePlaces::Own { reversed, .. } => reversed,
        }
    }

    /// The parameters of the ends of the image on its curve, in the direction of the edge: the one towards the start of
    /// the edge first.
    fn ends(&self) -> (f64, f64) {
        if self.is_reversed() {
            (self.range.1, self.range.0)
        } else {
            self.range
        }
    }

    /// The section of the ruled loft of the edge `edge` over the parameters `along` at this image, with u = 0 at the
    /// start of the edge and u = 1 at its end, and the curve of the image in the parameter plane of the loft where the
    /// section is that curve, for the image at v = `across`: the line along u. Where the curve has a parameter of its
    /// own and its points at equal shares are not the places of the points of the edge, the section is a fit of those
    /// places, and that line is none. No section where that fit fails, as where the places stand still while the point
    /// goes along the edge: the side has no tangent plane there.
    ///
    /// # Cost
    /// The curve cloned (cheap); for a parameter of its own [`SIDE_PLACES`] places per span of the edge, and where they
    /// differ the fit.
    fn section(&self, edge: &Curve, along: (f64, f64), across: f64) -> Option<(LoftSection, Option<PCurve>)> {
        let piece =
            |curve: Curve, (t_start, t_end): (f64, f64)| LoftSection::new(curve, SectionMap::Affine { t_start, t_end });
        let on_loft = |(from, to): (f64, f64)| {
            let speed = 1.0 / (to - from);
            PCurve::Line2(Line2::new(Vec2::new(-from * speed, across), Vec2::new(speed, 0.0)))
        };
        let ImagePlaces::Own { at, .. } = self.places else {
            return Some((piece(self.curve.clone(), along), Some(on_loft(along))));
        };
        let ends = self.ends();
        let spans = edge.spans(along.0, along.1);
        let by_share = |t: f64| {
            let share = (t - along.0) / (along.1 - along.0);
            self.curve.eval(ends.0 + share * (ends.1 - ends.0))
        };
        let keeps = spans.windows(2).all(|span| {
            part_bounds(span[0], span[1], SIDE_PLACES).all(|t| by_share(t).coincides(at(t), LINEAR_RESOLUTION))
        });
        if keeps {
            return Some((piece(self.curve.clone(), ends), Some(on_loft(ends))));
        }
        let (fitted, _) = NurbsCurve::fit(spans, |t| Ok(at(t)), |_, a, b| a.dist(b)).ok()?;
        Some((piece(Curve::Nurbs(Arc::new(fitted)), along), None))
    }

    /// Whether the image lies between the ends `along` of the edge, so that its curve is one of the ruled loft there.
    fn ends_within(&self, along: (f64, f64)) -> bool {
        match self.places {
            ImagePlaces::Own { .. } => true,
            ImagePlaces::SameParameter => {
                compare_parameters(self.range.0, along.0) != Comparison::Less
                    && compare_parameters(self.range.1, along.1) != Comparison::Greater
            }
        }
    }
}

/// A curve that closes a side at an end of the edge, or a part of what closes it there: a curve on the side with its
/// range, ascending and not empty, and how far it may lie from the side: the tolerance of the edge, or that of the
/// vertex it starts from where this is the coarser.
pub(crate) type SideClosing<'c> = (&'c Curve, (f64, f64), f64);

/// The ruled loft between `images` of the edge `edge` over the parameters `along`, the general side: the loft of degree
/// 1 between the places of the points of the edge on the two images, the first at v = 0 and the second at v = 1. S(u,
/// v) = (1 − v) · I₀(t) + v · I₁(t) with t the parameter of the edge at the share u of its range. A ring where both
/// images are, with the period 1 in u. With the curve of each image in the parameter plane of the loft where it is the
/// line along u there ([`SideImage::section`]). None where an image with a parameter of its own has no fit.
///
/// Beyond the ends of the edge each image runs on along its tangent at that end, at its speed there
/// ([`LoftSurface::straight_beyond`]): the surface is C1 across the rulings at the ends of the edge, whatever the
/// curves of the images do beyond them. A ring has no ends and is the loft of its curves throughout.
///
/// # Preconditions
/// `along` and the ranges of the images are not empty.
///
/// # Cost
/// [`SideImage::section`] twice, the blend of two nodes, and the point and the tangent of each section at its two ends.
fn ruled_loft(
    images: &[SideImage<'_>; 2],
    edge: &Curve,
    along: (f64, f64),
) -> Option<(LoftSurface, [Option<PCurve>; 2])> {
    let (first, on_first) = images[0].section(edge, along, 0.0)?;
    let (second, on_second) = images[1].section(edge, along, 1.0)?;
    let loft = LoftSurface::new(vec![first, second], LoftBlend::new(&[0.0, 1.0]));
    Some((loft.straight_beyond(Range::new(0.0, 1.0)), [on_first, on_second]))
}

/// The special cases of the side, analytic surfaces that are the ruled loft where they hold ([`candidate`]).
#[derive(Clone, Copy, Debug)]
enum SideKind {
    /// The plane of a ruling and of the tangent of the edge there.
    Plane,
    /// The cylinder or the cone about the axis of a circle.
    AboutAxis,
    /// The surface that the first image sweeps along one vector.
    Extruded,
}

impl SideKind {
    /// Every special case. Where several hold, each is the loft within the tolerance, and the first is taken.
    const ALL: [SideKind; 3] = [SideKind::Plane, SideKind::AboutAxis, SideKind::Extruded];
}

/// A surface proposed for a side ([`candidate`]).
struct Candidate {
    surface: Surface,
    /// The curves of both images in its parameter plane where the construction tells them.
    images: Option<[PCurve; 2]>,
}

/// The analytic surface of the kind `kind` at the edge of `lane` between `images`, over the parameters [t0, t1] of the
/// edge, with the ruling `ruling` at the middle of the edge, from the first image to the second; none where the edge
/// has none of that kind. A candidate is only a proposal: whoever takes one measures it against the ruled loft
/// ([`side_surface`]).
///
/// The ruling runs along the normal of the face where both images are the edge moved along it (a thickened sheet, a
/// step between faces tangent along the edge), along the move of the face that moved where one image is the edge itself
/// (a step on steps, [`crate::FaceImage::on_steps`]). The plane holds the edge and that ruling; the cylinder or the
/// cone holds a circle and rulings that lean from its axis as that one does; the extrusion holds the first image and
/// rulings that are all that one, and is proposed where both images keep the parameter of the edge and the rulings at
/// the ends of the second are that one within `tol`.
///
/// The parameters of the surface follow the edge, so that they denote the same place on the side when the edge
/// changes: the cylinder and the cone take the frame of the circle, u its angle from the x axis of the circle and v the
/// height over its plane; the plane lies at the middle of the edge with its axes along the ruling and along the edge;
/// on the extrusion u is the parameter of the edge and v the height over the first image.
///
/// # Cost
/// O(1).
fn candidate(
    kind: SideKind,
    lane: LaneRef<'_>,
    (t0, t1): (f64, f64),
    images: &[SideImage<'_>; 2],
    ruling: Vec3,
    tol: f64,
) -> Option<Candidate> {
    let edge = lane.edge();
    let curve = edge.curve();
    let middle = (t0 + t1) / 2.0;
    let at = curve.eval(middle);
    let only = |surface: Surface| Candidate { surface, images: None };
    match kind {
        SideKind::Plane => {
            let along = ruling.normalized()?;
            let across = curve.derivatives(middle, 1).at(1).cross(along).normalized()?;
            Some(only(Surface::Plane(Plane::new(Frame::new(at, across, along)?))))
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
                (Comparison::Within, _) => Some(only(Surface::Cylinder(Cylinder::new(*frame, circle.radius())))),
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
                    Some(only(Surface::Cone(Cone::new(
                        about,
                        circle.radius(),
                        atan2(lean.abs(), rise.abs()),
                    ))))
                }
            }
        }
        SideKind::Extruded => {
            let [first, second] = images;
            let keep = images
                .iter()
                .all(|image| matches!(image.places, ImagePlaces::SameParameter));
            // Along the edge the ruling sweeps nothing.
            curve.derivatives(middle, 1).at(1).cross(ruling).normalized()?;
            // Rulings that turn along the edge or change their length show it at the ends of the second image, before
            // both images are measured over all of it.
            let holds = keep
                && [second.range.0, second.range.1]
                    .into_iter()
                    .all(|t| (second.curve.eval(t) - first.curve.eval(t)).coincides(ruling, tol));
            holds.then(|| {
                let swept = first.curve.extrude(ruling, tol);
                Candidate {
                    surface: swept.surface,
                    images: Some([swept.start, swept.end]),
                }
            })
        }
    }
}

/// The curve of `curve` over [t0, t1] in the parameter plane of `surface` and how far the curve lies from it; none
/// where it has none. In a plane only a curve with a closed form there has one, and a curve on another surface that is
/// straight at its parameter within the linear resolution (the image of a ruling).
pub(crate) fn on_side(surface: &Surface, curve: &Curve, (t0, t1): (f64, f64), closed: bool) -> Option<(PCurve, f64)> {
    placed(surface, curve, (t0, t1), || {
        curve.pcurve_on(surface, t0, t1, closed).ok()
    })
}

/// [`on_side`] over an open range from a place of the surface that is known: its first point is sought from the
/// parameters `near` of a place beside it.
///
/// # Cost
/// That of [`GeometricAlgorithmsCurve::pcurve_on_from`] where the curve has no closed form in the surface.
pub(crate) fn on_side_from(
    surface: &Surface,
    curve: &Curve,
    (t0, t1): (f64, f64),
    near: Vec2,
) -> Option<(PCurve, f64)> {
    placed(surface, curve, (t0, t1), || {
        curve.pcurve_on_from(surface, t0, t1, near).ok()
    })
}

/// The curve of `curve` over [t0, t1] in a plane as [`on_side`] tells, in another surface the one `fitted` gives, and
/// how far the curve lies from it.
fn placed(
    surface: &Surface,
    curve: &Curve,
    (t0, t1): (f64, f64),
    fitted: impl FnOnce() -> Option<(PCurve, f64)>,
) -> Option<(PCurve, f64)> {
    let pcurve = match (surface, curve) {
        (Surface::Plane(plane), Curve::Surface(_)) => {
            let ends = [t0, t1].map(|t| plane.frame().local(curve.eval(t)).xy());
            return straight_on(surface, curve, (t0, t1), ends, LINEAR_RESOLUTION);
        }
        (Surface::Plane(plane), _) => curve.in_plane(plane, t0, t1)?.0,
        _ => fitted()?.0,
    };
    let off = curve.deviation_on_surface(surface, &pcurve, t0, t1);
    Some((pcurve, off))
}

/// The straight way in the parameter plane of `surface` from `from` to `to` over `range` of `curve`, and how far the
/// curve lies from it; none where it leaves the curve by more than `tol`, and between two places that are one, as at
/// the ends of a closed curve.
///
/// # Cost
/// The measure of one line.
fn straight_on(
    surface: &Surface,
    curve: &Curve,
    range: (f64, f64),
    [from, to]: [Vec2; 2],
    tol: f64,
) -> Option<(PCurve, f64)> {
    let pcurve = PCurve::Line2(Line2::over(from, to - from, range)?);
    let off = curve.deviation_on_surface(surface, &pcurve, range.0, range.1);
    (classify(off, tol) != Comparison::Greater).then_some((pcurve, off))
}

/// The surface of a side with the curves of its two images on it, found by [`side_surface`].
pub(crate) struct SideSurface {
    pub(crate) surface: Surface,
    /// The curves of the images in the parameter plane of the surface, in the order given.
    images: [PCurve; 2],
    /// The curves that close the side in the parameter plane of the surface, in the order given.
    closing: Vec<PCurve>,
    /// How far the images and the closing curves may lie from the surface.
    deviation: f64,
    /// The place of the middle of the side on the surface.
    middle: Vec2,
}

impl SideSurface {
    /// The places on the surface of the points of the two images at the parameters `at` of their curves, in the order
    /// given.
    pub(crate) fn feet(&self, at: [f64; 2]) -> [Vec2; 2] {
        [0, 1].map(|k| self.images[k].eval(at[k]))
    }

    /// This side, between `images` and closed by no curve yet, closed by the curves `closing`.
    ///
    /// # Errors
    /// [`SideMiss::Closing`] with the first of them that lies farther than its tolerance from the surface.
    ///
    /// # Cost
    /// Per curve its curve on the surface: between the ends of the images for a ruling at an end of the edge
    /// ([`SideSurface::ruling`]), else as [`on_side`] finds it.
    fn closed_by(self, images: &[SideImage<'_>; 2], closing: &[SideClosing<'_>]) -> Result<SideSurface, SideMiss> {
        let mut deviation = self.deviation;
        let mut across = Vec::with_capacity(closing.len());
        for (k, &(curve, range, tol)) in closing.iter().enumerate() {
            let (pcurve, off) = self
                .ruling(images, (curve, range, tol))
                .or_else(|| on_side(&self.surface, curve, range, false))
                .filter(|&(_, off)| classify(off, tol) != Comparison::Greater)
                .ok_or(SideMiss::Closing(k))?;
            deviation = larger_tolerance(deviation, off);
            across.push(pcurve);
        }
        Ok(SideSurface {
            closing: across,
            deviation,
            ..self
        })
    }

    /// The curve on the surface of the line `curve` over `range`, in its parameter, and how far the line lies from the
    /// surface, where it joins the ends of the two `images` of the side at one end of the edge: the straight way
    /// between those ends in the parameter plane, along which a ruling runs on every surface of a side. None for any
    /// other curve, and where that way leaves the line by more than its tolerance.
    ///
    /// # Cost
    /// The ends of the images, and the measure of at most two lines.
    fn ruling(&self, images: &[SideImage<'_>; 2], (curve, range, tol): SideClosing<'_>) -> Option<(PCurve, f64)> {
        if !matches!(curve, Curve::Line(_)) {
            return None;
        }
        let ends = [0, 1].map(|k: usize| images[k].ends());
        [[ends[0].0, ends[1].0], [ends[0].1, ends[1].1]]
            .into_iter()
            .flat_map(|[on_first, on_second]| {
                let [a, b] = [self.images[0].eval(on_first), self.images[1].eval(on_second)];
                [[a, b], [b, a]]
            })
            .find_map(|[from, to]| {
                let (at, start) = (curve.eval(range.0), self.surface.eval(from.x, from.y));
                if !at.coincides(start, tol) {
                    return None;
                }
                straight_on(&self.surface, curve, range, [from, to], tol)
            })
    }
}

/// A side found by [`ruled_side`].
pub(crate) struct RuledSide {
    /// The surface.
    pub(crate) surface: Surface,
    /// Whether the normal of the face on it is that of the surface.
    pub(crate) facing: Facing,
    /// The curves of the images in its parameter plane, in the order given.
    pub(crate) images: [PCurve; 2],
    /// The closing curves in its parameter plane, in the order given.
    pub(crate) closing: Vec<PCurve>,
    /// How far the curves may lie from the surface.
    pub(crate) deviation: f64,
}

/// Why no side was found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SideMiss {
    /// An image lies farther than the tolerance from the surface that the edge sweeps between its two images (it runs
    /// on beyond an end of the edge otherwise than straight), or the places of the points of the edge on it have no
    /// fit.
    Image,
    /// The closing curve at this index lies farther than the tolerance from the side: it does not close it.
    Closing(usize),
    /// The normal of the side at its middle runs across the direction that tells its facing: the side has no side it
    /// faces.
    Facing,
}

/// The surface of the side at the edge of `lane` over its parameters `along` between its two `images`: a special case
/// ([`SideKind::ALL`], [`candidate`]) on which both images (each over its range) lie within `tol` and the curves of
/// `closing`, which close the side at the ends of the edge, each within its own tolerance, and which meets the ruled
/// loft at [`SIDE_PLACES`] parts along and across within `tol`; otherwise the ruled loft itself ([`ruled_loft`]).
///
/// The images lie on the loft, on a special case within `tol` only: a closing curve that ends beside an image by the
/// whole of its own tolerance can lie beside a special case by the sum of the two, and on the loft within its own.
///
/// # Preconditions
/// `along` and the ranges of the images and of the closing curves are not empty.
///
/// # Errors
/// [`SideMiss::Image`]; [`SideMiss::Closing`] where neither a special case that holds the images nor the ruled loft
/// is closed: with the first closing curve that lies farther than its tolerance from the first such special case, or
/// from the loft where there is none.
///
/// # Cost
/// The loft; per special case the curves of the images and the closing curves on it and [`SIDE_PLACES`]² evaluations
/// of the loft and projections onto the analytic surface. No fit of a surface; on the loft no projection and no fit of
/// a curve where the images keep the parameter of the edge, and per closing curve the cost of
/// [`SideSurface::closed_by`].
pub(crate) fn side_surface(
    lane: LaneRef<'_>,
    along: (f64, f64),
    images: &[SideImage<'_>; 2],
    closing: &[SideClosing<'_>],
    tol: f64,
) -> Result<SideSurface, SideMiss> {
    let holds = |off: f64| classify(off, tol) != Comparison::Greater;
    let edge = lane.edge();
    let closed = edge.is_ring();
    let (loft, on_loft) = ruled_loft(images, edge.curve(), along).ok_or(SideMiss::Image)?;
    let ruling = loft.eval(MIDDLE_SHARE, 1.0) - loft.eval(MIDDLE_SHARE, 0.0);
    // What misses the first special case that holds the images.
    let mut missed = None;
    for kind in SideKind::ALL {
        let special = candidate(kind, lane, along, images, ruling, tol)
            .and_then(|proposed| special_surface(proposed, &loft, images, closed, &holds));
        match special.map(|side| side.closed_by(images, closing)) {
            Some(Ok(side)) => return Ok(side),
            Some(Err(miss)) => missed = missed.or(Some(miss)),
            None => {}
        }
    }
    let surface = lane.face().world().shared_surface(Surface::Loft(Arc::new(loft)));
    let mut deviation: f64 = 0.0;
    let mut on = Vec::with_capacity(images.len());
    for (image, known) in images.iter().zip(on_loft) {
        let (pcurve, off) = match known {
            // Along the edge the section of the loft is the curve itself.
            Some(pcurve) if image.ends_within(along) => (pcurve, 0.0),
            Some(pcurve) => {
                let off = image
                    .curve
                    .deviation_on_surface(&surface, &pcurve, image.range.0, image.range.1);
                (pcurve, off)
            }
            None => on_side(&surface, image.curve, image.range, closed).ok_or(SideMiss::Image)?,
        };
        if !holds(off) {
            return Err(SideMiss::Image);
        }
        deviation = larger_tolerance(deviation, off);
        on.push(pcurve);
    }
    SideSurface {
        surface,
        images: <[PCurve; 2]>::try_from(on).expect("a curve per image"),
        closing: Vec::new(),
        deviation,
        middle: Vec2::new(MIDDLE_SHARE, MIDDLE_SHARE),
    }
    .closed_by(images, closing)
    .map_err(|miss| missed.unwrap_or(miss))
}

/// The side on the surface `proposed` where that is the ruled `loft` of the images within the tolerance (`holds`): both
/// images on it, and the loft meeting it at [`SIDE_PLACES`] parts along and across inside the face, where a surface
/// that holds the boundary may still bulge. An extrusion that holds both images does not: every point of the loft lies
/// on the ruling between two of theirs. None otherwise.
///
/// # Cost
/// The curves of the two images on the surface and [`SIDE_PLACES`]² evaluations of the loft and projections.
fn special_surface(
    proposed: Candidate,
    loft: &LoftSurface,
    images: &[SideImage<'_>; 2],
    closed: bool,
    holds: &impl Fn(f64) -> bool,
) -> Option<SideSurface> {
    let Candidate { surface, images: known } = proposed;
    let mut deviation: f64 = 0.0;
    let mut on = Vec::with_capacity(images.len());
    for (k, image) in images.iter().enumerate() {
        let (pcurve, off) = match &known {
            Some(known) => {
                let pcurve = known[k].clone();
                let off = image
                    .curve
                    .deviation_on_surface(&surface, &pcurve, image.range.0, image.range.1);
                (pcurve, off)
            }
            None => on_side(&surface, image.curve, image.range, closed)?,
        };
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
    let meets = known.is_some()
        || (0..=SIDE_PLACES).all(|i| {
            let share = part_bound(0.0, 1.0, SIDE_PLACES, i);
            (0..=SIDE_PLACES).all(|j| {
                let across = part_bound(0.0, 1.0, SIDE_PLACES, j);
                holds(surface.project(loft.eval(share, across), region).1)
            })
        });
    if !meets {
        return None;
    }
    let (middle, _) = surface.project(loft.eval(MIDDLE_SHARE, MIDDLE_SHARE), region);
    Some(SideSurface {
        surface,
        images: <[PCurve; 2]>::try_from(on).ok()?,
        closing: Vec::new(),
        deviation,
        middle,
    })
}

/// The side at the edge of `lane` over its parameters `along` between its two `images` ([`side_surface`]), closed at
/// the ends of the edge by the curves of `closing` (none for a ring), on the side of it that `facing` tells. `facing`
/// is asked with the surface and the place on it of the middle of the side.
///
/// # Preconditions
/// `along` and the ranges of the images and of the closing curves are not empty.
///
/// # Errors
/// Those of [`side_surface`]; [`SideMiss::Facing`] where `facing` tells no side.
///
/// # Cost
/// That of [`side_surface`].
pub(crate) fn ruled_side(
    lane: LaneRef<'_>,
    along: (f64, f64),
    images: &[SideImage<'_>; 2],
    closing: &[SideClosing<'_>],
    tol: f64,
    facing: impl Fn(&Surface, Vec2) -> Option<Facing>,
) -> Result<RuledSide, SideMiss> {
    let side = side_surface(lane, along, images, closing, tol)?;
    let facing = facing(&side.surface, side.middle).ok_or(SideMiss::Facing)?;
    Ok(RuledSide {
        surface: side.surface,
        facing,
        images: side.images,
        closing: side.closing,
        deviation: side.deviation,
    })
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_8, SQRT_2, TAU};

    use pm_geometry::{Circle, Ellipse, KnotVector, Line, SurfaceCurve};
    use pm_naming::{Name, Token};
    use pm_numerics::{FIT_ACCURACY, cos, sin, sqrt};
    use pm_topology::{Direction, World};

    use super::*;
    use crate::{ProfileLoop, ProfileSegment};

    /// The edge along x over [0, 10] on the ground, moved up by 2 along its normal: one image along it, one against
    /// it, over the same points.
    fn upright() -> (Curve, Curve) {
        (
            Curve::Line(Line::new(Vec3::new(10.0, 0.0, 0.0), -Vec3::X)),
            Curve::Line(Line::new(Vec3::new(0.0, 0.0, 2.0), Vec3::X)),
        )
    }

    /// The edge of [`upright`].
    fn along_x() -> Curve {
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X))
    }

    /// The image on the ground of the edge of [`upright`], which runs against it.
    fn on_the_ground(against: &Curve) -> SideImage<'_> {
        SideImage {
            curve: against,
            range: (0.0, 10.0),
            places: ImagePlaces::Own {
                reversed: true,
                at: &|t| Vec3::X * t,
            },
        }
    }

    #[test]
    fn the_ruled_loft_joins_the_places_of_the_points_of_the_edge() {
        // Its lines stand upright, as the rulings C(t) + s · n(t) of the moved edge do, whichever part of the edge the
        // second image keeps.
        let (against, along) = upright();
        for end in [10.0, 7.0, 12.0] {
            let images = [on_the_ground(&against), SideImage::keeping(&along, (0.0, end))];
            let (loft, _) = ruled_loft(&images, &along_x(), (0.0, 10.0)).expect("two lines");
            for (share, across) in [(0.0, 0.0), (0.3, 0.5), (1.0, 1.0)] {
                let expected = Vec3::new(10.0 * share, 0.0, 2.0 * across);
                assert!(
                    loft.eval(share, across).dist(expected) < 1e-12,
                    "{share}, {across}, {end}"
                );
            }
        }
    }

    #[test]
    fn the_ruled_loft_runs_straight_on_beyond_the_ends_of_the_edge() {
        // A quarter of a circle of radius 2 on the ground, and as its image the chord above its ends, over which the
        // places of its points run evenly: within the edge the loft joins the points of equal share; beyond its end the
        // arc runs on along its tangent at (0, 2, 0), −x, at its speed there, where the circle itself would turn on
        // towards −y.
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes are not parallel");
        let arc = Curve::Circle(Circle::new(frame, 2.0));
        let quarter = FRAC_PI_2;
        let to = Vec3::new(-1.0, 1.0, 0.0).normalized().expect("not zero");
        let chord = Curve::Line(Line::new(Vec3::new(2.0, 0.0, 1.0), to));
        let evenly = |t: f64| Vec3::new(2.0, 0.0, 1.0) + to * (2.0 * SQRT_2 * t / quarter);
        let images = [
            SideImage::keeping(&arc, (0.0, quarter)),
            SideImage {
                curve: &chord,
                range: (0.0, 2.0 * SQRT_2),
                places: ImagePlaces::Own {
                    reversed: false,
                    at: &evenly,
                },
            },
        ];
        let (loft, on) = ruled_loft(&images, &arc, (0.0, quarter)).expect("no fit is needed");
        assert!(on.iter().all(Option::is_some), "both images are curves of the loft");
        assert!(loft.eval(0.5, 0.0).dist(arc.eval(quarter / 2.0)) < 1e-12);
        assert!(loft.eval(0.5, 1.0).dist(Vec3::new(1.0, 1.0, 1.0)) < 1e-12);
        let beyond = 0.25;
        let on_the_tangent = Vec3::new(-2.0 * quarter * beyond, 2.0, 0.0);
        assert!(loft.eval(1.0 + beyond, 0.0).dist(on_the_tangent) < 1e-12);
        assert!(arc.eval(quarter * (1.0 + beyond)).dist(on_the_tangent) > 0.1);
        // Before the start likewise, along +y reversed from (2, 0, 0).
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
    fn an_image_of_another_parameter_is_met_at_the_places_of_the_points_of_the_edge() {
        // The end of a round of radius 10 about z, cut off askew: its points (10 cos t, 10 sin t, cos t / 10) go level
        // to the axis, each to its own height cos t / 10. The portion of the axis from the height at t = π/8 down to 0
        // has its length as its parameter: joined by equal shares, the points of the edge would lean by up to 0.0096
        // from their ways. The section of the loft at the axis is a fit of the places instead, whichever way the
        // portion runs. From t = 0 on there is none: the places stand still there.
        let height = 0.1;
        let across = Vec3::new(10.0, 0.0, height);
        let frame = Frame::new(Vec3::ZERO, across.cross(Vec3::Y), across).expect("not parallel");
        let section = Curve::Ellipse(Ellipse::new(frame, across.length(), 10.0));
        assert!(section.eval(FRAC_PI_2).dist(Vec3::new(0.0, 10.0, 0.0)) < 1e-12);
        let at_axis = |t: f64| Vec3::new(0.0, 0.0, height * cos(t));
        let first = FRAC_PI_8;
        for (start, reversed) in [(first, false), (first, true), (0.0, false), (0.0, true)] {
            let top = height * cos(start);
            let (from, along) = if reversed { (0.0, Vec3::Z) } else { (top, -Vec3::Z) };
            let axis = Curve::Line(Line::new(Vec3::Z * from, along));
            let images = [
                SideImage::keeping(&section, (start, FRAC_PI_2)),
                SideImage {
                    curve: &axis,
                    range: (0.0, top),
                    places: ImagePlaces::Own { reversed, at: &at_axis },
                },
            ];
            let found = ruled_loft(&images, &section, (start, FRAC_PI_2));
            if start < first {
                assert!(found.is_none(), "reversed: {reversed}");
                continue;
            }
            let (loft, on) = found.expect("the places have a fit");
            assert!(
                on[0].is_some() && on[1].is_none(),
                "the axis is no curve of equal shares"
            );
            for i in 0..=8 {
                let share = f64::from(i) / 8.0;
                let t = start + share * (FRAC_PI_2 - start);
                for v in [0.0, 0.25, 0.75, 1.0] {
                    let way = section.eval(t) + (at_axis(t) - section.eval(t)) * v;
                    assert!(
                        loft.eval(share, v).coincides(way, FIT_ACCURACY),
                        "{share}, {v}, reversed: {reversed}"
                    );
                }
            }
        }
    }

    /// A square of the side 10 on the ground, and its edge y = 0, which runs along x.
    fn square(world: &mut World) -> pm_topology::LaneId {
        let body = crate::tests::sheet(world, &[crate::tests::rectangle(10.0, 10.0)]);
        let face = world.body(body).faces().next().expect("one face");
        let lane = face
            .lanes()
            .find(|l| l.edge().vertices().all(|v| v.point().y.abs() < 1e-12))
            .expect("the edge y = 0");
        let edge = lane.edge();
        assert!((edge.t0(), edge.t1()) == (0.0, 10.0) && edge.curve().eval(0.0).x < 5.0);
        lane.id()
    }

    /// The largest distance of `curve` over `range` from `pcurve` on `surface`, at nine places.
    fn off_surface(surface: &Surface, pcurve: &PCurve, curve: &Curve, range: (f64, f64)) -> f64 {
        (0..=8)
            .map(|k| {
                let t = part_bound(range.0, range.1, 8, k);
                let uv = pcurve.eval(t);
                surface.eval(uv.x, uv.y).dist(curve.eval(t))
            })
            .fold(0.0, f64::max)
    }

    #[test]
    fn a_side_whose_images_lie_in_a_plane_is_that_plane_and_any_curve_on_it_closes_it() {
        // The edge from (0, 0) to (10, 0) of a square on the ground, and its image 1.1 lower, which runs on to where
        // the circle of radius 4 about (14, 0, 0) in the plane y = 0 reaches z = −1.1: x = 14 − √(16 − 1.21). Both lie
        // in the plane y = 0, which is the side; the arc of the circle between the ends of the images closes it at the
        // end of the edge.
        let mut world = World::new();
        let lane = square(&mut world);
        let lane = world.lane(lane);
        let edge = lane.edge();
        let along = (edge.t0(), edge.t1());
        let reach = 14.0 - sqrt(16.0 - 1.21);
        let lower = Curve::Line(Line::new(Vec3::new(0.0, 0.0, -1.1), Vec3::X));
        let images = [
            SideImage::keeping(edge.curve(), along),
            SideImage::keeping(&lower, (0.0, reach)),
        ];
        // About (14, 0, 0) in the plane y = 0 from (10, 0, 0), the angle t at (14 − 4 cos t, 0, 4 sin t).
        let frame = Frame::new(Vec3::new(14.0, 0.0, 0.0), Vec3::Y, -Vec3::X).expect("not parallel");
        let arc = Curve::Circle(Circle::new(frame, 4.0));
        let low = -pm_numerics::asin(1.1 / 4.0);
        assert!(arc.eval(low).dist(Vec3::new(reach, 0.0, -1.1)) < 1e-12);
        let closing = (&arc, (low, 0.0), 1e-9);
        let side = ruled_side(lane, along, &images, &[closing], 1e-9, |_, _| Some(Facing::Outward)).expect("a side");
        let Surface::Plane(plane) = &side.surface else {
            panic!("the plane of the images, not {}", side.surface);
        };
        assert!(plane.frame().z().cross(Vec3::Y).length() < 1e-12, "the plane y = 0");
        assert!(off_surface(&side.surface, &side.closing[0], &arc, (low, 0.0)) < 1e-9);
        // An arc beside the plane does not close it.
        let beside = Frame::new(Vec3::new(14.0, 0.001, 0.0), Vec3::Y, -Vec3::X).expect("not parallel");
        let beside = Curve::Circle(Circle::new(beside, 4.0));
        let missed = ruled_side(
            lane,
            along,
            &images,
            &[closing, (&beside, (low, 0.0), 1e-9)],
            1e-9,
            |_, _| Some(Facing::Outward),
        );
        assert!(matches!(missed, Err(SideMiss::Closing(1))));
    }

    #[test]
    fn a_closing_line_beside_the_images_that_misses_the_plane_leaves_the_ruled_loft() {
        // The edge along x over [0, 10] and its image 2 above it, which leans over the edge from y = −0.8 to y = 0.8 of
        // the tolerance: the upright plane through the edge holds both within the tolerance, and is the side as long as
        // nothing closes it. The line that closes it at x = 10 lies 0.9 of the tolerance beside the ends of both, which
        // it may. From the plane it lies 1.7 at its upper end, from the loft of the images 0.9. A line 1.1 beside them
        // closes neither.
        const TOL: f64 = 1e-3;
        let mut world = World::new();
        let lane = square(&mut world);
        let lane = world.lane(lane);
        let along = (lane.edge().t0(), lane.edge().t1());
        let lean = Vec3::Y * (0.8 * TOL);
        let from = Vec3::new(0.0, 0.0, 2.0) - lean;
        let to = Vec3::new(10.0, 0.0, 2.0) + lean;
        let image = Curve::Line(Line::new(from, (to - from).normalized().expect("apart")));
        let images = [
            SideImage::keeping(lane.edge().curve(), along),
            SideImage::keeping(&image, along),
        ];
        let open = side_surface(lane, along, &images, &[], TOL).expect("a side");
        assert!(matches!(open.surface, Surface::Plane(_)), "{}", open.surface);
        let line = |beside: f64| {
            let beside = Vec3::Y * (beside * TOL);
            Line::from_to(Vec3::X * 10.0 + beside, to + beside).expect("apart")
        };
        let (near, length) = line(0.9);
        let near = Curve::Line(near);
        let side = side_surface(lane, along, &images, &[(&near, (0.0, length), TOL)], TOL).expect("a side");
        assert!(matches!(side.surface, Surface::Loft(_)), "{}", side.surface);
        assert!((side.deviation - 0.9 * TOL).abs() < 1e-6 * TOL, "{}", side.deviation);
        assert!((off_surface(&side.surface, &side.closing[0], &near, (0.0, length)) - 0.9 * TOL).abs() < 1e-6 * TOL);
        let (far, length) = line(1.1);
        let far = Curve::Line(far);
        assert!(matches!(
            side_surface(lane, along, &images, &[(&far, (0.0, length), TOL)], TOL),
            Err(SideMiss::Closing(0))
        ));
    }

    #[test]
    fn a_curve_on_another_surface_that_is_straight_has_a_plane_for_its_side() {
        // A ruling of the cylinder of radius 5 about the line y = 0, z = −5, as a curve in its parameter plane that
        // runs along the ruling up to a rounding of its direction, so that it has no closed form; the edge of a square
        // lies on it. Its image 2 below is the same on the cylinder of radius 3. A helix over the same range is not
        // straight and lies in no plane, nor does a circle around the cylinder, whose two ends are one place.
        let mut world = World::new();
        let lane = square(&mut world);
        let lane = world.lane(lane);
        let along = (lane.edge().t0(), lane.edge().t1());
        let frame = Frame::new(Vec3::new(0.0, 0.0, -5.0), Vec3::X, Vec3::Z).expect("not parallel");
        let on = |radius: f64, turn: f64| {
            let around = Surface::Cylinder(Cylinder::new(frame, radius));
            let way = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(turn, 1.0)));
            Curve::Surface(Arc::new(SurfaceCurve::new(around, way)))
        };
        for (turn, plane) in [(1e-18, true), (0.02, false)] {
            let (upper, lower) = (on(5.0, turn), on(3.0, turn));
            let images = [SideImage::keeping(&upper, along), SideImage::keeping(&lower, along)];
            let side = side_surface(lane, along, &images, &[], LINEAR_RESOLUTION).expect("a side");
            assert_eq!(
                matches!(side.surface, Surface::Plane(_)),
                plane,
                "{turn}: {}",
                side.surface
            );
            for (pcurve, curve) in side.images.iter().zip([&upper, &lower]) {
                assert!(off_surface(&side.surface, pcurve, curve, along) < 1e-9, "{turn}");
            }
        }
        let around = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(TAU / 10.0, 0.0)));
        let around = Curve::Surface(Arc::new(SurfaceCurve::new(
            Surface::Cylinder(Cylinder::new(frame, 5.0)),
            around,
        )));
        let across = Surface::Plane(Plane::new(frame));
        assert!(on_side(&across, &around, along, true).is_none());
    }

    #[test]
    fn a_twisted_side_is_the_ruled_loft_closed_by_a_ruling_or_by_the_section_with_a_face_across() {
        // The edge (t, 0, 0) for t up to 10 and its image (t, 1 − t / 5, −1.1): the side S(t, v) = (t, v (1 − t / 5),
        // −1.1 v) is a saddle. The plane x = 10 + z cuts it in t = 10 − 1.1 v, from the end of the edge to the point of
        // the image at t = 8.9: the parabola (10 − 1.1 v, v (0.22 v − 1), −1.1 v), which closes it there. At the start
        // the ruling from (0, 0, 0) to (0, 1, −1.1) does.
        let mut world = World::new();
        let lane = square(&mut world);
        let lane = world.lane(lane);
        let edge = lane.edge();
        let along = (edge.t0(), edge.t1());
        let speed = Vec3::new(1.0, -0.2, 0.0);
        let points = [0.0, 5.0, 10.0].map(|t| Vec3::new(0.0, 1.0, -1.1) + speed * t);
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 10.0, 10.0, 10.0], false).expect("one span");
        let image = NurbsCurve::new(Arc::new(knots), points.to_vec(), Vec::new()).expect("a line at its own speed");
        let image = Curve::Nurbs(Arc::new(image));
        let images = [
            SideImage::keeping(edge.curve(), along),
            SideImage::keeping(&image, (0.0, 8.9)),
        ];
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("one span");
        let points = vec![
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(9.45, -0.5, -0.55),
            Vec3::new(8.9, -0.78, -1.1),
        ];
        let section = NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("a parabola");
        let section = Curve::Nurbs(Arc::new(section));
        let (up, length) = Line::from_to(Vec3::new(0.0, 1.0, -1.1), Vec3::ZERO).expect("apart");
        let up = Curve::Line(up);
        let closing = [(&up, (0.0, length), 1e-7), (&section, (0.0, 1.0), 1e-7)];
        let side = ruled_side(lane, along, &images, &closing, 1e-7, |_, _| Some(Facing::Outward)).expect("a side");
        assert!(matches!(side.surface, Surface::Loft(_)), "{}", side.surface);
        for (image, pcurve) in images.iter().zip(&side.images) {
            assert!(off_surface(&side.surface, pcurve, image.curve, image.range) < 1e-12);
        }
        assert!(matches!(side.closing[0], PCurve::Line2(_)), "the ruling at u = 0");
        assert!(off_surface(&side.surface, &side.closing[0], &up, (0.0, length)) < 1e-12);
        assert!(off_surface(&side.surface, &side.closing[1], &section, (0.0, 1.0)) < 1e-7);
        // The line between the ends of the two images leaves the saddle.
        let (chord, length) = Line::from_to(Vec3::new(10.0, 0.0, 0.0), Vec3::new(8.9, -0.78, -1.1)).expect("apart");
        let chord = Curve::Line(chord);
        let missed = ruled_side(lane, along, &images, &[(&chord, (0.0, length), 1e-7)], 1e-7, |_, _| {
            Some(Facing::Outward)
        });
        assert!(matches!(missed, Err(SideMiss::Closing(0))));
    }

    #[test]
    fn the_side_over_a_curve_of_a_flat_face_is_the_extrusion_of_that_curve() {
        // A half of an ellipse on the ground and its image 2 above it: the curve swept along z, with its parameter as u
        // and the height as v, closed by its rulings; the same from the middle of the way down as from the ground up.
        let ellipse = |height: f64| {
            let frame = Frame::new(Vec3::Z * height, Vec3::Z, Vec3::X).expect("not parallel");
            Curve::Ellipse(Ellipse::new(frame, 5.0, 3.0))
        };
        let half = std::f64::consts::PI;
        let mut world = World::new();
        let (start, end) = (Vec3::new(5.0, 0.0, 0.0), Vec3::new(-5.0, 0.0, 0.0));
        let (chord, length) = Line::from_to(end, start).expect("apart");
        let segments = [(ellipse(0.0), half), (Curve::Line(chord), length)]
            .into_iter()
            .zip([1, 2])
            .map(|((curve, t1), number)| ProfileSegment {
                curve,
                t0: 0.0,
                t1,
                direction: Direction::Along,
                name: Name::numbered(None, Token::Line, number),
            })
            .collect();
        let corners = vec![start, end];
        let body = crate::tests::sheet(&mut world, &[ProfileLoop { segments, corners }]);
        let face = world.body(body).faces().next().expect("one face");
        let lane = face
            .lanes()
            .find(|l| matches!(l.edge().curve(), Curve::Ellipse(_)))
            .expect("the arc");
        let along = (lane.edge().t0(), lane.edge().t1());
        for heights in [(0.0, 2.0), (1.0, -1.0)] {
            let (low, high) = (ellipse(heights.0), ellipse(heights.1));
            let images = [SideImage::keeping(&low, along), SideImage::keeping(&high, along)];
            let (up, length) = Line::from_to(low.eval(along.0), high.eval(along.0)).expect("apart");
            let up = Curve::Line(up);
            let closing = [(&up, (0.0, length), 1e-9)];
            let side = ruled_side(lane, along, &images, &closing, 1e-9, |_, _| Some(Facing::Outward)).expect("a side");
            assert!(matches!(side.surface, Surface::Extrusion(_)), "{}", side.surface);
            for (image, pcurve) in images.iter().zip(&side.images) {
                assert!(off_surface(&side.surface, pcurve, image.curve, along) < 1e-12);
                assert!(
                    (pcurve.eval(along.0).x - along.0).abs() < 1e-12,
                    "u is the parameter of the edge"
                );
            }
            assert!(off_surface(&side.surface, &side.closing[0], &up, (0.0, length)) < 1e-12);
        }
        // An image that turns away from the ellipse is no copy of it: its side is the loft. So is that of an image that
        // is right above the ellipse at both ends and at the middle and sways between them.
        let low = ellipse(0.0);
        let turned = Frame::new(Vec3::Z * 2.0, Vec3::Z, Vec3::new(cos(0.1), sin(0.1), 0.0)).expect("not parallel");
        let turned = Curve::Ellipse(Ellipse::new(turned, 5.0, 3.0));
        let sways = |t: f64| low.eval(t) + Vec3::new(0.1 * sin(4.0 * t), 0.0, 2.0);
        let quarters = part_bounds(along.0, along.1, 4).collect();
        let (swaying, _) = NurbsCurve::fit(quarters, |t| Ok(sways(t)), |_, a, b| a.dist(b)).expect("a smooth curve");
        for image in [turned, Curve::Nurbs(Arc::new(swaying))] {
            let images = [SideImage::keeping(&low, along), SideImage::keeping(&image, along)];
            let side = side_surface(lane, along, &images, &[], 1e-9).expect("a side");
            assert!(matches!(side.surface, Surface::Loft(_)), "{}", side.surface);
        }
    }

    #[test]
    fn an_image_that_runs_on_beyond_the_edge_lies_on_the_side_only_where_it_runs_on_as_the_side_does() {
        // An arc of an ellipse on the ground, its image 2 above it turned a little, so that the side is a loft; run on
        // beyond the end of the edge the image goes on around its ellipse, where the side runs straight.
        let mut world = World::new();
        let lane = square(&mut world);
        let lane = world.lane(lane);
        let along = (0.0, 10.0);
        let frame = Frame::new(Vec3::new(0.0, 20.0, 2.0), Vec3::Z, -Vec3::Y).expect("not parallel");
        // Its angle grows by 1 for a length of 20 of the edge below: its parameter is not that of the edge.
        let round = Circle::new(frame, 20.0);
        let bent = Curve::Circle(round);
        let slow = |t: f64| bent.eval(t / 20.0);
        let (fitted, _) =
            NurbsCurve::fit(vec![0.0, 5.0, 10.0, 12.0], |t| Ok(slow(t)), |_, a, b| a.dist(b)).expect("fits");
        let image = Curve::Nurbs(Arc::new(fitted));
        let within = [
            SideImage::keeping(lane.edge().curve(), along),
            SideImage::keeping(&image, along),
        ];
        assert!(side_surface(lane, along, &within, &[], 1e-8).is_ok());
        let beyond = [within[0], SideImage::keeping(&image, (0.0, 12.0))];
        assert!(matches!(
            side_surface(lane, along, &beyond, &[], 1e-8),
            Err(SideMiss::Image)
        ));
    }
}
