//! What two surfaces know of each other from their definitions, asked before the closed forms and the search: the
//! branches along which they touch by their construction, cut to the search region, and whether those branches are all
//! the region holds, so that the search can end.
//!
//! Two relations are known:
//!
//! - **A blend surface and its support.** A blend of a cross section tangent to its supports (a round, or a conic)
//!   touches each support given as a surface along its contact curve, which its fit carries in both parameter planes
//!   ([`BlendSurface`], the contact curves of the build). The support is the other surface if it is the same value,
//!   placed like the blend, or the same set of points under another value as far as the definitions tell
//!   ([`Surface::coincidence`], `Same`): the twin faces of a surface that comes back at another place with another
//!   value. On a twin the curve in the parameter plane of the other surface is fitted to the contact curve.
//! - **Two rounds at a joint.** Two rounds whose regions both end at a cross section, where both cross sections are
//!   one circle within the tolerance of the joint (the pieces of a chain on both sides of a joint), touch along the
//!   arc of that circle that both regions hold. The tolerance of a joint is the linear resolution, or the deviation
//!   of a tangential branch along both cross sections that the caller knows ([`joint_tolerance`]): whoever built the
//!   joint measured how far its cross sections lie apart. A round is the fitted blend surface, or the cylinder or the
//!   torus that the round of a straight or a circular edge is ([`Canal`]); one of the two is a blend surface, two
//!   analytic ones have their closed form. Two chamfers share the segment at their joint likewise, the fitted blend of
//!   a chamfer or the plane or the cone that the chamfer of a straight or a circular edge is: they touch along it
//!   where their normals are parallel there, and cut across each other along it otherwise, a crease.
//!
//! **When the relation is all.** The search ends with the relation where a rule proves that the surfaces meet nowhere
//! else in the region, within the tolerance; otherwise the branches of the relation go to the search as known branches
//! (so that it need not find a touch it cannot trace) and the search decides the rest.
//!
//! - A round against a support with a signed distance ([`Surface::implicit`]: plane, cylinder, cone, sphere, torus;
//!   not a conic, whose points do not lie on the spheres of its balls, so that its touches are known branches only):
//!   the centre c(u) of every ball of the blend lies at the distance ρ(u) from the support by construction (its cross
//!   sections are solved so), and every point of the blend lies on the sphere of its ball. The signed distance d is
//!   1-Lipschitz ([`pm_geometry::DISTANCE_LIPSCHITZ`]), so on the side of the centres σ·d(q) ≥ σ·d(c) − |q − c| = 0
//!   for every point q of the blend: the blend never crosses the whole unbounded support, whatever the regions. It
//!   comes within the tolerance of it only where σ·d ≤ τ. That set holds the contact curve; the rule proves it holds
//!   nothing else of the region of the blend by enclosures of d over the boxes of cells of that region
//!   ([`Implicit::distance_over`]), except a strip along the contact curve in which the zone of the touch lies
//!   ([`contact_strip`]). The meeting points within the strip are those of the touch along the contact curve.
//! - Two rounds at a joint: each region lies on its own closed side of the plane of the shared circle (within the
//!   tolerance of the joint), the two on opposite sides, and farther than the tolerance from it except a sliver at the
//!   joint whose points lie within its reach of the circle (its length times the bound of the derivative along u).
//!   Two points within the tolerance of each other then both lie within the tolerance of the plane, so in the slivers,
//!   within their reaches of the circle: the touch along it ([`on_its_side`]). The reaches are together at most
//!   [`MAX_LOCAL_TOL`], what the model carries as the tolerance of an edge. A region that runs on past the plane far
//!   from the joint (a rim rounded over more than a half turn) is asked over its stretch next to the joint alone
//!   ([`near_its_side`]), and what lies beyond is parted from the other region by boxes ([`apart`]). Two regions
//!   that close a chain have a joint at each end of both, and each joint has its stretches and its plane
//!   ([`joints_are_all`]). Where the caller names the boxes of each range that hold all it asks about
//!   ([`Hints::asked`]), the rule is proven over them alone: beside the band of a piece of a round its blend may fold,
//!   and no box that holds the fold lies on one side of the plane.
//!
//! For the search with the branches of a relation, the roles of a blend and a loft are chosen by the cost of the
//! projections of the strips about the known branches ([`Related::blend_first`]).
//!
//! Not covered: a rule for the supports without a signed distance (NURBS, extrusion, loft, guided loft, sweep,
//! blend); there the search decides with the branches of the relation as known branches. The branches carry no
//! origin, as [`crate::IntersectionBranch`] has no such field.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    BlendSupport, BlendSurface, Coincidence, Curve, CurveEval, Frame, Implicit, Line, Line2, PCurve, PCurveEval,
    ParameterAxis, SectionProfile, SupportSide, Surface, SurfaceCurve, SurfaceEval, representative_from,
};
use pm_numerics::{
    Box2, Box3, LINEAR_RESOLUTION, MAX_LOCAL_TOL, Transform, Vec2, compare_exact, equal_exact, is_sliver, larger_exact,
    larger_tolerance, part_bounds, same_parameter, smaller_exact, sqrt,
};

use crate::curve_distance::is_longer_than;
use crate::surface_surface::{Raw, uncovered};
use crate::{
    BranchEnds, Contact, GeometricAlgorithmsBlendSurface, GeometricAlgorithmsCurve, Hints, IntersectionBranch,
    PointKind, SearchRegion, SurfaceIntersection,
};

/// How deep, in tolerances, the blend must lie beyond the support at the rim of the strip along the contact curve
/// ([`contact_strip`]) at its samples: twice the tolerance, so that the cells beyond the strip have the margin of a
/// tolerance for the looseness of their enclosures, where the distance grows with the second order.
const STRIP_DEPTH: f64 = 2.0;

/// How many times the width of the strip along the contact curve is grown from its first guess, √(2 τ / ρ) of a plane
/// support, by doubling, before the touch counts as not isolated across the curve (a support curved like the ball,
/// along which it touches over a band): 2¹⁶, from a zone of a few thousandths of a radian to beyond a half turn.
const STRIP_DOUBLINGS: usize = 16;

/// How many samples along the contact curve set the width of its strip ([`contact_strip`]): the ends, the middle and
/// the quarters and eighths between them.
const STRIP_SAMPLES: usize = 9;

/// The most cells the rule for a round on a support with a signed distance encloses before it gives up and leaves the
/// region to the search. A round along a straight edge on a plane needs a few dozen, its boxes lying along the plane.
/// The box of a cell is that of the spans of the fit over it (`BlendSurface::bounding_box`), which does not shrink
/// with the cell along u: where the blend curves along u (a round on a cylinder, a cone or a torus), the cells next to
/// the strip find no enclosure beyond the tolerance at any size, and the rule gives up after these cells, a small
/// fraction of the cost of the search it leaves the region to.
const MAX_CELLS: usize = 512;

/// The most boxes [`rim_cuts`] takes of a curve against one rim: a crossing needs about fifty halvings down to the
/// parameter resolution, a curve running along the rim a box per piece; beyond, the open pieces are cuts as they are.
const MAX_RIM_PIECES: usize = 1024;

/// How many times a piece of a region is halved towards the joint by [`on_its_side`] before it gives up: from a region
/// of a metre to the linear resolution, 2⁴⁰.
const MAX_SIDE_HALVINGS: usize = 40;

/// How many times [`near_its_side`] halves the stretch of a region next to a joint until that stretch lies on its side
/// of the plane of the joint: 6, down to a sixty-fourth of the region. A round runs on its side of a cross section
/// until its edge has turned by a quarter, a sixty-fourth of a region of sixteen turns; a region that needs more is
/// left to the search.
const MAX_NEAR_HALVINGS: usize = 6;

/// Into how many strips along its cross sections a region is cut for its side of the plane of a joint
/// ([`on_its_side`]): 8. Across the band of a round the rate at which its cross sections part goes from 1 − r/ρ to
/// 1 + r/ρ (ρ the radius of curvature of its edge towards the side); in an eighth of the band it changes by a quarter
/// of r/ρ at most, so that the sliver of a strip and the bound of the derivative over it belong to the same points
/// within that. A band that needs finer strips is left to the search.
const SIDE_STRIPS: usize = 8;

/// Into how many pieces along its cross sections the part of a region beyond the stretch next to a joint is cut for
/// the boxes that part it from the other region ([`apart`]): 8. The box of a round over an eighth of its way
/// follows it within the sagitta of that eighth; a part that needs finer boxes to clear the other region runs so
/// close to it that the search has to decide.
const FAR_PIECES: usize = 8;

/// The branches two surfaces share by their construction within a search region, and whether they are all the region
/// holds.
///
/// Invariant: every branch is tangential and lies in both parameter ranges of the region, with its curves on both
/// surfaces within its deviation. `complete` holds only where a rule of the module proves that the surfaces meet
/// nowhere else within the tolerance in the region, or in the boxes of it the caller asks about ([`Hints::asked`]).
/// Established by [`related`].
#[derive(Debug, Default)]
pub(crate) struct Related {
    /// The branches, as the closed forms give theirs.
    pub(crate) branches: Vec<Raw>,
    /// Whether the branches are all the region holds.
    pub(crate) complete: bool,
    /// See [`Related::blend_first`].
    blend_first: bool,
}

impl Related {
    /// Whether a holds a contact curve of the relation as a blend on b, a loft or a guided loft: then the search, which
    /// samples the strips about the known branches on its first surface and projects the samples onto its second, runs
    /// with the roles swapped, projecting onto the blend (by the plane of its cross section through the point) instead
    /// of onto the loft (by start values per span and Newton through its sections). The result is that of the search
    /// either way, within the tolerance; only the cost differs.
    ///
    /// Only a loft and a guided loft as the support swap the roles; on every other support they stay as given.
    pub(crate) fn blend_first(&self) -> bool {
        self.blend_first
    }

    /// `hints` with the branches of the relation of `a` and `b` added as known branches: what the search takes where
    /// the relation is not all the region holds, so that it need not find the touch, which it cannot trace. A branch of
    /// the relation is assembled with the known branches of `hints` as every branch of a closed form or of the search
    /// is ([`uncovered`]): where a known branch runs along it, that piece is the caller's, and only the pieces no known
    /// branch covers are added. Each end of an added piece is the point of `through` within the tolerance of it, the
    /// end of the known branch it continues or an end of another piece, or else a point of its own after those of
    /// `hints`. Unchanged where nothing is added.
    ///
    /// # Cost
    /// Per branch of the relation and known branch of `hints`, up to five projections; per end of a piece a pass over
    /// the points of `through`.
    pub(crate) fn as_hints(&self, (a, b): (&Surface, &Surface), hints: &Hints, tol: f64) -> Hints {
        let mut out = hints.clone();
        for r in &self.branches {
            let period = r.curve.period().filter(|_| r.closed);
            for (t0, t1, closed) in uncovered((a, b), r, &hints.known, period, tol) {
                let ends = if closed {
                    BranchEnds::Closed
                } else {
                    let mut point = |t: f64| {
                        let p = r.curve.eval(t);
                        out.through.iter().position(|q| q.coincides(p, tol)).unwrap_or_else(|| {
                            out.through.push(p);
                            out.through.len() - 1
                        })
                    };
                    BranchEnds::Open(point(t0), point(t1))
                };
                out.known.push(IntersectionBranch {
                    curve: r.curve.clone(),
                    pcurve_a: r.pcurve_a.clone(),
                    pcurve_b: r.pcurve_b.clone(),
                    t0,
                    t1,
                    ends,
                    contact: r.contact,
                    deviation: r.deviation,
                });
            }
        }
        out
    }
}

/// `result` of an intersection with the hints of [`Related::as_hints`], for the caller who gave `given` points
/// `through`: a point of a hint the relation added is no hint of the caller's; it is a point `Junction` where more than
/// one branch ends there, otherwise a point `Boundary` where the branch of the relation leaves the region.
///
/// # Cost
/// One pass over the branches and the points.
pub(crate) fn released(mut result: SurfaceIntersection, given: usize) -> SurfaceIntersection {
    let mut ends = vec![0_usize; result.points.len()];
    for b in &result.branches {
        if let BranchEnds::Open(s, e) = b.ends {
            ends[s] += 1;
            ends[e] += 1;
        }
    }
    for (p, n) in result.points.iter_mut().zip(ends) {
        if p.hint.is_some_and(|h| h >= given) {
            p.hint = None;
            p.kind = if n > 1 {
                PointKind::Junction
            } else {
                PointKind::Boundary(None)
            };
        }
    }
    result
}

/// The relations of `a` and `b` within `region` (see the module): the contact curves of a round on its support and
/// the arcs of the circles two rounds share at a joint, cut to the region, and whether the rules prove them all.
/// Without a relation, empty and not complete. Of `hints`, what the caller knows, two things count: a known branch
/// that is tangential and runs along the cross sections at which both regions end gives the tolerance of that joint
/// ([`joint_tolerance`]), and the boxes it asks about ([`Hints::asked`]) are where the joints are proven to be all
/// ([`joints_are_all`]).
///
/// # Preconditions
/// As for [`crate::GeometricAlgorithmsSurface::intersect`]; `tol` > 0.
///
/// # Cost
/// Per support of a blend that is the other surface: the fits of its contact curve over the region
/// ([`GeometricAlgorithmsBlendSurface::contact_pcurves`]), on a twin a fit of its curve on the other surface, the
/// crossings of both curves in the parameter planes with the rims of the region ([`pieces_in`]), and on a support
/// with a signed distance at most [`MAX_CELLS`] boxes of the blend and enclosures of the distance. For two rounds, one
/// of them a blend: four circles of their cross sections, a map of their parameters per pair, and per region at most
/// [`MAX_SIDE_HALVINGS`] boxes and bounds of the derivative. Nothing for a pair without a blend.
pub(crate) fn related(a: &Surface, b: &Surface, region: &SearchRegion, hints: &Hints, tol: f64) -> Related {
    let mut related = Related::default();
    let mut all = true;
    for blend_is_a in [true, false] {
        let (x, y, uv_x, uv_y) = if blend_is_a {
            (a, b, region.uv_a, region.uv_b)
        } else {
            (b, a, region.uv_b, region.uv_a)
        };
        let Surface::Blend(blend) = x else {
            continue;
        };
        // A chord crosses its supports; a round and a conic touch them along their contact curves.
        if blend.is_chord() {
            continue;
        }
        for side in [SupportSide::Left, SupportSide::Right] {
            let BlendSupport::Surface(support, _) = blend.support(side) else {
                continue;
            };
            let Some(placed) = placed_support(blend, support) else {
                all = false;
                continue;
            };
            let same_value = placed == *y;
            if !same_value && placed.coincidence(y, tol, || region.space.diagonal()) != Coincidence::Same {
                continue;
            }
            let Some(contact) = contact(x, blend, side, y, same_value, (uv_x, uv_y), tol) else {
                all = false;
                continue;
            };
            let implicit = y.implicit();
            // The rule that the touch is all holds for the points on the spheres of the balls, those of a circle.
            all &= contact.whole
                && blend.profile().is_circle()
                && implicit.is_some_and(|d| touch_is_all(x, blend, &contact, d, uv_x, tol));
            related.blend_first |= blend_is_a && matches!(y, Surface::Loft(_) | Surface::GuidedLoft(_));
            related
                .branches
                .extend(contact.branches.into_iter().map(|r| oriented(r, blend_is_a)));
        }
    }
    // A joint of two surfaces of cross sections, one of them a blend: two analytic ones have their closed form.
    if matches!(a, Surface::Blend(_)) || matches!(b, Surface::Blend(_)) {
        let found = Canal::views(a)
            .into_iter()
            .flat_map(|first| Canal::views(b).into_iter().map(move |second| (first, second)))
            .find_map(|(first, second)| {
                let joints = joints(first, second, region, &hints.known, tol);
                (!joints.is_empty()).then(|| {
                    let alone = joints_are_all(first, second, region, &hints.asked, &joints, tol);
                    (joints, alone)
                })
            });
        if let Some((joints, alone)) = found {
            all &= alone;
            related.branches.extend(joints.into_iter().map(|joint| joint.branch));
        }
    }
    related.complete = all && !related.branches.is_empty();
    related
}

/// The support surface `support` of `blend` placed like the blend: the same value where the placement is the identity.
/// Empty where a placement with a scale leaves the support no image ([`SurfaceEval::similar`]).
fn placed_support(blend: &BlendSurface, support: &Surface) -> Option<Surface> {
    if equal_exact(
        blend.placement(),
        &Transform::IDENTITY,
        "a placement as built: the identity exactly where none moved the blend",
    ) {
        Some(support.clone())
    } else {
        support.similar(blend.placement())
    }
}

/// A branch of the relations with the blend as a (`blend_is_a`) or as b: its curves in the parameter planes swapped
/// where the blend is b.
fn oriented(r: Raw, blend_is_a: bool) -> Raw {
    if blend_is_a {
        r
    } else {
        Raw {
            pcurve_a: r.pcurve_b.clone(),
            pcurve_b: r.pcurve_a.clone(),
            ..r
        }
    }
}

/// The contact curve of a round with one of its supports within a region (see [`contact`]).
struct ContactCurve {
    /// The pieces within both ranges of the region, the blend as a.
    branches: Vec<Raw>,
    /// The curve on the blend, over `range`.
    on_blend: PCurve,
    /// The range of u over which it was fitted: that of the region within the data of the blend.
    range: (f64, f64),
    /// Whether `range` is the whole range of u of the region: where it is not, the region holds more of the blend than
    /// the relation explains.
    whole: bool,
}

/// The contact curve of `blend` (the surface `x`) with its support `side`, which is the surface `y` (its value where
/// `same_value`, otherwise a twin): the curve on the blend over the range of u of `uv.0` within the data of the blend,
/// on y its curve of the fit, or on a twin a curve fitted to it, each laid in the period of its range in `uv`
/// ([`SurfaceEval::unrolled_pcurve`] about the middle of the range) and cut to both ranges. Empty where the contact
/// curves cannot be fitted.
///
/// # Cost
/// The fits of the contact curve over the range, a fit on a twin, and the cuts with the rims ([`pieces_in`]).
fn contact(
    x: &Surface,
    blend: &BlendSurface,
    side: SupportSide,
    y: &Surface,
    same_value: bool,
    uv: (Box2, Box2),
    tol: f64,
) -> Option<ContactCurve> {
    let (d0, d1) = blend.data_range();
    let u0 = larger_exact(
        uv.0.min.x,
        d0,
        "the starts of two ranges, the later of which bounds both",
    );
    let u1 = smaller_exact(
        uv.0.max.x,
        d1,
        "the ends of two ranges, the earlier of which bounds both",
    );
    if compare_exact(u0, u1, "the ends of the common range of two ranges") != Ordering::Less {
        return None;
    }
    let whole = compare_exact(
        u0,
        uv.0.min.x,
        "the start of a range, the region's where it starts there",
    ) == Ordering::Equal
        && compare_exact(u1, uv.0.max.x, "the end of a range, the region's where it ends there") == Ordering::Equal;
    let (on_blend, on_support, deviation) = blend.contact_pcurves(side, u0, u1).ok()?;
    // The regions may name their places a whole number of periods away from where the fits lay the curves: each
    // curve is laid in the period of its region, where its pieces and its strip are measured against it.
    let middle = (u0 + u1) / 2.0;
    let on_blend = x.unrolled_pcurve(&on_blend, middle, uv.0.center());
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(x.clone(), on_blend.clone())));
    // A contact curve not longer than the tolerance is no branch (the assembly drops such pieces), and the rims of a
    // region that thin in u are no curves to cut it with.
    if !is_longer_than(&curve, u0, u1, tol) {
        return Some(ContactCurve {
            branches: Vec::new(),
            on_blend,
            range: (u0, u1),
            whole,
        });
    }
    let (on_y, deviation) = if same_value {
        (on_support, deviation)
    } else {
        let (on_y, fitted) = curve.pcurve_on(y, u0, u1, false).ok()?;
        (
            on_y,
            larger_exact(
                deviation,
                fitted,
                "deviations, the largest of which bounds all; a tie changes nothing",
            ),
        )
    };
    let on_y = y.unrolled_pcurve(&on_y, middle, uv.1.center());
    let pieces = pieces_in([&on_blend, &on_y], [uv.0, uv.1], (u0, u1));
    let branches = pieces
        .into_iter()
        .map(|(t0, t1)| Raw {
            deviation,
            ..Raw::exact(
                curve.clone(),
                on_blend.clone(),
                on_y.clone(),
                (t0, t1),
                false,
                Contact::Tangential,
            )
        })
        .collect();
    Some(ContactCurve {
        branches,
        on_blend,
        range: (u0, u1),
        whole,
    })
}

/// The pieces of [t0, t1] over which both curves `pcurves` lie in their ranges `boxes`: the places where either may
/// cross a rim of its range ([`rim_cuts`]) split the range, and the pieces whose middles lie in both ranges are kept,
/// neighbours joined. A cut more than needed costs only a join.
///
/// # Cost
/// Per curve and rim it reaches beyond, [`rim_cuts`].
fn pieces_in(pcurves: [&PCurve; 2], boxes: [Box2; 2], (t0, t1): (f64, f64)) -> Vec<(f64, f64)> {
    let mut cuts = vec![t0, t1];
    for (pcurve, b) in pcurves.into_iter().zip(boxes) {
        let reach = pcurve.bounding_box(t0, t1);
        for (axis, (lo, hi)) in [(0, (b.min.x, b.max.x)), (1, (b.min.y, b.max.y))] {
            let (rlo, rhi) = (reach.min.component(axis), reach.max.component(axis));
            // A box that is no number tells nothing: both rims are asked.
            let unknown = !(rlo.is_finite() && rhi.is_finite());
            if unknown
                || compare_exact(rlo, lo, "the box of a curve against its range, beyond it or not") == Ordering::Less
            {
                rim_cuts(pcurve, (t0, t1), axis, lo, &mut cuts);
            }
            if unknown
                || compare_exact(rhi, hi, "the box of a curve against its range, beyond it or not") == Ordering::Greater
            {
                rim_cuts(pcurve, (t0, t1), axis, hi, &mut cuts);
            }
        }
    }
    cuts.sort_by(|p, q| compare_exact(*p, *q, "parameters of crossings, sorted exactly; a tie is one cut"));
    let mut pieces: Vec<(f64, f64)> = Vec::new();
    for pair in cuts.windows(2) {
        let (s, e) = (pair[0], pair[1]);
        if compare_exact(s, e, "neighbouring cuts, a piece only where they differ") != Ordering::Less {
            continue;
        }
        let m = (s + e) / 2.0;
        if !pcurves.iter().zip(&boxes).all(|(c, b)| b.contains(c.eval(m))) {
            continue;
        }
        match pieces.last_mut() {
            Some(last)
                if compare_exact(
                    last.1,
                    s,
                    "the end of a piece and the start of the next cut, equal where joined",
                ) == Ordering::Equal =>
            {
                last.1 = e;
            }
            _ => pieces.push((s, e)),
        }
    }
    pieces
}

/// The places where `pcurve` over [t0, t1] may cross the line where its coordinate `axis` (0 for u, 1 for v) is
/// `value`, added to `cuts`: the range halved while the box of the curve over a piece holds the value, a piece whose
/// box lies on one side dropped; the ends of the pieces left at the parameter resolution, or once [`MAX_RIM_PIECES`]
/// pieces are open (a curve that runs along the line), are the cuts. Each crossing lies within its piece, and no piece
/// without one is left: the boxes enclose the curve.
///
/// # Cost
/// A box of the curve over a piece per halving: about the depth to the parameter resolution per crossing, at most
/// [`MAX_RIM_PIECES`] pieces.
fn rim_cuts(pcurve: &PCurve, (t0, t1): (f64, f64), axis: usize, value: f64, cuts: &mut Vec<f64>) {
    let mut open = vec![(t0, t1)];
    let mut boxes = 0;
    while let Some((a, b)) = open.pop() {
        boxes += 1;
        let r = pcurve.bounding_box(a, b);
        let (lo, hi) = (r.min.component(axis), r.max.component(axis));
        // A box that is no number (a curve whose box over a piece the type cannot give) decides nothing: the piece
        // is a cut, and its middle decides.
        if !(lo.is_finite() && hi.is_finite()) {
            cuts.extend([a, b]);
            continue;
        }
        if compare_exact(
            value,
            lo,
            "a rim against a box rounded outward, the curve beyond it or not",
        ) == Ordering::Less
            || compare_exact(
                value,
                hi,
                "a rim against a box rounded outward, the curve beyond it or not",
            ) == Ordering::Greater
        {
            continue;
        }
        if is_sliver(a, b) || boxes > MAX_RIM_PIECES {
            cuts.extend([a, b]);
            continue;
        }
        let m = (a + b) / 2.0;
        open.push((a, m));
        open.push((m, b));
    }
}

/// Whether the touch of the round `blend` (the surface `x`) along `contact` with a support that has the signed
/// distance `implicit` is all the region `uv` of the blend holds within `tol` (see the module): the centres of its
/// balls lie at their radius on one side of the support (the side of the centre in the middle, whichever sense the
/// normal of a twin has), and every cell of the region outside the strip along the contact curve ([`contact_strip`])
/// lies farther than `tol` on that side by the enclosure of the distance over its box. False where the centre does not
/// lie at its radius from the support (the support is not the one the blend rolls on), where the strip finds no width,
/// or beyond [`MAX_CELLS`] cells. A cell is halved along its longer side in space (its extent in the parameter times
/// the bound of the derivative across it), so that the boxes stay round.
///
/// # Cost
/// The strip ([`contact_strip`]); then per cell a box of the blend over it and an enclosure of the distance, O(1),
/// at most [`MAX_CELLS`]. No search, no projection.
fn touch_is_all(
    x: &Surface,
    blend: &BlendSurface,
    contact: &ContactCurve,
    implicit: Implicit<'_>,
    uv: Box2,
    tol: f64,
) -> bool {
    let (u0, u1) = contact.range;
    let middle = (u0 + u1) / 2.0;
    let circle = blend.circle(middle);
    let (centre_distance, _) = implicit.signed_distance(circle.centre);
    let radius = circle.x.length();
    // The centre lies at the radius of its ball from the support by the construction of the cross section, up to the
    // fit, far below the tolerance; otherwise the support is not that of the ball.
    if compare_exact(
        (centre_distance.abs() - radius).abs(),
        tol,
        "the deviation of a centre from its offset against the tolerance, a fit far below it where it is the offset",
    ) == Ordering::Greater
    {
        return false;
    }
    let positive = compare_exact(centre_distance, 0.0, "a distance of a radius, far from zero") == Ordering::Greater;
    let sigma = if positive { 1.0 } else { -1.0 };
    let Some(width) = contact_strip(x, blend, contact, implicit, sigma, uv, tol) else {
        return false;
    };
    let mut cells = vec![uv];
    let mut count = 0;
    while let Some(cell) = cells.pop() {
        count += 1;
        if count > MAX_CELLS {
            return false;
        }
        let along = contact.on_blend.bounding_box(cell.min.x, cell.max.x);
        let in_strip = compare_exact(cell.min.y, along.min.y - width, "a place against the rim of the strip")
            != Ordering::Less
            && compare_exact(cell.max.y, along.max.y + width, "a place against the rim of the strip")
                != Ordering::Greater;
        if in_strip {
            continue;
        }
        let d = implicit.distance_over(&x.bounding_box(cell));
        let depth = if positive { d.lo() } else { -d.hi() };
        if compare_exact(
            depth,
            tol,
            "an enclosure rounded outward against the tolerance it must exceed; at it the cell may touch",
        ) == Ordering::Greater
        {
            continue;
        }
        let (du, dv) = (cell.max.x - cell.min.x, cell.max.y - cell.min.y);
        // A cell across a rim of the strip whose contact curve wanders less than half its width over it is halved
        // across, where the rim parts what lies in the strip from what is proven apart.
        let across_rim = compare_exact(cell.max.y, along.min.y - width, "a place against the rim of the strip")
            == Ordering::Greater
            && compare_exact(cell.min.y, along.max.y + width, "a place against the rim of the strip") == Ordering::Less
            && compare_exact(
                along.max.y - along.min.y,
                dv / 2.0,
                "the wandering of the contact curve over a cell against half its width",
            ) != Ordering::Greater;
        let along_u = !across_rim
            && match x.derivative_bounds(cell) {
                Some(bound) => {
                    compare_exact(
                        du * bound.x,
                        dv * bound.y,
                        "extents of a cell in space, the longer halved; a tie halves across",
                    ) == Ordering::Greater
                }
                None => true,
            };
        let c = cell.center();
        if along_u {
            cells.push(Box2::new(cell.min, Vec2::new(c.x, cell.max.y)));
            cells.push(Box2::new(Vec2::new(c.x, cell.min.y), cell.max));
        } else {
            cells.push(Box2::new(cell.min, Vec2::new(cell.max.x, c.y)));
            cells.push(Box2::new(Vec2::new(cell.min.x, c.y), cell.max));
        }
    }
    true
}

/// The half width in v of the strip along the contact curve on the blend within which the round may come within the
/// tolerance of its support (the zone of the touch, which the rule of [`touch_is_all`] leaves to the touch): at
/// [`STRIP_SAMPLES`] places along the contact curve the offset across it from √(2 τ / ρ), the zone of a plane support,
/// doubled until the blend lies at least [`STRIP_DEPTH`] tolerances beyond the support on both sides (a side outside
/// the region `uv` holds), the largest. Empty where some place needs more than [`STRIP_DOUBLINGS`] doublings: the touch
/// is no isolated touch across the curve.
///
/// The width is no proof: the cells beyond the strip are proven apart, and within the strip every point within the
/// tolerance lies at most its width from the contact curve, which is the zone in which the touch is not resolved.
///
/// # Cost
/// At most [`STRIP_SAMPLES`] · 2 · ([`STRIP_DOUBLINGS`] + 1) evaluations of the blend and of the distance.
fn contact_strip(
    x: &Surface,
    blend: &BlendSurface,
    contact: &ContactCurve,
    implicit: Implicit<'_>,
    sigma: f64,
    uv: Box2,
    tol: f64,
) -> Option<f64> {
    let (u0, u1) = contact.range;
    let mut width: f64 = 0.0;
    for i in 0..STRIP_SAMPLES {
        let u = u0 + (u1 - u0) * i as f64 / (STRIP_SAMPLES - 1) as f64;
        let v = contact.on_blend.eval(u).y;
        let deep = |w: f64| {
            [v - w, v + w].into_iter().all(|place| {
                let outside = compare_exact(place, uv.min.y, "a place against the range of the region")
                    == Ordering::Less
                    || compare_exact(place, uv.max.y, "a place against the range of the region") == Ordering::Greater;
                outside
                    || compare_exact(
                        sigma * implicit.signed_distance(x.eval(u, place)).0,
                        STRIP_DEPTH * tol,
                        "a sampled depth against the depth wanted at the rim of the strip: it sets a width, the cells \
                         beyond prove",
                    ) == Ordering::Greater
            })
        };
        let mut w = sqrt(2.0 * tol / blend.circle(u).x.length());
        let mut doublings = 0;
        while !deep(w) {
            doublings += 1;
            if doublings > STRIP_DOUBLINGS {
                return None;
            }
            w *= 2.0;
        }
        width = larger_exact(
            width,
            w,
            "widths, the largest of which holds all; a tie changes nothing",
        );
    }
    Some(width)
}

/// A surface swept by a cross section, seen by its cross sections: the fitted blend of a round or of a chamfer, or
/// the analytic surface that the blend of a straight or a circular edge is: a cylinder or a torus for a round, a plane
/// or a cone for a chamfer. Its cross sections are the parameter lines along `around`, circles along which its normal
/// is radial in the plane of the circle, or segments; they follow each other along the other parameter.
#[derive(Clone, Copy)]
struct Canal<'s> {
    surface: &'s Surface,
    /// The parameter that runs around or along a cross section.
    around: ParameterAxis,
}

/// A cross section of a [`Canal`] as a curve.
struct Section {
    /// The circle or the line of the segment.
    curve: Curve,
    /// The parameter of the curve per parameter of the surface along the cross section: 1 but on the chord of a
    /// fitted chamfer, whose parameter runs over the chord and not over its length.
    scale: f64,
    /// The plane of the cross section, where the surface has one: of a circle its plane, of the chord of a fitted
    /// chamfer the plane through its centre and both contact points. None for a line of a plane or a cone.
    plane: Option<Frame>,
}

impl Section {
    /// The least and the greatest height of the cross section over [t0, t1] of its curve above the plane z = 0 of the
    /// frame into which `inverse` maps the world: of a segment the heights of its ends, between which it is linear; of
    /// a circle those of the whole circle, the height of its centre less and more its radius times the slope of its
    /// plane against that plane, which bound every arc of it.
    ///
    /// # Cost
    /// Three maps of a point or a vector, or two evaluations of a line.
    fn heights(&self, inverse: &Transform, (t0, t1): (f64, f64)) -> (f64, f64) {
        match &self.curve {
            Curve::Circle(circle) => {
                let frame = circle.frame();
                let centre = inverse.apply_point(frame.origin()).z;
                let (x, y) = (inverse.apply_vector(frame.x()).z, inverse.apply_vector(frame.y()).z);
                let swing = circle.radius() * sqrt(x * x + y * y);
                (centre - swing, centre + swing)
            }
            curve => {
                let (a, b) = (
                    inverse.apply_point(curve.eval(t0)).z,
                    inverse.apply_point(curve.eval(t1)).z,
                );
                (
                    smaller_exact(a, b, "heights of the ends of a segment, the lower of which bounds it"),
                    larger_exact(a, b, "heights of the ends of a segment, the higher of which bounds it"),
                )
            }
        }
    }
}

impl<'s> Canal<'s> {
    /// The surface as a surface of cross sections, in every way it is one: a blend by its cross sections, a cylinder
    /// by its circles, a torus by the circles of its tube, a cone by its rulings, a plane by the lines of either
    /// parameter. None for every other surface.
    fn views(surface: &'s Surface) -> Vec<Canal<'s>> {
        let around: &[ParameterAxis] = match surface {
            Surface::Blend(_) | Surface::Torus(_) | Surface::Cone(_) => &[ParameterAxis::V],
            Surface::Cylinder(_) => &[ParameterAxis::U],
            Surface::Plane(_) => &ParameterAxis::ALL,
            _ => &[],
        };
        around.iter().map(|&around| Canal { surface, around }).collect()
    }

    /// The range of `uv` around the cross sections.
    fn around(&self, uv: Box2) -> (f64, f64) {
        let axis = self.around.index();
        (uv.min.component(axis), uv.max.component(axis))
    }

    /// The ends of `uv` along the cross sections at which the surface has one: the finite ones, for a blend those
    /// within its data.
    fn ends(&self, uv: Box2) -> Vec<f64> {
        let axis = self.around.other().index();
        let ends = [uv.min.component(axis), uv.max.component(axis)];
        match self.surface {
            Surface::Blend(blend) => {
                let (d0, d1) = blend.data_range();
                ends.into_iter()
                    .filter(|&u| {
                        compare_exact(u, d0, "a place against the data, which holds it or not") != Ordering::Less
                            && compare_exact(u, d1, "a place against the data, which holds it or not")
                                != Ordering::Greater
                    })
                    .collect()
            }
            _ => ends.into_iter().filter(|u| u.is_finite()).collect(),
        }
    }

    /// The cross section at the place `at` along them: of a blend the circle of its fit there or its chord
    /// ([`BlendSurface::circle`]), otherwise the parameter line where it is a circle or a line. None where it is
    /// neither (a circle of a radius within the linear resolution, the conic of a blend).
    fn section(&self, at: f64) -> Option<Section> {
        match self.surface {
            Surface::Blend(blend) => {
                let fitted = blend.circle(at);
                match fitted.profile {
                    SectionProfile::Chord => {
                        let along = fitted.x.normalized()?;
                        Some(Section {
                            curve: Curve::Line(Line::new(fitted.centre, along)),
                            scale: fitted.x.length(),
                            plane: Frame::new(fitted.centre, along.cross(fitted.y), along),
                        })
                    }
                    SectionProfile::Circle => {
                        let circle = fitted.to_circle()?;
                        Some(Section {
                            plane: Some(*circle.frame()),
                            curve: Curve::Circle(circle),
                            scale: 1.0,
                        })
                    }
                    SectionProfile::Conic { .. } => None,
                }
            }
            other => match other.parameter_line(self.around, at)? {
                Curve::Circle(circle) => Some(Section {
                    plane: Some(*circle.frame()),
                    curve: Curve::Circle(circle),
                    scale: 1.0,
                }),
                line @ Curve::Line(_) => Some(Section {
                    curve: line,
                    scale: 1.0,
                    plane: None,
                }),
                _ => None,
            },
        }
    }

    /// The line of the parameter plane along the cross section at `at`, the parameter around it `origin` + `rate` · t
    /// at the parameter t of the line.
    fn line(&self, at: f64, origin: f64, rate: f64) -> PCurve {
        PCurve::Line2(match self.around {
            ParameterAxis::U => Line2::new(Vec2::new(origin, at), Vec2::new(rate, 0.0)),
            ParameterAxis::V => Line2::new(Vec2::new(at, origin), Vec2::new(0.0, rate)),
        })
    }
}

/// A joint of two surfaces of cross sections ([`joints`]): the cross section at which the regions of both end and
/// which both share.
///
/// Invariant: `at` are ends of the two regions along their cross sections, the place on the first and on the second
/// surface; `branch` runs along both cross sections there. Established by [`joints`].
struct Joint {
    /// The piece of the cross section that both regions hold, as a branch with the tolerance of the joint as its
    /// deviation, its curve that of the first surface.
    branch: Raw,
    /// The places of the cross section on the first and on the second surface.
    at: [f64; 2],
    /// The map from the world into the frame of the plane of the cross section, the plane z = 0 there.
    inverse: Transform,
    /// The least and the greatest height over that plane of the piece of the cross section of the first and of the
    /// second surface that the joint holds ([`Section::heights`]): how far each reaches beyond either side of it.
    heights: [(f64, f64); 2],
}

/// The joints of the surfaces of cross sections `first` (the surface a) and `second` (the surface b): per end of the
/// region of the first and end of the region of the second whose cross sections are one curve within the tolerance of
/// the joint ([`joint_tolerance`]: the one the caller knows it with, otherwise the linear resolution;
/// [`GeometricAlgorithmsCurve::parameter_map`]), the arc of the circle or the piece of the segment that both ranges
/// hold, as a branch with that tolerance as its deviation, its curve that of `first`. Two circles touch along it,
/// because the normal of each surface is radial in the plane of its cross section; along a segment the surfaces touch
/// where their normals are parallel at its middle by the rule for directions, and cut across each other along it
/// otherwise. An end of a region lies at one joint: two pieces that close a chain have two, one at each end of both.
/// Empty where no end of either region is such a joint.
///
/// # Cost
/// Per pair of ends, the cross sections of both and a map of their parameters.
fn joints(
    first: Canal<'_>,
    second: Canal<'_>,
    region: &SearchRegion,
    known: &[IntersectionBranch],
    tol: f64,
) -> Vec<Joint> {
    let (va, vb) = (first.around(region.uv_a), second.around(region.uv_b));
    let mut found: Vec<Joint> = Vec::new();
    for ua in first.ends(region.uv_a) {
        let Some(on_first) = first.section(ua) else {
            continue;
        };
        for ub in second.ends(region.uv_b) {
            let taken = found.iter().any(|joint| {
                compare_exact(joint.at[1], ub, "ends of a range as given, the same one or not") == Ordering::Equal
            });
            if taken {
                continue;
            }
            let Some(on_second) = second.section(ub) else {
                continue;
            };
            // A circle and a segment are no one curve: asked before the map of their parameters, which projects.
            if !matches!(
                (&on_first.curve, &on_second.curve),
                (Curve::Circle(_), Curve::Circle(_)) | (Curve::Line(_), Curve::Line(_))
            ) {
                continue;
            }
            // The ranges around the cross sections in the parameters of their curves.
            let (ta, tb) = (
                (va.0 * on_first.scale, va.1 * on_first.scale),
                (vb.0 * on_second.scale, vb.1 * on_second.scale),
            );
            let (within, measured_again) = joint_tolerance((first, ua), (second, ub), known);
            let Some((alpha, beta)) =
                on_first
                    .curve
                    .parameter_map(ta.0, ta.1, &on_second.curve, tb.0, tb.1, measured_again)
            else {
                continue;
            };
            let Some((t0, t1)) = common_arc(ta, tb, alpha, beta, on_first.curve.period()) else {
                continue;
            };
            let pcurves = [
                first.line(ua, 0.0, 1.0 / on_first.scale),
                second.line(ub, -beta / (alpha * on_second.scale), 1.0 / (alpha * on_second.scale)),
            ];
            let contact = match (&on_first.curve, &on_second.curve) {
                (Curve::Circle(_), Curve::Circle(_)) => Contact::Tangential,
                _ => {
                    let middle = (t0 + t1) / 2.0;
                    let (at_a, at_b) = (pcurves[0].eval(middle), pcurves[1].eval(middle));
                    let (na, nb) = (
                        first.surface.normal(at_a.x, at_a.y),
                        second.surface.normal(at_b.x, at_b.y),
                    );
                    if na.is_parallel_within(nb, region.space.diagonal(), tol) {
                        Contact::Tangential
                    } else {
                        Contact::Transversal
                    }
                }
            };
            let Some(plane) = on_first.plane.or(on_second.plane) else {
                continue;
            };
            let [pcurve_a, pcurve_b] = pcurves;
            let branch = Raw {
                deviation: within,
                ..Raw::exact(on_first.curve.clone(), pcurve_a, pcurve_b, (t0, t1), false, contact)
            };
            let inverse = plane.to_world().inverse();
            // The piece of the cross section of the second that the joint holds, in the parameter of its own curve.
            let (s0, s1) = ((t0 - beta) / alpha, (t1 - beta) / alpha);
            let on_its_own = (
                smaller_exact(s0, s1, "the mapped ends of a range, the lower"),
                larger_exact(s0, s1, "the mapped ends of a range, the higher"),
            );
            let heights = [
                on_first.heights(&inverse, (t0, t1)),
                on_second.heights(&inverse, on_its_own),
            ];
            found.push(Joint {
                branch,
                at: [ua, ub],
                inverse,
                heights,
            });
            // This end of the first region lies at that joint.
            break;
        }
    }
    found
}

/// Whether the joints `joints` of `first` and `second` ([`joints`], at least one) are all their regions hold, of what
/// the caller asks about in them (`asked`, [`Hints::asked`] of the first and of the second surface; the whole regions
/// where it names no boxes): there the surfaces meet nowhere else within the tolerance.
///
/// At each joint the stretches of both regions next to it lie on opposite sides of the plane of its cross section
/// beyond their slivers ([`near_its_side`]), whose reaches are together at most [`MAX_LOCAL_TOL`]: those two stretches
/// meet in the joint alone. The ends of the stretches cut each region into parts along it; a part of the first and a
/// part of the second that both lie in the stretches of one joint are decided by its plane, and every other pair of
/// parts is parted by boxes ([`apart`]). Every pair of a point of the first and one of the second lies in such a
/// pair of parts.
///
/// Every joint of the pair counts, each with its own stretches and plane: two pieces that close a chain meet at both
/// their ends, and the stretch of a piece next to one joint is then its half there at most ([`near_its_side`]). Every
/// box the proof forms is cut to what the caller asks about ([`asked_in`]): beside the band of a piece of a round its
/// blend may fold and run back onto the other side of the plane of the joint.
///
/// Known limit, slow where it is met: a band along whose rim the fold runs just outside it, the rim at a slant to the
/// cross sections (a round over a hole whose contact curve passes close to the axis of the hole). A box that holds a
/// stretch of that rim holds the surface beside the band at one of its ends, beyond the fold and so beyond the plane
/// of the joint, in proportion to the length of the box, so that no number of boxes within reason lets every one lie
/// on its side. The joint is then not proven alone, and the search decides the pair by halving its way along the
/// touch.
///
/// # Cost
/// Per joint and region that of [`near_its_side`]; per pair of parts no joint decides that of [`apart`], at most nine
/// pairs for two joints.
fn joints_are_all(
    first: Canal<'_>,
    second: Canal<'_>,
    region: &SearchRegion,
    asked: &[Vec<Box2>; 2],
    joints: &[Joint],
    tol: f64,
) -> bool {
    let sides = [(first, region.uv_a), (second, region.uv_b)];
    // Per joint, for each region: where its stretch next to the joint ends inside the region.
    let mut inner: Vec<[f64; 2]> = Vec::with_capacity(joints.len());
    for joint in joints {
        let stretch = |i: usize| {
            let (canal, uv) = sides[i];
            let along = (canal.around.other(), joint.at[i]);
            near_its_side(
                canal.surface,
                (uv, &asked[i]),
                along,
                &joint.inverse,
                Sides {
                    tol,
                    own: joint.heights[i],
                    other: joint.heights[1 - i],
                },
            )
        };
        let (Some((above_a, reach_a, inner_a)), Some((above_b, reach_b, inner_b))) = (stretch(0), stretch(1)) else {
            return false;
        };
        let within_an_edge = compare_exact(
            reach_a + reach_b,
            MAX_LOCAL_TOL,
            "the reaches of the slivers against the bound of the tolerance of an edge: at it it is kept",
        ) != Ordering::Greater;
        if above_a == above_b || !within_an_edge {
            return false;
        }
        inner.push([inner_a, inner_b]);
    }
    let range = |i: usize| {
        let (canal, uv) = sides[i];
        let axis = canal.around.other().index();
        (uv.min.component(axis), uv.max.component(axis))
    };
    let at_start = |i: usize, joint: &Joint| {
        compare_exact(joint.at[i], range(i).0, "an end of a range as given, the start or not") == Ordering::Equal
    };
    // The part of the region `i` over a range along it, none where the range holds nothing.
    let part = |i: usize, (from, to): (f64, f64)| {
        let (canal, uv) = sides[i];
        let axis = canal.around.other().index();
        (compare_exact(
            from,
            to,
            "the ends of a range of a region, which holds a stretch or none",
        ) == Ordering::Less)
            .then(|| {
                (
                    canal,
                    Box2::new(uv.min.with_component(axis, from), uv.max.with_component(axis, to)),
                    asked[i].as_slice(),
                )
            })
    };
    // The parts the ends of its stretches cut the region `i` into, each with the joints whose stretch holds it.
    let parts = |i: usize| -> Vec<((f64, f64), Vec<usize>)> {
        let (lo, hi) = range(i);
        let mut bounds: Vec<f64> = [lo, hi].into_iter().chain(inner.iter().map(|at| at[i])).collect();
        bounds.sort_by(|x, y| compare_exact(*x, *y, "bounds of the stretches of one region, in their order"));
        bounds
            .windows(2)
            .map(|w| (w[0], w[1]))
            .filter(|&(from, to)| {
                compare_exact(from, to, "bounds of the stretches of one region, two or one") == Ordering::Less
            })
            .map(|(from, to)| {
                // A stretch runs from its joint to its end inside the region.
                let holding = (0..joints.len())
                    .filter(|&k| {
                        if at_start(i, &joints[k]) {
                            compare_exact(to, inner[k][i], "a bound of a part against the end of a stretch")
                                != Ordering::Greater
                        } else {
                            compare_exact(from, inner[k][i], "a bound of a part against the end of a stretch")
                                != Ordering::Less
                        }
                    })
                    .collect();
                ((from, to), holding)
            })
            .collect()
    };
    let (of_first, of_second) = (parts(0), parts(1));
    of_first.iter().all(|(one, at_one)| {
        of_second.iter().all(|(other, at_other)| {
            at_one.iter().any(|k| at_other.contains(k))
                || match (part(0, *one), part(1, *other)) {
                    (Some(one), Some(other)) => apart(one, other, tol),
                    // A part that holds nothing meets nothing.
                    _ => true,
                }
        })
    })
}

/// The tolerance of the joint of the cross section at `ua` of `first` (the surface a) with the one at `ub` of
/// `second` (the surface b), how far apart both may lie and be one curve, and the tolerance with which the map of
/// their parameters measures it. The first is the largest tolerance of the tangential branches of `known` that run
/// along both cross sections (each curve in its parameter plane on the line of its cross section at both ends of the
/// branch, within the parameter resolution), the second that and the linear resolution; both the linear resolution
/// without such a branch.
///
/// The tolerance of a joint comes from whoever built it, as the deviation of the branch it knows there, and the
/// relation proves with it; it has no bound of its own within which two cross sections are one curve. The map measures
/// that tolerance once more by the points it pairs, and two measurements of one distance agree up to the linear
/// resolution, not digit by digit.
///
/// # Cost
/// Per known branch four evaluations of a curve in a parameter plane.
fn joint_tolerance(
    (first, ua): (Canal<'_>, f64),
    (second, ub): (Canal<'_>, f64),
    known: &[IntersectionBranch],
) -> (f64, f64) {
    let along = |canal: Canal<'_>, pcurve: &PCurve, k: &IntersectionBranch, at: f64| {
        let axis = canal.around.other().index();
        [k.t0, k.t1]
            .into_iter()
            .all(|t| same_parameter(pcurve.eval(t).component(axis), at))
    };
    let known_with = known
        .iter()
        .filter(|k| {
            k.contact == Contact::Tangential && along(first, &k.pcurve_a, k, ua) && along(second, &k.pcurve_b, k, ub)
        })
        .map(IntersectionBranch::tolerance)
        .reduce(larger_tolerance);
    match known_with {
        Some(within) => (within, within + LINEAR_RESOLUTION),
        None => (LINEAR_RESOLUTION, LINEAR_RESOLUTION),
    }
}

/// The piece in the parameter of the first cross section that both ranges hold, `vb` mapped to the first by
/// v ↦ α·v + β, on a curve with a period shifted by it where that overlaps more; empty where they overlap by no
/// length.
fn common_arc(va: (f64, f64), vb: (f64, f64), alpha: f64, beta: f64, period: Option<f64>) -> Option<(f64, f64)> {
    let (m0, m1) = {
        let (p, q) = (alpha * vb.0 + beta, alpha * vb.1 + beta);
        if compare_exact(p, q, "the mapped ends of a range, ordered") == Ordering::Greater {
            (q, p)
        } else {
            (p, q)
        }
    };
    let start = period.map_or(m0, |period| representative_from(m0, va.0 - (m1 - m0), period));
    let shift = start - m0;
    let t0 = larger_exact(va.0, start, "the starts of two ranges, the later of which bounds both");
    let t1 = smaller_exact(
        va.1,
        m1 + shift,
        "the ends of two ranges, the earlier of which bounds both",
    );
    (compare_exact(t0, t1, "the ends of the common arc") == Ordering::Less).then_some((t0, t1))
}

/// The parts of the box `piece` of the range of a surface that the caller asks about: `piece` cut to each box of
/// `asked` ([`Hints::asked`] of the surface) that holds a part of it with a width along the parameter with the index
/// `axis`, or `piece` itself where the caller named no boxes and asks about the whole range. A box that only touches
/// the piece along a line across that parameter gives none: the line lies in the piece next to it.
///
/// # Cost
/// O(boxes); no allocation.
fn asked_in(asked: &[Box2], piece: Box2, axis: usize) -> impl Iterator<Item = Box2> + '_ {
    let whole = asked.is_empty().then_some(piece);
    let parts = asked
        .iter()
        .map(move |held| held.intersection(&piece))
        .filter(move |part| {
            !part.is_empty()
                && compare_exact(
                    part.min.component(axis),
                    part.max.component(axis),
                    "the bounds of a box cut to another, with a width or none",
                ) == Ordering::Less
        });
    whole.into_iter().chain(parts)
}

/// The box in space of what the caller asks about in the box `piece` of the range of `surface` ([`asked_in`]): the
/// union of the boxes of its parts. None where it asks about nothing there.
///
/// # Cost
/// A box of the surface per part.
fn asked_box(surface: &Surface, asked: &[Box2], piece: Box2, axis: usize) -> Option<Box3> {
    asked_in(asked, piece, axis)
        .map(|part| surface.bounding_box(part))
        .reduce(|all, next| all.union(&next))
}

/// What the side of a region at a joint is asked with ([`on_its_side`]).
#[derive(Clone, Copy, Debug)]
struct Sides {
    /// The tolerance of the intersection.
    tol: f64,
    /// The least and the greatest height over the plane of the joint of the cross section of the region asked
    /// ([`Joint`]).
    own: (f64, f64),
    /// Those of the cross section of the other region.
    other: (f64, f64),
}

/// The stretch of the region `uv` of `surface` (with the boxes of it the caller asks about, [`asked_in`]) next to its
/// end at the cross section `joint` of the parameter `along`
/// that lies on one side of the plane of the joint with a sliver that reaches no further than the largest tolerance
/// of an edge ([`on_its_side`], [`MAX_LOCAL_TOL`]): its side, the reach of its sliver, and where it ends inside the
/// region, the stretch running from the joint to there. The whole region first (it ends at the other end of the
/// region, that very value), then its half next to the joint, and so on [`MAX_NEAR_HALVINGS`] times. None where no
/// such stretch does. A stretch whose sliver reaches further than [`MAX_LOCAL_TOL`] is halved as one that crosses the
/// plane is: a region that comes back to the plane at its other end lies on its side as a whole, but its sliver would
/// be the region itself.
///
/// A stretch suffices: a round runs on beyond the plane of a cross section where its edge has turned by more than
/// a quarter (the round of a rim over more than a half turn, of a loft whose side bends back), far from the joint.
/// What lies there meets the other region or not whatever the plane says; the boxes of [`apart`] decide it.
///
/// # Cost
/// At most [`MAX_NEAR_HALVINGS`] + 1 times that of [`on_its_side`].
fn near_its_side(
    surface: &Surface,
    (uv, asked): (Box2, &[Box2]),
    (along, joint): (ParameterAxis, f64),
    inverse: &Transform,
    sides: Sides,
) -> Option<(bool, f64, f64)> {
    let axis = along.index();
    let (lo, hi) = (uv.min.component(axis), uv.max.component(axis));
    let at_min = compare_exact(joint, lo, "an end of a range as given, the start or not") == Ordering::Equal;
    let over = |(from, to): (f64, f64)| Box2::new(uv.min.with_component(axis, from), uv.max.with_component(axis, to));
    // The end of the stretch inside the region: the other end of the region itself, then halfway to the joint from
    // the end before. Each lies between the ends of the region, so that no range from it is turned round.
    let mut inner = if at_min { hi } else { lo };
    for _ in 0..=MAX_NEAR_HALVINGS {
        let near = if at_min { (lo, inner) } else { (inner, hi) };
        if let Some((above, reach)) = on_its_side(surface, (over(near), asked), (along, joint), inverse, sides)
            && compare_exact(
                reach,
                MAX_LOCAL_TOL,
                "the reach of a sliver against the bound of the tolerance of an edge: at it it is kept",
            ) != Ordering::Greater
        {
            return Some((above, reach, inner));
        }
        inner = joint + (inner - joint) / 2.0;
    }
    None
}

/// True if the part `part` of the region of a surface of cross sections lies farther than `tol` from the part `other`
/// of the region of another, each with the boxes of its surface the caller asks about ([`asked_in`]): cut into
/// [`FAR_PIECES`] pieces along its cross sections, the box of what is asked about in each piece, grown by `tol`, does
/// not meet the box of what is asked about in the other part; or the same with the two exchanged. True where nothing
/// is asked about in one of them.
///
/// # Cost
/// At most 2 · ([`FAR_PIECES`] + 1) boxes per box asked about.
fn apart(part: (Canal<'_>, Box2, &[Box2]), other: (Canal<'_>, Box2, &[Box2]), tol: f64) -> bool {
    type Part<'p> = (Canal<'p>, Box2, &'p [Box2]);
    let clear = |(of, uv, asked): Part<'_>, (against, against_uv, against_asked): Part<'_>| {
        let axis = of.around.other().index();
        let Some(against_box) = asked_box(
            against.surface,
            against_asked,
            against_uv,
            against.around.other().index(),
        ) else {
            return true;
        };
        let bounds: Vec<f64> = part_bounds(uv.min.component(axis), uv.max.component(axis), FAR_PIECES).collect();
        bounds.windows(2).all(|w| {
            let piece = Box2::new(uv.min.with_component(axis, w[0]), uv.max.with_component(axis, w[1]));
            asked_in(asked, piece, axis)
                .all(|held| !of.surface.bounding_box(held).expanded(tol).intersects(&against_box))
        })
    };
    clear(part, other) || clear(other, part)
}

/// Whether what the caller asks about ([`asked_in`]) in the region `uv` of the surface of circles `surface`, which
/// ends at the cross section at the place `joint` of the parameter `along`, lies on one side of the plane z = 0 of the
/// frame that `inverse` maps onto the world frame, whether that side is above it (z > 0), and the reach of its sliver
/// at the joint: of each of [`SIDE_STRIPS`] strips along its cross sections by itself ([`strip_on_its_side`]), across
/// the part of the range the boxes asked about reach over, all on one side, the reach the largest of theirs. Empty
/// where a strip does not lie on its side, the strips lie on different sides, a bound of the derivative is missing, or
/// nothing is asked about in the region. The slack of the region on its side is what its own cross section reaches
/// beyond that side of the plane at the joint ([`Sides`]).
///
/// This suffices for [`joints_are_all`]: two points of the surfaces within the tolerance of each other have
/// heights over the plane that differ by at most it, and with each surface on its side up to its slack, a point of
/// one lies within the tolerance and the slack of the other of the plane, so in its sliver: within its reach of the
/// circle.
///
/// # Cost
/// The surface placed in the frame of the plane; [`SIDE_STRIPS`] times that of [`strip_on_its_side`].
fn on_its_side(
    surface: &Surface,
    (uv, asked): (Box2, &[Box2]),
    (along, joint): (ParameterAxis, f64),
    inverse: &Transform,
    sides: Sides,
) -> Option<(bool, f64)> {
    let local = surface.transformed(inverse);
    let around = along.other().index();
    // Across the cross sections, the strips reach over what is asked about in the region, not over its whole range.
    let across = asked_in(asked, uv, along.index()).reduce(|all, next| all.union(&next))?;
    let bounds: Vec<f64> =
        part_bounds(across.min.component(around), across.max.component(around), SIDE_STRIPS).collect();
    let mut found: Option<(bool, f64)> = None;
    for w in bounds.windows(2) {
        let strip = Box2::new(uv.min.with_component(around, w[0]), uv.max.with_component(around, w[1]));
        // A strip the caller asks nothing about holds nothing: no side, no sliver.
        let Some((above, reach)) = strip_on_its_side(&local, (strip, asked), (along, joint), sides)? else {
            continue;
        };
        found = match found {
            None => Some((above, reach)),
            Some((side, _)) if side != above => return None,
            Some((side, widest)) => Some((
                side,
                larger_exact(
                    widest,
                    reach,
                    "reaches of the slivers of strips, the largest of which bounds all",
                ),
            )),
        };
    }
    found
}

/// [`on_its_side`] of one strip of a region, `local` the surface placed in the frame of the plane; the inner value
/// empty where the caller asks about nothing in the strip. Of every piece what is asked about counts ([`asked_box`]),
/// and a piece without any is beyond the slab. Halving the stretch
/// towards the joint, every piece lies on the side of the first, or beyond the plane by no more than the cross section
/// of the region itself reaches beyond it at the joint and the linear resolution (its slack). The pieces farther from
/// the plane than the tolerance and the slack of the other region are beyond the slab in which the other surface can
/// come within the tolerance, and the stretch from the first piece that is not to the joint is the sliver, whose
/// points lie within its length times the bound of the derivative along the cross sections at the joint. Where every
/// piece is beyond the slab, down to the joint after [`MAX_SIDE_HALVINGS`] halvings (the cross section of the strip
/// stands off the plane on its side, as on the half of two tilted cross circles where they gape), the strip has no
/// sliver and its reach is 0. Empty where a piece lies beyond its slack on the other side, or the bound is missing or
/// infinite.
///
/// # Cost
/// Per halving a box of the surface over what is asked about in a piece, and a bound of the derivative over the
/// sliver; per box asked about one of each.
fn strip_on_its_side(
    local: &Surface,
    (uv, asked): (Box2, &[Box2]),
    (along, joint): (ParameterAxis, f64),
    Sides { tol, own, other }: Sides,
) -> Option<Option<(bool, f64)>> {
    let axis = along.index();
    let at_min = compare_exact(
        joint,
        uv.min.component(axis),
        "an end of a range as given, the start or not",
    ) == Ordering::Equal;
    let piece = |near: f64, far: f64| {
        let (lo, hi) = if at_min {
            (joint + near, joint + far)
        } else {
            (joint - far, joint - near)
        };
        Box2::new(uv.min.with_component(axis, lo), uv.max.with_component(axis, hi))
    };
    // The height over the plane on the side of the region, its least over a box: −min z or min z.
    let least = |b: Box3, above: bool| if above { b.min.z } else { -b.max.z };
    let boxed = |piece: Box2| asked_box(local, asked, piece, axis);
    let mut stretch = uv.max.component(axis) - uv.min.component(axis);
    // The side by the half away from the joint, or by the whole strip where the caller asks about nothing there.
    let Some(first) = boxed(piece(stretch / 2.0, stretch)).or_else(|| boxed(uv)) else {
        return Some(None);
    };
    let above = compare_exact(
        first.center().z,
        0.0,
        "the middle of a box against the plane, far from it",
    ) != Ordering::Less;
    // How far the cross section of a region reaches beyond its side of the plane, and the linear resolution for how
    // its surface follows it.
    let beyond = |(lowest, highest): (f64, f64), above: bool| {
        let reaches = if above { -lowest } else { highest };
        larger_exact(
            reaches,
            0.0,
            "a height beyond a side of the plane, none where it lies on the side",
        ) + LINEAR_RESOLUTION
    };
    let (slack, slab) = (beyond(own, above), tol + beyond(other, !above));
    for _ in 0..MAX_SIDE_HALVINGS {
        let half = stretch / 2.0;
        if let Some(far) = boxed(piece(half, stretch)) {
            let depth = least(far, above);
            if compare_exact(depth, -slack, "a box rounded outward against its side of the plane") == Ordering::Less {
                return None;
            }
            if compare_exact(depth, slab, "a box rounded outward against the slab it must clear") != Ordering::Greater {
                break;
            }
        }
        stretch = half;
    }
    let sliver = piece(0.0, stretch);
    let Some(near) = boxed(sliver) else {
        // Nothing asked about next to the joint in this strip.
        return Some(Some((above, 0.0)));
    };
    let depth = least(near, above);
    if compare_exact(depth, -slack, "a box rounded outward against its side of the plane") == Ordering::Less {
        return None;
    }
    if compare_exact(depth, slab, "a box rounded outward against the slab it must clear") == Ordering::Greater {
        // No piece lies in the slab, down to the joint: the cross section of the strip itself stands off the plane
        // on its side by more than the other surface can come near. The strip has no sliver.
        return Some(Some((above, 0.0)));
    }
    let mut speed: f64 = 0.0;
    for held in asked_in(asked, sliver, axis) {
        let bound = local.derivative_bounds(held)?.component(axis);
        if !bound.is_finite() {
            return None;
        }
        speed = larger_exact(
            speed,
            bound,
            "bounds of the derivative over the parts of a sliver, the largest of which bounds all",
        );
    }
    Some(Some((above, stretch * speed)))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};
    use std::sync::Arc;

    use pm_geometry::{
        BlendSection, BlendStart, BlendSupport, BlendSurface, Circle, Curve, CurveEval, Cylinder, Frame, Law, Line,
        NormalSide, PCurve, PCurveEval, Plane, Surface, SurfaceEval, Torus,
    };
    use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Transform, Vec2, Vec3};

    use super::{Related, pieces_in};
    use crate::surface_test_support::{box_blend, box_top, frame, plane, rim_blend};
    use crate::surface_traced::traced;
    use crate::{BranchEnds, Contact, GeometricAlgorithmsBlendSurface, GeometricAlgorithmsCurve, Hints};
    use crate::{IntersectionBranch, SearchRegion};

    /// The tolerance of the tests: two surfaces of faces at the linear resolution.
    const TOL: f64 = 2.0 * LINEAR_RESOLUTION;

    /// The relations of two surfaces for a caller that knows the branches `known` and asks about the whole regions.
    fn related(a: &Surface, b: &Surface, region: &SearchRegion, known: &[IntersectionBranch], tol: f64) -> Related {
        let hints = Hints {
            known: known.to_vec(),
            ..Hints::default()
        };
        super::related(a, b, region, &hints, tol)
    }

    /// The region of the band of the round of [`box_blend`] over x in [1, 9], with half its width beyond each contact
    /// curve, against the plane z = 10 over a square about it.
    fn box_region() -> SearchRegion {
        SearchRegion {
            uv_a: Box2::new(Vec2::new(1.0, -1.2), Vec2::new(9.0, 1.2)),
            uv_b: Box2::new(Vec2::new(-5.0, -5.0), Vec2::new(15.0, 15.0)),
            space: Box3::new(Vec3::new(-6.0, -6.0, 4.0), Vec3::new(16.0, 16.0, 16.0)),
        }
    }

    /// The branches of the relation of `a` and `b` against those of the search with them as known branches, the
    /// general case: the search keeps them and finds nothing else (no other branch, point `Touching` or undecided
    /// region), and every point of a branch of the relation lies within the tolerance on both surfaces.
    fn same_as_the_search(a: &Surface, b: &Surface, region: &SearchRegion, branches: &[crate::surface_surface::Raw]) {
        let undecided = searched(a, b, region, branches);
        assert!(undecided.is_empty(), "the search decides everything: {undecided:?}");
    }

    /// [`same_as_the_search`] but for the undecided regions of the search, which it returns: the search finds no other
    /// branch and no point `Touching`.
    fn searched(
        a: &Surface,
        b: &Surface,
        region: &SearchRegion,
        branches: &[crate::surface_surface::Raw],
    ) -> Vec<crate::UncertainRegion> {
        let mut through = Vec::new();
        let known: Vec<IntersectionBranch> = branches
            .iter()
            .map(|r| {
                through.extend([r.curve.eval(r.t0), r.curve.eval(r.t1)]);
                IntersectionBranch {
                    curve: r.curve.clone(),
                    pcurve_a: r.pcurve_a.clone(),
                    pcurve_b: r.pcurve_b.clone(),
                    t0: r.t0,
                    t1: r.t1,
                    ends: BranchEnds::Open(through.len() - 2, through.len() - 1),
                    contact: r.contact,
                    deviation: r.deviation,
                }
            })
            .collect();
        let hints = Hints {
            through,
            known,
            touching: Vec::new(),
            ..Hints::default()
        };
        let general = traced(a, b, region, &hints, TOL).expect("the search with the known branches");
        assert!(
            general.points.iter().all(|p| p.kind != crate::PointKind::Touching),
            "the search finds no isolated touch: {general:?}"
        );
        // What the search traces lies on the branches of the relation (the touch along a rim it finds once more).
        for g in &general.branches {
            for k in 0..=8 {
                let p = g.curve.eval(g.t0 + (g.t1 - g.t0) * f64::from(k) / 8.0);
                let on = branches
                    .iter()
                    .any(|r| r.curve.project(p, r.t0, r.t1).1 <= TOL + r.deviation);
                assert!(on, "{p:?} of the search lies on no branch of the relation");
            }
        }
        for r in branches {
            for k in 0..=8 {
                let t = r.t0 + (r.t1 - r.t0) * f64::from(k) / 8.0;
                let p = r.curve.eval(t);
                let (ua, ub) = (r.pcurve_a.eval(t), r.pcurve_b.eval(t));
                assert!(a.eval(ua.x, ua.y).dist(p) <= TOL && b.eval(ub.x, ub.y).dist(p) <= TOL);
            }
        }
        general.uncertain
    }

    #[test]
    fn a_round_touches_its_plane_support_along_its_contact_curve_alone() {
        let (round, top) = (box_blend(), box_top());
        let region = box_region();
        let r = related(&round, &top, &region, &[], TOL);
        assert!(r.complete, "the rule proves the touch all the region holds");
        assert_eq!(r.branches.len(), 1);
        let branch = &r.branches[0];
        assert_eq!(branch.contact, Contact::Tangential);
        // The contact curve on the top is the line y = 2 over the range of the region.
        assert!((branch.t0 - 1.0).abs() < 1e-12 && (branch.t1 - 9.0).abs() < 1e-12);
        for t in [1.0, 5.0, 9.0] {
            let p = branch.curve.eval(t);
            assert!(p.dist(Vec3::new(t, 2.0, 10.0)) < 1e-5, "{p:?}");
        }
        same_as_the_search(&round, &top, &region, &r.branches);
        // Either way round.
        let swapped = related(&top, &round, &region.swapped(), &[], TOL);
        assert!(swapped.complete && swapped.branches.len() == 1);
        let s = &swapped.branches[0];
        assert!((s.pcurve_a.eval(5.0) - branch.pcurve_b.eval(5.0)).length() < 1e-12);
    }

    #[test]
    fn a_scaled_round_touches_the_image_of_its_plane_support_along_its_contact_curve_alone() {
        for s in [0.1, 2.5] {
            let t = Transform::from_scale(s);
            let image = |surface: &Surface| surface.similar(&t).expect("an image under a similarity");
            let (round, top) = (image(&box_blend()), image(&box_top()));
            // The parameters of the round stay, those of the plane are lengths.
            let base = box_region();
            let region = SearchRegion {
                uv_a: base.uv_a,
                uv_b: Box2::new(base.uv_b.min * s, base.uv_b.max * s),
                space: base.space.transformed(&t),
            };
            let r = related(&round, &top, &region, &[], TOL);
            assert!(r.complete && r.branches.len() == 1, "{s}: {r:?}");
            let branch = &r.branches[0];
            assert_eq!(branch.contact, Contact::Tangential);
            for u in [1.0, 5.0, 9.0] {
                let p = branch.curve.eval(u);
                assert!(p.dist(Vec3::new(u, 2.0, 10.0) * s) < 1e-5, "{p:?}");
            }
            same_as_the_search(&round, &top, &region, &r.branches);
        }
    }

    #[test]
    fn a_round_whose_region_lies_a_turn_on_touches_its_plane_support_along_its_contact_curve_alone() {
        // The region of a face of the round may name its places a turn on in v: the same band, the same relation.
        let (round, top) = (box_blend(), box_top());
        let base = related(&round, &top, &box_region(), &[], TOL);
        for turns in [-1.0, 1.0] {
            let shift = Vec2::new(0.0, turns * TAU);
            let region = SearchRegion {
                uv_a: Box2::new(box_region().uv_a.min + shift, box_region().uv_a.max + shift),
                ..box_region()
            };
            let r = related(&round, &top, &region, &[], TOL);
            assert!(r.complete && r.branches.len() == 1, "{turns}: {r:?}");
            let (branch, at) = (&r.branches[0], &base.branches[0]);
            assert!((branch.pcurve_a.eval(5.0) - (at.pcurve_a.eval(5.0) + shift)).length() < 1e-12);
            assert!((branch.pcurve_b.eval(5.0) - at.pcurve_b.eval(5.0)).length() < 1e-12);
            same_as_the_search(&round, &top, &region, &r.branches);
        }
    }

    #[test]
    fn a_round_touches_a_twin_of_its_plane_support_as_the_plane_itself() {
        // The plane z = 10 from another origin, its normal reversed: the same set of points under another value.
        let twin = Surface::Plane(Plane::new(
            Frame::new(Vec3::new(3.0, -1.0, 10.0), -Vec3::Z, Vec3::Y).expect("a frame"),
        ));
        let (round, region) = (box_blend(), box_region());
        let r = related(&round, &twin, &region, &[], TOL);
        assert!(r.complete && r.branches.len() == 1);
        same_as_the_search(&round, &twin, &region, &r.branches);
    }

    #[test]
    fn a_round_meets_a_plane_its_contact_curve_does_not_lie_on_as_the_search_finds_it() {
        // The plane z = 10 + 3 τ is another set of points: no relation.
        let (round, region) = (box_blend(), box_region());
        let lifted = plane(Vec3::new(0.0, 0.0, 10.0 + 3.0 * TOL), Vec3::Z);
        let r = related(&round, &lifted, &region, &[], TOL);
        assert!(r.branches.is_empty() && !r.complete);
    }

    #[test]
    fn a_region_beyond_the_data_of_the_round_is_left_to_the_search_with_the_contact_curve() {
        // The round of the box has data over its window only; a region past its far end holds more of the surface than
        // the relation explains.
        let (round, top) = (box_blend(), box_top());
        let Surface::Blend(b) = &round else { panic!("a blend") };
        let (_, end) = b.data_range();
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(end - 2.0, -1.2), Vec2::new(end + 2.0, 1.2)),
            ..box_region()
        };
        let r = related(&round, &top, &region, &[], TOL);
        assert!(!r.complete, "the region reaches beyond the contact curve");
    }

    #[test]
    fn a_round_on_a_cylinder_is_left_to_the_search_with_its_contact_curve() {
        // The rule gives up on a support curved along the contact curve (the boxes of the cells are those of the spans
        // of the fit); the search with the contact curve as a known branch decides, as the general case.
        let round = rim_blend();
        let mantle = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.6, -1.2), Vec2::new(1.9, 1.2)),
            uv_b: Box2::new(Vec2::new(0.0, -10.0), Vec2::new(TAU, 10.0)),
            space: Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0)),
        };
        let r = related(&round, &mantle, &region, &[], TOL);
        assert!(!r.complete && r.branches.len() == 1);
        same_as_the_search(&round, &mantle, &region, &r.branches);
    }

    /// The round of [`rim_blend`] against its mantle over the region of the test above, its relation, and the piece of
    /// its contact curve over [`MIDDLE`] as a branch the caller knows, with both ends as its points `through`: an edge
    /// of a face on the mantle lying on the round over part of the region, as the questions of edges give it.
    fn round_on_its_mantle_with_a_known_piece() -> (Surface, Surface, SearchRegion, Related, Hints) {
        let round = rim_blend();
        let mantle = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.6, -1.2), Vec2::new(1.9, 1.2)),
            uv_b: Box2::new(Vec2::new(0.0, -10.0), Vec2::new(TAU, 10.0)),
            space: Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0)),
        };
        let r = related(&round, &mantle, &region, &[], TOL);
        let contact = &r.branches[0];
        let (t0, t1) = MIDDLE;
        let known = IntersectionBranch {
            curve: contact.curve.clone(),
            pcurve_a: contact.pcurve_a.clone(),
            pcurve_b: contact.pcurve_b.clone(),
            t0,
            t1,
            ends: BranchEnds::Open(0, 1),
            contact: Contact::Tangential,
            deviation: contact.deviation,
        };
        let hints = Hints {
            through: vec![contact.curve.eval(t0), contact.curve.eval(t1)],
            known: vec![known],
            ..Hints::default()
        };
        (round, mantle, region, r, hints)
    }

    /// The range of the contact curve of [`round_on_its_mantle_with_a_known_piece`] that the caller knows: inside the
    /// range of the region of the round, [0.6, 1.9], away from both of its ends.
    const MIDDLE: (f64, f64) = (0.9, 1.5);

    #[test]
    fn a_branch_of_the_relation_adds_to_the_hints_only_its_pieces_beyond_a_known_branch() {
        let (round, mantle, _, r, hints) = round_on_its_mantle_with_a_known_piece();
        let contact = &r.branches[0];
        assert!(contact.t0 < MIDDLE.0 && MIDDLE.1 < contact.t1, "{contact:?}");
        let out = r.as_hints((&round, &mantle), &hints, TOL);
        // The known branch stays first; the relation adds the two pieces of its contact curve on both sides of it.
        assert_eq!(out.known.len(), 3);
        assert_eq!(out.known[0].t0, MIDDLE.0);
        let (before, after) = (&out.known[1], &out.known[2]);
        assert!(
            (before.t0 - contact.t0).abs() < 1e-12 && (before.t1 - MIDDLE.0).abs() < 1e-6,
            "{before:?}"
        );
        assert!(
            (after.t0 - MIDDLE.1).abs() < 1e-6 && (after.t1 - contact.t1).abs() < 1e-12,
            "{after:?}"
        );
        // Each continues the known branch at its point; their far ends are points of their own.
        let (BranchEnds::Open(s0, e0), BranchEnds::Open(s1, e1)) = (before.ends, after.ends) else {
            panic!("open pieces: {before:?}, {after:?}");
        };
        assert_eq!((e0, s1), (0, 1));
        assert_eq!((s0, e1), (2, 3));
        assert_eq!(out.through.len(), 4);
        // A known branch that covers the whole contact curve leaves nothing to add: the caller knew it.
        let whole = Hints {
            through: vec![contact.curve.eval(contact.t0), contact.curve.eval(contact.t1)],
            known: vec![IntersectionBranch {
                t0: contact.t0,
                t1: contact.t1,
                ..hints.known[0].clone()
            }],
            ..Hints::default()
        };
        let unchanged = r.as_hints((&round, &mantle), &whole, TOL);
        assert_eq!(unchanged.known.len(), 1);
        assert_eq!(unchanged.through.len(), 2);
    }

    #[test]
    fn an_intersection_with_a_known_piece_of_a_contact_curve_has_the_rest_of_it_once_beside_it() {
        // The general case of the pieces the relation adds: the intersection of the surfaces with the known piece holds
        // it first, then the contact curve beside it over the rest of the region, no branch along the known piece a
        // second time.
        let (round, mantle, region, r, hints) = round_on_its_mantle_with_a_known_piece();
        let contact = &r.branches[0];
        let x = crate::surface_surface::intersect(&round, &mantle, &region, &hints, TOL).expect("the intersection");
        assert!(x.uncertain.is_empty(), "{:?}", x.uncertain);
        assert_eq!(x.branches[0].t0, MIDDLE.0);
        assert_eq!(x.branches[0].t1, MIDDLE.1);
        let mut covered = vec![(MIDDLE.0, MIDDLE.1)];
        for b in &x.branches[1..] {
            for k in 0..=8 {
                let p = b.curve.eval(b.t0 + (b.t1 - b.t0) * f64::from(k) / 8.0);
                let (t, distance) = contact.curve.project(p, contact.t0, contact.t1);
                assert!(distance <= TOL + contact.deviation, "{p:?} lies on the contact curve");
                assert!(
                    !(MIDDLE.0 + 1e-3 < t && t < MIDDLE.1 - 1e-3),
                    "{p:?} lies on the known piece again"
                );
            }
            covered.push((b.t0, b.t1));
        }
        // Together they hold the contact curve over the whole region.
        covered.sort_by(|x, y| x.0.total_cmp(&y.0));
        assert!((covered[0].0 - contact.t0).abs() < 1e-6 && (covered[covered.len() - 1].1 - contact.t1).abs() < 1e-6);
        for w in covered.windows(2) {
            assert!((w[0].1 - w[1].0).abs() < 1e-6, "{covered:?}");
        }
    }

    /// The round of radius 1 along the rim of a cylinder of radius 5 about z under its top z = 3 from u = 0 over a
    /// quarter, and the round of the edge of the plane x = 5 that continues the mantle at u = 0 along −y, over [0, 5]:
    /// both cross sections at u = 0 are the circle of radius 1 about (4, 0, 2) in the plane y = 0.
    fn joint_pair() -> (Surface, Surface) {
        tilted_joint_pair(0.0)
    }

    /// [`joint_pair`] with the wall of the straight round turned about the line x = 5, y = 0 by `tilt`: tangent to
    /// the mantle there only within that angle, as two supports are that a tolerance joins. The cross section of the
    /// straight round at u = 0 is then tilted by `tilt` against that of the rim round, and their circles of radius 1
    /// lie up to twice `tilt` apart, where they reach two radii from that line.
    fn tilted_joint_pair(tilt: f64) -> (Surface, Surface) {
        joint_pair_of(1.0, tilt)
    }

    /// [`tilted_joint_pair`] with rounds of the radius `radius`, below the radius 5 of the cylinder: the round of the
    /// rim is the tube of that radius about the circle of radius 5 − `radius`, and its band reaches from the mantle
    /// to that circle, near the axis where the radius comes near 5.
    fn joint_pair_of(radius: f64, tilt: f64) -> (Surface, Surface) {
        let round = |left: &Surface, right: &Surface, edge: Curve, (t0, t1): (f64, f64)| {
            let seed = edge.eval(t0);
            let at = |s: &Surface| s.uv_of(seed, Vec2::ZERO).expect("an analytic support");
            let b = <BlendSurface as GeometricAlgorithmsBlendSurface>::new(
                BlendSupport::Surface(left.clone(), NormalSide::Negative),
                BlendSupport::Surface(right.clone(), NormalSide::Negative),
                Arc::new(BlendSection::circular(Law::Constant(radius))),
                edge,
                t0,
                t1,
                BlendStart::Edge([at(left), at(right)]),
            )
            .expect("a cross section everywhere");
            Surface::Blend(Arc::new(b.extended(t0 - 3.0, t1 + 3.0)))
        };
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
        let rim = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 3.0), Vec3::Z), 5.0));
        let (sin, cos) = (pm_numerics::sin(tilt), pm_numerics::cos(tilt));
        let wall = plane(Vec3::new(5.0, 0.0, 0.0), Vec3::new(cos, sin, 0.0));
        let edge = Curve::Line(Line::new(Vec3::new(5.0, 0.0, 3.0), Vec3::new(sin, -cos, 0.0)));
        (
            round(&top, &wall, edge, (0.0, 5.0)),
            round(&mantle, &top, rim, (0.0, FRAC_PI_2)),
        )
    }

    /// A tangential branch along the cross sections at u = 0 of both rounds of a joint pair with the deviation
    /// `deviation`, as the creator of a joint knows it: only where its curves in the parameter planes run and what
    /// it deviates by count for the tolerance of the joint.
    fn known_joint(at: [f64; 2], contact: Contact, deviation: f64) -> IntersectionBranch {
        let line = |u: f64| PCurve::Line2(pm_geometry::Line2::new(Vec2::new(u, 0.0), Vec2::new(0.0, 1.0)));
        IntersectionBranch {
            curve: Curve::Circle(Circle::new(frame(Vec3::new(4.0, 0.0, 2.0), Vec3::Y), 1.0)),
            pcurve_a: line(at[0]),
            pcurve_b: line(at[1]),
            t0: -1.0,
            t1: 1.0,
            ends: BranchEnds::Closed,
            contact,
            deviation,
        }
    }

    /// The region of the bands of [`joint_pair`] over u in `straight` and `rim`.
    fn joint_region(straight: (f64, f64), rim: (f64, f64)) -> SearchRegion {
        SearchRegion {
            uv_a: Box2::new(Vec2::new(straight.0, -1.6), Vec2::new(straight.1, 1.6)),
            uv_b: Box2::new(Vec2::new(rim.0, -1.6), Vec2::new(rim.1, 1.6)),
            space: Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0)),
        }
    }

    #[test]
    fn two_rounds_touch_along_the_circle_they_share_at_their_joint_alone() {
        let (straight, rim) = joint_pair();
        let region = joint_region((0.0, 5.0), (0.0, FRAC_PI_2));
        let r = related(&straight, &rim, &region, &[], TOL);
        assert!(r.complete, "each band lies on its side of the plane y = 0");
        assert_eq!(r.branches.len(), 1);
        let branch = &r.branches[0];
        let Curve::Circle(c) = &branch.curve else {
            panic!("the cross circle")
        };
        assert!(c.frame().origin().dist(Vec3::new(4.0, 0.0, 2.0)) < 1e-5 && (c.radius() - 1.0).abs() < 1e-5);
        // The arc of both bands, each band's range of v about its middle.
        assert!(branch.t1 - branch.t0 > 3.0);
        same_as_the_search(&straight, &rim, &region, &r.branches);
    }

    /// The tilt of the joint of the tests: three linear resolutions as an angle, so that the cross circles lie up to
    /// six of them apart, two curves within the linear resolution.
    const TILT: f64 = 3.0 * LINEAR_RESOLUTION;

    /// The tolerance a creator knows that joint with: eight linear resolutions, which hold the circles.
    const JOINT_TOLERANCE: f64 = 8.0 * LINEAR_RESOLUTION;

    #[test]
    fn two_rounds_whose_cross_circles_are_tilted_are_joined_within_the_tolerance_their_creator_knows() {
        let (straight, rim) = tilted_joint_pair(TILT);
        let region = joint_region((0.0, 5.0), (0.0, FRAC_PI_2));
        // Within the linear resolution the circles are two: no joint, as for any two surfaces.
        assert!(related(&straight, &rim, &region, &[], TOL).branches.is_empty());
        // A branch the caller knows along both cross sections with a tolerance that holds them: the joint, with that
        // tolerance, and all the region holds.
        let known = [known_joint([0.0, 0.0], Contact::Tangential, JOINT_TOLERANCE)];
        let r = related(&straight, &rim, &region, &known, TOL);
        assert!(r.complete, "each band lies on its side of the plane of the joint");
        assert_eq!(r.branches.len(), 1);
        let branch = &r.branches[0];
        assert_eq!(branch.contact, Contact::Tangential);
        assert_eq!(branch.deviation, JOINT_TOLERANCE);
        assert!(branch.t1 - branch.t0 > 3.0);
        for k in 0..=8 {
            let t = branch.t0 + (branch.t1 - branch.t0) * f64::from(k) / 8.0;
            let (p, on_a, on_b) = (branch.curve.eval(t), branch.pcurve_a.eval(t), branch.pcurve_b.eval(t));
            assert!(
                straight.eval(on_a.x, on_a.y).dist(p) <= LINEAR_RESOLUTION,
                "on the first at {t}"
            );
            let off = rim.eval(on_b.x, on_b.y).dist(p);
            assert!(off <= JOINT_TOLERANCE, "on the second at {t}: {off}");
        }
        // Known with exactly how far the circles lie apart, twice the tilt at the radius 1: the joint all the same.
        // The map of the parameters measures that distance a second time and agrees with it up to the resolution,
        // and the second round is allowed beyond its side of the plane by what its circle reaches beyond it.
        let gap = 2.0 * pm_numerics::sin(TILT);
        let exact = [known_joint([0.0, 0.0], Contact::Tangential, gap)];
        let r = related(&straight, &rim, &region, &exact, TOL);
        assert!(r.complete);
        assert_eq!(r.branches.len(), 1);
        assert_eq!(r.branches[0].deviation, gap);
        // The tolerance is that of the joint alone: a branch that does not hold the circles, one along other cross
        // sections, and one along which the surfaces cut across leave the pair as without it.
        for other in [
            known_joint([0.0, 0.0], Contact::Tangential, LINEAR_RESOLUTION),
            known_joint([1.0, 0.0], Contact::Tangential, JOINT_TOLERANCE),
            known_joint([0.0, 1.0], Contact::Tangential, JOINT_TOLERANCE),
            known_joint([0.0, 0.0], Contact::Transversal, JOINT_TOLERANCE),
        ] {
            assert!(related(&straight, &rim, &region, &[other], TOL).branches.is_empty());
        }
    }

    #[test]
    fn a_strip_whose_cross_section_stands_off_the_plane_of_a_joint_has_no_sliver() {
        // The tilted joint pair: where the circles reach farthest from the line they turn about, that of the rim
        // round stands off the plane of the cross section of the straight round on its own side, by more than the
        // straight round can come near. Those strips of its band hold no point in the slab and have no sliver, the
        // others one as ever; tilted the other way the circle dips beyond the plane there and every strip has one.
        // Either way the joint is all the regions hold.
        let gap = 2.0 * pm_numerics::sin(TILT);
        let known = [known_joint([0.0, 0.0], Contact::Tangential, gap)];
        let region = joint_region((0.0, 5.0), (0.0, FRAC_PI_2));
        let along = (pm_geometry::ParameterAxis::U, 0.0);
        let mut without_a_sliver = [0, 0];
        for (way, tilt) in [TILT, -TILT].into_iter().enumerate() {
            let (straight, rim) = tilted_joint_pair(tilt);
            let r = related(&straight, &rim, &region, &known, TOL);
            assert!(r.complete, "tilted by {tilt}");
            assert_eq!(r.branches.len(), 1);
            // The plane of the cross section of the straight round at its start, across its edge.
            let across = Vec3::new(pm_numerics::sin(tilt), -pm_numerics::cos(tilt), 0.0);
            let inverse = frame(Vec3::new(5.0, 0.0, 3.0), across).to_world().inverse();
            let circle = super::Section {
                curve: Curve::Circle(Circle::new(frame(Vec3::new(4.0, 0.0, 2.0), Vec3::Y), 1.0)),
                scale: 1.0,
                plane: None,
            };
            let own = circle.heights(&inverse, (0.0, TAU));
            let sides = super::Sides {
                tol: TOL,
                own,
                other: (0.0, 0.0),
            };
            let local = rim.transformed(&inverse);
            let bounds: Vec<f64> = pm_numerics::part_bounds(-1.6, 1.6, super::SIDE_STRIPS).collect();
            for w in bounds.windows(2) {
                let strip = Box2::new(Vec2::new(0.0, w[0]), Vec2::new(FRAC_PI_2, w[1]));
                let (above, reach) = super::strip_on_its_side(&local, (strip, &[]), along, sides)
                    .expect("the strip lies on its side within what its circle reaches beyond it")
                    .expect("asked about as a whole");
                // The general case, by samples: the least height of the strip on its side of the plane.
                let mut least = f64::MAX;
                for i in 0..=64 {
                    for j in 0..=8 {
                        let (u, v) = (
                            FRAC_PI_2 * f64::from(i * i) / 4096.0,
                            w[0] + (w[1] - w[0]) * f64::from(j) / 8.0,
                        );
                        let z = local.eval(u, v).z;
                        least = least.min(if above { z } else { -z });
                    }
                }
                // The slab the straight round can come into: the tolerance, and the resolution its surface follows
                // its circle within.
                let slab = TOL + LINEAR_RESOLUTION;
                if reach == 0.0 {
                    without_a_sliver[way] += 1;
                    assert!(
                        least > slab,
                        "a strip without a sliver that comes to {least} of the plane"
                    );
                } else {
                    assert!(least <= slab, "a sliver of a strip that stays {least} off the plane");
                    assert!(reach < 10.0 * TOL, "{reach}");
                }
            }
        }
        assert!(
            without_a_sliver[0] >= 1,
            "tilted one way the circle stands off the plane"
        );
        assert_eq!(without_a_sliver[1], 0, "tilted the other way it dips beyond the plane");
    }

    #[test]
    fn the_heights_of_a_cross_section_over_a_plane_bound_those_of_its_points() {
        // A circle tilted against the plane z = 1 and lifted off it, and a segment across it: the heights the cross
        // section gives hold those of its points (the general case, by samples), a circle's near the extremes of its
        // whole turn, a segment's at its ends.
        let over = frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Z).to_world().inverse();
        let tilted = Frame::new(Vec3::new(0.3, -0.2, 1.05), Vec3::new(0.1, 0.2, 1.0), Vec3::X).expect("not parallel");
        let circle = super::Section {
            curve: Curve::Circle(Circle::new(tilted, 2.0)),
            scale: 1.0,
            plane: Some(tilted),
        };
        let (lowest, highest) = circle.heights(&over, (0.3, 1.1));
        let sampled: Vec<f64> = (0..=720)
            .map(|k| circle.curve.eval(TAU * f64::from(k) / 720.0).z - 1.0)
            .collect();
        let (least, most) = sampled
            .iter()
            .fold((f64::MAX, f64::MIN), |(lo, hi), &z| (lo.min(z), hi.max(z)));
        assert!(lowest <= least && least - lowest < 1e-4, "{lowest} against {least}");
        assert!(highest >= most && highest - most < 1e-4, "{highest} against {most}");
        let segment = super::Section {
            curve: Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.5), Vec3::new(0.6, 0.0, 0.8))),
            scale: 1.0,
            plane: None,
        };
        let (lowest, highest) = segment.heights(&over, (-1.0, 2.0));
        assert!(
            (lowest - (-1.3)).abs() < 1e-12 && (highest - 1.1).abs() < 1e-12,
            "{lowest}, {highest}"
        );
        // The other way round along the segment: the same heights within the accuracy of a measurement.
        let (low, high) = segment.heights(&over, (2.0, -1.0));
        assert!(
            pm_geometry::test_support::same_value(low, lowest) && pm_geometry::test_support::same_value(high, highest),
            "{low}, {high} against {lowest}, {highest}"
        );
    }

    #[test]
    fn a_joint_known_within_the_linear_resolution_is_the_joint_the_relation_finds_alone() {
        // The special case: the circles of both rounds are one, and a branch the caller knows there with the linear
        // resolution changes nothing of what the relation gives without it.
        let (straight, rim) = joint_pair();
        let region = joint_region((0.0, 5.0), (0.0, FRAC_PI_2));
        let alone = related(&straight, &rim, &region, &[], TOL);
        let known = [known_joint([0.0, 0.0], Contact::Tangential, LINEAR_RESOLUTION)];
        let with = related(&straight, &rim, &region, &known, TOL);
        assert_eq!(with.complete, alone.complete);
        assert_eq!(with.branches.len(), 1);
        let (a, b) = (&alone.branches[0], &with.branches[0]);
        assert_eq!((a.t0, a.t1, a.deviation), (b.t0, b.t1, b.deviation));
        assert_eq!(a.curve, b.curve);
        // With a larger tolerance the same joint carries it.
        let wide = [known_joint([0.0, 0.0], Contact::Tangential, JOINT_TOLERANCE)];
        let wider = related(&straight, &rim, &region, &wide, TOL);
        assert!(wider.complete);
        assert_eq!(wider.branches[0].deviation, JOINT_TOLERANCE);
    }

    #[test]
    fn two_rounds_on_one_side_of_the_circle_they_share_are_left_to_the_search_with_it() {
        // The round of the edge of the plane x = 5 along +y from the joint lies on the side of the rim round: both
        // tubes of radius 1 run on beyond the circle there, and cross near it where they part. The circle is a known
        // branch for the search, not all the region holds.
        let (_, rim) = joint_pair();
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let wall = plane(Vec3::new(5.0, 0.0, 0.0), Vec3::X);
        let edge = Curve::Line(Line::new(Vec3::new(5.0, 0.0, 3.0), Vec3::Y));
        let seed = |s: &Surface| s.uv_of(Vec3::new(5.0, 0.0, 3.0), Vec2::ZERO).expect("a plane");
        let along = <BlendSurface as GeometricAlgorithmsBlendSurface>::new(
            BlendSupport::Surface(wall.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            Arc::new(BlendSection::circular(Law::Constant(1.0))),
            edge,
            0.0,
            5.0,
            BlendStart::Edge([seed(&wall), seed(&top)]),
        )
        .expect("a cross section everywhere");
        let along = Surface::Blend(Arc::new(along.extended(-3.0, 8.0)));
        let region = joint_region((0.0, 5.0), (0.0, FRAC_PI_2));
        let r = related(&along, &rim, &region, &[], TOL);
        assert_eq!(r.branches.len(), 1, "the circle both share");
        assert!(!r.complete, "both bands lie on one side of the circle");
    }

    #[test]
    fn two_rounds_whose_regions_pass_their_joint_share_no_circle_at_their_ends() {
        let (straight, rim) = joint_pair();
        // The straight band reaches a tenth beyond the joint: its end there is another cross section.
        let region = joint_region((-0.1, 5.0), (0.0, FRAC_PI_2));
        let r = related(&straight, &rim, &region, &[], TOL);
        assert!(r.branches.is_empty() && !r.complete);
    }

    /// A round as the analytic surface it is, with the range around its cross sections that holds its band.
    type AnalyticRound = (Surface, (f64, f64));

    /// The straight round of [`joint_pair`] as the cylinder it is, of radius 1 about the line through (4, 0, 2) along
    /// −y, and the round of the rim as the torus it is, of radii 4 and 1 about (0, 0, 2); with the range around the
    /// cross sections of each that holds its band, 1.6 to either side of its middle.
    fn joint_pair_as_cylinder_and_torus() -> (AnalyticRound, AnalyticRound) {
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::new(4.0, 0.0, 2.0), -Vec3::Y), 1.0));
        let torus = Surface::Torus(Torus::new(frame(Vec3::new(0.0, 0.0, 2.0), Vec3::Z), 4.0, 1.0));
        // The middle of both bands at the joint: halfway between the top and the wall.
        let middle = Vec3::new(4.0, 0.0, 2.0) + (Vec3::X + Vec3::Z) * std::f64::consts::FRAC_1_SQRT_2;
        let around = |s: &Surface, axis: usize| {
            let at = s
                .uv_of(middle, Vec2::ZERO)
                .expect("an analytic surface")
                .component(axis);
            (at - 1.6, at + 1.6)
        };
        let (u, v) = (around(&cylinder, 0), around(&torus, 1));
        ((cylinder, u), (torus, v))
    }

    /// The circle of radius 1 about (4, 0, 2) that the rounds of [`joint_pair`] share.
    fn is_the_shared_circle(branch: &crate::surface_surface::Raw) {
        let Curve::Circle(c) = &branch.curve else {
            panic!("the cross circle")
        };
        assert!(c.frame().origin().dist(Vec3::new(4.0, 0.0, 2.0)) < 1e-5 && (c.radius() - 1.0).abs() < 1e-5);
        assert_eq!(branch.contact, Contact::Tangential);
        assert!(branch.t1 - branch.t0 > 3.0, "the arc of both bands");
    }

    /// A round of a straight edge is a cylinder, and one of a circular edge between a plane and a cylinder a torus:
    /// each touches the fitted round next to it in the chain along the circle they share at the joint, as two fitted
    /// rounds do, and that circle is all their regions hold. In both orders of the surfaces, and as the search
    /// finds it with the circle as a known branch.
    #[test]
    fn a_round_that_is_a_cylinder_or_a_torus_touches_the_round_next_to_it_along_the_circle_they_share_alone() {
        let (straight, rim) = joint_pair();
        let ((cylinder, u), (torus, v)) = joint_pair_as_cylinder_and_torus();
        let space = Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0));
        // The cylinder over its 5 along −y from the joint against the fitted round of the rim.
        let on_cylinder = Box2::new(Vec2::new(u.0, 0.0), Vec2::new(u.1, 5.0));
        let on_rim = Box2::new(Vec2::new(0.0, -1.6), Vec2::new(FRAC_PI_2, 1.6));
        // The fitted straight round against the torus over its quarter from the joint.
        let on_straight = Box2::new(Vec2::new(0.0, -1.6), Vec2::new(5.0, 1.6));
        let on_torus = Box2::new(Vec2::new(0.0, v.0), Vec2::new(FRAC_PI_2, v.1));
        for (a, b, uv_a, uv_b) in [
            (&cylinder, &rim, on_cylinder, on_rim),
            (&rim, &cylinder, on_rim, on_cylinder),
            (&straight, &torus, on_straight, on_torus),
            (&torus, &straight, on_torus, on_straight),
        ] {
            let region = SearchRegion { uv_a, uv_b, space };
            let r = related(a, b, &region, &[], TOL);
            assert!(r.complete, "{a} against {b}: each lies on its side of the plane y = 0");
            assert_eq!(r.branches.len(), 1, "{a} against {b}");
            is_the_shared_circle(&r.branches[0]);
            // The search with the circle as a known branch, the general case, finds nothing else. With the cylinder
            // first it does not decide the sliver of the round at the joint, the reason the relation answers there:
            // what it leaves undecided lies in the plane of the circle.
            let undecided = searched(a, b, &region, &r.branches);
            for u in &undecided {
                assert!(
                    matches!(a, Surface::Cylinder(_)) && u.space.min.y.abs() < 1e-3 && u.space.max.y.abs() < 1e-3,
                    "{a} against {b}: undecided away from the joint, {u:?}"
                );
            }
        }
        // The same circle as between the two fitted rounds, the general case of the joint.
        let fitted = related(&straight, &rim, &joint_region((0.0, 5.0), (0.0, FRAC_PI_2)), &[], TOL);
        is_the_shared_circle(&fitted.branches[0]);
    }

    /// The fitted round of the rim of [`joint_pair`] over its half turn from u = 0 to π and the torus that this round
    /// is over the other half, from π to 2π: two pieces that close a chain, as the round about the foot of a boss cut
    /// in two. They are joined at both their ends, at the circles of radius 1 about (4, 0, 2) and about (−4, 0, 2),
    /// both in the plane y = 0, and meet nowhere else: each joint has the half of each piece next to it on its side of
    /// its plane, and the halves at different joints lie across the ring from each other.
    #[test]
    fn two_rounds_that_close_a_chain_touch_along_the_circles_at_both_their_joints_alone() {
        let (_, rim) = joint_pair();
        let (_, (torus, v)) = joint_pair_as_cylinder_and_torus();
        let space = Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0));
        let on_rim = |u: (f64, f64)| Box2::new(Vec2::new(u.0, -1.6), Vec2::new(u.1, 1.6));
        let on_torus = |u: (f64, f64)| Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1));
        let (half_rim, half_torus) = (on_rim((0.0, PI)), on_torus((PI, TAU)));
        for (a, b, uv_a, uv_b) in [
            (&rim, &torus, half_rim, half_torus),
            (&torus, &rim, half_torus, half_rim),
        ] {
            let region = SearchRegion { uv_a, uv_b, space };
            let r = related(a, b, &region, &[], TOL);
            assert!(r.complete, "{a} against {b}: the two joints are all the halves share");
            assert_eq!(r.branches.len(), 2, "{a} against {b}");
            let mut centres = Vec::new();
            for branch in &r.branches {
                let Curve::Circle(c) = &branch.curve else {
                    panic!("a cross circle")
                };
                assert!((c.radius() - 1.0).abs() < 1e-5);
                assert_eq!(branch.contact, Contact::Tangential);
                assert!(branch.t1 - branch.t0 > 3.0, "the arc of both bands");
                centres.push(c.frame().origin());
                // The branch lies on both pieces.
                for k in 0..=8 {
                    let t = branch.t0 + (branch.t1 - branch.t0) * f64::from(k) / 8.0;
                    let (p, on_a, on_b) = (branch.curve.eval(t), branch.pcurve_a.eval(t), branch.pcurve_b.eval(t));
                    assert!(
                        a.eval(on_a.x, on_a.y).dist(p) <= LINEAR_RESOLUTION,
                        "{a} against {b} at {t}"
                    );
                    assert!(
                        b.eval(on_b.x, on_b.y).dist(p) <= LINEAR_RESOLUTION,
                        "{a} against {b} at {t}"
                    );
                }
            }
            for at in [Vec3::new(4.0, 0.0, 2.0), Vec3::new(-4.0, 0.0, 2.0)] {
                assert_eq!(
                    centres.iter().filter(|c| c.dist(at) < 1e-5).count(),
                    1,
                    "one joint at {at:?}"
                );
            }
        }
        // The same chain cut unevenly, the fitted round over less than a half turn: it lies on its side of the planes
        // of both joints as a whole and is the stretch at each, and the torus over the rest is halved by its
        // stretches. Each half of the torus lies at one joint with the round, whose plane decides them; no box could
        // part them, since they meet there.
        let uneven = SearchRegion {
            uv_a: on_rim((0.0, 2.0)),
            uv_b: on_torus((2.0, TAU)),
            space,
        };
        for (a, b, region) in [(&rim, &torus, uneven), (&torus, &rim, uneven.swapped())] {
            let r = related(a, b, &region, &[], TOL);
            assert!(r.complete, "{a} against {b}, cut unevenly");
            assert_eq!(r.branches.len(), 2, "{a} against {b}, cut unevenly");
        }
        // The special case: with the torus over a quarter from one joint the pieces have that joint alone, as two
        // pieces of an open chain, and it is the one of the closed chain there.
        let open = SearchRegion {
            uv_a: half_rim,
            uv_b: on_torus((PI, PI + FRAC_PI_2)),
            space,
        };
        let r = related(&rim, &torus, &open, &[], TOL);
        assert!(r.complete);
        assert_eq!(r.branches.len(), 1);
        let Curve::Circle(c) = &r.branches[0].curve else {
            panic!("a cross circle")
        };
        assert!(c.frame().origin().dist(Vec3::new(-4.0, 0.0, 2.0)) < 1e-5);
        // The same with the rim round from u = 0.3 on: the whole of it is the stretch at its joint, up to an end
        // that no difference of the ends of its range gives back (π − (π − 0.3) is not 0.3), and nothing lies beyond.
        let from_within = SearchRegion {
            uv_a: on_rim((0.3, PI)),
            uv_b: on_torus((PI, PI + FRAC_PI_2)),
            space,
        };
        let r = related(&rim, &torus, &from_within, &[], TOL);
        assert!(r.complete);
        assert_eq!(r.branches.len(), 1);
        // A torus that runs on over the rim round past one of the joints lies on it there: the joint at its other
        // end is known, and the rest is left to the search.
        let over = SearchRegion {
            uv_a: half_rim,
            uv_b: on_torus((PI - 0.5, TAU)),
            space,
        };
        let r = related(&rim, &torus, &over, &[], TOL);
        assert!(!r.complete);
        assert_eq!(r.branches.len(), 1);
        is_the_shared_circle(&r.branches[0]);
    }

    /// The radius of the rounds of the test below: a fiftieth of the radius 5 of the cylinder below it, so that the
    /// band of the round of the rim reaches to a tenth from the axis, where its cross sections part fifty times slower
    /// than at the mantle.
    const NEAR_THE_FOLD: f64 = 4.9;

    #[test]
    fn the_sliver_of_a_round_whose_band_reaches_near_its_fold_is_measured_strip_by_strip() {
        // The rounds of the joint pair with a radius just below that of the cylinder: at the top face the round of
        // the rim comes near the axis, and there its cross sections hardly part. Over the whole band the sliver is as
        // long as there and the bound of the derivative as large as at the mantle: a reach beyond what an edge may
        // deviate. Strip by strip each sliver is measured with the rate of its own points, and the circle is all the
        // regions hold, as the search finds beside the slivers.
        use std::f64::consts::FRAC_PI_4;
        let (straight, rim) = joint_pair_of(NEAR_THE_FOLD, 0.0);
        let centre = Vec3::new(5.0 - NEAR_THE_FOLD, 0.0, 3.0 - NEAR_THE_FOLD);
        let plane_of_the_joint = frame(centre, Vec3::Y).to_world().inverse();
        let band = Box2::new(Vec2::new(0.0, -FRAC_PI_4), Vec2::new(FRAC_PI_2, FRAC_PI_4));
        let along = (pm_geometry::ParameterAxis::U, 0.0);
        let sides = super::Sides {
            tol: TOL,
            own: (0.0, 0.0),
            other: (0.0, 0.0),
        };
        let (above, at_once) =
            super::strip_on_its_side(&rim.transformed(&plane_of_the_joint), (band, &[]), along, sides)
                .expect("the band lies on its side of the plane")
                .expect("asked about as a whole");
        let (side, by_strips) =
            super::on_its_side(&rim, (band, &[]), along, &plane_of_the_joint, sides).expect("so does every strip");
        assert_eq!(above, side);
        assert!(at_once > pm_numerics::MAX_LOCAL_TOL, "{at_once}");
        assert!(by_strips <= pm_numerics::MAX_LOCAL_TOL / 2.0, "{by_strips}");
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -FRAC_PI_4), Vec2::new(5.0, FRAC_PI_4)),
            uv_b: band,
            space: Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0)),
        };
        let r = related(&straight, &rim, &region, &[], TOL);
        assert!(r.complete);
        assert_eq!(r.branches.len(), 1);
        for u in searched(&straight, &rim, &region, &r.branches) {
            assert!(
                u.space.min.y.abs() < 1e-3 && u.space.max.y.abs() < 1e-3,
                "undecided away from the joint, {u:?}"
            );
        }
        // The special case: far from its fold the rates across the band are close, and both ways give the reach of
        // one sliver within a fifth.
        let (_, slim) = joint_pair();
        let plane_of_the_joint = frame(Vec3::new(4.0, 0.0, 2.0), Vec3::Y).to_world().inverse();
        let (_, at_once) = super::strip_on_its_side(&slim.transformed(&plane_of_the_joint), (band, &[]), along, sides)
            .expect("the band lies on its side of the plane")
            .expect("asked about as a whole");
        let (_, by_strips) =
            super::on_its_side(&slim, (band, &[]), along, &plane_of_the_joint, sides).expect("so does every strip");
        assert!(
            by_strips <= at_once && at_once <= 1.2 * by_strips,
            "{by_strips} against {at_once}"
        );
    }

    /// The radius of the rounds of the test below: a five-hundredth of the radius 5 of the cylinder below it. The band
    /// of the round of the rim then reaches to a hundredth from the axis, and the sliver of its strip there reaches
    /// further than an edge may deviate, strip by strip too.
    const AT_THE_FOLD: f64 = 4.99;

    /// How much of the band of the round of the rim next to the axis the test below leaves out at the joint, in
    /// radians of its cross section: there the band comes no nearer to the axis than a tenth.
    const BESIDE_THE_BAND: f64 = 0.2;

    #[test]
    fn a_joint_is_all_of_what_the_caller_asks_about_where_the_box_of_a_band_holds_more() {
        // The band of a round swings across its blend, and its box holds at a joint what lies beside the band there:
        // here the strip of the round of the rim next to the axis, where the cross sections hardly part. Over the box
        // the joint is not proven alone. The caller asks about the band in two boxes along the round, the one at the
        // joint without that strip, and over them the joint is all the regions hold.
        use std::f64::consts::{FRAC_PI_4, FRAC_PI_8};
        let (straight, rim) = joint_pair_of(AT_THE_FOLD, 0.0);
        let space = Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0));
        let uv_a = Box2::new(Vec2::new(0.0, -FRAC_PI_4), Vec2::new(5.0, FRAC_PI_4));
        let uv_b = Box2::new(Vec2::new(0.0, -FRAC_PI_4), Vec2::new(FRAC_PI_2, FRAC_PI_4));
        let region = SearchRegion { uv_a, uv_b, space };
        let with = |asked: [Vec<Box2>; 2]| {
            let hints = Hints {
                asked,
                ..Hints::default()
            };
            super::related(&straight, &rim, &region, &hints, TOL)
        };
        let over_the_box = with([Vec::new(), Vec::new()]);
        assert_eq!(over_the_box.branches.len(), 1);
        assert!(!over_the_box.complete, "the strip next to the axis reaches too far");
        // The rim of the band of the rim round next to the axis: where its cross section at the joint has the
        // smaller x.
        let towards_axis = if rim.eval(0.0, FRAC_PI_4).x < rim.eval(0.0, -FRAC_PI_4).x {
            1.0
        } else {
            -1.0
        };
        let (lo, hi) = if towards_axis > 0.0 {
            (-FRAC_PI_4, FRAC_PI_4 - BESIDE_THE_BAND)
        } else {
            (-FRAC_PI_4 + BESIDE_THE_BAND, FRAC_PI_4)
        };
        let at_the_joint = Box2::new(Vec2::new(0.0, lo), Vec2::new(FRAC_PI_8, hi));
        let beyond = Box2::new(Vec2::new(FRAC_PI_8, -FRAC_PI_4), Vec2::new(FRAC_PI_2, FRAC_PI_4));
        let r = with([Vec::new(), vec![at_the_joint, beyond]]);
        assert!(r.complete, "over the band the joint is alone");
        assert_eq!(r.branches.len(), 1);
        // The same asked the other way round.
        let swapped = Hints {
            asked: [vec![at_the_joint, beyond], Vec::new()],
            ..Hints::default()
        };
        let other_way = super::related(&rim, &straight, &region.swapped(), &swapped, TOL);
        assert!(other_way.complete);
        assert_eq!(other_way.branches.len(), 1);
        // The general case, the search over each box asked about by itself: at the joint the circle and nothing
        // else, beyond it nothing at all.
        let near = SearchRegion {
            uv_a,
            uv_b: at_the_joint,
            space,
        };
        let at_joint = related(&straight, &rim, &near, &[], TOL);
        assert!(at_joint.complete);
        same_as_the_search(&straight, &rim, &near, &at_joint.branches);
        let far = SearchRegion {
            uv_a,
            uv_b: beyond,
            space,
        };
        assert!(related(&straight, &rim, &far, &[], TOL).branches.is_empty());
        same_as_the_search(&straight, &rim, &far, &[]);
        // The special case: the whole ranges as the boxes asked about are the ranges without any.
        let whole = with([vec![uv_a], vec![uv_b]]);
        assert_eq!(whole.complete, over_the_box.complete);
        assert_eq!(whole.branches.len(), over_the_box.branches.len());
        let (slim_a, slim_b) = joint_pair();
        let slim = SearchRegion { uv_a, uv_b, space };
        let plain = related(&slim_a, &slim_b, &slim, &[], TOL);
        let asked = Hints {
            asked: [vec![uv_a], vec![uv_b]],
            ..Hints::default()
        };
        let as_asked = super::related(&slim_a, &slim_b, &slim, &asked, TOL);
        assert!(plain.complete && as_asked.complete);
        assert_eq!(plain.branches.len(), as_asked.branches.len());
    }

    #[test]
    fn what_is_asked_about_in_a_piece_is_the_piece_cut_to_the_boxes_that_reach_into_it() {
        let piece = Box2::new(Vec2::new(1.0, 0.0), Vec2::new(2.0, 4.0));
        let parts = |asked: &[Box2]| super::asked_in(asked, piece, 0).collect::<Vec<_>>();
        // No boxes: the caller asks about the whole range, so about the whole piece.
        assert_eq!(parts(&[]), vec![piece]);
        // A box across the piece, one beyond its range on a side, one that reaches into it from outside the range.
        let across = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(3.0, 2.0));
        let inside = Box2::new(Vec2::new(1.25, 2.5), Vec2::new(1.75, 3.0));
        let from_outside = Box2::new(Vec2::new(1.5, 3.5), Vec2::new(5.0, 9.0));
        assert_eq!(
            parts(&[across, inside, from_outside]),
            vec![
                Box2::new(Vec2::new(1.0, 1.0), Vec2::new(2.0, 2.0)),
                inside,
                Box2::new(Vec2::new(1.5, 3.5), Vec2::new(2.0, 4.0)),
            ]
        );
        // Beside the piece, and touching it along a line across the parameter: nothing of the piece.
        let beside = Box2::new(Vec2::new(2.5, 0.0), Vec2::new(3.0, 4.0));
        let touching = Box2::new(Vec2::new(2.0, 0.0), Vec2::new(3.0, 4.0));
        let above = Box2::new(Vec2::new(1.0, 5.0), Vec2::new(2.0, 6.0));
        assert!(parts(&[beside, touching, above]).is_empty());
        // Touching along the other parameter it holds the line: a part without a width across.
        let along = Box2::new(Vec2::new(1.0, 4.0), Vec2::new(2.0, 6.0));
        assert_eq!(
            parts(&[along]),
            vec![Box2::new(Vec2::new(1.0, 4.0), Vec2::new(2.0, 4.0))]
        );
        // What is asked about in a piece none of the boxes reaches into has no box in space.
        let (_, rim) = joint_pair();
        assert!(super::asked_box(&rim, &[beside], piece, 0).is_none());
        assert!(super::asked_box(&rim, &[], piece, 0).is_some());
    }

    /// The round of the rim of [`joint_pair`] over more than a half turn: from u = π on it lies on the other side of
    /// the plane y = 0 of the joint again, across the cylinder from it. The whole region does not lie on its side, its
    /// stretch next to the joint does, and what lies beyond is parted from the straight round by boxes: the circle
    /// is still all the regions hold, as the search finds it.
    #[test]
    fn a_round_that_runs_on_past_the_plane_of_its_joint_far_from_it_touches_along_the_circle_alone() {
        let (straight, rim) = joint_pair();
        let region = joint_region((0.0, 5.0), (0.0, 3.5));
        let plane_of_the_joint = frame(Vec3::new(4.0, 0.0, 2.0), Vec3::Y).to_world().inverse();
        let whole = super::on_its_side(
            &rim,
            (region.uv_b, &[]),
            (pm_geometry::ParameterAxis::U, 0.0),
            &plane_of_the_joint,
            super::Sides {
                tol: TOL,
                own: (0.0, 0.0),
                other: (0.0, 0.0),
            },
        );
        assert!(whole.is_none(), "the rim round crosses the plane beyond a half turn");
        let r = related(&straight, &rim, &region, &[], TOL);
        assert!(
            r.complete,
            "the stretch next to the joint lies on its side, the rest far away"
        );
        assert_eq!(r.branches.len(), 1);
        is_the_shared_circle(&r.branches[0]);
        same_as_the_search(&straight, &rim, &region, &r.branches);
        // The boxes part what lies beyond a stretch from the other region only where it is away from it: the rim
        // round across the cylinder is, its first half radian at the joint is not.
        let canal = super::Canal::views(&rim)[0];
        let whole: &[Box2] = &[];
        let other = (super::Canal::views(&straight)[0], region.uv_a, whole);
        let part = |u: (f64, f64)| (canal, Box2::new(Vec2::new(u.0, -1.6), Vec2::new(u.1, 1.6)), whole);
        assert!(super::apart(part((2.0, 3.5)), other, TOL));
        assert!(super::apart(other, part((2.0, 3.5)), TOL), "either way round");
        assert!(!super::apart(part((0.0, 0.5)), other, TOL));
    }

    /// [`joint_pair`] with chamfers of the offset 1 in place of the rounds: the chamfer of the straight edge lies in
    /// the plane x + z = 7, that of the rim on the cone about z through the circles of radius 4 at z = 3 and of radius
    /// 5 at z = 2; both cross sections at the joint are the chord from (4, 0, 3) to (5, 0, 2).
    fn chamfer_joint_pair() -> (Surface, Surface) {
        let chamfer = |left: &Surface, right: &Surface, edge: Curve, (t0, t1): (f64, f64)| {
            let seed = edge.eval(t0);
            let at = |s: &Surface| s.uv_of(seed, Vec2::ZERO).expect("an analytic support");
            let b = <BlendSurface as GeometricAlgorithmsBlendSurface>::new(
                BlendSupport::Surface(left.clone(), NormalSide::Negative),
                BlendSupport::Surface(right.clone(), NormalSide::Negative),
                Arc::new(BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0))),
                edge,
                t0,
                t1,
                BlendStart::Edge([at(left), at(right)]),
            )
            .expect("a cross section everywhere");
            Surface::Blend(Arc::new(b.extended(t0 - 3.0, t1 + 3.0)))
        };
        let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
        let mantle = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
        let rim = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 3.0), Vec3::Z), 5.0));
        let wall = plane(Vec3::new(5.0, 0.0, 0.0), Vec3::X);
        let edge = Curve::Line(Line::new(Vec3::new(5.0, 0.0, 3.0), -Vec3::Y));
        (
            chamfer(&top, &wall, edge, (0.0, 5.0)),
            chamfer(&mantle, &top, rim, (0.0, FRAC_PI_2)),
        )
    }

    /// The straight chamfer of [`chamfer_joint_pair`] as the plane it lies in, with u along the chord and v along y,
    /// and the chamfer of the rim as the cone it lies on, its rulings the chords, the rim running against its u.
    fn chamfer_joint_pair_as_plane_and_cone() -> (Surface, Surface) {
        let along = (Vec3::X - Vec3::Z) * std::f64::consts::FRAC_1_SQRT_2;
        let normal = (Vec3::X + Vec3::Z) * std::f64::consts::FRAC_1_SQRT_2;
        let in_plane = Frame::new(Vec3::new(4.5, 0.0, 2.5), normal, along).expect("not parallel");
        let on_cone = Frame::new(Vec3::new(0.0, 0.0, 3.0), -Vec3::Z, Vec3::X).expect("not parallel");
        (
            Surface::Plane(Plane::new(in_plane)),
            Surface::Cone(pm_geometry::Cone::new(on_cone, 4.0, std::f64::consts::FRAC_PI_4)),
        )
    }

    /// The chord from (4, 0, 3) to (5, 0, 2) that the chamfers of [`chamfer_joint_pair`] share, as a branch over more
    /// than its length (the regions hold a margin beyond the contact curves).
    fn is_the_shared_chord(branch: &crate::surface_surface::Raw) {
        assert!(matches!(branch.curve, Curve::Line(_)), "the chord: {:?}", branch.curve);
        let (start, end) = (branch.curve.eval(branch.t0), branch.curve.eval(branch.t1));
        assert!(start.dist(end) > std::f64::consts::SQRT_2, "from {start:?} to {end:?}");
        for p in [start, end] {
            // On the line of the chord: in the plane y = 0 and in the plane x + z = 7.
            assert!(p.y.abs() < 1e-9 && (p.x + p.z - 7.0).abs() < 1e-9, "{p:?}");
        }
    }

    /// Two chamfers that end at one cross section touch along the chord they share, as two rounds do along their
    /// circle, and the chord is all their regions hold: two fitted chamfers, and a fitted one against the plane or
    /// the cone that the chamfer of a straight or a circular edge is, in both orders.
    #[test]
    fn two_chamfers_touch_along_the_chord_they_share_at_their_joint_alone() {
        let (straight, rim) = chamfer_joint_pair();
        let (plane_of_straight, cone_of_rim) = chamfer_joint_pair_as_plane_and_cone();
        let space = Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0));
        // Each band with a fifth of its width beyond both contact curves.
        let on_straight = Box2::new(Vec2::new(0.0, -1.2), Vec2::new(5.0, 1.2));
        let on_rim = Box2::new(Vec2::new(0.0, -1.2), Vec2::new(FRAC_PI_2, 1.2));
        let half = 1.2 * std::f64::consts::FRAC_1_SQRT_2;
        let on_plane = Box2::new(Vec2::new(-half, -5.0), Vec2::new(half, 0.0));
        let on_cone = Box2::new(
            Vec2::new(-FRAC_PI_2, -0.2),
            Vec2::new(0.0, std::f64::consts::SQRT_2 + 0.2),
        );
        for (a, b, uv_a, uv_b) in [
            (&straight, &rim, on_straight, on_rim),
            (&rim, &straight, on_rim, on_straight),
            (&plane_of_straight, &rim, on_plane, on_rim),
            (&rim, &plane_of_straight, on_rim, on_plane),
            (&straight, &cone_of_rim, on_straight, on_cone),
            (&cone_of_rim, &straight, on_cone, on_straight),
        ] {
            let region = SearchRegion { uv_a, uv_b, space };
            let r = related(a, b, &region, &[], TOL);
            assert_eq!(r.branches.len(), 1, "{a} against {b}");
            is_the_shared_chord(&r.branches[0]);
            assert_eq!(r.branches[0].contact, Contact::Tangential, "{a} against {b}");
            assert!(r.complete, "{a} against {b}: each lies on its side of the plane y = 0");
            // The search with the chord as a known branch, the general case, finds nothing else; it does not decide
            // the slivers of the chamfers at the joint, the reason the relation answers there: what it leaves
            // undecided lies in the plane of the cross section.
            for u in searched(a, b, &region, &r.branches) {
                assert!(
                    u.space.min.y.abs() < 1e-3 && u.space.max.y.abs() < 1e-3,
                    "{a} against {b}: undecided away from the joint, {u:?}"
                );
            }
        }
    }

    /// The crease of the joint of the test below: a fiftieth of a radian, far above what the rule for directions takes
    /// for parallel and far below a corner.
    const CREASE: f64 = 0.02;

    /// Two chamfers whose normals differ along the chord they share: the chamfer of the rim of [`chamfer_joint_pair`]
    /// against the plane of the straight chamfer turned about the chord by [`CREASE`], as the chamfer of the next edge
    /// of a chain lies where the tangents of its contact curves differ from those before the joint. They cut across
    /// each other along the chord, which is all their regions hold as for two that touch there, in both orders and as
    /// the search finds it with the chord as a known branch. Without the turn the same chord is a touch (the special
    /// case).
    #[test]
    fn two_chamfers_with_a_crease_along_the_chord_they_share_cut_across_each_other_there_alone() {
        let (_, rim) = chamfer_joint_pair();
        let (flat, _) = chamfer_joint_pair_as_plane_and_cone();
        let along = (Vec3::X - Vec3::Z) * std::f64::consts::FRAC_1_SQRT_2;
        let normal = (Vec3::X + Vec3::Z) * std::f64::consts::FRAC_1_SQRT_2;
        let turned = normal * pm_numerics::cos(CREASE) + along.cross(normal) * pm_numerics::sin(CREASE);
        let creased = Surface::Plane(Plane::new(
            Frame::new(Vec3::new(4.5, 0.0, 2.5), turned, along).expect("not parallel"),
        ));
        let space = Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0));
        let on_rim = Box2::new(Vec2::new(0.0, -1.2), Vec2::new(FRAC_PI_2, 1.2));
        let half = 1.2 * std::f64::consts::FRAC_1_SQRT_2;
        let on_plane = Box2::new(Vec2::new(-half, -5.0), Vec2::new(half, 0.0));
        for (a, b, uv_a, uv_b) in [(&creased, &rim, on_plane, on_rim), (&rim, &creased, on_rim, on_plane)] {
            let region = SearchRegion { uv_a, uv_b, space };
            let r = related(a, b, &region, &[], TOL);
            assert_eq!(r.branches.len(), 1, "{a} against {b}");
            is_the_shared_chord(&r.branches[0]);
            assert_eq!(r.branches[0].contact, Contact::Transversal, "{a} against {b}");
            assert!(r.complete, "{a} against {b}: each lies on its side of the plane y = 0");
            for u in searched(a, b, &region, &r.branches) {
                assert!(
                    u.space.min.y.abs() < 1e-3 && u.space.max.y.abs() < 1e-3,
                    "{a} against {b}: undecided away from the joint, {u:?}"
                );
            }
        }
        let region = SearchRegion {
            uv_a: on_plane,
            uv_b: on_rim,
            space,
        };
        let touch = related(&flat, &rim, &region, &[], TOL);
        let crease = related(&creased, &rim, &region, &[], TOL);
        assert_eq!(touch.branches[0].contact, Contact::Tangential);
        assert_eq!(
            (touch.branches[0].t0, touch.branches[0].t1),
            (crease.branches[0].t0, crease.branches[0].t1)
        );
    }

    /// A plane that ends at the chord of a chamfer and crosses the chamfer there meets it along the chord, a crease
    /// and not a touch; a round against a chamfer has no joint.
    #[test]
    fn a_plane_that_ends_at_the_chord_of_a_chamfer_cuts_across_it_there_and_a_round_beside_a_chamfer_has_no_joint() {
        let (_, rim) = chamfer_joint_pair();
        let (straight_round, _) = joint_pair();
        let space = Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0));
        let on_rim = Box2::new(Vec2::new(0.0, -1.2), Vec2::new(FRAC_PI_2, 1.2));
        // The plane y = 0, with u along the chord: it holds the chord, and its normal is that of no chamfer there.
        let along = (Vec3::X - Vec3::Z) * std::f64::consts::FRAC_1_SQRT_2;
        let across = Surface::Plane(Plane::new(
            Frame::new(Vec3::new(4.5, 0.0, 2.5), Vec3::Y, along).expect("not parallel"),
        ));
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(-0.85, 0.0), Vec2::new(0.85, 2.0)),
            uv_b: on_rim,
            space,
        };
        let r = related(&across, &rim, &region, &[], TOL);
        assert_eq!(r.branches.len(), 1, "{:?}", r.branches);
        assert_eq!(r.branches[0].contact, Contact::Transversal);
        is_the_shared_chord(&r.branches[0]);
        // The plane lies in the plane of the cross section itself, on neither side of it: the chord is known, and
        // whether it is all is left to the search, which finds nothing else (the general case).
        assert!(!r.complete);
        same_as_the_search(&across, &rim, &region, &r.branches);
        // The round of the straight edge ends at the same place as the chamfer of the rim begins: a circle and a chord.
        let region = SearchRegion {
            uv_a: Box2::new(Vec2::new(0.0, -1.6), Vec2::new(5.0, 1.6)),
            uv_b: on_rim,
            space,
        };
        let r = related(&straight_round, &rim, &region, &[], TOL);
        assert!(r.branches.is_empty() && !r.complete, "{:?}", r.branches);
    }

    /// A cylinder that runs on past the joint ends at no cross section the round shares, and two analytic rounds have
    /// no relation here: their closed form answers.
    #[test]
    fn a_cylinder_past_the_joint_and_two_analytic_rounds_have_no_joint() {
        let (_, rim) = joint_pair();
        let ((cylinder, u), (torus, v)) = joint_pair_as_cylinder_and_torus();
        let space = Box3::new(Vec3::new(-8.0, -8.0, -8.0), Vec3::new(8.0, 8.0, 8.0));
        let on_rim = Box2::new(Vec2::new(0.0, -1.6), Vec2::new(FRAC_PI_2, 1.6));
        let past = SearchRegion {
            uv_a: Box2::new(Vec2::new(u.0, -0.1), Vec2::new(u.1, 5.0)),
            uv_b: on_rim,
            space,
        };
        let r = related(&cylinder, &rim, &past, &[], TOL);
        assert!(r.branches.is_empty() && !r.complete);
        let analytic = SearchRegion {
            uv_a: Box2::new(Vec2::new(u.0, 0.0), Vec2::new(u.1, 5.0)),
            uv_b: Box2::new(Vec2::new(0.0, v.0), Vec2::new(FRAC_PI_2, v.1)),
            space,
        };
        let r = related(&cylinder, &torus, &analytic, &[], TOL);
        assert!(r.branches.is_empty() && !r.complete);
    }

    #[test]
    fn the_pieces_of_a_curve_in_two_ranges_end_where_either_leaves_its_range() {
        // A circle of radius 1 about the origin in the plane, and the line along the diagonal through the origin on the
        // other, over [0, 2π]: the circle lies in the square [0, 2]² while cos t ≥ 0 and sin t ≥ 0, a quarter; the line
        // in the square [−1, 1]² up to t = √2, its corner.
        let circle = PCurve::Circle2(pm_geometry::Circle2::new(
            pm_geometry::Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y),
            1.0,
        ));
        let line = PCurve::Line2(pm_geometry::Line2::new(
            Vec2::ZERO,
            Vec2::new(1.0, 1.0).normalized().expect("a direction"),
        ));
        let boxes = [
            Box2::new(Vec2::ZERO, Vec2::new(2.0, 2.0)),
            Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0)),
        ];
        let pieces = pieces_in([&circle, &line], boxes, (0.0, TAU));
        assert_eq!(pieces.len(), 1);
        assert!(
            pieces[0].0.abs() < 1e-11 && (pieces[0].1 - std::f64::consts::SQRT_2).abs() < 1e-11,
            "{pieces:?}"
        );
    }
}
