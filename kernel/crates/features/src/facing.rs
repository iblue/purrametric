//! Which of the curves of a projection face its source: a direction that meets the Faces several times gives a curve
//! on every one of them, e.g. on the near and on the far side of a tube, and the far one lies behind the near one as
//! seen from the source.
//!
//! **Terms.** A place of the image is a point of the image of the source in the plane of the projection. Over a place
//! the source has one point, and a curve of the projection has none, one or, where it folds or runs up a wall,
//! several. The gap of such a point is its height over the point of the source along the direction, positive ahead of
//! it.
//!
//! **Rule.** The curve b lies behind the curve a where all of this holds:
//!
//! 1. every gap of b lies on one side of the source, ahead of it or behind it, beyond the tolerance;
//! 2. no gap of a lies on the other side beyond the tolerance (a source that lies on a Face has the curve there on
//!    either side);
//! 3. the two lie over a common part of the image, longer than their tolerances;
//! 4. at every place of that part the nearest point of a lies nearer to the source than the nearest point of b.
//!
//! The curves of a projection share no point and each is connected, so their order over a common stretch of the image
//! does not change; the places tell it on every stretch, and where two stretches of a closed source say opposite
//! things neither curve lies behind the other. A curve behind another one falls out whole, also where it reaches
//! beyond the other one: whole curves are compared, and no part of a curve is hidden by another one.
//!
//! | The curves over the source | What faces it |
//! |---|---|
//! | one curve | that curve, wherever it lies |
//! | the near and the far side of a body beside the source | the near side |
//! | the source lies on a Face, the other one farther on | the curve on the Face it lies on |
//! | one ahead of the source and one behind it | both |
//! | beside each other along the source, with a hole between them | both |
//! | the source runs through one of them to its other side | that curve and what lies on either side of it |
//! | each behind another one, in a round about a closed source | all of them |
//!
//! **Limits.** The gaps are taken where the curves and the source turn: at the ends of chords within
//! [`CHORD_SHARE`] of the size of each. A source that dips through a Face between two of them by less than that is not
//! seen to run through it.

use std::collections::BTreeMap;

use pm_geometric_algorithms::CurveImage;
use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Curve, CurveEval, unroll};
use pm_numerics::{
    Comparison, Placement, Range, Roots, Vec3, clamp_exact, classify, compare_exact, compare_with_tolerance,
    floored_tolerance, is_sliver, larger_exact, largest_tolerance, parameter_step, same_parameter, smaller_exact,
};
use pm_operations::{BoundaryChain, ProfileContour, ProjectedPiece, Projection};

/// The longest distance of a curve from the chords between the places where its gap is taken, as a share of the size
/// of the curve: a ten-thousandth, less than a designer sees of the course of a curve, and about 160 chords around a
/// full circle whatever its radius.
const CHORD_SHARE: f64 = 1e-4;

/// The source of a projection in space with its image in the plane of the projection.
///
/// Invariant: one segment of `contour` and one of `images` per piece of `source`, in its order; the segment is the
/// image over the range of the piece; `direction` is the unit normal of the plane, and no tangent of the source runs
/// along it. Established by the caller.
pub(crate) struct ProjectedSource<'a> {
    /// The curves in space.
    pub source: &'a BoundaryChain,
    /// Their image as a contour in the plane.
    pub contour: &'a ProfileContour,
    /// Per piece its image with the map of the parameter.
    pub images: &'a [CurveImage],
    /// The direction of the projection.
    pub direction: Vec3,
}

/// A stretch of a piece of a curve of the projection between two neighbouring places where its gap is taken: the
/// parameters of the piece there and those of the image under them, in the order of the piece.
struct Span<'a> {
    piece: &'a ProjectedPiece,
    t: [f64; 2],
    u: [f64; 2],
}

impl Span<'_> {
    /// The parameters of the image it lies over.
    fn over(&self) -> Range {
        let [a, b] = self.u;
        Range::new(
            smaller_exact(a, b, "the ends of one stretch, put in order"),
            larger_exact(a, b, "the ends of one stretch, put in order"),
        )
    }
}

/// On which sides of the source a curve of the projection has a point, beyond the tolerance.
#[derive(Clone, Copy, Default)]
struct Sides {
    ahead: bool,
    behind: bool,
    /// It has a point at the source, within the tolerance.
    at: bool,
}

/// A curve of the projection over the image of the source: its stretches by the segment of the image, those that run
/// along the direction over one place left out, and on which sides of the source it lies.
struct Course<'a> {
    spans: BTreeMap<usize, Vec<Span<'a>>>,
    sides: Sides,
    /// The largest tolerance of its points.
    tol: f64,
}

/// The curves among `projections` that face the source (see the module), in their order.
///
/// # Preconditions
/// The curves are those of one projection of `source` along its direction onto its contour
/// ([`pm_operations::OperationsWorld::projection`]).
///
/// # Returns
/// At least one curve for at least one.
///
/// # Cost
/// O(1) for one curve. For n curves with together s places: a projection onto the image and an evaluation of the source
/// per place, and per pair of curves on one side of the source a root search per place of their common part and
/// O(places²) comparisons of parameters.
pub(crate) fn facing(projections: Vec<Projection>, source: &ProjectedSource<'_>) -> Vec<Projection> {
    if projections.len() <= 1 {
        return projections;
    }
    let places = source.places();
    let courses: Vec<Course<'_>> = projections.iter().map(|p| source.course(p, &places)).collect();
    let is_hidden = |b: usize| {
        courses
            .iter()
            .enumerate()
            .any(|(a, course)| a != b && source.lies_behind(&courses[b], course, &places))
    };
    let hidden: Vec<bool> = (0..courses.len()).map(is_hidden).collect();
    // A round of curves that each lie behind the next one: none of them is in front.
    if hidden.iter().all(|&h| h) {
        return projections;
    }
    projections
        .into_iter()
        .zip(hidden)
        .filter_map(|(projection, hidden)| (!hidden).then_some(projection))
        .collect()
}

/// The parameters along `curve` over [t0, t1] between which it follows its chords within [`CHORD_SHARE`] of its size,
/// ends included, at least one of them inside.
fn chords(curve: &Curve, t0: f64, t1: f64) -> Vec<f64> {
    let size = curve.bounding_box(t0, t1).diagonal();
    let chord = floored_tolerance(size * CHORD_SHARE);
    let mut ts = curve.sample(t0, t1, chord, None);
    if ts.len() == 2 {
        ts.insert(1, (t0 + t1) / 2.0);
    }
    ts
}

impl ProjectedSource<'_> {
    /// Per segment of the image the parameters at which the source turns (see [`chords`]).
    fn places(&self) -> Vec<Vec<f64>> {
        self.source
            .chain
            .pieces()
            .iter()
            .zip(self.images)
            .map(|(piece, image)| {
                let ts = chords(&piece.curve, piece.t0, piece.t1);
                ts.into_iter().map(|t| image.at(t)).collect()
            })
            .collect()
    }

    /// The parameter of the image of `x` on the segment `segment` of the image, between the parameters `over`.
    fn place_of(&self, x: Vec3, segment: usize, over: Range) -> f64 {
        let image = &self.contour.segments[segment];
        let height = (x - image.curve.eval(image.t0)).dot(self.direction);
        let (u, _) = image.curve.project(x - self.direction * height, over.lo(), over.hi());
        u
    }

    /// The most a curve changes its height over a place of the image where it is moved by `tol`, at a point where its
    /// tangent is `tangent`: the length of it whose image covers `tol`. None where the tangent runs along the
    /// direction.
    fn height_within(&self, tol: f64, tangent: Vec3) -> Option<f64> {
        let across = tangent - self.direction * tangent.dot(self.direction);
        parameter_step(tol, across.length()).map(|step| step * tangent.length())
    }

    /// The gap of `x`, a point over the parameter `u` of the segment `segment` of the image, known to `tol`, with the
    /// tolerance it is known to by that of the point and of the source.
    fn gap(&self, x: Vec3, segment: usize, u: f64, tol: f64) -> (f64, f64) {
        let piece = &self.source.chain.pieces()[segment];
        let t = clamp_exact(
            self.images[segment].source(u),
            piece.t0,
            piece.t1,
            "a parameter mapped from the image of this range, past its end by rounding",
        );
        let known = self
            .height_within(tol + self.source.tolerances[segment], piece.curve.derivative(t))
            .expect("no tangent of the source runs along the direction");
        ((x - piece.curve.eval(t)).dot(self.direction), known)
    }

    /// The curve `projection` over the image, `places` as [`ProjectedSource::places`] gives them.
    fn course<'p>(&self, projection: &'p Projection, places: &[Vec<f64>]) -> Course<'p> {
        let tolerances = projection.pieces.iter().flat_map(|p| p.ends.iter().map(|end| end.tol));
        let tol = largest_tolerance(tolerances);
        let mut course = Course {
            spans: BTreeMap::new(),
            sides: Sides::default(),
            tol,
        };
        for piece in &projection.pieces {
            let k = piece.source;
            let segment = &self.contour.segments[k];
            let ts = chords(&piece.curve, piece.t0, piece.t1);
            let whole = Range::new(segment.t0, segment.t1);
            let mut us: Vec<f64> = ts
                .iter()
                .map(|&t| self.place_of(piece.curve.eval(t), k, whole))
                .collect();
            // Over the start of an image that is one closed segment its end lies as well: the one beside the piece.
            if self.contour.ends.is_none() && self.contour.segments.len() == 1 {
                let (last, round) = (us.len() - 1, segment.t1 - segment.t0);
                us[0] = unroll(us[0], us[1], round);
                us[last] = unroll(us[last], us[last - 1], round);
            }
            for i in 0..ts.len() {
                self.note_side(&mut course, piece.curve.eval(ts[i]), k, us[i]);
            }
            for i in 1..ts.len() {
                let span = Span {
                    piece,
                    t: [ts[i - 1], ts[i]],
                    u: [us[i - 1], us[i]],
                };
                let over = span.over();
                if is_sliver(over.lo(), over.hi()) {
                    continue;
                }
                for &u in &places[k] {
                    if let Some(t) = self.parameter_over(&span, k, u) {
                        self.note_side(&mut course, piece.curve.eval(t), k, u);
                    }
                }
                course.spans.entry(k).or_default().push(span);
            }
        }
        course
    }

    /// Notes on which side of the source the point `x` of `course` lies, over the parameter `u` of the segment
    /// `segment`.
    fn note_side(&self, course: &mut Course<'_>, x: Vec3, segment: usize, u: f64) {
        let (gap, tol) = self.gap(x, segment, u, course.tol);
        match classify(gap, tol) {
            Comparison::Greater => course.sides.ahead = true,
            Comparison::Less => course.sides.behind = true,
            Comparison::Within => course.sides.at = true,
        }
    }

    /// The parameter of the piece of `span` over the parameter `u` of the segment `segment` of the image; none where
    /// the stretch does not lie over it.
    fn parameter_over(&self, span: &Span<'_>, segment: usize, u: f64) -> Option<f64> {
        let over = span.over();
        match over.holds(u) {
            Placement::Before | Placement::Beyond => return None,
            Placement::Within => {}
        }
        let ([t0, t1], [u0, u1]) = (span.t, span.u);
        let curve = &span.piece.curve;
        Some(if same_parameter(u, u0) {
            t0
        } else if same_parameter(u, u1) {
            t1
        } else {
            // The mean rate over the stretch, which only proposes the steps of the search.
            let rate = (u1 - u0) / (t1 - t0);
            let off = |t: f64| (self.place_of(curve.eval(t), segment, over) - u, rate);
            Roots::find_in_from(off, (t0, (u0 - u, rate)), (t1, (u1 - u, rate)), 0.0)
                .expect("the place under a regular curve is a number at every parameter")
        })
    }

    /// The distance of the source to the point of `course` nearest to it over the parameter `u` of the segment
    /// `segment`, with the tolerance the height of the curve there is known to (none where it runs along the
    /// direction); none where the curve does not lie over it.
    fn nearest_over(&self, course: &Course<'_>, segment: usize, u: f64) -> Option<(f64, Option<f64>)> {
        let over = |span: &Span<'_>| {
            let t = self.parameter_over(span, segment, u)?;
            let curve = &span.piece.curve;
            let (gap, _) = self.gap(curve.eval(t), segment, u, course.tol);
            Some((gap.abs(), self.height_within(course.tol, curve.derivative(t))))
        };
        course.spans.get(&segment)?.iter().filter_map(over).min_by(|a, b| {
            compare_exact(
                a.0,
                b.0,
                "the points of one curve over one place, of which the nearest counts",
            )
        })
    }

    /// How far the nearest point of `a` over the parameter `u` of the segment `segment` lies from the source against
    /// that of `b`: `Less` where `a` is nearer. None where one of them does not lie over it. The source under both is
    /// the same, so only what the two are known to counts.
    fn compare_over(&self, a: &Course<'_>, b: &Course<'_>, segment: usize, u: f64) -> Option<Comparison> {
        let (near, near_known) = self.nearest_over(a, segment, u)?;
        let (far, far_known) = self.nearest_over(b, segment, u)?;
        Some(match (near_known, far_known) {
            (Some(near_known), Some(far_known)) => compare_with_tolerance(near, far, near_known + far_known),
            (None, _) | (_, None) => Comparison::Within,
        })
    }

    /// True if `b` lies behind `a` as seen from the source (see the module); `places` as [`ProjectedSource::places`]
    /// gives them.
    fn lies_behind(&self, b: &Course<'_>, a: &Course<'_>, places: &[Vec<f64>]) -> bool {
        let one_side = match b.sides {
            Sides { at: true, .. } => false,
            Sides { ahead, behind, .. } => {
                (ahead && !behind && !a.sides.behind) || (behind && !ahead && !a.sides.ahead)
            }
        };
        if !one_side {
            return false;
        }
        let mut in_common = false;
        for (&k, spans) in &b.spans {
            let Some(others) = a.spans.get(&k) else {
                continue;
            };
            let image = &self.contour.segments[k].curve;
            let mut stops: Vec<f64> = spans.iter().chain(others).flat_map(|span| span.u).collect();
            stops.extend(&places[k]);
            stops.sort_by(|a, b| {
                compare_exact(
                    *a,
                    *b,
                    "the stops along one curve in order; between two within the tolerance nothing is asked",
                )
            });
            for pair in stops.windows(2) {
                let run = image.eval(pair[0]).dist(image.eval(pair[1]));
                match compare_with_tolerance(run, 0.0, a.tol + b.tol) {
                    Comparison::Less | Comparison::Within => continue,
                    Comparison::Greater => {}
                }
                let u = (pair[0] + pair[1]) / 2.0;
                match self.compare_over(a, b, k, u) {
                    None => {}
                    Some(Comparison::Less) => in_common = true,
                    // Farther there, or not told apart: the other curve does not hide this one.
                    Some(Comparison::Greater | Comparison::Within) => return false,
                }
            }
        }
        in_common
    }
}
