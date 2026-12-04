//! The pieces of a curve of the flat on the patches: where the curve lies on which patch on which turn, and the curve
//! in the parameter plane of that patch under it, from which the image on the surface follows.
//!
//! 1. **Cuts.** The curve is cut where it meets the image of a lane on some turn: for each turn k that may reach it,
//!    the curve moved back by R⁻ᵏ onto the main turn is intersected with the images of every lane within the reach
//!    ([`Flattening::lanes_in_reach`]), over the parts of each whose copy k turns on lies within the reach: beyond
//!    the reach a copy lies over another turn. Turns about a point also cut it at the cut, the ray from the centre
//!    opposite the middle of the main turn, beyond which the flat does not reach.
//!    Cuts nearer to each other along the curve than [`CUT_TOLERANCE`] are one: the images of the two sides of a join
//!    agree only within it.
//! 2. **Places.** Each part between two cuts lies on one patch on one turn, or on none: the place of its middle
//!    ([`Flattening::place_of`]). A part that lies on the image of a lane lies on that lane's edge, so on its patch (on
//!    a join, on the side of the patch with the smaller index).
//! 3. **Preimages.** The curve of the part moved back onto the main turn is carried into the parameter plane of its
//!    patch: exactly where the inverse of the patch's map keeps its kind ([`Development::preimage`]), otherwise fitted
//!    within [`pm_numerics::FIT_ACCURACY`] on the surface ([`pm_geometry::Surface::fit_pcurve`]). On a patch that
//!    winds it lies in the window of the main turn at its middle and may run on beyond it, as the image of a curve
//!    across the seam of a cylinder continues.
//! 4. **Ends.** A part that ends where it crosses an edge names the lane of its patch and the parameter of the lane
//!    there: the crossing is decided once, as a point on the edge, and both parts that meet there end at it. A part
//!    that lies on the image of a lane names it: it lies on that lane's edge.

use std::cmp::Ordering;
use std::f64::consts::PI;

use pm_geometry::{Development, PCurve, PCurveEval};
use pm_numerics::{Box2, LINEAR_RESOLUTION, SolveError, Vec2, clamp_exact, compare_exact};

use super::boundary::moved;
use super::{Flattening, Turns, cut_direction, ray_crossings};
use crate::GeometricAlgorithmsPCurve;

/// How near two cuts of a curve may lie along it and be one: the sum of the tolerances of the images of the two sides
/// of a join, each laid out within the linear resolution of its neighbour.
pub const CUT_TOLERANCE: f64 = 2.0 * LINEAR_RESOLUTION;

/// Where a piece of a curve of the flat ends on an edge: the lane of its patch, (patch, loop, lane), and the parameter
/// of the lane there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FlatCrossing {
    /// The lane of the patch of the piece.
    pub lane: (usize, usize, usize),
    /// The parameter of the lane where the piece crosses it.
    pub t: f64,
}

/// A piece of a curve of the flat that lies on one patch on one turn.
///
/// Invariant: s0 < s1 for the range (s0, s1); the point of the curve of the flat at s of the range lies, moved by
/// R⁻ᵗᵘʳⁿ, within the accuracy of the fit (exactly where `exact`) at Φ of `pcurve`(scale · s + shift) of the patch;
/// scale ≠ 0. Established by [`Flattening::pieces`].
///
/// # Cost
/// The curve (72 bytes, a shared NURBS curve where fitted) and about 120 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct FlatPiece {
    /// The range of the parameter of the curve of the flat.
    pub range: (f64, f64),
    /// The patch.
    pub patch: usize,
    /// The turn the piece lies on, at its middle.
    pub turn: i32,
    /// The curve in the parameter plane of the patch.
    pub pcurve: PCurve,
    /// The factor of the parameter of `pcurve` over that of the curve of the flat.
    pub scale: f64,
    /// The offset of the parameter of `pcurve`.
    pub shift: f64,
    /// True if `pcurve` is the exact preimage; false if it is a fit.
    pub exact: bool,
    /// Where the piece crosses an edge at its start and at its end; none at an end of the curve and at the cut.
    pub ends: [Option<FlatCrossing>; 2],
    /// The lane of the patch whose image the piece lies on, (patch, loop, lane): the piece lies on its edge. None for
    /// a piece inside the patch.
    pub lies_on: Option<(usize, usize, usize)>,
}

/// Why the pieces of a curve of the flat cannot be formed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PiecesError {
    /// The copy of the curve on another turn cannot be fitted.
    CopyNotFitted,
    /// The intersection of the curve with the image of a lane of this patch, or with the cut, failed.
    NotCut(Option<usize>),
    /// The preimage on this patch cannot be fitted, or has no parameters there.
    NotFitted(usize),
}

/// A cut of the curve: its parameter and the lanes it crosses there, with their parameters.
#[derive(Clone, Debug)]
struct Cut {
    s: f64,
    lanes: Vec<FlatCrossing>,
}

/// A part of the curve that lies on the image of a lane on turn `turn`: its range and the lane.
#[derive(Clone, Copy, Debug)]
struct OnLane {
    range: (f64, f64),
    lane: (usize, usize, usize),
    turn: i32,
}

impl Flattening {
    /// The pieces of the curve `curve` of the flat over `range` on the patches (module doc): the parts of it that lie
    /// on a patch on some turn within the reach, in the order of the curve, each with its curve in the parameter plane
    /// of its patch. The parts beyond every patch and beyond the reach have no piece.
    ///
    /// # Parameters
    /// - `curve`: the curve in the plane of the flat.
    /// - `range`: its range, t0 < t1.
    ///
    /// # Returns
    /// The pieces, in the order of the curve.
    ///
    /// # Errors
    /// [`PiecesError`] where a copy, an intersection or the fit of a preimage fails.
    ///
    /// # Cost
    /// Per turn that may reach the curve one copy of it, and per image of a lane within the reach whose box its box
    /// meets ([`Flattening::lanes_in_reach`]) the parts of the copy of that image within the reach (two intersections
    /// with a line where the flat turns about a point) and one intersection per part; per piece a place, and the
    /// preimage (O(1) for the closed forms, a fit otherwise).
    pub fn pieces(&self, curve: &PCurve, range: (f64, f64)) -> Result<Vec<FlatPiece>, PiecesError> {
        let (t0, t1) = range;
        let turns = self.turns_reaching(&curve.bounding_box(t0, t1));
        let mut cuts = vec![
            Cut {
                s: t0,
                lanes: Vec::new(),
            },
            Cut {
                s: t1,
                lanes: Vec::new(),
            },
        ];
        let mut on_lanes: Vec<OnLane> = Vec::new();
        for &k in &turns {
            let (copy, scale, shift, _) =
                moved(curve, &self.turns.power(-k), range).ok_or(PiecesError::CopyNotFitted)?;
            let (c0, c1) = (scale * t0 + shift, scale * t1 + shift);
            let copy_box = copy.bounding_box(c0, c1).expanded(CUT_TOLERANCE);
            let back = |c: f64| (c - shift) / scale;
            for lane in &self.lanes_in_reach {
                let (l0, l1) = lane.curve_range();
                if !lane.curve.bounding_box(l0, l1).intersects(&copy_box) {
                    continue;
                }
                // The curve meets the copy of the lane k turns on only where that copy lies within the reach: beyond
                // it, it lies over another turn.
                let reaching = self
                    .turns
                    .copy_ranges(&lane.curve, (l0, l1), k)
                    .map_err(|_| PiecesError::NotCut(Some(lane.lane.0)))?;
                let at = |c: f64| FlatCrossing {
                    lane: lane.lane,
                    t: (c - lane.shift) / lane.scale,
                };
                for (p0, p1) in reaching {
                    let x = copy
                        .intersect_pcurve(&lane.curve, c0, c1, p0, p1, LINEAR_RESOLUTION)
                        .map_err(|_| PiecesError::NotCut(Some(lane.lane.0)))?;
                    for p in &x.points {
                        cuts.push(Cut {
                            s: back(p.t),
                            lanes: vec![at(p.s)],
                        });
                    }
                    for o in &x.overlaps {
                        cuts.push(Cut {
                            s: back(o.t0),
                            lanes: vec![at(o.s0)],
                        });
                        cuts.push(Cut {
                            s: back(o.t1),
                            lanes: vec![at(o.s1)],
                        });
                        on_lanes.push(OnLane {
                            range: (back(o.t0), back(o.t1)),
                            lane: lane.lane,
                            turn: k,
                        });
                    }
                }
            }
        }
        if let Turns::About { center, middle, .. } = self.turns {
            cuts.extend(self.cut_of(curve, range, center, middle)?);
        }
        let cuts = merged(curve, cuts, range);
        let mut pieces = Vec::new();
        for w in cuts.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            if same_place(curve, a.s, b.s) {
                continue;
            }
            if let Some(piece) = self.piece(curve, (a, b), &on_lanes)? {
                pieces.push(piece);
            }
        }
        Ok(pieces)
    }

    /// The turns that may reach a curve whose box is `b`: those whose copy of the main turn meets it, and for turns
    /// about a point every turn within half a revolution of the main one and one more to each side.
    fn turns_reaching(&self, b: &Box2) -> Vec<i32> {
        match self.turns {
            Turns::None => vec![0],
            Turns::Beside(r) => {
                let t = r.shift();
                let along = |p: Vec2| p.dot(t) / t.dot(t);
                let corners = |x: &Box2| [x.min, x.max, Vec2::new(x.min.x, x.max.y), Vec2::new(x.max.x, x.min.y)];
                let span = |x: &Box2| {
                    corners(x)
                        .iter()
                        .map(|&p| along(p))
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
                            (
                                pm_numerics::smaller_exact(lo, v, "projections of corners, the smallest is taken"),
                                pm_numerics::larger_exact(hi, v, "projections of corners, the largest is taken"),
                            )
                        })
                };
                let ((c0, c1), (e0, e1)) = (span(b), span(&self.extent));
                let first = (c0 - e1).floor() as i32 - 1;
                let last = (c1 - e0).ceil() as i32 + 1;
                (first..=last).collect()
            }
            Turns::About { angle, .. } => {
                let reach = (PI / angle.abs()).ceil() as i32 + 1;
                (-reach..=reach).collect()
            }
        }
    }

    /// The cuts of `curve` over `range` at the cut of turns about `center` whose main turn has its middle at the angle
    /// `middle` about it: the ray from the centre opposite that middle, as far as the curve reaches.
    ///
    /// # Errors
    /// [`PiecesError::NotCut`] where the intersection fails.
    fn cut_of(&self, curve: &PCurve, range: (f64, f64), center: Vec2, middle: f64) -> Result<Vec<Cut>, PiecesError> {
        let crossings =
            ray_crossings(curve, range, center, cut_direction(middle)).map_err(|_| PiecesError::NotCut(None))?;
        Ok(crossings.into_iter().map(|s| Cut { s, lanes: Vec::new() }).collect())
    }

    /// The piece of `curve` between the cuts `a` and `b`, if that part lies on a patch within the reach.
    ///
    /// # Errors
    /// [`PiecesError::NotFitted`] where the fit of the preimage fails.
    fn piece(
        &self,
        curve: &PCurve,
        (a, b): (&Cut, &Cut),
        on_lanes: &[OnLane],
    ) -> Result<Option<FlatPiece>, PiecesError> {
        let middle = (a.s + b.s) / 2.0;
        let p = curve.eval(middle);
        if !self.reaches(p) {
            return Ok(None);
        }
        let inside = |r: (f64, f64)| {
            compare_exact(r.0, middle, "parameters of one curve, compared exactly") == Ordering::Less
                && compare_exact(middle, r.1, "parameters of one curve, compared exactly") == Ordering::Less
        };
        // The patch and the turn on which the part lies, the turn by which it is moved onto the main one, and the
        // lane whose image it lies on.
        let (patch, copy_turn, lies_on) = match on_lanes.iter().find(|o| inside(o.range)) {
            Some(o) => {
                let patch = self.side_of(o.lane);
                (patch, o.turn, self.lane_on_side(o.lane, patch))
            }
            None => match self.place_of(p, None) {
                Some(place) if place.on_patch => (place.patch, place.turn, None),
                _ => return Ok(None),
            },
        };
        let map = &self.maps[patch];
        let back = self.turns.power(-copy_turn);
        let near = map
            .parameters(back.apply(p), self.middle_of(patch))
            .ok_or(PiecesError::NotFitted(patch))?;
        let (reduced, periods) = map.reduced(near);
        let window = reduced - near;
        let exact = self.exact_preimage(curve, (a.s, b.s), patch, copy_turn, near);
        let (pcurve, scale, shift, is_exact) = match exact {
            Some((uv, scale, shift)) => {
                let (uv, s2, h2) = uv
                    .affine_image([Vec2::X, Vec2::Y], window)
                    .expect("a translation keeps every kind");
                (uv, s2 * scale, s2 * shift + h2, true)
            }
            None => {
                let surface = &self.patches[patch].surface;
                let (fit, _) = surface
                    .fit_pcurve(curve.spans(a.s, b.s), None, |s| {
                        map.parameters(back.apply(curve.eval(s)), near)
                            .map(|uv| uv + window)
                            .ok_or(SolveError::NotConverged)
                    })
                    .map_err(|_| PiecesError::NotFitted(patch))?;
                (fit, 1.0, 0.0, false)
            }
        };
        let end = |cut: &Cut| self.crossing_on(patch, &cut.lanes);
        Ok(Some(FlatPiece {
            range: (a.s, b.s),
            patch,
            turn: copy_turn + periods,
            pcurve,
            scale,
            shift,
            exact: is_exact,
            ends: [end(a), end(b)],
            lies_on,
        }))
    }

    /// The exact preimage on patch `f` of `curve` over `range` moved back by R⁻ᵏ: the copy, carried by the inverse of
    /// the placement and the mirror into the development, and from there into the parameter plane
    /// ([`Development::preimage`]); none where a step does not keep the kind.
    fn exact_preimage(
        &self,
        curve: &PCurve,
        range: (f64, f64),
        f: usize,
        k: i32,
        near: Vec2,
    ) -> Option<(PCurve, f64, f64)> {
        let (copy, s1, h1, exact) = moved(curve, &self.turns.power(-k), range)?;
        if !exact {
            return None;
        }
        let (columns, offset) = self.maps[f].inverse_affine();
        let (developed, s2, h2) = copy.affine_image(columns, offset)?;
        let along = |t: f64| s2 * (s1 * t + h1) + h2;
        let development: &Development = &self.maps[f].development;
        let (uv, s3, h3) = development.preimage(&developed, (along(range.0), along(range.1)), near)?;
        Some((uv, s3 * s2 * s1, s3 * (s2 * h1 + h2) + h3))
    }

    /// The patch on which a part lying on the image of lane `lane` lies: that of the lane, or on a join the smaller of
    /// the two patches.
    fn side_of(&self, lane: (usize, usize, usize)) -> usize {
        match self.patches[lane.0].loops[lane.1][lane.2].join {
            None => lane.0,
            Some(j) => {
                let [a, b] = self.joins[j].sides;
                a.0.min(b.0)
            }
        }
    }

    /// The crossing of an edge among `lanes` on patch `f`: the one whose lane belongs to `f`, or, for a lane of a join
    /// whose other side belongs to `f`, that other side at the same parameter of the edge.
    /// The lane of patch `f` that is `lane` or the other side of its join: the lane of `f` along the same edge.
    fn lane_on_side(&self, lane: (usize, usize, usize), f: usize) -> Option<(usize, usize, usize)> {
        if lane.0 == f {
            return Some(lane);
        }
        let j = self.patches[lane.0].loops[lane.1][lane.2].join?;
        self.joins[j].sides.into_iter().find(|side| side.0 == f)
    }

    fn crossing_on(&self, f: usize, lanes: &[FlatCrossing]) -> Option<FlatCrossing> {
        lanes.iter().find(|c| c.lane.0 == f).copied().or_else(|| {
            lanes.iter().find_map(|c| {
                let lane = self.lane_on_side(c.lane, f)?;
                Some(FlatCrossing { lane, t: c.t })
            })
        })
    }
}

/// True if the curve between the parameters `a` and `b` stays at one place within [`CUT_TOLERANCE`]: its ends and its
/// middle coincide (a closed curve between its ends does not).
fn same_place(curve: &PCurve, a: f64, b: f64) -> bool {
    let (p, q, m) = (curve.eval(a), curve.eval(b), curve.eval((a + b) / 2.0));
    p.coincides(q, CUT_TOLERANCE) && p.coincides(m, CUT_TOLERANCE)
}

/// The cuts sorted along the curve, those within [`CUT_TOLERANCE`] of each other along it merged into one with
/// all their lanes, and the ends of the range kept at their parameters. Every cut is found over `range`; one that the
/// change of parameter rounds beyond it is held at its end, where it merges with the end.
fn merged(curve: &PCurve, mut cuts: Vec<Cut>, (t0, t1): (f64, f64)) -> Vec<Cut> {
    for cut in &mut cuts {
        cut.s = clamp_exact(
            cut.s,
            t0,
            t1,
            "a cut found over the range, beyond it only by the rounding of the change of parameter",
        );
    }
    cuts.sort_by(|a, b| compare_exact(a.s, b.s, "parameters of one curve, sorted exactly"));
    let mut out: Vec<Cut> = Vec::with_capacity(cuts.len());
    for cut in cuts {
        match out.last_mut() {
            Some(last) if same_place(curve, last.s, cut.s) => {
                // The ends of the range stay where they are; another cut joins the one before.
                if compare_exact(cut.s, t1, "the end of the range, exactly as given") == Ordering::Equal {
                    last.s = t1;
                }
                last.lanes.extend(cut.lanes);
            }
            _ => out.push(cut),
        }
    }
    out
}
