//! The pieces of a curve of the flat on the patches: where the curve lies on which patch on which turn, and the curve
//! in the parameter plane of that patch under it, from which the image on the surface follows.
//!
//! 1. **Cuts.** The curve is cut where it meets the image of a lane on some turn: for each turn k that may reach it,
//!    the curve moved back by R⁻ᵏ onto the main turn is intersected with the images of every lane within the reach
//!    ([`Flattening::lanes_in_reach`]), over the parts of each whose copy k turns on lies within the reach: beyond
//!    the reach a copy lies over another turn. Turns about a point also cut it at the cut, the ray from the centre
//!    opposite the middle of the main turn, beyond which the flat does not reach.
//!    Cuts nearer to each other along the curve than [`CUT_TOLERANCE`] are one: the images of the two sides of a join
//!    agree only within it. Over a whole period of a closed curve the curve runs on across the ends of its range,
//!    which are one point: a cut at either end is one at both.
//! 2. **Places.** Each part between two cuts lies on one patch on one turn, or on none: the place of its middle
//!    ([`Flattening::place_of`]). A part that lies on the image of a lane lies on that lane's edge, so on its patch (on
//!    a join, on the side of the patch with the smaller index). One that runs along the cut of turns about a point has
//!    a place on either side of it, and lies on the one the turn of its middle ([`Turns::turn_of`]) tells.
//! 3. **Preimages.** The curve of the part moved back onto the main turn is carried into the parameter plane of its
//!    patch: exactly where the inverse of the patch's map keeps its kind ([`Development::preimage`]), otherwise fitted
//!    within [`pm_numerics::FIT_ACCURACY`] on the surface ([`pm_geometry::Surface::fit_pcurve`]). On a patch that
//!    winds it lies in the window of the layout at its middle and may run on beyond it, as the image of a curve across
//!    the seam of a cylinder continues. The preimage of a part over a whole period of a closed curve whose two ends are
//!    one point of the surface repeats with that period, moved by exactly the whole periods of the surface the part
//!    winds around the patch by, and is closed where it winds around none. It is open where the part starts on a pole,
//!    along whose line the parameters jump, and where it winds around the centre of turns about a point: it then ends
//!    on another turn than it starts on, at another place of the Faces.
//! 4. **Ends.** A part that ends where it crosses an edge names the lane of its patch and the parameter of the lane
//!    there: the crossing is decided once, as a point on the edge, and both parts that meet there end at it, the first
//!    and the last part of a whole period of a closed curve at the ends of its range included. On the cut of turns
//!    about a point the edges on both sides are crossed at one point of the flat, at two places of the surface: a part
//!    that ends there names the crossing at the place where its curve in the parameter plane ends. A part that lies on
//!    the image of a lane names it: it lies on that lane's edge.

use std::cmp::Ordering;
use std::f64::consts::PI;

use pm_geometry::{Development, Frame, PCurve, PCurveEval, Plane, SurfaceEval};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, SolveError, Vec2, Vec3, clamp_exact, compare_exact, compare_with_tolerance,
    first_of_least, part_bounds, same_parameter,
};

use super::boundary::moved;
use super::{Flattening, Turns, cut_direction, ray_crossings};
use crate::{GeometricAlgorithmsCurve, GeometricAlgorithmsPCurve};

/// How near two cuts of a curve may lie along it and be one: the sum of the tolerances of the images of the two sides
/// of a join, each laid out within the linear resolution of its neighbour.
pub const CUT_TOLERANCE: f64 = 2.0 * LINEAR_RESOLUTION;

/// The places per span of a curve at which its preimage on a patch is tracked, each from the one before
/// ([`Flattening::pieces`]), and from which the places where it runs through the image of a pole are sought: 8 per
/// span keep the step of the parameters along a span below an eighth of what the span turns, so that Newton from the
/// place before converges, also where a piece runs around a pole, and keep two passes of a span through one point
/// apart. Depends on nothing else.
pub const PREIMAGE_TRACK_PARTS: usize = 8;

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
    /// The turn of the layout the piece lies on at its middle: the power of R that takes Φ of `pcurve` onto the piece
    /// (module doc of the flattening), not the turn of the main turn its points lie on, which may change along it.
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

/// A part of the curve that lies on the image of a lane: its range, the lane, the parameters of the lane at the ends of
/// the range, and the power of R that takes the image of the lane under Φ of its patch, at the parameters of the lane
/// as given, onto the part.
#[derive(Clone, Copy, Debug)]
struct OnLane {
    range: (f64, f64),
    lane: (usize, usize, usize),
    lane_range: (f64, f64),
    turn: i32,
}

impl OnLane {
    /// The parameter of the lane at the parameter `s` of the curve within the range, taken at the same share of both
    /// ranges: exact where both run alike (a line by its length, a circle by its angle), near it otherwise, a start for
    /// Newton.
    fn lane_parameter(&self, s: f64) -> f64 {
        let share = (s - self.range.0) / (self.range.1 - self.range.0);
        self.lane_range.0 + (self.lane_range.1 - self.lane_range.0) * share
    }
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
                            lane_range: (at(o.s0).t, at(o.s1).t),
                            turn: k + lane.turn,
                        });
                    }
                }
            }
        }
        // A pole a curve runs through cuts it: its parameters jump along the pole line there, and its image ends on
        // the pole from either side.
        for &k in &turns {
            for pole in &self.poles {
                let on_main_turn = self.turns.power(-self.layout_turn(pole.image)).apply(pole.image);
                let image = self.turns.power(k).apply(on_main_turn);
                cuts.extend(
                    passes(curve, range, image, CUT_TOLERANCE)
                        .into_iter()
                        .map(|s| Cut { s, lanes: Vec::new() }),
                );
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
            ray_crossings(curve, range, center, &[cut_direction(middle)]).map_err(|_| PiecesError::NotCut(None))?;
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
        // The patch, the turn by which the part is moved onto the layout, the lane whose image it lies on, and
        // parameters near those of its middle there, from which Newton finds them: in the plane the inverse of a map
        // that turns about a point by more than half a revolution has more than one, a revolution apart.
        let (patch, copy_turn, lies_on, start) = match on_lanes.iter().find(|o| inside(o.range)) {
            Some(o) => {
                let patch = self.side_of(o.lane);
                // The other side of a join runs along the same parameter of the edge.
                let side = self
                    .lane_on_side(o.lane, patch)
                    .expect("a part on a lane of another patch lies on a join with a side on the patch");
                let start = self.patches[side.0].loops[side.1][side.2]
                    .pcurve
                    .eval(o.lane_parameter(middle));
                (patch, self.turn_on_side(o.lane, o.turn, patch), Some(side), start)
            }
            None => match self.place_of(p, None) {
                Some(place) if place.on_patch => (
                    place.patch,
                    place.turn - self.turn_at(place.patch, place.uv),
                    None,
                    place.uv,
                ),
                _ => return Ok(None),
            },
        };
        let map = &self.maps[patch];
        let back = self.turns.power(-copy_turn);
        let near = map
            .parameters(back.apply(p), start)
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
                // The parameters along the piece, each from those of the point before it, outwards from its middle:
                // a piece that runs around the period of a patch that winds goes on in its parameters instead of
                // jumping back by a period.
                let breaks = curve.spans(a.s, b.s);
                let places: Vec<f64> = breaks
                    .windows(2)
                    .flat_map(|w| part_bounds(w[0], w[1], PREIMAGE_TRACK_PARTS).take(PREIMAGE_TRACK_PARTS))
                    .chain(std::iter::once(b.s))
                    .collect();
                let found = |s: f64, from: Vec2| self.parameters_near(patch, back.apply(curve.eval(s)), from);
                let at_middle = places.partition_point(|&s| {
                    compare_exact(s, middle, "places along one curve, ordered as built") == Ordering::Less
                });
                let mut track: Vec<Option<Vec2>> = vec![None; places.len()];
                let mut from = near;
                for k in at_middle..places.len() {
                    from = found(places[k], from).ok_or(PiecesError::NotFitted(patch))?;
                    track[k] = Some(from);
                }
                from = near;
                for k in (0..at_middle).rev() {
                    from = found(places[k], from).ok_or(PiecesError::NotFitted(patch))?;
                    track[k] = Some(from);
                }
                let track: Vec<Vec2> = track.into_iter().map(|uv| uv.expect("tracked above")).collect();
                // Newton starts from a tracked place beside the point; not from one on a pole, where the derivative of
                // the map along the pole line vanishes: a piece ends there, and the place on its other side serves.
                let on_pole = |k: usize| self.pole_at(patch, back.apply(curve.eval(places[k]))).is_some();
                let nearest = |s: f64| {
                    let k = places.partition_point(|&t| {
                        compare_exact(t, s, "places along one curve against one of its parameters") == Ordering::Less
                    });
                    let (above, below) = (k.min(track.len() - 1), k.saturating_sub(1));
                    track[if on_pole(above) { below } else { above }]
                };
                let surface = &self.patches[patch].surface;
                // The preimage repeats where the image of the piece is a closed curve on the surface: the curve of the
                // flat runs on smoothly across the ends of the piece, which is a whole period of it, and both ends are
                // one point of the surface. It then moves by exactly the whole periods of the surface between the
                // parameters of the ends, none where it winds around none; the track tells them only up to the
                // accuracy of Newton. Both ends are one point of the flat, but two places of the Faces where the piece
                // starts on the cut of turns about a point and winds around its centre: it ends on another turn. Open
                // also where the piece starts on a pole: the parameters jump along the pole line there.
                let (first, last) = (track[0], track[track.len() - 1]);
                let repeats = whole_period(curve, (a.s, b.s))
                    && !on_pole(0)
                    && surface
                        .eval(first.x, first.y)
                        .coincides(surface.eval(last.x, last.y), LINEAR_RESOLUTION);
                let winding = repeats.then(|| surface.unrolled(Vec2::ZERO, last - first));
                let (fit, _) = surface
                    .fit_pcurve(breaks, winding, |s| {
                        found(s, nearest(s))
                            .map(|uv| uv + window)
                            .ok_or(SolveError::NotConverged)
                    })
                    .map_err(|_| PiecesError::NotFitted(patch))?;
                (fit, 1.0, 0.0, false)
            }
        };
        let end = |cut: &Cut| self.crossing_on(patch, &cut.lanes, pcurve.eval(scale * cut.s + shift));
        let ends = [end(a), end(b)];
        Ok(Some(FlatPiece {
            range: (a.s, b.s),
            patch,
            turn: copy_turn + periods,
            pcurve,
            scale,
            shift,
            exact: is_exact,
            ends,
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

    /// The power of R that takes the image of the lane of patch `f` along the edge of `lane` (the lane itself, or the
    /// other side of its join) under Φ_f onto a part of a curve that the power `turn` takes the image of `lane` onto:
    /// across a join, its turn in the layout more or less.
    fn turn_on_side(&self, lane: (usize, usize, usize), turn: i32, f: usize) -> i32 {
        if lane.0 == f {
            return turn;
        }
        let j = self.patches[lane.0].loops[lane.1][lane.2]
            .join
            .expect("a part on a lane of another patch lies on a join");
        // The second side moved by the turn of the join lies on the first.
        if self.joins[j].sides[0] == lane {
            turn + self.join_turns[j]
        } else {
            turn - self.join_turns[j]
        }
    }

    /// The lane of patch `f` that is `lane` or the other side of its join: the lane of `f` along the same edge.
    fn lane_on_side(&self, lane: (usize, usize, usize), f: usize) -> Option<(usize, usize, usize)> {
        if lane.0 == f {
            return Some(lane);
        }
        let j = self.patches[lane.0].loops[lane.1][lane.2].join?;
        self.joins[j].sides.into_iter().find(|side| side.0 == f)
    }

    /// The crossing of an edge among `lanes`, met at one point of the flat, on patch `f` at the parameters `uv`: the
    /// one whose lane belongs to `f`, or, for a lane of a join whose other side belongs to `f`, that other side at the
    /// same parameter of the edge. Of several the nearest to the point of the surface at `uv`, those within
    /// [`CUT_TOLERANCE`] of the nearest being at one place, of which the first is taken, a lane of `f` before the other
    /// side of one.
    ///
    /// # Cost
    /// O(lanes), and where several lie on `f` a point of the surface for each.
    fn crossing_on(&self, f: usize, lanes: &[FlatCrossing], uv: Vec2) -> Option<FlatCrossing> {
        let own = lanes.iter().filter(|c| c.lane.0 == f).copied();
        let beyond = lanes.iter().filter(|c| c.lane.0 != f).filter_map(|c| {
            let lane = self.lane_on_side(c.lane, f)?;
            Some(FlatCrossing { lane, t: c.t })
        });
        let on_patch: Vec<FlatCrossing> = own.chain(beyond).collect();
        if on_patch.len() <= 1 {
            return on_patch.first().copied();
        }
        let patch = &self.patches[f];
        let place = |uv: Vec2| patch.surface.eval(uv.x, uv.y);
        let end = place(uv);
        let off = |c: &FlatCrossing| place(patch.loops[c.lane.1][c.lane.2].pcurve.eval(c.t)).dist(end);
        let distances: Vec<f64> = on_patch.iter().map(off).collect();
        Some(on_patch[first_of_least(&distances, CUT_TOLERANCE)])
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
/// change of parameter rounds beyond it is held at its end, where it merges with the end. Over a whole period of a
/// closed curve ([`whole_period`]) the curve runs on across the ends of the range, which are one point: the cuts at
/// both ends are one, each with the lanes of both.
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
    if whole_period(curve, (t0, t1))
        && let [first, .., last] = &mut out[..]
    {
        first.lanes.extend_from_slice(&last.lanes);
        last.lanes.clone_from(&first.lanes);
    }
    out
}

/// True if `range` is a whole period of `curve`: the curve is closed, and its two ends are one point across which it
/// runs on.
fn whole_period(curve: &PCurve, (t0, t1): (f64, f64)) -> bool {
    curve.period().is_some_and(|period| same_parameter(period, t1 - t0))
}

/// The parameters at which `curve` over `range` runs through `point` within `tol`: the feet of the point on the curve,
/// sought by Newton from the samples of the curve nearest it on either side ([`GeometricAlgorithmsCurve::foot_near`]
/// on the curve lifted into the plane z = 0), [`PREIMAGE_TRACK_PARTS`] per span; those within `tol`, each once.
///
/// # Cost
/// The box of the curve; where it holds the point, O(spans) evaluations and a Newton from each sample nearer than both
/// beside it.
pub(super) fn passes(curve: &PCurve, range: (f64, f64), point: Vec2, tol: f64) -> Vec<f64> {
    let (t0, t1) = range;
    if !curve.bounding_box(t0, t1).expanded(tol).contains(point) {
        return Vec::new();
    }
    let places: Vec<f64> = curve
        .spans(t0, t1)
        .windows(2)
        .flat_map(|w| part_bounds(w[0], w[1], PREIMAGE_TRACK_PARTS).take(PREIMAGE_TRACK_PARTS))
        .chain(std::iter::once(t1))
        .collect();
    let distance = |t: f64| (curve.eval(t) - point).length();
    let distances: Vec<f64> = places.iter().map(|&t| distance(t)).collect();
    let nearer = |a: f64, b: f64| {
        compare_exact(a, b, "distances of samples, the nearer of which starts Newton") != Ordering::Greater
    };
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the frame of the plane z = 0");
    let lifted = curve.on(&Plane::new(frame));
    let target = Vec3::new(point.x, point.y, 0.0);
    let mut found: Vec<f64> = Vec::new();
    for (k, &start) in places.iter().enumerate() {
        let before = k == 0 || nearer(distances[k], distances[k - 1]);
        let after = k + 1 == places.len() || nearer(distances[k], distances[k + 1]);
        if !(before && after) {
            continue;
        }
        let foot = lifted.foot_near(target, t0, t1, start);
        let on = compare_with_tolerance(foot.at.dist(target), 0.0, tol) != Comparison::Greater;
        if on && !found.iter().any(|&t| same_parameter(t, foot.t)) {
            found.push(foot.t);
        }
    }
    found
}
