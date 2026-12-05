//! The proof that a flattening does not lie over itself: no point of the plane, within the reach of the flat, lies on
//! two places of the patches.
//!
//! Every development keeps lengths and, mirrored where a patch lies against its surface, the orientation of the side
//! the patch faces, so the flat is an immersion: the number of places over a point of the plane changes only across the
//! images of the boundary, by +1 from the right to the left of an image that runs with its patch on its left. The
//! proof counts in a **cover** of the plane in which R is a translation: the plane itself for turns side by side, and
//! for turns about a centre c the plane of (ln |p − c|, the angle of p about c, unrolled), in which R is a step of its
//! angle φ. Within the reach the cover and the plane agree, and an overlap anywhere in the cover recurs within every
//! stretch of the angle |φ| < 2π, so within the reach.
//!
//! 1. **Rings.** The boundary of the patches, joined along their joins, is walked into rings: the lanes that belong
//!    to no join, each followed by the next one around its end vertex. Each lane is placed on the turn on which it
//!    continues the one before, decided in the cover, where its copies are its points on the main turn moved by steps
//!    of R; a ring that goes around the band ends on its start moved by Rᵐ.
//! 2. **Crossings.** Two boundary images that cross, or lie on each other running the same way, have two places on
//!    one side of them: [`FlatteningError::Overlaps`]. Each image is intersected with itself, with every other one and
//!    with the copies under Rᵏ that reach it. Images that only touch, or lie on each other running opposite ways (the two sides
//!    of a slit), are cut there into parts.
//! 3. **Counts.** Every region of the cover with the most places lies on the left of some part of an image. So the
//!    count beside the middle of every part, at a [`PROBE_OFFSET`] to its left, is at most 1, and the count on its
//!    right is one less; the count is the winding number of the images and their copies, closed far away where the
//!    rings go around the band.

use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};

use pm_geometry::{Frame, PCurveEval, Plane, unroll};
use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, atan2, classify, compare_exact, exp, ln, same_parameter,
};

use crate::{GeometricAlgorithmsCurve, GeometricAlgorithmsPCurve};

use super::boundary::FlatCurve;
use super::{Flattening, FlatteningError, Turns};
use crate::result::Contact;

/// How far beside an image the count of places is taken, in the plane: half the tolerance of the intersections of the
/// images, the sum of two [`LINEAR_RESOLUTION`]s. Every other image that comes nearer than the tolerance meets this
/// one there and cuts it, so the middle of a part lies farther than the offset from every other image. Depends on
/// nothing else.
pub const PROBE_OFFSET: f64 = LINEAR_RESOLUTION;

/// The depth to which the points beside a part are tried, as [`crate::CONTAINMENT_PROBE_DEPTH`] tries the points of a
/// loop: depth k tries the odd multiples of 2⁻ᵏ of the part. A point fails only where another image comes within
/// [`PROBE_OFFSET`] of the part, which happens near its ends; four depths try 15 points. Depends on nothing else.
pub const PROBE_DEPTH: u32 = 4;

/// The most halvings of a piece of an image while the angle it spans is summed: beyond them the piece is shorter
/// than the rounding of the plane and the point lies on it. 2⁶⁰ pieces of a range resolve every double. Depends on
/// nothing else.
pub const ANGLE_HALVINGS: u32 = 60;

/// How far, in the size of the cover box of a piece, a point must lie from the box before the angle the piece spans
/// at the point is taken between its ends: at twice the size the box spans less than 30° about the point, far below a
/// half turn, where the principal angle between the ends would be ambiguous. Depends on nothing else.
pub const ANGLE_DISTANCE_RATIO: f64 = 2.0;

/// The cover in which R is a translation (module doc).
#[derive(Clone, Copy, Debug)]
enum Cover {
    /// The plane itself.
    Plane,
    /// The unrolled polar plane about the centre `center`, in which the main turn has the angles within a half turn
    /// of `middle`, the angle of its middle.
    Polar { center: Vec2, middle: f64 },
}

impl Cover {
    /// The point of the cover of `p`, its angle unrolled near `near`.
    fn point(&self, p: Vec2, near: f64) -> Vec2 {
        match self {
            Cover::Plane => p,
            Cover::Polar { center, .. } => {
                let d = p - *center;
                Vec2::new(ln(d.length()), unroll(atan2(d.y, d.x), near, TAU))
            }
        }
    }

    /// The point of the cover of `p`, a point of the main turn: on the sheet of the main turn.
    fn on_main_turn(&self, p: Vec2) -> Vec2 {
        match self {
            Cover::Plane => p,
            Cover::Polar { middle, .. } => self.point(p, *middle),
        }
    }

    /// The point of the plane of `q` of the cover.
    fn plane_point(&self, q: Vec2) -> Vec2 {
        match self {
            Cover::Plane => q,
            Cover::Polar { center, .. } => *center + Vec2::new(pm_numerics::cos(q.y), pm_numerics::sin(q.y)) * exp(q.x),
        }
    }

    /// The box of the cover that holds the points of the plane box `b`, their angles unrolled near `near`; none where
    /// `b` holds the centre.
    fn box_of(&self, b: &Box2, near: f64) -> Option<Box2> {
        match self {
            Cover::Plane => Some(*b),
            Cover::Polar { center: c, .. } => {
                let nearest = b.distance_to(*c);
                if compare_exact(nearest, 0.0, "a distance, zero exactly where the box holds the centre")
                    != Ordering::Greater
                {
                    return None;
                }
                let corners = [b.min, Vec2::new(b.max.x, b.min.y), b.max, Vec2::new(b.min.x, b.max.y)];
                let middle = self.point(b.center(), near).y;
                let farthest = corners.iter().map(|&p| (p - *c).length()).fold(0.0, |m, d| {
                    pm_numerics::larger_exact(m, d, "distances, the largest is asked for")
                });
                // The box does not hold the centre, so it spans less than a half turn about it: its corners, unrolled
                // near its middle, bound its angles.
                let angles = Box2::from_points(corners.iter().map(|&p| Vec2::new(self.point(p, middle).y, 0.0)));
                Some(Box2::new(
                    Vec2::new(ln(nearest), angles.min.x),
                    Vec2::new(ln(farthest), angles.max.x),
                ))
            }
        }
    }
}

/// A boundary image on the turn on which its ring places it, in a ring.
#[derive(Clone, Debug)]
struct Piece {
    curve: FlatCurve,
    /// The parameters of the lane and the unrolled angles about the centre there, ascending, each step less than a
    /// half turn; empty in the plane cover.
    angles: Vec<(f64, f64)>,
    /// The box of the piece in the cover.
    cover_box: Box2,
}

impl Piece {
    /// The patch of the piece.
    fn patch(&self) -> usize {
        self.curve.lane.0
    }

    /// The unrolled angle about the centre at the lane parameter `t`.
    fn angle_at(&self, cover: &Cover, t: f64) -> f64 {
        let Cover::Polar { center: c, .. } = cover else {
            return 0.0;
        };
        let i = self
            .angles
            .partition_point(|(s, _)| {
                compare_exact(*s, t, "parameters of one lane, compared exactly") == Ordering::Less
            })
            .min(self.angles.len() - 1);
        let d = self.curve.point(t) - *c;
        unroll(atan2(d.y, d.x), self.angles[i].1, TAU)
    }

    /// The point of the cover at the lane parameter `t`.
    fn cover_point(&self, cover: &Cover, t: f64) -> Vec2 {
        cover.point(self.curve.point(t), self.angle_at(cover, t))
    }

    /// The angle the piece spans over the lane parameters [t0, t1] at the point `q` of the cover, signed by the
    /// direction of travel of the lane parameter; none where `q` lies on it.
    fn spanned(&self, cover: &Cover, t0: f64, t1: f64, q: Vec2, depth: u32) -> Option<f64> {
        let (s0, s1) = (
            self.curve.scale * t0 + self.curve.shift,
            self.curve.scale * t1 + self.curve.shift,
        );
        let plane_box = self.curve.curve.bounding_box(s0, s1);
        let middle = (t0 + t1) / 2.0;
        if let Some(b) = cover.box_of(&plane_box, self.angle_at(cover, middle)) {
            let far = compare_exact(
                b.distance_to(q),
                ANGLE_DISTANCE_RATIO * b.diagonal(),
                "a distance against a multiple of a size, where a piece that is not farther is halved once more",
            );
            if far == Ordering::Greater {
                let (a, e) = (self.cover_point(cover, t0) - q, self.cover_point(cover, t1) - q);
                return Some(atan2(a.cross(e), a.dot(e)));
            }
        }
        if depth == ANGLE_HALVINGS {
            return None;
        }
        Some(self.spanned(cover, t0, middle, q, depth + 1)? + self.spanned(cover, middle, t1, q, depth + 1)?)
    }

    /// The angle the piece spans at `q` in its direction of travel.
    fn travel_angle(&self, cover: &Cover, q: Vec2) -> Option<f64> {
        let (t0, t1) = self.curve.range;
        let a = self.spanned(cover, t0, t1, q, 0)?;
        Some(if self.curve.backwards { -a } else { a })
    }
}

/// A ring of the boundary: its pieces in the direction of travel, and how often it goes around the band (its last
/// piece ends on its first moved by Rᵐ).
#[derive(Clone, Debug)]
struct Ring {
    pieces: Vec<Piece>,
    winds: i32,
}

/// The lane that follows `lane` on the boundary of the patches joined along their joins: the next lane of its loop,
/// or, where that belongs to a join, the lane after the other side of the join, and so on around the vertex.
fn next_boundary_lane(flattening: &Flattening, lane: (usize, usize, usize)) -> (usize, usize, usize) {
    let patches = flattening.patches();
    let step = |(f, l, i): (usize, usize, usize)| (f, l, (i + 1) % patches[f].loops[l].len());
    let mut at = step(lane);
    let all: usize = patches.iter().flat_map(|p| p.loops.iter()).map(Vec::len).sum();
    for _ in 0..=all {
        let (f, l, i) = at;
        match patches[f].loops[l][i].join {
            None => return at,
            Some(j) => {
                let sides = flattening.joins()[j].sides;
                let other = if sides[0] == at { sides[1] } else { sides[0] };
                at = step(other);
            }
        }
    }
    unreachable!("a vertex on the boundary has a boundary lane after every lane that ends at it")
}

/// The point of the cover of where `curve`, the image of a lane laid with its middle on the main turn
/// ([`Flattening::lanes`]), starts in the direction of travel: its angle about the centre unrolled from that of its
/// middle, which lies on the sheet of the main turn. A lane spans less than a turn, so its start lies less than half a
/// turn about the centre from its middle, and less than half a revolution.
fn start_on_cover(cover: &Cover, curve: &FlatCurve) -> Vec2 {
    let middle = curve.point((curve.range.0 + curve.range.1) / 2.0);
    cover.point(curve.ends().0, cover.on_main_turn(middle).y)
}

/// The turn on which a piece whose start lies at `start` of the cover, on the sheet of its own turn, continues the
/// piece before it, which ends at `end` of the cover: the whole number of steps `step` of R from the one to the other,
/// 0 without R.
fn continuing_turn(step: Option<Vec2>, start: Vec2, end: Vec2) -> i32 {
    let Some(t) = step else {
        return 0;
    };
    ((end - start).dot(t) / t.dot(t)).round() as i32
}

/// The parameters and unrolled angles about `center` along `curve`, in the direction of the lane parameter, each step
/// spanning less than a half turn, with the angle at the start of travel unrolled near `near`; none where the curve
/// runs through the centre.
fn angle_table(curve: &FlatCurve, center: Vec2, near: f64) -> Option<Vec<(f64, f64)>> {
    fn refine(curve: &FlatCurve, center: Vec2, t0: f64, t1: f64, depth: u32, out: &mut Vec<f64>) -> Option<()> {
        let (s0, s1) = (curve.scale * t0 + curve.shift, curve.scale * t1 + curve.shift);
        let b = curve.curve.bounding_box(s0, s1);
        let far = compare_exact(
            b.distance_to(center),
            ANGLE_DISTANCE_RATIO * b.diagonal(),
            "a distance against a multiple of a size, where a piece that is not farther is halved once more",
        );
        if far == Ordering::Greater {
            out.push(t1);
            return Some(());
        }
        if depth == ANGLE_HALVINGS {
            return None;
        }
        let middle = (t0 + t1) / 2.0;
        refine(curve, center, t0, middle, depth + 1, out)?;
        refine(curve, center, middle, t1, depth + 1, out)
    }
    let (t0, t1) = curve.range;
    let mut ts = vec![t0];
    refine(curve, center, t0, t1, 0, &mut ts)?;
    let mut angle = 0.0;
    let mut table: Vec<(f64, f64)> = ts
        .into_iter()
        .map(|t| {
            let d = curve.point(t) - center;
            angle = unroll(atan2(d.y, d.x), angle, TAU);
            (t, angle)
        })
        .collect();
    let start = if curve.backwards {
        table[table.len() - 1].1
    } else {
        table[0].1
    };
    let shift = unroll(start, near, TAU) - start;
    for entry in &mut table {
        entry.1 += shift;
    }
    Some(table)
}

/// The rings of the boundary of `flattening`, each piece on its turn, in `cover`, in which R is the step `step`.
///
/// # Errors
/// [`FlatteningError::NotComputed`] where a copy of an image under R cannot be fitted.
fn rings(flattening: &Flattening, cover: &Cover, step: Option<Vec2>) -> Result<Vec<Ring>, FlatteningError> {
    let curves = flattening.boundary();
    let index = |lane: (usize, usize, usize)| {
        curves
            .iter()
            .position(|c| c.lane == lane)
            .expect("every boundary lane has its image")
    };
    let turns = flattening.turns();
    let mut done = vec![false; curves.len()];
    let mut rings = Vec::new();
    for first in 0..curves.len() {
        if done[first] {
            continue;
        }
        let mut pieces: Vec<Piece> = Vec::new();
        let mut at = first;
        let mut turn = 0;
        let mut angle = start_on_cover(cover, &curves[first]).y;
        let winds = loop {
            done[at] = true;
            let curve = if turn == 0 {
                curves[at].clone()
            } else {
                curves[at].turned(&turns, turn)?
            };
            let angles = match cover {
                Cover::Plane => Vec::new(),
                Cover::Polar { center, .. } => {
                    let table =
                        angle_table(&curve, *center, angle).ok_or(FlatteningError::Overlaps(vec![curve.lane.0]))?;
                    angle = if curve.backwards {
                        table[0].1
                    } else {
                        table[table.len() - 1].1
                    };
                    table
                }
            };
            let cover_box = piece_box(&curve, cover, &angles);
            pieces.push(Piece {
                curve,
                angles,
                cover_box,
            });
            let end = pieces.last().expect("just pushed").curve.ends().1;
            let next = index(next_boundary_lane(flattening, curves[at].lane));
            let next_turn = continuing_turn(step, start_on_cover(cover, &curves[next]), cover.point(end, angle));
            if next == first {
                break next_turn;
            }
            at = next;
            turn = next_turn;
        };
        rings.push(Ring { pieces, winds });
    }
    Ok(rings)
}

/// The box in the cover of a piece: the union of the cover boxes of the steps of its angle table, or its box in the
/// plane.
fn piece_box(curve: &FlatCurve, cover: &Cover, angles: &[(f64, f64)]) -> Box2 {
    let (r0, r1) = curve.curve_range();
    match cover {
        Cover::Plane => curve.curve.bounding_box(r0, r1),
        Cover::Polar { .. } => angles
            .windows(2)
            .map(|w| {
                let (s0, s1) = (curve.scale * w[0].0 + curve.shift, curve.scale * w[1].0 + curve.shift);
                cover
                    .box_of(&curve.curve.bounding_box(s0, s1), (w[0].1 + w[1].1) / 2.0)
                    .expect("a step of the table lies clear of the centre")
            })
            .reduce(|a, b| a.union(&b))
            .expect("a table has a step"),
    }
}

/// The patches whose places lie at the point `p` of the plane, on the turns that may hold it.
fn patches_at(flattening: &Flattening, p: Vec2) -> Vec<usize> {
    let mut found = Vec::new();
    for k in flattening.turn_candidates(p) {
        let q = flattening.turns().power(-k).apply(p);
        for f in 0..flattening.patches().len() {
            if let Some(uv) = flattening.parameters(f, q, flattening.middle_of(f))
                && flattening.holds(f, uv)
                && !found.contains(&f)
            {
                found.push(f);
            }
        }
    }
    found.sort_unstable();
    found
}

/// Proves that `flattening` does not lie over itself (module doc).
///
/// # Errors
/// [`FlatteningError::Overlaps`] naming the patches that come to lie over each other; [`FlatteningError::NotComputed`]
/// where the count of places cannot be taken.
pub(super) fn prove(flattening: &Flattening) -> Result<(), FlatteningError> {
    let all: Vec<usize> = (0..flattening.patches().len()).collect();
    let turns = flattening.turns();
    let (cover, step) = match turns {
        Turns::None => (Cover::Plane, None),
        Turns::Beside(r) => (Cover::Plane, Some(r.shift())),
        Turns::About {
            center, angle, middle, ..
        } => {
            // Going once around turns the flat by a revolution or more: the reach cannot hold every place once.
            if compare_exact(angle.abs(), TAU, "the angle of R against a revolution, as unrolled") != Ordering::Less {
                return Err(FlatteningError::Overlaps(all));
            }
            // The centre on a patch: the turns about it lie over each other around it.
            let on = patches_at(flattening, center);
            if !on.is_empty() {
                return Err(FlatteningError::Overlaps(on));
            }
            (Cover::Polar { center, middle }, Some(Vec2::new(0.0, angle)))
        }
    };
    let rings = rings(flattening, &cover, step)?;
    let pieces: Vec<&Piece> = rings.iter().flat_map(|r| r.pieces.iter()).collect();
    let copies = copy_reach(&pieces, step);
    let cuts = crossings(flattening, &cover, &pieces, step, copies)?;
    let counter = Counter {
        cover,
        rings: &rings,
        step,
        copies: copies + 1,
    };
    for (i, piece) in pieces.iter().enumerate() {
        for &(t0, t1) in &cuts[i] {
            check_part(flattening, &counter, piece, t0, t1)?;
        }
    }
    Ok(())
}

/// How many copies under R to each side reach a piece from another: the extent of all pieces along the step of R,
/// in steps.
fn copy_reach(pieces: &[&Piece], step: Option<Vec2>) -> i32 {
    let Some(t) = step else {
        return 0;
    };
    let along = |b: &Box2| {
        let corners = [b.min, Vec2::new(b.max.x, b.min.y), b.max, Vec2::new(b.min.x, b.max.y)];
        Box2::from_points(corners.iter().map(|p| Vec2::new(p.dot(t) / t.dot(t), 0.0)))
    };
    let extent = pieces
        .iter()
        .map(|p| along(&p.cover_box))
        .reduce(|a, b| a.union(&b))
        .expect("a flat has a boundary");
    (extent.max.x - extent.min.x).ceil() as i32 + 1
}

/// The tolerance of the intersections of the images: the sum of the tolerances of two images, each laid out within
/// [`LINEAR_RESOLUTION`] of its neighbours.
const IMAGE_TOLERANCE: f64 = 2.0 * LINEAR_RESOLUTION;

/// True if the point at the lane parameter `ta` of `a` and the point at `tb` of `b` moved by Rᵏ, which meet in the
/// plane, meet in the cover: always in the plane cover; in the polar cover where their unrolled angles differ by less
/// than a half turn.
fn same_sheet(cover: &Cover, a: &Piece, ta: f64, b: &Piece, tb: f64, k: i32, step: Option<Vec2>) -> bool {
    match cover {
        Cover::Plane => true,
        Cover::Polar { .. } => {
            let shift = step.map_or(0.0, |t| t.y * f64::from(k));
            let apart = a.angle_at(cover, ta) - (b.angle_at(cover, tb) + shift);
            compare_exact(
                apart.abs(),
                PI,
                "unrolled angles of one point, a whole number of turns apart",
            ) == Ordering::Less
        }
    }
}

/// The plane z = 0 with x and y the axes of the flat, onto which the images are carried to be intersected with
/// themselves.
fn xy_plane() -> Plane {
    Plane::new(Frame::WORLD)
}

/// The lane parameter of `curve` at the parameter `s` of its curve.
fn lane_parameter(curve: &FlatCurve, s: f64) -> f64 {
    (s - curve.shift) / curve.scale
}

/// The patches of two pieces, sorted, once each.
fn pair(a: &Piece, b: &Piece) -> Vec<usize> {
    let mut patches = vec![a.patch(), b.patch()];
    patches.sort_unstable();
    patches.dedup();
    patches
}

/// Intersects every piece with every other one and with the copies under Rᵏ, |k| ≤ `copies`, that reach it (module
/// doc, step 2).
///
/// # Returns
/// Per piece its parts between the points where other images meet it, as ranges of the lane parameter, without those
/// on which another image lies running the opposite way.
///
/// # Errors
/// [`FlatteningError::Overlaps`] for a crossing, or for images that lie on each other running the same way;
/// [`FlatteningError::NotComputed`] where an intersection or a copy fails.
fn crossings(
    flattening: &Flattening,
    cover: &Cover,
    pieces: &[&Piece],
    step: Option<Vec2>,
    copies: i32,
) -> Result<Vec<Vec<(f64, f64)>>, FlatteningError> {
    let turns = flattening.turns();
    let mut cuts: Vec<Vec<f64>> = pieces.iter().map(|p| vec![p.curve.range.0, p.curve.range.1]).collect();
    let mut slits: Vec<Vec<(f64, f64)>> = vec![Vec::new(); pieces.len()];
    for a in 0..pieces.len() {
        let curve = &pieces[a].curve;
        let x = curve
            .curve
            .on(&xy_plane())
            .self_crossings(curve.curve_range(), false, IMAGE_TOLERANCE, Some(Vec3::Z))
            .map_err(|_| FlatteningError::NotComputed(pieces[a].patch()))?;
        for point in &x.points {
            let (ta, tb) = (lane_parameter(curve, point.t), lane_parameter(curve, point.s));
            if !same_sheet(cover, pieces[a], ta, pieces[a], tb, 0, step) {
                continue;
            }
            let p = Vec2::new(point.position.x, point.position.y);
            let (start, end) = curve.ends();
            if p.coincides(start, IMAGE_TOLERANCE) || p.coincides(end, IMAGE_TOLERANCE) {
                continue;
            }
            if point.contact == Contact::Transversal {
                return Err(FlatteningError::Overlaps(vec![pieces[a].patch()]));
            }
            cuts[a].extend([ta, tb]);
        }
        // A piece that lies on itself runs the same way there: two places over one point.
        if x.overlaps.iter().any(|o| {
            let (ta, tb) = (lane_parameter(curve, o.t0), lane_parameter(curve, o.s0));
            same_sheet(cover, pieces[a], ta, pieces[a], tb, 0, step)
        }) {
            return Err(FlatteningError::Overlaps(vec![pieces[a].patch()]));
        }
        for b in a..pieces.len() {
            for k in -copies..=copies {
                if a == b && k <= 0 {
                    continue;
                }
                let shift = step.map_or(Vec2::ZERO, |t| t * f64::from(k));
                let moved = Box2::new(pieces[b].cover_box.min + shift, pieces[b].cover_box.max + shift);
                let margin = match cover {
                    Cover::Plane => IMAGE_TOLERANCE,
                    Cover::Polar { .. } => {
                        IMAGE_TOLERANCE
                            * exp(-pm_numerics::smaller_exact(
                                pieces[a].cover_box.min.x,
                                moved.min.x,
                                "logarithms of distances, the smaller is asked for",
                            ))
                    }
                };
                if !pieces[a].cover_box.expanded(margin).intersects(&moved) {
                    continue;
                }
                let (pa, pb) = (&pieces[a].curve, &pieces[b].curve);
                let other = if k == 0 { pb.clone() } else { pb.turned(&turns, k)? };
                let (ra0, ra1) = pa.curve_range();
                let (rb0, rb1) = other.curve_range();
                let x = pa
                    .curve
                    .intersect_pcurve(&other.curve, ra0, ra1, rb0, rb1, IMAGE_TOLERANCE)
                    .map_err(|_| FlatteningError::NotComputed(pieces[a].patch()))?;
                let at_end = |c: &FlatCurve, p: Vec2| {
                    let (s, e) = c.ends();
                    p.coincides(s, IMAGE_TOLERANCE) || p.coincides(e, IMAGE_TOLERANCE)
                };
                for point in &x.points {
                    let (ta, tb) = (lane_parameter(pa, point.t), lane_parameter(&other, point.s));
                    if !same_sheet(cover, pieces[a], ta, pieces[b], tb, k, step) {
                        continue;
                    }
                    let p = Vec2::new(point.position.x, point.position.y);
                    let (end_a, end_b) = (at_end(pa, p), at_end(&other, p));
                    if point.contact == Contact::Transversal && !end_a && !end_b {
                        return Err(FlatteningError::Overlaps(pair(pieces[a], pieces[b])));
                    }
                    if !end_a {
                        cuts[a].push(ta);
                    }
                    if !end_b {
                        cuts[b].push(tb);
                    }
                }
                for overlap in &x.overlaps {
                    let (ta0, ta1) = (lane_parameter(pa, overlap.t0), lane_parameter(pa, overlap.t1));
                    let (tb0, tb1) = (lane_parameter(&other, overlap.s0), lane_parameter(&other, overlap.s1));
                    let (ta, tb) = ((ta0 + ta1) / 2.0, (tb0 + tb1) / 2.0);
                    if !same_sheet(cover, pieces[a], ta, pieces[b], tb, k, step) {
                        continue;
                    }
                    if overlap.same_direction != (pa.backwards != other.backwards) {
                        return Err(FlatteningError::Overlaps(pair(pieces[a], pieces[b])));
                    }
                    let ordered = |x: f64, y: f64| {
                        if compare_exact(x, y, "parameters of one lane, compared exactly") == Ordering::Greater {
                            (y, x)
                        } else {
                            (x, y)
                        }
                    };
                    slits[a].push(ordered(ta0, ta1));
                    slits[b].push(ordered(tb0, tb1));
                    cuts[a].extend([ta0, ta1]);
                    cuts[b].extend([tb0, tb1]);
                }
            }
        }
    }
    Ok(cuts
        .into_iter()
        .zip(&slits)
        .map(|(mut ts, slit)| {
            ts.sort_by(|x, y| compare_exact(*x, *y, "parameters of one lane, sorted exactly"));
            ts.dedup_by(|x, y| same_parameter(*x, *y));
            ts.windows(2)
                .map(|w| (w[0], w[1]))
                .filter(|&(t0, t1)| {
                    let middle = (t0 + t1) / 2.0;
                    !slit.iter().any(|&(s0, s1)| {
                        compare_exact(s0, middle, "parameters of one lane, compared exactly") == Ordering::Less
                            && compare_exact(middle, s1, "parameters of one lane, compared exactly") == Ordering::Less
                    })
                })
                .collect()
        })
        .collect())
}

/// The count of places at points of the cover: the winding number of the rings and their copies under Rᵏ,
/// |k| ≤ `copies`, closed far away where a ring goes around the band.
struct Counter<'a> {
    cover: Cover,
    rings: &'a [Ring],
    step: Option<Vec2>,
    copies: i32,
}

impl Counter<'_> {
    /// The count at the point `q` of the cover; none where `q` lies on an image or the winding comes out no whole
    /// number.
    fn count(&self, q: Vec2) -> Option<i32> {
        let span = match self.step {
            Some(_) => self.copies,
            None => 0,
        };
        let shift = |k: i32| self.step.map_or(Vec2::ZERO, |t| t * f64::from(k));
        let mut sum = 0.0;
        for ring in self.rings {
            for piece in &ring.pieces {
                for k in -span..=span {
                    sum += piece.travel_angle(&self.cover, q - shift(k))?;
                }
            }
        }
        // The ends of the chains of the rings that go around, cut off at the last copy, closed on each side.
        let mut ends: [Vec<Vec2>; 2] = [Vec::new(), Vec::new()];
        let mut starts: [Vec<Vec2>; 2] = [Vec::new(), Vec::new()];
        for ring in self.rings.iter().filter(|r| r.winds != 0) {
            let first = &ring.pieces[0];
            let t = if first.curve.backwards {
                first.curve.range.1
            } else {
                first.curve.range.0
            };
            let a = first.cover_point(&self.cover, t);
            for k in -span..=span {
                let (after, before) = (k + ring.winds, k - ring.winds);
                if after.abs() > span {
                    ends[usize::from(after < 0)].push(a + shift(after));
                }
                if before.abs() > span {
                    starts[usize::from(before < 0)].push(a + shift(k));
                }
            }
        }
        for side in 0..2 {
            if ends[side].len() != starts[side].len() {
                return None;
            }
            for (e, s) in ends[side].iter().zip(&starts[side]) {
                let (u, v) = (*e - q, *s - q);
                sum += atan2(u.cross(v), u.dot(v));
            }
        }
        let w = sum / TAU;
        let whole = w.round();
        // A winding number of closed curves is whole; a sum off by a quarter turn or more is no count.
        (classify(w - whole, WINDING_SLACK) == Comparison::Within).then_some(whole as i32)
    }
}

/// How far a sum of angles may lie from a whole number of turns, in turns, before it is no winding number: the gaps
/// where the images of a ring meet within the layout's tolerance span angles of the order of the tolerance over the
/// distance of the point, far below a quarter turn. Depends on nothing else.
const WINDING_SLACK: f64 = 0.25;

/// Checks the part [t0, t1] of `piece` (module doc, step 3): beside one of its points, the count on its left is one
/// more than on its right, and at most 1.
///
/// # Errors
/// [`FlatteningError::Overlaps`] where the count is 2 or more; [`FlatteningError::NotComputed`] where no point beside
/// the part gives a count.
fn check_part(
    flattening: &Flattening,
    counter: &Counter,
    piece: &Piece,
    t0: f64,
    t1: f64,
) -> Result<(), FlatteningError> {
    let curve = &piece.curve;
    for depth in 1..=PROBE_DEPTH {
        let parts = 1_u32 << depth;
        for i in (1..parts).step_by(2) {
            let t = t0 + (t1 - t0) * f64::from(i) / f64::from(parts);
            let p = curve.point(t);
            let mut d = curve.curve.derivative(curve.scale * t + curve.shift) * curve.scale;
            if curve.backwards {
                d = -d;
            }
            let (tangent, offset) = match counter.cover {
                Cover::Plane => (d, PROBE_OFFSET),
                Cover::Polar { center, .. } => {
                    let w = p - center;
                    let r2 = w.dot(w);
                    (
                        Vec2::new(d.dot(w), w.cross(d)) * (1.0 / r2),
                        PROBE_OFFSET / pm_numerics::sqrt(r2),
                    )
                }
            };
            let Some(along) = tangent.normalized() else {
                continue;
            };
            let left = Vec2::new(-along.y, along.x) * offset;
            let q = piece.cover_point(&counter.cover, t);
            let (Some(inside), Some(outside)) = (counter.count(q + left), counter.count(q - left)) else {
                continue;
            };
            if inside - outside != 1 {
                continue;
            }
            return match inside.cmp(&1) {
                Ordering::Equal => Ok(()),
                Ordering::Greater => {
                    let mut on = patches_at(flattening, counter.cover.plane_point(q + left));
                    if !on.contains(&piece.patch()) {
                        on.push(piece.patch());
                        on.sort_unstable();
                    }
                    Err(FlatteningError::Overlaps(on))
                }
                Ordering::Less => Err(FlatteningError::NotComputed(piece.patch())),
            };
        }
    }
    Err(FlatteningError::NotComputed(piece.patch()))
}
