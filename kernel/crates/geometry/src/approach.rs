//! The places where a piece of a curve comes near a piece of a surface, both in Bernstein form ([`Segment`],
//! [`Patch`]): Bézier clipping after Sederberg and Nishita (1990) with a reach. For the start points of the
//! intersection of two surfaces, whose search intersects the boundary curves of the patch of one node with the patch
//! of a node of the other surface (Li et al. 2026): both patches deviate from their surfaces by certified bounds, so
//! an intersection of the exact surfaces may pass the patches by up to the sum of them, most of all where a branch
//! crosses the rim flatly. The search therefore reports every place where the curve comes nearer to the patch than the reach, not
//! only where it meets it, and the caller pulls each one onto the exact surfaces.
//!
//! **Algorithm.** A list of pairs (a piece of the curve over [t0, t1], a piece of the patch over a rectangle) starts
//! with both. Per pair:
//!
//! 1. The box of the projected points of the curve piece is tested against the box of those of the patch piece, grown
//!    by the reach: apart, the pair falls away (both pieces lie in the convex hulls of their points). A pair that a split
//!    makes is tested before it is laid out, so that most of the pairs of a split cost no more than their boxes.
//! 2. **Clipping:** the oriented box of the patch piece ([`Patch::oriented_box`]) bounds it along three directions;
//!    along each, grown by the reach, it is a slab that holds every point within the reach of the piece. The distance
//!    of the curve piece from each plane of a slab is a Bernstein polynomial in t (times the positive weight for a
//!    rational piece), so the parameters at which the curve may lie in the slab lie in the range where the convex hull
//!    of its coefficients reaches the slab ([`clip`]). The curve piece is cut to the meet of the three ranges; empty,
//!    the pair falls away.
//! 3. Where the clip took off at least [`CLIP_PROGRESS`] of the interval, the cut pair is tested again; otherwise the
//!    larger of both pieces (by the diagonal of the box of its points) is split, the curve piece in halves, the patch
//!    piece in quarters, each part paired with the other piece. The quarters are cut from the halves in u, so that two
//!    quarters share one cut, and a half that is apart from the curve piece gives none.
//! 4. Where both pieces are no larger than the size asked, the pair is a place ([`Approach`]): the curve comes within
//!    the reach of the patch somewhere over it, and nowhere outside the places.
//!
//! The places come sorted by their range of t, the order not depending on the order of the list.

use std::cmp::Ordering;

use pm_numerics::{Box2, Box3, OrientedBox, Range, Vec2, Vec3, compare_exact, larger_exact, smaller_exact};

use crate::bernstein::{Patch, SEGMENT_CAPACITY, Segment};

/// The share of the interval of a curve piece that a clip has to take off for the clipped pair to be tested again
/// instead of split: one fifth. Where the curve crosses the slab of the patch transversally the clip converges
/// quadratically and takes off far more; where it takes off less, the curve runs along the patch or the patch is too
/// curved for its slabs to be thin, and splitting gains more. The value of Sederberg and Nishita (1990).
const CLIP_PROGRESS: f64 = 0.2;

/// The most pairs the search lays out for one curve piece and one patch: a guard against endless splitting where the
/// curve runs within the reach of the patch for its whole length (a rim that lies on the other surface) at a size far
/// below its length. There every pair of pieces of the size asked survives, about length / size of them per level of
/// the patch; 4,096 holds a run of a thousand places with the pairs that the levels above them leave. Beyond it the
/// pairs left are places as they are: a place says only that the curve may come near, and a larger one only loses
/// precision of the start value, never a meeting.
pub const APPROACH_MAX_PAIRS: usize = 4096;

/// A place where a curve piece may come within the reach of a patch: the range [t0, t1] of the curve and the rectangle
/// `uv` of the patch over which it may, and the distance of their middles, a measure of how near they come.
///
/// Invariant: [t0, t1] lies in the range of the curve piece searched, `uv` in the region of the patch; outside the
/// places the curve stays farther than the reach from the patch. Established by [`Patch::approaches`].
///
/// # Cost
/// 56 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Approach {
    /// The start of the range of the curve.
    pub t0: f64,
    /// The end of the range of the curve.
    pub t1: f64,
    /// The rectangle of the patch.
    pub uv: Box2,
    /// The distance of the curve at the middle of its range from the patch at the middle of its rectangle.
    pub gap: f64,
}

impl Approach {
    /// The runs of the places `places`: each the places that follow each other along the curve with no gap to the
    /// farthest end of those before them in the run, so that a run covers one connected range of the curve and two
    /// runs are apart. One place a run where it touches none before it. For the places of one curve against several
    /// patches (the pieces of a surface along a curve), whose places at a crossing overlap from both sides, as for
    /// those against one.
    ///
    /// # Preconditions
    /// `places` is sorted by the start of its ranges.
    ///
    /// # Cost
    /// O(n), one allocation for the runs.
    pub fn runs(places: &[Approach]) -> Vec<&[Approach]> {
        let mut runs: Vec<&[Approach]> = Vec::new();
        let (mut from, mut end) = (0, f64::NEG_INFINITY);
        for (k, p) in places.iter().enumerate() {
            if k > from
                && compare_exact(
                    p.t0,
                    end,
                    "the start of a place against the end of the run before, ends of pieces of subdivisions",
                ) == Ordering::Greater
            {
                runs.push(&places[from..k]);
                from = k;
            }
            end = larger_exact(end, p.t1, "ends of the places of a run, the last of which ends it");
        }
        if from < places.len() {
            runs.push(&places[from..]);
        }
        runs
    }
}

/// The range of the local parameter s ∈ [0, 1] of a Bernstein polynomial with the coefficients `values` where it may
/// be at least 0: the polynomial lies in the convex hull of the points (k / n, values[k]), so it is negative wherever
/// that hull is, and the hull reaches 0 between the first and the last place where a segment of two of its points
/// crosses 0 (or a point is at least 0). Empty where every value is negative.
///
/// # Cost
/// O(n²) for n + 1 values, no allocation.
fn clip(values: &[f64]) -> Option<(f64, f64)> {
    let n = values.len() - 1;
    let at = |k: usize| if n == 0 { 0.0 } else { k as f64 / n as f64 };
    // The decisions are on bounds of the polynomial, the coefficients, against 0: a bound at 0 may be the value.
    let reaches =
        |x: f64| compare_exact(x, 0.0, "a coefficient, a bound of the polynomial, against zero") != Ordering::Less;
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut take = |s: f64| {
        lo = smaller_exact(
            lo,
            s,
            "places of one hull, the first of which bounds it; a tie changes nothing",
        );
        hi = larger_exact(
            hi,
            s,
            "places of one hull, the last of which bounds it; a tie changes nothing",
        );
    };
    for (i, &a) in values.iter().enumerate() {
        if reaches(a) {
            take(at(i));
            continue;
        }
        for (j, &b) in values.iter().enumerate() {
            if reaches(b) {
                // The segment from (i, a < 0) to (j, b ≥ 0) crosses 0 at the share −a / (b − a) of its way.
                take(at(i) + (at(j) - at(i)) * (-a / (b - a)));
            }
        }
    }
    (lo.is_finite() && hi.is_finite()).then_some((lo, hi))
}

/// The range of t over which the curve piece `segment` may lie within the slab `slab` along the unit direction `d`:
/// the meet of the ranges where d · C − lo ≥ 0 and hi − d · C ≥ 0 ([`clip`] on their coefficients, times the weights of
/// a rational piece, which are positive and do not change the sign). Empty where it nowhere may.
fn clip_to_slab(segment: &Segment<Vec3>, d: Vec3, slab: Range) -> Option<(f64, f64)> {
    let n = segment.degree;
    let mut above = [0.0; SEGMENT_CAPACITY];
    let mut below = [0.0; SEGMENT_CAPACITY];
    for k in 0..=n {
        let (h, w) = (segment.points[k], segment.weights[k]);
        above[k] = h.dot(d) - slab.lo() * w;
        below[k] = slab.hi() * w - h.dot(d);
    }
    let (a0, a1) = clip(&above[..=n])?;
    let (b0, b1) = clip(&below[..=n])?;
    let lo = larger_exact(
        a0,
        b0,
        "starts of two ranges, the later of which starts the meet; a tie changes nothing",
    );
    let hi = smaller_exact(
        a1,
        b1,
        "ends of two ranges, the earlier of which ends the meet; a tie changes nothing",
    );
    (compare_exact(lo, hi, "the ends of a meet of two ranges as computed") != Ordering::Greater).then_some((lo, hi))
}

/// The curve piece `segment` clipped to the patch piece with the box `patch_box` of its points and the oriented box
/// `frame` (steps 1 to 3 of the module), with the box of its points: cut to the meet of the ranges in which it may lie in
/// the slabs of `frame`, grown by `reach`, as long as a clip takes off at least [`CLIP_PROGRESS`] of the interval. Empty
/// where the boxes are apart after a clip or a slab is missed.
///
/// # Preconditions
/// `segment_box` is the box of the points of `segment`, and it meets `patch_box` grown by `reach`.
fn clipped(
    mut segment: Segment<Vec3>,
    mut segment_box: Box3,
    patch_box: &Box3,
    frame: &OrientedBox,
    reach: f64,
) -> Option<(Segment<Vec3>, Box3)> {
    let near = patch_box.expanded(reach);
    loop {
        let (mut lo, mut hi) = (0.0, 1.0);
        for (d, range) in frame.axes().into_iter().zip(frame.ranges()) {
            let (a, b) = clip_to_slab(&segment, d, Range::new(range.lo() - reach, range.hi() + reach))?;
            lo = larger_exact(lo, a, "starts of two ranges, the later of which starts the meet");
            hi = smaller_exact(hi, b, "ends of two ranges, the earlier of which ends the meet");
            if compare_exact(lo, hi, "the ends of a meet of ranges as computed") == Ordering::Greater {
                return None;
            }
        }
        // A range of one parameter (the hull touches a slab in a point) is kept whole: it has no piece to cut to.
        if compare_exact(lo, hi, "the ends of a meet of ranges as computed") == Ordering::Equal {
            return Some((segment, segment_box));
        }
        // The clip keeps an end of the piece where it takes nothing off there: no sliver of rounding.
        let (t0, t1) = (segment.t0, segment.t1);
        let width = t1 - t0;
        let start = if compare_exact(lo, 0.0, "a clip that takes nothing off at the start") == Ordering::Equal {
            t0
        } else {
            t0 + width * lo
        };
        let end = if compare_exact(hi, 1.0, "a clip that takes nothing off at the end") == Ordering::Equal {
            t1
        } else {
            t0 + width * hi
        };
        if compare_exact(start, end, "the ends of a clipped range as computed") != Ordering::Less {
            return Some((segment, segment_box));
        }
        let again = compare_exact(
            1.0 - (hi - lo),
            CLIP_PROGRESS,
            "the share a clip took off against the share for clipping again, a choice of the search",
        ) != Ordering::Less;
        segment = segment.subdivided(start, end);
        segment_box = Box3::from_points(segment.hull());
        if !again {
            return Some((segment, segment_box));
        }
        if !segment_box.intersects(&near) {
            return None;
        }
    }
}

/// A pair of the search: a piece of the curve with the box of its points and a piece of the patch ([`Piece`]), shared
/// by the halves of a curve piece.
///
/// Invariant: `segment_box` is the box of the points of `segment`, and it meets that of the patch piece grown by the
/// reach of the search. Established by [`Patch::approaches_in`], which lays out no other pair.
struct Pair {
    segment: Segment<Vec3>,
    segment_box: Box3,
    patch: Piece,
}

/// A piece of the patch of a search: the patch itself, or the index of a cut of it in the [`Pieces`] of the search.
#[derive(Clone, Copy)]
enum Piece {
    Whole,
    Cut(usize),
}

/// Buffers for the pieces of patches that the search of places cuts ([`Patch::approaches_in`]), reused once no pair
/// holds them and kept by the caller over many searches: a cut writes only the places in use ([`Patch::cut_into`]), so
/// that a split copies a few coefficients, not the capacity of a patch, and a buffer is made once per caller.
///
/// Invariant: `patches`, `boxes` and `holders` are as long; `boxes[k]` encloses `patches[k]`; `holders[k]` counts the
/// pairs of the running search that hold the buffer k; a buffer with none is in `free`. Established by
/// [`Patch::approaches_in`], which frees every buffer when it starts.
///
/// # Cost
/// A patch of about 4.6 KB and its boxes of about 180 bytes per piece held at once by one search, made once.
#[derive(Default)]
pub struct ApproachBuffers {
    patches: Vec<Patch>,
    boxes: Vec<PieceBoxes>,
    holders: Vec<usize>,
    free: Vec<usize>,
}

/// The boxes of a piece of the patch: that of its points, and its oriented box once a curve piece was clipped to it,
/// which the pairs that hold the piece share.
#[derive(Clone, Copy)]
struct PieceBoxes {
    space: Box3,
    frame: Option<OrientedBox>,
}

impl PieceBoxes {
    /// The box of the points of `patch`; its oriented box once it is asked for ([`Pieces::frame`]).
    fn of(patch: &Patch) -> PieceBoxes {
        PieceBoxes {
            space: Box3::from_points(patch.hull()),
            frame: None,
        }
    }
}

/// The pieces of the patch `whole` of one search in the buffers `buffers`.
struct Pieces<'p, 'b> {
    whole: &'p Patch,
    whole_boxes: PieceBoxes,
    buffers: &'b mut ApproachBuffers,
}

impl<'p, 'b> Pieces<'p, 'b> {
    /// The pieces of a search of `whole`, every buffer free.
    fn of(whole: &'p Patch, buffers: &'b mut ApproachBuffers) -> Pieces<'p, 'b> {
        buffers.free.clear();
        buffers.free.extend((0..buffers.patches.len()).rev());
        buffers.holders.iter_mut().for_each(|h| *h = 0);
        Pieces {
            whole,
            whole_boxes: PieceBoxes::of(whole),
            buffers,
        }
    }

    /// The box of the points of the piece `k`.
    fn space(&self, k: Piece) -> Box3 {
        match k {
            Piece::Whole => self.whole_boxes.space,
            Piece::Cut(i) => self.buffers.boxes[i].space,
        }
    }

    /// The oriented box of the piece `k` ([`Patch::oriented_box`]), computed when it is first asked for.
    fn frame(&mut self, k: Piece) -> OrientedBox {
        let (patch, boxes) = match k {
            Piece::Whole => (self.whole, &mut self.whole_boxes),
            Piece::Cut(i) => (&self.buffers.patches[i], &mut self.buffers.boxes[i]),
        };
        *boxes.frame.get_or_insert_with(|| patch.oriented_box())
    }

    /// The patch of the piece `k`.
    fn get(&self, k: Piece) -> &Patch {
        match k {
            Piece::Whole => self.whole,
            Piece::Cut(i) => &self.buffers.patches[i],
        }
    }

    /// The piece `k` cut to `part`, a new piece held once; none where the box of its points, grown by `reach`, is apart
    /// from `other`.
    ///
    /// # Cost
    /// The cut and the box of its points; a copy of a patch only where no buffer is free.
    fn cut_near(&mut self, k: Piece, part: Box2, other: &Box3, reach: f64) -> Option<Piece> {
        let b = &mut *self.buffers;
        let slot = match b.free.pop() {
            Some(slot) => slot,
            None => {
                b.patches.push(*self.whole);
                b.boxes.push(self.whole_boxes);
                b.holders.push(0);
                b.patches.len() - 1
            }
        };
        match k {
            Piece::Whole => self.whole.cut_into(part, &mut b.patches[slot]),
            Piece::Cut(i) if i < slot => {
                let (low, high) = b.patches.split_at_mut(slot);
                low[i].cut_into(part, &mut high[0]);
            }
            Piece::Cut(i) => {
                let (low, high) = b.patches.split_at_mut(i);
                high[0].cut_into(part, &mut low[slot]);
            }
        }
        b.boxes[slot] = PieceBoxes::of(&b.patches[slot]);
        if !b.boxes[slot].space.expanded(reach).intersects(other) {
            b.free.push(slot);
            return None;
        }
        b.holders[slot] = 1;
        Some(Piece::Cut(slot))
    }

    /// The quarters of the piece `k` whose boxes, grown by `reach`, meet `other`, each a new piece held once, in the
    /// order of [`Box2::quarters`].
    ///
    /// # Cost
    /// Two cuts in u, and one in v per quarter of a half whose box meets `other`.
    fn quarters_near(&mut self, k: Piece, other: &Box3, reach: f64) -> [Option<Piece>; 4] {
        let region = self.get(k).region();
        let middle = region.center().x;
        let halves = [
            Box2::new(region.min, Vec2::new(middle, region.max.y)),
            Box2::new(Vec2::new(middle, region.min.y), region.max),
        ]
        .map(|half| self.cut_near(k, half, other, reach));
        // The quarters run fastest in u, so the half of each is that of its place in its row.
        let mut place = 0;
        let quarters = region.quarters().map(|quarter| {
            let half = halves[place % halves.len()];
            place += 1;
            half.and_then(|half| self.cut_near(half, quarter, other, reach))
        });
        halves.into_iter().flatten().for_each(|half| self.release(half));
        quarters
    }

    /// One more pair holds the piece `k`.
    fn hold(&mut self, k: Piece) {
        if let Piece::Cut(i) = k {
            self.buffers.holders[i] += 1;
        }
    }

    /// One pair fewer holds the piece `k`.
    fn release(&mut self, k: Piece) {
        if let Piece::Cut(i) = k {
            self.buffers.holders[i] -= 1;
            if self.buffers.holders[i] == 0 {
                self.buffers.free.push(i);
            }
        }
    }
}

impl Patch {
    /// The places where the curve piece `segment` may come within `reach` of the patch, each with its pieces no larger
    /// than `size` in space, sorted by their ranges of t (see the module). Outside them the curve stays farther than
    /// `reach` from the patch.
    ///
    /// # Parameters
    /// - `segment`: the curve piece, polynomial or rational.
    /// - `reach`: the distance below which the curve counts as near, in mm; e.g. the sum of the deviations of two
    ///   approximations and the tolerance.
    /// - `size`: the largest diagonal of the boxes of both pieces of a place, in mm; how finely places are told apart.
    ///
    /// # Preconditions
    /// `reach` ≥ 0 and `size` > 0, both finite; the range of `segment` and the region of the patch have a width.
    ///
    /// # Cost
    /// Per part of a split its box; per pair whose boxes meet an oriented box of the patch piece and six clips,
    /// O(degree²) each. A split of the patch cuts the coefficients in use into a buffer freed by an earlier pair
    /// ([`ApproachBuffers`], made for the one search), the halves of a curve piece share theirs. About
    /// log₂(length / size) levels per place; at most [`APPROACH_MAX_PAIRS`] pairs. No evaluation of a surface.
    pub fn approaches(&self, segment: &Segment<Vec3>, reach: f64, size: f64) -> Vec<Approach> {
        self.approaches_in(segment, reach, size, &mut ApproachBuffers::default())
    }

    /// [`Patch::approaches`] with the buffers `buffers` for the pieces of the patch, which a caller of many searches
    /// keeps over them ([`ApproachBuffers`]).
    ///
    /// # Preconditions
    /// As for [`Patch::approaches`].
    ///
    /// # Cost
    /// As for [`Patch::approaches`], without making a buffer where one is free.
    pub fn approaches_in(
        &self,
        segment: &Segment<Vec3>,
        reach: f64,
        size: f64,
        buffers: &mut ApproachBuffers,
    ) -> Vec<Approach> {
        assert!(
            reach.is_finite()
                && size.is_finite()
                && compare_exact(reach, 0.0, "a reach as given, checked as the precondition") != Ordering::Less
                && compare_exact(size, 0.0, "a size as given, checked as the precondition") == Ordering::Greater,
            "a search for places needs a finite reach ≥ 0 and size > 0, got {reach} and {size}"
        );
        let mut found = Vec::new();
        let mut pieces = Pieces::of(self, buffers);
        let mut pairs = Vec::new();
        let segment_box = Box3::from_points(segment.hull());
        if segment_box.intersects(&pieces.space(Piece::Whole).expanded(reach)) {
            pairs.push(Pair {
                segment: *segment,
                segment_box,
                patch: Piece::Whole,
            });
        }
        // The pairs made, those that fell away by their boxes among them.
        let mut made = 1;
        let fits = |b: &Box3| {
            compare_exact(
                b.diagonal(),
                size,
                "the size of a piece against the size asked, a bound of the search",
            ) != Ordering::Greater
        };
        while let Some(Pair {
            segment,
            segment_box,
            patch: k,
        }) = pairs.pop()
        {
            let (patch_box, frame) = (pieces.space(k), pieces.frame(k));
            let Some((segment, curve_box)) = clipped(segment, segment_box, &patch_box, &frame, reach) else {
                pieces.release(k);
                continue;
            };
            if (fits(&curve_box) && fits(&patch_box)) || made >= APPROACH_MAX_PAIRS {
                let patch = pieces.get(k);
                let middle = patch.region().center();
                let on_patch = patch.value(middle.x, middle.y);
                let on_curve = segment.value((segment.t0 + segment.t1) / 2.0);
                found.push(Approach {
                    t0: segment.t0,
                    t1: segment.t1,
                    uv: patch.region(),
                    gap: on_curve.dist(on_patch),
                });
                pieces.release(k);
                continue;
            }
            let split_curve = compare_exact(
                curve_box.diagonal(),
                patch_box.diagonal(),
                "the sizes of both pieces, the larger of which is split; on a tie the patch",
            ) == Ordering::Greater;
            if split_curve {
                let middle = (segment.t0 + segment.t1) / 2.0;
                let near = patch_box.expanded(reach);
                for (from, to) in [(middle, segment.t1), (segment.t0, middle)] {
                    let half = segment.subdivided(from, to);
                    let segment_box = Box3::from_points(half.hull());
                    if segment_box.intersects(&near) {
                        pieces.hold(k);
                        pairs.push(Pair {
                            segment: half,
                            segment_box,
                            patch: k,
                        });
                    }
                }
                pieces.release(k);
                made += 2;
            } else {
                let quarters = pieces.quarters_near(k, &curve_box, reach);
                for patch in quarters.into_iter().rev().flatten() {
                    pairs.push(Pair {
                        segment,
                        segment_box: curve_box,
                        patch,
                    });
                }
                pieces.release(k);
                made += 4;
            }
        }
        found.sort_by(|x, y| {
            compare_exact(
                x.t0,
                y.t0,
                "starts of places, ends of pieces of one subdivision, sorted exactly",
            )
            .then(compare_exact(
                x.t1,
                y.t1,
                "ends of places, ends of pieces of one subdivision, sorted exactly",
            ))
            .then(compare_exact(
                x.uv.min.x,
                y.uv.min.x,
                "corners of pieces of one subdivision, sorted exactly",
            ))
            .then(compare_exact(
                x.uv.min.y,
                y.uv.min.y,
                "corners of pieces of one subdivision, sorted exactly",
            ))
        });
        found
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec2;

    use super::*;

    /// The square [0, 1]² of the plane z = 0 as a patch of degree (1, 1) with the parameters (x, y).
    fn square() -> Patch {
        let mut p = Patch::new(1, 1, Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0)), false);
        for (i, j, x) in [
            (0, 0, Vec3::new(0.0, 0.0, 0.0)),
            (1, 0, Vec3::new(1.0, 0.0, 0.0)),
            (0, 1, Vec3::new(0.0, 1.0, 0.0)),
            (1, 1, Vec3::new(1.0, 1.0, 0.0)),
        ] {
            let k = p.index(i, j);
            p.points[k] = x;
        }
        p
    }

    /// A curved patch: the paraboloid z = (x² + y²) / 2 over [−1, 1]², exact as a biquadratic.
    fn bowl() -> Patch {
        let mut p = Patch::new(2, 2, Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0)), false);
        // x = 2s − 1 has the coefficients −1, 0, 1; x² = (2s − 1)² has 1, −1, 1.
        let line = [-1.0, 0.0, 1.0];
        let square = [1.0, -1.0, 1.0];
        for i in 0..=2 {
            for j in 0..=2 {
                let k = p.index(i, j);
                p.points[k] = Vec3::new(line[i], line[j], (square[i] + square[j]) / 2.0);
            }
        }
        p
    }

    /// The places merged where their ranges meet: runs of t.
    fn runs(places: &[Approach]) -> Vec<(f64, f64)> {
        let mut out: Vec<(f64, f64)> = Vec::new();
        for p in places {
            match out.last_mut() {
                Some(last) if p.t0 <= last.1 => last.1 = last.1.max(p.t1),
                _ => out.push((p.t0, p.t1)),
            }
        }
        out
    }

    /// A place over [t0, t1] with no rectangle of its own.
    fn place(t0: f64, t1: f64) -> Approach {
        Approach {
            t0,
            t1,
            uv: Box2::new(Vec2::ZERO, Vec2::ZERO),
            gap: 0.0,
        }
    }

    #[test]
    fn runs_join_the_places_that_meet_the_farthest_end_before_them() {
        // A long place, one inside it, one that starts where the long one ends, then a gap, then one alone.
        let places = [place(0.0, 3.0), place(1.0, 1.5), place(3.0, 4.0), place(5.0, 6.0)];
        let runs = Approach::runs(&places);
        assert_eq!(runs.len(), 2);
        assert_eq!(runs[0], &places[..3]);
        assert_eq!(runs[1], &places[3..]);
        // The second place ends before the third starts: still one run, by the end of the first.
        let places = [place(0.0, 3.0), place(1.0, 1.5), place(2.0, 2.5)];
        assert_eq!(Approach::runs(&places).len(), 1);
        // Places that only follow each other with gaps are runs each; none, none.
        let places = [place(0.0, 1.0), place(2.0, 3.0)];
        assert_eq!(Approach::runs(&places).len(), 2);
        assert!(Approach::runs(&[]).is_empty());
    }

    #[test]
    fn a_clip_keeps_where_the_hull_reaches_zero() {
        assert_eq!(clip(&[1.0, 2.0]), Some((0.0, 1.0)));
        assert_eq!(clip(&[-1.0, -2.0, -0.5]), None);
        // From −1 at 0 to 1 at 1: the line crosses at 1/2.
        assert_eq!(clip(&[-1.0, 1.0]), Some((0.5, 1.0)));
        // −1, 3, −1: the hull reaches 0 from 1/8 to 7/8.
        let (lo, hi) = clip(&[-1.0, 3.0, -1.0]).expect("reaches");
        assert!((lo - 0.125).abs() < 1e-15 && (hi - 0.875).abs() < 1e-15);
    }

    #[test]
    fn a_line_through_a_square_has_one_small_place_at_the_crossing() {
        // From (0.3, 0.4, −1) to (0.5, 0.6, 1) over t ∈ [2, 4]: it crosses z = 0 at t = 3, (0.4, 0.5).
        let line = Segment::polynomial(2.0, 4.0, &[Vec3::new(0.3, 0.4, -1.0), Vec3::new(0.5, 0.6, 1.0)]);
        let places = square().approaches(&line, 1e-6, 1e-3);
        assert!(!places.is_empty());
        assert_eq!(runs(&places).len(), 1);
        for p in &places {
            assert!(p.t0 <= 3.0 + 1e-6 && p.t1 >= 3.0 - 1e-6, "{p:?}");
            assert!(p.uv.expanded(1e-3).contains(Vec2::new(0.4, 0.5)), "{p:?}");
            assert!(p.gap < 2e-3, "{p:?}");
        }
        // Beside the square it comes nowhere near.
        let beside = Segment::polynomial(2.0, 4.0, &[Vec3::new(1.5, 0.4, -1.0), Vec3::new(1.7, 0.6, 1.0)]);
        assert!(square().approaches(&beside, 1e-6, 1e-3).is_empty());
    }

    #[test]
    fn a_flat_crossing_is_a_run_as_wide_as_the_reach_over_the_slope() {
        // Rising by 10⁻⁴ over 1 along x, crossing z = 0 at x = 0.5: within the reach 10⁻⁵ of the square from 0.4 to
        // 0.6, and the places cover the crossing and lie within that band.
        let slope = 1e-4;
        let reach = 1e-5;
        let line = Segment::polynomial(
            0.0,
            1.0,
            &[Vec3::new(0.0, 0.5, -slope / 2.0), Vec3::new(1.0, 0.5, slope / 2.0)],
        );
        let places = square().approaches(&line, reach, 0.05);
        let r = runs(&places);
        assert_eq!(r.len(), 1, "{places:?}");
        let (lo, hi) = r[0];
        assert!(lo <= 0.4 + 1e-9 && hi >= 0.6 - 1e-9, "{r:?}");
        assert!(lo >= 0.4 - 0.05 - 1e-9 && hi <= 0.6 + 0.05 + 1e-9, "{r:?}");
        // The same line, lifted by twice the reach above the square everywhere: no place.
        let lifted = Segment::polynomial(
            0.0,
            1.0,
            &[
                Vec3::new(0.0, 0.5, 2.0 * reach + slope),
                Vec3::new(1.0, 0.5, 2.0 * reach + slope),
            ],
        );
        assert!(square().approaches(&lifted, reach, 0.05).is_empty());
    }

    #[test]
    fn a_tangential_near_miss_is_a_place_within_the_reach_and_none_beyond() {
        // The line x ↦ (x, 0, −g) under the bowl z = (x² + y²) / 2 comes nearest at x = 0, g below its lowest point.
        let under = |g: f64| Segment::polynomial(-1.0, 1.0, &[Vec3::new(-1.0, 0.0, -g), Vec3::new(1.0, 0.0, -g)]);
        let near = bowl().approaches(&under(1e-6), 1e-5, 1e-2);
        assert_eq!(runs(&near).len(), 1);
        assert!(near.iter().any(|p| p.t0 <= 0.0 && p.t1 >= 0.0));
        assert!(bowl().approaches(&under(1e-4), 1e-5, 1e-2).is_empty());
    }

    #[test]
    fn a_curve_that_crosses_a_patch_three_times_has_three_runs() {
        // z = 4 (x − 0.2)(x − 0.5)(x − 0.8) along y = 0.5, a cubic in x ∈ [0, 1]: it crosses z = 0 at 0.2, 0.5, 0.8.
        let f = |x: f64| 4.0 * (x - 0.2) * (x - 0.5) * (x - 0.8);
        // The power form a + b x + c x² + d x³ in Bernstein form: a, a + b/3, a + 2b/3 + c/3, f(1).
        let (a, b, c) = (f(0.0), 4.0 * (0.1 + 0.16 + 0.4), -4.0 * (0.2 + 0.5 + 0.8));
        let z = [a, a + b / 3.0, a + 2.0 * b / 3.0 + c / 3.0, f(1.0)];
        let points: Vec<Vec3> = (0..4).map(|k| Vec3::new(k as f64 / 3.0, 0.5, z[k])).collect();
        let curve = Segment::polynomial(0.0, 1.0, &points);
        for x in [0.0, 0.3, 0.7, 1.0] {
            assert!((curve.value(x).z - f(x)).abs() < 1e-14);
        }
        let places = square().approaches(&curve, 1e-7, 1e-3);
        let r = runs(&places);
        assert_eq!(r.len(), 3, "{r:?}");
        for ((lo, hi), root) in r.iter().zip([0.2, 0.5, 0.8]) {
            assert!(*lo <= root + 1e-9 && *hi >= root - 1e-9, "{r:?}");
        }
    }

    /// The places of the search by its definition (the module), every pair laid out before its boxes are tested, the
    /// quarters of a patch cut from it one by one, and every box computed where it is asked for: the general case of
    /// [`Patch::approaches`], with the pairs in the same order, so that the limit of the pairs meets both alike.
    fn places_by_definition(patch: &Patch, segment: &Segment<Vec3>, reach: f64, size: f64) -> Vec<Approach> {
        let mut found = Vec::new();
        let mut pairs = vec![(*segment, *patch)];
        let mut made = 1;
        while let Some((segment, patch)) = pairs.pop() {
            let (segment_box, patch_box) = (Box3::from_points(segment.hull()), Box3::from_points(patch.hull()));
            if !segment_box.intersects(&patch_box.expanded(reach)) {
                continue;
            }
            let frame = patch.oriented_box();
            let Some((segment, segment_box)) = clipped(segment, segment_box, &patch_box, &frame, reach) else {
                continue;
            };
            let middle = (segment.t0 + segment.t1) / 2.0;
            let fits = segment_box.diagonal() <= size && patch_box.diagonal() <= size;
            if fits || made >= APPROACH_MAX_PAIRS {
                let uv = patch.region();
                let on_patch = patch.derivatives_at(uv.center().x, uv.center().y).0;
                found.push(Approach {
                    t0: segment.t0,
                    t1: segment.t1,
                    uv,
                    gap: segment.value(middle).dist(on_patch),
                });
            } else if segment_box.diagonal() > patch_box.diagonal() {
                pairs.push((segment.subdivided(middle, segment.t1), patch));
                pairs.push((segment.subdivided(segment.t0, middle), patch));
                made += 2;
            } else {
                let quarters = patch.region().quarters().into_iter().rev();
                pairs.extend(quarters.map(|quarter| (segment, patch.subdivided(quarter))));
                made += 4;
            }
        }
        let key = |p: &Approach| [p.t0, p.t1, p.uv.min.x, p.uv.min.y];
        found.sort_by(|x, y| key(x).partial_cmp(&key(y)).expect("the places are numbers"));
        found
    }

    #[test]
    fn the_places_are_those_of_the_search_that_lays_out_every_pair() {
        // Curves that cross, touch and run along a patch, a plane and a curved one, polynomial and rational; the line in
        // the plane has more places of the smallest size than the limit of the pairs lets through.
        let mut heavy = bowl();
        heavy.rational = true;
        for k in 0..9 {
            let weight = 1.0 + 0.25 * (k % 3) as f64;
            heavy.points[k] = heavy.points[k] * weight;
            heavy.weights[k] = weight;
        }
        let line = |a: Vec3, b: Vec3| Segment::polynomial(0.0, 2.0, &[a, b]);
        let bend = [
            Vec3::new(-0.8, -0.7, 0.9),
            Vec3::new(0.1, 0.4, -0.9),
            Vec3::new(0.2, -0.3, 0.6),
            Vec3::new(0.7, 0.8, 0.2),
        ];
        let curves = [
            line(Vec3::new(0.3, 0.4, -1.0), Vec3::new(0.5, 0.6, 1.0)),
            line(Vec3::new(0.0, 0.5, -5e-5), Vec3::new(1.0, 0.5, 5e-5)),
            line(Vec3::new(-1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)),
            Segment::polynomial(-1.0, 1.0, &bend),
        ];
        let mut places = 0;
        for patch in [square(), bowl(), heavy] {
            for curve in &curves {
                for (reach, size) in [(1e-6, 1e-3), (1e-4, 0.02), (0.05, 0.3)] {
                    let found = patch.approaches(curve, reach, size);
                    assert_eq!(
                        found,
                        places_by_definition(&patch, curve, reach, size),
                        "{reach} {size}"
                    );
                    places += found.len();
                }
            }
        }
        assert!(places > 100, "the curves come near the patches, {places} places");
    }

    #[test]
    fn searches_that_share_their_buffers_find_what_each_finds_alone() {
        // The general case: each search with buffers of its own. Kept buffers, reused by the next search, change
        // nothing, also where a later search splits the patch more often than an earlier one.
        let cross = Segment::polynomial(2.0, 4.0, &[Vec3::new(0.3, 0.4, -1.0), Vec3::new(0.5, 0.6, 1.0)]);
        let flat = Segment::polynomial(0.0, 1.0, &[Vec3::new(0.0, 0.5, -5e-5), Vec3::new(1.0, 0.5, 5e-5)]);
        let mut buffers = ApproachBuffers::default();
        for (segment, reach, size) in [(&cross, 1e-6, 1e-3), (&flat, 1e-5, 0.05), (&cross, 1e-6, 1e-4)] {
            let alone = square().approaches(segment, reach, size);
            assert!(!alone.is_empty());
            assert_eq!(square().approaches_in(segment, reach, size, &mut buffers), alone);
        }
    }

    #[test]
    fn a_rational_arc_is_clipped_like_its_points() {
        // The quarter circle of radius 1 about (0.5, 0.5, −0.5) in the plane y = 0.5, from (1.5, 0.5, −0.5) to
        // (0.5, 0.5, 0.5), rational of degree 2: it crosses z = 0 at the angle π/6, x = 0.5 + cos(π/6).
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let mut arc = Segment::<Vec3>::empty(2, 0.0, 1.0, true);
        for (k, (x, weight)) in [
            (Vec3::new(1.5, 0.5, -0.5), 1.0),
            (Vec3::new(1.5, 0.5, 0.5), w),
            (Vec3::new(0.5, 0.5, 0.5), 1.0),
        ]
        .into_iter()
        .enumerate()
        {
            arc.points[k] = x * weight;
            arc.weights[k] = weight;
        }
        let mut wide = square();
        for k in 0..4 {
            wide.points[k] = wide.points[k] * 2.0;
        }
        wide.region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(2.0, 2.0));
        let places = wide.approaches(&arc, 1e-7, 1e-4);
        assert_eq!(runs(&places).len(), 1);
        for p in &places {
            let x = arc.value((p.t0 + p.t1) / 2.0);
            assert!(
                x.z.abs() < 1e-3 && (x.x - (0.5 + pm_numerics::sqrt(0.75))).abs() < 1e-3,
                "{x:?}"
            );
        }
    }
}
