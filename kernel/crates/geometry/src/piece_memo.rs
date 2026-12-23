//! What a surface keeps of the pieces of its parameter range for the searches by subdivision.
//!
//! The intersections of curves and of surfaces with a surface split its parameter range into pieces (the nodes of a
//! bounding volume hierarchy) and enclose each piece once, by the enclosures of the exact surface
//! ([`SurfaceEval::first_order_enclosures`]) and by an approximation of it ([`Surface::approximate`]). Every search of
//! a surface over the same range splits it in the same pieces, so the many questions about one face (each edge of its
//! neighbours against it) met the same pieces and enclosed each anew, from the root of the whole face down, at a
//! cost of up to milliseconds per piece for a NURBS surface of a fill. A surface keeps the enclosures of the pieces
//! that were asked of it, per piece, until it is dropped. A projection onto a surface asks likewise for the boxes of all
//! its spans over a range ([`SurfaceEval::span_boxes`]), the same for every point it projects onto one face: a surface
//! keeps them per range.

use std::sync::Arc;

use pm_cache::KeyedCache;
use pm_numerics::{Box2, Box3};

use crate::approximation::KeptApproximation;
use crate::eval::FirstOrderEnclosures;
use crate::offset_surface::{FormBounds, Variation};

/// The most enclosures a surface keeps, and the most bounds of chords: 16,384, about 3.6 MB and 5.2 MB. The searches of
/// one surface go through its pieces from the root down again and again, one question after the other, so a memo that
/// holds only a part of them answers few: it has to hold all. A fill with the walls of a hollow about it is asked for
/// about ten thousand pieces.
pub(crate) const PIECE_MEMO_ENCLOSURES: usize = 16_384;

/// The control points of a bicubic patch, the most frequent one.
const BICUBIC_PLACES: usize = 16;

/// The most control points of the approximations a surface keeps: those of as many bicubic patches as it keeps
/// enclosures, about 10 MB with what is kept beside them. Patches of higher degrees are kept in smaller number
/// ([`patches_kept`]).
const PIECE_MEMO_PLACES: usize = PIECE_MEMO_ENCLOSURES * BICUBIC_PLACES;

/// The most approximations a surface keeps whose patches have `places` control points: as many as
/// [`PIECE_MEMO_PLACES`] holds, at most as many as of bicubic ones (what is kept beside the points is as large for a
/// smaller patch, and for a piece without an approximation).
fn patches_kept(places: usize) -> usize {
    PIECE_MEMO_PLACES / places.max(BICUBIC_PLACES)
}

/// The most ranges a surface keeps the boxes of its spans for: 64, about 5 MB for a surface of 40 × 40 spans (48 bytes
/// per box). The ranges a surface is projected onto over are those of its faces and those the searches grow about them,
/// a few per face.
pub(crate) const PIECE_MEMO_RANGES: usize = 64;

/// The enclosures and the approximations of the pieces of one surface that were asked for, by the parameter range of
/// the piece, and the boxes of its spans by the range they were asked over.
///
/// Invariant: an entry is what the surface computes for its piece, so a lookup gives the value a computation would;
/// the memo is no part of the definition of the surface (equal surfaces are equal with different memos). Established
/// by [`Self::piece`], which keeps only what its `build` gives, and by
/// the owner, which makes its memo with its definition and keeps none beyond it.
///
/// # Cost
/// Four locks and maps, initially empty. Per piece about 220 bytes for first order enclosures, 320 for chord
/// bounds and 400 for an approximation besides the places of its patch; per range 48 bytes per span area. Each
/// enclosure map keeps up to [`PIECE_MEMO_ENCLOSURES`] pieces, the patches up to [`patches_kept`], the boxes of the
/// spans up to [`PIECE_MEMO_RANGES`] ranges. A lookup is a read lock and O(log n).
#[derive(Clone, Debug, Default)]
pub(crate) struct PieceMemo {
    enclosures: KeyedCache<[i64; 4], FirstOrderEnclosures>,
    chords: KeyedCache<[i64; 4], Option<(FormBounds, Variation)>>,
    patches: KeyedCache<[i64; 4], Option<Arc<KeptApproximation>>>,
    span_boxes: KeyedCache<[i64; 4], Vec<Box3>>,
}

impl PieceMemo {
    /// Keep a bounded number of exact rectangles. `build` depends only on the owning Surface and the rectangle.
    fn piece<T: Clone>(entries: &KeyedCache<[i64; 4], T>, limit: usize, region: Box2, build: impl FnOnce() -> T) -> T {
        let key = region.total_order_key();
        if let Some(kept) = entries.get(key) {
            return kept;
        }
        let built = build();
        if entries.len() < limit {
            return entries.get_or_build(key, || built);
        }
        built
    }

    /// The metric and curvature bounds for chords in `region`. Neither the offset radius nor the pair budget
    /// enters the bounds, so every member of the family uses the same entry.
    pub(crate) fn chords(
        &self,
        region: Box2,
        build: impl FnOnce() -> Option<(FormBounds, Variation)>,
    ) -> Option<(FormBounds, Variation)> {
        Self::piece(&self.chords, PIECE_MEMO_ENCLOSURES, region, build)
    }

    /// The enclosures of the piece `region`, from the memo or as `build` gives them, which are then kept while the
    /// memo has room.
    ///
    /// # Preconditions
    /// `build` depends only on the surface that owns the memo and on `region`.
    ///
    /// # Cost
    /// A lookup; on a miss `build` and a write lock.
    pub(crate) fn enclosures(
        &self,
        region: Box2,
        build: impl FnOnce() -> FirstOrderEnclosures,
    ) -> FirstOrderEnclosures {
        Self::piece(&self.enclosures, PIECE_MEMO_ENCLOSURES, region, build)
    }

    /// The approximation over the piece `region` (empty where the surface has none), from the memo or as `build` gives
    /// it, which is then kept while the memo has room.
    ///
    /// # Preconditions
    /// `build` depends only on the surface that owns the memo and on `region`.
    ///
    /// # Cost
    /// A lookup; on a miss `build` and a write lock.
    pub(crate) fn approximation(
        &self,
        region: Box2,
        build: impl FnOnce() -> Option<Arc<KeptApproximation>>,
    ) -> Option<Arc<KeptApproximation>> {
        let key = region.total_order_key();
        if let Some(kept) = self.patches.get(key) {
            return kept;
        }
        let built = build();
        let places = built.as_ref().map_or(0, |approximation| approximation.places());
        if self.patches.len() < patches_kept(places) {
            return self.patches.get_or_build(key, || built);
        }
        built
    }

    /// The boxes of the span areas of `region`, from the memo or as `build` gives them, which are then kept while the
    /// memo has room.
    ///
    /// # Preconditions
    /// `build` depends only on the surface that owns the memo and on `region`.
    ///
    /// # Cost
    /// A lookup and a copy of the boxes; on a miss `build` and a write lock.
    pub(crate) fn span_boxes(&self, region: Box2, build: impl FnOnce() -> Vec<Box3>) -> Vec<Box3> {
        Self::piece(&self.span_boxes, PIECE_MEMO_RANGES, region, build)
    }
}

/// A memo is no part of the definition of its surface: any two are equal.
impl PartialEq for PieceMemo {
    fn eq(&self, _: &PieceMemo) -> bool {
        true
    }
}

#[cfg(test)]
mod tests {
    use std::cell::Cell;
    use std::sync::Arc;

    use pm_numerics::{Vec2, Vec3};

    use super::*;
    use crate::approximation::Approximation;
    use crate::bernstein::PATCH_CAPACITY;
    use crate::eval::{SurfaceEval, each_enclosure};
    use crate::knots::KnotVector;
    use crate::nurbs_surface::NurbsSurface;
    use crate::offset_surface::OffsetSurface;
    use crate::surface::Surface;
    use crate::test_support::same_first_order_enclosures;

    fn region(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
        Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
    }

    /// A bicubic wave over [0, 1]² with a knot in the middle of u.
    fn wave() -> Surface {
        let clamped = |inner: &[f64]| {
            let mut k = vec![0.0; 4];
            k.extend_from_slice(inner);
            k.extend([1.0; 4]);
            Arc::new(KnotVector::new(3, k, false).expect("valid knots"))
        };
        let mut points = Vec::new();
        for i in 0..5 {
            for j in 0..4 {
                points.push(Vec3::new(
                    i as f64 * 0.75,
                    j as f64 * 0.6,
                    0.3 * ((i * 7 + j * 3) % 5) as f64 - 0.4,
                ));
            }
        }
        Surface::Nurbs(Arc::new(
            NurbsSurface::new(clamped(&[0.5]), clamped(&[]), points, Vec::new()).expect("a regular wave"),
        ))
    }

    /// The patch of an approximation as its points and bounds, to compare two of them.
    fn shape(a: Option<Approximation>) -> Option<(Vec<Vec3>, f64, f64)> {
        a.map(|a| (a.patch.hull().collect(), a.deviation.position.value(), a.least_normal))
    }

    #[test]
    fn chord_bounds_are_shared_across_radii_and_keyed_by_the_exact_region() {
        let wave = wave();
        let memo = wave.piece_memo().unwrap();
        let r = region(0.0, 0.25, 0.0, 0.25);
        let mut next = r;
        next.max.x = next.max.x.next_up();
        for d in [0.01, 1.0] {
            wave.has_normal_reach(r, d, 1);
            assert_eq!(memo.chords.len(), 1);
        }
        wave.has_normal_reach(next, 0.01, 1);
        assert_eq!(memo.chords.len(), 2);
    }

    #[test]
    fn a_piece_is_built_once_and_every_asking_gets_what_a_surface_without_a_memo_gives() {
        let builds = Cell::new(0);
        let memo = PieceMemo::default();
        let wave = wave();
        let piece = region(0.0, 0.5, 0.0, 1.0);
        let asked = |memo: &PieceMemo, piece: Box2| {
            memo.enclosures(piece, || {
                builds.set(builds.get() + 1);
                each_enclosure(&wave, piece)
            })
        };
        let first = asked(&memo, piece);
        assert_eq!(asked(&memo, piece), first);
        assert_eq!(builds.get(), 1, "the second asking is a lookup");
        asked(&memo, region(0.5, 1.0, 0.0, 1.0));
        assert_eq!(builds.get(), 2, "another piece is built");
        assert!(same_first_order_enclosures(&first, &each_enclosure(&wave, piece)));
        // The surface answers the same through its memo as the types answer, asked again and after other pieces.
        for p in [piece, region(0.0, 0.25, 0.0, 0.5), piece] {
            assert!(same_first_order_enclosures(
                &wave.first_order_enclosures(p),
                &each_enclosure(&wave, p)
            ));
            let (once, again) = (wave.approximate(p), wave.approximate(p));
            assert_eq!(shape(once), shape(again));
        }
    }

    #[test]
    fn the_boxes_of_the_spans_are_built_once_per_range_and_are_those_of_the_type() {
        let Surface::Nurbs(nurbs) = wave() else {
            unreachable!("the wave is a NURBS surface")
        };
        let wave = Surface::Nurbs(nurbs.clone());
        let offset = Surface::Offset(Arc::new(
            OffsetSurface::on(wave.clone(), 0.1).expect("a NURBS surface carries an offset"),
        ));
        for range in [region(0.0, 1.0, 0.0, 1.0), region(0.1, 0.6, 0.0, 0.5)] {
            // The knot in the middle of u parts both ranges into two span areas.
            let boxes = wave.span_boxes(range);
            assert_eq!(boxes, nurbs.span_boxes(range));
            assert_eq!(boxes.len(), 2);
            assert_eq!(wave.span_boxes(range), boxes, "asked again");
            let areas: Vec<Box3> = offset
                .span_regions(range)
                .map(|area| offset.bounding_box(area))
                .collect();
            assert_eq!(offset.span_boxes(range), areas);
            assert_eq!(offset.span_boxes(range), areas, "asked again");
        }
        let memo = wave.piece_memo().expect("a NURBS surface keeps what was asked of it");
        assert_eq!(memo.span_boxes.len(), 2, "an entry per range");
        memo.span_boxes(region(0.0, 1.0, 0.0, 1.0), || {
            unreachable!("the boxes of this range are kept")
        });
    }

    #[test]
    fn an_offset_surface_and_its_clones_share_what_was_asked() {
        let offset = Surface::Offset(Arc::new(
            OffsetSurface::on(wave(), 0.1).expect("a NURBS surface carries an offset"),
        ));
        let piece = region(0.1, 0.2, 0.1, 0.2);
        let first = shape(offset.approximate(piece));
        assert!(first.is_some());
        assert_eq!(shape(offset.clone().approximate(piece)), first);
        // The memo is no part of the definition: the surface equals one that never was asked.
        let fresh = Surface::Offset(Arc::new(
            OffsetSurface::on(wave(), 0.1).expect("a NURBS surface carries an offset"),
        ));
        assert_eq!(offset, fresh);
        assert_eq!(shape(fresh.approximate(piece)), first);
    }

    #[test]
    fn a_memo_keeps_no_more_than_its_bounds() {
        let memo = PieceMemo::default();
        let wave = wave();
        let builds = Cell::new(0);
        for k in 0..PIECE_MEMO_ENCLOSURES + 10 {
            let lo = k as f64 * 1e-6;
            memo.enclosures(region(lo, lo + 0.1, 0.0, 0.1), || {
                builds.set(builds.get() + 1);
                each_enclosure(&wave, region(0.0, 0.1, 0.0, 0.1))
            });
        }
        assert_eq!(memo.enclosures.len(), PIECE_MEMO_ENCLOSURES);
        // A piece that found no room is built each time it is asked; one that has its room is not.
        let late = region(1.0, 1.1, 0.0, 0.1);
        memo.enclosures(late, || {
            builds.set(builds.get() + 1);
            each_enclosure(&wave, region(0.0, 0.1, 0.0, 0.1))
        });
        let before = builds.get();
        memo.enclosures(late, || {
            builds.set(builds.get() + 1);
            each_enclosure(&wave, region(0.0, 0.1, 0.0, 0.1))
        });
        assert_eq!(builds.get(), before + 1);
        let early = region(0.0, 0.1, 0.0, 0.1);
        memo.enclosures(early, || unreachable!("the first pieces are kept"));
    }

    #[test]
    fn the_searches_share_an_approximation_with_the_memo_and_it_is_what_it_was_made_of() {
        let line = |ends: [f64; 2]| {
            Arc::new(KnotVector::new(1, vec![ends[0], ends[0], ends[1], ends[1]], false).expect("knots"))
        };
        let points = vec![Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(1.0, 1.0, 0.5)];
        let rational = NurbsSurface::new(line([0.0, 1.0]), line([0.0, 1.0]), points, vec![1.0, 2.0, 1.0, 3.0]);
        for surface in [wave(), Surface::Nurbs(Arc::new(rational.expect("a regular patch")))] {
            let piece = region(0.0, 0.25, 0.0, 0.5);
            let (one, other) = (surface.kept_approximation(piece), surface.kept_approximation(piece));
            let (one, other) = (one.expect("a patch"), other.expect("a patch"));
            assert!(Arc::ptr_eq(&one, &other), "asked again");
            let whole = one.approximation();
            assert_eq!(shape(surface.approximate(piece)), shape(Some(whole)));
            assert_eq!((one.region(), one.places()), (piece, whole.patch.hull().count()));
            assert_eq!(one.patch_box(), Box3::from_points(whole.patch.hull()));
            assert_eq!(one.oriented_box(), whole.patch.oriented_box());
            assert_eq!(one.derivative_bounds(), whole.patch.derivative_bounds());
            assert_eq!(
                (one.deviation(), one.normal_cone()),
                (whole.deviation, whole.normal_cone)
            );
            let along = Vec3::new(0.3, -0.7, 0.6);
            assert_eq!(one.extent_along(along), whole.patch.extent_along(along));
        }
    }

    #[test]
    fn patches_of_a_higher_degree_are_kept_in_smaller_number() {
        assert_eq!(patches_kept(BICUBIC_PLACES), PIECE_MEMO_ENCLOSURES);
        // A piece without an approximation and a bilinear patch take what is kept beside the points of a patch.
        assert_eq!(patches_kept(0), PIECE_MEMO_ENCLOSURES);
        assert_eq!(patches_kept(4), PIECE_MEMO_ENCLOSURES);
        for places in [36, 100, PATCH_CAPACITY] {
            let most = patches_kept(places);
            assert!(most * places <= PIECE_MEMO_PLACES && (most + 1) * places > PIECE_MEMO_PLACES);
        }
        // Beyond the most an approximation is built each time it is asked.
        let memo = PieceMemo::default();
        let wave = wave();
        let approximation = wave.kept_approximation(region(0.0, 0.1, 0.0, 0.1));
        let most = patches_kept(approximation.as_ref().expect("a wave has patches").places());
        for k in 0..most + 10 {
            let lo = k as f64 * 1e-6;
            memo.approximation(region(lo, lo + 0.1, 0.0, 0.1), || approximation.clone());
        }
        assert_eq!(memo.patches.len(), most);
    }
}
