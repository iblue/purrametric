//! A surface enclosed for the question whether it lies apart from others ([`EnclosedSurface`]): the boxes of the nodes
//! of the tree with which the intersections search it ([`crate::patch_tree`]), kept from one other surface to the
//! next. For many pairs of the same surfaces most of which lie apart, e.g. the walls of a solid against its faces: an
//! intersection builds the trees of both surfaces anew and answers what the boxes leave open as well. Curves are asked
//! alike, e.g. the edges of a solid against its faces.

use std::cmp::Ordering;

use pm_geometry::{Curve, CurveEval, Surface, SurfaceEval};
use pm_numerics::{Box2, LowerBound, MIN_FEATURE_FACTOR, Range, UpperBound, compare_exact, is_sliver};

use crate::curve_surface::{CURVE_PIECE_MAX_HALVINGS, PATCH_WAY_MAX_PAIRS};
use crate::patch_tree::{ImageBoxes, NodeBounds, Tree};

/// The most pairs of nodes [`EnclosedSurface::is_apart_from`] lays out before it leaves the question open: 4,096. Two
/// surfaces apart by g are parted by nodes of about that size times the radius of curvature, rooted, a few hundred
/// pairs for walls of a millimetre along a part of a hundred; more pairs mean surfaces that meet or nearly do, for
/// which the search of their intersection is the better place. The same order as the pairs of a curve and a surface in
/// their intersection on patches.
const APART_MAX_PAIRS: usize = 4096;

/// The most splits of either partner on the way to a pair of a part of a curve and a node
/// ([`EnclosedSurface::is_apart_from_curve`]): 48. The parameters of the surface and that of the curve share them, so
/// each is halved about 16 times, down to the length of the finest piece of a curve in its intersection with a surface
/// ([`CURVE_PIECE_MAX_HALVINGS`]).
const CURVE_MAX_SPLITS: usize = 3 * CURVE_PIECE_MAX_HALVINGS;

/// The most pairs of a part of a curve and a node ([`EnclosedSurface::is_apart_from_curve`]): 512, an eighth of those
/// of their intersection ([`PATCH_WAY_MAX_PAIRS`]). A curve that comes near the surface at one end only needs a few
/// pairs per level; one that needs more runs along the surface or meets it, which the intersection has to decide
/// anyway, so that the pairs tried before it are lost.
const CURVE_MAX_PAIRS: usize = PATCH_WAY_MAX_PAIRS / 8;

/// A surface over a range of its parameters with its tree of boxes (see the module).
///
/// # Cost
/// Per node visited so far its enclosures, about 600 bytes, and its patch where it has one, about 4.7 KB.
pub struct EnclosedSurface<'s> {
    /// The tree over the part of the range in the domain of the surface, empty where that has no width.
    tree: Option<Tree<'s>>,
    /// For an offset, the tree belongs to the base. Its boxes and normal cones enclose the requested member.
    distance: Option<f64>,
}

/// The part of a Surface that one search asks about, by a query that proves a parameter rectangle outside it, with the
/// answers by node: a node can meet many nodes of the opposite tree. For one traversal; the tree persists across calls,
/// but the trim and the tolerance may change.
struct Trim<F> {
    outside: F,
    answers: Vec<Option<bool>>,
}

impl<F: FnMut(Box2) -> bool> Trim<F> {
    fn new(outside: F) -> Self {
        Self {
            outside,
            answers: Vec::new(),
        }
    }

    /// Whether the node `i` is already known to lie outside. Asks nothing.
    fn discarded(&self, i: usize) -> bool {
        self.answers.get(i).copied().flatten().unwrap_or(false)
    }

    /// Whether the node `i` with the rectangle `piece` lies outside. Asks once per node.
    fn discards(&mut self, i: usize, piece: Box2) -> bool {
        if i >= self.answers.len() {
            self.answers.resize(i + 1, None);
        }
        *self.answers[i].get_or_insert_with(|| (self.outside)(piece))
    }
}

impl<'s> EnclosedSurface<'s> {
    /// `surface` over the part of `range` in its domain. Nothing is enclosed yet.
    ///
    /// # Parameters
    /// - `surface`: the surface.
    /// - `range`: the part of its parameter plane asked about.
    ///
    /// # Returns
    /// The surface, to be asked about others.
    ///
    /// # Preconditions
    /// `range` is finite and not empty.
    ///
    /// # Cost
    /// The domain of the surface over `range`.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::EnclosedSurface;
    /// use pm_geometry::{Frame, Plane, Sphere, Surface};
    /// use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// // The plane z = 0 and a sphere of radius 1 about (0, 0, 2), apart by 1; about (0, 0, 0.5) it crosses the plane.
    /// let frame = |origin| Frame::new(origin, Vec3::Z, Vec3::X).expect("not parallel");
    /// let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO)));
    /// let square = Box2::new(Vec2::new(-3.0, -3.0), Vec2::new(3.0, 3.0));
    /// let whole = Box2::new(Vec2::new(0.0, -1.5), Vec2::new(std::f64::consts::TAU, 1.5));
    /// for (height, apart) in [(2.0, true), (0.5, false)] {
    ///     let sphere = Surface::Sphere(Sphere::new(frame(Vec3::new(0.0, 0.0, height)), 1.0));
    ///     let mut a = EnclosedSurface::new(&plane, square);
    ///     let mut b = EnclosedSurface::new(&sphere, whole);
    ///     assert_eq!(a.is_apart_from(&mut b, LINEAR_RESOLUTION), apart);
    /// }
    /// ```
    pub fn new(surface: &'s Surface, range: Box2) -> EnclosedSurface<'s> {
        let held = surface.domain(range).range;
        let whole = held.is_finite() && !held.is_empty();
        let (base, distance) = match surface {
            Surface::Offset(offset) => (offset.base(), Some(offset.distance())),
            _ => (surface, None),
        };
        EnclosedSurface {
            tree: whole.then(|| Tree::of(base, held)),
            distance,
        }
    }

    /// Whether the surfaces are proven to lie apart by more than `tol` over their ranges: pairs of nodes of both trees,
    /// from their roots, the last laid out first. Discard a pair if the gap along any separating axis exceeds `tol`.
    /// Where the projection of the control hulls leaves contact open, refresh inherited patches before splitting the
    /// larger box. On a common base the normal reach of the joint rectangle gives another lower bound on the gap
    /// between the two members of the family.
    ///
    /// # Parameters
    /// - `other`: the other surface.
    /// - `tol`: the distance up to which surfaces count as meeting.
    ///
    /// # Returns
    /// True where the lower bound is greater than `tol` for all pairs. False leaves contact possible,
    /// including when a subdivision reaches its limit without a proof.
    ///
    /// # Preconditions
    /// `tol` > 0 and finite.
    ///
    /// # Cost
    /// Per new node its enclosures. Per pair a box test, up to four oriented box tests and one direct projection
    /// per patch. At most [`APART_MAX_PAIRS`] pairs. An offset uses the base tree and projects the normal cone onto the
    /// axes of its boxes per pair. For a common base at most one [`Surface::has_normal_reach`] with the same
    /// pair limit if the boxes leave the question open.
    pub fn is_apart_from(&mut self, other: &mut EnclosedSurface<'_>, tol: f64) -> bool {
        self.boxes_apart_on(other, tol, |_| false, |_| false) || self.family_apart(other, tol)
    }

    /// Whether the parts of two Surfaces inside their trims lie more than `tol` apart, for trims that cost more than
    /// the boxes of the patches: first [`Self::is_apart_from`], which asks no trim; where that leaves contact open, the
    /// search of [`Self::is_apart_inside`] reuses the trees.
    ///
    /// # Parameters
    /// - `other` and `tol` as for [`Self::is_apart_from`].
    /// - `outside` and `outside_other` prove exclusion on this Surface and the other, respectively.
    ///
    /// # Returns
    /// True proves separation. False leaves contact possible.
    ///
    /// # Preconditions
    /// `tol` is positive and finite. Each predicate returns true only for rectangles disjoint from the
    /// part in use, including its boundary and tolerance. It returns false for an undecided rectangle.
    ///
    /// # Errors
    /// None. Exhausting the subdivision budget leaves the question open.
    ///
    /// # Cost
    /// [`Self::is_apart_from`] and at most one more traversal with the same pair limit. At most one trim
    /// query per node in that traversal and one byte per node up to the last queried index on each side.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::EnclosedSurface;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// // The same square, restricted to two disjoint strips in u.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes")));
    /// let square = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
    /// let mut a = EnclosedSurface::new(&plane, square);
    /// let mut b = EnclosedSurface::new(&plane, square);
    /// assert!(a.is_apart_on(&mut b, LINEAR_RESOLUTION, |p| p.min.x > -0.5, |p| p.max.x < 0.5));
    /// ```
    pub fn is_apart_on(
        &mut self,
        other: &mut EnclosedSurface<'_>,
        tol: f64,
        outside: impl FnMut(Box2) -> bool,
        outside_other: impl FnMut(Box2) -> bool,
    ) -> bool {
        self.is_apart_from(other, tol) || self.boxes_apart_on(other, tol, outside, outside_other)
    }

    /// Whether the parts of two Surfaces inside their trims lie more than `tol` apart, for a caller that knows the
    /// whole surfaces meet outside the trims (a blend band along the support it touches): the search of
    /// [`Self::is_apart_from`], which discards a pair instead where the whole parameter rectangle of one of its nodes
    /// lies outside its trim, and the normal reach on a common base. The pairs are a subset of those of the search
    /// without trims. A trim is asked only where the boxes leave contact open: about the node to split, and about the
    /// smaller one where neither is split any more.
    ///
    /// # Parameters
    /// As for [`Self::is_apart_on`].
    ///
    /// # Returns
    /// True proves separation. False leaves contact possible, including when a subdivision reaches its limit without a
    /// proof.
    ///
    /// # Preconditions
    /// As for [`Self::is_apart_on`].
    ///
    /// # Cost
    /// As for [`Self::is_apart_from`], and at most one trim query per node, and one byte per node up to the last
    /// queried index on each side.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::EnclosedSurface;
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// // The same square, restricted to two disjoint strips in u: the whole squares coincide.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes")));
    /// let square = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(1.0, 1.0));
    /// let mut a = EnclosedSurface::new(&plane, square);
    /// let mut b = EnclosedSurface::new(&plane, square);
    /// assert!(a.is_apart_inside(&mut b, LINEAR_RESOLUTION, |p| p.min.x > -0.5, |p| p.max.x < 0.5));
    /// assert!(!a.is_apart_from(&mut b, LINEAR_RESOLUTION));
    /// ```
    pub fn is_apart_inside(
        &mut self,
        other: &mut EnclosedSurface<'_>,
        tol: f64,
        outside: impl FnMut(Box2) -> bool,
        outside_other: impl FnMut(Box2) -> bool,
    ) -> bool {
        self.boxes_apart_on(other, tol, outside, outside_other) || self.family_apart(other, tol)
    }

    /// Whether `curve` over `range` is proven to lie farther than `tol` from the surface everywhere: by the enclosures
    /// of parts of both, halved where they do not part them, without intersecting.
    ///
    /// Asked before an intersection whose expected answer is that the two do not meet: on a procedural surface (an
    /// offset of a sweep) the intersection costs seconds and this proof milliseconds, and the nodes enclosed for one
    /// curve serve the next.
    ///
    /// # Parameters
    /// - `curve`, `range`: the curve and the part of it asked about.
    /// - `tol`: the distance up to which the two count as meeting.
    ///
    /// # Returns
    /// True where they are proven apart. False leaves contact possible, including when a subdivision reaches its limit
    /// without a proof and for a surface over a range without a width.
    ///
    /// # Preconditions
    /// `range` is ordered and in the domain of the curve; `tol` ≥ 0.
    ///
    /// # Cost
    /// Per new node its enclosures; per pair a box and up to six extents of the curve. At most 512 pairs, one for two
    /// that lie far from each other.
    ///
    /// # Examples
    /// ```
    /// use pm_geometric_algorithms::EnclosedSurface;
    /// use pm_geometry::{Curve, Frame, Line, Plane, Surface};
    /// use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3};
    ///
    /// // A line that falls onto the plane z = 0 from the height 1 with the slope 1: its part above 0.1 is apart.
    /// let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")));
    /// let square = Box2::new(Vec2::new(-3.0, -3.0), Vec2::new(3.0, 3.0));
    /// let mut enclosed = EnclosedSurface::new(&plane, square);
    /// let falling = Curve::Line(Line::new(Vec3::Z, Vec3::new(0.6, 0.0, -0.8)));
    /// assert!(enclosed.is_apart_from_curve(&falling, (0.0, 1.1), LINEAR_RESOLUTION));
    /// assert!(!enclosed.is_apart_from_curve(&falling, (0.0, 1.3), LINEAR_RESOLUTION));
    /// ```
    pub fn is_apart_from_curve(&mut self, curve: &Curve, range: (f64, f64), tol: f64) -> bool {
        self.is_apart_from_part(curve, range, tol, [CURVE_MAX_SPLITS, CURVE_MAX_PAIRS])
    }

    /// [`Self::is_apart_from_curve`] with at most `splits` of either partner on the way to a pair, and at most `pairs`
    /// pairs. A node that inherited its patch gets its own where that helps ([`Tree::refresh_if_worth`]) before it is
    /// split; of a pair that is not parted the larger partner is split.
    pub(crate) fn is_apart_from_part(
        &mut self,
        curve: &Curve,
        (t0, t1): (f64, f64),
        tol: f64,
        [splits, pairs]: [usize; 2],
    ) -> bool {
        let Some(tree) = &mut self.tree else {
            return false;
        };
        let mut stack = vec![(Tree::ROOT, t0, t1, 0)];
        let mut remaining = pairs;
        while let Some((node, lo, hi, depth)) = stack.pop() {
            if remaining == 0 {
                return false;
            }
            remaining -= 1;
            let boxes = Self::boxes_of(tree.bounds(node), self.distance);
            if boxes.parts_from_curve(curve, (lo, hi), tol) {
                continue;
            }
            if tree.refresh_if_worth(node) {
                stack.push((node, lo, hi, depth));
                continue;
            }
            if depth == splits {
                return false;
            }
            if compare_exact(
                curve.bounding_box(lo, hi).diagonal(),
                boxes.space.diagonal(),
                "split the larger enclosure first; either suffices in a tie",
            ) == Ordering::Greater
            {
                let mid = Range::new(lo, hi).middle();
                if is_sliver(lo, mid) || is_sliver(mid, hi) {
                    return false;
                }
                stack.push((node, lo, mid, depth + 1));
                stack.push((node, mid, hi, depth + 1));
            } else {
                let children = tree.children(node);
                if children.is_empty() {
                    return false;
                }
                stack.extend(children.map(|child| (child, lo, hi, depth + 1)));
            }
        }
        true
    }

    /// The boxes of the image of a node: those of its surface, moved by the distance of an offset along its normals.
    fn boxes_of(node: &NodeBounds, distance: Option<f64>) -> ImageBoxes {
        let base = node.boxes();
        distance.map_or(base, |d| base.offset(node.cone, Range::point(d)))
    }

    /// The search by boxes of [`Self::is_apart_inside`], without the normal reach.
    fn boxes_apart_on(
        &mut self,
        other: &mut EnclosedSurface<'_>,
        tol: f64,
        outside: impl FnMut(Box2) -> bool,
        outside_other: impl FnMut(Box2) -> bool,
    ) -> bool {
        let (Some(a), Some(b)) = (&mut self.tree, &mut other.tree) else {
            return true;
        };
        Self::boxes_apart(
            (a, self.distance),
            (b, other.distance),
            tol,
            Trim::new(outside),
            Trim::new(outside_other),
        )
    }

    /// Whether two offsets of a common base lie apart by the normal reach of the base over the union of their whole
    /// ranges; false for any other pair.
    fn family_apart(&mut self, other: &mut EnclosedSurface<'_>, tol: f64) -> bool {
        let (Some(a), Some(b)) = (&mut self.tree, &mut other.tree) else {
            return true;
        };
        let x = UpperBound::new(self.distance.unwrap_or_default().abs());
        let y = UpperBound::new(other.distance.unwrap_or_default().abs());
        let gap = LowerBound::new(x.larger(y).value()).minus(x.smaller(y));
        if !gap.exceeds(UpperBound::new(tol)) || a.surface() != b.surface() {
            return false;
        }

        // At radius R the point on the longer normal is strictly farther than R from every other base point.
        // Moving it on to D and moving the other point by E costs at most D − R + E, leaving more than tol
        // when 2R ≥ D + E + tol. If R rounds past D the full gap holds. Equal parameters have at least the gap.
        let radius = (x + y + UpperBound::new(tol)).scaled(0.5);
        radius.is_finite()
            && a.surface().has_normal_reach(
                a.piece(Tree::ROOT).union(&b.piece(Tree::ROOT)),
                radius.value(),
                APART_MAX_PAIRS,
            )
    }

    /// The spatial lower bound for two independently subdivided patches, including unrelated Surfaces.
    fn boxes_apart(
        (a, da): (&mut Tree<'_>, Option<f64>),
        (b, db): (&mut Tree<'_>, Option<f64>),
        tol: f64,
        mut trim_a: Trim<impl FnMut(Box2) -> bool>,
        mut trim_b: Trim<impl FnMut(Box2) -> bool>,
    ) -> bool {
        let min_size = MIN_FEATURE_FACTOR * tol;
        let mut pairs = vec![[Tree::ROOT, Tree::ROOT]];
        let mut laid_out = 1;
        while let Some([i, j]) = pairs.pop() {
            let [of_a, of_b] = [a.bounds(i), b.bounds(j)];
            let first = Self::boxes_of(of_a, da);
            let second = Self::boxes_of(of_b, db);
            if !first.space.expanded(tol).intersects(&second.space.expanded(tol)) || first.parts_from(&second, tol) {
                continue;
            }
            if b.approximation(j).is_some_and(|p| first.parts_from_patch(p, db, tol))
                || a.approximation(i).is_some_and(|p| second.parts_from_patch(p, da, tol))
            {
                continue;
            }
            let splits_b = compare_exact(
                of_a.size(),
                of_b.size(),
                "the sizes of the nodes of a pair, the larger of which is split; on a tie that of a",
            ) == Ordering::Less;
            let larger = if splits_b { of_b } else { of_a };
            let stops = compare_exact(
                larger.size(),
                min_size,
                "the size of a node against the bound at which the subdivision stops, a bound of the search",
            ) == Ordering::Less;
            // Both restrictions still carry the deviations of their parents. Bound the same pieces with
            // their own patches before subdividing either piece.
            if !stops && (a.refresh(i) | b.refresh(j)) {
                pairs.push([i, j]);
                continue;
            }
            if trim_a.discarded(i) || trim_b.discarded(j) {
                continue;
            }
            // The node about to split is asked. The smaller one is asked only where the search would end without a
            // proof: a sliver of one surface never splits, and the pieces of the other beside it stay as near to it
            // however small they get.
            if (stops || !splits_b) && trim_a.discards(i, a.piece(i))
                || (stops || splits_b) && trim_b.discards(j, b.piece(j))
            {
                continue;
            }
            if stops {
                return false;
            }
            let before = pairs.len();
            if splits_b {
                pairs.extend(b.children(j).map(|child| [i, child]));
            } else {
                pairs.extend(a.children(i).map(|child| [child, j]));
            }
            laid_out += pairs.len() - before;
            if laid_out > APART_MAX_PAIRS {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;
    use std::sync::Arc;

    use pm_geometry::{
        Circle, Curve, Cylinder, Frame, KnotVector, Line, NurbsSurface, OffsetSurface, Plane, SweepSurface, Twist,
        greville_abscissae,
    };
    use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};

    use super::*;
    use crate::surface_test_support::frame;

    /// A line at the distance 5 from the z axis swept along it, turned by 0.1 per mm.
    fn twisted() -> Surface {
        let profile = Curve::Line(Line::new(Vec3::new(5.0, 0.0, 0.0), Vec3::Y));
        let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
        Surface::Sweep(Arc::new(SweepSurface::new(
            profile,
            spine,
            Vec3::Y,
            0.0,
            Twist::Rate(0.1),
        )))
    }

    fn region() -> Box2 {
        Box2::new(Vec2::new(-3.0, 0.0), Vec2::new(3.0, 20.0))
    }

    fn apart(a: &Surface, b: &Surface, tol: f64) -> bool {
        EnclosedSurface::new(a, region()).is_apart_from(&mut EnclosedSurface::new(b, region()), tol)
    }

    #[test]
    fn a_surface_lies_apart_from_its_offset_up_to_the_distance() {
        let base = twisted();
        let offset = OffsetSurface::on(base.clone(), 0.5).expect("a sweep carries an offset");
        let offset = Surface::Offset(Arc::new(offset));
        assert!(apart(&base, &offset, LINEAR_RESOLUTION) && apart(&offset, &base, LINEAR_RESOLUTION));
        // Up to a tolerance below the distance, not up to one above it.
        assert!(apart(&base, &offset, 0.01));
        assert!(!apart(&base, &offset, 0.6));
    }

    #[test]
    fn thin_walls_use_the_reach_of_both_ranges_and_respect_the_combined_tolerance() {
        let base = twisted();
        let delta = 0.001;
        let member = |d| Surface::Offset(Arc::new(OffsetSurface::on(base.clone(), d).unwrap()));
        let inner = Box2::new(Vec2::new(-2.0, 0.0), Vec2::new(3.0, 16.0));
        for sign in [-1.0, 1.0] {
            let wall = member(sign * delta);
            let mut a = EnclosedSurface::new(&base, region());
            let mut b = EnclosedSurface::new(&wall, inner);
            assert!(!EnclosedSurface::boxes_apart(
                (a.tree.as_mut().unwrap(), a.distance),
                (b.tree.as_mut().unwrap(), b.distance),
                LINEAR_RESOLUTION,
                Trim::new(|_| false),
                Trim::new(|_| false),
            ));
            assert!(a.is_apart_from(&mut b, LINEAR_RESOLUTION));
            assert!(b.is_apart_from(&mut a, LINEAR_RESOLUTION));
            assert!(!a.is_apart_from(&mut b, delta));
            let next = member(sign * (2.0 * delta));
            assert!(apart(&wall, &next, LINEAR_RESOLUTION));
            assert!(!apart(&wall, &next, delta));
        }
    }

    #[test]
    fn signed_offsets_separate_only_where_their_images_do() {
        let base = twisted();
        let moved = |d| Surface::Offset(Arc::new(OffsetSurface::on(base.clone(), d).unwrap()));
        let (a, b) = (moved(-0.5), moved(0.5));
        assert!(apart(&a, &b, LINEAR_RESOLUTION));
        assert!(!apart(&a, &b, 1.1));
        assert!(!apart(&a, &a, LINEAR_RESOLUTION));
        let frame = Frame::new(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, Vec3::X).unwrap();
        let plane = Surface::Plane(Plane::new(frame));
        let square = Box2::new(Vec2::new(-9.0, -9.0), Vec2::new(9.0, 9.0));
        for wall in [&a, &b] {
            assert!(
                !EnclosedSurface::new(wall, region())
                    .is_apart_from(&mut EnclosedSurface::new(&plane, square), LINEAR_RESOLUTION)
            );
        }
    }

    #[test]
    fn surfaces_that_cross_or_are_one_are_not_proven_apart() {
        let base = twisted();
        let frame = Frame::new(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, Vec3::X).expect("not parallel");
        let across = Surface::Plane(Plane::new(frame));
        let mut plane = EnclosedSurface::new(&across, Box2::new(Vec2::new(-9.0, -9.0), Vec2::new(9.0, 9.0)));
        assert!(!EnclosedSurface::new(&base, region()).is_apart_from(&mut plane, LINEAR_RESOLUTION));
        assert!(!apart(&base, &base, LINEAR_RESOLUTION));
    }

    #[test]
    fn trims_exclude_only_the_crossings_outside_the_parts_in_use() {
        let base = twisted();
        let frame = Frame::new(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, Vec3::X).expect("not parallel");
        let across = Surface::Plane(Plane::new(frame));
        let mut a = EnclosedSurface::new(&base, region());
        let mut b = EnclosedSurface::new(&across, Box2::new(Vec2::new(-9.0, -9.0), Vec2::new(9.0, 9.0)));
        let below = |p: Box2| p.min.y > 5.0;
        let whole = |_| false;
        let tol = LINEAR_RESOLUTION;
        assert!(a.is_apart_on(&mut b, tol, below, whole));
        assert!(b.is_apart_on(&mut a, tol, whole, below));
        assert!(!a.is_apart_on(&mut b, tol, |p| p.min.y > 10.0, whole));
        assert_eq!(a.is_apart_on(&mut b, tol, whole, whole), a.is_apart_from(&mut b, tol));
        let bottom = Box2::new(region().min, Vec2::new(region().max.x, 5.0));
        assert!(EnclosedSurface::new(&base, bottom).is_apart_from(&mut b, tol));
        // The search inside the trims alone against the one after the whole ranges, on fresh trees.
        let fresh = || {
            (
                EnclosedSurface::new(&base, region()),
                EnclosedSurface::new(&across, Box2::new(Vec2::new(-9.0, -9.0), Vec2::new(9.0, 9.0))),
            )
        };
        for (trim, apart) in [
            (&below as &dyn Fn(Box2) -> bool, true),
            (&|p: Box2| p.min.y > 10.0, false),
        ] {
            let (mut a, mut b) = fresh();
            assert_eq!(a.is_apart_inside(&mut b, tol, trim, whole), apart);
            let (mut a, mut b) = fresh();
            assert_eq!(a.is_apart_on(&mut b, tol, trim, whole), apart);
        }
    }

    #[test]
    fn a_trim_excludes_a_sliver_of_a_surface_that_never_splits() {
        // A wavy net of two spans in either direction, cut at the lines between them. Of the last spans the range takes
        // 1e-8, so the corner is a node of that size in both. The part of the same net around that corner meets it.
        // The trim holds all of the net that this part reaches.
        let knots = Arc::new(KnotVector::clamped_uniform(3, 2).unwrap());
        let along: Vec<(f64, f64)> = greville_abscissae(3, knots.knots(), false)
            .into_iter()
            .zip([0.0, 0.3, 0.0, 0.3, 0.0])
            .collect();
        let points = along
            .iter()
            .flat_map(|&(x, a)| along.iter().map(move |&(y, b)| Vec3::new(x, y, a + b)))
            .collect();
        let net = Surface::Nurbs(Arc::new(
            NurbsSurface::new(knots.clone(), knots, points, vec![]).unwrap(),
        ));
        let diagonal = |a: f64, b: f64| Box2::new(Vec2::new(a, a), Vec2::new(b, b));
        let mut wall = EnclosedSurface::new(&net, diagonal(0.0, 0.5 + 1e-8));
        let mut part = EnclosedSurface::new(&net, diagonal(0.45, 0.55));
        let trim = |least: f64| move |p: Box2| p.min.x > least && p.min.y > least;
        assert!(wall.is_apart_inside(&mut part, LINEAR_RESOLUTION, trim(0.2), |_| false));
        assert!(part.is_apart_inside(&mut wall, LINEAR_RESOLUTION, |_| false, trim(0.2)));
        assert!(!wall.is_apart_inside(&mut part, LINEAR_RESOLUTION, trim(0.47), |_| false));
    }

    #[test]
    fn a_surface_keeps_its_answers_from_one_other_to_the_next() {
        // Cylinders about z around the swept line, which lies between the radii 5 and √34, and within.
        let base = twisted();
        let around = |r: f64| {
            let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
            Surface::Cylinder(Cylinder::new(frame, r))
        };
        let cylinders = [4.5, 5.5, 6.3, 8.0].map(around);
        let whole = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(TAU, 20.0));
        let mut kept = EnclosedSurface::new(&base, region());
        for (cylinder, expected) in cylinders.iter().zip([true, false, true, true]) {
            let once = EnclosedSurface::new(&base, region())
                .is_apart_from(&mut EnclosedSurface::new(cylinder, whole), LINEAR_RESOLUTION);
            let again = kept.is_apart_from(&mut EnclosedSurface::new(cylinder, whole), LINEAR_RESOLUTION);
            assert_eq!((once, again), (expected, expected));
        }
    }

    #[test]
    fn a_curve_is_proven_apart_from_a_surface_it_keeps_off_and_never_from_one_it_meets() {
        let cylinder = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 2.0));
        let around = Box2::new(Vec2::new(0.0, -10.0), Vec2::new(TAU, 10.0));
        let line = |origin, direction| Curve::Line(Line::new(origin, direction));
        let circle = |radius| Curve::Circle(Circle::new(frame(Vec3::ZERO, Vec3::Z), radius));
        let mut whole = EnclosedSurface::new(&cylinder, around);
        let mut is_apart = |curve: &Curve, range| whole.is_apart_from_curve(curve, range, LINEAR_RESOLUTION);
        // Beside the cylinder of radius 2; so near to it that only parts of both have boxes that part; around it.
        let beside = line(Vec3::new(5.0, 0.0, 0.0), Vec3::Z);
        let near = line(Vec3::new(2.001, -3.0, 0.0), Vec3::Y);
        let around_it = circle(2.5);
        for (curve, range) in [(&beside, (-5.0, 5.0)), (&near, (0.0, 6.0)), (&around_it, (0.0, TAU))] {
            assert!(is_apart(curve, range), "{curve:?}");
        }
        // Through it, along a generator of it, touching it, and beside it by half the tolerance.
        let through = line(Vec3::new(-5.0, 0.3, 0.0), Vec3::X);
        let along = line(Vec3::new(2.0, 0.0, 0.0), Vec3::Z);
        let touching = line(Vec3::new(2.0, -3.0, 0.0), Vec3::Y);
        let within = line(Vec3::new(2.0 + LINEAR_RESOLUTION / 2.0, 0.0, 0.0), Vec3::Z);
        for (curve, range) in [
            (&through, (0.0, 10.0)),
            (&along, (-5.0, 5.0)),
            (&touching, (0.0, 6.0)),
            (&within, (-5.0, 5.0)),
        ] {
            assert!(!is_apart(curve, range), "{curve:?}");
        }
        // Around it at a hundredth: the parts whose boxes would part are more than the pairs tried, so nothing is said.
        let close = circle(2.01);
        assert!(!is_apart(&close, (0.0, TAU)));
        // The part of the crossing line before the cylinder is apart from it, and so is the whole line from the part of
        // the cylinder above it.
        assert!(is_apart(&through, (0.0, 2.9)));
        let above = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(TAU, 10.0));
        assert!(EnclosedSurface::new(&cylinder, above).is_apart_from_curve(&through, (0.0, 10.0), LINEAR_RESOLUTION));
    }

    #[test]
    fn a_curve_beside_an_offset_is_measured_from_the_offset_and_not_from_its_base() {
        // The turned line moved by 1 along its normals: a line between it and its base is apart from the offset alone,
        // one on the offset from the base alone, whatever was asked before.
        let base = twisted();
        let moved = Surface::Offset(Arc::new(
            OffsetSurface::on(base.clone(), 1.0).expect("an offset within the curvature"),
        ));
        let (mut on_base, mut on_moved) = (
            EnclosedSurface::new(&base, region()),
            EnclosedSurface::new(&moved, region()),
        );
        let middle = region().center();
        let place = |distance: f64| base.eval(middle.x, middle.y) + base.normal(middle.x, middle.y) * distance;
        let along = |distance: f64| {
            Curve::Line(Line::new(
                place(distance),
                base.derivatives(middle.x, middle.y, 1).at(1, 0),
            ))
        };
        for (distance, apart) in [(0.5, [true, true]), (1.0, [true, false]), (0.0, [false, true])] {
            for _ in 0..2 {
                let short = (-0.01, 0.01);
                let found = [&mut on_base, &mut on_moved].map(|s| s.is_apart_from_curve(&along(distance), short, 1e-3));
                assert_eq!(found, apart, "at the distance {distance}");
            }
        }
    }
}
