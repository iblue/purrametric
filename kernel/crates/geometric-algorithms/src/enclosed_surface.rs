//! A surface enclosed for the question whether it lies apart from others ([`EnclosedSurface`]): the boxes of the nodes
//! of the tree with which the intersections search it ([`crate::patch_tree`]), kept from one other surface to the
//! next. For many pairs of the same surfaces most of which lie apart, e.g. the walls of a solid against its faces: an
//! intersection builds the trees of both surfaces anew and answers what the boxes leave open as well.

use std::cmp::Ordering;

use pm_geometry::{Surface, SurfaceEval};
use pm_numerics::{Box2, LowerBound, MIN_FEATURE_FACTOR, Range, UpperBound, compare_exact};

use crate::patch_tree::{ImageBoxes, NodeBounds, Tree};

/// The most pairs of nodes [`EnclosedSurface::is_apart_from`] lays out before it leaves the question open: 4,096. Two
/// surfaces apart by g are parted by nodes of about that size times the radius of curvature, rooted, a few hundred
/// pairs for walls of a millimetre along a part of a hundred; more pairs mean surfaces that meet or nearly do, for
/// which the search of their intersection is the better place. The same order as the pairs of a curve and a surface in
/// their intersection on patches.
const APART_MAX_PAIRS: usize = 4096;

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
    /// [`Self::is_apart_from`], which discards the node about to split instead where its whole parameter rectangle lies
    /// outside its trim, and the normal reach on a common base. A trim only discards a node the search would split:
    /// its pairs are a subset of those of the search without trims, and a trim is asked only where the boxes leave
    /// contact open.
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
    /// As for [`Self::is_apart_from`], and at most one trim query per node that would split, and one byte per node up
    /// to the last queried index on each side.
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
            Self::cached(outside),
            Self::cached(outside_other),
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

    /// Memoizes a trim query by node for one traversal. A node can meet many nodes of the opposite tree.
    /// The tree persists across calls but the trim and the tolerance may change.
    fn cached(mut outside: impl FnMut(Box2) -> bool) -> impl FnMut(usize, Box2) -> bool {
        let mut answers = Vec::new();
        move |i, piece| {
            if i >= answers.len() {
                answers.resize(i + 1, None);
            }
            *answers[i].get_or_insert_with(|| outside(piece))
        }
    }

    /// The spatial lower bound for two independently subdivided patches, including unrelated Surfaces.
    fn boxes_apart(
        (a, da): (&mut Tree<'_>, Option<f64>),
        (b, db): (&mut Tree<'_>, Option<f64>),
        tol: f64,
        mut outside_a: impl FnMut(usize, Box2) -> bool,
        mut outside_b: impl FnMut(usize, Box2) -> bool,
    ) -> bool {
        let min_size = MIN_FEATURE_FACTOR * tol;
        let mut pairs = vec![[Tree::ROOT, Tree::ROOT]];
        let mut laid_out = 1;
        while let Some([i, j]) = pairs.pop() {
            let [of_a, of_b] = [a.bounds(i), b.bounds(j)];
            let boxes = |node: &NodeBounds, distance: Option<f64>| -> ImageBoxes {
                let base = node.boxes();
                distance.map_or(base, |d| base.offset(node.cone, Range::point(d)))
            };
            let first = boxes(of_a, da);
            let second = boxes(of_b, db);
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
            if compare_exact(
                larger.size(),
                min_size,
                "the size of a node against the bound at which the subdivision stops, a bound of the search",
            ) == Ordering::Less
            {
                return false;
            }
            // Both restrictions still carry the deviations of their parents. Bound the same pieces with
            // their own patches before subdividing either piece.
            if a.refresh(i) | b.refresh(j) {
                pairs.push([i, j]);
                continue;
            }
            // Only the node about to split needs a trim query. Keeping a node of the other tree
            // unnecessarily can cost more pairs but cannot prove a false separation.
            let outside = if splits_b {
                outside_b(j, b.piece(j))
            } else {
                outside_a(i, a.piece(i))
            };
            if outside {
                continue;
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

    use pm_geometry::{Curve, Cylinder, Frame, Line, OffsetSurface, Plane, SweepSurface, Twist};
    use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};

    use super::*;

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
                |_, _| false,
                |_, _| false,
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
}
