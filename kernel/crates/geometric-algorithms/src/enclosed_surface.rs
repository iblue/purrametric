//! A surface enclosed for the question whether it lies apart from others ([`EnclosedSurface`]): the boxes of the nodes
//! of the tree with which the intersections search it ([`crate::patch_tree`]), kept from one other surface to the
//! next. For many pairs of the same surfaces most of which lie apart, e.g. the walls of a solid against its faces: an
//! intersection builds the trees of both surfaces anew and answers what the boxes leave open as well.

use std::cmp::Ordering;

use pm_geometry::{Surface, SurfaceEval};
use pm_numerics::{Box2, MIN_FEATURE_FACTOR, compare_exact};

use crate::patch_tree::{NodeBounds, Tree};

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
        EnclosedSurface {
            tree: whole.then(|| Tree::of(surface, held)),
        }
    }

    /// Whether the surfaces are proven to lie apart by more than `tol` over their ranges: pairs of nodes of both trees,
    /// from their roots, the last laid out first; a pair whose boxes part by more than `tol` falls away
    /// ([`NodeBounds::parts_from`]), of any other the node with the larger box is split, or given its own patch first
    /// where the one it inherited is coarser than the node. No question but that of the boxes is asked.
    ///
    /// # Parameters
    /// - `other`: the other surface.
    /// - `tol`: the distance up to which surfaces count as meeting.
    ///
    /// # Returns
    /// True where every pair has fallen away: no point of the one lies within `tol` of the other. False where a pair is
    /// left at the minimum size or the pairs are too many: the surfaces meet, or nearly do, or the boxes do not tell.
    ///
    /// # Preconditions
    /// `tol` > 0 and finite.
    ///
    /// # Cost
    /// Per node visited for the first time its enclosures; per pair a test of two boxes and of two oriented ones; at
    /// most [`APART_MAX_PAIRS`] pairs.
    pub fn is_apart_from(&mut self, other: &mut EnclosedSurface<'_>, tol: f64) -> bool {
        let (Some(a), Some(b)) = (&mut self.tree, &mut other.tree) else {
            return true;
        };
        let min_size = MIN_FEATURE_FACTOR * tol;
        let mut pairs = vec![[Tree::ROOT, Tree::ROOT]];
        let mut laid_out = 1;
        while let Some([i, j]) = pairs.pop() {
            let bounds: [NodeBounds; 2] = [*a.bounds(i), *b.bounds(j)];
            let [of_a, of_b] = &bounds;
            let wide = |n: &NodeBounds| n.space.expanded(tol);
            if !wide(of_a).intersects(&wide(of_b)) || of_a.parts_from(of_b, tol) {
                continue;
            }
            let splits_b = compare_exact(
                of_a.size(),
                of_b.size(),
                "the sizes of the nodes of a pair, the larger of which is split; on a tie that of a",
            ) == Ordering::Less;
            let larger = &bounds[usize::from(splits_b)];
            if compare_exact(
                larger.size(),
                min_size,
                "the size of a node against the bound at which the subdivision stops, a bound of the search",
            ) == Ordering::Less
            {
                return false;
            }
            let own_first = larger.is_coarse() || larger.deviation_exceeds_node();
            let refreshed = own_first && if splits_b { b.refresh(j) } else { a.refresh(i) };
            if refreshed {
                pairs.push([i, j]);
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
    fn surfaces_that_cross_or_are_one_are_not_proven_apart() {
        let base = twisted();
        let frame = Frame::new(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, Vec3::X).expect("not parallel");
        let across = Surface::Plane(Plane::new(frame));
        let mut plane = EnclosedSurface::new(&across, Box2::new(Vec2::new(-9.0, -9.0), Vec2::new(9.0, 9.0)));
        assert!(!EnclosedSurface::new(&base, region()).is_apart_from(&mut plane, LINEAR_RESOLUTION));
        assert!(!apart(&base, &base, LINEAR_RESOLUTION));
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
