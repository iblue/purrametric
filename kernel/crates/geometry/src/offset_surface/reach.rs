//! A lower bound on the normal reach of one rectangle of a Surface, covering all pairs of its parameters.

use std::cmp::Ordering;

use pm_numerics::{Box2, LowerBound, Range, UpperBound, Vec3, compare_exact, dot_of_ranges};

use super::{FormBounds, Variation};
use crate::analytic_box::ranges3;
use crate::approximation::half_widths;
use crate::eval::SurfaceEval;
use crate::surface::Surface;

/// One rectangle in the binary subdivision. The position and normal ranges enclose the base on the whole
/// rectangle. `children` names both halves once divided. Established by [`Self::over`] and [`Self::divide`].
struct Piece {
    region: Box2,
    position: [Range; 3],
    normal: [Range; 3],
    variation: Variation,
    clears: bool,
    children: Option<[usize; 2]>,
}

impl Piece {
    fn over(base: &Surface, region: Box2, radius: f64) -> Option<Self> {
        let (forms, variation) = base.chord_bounds(region)?;
        let bounds = base.first_order_enclosures(region);
        let project = bounds.cone.dot_bound();
        Some(Self {
            region,
            position: ranges3(&bounds.space),
            normal: [Vec3::X, Vec3::Y, Vec3::Z].map(|a| Range::new(-project(-a), project(a))),
            variation,
            clears: forms.clears(radius),
            children: None,
        })
    }

    /// For every chord between these rectangles, |c|² ≥ 2 R |n·c| for either endpoint normal.
    /// Bound the right side by Cauchy or by projecting the chord box onto both normal cones.
    fn distant(&self, other: &Self, diameter: UpperBound) -> bool {
        let chord = [0, 1, 2].map(|i| self.position[i].minus(other.position[i]));
        let least = LowerBound::length_over(chord);
        if least.exceeds(diameter) {
            return true;
        }
        let projected = dot_of_ranges(chord, self.normal).union(dot_of_ranges(chord, other.normal));
        least
            .times(least)
            .exceeds(diameter * UpperBound::new(projected.largest_magnitude()))
    }

    /// Enclose the two children on first use. Sharing them across pairs keeps the partition independent of
    /// the other endpoint of a chord.
    fn divide(pieces: &mut Vec<Self>, i: usize, base: &Surface, radius: f64) -> Option<[usize; 2]> {
        if let Some(children) = pieces[i].children {
            return Some(children);
        }
        let parts = pieces[i].variation.halves(pieces[i].region)?;
        let children = [pieces.len(), pieces.len() + 1];
        for part in parts {
            pieces.push(Self::over(base, part, radius)?);
        }
        pieces[i].children = Some(children);
        Some(children)
    }
}

impl Surface {
    /// The local chord inequality on one rectangle. The signed distance enters only when testing the forms.
    fn chord_bounds(&self, region: Box2) -> Option<(FormBounds, Variation)> {
        let build = || {
            // Finite third derivative bounds certify Lipschitz second derivatives throughout this rectangle,
            // including across any internal span boundaries.
            let higher = self.higher_derivative_bounds(region)?;
            if !higher.third.into_iter().all(UpperBound::is_finite) {
                return None;
            }
            let centre = region.center();
            let at = self.derivatives(centre.x, centre.y, 2);
            let (hu, hv) = half_widths(region, centre);
            Some(FormBounds::chords(&at, higher, hu, hv))
        };
        match self.piece_memo() {
            Some(memo) => memo.chords(region, build),
            None => build(),
        }
    }

    /// Prove that every point S(p) + d n(p) stays at least |d| from the whole base rectangle for every
    /// |d| ≤ `radius`. This includes the rim and chords to distant parts of the Surface.
    ///
    /// For c = S(q) − S(p), the squared distance to S(q) is d² + |c|² − 2 d n(p)·c. The proof covers
    /// the square of the rectangle by unordered pairs, bounding |c|² ≥ 2 R |n·c| for both endpoint normals
    /// on each pair. The inequality is strict for p ≠ q. A diagonal pair divides into two diagonal pairs and
    /// the pair of siblings, every other pair into the two halves of the piece with greater tangent variation.
    ///
    /// # Parameters
    /// - `region`: rectangle containing all the base and offset parameters to compare.
    /// - `radius`: maximum absolute normal displacement in model units.
    /// - `max_pairs`: maximum number of pairs of rectangles including the root.
    ///
    /// # Preconditions
    /// `region` is bounded, nonempty and in the domain. `radius` is finite and positive.
    ///
    /// # Returns
    /// True only for a complete proof. False leaves the reach open, including where the rectangle crosses
    /// a jump of the second derivatives, an enclosure is unavailable or the budget runs out.
    ///
    /// # Cost
    /// O(`max_pairs`) pairs and pieces, about 176 bytes per piece and two indices per pending pair. Per piece
    /// one first order enclosure. Per joint rectangle one evaluation through second order and bounds through
    /// third order, shared by exact rectangle on Surfaces with a piece memo.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap();
    /// let plane = Surface::Plane(Plane::new(frame));
    /// let region = Box2::new(Vec2::ZERO, Vec2::new(1.0, 2.0));
    /// // Every chord of the plane is perpendicular to the normal.
    /// assert!(plane.has_normal_reach(region, 10.0, 1));
    /// ```
    pub fn has_normal_reach(&self, region: Box2, radius: f64, max_pairs: usize) -> bool {
        assert!(
            radius.is_finite()
                && compare_exact(radius, 0.0, "a requested radius must be positive") == Ordering::Greater,
            "a reach radius must be finite and positive, got {radius}"
        );
        if max_pairs == 0 {
            return false;
        }
        let Some(root) = Piece::over(self, region, radius) else {
            return false;
        };
        let diameter = UpperBound::new(radius).scaled(2.0);
        let mut pieces = vec![root];
        let mut pairs = vec![[0, 0]];
        let mut laid_out = 1;
        while let Some([i, j]) = pairs.pop() {
            let (a, b) = (&pieces[i], &pieces[j]);
            let clear = if i == j {
                a.clears
            } else {
                a.distant(b, diameter)
                    || self
                        .chord_bounds(a.region.union(&b.region))
                        .is_some_and(|(forms, _)| forms.clears(radius))
            };
            if clear {
                continue;
            }

            laid_out += if i == j { 3 } else { 2 };
            if laid_out > max_pairs {
                return false;
            }
            let split_b = compare_exact(
                a.variation.total().value(),
                b.variation.total().value(),
                "split the larger bound on tangent variation, the first on a tie",
            ) == Ordering::Less;
            let (split, other) = if split_b { (j, i) } else { (i, j) };
            let Some([l, r]) = Piece::divide(&mut pieces, split, self, radius) else {
                return false;
            };
            if i == j {
                pairs.extend([[l, l], [r, r], [l, r]]);
            } else {
                pairs.extend([[l, other], [r, other]]);
            }
        }
        true
    }
}
