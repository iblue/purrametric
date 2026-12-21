//! The coordinate systems that place the analytic types: [`Frame`] in space and [`Frame2`] in the parameter plane.
//!
//! All axes are stored, not computed from two of them: a transformed frame then has exactly the bits the transform
//! delivers, and a mirrored surface keeps its parametrization. For that a frame may be left-handed (`mirrored`).

use std::cmp::Ordering;

use crate::eval::DerivativeEnclosures;
use crate::wave::Wave;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, Comparison, JetScalar, LINEAR_RESOLUTION, Mat3, Range, Transform, UpperBound, Vec2, Vec3,
    atan2, ball_half_angle, classify, compare_exact, cos_sin_derivative, cos_sin_derivative_of, dot_of_ranges,
    larger_exact, largest_exact, sin_cos,
};

/// A coordinate system in space: an origin and three unit axes, pairwise perpendicular.
///
/// Invariant: `x`, `y`, `z` are unit vectors, pairwise perpendicular, within [`ANGULAR_RESOLUTION`]; `mirrored` is
/// true exactly if z = −(x × y), the frame is left-handed. Established by [`Frame::new`] and [`Frame::from_axes`],
/// kept by [`Frame::transformed`] (rigid motions only).
///
/// # Cost
/// 104 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    origin: Vec3,
    x: Vec3,
    y: Vec3,
    z: Vec3,
    mirrored: bool,
}

/// Asserts that a transform is a rigid motion ([`Transform::is_rigid`]). A scaling would change the length parameters
/// of the geometry and every curve in the parameter plane on it.
pub(crate) fn assert_rigid(t: &Transform) {
    assert!(
        t.is_rigid(),
        "geometry is transformed by rigid motions only, got the scale {}",
        t.scale()
    );
}

impl Frame {
    /// Builds a right-handed frame from an axis and a hint for the first direction.
    ///
    /// # Parameters
    /// - `origin` is the origin of the frame.
    /// - `z` gives the direction of the third axis.
    /// - `x_hint` gives the direction of the first axis after projection perpendicular to `z`.
    ///
    /// # Returns
    /// The frame with normalized x and z and y = z × x. Empty for a zero hint or one parallel to `z` within
    /// [`ANGULAR_RESOLUTION`].
    ///
    /// # Preconditions
    /// `z` is not zero.
    ///
    /// # Cost
    /// O(1), normalization of z and a projection and normalization for x, repeated once if needed.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X + Vec3::Z).expect("a transverse component");
    /// assert_eq!(frame, Frame::WORLD);
    /// assert!(Frame::new(Vec3::ZERO, Vec3::Z, -Vec3::Z).is_none());
    /// ```
    pub fn new(origin: Vec3, z: Vec3, x_hint: Vec3) -> Option<Frame> {
        let Some(z) = z.normalized() else {
            panic!("the axis of a frame must not be zero");
        };
        // The transverse length is the sine of the angle times the length of the hint.
        let transverse = x_hint.perpendicular_to(z);
        match classify(transverse.length(), ANGULAR_RESOLUTION * x_hint.length()) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
        // Project to the angular resolution of the frame. Normalization can amplify the rounding of the full
        // hint by at most 1 / ANGULAR_RESOLUTION. The next projection acts on a nearly perpendicular unit vector
        // and leaves only rounding at unit scale.
        let mut x = transverse.normalized()?;
        while !x.is_perpendicular_within(z, 1.0, ANGULAR_RESOLUTION) {
            x = x
                .perpendicular_to(z)
                .normalized()
                .expect("a nearly perpendicular unit vector keeps its length");
        }
        let y = z.cross(x);
        Some(Frame {
            origin,
            x,
            y,
            z,
            mirrored: false,
        })
    }

    /// The frame with exactly these axes; `mirrored` follows from their orientation. Fills a gap: the parameter lines
    /// of a surface and the image of a frame in a plane have their axes already.
    ///
    /// # Preconditions
    /// `x`, `y`, `z` are unit vectors, pairwise perpendicular, within [`ANGULAR_RESOLUTION`].
    pub fn from_axes(origin: Vec3, x: Vec3, y: Vec3, z: Vec3) -> Frame {
        assert!(
            x.is_unit() && y.is_unit() && z.is_unit(),
            "the axes of a frame are unit vectors, got {x:?}, {y:?}, {z:?}"
        );
        // Over the lever 1: the invariant bounds the angles themselves.
        assert!(
            x.is_perpendicular_within(y, 1.0, ANGULAR_RESOLUTION)
                && y.is_perpendicular_within(z, 1.0, ANGULAR_RESOLUTION)
                && z.is_perpendicular_within(x, 1.0, ANGULAR_RESOLUTION),
            "the axes of a frame are perpendicular, got {x:?}, {y:?}, {z:?}"
        );
        Frame {
            origin,
            x,
            y,
            z,
            mirrored: compare_exact(
                x.cross(y).dot(z),
                0.0,
                "the triple product of perpendicular unit axes is ±1 within the resolution, its sign far from the \
                 rounding",
            ) == Ordering::Less,
        }
    }

    /// The frame of the world: the origin (0, 0, 0) with the axes x, y and z, right-handed. E.g. the frame of a
    /// spatial sketch, or of the plane z = 0 in which a planar curve is a Curve.
    pub const WORLD: Frame = Frame {
        origin: Vec3::ZERO,
        x: Vec3::X,
        y: Vec3::Y,
        z: Vec3::Z,
        mirrored: false,
    };

    /// The origin.
    pub fn origin(&self) -> Vec3 {
        self.origin
    }

    /// The first axis.
    pub fn x(&self) -> Vec3 {
        self.x
    }

    /// The second axis.
    pub fn y(&self) -> Vec3 {
        self.y
    }

    /// The third axis.
    pub fn z(&self) -> Vec3 {
        self.z
    }

    /// True if the frame is left-handed, z = −(x × y), after a reflection.
    pub fn is_mirrored(&self) -> bool {
        self.mirrored
    }

    /// An upper bound of |a·x + b·y + c·z| for every unit vector (a, b, c): the largest singular value of the axes as
    /// stored, 1 up to their rounding and the tolerance of their invariant. With A the matrix of the axes,
    /// |A w|² = wᵀ G w ≤ λ_max(G) |w|² for the Gram matrix G = Aᵀ A, and by the theorem of Gershgorin λ_max(G) ≤
    /// max_i (G_ii + Σ_{j≠i} |G_ij|); every scalar product on ranges, rounded outward, the root up. E.g. the length of
    /// every derivative of the radial direction cos u · x + sin u · y, or of cos v · r(u) + sin v · z, which bound the
    /// derivatives of the analytic surfaces of revolution.
    ///
    /// # Returns
    /// The bound, exactly 1 for axes that are exactly unit and perpendicular.
    ///
    /// # Cost
    /// Nine scalar products on ranges and a root.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    ///
    /// let exact = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// assert_eq!(exact.stretch_bound().value(), 1.0);
    /// let oblique = Frame::new(Vec3::ZERO, Vec3::new(0.0, 0.6, 0.8), Vec3::new(1.0, 0.3, 0.1)).expect("a frame");
    /// assert!(oblique.stretch_bound().value() >= 1.0 && oblique.stretch_bound().value() < 1.0 + 1e-14);
    /// ```
    pub fn stretch_bound(&self) -> UpperBound {
        let axes = [self.x, self.y, self.z].map(Range::coordinates_of);
        let row = |i: usize| -> UpperBound {
            axes.iter()
                .map(|other| UpperBound::new(dot_of_ranges(axes[i], *other).largest_magnitude()))
                .sum()
        };
        (0..3).map(row).fold(UpperBound::ZERO, UpperBound::larger).root()
    }

    /// σ of the formulas of the analytic types: 1 for a right-handed frame, −1 for a mirrored one. The normal of a
    /// surface is S_u × S_v, which is σ times the formula for the right-handed frame.
    pub fn sigma(&self) -> f64 {
        if self.mirrored { -1.0 } else { 1.0 }
    }

    /// The right-handed frame with the origin and the x and y axes of this one: this frame itself, or for a mirrored
    /// one the frame with the z axis turned around, z = x × y. For geometry that x and y define alone (a plane, a
    /// circle, an ellipse): the points at every parameter stay, and the z axis becomes what its users read it as, the
    /// normal S_u × S_v of the plane and the axis the curve runs counterclockwise about.
    ///
    /// # Returns
    /// A frame that is not mirrored, with σ = 1.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::{Transform, Vec3};
    ///
    /// // Mirrored in the plane x = 0, the frame of the world keeps z but is left-handed: −x × y = −z.
    /// let world = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    /// let image = world.transformed(&Transform::from_reflection(Vec3::ZERO, Vec3::X));
    /// assert!(image.is_mirrored());
    /// let right_handed = image.right_handed();
    /// assert!(!right_handed.is_mirrored());
    /// assert_eq!((right_handed.x(), right_handed.y(), right_handed.z()), (-Vec3::X, Vec3::Y, -Vec3::Z));
    /// assert_eq!(world.right_handed(), world);
    /// ```
    pub fn right_handed(&self) -> Frame {
        if self.mirrored {
            Frame {
                z: -self.z,
                mirrored: false,
                ..*self
            }
        } else {
            *self
        }
    }

    /// The image under the similarity `t`: the origin with `apply_point`, the axes with `apply_direction` (turned by the
    /// orthogonal part of `t`, so that they stay unit vectors), `mirrored` toggled if `t` reflects. A frame has no
    /// length: a scaling moves its origin only.
    pub fn transformed(&self, t: &Transform) -> Frame {
        Frame {
            origin: t.apply_point(self.origin),
            x: t.apply_direction(self.x),
            y: t.apply_direction(self.y),
            z: t.apply_direction(self.z),
            mirrored: self.mirrored != t.is_mirror(),
        }
    }

    /// The transform from the coordinates of this frame into space: (a, b, c) ↦ origin + a·x + b·y + c·z, the
    /// transform form of [`Frame::global`], e.g. to place a sketch.
    ///
    /// # Cost
    /// O(1).
    pub fn to_world(&self) -> Transform {
        Transform::new(Mat3::from_columns(self.x, self.y, self.z), self.origin)
    }

    /// The coordinates of `p` in this frame: ((p − origin) · x, (p − origin) · y, (p − origin) · z), as
    /// [`Frame::local_of`] computes them over numbers.
    #[inline]
    pub fn local(&self, p: Vec3) -> Vec3 {
        let [a, b, c] = self.local_of([p.x, p.y, p.z]);
        Vec3::new(a, b, c)
    }

    /// The coordinates in this frame of the point with the coordinates `p` in the arithmetic `S`: per axis e,
    /// (p − origin) · e, the differences first and the products summed from x to z. The one place of this conversion:
    /// over numbers it is [`Frame::local`], over ranges it encloses the local coordinates of every point of the ranges
    /// ([`Frame::local_ranges`]), each operation rounded outward.
    ///
    /// # Cost
    /// Three differences, nine products and six sums of the arithmetic; no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::{Range, Vec3};
    ///
    /// let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// assert_eq!(frame.local_of([3.0, 2.0, -1.0]), [2.0, 2.0, -1.0]);
    /// let [x, _, _] = frame.local_of([Range::new(2.0, 3.0), Range::point(0.0), Range::point(0.0)]);
    /// assert!(x.lo() <= 1.0 && x.hi() >= 2.0);
    /// ```
    #[inline]
    pub fn local_of<S: JetScalar>(&self, p: [S; 3]) -> [S; 3] {
        let o = self.origin;
        let d = [
            p[0].minus(S::constant(o.x)),
            p[1].minus(S::constant(o.y)),
            p[2].minus(S::constant(o.z)),
        ];
        // A product with a constant is a scaling: the same ends over ranges, and over jets the work of one number
        // per derivative instead of that of a product of two jets.
        [self.x, self.y, self.z].map(|e| d[0].scaled(e.x).plus(d[1].scaled(e.y)).plus(d[2].scaled(e.z)))
    }

    /// The ranges of the coordinates in this frame ([`Frame::local`]) of the points of the box `bounds`, each operation
    /// rounded outward: per axis e the range of (p − origin) · e over the box, which a linear function takes at its
    /// corners, so that each range is the exact one up to the rounding. For bounds of a function of the local
    /// coordinates over a box (a distance from an axis or a centre).
    ///
    /// # Preconditions
    /// `bounds` is not empty.
    ///
    /// # Cost
    /// Nine products and sums of ranges, O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::{Box3, Vec3};
    ///
    /// let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    /// let [x, _, z] = frame.local_ranges(&Box3::new(Vec3::new(2.0, 0.0, -1.0), Vec3::new(3.0, 1.0, 1.0)));
    /// assert!(x.lo() <= 1.0 && x.hi() >= 2.0 && z.lo() <= -1.0 && z.hi() >= 1.0);
    /// ```
    pub fn local_ranges(&self, bounds: &Box3) -> [Range; 3] {
        assert!(
            !bounds.is_empty(),
            "the local ranges of a box are asked of a box that is not empty"
        );
        self.local_of(std::array::from_fn(|k| {
            Range::new(bounds.min.component(k), bounds.max.component(k))
        }))
    }

    /// The coordinates of the direction `d` in this frame: (d · x, d · y, d · z), without the origin.
    pub fn local_vector(&self, d: Vec3) -> Vec3 {
        Vec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }

    /// The point with the coordinates `local` in this frame: origin + a·x + b·y + c·z. Inverse of [`Frame::local`].
    pub fn global(&self, local: Vec3) -> Vec3 {
        self.origin + self.global_vector(local)
    }

    /// The vector with the components `local` along the axes of this frame: a·x + b·y + c·z, without the origin.
    /// Inverse of [`Frame::local_vector`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    ///
    /// let frame = Frame::new(Vec3::new(5.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("a frame");
    /// assert_eq!(frame.global_vector(Vec3::new(0.0, 0.0, 2.0)), Vec3::new(2.0, 0.0, 0.0));
    /// ```
    pub fn global_vector(&self, local: Vec3) -> Vec3 {
        self.x * local.x + self.y * local.y + self.z * local.z
    }

    /// The motion about this frame as a pivot: a turn by `angle` (right-handed, in rad) about the axis `axis` through
    /// the origin, a scaling by `factor` about the origin, then a shift by `shift` along the axes of the frame, i.e.
    /// p ↦ o + k · R (p − o) + t. The turn and the scaling keep the origin, so they commute; the motion of a handle
    /// standing at o + t.
    ///
    /// # Preconditions
    /// `axis` is a unit vector; `factor` is above 0.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    ///
    /// let pivot = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("a frame");
    /// let motion = pivot.pivot_motion(Vec3::Z, FRAC_PI_2, 1.0, Vec3::new(0.0, 0.0, 3.0));
    /// let image = motion.apply_point(Vec3::new(2.0, 0.0, 0.0));
    /// assert!(image.dist(Vec3::new(1.0, 1.0, 3.0)) < 1e-12);
    /// ```
    ///
    /// # Cost
    /// O(1).
    pub fn pivot_motion(&self, axis: Vec3, angle: f64, factor: f64, shift: Vec3) -> Transform {
        Transform::from_rotation_about(self.origin, axis, angle)
            .then(&Transform::from_scale_about(self.origin, factor))
            .then(&Transform::from_translation(self.global_vector(shift)))
    }

    /// The vector a·x + b·y of the plane of x and y for d = (a, b), e.g. a direction in the parameter plane of a plane
    /// mapped into space.
    pub fn in_plane(&self, d: Vec2) -> Vec3 {
        self.x * d.x + self.y * d.y
    }

    /// This frame seen in the parameter plane of `plane`: the origin in its coordinates, x projected and normalized, y
    /// the projected x turned by ±90° towards the projected y, so that the invariant of [`Frame2`] holds exactly. For
    /// a frame tilted against the plane, e.g. of an edge that lies on it only within its tolerance, the axes in the
    /// plane are no longer shortened; the curve on them deviates from the projection by about s²·r/2 for a tilt s and
    /// a size r, far below that tolerance.
    ///
    /// # Preconditions
    /// The x axis is not perpendicular to `plane`.
    ///
    /// # Cost
    /// O(1), one square root.
    pub fn frame2_in(&self, plane: &Frame) -> Frame2 {
        let Some(x) = plane.local_vector(self.x).xy().normalized() else {
            panic!("the x axis of a frame perpendicular to a plane has no image in it: {self:?} in {plane:?}");
        };
        let turned = x.perpendicular();
        let y = match compare_exact(
            plane.local_vector(self.y).xy().dot(turned),
            0.0,
            "the y axis of a frame nearly in the plane against its turned x axis, which is ±1",
        ) {
            Ordering::Greater | Ordering::Equal => turned,
            Ordering::Less => -turned,
        };
        Frame2::new(plane.local(self.origin).xy(), x, y)
    }

    /// The radial direction r(angle) = cos(angle)·x + sin(angle)·y.
    pub fn radial(&self, angle: f64) -> Vec3 {
        self.radial_derivative(angle, 0)
    }

    /// The k-th derivative of the radial direction: r, r′ = −sin·x + cos·y, r″ = −r, r‴ = −r′, repeating.
    pub fn radial_derivative(&self, angle: f64, k: usize) -> Vec3 {
        let (c, s) = cos_sin_derivative(angle, k);
        self.in_plane(Vec2::new(c, s))
    }

    /// Ranges of the coordinates of the radial direction r(t) = cos t·x + sin t·y and of its derivative r′(t) for
    /// every t in [t0, t1]: per coordinate the [`Wave`] of the stored axes and its derivative ([`Wave::derivative`]),
    /// each enclosed and rounded outward ([`Wave::enclosure`]), which holds the exact values for the axes as stored.
    /// The higher derivatives repeat these with signs ([`cos_sin_derivative_of`]).
    ///
    /// # Preconditions
    /// t0 ≤ t1, both finite.
    ///
    /// # Cost
    /// Six enclosures of a wave, twelve sines and cosines.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    ///
    /// // Over a quarter turn from x the radial direction runs from x to y: its x coordinate falls from 1 to 0, and
    /// // its derivative −sin t·x + cos t·y has the x coordinate −sin t, from 0 to −1.
    /// let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let [r, slope] = f.radial_enclosures(0.0, std::f64::consts::FRAC_PI_2);
    /// assert!(r[0].lo() <= 0.0 && r[0].hi() >= 1.0 && r[0].hi() < 1.0 + 1e-15);
    /// assert!(slope[0].lo() <= -1.0 && slope[0].hi() >= 0.0 && slope[0].lo() > -1.0 - 1e-15);
    /// ```
    pub fn radial_enclosures(&self, t0: f64, t1: f64) -> [[Range; 3]; 2] {
        let waves: [Wave; 3] = std::array::from_fn(|c| Wave::new(0.0, self.x.component(c), self.y.component(c)));
        [
            waves.map(|w| w.enclosure(t0, t1)),
            waves.map(|w| w.derivative().enclosure(t0, t1)),
        ]
    }

    /// Enclosures over [u0, u1] × V of the partial derivatives of a surface of revolution about the axis of the frame,
    /// S(u, v) = o + A(v)·r(u) + B(v)·z: ∂uⁱ ∂vʲ S = A⁽ʲ⁾(v)·r⁽ⁱ⁾(u) + δᵢ₀·B⁽ʲ⁾(v)·z per coordinate, on ranges
    /// ([`DerivativeEnclosures`]). `along[j]` holds A⁽ʲ⁾(v) and `height[j]` holds B⁽ʲ⁾(v) for every v in V, j = 0 … 4;
    /// the parts in u from r and r′ ([`Frame::radial_enclosures`]), which repeat as the cosine and the sine do: r⁽ⁱ⁾ is
    /// the first entry of [`cos_sin_derivative_of`] with r in the place of the cosine and −r′ in that of the sine. The
    /// products of ranges of u and of
    /// v hold every pair, the box being their product. The one place of the derivatives of the cylinder, the cone, the
    /// sphere and the torus.
    ///
    /// # Preconditions
    /// u0 ≤ u1, both finite; the ranges hold what they name over V.
    ///
    /// # Cost
    /// Two enclosures of the radial direction (twelve sines and cosines) and some 100 operations on ranges; no
    /// allocation.
    pub fn revolution_enclosures(
        &self,
        u0: f64,
        u1: f64,
        along: [Range; 5],
        height: [Range; 5],
    ) -> DerivativeEnclosures {
        let [radial, slope] = self.radial_enclosures(u0, u1);
        let r = |i: usize| -> [Range; 3] {
            std::array::from_fn(|c| cos_sin_derivative_of((slope[c].scaled(-1.0), radial[c]), i).0)
        };
        let z = Range::coordinates_of(self.z);
        DerivativeEnclosures::from_fn(|i, j| {
            let ri = r(i);
            std::array::from_fn(|c| {
                let term = along[j].times(ri[c]);
                if i == 0 { term.plus(height[j].times(z[c])) } else { term }
            })
        })
    }

    /// The unit direction at `azimuth` about the axis and `elevation` above the plane of x and y:
    /// cos(elevation)·r(azimuth) + sin(elevation)·z, e.g. from the centre of a sphere to the point at longitude u and
    /// latitude v.
    pub fn direction_at(&self, azimuth: f64, elevation: f64) -> Vec3 {
        let (s, c) = sin_cos(elevation);
        self.radial(azimuth) * c + self.z * s
    }

    /// For a point in local coordinates: its distance from the axis and the unit direction from the axis towards it,
    /// perpendicular to the axis (the radial at its azimuth); x for a point on the axis, where every direction is one.
    pub fn radial_of(&self, local: Vec3) -> (f64, Vec3) {
        let rho = local.radial_distance();
        let direction = if compare_exact(
            rho,
            0.0,
            "a length as computed: only 0 has no direction, any other is the direction from the axis",
        ) == Ordering::Greater
        {
            self.in_plane(local.xy()) * (1.0 / rho)
        } else {
            self.x
        };
        (rho, direction)
    }

    /// The coordinates of the point `p` in the half plane through the axis at `angle`: along r(angle) and along z.
    /// For a surface of revolution, the plane of the profile through the u line at `angle`.
    pub fn in_half_plane(&self, p: Vec3, angle: f64) -> Vec2 {
        let d = p - self.origin;
        Vec2::new(d.dot(self.radial(angle)), d.dot(self.z))
    }

    /// How the box `b` lies about the axis, see [`AxialSpread`]: the centre of the box in the coordinates of the
    /// frame, the largest distance of a corner from the line through the centre along z (the distance from a line is
    /// convex, so over the box it is largest at a corner), and the extent of the box along z.
    ///
    /// # Preconditions
    /// `b` is finite and not empty.
    ///
    /// # Cost
    /// O(1): eight corners.
    pub fn spread_of(&self, b: &Box3) -> AxialSpread {
        assert!(
            b.is_finite() && !b.is_empty(),
            "a box spreads about an axis if it is finite and not empty, got {b:?}"
        );
        let centre = b.center();
        let local = self.local(centre);
        let radius = largest_exact(
            b.corners()
                .iter()
                .map(|&k| (k - centre).perpendicular_to(self.z).length()),
            0.0,
            "distances of the corners, the largest of which bounds the box; a tie changes nothing",
        );
        let (lo, hi) = b.extent_along(self.z);
        let base = self.origin.dot(self.z);
        AxialSpread {
            azimuth: local.azimuth(),
            distance: local.radial_distance(),
            radius,
            heights: (lo - base, hi - base),
        }
    }

    /// True if `other` is the same coordinate system within the resolutions: the origins at most
    /// [`LINEAR_RESOLUTION`] apart, every axis within [`ANGULAR_RESOLUTION`] of the other's (the distance of unit
    /// vectors, the angle between them for small angles), and both mirrored or both not. E.g. a placement that maps
    /// one frame onto the other moves nothing.
    ///
    /// # Cost
    /// O(1).
    pub fn coincides(&self, other: &Frame) -> bool {
        self.origin.coincides(other.origin, LINEAR_RESOLUTION)
            && self.x.coincides(other.x, ANGULAR_RESOLUTION)
            && self.y.coincides(other.y, ANGULAR_RESOLUTION)
            && self.z.coincides(other.z, ANGULAR_RESOLUTION)
            && self.mirrored == other.mirrored
    }

    /// The angle φ by which the axes of this frame are those of `other` turned about their common z: x = r_o(φ) and
    /// y = r_o′(φ), with r_o the radial direction of `other` ([`Frame::radial`]) and its derivative, each within
    /// [`ANGULAR_RESOLUTION`], z within it of the z of `other`, and both frames mirrored or both not; the origins
    /// anywhere. Then r(u) = r_o(u + φ) for every u: the angle about the axis of a surface of revolution placed by
    /// this frame is the one about `other` less φ. Empty where the axes differ otherwise (another z, or y turned the
    /// other way about it).
    ///
    /// # Cost
    /// O(1), one arc tangent.
    pub fn turn_onto(&self, other: &Frame) -> Option<f64> {
        if self.mirrored != other.mirrored || !self.z.coincides(other.z, ANGULAR_RESOLUTION) {
            return None;
        }
        let turn = atan2(self.x.dot(other.y), self.x.dot(other.x));
        let turned = self.x.coincides(other.radial(turn), ANGULAR_RESOLUTION)
            && self.y.coincides(other.radial_derivative(turn, 1), ANGULAR_RESOLUTION);
        turned.then_some(turn)
    }

    /// How this frame lies on `other` along their common axis: (φ, h) with the axes turned by φ as
    /// [`Frame::turn_onto`] gives it and the origin at the height h on the axis of `other`, off it within
    /// [`LINEAR_RESOLUTION`]. Then a surface of revolution placed by this frame is the one placed by `other` with u
    /// moved by φ and its origin moved by h along the axis. Empty where the axes are not turned about a common axis.
    ///
    /// # Cost
    /// O(1), one arc tangent and one square root.
    pub fn along_axis_of(&self, other: &Frame) -> Option<(f64, f64)> {
        let turn = self.turn_onto(other)?;
        let offset = self.origin - other.origin;
        let height = offset.dot(other.z);
        let on_axis = classify((offset - other.z * height).length(), LINEAR_RESOLUTION) == Comparison::Within;
        on_axis.then_some((turn, height))
    }
}

/// How a box lies about the axis of a frame (the line through its origin along z), seen along the axis: its
/// projection onto the plane of x and y lies in the disk of radius `radius` about the projection of its centre, which
/// lies at the distance `distance` from the axis at the angle `azimuth` (from x towards y); along the axis the box
/// spans the local heights `heights`. For the directions that a surface of revolution takes over a box, e.g. the
/// gradient of its signed distance, which turns about the axis with the point.
///
/// The disk runs through the farthest projected corner, so for a small box its half angle asin(radius / distance)
/// exceeds the spread of the corners by at most the ratio of the circumradius of the projection to its inradius (√2
/// for a square seen along the axis).
///
/// Invariant: `distance` ≥ 0, `radius` ≥ 0, `heights.0` ≤ `heights.1`. Established by [`Frame::spread_of`].
///
/// # Cost
/// 40 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxialSpread {
    /// The angle about the axis of the centre of the box, in (−π, π]; 0 on the axis.
    pub azimuth: f64,
    /// The distance of the centre of the box from the axis.
    pub distance: f64,
    /// The radius of the disk about the projected centre that holds the projection of the box.
    pub radius: f64,
    /// The smallest and the largest local z of the points of the box.
    pub heights: (f64, f64),
}

impl AxialSpread {
    /// The half angle about the axis within which every point of the box lies from the azimuth of its centre:
    /// asin(radius / distance), the angle under which the disk appears from the axis. Empty where the disk reaches
    /// the axis (radius ≥ distance), whose points take every angle, and where it reaches it within the
    /// [`LINEAR_RESOLUTION`]: no angle is the answer that holds either way.
    ///
    /// # Cost
    /// O(1).
    pub fn half_angle(&self) -> Option<f64> {
        ball_half_angle(self.radius, self.distance)
    }

    /// The range of the distances from the axis of the points of the box: [max(distance − radius, 0), distance +
    /// radius], by the triangle inequality in the plane of the disk.
    ///
    /// # Cost
    /// O(1).
    pub fn distances(&self) -> (f64, f64) {
        (
            larger_exact(
                self.distance - self.radius,
                0.0,
                "a distance from the axis is not negative, where the disk reaches across it 0; a tie changes nothing",
            ),
            self.distance + self.radius,
        )
    }
}

/// A coordinate system in the parameter plane: an origin and two unit axes, y = x turned by +90° or −90°, so that a
/// circle may run clockwise in (u, v) and still keep the parameter of its circle in space.
///
/// Invariant: `x` is a unit vector and `y` is `x` turned by ±90°, within [`ANGULAR_RESOLUTION`]. Established by
/// [`Frame2::new`].
///
/// # Cost
/// 48 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame2 {
    origin: Vec2,
    x: Vec2,
    y: Vec2,
}

impl Frame2 {
    /// The frame with these axes.
    ///
    /// # Preconditions
    /// `x` is a unit vector and `y` is `x` turned by +90° or −90°, within [`ANGULAR_RESOLUTION`].
    pub fn new(origin: Vec2, x: Vec2, y: Vec2) -> Frame2 {
        // Over the lever 1: the invariant bounds the angle itself.
        assert!(
            x.is_unit() && y.is_unit() && x.is_perpendicular_within(y, 1.0, ANGULAR_RESOLUTION),
            "the axes of a frame in the plane are perpendicular unit vectors, got {x:?} and {y:?}"
        );
        Frame2 { origin, x, y }
    }

    /// The origin.
    pub fn origin(&self) -> Vec2 {
        self.origin
    }

    /// The first axis.
    pub fn x(&self) -> Vec2 {
        self.x
    }

    /// The second axis.
    pub fn y(&self) -> Vec2 {
        self.y
    }

    /// True if y is x turned by −90°: a curve on this frame runs clockwise.
    pub fn is_mirrored(&self) -> bool {
        compare_exact(
            self.x.cross(self.y),
            0.0,
            "the cross product of perpendicular unit axes is ±1 within the resolution, its sign far from the rounding",
        ) == Ordering::Less
    }

    /// The point with the coordinates `local`: origin + a·x + b·y.
    pub fn global(&self, local: Vec2) -> Vec2 {
        self.origin + self.x * local.x + self.y * local.y
    }

    /// The direction with the coordinates `local`: a·x + b·y, without the origin, as [`Frame2::global`] moves the
    /// difference of two points.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame2;
    /// use pm_numerics::Vec2;
    ///
    /// let frame = Frame2::new(Vec2::new(5.0, 5.0), Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0));
    /// assert_eq!(frame.global_vector(Vec2::new(1.0, 2.0)), Vec2::new(-2.0, 1.0));
    /// let (a, b) = (Vec2::new(1.0, 2.0), Vec2::new(4.0, -1.0));
    /// assert_eq!(frame.global(b) - frame.global(a), frame.global_vector(b - a));
    /// ```
    pub fn global_vector(&self, local: Vec2) -> Vec2 {
        self.x * local.x + self.y * local.y
    }

    /// The coordinates of `p` in this frame.
    pub fn local(&self, p: Vec2) -> Vec2 {
        let d = p - self.origin;
        Vec2::new(d.dot(self.x), d.dot(self.y))
    }

    /// The radial direction r(angle) = cos(angle)·x + sin(angle)·y, as [`Frame::radial`] in the plane.
    pub fn radial(&self, angle: f64) -> Vec2 {
        self.radial_derivative(angle, 0)
    }

    /// The k-th derivative of the radial direction, as [`Frame::radial_derivative`] in the plane.
    pub fn radial_derivative(&self, angle: f64, k: usize) -> Vec2 {
        let (c, s) = cos_sin_derivative(angle, k);
        self.x * c + self.y * s
    }

    /// The same frame with the origin moved by `d`.
    pub fn shifted(&self, d: Vec2) -> Frame2 {
        Frame2 {
            origin: self.origin + d,
            ..*self
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use pm_numerics::Mat3;

    use super::*;

    #[test]
    fn a_global_vector_has_the_components_of_its_local_vector() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(1.0, 1.0, 0.0), Vec3::Z).expect("a frame");
        let v = Vec3::new(0.5, -2.0, 4.0);
        assert!(frame.local_vector(frame.global_vector(v)).dist(v) < 1e-12);
        assert!(frame.global(v).dist(frame.origin() + frame.global_vector(v)) < 1e-12);
    }

    #[test]
    fn a_pivot_motion_keeps_the_pivot_under_the_turn_and_the_scaling_and_shifts_along_the_axes() {
        let frame = Frame::new(Vec3::new(1.0, 2.0, 0.0), Vec3::Z, Vec3::Y).expect("a frame");
        // The turn and the scaling keep the origin; the shift is along the frame's axes (x of the frame is y).
        let still = frame.pivot_motion(frame.z(), FRAC_PI_2, 2.0, Vec3::ZERO);
        assert!(still.apply_point(frame.origin()).dist(frame.origin()) < 1e-12);
        let shifted = frame.pivot_motion(frame.z(), 0.0, 1.0, Vec3::new(3.0, 0.0, 0.0));
        assert!(shifted.apply_point(frame.origin()).dist(Vec3::new(1.0, 5.0, 0.0)) < 1e-12);
        // A point one along x of the frame, turned a quarter about z and scaled by 2, lies two along y of the frame.
        let p = frame.global(Vec3::new(1.0, 0.0, 0.0));
        assert!(still.apply_point(p).dist(frame.global(Vec3::new(0.0, 2.0, 0.0))) < 1e-12);
    }

    #[test]
    fn the_world_frame_is_the_frame_of_its_axes() {
        assert_eq!(Frame::WORLD, Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"));
        assert!(!Frame::WORLD.is_mirrored());
    }

    #[test]
    fn the_stretch_bound_holds_every_unit_combination_of_the_axes() {
        // Against dense samples of unit vectors, the general case of the bound, for oblique, transformed and mirrored
        // frames; exactly 1 for the axes of space.
        let frames = [
            Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame"),
            Frame::new(Vec3::ZERO, Vec3::new(0.0, 0.6, 0.8), Vec3::new(1.0, 0.3, 0.1)).expect("a frame"),
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X)
                .expect("a frame")
                .transformed(&Transform::from_rotation(Vec3::new(1.0, 2.0, 3.0), 0.7)),
            Frame::new(Vec3::ZERO, Vec3::new(0.3, 0.1, 1.0), Vec3::Y)
                .expect("a frame")
                .transformed(&Transform::from_reflection(Vec3::ZERO, Vec3::new(1.0, 1.0, 0.0))),
        ];
        for f in frames {
            let bound = f.stretch_bound().value();
            assert!((1.0..1.0 + 1e-14).contains(&bound), "{bound}");
            for i in 0..=32 {
                for j in 0..=32 {
                    let (theta, phi) = (
                        std::f64::consts::PI * i as f64 / 32.0,
                        4.0 * FRAC_PI_2 * j as f64 / 32.0,
                    );
                    let ((st, ct), (sp, cp)) = (sin_cos(theta), sin_cos(phi));
                    let w = Vec3::new(st * cp, st * sp, ct);
                    let image = f.x() * w.x + f.y() * w.y + f.z() * w.z;
                    assert!(image.length() <= bound * (1.0 + 1e-15), "{image:?} for {w:?}");
                }
            }
        }
        assert_eq!(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X)
                .expect("a frame")
                .stretch_bound()
                .value(),
            1.0
        );
    }

    #[test]
    fn the_local_coordinates_over_numbers_are_those_of_the_frame_and_over_ranges_hold_them() {
        let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame");
        for p in [Vec3::new(0.3, -7.1, 2.25), Vec3::new(1e3, 0.1, -4.0)] {
            let numbers = frame.local_of([p.x, p.y, p.z]);
            let d = p - frame.origin();
            assert_eq!(numbers, [d.dot(frame.x()), d.dot(frame.y()), d.dot(frame.z())]);
            let ranges = frame.local_of([p.x, p.y, p.z].map(Range::point));
            for (r, x) in ranges.iter().zip(numbers) {
                assert!(r.lo() <= x && x <= r.hi(), "{x} outside {r:?}");
            }
        }
    }

    #[test]
    fn the_local_ranges_of_a_box_hold_the_local_coordinates_of_its_points_and_are_tight_at_its_corners() {
        let frame = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.2, 0.3, 1.0), Vec3::X).expect("a frame");
        let bounds = Box3::new(Vec3::new(-1.0, 0.5, 2.0), Vec3::new(3.0, 1.5, 2.5));
        let ranges = frame.local_ranges(&bounds);
        let mut seen = [(f64::INFINITY, f64::NEG_INFINITY); 3];
        for k in 0..8 {
            let pick = |bit: usize, lo: f64, hi: f64| if k & bit == 0 { lo } else { hi };
            let corner = Vec3::new(
                pick(1, bounds.min.x, bounds.max.x),
                pick(2, bounds.min.y, bounds.max.y),
                pick(4, bounds.min.z, bounds.max.z),
            );
            let local = frame.local(corner);
            for (axis, (range, seen)) in ranges.iter().zip(seen.iter_mut()).enumerate() {
                let c = local.component(axis);
                assert!(
                    range.lo() <= c + 1e-12 && c - 1e-12 <= range.hi(),
                    "{axis}: {c} outside {range:?}"
                );
                *seen = (seen.0.min(c), seen.1.max(c));
            }
        }
        for (range, seen) in ranges.iter().zip(seen) {
            assert!(
                (range.lo() - seen.0).abs() < 1e-12 && (range.hi() - seen.1).abs() < 1e-12,
                "{range:?}"
            );
        }
    }

    fn close(a: Vec3, b: Vec3) -> bool {
        a.coincides(b, 1e-12)
    }

    #[test]
    fn a_frame_in_a_plane_has_its_axes_and_its_origin_in_the_coordinates_of_the_plane() {
        let plane = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::Y).expect("frame");
        let frame = Frame::new(Vec3::new(4.0, 6.0, 3.0), Vec3::Z, Vec3::X).expect("frame");
        let image = frame.frame2_in(&plane);
        assert!((image.origin() - Vec2::new(4.0, -3.0)).length() <= 1e-12);
        assert!((image.x() - Vec2::new(0.0, -1.0)).length() <= 1e-12);
        assert!((image.y() - Vec2::new(1.0, 0.0)).length() <= 1e-12);
        assert!(!image.is_mirrored());
    }

    #[test]
    fn a_frame_seen_from_behind_its_plane_is_mirrored_in_it() {
        let plane = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame");
        let frame = Frame::new(Vec3::ZERO, -Vec3::Z, Vec3::X).expect("frame");
        assert!(frame.frame2_in(&plane).is_mirrored());
    }

    /// The projection of an axis tilted by s has the squared length 1 − s², which at s = 1e-5 is no unit vector for
    /// the invariant of [`Frame2`].
    #[test]
    fn a_frame_tilted_against_its_plane_has_unit_axes_in_it() {
        let tilt = 1e-5;
        let plane = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame");
        let frame = Frame::new(Vec3::ZERO, Vec3::new(tilt, tilt, 1.0), Vec3::X).expect("frame");
        assert!(!plane.local_vector(frame.x()).xy().is_unit());
        let image = frame.frame2_in(&plane);
        assert!(image.x().is_unit() && image.y().is_unit());
        assert!(!image.is_mirrored());
        assert!((image.x() - Vec2::new(1.0, 0.0)).length() <= tilt * tilt);
    }

    #[test]
    #[should_panic(expected = "has no image in it")]
    fn a_frame_with_its_x_axis_along_the_normal_of_a_plane_is_a_bug() {
        let plane = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame");
        Frame::new(Vec3::ZERO, Vec3::X, Vec3::Z)
            .expect("frame")
            .frame2_in(&plane);
    }

    #[test]
    fn a_frame_coincides_with_itself_within_the_resolutions_and_not_with_a_moved_turned_or_mirrored_one() {
        let f = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        assert!(f.coincides(&f));
        let nudged = f.transformed(&Transform::from_translation(Vec3::new(
            0.5 * LINEAR_RESOLUTION,
            0.0,
            0.0,
        )));
        assert!(f.coincides(&nudged));
        let moved = f.transformed(&Transform::from_translation(Vec3::new(
            2.0 * LINEAR_RESOLUTION,
            0.0,
            0.0,
        )));
        assert!(!f.coincides(&moved));
        let origin = f.origin();
        let turn = |angle: f64| {
            Transform::from_translation(-origin)
                .then(&Transform::from_rotation(Vec3::Z, angle))
                .then(&Transform::from_translation(origin))
        };
        assert!(f.coincides(&f.transformed(&turn(0.5 * ANGULAR_RESOLUTION))));
        assert!(!f.coincides(&f.transformed(&turn(1e-6))));
        let mirrored = Frame::from_axes(f.origin(), f.x(), f.y(), -f.z());
        assert!(!f.coincides(&mirrored));
    }

    #[test]
    fn a_frame_turned_about_its_z_and_moved_is_the_other_turned_by_the_angle_of_its_radial() {
        let f = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.3, -0.2, 1.0), Vec3::X).expect("not parallel");
        let origin = f.origin();
        let turn = |angle: f64| {
            Transform::from_translation(-origin)
                .then(&Transform::from_rotation(f.z(), angle))
                .then(&Transform::from_translation(origin + f.z() * 7.0 + f.x() * 2.0))
        };
        for angle in [0.0, 0.4, -2.5, 3.0] {
            let turned = f.transformed(&turn(angle));
            let phi = turned.turn_onto(&f).expect("turned about the common z");
            assert!((phi - angle).abs() < 1e-12, "{phi} against {angle}");
            for u in [0.0, 1.0, -2.0] {
                assert!((turned.radial(u) - f.radial(u + phi)).length() < 1e-12);
            }
        }
        assert!(f.turn_onto(&f).is_some_and(|phi| phi.abs() < 1e-15), "itself, unturned");
        let tilted = f.transformed(&Transform::from_rotation(f.x(), 1e-6));
        assert_eq!(tilted.turn_onto(&f), None, "another z");
        let flipped = Frame::from_axes(f.origin(), f.x(), -f.y(), -f.z());
        assert_eq!(flipped.turn_onto(&f), None, "another z, mirrored");
        let reversed = Frame::from_axes(f.origin(), f.x(), -f.y(), f.z());
        assert_eq!(reversed.turn_onto(&f), None, "y turned the other way about the same z");
    }

    #[test]
    fn a_frame_moved_along_the_axis_of_another_lies_at_its_height_and_one_beside_it_does_not() {
        let f = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.3, -0.2, 1.0), Vec3::X).expect("not parallel");
        let moved = |along: f64, beside: f64, angle: f64| {
            let origin = f.origin();
            f.transformed(
                &Transform::from_translation(-origin)
                    .then(&Transform::from_rotation(f.z(), angle))
                    .then(&Transform::from_translation(origin + f.z() * along + f.x() * beside)),
            )
        };
        let (phi, h) = moved(-70.0, 0.0, 0.5).along_axis_of(&f).expect("on the axis");
        assert!((phi - 0.5).abs() < 1e-12 && (h + 70.0).abs() < 1e-12, "{phi} {h}");
        assert!(moved(3.0, 0.5 * LINEAR_RESOLUTION, 0.0).along_axis_of(&f).is_some());
        assert_eq!(moved(3.0, 2.0 * LINEAR_RESOLUTION, 0.0).along_axis_of(&f), None);
        let tilted = f.transformed(&Transform::from_rotation(f.x(), 1e-6));
        assert_eq!(tilted.along_axis_of(&f), None);
    }

    #[test]
    fn new_builds_a_right_handed_frame() {
        let f = Frame::new(
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(0.0, 0.0, 2.0),
            Vec3::new(1.0, 1.0, 5.0),
        )
        .expect("the hint is not parallel to z");
        assert!(close(f.z(), Vec3::Z));
        assert!(close(f.x(), Vec3::new(1.0, 1.0, 0.0) * (1.0 / pm_numerics::sqrt(2.0))));
        assert!(close(f.y(), f.z().cross(f.x())));
        assert!(!f.is_mirrored());
        assert_eq!(f.sigma(), 1.0);
    }

    #[test]
    fn new_is_empty_for_a_parallel_hint() {
        assert_eq!(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::ZERO), None);
        assert_eq!(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::new(0.0, 0.0, -3.0)), None);
    }

    #[test]
    fn a_hint_just_outside_parallel_gives_the_same_frame_as_its_perpendicular_part() {
        // Tilt the axis towards either side of the hint. The square of the tilt is lost in the length of z.
        for sign in [-1.0, 1.0] {
            let tilted = |angle: f64| Vec3::Y + Vec3::Z * (sign * angle);
            let hint = Vec3::Y;
            assert!(Frame::new(Vec3::ZERO, tilted(ANGULAR_RESOLUTION / 2.0), hint).is_none());
            let angle = 2.0 * ANGULAR_RESOLUTION;
            let z = tilted(angle);
            let across = Vec3::Y * angle - Vec3::Z * sign;
            let expected = Frame::new(Vec3::ZERO, z, across).expect("perpendicular to z");
            let frame = Frame::new(Vec3::ZERO, z, hint).expect("outside the angular resolution");
            assert!(frame.coincides(&expected), "{frame:?} versus {expected:?}");
        }
    }

    #[test]
    fn a_nearly_parallel_hint_on_an_oblique_axis_keeps_the_axes_orthonormal() {
        let z = Vec3::new(1.0, 2.0, 3.0);
        let hint = -z + Vec3::X * (2.0 * ANGULAR_RESOLUTION * z.length());
        let frame = Frame::new(Vec3::ZERO, z, hint).expect("outside the angular resolution");
        let checked = Frame::from_axes(frame.origin(), frame.x(), frame.y(), frame.z());
        assert_eq!(frame, checked);
        assert!(frame.x().dot(hint) > 0.0);
    }

    #[test]
    fn local_and_global_are_inverse() {
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        let p = Vec3::new(3.0, 4.0, -5.0);
        assert!(close(f.global(f.local(p)), p));
    }

    #[test]
    fn local_vector_ignores_the_origin() {
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        let (a, b) = (Vec3::new(3.0, 4.0, -5.0), Vec3::new(-1.0, 2.0, 7.0));
        assert!(close(f.local_vector(a - b), f.local(a) - f.local(b)));
        let l = f.local_vector(Vec3::new(2.0, 0.0, 1.0));
        assert!(close(f.x() * l.x + f.y() * l.y + f.z() * l.z, Vec3::new(2.0, 0.0, 1.0)));
    }

    #[test]
    fn the_azimuth_of_local_coordinates_inverts_radial() {
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        for angle in [0.0, 1.0, 3.0, -2.5] {
            let p = f.origin() + f.radial(angle) * 2.0 + f.z() * 0.7;
            assert!((f.local(p).azimuth() - angle).abs() < 1e-14, "{angle}");
        }
    }

    #[test]
    fn a_reflection_toggles_mirrored() {
        let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let mirror = Transform::new(
            Mat3::from_rows(Vec3::new(-1.0, 0.0, 0.0), Vec3::Y, Vec3::Z),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let g = f.transformed(&mirror);
        assert!(g.is_mirrored());
        assert_eq!(g.sigma(), -1.0);
        assert!(close(g.x(), -Vec3::X));
        assert!(close(g.origin(), Vec3::X));
        assert_eq!(Frame::from_axes(g.origin(), g.x(), g.y(), g.z()), g);
    }

    #[test]
    fn a_scaling_moves_the_origin_and_keeps_the_axes() {
        let f = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let scaled = f.transformed(&Transform::from_scale(2.0));
        assert!(close(scaled.origin(), Vec3::new(2.0, 4.0, 6.0)));
        assert_eq!((scaled.x(), scaled.y(), scaled.z()), (f.x(), f.y(), f.z()));
        let motion = Transform::from_rotation(Vec3::new(1.0, 1.0, 0.0), 0.6);
        let general = f.transformed(&motion.then(&Transform::from_scale(3.0)));
        let rigid = f.transformed(&motion);
        assert!(
            close(general.x(), rigid.x()) && close(general.z(), rigid.z()),
            "the rigid motion is the factor 1"
        );
    }

    #[test]
    fn radial_derivatives_repeat_every_four() {
        let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert!(close(f.radial(FRAC_PI_2), Vec3::Y));
        assert!(close(f.radial_derivative(0.0, 1), Vec3::Y));
        assert!(close(f.radial_derivative(0.3, 2), -f.radial(0.3)));
        assert!(close(f.radial_derivative(0.3, 5), f.radial_derivative(0.3, 1)));
        assert_eq!(f.radial_derivative(0.3, 0), f.radial(0.3));
    }

    #[test]
    fn to_world_maps_local_coordinates_like_global() {
        let f = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        let local = Vec3::new(0.5, -2.0, 4.0);
        assert!(close(f.to_world().apply_point(local), f.global(local)));
        assert!(close(f.to_world().inverse().apply_point(f.global(local)), local));
    }

    #[test]
    fn in_plane_combines_the_first_two_axes() {
        let f = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, Vec3::Z).expect("not parallel");
        assert_eq!(f.in_plane(Vec2::new(2.0, -1.0)), f.x() * 2.0 + f.y() * -1.0);
        assert_eq!(f.in_plane(Vec2::ZERO), Vec3::ZERO);
        assert!(close(
            f.in_plane(Vec2::new(0.6, 0.8)),
            f.global(Vec3::new(0.6, 0.8, 0.0)) - f.origin()
        ));
    }

    #[test]
    fn radial_in_the_plane_matches_the_radial_in_space() {
        let f2 = Frame2::new(Vec2::new(1.0, -1.0), Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0));
        let f3 = Frame::from_axes(Vec3::ZERO, Vec3::Y, -Vec3::X, Vec3::Z);
        for k in 0..5 {
            let (planar, spatial) = (f2.radial_derivative(0.3, k), f3.radial_derivative(0.3, k));
            assert_eq!((planar.x, planar.y), (spatial.x, spatial.y));
        }
        assert_eq!(f2.radial(0.3), f2.radial_derivative(0.3, 0));
        assert!((f2.radial(FRAC_PI_2) - f2.y()).length() <= 1e-15);
    }

    #[test]
    fn direction_at_azimuth_and_elevation() {
        let f = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Y, Vec3::Z).expect("not parallel");
        assert!(close(f.direction_at(0.0, 0.0), f.x()));
        assert!(close(f.direction_at(1.2, FRAC_PI_2), f.z()));
        assert!(close(f.direction_at(FRAC_PI_2, 0.0), f.radial(FRAC_PI_2)));
        let d = f.direction_at(0.4, -0.9);
        assert!(d.is_unit());
        assert!((f.local_vector(d).azimuth() - 0.4).abs() <= 1e-12);
        assert!((d.dot(f.z()) - pm_numerics::sin(-0.9)).abs() <= 1e-12);
    }

    #[test]
    fn radial_of_inverts_the_radial_direction() {
        let f = Frame::new(Vec3::new(1.0, -1.0, 0.5), Vec3::new(0.0, 1.0, 1.0), Vec3::X).expect("not parallel");
        let local = Vec3::new(1.5 * pm_numerics::cos(0.8), 1.5 * pm_numerics::sin(0.8), -4.0);
        let (rho, direction) = f.radial_of(local);
        assert!((rho - 1.5).abs() <= 1e-12);
        assert!(close(direction, f.radial(0.8)));
        assert_eq!(f.radial_of(Vec3::new(0.0, 0.0, 2.0)), (0.0, f.x()));
    }

    #[test]
    fn coordinates_in_the_half_plane_through_the_axis() {
        let f = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
        let p = f.origin() + f.radial(0.6) * 2.5 + f.z() * -1.25;
        let h = f.in_half_plane(p, 0.6);
        assert!((h.x - 2.5).abs() <= 1e-12 && (h.y + 1.25).abs() <= 1e-12);
        let opposite = f.in_half_plane(p, 0.6 + std::f64::consts::PI);
        assert!((opposite.x + 2.5).abs() <= 1e-12 && (opposite.y + 1.25).abs() <= 1e-12);
    }

    /// The points of a grid of `n` per direction over the box, its corners included.
    fn grid(b: &Box3, n: usize) -> Vec<Vec3> {
        let at = |i: usize, lo: f64, hi: f64| lo + (hi - lo) * i as f64 / (n - 1) as f64;
        let mut points = Vec::with_capacity(n * n * n);
        for i in 0..n {
            for j in 0..n {
                for k in 0..n {
                    points.push(Vec3::new(
                        at(i, b.min.x, b.max.x),
                        at(j, b.min.y, b.max.y),
                        at(k, b.min.z, b.max.z),
                    ));
                }
            }
        }
        points
    }

    #[test]
    fn the_spread_of_a_box_about_the_axis_holds_every_point_of_the_box() {
        let f = Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.3, 1.0, 0.2), Vec3::X).expect("not parallel");
        let off_axis = Box3::new(Vec3::new(4.0, 1.0, -1.0), Vec3::new(5.0, 1.5, 0.5));
        let s = f.spread_of(&off_axis);
        let angle = s.half_angle().expect("the box lies off the axis");
        let (near, far) = s.distances();
        for p in grid(&off_axis, 7) {
            let l = f.local(p);
            let turn = crate::unroll(l.azimuth(), s.azimuth, std::f64::consts::TAU) - s.azimuth;
            assert!(turn.abs() <= angle + 1e-12, "{turn} beyond {angle}");
            let rho = l.radial_distance();
            assert!(
                near - 1e-12 <= rho && rho <= far + 1e-12,
                "{rho} outside [{near}, {far}]"
            );
            assert!(s.heights.0 - 1e-12 <= l.z && l.z <= s.heights.1 + 1e-12);
        }
        // A cube about the axis: every angle, and the distances start at the axis.
        let around = Box3::new(
            f.origin() - Vec3::new(1.0, 1.0, 1.0),
            f.origin() + Vec3::new(1.0, 1.0, 1.0),
        );
        let s = f.spread_of(&around);
        assert_eq!(s.half_angle(), None);
        assert_eq!(s.distances().0, 0.0);
    }

    #[test]
    fn the_spread_of_a_box_seen_along_its_edges_is_its_half_diagonal_across() {
        // A frame along z and a box of 2 × 4 × 10 at the distance 10 along x: the disk runs through the corners of the
        // rectangle of 2 × 4, the height does not count.
        let f = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let b = Box3::new(Vec3::new(9.0, -2.0, 3.0), Vec3::new(11.0, 2.0, 13.0));
        let s = f.spread_of(&b);
        assert_eq!((s.azimuth, s.distance, s.heights), (0.0, 10.0, (3.0, 13.0)));
        assert!((s.radius - pm_numerics::sqrt(5.0)).abs() <= 1e-15);
        assert!(
            (s.half_angle().expect("off the axis") - pm_numerics::asin(pm_numerics::sqrt(5.0) / 10.0)).abs() <= 1e-15
        );
    }

    #[test]
    fn frame2_may_be_clockwise() {
        let f = Frame2::new(Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0));
        assert!(f.is_mirrored());
        let p = Vec2::new(3.0, -2.0);
        assert!((f.global(f.local(p)) - p).length() < 1e-15);
        assert_eq!(f.shifted(Vec2::new(1.0, 0.0)).origin(), Vec2::new(2.0, 1.0));
    }

    #[test]
    #[should_panic(expected = "perpendicular unit vectors")]
    fn frame2_rejects_oblique_axes() {
        Frame2::new(Vec2::ZERO, Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0));
    }
}
