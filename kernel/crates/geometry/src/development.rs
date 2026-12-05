//! The development of a surface: the map of its parameter plane onto a plane that keeps every length on the surface,
//! where the surface can be unrolled (where it is developable, its Gaussian curvature zero). E.g. the flat pattern of a
//! cylinder or a cone, on which a sketch is drawn as on a plane and lies on the surface with its true lengths. The same
//! type holds the other maps of a flattening, which keep lengths only in part or as far as the surface allows.
//!
//! **The rule.** A piece of a surface is developable if a development exists whose change of lengths stays within
//! [`LINEAR_RESOLUTION`] over the piece. The development is computed for every surface the same way (below), and the
//! change of lengths it has is measured. The plane, the cylinder and the cone have closed forms, which are what the
//! computation gives on them; they are its special cases and are tested against it.
//!
//! **Surfaces of revolution.** A surface whose parameter u turns about its axis and whose parameter v runs along its
//! meridians, with the length a·(v − v₀) along them, has maps in closed form that keep the meridians straight and at
//! their length: the parallels become parallel straight lines ([`Development::Strip`]) or concentric circles about one
//! point ([`Development::Sector`]). On a cylinder and a cone they are the developments; on a torus they change lengths
//! along the parallels only.
//!
//! **The computation.** In the plane of the development, a curve on the surface becomes the plane curve with the same
//! speed and the same geodesic curvature. With the orthonormal frame e₁ = S_u / |S_u|, e₂ = n × e₁ of the tangent
//! plane (n the normal S_u × S_v normalized), a step along a path has the coordinates (a, b) in (e₁, e₂), and the frame
//! turns relative to a frame carried parallel along the path at the rate ω = ⟨D e₁, e₂⟩: ω_u = ⟨S_uu, e₂⟩ / |S_u| per
//! unit of u and ω_v = ⟨S_uv, e₂⟩ / |S_u| per unit of v. The development P and the angle θ of the image of e₁ follow
//! P′ = Rot(θ)·(a, b) and θ′ = ω along the path. Where the curvature is zero the result does not depend on the path. The
//! computed development integrates along the u line through the middle of the region and from there along every v line
//! of a grid, and is the bicubic Hermite map through the nodes, with the derivatives the frame gives there. The grid is
//! refined until the map changes by less than [`LINEAR_RESOLUTION`] between two refinements. **The change of lengths** is
//! measured at the nodes inside the piece as the distance between the development reached along the two paths, u then
//! v and v then u: for a development that is isometric along its paths, the lengths of the other paths change by at
//! most that much.
//!
//! The development keeps the orientation of the parameter plane: its Jacobian has a positive determinant.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_numerics::{
    Box2, Comparison, LINEAR_RESOLUTION, Motion2, PARAMETER_RESOLUTION, TENTH, Vec2, Vec3, atan2, classify,
    compare_exact, compare_parameters, compare_with_tolerance, larger_exact, same_parameter, sin_cos, smaller_exact,
    sqrt,
};

use crate::circle2::Circle2;
use crate::domain::ParameterAxis;
use crate::eval::{PCurveEval, SurfaceEval};
use crate::frame::Frame2;
use crate::grid_map::{GridMap, GridNode};
use crate::line2::Line2;
use crate::pcurve::PCurve;
use crate::periodic::unroll;
use crate::singularity::{Singularity, SingularityKind};
use crate::surface::Surface;

/// The cells per direction of the first grid of a computed development. A surface without curvature in its parameter
/// lines (a cylinder) is matched by bicubic Hermite cells of any size, so the first grid is coarse; the refinement
/// adds cells where the parameter lines bend. Depends on nothing else.
pub const DEVELOPMENT_START_CELLS: usize = 8;

/// The finest cell of a computed development, as the extent of its grid in a direction over this many cells: a
/// direction is refined while one of its cells is wider. Each refinement halves the cells, and the error of a bicubic
/// Hermite map falls by 16 per halving: from the first grid of [`DEVELOPMENT_START_CELLS`], five refinements reduce it
/// by about 10⁶, the ratio of the size of a part to the accuracy of the map, [`LINEAR_RESOLUTION`]. A surface that
/// needs finer cells is not smooth enough to be unrolled within the accuracy. A surface with more spans than this, all
/// narrower than such a cell, keeps them: its grid has more cells, none finer than its spans need.
pub const DEVELOPMENT_MAX_CELLS: usize = 256;

/// The share of the size of the region by which the grid of a computed development reaches beyond it on each side in
/// a direction that does not close around the surface: a point of a sketch just beyond a Face, while a solve moves it,
/// still has a place on the surface. An eighth reaches beyond the curves that end at the boundary of a Face by more
/// than the steps a solve takes there. Depends on nothing else.
pub const DEVELOPMENT_MARGIN: f64 = 0.125;

/// The steps of the Gauss–Legendre method of two stages ([`gauss_step`], of the fourth order) per cell to start with,
/// before they are halved until two results agree. The error of a step falls by 16 per halving, and a cell of a refined grid is small against
/// the radii of curvature of the surface, so one step mostly agrees with two. Depends on nothing else.
pub const DEVELOPMENT_START_STEPS: usize = 1;

/// The most halvings of the steps along one cell: 2¹² steps per cell, beyond which the surface is not smooth enough
/// along the cell for the accuracy. Depends on nothing else.
pub const DEVELOPMENT_STEP_HALVINGS: u32 = 12;

/// The map of a surface into a plane: (u, v) ↦ (x, y), keeping the orientation of the parameter plane. A development
/// proper keeps every length: the plane, the strip of a cylinder, the sector of a cone, and a computed one. The other
/// maps keep lengths only in part.
///
/// Invariant: of a strip the radius and the scale positive and finite; of a sector all numbers finite, the rate κ not
/// zero and the scale positive; whoever builds a sector uses it only where (d₀ + a·(v − v₀))·κ ≥ 0, so that its
/// parallels have lengths. A computed development is established by [`Development::computed`].
///
/// # Cost
/// The closed forms at most 56 bytes; a computed one a pointer to its grid (about 64 bytes per node).
#[derive(Clone, Debug, PartialEq)]
pub enum Development {
    /// The plane, parametrized by arc length along orthonormal axes: (u, v) ↦ (u, v).
    Plane,
    /// The meridians of a surface of revolution as parallel straight lines: (u, v) ↦ (ρ·(u − u₀), a·(v − v₀)). A
    /// cylinder of radius r unrolls with ρ = r, a = 1 and u₀ = v₀ = 0 ([`Development::cylinder`]).
    Strip {
        /// ρ, the length in the plane per unit of u.
        radius: f64,
        /// a, the length along a meridian per unit of v.
        scale: f64,
        /// (u₀, v₀), the parameters that go to the origin.
        origin: Vec2,
        /// True if the surface closes along v, so that going once around along v moves the strip.
        closes_v: bool,
    },
    /// The meridians of a surface of revolution as rays from the origin of the plane and the parallels as circles
    /// about it: at the angle −κ·(u − u₀) and the signed distance d(v) = d₀ + a·(v − v₀), a negative one running the
    /// ray the other way. A parallel is then d(v)·κ long per unit of u. A cone with the radius r at v = 0 and the half
    /// angle α unrolls with d₀ = r / sin α, κ = sin α, a = 1 and u₀ = v₀ = 0 ([`Development::cone`]). Going once around
    /// turns the map by −2π·κ about the origin.
    Sector {
        /// d₀, the signed distance of the parallel v₀ from the origin.
        distance: f64,
        /// κ, the angle in the plane per unit of u.
        rate: f64,
        /// a, the length along a meridian per unit of v.
        scale: f64,
        /// (u₀, v₀), the parameters at the angle 0 and the distance d₀.
        origin: Vec2,
    },
    /// Computed on a grid over a region of any other surface.
    Computed(Arc<ComputedDevelopment>),
    /// Not a development: the map of least strain on a grid over a region of a surface that cannot be unrolled, which
    /// keeps lengths only where the surface allows, computed with the Faces around it (the flattening of a Surface
    /// Sketch). It keeps the orientation of the parameter plane where the flattening proved it.
    Strained(Arc<GridMap>),
}

/// Why a surface has no development over a region.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DevelopmentError {
    /// The surface is curved: the development reached along two paths differs by `deviation` (in model units) at a
    /// node inside the region, more than [`LINEAR_RESOLUTION`].
    NotDevelopable {
        /// The largest distance between the two developments of a node.
        deviation: f64,
    },
    /// The computation did not reach its accuracy: the surface is not regular over the region (S_u = 0 or S_u × S_v
    /// = 0, e.g. a pole) or not smooth enough for the finest grid.
    NotComputed,
}

impl Development {
    /// The development of `surface` over `region`, by the rule of the module: the closed form for a plane, a cylinder
    /// and a cone; for every other surface the computed development ([`Development::computed`]), if its change of
    /// lengths over the nodes for which `inside` holds is within [`LINEAR_RESOLUTION`].
    ///
    /// # Parameters
    /// - `surface`: the surface to unroll.
    /// - `region`: the box of the parameter plane the development is needed over, e.g. the box of a Face; a box as
    ///   wide as a period or wider closes around the surface in that direction.
    /// - `inside`: true for the parameters of the piece whose lengths count, e.g. the points of a Face; nodes outside
    ///   it are computed but not measured.
    ///
    /// # Returns
    /// The development.
    ///
    /// # Errors
    /// [`DevelopmentError::NotDevelopable`] for a curved piece; [`DevelopmentError::NotComputed`] where the computation
    /// fails ([`Development::computed`]).
    ///
    /// # Preconditions
    /// `region` is finite and not empty, inside the domain of `surface`.
    ///
    /// # Cost
    /// O(1) for the closed forms; [`Development::computed`] otherwise.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Cylinder, Development, Frame, Surface};
    /// use pm_numerics::{Box2, Vec2, Vec3};
    ///
    /// // A cylinder of radius 2 unrolls into a strip: a quarter turn is π long.
    /// let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    /// let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
    /// let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    /// let d = Development::of(&cylinder, region, |_| true).expect("a cylinder unrolls");
    /// let quarter = d.point(Vec2::new(std::f64::consts::FRAC_PI_2, 0.0));
    /// assert!((quarter.x - std::f64::consts::PI).abs() < 1e-15);
    /// ```
    pub fn of(surface: &Surface, region: Box2, inside: impl Fn(Vec2) -> bool) -> Result<Development, DevelopmentError> {
        match surface {
            Surface::Plane(_) => Ok(Development::Plane),
            Surface::Cylinder(c) => Ok(Development::cylinder(c.radius())),
            Surface::Cone(c) => Ok(Development::cone(c.radius(), sin_cos(c.half_angle()).0)),
            _ => Ok(Development::Computed(Arc::new(ComputedDevelopment::new(
                surface,
                region,
                Some(&inside),
                true,
            )?))),
        }
    }

    /// The development of the cylinder of radius r, u the angle and v the length along the axis: (u, v) ↦ (r·u, v).
    /// Going once around moves it by (2π·r, 0).
    ///
    /// # Preconditions
    /// r positive and finite.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Development;
    /// use pm_numerics::Vec2;
    ///
    /// assert_eq!(Development::cylinder(3.0).point(Vec2::new(2.0, 5.0)), Vec2::new(6.0, 5.0));
    /// ```
    pub fn cylinder(radius: f64) -> Development {
        Development::Strip {
            radius,
            scale: 1.0,
            origin: Vec2::ZERO,
            closes_v: false,
        }
    }

    /// The development of the cone with the radius r at v = 0 and the half angle α, u the angle and v the length along
    /// the generator: polar about the image of the apex at the origin, at the distance r / sin α + v from it (the
    /// distance along the generator) and at the angle −u·sin α.
    ///
    /// # Preconditions
    /// r positive and finite, sin α in (0, 1).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Development;
    /// use pm_numerics::Vec2;
    ///
    /// // The parallel v = 0 of a cone of radius 1 with sin α = 0.5 lies 2 from the apex.
    /// let cone = Development::cone(1.0, 0.5);
    /// assert!(cone.point(Vec2::ZERO).coincides(Vec2::new(2.0, 0.0), 1e-15));
    /// ```
    pub fn cone(radius: f64, sin_half_angle: f64) -> Development {
        Development::Sector {
            distance: radius / sin_half_angle,
            rate: sin_half_angle,
            scale: 1.0,
            origin: Vec2::ZERO,
        }
    }

    /// The computed development of `surface` over `region`, by the computation of the module, without deciding
    /// whether the surface is developable: the general case of which the closed forms of [`Development::of`] are
    /// special cases.
    ///
    /// # Parameters
    /// - `surface`: the surface to unroll.
    /// - `region`: the box of the parameter plane the development is needed over; as wide as a period or wider, it
    ///   closes around the surface in that direction, and the grid covers one period about its middle.
    ///
    /// # Returns
    /// The development computed on a grid over `region` widened by [`DEVELOPMENT_MARGIN`] in the directions that do
    /// not close around: up to a pole of the surface on the side of the region, not over it, and up to an end beyond
    /// which the surface is not evaluated ([`Surface::held_at_ends`]).
    ///
    /// # Errors
    /// [`DevelopmentError::NotComputed`] where the surface is not regular over the grid, or a grid whose cells are as
    /// fine as [`DEVELOPMENT_MAX_CELLS`] asks does not reach [`LINEAR_RESOLUTION`].
    ///
    /// # Preconditions
    /// As for [`Development::of`].
    ///
    /// # Cost
    /// Per refinement, O(cells²) integrations of a cell, each from [`DEVELOPMENT_START_STEPS`] steps of two
    /// evaluations of the second derivatives of the surface, on a surface with poles each with the test for one
    /// ([`Surface::pole_axis`], an evaluation per pole); about 15 000 evaluations for a grid of 32 × 32 without poles.
    pub fn computed(surface: &Surface, region: Box2) -> Result<Development, DevelopmentError> {
        Ok(Development::Computed(Arc::new(ComputedDevelopment::new(
            surface, region, None, true,
        )?)))
    }

    /// The development of `surface` integrated along the parameter lines on the first grid of [`Development::computed`]
    /// over `region`, neither refined nor measured: on a surface that cannot be unrolled, a map of the grid that keeps
    /// the lengths along the u line through its middle and along every v line, but not between the v lines, where the
    /// surface is curved. E.g. the start of a map of least strain.
    ///
    /// # Errors
    /// [`DevelopmentError::NotComputed`] where the surface is not regular over the grid.
    ///
    /// # Preconditions
    /// As for [`Development::of`].
    ///
    /// # Cost
    /// One grid of [`Development::computed`].
    pub fn integrated(surface: &Surface, region: Box2) -> Result<GridMap, DevelopmentError> {
        Ok(ComputedDevelopment::new(surface, region, None, false)?.grid)
    }

    /// The point of the development at the parameters `uv`.
    ///
    /// # Preconditions
    /// For a computed development, `uv` lies in the region it was computed over, in a direction that closes around in
    /// any of its copies; for a cone, `uv` lies beyond the apex (d(v) > 0).
    pub fn point(&self, uv: Vec2) -> Vec2 {
        match self {
            Development::Plane => uv,
            Development::Strip {
                radius, scale, origin, ..
            } => Vec2::new(radius * (uv.x - origin.x), scale * (uv.y - origin.y)),
            Development::Sector {
                distance,
                rate,
                scale,
                origin,
                ..
            } => {
                let (sin, cos) = sin_cos(-(uv.x - origin.x) * rate);
                Vec2::new(cos, sin) * (distance + scale * (uv.y - origin.y))
            }
            Development::Computed(c) => c.grid.point(uv),
            Development::Strained(grid) => grid.point(uv),
        }
    }

    /// True if the development is defined at `uv`, as [`Development::point`] requires: everywhere for the plane and a
    /// strip; for a sector where its parallel has a length, beyond the origin by more than the linear resolution; on its
    /// grid for a computed one (in a direction that closes around, in any of its copies).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Development;
    /// use pm_numerics::Vec2;
    ///
    /// let cone = Development::cone(1.0, 0.5);
    /// assert!(cone.covers(Vec2::new(0.3, -1.0)));
    /// assert!(!cone.covers(Vec2::new(0.3, -2.0)), "the apex, at v = -r / sin α");
    /// assert!(!cone.covers(Vec2::new(0.3, -3.0)), "beyond the apex");
    /// ```
    pub fn covers(&self, uv: Vec2) -> bool {
        match self {
            Development::Plane | Development::Strip { .. } => true,
            Development::Sector {
                distance,
                rate,
                scale,
                origin,
            } => {
                let beyond = (distance + scale * (uv.y - origin.y)) * side_of(*rate);
                match classify(beyond, LINEAR_RESOLUTION) {
                    Comparison::Greater => true,
                    // At the apex of a cone there is no direction, so the map has no point of its own there.
                    Comparison::Within | Comparison::Less => false,
                }
            }
            Development::Computed(c) => c.grid.holds(uv),
            Development::Strained(grid) => grid.holds(uv),
        }
    }

    /// The derivatives of the development by u and by v at `uv`: the images of S_u and S_v.
    ///
    /// # Preconditions
    /// As for [`Development::point`].
    pub fn jacobian(&self, uv: Vec2) -> [Vec2; 2] {
        match self {
            Development::Plane => [Vec2::X, Vec2::Y],
            Development::Strip { radius, scale, .. } => [Vec2::new(*radius, 0.0), Vec2::new(0.0, *scale)],
            Development::Sector {
                distance,
                rate,
                scale,
                origin,
                ..
            } => {
                let (sin, cos) = sin_cos(-(uv.x - origin.x) * rate);
                let at = distance + scale * (uv.y - origin.y);
                [Vec2::new(sin, -cos) * (at * rate), Vec2::new(cos, sin) * *scale]
            }
            Development::Computed(c) => c.grid.jacobian(uv),
            Development::Strained(grid) => grid.jacobian(uv),
        }
    }

    /// The second derivatives of the development at `uv`: by u twice, by u and v, by v twice. Where the u line contracts
    /// to a pole the derivative by u vanishes and is (v − v_pole) times the one by u and v nearby, so that the direction
    /// of that one there is the limit of the direction of the derivative by u, as for the surface
    /// ([`crate::Surface::u_direction`]).
    ///
    /// # Preconditions
    /// As for [`Development::point`].
    pub fn second_derivatives(&self, uv: Vec2) -> [Vec2; 3] {
        match self {
            Development::Plane | Development::Strip { .. } => [Vec2::ZERO; 3],
            Development::Sector {
                distance,
                rate,
                scale,
                origin,
                ..
            } => {
                let (sin, cos) = sin_cos(-(uv.x - origin.x) * rate);
                let at = distance + scale * (uv.y - origin.y);
                [
                    Vec2::new(cos, sin) * (-rate * rate * at),
                    Vec2::new(sin, -cos) * (rate * scale),
                    Vec2::ZERO,
                ]
            }
            Development::Computed(c) => c.grid.second_derivatives(uv),
            Development::Strained(grid) => grid.second_derivatives(uv),
        }
    }

    /// The parameters whose point is `p`, nearest `near` where several are: on a sector the angles of a point repeat
    /// with the full turn of the plane, which is not a period of the surface, and on a computed development Newton
    /// starts there.
    ///
    /// # Parameters
    /// - `p`: the point of the development.
    /// - `near`: the parameters to stay near, e.g. those of the point before along a curve.
    ///
    /// # Returns
    /// The parameters, or none on a sector at its origin and on a computed development outside its grid or where Newton
    /// does not converge.
    ///
    /// # Cost
    /// O(1) for the closed forms; up to [`NEWTON_MAX_STEPS`] steps of Newton, then a search over the nodes, for a
    /// computed one.
    pub fn parameters(&self, p: Vec2, near: Vec2) -> Option<Vec2> {
        match self {
            Development::Plane => Some(p),
            Development::Strip {
                radius, scale, origin, ..
            } => Some(Vec2::new(origin.x + p.x / radius, origin.y + p.y / scale)),
            Development::Sector {
                distance,
                rate,
                scale,
                origin,
            } => {
                let length = p.length();
                if compare_exact(length, 0.0, "the length of a vector, zero only at the apex exactly")
                    != Ordering::Greater
                {
                    return None;
                }
                // The point lies at the signed distance ±|p|, of the sign of κ, on the ray at the angle of ±p.
                let side = side_of(*rate);
                let angle = atan2(side * p.y, side * p.x);
                let u = unroll(origin.x - angle / rate, near.x, std::f64::consts::TAU / rate.abs());
                Some(Vec2::new(u, origin.y + (side * length - distance) / scale))
            }
            Development::Computed(c) => c.grid.parameters(p, near),
            Development::Strained(grid) => grid.parameters(p, near),
        }
    }

    /// The motion T of the development by which it continues once around the surface in the direction `axis` (0 for
    /// u, 1 for v): D(uv + P·e_axis) = T(D(uv)), P the period. None where the surface does not close in that
    /// direction, or a computed development was not computed over a whole period of it.
    ///
    /// # Parameters
    /// - `axis`: 0 for u, 1 for v.
    /// - `period`: the period of the surface in that direction.
    ///
    /// # Returns
    /// T, or none.
    pub fn period_motion(&self, axis: usize, period: f64) -> Option<Motion2> {
        match (self, axis) {
            (Development::Plane, _) => None,
            (Development::Strip { radius, .. }, 0) => Some(Motion2::translation(Vec2::new(radius * period, 0.0))),
            (
                Development::Strip {
                    scale, closes_v: true, ..
                },
                1,
            ) => Some(Motion2::translation(Vec2::new(0.0, scale * period))),
            (Development::Sector { rate, .. }, 0) => Some(Motion2::rotation_about(Vec2::ZERO, -period * rate)),
            (Development::Computed(c), _) => c.grid.period().filter(|(a, _, _)| *a == axis).map(|(_, _, t)| t),
            (Development::Strained(grid), _) => grid.period().filter(|(a, _, _)| *a == axis).map(|(_, _, t)| t),
            _ => None,
        }
    }

    /// The exact image of the curve `pcurve` of the parameter plane under the development, where a kind of curve in the
    /// plane represents it, with its parameter up to t′ = scale · t + shift, scale > 0, as
    /// [`PCurve::affine_image`]: on the plane and a strip, which are affine, the affine image; on a sector a meridian
    /// (a line with no step in u, e.g. a generator of a cone) goes to a line through its origin, and a parallel (a line
    /// with no step in v) to an arc about it; every other curve, and every curve under a computed development, has no
    /// exact image.
    ///
    /// # Returns
    /// The image and (scale, shift); none where no kind represents it, and for a parallel through the origin.
    ///
    /// # Cost
    /// As for [`PCurve::affine_image`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Development, Line2, PCurve, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// // A parallel of a cone with sin α = 0.5 and the radius 1 at v = 0: an arc of radius 2 about the apex.
    /// let cone = Development::cone(1.0, 0.5);
    /// let parallel = PCurve::Line2(Line2::new(Vec2::new(0.2, 0.0), Vec2::new(1.0, 0.0)));
    /// let (image, scale, shift) = cone.image(&parallel).expect("a parallel is an arc");
    /// assert!(matches!(image, PCurve::Circle2(_)));
    /// assert!(image.eval(scale * 0.7 + shift).coincides(cone.point(parallel.eval(0.7)), 1e-12));
    /// ```
    pub fn image(&self, pcurve: &PCurve) -> Option<(PCurve, f64, f64)> {
        match self {
            Development::Plane => pcurve.affine_image([Vec2::X, Vec2::Y], Vec2::ZERO),
            Development::Strip {
                radius, scale, origin, ..
            } => pcurve.affine_image(
                [Vec2::new(*radius, 0.0), Vec2::new(0.0, *scale)],
                Vec2::new(-radius * origin.x, -scale * origin.y),
            ),
            Development::Sector {
                distance,
                rate: kappa,
                scale: along,
                origin,
                ..
            } => {
                let PCurve::Line2(line) = pcurve else {
                    return None;
                };
                let (o, d) = (line.origin(), line.direction());
                if compare_exact(
                    d.x,
                    0.0,
                    "a step of a line in the parameter plane, exactly zero along a parameter line",
                ) == Ordering::Equal
                {
                    let radial = self.jacobian(o)[1];
                    return Some((PCurve::Line2(Line2::new(self.point(o), radial * d.y)), 1.0, 0.0));
                }
                if compare_exact(
                    d.y,
                    0.0,
                    "a step of a line in the parameter plane, exactly zero along a parameter line",
                ) != Ordering::Equal
                {
                    return None;
                }
                let side = side_of(*kappa);
                let radius = (distance + along * (o.y - origin.y)) * side;
                if compare_exact(
                    radius,
                    0.0,
                    "the distance from the apex along a generator, zero at the apex",
                ) != Ordering::Greater
                {
                    return None;
                }
                // The angle of the image is θ = −κ·(u − u₀), u = o.u + d.u · t: the frame turns the way θ runs. Where
                // the distances are negative the point lies on the ray at the angle θ run the other way.
                let rate = -kappa * d.x;
                let turning =
                    compare_exact(rate, 0.0, "a product of non-zero factors, its sign exact") == Ordering::Greater;
                let (y, sign) = if turning { (Vec2::Y, 1.0) } else { (-Vec2::Y, -1.0) };
                let circle = Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X * side, y * side), radius);
                Some((PCurve::Circle2(circle), sign * rate, sign * -kappa * (o.x - origin.x)))
            }
            Development::Computed(_) | Development::Strained(_) => None,
        }
    }

    /// The curve in the parameter plane whose image is the curve `curve` of the development over `range`, where a kind
    /// of curve represents it, with its parameter up to t′ = scale · t + shift as [`Development::image`] gives it: on
    /// the plane and a strip the affine image under the inverse map; on a sector a line through its origin is a
    /// meridian (a line with no step in u) and an arc about it a parallel (a line with no step in v); every other curve,
    /// and every curve on a computed development, has none.
    ///
    /// On a sector, a line or an arc measured in the plane passes through, or about, the image of the apex only within
    /// the noise: a line is a generator where it is parallel to the ray from the apex through the middle of its range
    /// within the linear resolution over half its length (the generator through that middle then lies within the
    /// resolution of the line over the range), and an arc is a parallel where its centre lies within the linear
    /// resolution of the apex. Its angle u is the one of the middle of the range nearest `near`.
    ///
    /// # Parameters
    /// - `curve`: the curve in the plane of the development.
    /// - `range`: the range of `curve` the preimage is needed over.
    /// - `near`: parameters to stay near, e.g. those of a point on the curve: on a cone the angles of a point repeat
    ///   with the full turn of the development.
    ///
    /// # Returns
    /// The curve in the parameter plane and (scale, shift); none where no kind represents it, and on a cone for a
    /// line that reaches the apex over the range.
    ///
    /// # Preconditions
    /// t0 < t1.
    ///
    /// # Cost
    /// As for [`PCurve::affine_image`]; O(1) on a cone.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Circle2, Development, Frame2, PCurve, PCurveEval};
    /// use pm_numerics::Vec2;
    ///
    /// // An arc of radius 3 about the apex of a cone with sin α = 0.5 and the radius 1 at v = 0: the parallel v = 1.
    /// let cone = Development::cone(1.0, 0.5);
    /// let arc = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 3.0));
    /// let (parallel, scale, shift) = cone.preimage(&arc, (0.2, 1.0), Vec2::ZERO).expect("an arc about the apex");
    /// let uv = parallel.eval(scale * 0.6 + shift);
    /// assert!((uv.y - 1.0).abs() < 1e-12);
    /// assert!(cone.point(uv).coincides(arc.eval(0.6), 1e-12));
    /// ```
    pub fn preimage(&self, curve: &PCurve, (t0, t1): (f64, f64), near: Vec2) -> Option<(PCurve, f64, f64)> {
        assert!(
            compare_exact(t0, t1, "the ends of a range as given, checked as the precondition") == Ordering::Less,
            "a range runs forward, got [{t0}, {t1}]"
        );
        match self {
            Development::Plane => Some((curve.clone(), 1.0, 0.0)),
            Development::Strip {
                radius, scale, origin, ..
            } => curve.affine_image([Vec2::new(1.0 / radius, 0.0), Vec2::new(0.0, 1.0 / scale)], *origin),
            Development::Sector {
                distance,
                rate: kappa,
                scale: along_meridian,
                origin,
                ..
            } => {
                let side = side_of(*kappa);
                match curve {
                    PCurve::Line2(line) => {
                        let (o, d) = (line.origin(), line.direction());
                        let middle = curve.eval((t0 + t1) / 2.0);
                        // The direction along which the signed distances through the middle are of the sign of κ.
                        let ray = middle.normalized()? * side;
                        let along = d.normalized()?;
                        let lever = d.length() * (t1 - t0) / 2.0;
                        if !along.is_parallel_within(ray, lever, LINEAR_RESOLUTION) {
                            return None;
                        }
                        // The signed distance from the apex along the generator, of the sign of κ over the whole range.
                        let (start, step) = (o.dot(ray), d.dot(ray));
                        let beyond = |t: f64| {
                            compare_exact(
                                side * (start + step * t),
                                0.0,
                                "a distance from the apex along the ray of the middle, positive on the side of the \
                                 range",
                            ) != Ordering::Greater
                        };
                        if beyond(t0) || beyond(t1) {
                            return None;
                        }
                        let u = self.parameters(middle, near)?.x;
                        let v = origin.y + (start - distance) / along_meridian;
                        let generator = Line2::new(Vec2::new(u, v), Vec2::new(0.0, step / along_meridian));
                        Some((PCurve::Line2(generator), 1.0, 0.0))
                    }
                    PCurve::Circle2(circle) => {
                        if !circle.frame().origin().coincides(Vec2::ZERO, LINEAR_RESOLUTION) {
                            return None;
                        }
                        let f = circle.frame();
                        // The angle of the point at t is that of the x axis plus or minus t, as the frame turns.
                        let turning =
                            match compare_exact(f.x().cross(f.y()), 0.0, "the orientation of an orthonormal frame, ±1")
                            {
                                Ordering::Greater => 1.0,
                                Ordering::Less | Ordering::Equal => -1.0,
                            };
                        let middle = (t0 + t1) / 2.0;
                        let u = self.parameters(curve.eval(middle), near)?.x;
                        let rate = -turning / kappa;
                        let v = origin.y + (side * circle.radius() - distance) / along_meridian;
                        let parallel = Line2::new(Vec2::new(u - rate * middle, v), Vec2::new(rate, 0.0));
                        Some((PCurve::Line2(parallel), 1.0, 0.0))
                    }
                    PCurve::Ellipse2(_) | PCurve::Nurbs2(_) | PCurve::Sinusoid2(_) => None,
                }
            }
            Development::Computed(_) | Development::Strained(_) => None,
        }
    }

    /// The grid of a computed development or a map of least strain; none for the closed forms.
    pub fn grid(&self) -> Option<&GridMap> {
        match self {
            Development::Computed(c) => Some(&c.grid),
            Development::Strained(grid) => Some(grid),
            Development::Plane | Development::Strip { .. } | Development::Sector { .. } => None,
        }
    }

    /// True for the closed forms: a plane, a strip and a sector.
    pub fn is_closed_form(&self) -> bool {
        !matches!(self, Development::Computed(_) | Development::Strained(_))
    }
}

/// The development of a surface computed on a grid, as the module describes: the map on its grid, a [`GridMap`].
///
/// Invariant: the grid's nodes are the integrated development and its derivatives from the frame; where it has a
/// period, its motion is the development once around. Established by [`ComputedDevelopment::new`].
///
/// # Cost
/// That of its [`GridMap`].
#[derive(Clone, Debug, PartialEq)]
pub struct ComputedDevelopment {
    grid: GridMap,
    /// The node the integration starts from.
    base: (usize, usize),
}

/// The state integrated along a path: the angle θ of the image of e₁ and the point.
#[derive(Clone, Copy, Debug)]
struct State {
    angle: f64,
    point: Vec2,
}

/// The rates along a parameter line at a parameter point: (ω, a, b) with the step (a, b) in the frame (e₁, e₂) per
/// unit of the parameter. On a pole of the surface, a line of parameters that is one point, the step along it is zero
/// and the frame turns about the limit of the normal there ([`SurfaceEval::normal`]): on a line of v as S_u turns;
/// on a line of u, where S_u vanishes and e₁ is the direction of ±S_uv in the limit, as S_uv turns, by
/// S_uuv · (n × Ŝ_uv) / |S_uv| from either side. None across a line of u that is a pole, where the frame has no e₁.
/// A pole is one the surface names, within [`LINEAR_RESOLUTION`] ([`Surface::pole_axis`]): there the derivative along
/// its line is the rounding of a sum that cancels, whose direction says nothing, and so is S_u × S_v.
fn rates(surface: &Surface, uv: Vec2, axis: usize) -> Option<(f64, Vec2)> {
    let d = surface.derivatives(uv.x, uv.y, 2);
    let (su, sv) = (d.at(1, 0), d.at(0, 1));
    let length = su.length();
    let pole = surface.pole_axis(uv, LINEAR_RESOLUTION);
    let n = frame_normal(surface, uv, su, sv, pole);
    if pole == Some(ParameterAxis::U) {
        if axis != 0 {
            return None;
        }
        let third = surface.derivatives(uv.x, uv.y, 3);
        let twisted = third.at(1, 1);
        let along = twisted.normalized()?;
        return Some((third.at(2, 1).dot(n.cross(along)) / twisted.length(), Vec2::ZERO));
    }
    let e1 = su.normalized()?;
    let e2 = n.cross(e1);
    let (second, step) = match axis {
        0 => (d.at(2, 0), Vec2::new(length, 0.0)),
        _ => (d.at(1, 1), Vec2::new(sv.dot(e1), sv.dot(e2))),
    };
    Some((second.dot(e2) / length, step))
}

/// One step along `axis` from `uv` by `h` by the Gauss–Legendre method of two stages, of the fourth order. The rate of
/// the angle depends on the place alone and that of the point on the angle alone, so the stages are explicit: the angles
/// at the two nodes from the rates of the angle there through the matrix of the method, and the end from the weights.
/// The method evaluates the surface only inside the step: a step from a line of the grid on a break of the surface's
/// second derivatives (the end of a section a loft continues straight) sees only the span it crosses.
fn gauss_step(surface: &Surface, uv: Vec2, axis: usize, h: f64, s: &State) -> Option<State> {
    let offset = sqrt(3.0) / 6.0;
    let nodes = [0.5 - offset, 0.5 + offset];
    let at = |c: f64| uv.with_component(axis, uv.component(axis) + c * h);
    let (w0, step0) = rates(surface, at(nodes[0]), axis)?;
    let (w1, step1) = rates(surface, at(nodes[1]), axis)?;
    // The matrix of the method: [[1/4, 1/4 − √3/6], [1/4 + √3/6, 1/4]]; its weights 1/2 and 1/2.
    let angles = [
        s.angle + h * (0.25 * w0 + (0.25 - offset) * w1),
        s.angle + h * ((0.25 + offset) * w0 + 0.25 * w1),
    ];
    let turned = |angle: f64, step: Vec2| Motion2::new(angle, Vec2::ZERO).apply_vector(step);
    Some(State {
        angle: s.angle + h * (w0 + w1) / 2.0,
        point: s.point + (turned(angles[0], step0) + turned(angles[1], step1)) * (h / 2.0),
    })
}

/// The state integrated along `axis` from `uv` (state `s`) to the parameter `to` along that axis: steps of
/// [`gauss_step`], halved until two successive results differ by at most `tol` in the point and `tol / lever` in the
/// angle, `lever` the size of the region the angle acts over.
fn integrate(surface: &Surface, uv: Vec2, axis: usize, to: f64, s: &State, tol: f64, lever: f64) -> Option<State> {
    let from = if axis == 0 { uv.x } else { uv.y };
    let run = |steps: usize| -> Option<State> {
        let h = (to - from) / steps as f64;
        let mut state = *s;
        for i in 0..steps {
            let t = from + h * i as f64;
            let at = if axis == 0 {
                Vec2::new(t, uv.y)
            } else {
                Vec2::new(uv.x, t)
            };
            state = gauss_step(surface, at, axis, h, &state)?;
        }
        Some(state)
    };
    let mut steps = DEVELOPMENT_START_STEPS;
    let mut previous = run(steps)?;
    for _ in 0..DEVELOPMENT_STEP_HALVINGS {
        steps *= 2;
        let next = run(steps)?;
        let moved = (next.point - previous.point).length();
        let turned = (next.angle - previous.angle).abs() * lever;
        let within = |d: f64| compare_with_tolerance(d, 0.0, tol) != Comparison::Greater;
        if within(moved) && within(turned) {
            return Some(next);
        }
        previous = next;
    }
    None
}

impl ComputedDevelopment {
    /// The development of `surface` over `region` ([`Development::computed`]). With `measured`, the change of lengths
    /// over the nodes for which it holds is measured on every grid, and a grid on which it exceeds
    /// [`LINEAR_RESOLUTION`] ends the computation with [`DevelopmentError::NotDevelopable`]: on a curved surface the
    /// derivatives of the nodes do not fit their points, and the refinement would not converge. Without `refined`, the
    /// first grid as integrated ([`Development::integrated`]).
    fn new(
        surface: &Surface,
        region: Box2,
        measured: Option<&dyn Fn(Vec2) -> bool>,
        refined: bool,
    ) -> Result<ComputedDevelopment, DevelopmentError> {
        let (pu, pv) = surface.periods();
        let closes = |width: f64, period: Option<f64>| {
            period.filter(|&p| {
                compare_exact(width, p, "widths of boxes against a period, equal when the box closes") != Ordering::Less
                    || same_parameter(width, p)
            })
        };
        let size = region.max - region.min;
        let center = region.center();
        let period = match (closes(size.x, pu), closes(size.y, pv)) {
            (Some(p), _) => Some((0, p)),
            (None, Some(p)) => Some((1, p)),
            (None, None) => None,
        };
        let range = |axis: usize| -> (f64, f64) {
            let (c, w) = if axis == 0 {
                (center.x, size.x)
            } else {
                (center.y, size.y)
            };
            match period {
                Some((a, p)) if a == axis => (c - p / 2.0, c + p / 2.0),
                _ => (c - w * (0.5 + DEVELOPMENT_MARGIN), c + w * (0.5 + DEVELOPMENT_MARGIN)),
            }
        };
        // Where the surface is not evaluated beyond an end, the grid ends with it; at a pole, a line of parameters that
        // is one point of the surface, beyond which its parameters run back over it, the grid ends on the side of the
        // region. Elsewhere, beyond the range of the knots of a NURBS surface too, it reaches the margin.
        let held = surface.held_at_ends(Box2::new(
            Vec2::new(range(0).0, range(1).0),
            Vec2::new(range(0).1, range(1).1),
        ));
        let poles: Vec<Singularity> = surface
            .poles()
            .into_iter()
            .filter(|pole| pole.kind == SingularityKind::Pole)
            .collect();
        let within = |axis: usize| -> (f64, f64) {
            let (lo, hi) = range(axis);
            if period.is_some_and(|(a, _)| a == axis) {
                return (lo, hi);
            }
            let (mut lo, mut hi) = (
                larger_exact(
                    lo,
                    held.min.component(axis),
                    "a side of the grid within the held surface",
                ),
                smaller_exact(
                    hi,
                    held.max.component(axis),
                    "a side of the grid within the held surface",
                ),
            );
            for pole in poles.iter().filter(|pole| pole.axis.other().index() == axis) {
                match compare_parameters(region.max.component(axis), pole.at) {
                    Comparison::Less | Comparison::Within => {
                        hi = smaller_exact(hi, pole.at, "a side of the grid up to a pole");
                    }
                    Comparison::Greater => {}
                }
                match compare_parameters(region.min.component(axis), pole.at) {
                    Comparison::Greater | Comparison::Within => {
                        lo = larger_exact(lo, pole.at, "a side of the grid up to a pole");
                    }
                    Comparison::Less => {}
                }
            }
            (lo, hi)
        };
        let (u_range, v_range) = (within(0), within(1));
        let lever = larger_exact(
            u_range.1 - u_range.0,
            v_range.1 - v_range.0,
            "widths of the grid, the larger of which bounds the parameter lever of an angle",
        ) * speed_bound(surface, center);
        let measure = |grid: &ComputedDevelopment| -> Result<(), DevelopmentError> {
            let Some(inside) = measured else {
                return Ok(());
            };
            let deviation = grid.path_deviation(surface, inside, lever)?;
            match compare_with_tolerance(deviation, 0.0, LINEAR_RESOLUTION) {
                Comparison::Greater => Err(DevelopmentError::NotDevelopable { deviation }),
                Comparison::Within | Comparison::Less => Ok(()),
            }
        };
        let (u_breaks, v_breaks) = surface.spans(Box2::new(
            Vec2::new(u_range.0, v_range.0),
            Vec2::new(u_range.1, v_range.1),
        ));
        // Every span of a direction is divided into as many equal cells, starting with as many in both directions as
        // bring each to at least DEVELOPMENT_START_CELLS cells: a break of the surface's derivatives lies on a line of
        // the grid.
        let mut parts = 1;
        while (u_breaks.len() - 1) * parts < DEVELOPMENT_START_CELLS
            || (v_breaks.len() - 1) * parts < DEVELOPMENT_START_CELLS
        {
            parts *= 2;
        }
        let lines = |breaks: &[f64], parts: usize| -> Vec<f64> {
            let mut lines = vec![breaks[0]];
            for pair in breaks.windows(2) {
                lines.extend((1..=parts).map(|k| pair[0] + (pair[1] - pair[0]) * k as f64 / parts as f64));
            }
            lines
        };
        let base = |lines: &[f64], c: f64| -> usize {
            (0..lines.len())
                .fold(None, |best: Option<usize>, i| match best {
                    Some(b)
                        if compare_exact(
                            (lines[b] - c).abs(),
                            (lines[i] - c).abs(),
                            "distances of grid lines from the middle, the nearest of which carries the base",
                        ) != Ordering::Greater =>
                    {
                        best
                    }
                    _ => Some(i),
                })
                .expect("a grid has lines")
        };
        let build = |(pu, pv): (usize, usize)| {
            let (us, vs) = (lines(&u_breaks, pu), lines(&v_breaks, pv));
            let (bu, bv) = (base(&us, center.x), base(&vs, center.y));
            ComputedDevelopment::on_grid(surface, us, vs, (bu, bv), period, lever)
        };
        // A direction is refined while one of its cells is wider than its extent over DEVELOPMENT_MAX_CELLS, the
        // finest cell the accuracy asks of a smooth surface: a surface with many spans may start finer than that.
        let coarse = |breaks: &[f64], parts: usize| {
            let widest = breaks.windows(2).fold(0.0, |m, pair| {
                larger_exact(
                    m,
                    pair[1] - pair[0],
                    "widths of spans, the largest of which is asked for",
                )
            });
            let extent = breaks[breaks.len() - 1] - breaks[0];
            match compare_parameters(widest * DEVELOPMENT_MAX_CELLS as f64, extent * parts as f64) {
                Comparison::Greater => true,
                Comparison::Within | Comparison::Less => false,
            }
        };
        let mut parts = (parts, parts);
        let mut grid = build(parts)?;
        if !refined {
            return Ok(grid);
        }
        measure(&grid)?;
        loop {
            let (by_u, by_v) = (coarse(&u_breaks, parts.0), coarse(&v_breaks, parts.1));
            if !by_u && !by_v {
                return Err(DevelopmentError::NotComputed);
            }
            parts = (
                if by_u { parts.0 * 2 } else { parts.0 },
                if by_v { parts.1 * 2 } else { parts.1 },
            );
            let finer = build(parts)?;
            let fine = &finer.grid;
            let change = fine
                .us()
                .iter()
                .enumerate()
                .flat_map(|(i, &u)| fine.vs().iter().enumerate().map(move |(j, &v)| (i, j, Vec2::new(u, v))))
                .map(|(i, j, uv)| (fine.nodes()[fine.index(i, j)].point - grid.grid.point(uv)).length())
                .fold(0.0, |a, b| {
                    larger_exact(a, b, "distances, the largest of which is asked for")
                });
            grid = finer;
            if compare_with_tolerance(change, 0.0, LINEAR_RESOLUTION) != Comparison::Greater {
                measure(&grid)?;
                return Ok(grid);
            }
        }
    }

    /// The grid over the lines `us` and `vs`, integrated from the node `base` along u and then along every v line,
    /// with the motion once around where `period` is set.
    fn on_grid(
        surface: &Surface,
        us: Vec<f64>,
        vs: Vec<f64>,
        base: (usize, usize),
        period: Option<(usize, f64)>,
        lever: f64,
    ) -> Result<ComputedDevelopment, DevelopmentError> {
        let (nu, nv) = (us.len(), vs.len());
        let (mid_u, mid_v) = base;
        // A step tolerance per cell such that the steps of the longest path, across both directions, stay within a
        // tenth of the accuracy the grid is refined to.
        let tol = LINEAR_RESOLUTION / TENTH / (nu + nv) as f64;
        let fail = DevelopmentError::NotComputed;
        let start = State {
            angle: 0.0,
            point: Vec2::ZERO,
        };
        let v0 = vs[mid_v];
        let base_uv = Vec2::new(us[mid_u], v0);
        let mut row: Vec<State> = vec![start; nu];
        for i in (mid_u + 1)..nu {
            row[i] = integrate(surface, Vec2::new(us[i - 1], v0), 0, us[i], &row[i - 1], tol, lever).ok_or(fail)?;
        }
        for i in (0..mid_u).rev() {
            row[i] = integrate(surface, Vec2::new(us[i + 1], v0), 0, us[i], &row[i + 1], tol, lever).ok_or(fail)?;
        }
        let mut states = vec![start; nu * nv];
        for (i, &first) in row.iter().enumerate() {
            states[i * nv + mid_v] = first;
            for j in (mid_v + 1)..nv {
                let from = states[i * nv + j - 1];
                states[i * nv + j] =
                    integrate(surface, Vec2::new(us[i], vs[j - 1]), 1, vs[j], &from, tol, lever).ok_or(fail)?;
            }
            for j in (0..mid_v).rev() {
                let from = states[i * nv + j + 1];
                states[i * nv + j] =
                    integrate(surface, Vec2::new(us[i], vs[j + 1]), 1, vs[j], &from, tol, lever).ok_or(fail)?;
            }
        }
        let mut nodes = Vec::with_capacity(states.len());
        for (i, &u) in us.iter().enumerate() {
            for (j, &v) in vs.iter().enumerate() {
                nodes.push(node(surface, Vec2::new(u, v), &states[i * nv + j], base_uv).ok_or(fail)?);
            }
        }
        let period = match period {
            None => None,
            Some((axis, p)) => {
                // The frame of the development at the two ends of the base line across the period, at the same place
                // of the surface; their quotient is the motion once around.
                let (first, last) = if axis == 0 {
                    (states[mid_v], states[(nu - 1) * nv + mid_v])
                } else {
                    (states[mid_u * nv], states[mid_u * nv + nv - 1])
                };
                let frame = |s: &State| Motion2::new(s.angle, s.point);
                Some((axis, p, frame(&first).inverse().then(&frame(&last))))
            }
        };
        Ok(ComputedDevelopment {
            grid: GridMap::new(us, vs, nodes, period),
            base,
        })
    }

    /// The largest distance, over the nodes for which `inside` holds, between the development reached along u then v
    /// (the grid) and along v then u: the change of lengths of the module.
    fn path_deviation(
        &self,
        surface: &Surface,
        inside: &dyn Fn(Vec2) -> bool,
        lever: f64,
    ) -> Result<f64, DevelopmentError> {
        let (nu, nv) = (self.grid.us().len(), self.grid.vs().len());
        let (mid_u, mid_v) = self.base;
        let tol = LINEAR_RESOLUTION / TENTH / (nu + nv) as f64;
        let fail = DevelopmentError::NotComputed;
        let mut column: Vec<State> = vec![
            State {
                angle: 0.0,
                point: Vec2::ZERO
            };
            nv
        ];
        let u0 = self.grid.us()[mid_u];
        for j in (mid_v + 1)..nv {
            column[j] = integrate(
                surface,
                Vec2::new(u0, self.grid.vs()[j - 1]),
                1,
                self.grid.vs()[j],
                &column[j - 1],
                tol,
                lever,
            )
            .ok_or(fail)?;
        }
        for j in (0..mid_v).rev() {
            column[j] = integrate(
                surface,
                Vec2::new(u0, self.grid.vs()[j + 1]),
                1,
                self.grid.vs()[j],
                &column[j + 1],
                tol,
                lever,
            )
            .ok_or(fail)?;
        }
        let mut largest: f64 = 0.0;
        for (j, &start) in column.iter().enumerate() {
            let v = self.grid.vs()[j];
            let mut state = start;
            let mut measure = |i: usize, s: &State| {
                let uv = Vec2::new(self.grid.us()[i], v);
                if inside(uv) {
                    let d = (self.grid.nodes()[self.grid.index(i, j)].point - s.point).length();
                    largest = larger_exact(largest, d, "distances, the largest of which is asked for");
                }
            };
            measure(mid_u, &state);
            for i in (mid_u + 1)..nu {
                state = integrate(
                    surface,
                    Vec2::new(self.grid.us()[i - 1], v),
                    0,
                    self.grid.us()[i],
                    &state,
                    tol,
                    lever,
                )
                .ok_or(fail)?;
                measure(i, &state);
            }
            state = start;
            for i in (0..mid_u).rev() {
                state = integrate(
                    surface,
                    Vec2::new(self.grid.us()[i + 1], v),
                    0,
                    self.grid.us()[i],
                    &state,
                    tol,
                    lever,
                )
                .ok_or(fail)?;
                measure(i, &state);
            }
        }
        Ok(largest)
    }
}

/// The node at `uv` with the integrated `state`: its point, and the derivatives of the map from the frame there; on a
/// pole of the surface ([`Surface::pole_axis`] within [`LINEAR_RESOLUTION`]) the limits of the frame from the side of
/// `inside`, a node of the grid off the pole.
fn node(surface: &Surface, uv: Vec2, state: &State, inside: Vec2) -> Option<GridNode> {
    let d = surface.derivatives(uv.x, uv.y, 2);
    let (su, sv, suv) = (d.at(1, 0), d.at(0, 1), d.at(1, 1));
    let pole = surface.pole_axis(uv, LINEAR_RESOLUTION);
    let n = frame_normal(surface, uv, su, sv, pole);
    let e1 = match pole {
        Some(ParameterAxis::U) => surface.u_direction(uv, inside, LINEAR_RESOLUTION),
        Some(ParameterAxis::V) | None => su.normalized(),
    }?;
    let e2 = n.cross(e1);
    let turn = Motion2::new(state.angle, Vec2::ZERO);
    // The derivative by v of |S_u| (θ_u, θ the angle of the frame) is S_uv · e₁, and |S_u| θ_v is S_uv · e₂.
    Some(GridNode {
        point: state.point,
        du: turn.apply_vector(Vec2::new(su.length(), 0.0)),
        dv: turn.apply_vector(Vec2::new(sv.dot(e1), sv.dot(e2))),
        duv: turn.apply_vector(Vec2::new(suv.dot(e1), suv.dot(e2))),
    })
}

/// The normal of the frame at `uv`, S_u × S_v (`su`, `sv`) normalized as the surface gives it, without evaluating
/// again; on the pole `pole` of the surface, or where the product vanishes, the limit of the normal there
/// ([`SurfaceEval::normal`]).
fn frame_normal(surface: &Surface, uv: Vec2, su: Vec3, sv: Vec3, pole: Option<ParameterAxis>) -> Vec3 {
    match pole {
        Some(ParameterAxis::U | ParameterAxis::V) => surface.normal(uv.x, uv.y),
        None => su.cross(sv).normalized().unwrap_or_else(|| surface.normal(uv.x, uv.y)),
    }
}

/// The sign of the signed distances of a sector of the rate `rate` ([`Development::Sector`]): +1 where κ is positive,
/// −1 where it is negative.
fn side_of(rate: f64) -> f64 {
    match compare_exact(rate, 0.0, "the rate of a sector, never zero by its invariant") {
        Ordering::Greater => 1.0,
        Ordering::Less | Ordering::Equal => -1.0,
    }
}

/// The larger of |S_u| and |S_v| at `uv`: the length per unit of parameter that turns a parameter lever into a length.
fn speed_bound(surface: &Surface, uv: Vec2) -> f64 {
    let d = surface.derivatives(uv.x, uv.y, 1);
    let speed: Vec3 = d.at(1, 0);
    let speed = larger_exact(
        speed.length(),
        d.at(0, 1).length(),
        "speeds, the larger of which stands for the surface",
    );
    larger_exact(
        speed,
        PARAMETER_RESOLUTION,
        "a speed, at least the resolution of a parameter as a length",
    )
}
