//! The development of a surface: the map of its parameter plane onto a plane that keeps every length on the surface,
//! where the surface can be unrolled (where it is developable, its Gaussian curvature zero). E.g. the flat pattern of a
//! cylinder or a cone, on which a sketch is drawn as on a plane and lies on the surface with its true lengths.
//!
//! **The rule.** A piece of a surface is developable if a development exists whose change of lengths stays within
//! [`LINEAR_RESOLUTION`] over the piece. The development is computed for every surface the same way (below), and the
//! change of lengths it has is measured. The plane, the cylinder and the cone have closed forms, which are what the
//! computation gives on them; they are its special cases and are tested against it.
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
    Box2, Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, Motion2, NEWTON_MAX_STEPS, PARAMETER_RESOLUTION, TENTH, Vec2,
    Vec3, atan2, classify, compare_exact, compare_with_tolerance, larger_exact, same_parameter, sin_cos,
};

use crate::circle2::Circle2;
use crate::eval::{PCurveEval, SurfaceEval};
use crate::frame::Frame2;
use crate::line2::Line2;
use crate::pcurve::PCurve;
use crate::periodic::{periods_between, unroll};
use crate::surface::Surface;

/// The cells per direction of the first grid of a computed development. A surface without curvature in its parameter
/// lines (a cylinder) is matched by bicubic Hermite cells of any size, so the first grid is coarse; the refinement
/// adds cells where the parameter lines bend. Depends on nothing else.
pub const DEVELOPMENT_START_CELLS: usize = 8;

/// The most cells per direction of a computed development. Each refinement halves the cells, and the error of a
/// bicubic Hermite map falls by 16 per halving: from the first grid of [`DEVELOPMENT_START_CELLS`], five refinements
/// reduce it by about 10⁶, the ratio of the size of a part to the accuracy of the map, [`LINEAR_RESOLUTION`]. A
/// surface that needs more is not smooth enough to be unrolled within the accuracy.
pub const DEVELOPMENT_MAX_CELLS: usize = 256;

/// The share of the size of the region by which the grid of a computed development reaches beyond it on each side in
/// a direction that does not close around the surface: a point of a sketch just beyond a Face, while a solve moves it,
/// still has a place on the surface. An eighth reaches beyond the curves that end at the boundary of a Face by more
/// than the steps a solve takes there. Depends on nothing else.
pub const DEVELOPMENT_MARGIN: f64 = 0.125;

/// The steps of the classical Runge–Kutta method of the fourth order per cell to start with, before they are halved
/// until two results agree. The error of a step falls by 16 per halving, and a cell of a refined grid is small against
/// the radii of curvature of the surface, so one step mostly agrees with two. Depends on nothing else.
pub const DEVELOPMENT_START_STEPS: usize = 1;

/// The most halvings of the steps along one cell: 2¹² steps per cell, beyond which the surface is not smooth enough
/// along the cell for the accuracy. Depends on nothing else.
pub const DEVELOPMENT_STEP_HALVINGS: u32 = 12;

/// The development of a surface: (u, v) ↦ (x, y) keeping lengths and the orientation of the parameter plane.
///
/// Invariant: on the closed forms the radius is positive and finite and the sine of the half angle in (0, 1);
/// established by [`Development::of`]. A computed development is established by [`Development::computed`].
///
/// # Cost
/// The closed forms 16 bytes; a computed one a pointer to its grid (about 64 bytes per node).
#[derive(Clone, Debug, PartialEq)]
pub enum Development {
    /// The plane, parametrized by arc length along orthonormal axes: (u, v) ↦ (u, v).
    Plane,
    /// The cylinder of radius r, u the angle and v the length along the axis: (u, v) ↦ (r·u, v). Going once around
    /// moves the development by (2π·r, 0).
    Cylinder {
        /// The radius r.
        radius: f64,
    },
    /// The cone with the radius r at v = 0 and the half angle α, u the angle and v the length along the generator:
    /// polar about the image of the apex at the origin, at the distance d(v) = r / sin α + v from it (the distance
    /// along the generator) and at the angle −u·sin α. Going once around turns the development by −2π·sin α about
    /// the origin.
    Cone {
        /// The radius r at v = 0.
        radius: f64,
        /// sin α.
        sin_half_angle: f64,
    },
    /// Computed on a grid over a region of any other surface.
    Computed(Arc<ComputedDevelopment>),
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
            Surface::Cylinder(c) => Ok(Development::Cylinder { radius: c.radius() }),
            Surface::Cone(c) => Ok(Development::Cone {
                radius: c.radius(),
                sin_half_angle: sin_cos(c.half_angle()).0,
            }),
            _ => Ok(Development::Computed(Arc::new(ComputedDevelopment::new(
                surface,
                region,
                Some(&inside),
            )?))),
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
    /// not close around.
    ///
    /// # Errors
    /// [`DevelopmentError::NotComputed`] where the surface is not regular over the grid or the grid of
    /// [`DEVELOPMENT_MAX_CELLS`] does not reach [`LINEAR_RESOLUTION`].
    ///
    /// # Preconditions
    /// As for [`Development::of`].
    ///
    /// # Cost
    /// Per refinement, O(cells²) integrations of a cell, each from [`DEVELOPMENT_START_STEPS`] steps of four
    /// evaluations of the second derivatives of the surface; about 30 000 evaluations for a grid of 32 × 32.
    pub fn computed(surface: &Surface, region: Box2) -> Result<Development, DevelopmentError> {
        Ok(Development::Computed(Arc::new(ComputedDevelopment::new(
            surface, region, None,
        )?)))
    }

    /// The point of the development at the parameters `uv`.
    ///
    /// # Preconditions
    /// For a computed development, `uv` lies in the region it was computed over, in a direction that closes around in
    /// any of its copies; for a cone, `uv` lies beyond the apex (d(v) > 0).
    pub fn point(&self, uv: Vec2) -> Vec2 {
        match self {
            Development::Plane => uv,
            Development::Cylinder { radius } => Vec2::new(radius * uv.x, uv.y),
            Development::Cone { radius, sin_half_angle } => {
                let (sin, cos) = sin_cos(-uv.x * sin_half_angle);
                Vec2::new(cos, sin) * (radius / sin_half_angle + uv.y)
            }
            Development::Computed(c) => c.point(uv),
        }
    }

    /// True if the development is defined at `uv`, as [`Development::point`] requires: everywhere for the plane and
    /// the cylinder, beyond the apex for a cone (at a distance from it above the linear resolution), on its grid for a
    /// computed one (in a direction that closes around, in any of its copies).
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Development;
    /// use pm_numerics::Vec2;
    ///
    /// let cone = Development::Cone { radius: 1.0, sin_half_angle: 0.5 };
    /// assert!(cone.covers(Vec2::new(0.3, -1.0)));
    /// assert!(!cone.covers(Vec2::new(0.3, -2.0)), "the apex, at v = -r / sin α");
    /// assert!(!cone.covers(Vec2::new(0.3, -3.0)), "beyond the apex");
    /// ```
    pub fn covers(&self, uv: Vec2) -> bool {
        match self {
            Development::Plane | Development::Cylinder { .. } => true,
            Development::Cone { radius, sin_half_angle } => {
                match classify(radius / sin_half_angle + uv.y, LINEAR_RESOLUTION) {
                    Comparison::Greater => true,
                    // At the apex the cone has no direction, so the development has no point of its own there.
                    Comparison::Within | Comparison::Less => false,
                }
            }
            Development::Computed(c) => c.holds(uv),
        }
    }

    /// The derivatives of the development by u and by v at `uv`: the images of S_u and S_v.
    ///
    /// # Preconditions
    /// As for [`Development::point`].
    pub fn jacobian(&self, uv: Vec2) -> [Vec2; 2] {
        match self {
            Development::Plane => [Vec2::X, Vec2::Y],
            Development::Cylinder { radius } => [Vec2::new(*radius, 0.0), Vec2::Y],
            Development::Cone { radius, sin_half_angle } => {
                let (sin, cos) = sin_cos(-uv.x * sin_half_angle);
                let radial = Vec2::new(cos, sin);
                let distance = radius / sin_half_angle + uv.y;
                [Vec2::new(sin, -cos) * (distance * sin_half_angle), radial]
            }
            Development::Computed(c) => c.jacobian(uv),
        }
    }

    /// The parameters whose point is `p`, nearest `near` where several are: on a cone the angles of a point repeat
    /// with the full turn of the development, which is not a period of the cone, and on a computed development Newton
    /// starts there.
    ///
    /// # Parameters
    /// - `p`: the point of the development.
    /// - `near`: the parameters to stay near, e.g. those of the point before along a curve.
    ///
    /// # Returns
    /// The parameters, or none on a cone at its apex and on a computed development outside its grid or where Newton
    /// does not converge.
    ///
    /// # Cost
    /// O(1) for the closed forms; up to [`NEWTON_MAX_STEPS`] steps of Newton, then a search over the nodes, for a
    /// computed one.
    pub fn parameters(&self, p: Vec2, near: Vec2) -> Option<Vec2> {
        match self {
            Development::Plane => Some(p),
            Development::Cylinder { radius } => Some(Vec2::new(p.x / radius, p.y)),
            Development::Cone { radius, sin_half_angle } => {
                let distance = p.length();
                if compare_exact(distance, 0.0, "the length of a vector, zero only at the apex exactly")
                    != Ordering::Greater
                {
                    return None;
                }
                let u = unroll(
                    -atan2(p.y, p.x) / sin_half_angle,
                    near.x,
                    std::f64::consts::TAU / sin_half_angle,
                );
                Some(Vec2::new(u, distance - radius / sin_half_angle))
            }
            Development::Computed(c) => c.parameters(p, near),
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
            (Development::Cylinder { radius }, 0) => Some(Motion2::translation(Vec2::new(radius * period, 0.0))),
            (Development::Cone { sin_half_angle, .. }, 0) => {
                Some(Motion2::rotation_about(Vec2::ZERO, -period * sin_half_angle))
            }
            (Development::Computed(c), _) => c.period.filter(|(a, _, _)| *a == axis).map(|(_, _, t)| t),
            _ => None,
        }
    }

    /// The exact image of the curve `pcurve` of the parameter plane under the development, where a kind of curve in the
    /// plane represents it, with its parameter up to t′ = scale · t + shift, scale > 0, as
    /// [`PCurve::affine_image`]: on the plane and the cylinder, whose developments are affine, the affine image; on a
    /// cone a generator (a line with no step in u) goes to a line through the image of the apex, and a parallel (a
    /// line with no step in v) to an arc about it; every other curve, and every curve under a computed development,
    /// has no exact image.
    ///
    /// # Returns
    /// The image and (scale, shift); none where no kind represents it, and for a parallel through the apex.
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
    /// let cone = Development::Cone { radius: 1.0, sin_half_angle: 0.5 };
    /// let parallel = PCurve::Line2(Line2::new(Vec2::new(0.2, 0.0), Vec2::new(1.0, 0.0)));
    /// let (image, scale, shift) = cone.image(&parallel).expect("a parallel is an arc");
    /// assert!(matches!(image, PCurve::Circle2(_)));
    /// assert!(image.eval(scale * 0.7 + shift).coincides(cone.point(parallel.eval(0.7)), 1e-12));
    /// ```
    pub fn image(&self, pcurve: &PCurve) -> Option<(PCurve, f64, f64)> {
        match self {
            Development::Plane => pcurve.affine_image([Vec2::X, Vec2::Y], Vec2::ZERO),
            Development::Cylinder { radius } => pcurve.affine_image([Vec2::new(*radius, 0.0), Vec2::Y], Vec2::ZERO),
            Development::Cone { radius, sin_half_angle } => {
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
                let distance = radius / sin_half_angle + o.y;
                if compare_exact(
                    distance,
                    0.0,
                    "the distance from the apex along a generator, zero at the apex",
                ) != Ordering::Greater
                {
                    return None;
                }
                // The angle of the image is θ = −sin α · u, u = o.u + d.u · t: the frame turns the way θ runs.
                let rate = -sin_half_angle * d.x;
                let turning =
                    compare_exact(rate, 0.0, "a product of non-zero factors, its sign exact") == Ordering::Greater;
                let (y, sign) = if turning { (Vec2::Y, 1.0) } else { (-Vec2::Y, -1.0) };
                let circle = Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, y), distance);
                Some((PCurve::Circle2(circle), sign * rate, sign * -sin_half_angle * o.x))
            }
            Development::Computed(_) => None,
        }
    }

    /// The curve in the parameter plane whose image is the curve `curve` of the development over `range`, where a kind
    /// of curve represents it, with its parameter up to t′ = scale · t + shift as [`Development::image`] gives it: on
    /// the plane and the cylinder the affine image under the inverse map; on a cone a line through the image of the
    /// apex is a generator (a line with no step in u) and an arc about it a parallel (a line with no step in v); every
    /// other curve, and every curve on a computed development, has none.
    ///
    /// On a cone, a line or an arc measured in the plane passes through, or about, the image of the apex only within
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
    /// let cone = Development::Cone { radius: 1.0, sin_half_angle: 0.5 };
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
            Development::Cylinder { radius } => curve.affine_image([Vec2::new(1.0 / radius, 0.0), Vec2::Y], Vec2::ZERO),
            Development::Cone { radius, sin_half_angle } => {
                let apex_distance = radius / sin_half_angle;
                match curve {
                    PCurve::Line2(line) => {
                        let (o, d) = (line.origin(), line.direction());
                        let middle = curve.eval((t0 + t1) / 2.0);
                        let ray = middle.normalized()?;
                        let along = d.normalized()?;
                        let lever = d.length() * (t1 - t0) / 2.0;
                        if !along.is_parallel_within(ray, lever, LINEAR_RESOLUTION) {
                            return None;
                        }
                        // The distance from the apex along the generator, positive over the whole range.
                        let (start, step) = (o.dot(ray), d.dot(ray));
                        let beyond = |t: f64| {
                            compare_exact(
                                start + step * t,
                                0.0,
                                "a distance from the apex along the ray of the middle, positive on the side of the \
                                 range",
                            ) != Ordering::Greater
                        };
                        if beyond(t0) || beyond(t1) {
                            return None;
                        }
                        let u = self.parameters(middle, near)?.x;
                        let generator = Line2::new(Vec2::new(u, start - apex_distance), Vec2::new(0.0, step));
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
                        let rate = -turning / sin_half_angle;
                        let parallel = Line2::new(
                            Vec2::new(u - rate * middle, circle.radius() - apex_distance),
                            Vec2::new(rate, 0.0),
                        );
                        Some((PCurve::Line2(parallel), 1.0, 0.0))
                    }
                    PCurve::Ellipse2(_) | PCurve::Nurbs2(_) | PCurve::Sinusoid2(_) => None,
                }
            }
            Development::Computed(_) => None,
        }
    }

    /// True for the closed forms: a plane, a cylinder and a cone.
    pub fn is_closed_form(&self) -> bool {
        !matches!(self, Development::Computed(_))
    }
}

/// A node of the grid of a computed development: the point, the angle θ of the image of e₁ and the derivatives of the
/// map, P_u, P_v and P_uv.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Node {
    point: Vec2,
    angle: f64,
    du: Vec2,
    dv: Vec2,
    duv: Vec2,
}

/// The development of a surface computed on a grid, as the module describes.
///
/// Invariant: `us` and `vs` strictly increasing, at least two each; `nodes` holds (us.len() · vs.len()) nodes, row by
/// row in v. Where `period` is set, the grid spans exactly one period in its direction. Established by
/// [`ComputedDevelopment::new`].
///
/// # Cost
/// 64 bytes per node, the parameters of the grid lines, and the surface for the measure of the paths.
#[derive(Clone, Debug, PartialEq)]
pub struct ComputedDevelopment {
    us: Vec<f64>,
    vs: Vec<f64>,
    /// The node the integration starts from.
    base: (usize, usize),
    nodes: Vec<Node>,
    /// The direction (0 for u, 1 for v) in which the grid closes around the surface, its period and the motion of the
    /// development once around.
    period: Option<(usize, f64, Motion2)>,
}

/// The state integrated along a path: the angle θ of the image of e₁ and the point.
#[derive(Clone, Copy, Debug)]
struct State {
    angle: f64,
    point: Vec2,
}

/// The rates along a parameter line at a parameter point: (ω, a, b) with the step (a, b) in the frame (e₁, e₂) per
/// unit of the parameter.
fn rates(surface: &Surface, uv: Vec2, axis: usize) -> Option<(f64, Vec2)> {
    let d = surface.derivatives(uv.x, uv.y, 2);
    let (su, sv) = (d.at(1, 0), d.at(0, 1));
    let length = su.length();
    let n = su.cross(sv).normalized()?;
    let e1 = su.normalized()?;
    let e2 = n.cross(e1);
    let (second, step) = match axis {
        0 => (d.at(2, 0), Vec2::new(length, 0.0)),
        _ => (d.at(1, 1), Vec2::new(sv.dot(e1), sv.dot(e2))),
    };
    Some((second.dot(e2) / length, step))
}

/// The derivative of the state along `axis` at `uv`.
fn slope(surface: &Surface, uv: Vec2, axis: usize, state: &State) -> Option<State> {
    let (omega, step) = rates(surface, uv, axis)?;
    let turn = Motion2::new(state.angle, Vec2::ZERO);
    Some(State {
        angle: omega,
        point: turn.apply_vector(step),
    })
}

/// One step of the classical Runge–Kutta method of the fourth order along `axis` from `uv` by `h`.
fn rk4_step(surface: &Surface, uv: Vec2, axis: usize, h: f64, s: &State) -> Option<State> {
    let along = |t: f64| {
        uv + if axis == 0 {
            Vec2::new(t, 0.0)
        } else {
            Vec2::new(0.0, t)
        }
    };
    let plus = |s: &State, k: &State, f: f64| State {
        angle: s.angle + k.angle * f,
        point: s.point + k.point * f,
    };
    let k1 = slope(surface, uv, axis, s)?;
    let k2 = slope(surface, along(h / 2.0), axis, &plus(s, &k1, h / 2.0))?;
    let k3 = slope(surface, along(h / 2.0), axis, &plus(s, &k2, h / 2.0))?;
    let k4 = slope(surface, along(h), axis, &plus(s, &k3, h))?;
    Some(State {
        angle: s.angle + (k1.angle + 2.0 * k2.angle + 2.0 * k3.angle + k4.angle) * (h / 6.0),
        point: s.point + (k1.point + k2.point * 2.0 + k3.point * 2.0 + k4.point) * (h / 6.0),
    })
}

/// The state integrated along `axis` from `uv` (state `s`) to the parameter `to` along that axis: steps of
/// [`rk4_step`], halved until two successive results differ by at most `tol` in the point and `tol / lever` in the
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
            state = rk4_step(surface, at, axis, h, &state)?;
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
    /// derivatives of the nodes do not fit their points, and the refinement would not converge.
    fn new(
        surface: &Surface,
        region: Box2,
        measured: Option<&dyn Fn(Vec2) -> bool>,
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
        let (u_range, v_range) = (range(0), range(1));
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
        // Every span is divided into as many equal cells, starting with as many as bring each direction to at least
        // DEVELOPMENT_START_CELLS cells: a break of the surface's derivatives lies on a line of the grid.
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
        let build = |parts: usize| {
            let (us, vs) = (lines(&u_breaks, parts), lines(&v_breaks, parts));
            let (bu, bv) = (base(&us, center.x), base(&vs, center.y));
            ComputedDevelopment::on_grid(surface, us, vs, (bu, bv), period, lever)
        };
        let mut grid = build(parts)?;
        measure(&grid)?;
        loop {
            parts *= 2;
            if (u_breaks.len() - 1) * parts > DEVELOPMENT_MAX_CELLS
                || (v_breaks.len() - 1) * parts > DEVELOPMENT_MAX_CELLS
            {
                return Err(DevelopmentError::NotComputed);
            }
            let finer = build(parts)?;
            let change = finer
                .us
                .iter()
                .enumerate()
                .flat_map(|(i, &u)| finer.vs.iter().enumerate().map(move |(j, &v)| (i, j, Vec2::new(u, v))))
                .map(|(i, j, uv)| (finer.nodes[finer.index(i, j)].point - grid.point(uv)).length())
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
                nodes.push(node(surface, Vec2::new(u, v), &states[i * nv + j]).ok_or(fail)?);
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
            us,
            vs,
            base,
            nodes,
            period,
        })
    }

    /// The index of the node (i, j).
    fn index(&self, i: usize, j: usize) -> usize {
        i * self.vs.len() + j
    }

    /// The parameters `uv` brought into the grid across the period, and how many periods that took.
    fn reduced(&self, uv: Vec2) -> (Vec2, i32) {
        match self.period {
            Some((axis, p, _)) => {
                let lo = if axis == 0 { self.us[0] } else { self.vs[0] };
                let t = if axis == 0 { uv.x } else { uv.y };
                let k = periods_between(lo + p / 2.0, t, p);
                let moved = if axis == 0 {
                    Vec2::new(uv.x - k * p, uv.y)
                } else {
                    Vec2::new(uv.x, uv.y - k * p)
                };
                (moved, k as i32)
            }
            None => (uv, 0),
        }
    }

    /// The cell holding `uv` and its local coordinates in [0, 1]²; the outermost cell beyond the grid.
    fn cell(&self, uv: Vec2) -> (usize, usize, f64, f64) {
        let locate = |lines: &[f64], t: f64| -> (usize, f64) {
            let after = lines.partition_point(|&l| {
                compare_exact(
                    l,
                    t,
                    "lines of the grid against a parameter; at a line either cell gives the same",
                ) != Ordering::Greater
            });
            let i = after.clamp(1, lines.len() - 1) - 1;
            (i, (t - lines[i]) / (lines[i + 1] - lines[i]))
        };
        let (i, s) = locate(&self.us, uv.x);
        let (j, t) = locate(&self.vs, uv.y);
        (i, j, s, t)
    }

    /// The bicubic Hermite map in the cell holding `uv`: the point and the derivatives by u and v.
    fn hermite(&self, uv: Vec2) -> (Vec2, Vec2, Vec2) {
        let (i, j, s, t) = self.cell(uv);
        let hu = self.us[i + 1] - self.us[i];
        let hv = self.vs[j + 1] - self.vs[j];
        // The cubic Hermite basis and its derivative at x for the values and slopes at 0 and 1.
        let basis = |x: f64| {
            let (x2, x3) = (x * x, x * x * x);
            [
                2.0 * x3 - 3.0 * x2 + 1.0,
                x3 - 2.0 * x2 + x,
                -2.0 * x3 + 3.0 * x2,
                x3 - x2,
            ]
        };
        let slope = |x: f64| {
            let x2 = x * x;
            [
                6.0 * x2 - 6.0 * x,
                3.0 * x2 - 4.0 * x + 1.0,
                -6.0 * x2 + 6.0 * x,
                3.0 * x2 - 2.0 * x,
            ]
        };
        let (bu, bv, du, dv) = (basis(s), basis(t), slope(s), slope(t));
        let corner = |a: usize, b: usize| self.nodes[self.index(i + a, j + b)];
        // The value and the u slope (times hu) of the Hermite cubic in v at the u side a.
        let mut point = Vec2::ZERO;
        let mut by_u = Vec2::ZERO;
        let mut by_v = Vec2::ZERO;
        for (a, (wu, wdu)) in [(0usize, (bu[0], du[0])), (1, (bu[2], du[2]))] {
            for (b, (wv, wdv)) in [(0usize, (bv[0], dv[0])), (1, (bv[2], dv[2]))] {
                let n = corner(a, b);
                let su = if a == 0 { (bu[1], du[1]) } else { (bu[3], du[3]) };
                let sv = if b == 0 { (bv[1], dv[1]) } else { (bv[3], dv[3]) };
                point = point
                    + n.point * (wu * wv)
                    + n.du * (su.0 * hu * wv)
                    + n.dv * (wu * sv.0 * hv)
                    + n.duv * (su.0 * hu * sv.0 * hv);
                by_u = by_u
                    + n.point * (wdu * wv)
                    + n.du * (su.1 * hu * wv)
                    + n.dv * (wdu * sv.0 * hv)
                    + n.duv * (su.1 * hu * sv.0 * hv);
                by_v = by_v
                    + n.point * (wu * wdv)
                    + n.du * (su.0 * hu * wdv)
                    + n.dv * (wu * sv.1 * hv)
                    + n.duv * (su.0 * hu * sv.1 * hv);
            }
        }
        (point, by_u * (1.0 / hu), by_v * (1.0 / hv))
    }

    /// The point at `uv`, continued across the period by the motion once around.
    fn point(&self, uv: Vec2) -> Vec2 {
        let (reduced, k) = self.reduced(uv);
        let p = self.hermite(reduced).0;
        match self.period {
            Some((_, _, t)) => t.power(k).apply(p),
            None => p,
        }
    }

    /// The derivatives by u and v at `uv`.
    fn jacobian(&self, uv: Vec2) -> [Vec2; 2] {
        let (reduced, k) = self.reduced(uv);
        let (_, du, dv) = self.hermite(reduced);
        match self.period {
            Some((_, _, t)) => {
                let turn = t.power(k);
                [turn.apply_vector(du), turn.apply_vector(dv)]
            }
            None => [du, dv],
        }
    }

    /// The parameters of `p` near `near` by Newton, from `near` and then from the node nearest `p`.
    fn parameters(&self, p: Vec2, near: Vec2) -> Option<Vec2> {
        let newton = |start: Vec2| -> Option<Vec2> {
            let mut uv = start;
            for _ in 0..NEWTON_MAX_STEPS {
                let residual = p - self.point(uv);
                if compare_with_tolerance(residual.length(), 0.0, FIT_ACCURACY / TENTH) != Comparison::Greater {
                    return Some(uv);
                }
                let [ju, jv] = self.jacobian(uv);
                let det = ju.cross(jv);
                if compare_exact(det, 0.0, "a determinant, zero only where the map is singular") == Ordering::Equal {
                    return None;
                }
                uv = uv + Vec2::new(residual.cross(jv) / det, ju.cross(residual) / det);
                if !uv.is_finite() || !self.holds(uv) {
                    return None;
                }
            }
            None
        };
        newton(near).or_else(|| {
            let nearest = self
                .nodes
                .iter()
                .enumerate()
                .map(|(k, n)| (k, (n.point - p).length()))
                .fold(None, |best: Option<(usize, f64)>, (k, d)| match best {
                    Some((_, b))
                        if compare_exact(b, d, "distances to nodes, the nearest of which starts Newton")
                            != Ordering::Greater =>
                    {
                        best
                    }
                    _ => Some((k, d)),
                })?
                .0;
            let start = Vec2::new(self.us[nearest / self.vs.len()], self.vs[nearest % self.vs.len()]);
            newton(start)
        })
    }

    /// True if `uv` lies on the grid, in a closing direction in any of its copies.
    fn holds(&self, uv: Vec2) -> bool {
        let (reduced, _) = self.reduced(uv);
        let within = |lines: &[f64], t: f64| {
            let (lo, hi) = (lines[0], lines[lines.len() - 1]);
            compare_exact(t, lo, "parameters against the lines of the grid") != Ordering::Less
                && compare_exact(t, hi, "parameters against the lines of the grid") != Ordering::Greater
                || same_parameter(t, lo)
                || same_parameter(t, hi)
        };
        within(&self.us, reduced.x) && within(&self.vs, reduced.y)
    }

    /// The largest distance, over the nodes for which `inside` holds, between the development reached along u then v
    /// (the grid) and along v then u: the change of lengths of the module.
    fn path_deviation(
        &self,
        surface: &Surface,
        inside: &dyn Fn(Vec2) -> bool,
        lever: f64,
    ) -> Result<f64, DevelopmentError> {
        let (nu, nv) = (self.us.len(), self.vs.len());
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
        let u0 = self.us[mid_u];
        for j in (mid_v + 1)..nv {
            column[j] = integrate(
                surface,
                Vec2::new(u0, self.vs[j - 1]),
                1,
                self.vs[j],
                &column[j - 1],
                tol,
                lever,
            )
            .ok_or(fail)?;
        }
        for j in (0..mid_v).rev() {
            column[j] = integrate(
                surface,
                Vec2::new(u0, self.vs[j + 1]),
                1,
                self.vs[j],
                &column[j + 1],
                tol,
                lever,
            )
            .ok_or(fail)?;
        }
        let mut largest: f64 = 0.0;
        for (j, &start) in column.iter().enumerate() {
            let v = self.vs[j];
            let mut state = start;
            let mut measure = |i: usize, s: &State| {
                let uv = Vec2::new(self.us[i], v);
                if inside(uv) {
                    let d = (self.nodes[self.index(i, j)].point - s.point).length();
                    largest = larger_exact(largest, d, "distances, the largest of which is asked for");
                }
            };
            measure(mid_u, &state);
            for i in (mid_u + 1)..nu {
                state =
                    integrate(surface, Vec2::new(self.us[i - 1], v), 0, self.us[i], &state, tol, lever).ok_or(fail)?;
                measure(i, &state);
            }
            state = start;
            for i in (0..mid_u).rev() {
                state =
                    integrate(surface, Vec2::new(self.us[i + 1], v), 0, self.us[i], &state, tol, lever).ok_or(fail)?;
                measure(i, &state);
            }
        }
        Ok(largest)
    }
}

/// The node at `uv` with the integrated `state`: its point, and the derivatives of the map from the frame there.
fn node(surface: &Surface, uv: Vec2, state: &State) -> Option<Node> {
    let d = surface.derivatives(uv.x, uv.y, 2);
    let (su, sv, suv) = (d.at(1, 0), d.at(0, 1), d.at(1, 1));
    let length = su.length();
    let n = su.cross(sv).normalized()?;
    let e1 = su.normalized()?;
    let e2 = n.cross(e1);
    let turn = Motion2::new(state.angle, Vec2::ZERO);
    let omega_v = suv.dot(e2) / length;
    let length_v = suv.dot(su) / length;
    Some(Node {
        point: state.point,
        angle: state.angle,
        du: turn.apply_vector(Vec2::new(length, 0.0)),
        dv: turn.apply_vector(Vec2::new(sv.dot(e1), sv.dot(e2))),
        duv: turn.apply_vector(Vec2::new(length_v, omega_v * length)),
    })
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
