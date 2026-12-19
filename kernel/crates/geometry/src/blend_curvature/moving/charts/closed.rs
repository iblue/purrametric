//! Supports and guides in closed form. Their jets carry every order of the derivatives along a proof interval, so a
//! value at a node is the point itself and not the spread of a Taylor remainder over the interval.

use super::polynomial::{centred_coefficients, coordinate, value};
use super::*;
use crate::bernstein::{SEGMENT_CAPACITY, derivative_coefficient_ranges};

/// The point, the tangent and the second derivative of a guide or of the profile of an extrusion.
const CURVE_PARTIALS: usize = 3;

fn constant<const N: usize>(value: f64) -> Jet<Range, N> {
    Jet::constant(Range::point(value))
}

fn vector<const N: usize>(v: Vec3) -> Jet3<Range, N> {
    Jet3::constant(Range::coordinates_of(v))
}

/// A curve over one interval of its parameter in closed form.
pub(super) enum CurveMap {
    /// o + t d.
    Line { origin: Vec3, direction: Vec3 },
    /// c + a cos t + b sin t.
    Conic { centre: Vec3, cosine: Vec3, sine: Vec3 },
    /// One polynomial piece: the coefficients of the curve and its derivatives in powers about the middle of `over`.
    Polynomial {
        over: (f64, f64),
        nets: [Vec<[Range; 3]>; CURVE_PARTIALS],
    },
}

impl CurveMap {
    /// The closed form of `curve` over `interval`; none for a rational piece, over a knot, and for a curve on a
    /// surface.
    ///
    /// # Preconditions
    /// `interval` is finite, has a width and lies in the domain of the curve.
    pub(super) fn over(curve: &Curve, interval: Range) -> Option<Self> {
        Some(match curve {
            Curve::Line(line) => Self::Line {
                origin: line.origin(),
                direction: line.direction(),
            },
            Curve::Circle(c) => Self::Conic {
                centre: c.frame().origin(),
                cosine: c.frame().x() * c.radius(),
                sine: c.frame().y() * c.radius(),
            },
            Curve::Ellipse(e) => Self::Conic {
                centre: e.frame().origin(),
                cosine: e.frame().x() * e.major(),
                sine: e.frame().y() * e.minor(),
            },
            Curve::Nurbs(nurbs) => {
                let piece = nurbs.single_polynomial(interval)?;
                let count = piece.degree() + 1;
                let mut controls = [[Range::point(0.0); 3]; SEGMENT_CAPACITY];
                for (slot, p) in controls.iter_mut().zip(piece.hull()) {
                    *slot = Range::coordinates_of(p);
                }
                let over = interval.ends();
                let mut nets: [Vec<[Range; 3]>; CURVE_PARTIALS] = std::array::from_fn(|_| Vec::new());
                derivative_coefficient_ranges::<3, CURVE_PARTIALS>(&controls[..count], over, over, |k, cs| {
                    nets[k].extend_from_slice(cs);
                    centred_coefficients(&mut nets[k]);
                });
                Self::Polynomial { over, nets }
            }
            Curve::Surface(_) => return None,
        })
    }

    /// The point, the tangent and the second derivative.
    pub(super) fn at<const N: usize>(&self, t: Jet<Range, N>) -> [Jet3<Range, N>; CURVE_PARTIALS] {
        match self {
            Self::Line { origin, direction } => {
                let d = vector(*direction);
                [vector(*origin).plus(d.times(t)), d, vector(Vec3::ZERO)]
            }
            Self::Conic { centre, cosine, sine } => {
                let [c, s] = radial(t);
                let (a, b) = (vector(*cosine), vector(*sine));
                let out = a.times(c).plus(b.times(s));
                [
                    vector(*centre).plus(out),
                    b.times(c).minus(a.times(s)),
                    out.times(constant(-1.0)),
                ]
            }
            Self::Polynomial { over, nets } => {
                let x = coordinate(t, *over);
                nets.each_ref().map(|cs| value(cs.len(), |i| Jet3::constant(cs[i]), x))
            }
        }
    }
}

/// A surface of revolution about the axis of its frame, o + ρ(v) (x cos u + y sin u) + h(v) z, or a curve moved along
/// a direction, C(u) + v d.
pub(super) enum SurfaceMap {
    Round { frame: crate::Frame, meridian: Meridian },
    Extruded { profile: CurveMap, direction: Vec3 },
}

/// The radius ρ and the height h of a meridian.
pub(super) enum Meridian {
    /// ρ = r + a v, h = b v: a cylinder or a cone.
    Straight { radius: f64, slope: [f64; 2] },
    /// ρ = R + r cos v, h = r sin v: a torus, for R = 0 a sphere.
    Circle { major: f64, minor: f64 },
}

impl Meridian {
    /// (ρ, h) and their first two derivatives.
    fn at<const N: usize>(&self, v: Jet<Range, N>) -> [[Jet<Range, N>; 2]; 3] {
        match *self {
            Self::Straight { radius, slope } => {
                let [a, b] = slope.map(constant);
                [
                    [constant(radius).plus(v.times(a)), v.times(b)],
                    [a, b],
                    [constant(0.0); 2],
                ]
            }
            Self::Circle { major, minor } => {
                let [c, s] = radial(v).map(|x| x.times(constant(minor)));
                let back = |x: Jet<Range, N>| x.scaled(-1.0);
                [[constant(major).plus(c), s], [back(s), c], [back(c), back(s)]]
            }
        }
    }
}

impl SurfaceMap {
    /// The closed form of `surface` over `region`, if its type has one.
    ///
    /// # Preconditions
    /// `region` is finite, has a width in both directions and lies in the domain.
    pub(super) fn over(surface: &Surface, region: pm_numerics::Box2) -> Option<Self> {
        let round = |frame: &crate::Frame, meridian| Self::Round {
            frame: *frame,
            meridian,
        };
        Some(match surface {
            Surface::Cylinder(c) => round(
                c.frame(),
                Meridian::Straight {
                    radius: c.radius(),
                    slope: [0.0, 1.0],
                },
            ),
            Surface::Cone(c) => {
                let (sin, cos) = sin_cos(c.half_angle());
                round(
                    c.frame(),
                    Meridian::Straight {
                        radius: c.radius(),
                        slope: [sin, cos],
                    },
                )
            }
            Surface::Sphere(s) => round(
                s.frame(),
                Meridian::Circle {
                    major: 0.0,
                    minor: s.radius(),
                },
            ),
            Surface::Torus(t) => round(
                t.frame(),
                Meridian::Circle {
                    major: t.major(),
                    minor: t.minor(),
                },
            ),
            Surface::Extrusion(e) => Self::Extruded {
                profile: CurveMap::over(e.profile(), Range::new(region.min.x, region.max.x))?,
                direction: e.direction(),
            },
            Surface::Plane(_)
            | Surface::Nurbs(_)
            | Surface::Blend(_)
            | Surface::Sweep(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_)
            | Surface::Straight(_) => return None,
        })
    }

    /// The point and the partials S_u, S_v, S_uu, S_uv and S_vv.
    pub(super) fn at<const N: usize>(&self, [u, v]: [Jet<Range, N>; 2]) -> (Jet3<Range, N>, [Jet3<Range, N>; 5]) {
        match self {
            Self::Round { frame, meridian } => {
                let [c, s] = radial(u);
                let (x, y, z) = (vector(frame.x()), vector(frame.y()), vector(frame.z()));
                let out = x.times(c).plus(y.times(s));
                let around = y.times(c).minus(x.times(s));
                let [[rho, h], first, second] = meridian.at(v);
                let along = |[r, h]: [Jet<Range, N>; 2]| out.times(r).plus(z.times(h));
                (
                    vector(frame.origin()).plus(along([rho, h])),
                    [
                        around.times(rho),
                        along(first),
                        out.times(rho).times(constant(-1.0)),
                        around.times(first[0]),
                        along(second),
                    ],
                )
            }
            Self::Extruded { profile, direction } => {
                let [p, tangent, second] = profile.at(u);
                let d = vector(*direction);
                let zero = vector(Vec3::ZERO);
                (p.plus(d.times(v)), [tangent, d, second, zero, zero])
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Circle, Cone, Cylinder, Ellipse, ExtrusionSurface, Frame, KnotVector, Line, NurbsCurve, Sphere, Torus,
    };
    use crate::{CurveEval, SurfaceEval};
    use pm_numerics::{Box2, Vec2};
    use std::sync::Arc;

    fn frame() -> Frame {
        Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(1.0, 2.0, 2.0), Vec3::X).unwrap()
    }

    fn spline() -> Curve {
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).unwrap();
        let points = [(0.0, 0.0), (1.0, 2.0), (3.0, 1.0), (4.0, 3.0), (6.0, 0.0)];
        let points = points.map(|(x, y)| Vec3::new(x, y, 0.25 * x * y)).to_vec();
        Curve::Nurbs(Arc::new(NurbsCurve::new(Arc::new(knots), points, vec![]).unwrap()))
    }

    /// A narrow range that holds the value.
    fn holds(range: [Range; 3], v: Vec3) {
        for (r, x) in range.into_iter().zip([v.x, v.y, v.z]) {
            assert!(r.lo() <= x + 1e-13 && x - 1e-13 <= r.hi(), "{r:?} {x}");
            assert!(r.hi() - r.lo() < 1e-12, "{r:?}");
        }
    }

    #[test]
    fn the_closed_forms_have_the_derivatives_of_their_curves() {
        let curves = [
            Curve::Line(Line::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 0.6, 0.8))),
            Curve::Circle(Circle::new(frame(), 3.0)),
            Curve::Ellipse(Ellipse::new(frame(), 3.0, 1.5)),
            spline(),
        ];
        for curve in &curves {
            let map = CurveMap::over(curve, Range::new(0.25, 0.75)).unwrap();
            for t in [0.25, 0.4, 0.75] {
                let at = map.at(Jet::<Range, 2>::variable(Range::point(t)));
                let d = curve.derivatives(t, 3);
                for (k, jet) in at.into_iter().enumerate() {
                    holds(jet.ranges(0), d.at(k));
                    // Each derivative is the rate of the one before it.
                    holds(jet.ranges(1), d.at(k + 1));
                }
            }
        }
        // Over a knot there is no single polynomial.
        assert!(CurveMap::over(&spline(), Range::new(0.75, 1.25)).is_none());
    }

    #[test]
    fn the_closed_forms_have_the_partials_of_their_surfaces() {
        let direction = Vec3::new(0.0, 0.6, 0.8);
        let surfaces = [
            Surface::Cylinder(Cylinder::new(frame(), 2.0)),
            Surface::Cone(Cone::new(frame(), 2.0, 0.4)),
            Surface::Sphere(Sphere::new(frame(), 2.0)),
            Surface::Torus(Torus::new(frame(), 5.0, 2.0)),
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(spline(), direction))),
        ];
        let region = Box2::new(Vec2::new(0.25, -0.5), Vec2::new(0.75, 1.0));
        for surface in &surfaces {
            let map = SurfaceMap::over(surface, region).unwrap();
            for uv in [region.min, Vec2::new(0.4, 0.3), region.max] {
                for (axis, rates) in [
                    [(1, 0), (2, 0), (1, 1), (3, 0), (2, 1), (1, 2)],
                    [(0, 1), (1, 1), (0, 2), (2, 1), (1, 2), (0, 3)],
                ]
                .into_iter()
                .enumerate()
                {
                    let jets = [0, 1].map(|i| {
                        let x = Range::point(uv.component(i));
                        if i == axis {
                            Jet::<Range, 2>::variable(x)
                        } else {
                            Jet::constant(x)
                        }
                    });
                    let d = surface.derivatives(uv.x, uv.y, 3);
                    let (p, partials) = map.at(jets);
                    let all = std::iter::once(p).chain(partials);
                    let orders = [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)];
                    for ((jet, (i, j)), (k, l)) in all.zip(orders).zip(rates) {
                        holds(jet.ranges(0), d.at(i, j));
                        holds(jet.ranges(1), d.at(k, l));
                    }
                }
            }
        }
    }
}
