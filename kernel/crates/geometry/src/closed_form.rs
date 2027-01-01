//! Curves, curves in the parameter plane and surfaces evaluated on jets of intervals: the closed form of an analytic
//! type, or the one polynomial piece of a spline over a part of it. A jet over an interval then carries every
//! derivative order there, so a value at a point is the point itself and not the spread of a remainder over the
//! interval.

use crate::bernstein::{SEGMENT_CAPACITY, blossom_on, derivative_coefficient_ranges};
use crate::derivatives::slot;
use crate::sweep_surface::{SteadyMotion, SteadyPath};
use crate::{Curve, LoftSurface, Nurbs, PCurve, Patch, SectionMap, Surface, SurfaceEval, Wave};
use pm_numerics::{Box2, Jet, Jet3, JetScalar, Range, Vec2, Vec3, equal_exact, sin_cos};

/// The point, the tangent and the second derivative of a guide or of the profile of an extrusion.
const CURVE_PARTIALS: usize = 3;

/// The point and the partials through order two of a surface.
const SURFACE_ORDERS: usize = 3;

/// The slots of the point and the partials through order two, S, S_u, S_v, S_uu, S_uv and S_vv.
const NETS: usize = slot(SURFACE_ORDERS, 0);

/// The unit vector of a heading and its derivatives, cosine first.
pub(crate) fn radial<const N: usize>(angle: Jet<Range, N>) -> [Jet<Range, N>; 2] {
    let (a, b) = angle.value().ends();
    let [cos, sin] = Wave::cosine_sine_enclosures(a, b)[0];
    let (s, c) = angle.sin_cos_from((sin, cos));
    [c, s]
}

/// Convert the independent argument of a polynomial to the unit interval.
pub(crate) fn coordinate<const N: usize>(u: Jet<Range, N>, (a, b): (f64, f64)) -> Jet<Range, N> {
    let constant = <Jet<Range, N> as JetScalar>::constant;
    u.minus(constant(a)).over(constant(b).minus(constant(a)))
}

/// Coefficients in powers of the displacement from the centre of
/// the unit interval. The k-th coefficient is the value of the
/// k-th hodograph at one half divided by k factorial.
pub(crate) fn centred_coefficients<const D: usize>(cs: &mut [[Range; D]]) {
    let domain = (0.0, 1.0);
    let mut result = [[Range::point(0.0); D]; SEGMENT_CAPACITY];
    let mut factorial = Range::point(1.0);
    derivative_coefficient_ranges::<D, SEGMENT_CAPACITY>(cs, domain, domain, |k, p| {
        if k >= cs.len() {
            return;
        }
        if k > 0 {
            factorial = factorial.scaled(k as f64);
        }
        let mid = blossom_on(p, std::iter::repeat_n((), p.len() - 1), |a, b, _| {
            std::array::from_fn(|i| a[i].plus(b[i]).scaled(0.5))
        });
        result[k] = mid.map(|c| c.over(factorial));
    });
    cs.copy_from_slice(&result[..cs.len()]);
}

/// Horner evaluation in the centred variable. In a tensor product
/// the coefficients already include the motion in the other coordinate.
pub(crate) fn value<const N: usize>(
    count: usize,
    control: impl Fn(usize) -> Jet3<Range, N>,
    t: Jet<Range, N>,
) -> Jet3<Range, N> {
    let h = t.minus(<Jet<Range, N> as JetScalar>::constant(0.5));
    horner(count, control, h, |sum, h, c| sum.times(h).plus(c))
}

/// The polynomial with the coefficients `control` in powers of `h`, of any kind, with their step a h + b.
fn horner<T, const N: usize>(
    count: usize,
    control: impl Fn(usize) -> T,
    h: Jet<Range, N>,
    step: impl Fn(T, Jet<Range, N>, T) -> T,
) -> T {
    (0..count - 1)
        .rev()
        .fold(control(count - 1), |sum, i| step(sum, h, control(i)))
}

/// A polynomial of one variable t and its derivatives, `K` in all, each in powers of h = (t − `about`) / `width`, the
/// displacement from a place in widths of the piece it comes from.
///
/// The derivatives are formed on the whole piece, so that their rounding goes with its width: those of a short part
/// of it would carry the rounding of its points divided by the width of the part, once per order. The powers count from
/// a place in the middle of the part the polynomial is needed over, so that its ranges there stay narrow.
pub(crate) struct Powers<const D: usize, const K: usize> {
    about: f64,
    width: Range,
    nets: [Vec<[Range; D]>; K],
}

impl<const D: usize, const K: usize> Powers<D, K> {
    /// The polynomial with the Bernstein coefficients `controls` over `over`, for every parameter, in powers about the
    /// place `about`. `shift` is added to a parameter over `over` for that of the polynomial made
    /// ([`Nurbs::whole_polynomial`]).
    ///
    /// # Preconditions
    /// The ends of `over` are finite and apart, `shift` and `about` are finite; 1 to [`SEGMENT_CAPACITY`] finite
    /// controls.
    ///
    /// # Cost
    /// O(K · n²) operations on ranges for n controls.
    fn new(controls: &[[Range; D]], over: (f64, f64), shift: f64, about: f64) -> Self {
        let [start, end, shift, place] = [over.0, over.1, shift, about].map(Range::point);
        let width = end.minus(start);
        let from_middle = place.minus(shift).minus(start).over(width).minus(Range::point(0.5));
        let mut nets = std::array::from_fn(|_| Vec::new());
        derivative_coefficient_ranges::<D, K>(controls, over, over, |k, cs| {
            nets[k].extend_from_slice(cs);
            centred_coefficients(&mut nets[k]);
            moved_coefficients(&mut nets[k], from_middle);
        });
        Self { about, width, nets }
    }

    /// The polynomial and its derivatives at `t`, their coefficients taken by `control`, with the step a h + b of
    /// Horner's scheme.
    fn at<T, const N: usize>(
        &self,
        t: Jet<Range, N>,
        control: impl Fn([Range; D]) -> T,
        step: impl Fn(T, Jet<Range, N>, T) -> T,
    ) -> [T; K] {
        let h = t.minus(constant(self.about)).over(Jet::constant(self.width));
        self.nets
            .each_ref()
            .map(|cs| horner(cs.len(), |i| control(cs[i]), h, &step))
    }
}

impl<const K: usize> Powers<3, K> {
    /// [`Powers::at`] for points in space.
    fn points_at<const N: usize>(&self, t: Jet<Range, N>) -> [Jet3<Range, N>; K] {
        self.at(t, Jet3::constant, |sum, h, c| sum.times(h).plus(c))
    }
}

/// The coefficients `cs` in powers of h turned into those in powers of h − `by`, by repeated division by h − `by`.
fn moved_coefficients<const D: usize>(cs: &mut [[Range; D]], by: Range) {
    for i in 1..cs.len() {
        for j in (i..cs.len()).rev() {
            let next = cs[j];
            for (c, d) in cs[j - 1].iter_mut().zip(next) {
                *c = c.plus(d.times(by));
            }
        }
    }
}

fn constant<const N: usize>(value: f64) -> Jet<Range, N> {
    Jet::constant(Range::point(value))
}

fn vector<const N: usize>(v: Vec3) -> Jet3<Range, N> {
    Jet3::constant(Range::coordinates_of(v))
}

/// A curve over one interval of its parameter in closed form.
pub(crate) enum CurveMap {
    /// o + t d.
    Line { origin: Vec3, direction: Vec3 },
    /// c + a cos t + b sin t.
    Conic { centre: Vec3, cosine: Vec3, sine: Vec3 },
    /// One polynomial piece with its derivatives.
    Polynomial(Powers<3, CURVE_PARTIALS>),
}

impl CurveMap {
    /// The closed form of `curve` over `interval`; none for a rational piece, over a knot, and for a curve on a
    /// surface.
    ///
    /// # Preconditions
    /// `interval` is finite, has a width and lies in the domain of the curve.
    pub(crate) fn over(curve: &Curve, interval: Range) -> Option<Self> {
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
                let (piece, shift) = nurbs.whole_polynomial(interval)?;
                let mut controls = [[Range::point(0.0); 3]; SEGMENT_CAPACITY];
                for (slot, p) in controls.iter_mut().zip(piece.hull()) {
                    *slot = Range::coordinates_of(p);
                }
                let controls = &controls[..=piece.degree()];
                Self::Polynomial(Powers::new(controls, piece.range(), shift, interval.middle()))
            }
            Curve::Surface(_) => return None,
        })
    }

    /// The polynomial with the Bernstein coefficients `controls` over `over`, for every parameter.
    ///
    /// # Preconditions
    /// As for [`Powers::new`].
    fn polynomial(controls: &[[Range; 3]], over: (f64, f64)) -> Self {
        Self::Polynomial(Powers::new(controls, over, 0.0, Range::new(over.0, over.1).middle()))
    }

    /// The point, the tangent and the second derivative.
    pub(crate) fn at<const N: usize>(&self, t: Jet<Range, N>) -> [Jet3<Range, N>; CURVE_PARTIALS] {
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
            Self::Polynomial(powers) => powers.points_at(t),
        }
    }
}

/// A polynomial function of one parameter with its first two derivatives.
pub(crate) struct FunctionMap(Powers<1, CURVE_PARTIALS>);

impl FunctionMap {
    /// The polynomial with the Bernstein coefficients `controls` over `over`, for every parameter.
    ///
    /// # Preconditions
    /// As for [`Powers::new`].
    fn polynomial(controls: &[[Range; 1]], over: (f64, f64)) -> Self {
        Self(Powers::new(controls, over, 0.0, Range::new(over.0, over.1).middle()))
    }

    /// The one polynomial that `function` is over `interval`; none over a knot and for a rational piece.
    ///
    /// # Preconditions
    /// `interval` is finite and has a width.
    fn over(function: &Nurbs<f64>, interval: Range) -> Option<Self> {
        let (piece, shift) = function.whole_polynomial(interval)?;
        let controls: Vec<_> = piece.hull().map(|c| [Range::point(c)]).collect();
        Some(Self(Powers::new(&controls, piece.range(), shift, interval.middle())))
    }

    /// The map from the parameter of a loft to that of the curve of a section over `interval`: an affine one
    /// everywhere, a cubic one within [0, 1], where it is one polynomial, and none beyond.
    fn of_section(map: &SectionMap, interval: Range) -> Option<Self> {
        let unit = Range::new(0.0, 1.0);
        let [start, end] = [map.t_start(), map.t_end()].map(Range::point);
        if map.is_affine() {
            return Some(Self::polynomial(&[[start], [end]], unit.ends()));
        }
        let within = equal_exact(
            &interval.meet_exact(unit),
            &Some(interval),
            "a range against the ends of the cubic, where its extensions join it",
        );
        let (first, last) = map.slopes();
        let third = |slope: f64| Range::point(slope).over(Range::point(3.0));
        let controls = [[start], [start.plus(third(first))], [end.minus(third(last))], [end]];
        within.then(|| Self::polynomial(&controls, unit.ends()))
    }

    /// The value and the first two derivatives.
    fn at<const N: usize>(&self, t: Jet<Range, N>) -> [Jet<Range, N>; CURVE_PARTIALS] {
        self.0.at(t, |[c]| Jet::constant(c), |sum, h, c| sum.times(h).plus(c))
    }
}

/// A section of a loft over a range of its parameter u in closed form.
pub(crate) enum SectionForm {
    /// A curve at the parameter that the map gives for u, C(φ(u)).
    Mapped { map: FunctionMap, curve: CurveMap },
    /// A curve in u itself: a point or a ray.
    Direct(CurveMap),
}

impl SectionForm {
    /// The piece of `curve` that `map` runs through over `interval`; none where the map or the curve has no closed
    /// form there ([`CurveMap::over`], and a cubic map beyond [0, 1]).
    ///
    /// # Preconditions
    /// `interval` is finite, has a width and lies in the domain of the section.
    pub(crate) fn of_piece(curve: &Curve, map: &SectionMap, interval: Range) -> Option<Self> {
        Some(Self::Mapped {
            map: FunctionMap::of_section(map, interval)?,
            curve: CurveMap::over(curve, map.image(interval.lo(), interval.hi()))?,
        })
    }

    /// The point `point` for every u.
    pub(crate) fn of_point(point: Vec3) -> Self {
        Self::Direct(CurveMap::polynomial(&[Range::coordinates_of(point)], (0.0, 1.0)))
    }

    /// The ray `point` + (u − `end`) · `tangent`.
    pub(crate) fn of_ray(end: f64, [point, tangent]: [Vec3; 2]) -> Self {
        let next = end + 1.0;
        let width = Range::point(next).minus(Range::point(end));
        let [p, d] = [point, tangent].map(Range::coordinates_of);
        let far = std::array::from_fn(|i| p[i].plus(d[i].times(width)));
        Self::Direct(CurveMap::polynomial(&[p, far], (end, next)))
    }

    /// The point and the first two derivatives by u.
    fn at<const N: usize>(&self, u: Jet<Range, N>) -> [Jet3<Range, N>; CURVE_PARTIALS] {
        match self {
            Self::Direct(curve) => curve.at(u),
            Self::Mapped { map, curve } => {
                let [t, first, second] = map.at(u);
                let [point, tangent, bend] = curve.at(t);
                [
                    point,
                    tangent.times(first),
                    bend.times(first.times(first)).plus(tangent.times(second)),
                ]
            }
        }
    }
}

/// A plane o + u x + v y, one polynomial patch ([`PatchMap`]), a surface of revolution about the axis of its frame,
/// o + ρ(v) (x cos u + y sin u) + h(v) z, a curve moved along a direction, C(u) + v d, or a loft, the sum of its
/// sections each times its weight, Σ Lⱼ(v) Pⱼ(u).
pub(crate) enum SurfaceMap {
    Plane(crate::Frame),
    Polynomial(Box<PatchMap>),
    Round {
        frame: crate::Frame,
        meridian: Meridian,
    },
    Extruded {
        profile: CurveMap,
        direction: Vec3,
    },
    /// The profile in the axes of the frame that `motion` carries.
    Swept {
        profile: CurveMap,
        motion: Box<SteadyMotion>,
    },
    Lofted(Vec<(FunctionMap, SectionForm)>),
}

/// The radius ρ and the height h of a meridian.
pub(crate) enum Meridian {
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

/// The coordinates of a vector along the axes N, B and T of a moving frame.
type Coordinates<const N: usize> = [Jet<Range, N>; 3];

impl SteadyMotion {
    /// The point and the partials S_u, S_v, S_uu, S_uv and S_vv of the surface that the motion sweeps, where the
    /// profile in the axes of its frame has the point, the tangent and the second derivative `local` and the spine
    /// stands at `v`.
    ///
    /// By v the axes move a vector a·N + b·B + t·T that stands in them by A (a, b, t) = (α·t, 0, −α·a), and the twist
    /// turns the coordinates themselves by W (a, b, t) = (−ω·b, ω·a, 0), with ω its rate. So the vector c that both
    /// carry has the derivative (A + W) c, and that one, whose coordinates change by (A + W) W c, the derivative A (A +
    /// W) c + (A + W) W c. Around a circle A and W do not commute: it is not (A + W)² c. The spine is a vector from the
    /// centre of its circle, without the twist, or runs along T.
    fn carried<const N: usize>(
        &self,
        local: [Jet3<Range, N>; CURVE_PARTIALS],
        v: Jet<Range, N>,
    ) -> (Jet3<Range, N>, [Jet3<Range, N>; 5]) {
        let [zero, one] = [0.0, 1.0].map(constant::<N>);
        // The origin, the axes, α, and the spine from the origin with its first two derivatives.
        let (origin, axes, sense, spine) = match &self.path {
            SteadyPath::Line { origin, axes } => {
                let spine = [[zero, zero, v], [zero, zero, one], [zero; 3]];
                (origin, axes.map(vector::<N>), 0.0, spine)
            }
            SteadyPath::Circle {
                centre,
                directions,
                radius,
                binormal,
                sense,
            } => {
                let [c, s] = radial(v);
                let [x, y] = directions.map(vector);
                let normal = x.times(c).plus(y.times(s)).times(constant(-sense));
                let tangent = y.times(c).minus(x.times(s));
                let (r, across) = (constant(*radius), constant(sense * radius));
                let spine = [[across.scaled(-1.0), zero, zero], [zero, zero, r], [across, zero, zero]];
                (centre, [normal, vector(*binormal), tangent], *sense, spine)
            }
        };
        let rate = constant(self.twist);
        let [cos, sin] = radial(v.minus(constant(self.at)).times(rate));
        let turned = |q: Jet3<Range, N>| -> Coordinates<N> {
            let [x, y, z] = [0, 1, 2].map(|k| q.coordinate(k));
            [x.times(cos).minus(y.times(sin)), x.times(sin).plus(y.times(cos)), z]
        };
        let with =
            |a: Coordinates<N>, b: Coordinates<N>| -> Coordinates<N> { std::array::from_fn(|k| a[k].plus(b[k])) };
        let led = |[a, _, t]: Coordinates<N>| -> Coordinates<N> { [t.scaled(sense), zero, a.scaled(-sense)] };
        let twisted =
            |[a, b, _]: Coordinates<N>| -> Coordinates<N> { [b.times(rate).scaled(-1.0), a.times(rate), zero] };
        let moved = |c: Coordinates<N>| with(led(c), twisted(c));
        let placed = |along: Coordinates<N>| {
            let [n, b, t] = std::array::from_fn(|k| axes[k].times(along[k]));
            n.plus(b).plus(t)
        };
        let [q, tangent, bend] = local.map(turned);
        let first = moved(q);
        let second = with(led(first), moved(twisted(q)));
        (
            vector(*origin).plus(placed(with(q, spine[0]))),
            [
                placed(tangent),
                placed(with(first, spine[1])),
                placed(bend),
                placed(moved(tangent)),
                placed(with(second, spine[2])),
            ],
        )
    }
}

/// What the [`SurfaceMap`] of a surface over a region is made from: the one polynomial patch that holds the region, or
/// the closed form of the type of the surface, which is the map itself. Taking the source costs an extraction at most,
/// making the map of a patch much more ([`PatchMap::new`]): a caller that needs the maps of several surfaces takes all
/// their sources before it makes a map.
///
/// Invariant: a patch is not rational and its degrees are below [`SEGMENT_CAPACITY`]; established by
/// [`SurfaceSource::of`].
pub(crate) enum SurfaceSource {
    Patch(Box<Patch>),
    Closed(SurfaceMap),
}

impl SurfaceSource {
    /// The source of the map of `surface` over `region`: the polynomial patch where the region lies on one that the
    /// surface gives without displacement, else the closed form of its type; none for a type without one.
    ///
    /// # Preconditions
    /// `region` is finite, has a width in both directions and lies in the domain.
    ///
    /// # Cost
    /// One [`SurfaceEval::exact_piece`].
    pub(crate) fn of(surface: &Surface, region: Box2) -> Option<Self> {
        if let Some((patch, displacement)) = surface.exact_piece(region) {
            let (m, n) = patch.degrees();
            let exact = equal_exact(&displacement.value(), &0.0, "a zero bound certifies the same map");
            if exact && !patch.is_rational() && m < SEGMENT_CAPACITY && n < SEGMENT_CAPACITY {
                return Some(Self::Patch(Box::new(patch)));
            }
        }
        SurfaceMap::closed(surface, region).map(Self::Closed)
    }

    /// The map made from this source.
    ///
    /// # Cost
    /// For a patch of degrees m and n that of [`PatchMap::new`], else none.
    pub(crate) fn map(self) -> SurfaceMap {
        match self {
            Self::Patch(patch) => SurfaceMap::Polynomial(Box::new(PatchMap::new(&patch))),
            Self::Closed(map) => map,
        }
    }
}

impl SurfaceMap {
    /// The map of `surface` over `region`: that of its source ([`SurfaceSource::of`]); none for a type without one.
    ///
    /// # Preconditions
    /// `region` is finite, has a width in both directions and lies in the domain.
    ///
    /// # Cost
    /// One [`SurfaceEval::exact_piece`]; for a patch of degrees m and n that of [`PatchMap::new`].
    pub(crate) fn over(surface: &Surface, region: Box2) -> Option<Self> {
        SurfaceSource::of(surface, region).map(SurfaceSource::map)
    }

    /// The sections of `loft` over `region`, each with its weight; none where a section has no closed form there
    /// ([`SectionForm`]) or the weights are not one polynomial. The two weights of a ruled loft are the same lines
    /// everywhere, also beyond its sections.
    fn lofted(loft: &LoftSurface, region: Box2) -> Option<Self> {
        let [u, v] = [0, 1].map(|i| Range::new(region.min.component(i), region.max.component(i)));
        let nodes = loft.blend().nodes();
        let weights = loft.blend().weights();
        let sections = loft.sections().iter().zip(weights).enumerate();
        let forms = sections.map(|(j, (section, weight))| {
            let weight = match *nodes {
                [first, last] => {
                    let controls = [0, 1].map(|i| [Range::point(if i == j { 1.0 } else { 0.0 })]);
                    FunctionMap::polynomial(&controls, (first, last))
                }
                _ => FunctionMap::over(weight, v)?,
            };
            Some((weight, section.form_over(u)?))
        });
        forms.collect::<Option<Vec<_>>>().map(Self::Lofted)
    }

    /// The closed form of the type of `surface` over `region`; none for a type without one, a spline among them, for a
    /// loft over a part where it has none ([`SurfaceMap::lofted`]), and for a sweep whose motion has none
    /// ([`crate::SweepMotion::steady`]) or whose profile has none over that part.
    ///
    /// # Preconditions
    /// As for [`SurfaceSource::of`].
    fn closed(surface: &Surface, region: Box2) -> Option<Self> {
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
            Surface::Plane(p) => Self::Plane(*p.frame()),
            Surface::Loft(loft) => return Self::lofted(loft, region),
            Surface::Sweep(sweep) => Self::Swept {
                motion: Box::new(sweep.motion().steady()?),
                profile: CurveMap::over(sweep.local(), Range::new(region.min.x, region.max.x))?,
            },
            Surface::Nurbs(_) | Surface::Subd(_) | Surface::Blend(_) | Surface::GuidedLoft(_) | Surface::Offset(_) => {
                return None;
            }
        })
    }

    /// The point and the partials S_u, S_v, S_uu, S_uv and S_vv.
    pub(crate) fn at<const N: usize>(&self, [u, v]: [Jet<Range, N>; 2]) -> (Jet3<Range, N>, [Jet3<Range, N>; 5]) {
        match self {
            Self::Polynomial(patch) => patch.at([u, v]),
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
            Self::Swept { profile, motion } => motion.carried(profile.at(u), v),
            Self::Plane(frame) => {
                let [o, x, y] = [frame.origin(), frame.x(), frame.y()].map(vector);
                let zero = vector(Vec3::ZERO);
                (o.plus(x.times(u)).plus(y.times(v)), [x, y, zero, zero, zero])
            }
            Self::Lofted(sections) => {
                let zero = vector(Vec3::ZERO);
                let mut point = zero;
                let mut partials = [zero; 5];
                for (weight, section) in sections {
                    let [w, first, second] = weight.at(v);
                    let [p, tangent, bend] = section.at(u);
                    point = point.plus(p.times(w));
                    let terms = [
                        tangent.times(w),
                        p.times(first),
                        bend.times(w),
                        tangent.times(first),
                        p.times(second),
                    ];
                    partials = std::array::from_fn(|i| partials[i].plus(terms[i]));
                }
                (point, partials)
            }
        }
    }
}

/// The six tensor polynomials S, S_u, S_v, S_uu, S_uv and S_vv of one polynomial patch, in powers about the middle of
/// its rectangle, column by column. Each mixed hodograph is formed before any hull of parameters is taken.
///
/// Invariant: `columns[i]` divides the length of `nets[i]`; established by [`PatchMap::new`].
pub(crate) struct PatchMap {
    u: (f64, f64),
    v: (f64, f64),
    nets: [Vec<[Range; 3]>; NETS],
    columns: [usize; NETS],
}

impl PatchMap {
    /// The tensor polynomials of `p`.
    ///
    /// # Preconditions
    /// `p` is not rational and its degrees are below [`SEGMENT_CAPACITY`].
    ///
    /// # Cost
    /// For degrees m and n, O(mn(m² + n²)) operations on ranges and O(mn) storage.
    pub(crate) fn new(p: &Patch) -> Self {
        let (m, n) = p.degrees();
        let region = p.region();
        let u = (region.min.x, region.max.x);
        let v = (region.min.y, region.max.y);
        assert!(
            !p.is_rational() && m < SEGMENT_CAPACITY && n < SEGMENT_CAPACITY,
            "a polynomial patch with degrees fitting the Bernstein buffers"
        );
        let zero = [Range::point(0.0); 3];
        let mut nets = std::array::from_fn(|_| Vec::new());
        let mut columns = [0; NETS];
        let mut rows = std::array::from_fn::<_, SURFACE_ORDERS, _>(|_| Vec::new());
        for i in 0..=m {
            let mut row = [zero; SEGMENT_CAPACITY];
            for (j, c) in row[..=n].iter_mut().enumerate() {
                *c = Range::coordinates_of(p.point(i, j));
            }
            derivative_coefficient_ranges::<3, SURFACE_ORDERS>(&row[..=n], v, v, |k, cs| rows[k].extend_from_slice(cs));
        }
        // Store columns consecutively. Indices within one total order
        // run from the pure u derivative to the pure v derivative.
        for (j, net) in rows.iter().enumerate() {
            let width = net.len() / (m + 1);
            for k in 0..width {
                let mut column = [zero; SEGMENT_CAPACITY];
                for (i, c) in column[..=m].iter_mut().enumerate() {
                    *c = net[i * width + k];
                }
                derivative_coefficient_ranges::<3, SURFACE_ORDERS>(&column[..=m], u, u, |i, cs| {
                    let order = i + j;
                    if order < SURFACE_ORDERS {
                        let index = slot(i, j);
                        nets[index].extend_from_slice(cs);
                        columns[index] = cs.len();
                    }
                });
            }
        }
        for (net, h) in nets.iter_mut().zip(columns) {
            for column in net.chunks_exact_mut(h) {
                centred_coefficients(column);
            }
            let width = net.len() / h;
            for j in 0..h {
                let mut row = [zero; SEGMENT_CAPACITY];
                for (i, p) in row[..width].iter_mut().enumerate() {
                    *p = net[i * h + j];
                }
                centred_coefficients(&mut row[..width]);
                for (i, p) in row[..width].iter().enumerate() {
                    net[i * h + j] = *p;
                }
            }
        }
        Self { u, v, nets, columns }
    }

    /// The point and the partials S_u, S_v, S_uu, S_uv and S_vv.
    pub(crate) fn at<const N: usize>(&self, uv: [Jet<Range, N>; 2]) -> (Jet3<Range, N>, [Jet3<Range, N>; 5]) {
        let [u, v] = [coordinate(uv[0], self.u), coordinate(uv[1], self.v)];
        let [point, a, b, aa, ab, bb] = std::array::from_fn(|i| {
            let cs = &self.nets[i];
            let h = self.columns[i];
            value(cs.len() / h, |k| value(h, |j| Jet3::constant(cs[k * h + j]), u), v)
        });
        (point, [a, b, aa, ab, bb])
    }
}

/// A curve in the parameter plane over one interval of its parameter in closed form, lifted to the plane z = 0.
pub(crate) enum PlaneCurveMap {
    /// o + t d.
    Line { origin: Vec2, direction: Vec2 },
    /// c + a cos t + b sin t.
    Conic { centre: Vec2, cosine: Vec2, sine: Vec2 },
    /// One polynomial piece.
    Polynomial(Powers<3, 1>),
}

impl PlaneCurveMap {
    /// The closed form of `pcurve` over `interval`; none for a rational piece, over a knot and for a sinusoid.
    ///
    /// # Preconditions
    /// `interval` is finite, has a width and lies in the domain of the curve.
    pub(crate) fn over(pcurve: &PCurve, interval: Range) -> Option<Self> {
        Some(match pcurve {
            PCurve::Line2(line) => Self::Line {
                origin: line.origin(),
                direction: line.direction(),
            },
            PCurve::Circle2(c) => Self::Conic {
                centre: c.frame().origin(),
                cosine: c.frame().x() * c.radius(),
                sine: c.frame().y() * c.radius(),
            },
            PCurve::Ellipse2(e) => Self::Conic {
                centre: e.frame().origin(),
                cosine: e.frame().x() * e.major(),
                sine: e.frame().y() * e.minor(),
            },
            PCurve::Nurbs2(nurbs) => {
                let (piece, shift) = nurbs.whole_polynomial(interval)?;
                let lifted = |p: Vec2| [Range::point(p.x), Range::point(p.y), Range::point(0.0)];
                let controls: Vec<[Range; 3]> = piece.hull().map(lifted).collect();
                Self::Polynomial(Powers::new(&controls, piece.range(), shift, interval.middle()))
            }
            PCurve::Sinusoid2(_) => return None,
        })
    }

    /// The point in the plane.
    pub(crate) fn at<const N: usize>(&self, t: Jet<Range, N>) -> [Jet<Range, N>; 2] {
        let plane = |v: Vec2| [constant(v.x), constant(v.y)];
        match self {
            Self::Line { origin, direction } => {
                let ([o, p], [d, e]) = (plane(*origin), plane(*direction));
                [o.plus(d.times(t)), p.plus(e.times(t))]
            }
            Self::Conic { centre, cosine, sine } => {
                let [c, s] = radial(t);
                let ([x, y], [a, b], [d, e]) = (plane(*centre), plane(*cosine), plane(*sine));
                [x.plus(a.times(c)).plus(d.times(s)), y.plus(b.times(c)).plus(e.times(s))]
            }
            Self::Polynomial(powers) => {
                let [point] = powers.points_at(t);
                [point.coordinate(0), point.coordinate(1)]
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Circle, Circle2, Cone, Cylinder, Ellipse, Ellipse2, ExtrusionSurface, Frame, Frame2, KnotVector, Line, Line2,
        LoftBlend, LoftSection, NurbsCurve, NurbsCurve2, NurbsSurface, Plane, Sinusoid2, Sphere, SweepSurface, Torus,
        Twist,
    };
    use crate::{CurveEval, PCurveEval, SurfaceEval};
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
        holds_within(range, v, 1e-13);
    }

    /// A range that holds the value within `rounding` and is at most ten times as wide.
    fn holds_within(range: [Range; 3], v: Vec3, rounding: f64) {
        for (r, x) in range.into_iter().zip([v.x, v.y, v.z]) {
            assert!(r.lo() <= x + rounding && x - rounding <= r.hi(), "{r:?} {x}");
            assert!(r.hi() - r.lo() < 10.0 * rounding, "{r:?}");
        }
    }

    /// The point and the partials of the map of `surface` over `region` and their rates in both directions are those
    /// of the surface within `rounding`, at two corners and inside.
    fn has_the_partials_of(surface: &Surface, region: Box2, rounding: f64) {
        let map = SurfaceMap::over(surface, region).unwrap();
        let inside = region.min + (region.max - region.min) * 0.375;
        for uv in [region.min, inside, region.max] {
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
                    holds_within(jet.ranges(0), d.at(i, j), rounding);
                    holds_within(jet.ranges(1), d.at(k, l), rounding);
                }
            }
        }
    }

    #[test]
    fn the_centred_expansion_encloses_each_basis_function_and_its_rate() {
        // At these dyadic arguments the numerators after multiplication
        // by 2ⁿ are bounded by 4ⁿ for the basis, n · 4ⁿ for its derivative.
        // Through degree 21 both are exact in the significand.
        let basis = |n: usize, i: usize, x: f64| {
            if i > n {
                return 0.0;
            }
            let power = |a: f64, k: usize| (0..k).fold(1.0, |p, _| p * a);
            pm_numerics::binomial(n, i) * power(x, i) * power(1.0 - x, n - i)
        };
        for n in 0..SEGMENT_CAPACITY {
            for i in 0..=n {
                let mut controls = vec![[Range::point(0.0); 3]; n + 1];
                controls[i] = [Range::point(1.0); 3];
                centred_coefficients(&mut controls);
                for x in [-0.5, 0.0, 0.5, 1.0, 1.5] {
                    let rate = if n == 0 {
                        0.0
                    } else {
                        let prev = if i == 0 { 0.0 } else { basis(n - 1, i - 1, x) };
                        (n as f64) * (prev - basis(n - 1, i, x))
                    };
                    let t = coordinate(Jet::<_, 2>::variable(Range::point(x)), (0.0, 1.0));
                    let at = value(n + 1, |k| Jet3::constant(controls[k]), t);
                    for (order, expected) in [basis(n, i, x), rate].into_iter().enumerate() {
                        for y in at.ranges(order) {
                            assert!(
                                y.lo() <= expected && expected <= y.hi(),
                                "{n} {i} {x} {order} {y:?} {expected}"
                            );
                        }
                    }
                }
            }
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
    fn the_curves_in_the_plane_have_the_derivatives_of_their_types() {
        let turned = Frame2::new(Vec2::new(1.0, -0.5), Vec2::new(0.6, 0.8), Vec2::new(0.8, -0.6));
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).unwrap();
        let points = [(0.0, 0.0), (1.0, 2.0), (3.0, 1.0), (4.0, 3.0), (6.0, 0.0)];
        let points = points.map(|(x, y)| Vec2::new(x, y)).to_vec();
        let spline = PCurve::Nurbs2(Arc::new(NurbsCurve2::new(Arc::new(knots), points, vec![]).unwrap()));
        let curves = [
            PCurve::Line2(Line2::new(Vec2::new(1.0, 2.0), Vec2::new(0.6, -0.8))),
            PCurve::Circle2(Circle2::new(turned, 3.0)),
            PCurve::Ellipse2(Ellipse2::new(turned, 3.0, 1.5)),
            spline.clone(),
        ];
        // The derivatives over a millionth of a piece are as exact as over half of it.
        let parts = [Range::new(0.25, 0.75), Range::around(0.4, 1e-6)];
        for (curve, part) in curves.iter().flat_map(|c| parts.map(|part| (c, part))) {
            let map = PlaneCurveMap::over(curve, part).unwrap();
            for t in [part.lo(), 0.4, part.hi()] {
                let [x, y] = map.at(Jet::<Range, 3>::variable(Range::point(t)));
                let d = curve.derivatives(t, 2);
                for k in 0..3 {
                    let lifted = [x.derivative(k), y.derivative(k), Range::point(0.0)];
                    holds(lifted, Vec3::new(d.at(k).x, d.at(k).y, 0.0));
                }
            }
        }
        // Over a knot there is no single polynomial, and a sinusoid has no closed form here.
        assert!(PlaneCurveMap::over(&spline, Range::new(0.75, 1.25)).is_none());
        let wave = PCurve::Sinusoid2(Sinusoid2::new(Vec2::ZERO, 1.0, 1.0, 0.0));
        assert!(PlaneCurveMap::over(&wave, Range::new(0.25, 0.75)).is_none());
    }

    /// Over a part of any length, far from the origin, a piece of a spline has the derivatives of the curve as exactly
    /// as over the whole piece, and over the part itself they spread no further than about as far as they travel.
    #[test]
    fn a_short_part_has_the_derivatives_of_the_whole_piece() {
        const ROUNDING: f64 = 1e-11;
        const PLACE: f64 = 0.375;
        let away = Vec3::new(64.0, -48.0, 32.0);
        let Curve::Nurbs(near) = spline() else {
            unreachable!("a spline")
        };
        let points = near.points().iter().map(|&p| p + away).collect();
        let curve = Curve::Nurbs(Arc::new(NurbsCurve::new(near.knots().clone(), points, vec![]).unwrap()));
        let d = curve.derivatives(PLACE, 3);
        let width = |r: Range| r.hi() - r.lo();
        for halvings in [1, 8, 16, 24] {
            let part = Range::around(PLACE, (0..halvings).fold(0.5, |w, _| w * 0.5));
            let map = CurveMap::over(&curve, part).unwrap();
            let at = map.at(Jet::<Range, 2>::variable(Range::point(PLACE)));
            let over = map.at(Jet::<Range, 1>::constant(part));
            for (k, (jet, spread)) in at.into_iter().zip(over).enumerate() {
                holds_within(jet.ranges(0), d.at(k), ROUNDING);
                holds_within(jet.ranges(1), d.at(k + 1), ROUNDING);
                // The third derivative of a cubic is constant, and that of the lower ones changes little over the part.
                let travel = (d.at(k + 1).length() + 4.0 * d.at(3).length() * width(part)) * width(part);
                for r in spread.ranges(0) {
                    assert!(
                        width(r) <= 1.5 * travel + ROUNDING,
                        "{k}, {part:?}: {r:?} against {travel}"
                    );
                }
            }
        }
    }

    /// Beyond the knots of a closed spline the closed form is that of the piece one period before, moved by the
    /// winding.
    #[test]
    fn a_wound_spline_goes_on_beyond_its_knots() {
        const PERIOD: f64 = 4.0;
        let knots = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.5, 3.0, PERIOD], true).unwrap());
        let points = vec![Vec3::X * 2.0, Vec3::Y * 3.0, Vec3::X * -2.0, Vec3::Y * -1.0];
        let rise = Vec3::new(0.0, 0.0, 5.0);
        let curve = Curve::Nurbs(Arc::new(NurbsCurve::wound(knots, points, vec![], rise).unwrap()));
        for turns in [0.0, 1.0, -2.0] {
            let part = Range::new(1.25, 2.25);
            let map = CurveMap::over(
                &curve,
                Range::new(part.lo() + turns * PERIOD, part.hi() + turns * PERIOD),
            )
            .unwrap();
            for t in [1.25, 1.75, 2.25] {
                let at = map.at(Jet::<Range, 1>::constant(Range::point(t + turns * PERIOD)));
                let d = curve.derivatives(t, 2);
                holds(at[0].ranges(0), d.at(0) + rise * turns);
                holds(at[1].ranges(0), d.at(1));
                holds(at[2].ranges(0), d.at(2));
            }
        }
    }

    /// A profile swept along a line and around a circle, in either sense, with a twist and without one, has the
    /// partials of the sweep; along any other spine, around a circle that leans on the direction, and over a knot of
    /// the profile there is no closed form.
    #[test]
    fn a_steady_sweep_has_the_partials_of_its_profile_in_the_moving_frame() {
        /// The third derivatives reach some hundred millimetres: rounding counts by them.
        const ROUNDING: f64 = 1e-11;
        const AT: f64 = 0.5;
        let axes = frame();
        let circle = Curve::Circle(Circle::new(axes, 9.0));
        let line = Curve::Line(Line::new(axes.origin(), axes.y()));
        let inside = Box2::new(Vec2::new(0.25, 0.75), Vec2::new(0.75, 2.0));
        let twists = [
            Twist::Rate(0.0),
            Twist::Rate(-0.125),
            Twist::Turns { turns: 1, runs: 2 },
        ];
        let leaning = (axes.z() + axes.x() * 1e-3).normalized().unwrap();
        for (spine, direction, twists) in [
            (&circle, axes.z(), &twists[..]),
            (&circle, axes.z() * -1.0, &twists[..]),
            (&line, axes.z(), &twists[..2]),
            // Along a line the direction may lean on the spine.
            (&line, (axes.z() + axes.y()).normalized().unwrap(), &twists[..2]),
        ] {
            for &twist in twists {
                let round = Curve::Circle(Circle::new(Frame::new(axes.origin(), axes.y(), axes.z()).unwrap(), 2.0));
                for profile in [spline(), round] {
                    let sweep = SweepSurface::new(profile, spine.clone(), direction, AT, twist);
                    let sweep = Surface::Sweep(Arc::new(sweep));
                    has_the_partials_of(&sweep, inside, ROUNDING);
                }
            }
        }
        let across = Box2::new(Vec2::new(0.75, 0.75), Vec2::new(1.25, 2.0));
        let ellipse = Curve::Ellipse(Ellipse::new(axes, 9.0, 7.0));
        for (spine, direction, region) in [
            (&circle, axes.z(), across),
            (&circle, leaning, inside),
            (&ellipse, axes.z(), inside),
        ] {
            let sweep = SweepSurface::new(spline(), spine.clone(), direction, AT, twists[1]);
            assert!(SurfaceMap::over(&Surface::Sweep(Arc::new(sweep)), region).is_none());
        }
    }

    /// The polynomial of a piece of a spline surface has its partials; across a knot the surface has none.
    #[test]
    fn a_spline_surface_has_the_partials_of_its_piece() {
        let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).unwrap());
        let points = (0..5)
            .flat_map(|i| (0..5).map(move |j| Vec3::new(i as f64, j as f64, ((i * 3 + j * 7) % 5) as f64 / 4.0)))
            .collect();
        let surface = Surface::Nurbs(Arc::new(
            NurbsSurface::new(knots.clone(), knots, points, vec![]).unwrap(),
        ));
        let region = Box2::new(Vec2::new(1.25, 0.5), Vec2::new(1.75, 0.875));
        let map = SurfaceMap::over(&surface, region).unwrap();
        assert!(matches!(map, SurfaceMap::Polynomial(_)));
        for uv in [region.min, Vec2::new(1.5, 0.75), region.max] {
            let jets = [0, 1].map(|i| Jet::<Range, 1>::constant(Range::point(uv.component(i))));
            let d = surface.derivatives(uv.x, uv.y, 2);
            let (p, partials) = map.at(jets);
            let orders = [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)];
            for (jet, (i, j)) in std::iter::once(p).chain(partials).zip(orders) {
                holds(jet.ranges(0), d.at(i, j));
            }
        }
        let across = Box2::new(Vec2::new(0.75, 0.5), Vec2::new(1.25, 0.875));
        assert!(SurfaceMap::over(&surface, across).is_none());
    }

    /// The source of a map is the patch of a spline inside a piece, the closed form of an analytic type, and none
    /// across a knot or for a type without a closed form; its map is the map of the surface.
    #[test]
    fn a_surface_gives_the_source_of_its_map() {
        let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], false).unwrap());
        let points = (0..5)
            .flat_map(|i| (0..5).map(move |j| Vec3::new(i as f64, j as f64, ((i * 3 + j * 7) % 5) as f64 / 4.0)))
            .collect();
        let spline = Surface::Nurbs(Arc::new(
            NurbsSurface::new(knots.clone(), knots, points, vec![]).unwrap(),
        ));
        let inside = Box2::new(Vec2::new(1.25, 0.5), Vec2::new(1.75, 0.875));
        let across = Box2::new(Vec2::new(0.75, 0.5), Vec2::new(1.25, 0.875));
        assert!(matches!(
            SurfaceSource::of(&spline, inside),
            Some(SurfaceSource::Patch(_))
        ));
        assert!(SurfaceSource::of(&spline, across).is_none());
        let cylinder = Surface::Cylinder(Cylinder::new(frame(), 2.0));
        assert!(matches!(
            SurfaceSource::of(&cylinder, inside),
            Some(SurfaceSource::Closed(_))
        ));
        let guided = Surface::GuidedLoft(Arc::new(crate::approximation_tests::tilted_segment()));
        let region = Box2::new(Vec2::new(0.35, 0.45), Vec2::new(0.45, 0.55));
        assert!(SurfaceSource::of(&guided, region).is_none());
        let uv = Vec2::new(1.5, 0.75);
        let jets = [0, 1].map(|i| Jet::<Range, 1>::constant(Range::point(uv.component(i))));
        for surface in [&spline, &cylinder] {
            let made = SurfaceSource::of(surface, inside).unwrap().map().at(jets);
            let direct = SurfaceMap::over(surface, inside).unwrap().at(jets);
            assert_eq!(format!("{made:?}"), format!("{direct:?}"));
        }
    }

    #[test]
    fn the_closed_forms_have_the_partials_of_their_surfaces() {
        let direction = Vec3::new(0.0, 0.6, 0.8);
        let surfaces = [
            Surface::Plane(Plane::new(frame())),
            Surface::Cylinder(Cylinder::new(frame(), 2.0)),
            Surface::Cone(Cone::new(frame(), 2.0, 0.4)),
            Surface::Sphere(Sphere::new(frame(), 2.0)),
            Surface::Torus(Torus::new(frame(), 5.0, 2.0)),
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(spline(), direction))),
        ];
        let region = Box2::new(Vec2::new(0.25, -0.5), Vec2::new(0.75, 1.0));
        for surface in &surfaces {
            has_the_partials_of(surface, region, 1e-13);
        }
    }

    /// A loft has the partials of its sections and weights: through three sections, one of them under a cubic map, on
    /// each piece of the weights and not across the section between them, nor where the cubic map runs on; ruled
    /// between a spline and a point, also beyond both; and run straight on, on its pieces and on each ray from its end
    /// on, not across an end.
    #[test]
    fn a_loft_has_the_partials_of_its_sections() {
        let part = |u: [f64; 2], v: [f64; 2]| Box2::new(Vec2::new(u[0], v[0]), Vec2::new(u[1], v[1]));
        let through_three = Surface::Loft(Arc::new(crate::approximation_tests::loft()));
        // The third derivatives by u reach (3π)³ · 4.5 mm under the bent map: rounding counts by them.
        let rounding = 2e-11;
        for v in [[0.25, 0.75], [1.0, 1.875], [0.25, 0.25 + 1e-6]] {
            for u in [[0.125, 0.5], [0.125, 0.125 + 1e-6]] {
                has_the_partials_of(&through_three, part(u, v), rounding);
            }
        }
        assert!(SurfaceMap::over(&through_three, part([0.125, 0.5], [0.75, 1.25])).is_none());
        assert!(SurfaceMap::over(&through_three, part([0.875, 1.125], [0.25, 0.75])).is_none());

        let along = SectionMap::Affine {
            t_start: 0.9375,
            t_end: 0.0625,
        };
        let apex = LoftSection::of_point(Vec3::new(1.0, 2.0, 5.0));
        let ruled = LoftSurface::new(
            vec![LoftSection::new(spline(), along), apex],
            LoftBlend::new(&[0.0, 2.0]),
        );
        has_the_partials_of(
            &Surface::Loft(Arc::new(ruled.clone())),
            part([0.25, 0.75], [-0.5, 2.5]),
            rounding,
        );

        // The rays begin at the ends of the sections, 0 and 1.
        let straight = Surface::Loft(Arc::new(ruled.straight_beyond(Range::new(0.25, 0.75))));
        for u in [[0.0, 1.0], [-1.0, -0.125], [1.125, 1.5]] {
            has_the_partials_of(&straight, part(u, [0.5, 1.5]), rounding);
        }
        let has_a_form = |u| SurfaceMap::over(&straight, part(u, [0.5, 1.5])).is_some();
        assert!([[-1.0, 0.0], [1.0, 1.5]].into_iter().all(has_a_form));
        assert!(![[-0.5, 0.5], [0.5, 1.5], [-0.5, 1.5]].into_iter().any(has_a_form));
    }
}
