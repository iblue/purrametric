//! C2 profiles extruded up to a plane. Check whole sweeps across their third derivative jumps.

use super::*;
use pm_geometry::KeptProjections;
use pm_numerics::{Box2, bernstein_elevate, power_to_bernstein};

/// The tangent (1 − a²t⁴, 2at²) has speed 1 + a²t⁴. With a = 1/16, the curvature
/// is at most 1/4 per mm, so even the inner parallel at the spring is regular.
const BEND: f64 = 1.0 / 16.0;
const SHAPE: f64 = 0.6;
const END: f64 = 2.0;
const JOINT: f64 = 1.0;

fn profile() -> [Segment<Vec3>; 2] {
    let mut line = [Vec3::ZERO; DEGREE + 1];
    let mut turn = line;
    power_to_bernstein(
        &[-Vec3::X, Vec3::X, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO, Vec3::ZERO],
        &mut line,
    );
    power_to_bernstein(
        &[
            Vec3::ZERO,
            Vec3::X,
            Vec3::ZERO,
            Vec3::Y * (2.0 * BEND / 3.0),
            Vec3::ZERO,
            -Vec3::X * (BEND * BEND / 5.0),
        ],
        &mut turn,
    );
    [
        Segment::polynomial(0.0, JOINT, &line),
        Segment::polynomial(JOINT, END, &turn),
    ]
}

fn fixture() -> (Curve, [Surface; 2], BlendSurface) {
    let edge = Curve::Nurbs(Arc::new(
        NurbsCurve::from_joined_pieces(&profile(), MULTIPLICITY).unwrap(),
    ));
    let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(edge.clone(), Vec3::Z)));
    let cut = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
    let blend = BlendSurface::new(
        BlendSupport::Surface(wall.clone(), NormalSide::Negative),
        BlendSupport::Surface(cut.clone(), NormalSide::Negative),
        Arc::new(BlendSection::Ball {
            size: BallSize::Radius(Law::Constant(BALL)),
            curve: BallCurve::Arc,
        }),
        edge.clone(),
        0.0,
        END,
        BlendStart::Edge([Vec2::ZERO, -Vec2::X]),
    )
    .unwrap();
    (edge, [wall, cut], blend)
}

/// In the normal plane the two traces are straight lines. One section at the joint supplies
/// the exact local coordinates (0, y, z) for the entire sweep, independently of the ball solve.
fn section(shape: f64, speed: f64) -> CurvatureStation {
    let arc = CurvatureArc::layout(
        (Vec3::Y - Vec3::Z) * BALL,
        [-Vec3::Z * BALL, Vec3::Y * BALL],
        [SpringJet {
            curvature: 0.0,
            rate: 0.0,
        }; 2],
        shape,
        false,
    )
    .unwrap();
    let rate = arc
        .rate(&LayoutMotion {
            centre: Vec3::X * speed,
            springs: [Vec3::X * speed; 2],
            curvatures: [0.0; 2],
        })
        .unwrap();
    CurvatureStation { arc, rate }
}

/// For the in-plane residual R = P − C, let t and n be its projections
/// onto the unit tangent and the left unit normal of C. For a prescribed
/// normal displacement a, (n − a)(n + a) = R² − a² − t². Subtract the
/// Bernstein coefficients before taking hulls to retain cancellation.
/// The direct enclosure of n − a remains valid where the sum vanishes.
fn projection_error(
    r: [[Range; DEGREE + 1]; 3],
    tangent: [[Range; DEGREE]; 2],
    speed: Range,
    a: [Range; DEGREE + 1],
) -> f64 {
    fn product<const N: usize>(f: &[Range], g: &[Range]) -> [Range; N] {
        let mut out = [Range::point(0.0); N];
        pm_numerics::bernstein_product_of(f, g, &mut out);
        out
    }
    let hull = |v: &[Range]| v.iter().copied().reduce(Range::union).unwrap();
    let [x, y, z] = r;
    let [u, v] = tangent;
    let xu = product::<{ 2 * DEGREE }>(&x, &u);
    let yv = product::<{ 2 * DEGREE }>(&y, &v);
    let xv = product::<{ 2 * DEGREE }>(&x, &v);
    let yu = product::<{ 2 * DEGREE }>(&y, &u);
    let t = hull(&std::array::from_fn::<_, { 2 * DEGREE }, _>(|i| xu[i].plus(yv[i]))).over(speed);
    let n = hull(&std::array::from_fn::<_, { 2 * DEGREE }, _>(|i| yu[i].minus(xv[i]))).over(speed);

    let [xx, yy, aa] = [x, y, a].map(|p| product::<{ 2 * DEGREE + 1 }>(&p, &p));
    let delta = hull(&std::array::from_fn::<_, { 2 * DEGREE + 1 }, _>(|i| {
        xx[i].plus(yy[i]).minus(aa[i])
    }));
    let a = hull(&a);
    let quotient = delta.minus(t.times(t)).over(n.plus(a));
    let radial = n.minus(a).meet_exact(quotient).unwrap();
    UpperBound::length_over([t, radial, hull(&z)]).value()
}

/// With C the profile and a positive affine scale f, the reference is
/// C + f (y N + z Z) where N = (Z × C′)/|C′|. For each fixed u the
/// residual is polynomial in v. Bound each control for all u, including
/// where the speed of the profile is not itself a polynomial.
fn verify_patch(span: &Patch, r: Box2, path: &Segment<Vec3>, reference: &Segment<Vec3>, scale: [f64; 2]) -> f64 {
    let patch = span.subdivided(r);
    let c: Vec<_> = path.subdivided(r.min.x, r.max.x).hull().collect();
    let tangent = path.hodograph().subdivided(r.min.x, r.max.x);
    let d: Vec<_> = tangent.hull().collect();
    let xy = [0, 1].map(|k| std::array::from_fn(|i| Range::point(d[i].component(k))));
    let bounds = xy.map(|v: [Range; DEGREE]| v.into_iter().reduce(Range::union).unwrap());
    let speed = Range::new(
        LowerBound::length_over(bounds).value(),
        UpperBound::length_over(bounds).value(),
    );
    assert!(speed.lo() > 0.0);
    let local = reference.continued_over(r.min.y, r.max.y);
    let mut sizes = [0.0; DEGREE + 1];
    bernstein_elevate(&scale, &mut sizes);
    let mut bound = 0.0_f64;
    for (j, q) in local.hull().enumerate() {
        let mut residual = [0, 1, 2].map(|k| {
            std::array::from_fn(|i| Range::point(patch.point(i, j).component(k)).minus(Range::point(c[i].component(k))))
        });
        for (z, f) in residual[2].iter_mut().zip(sizes) {
            *z = z.minus(Range::point(f).scaled(q.z));
        }
        let error = projection_error(residual, xy, speed, sizes.map(|f| Range::point(f).scaled(q.y)));
        bound = bound.max(error);
    }
    // Differentiate before restricting to an overlap of almost coincident knots.
    for q in reference.hodograph().continued_over(r.min.y, r.max.y).hull() {
        for &v in &d {
            for w in [speed.lo(), speed.hi()] {
                let t = Vec3::Z.cross(v) * q.y + Vec3::Z * (w * q.z);
                assert!(
                    span.partial_coefficients(false).all(|p| t.dot(p) > 0.0),
                    "backwards on {r:?}"
                );
            }
        }
    }
    bound
}

/// Signs at both ends of a normalized section, including its polynomial
/// continuations. Return the range of offsets from the extruded profile.
fn offsets(reference: &CurvatureStation, range: (f64, f64)) -> Range {
    let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X).unwrap()));
    let cut = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
    let mut y = Range::point(0.0);
    let mut verify = |piece: &Piece| {
        check_piece(piece, [&wall, &cut]);
        y = y.union(Range::hull(piece[0].hull().map(|q| q.y)).unwrap());
    };
    for piece in reference.normalized_pieces() {
        let (lo, hi) = piece[0].range();
        verify(&piece);
        if lo == -1.0 {
            verify(&piece.map(|p| p.continued_over(range.0, lo)));
        }
        if hi == 1.0 {
            verify(&piece.map(|p| p.continued_over(hi, range.1)));
        }
    }
    y
}

/// Verify that every point of the sweep has its own station as the
/// unique nearest point of the extruded profile. For a fixed offset y,
/// Q = C + y N has derivative m C′ where m = 1 − y κ. The derivative
/// in s of |C(s) − Q(t)|² is 2 C′(s) · (Q(s) − Q(t)). Integrating the
/// constant part m₀ of m gives m₀ |C(s) − C(t)|². The remainder is
/// bounded by the range of (m − m₀) C′(s) · C′(u) times (s − t)².
fn verify_reach(paths: &[Segment<Vec3>], nets: &[&NurbsSurface], distance: Range) {
    let start = nets[0].u_knots().range().0;
    let end = nets.last().unwrap().u_knots().range().1;
    let axis = (paths[0].hodograph().value(start) + paths.last().unwrap().hodograph().value(end))
        .normalized()
        .unwrap();
    let curve = Curve::Nurbs(Arc::new(NurbsCurve::from_joined_pieces(paths, MULTIPLICITY).unwrap()));
    let mut curvatures = Range::point(0.0);
    let mut directions = Vec::new();
    for (path, net) in paths.iter().zip(nets) {
        for (_, a, b) in net.u_knots().intervals() {
            let t = path.hodograph().subdivided(a, b);
            directions.extend(t.hull());
            // Use the same two half-spans as the positional bound.
            let mid = (a + b) / 2.0;
            for (l, h) in [(a, mid), (mid, b)] {
                curvatures = curvatures.union(curve.signed_curvature_range(l, h, Vec3::Z).unwrap());
            }
        }
    }
    let along = directions
        .iter()
        .map(|&v| dot_of_ranges(Range::coordinates_of(v), Range::coordinates_of(axis)))
        .reduce(Range::union)
        .unwrap();
    assert!(along.lo() > 0.0);
    let all = [0, 1, 2].map(|k| Range::hull(directions.iter().map(|v| v.component(k))).unwrap());
    let m = Range::point(1.0).minus(distance.times(curvatures));
    let m0 = Range::point(m.lo());
    let rest = m.minus(m0).times(dot_of_ranges(all, all));
    let lower = m0.times(along).times(along).plus(rest).lo();
    assert!(
        lower > 0.0,
        "offset {distance:?}, curvature {curvatures:?}, lower bound {lower}"
    );
}

/// Check all pieces together. The section scale is positive and affine
/// in the parameter on each longitudinal span.
fn verify_sweep(bands: &[Surface], paths: &[Segment<Vec3>], shape: f64, scale_at: impl Fn(f64) -> f64) {
    assert_eq!(bands.len(), paths.len());
    let nets: Vec<_> = bands
        .iter()
        .map(|surface| match surface {
            Surface::Nurbs(net) => net.as_ref(),
            _ => unreachable!(),
        })
        .collect();
    let reference = section(shape, 1.0);
    let (a, b) = nets[0].v_knots().range();
    let scale = reference.arc.contact_places().1;
    let (lo, hi) = reference.arc.place_range();
    assert!(a < -1.0 && b > 1.0);
    assert!(lo - a * scale <= FIT_ACCURACY && b * scale - hi <= FIT_ACCURACY);
    let factor = Range::hull(nets.iter().flat_map(|net| {
        net.u_knots()
            .intervals()
            .flat_map(|(_, u, v)| [scale_at(u), scale_at(v)])
    }))
    .unwrap();
    assert!(factor.lo() > 0.0);
    verify_reach(paths, &nets, offsets(&reference, (a, b)).times(factor));
    for (net, path) in nets.into_iter().zip(paths) {
        assert_eq!(net.v_knots().range(), (a, b));
        let error = sweep_error(net, path, &reference, &scale_at);
        assert!(error <= FIT_ACCURACY, "{error:?}");
    }
}

/// The largest position bound over all overlaps of the net with the normalized reference.
fn sweep_error(
    net: &NurbsSurface,
    path: &Segment<Vec3>,
    section: &CurvatureStation,
    scale_at: impl Fn(f64) -> f64,
) -> f64 {
    let mut error = 0.0_f64;
    for (_, u0, u1) in net.u_knots().intervals() {
        for (_, v0, v1) in net.v_knots().intervals() {
            let rect = Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1));
            let span = net.exact_patch(rect).unwrap();
            for [pos, _] in section.normalized_pieces() {
                let (l, h) = pos.range();
                let start = if l == -1.0 { v0 } else { v0.max(l) };
                let end = if h == 1.0 { v1 } else { v1.min(h) };
                if start < end {
                    // Restrict each hull at the independently solved midpoint.
                    let mid = (u0 + u1) / 2.0;
                    for (left, right) in [(u0, mid), (mid, u1)] {
                        let r = Box2::new(Vec2::new(left, start), Vec2::new(right, end));
                        error = error.max(verify_patch(&span, r, path, &pos, [scale_at(left), scale_at(right)]));
                    }
                }
            }
        }
    }
    error
}

#[test]
fn the_plane_spring_requires_both_accelerations_at_a_joint() {
    let (edge, supports, blend) = fixture();
    let build = Build::of_surface(&blend);
    let start = build.first().unwrap();
    let surfaces = supports.each_ref();
    let ts: Vec<_> = part_bounds(0.0, END, 2 * INTERVALS).collect();
    let solutions: Vec<_> = ts.iter().map(|&u| build.march(&start, u).unwrap()).collect();
    let stations: Vec<_> = solutions
        .iter()
        .map(|s| CurvatureStation::at(surfaces, s, SHAPE).unwrap())
        .collect();
    let whole = CurvatureStrip::interpolate(
        &solutions,
        &stations,
        &[],
        false,
        [None; 2],
        &KeptProjections::default(),
    )
    .unwrap();
    let mut limits = stations;
    limits.insert(INTERVALS, limits[INTERVALS]);
    let split = CurvatureStrip::interpolate(
        &solutions,
        &limits,
        &[INTERVALS],
        false,
        [None; 2],
        &KeptProjections::default(),
    )
    .unwrap();
    let verify = |strip: &CurvatureStrip, ts: &[f64]| {
        assert_eq!(whole[0].net.v_knots(), strip.net.v_knots());
        for (i, s) in surfaces.into_iter().enumerate() {
            let spring = Spring::new(strip, s, i).unwrap();
            for span in ts.windows(2) {
                spring.verify(Range::new(span[0], span[1])).unwrap();
            }
        }
        Surface::Nurbs(strip.net.clone())
    };
    // These are the same stations, the same basis in v and the same two verified contacts.
    let entire = verify(&whole[0], &ts);
    let t = (ts[INTERVALS] + ts[INTERVALS + 1]) / 2.0;
    let spring = edge.eval(t) - supports[0].normal(t, 0.0) * BALL;
    assert!(entire.eval(t, 1.0).dist(spring) > LINEAR_RESOLUTION);
    for (i, path) in profile().iter().enumerate() {
        let part = verify(&split[i], &ts[i * INTERVALS..=(i + 1) * INTERVALS]);
        verify_sweep(&[part], std::slice::from_ref(path), SHAPE, |_| 1.0);
    }
}

#[test]
fn an_adaptive_fit_on_each_side_of_the_joint_passes_on_every_rectangle() {
    let (_, supports, blend) = fixture();
    let build = Build::of_surface(&blend);
    let initial = BlendBuild::new(blend.definition().clone(), None).unwrap();
    // The correction boxes on both sides straddle the jump of
    // the third derivatives. The second derivatives stay Lipschitz.
    // Include the moving comparison when refining the adjacent rows.
    let bands: Vec<_> = initial
        .fitted_curvature_strips(SHAPE, &[JOINT])
        .unwrap()
        .into_iter()
        .map(|fit| Surface::Nurbs(fit.strip.net))
        .collect();
    assert_eq!(bands.len(), profile().len());
    verify_sweep(&bands, &profile(), SHAPE, |_| 1.0);
    let nets = bands
        .iter()
        .map(|s| match s {
            Surface::Nurbs(net) => net,
            _ => unreachable!(),
        })
        .collect::<Vec<_>>();
    let n = nets[0].v_knots().count();
    let end = nets[0].points().len();
    assert_eq!(nets[0].v_knots(), nets[1].v_knots());
    assert_eq!(&nets[0].points()[end - n..], &nets[1].points()[..n]);
    let station = build.march(&build.first().unwrap(), JOINT).unwrap();
    let limits = [0.0, END].map(|u| CurvatureStation::toward(supports.each_ref(), &station, SHAPE, u).unwrap());
    let (_, lo, u) = nets[0].u_knots().intervals().next_back().unwrap();
    let (_, _, hi) = nets[1].u_knots().intervals().next().unwrap();
    // The correction boxes on both sides straddle the jump of
    // the third derivatives. The second derivatives stay Lipschitz.
    for (net, a, b) in [(nets[0], lo, u), (nets[1], u, hi)] {
        let row: Vec<_> = net.patch_row(a).collect();
        let ends = [a, b].map(|t| build.march(&station, t).unwrap());
        build
            .verify_row(
                &row,
                ends,
                |patches, at| {
                    blend
                        .definition()
                        .row_proofs()
                        .section_error(patches, SHAPE, at, None, |_| true)
                },
                |_, _| {},
            )
            .unwrap();
    }
    let (a, b) = nets[0].v_knots().range();
    let spans = [Range::new(lo - u, 0.0), Range::new(0.0, hi - u)];
    reference_join(limits.each_ref(), spans, Range::new(a, b)).expect("the prescribed sections meet tangentially");
    super::adaptive::tangent_join(&bands[0], &bands[1]).expect("the joint has one tangent plane throughout");
}

/// On a straight right angle the centre and both springs scale
/// linearly from the Edge. The chord has length √2 times the radius.
/// Scaling the entire Hermite layout preserves the normalized knots.
#[test]
fn radius_and_width_deliver_the_same_continuous_family_between_planes() {
    let (front, top, edge) = pm_geometry::test_support::blend_fixtures::box_parts();
    let mut points = [Vec3::ZERO; DEGREE + 1];
    for (p, t) in points.iter_mut().zip(part_bounds(0.0, 1.0, DEGREE)) {
        *p = edge.eval(t);
    }
    let path = Segment::polynomial(0.0, 1.0, &points);
    let scale = |u: f64| (1.0 + u) * 0.5;
    let law = |factor: f64| {
        Law::linear(
            Sample {
                at: 0.0,
                value: BALL * factor * scale(0.0),
            },
            Sample {
                at: 1.0,
                value: BALL * factor * scale(1.0),
            },
        )
    };
    for size in [
        BallSize::Radius(law(1.0)),
        BallSize::Width(law(std::f64::consts::SQRT_2)),
    ] {
        let blend = ball_blend(&front, &top, &edge, size, 1.0);
        let band = super::adaptive::fit_net(&Build::of_surface(&blend), [&front, &top], SHAPE, false, (0.0, 1.0));
        verify_sweep(&[band], &[path], SHAPE, scale);
    }
}

/// Extend the position row linearly in u with its own velocity. Along
/// u = 0 both partials and therefore the tangent planes are unchanged.
fn tangent_strip(u: Range, v: KnotVector, position: &[Vec3], velocity: &[Vec3], scale: f64) -> Surface {
    let (a, b) = u.ends();
    let along = KnotVector::new(1, vec![a, a, b, b], false).unwrap();
    let points = [a, b]
        .into_iter()
        .flat_map(|t| position.iter().zip(velocity).map(move |(&p, &d)| p + d * (t * scale)))
        .collect();
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(Arc::new(along), Arc::new(v), points, vec![]).unwrap(),
    ))
}

/// A partial on each piece, divided by its own upper speed, and the
/// difference of those scaled partials. Scaling by a positive constant
/// preserves the normal. Use the original speeds for the allowance.
struct Directions {
    scaled: [pm_numerics::Jet3<Range, 1>; 3],
    speed: [UpperBound; 2],
}

impl Directions {
    fn over(x: &[[Range; 3]], y: &[[Range; 3]]) -> Self {
        let union = |a: [Range; 3], b: [Range; 3]| std::array::from_fn(|i| a[i].union(b[i]));
        let hull = [x, y].map(|p| p.iter().copied().reduce(union).unwrap());
        let speed = hull.map(UpperBound::length_over);
        let scaled = |k: usize, c: [Range; 3]| c.map(|r| r.over(Range::point(speed[k].value())));
        let delta = differences(x.iter().map(|&v| scaled(0, v)), y.iter().map(|&v| scaled(1, v)))
            .reduce(union)
            .unwrap();
        Self {
            scaled: [scaled(0, hull[0]), scaled(1, hull[1]), delta].map(pm_numerics::Jet3::constant),
            speed,
        }
    }
}

/// Partial enclosures on one overlap of regular sections.
struct Partials {
    u: Directions,
    v: Directions,
}

impl Partials {
    fn over(p: &Piece, q: &Piece, r: Range) -> Self {
        let controls = |piece: &Segment<Vec3>, order: usize| {
            let mut all = Vec::new();
            piece.polynomial_controls_over::<2>(r.ends(), |_, cs| all.push(cs.to_vec()));
            all.swap_remove(order)
        };
        let directions = |i: usize, order| Directions::over(&controls(&p[i], order), &controls(&q[i], order));
        Self {
            u: directions(1, 0),
            v: directions(0, 1),
        }
    }

    /// Keep the signed differences when normalizing the two area
    /// vectors A and B. For D = A − B the length difference is
    /// D · (A + B) / (|A| + |B|). No second form is prescribed here.
    fn tangency(&self) -> Option<ContactBounds> {
        let [x, y, du] = self.u.scaled;
        let [s, t, dv] = self.v.scaled;
        let (a, b) = (x.cross(s), y.cross(t));
        let d = du.cross(s).plus(y.cross(dv));
        let (i, j) = (a.reciprocal_length()?, b.reciprocal_length()?);
        let length = d.dot(a.plus(b)).times(i.times(j)).times(i.plus(j).reciprocal());
        let delta = d.minus(b.times(j).times(length)).times(i).ranges(0);
        Some(ContactBounds {
            normal: UpperBound::length_over(delta),
            least_normal: LowerBound::length_over(delta),
            curvature: UpperBound::INFINITY,
            least_curvature: LowerBound::ZERO,
        })
    }

    fn allowance(&self, along: [Range; 2]) -> ContactBudget {
        let travel = |i: usize| self.u.speed[i] * along[i].reach_from(along[i].lo());
        let lengths = [travel(0).larger(travel(1)), self.v.speed[0].larger(self.v.speed[1])];
        ContactBudget::over(lengths, LINEAR_RESOLUTION).unwrap().first_order()
    }
}

/// Compare the two limits without projection onto the common transverse
/// grid. Bound differences on every overlap, including those narrower
/// than the resolution of either break.
///
/// # Preconditions
/// The longitudinal ranges meet at zero. Both stations have the same
/// orientation. The requested transverse range includes the springs and
/// lies within the available continuation of both.
fn reference_join(
    limits: [&CurvatureStation; 2],
    along: [Range; 2],
    across: Range,
) -> Result<usize, UnverifiedContact> {
    let [left, right] = limits.map(|s| {
        s.normalized_pieces()
            .map(|piece| {
                let (lo, hi) = piece[0].range();
                let a = if lo == -1.0 { across.lo() } else { lo };
                let b = if hi == 1.0 { across.hi() } else { hi };
                (Range::new(a, b), piece)
            })
            .collect::<Vec<_>>()
    });
    let mut total = 0;
    for (a, l) in &left {
        for (b, r) in &right {
            let (lo, hi) = a.inner_ends(*b);
            if lo >= hi {
                continue;
            }
            let span = Range::new(lo, hi);
            let budget = Partials::over(l, r, span).allowance(along);
            let mut gap = Error::default();
            gap.include(l, r, span.ends());
            if gap.position > budget.position() {
                let w = span.middle();
                let point = limits[0].arc.point_normalized(w);
                return Err(UnverifiedContact::Position(crate::UnverifiedInterval {
                    range: span,
                    point,
                    measured: point.dist(limits[1].arc.point_normalized(w)),
                    upper: Some(gap.position),
                    tolerance: budget.position(),
                }));
            }
            total += crate::check::verified_differential(span, budget, |range| Partials::over(l, r, range).tangency())?;
        }
    }
    Ok(total)
}

#[test]
fn the_reference_checks_an_overlap_shorter_than_parameter_resolution() {
    let a = section(SHAPE, 1.0);
    let b = section(SHAPE + pm_numerics::PARAMETER_RESOLUTION, 2.0);
    let joint = |s: &CurvatureStation| s.normalized_pieces().next().unwrap()[0].range().1;
    assert_ne!(joint(&a), joint(&b));
    assert!(pm_numerics::same_parameter(joint(&a), joint(&b)));
    let spans = [Range::new(-1.0, 0.0), Range::new(0.0, 1.0)];
    let band = Range::new(-1.0, 1.0);
    for limits in [[&a, &a], [&a, &b], [&b, &a]] {
        reference_join(limits, spans, band).expect("the same tangent planes across a change of speed");
    }
}

/// Tilt the plane so that its normal has equal components in the profile and
/// extrusion directions. At the joint the profile curvature is zero, with
/// one-sided rates 0 and 4a. The normal curvature of the trace has half
/// these rates. The springs and the centre all translate with X − Z.
#[test]
fn the_same_section_can_have_different_velocities_at_a_support_joint() {
    let (_, [wall, _], _) = fixture();
    let centre = Vec3::Y * BALL;
    let velocity = Vec3::X - Vec3::Z;
    let n = (Vec3::X + Vec3::Z).normalized().unwrap();
    let q = centre + n * BALL;
    let plane = Surface::Plane(Plane::new(Frame::new(q, n, velocity.normalized().unwrap()).unwrap()));
    let s = SectionSolution {
        u: JOINT,
        x: [JOINT, 0.0, 0.0, 0.0],
        rate: [1.0, -1.0, velocity.length(), 0.0],
        ball: centre,
        ball_rate: velocity,
        radius: BALL,
        radius_rate: 0.0,
        radius_accel: 0.0,
        contacts: [Vec3::ZERO, q],
        contact_rates: [velocity; 2],
    };
    let arc = CurvatureArc::layout(
        centre,
        s.contacts,
        [SpringJet {
            curvature: 0.0,
            rate: 0.0,
        }; 2],
        SHAPE,
        false,
    )
    .unwrap();
    let uv = Vec2::new(JOINT, 0.0);
    assert_eq!(wall.smooth_sides(uv, C1_JOINT_ORDER).len(), 1);
    let sides = wall.smooth_sides(uv, C2_JOINT_ORDER);
    assert_eq!(sides.len(), 2);
    let stationary = SectionSolution {
        rate: [0.0; 4],
        contact_rates: [Vec3::ZERO; 2],
        ball_rate: Vec3::ZERO,
        ..s
    };
    assert_eq!(
        CurvatureStation::toward([&wall, &plane], &stationary, SHAPE, END),
        Err(LayoutError::Unresolved)
    );
    let mut at_middle = [Vec3::ZERO; 2];
    let mut sections = Vec::new();
    for (i, (_, signs)) in sides.enumerate() {
        assert_eq!(signs, [Some([-1.0, 1.0][i]), None]);
        let interval = [Range::new(0.0, JOINT), Range::new(JOINT, END)][i];
        let station = CurvatureStation::on_interval([&wall, &plane], &s, SHAPE, interval).unwrap();
        assert_eq!(
            station,
            CurvatureStation::toward([&wall, &plane], &s, SHAPE, [0.0, END][i]).unwrap()
        );
        assert_eq!(
            CurvatureStation::on_interval([&wall, &plane], &stationary, SHAPE, interval),
            Err(LayoutError::Unresolved)
        );
        let rate = arc
            .rate(&LayoutMotion {
                centre: velocity,
                springs: [velocity; 2],
                curvatures: [[0.0, 2.0 * BEND][i], 0.0],
            })
            .unwrap();
        for v in part_bounds(-1.0, 1.0, INTERVALS) {
            assert!(station.arc.point_normalized(v).dist(arc.point_normalized(v)) <= FIT_ACCURACY);
            let actual = station.arc.point_normalized_rate(&station.rate, v);
            let expected = arc.point_normalized_rate(&rate, v);
            assert!(actual.dist(expected) <= FIT_ACCURACY, "{i} {v} {actual:?} {expected:?}");
        }
        at_middle[i] = station.arc.point_normalized_rate(&station.rate, 0.0);
        sections.push(station);
    }
    assert!(at_middle[0].dist(at_middle[1]) > LINEAR_RESOLUTION);

    let candidate = CurvatureFit::project(&sections).unwrap();
    let (a, b) = candidate.basis.range();
    let spans = [Range::new(-1.0, 0.0), Range::new(0.0, 1.0)];
    // Before testing the velocities, compare to the untilted section
    // whose springs have different positions.
    assert!(matches!(
        reference_join([&sections[0], &section(SHAPE, 1.0)], spans, Range::new(-1.0, 1.0)),
        Err(UnverifiedContact::Position(_))
    ));
    let reference = reference_join([&sections[0], &sections[1]], spans, Range::new(a, b))
        .expect_err("the exact section has a crease");
    let along = |index: usize, side: usize, scale: f64| {
        tangent_strip(
            spans[side],
            candidate.basis.clone(),
            &candidate.rows[0][0],
            &candidate.rows[index][1],
            scale,
        )
    };
    let before = along(0, 0, 1.0);
    let after = along(1, 1, 1.0);
    let faster = along(0, 1, 2.0);
    super::adaptive::tangent_join(&before, &faster).expect("a change of speed preserves the planes");
    let err = super::adaptive::tangent_join(&before, &after).expect_err("the tilted section has a crease");
    for err in [reference, err] {
        let UnverifiedContact::Differential {
            bounds: Some(bound),
            budget,
            ..
        } = err
        else {
            panic!("{err:?}")
        };
        assert!(budget.excludes(bound.least_normal, bound.least_curvature), "{err:?}");
    }
}

/// Orthogonal rim on an earlier curvature section. The older section turns
/// through a right angle towards or away from the new spring.
#[test]
fn the_complete_sweep_over_an_earlier_curvature_section() {
    // Earlier middle radius, turn towards the spring, new middle radius and shape.
    const SIZES: [(f64, f64, f64, f64); 2] = [(10., 1., 3.5, 0.6), (3., -1., 3., 0.5)];
    const FIRST_SHAPE: f64 = 0.5;
    for (before, turn, radius, shape) in SIZES {
        let first = before * curvature_spring_ratio(FIRST_SHAPE);
        let arc = CurvatureArc::layout(
            Vec3::ZERO,
            [-Vec3::Y * (turn * first), Vec3::X * first],
            [SpringJet {
                curvature: 0.0,
                rate: 0.0,
            }; 2],
            FIRST_SHAPE,
            false,
        )
        .unwrap();
        let edge = arc.curve();
        let (lo, hi) = arc.contact_places();
        let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(edge.clone(), Vec3::Z)));
        let cut = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).unwrap()));
        let ball = radius * curvature_spring_ratio(shape);
        let blend = BlendSurface::new(
            BlendSupport::Surface(wall.clone(), NormalSide::Negative),
            BlendSupport::Surface(cut.clone(), NormalSide::Negative),
            Arc::new(BlendSection::Ball {
                size: BallSize::Radius(Law::Constant(ball)),
                curve: BallCurve::Arc,
            }),
            edge.clone(),
            lo,
            hi,
            BlendStart::Edge([Vec2::new(lo, 0.0), -Vec2::Y * (turn * first)]),
        )
        .unwrap();
        let supports = [&wall, &cut];
        let Curve::Nurbs(curve) = &edge else { unreachable!() };
        let knots = curve.knots();
        let mut ends = vec![lo];
        ends.extend(knots.intervals().skip(1).map(|(_, u, _)| u));
        ends.push(hi);
        let bands = adaptive::joined(&Build::of_surface(&blend), supports, shape, false, &ends);
        assert_eq!(bands.len(), knots.intervals().count());
        for pair in bands.windows(2) {
            adaptive::tangent_join(&pair[0], &pair[1]).expect("the whole shared section is tangent");
        }
        let paths: Vec<_> = knots
            .intervals()
            .map(|(i, _, _)| Segment::extracted(knots, i, |j| curve.points()[j as usize], |_| 1.0, false))
            .collect();
        verify_sweep(&bands, &paths, shape, |_| ball / BALL);
    }
}
