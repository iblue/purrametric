//! A fill's domain: the chains' pieces in a row, the plane they are filled over (or the rectangle of a four-sided
//! chain), the corners and kinks over it.

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "ported solver, to be brought to the three-valued comparisons"
    )
)]
#![allow(dead_code, reason = "ported solver: parts serve the fills still to be ported")]

use pm_numerics::{acos, cos, sin};

use super::support::scatter_axes;
use super::*;

/// Samples of a piece's length table.
const SIDE_TABLE: usize = 256;

/// The pieces of all chains in a row, each with its neighbours in its
/// chain (before, after).
pub(super) fn chain_order(loops: &[Vec<FillEdge>]) -> (Vec<FillEdge>, Vec<usize>, Vec<usize>) {
    let (mut prev, mut next) = (Vec::new(), Vec::new());
    let mut first = 0;
    for l in loops {
        for k in 0..l.len() {
            prev.push(first + (k + l.len() - 1) % l.len());
            next.push(first + (k + 1) % l.len());
        }
        first += l.len();
    }
    (loops.concat(), prev, next)
}

/// Points along the chains (`CHAIN_SAMPLES` per piece) as polygons per
/// chain.
pub(super) fn polys_of(loops: &[Vec<FillEdge>], pts: &[Vec2]) -> Loops2 {
    let mut out = Vec::new();
    let mut at = 0;
    for l in loops {
        out.push(pts[at..at + l.len() * CHAIN_SAMPLES].to_vec());
        at += l.len() * CHAIN_SAMPLES;
    }
    Loops2::new(out)
}

/// Four corners (the one chain turning sharply at four of its vertices):
/// the fill over a rectangle whose sides are the chain's four sides, by
/// their lengths (nothing to fold over a plane: a band, a round's piece);
/// else None.
pub(super) fn four_sides(src: &MeowSource, chain: &[FillEdge], prev: &[usize], loops: usize) -> Option<Sides> {
    let turn_at = |i: usize| -> f64 {
        let (a, b) = (&chain[prev[i]], &chain[i]);
        let (ea, eb) = (src.curve(a.edge), src.curve(b.edge));
        let ((a0, a1), (b0, b1)) = (range(src, a), range(src, b));
        // (each piece's direction from its own points: across the joint the
        // gap between the edges' ends, within their tolerance, would count
        // as the direction of a piece shorter than it is wide, and a sliver
        // between two smooth pieces as a corner)
        let v = eb.eval(b0);
        let t_in = (ea.eval(a1) - ea.eval(a1 - (a1 - a0) * 1e-6)).normalize();
        let t_out = (eb.eval(b0 + (b1 - b0) * 1e-6) - v).normalize();
        t_in.angle_to(t_out)
    };
    let sharp: Vec<usize> = (0..chain.len())
        .filter(|&i| turn_at(i) > Policy::DEFAULT.side_corner)
        .collect();
    (sharp.len() == 4 && loops == 1).then(|| Sides::new(src, chain, &sharp))
}

impl Sides {
    /// The four sides between the corners `sharp` (their pieces' starts).
    fn new(src: &MeowSource, chain: &[FillEdge], sharp: &[usize]) -> Sides {
        let n = chain.len();
        let mut side = vec![0; n];
        let mut lens = vec![0.0; n];
        let mut table = Vec::with_capacity(n);
        for (pi, fe) in chain.iter().enumerate() {
            let (a, b) = range(src, fe);
            let c = src.curve(fe.edge);
            let mut tb = vec![(a, 0.0)];
            let mut acc = 0.0;
            let mut prev = c.eval(a);
            for k in 1..=SIDE_TABLE {
                let t = a + (b - a) * k as f64 / SIDE_TABLE as f64;
                let q = c.eval(t);
                acc += q.dist(prev);
                prev = q;
                tb.push((t, acc));
            }
            for q in tb.iter_mut() {
                q.1 /= acc.max(1e-300);
            }
            lens[pi] = acc;
            table.push(tb);
        }
        for (k, &start) in sharp.iter().enumerate() {
            let end = sharp[(k + 1) % 4];
            let mut i = start;
            loop {
                side[i] = k;
                i = (i + 1) % n;
                if i == end {
                    break;
                }
            }
        }
        let side_len = |k: usize| (0..n).filter(|&i| side[i] == k).map(|i| lens[i]).sum::<f64>();
        let mut along = vec![(0.0, 1.0); n];
        for k in 0..4 {
            let total = side_len(k).max(1e-300);
            let mut acc = 0.0;
            let mut i = sharp[k];
            loop {
                along[i] = (acc / total, (acc + lens[i]) / total);
                acc += lens[i];
                i = (i + 1) % n;
                if i == sharp[(k + 1) % 4] {
                    break;
                }
            }
        }
        Sides {
            w: 0.5 * (side_len(0) + side_len(2)),
            h: 0.5 * (side_len(1) + side_len(3)),
            side,
            along,
            table,
        }
    }
}

/// The plane a fill is made over (`best_domain`), of directions about the
/// chain's best fit and its faces' mean normal, tilted up to `Policy::tilt_max`:
/// the one whose projection shortens the chain least (a stretch seen
/// end-on, e.g. a round's section starting along the wall it leaves, would
/// fold the chain into a cusp over the plane), without crossing itself;
/// nearer the first ones where it matters little. With the best score of
/// the untilted planes.
pub(super) fn fill_plane(
    src: &MeowSource,
    loops: &[Vec<FillEdge>],
    chain: &[FillEdge],
    prev: &[usize],
    next: &[usize],
    pts: &[Vec3],
    four_sided: bool,
) -> (Option<Domain>, f64) {
    let (centre, vals, vecs) = scatter_axes(pts);
    let k = (0..3).min_by(|&a, &b| vals[a].total_cmp(&vals[b])).unwrap_or(0);
    let mut dirs = vec![vecs[k]];
    let mut avg = Vec3::ZERO;
    for fe in chain {
        if let Some(b) = src.beside(fe.edge) {
            let ed = &src.edges[fe.edge];
            avg = avg + b.normal(b.pcurve.eval(0.5 * (ed.t0 + ed.t1)));
        }
    }
    dirs.extend(avg.try_normalize());
    let mut cands: Vec<(Vec3, f64)> = dirs.iter().map(|&n| (n, 0.0)).collect();
    for &n0 in &dirs {
        let x = n0.any_perp().normalize();
        let y = n0.cross(x);
        for k in 1..=TILT_STEPS {
            let th = Policy::DEFAULT.tilt_max * k as f64 / TILT_STEPS as f64;
            for j in 0..AZIMUTHS {
                let ph = std::f64::consts::TAU * j as f64 / AZIMUTHS as f64;
                cands.push(((n0 * cos(th) + (x * cos(ph) + y * sin(ph)) * sin(th)).normalize(), th));
            }
        }
    }
    let polys_at = |dm: &Domain| polys_of(loops, &pts.iter().map(|&p| dm.at(p)).collect::<Vec<_>>());
    let kept_at = |dm: &Domain| kept_over(chain, prev, next, pts, dm);
    let (domain, flat_best) = best_domain(cands, centre, &polys_at, &kept_at, four_sided);
    (domain.map(|d| d.0), flat_best)
}

/// How much of the chain a plane keeps: the least share of a stretch's
/// length left over it, and of its corners' turns and openings (0 for a
/// cusp, and for a corner seen straight; small turns aside: parameter
/// correction follows those).
fn kept_over(chain: &[FillEdge], prev: &[usize], next: &[usize], pts: &[Vec3], dm: &Domain) -> f64 {
    let pt_prev = |i: usize| {
        if i % CHAIN_SAMPLES == 0 {
            prev[i / CHAIN_SAMPLES] * CHAIN_SAMPLES + CHAIN_SAMPLES - 1
        } else {
            i - 1
        }
    };
    let pt_next = |i: usize| {
        if (i + 1) % CHAIN_SAMPLES == 0 {
            next[i / CHAIN_SAMPLES] * CHAIN_SAMPLES
        } else {
            i + 1
        }
    };
    let kept = (0..pts.len())
        .map(|i| {
            let (a, b) = (pts[i], pts[pt_next(i)]);
            let l = a.dist(b);
            if l > Policy::DEFAULT.same_knot {
                dm.at(b).dist(dm.at(a)) / l
            } else {
                1.0
            }
        })
        .fold(1.0f64, f64::min);
    let pi = std::f64::consts::PI;
    let share = |plane: f64, space: f64| {
        if space < Policy::DEFAULT.corner_turn {
            1.0
        } else {
            (plane / space).min(1.0)
        }
    };
    let corners_kept = (0..chain.len())
        .map(|k| {
            let i = k * CHAIN_SAMPLES;
            let (p, q, r) = (pts[pt_prev(i)], pts[i], pts[i + 1]);
            let turn_space = (q - p).angle_to(r - q);
            let (u_in, u_out) = (dm.at(q) - dm.at(p), dm.at(r) - dm.at(q));
            let turn_plane = acos((u_in.dot(u_out) / (u_in.len() * u_out.len()).max(1e-300)).clamp(-1.0, 1.0));
            share(turn_plane, turn_space).min(share(pi - turn_plane, pi - turn_space))
        })
        .fold(1.0f64, f64::min);
    kept.min(corners_kept)
}

/// The corners whose faces differ (their normals by more than
/// `Policy::corner_angle`): G1 and up are relaxed near them.
pub(super) fn corners_of(
    src: &MeowSource,
    chain: &[FillEdge],
    prev: &[usize],
    uv_at: &dyn Fn(usize, f64) -> Vec2,
) -> Vec<Vec2> {
    let normal_at = |fe: &FillEdge, start: bool| -> Option<Vec3> {
        let b = src.beside(fe.edge)?;
        let (t0, t1) = range(src, fe);
        Some(b.normal(b.pcurve.eval(if start { t0 } else { t1 })))
    };
    (0..chain.len())
        .filter(|&i| {
            let (a, b) = (&chain[prev[i]], &chain[i]);
            a.continuity != MeowContinuity::G0 && b.continuity != MeowContinuity::G0 && matches!((normal_at(a, false), normal_at(b, true)), (Some(na), Some(nb)) if na.dot(nb).abs() < cos(Policy::DEFAULT.corner_angle))
        })
        .map(|i| uv_at(i, range(src, &chain[i]).0))
        .collect()
}

/// Kinks: vertices where the chain turns in space but runs on straight (or
/// folds back) over the plane (a smooth surface over the plane cannot
/// follow them there; its samples near them weigh little, and parameter
/// correction bends the chain's course over the plane). A corner seen at
/// another angle is mapped by the surface; one seen (nearly) straight, or
/// folded back, is not.
pub(super) fn kinks_of(src: &MeowSource, chain: &[FillEdge], prev: &[usize], dm: &Domain) -> Vec<Vec2> {
    let plane = |t: Vec3| {
        let q = dm.at(dm.o + t) - dm.at(dm.o);
        q * (1.0 / q.length().max(1e-300))
    };
    let mut kinks = Vec::new();
    for i in 0..chain.len() {
        let (a, b) = (&chain[prev[i]], &chain[i]);
        let (ea, eb) = (src.curve(a.edge), src.curve(b.edge));
        let ((a0, a1), (b0, b1)) = (range(src, a), range(src, b));
        let (da, db) = ((a1 - a0) * 1e-6, (b1 - b0) * 1e-6);
        let v = eb.eval(b0);
        let t_in = (v - ea.eval(a1 - da)).normalize();
        let t_out = (eb.eval(b0 + db) - v).normalize();
        let turn3 = t_in.angle_to(t_out);
        let turn2 = acos(plane(t_in).dot(plane(t_out)).clamp(-1.0, 1.0));
        if turn3 > 2.0 * Policy::DEFAULT.kink_angle
            && (turn2 < Policy::DEFAULT.kink_kept * turn3 || turn2 > std::f64::consts::PI - Policy::DEFAULT.kink_angle)
        {
            kinks.push(dm.at(v));
        }
    }
    kinks
}

/// The plane a fill is made over, of the candidates (normal, tilt): the
/// best by what of the chain it keeps (`kept_at`, less the tilt's cost)
/// without folding it (`polys_at`), tilted only where the untilted ones do
/// not hold it well; with the best score of the untilted planes. A
/// four-sided chain (`four_sided`) stops looking where the untilted planes
/// fold it (it is filled over its rectangle).
fn best_domain(
    cands: Vec<(Vec3, f64)>,
    centre: Vec3,
    polys_at: &dyn Fn(&Domain) -> Loops2,
    kept_at: &dyn Fn(&Domain) -> f64,
    four_sided: bool,
) -> (Option<(Domain, f64, f64)>, f64) {
    let mut domain: Option<(Domain, f64, f64)> = None;
    let mut flat_best = f64::MIN;
    for (n0, th) in cands {
        let (e1, e2) = {
            let x = n0.any_perp().normalize();
            (x, n0.cross(x))
        };
        let dm = Domain { o: centre, e1, e2 };
        let polys = polys_at(&dm);
        let score = kept_at(&dm) - th * Policy::DEFAULT.tilt_cost;
        if th == 0.0 && !tangled(&polys) {
            flat_best = flat_best.max(score);
        }
        // (a four-sided chain the untilted planes do not hold: over its
        // rectangle, no plane needed)
        if th > 0.0 && four_sided && flat_best < Policy::DEFAULT.tilt_when {
            break;
        }
        // (tilted only where the untilted planes fold the chain or flatten a
        // corner)
        if th > 0.0
            && domain
                .as_ref()
                .is_some_and(|d| d.2 == 0.0 && d.1 >= Policy::DEFAULT.tilt_when)
        {
            break;
        }
        if domain.as_ref().is_some_and(|d| d.1 >= score) || tangled(&polys) {
            continue;
        }
        // (counter-clockwise, holes clockwise: the plane's normal the fill's
        // outward side)
        let area = polys.area();
        domain = Some((
            if area >= 0.0 {
                dm
            } else {
                Domain {
                    o: centre,
                    e1: e2,
                    e2: e1,
                }
            },
            score,
            th,
        ));
    }
    (domain, flat_best)
}

/// Whether a chain's polygons over a plane cross themselves or each other
/// (touching does not count), or a hole lies outside the outer one (the
/// largest).
fn tangled(polys: &Loops2) -> bool {
    if polys.crosses_itself() {
        return true;
    }
    let n = polys.loops().len();
    let outer = (0..n)
        .max_by(|&a, &b| polys.loop_area(a).abs().total_cmp(&polys.loop_area(b).abs()))
        .unwrap_or(0);
    (0..n)
        .filter(|&k| k != outer)
        .any(|k| polys.loop_winding(outer, polys.loops()[k][0]) == 0)
}

/// A ring's width over its plane at its narrowest: from each point of
/// either chain to the other chain's nearest. Held to its faces beyond
/// position, a ring is filled over the plane only where the plane's grid
/// gives that width as many spans as one of the fill's functions covers
/// (its degree and one). On a narrower one what the two rims ask for meets
/// in the same control points, and the ring was rippled all across: the
/// round about a pocket 17 × 24, 2 wide (3 to 4.5 spans; the mean
/// curvature going up and down by all of its size curvature continuous,
/// by a third tangent), a ring of 6 in a box of 28 (3.5 to 5 spans); the
/// rings of 8 spans and more were not. Such a ring is its band, where the
/// spans across are the band's own.
pub(super) fn ring_width(dm: &Domain, a: &[Vec3], b: &[Vec3]) -> f64 {
    let narrowest = |a: &[Vec3], b: &[Vec3]| -> f64 {
        a.iter()
            .map(|&p| b.iter().map(|q| dm.at(*q).dist(dm.at(p))).fold(f64::MAX, f64::min))
            .fold(f64::MAX, f64::min)
    };
    narrowest(a, b).min(narrowest(b, a))
}

/// How steeply a ring stands on its plane: of each point of either chain
/// and the other chain's point nearest to it over the plane, the rise along
/// the plane's normal over their distance over the plane, at its largest.
pub(super) fn ring_steepness(dm: &Domain, a: &[Vec3], b: &[Vec3]) -> f64 {
    let nrm = dm.e1.cross(dm.e2);
    let steepest = |a: &[Vec3], b: &[Vec3]| -> f64 {
        a.iter()
            .filter_map(|&p| {
                let q = b
                    .iter()
                    .min_by(|x, y| dm.at(**x).dist(dm.at(p)).total_cmp(&dm.at(**y).dist(dm.at(p))))?;
                Some((*q - p).dot(nrm).abs() / dm.at(*q).dist(dm.at(p)).max(1e-300))
            })
            .fold(0.0, f64::max)
    };
    steepest(a, b).max(steepest(b, a))
}

/// The plane's normal tilted (up to `Policy::tilt_max`) in these steps and
/// directions.
const TILT_STEPS: usize = 8;
const AZIMUTHS: usize = 16;
