//! A fill's domain: the chains' pieces in a row, the plane they are filled over (or the rectangle of a four-sided
//! chain), the corners and kinks over it.

#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "ported solver, to be brought to the three-valued comparisons"
    )
)]
use pm_numerics::{Comparison, acos, classify, cos, sin};

use super::*;

/// The Greville point of control point i of a clamped knot vector of degree p: the mean of its p inner knots.
pub(super) fn greville(knots: &[f64], p: usize, i: usize) -> f64 {
    (1..=p).map(|m| knots[i + m]).sum::<f64>() / p as f64
}

impl Domain {
    /// Height derivative along `d` of the plane with normal `face`. The caller
    /// establishes a resolved projection of that normal on the height axis.
    pub(super) fn slope(&self, d: Vec2, face: Vec3, projection: f64) -> f64 {
        -(self.e1 * d.x + self.e2 * d.y).dot(face) / projection
    }

    /// The fill in space from the heights (relative to the plane's origin): the control points at their Greville points
    /// in the plane.
    pub(super) fn lift(&self, grid: &Grid, h: &[f64]) -> Vec<f64> {
        let mut x = vec![0.0; grid.unknowns()];
        self.lift_into(grid, h, &mut x);
        x
    }

    /// Write a height field into the three-coordinate net of the same clamped grid.
    /// The scalar net supplies one height per control point.
    pub(super) fn lift_into(&self, grid: &Grid, h: &[f64], x: &mut [f64]) {
        let nrm = self.e1.cross(self.e2);
        for iu in 0..grid.cu {
            for iv in 0..grid.cv {
                let q = self.e1 * greville(&grid.ku, grid.p, iu)
                    + self.e2 * greville(&grid.kv, grid.p, iv)
                    + nrm * h[grid.at_scalar(iu, iv)];
                let i = grid.idx(iu, iv, 0);
                x[i..i + 3].copy_from_slice(&[q.x, q.y, q.z]);
            }
        }
    }
}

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

/// Four corners (the one chain not running on smoothly at four of its vertices, [`MeowSource::joint`]): the fill over
/// a rectangle whose sides are the chain's four sides, by their lengths; else None. Every side is then a chain that
/// runs on smoothly, which a line of the rectangle's grid can follow.
///
/// # Cost
/// Per vertex two derivatives and the lengths of two pieces; for four corners a table of lengths per piece.
pub(super) fn four_sides(src: &MeowSource, chain: &[FillEdge], prev: &[usize], loops: usize) -> Option<Sides> {
    let corners: Vec<usize> = (0..chain.len())
        .filter(|&i| src.joint(&chain[prev[i]], &chain[i]) != JointKind::Tangent)
        .collect();
    (corners.len() == 4 && loops == 1).then(|| Sides::new(src, chain, &corners))
}

/// A piece's parameter against its share of the piece's length: `SIDE_TABLE` steps even in the parameter, from the
/// piece's start to its end in the chain's direction, each with the length of the chords up to it over the whole; and
/// the piece's length, the sum of the chords.
pub(super) fn length_table(src: &MeowSource, fe: &FillEdge) -> (Vec<(f64, f64)>, f64) {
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
    (tb, acc)
}

/// The value of a piece's table of (parameter, value) at the parameter t, linear between its entries; the parameters
/// run from the piece's start to its end, rising or falling.
pub(super) fn table_at(tb: &[(f64, f64)], t: f64) -> f64 {
    let n = tb.len();
    let (ta, tz) = (tb[0].0, tb[n - 1].0);
    if (tz - ta).abs() < TINY {
        return tb[0].1;
    }
    let i = tb
        .partition_point(|q| (q.0 - ta) / (tz - ta) < (t - ta) / (tz - ta))
        .clamp(1, n - 1);
    let (a, b) = (tb[i - 1], tb[i]);
    let f = if b.0 != a.0 {
        ((t - a.0) / (b.0 - a.0)).clamp(0.0, 1.0)
    } else {
        0.0
    };
    a.1 + (b.1 - a.1) * f
}

/// The parameter at the share `share` of a piece's table of (parameter, share), linear between its entries.
///
/// # Preconditions
/// The table has at least two entries and its shares rise from 0 to 1; `share` lies in [0, 1].
pub(super) fn parameter_at(table: &[(f64, f64)], share: f64) -> f64 {
    let n = table.len();
    let i = table
        .partition_point(|q| {
            compare_exact(q.1, share, "shares of one table, which rise from entry to entry") == Ordering::Less
        })
        .clamp(1, n - 1);
    let ((t0, s0), (t1, s1)) = (table[i - 1], table[i]);
    match compare_exact(s1, s0, "two shares of one table as computed: equal ones are no step") {
        Ordering::Greater => t0 + (t1 - t0) * (share - s0) / (s1 - s0),
        Ordering::Less | Ordering::Equal => t0,
    }
}

impl Sides {
    /// The four sides between the corners `corners` (their pieces' starts).
    fn new(src: &MeowSource, chain: &[FillEdge], corners: &[usize]) -> Sides {
        let n = chain.len();
        let mut side = vec![0; n];
        let mut lens = vec![0.0; n];
        let mut table = Vec::with_capacity(n);
        for (pi, fe) in chain.iter().enumerate() {
            let (tb, len) = length_table(src, fe);
            lens[pi] = len;
            table.push(tb);
        }
        for (k, &start) in corners.iter().enumerate() {
            let end = corners[(k + 1) % 4];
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
            let mut i = corners[k];
            loop {
                along[i] = (acc / total, (acc + lens[i]) / total);
                acc += lens[i];
                i = (i + 1) % n;
                if i == corners[(k + 1) % 4] {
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
/// fold the chain into a cusp over the plane), without crossing itself and
/// enclosing an area (a chain that lies on itself, as a line and the same line
/// back, encloses none over any plane and has no domain);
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
    let scatter = pm_numerics::Scatter::of(pts.iter().map(|&p| (p, 1.0)));
    let centre = scatter.centre;
    let mut dirs = vec![scatter.axes[0]];
    let mut avg = Vec3::ZERO;
    for fe in chain {
        if let Some(b) = src.beside(fe.edge) {
            let ed = &src.edges[fe.edge];
            avg = avg + b.normal(b.place(0.5 * (ed.t0 + ed.t1), 1));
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
    let wedges = wedges_at_corners(src, chain, prev);
    let kept_at = |dm: &Domain, area: f64| kept_over(chain, prev, next, pts, &wedges, dm, area);
    // The area a fill of this size cannot tell from none: its tolerance times its size.
    let size = diagonal(pts);
    let least_area = tol_of(size) * size;
    let (domain, flat_best) = best_domain(cands, centre, &polys_at, &kept_at, four_sided, least_area);
    (domain.map(|d| d.0), flat_best)
}

/// The two wedges a fill can take at a corner of its chain, each by the smallest dihedral angle the fill makes in it
/// with the faces beside the two pieces there. At a corner the fill's tangent plane
/// is the plane of the two tangents; the fill lies either in the wedge between them under the chain's turn (`convex`)
/// or in the rest of that plane (`reflex`). Each face beside meets the fill along its piece at the angle between the
/// direction into the face and the fill's direction across the piece in the wedge: 0 where the fill folds back over
/// the face, π where it continues it.
#[derive(Clone, Copy, Debug)]
struct Wedges {
    convex: f64,
    reflex: f64,
}

impl Wedges {
    /// The share of the larger of the two angles that the wedge `convex` (or the other one) keeps: 1 for the wedge
    /// farther from folding over a face beside, 0 for one that folds back over it; 1 for both where both fold.
    fn kept(&self, convex: bool) -> f64 {
        let best = self.convex.max(self.reflex);
        let shown = if convex { self.convex } else { self.reflex };
        if best > 0.0 { shown / best } else { 1.0 }
    }
}

impl FillEdge {
    /// The tangent in the direction in which the boundary follows this piece at its parameter t.
    pub(super) fn along(&self, src: &MeowSource, t: f64) -> Vec3 {
        let tangent = src.tangent(self.edge, t);
        if self.forward { tangent } else { -tangent }
    }
}

/// Per piece, at the vertex where it starts: the [`Wedges`] of the fill there, None where neither piece has a face
/// beside or the chain does not turn. Read only where the chain turns as a corner.
///
/// # Cost
/// Two normals and two tangents per piece.
fn wedges_at_corners(src: &MeowSource, chain: &[FillEdge], prev: &[usize]) -> Vec<Option<Wedges>> {
    (0..chain.len())
        .map(|i| {
            let (a, b) = (&chain[prev[i]], &chain[i]);
            let (ta, tb) = (range(src, a).1, range(src, b).0);
            let (t_in, t_out) = (a.along(src, ta).normalized()?, b.along(src, tb).normalized()?);
            let m = t_in.cross(t_out).normalized()?;
            // across each piece in the convex wedge: toward the other piece
            [(a, ta, m.cross(t_in)), (b, tb, m.cross(t_out))]
                .into_iter()
                .filter(|(fe, _, _)| src.beside(fe.edge).is_some())
                .map(|(fe, t, across)| {
                    let c = src.toward_face(fe.edge, t).dot(across).clamp(-1.0, 1.0);
                    Wedges {
                        convex: acos(c),
                        reflex: acos(-c),
                    }
                })
                .reduce(|o, p| Wedges {
                    convex: o.convex.min(p.convex),
                    reflex: o.reflex.min(p.reflex),
                })
        })
        .collect()
}

/// How much of the chain a plane keeps: the least share of a stretch's
/// length left over it, and of its corners' turns and openings (0 for a
/// cusp, and for a corner seen straight; small turns aside: parameter
/// correction follows those).
///
/// At a corner the plane decides which of the two wedges between the pieces' tangents the fill takes: the one it shows
/// inside the domain. The corner keeps at most the share that this wedge keeps of its [`Wedges`]: a plane that shows
/// the fill folded back over a face beside (as over a face beside both pieces, whose tangent plane they span) keeps
/// nothing of the corner. `wedges` holds them per corner ([`wedges_at_corners`]); `area` is the signed area of the
/// chain over the plane, positive where the fill lies to the left of the chain over it.
fn kept_over(
    chain: &[FillEdge],
    prev: &[usize],
    next: &[usize],
    pts: &[Vec3],
    wedges: &[Option<Wedges>],
    dm: &Domain,
    area: f64,
) -> f64 {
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
            let turn_kept = share(turn_plane, turn_space).min(share(pi - turn_plane, pi - turn_space));
            if turn_space < Policy::DEFAULT.corner_turn {
                return turn_kept;
            }
            match wedges[k] {
                // (the wedge it shows: under the turn where the chain turns toward the fill over the plane)
                Some(w) => turn_kept.min(w.kept(u_in.cross(u_out) * area > 0.0)),
                None => turn_kept,
            }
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
        Some(b.normal(b.place(if start { t0 } else { t1 }, 1)))
    };
    (0..chain.len())
        .filter(|&i| {
            let (a, b) = (&chain[prev[i]], &chain[i]);
            a.continuity != Continuity::G0 && b.continuity != Continuity::G0 && matches!((normal_at(a, false), normal_at(b, true)), (Some(na), Some(nb)) if na.dot(nb).abs() < cos(Policy::DEFAULT.corner_angle))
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
pub(super) fn kinks_of(
    src: &MeowSource,
    chain: &[FillEdge],
    prev: &[usize],
    over: &dyn Fn(usize, Vec3) -> Vec2,
    at: &dyn Fn(usize, Vec3) -> Vec2,
) -> Vec<Vec2> {
    let mut kinks = Vec::new();
    for i in 0..chain.len() {
        // (each piece's direction from its own derivative: the gap between the ends of the two pieces, within their
        // tolerance, has a direction of its own that says nothing about the chain)
        let (before, after) = (src.chain_piece(&chain[prev[i]]), src.chain_piece(&chain[i]));
        let (Some(t_in), Some(t_out)) = (
            before.tangent_at(before.end_parameter()).normalized(),
            after.tangent_at(after.start_parameter()).normalized(),
        ) else {
            continue;
        };
        let v = after.start();
        let turn3 = t_in.angle_to(t_out);
        let turn2 = acos(over(prev[i], t_in).dot(over(i, t_out)).clamp(-1.0, 1.0));
        if turn3 > 2.0 * Policy::DEFAULT.kink_angle
            && (turn2 < Policy::DEFAULT.kink_kept * turn3 || turn2 > std::f64::consts::PI - Policy::DEFAULT.kink_angle)
        {
            kinks.push(at(i, v));
        }
    }
    kinks
}

/// The plane a fill is made over, of the candidates (normal, tilt): the
/// best by what of the chain it keeps (`kept_at`, of the plane and the
/// chain's signed area over it, less the tilt's cost)
/// without folding it (`polys_at`: crossing itself, or enclosing no more than
/// `least_area`, the area a fill cannot tell from none), tilted only where
/// the untilted ones do not hold it well; with the best score of the untilted
/// planes. A four-sided chain (`four_sided`) stops looking where the untilted
/// planes fold it (it is filled over its rectangle).
fn best_domain(
    cands: Vec<(Vec3, f64)>,
    centre: Vec3,
    polys_at: &dyn Fn(&Domain) -> Loops2,
    kept_at: &dyn Fn(&Domain, f64) -> f64,
    four_sided: bool,
    least_area: f64,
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
        let area = polys.area();
        let score = kept_at(&dm, area) - th * Policy::DEFAULT.tilt_cost;
        let folded = tangled(&polys) || !encloses(area, least_area);
        if th == 0.0 && !folded {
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
        if domain.as_ref().is_some_and(|d| d.1 >= score) || folded {
            continue;
        }
        // (counter-clockwise, holes clockwise: the plane's normal the fill's
        // outward side)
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

/// Whether polygons of the signed area `area` enclose an area: more than `least_area` of either sign. An area that
/// a fill cannot tell from none (a chain that lies on itself, a line and the same line back) is a clean failure, as
/// none.
fn encloses(area: f64, least_area: f64) -> bool {
    match classify(area.abs(), least_area) {
        Comparison::Greater => true,
        Comparison::Within | Comparison::Less => false,
    }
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
