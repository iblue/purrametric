//! The bench of the exact evaluation of procedural surfaces: regenerates a part, takes the faces of its result whose
//! surface is of a type asked for, and times per face the point, the derivatives of each order, the bounding box, the
//! normal cone, the bounds of the derivatives and all enclosures of the first order together, the bounds of the higher
//! derivatives and the approximation over a grid of the box of the face in the parameter plane, each the median of
//! several runs, the enclosures each on a fresh copy of the surface (cold, as a search meets them). Times depend on the
//! machine and its load; the ratios within one run are what compares. The last line is a checksum of the bits of every
//! result, which tells whether a change of the evaluation changed any.
//!
//! ```text
//! eval_bench <part file> [surface type]
//! ```
//!
//! The surface type is the name of a variant of [`Surface`] in lower case (`guidedloft` by default). The environment
//! variable `RUNS` sets the number of timed runs per measurement.
#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "a tool for measuring: it reports runs and decides nothing of the kernel"
    )
)]

use std::fs;
use std::hint::black_box;
use std::sync::Arc;
use std::time::Instant;

use pm_api::file::read_part;
use pm_features::Part;
use pm_geometry::{Surface, SurfaceEval};
use pm_numerics::{Box2, Box3, Transform, Vec2, Vec3};
use pm_testing::BugFiles;

/// The timed runs per measurement without `RUNS`: an odd number, so that the median is one of them.
const DEFAULT_RUNS: usize = 7;

/// The points per direction of the grid of point evaluations over the box of a face.
const POINT_GRID: usize = 64;

/// The regions per direction of the grid of enclosures over the box of a face.
const REGION_GRID: usize = 8;

/// The regions per direction of the grid of the bounds of higher derivatives and of the approximations: as fine as
/// the nodes of a search on the patches reach where they carry a patch.
const SMALL_GRID: usize = 32;

/// The columns timed on fresh copies of the surface: the box, the cone, the bounds, all of the first order, the
/// bounds of the higher derivatives and the approximation.
const ENCLOSURE_COLUMNS: usize = 6;

/// The highest order of derivatives timed: that of the curvature, which the searches ask for most.
const TIMED_ORDER: usize = 2;

/// A checksum of the bits of numbers (FNV-1a over their bit patterns): the same results, the same sum.
struct Checksum(u64);

impl Checksum {
    /// The offset basis of FNV-1a.
    const OFFSET: u64 = 0xcbf2_9ce4_8422_2325;
    /// The prime of FNV-1a.
    const PRIME: u64 = 0x0100_0000_01b3;

    fn number(&mut self, x: f64) {
        self.0 = (self.0 ^ x.to_bits()).wrapping_mul(Self::PRIME);
    }

    fn vector(&mut self, v: Vec3) {
        for k in 0..3 {
            self.number(v.component(k));
        }
    }

    fn boxed(&mut self, b: &Box3) {
        self.vector(b.min);
        self.vector(b.max);
    }
}

/// The part of `content`, restored and ready to regenerate.
fn restored(content: &str) -> Part {
    let opened = read_part(content).expect("a part reads");
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-eval-bench"),
        "bench".to_string(),
    ));
    Part::restore(sink, opened.features, opened.rollback, opened.counters)
}

/// The name of the type of a surface in lower case, as the command line asks for it.
fn kind(surface: &Surface) -> &'static str {
    match surface {
        Surface::Plane(_) => "plane",
        Surface::Cylinder(_) => "cylinder",
        Surface::Cone(_) => "cone",
        Surface::Sphere(_) => "sphere",
        Surface::Torus(_) => "torus",
        Surface::Nurbs(_) => "nurbs",
        Surface::Extrusion(_) => "extrusion",
        Surface::Blend(_) => "blend",
        Surface::Sweep(_) => "sweep",
        Surface::Loft(_) => "loft",
        Surface::GuidedLoft(_) => "guidedloft",
    }
}

/// The median over `runs` runs of the time of `f` in nanoseconds per call, `f` making `calls` calls.
fn median(runs: usize, calls: usize, mut f: impl FnMut()) -> f64 {
    let mut times: Vec<f64> = (0..runs)
        .map(|_| {
            let start = Instant::now();
            f();
            start.elapsed().as_secs_f64() * 1e9 / calls as f64
        })
        .collect();
    times.sort_by(f64::total_cmp);
    times[times.len() / 2]
}

/// The point at (i, j) of a grid of `n` by `n` over `uv`, the ends included.
fn grid(uv: Box2, n: usize, i: usize, j: usize) -> Vec2 {
    let at = |lo: f64, hi: f64, k: usize| lo + (hi - lo) * k as f64 / (n - 1) as f64;
    Vec2::new(at(uv.min.x, uv.max.x, i), at(uv.min.y, uv.max.y, j))
}

/// The regions of a grid of `n` by `n` over `uv`.
fn regions(uv: Box2, n: usize) -> Vec<Box2> {
    let at = |lo: f64, hi: f64, k: usize| lo + (hi - lo) * k as f64 / n as f64;
    let mut out = Vec::new();
    for i in 0..n {
        for j in 0..n {
            out.push(Box2::new(
                Vec2::new(at(uv.min.x, uv.max.x, i), at(uv.min.y, uv.max.y, j)),
                Vec2::new(at(uv.min.x, uv.max.x, i + 1), at(uv.min.y, uv.max.y, j + 1)),
            ));
        }
    }
    out
}

fn main() {
    let mut args = std::env::args().skip(1);
    let file = args.next().expect("the part file");
    let wanted = args.next().unwrap_or_else(|| "guidedloft".to_string());
    let runs = std::env::var("RUNS")
        .ok()
        .and_then(|r| r.parse().ok())
        .unwrap_or(DEFAULT_RUNS);
    let mut part = restored(&fs::read_to_string(&file).expect("the part file reads"));
    let _ = part.regenerate(0);
    let state = part.current();
    let mut faces: Vec<(Surface, Box2)> = Vec::new();
    for &b in state.bodies() {
        for face in state.world().body(b).faces() {
            if kind(face.surface()) == wanted {
                let uv = face.lanes().fold(Box2::empty(), |b, lane| b.union(&lane.uv_box()));
                faces.push((face.surface().clone(), uv));
            }
        }
    }
    println!("face\teval\td0\td1\td2\tbox\tcone\tbounds\tfirst\thigher\tapprox\t(ns per call)");
    let mut sums = [0.0; 10];
    let mut check = Checksum(Checksum::OFFSET);
    for (k, (surface, uv)) in faces.iter().enumerate() {
        let points: Vec<Vec2> = (0..POINT_GRID)
            .flat_map(|i| (0..POINT_GRID).map(move |j| (i, j)))
            .map(|(i, j)| grid(*uv, POINT_GRID, i, j))
            .collect();
        let areas = regions(*uv, REGION_GRID);
        let smalls = regions(*uv, SMALL_GRID);
        let mut row = vec![median(runs, points.len(), || {
            for p in &points {
                black_box(surface.eval(p.x, p.y));
            }
        })];
        for order in 0..=TIMED_ORDER {
            row.push(median(runs, points.len(), || {
                for p in &points {
                    black_box(surface.derivatives(p.x, p.y, order));
                }
            }));
        }
        // Each run of an enclosure on a fresh copy of the surface, so that what a type keeps from earlier calls (the
        // rows of a guided loft) does not count.
        let copies: Vec<Surface> = (0..ENCLOSURE_COLUMNS * runs)
            .map(|_| surface.transformed(&Transform::IDENTITY))
            .collect();
        let mut fresh = copies.iter();
        row.push(median(runs, areas.len(), || {
            let s = fresh.next().expect("a copy per run");
            for r in &areas {
                black_box(s.bounding_box(*r));
            }
        }));
        row.push(median(runs, areas.len(), || {
            let s = fresh.next().expect("a copy per run");
            for r in &areas {
                black_box(s.normal_cone(*r));
            }
        }));
        row.push(median(runs, areas.len(), || {
            let s = fresh.next().expect("a copy per run");
            for r in &areas {
                black_box(s.derivative_bounds(*r));
            }
        }));
        for p in &points {
            check.vector(surface.eval(p.x, p.y));
            for order in 0..=TIMED_ORDER {
                let d = surface.derivatives(p.x, p.y, order);
                for i in 0..=order {
                    for j in 0..=order - i {
                        check.vector(d.at(i, j));
                    }
                }
            }
        }
        for r in &smalls {
            if let Some(a) = surface.approximate(*r) {
                for p in a.patch.hull() {
                    check.vector(p);
                }
                check.number(a.deviation.position);
                check.number(a.deviation.normal_angle);
            }
            if let Some(h) = surface.higher_derivative_bounds(*r) {
                for x in h.third.iter().chain(&h.fourth) {
                    check.number(*x);
                }
            }
        }
        for r in &areas {
            check.boxed(&surface.bounding_box(*r));
            let cone = surface.normal_cone(*r);
            check.vector(cone.axis());
            check.number(cone.half_angle());
            if let Some(b) = surface.derivative_bounds(*r) {
                check.number(b.x);
                check.number(b.y);
            }
        }
        row.push(median(runs, areas.len(), || {
            let s = fresh.next().expect("a copy per run");
            for r in &areas {
                black_box(s.first_order_enclosures(*r));
            }
        }));
        row.push(median(runs, smalls.len(), || {
            let s = fresh.next().expect("a copy per run");
            for r in &smalls {
                black_box(s.higher_derivative_bounds(*r));
            }
        }));
        row.push(median(runs, smalls.len(), || {
            let s = fresh.next().expect("a copy per run");
            for r in &smalls {
                black_box(s.approximate(*r));
            }
        }));
        for (s, x) in sums.iter_mut().zip(&row) {
            *s += x;
        }
        let cells: Vec<String> = row.iter().map(|x| format!("{x:.0}")).collect();
        println!("{k} {surface}\t{}", cells.join("\t"));
    }
    let cells: Vec<String> = sums.iter().map(|x| format!("{x:.0}")).collect();
    println!("sum ({} faces)\t{}", faces.len(), cells.join("\t"));
    println!("checksum {:016x}", check.0);
}
