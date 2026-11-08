//! The bench of the tessellation: builds parts (of the library by id, or part files) and tessellates the world of each
//! at one quality. Reports per part the time of the tessellation (the median of several runs with the trace off), its
//! faces, points and triangles and the evaluations counted in a run with the trace at `Spans`; and per kind of surface
//! the faces, points, triangles and boundary points of the meshes with an independent measure of their quality: the
//! largest deviation from the surface at [`PROBES`] places per triangle over the chord, the triangles beyond
//! [`OVER_CHORD`] chords, and the largest angle between the normals at the ends of a side longer than the chord over
//! the angle. Times depend on the machine and its load; the ratios within one run and the counts are what compares.
//!
//! ```text
//! tess_bench <chord> <angle> library <data> <id>…
//! tess_bench <chord> <angle> parts <file>…
//! ```
//!
//! The environment variable `RUNS` sets the number of timed runs per part, `NO_CHECK` leaves out the measure of the
//! quality.
#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "a tool for measuring: it reports runs and decides nothing of the kernel"
    )
)]

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

use pm_analysis::{FaceMesh, MeshQuality, Tessellation};
use pm_api::file::read_part;
use pm_api::{TraceLevel, monotonic_clock};
use pm_features::Part;
use pm_geometric_algorithms::GeometricAlgorithmsSurface;
use pm_geometry::{Surface, SurfaceEval};
use pm_numerics::{Box2, Vec2, Vec3};
use pm_testing::{BugFiles, FeatureScriptTranslator, Library, LibraryManifest, repository_library};
use pm_topology::World;
use pm_trace::{Counter, Trace};

/// The timed runs per part without `RUNS`: an odd number, so that the median is one of them.
const DEFAULT_RUNS: usize = 3;

/// Milliseconds per second. A unit conversion.
const MILLIS_PER_SECOND: f64 = 1e3;

/// The places of a triangle at which the measure of the quality takes the deviation, in barycentric coordinates: the
/// centre, the middles of the sides (where the refinement measures) and the points halfway between the centre and the
/// corners (where it does not).
const PROBES: [[f64; 3]; 7] = [
    [1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0],
    [0.5, 0.5, 0.0],
    [0.0, 0.5, 0.5],
    [0.5, 0.0, 0.5],
    [2.0 / 3.0, 1.0 / 6.0, 1.0 / 6.0],
    [1.0 / 6.0, 2.0 / 3.0, 1.0 / 6.0],
    [1.0 / 6.0, 1.0 / 6.0, 2.0 / 3.0],
];

/// The deviation, in chords, beyond which the measure counts a triangle as too coarse: 5 % above the chord, beyond the
/// accuracy of the feet ([`FOOT_DIVISOR`]) and of the bound the refinement takes for a deviation.
const OVER_CHORD: f64 = 1.05;

/// The accuracy of a foot of the measure as a fraction of the chord: a hundredth, far below the deviations it judges.
const FOOT_DIVISOR: f64 = 100.0;

/// The counters reported per part and summed.
const COUNTERS: [Counter; 5] = [
    Counter::SurfaceEvaluations,
    Counter::CurveEvaluations,
    Counter::Projections,
    Counter::NewtonSolves,
    Counter::NewtonSteps,
];

/// The name of the kind of a surface.
fn kind(surface: &Surface) -> &'static str {
    match surface {
        Surface::Plane(_) => "plane",
        Surface::Cylinder(_) => "cylinder",
        Surface::Cone(_) => "cone",
        Surface::Sphere(_) => "sphere",
        Surface::Torus(_) => "torus",
        Surface::Nurbs(_) => "nurbs",
        Surface::Extrusion(_) => "extrusion",
        Surface::Sweep(_) => "sweep",
        Surface::Loft(_) | Surface::GuidedLoft(_) => "loft",
        Surface::Blend(_) => "blend",
    }
}

/// The sums over the meshes of one kind of surface.
#[derive(Default, Clone, Copy)]
struct Sums {
    faces: usize,
    points: usize,
    triangles: usize,
    boundary: usize,
    /// The largest deviation over the chord.
    worst: f64,
    /// The triangles deviating by more than [`OVER_CHORD`] chords.
    over: usize,
    /// The largest angle between the normals at the ends of a side longer than the chord, over the angle.
    worst_angle: f64,
}

impl Sums {
    fn add(&mut self, o: Sums) {
        self.faces += o.faces;
        self.points += o.points;
        self.triangles += o.triangles;
        self.boundary += o.boundary;
        self.worst = self.worst.max(o.worst);
        self.over += o.over;
        self.worst_angle = self.worst_angle.max(o.worst_angle);
    }
}

/// The distance of the point `p` of a triangle from `surface`, with `uv` its place interpolated over the triangle: the
/// smaller of the distances from the point there and from a foot sought from there, and where those miss the chord
/// the distance from the projection over `region`, the box in (u, v) of the mesh.
///
/// Decision: a deviation beyond the chord is confirmed by the projection. Both quick distances only bound the true one
/// from above: the middle in (u, v) can lie far beside a point of the mesh, where a parameter line turns fast, and
/// Newton fails there on a blend surface near a fold of it, the distance from the point at `uv` then standing for the
/// deviation. On the round about a rim near its axis that reported 10.4 chords for a triangle 0.65 chords from the
/// surface. Rejected: the projection for every place, which would make the measure far slower than the tessellation
/// it measures.
fn deviation_at(surface: &Surface, p: Vec3, uv: Vec2, region: Box2, quality: MeshQuality) -> f64 {
    let at_uv = surface.eval(uv.x, uv.y).dist(p);
    let quick = match surface.foot(p, uv, Box2::unbounded(), quality.chord() / FOOT_DIVISOR) {
        Ok(f) => surface.eval(f.x, f.y).dist(p).min(at_uv),
        Err(_) => at_uv,
    };
    if quick <= quality.chord() {
        return quick;
    }
    quick.min(surface.project(p, region).1)
}

/// The measure of the quality of `mesh` on `surface` (see the module): the largest deviation over the chord, the
/// triangles beyond [`OVER_CHORD`] and the largest angle over the angle.
fn quality_of(surface: &Surface, mesh: &FaceMesh, quality: MeshQuality) -> (f64, usize, f64) {
    let (mut worst, mut over, mut worst_angle) = (0.0f64, 0, 0.0f64);
    let region = Box2::from_points(mesh.uvs.iter().copied());
    for t in mesh.triangles.chunks(3) {
        let c = [t[0] as usize, t[1] as usize, t[2] as usize];
        let mut deviation = 0.0f64;
        for b in &PROBES {
            let p: Vec3 = mesh.points[c[0]] * b[0] + mesh.points[c[1]] * b[1] + mesh.points[c[2]] * b[2];
            let uv: Vec2 = mesh.uvs[c[0]] * b[0] + mesh.uvs[c[1]] * b[1] + mesh.uvs[c[2]] * b[2];
            deviation = deviation.max(deviation_at(surface, p, uv, region, quality) / quality.chord());
        }
        if deviation > OVER_CHORD {
            over += 1;
        }
        worst = worst.max(deviation);
        for i in 0..3 {
            let j = (i + 1) % 3;
            if mesh.points[c[i]].dist(mesh.points[c[j]]) > quality.chord() {
                worst_angle = worst_angle.max(mesh.normals[c[i]].angle(mesh.normals[c[j]]) / quality.angle());
            }
        }
    }
    (worst, over, worst_angle)
}

/// What one part measures.
struct Measured {
    millis: f64,
    kinds: BTreeMap<&'static str, Sums>,
    counters: Vec<u64>,
}

/// The measurement of the tessellation of `world`: `runs` timed, one at `Spans` for the counters and the meshes.
fn measure(world: &World, quality: MeshQuality, runs: usize, check: bool) -> Measured {
    let mut times: Vec<f64> = (0..runs)
        .map(|_| {
            let start = Instant::now();
            let tessellation = Tessellation::new(world, quality);
            let millis = start.elapsed().as_secs_f64() * MILLIS_PER_SECOND;
            drop(tessellation);
            millis
        })
        .collect();
    times.sort_by(f64::total_cmp);
    let (tessellation, record) = Trace::record(TraceLevel::Spans, "bench".to_string(), monotonic_clock, || {
        Tessellation::new(world, quality)
    });
    let record = record.expect("a recording at Spans has a record");
    let mut kinds: BTreeMap<&'static str, Sums> = BTreeMap::new();
    for (f, _) in world.faces().iter() {
        let Some(mesh) = tessellation.face(f) else { continue };
        let surface = world.face(f).surface();
        let (worst, over, worst_angle) = if check {
            quality_of(surface, mesh, quality)
        } else {
            (0.0, 0, 0.0)
        };
        kinds.entry(kind(surface)).or_default().add(Sums {
            faces: 1,
            points: mesh.points.len(),
            triangles: mesh.triangles.len() / 3,
            boundary: mesh.edges.iter().map(|e| e.indices.len()).sum(),
            worst,
            over,
            worst_angle,
        });
    }
    Measured {
        millis: times[times.len() / 2],
        kinds,
        counters: COUNTERS.iter().map(|&c| record.counters.get(c)).collect(),
    }
}

/// The sink of the bugs of the parts built.
fn sink() -> Arc<BugFiles> {
    Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-tess-bench"),
        "bench".to_string(),
    ))
}

/// The parts the arguments name, built; parts that do not build are left out.
fn parts(mode: &str, mut args: impl Iterator<Item = String>) -> Vec<(String, Part)> {
    let mut parts = Vec::new();
    match mode {
        "library" => {
            let data = PathBuf::from(args.next().expect("the directory of the data set"));
            let manifest = LibraryManifest::read(&repository_library().join("manifest.toml"))
                .expect("the manifest of the library reads");
            let mut library = Library::open(&manifest, &data).expect("the library opens");
            for id in args {
                let Ok(program) = library.program(&id) else { continue };
                let Ok(sketches) = library.sketches(&id) else { continue };
                if let Ok(t) =
                    FeatureScriptTranslator.translate_with_sketches(&program, sketches.as_ref(), sink(), &mut |_| {})
                    && t.result.is_ok()
                {
                    parts.push((id, t.part));
                }
            }
        }
        "parts" => {
            for file in args {
                let content = std::fs::read_to_string(&file).expect("a part file reads");
                let opened = read_part(&content).expect("a part reads");
                let mut part = Part::restore(sink(), opened.features, opened.rollback, opened.counters);
                if part.regenerate(0).is_ok() {
                    parts.push((file, part));
                }
            }
        }
        other => panic!("library or parts, got {other}"),
    }
    parts
}

fn main() {
    let mut args = std::env::args().skip(1);
    let number = |a: Option<String>| -> f64 { a.and_then(|a| a.parse().ok()).expect("a number") };
    let quality = MeshQuality::new(number(args.next()), number(args.next()));
    let mode = args.next().expect("library or parts");
    let runs = std::env::var("RUNS")
        .ok()
        .and_then(|r| r.parse().ok())
        .unwrap_or(DEFAULT_RUNS);
    let check = std::env::var("NO_CHECK").is_err();
    let parts = parts(&mode, args);
    let mut kinds: BTreeMap<&'static str, Sums> = BTreeMap::new();
    let mut counters = vec![0; COUNTERS.len()];
    let mut millis = 0.0;
    print!("part\tms\tfaces\tpoints\ttriangles");
    for c in COUNTERS {
        print!("\t{c:?}");
    }
    println!();
    for (name, part) in &parts {
        let m = measure(part.current().world(), quality, runs, check);
        let mut sums = Sums::default();
        for s in m.kinds.values() {
            sums.add(*s);
        }
        print!(
            "{name}\t{:.1}\t{}\t{}\t{}",
            m.millis, sums.faces, sums.points, sums.triangles
        );
        for (total, v) in counters.iter_mut().zip(&m.counters) {
            print!("\t{v}");
            *total += v;
        }
        println!();
        millis += m.millis;
        for (k, s) in m.kinds {
            kinds.entry(k).or_default().add(s);
        }
    }
    println!("\n{} parts, {millis:.1} ms", parts.len());
    println!("kind\tfaces\tpoints\ttriangles\tboundary\ttriangles/boundary\tworst/chord\tover\tworst/angle");
    for (k, s) in &kinds {
        println!(
            "{k}\t{}\t{}\t{}\t{}\t{:.2}\t{:.2}\t{}\t{:.2}",
            s.faces,
            s.points,
            s.triangles,
            s.boundary,
            s.triangles as f64 / s.boundary.max(1) as f64,
            s.worst,
            s.over,
            s.worst_angle
        );
    }
    for (c, v) in COUNTERS.iter().zip(counters) {
        println!("{c:?}\t{v}");
    }
}
