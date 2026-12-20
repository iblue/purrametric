//! The bench of the tessellation: builds parts (of the library by id, or part files) and tessellates the world of each
//! at one quality. Reports per part the time of the tessellation (the median of several runs with the trace off), its
//! faces, points and triangles, the digest of its meshes ([`digest_of`]), by which two builds of the tessellation are
//! compared for the same meshes in every bit, and the evaluations counted in a run with the trace at `Spans`; and per
//! kind of surface
//! the faces, points, triangles and boundary points of the meshes with an independent measure of their quality: the
//! largest deviation from the surface at [`PROBES`] places per triangle over the chord, the triangles beyond
//! [`OVER_CHORD`] chords, and the largest angle between the normals at the ends of a side longer than the chord over
//! the angle; and per kind the shape of the triangles in space ([`Shape`]): how stretched they are (the longest side
//! over the height on it) and their smallest angles, the stretched ones told apart by whether the boundary of the face
//! forces them and whether they are wider than the chord. Times depend on the machine and its load; the ratios within one run and the counts are what compares.
//!
//! ```text
//! tess_bench <chord> <angle> library <data> <id>…
//! tess_bench <chord> <angle> parts <file>…
//! ```
//!
//! The environment variable `RUNS` sets the number of timed runs per part, `NO_CHECK` leaves out the measure of the
//! quality, and `DUMP` names a directory into which the meshes of every part are written as a Wavefront OBJ file, one
//! group per face named by the kind of its surface, to look at them in another program. A part whose tessellation
//! fails is reported in its line (`FAILED`) and counted, and left out of the sums.
#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "a tool for measuring: it reports runs and decides nothing of the kernel"
    )
)]

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;

use pm_analysis::{FaceMesh, MeshQuality, Tessellation};
use pm_api::file::read_part;
use pm_api::{TraceLevel, monotonic_clock};
use pm_features::Part;
use pm_geometric_algorithms::GeometricAlgorithmsSurface;
use pm_geometry::{Surface, SurfaceEval};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3, atan2};
use pm_testing::{BugFiles, FeatureScriptTranslator, Library, LibraryManifest, repository_library};
use pm_topology::World;
use pm_trace::{Counter, Trace};

/// The timed runs per part without `RUNS`: an odd number, so that the median is one of them.
const DEFAULT_RUNS: usize = 3;

/// Milliseconds per second. A unit conversion.
const MILLIS_PER_SECOND: f64 = 1e3;

/// The offset basis of the FNV-1a hash of 64 bits, the value its digest begins with.
const FNV_OFFSET: u64 = 0xcbf2_9ce4_8422_2325;

/// The prime of the FNV-1a hash of 64 bits.
const FNV_PRIME: u64 = 0x0000_0100_0000_01b3;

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

/// The stretches (the longest side of a triangle over the height on it) beyond which the measure of the shape counts
/// a triangle: 4, a triangle twice as stretched as half a square (2) and three and a half times an equilateral one
/// (2 / √3), beyond which a triangle reads as a needle in a drawn mesh; and 16, four times that, the slivers. Depend on
/// nothing else.
const STRETCH_BOUNDS: [f64; 2] = [4.0, 16.0];

/// The smallest angle of a triangle, in degrees, below which the measure of the shape counts it: about the bound of
/// Delaunay refinement (arcsin(1 / (2√2)) ≈ 20.7°), below which a triangulation of a plane counts as badly shaped.
const SMALL_ANGLE_DEGREES: f64 = 20.0;

/// The largest angle of a triangle, in degrees: that of a straight line, which follows from the geometry.
const LARGEST_ANGLE_DEGREES: f64 = 180.0;

/// The fractions of the triangles at which the measure of the shape reports their stretch: the median, and the worst
/// tenth and hundredth.
const STRETCH_QUANTILES: [f64; 3] = [0.5, 0.9, 0.99];

/// The counters reported per part and summed.
const COUNTERS: [Counter; 5] = [
    Counter::SurfaceEvaluations,
    Counter::CurveEvaluations,
    Counter::Projections,
    Counter::NewtonSolves,
    Counter::NewtonSteps,
];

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

/// The shape in space of the triangles of the meshes of one kind of surface.
///
/// A triangle with two corners at one place (within the linear resolution: the triangles along a pole, which a file
/// of the mesh leaves out) is `collapsed` and has no shape. A stretched triangle is `forced` if its longest side lies
/// on a lane and its third corner on the boundary of the face as well: the samples of the edges, which the faces at
/// them share, leave the face no better triangle there. Every other stretched triangle is the choice of the mesh.
#[derive(Clone)]
struct Shape {
    /// The stretch of every triangle that is not collapsed.
    stretches: Vec<f64>,
    collapsed: usize,
    /// Per bound of [`STRETCH_BOUNDS`] the triangles beyond it that the boundary does not force, and those it does.
    free: [usize; 2],
    forced: [usize; 2],
    /// Per bound the triangles beyond it that the boundary does not force and that are wider than the chord (their
    /// height on their longest side): a narrower one lies within the chord of that side, and no quality resolves it.
    wide: [usize; 2],
    /// The area of all triangles, and per bound that of the triangles beyond it that the boundary does not force.
    area: f64,
    free_area: [f64; 2],
    /// The triangles with an angle below [`SMALL_ANGLE_DEGREES`] that the boundary does not force, and the smallest
    /// angle of such a triangle, in degrees.
    small_angles: usize,
    smallest_angle: f64,
}

/// No triangle: every count 0, and the smallest angle the largest a triangle can have, so that the first triangle
/// sets it.
impl Default for Shape {
    fn default() -> Shape {
        Shape {
            stretches: Vec::new(),
            collapsed: 0,
            free: [0; 2],
            forced: [0; 2],
            wide: [0; 2],
            area: 0.0,
            free_area: [0.0; 2],
            small_angles: 0,
            smallest_angle: LARGEST_ANGLE_DEGREES,
        }
    }
}

impl Shape {
    fn add(&mut self, o: &Shape) {
        self.stretches.extend_from_slice(&o.stretches);
        self.collapsed += o.collapsed;
        for k in 0..STRETCH_BOUNDS.len() {
            self.free[k] += o.free[k];
            self.forced[k] += o.forced[k];
            self.wide[k] += o.wide[k];
            self.free_area[k] += o.free_area[k];
        }
        self.area += o.area;
        self.small_angles += o.small_angles;
        self.smallest_angle = self.smallest_angle.min(o.smallest_angle);
    }

    /// The stretch at the fraction `q` of the triangles in ascending order; 0 without a triangle.
    fn quantile(&self, q: f64) -> f64 {
        let mut sorted = self.stretches.clone();
        sorted.sort_by(f64::total_cmp);
        match sorted.len() {
            0 => 0.0,
            n => sorted[((n - 1) as f64 * q).round() as usize],
        }
    }
}

/// The shape of the triangles of `mesh` in space (see [`Shape`]).
fn shape_of(mesh: &FaceMesh, quality: MeshQuality) -> Shape {
    let mut shape = Shape::default();
    let mut on_boundary = vec![false; mesh.points.len()];
    let mut lane_sides = BTreeSet::new();
    for edge in &mesh.edges {
        for &i in &edge.indices {
            on_boundary[i as usize] = true;
        }
        for w in edge.indices.windows(2) {
            lane_sides.insert((w[0].min(w[1]), w[0].max(w[1])));
        }
    }
    for t in mesh.triangles.chunks(3) {
        let p = [t[0], t[1], t[2]].map(|i| mesh.points[i as usize]);
        // Side i runs from corner i to the next one.
        let sides = [0, 1, 2].map(|i| p[i].dist(p[(i + 1) % 3]));
        if sides.iter().any(|&s| s <= LINEAR_RESOLUTION) {
            shape.collapsed += 1;
            continue;
        }
        let longest = (0..3)
            .max_by(|&i, &j| sides[i].total_cmp(&sides[j]))
            .expect("three sides");
        let area = Vec3::area_vector(p).length();
        let stretch = sides[longest] * sides[longest] / (2.0 * area);
        // The smallest angle lies opposite the shortest side, at the corner that is not on it: between the sides
        // from there, whose cross product is twice the area.
        let shortest = (0..3)
            .min_by(|&i, &j| sides[i].total_cmp(&sides[j]))
            .expect("three sides");
        let apex = p[(shortest + 2) % 3];
        let along = (p[shortest] - apex).dot(p[(shortest + 1) % 3] - apex);
        let angle = atan2(2.0 * area, along).to_degrees();
        let (a, b, c) = (t[longest], t[(longest + 1) % 3], t[(longest + 2) % 3]);
        let forced = lane_sides.contains(&(a.min(b), a.max(b))) && on_boundary[c as usize];
        shape.stretches.push(stretch);
        shape.area += area;
        for (k, &bound) in STRETCH_BOUNDS.iter().enumerate() {
            if stretch > bound {
                if forced {
                    shape.forced[k] += 1;
                } else {
                    shape.free[k] += 1;
                    shape.free_area[k] += area;
                    if 2.0 * area / sides[longest] > quality.chord() {
                        shape.wide[k] += 1;
                    }
                }
            }
        }
        if !forced {
            if angle < SMALL_ANGLE_DEGREES {
                shape.small_angles += 1;
            }
            shape.smallest_angle = shape.smallest_angle.min(angle);
        }
    }
    shape
}

/// The distance of the point `p` of a triangle from `surface`, with `uv` its place interpolated over the triangle: the
/// smaller of the distances from the point there and from a foot sought from there (wherever the surface is
/// evaluated, [`Surface::held_at_ends`]), and where those miss the chord the distance from the projection over
/// `region`, the box in (u, v) of the mesh.
fn deviation_at(surface: &Surface, p: Vec3, uv: Vec2, region: Box2, quality: MeshQuality) -> f64 {
    let at_uv = surface.eval(uv.x, uv.y).dist(p);
    let evaluated = surface.held_at_ends(Box2::unbounded());
    let quick = match surface.foot(p, uv, evaluated, quality.chord() / FOOT_DIVISOR) {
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

/// The meshes of the faces of `world` as a Wavefront OBJ file: per face a group named by the kind of its surface and
/// its ID, its points and its triangles.
fn obj_of(world: &World, tessellation: &Tessellation) -> String {
    let mut out = String::new();
    // The indices of an OBJ file count from 1 over all points of the file.
    let mut first = 1;
    for (f, _) in world.faces().iter() {
        let Some(mesh) = tessellation.face(f) else { continue };
        let kind = world.face(f).surface().variant_name();
        writeln!(out, "g {kind}_{f:?}").expect("a string takes every write");
        for p in &mesh.points {
            writeln!(out, "v {} {} {}", p.x, p.y, p.z).expect("a string takes every write");
        }
        for t in mesh.triangles.chunks(3) {
            let [a, b, c] = [t[0], t[1], t[2]].map(|i| i as usize + first);
            writeln!(out, "f {a} {b} {c}").expect("a string takes every write");
        }
        first += mesh.points.len();
    }
    out
}

/// What one part measures.
struct Measured {
    millis: f64,
    digest: u64,
    kinds: BTreeMap<&'static str, Sums>,
    shapes: BTreeMap<&'static str, Shape>,
    counters: Vec<u64>,
}

/// A digest of numbers in their order: the FNV-1a hash of their bytes.
struct Digest(u64);

impl Digest {
    /// Takes the eight bytes of `bits` into the digest.
    fn take(&mut self, bits: u64) {
        for byte in bits.to_le_bytes() {
            self.0 = (self.0 ^ u64::from(byte)).wrapping_mul(FNV_PRIME);
        }
    }

    /// Takes the components of `vectors` into the digest, bit by bit.
    fn take_vectors(&mut self, vectors: &[Vec3]) {
        for v in vectors {
            for x in [v.x, v.y, v.z] {
                self.take(x.to_bits());
            }
        }
    }

    /// Takes `indices` and their number into the digest.
    fn take_indices(&mut self, indices: &[u32]) {
        self.take(indices.len() as u64);
        for &i in indices {
            self.take(u64::from(i));
        }
    }
}

/// The digest of the meshes of the faces of `world` in `tessellation`, in the order of the faces: of every number a
/// mesh holds, bit by bit. Two tessellations with the same digest are the same meshes, but for a collision of the
/// hash.
fn digest_of(world: &World, tessellation: &Tessellation) -> u64 {
    let mut digest = Digest(FNV_OFFSET);
    for (f, _) in world.faces().iter() {
        let Some(mesh) = tessellation.face(f) else { continue };
        digest.take(mesh.points.len() as u64);
        digest.take_vectors(&mesh.points);
        digest.take_vectors(&mesh.normals);
        for uv in &mesh.uvs {
            digest.take(uv.x.to_bits());
            digest.take(uv.y.to_bits());
        }
        digest.take_indices(&mesh.triangles);
        digest.take_vectors(&mesh.side_normals);
        for edge in &mesh.edges {
            digest.take_indices(&edge.indices);
            digest.take_indices(&edge.samples);
            digest.take_vectors(&edge.tangents);
            digest.take_vectors(&edge.curvatures);
        }
        for vertex in &mesh.vertices {
            digest.take(u64::from(vertex.index));
        }
        digest.take(u64::from(mesh.complete));
        for &(point, first) in &mesh.copies {
            digest.take(u64::from(point));
            digest.take(u64::from(first));
        }
    }
    digest.0
}

/// The measurement of the tessellation of `world`: `runs` timed, one at `Spans` for the counters and the meshes.
fn measure(world: &World, quality: MeshQuality, runs: usize, check: bool, dump: Option<&Path>) -> Measured {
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
    if let Some(file) = dump {
        std::fs::write(file, obj_of(world, &tessellation)).expect("the file of the meshes is written");
    }
    let mut kinds: BTreeMap<&'static str, Sums> = BTreeMap::new();
    let mut shapes: BTreeMap<&'static str, Shape> = BTreeMap::new();
    for (f, _) in world.faces().iter() {
        let Some(mesh) = tessellation.face(f) else { continue };
        let surface = world.face(f).surface();
        shapes
            .entry(surface.variant_name())
            .or_default()
            .add(&shape_of(mesh, quality));
        let (worst, over, worst_angle) = if check {
            quality_of(surface, mesh, quality)
        } else {
            (0.0, 0, 0.0)
        };
        kinds.entry(surface.variant_name()).or_default().add(Sums {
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
        digest: digest_of(world, &tessellation),
        kinds,
        shapes,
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
                if let Ok(t) = (FeatureScriptTranslator {
                    fonts: &pm_font::NoFonts,
                })
                .translate_with_sketches(&program, sketches.as_ref(), sink(), &mut |_| {})
                    && t.result.is_ok()
                {
                    parts.push((id, t.part));
                }
            }
        }
        "parts" => {
            for file in args {
                let content = std::fs::read_to_string(&file).expect("a part file reads");
                let opened = read_part(&content, &pm_font::NoFonts).expect("a part reads");
                let mut part = Part::restore(
                    sink(),
                    opened.features,
                    opened.rollback,
                    opened.counters,
                    opened.variables,
                )
                .expect("the variables of the part apply");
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
    let dump = std::env::var_os("DUMP").map(PathBuf::from);
    if let Some(directory) = &dump {
        std::fs::create_dir_all(directory).expect("the directory of the meshes is made");
    }
    let parts = parts(&mode, args);
    let mut kinds: BTreeMap<&'static str, Sums> = BTreeMap::new();
    let mut shapes: BTreeMap<&'static str, Shape> = BTreeMap::new();
    let mut counters = vec![0; COUNTERS.len()];
    let mut millis = 0.0;
    let mut failed = 0;
    print!("part\tms\tfaces\tpoints\ttriangles\tdigest");
    for c in COUNTERS {
        print!("\t{c:?}");
    }
    println!();
    for (name, part) in &parts {
        // The file of a part is named after it, its path flattened.
        let file = dump
            .as_ref()
            .map(|directory| directory.join(format!("{}.obj", name.replace(['/', '\\'], "_"))));
        // A part whose tessellation fails is reported and left out of the sums; the rest is still measured.
        let measured = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            measure(part.current().world(), quality, runs, check, file.as_deref())
        }));
        let Ok(m) = measured else {
            println!("{name}\tFAILED");
            failed += 1;
            continue;
        };
        let mut sums = Sums::default();
        for s in m.kinds.values() {
            sums.add(*s);
        }
        print!(
            "{name}\t{:.1}\t{}\t{}\t{}\t{:016x}",
            m.millis, sums.faces, sums.points, sums.triangles, m.digest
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
        for (k, s) in &m.shapes {
            shapes.entry(k).or_default().add(s);
        }
    }
    println!("\n{} parts, {failed} failed, {millis:.1} ms", parts.len());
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
    let mut all = Shape::default();
    for s in shapes.values() {
        all.add(s);
    }
    println!("\nshape: stretch = the longest side over the height on it (2/√3 = 1.15 for an equilateral triangle)");
    print!("kind\ttriangles\tcollapsed");
    for q in STRETCH_QUANTILES {
        print!("\tstretch at {q}");
    }
    print!("\tlargest");
    for bound in STRETCH_BOUNDS {
        print!("\tover {bound}: free\tforced\tfree area %");
    }
    print!("\tangle below {SMALL_ANGLE_DEGREES}°\tsmallest angle°");
    for bound in STRETCH_BOUNDS {
        print!("\tover {bound}: free and wider than the chord");
    }
    println!();
    for (k, s) in shapes.iter().map(|(k, s)| (*k, s)).chain([("all", &all)]) {
        print!("{k}\t{}\t{}", s.stretches.len(), s.collapsed);
        for q in STRETCH_QUANTILES {
            print!("\t{:.2}", s.quantile(q));
        }
        print!("\t{:.1}", s.quantile(1.0));
        for i in 0..STRETCH_BOUNDS.len() {
            let share = if s.area > 0.0 {
                100.0 * s.free_area[i] / s.area
            } else {
                0.0
            };
            print!("\t{}\t{}\t{share:.1}", s.free[i], s.forced[i]);
        }
        print!("\t{}\t{:.2}", s.small_angles, s.smallest_angle);
        for wide in s.wide {
            print!("\t{wide}");
        }
        println!();
    }
}
