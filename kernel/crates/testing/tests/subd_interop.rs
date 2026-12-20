//! The part tests in which Bodies made from cages meet the other features of the kernel (`parts/subd/interop/`): the part
//! files are the ones the generator writes, and the numbers of the results, which the part tests keep as the kernel
//! measured them, are checked here against estimates the kernel does not make: a column integration of the fine mesh of the
//! cage (the volume and the area of what a tool cuts from it), closed forms of the tools, and what a feature promises
//! (the area of a disc cut out, the volume of a bore).
//!
//! The column integration casts the vertical line through the middle of each cell of a grid over the mesh of a body and
//! sums the lengths of the lines inside it: the volume of the mesh, or of its part inside a tool, to the first order of
//! the cell. The mesh is inscribed in the surface, so every estimate lies a little inside the true value.

use pm_analysis::prelude::*;
use pm_geometry::{CurveEval, PCurveEval, Surface};
use pm_numerics::{Vec3, atan2, sin, sqrt, tan};
use pm_oriented_geometry::prelude::*;
use pm_subd::SubdFaces;
use pm_testing::{
    PartTest, TestRunner, Timing, VOLUME_TOLERANCE, barrel_cage, in_parallel, interop_cases, interop_part_file,
    mesh_measures, mesh_triangles, pebble_cage, processors, repository_parts, saddle_cage, step_round_trip_report,
    step_round_trips, step_round_trips_agree,
};

mod interop_support;

use interop_support::{area, assert_near, last, regenerated, volume};

/// A triangle of a mesh.
type Triangle = [Vec3; 3];

/// A closed interval of z, as (low, high).
type Interval = (f64, f64);

/// The cells per direction of the grid of a column integration: with the tools of the cases, 8 mm across, the cell is
/// 0.02 mm, a fiftieth of the finest cells of the mesh.
const COLUMNS: usize = 400;

/// The shift of the grid of a column integration from the corner of its region, in cells: no line of the grid then
/// runs along an edge of the triangles of a mesh of the cages, whose vertices lie on the lattice of the cage and the
/// lines of its subdivision.
const GRID_SHIFT: f64 = 0.5 + 0.0123456789;

/// The distance along z within which two crossings of a line with a mesh are one: the line runs through an edge, in mm.
const SAME_PLACE: f64 = 1e-9;

/// The cells per direction of the buckets that find the triangles of a column.
const BUCKETS: usize = 64;

/// A mesh found by its places in the plane xy: the triangles in a grid of buckets over their extent.
struct Columns {
    triangles: Vec<Triangle>,
    lower: [f64; 2],
    bucket: [f64; 2],
    buckets: Vec<Vec<usize>>,
}

impl Columns {
    /// The columns of `triangles`.
    fn new(triangles: Vec<Triangle>) -> Columns {
        let xs = triangles.iter().flatten().map(|p| p.x);
        let ys = triangles.iter().flatten().map(|p| p.y);
        let (x0, x1) = xs.clone().fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(x), b.max(x)));
        let (y0, y1) = ys.fold((f64::MAX, f64::MIN), |(a, b), y| (a.min(y), b.max(y)));
        let bucket = [(x1 - x0) / BUCKETS as f64, (y1 - y0) / BUCKETS as f64];
        let mut buckets = vec![Vec::new(); BUCKETS * BUCKETS];
        let index = |value: f64, lower: f64, size: f64| (((value - lower) / size) as usize).min(BUCKETS - 1);
        for (k, triangle) in triangles.iter().enumerate() {
            let lows = [
                triangle.iter().map(|p| p.x).fold(f64::MAX, f64::min),
                triangle.iter().map(|p| p.y).fold(f64::MAX, f64::min),
            ];
            let highs = [
                triangle.iter().map(|p| p.x).fold(f64::MIN, f64::max),
                triangle.iter().map(|p| p.y).fold(f64::MIN, f64::max),
            ];
            for i in index(lows[0], x0, bucket[0])..=index(highs[0], x0, bucket[0]) {
                for j in index(lows[1], y0, bucket[1])..=index(highs[1], y0, bucket[1]) {
                    buckets[j * BUCKETS + i].push(k);
                }
            }
        }
        Columns {
            triangles,
            lower: [x0, y0],
            bucket,
            buckets,
        }
    }

    /// The places along z where the vertical line through (x, y) crosses the mesh, each with the ratio of the area of
    /// the triangle it crosses to that of its projection, sorted by z.
    fn crossings(&self, x: f64, y: f64) -> Vec<(f64, f64)> {
        let at = |value: f64, k: usize| (value - self.lower[k]) / self.bucket[k];
        let (i, j) = (at(x, 0), at(y, 1));
        if i < 0.0 || j < 0.0 || i >= BUCKETS as f64 || j >= BUCKETS as f64 {
            return Vec::new();
        }
        let mut found = Vec::new();
        for &k in &self.buckets[j as usize * BUCKETS + i as usize] {
            let [a, b, c] = self.triangles[k];
            let twice = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
            if twice == 0.0 {
                continue;
            }
            let wa = ((b.x - x) * (c.y - y) - (c.x - x) * (b.y - y)) / twice;
            let wb = ((c.x - x) * (a.y - y) - (a.x - x) * (c.y - y)) / twice;
            let wc = 1.0 - wa - wb;
            if wa >= 0.0 && wb >= 0.0 && wc >= 0.0 {
                let ratio = (b - a).cross(c - a).length() / twice.abs();
                found.push((wa * a.z + wb * b.z + wc * c.z, ratio));
            }
        }
        found.sort_by(|p, q| p.0.total_cmp(&q.0));
        // A line through an edge shared by two triangles meets both: one place.
        found.dedup_by(|p, q| (p.0 - q.0).abs() < SAME_PLACE);
        found
    }

    /// The intervals of z inside the closed mesh along the vertical line through (x, y).
    ///
    /// # Preconditions
    /// The line does not run along an edge of the mesh, so that it crosses it an even number of times.
    fn inside(&self, x: f64, y: f64) -> Vec<Interval> {
        let crossings = self.crossings(x, y);
        assert!(
            crossings.len().is_multiple_of(2),
            "a line crosses a closed mesh an even number of times"
        );
        crossings.chunks(2).map(|pair| (pair[0].0, pair[1].0)).collect()
    }
}

/// The total length of the part of `a` that lies in `b`: the length of the intersection of two sets of intervals, each
/// of disjoint intervals.
fn overlap(a: &[Interval], b: &[Interval]) -> f64 {
    a.iter()
        .flat_map(|p| b.iter().map(move |q| (p.1.min(q.1) - p.0.max(q.0)).max(0.0)))
        .sum()
}

/// The total length of a set of disjoint intervals.
fn length(a: &[Interval]) -> f64 {
    a.iter().map(|p| p.1 - p.0).sum()
}

/// The integral over the rectangle `region` = ([x0, x1], [y0, y1]) of `f(x, y)` by the midpoint rule on a grid of
/// [`COLUMNS`] cells per direction, shifted by [`GRID_SHIFT`].
fn integrate(region: ([f64; 2], [f64; 2]), f: impl Fn(f64, f64) -> f64) -> f64 {
    let (xs, ys) = region;
    let (hx, hy) = ((xs[1] - xs[0]) / COLUMNS as f64, (ys[1] - ys[0]) / COLUMNS as f64);
    let mut sum = 0.0;
    for i in 0..COLUMNS {
        for j in 0..COLUMNS {
            sum += f(
                xs[0] + (i as f64 + GRID_SHIFT) * hx,
                ys[0] + (j as f64 + GRID_SHIFT) * hy,
            );
        }
    }
    sum * hx * hy
}

/// The mesh of the one component of `cage` as columns.
fn columns_of(cage: &pm_subd::Cage) -> Columns {
    let mut components = mesh_triangles(cage, SubdFaces::Merged).expect("converts");
    assert_eq!(components.len(), 1, "one component");
    Columns::new(components.remove(0))
}

#[test]
fn every_case_has_its_part_test_and_the_files_are_what_the_generator_writes() {
    let tests = PartTest::discover(&repository_parts()).expect("the tests can be read");
    // The cases are independent: each is generated and compared on a thread of its own.
    in_parallel(&interop_cases(), processors(), |&name| {
        let file = repository_parts().join(format!("subd/{name}.part.json"));
        let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
        assert_eq!(content, interop_part_file(name).expect("a case"), "{name}");
        assert!(
            tests.iter().any(|test| test.name == format!("subd/{name}")),
            "{name} has a test"
        );
    });
}

/// A tool that cuts the pebble: where along z it reaches at (x, y), the rectangle of the plane xy that holds it, and
/// its volume.
struct Tool {
    case: &'static str,
    region: ([f64; 2], [f64; 2]),
    reach: Box<dyn Fn(f64, f64) -> Vec<Interval>>,
    volume: f64,
}

/// The three tools of the Boolean cases: the box of 8 × 6 × 4 mm about (4, 2, 0), the cylinder of radius 2.5 mm about
/// (−2.5, 1) and 12 mm long, the sphere of radius 3.5 mm about (5.5, 0, 1).
fn tools() -> Vec<Tool> {
    let sphere = |x: f64, y: f64| {
        let rest = 3.5f64 * 3.5 - (x - 5.5) * (x - 5.5) - y * y;
        if rest > 0.0 {
            vec![(1.0 - sqrt(rest), 1.0 + sqrt(rest))]
        } else {
            Vec::new()
        }
    };
    vec![
        Tool {
            case: "a-box",
            region: ([0.0, 8.0], [-1.0, 5.0]),
            reach: Box::new(|_, _| vec![(-2.0, 2.0)]),
            volume: 8.0 * 6.0 * 4.0,
        },
        Tool {
            case: "a-cylinder",
            region: ([-5.0, 0.0], [-1.5, 3.5]),
            reach: Box::new(|x, y| {
                if (x + 2.5) * (x + 2.5) + (y - 1.0) * (y - 1.0) < 2.5 * 2.5 {
                    vec![(-6.0, 6.0)]
                } else {
                    Vec::new()
                }
            }),
            volume: std::f64::consts::PI * 2.5 * 2.5 * 12.0,
        },
        Tool {
            case: "a-sphere",
            region: ([2.0, 9.0], [-3.5, 3.5]),
            reach: Box::new(sphere),
            volume: 4.0 / 3.0 * std::f64::consts::PI * 3.5 * 3.5 * 3.5,
        },
    ]
}

#[test]
fn the_booleans_of_the_pebble_have_the_volumes_of_inclusion_and_exclusion_of_its_mesh_and_the_tool() {
    let cage = pebble_cage();
    let mesh = columns_of(&cage);
    let pebble = mesh_measures(&cage, SubdFaces::Merged).expect("converts")[0]
        .volume
        .expect("closed");
    for tool in tools() {
        let common = integrate(tool.region, |x, y| overlap(&mesh.inside(x, y), &(tool.reach)(x, y)));
        // The pebble lies inside the box of the region only where it meets the tool: the integral is over the tool's.
        for (operation, expected) in [
            ("united-with", pebble + tool.volume - common),
            ("cut-by", pebble - common),
            ("intersected-with", common),
        ] {
            let case = format!("interop/boolean/pebble-{operation}-{}", tool.case);
            let part = regenerated(&case);
            assert_eq!(last(&part).bodies().len(), 1, "{case}");
            assert_near(&case, volume(&part, 0), expected, VOLUME_TOLERANCE);
        }
    }
}

#[test]
fn the_saddle_cuts_the_block_to_the_volume_above_its_mesh() {
    let cage = saddle_cage();
    let mesh = columns_of(&cage);
    // The block of 8 × 8 mm about the origin, 7 mm high about z = 0: what stays is above the sheet.
    let expected = integrate(([-4.0, 4.0], [-4.0, 4.0]), |x, y| {
        let height = mesh.crossings(x, y);
        assert_eq!(
            height.len(),
            1,
            "the sheet is a graph over the plane xy at ({x}, {y}): {height:?}"
        );
        3.5 - height[0].0
    });
    let part = regenerated("interop/boolean/block-cut-by-the-saddle");
    assert_near(
        "the block above the saddle",
        volume(&part, 0),
        expected,
        VOLUME_TOLERANCE,
    );
}

#[test]
fn the_bore_of_the_hole_has_the_volume_of_a_cylinder_and_a_drill_point_below_the_top_of_the_pebble() {
    let cage = pebble_cage();
    let mesh = columns_of(&cage);
    let before = mesh_measures(&cage, SubdFaces::Merged).expect("converts")[0]
        .volume
        .expect("closed");
    let (radius, depth) = (1.2, 5.0);
    // The bore starts where its axis meets the top and ends in the cone of the drill point of 118° beyond its depth.
    let tip = radius / tan(118.0f64.to_radians() / 2.0);
    let expected = std::f64::consts::PI * radius * radius * (depth + tip / 3.0);
    let part = regenerated("interop/hole/pebble-from-a-sketch-above");
    assert_near(
        "the volume the bore removes",
        before - volume(&part, 0),
        expected,
        VOLUME_TOLERANCE,
    );
    assert!(
        mesh.crossings(-2.5, 1.0).len() >= 2,
        "the axis meets the top and the bottom"
    );
}

#[test]
fn the_circle_of_the_split_line_cuts_a_disc_of_its_area_from_the_saddle() {
    let cage = saddle_cage();
    let sheet = mesh_measures(&cage, SubdFaces::Merged).expect("converts")[0].area;
    let part = regenerated("interop/split-line/saddle-split-by-a-circle");
    // The Surface Sketch is laid flat with the least strain: the circle of radius 0.5 mm of the flat is a disc of about
    // its area on the surface, which the Delete Face takes away.
    let disc = std::f64::consts::PI * 0.5 * 0.5;
    assert_near(
        "the sheet less the disc",
        area(&part, 0),
        sheet - disc,
        VOLUME_TOLERANCE,
    );
}

#[test]
fn the_sheet_trimmed_at_a_plane_and_at_a_cylinder_keeps_the_area_of_its_mesh_there() {
    let cage = saddle_cage();
    let mesh = columns_of(&cage);
    // The area of a graph over the plane xy is the integral of the ratio of the area of its triangles to that of their
    // projections.
    let over = |region, inside: &dyn Fn(f64, f64) -> bool| {
        integrate(region, |x, y| {
            if inside(x, y) {
                mesh.crossings(x, y).iter().map(|c| c.1).sum()
            } else {
                0.0
            }
        })
    };
    let at_plane = over(([0.7, 6.0], [-6.0, 6.0]), &|_, _| true);
    let plane = regenerated("interop/trim-surface/saddle-at-a-plane");
    assert_near(
        "the sheet at larger x than 0.7",
        area(&plane, 0),
        at_plane,
        VOLUME_TOLERANCE,
    );
    // The plane x = 0 along the line of the Edges of the cage: the same estimate over x ≥ 0.
    let at_edges = over(([0.0, 6.0], [-6.0, 6.0]), &|_, _| true);
    let along = regenerated("interop/trim-surface/saddle-along-its-edges");
    assert_near(
        "the sheet at larger x than 0",
        area(&along, 0),
        at_edges,
        VOLUME_TOLERANCE,
    );
    let in_cylinder = over(([-4.0, 4.0], [-4.0, 4.0]), &|x, y| x * x + y * y < 16.0);
    let cylinder = regenerated("interop/trim-surface/saddle-at-a-cylinder");
    assert_near(
        "the sheet inside the cylinder",
        area(&cylinder, 0),
        in_cylinder,
        VOLUME_TOLERANCE,
    );
}

#[test]
fn the_pebble_united_with_its_mirror_image_has_the_volume_of_the_union_of_two_meshes() {
    let cage = pebble_cage();
    let mesh = columns_of(&cage);
    // The image at the plane x = 5 (the offset of the plane from Right): x becomes 10 − x.
    let image = Columns::new(
        mesh_triangles(&cage, SubdFaces::Merged)
            .expect("converts")
            .remove(0)
            .into_iter()
            .map(|t| t.map(|p| Vec3::new(10.0 - p.x, p.y, p.z)))
            .collect(),
    );
    let union = integrate(([-7.5, 17.5], [-5.5, 5.5]), |x, y| {
        let (a, b) = (mesh.inside(x, y), image.inside(x, y));
        length(&a) + length(&b) - overlap(&a, &b)
    });
    let part = regenerated("interop/mirror/pebble-united-with-its-image");
    assert_eq!(last(&part).bodies().len(), 1, "the union is one body");
    assert_near("the union with the image", volume(&part, 0), union, VOLUME_TOLERANCE);
}

#[test]
fn the_barrel_knit_with_two_planar_surfaces_has_the_volume_its_mesh_and_two_discs_enclose() {
    let triangles = mesh_triangles(&barrel_cage(), SubdFaces::Merged)
        .expect("converts")
        .remove(0);
    // The signed volume of the tetrahedra the triangles span with the origin, and the flat ends: the bottom at z = 0
    // adds nothing, the top at z = 12 adds a third of its area times 12, its area that of the polygon of the points of
    // the mesh at z = 12, which are the points of the ring there, taken in the order around the axis.
    let tubes: f64 = triangles.iter().map(|[a, b, c]| a.dot(b.cross(*c))).sum::<f64>() / 6.0;
    let mut ring: Vec<Vec3> = triangles
        .iter()
        .flatten()
        .filter(|p| (p.z - 12.0).abs() < 1e-9)
        .copied()
        .collect();
    ring.sort_by(|p, q| atan2(p.y, p.x).total_cmp(&atan2(q.y, q.x)));
    ring.dedup_by(|p, q| p.dist(*q) < 1e-9);
    let cap = 0.5
        * (0..ring.len())
            .map(|i| {
                let (p, q) = (ring[i], ring[(i + 1) % ring.len()]);
                p.x * q.y - q.x * p.y
            })
            .sum::<f64>();
    let expected = tubes + 12.0 * cap / 3.0;
    let part = regenerated("interop/knit/barrel-closed-by-two-planar-surfaces");
    // The mesh polygon of the ring lies inside the ring of the Edge: the estimate is a little low.
    assert_near("the barrel closed", volume(&part, 0), expected, VOLUME_TOLERANCE);
}

#[test]
fn a_thickened_sheet_has_the_volume_of_its_area_times_its_thickness_to_the_first_order_of_its_curvature() {
    // The volume of the offset layer of thickness t is A t + H t² + K t³ / 3 (Steiner), where H and K are the mean
    // and the Gaussian curvature integrated over the sheet. The sheets are shallow, so the corrections are small: the
    // volume lies within a tenth of A t.
    let case = "interop/thicken/saddle-sheet";
    let sheet = mesh_measures(&saddle_cage(), SubdFaces::Merged).expect("converts")[0].area;
    let part = regenerated(case);
    let solid = last(&part).world().body(last(&part).bodies()[0]);
    assert!(solid.kind() == pm_topology::BodyKind::Solid, "{case}: a solid");
    assert!(
        last(&part).world().deep_check(None).is_empty(),
        "{case}: the full check holds"
    );
    assert_near(case, volume(&part, 0), sheet, 0.1);
}

/// The volume of the body number `body` of the state after the feature `at`.
fn volume_after(part: &pm_features::Part, at: usize, body: usize) -> f64 {
    let state = part.state_after(at).expect("computed");
    state
        .world()
        .body(state.bodies()[body])
        .mass_properties(pm_numerics::LINEAR_RESOLUTION)
        .expect("converges")
        .volume
}

/// The relative tolerance of a volume that is a sum or a difference of volumes the kernel measured on the same bodies.
const SUM_TOLERANCE: f64 = 1e-6;

#[test]
fn a_cylinder_whose_cap_lies_in_the_flat_bottom_adds_or_takes_its_volume() {
    // The pebble is the first body, the cylinder the second, the Boolean the fourth feature (the sketch and the
    // extrusion come between): the boss under the bottom adds its volume, the bore from the bottom takes it. The cap
    // lies in one of the four Faces of the flat middle of the bottom, or across all four: about the Vertex where they
    // meet, each Face holding a quarter of its circle, or beside it, where the start of the circle lies in a Face and
    // that Face holds its arc in two sections, one on each side of the start.
    for (case, sign) in [
        ("interop/boolean/pebble-united-with-a-cylinder-on-its-bottom", 1.0),
        ("interop/boolean/pebble-cut-by-a-cylinder-from-its-bottom", -1.0),
        (
            "interop/boolean/pebble-united-with-a-cylinder-across-its-flat-bottom",
            1.0,
        ),
        ("interop/boolean/pebble-cut-by-a-cylinder-across-its-flat-bottom", -1.0),
        (
            "interop/boolean/pebble-united-with-a-cylinder-across-its-flat-bottom-beside-its-middle",
            1.0,
        ),
        (
            "interop/boolean/pebble-cut-by-a-cylinder-across-its-flat-bottom-beside-its-middle",
            -1.0,
        ),
    ] {
        let part = regenerated(case);
        let (pebble, cylinder) = (volume_after(&part, 0, 0), volume_after(&part, 2, 1));
        assert_near(case, volume(&part, 0), pebble + sign * cylinder, SUM_TOLERANCE);
        assert_eq!(last(&part).bodies().len(), 1, "{case}: one body");
    }
}

#[test]
fn the_solids_of_the_interoperation_parts_come_back_from_step() {
    // Every solid the parts of the rows Boolean, Knit, Extrude, Fillet, Chamfer, Hole, Mirror, Pattern, Transform and
    // Sketch make: written, read back by the reader of the kernel and compared in counts, volume, area and centre of
    // mass.
    let runner = TestRunner::new(repository_parts(), Timing::Reported).with_jobs(processors());
    let filters: Vec<String> = [
        "boolean",
        "knit",
        "extrude",
        "fillet",
        "chamfer",
        "hole",
        "mirror",
        "pattern",
        "transform",
        "sketch",
    ]
    .iter()
    .map(|row| format!("subd/interop/{row}"))
    .collect();
    let results = step_round_trips(&runner, &filters, None).expect("the tests exist");
    let report = step_round_trip_report(&results);
    assert!(step_round_trips_agree(&results), "{report}");
}

/// The radius of the fillet and the width of the chamfer along the crease of the cases, in mm.
const CREASE_BLEND: f64 = 0.4;

/// The intervals of the composite Simpson rule along an Edge of the crease: its turning changes slowly, over a few mm.
const SIMPSON_INTERVALS: usize = 64;

/// The relative tolerance of what a feature on the crease removes against the area of its cross section times the length
/// of the loop: the estimate takes the Faces beside the crease as planes across it, the measured volume bends the
/// cross section with them, by the relative order of their curvature times the radius, a few thousandths here.
const CROSS_SECTION_TOLERANCE: f64 = 1e-2;

/// The integral over the sharp Edges of the Body number `body` of the state after the feature `at` of `f(φ)`, with φ the
/// turning of the Faces at the place on the Edge: the angle between their normals out of the material, 0 where they
/// continue each other. Composite Simpson rule per Edge in its parameter.
fn along_the_sharp_edges(part: &pm_features::Part, at: usize, body: usize, f: impl Fn(f64) -> f64) -> f64 {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let mut total = 0.0;
    for edge in world.body(state.bodies()[body]).edges().filter(|e| !e.is_smooth()) {
        let (t0, t1) = (edge.t0(), edge.t1());
        let h = (t1 - t0) / SIMPSON_INTERVALS as f64;
        let mut sum = 0.0;
        for k in 0..=SIMPSON_INTERVALS {
            let t = t0 + h * k as f64;
            let weight = if k == 0 || k == SIMPSON_INTERVALS {
                1.0
            } else if k % 2 == 1 {
                4.0
            } else {
                2.0
            };
            let normals: Vec<Vec3> = edge
                .lanes()
                .map(|lane| lane.face().normal(lane.pcurve().eval(t)))
                .collect();
            assert_eq!(normals.len(), 2, "an Edge of a solid has two Faces");
            sum += weight * f(normals[0].angle(normals[1])) * edge.curve().derivative(t).length();
        }
        total += sum * h / 3.0;
    }
    total
}

#[test]
fn the_round_and_the_chamfer_of_the_crease_remove_the_cross_section_along_the_loop() {
    // Where the Faces of a convex edge turn by φ, a round of radius r removes r² (tan(φ/2) − φ/2) of cross section
    // per length, and the chamfer of the same ball, whose contact curves lie r tan(φ/2) from the Edge on each Face,
    // the triangle of the two legs and the angle π − φ between them, ½ r² tan²(φ/2) sin φ.
    let r = CREASE_BLEND;
    for (case, section) in [
        (
            "interop/fillet/crease-of-the-pebble",
            Box::new(move |phi: f64| r * r * (tan(phi / 2.0) - phi / 2.0)) as Box<dyn Fn(f64) -> f64>,
        ),
        (
            "interop/chamfer/crease-of-the-pebble",
            Box::new(move |phi: f64| 0.5 * r * r * tan(phi / 2.0) * tan(phi / 2.0) * sin(phi)),
        ),
    ] {
        let part = regenerated(case);
        let removed = volume_after(&part, 0, 0) - volume_after(&part, 1, 0);
        let estimate = along_the_sharp_edges(&part, 0, 0, section);
        assert!(removed > 0.0, "{case}: a convex crease loses material");
        assert_near(case, removed, estimate, CROSS_SECTION_TOLERANCE);
    }
}

/// The thickness of the walls of the hollow pebble of the case, in mm.
const WALL: f64 = 0.8;

/// The height of the plane that cuts the pebble before it is hollowed open at the cut, in mm.
const CUT_HEIGHT: f64 = 1.5;

/// The deviation of the mesh of a Face of the Body from its surface that the meshes of the checks ask for, in mm.
const MESH_CHORD: f64 = 0.005;

/// The largest angle between the normals of neighbouring points of those meshes, in rad.
const MESH_ANGLE: f64 = 0.1;

/// The relative tolerance of the volume of a Body against the column integration of its own mesh: the mesh is inscribed
/// in the surface, so the integration lies below the volume by about the chord of the mesh times its area.
const MESH_VOLUME_TOLERANCE: f64 = 3e-3;

/// How far a point of a wall may lie from the distance it should have from the surface of the pebble, in mm: the mesh of
/// the pebble is inscribed in its limit surface, a few thousandths of a mm below it on its curved Faces.
const OFFSET_TOLERANCE: f64 = 1e-2;

/// The distance within which the triangles of the mesh of the pebble are searched for a point of a wall, in mm: more
/// than the wall and the tolerance, with the margin of a bucket.
const SEARCH_REACH: f64 = 1.0;

/// The distance of `p` from the triangle `[a, b, c]`: that of its nearest point, by the regions of the plane of the
/// triangle (the corners, the sides and the inside).
fn distance_to_triangle(p: Vec3, [a, b, c]: Triangle) -> f64 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.length();
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return bp.length();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return (p - (a + ab * (d1 / (d1 - d3)))).length();
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return cp.length();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return (p - (a + ac * (d2 / (d2 - d6)))).length();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (p - (b + (c - b) * w)).length();
    }
    let scale = 1.0 / (va + vb + vc);
    (p - (a + ab * (vb * scale) + ac * (vc * scale))).length()
}

impl Columns {
    /// The distance of `p` from the mesh, among the triangles whose places in the plane xy lie within
    /// [`SEARCH_REACH`] of it; infinite where there are none.
    fn distance_from(&self, p: Vec3) -> f64 {
        let at = |value: f64, k: usize| (value - self.lower[k]) / self.bucket[k];
        let bucket = |value: f64, k: usize| (at(value, k).max(0.0) as usize).min(BUCKETS - 1);
        let mut nearest = f64::INFINITY;
        for i in bucket(p.x - SEARCH_REACH, 0)..=bucket(p.x + SEARCH_REACH, 0) {
            for j in bucket(p.y - SEARCH_REACH, 1)..=bucket(p.y + SEARCH_REACH, 1) {
                for &k in &self.buckets[j * BUCKETS + i] {
                    nearest = nearest.min(distance_to_triangle(p, self.triangles[k]));
                }
            }
        }
        nearest
    }
}

#[test]
fn the_hollow_pebble_is_closed_and_its_walls_lie_on_the_pebble_and_a_wall_thickness_inside_it() {
    let part = regenerated("interop/hollow/pebble-open-at-a-cut");
    let state = last(&part);
    let world = state.world();
    let quality = pm_analysis::MeshQuality::new(MESH_CHORD, MESH_ANGLE);
    let (mut triangles, mut points) = (Vec::new(), Vec::new());
    let faces: Vec<_> = world.body(state.bodies()[0]).faces().map(|f| f.id()).collect();
    for mesh in world.meshes(&faces, quality) {
        assert!(mesh.complete, "the mesh of every Face meets its quality");
        // The Face at the cut is a plane between the walls; every other Face is a wall.
        let at_the_cut = matches!(world.face(mesh.face).surface(), Surface::Plane(_));
        points.extend(mesh.points.iter().map(|&p| (p, at_the_cut)));
        triangles.extend(
            mesh.triangles
                .chunks(3)
                .map(|t| [t[0], t[1], t[2]].map(|k| mesh.points[k as usize])),
        );
    }
    // The volume of the Body against the column integration of the mesh of its own Faces, outer and inner.
    let own = Columns::new(triangles);
    let region = ([-7.5, 7.5], [-5.5, 5.5]);
    assert_near(
        "the volume of the hollow pebble",
        integrate(region, |x, y| length(&own.inside(x, y))),
        volume(&part, 0),
        MESH_VOLUME_TOLERANCE,
    );
    // The body is open at the cut and does not reach above it.
    let top = points.iter().map(|(p, _)| p.z).fold(f64::NEG_INFINITY, f64::max);
    assert!(
        (top - CUT_HEIGHT).abs() < OFFSET_TOLERANCE,
        "the highest point of the walls: {top}"
    );
    // Every point of a wall lies on the surface of the pebble (the outer walls) or a wall thickness inside it (the
    // inner walls), by the mesh of the cage the generator and the kernel do not share; a point of the Face at the cut
    // lies between the two.
    let pebble = columns_of(&pebble_cage());
    let (mut outer, mut inner) = (0, 0);
    for (p, at_the_cut) in points {
        let distance = pebble.distance_from(p);
        if distance < OFFSET_TOLERANCE {
            outer += 1;
        } else if (distance - WALL).abs() < OFFSET_TOLERANCE {
            inner += 1;
        } else if at_the_cut {
            assert!(
                distance < WALL + OFFSET_TOLERANCE,
                "the point {p:?} of the cut lies {distance} from the pebble, beyond the walls"
            );
        } else {
            panic!("the point {p:?} of a wall lies {distance} from the pebble, not 0 and not {WALL}");
        }
    }
    assert!(
        outer > 0 && inner > 0,
        "walls on both: {outer} outer and {inner} inner points"
    );
}

/// The length of the extension of the saddle at its rim, in mm, along the surface.
const EXTENSION: f64 = 1.0;

/// The half width of the saddle sheet in x and y, in mm.
const SADDLE_HALF: f64 = 6.0;

/// The height of the saddle at its corners, in mm.
const SADDLE_RISE: f64 = 2.2;

/// The relative tolerance of the area of the extension against its strip along the rim and the squares at the corners,
/// which take the extension as a band of the width of its length across a straight rim: the surface bends away across
/// the band, which the estimate leaves out, a hundredth of the band.
const EXTENSION_TOLERANCE: f64 = 3e-2;

#[test]
fn the_extension_of_the_saddle_adds_a_band_of_its_length_along_the_rim_and_a_square_at_each_corner() {
    // The sheet is a saddle z = c · x · y, c = SADDLE_RISE / SADDLE_HALF²: its rim is four straight lines, each
    // sloping by SADDLE_RISE / SADDLE_HALF along its length, and the band along it has the width of the extension
    // across it. The corner is a square of that length in the directions of the sheet, of the area of the parallelogram
    // of its tangents there.
    let part = regenerated("interop/extend-surface/saddle-rim");
    let (before, after) = (
        {
            let state = part.state_after(0).expect("computed");
            state
                .world()
                .body(state.bodies()[0])
                .area(pm_numerics::LINEAR_RESOLUTION)
                .expect("converges")
        },
        area(&part, 0),
    );
    let slope = SADDLE_RISE / SADDLE_HALF;
    let side = 2.0 * SADDLE_HALF * sqrt(1.0 + slope * slope);
    // The tangents at a corner (1, 0, slope) and (0, 1, slope): their cross product has the length √(1 + 2 slope²).
    let corner = sqrt(1.0 + 2.0 * slope * slope) / (1.0 + slope * slope);
    let estimate = 4.0 * side * EXTENSION + 4.0 * corner * EXTENSION * EXTENSION;
    assert_near(
        "the area the extension adds",
        after - before,
        estimate,
        EXTENSION_TOLERANCE,
    );
}
