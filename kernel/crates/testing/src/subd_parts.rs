//! Parts with a Subd feature for the part tests of the bodies of a cage: the cages of the tests by name, the part file
//! of a cage, and the volume, the area and the centroid of the surface of a cage measured on a fine mesh of its complex,
//! an independent measure against which the expectations of a part test are written.
//!
//! | Name | The cage |
//! |---|---|
//! | `box-1x1x1`, `box-3x3x3`, `box-3x3x3-per-cage-face` | a box of 10 mm of one and of three faces per direction |
//! | `plane-4x4` | an open rectangle of 4 × 4 faces |
//! | `tube` | a tube of 8 faces around and 3 along, open at both ends |
//! | `torus` | a torus of 8 faces around and 6 along its tube |
//! | `sphere-with-poles-of-8-triangles` | two poles of 8 triangles each and three rings of 8 vertices between them |
//! | `prism-with-triangles` | a triangular prism: two triangles and three quads |
//! | `dome-with-a-pentagon` | a pentagon raised over a ring of five quads, open at its rim |
//! | `crease-across-a-grid` | a grid of 6 × 4 faces with a crease along one row of its edges |
//! | `crease-around-a-rectangle` | a grid of 6 × 6 faces with a crease around a rectangle of 2 × 2 faces |
//! | `crease-ending-in-a-grid` | a grid of 6 × 6 faces with a crease from its boundary into its inside |
//! | `semi-sharp-loop` | a grid of 6 × 4 faces with the edges of one row of sharpness 2 |
//! | `boundary-vertex-with-three-faces` | three quads around a vertex of the boundary |
//! | `corner-on-a-boundary-vertex` | a grid of 4 × 2 faces with a corner tag on a vertex of its boundary with two faces |
//! | `corner-on-a-box-vertex` | a box of 3 × 3 × 3 faces with a corner tag on one of its vertices of three faces |
//! | `corner-inside-a-grid` | a grid of 4 × 4 faces with a corner tag on the vertex in the middle |
//! | `two-components` | a box and a rectangle apart |
//! | `twisted-torus` | a torus whose rings of 8 faces close, and after 6 of them the walk is one face aside: cut along a line into one tube |
//! | `torus-with-shifts-in-both-directions` | a torus of 63 faces whose closing loops both run as helices |
//! | `helical-ribbon` | a strip of 10 × 10 faces whose seam joins a row to the row two above it: open, no closure |
//! | `large-cage-of-25-boxes` | the large cage of the cost budgets: 25 boxes of 8 × 8 × 8 faces in a grid of 5 × 5, apart |
//! | `pillow`, `crossed-vertices` | cages the conversion refuses: two quads on the same vertices, a flat grid with a vertex pulled across its neighbours |

use std::sync::Arc;

use pm_features::{Feature, Part, SubdFeature};
use pm_geometry::Frame;
use pm_naming::Token;
use pm_numerics::{Vec3, cos, sin};
use pm_subd::{
    Anchor, BoxParameters, Cage, CageBuilder, CageOp, CageVertexId, NoGeometry, Placement, PlaneParameters,
    SUBD_DENSITY_MAX, Sharpness, SubdError, SubdFaces,
};

use crate::runner::BugFiles;

/// The edge of the boxes and the planes of the cages, in mm: large against the linear resolution, so that a sliver of
/// the surface is no sliver of the measure.
const SIZE: f64 = 10.0;

/// The faces around a tube, a torus and a sphere.
const AROUND: usize = 8;

/// The faces along a tube.
const TUBE_ALONG: usize = 3;

/// The faces along the tube of a torus.
const TORUS_ALONG: usize = 6;

/// The radius of the cage of a tube and of a sphere, in mm.
const RADIUS: f64 = 5.0;

/// The length of a tube, in mm.
const TUBE_LENGTH: f64 = 12.0;

/// The radius of the circle of the centres of the tube of a torus, in mm.
const TORUS_MAJOR: f64 = 8.0;

/// The radius of the tube of a torus, in mm.
const TORUS_MINOR: f64 = 3.0;

/// The rings of a sphere between its poles.
const SPHERE_RINGS: usize = 3;

/// The pitch of the heights of a grid with a bump: the amplitude of the waves of [`bump`], in mm.
const BUMP_AMPLITUDE: f64 = 1.2;

/// The wave number of [`bump`] along x per grid unit and along y, in rad: not commensurate with the grid, so that no
/// two rows of the grid have the same heights.
const BUMP_WAVES: [f64; 2] = [0.9, 0.7];

/// The sharpness of the semi-sharp loop, in steps of refinement.
const SEMI_SHARPNESS: f32 = 2.0;

/// The names of the cages of the part tests that build, in the order of the module comment.
pub const SUBD_CASES: [&str; 21] = [
    "box-1x1x1",
    "box-3x3x3",
    "box-3x3x3-per-cage-face",
    "plane-4x4",
    "tube",
    "torus",
    "sphere-with-poles-of-8-triangles",
    "prism-with-triangles",
    "dome-with-a-pentagon",
    "crease-across-a-grid",
    "crease-around-a-rectangle",
    "crease-ending-in-a-grid",
    "semi-sharp-loop",
    "boundary-vertex-with-three-faces",
    "corner-on-a-boundary-vertex",
    "corner-on-a-box-vertex",
    "corner-inside-a-grid",
    "twisted-torus",
    "torus-with-shifts-in-both-directions",
    "helical-ribbon",
    "two-components",
];

/// The names of the cages of the performance tests (`parts/perf/`), which are cases of [`subd_case`] like the others.
pub const SUBD_PERF_CASES: [&str; 1] = ["large-cage-of-25-boxes"];

/// The names of the cages the conversion refuses, with the code of the error the feature fails with.
pub const SUBD_REFUSED: [(&str, &str); 2] = [("pillow", "Subd.FanUnsupported"), ("crossed-vertices", "Subd.Fold")];

/// The cage of the part test `name` and the option of its feature; none for a name that is no case.
///
/// # Examples
/// ```
/// use pm_testing::subd_case;
///
/// let (cage, _) = subd_case("box-1x1x1").expect("a case");
/// // Eight vertices, twelve edges and six faces.
/// assert_eq!((cage.vertex_count(), cage.edge_count(), cage.face_count()), (8, 12, 6));
/// assert!(subd_case("no such case").is_none());
/// ```
pub fn subd_case(name: &str) -> Option<(Cage, SubdFaces)> {
    let merged = |cage: Cage| Some((cage, SubdFaces::Merged));
    match name {
        "box-1x1x1" => merged(box_cage([1, 1, 1])),
        "box-3x3x3" => merged(box_cage([3, 3, 3])),
        "box-3x3x3-per-cage-face" => Some((box_cage([3, 3, 3]), SubdFaces::PerCageFace)),
        "plane-4x4" => merged(plane_cage([4, 4])),
        "tube" => merged(tube_cage(AROUND, TUBE_ALONG)),
        "torus" => merged(torus_cage(AROUND, TORUS_ALONG)),
        "sphere-with-poles-of-8-triangles" => merged(sphere_cage(AROUND, SPHERE_RINGS)),
        "prism-with-triangles" => merged(prism_cage()),
        "dome-with-a-pentagon" => merged(dome_cage()),
        "crease-across-a-grid" => {
            let cage = grid_cage(6, 4);
            merged(tag(&cage, 6, &row(6, 2), Sharpness::Crease))
        }
        "crease-around-a-rectangle" => {
            let cage = grid_cage(6, 6);
            merged(tag(&cage, 6, &rectangle((2, 2), (4, 4)), Sharpness::Crease))
        }
        "crease-ending-in-a-grid" => {
            let cage = grid_cage(6, 6);
            merged(tag(&cage, 6, &row(3, 3), Sharpness::Crease))
        }
        "semi-sharp-loop" => {
            let cage = grid_cage(6, 4);
            merged(tag(&cage, 6, &row(6, 2), Sharpness::Semi(SEMI_SHARPNESS)))
        }
        "boundary-vertex-with-three-faces" => merged(fan_cage()),
        "corner-on-a-boundary-vertex" => {
            let cage = grid_cage(4, 2);
            let mut builder = CageBuilder::new(&cage);
            builder.set_corner(grid_vertex(&cage, 4, 2, 0), true);
            merged(builder.finish().cage)
        }
        "corner-on-a-box-vertex" => {
            let cage = box_cage([3, 3, 3]);
            let vertex = cage.vertex_by_number(1).expect("a box has a first vertex");
            let mut builder = CageBuilder::new(&cage);
            builder.set_corner(vertex, true);
            merged(builder.finish().cage)
        }
        "corner-inside-a-grid" => {
            let cage = grid_cage(4, 4);
            let mut builder = CageBuilder::new(&cage);
            builder.set_corner(grid_vertex(&cage, 4, 2, 2), true);
            merged(builder.finish().cage)
        }
        "twisted-torus" => merged(lattice_torus_cage(SHIFT_IN_ONE_DIRECTION.0, SHIFT_IN_ONE_DIRECTION.1)),
        "torus-with-shifts-in-both-directions" => merged(lattice_torus_cage(
            SHIFTS_IN_BOTH_DIRECTIONS.0,
            SHIFTS_IN_BOTH_DIRECTIONS.1,
        )),
        "helical-ribbon" => merged(ribbon_cage()),
        "two-components" => merged(two_components_cage()),
        "large-cage-of-25-boxes" => merged(large_cage()),
        "pillow" => merged(pillow_cage()),
        "crossed-vertices" => merged(crossed_cage()),
        _ => None,
    }
}

/// The part with one Subd feature that holds `cage` with the option `faces`, regenerated nowhere: the file of what the
/// feature holds.
///
/// # Examples
/// ```
/// use pm_subd::SubdFaces;
/// use pm_testing::{subd_case, subd_part_file};
///
/// let (cage, faces) = subd_case("plane-4x4").expect("a case");
/// let file = subd_part_file(&cage, faces);
/// assert!(file.contains("\"subd\""));
/// ```
pub fn subd_part_file(cage: &Cage, faces: SubdFaces) -> String {
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("purrametric-subd-bugs"),
        "subd".to_string(),
    ));
    let mut part = Part::new(sink);
    let name = part.new_feature_name(Token::Subd);
    part.insert(Feature::Subd(SubdFeature::new(name, Arc::new(cage.clone()), faces)));
    pm_api::file::write_part(&part)
}

/// What the surface of a component of a cage measures on a fine mesh.
///
/// Invariant: `volume` and `centroid` are present exactly for a closed component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshMeasure {
    /// The area of the mesh, in mm².
    pub area: f64,
    /// The volume the mesh encloses, in mm³; none for a component with a boundary.
    pub volume: Option<f64>,
    /// The centre of mass of the volume, in mm; none with the volume.
    pub centroid: Option<Vec3>,
}

/// The area, and for a closed component the volume and the centre of mass, of the surface of every component of
/// `cage`, measured on the mesh of its complex at [`SUBD_DENSITY_MAX`]: the triangles of every face, their areas
/// summed, the volume from the signed tetrahedra the triangles span with the origin. The mesh is inscribed in the
/// surface, so a measure is a little below the exact one, by a share that falls with the square of the density.
///
/// # Parameters
/// - `cage`: the cage.
/// - `faces`: the option of the feature.
///
/// # Returns
/// One measure per component, in the order of the components of the complex.
///
/// # Errors
/// The error of the conversion.
///
/// # Cost
/// The conversion and a mesh of 2 · SUBD_DENSITY_MAX² triangles per cell of level 1.
///
/// # Examples
/// ```
/// use pm_subd::SubdFaces;
/// use pm_testing::{mesh_measures, subd_case};
///
/// let (cage, faces) = subd_case("box-1x1x1").expect("a case");
/// let measure = mesh_measures(&cage, faces).expect("converts")[0];
/// // The limit surface of a cube of 10 mm lies inside it.
/// assert!(measure.volume.expect("closed") < 1000.0);
/// ```
pub fn mesh_measures(cage: &Cage, faces: SubdFaces) -> Result<Vec<MeshMeasure>, SubdError> {
    let layout = cage.layout(faces)?;
    let complex = layout.surface(&cage.positions())?;
    let components = mesh_triangles(cage, faces)?;
    Ok(complex
        .components()
        .iter()
        .zip(components)
        .map(|(component, triangles)| {
            let (mut area, mut six_volume, mut moment) = (0.0, 0.0, Vec3::ZERO);
            for [a, b, c] in triangles {
                area += 0.5 * (b - a).cross(c - a).length();
                let tetrahedron = a.dot(b.cross(c));
                six_volume += tetrahedron;
                moment = moment + (a + b + c) * tetrahedron;
            }
            // The mesh of a face runs counter-clockwise seen from the side of the faces of the cage; a cage turned
            // inside out then has a negative volume, which the faces of its body reverse: the volume is the magnitude.
            let reversed = complex.faces()[component.faces.start].reversed;
            let volume = if reversed { -six_volume } else { six_volume } / SIX;
            // The tetrahedron of a triangle with the origin has its centre of mass at a quarter of the sum of the
            // three corners; weighted by the signed volume, whose factor 6 cancels against the weights.
            let centroid = moment * (1.0 / (CENTRE_DIVISOR * six_volume));
            MeshMeasure {
                area,
                volume: component.closed.then_some(volume),
                centroid: component.closed.then_some(centroid),
            }
        })
        .collect())
}

/// The triangles of the mesh of every component of `cage` at [`SUBD_DENSITY_MAX`], each as the positions of its three
/// corners, counter-clockwise seen from the side the faces of the cage face: the mesh [`mesh_measures`] measures.
///
/// # Parameters
/// - `cage`: the cage.
/// - `faces`: the option of the feature.
///
/// # Returns
/// One list of triangles per component, in the order of the components of the complex.
///
/// # Errors
/// The error of the conversion.
///
/// # Cost
/// The conversion and a mesh of 2 · SUBD_DENSITY_MAX² triangles per cell of level 1.
///
/// # Examples
/// ```
/// use pm_testing::{mesh_triangles, subd_case};
///
/// let (cage, faces) = subd_case("box-1x1x1").expect("a case");
/// let components = mesh_triangles(&cage, faces).expect("converts");
/// // One component: the box.
/// assert_eq!(components.len(), 1);
/// assert!(!components[0].is_empty());
/// ```
pub fn mesh_triangles(cage: &Cage, faces: SubdFaces) -> Result<Vec<Vec<[Vec3; 3]>>, SubdError> {
    let layout = cage.layout(faces)?;
    let complex = layout.surface(&cage.positions())?;
    let mesh = layout.mesh(&complex, SUBD_DENSITY_MAX);
    Ok(complex
        .components()
        .iter()
        .map(|component| {
            mesh.faces[component.faces.clone()]
                .iter()
                .flat_map(|face| {
                    face.triangles
                        .iter()
                        .map(|triangle| triangle.map(|k| face.positions[k as usize]))
                })
                .collect()
        })
        .collect())
}

/// Six times the volume of a tetrahedron is the triple product of its edges from one corner.
const SIX: f64 = 6.0;

/// The centre of mass of a tetrahedron with a corner at the origin is the sum of the other three corners divided by 4.
const CENTRE_DIVISOR: f64 = 4.0;

/// A box of [`SIZE`] mm with `faces` faces per direction, standing on its corner at the origin.
fn box_cage(faces: [u32; 3]) -> Cage {
    let op = CageOp::Box(BoxParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Corner,
        },
        length: SIZE,
        width: SIZE,
        height: SIZE,
        faces,
    });
    Cage::new().apply(&op, &NoGeometry).expect("a box has a cage").cage
}

/// A rectangle of [`SIZE`] mm with `faces` faces per direction, in the plane z = 0.
fn plane_cage(faces: [u32; 2]) -> Cage {
    let op = CageOp::Plane(PlaneParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Corner,
        },
        length: SIZE,
        width: SIZE,
        faces,
    });
    Cage::new().apply(&op, &NoGeometry).expect("a plane has a cage").cage
}

/// The point at the angle `fraction` of a full turn on the circle of radius `radius` about the z axis at height `z`.
fn on_circle(radius: f64, fraction: f64, z: f64) -> Vec3 {
    let angle = std::f64::consts::TAU * fraction;
    Vec3::new(radius * cos(angle), radius * sin(angle), z)
}

/// A tube of `around` × `along` quads about the z axis, open at both ends, its faces facing outward.
fn tube_cage(around: usize, along: usize) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for j in 0..=along {
        for i in 0..around {
            ids.push(builder.add_vertex(on_circle(
                RADIUS,
                i as f64 / around as f64,
                TUBE_LENGTH * j as f64 / along as f64,
            )));
        }
    }
    for j in 0..along {
        for i in 0..around {
            let at = |a: usize, b: usize| ids[b * around + a % around];
            builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    builder.finish().cage
}

/// A torus of `around` × `along` quads, its faces facing outward.
fn torus_cage(around: usize, along: usize) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for j in 0..along {
        let tube = std::f64::consts::TAU * j as f64 / along as f64;
        for i in 0..around {
            let radius = TORUS_MAJOR + TORUS_MINOR * cos(tube);
            ids.push(builder.add_vertex(on_circle(radius, i as f64 / around as f64, TORUS_MINOR * sin(tube))));
        }
    }
    for j in 0..along {
        for i in 0..around {
            let at = |a: usize, b: usize| ids[(b % along) * around + a % around];
            builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    builder.finish().cage
}

/// The closing loops of the torus with a shift in one direction: the ring of 8 faces around closes, and after 6 rings
/// along the tube the walk is one face along the ring from where it started.
const SHIFT_IN_ONE_DIRECTION: ((i64, i64), (i64, i64)) = ((8, 0), (1, 6));

/// The closing loops of the torus with a shift in both directions: no line of the grid closes after the 8 faces its loops
/// have, each loop comes back one face aside.
const SHIFTS_IN_BOTH_DIRECTIONS: ((i64, i64), (i64, i64)) = ((8, 1), (1, 8));

/// A torus of quads whose vertices are the places (i, j) of the grid divided by the lattice of the closing loops
/// `first` = (a, b) and `second` = (c, d), with n = a d − b c > 0 faces: walking `first` or `second` faces along the grid
/// comes back to the start. The vertex (i, j) lies at the angle 2π (i d − j c) / n about the axis and 2π (j a − i b) / n
/// about the tube. Where a loop has both components the grid closes with a shift. Its faces face outward.
fn lattice_torus_cage(first: (i64, i64), second: (i64, i64)) -> Cage {
    let ((a, b), (c, d)) = (first, second);
    let n = a * d - b * c;
    let places = |i: i64, j: i64| ((i * d - j * c).rem_euclid(n), (j * a - i * b).rem_euclid(n));
    let mut builder = CageBuilder::new(&Cage::new());
    let mut vertices = std::collections::BTreeMap::new();
    let mut at = |i: i64, j: i64| {
        let key = places(i, j);
        *vertices.entry(key).or_insert_with(|| {
            let (turn, tube) = (key.0 as f64 / n as f64, std::f64::consts::TAU * key.1 as f64 / n as f64);
            builder.add_vertex(on_circle(
                TORUS_MAJOR + TORUS_MINOR * cos(tube),
                turn,
                TORUS_MINOR * sin(tube),
            ))
        })
    };
    let mut seen = std::collections::BTreeSet::new();
    let mut faces = Vec::new();
    'cells: for i in 0..n {
        for j in 0..n {
            if seen.insert(places(i, j)) {
                faces.push([at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
            if seen.len() == n as usize {
                break 'cells;
            }
        }
    }
    for face in faces {
        builder.add_face(&face);
    }
    builder.finish().cage
}

/// The faces around a helical ribbon and along it.
const RIBBON_FACES: [usize; 2] = [10, 10];

/// The rows by which the seam of a helical ribbon steps up.
const RIBBON_SHIFT: usize = 2;

/// The height of a row of a helical ribbon, in mm.
const RIBBON_PITCH: f64 = 1.2;

/// A strip of `RIBBON_FACES` quads about the z axis whose seam joins the vertex (around, j) to the vertex (0, j + shift):
/// the rings of the grid run as a helix and the boundary of the cage steps up around the ribbon. Its faces face outward.
fn ribbon_cage() -> Cage {
    let [around, rows] = RIBBON_FACES;
    let mut builder = CageBuilder::new(&Cage::new());
    let mut made = std::collections::BTreeMap::new();
    let mut at = |i: usize, j: usize| {
        let (i, j) = if i == around { (0, j + RIBBON_SHIFT) } else { (i, j) };
        *made.entry((i, j)).or_insert_with(|| {
            let turn = i as f64 / around as f64;
            let height = RIBBON_PITCH * (j as f64 - turn * RIBBON_SHIFT as f64);
            builder.add_vertex(on_circle(RADIUS, turn, height))
        })
    };
    let mut faces = Vec::new();
    for j in 0..rows {
        for i in 0..around {
            faces.push([at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    for face in faces {
        builder.add_face(&face);
    }
    builder.finish().cage
}

/// A sphere of `around` faces about the axis: a pole of triangles at each end and `rings` rings of vertices between
/// them, quads between the rings, its faces facing outward.
fn sphere_cage(around: usize, rings: usize) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let south = builder.add_vertex(Vec3::new(0.0, 0.0, -RADIUS));
    let north = builder.add_vertex(Vec3::new(0.0, 0.0, RADIUS));
    let mut ids = Vec::new();
    for ring in 1..=rings {
        let polar = std::f64::consts::PI * ring as f64 / (rings + 1) as f64;
        for i in 0..around {
            ids.push(builder.add_vertex(on_circle(
                RADIUS * sin(polar),
                i as f64 / around as f64,
                -RADIUS * cos(polar),
            )));
        }
    }
    let at = |ring: usize, i: usize| ids[ring * around + i % around];
    for i in 0..around {
        builder.add_face(&[south, at(0, i + 1), at(0, i)]);
        for ring in 0..rings - 1 {
            builder.add_face(&[at(ring, i), at(ring, i + 1), at(ring + 1, i + 1), at(ring + 1, i)]);
        }
        builder.add_face(&[north, at(rings - 1, i), at(rings - 1, i + 1)]);
    }
    builder.finish().cage
}

/// The sides of the triangle at each end of the prism.
const PRISM_SIDES: usize = 3;

/// A prism with a triangle at each end and three quads around.
fn prism_cage() -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let bottom: Vec<CageVertexId> = (0..PRISM_SIDES)
        .map(|i| builder.add_vertex(on_circle(RADIUS, i as f64 / PRISM_SIDES as f64, 0.0)))
        .collect();
    let top: Vec<CageVertexId> = (0..PRISM_SIDES)
        .map(|i| builder.add_vertex(on_circle(RADIUS, i as f64 / PRISM_SIDES as f64, TUBE_LENGTH)))
        .collect();
    builder.add_face(&[bottom[0], bottom[2], bottom[1]]);
    builder.add_face(&[top[0], top[1], top[2]]);
    for i in 0..PRISM_SIDES {
        let next = (i + 1) % PRISM_SIDES;
        builder.add_face(&[bottom[i], bottom[next], top[next], top[i]]);
    }
    builder.finish().cage
}

/// The middle of an interval of the parameter 0 to 1.
const MIDDLE: f64 = 0.5;

/// The sides of the pentagon of the dome, and of the ring of quads around it.
const DOME_SIDES: usize = 5;

/// The radius of the pentagon of the dome and of the rim of its ring, in mm.
const DOME_RADII: [f64; 2] = [3.0, 6.0];

/// The height of the pentagon of the dome above its rim, in mm.
const DOME_HEIGHT: f64 = 3.0;

/// A pentagon raised over the rim, and five quads from its sides to the rim: an open cage whose pentagon has five
/// vertices of three edges each.
///
/// # Examples
/// ```
/// use pm_testing::dome_cage;
///
/// // The pentagon and five quads around it, on ten vertices.
/// let cage = dome_cage();
/// assert_eq!((cage.vertex_count(), cage.face_count()), (10, 6));
/// ```
pub fn dome_cage() -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let inner: Vec<CageVertexId> = (0..DOME_SIDES)
        .map(|i| builder.add_vertex(on_circle(DOME_RADII[0], i as f64 / DOME_SIDES as f64, DOME_HEIGHT)))
        .collect();
    let outer: Vec<CageVertexId> = (0..DOME_SIDES)
        .map(|i| builder.add_vertex(on_circle(DOME_RADII[1], i as f64 / DOME_SIDES as f64, 0.0)))
        .collect();
    builder.add_face(&inner);
    for i in 0..DOME_SIDES {
        let next = (i + 1) % DOME_SIDES;
        builder.add_face(&[inner[next], inner[i], outer[i], outer[next]]);
    }
    builder.finish().cage
}

/// The quads around the vertex of the boundary of the fan.
const FAN_QUADS: usize = 3;

/// The share of a full turn the quads of the fan span about their common vertex: half, so that the boundary there is
/// straight.
const FAN_TURN: f64 = 0.5;

/// The height the fan gains from one quad to the next, in mm: the fan is not flat.
const FAN_RISE: f64 = 0.5;

/// The radius of the neighbours of the vertex of the fan and of the far corners of its quads, in mm.
const FAN_RADII: [f64; 2] = [4.0, 7.0];

/// Three quads around a vertex of the boundary: the vertex has three faces and four edges, the first and the last on
/// the boundary.
fn fan_cage() -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let centre = builder.add_vertex(Vec3::ZERO);
    let near: Vec<CageVertexId> = (0..=FAN_QUADS)
        .map(|k| {
            builder.add_vertex(on_circle(
                FAN_RADII[0],
                FAN_TURN * k as f64 / FAN_QUADS as f64,
                FAN_RISE * k as f64,
            ))
        })
        .collect();
    let far: Vec<CageVertexId> = (0..FAN_QUADS)
        .map(|k| {
            builder.add_vertex(on_circle(
                FAN_RADII[1],
                FAN_TURN * (k as f64 + MIDDLE) / FAN_QUADS as f64,
                FAN_RISE * k as f64,
            ))
        })
        .collect();
    for k in 0..FAN_QUADS {
        builder.add_face(&[centre, near[k], far[k], near[k + 1]]);
    }
    builder.finish().cage
}

/// The distance between the box and the rectangle of the cage of two components, in mm: further than their sizes.
const APART: f64 = 2.0 * SIZE;

/// A box and a rectangle beside it: two components.
fn two_components_cage() -> Cage {
    let mut builder = CageBuilder::new(&box_cage([1, 1, 1]));
    let apart = Vec3::new(APART, 0.0, 0.0);
    let corners: Vec<CageVertexId> = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y]
        .iter()
        .map(|&p| builder.add_vertex(apart + p * SIZE))
        .collect();
    builder.add_face(&corners);
    builder.finish().cage
}

/// The boxes of the large cage along each side of the grid they stand in.
const LARGE_BOXES_PER_SIDE: usize = 5;

/// The faces of a box of the large cage along each direction: with the boxes of the grid, 9600 faces, 9650 vertices and
/// 200 irregular vertices, the size of a large cage (about 10⁴ faces, 200 irregular vertices) of a cost budget.
const LARGE_FACES_PER_DIRECTION: u32 = 8;

/// The large cage: [`LARGE_BOXES_PER_SIDE`]² boxes of [`SIZE`] mm with [`LARGE_FACES_PER_DIRECTION`] faces per direction,
/// [`APART`] mm from each other along x and y, each a component of its own with its 8 vertices of valence three.
fn large_cage() -> Cage {
    let one = box_cage([LARGE_FACES_PER_DIRECTION; 3]);
    let mut builder = CageBuilder::new(&Cage::new());
    for i in 0..LARGE_BOXES_PER_SIDE {
        for j in 0..LARGE_BOXES_PER_SIDE {
            builder.add_copy(&one, Vec3::new(i as f64, j as f64, 0.0) * APART);
        }
    }
    builder.finish().cage
}

/// Two quads on the same four vertices, one turned over: every vertex has two edges inside the surface.
fn pillow_cage() -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let corners: Vec<CageVertexId> = [Vec3::ZERO, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::Y]
        .iter()
        .map(|&p| builder.add_vertex(p * SIZE))
        .collect();
    builder.add_face(&corners);
    builder.add_face(&[corners[3], corners[2], corners[1], corners[0]]);
    builder.finish().cage
}

/// A flat grid of 4 × 4 faces in which a vertex of the middle row is pulled to the other side of its neighbours in the
/// row, [`SIZE`] behind the first vertex of the row: the surface turns over there, and its normal vanishes along the
/// fold.
fn crossed_cage() -> Cage {
    let cage = grid_with(4, 4, |_, _| 0.0);
    let pulled = grid_vertex(&cage, 4, 2, 2);
    let at = cage.vertex(pulled).position();
    let mut builder = CageBuilder::new(&cage);
    builder.set_position(pulled, Vec3::new(-SIZE, at.y, at.z));
    builder.finish().cage
}

/// The edge of a face of a grid, in mm.
const GRID_UNIT: f64 = 2.5;

/// The height of the grid at the grid point (i, j): two waves not commensurate with the grid.
fn bump(i: usize, j: usize) -> f64 {
    BUMP_AMPLITUDE * (sin(BUMP_WAVES[0] * i as f64) + cos(BUMP_WAVES[1] * j as f64))
}

/// A grid of nx × ny quads of [`GRID_UNIT`] each, at the heights of [`bump`], facing +z. Its vertex at the
/// grid point (i, j) has the number j · (nx + 1) + i + 1.
fn grid_cage(nx: usize, ny: usize) -> Cage {
    grid_with(nx, ny, bump)
}

/// A grid of nx × ny quads of [`GRID_UNIT`] each at the heights `height(i, j)`, numbered as [`grid_cage`].
fn grid_with(nx: usize, ny: usize, height: impl Fn(usize, usize) -> f64) -> Cage {
    let unit = GRID_UNIT;
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for j in 0..=ny {
        for i in 0..=nx {
            ids.push(builder.add_vertex(Vec3::new(unit * i as f64, unit * j as f64, height(i, j))));
        }
    }
    for j in 0..ny {
        for i in 0..nx {
            let at = |a: usize, b: usize| ids[b * (nx + 1) + a];
            builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    builder.finish().cage
}

/// The vertex of a grid built by [`grid_cage`] at the grid point (i, j).
fn grid_vertex(cage: &Cage, nx: usize, i: usize, j: usize) -> CageVertexId {
    cage.vertex_by_number((j * (nx + 1) + i + 1) as u32)
        .expect("the grid point is a vertex")
}

/// An edge of a grid by the grid points at its ends.
type GridEdge = ((usize, usize), (usize, usize));

/// The edges of row `j` of a grid of `nx` faces along x, from the first column to the last.
fn row(nx: usize, j: usize) -> Vec<GridEdge> {
    (0..nx).map(|i| ((i, j), (i + 1, j))).collect()
}

/// The edges of the border of the rectangle between the grid points `from` and `to`.
fn rectangle(from: (usize, usize), to: (usize, usize)) -> Vec<GridEdge> {
    let mut edges = Vec::new();
    for i in from.0..to.0 {
        edges.push(((i, from.1), (i + 1, from.1)));
        edges.push(((i, to.1), (i + 1, to.1)));
    }
    for j in from.1..to.1 {
        edges.push(((from.0, j), (from.0, j + 1)));
        edges.push(((to.0, j), (to.0, j + 1)));
    }
    edges
}

/// The grid cage with the edges between the given grid points tagged `sharpness`.
fn tag(cage: &Cage, nx: usize, edges: &[GridEdge], sharpness: Sharpness) -> Cage {
    let mut builder = CageBuilder::new(cage);
    for &(a, b) in edges {
        let (a, b) = (grid_vertex(cage, nx, a.0, a.1), grid_vertex(cage, nx, b.0, b.1));
        let edge = builder
            .edge_between(a, b)
            .expect("the grid points are joined by an edge");
        builder.set_sharpness(edge, sharpness);
    }
    builder.finish().cage
}
