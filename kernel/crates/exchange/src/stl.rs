//! STL: solids of a world as a file of triangles, for 3D printing, slicers and programs that take meshes, and such a
//! file read back.
//!
//! The file is the kernel's tessellation of the solids at one quality, every point of the mesh the one point of the
//! body it samples ([`BodyMesh`]): which points of the mesh are one is decided by the topology, never by a distance.
//! Every point is written once in the numbers of the file (`f32`); two points with the same numbers are one point of
//! the file, and a triangle whose three corners are not three different points of the file is left out. The chord of
//! the tessellation is the deviation asked for less the largest tolerance of the bodies and the rounding of the
//! numbers of the file, so that the file deviates from the solids by at most the deviation asked for:
//!
//! - d: the deviation, a fraction of the diagonal L of the box of the bodies of the file, or absolute;
//! - t: the largest tolerance of an edge or a vertex of the bodies ([`pm_topology::BodyRef::largest_tolerance`]),
//!   which a point of a vertex or of an edge may lie off the surface of its face;
//! - r: the most a point moves when its coordinates are rounded to `f32` within the box of the bodies widened by t
//!   ([`single_precision_rounding`]);
//! - c = d − t − r, the chord of the meshes, larger than the linear resolution or the file is refused.
//!
//! The refinement keeps every triangle within c of the surface of its face; moving a corner to its edge or vertex moves
//! it by at most t, rounding it by at most r, and a triangle moves no further than its corners.
//!
//! The file is closed: every side of every triangle of a body meets exactly one other triangle of the body at the same
//! two points of the file, running the other way, checked after the rounding; oriented: the corners of every triangle
//! run counterclockwise seen from outside the material, also on the faces of a cavity; in millimetres; and the same
//! bytes for the same bodies and options on every machine and with any number of threads.
//!
//! Layout: binary ([`StlFormat::Binary`]) is a header of 80 bytes ([`STL_HEADER`], then zero bytes), the number of
//! triangles as `u32`, and per triangle its normal and its three corners as `f32` and an attribute of 0 as `u16`, all
//! little endian. ASCII ([`StlFormat::Ascii`]) is one `solid` block per body, named as the caller names the body with
//! every character outside printable ASCII replaced by `_`, with a `facet` per triangle; every number in the exponent
//! form with the shortest digits that read back to the same `f32`, lines ending with LF and indented by two spaces per
//! level. The normal of a triangle is that of its written corners, (b − a) × (c − a) normalized, or zero where the
//! rounding of the corners could turn it ([`FACET_NORMAL_ROUNDING`]).

use std::cmp::Ordering;
use std::io::Write as _;

use pm_analysis::prelude::*;
use pm_analysis::{BodyMesh, BodyMeshError, MeshQuality};
use pm_geometric_algorithms::TriangleMesh;
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify, compare_exact, largest_exact, largest_tolerance,
    single_precision_rounding,
};
use pm_topology::{BodyId, BodyKind, FaceId, World};

use crate::{ExchangeBody, originating_system};

/// The header of a binary file, followed by zero bytes up to 80 bytes: the format, the unit, and the system as the
/// header of a STEP file names it. It does not begin with `solid`, which readers take for the ASCII form, and holds
/// nothing of the part or the user, so that the same part gives the same bytes.
pub const STL_HEADER: &str = concat!("binary STL in millimetres, written by ", originating_system!());

/// The bytes of the header of a binary file: fixed by the format.
pub(crate) const STL_HEADER_BYTES: usize = 80;

/// The bytes of the number of triangles after the header of a binary file, a `u32`: fixed by the format.
pub(crate) const STL_COUNT_BYTES: usize = 4;

/// The bytes of one triangle of a binary file: its normal and its three corners as twelve `f32` and an attribute as a
/// `u16`. Fixed by the format.
pub(crate) const STL_TRIANGLE_BYTES: usize = 50;

/// The most bytes one triangle (`facet`) of an ASCII file takes: nine numbers of at most 15 characters (a sign, at
/// most nine significant digits with the point, an exponent of at most four characters with its letter and sign, e.g.
/// `-1.23456789e-38`), its keywords, the spaces and the line ends of its seven lines. Depends on the layout of a facet
/// ([`write_ascii_facet`]) and on the shortest digits of an `f32`.
pub const ASCII_FACET_MAX_BYTES: usize = 284;

/// The factor of rₜ · s below which the normal of a triangle is written as zero, rₜ the rounding of its corners to
/// `f32` and s its longest side: each of the two sides whose product is the normal moves by at most 2 rₜ when its ends
/// are rounded, which changes the product by at most 2 rₜ times the other side, twice.
const FACET_NORMAL_ROUNDING: f64 = 4.0;

/// The deviation of a file from the solids, as asked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StlDeviation {
    /// A fraction of the diagonal of the box of the bodies of the file, e.g. 1/2500.
    Relative {
        /// The fraction.
        fraction: f64,
    },
    /// A length in mm.
    Absolute {
        /// The length.
        deviation: f64,
    },
}

/// How accurately a file holds the solids: the largest deviation and the largest angle between the normals of
/// neighbouring points of a mesh, as for the view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StlAccuracy {
    /// The largest deviation of the file from the solids.
    pub deviation: StlDeviation,
    /// The largest angle between the normals of neighbouring points of a mesh, in rad.
    pub angle: f64,
}

impl StlAccuracy {
    /// The accuracy of `deviation` and `angle` for numbers from outside the kernel, e.g. a request of the UI; none if
    /// the fraction or the deviation or the angle is not positive and finite, which [`write_stl`] requires.
    pub fn checked(deviation: StlDeviation, angle: f64) -> Option<StlAccuracy> {
        // Finite first: a number from outside may be NaN, which the exact comparison does not take.
        let valid = |x: f64| {
            x.is_finite()
                && compare_exact(x, 0.0, "a number of an accuracy as given, checked as the precondition")
                    == Ordering::Greater
        };
        let asked = match deviation {
            StlDeviation::Relative { fraction } => fraction,
            StlDeviation::Absolute { deviation } => deviation,
        };
        (valid(asked) && valid(angle)).then_some(StlAccuracy { deviation, angle })
    }
}

/// The form of a file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StlFormat {
    /// Binary: 50 bytes per triangle, the form slicers read fastest.
    Binary,
    /// ASCII text: a block per body with its name, about five times as large.
    Ascii,
}

/// What a file is written with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StlOptions {
    /// How accurately the file holds the solids.
    pub accuracy: StlAccuracy,
    /// Binary or ASCII.
    pub format: StlFormat,
    /// The most bytes the file may have.
    pub max_bytes: usize,
}

/// A written STL file.
///
/// Invariant: `bytes` holds `triangles` triangles in the layout of the format; `chord` is `deviation` less the largest
/// tolerance of the bodies and the rounding of the numbers of the file, above the linear resolution. Established by
/// [`write_stl`].
#[derive(Clone, Debug, PartialEq)]
pub struct WrittenStl {
    /// The file.
    pub bytes: Vec<u8>,
    /// The number of its triangles.
    pub triangles: u32,
    /// The largest deviation of the file from the solids, d, in mm: as given, or resolved from a fraction.
    pub deviation: f64,
    /// The chord of the meshes, c, in mm.
    pub chord: f64,
}

/// Why the solids cannot be written as an STL file.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StlWriteError {
    /// No body was given.
    NoSolid,
    /// The body is not a solid but a sheet: an STL file is read as the boundary of material, which a sheet is not.
    NotSolid(BodyId),
    /// The deviation leaves no chord: it is not larger than the largest tolerance of the bodies, the rounding of the
    /// numbers of the file and the linear resolution together, which is the deviation given, in mm. At it the file is
    /// refused, above it written.
    TooFine(f64),
    /// The refinement of the face stopped at the most points a mesh may have before every triangle met the quality:
    /// the file would deviate by more than it states.
    Incomplete(FaceId),
    /// The meshes have more triangles than a file of the format may hold within the bytes allowed, which is the number
    /// given.
    TooLarge(u64),
    /// After the rounding to the numbers of the file a side of a triangle of the face is unpaired: points of
    /// different objects of the body fall onto the same numbers where they lie closer than the spacing of `f32`
    /// numbers, and the file would not be closed.
    Rounding(FaceId),
}

/// Writes the solids `bodies` of `world` as an STL file with `options`, in millimetres (see the module).
///
/// # Parameters
/// - `world`: the world of the solids.
/// - `bodies`: the solids with the names an ASCII file gives them, in the order of the file.
/// - `options`: the accuracy, the format and the most bytes of the file.
///
/// # Returns
/// The file, the number of its triangles, the deviation d and the chord c, see [`WrittenStl`].
///
/// # Postconditions
/// The bytes are laid out as the module says; every body is closed and oriented in the file (every side of a triangle
/// of a body meets exactly one other triangle of the body at the same two points of the file, running the other way);
/// the mesh and the boundary of a body lie within d of each other as the refinement measures them (at the corners, the
/// middles of the sides and the centres of the triangles), a triangle smaller than the moves of its corners turning
/// over within d; the same arguments give the same bytes.
///
/// # Preconditions
/// The bodies are bodies of `world`, distinct and valid (their full check is empty); the fraction, the deviation and
/// the angle are positive and finite ([`StlAccuracy::checked`]); `max_bytes` holds at least one triangle besides what
/// the format writes for the file and its bodies.
///
/// # Errors
/// [`StlWriteError::NoSolid`] without a body; [`StlWriteError::NotSolid`] for a sheet; [`StlWriteError::TooFine`] if
/// the deviation leaves no chord; [`StlWriteError::Incomplete`] for a face whose mesh cannot meet the quality;
/// [`StlWriteError::TooLarge`] for more triangles than the bytes allow; [`StlWriteError::Rounding`] for a face with a
/// side unpaired after the rounding. A face that cannot be meshed and meshes that do not meet at an edge raise bugs
/// ([`BodyMesh::new`]).
///
/// # Cost
/// The meshes of the faces as for the view at the chord c, one group of faces at a time ([`BodyMesh::new`]); per body
/// the joining of its points by their numbers, O(points · log points), and the check of its sides, O(triangles · log
/// triangles); the encoding O(triangles) with one square root per triangle. Memory: the joined mesh of every body
/// (about 36 bytes per triangle) and the file (50 bytes per triangle binary, at most [`ASCII_FACET_MAX_BYTES`] ASCII),
/// allocated once.
///
/// # Examples
/// ```
/// # use pm_naming::{Name, Token};
/// # use pm_numerics::Vec3;
/// # use pm_operations::{BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec, OperationsWorld};
/// # use pm_topology::{Direction, Facing, World};
/// # use pm_geometry::{Curve, Frame, Line, Plane, Surface};
/// use pm_exchange::{
///     ExchangeBody, StlAccuracy, StlDeviation, StlFormat, StlOptions, read_stl, write_stl,
/// };
///
/// # fn tetrahedron(world: &mut World) -> pm_topology::BodyId {
/// #     let p = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z];
/// #     let pairs = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];
/// #     let edges = pairs.iter().map(|&(a, b)| BoundaryEdge {
/// #         curve: Curve::Line(Line::new(p[a], (p[b] - p[a]).normalized().expect("apart"))), start: a, end: b,
/// #     }).collect();
/// #     let face = |lanes: Vec<(usize, Direction)>, origin: Vec3, normal: Vec3, x: Vec3| BoundaryFace {
/// #         surface: Surface::Plane(Plane::new(Frame::new(origin, normal, x).expect("frame"))),
/// #         facing: Facing::Outward, loops: vec![lanes], points: Vec::new(),
/// #     };
/// #     use Direction::{Along, Against};
/// #     let n = Vec3::new(1.0, 1.0, 1.0).normalized().expect("not zero");
/// #     let faces = vec![
/// #         face(vec![(1, Along), (3, Against), (0, Against)], Vec3::ZERO, -Vec3::Z, Vec3::X),
/// #         face(vec![(0, Along), (4, Along), (2, Against)], Vec3::ZERO, -Vec3::Y, Vec3::X),
/// #         face(vec![(2, Along), (5, Against), (1, Against)], Vec3::ZERO, -Vec3::X, Vec3::Y),
/// #         face(vec![(3, Along), (5, Along), (4, Against)], Vec3::X, n, Vec3::Y - Vec3::X),
/// #     ];
/// #     let spec = BoundarySpec { vertices: p.to_vec(), edges, solids: vec![BoundarySolid { shells: vec![faces] }], sheets: Vec::new() };
/// #     let name = |_| Some(Name::numbered(None, Token::Body, 1));
/// #     world.import_bodies(&spec, name).expect("a tetrahedron")[0]
/// # }
/// let mut world = World::new();
/// let body = tetrahedron(&mut world);
/// let options = StlOptions {
///     accuracy: StlAccuracy { deviation: StlDeviation::Relative { fraction: 1.0 / 2500.0 }, angle: 0.3 },
///     format: StlFormat::Binary,
///     max_bytes: 1 << 20,
/// };
/// let written = write_stl(&world, &[ExchangeBody { body, name: "Corner" }], &options).expect("a solid");
/// // Four plane faces, a triangle each: 84 bytes and 50 per triangle.
/// assert_eq!((written.triangles, written.bytes.len()), (4, 84 + 4 * 50));
/// let read = read_stl(&written.bytes).expect("reads back");
/// assert!(read[0].mesh.unpaired_sides().is_empty());
/// assert!((read[0].mesh.volume() - 1.0 / 6.0).abs() < 1e-6);
/// ```
pub fn write_stl(
    world: &World,
    bodies: &[ExchangeBody<'_>],
    options: &StlOptions,
) -> Result<WrittenStl, StlWriteError> {
    let accuracy = options.accuracy;
    assert!(
        StlAccuracy::checked(accuracy.deviation, accuracy.angle).is_some(),
        "the deviation and the angle of a file are positive and finite, got {accuracy:?}"
    );
    if bodies.is_empty() {
        return Err(StlWriteError::NoSolid);
    }
    if let Some(sheet) = bodies.iter().find(|b| world.body(b.body).kind() != BodyKind::Solid) {
        return Err(StlWriteError::NotSolid(sheet.body));
    }
    let resolved = Resolved::of(world, bodies, options.accuracy)?;
    let names: Vec<String> = bodies.iter().map(|b| ascii_name(b.name)).collect();
    let (fixed, per_triangle) = match options.format {
        StlFormat::Binary => (STL_HEADER_BYTES + STL_COUNT_BYTES, STL_TRIANGLE_BYTES),
        StlFormat::Ascii => (names.iter().map(|n| ascii_solid_bytes(n)).sum(), ASCII_FACET_MAX_BYTES),
    };
    let most = (options.max_bytes.saturating_sub(fixed) / per_triangle).min(u32::MAX as usize);
    assert!(
        most >= 1,
        "a file of {} bytes holds at least one triangle besides its {fixed} fixed bytes",
        options.max_bytes
    );
    let most_in_file = u64::try_from(most).expect("at most the largest u32");
    let mut meshes: Vec<BodyMesh> = Vec::with_capacity(bodies.len());
    let mut triangles = 0;
    for b in bodies {
        let mesh = BodyMesh::new(world.body(b.body), resolved.quality, most - triangles).map_err(|e| match e {
            BodyMeshError::Incomplete(face) => StlWriteError::Incomplete(face),
            BodyMeshError::TooLarge => StlWriteError::TooLarge(most_in_file),
        })?;
        let rounded = mesh.joined(file_numbers);
        if let Some(&side) = rounded.mesh().unpaired_sides().first() {
            return Err(StlWriteError::Rounding(rounded.face_at_side(side)));
        }
        triangles += rounded.mesh().triangles().len();
        meshes.push(rounded);
    }
    let count = u32::try_from(triangles).expect("the triangles of a file are at most the most it may hold, a u32");
    let bytes = match options.format {
        StlFormat::Binary => binary(&meshes, count),
        StlFormat::Ascii => ascii(&meshes, &names, fixed + triangles * ASCII_FACET_MAX_BYTES),
    };
    Ok(WrittenStl {
        bytes,
        triangles: count,
        deviation: resolved.deviation,
        chord: resolved.quality.chord(),
    })
}

/// The deviation of a file resolved for its bodies: d, and the quality of the meshes with the chord c = d − t − r.
struct Resolved {
    deviation: f64,
    quality: MeshQuality,
}

impl Resolved {
    /// The deviation `accuracy` asks of a file of `bodies`, resolved: d from the fraction of the diagonal of the box of
    /// the bodies or as given, t the largest tolerance of the bodies, r the rounding to `f32` within the box widened by
    /// t, which holds every point of the meshes (those of the surfaces in the box, those of vertices and edges within
    /// t of a surface).
    ///
    /// # Errors
    /// [`StlWriteError::TooFine`] if d is not larger than t + r + the linear resolution, which it gives.
    fn of(world: &World, bodies: &[ExchangeBody<'_>], accuracy: StlAccuracy) -> Result<Resolved, StlWriteError> {
        let reach = bodies.iter().fold(Box3::empty(), |b, body| {
            b.union(&world.body(body.body).bounding_box(&Transform::IDENTITY))
        });
        let deviation = match accuracy.deviation {
            StlDeviation::Relative { fraction } => fraction * reach.diagonal(),
            StlDeviation::Absolute { deviation } => deviation,
        };
        let tolerance = largest_tolerance(bodies.iter().map(|b| world.body(b.body).largest_tolerance()));
        let extent = largest_exact(
            [reach.min, reach.max]
                .into_iter()
                .flat_map(|p| [p.x.abs(), p.y.abs(), p.z.abs()]),
            0.0,
            "magnitudes of the coordinates of a box, the largest of which bounds all; a tie changes nothing",
        ) + tolerance;
        let rounding = single_precision_rounding(extent);
        let finest = tolerance + rounding + LINEAR_RESOLUTION;
        let holds = compare_exact(
            deviation,
            finest,
            "a deviation asked for against the sum of a stored tolerance, a bound of the rounding to f32 and the \
             linear resolution, none of them measured: at the finest the file is refused",
        ) == Ordering::Greater;
        if !holds {
            return Err(StlWriteError::TooFine(finest));
        }
        Ok(Resolved {
            deviation,
            quality: MeshQuality::new(deviation - tolerance - rounding, accuracy.angle),
        })
    }
}

/// The key of a point in the numbers of a file: the bits of its coordinates rounded to the nearest `f32`, −0 as +0,
/// so that equal numbers have equal bits.
pub(crate) fn file_numbers(p: Vec3) -> [u32; 3] {
    [p.x, p.y, p.z].map(|x| file_number(x).to_bits())
}

/// A coordinate as the file writes it: rounded to the nearest `f32`, −0 as +0.
fn file_number(x: f64) -> f32 {
    let v = x as f32;
    if v.to_bits() == (-0.0f32).to_bits() { 0.0 } else { v }
}

/// A point as the file writes it, read back as `f64`.
fn written(p: Vec3) -> Vec3 {
    let [x, y, z] = [p.x, p.y, p.z].map(|x| f64::from(file_number(x)));
    Vec3::new(x, y, z)
}

/// The normal of the triangle with the written `corners`: (b − a) × (c − a) normalized, computed in `f64`, or zero
/// where its length is not larger than [`FACET_NORMAL_ROUNDING`] · rₜ · s, rₜ the rounding to `f32` at the largest
/// magnitude of a coordinate of the corners and s the longest side: there the rounding of the corners could turn it,
/// and the triangle has no direction of its own.
fn facet_normal(corners: [Vec3; 3]) -> Vec3 {
    let [a, b, c] = corners;
    let n = (b - a).cross(c - a);
    let extent = largest_exact(
        corners.iter().flat_map(|p| [p.x.abs(), p.y.abs(), p.z.abs()]),
        0.0,
        "magnitudes of the coordinates of three points, the largest of which bounds all; a tie changes nothing",
    );
    let longest = largest_exact(
        [a.dist(b), b.dist(c), c.dist(a)],
        0.0,
        "lengths of the sides of a triangle, the largest of which bounds all; a tie changes nothing",
    );
    let length = n.length();
    match classify(
        length,
        FACET_NORMAL_ROUNDING * single_precision_rounding(extent) * longest,
    ) {
        Comparison::Greater => n * (1.0 / length),
        Comparison::Less | Comparison::Within => Vec3::ZERO,
    }
}

/// The binary file of `meshes`, of `count` triangles in all: the header, the count, and every triangle of every mesh
/// in order, allocated once.
fn binary(meshes: &[BodyMesh], count: u32) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(STL_HEADER_BYTES + STL_COUNT_BYTES + count as usize * STL_TRIANGLE_BYTES);
    bytes.extend_from_slice(STL_HEADER.as_bytes());
    bytes.resize(STL_HEADER_BYTES, 0);
    bytes.extend_from_slice(&count.to_le_bytes());
    for mesh in meshes {
        let m = mesh.mesh();
        for t in 0..m.triangles().len() {
            let corners = m.corners(t).map(written);
            let normal = facet_normal(corners);
            for p in std::iter::once(normal).chain(corners) {
                for x in [p.x, p.y, p.z] {
                    bytes.extend_from_slice(&file_number(x).to_le_bytes());
                }
            }
            bytes.extend_from_slice(&0u16.to_le_bytes());
        }
    }
    bytes
}

/// The name of a body as an ASCII file writes it: every character outside printable ASCII (U+0020 to U+007E)
/// replaced by `_`.
fn ascii_name(name: &str) -> String {
    name.chars()
        .map(|c| if (' '..='~').contains(&c) { c } else { '_' })
        .collect()
}

/// The bytes of the lines that open and close the block of a body named `name` in an ASCII file.
fn ascii_solid_bytes(name: &str) -> usize {
    "solid \n".len() + "endsolid \n".len() + 2 * name.len()
}

/// The ASCII file of `meshes` with their `names`, of at most `capacity` bytes, allocated once.
fn ascii(meshes: &[BodyMesh], names: &[String], capacity: usize) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(capacity);
    for (mesh, name) in meshes.iter().zip(names) {
        writeln!(bytes, "solid {name}").expect("writing into memory");
        let m = mesh.mesh();
        for t in 0..m.triangles().len() {
            let corners = m.corners(t).map(written);
            write_ascii_facet(&mut bytes, facet_normal(corners), corners);
        }
        writeln!(bytes, "endsolid {name}").expect("writing into memory");
    }
    bytes
}

/// One facet of an ASCII file: its normal and its three corners, each number the shortest digits of its `f32` in the
/// exponent form. At most [`ASCII_FACET_MAX_BYTES`].
fn write_ascii_facet(bytes: &mut Vec<u8>, normal: Vec3, corners: [Vec3; 3]) {
    let [x, y, z] = [normal.x, normal.y, normal.z].map(file_number);
    writeln!(bytes, "  facet normal {x:e} {y:e} {z:e}").expect("writing into memory");
    writeln!(bytes, "    outer loop").expect("writing into memory");
    for p in corners {
        let [x, y, z] = [p.x, p.y, p.z].map(file_number);
        writeln!(bytes, "      vertex {x:e} {y:e} {z:e}").expect("writing into memory");
    }
    writeln!(bytes, "    endloop").expect("writing into memory");
    writeln!(bytes, "  endfacet").expect("writing into memory");
}

/// A solid of an STL file as a reader sees it.
///
/// Invariant: `normals` has one entry per triangle of `mesh`; `mesh` has its points joined by their numbers. Established
/// by [`read_stl`].
#[derive(Clone, Debug, PartialEq)]
pub struct StlSolid {
    /// The name of the block of an ASCII file; none in a binary file.
    pub name: Option<String>,
    /// The number of triangles the file holds for the solid, also those whose corners are not three different points.
    pub facets: usize,
    /// The triangles with their points joined by their numbers, as readers join them, those without three different
    /// points left out.
    pub mesh: TriangleMesh,
    /// The normal of every triangle of `mesh`, as written.
    pub normals: Vec<Vec3>,
}

/// Why bytes cannot be read as an STL file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StlReadError {
    /// The bytes are neither a binary file (their length is not 84 + 50 n for the number n of triangles the header
    /// gives) nor an ASCII file (they do not begin with `solid`).
    Unknown,
    /// The ASCII text does not follow the layout: the number of the line (from 1) where it does not.
    Syntax(usize),
    /// A number of the file is not finite.
    NotFinite,
}

/// Reads the triangles of an STL file: binary if its length is 84 + 50 n for the number n its header gives, ASCII if
/// it begins with `solid`. Per solid of the file (the binary form has one, without a name) the triangles with their
/// points joined by their numbers (−0 as +0), as readers join them, and their normals as written; e.g. to judge a
/// written file as a reader sees it, or to import a mesh.
///
/// # Errors
/// [`StlReadError::Unknown`] for bytes of neither form, [`StlReadError::Syntax`] with the line where an ASCII file
/// leaves the layout, [`StlReadError::NotFinite`] for a number that is not finite.
///
/// # Cost
/// O(bytes) for the reading and O(points · log points) for the joining; the triangles as written while they are
/// joined.
pub fn read_stl(bytes: &[u8]) -> Result<Vec<StlSolid>, StlReadError> {
    let head = STL_HEADER_BYTES + STL_COUNT_BYTES;
    if let Some(count) = bytes.get(STL_HEADER_BYTES..head) {
        let n = u32::from_le_bytes(count.try_into().expect("four bytes")) as usize;
        if n.checked_mul(STL_TRIANGLE_BYTES).and_then(|b| b.checked_add(head)) == Some(bytes.len()) {
            return read_binary(&bytes[head..], n).map(|solid| vec![solid]);
        }
    }
    if bytes.starts_with(b"solid") {
        return read_ascii(bytes);
    }
    Err(StlReadError::Unknown)
}

/// The triangles as written, each its normal and its corners.
type Facets = Vec<(Vec3, [Vec3; 3])>;

/// The `n` triangles of the body of a binary file.
fn read_binary(body: &[u8], n: usize) -> Result<StlSolid, StlReadError> {
    let number = |at: usize| f32::from_le_bytes(body[at..at + 4].try_into().expect("four bytes"));
    let mut facets: Facets = Vec::with_capacity(n);
    for t in 0..n {
        let at = t * STL_TRIANGLE_BYTES;
        let point = |k: usize| -> Result<Vec3, StlReadError> {
            let [x, y, z] = [0, 1, 2].map(|i| f64::from(number(at + 12 * k + 4 * i)));
            finite(Vec3::new(x, y, z))
        };
        facets.push((point(0)?, [point(1)?, point(2)?, point(3)?]));
    }
    Ok(solid(None, facets))
}

/// The solids of an ASCII file.
fn read_ascii(bytes: &[u8]) -> Result<Vec<StlSolid>, StlReadError> {
    let text = std::str::from_utf8(bytes).map_err(|_| StlReadError::Unknown)?;
    let mut lines = AsciiLines {
        lines: text.lines(),
        number: 0,
    };
    let mut solids = Vec::new();
    while let Some(line) = lines.next_line() {
        let name = match line.split_once(' ') {
            None if line == "solid" => String::new(),
            Some(("solid", name)) => name.trim().to_string(),
            _ => return Err(StlReadError::Syntax(lines.number)),
        };
        let mut facets: Facets = Vec::new();
        loop {
            let line = lines.next_line().ok_or(StlReadError::Syntax(lines.number + 1))?;
            if line == "endsolid" || line.starts_with("endsolid ") {
                break;
            }
            let normal = lines.numbers(line, "facet normal")?;
            lines.keyword("outer loop")?;
            let mut corners = [Vec3::ZERO; 3];
            for corner in &mut corners {
                let line = lines.next_line().ok_or(StlReadError::Syntax(lines.number + 1))?;
                *corner = lines.numbers(line, "vertex")?;
            }
            lines.keyword("endloop")?;
            lines.keyword("endfacet")?;
            facets.push((normal, corners));
        }
        solids.push(solid(Some(name), facets));
    }
    if solids.is_empty() {
        return Err(StlReadError::Syntax(1));
    }
    Ok(solids)
}

/// The lines of an ASCII file without their indentation, those without words skipped, and the number of the last line
/// taken (from 1).
struct AsciiLines<'t> {
    lines: std::str::Lines<'t>,
    number: usize,
}

impl<'t> AsciiLines<'t> {
    /// The next line with words, trimmed; none at the end of the text.
    fn next_line(&mut self) -> Option<&'t str> {
        for line in self.lines.by_ref() {
            self.number += 1;
            let line = line.trim();
            if !line.is_empty() {
                return Some(line);
            }
        }
        None
    }

    /// Takes the next line, which is `keyword` alone.
    fn keyword(&mut self, keyword: &str) -> Result<(), StlReadError> {
        match self.next_line() {
            Some(line) if line == keyword => Ok(()),
            Some(_) => Err(StlReadError::Syntax(self.number)),
            None => Err(StlReadError::Syntax(self.number + 1)),
        }
    }

    /// The three numbers after `keyword` on `line`, the line last taken, read as `f32`.
    fn numbers(&self, line: &str, keyword: &str) -> Result<Vec3, StlReadError> {
        let syntax = StlReadError::Syntax(self.number);
        let rest = line.strip_prefix(keyword).ok_or(syntax.clone())?;
        let mut words = rest.split_whitespace();
        let mut next = || -> Result<f64, StlReadError> {
            let word = words.next().ok_or(syntax.clone())?;
            word.parse::<f32>().map(f64::from).map_err(|_| syntax.clone())
        };
        let p = Vec3::new(next()?, next()?, next()?);
        if words.next().is_some() {
            return Err(syntax);
        }
        finite(p)
    }
}

/// `p` if its coordinates are finite.
fn finite(p: Vec3) -> Result<Vec3, StlReadError> {
    if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
        Ok(p)
    } else {
        Err(StlReadError::NotFinite)
    }
}

/// The solid of `facets` as a reader sees it: every corner a point, the points joined by their numbers.
fn solid(name: Option<String>, facets: Facets) -> StlSolid {
    let points: Vec<Vec3> = facets.iter().flat_map(|(_, corners)| *corners).collect();
    let apart: Vec<[u32; 3]> = (0..facets.len() as u32)
        .map(|t| [3 * t, 3 * t + 1, 3 * t + 2])
        .collect();
    // Corners written at one point are one point before the joining as after it: the joining leaves such a triangle
    // out, which a mesh of corners apart cannot hold.
    let numbers: Vec<[u32; 3]> = points.iter().map(|&p| file_numbers(p)).collect();
    let (mut kept_points, mut kept) = (Vec::new(), Vec::new());
    for (t, corners) in apart.iter().enumerate() {
        let [a, b, c] = corners.map(|k| numbers[k as usize]);
        if a != b && b != c && c != a {
            kept_points.extend(corners.map(|k| points[k as usize]));
            kept.push(t);
        }
    }
    let triangles = (0..kept.len() as u32).map(|t| [3 * t, 3 * t + 1, 3 * t + 2]).collect();
    let (mesh, joined) = TriangleMesh::new(kept_points, triangles).joined(file_numbers);
    let normals = joined.iter().map(|&t| facets[kept[t as usize]].0).collect();
    StlSolid {
        name,
        facets: facets.len(),
        mesh,
        normals,
    }
}
