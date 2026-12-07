//! The three cages of the interoperation tests: a solid pebble, a saddle sheet and a barrel, each with what makes a SubD
//! Body a SubD Body.
//!
//! | Cage | The Body | What it has |
//! |---|---|---|
//! | [`pebble_cage`] | a solid of 12 × 9 × 7 mm | eight corners of valence 3, two vertices of valence 5 and two more of valence 3 on its top, a closed loop of creased edges around it |
//! | [`saddle_cage`] | a sheet of 12 × 12 mm | a boundary, two inner vertices of valence 5 and two of valence 3, the heights of a saddle |
//! | [`barrel_cage`] | a sheet of 8 faces around | two boundary loops, each one ring Edge |

use pm_geometry::Frame;
use pm_numerics::{Vec3, cos, sin};
use pm_subd::{
    Anchor, BoxParameters, Cage, CageBuilder, CageEdgeId, CageOp, CageVertexId, NoGeometry, Placement, PlaneParameters,
    Sharpness, SpinEdgeParameters,
};

/// Whether two coordinates are the same place within `tol`.
fn coincides(a: f64, b: f64, tol: f64) -> bool {
    Vec3::new(a, 0.0, 0.0).coincides(Vec3::new(b, 0.0, 0.0), tol)
}

/// The extent of the pebble along x, y and z, in mm: three different lengths, so that no symmetry of the box survives.
pub(super) const PEBBLE_SIZE: [f64; 3] = [12.0, 9.0, 7.0];

/// The faces of the cage of the pebble per direction.
pub(super) const PEBBLE_FACES: u32 = 3;

/// How far the vertices of the creased loop of the pebble are pushed away from the axis, as a factor of their distance:
/// the loop becomes a ridge, so that the crease has an angle.
pub(super) const RIDGE_FACTOR: f64 = 1.18;

/// The extent of the saddle sheet along x and y, in mm.
pub(super) const SADDLE_SIZE: f64 = 12.0;

/// The faces of the grid of the saddle sheet per direction.
const SADDLE_FACES: u32 = 4;

/// The height of the saddle at the corner of the sheet, in mm: the sheet is z = SADDLE_RISE · (2x / size) · (2y / size)
/// about its centre.
const SADDLE_RISE: f64 = 2.2;

/// The faces around the barrel and along it.
pub(super) const BARREL_FACES: [usize; 2] = [8, 3];

/// The radii of the rings of the barrel, in mm, from the bottom (one more than the faces along it): a waist between two wide ends.
const BARREL_RADII: [f64; 4] = [5.0, 3.6, 3.6, 5.0];

/// The distance of the rings of the barrel along its axis, in mm.
const BARREL_PITCH: f64 = 4.0;

/// The distance within which two positions of a cage count as the same place when a case looks an element up, in mm.
const SAME_PLACE: f64 = 1e-6;

/// The box of the cage of the pebble, centred at the origin.
fn pebble_box() -> Cage {
    let frame =
        Frame::new(Vec3::new(0.0, 0.0, -0.5 * PEBBLE_SIZE[2]), Vec3::Z, Vec3::X).expect("an axis and a direction");
    let op = CageOp::Box(BoxParameters {
        placement: Placement {
            frame,
            anchor: Anchor::Centre,
        },
        length: PEBBLE_SIZE[0],
        width: PEBBLE_SIZE[1],
        height: PEBBLE_SIZE[2],
        faces: [PEBBLE_FACES; 3],
    });
    Cage::new().apply(&op, &NoGeometry).expect("a box has a cage").cage
}

/// The edge of `cage` between the vertices at `a` and `b`.
///
/// # Preconditions
/// The cage has such an edge.
fn edge_between_places(cage: &Cage, a: Vec3, b: Vec3) -> CageEdgeId {
    let at = |p: Vec3| {
        cage.vertices()
            .find(|(_, v)| v.position().coincides(p, SAME_PLACE))
            .map(|(id, _)| id)
            .expect("a vertex at the place")
    };
    let (a, b) = (at(a), at(b));
    cage.edges()
        .find(|(_, e)| {
            let [x, y] = e.vertices();
            (x == a && y == b) || (x == b && y == a)
        })
        .map(|(id, _)| id)
        .expect("an edge between the places")
}

/// The lattice of the cage of the pebble: the coordinate of the plane `index` of the `PEBBLE_FACES` + 1 along an axis
/// of the extent `size`, centred, in mm.
pub(super) fn pebble_level(size: f64, index: u32) -> f64 {
    size * (f64::from(index) / f64::from(PEBBLE_FACES) - 0.5)
}

/// A solid cage with the three kinds of what makes a SubD Body: a pebble of 12 × 9 × 7 mm from a box of 3 × 3 × 3
/// faces, the loop of edges around it at the first level above its bottom pushed out into a ridge and creased, and one
/// edge of its top turned so that its top has two vertices of valence 5 beside two of valence 3 (the corners of the
/// box have valence 3 as well).
pub fn pebble_cage() -> Cage {
    let cage = pebble_box();
    let ridge = pebble_level(PEBBLE_SIZE[2], 1);
    let on_ridge = |p: Vec3| coincides(p.z, ridge, SAME_PLACE);
    let mut builder = CageBuilder::new(&cage);
    for (id, vertex) in cage.vertices() {
        let p = vertex.position();
        if on_ridge(p) {
            builder.set_position(id, Vec3::new(p.x * RIDGE_FACTOR, p.y * RIDGE_FACTOR, p.z));
        }
    }
    for (id, edge) in cage.edges() {
        let [a, b] = edge.vertices();
        if on_ridge(cage.vertex(a).position()) && on_ridge(cage.vertex(b).position()) {
            builder.set_sharpness(id, Sharpness::Crease);
        }
    }
    let cage = builder.finish().cage;
    // The edge on the top between the two inner vertices at the smallest y.
    let top = pebble_level(PEBBLE_SIZE[2], PEBBLE_FACES);
    let (x1, x2) = (pebble_level(PEBBLE_SIZE[0], 1), pebble_level(PEBBLE_SIZE[0], 2));
    let y = pebble_level(PEBBLE_SIZE[1], 1);
    let edge = edge_between_places(&cage, Vec3::new(x1, y, top), Vec3::new(x2, y, top));
    cage.apply(&CageOp::SpinEdge(SpinEdgeParameters { edge }), &NoGeometry)
        .expect("the edge between two inner vertices turns")
        .cage
}

/// The height of the cage of the saddle sheet above the point (x, y) of its plane, in mm.
pub(super) fn saddle_height(x: f64, y: f64) -> f64 {
    let half = 0.5 * SADDLE_SIZE;
    SADDLE_RISE * (x / half) * (y / half)
}

/// An open cage with a boundary: a sheet of 4 × 4 faces whose heights follow the saddle z = c x y (the corners lifted
/// and lowered alternately), one inner edge turned so that two inner vertices have valence 5 and two valence 3.
pub fn saddle_cage() -> Cage {
    let op = CageOp::Plane(PlaneParameters {
        placement: Placement {
            frame: Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("an axis and a direction"),
            anchor: Anchor::Centre,
        },
        length: SADDLE_SIZE,
        width: SADDLE_SIZE,
        faces: [SADDLE_FACES; 2],
    });
    let plane = Cage::new().apply(&op, &NoGeometry).expect("a plane has a cage").cage;
    let half = 0.5 * SADDLE_SIZE;
    let mut builder = CageBuilder::new(&plane);
    for (id, vertex) in plane.vertices() {
        let p = vertex.position();
        builder.set_position(id, Vec3::new(p.x, p.y, saddle_height(p.x, p.y)));
    }
    let cage = builder.finish().cage;
    let step = SADDLE_SIZE / SADDLE_FACES as f64;
    let point = |i: f64, j: f64| {
        let (x, y) = (-half + step * i, -half + step * j);
        Vec3::new(x, y, saddle_height(x, y))
    };
    let edge = edge_between_places(&cage, point(1.0, 2.0), point(2.0, 2.0));
    cage.apply(&CageOp::SpinEdge(SpinEdgeParameters { edge }), &NoGeometry)
        .expect("an inner edge turns")
        .cage
}

/// The height of the ring `level` of the barrel above its bottom, in mm.
pub(super) fn barrel_level(level: usize) -> f64 {
    BARREL_PITCH * level as f64
}

/// An open tube of 8 × 3 faces about the z axis from z = 0 up, narrower in the middle than at its ends, open at both
/// ends: two boundary loops, no vertex of valence other than 4.
pub fn barrel_cage() -> Cage {
    let [around, along] = BARREL_FACES;
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids: Vec<CageVertexId> = Vec::new();
    for (j, radius) in BARREL_RADII.iter().enumerate() {
        for i in 0..around {
            let angle = std::f64::consts::TAU * i as f64 / around as f64;
            ids.push(builder.add_vertex(Vec3::new(radius * cos(angle), radius * sin(angle), barrel_level(j))));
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
