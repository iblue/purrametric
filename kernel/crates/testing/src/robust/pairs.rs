//! The pairs of the robust run: two faces of random families in random rigid placements, drawn from a seed and the
//! index of the pair alone, so that a pair is reproduced without the run around it; and the variants the checks
//! intersect besides it: the pair moved rigidly, its points disturbed, the pair far from the origin.
//!
//! Every pair is a file of the format of the tests of intersections ([`IntersectionFile`]), built from the same
//! data a file written by hand gives, so that a pair of a finding is written out (`--toml`) and becomes a test of the
//! repository unchanged. Each face is a rectangle in the parameter plane of its surface, the surface first in a place
//! of its own with the point over the middle of the rectangle at the origin of the world, and then moved by a random
//! rotation and a translation within [`PLACEMENT_REACH`], so that the two faces meet in most pairs and miss each
//! other in some.
//!
//! The sizes are those of small parts in millimetres, a few times the reach of the placement, so that a face reaches
//! across the other in some pairs and only touches its edge in others.

use std::f64::consts::{PI, TAU};

use pm_geometry::SurfaceEval;
use pm_numerics::{SplitMix64, StableHasher, Transform, Vec3, sin, sin_cos, sqrt};
use serde::{Deserialize, Serialize};

use crate::intersection::{
    CurveFile, FaceFile, FacingFile, FileMap, IntersectionFile, RadiusFile, SideFile, SupportFile, SurfaceFile,
};

/// How far each face is moved from its own place about the origin, per coordinate: 1 mm, a fraction of the half size
/// of the faces (2 to 8 mm), so that most pairs meet (about two thirds of them), while the random rotations still
/// leave some apart.
const PLACEMENT_REACH: f64 = 1.0;

/// How far the rigid motions of the check R3 move a pair, per coordinate: 50 mm, far beyond the size of the faces, so
/// that every coordinate of the moved pair has other bits.
const MOTION_REACH: f64 = 50.0;

/// The corner of the model space to which R5 moves a pair, per coordinate: 4·10⁵ mm, the far end of the space a part
/// may fill, where a unit in the last place is about 6·10⁻¹¹ mm.
pub(crate) const CORNER: f64 = 4.0e5;

/// The half size of a plane, the smallest and the largest: 2 to 8 mm.
const PLANE_HALF_SIZE: [f64; 2] = [2.0, 8.0];

/// The radius of a cylinder, a sphere and the base of a cone, the smallest and the largest: 1 to 5 mm.
const RADIUS: [f64; 2] = [1.0, 5.0];

/// The half height of a cylinder and the height of a cone above its base, the smallest and the largest: 1 to 6 mm.
const HEIGHT: [f64; 2] = [1.0, 6.0];

/// The span of an angle of a face (about the axis, around the tube), the smallest and the largest: from a sixth of a
/// turn to three quarters, since a sheet is narrower than a period of its surface.
const ANGLE_SPAN: [f64; 2] = [PI / 3.0, 1.5 * PI];

/// The half angle of a cone, the smallest and the largest: 0.2 to 1.2 rad, from a slender cone to a flat one.
const CONE_HALF_ANGLE: [f64; 2] = [0.2, 1.2];

/// How far a face on a cone reaches below its base towards the apex, as a fraction of the distance to the apex, the
/// smallest and the largest: up to three quarters, so that no face reaches the apex, where a sheet has no corner.
const CONE_APEX_REACH: [f64; 2] = [0.1, 0.75];

/// The latitudes a face on a sphere reaches north and south of the equator, the smallest and the largest: 0.2 to
/// 1.3 rad, short of the poles at π/2, where a sheet has no corner.
const LATITUDE: [f64; 2] = [0.2, 1.3];

/// The major radius of a torus, the smallest and the largest: 2 to 6 mm.
const TORUS_MAJOR: [f64; 2] = [2.0, 6.0];

/// The minor radius of a torus as a fraction of the major, the smallest and the largest: a ring torus (R > r).
const TORUS_MINOR_FRACTION: [f64; 2] = [0.2, 0.7];

/// The degree of the NURBS family in both directions: bicubic.
const NURBS_DEGREE: usize = 3;

/// The smallest number of control points of a NURBS per direction: one span.
const NURBS_MIN_POINTS: u64 = 4;

/// How many more control points than [`NURBS_MIN_POINTS`] a NURBS may have per direction: up to six, three spans.
const NURBS_MORE_POINTS: u64 = 3;

/// The half size of the grid of control points of a NURBS, the smallest and the largest: 2 to 6 mm.
const NURBS_HALF_SIZE: [f64; 2] = [2.0, 6.0];

/// The largest height of a control point of a NURBS above or below its grid, the smallest and the largest: 0.2 to
/// 3 mm, from a gentle wave to steep humps.
const NURBS_HEIGHT: [f64; 2] = [0.2, 3.0];

/// The angle between the normals of the supports of a blend, the smallest and the largest: 0.4 to 2.6 rad, from a
/// shallow edge to a sharp one; the band of the blend spans this angle on its cross section.
const BLEND_TURN: [f64; 2] = [0.4, 2.6];

/// The radius of a blend, the smallest and the largest: 0.5 to 3 mm.
const BLEND_RADIUS: [f64; 2] = [0.5, 3.0];

/// The length of the edge of a blend, the smallest and the largest: 4 to 12 mm.
const BLEND_LENGTH: [f64; 2] = [4.0, 12.0];

/// The radius at the end of a blend whose radius changes, as a fraction of that at its start, the smallest and the
/// largest: from half to one and a half.
const BLEND_RADIUS_CHANGE: [f64; 2] = [0.5, 1.5];

/// The streams of random numbers of a pair, one per use, so that drawing more or fewer numbers for one changes no
/// other: the pair itself, the rigid motions of R3, the disturbances of R4.
#[derive(Clone, Copy, Debug)]
enum Stream {
    Pair,
    Motions,
    Disturbances,
}

/// The generator of the stream `stream` of the pair `index` of the run with the seed `seed`.
fn numbers(seed: u64, index: usize, stream: Stream) -> SplitMix64 {
    SplitMix64::new(StableHasher::hash_one(&(seed, index as u64, stream as u64)))
}

/// A number of [`low`, `high`) for the pair `[low, high]` of a constant.
fn draw(rng: &mut SplitMix64, [low, high]: [f64; 2]) -> f64 {
    rng.between(low, high)
}

/// The family of a surface of a pair.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub enum Family {
    /// A square on a plane.
    Plane,
    /// A band of a cylinder.
    Cylinder,
    /// A band of a cone, short of its apex.
    Cone,
    /// A rectangle in longitude and latitude on a sphere, short of its poles.
    Sphere,
    /// A rectangle in both angles of a ring torus.
    Torus,
    /// A bicubic NURBS over a grid of 4 to 6 control points per direction with random heights.
    Nurbs,
    /// The band of a blend between two planes along their straight edge, of a constant or a linear radius.
    Blend,
}

impl Family {
    /// Every family, in the order of the report.
    pub const ALL: [Family; 7] = [
        Family::Plane,
        Family::Cylinder,
        Family::Cone,
        Family::Sphere,
        Family::Torus,
        Family::Nurbs,
        Family::Blend,
    ];

    /// True for the analytic families, which have a signed distance and a closed form against each other.
    pub fn is_analytic(self) -> bool {
        match self {
            Family::Plane | Family::Cylinder | Family::Cone | Family::Sphere | Family::Torus => true,
            Family::Nurbs | Family::Blend => false,
        }
    }

    /// A face of the family in its own place about the origin, its sizes drawn from `rng`.
    fn face(self, rng: &mut SplitMix64) -> FaceFile {
        let frame = |origin: [f64; 3]| (origin, [0.0, 0.0, 1.0], Some([1.0, 0.0, 0.0]));
        let facing = match rng.below(2) {
            0 => FacingFile::Outward,
            _ => FacingFile::Inward,
        };
        let angles = |rng: &mut SplitMix64| {
            let start = rng.between(0.0, TAU);
            [start, start + draw(rng, ANGLE_SPAN)]
        };
        let (surface, [u0, u1], [v0, v1]) = match self {
            Family::Plane => {
                let (origin, axis, x) = frame([0.0; 3]);
                let s = draw(rng, PLANE_HALF_SIZE);
                (SurfaceFile::Plane { origin, axis, x }, [-s, s], [-s, s])
            }
            Family::Cylinder => {
                let (origin, axis, x) = frame([0.0; 3]);
                let radius = draw(rng, RADIUS);
                let h = draw(rng, HEIGHT);
                (
                    SurfaceFile::Cylinder {
                        origin,
                        axis,
                        x,
                        radius,
                    },
                    angles(rng),
                    [-h, h],
                )
            }
            Family::Cone => {
                let (origin, axis, x) = frame([0.0; 3]);
                let radius = draw(rng, RADIUS);
                let half_angle = draw(rng, CONE_HALF_ANGLE);
                // The apex lies at v = −radius / sin α along the generator.
                let below = draw(rng, CONE_APEX_REACH) * radius / sin(half_angle);
                (
                    SurfaceFile::Cone {
                        origin,
                        axis,
                        x,
                        radius,
                        half_angle,
                    },
                    angles(rng),
                    [-below, draw(rng, HEIGHT)],
                )
            }
            Family::Sphere => {
                let (origin, axis, x) = frame([0.0; 3]);
                let radius = draw(rng, RADIUS);
                let south = draw(rng, LATITUDE);
                (
                    SurfaceFile::Sphere {
                        origin,
                        axis,
                        x,
                        radius,
                    },
                    angles(rng),
                    [-south, draw(rng, LATITUDE)],
                )
            }
            Family::Torus => {
                let (origin, axis, x) = frame([0.0; 3]);
                let major = draw(rng, TORUS_MAJOR);
                let minor = major * draw(rng, TORUS_MINOR_FRACTION);
                (
                    SurfaceFile::Torus {
                        origin,
                        axis,
                        x,
                        major,
                        minor,
                    },
                    angles(rng),
                    angles(rng),
                )
            }
            Family::Nurbs => nurbs(rng),
            Family::Blend => blend(rng),
        };
        let face = FaceFile {
            surface,
            facing,
            polygon: vec![[u0, v0], [u1, v0], [u1, v1], [u0, v1]],
            holes: Vec::new(),
        };
        // The point over the middle of the rectangle to the origin, so that the placement moves every face about the
        // origin alike: a band of a cylinder lies a radius away from the axis through the origin.
        match face.surface.build() {
            Ok(built) => {
                let middle = built.eval((u0 + u1) / 2.0, (v0 + v1) / 2.0);
                face.mapped(&mut Transform::from_translation(-middle))
            }
            Err(_) => face,
        }
    }
}

/// A bicubic NURBS of the family [`Family::Nurbs`] in its own place, with the ranges of its parameters.
fn nurbs(rng: &mut SplitMix64) -> (SurfaceFile, [f64; 2], [f64; 2]) {
    let count = (NURBS_MIN_POINTS + rng.below(NURBS_MORE_POINTS + 1)) as usize;
    let half = draw(rng, NURBS_HALF_SIZE);
    let height = draw(rng, NURBS_HEIGHT);
    let at = |k: usize| -half + 2.0 * half * k as f64 / (count - 1) as f64;
    let points = (0..count)
        .map(|i| {
            (0..count)
                .map(|j| [at(i), at(j), rng.between(-height, height)])
                .collect()
        })
        .collect();
    // Clamped and uniform: the degree plus one ends, the spans between them of unit length.
    let spans = count - NURBS_DEGREE;
    let knots: Vec<f64> = std::iter::repeat_n(0.0, NURBS_DEGREE)
        .chain((0..=spans).map(|k| k as f64))
        .chain(std::iter::repeat_n(spans as f64, NURBS_DEGREE))
        .collect();
    let end = spans as f64;
    (
        SurfaceFile::Nurbs {
            degree: [NURBS_DEGREE; 2],
            u_knots: knots.clone(),
            v_knots: knots,
            points,
            weights: Vec::new(),
            periodic: [false; 2],
        },
        [0.0, end],
        [0.0, end],
    )
}

/// A blend of the family [`Family::Blend`] in its own place, with the ranges of its parameters: along the x axis of
/// the world between the plane z = 0 (normal +z, the right support) and the plane through the x axis whose normal is
/// turned by the angle β from −y towards +z (the left support), the centre on the negative side of both, as in the
/// rounds of the edges of a box. The cross section spans β between its contact points, symmetric about v = 0.
fn blend(rng: &mut SplitMix64) -> (SurfaceFile, [f64; 2], [f64; 2]) {
    let turn = draw(rng, BLEND_TURN);
    let r = draw(rng, BLEND_RADIUS);
    let length = draw(rng, BLEND_LENGTH);
    let radius = match rng.below(2) {
        0 => RadiusFile::Constant(r),
        _ => RadiusFile::Linear([r, r * draw(rng, BLEND_RADIUS_CHANGE)]),
    };
    let (s, c) = sin_cos(turn);
    let plane = |axis: [f64; 3]| SupportFile {
        side: SideFile::Negative,
        surface: SurfaceFile::Plane {
            origin: [0.0; 3],
            axis,
            x: Some([1.0, 0.0, 0.0]),
        },
    };
    (
        SurfaceFile::Blend {
            left: Box::new(plane([0.0, -s, c])),
            right: Box::new(plane([0.0, 0.0, 1.0])),
            edge: CurveFile::Line {
                origin: [-length / 2.0, 0.0, 0.0],
                direction: [1.0, 0.0, 0.0],
            },
            radius,
            range: [0.0, length],
        },
        [0.0, length],
        [-turn / 2.0, turn / 2.0],
    )
}

/// A unit vector of a direction drawn evenly over the sphere (Archimedes: z even in [−1, 1], the longitude even).
fn direction(rng: &mut SplitMix64) -> Vec3 {
    let z = rng.between(-1.0, 1.0);
    let (s, c) = sin_cos(rng.between(0.0, TAU));
    let r = sqrt(1.0 - z * z);
    Vec3::new(r * c, r * s, z)
}

/// A rigid motion: the rotation about an axis of an even direction by an even angle, then a translation of up to
/// `reach` per coordinate. Not the even distribution over the rotations (its angles gather towards π), which no
/// check needs.
fn motion(rng: &mut SplitMix64, reach: f64) -> Transform {
    let rotation = Transform::from_rotation(direction(rng), rng.between(0.0, TAU));
    let shift = Vec3::new(
        rng.between(-reach, reach),
        rng.between(-reach, reach),
        rng.between(-reach, reach),
    );
    rotation.then(&Transform::from_translation(shift))
}

/// One pair of the robust run: its index, the families of its faces and its file.
#[derive(Clone, Debug)]
pub(crate) struct Pair {
    pub(crate) index: usize,
    pub(crate) families: [Family; 2],
    pub(crate) file: IntersectionFile,
}

impl Pair {
    /// The pair `index` of the run with the seed `seed`: two families drawn evenly, each face drawn from its family
    /// and placed by a random rigid motion within [`PLACEMENT_REACH`].
    ///
    /// # Cost
    /// A few dozen random numbers; up to 36 control points per NURBS.
    pub(crate) fn new(seed: u64, index: usize) -> Pair {
        let mut rng = numbers(seed, index, Stream::Pair);
        let families = [0, 1].map(|_| Family::ALL[rng.below(Family::ALL.len() as u64) as usize]);
        let [a, b] = families.map(|f| {
            let face = f.face(&mut rng);
            face.mapped(&mut motion(&mut rng, PLACEMENT_REACH))
        });
        Pair {
            index,
            families,
            file: IntersectionFile {
                description: format!(
                    "Pair {index} of the robust run with the seed {seed}: a face of the family {:?} against one of \
                     the family {:?}, both in random rigid placements.",
                    families[0], families[1]
                ),
                through: Vec::new(),
                touching: Vec::new(),
                known: Vec::new(),
                a,
                b,
                expect: None,
                budget: None,
            },
        }
    }

    /// The rigid motions of the check R3 of the pair `index` of the run with the seed `seed`: `count` of them, each a
    /// rotation and a translation within [`MOTION_REACH`].
    pub(crate) fn motions(seed: u64, index: usize, count: usize) -> Vec<Transform> {
        let mut rng = numbers(seed, index, Stream::Motions);
        (0..count).map(|_| motion(&mut rng, MOTION_REACH)).collect()
    }

    /// The file of the pair with every point and direction changed by `map`.
    pub(crate) fn mapped(&self, map: &mut impl FileMap) -> IntersectionFile {
        self.file.mapped(map)
    }
}

/// A disturbance of the points of a pair for the check R4: the control points of a NURBS, the origins of the
/// analytic surfaces and of the edge of a blend, each coordinate one unit in the last place up or down, or each
/// point moved by half the tolerance in a random direction or in the opposite one. The directions stay.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Disturbance {
    /// Every coordinate one unit in the last place up.
    UlpUp,
    /// Every coordinate one unit in the last place down.
    UlpDown,
    /// Every point by half the tolerance in a direction of its own.
    HalfToleranceOut,
    /// Every point by half the tolerance against the direction of [`Disturbance::HalfToleranceOut`].
    HalfToleranceBack,
}

impl Disturbance {
    /// Every disturbance, in the order of the report.
    pub const ALL: [Disturbance; 4] = [
        Disturbance::UlpUp,
        Disturbance::UlpDown,
        Disturbance::HalfToleranceOut,
        Disturbance::HalfToleranceBack,
    ];

    /// The file of `pair` disturbed, the tolerance of the intersection of its faces `tol`; the directions of the
    /// half tolerance drawn from the stream of the disturbances of the pair under the seed `seed`, the same for both
    /// signs.
    pub(crate) fn of(self, pair: &Pair, seed: u64, tol: f64) -> IntersectionFile {
        let rng = numbers(seed, pair.index, Stream::Disturbances);
        let size = tol / 2.0;
        match self {
            Disturbance::UlpUp => pair.mapped(&mut Ulps(true)),
            Disturbance::UlpDown => pair.mapped(&mut Ulps(false)),
            Disturbance::HalfToleranceOut => pair.mapped(&mut Shifts { rng, size }),
            Disturbance::HalfToleranceBack => pair.mapped(&mut Shifts { rng, size: -size }),
        }
    }
}

/// Each coordinate of each point one unit in the last place up (true) or down.
struct Ulps(bool);

impl FileMap for Ulps {
    fn point(&mut self, p: [f64; 3]) -> [f64; 3] {
        p.map(|x| if self.0 { x.next_up() } else { x.next_down() })
    }

    fn direction(&mut self, d: [f64; 3]) -> [f64; 3] {
        d
    }
}

/// Each point moved by `size` (negative: against) in a direction drawn evenly over the sphere.
struct Shifts {
    rng: SplitMix64,
    size: f64,
}

impl FileMap for Shifts {
    fn point(&mut self, p: [f64; 3]) -> [f64; 3] {
        (Vec3::from(p) + direction(&mut self.rng) * self.size).into()
    }

    fn direction(&mut self, d: [f64; 3]) -> [f64; 3] {
        d
    }
}

/// The class of a pair by the target of the time of one call of its kind: the closed forms of two analytic surfaces,
/// an analytic surface against a NURBS or against a blend, and two surfaces of neither kind on the general way.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Class {
    /// Two analytic surfaces: reported, expected under 0.2 ms.
    ClosedForm,
    /// An analytic surface against a NURBS: under 5 ms.
    ImplicitNurbs,
    /// An analytic surface against a blend: under 10 ms.
    ImplicitBlend,
    /// Two surfaces of neither kind: under 20 ms.
    General,
}

/// The target of one call of the closed forms of two analytic surfaces, in nanoseconds: 0.2 ms, the time expected of
/// a formula and a few evaluations.
const CLOSED_FORM_TARGET: u64 = 200_000;

/// The target of one call of an analytic surface against a NURBS, in nanoseconds: 5 ms.
const IMPLICIT_NURBS_TARGET: u64 = 5_000_000;

/// The target of one call of an analytic surface against a blend, in nanoseconds: 10 ms, a blend costs more per
/// evaluation than a NURBS.
const IMPLICIT_BLEND_TARGET: u64 = 10_000_000;

impl Class {
    /// Every class, in the order of the report.
    pub const ALL: [Class; 4] = [
        Class::ClosedForm,
        Class::ImplicitNurbs,
        Class::ImplicitBlend,
        Class::General,
    ];

    /// The class of a pair of the families `families`.
    pub fn of(families: [Family; 2]) -> Class {
        match families.map(Family::is_analytic) {
            [true, true] => Class::ClosedForm,
            [true, false] | [false, true] if families.contains(&Family::Blend) => Class::ImplicitBlend,
            [true, false] | [false, true] => Class::ImplicitNurbs,
            [false, false] => Class::General,
        }
    }

    /// The target of the time of one call of the class, in nanoseconds; the general one is that of every call of two
    /// surfaces ([`crate::SURFACE_SURFACE_TARGET`]).
    pub fn target(self) -> u64 {
        match self {
            Class::ClosedForm => CLOSED_FORM_TARGET,
            Class::ImplicitNurbs => IMPLICIT_NURBS_TARGET,
            Class::ImplicitBlend => IMPLICIT_BLEND_TARGET,
            Class::General => crate::SURFACE_SURFACE_TARGET,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::IntersectionTest;
    use crate::intersection::built;

    #[test]
    fn a_pair_is_the_same_from_its_seed_and_index_alone() {
        let (a, b) = (Pair::new(7, 3), Pair::new(7, 3));
        assert_eq!(format!("{:?}", a.file), format!("{:?}", b.file));
        assert_ne!(format!("{:?}", a.file), format!("{:?}", Pair::new(7, 4).file));
        assert_ne!(format!("{:?}", a.file), format!("{:?}", Pair::new(8, 3).file));
        assert_eq!(Pair::motions(7, 3, 2).len(), 2);
        let [m, n] = [Pair::motions(7, 3, 1), Pair::motions(7, 3, 2)].map(|m| m[0].apply_point(Vec3::X));
        assert!(m.coincides(n, 0.0));
    }

    #[test]
    fn every_family_builds_its_sheet() {
        let mut seen = std::collections::BTreeSet::new();
        for index in 0..60 {
            let pair = Pair::new(1, index);
            seen.extend(pair.families);
            let test = IntersectionTest::generated(format!("robust/{index}"), pair.file.clone());
            let built = built(&test);
            assert!(built.is_ok(), "pair {index} of {:?}: {:?}", pair.families, built.err());
        }
        assert_eq!(seen.len(), Family::ALL.len(), "60 pairs draw every family");
    }

    #[test]
    fn the_file_of_a_pair_reads_back_as_the_same_pair() {
        for index in 0..20 {
            let test = IntersectionTest::generated(format!("robust/{index}"), Pair::new(2, index).file);
            let text = test.text().expect("writes");
            let read = IntersectionTest::generated(
                "read".to_string(),
                toml::from_str(&text).unwrap_or_else(|e| panic!("reads back: {e}\n{text}")),
            );
            assert_eq!(read.text().expect("writes"), text);
        }
    }

    #[test]
    fn a_disturbance_moves_the_points_by_its_size() {
        let pair = Pair::new(3, 0);
        let point = |file: &IntersectionFile| match &file.a.surface {
            SurfaceFile::Plane { origin, .. }
            | SurfaceFile::Cylinder { origin, .. }
            | SurfaceFile::Cone { origin, .. }
            | SurfaceFile::Sphere { origin, .. }
            | SurfaceFile::Torus { origin, .. } => Vec3::from(*origin),
            SurfaceFile::Nurbs { points, .. } => Vec3::from(points[0][0]),
            SurfaceFile::Blend {
                edge: CurveFile::Line { origin, .. },
                ..
            } => Vec3::from(*origin),
            other => panic!("not a family of the run: {other:?}"),
        };
        let p = point(&pair.file);
        let tol = 1e-5;
        let out = point(&Disturbance::HalfToleranceOut.of(&pair, 3, tol));
        let back = point(&Disturbance::HalfToleranceBack.of(&pair, 3, tol));
        assert!(((out - p).length() - tol / 2.0).abs() < 1e-12);
        assert!((out - p + (back - p)).length() < 1e-12, "back is opposite to out");
        let up = point(&Disturbance::UlpUp.of(&pair, 3, tol));
        assert_eq!(up.x, p.x.next_up());
        let down = point(&Disturbance::UlpDown.of(&pair, 3, tol));
        assert_eq!(down.x, p.x.next_down());
    }

    #[test]
    fn a_rigid_motion_keeps_distances() {
        let mut rng = SplitMix64::new(5);
        let m = motion(&mut rng, MOTION_REACH);
        let (p, q) = (Vec3::new(1.0, 2.0, 3.0), Vec3::new(-4.0, 0.5, 2.0));
        let d = (m.apply_point(p) - m.apply_point(q)).length();
        assert!((d - (p - q).length()).abs() < 1e-12);
        assert!((direction(&mut rng).length() - 1.0).abs() < 1e-15);
        assert!(m.inverse().apply_point(m.apply_point(p)).coincides(p, 1e-12));
    }

    #[test]
    fn the_class_follows_the_families() {
        assert_eq!(Class::of([Family::Plane, Family::Torus]), Class::ClosedForm);
        assert_eq!(Class::of([Family::Nurbs, Family::Cone]), Class::ImplicitNurbs);
        assert_eq!(Class::of([Family::Sphere, Family::Blend]), Class::ImplicitBlend);
        assert_eq!(Class::of([Family::Blend, Family::Nurbs]), Class::General);
        assert!(Class::ALL.windows(2).all(|w| w[0].target() < w[1].target()));
    }
}
