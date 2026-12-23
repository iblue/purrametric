//! The pairs an import asks: two surfaces without faces, over the region about an edge of the file, with the vertices
//! of the edge as the points the intersection runs through and their distance from the surfaces as the tolerance
//! (the linear resolution here: the vertices lie on both surfaces). Each is a pair of a part of the library of real
//! parts whose reference could not be read: the edge is a side of a round, a rational surface of degree (3, 2), along
//! which the round meets the cylinder or torus beside it. In three of the four the round runs out in a pole of its
//! patch, one of the two vertices.
//!
//! The round of the file is a fit: along the edge its side lies on the surface beside it at a few places only, and
//! between them up to 2 · 10⁻³ beside it, 20 to 220 of the tolerances asked, now on one side and now on the other (2
//! to 14 crossings per edge, the normals 10⁻³ of a radian apart). At the tolerance asked the surfaces do not touch
//! along the edge: they cross in short shallow arcs between those places and are apart between the arcs, and there
//! is no branch between the two vertices. One tangential branch is the answer only at a tolerance of the distance of
//! the fit. The import takes a branch between the vertices where there is one and keeps the curve of the file where
//! there is none, so the answer serves it; an abort does not. What the search gives today is pieces of those arcs
//! with undecided regions at the places where the rim crosses and at the pole, or a failure, after a second or
//! more. The tests hold what must hold of any answer: the search ends, and what it gives lies on both surfaces.
//!
//! The regions of the fixtures are those the import asked before the box of an edge stayed within the range the
//! definition of a surface gives ([`crate::GeometricAlgorithmsCurve::uv_box_on`]): about the pole they reach beyond
//! the knots of the round by its whole width, onto its continuation, and the touch then runs along the last knot line
//! inside the range.

#![allow(
    clippy::approx_constant,
    reason = "the numbers are those of the files, written to fifteen digits: a knot of 3.14159265358979 is that \
              knot, and the constant of the language would be another surface"
)]

use std::sync::Arc;

use pm_geometry::{CurveEval, Cylinder, Frame, KnotVector, NurbsSurface, PCurveEval, Surface, SurfaceEval, Torus};
use pm_numerics::{Box2, Box3, Vec2, Vec3};

use crate::{GeometricAlgorithmsSurface, Hints, SearchRegion, SurfaceIntersection};

/// A pair as an import asks it: both surfaces, the region, the points through and the tolerance.
type Pair = (Surface, Surface, SearchRegion, Hints, f64);

/// A pair with the number of its part.
type NamedPair = (&'static str, fn() -> Pair);

/// The four pairs by the number of their part.
const PAIRS: [NamedPair; 4] = [
    ("00018485", pair_00018485),
    ("00459992", pair_00459992),
    ("00806958", pair_00806958),
    ("00851599", pair_00851599),
];

/// At how many places along a branch it is measured against both surfaces: 9, its ends and seven between.
const SAMPLES: usize = 9;

/// A torus or cylinder against a round: over this region the search aborted where a branch ended at a junction
/// beside the zone of touch of its guide.
fn pair_00018485() -> Pair {
    let a = Surface::Torus(Torus::new(
        Frame::new(
            Vec3::new(-38.1, 0.0, 17.78),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        )
        .expect("not parallel"),
        36.83,
        5.08,
    ));
    let b = {
        let u = Arc::new(
            KnotVector::new(
                3,
                vec![
                    1.19262238973405e-17,
                    1.19262238973405e-17,
                    1.19262238973405e-17,
                    1.19262238973405e-17,
                    0.00555797865448286,
                    0.0111159573089657,
                    0.0166739359634485,
                    0.0222319146179314,
                    0.0222319146179314,
                    0.0222319146179314,
                    0.0222319146179314,
                ],
                false,
            )
            .expect("valid knots"),
        );
        let v = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(-16.9653721643839, -30.162499999999998, 12.7),
            Vec3::new(-16.9653721643839, -31.75, 12.7),
            Vec3::new(-16.9653721643839, -31.75, 11.1125),
            Vec3::new(-18.698948120696, -30.3729802533219, 12.7),
            Vec3::new(-18.5911691753781, -31.749999999991203, 12.5026056112514),
            Vec3::new(-18.8464299878076, -31.75, 11.112500003751),
            Vec3::new(-22.160719158825703, -30.7838359432015, 13.081154603636499),
            Vec3::new(-22.02403759085, -31.750000000005002, 12.5890420505212),
            Vec3::new(-22.5168991298749, -31.75, 11.6127654155315),
            Vec3::new(-27.472035757098798, -31.313068188405097, 14.333324965659099),
            Vec3::new(-27.5056441690999, -31.749999999994802, 13.816903064913099),
            Vec3::new(-27.8879534344102, -31.75, 13.2562390178967),
            Vec3::new(-32.7708894504592, -31.666501839649502, 15.9665773408585),
            Vec3::new(-32.836204024351204, -31.7500000000153, 15.656496984752799),
            Vec3::new(-33.0370414510791, -31.75, 15.399882759742),
            Vec3::new(-36.335161856444195, -31.75, 17.1794119403228),
            Vec3::new(-36.379282808103405, -31.749999999967997, 17.0855700551444),
            Vec3::new(-36.4234037640478, -31.75, 16.9917281716752),
            Vec3::new(-38.1, -31.75, 17.78),
            Vec3::new(-38.1, -31.75, 17.78),
            Vec3::new(-38.1, -31.75, 17.78),
        ];
        let weights = vec![
            1.0,
            0.707106781186548,
            1.0,
            1.0,
            0.753983006131274,
            1.0,
            1.0,
            0.836404265494326,
            1.0,
            1.0,
            0.929652520920083,
            1.0,
            1.0,
            0.986970377851517,
            1.0,
            1.0,
            0.999999999999794,
            1.0,
            1.0,
            1.0,
            1.0,
        ];
        Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")))
    };
    let region = SearchRegion {
        uv_a: Box2::new(
            Vec2::new(4.712074019754768, 3.1396241496527852),
            Vec2::new(5.323894303719943, 4.714357484321694),
        ),
        uv_b: Box2::new(
            Vec2::new(-1.0609015111525165e-5, -1.0000408068551296),
            Vec2::new(0.0222319146179314, 1.0040728504598742),
        ),
        space: Box3::new(
            Vec3::new(-38.11001, -31.76001, 12.68999),
            Vec3::new(-16.9553621643839, -30.152489999999997, 17.790010000000002),
        ),
    };
    let hints = Hints {
        through: vec![
            Vec3::new(-16.9653721643839, -30.162499999999998, 12.7),
            Vec3::new(-38.1, -31.75, 17.78),
        ],
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    (a, b, region, hints, 1.0000000025680493e-5)
}

/// A torus or cylinder against a round: over this region the search aborted where a branch ended at a junction
/// beside the zone of touch of its guide.
fn pair_00459992() -> Pair {
    let a = Surface::Cylinder(Cylinder::new(
        Frame::new(
            Vec3::new(0.0, 1.46957615897682e-15, 24.0),
            Vec3::new(0.0, 0.0, -1.0),
            Vec3::new(-1.0, 0.0, 0.0),
        )
        .expect("not parallel"),
        24.0,
    ));
    let b = {
        let u = Arc::new(
            KnotVector::new(
                3,
                vec![
                    8.67361737988404e-19,
                    8.67361737988404e-19,
                    8.67361737988404e-19,
                    8.67361737988404e-19,
                    0.00221922120123036,
                    0.00443844240246072,
                    0.00887688480492144,
                    0.0133153272073822,
                    0.0155345484086125,
                    0.0177537696098429,
                    0.0221922120123036,
                    0.0266306544147643,
                    0.031069096817225,
                    0.0355075392196857,
                    0.0355075392196857,
                    0.0355075392196857,
                    0.0355075392196857,
                ],
                false,
            )
            .expect("valid knots"),
        );
        let v = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(9.31034482758621, 22.1205216753909, -5.0),
            Vec3::new(6.25, 23.4085955307126, -5.0),
            Vec3::new(6.25, 26.7289636910974, -5.0),
            Vec3::new(9.31034482665298, 22.1205216757837, -4.248955807282639),
            Vec3::new(6.24999999908782, 23.4085955309444, -4.489455808818709),
            Vec3::new(6.25, 26.7289636915677, -4.5827532262677),
            Vec3::new(9.18855983485889, 22.1724158537429, -2.77795683129109),
            Vec3::new(6.129796152182959, 23.4394978403441, -3.48450819692106),
            Vec3::new(6.1682461851543495, 26.791669156608002, -3.76553157293969),
            Vec3::new(8.46609219378357, 22.4656817791427, 0.079017443076061),
            Vec3::new(5.43235634934155, 23.6065254875477, -1.58611886149009),
            Vec3::new(5.68325633395361, 27.1460321497963, -2.17832364273541),
            Vec3::new(6.75051726299813, 23.0834321913299, 3.1529583167389),
            Vec3::new(3.84608204921342, 23.9026153427098, 0.227752440115484),
            Vec3::new(4.53159723667803, 27.892480564524, -0.470578712922876),
            Vec3::new(4.20774653584414, 23.6786430951667, 5.22677105303924),
            Vec3::new(2.08535999498936, 24.0082753214435, 1.0012290081273298),
            Vec3::new(2.8246446652724804, 28.611693739993, 0.681539473910693),
            Vec3::new(1.84613336011264, 23.9516654603429, 6.10121292279216),
            Vec3::new(0.850946280973656, 24.0045609198112, 1.22177065032762),
            Vec3::new(1.23930248711189, 28.941595764581, 1.16734051266231),
            Vec3::new(-0.5976751747194821, 24.048810335787202, 6.39892084736955),
            Vec3::new(-0.27579235031441496, 23.9942082182307, 1.27567189362414),
            Vec3::new(-0.40121713117957597, 29.0589791557429, 1.3327338040941898),
            Vec3::new(-3.68378157170339, 23.8023405654412, 5.6535259369034705),
            Vec3::new(-1.6936453485171699, 24.028316411069202, 1.1638982876917),
            Vec3::new(-2.4729089254259002, 28.7611615165749, 0.918625520501925),
            Vec3::new(-6.75121361915949, 23.0834628079859, 3.15495727843588),
            Vec3::new(-3.84609877537593, 23.9041602242349, 0.231326031717842),
            Vec3::new(-4.5320646981322295, 27.8925175596492, -0.46946817864673396),
            Vec3::new(-8.80770830328999, 22.3413832205846, -0.538689530381074),
            Vec3::new(-5.7330990733365095, 23.5484814208484, -1.93046504832543),
            Vec3::new(-5.9125819625384395, 26.995838058207998, -2.5214941835450397),
            Vec3::new(-9.31034482656472, 22.1205216758208, -3.49759236141285),
            Vec3::new(-6.249999998997761, 23.4085955309847, -3.9786945959957403),
            Vec3::new(-6.25, 26.7289636916134, -4.1653290896738095),
            Vec3::new(-9.31034482758621, 22.1205216753909, -5.0),
            Vec3::new(-6.25, 23.4085955307126, -5.0),
            Vec3::new(-6.25, 26.7289636910973, -5.0),
        ];
        let weights = vec![
            1.0,
            0.83304592745021,
            1.0,
            1.0,
            0.833045927426654,
            1.0,
            1.0,
            0.829973422480179,
            1.0,
            1.0,
            0.812323305040765,
            1.0,
            1.0,
            0.773284556368771,
            1.0,
            1.0,
            0.731215226568719,
            1.0,
            1.0,
            0.710797429131903,
            1.0,
            1.0,
            0.703357304859469,
            1.0,
            1.0,
            0.722401798806643,
            1.0,
            1.0,
            0.773316531048437,
            1.0,
            1.0,
            0.820133405584817,
            1.0,
            1.0,
            0.833045927424606,
            1.0,
            1.0,
            0.833045927450209,
            1.0,
        ];
        Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")))
    };
    let region = SearchRegion {
        uv_a: Box2::new(
            Vec2::new(1.171993886680399, 17.739989704691773),
            Vec2::new(1.9695987669093944, 29.01),
        ),
        uv_b: Box2::new(
            Vec2::new(-1.2066727852122172e-5, 0.0),
            Vec2::new(0.03551960594753802, 0.0024317620391846187),
        ),
        space: Box3::new(
            Vec3::new(-9.32035482758621, 22.1105116753909, -5.010009999999999),
            Vec3::new(9.32035482758621, 24.010853615054952, 6.261735308613892),
        ),
    };
    let hints = Hints {
        through: vec![
            Vec3::new(9.31034482758621, 22.1205216753909, -5.0),
            Vec3::new(-9.31034482758621, 22.1205216753909, -5.0),
        ],
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    (a, b, region, hints, 1.0000000001776358e-5)
}

/// A torus or cylinder against a round: over this region the search aborted where the end fixed for a zone of
/// touch did not lie ahead of the guide.
fn pair_00806958() -> Pair {
    let a = Surface::Cylinder(Cylinder::new(
        Frame::new(
            Vec3::new(-13.0, 14.0, 0.5),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 0.0, -1.0),
        )
        .expect("not parallel"),
        1.0,
    ));
    let b = {
        let u = Arc::new(
            KnotVector::new(
                3,
                vec![
                    3.14159265358979,
                    3.14159265358979,
                    3.14159265358979,
                    3.14159265358979,
                    3.53429173528852,
                    3.92699081698724,
                    4.71238898038469,
                    4.71238898038469,
                    4.71238898038469,
                    4.71238898038469,
                ],
                false,
            )
            .expect("valid knots"),
        );
        let v = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(-11.700000000000001, -14.0, 0.5),
            Vec3::new(-12.0, -14.0, 0.5),
            Vec3::new(-12.0, -13.700000000000001, 0.5),
            Vec3::new(-11.700000000019301, -14.0, 0.630899719718063),
            Vec3::new(-11.9999999997824, -13.9999999997827, 0.591629656628372),
            Vec3::new(-12.0, -13.7000000000193, 0.630899719718063),
            Vec3::new(-11.7677761096091, -14.0521354689368, 0.8924717757610899),
            Vec3::new(-12.0121958335904, -14.012195833590301, 0.767533293377617),
            Vec3::new(-12.052135468936799, -13.7677761096091, 0.8924717757610899),
            Vec3::new(-12.152772313798598, -14.3482863952257, 1.33730914067913),
            Vec3::new(-12.2207361670973, -14.2207361670973, 1.23787911711373),
            Vec3::new(-12.3482863952257, -14.152772313798598, 1.33730914067913),
            Vec3::new(-12.659660762297401, -14.7382005863823, 1.5),
            Vec3::new(-12.6989306297982, -14.698930629798399, 1.49999999995779),
            Vec3::new(-12.7382005863823, -14.659660762297401, 1.5),
            Vec3::new(-13.0, -15.0, 1.5),
            Vec3::new(-13.0, -15.0, 1.5),
            Vec3::new(-13.0, -15.0, 1.5),
        ];
        let weights = vec![
            1.0,
            0.707106781186548,
            1.0,
            1.0,
            0.707106781260106,
            1.0,
            1.0,
            0.746332197603168,
            1.0,
            1.0,
            0.911046408252733,
            1.0,
            1.0,
            0.999999999986774,
            1.0,
            1.0,
            1.0,
            1.0,
        ];
        Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")))
    };
    let region = SearchRegion {
        uv_a: Box2::new(
            Vec2::new(1.5607963267948968, 27.69),
            Vec2::new(3.151592653589793, 29.01),
        ),
        uv_b: Box2::new(
            Vec2::new(3.1315926555616813, -2.6217916726523072e-11),
            Vec2::new(4.71238898038469, 2.000000000209951),
        ),
        space: Box3::new(
            Vec3::new(-13.01, -15.01, 0.49),
            Vec3::new(-11.99, -13.690000000000001, 1.5100000000000002),
        ),
    };
    let hints = Hints {
        through: vec![Vec3::new(-13.0, -15.0, 1.5), Vec3::new(-12.0, -13.700000000000001, 0.5)],
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    (a, b, region, hints, 1.0000000001777225e-5)
}

/// A torus or cylinder against a round: over this region the search aborted where the end fixed for a zone of
/// touch did not lie ahead of the guide.
fn pair_00851599() -> Pair {
    let a = Surface::Torus(Torus::new(
        Frame::new(
            Vec3::new(25.9807336657471, -4.0, 15.0666419205577),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(0.0, 0.0, -1.0),
        )
        .expect("not parallel"),
        19.0,
        3.0,
    ));
    let b = {
        let u = Arc::new(
            KnotVector::new(
                3,
                vec![
                    3.29597460435593e-17,
                    3.29597460435593e-17,
                    3.29597460435593e-17,
                    3.29597460435593e-17,
                    0.00106728720369005,
                    0.00213457440738007,
                    0.0042691488147601,
                    0.0042691488147601,
                    0.0042691488147601,
                    0.0042691488147601,
                ],
                false,
            )
            .expect("valid knots"),
        );
        let v = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(36.8005480484484, -5.99676543242945, 0.115153637918732),
            Vec3::new(36.7577335081915, -6.9701308107067295, 0.139872624261243),
            Vec3::new(36.269484042370905, -6.99514814864417, -0.703258957818618),
            Vec3::new(36.4070538818961, -5.97830324298734, 0.34233760090223997),
            Vec3::new(36.2641831129962, -6.87207074948176, 0.419827247829842),
            Vec3::new(35.866521697858104, -6.967454915106919, -0.38547007660420496),
            Vec3::new(35.5958203272475, -5.792515669054421, 0.668057159873834),
            Vec3::new(35.3627947940358, -6.47051520192501, 0.7358242846225781),
            Vec3::new(35.070850583092295, -6.68877348056983, 0.118792464147346),
            Vec3::new(34.0138707634505, -5.1077489786732295, 0.8788706392930821),
            Vec3::new(33.8615497634931, -5.44080617706061, 0.8525202285891911),
            Vec3::new(33.6421854275445, -5.66162348181705, 0.645924066650194),
            Vec3::new(32.9617102352018, -4.43966129295843, 0.6529340239143769),
            Vec3::new(32.8823956798074, -4.54957663741346, 0.6187106267484049),
            Vec3::new(32.8030810809726, -4.6594919394370296, 0.584487210811279),
            Vec3::new(32.3196398620909, -4.0, 0.375887405082528),
            Vec3::new(32.3196398620909, -4.0, 0.375887405082528),
            Vec3::new(32.3196398620909, -4.0, 0.375887405082528),
        ];
        let weights = vec![
            1.0,
            0.716136124726148,
            1.0,
            1.0,
            0.74348434021114,
            1.0,
            1.0,
            0.817558934884634,
            1.0,
            1.0,
            0.954330466132611,
            1.0,
            1.0,
            0.999999999996919,
            1.0,
            1.0,
            1.0,
            1.0,
        ];
        Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")))
    };
    let region = SearchRegion {
        uv_a: Box2::new(
            Vec2::new(0.40672943951086027, 1.6243439201040724),
            Vec2::new(0.5787063150943396, 3.1449259869231265),
        ),
        uv_b: Box2::new(
            Vec2::new(-8.431436771258344e-6, -0.0011774946658436036),
            Vec2::new(0.0042691488147601, 2.0007828826380107),
        ),
        space: Box3::new(
            Vec3::new(32.3096298620909, -7.00515814864417, -0.713268957818611),
            Vec3::new(36.27949404237091, -3.98999, 0.6330381162640136),
        ),
    };
    let hints = Hints {
        through: vec![
            Vec3::new(36.269484042370905, -6.99514814864417, -0.703258957818615),
            Vec3::new(32.3196398620909, -4.0, 0.375887405082526),
        ],
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    (a, b, region, hints, 1.0000000002997603e-5)
}

/// A cylinder against a round without a pole, over the region the import asks with the box of the edge kept within
/// the knots of the round: the touch runs along the side v = 0 of the round, a rim of the range.
fn pair_00822892() -> Pair {
    let a = Surface::Cylinder(Cylinder::new(
        Frame::new(
            Vec3::new(0.0, 0.0, -43.963222414255206),
            Vec3::new(0.0, 0.0, 1.0),
            Vec3::new(1.0, 0.0, 0.0),
        )
        .expect("not parallel"),
        12.5,
    ));
    let b = {
        let u = Arc::new(
            KnotVector::new(
                3,
                vec![
                    0.0438358825856935,
                    0.0438358825856935,
                    0.0438358825856935,
                    0.0438358825856935,
                    0.0469360169228295,
                    0.0500361512599655,
                    0.0531362855971015,
                    0.0562364199342376,
                    0.0593365542713736,
                    0.0624366886085096,
                    0.0655368229456456,
                    0.0686369572827816,
                    0.0686369572827816,
                    0.0686369572827816,
                    0.0686369572827816,
                ],
                false,
            )
            .expect("valid knots"),
        );
        let v = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(6.676248285814831, -10.5677674475811, -2.48086778181548),
            Vec3::new(5.0530879701294, -11.593208377176701, -1.74143645864531),
            Vec3::new(4.67337380007038, -13.5458535222458, -1.21614484564796),
            Vec3::new(6.45118693263772, -10.709951260841999, -3.44857964758156),
            Vec3::new(4.91571837378815, -11.631809358024201, -2.52081494535623),
            Vec3::new(4.51583085258387, -13.486196847956599, -1.85720977240459),
            Vec3::new(5.799366815845939, -11.105032993475099, -5.25333090870565),
            Vec3::new(4.41809306386663, -11.809170638443, -3.93591350939701),
            Vec3::new(4.05955677121399, -13.5313581744201, -2.967191277067),
            Vec3::new(4.21675654990079, -11.820387017903, -7.2556954637054),
            Vec3::new(3.1381323622461497, -12.1787792428394, -5.38732696678179),
            Vec3::new(2.95172958489797, -13.8914769271889, -4.08692550709397),
            Vec3::new(2.21289128326517, -12.3666606471041, -8.45039102511712),
            Vec3::new(1.60611932305029, -12.440926515184, -6.18860279106733),
            Vec3::new(1.54902389829415, -14.2304422620262, -4.720243371803781),
            Vec3::new(-0.008503414160190102, -12.5671588110337, -8.84563178669529),
            Vec3::new(-0.00612924215667091, -12.529908951328101, -6.44106171758654),
            Vec3::new(-0.00595238991365547, -14.3623623807923, -4.9248025787338),
            Vec3::new(-2.22090974393472, -12.3646923307678, -8.446278636619391),
            Vec3::new(-1.61213905534712, -12.4400249450003, -6.18590171302162),
            Vec3::new(-1.55463682075674, -14.2291914755011, -4.7180780572722),
            Vec3::new(-4.22061696995703, -11.8188790087846, -7.25216394165478),
            Vec3::new(-3.14128705726621, -12.177972975201099, -5.3848451751661495),
            Vec3::new(-2.9544318789586397, -13.890567793049, -4.08505432400001),
            Vec3::new(-5.79973899038188, -11.1046485701451, -5.25033596137916),
            Vec3::new(-4.4182727159782695, -11.809074365572501, -3.93348706443147),
            Vec3::new(-4.05981729331003, -13.5316004450625, -2.96519446740625),
            Vec3::new(-6.4500678058664, -10.710663708894101, -3.45365148134559),
            Vec3::new(-4.9150635102162195, -11.6319844506412, -2.5248916139335904),
            Vec3::new(-4.51504746401433, -13.4858447227298, -1.8605924823103699),
            Vec3::new(-6.67642965010692, -10.5676528674618, -2.4800878531006396),
            Vec3::new(-5.05319907710876, -11.593177159605599, -1.74080593811829),
            Vec3::new(-4.67350075507484, -13.5459016184384, -1.21562816932604),
        ];
        let weights = vec![
            1.0,
            0.924770095866934,
            1.0,
            1.0,
            0.928265141460734,
            1.0,
            1.0,
            0.928999105211984,
            1.0,
            1.0,
            0.91855360102847,
            1.0,
            1.0,
            0.907510126080456,
            1.0,
            1.0,
            0.90303565071868,
            1.0,
            1.0,
            0.907551730502869,
            1.0,
            1.0,
            0.91858214803264,
            1.0,
            1.0,
            0.928986157375539,
            1.0,
            1.0,
            0.928284938086134,
            1.0,
            1.0,
            0.924767278437449,
            1.0,
        ];
        Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")))
    };
    let region = SearchRegion {
        uv_a: Box2::new(
            Vec2::new(4.151233686188305, 35.24001847674491),
            Vec2::new(5.273544274581477, 41.355188425522506),
        ),
        uv_b: Box2::new(
            Vec2::new(0.04396883478662349, -0.0002762933484315839),
            Vec2::new(0.06850398787514228, 0.0029619831447423887),
        ),
        space: Box3::new(
            Vec3::new(-6.6535998651435095, -12.510167842554965, -8.723572170562344),
            Vec3::new(6.65359986514775, -10.578319127095801, -2.6080239887327),
        ),
    };
    let hints = Hints {
        through: vec![
            Vec3::new(6.64358986514775, -10.5883291270958, -2.6180339887326998),
            Vec3::new(-6.64358986514351, -10.5883291270985, -2.6180339887501),
        ],
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    (a, b, region, hints, 1.9105929911949087e-5)
}

/// The pair over the region the import asks: on the round, the range of its knots, beyond which it has no points of
/// its own.
fn within_the_knots((a, b, region, hints, tol): Pair) -> Pair {
    let Surface::Nurbs(round) = &b else {
        panic!("the second surface of every pair is its round");
    };
    let region = SearchRegion {
        uv_b: region.uv_b.intersection(&round.knot_range()),
        ..region
    };
    (a, b, region, hints, tol)
}

/// Asks the pair and checks what must hold of any answer: every branch lies on both surfaces within the tolerance
/// and its own deviation at [`SAMPLES`] places, at the places its curves in their parameter planes give, and every
/// point given by a hint lies at that hint.
///
/// At the places of its own curves, not at the nearest point of each surface: a region may reach onto the
/// continuation of a surface beyond its knots, where a branch lies on the surface as the search follows it, and the
/// nearest point is sought on the surface within its knots.
fn asked((a, b, region, hints, tol): Pair, name: &str) {
    let Ok(x) = a.intersect(&b, &region, &hints, tol) else {
        // A failure the caller meets by keeping the curve it has.
        return;
    };
    sound(&x, (&a, &b), &hints, tol, name);
}

/// What must hold of any answer `x` to a pair, see [`asked`].
fn sound(x: &SurfaceIntersection, (a, b): (&Surface, &Surface), hints: &Hints, tol: f64, name: &str) {
    for branch in &x.branches {
        for k in 0..SAMPLES {
            let t = branch.t0 + (branch.t1 - branch.t0) * (k as f64 / (SAMPLES - 1) as f64);
            let p = branch.curve.eval(t);
            let off = [(a, &branch.pcurve_a), (b, &branch.pcurve_b)].map(|(s, pcurve)| {
                let uv = pcurve.eval(t);
                s.eval(uv.x, uv.y).dist(p)
            });
            let bound = tol + branch.deviation;
            assert!(
                off[0] <= bound && off[1] <= bound,
                "{name}: a branch {off:?} off the surfaces at t = {t}"
            );
        }
    }
    for point in &x.points {
        if let Some(hint) = point.hint {
            let off = point.position.dist(hints.through[hint]);
            assert!(off <= tol, "{name}: the point of hint {hint} lies {off} off it");
        }
    }
}

/// What the import asks of these pairs: what runs through the two vertices of the edge
/// ([`GeometricAlgorithmsSurface::intersect_through`]). No piece of the region is searched, what comes back lies on
/// both surfaces, and no branch runs from one vertex to the other: the edge keeps the curve of its file, as after
/// the search of the whole region, which took a second and more per pair to say so.
#[test]
fn what_runs_through_the_vertices_of_the_side_of_a_fitted_round_is_answered_without_a_search_of_the_region() {
    use crate::BranchEnds;
    use crate::lying_tests::costed;
    for (name, pair) in PAIRS {
        let (a, b, region, hints, tol) = within_the_knots(pair());
        let (answer, cost) = costed(|| a.intersect_through(&b, &region, &hints, tol));
        assert_eq!(cost.subdivision_pairs, 0, "{name}: nothing of the region is searched");
        let x = match answer {
            Ok(x) => x,
            Err(e) => {
                // A failure the caller meets by keeping the curve it has.
                println!("{name}: {:.1} ms, {e:?}", cost.ms);
                continue;
            }
        };
        sound(&x, (&a, &b), &hints, tol, name);
        let hint = |p: usize| x.points[p].hint;
        let joined = x
            .branches
            .iter()
            .any(|branch| matches!(branch.ends, BranchEnds::Open(s, e) if hint(s).is_some() && hint(e).is_some() && hint(s) != hint(e)));
        assert!(!joined, "{name}: no branch from one vertex to the other");
    }
}

#[test]
fn the_touch_of_a_round_along_its_side_is_answered_over_the_range_of_its_knots() {
    pm_trace::map_parallel(&PAIRS, pm_trace::threads(), |_, &(name, pair)| {
        asked(within_the_knots(pair()), name);
    });
}

/// Over the regions the import asked before, with the touch along a knot line inside the range: the search ends
/// there too. A branch whose pieces end before its guide does (no exact point is found behind its seed) has no zone
/// of touch at that end, and ends at a junction there as it is; before, it got the zone of its guide, which lay
/// elsewhere, and ending it at the junction aborted.
#[test]
fn the_touch_of_a_round_along_its_side_is_answered_over_its_continuation_too() {
    pm_trace::map_parallel(&PAIRS, pm_trace::threads(), |_, &(name, pair)| asked(pair(), name));
}

/// Two pipe bends of one tube radius whose centre circles cross in two points 11.8 apart, over a whole turn of both:
/// about each of the two points the tubes meet like two equal cylinders with crossing axes, in two branches that
/// cross where the tubes touch, above and below. The edge of the file runs from the inner equator of one bend to
/// one of those crossings; over a whole turn the search follows all the branches around both tori.
fn pipe_bends() -> Pair {
    let frame = |origin: Vec3| Frame::new(origin, -Vec3::Y, -Vec3::Z).expect("not parallel");
    let a = Surface::Torus(Torus::new(
        frame(Vec3::new(228.6, -127.0, 296.996651963108)),
        152.4,
        25.4,
    ));
    let b = Surface::Torus(Torus::new(frame(Vec3::new(457.2, -127.0, 457.2)), 127.0, 25.4));
    let turn = Box2::new(
        Vec2::new(0.0, 0.0),
        Vec2::new(std::f64::consts::TAU, std::f64::consts::TAU),
    );
    let region = SearchRegion {
        uv_a: turn,
        uv_b: turn,
        space: Box3::new(
            Vec3::new(329.08355963836703, -152.41001, 374.63999),
            Vec3::new(349.92307865611093, -126.98998999999999, 389.25035753759),
        ),
    };
    let hints = Hints {
        through: vec![
            Vec3::new(329.093569638367, -127.0, 374.65),
            Vec3::new(349.91306865611097, -152.4, 389.240347537589),
        ],
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    (a, b, region, hints, 1.0000000289845704e-5)
}

/// Over a whole turn of both tori the search ends, and gives the branch between the two vertices among the others.
/// A branch that passes a crossing is replaced by its parts, traced anew; one of them began where its pieces end,
/// 12.6 from the crossing its old start lay at, and kept the junction of that start, so that a later crossing ended
/// it at a zone it did not lie in, which aborted. A part that does not end where the part it replaces ended leaves
/// its crossing unresolved: two of the crossings are undecided regions here.
#[test]
fn two_pipe_bends_are_answered_over_a_whole_turn_of_both() {
    let (a, b, region, hints, tol) = pipe_bends();
    asked(pipe_bends(), "00032662");
    let x = a.intersect(&b, &region, &hints, tol).expect("answered");
    let between = x.branches.iter().any(|branch| {
        let crate::BranchEnds::Open(s, e) = branch.ends else {
            return false;
        };
        let mut hinted = [x.points[s].hint, x.points[e].hint];
        hinted.sort_unstable();
        hinted == [Some(0), Some(1)]
    });
    assert!(between, "a branch from one vertex to the other");
}

/// The pair of a part that was read until the box of its edge stayed within the knots of its round: the touch then
/// runs along a rim of the range, the surfaces weave through each other within the tolerance along it, and a branch
/// traced towards a crossing stopped at the zone of another touch on its way. It ends there; before, its end was
/// moved to the point fixed for it wherever it stopped, which aborted.
#[test]
fn a_branch_that_stops_before_the_crossing_it_was_traced_towards_ends_where_it_stopped() {
    asked(pair_00822892(), "00822892");
}

/// A cylinder against a round that runs out in a pole of its patch, over the region the import asks about the edge
/// along its side v = 1: the edge of the mirrored half of the part of [`pair_00806958`].
fn pair_00806958_at_its_pole() -> Pair {
    let a = Surface::Cylinder(Cylinder::new(
        Frame::new(
            Vec3::new(13.0, 14.0, 0.5),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        )
        .expect("not parallel"),
        1.0,
    ));
    let b = {
        let u = Arc::new(
            KnotVector::new(
                3,
                vec![
                    1.5707963267949,
                    1.5707963267949,
                    1.5707963267949,
                    1.5707963267949,
                    2.35619449019234,
                    2.74889357189107,
                    3.14159265358979,
                    3.14159265358979,
                    3.14159265358979,
                    3.14159265358979,
                ],
                false,
            )
            .expect("valid knots"),
        );
        let v = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
        let points = vec![
            Vec3::new(13.0, 15.0, 1.5),
            Vec3::new(13.0, 15.0, 1.5),
            Vec3::new(13.0, 15.0, 1.5),
            Vec3::new(12.7382005863819, 14.659660762297401, 1.5),
            Vec3::new(12.6989306297979, 14.698930629798399, 1.49999999995781),
            Vec3::new(12.659660762297401, 14.7382005863819, 1.5),
            Vec3::new(12.3482863952258, 14.152772313798598, 1.33730914067913),
            Vec3::new(12.2207361670974, 14.2207361670973, 1.2378791171137098),
            Vec3::new(12.152772313798598, 14.3482863952258, 1.33730914067913),
            Vec3::new(12.052135468936799, 13.7677761096091, 0.892471775761096),
            Vec3::new(12.012195833590301, 14.012195833590301, 0.767533293377634),
            Vec3::new(11.7677761096091, 14.0521354689368, 0.892471775761096),
            Vec3::new(12.0, 13.7000000000193, 0.630899719718063),
            Vec3::new(11.9999999997824, 13.9999999997827, 0.5916296566283521),
            Vec3::new(11.700000000019301, 14.0, 0.630899719718063),
            Vec3::new(12.0, 13.700000000000001, 0.49999999999999906),
            Vec3::new(12.0, 14.0, 0.49999999999999906),
            Vec3::new(11.700000000000001, 14.0, 0.49999999999999906),
        ];
        let weights = vec![
            1.0,
            1.0,
            1.0,
            1.0,
            0.999999999986801,
            1.0,
            1.0,
            0.911046408252726,
            1.0,
            1.0,
            0.746332197603174,
            1.0,
            1.0,
            0.707106781260106,
            1.0,
            1.0,
            0.707106781186548,
            1.0,
        ];
        Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")))
    };
    let region = SearchRegion {
        uv_a: Box2::new(
            Vec2::new(4.70238898038469, -0.30999999999999717),
            Vec2::new(6.293185307179587, 1.01),
        ),
        uv_b: Box2::new(
            Vec2::new(1.5707963267949, -0.0030135880183173617),
            Vec2::new(3.14159265358979, 1.0),
        ),
        space: Box3::new(
            Vec3::new(11.99, 13.690000000000001, 0.4899999999999999),
            Vec3::new(13.01, 15.01, 1.5100000000000002),
        ),
    };
    let hints = Hints {
        through: vec![Vec3::new(12.0, 13.700000000000001, 0.5), Vec3::new(13.0, 15.0, 1.5)],
        known: Vec::new(),
        touching: Vec::new(),
        ..Hints::default()
    };
    (a, b, region, hints, 1.0000000002512148e-5)
}

/// The pair of a part whose reference was read until a crest ran on along the rims of its range: a start beside
/// that crest, at the pole of the round, gave a guide whose second node lay behind its first, which aborted.
#[test]
fn a_round_that_runs_out_in_a_pole_is_answered_about_the_edge_along_its_other_side() {
    asked(pair_00806958_at_its_pole(), "00806958");
}

/// The pair whose region is a strip of the round narrower than the zone of its touch with the cylinder, along its side:
/// the side weaves through the cylinder by up to 24 tolerances, so the least gap of the strip crosses the band and
/// touches it from below again and again. The crest of the strip, held at its rims, decides all of it: no region is
/// left at the limit of the pairs, the strip touches along its rim where the least gap comes up into the band, and
/// where it crosses zero a branch crosses the strip. Before, a strip narrower than the zone asked for no crest, and
/// the subdivision proved the crossings at 3 · 10⁻⁴ of a radian piece by piece, in a second, leaving five regions.
#[test]
fn a_strip_narrower_than_the_zone_of_its_touch_is_decided_by_the_crest_along_its_rim() {
    let (a, b, region, hints, tol) = within_the_knots(pair_00822892());
    asked(within_the_knots(pair_00822892()), "00822892");
    let x = a.intersect(&b, &region, &hints, tol).expect("answered");
    assert!(
        x.uncertain
            .iter()
            .all(|u| u.reason != crate::UncertainReason::PairLimit),
        "{:?}",
        x.uncertain
    );
    let touches = x
        .branches
        .iter()
        .filter(|r| r.contact == crate::Contact::Tangential)
        .count();
    let crossings = x.branches.len() - touches;
    assert_eq!((touches, crossings), (5, 2));
}

/// The v extent within which an undecided region of a pair of the round lies at its side v = 0, in the parameter of the
/// round: the zone of the touch of the round with the cylinder there is 8·10⁻⁵ wide.
const REGION_AT_THE_SIDE: f64 = 1e-4;

/// The most undecided regions of the pair whose region is a strip of a round along its side.
const MOST_REGIONS_AT_THE_SIDE: usize = 4;

/// The pair whose region is a strip of a round along its side, 1.4 zones of its touch with the cylinder wide, where
/// the surface of the round continues beyond that side without a fold: a ribbon about the crest along the side lies
/// half on the continuation. Its band is decided over ribbons that reach onto it. Where the side stays within the
/// tolerance of the cylinder and crosses it four times on the way, the touch along it is decided by its crest: one long
/// touch and a short one about one crossing, while about another the side only touches at a point; where the least gap
/// crosses zero, a branch crosses the strip; a crossing of two branches that the surfaces only come near (the least gap
/// stays 0.75 tolerances above zero) and a branch whose end at the crest is not reached are undecided regions, at the
/// side.
#[test]
fn a_touch_along_a_side_of_a_round_that_continues_is_decided_with_the_undecided_regions_at_its_rim() {
    let (a, b, region, hints, tol) = within_the_knots(pair_00459992());
    asked(within_the_knots(pair_00459992()), "00459992");
    let x = a.intersect(&b, &region, &hints, tol).expect("answered");
    assert!(
        x.uncertain.len() <= MOST_REGIONS_AT_THE_SIDE
            && x.uncertain
                .iter()
                .all(|u| u.reason == crate::UncertainReason::Tracing && u.uv_b.max.y < REGION_AT_THE_SIDE),
        "{:?}",
        x.uncertain
    );
    let touches: Vec<_> = x
        .branches
        .iter()
        .filter(|r| r.contact == crate::Contact::Tangential)
        .collect();
    let places: Vec<(f64, f64, f64)> = touches
        .iter()
        .map(|touch| {
            let (from, to) = (touch.pcurve_b.eval(touch.t0), touch.pcurve_b.eval(touch.t1));
            (from.x.min(to.x), from.x.max(to.x), from.y.abs().max(to.y.abs()))
        })
        .collect();
    assert!(
        places.iter().all(|&(_, _, y)| y < 1e-9),
        "every touch runs along the side v = 0: {places:?}"
    );
    let long: Vec<_> = places
        .iter()
        .filter(|&&(lo, hi, _)| (lo - 0.002044).abs() < 1e-5 && (hi - 0.004598).abs() < 1e-5)
        .collect();
    assert_eq!(long.len(), 1, "the long touch along the side, once: {places:?}");
    assert_eq!(
        touches.len(),
        2,
        "one long touch and a short one about one of the crossings: {places:?}"
    );
    let at_the_side = |place: f64| {
        let near = |p: &&crate::IntersectionPoint| (p.uv_b.x - place).abs() < 1e-4 && p.uv_b.y < REGION_AT_THE_SIDE;
        x.points.iter().filter(near).count()
    };
    assert_eq!(
        at_the_side(0.0133),
        1,
        "the other crossing, whose touch is a point: {:?}",
        x.points
    );
    assert_eq!(x.branches.len() - touches.len(), 10, "the branches across the strip");
}
