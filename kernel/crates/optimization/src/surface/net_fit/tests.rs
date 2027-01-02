//! Limit quadrature, the fair fit and the constrained normal update.

use super::limit::Limit;
use super::*;
use pm_geometry::Frame;
use pm_subd::{Anchor, BoxParameters, CageOp, NoGeometry, Placement};
use pm_trace::{Counter, Trace, TraceLevel, monotonic_clock};

fn domain() -> Domain {
    let (world, study) = crate::tests::bar();
    Domain::new(&world, &study).unwrap()
}

fn cube(faces: [u32; 3]) -> Boundary {
    let parameters = BoxParameters {
        placement: Placement {
            frame: Frame::new(Vec3::new(6.0, 0.0, -1.0), Vec3::Z, Vec3::X).unwrap(),
            anchor: Anchor::Centre,
        },
        length: 2.0,
        width: 2.0,
        height: 2.0,
        faces,
    };
    let cage = Cage::new().apply(&CageOp::Box(parameters), &NoGeometry).unwrap().cage;
    Boundary::edited(&cage)
}

fn quadrature(boundary: &Boundary) -> Quadrature {
    Quadrature::new(&boundary.cage).unwrap()
}

fn volume(boundary: &Boundary) -> f64 {
    quadrature(boundary).volume(&boundary.cage)
}

/// The cage with each control moved by a different amount.
fn stirred(boundary: &Boundary, step: f64) -> Boundary {
    let mut builder = CageBuilder::new(&boundary.cage);
    for (i, (id, v)) in boundary.cage.vertices().enumerate() {
        let wave = |k: usize| step * ((i * (k + 3)) % 7) as f64 / 7.0;
        builder.set_position(id, v.position() + Vec3::new(wave(0), wave(1), wave(2)));
    }
    Boundary::edited(&builder.finish().cage)
}

#[test]
fn a_quadrature_serves_all_positions_with_the_bits_of_a_refinement_of_each() {
    let original = cube([3; 3]);
    let quadrature = quadrature(&original);
    for step in [0.0, 0.05, -0.21] {
        let moved = stirred(&original, step);
        // The quads at each density come from a refinement of the moved positions.
        let enclosed = |level| {
            let quads = moved.quads(level).unwrap();
            let origin = Limit::new(&moved.cage, level, |i| moved.cage.positions()[i])
                .unwrap()
                .points[0];
            let six: f64 = quads
                .iter()
                .map(|q| {
                    let [a, b, c, d] = q.map(|p| p - origin);
                    a.dot(b.cross(c) + c.cross(d))
                })
                .sum();
            six / 6.0
        };
        let expected = (4.0 * enclosed(limit::LEVEL + 1) - enclosed(limit::LEVEL)) / 3.0;
        assert_eq!(quadrature.volume(&moved.cage).to_bits(), expected.to_bits(), "{step}");
    }
    let open = Boundary::edited(&Cage::new());
    assert!(Quadrature::new(&open.cage).is_none());
}

#[test]
fn the_rows_of_the_controls_are_those_of_the_samples() {
    let boundary = stirred(&cube([2; 3]), 0.1);
    let rows = Rows::new(&boundary.cage, limit::LEVEL).unwrap();
    let mut count = 0;
    for control in 0..boundary.cage.vertex_count() {
        let terms = rows.of(control);
        assert!(terms.windows(2).all(|pair| pair[0].0 < pair[1].0));
        for &(sample, weight) in terms {
            assert!(
                rows.limit.points[sample as usize]
                    .terms()
                    .contains(&(control as u32, weight))
            );
        }
        count += terms.len();
    }
    let all: usize = rows.limit.points.iter().map(|row| row.terms().len()).sum();
    assert_eq!(count, all);
}

#[test]
fn a_step_on_several_threads_has_the_bits_and_the_counted_rounds_of_a_single_one() {
    let domain = domain();
    let boundary = stirred(&cube([4; 3]), 0.03);
    let moved = |threads| {
        let mut model = Model::new(&boundary, &domain.grid).unwrap();
        let mut fit = Fitter::new(&model, &domain, quadrature(&boundary).rows);
        fit.threads = threads;
        let count = fit.geometry(&model).len();
        let distances: Vec<_> = (0..count).map(|i| 0.01 * (i % 5) as f64).collect();
        let (moved, record) = Trace::record(TraceLevel::Spans, String::new(), monotonic_clock, || {
            fit.displace(&mut model, &domain.grid, &distances)
        });
        moved.unwrap();
        let rounds = record.unwrap().counters.get(Counter::ConjugateGradientRounds);
        assert!(rounds > 0);
        let bits = |p: &Vec3| [p.x, p.y, p.z].map(f64::to_bits);
        (model.points.iter().map(bits).collect::<Vec<_>>(), rounds)
    };
    let single = moved(1);
    let start = Model::new(&boundary, &domain.grid).unwrap();
    assert!(start.points.iter().zip(&single.0).any(|(p, q)| p.x.to_bits() != q[0]));
    for threads in [2, 4, 7] {
        assert_eq!(moved(threads), single, "{threads}");
    }
}

#[test]
fn sharp_cube_volume_is_exact() {
    let boundary = cube([1; 3]);
    let mut builder = CageBuilder::new(&boundary.cage);
    for (id, _) in boundary.cage.vertices() {
        builder.set_corner(id, true);
    }
    for (id, _) in boundary.cage.edges() {
        builder.set_sharpness(id, Sharpness::Crease);
    }
    let sharp = Boundary::edited(&builder.finish().cage);
    assert!((volume(&sharp) - 8.0).abs() < LINEAR_RESOLUTION);
    assert_eq!(sharp.quads(2).unwrap().len(), 6 * 16);
    assert!(sharp.quads(usize::MAX).is_none());
    assert!(volume(&boundary) < 8.0);
    let quads = boundary.quads(0).unwrap();
    // Valence three has a 9:4:1 mask for each centre, spoke and diagonal.
    for q in quads {
        for p in q {
            let at = p - Vec3::X * 6.0;
            for k in 0..3 {
                assert!((at[k].abs() - 0.5).abs() < LINEAR_RESOLUTION);
            }
        }
    }
}

#[test]
fn one_crease_loop_keeps_its_cubic_turns() {
    // Limit volumes of a 2 mm cube with the perimeter of one face creased,
    // from the masks (1, 6, 1)/8 and (1, 4, 1)/6 on that perimeter.
    let boundary = cube([1; 3]);
    let face = boundary.cage.faces().next().unwrap().1;
    let q = face.corners();
    for (tag, expected) in [(false, 3.9773460994408474), (true, 4.121623670502662)] {
        let mut builder = CageBuilder::new(&boundary.cage);
        for i in 0..4 {
            let e = builder.edge_between(q[i], q[(i + 1) % 4]).unwrap();
            builder.set_sharpness(e, Sharpness::Crease);
        }
        builder.set_corner(q[0], tag);
        let boundary = Boundary::edited(&builder.finish().cage);
        let original = volume(&boundary);
        assert!((original - expected).abs() < LINEAR_RESOLUTION, "volume = {original}");
    }
}

#[test]
fn normal_motion_changes_volume_but_preserves_symmetry() {
    let mut domain = domain();
    domain.grid.mirror[2] = true;
    let boundary = cube([2; 3]);
    let samples = boundary.samples(&domain, &quadrature(&boundary)).unwrap();
    let n = samples.len();
    assert_eq!(n, boundary.cage.face_count() * 16 + 2);
    assert!(samples.iter().all(|s| s.area > 0.0 && !s.rim));
    let original = volume(&boundary);
    let smaller = boundary
        .displaced(&domain, &quadrature(&boundary), &vec![-0.1; n])
        .unwrap();
    assert!(volume(&smaller) < original);
    let larger = boundary
        .displaced(&domain, &quadrature(&boundary), &vec![0.1; n])
        .unwrap();
    assert!(volume(&larger) > original);
    assert!(boundary.displaced(&domain, &quadrature(&boundary), &[]).is_none());
    assert!(
        boundary
            .displaced(&domain, &quadrature(&boundary), &vec![f64::NAN; n])
            .is_none()
    );
}

#[test]
fn a_fit_settles_evenly_on_a_ball() {
    let mut domain = domain();
    // A compact free object isolates the fit from the contact probes.
    domain.contacts.clear();
    domain.required.fill(false);
    let density = domain
        .nodes
        .iter()
        .map(|&p| if p.dist(Vec3::X * 6.0) < 1.5 { 1.0 } else { 0.0 })
        .collect::<Vec<_>>();
    let sdf = Sdf::from_density(&domain, 3.0, (&density, 0.5), 8.0, 0.0, false);
    let (net, error) = cube([2; 3]).fit(&domain, &sdf).unwrap();
    assert!(error < sdf.tolerance());
    let radii = net
        .samples(&domain, &quadrature(&net))
        .unwrap()
        .iter()
        .map(|s| s.point.dist(Vec3::X * 6.0))
        .collect::<Vec<_>>();
    let [low, high] = [f64::min, f64::max].map(|f| radii.iter().copied().reduce(f).unwrap());
    assert!(high - low < 0.25 * high, "{low} {high}");
}

#[test]
fn labelled_faces_keep_their_controls() {
    let (world, study) = crate::tests::bar();
    let domain = Domain::new(&world, &study).unwrap();
    let mut boundary = cube([3; 3]);
    let (id, face) = boundary.cage.faces().next().unwrap();
    boundary.sources.insert(face.number(), study.fixed[0]);
    let controls = face.corners();
    let samples = boundary.samples(&domain, &quadrature(&boundary)).unwrap();
    let moved = boundary
        .displaced(&domain, &quadrature(&boundary), &vec![0.1; samples.len()])
        .unwrap();
    assert_eq!(boundary.sources, moved.sources);
    assert_eq!(moved.cage.face(id).corners(), controls);
    for &v in controls {
        let start = boundary.cage.vertex(v).position();
        assert!(moved.cage.vertex(v).position().coincides(start, LINEAR_RESOLUTION));
    }
}
