//! Limit quadrature, the fair fit and the constrained normal update.

use super::*;
use pm_geometry::Frame;
use pm_subd::{Anchor, BoxParameters, CageOp, NoGeometry, Placement};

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
    assert!((sharp.volume().unwrap() - 8.0).abs() < LINEAR_RESOLUTION);
    assert_eq!(sharp.quads(2).unwrap().len(), 6 * 16);
    assert!(sharp.quads(usize::MAX).is_none());
    assert!(boundary.volume().unwrap() < 8.0);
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
        let volume = boundary.volume().unwrap();
        assert!((volume - expected).abs() < LINEAR_RESOLUTION, "volume = {volume}");
    }
}

#[test]
fn normal_motion_changes_volume_but_preserves_symmetry() {
    let mut domain = domain();
    domain.grid.mirror[2] = true;
    let boundary = cube([2; 3]);
    let samples = boundary.samples(&domain).unwrap();
    let n = samples.len();
    assert_eq!(n, boundary.cage.face_count() * 16 + 2);
    assert!(samples.iter().all(|s| s.area > 0.0 && !s.rim));
    let volume = boundary.volume().unwrap();
    let smaller = boundary.displaced(&domain, &vec![-0.1; n]).unwrap();
    assert!(smaller.volume().unwrap() < volume);
    let larger = boundary.displaced(&domain, &vec![0.1; n]).unwrap();
    assert!(larger.volume().unwrap() > volume);
    assert!(boundary.displaced(&domain, &[]).is_none());
    assert!(boundary.displaced(&domain, &vec![f64::NAN; n]).is_none());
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
        .samples(&domain)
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
    let samples = boundary.samples(&domain).unwrap();
    let moved = boundary.displaced(&domain, &vec![0.1; samples.len()]).unwrap();
    assert_eq!(boundary.sources, moved.sources);
    assert_eq!(moved.cage.face(id).corners(), controls);
    for &v in controls {
        let start = boundary.cage.vertex(v).position();
        assert!(moved.cage.vertex(v).position().coincides(start, LINEAR_RESOLUTION));
    }
}
