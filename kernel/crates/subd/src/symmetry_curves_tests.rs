//! The tools that take Curves and Surfaces of other features under a symmetry: the classes of their variants, Pull onto
//! targets that do not share the symmetry, Match carried to the frame of an image, and the creation tools beside a
//! symmetric component.

use pm_geometry::Line;
use pm_numerics::{LINEAR_RESOLUTION, Vec3, equal_exact};

use crate::curve_test_support::line;
use crate::ops_surface_tests::limit_points;
use crate::ops_test_support::apply;
use crate::symmetry_tests::{centred_box, expanded, mirrored, signature, tube, turned};
use crate::{
    Cage, CageOp, CageVertexId, ExtrudeCurvesParameters, FromFacesParameters, GeometrySource, LoftParameters,
    MatchContinuity, MatchParameters, NoGeometry, PipeEnd, PipeParameters, PullMode, PullParameters, RevolveParameters,
    Site, SweepParameters, SymmetryClass,
};

/// A plane the targets are, with its normal: not mirror symmetric and not symmetric about the z axis.
struct Tilted {
    origin: Vec3,
    normal: Vec3,
}

impl Tilted {
    fn new(origin: Vec3, normal: Vec3) -> Tilted {
        Tilted {
            origin,
            normal: normal.normalized().expect("a normal"),
        }
    }
}

impl GeometrySource for Tilted {
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
        Some((
            point - self.normal * (point - self.origin).dot(self.normal),
            self.normal,
        ))
    }
}

/// The vertices of the domain of a cage at the largest z of the domain, apart from those on a bounding plane or an axis: a
/// vertex there keeps its place on it, so a target off it cannot be reached.
fn top_vertices(cage: &Cage) -> Vec<CageVertexId> {
    let group = cage.symmetries()[0].kind().group();
    let top = cage
        .vertices()
        .map(|(_, v)| v.position().z)
        .fold(f64::NEG_INFINITY, f64::max);
    cage.vertices()
        .filter(|(_, v)| (v.position().z - top).abs() < LINEAR_RESOLUTION)
        .filter(|(_, v)| matches!(group.site(v.position()), Site::Interior))
        .map(|(id, _)| id)
        .collect()
}

fn pull(vertices: Vec<CageVertexId>) -> CageOp {
    CageOp::Pull(PullParameters {
        vertices,
        mode: PullMode::Limit,
        offset: 0.0,
    })
}

#[test]
fn every_tool_that_takes_curves_has_its_symmetry_class() {
    let chain = line(Vec3::ZERO, Vec3::X);
    let creation = [
        CageOp::ExtrudeCurves(ExtrudeCurvesParameters {
            curves: vec![chain.clone()],
            direction: Vec3::Z,
            distance: 1.0,
            faces: [1, 1],
        }),
        CageOp::Revolve(RevolveParameters {
            curves: vec![chain.clone()],
            axis: Line::new(Vec3::ZERO, Vec3::Z),
            angle: 1.0,
            faces: [1, 1],
        }),
        CageOp::Sweep(SweepParameters {
            profiles: vec![chain.clone()],
            path: chain.clone(),
            rail: None,
            faces: [1, 1],
        }),
        CageOp::Loft(LoftParameters {
            sections: vec![chain.clone(), chain.clone()],
            faces: [1, 1],
            closed: false,
        }),
        CageOp::Pipe(PipeParameters {
            path: chain.clone(),
            radius: 1.0,
            faces: [3, 1],
            ends: [PipeEnd::Open; 2],
            cap_rings: 1,
        }),
        CageOp::FromFaces(FromFacesParameters {
            faces: Vec::new(),
            counts: [1, 1],
        }),
    ];
    for op in creation {
        // They add a component of their own and name no element: they run on the cage as it is.
        assert_eq!(op.symmetry_class(), SymmetryClass::Carried, "{op:?}");
        assert!(op.elements().is_empty());
    }
    // Match moves vertices of the domain: it runs on the domain alone, with its chain and its target carried.
    let matched = CageOp::Match(MatchParameters {
        chain: Vec::new(),
        target: chain,
        continuity: MatchContinuity::G0,
    });
    assert_eq!(matched.symmetry_class(), SymmetryClass::MovesOnly);
}

/// The symmetric cages the pull is tried on, each with its domain's top vertices and a target that has no symmetry.
fn fixtures() -> Vec<(&'static str, Cage, Tilted)> {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let wheel = tube(12, 3);
    vec![
        (
            "one plane",
            mirrored(&whole, 1),
            Tilted::new(Vec3::new(0.0, 0.0, 2.5), Vec3::new(-0.3, 0.1, 1.0)),
        ),
        (
            "two planes",
            mirrored(&whole, 2),
            Tilted::new(Vec3::new(0.0, 0.0, 2.5), Vec3::new(0.3, -0.2, 1.0)),
        ),
        (
            "three sectors",
            turned(&wheel, 3),
            Tilted::new(Vec3::new(0.0, 0.0, 3.4), Vec3::new(0.15, 0.1, 1.0)),
        ),
    ]
}

#[test]
fn a_pull_onto_targets_without_the_symmetry_puts_every_limit_point_on_its_own_target() {
    for (name, domain, target) in fixtures() {
        let vertices = top_vertices(&domain);
        let pulled = domain
            .apply(&pull(vertices.clone()), &target)
            .expect("the targets can be reached")
            .cage;
        // The surface of the whole cage, domain and images, passes through the target at the vertices of the domain: the
        // images were pulled to the images of the target, so the solve had a symmetric solution and the fold kept it.
        let whole = expanded(&pulled);
        let limit = limit_points(&whole);
        for &vertex in &vertices {
            // The copy of a vertex on the second half-plane of a radial seam is the turn of the first in the whole cage.
            let Some(index) = whole.topology().vertex_index(vertex) else {
                continue;
            };
            let at = limit[index.at()];
            let (foot, _) = target.nearest(at).expect("a plane");
            assert!(
                at.dist(foot) < LINEAR_RESOLUTION,
                "{name}: {at:?} is {} off the plane",
                at.dist(foot)
            );
        }
        pulled.check().expect("the domain and its symmetry are kept");
    }
}

#[test]
fn a_vertex_on_the_seam_between_two_pulled_images_is_pulled_to_its_target_by_symmetric_neighbours() {
    // The vertex s at the top of the seam and its neighbour a beside it, whose image a' lies on the other side of s. The
    // target is a plane through the limit point of s that is tilted about the y axis, so it is not its own mirror image:
    // a is pulled to the plane at x = 1 and a' to the mirror image of that, at x = -1, and s lies between them. If a' went
    // to the plane itself (higher by the tilt) the solve would move s for neighbours that are not the mirror images of each
    // other, and the symmetric cage that is kept would have its limit point off the plane.
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), 1);
    let at = |x: f64| {
        domain
            .vertices()
            .find(|(_, v)| {
                equal_exact(&v.position().x, &x, "a lattice coordinate")
                    && v.position().y.abs() < 1e-9
                    && v.position().z > 1.5
            })
            .map(|(id, _)| id)
            .expect("a vertex of the top row")
    };
    let (seam, beside) = (at(0.0), at(1.0));
    let height = limit_points(&domain)[domain.topology().vertex_index(seam).expect("a vertex").at()].z;
    let target = Tilted::new(Vec3::new(0.0, 0.0, height), Vec3::new(0.3, 0.0, 1.0));
    let pulled = domain.apply(&pull(vec![seam, beside]), &target).expect("a pull").cage;
    let whole = expanded(&pulled);
    let limit = limit_points(&whole);
    for vertex in [seam, beside] {
        let at = limit[whole.topology().vertex_index(vertex).expect("a vertex").at()];
        let (foot, _) = target.nearest(at).expect("a plane");
        assert!(
            at.dist(foot) < LINEAR_RESOLUTION,
            "{at:?} is {} off the plane",
            at.dist(foot)
        );
    }
}

#[test]
fn a_pull_of_a_vertex_whose_limit_point_does_not_reach_an_image_equals_the_pull_of_the_domain_alone() {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let domain = mirrored(&whole, 1);
    let target = Tilted::new(Vec3::new(0.0, 0.0, 2.5), Vec3::new(-0.3, 0.1, 1.0));
    // A top vertex two rings from the seam: its stencil holds only vertices of the domain.
    let far = domain
        .vertices()
        .find(|(_, v)| {
            equal_exact(&v.position().x, &2.0, "a lattice coordinate")
                && v.position().y.abs() < 1e-9
                && v.position().z > 1.5
        })
        .map(|(id, _)| id)
        .expect("a vertex");
    let symmetric = domain.apply(&pull(vec![far]), &target).expect("a pull").cage;
    let plain = domain.with_symmetries(Vec::new());
    let alone = plain.apply(&pull(vec![far]), &target).expect("a pull").cage;
    assert!(
        symmetric.vertex(far).position().dist(alone.vertex(far).position()) < 1e-9,
        "{:?} against {:?}",
        symmetric.vertex(far).position(),
        alone.vertex(far).position()
    );
    // Its image was pulled to the mirror image of the target: the cage is symmetric and the image is the mirror image.
    let image = expanded(&symmetric);
    let mirrored_point = Vec3::new(
        -symmetric.vertex(far).position().x,
        symmetric.vertex(far).position().y,
        symmetric.vertex(far).position().z,
    );
    assert!(image.vertices().any(|(_, v)| v.position().dist(mirrored_point) < 1e-12));
}

#[test]
fn a_pull_by_the_image_of_a_vertex_pulls_the_source_to_the_target_carried_back() {
    let whole = centred_box([4.0, 4.0, 2.0], [4, 4, 2]);
    let domain = mirrored(&whole, 1);
    // A target on the far side of the plane x = 0, and the image 1 of a source vertex: the user points at the image and says
    // pull to the target; the source goes to the mirror image of the target.
    let far = domain
        .vertices()
        .find(|(_, v)| {
            equal_exact(&v.position().x, &2.0, "a lattice coordinate")
                && v.position().y.abs() < 1e-9
                && v.position().z > 1.5
        })
        .map(|(id, _)| id)
        .expect("a vertex");
    let target = Tilted::new(Vec3::new(0.0, 0.0, 2.5), Vec3::new(0.3, 0.1, 1.0));
    let by_image = domain
        .apply_images(&pull(vec![far]), &[1], &target)
        .expect("a pull of the image")
        .cage;
    let mirror_target = Tilted::new(Vec3::new(0.0, 0.0, 2.5), Vec3::new(-0.3, 0.1, 1.0));
    let by_source = domain
        .apply(&pull(vec![far]), &mirror_target)
        .expect("a pull of the source")
        .cage;
    assert!(by_image.vertex(far).position().dist(by_source.vertex(far).position()) < 1e-9);
}

#[test]
fn a_match_named_by_an_image_is_the_match_of_its_source_with_the_target_carried_back() {
    // A sheet across the plane x = 0; its domain is the half with x ≥ 0; the chain is part of its lower boundary.
    let sheet = {
        let mut builder = crate::CageBuilder::new(&Cage::new());
        let mut ids = Vec::new();
        for j in 0..3 {
            for i in 0..=6 {
                ids.push(builder.add_vertex(Vec3::new(i as f64 - 3.0, j as f64, 0.0)));
            }
        }
        for j in 0..2 {
            for i in 0..6 {
                let at = |a: usize, b: usize| ids[b * 7 + a];
                builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
            }
        }
        builder.finish().cage
    };
    let domain = mirrored(&sheet, 1);
    let chain: Vec<CageVertexId> = domain
        .vertices()
        .filter(|(_, v)| v.position().y.abs() < 1e-9 && v.position().x > 0.5)
        .map(|(id, _)| id)
        .collect();
    assert_eq!(
        chain.len(),
        3,
        "the part of the lower boundary in the domain, apart from the seam"
    );
    let ordered = {
        let mut chain = chain;
        chain.sort_by(|&a, &b| {
            let (pa, pb) = (domain.vertex(a).position().x, domain.vertex(b).position().x);
            pa.total_cmp(&pb)
        });
        chain
    };
    let target = line(Vec3::new(0.5, 0.0, 0.5), Vec3::new(3.5, 0.0, 0.5));
    let mirrored_target = line(Vec3::new(-0.5, 0.0, 0.5), Vec3::new(-3.5, 0.0, 0.5));
    let op = |target| {
        CageOp::Match(MatchParameters {
            chain: ordered.clone(),
            target,
            continuity: MatchContinuity::G0,
        })
    };
    let by_source = domain.apply(&op(target), &NoGeometry).expect("a match").cage;
    let by_image = domain
        .apply_images(&op(mirrored_target), &[1, 1, 1], &NoGeometry)
        .expect("a match named by the images")
        .cage;
    assert_eq!(signature(&expanded(&by_source)), signature(&expanded(&by_image)));
    // With G1 the surface beside the target is carried the same way: the source named by an image sees the mirror image of
    // the surface that the image is given.
    let beside = Tilted::new(Vec3::ZERO, Vec3::new(0.0, -0.5, 1.0));
    let g1 = |target, row: &Tilted| {
        let op = CageOp::Match(MatchParameters {
            chain: ordered.clone(),
            target,
            continuity: MatchContinuity::G1,
        });
        (op, row.normal)
    };
    let (op_source, _) = g1(line(Vec3::new(0.5, 0.0, 0.5), Vec3::new(3.5, 0.0, 0.5)), &beside);
    let (op_image, _) = g1(line(Vec3::new(-0.5, 0.0, 0.5), Vec3::new(-3.5, 0.0, 0.5)), &beside);
    let mirrored_beside = Tilted::new(Vec3::ZERO, Vec3::new(0.0, -0.5, 1.0));
    let by_source = domain.apply(&op_source, &beside).expect("a G1 match").cage;
    let by_image = domain
        .apply_images(&op_image, &[1, 1, 1], &mirrored_beside)
        .expect("a G1 match named by the images")
        .cage;
    assert_eq!(signature(&expanded(&by_source)), signature(&expanded(&by_image)));
}

#[test]
fn a_creation_tool_beside_a_symmetric_component_leaves_it_alone() {
    let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), 1);
    let op = CageOp::ExtrudeCurves(ExtrudeCurvesParameters {
        curves: vec![line(Vec3::new(10.0, 0.0, 0.0), Vec3::new(14.0, 0.0, 0.0))],
        direction: Vec3::Z,
        distance: 2.0,
        faces: [2, 1],
    });
    let applied = apply(&domain, op);
    assert_eq!(applied.cage.symmetries().len(), 1, "the symmetry stays");
    assert_eq!(applied.cage.face_count(), domain.face_count() + 2);
    assert_eq!(applied.cage.check(), Ok(()));
}
