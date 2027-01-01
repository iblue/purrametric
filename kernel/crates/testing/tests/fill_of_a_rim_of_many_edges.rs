//! A hole whose rim has more Edges than the first grid of its fill has knots: the Cylinder and the Torus at the foot of
//! a round are taken out, whose common rim runs over many small Faces of a sculpted Body. The curvature of the rim
//! jumps at most of its Vertices.

use std::sync::Arc;

use pm_api::file::open_part;
use pm_geometry::{Continuity, Surface};
use pm_naming::{Name, Token};
use pm_operations::prelude::*;
use pm_operations::{MeowPiece, MeowSource};
use pm_testing::{BugFiles, repository_parts};
use pm_topology::{EdgeId, FaceId, World};

/// The part, below `parts/`.
const PART: &str = "bugs/round-r1-5-of-the-foot-of-a-leaning-cylinder-whose-end-face-leaves-a-subd-paw";

/// The Edges of the rim: one closed one, and 34 round the other side.
const EDGES: usize = 35;

/// The Edges between a Face of `set` and one that is not in it.
fn rim(world: &World, set: [FaceId; 2]) -> Vec<EdgeId> {
    let lanes = set.iter().flat_map(|&face| world.face(face).lanes());
    lanes
        .map(|lane| lane.edge())
        .filter(|edge| edge.lanes().any(|lane| !set.contains(&lane.face().id())))
        .map(|edge| edge.id())
        .collect()
}

/// The Cylinder and the Torus with the most Edges round them.
fn faces_of_the_round(world: &World, faces: &[FaceId]) -> [FaceId; 2] {
    let of = |kind: fn(&Surface) -> bool| faces.iter().filter(move |&&face| kind(world.face(face).surface()));
    of(|s| matches!(s, Surface::Cylinder(_)))
        .flat_map(|&a| of(|s| matches!(s, Surface::Torus(_))).map(move |&b| [a, b]))
        .filter(|&[a, b]| {
            let mut lanes = world.face(a).lanes();
            lanes.any(|lane| lane.edge().lanes().any(|other| other.face().id() == b))
        })
        .max_by_key(|&pair| rim(world, pair).len())
        .expect("a Cylinder beside a Torus")
}

#[test]
fn a_hole_with_more_joints_than_the_first_grid_has_knots_is_filled_at_every_continuity() {
    let file = repository_parts().join(format!("{PART}.part.json"));
    let content = std::fs::read_to_string(&file).unwrap_or_else(|e| panic!("{}: {e}", file.display()));
    let sink = Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-fill-of-a-rim-test"),
        "fill-of-a-rim".to_string(),
    ));
    let mut part = open_part(&content, &pm_font::NoFonts, sink).expect("the part reads");
    part.regenerate(0)
        .unwrap_or_else(|failure| panic!("{PART} builds: {failure:?}"));
    let state = part.state_after(part.features().len() - 1).expect("computed");
    let body = *state.bodies().last().expect("a Body");
    let faces: Vec<FaceId> = state.world().body(body).faces().map(|face| face.id()).collect();
    let set = faces_of_the_round(state.world(), &faces);
    let edges = rim(state.world(), set);
    assert_eq!(edges.len(), EDGES);
    let mut opened = state.world().clone();
    opened.delete_faces(&set);
    for continuity in Continuity::ALL {
        let mut world = opened.clone();
        let pieces: Vec<MeowPiece> = (1..)
            .zip(&edges)
            .map(|(number, &edge)| MeowPiece {
                source: MeowSource::Edge {
                    edge,
                    t0: world.edge(edge).t0(),
                    t1: world.edge(edge).t1(),
                    source: Name::numbered(None, Token::Line, number),
                },
                continuity,
            })
            .collect();
        let mut faces = 1000;
        let filled = world.meow_fill(&pieces, &[], 0.0, |_| {
            faces += 1;
            Name::numbered(None, Token::Face, faces)
        });
        assert!(filled.is_ok(), "{continuity:?}: {:?}", filled.err());
    }
}
