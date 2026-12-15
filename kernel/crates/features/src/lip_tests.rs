//! Tests of the lip feature over the part: the block 20 × 10 × 5 hollowed open at its top with walls of 1 (a tray whose
//! rim is the ring of 20 × 10 outside and 18 × 8 inside at z = 5), a lip and a groove on the four inner edges, on one
//! inner edge with ends flush with the walls beside it, a band as wide as the rim, the names of the new faces, the two
//! numbers of the feature, and the failures a user can cause.

use pm_analysis::prelude::*;
use pm_expression::{Number, NumberKind};
use pm_face_algorithms::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::Vec3;
use pm_operations::BandError;
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyKind, EdgeRef};

use crate::planar_tests::last;
use crate::tests::block;
use crate::tool_tests::reference;
use crate::{
    Feature, FeatureError, FeatureParameter, HollowFeature, HollowSide, LipFeature, LipKind, OperationError,
    OperationKind, ParameterError, Part, State,
};

/// The rim of the tray, at z = 5.
const RIM: f64 = 5.0;

/// The tray: the block 20 × 10 × 5 hollowed open at its top with walls of 1 inside.
fn tray() -> Part {
    let mut part = block().part;
    let top = face_facing(last(&part), Vec3::Z, RIM);
    let open = vec![reference(&part, &top)];
    let name = part.new_feature_name(Token::Hollow);
    let at = part.insert(Feature::Hollow(HollowFeature::new(
        name,
        open,
        Vec::new(),
        1.0,
        HollowSide::Inside,
    )));
    part.regenerate(at).expect("the block hollows");
    part
}

/// The name of the face of the first body of `state` whose normal at its inner point is `normal`, at the height `z`.
fn face_facing(state: &State, normal: Vec3, z: f64) -> Name {
    let world = state.world();
    world
        .body(state.bodies()[0])
        .faces()
        .find(|f| {
            let uv = f.inner_point();
            f.normal(uv).coincides(normal, 1e-9) && (f.point(uv).z - z).abs() < 1e-9
        })
        .expect("a face of that normal and height")
        .name()
        .clone()
}

/// The names of the edges of the first body of `state` that `pick` takes, sorted.
fn edges_where(state: &State, pick: impl Fn(EdgeRef<'_>) -> bool) -> Vec<Name> {
    let world = state.world();
    let mut names: Vec<Name> = world
        .body(state.bodies()[0])
        .edges()
        .filter(|&e| pick(e))
        .map(|e| e.name().expect("named at the end of a feature").clone())
        .collect();
    names.sort();
    names
}

/// Whether both ends of the edge lie on the rim and inside its outer boundary by `inset`, along y = `y` where given.
fn inner_edge(edge: EdgeRef<'_>, y: Option<f64>) -> bool {
    edge.vertices().all(|v| {
        let p = v.point();
        (p.z - RIM).abs() < 1e-9
            && (0.5..19.5).contains(&p.x)
            && (0.5..9.5).contains(&p.y)
            && y.is_none_or(|y| (p.y - y).abs() < 1e-9)
    })
}

/// The volume of the first body of `state`.
fn volume(state: &State) -> f64 {
    let world = state.world();
    world
        .body(state.bodies()[0])
        .mass_properties(1e-9)
        .expect("converges")
        .volume
}

/// Inserts a lip feature on the rim faces `rim` along the edges `edges` and regenerates it; its index or the error.
fn lip(
    part: &mut Part,
    kind: LipKind,
    rim: &[Name],
    edges: &[Name],
    width: f64,
    height: f64,
    propagate: bool,
) -> Result<usize, FeatureError> {
    let rim: Vec<Reference> = rim.iter().map(|name| reference(part, name)).collect();
    let edges: Vec<Reference> = edges.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::Lip);
    let at = part.insert(Feature::Lip(LipFeature::new(
        name, kind, rim, edges, width, height, propagate,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The tray, the name of its rim and of its four inner edges.
fn tray_rim_and_inner() -> (Part, Name, Vec<Name>) {
    let part = tray();
    let rim = face_facing(last(&part), Vec3::Z, RIM);
    let inner = edges_where(last(&part), |e| inner_edge(e, None));
    assert_eq!(inner.len(), 4);
    (part, rim, inner)
}

#[test]
fn a_lip_or_a_groove_on_the_four_inner_edges_raises_or_sinks_the_band_by_its_height() {
    // Width 0.5, height 1: the band is the ring between 18 × 8 and 19 × 9, (171 − 144) · 1 = 27. Its face is named
    // `Offset(rim)`, the step inside the rim on the offset of each chain edge `Side(edge)`. The inner walls stand along
    // the normal: beside the lip a step in the plane of each continues it up to the top, one face with it named
    // `Merged` of the wall and `Inner(edge)`; beside the groove they are cut down to its floor and keep their names.
    for (kind, sign, top) in [(LipKind::Lip, 1.0, RIM + 1.0), (LipKind::Groove, -1.0, RIM - 1.0)] {
        let (mut part, rim, inner) = tray_rim_and_inner();
        let before = volume(last(&part));
        let faces_before: Vec<Name> = {
            let state = last(&part);
            state
                .world()
                .body(state.bodies()[0])
                .faces()
                .map(|f| f.name().clone())
                .collect()
        };
        let at = lip(&mut part, kind, std::slice::from_ref(&rim), &inner, 0.5, 1.0, false).expect("the lip");
        let state = part.state_after(at).expect("computed");
        assert!(
            (volume(state) - (before + sign * 27.0)).abs() < 1e-6,
            "{kind:?}: {}",
            volume(state)
        );
        let world = state.world();
        let body = world.body(state.bodies()[0]);
        assert_eq!(body.kind(), BodyKind::Solid);
        let feature = part.features()[at].header().name().clone();
        let names: Vec<Name> = body.faces().map(|f| f.name().clone()).collect();
        let offset = Name::created(feature.clone(), Token::Offset, vec![rim.clone()]);
        let band = body.faces().find(|f| f.name() == &offset).expect("the band");
        assert!((band.point(band.inner_point()).z - top).abs() < 1e-9, "{kind:?}");
        for edge in &inner {
            let side = Name::created(feature.clone(), Token::Side, vec![edge.clone()]);
            assert!(names.contains(&side), "{kind:?}: the side at {edge:?}");
        }
        for edge in &inner {
            let step = Name::created(feature.clone(), Token::Inner, vec![edge.clone()]);
            let merged = names
                .iter()
                .any(|name| name.parts().len() == 2 && name.parts().contains(&step));
            assert_eq!(merged, kind == LipKind::Lip, "{kind:?}: the inner side at {edge:?}");
        }
        for face in faces_before {
            let kept = match kind {
                LipKind::Lip => names.iter().any(|name| name.parts().contains(&face)),
                LipKind::Groove => names.contains(&face),
            };
            assert!(kept, "{kind:?}: {face:?} keeps its name or is a part of a merged face");
        }
        assert!(
            body.edges().all(|e| e.name().is_some()),
            "named at the end of the feature"
        );
    }
}

#[test]
fn a_lip_on_one_inner_edge_ends_flush_with_the_walls_beside_it() {
    // The inner edge y = 1 alone, width 0.5, height 1: its neighbours meet it at reflex corners of the rim, so the
    // band ends on their lines continued across the rim, 18 · 0.5 · 1 = 9; its two ends are named after them.
    let (mut part, rim, _) = tray_rim_and_inner();
    let edge = edges_where(last(&part), |e| inner_edge(e, Some(1.0)));
    let neighbours: Vec<Name> = edges_where(last(&part), |e| {
        inner_edge(e, None) && e.vertices().any(|v| (v.point().y - 1.0).abs() < 1e-9) && !inner_edge(e, Some(1.0))
    });
    assert_eq!((edge.len(), neighbours.len()), (1, 2));
    let before = volume(last(&part));
    let at = lip(
        &mut part,
        LipKind::Lip,
        std::slice::from_ref(&rim),
        &edge,
        0.5,
        1.0,
        true,
    )
    .expect("the lip");
    let state = part.state_after(at).expect("computed");
    assert!((volume(state) - (before + 9.0)).abs() < 1e-6, "{}", volume(state));
    let feature = part.features()[at].header().name().clone();
    let world = state.world();
    let names: Vec<Name> = world
        .body(state.bodies()[0])
        .faces()
        .map(|f| f.name().clone())
        .collect();
    for neighbour in neighbours {
        let end = Name::created(feature.clone(), Token::End, vec![neighbour.clone()]);
        assert!(names.contains(&end), "the end at {neighbour:?}");
    }
    assert!(names.contains(&Name::created(feature, Token::Side, edge)));
}

#[test]
fn a_lip_as_wide_as_the_rim_raises_the_whole_rim_without_a_step_outside() {
    // Width 1 is the width of the rim: the band is the rim, 20 · 10 − 18 · 8 = 56 per unit of height, and the outer
    // walls grow up to it.
    let (mut part, rim, inner) = tray_rim_and_inner();
    let before = volume(last(&part));
    let at = lip(
        &mut part,
        LipKind::Lip,
        std::slice::from_ref(&rim),
        &inner,
        1.0,
        1.0,
        false,
    )
    .expect("the lip");
    let state = part.state_after(at).expect("computed");
    assert!((volume(state) - (before + 56.0)).abs() < 1e-6, "{}", volume(state));
    let world = state.world();
    let body = world.body(state.bodies()[0]);
    let feature = part.features()[at].header().name().clone();
    let step = |name: &Name| matches!(name.body(), NameBody::Created { creator, .. } if *creator == feature);
    assert_eq!(
        body.faces().filter(|f| step(f.name())).count(),
        1,
        "the band only, no step"
    );
}

#[test]
fn the_height_and_the_width_are_the_numbers_of_the_feature() {
    let (mut part, rim, inner) = tray_rim_and_inner();
    let at = lip(&mut part, LipKind::Lip, &[rim], &inner, 0.5, 1.0, false).expect("the lip");
    let feature = &part.features()[at];
    assert_eq!(
        feature.parameters(),
        [
            (FeatureParameter::Height, NumberKind::Length, Number::Real(1.0)),
            (FeatureParameter::Width, NumberKind::Length, Number::Real(0.5)),
        ]
    );
    let Feature::Lip(wider) = feature.with_number(FeatureParameter::Width, Number::Real(0.75)) else {
        panic!("a lip feature");
    };
    assert_eq!((wider.width(), wider.height()), (0.75, 1.0));
}

#[test]
fn no_edge_no_rim_a_length_not_positive_and_a_band_too_wide_are_refused() {
    // Each on a tray of its own: the references of a feature are made in the state after the last one.
    let (mut part, rim, _) = tray_rim_and_inner();
    let no_edges = lip(&mut part, LipKind::Lip, &[rim], &[], 0.5, 1.0, true);
    assert!(
        matches!(no_edges, Err(FeatureError::Parameter(ParameterError::NoEdges))),
        "{no_edges:?}"
    );
    let (mut part, _, inner) = tray_rim_and_inner();
    let no_rim = lip(&mut part, LipKind::Lip, &[], &inner, 0.5, 1.0, true);
    assert!(
        matches!(no_rim, Err(FeatureError::Parameter(ParameterError::NoRimFaces))),
        "{no_rim:?}"
    );
    for (width, height) in [(0.0, 1.0), (0.5, -1.0)] {
        let (mut part, rim, inner) = tray_rim_and_inner();
        let failed = lip(&mut part, LipKind::Groove, &[rim], &inner, width, height, true);
        assert!(
            matches!(
                failed,
                Err(FeatureError::Parameter(ParameterError::LengthNotPositive { .. }))
            ),
            "{width} {height}: {failed:?}"
        );
    }
    let (mut part, rim, inner) = tray_rim_and_inner();
    let Err(FeatureError::Operation(failure)) = lip(&mut part, LipKind::Lip, &[rim], &inner, 1.5, 1.0, true) else {
        panic!("too wide");
    };
    assert_eq!(failure.operation, OperationKind::SplitBand);
    assert!(
        matches!(failure.error, OperationError::Band(BandError::TooWide(..))),
        "{failure:?}"
    );
    assert!(failure.objects.iter().any(|edge| inner.contains(edge)), "{failure:?}");
}

#[test]
fn an_edge_that_bounds_no_rim_face_is_refused_with_its_name() {
    // An edge of the floor is no edge of the rim.
    let (mut part, rim, _) = tray_rim_and_inner();
    let floor = edges_where(last(&part), |e| e.vertices().all(|v| (v.point().z - 1.0).abs() < 1e-9));
    let Err(FeatureError::Operation(failure)) = lip(&mut part, LipKind::Lip, &[rim], &floor[..1], 0.5, 1.0, true)
    else {
        panic!("not on the rim");
    };
    assert!(
        matches!(failure.error, OperationError::Band(BandError::EdgeNotOnFaces(_))),
        "{failure:?}"
    );
    assert_eq!(failure.objects, floor[..1].to_vec());
}
