//! Tests of what features consume: the construction features each kind takes as its input
//! ([`Feature::consumes`]) against the references it holds, and the first consumer of each input ([`Part::consumers`]).

use std::sync::Arc;

use pm_naming::{EntityKind, Evidence, Key, Link, LinkKind, Name, Reference, Token};
use pm_sketch::Sketch;

use crate::Seed;
use crate::tests::Collect;
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, HoleEnd, HoleFeature, HoleHead, HoleShape,
    HoleStart, LoftFeature, LoftPoints, MirrorFeature, Part, PlaneChoice, PlaneDefinition, PlaneFeature, ProfileResult,
    RevolveExtent, RevolveFeature, STANDARD_DRILL_POINT_ANGLE, SketchFeature, SweepFeature, ToolOperation,
};

/// The feature named `kind` `k`, e.g. Sketch 2.
fn feature(kind: Token, k: u32) -> Name {
    Name::numbered(None, kind, k)
}

/// A reference to region `k` of sketch `sketch`, as the sketch names its regions: twins of one created name, told
/// apart by their keys.
fn region(sketch: u32, k: u32) -> Reference {
    let owner = feature(Token::Sketch, sketch);
    let base = Name::created(owner.clone(), Token::Region, Vec::new());
    let key = Key {
        evidence: Evidence::Around(Vec::new()),
        rank: k,
        ambiguous: false,
    };
    let link = Link::new(LinkKind::Twin, owner, key, None);
    Reference::restore(EntityKind::Region, Name::linked(base, link))
}

/// A reference to entity `kind` `k` of sketch `sketch`, e.g. Sketch 1 / Line 3.
fn entity(sketch: u32, kind: Token, k: u32) -> Reference {
    Reference::restore(
        EntityKind::SketchEntity,
        Name::numbered(Some(feature(Token::Sketch, sketch)), kind, k),
    )
}

/// A reference to point `k` of sketch `sketch`.
fn point(sketch: u32, k: u32) -> Reference {
    Reference::restore(
        EntityKind::SketchPoint,
        Name::numbered(Some(feature(Token::Sketch, sketch)), Token::Point, k),
    )
}

/// A reference to construction plane `k`.
fn plane(k: u32) -> Reference {
    Reference::restore(EntityKind::Plane, feature(Token::Plane, k))
}

/// A reference to a face of extrusion `k`.
fn face(k: u32) -> Reference {
    Reference::restore(
        EntityKind::Face,
        Name::created(feature(Token::Extrude, k), Token::End, Vec::new()),
    )
}

/// An empty sketch feature `k` on `placement`.
fn sketch(k: u32, placement: PlaneChoice) -> Feature {
    let name = feature(Token::Sketch, k);
    let sketch = Sketch::new(name.clone(), BasePlane::Top.frame(false));
    Feature::Sketch(SketchFeature::new(name, placement, false, sketch))
}

/// Extrusion `k` of `regions`, blind by 5 mm.
fn extrusion(k: u32, regions: Vec<Reference>) -> Feature {
    Feature::Extrude(ExtrudeFeature::new(
        feature(Token::Extrude, k),
        regions,
        ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    ))
}

/// Construction plane `k` offset from Top.
fn construction_plane(k: u32) -> Feature {
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Top),
        distance: 5.0,
        reverse: false,
    };
    Feature::Plane(PlaneFeature::new(feature(Token::Plane, k), definition, false))
}

#[test]
fn a_sketch_consumes_the_construction_plane_it_lies_on_and_nothing_else() {
    assert_eq!(
        sketch(1, PlaneChoice::On(plane(2))).consumes(),
        [feature(Token::Plane, 2)]
    );
    assert!(sketch(1, PlaneChoice::Base(BasePlane::Front)).consumes().is_empty());
    assert!(
        sketch(1, PlaneChoice::On(face(1))).consumes().is_empty(),
        "a face belongs to its body, not to the sketch on it"
    );
}

#[test]
fn a_tool_feature_consumes_the_sketches_of_its_profiles_and_paths() {
    assert_eq!(
        extrusion(1, vec![region(2, 1), region(1, 1), region(2, 2)]).consumes(),
        [feature(Token::Sketch, 1), feature(Token::Sketch, 2)],
        "sorted, each once"
    );
    let revolution = Feature::Revolve(RevolveFeature::new(
        feature(Token::Revolve, 1),
        vec![region(1, 1)],
        entity(3, Token::Line, 1),
        RevolveExtent::OneSide(1.0),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    ));
    assert_eq!(
        revolution.consumes(),
        [feature(Token::Sketch, 1), feature(Token::Sketch, 3)],
        "a drawn axis consumes its own sketch"
    );
    let sweep = Feature::Sweep(SweepFeature::new(
        feature(Token::Sweep, 1),
        vec![region(1, 1)],
        vec![entity(2, Token::Line, 1), entity(2, Token::Arc, 1)],
        0.0,
        ProfileResult::Solid(ToolOperation::NewBody),
    ));
    assert_eq!(sweep.consumes(), [feature(Token::Sketch, 1), feature(Token::Sketch, 2)]);
    let edge = Reference::restore(
        EntityKind::Edge,
        Name::edge(vec![
            Name::created(feature(Token::Extrude, 1), Token::End, Vec::new()),
            Name::created(feature(Token::Extrude, 1), Token::Side, Vec::new()),
        ]),
    );
    let loft = Feature::Loft(LoftFeature::new(
        feature(Token::Loft, 1),
        vec![region(1, 1), region(4, 1)],
        Some(point(1, 2)),
        Vec::new(),
        vec![entity(5, Token::Line, 1), edge],
        LoftPoints::NONE,
        ProfileResult::Solid(ToolOperation::NewBody),
    ));
    assert_eq!(
        loft.consumes(),
        [
            feature(Token::Sketch, 1),
            feature(Token::Sketch, 4),
            feature(Token::Sketch, 5)
        ],
        "the sections and the guide drawn in a sketch, not the guide along an edge"
    );
}

#[test]
fn a_sweep_consumes_a_construction_curve_path_alongside_its_profile() {
    let path = feature(Token::Helix, 1);
    let sweep = Feature::Sweep(SweepFeature::new(
        feature(Token::Sweep, 1),
        vec![region(1, 1)],
        vec![Reference::restore(EntityKind::Curve, path.clone())],
        0.0,
        ProfileResult::Solid(ToolOperation::NewBody),
    ));
    assert_eq!(sweep.consumes(), [feature(Token::Sketch, 1), path]);
}

#[test]
fn a_hole_consumes_the_sketches_of_its_points() {
    let shape = HoleShape {
        diameter: 5.0,
        head: HoleHead::Plain,
        tip_angle: STANDARD_DRILL_POINT_ANGLE,
    };
    let hole = Feature::Hole(HoleFeature::new(
        feature(Token::Hole, 1),
        vec![point(3, 1), point(3, 2), point(1, 1)],
        shape,
        HoleStart::Sketch,
        HoleEnd::ThroughAll,
        false,
        Vec::new(),
        None,
    ));
    assert_eq!(hole.consumes(), [feature(Token::Sketch, 1), feature(Token::Sketch, 3)]);
}

#[test]
fn a_feature_that_only_refers_to_a_plane_or_bodies_consumes_nothing() {
    let mirror = Feature::Mirror(MirrorFeature::new(
        feature(Token::Mirror, 1),
        PlaneChoice::On(plane(1)),
        Seed::merged(Vec::new()),
        false,
    ));
    assert!(mirror.consumes().is_empty());
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::On(plane(1)),
        distance: 2.0,
        reverse: false,
    };
    let offset = Feature::Plane(PlaneFeature::new(feature(Token::Plane, 2), definition, false));
    assert!(
        offset.consumes().is_empty(),
        "a plane on a plane leaves its base a plane of its own"
    );
}

/// A part of Plane 1, Sketch 1 on it, Sketch 2 on Top, Extrusion 1 of Sketch 1, Extrusion 2 of both sketches and a
/// mirror in Plane 1, inserted without regenerating: what a feature consumes needs no state.
fn part() -> Part {
    let mut part = Part::new(Arc::new(Collect::default()));
    part.insert(construction_plane(1));
    part.insert(sketch(1, PlaneChoice::On(plane(1))));
    part.insert(sketch(2, PlaneChoice::Base(BasePlane::Top)));
    part.insert(extrusion(1, vec![region(1, 1)]));
    part.insert(extrusion(2, vec![region(1, 1), region(2, 1)]));
    part.insert(Feature::Mirror(MirrorFeature::new(
        feature(Token::Mirror, 1),
        PlaneChoice::On(plane(1)),
        Seed::merged(Vec::new()),
        false,
    )));
    part
}

#[test]
fn every_sketch_and_plane_belongs_to_the_first_feature_that_consumes_it() {
    let part = part();
    assert_eq!(
        part.consumers(),
        [Some(1), Some(3), Some(4), None, None, None],
        "Sketch 1 belongs to the first extrusion, not to the second that uses it too, and the mirror leaves Plane 1 \
         to the sketch"
    );
}

#[test]
fn suppressed_features_and_those_behind_the_marker_consume_as_the_others() {
    let mut part = part();
    let all = part.consumers();
    part.suppress(3, true);
    assert_eq!(part.consumers(), all);
    part.set_rollback(2);
    assert_eq!(part.consumers(), all);
}
