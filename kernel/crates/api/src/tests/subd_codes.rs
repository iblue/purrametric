//! The codes the open cage can send: every error that can reach the UI is built, mapped, and listed in the types the
//! protocol generates, so that the UI proves it has a text for each code in each language.

use std::collections::BTreeSet;

use pm_arena::Id;
use pm_face_algorithms::NoSides;
use pm_features::{FeatureError, SubdFailure};
use pm_naming::{Name, Token};
use pm_protocol::subd::{SubdElement, SubdKind};
use pm_subd::{Cage, CageEdgeId, CageError, CageFaceId, CageVertexId, Element, ObjError, Parameter, SubdError};

use crate::errors::error_view;
use crate::names::NameTable;
use crate::subd_errors::{Numbering, RequestMismatch, cage_error_view, obj_error_view, surface_error_view};

/// The names of the variants of the enum `name` in the source text of its definition, counted from the lines that start
/// a variant: four spaces and a capital letter, between the line that opens the enum and the one that closes it.
fn variants_in(source: &str, name: &str) -> usize {
    let opened = format!("pub enum {name} {{");
    let body = source
        .split_once(&opened)
        .unwrap_or_else(|| panic!("the source defines {name}"))
        .1;
    let body = body.split_once("\n}\n").expect("the enum ends").0;
    body.lines()
        .filter(|line| line.starts_with("    ") && line[4..].starts_with(|c: char| c.is_ascii_uppercase()))
        .count()
}

/// One value of every variant of [`CageError`] (parameters: the first), in the order of the definition.
fn cage_errors() -> Vec<CageError> {
    let v = CageVertexId::from_index(0);
    let e = CageEdgeId::from_index(0);
    let f = CageFaceId::from_index(0);
    let el = Element::Vertex(v);
    let p = Parameter::Length;
    vec![
        CageError::FaceTooFewCorners(f),
        CageError::FaceTooManyCorners(f),
        CageError::FaceRepeatsVertex { face: f, vertex: v },
        CageError::FaceVertexMissing { face: f, vertex: v },
        CageError::FaceSideWithoutEdge { face: f, side: 1 },
        CageError::EdgeEndsEqual(e),
        CageError::EdgeVertexMissing { edge: e, vertex: v },
        CageError::DuplicateEdge { edge: e, other: e },
        CageError::EdgeWithoutFaces(e),
        CageError::EdgeTooManyFaces(e),
        CageError::VertexIsolated(v),
        CageError::VertexNotAFan(v),
        CageError::EdgeNotOriented(e),
        CageError::ValenceTooHigh(v),
        CageError::PositionNotFinite(v),
        CageError::PositionOutsideModel(v),
        CageError::SharpnessOutOfRange(e),
        CageError::Frozen(v),
        CageError::SizeNotPositive(p),
        CageError::CountOutOfRange(p),
        CageError::ValueOutOfRange(p),
        CageError::TooFewElements { needed: 2 },
        CageError::NotManifold(el),
        CageError::StitchCounts { first: 1, second: 2 },
        CageError::RepeatedVertex(v),
        CageError::NotAChain { from: v, to: v },
        CageError::NotBoundary(e),
        CageError::NotInner(e),
        CageError::NotSeparated(e),
        CageError::WouldPinch(v),
        CageError::NoCrossingEdge(v),
        CageError::VertexNotOnEdge { vertex: v, edge: e },
        CageError::DegenerateFit,
        CageError::UnknownElement(el),
        CageError::EmptySelection,
        CageError::NotFinite(p),
        CageError::RatioOutOfRange(p),
        CageError::ZeroDirection,
        CageError::NoNormal(v),
        CageError::NoSurface(el),
        CageError::Unreachable(v),
        CageError::PullDiverged(v),
        CageError::NoTarget(v),
        CageError::FaceWithoutNormal(f),
        CageError::Orientation(e),
        CageError::NoBoundary,
        CageError::InsetTooLarge(f),
        CageError::NoRing(e),
        CageError::RingCrossesItself(f),
        CageError::NoFaceBeside(e),
        CageError::OffsetFace(f),
        CageError::OffsetTooLarge(e),
        CageError::NoCommonFace([el, el]),
        CageError::SameEdge(e),
        CageError::RepeatedPoint(el),
        CageError::ExactNeedsComponent(f),
        CageError::BevelTooLarge(e),
        CageError::BevelBoundary(e),
        CageError::BridgeCounts { first: 1, second: 2 },
        CageError::BridgeKinds([el, el]),
        CageError::NotALoop(e),
        CageError::GridCount(e),
        CageError::SymmetryAnchorMissing(1),
        CageError::SymmetryOverlap(f),
        CageError::SymmetryVertexOutside(v),
        CageError::SymmetryVertexOffPlane(v),
        CageError::SymmetryFaceInPlane(f),
        CageError::SymmetryBroken(v),
        CageError::SymmetryNotExpandable(el),
        CageError::PlanesNotPerpendicular,
        CageError::SymmetryConflict(f),
        CageError::NothingKept(f),
        CageError::NoSymmetry(f),
        CageError::NoSuchImage(el),
        CageError::NotMappable(p),
        CageError::SymmetricComponent(f),
        CageError::CurveNotMeasurable(p),
        CageError::CurveTooShort(p),
        CageError::SectionMismatch(1),
        CageError::SectionsTouch(1),
        CageError::CrossesAxis,
        CageError::PathUnsupported(p),
        CageError::SweepFolds,
        CageError::RailDegenerate,
        CageError::ZeroVolume,
        CageError::FaceNotClosed(1),
        CageError::SideCollapses(1),
        CageError::CornersInLine(1),
        CageError::RimsFold(1),
        CageError::NotARow(v),
        CageError::TargetEmpty,
        CageError::NoTangentPlane(v),
        CageError::TargetMismatch,
        CageError::ShapeOutsideModel,
    ]
}

/// One value of every [`Parameter`].
fn parameters() -> Vec<Parameter> {
    use Parameter::*;
    vec![
        Length,
        Width,
        Height,
        LengthFaces,
        WidthFaces,
        HeightFaces,
        Distance,
        Reach,
        Ratio,
        Strength,
        Steps,
        Sharpness,
        Motion,
        Radius,
        Coordinate,
        BevelWidth,
        Direction,
        Segments,
        Loops,
        Points,
        Twist,
        LoopLength,
        GridSide,
        Corner,
        Plane,
        Planes,
        Axis,
        Count,
        InnerRadius,
        TopRadius,
        MinorRadius,
        FacesAround,
        FacesAlong,
        Rings,
        Offset,
        Profiles,
        Path,
        Rail,
        Sections,
        Target,
        Chain,
        Sides,
        Angle,
        Mark,
        Extent,
        FacesBetween,
    ]
}

fn obj_errors() -> Vec<ObjError> {
    vec![
        ObjError::BadVertex { line: 1 },
        ObjError::BadFace { line: 1 },
        ObjError::FaceTooSmall { line: 1 },
        ObjError::FaceTooLarge { line: 1 },
        ObjError::FaceRepeatsVertex { line: 1 },
        ObjError::IndexOutOfRange { line: 1, index: 9 },
        ObjError::NotManifold { lines: vec![1, 2] },
        ObjError::NotOrientable { lines: [1, 2] },
        ObjError::Invalid(CageError::EmptySelection),
    ]
}

fn surface_errors() -> Vec<SubdError> {
    let f = CageFaceId::from_index(0);
    vec![
        SubdError::Fold { faces: vec![f] },
        SubdError::Degenerate { faces: vec![f] },
        SubdError::ZeroVolume { face: f },
        SubdError::Empty,
        SubdError::FanUnsupported {
            vertex: CageVertexId::from_index(0),
        },
    ]
}

fn mismatches() -> Vec<RequestMismatch> {
    let element = SubdElement {
        kind: SubdKind::Vertex,
        number: 1,
        image: 0,
    };
    vec![
        RequestMismatch::UnknownElement(element),
        RequestMismatch::WrongKind {
            element,
            expected: SubdKind::Vertex,
        },
        RequestMismatch::WrongKind {
            element,
            expected: SubdKind::Edge,
        },
        RequestMismatch::WrongKind {
            element,
            expected: SubdKind::Face,
        },
        RequestMismatch::NotFinite("offset"),
        RequestMismatch::BadFrame("plane"),
        RequestMismatch::ZeroDirection("direction"),
        RequestMismatch::Obj(ObjError::BadVertex { line: 1 }),
        RequestMismatch::AssociativeOnImage(element),
        RequestMismatch::NothingLeft,
    ]
}

fn failures() -> Vec<SubdFailure> {
    let name = || Name::numbered(None, Token::Subd, 1);
    vec![
        SubdFailure::Fold { faces: vec![name()] },
        SubdFailure::Degenerate { faces: vec![name()] },
        SubdFailure::ZeroVolume { face: name() },
        SubdFailure::FanUnsupported { vertex: name() },
        SubdFailure::NotAChain { curves: vec![name()] },
        SubdFailure::NotOneChain { chains: vec![name()] },
        SubdFailure::NoFaceBeside { target: name() },
        SubdFailure::FaceWithoutSides {
            face: name(),
            reason: NoSides::Corners(5),
        },
        SubdFailure::FaceWithoutSides {
            face: name(),
            reason: NoSides::RimCorners(4),
        },
        SubdFailure::FaceWithoutSides {
            face: name(),
            reason: NoSides::Loops(3),
        },
        SubdFailure::FaceWithoutSides {
            face: name(),
            reason: NoSides::Rings,
        },
        SubdFailure::MatchChainGone {
            index: 0,
            vertices: vec![name()],
        },
        SubdFailure::Match {
            index: 0,
            error: CageError::NotBoundary(CageEdgeId::from_index(0)),
            elements: vec![name()],
        },
    ]
}

#[test]
fn every_error_that_can_reach_the_ui_has_a_sample_here() {
    assert_eq!(
        cage_errors().len(),
        variants_in(include_str!("../../../subd/src/error.rs"), "CageError")
    );
    assert_eq!(
        parameters().len(),
        variants_in(include_str!("../../../subd/src/error.rs"), "Parameter")
    );
    assert_eq!(
        obj_errors().len(),
        variants_in(include_str!("../../../subd/src/obj.rs"), "ObjError")
    );
    assert_eq!(
        surface_errors().len(),
        variants_in(include_str!("../../../subd/src/subd_error.rs"), "SubdError")
    );
    // Three kinds of element make three samples of one variant.
    assert_eq!(
        mismatches().len(),
        variants_in(include_str!("../subd_errors.rs"), "RequestMismatch") + 2
    );
    // The four reasons why a Face has no sides make four samples of one variant.
    assert_eq!(
        failures().len(),
        variants_in(include_str!("../../../features/src/subd.rs"), "SubdFailure") + 3
    );
    assert_eq!(
        4,
        variants_in(include_str!("../../../face-algorithms/src/sides.rs"), "NoSides")
    );
}

#[test]
fn the_codes_of_every_error_are_distinct_and_listed_in_the_generated_types() {
    let cage = Cage::new();
    let numbering = Numbering::of_domain(&cage);
    let mut codes: BTreeSet<String> = BTreeSet::new();
    for error in cage_errors() {
        let view = cage_error_view(&error, numbering);
        assert!(view.code.starts_with("Cage."), "{}", view.code);
        assert!(
            codes.insert(view.code.clone()),
            "the code {} is another error's too",
            view.code
        );
    }
    for error in obj_errors() {
        codes.insert(obj_error_view(&error).code);
    }
    for error in surface_errors() {
        codes.insert(surface_error_view(&error, numbering).code);
    }
    for mismatch in mismatches() {
        codes.insert(mismatch.view().code);
    }
    // The code of an error of the cage is the same whatever parameter it is about but its last segment.
    for parameter in parameters() {
        let view = cage_error_view(&CageError::SizeNotPositive(parameter), numbering);
        assert!(view.code.starts_with("Cage.SizeNotPositive."), "{}", view.code);
    }
    let mut names = NameTable::new();
    let feature_codes: BTreeSet<String> = failures()
        .into_iter()
        .map(|failure| error_view(&FeatureError::Subd(failure), &mut names).code)
        .collect();
    assert!(feature_codes.iter().all(|c| c.starts_with("Subd.")));
    // What the errors of the cage and of its elements are called in the dictionaries of the UI, listed with the
    // protocol's types so that a test on that side finds every code a text is owed for.
    let parameter_names: BTreeSet<String> = parameters()
        .into_iter()
        .map(|p| cage_error_view(&CageError::SizeNotPositive(p), numbering).code)
        .map(|c| c.rsplit('.').next().expect("a segment").to_string())
        .collect();
    let list = |items: &BTreeSet<String>| items.iter().map(|item| format!("  '{item}',\n")).collect::<String>();
    let text = format!(
        "// Generated by pm-api (test the_codes_of_every_error_are_distinct_and_listed_in_the_generated_types). Do not \
         edit.\n\n\
         /** The codes of the errors of the open cage that reach the UI as a `SubdErrorView`, one of every variant. */\n\
         export const SUBD_ERROR_CODES: readonly string[] = [\n{}];\n\n\
         /** The parameters an error of the cage can be about: the last segment of the code of a parametric error. */\n\
         export const SUBD_PARAMETERS: readonly string[] = [\n{}];\n\n\
         /** The codes of the failures of a Subd feature, as `ErrorView`s of the part. */\n\
         export const SUBD_FEATURE_CODES: readonly string[] = [\n{}];\n",
        list(&codes),
        list(&parameter_names),
        list(&feature_codes),
    );
    let dir = std::env::var("TS_RS_EXPORT_DIR").expect("set in .cargo/config.toml");
    std::fs::write(std::path::Path::new(&dir).join("SubdErrorCodes.ts"), text).expect("the generated dir is writable");
}
