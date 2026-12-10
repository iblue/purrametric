//! The spans: every section of work the kernel brackets in the trace.

use crate::record::TraceLevel;

/// A section of work, top to bottom by the layer that opens it. A new span is added here, in its layer's group.
///
/// `Feature` carries no name: the name of a feature belongs to a layer above the trace. The recording carries it
/// instead ([`crate::TraceRecord::feature`]), as text for developers, and there is exactly one feature span per
/// recording.
///
/// The spans of intersections carry the kinds of their objects as static texts of the layer that opens them, the
/// identifiers of the variants as in the source: this crate knows no curves and surfaces, and a text costs nothing to
/// copy.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Span {
    /// Features: the whole feature, opened at the boundary.
    Feature,
    /// Features: naming at the end of a feature.
    Naming,
    /// Features: the full check of one body the feature created or changed, at its end.
    FeatureCheck,
    /// Operations: a planar sheet from a profile.
    PlanarSheet,
    /// Operations: a sheet from a polygon in the parameter plane of a surface.
    SurfaceSheet,
    /// Operations: an extrusion.
    Extrude,
    /// Operations: a revolution.
    Revolve,
    /// Operations: a sweep along a path.
    Sweep,
    /// Operations: a loft through sections.
    Loft,
    /// Operations: the import of solids from a boundary description.
    Import,
    /// Operations: the table of an arrangement of faces, its phases 1 to 4: the candidate pairs, the answers of all
    /// pairs, the cuts of the faces and the groups of the points.
    ArrangementTable,
    /// Operations: phase 2 of the table of an arrangement for one pair below face against face (a vertex or an edge
    /// against a vertex, an edge or a face): its events and the sections of edges lying on the other participant.
    ArrangementEvents,
    /// Operations: phase 3 of the table of an arrangement for one pair of faces: the pieces of the intersection of
    /// their surfaces between the events, or the two faces lying on each other.
    ArrangementCut,
    /// Operations: phase 3b of the table of an arrangement: the events of every cut piece on the third faces whose
    /// boxes meet it.
    ArrangementEventsOnCuts,
    /// Operations: phase 4 of the table of an arrangement: all points in groups, the cut pieces split at the groups of
    /// their events on them.
    ArrangementGroup,
    /// Operations: the plan of the imprinting of an arrangement, from its table, before the world changes.
    ArrangementPlan,
    /// Operations: the imprinting of an arrangement: its plan carried out on the world.
    ArrangementImprint,
    /// Operations: the joining of the imprinted participants of an arrangement along their cut edges.
    ArrangementJoin,
    /// Operations: a boolean.
    Boolean,
    /// Operations: the classification of a boolean: every region of the imprinted operands inside, outside or on.
    BooleanClassify,
    /// Operations: the assembly of a boolean: the chosen pieces joined into shells and bodies.
    BooleanAssemble,
    /// Operations: the check of the topology at the end of a boolean.
    BooleanCheck,
    /// Operations: the region two solids share and where they touch, the boolean's classification of the pair.
    SharedRegion,
    /// Operations: the check which solids share volume: the broad phase and the pairs it leaves.
    Interference,
    /// Operations: merging the faces side by side on one surface across the edges an operation passes.
    MergeFaces,
    /// Operations: a blend.
    Blend,
    /// Operations: phase A of the blend, the definition.
    BlendDefinition,
    /// Operations: phase B of the blend, the geometry.
    BlendGeometry,
    /// Operations: in phase B of the blend, the blend surface of one edge of a chain.
    BlendOfEdge,
    /// Operations: in phase B of the blend, one piece of the sheet: the blend of one edge over its range, its contact
    /// curves traced against the loops of their supports, and its rims.
    BlendPiece,
    /// Operations: in phase B of the blend, the changes of support of all pieces: where a contact curve leaves its
    /// support over an edge, the pieces beyond it.
    BlendChangeSupports,
    /// Operations: inside [`Span::BlendChangeSupports`], the walk of one piece beyond one change of its support.
    BlendWalkBeyond,
    /// Operations: phase C of the blend, sewing.
    BlendSew,
    /// Operations: phase D of the blend, the check.
    BlendCheck,
    /// Operations: the plan of a skin (offset surface, hollow, thicken): all its new geometry, before the world
    /// changes.
    SkinPlan,
    /// Operations: phase 1 of the plan of a skin: the points of its new edges and vertices.
    SkinPoints,
    /// Operations: phase 2 of the plan of a skin: the offsets of the surfaces of its faces.
    SkinFaces,
    /// Operations: phase 3 of the plan of a skin: the new curves of its edges.
    SkinEdges,
    /// Operations: phase 4 of the plan of a skin: its new vertices on those edges, the ranges of the edges between
    /// them, the step faces and the check that its loops keep their sides.
    SkinVertices,
    /// Operations: the body of a skin built from its plan.
    SkinBuild,
    /// Analysis: tessellation.
    Tessellation,
    /// Analysis: mass properties.
    MassProperties,
    /// Analysis: the deep check.
    DeepCheck,
    /// Face algorithms: the crossings of a curve on the surface of a face with the boundary of the face.
    Crossings,
    /// Face algorithms: whether two faces whose surfaces meet along a ring lie on each other, and how they face.
    FaceCoincidence,
    /// Face algorithms: the intersection of two faces, the pieces of the intersection of their surfaces in both.
    FaceIntersection,
    /// Sketch: solving a sketch.
    SketchSolve,
    /// Geometric algorithms: the curve in the parameter plane of a surface on which a curve in space lies, fitted.
    PCurveOnSurface,
    /// Geometric algorithms: one intersection of two surfaces, with the kinds of both (e.g. `"Plane"`, `"Blend"`),
    /// from [`TraceLevel::Calls`].
    SurfaceIntersection(&'static str, &'static str),
    /// Geometric algorithms: one intersection of a curve and a surface, with the kinds of both (e.g. `"Circle"`,
    /// `"Torus"`), from [`TraceLevel::Calls`].
    CurveSurfaceIntersection(&'static str, &'static str),
    /// Geometric algorithms: the way an intersection without a closed form takes (e.g. `"Implicit"`, `"General"`),
    /// directly inside the span of the intersection, from [`TraceLevel::Calls`]. An intersection without it took its
    /// closed form.
    IntersectionWay(&'static str),
    /// Geometry: the fit of a B-spline curve, open or closed, to an exact curve.
    CurveFit,
    /// Geometry: the fit of a B-spline surface to an exact surface.
    SurfaceFit,
    /// All layers: one slot of a parallel phase, see [`crate::TraceFork`].
    Slot(u32),
}

impl Span {
    /// The identifier of the span, as in the source, without its data (e.g. `"ArrangementCut"`, `"Slot"`).
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn name(self) -> &'static str {
        match self {
            Span::Feature => "Feature",
            Span::Naming => "Naming",
            Span::FeatureCheck => "FeatureCheck",
            Span::PlanarSheet => "PlanarSheet",
            Span::SurfaceSheet => "SurfaceSheet",
            Span::Extrude => "Extrude",
            Span::Revolve => "Revolve",
            Span::Sweep => "Sweep",
            Span::Loft => "Loft",
            Span::Import => "Import",
            Span::ArrangementTable => "ArrangementTable",
            Span::ArrangementEvents => "ArrangementEvents",
            Span::ArrangementCut => "ArrangementCut",
            Span::ArrangementEventsOnCuts => "ArrangementEventsOnCuts",
            Span::ArrangementGroup => "ArrangementGroup",
            Span::ArrangementPlan => "ArrangementPlan",
            Span::ArrangementImprint => "ArrangementImprint",
            Span::ArrangementJoin => "ArrangementJoin",
            Span::Boolean => "Boolean",
            Span::BooleanClassify => "BooleanClassify",
            Span::BooleanAssemble => "BooleanAssemble",
            Span::BooleanCheck => "BooleanCheck",
            Span::SharedRegion => "SharedRegion",
            Span::Interference => "Interference",
            Span::MergeFaces => "MergeFaces",
            Span::Blend => "Blend",
            Span::BlendDefinition => "BlendDefinition",
            Span::BlendGeometry => "BlendGeometry",
            Span::BlendOfEdge => "BlendOfEdge",
            Span::BlendPiece => "BlendPiece",
            Span::BlendChangeSupports => "BlendChangeSupports",
            Span::BlendWalkBeyond => "BlendWalkBeyond",
            Span::BlendSew => "BlendSew",
            Span::BlendCheck => "BlendCheck",
            Span::SkinPlan => "SkinPlan",
            Span::SkinPoints => "SkinPoints",
            Span::SkinFaces => "SkinFaces",
            Span::SkinEdges => "SkinEdges",
            Span::SkinVertices => "SkinVertices",
            Span::SkinBuild => "SkinBuild",
            Span::Tessellation => "Tessellation",
            Span::MassProperties => "MassProperties",
            Span::DeepCheck => "DeepCheck",
            Span::Crossings => "Crossings",
            Span::FaceCoincidence => "FaceCoincidence",
            Span::FaceIntersection => "FaceIntersection",
            Span::SketchSolve => "SketchSolve",
            Span::PCurveOnSurface => "PCurveOnSurface",
            Span::SurfaceIntersection(..) => "SurfaceIntersection",
            Span::CurveSurfaceIntersection(..) => "CurveSurfaceIntersection",
            Span::IntersectionWay(_) => "IntersectionWay",
            Span::CurveFit => "CurveFit",
            Span::SurfaceFit => "SurfaceFit",
            Span::Slot(_) => "Slot",
        }
    }

    /// The lowest level at which the span is recorded: [`TraceLevel::Calls`] for the calls of intersections and their
    /// ways, which come by the ten thousand in one feature, [`TraceLevel::Spans`] for the phases.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn recorded_from(self) -> TraceLevel {
        match self {
            Span::SurfaceIntersection(..) | Span::CurveSurfaceIntersection(..) | Span::IntersectionWay(_) => {
                TraceLevel::Calls
            }
            Span::Feature
            | Span::Naming
            | Span::FeatureCheck
            | Span::PlanarSheet
            | Span::SurfaceSheet
            | Span::Extrude
            | Span::Revolve
            | Span::Sweep
            | Span::Loft
            | Span::Import
            | Span::ArrangementTable
            | Span::ArrangementEvents
            | Span::ArrangementCut
            | Span::ArrangementEventsOnCuts
            | Span::ArrangementGroup
            | Span::ArrangementPlan
            | Span::ArrangementImprint
            | Span::ArrangementJoin
            | Span::Boolean
            | Span::BooleanClassify
            | Span::BooleanAssemble
            | Span::BooleanCheck
            | Span::SharedRegion
            | Span::Interference
            | Span::MergeFaces
            | Span::Blend
            | Span::BlendDefinition
            | Span::BlendGeometry
            | Span::BlendOfEdge
            | Span::BlendPiece
            | Span::BlendChangeSupports
            | Span::BlendWalkBeyond
            | Span::BlendSew
            | Span::BlendCheck
            | Span::SkinPlan
            | Span::SkinPoints
            | Span::SkinFaces
            | Span::SkinEdges
            | Span::SkinVertices
            | Span::SkinBuild
            | Span::Tessellation
            | Span::MassProperties
            | Span::DeepCheck
            | Span::Crossings
            | Span::FaceCoincidence
            | Span::FaceIntersection
            | Span::SketchSolve
            | Span::PCurveOnSurface
            | Span::CurveFit
            | Span::SurfaceFit
            | Span::Slot(_) => TraceLevel::Spans,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn name_drops_the_data() {
        assert_eq!(Span::Slot(17).name(), "Slot");
        assert_eq!(Span::BlendSew.name(), "BlendSew");
        assert_eq!(format!("{:?}", Span::MassProperties), Span::MassProperties.name());
        assert_eq!(
            format!("{:?}", Span::ArrangementEventsOnCuts),
            Span::ArrangementEventsOnCuts.name()
        );
        assert_eq!(
            Span::SurfaceIntersection("Plane", "Blend").name(),
            "SurfaceIntersection"
        );
        assert_eq!(Span::IntersectionWay("Implicit").name(), "IntersectionWay");
    }

    #[test]
    fn only_the_calls_of_intersections_wait_for_their_level() {
        assert_eq!(Span::Blend.recorded_from(), TraceLevel::Spans);
        assert_eq!(Span::Slot(3).recorded_from(), TraceLevel::Spans);
        assert_eq!(Span::ArrangementEvents.recorded_from(), TraceLevel::Spans);
        assert_eq!(Span::CurveFit.recorded_from(), TraceLevel::Spans);
        assert_eq!(
            Span::SurfaceIntersection("Plane", "Blend").recorded_from(),
            TraceLevel::Calls
        );
        assert_eq!(
            Span::CurveSurfaceIntersection("Line", "Torus").recorded_from(),
            TraceLevel::Calls
        );
        assert_eq!(Span::IntersectionWay("General").recorded_from(), TraceLevel::Calls);
    }
}
