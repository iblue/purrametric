//! The spans: every section of work the kernel brackets in the trace.

use crate::record::TraceLevel;

/// A section of work, top to bottom by the layer that opens it. A new span is added here, in its layer's group.
///
/// `Feature` carries no name: the name of a feature belongs to a layer above the trace. The recording carries it
/// instead ([`crate::TraceRecord::feature`]), as text for developers, and there is exactly one feature span per
/// recording. Rejected: an index of the feature (unreadable in a log), a type parameter for the name (it would spread
/// through every recording and sink).
///
/// The spans of intersections carry the kinds of their objects as static texts of the layer that opens them, the
/// identifiers of the variants as in the source: this crate knows no curves and surfaces, and a text costs nothing to
/// copy. Rejected: the index of the variant (unreadable in a log, and its meaning would live in another crate).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Span {
    /// Features: the whole feature, opened at the boundary.
    Feature,
    /// Features: naming at the end of a feature.
    Naming,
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
    /// Operations: a boolean.
    Boolean,
    /// Operations: phase 1 of the boolean, presorting.
    BooleanPresort,
    /// Operations: phase 2 of the boolean, events.
    BooleanEvents,
    /// Operations: phase 3 of the boolean, intersection curves.
    BooleanCurves,
    /// Operations: phase 4 of the boolean, grouping.
    BooleanGroup,
    /// Operations: phase 5 of the boolean, imprinting.
    BooleanImprint,
    /// Operations: phase 6 of the boolean, classification.
    BooleanClassify,
    /// Operations: phase 7 of the boolean, assembly.
    BooleanAssemble,
    /// Operations: phase 8 of the boolean, the check.
    BooleanCheck,
    /// Operations: a blend.
    Blend,
    /// Operations: phase A of the blend, the definition.
    BlendDefinition,
    /// Operations: phase B of the blend, the geometry.
    BlendGeometry,
    /// Operations: phase C of the blend, sewing.
    BlendSew,
    /// Operations: phase D of the blend, the check.
    BlendCheck,
    /// Analysis: tessellation.
    Tessellation,
    /// Analysis: mass properties.
    MassProperties,
    /// Analysis: the deep check.
    DeepCheck,
    /// Sketch: solving a sketch.
    SketchSolve,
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
    /// Geometry: one approximation of a surface by a patch over a region, from [`TraceLevel::Pieces`]. `kind` is the
    /// kind of the surface (e.g. `"GuidedLoft"`); `surface` the hash of its bits, equal for two surfaces of equal value
    /// whichever object holds them, so that the patches of one surface can be told from those of another across calls;
    /// `region` the bits of the ends of the region in the order u min, v min, u max, v max. Bits, not numbers: the
    /// span is compared and hashed as a whole, and the region is only told apart, never computed with, in this crate.
    SurfaceApproximation {
        /// The kind of the surface, the identifier of its variant.
        kind: &'static str,
        /// The hash of the bits of the surface.
        surface: u64,
        /// The bits of u min, v min, u max and v max of the region.
        region: [u64; 4],
    },
    /// All layers: one slot of a parallel phase, see [`crate::TraceFork`].
    Slot(u32),
}

impl Span {
    /// The identifier of the span, as in the source, without its data (e.g. `"BooleanCurves"`, `"Slot"`).
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn name(self) -> &'static str {
        match self {
            Span::Feature => "Feature",
            Span::Naming => "Naming",
            Span::PlanarSheet => "PlanarSheet",
            Span::SurfaceSheet => "SurfaceSheet",
            Span::Extrude => "Extrude",
            Span::Revolve => "Revolve",
            Span::Sweep => "Sweep",
            Span::Loft => "Loft",
            Span::Import => "Import",
            Span::Boolean => "Boolean",
            Span::BooleanPresort => "BooleanPresort",
            Span::BooleanEvents => "BooleanEvents",
            Span::BooleanCurves => "BooleanCurves",
            Span::BooleanGroup => "BooleanGroup",
            Span::BooleanImprint => "BooleanImprint",
            Span::BooleanClassify => "BooleanClassify",
            Span::BooleanAssemble => "BooleanAssemble",
            Span::BooleanCheck => "BooleanCheck",
            Span::Blend => "Blend",
            Span::BlendDefinition => "BlendDefinition",
            Span::BlendGeometry => "BlendGeometry",
            Span::BlendSew => "BlendSew",
            Span::BlendCheck => "BlendCheck",
            Span::Tessellation => "Tessellation",
            Span::MassProperties => "MassProperties",
            Span::DeepCheck => "DeepCheck",
            Span::SketchSolve => "SketchSolve",
            Span::SurfaceIntersection(..) => "SurfaceIntersection",
            Span::CurveSurfaceIntersection(..) => "CurveSurfaceIntersection",
            Span::IntersectionWay(_) => "IntersectionWay",
            Span::SurfaceApproximation { .. } => "SurfaceApproximation",
            Span::Slot(_) => "Slot",
        }
    }

    /// The lowest level at which the span is recorded: [`TraceLevel::Calls`] for the calls of intersections and their
    /// ways, which come by the ten thousand in one feature, [`TraceLevel::Pieces`] for the approximations of surfaces,
    /// which come by the hundred thousand, [`TraceLevel::Spans`] for the phases.
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn recorded_from(self) -> TraceLevel {
        match self {
            Span::SurfaceIntersection(..) | Span::CurveSurfaceIntersection(..) | Span::IntersectionWay(_) => {
                TraceLevel::Calls
            }
            Span::SurfaceApproximation { .. } => TraceLevel::Pieces,
            Span::Feature
            | Span::Naming
            | Span::PlanarSheet
            | Span::SurfaceSheet
            | Span::Extrude
            | Span::Revolve
            | Span::Sweep
            | Span::Loft
            | Span::Import
            | Span::Boolean
            | Span::BooleanPresort
            | Span::BooleanEvents
            | Span::BooleanCurves
            | Span::BooleanGroup
            | Span::BooleanImprint
            | Span::BooleanClassify
            | Span::BooleanAssemble
            | Span::BooleanCheck
            | Span::Blend
            | Span::BlendDefinition
            | Span::BlendGeometry
            | Span::BlendSew
            | Span::BlendCheck
            | Span::Tessellation
            | Span::MassProperties
            | Span::DeepCheck
            | Span::SketchSolve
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
            Span::SurfaceIntersection("Plane", "Blend").name(),
            "SurfaceIntersection"
        );
        assert_eq!(Span::IntersectionWay("Implicit").name(), "IntersectionWay");
        assert_eq!(approximation().name(), "SurfaceApproximation");
    }

    fn approximation() -> Span {
        Span::SurfaceApproximation {
            kind: "GuidedLoft",
            surface: 7,
            region: [0, 1, 2, 3],
        }
    }

    #[test]
    fn only_the_calls_of_intersections_and_the_approximations_wait_for_their_levels() {
        assert_eq!(Span::Blend.recorded_from(), TraceLevel::Spans);
        assert_eq!(Span::Slot(3).recorded_from(), TraceLevel::Spans);
        assert_eq!(
            Span::SurfaceIntersection("Plane", "Blend").recorded_from(),
            TraceLevel::Calls
        );
        assert_eq!(
            Span::CurveSurfaceIntersection("Line", "Torus").recorded_from(),
            TraceLevel::Calls
        );
        assert_eq!(Span::IntersectionWay("General").recorded_from(), TraceLevel::Calls);
        assert_eq!(approximation().recorded_from(), TraceLevel::Pieces);
        assert!(TraceLevel::Calls < TraceLevel::Pieces && TraceLevel::Pieces < TraceLevel::Steps);
    }
}
