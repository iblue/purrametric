//! The spans: every section of work the kernel brackets in the trace.

/// A section of work, top to bottom by the layer that opens it. A new span is added here, in its layer's group.
///
/// `Feature` carries no name: the name of a feature belongs to a layer above the trace. The recording carries it
/// instead ([`crate::TraceRecord::feature`]), as text for developers, and there is exactly one feature span per
/// recording. Rejected: an index of the feature (unreadable in a log), a type parameter for the name (it would spread
/// through every recording and sink).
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
            Span::Slot(_) => "Slot",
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
    }
}
