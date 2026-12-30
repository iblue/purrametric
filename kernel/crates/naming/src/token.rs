//! Tokens: the kinds of features, sketch entities and derivations, and the roles of created objects. And the counters
//! that number features and sketch objects.

use crate::FIRST_NUMBER;

/// No token has this value. Memory filled with zeros stands out as an error.
pub const TOKEN_INVALID: u16 = 0;

/// A kind of feature, sketch entity or derivation, or a role, stored as `u16`.
///
/// Every value is part of the file format: it is never changed and never reused. New tokens are appended at the end.
/// A test checks that no value was changed or assigned twice.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u16)]
pub enum Token {
    /// Feature.
    Sketch = 1,
    /// Feature.
    Extrude = 2,
    /// Feature, reserved and not assigned: an extrude with `Remove` removes material.
    Cut = 3,
    /// Feature.
    Revolve = 4,
    /// Feature.
    Sweep = 5,
    /// Feature.
    Loft = 6,
    /// Feature.
    Fillet = 7,
    /// Feature.
    Chamfer = 8,
    /// Feature.
    Hollow = 9,
    /// Feature.
    Thicken = 10,
    /// Feature.
    Fill = 11,
    /// Feature, reserved and not assigned: the patterns are `LinearPattern` and `CircularPattern`.
    Pattern = 12,
    /// Feature.
    Mirror = 13,
    /// Feature.
    Boolean = 14,
    /// Feature.
    SplitBody = 15,
    /// Feature.
    SplitFace = 16,
    /// Feature.
    Draft = 17,
    /// Feature.
    OffsetFace = 18,
    /// Feature.
    MoveFace = 19,
    /// Feature.
    DeleteFace = 20,
    /// Feature.
    Knit = 21,
    /// Feature.
    MergeFaces = 22,
    /// Feature.
    Import = 23,
    /// Entity of a sketch.
    Point = 24,
    /// Entity of a sketch.
    Line = 25,
    /// Entity of a sketch.
    Circle = 26,
    /// Entity of a sketch.
    Arc = 27,
    /// Entity of a sketch.
    Ellipse = 28,
    /// Entity of a sketch.
    EllipticalArc = 29,
    /// Entity of a sketch.
    InterpolatingSpline = 30,
    /// Entity of a sketch.
    ControlPointSpline = 31,
    /// Derivation in a sketch from the model.
    Convert = 32,
    /// Derivation in a sketch from the model; role: the offset of a face, a wall of a hollow.
    Offset = 33,
    /// Role: entity of a derivation.
    Projected = 34,
    /// Role: corner of an offset in a sketch, corner face of a blend.
    Corner = 35,
    /// Role: region of a sketch.
    Region = 36,
    /// Role.
    Side = 37,
    /// Role.
    Start = 38,
    /// Role.
    End = 39,
    /// Role: boundary edge of a sheet.
    StartEdge = 40,
    /// Role: boundary edge of a sheet.
    EndEdge = 41,
    /// Role: boundary edge of a sheet.
    SideEdge = 42,
    /// Role.
    Blend = 43,
    /// Role.
    Inner = 44,
    /// Role.
    Front = 45,
    /// Role.
    Back = 46,
    /// Role.
    Patch = 47,
    /// Role.
    Copy = 48,
    /// Role: imported face.
    Face = 49,
    /// Role: body.
    Body = 50,
    /// Point of a sketch (the coordinates, not the entity `Point`).
    SketchPoint = 51,
    /// Constraint of a sketch.
    Constraint = 52,
    /// The origin of a sketch: the fixed point (0, 0) every sketch has.
    Origin = 53,
    /// Role: the centre of a circle or an arc derived in a sketch from an edge, which has no vertex there.
    Center = 54,
    /// Role: the point in the middle of an arc derived in a sketch from an edge, which fixes its direction.
    Mid = 55,
    /// Derivation in a sketch from the model: where curves cross the plane of the sketch.
    Intersection = 56,
    /// Role: a point where a curve crosses the plane of a sketch.
    Pierce = 57,
    /// Role: the end of the major semi-axis of an ellipse derived in a sketch.
    Major = 58,
    /// Role: the end of the minor semi-axis of an ellipse derived in a sketch.
    Minor = 59,
    /// Derivation in a sketch from the model: the outline of curved faces seen along the normal of the sketch.
    Silhouette = 60,
    /// Feature: a construction plane.
    Plane = 61,
    /// Feature: holes at points of sketches.
    Hole = 62,
    /// Role: the cylinder of a hole.
    Bore = 63,
    /// Role: the cylinder of the counterbore of a hole.
    Counterbore = 64,
    /// Role: the floor of the counterbore of a hole.
    Shoulder = 65,
    /// Role: the cone of the countersink of a hole.
    Countersink = 66,
    /// Role: the cylinder in front of the countersink of a hole, through which its tool comes from behind.
    Entry = 67,
    /// Role: the cone of the drill point at the bottom of a blind hole.
    Tip = 68,
    /// Feature: bodies removed from the part.
    DeleteBody = 69,
    /// Feature: sheets trimmed at a tool, a body or a plane.
    TrimSurface = 70,
    /// Feature: boundary edges of sheets moved outward by a distance.
    ExtendSurface = 71,
    /// Feature: planar faces bounded by curves that close in one plane.
    PlanarSurface = 72,
    /// The offset surface feature: faces moved by a distance along their normals, as a new sheet.
    OffsetSurface = 73,
    /// Feature: copies of bodies along one or two directions.
    LinearPattern = 74,
    /// Feature: copies of bodies turned about an axis.
    CircularPattern = 75,
    /// Instance of a pattern: numbered by its index along a direction, owned by the pattern or by the instance of the
    /// first direction.
    Instance = 76,
    /// Feature: bodies moved by a rigid motion, in place or as copies.
    Transform = 77,
    /// Entity of a sketch: a text set in a font.
    Text = 78,
    /// A curve of a text in a sketch: one piece of the outline of its glyphs, numbered through the text.
    Stroke = 79,
    /// Feature: a construction point.
    ConstructionPoint = 80,
    /// Feature: a meowNURBS fill, the fairest NURBS surface through a closed boundary of edges and curves.
    MeowNurbs = 81,
    /// Feature: a sketch in the space of the part, whose points have three coordinates.
    SpatialSketch = 82,
    /// Entity of a sketch: a curve taken from outside the sketch as it is, which its points do not define.
    FixedCurve = 83,
    /// Entity of a sketch: a plane in a spatial sketch, one of its frame or taken from outside it, which points and
    /// lines are put on.
    FixedPlane = 84,
    /// Derivation of a sketch: the planes of construction planes and planar faces taken into a 3D sketch.
    TakenPlane = 85,
    /// Feature: a helix, a construction curve about the axis of a circle.
    Helix = 86,
    /// Feature: a sketch on Faces that are not planar, laid flat (Surface Sketch).
    SurfaceSketch = 87,
    /// Derivation of a sketch: the boundary of the Faces of a Surface Sketch, its Edges that join nothing, laid flat;
    /// role: the boundary of the disc in the plane of a sketch within which a rib grows from its chain.
    Boundary = 88,
    /// Feature: the Faces of a Surface Sketch split along its curves; role: an Edge of the split, named after the
    /// entities lying on it, or one along which a rebuilt Face is cut, named after the Face and the Vertices it runs
    /// from.
    SplitLine = 89,
    /// Role: a curve in which the surface of a face cuts the plane of a sketch, within the face, ranked among the cuts
    /// of the face.
    Section = 90,
    /// Feature: a subdivision surface, whose control cage is edited in a mode of its own and converted into bodies.
    Subd = 91,
    /// Element of the control cage of a subdivision surface: a vertex, numbered through the feature.
    CageVertex = 92,
    /// Element of the control cage of a subdivision surface: an edge, numbered through the feature.
    CageEdge = 93,
    /// Element of the control cage of a subdivision surface: a face, numbered through the feature.
    CageFace = 94,
    /// Role: the face of a subdivision surface that caps the surface around an irregular vertex of its cage.
    VertexCap = 95,
    /// Role: the face of a subdivision surface that caps the surface around the centre of a cage face that is not a
    /// quad.
    FaceCap = 96,
    /// Object of an assembly: a component, one use of a definition placed by a pose.
    Component = 97,
    /// Object of an assembly: a mate, a relation between components; one token for every kind of mate, so that a
    /// mate keeps its name when its kind is edited.
    Mate = 98,
    /// Object of an assembly: a linear pattern of components.
    ComponentLinearPattern = 99,
    /// Object of an assembly: a circular pattern of components.
    ComponentCircularPattern = 100,
    /// Object of an assembly: the mirrored components of seeds in a plane.
    ComponentMirror = 101,
    /// Object of an assembly: an exploded view, steps that move occurrences for display only.
    ExplodedView = 102,
    /// Object of an assembly: one step of an exploded view.
    ExplodeStep = 103,
    /// Creator of the objects of a mirrored definition of an assembly, the mirror image of another definition: its
    /// objects are the copies of those of the original under it.
    MirroredDefinition = 104,
    /// Feature: a curve of a sketch or a curve feature projected along a direction onto Faces.
    ProjectCurve = 105,
    /// Feature: curves rebuilt as one clean B-spline and shaped by moves of its control points.
    EditCurve = 106,
    /// Feature: material grown from a chain of a sketch in its plane up to the bodies, as a slab of a thickness about
    /// the plane, added to the bodies.
    Rib = 107,
    /// Feature: a band of rim Faces along a chain of their Edges raised (a lip) or sunk (a groove); one token for both
    /// kinds, so that a feature keeps its name when its kind is edited.
    Lip = 108,
    /// Feature: Faces rebuilt as B-spline nets of a chosen degree and number of spans, their control points moved, the
    /// held Edges kept with their continuity (also Rebuild Face, without moves).
    Freeform = 109,
    /// Feature: solids cut at a tool, a sheet or a plane, of which the part on one side remains.
    CutWithSurface = 110,
    /// Feature: everything of the Faces of Bodies nearer than a radius to chosen Edges removed, the rest kept as
    /// sheets.
    PipeCut = 111,
    /// Feature: a sketch moved, copied or linked by a rigid motion (Transform Sketch).
    TransformSketch = 112,
    /// Entity of a sketch: an arc of a conic by its ends, the apex where its end tangents meet and its shoulder.
    Conic = 113,
    /// Pattern of a sketch along a curve.
    CurvePattern = 114,
    /// Feature: Faces taken off their Bodies as sheets of their own, or copies of them.
    Unknit = 115,
    /// Feature: solids from the regions that sheets enclose together.
    Enclose = 116,
    /// Feature: sheets that cut each other along their intersections, of whose pieces some stay.
    MutualTrim = 117,
    /// Feature: an additional solid of maximum stiffness in a design domain.
    OptimizeTopology = 118,
    /// A connected Face of a subdivision Surface, named by its first surviving chart.
    SubdFace = 119,
}

/// Slots of a table indexed by the value of a token: the largest value plus one.
pub const TOKEN_SLOTS: usize = Token::SubdFace as usize + 1;

impl Token {
    /// Every token, in the order of its value.
    pub const ALL: [Token; TOKEN_SLOTS - 1] = [
        Token::Sketch,
        Token::Extrude,
        Token::Cut,
        Token::Revolve,
        Token::Sweep,
        Token::Loft,
        Token::Fillet,
        Token::Chamfer,
        Token::Hollow,
        Token::Thicken,
        Token::Fill,
        Token::Pattern,
        Token::Mirror,
        Token::Boolean,
        Token::SplitBody,
        Token::SplitFace,
        Token::Draft,
        Token::OffsetFace,
        Token::MoveFace,
        Token::DeleteFace,
        Token::Knit,
        Token::MergeFaces,
        Token::Import,
        Token::Point,
        Token::Line,
        Token::Circle,
        Token::Arc,
        Token::Ellipse,
        Token::EllipticalArc,
        Token::InterpolatingSpline,
        Token::ControlPointSpline,
        Token::Convert,
        Token::Offset,
        Token::Projected,
        Token::Corner,
        Token::Region,
        Token::Side,
        Token::Start,
        Token::End,
        Token::StartEdge,
        Token::EndEdge,
        Token::SideEdge,
        Token::Blend,
        Token::Inner,
        Token::Front,
        Token::Back,
        Token::Patch,
        Token::Copy,
        Token::Face,
        Token::Body,
        Token::SketchPoint,
        Token::Constraint,
        Token::Origin,
        Token::Center,
        Token::Mid,
        Token::Intersection,
        Token::Pierce,
        Token::Major,
        Token::Minor,
        Token::Silhouette,
        Token::Plane,
        Token::Hole,
        Token::Bore,
        Token::Counterbore,
        Token::Shoulder,
        Token::Countersink,
        Token::Entry,
        Token::Tip,
        Token::DeleteBody,
        Token::TrimSurface,
        Token::ExtendSurface,
        Token::PlanarSurface,
        Token::OffsetSurface,
        Token::LinearPattern,
        Token::CircularPattern,
        Token::Instance,
        Token::Transform,
        Token::Text,
        Token::Stroke,
        Token::ConstructionPoint,
        Token::MeowNurbs,
        Token::SpatialSketch,
        Token::FixedCurve,
        Token::FixedPlane,
        Token::TakenPlane,
        Token::Helix,
        Token::SurfaceSketch,
        Token::Boundary,
        Token::SplitLine,
        Token::Section,
        Token::Subd,
        Token::CageVertex,
        Token::CageEdge,
        Token::CageFace,
        Token::VertexCap,
        Token::FaceCap,
        Token::Component,
        Token::Mate,
        Token::ComponentLinearPattern,
        Token::ComponentCircularPattern,
        Token::ComponentMirror,
        Token::ExplodedView,
        Token::ExplodeStep,
        Token::MirroredDefinition,
        Token::ProjectCurve,
        Token::EditCurve,
        Token::Rib,
        Token::Lip,
        Token::Freeform,
        Token::CutWithSurface,
        Token::PipeCut,
        Token::TransformSketch,
        Token::Conic,
        Token::CurvePattern,
        Token::Unknit,
        Token::Enclose,
        Token::MutualTrim,
        Token::OptimizeTopology,
        Token::SubdFace,
    ];

    /// The dense index in [`Self::ALL`]. Stored values begin at one.
    fn index(self) -> usize {
        usize::from(self.value()) - 1
    }

    /// The stored value.
    pub fn value(self) -> u16 {
        self as u16
    }

    /// The token with this stored value; empty for [`TOKEN_INVALID`] and values not assigned.
    pub fn from_value(value: u16) -> Option<Token> {
        let index = usize::from(value).checked_sub(1)?;
        Token::ALL.get(index).copied()
    }

    /// The token with this identifier (see [`Token::name`]); empty for any other text.
    ///
    /// # Cost
    /// O(tokens), comparing their identifiers.
    pub fn named(name: &str) -> Option<Token> {
        Token::ALL.iter().copied().find(|t| t.name() == name)
    }

    /// The identifier of the token, in English, e.g. `"SplitBody"`. For developers (logs, traces) and as the code a
    /// user interface translates; never shown to a user as it is.
    pub fn name(self) -> &'static str {
        match self {
            Token::Sketch => "Sketch",
            Token::Extrude => "Extrude",
            Token::Cut => "Cut",
            Token::Revolve => "Revolve",
            Token::Sweep => "Sweep",
            Token::Loft => "Loft",
            Token::Fillet => "Fillet",
            Token::Chamfer => "Chamfer",
            Token::Hollow => "Hollow",
            Token::Thicken => "Thicken",
            Token::Fill => "Fill",
            Token::Pattern => "Pattern",
            Token::Mirror => "Mirror",
            Token::Boolean => "Boolean",
            Token::SplitBody => "SplitBody",
            Token::SplitFace => "SplitFace",
            Token::Draft => "Draft",
            Token::OffsetFace => "OffsetFace",
            Token::MoveFace => "MoveFace",
            Token::DeleteFace => "DeleteFace",
            Token::Knit => "Knit",
            Token::MergeFaces => "MergeFaces",
            Token::Import => "Import",
            Token::Point => "Point",
            Token::Line => "Line",
            Token::Circle => "Circle",
            Token::Arc => "Arc",
            Token::Ellipse => "Ellipse",
            Token::EllipticalArc => "EllipticalArc",
            Token::InterpolatingSpline => "InterpolatingSpline",
            Token::ControlPointSpline => "ControlPointSpline",
            Token::Convert => "Convert",
            Token::Offset => "Offset",
            Token::Projected => "Projected",
            Token::Corner => "Corner",
            Token::Region => "Region",
            Token::Side => "Side",
            Token::Start => "Start",
            Token::End => "End",
            Token::StartEdge => "StartEdge",
            Token::EndEdge => "EndEdge",
            Token::SideEdge => "SideEdge",
            Token::Blend => "Blend",
            Token::Inner => "Inner",
            Token::Front => "Front",
            Token::Back => "Back",
            Token::Patch => "Patch",
            Token::Copy => "Copy",
            Token::Face => "Face",
            Token::Body => "Body",
            Token::SketchPoint => "SketchPoint",
            Token::Constraint => "Constraint",
            Token::Origin => "Origin",
            Token::Center => "Center",
            Token::Mid => "Mid",
            Token::Intersection => "Intersection",
            Token::Pierce => "Pierce",
            Token::Major => "Major",
            Token::Minor => "Minor",
            Token::Silhouette => "Silhouette",
            Token::Plane => "Plane",
            Token::Hole => "Hole",
            Token::Bore => "Bore",
            Token::Counterbore => "Counterbore",
            Token::Shoulder => "Shoulder",
            Token::Countersink => "Countersink",
            Token::Entry => "Entry",
            Token::Tip => "Tip",
            Token::DeleteBody => "DeleteBody",
            Token::TrimSurface => "TrimSurface",
            Token::ExtendSurface => "ExtendSurface",
            Token::PlanarSurface => "PlanarSurface",
            Token::OffsetSurface => "OffsetSurface",
            Token::LinearPattern => "LinearPattern",
            Token::CircularPattern => "CircularPattern",
            Token::Instance => "Instance",
            Token::Transform => "Transform",
            Token::Text => "Text",
            Token::Stroke => "Stroke",
            Token::ConstructionPoint => "ConstructionPoint",
            Token::MeowNurbs => "MeowNurbs",
            Token::SpatialSketch => "SpatialSketch",
            Token::FixedCurve => "FixedCurve",
            Token::FixedPlane => "FixedPlane",
            Token::TakenPlane => "TakenPlane",
            Token::Helix => "Helix",
            Token::SurfaceSketch => "SurfaceSketch",
            Token::Boundary => "Boundary",
            Token::SplitLine => "SplitLine",
            Token::Section => "Section",
            Token::Subd => "Subd",
            Token::CageVertex => "CageVertex",
            Token::CageEdge => "CageEdge",
            Token::CageFace => "CageFace",
            Token::VertexCap => "VertexCap",
            Token::FaceCap => "FaceCap",
            Token::Component => "Component",
            Token::Mate => "Mate",
            Token::ComponentLinearPattern => "ComponentLinearPattern",
            Token::ComponentCircularPattern => "ComponentCircularPattern",
            Token::ComponentMirror => "ComponentMirror",
            Token::ExplodedView => "ExplodedView",
            Token::ExplodeStep => "ExplodeStep",
            Token::MirroredDefinition => "MirroredDefinition",
            Token::ProjectCurve => "ProjectCurve",
            Token::EditCurve => "EditCurve",
            Token::Rib => "Rib",
            Token::Lip => "Lip",
            Token::Freeform => "Freeform",
            Token::CutWithSurface => "CutWithSurface",
            Token::PipeCut => "PipeCut",
            Token::TransformSketch => "TransformSketch",
            Token::Conic => "Conic",
            Token::CurvePattern => "CurvePattern",
            Token::Unknit => "Unknit",
            Token::Enclose => "Enclose",
            Token::MutualTrim => "MutualTrim",
            Token::OptimizeTopology => "OptimizeTopology",
            Token::SubdFace => "SubdFace",
        }
    }
}

/// The next free number per kind, so that numbers of features, entities, points, constraints and pieces are never
/// reused. Used by the part for the names of its features and by a sketch for the names of its objects.
///
/// Invariant: every counter is at least [`FIRST_NUMBER`] and only grows. Established by [`NameCounters::new`] and
/// kept by [`NameCounters::next`].
///
/// # Cost
/// Four bytes inline for each entry of [`Token::ALL`], no heap.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct NameCounters {
    next: [u32; Token::ALL.len()],
}

impl NameCounters {
    /// Counters that all start at [`FIRST_NUMBER`].
    pub fn new() -> NameCounters {
        NameCounters {
            next: [FIRST_NUMBER; Token::ALL.len()],
        }
    }

    /// Returns the next number for the kind and counts up.
    ///
    /// # Preconditions
    /// Fewer than `u32::MAX` numbers of this kind were drawn; a part or sketch never comes close.
    ///
    /// # Cost
    /// O(1).
    pub fn next(&mut self, kind: Token) -> u32 {
        let slot = &mut self.next[kind.index()];
        let number = *slot;
        *slot = number
            .checked_add(1)
            .unwrap_or_else(|| panic!("the numbers of {} are exhausted", kind.name()));
        number
    }

    /// The number [`NameCounters::next`] would return for the kind, without drawing it, e.g. for a file, which
    /// stores the counters so that a part or a sketch opened again never reuses a number.
    ///
    /// # Cost
    /// O(1).
    pub fn peek(&self, kind: Token) -> u32 {
        self.next[kind.index()]
    }

    /// Raises the counter of the kind to `next` if it is lower; a higher counter stays. Opening a file starts from
    /// [`NameCounters::new`] and raises every counter to its stored value. Raising instead of setting keeps
    /// the invariant that a counter only grows, so no caller can make a number be drawn twice.
    ///
    /// # Cost
    /// O(1).
    pub fn raise(&mut self, kind: Token, next: u32) {
        let slot = &mut self.next[kind.index()];
        *slot = (*slot).max(next);
    }
}

impl Default for NameCounters {
    fn default() -> NameCounters {
        NameCounters::new()
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use super::*;

    /// The values of the file format. Changing a value here or in the enum breaks saved files.
    const STORED: [(Token, u16); 119] = [
        (Token::Sketch, 1),
        (Token::Extrude, 2),
        (Token::Cut, 3),
        (Token::Revolve, 4),
        (Token::Sweep, 5),
        (Token::Loft, 6),
        (Token::Fillet, 7),
        (Token::Chamfer, 8),
        (Token::Hollow, 9),
        (Token::Thicken, 10),
        (Token::Fill, 11),
        (Token::Pattern, 12),
        (Token::Mirror, 13),
        (Token::Boolean, 14),
        (Token::SplitBody, 15),
        (Token::SplitFace, 16),
        (Token::Draft, 17),
        (Token::OffsetFace, 18),
        (Token::MoveFace, 19),
        (Token::DeleteFace, 20),
        (Token::Knit, 21),
        (Token::MergeFaces, 22),
        (Token::Import, 23),
        (Token::Point, 24),
        (Token::Line, 25),
        (Token::Circle, 26),
        (Token::Arc, 27),
        (Token::Ellipse, 28),
        (Token::EllipticalArc, 29),
        (Token::InterpolatingSpline, 30),
        (Token::ControlPointSpline, 31),
        (Token::Convert, 32),
        (Token::Offset, 33),
        (Token::Projected, 34),
        (Token::Corner, 35),
        (Token::Region, 36),
        (Token::Side, 37),
        (Token::Start, 38),
        (Token::End, 39),
        (Token::StartEdge, 40),
        (Token::EndEdge, 41),
        (Token::SideEdge, 42),
        (Token::Blend, 43),
        (Token::Inner, 44),
        (Token::Front, 45),
        (Token::Back, 46),
        (Token::Patch, 47),
        (Token::Copy, 48),
        (Token::Face, 49),
        (Token::Body, 50),
        (Token::SketchPoint, 51),
        (Token::Constraint, 52),
        (Token::Origin, 53),
        (Token::Center, 54),
        (Token::Mid, 55),
        (Token::Intersection, 56),
        (Token::Pierce, 57),
        (Token::Major, 58),
        (Token::Minor, 59),
        (Token::Silhouette, 60),
        (Token::Plane, 61),
        (Token::Hole, 62),
        (Token::Bore, 63),
        (Token::Counterbore, 64),
        (Token::Shoulder, 65),
        (Token::Countersink, 66),
        (Token::Entry, 67),
        (Token::Tip, 68),
        (Token::DeleteBody, 69),
        (Token::TrimSurface, 70),
        (Token::ExtendSurface, 71),
        (Token::PlanarSurface, 72),
        (Token::OffsetSurface, 73),
        (Token::LinearPattern, 74),
        (Token::CircularPattern, 75),
        (Token::Instance, 76),
        (Token::Transform, 77),
        (Token::Text, 78),
        (Token::Stroke, 79),
        (Token::ConstructionPoint, 80),
        (Token::MeowNurbs, 81),
        (Token::SpatialSketch, 82),
        (Token::FixedCurve, 83),
        (Token::FixedPlane, 84),
        (Token::TakenPlane, 85),
        (Token::Helix, 86),
        (Token::SurfaceSketch, 87),
        (Token::Boundary, 88),
        (Token::SplitLine, 89),
        (Token::Section, 90),
        (Token::Subd, 91),
        (Token::CageVertex, 92),
        (Token::CageEdge, 93),
        (Token::CageFace, 94),
        (Token::VertexCap, 95),
        (Token::FaceCap, 96),
        (Token::Component, 97),
        (Token::Mate, 98),
        (Token::ComponentLinearPattern, 99),
        (Token::ComponentCircularPattern, 100),
        (Token::ComponentMirror, 101),
        (Token::ExplodedView, 102),
        (Token::ExplodeStep, 103),
        (Token::MirroredDefinition, 104),
        (Token::ProjectCurve, 105),
        (Token::EditCurve, 106),
        (Token::Rib, 107),
        (Token::Lip, 108),
        (Token::Freeform, 109),
        (Token::CutWithSurface, 110),
        (Token::PipeCut, 111),
        (Token::TransformSketch, 112),
        (Token::Conic, 113),
        (Token::CurvePattern, 114),
        (Token::Unknit, 115),
        (Token::Enclose, 116),
        (Token::MutualTrim, 117),
        (Token::OptimizeTopology, 118),
        (Token::SubdFace, 119),
    ];

    #[test]
    fn values_are_never_changed() {
        for (token, value) in STORED {
            assert_eq!(token.value(), value, "{token:?}");
            assert_eq!(Token::from_value(value), Some(token));
        }
        assert_eq!(Token::ALL.len(), STORED.len());
    }

    #[test]
    fn values_are_unique_and_all_is_complete() {
        let values: BTreeSet<u16> = Token::ALL.iter().map(|t| t.value()).collect();
        assert_eq!(values.len(), Token::ALL.len());
        assert!(!values.contains(&TOKEN_INVALID));
        for (i, t) in Token::ALL.iter().enumerate() {
            assert_eq!(usize::from(t.value()), i + 1);
            assert_eq!(format!("{t:?}"), t.name());
        }
    }

    #[test]
    fn invalid_and_unknown_values_have_no_token() {
        assert_eq!(Token::named("Extrude"), Some(Token::Extrude));
        assert_eq!(Token::named("no token"), None);
        assert!(Token::ALL.iter().all(|&t| Token::named(t.name()) == Some(t)));
        assert_eq!(Token::from_value(TOKEN_INVALID), None);
        assert_eq!(Token::from_value(TOKEN_SLOTS as u16), None);
    }

    #[test]
    fn counters_count_per_kind_from_the_first_number() {
        let mut counters = NameCounters::new();
        assert_eq!(counters.next(Token::Extrude), FIRST_NUMBER);
        assert_eq!(counters.next(Token::Extrude), FIRST_NUMBER + 1);
        assert_eq!(counters.next(Token::Sketch), FIRST_NUMBER);
        assert_eq!(counters.next(Token::Extrude), FIRST_NUMBER + 2);
    }

    #[test]
    fn peek_shows_the_next_number_without_drawing_it() {
        let mut counters = NameCounters::new();
        assert_eq!(counters.peek(Token::Line), FIRST_NUMBER);
        counters.next(Token::Line);
        assert_eq!(counters.peek(Token::Line), FIRST_NUMBER + 1);
        assert_eq!(counters.peek(Token::Line), FIRST_NUMBER + 1);
        assert_eq!(counters.next(Token::Line), FIRST_NUMBER + 1);
    }

    #[test]
    fn counters_have_one_slot_for_every_valid_token() {
        let mut counters = NameCounters::new();
        for (i, &token) in Token::ALL.iter().enumerate() {
            assert_eq!(token.index(), i);
            assert_eq!(counters.next(token), FIRST_NUMBER);
            counters.raise(token, FIRST_NUMBER + u32::from(token.value()));
        }
        for token in Token::ALL {
            assert_eq!(counters.peek(token), FIRST_NUMBER + u32::from(token.value()));
        }
    }

    #[test]
    fn raise_only_moves_a_counter_up() {
        let mut counters = NameCounters::new();
        counters.raise(Token::Sketch, 7);
        assert_eq!(counters.next(Token::Sketch), 7);
        counters.raise(Token::Sketch, 3);
        assert_eq!(counters.next(Token::Sketch), 8);
        assert_eq!(counters.peek(Token::Extrude), FIRST_NUMBER);
    }
}
