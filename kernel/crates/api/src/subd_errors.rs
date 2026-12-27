//! The errors of the open cage on the wire: [`CageError`], [`SubdError`] and [`ObjError`] as a code with the elements
//! they name and the numbers they carry ([`SubdErrorView`]), and the requests on the cage that name something it does
//! not have.
//!
//! The code is the path of the variants, outer to inner, joined by dots, as for every error of the kernel
//! ([`crate::errors`]): `Cage.<variant>` for an operation or an invariant (with the parameter it names as the third
//! segment, e.g. `Cage.SizeNotPositive.Length`), `Surface.<variant>` for a cage that cannot be converted,
//! `Obj.<variant>` for an OBJ file, `Request.<variant>` for a request that does not fit the cage. The elements of the
//! cage are no names: they are [`SubdElement`]s, resolved against the cage the error was found in.

use pm_protocol::subd::{SubdElement, SubdErrorView, SubdKind};
use pm_subd::{
    Cage, CageError, CageFaceId, CageVertexId, Element, ElementKind, Expansion, ObjError, Parameter, SubdError,
};

/// How the elements of a cage are numbered for the wire: by the number of their source in the cage the UI holds, and
/// their image.
///
/// Invariant: `cage` is the cage of the fundamental domains (the one the history holds), and `expansion`, if there is
/// one, is its expansion. Handles of the domain are numbered with image 0; handles of the expansion by their source and
/// image. Established by whoever builds it.
#[derive(Clone, Copy)]
pub struct Numbering<'a> {
    cage: &'a Cage,
    expansion: Option<&'a Expansion>,
}

impl<'a> Numbering<'a> {
    /// The numbering of the handles of `cage`, all of them in the domain: image 0.
    pub fn of_domain(cage: &'a Cage) -> Numbering<'a> {
        Numbering { cage, expansion: None }
    }

    /// The numbering of the handles of the expansion of `cage`: a handle of an image is numbered by its source and
    /// the image.
    ///
    /// # Preconditions
    /// `expansion` is the expansion of `cage`.
    pub fn of_expansion(cage: &'a Cage, expansion: &'a Expansion) -> Numbering<'a> {
        Numbering {
            cage,
            expansion: Some(expansion),
        }
    }

    /// The element of the wire for a handle; none for a handle whose source the cage does not hold (an element a
    /// failed operation would have made).
    ///
    /// # Cost
    /// O(log elements).
    pub fn element(&self, element: Element) -> Option<SubdElement> {
        let (source, image) = match self.expansion {
            Some(expansion) => expansion.source(element),
            None => (element, 0),
        };
        let (kind, number) = match source {
            Element::Vertex(id) => (SubdKind::Vertex, self.cage.try_vertex(id)?.number()),
            Element::Edge(id) => (SubdKind::Edge, self.cage.try_edge(id)?.number()),
            Element::Face(id) => (SubdKind::Face, self.cage.try_face(id)?.number()),
        };
        Some(SubdElement {
            kind,
            number,
            image: u16::try_from(image).expect("the group of a symmetry has at most 64 elements"),
        })
    }

    /// The wire elements of handles, in their order, leaving out those that have none.
    pub fn elements(&self, handles: impl IntoIterator<Item = Element>) -> Vec<SubdElement> {
        handles.into_iter().filter_map(|handle| self.element(handle)).collect()
    }
}

/// The error under construction: its path, the elements and the numbers.
struct Builder<'a> {
    numbering: Numbering<'a>,
    code: String,
    elements: Vec<SubdElement>,
    numbers: Vec<f64>,
}

impl<'a> Builder<'a> {
    fn new(numbering: Numbering<'a>, path: &[&str]) -> Builder<'a> {
        Builder {
            numbering,
            code: path.join("."),
            elements: Vec::new(),
            numbers: Vec::new(),
        }
    }

    fn segment(mut self, segment: &str) -> Builder<'a> {
        self.code.push('.');
        self.code.push_str(segment);
        self
    }

    fn element(mut self, element: Element) -> Builder<'a> {
        self.elements.extend(self.numbering.element(element));
        self
    }

    fn vertex(self, id: CageVertexId) -> Builder<'a> {
        self.element(Element::Vertex(id))
    }

    fn face(self, id: CageFaceId) -> Builder<'a> {
        self.element(Element::Face(id))
    }

    fn number(mut self, value: f64) -> Builder<'a> {
        self.numbers.push(value);
        self
    }

    fn count(self, value: usize) -> Builder<'a> {
        self.number(value as f64)
    }

    fn finish(self) -> SubdErrorView {
        SubdErrorView {
            code: self.code,
            elements: self.elements,
            names: Vec::new(),
            numbers: self.numbers,
        }
    }
}

/// The name of a parameter an error is about, as the third segment of its code.
fn parameter(parameter: Parameter) -> &'static str {
    match parameter {
        Parameter::Length => "Length",
        Parameter::Width => "Width",
        Parameter::Height => "Height",
        Parameter::LengthFaces => "LengthFaces",
        Parameter::WidthFaces => "WidthFaces",
        Parameter::HeightFaces => "HeightFaces",
        Parameter::Distance => "Distance",
        Parameter::Reach => "Reach",
        Parameter::Ratio => "Ratio",
        Parameter::Strength => "Strength",
        Parameter::Steps => "Steps",
        Parameter::Sharpness => "Sharpness",
        Parameter::Motion => "Motion",
        Parameter::Radius => "Radius",
        Parameter::Coordinate => "Coordinate",
        Parameter::BevelWidth => "BevelWidth",
        Parameter::Direction => "Direction",
        Parameter::Segments => "Segments",
        Parameter::Loops => "Loops",
        Parameter::Points => "Points",
        Parameter::Twist => "Twist",
        Parameter::LoopLength => "LoopLength",
        Parameter::GridSide => "GridSide",
        Parameter::Corner => "Corner",
        Parameter::Plane => "Plane",
        Parameter::Planes => "Planes",
        Parameter::Axis => "Axis",
        Parameter::Count => "Count",
        Parameter::InnerRadius => "InnerRadius",
        Parameter::TopRadius => "TopRadius",
        Parameter::MinorRadius => "MinorRadius",
        Parameter::FacesAround => "FacesAround",
        Parameter::FacesAlong => "FacesAlong",
        Parameter::Rings => "Rings",
        Parameter::Offset => "Offset",
        Parameter::Profiles => "Profiles",
        Parameter::Path => "Path",
        Parameter::Rail => "Rail",
        Parameter::Sections => "Sections",
        Parameter::Target => "Target",
        Parameter::Chain => "Chain",
        Parameter::Sides => "Sides",
        Parameter::Angle => "Angle",
        Parameter::Mark => "Mark",
        Parameter::Extent => "Extent",
        Parameter::FacesBetween => "FacesBetween",
    }
}

/// The path of the code of an error of the cage: the variant, and the parameter it is about where there is one. The one
/// place a variant of [`CageError`] gets its code; the code of the error on the wire is `Cage.<variant>[.<parameter>]`.
pub fn cage_error_code(error: &CageError) -> (&'static str, Option<&'static str>) {
    match *error {
        CageError::FaceTooFewCorners { .. } => ("FaceTooFewCorners", None),
        CageError::FaceTooManyCorners { .. } => ("FaceTooManyCorners", None),
        CageError::FaceRepeatsVertex { .. } => ("FaceRepeatsVertex", None),
        CageError::FaceVertexMissing { .. } => ("FaceVertexMissing", None),
        CageError::FaceSideWithoutEdge { .. } => ("FaceSideWithoutEdge", None),
        CageError::EdgeEndsEqual { .. } => ("EdgeEndsEqual", None),
        CageError::EdgeVertexMissing { .. } => ("EdgeVertexMissing", None),
        CageError::DuplicateEdge { .. } => ("DuplicateEdge", None),
        CageError::EdgeWithoutFaces { .. } => ("EdgeWithoutFaces", None),
        CageError::EdgeTooManyFaces { .. } => ("EdgeTooManyFaces", None),
        CageError::VertexIsolated { .. } => ("VertexIsolated", None),
        CageError::VertexNotAFan { .. } => ("VertexNotAFan", None),
        CageError::EdgeNotOriented { .. } => ("EdgeNotOriented", None),
        CageError::ValenceTooHigh { .. } => ("ValenceTooHigh", None),
        CageError::PositionNotFinite { .. } => ("PositionNotFinite", None),
        CageError::PositionOutsideModel { .. } => ("PositionOutsideModel", None),
        CageError::SharpnessOutOfRange { .. } => ("SharpnessOutOfRange", None),
        CageError::Frozen { .. } => ("Frozen", None),
        CageError::SizeNotPositive(which) => ("SizeNotPositive", Some(parameter(which))),
        CageError::CountOutOfRange(which) => ("CountOutOfRange", Some(parameter(which))),
        CageError::ValueOutOfRange(which) => ("ValueOutOfRange", Some(parameter(which))),
        CageError::TooFewElements { .. } => ("TooFewElements", None),
        CageError::NotManifold { .. } => ("NotManifold", None),
        CageError::StitchCounts { .. } => ("StitchCounts", None),
        CageError::RepeatedVertex { .. } => ("RepeatedVertex", None),
        CageError::NotAChain { .. } => ("NotAChain", None),
        CageError::NotBoundary { .. } => ("NotBoundary", None),
        CageError::NotInner { .. } => ("NotInner", None),
        CageError::NotSeparated { .. } => ("NotSeparated", None),
        CageError::WouldPinch { .. } => ("WouldPinch", None),
        CageError::NoCrossingEdge { .. } => ("NoCrossingEdge", None),
        CageError::VertexNotOnEdge { .. } => ("VertexNotOnEdge", None),
        CageError::DegenerateFit => ("DegenerateFit", None),
        CageError::UnknownElement { .. } => ("UnknownElement", None),
        CageError::EmptySelection => ("EmptySelection", None),
        CageError::NotFinite(which) => ("NotFinite", Some(parameter(which))),
        CageError::RatioOutOfRange(which) => ("RatioOutOfRange", Some(parameter(which))),
        CageError::ZeroDirection => ("ZeroDirection", None),
        CageError::NoNormal { .. } => ("NoNormal", None),
        CageError::NoSurface { .. } => ("NoSurface", None),
        CageError::Unreachable { .. } => ("Unreachable", None),
        CageError::PullDiverged { .. } => ("PullDiverged", None),
        CageError::NoTarget { .. } => ("NoTarget", None),
        CageError::FaceWithoutNormal { .. } => ("FaceWithoutNormal", None),
        CageError::Orientation { .. } => ("Orientation", None),
        CageError::NoBoundary => ("NoBoundary", None),
        CageError::InsetTooLarge { .. } => ("InsetTooLarge", None),
        CageError::NoRing { .. } => ("NoRing", None),
        CageError::RingCrossesItself { .. } => ("RingCrossesItself", None),
        CageError::NoFaceBeside { .. } => ("NoFaceBeside", None),
        CageError::OffsetFace { .. } => ("OffsetFace", None),
        CageError::OffsetTooLarge { .. } => ("OffsetTooLarge", None),
        CageError::NoCommonFace { .. } => ("NoCommonFace", None),
        CageError::SameEdge { .. } => ("SameEdge", None),
        CageError::RepeatedPoint { .. } => ("RepeatedPoint", None),
        CageError::ExactNeedsComponent { .. } => ("ExactNeedsComponent", None),
        CageError::BevelTooLarge { .. } => ("BevelTooLarge", None),
        CageError::BevelBoundary { .. } => ("BevelBoundary", None),
        CageError::BridgeCounts { .. } => ("BridgeCounts", None),
        CageError::BridgeKinds { .. } => ("BridgeKinds", None),
        CageError::NotALoop { .. } => ("NotALoop", None),
        CageError::GridCount { .. } => ("GridCount", None),
        CageError::SymmetryAnchorMissing { .. } => ("SymmetryAnchorMissing", None),
        CageError::SymmetryOverlap { .. } => ("SymmetryOverlap", None),
        CageError::SymmetryVertexOutside { .. } => ("SymmetryVertexOutside", None),
        CageError::SymmetryVertexOffPlane { .. } => ("SymmetryVertexOffPlane", None),
        CageError::SymmetryFaceInPlane { .. } => ("SymmetryFaceInPlane", None),
        CageError::SymmetryBroken { .. } => ("SymmetryBroken", None),
        CageError::SymmetryNotExpandable { .. } => ("SymmetryNotExpandable", None),
        CageError::PlanesNotPerpendicular => ("PlanesNotPerpendicular", None),
        CageError::SymmetryConflict { .. } => ("SymmetryConflict", None),
        CageError::NothingKept { .. } => ("NothingKept", None),
        CageError::NoSymmetry { .. } => ("NoSymmetry", None),
        CageError::NoSuchImage { .. } => ("NoSuchImage", None),
        CageError::NotMappable(which) => ("NotMappable", Some(parameter(which))),
        CageError::SymmetricComponent { .. } => ("SymmetricComponent", None),
        CageError::CurveNotMeasurable(which) => ("CurveNotMeasurable", Some(parameter(which))),
        CageError::CurveTooShort(which) => ("CurveTooShort", Some(parameter(which))),
        CageError::SectionMismatch { .. } => ("SectionMismatch", None),
        CageError::SectionsTouch { .. } => ("SectionsTouch", None),
        CageError::CrossesAxis => ("CrossesAxis", None),
        CageError::PathUnsupported(which) => ("PathUnsupported", Some(parameter(which))),
        CageError::SweepFolds => ("SweepFolds", None),
        CageError::RailDegenerate => ("RailDegenerate", None),
        CageError::ZeroVolume => ("ZeroVolume", None),
        CageError::FaceNotClosed { .. } => ("FaceNotClosed", None),
        CageError::SideCollapses { .. } => ("SideCollapses", None),
        CageError::CornersInLine { .. } => ("CornersInLine", None),
        CageError::RimsFold { .. } => ("RimsFold", None),
        CageError::NotARow { .. } => ("NotARow", None),
        CageError::TargetEmpty => ("TargetEmpty", None),
        CageError::NoTangentPlane { .. } => ("NoTangentPlane", None),
        CageError::TargetMismatch => ("TargetMismatch", None),
        CageError::ShapeOutsideModel => ("ShapeOutsideModel", None),
    }
}

/// The wire form of an error of the cage: the failure of an operation or a violated invariant. The position of what it
/// is about in the list of the geometry the operation takes is a number counted from 1; the objects of the model there
/// ([`SubdErrorView::names`]) are for whoever knows the operation to add.
///
/// # Parameters
/// - `error`: the error.
/// - `numbering`: how the handles in the error are numbered: the cage the operation ran on.
///
/// # Cost
/// O(elements named · log).
pub fn cage_error_view(error: &CageError, numbering: Numbering<'_>) -> SubdErrorView {
    let (variant, which) = cage_error_code(error);
    let mut builder = Builder::new(numbering, &["Cage", variant]);
    if let Some(which) = which {
        builder = builder.segment(which);
    }
    for element in error.elements() {
        builder = builder.element(element);
    }
    for number in error.numbers() {
        builder = builder.number(number);
    }
    if let Some(position) = error.position() {
        builder = builder.count(position + 1);
    }
    builder.finish()
}

/// The wire form of why a cage cannot be converted into a surface.
///
/// # Parameters
/// - `error`: the error, whose handles are those of the expanded cage.
/// - `numbering`: the numbering of the expansion the surface was made of.
///
/// # Cost
/// O(elements named · log).
pub fn surface_error_view(error: &SubdError, numbering: Numbering<'_>) -> SubdErrorView {
    let new = |variant: &str| Builder::new(numbering, &["Surface", variant]);
    match error {
        SubdError::Fold { faces } => faces.iter().fold(new("Fold"), |b, &face| b.face(face)),
        SubdError::Degenerate { faces } => faces.iter().fold(new("Degenerate"), |b, &face| b.face(face)),
        SubdError::ZeroVolume { face } => new("ZeroVolume").face(*face),
        SubdError::Empty => new("Empty"),
        SubdError::FanUnsupported { vertex } => new("FanUnsupported").vertex(*vertex),
    }
    .finish()
}

/// The wire form of why the text of an OBJ file makes no cage. The lines are counted from 1. An error of the cage the
/// faces of the file make on their own names elements of a cage that is not the open one: it is a code
/// `Obj.Invalid.<variant of the cage error>` without elements.
///
/// # Parameters
/// - `error`: the error.
///
/// # Cost
/// O(lines named).
pub fn obj_error_view(error: &ObjError) -> SubdErrorView {
    let nothing = Cage::new();
    let numbering = Numbering::of_domain(&nothing);
    let new = |variant: &str| Builder::new(numbering, &["Obj", variant]);
    match error {
        ObjError::BadVertex { line } => new("BadVertex").count(*line),
        ObjError::BadFace { line } => new("BadFace").count(*line),
        ObjError::FaceTooSmall { line } => new("FaceTooSmall").count(*line),
        ObjError::FaceTooLarge { line } => new("FaceTooLarge").count(*line),
        ObjError::FaceRepeatsVertex { line } => new("FaceRepeatsVertex").count(*line),
        ObjError::IndexOutOfRange { line, index } => new("IndexOutOfRange").count(*line).number(*index as f64),
        ObjError::NotManifold { lines } => lines.iter().fold(new("NotManifold"), |b, &line| b.count(line)),
        ObjError::NotOrientable { lines } => lines.iter().fold(new("NotOrientable"), |b, &line| b.count(line)),
        ObjError::Invalid(error) => {
            let inner = cage_error_view(error, numbering);
            let variant = inner.code.strip_prefix("Cage.").unwrap_or(&inner.code);
            return SubdErrorView {
                code: format!("Obj.Invalid.{variant}"),
                elements: Vec::new(),
                names: Vec::new(),
                numbers: inner.numbers,
            };
        }
    }
    .finish()
}

/// What a request on the open cage asks that the cage does not have or does not allow.
#[derive(Clone, Debug, PartialEq)]
pub enum RequestMismatch {
    /// The request names an element the cage does not have.
    UnknownElement(SubdElement),
    /// The request names an element of a kind the tool does not take there.
    WrongKind {
        /// The element.
        element: SubdElement,
        /// The kind the tool takes.
        expected: SubdKind,
    },
    /// A number of the request is not finite. The code names the field.
    NotFinite(&'static str),
    /// A frame of the request has an axis of length zero or an x axis along its z axis.
    BadFrame(&'static str),
    /// A direction of the request has length zero.
    ZeroDirection(&'static str),
    /// The text of an OBJ file of the request makes no mesh.
    Obj(ObjError),
    /// An associative Match names an image of an element of a symmetric component: the feature keeps the numbers of the
    /// vertices of the chain, which are those of the fundamental domain.
    AssociativeOnImage(SubdElement),
    /// An operation names the elements the previous operation of its batch left selected, and there is none (it is the
    /// first of the batch, or the one before it left nothing selected).
    NothingLeft,
}

impl RequestMismatch {
    /// The wire form: `Request.<variant>`, with the element it names, and the field in the code where there is one.
    ///
    /// # Examples
    /// ```
    /// use pm_api::subd_errors::RequestMismatch;
    /// use pm_protocol::subd::{SubdElement, SubdKind};
    ///
    /// let element = SubdElement { kind: SubdKind::Edge, number: 3, image: 0 };
    /// let view = RequestMismatch::WrongKind { element, expected: SubdKind::Vertex }.view();
    /// assert_eq!(view.code, "Request.WrongKind.Vertex");
    /// assert_eq!(view.elements, vec![element]);
    /// ```
    pub fn view(&self) -> SubdErrorView {
        let (code, elements) = match self {
            RequestMismatch::Obj(error) => return obj_error_view(error),
            RequestMismatch::UnknownElement(element) => ("Request.UnknownElement".to_string(), vec![*element]),
            RequestMismatch::WrongKind { element, expected } => (
                format!(
                    "Request.WrongKind.{}",
                    match expected {
                        SubdKind::Vertex => "Vertex",
                        SubdKind::Edge => "Edge",
                        SubdKind::Face => "Face",
                    }
                ),
                vec![*element],
            ),
            RequestMismatch::AssociativeOnImage(element) => ("Request.AssociativeOnImage".to_string(), vec![*element]),
            RequestMismatch::NothingLeft => ("Request.NothingLeft".to_string(), Vec::new()),
            RequestMismatch::NotFinite(field) => (format!("Request.NotFinite.{field}"), Vec::new()),
            RequestMismatch::BadFrame(field) => (format!("Request.BadFrame.{field}"), Vec::new()),
            RequestMismatch::ZeroDirection(field) => (format!("Request.ZeroDirection.{field}"), Vec::new()),
        };
        SubdErrorView {
            code,
            elements,
            names: Vec::new(),
            numbers: Vec::new(),
        }
    }
}

/// The kind of element of the wire for a kind of the kernel.
pub fn wire_kind(kind: ElementKind) -> SubdKind {
    match kind {
        ElementKind::Vertex => SubdKind::Vertex,
        ElementKind::Edge => SubdKind::Edge,
        ElementKind::Face => SubdKind::Face,
    }
}
