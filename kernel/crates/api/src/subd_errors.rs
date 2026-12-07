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
    Cage, CageEdgeId, CageError, CageFaceId, CageVertexId, Element, ElementKind, Expansion, ObjError, Parameter,
    SubdError,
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

    fn edge(self, id: CageEdgeId) -> Builder<'a> {
        self.element(Element::Edge(id))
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

/// The wire form of an error of the cage: the failure of an operation or a violated invariant.
///
/// # Parameters
/// - `error`: the error.
/// - `numbering`: how the handles in the error are numbered: the cage the operation ran on.
///
/// # Cost
/// O(elements named · log).
pub fn cage_error_view(error: &CageError, numbering: Numbering<'_>) -> SubdErrorView {
    let new = |variant: &str| Builder::new(numbering, &["Cage", variant]);
    let parametric = |variant: &str, which: Parameter| new(variant).segment(parameter(which));
    match *error {
        CageError::FaceTooFewCorners(face) => new("FaceTooFewCorners").face(face),
        CageError::FaceTooManyCorners(face) => new("FaceTooManyCorners").face(face),
        CageError::FaceRepeatsVertex { face, vertex } => new("FaceRepeatsVertex").face(face).vertex(vertex),
        CageError::FaceVertexMissing { face, vertex } => new("FaceVertexMissing").face(face).vertex(vertex),
        CageError::FaceSideWithoutEdge { face, side } => new("FaceSideWithoutEdge").face(face).count(side),
        CageError::EdgeEndsEqual(edge) => new("EdgeEndsEqual").edge(edge),
        CageError::EdgeVertexMissing { edge, vertex } => new("EdgeVertexMissing").edge(edge).vertex(vertex),
        CageError::DuplicateEdge { edge, other } => new("DuplicateEdge").edge(edge).edge(other),
        CageError::EdgeWithoutFaces(edge) => new("EdgeWithoutFaces").edge(edge),
        CageError::EdgeTooManyFaces(edge) => new("EdgeTooManyFaces").edge(edge),
        CageError::VertexIsolated(vertex) => new("VertexIsolated").vertex(vertex),
        CageError::VertexNotAFan(vertex) => new("VertexNotAFan").vertex(vertex),
        CageError::EdgeNotOriented(edge) => new("EdgeNotOriented").edge(edge),
        CageError::ValenceTooHigh(vertex) => new("ValenceTooHigh").vertex(vertex),
        CageError::PositionNotFinite(vertex) => new("PositionNotFinite").vertex(vertex),
        CageError::PositionOutsideModel(vertex) => new("PositionOutsideModel").vertex(vertex),
        CageError::SharpnessOutOfRange(edge) => new("SharpnessOutOfRange").edge(edge),
        CageError::Frozen(vertex) => new("Frozen").vertex(vertex),
        CageError::SizeNotPositive(which) => parametric("SizeNotPositive", which),
        CageError::CountOutOfRange(which) => parametric("CountOutOfRange", which),
        CageError::ValueOutOfRange(which) => parametric("ValueOutOfRange", which),
        CageError::TooFewElements { needed } => new("TooFewElements").count(needed),
        CageError::NotManifold(element) => new("NotManifold").element(element),
        CageError::StitchCounts { first, second } => new("StitchCounts").count(first).count(second),
        CageError::RepeatedVertex(vertex) => new("RepeatedVertex").vertex(vertex),
        CageError::NotAChain { from, to } => new("NotAChain").vertex(from).vertex(to),
        CageError::NotBoundary(edge) => new("NotBoundary").edge(edge),
        CageError::NotInner(edge) => new("NotInner").edge(edge),
        CageError::NotSeparated(edge) => new("NotSeparated").edge(edge),
        CageError::WouldPinch(vertex) => new("WouldPinch").vertex(vertex),
        CageError::NoCrossingEdge(vertex) => new("NoCrossingEdge").vertex(vertex),
        CageError::VertexNotOnEdge { vertex, edge } => new("VertexNotOnEdge").vertex(vertex).edge(edge),
        CageError::DegenerateFit => new("DegenerateFit"),
        CageError::UnknownElement(element) => new("UnknownElement").element(element),
        CageError::EmptySelection => new("EmptySelection"),
        CageError::NotFinite(which) => parametric("NotFinite", which),
        CageError::RatioOutOfRange(which) => parametric("RatioOutOfRange", which),
        CageError::ZeroDirection => new("ZeroDirection"),
        CageError::NoNormal(vertex) => new("NoNormal").vertex(vertex),
        CageError::NoSurface(element) => new("NoSurface").element(element),
        CageError::Unreachable(vertex) => new("Unreachable").vertex(vertex),
        CageError::PullDiverged(vertex) => new("PullDiverged").vertex(vertex),
        CageError::NoTarget(vertex) => new("NoTarget").vertex(vertex),
        CageError::FaceWithoutNormal(face) => new("FaceWithoutNormal").face(face),
        CageError::Orientation(edge) => new("Orientation").edge(edge),
        CageError::NoBoundary => new("NoBoundary"),
        CageError::InsetTooLarge(face) => new("InsetTooLarge").face(face),
        CageError::NoRing(edge) => new("NoRing").edge(edge),
        CageError::RingCrossesItself(face) => new("RingCrossesItself").face(face),
        CageError::NoFaceBeside(edge) => new("NoFaceBeside").edge(edge),
        CageError::OffsetFace(face) => new("OffsetFace").face(face),
        CageError::OffsetTooLarge(edge) => new("OffsetTooLarge").edge(edge),
        CageError::NoCommonFace([first, second]) => new("NoCommonFace").element(first).element(second),
        CageError::SameEdge(edge) => new("SameEdge").edge(edge),
        CageError::RepeatedPoint(element) => new("RepeatedPoint").element(element),
        CageError::ExactNeedsComponent(face) => new("ExactNeedsComponent").face(face),
        CageError::BevelTooLarge(edge) => new("BevelTooLarge").edge(edge),
        CageError::BevelBoundary(edge) => new("BevelBoundary").edge(edge),
        CageError::BridgeCounts { first, second } => new("BridgeCounts").count(first).count(second),
        CageError::BridgeKinds([first, second]) => new("BridgeKinds").element(first).element(second),
        CageError::NotALoop(edge) => new("NotALoop").edge(edge),
        CageError::GridCount(edge) => new("GridCount").edge(edge),
        CageError::SymmetryAnchorMissing(number) => new("SymmetryAnchorMissing").number(f64::from(number)),
        CageError::SymmetryOverlap(face) => new("SymmetryOverlap").face(face),
        CageError::SymmetryVertexOutside(vertex) => new("SymmetryVertexOutside").vertex(vertex),
        CageError::SymmetryVertexOffPlane(vertex) => new("SymmetryVertexOffPlane").vertex(vertex),
        CageError::SymmetryFaceInPlane(face) => new("SymmetryFaceInPlane").face(face),
        CageError::SymmetryBroken(vertex) => new("SymmetryBroken").vertex(vertex),
        CageError::SymmetryNotExpandable(element) => new("SymmetryNotExpandable").element(element),
        CageError::PlanesNotPerpendicular => new("PlanesNotPerpendicular"),
        CageError::SymmetryConflict(face) => new("SymmetryConflict").face(face),
        CageError::NothingKept(face) => new("NothingKept").face(face),
        CageError::NoSymmetry(face) => new("NoSymmetry").face(face),
        CageError::NoSuchImage(element) => new("NoSuchImage").element(element),
        CageError::NotMappable(which) => parametric("NotMappable", which),
        CageError::SymmetricComponent(face) => new("SymmetricComponent").face(face),
        CageError::CurveNotMeasurable(which) => parametric("CurveNotMeasurable", which),
        CageError::CurveTooShort(which) => parametric("CurveTooShort", which),
        CageError::SectionMismatch(section) => new("SectionMismatch").count(section),
        CageError::SectionsTouch(section) => new("SectionsTouch").count(section),
        CageError::CrossesAxis => new("CrossesAxis"),
        CageError::PathUnsupported(which) => parametric("PathUnsupported", which),
        CageError::RailDegenerate => new("RailDegenerate"),
        CageError::ZeroVolume => new("ZeroVolume"),
        CageError::NotFourSided(face) => new("NotFourSided").count(face),
        CageError::NotARow(vertex) => new("NotARow").vertex(vertex),
        CageError::TargetEmpty => new("TargetEmpty"),
        CageError::NoTangentPlane(vertex) => new("NoTangentPlane").vertex(vertex),
        CageError::TargetMismatch => new("TargetMismatch"),
        CageError::ShapeOutsideModel => new("ShapeOutsideModel"),
    }
    .finish()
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
            RequestMismatch::NotFinite(field) => (format!("Request.NotFinite.{field}"), Vec::new()),
            RequestMismatch::BadFrame(field) => (format!("Request.BadFrame.{field}"), Vec::new()),
            RequestMismatch::ZeroDirection(field) => (format!("Request.ZeroDirection.{field}"), Vec::new()),
        };
        SubdErrorView {
            code,
            elements,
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
