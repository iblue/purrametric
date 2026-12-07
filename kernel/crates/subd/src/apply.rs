//! The one function that runs an operation on a cage: [`Cage::apply`].

use pm_errors::{Bug, BugKind};
use pm_numerics::equal_exact;
use pm_trace::Module;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ops::Outcome;
use crate::ops::circularize::{self, CircularizeParameters};
use crate::ops::collapse::{self, CollapseParameters};
use crate::ops::crease::{self, CreaseParameters};
use crate::ops::cuboid::{self, BoxParameters};
use crate::ops::delete::{self, DeleteParameters};
use crate::ops::detach::{self, DetachParameters};
use crate::ops::dissolve::{self, DissolveParameters};
use crate::ops::duplicate::{self, DuplicateParameters};
use crate::ops::flatten::{self, FlattenParameters};
use crate::ops::flip::{self, FlipParameters};
use crate::ops::freeze::{self, FreezeParameters};
use crate::ops::mirror::{self, MirrorParameters};
use crate::ops::plane::{self, PlaneParameters};
use crate::ops::set_position::{self, SetPositionParameters};
use crate::ops::sharpness::{self, SharpnessParameters};
use crate::ops::slide::{self, SlideParameters};
use crate::ops::smooth::{self, SmoothParameters};
use crate::ops::spin::{self, SpinEdgeParameters};
use crate::ops::stitch::{self, StitchParameters};
use crate::ops::straighten::{self, StraightenParameters};
use crate::ops::transform::{self, TransformParameters};
use crate::ops::unweld::{self, UnweldParameters};
use crate::ops::weld::{self, WeldByDistanceParameters, WeldParameters};
// The tools that edit the topology (Face, Extrude, Inset, Insert Loop, Offset Edges, Insert Point, Subdivide, Bevel,
// Bridge, Fill Hole).
use crate::obj::{self, ObjMesh};
use crate::ops::bevel::{self, BevelParameters};
use crate::ops::bridge::{self, BridgeParameters};
use crate::ops::extrude::{self, ExtrudeEdgesParameters, ExtrudeFacesParameters};
use crate::ops::face::{self, FaceParameters};
use crate::ops::fill_hole::{self, FillHoleParameters};
use crate::ops::insert_loop::{self, InsertLoopParameters};
use crate::ops::insert_point::{self, InsertPointParameters};
use crate::ops::inset::{self, InsetParameters};
use crate::ops::offset_edges::{self, OffsetEdgesParameters};
use crate::ops::slice::{self, SliceParameters};
use crate::ops::subdivide::{self, SubdivideParameters};
// The tools that need the surface of the cage (Interpolate, Pull) and the round primitives.
use crate::ops::cone::{self, ConeParameters};
use crate::ops::cylinder::{self, CylinderParameters};
use crate::ops::disc::{self, DiscParameters};
use crate::ops::extrude_curves::{self, ExtrudeCurvesParameters};
use crate::ops::from_faces::{self, FromFacesParameters};
use crate::ops::interpolate::{self, InterpolateParameters};
use crate::ops::loft::{self, LoftParameters};
use crate::ops::match_chain::{self, MatchParameters};
use crate::ops::pipe::{self, PipeParameters};
use crate::ops::pull::{self, PullParameters};
use crate::ops::quadball::{self, QuadballParameters};
use crate::ops::revolve::{self, RevolveParameters};
use crate::ops::sphere::{self, SphereParameters};
use crate::ops::sweep::{self, SweepParameters};
use crate::ops::thicken::{self, ThickenParameters};
use crate::ops::torus::{self, TorusParameters};
use crate::source::GeometrySource;
use crate::symmetry::manage;
use crate::symmetry::{ClearSymmetryParameters, MirrorSymmetryParameters, RadialSymmetryParameters};

/// A tool: one variant per tool, with the parameters of the tool.
#[derive(Clone, Debug, PartialEq)]
pub enum CageOp {
    /// A closed box of quads, added as a component.
    Box(BoxParameters),
    /// An open rectangle of quads, added as a component.
    Plane(PlaneParameters),
    /// The given vertices become one.
    Weld(WeldParameters),
    /// The selected vertices that are closer than a distance become one, group by group.
    WeldByDistance(WeldByDistanceParameters),
    /// Two boundary chains become one: their vertices are paired and welded.
    Stitch(StitchParameters),
    /// Inner edges are cut open into two boundary edges each.
    Unweld(UnweldParameters),
    /// Faces are removed; an edge or a vertex removes the faces around it.
    Delete(DeleteParameters),
    /// Edges and vertices are removed and the faces around them joined into one.
    Dissolve(DissolveParameters),
    /// Edges shrink to their middle.
    Collapse(CollapseParameters),
    /// An edge between two faces is turned to the next pair of vertices.
    SpinEdge(SpinEdgeParameters),
    /// A copy of faces as a new component, moved by a motion.
    Duplicate(DuplicateParameters),
    /// Faces become a component of their own.
    Detach(DetachParameters),
    /// The orientation of components is reversed.
    Flip(FlipParameters),
    /// Components are reflected at a plane, in place.
    Mirror(MirrorParameters),
    /// Edges become sharp and vertices corners.
    Crease(CreaseParameters),
    /// Edges become smooth and vertices lose their corner tag.
    Uncrease(CreaseParameters),
    /// Edges get a semi-sharp crease.
    Sharpness(SharpnessParameters),
    /// Vertices are locked against every operation.
    Freeze(FreezeParameters),
    /// Vertices are unlocked.
    Unfreeze(FreezeParameters),
    /// Vertices are moved, turned and scaled by a motion, with the neighbourhood following softly on request.
    Transform(TransformParameters),
    /// Vertices move along the edges beside them.
    Slide(SlideParameters),
    /// Vertices move toward the average of their neighbours.
    Smooth(SmoothParameters),
    /// Vertices are projected onto a plane.
    Flatten(FlattenParameters),
    /// Vertices are projected onto a line.
    Straighten(StraightenParameters),
    /// The vertices of a loop are placed on their best-fit circle at equal angles.
    Circularize(CircularizeParameters),
    /// Chosen coordinates of vertices are set to a value or their mean.
    SetPosition(SetPositionParameters),
    // The tools that edit the topology.
    /// One face through given vertices and new points.
    Face(FaceParameters),
    /// Faces pushed out, with new faces around them.
    ExtrudeFaces(ExtrudeFacesParameters),
    /// Boundary edges pushed out, with a quad per edge.
    ExtrudeEdges(ExtrudeEdgesParameters),
    /// A ring of faces inside the selected faces.
    Inset(InsetParameters),
    /// New edge loops across a ring of edges.
    InsertLoop(InsertLoopParameters),
    /// An edge between two points on the boundary of one face.
    InsertPoint(InsertPointParameters),
    /// Faces split as one refinement step splits them, keeping the cage or the surface.
    Subdivide(SubdivideParameters),
    /// Faces that close a boundary loop.
    FillHole(FillHoleParameters),
    /// Faces between two boundary chains or two sets of faces.
    Bridge(BridgeParameters),
    /// New edges beside selected edges.
    OffsetEdges(OffsetEdgesParameters),
    /// Selected edges replaced by a strip of faces.
    Bevel(BevelParameters),
    // The tools that need the surface of the cage.
    /// The cage changed so that the surface passes through the present positions of vertices.
    Interpolate(InterpolateParameters),
    /// Vertices moved onto the targets, as cage points or so that their limit points lie there.
    Pull(PullParameters),
    /// A copy of components along the normal of their surface, reversed, joined to the original.
    Thicken(ThickenParameters),
    // The round primitives.
    /// An open disc of quads: a grid in the middle or a hole, rings around it, added as a component.
    Disc(DiscParameters),
    /// A tube of quads, its ends open or capped, added as a component.
    Cylinder(CylinderParameters),
    /// A cone or a truncated cone of quads, its ends open or capped, added as a component.
    Cone(ConeParameters),
    /// A sphere with a fan of triangles at each pole, added as a component.
    Sphere(SphereParameters),
    /// A sphere of quads only, a cube pushed onto the sphere, added as a component.
    Quadball(QuadballParameters),
    /// A closed torus of quads, added as a component.
    Torus(TorusParameters),
    // Slice, the symmetry tools and Import Mesh.
    /// Every face a plane crosses is cut along it; one side is optionally deleted.
    Slice(SliceParameters),
    /// Components become symmetric at up to three planes.
    MirrorSymmetry(MirrorSymmetryParameters),
    /// Components become symmetric about an axis.
    RadialSymmetry(RadialSymmetryParameters),
    /// The images of symmetric components become cage of their own.
    ClearSymmetry(ClearSymmetryParameters),
    /// The faces of an OBJ file are added as components.
    ImportMesh(ObjMesh),
    // The tools that take Curves and Surfaces of other features.
    /// A strip of quads along chains of curves moved by a vector, added as components.
    ExtrudeCurves(ExtrudeCurvesParameters),
    /// Chains of curves turned about an axis in equal steps, added as components.
    Revolve(RevolveParameters),
    /// Profiles carried along a path, optionally scaled and turned to keep a point on a second rail, added as components.
    Sweep(SweepParameters),
    /// A tube of quads around a path, its ends open, flat or round, added as a component.
    Pipe(PipeParameters),
    /// A surface through sections of curves, with rows between them, added as a component.
    Loft(LoftParameters),
    /// A boundary chain placed so that the surface follows a target chain of curves, and with G1 leaves it tangent to the
    /// surface beside it.
    Match(MatchParameters),
    /// A cage whose surface follows four-sided Faces of other features, added as components.
    FromFaces(FromFacesParameters),
}

/// What an operation returns: the new cage, what it created and what it leaves selected.
#[derive(Clone, Debug)]
pub struct Applied {
    /// The cage after the operation, valid.
    pub cage: Cage,
    /// The elements the operation created.
    pub created: Elements,
    /// The elements the tool leaves selected, so that the next drag continues the tool.
    pub selection: Elements,
    /// The largest distance between the surface of the new cage and the geometry the operation put it on, in millimetres:
    /// measured by Match between the boundary curve of the surface and the target; empty for every other operation.
    pub deviation: Option<f64>,
}

impl Cage {
    /// Applies an operation: the only way a cage changes. The cage itself is never changed; the result is a new cage
    /// that shares everything the operation left alone.
    ///
    /// In order: the operation runs on the cage (each tool is a function of its own module that builds the new cage
    /// through a [`CageBuilder`]); a frozen vertex the operation moved gets its old position back, and an operation
    /// that removed one fails; the invariants of the new cage are checked. The symmetry of a component, when the cage
    /// has one, is expanded before the operation and folded back after it ([`Cage::apply_images`]); this function names
    /// the elements of the domain and means their first images.
    ///
    /// # Parameters
    /// - `op`: the tool and its parameters.
    /// - `context`: the geometry of other features that the tool may ask for.
    ///
    /// # Returns
    /// The new cage with the elements the operation created and the elements it leaves selected.
    ///
    /// # Preconditions
    /// The cage is valid ([`Cage::check`]). A cage that violates its invariants after a successful run of the
    /// operation is a bug of the operation, raised as [`BugKind::Check`], not an error of the user.
    ///
    /// # Errors
    /// What the operation reports about its parameters or the elements it names: see its parameter type; and
    /// [`CageError::Frozen`] if it removed a frozen vertex. The input cage is untouched in every case.
    ///
    /// # Cost
    /// The cost of the operation, plus O(frozen vertices) for the restoration and O(elements) for the check of the
    /// part of the cage whose topology changed.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 3.0,
    ///     height: 4.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let applied = Cage::new().apply(&op, &NoGeometry).expect("the sizes are positive");
    /// // A cube of 8 vertices, 12 edges and 6 faces, whose faces point outward: the volume is positive.
    /// assert_eq!(applied.cage.vertex_count(), 8);
    /// assert_eq!(applied.cage.edge_count(), 12);
    /// assert_eq!(applied.cage.face_count(), 6);
    /// assert!((applied.cage.signed_volume() - 24.0).abs() < 1e-12);
    /// # let _ = Vec3::ZERO;
    /// ```
    pub fn apply(&self, op: &CageOp, context: &dyn GeometrySource) -> Result<Applied, CageError> {
        self.apply_images(op, &[], context)
    }

    /// Applies an operation that names elements of the expanded cage: each element it names is a source in the domain,
    /// and `images` says which image of it is meant (see [`Cage::expansion`]).
    ///
    /// For a cage without symmetric components, or an operation that names nothing in one, the images must all be 0 and
    /// this is [`Cage::apply`]. Otherwise the operation runs on the domain alone if it only moves vertices, else on the
    /// expanded cage: it is carried into the frame of the first element it names (that element becomes its source, and
    /// every geometric parameter is mapped by the inverse of its group element), the elements it works on as a set are
    /// replaced by all their images, it runs, and the result is folded back into the domain, which numbers what is new
    /// as if the operation had run on the domain alone. The elements of the result are those of the domain.
    ///
    /// # Parameters
    /// - `op`: the operation, naming source elements.
    /// - `images`: for each element `op.elements()` lists, in that order, the image of it that is meant; missing entries
    ///   are 0.
    /// - `context`: the geometry of other features.
    ///
    /// # Errors
    /// As [`Cage::apply`]; [`CageError::NoSuchImage`] for an image an element does not have;
    /// [`CageError::NotMappable`] for a parameter that cannot be carried; [`CageError::SymmetryConflict`] if the
    /// operation joined components with different symmetries; the symmetry errors if the fold leaves a domain that
    /// cannot be expanded. The cage is untouched in every case.
    ///
    /// # Cost
    /// That of [`Cage::apply`] for a cage without symmetry or an operation that only moves vertices; otherwise the
    /// expansion, the operation on the expanded cage and the fold: O(G n log n) for a group of size G.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Frame, Plane};
    /// use pm_numerics::Vec3;
    /// use pm_subd::{
    ///     Anchor, BoxParameters, Cage, CageOp, Element, Elements, MirrorSymmetryParameters, Motion, NoGeometry,
    ///     Placement, TransformParameters, TransformSpace,
    /// };
    ///
    /// let boxed = BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Centre },
    ///     length: 2.0,
    ///     width: 2.0,
    ///     height: 2.0,
    ///     faces: [2, 1, 1],
    /// };
    /// let cage = Cage::new().apply(&CageOp::Box(boxed), &NoGeometry).expect("a box").cage;
    /// let face = cage.faces().next().expect("a face").0;
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("a frame"));
    /// let mirror = CageOp::MirrorSymmetry(MirrorSymmetryParameters { faces: vec![face], planes: vec![plane] });
    /// let half = cage.apply(&mirror, &NoGeometry).expect("symmetric").cage;
    ///
    /// // Raise a vertex of the domain: its image on the other side rises with it.
    /// let (vertex, _) = half.vertices().find(|(_, v)| v.position().x > 0.5).expect("a vertex");
    /// let up = Motion::Translation { offset: Vec3::new(0.0, 0.0, 0.5) };
    /// let op = CageOp::Transform(TransformParameters {
    ///     elements: Elements { vertices: vec![vertex], ..Elements::default() },
    ///     motion: up,
    ///     soft: None,
    ///     space: TransformSpace::World,
    /// });
    /// assert_eq!(op.elements(), vec![Element::Vertex(vertex)]);
    /// let raised = half.apply_images(&op, &[0], &NoGeometry).expect("a move").cage;
    /// let expanded = raised.expansion().expect("expandable");
    /// let (_, mirrored) = expanded.cage().vertices().find(|(_, v)| v.position().x < -0.5 && v.position().z > 1.0).expect("the image");
    /// assert!(mirrored.position().x < 0.0);
    /// ```
    pub fn apply_images(
        &self,
        op: &CageOp,
        images: &[u32],
        context: &dyn GeometrySource,
    ) -> Result<Applied, CageError> {
        if self.symmetries.is_empty() || op.is_symmetry_tool() {
            if let Some((element, _)) = op.elements().into_iter().zip(images).find(|&(_, &image)| image != 0) {
                return Err(CageError::NoSuchImage(element));
            }
            return self.apply_plain(op, context);
        }
        self.apply_symmetric(op, images, context)
    }

    /// Applies an operation to the cage as it is, without regard to its symmetries.
    pub(crate) fn apply_plain(&self, op: &CageOp, context: &dyn GeometrySource) -> Result<Applied, CageError> {
        let Outcome {
            cage,
            created,
            selection,
            deviation,
        } = self.run_operation(op, context)?;
        let cage = self.restore_frozen(cage)?;
        self.finish(op, cage, created, selection, deviation)
    }

    /// The cage after the check that an operation left it valid; a violation is a bug of the operation.
    pub(crate) fn finish(
        &self,
        op: &CageOp,
        cage: Cage,
        created: Elements,
        selection: Elements,
        deviation: Option<f64>,
    ) -> Result<Applied, CageError> {
        if let Err(violation) = cage.check() {
            Bug::raise(
                BugKind::Check,
                Module::Subd,
                Vec::new(),
                format!("the operation {op:?} left a cage that violates its invariants: {violation:?}"),
            );
        }
        Ok(Applied {
            cage,
            created,
            selection,
            deviation,
        })
    }

    /// Runs the operation on the cage: the function of its tool.
    pub(crate) fn run_operation(&self, op: &CageOp, context: &dyn GeometrySource) -> Result<Outcome, CageError> {
        Ok(match op {
            CageOp::Box(parameters) => cuboid::run(self, parameters, context)?,
            CageOp::Plane(parameters) => plane::run(self, parameters, context)?,
            CageOp::Weld(parameters) => weld::run(self, parameters, context)?,
            CageOp::WeldByDistance(parameters) => weld::run_by_distance(self, parameters, context)?,
            CageOp::Stitch(parameters) => stitch::run(self, parameters, context)?,
            CageOp::Unweld(parameters) => unweld::run(self, parameters, context)?,
            CageOp::Delete(parameters) => delete::run(self, parameters, context)?,
            CageOp::Dissolve(parameters) => dissolve::run(self, parameters, context)?,
            CageOp::Collapse(parameters) => collapse::run(self, parameters, context)?,
            CageOp::SpinEdge(parameters) => spin::run(self, parameters, context)?,
            CageOp::Duplicate(parameters) => duplicate::run(self, parameters, context)?,
            CageOp::Detach(parameters) => detach::run(self, parameters, context)?,
            CageOp::Flip(parameters) => flip::run(self, parameters, context)?,
            CageOp::Mirror(parameters) => mirror::run(self, parameters, context)?,
            CageOp::Crease(parameters) => crease::run_crease(self, parameters, context)?,
            CageOp::Uncrease(parameters) => crease::run_uncrease(self, parameters, context)?,
            CageOp::Sharpness(parameters) => sharpness::run(self, parameters, context)?,
            CageOp::Freeze(parameters) => freeze::run_freeze(self, parameters, context)?,
            CageOp::Unfreeze(parameters) => freeze::run_unfreeze(self, parameters, context)?,
            CageOp::Transform(parameters) => transform::run(self, parameters, context)?,
            CageOp::Slide(parameters) => slide::run(self, parameters, context)?,
            CageOp::Smooth(parameters) => smooth::run(self, parameters, context)?,
            CageOp::Flatten(parameters) => flatten::run(self, parameters, context)?,
            CageOp::Straighten(parameters) => straighten::run(self, parameters, context)?,
            CageOp::Circularize(parameters) => circularize::run(self, parameters, context)?,
            CageOp::SetPosition(parameters) => set_position::run(self, parameters, context)?,
            CageOp::Face(parameters) => face::run(self, parameters, context)?,
            CageOp::ExtrudeFaces(parameters) => extrude::run_faces(self, parameters, context)?,
            CageOp::ExtrudeEdges(parameters) => extrude::run_edges(self, parameters, context)?,
            CageOp::Inset(parameters) => inset::run(self, parameters, context)?,
            CageOp::InsertLoop(parameters) => insert_loop::run(self, parameters, context)?,
            CageOp::InsertPoint(parameters) => insert_point::run(self, parameters, context)?,
            CageOp::Subdivide(parameters) => subdivide::run(self, parameters, context)?,
            CageOp::FillHole(parameters) => fill_hole::run(self, parameters, context)?,
            CageOp::Bridge(parameters) => bridge::run(self, parameters, context)?,
            CageOp::OffsetEdges(parameters) => offset_edges::run(self, parameters, context)?,
            CageOp::Bevel(parameters) => bevel::run(self, parameters, context)?,
            CageOp::Interpolate(parameters) => interpolate::run(self, parameters, context)?,
            CageOp::Pull(parameters) => pull::run(self, parameters, context)?,
            CageOp::Thicken(parameters) => thicken::run(self, parameters, context)?,
            CageOp::Disc(parameters) => disc::run(self, parameters, context)?,
            CageOp::Cylinder(parameters) => cylinder::run(self, parameters, context)?,
            CageOp::Cone(parameters) => cone::run(self, parameters, context)?,
            CageOp::Sphere(parameters) => sphere::run(self, parameters, context)?,
            CageOp::Quadball(parameters) => quadball::run(self, parameters, context)?,
            CageOp::Torus(parameters) => torus::run(self, parameters, context)?,
            CageOp::Slice(parameters) => slice::run(self, parameters, context)?,
            CageOp::MirrorSymmetry(parameters) => manage::run_mirror(self, parameters, context)?,
            CageOp::RadialSymmetry(parameters) => manage::run_radial(self, parameters, context)?,
            CageOp::ClearSymmetry(parameters) => manage::run_clear(self, parameters, context)?,
            CageOp::ImportMesh(mesh) => obj::run(self, mesh, context)?,
            CageOp::ExtrudeCurves(parameters) => extrude_curves::run(self, parameters, context)?,
            CageOp::Revolve(parameters) => revolve::run(self, parameters, context)?,
            CageOp::Sweep(parameters) => sweep::run(self, parameters, context)?,
            CageOp::Pipe(parameters) => pipe::run(self, parameters, context)?,
            CageOp::Loft(parameters) => loft::run(self, parameters, context)?,
            CageOp::Match(parameters) => match_chain::run(self, parameters, context)?,
            CageOp::FromFaces(parameters) => from_faces::run(self, parameters, context)?,
        })
    }

    /// The cage `result` of an operation on this cage with every frozen vertex of this cage at its old position.
    ///
    /// # Errors
    /// [`CageError::Frozen`] if `result` lacks a vertex that is frozen here.
    pub(crate) fn restore_frozen(&self, result: Cage) -> Result<Cage, CageError> {
        let mut restore = None;
        for (id, vertex) in self.vertices().filter(|(_, vertex)| vertex.is_frozen()) {
            let Some(after) = result.try_vertex(id) else {
                return Err(CageError::Frozen(id));
            };
            if !equal_exact(
                &after.position(),
                &vertex.position(),
                "a frozen vertex is stored, not computed: an operation leaves its bits or writes others",
            ) {
                restore
                    .get_or_insert_with(|| CageBuilder::new(&result))
                    .set_position(id, vertex.position());
            }
        }
        Ok(restore.map_or(result, |builder| builder.finish().cage))
    }
}
