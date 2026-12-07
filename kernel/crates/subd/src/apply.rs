//! The one function that runs an operation on a cage: [`Cage::apply`].

use pm_errors::{Bug, BugKind};
use pm_numerics::equal_exact;
use pm_trace::Module;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::CageError;
use crate::ops::Outcome;
use crate::ops::cuboid::{self, BoxParameters};
use crate::ops::plane::{self, PlaneParameters};
// The tools that edit the topology (Face, Extrude, Inset, Insert Loop, Offset Edges, Insert Point, Subdivide, Bevel,
// Bridge, Fill Hole).
use crate::ops::bevel::{self, BevelParameters};
use crate::ops::bridge::{self, BridgeParameters};
use crate::ops::extrude::{self, ExtrudeEdgesParameters, ExtrudeFacesParameters};
use crate::ops::face::{self, FaceParameters};
use crate::ops::fill_hole::{self, FillHoleParameters};
use crate::ops::insert_loop::{self, InsertLoopParameters};
use crate::ops::insert_point::{self, InsertPointParameters};
use crate::ops::inset::{self, InsetParameters};
use crate::ops::offset_edges::{self, OffsetEdgesParameters};
use crate::ops::subdivide::{self, SubdivideParameters};
use crate::source::GeometrySource;

/// A tool: one variant per tool, with the parameters of the tool.
#[derive(Clone, Debug, PartialEq)]
pub enum CageOp {
    /// A closed box of quads, added as a component.
    Box(BoxParameters),
    /// An open rectangle of quads, added as a component.
    Plane(PlaneParameters),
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
}

impl Cage {
    /// Applies an operation: the only way a cage changes. The cage itself is never changed; the result is a new cage
    /// that shares everything the operation left alone.
    ///
    /// In order: the operation runs on the cage (each tool is a function of its own module that builds the new cage
    /// through a [`CageBuilder`]); a frozen vertex the operation moved gets its old position back, and an operation
    /// that removed one fails; the invariants of the new cage are checked. The symmetry of a component, when the cage
    /// has one, is expanded before the operation and folded back after it; a cage has none yet.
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
        let Outcome {
            cage,
            created,
            selection,
        } = match op {
            CageOp::Box(parameters) => cuboid::run(self, parameters, context)?,
            CageOp::Plane(parameters) => plane::run(self, parameters, context)?,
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
        };
        let cage = self.restore_frozen(cage)?;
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
