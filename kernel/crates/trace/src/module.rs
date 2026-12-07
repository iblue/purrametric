//! The enums every layer uses to say where something happened: [`Module`] names a layer of the kernel,
//! [`TopologyKind`] a kind of topological object.
//!
//! Both live in the lowest crate although they name concepts of higher layers. They are plain lists of names, like
//! the kinds of bugs: every layer records in the trace and raises bugs, and the trace and the errors must name the
//! layer and the kind of object without depending on it. With `Module` in the errors crate, the trace would depend on
//! errors, errors on naming (bugs name objects), naming on numerics (boxes) and numerics on the trace, a cycle.

/// A layer of the kernel, top to bottom in the order of the layers.
///
/// Every crate of the kernel below the protocol has a module to record or raise under, also the crates that serve all
/// layers (`Errors`, `Cache`, `Trace`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Module {
    /// The part, its features and their regeneration.
    Features,
    /// Reading and writing bodies in the formats of other systems, e.g. STEP.
    Exchange,
    /// Operations on the world: sweeps, booleans, blends.
    Operations,
    /// Evaluation of finished bodies: tessellation, mass properties, checks.
    Analysis,
    /// Algorithms on single faces: intersection, classification.
    FaceAlgorithms,
    /// Geometry seen through the orientation of the topology.
    OrientedGeometry,
    /// The world with its bodies, faces, edges and vertices.
    Topology,
    /// The sketch and its solver.
    Sketch,
    /// The subdivision cage, its operations and its surface.
    Subd,
    /// Algorithms on curves and surfaces: intersections, projections.
    GeometricAlgorithms,
    /// Curves and surfaces.
    Geometry,
    /// The persistent arena and the persistent map.
    Arena,
    /// Bugs and the boundary that catches them.
    Errors,
    /// Names of objects and their relations.
    Naming,
    /// Solvers, linear algebra, vectors, boxes.
    Numerics,
    /// Values built on first access.
    Cache,
    /// The trace itself.
    Trace,
}

impl Module {
    /// The identifier of the module, as in the source, for logs (e.g. `"FaceAlgorithms"`).
    ///
    /// # Cost
    /// O(1), no allocation.
    pub fn name(self) -> &'static str {
        match self {
            Module::Features => "Features",
            Module::Exchange => "Exchange",
            Module::Operations => "Operations",
            Module::Analysis => "Analysis",
            Module::FaceAlgorithms => "FaceAlgorithms",
            Module::OrientedGeometry => "OrientedGeometry",
            Module::Topology => "Topology",
            Module::Sketch => "Sketch",
            Module::Subd => "Subd",
            Module::GeometricAlgorithms => "GeometricAlgorithms",
            Module::Geometry => "Geometry",
            Module::Arena => "Arena",
            Module::Errors => "Errors",
            Module::Naming => "Naming",
            Module::Numerics => "Numerics",
            Module::Cache => "Cache",
            Module::Trace => "Trace",
        }
    }
}

/// A kind of object of the topology, e.g. to say which arena an index of an event or an error refers to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum TopologyKind {
    /// A body.
    Body,
    /// A shell of a body.
    Shell,
    /// A face.
    Face,
    /// A loop of a face.
    Loop,
    /// A lane: one side of an edge in a loop.
    Lane,
    /// An edge.
    Edge,
    /// A vertex.
    Vertex,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_are_the_identifiers() {
        assert_eq!(Module::FaceAlgorithms.name(), "FaceAlgorithms");
        assert_eq!(Module::Trace.name(), "Trace");
        assert_eq!(Module::Exchange.name(), "Exchange");
        assert_eq!(
            format!("{:?}", Module::GeometricAlgorithms),
            Module::GeometricAlgorithms.name()
        );
    }

    #[test]
    fn modules_are_ordered_top_to_bottom() {
        assert!(Module::Features < Module::Exchange && Module::Exchange < Module::Operations);
        assert!(Module::Geometry < Module::Numerics);
        assert!(Module::Numerics < Module::Trace);
    }
}
