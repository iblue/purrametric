//! The reading of STEP (ISO 10303, the boundary representation of AP203, AP214 and AP242): the solids of an
//! exchange structure as a boundary description, built into a world by the import of the operations.
//!
//! What is read:
//!
//! - **Solids:** every `MANIFOLD_SOLID_BREP` (one closed shell) and `BREP_WITH_VOIDS` (an outer shell and oriented
//!   cavities), in the order of their instance numbers, in the coordinates of the part.
//! - **Placements:** a file that places a representation in another one by a transformation other than the
//!   identity (an assembly: `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`, `MAPPED_ITEM`) is refused
//!   ([`StepError::Unsupported`]); placements that move nothing, as exporters of single parts write them, are
//!   accepted.
//! - **Surfaces:** plane, cylinder, cone, sphere, torus, the degenerate torus and B-spline surfaces (also rational,
//!   simple or complex instances, a closed direction in the unclamped form periodic), with the knot rules of the
//!   kernel. Surfaces of extrusion or revolution are refused ([`StepError::Unsupported`]); no file of the library
//!   (Onshape writes them as B-spline surfaces) has needed them.
//! - **Curves:** line, circle, ellipse and B-spline curves (also rational), with the knot rules of the kernel.
//! - **Units:** the length unit and the plane angle unit of the context of the representation, SI with prefix or a
//!   conversion-based unit on top of one (e.g. inch, degree).
//!
//! Lengths become millimetres, angles radians. The orientation follows the standard: an edge curve with `same_sense`
//! false runs against its curve, an oriented edge with orientation false against its edge curve, a face bound with
//! orientation false against its loop, a face with `same_sense` false against its surface, an oriented shell with
//! orientation false against its shell.
//!
//! The names come from the caller, by the index of every object in the boundary description ([`ImportCell`]): the
//! faces counted over all solids in the order of the file. Naming them is the business of the feature that imports.
//!
//! Decision on placements: refused, not applied. Applying them means reading the product structure (a solid of a
//! part used several times is placed once per use), and writers differ in which of the two placements of an
//! `ITEM_DEFINED_TRANSFORMATION` belongs to the assembly and which to the component; read without a file of each
//! writer to test against, a guess would put the solids of an assembly silently in the wrong place. Refused, the
//! file fails with the number of the placement, and the import of single parts, the use the feature has, stays
//! exact. Rejected: ignoring the placements (the solids of an assembly overlap at the origin of each part).

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_geometry::{
    Circle, Cone, Curve, Cylinder, Ellipse, Frame, KnotVector, Line, NurbsCurve, NurbsError, NurbsSurface, Plane,
    Sphere, Surface, Torus,
};
use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance, same_parameter};
use pm_operations::prelude::*;
use pm_operations::{BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec, ImportCell, ImportError};
use pm_topology::{BodyId, Direction, Facing, World};

use crate::part21::{Instance, Parameter, Part21, SyntaxError};

/// Millimetres per metre: the factor of an SI length without prefix.
const MILLIMETRES_PER_METRE: f64 = 1000.0;

/// The positions of the attributes read in the parameter lists of their entities, in the order of the schemas of
/// ISO 10303 (parts 41, 42 and 43): a simple instance lists the inherited attributes first, so most begin with the
/// name of a representation item or a topological item at 0. A partial entity of a complex instance lists only its
/// own attributes.
mod position {
    /// The outer shell of a `MANIFOLD_SOLID_BREP` and a `BREP_WITH_VOIDS`.
    pub(super) const OUTER_SHELL: usize = 1;
    /// The cavities of a `BREP_WITH_VOIDS`.
    pub(super) const VOIDS: usize = 2;
    /// The faces of a `CLOSED_SHELL`.
    pub(super) const SHELL_FACES: usize = 1;
    /// The shell an `ORIENTED_CLOSED_SHELL` turns.
    pub(super) const ORIENTED_SHELL: usize = 2;
    /// The orientation of an `ORIENTED_CLOSED_SHELL`.
    pub(super) const SHELL_ORIENTATION: usize = 3;
    /// The bounds of an `ADVANCED_FACE`.
    pub(super) const FACE_BOUNDS: usize = 1;
    /// The surface of an `ADVANCED_FACE`.
    pub(super) const FACE_SURFACE: usize = 2;
    /// `same_sense` of an `ADVANCED_FACE`.
    pub(super) const FACE_SAME_SENSE: usize = 3;
    /// The loop of a `FACE_BOUND` or a `FACE_OUTER_BOUND`.
    pub(super) const BOUND_LOOP: usize = 1;
    /// The orientation of a `FACE_BOUND` or a `FACE_OUTER_BOUND`.
    pub(super) const BOUND_ORIENTATION: usize = 2;
    /// The oriented edges of an `EDGE_LOOP`.
    pub(super) const LOOP_EDGES: usize = 1;
    /// The edge of an `ORIENTED_EDGE`, after its derived start and end.
    pub(super) const ORIENTED_EDGE_ELEMENT: usize = 3;
    /// The orientation of an `ORIENTED_EDGE`.
    pub(super) const ORIENTED_EDGE_ORIENTATION: usize = 4;
    /// The first vertex of an `EDGE_CURVE`.
    pub(super) const EDGE_START: usize = 1;
    /// The second vertex of an `EDGE_CURVE`.
    pub(super) const EDGE_END: usize = 2;
    /// The curve of an `EDGE_CURVE`.
    pub(super) const EDGE_GEOMETRY: usize = 3;
    /// `same_sense` of an `EDGE_CURVE`.
    pub(super) const EDGE_SAME_SENSE: usize = 4;
    /// The point of a `VERTEX_POINT`.
    pub(super) const VERTEX_GEOMETRY: usize = 1;
    /// The coordinates of a `CARTESIAN_POINT` or the ratios of a `DIRECTION`.
    pub(super) const COORDINATES: usize = 1;
    /// The location of an `AXIS2_PLACEMENT_3D`.
    pub(super) const LOCATION: usize = 1;
    /// The axis of an `AXIS2_PLACEMENT_3D`, optional.
    pub(super) const AXIS: usize = 2;
    /// The reference direction of an `AXIS2_PLACEMENT_3D`, optional.
    pub(super) const REF_DIRECTION: usize = 3;
    /// The placement of an elementary surface or a conic.
    pub(super) const PLACEMENT: usize = 1;
    /// The first size of an elementary surface or a conic: a radius, the major radius of a torus, the first
    /// semi-axis of an ellipse.
    pub(super) const FIRST_SIZE: usize = 2;
    /// The second size: the semi-angle of a cone, the minor radius of a torus, the second semi-axis of an ellipse.
    pub(super) const SECOND_SIZE: usize = 3;
    /// `select_outer` of a `DEGENERATE_TOROIDAL_SURFACE`.
    pub(super) const SELECT_OUTER: usize = 4;
    /// The point of a `LINE`.
    pub(super) const LINE_POINT: usize = 1;
    /// The vector of a `LINE`.
    pub(super) const LINE_VECTOR: usize = 2;
    /// The direction of a `VECTOR`.
    pub(super) const VECTOR_DIRECTION: usize = 1;
    /// The number of attributes a simple instance of a B-spline curve or surface lists before those of
    /// `B_SPLINE_CURVE` or `B_SPLINE_SURFACE`: the name.
    pub(super) const SPLINE_NAME_ATTRIBUTES: usize = 1;
    /// The degree of a `B_SPLINE_CURVE`, among its own attributes.
    pub(super) const SPLINE_DEGREE: usize = 0;
    /// The control points of a `B_SPLINE_CURVE`, among its own attributes.
    pub(super) const SPLINE_POINTS: usize = 1;
    /// `closed_curve` of a `B_SPLINE_CURVE`, among its own attributes.
    pub(super) const SPLINE_CLOSED: usize = 3;
    /// The number of the own attributes of a `B_SPLINE_CURVE` (degree, control points, form, closed,
    /// self-intersecting), after which a simple `B_SPLINE_CURVE_WITH_KNOTS` lists its own.
    pub(super) const SPLINE_ATTRIBUTES: usize = 5;
    /// The multiplicities of the knots, among the own attributes of a `B_SPLINE_CURVE_WITH_KNOTS`.
    pub(super) const KNOT_MULTIPLICITIES: usize = 0;
    /// The values of the knots, among the own attributes of a `B_SPLINE_CURVE_WITH_KNOTS`.
    pub(super) const KNOT_VALUES: usize = 1;
    /// The degree in u of a `B_SPLINE_SURFACE`, among its own attributes.
    pub(super) const SPLINE_U_DEGREE: usize = 0;
    /// The degree in v of a `B_SPLINE_SURFACE`, among its own attributes.
    pub(super) const SPLINE_V_DEGREE: usize = 1;
    /// The rows of control points of a `B_SPLINE_SURFACE` (one list per index in u), among its own attributes.
    pub(super) const SPLINE_SURFACE_POINTS: usize = 2;
    /// `u_closed` of a `B_SPLINE_SURFACE`, among its own attributes.
    pub(super) const SPLINE_U_CLOSED: usize = 4;
    /// `v_closed` of a `B_SPLINE_SURFACE`, among its own attributes.
    pub(super) const SPLINE_V_CLOSED: usize = 5;
    /// The number of the own attributes of a `B_SPLINE_SURFACE` (two degrees, control points, form, two closed
    /// flags, self-intersecting), after which a simple `B_SPLINE_SURFACE_WITH_KNOTS` lists its own.
    pub(super) const SPLINE_SURFACE_ATTRIBUTES: usize = 7;
    /// The multiplicities of the knots in u, among the own attributes of a `B_SPLINE_SURFACE_WITH_KNOTS`.
    pub(super) const U_KNOT_MULTIPLICITIES: usize = 0;
    /// The multiplicities of the knots in v, among the own attributes of a `B_SPLINE_SURFACE_WITH_KNOTS`.
    pub(super) const V_KNOT_MULTIPLICITIES: usize = 1;
    /// The values of the knots in u, among the own attributes of a `B_SPLINE_SURFACE_WITH_KNOTS`.
    pub(super) const U_KNOT_VALUES: usize = 2;
    /// The values of the knots in v, among the own attributes of a `B_SPLINE_SURFACE_WITH_KNOTS`.
    pub(super) const V_KNOT_VALUES: usize = 3;
    /// The weights of a `RATIONAL_B_SPLINE_CURVE` (a list) or a `RATIONAL_B_SPLINE_SURFACE` (a list of rows), its
    /// only own attribute.
    pub(super) const WEIGHTS: usize = 0;
    /// The units of a `GLOBAL_UNIT_ASSIGNED_CONTEXT`, its only own attribute.
    pub(super) const UNITS: usize = 0;
    /// The prefix of an `SI_UNIT`, among its own attributes.
    pub(super) const SI_PREFIX: usize = 0;
    /// The name of an `SI_UNIT` (e.g. `METRE`), among its own attributes.
    pub(super) const SI_NAME: usize = 1;
    /// The measure of a `CONVERSION_BASED_UNIT`, among its own attributes.
    pub(super) const CONVERSION_FACTOR: usize = 1;
    /// The value of a `MEASURE_WITH_UNIT`.
    pub(super) const MEASURE_VALUE: usize = 0;
    /// The unit of a `MEASURE_WITH_UNIT`.
    pub(super) const MEASURE_UNIT: usize = 1;
    /// The transformation of a `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`, its only own attribute.
    pub(super) const RELATIONSHIP_TRANSFORMATION: usize = 0;
    /// The first placement of an `ITEM_DEFINED_TRANSFORMATION`, after its name and description.
    pub(super) const TRANSFORM_ITEM_1: usize = 2;
    /// The second placement of an `ITEM_DEFINED_TRANSFORMATION`.
    pub(super) const TRANSFORM_ITEM_2: usize = 3;
    /// The representation map of a `MAPPED_ITEM`.
    pub(super) const MAPPING_SOURCE: usize = 1;
    /// The placement a `MAPPED_ITEM` maps its representation to.
    pub(super) const MAPPING_TARGET: usize = 2;
    /// The placement a `REPRESENTATION_MAP` maps from.
    pub(super) const MAPPING_ORIGIN: usize = 0;
}

/// Why a STEP file cannot be read.
#[derive(Clone, Debug, PartialEq)]
pub enum StepError {
    /// The exchange structure does not follow the syntax.
    Syntax(SyntaxError),
    /// An instance refers to a number that does not exist.
    Missing(u64),
    /// An instance does not have the entity or the parameters its place needs; the number and what was expected.
    Malformed(u64, &'static str),
    /// An entity the reader does not support, at this number, e.g. a B-spline surface or a placement that moves a
    /// representation.
    Unsupported(u64, String),
    /// The units of the file are not a length and an angle the reader knows.
    Units(&'static str),
    /// The file has no solid.
    NoSolid,
    /// A B-spline curve breaks the rules of the kernel for knots and weights.
    Nurbs(u64, NurbsError),
    /// The import of the solids failed.
    Import(ImportError),
}

/// Reads the solids of a STEP file into `world`; returns their IDs in the order of the file. `name` names the
/// objects by their index in the boundary description, as for `OperationsWorld::import_solids`: every body and
/// every face, edges and vertices optionally.
///
/// # Preconditions
/// As for `OperationsWorld::import_solids`: `name` names every body and every face.
///
/// # Errors
/// See [`StepError`]. The world may hold objects created before an import failed.
///
/// # Cost
/// O(bytes) to read the file, O(instances) to map it, and the import: a projection per vertex of an edge and a fit
/// per lane on a curved surface.
pub fn read_step(
    text: &[u8],
    world: &mut World,
    name: impl FnMut(ImportCell) -> Option<Name>,
) -> Result<Vec<BodyId>, StepError> {
    let file = Part21::parse(text).map_err(StepError::Syntax)?;
    let units = Units::of(&file)?;
    let mut reader = Reader {
        file: &file,
        units,
        spec: BoundarySpec::default(),
        vertices: BTreeMap::new(),
        edges: BTreeMap::new(),
    };
    reader.refuse_placements()?;
    for (number, instance) in file.instances() {
        match instance.simple_name() {
            Some("MANIFOLD_SOLID_BREP") => {
                let outer = Attributes::of(&file, number, "MANIFOLD_SOLID_BREP")?.reference(position::OUTER_SHELL)?;
                let solid = BoundarySolid {
                    shells: vec![reader.shell(outer, true)?],
                };
                reader.spec.solids.push(solid);
            }
            Some("BREP_WITH_VOIDS") => {
                let brep = Attributes::of(&file, number, "BREP_WITH_VOIDS")?;
                let mut shells = vec![reader.shell(brep.reference(position::OUTER_SHELL)?, true)?];
                for void in brep.references(position::VOIDS)? {
                    shells.push(reader.shell(void, true)?);
                }
                reader.spec.solids.push(BoundarySolid { shells });
            }
            _ => {}
        }
    }
    if reader.spec.solids.is_empty() {
        return Err(StepError::NoSolid);
    }
    world.import_solids(&reader.spec, name).map_err(StepError::Import)
}

/// The factors from the units of the file to millimetres and radians.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Units {
    length: f64,
    angle: f64,
}

impl Units {
    /// The units of the first context that assigns global units: the length unit and the plane angle unit among
    /// them. A file without such a context uses millimetres and radians.
    fn of(file: &Part21) -> Result<Units, StepError> {
        let mut units = Units {
            length: 1.0,
            angle: 1.0,
        };
        let Some((number, assigned)) = file
            .instances()
            .find_map(|(n, i)| i.part("GLOBAL_UNIT_ASSIGNED_CONTEXT").map(|p| (n, p)))
        else {
            return Ok(units);
        };
        let list = assigned
            .get(position::UNITS)
            .and_then(Parameter::as_list)
            .ok_or(StepError::Malformed(number, "a list of units"))?;
        for unit in list {
            let u = unit
                .as_reference()
                .ok_or(StepError::Malformed(number, "a reference to a unit"))?;
            let instance = file.get(u).ok_or(StepError::Missing(u))?;
            if instance.part("LENGTH_UNIT").is_some() {
                units.length = unit_factor(file, instance, "METRE", MILLIMETRES_PER_METRE)?;
            } else if instance.part("PLANE_ANGLE_UNIT").is_some() {
                units.angle = unit_factor(file, instance, "RADIAN", 1.0)?;
            }
        }
        Ok(units)
    }
}

/// The factor of a unit to the kernel's unit: an SI unit `base` with an optional prefix times `si_factor`, or a
/// conversion-based unit as its measure times the factor of the unit of the measure. The measure is a simple
/// instance (e.g. `LENGTH_MEASURE_WITH_UNIT(…)`) or a complex one whose `MEASURE_WITH_UNIT` part holds value and unit
/// (e.g. `( LENGTH_MEASURE_WITH_UNIT() MEASURE_WITH_UNIT(…) )`).
fn unit_factor(file: &Part21, unit: &Instance, base: &str, si_factor: f64) -> Result<f64, StepError> {
    if let Some(si) = unit.part("SI_UNIT") {
        if !matches!(si.get(position::SI_NAME), Some(Parameter::Enumeration(name)) if name == base) {
            return Err(StepError::Units("an SI unit of the expected kind"));
        }
        let prefix = match si.get(position::SI_PREFIX) {
            Some(Parameter::Unset) => 1.0,
            Some(Parameter::Enumeration(p)) => prefix_factor(p).ok_or(StepError::Units("a known SI prefix"))?,
            _ => return Err(StepError::Units("an SI prefix or $")),
        };
        return Ok(prefix * si_factor);
    }
    if let Some(conversion) = unit.part("CONVERSION_BASED_UNIT") {
        let m = conversion
            .get(position::CONVERSION_FACTOR)
            .and_then(Parameter::as_reference)
            .ok_or(StepError::Units("the measure of a conversion-based unit"))?;
        let measure = file.get(m).ok_or(StepError::Missing(m))?;
        let parameters = match measure.part("MEASURE_WITH_UNIT") {
            Some(parameters) => parameters,
            None if measure.simple_name().is_some() => measure.first_part().1,
            None => return Err(StepError::Units("the measure with unit of a conversion-based unit")),
        };
        let value = match parameters.get(position::MEASURE_VALUE) {
            Some(Parameter::Typed(_, value)) => value.as_number(),
            Some(value) => value.as_number(),
            None => None,
        }
        .ok_or(StepError::Units("the value of a conversion-based unit"))?;
        let inner = parameters
            .get(position::MEASURE_UNIT)
            .and_then(Parameter::as_reference)
            .ok_or(StepError::Units("the unit of a conversion-based unit"))?;
        let inner = file.get(inner).ok_or(StepError::Missing(inner))?;
        return Ok(value * unit_factor(file, inner, base, si_factor)?);
    }
    Err(StepError::Units("an SI or conversion-based unit"))
}

/// The factor of an SI prefix.
fn prefix_factor(prefix: &str) -> Option<f64> {
    Some(match prefix {
        "MILLI" => 1e-3,
        "CENTI" => 1e-2,
        "DECI" => 1e-1,
        "MICRO" => 1e-6,
        "KILO" => 1e3,
        _ => return None,
    })
}

/// The parameters of an entity, with the number and the name that an error about them gives: the name of the entity
/// or, where a place tells more, a description of what it expected there. A view over the instance, which holds no
/// state of its own, so that a reader can keep it across its own calls.
#[derive(Clone, Copy)]
struct Attributes<'f> {
    parameters: &'f [Parameter],
    number: u64,
    name: &'static str,
}

impl<'f> Attributes<'f> {
    fn new(parameters: &'f [Parameter], number: u64, name: &'static str) -> Attributes<'f> {
        Attributes {
            parameters,
            number,
            name,
        }
    }

    /// The parameters of the entity `name` of the instance `number`.
    ///
    /// # Errors
    /// [`StepError::Missing`] without such an instance; [`StepError::Malformed`] if it does not have the entity.
    fn of(file: &'f Part21, number: u64, name: &'static str) -> Result<Attributes<'f>, StepError> {
        let instance = file.get(number).ok_or(StepError::Missing(number))?;
        let parameters = instance.part(name).ok_or(StepError::Malformed(number, name))?;
        Ok(Attributes::new(parameters, number, name))
    }

    /// The name of the entity of the simple instance `instance`, numbered `number`, and its parameters, the errors about
    /// which give `name`.
    ///
    /// # Errors
    /// [`StepError::Unsupported`] for a complex instance.
    fn simple_entity(
        number: u64,
        instance: &'f Instance,
        name: &'static str,
    ) -> Result<(&'f str, Attributes<'f>), StepError> {
        let (entity, parameters) = instance.first_part();
        match instance.simple_name() {
            Some(_) => Ok((entity, Attributes::new(parameters, number, name))),
            None => Err(StepError::Unsupported(number, entity.to_string())),
        }
    }

    /// The same parameters, whose errors give `name`.
    fn named(self, name: &'static str) -> Attributes<'f> {
        Attributes { name, ..self }
    }

    /// The parameter at `index` as `read` gives it.
    ///
    /// # Errors
    /// [`StepError::Malformed`] without a parameter there, or if `read` gives none.
    fn at<T>(self, index: usize, read: impl FnOnce(&'f Parameter) -> Option<T>) -> Result<T, StepError> {
        self.parameters
            .get(index)
            .and_then(read)
            .ok_or(StepError::Malformed(self.number, self.name))
    }

    /// The reference at `index`.
    fn reference(self, index: usize) -> Result<u64, StepError> {
        self.at(index, Parameter::as_reference)
    }

    /// The boolean at `index`.
    fn flag(self, index: usize) -> Result<bool, StepError> {
        self.at(index, Parameter::as_bool)
    }

    /// The real at `index`.
    fn real(self, index: usize) -> Result<f64, StepError> {
        self.at(index, Parameter::as_number)
    }

    /// The list at `index`, whose items are the attributes of the view.
    fn nested(self, index: usize) -> Result<Attributes<'f>, StepError> {
        let parameters = self.at(index, Parameter::as_list)?;
        Ok(Attributes { parameters, ..self })
    }

    /// The list of references at `index`.
    fn references(self, index: usize) -> Result<Vec<u64>, StepError> {
        let list = self.nested(index)?;
        (0..list.parameters.len()).map(|i| list.reference(i)).collect()
    }

    /// All attributes as reals, e.g. weights.
    fn reals(self) -> Result<Vec<f64>, StepError> {
        (0..self.parameters.len()).map(|i| self.real(i)).collect()
    }

    /// The three numbers in the list of the coordinates of a point or the ratios of a direction.
    fn triple(self) -> Result<Vec3, StepError> {
        let c = self.nested(position::COORDINATES)?;
        Ok(Vec3::new(c.real(0)?, c.real(1)?, c.real(2)?))
    }
}

/// The reader of the topology and geometry of one file into a boundary description.
struct Reader<'f> {
    file: &'f Part21,
    units: Units,
    spec: BoundarySpec,
    /// Index in the description per number of a `VERTEX_POINT`.
    vertices: BTreeMap<u64, usize>,
    /// Index in the description per number of an `EDGE_CURVE`, and whether it runs along its curve.
    edges: BTreeMap<u64, (usize, bool)>,
}

impl Reader<'_> {
    /// Refuses a file that places a representation in another one by a transformation other than the identity: a
    /// `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION` whose `ITEM_DEFINED_TRANSFORMATION` maps a placement onto
    /// another one, or a `MAPPED_ITEM` whose target is not the origin of its map (see the module documentation).
    ///
    /// # Errors
    /// [`StepError::Unsupported`] with the number of the first such instance, or of a transformation that is not
    /// given by two placements; [`StepError::Missing`] and [`StepError::Malformed`] for placements that cannot be
    /// read.
    ///
    /// # Cost
    /// O(instances).
    fn refuse_placements(&self) -> Result<(), StepError> {
        let target = |attributes: Attributes<'_>, index: usize| self.placement(attributes.reference(index)?);
        for (number, instance) in self.file.instances() {
            let (from, to) = if let Some(relationship) =
                instance.part("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")
            {
                let name = "the transformation of a representation relationship";
                let t = Attributes::new(relationship, number, name).reference(position::RELATIONSHIP_TRANSFORMATION)?;
                let transformation = self.file.get(t).ok_or(StepError::Missing(t))?;
                let Some(items) = transformation.part("ITEM_DEFINED_TRANSFORMATION") else {
                    return Err(StepError::Unsupported(t, transformation.first_part().0.to_string()));
                };
                let items = Attributes::new(items, t, name);
                (
                    target(items, position::TRANSFORM_ITEM_1)?,
                    target(items, position::TRANSFORM_ITEM_2)?,
                )
            } else if let Some(mapped) = instance.part("MAPPED_ITEM") {
                let name = "the map of a mapped item";
                let mapped = Attributes::new(mapped, number, name);
                let map = mapped.reference(position::MAPPING_SOURCE)?;
                let origin = Attributes::of(self.file, map, "REPRESENTATION_MAP")?.named(name);
                (
                    target(origin, position::MAPPING_ORIGIN)?,
                    target(mapped, position::MAPPING_TARGET)?,
                )
            } else {
                continue;
            };
            if !from.coincides(&to) {
                return Err(StepError::Unsupported(
                    number,
                    "a placement that moves a representation".to_string(),
                ));
            }
        }
        Ok(())
    }

    /// A placement of a transformation: an `AXIS2_PLACEMENT_3D` as a frame.
    ///
    /// # Errors
    /// [`StepError::Unsupported`] for another entity, e.g. a `CARTESIAN_TRANSFORMATION_OPERATOR_3D`; as for
    /// [`Reader::frame`].
    fn placement(&self, number: u64) -> Result<Frame, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if instance.part("AXIS2_PLACEMENT_3D").is_none() {
            return Err(StepError::Unsupported(number, instance.first_part().0.to_string()));
        }
        self.frame(number)
    }

    /// The faces of a `CLOSED_SHELL` or an `ORIENTED_CLOSED_SHELL`, turned if `along` is false or the oriented shell
    /// runs against its shell.
    fn shell(&mut self, number: u64, along: bool) -> Result<Vec<BoundaryFace>, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if let Some(oriented) = instance.part("ORIENTED_CLOSED_SHELL") {
            let oriented = Attributes::new(oriented, number, "ORIENTED_CLOSED_SHELL");
            let inner = oriented.reference(position::ORIENTED_SHELL)?;
            return self.shell(inner, along == oriented.flag(position::SHELL_ORIENTATION)?);
        }
        let faces = Attributes::of(self.file, number, "CLOSED_SHELL")?.references(position::SHELL_FACES)?;
        faces.into_iter().map(|f| self.face(f, along)).collect()
    }

    /// An `ADVANCED_FACE`, turned if `along` is false.
    fn face(&mut self, number: u64, along: bool) -> Result<BoundaryFace, StepError> {
        let attributes = Attributes::of(self.file, number, "ADVANCED_FACE")?;
        let bounds = attributes.references(position::FACE_BOUNDS)?;
        let (surface, surface_facing) = self.surface(attributes.reference(position::FACE_SURFACE)?)?;
        let same_sense = attributes.flag(position::FACE_SAME_SENSE)?;
        let mut loops = Vec::with_capacity(bounds.len());
        for bound in bounds {
            let bound_instance = self.file.get(bound).ok_or(StepError::Missing(bound))?;
            let (name, bound_parameters) = bound_instance.first_part();
            if name != "FACE_BOUND" && name != "FACE_OUTER_BOUND" {
                return Err(StepError::Malformed(bound, "FACE_BOUND"));
            }
            let bound_attributes = Attributes::new(bound_parameters, bound, "FACE_BOUND");
            let lp = bound_attributes.reference(position::BOUND_LOOP)?;
            let orientation = bound_attributes.flag(position::BOUND_ORIENTATION)?;
            let mut lanes = self.edge_loop(lp)?;
            if orientation != along {
                lanes.reverse();
                for lane in &mut lanes {
                    lane.1 = lane.1.reversed();
                }
            }
            loops.push(lanes);
        }
        let facing = if same_sense == along {
            surface_facing
        } else {
            surface_facing.reversed()
        };
        Ok(BoundaryFace { surface, facing, loops })
    }

    /// The lanes of an `EDGE_LOOP`: per oriented edge the edge and the direction against the curve of the edge.
    fn edge_loop(&mut self, number: u64) -> Result<Vec<(usize, Direction)>, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if instance.part("VERTEX_LOOP").is_some() {
            return Err(StepError::Unsupported(number, "VERTEX_LOOP".to_string()));
        }
        let oriented = Attributes::of(self.file, number, "EDGE_LOOP")?.references(position::LOOP_EDGES)?;
        let mut lanes = Vec::with_capacity(oriented.len());
        for o in oriented {
            let attributes = Attributes::of(self.file, o, "ORIENTED_EDGE")?;
            let edge = attributes.reference(position::ORIENTED_EDGE_ELEMENT)?;
            let orientation = attributes.flag(position::ORIENTED_EDGE_ORIENTATION)?;
            let (index, along_curve) = self.edge(edge)?;
            let direction = if orientation == along_curve {
                Direction::Along
            } else {
                Direction::Against
            };
            lanes.push((index, direction));
        }
        Ok(lanes)
    }

    /// The index of an `EDGE_CURVE` in the description, and whether the edge curve runs along its curve
    /// (`same_sense`); added at the first use. The description's edge runs along the curve, so its start is the
    /// second vertex of an edge curve against its curve.
    fn edge(&mut self, number: u64) -> Result<(usize, bool), StepError> {
        if let Some(&known) = self.edges.get(&number) {
            return Ok(known);
        }
        let attributes = Attributes::of(self.file, number, "EDGE_CURVE")?;
        let (first, second) = (
            self.vertex(attributes.reference(position::EDGE_START)?)?,
            self.vertex(attributes.reference(position::EDGE_END)?)?,
        );
        let curve = self.curve(attributes.reference(position::EDGE_GEOMETRY)?)?;
        let same_sense = attributes.flag(position::EDGE_SAME_SENSE)?;
        let (start, end) = if same_sense { (first, second) } else { (second, first) };
        let index = self.spec.edges.len();
        self.spec.edges.push(BoundaryEdge { curve, start, end });
        self.edges.insert(number, (index, same_sense));
        Ok((index, same_sense))
    }

    /// The index of a `VERTEX_POINT` in the description, added at the first use.
    fn vertex(&mut self, number: u64) -> Result<usize, StepError> {
        if let Some(&known) = self.vertices.get(&number) {
            return Ok(known);
        }
        let point = Attributes::of(self.file, number, "VERTEX_POINT")?.reference(position::VERTEX_GEOMETRY)?;
        let point = self.point(point)?;
        let index = self.spec.vertices.len();
        self.spec.vertices.push(point);
        self.vertices.insert(number, index);
        Ok(index)
    }

    /// A `CARTESIAN_POINT` in millimetres.
    fn point(&self, number: u64) -> Result<Vec3, StepError> {
        Ok(Attributes::of(self.file, number, "CARTESIAN_POINT")?.triple()? * self.units.length)
    }

    /// A `DIRECTION`, as written (not normalized).
    fn direction(&self, number: u64) -> Result<Vec3, StepError> {
        Attributes::of(self.file, number, "DIRECTION")?.triple()
    }

    /// An `AXIS2_PLACEMENT_3D` as a frame: z the axis (default +z), x the reference direction made perpendicular to
    /// it (default +x).
    fn frame(&self, number: u64) -> Result<Frame, StepError> {
        let attributes = Attributes::of(self.file, number, "AXIS2_PLACEMENT_3D")?;
        let origin = self.point(attributes.reference(position::LOCATION)?)?;
        let optional = |i: usize, default: Vec3| match attributes.parameters.get(i) {
            Some(Parameter::Reference(d)) => self.direction(*d),
            Some(Parameter::Unset) | None => Ok(default),
            _ => Err(StepError::Malformed(number, "AXIS2_PLACEMENT_3D")),
        };
        let z = optional(position::AXIS, Vec3::Z)?;
        let x = optional(position::REF_DIRECTION, Vec3::X)?;
        if compare_exact(
            z.length(),
            0.0,
            "a direction as the file writes it: only the zero vector has length 0, any other one normalizes",
        ) == Ordering::Equal
        {
            return Err(StepError::Malformed(number, "an axis of nonzero length"));
        }
        Frame::new(origin, z, x).ok_or(StepError::Malformed(number, "a reference direction off the axis"))
    }

    /// The frame of the placement of an elementary surface or a conic.
    fn placement_frame(&self, attributes: Attributes<'_>) -> Result<Frame, StepError> {
        self.frame(attributes.named("a placement").reference(position::PLACEMENT)?)
    }

    /// A length at `index` in millimetres, which must be positive.
    fn length(&self, attributes: Attributes<'_>, index: usize) -> Result<f64, StepError> {
        let value = attributes.real(index)? * self.units.length;
        if !value.is_finite()
            || compare_exact(
                value,
                0.0,
                "a length as the file gives it, checked against the rule of its entity: a length of 0 is none",
            ) != Ordering::Greater
        {
            return Err(StepError::Malformed(attributes.number, "a positive length"));
        }
        Ok(value)
    }

    /// A surface and the facing of its STEP normal against the normal of its kernel representation.
    ///
    /// The inner sheet of a degenerate torus is represented with a negative major radius. The change of parameters
    /// u' = u + π, v' = π − v preserves the points and reverses the orientation. Its faces therefore reverse their
    /// facing, while their loops keep their direction in space. Rejected: changing the radius alone, which selects
    /// the complement of the trimmed face and can put the lower boundary of a band above its upper boundary.
    fn surface(&self, number: u64) -> Result<(Surface, Facing), StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if instance.part("B_SPLINE_SURFACE_WITH_KNOTS").is_some() {
            return self
                .spline_surface(number, instance)
                .map(|surface| (surface, Facing::Outward));
        }
        let (name, attributes) = Attributes::simple_entity(number, instance, "the parameters of a surface")?;
        let frame = || self.placement_frame(attributes);
        let size = |index: usize| self.length(attributes, index);
        let mut facing = Facing::Outward;
        let surface = match name {
            "PLANE" => Surface::Plane(Plane::new(frame()?)),
            "CYLINDRICAL_SURFACE" => Surface::Cylinder(Cylinder::new(frame()?, size(position::FIRST_SIZE)?)),
            "CONICAL_SURFACE" => {
                let radius = attributes.real(position::FIRST_SIZE)? * self.units.length;
                let half_angle = attributes.real(position::SECOND_SIZE)? * self.units.angle;
                let valid = compare_exact(
                    radius,
                    0.0,
                    "a radius as the file gives it, checked against the rule of the cone: 0 is its apex",
                ) != Ordering::Less
                    && compare_exact(
                        half_angle,
                        0.0,
                        "an angle as the file gives it, checked against the rule of the cone: 0 is a cylinder",
                    ) == Ordering::Greater
                    && compare_exact(
                        half_angle,
                        std::f64::consts::FRAC_PI_2,
                        "an angle as the file gives it, checked against the rule of the cone: a right angle is a plane",
                    ) == Ordering::Less;
                if !valid {
                    return Err(StepError::Malformed(
                        number,
                        "a cone with radius >= 0 and an angle in (0, 90°)",
                    ));
                }
                Surface::Cone(Cone::new(frame()?, radius, half_angle))
            }
            "SPHERICAL_SURFACE" => Surface::Sphere(Sphere::new(frame()?, size(position::FIRST_SIZE)?)),
            "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" => {
                let major = size(position::FIRST_SIZE)?;
                let minor = size(position::SECOND_SIZE)?;
                // The degenerate torus keeps its inner part (a lemon) unless select_outer; the kernel writes the lemon
                // with a negative major radius.
                let inner = name == "DEGENERATE_TOROIDAL_SURFACE" && !attributes.flag(position::SELECT_OUTER)?;
                if inner {
                    facing = Facing::Inward;
                }
                let major = if inner { -major } else { major };
                if compare_exact(
                    major,
                    -minor,
                    "radii as the file gives them, checked against the rule of the torus: at R = -r it is a point",
                ) != Ordering::Greater
                {
                    return Err(StepError::Malformed(number, "a torus with R > -r"));
                }
                Surface::Torus(Torus::new(frame()?, major, minor))
            }
            other => return Err(StepError::Unsupported(number, other.to_string())),
        };
        Ok((surface, facing))
    }

    /// A curve.
    fn curve(&self, number: u64) -> Result<Curve, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if instance.part("B_SPLINE_CURVE_WITH_KNOTS").is_some() {
            return self.spline(number, instance);
        }
        let (name, attributes) = Attributes::simple_entity(number, instance, "the parameters of a curve")?;
        let frame = || self.placement_frame(attributes);
        let size = |index: usize| self.length(attributes, index);
        Ok(match name {
            "LINE" => {
                let line = attributes.named("LINE");
                let (p, v) = (
                    line.reference(position::LINE_POINT)?,
                    line.reference(position::LINE_VECTOR)?,
                );
                let origin = self.point(p)?;
                let d = Attributes::of(self.file, v, "VECTOR")?.reference(position::VECTOR_DIRECTION)?;
                let direction = self.direction(d)?;
                let length = direction.length();
                if compare_exact(
                    length,
                    0.0,
                    "a direction as the file writes it: only the zero vector has length 0, any other one normalizes",
                ) == Ordering::Equal
                {
                    return Err(StepError::Malformed(d, "a direction of nonzero length"));
                }
                Curve::Line(Line::new(origin, direction * (1.0 / length)))
            }
            "CIRCLE" => Curve::Circle(Circle::new(frame()?, size(position::FIRST_SIZE)?)),
            "ELLIPSE" => {
                let f = frame()?;
                let (a, b) = (size(position::FIRST_SIZE)?, size(position::SECOND_SIZE)?);
                let larger = compare_exact(
                    a,
                    b,
                    "semi-axes as the file gives them: which one is the major axis is a choice, and where they are equal \
                     either frame describes the same curve",
                );
                if larger != Ordering::Less {
                    Curve::Ellipse(Ellipse::new(f, a, b))
                } else {
                    // The kernel's ellipse has its major axis along x: turn the frame by a quarter about z.
                    let turned = Frame::new(f.origin(), f.z(), f.y()).expect("y is perpendicular to z");
                    Curve::Ellipse(Ellipse::new(turned, b, a))
                }
            }
            other => return Err(StepError::Unsupported(number, other.to_string())),
        })
    }

    /// A B-spline curve with knots, rational if the instance has the rational part: the knots as [`spline_knots`] reads
    /// them (a closed curve in the unclamped form of STEP periodic, its repeated control points dropped), the control
    /// points in millimetres. A simple instance lists the attributes of `B_SPLINE_CURVE` after its name and those of
    /// `B_SPLINE_CURVE_WITH_KNOTS` after them; a complex one has a part for each.
    ///
    /// # Errors
    /// [`StepError::Malformed`] for missing attributes and as [`spline_knots`]; [`StepError::Unsupported`] and
    /// [`StepError::Nurbs`] as [`spline_knots`], and [`StepError::Nurbs`] for weights that break the rules of the kernel.
    fn spline(&self, number: u64, instance: &Instance) -> Result<Curve, StepError> {
        let (curve, knots) = spline_parts(
            number,
            instance,
            "B_SPLINE_CURVE",
            "B_SPLINE_CURVE_WITH_KNOTS",
            position::SPLINE_ATTRIBUTES,
        )?;
        let degree = spline_degree(curve, position::SPLINE_DEGREE, number)?;
        let curve = Attributes::new(curve, number, "control points");
        let points = self.points(curve.nested(position::SPLINE_POINTS)?)?;
        let weights = match instance.part("RATIONAL_B_SPLINE_CURVE") {
            Some(rational) => Attributes::new(rational, number, "weights")
                .nested(position::WEIGHTS)?
                .reals()?,
            None => Vec::new(),
        };
        let closed = curve
            .named("the closed flag of a B-spline curve")
            .flag(position::SPLINE_CLOSED)?;
        let (knots, first) = spline_knots(
            number,
            SplineAxis {
                degree,
                count: points.len(),
                closed,
                multiplicities: knots.get(position::KNOT_MULTIPLICITIES),
                values: knots.get(position::KNOT_VALUES),
            },
            |i, k| {
                points[i].coincides(points[k], LINEAR_RESOLUTION)
                    && (weights.is_empty() || same_weight(weights[i], weights[k]))
            },
        )?;
        let weights = weights.get(first..).map_or_else(Vec::new, <[f64]>::to_vec);
        let points = points[first..].to_vec();
        let curve = NurbsCurve::new(Arc::new(knots), points, weights).map_err(|e| StepError::Nurbs(number, e))?;
        Ok(Curve::Nurbs(Arc::new(curve)))
    }

    /// A B-spline surface with knots, rational if the instance has the rational part, read per direction as
    /// [`Reader::spline`] reads a curve: a closed direction in the unclamped form of STEP periodic, its repeated rows
    /// (in u) or columns (in v) dropped. The control points in millimetres, row by row with u the outer list, as STEP
    /// and the kernel both order them.
    ///
    /// # Errors
    /// [`StepError::Malformed`] for missing attributes, rows of different lengths, weights that do not match the
    /// control points, and as [`spline_knots`]; [`StepError::Unsupported`] and [`StepError::Nurbs`] as [`spline_knots`],
    /// and [`StepError::Nurbs`] for weights or a surface that break the rules of the kernel.
    fn spline_surface(&self, number: u64, instance: &Instance) -> Result<Surface, StepError> {
        let (surface, knots) = spline_parts(
            number,
            instance,
            "B_SPLINE_SURFACE",
            "B_SPLINE_SURFACE_WITH_KNOTS",
            position::SPLINE_SURFACE_ATTRIBUTES,
        )?;
        let list =
            Attributes::new(surface, number, "rows of control points").nested(position::SPLINE_SURFACE_POINTS)?;
        let mut rows: Vec<Vec<Vec3>> = (0..list.parameters.len())
            .map(|i| self.points(list.nested(i)?.named("control points")))
            .collect::<Result<_, _>>()?;
        let columns = rows.first().map_or(0, Vec::len);
        if rows.iter().any(|row| row.len() != columns) {
            return Err(StepError::Malformed(number, "rows of control points of equal length"));
        }
        collapse_poles(&mut rows);
        let weights: Vec<Vec<f64>> = match instance.part("RATIONAL_B_SPLINE_SURFACE") {
            Some(rational) => {
                let list = Attributes::new(rational, number, "rows of weights").nested(position::WEIGHTS)?;
                (0..list.parameters.len())
                    .map(|i| list.nested(i)?.reals())
                    .collect::<Result<_, _>>()?
            }
            None => Vec::new(),
        };
        if !weights.is_empty() && (weights.len() != rows.len() || weights.iter().any(|row| row.len() != columns)) {
            return Err(StepError::Malformed(number, "a weight per control point"));
        }
        // The control points (i, j) and (k, l) and their weights agree.
        let agree = |(i, j): (usize, usize), (k, l): (usize, usize)| {
            rows[i][j].coincides(rows[k][l], LINEAR_RESOLUTION)
                && (weights.is_empty() || same_weight(weights[i][j], weights[k][l]))
        };
        let axis = |degree: usize, count: usize, closed: usize, own: [usize; 2]| -> Result<SplineAxis<'_>, StepError> {
            Ok(SplineAxis {
                degree: spline_degree(surface, degree, number)?,
                count,
                closed: Attributes::new(surface, number, "the closed flags of a B-spline surface").flag(closed)?,
                multiplicities: knots.get(own[0]),
                values: knots.get(own[1]),
            })
        };
        let u = axis(
            position::SPLINE_U_DEGREE,
            rows.len(),
            position::SPLINE_U_CLOSED,
            [position::U_KNOT_MULTIPLICITIES, position::U_KNOT_VALUES],
        )?;
        let v = axis(
            position::SPLINE_V_DEGREE,
            columns,
            position::SPLINE_V_CLOSED,
            [position::V_KNOT_MULTIPLICITIES, position::V_KNOT_VALUES],
        )?;
        let (u_knots, u_first) = spline_knots(number, u, |i, k| (0..columns).all(|j| agree((i, j), (k, j))))?;
        let (v_knots, v_first) = spline_knots(number, v, |j, l| (0..rows.len()).all(|i| agree((i, j), (i, l))))?;
        let kept = || (u_first..rows.len()).flat_map(|i| (v_first..columns).map(move |j| (i, j)));
        let points = kept().map(|(i, j)| rows[i][j]).collect();
        let weights = if weights.is_empty() {
            Vec::new()
        } else {
            kept().map(|(i, j)| weights[i][j]).collect()
        };
        let surface = NurbsSurface::new(Arc::new(u_knots), Arc::new(v_knots), points, weights)
            .map_err(|e| StepError::Nurbs(number, e))?;
        Ok(Surface::Nurbs(Arc::new(surface)))
    }

    /// The `CARTESIAN_POINT`s of a list of references, in millimetres.
    fn points(&self, list: Attributes<'_>) -> Result<Vec<Vec3>, StepError> {
        (0..list.parameters.len())
            .map(|i| self.point(list.reference(i)?))
            .collect()
    }
}

/// The attributes of a B-spline with knots, a curve or a surface: those of the general entity `general` (e.g.
/// `B_SPLINE_CURVE`, from the degree on) and the own ones of `with_knots` (from the multiplicities on). A simple
/// instance of `with_knots` lists the name, then the `attributes` of the general entity, then its own; a complex one
/// has a part for each.
///
/// # Errors
/// [`StepError::Malformed`] if a part is missing or a simple instance has too few attributes.
fn spline_parts<'i>(
    number: u64,
    instance: &'i Instance,
    general: &'static str,
    with_knots: &'static str,
    attributes: usize,
) -> Result<(&'i [Parameter], &'i [Parameter]), StepError> {
    let own = instance
        .part(with_knots)
        .ok_or(StepError::Malformed(number, with_knots))?;
    if instance.simple_name().is_none() {
        let general = instance.part(general).ok_or(StepError::Malformed(number, general))?;
        return Ok((general, own));
    }
    let first = position::SPLINE_NAME_ATTRIBUTES;
    let knots = own
        .get(first + attributes..)
        .ok_or(StepError::Malformed(number, "the attributes of a B-spline"))?;
    Ok((&own[first..], knots))
}

/// The degree at `index` among the attributes of a B-spline: a positive integer.
fn spline_degree(parameters: &[Parameter], index: usize, number: u64) -> Result<usize, StepError> {
    match parameters.get(index) {
        Some(&Parameter::Integer(d)) if d > 0 => {
            usize::try_from(d).map_err(|_| StepError::Malformed(number, "a degree"))
        }
        _ => Err(StepError::Malformed(number, "the degree of a B-spline")),
    }
}

/// Makes every side of a net of control points that a file states as one point up to its rounding exactly that point:
/// a file writes the digits of its own computation, while a surface knows a pole by a side of one point and divides its
/// vanishing normal out only there.
///
/// # Preconditions
/// All rows have the same length.
///
/// # Cost
/// O(rows + columns) distances, with a list of indices per side.
fn collapse_poles(rows: &mut [Vec<Vec3>]) {
    let (Some(last_row), Some(last_column)) = (
        rows.len().checked_sub(1),
        rows.first().and_then(|r| r.len().checked_sub(1)),
    ) else {
        return;
    };
    let along_columns = |row: usize| (0..=last_column).map(move |j| (row, j)).collect::<Vec<_>>();
    let along_rows = |column: usize| (0..=last_row).map(move |i| (i, column)).collect::<Vec<_>>();
    for side in [
        along_columns(0),
        along_columns(last_row),
        along_rows(0),
        along_rows(last_column),
    ] {
        let (i, j) = side[0];
        let first = rows[i][j];
        if side
            .iter()
            .all(|&(k, l)| rows[k][l].coincides(first, LINEAR_RESOLUTION))
        {
            for &(k, l) in &side {
                rows[k][l] = first;
            }
        }
    }
}

/// True if two weights agree within the linear resolution relative to the first: weights are ratios without unit.
fn same_weight(a: f64, b: f64) -> bool {
    compare_with_tolerance(a, b, LINEAR_RESOLUTION * a.abs()) == Comparison::Within
}

/// One direction of a B-spline as a file states it: the degree, the number of control points (or rows of them)
/// along it, whether STEP calls it closed, and the lists of the multiplicities and the values of its knots.
#[derive(Clone, Copy)]
struct SplineAxis<'f> {
    degree: usize,
    count: usize,
    closed: bool,
    multiplicities: Option<&'f Parameter>,
    values: Option<&'f Parameter>,
}

/// The knots of one direction of a B-spline in the form of the kernel, and the index of the first control point (or
/// row) the kernel keeps. The knots are expanded by their multiplicities. A direction that STEP calls closed and that
/// is not clamped (both end knots of multiplicity degree + 1) is in the unclamped form of STEP: n control points and
/// n + p + 1 knots, the last p points repeating the first p. It becomes periodic: one period of the knots, k_p to k_n,
/// and the n − p distinct points from index p on. On the first interval of the period the kernel reads the points −p
/// to 0 (modulo their number), STEP the points 0 to p, so the kernel's point i is the STEP point i + p. Checked:
/// `repeats(i, i + n − p)` (the item i of the direction agrees with the item i + n − p) for the first p items, and the
/// knots outside the period continue it. A clamped direction stays open even where STEP calls it closed: its ends meet
/// at a clamped knot.
///
/// # Errors
/// [`StepError::Malformed`] for missing lists, a multiplicity without its knot, multiplicities that are not positive
/// integers of at most degree + 1 or whose sum exceeds the number of knots of the control points (n + degree + 1), so
/// that no file makes the reader allocate more than its own size, and for a closed direction without n + p + 1 knots
/// for n > p items; [`StepError::Unsupported`] for a closed direction whose items or knots do not repeat;
/// [`StepError::Nurbs`] for knots that break the rules of the kernel.
fn spline_knots(
    number: u64,
    axis: SplineAxis<'_>,
    repeats: impl Fn(usize, usize) -> bool,
) -> Result<(KnotVector, usize), StepError> {
    let SplineAxis { degree, count: n, .. } = axis;
    let (Some(Parameter::List(multiplicities)), Some(Parameter::List(values))) = (axis.multiplicities, axis.values)
    else {
        return Err(StepError::Malformed(number, "knots with multiplicities"));
    };
    if multiplicities.len() != values.len() {
        return Err(StepError::Malformed(number, "a multiplicity per knot"));
    }
    let most = n + degree + 1;
    let mut knots = Vec::new();
    for (m, k) in multiplicities.iter().zip(values) {
        let (&Parameter::Integer(m), Some(k)) = (m, k.as_number()) else {
            return Err(StepError::Malformed(number, "knots with multiplicities"));
        };
        let m = usize::try_from(m)
            .ok()
            .filter(|&m| (1..=degree + 1).contains(&m) && knots.len() + m <= most)
            .ok_or(StepError::Malformed(
                number,
                "multiplicities from 1 to degree + 1, at most n + degree + 1 knots in all",
            ))?;
        knots.extend(std::iter::repeat_n(k, m));
    }
    let clamped = knots.len() > 2 * degree
        && knots[..=degree].iter().all(|&k| {
            compare_exact(
                k,
                knots[0],
                "knots of one spline as the file gives them: a clamped end repeats one value",
            ) == Ordering::Equal
        })
        && knots[knots.len() - degree - 1..].iter().all(|&k| {
            compare_exact(
                k,
                knots[knots.len() - 1],
                "knots of one spline as the file gives them: a clamped end repeats one value",
            ) == Ordering::Equal
        });
    let periodic = axis.closed && !clamped;
    let (knots, first) = if periodic {
        if n <= degree || knots.len() != most {
            return Err(StepError::Malformed(number, "n + p + 1 knots for n control points"));
        }
        let distinct = n - degree;
        let period = knots[n] - knots[degree];
        let continues = (0..knots.len() - distinct).all(|i| same_parameter(knots[i + distinct] - knots[i], period));
        if !((0..degree).all(|i| repeats(i, i + distinct)) && continues) {
            return Err(StepError::Unsupported(
                number,
                "a closed B-spline that is not periodic".to_string(),
            ));
        }
        (knots[degree..=n].to_vec(), degree)
    } else {
        (knots, 0)
    };
    let knots = KnotVector::new(degree, knots, periodic).map_err(|e| StepError::Nurbs(number, e))?;
    Ok((knots, first))
}

#[cfg(test)]
mod tests {
    use std::fmt::Write;

    use pm_analysis::prelude::*;
    use pm_geometry::{CurveEval, SurfaceEval};
    use pm_naming::{Evidence, Key, Link, LinkKind, NO_RANK, Token};
    use pm_numerics::Transform;

    use super::*;

    /// The context with the units: metre (or millimetre with `milli`) and radian.
    fn context(milli: bool) -> String {
        let prefix = if milli { ".MILLI." } else { "$" };
        format!(
            "#900=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT({prefix},.METRE.) );\n\
             #901=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
             #902=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#900,#901)) \
             REPRESENTATION_CONTEXT('','') );\n"
        )
    }

    /// An exchange structure around the instances `data`.
    fn file(data: &str) -> String {
        format!(
            "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nENDSEC;\nDATA;\n{data}ENDSEC;\nEND-ISO-10303-21;\n"
        )
    }

    /// A box from the origin to `size` in the units of the file, with outward faces and every loop
    /// counterclockwise seen from outside; `turned` writes every face against its surface and every bound against its
    /// loop (the loop reversed: its edges in reverse order, each against its orientation), which must read the same.
    fn box_instances(size: Vec3, turned: bool) -> String {
        let mut s = String::new();
        let corner = |i: usize| {
            Vec3::new(
                size.x * (i & 1) as f64,
                size.y * ((i >> 1) & 1) as f64,
                size.z * (i >> 2) as f64,
            )
        };
        for i in 0..8 {
            let p = corner(i);
            let _ = writeln!(s, "#{}=CARTESIAN_POINT('',({:?},{:?},{:?}));", 10 + i, p.x, p.y, p.z);
            let _ = writeln!(s, "#{}=VERTEX_POINT('',#{});", 20 + i, 10 + i);
        }
        let mut edges = BTreeMap::new();
        let mut n = 100;
        for a in 0..8usize {
            for bit in [1usize, 2, 4] {
                if a & bit == 0 {
                    let b = a | bit;
                    let d = corner(b) - corner(a);
                    let d = d * (1.0 / d.length());
                    let _ = writeln!(s, "#{n}=DIRECTION('',({:?},{:?},{:?}));", d.x, d.y, d.z);
                    let _ = writeln!(s, "#{}=VECTOR('',#{n},1.);", n + 1);
                    let _ = writeln!(s, "#{}=LINE('',#{},#{});", n + 2, 10 + a, n + 1);
                    let _ = writeln!(s, "#{}=EDGE_CURVE('',#{},#{},#{},.T.);", n + 3, 20 + a, 20 + b, n + 2);
                    edges.insert((a, b), n + 3);
                    n += 4;
                }
            }
        }
        let faces = [
            ([0usize, 2, 3, 1], -Vec3::Z, 0usize),
            ([4, 5, 7, 6], Vec3::Z, 4),
            ([0, 1, 5, 4], -Vec3::Y, 0),
            ([2, 6, 7, 3], Vec3::Y, 2),
            ([0, 4, 6, 2], -Vec3::X, 0),
            ([1, 3, 7, 5], Vec3::X, 1),
        ];
        let mut face_numbers = Vec::new();
        for (corners, normal, origin) in faces {
            let mut oriented = Vec::new();
            for k in 0..4 {
                let (a, b) = (corners[k], corners[(k + 1) % 4]);
                let (edge, along) = match edges.get(&(a, b)) {
                    Some(&e) => (e, true),
                    None => (edges[&(b, a)], false),
                };
                let flag = if along != turned { ".T." } else { ".F." };
                let _ = writeln!(s, "#{n}=ORIENTED_EDGE('',*,*,#{edge},{flag});");
                oriented.push(n);
                n += 1;
            }
            if turned {
                oriented.reverse();
            }
            let list: Vec<String> = oriented.iter().map(|o| format!("#{o}")).collect();
            let normal = if turned { -normal } else { normal };
            let x = if normal.x == 0.0 { Vec3::X } else { Vec3::Y };
            let (flag, bound_flag) = if turned { (".F.", ".F.") } else { (".T.", ".T.") };
            let _ = writeln!(s, "#{n}=EDGE_LOOP('',({}));", list.join(","));
            let _ = writeln!(s, "#{}=FACE_OUTER_BOUND('',#{n},{bound_flag});", n + 1);
            let _ = writeln!(
                s,
                "#{}=DIRECTION('',({:?},{:?},{:?}));",
                n + 2,
                normal.x,
                normal.y,
                normal.z
            );
            let _ = writeln!(s, "#{}=DIRECTION('',({:?},{:?},{:?}));", n + 3, x.x, x.y, x.z);
            let _ = writeln!(
                s,
                "#{}=AXIS2_PLACEMENT_3D('',#{},#{},#{});",
                n + 4,
                10 + origin,
                n + 2,
                n + 3
            );
            let _ = writeln!(s, "#{}=PLANE('',#{});", n + 5, n + 4);
            let _ = writeln!(s, "#{}=ADVANCED_FACE('',(#{}),#{},{flag});", n + 6, n + 1, n + 5);
            face_numbers.push(n + 6);
            n += 7;
        }
        let list: Vec<String> = face_numbers.iter().map(|f| format!("#{f}")).collect();
        let _ = writeln!(s, "#{n}=CLOSED_SHELL('',({}));", list.join(","));
        let _ = writeln!(s, "#{}=MANIFOLD_SOLID_BREP('',#{n});", n + 1);
        s
    }

    /// The names an import feature numbered 1 would give: every object a twin of its kind, keyed by its index in
    /// the file.
    fn import_name(cell: ImportCell) -> Option<Name> {
        let feature = Name::numbered(None, Token::Import, 1);
        let (role, index) = match cell {
            ImportCell::Body(i) => (Token::Body, i),
            ImportCell::Face(i) => (Token::Face, i),
            ImportCell::Edge(i) => (Token::SideEdge, i),
            ImportCell::Vertex(i) => (Token::Corner, i),
        };
        let key = Key {
            evidence: Evidence::Stored(vec![u32::try_from(index).expect("a small file")]),
            rank: NO_RANK,
            ambiguous: false,
        };
        let base = Name::created(feature.clone(), role, vec![]);
        Some(Name::linked(base, Link::new(LinkKind::Twin, feature, key, None)))
    }

    fn read(text: &str) -> Result<(World, Vec<BodyId>), StepError> {
        let mut world = World::new();
        let bodies = read_step(text.as_bytes(), &mut world, import_name)?;
        Ok((world, bodies))
    }

    fn volume(world: &World, body: BodyId) -> f64 {
        let l = world.body(body).bounding_box(&Transform::IDENTITY).diagonal();
        world
            .body(body)
            .mass_properties(1e-12 * l * l * l)
            .expect("converges")
            .volume
    }

    #[test]
    fn a_box_in_metres_reads_as_a_valid_solid_in_millimetres() {
        let text = file(&(context(false) + &box_instances(Vec3::new(0.002, 0.003, 0.004), false)));
        let (world, bodies) = read(&text).expect("reads");
        assert_eq!(bodies.len(), 1);
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 24.0).abs() < 1e-9);
        // The caller names the objects by their index in the file.
        let faces: Vec<String> = world.body(bodies[0]).faces().map(|f| f.name().to_text()).collect();
        assert_eq!(faces.len(), 6);
        for (i, face) in faces.iter().enumerate() {
            assert_eq!(*face, format!("Import 1 · Face() ‹Import 1: Twin, Stored {i}›"));
        }
        assert_eq!(
            world.body(bodies[0]).name().to_text(),
            "Import 1 · Body() ‹Import 1: Twin, Stored 0›"
        );
    }

    #[test]
    fn millimetres_stay_and_a_file_without_units_is_in_millimetres() {
        for data in [
            context(true) + &box_instances(Vec3::new(2.0, 3.0, 4.0), false),
            box_instances(Vec3::new(2.0, 3.0, 4.0), false),
        ] {
            let (world, bodies) = read(&file(&data)).expect("reads");
            assert!((volume(&world, bodies[0]) - 24.0).abs() < 1e-9);
        }
    }

    #[test]
    fn the_inner_sheet_of_a_degenerate_torus_preserves_the_trimmed_solid() {
        // R = 3, r = 5, cut at z = ±3: the tube circle has radial offset 4 at each cap. The inner sheet is a
        // lemon of radius 1 at the caps and 2 at its equator; the outer sheet has radii 7 and 8 respectively.
        // Both share the same circle in a meridian, so their volumes and areas follow by integrating that circle.
        let pi = std::f64::consts::PI;
        let angle = pm_numerics::asin(3.0 / 5.0);
        for outer in [false, true] {
            let flag = if outer { ".T." } else { ".F." };
            let radius = if outer { 7.0 } else { 1.0 };
            let data = format!(
                "#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
                 #2=CARTESIAN_POINT('',(0.,0.,-3.));\n\
                 #3=CARTESIAN_POINT('',(0.,0.,3.));\n\
                 #4=DIRECTION('',(0.,0.,1.));\n\
                 #5=DIRECTION('',(1.,0.,0.));\n\
                 #6=AXIS2_PLACEMENT_3D('',#1,#4,#5);\n\
                 #7=AXIS2_PLACEMENT_3D('',#2,#4,#5);\n\
                 #8=AXIS2_PLACEMENT_3D('',#3,#4,#5);\n\
                 #9=DEGENERATE_TOROIDAL_SURFACE('',#6,3.,5.,{flag});\n\
                 #10=CIRCLE('',#7,{radius:?});\n\
                 #11=CIRCLE('',#8,{radius:?});\n\
                 #12=CARTESIAN_POINT('',({radius:?},0.,-3.));\n\
                 #13=CARTESIAN_POINT('',({radius:?},0.,3.));\n\
                 #14=VERTEX_POINT('',#12);\n\
                 #15=VERTEX_POINT('',#13);\n\
                 #16=EDGE_CURVE('',#14,#14,#10,.T.);\n\
                 #17=EDGE_CURVE('',#15,#15,#11,.T.);\n\
                 #18=ORIENTED_EDGE('',*,*,#16,.T.);\n\
                 #19=ORIENTED_EDGE('',*,*,#17,.F.);\n\
                 #20=ORIENTED_EDGE('',*,*,#16,.F.);\n\
                 #21=ORIENTED_EDGE('',*,*,#17,.T.);\n\
                 #22=EDGE_LOOP('',(#18));\n\
                 #23=EDGE_LOOP('',(#19));\n\
                 #24=EDGE_LOOP('',(#20));\n\
                 #25=EDGE_LOOP('',(#21));\n\
                 #26=FACE_BOUND('',#22,.T.);\n\
                 #27=FACE_BOUND('',#23,.T.);\n\
                 #28=FACE_BOUND('',#24,.T.);\n\
                 #29=FACE_BOUND('',#25,.T.);\n\
                 #30=PLANE('',#7);\n\
                 #31=PLANE('',#8);\n\
                 #32=ADVANCED_FACE('',(#26,#27),#9,{flag});\n\
                 #33=ADVANCED_FACE('',(#28),#30,.F.);\n\
                 #34=ADVANCED_FACE('',(#29),#31,.T.);\n\
                 #35=CLOSED_SHELL('',(#32,#33,#34));\n\
                 #36=MANIFOLD_SOLID_BREP('',#35);\n"
            );
            let text = file(&(context(true) + &data));
            let (world, bodies) = read(&text).expect("the capped torus imports");
            assert_eq!(bodies.len(), 1);
            assert_eq!(world.deep_check(None), vec![]);
            let cross_term = 72.0 + 150.0 * angle;
            let expected_volume = pi * (186.0 + if outer { cross_term } else { -cross_term });
            assert!((volume(&world, bodies[0]) - expected_volume).abs() < 1e-8);
            let expected_area = 60.0 * pi * (1.0 + if outer { angle } else { -angle }) + 2.0 * pi * radius * radius;
            let body = world.body(bodies[0]);
            assert!((body.area(1e-9).expect("the area converges") - expected_area).abs() < 1e-8);
            let mass = body.mass_properties(1e-9).expect("the mass converges");
            assert!(mass.centroid.length() < 1e-9, "the solid is symmetric about the origin");
        }
    }

    #[test]
    fn faces_and_bounds_against_their_surfaces_and_loops_read_the_same() {
        let text = file(&(context(true) + &box_instances(Vec3::new(2.0, 3.0, 4.0), true)));
        let (world, bodies) = read(&text).expect("reads");
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 24.0).abs() < 1e-9);
    }

    #[test]
    fn a_conversion_based_unit_multiplies_its_measure() {
        let data = "#900=( CONVERSION_BASED_UNIT('INCH',#903) LENGTH_UNIT() NAMED_UNIT(*) );\n\
                    #903=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#904);\n\
                    #904=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
                    #902=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#900)) \
                    REPRESENTATION_CONTEXT('','') );\n";
        let text = file(&(data.to_string() + &box_instances(Vec3::new(1.0, 1.0, 1.0), false)));
        let (world, bodies) = read(&text).expect("reads");
        assert!((volume(&world, bodies[0]) - 25.4 * 25.4 * 25.4).abs() < 1e-6);
    }

    #[test]
    fn a_complex_measure_of_a_conversion_based_unit_reads_its_measure_with_unit() {
        let data = "#900=( CONVERSION_BASED_UNIT('INCH',#903) LENGTH_UNIT() NAMED_UNIT(*) );\n\
                    #903=( LENGTH_MEASURE_WITH_UNIT() MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#904) );\n\
                    #904=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
                    #902=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#900)) \
                    REPRESENTATION_CONTEXT('','') );\n";
        let text = file(&(data.to_string() + &box_instances(Vec3::new(1.0, 1.0, 1.0), false)));
        let (world, bodies) = read(&text).expect("reads");
        assert!((volume(&world, bodies[0]) - 25.4 * 25.4 * 25.4).abs() < 1e-6);
        let without = data.replace("MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#904)", "LENGTH_MEASURE(25.4)");
        let text = file(&(without + &box_instances(Vec3::new(1.0, 1.0, 1.0), false)));
        assert_eq!(
            read(&text).err(),
            Some(StepError::Units("the measure with unit of a conversion-based unit"))
        );
    }

    #[test]
    fn unknown_units_fail() {
        let data = "#900=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.NANO.,.METRE.) );\n\
                    #902=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#900)) \
                    REPRESENTATION_CONTEXT('','') );\n";
        let text = file(&(data.to_string() + &box_instances(Vec3::new(1.0, 1.0, 1.0), false)));
        assert_eq!(read(&text).err(), Some(StepError::Units("a known SI prefix")));
    }

    #[test]
    fn a_file_without_solids_and_a_broken_file_fail() {
        assert_eq!(
            read(&file("#1=CARTESIAN_POINT('',(0.,0.,0.));\n")).err(),
            Some(StepError::NoSolid)
        );
        assert!(matches!(
            read("DATA;\n#1=LINE(;\nENDSEC;").err(),
            Some(StepError::Syntax(_))
        ));
        assert_eq!(
            read(&file("#1=MANIFOLD_SOLID_BREP('',#2);\n")).err(),
            Some(StepError::Missing(2))
        );
    }

    #[test]
    fn a_box_with_its_top_on_a_spline_surface_reads_as_the_box() {
        // The top of the unit box (the second plane of the file) as the bilinear B-spline surface of the same square:
        // u along x, v along y, its normal +z out of the box.
        let corners = "#9001=CARTESIAN_POINT('',(0.,0.,1.));\n#9002=CARTESIAN_POINT('',(0.,1.,1.));\n\
                       #9003=CARTESIAN_POINT('',(1.,0.,1.));\n#9004=CARTESIAN_POINT('',(1.,1.,1.));\n";
        let spline = "B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#9001,#9002),(#9003,#9004)),.UNSPECIFIED.,.F.,.F.,.F.,\
                      (2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);";
        let data = box_instances(Vec3::new(1.0, 1.0, 1.0), false);
        let top = data
            .lines()
            .filter(|l| l.contains("=PLANE("))
            .nth(1)
            .expect("a box has six planes");
        let (number, _) = top.split_once('=').expect("an instance");
        let data = data.replace(top, &format!("{number}={spline}")) + corners;
        let (world, bodies) = read(&file(&data)).expect("reads");
        assert_eq!(world.deep_check(None), vec![]);
        assert!((volume(&world, bodies[0]) - 1.0).abs() < 1e-9);
        let nurbs = world
            .body(bodies[0])
            .faces()
            .filter(|f| matches!(f.surface(), Surface::Nurbs(_)));
        assert_eq!(nurbs.count(), 1);
    }

    /// The control points of a ring of four points around the z axis, the first three repeated (the unclamped form of
    /// a closed cubic), at z = 0 and z = 1, as rows of the list of a B-spline surface; the points from #10 on.
    fn ring_surface(data: &mut String) -> String {
        let ring = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
        let mut rows = Vec::new();
        for (i, &(x, y)) in ring.iter().chain(&ring[..3]).enumerate() {
            let (low, high) = (10 + 2 * i, 11 + 2 * i);
            let _ = writeln!(data, "#{low}=CARTESIAN_POINT('',({x:?},{y:?},0.));");
            let _ = writeln!(data, "#{high}=CARTESIAN_POINT('',({x:?},{y:?},1.));");
            rows.push(format!("(#{low},#{high})"));
        }
        rows.join(",")
    }

    #[test]
    fn a_closed_spline_surface_becomes_periodic_in_its_closed_direction() {
        let mut data = String::new();
        let rows = ring_surface(&mut data);
        let _ = writeln!(
            data,
            "#5=B_SPLINE_SURFACE_WITH_KNOTS('',3,1,({rows}),.SURF_OF_LINEAR_EXTRUSION.,.T.,.F.,.F.,\
             (1,1,1,1,1,1,1,1,1,1,1),(2,2),(0.,1.,2.,3.,4.,5.,6.,7.,8.,9.,10.),(0.,1.),.UNSPECIFIED.);"
        );
        let file = geometry(&data);
        let (surface, facing) = reader(&file).surface(5).expect("reads");
        assert_eq!(facing, Facing::Outward);
        assert_eq!(surface.periods(), (Some(4.0), None));
        // As for the closed curve: at u = 3 STEP blends the points 0 to 2 with 1/6, 4/6, 1/6, here at the height v.
        let at =
            |v: f64| (Vec3::new(1.0, 0.0, v) + Vec3::new(0.0, 1.0, v) * 4.0 + Vec3::new(-1.0, 0.0, v)) * (1.0 / 6.0);
        for v in [0.0, 0.4, 1.0] {
            assert!(surface.eval(3.0, v).dist(at(v)) < 1e-12, "at v = {v}");
            assert!(surface.eval(7.0, v).dist(at(v)) < 1e-12, "a period later at v = {v}");
        }
        // A row that does not repeat its first is no periodic surface: the third row moved at z = 1.
        let broken = data.replace(
            "#15=CARTESIAN_POINT('',(-1.0,0.0,1.));",
            "#15=CARTESIAN_POINT('',(-1.0,0.5,1.));",
        );
        assert_ne!(broken, data);
        let file = geometry(&broken);
        assert!(matches!(reader(&file).surface(5), Err(StepError::Unsupported(5, _))));
    }

    #[test]
    fn a_rational_spline_surface_in_a_complex_instance_has_its_weights() {
        // The bilinear square from (0, 0) to (2, 2) with the weight 3 at (2, 0): at u = 1/2, v = 0 the point is
        // (1 · 0 + 3 · 2) / (1 + 3) = 1.5 along x.
        let data = "#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=CARTESIAN_POINT('',(0.,2.,0.));\n\
                    #3=CARTESIAN_POINT('',(2.,0.,0.));\n#4=CARTESIAN_POINT('',(2.,2.,0.));\n\
                    #5=( BOUNDED_SURFACE() B_SPLINE_SURFACE(1,1,((#1,#2),(#3,#4)),.UNSPECIFIED.,.F.,.F.,.F.) \
                    B_SPLINE_SURFACE_WITH_KNOTS((2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.) \
                    GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE(((1.,1.),(3.,1.))) \
                    REPRESENTATION_ITEM('') SURFACE() );\n";
        let file = geometry(data);
        let (surface, facing) = reader(&file).surface(5).expect("reads");
        assert_eq!(facing, Facing::Outward);
        assert!(surface.eval(0.5, 0.0).dist(Vec3::new(1.5, 0.0, 0.0)) < 1e-12);
        assert!(surface.eval(1.0, 1.0).dist(Vec3::new(2.0, 2.0, 0.0)) < 1e-12);
        // A weight per control point, and rows of equal length.
        let few = data.replace("((1.,1.),(3.,1.))", "((1.,1.),(3.))");
        assert_eq!(
            reader(&geometry(&few)).surface(5).err(),
            Some(StepError::Malformed(5, "a weight per control point"))
        );
        let ragged = data.replace("((#1,#2),(#3,#4))", "((#1,#2),(#3))");
        assert_eq!(
            reader(&geometry(&ragged)).surface(5).err(),
            Some(StepError::Malformed(5, "rows of control points of equal length"))
        );
    }

    /// The reader of an instance file with the given extra instances, for the geometry alone.
    fn geometry(data: &str) -> Part21 {
        Part21::parse(file(data).as_bytes()).expect("parses")
    }

    /// A bilinear triangle: the row at the end of u is one point up to rounding, the net otherwise regular.
    #[test]
    fn a_side_of_one_point_up_to_rounding_is_a_pole() {
        let net = |end: f64| {
            format!(
                "#10=CARTESIAN_POINT('',(0.,0.,0.));\n#11=CARTESIAN_POINT('',(1.,0.,0.));\n\
                 #12=CARTESIAN_POINT('',(0.,1.,0.));\n#13=CARTESIAN_POINT('',({end:?},1.,0.));\n\
                 #5=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#10,#11),(#12,#13)),.UNSPECIFIED.,.F.,.F.,.F.,\
                 (2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);\n"
            )
        };
        let file = geometry(&net(LINEAR_RESOLUTION / 10.0));
        let (Surface::Nurbs(surface), _) = reader(&file).surface(5).expect("reads") else {
            panic!("a NURBS surface");
        };
        assert_eq!(surface.poles(), [false, true, false, false]);
        // A side longer than the resolution is a side: the net stays what the file says, and its normal vanishes
        // nowhere.
        let file = geometry(&net(0.25));
        let (Surface::Nurbs(surface), _) = reader(&file).surface(5).expect("reads") else {
            panic!("a NURBS surface");
        };
        assert_eq!(surface.poles(), [false; 4]);
    }

    fn reader(file: &Part21) -> Reader<'_> {
        Reader {
            file,
            units: Units {
                length: 1.0,
                angle: 1.0,
            },
            spec: BoundarySpec::default(),
            vertices: BTreeMap::new(),
            edges: BTreeMap::new(),
        }
    }

    #[test]
    fn an_ellipse_with_its_longer_axis_second_is_turned() {
        let file = geometry(
            "#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=DIRECTION('',(0.,0.,1.));\n#3=DIRECTION('',(1.,0.,0.));\n\
             #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n#5=ELLIPSE('',#4,1.,3.);\n",
        );
        let Curve::Ellipse(e) = reader(&file).curve(5).expect("reads") else {
            panic!("an ellipse");
        };
        assert_eq!((e.major(), e.minor()), (3.0, 1.0));
        assert!(e.frame().x().dist(Vec3::Y) < 1e-15);
    }

    #[test]
    fn a_closed_unclamped_spline_becomes_periodic_and_passes_through_its_points() {
        // A uniform closed cubic: 4 distinct points around the origin, the first 3 repeated, knots 0..10 step 1.
        let distinct = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)];
        let mut data = String::new();
        let mut refs = Vec::new();
        for (i, &(x, y)) in distinct.iter().chain(&distinct[..3]).enumerate() {
            let _ = writeln!(data, "#{}=CARTESIAN_POINT('',({x:?},{y:?},0.));", 10 + i);
            refs.push(format!("#{}", 10 + i));
        }
        let _ = writeln!(
            data,
            "#5=B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.UNSPECIFIED.,.T.,.F.,(1,1,1,1,1,1,1,1,1,1,1),\
             (0.,1.,2.,3.,4.,5.,6.,7.,8.,9.,10.),.UNSPECIFIED.);",
            refs.join(",")
        );
        let file = geometry(&data);
        let Curve::Nurbs(n) = reader(&file).curve(5).expect("reads") else {
            panic!("a NURBS curve");
        };
        assert_eq!(n.knots().range(), (3.0, 7.0));
        assert_eq!(n.period(), Some(4.0));
        // On [3, 4] STEP blends the points 0 to 3 with the uniform cubic weights 1/6, 4/6, 1/6 at the knot 3.
        let expected =
            (Vec3::new(1.0, 0.0, 0.0) + Vec3::new(0.0, 1.0, 0.0) * 4.0 + Vec3::new(-1.0, 0.0, 0.0)) * (1.0 / 6.0);
        assert!(Curve::Nurbs(n).eval(3.0).dist(expected) < 1e-12);
    }

    #[test]
    fn a_closed_spline_that_does_not_repeat_is_unsupported() {
        let mut data = String::new();
        let mut refs = Vec::new();
        for i in 0..7 {
            let _ = writeln!(
                data,
                "#{}=CARTESIAN_POINT('',({:?},{:?},0.));",
                10 + i,
                i as f64,
                (i * i) as f64
            );
            refs.push(format!("#{}", 10 + i));
        }
        let _ = writeln!(
            data,
            "#5=B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.UNSPECIFIED.,.T.,.F.,(1,1,1,1,1,1,1,1,1,1,1),\
             (0.,1.,2.,3.,4.,5.,6.,7.,8.,9.,10.),.UNSPECIFIED.);",
            refs.join(",")
        );
        let file = geometry(&data);
        assert!(matches!(reader(&file).curve(5), Err(StepError::Unsupported(5, _))));
    }

    /// Two representations, the second placed in the first by `ITEM_DEFINED_TRANSFORMATION` from the origin to a
    /// placement at (dx, 0, 0), and a mapped item mapping the origin onto the same placement.
    fn placed(dx: f64) -> String {
        format!(
            "#800=CARTESIAN_POINT('',(0.,0.,0.));\n#801=CARTESIAN_POINT('',({dx:?},0.,0.));\n\
             #802=AXIS2_PLACEMENT_3D('',#800,$,$);\n#803=AXIS2_PLACEMENT_3D('',#801,$,$);\n\
             #804=ITEM_DEFINED_TRANSFORMATION('','',#802,#803);\n\
             #805=( REPRESENTATION_RELATIONSHIP('','',#806,#807) \
             REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#804) SHAPE_REPRESENTATION_RELATIONSHIP() );\n"
        )
    }

    #[test]
    fn a_placement_that_moves_nothing_reads_and_one_that_moves_a_representation_is_unsupported() {
        let solid = box_instances(Vec3::new(1.0, 1.0, 1.0), false);
        let (world, bodies) = read(&file(&(placed(0.0) + &solid))).expect("reads");
        assert!((volume(&world, bodies[0]) - 1.0).abs() < 1e-9);
        assert_eq!(
            read(&file(&(placed(10.0) + &solid))).err(),
            Some(StepError::Unsupported(
                805,
                "a placement that moves a representation".to_string()
            ))
        );
        let mapped = "#800=CARTESIAN_POINT('',(0.,0.,0.));\n#801=CARTESIAN_POINT('',(0.,0.,5.));\n\
                      #802=AXIS2_PLACEMENT_3D('',#800,$,$);\n#803=AXIS2_PLACEMENT_3D('',#801,$,$);\n\
                      #804=REPRESENTATION_MAP(#802,#806);\n#805=MAPPED_ITEM('',#804,#803);\n";
        assert_eq!(
            read(&file(&(mapped.to_string() + &solid))).err(),
            Some(StepError::Unsupported(
                805,
                "a placement that moves a representation".to_string()
            ))
        );
        let operator = mapped.replace("MAPPED_ITEM('',#804,#803)", "MAPPED_ITEM('',#804,#807)")
            + "#807=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#800,$,$);\n";
        assert_eq!(
            read(&file(&(operator + &solid))).err(),
            Some(StepError::Unsupported(
                807,
                "CARTESIAN_TRANSFORMATION_OPERATOR_3D".to_string()
            ))
        );
    }

    /// A B-spline curve of degree 1 through two points with the knot multiplicities and the extra attributes given.
    fn spline_file(multiplicities: &str) -> Part21 {
        geometry(&format!(
            "#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
             #5=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.UNSPECIFIED.,.F.,.F.,({multiplicities}),(0.,1.),\
             .UNSPECIFIED.);\n"
        ))
    }

    #[test]
    fn a_spline_with_valid_multiplicities_reads() {
        let file = spline_file("2,2");
        let Curve::Nurbs(n) = reader(&file).curve(5).expect("reads") else {
            panic!("a NURBS curve");
        };
        assert_eq!(n.knots().range(), (0.0, 1.0));
    }

    #[test]
    fn a_spline_with_too_few_attributes_or_bad_multiplicities_is_malformed() {
        let short =
            geometry("#1=CARTESIAN_POINT('',(0.,0.,0.));\n#5=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#1),.UNSPECIFIED.);\n");
        assert_eq!(
            reader(&short).curve(5).err(),
            Some(StepError::Malformed(5, "the attributes of a B-spline"))
        );
        let bad = "multiplicities from 1 to degree + 1, at most n + degree + 1 knots in all";
        for multiplicities in ["-1,2", "0,2", "3,2", "2,2000000000000"] {
            assert_eq!(
                reader(&spline_file(multiplicities)).curve(5).err(),
                Some(StepError::Malformed(5, bad)),
                "{multiplicities}"
            );
        }
        assert_eq!(
            reader(&spline_file("2.,2.")).curve(5).err(),
            Some(StepError::Malformed(5, "knots with multiplicities"))
        );
        assert_eq!(
            reader(&spline_file("2")).curve(5).err(),
            Some(StepError::Malformed(5, "a multiplicity per knot"))
        );
    }

    /// A point, a placement and a plane the cases of the errors build on.
    const BASE: &str = "#90=CARTESIAN_POINT('',(0.,0.,0.));\n#91=AXIS2_PLACEMENT_3D('',#90,$,$);\n#92=PLANE('',#91);\n";

    #[test]
    fn a_malformed_attribute_names_the_instance_and_what_was_expected() {
        type Read = for<'a, 'b> fn(&'a mut Reader<'b>) -> Option<StepError>;
        let spline = |points: &str, closed: &str| {
            format!(
                "#1=( B_SPLINE_CURVE(1,{points},.UNSPECIFIED.,{closed},.F.) \
                 B_SPLINE_CURVE_WITH_KNOTS((2,2),(0.,1.),.UNSPECIFIED.) );"
            )
        };
        let rational = "#1=( B_SPLINE_CURVE(1,(#90,#90),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS((2,2),(0.,1.),\
             .UNSPECIFIED.) RATIONAL_B_SPLINE_CURVE(WEIGHTS) );";
        let surface = |points: &str, weights: &str| {
            format!(
                "#1=( B_SPLINE_SURFACE(1,1,{points},.UNSPECIFIED.,.F.,.F.,.F.) \
                 B_SPLINE_SURFACE_WITH_KNOTS((2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.) {weights} );"
            )
        };
        let shell: Read = |r| r.shell(1, true).err();
        let face: Read = |r| r.face(1, true).err();
        let edge_loop: Read = |r| r.edge_loop(1).err();
        let edge: Read = |r| r.edge(1).err();
        let vertex: Read = |r| r.vertex(1).err();
        let point: Read = |r| r.point(1).err();
        let direction: Read = |r| r.direction(1).err();
        let frame: Read = |r| r.frame(1).err();
        let surface_of: Read = |r| r.surface(1).err();
        let curve: Read = |r| r.curve(1).err();
        let placements: Read = |r| r.refuse_placements().err();
        let relationship = "the transformation of a representation relationship";
        let map = "the map of a mapped item";
        let of_surface = "the parameters of a surface";
        let of_curve = "the parameters of a curve";
        let flags = "the closed flags of a B-spline surface";
        let rows = "rows of control points";
        let cases: Vec<(String, Read, u64, &str)> =
            vec![
            ("#1=ORIENTED_CLOSED_SHELL('',*,1.,.T.);".into(), shell, 1, "ORIENTED_CLOSED_SHELL"),
            ("#1=ORIENTED_CLOSED_SHELL('',*,#90,$);".into(), shell, 1, "ORIENTED_CLOSED_SHELL"),
            ("#1=CLOSED_SHELL('',#90);".into(), shell, 1, "CLOSED_SHELL"),
            ("#1=CLOSED_SHELL('',(1));".into(), shell, 1, "CLOSED_SHELL"),
            ("#1=ADVANCED_FACE('',#2,#92,.T.);".into(), face, 1, "ADVANCED_FACE"),
            ("#1=ADVANCED_FACE('',(#2),$,.T.);".into(), face, 1, "ADVANCED_FACE"),
            ("#1=ADVANCED_FACE('',(#2),#92,$);".into(), face, 1, "ADVANCED_FACE"),
            ("#1=ADVANCED_FACE('',(#2),#92,.T.);#2=EDGE_LOOP('',());".into(), face, 2, "FACE_BOUND"),
            ("#1=ADVANCED_FACE('',(#2),#92,.T.);#2=FACE_BOUND('',3,.T.);".into(), face, 2, "FACE_BOUND"),
            ("#1=ADVANCED_FACE('',(#2),#92,.T.);#2=FACE_BOUND('',#90,$);".into(), face, 2, "FACE_BOUND"),
            ("#1=EDGE_LOOP('',#90);".into(), edge_loop, 1, "EDGE_LOOP"),
            ("#1=EDGE_LOOP('',(#2));#2=ORIENTED_EDGE('',*,*,$,.T.);".into(), edge_loop, 2, "ORIENTED_EDGE"),
            ("#1=EDGE_LOOP('',(#2));#2=ORIENTED_EDGE('',*,*,#90,$);".into(), edge_loop, 2, "ORIENTED_EDGE"),
            ("#1=EDGE_CURVE('',$,$,$,.T.);".into(), edge, 1, "EDGE_CURVE"),
            ("#1=VERTEX_POINT('',$);".into(), vertex, 1, "VERTEX_POINT"),
            ("#1=CARTESIAN_POINT('',1.);".into(), point, 1, "CARTESIAN_POINT"),
            ("#1=CARTESIAN_POINT('',(0.,0.));".into(), point, 1, "CARTESIAN_POINT"),
            ("#1=DIRECTION('',(0.,0.,$));".into(), direction, 1, "DIRECTION"),
            ("#1=AXIS2_PLACEMENT_3D('',$,$,$);".into(), frame, 1, "AXIS2_PLACEMENT_3D"),
            ("#1=AXIS2_PLACEMENT_3D('',#90,1,$);".into(), frame, 1, "AXIS2_PLACEMENT_3D"),
            ("#1=PLANE('',$);".into(), surface_of, 1, "a placement"),
            ("#1=CYLINDRICAL_SURFACE('',#91,$);".into(), surface_of, 1, of_surface),
            ("#1=CYLINDRICAL_SURFACE('',#91,-1.);".into(), surface_of, 1, "a positive length"),
            ("#1=CONICAL_SURFACE('',#91,$,1.);".into(), surface_of, 1, of_surface),
            ("#1=CONICAL_SURFACE('',#91,1.,$);".into(), surface_of, 1, of_surface),
            ("#1=DEGENERATE_TOROIDAL_SURFACE('',#91,2.,1.,$);".into(), surface_of, 1, of_surface),
            ("#1=CIRCLE('',$,1.);".into(), curve, 1, "a placement"),
            ("#1=CIRCLE('',#91,$);".into(), curve, 1, of_curve),
            ("#1=LINE('',$,#2);".into(), curve, 1, "LINE"),
            ("#1=LINE('',#90,$);".into(), curve, 1, "LINE"),
            ("#1=LINE('',#90,#2);#2=VECTOR('',$,1.);".into(), curve, 2, "VECTOR"),
            (spline("#90", ".F."), curve, 1, "control points"),
            (spline("(1,#90)", ".F."), curve, 1, "control points"),
            (spline("(#90,#90)", "$"), curve, 1, "the closed flag of a B-spline curve"),
            (rational.replace("WEIGHTS", "1."), curve, 1, "weights"),
            (rational.replace("WEIGHTS", "(1.,$)"), curve, 1, "weights"),
            (surface("#90", ""), surface_of, 1, rows),
            (surface("(#90)", ""), surface_of, 1, rows),
            (surface("((1))", ""), surface_of, 1, "control points"),
            (surface("((#90))", "RATIONAL_B_SPLINE_SURFACE(1.)"), surface_of, 1, "rows of weights"),
            (surface("((#90))", "RATIONAL_B_SPLINE_SURFACE((1.))"), surface_of, 1, "rows of weights"),
            (surface("((#90))", "RATIONAL_B_SPLINE_SURFACE(($))"), surface_of, 1, "rows of weights"),
            (surface("((#90))", "RATIONAL_B_SPLINE_SURFACE((($)))"), surface_of, 1, "rows of weights"),
            (
                surface("((#90))", "").replace(".F.,.F.,.F.", "$,.F.,.F."),
                surface_of,
                1,
                flags,
            ),
            ("#1=REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION($);".into(), placements, 1, relationship),
            (
                "#1=REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#2);#2=ITEM_DEFINED_TRANSFORMATION('','',$,#91);"
                    .into(),
                placements,
                2,
                relationship,
            ),
            (
                "#1=REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#2);#2=ITEM_DEFINED_TRANSFORMATION('','',#91,$);"
                    .into(),
                placements,
                2,
                relationship,
            ),
            ("#1=MAPPED_ITEM('',$,#91);".into(), placements, 1, map),
            ("#1=MAPPED_ITEM('',#2,$);#2=REPRESENTATION_MAP(#91,#90);".into(), placements, 1, map),
            ("#1=MAPPED_ITEM('',#2,#91);#2=REPRESENTATION_MAP($,#90);".into(), placements, 2, map),
            ("#1=MAPPED_ITEM('',#90,#91);".into(), placements, 90, "REPRESENTATION_MAP"),
        ];
        for (data, read, number, expected) in cases {
            let parts = geometry(&format!("{BASE}{data}\n"));
            let error = read(&mut reader(&parts));
            assert_eq!(error, Some(StepError::Malformed(number, expected)), "{data}");
        }
        for (data, expected) in [
            ("#1=MANIFOLD_SOLID_BREP('',$);", "MANIFOLD_SOLID_BREP"),
            ("#1=BREP_WITH_VOIDS('',$,());", "BREP_WITH_VOIDS"),
        ] {
            assert_eq!(
                read(&file(&format!("{data}\n"))).err(),
                Some(StepError::Malformed(1, expected))
            );
        }
    }

    #[test]
    fn a_broken_unit_names_what_was_expected() {
        let context = |units: &str| format!("#1=( GLOBAL_UNIT_ASSIGNED_CONTEXT({units}) );\n");
        let units = |data: &str| Units::of(&geometry(data)).err();
        assert_eq!(units(&context("#2")), Some(StepError::Malformed(1, "a list of units")));
        assert_eq!(
            units(&context("(2)")),
            Some(StepError::Malformed(1, "a reference to a unit"))
        );
        assert_eq!(units(&context("(#9)")), Some(StepError::Missing(9)));
        let conversion = |measure: &str, data: &str| {
            context("(#2)") + &format!("#2=( CONVERSION_BASED_UNIT('',{measure}) LENGTH_UNIT() );\n{data}")
        };
        assert_eq!(
            units(&conversion("$", "")),
            Some(StepError::Units("the measure of a conversion-based unit"))
        );
        assert_eq!(
            units(&conversion("#3", "#3=MEASURE_WITH_UNIT($,#2);\n")),
            Some(StepError::Units("the value of a conversion-based unit"))
        );
        assert_eq!(
            units(&conversion("#3", "#3=MEASURE_WITH_UNIT(1.,$);\n")),
            Some(StepError::Units("the unit of a conversion-based unit"))
        );
    }
}
