//! The reading of STEP (ISO 10303, the boundary representation of AP203, AP214 and AP242): the solids of an
//! exchange structure as a boundary description, built into a world by the import of the operations.
//!
//! What is read:
//!
//! - **Solids:** every `MANIFOLD_SOLID_BREP` (one closed shell) and `BREP_WITH_VOIDS` (an outer shell and oriented
//!   cavities), in the order of their instance numbers, in the coordinates of the part.
//! - **Sheets:** every shell of a `SHELL_BASED_SURFACE_MODEL`, an `OPEN_SHELL` or a `CLOSED_SHELL` (also oriented), a
//!   sheet of its own, after the solids.
//! - **Placements:** a file that places a representation in another one by a transformation other than the
//!   identity (an assembly: `REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION`, `MAPPED_ITEM`) is refused
//!   ([`StepError::Unsupported`]); placements that move nothing, as exporters of single parts write them, are
//!   accepted.
//! - **Vertex loops:** a bound that is a single point (the apex of a cone, a pole, the one bound of a whole sphere or
//!   torus) bounds no area and becomes no vertex; only where it lies is checked.
//! - **Surfaces:** plane, cylinder, cone, sphere, torus, the degenerate torus and B-spline surfaces (also rational,
//!   simple or complex instances, a closed direction in the unclamped form periodic, another unclamped one clamped at
//!   the ends of its range), with the knot rules of the kernel; a surface with knots of too high a multiplicity that
//!   cannot go, in either direction, becomes one face per patch between them ([`crate::kinks`]). Surfaces of extrusion
//!   or revolution are refused ([`StepError::Unsupported`]); no file of the library (CADFS writes them
//!   as B-spline surfaces) has needed them.
//! - **Curves:** line, circle, ellipse and B-spline curves (also rational), with the knot rules of the kernel, and a
//!   surface curve (`SURFACE_CURVE`, `SEAM_CURVE`, `INTERSECTION_CURVE`, `BOUNDED_SURFACE_CURVE`) as its curve in
//!   space, whose curves on the surfaces the import fits itself. A B-spline curve with such knots becomes the fewest
//!   curves that follow it within the linear resolution, and an edge on it one edge per curve it runs through.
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

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::sync::Arc;

use pm_geometry::{
    Circle, Cone, Curve, Cylinder, Ellipse, Frame, HomogeneousNet, KnotVector, Line, NurbsCurve, NurbsError,
    NurbsSurface, Plane, Sphere, SplineCut, Surface, Torus, allowed_multiplicity, clamp_ends, inner_kinks, remove_knot,
    same_knot, same_weight,
};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact, same_parameter};
use pm_operations::prelude::*;
use pm_operations::{BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec, ImportCell, ImportError};
use pm_topology::{BodyId, Direction, Facing, World};

use crate::kinks::{KinkedCurve, KinkedFace, KinkedSurface, ShellPlace, SplineCurve, SplineNet, split_faces};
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
    /// The faces of a `CLOSED_SHELL` or an `OPEN_SHELL`.
    pub(super) const SHELL_FACES: usize = 1;
    /// The shells of a `SHELL_BASED_SURFACE_MODEL`.
    pub(super) const MODEL_SHELLS: usize = 1;
    /// The shell an `ORIENTED_CLOSED_SHELL` or an `ORIENTED_OPEN_SHELL` turns.
    pub(super) const ORIENTED_SHELL: usize = 2;
    /// The orientation of an `ORIENTED_CLOSED_SHELL` or an `ORIENTED_OPEN_SHELL`.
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
    /// The vertex of a `VERTEX_LOOP`.
    pub(super) const LOOP_VERTEX: usize = 1;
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
    /// `curve_3d` of a surface curve ([`super::SURFACE_CURVES`]): the curve in space.
    pub(super) const CURVE_3D: usize = 1;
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

/// The entities of a curve on surfaces (ISO 10303-42): `SURFACE_CURVE` and its subtypes. Each holds a curve in space,
/// `curve_3d`, and the same curve in the parameter planes of one or two surfaces.
const SURFACE_CURVES: [&str; 4] = [
    "SURFACE_CURVE",
    "SEAM_CURVE",
    "INTERSECTION_CURVE",
    "BOUNDED_SURFACE_CURVE",
];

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
    /// The file has neither a solid nor a sheet.
    NoBody,
    /// A B-spline curve breaks the rules of the kernel for knots and weights.
    Nurbs(u64, NurbsError),
    /// The import of the solids failed.
    Import(ImportError),
}

/// Reads the solids of a STEP file into `world`; returns their IDs in the order of the file. `name` names the
/// objects by their index in the boundary description, as for `OperationsWorld::import_bodies`: every body and
/// every face, edges and vertices optionally.
///
/// # Preconditions
/// As for `OperationsWorld::import_bodies`: `name` names every body and every face.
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
        kinked: Vec::new(),
        shell_at: ShellPlace::Solid { solid: 0, shell: 0 },
    };
    reader.refuse_placements()?;
    for (number, instance) in file.instances() {
        match instance.simple_name() {
            Some("MANIFOLD_SOLID_BREP") => {
                let outer = Attributes::of(&file, number, "MANIFOLD_SOLID_BREP")?.reference(position::OUTER_SHELL)?;
                reader.shell_at = ShellPlace::Solid {
                    solid: reader.spec.solids.len(),
                    shell: 0,
                };
                let solid = BoundarySolid {
                    shells: vec![reader.shell(outer, true)?],
                };
                reader.spec.solids.push(solid);
            }
            Some("BREP_WITH_VOIDS") => {
                let brep = Attributes::of(&file, number, "BREP_WITH_VOIDS")?;
                let solid = reader.spec.solids.len();
                reader.shell_at = ShellPlace::Solid { solid, shell: 0 };
                let mut shells = vec![reader.shell(brep.reference(position::OUTER_SHELL)?, true)?];
                for void in brep.references(position::VOIDS)? {
                    reader.shell_at = ShellPlace::Solid {
                        solid,
                        shell: shells.len(),
                    };
                    shells.push(reader.shell(void, true)?);
                }
                reader.spec.solids.push(BoundarySolid { shells });
            }
            Some("SHELL_BASED_SURFACE_MODEL") => {
                let model = Attributes::of(&file, number, "SHELL_BASED_SURFACE_MODEL")?;
                for shell in model.references(position::MODEL_SHELLS)? {
                    reader.shell_at = ShellPlace::Sheet(reader.spec.sheets.len());
                    let faces = reader.shell(shell, true)?;
                    reader.spec.sheets.push(faces);
                }
            }
            _ => {}
        }
    }
    if reader.spec.solids.is_empty() && reader.spec.sheets.is_empty() {
        return Err(StepError::NoBody);
    }
    let kinked = std::mem::take(&mut reader.kinked);
    split_faces(&mut reader.spec, kinked)?;
    world.import_bodies(&reader.spec, name).map_err(StepError::Import)
}

/// The net of a B-spline surface as [`Reader::spline_net`] reads it.
struct ReadNet {
    u_degree: usize,
    v_degree: usize,
    u_closed: bool,
    v_closed: bool,
    u_knots: Vec<f64>,
    v_knots: Vec<f64>,
    rows: Vec<Vec<Vec3>>,
    weights: Vec<Vec<f64>>,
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
    /// The indices in the description per number of an `EDGE_CURVE`, in the order of its curve (more than one on a
    /// curve with kinks), and whether it runs along its curve.
    edges: BTreeMap<u64, (Vec<usize>, bool)>,
    /// The faces on surfaces with kinks, kept apart until all edges are known.
    kinked: Vec<KinkedFace>,
    /// The shell being read.
    shell_at: ShellPlace,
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

    /// The faces of a `CLOSED_SHELL`, an `OPEN_SHELL` (of a surface model), or an `ORIENTED_CLOSED_SHELL` or
    /// `ORIENTED_OPEN_SHELL`, turned if `along` is false or the oriented shell runs against its shell.
    fn shell(&mut self, number: u64, along: bool) -> Result<Vec<BoundaryFace>, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        for kind in ["ORIENTED_CLOSED_SHELL", "ORIENTED_OPEN_SHELL"] {
            if let Some(oriented) = instance.part(kind) {
                let oriented = Attributes::new(oriented, number, kind);
                let inner = oriented.reference(position::ORIENTED_SHELL)?;
                return self.shell(inner, along == oriented.flag(position::SHELL_ORIENTATION)?);
            }
        }
        let kind = if instance.part("OPEN_SHELL").is_some() {
            "OPEN_SHELL"
        } else {
            "CLOSED_SHELL"
        };
        let faces = Attributes::of(self.file, number, kind)?.references(position::SHELL_FACES)?;
        let mut read = Vec::with_capacity(faces.len());
        for f in faces {
            read.extend(self.face(f, along)?);
        }
        Ok(read)
    }

    /// An `ADVANCED_FACE`, turned if `along` is false. None for a face on a surface with kinks, which is set aside to
    /// be divided when all edges are known ([`KinkedFace`]).
    fn face(&mut self, number: u64, along: bool) -> Result<Option<BoundaryFace>, StepError> {
        let attributes = Attributes::of(self.file, number, "ADVANCED_FACE")?;
        let bounds = attributes.references(position::FACE_BOUNDS)?;
        let surface_number = attributes.reference(position::FACE_SURFACE)?;
        let kinked = self.kinked_surface(surface_number)?;
        let (surface, surface_facing) = match &kinked {
            Some(_) => (None, Facing::Outward),
            None => {
                let (surface, facing) = self.surface(surface_number)?;
                (Some(surface), facing)
            }
        };
        let same_sense = attributes.flag(position::FACE_SAME_SENSE)?;
        let mut loops = Vec::with_capacity(bounds.len());
        let mut points = Vec::new();
        for bound in bounds {
            let bound_instance = self.file.get(bound).ok_or(StepError::Missing(bound))?;
            let (name, bound_parameters) = bound_instance.first_part();
            if name != "FACE_BOUND" && name != "FACE_OUTER_BOUND" {
                return Err(StepError::Malformed(bound, "FACE_BOUND"));
            }
            let bound_attributes = Attributes::new(bound_parameters, bound, "FACE_BOUND");
            let lp = bound_attributes.reference(position::BOUND_LOOP)?;
            let orientation = bound_attributes.flag(position::BOUND_ORIENTATION)?;
            if let Some(point) = self.vertex_loop(lp)? {
                points.push(point);
                continue;
            }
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
        let Some(surface) = surface else {
            self.kinked.push(KinkedFace {
                number,
                shell: self.shell_at,
                surface: kinked.expect("a face without a surface of its own has one with kinks"),
                facing,
                loops,
                points,
            });
            return Ok(None);
        };
        Ok(Some(BoundaryFace {
            surface,
            facing,
            loops,
            points,
        }))
    }

    /// The point of a `VERTEX_LOOP`, in millimetres; empty for any other loop. Exporters write one for the apex of a
    /// cone, for the poles of a whole sphere or spindle torus, for the one bound of a whole torus or sphere, and for a
    /// point on a plane where a tip touches it. It makes no vertex of the description (see [`BoundaryFace::points`]).
    fn vertex_loop(&self, number: u64) -> Result<Option<Vec3>, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        let Some(vertex_loop) = instance.part("VERTEX_LOOP") else {
            return Ok(None);
        };
        let vertex = Attributes::new(vertex_loop, number, "VERTEX_LOOP").reference(position::LOOP_VERTEX)?;
        let point = Attributes::of(self.file, vertex, "VERTEX_POINT")?.reference(position::VERTEX_GEOMETRY)?;
        self.point(point).map(Some)
    }

    /// The lanes of an `EDGE_LOOP`: per oriented edge the edge and the direction against the curve of the edge.
    fn edge_loop(&mut self, number: u64) -> Result<Vec<(usize, Direction)>, StepError> {
        let oriented = Attributes::of(self.file, number, "EDGE_LOOP")?.references(position::LOOP_EDGES)?;
        let mut lanes = Vec::with_capacity(oriented.len());
        for o in oriented {
            let attributes = Attributes::of(self.file, o, "ORIENTED_EDGE")?;
            let edge = attributes.reference(position::ORIENTED_EDGE_ELEMENT)?;
            let orientation = attributes.flag(position::ORIENTED_EDGE_ORIENTATION)?;
            let (indices, along_curve) = self.edge(edge)?;
            if orientation == along_curve {
                lanes.extend(indices.into_iter().map(|index| (index, Direction::Along)));
            } else {
                lanes.extend(indices.into_iter().rev().map(|index| (index, Direction::Against)));
            }
        }
        Ok(lanes)
    }

    /// The indices of an `EDGE_CURVE` in the description, in the order of its curve, and whether the edge curve runs
    /// along its curve (`same_sense`); added at the first use. The description's edge runs along the curve, so its
    /// start is the second vertex of an edge curve against its curve. An edge on a curve with kinks that stay becomes one
    /// edge per piece it runs through ([`KinkedCurve::edges`]).
    fn edge(&mut self, number: u64) -> Result<(Vec<usize>, bool), StepError> {
        if let Some(known) = self.edges.get(&number) {
            return Ok(known.clone());
        }
        let attributes = Attributes::of(self.file, number, "EDGE_CURVE")?;
        let (first, second) = (
            self.vertex(attributes.reference(position::EDGE_START)?)?,
            self.vertex(attributes.reference(position::EDGE_END)?)?,
        );
        let curve = self.curve(attributes.reference(position::EDGE_GEOMETRY)?)?;
        let same_sense = attributes.flag(position::EDGE_SAME_SENSE)?;
        let (start, end) = if same_sense { (first, second) } else { (second, first) };
        let indices = match curve {
            SplineCurve::Whole(curve) => {
                self.spec.edges.push(BoundaryEdge { curve, start, end });
                vec![self.spec.edges.len() - 1]
            }
            SplineCurve::Kinked(curve) => curve.edges(&mut self.spec, (start, end), number)?,
        };
        self.edges.insert(number, (indices.clone(), same_sense));
        Ok((indices, same_sense))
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
    /// facing, while their loops keep their direction in space.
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

    /// A curve: one curve of the kernel, or the pieces of a B-spline curve with kinks. A surface curve
    /// ([`SURFACE_CURVES`]) is its curve in space, `curve_3d`; the curves in the parameter planes of its surfaces are not
    /// read, as the import fits the lanes of every edge on its faces itself and measures how far they lie from the
    /// curve.
    ///
    /// # Errors
    /// [`StepError::Malformed`] for a surface curve whose `curve_3d` is a surface curve or a `PCURVE`, which the
    /// standard does not allow; [`StepError::Unsupported`] for a kind of curve the reader does not read.
    fn curve(&self, number: u64) -> Result<SplineCurve, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if instance.part("B_SPLINE_CURVE_WITH_KNOTS").is_some() {
            return self.spline(number, instance);
        }
        let (name, attributes) = Attributes::simple_entity(number, instance, "the parameters of a curve")?;
        if SURFACE_CURVES.contains(&name) {
            let in_space = attributes.named("a surface curve").reference(position::CURVE_3D)?;
            let on_surface = |entity: &str| SURFACE_CURVES.contains(&entity) || entity == "PCURVE";
            let of_curve = self.file.get(in_space).ok_or(StepError::Missing(in_space))?;
            if of_curve.parts().iter().any(|(entity, _)| on_surface(entity)) {
                return Err(StepError::Malformed(
                    number,
                    "a curve in space, no surface curve or pcurve",
                ));
            }
            return self.curve(in_space);
        }
        let frame = || self.placement_frame(attributes);
        let size = |index: usize| self.length(attributes, index);
        Ok(SplineCurve::Whole(match name {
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
        }))
    }

    /// A B-spline curve with knots, rational if the instance has the rational part: the knots as [`spline_knots`] reads
    /// them after [`repaired_knots`] (a closed curve in the unclamped form of STEP periodic, its repeated control points
    /// dropped, another unclamped one clamped at the ends of its range), the control points in millimetres; a curve with
    /// a kink inside its range in as few curves as follow it within [`KNOT_REMOVAL_TOLERANCE`] ([`KinkedCurve::of`]). A simple instance lists the attributes of `B_SPLINE_CURVE`
    /// after its name and those of `B_SPLINE_CURVE_WITH_KNOTS` after them; a complex one has a part for each.
    ///
    /// # Errors
    /// [`StepError::Malformed`] for missing attributes and as [`spline_knots`]; [`StepError::Nurbs`] as
    /// [`spline_knots`], and for weights or pieces that break the rules of the kernel.
    fn spline(&self, number: u64, instance: &Instance) -> Result<SplineCurve, StepError> {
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
        let knots = expanded_knots(
            number,
            degree,
            points.len(),
            knots.get(position::KNOT_MULTIPLICITIES),
            knots.get(position::KNOT_VALUES),
        )?;
        let mut net = vec![points];
        let mut net_weights = if weights.is_empty() { Vec::new() } else { vec![weights] };
        let knots = repaired_knots(degree, closed, knots, &mut net, &mut net_weights);
        if !inner_kinks(degree, &knots, net[0].len()).is_empty() {
            let rational = !net_weights.is_empty();
            let cut =
                SplineCut::new(degree, closed, &knots, homogeneous(&net, &net_weights)).expect("a curve with kinks");
            return KinkedCurve::of(number, &cut, rational, KNOT_REMOVAL_TOLERANCE);
        }
        let knots = spline_knots(number, degree, closed, knots, &mut net, &mut net_weights)?;
        let (points, weights) = (
            net.pop().expect("a curve is one line"),
            net_weights.pop().unwrap_or_default(),
        );
        let curve = NurbsCurve::new(Arc::new(knots), points, weights).map_err(|e| StepError::Nurbs(number, e))?;
        Ok(SplineCurve::Whole(Curve::Nurbs(Arc::new(curve))))
    }

    /// A B-spline surface with knots, rational if the instance has the rational part, read per direction as
    /// [`Reader::spline`] reads a curve: a closed direction in the unclamped form of STEP periodic, its repeated rows
    /// (in u) or columns (in v) dropped. The control points in millimetres, row by row with u the outer list, as STEP
    /// and the kernel both order them.
    ///
    /// # Errors
    /// [`StepError::Malformed`] for missing attributes, rows of different lengths, weights that do not match the
    /// control points, and as [`spline_knots`]; [`StepError::Nurbs`] as [`spline_knots`], and for weights or a surface
    /// that break the rules of the kernel.
    fn spline_surface(&self, number: u64, instance: &Instance) -> Result<Surface, StepError> {
        let ReadNet {
            u_degree,
            v_degree,
            u_closed,
            v_closed,
            u_knots,
            v_knots,
            rows,
            weights,
        } = self.spline_net(number, instance)?;
        // Along u the lines are the columns of the net.
        let (mut columns, mut column_weights) = (transposed(&rows), transposed(&weights));
        let u_knots = spline_knots(number, u_degree, u_closed, u_knots, &mut columns, &mut column_weights)?;
        let (mut rows, mut weights) = (transposed(&columns), transposed(&column_weights));
        let v_knots = spline_knots(number, v_degree, v_closed, v_knots, &mut rows, &mut weights)?;
        let points = rows.into_iter().flatten().collect();
        let weights = weights.into_iter().flatten().collect();
        let surface = NurbsSurface::new(Arc::new(u_knots), Arc::new(v_knots), points, weights)
            .map_err(|e| StepError::Nurbs(number, e))?;
        Ok(Surface::Nurbs(Arc::new(surface)))
    }

    /// The surface `number` divided at its kinks, if it is a B-spline surface that the kernel can hold only so.
    ///
    /// # Errors
    /// As [`SplineNet::split`], and those of reading the net.
    fn kinked_surface(&self, number: u64) -> Result<Option<KinkedSurface>, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if instance.part("B_SPLINE_SURFACE_WITH_KNOTS").is_none() {
            return Ok(None);
        }
        let net = self.spline_net(number, instance)?;
        let spline = SplineNet {
            u_degree: net.u_degree,
            v_degree: net.v_degree,
            u_knots: &net.u_knots,
            v_knots: &net.v_knots,
            u_closed: net.u_closed,
            v_closed: net.v_closed,
            rows: &net.rows,
            weights: &net.weights,
        };
        spline.split(number)
    }

    /// The net of a B-spline surface with the knots of too high a multiplicity gone that can go.
    ///
    /// # Errors
    /// [`StepError::Malformed`] for rows or weights that do not fit.
    fn spline_net(&self, number: u64, instance: &Instance) -> Result<ReadNet, StepError> {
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
        let flag =
            |closed: usize| Attributes::new(surface, number, "the closed flags of a B-spline surface").flag(closed);
        let (u_degree, v_degree) = (
            spline_degree(surface, position::SPLINE_U_DEGREE, number)?,
            spline_degree(surface, position::SPLINE_V_DEGREE, number)?,
        );
        let (u_closed, v_closed) = (flag(position::SPLINE_U_CLOSED)?, flag(position::SPLINE_V_CLOSED)?);
        let u_knots = expanded_knots(
            number,
            u_degree,
            rows.len(),
            knots.get(position::U_KNOT_MULTIPLICITIES),
            knots.get(position::U_KNOT_VALUES),
        )?;
        let v_knots = expanded_knots(
            number,
            v_degree,
            columns,
            knots.get(position::V_KNOT_MULTIPLICITIES),
            knots.get(position::V_KNOT_VALUES),
        )?;
        // Along u the lines are the columns of the net.
        let (mut columns_net, mut column_weights) = (transposed(&rows), transposed(&weights));
        let u_knots = repaired_knots(u_degree, u_closed, u_knots, &mut columns_net, &mut column_weights);
        let (mut rows, mut weights) = (transposed(&columns_net), transposed(&column_weights));
        let v_knots = repaired_knots(v_degree, v_closed, v_knots, &mut rows, &mut weights);
        Ok(ReadNet {
            u_degree,
            v_degree,
            u_closed,
            v_closed,
            u_knots,
            v_knots,
            rows,
            weights,
        })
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

/// The distance within which removing a knot of too high a multiplicity must leave a spline of a file where it is, in
/// mm, and within which one C2 curve must follow a curve of a file over the knots that cannot go one by one: the linear
/// resolution, so that neither step changes the shape in any way the kernel could tell.
const KNOT_REMOVAL_TOLERANCE: f64 = LINEAR_RESOLUTION;

/// The knots of one direction of a B-spline with `count` control points (or rows of them), expanded by their
/// multiplicities.
///
/// # Errors
/// [`StepError::Malformed`] for missing lists, a multiplicity without its knot, multiplicities that are not positive
/// integers of at most degree + 1 or whose sum exceeds the number of knots of the control points (n + degree + 1), so
/// that no file makes the reader allocate more than its own size, and for a value given more than once whose
/// multiplicities add up to more than degree + 1.
fn expanded_knots(
    number: u64,
    degree: usize,
    count: usize,
    multiplicities: Option<&Parameter>,
    values: Option<&Parameter>,
) -> Result<Vec<f64>, StepError> {
    let (Some(Parameter::List(multiplicities)), Some(Parameter::List(values))) = (multiplicities, values) else {
        return Err(StepError::Malformed(number, "knots with multiplicities"));
    };
    if multiplicities.len() != values.len() {
        return Err(StepError::Malformed(number, "a multiplicity per knot"));
    }
    let most = count + degree + 1;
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
        if multiplicity_ending_at(&knots, knots.len() - 1) > degree + 1 {
            return Err(StepError::Malformed(
                number,
                "multiplicities from 1 to degree + 1, at most n + degree + 1 knots in all",
            ));
        }
    }
    Ok(knots)
}

/// The rows of `net` as columns; empty for an empty net.
pub(crate) fn transposed<T: Copy>(net: &[Vec<T>]) -> Vec<Vec<T>> {
    let columns = net.first().map_or(0, Vec::len);
    (0..columns).map(|j| net.iter().map(|row| row[j]).collect()).collect()
}

/// Prepares a spline for the rules of the kernel where a file carries a knot of too high a multiplicity although the
/// spline is smooth there: the knots go, as far as each line of `points` with its `weights` stays within
/// [`KNOT_REMOVAL_TOLERANCE`] (see [`remove_knot`]). The data stay untouched where no knot is too high. A knot that
/// cannot go stays, and [`KnotVector::new`] refuses it.
///
/// # Preconditions
/// `points` are lines of n points, `weights` empty or lines of n weights, `knots` has n + degree + 1 values or fewer
/// (then this does nothing and the caller reports it).
///
/// # Cost
/// O(lines · (n + degree)) per knot removed; nothing without a knot too high.
fn repaired_knots(
    degree: usize,
    closed: bool,
    knots: Vec<f64>,
    points: &mut Vec<Vec<Vec3>>,
    weights: &mut Vec<Vec<f64>>,
) -> Vec<f64> {
    let n = points.first().map_or(0, Vec::len);
    let allowed = allowed_multiplicity(degree);
    if allowed == 0 || n <= degree || knots.len() != n + degree + 1 {
        return knots;
    }
    let inner = (degree + 1..n).any(|i| multiplicity_ending_at(&knots, i) > allowed);
    let seam = closed && seam_multiplicity(&knots, degree) > 1;
    if !inner && !seam {
        return knots;
    }
    let mut lines = homogeneous(points, weights);
    let mut knots = knots;
    if seam && let Some(form) = seam_as_unclamped(degree, &knots, &lines) {
        (knots, lines) = form;
    }
    let mut last = degree + 1;
    while last < knots.len().saturating_sub(degree + 1) {
        let m = multiplicity_ending_at(&knots, last);
        if m > allowed
            && !(last + 1 < knots.len() && same_knot(knots[last], knots[last + 1]))
            && remove_knot(degree, &mut knots, &mut lines, last, m, KNOT_REMOVAL_TOLERANCE)
        {
            last = (last - 1).max(degree + 1);
            continue;
        }
        last += 1;
    }
    set_cartesian(&lines, points, weights);
    knots
}

/// The lines `points` with their `weights` (empty for a spline that is not rational) as homogeneous control points.
pub(crate) fn homogeneous(points: &[Vec<Vec3>], weights: &[Vec<f64>]) -> HomogeneousNet {
    let rational = !weights.is_empty();
    points
        .iter()
        .enumerate()
        .map(|(l, line)| {
            line.iter()
                .enumerate()
                .map(|(i, &p)| {
                    let w = if rational { weights[l][i] } else { 1.0 };
                    (p * w, w)
                })
                .collect()
        })
        .collect()
}

/// Sets `points` and, where they are not empty (a rational spline), `weights` to the homogeneous `lines`.
fn set_cartesian(lines: &[Vec<(Vec3, f64)>], points: &mut Vec<Vec<Vec3>>, weights: &mut Vec<Vec<f64>>) {
    let rational = !weights.is_empty();
    *points = lines
        .iter()
        .map(|line| {
            line.iter()
                .map(|&(p, w)| if rational { p * (1.0 / w) } else { p })
                .collect()
        })
        .collect();
    if rational {
        *weights = lines
            .iter()
            .map(|line| line.iter().map(|&(_, w)| w).collect())
            .collect();
    }
}

/// How many knots up to index `last` equal the one there.
fn multiplicity_ending_at(knots: &[f64], last: usize) -> usize {
    knots[..=last]
        .iter()
        .rev()
        .take_while(|&&k| same_knot(k, knots[last]))
        .count()
}

/// The multiplicity of the knot k_p at the start of the range of a spline of degree p that is not clamped there; one for
/// a clamped end, whose degree + 1 equal knots are the rule and no seam, and for a knot that goes on past k_p.
fn seam_multiplicity(knots: &[f64], degree: usize) -> usize {
    let m = multiplicity_ending_at(knots, degree);
    if m > degree || same_knot(knots[degree], knots[degree + 1]) {
        1
    } else {
        m
    }
}

/// A closed spline of degree p with a knot of multiplicity m at its seam (k_{p−m+1} = … = k_p) as the same spline in the
/// unclamped form the reader knows, with the seam knot down to a simple one: n′ control points, the last p repeating
/// the first, and n′ + p + 1 knots, one period from k_p to k_{n′} continued on both sides. Empty if the data do not repeat
/// by the period, the period is too short for the seam, or the spline is not smooth at it within
/// [`KNOT_REMOVAL_TOLERANCE`].
///
/// With f = p − m + 1 the data are periodic with D = n − f control points, since the m knots at the seam belong to one
/// place: the point i + D repeats the point i, and the knot i + D is the knot i plus the period. To remove the knot, the
/// data are unrolled around the seam, between the neighbouring copies of it, where the seam is an inner knot.
///
/// # Cost
/// O(lines · n · m).
fn seam_as_unclamped(degree: usize, knots: &[f64], lines: &[Vec<(Vec3, f64)>]) -> Option<(Vec<f64>, HomogeneousNet)> {
    let n = lines.first()?.len();
    let m = seam_multiplicity(knots, degree);
    let f = degree + 1 - m;
    let distinct = n - f;
    if distinct < m + degree + 1 {
        return None;
    }
    let period = knots[n] - knots[degree];
    if !repeats_by_period(knots, lines, f, distinct) {
        return None;
    }
    // The knot and the point with an index i of the unrolled data, counted from the first knot of the seam.
    let knot_at = |i: isize| {
        let turns = i.div_euclid(distinct as isize);
        knots[f + i.rem_euclid(distinct as isize) as usize] + period * turns as f64
    };
    let start = m as isize - distinct as isize;
    let count = 2 * distinct - m;
    let mut unrolled: Vec<f64> = (0..count).map(|j| knot_at(start + j as isize)).collect();
    let mut net: Vec<Vec<(Vec3, f64)>> = lines
        .iter()
        .map(|line| {
            (0..count - degree - 1)
                .map(|j| {
                    let i = f as isize + start + j as isize;
                    line[i.rem_euclid(distinct as isize) as usize]
                })
                .collect()
        })
        .collect();
    let mut last = distinct - 1;
    for multiplicity in (2..=m).rev() {
        if !remove_knot(
            degree,
            &mut unrolled,
            &mut net,
            last,
            multiplicity,
            KNOT_REMOVAL_TOLERANCE,
        ) {
            return None;
        }
        last -= 1;
    }
    let reduced = distinct - m + 1;
    let round = |line: &Vec<(Vec3, f64)>, i: usize| {
        let at = last + i;
        if at < line.len() { line[at] } else { line[at - reduced] }
    };
    let form: Vec<Vec<(Vec3, f64)>> = net
        .iter()
        .map(|line| {
            (reduced - degree..reduced)
                .chain(0..reduced)
                .map(|i| round(line, i))
                .collect()
        })
        .collect();
    let period_knot = |j: usize| {
        if last + j < unrolled.len() {
            unrolled[last + j]
        } else {
            unrolled[last] + period
        }
    };
    let mut new_knots: Vec<f64> = (1..=degree).rev().map(|j| period_knot(reduced - j) - period).collect();
    new_knots.extend((0..=reduced).map(period_knot));
    new_knots.extend((1..=degree).map(|j| period_knot(j) + period));
    Some((new_knots, form))
}

/// True if a direction of a spline with `knots` is clamped: its first and its last degree + 1 knots are equal.
fn is_clamped(knots: &[f64], degree: usize) -> bool {
    knots.len() > 2 * degree
        && knots[..=degree].iter().all(|&k| same_knot(k, knots[0]))
        && knots[knots.len() - degree - 1..]
            .iter()
            .all(|&k| same_knot(k, knots[knots.len() - 1]))
}

/// True if the homogeneous lines of a spline along a direction with `knots` repeat by a period of `distinct` items:
/// the first `repeated` items of every line agree with the items `distinct` later (points within the linear resolution,
/// weights as [`same_weight`]), and each knot `distinct` places later is the knot plus one period, k_n − k_p for lines of
/// n items. For the unclamped closed form of a file, `repeated` is p + 1 − m for the degree p and the multiplicity m of
/// the knot at the seam, and `distinct` is n − `repeated`.
///
/// # Preconditions
/// The lines have n > `distinct` ≥ `repeated` items, `knots` has n + degree + 1 values.
///
/// # Cost
/// O(lines · `repeated` + knots).
fn repeats_by_period(knots: &[f64], lines: &[Vec<(Vec3, f64)>], repeated: usize, distinct: usize) -> bool {
    let n = lines.first().map_or(0, Vec::len);
    let degree = knots.len() - n - 1;
    let period = knots[n] - knots[degree];
    let continues = (0..knots.len() - distinct).all(|i| same_parameter(knots[i + distinct] - knots[i], period));
    continues
        && lines.iter().all(|line| {
            (0..repeated).all(|i| {
                line[i].0.coincides(line[i + distinct].0, LINEAR_RESOLUTION)
                    && same_weight(line[i].1, line[i + distinct].1)
            })
        })
}

/// The knots of one direction of a B-spline in the form of the kernel, with its `points` and `weights` (lines along the
/// direction, as [`repaired_knots`] leaves them) brought into that form. A clamped direction (both end knots of
/// multiplicity degree + 1) stays as it is. A direction that STEP calls closed and that is not clamped is in the
/// unclamped form of STEP if its data repeat by the period ([`repeats_by_period`] of the first p items): n control
/// points and n + p + 1 knots, the last p points repeating the first p. It becomes periodic: one period of the knots,
/// k_p to k_n, and the n − p distinct points from index p on. On the first interval of the period the kernel reads the
/// points −p to 0 (modulo their number), STEP the points 0 to p, so the kernel's point i is the STEP point i + p. Any
/// other direction that is not clamped is the spline over its own range, k_p to k_n, and is clamped there
/// ([`clamp_ends`]): the closed flag of STEP states the closure for information only (ISO 10303-42), and a direction
/// whose data do not repeat is the same spline open, its ends meeting where the flag says so.
///
/// # Errors
/// [`StepError::Malformed`] for a direction that is not clamped without n + p + 1 knots for n > p items or with an
/// empty range; [`StepError::Nurbs`] for knots that break the rules of the kernel.
///
/// # Cost
/// Nothing beyond the knot vector for a clamped direction; otherwise O(lines · n · p) for the conversion and the
/// clamping, with an allocation per line.
pub(crate) fn spline_knots(
    number: u64,
    degree: usize,
    closed: bool,
    knots: Vec<f64>,
    points: &mut Vec<Vec<Vec3>>,
    weights: &mut Vec<Vec<f64>>,
) -> Result<KnotVector, StepError> {
    let nurbs = |knots: Vec<f64>, periodic: bool| {
        KnotVector::new(degree, knots, periodic).map_err(|e| StepError::Nurbs(number, e))
    };
    if is_clamped(&knots, degree) {
        return nurbs(knots, false);
    }
    let n = points.first().map_or(0, Vec::len);
    if n <= degree || knots.len() != n + degree + 1 {
        return Err(StepError::Malformed(number, "n + p + 1 knots for n control points"));
    }
    let mut lines = homogeneous(points, weights);
    let periodic = closed && repeats_by_period(&knots, &lines, degree, n - degree);
    let knots = if periodic {
        for line in &mut lines {
            line.drain(..degree);
        }
        knots[degree..=n].to_vec()
    } else {
        let (start, end) = (knots[degree], knots[n]);
        if compare_exact(
            start,
            end,
            "knots of one vector: the range of a spline as its knots give it",
        ) != Ordering::Less
        {
            return Err(StepError::Malformed(number, "a range of the knots of a B-spline"));
        }
        let mut knots = knots;
        clamp_ends(degree, &mut knots, &mut lines, start, end);
        knots
    };
    set_cartesian(&lines, points, weights);
    nurbs(knots, periodic)
}

#[cfg(test)]
mod tests {
    use std::fmt::Write;

    use pm_analysis::prelude::*;
    use pm_geometry::{CurveEval, NurbsSurface, ParameterAxis, Singularity, SingularityKind, SurfaceEval};
    use pm_naming::{Evidence, Key, Link, LinkKind, NO_RANK, Token};
    use pm_numerics::Transform;

    use pm_geometric_algorithms::prelude::*;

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

    /// A file of one face on the surface `surface` (a line of its instance numbered #6 on the placement #5), whose bounds
    /// are single points, one vertex loop per point in `points`; plus `extra` instances that continue at #100 and whose
    /// `faces` join the shell.
    fn vertex_loops(surface: &str, points: &[[f64; 3]], extra: &str, faces: &str) -> String {
        let mut data = format!(
            "#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
             #3=DIRECTION('',(0.,0.,1.));\n\
             #4=DIRECTION('',(1.,0.,0.));\n\
             #5=AXIS2_PLACEMENT_3D('',#1,#3,#4);\n\
             #6={surface};\n"
        );
        let mut bounds = Vec::new();
        for (i, p) in points.iter().enumerate() {
            let n = 10 + 4 * i;
            let _ = write!(
                data,
                "#{n}=CARTESIAN_POINT('',({:?},{:?},{:?}));\n\
                 #{}=VERTEX_POINT('',#{n});\n\
                 #{}=VERTEX_LOOP('',#{});\n\
                 #{}=FACE_BOUND('',#{},.T.);\n",
                p[0],
                p[1],
                p[2],
                n + 1,
                n + 2,
                n + 1,
                n + 3,
                n + 2,
            );
            bounds.push(format!("#{}", n + 3));
        }
        file(
            &(context(true)
                + &data
                + extra
                + &format!(
                    "#90=ADVANCED_FACE('',({}),#6,.T.);\n#91=CLOSED_SHELL('',(#90{faces}));\n\
                 #92=MANIFOLD_SOLID_BREP('',#91);\n",
                    bounds.join(",")
                )),
        )
    }

    /// The solid of a file that must read: one valid solid with no edge beyond those of the file, with its volume.
    fn read_valid(text: &str, edges: usize, expected: f64) {
        let (world, bodies) = read(text).expect("the file reads");
        assert_eq!(bodies.len(), 1);
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(world.body(bodies[0]).edges().count(), edges);
        let measured = volume(&world, bodies[0]);
        assert!((measured - expected).abs() < 1e-7, "{measured} against {expected}");
    }

    #[test]
    fn a_whole_sphere_bounded_by_a_vertex_loop_reads_as_a_ball() {
        let text = vertex_loops("SPHERICAL_SURFACE('',#5,2.)", &[[0.0, 0.0, 2.0]], "", "");
        read_valid(&text, 0, 4.0 / 3.0 * std::f64::consts::PI * 8.0);
    }

    #[test]
    fn a_whole_torus_bounded_by_a_vertex_loop_reads_as_a_ring() {
        let text = vertex_loops("TOROIDAL_SURFACE('',#5,5.,1.)", &[[6.0, 0.0, 0.0]], "", "");
        read_valid(&text, 0, 2.0 * std::f64::consts::PI * std::f64::consts::PI * 5.0);
    }

    #[test]
    fn a_lemon_and_an_apple_bounded_by_vertex_loops_at_their_poles_read_as_solids() {
        // r = 5 and the major radius ±3, the lemon with −3: the poles at z = ±4, at v = ±a with cos a = ∓3/5. The volume
        // is π ∫ (R + r cos v)² r cos v dv over [−a, a], in closed form.
        let pi = std::f64::consts::PI;
        for (flag, major) in [(".F.", -3.0_f64), (".T.", 3.0_f64)] {
            let a = pm_numerics::acos(-major / 5.0);
            let (sin, cos) = (pm_numerics::sin(a), pm_numerics::cos(a));
            let integral = major * major * 2.0 * sin
                + 2.0 * major * 5.0 * (a + sin * cos)
                + 25.0 * 2.0 * (sin - sin * sin * sin / 3.0);
            let surface = format!("DEGENERATE_TOROIDAL_SURFACE('',#5,3.,5.,{flag})");
            let text = vertex_loops(&surface, &[[0.0, 0.0, 4.0], [0.0, 0.0, -4.0]], "", "");
            read_valid(&text, 0, pi * integral * 5.0);
        }
    }

    /// A circle of radius 3 at z = 0 with its ring edge and a plane closing it from above, as the instances for
    /// [`vertex_loops`]; the first number is that of the lane the other face needs, against the circle.
    const CAP: &str = "#100=CARTESIAN_POINT('',(3.,0.,0.));\n\
         #101=VERTEX_POINT('',#100);\n\
         #102=CIRCLE('',#5,3.);\n\
         #103=EDGE_CURVE('',#101,#101,#102,.T.);\n\
         #104=ORIENTED_EDGE('',*,*,#103,.T.);\n\
         #105=ORIENTED_EDGE('',*,*,#103,.F.);\n\
         #106=EDGE_LOOP('',(#104));\n\
         #107=EDGE_LOOP('',(#105));\n\
         #108=FACE_OUTER_BOUND('',#106,.T.);\n\
         #109=FACE_OUTER_BOUND('',#107,.T.);\n\
         #110=PLANE('',#5);\n\
         #111=ADVANCED_FACE('',(#108),#110,.T.);\n";

    #[test]
    fn a_cone_with_a_vertex_loop_at_its_apex_reads_with_the_ring_of_its_base_alone() {
        // Radius 3 at z = 0, half angle atan(3/4): the apex at z = −4, volume π · 3² · 4 / 3.
        let half_angle = pm_numerics::atan(3.0 / 4.0);
        let mut text = vertex_loops(
            &format!("CONICAL_SURFACE('',#5,3.,{half_angle:?})"),
            &[[0.0, 0.0, -4.0]],
            CAP,
            ",#111",
        );
        // The face of the cone also has the ring of the base as a bound.
        text = text.replace("#90=ADVANCED_FACE('',(#13)", "#90=ADVANCED_FACE('',(#13,#109)");
        read_valid(&text, 1, std::f64::consts::PI * 9.0 * 4.0 / 3.0);
        let (world, bodies) = read(&text).expect("reads");
        // The apex is no vertex: the kernel has none without an edge.
        assert_eq!(world.body(bodies[0]).vertices().count(), 1);
        let area = world.body(bodies[0]).area(1e-9).expect("the area converges");
        assert!((area - std::f64::consts::PI * (3.0 * 5.0 + 9.0)).abs() < 1e-7, "{area}");
    }

    /// A cylinder of radius 2 about z from 0 to 3 as most systems write it: the mantle with one bound that runs around
    /// the bottom rim, up a seam line between the vertices of the two rims, back around the top rim and down the seam.
    fn seamed_cylinder() -> String {
        file(
            &(context(true)
                + "#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
                   #2=CARTESIAN_POINT('',(0.,0.,3.));\n\
                   #3=DIRECTION('',(0.,0.,1.));\n\
                   #4=DIRECTION('',(1.,0.,0.));\n\
                   #5=AXIS2_PLACEMENT_3D('',#1,#3,#4);\n\
                   #6=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
                   #7=CYLINDRICAL_SURFACE('',#5,2.);\n\
                   #8=PLANE('',#5);\n\
                   #9=PLANE('',#6);\n\
                   #10=CIRCLE('',#5,2.);\n\
                   #11=CIRCLE('',#6,2.);\n\
                   #12=CARTESIAN_POINT('',(2.,0.,0.));\n\
                   #13=CARTESIAN_POINT('',(2.,0.,3.));\n\
                   #14=VERTEX_POINT('',#12);\n\
                   #15=VERTEX_POINT('',#13);\n\
                   #16=VECTOR('',#3,1.);\n\
                   #17=LINE('',#12,#16);\n\
                   #20=EDGE_CURVE('',#14,#14,#10,.T.);\n\
                   #21=EDGE_CURVE('',#15,#15,#11,.T.);\n\
                   #22=EDGE_CURVE('',#14,#15,#17,.T.);\n\
                   #30=ORIENTED_EDGE('',*,*,#20,.T.);\n\
                   #31=ORIENTED_EDGE('',*,*,#22,.T.);\n\
                   #32=ORIENTED_EDGE('',*,*,#21,.F.);\n\
                   #33=ORIENTED_EDGE('',*,*,#22,.F.);\n\
                   #34=EDGE_LOOP('',(#30,#31,#32,#33));\n\
                   #35=FACE_OUTER_BOUND('',#34,.T.);\n\
                   #36=ADVANCED_FACE('',(#35),#7,.T.);\n\
                   #40=ORIENTED_EDGE('',*,*,#20,.F.);\n\
                   #41=EDGE_LOOP('',(#40));\n\
                   #42=FACE_OUTER_BOUND('',#41,.T.);\n\
                   #43=ADVANCED_FACE('',(#42),#8,.F.);\n\
                   #50=ORIENTED_EDGE('',*,*,#21,.T.);\n\
                   #51=EDGE_LOOP('',(#50));\n\
                   #52=FACE_OUTER_BOUND('',#51,.T.);\n\
                   #53=ADVANCED_FACE('',(#52),#9,.T.);\n\
                   #60=CLOSED_SHELL('',(#36,#43,#53));\n\
                   #61=MANIFOLD_SOLID_BREP('',#60);\n"),
        )
    }

    #[test]
    fn the_seam_a_file_writes_along_a_cylinder_is_no_edge_of_the_solid() {
        // The two rims are the edges of the solid; the seam line and nothing of it stays.
        read_valid(&seamed_cylinder(), 2, std::f64::consts::PI * 4.0 * 3.0);
        let (world, bodies) = read(&seamed_cylinder()).expect("reads");
        let body = world.body(bodies[0]);
        assert_eq!((body.faces().count(), body.vertices().count()), (3, 2));
        let mantle = body
            .faces()
            .find(|f| matches!(f.surface(), Surface::Cylinder(_)))
            .expect("the mantle");
        assert_eq!(mantle.loops().count(), 2);
    }

    #[test]
    fn a_vertex_loop_on_a_plane_changes_nothing_of_the_solid() {
        // A box whose top also states a point, as a tip touching a plane is exported.
        let plain = box_instances(Vec3::new(2.0, 3.0, 4.0), false);
        let top = plain
            .lines()
            .find(|l| l.contains("ADVANCED_FACE"))
            .expect("a box has faces")
            .to_string();
        let number = top.split('=').next().expect("an instance has a number").to_string();
        let with_point = plain.replace(
            &top,
            &format!(
                "{number}=ADVANCED_FACE('',({},#803),{}\n\
                 #800=CARTESIAN_POINT('',(1.,1.,0.));\n\
                 #801=VERTEX_POINT('',#800);\n\
                 #802=VERTEX_LOOP('',#801);\n\
                 #803=FACE_BOUND('',#802,.T.);",
                top.split(['(', ')']).nth(2).expect("the list of bounds"),
                top.split("),").nth(1).expect("the rest of a face"),
            ),
        );
        let (world, bodies) = read(&file(&(context(true) + &with_point))).expect("reads");
        assert_eq!(world.deep_check(None), vec![]);
        assert_eq!(world.body(bodies[0]).vertices().count(), 8);
        assert!((volume(&world, bodies[0]) - 24.0).abs() < 1e-9);
    }

    #[test]
    fn a_face_bounded_only_by_points_on_a_surface_that_does_not_close_is_refused() {
        let text = vertex_loops("PLANE('',#5)", &[[0.0, 0.0, 0.0]], "", "");
        assert_eq!(
            read(&text).map(|_| ()),
            Err(StepError::Import(ImportError::Unbounded(0)))
        );
    }

    #[test]
    fn a_vertex_loop_off_its_surface_is_refused_with_its_distance() {
        let text = vertex_loops("SPHERICAL_SURFACE('',#5,2.)", &[[0.0, 0.0, 3.0]], "", "");
        let Err(StepError::Import(ImportError::OutOfTolerance { cell, deviation })) = read(&text).map(|_| ()) else {
            panic!("a point a millimetre off its surface must not read");
        };
        assert_eq!(cell, ImportCell::Face(0));
        assert!((deviation - 1.0).abs() < 1e-9);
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
    fn the_shells_of_a_surface_model_are_sheets_closed_or_open() {
        // The faces of the box as a closed shell of a surface model: a closed sheet of six faces; without its last face
        // an open sheet of five, whose edges around the gap have one lane.
        let solid = box_instances(Vec3::new(2.0, 3.0, 4.0), false);
        let closed = solid
            .replace("CLOSED_SHELL", "OPEN_SHELL")
            .replace("MANIFOLD_SOLID_BREP('',#", "SHELL_BASED_SURFACE_MODEL('',(#");
        let closed = close_model_lists(&closed);
        let (world, bodies) = read(&file(&closed)).expect("a surface model reads");
        assert_eq!(bodies.len(), 1);
        assert_eq!(world.body(bodies[0]).kind(), pm_topology::BodyKind::Sheet);
        assert_eq!(world.body(bodies[0]).faces().count(), 6);
        let open = drop_last_shell_face(&closed);
        let (world, bodies) = read(&file(&open)).expect("an open surface model reads");
        let sheet = world.body(bodies[0]);
        assert_eq!((sheet.kind(), sheet.faces().count()), (pm_topology::BodyKind::Sheet, 5));
        let boundary = sheet.edges().filter(|e| e.lanes().count() == 1).count();
        assert_eq!(boundary, 4, "the rim of the missing face");
    }

    /// The text with every `SHELL_BASED_SURFACE_MODEL('',(#n)` closed to a list, `(#n))`.
    fn close_model_lists(text: &str) -> String {
        text.lines()
            .map(|line| match line.find("SHELL_BASED_SURFACE_MODEL('',(#") {
                Some(_) => line.replacen(");", "));", 1),
                None => line.to_string(),
            })
            .collect::<Vec<_>>()
            .join("\n")
            + "\n"
    }

    /// The text with the last face taken out of the list of its `OPEN_SHELL`.
    fn drop_last_shell_face(text: &str) -> String {
        text.lines()
            .map(|line| match line.find("OPEN_SHELL('',(") {
                Some(at) => {
                    let start = at + "OPEN_SHELL('',(".len();
                    let end = line.rfind("))").expect("a list of faces");
                    let faces: Vec<&str> = line[start..end].split(',').collect();
                    format!(
                        "{}{}{}",
                        &line[..start],
                        faces[..faces.len() - 1].join(","),
                        &line[end..]
                    )
                }
                None => line.to_string(),
            })
            .collect::<Vec<_>>()
            .join("\n")
            + "\n"
    }

    #[test]
    fn a_file_without_solids_and_a_broken_file_fail() {
        assert_eq!(
            read(&file("#1=CARTESIAN_POINT('',(0.,0.,0.));\n")).err(),
            Some(StepError::NoBody)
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
        let (open, _) = reader(&file).surface(5).expect("an unclamped B-spline surface reads");
        assert_eq!(open.periods(), (None, None), "read open where the rows do not repeat");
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
        let poles = |s: &Arc<NurbsSurface>| -> Vec<Singularity> {
            Surface::Nurbs(s.clone())
                .singularities(s.knot_range())
                .into_iter()
                .filter(|l| l.kind == SingularityKind::Pole)
                .collect()
        };
        assert_eq!(
            poles(&surface),
            vec![Singularity::new(ParameterAxis::V, 1.0, SingularityKind::Pole)]
        );
        // A side longer than the resolution is a side: the net stays what the file says, and its normal vanishes
        // nowhere.
        let file = geometry(&net(0.25));
        let (Surface::Nurbs(surface), _) = reader(&file).surface(5).expect("reads") else {
            panic!("a NURBS surface");
        };
        assert!(poles(&surface).is_empty());
    }

    /// The one curve of the kernel that a curve of a file reads as.
    fn whole(curve: SplineCurve) -> Curve {
        match curve {
            SplineCurve::Whole(curve) => curve,
            SplineCurve::Kinked(_) => panic!("a curve without kinks reads as one curve"),
        }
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
            kinked: Vec::new(),
            shell_at: ShellPlace::Solid { solid: 0, shell: 0 },
        }
    }

    #[test]
    fn an_ellipse_with_its_longer_axis_second_is_turned() {
        let file = geometry(
            "#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=DIRECTION('',(0.,0.,1.));\n#3=DIRECTION('',(1.,0.,0.));\n\
             #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n#5=ELLIPSE('',#4,1.,3.);\n",
        );
        let Curve::Ellipse(e) = whole(reader(&file).curve(5).expect("reads")) else {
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
        let Curve::Nurbs(n) = whole(reader(&file).curve(5).expect("reads")) else {
            panic!("a NURBS curve");
        };
        assert_eq!(n.knots().range(), (3.0, 7.0));
        assert_eq!(n.period(), Some(4.0));
        // On [3, 4] STEP blends the points 0 to 3 with the uniform cubic weights 1/6, 4/6, 1/6 at the knot 3.
        let expected =
            (Vec3::new(1.0, 0.0, 0.0) + Vec3::new(0.0, 1.0, 0.0) * 4.0 + Vec3::new(-1.0, 0.0, 0.0)) * (1.0 / 6.0);
        assert!(Curve::Nurbs(n).eval(3.0).dist(expected) < 1e-12);
    }

    /// A B-spline curve instance #5 of degree 3 through the given control points (from #10 on), closed or not, with
    /// the given lists of multiplicities and knots.
    fn cubic(points: &[Vec3], closed: &str, multiplicities: &str, knots: &str) -> String {
        let mut data = String::new();
        let mut refs = Vec::new();
        for (i, p) in points.iter().enumerate() {
            let _ = writeln!(data, "#{}=CARTESIAN_POINT('',({:?},{:?},{:?}));", 10 + i, p.x, p.y, p.z);
            refs.push(format!("#{}", 10 + i));
        }
        let _ = writeln!(
            data,
            "#5=B_SPLINE_CURVE_WITH_KNOTS('',3,({}),.UNSPECIFIED.,{closed},.F.,({multiplicities}),({knots}),\
             .UNSPECIFIED.);",
            refs.join(",")
        );
        data
    }

    /// Eight points around the origin, uneven so that nothing is symmetric: the control points of a uniform closed cubic.
    fn closed_points() -> Vec<Vec3> {
        (0..8)
            .map(|i| {
                let a = i as f64 * std::f64::consts::FRAC_PI_4;
                let r = 2.0 + (i % 3) as f64;
                Vec3::new(r * pm_numerics::cos(a), r * pm_numerics::sin(a), (i % 2) as f64)
            })
            .collect()
    }

    /// The closed cubic of `closed_points` with the knot of its seam at u = 0 raised to the multiplicity 3, as an exporter
    /// writes it: the point at the seam is interpolated, its neighbours are the ends of the Bézier pieces there.
    fn seam_cubic(g: &[Vec3], moved: Vec3) -> String {
        let at = |i: usize| g[i % 8];
        let middle = (at(7) + at(0) * 4.0 + at(1)) * (1.0 / 6.0);
        let (left, right) = ((at(7) + at(0) * 2.0) * (1.0 / 3.0), (at(0) * 2.0 + at(1)) * (1.0 / 3.0));
        let points = [
            middle,
            right + moved,
            at(1),
            at(2),
            at(3),
            at(4),
            at(5),
            at(6),
            at(7),
            left,
            middle,
        ];
        cubic(
            &points,
            ".T.",
            "1,3,1,1,1,1,1,1,1,3,1",
            "-1.,0.,1.,2.,3.,4.,5.,6.,7.,8.,9.",
        )
    }

    #[test]
    fn a_closed_cubic_with_a_multiple_knot_at_its_seam_reads_as_the_periodic_cubic_it_is() {
        let g = closed_points();
        let plain: Vec<Vec3> = [7, 0, 1, 2, 3, 4, 5, 6, 7, 0, 1].iter().map(|&i| g[i]).collect();
        let plain = cubic(
            &plain,
            ".T.",
            "1,1,1,1,1,1,1,1,1,1,1,1,1,1,1",
            "-3.,-2.,-1.,0.,1.,2.,3.,4.,5.,6.,7.,8.,9.,10.,11.",
        );
        let plain = geometry(&plain);
        let plain = whole(reader(&plain).curve(5).expect("the plain form reads"));
        let seam = geometry(&seam_cubic(&g, Vec3::ZERO));
        let Curve::Nurbs(n) = whole(reader(&seam).curve(5).expect("the seam form reads")) else {
            panic!("a NURBS curve");
        };
        assert_eq!(n.period(), Some(8.0));
        assert_eq!(n.knots().range(), (0.0, 8.0));
        let read = Curve::Nurbs(n);
        for i in 0..=64 {
            let t = f64::from(i) / 8.0;
            assert!(read.eval(t).dist(plain.eval(t)) < 1e-9, "at {t}");
        }
    }

    #[test]
    fn a_real_kink_at_the_seam_of_a_closed_cubic_reads_as_the_open_cubic_whose_ends_meet() {
        let g = closed_points();
        let smooth = geometry(&seam_cubic(&g, Vec3::ZERO));
        let smooth = whole(reader(&smooth).curve(5).expect("the smooth seam reads"));
        let kinked = geometry(&seam_cubic(&g, Vec3::new(0.0, 0.0, 0.25)));
        let Curve::Nurbs(n) = whole(reader(&kinked).curve(5).expect("the kinked seam reads open")) else {
            panic!("a NURBS curve");
        };
        assert_eq!(n.period(), None);
        assert_eq!(n.knots().range(), (0.0, 8.0));
        assert!(n.eval(0.0).dist(n.eval(8.0)) < 1e-12, "the ends meet at the seam");
        // The moved point acts on the spans from 0 to 2 only: beyond, the curve is the smooth one.
        for i in 16..=64 {
            let t = f64::from(i) / 8.0;
            assert!(n.eval(t).dist(smooth.eval(t)) < 1e-9, "at {t}");
        }
    }

    #[test]
    fn an_inner_knot_of_too_high_a_multiplicity_goes_where_the_curve_is_smooth() {
        // A cubic Bézier split at its middle: the knot 1 of multiplicity 3 joins two pieces of one polynomial.
        let p = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(1.0, 2.0, 0.0),
            Vec3::new(3.0, 3.0, 1.0),
            Vec3::new(4.0, 0.0, 0.0),
        ];
        let mid = |a: Vec3, b: Vec3| (a + b) * 0.5;
        let (a, b, c) = (mid(p[0], p[1]), mid(p[1], p[2]), mid(p[2], p[3]));
        let (d, e) = (mid(a, b), mid(b, c));
        let f = mid(d, e);
        let data = cubic(&[p[0], a, d, f, e, c, p[3]], ".F.", "4,3,4", "0.,1.,2.");
        let file = geometry(&data);
        let Curve::Nurbs(n) = whole(reader(&file).curve(5).expect("reads")) else {
            panic!("a NURBS curve");
        };
        assert_eq!(n.knots().range(), (0.0, 2.0));
        let read = Curve::Nurbs(n);
        assert!(read.eval(1.0).dist(f) < 1e-12);
        assert!(read.eval(0.0).dist(p[0]) < 1e-12);
        assert!(read.eval(2.0).dist(p[3]) < 1e-12);
    }

    /// The multiplicities and knots, as a file lists them, and the control points of the cubics after Hermite through
    /// `jets`, the points and derivatives at the parameters 0, 1, 2, …: a knot of multiplicity 3 at every joint.
    fn hermite_cubics(jets: &[(Vec3, Vec3)]) -> (String, String, Vec<Vec3>) {
        let mut points = vec![jets[0].0];
        for w in jets.windows(2) {
            let ((p, d), (q, e)) = (w[0], w[1]);
            points.extend([p + d * (1.0 / 3.0), q - e * (1.0 / 3.0), q]);
        }
        let last = jets.len() - 1;
        let multiplicities: Vec<&str> = (0..=last)
            .map(|i| if i == 0 || i == last { "4" } else { "3" })
            .collect();
        let knots: Vec<String> = (0..=last).map(|i| format!("{i}.")).collect();
        (multiplicities.join(","), knots.join(","), points)
    }

    /// The crossing of a cylinder of radius 6 along x with one of radius 10 along z, with its derivative, at the joint
    /// `i` of `spans` even parts of its turn, the derivative by the index.
    fn crossing(i: f64, spans: usize) -> (Vec3, Vec3) {
        let step = std::f64::consts::TAU / spans as f64;
        let (s, c) = pm_numerics::sin_cos(step * i);
        let x = pm_numerics::sqrt(100.0 - 36.0 * c * c);
        (
            Vec3::new(x, 6.0 * c, 6.0 * s),
            Vec3::new(36.0 * s * c / x, -6.0 * s, 6.0 * c) * step,
        )
    }

    #[test]
    fn a_crossing_fitted_with_triple_knots_reads_as_one_curve() {
        // 76 spans of half a millimetre whose speed is a little uneven, as an exporter writes them: no knot goes within
        // the resolution by itself, as the second derivative jumps along the curve, but its shape has no kink. Called
        // closed it is one closed curve, otherwise one open curve.
        let spans = 76;
        let jets: Vec<_> = (0..=spans)
            .map(|i| {
                let (p, d) = crossing(i as f64, spans);
                (p, d * if i % 2 == 0 { 1.0 + 4e-4 } else { 1.0 - 4e-4 })
            })
            .collect();
        let (multiplicities, knots, points) = hermite_cubics(&jets);
        let expanded = expanded_for_test(&multiplicities, &knots);
        let left = repaired_knots(3, false, expanded, &mut vec![points.clone()], &mut Vec::new());
        assert_eq!(
            inner_kinks(3, &left, left.len() - 4).len(),
            spans - 1,
            "every knot stays a kink"
        );
        for closed in [true, false] {
            let file = geometry(&cubic(
                &points,
                if closed { ".T." } else { ".F." },
                &multiplicities,
                &knots,
            ));
            let read = whole(reader(&file).curve(5).expect("reads"));
            assert_eq!(read.period().is_some(), closed);
            let Curve::Nurbs(n) = &read else {
                panic!("a NURBS curve")
            };
            let (s0, s1) = n.knots().range();
            for i in 0..=7 * spans {
                let exact = crossing(i as f64 / 7.0, spans).0;
                let (_, distance) = read.project(exact, s0, s1);
                assert!(distance < 2.0 * LINEAR_RESOLUTION, "at {i}: {distance}");
            }
        }
    }

    /// The knots of the lists of a file, each as often as its multiplicity.
    fn expanded_for_test(multiplicities: &str, knots: &str) -> Vec<f64> {
        let (multiplicities, knots) = (multiplicities.split(','), knots.split(','));
        multiplicities
            .zip(knots)
            .flat_map(|(m, k)| {
                std::iter::repeat_n(k.parse::<f64>().expect("a knot"), m.parse().expect("a multiplicity"))
            })
            .collect()
    }

    #[test]
    fn a_closed_spline_that_does_not_repeat_is_read_open_over_its_range() {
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
        // The flag closed is only information: the curve is the B-spline over the range of its knots, not periodic.
        let curve = whole(reader(&file).curve(5).expect("an unclamped B-spline reads"));
        assert!(matches!(&curve, Curve::Nurbs(n) if n.period().is_none()), "{curve:?}");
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
        let Curve::Nurbs(n) = whole(reader(&file).curve(5).expect("reads")) else {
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
        // A value given twice adds its multiplicities: 2 + 1 equal knots for a line, one more than its degree + 1.
        let repeated = geometry(
            "#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
             #5=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.UNSPECIFIED.,.F.,.F.,(2,1,1),(0.,0.,1.),.UNSPECIFIED.);\n",
        );
        assert_eq!(reader(&repeated).curve(5).err(), Some(StepError::Malformed(5, bad)));
        assert_eq!(
            reader(&spline_file("2.,2.")).curve(5).err(),
            Some(StepError::Malformed(5, "knots with multiplicities"))
        );
        assert_eq!(
            reader(&spline_file("2")).curve(5).err(),
            Some(StepError::Malformed(5, "a multiplicity per knot"))
        );
    }

    #[test]
    fn a_surface_curve_is_its_curve_in_space() {
        let line = "#1=CARTESIAN_POINT('',(1.,2.,3.));\n#2=DIRECTION('',(0.,0.,2.));\n#3=VECTOR('',#2,1.);\n\
                    #4=LINE('',#1,#3);\n";
        let plain = geometry(line);
        let expected = whole(reader(&plain).curve(4).expect("a line reads"));
        for entity in SURFACE_CURVES {
            let file = geometry(&format!("{line}#5={entity}('',#4,(#6,#7),.PCURVE_S1.);\n"));
            assert_eq!(whole(reader(&file).curve(5).expect("reads")), expected, "{entity}");
        }
        // A pcurve alone has no curve in space.
        let pcurve = geometry(&format!("{line}#5=PCURVE('',#8,#9);\n"));
        assert_eq!(
            reader(&pcurve).curve(5).err(),
            Some(StepError::Unsupported(5, "PCURVE".to_string()))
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
            ("#1=SURFACE_CURVE('',$,(),.CURVE_3D.);".into(), curve, 1, "a surface curve"),
            (
                "#1=SEAM_CURVE('',#2,(),.CURVE_3D.);#2=PCURVE('',#92,#3);".into(),
                curve,
                1,
                "a curve in space, no surface curve or pcurve",
            ),
            (
                "#1=SURFACE_CURVE('',#2,(),.CURVE_3D.);#2=INTERSECTION_CURVE('',#1,(),.CURVE_3D.);".into(),
                curve,
                1,
                "a curve in space, no surface curve or pcurve",
            ),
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
