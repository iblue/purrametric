//! The reading of STEP (ISO 10303, the boundary representation of AP203, AP214 and AP242): the solids of an
//! exchange structure as a boundary description, built into a world by the import of the operations.
//!
//! What is read:
//!
//! - **Solids:** every `MANIFOLD_SOLID_BREP` (one closed shell) and `BREP_WITH_VOIDS` (an outer shell and oriented
//!   cavities), in the order of their instance numbers. Placements between representations (assemblies) are not
//!   applied: a file of one part has its solids in the coordinates of the part.
//! - **Surfaces:** plane, cylinder, cone, sphere, torus and the degenerate torus. B-spline surfaces and surfaces of
//!   extrusion or revolution are refused ([`StepError::Unsupported`]): the import cannot fit curves on them yet.
//! - **Curves:** line, circle, ellipse and B-spline curves (also rational), with the knot rules of the kernel.
//! - **Units:** the length unit and the plane angle unit of the context of the representation, SI with prefix or a
//!   conversion-based unit on top of one (e.g. inch, degree).
//!
//! Lengths become millimetres, angles radians. The orientation follows the standard: an edge curve with `same_sense`
//! false runs against its curve, an oriented edge with orientation false against its edge curve, a face bound with
//! orientation false against its loop, a face with `same_sense` false against its surface, an oriented shell with
//! orientation false against its shell.
//!
//! Names follow the import of the naming: the faces `Import 1 · Face()` with a twin link carrying their index in the
//! file (the order of the faces over all solids), the bodies likewise with `Body`, edges and vertices from the faces
//! around them.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_geometry::{
    Circle, Cone, Curve, Cylinder, Ellipse, Frame, KnotVector, Line, NurbsCurve, NurbsError, Plane, Sphere, Surface,
    Torus,
};
use pm_naming::{Evidence, Key, Link, LinkKind, NO_RANK, Name, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, same_parameter};
use pm_operations::prelude::*;
use pm_operations::{BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec, ImportCell, ImportError};
use pm_topology::{BodyId, Direction, Facing, World};

use crate::part21::{Instance, Parameter, Part21, SyntaxError};

/// Millimetres per metre: the factor of an SI length without prefix.
const MILLIMETRES_PER_METRE: f64 = 1000.0;

/// Why a STEP file cannot be read.
#[derive(Clone, Debug, PartialEq)]
pub enum StepError {
    /// The exchange structure does not follow the syntax.
    Syntax(SyntaxError),
    /// An instance refers to a number that does not exist.
    Missing(u64),
    /// An instance does not have the entity or the parameters its place needs; the number and what was expected.
    Malformed(u64, &'static str),
    /// An entity the reader does not support, at this number, e.g. a B-spline surface.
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

/// Reads the solids of a STEP file into `world`; returns their IDs in the order of the file.
///
/// # Errors
/// See [`StepError`]. The world may hold objects created before an import failed.
///
/// # Cost
/// O(bytes) to read the file, O(instances) to map it, and the import: a projection per vertex of an edge and a fit
/// per lane on a curved surface.
pub fn read_step(text: &[u8], world: &mut World) -> Result<Vec<BodyId>, StepError> {
    let file = Part21::parse(text).map_err(StepError::Syntax)?;
    let units = Units::of(&file)?;
    let mut reader = Reader {
        file: &file,
        units,
        spec: BoundarySpec::default(),
        vertices: BTreeMap::new(),
        edges: BTreeMap::new(),
    };
    for (number, instance) in file.instances() {
        match instance.simple_name() {
            Some("MANIFOLD_SOLID_BREP") => {
                let outer = reference(number, instance, "MANIFOLD_SOLID_BREP", 1)?;
                let solid = BoundarySolid {
                    shells: vec![reader.shell(outer, true)?],
                };
                reader.spec.solids.push(solid);
            }
            Some("BREP_WITH_VOIDS") => {
                let outer = reference(number, instance, "BREP_WITH_VOIDS", 1)?;
                let mut shells = vec![reader.shell(outer, true)?];
                for void in references(number, instance, "BREP_WITH_VOIDS", 2)? {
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
    let spec = reader.spec;
    let names = Names::of(&spec);
    world
        .import_solids(&spec, |cell| names.name(cell))
        .map_err(StepError::Import)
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
        let Some(Parameter::List(list)) = assigned.first() else {
            return Err(StepError::Malformed(number, "a list of units"));
        };
        for unit in list {
            let Parameter::Reference(u) = unit else {
                return Err(StepError::Malformed(number, "a reference to a unit"));
            };
            let instance = file.get(*u).ok_or(StepError::Missing(*u))?;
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
/// conversion-based unit as its measure times the factor of the unit of the measure.
fn unit_factor(file: &Part21, unit: &Instance, base: &str, si_factor: f64) -> Result<f64, StepError> {
    if let Some(si) = unit.part("SI_UNIT") {
        if !matches!(si.get(1), Some(Parameter::Enumeration(name)) if name == base) {
            return Err(StepError::Units("an SI unit of the expected kind"));
        }
        let prefix = match si.first() {
            Some(Parameter::Unset) => 1.0,
            Some(Parameter::Enumeration(p)) => prefix_factor(p).ok_or(StepError::Units("a known SI prefix"))?,
            _ => return Err(StepError::Units("an SI prefix or $")),
        };
        return Ok(prefix * si_factor);
    }
    if let Some(conversion) = unit.part("CONVERSION_BASED_UNIT") {
        let Some(Parameter::Reference(m)) = conversion.get(1) else {
            return Err(StepError::Units("the measure of a conversion-based unit"));
        };
        let measure = file.get(*m).ok_or(StepError::Missing(*m))?;
        let parameters = &measure.parts[0].1;
        let value = match parameters.first() {
            Some(Parameter::Typed(_, value)) => number(value),
            Some(value) => number(value),
            None => None,
        }
        .ok_or(StepError::Units("the value of a conversion-based unit"))?;
        let Some(Parameter::Reference(inner)) = parameters.get(1) else {
            return Err(StepError::Units("the unit of a conversion-based unit"));
        };
        let inner = file.get(*inner).ok_or(StepError::Missing(*inner))?;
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

/// The value of a number parameter.
fn number(parameter: &Parameter) -> Option<f64> {
    match *parameter {
        Parameter::Real(r) => Some(r),
        Parameter::Integer(i) => Some(i as f64),
        _ => None,
    }
}

/// The parameters of the simple instance `number`, which must be the entity `name`.
fn parameters<'f>(file: &'f Part21, number: u64, name: &'static str) -> Result<&'f [Parameter], StepError> {
    let instance = file.get(number).ok_or(StepError::Missing(number))?;
    instance.part(name).ok_or(StepError::Malformed(number, name))
}

/// The reference at `index` among the parameters of entity `name` of `instance`.
fn reference(number: u64, instance: &Instance, name: &'static str, index: usize) -> Result<u64, StepError> {
    match instance.part(name).and_then(|p| p.get(index)) {
        Some(Parameter::Reference(r)) => Ok(*r),
        _ => Err(StepError::Malformed(number, name)),
    }
}

/// The list of references at `index` among the parameters of entity `name` of `instance`.
fn references(number: u64, instance: &Instance, name: &'static str, index: usize) -> Result<Vec<u64>, StepError> {
    match instance.part(name).and_then(|p| p.get(index)) {
        Some(Parameter::List(list)) => list
            .iter()
            .map(|p| match p {
                Parameter::Reference(r) => Ok(*r),
                _ => Err(StepError::Malformed(number, name)),
            })
            .collect(),
        _ => Err(StepError::Malformed(number, name)),
    }
}

/// The boolean at `index` among `parameters`.
fn flag(parameters: &[Parameter], index: usize, number: u64, name: &'static str) -> Result<bool, StepError> {
    match parameters.get(index) {
        Some(Parameter::Enumeration(e)) if e == "T" => Ok(true),
        Some(Parameter::Enumeration(e)) if e == "F" => Ok(false),
        _ => Err(StepError::Malformed(number, name)),
    }
}

/// The real at `index` among `parameters`.
fn real(parameters: &[Parameter], index: usize, number: u64, name: &'static str) -> Result<f64, StepError> {
    parameters
        .get(index)
        .and_then(self::number)
        .ok_or(StepError::Malformed(number, name))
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
    /// The faces of a `CLOSED_SHELL` or an `ORIENTED_CLOSED_SHELL`, turned if `along` is false or the oriented shell
    /// runs against its shell.
    fn shell(&mut self, number: u64, along: bool) -> Result<Vec<BoundaryFace>, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if instance.part("ORIENTED_CLOSED_SHELL").is_some() {
            let parameters = parameters(self.file, number, "ORIENTED_CLOSED_SHELL")?;
            let inner = reference(number, instance, "ORIENTED_CLOSED_SHELL", 2)?;
            let orientation = flag(parameters, 3, number, "ORIENTED_CLOSED_SHELL")?;
            return self.shell(inner, along == orientation);
        }
        let faces = references(number, instance, "CLOSED_SHELL", 1)?;
        faces.into_iter().map(|f| self.face(f, along)).collect()
    }

    /// An `ADVANCED_FACE`, turned if `along` is false.
    fn face(&mut self, number: u64, along: bool) -> Result<BoundaryFace, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        let parameters = parameters(self.file, number, "ADVANCED_FACE")?;
        let bounds = references(number, instance, "ADVANCED_FACE", 1)?;
        let surface = self.surface(reference(number, instance, "ADVANCED_FACE", 2)?)?;
        let same_sense = flag(parameters, 3, number, "ADVANCED_FACE")?;
        let mut loops = Vec::with_capacity(bounds.len());
        for bound in bounds {
            let bound_instance = self.file.get(bound).ok_or(StepError::Missing(bound))?;
            let (name, bound_parameters) = &bound_instance.parts[0];
            if name != "FACE_BOUND" && name != "FACE_OUTER_BOUND" {
                return Err(StepError::Malformed(bound, "FACE_BOUND"));
            }
            let Some(Parameter::Reference(lp)) = bound_parameters.get(1) else {
                return Err(StepError::Malformed(bound, "FACE_BOUND"));
            };
            let orientation = flag(bound_parameters, 2, bound, "FACE_BOUND")?;
            let mut lanes = self.edge_loop(*lp)?;
            if orientation != along {
                lanes.reverse();
                for lane in &mut lanes {
                    lane.1 = lane.1.reversed();
                }
            }
            loops.push(lanes);
        }
        let facing = if same_sense == along {
            Facing::Outward
        } else {
            Facing::Inward
        };
        Ok(BoundaryFace { surface, facing, loops })
    }

    /// The lanes of an `EDGE_LOOP`: per oriented edge the edge and the direction against the curve of the edge.
    fn edge_loop(&mut self, number: u64) -> Result<Vec<(usize, Direction)>, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if instance.part("VERTEX_LOOP").is_some() {
            return Err(StepError::Unsupported(number, "VERTEX_LOOP".to_string()));
        }
        let oriented = references(number, instance, "EDGE_LOOP", 1)?;
        let mut lanes = Vec::with_capacity(oriented.len());
        for o in oriented {
            let parameters = parameters(self.file, o, "ORIENTED_EDGE")?;
            let Some(Parameter::Reference(edge)) = parameters.get(3) else {
                return Err(StepError::Malformed(o, "ORIENTED_EDGE"));
            };
            let orientation = flag(parameters, 4, o, "ORIENTED_EDGE")?;
            let (index, along_curve) = self.edge(*edge)?;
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
        let parameters = parameters(self.file, number, "EDGE_CURVE")?;
        let vertex = |i: usize| match parameters.get(i) {
            Some(Parameter::Reference(v)) => Ok(*v),
            _ => Err(StepError::Malformed(number, "EDGE_CURVE")),
        };
        let (first, second) = (self.vertex(vertex(1)?)?, self.vertex(vertex(2)?)?);
        let Some(Parameter::Reference(curve)) = parameters.get(3) else {
            return Err(StepError::Malformed(number, "EDGE_CURVE"));
        };
        let curve = self.curve(*curve)?;
        let same_sense = flag(parameters, 4, number, "EDGE_CURVE")?;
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
        let parameters = parameters(self.file, number, "VERTEX_POINT")?;
        let Some(Parameter::Reference(point)) = parameters.get(1) else {
            return Err(StepError::Malformed(number, "VERTEX_POINT"));
        };
        let point = self.point(*point)?;
        let index = self.spec.vertices.len();
        self.spec.vertices.push(point);
        self.vertices.insert(number, index);
        Ok(index)
    }

    /// A `CARTESIAN_POINT` in millimetres.
    fn point(&self, number: u64) -> Result<Vec3, StepError> {
        let parameters = parameters(self.file, number, "CARTESIAN_POINT")?;
        let c = triple(parameters, number, "CARTESIAN_POINT")?;
        Ok(c * self.units.length)
    }

    /// A `DIRECTION`, as written (not normalized).
    fn direction(&self, number: u64) -> Result<Vec3, StepError> {
        let parameters = parameters(self.file, number, "DIRECTION")?;
        triple(parameters, number, "DIRECTION")
    }

    /// An `AXIS2_PLACEMENT_3D` as a frame: z the axis (default +z), x the reference direction made perpendicular to
    /// it (default +x).
    fn frame(&self, number: u64) -> Result<Frame, StepError> {
        let parameters = parameters(self.file, number, "AXIS2_PLACEMENT_3D")?;
        let Some(Parameter::Reference(location)) = parameters.get(1) else {
            return Err(StepError::Malformed(number, "AXIS2_PLACEMENT_3D"));
        };
        let origin = self.point(*location)?;
        let optional = |i: usize, default: Vec3| match parameters.get(i) {
            Some(Parameter::Reference(d)) => self.direction(*d),
            Some(Parameter::Unset) | None => Ok(default),
            _ => Err(StepError::Malformed(number, "AXIS2_PLACEMENT_3D")),
        };
        let z = optional(2, Vec3::Z)?;
        let x = optional(3, Vec3::X)?;
        if z.length() == 0.0 {
            return Err(StepError::Malformed(number, "an axis of nonzero length"));
        }
        Frame::new(origin, z, x).ok_or(StepError::Malformed(number, "a reference direction off the axis"))
    }

    /// A length at `index` in millimetres, which must be positive.
    fn length(
        &self,
        parameters: &[Parameter],
        index: usize,
        number: u64,
        name: &'static str,
    ) -> Result<f64, StepError> {
        let value = real(parameters, index, number, name)? * self.units.length;
        if !(value > 0.0 && value.is_finite()) {
            return Err(StepError::Malformed(number, "a positive length"));
        }
        Ok(value)
    }

    /// A surface.
    fn surface(&self, number: u64) -> Result<Surface, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        let Some(name) = instance.simple_name() else {
            return Err(StepError::Unsupported(number, instance.parts[0].0.clone()));
        };
        let params = &instance.parts[0].1;
        let frame = |index: usize| match params.get(index) {
            Some(Parameter::Reference(p)) => self.frame(*p),
            _ => Err(StepError::Malformed(number, "a placement")),
        };
        Ok(match name {
            "PLANE" => Surface::Plane(Plane::new(frame(1)?)),
            "CYLINDRICAL_SURFACE" => Surface::Cylinder(Cylinder::new(
                frame(1)?,
                self.length(params, 2, number, "the parameters of a surface")?,
            )),
            "CONICAL_SURFACE" => {
                let radius = real(params, 2, number, "the parameters of a surface")? * self.units.length;
                let half_angle = real(params, 3, number, "the parameters of a surface")? * self.units.angle;
                if !(radius >= 0.0 && half_angle > 0.0 && half_angle < std::f64::consts::FRAC_PI_2) {
                    return Err(StepError::Malformed(
                        number,
                        "a cone with radius >= 0 and an angle in (0, 90°)",
                    ));
                }
                Surface::Cone(Cone::new(frame(1)?, radius, half_angle))
            }
            "SPHERICAL_SURFACE" => Surface::Sphere(Sphere::new(
                frame(1)?,
                self.length(params, 2, number, "the parameters of a surface")?,
            )),
            "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" => {
                let major = self.length(params, 2, number, "the parameters of a surface")?;
                let minor = self.length(params, 3, number, "the parameters of a surface")?;
                // The degenerate torus keeps its inner part (a lemon) unless select_outer; the kernel writes the lemon
                // with a negative major radius.
                let inner =
                    name == "DEGENERATE_TOROIDAL_SURFACE" && !flag(params, 4, number, "the parameters of a surface")?;
                let major = if inner { -major } else { major };
                if major <= -minor {
                    return Err(StepError::Malformed(number, "a torus with R > -r"));
                }
                Surface::Torus(Torus::new(frame(1)?, major, minor))
            }
            other => return Err(StepError::Unsupported(number, other.to_string())),
        })
    }

    /// A curve.
    fn curve(&self, number: u64) -> Result<Curve, StepError> {
        let instance = self.file.get(number).ok_or(StepError::Missing(number))?;
        if instance.part("B_SPLINE_CURVE_WITH_KNOTS").is_some() {
            return self.spline(number, instance);
        }
        let Some(name) = instance.simple_name() else {
            return Err(StepError::Unsupported(number, instance.parts[0].0.clone()));
        };
        let params = &instance.parts[0].1;
        let frame = || match params.get(1) {
            Some(Parameter::Reference(p)) => self.frame(*p),
            _ => Err(StepError::Malformed(number, "a placement")),
        };
        Ok(match name {
            "LINE" => {
                let (Some(Parameter::Reference(p)), Some(Parameter::Reference(v))) = (params.get(1), params.get(2))
                else {
                    return Err(StepError::Malformed(number, "LINE"));
                };
                let origin = self.point(*p)?;
                let Some(&Parameter::Reference(d)) = parameters(self.file, *v, "VECTOR")?.get(1) else {
                    return Err(StepError::Malformed(*v, "VECTOR"));
                };
                let direction = self.direction(d)?;
                let length = direction.length();
                if length == 0.0 {
                    return Err(StepError::Malformed(d, "a direction of nonzero length"));
                }
                Curve::Line(Line::new(origin, direction * (1.0 / length)))
            }
            "CIRCLE" => Curve::Circle(Circle::new(
                frame()?,
                self.length(params, 2, number, "the parameters of a curve")?,
            )),
            "ELLIPSE" => {
                let f = frame()?;
                let (a, b) = (
                    self.length(params, 2, number, "the parameters of a curve")?,
                    self.length(params, 3, number, "the parameters of a curve")?,
                );
                if a >= b {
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

    /// A B-spline curve with knots, rational if the instance has the rational part: the knots expanded by their
    /// multiplicities, the control points in millimetres.
    fn spline(&self, number: u64, instance: &Instance) -> Result<Curve, StepError> {
        let (curve, knots) = match instance.simple_name() {
            Some(_) => {
                let p = instance
                    .part("B_SPLINE_CURVE_WITH_KNOTS")
                    .expect("checked by the caller");
                (p, &p[6..])
            }
            None => (
                instance
                    .part("B_SPLINE_CURVE")
                    .ok_or(StepError::Malformed(number, "B_SPLINE_CURVE"))?,
                instance
                    .part("B_SPLINE_CURVE_WITH_KNOTS")
                    .expect("checked by the caller"),
            ),
        };
        let offset = usize::from(instance.simple_name().is_some());
        let degree = match curve.get(offset) {
            Some(Parameter::Integer(d)) if *d > 0 => *d as usize,
            _ => return Err(StepError::Malformed(number, "the degree of a B-spline curve")),
        };
        let points = match curve.get(offset + 1) {
            Some(Parameter::List(list)) => list
                .iter()
                .map(|p| match p {
                    Parameter::Reference(r) => self.point(*r),
                    _ => Err(StepError::Malformed(number, "control points")),
                })
                .collect::<Result<Vec<Vec3>, StepError>>()?,
            _ => return Err(StepError::Malformed(number, "control points")),
        };
        let (Some(Parameter::List(multiplicities)), Some(Parameter::List(values))) = (knots.first(), knots.get(1))
        else {
            return Err(StepError::Malformed(number, "knots with multiplicities"));
        };
        let mut expanded = Vec::new();
        for (m, k) in multiplicities.iter().zip(values) {
            let (Some(m), Some(k)) = (self::number(m), self::number(k)) else {
                return Err(StepError::Malformed(number, "knots with multiplicities"));
            };
            expanded.extend(std::iter::repeat_n(k, m as usize));
        }
        let weights = match instance.part("RATIONAL_B_SPLINE_CURVE") {
            Some(rational) => match rational.first() {
                Some(Parameter::List(list)) => list
                    .iter()
                    .map(|w| self::number(w).ok_or(StepError::Malformed(number, "weights")))
                    .collect::<Result<Vec<f64>, StepError>>()?,
                _ => return Err(StepError::Malformed(number, "weights")),
            },
            None => Vec::new(),
        };
        let closed = flag(curve, offset + 3, number, "the closed flag of a B-spline curve")?;
        let clamped = expanded.len() > 2 * degree
            && expanded[..=degree].iter().all(|&k| k == expanded[0])
            && expanded[expanded.len() - degree - 1..]
                .iter()
                .all(|&k| k == expanded[expanded.len() - 1]);
        let (knots, points, weights) = if closed && !clamped {
            periodic(number, degree, &expanded, points, weights)?
        } else {
            (expanded, points, weights)
        };
        let knots = KnotVector::new(degree, knots, closed && !clamped).map_err(|e| StepError::Nurbs(number, e))?;
        let curve = NurbsCurve::new(Arc::new(knots), points, weights).map_err(|e| StepError::Nurbs(number, e))?;
        Ok(Curve::Nurbs(Arc::new(curve)))
    }
}

/// A closed B-spline curve in the unclamped form of STEP (n control points, n + p + 1 knots, the last p points repeating
/// the first p) in the periodic form of the kernel: one period of knots, k_p to k_n, and the n − p distinct points. On
/// the first interval of the period the kernel reads the points −p to 0 (modulo their number), STEP the points 0 to
/// p, so the kernel's point i is the STEP point i + p. Checked: the repeated points and weights agree within the
/// linear resolution (relative for weights), and the knots outside the period continue it.
#[allow(clippy::type_complexity)]
fn periodic(
    number: u64,
    degree: usize,
    knots: &[f64],
    points: Vec<Vec3>,
    weights: Vec<f64>,
) -> Result<(Vec<f64>, Vec<Vec3>, Vec<f64>), StepError> {
    let n = points.len();
    if n <= degree || knots.len() != n + degree + 1 {
        return Err(StepError::Malformed(number, "n + p + 1 knots for n control points"));
    }
    let distinct = n - degree;
    let period = knots[n] - knots[degree];
    let repeats_points = (0..degree).all(|i| points[i].dist(points[i + distinct]) <= LINEAR_RESOLUTION);
    let repeats_weights = weights.is_empty()
        || (0..degree).all(|i| (weights[i] - weights[i + distinct]).abs() <= LINEAR_RESOLUTION * weights[i].abs());
    let continues = (0..knots.len() - distinct).all(|i| same_parameter(knots[i + distinct] - knots[i], period));
    if !(repeats_points && repeats_weights && continues) {
        return Err(StepError::Unsupported(
            number,
            "a closed B-spline curve that is not periodic".to_string(),
        ));
    }
    let weights = if weights.is_empty() {
        weights
    } else {
        weights[degree..].to_vec()
    };
    Ok((knots[degree..=n].to_vec(), points[degree..].to_vec(), weights))
}

/// The three numbers in the list at index 1 of a point or a direction.
fn triple(parameters: &[Parameter], number: u64, name: &'static str) -> Result<Vec3, StepError> {
    let Some(Parameter::List(c)) = parameters.get(1) else {
        return Err(StepError::Malformed(number, name));
    };
    let coordinate = |i: usize| {
        c.get(i)
            .and_then(self::number)
            .ok_or(StepError::Malformed(number, name))
    };
    Ok(Vec3::new(coordinate(0)?, coordinate(1)?, coordinate(2)?))
}

/// The names of the imported objects, computed from the description before the import.
struct Names {
    bodies: Vec<Name>,
    faces: Vec<Name>,
    edges: Vec<Name>,
    vertices: Vec<Name>,
}

impl Names {
    /// The names of the bodies and faces by their index, of the edges and vertices by the faces around them.
    fn of(spec: &BoundarySpec) -> Names {
        let feature = Name::numbered(None, Token::Import, 1);
        let twin = |base: Name, index: usize| {
            let key = Key {
                evidence: Evidence::Stored(vec![index as u32]),
                rank: NO_RANK,
                ambiguous: false,
            };
            Name::linked(
                base,
                Link {
                    kind: LinkKind::Twin,
                    feature: feature.clone(),
                    key,
                    group: None,
                },
            )
        };
        let face_base = Name::created(feature.clone(), Token::Face, vec![]);
        let body_base = Name::created(feature.clone(), Token::Body, vec![]);
        let bodies = (0..spec.solids.len()).map(|i| twin(body_base.clone(), i)).collect();
        let mut faces = Vec::new();
        let mut edge_faces = vec![Vec::new(); spec.edges.len()];
        let mut vertex_faces = vec![Vec::new(); spec.vertices.len()];
        for face in spec.solids.iter().flat_map(|s| &s.shells).flatten() {
            let name = twin(face_base.clone(), faces.len());
            for &(e, _) in face.loops.iter().flatten() {
                edge_faces[e].push(name.clone());
                let edge = &spec.edges[e];
                vertex_faces[edge.start].push(name.clone());
                vertex_faces[edge.end].push(name.clone());
            }
            faces.push(name);
        }
        let edges = edge_faces.into_iter().map(Name::edge).collect();
        let vertices = vertex_faces.into_iter().map(Name::vertex).collect();
        Names {
            bodies,
            faces,
            edges,
            vertices,
        }
    }

    fn name(&self, cell: ImportCell) -> Option<Name> {
        Some(
            match cell {
                ImportCell::Body(i) => &self.bodies[i],
                ImportCell::Face(i) => &self.faces[i],
                ImportCell::Edge(i) => &self.edges[i],
                ImportCell::Vertex(i) => &self.vertices[i],
            }
            .clone(),
        )
    }
}

#[cfg(test)]
mod tests {
    use std::fmt::Write;

    use pm_analysis::prelude::*;
    use pm_geometry::CurveEval;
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

    fn read(text: &str) -> Result<(World, Vec<BodyId>), StepError> {
        let mut world = World::new();
        let bodies = read_step(text.as_bytes(), &mut world)?;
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
        let face = world.body(bodies[0]).faces().next().expect("a face");
        assert_eq!(face.name().to_text(), "Import 1 · Face() ‹Import 1: Twin, Stored 0›");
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
    fn a_spline_surface_is_unsupported() {
        let data =
            box_instances(Vec3::new(1.0, 1.0, 1.0), false).replacen("PLANE('',", "B_SPLINE_SURFACE_WITH_KNOTS('',", 1);
        assert!(matches!(
            read(&file(&data)).err(),
            Some(StepError::Unsupported(_, name)) if name == "B_SPLINE_SURFACE_WITH_KNOTS"
        ));
    }

    /// The reader of an instance file with the given extra instances, for the geometry alone.
    fn geometry(data: &str) -> Part21 {
        Part21::parse(file(data).as_bytes()).expect("parses")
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
}
