//! The mass properties and the area of a body, by surface integrals face by face.
//!
//! The divergence theorem turns an integral over the body into one over its boundary: ∫ x^a y^b z^c dV is the
//! integral over the faces of a polynomial times the normal out of the material. Over a face that is an integral over
//! its region D in the parameter plane of its surface, with the area vector S_u × S_v (negated where (u, v) is
//! mirrored, i.e. on an `Inward` face). D is integrated in two parts, on the exact surface, not on flat triangles:
//!
//! 1. The triangles of the triangulation of the polygons of its loops ([`PlaneRegion`]: the tessellation without
//!    its refinement), each adaptive with the rule for triangles in its parts in the span areas of the surface,
//!    within which the surface is smooth ([`Quadrature::integrate_triangle_in_cells`]). The triangulation is made in
//!    a chart of the surface and taken straight in (u, v) by its corners, where a thin triangle can run the other way
//!    round; each counts with the sign of its orientation, so that they sum to the polygons all the same.
//! 2. Per side of a triangle on a lane, the region between the side (a chord in the parameter plane) and the curve
//!    of the lane, with sign: the map H(τ, s) = chord(τ) + s · (curve(τ) − chord(τ)) of the unit square, integrated
//!    with its Jacobian H_s × H_τ, adaptive with the rule for rectangles. By Green's theorem that is the integral
//!    over the region between chord and curve, positive where the curve bulges away from the face, also where the
//!    curve crosses the chord. Each column is integrated in its cells between the joints of the surface it crosses,
//!    and τ in strips between the spans of the curve and the places where an end of a column, on the chord or on the
//!    curve, passes a joint: every piece of the rule lies where the surface and the curve are smooth.
//!
//! Sides that are not on lanes (seams, poles, the rectangle of a face without a bounding loop) are straight in the
//! parameter plane and need no correction. The faces are integrated in parallel and summed in the order of their IDs.
//!
//! The polygons of the loops differ from the region by the sagitta of every chord, which subdividing the triangles
//! does not change. With the correction of the sides the result is exact up to the quadrature at any sampling, so the
//! boundary is sampled coarsely ([`MASS_BOUNDARY_ANGLE`]).
//!
//! The integrals of the mass properties are taken relative to the centre of the box of the body and in units of its
//! diagonal: all ten of them are then of the size of the volume, so one target bounds them all, and the second
//! moments of a body far from the origin do not lose their digits to the parallel-axis terms.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_4;

use pm_errors::{Bug, BugKind};
use pm_geometric_algorithms::GeometricAlgorithmsPCurve;
use pm_geometry::{CurveEval, Line2, PCurve, PCurveEval, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{
    Box2, Box3, Comparison, Integrand, MEASURE_ACCURACY, Mat3, Quadrature, QuadratureTarget, SolveError, Transform,
    Vec2, Vec3, clamp_exact, compare_exact, compare_parameters, larger_exact, parameter_resolution_at, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyKind, BodyRef, EdgeRef, FaceId, FaceRef, World};
use pm_trace::{Module, Span, Trace};

use crate::mesh::MeshQuality;
use crate::tessellate::PlaneRegion;
use pm_trace::map_slots;

/// The largest turn of the tangent between neighbouring sampled points of the boundary of a face for its mass
/// properties: a circle in eight chords. Every sampling gives the same result within the target thanks to the
/// correction of the sides; a coarser one means fewer triangles and sides, but each side then spans more of its curve
/// and needs more cells. An eighth of a turn keeps the integrand between chord and curve nearly polynomial, so that a
/// cell or two of the rule for rectangles resolve it. Depends on nothing else.
const MASS_BOUNDARY_ANGLE: f64 = FRAC_PI_4;

/// How often the turn of the tangent between sampled points is halved for a face whose integral does not converge.
/// The triangles of a face reach out to their chords, and beyond the region the surface need not be regular (a blend
/// surface folds just beyond its contact curve); about such a fold the density and the curve of a side change fast,
/// which a long side takes many cells to resolve. Three halvings reach 64 chords a circle.
const MASS_BOUNDARY_REFINEMENTS: usize = 3;

/// The highest order of the joints of a surface at which the region between a side of a face and its curve is cut:
/// every order. Across a joint a derivative of the surface jumps, and with it the density of an integral or one of its
/// derivatives; the rule for rectangles converges fast and estimates its error reliably only where the density is
/// smooth.
const EVERY_JOINT_ORDER: usize = usize::MAX;

/// The number of integrals of the mass properties: the volume, the three first moments and the six second moments.
const MOMENTS: usize = 10;

/// The number of integrals of the area and the mass properties taken together: the area and the [`MOMENTS`].
const AREA_AND_MOMENTS: usize = MOMENTS + 1;

/// The volume, the centroid and the inertia of a solid of density 1.
///
/// Invariants: `volume` > 0; `inertia` is symmetric. Established by [`crate::AnalysisBodyRef::mass_properties`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassProperties {
    /// The volume, in mm³.
    pub volume: f64,
    /// The centroid.
    pub centroid: Vec3,
    /// The inertia tensor about the centroid, for density 1, in mm⁵.
    pub inertia: Mat3,
}

impl MassProperties {
    /// The inertia tensor about `point` instead of the centroid, its axes along those of the world as before, by the
    /// parallel-axis theorem: I + V · (|d|² · 1 − d dᵀ) with d from `point` to the centroid.
    ///
    /// # Parameters
    /// - `point`: the point the moments are taken about, e.g. the origin of the world, in mm.
    ///
    /// # Returns
    /// The inertia tensor about `point` for density 1, in mm⁵, symmetric: the moments on the diagonal, the negated
    /// products ∫ a b dV beside it.
    ///
    /// # Preconditions
    /// `point` is finite; the properties satisfy their invariants.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::MassProperties;
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// // A cube of edge 2 about (1, 1, 1): V = 8, and V · a² / 6 = 16/3 about every axis through its centre.
    /// let inertia = Mat3::IDENTITY * (16.0 / 3.0);
    /// let cube = MassProperties { volume: 8.0, centroid: Vec3::new(1.0, 1.0, 1.0), inertia };
    /// // About an edge through the origin the axis lies √2 beside the centre: 16/3 + 8 · 2.
    /// let about_corner = cube.inertia_about(Vec3::ZERO);
    /// assert!((about_corner.values[0] - (16.0 / 3.0 + 16.0)).abs() < 1e-12);
    /// // The product ∫ x y dV = V · 1 · 1 stands negated beside the diagonal.
    /// assert!((about_corner.values[1] + 8.0).abs() < 1e-12);
    /// ```
    pub fn inertia_about(&self, point: Vec3) -> Mat3 {
        assert!(point.is_finite(), "an inertia reference point must be finite");
        let d = self.centroid - point;
        // Sum only the perpendicular components: |d|² − d.x² would erase the small terms beside a large d.x.
        let (xx, yy, zz) = (d.x * d.x, d.y * d.y, d.z * d.z);
        let (xy, yz, zx) = (-d.x * d.y, -d.y * d.z, -d.z * d.x);
        let shift = Mat3::from_rows(
            Vec3::new(yy + zz, xy, zx),
            Vec3::new(xy, zz + xx, yz),
            Vec3::new(zx, yz, xx + yy),
        ) * self.volume;
        Mat3 {
            values: std::array::from_fn(|k| self.inertia.values[k] + shift.values[k]),
        }
    }

    /// The principal moments and axes of inertia at the centroid: the eigenvalues and eigenvectors of the inertia
    /// tensor ([`Mat3::symmetric_eigen`]).
    ///
    /// # Returns
    /// The principal moments for density 1 in ascending order, in mm⁵, and their axes as unit vectors in the same
    /// order, right-handed. Where two moments are equal (a body with an axis of symmetry of order three or more),
    /// every axis in their plane is principal, and the axes of the world are kept as far as they are.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::MassProperties;
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// // A rod along y: the smallest moment is the one about its own axis.
    /// let inertia = Mat3::from_rows(Vec3::X * 50.0, Vec3::Y * 2.0, Vec3::Z * 50.0);
    /// let rod = MassProperties { volume: 12.0, centroid: Vec3::ZERO, inertia };
    /// let (moments, axes) = rod.principal();
    /// assert_eq!(moments, [2.0, 50.0, 50.0]);
    /// assert_eq!(axes[0], Vec3::Y);
    /// ```
    pub fn principal(&self) -> ([f64; 3], [Vec3; 3]) {
        self.inertia.symmetric_eigen()
    }

    /// The mass properties of the same solid moved by the rigid motion `motion`, e.g. of a body of a component in the
    /// coordinates of its assembly, without moving the body: the volume stays, the centroid moves, and the inertia
    /// tensor turns with the linear part Q of the motion, Q · I · Qᵀ (a reflection included, under which the tensor is
    /// carried the same way).
    ///
    /// # Parameters
    /// - `motion`: the rigid motion from the coordinates of the properties into the new ones.
    ///
    /// # Returns
    /// The properties in the new coordinates.
    ///
    /// # Preconditions
    /// `motion` is rigid ([`Transform::is_rigid`]): a scale changes the volume, which this does not.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::MassProperties;
    /// use pm_numerics::{Mat3, Transform, Vec3};
    ///
    /// // A rod along x, turned a quarter about z, lies along y: its moments about x and y swap.
    /// let inertia = Mat3::from_rows(Vec3::X * 2.0, Vec3::Y * 50.0, Vec3::Z * 50.0);
    /// let rod = MassProperties { volume: 12.0, centroid: Vec3::new(5.0, 0.0, 0.0), inertia };
    /// let turned = rod.transformed(&Transform::from_rotation(Vec3::Z, std::f64::consts::FRAC_PI_2));
    /// assert_eq!(turned.volume, 12.0);
    /// assert!(turned.centroid.dist(Vec3::new(0.0, 5.0, 0.0)) < 1e-12);
    /// assert!((turned.inertia.values[0] - 50.0).abs() < 1e-12 && (turned.inertia.values[4] - 2.0).abs() < 1e-12);
    /// ```
    pub fn transformed(&self, motion: &Transform) -> MassProperties {
        assert!(
            motion.is_rigid(),
            "mass properties are carried only by a rigid motion, got the scale {}",
            motion.scale()
        );
        let rotation = motion.linear();
        MassProperties {
            volume: self.volume,
            centroid: motion.apply_point(self.centroid),
            inertia: rotation * self.inertia * rotation.transposed(),
        }
    }

    /// The mass properties of several solids of density 1 taken together: the sum of their volumes, the centroid of
    /// all of them and the sum of their inertia tensors about it ([`MassProperties::inertia_about`]). Bodies that
    /// overlap count twice where they do, as bodies of a part that each have their own material do.
    ///
    /// # Parameters
    /// - `parts`: the mass properties of the solids.
    ///
    /// # Returns
    /// The properties of the whole; none for no solid, which has no centroid.
    ///
    /// # Preconditions
    /// Every entry satisfies the invariants of `MassProperties`; the total volume is finite.
    ///
    /// # Cost
    /// O(parts).
    ///
    /// # Examples
    /// ```
    /// use pm_analysis::MassProperties;
    /// use pm_numerics::{Mat3, Vec3};
    ///
    /// // Two unit cubes side by side along x are one block 2 × 1 × 1.
    /// let inertia = Mat3::IDENTITY * (1.0 / 6.0);
    /// let cube = |x: f64| MassProperties { volume: 1.0, centroid: Vec3::new(x, 0.5, 0.5), inertia };
    /// let block = MassProperties::combined(&[cube(0.5), cube(1.5)]).expect("two solids");
    /// assert_eq!(block.volume, 2.0);
    /// assert_eq!(block.centroid, Vec3::new(1.0, 0.5, 0.5));
    /// // About y through its centre a block of the mass 2 with the sides 2 and 1 has 2 · (2² + 1²) / 12.
    /// assert!((block.inertia.values[4] - 2.0 * 5.0 / 12.0).abs() < 1e-12);
    /// assert_eq!(MassProperties::combined(&[]), None);
    /// ```
    pub fn combined(parts: &[MassProperties]) -> Option<MassProperties> {
        let (first, rest) = parts.split_first()?;
        if rest.is_empty() {
            return Some(*first);
        }
        let volume: f64 = parts.iter().map(|p| p.volume).sum();
        assert!(volume.is_finite(), "the combined volume must be finite");
        // Accumulate relative to a nearby origin, with normalized weights: an absolute first moment can overflow
        // even when both the total volume and the final centroid are representable.
        let centroid = first.centroid
            + rest.iter().fold(Vec3::ZERO, |sum, p| {
                sum + (p.centroid - first.centroid) * (p.volume / volume)
            });
        let mut inertia = [0.0; 9];
        for part in parts {
            let about = part.inertia_about(centroid);
            for (sum, value) in inertia.iter_mut().zip(about.values) {
                *sum += value;
            }
        }
        Some(MassProperties {
            volume,
            centroid,
            inertia: Mat3 { values: inertia },
        })
    }
}

/// What measuring a body gives ([`crate::AnalysisBodyRef::measure`]): its area, and its mass properties if it is a
/// solid.
///
/// Invariant: `mass` is set exactly for a solid. Established by [`crate::AnalysisBodyRef::measure`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyMeasure {
    /// The area of the faces of the body, in mm².
    pub area: f64,
    /// The volume, the centroid and the inertia of a solid for density 1; none for a sheet, which bounds no material.
    pub mass: Option<MassProperties>,
}

/// Which integral of a measurement did not converge to its target.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MeasureError {
    /// The area.
    Area,
    /// The mass properties, where the area alone converges.
    MassProperties,
}

/// See [`crate::AnalysisBodyRef::measure`].
pub(crate) fn measure(body: BodyRef<'_>) -> Result<BodyMeasure, MeasureError> {
    let size = crate::AnalysisBodyRef::bounding_box(body, &Transform::IDENTITY).diagonal();
    let (area_target, mass_target) = (MEASURE_ACCURACY * size * size, MEASURE_ACCURACY * size * size * size);
    match body.kind() {
        BodyKind::Sheet => {
            let area = area(body, area_target).map_err(|_| MeasureError::Area)?;
            Ok(BodyMeasure { area, mass: None })
        }
        // A solid is measured in one pass; only if that fails is the area taken alone, to tell which of the two does
        // not converge.
        BodyKind::Solid => match area_and_mass_properties(body, area_target, mass_target) {
            Ok((area, mass)) => Ok(BodyMeasure { area, mass: Some(mass) }),
            Err(_) => Err(match area(body, area_target) {
                Ok(_) => MeasureError::MassProperties,
                Err(_) => MeasureError::Area,
            }),
        },
    }
}

/// See [`crate::AnalysisBodyRef::mass_properties`]: the mass properties of the region its faces enclose.
pub(crate) fn mass_properties(body: BodyRef<'_>, target: f64) -> Result<MassProperties, SolveError> {
    check_mass_target(body, target);
    enclosed_mass_properties(body.world(), &faces_of(body), target)
}

/// See [`crate::AnalysisWorld::enclosed_mass_properties`].
pub(crate) fn enclosed_mass_properties(
    world: &World,
    faces: &[FaceId],
    target: f64,
) -> Result<MassProperties, SolveError> {
    assert!(
        is_positive_target(target),
        "the target of the mass properties is positive, got {target}"
    );
    assert!(!faces.is_empty(), "a region is enclosed by faces, got none");
    Trace::span(Span::MassProperties, Module::Analysis, || {
        let bounds = extent_of_faces(world, faces);
        let (centre, size) = (bounds.center(), bounds.diagonal());
        let unit = 1.0 / size;
        let m = surface_integral(world, faces, size, target * unit * unit * unit, |p, n| {
            moments((p - centre) * unit, n * (unit * unit))
        })?;
        Ok(from_moments(world, faces, m, centre, size))
    })
}

/// See [`crate::AnalysisBodyRef::area_and_mass_properties`]: both integrals face by face in one quadrature over one
/// triangulation of each face, from one evaluation of the surface per node ([`face_area_and_moments`]), each within its
/// own target.
pub(crate) fn area_and_mass_properties(
    body: BodyRef<'_>,
    area_target: f64,
    mass_target: f64,
) -> Result<(f64, MassProperties), SolveError> {
    check_area_target(area_target);
    check_mass_target(body, mass_target);
    Trace::span(Span::MassProperties, Module::Analysis, || {
        let bounds = extent(body);
        let (centre, size) = (bounds.center(), bounds.diagonal());
        let unit = 1.0 / size;
        let target = mass_target * unit * unit * unit;
        let faces = faces_of(body);
        let (area_share, mass_share) = (area_target / faces.len() as f64, target / faces.len() as f64);
        let parts = per_face(body.world(), &faces, size, |face, region| {
            face_area_and_moments(face, region, (area_share, mass_share), centre, unit)
        });
        let (mut a, mut m) = (0.0, [0.0; MOMENTS]);
        for part in parts {
            let (pa, pm): (f64, [f64; MOMENTS]) = part?;
            (a, m) = (a.plus(pa), m.plus(pm));
        }
        Ok((a, from_moments(body.world(), &faces, m, centre, size)))
    })
}

/// The area of one face and the integrals of its [`moments`] about `centre` in units of 1 / `unit`, in one quadrature
/// ([`face_density_integral`]): per node one evaluation of the first derivatives gives the area density and the area
/// vector ([`SurfaceEval::derivatives_and_area_density`]). The area is integrated scaled by the ratio of the targets,
/// so that one target bounds both: as the error of a piece is that of its worst component, the area meets `targets.0`
/// and every moment `targets.1`.
///
/// # Errors
/// [`SolveError::NotConverged`] as for [`face_density_integral`].
fn face_area_and_moments(
    face: FaceRef<'_>,
    region: &PlaneRegion<'_>,
    targets: (f64, f64),
    centre: Vec3,
    unit: f64,
) -> Result<(f64, [f64; MOMENTS]), SolveError> {
    let (area_target, mass_target) = targets;
    let scale = mass_target / area_target;
    let surface = face.surface();
    let sign = face.facing().normal_sign();
    let both: [f64; AREA_AND_MOMENTS] =
        face_density_integral(face, region, QuadratureTarget::absolute(mass_target), &|uv: Vec2| {
            let (d, density) = surface.derivatives_and_area_density(uv.x, uv.y);
            let m = moments(
                (d.at(0, 0) - centre) * unit,
                d.at(1, 0).cross(d.at(0, 1)) * (sign * unit * unit),
            );
            std::array::from_fn(|k| match k {
                0 => density * scale,
                _ => m[k - 1],
            })
        })?;
    Ok((both[0] / scale, std::array::from_fn(|k| both[k + 1])))
}

/// Raises the preconditions of the mass properties: a solid and a positive, finite target.
fn check_mass_target(body: BodyRef<'_>, target: f64) {
    assert!(
        body.kind() == BodyKind::Solid,
        "mass properties are those of a solid, {:?} is a sheet",
        body.id()
    );
    assert!(
        is_positive_target(target),
        "the target of the mass properties is positive, got {target}"
    );
}

/// Raises the precondition of the area: a positive, finite target.
fn check_area_target(target: f64) {
    assert!(
        is_positive_target(target),
        "the target of the area is positive, got {target}"
    );
}

/// True if `target` is a target of an integral: positive and finite. Finite first, so that a NaN fails the
/// precondition here instead of the exact comparison.
pub(crate) fn is_positive_target(target: f64) -> bool {
    target.is_finite()
        && compare_exact(target, 0.0, "a target as given, checked as the precondition") == Ordering::Greater
}

/// The mass properties from the integrals `m` of [`moments`] over the faces `faces` of `world`, which enclose a
/// region with their normals out of it, taken relative to `centre` in units of `size`.
fn from_moments(world: &World, faces: &[FaceId], m: [f64; MOMENTS], centre: Vec3, size: f64) -> MassProperties {
    let volume = m[0];
    let positive = compare_exact(
        volume,
        0.0,
        "a volume against the invariant of faces that enclose a region with their normals out of it: a positive \
         volume",
    ) == Ordering::Greater;
    if !positive {
        // The body of a face, not the faces, names the material of a solid; faces of several bodies (a region two
        // solids share) are named one by one.
        let bodies: Vec<Name> = faces.iter().map(|&f| world.face(f).body().name().clone()).collect();
        let objects = if bodies.iter().all(|b| *b == bodies[0]) {
            vec![bodies[0].clone()]
        } else {
            faces.iter().map(|&f| world.face(f).name().clone()).collect()
        };
        Bug::raise(
            BugKind::Inconsistent,
            Module::Analysis,
            objects,
            format!(
                "faces that enclose a region with their normals out of it enclose a positive volume, {faces:?} \
                 enclose {volume} (in units of their box)"
            ),
        );
    }
    let c = Vec3::new(m[1], m[2], m[3]) * (1.0 / volume);
    // The second moments about the centroid, in units of the box: S − V · c cᵀ.
    let central = |s: f64, a: f64, b: f64| s - volume * a * b;
    let (xx, yy, zz) = (
        central(m[4], c.x, c.x),
        central(m[5], c.y, c.y),
        central(m[6], c.z, c.z),
    );
    let (xy, yz, zx) = (
        central(m[7], c.x, c.y),
        central(m[8], c.y, c.z),
        central(m[9], c.z, c.x),
    );
    let inertia = Mat3::from_rows(
        Vec3::new(yy + zz, -xy, -zx),
        Vec3::new(-xy, zz + xx, -yz),
        Vec3::new(-zx, -yz, xx + yy),
    );
    let size2 = size * size;
    MassProperties {
        volume: volume * size2 * size,
        centroid: centre + c * size,
        inertia: inertia * (size2 * size2 * size),
    }
}

/// See [`crate::AnalysisBodyRef::area`].
pub(crate) fn area(body: BodyRef<'_>, target: f64) -> Result<f64, SolveError> {
    Ok(face_areas(body, target)?.into_iter().map(|(_, area)| area).sum())
}

/// See [`crate::AnalysisBodyRef::face_areas`].
pub(crate) fn face_areas(body: BodyRef<'_>, target: f64) -> Result<Vec<(FaceId, f64)>, SolveError> {
    check_area_target(target);
    Trace::span(Span::MassProperties, Module::Analysis, || {
        let size = extent(body).diagonal();
        let faces = faces_of(body);
        let share = target / faces.len() as f64;
        let parts = per_face(body.world(), &faces, size, |face, region| {
            face_area(face, region, share)
        });
        faces.iter().zip(parts).map(|(&face, area)| Ok((face, area?))).collect()
    })
}

/// The integrands of the volume and the moments at the point `p` of the boundary with the area vector `n` out of
/// the material, by the divergence theorem: V = ∮ p·n / 3, ∫ x dV = ∮ x² n_x / 2, ∫ x² dV = ∮ x³ n_x / 3,
/// ∫ x y dV = ∮ x² y n_x / 2, and so on cyclically.
fn moments(p: Vec3, n: Vec3) -> [f64; MOMENTS] {
    let (x, y, z) = (p.x, p.y, p.z);
    [
        p.dot(n) / 3.0,
        x * x * n.x / 2.0,
        y * y * n.y / 2.0,
        z * z * n.z / 2.0,
        x * x * x * n.x / 3.0,
        y * y * y * n.y / 3.0,
        z * z * z * n.z / 3.0,
        x * x * y * n.x / 2.0,
        y * y * z * n.y / 2.0,
        z * z * x * n.z / 2.0,
    ]
}

/// The integral of `g(point, area vector)` over the faces `faces` of `world`, the area vector out of the material;
/// the boundaries sampled with chords of at most `chord` and turns of at most [`MASS_BOUNDARY_ANGLE`], the target
/// shared equally by the faces.
fn surface_integral<T: Integrand + Send>(
    world: &World,
    faces: &[FaceId],
    chord: f64,
    target: f64,
    g: impl Fn(Vec3, Vec3) -> T + Sync,
) -> Result<T, SolveError> {
    let share = target / faces.len() as f64;
    let parts = per_face(world, faces, chord, |face, region| {
        face_integral(face, region, share, &g)
    });
    parts.into_iter().try_fold(T::ZERO, |sum, part| Ok(sum.plus(part?)))
}

/// The extent of `body` by which its integrals are scaled and its boundaries sampled: the box of points of the body,
/// the points of its edges at the bounds of their spans (their ends and vertices among them), and the conservative box
/// of each face without an edge (a whole sphere or torus). Not a box that surely holds the body: a face that bulges
/// beyond its edges reaches out of it by its bulge, which changes neither the centre nor the scale by more than its
/// share; the integrals hold for any centre and scale, which only keep their digits.
///
/// # Cost
/// An evaluation per span bound of every edge; a box per face without an edge.
pub(crate) fn extent(body: BodyRef<'_>) -> Box3 {
    extent_of(body.edges(), body.faces())
}

/// The extent of [`extent`] for the faces `faces` of `world` and their edges.
///
/// # Cost
/// That of [`extent`] for these faces, and the edges of the faces found once.
fn extent_of_faces(world: &World, faces: &[FaceId]) -> Box3 {
    let (edges, _) = world.edges_and_vertices(faces);
    extent_of(
        edges.into_iter().map(|e| world.edge(e)),
        faces.iter().map(|&f| world.face(f)),
    )
}

/// The box of the points of `edges` at the boundaries of their spans, with the boxes of those of `faces` without
/// loops: the extent of [`extent`] for any set of edges and the faces they bound.
fn extent_of<'w>(edges: impl Iterator<Item = EdgeRef<'w>>, faces: impl Iterator<Item = FaceRef<'w>>) -> Box3 {
    let mut b = Box3::empty();
    for edge in edges {
        let curve = edge.curve();
        for t in curve.spans(edge.t0(), edge.t1()) {
            b = b.union(&Box3::from_point(curve.eval(t)));
        }
    }
    for face in faces {
        if face.loops().next().is_none() {
            b = b.union(&face.space_box());
        }
    }
    b
}

/// The faces of `body`, sorted by ID; a body without faces is a bug.
pub(crate) fn faces_of(body: BodyRef<'_>) -> Vec<FaceId> {
    let mut faces: Vec<FaceId> = body.faces().map(|f| f.id()).collect();
    faces.sort();
    if faces.is_empty() {
        Bug::raise(
            BugKind::Inconsistent,
            Module::Analysis,
            vec![body.name().clone()],
            format!("a valid body has faces, {:?} has none", body.id()),
        );
    }
    faces
}

/// `f` of every face of `faces` (of `world`) with its triangulation for integrals ([`PlaneRegion`], the boundary
/// sampled with chords of at most `chord` and turns of at most [`MASS_BOUNDARY_ANGLE`], finer up to
/// [`MASS_BOUNDARY_REFINEMENTS`] times where `f` fails on it), in parallel, in the order of `faces`.
pub(crate) fn per_face<R: Send>(
    world: &World,
    faces: &[FaceId],
    chord: f64,
    f: impl Fn(FaceRef<'_>, &PlaneRegion<'_>) -> Result<R, SolveError> + Sync,
) -> Vec<Result<R, SolveError>> {
    map_slots(Module::Analysis, faces, |&id| with_region(world.face(id), chord, &f))
}

/// `f` of `face` with its triangulation for integrals, as [`per_face`] makes it for each face: the boundary sampled
/// with chords of at most `chord`, finer up to [`MASS_BOUNDARY_REFINEMENTS`] times where `f` fails on it.
fn with_region<R>(
    face: FaceRef<'_>,
    chord: f64,
    f: &impl Fn(FaceRef<'_>, &PlaneRegion<'_>) -> Result<R, SolveError>,
) -> Result<R, SolveError> {
    let mut angle = MASS_BOUNDARY_ANGLE;
    let mut result = f(face, &PlaneRegion::new(face, MeshQuality::new(chord, angle)));
    for _ in 0..MASS_BOUNDARY_REFINEMENTS {
        if !matches!(result, Err(SolveError::NotConverged)) {
            break;
        }
        angle /= 2.0;
        result = f(face, &PlaneRegion::new(face, MeshQuality::new(chord, angle)));
    }
    result
}

/// See [`crate::AnalysisFaceRef::area`].
pub(crate) fn single_face_area(face: FaceRef<'_>) -> Result<f64, SolveError> {
    let size = extent_of(face.edges(), std::iter::once(face)).diagonal();
    with_region(face, size, &|face, region| {
        face_area(face, region, MEASURE_ACCURACY * size * size)
    })
}

/// See [`crate::AnalysisFaceRef::area_centroid`]. The place of a point is integrated from the centre of the box of
/// the face in units of its diagonal, so that the area and the three moments are numbers of one unit (mm²) and meet
/// one target.
pub(crate) fn single_face_centroid(face: FaceRef<'_>) -> Result<(f64, Vec3), SolveError> {
    let extent = extent_of(face.edges(), std::iter::once(face));
    let (size, centre) = (extent.diagonal(), extent.center());
    let target = QuadratureTarget::absolute(MEASURE_ACCURACY * size * size);
    with_region(face, size, &|face, region| {
        let surface = face.surface();
        let [area, x, y, z] = face_density_integral(face, region, target, &|uv: Vec2| {
            let density = surface.area_density(uv.x, uv.y);
            let from = (surface.eval(uv.x, uv.y) - centre) * (density / size);
            [density, from.x, from.y, from.z]
        })?;
        Ok((area, centre + Vec3::new(x, y, z) * (size / area)))
    })
}

/// The integral of `g` over one face: its triangles and the corrections of its sides on lanes (see the module
/// documentation), the target shared equally by them.
fn face_integral<T: Integrand>(
    face: FaceRef<'_>,
    region: &PlaneRegion<'_>,
    target: f64,
    g: &impl Fn(Vec3, Vec3) -> T,
) -> Result<T, SolveError> {
    let surface = face.surface();
    let sign = face.facing().normal_sign();
    face_density_integral(face, region, QuadratureTarget::absolute(target), &|uv: Vec2| {
        let d = surface.derivatives(uv.x, uv.y, 1);
        g(d.at(0, 0), d.at(1, 0).cross(d.at(0, 1)) * sign)
    })
}

/// The area of one face: the integral of [`SurfaceEval::area_density`], which stays smooth where the triangles of the
/// face reach into a fold of its surface.
fn face_area(face: FaceRef<'_>, region: &PlaneRegion<'_>, target: f64) -> Result<f64, SolveError> {
    let surface = face.surface();
    face_density_integral(face, region, QuadratureTarget::absolute(target), &|uv: Vec2| {
        surface.area_density(uv.x, uv.y)
    })
}

/// The joints of `surface` of every order strictly inside `region` (farther than the parameter resolution from its
/// rim), as the index of the parameter constant on each and its value: the lines across which a derivative of the
/// surface may jump, and with it the density of an integral or a derivative of it ([`EVERY_JOINT_ORDER`]). For the
/// region between a side of a face and its curve: a knot of a fitted surface, a joint of an offset or of a loft.
///
/// # Cost
/// That of [`Surface::joints_in`]; an allocation of the lines.
fn joints_inside(surface: &Surface, region: Box2) -> Vec<(usize, f64)> {
    // A line along the rim of the region is crossed by nothing in it, e.g. that of a side along a seam.
    surface
        .joints_in(region, EVERY_JOINT_ORDER)
        .iter()
        .filter(|line| line.is_inside(region))
        .map(|line| (line.across(), line.at))
        .collect()
}

/// The parameters of `pcurve` in (`lo`, `hi`), not within the parameter resolution of either end, at which the curve,
/// shifted by `shift`, crosses or touches one of the lines `lines` ([`joints_inside`]), or begins or ends to run along
/// one: where the end on the curve of a column between a side and its curve passes a line, beyond which the column
/// has one cell more or fewer. Unsorted. `curve` is the box of the curve over the range.
///
/// # Errors
/// [`SolveError::NotConverged`] where the intersection of the curve with a line fails.
///
/// # Cost
/// One intersection of the curve with a line per line ([`GeometricAlgorithmsPCurve::intersect_pcurve`]); none and no
/// allocation without lines.
fn curve_crossings(
    pcurve: &PCurve,
    (lo, hi): (f64, f64),
    curve: Box2,
    shift: Vec2,
    lines: &[(usize, f64)],
) -> Result<Vec<f64>, SolveError> {
    let inside =
        |t: f64| compare_parameters(t, lo) == Comparison::Greater && compare_parameters(t, hi) == Comparison::Less;
    let mut out = Vec::new();
    for &(k, value) in lines {
        // The line in the coordinates of the curve, run by the coordinate along it, over the box of the curve widened
        // by the tolerance: a curve straight across it has a box without width along it.
        let at = value - shift.component(k);
        let (origin, along) = if k == 0 {
            (Vec2::new(at, 0.0), Vec2::new(0.0, 1.0))
        } else {
            (Vec2::new(0.0, at), Vec2::new(1.0, 0.0))
        };
        let tol = parameter_resolution_at(at);
        let other = 1 - k;
        let line = PCurve::Line2(Line2::new(origin, along));
        let (from, to) = (curve.min.component(other) - tol, curve.max.component(other) + tol);
        let meets = line
            .intersect_pcurve(pcurve, from, to, lo, hi, tol)
            .map_err(|_| SolveError::NotConverged)?;
        out.extend(meets.points.iter().map(|p| p.s).filter(|&t| inside(t)));
        out.extend(meets.overlaps.iter().flat_map(|o| [o.s0, o.s1]).filter(|&t| inside(t)));
    }
    Ok(out)
}

/// The bounds of the cells of a column between chord and curve, which runs from `line` by `across`, between the
/// lines `lines` it crosses ([`joints_inside`]), as shares of it, written to `bounds`: 0, the share of the column up to
/// each line, ascending (a line the column does not cross at 0 or at 1, those of earlier lines first on a tie), and 1.
/// Cell i lies between bounds i and i + 1; it is empty where the column does not cross a line.
///
/// # Cost
/// O(L log L) for L lines; no allocation beyond the growth of `bounds`.
fn column_bounds(lines: &[(usize, f64)], line: Vec2, across: Vec2, bounds: &mut Vec<f64>) {
    let share = |&(k, value): &(usize, f64)| {
        let way = across.component(k);
        if compare_exact(way, 0.0, "a way across a line: none where the column runs along it") == Ordering::Equal {
            return 1.0;
        }
        clamp_exact(
            (value - line.component(k)) / way,
            0.0,
            1.0,
            "the share of a column up to a line, held to the column",
        )
    };
    bounds.clear();
    bounds.push(0.0);
    bounds.extend(lines.iter().map(share));
    // Stable: on a tie the earlier line stays first.
    bounds[1..].sort_by(|a, b| compare_exact(*a, *b, "shares of a column, put in order"));
    bounds.push(1.0);
}

/// The integral over one face of `at`, a density per area of the parameter plane at (u, v) (e.g. g(S, S_u × S_v)
/// for an integral over the area of the face), as [`face_integral`] takes it: its triangles and the corrections of
/// its sides on lanes, the absolute part of the target shared equally by them ([`QuadratureTarget::share`]). The
/// integral of another quantity of the surface than the point and the area vector (the curvature, from the second
/// derivatives) needs the same region and sides.
///
/// # Errors
/// [`SolveError::NotConverged`] where a triangle or a side does not reach its share of the target, or where the
/// places at which the curve of a side crosses a joint of the surface are not found.
///
/// # Cost
/// The quadrature of each triangle in its parts in the span areas; per side the joints of the surface over its box,
/// an intersection of its curve with each, and the quadrature of its strips.
pub(crate) fn face_density_integral<T: Integrand>(
    face: FaceRef<'_>,
    region: &PlaneRegion<'_>,
    target: QuadratureTarget,
    at: &impl Fn(Vec2) -> T,
) -> Result<T, SolveError> {
    let surface = face.surface();
    let sides = region.lane_sides();
    let share = target.share(1.0 / (region.triangle_count() + sides.len()) as f64);
    let mut sum = T::ZERO;
    for [a, b, c] in region.triangles() {
        // A surface is smooth within its span areas, not across them (a fitted one has knots, where a derivative
        // jumps): each triangle is integrated in its parts in the span areas, on each of which the rule converges,
        // as the sides below are in the strips between the spans of their curves.
        let (us, vs) = surface.spans(Box2::from_points([a, b, c]));
        sum = sum.plus(Quadrature::integrate_triangle_in_cells(
            |u, v| at(Vec2::new(u, v)),
            a,
            b,
            c,
            &us,
            &vs,
            share,
        )?);
    }
    for side in &sides {
        let pcurve = side.lane.pcurve();
        let (t0, dt) = (side.t.0, side.t.1 - side.t.0);
        let (start, chord) = (side.uv.0, side.uv.1 - side.uv.0);
        // The rule for rectangles runs through its nodes column by column: the curve at τ is evaluated once per
        // column, not once per node (7 or 15 times fewer evaluations of a fitted curve), with the same values.
        let mut column: Option<(f64, Vec2, Vec2, Vec2)> = None;
        let (lo, hi) = (
            smaller_exact(
                side.t.0,
                side.t.1,
                "the ends of a side on one curve, ordered as given; a tie changes nothing",
            ),
            larger_exact(
                side.t.0,
                side.t.1,
                "the ends of a side on one curve, ordered as given; a tie changes nothing",
            ),
        );
        let curve = pcurve.bounding_box(lo, hi);
        // Across a joint of the surface the density or a derivative of it may jump: a column between chord and curve
        // is integrated in its cells between the joints, whose bounds are where the column crosses them.
        let region = Box2::from_points([side.uv.0, side.uv.1, curve.min + side.shift, curve.max + side.shift]);
        let lines = joints_inside(surface, region);
        let mut bounds = Vec::with_capacity(lines.len() + 2);
        let mut between = |tau: f64, sigma: f64, cell: usize| {
            let (line, across, tangent) = match column {
                Some((at_tau, line, across, tangent))
                    if compare_exact(
                        at_tau,
                        tau,
                        "nodes of one rule, run column by column: an equal node is the same column",
                    ) == Ordering::Equal =>
                {
                    (line, across, tangent)
                }
                _ => {
                    let d = pcurve.derivatives(t0 + tau * dt, 1);
                    let line = start + chord * tau;
                    let (across, tangent) = (d.at(0) + side.shift - line, d.at(1) * dt);
                    column = Some((tau, line, across, tangent));
                    column_bounds(&lines, line, across, &mut bounds);
                    (line, across, tangent)
                }
            };
            let (from, to) = (bounds[cell], bounds[cell + 1]);
            if compare_exact(
                from,
                to,
                "the bounds of a cell: equal where the column does not cross its line",
            ) == Ordering::Equal
            {
                return T::ZERO;
            }
            let s = from + (to - from) * sigma;
            let along = chord + (tangent - chord) * s;
            at(line + across * s).times(across.cross(along) * (to - from))
        };
        // The strips of the side are those over which every column lies in the same cells and the curve is smooth:
        // between the spans of the curve of the lane (a fitted one has spans of its own inside a side, where a
        // derivative jumps), and where an end of a column passes a joint, on the curve or on the chord. The rule
        // converges on each.
        let mut taus: Vec<f64> = pcurve.spans(lo, hi).into_iter().map(|t| (t - t0) / dt).collect();
        let crossings = curve_crossings(pcurve, (lo, hi), curve, side.shift, &lines)?;
        taus.extend(crossings.into_iter().map(|t| (t - t0) / dt));
        // Where the chord crosses a joint, beyond which it runs on the other side of it.
        taus.extend(lines.iter().filter_map(|&(k, value)| {
            let (way, gap) = (chord.component(k), value - start.component(k));
            // Between the ends: the way to the line has the direction of the chord and is shorter.
            let inside = compare_exact(
                gap * way,
                0.0,
                "the way to a line along a chord against the chord: a line at its start bounds no strip",
            ) == Ordering::Greater
                && compare_exact(
                    gap.abs(),
                    way.abs(),
                    "the way to a line along a chord against the chord: a line at its end bounds no strip",
                ) == Ordering::Less;
            inside.then(|| gap / way)
        }));
        taus.sort_by(|a, b| {
            compare_exact(
                *a,
                *b,
                "bounds of the spans of one curve, sorted exactly: a tolerance would not be transitive",
            )
        });
        taus.dedup_by(|a, b| {
            compare_exact(*a, *b, "bounds of strips: an equal one bounds no strip of its own") == Ordering::Equal
        });
        let strips = (taus.len() - 1).max(1);
        for w in taus.windows(2) {
            let strip = Box2::new(Vec2::new(w[0], 0.0), Vec2::new(w[1], 1.0));
            // The cells of a column at one node together: a cell that the column passes on its way changes its
            // place in their order, not their sum.
            sum = sum.plus(Quadrature::integrate_2d(
                |tau, sigma| (0..=lines.len()).fold(T::ZERO, |all, cell| all.plus(between(tau, sigma, cell))),
                strip,
                share.share(1.0 / strips as f64),
            )?);
        }
    }
    Ok(sum)
}
