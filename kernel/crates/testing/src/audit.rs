//! The audit of a part of the library: whether it has the shape of its reference, not only its figures.
//!
//! The comparison of the library ([`crate::build`]) looks at volume, area and centroid with tolerances from the
//! distance of the shapes: they cannot tell a chamfer from a round of the same small width, or a chamfer with its legs
//! swapped, because such a difference moves the figures by less than the tolerances a large part earns. The audit
//! measures the shape itself, with two rules:
//!
//! 1. **The distance of the shapes in both directions.** Points on the faces of one side (the points of a coarse mesh
//!    and points inside its triangles, all on the exact surfaces, so the error of the chords does not count), each
//!    measured to the nearest face of the other side ([`pm_face_algorithms::FaceIndex::distance`]). The largest must
//!    stay within [`AUDIT_DISTANCE`]. Every face of either side gets its own points, so a narrow face is not outvoted
//!    by the large ones next to it.
//! 2. **The area per kind of surface** ([`SurfaceKind`]): a chamfer is a plane where a round is a cylinder. Adding up
//!    per kind makes it robust against faces split differently. Where a side holds a surface of another kind (a
//!    B-spline in the reference, a blend surface in the part), the kinds say nothing, as the same shape may be one kind
//!    here and another there, and only rule 1 counts.
//!
//! Solids are compared as one shape, not in pairs: rule 1 does not need the pairs, and the count of solids is already
//! the business of the comparison.

use pm_font::FontSource;
use std::collections::BTreeMap;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::Path;
use std::time::Instant;

use pm_analysis::prelude::*;
use pm_analysis::{FaceMesh, MeshQuality, Tessellation};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, FaceIndex};
use pm_geometry::Surface;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MAX_LOCAL_TOL, MIN_FEATURE_FACTOR, Vec2, Vec3, classify, compare_exact,
    larger_exact, largest_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, FaceId, FaceRef, World};
use serde::{Deserialize, Serialize};

use crate::SketchSources;
use crate::library::{BuildStage, Compared, Measured, area_tolerance, compared, panic_text, unrepeated};
use crate::runner::MASS_TARGET;

/// The largest distance of a point on one shape from the other shape at which the two still are the same shape:
/// the minimum size of features at the largest local tolerance, `MIN_FEATURE_FACTOR` · `MAX_LOCAL_TOL` = 10⁻² mm, the
/// same bound the import allows the exporter's approximation of an intersection curve (edges of a reference may lie
/// that far from where its surfaces meet).
///
/// It must separate a chamfer from a round of the same width from 0.1 mm on: chord against arc at a right angle, the
/// sagitta 0.293 · 0.1 mm = 0.029 mm, and at a third of the way across, where the first inner point of a thin triangle
/// lies, 0.026 mm. So the margin to what it must find is a factor of 2.6.
///
/// Calibrated on the 5,005 parts of a run of 10,000 of the library that are `Correct` before chamfers exist, by the
/// larger of the two directed distances per part: median 6.2 · 10⁻¹⁴ mm, 95 % below 1.4 · 10⁻⁷ mm, 99 % below
/// 3.8 · 10⁻⁴ mm, 99.5 % below 3.0 · 10⁻³ mm. Then a gap: the largest value of the rounding and the exports is
/// 7.2 · 10⁻³ mm (part 00006870), the next 3.3 · 10⁻² mm (part 00431181). The 17 parts above the gap differ locally,
/// mostly at the end of a round or a corner of rounds. 10⁻² mm lies in the gap.
pub const AUDIT_DISTANCE: f64 = MIN_FEATURE_FACTOR * MAX_LOCAL_TOL;

/// The largest deviation of the mesh that places the points, relative to the diagonal of the box of the part: a
/// hundredth. It only decides how densely the points lie along a face, which each face gets anyway; the points lie on
/// the surfaces whatever the mesh deviates by.
const SAMPLE_CHORD: f64 = 1e-2;

/// The largest turn of the mesh that places the points, in radians: about 30°, so that a quarter round has at least
/// three facets, and with them points at its middle.
const SAMPLE_ANGLE: f64 = 0.5;

/// The most points a face gets among the points of its mesh, and as many among the points inside its triangles. A
/// difference over a face is a smooth function of the place, so 32 points spread over it find what a thousand would;
/// it bounds the cost of faces that a fine mesh is needed for (long curved rims, B-splines).
const SAMPLES_PER_FACE: usize = 32;

/// The distance from the other shape at which a point counts as lying on it, and no further face is asked: the linear
/// resolution, below which two points are one. Far below [`AUDIT_DISTANCE`], so that it decides nothing, and it saves the
/// most expensive projections: onto the faces next to the one a point lies on, around a B-spline surface.
const SETTLED_DISTANCE: f64 = LINEAR_RESOLUTION;

/// A kind of surface, as rule 2 of the audit adds up the areas.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum SurfaceKind {
    /// A plane.
    Plane,
    /// A cylinder.
    Cylinder,
    /// A cone.
    Cone,
    /// A sphere.
    Sphere,
    /// A torus of any kind.
    Torus,
    /// Any other: a B-spline, an extrusion, a sweep, a blend surface, an offset surface, a straight surface.
    Other,
}

impl SurfaceKind {
    /// The kind of `surface` for a face of the diagonal `size`. A cone that stays within [`AUDIT_DISTANCE`] of a cylinder
    /// over that size (half angle · size) counts as a cylinder: the same shape to the audit. Measured: part 00834378
    /// revolves lines off the axis direction by 2.7 · 10⁻⁶ rad by the rounding of its program, which we build as cones
    /// and the reference holds as cylinders, 2.5 · 10⁻⁵ mm from each other.
    pub fn of(surface: &Surface, size: f64) -> SurfaceKind {
        match surface {
            Surface::Plane(_) => SurfaceKind::Plane,
            Surface::Cylinder(_) => SurfaceKind::Cylinder,
            Surface::Cone(cone) => match classify(cone.half_angle() * size, AUDIT_DISTANCE) {
                Comparison::Less | Comparison::Within => SurfaceKind::Cylinder,
                Comparison::Greater => SurfaceKind::Cone,
            },
            Surface::Sphere(_) => SurfaceKind::Sphere,
            Surface::Torus(_) => SurfaceKind::Torus,
            Surface::Nurbs(_)
            | Surface::Extrusion(_)
            | Surface::Sweep(_)
            | Surface::Blend(_)
            | Surface::Loft(_)
            | Surface::GuidedLoft(_)
            | Surface::Offset(_)
            | Surface::Straight(_) => SurfaceKind::Other,
        }
    }
}

/// How far the points of one shape lie from the other.
///
/// Invariant: `distance` ≥ 0 is the largest over `samples` points, and `at` the point with it. Established by
/// [`directed_distance`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DirectedDistance {
    /// The largest distance, in mm.
    pub distance: f64,
    /// The point with it.
    pub at: [f64; 3],
    /// The number of points.
    pub samples: usize,
}

/// What the audit measured of two shapes.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ShapeAudit {
    /// From the part to the reference: finds what the part has too much of.
    pub ours_to_reference: DirectedDistance,
    /// From the reference to the part: finds what the part lacks.
    pub reference_to_ours: DirectedDistance,
    /// The area per kind of surface, of the part and of the reference.
    pub areas: BTreeMap<SurfaceKind, [f64; 2]>,
    /// The tolerance of the area per kind: of the area of the kind in the reference and the area sensitivity of the
    /// part ([`area_tolerance`]). In the order of `areas`.
    pub area_tolerances: BTreeMap<SurfaceKind, f64>,
}

impl ShapeAudit {
    /// The reason the shapes are not the same, by [`AUDIT_DISTANCE`] and the areas; the first of: the distance from
    /// the part, the distance from the reference, the area per kind. Empty if they are.
    pub fn difference(&self) -> Option<String> {
        let beyond = |name: &str, d: &DirectedDistance| match classify(d.distance, AUDIT_DISTANCE) {
            Comparison::Greater => Some(format!("{name} {} mm at {:?}", d.distance, d.at)),
            Comparison::Less | Comparison::Within => None,
        };
        beyond("our shape lies off the reference by", &self.ours_to_reference)
            .or_else(|| beyond("the reference lies off our shape by", &self.reference_to_ours))
            .or_else(|| self.kind_difference())
    }

    /// The reason the areas per kind differ; none where a side holds a surface of another kind.
    fn kind_difference(&self) -> Option<String> {
        if self.areas.contains_key(&SurfaceKind::Other) {
            return None;
        }
        self.areas.iter().find_map(|(kind, &[ours, theirs])| {
            let tolerance = self.area_tolerances[kind];
            match classify((ours - theirs).abs(), tolerance) {
                Comparison::Greater => Some(format!(
                    "the area of {kind:?} is {ours} instead of {theirs} (tolerance {tolerance})"
                )),
                Comparison::Less | Comparison::Within => None,
            }
        })
    }
}

/// The faces of `bodies` with an index over them.
fn faces_of(world: &World, bodies: &[BodyId]) -> (Vec<FaceId>, FaceIndex) {
    let faces: Vec<FaceId> = bodies
        .iter()
        .flat_map(|&b| world.body(b).faces().map(|f| f.id()))
        .collect();
    let index = FaceIndex::of_faces(world, faces.clone());
    (faces, index)
}

/// The points of a face: up to [`SAMPLES_PER_FACE`] of its mesh, as many inside the triangles (their centres and the
/// middles of their sides, in the parameter plane, so on the exact surface), and its inner point. A point in a triangle
/// counts only where it lies in the face: the triangles of a face reach beyond its boundary by the chords of a curved
/// edge, and the middle of such a chord lies in a hole by its sagitta, which would read as a difference of the shapes.
fn face_samples(face: FaceRef<'_>, mesh: &FaceMesh) -> Vec<Vec3> {
    let mut inner: Vec<Vec2> = Vec::with_capacity(mesh.triangles.len() * 4 / 3);
    for t in mesh.triangles.as_chunks::<3>().0 {
        let [a, b, c] = [t[0], t[1], t[2]].map(|i| mesh.uvs[i as usize]);
        let middle = |p: Vec2, q: Vec2| (p + q) * (1.0 / 2.0);
        inner.extend([middle(a, b), middle(b, c), middle(c, a), (a + b + c) * (1.0 / 3.0)]);
    }
    let mut samples = spread(&mesh.points);
    // Only those taken are classified: a classification walks the lanes of the face, and large faces have many.
    samples.extend(
        spread(&inner)
            .into_iter()
            .filter(|&uv| face.try_classify(uv) == Some(Containment::Inside))
            .map(|uv| face.point(uv)),
    );
    samples.push(face.point(face.inner_point()));
    samples
}

/// At most [`SAMPLES_PER_FACE`] of `items`, spread evenly.
fn spread<T: Copy>(items: &[T]) -> Vec<T> {
    let taken = items.len().min(SAMPLES_PER_FACE);
    (0..taken).map(|i| items[i * items.len() / taken]).collect()
}

/// How far the points of the faces `from` of `world` lie from the faces of `index` in `other`.
///
/// # Preconditions
/// `from` is not empty; `index` has faces.
///
/// # Cost
/// A mesh of every face of `world`, and at most 2 · [`SAMPLES_PER_FACE`] + 1 distances per face.
fn directed_distance(world: &World, from: &[FaceId], other: &World, index: &FaceIndex, size: f64) -> DirectedDistance {
    let meshes = Tessellation::new(world, MeshQuality::new(SAMPLE_CHORD * size, SAMPLE_ANGLE));
    let mut worst = DirectedDistance {
        distance: 0.0,
        at: [0.0; 3],
        samples: 0,
    };
    for &f in from {
        let face = world.face(f);
        let mesh = meshes
            .face(f)
            .expect("the tessellation of a world has every face of it");
        for p in face_samples(face, mesh) {
            let (distance, _) = index.distance(other, p, SETTLED_DISTANCE);
            worst.samples += 1;
            let farther = compare_exact(
                distance,
                worst.distance,
                "measured distances, of which the largest is reported; a tie keeps the first",
            );
            if farther == std::cmp::Ordering::Greater {
                worst.distance = distance;
                worst.at = [p.x, p.y, p.z];
            }
        }
    }
    worst
}

/// The area per kind of the faces of `bodies`, each to `MASS_TARGET` · L², L the diagonal of its body as the comparison
/// measures it.
///
/// # Errors
/// A text for the developer if an area does not converge.
fn areas_by_kind(world: &World, bodies: &[BodyId], sizes: &[f64]) -> Result<BTreeMap<SurfaceKind, f64>, String> {
    let mut areas: BTreeMap<SurfaceKind, f64> = BTreeMap::new();
    for (&b, &size) in bodies.iter().zip(sizes) {
        let measured = world
            .body(b)
            .face_areas(MASS_TARGET * size * size)
            .map_err(|e| format!("an area does not converge: {e:?}"))?;
        for (f, area) in measured {
            let face = world.face(f);
            let kind = SurfaceKind::of(face.surface(), face.space_box().diagonal());
            *areas.entry(kind).or_default() += area;
        }
    }
    Ok(areas)
}

/// The diagonal of the box of a measured solid.
fn diagonal(m: &Measured) -> f64 {
    Vec3::from(m.figures.max).dist(Vec3::from(m.figures.min))
}

/// A side of the audit: the solids of a world with their measurements.
pub(crate) struct AuditedShape<'a> {
    /// The world.
    pub(crate) world: &'a World,
    /// The solids.
    pub(crate) bodies: &'a [BodyId],
    /// Their measurements, in the same order.
    pub(crate) measured: &'a [&'a Measured],
}

/// Measures the two shapes, the part `ours` and the `reference`. `started` is told at every stage that begins.
///
/// # Preconditions
/// Both sides have a solid, and their bodies are valid.
///
/// # Errors
/// A text for the developer if an area does not converge.
///
/// # Cost
/// A mesh of both worlds, up to 2 · [`SAMPLES_PER_FACE`] + 1 distances per face, and the area of every face.
pub(crate) fn audit_shapes(
    ours: &AuditedShape<'_>,
    reference: &AuditedShape<'_>,
    started: &mut dyn FnMut(BuildStage),
) -> Result<ShapeAudit, String> {
    let (our_faces, our_index) = faces_of(ours.world, ours.bodies);
    let (their_faces, their_index) = faces_of(reference.world, reference.bodies);
    let size = largest_exact(
        ours.measured.iter().chain(reference.measured).map(|m| diagonal(m)),
        0.0,
        "diagonals of boxes, the largest of which scales the mesh; a tie changes nothing",
    );
    started(BuildStage::Audit);
    let ours_to_reference = directed_distance(ours.world, &our_faces, reference.world, &their_index, size);
    started(BuildStage::Audit);
    let reference_to_ours = directed_distance(reference.world, &their_faces, ours.world, &our_index, size);
    started(BuildStage::Audit);
    let sizes = |side: &AuditedShape<'_>| side.measured.iter().map(|m| diagonal(m)).collect::<Vec<f64>>();
    let our_areas = areas_by_kind(ours.world, ours.bodies, &sizes(ours))?;
    let their_areas = areas_by_kind(reference.world, reference.bodies, &sizes(reference))?;
    let sensitivity: f64 = ours.measured.iter().map(|m| m.sensitivity).sum();
    let mut areas: BTreeMap<SurfaceKind, [f64; 2]> = BTreeMap::new();
    for (&kind, &area) in &our_areas {
        areas.entry(kind).or_default()[0] = area;
    }
    for (&kind, &area) in &their_areas {
        areas.entry(kind).or_default()[1] = area;
    }
    let area_tolerances = areas
        .iter()
        .map(|(&kind, &[_, theirs])| (kind, area_tolerance(theirs, sensitivity)))
        .collect();
    Ok(ShapeAudit {
        ours_to_reference,
        reference_to_ours,
        areas,
        area_tolerances,
    })
}

/// The audit of one part of the library.
///
/// Invariant: `ok` exactly when `reason` is empty. Established by [`audit`] and [`LibraryAudit::failed`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LibraryAudit {
    /// The id of the part in the data set.
    pub id: String,
    /// The part has been built, its reference read, and the shapes are the same.
    pub ok: bool,
    /// Why not; empty if `ok`.
    pub reason: String,
    /// How the comparison of the library judged the part ([`crate::LibraryOutcome::kind`]).
    pub outcome: String,
    /// What was measured, for a part built whose reference could be read and whose shapes could be measured.
    pub shape: Option<ShapeAudit>,
    /// The time of the build, the comparison and the audit, in milliseconds. Not part of the judgement.
    pub time: f64,
}

impl LibraryAudit {
    /// The audit of a part that could not be audited.
    pub fn failed(id: &str, outcome: &str, reason: String) -> LibraryAudit {
        LibraryAudit {
            id: id.to_string(),
            ok: false,
            reason,
            outcome: outcome.to_string(),
            shape: None,
            time: 0.0,
        }
    }
}

/// The outcome and the measurements of a part built, or how it failed.
fn audited(compared: &Compared, started: &mut dyn FnMut(BuildStage)) -> Result<ShapeAudit, String> {
    let state = compared.translation.part.current();
    let kept = unrepeated(&compared.theirs, compared.ours.len());
    let reference_bodies: Vec<BodyId> = kept.iter().map(|&i| compared.reference_bodies[i]).collect();
    let reference_measured: Vec<&Measured> = kept.iter().map(|&i| &compared.theirs[i]).collect();
    let ours_measured: Vec<&Measured> = compared.ours.iter().collect();
    audit_shapes(
        &AuditedShape {
            world: state.world(),
            bodies: state.bodies(),
            measured: &ours_measured,
        },
        &AuditedShape {
            world: &compared.reference,
            bodies: &reference_bodies,
            measured: &reference_measured,
        },
        started,
    )
}

/// Builds the part `id` from `program`, compares it with `reference` as [`crate::build`] does and audits its shape;
/// panics are caught and become the reason. `started` gets every stage when it begins.
///
/// # Preconditions
/// As for [`crate::build`].
///
/// # Cost
/// As for [`crate::build`], and that of [`audit_shapes`].
pub fn audit(
    id: &str,
    program: &str,
    sketches: Option<&SketchSources>,
    reference: &[u8],
    bugs: &Path,
    fonts: &dyn FontSource,
    started: &mut dyn FnMut(BuildStage),
) -> LibraryAudit {
    let start = Instant::now();
    let mut result = match catch_unwind(AssertUnwindSafe(|| {
        compared(id, program, sketches, reference, bugs, fonts, started)
    })) {
        Ok(Ok(part)) => {
            let outcome = part.outcome().kind().to_string();
            match catch_unwind(AssertUnwindSafe(|| audited(&part, started))) {
                Ok(Ok(shape)) => {
                    let reason = shape.difference().unwrap_or_default();
                    LibraryAudit {
                        id: id.to_string(),
                        ok: reason.is_empty(),
                        reason,
                        outcome,
                        shape: Some(shape),
                        time: 0.0,
                    }
                }
                Ok(Err(reason)) => LibraryAudit::failed(id, &outcome, reason),
                Err(panic) => LibraryAudit::failed(
                    id,
                    &outcome,
                    format!("the audit panics: {}", panic_text(panic.as_ref())),
                ),
            }
        }
        Ok(Err(outcome)) => LibraryAudit::failed(id, outcome.kind(), format!("not audited: {}", outcome.kind())),
        Err(panic) => LibraryAudit::failed(id, "Crash", format!("the build panics: {}", panic_text(panic.as_ref()))),
    };
    result.time = start.elapsed().as_secs_f64() * crate::library::MILLIS_PER_SECOND;
    result
}

/// The most reasons the report lists.
const REPORT_REASONS: usize = 20;

/// The upper ends of the classes of the distances in the report, in mm: decades around [`AUDIT_DISTANCE`], with the
/// bound that a chamfer of 0.1 mm must exceed.
const REPORT_CLASSES: [f64; 7] = [1e-6, 1e-5, 1e-4, 1e-3, AUDIT_DISTANCE, 0.1, 1.0];

/// The report of an audit: the counts, the distribution of the larger of the two directed distances over the parts
/// measured, per outcome, and the most frequent reasons.
pub fn audit_report(audits: &[LibraryAudit]) -> String {
    let mut text = String::new();
    let passed = audits.iter().filter(|a| a.ok).count();
    text.push_str(&format!("# Audit\n\n{} parts, {passed} pass.\n\n", audits.len()));
    let mut by_outcome: BTreeMap<&str, Vec<f64>> = BTreeMap::new();
    for a in audits {
        let values = by_outcome.entry(a.outcome.as_str()).or_default();
        if let Some(shape) = &a.shape {
            values.push(larger_exact(
                shape.ours_to_reference.distance,
                shape.reference_to_ours.distance,
                "the larger of the two directions, which the report counts; a tie changes nothing",
            ));
        }
    }
    text.push_str("| Outcome | Parts measured | ");
    for class in REPORT_CLASSES {
        text.push_str(&format!("<= {class} | "));
    }
    text.push_str("above | Median | Largest |\n|---|---|");
    text.push_str(&"---|".repeat(REPORT_CLASSES.len() + 3));
    text.push('\n');
    for (outcome, values) in &mut by_outcome {
        values.sort_by(|a, b| compare_exact(*a, *b, "distances sorted for their quantiles, a tie changes nothing"));
        let mut counts = [0usize; REPORT_CLASSES.len() + 1];
        for &v in values.iter() {
            let class = REPORT_CLASSES
                .iter()
                .position(|&end| {
                    compare_exact(
                        v,
                        end,
                        "a distance against the end of its class in a report: only counts",
                    ) != std::cmp::Ordering::Greater
                })
                .unwrap_or(REPORT_CLASSES.len());
            counts[class] += 1;
        }
        let quantile = |values: &[f64], i: usize| values.get(i).map_or(String::new(), |v| format!("{v:.3e}"));
        text.push_str(&format!("| {outcome} | {} | ", values.len()));
        for c in counts {
            text.push_str(&format!("{c} | "));
        }
        text.push_str(&format!(
            "{} | {} |\n",
            quantile(values, values.len() / 2),
            quantile(values, values.len().wrapping_sub(1))
        ));
    }
    let mut reasons: BTreeMap<String, (usize, &str)> = BTreeMap::new();
    for a in audits.iter().filter(|a| !a.ok) {
        let group: String = a.reason.chars().take_while(|c| !c.is_ascii_digit()).collect();
        let entry = reasons.entry(group).or_insert((0, a.id.as_str()));
        entry.0 += 1;
    }
    let mut reasons: Vec<(String, (usize, &str))> = reasons.into_iter().collect();
    reasons.sort_by(|a, b| b.1.0.cmp(&a.1.0).then_with(|| a.0.cmp(&b.0)));
    text.push_str("\n## Reasons\n\n| Parts | Reason | Example |\n|---|---|---|\n");
    for (reason, (count, example)) in reasons.into_iter().take(REPORT_REASONS) {
        text.push_str(&format!("| {count} | {reason} | {example} |\n"));
    }
    text
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_1_SQRT_2;

    use pm_geometry::{Circle, Cone, Curve, Cylinder, Frame, Line, Plane};
    use pm_operations::prelude::*;
    use pm_operations::{BoundaryEdge, BoundaryFace, BoundarySolid, BoundarySpec};
    use pm_topology::{Direction, Facing};

    use super::*;
    use crate::library::tests::{BOX, block, directory};
    use crate::library::{figure_difference, measured, reference_name};

    /// The side of a square that the profiles of these tests cut at a corner, and the height of the prism, in mm.
    const SIDE: f64 = 10.0;

    /// A piece of a profile, up to the point it ends at.
    #[derive(Clone, Copy)]
    enum Piece {
        /// A straight line.
        Line(Vec2),
        /// A counterclockwise arc about a centre.
        Arc(Vec2, Vec2),
    }

    /// A prism of height [`SIDE`] over a closed counterclockwise profile from `start` through `pieces`, built from
    /// its boundary: a plane per line, a cylinder per arc, a plane at the bottom and at the top.
    fn prism(world: &mut World, start: Vec2, pieces: &[Piece]) -> BodyId {
        let n = pieces.len();
        let at = |i: usize| match pieces[(i + n - 1) % n] {
            Piece::Line(p) | Piece::Arc(p, _) => p,
        };
        assert!((at(0) - start).length() < 1e-12, "the profile closes at its start");
        let lifted = |p: Vec2, z: f64| Vec3::new(p.x, p.y, z);
        let frame = |origin: Vec3| Frame::new(origin, Vec3::Z, Vec3::X).expect("not parallel");
        let mut vertices = Vec::new();
        for z in [0.0, SIDE] {
            vertices.extend((0..n).map(|i| lifted(at(i), z)));
        }
        let curve = |i: usize, z: f64| match pieces[i] {
            Piece::Line(end) => {
                let from = at(i);
                let d = (end - from) * (1.0 / (end - from).length());
                Curve::Line(Line::new(lifted(from, z), Vec3::new(d.x, d.y, 0.0)))
            }
            Piece::Arc(end, centre) => Curve::Circle(Circle::new(frame(lifted(centre, z)), (end - centre).length())),
        };
        let mut edges = Vec::new();
        for (level, z) in [0.0, SIDE].into_iter().enumerate() {
            for i in 0..n {
                edges.push(BoundaryEdge {
                    curve: curve(i, z),
                    start: level * n + i,
                    end: level * n + (i + 1) % n,
                });
            }
        }
        for i in 0..n {
            edges.push(BoundaryEdge {
                curve: Curve::Line(Line::new(lifted(at(i), 0.0), Vec3::Z)),
                start: i,
                end: n + i,
            });
        }
        let (along, against) = (Direction::Along, Direction::Against);
        let face = |surface: Surface, loops: Vec<(usize, Direction)>| BoundaryFace {
            surface,
            facing: Facing::Outward,
            loops: vec![loops],
            points: Vec::new(),
        };
        let mut faces: Vec<BoundaryFace> = (0..n)
            .map(|i| {
                let surface = match pieces[i] {
                    Piece::Line(end) => {
                        let d = (end - at(i)) * (1.0 / (end - at(i)).length());
                        let outward = Vec3::new(d.y, -d.x, 0.0);
                        let x = Vec3::new(d.x, d.y, 0.0);
                        Surface::Plane(Plane::new(
                            Frame::new(lifted(at(i), 0.0), outward, x).expect("not parallel"),
                        ))
                    }
                    Piece::Arc(end, centre) => {
                        Surface::Cylinder(Cylinder::new(frame(lifted(centre, 0.0)), (end - centre).length()))
                    }
                };
                let lanes = vec![
                    (i, along),
                    (2 * n + (i + 1) % n, along),
                    (n + i, against),
                    (2 * n + i, against),
                ];
                face(surface, lanes)
            })
            .collect();
        let bottom = Frame::new(Vec3::ZERO, -Vec3::Z, Vec3::X).expect("not parallel");
        faces.push(face(
            Surface::Plane(Plane::new(bottom)),
            (0..n).rev().map(|i| (i, against)).collect(),
        ));
        let top = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, SIDE))));
        faces.push(face(top, (0..n).map(|i| (n + i, along)).collect()));
        let spec = BoundarySpec {
            sheets: Vec::new(),
            vertices,
            edges,
            solids: vec![BoundarySolid { shells: vec![faces] }],
        };
        let bodies = world.import_bodies(&spec, reference_name).expect("the prism imports");
        assert_eq!(world.deep_check(Some(bodies[0])), vec![]);
        bodies[0]
    }

    /// The square with its corner at (SIDE, SIDE) cut from `(SIDE, SIDE − first)` to `(SIDE − second, SIDE)`.
    fn chamfered(world: &mut World, first: f64, second: f64) -> BodyId {
        prism(
            world,
            Vec2::new(0.0, 0.0),
            &[
                Piece::Line(Vec2::new(SIDE, 0.0)),
                Piece::Line(Vec2::new(SIDE, SIDE - first)),
                Piece::Line(Vec2::new(SIDE - second, SIDE)),
                Piece::Line(Vec2::new(0.0, SIDE)),
                Piece::Line(Vec2::new(0.0, 0.0)),
            ],
        )
    }

    /// The square with its corner at (SIDE, SIDE) rounded with `radius`, the same contacts as [`chamfered`] with
    /// both legs equal to it.
    fn rounded(world: &mut World, radius: f64) -> BodyId {
        prism(
            world,
            Vec2::new(0.0, 0.0),
            &[
                Piece::Line(Vec2::new(SIDE, 0.0)),
                Piece::Line(Vec2::new(SIDE, SIDE - radius)),
                Piece::Arc(Vec2::new(SIDE - radius, SIDE), Vec2::new(SIDE - radius, SIDE - radius)),
                Piece::Line(Vec2::new(0.0, SIDE)),
                Piece::Line(Vec2::new(0.0, 0.0)),
            ],
        )
    }

    /// A body of `world` as the audit takes it.
    fn audit_of(ours: (&World, BodyId), reference: (&World, BodyId)) -> ShapeAudit {
        let (m, n) = (
            measured(ours.0.body(ours.1)).expect("measures"),
            measured(reference.0.body(reference.1)).expect("measures"),
        );
        audit_shapes(
            &AuditedShape {
                world: ours.0,
                bodies: &[ours.1],
                measured: &[&m],
            },
            &AuditedShape {
                world: reference.0,
                bodies: &[reference.1],
                measured: &[&n],
            },
            &mut |_| {},
        )
        .expect("the areas converge")
    }

    #[test]
    fn a_chamfer_is_not_a_round_of_the_same_width_from_a_tenth_of_a_millimetre() {
        for width in [0.1, 0.5, 2.0] {
            let (mut a, mut b) = (World::new(), World::new());
            let (chamfer, round) = (chamfered(&mut a, width, width), rounded(&mut b, width));
            let audit = audit_of((&a, chamfer), (&b, round));
            // Chord against arc: the sagitta of the quarter arc, seen from the points across the chord and the arc.
            let sagitta = width * (1.0 - FRAC_1_SQRT_2);
            for direction in [&audit.ours_to_reference, &audit.reference_to_ours] {
                assert!(direction.distance > AUDIT_DISTANCE, "{width}: {direction:?}");
                assert!(
                    direction.distance > 0.85 * sagitta && direction.distance < 1.01 * sagitta,
                    "{direction:?}"
                );
            }
            assert!(audit.difference().is_some());
            assert!(audit.areas.contains_key(&SurfaceKind::Cylinder));
            assert_eq!(audit.areas[&SurfaceKind::Cylinder][0], 0.0);
        }
    }

    #[test]
    fn the_figures_alone_cannot_tell_a_chamfer_from_a_round_which_is_why_there_is_an_audit() {
        let (mut a, mut b) = (World::new(), World::new());
        let (chamfer, round) = (chamfered(&mut a, 0.1, 0.1), rounded(&mut b, 0.1));
        let ours = measured(a.body(chamfer)).expect("measures");
        let theirs = measured(b.body(round)).expect("measures");
        assert_eq!(figure_difference(&ours, &theirs), None);
    }

    #[test]
    fn swapped_legs_of_a_chamfer_are_another_shape_though_every_figure_of_the_size_is_the_same() {
        for (first, second) in [(0.2, 0.1), (2.0, 1.0)] {
            let (mut a, mut b) = (World::new(), World::new());
            let (right, swapped) = (chamfered(&mut a, first, second), chamfered(&mut b, second, first));
            let audit = audit_of((&a, right), (&b, swapped));
            assert!(audit.difference().is_some(), "{first} / {second}: {audit:?}");
            // The same kinds with the same areas: only the distance sees it.
            let areas = &audit.areas[&SurfaceKind::Plane];
            assert!((areas[0] - areas[1]).abs() < 1e-9);
        }
    }

    #[test]
    fn the_same_shape_split_into_other_faces_passes() {
        let (mut a, mut b) = (World::new(), World::new());
        let whole = chamfered(&mut a, 1.0, 0.5);
        let split = prism(
            &mut b,
            Vec2::new(0.0, 0.0),
            &[
                Piece::Line(Vec2::new(SIDE / 2.0, 0.0)),
                Piece::Line(Vec2::new(SIDE, 0.0)),
                Piece::Line(Vec2::new(SIDE, SIDE - 1.0)),
                Piece::Line(Vec2::new(SIDE - 0.5, SIDE)),
                Piece::Line(Vec2::new(0.0, SIDE)),
                Piece::Line(Vec2::new(0.0, 0.0)),
            ],
        );
        let audit = audit_of((&a, whole), (&b, split));
        assert_eq!(audit.difference(), None);
        assert!(audit.ours_to_reference.distance < 1e-9);
        assert!(audit.reference_to_ours.distance < 1e-9);
    }

    #[test]
    fn the_same_round_passes_and_a_round_of_another_radius_does_not() {
        let (mut a, mut b, mut c) = (World::new(), World::new(), World::new());
        let (round, same, other) = (rounded(&mut a, 2.0), rounded(&mut b, 2.0), rounded(&mut c, 1.9));
        assert_eq!(audit_of((&a, round), (&b, same)).difference(), None);
        assert!(audit_of((&a, round), (&c, other)).difference().is_some());
    }

    #[test]
    fn a_solid_only_the_reference_has_is_found_from_the_reference() {
        let (mut a, mut b) = (World::new(), World::new());
        let alone = chamfered(&mut a, 1.0, 1.0);
        let spec = chamfered(&mut b, 1.0, 1.0);
        let m = measured(a.body(alone)).expect("measures");
        let n = measured(b.body(spec)).expect("measures");
        // The reference also holds a solid that bulges beyond ours, at the same corner.
        let further = rounded(&mut b, 1.0);
        let audit = audit_shapes(
            &AuditedShape {
                world: &a,
                bodies: &[alone],
                measured: &[&m],
            },
            &AuditedShape {
                world: &b,
                bodies: &[spec, further],
                measured: &[&n, &n],
            },
            &mut |_| {},
        )
        .expect("the areas converge");
        assert!(
            audit.ours_to_reference.distance < 1e-9,
            "ours all lie on the first solid"
        );
        assert!(
            audit.reference_to_ours.distance > AUDIT_DISTANCE,
            "the round bulges beyond our chamfer"
        );
    }

    /// A measured audit with the given larger distance and areas.
    fn shape(distance: f64, areas: &[(SurfaceKind, [f64; 2])], tolerance: f64) -> ShapeAudit {
        let direction = DirectedDistance {
            distance,
            at: [1.0, 2.0, 3.0],
            samples: 10,
        };
        ShapeAudit {
            ours_to_reference: direction.clone(),
            reference_to_ours: DirectedDistance {
                distance: 0.0,
                ..direction
            },
            areas: areas.iter().copied().collect(),
            area_tolerances: areas.iter().map(|&(kind, _)| (kind, tolerance)).collect(),
        }
    }

    #[test]
    fn a_distance_or_an_area_of_a_kind_beyond_its_tolerance_is_a_difference() {
        let plane = (SurfaceKind::Plane, [100.0, 100.0]);
        assert_eq!(shape(AUDIT_DISTANCE, &[plane], 1.0).difference(), None);
        let far = shape(2.0 * AUDIT_DISTANCE, &[plane], 1.0).difference().expect("beyond");
        assert!(far.starts_with("our shape lies off the reference"), "{far}");
        let cone = (SurfaceKind::Cone, [100.0, 98.0]);
        let kinds = shape(0.0, &[plane, cone], 1.0)
            .difference()
            .expect("the area of the cones differs");
        assert!(kinds.starts_with("the area of Cone"), "{kinds}");
        assert_eq!(shape(0.0, &[plane, cone], 2.0).difference(), None);
    }

    #[test]
    fn a_surface_of_another_kind_leaves_only_the_distance() {
        let other = (SurfaceKind::Other, [0.0, 50.0]);
        let cylinder = (SurfaceKind::Cylinder, [50.0, 0.0]);
        assert_eq!(shape(0.0, &[other, cylinder], 1.0).difference(), None);
        assert!(shape(1.0, &[other, cylinder], 1.0).difference().is_some());
    }

    #[test]
    fn every_kind_of_surface_has_its_name() {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        assert_eq!(
            SurfaceKind::of(&Surface::Plane(Plane::new(frame)), 10.0),
            SurfaceKind::Plane
        );
        assert_eq!(
            SurfaceKind::of(&Surface::Cylinder(Cylinder::new(frame, 1.0)), 10.0),
            SurfaceKind::Cylinder
        );
        // A cone counts as a cylinder only while it stays within the audit distance of one over the face.
        let cone = |half_angle: f64| Surface::Cone(Cone::new(frame, 1.0, half_angle));
        assert_eq!(SurfaceKind::of(&cone(0.1), 10.0), SurfaceKind::Cone);
        assert_eq!(SurfaceKind::of(&cone(3e-6), 10.0), SurfaceKind::Cylinder);
        assert_eq!(SurfaceKind::of(&cone(3e-6), 1e4), SurfaceKind::Cone);
    }

    #[test]
    fn a_part_is_audited_against_its_reference_through_the_stages_of_its_build() {
        let bugs = directory("audit");
        let mut stages = Vec::new();
        let same = audit("id", &block(5.0, ""), None, BOX, &bugs, &pm_font::NoFonts, &mut |s| {
            stages.push(s)
        });
        assert!(same.ok, "{same:?}");
        assert_eq!(same.outcome, "Correct");
        assert_eq!(same.reason, "");
        assert!(stages.contains(&BuildStage::Audit));
        let shape = same.shape.expect("the shapes are measured");
        assert!(shape.ours_to_reference.distance < 1e-9);
        assert!(shape.ours_to_reference.samples > 0 && shape.reference_to_ours.samples > 0);

        let thicker = audit("id", &block(5.1, ""), None, BOX, &bugs, &pm_font::NoFonts, &mut |_| {});
        assert!(!thicker.ok);
        assert!(
            thicker.reason.starts_with("our shape lies off the reference"),
            "{thicker:?}"
        );

        let unread = audit(
            "id",
            &block(5.0, ""),
            None,
            b"no step file",
            &bugs,
            &pm_font::NoFonts,
            &mut |_| {},
        );
        assert!(!unread.ok);
        assert_eq!(unread.outcome, "ReferenceFailed");
        assert_eq!(unread.shape, None);
    }

    #[test]
    fn the_report_counts_the_parts_by_outcome_and_class_and_groups_the_reasons() {
        let part = |id: &str, outcome: &str, shape: Option<ShapeAudit>, reason: &str| LibraryAudit {
            id: id.to_string(),
            ok: reason.is_empty(),
            reason: reason.to_string(),
            outcome: outcome.to_string(),
            shape,
            time: 1.0,
        };
        let audits = [
            part("a", "Correct", Some(shape(1e-7, &[], 1.0)), ""),
            part("b", "Correct", Some(shape(5e-3, &[], 1.0)), ""),
            part(
                "c",
                "Correct",
                Some(shape(0.5, &[], 1.0)),
                "our shape lies off the reference by 0.5",
            ),
            part("d", "Timeout", None, "a stage of the audit timed out"),
        ];
        let text = audit_report(&audits);
        assert!(text.contains("4 parts, 2 pass."), "{text}");
        assert!(
            text.contains("| Correct | 3 | 1 | 0 | 0 | 0 | 1 | 0 | 1 | 0 | 5.000e-3 | 5.000e-1 |"),
            "{text}"
        );
        assert!(text.contains("| Timeout | 0 |"), "{text}");
        assert!(
            text.contains("| 1 | our shape lies off the reference by  | c |"),
            "{text}"
        );
    }
}
