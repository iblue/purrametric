//! Circularize: the vertices of a loop are placed on their best-fit circle at equal angles.

use std::collections::BTreeSet;
use std::f64::consts::TAU;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Scatter, Vec3, classify, largest_exact, sin_cos};

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::CageVertexId;
use crate::ops::support::{moved, require_vertices};
use crate::ops::{Outcome, size};
use crate::source::GeometrySource;

/// The fewest vertices of a loop that has a circle: the corners of a triangle.
const LOOP_MIN: usize = 3;

/// The parameters of the tool Circularize: the vertices of a loop are placed on the circle that fits them best, at equal
/// angles.
///
/// The circle lies in the best-fit plane of the vertices ([`Scatter::plane_normal`]) and has the centroid of the
/// vertices as its centre. Its radius is the mean distance of the vertices from the centre in that plane, or the given
/// radius. The loop runs counter-clockwise about the normal of the plane that is chosen to make it so. The vertices are
/// placed in the order of the list at the angles 0, 2π / n, 4π / n, … from the direction from the centre to the first
/// vertex: the first vertex keeps its angle, the others take theirs. Placing a regular polygon again leaves it where it
/// is.
///
/// # Under symmetry
///
/// Moves only ([`SymmetryClass::MovesOnly`](crate::SymmetryClass::MovesOnly)): on a cage with a symmetric component it
/// runs on the domain alone, whatever image of its elements is named. A vertex on a bounding plane keeps its place on
/// it, the two copies of a vertex on the half-planes of a radial symmetry move together, and the images follow from the
/// fold.
#[derive(Clone, Debug, PartialEq)]
pub struct CircularizeParameters {
    /// The vertices of the loop in the order of the loop, each once: at least three. The vertices need not be joined by
    /// edges; the order is what the angles follow.
    pub loop_vertices: Vec<CageVertexId>,
    /// The radius in millimetres, above the linear resolution; or the mean distance of the vertices from the centre.
    pub radius: Option<f64>,
}

/// Runs the tool Circularize. The vertices are selected.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the loop and the radius.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Preconditions
/// The cage holds the vertices.
///
/// # Errors
/// [`CageError::TooFewElements`] for fewer than three vertices; [`CageError::RepeatedVertex`] for a vertex given twice;
/// [`CageError::SizeNotPositive`] with [`Parameter::Radius`] for a radius that is not a finite number above the linear
/// resolution; [`CageError::DegenerateFit`] if the vertices have no best-fit plane ([`Scatter::plane_normal`]), the loop
/// encloses no area in it within the linear resolution times its size (it has no sense of rotation), or the first vertex
/// lies on the centre within the linear resolution (its angle is not defined). A frozen vertex gets its position back
/// from [`Cage::apply`](crate::Cage::apply).
///
/// # Cost
/// O(n) for n vertices.
pub(crate) fn run(
    cage: &Cage,
    parameters: &CircularizeParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let vertices = &parameters.loop_vertices;
    require_vertices(cage, vertices);
    if vertices.len() < LOOP_MIN {
        return Err(CageError::TooFewElements { needed: LOOP_MIN });
    }
    let mut seen = BTreeSet::new();
    if let Some(&repeated) = vertices.iter().find(|&&v| !seen.insert(v)) {
        return Err(CageError::RepeatedVertex(repeated));
    }
    let given = parameters.radius.map(|r| size(r, Parameter::Radius)).transpose()?;
    let points: Vec<Vec3> = vertices.iter().map(|&v| cage.vertex(v).position()).collect();
    let scatter = Scatter::of(points.iter().map(|&p| (p, 1.0)));
    let mut normal = scatter.plane_normal().ok_or(CageError::DegenerateFit)?;
    let centre = scatter.centre;
    let spokes: Vec<Vec3> = points.iter().map(|&p| p - centre).collect();

    // Twice the area the loop encloses, about the normal: the sign tells the sense in which the loop runs.
    let size_of_loop = largest_exact(
        spokes.iter().map(|s| s.length()),
        0.0,
        "distances of the vertices from the centre, the largest of which sets the scale of the area",
    );
    let mut twice_area = 0.0;
    for (k, &spoke) in spokes.iter().enumerate() {
        twice_area += spoke.cross(spokes[(k + 1) % spokes.len()]).dot(normal);
    }
    match classify(twice_area, LINEAR_RESOLUTION * size_of_loop) {
        Comparison::Greater => {}
        Comparison::Less => normal = -normal,
        Comparison::Within => return Err(CageError::DegenerateFit),
    }

    // The angles count from the direction of the first vertex, in the plane.
    let in_plane: Vec<Vec3> = spokes.iter().map(|&s| s - normal * s.dot(normal)).collect();
    let radius = match given {
        Some(radius) => radius,
        None => {
            let mut sum = 0.0;
            for spoke in &in_plane {
                sum += spoke.length();
            }
            sum / in_plane.len() as f64
        }
    };
    if classify(in_plane[0].length(), LINEAR_RESOLUTION) == Comparison::Within {
        return Err(CageError::DegenerateFit);
    }
    let along = in_plane[0].normalized().ok_or(CageError::DegenerateFit)?;
    let across = normal.cross(along);
    let mut builder = CageBuilder::new(cage);
    for (k, &vertex) in vertices.iter().enumerate() {
        let (sin, cos) = sin_cos(TAU * k as f64 / vertices.len() as f64);
        builder.set_position(vertex, centre + (along * cos + across * sin) * radius);
    }
    moved(
        builder.finish().cage,
        Elements::default(),
        Elements {
            vertices: vertices.clone(),
            ..Elements::default()
        },
    )
}
