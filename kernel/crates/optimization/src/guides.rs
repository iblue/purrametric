//! Dimensioned study markers in World coordinates. All directions follow the axes of the solver.

use std::f64::consts::TAU;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_numerics::{Transform, Vec3, part_bound, sin_cos};
use pm_oriented_geometry::prelude::*;
use pm_topology::World;

use crate::grid::Grid;
use crate::{Action, Elasticity, Failure, Shape, Study};

/// The model meaning of a polyline. Its colour and width are presentation choices.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Mark {
    /// Mirror plane.
    Symmetry,
    /// Centre of a rotational pattern.
    Axis,
    /// One repeat, starting at its angular datum.
    Sector,
    /// Extrusion or build arrow.
    Direction,
    /// Base of the print or maximum overhang.
    Bed,
    /// In-plane primary material direction.
    Bead,
    /// Through-layer material direction.
    Build,
    /// Fully fixed location.
    Fixed,
    /// Applied load.
    Load,
}

/// A study diagram aligned to the design grid. Created by [`Study::guides`].
#[derive(Clone, Debug)]
pub struct Guides {
    /// Requested cell edge length in mm, before fitting whole intervals.
    pub pitch: f64,
    /// Suggested filter length for this stock and grid in mm.
    pub suggested_radius: f64,
    /// Smallest feature in mm that the mesh of a free volume resolves within the computing time.
    /// A smaller request is raised to it. None for all other shapes.
    pub least_feature: Option<f64>,
    /// Fitted grid dimensions.
    pub dimensions: [usize; 3],
    /// Open polylines, each with at least two points.
    pub lines: Vec<(Mark, Vec<Vec3>)>,
}

/// Length of a load arrow as a fraction of the Body diagonal.
const ARROW_SHARE: f64 = 0.16;
/// Height of the arrowhead relative to its shaft.
const HEAD_SHARE: f64 = 0.22;
/// Half-width of the arrowhead relative to its height.
const HEAD_WIDTH: f64 = 0.45;
/// Radius of the symmetry and section indicators, slightly over half the diagonal.
const REACH_SHARE: f64 = 0.54;
/// The arrow showing a torque spans three quarters of a revolution.
const TORQUE_SWEEP: f64 = 0.75 * TAU;
/// Chords of that arc, one per 10 degrees.
const TORQUE_SEGMENTS: usize = 27;

impl Guides {
    /// One arrow with two crossed heads, so at least one head is visible when viewed edge-on.
    fn arrow(&mut self, kind: Mark, a: Vec3, b: Vec3) {
        let v = b - a;
        let Some(unit) = v.normalized().filter(|v| v.is_unit()) else {
            return;
        };
        let u = unit.any_perpendicular();
        let base = b - v * HEAD_SHARE;
        self.lines.push((kind, vec![a, b]));
        for side in [u, unit.cross(u)] {
            let width = side * (v.length() * HEAD_SHARE * HEAD_WIDTH);
            self.lines.push((kind, vec![base - width, b, base + width]));
        }
    }

    /// The square of a plane about its centre, with half-side vectors `x` and `y`.
    fn plane(&mut self, kind: Mark, c: Vec3, x: Vec3, y: Vec3) {
        self.lines
            .push((kind, vec![c - x - y, c + x - y, c + x + y, c - x + y, c - x - y]));
    }

    /// A right-handed arc around a torque direction.
    fn couple(&mut self, p: Vec3, v: Vec3, radius: f64) {
        let Some(axis) = v.normalized().filter(|v| v.is_unit()) else {
            return;
        };
        let x = axis.any_perpendicular();
        let y = axis.cross(x);
        let point = |angle: f64| {
            let (s, c) = sin_cos(angle);
            p + (x * c + y * s) * radius
        };
        let arc = (0..=TORQUE_SEGMENTS)
            .map(|i| point(part_bound(0.0, TORQUE_SWEEP, TORQUE_SEGMENTS, i)))
            .collect();
        self.lines.push((Mark::Load, arc));
        let end = point(TORQUE_SWEEP);
        self.arrow(Mark::Load, end - x * (radius / 2.0), end);
    }
}

impl Study {
    /// Constructs the grid, spacing and the marks of the current definition without running
    /// an equilibrium. Fixtures and loads need not yet be specified.
    ///
    /// # Preconditions
    /// All selected IDs are live in `world`.
    ///
    /// # Errors
    /// [`Failure`] for incompatible axes or grid, an invalid material or a foreign Face.
    ///
    /// # Cost
    /// Bounding the source, tessellating it for a polar grid, and one interior point per
    /// boundary condition Face. Storage is linear in the number of marks.
    ///
    /// # Examples
    /// ```
    /// # use pm_optimization::{Study, Failure};
    /// # use pm_topology::World;
    /// fn dimensions(study:&Study, world:&World) -> Result<[usize;3], Failure> {
    ///     Ok(study.guides(world)?.dimensions)
    /// }
    /// ```
    pub fn guides(&self, world: &World) -> Result<Guides, Failure> {
        let body = world.body(self.source);
        let grid = Grid::for_study(body, self)?;
        let mut guides = Guides {
            pitch: grid.pitch,
            suggested_radius: grid.suggested_radius(),
            least_feature: grid.free_volume().then(|| {
                let fine = grid.finest(self);
                fine.as_ref().unwrap_or(&grid).feature_range()[0]
            }),
            dimensions: grid.n,
            lines: Vec::new(),
        };
        let bounds = body.bounding_box(&Transform::IDENTITY);
        let centre = bounds.center();
        let arrow = bounds.diagonal() * ARROW_SHARE;
        let reach = bounds.diagonal() * REACH_SHARE;
        let frame = grid.frame;
        let x = frame.x() * reach;
        let y = frame.y() * reach;
        let z = frame.z() * reach;
        if matches!(self.material.elasticity, Elasticity::Orthotropic { .. }) {
            let axes = self.material.law()?.axes;
            let start = bounds.min;
            guides.arrow(Mark::Bead, start, start + axes.x() * arrow);
            guides.arrow(Mark::Build, start, start + axes.z() * arrow);
        }
        for shape in &self.shapes {
            match *shape {
                Shape::Mirror(plane) => {
                    let p = plane.origin() + (centre - plane.origin()).perpendicular_to(plane.z());
                    guides.plane(Mark::Symmetry, p, plane.x() * reach, plane.y() * reach);
                    guides
                        .lines
                        .push((Mark::Symmetry, vec![p - plane.x() * reach, p + plane.x() * reach]));
                }
                Shape::Rotation(axis, count) => {
                    let v = axis.direction();
                    let p = axis.origin() + v * (centre - axis.origin()).dot(v);
                    guides.lines.push((Mark::Axis, vec![p - z, p + z]));
                    for i in 0..count {
                        let (s, c) = sin_cos(TAU * f64::from(i) / f64::from(count));
                        guides.lines.push((Mark::Sector, vec![p, p + x * c + y * s]));
                    }
                }
                Shape::Extrude(_) => guides.arrow(Mark::Direction, centre - z, centre + z),
                Shape::Print(_, overhang) => {
                    let bottom = grid.axial_limits()[0];
                    let p = centre + frame.z() * (bottom - frame.local(centre).z);
                    guides.plane(Mark::Bed, p, x, y);
                    let base = p - x;
                    guides.arrow(Mark::Direction, base, base + z);
                    let (s, c) = sin_cos(overhang);
                    guides.lines.push((
                        Mark::Bed,
                        vec![base + (x * s + z * c) * 0.5, base, base + (z * c - x * s) * 0.5],
                    ));
                }
            }
        }
        if !self.fixed.is_empty() {
            self.check_faces(world, &self.fixed)?;
        }
        for &face in &self.fixed {
            let f = world.face(face);
            let uv = f.inner_point();
            let p = f.point(uv);
            let n = f.normal(uv);
            let u = n.any_perpendicular() * (arrow / 2.0);
            let q = p + n * (arrow / 2.0);
            for v in [u, n.cross(u)] {
                guides.lines.push((Mark::Fixed, vec![p, q - v, q + v, p]));
            }
        }
        for (faces, load) in &self.loads {
            if faces.is_empty() {
                continue;
            }
            self.check_faces(world, faces)?;
            for &id in faces {
                let f = world.face(id);
                let uv = f.inner_point();
                let p = f.point(uv);
                let v = match *load {
                    Action::Force(v) => v,
                    Action::Normal(value) => f.normal(uv) * value,
                    Action::Pressure(value) => f.normal(uv) * -value,
                    Action::Torque(v) => {
                        guides.couple(p, v, arrow);
                        continue;
                    }
                };
                if let Some(unit) = v.normalized().filter(|v| v.is_unit()) {
                    if matches!(load, Action::Pressure(_)) {
                        guides.arrow(Mark::Load, p - unit * arrow, p);
                    } else {
                        guides.arrow(Mark::Load, p, p + unit * arrow);
                    }
                }
            }
        }
        Ok(guides)
    }
}
