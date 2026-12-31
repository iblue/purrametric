//! Checking the support angle on the manufactured solid. A face on the bed is the only
//! exception to the lower bound on the vertical component of the material-side normal.

use pm_geometry::{Frame, Patch, Plane, Surface, SurfaceEval};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_with_tolerance, sin, tan,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyRef, Facing};

use crate::Failure;
use crate::grid::Grid;

/// Successively stronger sufficient support relations. Refinement of the relation
/// needs a new full evolution, as the feasible set of cell groups changes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum Support {
    /// Each layer can extend over neighbours below it.
    Cone,
    /// Every occupied cell is backed by the cell immediately below it.
    Direct,
    /// A complete stack per footprint cell gives a surface with vertical walls.
    Stack,
}

impl Support {
    /// Strengthens only the discrete relation. The requested angle for the finished
    /// surface is unchanged and the same test applies to all candidates.
    pub(crate) fn apply(self, grid: &mut Grid) {
        if let Some(print) = &mut grid.support {
            match self {
                Self::Cone => {}
                Self::Direct => print.reach = 0.0,
                Self::Stack => grid.extrude = true,
            }
        }
        // If only the cell immediately below is reachable, reflection
        // across a layer plane implies support in both directions. All
        // decisions in a column coincide, including the two end planes.
        if grid.mirror[2]
            && grid.block
            && let Some(print) = grid.support
        {
            let direct = (0..2).all(|a| {
                let pitch = grid.at(a, 1) - grid.at(a, 0);
                match compare_with_tolerance(pitch, print.reach, LINEAR_RESOLUTION) {
                    Comparison::Greater => true,
                    Comparison::Less | Comparison::Within => false,
                }
            });
            grid.extrude |= direct;
        }
    }

    /// The next strictly stronger relation. There is no stronger one for an extrusion.
    pub(crate) fn stronger(self, grid: &Grid) -> Option<Self> {
        let print = grid.support?;
        if grid.extrude {
            return None;
        }
        match (self, classify(print.reach, LINEAR_RESOLUTION)) {
            (Self::Cone, Comparison::Greater) => Some(Self::Direct),
            (Self::Cone, Comparison::Less | Comparison::Within) | (Self::Direct, _) => Some(Self::Stack),
            (Self::Stack, _) => None,
        }
    }
}

/// Four quarterings resolve variations down to one sixteenth of a knot span in either
/// coordinate. An ambiguous piece at this scale still prevents acceptance.
const REFINEMENTS: usize = 4;

/// The plate, the horizontal reach from one layer to the next, and the maximum
/// downward component of an exterior unit normal. Established from the chosen angle.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Printing {
    pub(crate) bed: Plane,
    pub(crate) reach: f64,
    down: f64,
}

impl Printing {
    pub(crate) fn new(frame: Frame, base: f64, height: f64, angle: f64) -> Self {
        let origin = frame.origin() + frame.z() * base;
        let bed = Plane::new(Frame::from_axes(origin, frame.x(), frame.y(), frame.z()));
        Self {
            bed,
            reach: height * tan(angle),
            down: sin(angle),
        }
    }

    fn inclined(&self, down: f64) -> bool {
        match compare_with_tolerance(down, self.down, ANGULAR_RESOLUTION) {
            Comparison::Greater => false,
            Comparison::Within | Comparison::Less => true,
        }
    }

    /// The numerator of a normal is a nonnegative combination of its Bernstein coefficients.
    /// A plane through the origin with normal d - s m supports the allowed cone, for build
    /// direction -d, maximum downward component s and any unit vector m. Indeed n·d ≤ s n·m
    /// implies n·d ≤ s |n|. Use the patch's central normal for m and subdivide as needed.
    /// A piece entirely below the bed belongs to the part of the net that the trim removes.
    fn accepts_patch(&self, patch: &Patch, d: Vec3, depth: usize) -> bool {
        let bed = self.bed.frame();
        let height = patch.extent_along(bed.z()).hi() - bed.origin().dot(bed.z());
        match classify(height, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => return true,
            Comparison::Greater => {}
        }
        let centre = patch.region().center();
        let (_, u, v) = patch.derivatives_at(centre.x, centre.y);
        let Some(m) = u.cross(v).normalized() else {
            return false;
        };
        if !self.inclined(m.dot(d)) {
            return false;
        }
        let plane = d - m * self.down;
        let normals = patch.normal_coefficients([false; 4]);
        let tolerance = ANGULAR_RESOLUTION * normals.size();
        if normals.coefficients().all(|n| match classify(n.dot(plane), tolerance) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        }) {
            return true;
        }
        if depth == REFINEMENTS {
            return false;
        }
        patch
            .region()
            .quarters()
            .into_iter()
            .all(|q| self.accepts_patch(&patch.subdivided(q), d, depth + 1))
    }

    /// The drop in distance to the surface per unit of height below a face that leans out as
    /// far as a fitted net can follow within the allowed angle.
    pub(crate) fn drop(&self) -> f64 {
        /// Half of the largest downward component. A net bends several degrees beyond the
        /// slopes of its target where a member widens towards a corner of the stock.
        const RESERVE: f64 = 0.5;
        RESERVE * self.down
    }

    /// Checks the polynomial patches of the subdivision skin above the bed, including their
    /// trimmed parts. For general cut faces a cone over their parameter box is a conservative test.
    ///
    /// # Preconditions
    /// The solid lies on or above the bed.
    pub(crate) fn check(&self, body: BodyRef<'_>) -> Result<(), Failure> {
        let z = self.bed.frame().z();
        let mut contact = false;
        for face in body.faces() {
            let down = match face.facing() {
                Facing::Outward => -z,
                Facing::Inward => z,
            };
            let safe = match face.surface() {
                Surface::Plane(p) => {
                    let n = p.frame().z();
                    let distance = self.bed.frame().local(p.frame().origin()).z;
                    let on_bed = match classify(distance, LINEAR_RESOLUTION) {
                        Comparison::Within => n.is_same_direction_within(down, 1.0, ANGULAR_RESOLUTION),
                        Comparison::Less | Comparison::Greater => false,
                    };
                    contact |= on_bed;
                    on_bed || self.inclined(n.dot(down))
                }
                Surface::Cylinder(c) => self.inclined(c.frame().z().cross(z).length()),
                Surface::Nurbs(_) | Surface::Subd(_) => {
                    let n = face.surface().spline_net().expect("a spline chart has a control net");
                    n.u_knots()
                        .intervals()
                        .all(|(_, u, _)| n.patch_row(u).all(|patch| self.accepts_patch(&patch, down, 0)))
                }
                surface => self.inclined(surface.normal_cone(face.uv_box()).dot_bound()(down)),
            };
            if !safe {
                return Err(Failure::Unsupported);
            }
        }
        if contact { Ok(()) } else { Err(Failure::Unsupported) }
    }
}
