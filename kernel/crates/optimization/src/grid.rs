//! Fitted Cartesian and periodic polar grids. Only node numbers on a seam or the rotation axis
//! coincide. Each group has a single binary material decision shared by all its cells.

use std::array;
use std::cmp::Ordering;
use std::f64::consts::{FRAC_PI_2, TAU};

use pm_analysis::prelude::*;
use pm_analysis::{BodyMesh, MeshQuality};
use pm_geometry::{Frame, Line, Surface};
use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, Comparison, DisjointSets, LINEAR_RESOLUTION, MEASURE_ACCURACY, MIN_FEATURE_FACTOR,
    Transform, Vec3, cbrt, clamp_exact, classify, compare_exact, compare_with_tolerance, larger_exact, largest_exact,
    part_bound, sin_cos, smaller_exact, smallest_exact, total_order_key,
};
use pm_oriented_geometry::faces_box_in;
use pm_topology::BodyRef;

use crate::element::CORNERS;
use crate::printing::Printing;
use crate::{Failure, Resolution, Shape, positive};

/// Intervals across the longest dimension. Successive levels approximately double
/// the number of cells in a plate and triple it in a block.
pub(crate) const AUTOMATIC: [usize; 5] = [12, 17, 24, 34, 48];
/// Allocation bound for the finest equilibrium including empty cells.
/// At most 128³ cells, just under 6.5 million displacement components
/// on a cube. The design variables live on a separate, smaller space.
pub(crate) const MAX_CELLS: usize = 128 * 128 * 128;
/// Eight binary material samples per interval fit a single 64-bit
/// transverse slice. No mechanical interval spans more voxels than this.
pub(crate) const SAMPLES: usize = u8::BITS as usize;
/// Address lattice of an adaptive search. It holds roles and leaf indices of all cells,
/// but mechanical unknowns only at the corners of the leaves. The largest takes about sixteen
/// gigabytes together with the search.
const ADDRESSES: usize = 16 * MAX_CELLS;
/// A voxel lattice is virtual. Only the graded displacement cells are
/// allocated. Maximum virtual count with all intervals at their widest.
const MAX_VOXELS: usize = MAX_CELLS * SAMPLES * SAMPLES * SAMPLES;
/// A one-dimensional lattice must fit the node and load arrays even if
/// every transverse extent occupies a single interval.
const AXIS_LIMIT: usize = MAX_CELLS / 4;
/// A full search holds the original and trial field, their gradients, the
/// displacement hierarchy, and an extracted surface concurrently. Reserve
/// one eighth of the full analysis allocation for an ungrouped search.
const DIRECT_CELLS: usize = MAX_CELLS / 8;
/// A constant section needs four layers for the initial bending response.
/// Its final stress field has the full number of axial samples.
const BENDING_LAYERS: usize = 4;
/// Polar intervals can each require a distinct element stiffness and
/// stress recovery operator. Bound the allocation by a full search cube.
const RADIAL_TEMPLATES: usize = AUTOMATIC[4] * AUTOMATIC[4] * AUTOMATIC[4];
/// A full automatic block has 48³ cells. Reserve up to twice that for
/// curved tools and the extra cuts of a locally refined element mesh.
pub(crate) const SURFACE_CELLS: usize = 2 * AUTOMATIC[4] * AUTOMATIC[4] * AUTOMATIC[4];
/// A cross-section on either side of every possible change of curvature in a sector.
const MIN_PER_SECTOR: usize = 4;
/// The coarsest automatic sector can fit an interface at either side, one
/// through web and a free cut on both sides of that web. With eight layers
/// a tube can retain both walls and this web at less than 40% of its mass.
const SECTOR_INTERVALS: usize = 8;
/// At least the coarsest automatic count on the short side of the section.
/// Fit both section axes to that pitch, up to the finest automatic count,
/// so a thin diagonal does not reduce to a chain of corner contacts.
const PROFILE_INTERVALS: usize = AUTOMATIC[0];
/// Separation between a free control row and a coincident boundary of the source.
/// One thirty-second of a layer keeps the interface on the protected rows and avoids
/// tangency of a fairing lobe with a neighbouring preserved plane.
const RETREAT: f64 = 1.0 / 32.0;
/// Tessellation budget for the radial extent of a solid. Two triangles per allowed cell face.
pub(crate) const BOUNDARY_BUDGET: usize = 2 * 6 * SURFACE_CELLS;
/// Enough chords to resolve a circular boundary even on the coarsest grid.
const CIRCLE_SAMPLES: usize = 64;
/// Every outer side of a brick, counter-clockwise looking from the material towards the viewer.
/// Paired low and high sides along x, y and z.
pub(crate) const SIDES: [[usize; 4]; 6] = [
    [0, 4, 6, 2],
    [1, 3, 7, 5],
    [0, 1, 5, 4],
    [2, 6, 7, 3],
    [0, 2, 3, 1],
    [4, 5, 7, 6],
];
/// A computational direction independent of the scale of the vector the user supplied.
fn unit(d: Vec3) -> Result<Vec3, Failure> {
    d.normalized().filter(|v| v.is_unit()).ok_or(Failure::Direction)
}

/// Compatible constraints in one frame. A radial mirror passes through the axis, a transverse
/// mirror cuts it. In Cartesian coordinates every mirror is normal to one coordinate direction.
#[derive(Clone, Debug)]
struct Alignment {
    frame: Frame,
    mirror: [bool; 3],
    sectors: usize,
    extrude: bool,
    angle: Option<f64>,
}

impl Alignment {
    fn new(shapes: &[Shape], reference: Option<Line>) -> Result<Self, Failure> {
        let mut rotation: Option<(Line, usize)> = None;
        let mut extrude = None;
        let mut print = None;
        let mut mirrors = Vec::new();
        for &shape in shapes {
            match shape {
                Shape::Mirror(plane) => mirrors.push(plane),
                Shape::Rotation(axis, count) => {
                    if count < 2 || count as usize > MAX_CELLS / MIN_PER_SECTOR {
                        return Err(Failure::Quantity);
                    }
                    if rotation.replace((axis, count as usize)).is_some() {
                        return Err(Failure::Shapes);
                    }
                }
                Shape::Extrude(d) => {
                    if extrude.replace(unit(d)?).is_some() {
                        return Err(Failure::Shapes);
                    }
                }
                Shape::Print(d, angle) => {
                    if !angle.is_finite()
                        || compare_exact(angle, 0.0, "specified overhang") == Ordering::Less
                        || compare_exact(angle, FRAC_PI_2, "specified overhang") != Ordering::Less
                    {
                        return Err(Failure::Direction);
                    }
                    if print.replace((unit(d)?, angle)).is_some() {
                        return Err(Failure::Shapes);
                    }
                }
            }
        }
        let axis = rotation.map(|r| r.0).or(reference);
        let z = print
            .map(|p| p.0)
            .or(extrude)
            .or(axis.map(|a| a.direction()))
            .or_else(|| mirrors.first().map(Frame::z))
            .unwrap_or(Vec3::Z);
        let parallel = |d: Vec3| z.is_parallel_within(d, 1.0, ANGULAR_RESOLUTION);
        if extrude.is_some_and(|d| !parallel(d)) || axis.is_some_and(|a| !parallel(a.direction())) {
            return Err(Failure::Shapes);
        }
        let radial = axis.is_some();
        let mut origin = axis.map_or(Vec3::ZERO, |a| a.origin());
        let hint = mirrors
            .iter()
            .map(Frame::z)
            .find(|&n| !parallel(n))
            .unwrap_or_else(|| if parallel(Vec3::X) { Vec3::Y } else { Vec3::X });
        let basis = Frame::new(origin, z, hint).ok_or(Failure::Shapes)?;
        let axes = [basis.x(), basis.y(), basis.z()];
        let mut mirror = [false; 3];
        for plane in mirrors {
            let axis = axes
                .iter()
                .position(|&a| a.is_parallel_within(plane.z(), 1.0, ANGULAR_RESOLUTION))
                .ok_or(Failure::Shapes)?;
            let shift = (plane.origin() - origin).dot(axes[axis]);
            if mirror[axis] || (radial && axis != 2) {
                match classify(shift, LINEAR_RESOLUTION) {
                    Comparison::Within => {}
                    Comparison::Less | Comparison::Greater => return Err(Failure::Shapes),
                }
            } else {
                origin = origin + axes[axis] * shift;
            }
            mirror[axis] = true;
        }
        Ok(Self {
            frame: Frame::from_axes(origin, axes[0], axes[1], z),
            mirror,
            sectors: rotation.map_or(1, |r| r.1),
            extrude: extrude.is_some(),
            angle: print.map(|p| p.1),
        })
    }
}

impl Alignment {
    /// A block bounded only by its six supporting planes admits an exact grid.
    /// Preserve prescribed axes. For each free axis, take the signed plane normal
    /// nearest the default direction, with lexicographic ties.
    fn block(&self, body: BodyRef<'_>, free: bool) -> Option<(Frame, Box3)> {
        if self.sectors > 1 {
            return None;
        }
        let planes: Vec<_> = body
            .faces()
            .map(|f| match f.surface() {
                Surface::Plane(plane) => Some(plane.frame()),
                _ => None,
            })
            .collect::<Option<_>>()?;
        let closest = |to: Vec3, transverse: Option<Vec3>| {
            planes
                .iter()
                .flat_map(|p| [p.z(), -p.z()])
                .filter(|&n| transverse.is_none_or(|z| z.is_perpendicular_within(n, 1.0, ANGULAR_RESOLUTION)))
                .max_by_key(|&n| [to.dot(n), n.x, n.y, n.z].map(total_order_key))
        };
        let z = if free {
            closest(self.frame.z(), None)?
        } else {
            self.frame.z()
        };
        let hint = if self.mirror[0] || self.mirror[1] {
            self.frame.x()
        } else {
            closest(self.frame.x(), Some(z))?
        };
        let frame = Frame::new(self.frame.origin(), z, hint)?;
        let bounds = Box3::from_points(body.vertices().map(|v| frame.local(v.point())));
        if bounds.is_empty() {
            return None;
        }
        for plane in planes {
            let origin = frame.local(plane.origin());
            let i = [frame.x(), frame.y(), frame.z()]
                .iter()
                .position(|&a| a.is_parallel_within(plane.z(), bounds.diagonal(), LINEAR_RESOLUTION))?;
            if ![bounds.min[i], bounds.max[i]].iter().any(|&bound| {
                match compare_with_tolerance(origin[i], bound, LINEAR_RESOLUTION) {
                    Comparison::Within => true,
                    Comparison::Less | Comparison::Greater => false,
                }
            }) {
                return None;
            }
        }
        Some((frame, bounds))
    }
}

/// Exact radial bounds for a circular prism centred on the axis. The first
/// radius of a tube is its bore. An angular seam there has distinct vertices.
fn circular_prism(body: BodyRef<'_>, frame: Frame, size: f64) -> Option<(Option<f64>, f64)> {
    let axial = |z| frame.z().is_parallel_within(z, size, LINEAR_RESOLUTION);
    let mut ends = 0;
    let mut walls = Vec::new();
    for f in body.faces() {
        match f.surface() {
            Surface::Plane(p) if axial(p.frame().z()) => ends += 1,
            Surface::Cylinder(c) if axial(c.frame().z()) => {
                let eccentricity = frame.local(c.frame().origin()).xy().length();
                match classify(eccentricity, LINEAR_RESOLUTION) {
                    Comparison::Within => walls.push(c.radius()),
                    Comparison::Greater | Comparison::Less => return None,
                }
            }
            _ => return None,
        }
    }
    if ends != 2 {
        return None;
    }
    match *walls.as_slice() {
        [r] => Some((None, r)),
        [a, b] => Some((
            Some(smaller_exact(a, b, "inner of two stored cylinder radii")),
            larger_exact(a, b, "outer of two stored cylinder radii"),
        )),
        _ => None,
    }
}

mod refinement;
use refinement::Refinement;
use std::sync::Arc;

/// A tensor-product grid. The second coordinate is an angle in the polar case.
/// The constructor guarantees positive intervals and a bounded product of dimensions.
#[derive(Clone, Debug)]
pub(crate) struct Grid {
    /// Requested cell edge length before fitting the bounds, used for field sampling.
    pub(crate) pitch: f64,
    pub(crate) frame: Frame,
    pub(crate) n: [usize; 3],
    pub(crate) sectors: usize,
    pub(crate) pole: bool,
    pub(crate) cylinder: bool,
    pub(crate) block: bool,
    pub(crate) extrude: bool,
    pub(crate) support: Option<Printing>,
    pub(crate) mirror: [bool; 3],
    lower: [f64; 3],
    upper: [f64; 3],
    refinement: Option<Arc<Refinement>>,
    /// Features of the design relative to the reference size, one unless they are smaller.
    detail: f64,
}

impl Grid {
    /// The lattice on which the finished solid of a study is analysed.
    pub(crate) fn for_study(body: BodyRef<'_>, study: &crate::Study) -> Result<Self, Failure> {
        Self::new(body, study.resolution, &study.shapes)
    }

    /// Whether every cell is an independent design site up to mirroring.
    /// A section, a sector or a print relates the material of other cells.
    pub(crate) fn free_volume(&self) -> bool {
        !self.polar() && !self.extrude && self.support.is_none()
    }

    /// Whether one smooth net can be fitted to the layout. A print qualifies too, since its
    /// layout can be made to support itself. Material mirrored across a layer cannot.
    pub(crate) fn smoothable(&self) -> bool {
        self.free_volume() || !self.polar() && !self.extrude && !self.mirror[2]
    }

    /// The address lattice of an adaptive search, one or more bisections finer than the
    /// analysis of the solid. The octree allocates mechanical unknowns only at the corners
    /// of its leaves. Every further bisection needs room for the border between solid and
    /// void on its finest leaves. Its area is close to that of a cube of the same volume and
    /// it is two leaves thick.
    /// `leaves` is the number of elements that the search can afford.
    /// None if the design is constrained to a section, a sector or a print, if response
    /// limits call for repeated solves of the whole lattice, or if the fields would exceed
    /// the allocation of the search.
    pub(crate) fn addresses(&self, study: &crate::Study, leaves: f64) -> Option<Self> {
        if !matches!(study.resolution, Resolution::Adaptive)
            || !self.free_volume()
            || !self.uniform()
            || study.limits.iter().any(|limit| limit.of_response())
            || self.count() > ADDRESSES / CORNERS
        {
            return None;
        }
        const LAYERS: f64 = 2.0;
        let border = |grid: &Self| {
            let side = pm_numerics::cbrt(grid.count() as f64);
            LAYERS * SIDES.len() as f64 * side * side
        };
        let mut lattice = self.bisected();
        while lattice.count() <= ADDRESSES / CORNERS {
            let finer = lattice.bisected();
            match compare_with_tolerance(border(&finer), leaves, MEASURE_ACCURACY * leaves) {
                Comparison::Less | Comparison::Within => lattice = finer,
                Comparison::Greater => break,
            }
        }
        Some(lattice)
    }

    /// Fits the domain in the common frame, centred about every mirror. Outside the overlap of
    /// the source and its images there can be no symmetric material.
    pub(crate) fn new(body: BodyRef<'_>, resolution: Resolution, shapes: &[Shape]) -> Result<Self, Failure> {
        // Fit a full disc or tube to its intrinsic axis when it is compatible
        // with every requested constraint, even without a rotational repeat.
        let candidate = body.faces().find_map(|f| match f.surface() {
            Surface::Cylinder(c) => Some(Line::new(c.frame().origin(), c.frame().z())),
            _ => None,
        });
        let circular = candidate.and_then(|axis| {
            let fit = Alignment::new(shapes, Some(axis)).ok()?;
            let size = body.bounding_box(&Transform::IDENTITY).diagonal();
            let radii = circular_prism(body, fit.frame, size)?;
            Some((fit, radii))
        });
        let (alignment, prism) = match circular {
            Some((fit, radii)) => (fit, Some(radii)),
            None => (Alignment::new(shapes, None)?, None),
        };
        let fitted = alignment.block(body, shapes.is_empty());
        let block = fitted.is_some();
        let Alignment {
            frame,
            mirror,
            sectors,
            extrude,
            angle,
        } = alignment;
        let (frame, bounds) = fitted.unwrap_or_else(|| (frame, faces_box_in(body.faces(), &frame)));
        let mut lower: [f64; 3] = bounds.min.into();
        let mut upper: [f64; 3] = bounds.max.into();
        let size = largest_exact(<[f64; 3]>::from(bounds.max - bounds.min), 0.0, "largest box extent");
        let polar = sectors > 1 || prism.is_some();
        let adaptive = matches!(resolution, Resolution::Adaptive);
        // The octree starts with thirty-two leaves along the longest side.
        // One bisection of these leaves analyses the finished solid, at
        // most the direct search budget on a cube.
        const INITIAL_SIDE: usize = 32;
        let pitch = match resolution {
            // Periodic elements keep their angular chords through every transfer.
            Resolution::Adaptive if polar => size / INITIAL_SIDE as f64,
            Resolution::Adaptive => size / (2 * INITIAL_SIDE) as f64,
            Resolution::Automatic(level) => size / *AUTOMATIC.get(level as usize).ok_or(Failure::Quantity)? as f64,
            Resolution::Volume(v) if positive(v) => cbrt(v),
            Resolution::Volume(_) => return Err(Failure::Quantity),
        };
        let smallest = LINEAR_RESOLUTION * MIN_FEATURE_FACTOR;
        match classify(pitch, smallest) {
            Comparison::Less | Comparison::Within => return Err(Failure::Resolution),
            Comparison::Greater => {}
        }
        let pole = polar && !matches!(prism, Some((Some(_), _)));
        if polar {
            if let Some((bore, radius)) = prism {
                upper[0] = radius;
                lower[0] = bore.unwrap_or(0.0);
            } else {
                let quality = MeshQuality::new(pitch / CIRCLE_SAMPLES as f64, TAU / CIRCLE_SAMPLES as f64);
                let mesh = BodyMesh::new(body, quality, BOUNDARY_BUDGET).map_err(|_| Failure::Resolution)?;
                upper[0] = largest_exact(
                    mesh.mesh().points().iter().map(|&p| frame.local(p).xy().length()),
                    0.0,
                    "bounding radius of sampled points",
                );
                lower[0] = 0.0;
            }
            lower[1] = 0.0;
            upper[1] = TAU;
        }
        let mut n = [0; 3];
        for a in 0..3 {
            if mirror[a] && (a == 2 || !polar) {
                let reach = smaller_exact(upper[a], -lower[a], "intersection of bounding intervals");
                lower[a] = -reach;
                upper[a] = reach;
            }
            let length = upper[a] - lower[a];
            match classify(length, smallest) {
                Comparison::Less | Comparison::Within => return Err(Failure::Shapes),
                Comparison::Greater => {}
            }
            // Nearest whole number with at least one layer. A mirrored axis has pairs.
            let automatic = !matches!(resolution, Resolution::Volume(_));
            if polar && a == 1 {
                let per = (TAU * upper[0] / (pitch * sectors as f64)).round() as usize;
                let per = per.max(if automatic { SECTOR_INTERVALS } else { MIN_PER_SECTOR });
                let multiple = if mirror[0] || mirror[1] { 2 } else { 1 };
                if per > AXIS_LIMIT / sectors {
                    return Err(Failure::Resolution);
                }
                n[a] = per.div_ceil(multiple) * multiple * sectors;
            } else {
                // Align all three axes with complete sibling groups at the starting level.
                let multiple = if adaptive && !polar {
                    let intervals = (size / pitch).round() as usize;
                    intervals.div_ceil(INITIAL_SIDE).next_power_of_two()
                } else if mirror[a] && (a == 2 || !polar) {
                    2
                } else {
                    1
                };
                let count = if automatic && a == 0 && polar && !pole {
                    ((length / pitch).ceil() as usize).max(SECTOR_INTERVALS)
                } else {
                    (length / (pitch * multiple as f64)).round() as usize
                };
                if count > AXIS_LIMIT / multiple {
                    return Err(Failure::Resolution);
                }
                n[a] = count.max(1) * multiple;
                if automatic && !polar && a != 2 && extrude {
                    let short = smaller_exact(upper[0] - lower[0], upper[1] - lower[1], "short side of the section");
                    let count = (length * PROFILE_INTERVALS as f64 / short).round() as usize;
                    n[a] = n[a].max(count.min(AUTOMATIC[AUTOMATIC.len() - 1]).div_ceil(multiple) * multiple);
                }
            }
        }
        if n.into_iter().fold(1usize, usize::saturating_mul) > MAX_VOXELS {
            return Err(Failure::Resolution);
        }
        let support = angle.map(|angle| Printing::new(frame, lower[2], (upper[2] - lower[2]) / n[2] as f64, angle));
        Ok(Self {
            frame,
            n,
            sectors,
            pole,
            cylinder: prism.is_some(),
            block,
            extrude,
            support,
            mirror,
            lower,
            upper,
            refinement: None,
            detail: 1.0,
            pitch,
        })
    }

    /// Bisect every interval for the response check when eight child
    /// bricks per design cell fit in the direct analysis budget. Keep
    /// the source frame, reflection planes and periodic sector boundaries.
    pub(crate) fn verification(&self, study: &crate::Study) -> Option<Self> {
        if self.count() > DIRECT_CELLS / CORNERS
            || !self.uniform()
            || !study.limits.iter().any(|limit| limit.of_response())
        {
            return None;
        }
        let fine = self.bisected();
        (!fine.needs_grading()).then_some(fine)
    }

    /// The same box with every interval split in half.
    fn bisected(&self) -> Self {
        let mut fine = self.clone();
        fine.n = self.n.map(|n| 2 * n);
        fine.pitch *= 0.5;
        if let Some(print) = &mut fine.support {
            print.reach *= 0.5;
        }
        fine
    }

    /// Keep all requested design samples while they fit the direct search budget.
    /// Each eightfold increase beyond that budget doubles the design capacity
    /// and leaves the remaining refinement to subcell integration of the solid.
    /// Only the analysis needs all axial layers of an extruded section.
    pub(crate) fn search(&self) -> Option<Self> {
        if self.polar() || !self.uniform() {
            return None;
        }
        let profile = self.extrude && self.block;
        let mut search = self.clone();
        if profile {
            search.n[2] = search.n[2].min(BENDING_LAYERS);
        }
        let count = search.count();
        if count > DIRECT_CELLS {
            let growth = pm_numerics::cbrt(count as f64 / DIRECT_CELLS as f64);
            let budget = (growth * DIRECT_CELLS as f64) as usize;
            let ratio = count as f64 / budget.min(MAX_CELLS) as f64;
            let factor = if profile {
                pm_numerics::sqrt(ratio)
            } else {
                pm_numerics::cbrt(ratio)
            };
            for (i, n) in search.n.iter_mut().enumerate().take(if profile { 2 } else { 3 }) {
                let multiple = if self.mirror[i] { 2 } else { 1 };
                let intervals = (*n as f64 / (factor * multiple as f64)).round() as usize;
                *n = intervals.max(1) * multiple;
            }
            search.pitch *= factor;
        }
        if search.n == self.n {
            return None;
        }
        if let Some(print) = &mut search.support {
            print.reach *= self.n[2] as f64 / search.n[2] as f64;
        }
        Some(search)
    }

    /// Longest side of the normalized design box in millimetres.
    pub(crate) const REFERENCE_LENGTH: f64 = 200.0;

    /// A uniform sampling of the same volume for Cartesian contouring.
    /// The caller supplies three positive interval counts.
    pub(crate) fn resampled(&self, n: [usize; 3]) -> Self {
        assert!(!self.polar() && !n.contains(&0), "positive Cartesian sampling");
        Self {
            n,
            refinement: None,
            ..self.clone()
        }
    }

    /// Bounds of a free control along an axis. The clearance keeps a fitted skin off
    /// the open sides of the stock, where it would graze the plane of the trim.
    pub(crate) fn clear_span(&self, axis: usize) -> [f64; 2] {
        /// One thousandth of the reference length, far below a visible gap.
        const CLEARANCE: f64 = Grid::REFERENCE_LENGTH / 1000.0;
        let gap = CLEARANCE * self.reference_scale();
        [self.at(axis, 0) + gap, self.at(axis, self.n[axis]) - gap]
    }

    /// One millimetre in the normalized optimization problem, in model millimetres.
    pub(crate) fn reference_scale(&self) -> f64 {
        let size = if self.polar() {
            [2.0 * self.at(0, self.n[0]), 0.0, self.at(2, self.n[2]) - self.at(2, 0)]
        } else {
            array::from_fn(|a| self.at(a, self.n[a]) - self.at(a, 0))
        };
        largest_exact(size, 0.0, "largest physical extent of the fitted box") / Self::REFERENCE_LENGTH
    }

    /// Scale the fit of control nets down to features of the given size in mm. Larger
    /// features than the reference size keep its scale.
    pub(crate) fn resolve_features(&mut self, size: f64) {
        /// Feature size at unit reference scale to which the lengths of the fit refer.
        const FEATURE: f64 = 8.0;
        self.detail = smaller_exact(
            size / (FEATURE * self.reference_scale()),
            1.0,
            "features of the reference size",
        );
    }

    /// One millimetre of the fit of a control net, in model millimetres. The spacing of
    /// the net, its rounding and all steps of the fit are proportional to the features.
    pub(crate) fn net_scale(&self) -> f64 {
        self.reference_scale() * self.detail
    }

    /// Shortest side of the fitted box in mm.
    ///
    /// # Preconditions
    /// The grid is Cartesian.
    pub(crate) fn shortest_side(&self) -> f64 {
        assert!(!self.polar(), "a polar grid has no box sides");
        let size: [f64; 3] = array::from_fn(|a| self.at(a, self.n[a]) - self.at(a, 0));
        smallest_exact(size, f64::INFINITY, "smallest physical extent of the fitted box")
    }

    /// The containing Cartesian cell and trilinear coordinates, clamped to the stock bounds.
    pub(crate) fn locate(&self, local: Vec3) -> (usize, Vec3) {
        let mut cell = [0; 3];
        let fraction = array::from_fn(|a| {
            let mut hi = self.n[a];
            while hi - cell[a] > 1 {
                let mid = (cell[a] + hi) / 2;
                match compare_with_tolerance(local[a], self.at(a, mid), LINEAR_RESOLUTION) {
                    Comparison::Less => hi = mid,
                    Comparison::Within | Comparison::Greater => cell[a] = mid,
                }
            }
            let low = self.at(a, cell[a]);
            clamp_exact(
                (local[a] - low) / (self.at(a, hi) - low),
                0.0,
                1.0,
                "local coordinate inside the nearest brick",
            )
        });
        (self.index(cell), Vec3::from(fraction))
    }

    pub(crate) fn count(&self) -> usize {
        self.n.iter().product()
    }

    pub(crate) fn node_count(&self) -> usize {
        self.n.iter().map(|&n| n + 1).product()
    }

    /// Uniform intervals along each coordinate prior to interface refinement.
    pub(crate) fn uniform(&self) -> bool {
        self.refinement.is_none()
    }

    pub(crate) fn polar(&self) -> bool {
        self.sectors > 1 || self.cylinder
    }

    /// The cell index with x running fastest.
    pub(crate) fn index(&self, [x, y, z]: [usize; 3]) -> usize {
        (z * self.n[1] + y) * self.n[0] + x
    }

    pub(crate) fn coordinates(&self, i: usize) -> [usize; 3] {
        [i % self.n[0], (i / self.n[0]) % self.n[1], i / (self.n[0] * self.n[1])]
    }

    /// Cells sharing one full side, including those across the angular seam.
    pub(crate) fn neighbors(&self, i: usize) -> [Option<usize>; 6] {
        let p = self.coordinates(i);
        array::from_fn(|s| {
            let mut q = p;
            let a = s / 2;
            let count = self.n[a];
            let wrap = self.polar() && a == 1;
            q[a] = match (s % 2, p[a]) {
                (0, 0) if wrap => count - 1,
                (0, 0) => return None,
                (0, v) => v - 1,
                (_, v) if v + 1 < count => v + 1,
                _ if wrap => 0,
                _ => return None,
            };
            Some(self.index(q))
        })
    }

    /// Number of relevant sides when testing exposure of a design site.
    /// Both caps of a swept section are exposed in every through column.
    pub(crate) fn design_sides(&self) -> usize {
        if self.extrude { SIDES.len() - 2 } else { SIDES.len() }
    }

    /// Node IDs collapse the angular seam and every copy on the axis itself.
    pub(crate) fn nodes(&self, i: usize) -> [usize; CORNERS] {
        let p = self.coordinates(i);
        array::from_fn(|corner| {
            let [x, mut y, z] = array::from_fn(|a| p[a] + ((corner >> a) & 1));
            if self.polar() && ((self.pole && x == 0) || y == self.n[1]) {
                y = 0;
            }
            (z * (self.n[1] + 1) + y) * (self.n[0] + 1) + x
        })
    }

    pub(crate) fn position(&self, node: usize) -> Vec3 {
        self.frame.global(self.local_position(node))
    }

    /// Indices of a node in the three ordered coordinate arrays.
    pub(crate) fn node_coordinates(&self, node: usize) -> [usize; 3] {
        let [nx, ny, _] = self.n.map(|n| n + 1);
        [node % nx, (node / nx) % ny, node / (nx * ny)]
    }

    /// Index of the lattice node at three interval bounds of a Cartesian grid.
    pub(crate) fn node(&self, [x, y, z]: [usize; 3]) -> usize {
        let [nx, ny, _] = self.n.map(|n| n + 1);
        x + nx * (y + ny * z)
    }

    /// Element coordinates in a Cartesian frame with the grid axes.
    pub(crate) fn local_position(&self, node: usize) -> Vec3 {
        let indices = self.node_coordinates(node);
        let [x, y, z] = array::from_fn(|a| self.at(a, indices[a]));
        self.cartesian(Vec3::new(x, y, z))
    }

    /// Convert fitted grid coordinates (radius, angle and height on a
    /// polar lattice) to a local point before applying the grid frame.
    pub(crate) fn cartesian(&self, p: Vec3) -> Vec3 {
        let Vec3 { x, y, z } = p;
        if self.polar() {
            let (s, c) = sin_cos(y);
            Vec3::new(x * c, x * s, z)
        } else {
            Vec3::new(x, y, z)
        }
    }

    /// On a circular prism, every retained wall occupies a whole number of radial
    /// layers. Even a partially covered layer must support the original cap.
    pub(crate) fn in_band(&self, i: usize, radius: f64, depth: f64) -> bool {
        let x = self.coordinates(i)[0];
        let r = |index| part_bound(self.lower[0], self.upper[0], self.n[0], index);
        let nearest = clamp_exact(
            radius,
            r(x),
            r(x + 1),
            "project the wall radius onto the radial interval",
        );
        match compare_with_tolerance((radius - nearest).abs(), depth, LINEAR_RESOLUTION) {
            Comparison::Less => true,
            Comparison::Within | Comparison::Greater => false,
        }
    }

    /// The design domain must cut the smoothed skin unless the fitted intervals
    /// and the restored wall already bound the whole solid.
    pub(crate) fn needs_clip(&self, skin: BodyRef<'_>) -> bool {
        if self.block {
            return false;
        }
        if !self.cylinder {
            return true;
        }
        !self.pole
            && !skin.faces().any(|face| {
                let Surface::Cylinder(c) = face.surface() else {
                    return false;
                };
                match compare_with_tolerance(c.radius(), self.lower[0], LINEAR_RESOLUTION) {
                    Comparison::Within => true,
                    Comparison::Less | Comparison::Greater => false,
                }
            })
    }

    /// Projects a faired control point onto the fitted intervals. For a polar grid
    /// the first interval bounds the radius. The axis has no angular coordinate.
    pub(crate) fn confine(&self, p: Vec3, cap: bool) -> Vec3 {
        let local = self.frame.local(p);
        let limit = |a: usize, x| {
            let margin = if self.block || (a == 2 && cap) {
                0.0
            } else {
                RETREAT * (self.upper[a] - self.lower[a]) / self.n[a] as f64
            };
            let lo = if a == 0 && self.pole {
                self.lower[a]
            } else {
                self.lower[a] + margin
            };
            clamp_exact(x, lo, self.upper[a] - margin, "project onto the free interval")
        };
        let z = limit(2, local.z);
        let image = if self.polar() {
            let r = local.xy().length();
            let scale = match classify(r, LINEAR_RESOLUTION) {
                Comparison::Within | Comparison::Less => 1.0,
                Comparison::Greater => limit(0, r) / r,
            };
            Vec3::new(local.x * scale, local.y * scale, z)
        } else {
            Vec3::new(limit(0, local.x), limit(1, local.y), z)
        };
        self.frame.global(image)
    }

    /// All cells differing only by translation share one element stiffness.
    pub(crate) fn template(&self, i: usize) -> usize {
        if let Some(refined) = &self.refinement {
            refined.templates[i]
        } else if self.polar() {
            i % (self.n[0] * self.n[1])
        } else {
            0
        }
    }

    /// One application of each generator. The optional coordinate is the one
    /// reversed by reflection. It determines the side of every corresponding patch.
    fn images(&self, i: usize, mut include: impl FnMut(usize, Option<usize>)) {
        let p = self.coordinates(i);
        let [x, y, z] = p;
        let [_, ny, nz] = self.n;
        if self.extrude {
            include(self.index([x, y, (z + 1) % nz]), None);
        }
        if self.sectors > 1 {
            include(self.index([x, (y + ny / self.sectors) % ny, z]), None);
        }
        for (a, &reflect) in self.mirror.iter().enumerate() {
            if !reflect {
                continue;
            }
            let mut q = p;
            let reverse = if self.polar() && a != 2 {
                let offset = if a == 0 { ny / 2 } else { 0 };
                q[1] = (ny - 1 - y + offset) % ny;
                1
            } else {
                q[a] = self.n[a] - 1 - p[a];
                a
            };
            include(self.index(q), Some(reverse));
        }
    }

    /// The same group action on control net sides. An exposed end of an extrusion
    /// always has the other end as a partner, independently of the layer count.
    pub(crate) fn side_images(&self, i: usize, side: usize, mut include: impl FnMut((usize, usize))) {
        let axis = side / 2;
        self.images(i, |j, reverse| {
            if self.extrude && axis == 2 {
                let [x, y, _] = self.coordinates(j);
                include((self.index([x, y, 0]), 4));
                include((self.index([x, y, self.n[2] - 1]), 5));
            } else {
                include((j, if reverse == Some(axis) { side ^ 1 } else { side }));
            }
        });
    }

    /// Visit each symmetry image of a cell side once, using the caller's
    /// insertion test to skip previously visited orbits. The scratch stack
    /// starts and ends empty.
    ///
    /// # Preconditions
    /// The side belongs to this grid. The insertion test accepts exactly
    /// the first visit to each side and starts with complete orbits.
    ///
    /// # Cost
    /// One visit per newly inserted side and its generating images.
    pub(crate) fn side_orbit(
        &self,
        start: (usize, usize),
        stack: &mut Vec<(usize, usize)>,
        mut insert: impl FnMut((usize, usize)) -> bool,
    ) {
        if insert(start) {
            stack.push(start);
        }
        while let Some((i, s)) = stack.pop() {
            self.side_images(i, s, |at| {
                if insert(at) {
                    stack.push(at);
                }
            });
        }
    }

    /// Whether this layer of the boundary has to share the print bed's planar crease.
    pub(crate) fn flat_end(&self, i: usize, side: usize) -> bool {
        if side / 2 != 2 {
            return false;
        }
        if self.extrude {
            return true;
        }
        if self.support.is_none() {
            return false;
        }
        let z = self.coordinates(i)[2];
        (side == 4 && z == 0) || (self.mirror[2] && side == 5 && z + 1 == self.n[2])
    }

    /// Transitive closure of all simultaneous equality constraints on design variables.
    pub(crate) fn groups(&self) -> Vec<Vec<usize>> {
        let mut sets = DisjointSets::new(self.count());
        for i in 0..self.count() {
            self.images(i, |j, _| sets.union(i, j));
            let [x, _, z] = self.coordinates(i);
            // The innermost wedges have one common edge. A partial set can pinch there.
            if self.pole && x == 0 {
                sets.union(i, self.index([0, 0, z]));
            }
        }
        sets.groups()
    }

    /// Rigid motions of the material masks in the same frame as the group actions.
    /// Two perpendicular radial mirrors already generate a half-turn.
    pub(crate) fn motions(&self) -> Vec<Transform> {
        let turns = if self.polar() && self.mirror[0] && self.mirror[1] && self.sectors.is_multiple_of(2) {
            self.sectors / 2
        } else {
            self.sectors
        };
        let origin = self.frame.origin();
        let mut images = vec![Transform::IDENTITY];
        for i in 1..turns {
            let angle = TAU * i as f64 / self.sectors as f64;
            images.push(Transform::from_rotation_about(origin, self.frame.z(), angle));
        }
        let axes = [self.frame.x(), self.frame.y(), self.frame.z()];
        for (flip, normal) in self.mirror.into_iter().zip(axes) {
            if flip {
                let mirror = Transform::from_reflection(origin, normal);
                for i in 0..images.len() {
                    images.push(images[i].then(&mirror));
                }
            }
        }
        images
    }

    /// The interval of the repeated section along its axis, in local coordinates.
    pub(crate) fn axial_limits(&self) -> [f64; 2] {
        [self.lower[2], self.upper[2]]
    }

    /// The cell below or its immediate neighbours whose centres are reachable at the build angle.
    pub(crate) fn supports(&self, i: usize, centers: &[Vec3]) -> Vec<usize> {
        let Some(Printing { reach, .. }) = self.support else {
            return Vec::new();
        };
        let Some(below) = self.neighbors(i)[4] else {
            return Vec::new();
        };
        let mut support = vec![below];
        let sides = self.neighbors(below);
        for j in sides[..4].iter().flatten().copied() {
            let gap = centers[j].dist(centers[below]);
            match compare_with_tolerance(gap, reach, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => support.push(j),
                Comparison::Greater => {}
            }
        }
        support
    }
}
