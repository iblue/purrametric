//! The surface of a cage as a function of its positions: [`Layout::surface`] builds the complex, [`Layout::update`]
//! recomputes what the vertices that moved reach and shares the rest with the previous complex.
//!
//! Every face is a surface of one of three kinds: a rectangle (bicubic, one knot interval of width 1 per cell, clamped
//! at the ends of a direction that does not close and periodic in one that does), the patch of a cell of a cap (degree
//! 5 × 5, one knot interval) and the frame of a cell of a corner sector (degree 3 × 3, one knot interval).

use std::sync::{Arc, OnceLock};

use pm_errors::{Bug, BugKind};
use pm_geometry::{Curve, KnotVector, NurbsCurve, NurbsError, NurbsSurface, ParameterAxis, SurfaceEval, clamp_ends};
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Range, Vec3, classify};
use pm_trace::Module;

use crate::cap::Cap;
use crate::complex::{Complex, ComplexEdge, ComplexFace, Component};
use crate::frame::{CAP_DEGREE, CAP_ORDER, CellPoints, FRAME_DEGREE, FRAME_ORDER, FanPoints, Frames, SpokePoints};
use crate::ids::CageFaceId;
use crate::layout::{FanData, Geometry, Layout, RECTANGLE_DEGREE};
use crate::store::PointStore;
use crate::subd_error::SubdError;

/// The knots of the clamped surface of one cell in a direction: one interval from 0 to 1.
fn single_interval(degree: usize) -> Arc<KnotVector> {
    static KNOTS: [OnceLock<Arc<KnotVector>>; 2] = [OnceLock::new(), OnceLock::new()];
    let slot = &KNOTS[usize::from(degree == CAP_DEGREE)];
    Arc::clone(slot.get_or_init(|| {
        let mut knots = vec![0.0; degree + 1];
        knots.extend(vec![1.0; degree + 1]);
        Arc::new(KnotVector::new(degree, knots, false).expect("one clamped interval is a knot vector"))
    }))
}

/// The knots and the control points of a rectangle in one direction, brought to clamped knots by knot insertion at the
/// ends if the direction does not close, or the knots of a period if it does.
///
/// # Parameters
/// - `cells`: the number of cells in the direction.
/// - `periodic`: whether the band closes in the direction.
/// - `lines`: the lines of control points along the direction, each as (point, weight 1), in the order of the net; the
///   uniform bicubic B-spline whose pieces the cells are.
///
/// # Returns
/// The knot vector of the direction; the lines are changed to the control points over it.
fn direction_knots(
    cells: usize,
    periodic: bool,
    lines: &mut [Vec<(Vec3, f64)>],
) -> Result<Arc<KnotVector>, NurbsError> {
    if periodic {
        let knots: Vec<f64> = (0..=cells).map(|k| k as f64).collect();
        return Ok(Arc::new(KnotVector::new(RECTANGLE_DEGREE, knots, true)?));
    }
    let degree = RECTANGLE_DEGREE as i64;
    let mut knots: Vec<f64> = (-degree..=cells as i64 + degree).map(|k| k as f64).collect();
    clamp_ends(RECTANGLE_DEGREE, &mut knots, lines, 0.0, cells as f64);
    Ok(Arc::new(KnotVector::new(RECTANGLE_DEGREE, knots, false)?))
}

/// The bicubic surface of a rectangle of cells from its net of control points.
///
/// # Parameters
/// - `net`: the control points row by row along u: (m + 3) × (n + 3), or m (n) points in a periodic direction.
/// - `size`: the number of cells m and n.
/// - `periodic`: the directions in which the band closes.
/// - `previous`: the surface of the same rectangle before a move of some of its points, if there is one: its proofs of
///   regularity are taken where the points are the same.
///
/// # Errors
/// [`NurbsError::Singular`] where the surface is not regular.
///
/// # Cost
/// The knot insertions at the ends (a few points per row and column) and the regularity check of the pairs of knot
/// intervals that `previous` does not prove.
fn rectangle_surface(
    net: &[Vec3],
    size: [usize; 2],
    periodic: [bool; 2],
    previous: Option<&NurbsSurface>,
) -> Result<NurbsSurface, NurbsError> {
    let count = |cells: usize, periodic: bool| if periodic { cells } else { cells + RECTANGLE_DEGREE };
    let (nu, nv) = (count(size[0], periodic[0]), count(size[1], periodic[1]));
    assert_eq!(net.len(), nu * nv, "a rectangle has its net");
    let mut points = net.to_vec();
    let mut columns: Vec<Vec<(Vec3, f64)>> = (0..nv)
        .map(|j| (0..nu).map(|i| (points[i * nv + j], 1.0)).collect())
        .collect();
    let u_knots = direction_knots(size[0], periodic[0], &mut columns)?;
    let nu = columns[0].len();
    for (j, column) in columns.iter().enumerate() {
        for (i, point) in column.iter().enumerate() {
            points[i * nv + j] = point.0;
        }
    }
    let mut rows: Vec<Vec<(Vec3, f64)>> = (0..nu)
        .map(|i| (0..nv).map(|j| (points[i * nv + j], 1.0)).collect())
        .collect();
    let v_knots = direction_knots(size[1], periodic[1], &mut rows)?;
    let nv = rows[0].len();
    let ordered: Vec<Vec3> = rows.iter().flat_map(|row| row.iter().map(|point| point.0)).collect();
    debug_assert_eq!(ordered.len(), nu * nv);
    surface_of(previous, u_knots, v_knots, ordered)
}

/// The surface of the knots and control points, taking the proofs of regularity from `previous` where it has the same
/// piece (an update of a face: the surface of the same face before the move).
fn surface_of(
    previous: Option<&NurbsSurface>,
    u_knots: Arc<KnotVector>,
    v_knots: Arc<KnotVector>,
    points: Vec<Vec3>,
) -> Result<NurbsSurface, NurbsError> {
    match previous {
        Some(previous) => NurbsSurface::new_from(previous, u_knots, v_knots, points, Vec::new()),
        None => NurbsSurface::new(u_knots, v_knots, points, Vec::new()),
    }
}

/// Where the points of the store of a layout are read from while the faces are made: from a list of all of them, made
/// at once where every point is read, or computed from the positions of the vertices where only some are.
///
/// Invariant: a point is the same from either, to the bit: the sum of the terms of its stencil in their order.
#[derive(Clone, Copy)]
enum Points<'a> {
    /// The points of the store, all of them.
    All(&'a [Vec3]),
    /// The stencils of the store and the positions they are applied to as a point is asked for.
    Asked {
        store: &'a PointStore,
        positions: &'a [Vec3],
    },
}

impl Points<'_> {
    /// The point `point` of the store.
    ///
    /// # Cost
    /// O(1) from a list, O(the terms of its stencil) where asked for.
    fn at(&self, point: u32) -> Vec3 {
        match self {
            Points::All(points) => points[point as usize],
            Points::Asked { store, positions } => store.position(point as usize, positions),
        }
    }
}

/// The caps of the fans of a layout at some positions, made on first use.
struct Caps<'a> {
    layout: &'a Layout,
    points: Points<'a>,
    made: Vec<Option<Cap<Vec3>>>,
}

impl<'a> Caps<'a> {
    fn new(layout: &'a Layout, points: Points<'a>) -> Caps<'a> {
        Caps {
            layout,
            points,
            made: vec![None; layout.fans.len()],
        }
    }

    /// The cap of fan `fan`: the table applied to the frames of its points.
    fn of(&mut self, fan: usize) -> &Cap<Vec3> {
        let (layout, points) = (self.layout, self.points);
        self.made[fan].get_or_insert_with(|| {
            let data: &FanData = &layout.fans[fan];
            let at = |p: u32| points.at(p);
            let spokes = data
                .spokes
                .iter()
                .map(|s| SpokePoints {
                    first: at(s[0]),
                    second: at(s[1]),
                })
                .collect();
            let cells = data
                .cells
                .iter()
                .map(|c| CellPoints {
                    p11: at(c[0]),
                    p21: at(c[1]),
                    p12: at(c[2]),
                    p22: at(c[3]),
                })
                .collect();
            let fan_points = FanPoints::new(data.shape, at(data.centre), at(data.limit), spokes, cells);
            Cap::of(&Frames::new(&fan_points))
        })
    }
}

impl Layout {
    /// The cage faces of a patch as handles.
    fn cage_faces_of(&self, patch: usize) -> Vec<CageFaceId> {
        self.patches[patch]
            .cage_faces
            .iter()
            .map(|&f| self.cage.face_ids[f as usize])
            .collect()
    }

    /// The surface of one face for the points of the store, taking the proofs of regularity from the surface of the
    /// same face before (`previous`) where the points of a piece are the same.
    fn face_surface(
        &self,
        patch: usize,
        points: Points<'_>,
        caps: &mut Caps<'_>,
        previous: Option<&NurbsSurface>,
    ) -> Result<NurbsSurface, SubdError> {
        let result = match &self.patches[patch].geometry {
            Geometry::Rectangle {
                size, periodic, net, ..
            } => {
                let net: Vec<Vec3> = net.iter().map(|&p| points.at(p)).collect();
                rectangle_surface(&net, *size, *periodic, previous)
            }
            Geometry::Cell { fan, cell } => {
                let cell = *cell as usize;
                match caps.of(*fan as usize) {
                    Cap::Quintic(nets) => {
                        let net: Vec<Vec3> = nets[cell].iter().flatten().copied().collect();
                        debug_assert_eq!(net.len(), CAP_ORDER * CAP_ORDER);
                        surface_of(previous, single_interval(CAP_DEGREE), single_interval(CAP_DEGREE), net)
                    }
                    Cap::Frames(nets) => {
                        let net: Vec<Vec3> = nets[cell].iter().flatten().copied().collect();
                        debug_assert_eq!(net.len(), FRAME_ORDER * FRAME_ORDER);
                        surface_of(
                            previous,
                            single_interval(FRAME_DEGREE),
                            single_interval(FRAME_DEGREE),
                            net,
                        )
                    }
                }
            }
        };
        match result {
            Ok(surface) => Ok(surface),
            Err(NurbsError::Singular(_)) => Err(SubdError::Fold {
                faces: self.cage_faces_of(patch),
            }),
            Err(other) => Bug::raise(
                BugKind::Check,
                Module::Subd,
                Vec::new(),
                format!("the control points of a face of a cage make no surface: {other:?}"),
            ),
        }
    }

    /// The face of the complex for a patch; `previous` is the face of the patch before a move, if there is one.
    fn face(
        &self,
        patch: usize,
        points: Points<'_>,
        caps: &mut Caps<'_>,
        reversed: bool,
        previous: Option<&ComplexFace>,
    ) -> Result<Arc<ComplexFace>, SubdError> {
        let data = &self.patches[patch];
        Ok(Arc::new(ComplexFace {
            surface: Arc::new(self.face_surface(patch, points, caps, previous.map(|face| face.surface.as_ref()))?),
            key: data.key,
            kind: data.kind,
            sides: Arc::clone(&data.sides),
            reversed,
        }))
    }

    /// Whether the faces of component `component` of the cage are to be reversed: its signed volume is negative. A
    /// component with a boundary has no volume and is not reversed.
    ///
    /// # Errors
    /// [`SubdError::ZeroVolume`] for a closed component whose volume is zero within the resolution of the volume of its
    /// size (the diagonal of its box), with its first face.
    ///
    /// # Cost
    /// O(the faces of the component).
    fn component_reversed(&self, component: usize, positions: &[Vec3]) -> Result<bool, SubdError> {
        if !self.cage.component_closed[component] {
            return Ok(false);
        }
        let faces = self.inverse.component_faces.of(component);
        let mut six_volume = 0.0;
        let mut around: Option<Box3> = None;
        for &f in faces {
            let corners = self.cage.face_corners(f as usize);
            let first = positions[corners[0] as usize];
            let sum: f64 = corners[1..]
                .windows(2)
                .map(|pair| first.dot(positions[pair[0] as usize].cross(positions[pair[1] as usize])))
                .sum();
            six_volume += sum;
            let face_box = Box3::from_points(corners.iter().map(|&v| positions[v as usize]));
            around = Some(match around {
                Some(known) => known.union(&face_box),
                None => face_box,
            });
        }
        let volume = six_volume / SIX;
        let size = around.map_or(0.0, |b| b.diagonal());
        // A volume is a length times an area: its resolution is the linear resolution times the area of the size.
        match classify(volume, LINEAR_RESOLUTION * size * size) {
            Comparison::Greater => Ok(false),
            Comparison::Less => Ok(true),
            Comparison::Within => Err(SubdError::ZeroVolume {
                face: self.cage.face_ids[*faces.first().expect("a component has a face") as usize],
            }),
        }
    }

    /// Whether the faces of every component are to be reversed, or the first closed component that has no volume.
    fn orientation(&self, positions: &[Vec3]) -> Result<Vec<bool>, SubdError> {
        (0..self.cage.component_closed.len())
            .map(|component| self.component_reversed(component, positions))
            .collect()
    }

    /// The faces among `faces`, which are dense indices in ascending order, with two vertices that coincide: their
    /// cells have no extent.
    fn degenerate_faces(&self, positions: &[Vec3], faces: impl Iterator<Item = usize>) -> Vec<CageFaceId> {
        faces
            .filter(|&f| {
                let corners = self.cage.face_corners(f);
                corners.iter().enumerate().any(|(k, &a)| {
                    corners[k + 1..]
                        .iter()
                        .any(|&b| positions[a as usize].coincides(positions[b as usize], LINEAR_RESOLUTION))
                })
            })
            .map(|f| self.cage.face_ids[f])
            .collect()
    }

    /// The surface of the cage at `positions`.
    ///
    /// # Parameters
    /// - `positions`: the position of every vertex of the cage, by dense index ([`Cage::positions`](crate::Cage::positions)).
    ///
    /// # Returns
    /// The complex: a face per rectangle of cells and per cell of a cap, the edges and vertices they meet in, and the
    /// components. The surface of a face is bicubic with one knot interval of width 1 per cell, clamped by knot insertion
    /// at the ends of a direction in which the band does not close and periodic in one in which it does; a cell of a cap
    /// is one interval of degree 5 × 5, a cell of a corner sector one of degree 3 × 3.
    ///
    /// # Errors
    /// [`SubdError::Degenerate`] for faces of the cage whose vertices coincide, [`SubdError::ZeroVolume`] for a closed
    /// component without volume, [`SubdError::Fold`] for a surface that is not regular, with the faces of the cage it
    /// lies over.
    ///
    /// # Preconditions
    /// `positions` has an entry for every vertex of the cage the layout was built from.
    ///
    /// # Cost
    /// The stencils applied (one multiply-add per term), the knot insertion and the regularity check of every surface,
    /// the cap tables applied to the frames of every fan.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [3, 3, 3],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// // The surface of a closed cage is closed: one component, of the characteristic of a sphere.
    /// assert_eq!(complex.components().len(), 1);
    /// assert!(complex.components()[0].closed);
    /// assert_eq!(complex.euler_characteristic(), 2);
    /// ```
    pub fn surface(&self, positions: &[Vec3]) -> Result<Complex, SubdError> {
        assert_eq!(
            positions.len(),
            self.cage.vertex_ids.len(),
            "a position per vertex of the cage"
        );
        let degenerate = self.degenerate_faces(positions, 0..self.cage.face_count());
        if !degenerate.is_empty() {
            return Err(SubdError::Degenerate { faces: degenerate });
        }
        let reversed = self.orientation(positions)?;
        let points = self.store.positions(positions);
        let mut caps = Caps::new(self, Points::All(&points));
        let mut faces = Vec::with_capacity(self.patches.len());
        for (index, patch) in self.patches.iter().enumerate() {
            faces.push(self.face(
                index,
                Points::All(&points),
                &mut caps,
                reversed[patch.component as usize],
                None,
            )?);
        }
        let edges: Vec<Arc<ComplexEdge>> = (0..self.edges.len()).map(|e| Arc::new(self.edge(e, &faces))).collect();
        let vertices = (0..self.vertices.len()).map(|v| self.vertex(v, &faces)).collect();
        Ok(self.assemble(positions, faces, edges, vertices, reversed))
    }

    /// The complex of the cage after the vertices `moved` moved, from the complex before.
    ///
    /// Every face that reads a point whose stencil reads a moved vertex is built again, taking the proofs of regularity
    /// of its pieces from the face before where their control points are the same, and so is every edge and vertex of
    /// such a face; all the others are those of `previous`, shared. Only the faces of the cage at a moved vertex are
    /// checked for coinciding corners, and only the components of the cage with a moved vertex for their volume. The
    /// result is that of [`Layout::surface`] for `positions`, bit by bit: the points are sums of the same terms in the
    /// same order.
    ///
    /// # Parameters
    /// - `previous`: the complex of the cage before the move, made by this layout.
    /// - `positions`: the positions after the move, by dense index.
    /// - `moved`: the dense indices of the vertices whose position differs from the one `previous` was made for.
    ///
    /// # Errors
    /// As [`Layout::surface`].
    ///
    /// # Preconditions
    /// `previous` was made by this layout; every vertex whose position differs is in `moved`.
    ///
    /// # Cost
    /// The faces, edges and vertices the moved vertices reach, each made again from the points its stencils give; the
    /// proof of regularity only for the pieces of a face whose control points moved; for a drag of a hundred vertices
    /// of a cage of 10⁴ faces a few hundred faces. A copy of the lists of the faces, the edges and the vertices of the
    /// complex before, O(faces + edges) shared references; the components with a moved vertex have their volume
    /// summed again, O(their faces).
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [3, 3, 3],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let mut positions = cage.positions();
    /// let before = layout.surface(&positions).expect("a box");
    /// positions[0] = positions[0] + Vec3::new(-0.05, -0.05, -0.05);
    /// let after = layout.update(&before, &positions, &[0]).expect("a box with a corner moved");
    /// // The faces far from the corner are those of the complex before.
    /// let shared = before.faces().iter().zip(after.faces()).filter(|(a, b)| Arc::ptr_eq(a, b)).count();
    /// assert!(shared > 0 && shared < before.faces().len());
    /// ```
    pub fn update(&self, previous: &Complex, positions: &[Vec3], moved: &[usize]) -> Result<Complex, SubdError> {
        assert_eq!(
            positions.len(),
            self.cage.vertex_ids.len(),
            "a position per vertex of the cage"
        );
        assert_eq!(
            previous.faces().len(),
            self.patches.len(),
            "the complex before was made by this layout"
        );
        // A face of the cage the moved vertices are not at has the corners it had, which did not coincide.
        let mut at_moved: Vec<u32> = moved
            .iter()
            .flat_map(|&v| self.inverse.vertex_faces.of(v).iter().copied())
            .collect();
        at_moved.sort_unstable();
        at_moved.dedup();
        let degenerate = self.degenerate_faces(positions, at_moved.iter().map(|&f| f as usize));
        if !degenerate.is_empty() {
            return Err(SubdError::Degenerate { faces: degenerate });
        }
        // The volume of a component changes only where a vertex of it moved.
        let mut moved_components: Vec<u32> = at_moved.iter().map(|&f| self.cage.face_component[f as usize]).collect();
        moved_components.sort_unstable();
        moved_components.dedup();
        let mut reversed = previous.component_reversed.clone();
        let mut turned: Vec<u32> = Vec::new();
        for &component in &moved_components {
            let now = self.component_reversed(component as usize, positions)?;
            if now != reversed[component as usize] {
                reversed[component as usize] = now;
                turned.push(component);
            }
        }
        let mut touched_points: Vec<u32> = moved
            .iter()
            .flat_map(|&v| self.inverse.vertex_points.of(v).iter().copied())
            .collect();
        touched_points.sort_unstable();
        touched_points.dedup();
        let mut touched_patches: Vec<u32> = touched_points
            .iter()
            .flat_map(|&p| self.inverse.point_patches.of(p as usize).iter().copied())
            .collect();
        // Every face of a component that turned over is made again.
        if !turned.is_empty() {
            for range in &self.components {
                if turned.contains(&self.patches[range.start].component) {
                    touched_patches.extend(range.start as u32..range.end as u32);
                }
            }
        }
        touched_patches.sort_unstable();
        touched_patches.dedup();

        let points = Points::Asked {
            store: &self.store,
            positions,
        };
        let mut caps = Caps::new(self, points);
        let mut faces = previous.faces().to_vec();
        for &patch in &touched_patches {
            let index = patch as usize;
            faces[index] = self.face(
                index,
                points,
                &mut caps,
                reversed[self.patches[index].component as usize],
                Some(&previous.faces()[index]),
            )?;
        }
        let mut edges = previous.edges.clone();
        let mut vertices = previous.vertices.clone();
        for &patch in &touched_patches {
            for &e in self.inverse.patch_edges.of(patch as usize) {
                edges[e as usize] = Arc::new(self.edge(e as usize, &faces));
            }
        }
        for &patch in &touched_patches {
            for &v in self.inverse.patch_vertices.of(patch as usize) {
                vertices[v as usize] = self.vertex(v as usize, &faces);
            }
        }
        Ok(self.assemble(positions, faces, edges, vertices, reversed))
    }

    /// The edge `edge` of the complex: the iso-curve of the surface of its owner along the side it lies on, and the
    /// range it covers.
    fn edge(&self, edge: usize, faces: &[Arc<ComplexFace>]) -> ComplexEdge {
        let spec = &self.edges[edge];
        let surface = &faces[spec.owner as usize].surface;
        let range = surface.knot_range();
        let (axis, at) = match spec.side {
            0 => (ParameterAxis::U, range.min.y),
            1 => (ParameterAxis::V, range.max.x),
            2 => (ParameterAxis::U, range.max.y),
            _ => (ParameterAxis::V, range.min.x),
        };
        let curve: NurbsCurve = match surface.parameter_line(axis, at) {
            // The iso-curve was made for this edge: nobody else holds it, and it is taken without a copy.
            Some(Curve::Nurbs(curve)) => Arc::try_unwrap(curve).unwrap_or_else(|shared| (*shared).clone()),
            other => Bug::raise(
                BugKind::Check,
                Module::Subd,
                Vec::new(),
                format!("the side of a face of a cage has no iso-curve of NURBS form: {other:?}"),
            ),
        };
        ComplexEdge {
            curve,
            range: Range::new(spec.t0, spec.t1),
            ends: spec.ends.map(|[a, b]| [a as usize, b as usize]),
            sharp: spec.sharp,
        }
    }

    /// The point of vertex `vertex` of the complex: the corner of the surface of the face it is a corner of.
    fn vertex(&self, vertex: usize, faces: &[Arc<ComplexFace>]) -> Vec3 {
        let spec = &self.vertices[vertex];
        let surface = &faces[spec.patch as usize].surface;
        let range = surface.knot_range();
        let (u, v) = match spec.corner {
            0 => (range.min.x, range.min.y),
            1 => (range.max.x, range.min.y),
            2 => (range.max.x, range.max.y),
            _ => (range.min.x, range.max.y),
        };
        surface.eval(u, v)
    }

    /// The complex from its parts: the components are the runs of faces of one component of the cage.
    fn assemble(
        &self,
        positions: &[Vec3],
        faces: Vec<Arc<ComplexFace>>,
        edges: Vec<Arc<ComplexEdge>>,
        vertices: Vec<Vec3>,
        component_reversed: Vec<bool>,
    ) -> Complex {
        let components = self
            .components
            .iter()
            .map(|range| Component {
                faces: range.clone(),
                closed: self.cage.component_closed[self.patches[range.start].component as usize],
            })
            .collect();
        Complex {
            components,
            surface: Arc::new(pm_geometry::SubdSurface {
                cage: Arc::clone(&self.cage.control),
                positions: positions.to_vec(),
                patches: faces,
                smooth_pairs: Arc::clone(&self.smooth_pairs),
                per_cage_face: self.option == crate::SubdFaces::PerCageFace,
            }),
            edges,
            vertices,
            component_reversed,
        }
    }
}

/// Six times the volume of a tetrahedron is the triple product of its edges from one corner: the sixth that turns the
/// sum of triple products into a volume.
const SIX: f64 = 6.0;
