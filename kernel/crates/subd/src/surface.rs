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
///
/// # Errors
/// [`NurbsError::Singular`] where the surface is not regular.
///
/// # Cost
/// The knot insertions at the ends (a few points per row and column) and the regularity check of the surface.
fn rectangle_surface(net: &[Vec3], size: [usize; 2], periodic: [bool; 2]) -> Result<NurbsSurface, NurbsError> {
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
    NurbsSurface::new(u_knots, v_knots, ordered, Vec::new())
}

/// The caps of the fans of a layout at some positions, made on first use.
struct Caps<'a> {
    layout: &'a Layout,
    points: &'a [Vec3],
    made: Vec<Option<Cap<Vec3>>>,
}

impl<'a> Caps<'a> {
    fn new(layout: &'a Layout, points: &'a [Vec3]) -> Caps<'a> {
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
            let at = |p: u32| points[p as usize];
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

    /// The surface of one face for the points of the store.
    fn face_surface(&self, patch: usize, points: &[Vec3], caps: &mut Caps<'_>) -> Result<NurbsSurface, SubdError> {
        let result = match &self.patches[patch].geometry {
            Geometry::Rectangle {
                size, periodic, net, ..
            } => {
                let net: Vec<Vec3> = net.iter().map(|&p| points[p as usize]).collect();
                rectangle_surface(&net, *size, *periodic)
            }
            Geometry::Cell { fan, cell } => {
                let cell = *cell as usize;
                match caps.of(*fan as usize) {
                    Cap::Quintic(nets) => {
                        let net: Vec<Vec3> = nets[cell].iter().flatten().copied().collect();
                        debug_assert_eq!(net.len(), CAP_ORDER * CAP_ORDER);
                        NurbsSurface::new(
                            single_interval(CAP_DEGREE),
                            single_interval(CAP_DEGREE),
                            net,
                            Vec::new(),
                        )
                    }
                    Cap::Frames(nets) => {
                        let net: Vec<Vec3> = nets[cell].iter().flatten().copied().collect();
                        debug_assert_eq!(net.len(), FRAME_ORDER * FRAME_ORDER);
                        NurbsSurface::new(
                            single_interval(FRAME_DEGREE),
                            single_interval(FRAME_DEGREE),
                            net,
                            Vec::new(),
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

    /// The face of the complex for a patch.
    fn face(
        &self,
        patch: usize,
        points: &[Vec3],
        caps: &mut Caps<'_>,
        reversed: bool,
    ) -> Result<Arc<ComplexFace>, SubdError> {
        let data = &self.patches[patch];
        Ok(Arc::new(ComplexFace {
            surface: self.face_surface(patch, points, caps)?,
            key: data.key,
            kind: data.kind,
            sides: data.sides.clone(),
            reversed,
        }))
    }

    /// The signed volume of every component of the cage (zero where the component has a boundary: it is of no use there)
    /// and its size, the diagonal of its box.
    fn component_volumes(&self, positions: &[Vec3]) -> Vec<(f64, f64)> {
        let components = self.cage.component_closed.len();
        let mut six_volumes = vec![0.0; components];
        for f in 0..self.cage.face_count() {
            let corners = self.cage.face_corners(f);
            let first = positions[corners[0] as usize];
            let sum: f64 = corners[1..]
                .windows(2)
                .map(|pair| first.dot(positions[pair[0] as usize].cross(positions[pair[1] as usize])))
                .sum();
            six_volumes[self.cage.face_component[f] as usize] += sum;
        }
        let mut boxes: Vec<Option<Box3>> = vec![None; components];
        for f in 0..self.cage.face_count() {
            let component = self.cage.face_component[f] as usize;
            let corners = self.cage.face_corners(f).iter().map(|&v| positions[v as usize]);
            let around = Box3::from_points(corners);
            boxes[component] = Some(match boxes[component] {
                Some(known) => known.union(&around),
                None => around,
            });
        }
        six_volumes
            .iter()
            .zip(&boxes)
            .map(|(&six, b)| (six / SIX, b.map_or(0.0, |b| b.diagonal())))
            .collect()
    }

    /// Whether the faces of every component are to be reversed, or the first closed component that has no volume.
    fn orientation(&self, positions: &[Vec3]) -> Result<Vec<bool>, SubdError> {
        let mut reversed = Vec::new();
        for (component, &(volume, size)) in self.component_volumes(positions).iter().enumerate() {
            if !self.cage.component_closed[component] {
                reversed.push(false);
                continue;
            }
            // A volume is a length times an area: its resolution is the linear resolution times the area of the size.
            match classify(volume, LINEAR_RESOLUTION * size * size) {
                Comparison::Greater => reversed.push(false),
                Comparison::Less => reversed.push(true),
                Comparison::Within => {
                    let face = (0..self.cage.face_count())
                        .find(|&f| self.cage.face_component[f] as usize == component)
                        .expect("a component has a face");
                    return Err(SubdError::ZeroVolume {
                        face: self.cage.face_ids[face],
                    });
                }
            }
        }
        Ok(reversed)
    }

    /// The faces of the cage with two vertices that coincide: their cells have no extent.
    fn degenerate_faces(&self, positions: &[Vec3]) -> Vec<CageFaceId> {
        (0..self.cage.face_count())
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
        let degenerate = self.degenerate_faces(positions);
        if !degenerate.is_empty() {
            return Err(SubdError::Degenerate { faces: degenerate });
        }
        let reversed = self.orientation(positions)?;
        let points = Arc::new(self.store.positions(positions));
        let mut caps = Caps::new(self, &points);
        let mut faces = Vec::with_capacity(self.patches.len());
        for (index, patch) in self.patches.iter().enumerate() {
            faces.push(self.face(index, &points, &mut caps, reversed[patch.component as usize])?);
        }
        let edges: Vec<Arc<ComplexEdge>> = (0..self.edges.len()).map(|e| Arc::new(self.edge(e, &faces))).collect();
        let vertices = (0..self.vertices.len()).map(|v| self.vertex(v, &faces)).collect();
        Ok(self.assemble(faces, edges, vertices, points, reversed))
    }

    /// The complex of the cage after the vertices `moved` moved, from the complex before.
    ///
    /// Every point whose stencil reads a moved vertex is computed again, every face that reads such a point is built
    /// again, and so is every edge and vertex of such a face; all the others are those of `previous`, shared. The result is
    /// that of [`Layout::surface`] for `positions`, bit by bit: the points are sums of the same terms in the same order.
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
    /// A copy of the points of the layout, the terms of the points the moved vertices reach, and the faces, edges and
    /// vertices those points reach; for a drag of a hundred vertices of a cage of 10⁴ faces a few hundred faces.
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
            previous.faces.len(),
            self.patches.len(),
            "the complex before was made by this layout"
        );
        let degenerate = self.degenerate_faces(positions);
        if !degenerate.is_empty() {
            return Err(SubdError::Degenerate { faces: degenerate });
        }
        let reversed = self.orientation(positions)?;
        let mut points = (*previous.points).clone();
        let mut touched_points: Vec<u32> = moved
            .iter()
            .flat_map(|&v| self.inverse.vertex_points.of(v).iter().copied())
            .collect();
        touched_points.sort_unstable();
        touched_points.dedup();
        for &p in &touched_points {
            points[p as usize] = self.store.position(p as usize, positions);
        }
        let mut touched_patches: Vec<u32> = touched_points
            .iter()
            .flat_map(|&p| self.inverse.point_patches.of(p as usize).iter().copied())
            .collect();
        for (index, patch) in self.patches.iter().enumerate() {
            if reversed[patch.component as usize] != previous.component_reversed[patch.component as usize] {
                touched_patches.push(index as u32);
            }
        }
        touched_patches.sort_unstable();
        touched_patches.dedup();

        let points = Arc::new(points);
        let mut caps = Caps::new(self, &points);
        let mut faces = previous.faces.clone();
        let mut rebuilt = vec![false; faces.len()];
        for &patch in &touched_patches {
            let index = patch as usize;
            faces[index] = self.face(
                index,
                &points,
                &mut caps,
                reversed[self.patches[index].component as usize],
            )?;
            rebuilt[index] = true;
        }
        let mut edges = previous.edges.clone();
        for (e, edge) in self.edges.iter().enumerate() {
            if rebuilt[edge.owner as usize] {
                edges[e] = Arc::new(self.edge(e, &faces));
            }
        }
        let mut vertices = previous.vertices.clone();
        for (v, vertex) in self.vertices.iter().enumerate() {
            if rebuilt[vertex.patch as usize] {
                vertices[v] = self.vertex(v, &faces);
            }
        }
        Ok(self.assemble(faces, edges, vertices, points, reversed))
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
            Some(Curve::Nurbs(curve)) => (*curve).clone(),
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
        faces: Vec<Arc<ComplexFace>>,
        edges: Vec<Arc<ComplexEdge>>,
        vertices: Vec<Vec3>,
        points: Arc<Vec<Vec3>>,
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
            faces,
            edges,
            vertices,
            points,
            component_reversed,
        }
    }
}

/// Six times the volume of a tetrahedron is the triple product of its edges from one corner: the sixth that turns the
/// sum of triple products into a volume.
const SIX: f64 = 6.0;
