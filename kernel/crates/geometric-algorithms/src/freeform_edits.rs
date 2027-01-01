//! The edits of a Freeform ([`freeform_edited`]): fields of displacements over the square of a Face, each a B-spline
//! in the space of the net it was made on ([`EditEntry`]), expressed in the space of the current base net B, summed,
//! and projected onto the displacements that move no control point a held Edge binds: S = B + Π_V(D).
//!
//! **An entry.** A node (i, j) of its space within the index distance r of a picked node moves by (1 − (d / (r + 1))²)²
//! of the offset, d the distance in (i, j) to the nearest picked node; the offset is given in the axes of a frame: the
//! world, a plane, the Surface (the unit derivative by s, the normal × it, the outward normal of B at the node's
//! Greville place), or the rows of the net through the node ([`freeform_rows`]). Mirrored about a plane, the node
//! σ(i, j) moves by the mirrored displacement, σ the symmetry of the square that the mirror makes of the nodes of B; a
//! node σ keeps moves by the symmetric part.
//!
//! | The space of the entry against the current one | How its field is expressed |
//! |---|---|
//! | the same | identity |
//! | contained in it ([`KnotVector::contains_space`]) | exactly, by refinement ([`refined_net`]) |
//! | other | least squares at the places of the current space; reported as replaced |
//!
//! **The layer** ([`EditLayer`]) is a displacement per control point of its space in the axes of the Surface there,
//! added after the entries and expressed by the same table. **A stroke** ([`EditStroke`]) comes after the layer and
//! names control points of the current net: a move, which is an entry; a turn or a scaling of the picked control points
//! about a centre ([`EditTransform`]); or an evening out, which draws the picked control points towards the net that
//! runs most evenly with all others held. Each acts on the net the edits before it made. What the strokes move of the
//! control points no held Edge binds is summed up with the layer into one layer of the current space
//! ([`FreeformEdited::layer`]), which alone makes the same net as the layer and the strokes.
//!
//! **A mirrored stroke** moves every control point by the side whose picks are nearer to it, so that a picked control
//! point goes exactly where the stroke sends it, whether its image is picked as well or not:
//!
//! | The control point k against its image σ(k) | How k moves |
//! |---|---|
//! | k is nearer to a pick | by its own displacement |
//! | σ(k) is nearer | by the mirrored displacement of σ(k) |
//! | equally near, or k = σ(k) | by the mean of both, the symmetric part |
//!
//! A mirrored entry adds the two displacements instead, but for k = σ(k).

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{
    Frame, KnotVector, Motion, NurbsError, NurbsSurface, SurfaceEval, greville_abscissae, net_value, refined_net,
};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance, sqrt};

use crate::fair_net::fairest_net;
use crate::freeform::{FreeformFitError, NetSpace, Places};

/// The axes an offset, a turn or a scaling is given in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EditFrame {
    /// The axes of the world.
    World,
    /// At every node the unit derivative of B by s, the outward normal × it, and the outward normal.
    Surface,
    /// At every node the directions of the two rows of control points through it and the outward normal of B there
    /// ([`freeform_rows`]), of the net before the edit.
    Rows,
    /// The x axis, the y axis and the normal of a plane, unit vectors at right angles.
    Plane {
        /// The x axis.
        x: Vec3,
        /// The y axis.
        y: Vec3,
        /// The normal.
        normal: Vec3,
    },
}

/// A plane an entry is mirrored about: a point of it and its unit normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mirror {
    /// A point of the plane.
    pub origin: Vec3,
    /// The unit normal of the plane.
    pub normal: Vec3,
}

impl Mirror {
    /// The mirror image of the point `p`.
    fn point(&self, p: Vec3) -> Vec3 {
        p - self.normal * (2.0 * (p - self.origin).dot(self.normal))
    }

    /// The mirror image of the displacement `d`.
    fn vector(&self, d: Vec3) -> Vec3 {
        d - self.normal * (2.0 * d.dot(self.normal))
    }
}

/// An edit: picked nodes of a space moved by an offset with a falloff, mirrored or not.
///
/// Invariant: every node lies in the space; the radius is not negative. Established by the parameter check of the
/// feature.
#[derive(Clone, Debug, PartialEq)]
pub struct EditEntry {
    /// The space of the net the entry was made on.
    pub space: NetSpace,
    /// The picked nodes (i, j), i along s.
    pub nodes: Vec<[usize; 2]>,
    /// The axes of the offset.
    pub frame: EditFrame,
    /// The offset in the axes of the frame, in mm.
    pub offset: Vec3,
    /// The falloff in nodes.
    pub radius: f64,
    /// The plane the entry is mirrored about, if any.
    pub mirror: Option<Mirror>,
}

/// What a stroke does to the picked control points about a centre. An axis is one of the frame of the stroke, by its
/// index 0, 1 or 2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NetMotion {
    /// They turn about an axis through the centre.
    Turn {
        /// The axis.
        axis: usize,
        /// The angle in radians, counter-clockwise looking against the axis.
        angle: f64,
    },
    /// They are stretched away from the centre.
    Scale {
        /// The axis along which alone they are, what lies at right angles to it staying; none for all directions alike.
        axis: Option<usize>,
        /// The factor: 1 changes nothing, 0 brings them into the plane through the centre at right angles to the axis,
        /// or into the centre.
        factor: f64,
    },
}

/// Picked control points turned or stretched together about a centre, by one map of space for all of them. A control
/// point around them follows by the motion weighted with the falloff of an entry ([`Motion::weighted`]).
///
/// Invariant: the picked nodes, at least one, `at` and the centre lie in the space, an axis is below 3, the numbers are
/// finite, the falloff and the factor not negative. Established by the parameter check of the feature.
#[derive(Clone, Debug, PartialEq)]
pub struct EditTransform {
    /// The space of the current net.
    pub space: NetSpace,
    /// The picked nodes (i, j), i along s.
    pub nodes: Vec<[usize; 2]>,
    /// The axes of the motion.
    pub frame: EditFrame,
    /// The node whose axes count where those of the frame differ from node to node.
    pub at: [usize; 2],
    /// The node that is the centre; none for the middle of the picked nodes.
    pub centre: Option<[usize; 2]>,
    /// The motion.
    pub motion: NetMotion,
    /// The falloff in nodes.
    pub radius: f64,
    /// The plane the stroke is mirrored about, if any.
    pub mirror: Option<Mirror>,
}

/// A displacement for every control point of a net.
///
/// Invariant: one displacement per control point of `space`, row by row. Established by the parameter check of the
/// feature.
#[derive(Clone, Debug, PartialEq)]
pub struct EditLayer {
    /// The space of the net the layer was made on.
    pub space: NetSpace,
    /// Per control point the displacement along the axes of [`EditFrame::Surface`] there, in mm.
    pub displacements: Vec<Vec3>,
}

/// The part of an evening out that is applied.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Evening {
    /// All of it.
    Full,
    /// The part along the normal of B: the shape gets even, the rows stay where they lie on the Surface.
    Height,
    /// The part in the tangent plane of B: the rows get even within the Surface, the shape stays but for what
    /// sliding along its curvature changes.
    Flow,
}

/// A change of the net that is not part of the layer yet.
///
/// Invariant: the picked nodes lie in the space, the share in [0, 1]. Established by the parameter check of the
/// feature.
#[derive(Clone, Debug, PartialEq)]
pub enum EditStroke {
    /// Picked control points moved.
    Move(EditEntry),
    /// Picked control points turned or stretched.
    Transform(EditTransform),
    /// Picked control points drawn towards the net that runs most evenly.
    Even {
        /// The space of the current net.
        space: NetSpace,
        /// The picked control points (i, j), i along s.
        nodes: Vec<[usize; 2]>,
        /// The part that is applied.
        part: Evening,
        /// How far they go: 0 not at all, 1 all the way.
        share: f64,
    },
}

/// The edits of a net, in the order they apply.
#[derive(Clone, Copy, Debug, Default)]
pub struct FreeformEdits<'a> {
    /// The enabled entries, in the order of the list.
    pub entries: &'a [EditEntry],
    /// The layer.
    pub layer: Option<&'a EditLayer>,
    /// The strokes after the layer.
    pub strokes: &'a [EditStroke],
}

/// The edits a net folds with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FoldingEdit {
    /// The first entry whose sum with the ones before is not regular.
    Entry(usize),
    /// The layer, or a stroke after it.
    Layer,
}

/// Why the edits cannot be applied.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FreeformEditError {
    /// The knots of the space of an entry are refused.
    Space {
        /// The entry, by its index in the list.
        entry: usize,
        /// Why.
        error: NurbsError,
    },
    /// The Face is not symmetric to the plane of a mirrored entry in its space.
    NotSymmetric {
        /// The entry.
        entry: usize,
    },
    /// The edited net is not regular.
    Folds {
        /// The edit from which on it folds.
        edit: FoldingEdit,
    },
    /// A least squares into the current space, or the most even net, has no unique solution.
    Singular,
}

/// What an entry did in the current net.
#[derive(Clone, Debug, PartialEq)]
pub struct EntryReport {
    /// The control points of the current net its displacement moves, row by row, the bound ones included.
    pub moved: Vec<usize>,
    /// |Π_V(D_e)| / |D_e| over the control points; none for an entry that moves nothing.
    pub kept: Option<f64>,
    /// Whether its field was expressed by least squares, its space not contained in the current one.
    pub replaced: bool,
}

/// The edited net S = B + Π_V(D) and what each entry did.
#[derive(Clone, Debug)]
pub struct FreeformEdited {
    /// The net S, regular.
    pub surface: NurbsSurface,
    /// Per entry, in the order of the list.
    pub entries: Vec<EntryReport>,
    /// The layer and the strokes after it as one layer of the current space; none where there are neither.
    pub layer: Option<EditLayer>,
    /// The share of the displacements of the last stroke that the bound control points leave, as [`EntryReport::kept`].
    pub stroke_kept: Option<f64>,
}

/// The frames of `base` at the Greville places of the space of `knots`, row by row: per node the unit derivative by s,
/// the outward normal × it and the outward normal (S_s × S_t of a base net is outward by its construction).
///
/// # Preconditions
/// `base` is regular over [0, 1]² (its derivatives by s and t are not parallel at the places).
///
/// # Cost
/// One evaluation of the first derivatives per node.
pub fn freeform_frames(base: &NurbsSurface, knots: &[Arc<KnotVector>; 2]) -> Vec<[Vec3; 3]> {
    let [gu, gv] = [0, 1].map(|d| greville_abscissae(knots[d].degree(), knots[d].knots(), false));
    gu.iter()
        .flat_map(|&s| gv.iter().map(move |&t| (s, t)))
        .map(|(s, t)| {
            let d = base.derivatives(s, t, 1);
            let normal = d.normal().expect("a regular net has a normal at every place");
            let u = d
                .at(1, 0)
                .normalized()
                .expect("a regular net has a derivative at every place");
            [u, normal.cross(u), normal]
        })
        .collect()
}

/// The axes along the rows of a net, row by row: per control point the direction of the row through it along the first
/// index, that along the second, and the outward normal of the base net there. The direction of a row is the one from
/// the control point before to the one after, at an end of the row from or to its neighbour; so at a corner of the net
/// both run along its sides. The two need not stand at right angles. Where these control points coincide, the axis
/// of the Surface takes the place of the direction.
///
/// # Parameters
/// - `counts`: the number of control points along the first and the second index.
/// - `points`: the control points of the net.
/// - `frames`: the axes of the Surface at its control points ([`freeform_frames`]).
///
/// # Returns
/// Unit vectors.
///
/// # Preconditions
/// `points` and `frames` have one item per control point.
///
/// # Cost
/// O(control points).
///
/// # Examples
/// ```
/// use pm_geometric_algorithms::freeform_rows;
/// use pm_numerics::Vec3;
///
/// // A square of 2 × 2 control points whose last one is drawn along x: its rows run along the sides there.
/// let points = [Vec3::ZERO, Vec3::Y, Vec3::X, Vec3::new(2.0, 1.0, 0.0)];
/// let rows = freeform_rows([2, 2], &points, &[[Vec3::X, Vec3::Y, Vec3::Z]; 4]);
/// assert_eq!(rows[0], [Vec3::X, Vec3::Y, Vec3::Z]);
/// assert!((rows[3][1].x - rows[3][1].y).abs() < 1e-12, "at 45 degrees");
/// ```
pub fn freeform_rows(counts: [usize; 2], points: &[Vec3], frames: &[[Vec3; 3]]) -> Vec<[Vec3; 3]> {
    let [nu, nv] = counts;
    assert!(
        points.len() == nu * nv && frames.len() == nu * nv,
        "a point and a frame per control point of {nu} × {nv}"
    );
    let direction = |before: usize, after: usize, otherwise: Vec3| {
        let (from, to) = (points[before], points[after]);
        match from.coincides(to, LINEAR_RESOLUTION) {
            true => otherwise,
            false => (to - from).normalized().unwrap_or(otherwise),
        }
    };
    (0..nu * nv)
        .map(|k| {
            let (i, j) = (k / nv, k % nv);
            let [u, v, normal] = frames[k];
            [
                direction(i.saturating_sub(1) * nv + j, (i + 1).min(nu - 1) * nv + j, u),
                direction(i * nv + j.saturating_sub(1), i * nv + (j + 1).min(nv - 1), v),
                normal,
            ]
        })
        .collect()
}

/// The axes of a frame at the nodes of a space.
enum NodeAxes {
    /// The same at every node.
    Same([Vec3; 3]),
    /// Per node, row by row.
    Each(Vec<[Vec3; 3]>),
}

impl NodeAxes {
    /// The axes of `frame` at the nodes of the space of `own`, for the net `net` in the space of `base`.
    ///
    /// # Errors
    /// [`FreeformEditError::Singular`] where the net has no unique nearest one in another space `own`, whose rows count.
    fn of(
        frame: &EditFrame,
        base: &NurbsSurface,
        net: &[Vec3],
        own: &[Arc<KnotVector>; 2],
    ) -> Result<NodeAxes, FreeformEditError> {
        Ok(match frame {
            EditFrame::World => NodeAxes::Same([Vec3::X, Vec3::Y, Vec3::Z]),
            EditFrame::Plane { x, y, normal } => NodeAxes::Same([*x, *y, *normal]),
            EditFrame::Surface => NodeAxes::Each(freeform_frames(base, own)),
            EditFrame::Rows => {
                let counts = [own[0].count(), own[1].count()];
                let frames = freeform_frames(base, own);
                let (u, v) = (base.u_knots(), base.v_knots());
                NodeAxes::Each(match *u == own[0] && *v == own[1] {
                    true => freeform_rows(counts, net, &frames),
                    false => {
                        let there = expressed(own, |s, t| net_value(u, v, net, s, t));
                        freeform_rows(counts, &there.map_err(|_| FreeformEditError::Singular)?, &frames)
                    }
                })
            }
        })
    }

    /// The axes at the node `k`.
    fn at(&self, k: usize) -> [Vec3; 3] {
        match self {
            NodeAxes::Same(axes) => *axes,
            NodeAxes::Each(axes) => axes[k],
        }
    }
}

/// How a node lies to the picked ones that reach it.
#[derive(Clone, Copy)]
struct Reached {
    /// The square of its distance in (i, j) from the nearest of them.
    squared: usize,
    /// The share of the edit it takes.
    weight: f64,
}

/// Per node of a space of `counts` nodes how the picked `nodes` reach it with the falloff `radius` (see the module);
/// none beyond it.
fn falloff([nu, nv]: [usize; 2], nodes: &[[usize; 2]], radius: f64) -> Vec<Option<Reached>> {
    let nearest = |i: usize, j: usize| {
        let squares = nodes.iter().map(|&[a, b]| a.abs_diff(i).pow(2) + b.abs_diff(j).pow(2));
        squares.min()
    };
    (0..nu * nv)
        .map(|k| {
            let squared = nearest(k / nv, k % nv)?;
            let d = sqrt(squared as f64);
            let beyond = compare_exact(
                d,
                radius,
                "a distance of nodes of the grid against the radius the user gave: no measured quantity",
            ) == Ordering::Greater;
            let r = d / (radius + 1.0);
            (!beyond).then_some(Reached {
                squared,
                weight: (1.0 - r * r) * (1.0 - r * r),
            })
        })
        .collect()
}

/// What the two sides of a mirror give a node both reach.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Meeting {
    /// The sum of both: the rule of an entry.
    Sum,
    /// What the nearer side gives, the mean where they are equally near: the rule of a stroke.
    Nearer,
}

/// The displacements `field` of the nodes that `reached` says, mirrored about `mirror` (see the module).
///
/// # Errors
/// [`FreeformEditError::NotSymmetric`] with `index` where the mirror makes no symmetry of the square of the nodes of B.
fn mirrored(
    field: Vec<Vec3>,
    reached: &[Option<Reached>],
    base: &NurbsSurface,
    knots: &[Arc<KnotVector>; 2],
    mirror: &Mirror,
    index: usize,
    meeting: Meeting,
) -> Result<Vec<Vec3>, FreeformEditError> {
    let sigma = symmetry(base, knots, mirror).ok_or(FreeformEditError::NotSymmetric { entry: index })?;
    let far = |k: usize| reached[k].map_or(usize::MAX, |r| r.squared);
    Ok((0..field.len())
        .map(|k| {
            let image = mirror.vector(field[sigma[k]]);
            match (sigma[k] == k, meeting) {
                (true, _) => (field[k] + image) * 0.5,
                (false, Meeting::Sum) => field[k] + image,
                (false, Meeting::Nearer) => match far(k).cmp(&far(sigma[k])) {
                    Ordering::Less => field[k],
                    Ordering::Greater => image,
                    Ordering::Equal => (field[k] + image) * 0.5,
                },
            }
        })
        .collect())
}

/// The displacements of `entry` at the nodes of its own space, mirrored where it is by the rule of an entry (see the
/// module).
///
/// # Parameters
/// - `index`: the entry, for the errors.
/// - `base`: the base net B.
/// - `net`: the control points of the net before the entry, in the space of B, whose rows count for
///   [`EditFrame::Rows`].
///
/// # Errors
/// [`FreeformEditError::Space`] for knots the kernel refuses; [`FreeformEditError::NotSymmetric`] where the mirror
/// makes no symmetry of the square of the nodes of B; [`FreeformEditError::Singular`] where the rows of the net have no
/// unique counterpart in the space of the entry.
///
/// # Preconditions
/// The nodes of the entry lie in its space; `net` has one point per control point of B.
///
/// # Cost
/// O(N · picked nodes) for the falloff and, mirrored, O(N²) for the symmetry, N the nodes of the space.
pub fn entry_displacements(
    entry: &EditEntry,
    index: usize,
    base: &NurbsSurface,
    net: &[Vec3],
) -> Result<Vec<Vec3>, FreeformEditError> {
    moved(entry, index, base, net, Meeting::Sum)
}

/// As [`entry_displacements`], mirrored by the rule `meeting`.
fn moved(
    entry: &EditEntry,
    index: usize,
    base: &NurbsSurface,
    net: &[Vec3],
    meeting: Meeting,
) -> Result<Vec<Vec3>, FreeformEditError> {
    let knots = entry
        .space
        .knots()
        .map_err(|error| FreeformEditError::Space { entry: index, error })?;
    let counts = entry.space.counts();
    let [nu, nv] = counts;
    assert!(
        entry.nodes.iter().all(|&[i, j]| i < nu && j < nv),
        "the nodes of an entry lie in its space of {nu} × {nv}"
    );
    let axes = NodeAxes::of(&entry.frame, base, net, &knots)?;
    let reached = falloff(counts, &entry.nodes, entry.radius);
    let field = reached
        .iter()
        .enumerate()
        .map(|(k, reached)| {
            reached.map_or(Vec3::ZERO, |reached| {
                let [x, y, z] = axes.at(k);
                (x * entry.offset.x + y * entry.offset.y + z * entry.offset.z) * reached.weight
            })
        })
        .collect();
    match &entry.mirror {
        Some(mirror) => mirrored(field, &reached, base, &knots, mirror, index, meeting),
        None => Ok(field),
    }
}

/// The displacements of the turn or scaling `stroke` of the net with the control points `net`, in the space of `base`,
/// mirrored where it is by the rule of a stroke (see the module); `index` names it in the errors.
///
/// # Errors
/// [`FreeformEditError::NotSymmetric`] as [`entry_displacements`].
///
/// # Preconditions
/// Those of [`EditTransform`]; its space is that of `base`.
fn transformed(
    stroke: &EditTransform,
    index: usize,
    base: &NurbsSurface,
    net: &[Vec3],
) -> Result<Vec<Vec3>, FreeformEditError> {
    let knots = [Arc::clone(base.u_knots()), Arc::clone(base.v_knots())];
    let counts = stroke.space.counts();
    let [nu, nv] = counts;
    let named = stroke.nodes.iter().chain([&stroke.at]).chain(&stroke.centre);
    assert!(
        counts == [knots[0].count(), knots[1].count()]
            && !stroke.nodes.is_empty()
            && named.into_iter().all(|&[i, j]| i < nu && j < nv),
        "a turn or a scaling names control points of the current net of {nu} × {nv}"
    );
    let point = |[i, j]: [usize; 2]| net[i * nv + j];
    let centre = stroke.centre.map(point).unwrap_or_else(|| {
        let sum = stroke.nodes.iter().fold(Vec3::ZERO, |sum, &node| sum + point(node));
        sum * (1.0 / stroke.nodes.len() as f64)
    });
    let axes = NodeAxes::of(&stroke.frame, base, net, &knots)?.at(stroke.at[0] * nv + stroke.at[1]);
    let motion = match stroke.motion {
        NetMotion::Turn { axis, angle } => Motion::Rotation {
            pivot: centre,
            axis: axes[axis],
            angle,
        },
        NetMotion::Scale { axis: None, factor } => Motion::Scaling {
            frame: Frame::from_axes(centre, Vec3::X, Vec3::Y, Vec3::Z),
            factors: [factor; 3],
        },
        NetMotion::Scale {
            axis: Some(axis),
            factor,
        } => Motion::Scaling {
            frame: Frame::new(centre, axes[axis], axes[axis].any_perpendicular())
                .expect("a direction at right angles to the axis is not parallel to it"),
            factors: [1.0, 1.0, factor],
        },
    };
    let reached = falloff(counts, &stroke.nodes, stroke.radius);
    let field = reached
        .iter()
        .zip(net)
        .map(|(reached, &p)| reached.map_or(Vec3::ZERO, |reached| motion.weighted(reached.weight).map().apply(p) - p))
        .collect();
    match &stroke.mirror {
        Some(mirror) => mirrored(field, &reached, base, &knots, mirror, index, Meeting::Nearer),
        None => Ok(field),
    }
}

/// A symmetry of the square of nodes: the node (i, j) of nu × nv nodes onto its image, none where the symmetry needs a
/// square of nodes (nu = nv) and they are not.
type SquareSymmetry = fn(usize, usize, usize, usize) -> Option<(usize, usize)>;

/// The symmetry σ of the square of nodes of `knots` that `mirror` makes of B: the node of the space nearest to the
/// mirror image of each node of B at its Greville place, unique by [`compare_with_tolerance`] at the linear resolution,
/// and the map of the nodes one of the eight symmetries of the square. None otherwise.
fn symmetry(base: &NurbsSurface, knots: &[Arc<KnotVector>; 2], mirror: &Mirror) -> Option<Vec<usize>> {
    let [gu, gv] = [0, 1].map(|d| greville_abscissae(knots[d].degree(), knots[d].knots(), false));
    let (nu, nv) = (gu.len(), gv.len());
    let nodes: Vec<Vec3> = gu
        .iter()
        .flat_map(|&s| gv.iter().map(move |&t| base.eval(s, t)))
        .collect();
    let mut sigma = Vec::with_capacity(nodes.len());
    for node in &nodes {
        let image = mirror.point(*node);
        // The nearest node and the distance of the second nearest, in one pass.
        let (mut nearest, mut best, mut second) = (0, f64::INFINITY, f64::INFINITY);
        for (k, other) in nodes.iter().enumerate() {
            let d = other.dist(image);
            if compare_exact(d, best, "distances of one pass, the same numbers compared") == Ordering::Less {
                (nearest, best, second) = (k, d, best);
            } else if compare_exact(d, second, "distances of one pass, the same numbers compared") == Ordering::Less {
                second = d;
            }
        }
        match nodes.len() {
            1 => sigma.push(nearest),
            _ => match compare_with_tolerance(best, second, LINEAR_RESOLUTION) {
                Comparison::Less => sigma.push(nearest),
                Comparison::Within | Comparison::Greater => return None,
            },
        }
    }
    let squares: [SquareSymmetry; 8] = [
        |i, j, _, _| Some((i, j)),
        |i, j, nu, _| Some((nu - 1 - i, j)),
        |i, j, _, nv| Some((i, nv - 1 - j)),
        |i, j, nu, nv| Some((nu - 1 - i, nv - 1 - j)),
        |i, j, nu, nv| (nu == nv).then_some((j, i)),
        |i, j, nu, nv| (nu == nv).then_some((nu - 1 - j, nv - 1 - i)),
        |i, j, nu, nv| (nu == nv).then_some((j, nv - 1 - i)),
        |i, j, nu, nv| (nu == nv).then_some((nu - 1 - j, i)),
    ];
    squares
        .iter()
        .any(|square| (0..nu * nv).all(|k| square(k / nv, k % nv, nu, nv).is_some_and(|(i, j)| sigma[k] == i * nv + j)))
        .then_some(sigma)
}

/// The edited net of a base: the displacements of every entry, then of the layer, then of every stroke, expressed in
/// the space of `base` (see the module) and summed, the ones of the `bound` control points dropped, and added to the
/// base.
///
/// # Parameters
/// - `base`: the base net B.
/// - `space`: its space.
/// - `bound`: per control point of B whether a held Edge binds it.
/// - `edits`: the entries, the layer and the strokes.
///
/// # Returns
/// The net S, per entry what it moved, and the layer that the layer and the strokes add up to.
///
/// # Errors
/// As [`entry_displacements`]; [`FreeformEditError::Singular`] where a least squares or the most even net has no unique
/// solution; [`FreeformEditError::Folds`] with the first edit whose sum with the ones before folds the net.
///
/// # Preconditions
/// `bound` has one entry per control point of `base`, which is not rational and clamped over [0, 1]², in the space
/// `space`; an evening out names control points of `space`.
///
/// # Cost
/// Per edit its displacements, their refinement or least squares, and a proof of regularity of the sum
/// ([`NurbsSurface::new_from`] B); a second proof per entry only where the sum folds.
pub fn freeform_edited(
    base: &NurbsSurface,
    space: NetSpace,
    bound: &[bool],
    edits: &FreeformEdits<'_>,
) -> Result<FreeformEdited, FreeformEditError> {
    let knots = [Arc::clone(base.u_knots()), Arc::clone(base.v_knots())];
    assert_eq!(bound.len(), base.points().len(), "a flag per control point of the base");
    let mut total = vec![Vec3::ZERO; bound.len()];
    let add_free = |sum: &mut [Vec3], field: &[Vec3]| {
        for ((sum, d), b) in sum.iter_mut().zip(field).zip(bound) {
            if !b {
                *sum = *sum + *d;
            }
        }
    };
    let mut sums = Vec::with_capacity(edits.entries.len());
    let mut reports = Vec::with_capacity(edits.entries.len());
    for (index, entry) in edits.entries.iter().enumerate() {
        let own = entry_displacements(entry, index, base, &moved_by(base, &total))?;
        let (field, replaced) = in_space(&knots, entry.space, own, index)?;
        reports.push(report_of(&field, bound, replaced));
        add_free(&mut total, &field);
        sums.push(total.clone());
    }
    let (layer, stroke_kept) = match edits.layer.is_some() || !edits.strokes.is_empty() {
        true => {
            let (displacements, kept) = with_layer(base, &knots, bound, edits, &mut total, &add_free)?;
            (Some(EditLayer { space, displacements }), kept)
        }
        false => (None, None),
    };
    let with = |displacements: &[Vec3]| {
        let points = moved_by(base, displacements);
        NurbsSurface::new_from(base, Arc::clone(&knots[0]), Arc::clone(&knots[1]), points, Vec::new())
    };
    match with(&total) {
        Ok(surface) => Ok(FreeformEdited {
            surface,
            entries: reports,
            layer,
            stroke_kept,
        }),
        Err(_) => Err(FreeformEditError::Folds {
            edit: match (sums.iter().position(|sum| with(sum).is_err()), sums.len(), &layer) {
                (Some(entry), _, _) => FoldingEdit::Entry(entry),
                (None, _, Some(_)) | (None, 0, None) => FoldingEdit::Layer,
                (None, entries, None) => FoldingEdit::Entry(entries - 1),
            },
        }),
    }
}

/// The control points of `base` moved by `displacements`, one per control point.
fn moved_by(base: &NurbsSurface, displacements: &[Vec3]) -> Vec<Vec3> {
    base.points().iter().zip(displacements).map(|(p, d)| *p + *d).collect()
}

/// Adds the layer and the strokes to `total`, and gives the displacements of the one layer of the current space they
/// add up to, with the share the bound control points leave of the last stroke ([`FreeformEdited::stroke_kept`]): those
/// of the layer, and those of the strokes at the control points no held Edge binds. A layer of the current space keeps
/// its numbers exactly where no stroke adds to them.
fn with_layer(
    base: &NurbsSurface,
    knots: &[Arc<KnotVector>; 2],
    bound: &[bool],
    edits: &FreeformEdits<'_>,
    total: &mut [Vec3],
    add_free: &impl Fn(&mut [Vec3], &[Vec3]),
) -> Result<(Vec<Vec3>, Option<f64>), FreeformEditError> {
    let first_stroke = edits.entries.len();
    let frames = freeform_frames(base, knots);
    // The displacements of a field in the axes of the Surface at the control points.
    let in_axes = |field: &[Vec3]| -> Vec<Vec3> {
        let along = |(d, [u, v, n]): (&Vec3, &[Vec3; 3])| Vec3::new(d.dot(*u), d.dot(*v), d.dot(*n));
        field.iter().zip(&frames).map(along).collect()
    };
    let mut own = vec![Vec3::ZERO; total.len()];
    if let Some(layer) = edits.layer {
        let space = layer.space.knots().map_err(|error| FreeformEditError::Space {
            entry: first_stroke,
            error,
        })?;
        assert_eq!(
            layer.displacements.len(),
            space[0].count() * space[1].count(),
            "a layer has a displacement per control point of its space"
        );
        let in_world = |frames: &[[Vec3; 3]]| -> Vec<Vec3> {
            frames
                .iter()
                .zip(&layer.displacements)
                .map(|([u, v, n], d)| *u * d.x + *v * d.y + *n * d.z)
                .collect()
        };
        let (field, displacements) = match space == *knots {
            true => (in_world(&frames), layer.displacements.clone()),
            false => {
                let moved = in_world(&freeform_frames(base, &space));
                let field = in_space(knots, layer.space, moved, first_stroke)?.0;
                let displacements = in_axes(&field);
                (field, displacements)
            }
        };
        add_free(total, &field);
        own = displacements;
    }
    let mut kept = None;
    for (k, stroke) in edits.strokes.iter().enumerate() {
        let net = moved_by(base, total);
        let field = match stroke {
            EditStroke::Move(entry) => {
                let own = moved(entry, first_stroke + k, base, &net, Meeting::Nearer)?;
                in_space(knots, entry.space, own, first_stroke + k)?.0
            }
            EditStroke::Transform(stroke) => transformed(stroke, first_stroke + k, base, &net)?,
            EditStroke::Even {
                space,
                nodes,
                part,
                share,
            } => {
                let [nu, nv] = space.counts();
                assert!(
                    [nu, nv] == [knots[0].count(), knots[1].count()] && nodes.iter().all(|&[i, j]| i < nu && j < nv),
                    "an evening out names control points of the current net"
                );
                let mut free = vec![false; nu * nv];
                for &[i, j] in nodes {
                    free[i * nv + j] = !bound[i * nv + j];
                }
                let even = fairest_net(knots, &net, &free).map_err(|_| FreeformEditError::Singular)?;
                even.iter()
                    .zip(&net)
                    .zip(&frames)
                    .map(|((to, from), [_, _, n])| {
                        let d = (*to - *from) * *share;
                        match part {
                            Evening::Full => d,
                            Evening::Height => *n * d.dot(*n),
                            Evening::Flow => d.perpendicular_to(*n),
                        }
                    })
                    .collect()
            }
        };
        kept = report_of(&field, bound, false).kept;
        add_free(total, &field);
        add_free(&mut own, &in_axes(&field));
    }
    Ok((own, kept))
}

/// The field of the displacements `own` of the control points of `space` in the space of `knots`, and whether it was
/// expressed by least squares (see the module).
fn in_space(
    knots: &[Arc<KnotVector>; 2],
    space: NetSpace,
    own: Vec<Vec3>,
    index: usize,
) -> Result<(Vec<Vec3>, bool), FreeformEditError> {
    let from = space
        .knots()
        .map_err(|error| FreeformEditError::Space { entry: index, error })?;
    if from == *knots {
        return Ok((own, false));
    }
    match knots[0].contains_space(&from[0]) && knots[1].contains_space(&from[1]) {
        true => Ok((refined_net(&from[0], &from[1], &own, &knots[0], &knots[1]), false)),
        false => expressed(knots, |s, t| net_value(&from[0], &from[1], &own, s, t))
            .map(|field| (field, true))
            .map_err(|_| FreeformEditError::Singular),
    }
}

/// What the field of an entry moves and how much of it the held Edges leave.
fn report_of(field: &[Vec3], bound: &[bool], replaced: bool) -> EntryReport {
    let moved = (0..field.len())
        .filter(|&k| {
            compare_exact(
                field[k].length(),
                0.0,
                "a displacement as computed: a node no field reaches is zero",
            ) == Ordering::Greater
        })
        .collect();
    let norm = |of: &dyn Fn(usize) -> bool| {
        let squares = (0..field.len()).filter(|&k| of(k)).map(|k| field[k].dot(field[k]));
        sqrt(squares.sum::<f64>())
    };
    let whole = norm(&|_| true);
    let kept = match compare_exact(whole, 0.0, "a norm of displacements, zero only where none moves") {
        Ordering::Greater => Some(norm(&|k| !bound[k]) / whole),
        Ordering::Equal | Ordering::Less => None,
    };
    EntryReport { moved, kept, replaced }
}

/// The field `value` of another space expressed in the space of `knots` by least squares at its places.
fn expressed(knots: &[Arc<KnotVector>; 2], value: impl Fn(f64, f64) -> Vec3) -> Result<Vec<Vec3>, FreeformFitError> {
    let places = Places::of(knots);
    let fit = Places::with_values([Arc::clone(&knots[0]), Arc::clone(&knots[1])], places, value);
    let count = knots[0].count() * knots[1].count();
    let mut net = vec![Vec3::ZERO; count];
    fit.fit_free(&mut net, &vec![false; count])?;
    Ok(net)
}
