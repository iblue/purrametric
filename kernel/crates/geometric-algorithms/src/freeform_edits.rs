//! The edits of a Freeform ([`freeform_edited`]): fields of displacements over the square of a Face, each a B-spline
//! in the space of the net it was made on ([`EditEntry`]), expressed in the space of the current base net B, summed,
//! and projected onto the displacements that move no control point a held Edge binds: S = B + Π_V(D).
//!
//! **An entry.** A node (i, j) of its space within the index distance r of a picked node moves by (1 − (d / (r + 1))²)²
//! of the offset, d the distance in (i, j) to the nearest picked node; the offset is given in the axes of a frame:
//! the world, a plane, or the Surface (the unit derivative by s, the normal × it, the outward normal of B at the
//! node's Greville place). Mirrored about a plane, the node σ(i, j) moves by the mirrored displacement, σ the symmetry
//! of the square that the mirror makes of the nodes of B; a node σ keeps moves by the symmetric part.
//!
//! | The space of the entry against the current one | How its field is expressed |
//! |---|---|
//! | the same | identity |
//! | contained in it ([`KnotVector::contains_space`]) | exactly, by refinement ([`refined_net`]) |
//! | other | least squares at the places of the current space; reported as replaced |

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometry::{KnotVector, NurbsError, NurbsSurface, SurfaceEval, greville_abscissae, net_value, refined_net};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance, sqrt};

use crate::freeform::{FreeformFitError, NetSpace, Places};

/// The axes an offset of an entry is given in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EditFrame {
    /// The axes of the world.
    World,
    /// At every node the unit derivative of B by s, the outward normal × it, and the outward normal.
    Surface,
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
    /// The edited net is not regular: the entries up to `entry` fold it.
    Folds {
        /// The first entry whose sum with the ones before is not regular.
        entry: usize,
    },
    /// A least squares into the current space has no unique solution.
    Singular {
        /// The entry.
        entry: usize,
    },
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

/// The displacements of `entry` at the nodes of its own space, mirrored where it is (see the module).
///
/// # Errors
/// [`FreeformEditError::Space`] for knots the kernel refuses; [`FreeformEditError::NotSymmetric`] where the mirror
/// makes no symmetry of the square of the nodes of B.
///
/// # Preconditions
/// The nodes of the entry lie in its space.
///
/// # Cost
/// O(N · picked nodes) for the falloff and, mirrored, O(N²) for the symmetry, N the nodes of the space.
pub fn entry_displacements(
    entry: &EditEntry,
    index: usize,
    base: &NurbsSurface,
) -> Result<Vec<Vec3>, FreeformEditError> {
    let knots = entry
        .space
        .knots()
        .map_err(|error| FreeformEditError::Space { entry: index, error })?;
    let [nu, nv] = entry.space.counts();
    assert!(
        entry.nodes.iter().all(|&[i, j]| i < nu && j < nv),
        "the nodes of an entry lie in its space of {nu} × {nv}"
    );
    let frames = match entry.frame {
        EditFrame::Surface => Some(freeform_frames(base, &knots)),
        EditFrame::World | EditFrame::Plane { .. } => None,
    };
    let mut displacements = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        for j in 0..nv {
            let squared = entry
                .nodes
                .iter()
                .map(|&[a, b]| a.abs_diff(i).pow(2) + b.abs_diff(j).pow(2))
                .min();
            let d = squared.map_or(f64::INFINITY, |squared| sqrt(squared as f64));
            let reached = compare_exact(
                d,
                entry.radius,
                "a distance of nodes of the grid against the radius the user gave: no measured quantity",
            ) != Ordering::Greater;
            let weight = match reached {
                true => {
                    let r = d / (entry.radius + 1.0);
                    (1.0 - r * r) * (1.0 - r * r)
                }
                false => 0.0,
            };
            let [dx, dy, dz] = [entry.offset.x, entry.offset.y, entry.offset.z];
            let offset = match (&entry.frame, &frames) {
                (EditFrame::Surface, Some(frames)) => {
                    let [u, v, n] = frames[i * nv + j];
                    u * dx + v * dy + n * dz
                }
                (EditFrame::Plane { x, y, normal }, _) => *x * dx + *y * dy + *normal * dz,
                _ => entry.offset,
            };
            displacements.push(offset * weight);
        }
    }
    let Some(mirror) = entry.mirror else {
        return Ok(displacements);
    };
    let sigma = symmetry(base, &knots, &mirror).ok_or(FreeformEditError::NotSymmetric { entry: index })?;
    Ok((0..nu * nv)
        .map(|k| match sigma[k] == k {
            true => (displacements[k] + mirror.vector(displacements[k])) * 0.5,
            false => displacements[k] + mirror.vector(displacements[sigma[k]]),
        })
        .collect())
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

/// The edited net of a base: every entry's displacements expressed in the space of `base` (see the module), summed in
/// the order of the list, the ones of the `bound` control points dropped, and added to the base.
///
/// # Parameters
/// - `base`: the base net B.
/// - `bound`: per control point of B whether a held Edge binds it.
/// - `entries`: the enabled entries, in the order of the list.
///
/// # Returns
/// The net S and per entry what it moved.
///
/// # Errors
/// As [`entry_displacements`]; [`FreeformEditError::Singular`] where a least squares fails;
/// [`FreeformEditError::Folds`] with the first entry whose sum with the ones before folds the net.
///
/// # Preconditions
/// `bound` has one entry per control point of `base`, which is not rational and clamped over [0, 1]².
///
/// # Cost
/// Per entry its displacements, their refinement or least squares, and a proof of regularity of the sum
/// ([`NurbsSurface::new_from`] B); a second proof per entry only where the sum folds.
pub fn freeform_edited(
    base: &NurbsSurface,
    bound: &[bool],
    entries: &[EditEntry],
) -> Result<FreeformEdited, FreeformEditError> {
    let knots = [Arc::clone(base.u_knots()), Arc::clone(base.v_knots())];
    assert_eq!(bound.len(), base.points().len(), "a flag per control point of the base");
    let mut sums = Vec::with_capacity(entries.len());
    let mut reports = Vec::with_capacity(entries.len());
    let mut total = vec![Vec3::ZERO; bound.len()];
    for (index, entry) in entries.iter().enumerate() {
        let own = entry_displacements(entry, index, base)?;
        let space = entry
            .space
            .knots()
            .map_err(|error| FreeformEditError::Space { entry: index, error })?;
        let same = space[0] == knots[0] && space[1] == knots[1];
        let contained = knots[0].contains_space(&space[0]) && knots[1].contains_space(&space[1]);
        let field = match (same, contained) {
            (true, _) => own,
            (false, true) => refined_net(&space[0], &space[1], &own, &knots[0], &knots[1]),
            (false, false) => expressed(&knots, |s, t| net_value(&space[0], &space[1], &own, s, t))
                .map_err(|_| FreeformEditError::Singular { entry: index })?,
        };
        let moved: Vec<usize> = (0..field.len())
            .filter(|&k| {
                compare_exact(
                    field[k].length(),
                    0.0,
                    "a displacement as computed: a node no field reaches is zero",
                ) == Ordering::Greater
            })
            .collect();
        let whole = sqrt(field.iter().map(|d| d.dot(*d)).sum::<f64>());
        let projected = sqrt(
            field
                .iter()
                .zip(bound)
                .filter(|(_, b)| !**b)
                .map(|(d, _)| d.dot(*d))
                .sum::<f64>(),
        );
        let kept = match compare_exact(whole, 0.0, "a norm of displacements, zero only where none moves") {
            Ordering::Greater => Some(projected / whole),
            Ordering::Equal | Ordering::Less => None,
        };
        for ((sum, d), b) in total.iter_mut().zip(&field).zip(bound) {
            if !b {
                *sum = *sum + *d;
            }
        }
        sums.push(total.clone());
        reports.push(EntryReport {
            moved,
            kept,
            replaced: !(same || contained),
        });
    }
    let with = |displacements: &[Vec3]| {
        let points = base.points().iter().zip(displacements).map(|(p, d)| *p + *d).collect();
        NurbsSurface::new_from(base, Arc::clone(&knots[0]), Arc::clone(&knots[1]), points, Vec::new())
    };
    match with(&total) {
        Ok(surface) => Ok(FreeformEdited {
            surface,
            entries: reports,
        }),
        Err(_) => {
            let entry = sums
                .iter()
                .position(|sum| with(sum).is_err())
                .unwrap_or(entries.len().saturating_sub(1));
            Err(FreeformEditError::Folds { entry })
        }
    }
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
