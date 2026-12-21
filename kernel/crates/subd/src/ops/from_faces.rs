//! From Faces fits a cage to patches and annuli from their Surfaces and boundary chains in the parameter plane.

use std::collections::BTreeMap;

use pm_geometry::{
    ChainPiece, CurveChain, CurveEval, Frame, PCurve, PCurveEval, SQUARE_SIDES, SidePiece, Surface, SurfaceEval,
    coons_point,
};
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, PARAMETER_RESOLUTION, Vec2, Vec3, classify, compare_parameters,
    compare_with_tolerance, larger_exact, parameter_resolution_at,
};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::fit::{FittedChain, Strand, fit_chain, is_cyclic, run_count};
use crate::ops::lattice::{LatticeSpec, Shared, add_lattice_sharing};
use crate::ops::round::Blueprint;
use crate::ops::{Outcome, count};
use crate::source::GeometrySource;

/// The number of sides of a quadrilateral patch, also the number of quarters on a closed rim.
pub const FROM_FACES_SIDES: usize = SQUARE_SIDES;

/// A Face as the tool takes it: its Surface, its boundary chains, and which way it faces.
///
/// For a quadrilateral the sides run round the Face in order: each is a chain of pieces whose end is the start of the next side,
/// the last side ending where the first begins. The side chains are smooth (no corner between their pieces): a corner
/// of the loop of the Face is a corner between two sides. The first side runs along the first direction of the grid of
/// the Face, from the corner where the first side begins; the third runs back along it and the fourth back along the
/// second direction.
///
/// For an annulus, each chain is a smooth closed rim with zero winding in the parameter plane. The rims run
/// in opposite directions. The tool checks the chains and the invariants of [`SidePiece`].
#[derive(Clone, Debug, PartialEq)]
pub struct FaceSource {
    /// The Surface of the Face.
    pub surface: Surface,
    /// Four sides or two closed rims, each a chain of pieces.
    pub sides: Vec<Vec<SidePiece>>,
    /// Whether the Face faces against the normal of its Surface (S_u × S_v).
    pub reversed: bool,
}

/// The parameters of the tool From Faces: a grid of sample points on each Face, and a cage whose surface passes through
/// them.
///
/// **The grid of an annulus.** Sample each rim by length, match their cyclic orders and interpolate across
/// the band in the parameter plane. The first count is per quarter turn, at most a quarter of
/// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX). The second count is across the band.
///
/// **The grid of a quadrilateral.** The four sides are sampled at equal fractions of their arc length on the Surface
/// ([`fit_chain`](crate::fit_chain)): `faces[0]` faces along the first and the third side, `faces[1]` along the second and
/// the fourth. The sample points of the inside are the transfinite interpolation of the four sides in the parameter plane
/// (the Coons patch of the sampled sides: the two linear blends of opposite sides minus the bilinear blend of the corners)
/// evaluated on the Surface. The points of the grid are the places the limit points of the vertices are put at by the limit
/// solve of the cage, so the surface passes through them and through the samples of the sides exactly (within the linear
/// resolution) and follows the Surface between them. The faces of the cage face as the Face does: along the normal of its
/// Surface, or against it if `reversed`, whichever way the sides run round in the parameter plane.
///
/// **Faces together.** The vertices of two sides of different Faces are one where the two sides agree: they have the same
/// number of points, and every point of one lies within the linear resolution of the point of the other, in the same order or
/// in the opposite one. Sides that do not agree stay apart, and so do the corners where they meet. The edges the Faces share
/// are smooth in the cage (no crease): the surface rounds a corner between Faces that are not tangent along it.
///
/// # Examples
/// ```
/// use std::sync::Arc;
/// use pm_geometry::{Frame, Line2, PCurve, Plane, SidePiece, Surface};
/// use pm_numerics::Vec2;
/// use pm_subd::{Cage, CageOp, FaceSource, FromFacesParameters, NoGeometry};
///
/// // The unit square of a plane as a Face: four lines in its parameter plane.
/// let plane = Surface::Plane(Plane::new(Frame::new(pm_numerics::Vec3::ZERO, pm_numerics::Vec3::Z, pm_numerics::Vec3::X).expect("a frame")));
/// let side = |from: (f64, f64), to: (f64, f64)| {
///     let (from, to) = (Vec2::new(from.0, from.1), Vec2::new(to.0, to.1));
///     let line = PCurve::Line2(Line2::new(from, (to - from) * (1.0 / (to - from).length())));
///     vec![SidePiece { curve: line, t0: 0.0, t1: (to - from).length(), reversed: false }]
/// };
/// let face = FaceSource {
///     surface: plane,
///     sides: vec![side((0.0, 0.0), (1.0, 0.0)), side((1.0, 0.0), (1.0, 1.0)), side((1.0, 1.0), (0.0, 1.0)), side((0.0, 1.0), (0.0, 0.0))],
///     reversed: false,
/// };
/// let op = CageOp::FromFaces(FromFacesParameters { faces: vec![face], counts: [3, 2] });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a face").cage;
/// // 3 × 2 faces: 4 × 3 vertices.
/// assert_eq!((cage.vertex_count(), cage.face_count()), (12, 6));
/// # let _ = Arc::new(0);
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct FromFacesParameters {
    /// The Faces; at least one.
    pub faces: Vec<FaceSource>,
    /// The number of faces along the first and third sides (the first direction of the grid) and along the second and
    /// fourth, 1 to [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX) each.
    pub counts: [u32; 2],
}

/// The sample points of one Face: its grid and the points of its boundary chains in the order round the Face.
struct Grid {
    /// `points[row][column]`: the first direction runs along the columns.
    points: Vec<Vec<Vec3>>,
    /// Grid indices (row, column) per side. Two rims mean the columns wrap around.
    boundary: Vec<Vec<(usize, usize)>>,
    /// Whether the faces of the lattice are turned round to face as the Face does.
    reversed: bool,
}

/// One side of a Face: its chain in space, and for every piece the curve in the parameter plane with the factor and the
/// offset of the parameter of the curve in space over its own.
struct Side {
    chain: CurveChain,
    pieces: Vec<(PCurve, f64, f64)>,
}

/// The chain in space of a side, and its pieces in the parameter plane.
///
/// # Errors
/// [`CageError::NotFourSided`] with the position of the Face for a side without pieces, a piece with a range that is not
/// ascending and finite, a piece at whose ends the curve in space has no tangent (the side collapses to a point there), or
/// pieces that do not follow each other within the linear resolution.
fn side_of(face: usize, surface: &Surface, pieces: &[SidePiece], closed: bool) -> Result<Side, CageError> {
    let broken = CageError::NotFourSided(face);
    if pieces.is_empty() {
        return Err(broken);
    }
    let mut chain = Vec::with_capacity(pieces.len());
    let mut curves = Vec::with_capacity(pieces.len());
    for piece in pieces {
        let ascending =
            piece.t0.is_finite() && piece.t1.is_finite() && compare_parameters(piece.t0, piece.t1) == Comparison::Less;
        if !ascending {
            return Err(broken);
        }
        let (curve, scale, shift) = piece.curve.curve_on(surface);
        let (a, b) = (scale * piece.t0 + shift, scale * piece.t1 + shift);
        let (lo, hi, against) = if classify(scale, PARAMETER_RESOLUTION) == Comparison::Less {
            (b, a, true)
        } else {
            (a, b, false)
        };
        for t in [lo, hi] {
            if classify(curve.derivative(t).length(), LINEAR_RESOLUTION) != Comparison::Greater {
                return Err(broken);
            }
        }
        chain.push(ChainPiece::new(curve, lo, hi, piece.reversed != against));
        curves.push((piece.curve.clone(), scale, shift));
    }
    for pair in chain.windows(2) {
        if !pair[0].end().coincides(pair[1].start(), LINEAR_RESOLUTION) {
            return Err(broken);
        }
    }
    if closed
        && !chain
            .last()
            .expect("a side has pieces")
            .end()
            .coincides(chain[0].start(), LINEAR_RESOLUTION)
    {
        return Err(broken);
    }
    Ok(Side {
        chain: CurveChain::new(chain, closed),
        pieces: curves,
    })
}

/// The point in the parameter plane of a sample of a side.
fn parameter_point(side: &Side, fitted: &FittedChain, k: usize) -> Vec2 {
    let sample = &fitted.samples[k];
    let (curve, scale, shift) = &side.pieces[sample.piece];
    curve.eval((sample.parameter - shift) / scale)
}

/// The grid of sample points of a Face.
///
/// # Errors
/// [`CageError::NotFourSided`] with the position of the Face: for a Face without four sides, with a side that is not one
/// smooth chain, a loop that does not close or has no area in the parameter plane; the errors of
/// [`fit_chain`](crate::fit_chain) with [`Parameter::Sides`].
fn grid_of(face: usize, source: &FaceSource, counts: [usize; 2]) -> Result<Grid, CageError> {
    if let [a, b] = source.sides.as_slice() {
        return ring_grid(face, source, [a, b], counts);
    }
    if source.sides.len() != FROM_FACES_SIDES {
        return Err(CageError::NotFourSided(face));
    }
    let sides: Vec<Side> = source
        .sides
        .iter()
        .map(|pieces| side_of(face, &source.surface, pieces, false))
        .collect::<Result<_, _>>()?;
    for k in 0..FROM_FACES_SIDES {
        let (end, start) = (
            sides[k].chain.pieces().last().expect("a side has a piece").end(),
            sides[(k + 1) % FROM_FACES_SIDES].chain.pieces()[0].start(),
        );
        if !end.coincides(start, LINEAR_RESOLUTION) || run_count(&sides[k].chain) != 1 {
            return Err(CageError::NotFourSided(face));
        }
    }
    let fitted: Vec<FittedChain> = sides
        .iter()
        .enumerate()
        .map(|(k, side)| {
            let along = counts[k % 2];
            fit_chain(
                &side.chain,
                u32::try_from(along).expect("a count fits"),
                Parameter::Sides,
            )
        })
        .collect::<Result<_, _>>()?;
    // The points of the four sides in the parameter plane, in the order round the Face.
    let planar: Vec<Vec<Vec2>> = (0..FROM_FACES_SIDES)
        .map(|k| {
            (0..fitted[k].samples.len())
                .map(|i| parameter_point(&sides[k], &fitted[k], i))
                .collect()
        })
        .collect();
    let spatial: Vec<Vec<Vec3>> = fitted
        .iter()
        .map(|f| f.samples.iter().map(|s| s.point).collect())
        .collect();
    let (a, b) = (counts[0], counts[1]);
    let corners = [planar[0][0], planar[1][0], planar[2][0], planar[3][0]];
    let area = Vec2::signed_area(corners);
    let spread = corners.iter().map(|c| (*c - corners[0]).length()).fold(0.0, |most, d| {
        larger_exact(
            d,
            most,
            "distances of the corners: the largest sets the scale of a tolerance",
        )
    });
    let counter_clockwise = match classify(area, LINEAR_RESOLUTION * spread) {
        Comparison::Greater => true,
        Comparison::Less => false,
        Comparison::Within => return Err(CageError::NotFourSided(face)),
    };
    let mut points = vec![vec![Vec3::ZERO; a + 1]; b + 1];
    for (r, row) in points.iter_mut().enumerate() {
        for (c, point) in row.iter_mut().enumerate() {
            let on_side = if r == 0 {
                Some(spatial[0][c])
            } else if r == b {
                Some(spatial[2][a - c])
            } else if c == 0 {
                Some(spatial[3][b - r])
            } else if c == a {
                Some(spatial[1][r])
            } else {
                None
            };
            *point = on_side.unwrap_or_else(|| {
                let (u, v) = (c as f64 / a as f64, r as f64 / b as f64);
                let sides = [planar[0][c], planar[1][r], planar[2][a - c], planar[3][b - r]];
                let blend = coons_point(u, v, sides, corners);
                source.surface.eval(blend.x, blend.y)
            });
        }
    }
    let boundary = vec![
        (0..=a).map(|c| (0, c)).collect(),
        (0..=b).map(|r| (r, a)).collect(),
        (0..=a).map(|i| (b, a - i)).collect(),
        (0..=b).map(|i| (b - i, 0)).collect(),
    ];
    // The faces of the lattice face along the Surface when the loop is counter-clockwise; the Face may face against it.
    let reversed = counter_clockwise == source.reversed;
    Ok(Grid {
        points,
        boundary,
        reversed,
    })
}

/// The two closed boundaries of an annulus.
const RIMS: usize = 2;

/// The sample at one column of a closed boundary, on the Surface and in its parameter plane.
#[derive(Clone, Copy)]
struct RimSample {
    uv: Vec2,
    point: Vec3,
}

/// Sample a smooth closed boundary by length. A kink has no matching prescribed column on the other rim.
fn sample_rim(face: usize, surface: &Surface, pieces: &[SidePiece], around: u32) -> Result<Vec<RimSample>, CageError> {
    let rim = side_of(face, surface, pieces, true)?;
    if !is_cyclic(&rim.chain) {
        return Err(CageError::NotFourSided(face));
    }
    let fit = fit_chain(&rim.chain, around, Parameter::LengthFaces)?;
    Ok(fit
        .samples
        .iter()
        .enumerate()
        .map(|(i, s)| RimSample {
            uv: parameter_point(&rim, &fit, i),
            point: s.point,
        })
        .collect())
}

/// Match the rims in opposite traversal directions. The bilinear map of each cell has an affine
/// Jacobian determinant, so its sign at the four corners decides whether it folds.
/// Return the total length of the across segments and their common cell orientation, or no match.
fn ring_match(a: &[RimSample], b: &[RimSample], shift: usize) -> Option<(f64, bool)> {
    let n = a.len();
    let mut positive = None;
    let mut cost = 0.0;
    for i in 0..n {
        let j = (shift + n - i) % n;
        let corners = [a[i].uv, a[(i + 1) % n].uv, b[(j + n - 1) % n].uv, b[j].uv];
        for k in 0..SQUARE_SIDES {
            let at = corners[k];
            let after = corners[(k + 1) % SQUARE_SIDES] - at;
            let before = corners[(k + SQUARE_SIDES - 1) % SQUARE_SIDES] - at;
            let tol = parameter_resolution_at(at.length()) * (before.length() + after.length());
            let sign = match classify(after.cross(before), tol) {
                Comparison::Less => false,
                Comparison::Within => return None,
                Comparison::Greater => true,
            };
            if *positive.get_or_insert(sign) != sign {
                return None;
            }
        }
        cost += a[i].point.dist(b[j].point);
    }
    Some((cost, positive?))
}

/// A periodic grid between two non-winding Loops. Of the cyclic matches with no folded cell, use the
/// shortest total span, resolving ties within the accumulated linear resolution by the least shift.
///
/// # Cost
/// Two fits and O(n² + n·m) for n columns and m rows, with O(n·m) points.
fn ring_grid(
    face: usize,
    source: &FaceSource,
    rims: [&[SidePiece]; RIMS],
    counts: [usize; 2],
) -> Result<Grid, CageError> {
    // The first count is per quarter of the closed boundary, the second across the band.
    let [quarter, across] = counts;
    let n = quarter * FROM_FACES_SIDES;
    let around = u32::try_from(n).expect("four side counts fit");
    let a = sample_rim(face, &source.surface, rims[0], around)?;
    let b = sample_rim(face, &source.surface, rims[1], around)?;
    let tol = f64::from(around) * LINEAR_RESOLUTION;
    let mut best = None;
    for shift in 0..n {
        let Some((cost, positive)) = ring_match(&a, &b, shift) else {
            continue;
        };
        if let Some((_, prev, _)) = best {
            match compare_with_tolerance(cost, prev, tol) {
                Comparison::Greater | Comparison::Within => continue,
                Comparison::Less => {}
            }
        }
        best = Some((shift, cost, positive));
    }
    let (shift, _, positive) = best.ok_or(CageError::NotFourSided(face))?;
    let points = (0..=across)
        .map(|r| {
            (0..n)
                .map(|c| {
                    let (start, end) = (a[c], b[(shift + n - c) % n]);
                    if r == 0 {
                        return start.point;
                    }
                    if r == across {
                        return end.point;
                    }
                    let uv = start.uv + (end.uv - start.uv) * (r as f64 / across as f64);
                    source.surface.eval(uv.x, uv.y)
                })
                .collect()
        })
        .collect();
    let boundary = vec![
        (0..n).map(|c| (0, c)).collect(),
        (0..n).map(|c| (across, (shift + n - c) % n)).collect(),
    ];
    Ok(Grid {
        points,
        boundary,
        reversed: positive == source.reversed,
    })
}

/// The classes of the places of the grids: the same class for places that are one vertex.
///
/// Two sides of different Faces agree if they have the same number of points and every point of the one lies within the
/// linear resolution of the point of the other, in the same order or in the opposite one; the places of agreeing sides
/// are of one class, and classes join transitively (the corner shared by three Faces).
///
/// # Returns
/// For every Face the class of every place of its grid, `classes[face][row][column]`.
fn classes_of(grids: &[Grid]) -> Vec<Vec<Vec<usize>>> {
    let mut offsets = Vec::with_capacity(grids.len());
    let mut total = 0;
    for grid in grids {
        offsets.push(total);
        total += grid.points.len() * grid.points[0].len();
    }
    let mut parent: Vec<usize> = (0..total).collect();
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let id = |f: usize, (r, c): (usize, usize)| offsets[f] + r * grids[f].points[0].len() + c;
    for f in 0..grids.len() {
        for g in f + 1..grids.len() {
            for side in &grids[f].boundary {
                for other in &grids[g].boundary {
                    if side.len() != other.len() {
                        continue;
                    }
                    let n = side.len();
                    let at = |grid: &Grid, place: (usize, usize)| grid.points[place.0][place.1];
                    let agrees = |reverse: bool| {
                        (0..n).all(|k| {
                            let j = if reverse { n - 1 - k } else { k };
                            at(&grids[f], side[k]).coincides(at(&grids[g], other[j]), LINEAR_RESOLUTION)
                        })
                    };
                    let reverse = if agrees(false) {
                        Some(false)
                    } else if agrees(true) {
                        Some(true)
                    } else {
                        None
                    };
                    if let Some(reverse) = reverse {
                        for (k, &place) in side.iter().enumerate() {
                            let j = if reverse { n - 1 - k } else { k };
                            let (a, b) = (find(&mut parent, id(f, place)), find(&mut parent, id(g, other[j])));
                            parent[a.max(b)] = a.min(b);
                        }
                    }
                }
            }
        }
    }
    grids
        .iter()
        .enumerate()
        .map(|(f, grid)| {
            (0..grid.points.len())
                .map(|r| {
                    (0..grid.points[0].len())
                        .map(|c| find(&mut parent, id(f, (r, c))))
                        .collect()
                })
                .collect()
        })
        .collect()
}

/// Runs the tool From Faces: adds the cage of the Faces to the cage as components of their own, one per set of Faces that
/// share vertices. The faces are selected.
///
/// The faces of the cage are numbered Face by Face, each row by row along the first direction of its grid.
///
/// # Parameters
/// - `cage`: the cage the Faces are added to.
/// - `parameters`: the Faces and the counts.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no Face; [`CageError::CountOutOfRange`] with [`Parameter::LengthFaces`] or
/// [`Parameter::WidthFaces`] for a count out of range; [`CageError::NotFourSided`] with the position of the first Face that
/// admits neither a patch nor a ring ([`FaceSource`]). Fitting can return errors of [`fit_chain`](crate::fit_chain)
/// with [`Parameter::Sides`] or [`Parameter::LengthFaces`] (a side too
/// short for its faces); [`CageError::NotManifold`] or [`CageError::Orientation`] where the Faces make no manifold surface
/// together (three Faces on one side, two Faces that face against each other); [`CageError::ShapeOutsideModel`] or
/// [`CageError::PositionOutsideModel`] if the surface leaves the model space.
///
/// # Cost
/// A fit of every side, the grid of every Face, O(F² · sides) comparisons of the sides of F Faces (each rejected by its
/// count of points at once unless the counts agree), the layout of the shape and one least-squares solve of the positions.
pub(crate) fn run(
    cage: &Cage,
    parameters: &FromFacesParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    if parameters.faces.is_empty() {
        return Err(CageError::EmptySelection);
    }
    let counts = [
        count(parameters.counts[0], Parameter::LengthFaces)?,
        count(parameters.counts[1], Parameter::WidthFaces)?,
    ];
    let grids: Vec<Grid> = parameters
        .faces
        .iter()
        .enumerate()
        .map(|(k, face)| grid_of(k, face, counts))
        .collect::<Result<_, _>>()?;
    let classes = classes_of(&grids);
    let mut blueprint = Blueprint::new();
    let mut known = BTreeMap::new();
    for (grid, class) in grids.iter().zip(&classes) {
        let rows = Strand::new(grid.points.len(), false, Vec::new());
        let columns = Strand::new(grid.points[0].len(), grid.boundary.len() == RIMS, Vec::new());
        add_lattice_sharing(
            &mut blueprint,
            &LatticeSpec {
                samples: &grid.points,
                rows: &rows,
                columns: &columns,
                poles: &[],
                reversed: grid.reversed,
            },
            Some(Shared {
                classes: class,
                known: &mut known,
            }),
        );
    }
    blueprint.place(cage, &Frame::WORLD)
}

#[cfg(test)]
#[path = "from_faces_tests.rs"]
mod tests;
