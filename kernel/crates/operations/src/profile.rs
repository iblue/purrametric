//! The profiles of a sketch as the operations take them: the planar sheet of loops of pieces of curves with their
//! corners, as the boundary of a region of a sketch delivers them, and the curves of contours, closed or open, as
//! vertices and edges without a face.
//!
//! | Profile | In the world | Swept into |
//! |---|---|---|
//! | loops that bound an area | a sheet of one face ([`planar_sheet`]) | a solid |
//! | contours, closed or open | vertices and edges in no body ([`curve_profile`]) | sheets |
//! | chains of edges of bodies, closed or open | copies of their vertices and edges in no body ([`edge_profile`]) | sheets |
//!
//! Curves that no sketch gives a plane, edges of bodies and curves of a spatial sketch, have their plane read from
//! them: the plane they lie in for a sweep and an extrusion ([`pm_geometry::Plane::of_curves`]), the plane that fits
//! them best for a loft ([`CurveFit`]). An extrusion reads curves that lie in no plane over the plane across its
//! direction ([`ProfilePlane::ReadOver`]); the side of curves without a plane of a sketch is the sense of their
//! contours ([`enclosed_area`]).
//!
//! Both are made of the same chains: a vertex per corner and an edge per segment between the vertices of its corners
//! ([`chain`]).

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{PlanarLoop, PlanarPiece};
use pm_geometry::{Curve, CurveEval, Line, Plane, Surface};
use pm_naming::Name;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Scatter, SolveError, Transform, Vec3, classify, compare_exact, part_bounds,
    same_parameter,
};
use pm_topology::{BodyId, BodyKind, Direction, EdgeChain, EdgeId, Facing, LaneSpec, LoopSpec, VertexId, World};
use pm_trace::{Module, Span, Trace};

use crate::product::Step;

/// How many parts of equal parameter length every curve is cut into for the fit of its plane ([`CurveFit::of`]), each
/// standing for its chord at its middle. For curves in a plane the fit is that plane whatever the parts; for curves in
/// none it only orders and directs, what is built running through the curves themselves. 16 parts cut a full turn into
/// parts of 22.5°, whose middles lie within 2 % of the radius off their chords.
const PLANE_FIT_PARTS: usize = 16;

/// How curves in space that no sketch gives a plane lie for a loft, which reads its sections over the plane that fits
/// them best: that plane, and whether they run along one line, which every plane through it fits.
///
/// Invariant: `scatter` is that of points along the curves, each weighted by the length it stands for; `straight`
/// says that all of them lie within the tolerance of the line through its centre along `scatter.axes[2]`. Established
/// by [`CurveFit::of`].
///
/// # Cost
/// The numbers of a [`Scatter`] and a flag.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveFit {
    /// The scatter: its centre, the normal of the plane that fits best (`axes[0]`) and the line (`axes[2]`).
    pub scatter: Scatter,
    /// All curves lie on one line.
    pub straight: bool,
}

impl CurveFit {
    /// The fit of the curves `pieces`, each a curve with its range, straight within `tol`.
    ///
    /// # Preconditions
    /// At least one piece; every range is not empty.
    ///
    /// # Cost
    /// A fixed number of points per piece and one eigen decomposition; one allocation.
    pub fn of<'a>(pieces: impl IntoIterator<Item = (&'a Curve, f64, f64)>, tol: f64) -> CurveFit {
        let points: Vec<(Vec3, f64)> = pieces
            .into_iter()
            .flat_map(|(curve, t0, t1)| {
                let bounds: Vec<f64> = part_bounds(t0, t1, PLANE_FIT_PARTS).collect();
                bounds
                    .windows(2)
                    .map(|w| {
                        let (a, b) = (curve.eval(w[0]), curve.eval(w[1]));
                        (curve.eval((w[0] + w[1]) / 2.0), a.dist(b))
                    })
                    .collect::<Vec<_>>()
            })
            .collect();
        let scatter = Scatter::of(points.iter().copied());
        let along = scatter.axes[2];
        let straight =
            points.iter().all(
                |&(q, _)| match classify((q - scatter.centre).perpendicular_to(along).length(), tol) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                },
            );
        CurveFit { scatter, straight }
    }

    /// The unit normal of the plane through a line with the unit direction `line` that the direction `course` leaves
    /// most steeply: `course` without its part along the line. None where `course` runs along the line, within `tol`
    /// at the length `size`.
    ///
    /// # Preconditions
    /// `line` and `course` are unit vectors.
    pub fn across_line(line: Vec3, course: Vec3, size: f64, tol: f64) -> Option<Vec3> {
        let across = course.perpendicular_to(line);
        match classify(across.length() * size, tol) {
            Comparison::Greater => across.normalized(),
            Comparison::Less | Comparison::Within => None,
        }
    }
}

/// A piece of the boundary of a profile: a range of a curve in the plane, run in a direction.
///
/// Invariant: t0 < t1. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct ProfileSegment {
    /// The curve, in the plane of the profile.
    pub curve: Curve,
    /// Start of the range of the curve.
    pub t0: f64,
    /// End of the range of the curve.
    pub t1: f64,
    /// `Along`: the loop runs through the curve from t0 to t1; `Against`: the other way.
    pub direction: Direction,
    /// The name of the edge, e.g. the name of the entity of the sketch.
    pub name: Name,
}

/// A closed boundary of a profile.
///
/// Invariant: as many corners as segments, or one segment on a closed curve without corners. Established by the
/// caller.
#[derive(Clone, Debug, PartialEq)]
pub struct ProfileLoop {
    /// The segments in the direction of travel: the region lies left, seen from the side of the normal of the plane.
    pub segments: Vec<ProfileSegment>,
    /// `corners[i]` is the point at the start of `segments[i]` in the direction of travel. Empty for a loop of one
    /// segment on a closed curve (a ring edge).
    pub corners: Vec<Vec3>,
}

/// A contour of a profile of curves: a chain of pieces of curves in a plane, closed or open.
///
/// Invariant: a closed contour (`ends` empty) has as many corners as segments, or one segment on a closed curve
/// without corners, as a [`ProfileLoop`]; an open contour (`ends` given) has one corner more than segments, the last
/// the point at the end of its last segment. Established by the caller.
#[derive(Clone, Debug, PartialEq)]
pub struct ProfileContour {
    /// The segments in the direction of travel. The front of what the contour sweeps lies right of it, seen from the
    /// side of the normal of the plane: where the outside of a region lies whose boundary runs this way.
    pub segments: Vec<ProfileSegment>,
    /// `corners[i]` is the point at the start of `segments[i]` in the direction of travel; an open contour ends with
    /// the point at the end of its last segment. Empty for a contour of one segment on a closed curve.
    pub corners: Vec<Vec3>,
    /// For an open contour the names of the vertices at its start and at its end, e.g. the points of the sketch there,
    /// after which the edges they sweep are named; empty for a closed contour.
    pub ends: Option<[Name; 2]>,
}

/// The curves of a profile in a world: the vertices and edges of its contours on their plane, without faces and in no
/// body. A sweep makes sheets of them ([`crate::OperationsWorld::extrude_curves`]), as it makes a solid of the sheet of
/// a profile that bounds an area.
///
/// Invariants: no edge has a lane; the steps of a contour follow each other at shared vertices, and a closed contour
/// returns to its first vertex. Established by [`crate::OperationsWorld::curve_profile`]. A world with edges in no
/// body is not valid: whoever creates the profile removes it ([`crate::OperationsWorld::remove_curve_profile`]) before
/// the world is checked, as the sheet of a profile is removed after its sweep.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveProfile {
    /// Where the plane of the contours comes from.
    pub(crate) plane: ProfilePlane,
    /// The contours in the order given.
    pub(crate) contours: Vec<CurveContour>,
}

/// Where the plane of a [`CurveProfile`] comes from.
#[derive(Clone, Debug, PartialEq)]
pub enum ProfilePlane {
    /// Given with the curves, e.g. the plane of their sketch, which they lie in: its normal says where the front of
    /// what they sweep lies.
    Given(Plane),
    /// Given with curves that need not lie in it, which are read over it by their images along its normal: the plane
    /// across the direction of an extrusion of curves that lie in no plane. Its normal says where the front lies, of
    /// the images and so of what the curves sweep; an extrusion along the normal is the only motion they take.
    ReadOver(Plane),
    /// Taken from the curves where they are read: the plane they lie in, or fit best where they lie in none, facing
    /// along the course of a loft, the plane steepest to that course where they are straight (the loft reads its
    /// sections so, see `loft`). A profile of the edges of bodies ([`edge_profile`]).
    OfCurves,
}

/// A contour of a [`CurveProfile`].
///
/// Invariant: at least one step. Established by [`curve_profile`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CurveContour {
    /// The edges in the direction of travel, each with the direction it is run in.
    pub(crate) steps: Vec<Step>,
    /// The contour returns to its start.
    pub(crate) closed: bool,
}

impl CurveProfile {
    /// The same curves with the plane `plane`, which they lie in, e.g. the plane read from copies of edges
    /// ([`pm_geometry::Plane::of_curves`]) for a sweep, which needs one.
    pub fn on_plane(mut self, plane: Plane) -> CurveProfile {
        self.plane = ProfilePlane::Given(plane);
        self
    }

    /// The same curves read over the plane `plane` by their images along its normal ([`ProfilePlane::ReadOver`]), for
    /// an extrusion along that normal of curves that lie in no plane.
    pub fn read_over(mut self, plane: Plane) -> CurveProfile {
        self.plane = ProfilePlane::ReadOver(plane);
        self
    }

    /// The curves of this profile and those of `other`, its contours after these, with the plane of this one: e.g. the
    /// copies of edges ([`crate::OperationsWorld::edge_profile`]) and the curves of a construction curve
    /// ([`crate::OperationsWorld::curve_profile`]) of one profile, contours apart.
    ///
    /// # Preconditions
    /// Both profiles live in the same world.
    ///
    /// # Cost
    /// The contours moved, no copy of the curves.
    pub fn joined(mut self, other: CurveProfile) -> CurveProfile {
        self.contours.extend(other.contours);
        self
    }

    /// The same curves with their plane to be read from them ([`ProfilePlane::OfCurves`]), e.g. curves of a spatial
    /// sketch for a loft.
    pub fn of_curves(mut self) -> CurveProfile {
        self.plane = ProfilePlane::OfCurves;
        self
    }

    /// The edges of the profile, contour by contour in the direction of travel, e.g. to name what a failure of a sweep
    /// refers to before the profile is removed.
    ///
    /// # Returns
    /// The edges, each once.
    ///
    /// # Cost
    /// O(edges), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{Curve, Frame, Line, Plane};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_operations::prelude::*;
    /// use pm_operations::{ProfileContour, ProfileSegment};
    /// use pm_topology::{Direction, World};
    ///
    /// let plane = Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"));
    /// let named = |token, n| Name::numbered(None, token, n);
    /// // One line from the origin to (2, 0, 0): an open contour of one segment.
    /// let line = ProfileContour {
    ///     segments: vec![ProfileSegment {
    ///         curve: Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    ///         t0: 0.0,
    ///         t1: 2.0,
    ///         direction: Direction::Along,
    ///         name: named(Token::Line, 1),
    ///     }],
    ///     corners: vec![Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0)],
    ///     ends: Some([named(Token::SketchPoint, 1), named(Token::SketchPoint, 2)]),
    /// };
    /// let mut world = World::new();
    /// let profile = world.curve_profile(plane, &[line]).expect("the corners match");
    /// assert_eq!(profile.edges().count(), 1);
    /// world.remove_curve_profile(profile);
    /// assert_eq!(world.edges().live(), 0);
    /// ```
    pub fn edges(&self) -> impl Iterator<Item = EdgeId> + '_ {
        self.contours.iter().flat_map(|c| c.steps.iter().map(|s| s.edge))
    }

    /// The vertex where step `step` of contour `contour` begins in its direction of travel, e.g. the corner of a closed
    /// contour where the matching of a loft begins ([`crate::OperationsWorld::loft_surface`]); the steps in the order
    /// of the segments or of the pieces of the chain the profile was built from. Empty for a ring edge, which has no
    /// vertex.
    ///
    /// # Preconditions
    /// The profile lives in `world` and has a contour `contour` with a step `step`.
    ///
    /// # Cost
    /// O(1).
    pub fn step_start(&self, world: &World, contour: usize, step: usize) -> Option<VertexId> {
        let s = &self.contours[contour].steps[step];
        let edge = world.edge(s.edge);
        let vertex = match s.direction {
            Direction::Along => edge.start(),
            Direction::Against => edge.end(),
        };
        vertex.map(|v| v.id())
    }

    /// The plane given with the curves, which a sweep of them needs: the plane they lie in, or the plane they are read
    /// over.
    ///
    /// # Preconditions
    /// The plane is given ([`ProfilePlane::Given`], [`ProfilePlane::ReadOver`]): the profile comes from
    /// [`curve_profile`], e.g. of a sketch, or was given its plane.
    pub(crate) fn given_plane(&self) -> &Plane {
        match &self.plane {
            ProfilePlane::Given(plane) | ProfilePlane::ReadOver(plane) => plane,
            ProfilePlane::OfCurves => panic!("a profile of curves swept along a path or an axis has a given plane"),
        }
    }
}

/// The area the contours `contours` enclose seen against `normal`, summed with sign ([`PlanarLoop::signed_area`]): each
/// a chain of pieces in the direction of travel, an open one (`false`) closed by the chord from its end back to its
/// start, so that an arc encloses its segment. Of curves off the plane across `normal` the area of their images along
/// it, which the integral ½ ∮ (C × C′) · n of [`PlanarLoop::signed_area`] is. Positive where the contours run
/// counterclockwise about `normal` on the whole, the sense in which a closed contour of a planar sketch runs about its
/// normal: the side of a profile of curves that no sketch gives one.
///
/// # Parameters
/// - `contours`: per contour its pieces and whether it is closed.
/// - `normal`: the unit normal the area is seen against.
/// - `target`: the accuracy of the area in mm², shared among the contours.
///
/// # Errors
/// [`SolveError::NotConverged`] where the integral of a piece without a closed form does not converge.
///
/// # Preconditions
/// Every contour has a piece; the pieces of a contour follow each other.
///
/// # Cost
/// That of [`PlanarLoop::signed_area`] per contour, a line per open contour.
///
/// # Examples
/// ```
/// use pm_geometric_algorithms::PlanarPiece;
/// use pm_geometry::{Circle, Curve, Frame};
/// use pm_numerics::Vec3;
/// use pm_operations::enclosed_area;
///
/// // A half circle of radius 1 about z, open: closed by its diameter it encloses π / 2, counterclockwise about z.
/// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 1.0));
/// let half = [PlanarPiece { curve: &circle, t0: 0.0, t1: std::f64::consts::PI, reversed: false }];
/// let area = enclosed_area(&[(&half[..], false)], Vec3::Z, 1e-9).expect("a closed form");
/// assert!((area - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
/// let against = enclosed_area(&[(&half[..], false)], -Vec3::Z, 1e-9).expect("a closed form");
/// assert!((against + std::f64::consts::FRAC_PI_2).abs() < 1e-12);
/// ```
pub fn enclosed_area(contours: &[(&[PlanarPiece<'_>], bool)], normal: Vec3, target: f64) -> Result<f64, SolveError> {
    let share = target / contours.len() as f64;
    let mut area = 0.0;
    for &(pieces, closed) in contours {
        assert!(!pieces.is_empty(), "a contour has a piece");
        let end = |piece: &PlanarPiece<'_>, last: bool| {
            let t = if piece.reversed == last { piece.t0 } else { piece.t1 };
            piece.curve.eval(t)
        };
        let (start, finish) = (end(&pieces[0], false), end(&pieces[pieces.len() - 1], true));
        let chord = (!closed).then(|| {
            let length = start.dist(finish);
            (finish - start)
                .normalized()
                .map(|along| (Curve::Line(Line::new(start, along)), length))
        });
        let mut all: Vec<PlanarPiece<'_>> = pieces.to_vec();
        if let Some(Some((line, length))) = &chord {
            // The chord runs from the end of the contour back to its start: the line from the start, run against it.
            all.push(PlanarPiece {
                curve: line,
                t0: 0.0,
                t1: *length,
                reversed: true,
            });
        }
        area += PlanarLoop {
            pieces: &all,
            corners: &[],
        }
        .signed_area(normal, share)?;
    }
    Ok(area)
}

/// Why a profile cannot be built.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ProfileError {
    /// The end or the start of a segment lies farther than the linear resolution from its corner.
    GapAtCorner {
        /// The index of the loop or the contour.
        r#loop: usize,
        /// The index of the corner in it.
        corner: usize,
    },
}

/// The ends of a segment in its direction of travel.
fn ends(s: &ProfileSegment) -> (Vec3, Vec3) {
    s.direction.ordered(s.curve.eval(s.t0), s.curve.eval(s.t1))
}

/// Checks the chain number `index` of `segments` with `corners`: that every segment runs over t0 < t1, that a closed
/// chain without corners is one segment over a whole period, and that the corners match the ends of the segments. A
/// closed chain has a corner per segment, an open one a further corner at its end.
///
/// # Errors
/// [`ProfileError::GapAtCorner`] for the first corner farther than the linear resolution from the end of a segment
/// that meets it.
fn check(index: usize, segments: &[ProfileSegment], corners: &[Vec3], closed: bool) -> Result<(), ProfileError> {
    let n = segments.len();
    assert!(n > 0, "a chain of a profile has segments");
    if corners.is_empty() {
        let s = &segments[0];
        assert!(
            closed && n == 1 && s.curve.period().is_some_and(|p| same_parameter(s.t1 - s.t0, p)),
            "a chain of a profile without corners is one closed segment over a whole period"
        );
        return Ok(());
    }
    let expected = if closed { n } else { n + 1 };
    assert_eq!(
        corners.len(),
        expected,
        "a chain of a profile has a corner per segment, and an open one a further corner at its end"
    );
    for (i, s) in segments.iter().enumerate() {
        assert!(
            compare_exact(s.t0, s.t1, "the ends of a segment as given, checked as given") == Ordering::Less,
            "a segment runs over t0 < t1, got [{}, {}]",
            s.t0,
            s.t1
        );
        let (start, end) = ends(s);
        if !start.coincides(corners[i], LINEAR_RESOLUTION) {
            return Err(ProfileError::GapAtCorner {
                r#loop: index,
                corner: i,
            });
        }
        let next = (i + 1) % corners.len();
        if !end.coincides(corners[next], LINEAR_RESOLUTION) {
            return Err(ProfileError::GapAtCorner {
                r#loop: index,
                corner: next,
            });
        }
    }
    Ok(())
}

/// The vertices and edges of one checked chain of `segments` with `corners`: a vertex per corner at its point, named
/// by `corner_name`, and an edge per segment with its curve, range and name between the vertices of its corners,
/// swapped for a segment run against its curve; a chain without corners gives a ring edge. Returns the edges in the
/// direction of travel.
///
/// # Preconditions
/// The chain passed [`check`].
///
/// # Cost
/// A vertex and an edge per segment.
fn chain(
    world: &mut World,
    segments: &[ProfileSegment],
    corners: &[Vec3],
    corner_name: impl Fn(usize) -> Option<Name>,
) -> Vec<Step> {
    let vertices: Vec<VertexId> = corners
        .iter()
        .enumerate()
        .map(|(i, &p)| world.add_vertex(p, None, corner_name(i)))
        .collect();
    segments
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let (start, end) = if vertices.is_empty() {
                (None, None)
            } else {
                s.direction
                    .ordered(Some(vertices[i]), Some(vertices[(i + 1) % vertices.len()]))
            };
            let edge = world.add_edge(s.curve.clone(), s.t0, s.t1, start, end, None, Some(s.name.clone()));
            Step {
                edge,
                direction: s.direction,
            }
        })
        .collect()
}

/// See [`crate::OperationsWorld::planar_sheet`].
pub(crate) fn planar_sheet(
    world: &mut World,
    plane: Plane,
    loops: &[ProfileLoop],
    face: Name,
    body: Name,
) -> Result<BodyId, ProfileError> {
    Trace::span(Span::PlanarSheet, Module::Operations, || {
        for (l, lp) in loops.iter().enumerate() {
            check(l, &lp.segments, &lp.corners, true)?;
        }
        let sheet = world.add_body(BodyKind::Sheet, body);
        let shell = world.add_shell(sheet);
        let mut specs = Vec::with_capacity(loops.len());
        for lp in loops {
            let steps = chain(world, &lp.segments, &lp.corners, |_| None);
            let lanes = steps
                .iter()
                .zip(&lp.segments)
                .map(|(step, s)| {
                    // Its points move onto the plane by at most the linear resolution, the least tolerance of the
                    // edge, which therefore holds the move.
                    let (pcurve, _shift) = s.curve.on_plane(&plane, s.t0, s.t1);
                    LaneSpec {
                        edge: step.edge,
                        direction: step.direction,
                        pcurve,
                    }
                })
                .collect();
            specs.push(LoopSpec { lanes });
        }
        world.add_face(shell, Surface::Plane(plane), Facing::Outward, face, None, specs);
        Ok(sheet)
    })
}

/// See [`crate::OperationsWorld::curve_profile`].
pub(crate) fn curve_profile(
    world: &mut World,
    plane: Plane,
    contours: &[ProfileContour],
) -> Result<CurveProfile, ProfileError> {
    assert!(!contours.is_empty(), "a profile of curves has a contour");
    for (c, contour) in contours.iter().enumerate() {
        check(c, &contour.segments, &contour.corners, contour.ends.is_none())?;
    }
    let contours = contours
        .iter()
        .map(|contour| {
            let last = contour.corners.len().saturating_sub(1);
            let steps = chain(world, &contour.segments, &contour.corners, |i| {
                let [start, end] = contour.ends.as_ref()?;
                if i == 0 {
                    Some(start.clone())
                } else if i == last {
                    Some(end.clone())
                } else {
                    None
                }
            });
            CurveContour {
                steps,
                closed: contour.ends.is_none(),
            }
        })
        .collect();
    Ok(CurveProfile {
        plane: ProfilePlane::Given(plane),
        contours,
    })
}

/// See [`crate::OperationsWorld::edge_profile`].
pub(crate) fn edge_profile(world: &mut World, chains: &[EdgeChain], place: &Transform) -> CurveProfile {
    assert!(!chains.is_empty(), "a profile of edges has a chain");
    let contours = chains
        .iter()
        .map(|chain| {
            // The copy of every vertex of the chain, once, so that a closed chain returns to its first copy.
            let mut copies: BTreeMap<VertexId, VertexId> = BTreeMap::new();
            let mut copy = |world: &mut World, vertex: Option<VertexId>| {
                vertex.map(|v| {
                    *copies.entry(v).or_insert_with(|| {
                        let original = world.vertex(v);
                        let (point, tol, name) = (original.point(), original.tol(), original.name().cloned());
                        world.add_vertex(place.apply_point(point), tol, name)
                    })
                })
            };
            let steps = chain
                .edges
                .iter()
                .zip(chain.chain.pieces())
                .map(|(&edge, piece)| {
                    let e = world.edge(edge);
                    let (curve, t0, t1, tol, name) = (e.curve().clone(), e.t0(), e.t1(), e.tol(), e.name().cloned());
                    let (start, end) = (e.start().map(|v| v.id()), e.end().map(|v| v.id()));
                    let (start, end) = (copy(world, start), copy(world, end));
                    Step {
                        edge: world.add_edge(curve.transformed(place), t0, t1, start, end, tol, name),
                        direction: if piece.reversed {
                            Direction::Against
                        } else {
                            Direction::Along
                        },
                    }
                })
                .collect();
            CurveContour {
                steps,
                closed: chain.chain.is_closed(),
            }
        })
        .collect();
    CurveProfile {
        plane: ProfilePlane::OfCurves,
        contours,
    }
}

/// See [`crate::OperationsWorld::remove_curve_profile`].
pub(crate) fn remove_curve_profile(world: &mut World, profile: CurveProfile) {
    for edge in profile.edges() {
        world.remove_edge(edge);
    }
}

#[cfg(test)]
mod fit_tests {
    use pm_geometry::{Curve, Line};

    use super::*;

    fn line(a: Vec3, b: Vec3) -> (Curve, f64, f64) {
        let length = a.dist(b);
        (Curve::Line(Line::new(a, (b - a) * (1.0 / length))), 0.0, length)
    }

    fn fit(pieces: &[(Curve, f64, f64)]) -> CurveFit {
        CurveFit::of(pieces.iter().map(|(c, t0, t1)| (c, *t0, *t1)), LINEAR_RESOLUTION)
    }

    #[test]
    fn curves_in_a_plane_are_not_straight_and_fit_its_normal() {
        let f = fit(&[line(Vec3::ZERO, Vec3::X), line(Vec3::X, Vec3::new(1.0, 1.0, 0.0))]);
        assert!(!f.straight);
        assert!(
            f.scatter.axes[0].cross(Vec3::Z).length() < 1e-12,
            "{:?}",
            f.scatter.axes[0]
        );
    }

    #[test]
    fn straight_curves_have_the_plane_the_course_leaves_most_steeply_and_none_along_it() {
        let f = fit(&[line(Vec3::ZERO, Vec3::X)]);
        assert!(f.straight);
        let along = f.scatter.axes[2];
        let normal = CurveFit::across_line(along, Vec3::new(0.6, 0.8, 0.0), 1.0, LINEAR_RESOLUTION).expect("across");
        assert!(normal.dist(Vec3::Y) < 1e-12, "{normal:?}");
        assert_eq!(CurveFit::across_line(along, Vec3::X, 1.0, LINEAR_RESOLUTION), None);
        assert_eq!(CurveFit::across_line(Vec3::X, -Vec3::X, 1.0, LINEAR_RESOLUTION), None);
    }
}
