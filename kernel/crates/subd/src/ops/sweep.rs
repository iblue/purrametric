//! Sweep: profiles carried along a path in the frame the sweeps of the kernel use for a rigid profile, optionally scaled
//! and turned to keep a marked point on a second rail.

use pm_geometric_algorithms::GeometricAlgorithmsChain;
use pm_geometry::{
    CarriedCurve, ChainCarriage, Curve, CurveChain, CurveEval, CurvePlane, Frame, MeasuredChain, PlaneCrossing, RowFit,
};
use pm_numerics::{ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::fit::{FittedChain, fit_chain};
use crate::ops::lattice::{Lattice, LatticeSpec, add_lattice};
use crate::ops::round::Blueprint;
use crate::ops::{Outcome, finite};
use crate::source::GeometrySource;

/// A second rail of a Sweep: a chain of curves the profile is scaled and turned to keep a marked point on.
///
/// The rail point of a row of the sweep is the point of the rail at the same share of its arc length as the path point of
/// the row has of the path. At every row the profile, carried along the path, is scaled about the path point and turned
/// about it by the smallest rotation so that the carried marked point lies on the rail point exactly: the rotation about
/// the normal of the plane where the path, the rail and the marked point lie in one, which turns the marked point through
/// a half turn like through any other angle.
///
/// Invariant: the marked point is not on the path at any row and the rail does not pass through the path (the profile
/// would be scaled to nothing or turned about no axis); checked by the tool, not the type.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::{Cage, CageOp, NoGeometry, SweepParameters, SweepRail};
///
/// // A profile of length 2 along x, carried along z for 4; the point (1, 0, 0) of it follows a rail from (1, 0, 0) to
/// // (3, 0, 4), so the profile widens from 2 to 6.
/// let straight = |from: Vec3, to: Vec3| {
///     let line = Curve::Line(Line::new(from, (to - from).normalized().expect("two points")));
///     CurveChain::new(vec![ChainPiece::new(line, 0.0, from.dist(to), false)], false)
/// };
/// let op = CageOp::Sweep(SweepParameters {
///     profiles: vec![straight(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0))],
///     path: straight(Vec3::ZERO, Vec3::new(0.0, 0.0, 4.0)),
///     rail: Some(SweepRail {
///         chain: straight(Vec3::new(1.0, 0.0, 0.0), Vec3::new(3.0, 0.0, 4.0)),
///         mark: Vec3::new(1.0, 0.0, 0.0),
///     }),
///     faces: [2, 4],
/// });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a sweep").cage;
/// assert_eq!(cage.face_count(), 8);
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct SweepRail {
    /// The rail, in its direction of travel, from the point that corresponds to the start of the path.
    pub chain: CurveChain,
    /// The marked point, a point of the model space where the profile lies at the start of the path: the point that stays
    /// on the rail.
    pub mark: Vec3,
}

/// The parameters of the tool Sweep: each profile (a chain of curves, fitted by [`fit_chain`](crate::fit_chain)) is
/// carried along the fitted path.
///
/// Each profile becomes a component of its own with `faces[0]` faces along the profile and `faces[1]` along the path. The
/// rows are the profile moved by the carriage of the path ([`ChainCarriage`](pm_geometry::ChainCarriage)): a translation
/// along a straight piece, the turn of the frame of its plane along a piece in a plane, the frame that does not turn about
/// the tangent along a piece in space, each piece carrying what the pieces before it carried. The profile may lie where it
/// likes; it is carried as a rigid body from where it is given. A kink of the profile is a vertex whose edges along the
/// path are creased, and a kink of the path a row whose edges along the profile are creased. A closed path closes the rows;
/// a path in space whose frame returns turned about the tangent has the turn spread evenly along its length as a twist
/// about the tangent ([`ChainCarriage::closed_by_twist`]), so that the last row meets the first. The faces face along
/// the direction of the profile crossed with that of the path; a closed result faces outward.
///
/// With a rail the profile is also scaled and turned at every row ([`SweepRail`]).
///
/// What holds exactly: the limit point of every vertex is the sample of the profile carried to its row, so the rows of
/// the surface pass through the samples of the profile at the samples of the path, and the path of a vertex passes
/// through the fitted path where the profile has a point on it. Between the samples the surface is the cubic spline
/// through them.
/// This holds where no face of that cage turns over; where one would, the limit points are the nearest to the samples
/// under the linear constraints that keep every face facing its nominal side, the rule by which every created shape is
/// placed, and they leave the samples near those faces.
///
/// **Where the swept surface is regular.** A point of a profile at the offset u from the path point, carried in the frame
/// that does not turn about the tangent, moves per unit of arc of the path by (1 − κ u · N) along the tangent and by at
/// most κ |u| across it (κ the curvature of the path and N its principal normal). A profile whose farthest point from the
/// path point is within a share f of the smallest radius of curvature of the path therefore moves between 1 − f and 1 + f
/// times as fast as the path, and the spans of the rows of a column differ from one to the next by at most
/// (1 + f) / (1 − f). A point beyond the plane through the centre of curvature across N (u · N above the radius) moves
/// backwards, and where the speed changes its sign the swept surface folds. The Sweep refuses such a profile
/// ([`CageError::SweepFolds`]) before the profile is fitted and any row of it built: each piece of a profile that lies
/// in a plane (a straight piece in the plane through it that the path crosses most squarely at its start) is judged by
/// the side of that plane to which the rows carry its points, the decision of the solid Sweep
/// ([`ChainCarriage::plane_crossing`]), on the motion the rows have: the carriage, the twist that closes a closed path
/// and the scale and turn of a second rail. A point that moves backwards through the plane, a point that comes to rest,
/// or a piece that moves forward in one place and backward in another, folds. A piece that lies in no plane is not
/// judged.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
/// use pm_subd::{Cage, CageOp, NoGeometry, SweepParameters};
///
/// // A profile of length 2 along y at the origin carried along a path of length 6 along z: a plane of 2 × 3 faces.
/// let straight = |direction: Vec3, length: f64| {
///     let line = Curve::Line(Line::new(Vec3::ZERO, direction));
///     CurveChain::new(vec![ChainPiece::new(line, 0.0, length, false)], false)
/// };
/// let op = CageOp::Sweep(SweepParameters {
///     profiles: vec![straight(Vec3::Y, 2.0)],
///     path: straight(Vec3::Z, 6.0),
///     rail: None,
///     faces: [2, 3],
/// });
/// let cage = Cage::new().apply(&op, &NoGeometry).expect("a sweep").cage;
/// assert_eq!((cage.vertex_count(), cage.face_count()), (3 * 4, 2 * 3));
/// ```
#[derive(Clone, Debug, PartialEq)]
pub struct SweepParameters {
    /// The profiles, each a chain of curves in its direction of travel; at least one.
    pub profiles: Vec<CurveChain>,
    /// The path, a chain of curves in its direction of travel from where the profiles lie.
    pub path: CurveChain,
    /// A second rail, if the profile is to follow one.
    pub rail: Option<SweepRail>,
    /// The number of faces along each profile ([`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX) at most; at
    /// least 3 for a closed one, and at least the number of its runs between kinks) and along the path (the same).
    pub faces: [u32; 2],
}

/// The rigid motion of the ring at a kink of a mitred path, and the plane it is cut by.
///
/// Where a path turns at a corner, the ring across the path before the corner and the ring across it after the corner
/// meet in the plane that bisects the two legs; the row at the corner is the ring before it carried along the leg to that
/// plane.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Mitre {
    /// The motion that carries what lies at the start of the path to the ring across the leg before the corner.
    pub incoming: Transform,
    /// The direction of the leg before the corner.
    pub along: Vec3,
    /// The unit normal of the plane that bisects the legs: the sum of their directions.
    pub normal: Vec3,
    /// The corner.
    pub point: Vec3,
}

impl Mitre {
    /// The point of the mitre plane that a point of the ring across the leg before the corner is carried to along the leg.
    ///
    /// # Preconditions
    /// The legs do not reverse: the leg direction has a component along the normal, which a normal made of the sum of two
    /// directions that do not cancel has.
    fn cut(&self, ring_point: Vec3) -> Vec3 {
        let p = self.incoming.apply_point(ring_point);
        p + self.along * ((self.point - p).dot(self.normal) / self.along.dot(self.normal))
    }
}

/// The path of a sweep fitted, and the motion of every row.
///
/// Invariant: `rows` and `mitres` have an entry per sample of `path`; the motion of a row carries what lies at the start of
/// the path to the row, with the twist that closes a closed path and the scale and turn to the rail applied; a row with a
/// mitre is placed by it instead; `carriage` is the carriage of the path with that twist, `fit` the scale and turn to the
/// rail of those rows. Established by [`carry_along`].
pub(crate) struct Carried {
    /// The path fitted: its samples are the places of the rows.
    pub path: FittedChain,
    /// The motion of every row.
    pub rows: Vec<Transform>,
    /// The mitre of every row at a corner of a path that turns at its corners; none for the others.
    pub mitres: Vec<Option<Mitre>>,
    /// The carriage of the fitted path, closed by a twist if the path is closed, without the rail.
    pub carriage: ChainCarriage,
    /// The scale and turn of the rows to the second rail, if the sweep has one.
    pub fit: Option<RowFit>,
    /// The unit tangent of the path at its start.
    pub tangent: Vec3,
}

impl Carried {
    /// Refuses a profile whose surface the motion of the rows folds over itself, before any row of it is sampled.
    ///
    /// Each piece of the profile is judged by the side of its plane to which the motion carries its points
    /// ([`ChainCarriage::plane_crossing`], the twist that closes the path and the scale and turn to the rail included),
    /// the plane being the one the piece lies in; a straight piece lies in every plane through it, and is judged in the
    /// one the path crosses most squarely at its start, whose normal is the part of the tangent of the path across the
    /// piece. A piece that lies in no plane is not judged.
    ///
    /// # Errors
    /// [`CageError::SweepFolds`] if the motion carries a point of a piece backwards through its plane, or reaches the
    /// centre of the motion with it (the centre of curvature of the path, the axis of a turn, the centre of the scale and
    /// turn to the rail), or carries the piece forward in one place and backward in another.
    ///
    /// # Cost
    /// One decision of [`ChainCarriage::plane_crossing`] per piece of the profile.
    pub(crate) fn refuse_folds(&self, profile: &CurveChain) -> Result<(), CageError> {
        for piece in profile.pieces() {
            let Some(normal) = piece_normal(&piece.curve, piece.t0, self.tangent) else {
                continue;
            };
            let carried = [CarriedCurve {
                curve: piece.curve.clone(),
                t0: piece.t0,
                t1: piece.t1,
                analytic: false,
            }];
            if self
                .carriage
                .plane_crossing(&carried, normal, self.fit.as_ref(), LINEAR_RESOLUTION)
                == PlaneCrossing::Folds
            {
                return Err(CageError::SweepFolds);
            }
        }
        Ok(())
    }
}

/// The unit normal of the plane a piece of a profile is judged in, given the unit tangent of the path at its start: the
/// normal of the plane the curve lies in; for a straight curve the part of the tangent across it, the normal of the plane
/// through it that the path crosses most squarely.
///
/// # Returns
/// None for a curve in no plane, and for a straight one along the tangent of the path (within the angular resolution),
/// which lies in no plane the path crosses.
fn piece_normal(curve: &Curve, at: f64, tangent: Vec3) -> Option<Vec3> {
    match curve.plane(LINEAR_RESOLUTION) {
        CurvePlane::In(plane) => Some(plane.frame().z()),
        CurvePlane::Straight => {
            let direction = curve.derivative(at).normalized()?;
            let across = tangent - direction * tangent.dot(direction);
            across
                .normalized()
                .filter(|_| classify(across.length(), ANGULAR_RESOLUTION) == Comparison::Greater)
        }
        CurvePlane::Spatial => None,
    }
}

/// The rail of a sweep measured, and its marked point: what scales and turns the rows.
///
/// # Errors
/// [`CageError::CurveNotMeasurable`] with [`Parameter::Rail`] if a length of the rail does not converge;
/// [`CageError::CurveTooShort`] if the rail is no longer than the linear resolution.
fn measured_rail(rail: &SweepRail) -> Result<RowFit, CageError> {
    let measured = MeasuredChain::new(&rail.chain).map_err(|_| CageError::CurveNotMeasurable(Parameter::Rail))?;
    if classify(measured.length(), LINEAR_RESOLUTION) != Comparison::Greater {
        return Err(CageError::CurveTooShort(Parameter::Rail));
    }
    Ok(RowFit::new(measured, rail.mark))
}

/// Fits the path and finds the motion of every row. The path is carried along its spines
/// ([`GeometricAlgorithmsChain::spines`]), the rule by which every sweep takes the curves it is given: a curve on a
/// surface without its higher derivatives in closed form by its fit in space, with the point and the tangent of the
/// curve at both ends.
///
/// With `mitred` the frame turns at the corners of the path, so that what lies across the path stays across it, and the
/// row at a corner is the ring cut by the plane that bisects the two legs ([`Mitre`]); without, a corner leaves what is
/// carried as it is. A closed path whose frame comes back turned about the tangent has the turn taken away evenly over
/// its length by a twist ([`ChainCarriage::closed_by_twist`]).
///
/// # Parameters
/// - `path`: the path.
/// - `faces`: the number of faces along it.
/// - `rail`: the second rail, if any.
/// - `mitred`: whether the frame turns at the corners and the rows at them are mitred.
///
/// # Errors
/// The errors of [`fit_chain`](crate::fit_chain) with [`Parameter::Path`]; [`CageError::PathUnsupported`] for a path
/// with a piece whose spine does not converge, without a carriage ([`ChainCarriage::new`]), a closed one whose
/// carriage does not return or that no twist about its tangent closes ([`ChainCarriage::closed_by_twist`]), or a
/// mitred one that runs back the way it came at a corner;
/// [`CageError::RailDegenerate`] where the marked point lies on the path or the rail passes through it at a row; the
/// errors of the measure of the rail ([`CageError::CurveNotMeasurable`], [`CageError::CurveTooShort`], with
/// [`Parameter::Rail`]).
pub(crate) fn carry_along(
    path: &CurveChain,
    faces: u32,
    rail: Option<&SweepRail>,
    mitred: bool,
) -> Result<Carried, CageError> {
    let spines = path.spines().map_err(|_| CageError::PathUnsupported(Parameter::Path))?;
    let path = fit_chain(&spines, faces, Parameter::Path)?;
    let unsupported = |_| CageError::PathUnsupported(Parameter::Path);
    let carriage = if mitred {
        ChainCarriage::turning_at_corners(&path.chain)
    } else {
        ChainCarriage::new(&path.chain)
    }
    .map_err(unsupported)?;
    let carriage = if path.chain.is_closed() {
        carriage.closed_by_twist().map_err(unsupported)?
    } else {
        carriage
    };
    let pieces = path.chain.pieces();
    let first = &pieces[0];
    let tangent = first
        .tangent_at(first.start_parameter())
        .normalized()
        .ok_or(CageError::PathUnsupported(Parameter::Path))?;
    let fit = rail.map(measured_rail).transpose()?;
    let mut rows = Vec::with_capacity(path.samples.len());
    let mut mitres = Vec::with_capacity(path.samples.len());
    for (row, sample) in path.samples.iter().enumerate() {
        let mut motion = carriage.at(sample.piece, sample.parameter);
        let at_corner = mitred && path.strand.kinks().contains(&row);
        mitres.push(if at_corner {
            // The leg before the corner is the piece before the one that begins here; a closed path begun at a corner
            // has the last piece before the first, and its ring has run the whole path.
            let before = (sample.piece + pieces.len() - 1) % pieces.len();
            let incoming = carriage.at(before, pieces[before].end_parameter());
            let (along, out) = (incoming.apply_direction(tangent), motion.apply_direction(tangent));
            // Two directions that cancel within the angular resolution are a path that runs back: no plane bisects them.
            let sum = along + out;
            let normal = match sum.normalized() {
                Some(unit) if classify(sum.length(), ANGULAR_RESOLUTION) == Comparison::Greater => unit,
                _ => return Err(CageError::PathUnsupported(Parameter::Path)),
            };
            Some(Mitre {
                incoming,
                along,
                normal,
                point: sample.point,
            })
        } else {
            None
        });
        if let Some(fit) = &fit {
            let rail_point = fit
                .rail()
                .at_share(sample.share)
                .map_err(|_| CageError::CurveNotMeasurable(Parameter::Rail))?;
            let wanted = rail_point - sample.point;
            let marked = motion.apply_point(fit.mark()) - sample.point;
            let (Some(from), Some(to)) = (marked.normalized(), wanted.normalized()) else {
                return Err(CageError::RailDegenerate);
            };
            if classify(marked.length(), LINEAR_RESOLUTION) != Comparison::Greater
                || classify(wanted.length(), LINEAR_RESOLUTION) != Comparison::Greater
            {
                return Err(CageError::RailDegenerate);
            }
            let about = carriage.fit_plane(sample.piece, sample.parameter, fit, LINEAR_RESOLUTION);
            motion = motion
                .then(&Transform::from_turn_between(sample.point, from, to, about))
                .then(&Transform::from_scale_about(
                    sample.point,
                    wanted.length() / marked.length(),
                ));
        }
        rows.push(motion);
    }
    Ok(Carried {
        path,
        rows,
        mitres,
        carriage,
        fit,
        tangent,
    })
}

/// Adds the lattice of a profile carried along a path to a blueprint.
///
/// # Parameters
/// - `blueprint`: where the vertices, faces and creases go.
/// - `profile`: the profile fitted.
/// - `carried`: the rows of the path.
pub(crate) fn add_swept(blueprint: &mut Blueprint, profile: &FittedChain, carried: &Carried) -> Lattice {
    let samples: Vec<Vec<Vec3>> = carried
        .rows
        .iter()
        .zip(&carried.mitres)
        .map(|(motion, mitre)| {
            profile
                .samples
                .iter()
                .map(|s| match mitre {
                    Some(mitre) => mitre.cut(s.point),
                    None => motion.apply_point(s.point),
                })
                .collect()
        })
        .collect();
    add_lattice(
        blueprint,
        &LatticeSpec {
            samples: &samples,
            rows: &carried.path.strand,
            columns: &profile.strand,
            poles: &[],
            reversed: false,
        },
    )
}

/// Runs the tool Sweep: adds a surface per profile to the cage as a component of its own. The faces are selected.
///
/// The faces of a profile are numbered row by row along the path, each row along the profile from its first vertex.
///
/// # Parameters
/// - `cage`: the cage the surfaces are added to.
/// - `parameters`: the profiles, the path, the rail and the counts.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no profile; [`CageError::SweepFolds`] for a profile the carriage folds over itself;
/// the errors of [`fit_chain`](crate::fit_chain) with
/// [`Parameter::Profiles`] for a profile and [`Parameter::Path`] for the path, and of [`Parameter::Rail`] for the rail;
/// [`CageError::PathUnsupported`] for a path that no frame carries along; [`CageError::RailDegenerate`];
/// [`CageError::NotFinite`] with [`Parameter::Mark`] for a marked point that is not finite;
/// [`CageError::ZeroVolume`] for a closed result without volume; [`CageError::ShapeOutsideModel`] or
/// [`CageError::PositionOutsideModel`] if the surface leaves the model space.
///
/// # Cost
/// The fit of the path and every profile, a carriage per row, the layout of the shape and one least-squares solve of the
/// positions, which starts at the exact positions and does no round for a surface without a pole.
pub(crate) fn run(
    cage: &Cage,
    parameters: &SweepParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    if parameters.profiles.is_empty() {
        return Err(CageError::EmptySelection);
    }
    if let Some(rail) = &parameters.rail {
        for coordinate in [rail.mark.x, rail.mark.y, rail.mark.z] {
            finite(coordinate, Parameter::Mark)?;
        }
    }
    let carried = carry_along(&parameters.path, parameters.faces[1], parameters.rail.as_ref(), false)?;
    for profile in &parameters.profiles {
        carried.refuse_folds(profile)?;
    }
    let mut blueprint = Blueprint::new();
    for profile in &parameters.profiles {
        let fitted = fit_chain(profile, parameters.faces[0], Parameter::Profiles)?;
        add_swept(&mut blueprint, &fitted, &carried);
    }
    blueprint.face_outward()?;
    blueprint.place(cage, &Frame::WORLD)
}

#[cfg(test)]
#[path = "sweep_tests.rs"]
mod tests;
