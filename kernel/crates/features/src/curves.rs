//! The construction curves of a state and the one rule by which every feature takes a curve: a curve feature (a Helix,
//! a Project Curve) puts exactly one construction curve into the state, a chain of smooth pieces with named pieces and
//! named points, and every feature that takes a curve takes the whole chain.
//!
//! **The curve** is a [`CurveChain`]: pieces end to end, open or closed, each C2 over its range. Every place where the
//! curve is not C2 is a joint between two pieces; a joint may also be C2, where two pieces come from different sources.
//! The kind of each joint is decided once, by [`ChainPiece::joint_with`] against the tolerance of the joint, when the
//! entry is made ([`CurveEntry::new`]); a joint that turns back on itself ([`JointKind::Reversal`]) is no curve.
//!
//! **Names.** The curve is named after its feature. A piece is named after the curve with a `Piece` link whose key is
//! the evidence of what bounds its ends in the sources, ranked by boxes where that evidence is equal
//! ([`curve_piece_names`]); the only piece of a curve of one piece is named as the curve. The points of the curve are
//! named by their place in the chain:
//!
//! | Point | Name |
//! |---|---|
//! | the start (of a closed curve the joint where the chain starts) | `Created(curve, Start)` |
//! | the end of an open curve | `Created(curve, End)` |
//! | every other joint | `Vertex(piece before, piece after)` |
//!
//! **Taking a curve.** The conversion from an object of the state to its curves is in one place:
//! [`State::curve_pieces`] gives the pieces of any curve object with their names (one for an Edge, a piece of one or an
//! entity of a sketch, the pieces of the chain for a construction curve), and [`State::curve_chains`] joins the pieces
//! of several objects into chains at their ends, within the sum of their tolerances ([`BoundaryCurve::chains`]).
//!
//! **Cost.** A curve of n pieces holds n curves (shared where they are a NURBS or a Curve on a Surface), 2n + 1 names
//! and per piece on a Face its Surface and its curve in the parameter plane. Finding a point by its name is
//! O(curves · points) name comparisons.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometric_algorithms::{REBUILD_MIN_DEGREE, Rebuild, RebuildError, RebuildMethod};
use pm_geometry::{ChainPiece, CurveChain, CurveEval, JointKind, MAX_NURBS_DEGREE, PCurve, Surface};
use pm_naming::{Evidence, Link, LinkKind, Name, SplitGroup, Token};
use pm_numerics::{
    Box3, Comparison, FIT_ACCURACY, LINEAR_RESOLUTION, Transform, Vec3, compare_exact, compare_with_tolerance,
    is_sliver, largest_tolerance,
};
use pm_operations::{BoundaryChain, BoundaryCurve};
use pm_sketch::SketchError;

use crate::edit_curve::EditCurveReport;
use crate::error::FeatureError;
use crate::reference::Located;
use crate::state::State;

/// A piece of a construction curve that its feature made on one Face: the Face, its Surface and the curve of the piece
/// in the parameter plane of that Surface, in the parameter of the piece. What a Surface Sketch on that Face takes the
/// piece through, as it takes an Edge through its lane.
///
/// Invariant: the curve of the piece lies on `surface` over its range as `pcurve` puts it there, within the tolerance
/// of the piece. Established by the feature that made the piece.
///
/// # Cost
/// A name, a shared Surface and a curve in the plane.
#[derive(Clone, Debug, PartialEq)]
pub struct PieceOnFace {
    /// The name of the Face the piece lies on.
    pub face: Name,
    /// The Surface of that Face.
    pub surface: Surface,
    /// The curve of the piece in the parameter plane of `surface`, in the parameter of the piece.
    pub pcurve: PCurve,
}

/// What the rebuild of a curve reports with it: the number of control points of the B-splines it was rebuilt as and
/// how far they lie from the curves they were rebuilt from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveFit {
    /// The number of control points, of all rebuilt runs together.
    pub count: usize,
    /// The largest deviation of a rebuilt run from what it was rebuilt from, in mm.
    pub deviation: f64,
}

/// A construction curve in a state: the one curve of a curve feature (a Helix, a Project Curve), a chain of smooth
/// pieces with a name per piece and per point (see the module).
///
/// Invariant: `chain` satisfies the invariant of [`CurveChain`]; every piece runs along its curve (none is reversed);
/// no piece is a sliver ([`is_sliver`] over its range); `pieces` and `on` have one entry per piece, `points`, `joints`
/// and `tolerances` one per point: n + 1 for an open chain of n pieces (the start, the joints, the end), n for a closed
/// one (the start, which is a joint, and the joints); `joints[k]` is the kind of the joint at point k
/// ([`ChainPiece::joint_with`] with `tolerances[k]`), none at the ends of an open chain, and no joint is a
/// [`JointKind::Reversal`]; `tolerances[k]` is at least the linear resolution and the distance within which the pieces
/// meet at point k; the names are distinct and named by the rule of the module; a piece with an entry in `on` lies on
/// its Surface as its curve there puts it. Established by [`CurveEntry::new`].
///
/// # Cost
/// See the module; shared by the states after the feature.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveEntry {
    name: Name,
    chain: CurveChain,
    pieces: Vec<Name>,
    points: Vec<Name>,
    joints: Vec<Option<JointKind>>,
    tolerances: Vec<f64>,
    on: Vec<Option<PieceOnFace>>,
    fit: Option<CurveFit>,
    edit: Option<Arc<EditCurveReport>>,
}

impl CurveEntry {
    /// The construction curve `name` of the chain `chain` with the names `pieces` of its pieces: its points named by
    /// the rule of the module, the kind of every joint decided by [`ChainPiece::joint_with`] with the tolerance of its
    /// point.
    ///
    /// # Parameters
    /// - `name`: the name of the curve, that of its feature.
    /// - `chain`: the pieces in the direction of the curve, each run along its curve.
    /// - `pieces`: one name per piece, in the order of `chain` ([`curve_piece_names`]).
    /// - `tolerances`: per point (the start, the joints, the end of an open chain) the tolerance of the place where the
    ///   pieces meet: the linear resolution for pieces the feature made itself, the tolerance of a group of an
    ///   arrangement for pieces that end there.
    /// - `on`: per piece the Face it lies on, none for a piece in space.
    ///
    /// # Returns
    /// The entry.
    ///
    /// # Errors
    /// [`CurveFailure::TurnsBack`] with the place of the first joint that turns back on itself.
    ///
    /// # Preconditions
    /// The invariant of [`CurveChain`] for `chain`; no piece is reversed or a sliver; one name per piece and one entry
    /// of `on` per piece; one tolerance per point, each at least the linear resolution; the names are distinct.
    ///
    /// # Cost
    /// Per joint the derivatives and the lengths of the two pieces ([`ChainPiece::joint_with`]).
    ///
    /// # Examples
    /// ```
    /// use pm_features::CurveEntry;
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, JointKind, Line};
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // A curve of one piece: named as its feature, with the points Start and End.
    /// let name = Name::numbered(None, Token::ProjectCurve, 1);
    /// let chain = CurveChain::single(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 2.0);
    /// let entry = CurveEntry::new(name.clone(), chain, vec![name.clone()], vec![LINEAR_RESOLUTION; 2], vec![None])
    ///     .expect("a line does not turn back");
    /// assert_eq!(entry.point_names()[0], Name::created(name.clone(), Token::Start, vec![]));
    /// assert_eq!(entry.point_names()[1], Name::created(name, Token::End, vec![]));
    /// assert_eq!(entry.joint(0), None);
    /// // Not rebuilt and not made by an Edit Curve: no fit and no report of an edit.
    /// assert!(entry.fit().is_none() && entry.edit().is_none());
    /// ```
    pub fn new(
        name: Name,
        chain: CurveChain,
        pieces: Vec<Name>,
        tolerances: Vec<f64>,
        on: Vec<Option<PieceOnFace>>,
    ) -> Result<CurveEntry, CurveFailure> {
        let parts = chain.pieces();
        let n = parts.len();
        let closed = chain.is_closed();
        let count = if closed { n } else { n + 1 };
        assert!(
            pieces.len() == n && on.len() == n && tolerances.len() == count,
            "a curve of {n} pieces has a name and a Face per piece and {count} tolerances, got {}, {} and {}",
            pieces.len(),
            on.len(),
            tolerances.len()
        );
        assert!(
            parts.iter().all(|p| !p.reversed && !is_sliver(p.t0, p.t1)),
            "every piece of a curve runs along its curve and is no sliver"
        );
        let mut points = Vec::with_capacity(count);
        let mut joints = Vec::with_capacity(count);
        for k in 0..count {
            let (point, joint) = if k == 0 {
                let joint = closed.then(|| parts[n - 1].joint_with(&parts[0], tolerances[0]));
                (Name::created(name.clone(), Token::Start, Vec::new()), joint)
            } else if k == n {
                (Name::created(name.clone(), Token::End, Vec::new()), None)
            } else {
                let joint = parts[k - 1].joint_with(&parts[k], tolerances[k]);
                (
                    Name::vertex(vec![pieces[k - 1].clone(), pieces[k].clone()]),
                    Some(joint),
                )
            };
            if joint == Some(JointKind::Reversal) {
                return Err(CurveFailure::TurnsBack {
                    at: parts[k % n].start(),
                });
            }
            points.push(point);
            joints.push(joint);
        }
        let mut all: Vec<&Name> = pieces.iter().chain(&points).collect();
        all.sort();
        let total = all.len();
        all.dedup();
        assert!(
            all.len() == total,
            "the names of the pieces and points of the curve {} are distinct",
            name.to_text()
        );
        assert!(
            tolerances.iter().all(|&t| {
                t.is_finite()
                    && compare_exact(
                        t,
                        LINEAR_RESOLUTION,
                        "a tolerance as given, checked as the precondition",
                    ) != Ordering::Less
            }),
            "the tolerance of a point of a curve is at least the linear resolution"
        );
        Ok(CurveEntry {
            name,
            chain,
            pieces,
            points,
            joints,
            tolerances,
            on,
            fit: None,
            edit: None,
        })
    }

    /// The entry with what the rebuild of the curve reports: its control points and its deviation.
    pub fn with_fit(self, fit: CurveFit) -> CurveEntry {
        CurveEntry { fit: Some(fit), ..self }
    }

    /// What the rebuild of the curve reports; none for a curve that is not rebuilt.
    pub fn fit(&self) -> Option<CurveFit> {
        self.fit
    }

    /// The entry with what the Edit Curve that made it reports for its page and its handles, as its regeneration
    /// computed it.
    ///
    /// # Cost
    /// One allocation, shared by the clones of the entry.
    pub fn with_edit(self, report: EditCurveReport) -> CurveEntry {
        CurveEntry {
            edit: Some(Arc::new(report)),
            ..self
        }
    }

    /// What the Edit Curve that made the curve reports ([`crate::EditCurveFeature::regenerate`]); none for a curve of
    /// another feature.
    pub fn edit(&self) -> Option<&EditCurveReport> {
        self.edit.as_deref()
    }

    /// The name of the curve, that of its feature, e.g. Helix 1.
    pub fn name(&self) -> &Name {
        &self.name
    }

    /// The pieces in the direction of the curve, each run along its curve.
    pub fn chain(&self) -> &CurveChain {
        &self.chain
    }

    /// The names of the pieces, in the order of the chain.
    pub fn piece_names(&self) -> &[Name] {
        &self.pieces
    }

    /// The names of the points: the start, the joints in order, and the end of an open curve.
    pub fn point_names(&self) -> &[Name] {
        &self.points
    }

    /// The kind of the joint at the point `index`; none at an end of an open curve.
    ///
    /// # Preconditions
    /// `index` is below the number of points.
    pub fn joint(&self, index: usize) -> Option<JointKind> {
        self.joints[index]
    }

    /// The tolerance of the point `index`: within it the pieces meet there.
    ///
    /// # Preconditions
    /// `index` is below the number of points.
    pub fn tolerance(&self, index: usize) -> f64 {
        self.tolerances[index]
    }

    /// The Face the piece `piece` lies on, as its feature made it; none for a piece in space.
    ///
    /// # Preconditions
    /// `piece` is below the number of pieces.
    pub fn on(&self, piece: usize) -> Option<&PieceOnFace> {
        self.on[piece].as_ref()
    }

    /// The point `index` in space: where piece `index` starts, at the end of an open curve where its last piece ends.
    ///
    /// # Preconditions
    /// `index` is below the number of points.
    ///
    /// # Cost
    /// One evaluation of a curve.
    pub fn point(&self, index: usize) -> Vec3 {
        let parts = self.chain.pieces();
        match parts.get(index) {
            Some(piece) => piece.start(),
            None => parts[parts.len() - 1].end(),
        }
    }

    /// The tolerance of the piece `piece`: the larger of the tolerances of the points at its ends, within which its
    /// ends meet the pieces beside it.
    ///
    /// # Preconditions
    /// `piece` is below the number of pieces.
    pub fn piece_tolerance(&self, piece: usize) -> f64 {
        let next = (piece + 1) % self.points.len();
        largest_tolerance([self.tolerances[piece], self.tolerances[next]])
    }

    /// The box of the curve: the union of the boxes of its pieces, each in `frame` (a transform from the world into the
    /// coordinates of the box).
    ///
    /// # Cost
    /// A box per piece.
    pub fn bounding_box(&self, frame: &Transform) -> Box3 {
        self.chain.pieces().iter().fold(Box3::empty(), |b, p| {
            b.union(&p.curve.transformed(frame).bounding_box(p.t0, p.t1))
        })
    }

    /// The point index of the start of the piece `piece` and of its end.
    ///
    /// # Preconditions
    /// `piece` is below the number of pieces.
    pub fn ends_of(&self, piece: usize) -> (usize, usize) {
        (piece, (piece + 1) % self.points.len())
    }
}

/// The names of the pieces of the curve `curve` that the feature `feature` made: the curve itself for one piece; for
/// several, each the curve with a `Piece` link in `feature` whose key is the evidence around `bounds` (what bounds the
/// two ends of the piece and what it lies on in the sources), ranked by `boxes` in one split group where that evidence
/// is equal.
///
/// # Preconditions
/// At least one piece; `bounds` and `boxes` have one entry per piece.
///
/// # Cost
/// A split group of the pieces and a node per name.
pub fn curve_piece_names(curve: &Name, feature: &Name, bounds: Vec<Vec<Name>>, boxes: Vec<Box3>) -> Vec<Name> {
    assert!(
        !bounds.is_empty() && bounds.len() == boxes.len(),
        "a curve has a piece, and every piece its bounds and its box"
    );
    if bounds.len() == 1 {
        return vec![curve.clone()];
    }
    let evidence = bounds.into_iter().map(Evidence::around).collect();
    let group = Arc::new(SplitGroup::ranked(evidence, boxes));
    group
        .keys()
        .iter()
        .map(|key| {
            Name::linked(
                curve.clone(),
                Link::new(LinkKind::Piece, feature.clone(), key.clone(), Some(Arc::clone(&group))),
            )
        })
        .collect()
}

/// Why a curve feature fails: the failures the curve features share, as [`crate::SubdFailure`] is one for the tools of
/// a cage, and those of each curve feature. Every variant carries data only; the text for the user comes from the
/// application.
#[derive(Clone, Debug, PartialEq)]
pub enum CurveFailure {
    /// A joint of the curve turns back on itself: the tangents of the two pieces there are opposite.
    TurnsBack {
        /// The place of the joint.
        at: Vec3,
    },
    /// More than two of the curves a curve feature takes end at one point. The curves whose ends meet there, sorted.
    NotAChain {
        /// The curves, as the sketches, bodies and curve features name them.
        curves: Vec<Name>,
    },
    /// A curve feature takes one chain of curves and the curves chosen make none or several. The first curve of each
    /// chain.
    NotOneChain {
        /// The first curve of each chain.
        chains: Vec<Name>,
    },
    /// Project Curve: the source lies in no plane and no plane is chosen, or it is straight and spans none.
    ProjectionNoDirection {
        /// The pieces of the source.
        sources: Vec<Name>,
    },
    /// Project Curve: the source has a tangent along the direction of the projection, where its image in the plane has
    /// a cusp or stops.
    SourceAlongDirection {
        /// The piece of the source.
        source: Name,
        /// The place of the tangent.
        at: Vec3,
    },
    /// Project Curve: the image of the source in the plane lies on itself over a stretch: two pieces of the extrusion
    /// of the image lie on each other.
    SourceImageOverlaps {
        /// The two pieces of the source.
        sources: Vec<Name>,
    },
    /// Project Curve: the projection meets the Faces nowhere, or no height lies on the side of the sense.
    ProjectionMisses,
    /// Project Curve: the pieces of the projection make more than one chain.
    ProjectionSeveral {
        /// The first Face of each chain.
        faces: Vec<Name>,
        /// The number of chains.
        count: usize,
        /// The first loose end in the order of the source.
        at: Vec3,
    },
    /// Project Curve: more than two pieces of the projection meet at one point.
    ProjectionBranches {
        /// The Faces of the pieces at the point.
        faces: Vec<Name>,
        /// The point.
        at: Vec3,
    },
    /// Project Curve: a Face lies on the extrusion of the image over a region.
    FaceOnProjection {
        /// The Face.
        face: Name,
        /// The piece of the source the Face lies on the extrusion of.
        source: Name,
    },
    /// Project Curve: an intersection of the arrangement of the projection failed.
    ProjectionFailed {
        /// The two Faces, of the extrusion and of the part; the Faces of the extrusion by the pieces of the source.
        faces: Vec<Name>,
    },
    /// Edit Curve: no curve is chosen.
    NoInput,
    /// A rebuild with a degree it does not take.
    DegreeOutOfRange {
        /// The degree asked for.
        degree: u32,
        /// The lowest degree of a rebuild.
        lowest: u32,
        /// The highest degree of a rebuild, that of the kernel's NURBS.
        highest: u32,
    },
    /// A rebuild by a number of control points below the fewest its kept corners and held points need, or above the
    /// most of any fit ([`Rebuild::fewest`], [`Rebuild::most`]).
    CountOutOfRange {
        /// The number asked for.
        count: u32,
        /// The fewest.
        fewest: u32,
        /// The most.
        most: u32,
    },
    /// A rebuild within a tolerance not above the linear resolution, which no deviation can be told from.
    ToleranceBelowResolution {
        /// The tolerance asked for, in mm.
        tolerance: f64,
    },
    /// A held tangent of a rebuild comes out with a length that is not positive: the curve would leave its end
    /// backwards.
    TangentNotHeld {
        /// 0 for the start, 1 for the end.
        end: usize,
    },
    /// The least squares of a rebuild have no unique solution, or a fit cannot be measured.
    RebuildFailed,
    /// Edit Curve: a move sets a weight that is not positive.
    WeightNotPositive {
        /// The index of the move.
        index: usize,
    },
    /// Edit Curve: the curve with its control points moved or laid into the plane is not regular there: it folds or
    /// stands still.
    EditedCurveSingular {
        /// The place.
        at: Vec3,
    },
}

impl CurveFailure {
    /// Checks a rebuild against what it takes, before it runs: its degree from [`REBUILD_MIN_DEGREE`] to
    /// [`MAX_NURBS_DEGREE`], a count from the fewest to the most control points for `corners` kept corners of a
    /// `closed` chain or an open one ([`Rebuild::fewest`], [`Rebuild::most`]), a finite tolerance above the linear
    /// resolution (by more than the accuracy of a fit, within which the two cannot be told apart).
    ///
    /// # Errors
    /// [`CurveFailure::DegreeOutOfRange`], [`CurveFailure::CountOutOfRange`], [`CurveFailure::ToleranceBelowResolution`].
    ///
    /// # Examples
    /// ```
    /// use pm_features::CurveFailure;
    /// use pm_geometric_algorithms::{Rebuild, RebuildMethod};
    ///
    /// let rebuild = Rebuild {
    ///     degree: 3,
    ///     method: RebuildMethod::Count(3),
    ///     hold_ends: true,
    ///     hold_tangents: false,
    ///     keep_corners: false,
    /// };
    /// let below = CurveFailure::CountOutOfRange { count: 3, fewest: 4, most: rebuild.most() };
    /// assert_eq!(CurveFailure::check_rebuild(&rebuild, 0, false), Err(below));
    /// let tight = Rebuild { method: RebuildMethod::Tolerance(1e-6), ..rebuild };
    /// assert_eq!(
    ///     CurveFailure::check_rebuild(&tight, 0, false),
    ///     Err(CurveFailure::ToleranceBelowResolution { tolerance: 1e-6 })
    /// );
    /// ```
    pub fn check_rebuild(rebuild: &Rebuild, corners: usize, closed: bool) -> Result<(), CurveFailure> {
        let highest = u32::try_from(MAX_NURBS_DEGREE).expect("the highest degree fits 32 bits");
        if !(REBUILD_MIN_DEGREE..=highest).contains(&rebuild.degree) {
            return Err(CurveFailure::DegreeOutOfRange {
                degree: rebuild.degree,
                lowest: REBUILD_MIN_DEGREE,
                highest,
            });
        }
        match rebuild.method {
            RebuildMethod::Count(count) => {
                let (fewest, most) = (rebuild.fewest(corners, closed), rebuild.most());
                if !(fewest..=most).contains(&count) {
                    return Err(CurveFailure::CountOutOfRange { count, fewest, most });
                }
            }
            RebuildMethod::Tolerance(tolerance) => {
                let above = tolerance.is_finite()
                    && match compare_with_tolerance(tolerance, LINEAR_RESOLUTION, FIT_ACCURACY) {
                        Comparison::Greater => true,
                        Comparison::Less | Comparison::Within => false,
                    };
                if !above {
                    return Err(CurveFailure::ToleranceBelowResolution { tolerance });
                }
            }
        }
        Ok(())
    }

    /// The failure of a curve feature for the failure of its rebuild: [`CurveFailure::TangentNotHeld`] with the end,
    /// [`CurveFailure::RebuildFailed`] for least squares without a unique solution or a fit that cannot be measured.
    pub fn of_rebuild(error: RebuildError) -> FeatureError {
        FeatureError::Curve(match error {
            RebuildError::TangentNotHeld { end } => CurveFailure::TangentNotHeld { end },
            RebuildError::Singular | RebuildError::NotConverged => CurveFailure::RebuildFailed,
        })
    }

    /// The failure of a curve feature whose curves do not join into one chain: [`CurveFailure::NotAChain`] for a
    /// branch, [`CurveFailure::NotOneChain`] for none or several chains.
    pub fn of_chain(failure: ChainFailure) -> FeatureError {
        FeatureError::Curve(match failure {
            ChainFailure::Branch(curves) => CurveFailure::NotAChain { curves },
            ChainFailure::NotOne(chains) => CurveFailure::NotOneChain { chains },
        })
    }
}

/// Why the curves of objects do not join into the chains a place takes ([`State::curve_chains`],
/// [`State::curve_chain`]). Each caller maps it onto the error of its feature.
#[derive(Clone, Debug, PartialEq)]
pub enum ChainFailure {
    /// More than two curves end at one point: the curves whose ends meet there, sorted.
    Branch(Vec<Name>),
    /// One chain is taken and the curves make none or several: the first curve of each chain.
    NotOne(Vec<Name>),
}

impl State {
    /// The construction curves so far, in the order of their features.
    pub fn curves(&self) -> impl Iterator<Item = &CurveEntry> + '_ {
        self.curve_entries().iter().map(|c| &**c)
    }

    /// The construction curve with this index.
    ///
    /// # Preconditions
    /// The index is below the number of curves.
    pub fn curve_at(&self, index: u32) -> &CurveEntry {
        &self.curve_entries()[index as usize]
    }

    /// The point `index` of the construction curve `curve` in space ([`CurveEntry::point`]).
    ///
    /// # Preconditions
    /// `curve` is below the number of curves, `index` below the number of its points.
    pub fn curve_point(&self, curve: u32, index: u32) -> Vec3 {
        self.curve_at(curve).point(index as usize)
    }

    /// The pieces of the curve object `object` with their names and tolerances, in its direction: of an Edge, a piece
    /// of one, an entity of a sketch or a piece of one the one curve ([`State::curve_of`]) named after the object, with
    /// the tolerance of the Edge or the linear resolution; of a construction curve the pieces of its chain, each named
    /// after its piece, with the tolerance of the points at its ends ([`CurveEntry::piece_tolerance`]); none for an
    /// object without a curve (a point entity, an entity of a Surface Sketch whose image runs across Edges, an object
    /// of another kind).
    ///
    /// # Errors
    /// Those of [`State::curve_of`].
    ///
    /// # Cost
    /// A clone of a shared curve per piece.
    pub fn curve_pieces(&self, object: Located) -> Result<Option<Vec<BoundaryCurve>>, FeatureError> {
        if let Located::Curve(c) = object {
            let entry = self.curve_at(c);
            let pieces = entry.chain.pieces().iter().zip(&entry.pieces).enumerate();
            return Ok(Some(
                pieces
                    .map(|(k, (piece, name))| BoundaryCurve {
                        curve: piece.curve.clone(),
                        t0: piece.t0,
                        t1: piece.t1,
                        tol: entry.piece_tolerance(k),
                        source: name.clone(),
                    })
                    .collect(),
            ));
        }
        let Some((curve, t0, t1)) = self.curve_of(object)? else {
            return Ok(None);
        };
        let tol = match object {
            Located::Edge(edge) | Located::EdgePiece(edge, _) => self.world().edge(edge).largest_tolerance(),
            _ => LINEAR_RESOLUTION,
        };
        Ok(Some(vec![BoundaryCurve {
            curve,
            t0,
            t1,
            tol,
            source: self.name_of(object),
        }]))
    }

    /// The pieces of curves the objects `hits` are ([`State::curve_pieces`]), in the order of the objects.
    ///
    /// # Parameters
    /// - `hits`: curves of sketches, Edges, pieces of either and construction curves.
    ///
    /// # Errors
    /// [`FeatureError::Sketch`] with [`SketchError::WrongEntityKind`] for an object that has no curve (a point, an
    /// entity of a Surface Sketch whose image runs across Edges); the errors of the image of an entity
    /// ([`State::curve_of`]).
    ///
    /// # Cost
    /// A clone of a shared curve per piece.
    pub fn boundary_curves(&self, hits: &[Located]) -> Result<Vec<BoundaryCurve>, FeatureError> {
        let mut curves = Vec::with_capacity(hits.len());
        for &hit in hits {
            let pieces = self
                .curve_pieces(hit)?
                .ok_or_else(|| FeatureError::Sketch(SketchError::WrongEntityKind(self.name_of(hit))))?;
            curves.extend(pieces);
        }
        Ok(curves)
    }

    /// The chains the curves of `hits` join into ([`BoundaryCurve::chains`]): the ends of two pieces are one point
    /// within the sum of their tolerances. A chain runs along its first piece, so the pieces of a construction curve
    /// that comes first run as that curve runs.
    ///
    /// # Parameters
    /// - `hits`: curves of sketches, Edges, pieces of either and construction curves.
    /// - `failure`: the error of the caller's feature for a failure of the chains (e.g. [`CurveFailure::of_chain`]).
    ///
    /// # Errors
    /// `failure` of [`ChainFailure::Branch`] with the curves at a point where more than two meet; those of
    /// [`State::boundary_curves`].
    ///
    /// # Cost
    /// O(n²) comparisons of points for n pieces.
    pub fn curve_chains(
        &self,
        hits: &[Located],
        failure: impl Fn(ChainFailure) -> FeatureError,
    ) -> Result<Vec<BoundaryChain>, FeatureError> {
        BoundaryCurve::chains(&self.boundary_curves(hits)?).map_err(|branch| failure(ChainFailure::Branch(branch.0)))
    }

    /// The one chain the curves of `hits` join into ([`State::curve_chains`]), for a place that takes a path, a rail,
    /// a target or a source.
    ///
    /// # Errors
    /// `failure` of [`ChainFailure::NotOne`] with the first curve of each chain if the curves make none or several;
    /// those of [`State::curve_chains`].
    pub fn curve_chain(
        &self,
        hits: &[Located],
        failure: impl Fn(ChainFailure) -> FeatureError,
    ) -> Result<BoundaryChain, FeatureError> {
        let mut chains = self.curve_chains(hits, &failure)?;
        if chains.len() == 1 {
            return Ok(chains.remove(0));
        }
        Err(failure(ChainFailure::NotOne(
            chains.into_iter().map(|c| c.sources[0].clone()).collect(),
        )))
    }
}

/// The chain of a construction curve as a [`SketchPath`](pm_sketch::SketchPath) for a sweep: its pieces with their
/// names, each with the axis its curve turns about as the direction of its frame ([`pm_geometry::Curve::turning_axis`]
/// within the linear resolution: the normal of the plane of a planar piece, the axis of a helix).
///
/// # Cost
/// A clone of every curve and the axis of every piece.
pub(crate) fn curve_path(entry: &CurveEntry) -> pm_sketch::SketchPath {
    let directions = entry
        .chain
        .pieces()
        .iter()
        .map(|p: &ChainPiece| p.curve.turning_axis(p.t0, p.t1, LINEAR_RESOLUTION))
        .collect();
    pm_sketch::SketchPath::of_chain(entry.chain.clone(), entry.pieces.clone(), directions)
}
