//! Edit Curve: a curve feature that rebuilds picked curves (Edges, curves of sketches, curve features) as one clean
//! B-spline, the base, of a chosen degree and number of control points or with the fewest control points within a
//! tolerance ([`GeometricAlgorithmsChain::rebuilt`]), moves its control points and may lay it into a plane.
//!
//! The base is fitted anew from the input at every regeneration, and nothing of the result is stored: the moves are
//! kept relative to the base. A move names its control point by its index among the number of control points the base
//! had when it was made; while that number stays, the move acts on the same control point whatever happens to the
//! input, and an edit rides on its input. Where the number changed, the move acts on the control point whose share of
//! the curve lies nearest to the share it kept, and the feature warns. Laid into a plane, every control point is moved
//! onto it along its normal, which moves the curve onto it exactly. The result is held as its C2 pieces
//! ([`SplineData::chain`]) and put into the state as a construction curve; the world does not change.
//!
//! **Cost:** the rebuild dominates ([`GeometricAlgorithmsChain::rebuilt`]); the frames are one carriage over the pieces
//! of the base and an evaluation per control point, the moves O(moves), or O(moves · n) where they are matched by
//! place.

use std::cmp::Ordering;

use pm_expression::NumberKind;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Rebuild, RebuildMethod, Rebuilt};
use pm_geometry::{
    ChainCarriage, ChainPiece, CurveChain, CurveEval, JointKind, NurbsError, Plane, SplineData, same_knot,
};
use pm_naming::{EntityKind, Name, Reference};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, clamp_exact, compare_exact, compare_parameters,
    largest_exact, smaller_exact,
};

use crate::curves::{CurveEntry, CurveFailure, CurveFit, curve_piece_names};
use crate::error::{FeatureError, FeatureWarning};
use crate::feature::FeatureHeader;
use crate::parameter::{Coordinate, FeatureParameter, NumberSlot};
use crate::plane_choice::{PlaneChoice, PointChoice};
use crate::reference::{Located, Need};
use crate::regeneration::Regeneration;

/// The axes in which the offset of a move is given.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MoveFrame {
    /// The axes of the world: x, y and z.
    World,
    /// The frame of the base at the control point: its tangent, its normal and its binormal.
    Curve,
}

/// A move of a control point of an Edit Curve: which control point it was made on, where it places it and with which
/// weight.
///
/// Invariant: `index` < `of`; `share` in [0, 1]; `offset` finite. Established by [`ControlMove::new`] and
/// [`ControlMove::with_offset`]; the weight is checked when the feature regenerates.
///
/// # Cost
/// About 80 bytes and a reference.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlMove {
    index: u32,
    of: u32,
    share: f64,
    frame: MoveFrame,
    offset: Vec3,
    to: Option<Reference>,
    weight: Option<f64>,
    active: bool,
}

impl ControlMove {
    /// A move of the control point `index` of a base of `of` control points, whose share of the curve was `share`
    /// then, as the kernel reported it ([`EditCurveReport::shares`]): no offset in the world frame, no reference point,
    /// no weight, active.
    ///
    /// # Preconditions
    /// [`ControlMove::holds`] of `index`, `of` and `share`.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{ControlMove, MoveFrame};
    /// use pm_numerics::Vec3;
    ///
    /// let up = ControlMove::new(4, 9, 0.5).with_offset(MoveFrame::World, Vec3::new(0.0, 0.0, 10.0));
    /// assert_eq!((up.index(), up.of(), up.offset()), (4, 9, Vec3::new(0.0, 0.0, 10.0)));
    /// assert!(up.is_active() && up.weight().is_none());
    /// ```
    pub fn new(index: u32, of: u32, share: f64) -> ControlMove {
        assert!(
            ControlMove::holds(index, of, share),
            "a move acts on one of the control points it counts at a share in [0, 1], got {index} of {of} at {share}"
        );
        ControlMove {
            index,
            of,
            share,
            frame: MoveFrame::World,
            offset: Vec3::ZERO,
            to: None,
            weight: None,
            active: true,
        }
    }

    /// True if a move of the control point `index` of `of` at the share `share` holds the invariant of a move: `index`
    /// < `of`, `share` finite and in [0, 1]. What a reader of moves from outside checks before it makes one.
    ///
    /// # Examples
    /// ```
    /// use pm_features::ControlMove;
    ///
    /// assert!(ControlMove::holds(0, 1, 0.0) && ControlMove::holds(8, 9, 1.0));
    /// assert!(!ControlMove::holds(9, 9, 1.0) && !ControlMove::holds(0, 9, 1.5) && !ControlMove::holds(0, 9, f64::NAN));
    /// ```
    pub fn holds(index: u32, of: u32, share: f64) -> bool {
        index < of
            && share.is_finite()
            && compare_exact(share, 0.0, "a share as reported, against the ends of [0, 1]") != Ordering::Less
            && compare_exact(share, 1.0, "a share as reported, against the ends of [0, 1]") != Ordering::Greater
    }

    /// The move with the offset `offset` in the axes `frame`.
    ///
    /// # Preconditions
    /// `offset` is finite.
    pub fn with_offset(self, frame: MoveFrame, offset: Vec3) -> ControlMove {
        assert!(offset.is_finite(), "the offset of a move is finite, got {offset:?}");
        ControlMove { frame, offset, ..self }
    }

    /// The move placing its control point at the point `to` (of the kinds [`PointChoice::KINDS`]) plus its offset, or,
    /// none, at its place plus its offset.
    pub fn with_to(self, to: Option<Reference>) -> ControlMove {
        ControlMove { to, ..self }
    }

    /// The move setting the weight `weight` of its control point, or none.
    pub fn with_weight(self, weight: Option<f64>) -> ControlMove {
        ControlMove { weight, ..self }
    }

    /// The move acting or not.
    pub fn with_active(self, active: bool) -> ControlMove {
        ControlMove { active, ..self }
    }

    /// The index of the control point the move was made on.
    pub fn index(&self) -> u32 {
        self.index
    }

    /// The number of control points the base had when the move was made.
    pub fn of(&self) -> u32 {
        self.of
    }

    /// The share of the curve of the control point then.
    pub fn share(&self) -> f64 {
        self.share
    }

    /// The axes of the offset.
    pub fn frame(&self) -> MoveFrame {
        self.frame
    }

    /// The offset: x, y, z in the world; along the tangent, the normal and the binormal in the frame of the curve.
    pub fn offset(&self) -> Vec3 {
        self.offset
    }

    /// The point the control point is placed at plus the offset; none for the place of the control point.
    pub fn to(&self) -> Option<&Reference> {
        self.to.as_ref()
    }

    /// The weight the move sets; none for the weight as it is.
    pub fn weight(&self) -> Option<f64> {
        self.weight
    }

    /// Whether the move acts.
    pub fn is_active(&self) -> bool {
        self.active
    }
}

/// An Edit Curve feature: curves rebuilt as one B-spline whose control points are moved and which may be laid into a
/// plane (see the module).
///
/// Invariant: none beyond those of its parts; the inputs, the rebuild and the weights are checked when the feature
/// regenerates, so that a value out of range is a failure the user can repair.
///
/// # Cost
/// The header, the references and the moves: about 100 bytes plus 8 per input and 80 per move.
#[derive(Clone, Debug, PartialEq)]
pub struct EditCurveFeature {
    header: FeatureHeader,
    hidden: bool,
    inputs: Vec<Reference>,
    rebuild: Rebuild,
    moves: Vec<ControlMove>,
    flatten_onto: Option<PlaneChoice>,
}

/// Where a move acts in a regeneration: its control point and whether it was matched by place, the number of control
/// points having changed since it was made.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct MoveTarget {
    /// The index of the control point.
    pub point: usize,
    /// True if the move was made on a base with another number of control points.
    pub by_place: bool,
}

/// What a regenerated Edit Curve reports for its page and its handles.
///
/// Invariant: `base`, `points`, `weights`, `shares` and `frames` have one entry per control point; `moves` one per
/// move. Established by [`EditCurveFeature::report`].
///
/// # Cost
/// About 150 bytes per control point, 16 per move and 32 per place of the deviation.
#[derive(Clone, Debug, PartialEq)]
pub struct EditCurveReport {
    /// The degree.
    pub degree: usize,
    /// The control points of the base.
    pub base: Vec<Vec3>,
    /// The control points after the moves and the flattening.
    pub points: Vec<Vec3>,
    /// The weight of every control point, 1 where no move sets one.
    pub weights: Vec<f64>,
    /// The share of the curve of every control point, its Greville abscissa.
    pub shares: Vec<f64>,
    /// The frame of the base at every control point: the unit tangent, normal and binormal.
    pub frames: Vec<[Vec3; 3]>,
    /// Per move the control point it acts on.
    pub moves: Vec<MoveTarget>,
    /// The control points on kept corners, ascending.
    pub corners: Vec<usize>,
    /// The deviation of the base from the input, both ways, in mm.
    pub base_deviation: f64,
    /// The largest deviation of the edited curve from the input at the places of the rebuild, in mm.
    pub edited_deviation: f64,
    /// Along the edited curve, at the places of the rebuild, its point and its deviation from the input there.
    pub deviations: Vec<(Vec3, f64)>,
    /// False where a tolerance was asked and even the most control points miss it.
    pub reached: bool,
}

/// The curve of an Edit Curve and its report.
struct Edited {
    entry: CurveEntry,
    report: EditCurveReport,
}

impl EditCurveFeature {
    /// The kinds of objects the inputs take: Edges and their pieces, entities of sketches and their pieces, and
    /// construction curves.
    pub const INPUT_KINDS: [EntityKind; 5] = [
        EntityKind::Edge,
        EntityKind::EdgePiece,
        EntityKind::SketchEntity,
        EntityKind::SketchPiece,
        EntityKind::Curve,
    ];

    /// An Edit Curve named `name` (e.g. EditCurve 1, drawn with [`crate::Part::new_feature_name`]), not suppressed and
    /// shown.
    ///
    /// # Parameters
    /// - `inputs`: the references to the curves, in any order and direction; they join into one chain.
    /// - `rebuild`: how the base is rebuilt.
    /// - `moves`: the moves of control points, in order.
    /// - `flatten_onto`: the plane the control points are laid into; none to leave them.
    ///
    /// # Examples
    /// ```
    /// use pm_features::{ControlMove, EditCurveFeature, MoveFrame};
    /// use pm_geometric_algorithms::{Rebuild, RebuildMethod};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    /// use pm_numerics::Vec3;
    ///
    /// let spline = Name::numbered(Some(Name::numbered(None, Token::Sketch, 1)), Token::InterpolatingSpline, 1);
    /// let inputs = vec![Reference::restore(EntityKind::SketchEntity, spline)];
    /// let rebuild = Rebuild {
    ///     degree: 5,
    ///     method: RebuildMethod::Count(9),
    ///     hold_ends: true,
    ///     hold_tangents: false,
    ///     keep_corners: false,
    /// };
    /// let up = ControlMove::new(4, 9, 0.5).with_offset(MoveFrame::World, Vec3::new(0.0, 0.0, 10.0));
    /// let name = Name::numbered(None, Token::EditCurve, 1);
    /// let feature = EditCurveFeature::new(name, inputs, rebuild, vec![up], None);
    /// assert_eq!(feature.references().len(), 1);
    /// ```
    pub fn new(
        name: Name,
        inputs: Vec<Reference>,
        rebuild: Rebuild,
        moves: Vec<ControlMove>,
        flatten_onto: Option<PlaneChoice>,
    ) -> EditCurveFeature {
        EditCurveFeature {
            header: FeatureHeader::new(name),
            hidden: false,
            inputs,
            rebuild,
            moves,
            flatten_onto,
        }
    }

    /// The name and whether the feature is suppressed.
    pub fn header(&self) -> &FeatureHeader {
        &self.header
    }

    /// The header, to suppress the feature or bring it back.
    pub(crate) fn header_mut(&mut self) -> &mut FeatureHeader {
        &mut self.header
    }

    /// True if the curve is hidden: the views of the application do not show it. Hiding changes no state.
    pub fn is_hidden(&self) -> bool {
        self.hidden
    }

    /// Hides the curve or shows it again.
    pub fn set_hidden(&mut self, hidden: bool) {
        self.hidden = hidden;
    }

    /// The references to the input curves.
    pub fn inputs(&self) -> &[Reference] {
        &self.inputs
    }

    /// How the base is rebuilt.
    pub fn rebuild(&self) -> &Rebuild {
        &self.rebuild
    }

    /// The moves, in order.
    pub fn moves(&self) -> &[ControlMove] {
        &self.moves
    }

    /// The plane the control points are laid into; none to leave them.
    pub fn flatten_onto(&self) -> Option<&PlaneChoice> {
        self.flatten_onto.as_ref()
    }

    /// The numbers of the feature as it is, to read or write: the degree, the number of control points or the
    /// tolerance, the offsets of the moves, then the weights they set, in the order of [`FeatureParameter`].
    pub(crate) fn numbers(&mut self) -> Vec<(FeatureParameter, NumberSlot<'_>)> {
        let mut numbers = vec![(FeatureParameter::Degree, NumberSlot::Count(&mut self.rebuild.degree))];
        numbers.push(match &mut self.rebuild.method {
            RebuildMethod::Count(count) => (FeatureParameter::ControlPoints, NumberSlot::Count(count)),
            RebuildMethod::Tolerance(tolerance) => (FeatureParameter::Tolerance, NumberSlot::length(tolerance)),
        });
        let mut weights = Vec::new();
        for (k, m) in self.moves.iter_mut().enumerate() {
            let offset = &mut m.offset;
            numbers.push((
                FeatureParameter::MoveOffset(k, Coordinate::X),
                NumberSlot::length(&mut offset.x),
            ));
            numbers.push((
                FeatureParameter::MoveOffset(k, Coordinate::Y),
                NumberSlot::length(&mut offset.y),
            ));
            numbers.push((
                FeatureParameter::MoveOffset(k, Coordinate::Z),
                NumberSlot::length(&mut offset.z),
            ));
            if let Some(weight) = &mut m.weight {
                weights.push((
                    FeatureParameter::MoveWeight(k),
                    NumberSlot::Real(NumberKind::Plain, weight),
                ));
            }
        }
        numbers.extend(weights);
        numbers
    }

    /// The references, in the order of the fields: the inputs, the reference point of every move that has one, the
    /// plane of the flattening (where it is a reference).
    pub fn references(&self) -> Vec<&Reference> {
        self.inputs
            .iter()
            .chain(self.moves.iter().filter_map(|m| m.to.as_ref()))
            .chain(self.flatten_onto.as_ref().and_then(PlaneChoice::reference))
            .collect()
    }

    /// Replaces reference number `index` in the order of [`EditCurveFeature::references`], when it is refreshed.
    ///
    /// # Preconditions
    /// `index` is below the number of references.
    pub fn set_reference(&mut self, index: usize, reference: Reference) {
        let slot = self
            .inputs
            .iter_mut()
            .chain(self.moves.iter_mut().filter_map(|m| m.to.as_mut()))
            .chain(self.flatten_onto.as_mut().and_then(PlaneChoice::reference_mut))
            .nth(index)
            .unwrap_or_else(|| panic!("an Edit Curve has no reference {index}"));
        *slot = reference;
    }

    /// Regenerates the curve:
    ///
    /// 1. **Chain.** Every input resolved with [`Need::Many`] to the kinds [`EditCurveFeature::INPUT_KINDS`], double
    ///    hits removed, joined into one chain with the tolerance of each curve ([`crate::State::curve_chain`]).
    /// 2. **Joints.** The kind of every joint by [`ChainPiece::joint_with`] with the sum of the tolerances of its two
    ///    curves: a reversal is [`CurveFailure::TurnsBack`]; with corners kept, the corners are kept.
    /// 3. **Checks** of the rebuild ([`CurveFailure::check_rebuild`]).
    /// 4. **Base:** the rebuild of the chain with the kept corners ([`GeometricAlgorithmsChain::rebuilt`]); a tolerance
    ///    it does not reach is [`FeatureWarning::ToleranceNotReached`].
    /// 5. **Frames** of the base at the shares of its control points: at the start the unit tangent T, the binormal B
    ///    the normal of the plane through the control points ([`Plane::through_points`] within the linear resolution)
    ///    made perpendicular to T, else any perpendicular of T, and N = B × T; carried along the pieces of the base by
    ///    [`ChainCarriage::turning_at_corners`]; at a kept corner that of the piece after it.
    /// 6. **Moves**, in order, the active ones: each on its control point (the one of its index while the base has as
    ///    many control points as when it was made, else the one nearest by share, of a closed base around, of two
    ///    equally near the lower index, with [`FeatureWarning::MovesMatchedByPlace`]); placed at the place the moves
    ///    before it gave, or at its reference point, plus its offset in its frame; with its weight.
    /// 7. **Flattening:** every control point moved onto the plane along its normal.
    /// 8. **Pieces** of the edited data ([`SplineData::chain`]): a weight that is not positive is
    ///    [`CurveFailure::WeightNotPositive`] with the last move that set it, a piece that is not regular
    ///    [`CurveFailure::EditedCurveSingular`] with the place.
    /// 9. **State:** the pieces as a chain ([`CurveEntry::new`]), each named after the curve and the input curves at
    ///    its ends: at a kept corner the two that meet there, at an end of the curve the one there; the base's count and
    ///    deviation as its fit ([`CurveEntry::with_fit`]). A joint that turns back is [`CurveFailure::TurnsBack`].
    ///
    /// # Errors
    /// [`FeatureError::Reference`]; [`FeatureError::Curve`] with [`CurveFailure::NoInput`] for no input, the failures
    /// of the chain ([`CurveFailure::of_chain`]), of the checks, of the rebuild ([`CurveFailure::of_rebuild`]) and those
    /// above; those of the plane of the flattening ([`PlaneChoice::chosen`]) and of a reference point
    /// ([`PointChoice::chosen`]).
    ///
    /// # Cost
    /// See the module.
    pub fn regenerate(&self, ctx: &mut Regeneration<'_>) -> Result<(), FeatureError> {
        let edited = self.edited(ctx)?;
        ctx.state_mut().push_curve(edited.entry);
        Ok(())
    }

    /// What the curve reports in the input of `ctx`, as [`EditCurveFeature::regenerate`] builds it: the base and the
    /// edited control points, their shares and frames, where each move acts and the deviations.
    ///
    /// # Errors
    /// Those of [`EditCurveFeature::regenerate`].
    ///
    /// # Cost
    /// That of [`EditCurveFeature::regenerate`].
    pub fn report(&self, ctx: &mut Regeneration<'_>) -> Result<EditCurveReport, FeatureError> {
        Ok(self.edited(ctx)?.report)
    }

    /// The curve and its report (see [`EditCurveFeature::regenerate`]).
    fn edited(&self, ctx: &mut Regeneration<'_>) -> Result<Edited, FeatureError> {
        if self.inputs.is_empty() {
            return Err(FeatureError::Curve(CurveFailure::NoInput));
        }
        let mut hits: Vec<Located> = Vec::new();
        for index in 0..self.inputs.len() {
            for hit in ctx.resolve_among(index, &Self::INPUT_KINDS, Need::Many)?.hits {
                if !hits.contains(&hit) {
                    hits.push(hit);
                }
            }
        }
        let input = ctx.input().curve_chain(&hits, CurveFailure::of_chain)?;
        let (chain, sources) = (&input.chain, &input.sources);
        let pieces = chain.pieces();
        let n = pieces.len();
        let closed = chain.is_closed();
        let mut kept = Vec::new();
        for j in if closed { 0 } else { 1 }..n {
            let before = (j + n - 1) % n;
            let tol = input.tolerances[before] + input.tolerances[j];
            match pieces[before].joint_with(&pieces[j], tol) {
                JointKind::Reversal => {
                    return Err(FeatureError::Curve(CurveFailure::TurnsBack { at: pieces[j].start() }));
                }
                JointKind::Corner if self.rebuild.keep_corners => kept.push(j),
                JointKind::Corner | JointKind::Tangent => {}
            }
        }
        CurveFailure::check_rebuild(&self.rebuild, kept.len(), closed).map_err(FeatureError::Curve)?;
        let rebuilt = chain.rebuilt(&kept, &self.rebuild).map_err(CurveFailure::of_rebuild)?;
        if let (false, RebuildMethod::Tolerance(tolerance)) = (rebuilt.reached(), self.rebuild.method) {
            ctx.warn(FeatureWarning::ToleranceNotReached {
                deviation: rebuilt.deviation(),
                tolerance,
                count: rebuilt.count(),
            });
        }
        let base = rebuilt.data();
        let base_chain = base.chain().expect("the rebuild measured its fit as its pieces");
        let shares = rebuilt.shares();
        let frames = frames(base, &base_chain, &shares);
        let targets: Vec<MoveTarget> = self.moves.iter().map(|m| target(m, &shares, closed)).collect();
        let matched: Vec<usize> = (0..self.moves.len())
            .filter(|&k| self.moves[k].active && targets[k].by_place)
            .collect();
        if !matched.is_empty() {
            ctx.warn(FeatureWarning::MovesMatchedByPlace {
                moves: matched,
                count: rebuilt.count(),
            });
        }
        let mut points = base.points().to_vec();
        let mut weights = vec![1.0; points.len()];
        let mut weighed_by: Vec<Option<usize>> = vec![None; points.len()];
        let mut reference = self.inputs.len();
        for (k, (m, target)) in self.moves.iter().zip(&targets).enumerate() {
            let index = reference;
            reference += usize::from(m.to.is_some());
            if !m.active {
                continue;
            }
            let i = target.point;
            let axes = match m.frame {
                MoveFrame::World => [Vec3::X, Vec3::Y, Vec3::Z],
                MoveFrame::Curve => frames[i],
            };
            let offset = axes[0] * m.offset.x + axes[1] * m.offset.y + axes[2] * m.offset.z;
            let from = match &m.to {
                Some(to) => {
                    let choice = PointChoice::On(to.clone());
                    let input = ctx.input();
                    choice.chosen(input, |_| ctx.resolve_among(index, &PointChoice::KINDS, Need::One))?
                }
                None => points[i],
            };
            points[i] = from + offset;
            if let Some(weight) = m.weight {
                weights[i] = weight;
                weighed_by[i] = Some(k);
            }
        }
        if let Some(choice) = &self.flatten_onto {
            let index = reference;
            let input = ctx.input();
            let plane = choice
                .chosen(input, |_| ctx.resolve_among(index, &PlaneChoice::KINDS, Need::One))?
                .frame(false);
            let (origin, normal) = (plane.origin(), plane.z());
            for point in &mut points {
                *point = *point - normal * (*point - origin).dot(normal);
            }
        }
        // A weight of 1 everywhere is no weight: the curve stays polynomial.
        let rational = weights
            .iter()
            .any(|&w| compare_exact(w, 1.0, "weights as the moves set them, 1 the weight of none") != Ordering::Equal);
        let edited = base
            .with_points(points, if rational { weights.clone() } else { Vec::new() })
            .map_err(|error| match error {
                NurbsError::Weight(i) => FeatureError::Curve(CurveFailure::WeightNotPositive {
                    index: weighed_by[i].expect("only a move sets a weight other than 1"),
                }),
                other => panic!("the points of a base take any finite place and positive weights, got {other:?}"),
            })?;
        let edited_chain = edited.chain().map_err(|error| match error {
            NurbsError::Singular(at) => {
                FeatureError::Curve(CurveFailure::EditedCurveSingular { at: edited.eval(at.x) })
            }
            other => panic!("the knots of a base make its pieces, got {other:?}"),
        })?;
        let name = self.header.name().clone();
        let names = piece_names(&name, &edited_chain, &rebuilt, sources, closed);
        let count = if closed {
            edited_chain.pieces().len()
        } else {
            edited_chain.pieces().len() + 1
        };
        let on = vec![None; edited_chain.pieces().len()];
        let entry = CurveEntry::new(name, edited_chain, names, vec![LINEAR_RESOLUTION; count], on)
            .map_err(FeatureError::Curve)?
            .with_fit(CurveFit {
                count: rebuilt.count(),
                deviation: rebuilt.deviation(),
            });
        let along = rebuilt.deviations(chain, &edited);
        let edited_deviation = largest_exact(
            along.iter().map(|&(_, d)| d),
            0.0,
            "distances of one curve from its input, the largest of which is its deviation",
        );
        let report = EditCurveReport {
            degree: base.degree(),
            base: base.points().to_vec(),
            points: edited.points().to_vec(),
            weights,
            shares,
            frames,
            moves: targets,
            corners: rebuilt.corners().iter().map(|c| c.point).collect(),
            base_deviation: rebuilt.deviation(),
            edited_deviation,
            deviations: along.into_iter().map(|(t, d)| (edited.eval(t), d)).collect(),
            reached: rebuilt.reached(),
        };
        Ok(Edited { entry, report })
    }
}

/// The control point `m` acts on among control points with the shares `shares`: the one of its index where the base
/// has as many control points as when it was made, else the one whose share lies nearest to the share it kept, on a
/// `closed` base around its seam, of two within the parameter resolution of each other the lower index.
fn target(m: &ControlMove, shares: &[f64], closed: bool) -> MoveTarget {
    if m.of as usize == shares.len() {
        return MoveTarget {
            point: m.index as usize,
            by_place: false,
        };
    }
    let distance = |s: f64| {
        let d = (s - m.share).abs();
        match closed {
            true => smaller_exact(
                d,
                1.0 - d,
                "two ways round a closed curve, the shorter of which is the distance",
            ),
            false => d,
        }
    };
    let mut point = 0;
    for (i, &s) in shares.iter().enumerate().skip(1) {
        if compare_parameters(distance(s), distance(shares[point])) == Comparison::Less {
            point = i;
        }
    }
    MoveTarget { point, by_place: true }
}

/// The frame of the base `data`, of the pieces `pieces`, at every share of `shares` (step 5 of
/// [`EditCurveFeature::regenerate`]).
fn frames(data: &SplineData, pieces: &CurveChain, shares: &[f64]) -> Vec<[Vec3; 3]> {
    let carriage = ChainCarriage::turning_at_corners(pieces).expect("the pieces of a B-spline have their derivatives");
    let first = &pieces.pieces()[0];
    let t = first
        .tangent_at(first.start_parameter())
        .normalized()
        .expect("a piece of a chain is regular");
    let normal = Plane::through_points(data.points(), LINEAR_RESOLUTION)
        .map(|plane| plane.frame().z())
        .filter(|&normal| !normal.is_parallel_within(t, 1.0, ANGULAR_RESOLUTION));
    let b = match normal {
        Some(normal) => (normal - t * normal.dot(t))
            .normalized()
            .expect("a normal not parallel to the tangent has a part across it"),
        None => t.any_perpendicular(),
    };
    let n = b.cross(t);
    shares
        .iter()
        .map(|&share| {
            let (k, at) = place_of(pieces.pieces(), share);
            let motion = carriage.at(k, at);
            [motion.apply_vector(t), motion.apply_vector(n), motion.apply_vector(b)]
        })
        .collect()
}

/// The piece of `pieces` (in the parameter of their data) that holds `share` and its parameter there: at a joint the
/// piece after it, beyond the last its end.
fn place_of(pieces: &[ChainPiece], share: f64) -> (usize, f64) {
    let k = pieces
        .iter()
        .rposition(|p| compare_parameters(share, p.t0) != Comparison::Less)
        .unwrap_or(0);
    let p = &pieces[k];
    (
        k,
        clamp_exact(share, p.t0, p.t1, "a share brought into the range of its piece"),
    )
}

/// The names of the pieces `edited` of the curve `name` (step 9 of [`EditCurveFeature::regenerate`]): each keyed by
/// the input curves `sources` at its ends, at a kept corner of `rebuilt` the two that meet there, at an end of an open
/// curve the one there; pieces between simple knots of a quadratic have none and are ranked by their boxes.
fn piece_names(name: &Name, edited: &CurveChain, rebuilt: &Rebuilt, sources: &[Name], closed: bool) -> Vec<Name> {
    let n = sources.len();
    let at_corner = |t: f64| -> Vec<Name> {
        rebuilt
            .corners()
            .iter()
            .filter(|c| same_knot(c.share, t) || closed && same_knot(c.share + 1.0, t))
            .flat_map(|c| [sources[(c.joint + n - 1) % n].clone(), sources[c.joint].clone()])
            .collect()
    };
    let pieces = edited.pieces();
    let last = pieces.len() - 1;
    let bounds = pieces
        .iter()
        .enumerate()
        .map(|(k, piece)| {
            let mut evidence = at_corner(piece.t0);
            evidence.extend(at_corner(piece.t1));
            if !closed && k == 0 {
                evidence.push(sources[0].clone());
            }
            if !closed && k == last {
                evidence.push(sources[n - 1].clone());
            }
            evidence.sort();
            evidence.dedup();
            evidence
        })
        .collect();
    let boxes = pieces.iter().map(|p| p.curve.bounding_box(p.t0, p.t1)).collect();
    curve_piece_names(name, name, bounds, boxes)
}

#[cfg(test)]
#[path = "edit_curve_tests.rs"]
mod tests;
