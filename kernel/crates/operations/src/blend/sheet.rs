//! The sheet of the blend: what phase B builds and phase C sews into the body, the pieces of the blend surfaces and
//! corner faces with their loops, the curves of their rims and the corners where the curves end, before anything is
//! in the body; with the helpers on it that both phases use.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::Arc;

use pm_face_algorithms::ExtendedEdge;
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{IntersectionError, LoopPiece};
use pm_geometry::{Blended, Continuation, Curve, NormalSide, PCurve, PCurveEval, Surface};
use pm_numerics::{
    Box2, Comparison, Vec3, compare_exact, compare_parameters, floored_tolerance, larger_exact, larger_tolerance,
    largest_tolerance, smaller_exact,
};
use pm_topology::{BlendKind, BlendSide, Direction, EdgeId, EdgeRef, FaceId, Facing, VertexId, World};

use super::{BlendCell, BlendError, SewPartner};

/// The sheet of one call: all pieces of all chains with the curves of their rims, before they are in the body.
///
/// Invariant: every use of a curve in a loop names an index into `curves`, every end of a curve an index into
/// `corners`; the loops are chained by the corners and run with the piece on their left, seen from the side of its
/// outward normal. Established by phase B.
#[derive(Clone, Debug)]
pub(super) struct Sheet {
    /// The pieces of every edge, chain by chain, then the corner faces and the end faces.
    pub pieces: Vec<SheetPiece>,
    /// The curves of the rims of all pieces, each once.
    pub curves: Vec<SheetCurve>,
    /// The ends of the curves, each place once.
    pub corners: Vec<SheetCorner>,
    /// The Edges the blend rounds, each once in ascending order. They go with their strips.
    pub blended: Vec<EdgeId>,
    /// The faces the blends touch along their contact curves, each once, ascending.
    pub supports: Vec<FaceId>,
}

/// Uses of one rim in the order of the pieces, prepared by [`Sheet::verified_rims`].
/// Each use has a PCurve verified on its Surface. An extension carries a PCurve for each
/// original Lane in Lane order, preserved by splitting the Edge.
#[derive(Clone, Debug, Default)]
pub(super) struct RimUses {
    /// At most two pieces bound one Curve of the sheet.
    pub uses: [Option<(usize, Direction)>; 2],
    /// For an extended Edge, its Lanes continued up to the sheet. Empty for other rims.
    pub continued: Box<[PCurve]>,
}

impl RimUses {
    /// The piece responsible for extending an Edge, or the first piece for an extension inside the sheet.
    ///
    /// # Preconditions
    /// The sheet has a piece.
    pub(super) fn extension_cell(&self, sheet: &Sheet) -> BlendCell {
        sheet.pieces[self.uses[0].map_or(0, |(p, _)| p)].cell
    }
}

impl SewPartner {
    /// Check agreement over the entire interval on this participant and return its verified tolerance.
    ///
    /// # Preconditions
    /// The Curve and PCurve cover the same finite, ordered range. The tolerance is finite and nonnegative.
    ///
    /// # Errors
    /// [`BlendError::ToleranceExceeded`] if a point is farther away than the largest local tolerance.
    /// [`BlendError::UnverifiedBoundary`] names this participant and the first unverified interval otherwise.
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsCurve::verified_on_surface`].
    pub(super) fn verify(
        self,
        curve: &Curve,
        surface: &Surface,
        pcurve: &PCurve,
        (a, b): (f64, f64),
        allowed: pm_numerics::Range,
    ) -> Result<f64, BlendError> {
        curve
            .verified_on_surface(surface, pcurve, a, b, allowed)
            .map_err(|why| {
                if pm_numerics::exceeds_local_tolerance(why.measured) {
                    BlendError::ToleranceExceeded(why.point, why.measured)
                } else {
                    BlendError::UnverifiedBoundary(self, Box::new(why))
                }
            })
    }
}

impl Sheet {
    /// Index the oriented uses of each Curve and verify every PCurve on the sheet and the body. A use the builder
    /// already proved over a range that holds that of its Curve within the Curve's tolerance ([`SheetUse::proven`])
    /// is not proven again.
    /// The PCurves on the continuation of an Edge are built once, before the Edge can be split.
    ///
    /// # Preconditions
    /// The sheet has a piece. Each Curve but a contact Curve bounds at most two pieces. Its supporting Faces and
    /// Edges still belong to `world` and have their original Lanes.
    ///
    /// # Errors
    /// [`BlendError::Unclosed`] with the support for a contact Curve that more than two pieces share: the blends of
    /// Edges on one line (an Edge interrupted by cuts), each of which covers the whole line, so that they cover one
    /// another.
    /// [`BlendError::IntersectionFailed`] if a Lane cannot be continued, or
    /// [`BlendError::UnverifiedBoundary`] for the first unverified interval of a boundary.
    ///
    /// # Cost
    /// One pass over Curves and uses plus the continuation and agreement checks.
    /// Two slots per Curve and storage for the PCurves of the continued Lanes.
    pub(super) fn verified_rims(&self, world: &World) -> Result<Vec<RimUses>, BlendError> {
        let mut rims = vec![RimUses::default(); self.curves.len()];
        for (p, piece) in self.pieces.iter().enumerate() {
            for u in piece.loops.iter().flatten() {
                let c = &self.curves[u.curve];
                let slot = rims[u.curve].uses.iter_mut().find(|x| x.is_none());
                let Some(slot) = slot else {
                    let (SheetCurveKind::Contact(face, _) | SheetCurveKind::Off(face, _)) = c.kind else {
                        unreachable!(
                            "only blends that touch one Face share a Curve beyond two, got {:?}",
                            c.kind
                        );
                    };
                    return Err(BlendError::Unclosed(face, None));
                };
                *slot = Some((p, u.direction));
                let tol = floored_tolerance(c.tol);
                // A proof over a range that holds the curve's, at a tolerance within that of the curve, holds over the
                // curve's range at the curve's tolerance: it bounds the distance at every place of its range.
                let holds = u.proven.is_some_and(|(proven, (lo, hi))| {
                    let order = |a: f64, b: f64| {
                        compare_exact(
                            a,
                            b,
                            "the range a use was proven over, against the curve's, of one parameter",
                        )
                    };
                    order(lo, c.t0) != Ordering::Greater
                        && order(c.t1, hi) != Ordering::Greater
                        && compare_exact(proven, tol, "a proven tolerance against the curve's, both stored")
                            != Ordering::Greater
                });
                if holds {
                    continue;
                }
                SewPartner::Sheet(piece.cell).verify(
                    &c.curve,
                    &piece.surface,
                    &u.pcurve,
                    (c.t0, c.t1),
                    pm_numerics::Range::point(tol),
                )?;
            }
        }
        for (c, rim) in self.curves.iter().zip(&mut rims) {
            let on_face = |f, pcurve: &PCurve, tol| {
                SewPartner::Face(f).verify(
                    &c.curve,
                    world.face(f).surface(),
                    pcurve,
                    (c.t0, c.t1),
                    pm_numerics::Range::point(tol),
                )
            };
            let tol = floored_tolerance(c.tol);
            for (f, on) in c.kind.faces_on(world) {
                if let Some(pcurve) = on {
                    on_face(f, pcurve, tol)?;
                }
            }
            if let SheetCurveKind::OnEdge(e) = c.kind {
                let edge = world.edge(e);
                let stored = larger_tolerance(tol, edge.tolerance());
                for lane in edge.lanes() {
                    on_face(lane.face().id(), lane.pcurve(), stored)?;
                }
            }
            if let SheetCurveKind::Extension(e) = c.kind {
                let edge = world.edge(e);
                rim.continued = edge
                    .lanes()
                    .enumerate()
                    .map(|(k, lane)| {
                        let pcurve = c
                            .continued_lane(lane.face().surface(), (edge.t0(), edge.t1()), (lane.pcurve(), k))
                            .map_err(|why| {
                                BlendError::IntersectionFailed(rim.extension_cell(self), SewPartner::Edge(e), why)
                            })?;
                        on_face(lane.face().id(), &pcurve, tol)?;
                        Ok(pcurve)
                    })
                    .collect::<Result<_, BlendError>>()?;
            }
        }
        Ok(rims)
    }

    /// The cross curves in the loops of the piece `piece`, as indices into the curves of the sheet: the curves along
    /// which it is joined to its neighbours in its chain ([`SheetCurveKind::Cross`]). Two pieces that share one are
    /// joined there.
    ///
    /// # Preconditions
    /// `piece` is a piece of the sheet.
    ///
    /// # Cost
    /// O(curves in the loops of the piece), one set.
    pub(super) fn cross_curves(&self, piece: usize) -> BTreeSet<usize> {
        self.pieces[piece]
            .loops
            .iter()
            .flatten()
            .map(|u| u.curve)
            .filter(|&c| matches!(self.curves[c].kind, SheetCurveKind::Cross))
            .collect()
    }

    /// The corners of the whole continuation ([`SheetCurveKind::Extension`]) of which the curve `curve` is a part: its
    /// own ends and those of the parts joined to it at the poles that split the continuation, in no particular order.
    /// The corner at a pole lies on no object of the body.
    ///
    /// # Preconditions
    /// The curve is a continuation.
    ///
    /// # Cost
    /// O(parts · curves of the sheet).
    pub(super) fn ends_of_continuation(&self, curve: usize) -> Vec<usize> {
        let SheetCurveKind::Extension(edge) = self.curves[curve].kind else {
            unreachable!("only a continuation of an edge has parts, the precondition");
        };
        let ends = |c: &SheetCurve| [c.start, c.end].map(|k| k.expect("a continuation runs between two corners"));
        let mut found = ends(&self.curves[curve]).to_vec();
        let mut next = 0;
        while next < found.len() {
            let at = found[next];
            next += 1;
            if !matches!(self.corners[at].on, CornerOn::Nothing) {
                continue;
            }
            let joined = self
                .curves
                .iter()
                .filter(|c| matches!(c.kind, SheetCurveKind::Extension(e) if e == edge));
            for k in joined.map(ends).filter(|k| k.contains(&at)).flatten() {
                if !found.contains(&k) {
                    found.push(k);
                }
            }
        }
        found
    }
}

/// A piece of the sheet: the blend surface of an edge or a corner face, with its loops.
#[derive(Clone, Debug)]
pub(super) struct SheetPiece {
    /// What it arises from.
    pub cell: BlendCell,
    /// The surface.
    pub surface: Surface,
    /// The orientation of its normal to the material.
    pub facing: Facing,
    /// The attribute of the face.
    pub blend: BlendKind,
    /// The rim, in the direction of travel.
    pub loops: Vec<Vec<SheetUse>>,
    /// For a blend, the curves of the sheet (indices) that its contact curves became, each with the side of the blend
    /// on which the support it touches there lies ([`BlendSide`]): what the face records on its lanes along them where
    /// that support stays across ([`pm_topology::LaneMut::set_blend_side`]). Empty for a corner and an end face.
    pub contacts: Vec<(usize, BlendSide)>,
}

/// A curve in a loop of a piece, or in a path a face is rerouted along.
#[derive(Clone, Debug)]
pub(super) struct SheetUse {
    /// Index into the curves of the sheet.
    pub curve: usize,
    /// Along: the loop runs through the curve in the direction of its parameter.
    pub direction: Direction,
    /// The curve on the surface of the piece, in the parameter of the curve.
    pub pcurve: PCurve,
    /// Where the builder already proved `pcurve` on the surface of the piece against the curve
    /// ([`GeometricAlgorithmsCurve::verified_on_surface`]). Empty where it was not.
    pub proven: Option<Proof>,
}

/// A proof that a PCurve lies on its surface along a curve: the tolerance proven and the range of the curve it was
/// proven over ([`GeometricAlgorithmsCurve::verified_on_surface`]).
pub(super) type Proof = (f64, (f64, f64));

/// A curve of the rim of the sheet.
#[derive(Clone, Debug)]
pub(super) struct SheetCurve {
    /// The curve.
    pub curve: Curve,
    /// Start of its range.
    pub t0: f64,
    /// End of its range.
    pub t1: f64,
    /// The corner at the start; both empty for a closed curve without corners.
    pub start: Option<usize>,
    /// The corner at the end.
    pub end: Option<usize>,
    /// The largest deviation of the curve from its curves on the surfaces, at least the linear resolution.
    pub tol: f64,
    /// What the curve is.
    pub kind: SheetCurveKind,
    /// For a continuation of an edge ([`SheetCurveKind::Extension`]) across the end of the data of its curve: that
    /// extension, of which `curve` is the joined curve. Empty elsewhere.
    pub beyond_data: Option<AcrossTheData>,
}

/// An edge extended across the end of the data of its curve, along which a curve of the sheet runs beyond its vertex
/// ([`pm_face_algorithms::FaceAlgorithmsEdgeRef::extended_beyond`]): the curves of its lanes come with the
/// continuation, on the surfaces of their faces.
///
/// Invariant: the curves in the parameter planes of `extended` are in the order of the lanes of the edge, which is
/// also that of the lanes of every piece of it ([`World::split_edge`] gives each piece its lanes in that order);
/// `continuation` is the continuation of the edge that extended it. Established by
/// [`pm_face_algorithms::FaceAlgorithmsEdgeRef::extended_beyond`] and its caller.
///
/// # Cost
/// The three curves of the extension and the continuation, shared.
#[derive(Clone, Debug)]
pub(super) struct AcrossTheData {
    /// The extension.
    pub extended: ExtendedEdge,
    /// The continuation of the edge, which extends a piece of the edge as it is when the extension is merged into it.
    pub continuation: Arc<dyn Continuation>,
}

impl AcrossTheData {
    /// The curve of the `k`-th lane of the extended edge, joined across the end of the data.
    ///
    /// # Preconditions
    /// `k` is 0 or 1.
    ///
    /// # Cost
    /// O(1).
    pub fn pcurve_of_lane(&self, k: usize) -> &PCurve {
        assert!(k < 2, "an extended edge has two lanes, got the lane {k}");
        &self.extended.joined.pcurves[k]
    }
}

/// What a curve of the sheet is.
#[derive(Clone, Debug)]
pub(super) enum SheetCurveKind {
    /// An exposed end of an internal blend on a sheet, with the direction of its single Lane.
    Rim(Direction),
    /// The blend touches the face along it tangentially: on that face with its curve there.
    Contact(FaceId, PCurve),
    /// A cross section of a blend: between two blends of a chain, or between a blend and a corner face.
    Cross,
    /// An edge of the body on which a contact curve lies: the blend meets the face beyond it along the edge, and the
    /// support vanishes in the strip.
    OnEdge(EdgeId),
    /// The continuation of an edge of the body beyond its vertex up to the sheet, on the curve of the edge; or up to
    /// a smooth edge of the face it continues, where it goes on as an `ExtensionAcross`. Where it passes a pole of the
    /// surface of a face of the edge, a corner lies there and the parts on both sides are curves of their own: none
    /// passes a pole.
    Extension(EdgeId),
    /// The continuation of the edge `.0` beyond a smooth edge of its face that its `Extension` crosses, up to the
    /// sheet: the cut of the face of the edge that grows along the continuation with the face beyond the smooth edge,
    /// which holds the contact curve it ends. Without an edge, the cut of the face that caps the other side of a blend
    /// with a support that goes on past the vertex at the end of its chain, from that vertex up to the contact curve
    /// it ends. Per face its curve there: the support of that contact curve first, then the face that grows.
    ExtensionAcross(Option<EdgeId>, [(FaceId, PCurve); 2]),
    /// The seam of two Faces of the wall at the end of a chain that share a Vertex there but no Edge (`super::wall`):
    /// the cut of their Surfaces from that Vertex to the turn of the cap where it pierces the blend. Both Faces grow
    /// along it up to the cap, and it becomes the Edge between them. Per Face its curve there.
    Seam([(FaceId, PCurve); 2]),
    /// A rim that borders no face of the body: the end of a sheet beyond a cap or a mitre, the piece of a contact
    /// curve beyond the place where the mitre of its blend begins, and beside a piece trimmed at its apex the piece of
    /// the contact curve beyond the cut with the blend across it and the part of the cross curve below the apex. A
    /// piece at such a rim never stays.
    Free,
    /// The piece of a contact curve where it has left its support: on the surface of that face, outside the face, with
    /// its curve there. It borders no face of the body, unless that face grows over it as a crossing face of another
    /// blend: at a mitre of two blends on different supports, the face beyond the edge between those supports grows
    /// up to the sheet of the other blend, and the contact curve of its own blend beyond that edge bounds the growth.
    /// A piece at such a rim stays only where the face borders it.
    Off(FaceId, PCurve),
    /// The sharp Edge of the band and an end Face, along a cross section or the cut beyond a wall exit.
    Section,
    /// The cap edge of a blend at the end of its chain (`super::cap`): the cut of the blend with the face of the body
    /// that caps it there, from one cap point to the other, on that face with its curve there, sharp. The face ends
    /// at it and borders the blend along it.
    Cap(FaceId, PCurve),
    /// The mitre of two blends whose chains end at one vertex (`super::cap`): the cut of both blend surfaces from the
    /// meeting of their contact curves on their common support to where it reaches the rim of one band, sharp. A cap
    /// edge of both pieces, which end at it and are joined along it.
    Mitre,
    /// The rim of an end Face on a support, from the Vertex of the chain or the wall exit to the contact Curve:
    /// on that face with its curve there, it ends the strip on it; sharp.
    EndOn(FaceId, PCurve),
    /// The cross section of a blend where it runs out with one contact curve on its edge: from the vertex where that
    /// contact curve meets the edge to the other contact curve, on the support of that one with its curve there,
    /// within the tolerance of the edge; it ends the strip on it. The blend touches that support along it within the
    /// tolerance.
    RunOut(FaceId, PCurve),
}

impl SheetCurve {
    /// A rim in the parameter of its Curve between the two supplied corners, in either traversal direction.
    ///
    /// # Preconditions
    /// The parameters are distinct and the Curve runs through the corners within `tol`.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn between(curve: Curve, [(a, i), (b, j)]: [(f64, usize); 2], tol: f64, kind: SheetCurveKind) -> Self {
        let (t0, t1, start, end) = match compare_exact(a, b, "two distinct places on the same rim in traversal order") {
            Ordering::Less => (a, b, i, j),
            Ordering::Greater => (b, a, j, i),
            Ordering::Equal => unreachable!("a rim joins distinct places"),
        };
        Self {
            curve,
            t0,
            t1,
            start: Some(start),
            end: Some(end),
            tol,
            kind,
            beyond_data: None,
        }
    }

    /// The curve on `surface` of this continuation of an edge ([`SheetCurveKind::Extension`]), from `lane`, the curve
    /// of the `k`-th lane of that edge (or of a piece of it) in a face on `surface`: the joined curve of that lane
    /// where the continuation extends the edge across the end of its data ([`AcrossTheData`]); otherwise continued over
    /// the range of the continuation from its end towards the edge, whose range is `along`
    /// ([`GeometricAlgorithmsCurve::continued_pcurve`] within the tolerance of the continuation). The curve of a lane
    /// holds beyond its edge only where it is exact, and up to a pole of the surface; a fitted one is fitted again over
    /// the continuation.
    ///
    /// # Preconditions
    /// The curve is a continuation beyond `along`, which passes no pole of `surface` ([`SheetCurveKind::Extension`]);
    /// `k` is 0 or 1 where it extends the edge across the end of its data.
    ///
    /// # Errors
    /// Those of [`GeometricAlgorithmsCurve::continued_pcurve`].
    ///
    /// # Cost
    /// That of [`GeometricAlgorithmsCurve::continued_pcurve`].
    pub(super) fn continued_lane(
        &self,
        surface: &Surface,
        along: (f64, f64),
        (lane, k): (&PCurve, usize),
    ) -> Result<PCurve, IntersectionError> {
        assert!(
            matches!(self.kind, SheetCurveKind::Extension(_)),
            "only a continuation of an edge continues the curve of its lane"
        );
        // Extended with the curve across the end of the data of the edge: the curve of the lane comes with it.
        if let Some(across) = &self.beyond_data {
            return Ok(across.pcurve_of_lane(k).clone());
        }
        let beyond_the_end = compare_exact(
            along.1,
            self.t0,
            "the end of an edge against the start of its continuation on the same curve, which begins there or beyond",
        ) != Ordering::Greater;
        let at = if beyond_the_end { self.t0 } else { self.t1 };
        self.curve
            .continued_pcurve(surface, lane, (self.t0, self.t1), at, self.tol)
            .map(|(pcurve, _)| pcurve)
    }
}

impl SheetCurveKind {
    /// Whether this is a bound of the band carried by the Body, on the interior of a Face
    /// or along an existing Edge. Either supplies a Lane at a turn onto a wall.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn on_support(&self) -> bool {
        matches!(self, Self::Contact(..) | Self::OnEdge(_))
    }

    /// The face of the body on whose surface the curve lies, where it is known: the support of a contact curve, inside
    /// it or beyond it, the support on which the rim of an end face lies, the support on which the cross section
    /// of a blend that runs out lies, and the face of a cap edge.
    pub(super) fn surface_of(&self) -> Option<FaceId> {
        match self {
            SheetCurveKind::Contact(f, _)
            | SheetCurveKind::Off(f, _)
            | SheetCurveKind::EndOn(f, _)
            | SheetCurveKind::RunOut(f, _)
            | SheetCurveKind::Cap(f, _) => Some(*f),
            SheetCurveKind::Cross
            | SheetCurveKind::Mitre
            | SheetCurveKind::OnEdge(_)
            | SheetCurveKind::Extension(_)
            | SheetCurveKind::ExtensionAcross(..)
            | SheetCurveKind::Seam(_)
            | SheetCurveKind::Free
            | SheetCurveKind::Rim(_)
            | SheetCurveKind::Section => None,
        }
    }

    /// The face of the body whose surface the blend touches tangentially along the curve: the support of a contact
    /// curve, inside it or beyond it, and the support on which the cross section of a blend that runs out lies, within
    /// the tolerance. Not the support on which the rim of an end face lies, which the end face meets at an angle, nor a
    /// curve on an edge, where the blend meets the face beyond it.
    pub(super) fn touched(&self) -> Option<FaceId> {
        match self {
            SheetCurveKind::Contact(f, _) | SheetCurveKind::Off(f, _) | SheetCurveKind::RunOut(f, _) => Some(*f),
            SheetCurveKind::EndOn(..)
            | SheetCurveKind::Cap(..)
            | SheetCurveKind::Mitre
            | SheetCurveKind::Cross
            | SheetCurveKind::OnEdge(_)
            | SheetCurveKind::Extension(_)
            | SheetCurveKind::ExtensionAcross(..)
            | SheetCurveKind::Seam(_)
            | SheetCurveKind::Free
            | SheetCurveKind::Rim(_)
            | SheetCurveKind::Section => None,
        }
    }

    /// The faces of the body on whose surfaces the curve lies, by the topology alone, each with the curve on that
    /// surface where the kind carries it, in the parameter of the curve: a curve on the surface of a face
    /// ([`SheetCurveKind::surface_of`]) and a continuation across a smooth edge or a seam on each of its two faces with
    /// their curves; a curve on an edge (`OnEdge`) or on the continuation of one beyond its vertex (`Extension`) on the
    /// face of each lane of that edge, without a curve. Nothing for a curve that lies on no face of the body.
    ///
    /// # Preconditions
    /// The edge of a curve on an edge or of a continuation is an edge of `world`: it keeps its ID when it is split.
    ///
    /// # Cost
    /// O(lanes of that edge), no allocation.
    pub(super) fn faces_on<'a>(&'a self, world: &'a World) -> impl Iterator<Item = (FaceId, Option<&'a PCurve>)> + 'a {
        let edge = match self {
            SheetCurveKind::OnEdge(e) | SheetCurveKind::Extension(e) => Some(*e),
            _ => None,
        };
        let pairs: &[(FaceId, PCurve)] = match self {
            SheetCurveKind::ExtensionAcross(_, on) | SheetCurveKind::Seam(on) => on,
            _ => &[],
        };
        let single = match self {
            SheetCurveKind::Contact(f, pcurve)
            | SheetCurveKind::Off(f, pcurve)
            | SheetCurveKind::EndOn(f, pcurve)
            | SheetCurveKind::RunOut(f, pcurve)
            | SheetCurveKind::Cap(f, pcurve) => Some((*f, Some(pcurve))),
            _ => None,
        };
        edge.into_iter()
            .flat_map(move |e| world.edge(e).lanes().map(|l| (l.face().id(), None)))
            .chain(pairs.iter().map(|(f, pcurve)| (*f, Some(pcurve))))
            .chain(single)
    }

    /// Whether the curve lies on the surface of one of `faces`, by the topology alone ([`SheetCurveKind::faces_on`]).
    ///
    /// # Preconditions
    /// As for [`SheetCurveKind::faces_on`].
    ///
    /// # Cost
    /// O(lanes of that edge · faces).
    pub(super) fn lies_on_any(&self, world: &World, faces: &[FaceId]) -> bool {
        self.faces_on(world).any(|(f, _)| faces.contains(&f))
    }
}

/// Where a corner of the sheet lies on the body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum CornerOn {
    /// In the interior of a face, or beyond the body.
    Nothing,
    /// At a vertex of the body.
    Vertex(VertexId),
    /// In the interior of an edge of the body, at its parameter.
    Edge(EdgeId, f64),
}

impl CornerOn {
    /// The carrier of the place `s` of `edge`, a parameter measured on its curve: the vertex at an end that holds the
    /// place ([`EdgeRef::vertex_at`]), else the place inside the edge. C1 splits the edge at a place inside, and one
    /// within the tolerances of an end would leave a piece no longer than those tolerances.
    ///
    /// # Preconditions
    /// `s` is finite.
    ///
    /// # Cost
    /// One evaluation of the curve of the edge.
    pub(super) fn on_edge(edge: EdgeRef<'_>, s: f64) -> CornerOn {
        match edge.vertex_at(s) {
            Some(v) => CornerOn::Vertex(v),
            None => CornerOn::Edge(edge.id(), s),
        }
    }

    /// The carrier of one place found on `self` and on `other`: the more specific one (a vertex before an edge before
    /// nothing), or empty where both name objects of the body that do not meet at a point: two vertices, two edges,
    /// or an edge and a vertex that is none of its ends. Of two carriers on one edge the first, with its parameter.
    ///
    /// # Preconditions
    /// The vertices and edges named are objects of `world`.
    ///
    /// # Cost
    /// O(1).
    pub(super) fn merged(self, other: CornerOn, world: &World) -> Option<CornerOn> {
        let ends = |e: EdgeId, v: VertexId| world.edge(e).vertices().any(|x| x.id() == v);
        match (self, other) {
            (CornerOn::Nothing, on) | (on, CornerOn::Nothing) => Some(on),
            (CornerOn::Vertex(a), CornerOn::Vertex(b)) => (a == b).then_some(self),
            (CornerOn::Edge(x, _), CornerOn::Edge(y, _)) => (x == y).then_some(self),
            (CornerOn::Edge(e, _), CornerOn::Vertex(v)) | (CornerOn::Vertex(v), CornerOn::Edge(e, _)) => {
                ends(e, v).then_some(CornerOn::Vertex(v))
            }
        }
    }
}

/// An end of curves of the sheet.
#[derive(Clone, Copy, Debug)]
pub(super) struct SheetCorner {
    /// The point.
    pub position: Vec3,
    /// The deviation of the curves that end here, at least the linear resolution.
    pub tol: f64,
    /// Where it lies on the body.
    pub on: CornerOn,
}

impl SheetCorner {
    /// The parameter of this corner on `edge`, where C1 splits the edge ([`CornerOn`]): its parameter in the interior
    /// of the edge, the end of the edge at a vertex of it (of a closed edge the end nearer to `near`); `near` where it
    /// lies on neither. One corner has one parameter on an edge: every curve of the sheet that ends at it on that edge
    /// ends there, so that the edge C1 makes between two corners has the range of the curves on it.
    ///
    /// # Cost
    /// O(1).
    pub fn parameter_on(&self, edge: EdgeRef<'_>, near: f64) -> f64 {
        let id = |v: Option<pm_topology::VertexRef<'_>>| v.map(|x| x.id());
        match self.on {
            CornerOn::Edge(e, t) if e == edge.id() => t,
            CornerOn::Vertex(v) => match (id(edge.start()) == Some(v), id(edge.end()) == Some(v)) {
                (true, true) => {
                    let nearer_start = compare_exact(
                        (near - edge.t0()).abs(),
                        (edge.t1() - near).abs(),
                        "distances of a parameter from the ends of a closed edge: the nearer end, the start on a tie",
                    ) != Ordering::Greater;
                    if nearer_start { edge.t0() } else { edge.t1() }
                }
                (true, false) => edge.t0(),
                (false, true) => edge.t1(),
                (false, false) => near,
            },
            CornerOn::Edge(..) | CornerOn::Nothing => near,
        }
    }
}

/// The side of the normal of the surface of `facing` on which the centre lies: in the material for a convex blend,
/// in the air for a concave one.
pub(crate) fn centre_side(facing: Facing, convex: bool) -> NormalSide {
    match (facing, convex) {
        (Facing::Outward, true) | (Facing::Inward, false) => NormalSide::Negative,
        (Facing::Inward, true) | (Facing::Outward, false) => NormalSide::Positive,
    }
}

/// True if t lies inside (t0, t1), beyond the parameter resolution from both ends.
pub(super) fn inside(t0: f64, t1: f64, t: f64) -> bool {
    compare_parameters(t, t0) == Comparison::Greater && compare_parameters(t, t1) == Comparison::Less
}

/// How far the range of a blend reaches beyond the end of its chain at a mitre: halfway between the meeting `first`
/// of its contact curve with that of the other blend of the mitre, where the mitre begins, and the next meeting of the
/// same two curves beyond it among `others` (parameters on its contact curve), but not short of the end `end` of the
/// chain; `sign` is +1 beyond the end at t1, −1 beyond the end at t0. None if no meeting lies beyond `first`: then
/// nothing bounds the range there but the extension of B4.
///
/// Between the two meetings the contact curve runs outside the strip of the other blend, where its sheet lies beyond
/// the mitre; at the next meeting it would enter that strip again, and its sheet would cut that of the other blend
/// once more, in a cut that is no mitre (a blend along a curved edge that turns back on its extension: the arc of a
/// D-shaped boss whose lines meet it at a kink). The mitre, from `first` to the corner where the other contact curves
/// leave their supports at the vertex, lies inside the range.
pub(super) fn mitre_limit(end: f64, sign: f64, first: f64, others: impl IntoIterator<Item = f64>) -> Option<f64> {
    let next = others
        .into_iter()
        // Beyond `first` by more than the parameter resolution, in the direction of `sign` (±1, which keeps the
        // resolution).
        .filter(|&t| compare_parameters(sign * t, sign * first) == Comparison::Greater)
        .min_by(|p, q| {
            compare_exact(
                sign * p,
                sign * q,
                "parameters on one contact curve, the nearest beyond the first of which wins; a tie is one meeting",
            )
        })?;
    let halfway = (first + next) / 2.0;
    Some(match compare_parameters(sign * halfway, sign * end) {
        Comparison::Greater => halfway,
        // Short of the end, or at it within the parameter resolution: the end of the chain.
        Comparison::Less | Comparison::Within => end,
    })
}

/// The margin of the band of a blend in the region of its cut with another sheet, on each side as a fraction of the
/// width of the band in the place v across the blend (see [`band_region`]). One half: the meeting of two contact curves
/// on a common support, where the cut of the two sheets begins in a crossing of both surfaces, lies on the rim of both
/// bands, and with the margin the half branches of that crossing leave the region a quarter of the band away from it,
/// where they cut across, not through the crossing itself, where no point of exit can be found; while the opposite
/// side of the tube of a circular blend, half a turn from the middle of a band of a quarter turn, stays outside.
/// Depends on nothing else.
const BAND_MARGIN: f64 = 0.5;

/// The range in the parameters of the surface of `blended` that holds its band between the contact curves `on_blend`
/// (left and right, on the blend) over [u0, u1], with a margin of [`BAND_MARGIN`] times its width in the place v
/// across the blend on both sides: the region of a cut of the band with another sheet. The parts of a cut outside the
/// band go anyway, and beyond its contact curves two blends of the same radius on a common support touch again where
/// their spines cross (on the opposite side of the tubes of a mitre), points whose search would cost pairs of the
/// subdivision for nothing.
pub(super) fn band_region(blended: &Blended, on_blend: [&PCurve; 2], range: (f64, f64)) -> Box2 {
    region_across(blended, on_blend, range, BAND_MARGIN)
}

/// The range in the parameters of the surface of `blended` that holds its band between the contact curves `on_blend`
/// (left and right, on the blend) over [u0, u1], without a margin: [`band_region`] with none. Every point of the band
/// lies in it, so every cut of the band inside it does too.
pub(super) fn tight_band_region(blended: &Blended, on_blend: [&PCurve; 2], range: (f64, f64)) -> Box2 {
    region_across(blended, on_blend, range, 0.0)
}

/// The range in the parameters of the surface of `blended` that holds its band between the contact curves `on_blend`
/// over [u0, u1], widened across the blend by `share` of its width in the place v on both sides and not along the
/// edge: [`tight_band_region`] with room for a point on a contact curve, whose place across the blend is known within
/// a tolerance. Along the edge the band ends where its piece does, at a cross section, which is a parameter line.
///
/// # Preconditions
/// `share` ≥ 0.
pub(super) fn widened_band_region(blended: &Blended, on_blend: [&PCurve; 2], range: (f64, f64), share: f64) -> Box2 {
    region_across(blended, on_blend, range, share)
}

/// The range of [`band_region`] with the margin `margin` times the width of the band in the place v on both sides, no
/// farther than the range of the cross section ([`Blended::section_range`]).
///
/// # Preconditions
/// `margin` ≥ 0.
///
/// # Cost
/// Two boxes of curves in the parameter plane and the places of their corners on the blend.
fn region_across(blended: &Blended, on_blend: [&PCurve; 2], (u0, u1): (f64, f64), margin: f64) -> Box2 {
    let rims = on_blend[0]
        .bounding_box(u0, u1)
        .union(&on_blend[1].bounding_box(u0, u1));
    let (v0, v1) = blended.places_across(rims, (u0 + u1) / 2.0);
    let margin = margin * (v1 - v0);
    // No farther than the range that holds the band whatever the question (a whole turn of a circle, the reach of the
    // arc of a conic beyond which only its continuation lies, without data to bound it).
    let (lo, hi) = blended.section_range();
    let (v0, v1) = (
        larger_exact(
            v0 - margin,
            lo,
            "a place and the end of the range of the section, the larger bounds it",
        ),
        smaller_exact(
            v1 + margin,
            hi,
            "a place and the end of the range of the section, the smaller bounds it",
        ),
    );
    blended.surface_region((u0, u1), (v0, v1))
}

/// The uses in the opposite direction of travel: reversed in order and direction.
pub(super) fn reversed(uses: &[SheetUse]) -> Vec<SheetUse> {
    uses.iter()
        .rev()
        .map(|u| SheetUse {
            direction: u.direction.reversed(),
            ..u.clone()
        })
        .collect()
}

/// The curves of the uses of a loop on `surface` moved by whole periods so that they form a chain, the first left as
/// it is, running along every pole with the face facing `facing` on its side
/// ([`GeometricAlgorithmsSurface::align_loop`]; a junction lies on a pole within the largest tolerance of the curves).
/// A use whose curve moves keeps no proof ([`SheetUse::proven`]).
pub(super) fn align_uses(surface: &Surface, uses: &[SheetUse], curves: &[SheetCurve], facing: Facing) -> Vec<SheetUse> {
    let pieces: Vec<LoopPiece> = uses
        .iter()
        .map(|u| LoopPiece {
            pcurve: u.pcurve.clone(),
            t0: curves[u.curve].t0,
            t1: curves[u.curve].t1,
            reversed: u.direction == Direction::Against,
        })
        .collect();
    let first = &pieces[0];
    let anchor = first.pcurve.eval(if first.reversed { first.t1 } else { first.t0 });
    let tol = largest_tolerance(uses.iter().map(|u| curves[u.curve].tol));
    surface
        .align_loop(&pieces, Some(anchor), facing == Facing::Outward, tol)
        .into_iter()
        .zip(uses)
        .map(|(pcurve, u)| SheetUse {
            // A curve moved by periods is another curve in the parameter plane: what was proven of it is not.
            proven: if pcurve == u.pcurve { u.proven } else { None },
            pcurve,
            ..u.clone()
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use pm_geometry::{Circle, Curve, CurveEval, Frame, Line2, PCurve, PCurveEval};
    use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3, same_parameter};
    use pm_topology::{FaceId, World};

    use super::{CornerOn, SheetCorner, SheetCurveKind, mitre_limit};
    use crate::boolean_tests::block;

    #[test]
    fn a_rim_keeps_both_corner_parameters_in_either_traversal_direction() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
        let e = world.body(body).edges().next().expect("an Edge");
        let (a, b) = ((e.t0(), 0), (e.t1(), 1));
        for ends in [[a, b], [b, a]] {
            let rim = super::SheetCurve::between(
                e.curve().clone(),
                ends,
                LINEAR_RESOLUTION,
                SheetCurveKind::OnEdge(e.id()),
            );
            assert_eq!((rim.start, rim.end), (Some(0), Some(1)));
            assert_eq!((rim.t0, rim.t1), (a.0, b.0));
        }
    }

    #[test]
    fn a_corner_has_one_parameter_on_an_edge() {
        // On a line of a block: a corner inside the edge at its parameter there, at a vertex at that end; on another
        // edge or on nothing the place it is asked near. On a closed circle, whose one vertex is both its ends, the
        // end nearer to that place.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let mut edges = world.body(body).edges();
        let (line, other) = (edges.next().expect("an edge"), edges.next().expect("another edge"));
        let corner = |on: CornerOn| SheetCorner {
            position: Vec3::ZERO,
            tol: LINEAR_RESOLUTION,
            on,
        };
        let (t0, t1) = (line.t0(), line.t1());
        let near = t0 + (t1 - t0) / 4.0;
        let inside = t0 + (t1 - t0) / 3.0;
        assert_eq!(
            corner(CornerOn::Edge(line.id(), inside)).parameter_on(line, near),
            inside
        );
        assert_eq!(
            corner(CornerOn::Edge(other.id(), inside)).parameter_on(line, near),
            near
        );
        assert_eq!(corner(CornerOn::Nothing).parameter_on(line, near), near);
        let [start, end] = [line.start(), line.end()].map(|v| v.expect("an open edge").id());
        assert_eq!(corner(CornerOn::Vertex(start)).parameter_on(line, near), t0);
        assert_eq!(corner(CornerOn::Vertex(end)).parameter_on(line, near), t1);
        let elsewhere = other
            .vertices()
            .map(|v| v.id())
            .find(|&v| v != start && v != end)
            .expect("a vertex off the line");
        assert_eq!(corner(CornerOn::Vertex(elsewhere)).parameter_on(line, near), near);
        let frame = Frame::new(Vec3::new(20.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let mut apart = World::new();
        let v = apart.add_vertex(circle.eval(0.0), None, None);
        let closed = apart.add_edge(circle, 0.0, TAU, Some(v), Some(v), None, None);
        let closed = apart.edge(closed);
        assert_eq!(corner(CornerOn::Vertex(v)).parameter_on(closed, 1.0), 0.0);
        assert_eq!(corner(CornerOn::Vertex(v)).parameter_on(closed, TAU - 1.0), TAU);
    }

    #[test]
    fn a_place_measured_on_an_edge_within_the_tolerances_of_an_end_is_carried_by_its_vertex() {
        // On a line of a block (parametrized by length): two measurements of the end that differ by far less than the
        // tolerance, one beyond the resolution of the parameter, are both the vertex; a place beyond the tolerances
        // of edge and vertex together lies inside the edge.
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let line = world.body(body).edges().next().expect("an edge");
        let end = line.end().expect("an open edge").id();
        let t1 = line.t1();
        let measured = 1.2e-9;
        assert!(!same_parameter(t1 - measured, t1));
        assert_eq!(CornerOn::on_edge(line, t1), CornerOn::Vertex(end));
        assert_eq!(CornerOn::on_edge(line, t1 - measured), CornerOn::Vertex(end));
        let beyond = t1 - 3.0 * LINEAR_RESOLUTION;
        assert_eq!(CornerOn::on_edge(line, beyond), CornerOn::Edge(line.id(), beyond));
    }

    #[test]
    fn one_place_found_on_two_carriers_keeps_the_more_specific_one_where_they_meet() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let mut edges = world.body(body).edges();
        let (line, other) = (edges.next().expect("an edge"), edges.next().expect("another edge"));
        let (e, f) = (line.id(), other.id());
        let [start, end] = [line.start(), line.end()].map(|v| v.expect("an open edge").id());
        let elsewhere = other
            .vertices()
            .map(|v| v.id())
            .find(|&v| v != start && v != end)
            .expect("a vertex off the line");
        let on_line = CornerOn::Edge(e, 1.0);
        // Nothing yields to any carrier, from either side.
        assert_eq!(CornerOn::Nothing.merged(on_line, &world), Some(on_line));
        assert_eq!(on_line.merged(CornerOn::Nothing, &world), Some(on_line));
        assert_eq!(
            CornerOn::Nothing.merged(CornerOn::Nothing, &world),
            Some(CornerOn::Nothing)
        );
        // An edge yields to a vertex at its end, from either side; not to a vertex elsewhere.
        assert_eq!(
            on_line.merged(CornerOn::Vertex(start), &world),
            Some(CornerOn::Vertex(start))
        );
        assert_eq!(
            CornerOn::Vertex(end).merged(on_line, &world),
            Some(CornerOn::Vertex(end))
        );
        assert_eq!(on_line.merged(CornerOn::Vertex(elsewhere), &world), None);
        // One edge keeps the first parameter; two edges or two vertices are two places.
        assert_eq!(on_line.merged(CornerOn::Edge(e, 2.0), &world), Some(on_line));
        assert_eq!(on_line.merged(CornerOn::Edge(f, 1.0), &world), None);
        assert_eq!(CornerOn::Vertex(start).merged(CornerOn::Vertex(end), &world), None);
        assert_eq!(
            CornerOn::Vertex(start).merged(CornerOn::Vertex(start), &world),
            Some(CornerOn::Vertex(start))
        );
    }

    #[test]
    fn a_curve_on_an_edge_or_its_continuation_lies_on_the_faces_of_that_edge() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = world.body(body).edges().next().expect("a block has edges");
        let e = edge.id();
        let on: Vec<FaceId> = edge.faces().map(|f| f.id()).collect();
        let off: Vec<FaceId> = world
            .body(body)
            .faces()
            .map(|f| f.id())
            .filter(|f| !on.contains(f))
            .collect();
        assert_eq!((on.len(), off.len()), (2, 4));
        for kind in [SheetCurveKind::OnEdge(e), SheetCurveKind::Extension(e)] {
            assert!(kind.lies_on_any(&world, &on[..1]), "{kind:?} on one face of its edge");
            assert!(
                kind.lies_on_any(&world, &on[1..]),
                "{kind:?} on the other face of its edge"
            );
            assert!(!kind.lies_on_any(&world, &off), "{kind:?} on no face beside its edge");
            // On the faces of the lanes of the edge, without a curve of its own there.
            let faces: Vec<(FaceId, bool)> = kind.faces_on(&world).map(|(f, c)| (f, c.is_some())).collect();
            assert_eq!(faces, vec![(on[0], false), (on[1], false)], "{kind:?}");
        }
        // A curve on the surface of a face, the general case, by that face alone, with its curve there.
        let pcurve = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        for kind in [
            SheetCurveKind::Contact(on[0], pcurve.clone()),
            SheetCurveKind::Off(on[0], pcurve.clone()),
            SheetCurveKind::EndOn(on[0], pcurve.clone()),
            SheetCurveKind::RunOut(on[0], pcurve.clone()),
            SheetCurveKind::Cap(on[0], pcurve.clone()),
        ] {
            assert!(kind.lies_on_any(&world, &on[..1]), "{kind:?} on its face");
            assert!(
                !kind.lies_on_any(&world, &on[1..]),
                "{kind:?} on the other face of the edge"
            );
            let faces: Vec<(FaceId, Option<Vec2>)> = kind
                .faces_on(&world)
                .map(|(f, curve)| (f, curve.map(|c| c.eval(0.5))))
                .collect();
            assert_eq!(faces, vec![(on[0], Some(Vec2::new(0.5, 0.0)))], "{kind:?}");
        }
        for kind in [
            SheetCurveKind::Cross,
            SheetCurveKind::Free,
            SheetCurveKind::Rim(pm_topology::Direction::Along),
            SheetCurveKind::Section,
            SheetCurveKind::Mitre,
        ] {
            assert!(!kind.lies_on_any(&world, &on), "{kind:?} on no face of the body");
            assert_eq!(kind.faces_on(&world).count(), 0, "{kind:?}");
        }
    }

    #[test]
    fn a_continuation_across_a_smooth_edge_lies_on_its_two_faces_and_touches_none() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = world.body(body).edges().next().expect("a block has edges");
        let e = edge.id();
        // Two faces of the block that do not hold the edge, as the face beyond a smooth edge and the face that grows.
        let off: Vec<FaceId> = world
            .body(body)
            .faces()
            .map(|f| f.id())
            .filter(|&f| edge.lane_in(f).is_none())
            .collect();
        let on: Vec<FaceId> = edge.faces().map(|f| f.id()).collect();
        let pcurve = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        let kind = SheetCurveKind::ExtensionAcross(Some(e), [(off[0], pcurve.clone()), (off[1], pcurve)]);
        assert!(
            kind.lies_on_any(&world, &off[..1]),
            "on the face beyond the smooth edge"
        );
        assert!(kind.lies_on_any(&world, &off[1..2]), "on the face that grows");
        assert!(!kind.lies_on_any(&world, &off[2..]), "on no other face");
        assert!(
            !kind.lies_on_any(&world, &on),
            "not on the faces of the edge it continues"
        );
        let faces: Vec<FaceId> = kind
            .faces_on(&world)
            .map(|(f, curve)| {
                assert!(curve.is_some(), "with its curve on {f:?}");
                f
            })
            .collect();
        assert_eq!(faces, off[..2], "on its two faces, in their order");
        assert_eq!((kind.surface_of(), kind.touched()), (None, None));
    }

    #[test]
    fn a_blend_touches_the_face_of_a_contact_curve_and_of_its_cross_section_where_it_runs_out_only() {
        let mut world = World::new();
        let body = block(&mut world, 1, Vec3::ZERO, Vec3::new(10.0, 10.0, 10.0));
        let edge = world.body(body).edges().next().expect("a block has edges");
        let (e, f) = (
            edge.id(),
            edge.lanes().next().expect("an edge of a block has lanes").face().id(),
        );
        let pcurve = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        assert!(SheetCurveKind::Contact(f, pcurve.clone()).on_support());
        assert!(SheetCurveKind::OnEdge(e).on_support());
        assert!(!SheetCurveKind::Off(f, pcurve.clone()).on_support());
        assert_eq!(SheetCurveKind::Contact(f, pcurve.clone()).touched(), Some(f));
        assert_eq!(SheetCurveKind::Off(f, pcurve.clone()).touched(), Some(f));
        // The cross section where a contact curve alone meets the edge lies on the other support within the tolerance.
        let run_out = SheetCurveKind::RunOut(f, pcurve.clone());
        assert_eq!((run_out.surface_of(), run_out.touched()), (Some(f), Some(f)));
        // The rim of an end face lies on the support, but the blend ends there at an angle.
        let end = SheetCurveKind::EndOn(f, pcurve);
        assert_eq!((end.surface_of(), end.touched()), (Some(f), None));
        for kind in [
            SheetCurveKind::Cross,
            SheetCurveKind::OnEdge(e),
            SheetCurveKind::Extension(e),
            SheetCurveKind::Free,
            SheetCurveKind::Rim(pm_topology::Direction::Along),
            SheetCurveKind::Section,
        ] {
            assert_eq!(kind.touched(), None, "{kind:?}");
        }
    }

    #[test]
    fn a_mitre_reaches_halfway_to_the_next_meeting_beyond_the_first() {
        // The chain ends at t = 10, the mitre begins at 11; the meetings at 7 and 11 lie behind or at the first.
        assert_eq!(mitre_limit(10.0, 1.0, 11.0, [7.0, 11.0, 15.0, 19.0]), Some(13.0));
        // The same beyond the end at t0, the order of the meetings reversed.
        assert_eq!(
            mitre_limit(-10.0, -1.0, -11.0, [-19.0, -15.0, -11.0, -7.0]),
            Some(-13.0)
        );
    }

    #[test]
    fn a_mitre_reaches_at_least_to_the_end_of_the_chain() {
        // The first meeting lies before the end of the chain, the next one just beyond it: halfway is short of it.
        assert_eq!(mitre_limit(10.0, 1.0, 8.0, [8.0, 11.0]), Some(10.0));
        assert_eq!(mitre_limit(-10.0, -1.0, -8.0, [-11.0, -8.0]), Some(-10.0));
    }

    #[test]
    fn a_mitre_without_a_second_meeting_is_not_bounded() {
        assert_eq!(mitre_limit(10.0, 1.0, 11.0, [11.0, 3.0]), None);
        assert_eq!(mitre_limit(10.0, 1.0, 11.0, []), None);
    }
}
