//! A round along a convex rim interrupted by a cut. The round of the restored rim, restricted to the original
//! material, carries the cut through its interior when the supports must continue or separate ends cannot be sewn.

use std::sync::Arc;

use pm_analysis::AnalysisFaceRef;
use pm_face_algorithms::Containment3;
use pm_face_algorithms::prelude::*;
use pm_geometry::{BlendSection, CurveEval};
use pm_naming::Name;
use pm_topology::{BodyId, BodyKind, EdgeId, EdgeRef, FaceId, VertexId, World};

use super::{BlendCell, BlendChainSpec, BlendOptions, BlendResult, Chain, SectionCourses};
use crate::patch::{Patched, patched_beside};
use crate::{BoolOp, OperationsWorld};

/// Two open Edges of the same two Faces that end at opposite tips of a single cut. Both have the same constant
/// circular section. Established by [`Interrupted::find`].
pub(super) struct Interrupted {
    edges: [EdgeId; 2],
    supports: [FaceId; 2],
    cut: FaceId,
    tips: [VertexId; 2],
    far: [VertexId; 2],
    section: Arc<BlendSection>,
}

impl Interrupted {
    /// Finds the cut when its two Lanes run between the tips and each has one of the supports as its partner.
    /// No choice is made between competing cuts.
    ///
    /// # Cost
    /// Linear in the number of Faces at the ends of the first Edge.
    pub(super) fn find(input: &World, body: BodyId, chains: &[Chain], options: &BlendOptions) -> Option<Self> {
        let [a, b] = chains else { return None };
        let (&[ea], &[eb]) = (a.edges.as_slice(), b.edges.as_slice()) else {
            return None;
        };
        if !a.convex
            || !b.convex
            || a.closed
            || b.closed
            || input.body(body).kind() != BodyKind::Solid
            || !options.cliff_edges.is_empty()
            || !options.no_roll_edges.is_empty()
        {
            return None;
        }
        let section = a.constant_section()?;
        if !section.is_ball_arc()
            || section != b.constant_section()?
            || &a.recorded[&ea] != section
            || &b.recorded[&eb] != section
        {
            return None;
        }
        let mut edges = [ea, eb];
        edges.sort();
        let [first, second] = edges.map(|id| input.edge(id));
        let supports = support_pair(first)?;
        if supports != support_pair(second)? || first.vertices().any(|v| second.vertices().any(|w| v.id() == w.id())) {
            return None;
        }
        let mut found = None;
        for tip in first.vertices() {
            for cut in tip.faces().filter(|f| !supports.contains(&f.id())) {
                if cut.loops().count() != 1 || cut.lanes().count() != 2 {
                    continue;
                }
                let mut lanes = cut.lanes();
                let left = lanes.next()?;
                let right = lanes.next()?;
                let mut sides = [left.partner()?.face().id(), right.partner()?.face().id()];
                sides.sort();
                if sides != supports || left.edge().is_closed() || right.edge().is_closed() {
                    continue;
                }
                let other = left.edge().vertices().find(|v| v.id() != tip.id())?.id();
                if !second.vertices().any(|v| v.id() == other) {
                    continue;
                }
                if found.is_some() {
                    return None;
                }
                found = Some(Self {
                    edges,
                    supports,
                    cut: cut.id(),
                    tips: [tip.id(), other],
                    far: [
                        first.vertices().find(|v| v.id() != tip.id())?.id(),
                        second.vertices().find(|v| v.id() != other)?.id(),
                    ],
                    section: section.clone(),
                });
            }
        }
        found
    }

    /// The original support on which a closing section crosses the cut after rounding the two Edges separately.
    /// A clear boundary gives no Face.
    pub(super) fn crossed(&self, input: &World, result: &World, body: BodyId) -> Option<FaceId> {
        self.supports.into_iter().find(|&id| {
            result
                .body(body)
                .faces()
                .any(|f| f.name() == input.face(id).name() && !f.loop_crossings().is_empty())
        })
    }

    /// The unique new guide between the two unchanged ends, through both tips. Its missing interval must lie
    /// outside the solid, so removing the cut adds material.
    fn guide(&self, input: &World, trial: &World, patched: &Patched, body: BodyId) -> Option<EdgeId> {
        let mut found = None;
        for edge in trial.body(patched.body).edges() {
            if edge.is_closed() {
                continue;
            }
            let Some(pair) = support_pair(edge) else { continue };
            let mut sides = [*patched.faces.get(&pair[0])?, *patched.faces.get(&pair[1])?];
            sides.sort();
            if sides != self.supports
                || !self
                    .far
                    .iter()
                    .all(|v| edge.vertices().any(|w| patched.vertices.get(&w.id()) == Some(v)))
            {
                continue;
            }
            let project = |id| {
                let v = input.vertex(id);
                let (t, _) = edge.project(v.point());
                edge.curve()
                    .eval(t)
                    .coincides(v.point(), v.tolerance() + edge.tolerance())
                    .then_some(t)
            };
            let [a, b] = self.tips.map(project);
            let middle = edge.curve().eval((a? + b?) / 2.0);
            if input.body(body).classify(middle, None) != Containment3::Outside || found.is_some() {
                return None;
            }
            found = Some(edge.id());
        }
        found
    }

    /// Builds a single band on the patched Body and retains only its material inside the original Body. The name
    /// follows the first selected Edge in ID order. Any ambiguity or failed construction leaves the caller's World
    /// untouched.
    ///
    /// # Cost
    /// One copy of the World, one local patch, one single-chain round and one solid intersection.
    pub(super) fn rounded(
        &self,
        input: &World,
        body: BodyId,
        options: &BlendOptions,
        name: &mut dyn FnMut(&World, BlendCell) -> Option<Name>,
    ) -> Option<(World, BlendResult)> {
        let mut trial = input.clone();
        let patched = patched_beside(&mut trial, &[self.cut]).ok()?;
        let guide = self.guide(input, &trial, &patched, body)?;
        let spec = BlendChainSpec {
            edges: vec![guide],
            section: self.section.clone(),
            skip_unblendable: false,
            courses: SectionCourses::default(),
        };
        let band = name(input, BlendCell::Blend(self.edges[0]))?;
        let rounded = trial
            .blend(patched.body, &[spec], options.clone(), |_, _| Some(band.clone()))
            .ok()?;
        let [face] = rounded.faces[..] else { return None };
        trial.face(face).blend()?;
        let clipped = trial.boolean(body, &[patched.body], BoolOp::Intersect).ok()?;
        if clipped.bodies != [body] {
            return None;
        }
        let result = trial.body(body);
        let faces: Vec<_> = result
            .faces()
            .filter(|f| f.name() == &band && f.blend().is_some())
            .map(|f| f.id())
            .collect();
        if faces.len() != 1 || result.faces().any(|f| !f.loop_crossings().is_empty()) || result.crosses_itself() {
            return None;
        }
        Some((trial, BlendResult { faces }))
    }
}

/// The distinct support Faces of an Edge of a solid in ID order.
fn support_pair(edge: EdgeRef<'_>) -> Option<[FaceId; 2]> {
    let mut faces = edge.faces();
    let mut ids = [faces.next()?.id(), faces.next()?.id()];
    ids.sort();
    (ids[0] != ids[1]).then_some(ids)
}
