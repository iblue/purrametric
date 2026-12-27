//! Two convex rims with one constant ball. At an inward Edge between lobes the ball rounds each
//! lobe up to the other, including where both bands have to end on their common intersection.

use std::sync::Arc;

use pm_analysis::AnalysisFaceRef;
use pm_face_algorithms::prelude::*;
use pm_geometry::BlendSection;
use pm_naming::Name;
use pm_numerics::{Comparison, classify};
use pm_topology::{BodyId, BodyKind, EdgeId, EdgeRef, FaceId, World};

use super::{BlendCell, BlendChainSpec, BlendOptions, BlendResult, Chain, SectionCourses};
use crate::patch::patched_beside;
use crate::{BoolOp, OperationsWorld};

/// Two open Edges in ID order with equal, constant circular sections. Established by [`Rims::find`].
pub(super) struct Rims {
    pub(super) edges: [EdgeId; 2],
    pub(super) section: Arc<BlendSection>,
    /// The radius of the section.
    radius: f64,
}

impl Rims {
    /// Finds two convex single-Edge chains where replacing the guide preserves the section and
    /// does not lose a policy attached to an individual Edge.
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
        Some(Self {
            edges,
            section: section.clone(),
            radius: a.radius,
        })
    }

    /// The two outside Faces bounded by the selected rims and the same inward Edge. The common
    /// support must close both of them, with no further boundary to carry over to either lobe.
    fn sides(&self, input: &World) -> Option<[FaceId; 2]> {
        let [a, b] = self.edges.map(|e| input.edge(e));
        let pair = support_pair(a)?;
        let other = support_pair(b)?;
        let common = pair.into_iter().find(|f| other.contains(f))?;
        let sides = [pair, other].map(|faces| if faces[0] == common { faces[1] } else { faces[0] });
        if sides[0] == sides[1]
            || [common, sides[0], sides[1]].into_iter().any(|id| {
                let face = input.face(id);
                face.loops().count() != 1 || face.lanes().count() != 2 || face.blend().is_some()
            })
        {
            return None;
        }
        let seam = input.face(sides[0]).edges().find(|e| e.id() != a.id())?;
        let mut sorted = sides;
        sorted.sort();
        if support_pair(seam)? != sorted
            || seam.is_closed()
            || !seam.convexity((seam.t0() + seam.t1()) / 2.0, self.radius).is_concave()
        {
            return None;
        }
        Some(sides)
    }

    /// Closes each lobe by continuing its own rim through the other. The extra part of the rim
    /// lies on the shared Face. The two closed solids must recover the original boundary.
    ///
    /// # Cost
    /// Two patches, one copy of the World and a solid union.
    fn lobes(&self, world: &mut World, body: BodyId) -> Option<[BodyId; 2]> {
        let [left, right] = self.sides(world)?;
        let a = patched_beside(world, &[right]).ok()?.body;
        let b = patched_beside(world, &[left]).ok()?.body;
        for lobe in [a, b] {
            let solid = world.body(lobe);
            if solid.faces().count() != 2 || solid.faces().any(|f| f.loops().count() != 1) {
                return None;
            }
        }
        let mut restored = world.clone();
        unite(&mut restored, a, b)?;
        let source = world.body(body);
        let result = restored.body(a);
        if result.faces().count() != source.faces().count()
            || !source.faces().all(|face| {
                result.faces().any(|other| {
                    face.name() == other.name()
                        && face.surface() == other.surface()
                        && face.facing() == other.facing()
                        && face.lanes().count() == other.lanes().count()
                        && face.edges().all(|e| {
                            other.edges().any(|f| {
                                match classify(f.project(e.middle()).1, e.tolerance() + f.tolerance()) {
                                    Comparison::Less | Comparison::Within => true,
                                    Comparison::Greater => false,
                                }
                            })
                        })
                })
            })
        {
            return None;
        }
        Some([a, b])
    }

    /// Unites the rounded lobes only where the two bands form a ridge and the result is one
    /// regular solid. The original Body retains its identity and the two rims their own names.
    ///
    /// # Cost
    /// The construction of [`Self::lobes`], two closed rounds, a solid union and its crossing check.
    pub(super) fn rounded_lobes(
        &self,
        input: &World,
        body: BodyId,
        options: &BlendOptions,
        name: &mut dyn FnMut(&World, BlendCell) -> Option<Name>,
    ) -> Option<(World, BlendResult)> {
        if input.body(body).shells().count() != 1 {
            return None;
        }
        let mut trial = input.clone();
        let [a, b] = self.lobes(&mut trial, body)?;
        let [first, second] = self.edges.map(|edge| name(input, BlendCell::Blend(edge)));
        let bands = [first?, second?];
        for (lobe, band) in [a, b].into_iter().zip(&bands) {
            let edges = trial.body(lobe).edges().map(|e| e.id()).collect();
            let spec = BlendChainSpec {
                edges,
                section: self.section.clone(),
                skip_unblendable: false,
                courses: SectionCourses::default(),
            };
            trial
                .blend(lobe, &[spec], options.clone(), |_, _| Some(band.clone()))
                .ok()?;
        }
        unite(&mut trial, a, b)?;
        let result = trial.body(a);
        let faces: Vec<_> = result
            .faces()
            .filter(|f| f.blend().is_some() && bands.contains(f.name()))
            .map(|f| f.id())
            .collect();
        if !result.edges().any(|e| {
            e.faces().all(|f| faces.contains(&f.id()))
                && bands.iter().all(|n| e.faces().any(|f| f.name() == n))
                && e.convexity((e.t0() + e.t1()) / 2.0, self.radius).is_concave()
        }) || result.faces().any(|f| !f.loop_crossings().is_empty())
            || result.crosses_itself()
        {
            return None;
        }
        let old = trial.body(body).shells().next()?.id();
        let new = result.shells().next()?.id();
        if result.shells().count() != 1 {
            return None;
        }
        trial.move_shell(old, a);
        trial.move_shell(new, body);
        trial.remove_body(a);
        Some((trial, BlendResult { faces }))
    }
}

/// Unites two overlapping lobes, keeping the first Body and removing temporary splits in the common Face.
/// Returns nothing if the union fails, gives several Bodies or has no shared volume.
fn unite(world: &mut World, left: BodyId, right: BodyId) -> Option<()> {
    let combined = world.boolean(left, &[right], BoolOp::Unite).ok()?;
    if combined.bodies != [left] || combined.overlaps != [true] {
        return None;
    }
    world.merge_faces_along(&combined.edges);
    Some(())
}

/// The distinct support Faces of an Edge of a solid in ID order.
pub(super) fn support_pair(edge: EdgeRef<'_>) -> Option<[FaceId; 2]> {
    let mut faces = edge.faces();
    let mut ids = [faces.next()?.id(), faces.next()?.id()];
    ids.sort();
    (ids[0] != ids[1]).then_some(ids)
}
