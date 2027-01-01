//! Faces of a Body in model space. Each local chart carries its own trimmed parameter domain.

use std::collections::BTreeSet;

use pm_geometry::Surface;
use pm_naming::{Name, Token};

use crate::{BodyRef, EdgeRef, FaceId, FaceRef, LaneRef, World};

/// A connected trimmed region of one Surface.
///
/// The chart domains meet across internal subdivision joints. Every other Lane belongs to
/// the boundary, including the two sides of a crease with a smooth path around its end.
/// The first chart has the least persistent name. Established by [`FaceRef::model_face`].
#[derive(Clone, Debug)]
pub struct ModelFace<'w> {
    first: FaceRef<'w>,
    rest: Vec<FaceId>,
}

impl<'w> ModelFace<'w> {
    /// The local chart domains of the Face in persistent name order.
    ///
    /// # Cost
    /// O(1) per domain without allocation.
    pub fn charts(&self) -> impl Iterator<Item = FaceRef<'w>> + '_ {
        std::iter::once(self.first).chain(self.rest.iter().map(|&id| self.first.world().face(id)))
    }

    /// All boundary Lanes, with each PCurve in the chart of its Lane.
    ///
    /// # Cost
    /// One joint lookup per chart Lane, without allocation.
    pub fn boundary(&self) -> impl Iterator<Item = LaneRef<'w>> + '_ {
        self.charts()
            .flat_map(FaceRef::lanes)
            .filter(|lane| !lane.edge().is_chart_joint())
    }

    /// The closed boundary walks in material order. At an internal joint, the next
    /// Lane continues on the chart across the joint. A closed smooth Surface has no walks.
    ///
    /// # Cost
    /// O(L log (B + J)) for L chart Lanes, J joints and B boundary Lanes, O(B) storage.
    pub fn loops(&self) -> Vec<Vec<LaneRef<'w>>> {
        let mut used = BTreeSet::new();
        let mut loops = Vec::new();
        for start in self.boundary() {
            if used.contains(&start.id()) {
                continue;
            }
            let mut chain = Vec::new();
            let mut lane = start;
            loop {
                assert!(used.insert(lane.id()), "each boundary Lane has one predecessor");
                chain.push(lane);
                lane = lane.next();
                while lane.edge().is_chart_joint() {
                    lane = lane.partner().expect("a chart joint has two Lanes").next();
                }
                if lane.id() == start.id() {
                    break;
                }
            }
            loops.push(chain);
        }
        loops
    }

    /// Persistent name in model space. A subdivision Face has its own role, so references
    /// to individual chart domains retain their meaning.
    ///
    /// # Cost
    /// One name node for a subdivision Face, otherwise one shared handle.
    pub fn name(&self) -> Name {
        let seed = self.first.name().clone();
        if matches!(self.first.surface(), Surface::Subd(_)) {
            Name::created(seed, Token::SubdFace, Vec::new())
        } else {
            seed
        }
    }
}

impl EdgeRef<'_> {
    /// Whether this Edge connects two charts inside a single subdivision Face.
    ///
    /// # Cost
    /// O(log J) for J smooth subdivision joints, no allocation.
    pub fn is_chart_joint(self) -> bool {
        if !self.is_smooth() {
            return false;
        }
        let mut faces = self.faces();
        let (Some(a), Some(b)) = (faces.next(), faces.next()) else {
            return false;
        };
        matches!((a.surface(), b.surface()), (Surface::Subd(x), Surface::Subd(y))
            if a.shell().id() == b.shell().id() && x.continues(y))
    }
}

impl<'w> FaceRef<'w> {
    /// The model Face containing this trimmed domain. Connectivity is evaluated on
    /// the current Shell, so a cut through a Surface can separate its regions.
    ///
    /// # Cost
    /// O(1) for a single parametric Surface. O(L log (C + J)) time and O(C) storage for
    /// C subdivision charts with L Lanes and J joints.
    pub fn model_face(self) -> ModelFace<'w> {
        let mut result = ModelFace {
            first: self,
            rest: Vec::new(),
        };
        if !matches!(self.surface(), Surface::Subd(_)) {
            return result;
        }
        let world = self.world();
        let mut visited = BTreeSet::from([self.id()]);
        let mut pending = vec![self.id()];
        while let Some(id) = pending.pop() {
            for edge in world.face(id).edges().filter(|edge| edge.is_chart_joint()) {
                for neighbour in edge.faces() {
                    if visited.insert(neighbour.id()) {
                        pending.push(neighbour.id());
                        if neighbour.name() < result.first.name() {
                            result.rest.push(result.first.id());
                            result.first = neighbour;
                        } else {
                            result.rest.push(neighbour.id());
                        }
                    }
                }
            }
        }
        result
            .rest
            .sort_unstable_by(|&a, &b| world.face(a).name().cmp(world.face(b).name()));
        result
    }
}

impl<'w> BodyRef<'w> {
    /// Each model Face once, with its current trimmed domains.
    ///
    /// # Cost
    /// One scan of the Faces and one traversal per subdivision region. O(C log C)
    /// additional time and O(C) storage for C subdivision charts.
    pub fn model_faces(self) -> impl Iterator<Item = ModelFace<'w>> + 'w {
        self.world().model_faces_of(self.faces().map(|face| face.id()))
    }
}

impl World {
    /// Distinct model Faces containing the given chart domains, in first occurrence order.
    ///
    /// # Preconditions
    /// Each ID is live in this World.
    ///
    /// # Cost
    /// One traversal per model Face and O(C log C) time to track C chart domains.
    pub fn model_faces_of<'w>(
        &'w self,
        charts: impl IntoIterator<Item = FaceId> + 'w,
    ) -> impl Iterator<Item = ModelFace<'w>> + 'w {
        let mut visited = BTreeSet::new();
        charts.into_iter().filter_map(move |id| {
            if !visited.insert(id) {
                return None;
            }
            let region = self.face(id).model_face();
            if !region.rest.is_empty() {
                visited.extend(region.charts().map(|chart| chart.id()));
            }
            Some(region)
        })
    }
}
