//! Closing a straight partition by continuing its surrounding planes across its thickness.

use std::collections::{BTreeMap, BTreeSet};

use pm_face_algorithms::prelude::*;
use pm_geometry::{Curve, Surface, SurfaceEval};
use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Transform, Vec3, classify};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, FaceId, FaceRef, World};

use crate::{BoolOp, OperationsWorld, SweepCell, solid_offset};

/// Two congruent polygonal Faces of a rib and the flat Face between their free Edges. At every
/// other Edge, one plane continues from one side to the other. Established by `Partition::of`.
pub(crate) struct Partition {
    end: FaceId,
    opposite: FaceId,
    side: FaceId,
    across: Vec3,
    /// Names for the strips across the gap, in Lane order on the side.
    strips: Vec<Name>,
    /// One name per surviving Face after the strips and their neighbours merge, sorted with multiplicities.
    survivors: Vec<Name>,
}

impl Partition {
    /// Two broad sides and one exposed end.
    pub(crate) const FACE_COUNT: usize = 3;

    /// Recognizes one straight partition in a solid. The only selected Face touching both others is its
    /// free end. Its two sides are interchangeable. Read from the lower Face ID towards the other.
    ///
    /// # Preconditions
    /// The selection belongs to one Body.
    ///
    /// # Errors
    /// None for any other region, a broken correspondence or an unresolved thickness.
    ///
    /// # Cost
    /// O(n log n) time and O(n) storage for n Faces and Lanes, plus comparisons of the paired planes.
    pub(crate) fn of(world: &World, deleted: &BTreeSet<FaceId>) -> Option<Self> {
        // Two rails and the Edge of each side.
        const END_EDGES: usize = 4;
        if deleted.len() != Self::FACE_COUNT {
            return None;
        }
        let mut sides = Vec::new();
        let mut end = None;
        for &id in deleted {
            let face = world.face(id);
            if face.body().kind() != BodyKind::Solid
                || !matches!(face.surface(), Surface::Plane(_))
                || !face.has_simple_boundary()
                || face.loops().count() != 1
                || face.lanes().any(|lane| !matches!(lane.edge().curve(), Curve::Line(_)))
            {
                return None;
            }
            let mut shared = face
                .lanes()
                .enumerate()
                .filter(|(_, l)| l.partner().is_some_and(|p| deleted.contains(&p.face().id())));
            let (index, first) = shared.next()?;
            if let Some((_, second)) = shared.next() {
                if end.is_some()
                    || face.lanes().count() != END_EDGES
                    || shared.next().is_some()
                    || first.partner()?.face().id() == second.partner()?.face().id()
                {
                    return None;
                }
                end = Some(id);
            } else {
                sides.push((face, index));
            }
        }
        let [(a, ia), (b, ib)] = sides[..] else { return None };
        let end = end?;
        let Surface::Plane(base) = a.surface() else { return None };
        let Surface::Plane(far) = b.surface() else { return None };
        let axis = -base.frame().z() * a.facing().normal_sign();
        let length = (far.frame().origin() - base.frame().origin()).dot(axis);
        let size = a.space_box().union(&b.space_box()).diagonal();
        if !axis.is_same_direction_within(far.frame().z() * b.facing().normal_sign(), size, LINEAR_RESOLUTION) {
            return None;
        }
        match classify(length, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Within | Comparison::Less => return None,
        }
        let across = axis * length;
        let other: Vec<_> = b.lanes().collect();
        let n = other.len();
        if a.lanes().count() != n {
            return None;
        }
        let mut strips = Vec::with_capacity(n);
        let mut paired = BTreeSet::new();
        let mut survivors = Vec::new();
        for (i, lane) in a.lanes().enumerate() {
            // The Loops run oppositely. Starting at the free end fixes the shift uniquely.
            let mate = other[(ib + ia + n - i) % n];
            let p = lane.start_vertex()?;
            let q = mate.end_vertex()?;
            if !(p.point() + across).coincides(q.point(), p.tolerance() + q.tolerance()) {
                return None;
            }
            let left = lane.partner()?.face();
            let right = mate.partner()?.face();
            if i == ia {
                if left.id() != end || right.id() != end {
                    return None;
                }
                strips.push(left.name().clone());
                continue;
            }
            // The material of the rib stands above its neighbours on both sides.
            if !solid_offset::is_concave(lane.edge())
                || !solid_offset::is_concave(mate.edge())
                || !Self::continuous(left, right)
            {
                return None;
            }
            if left.id() != right.id() {
                if !paired.insert(left.id()) || !paired.insert(right.id()) {
                    return None;
                }
                survivors.push(Name::merged_or_single(vec![left.name().clone(), right.name().clone()]));
            }
            strips.push(left.name().clone());
        }
        survivors.extend(
            a.body()
                .faces()
                .filter(|f| !deleted.contains(&f.id()) && !paired.contains(&f.id()))
                .map(|f| f.name().clone()),
        );
        survivors.sort_unstable();
        Some(Self {
            end,
            opposite: b.id(),
            side: a.id(),
            across,
            strips,
            survivors,
        })
    }

    /// Rebuilds the partition in a new position along its floor. Its length is set by the compartment
    /// containing the moved middle of the partition. All intermediate Bodies belong to the scratch World.
    ///
    /// # Preconditions
    /// The partition belongs to this scratch World. The motion is rigid.
    ///
    /// # Errors
    /// None without one parallel floor, if the exposed end changes plane, or if the compartment
    /// cannot be isolated and filled.
    ///
    /// # Cost
    /// One scan of the side, closing the gap and intersecting the new sides with the compartment.
    pub(crate) fn moved(&self, world: &mut World, motion: &Transform) -> Option<BodyId> {
        let end = world.face(self.end);
        let side = world.face(self.side);
        let normal = end.normal(end.inner_point());
        let size = side.space_box().union(&end.space_box()).diagonal();
        if !normal.is_same_direction_within(motion.apply_direction(normal), size, LINEAR_RESOLUTION)
            || !normal.is_perpendicular_within(side.normal(side.inner_point()), size, LINEAR_RESOLUTION)
        {
            return None;
        }
        let rim = side
            .lanes()
            .find(|l| l.partner().is_some_and(|p| p.face().id() == self.end))?;
        let middle = (rim.start_vertex()?.point() + rim.end_vertex()?.point() + self.across) * 0.5;
        let moved = motion.apply_point(middle);
        match classify((moved - middle).dot(normal), LINEAR_RESOLUTION) {
            Comparison::Within => {}
            Comparison::Less | Comparison::Greater => return None,
        }
        let floor = {
            let mut floors = side.lanes().filter_map(|l| l.partner().map(|p| p.face())).filter(|f| {
                f.id() != self.end
                    && matches!(f.surface(), Surface::Plane(p) if
                    normal.is_same_direction_within(p.frame().z() * f.facing().normal_sign(),size,LINEAR_RESOLUTION))
            });
            let floor = floors.next()?;
            if floors.next().is_some() {
                return None;
            }
            floor
        };
        let Surface::Plane(plane) = floor.surface() else {
            return None;
        };
        let height = plane.distance_along(moved, -normal);
        match classify(height, LINEAR_RESOLUTION) {
            Comparison::Greater => {}
            Comparison::Within | Comparison::Less => return None,
        }
        let seed = moved - normal * (height / 2.0);
        let mut sides = Vec::with_capacity(Self::FACE_COUNT + 1);
        for id in [self.side, self.opposite, self.end] {
            let face = world.face(id);
            sides.push((face.surface().transformed(motion), face.facing(), face.name().clone()));
        }
        // The floor bounds the added material on its other side and disappears in the union.
        sides.push((
            floor.surface().clone(),
            floor.facing().reversed(),
            side.body().name().clone(),
        ));
        let base = self.close(world)?;
        crate::sides::fill_at(world, base, &sides, seed)
    }

    /// The two neighbours of one strip occupy a single oriented plane.
    fn continuous(a: FaceRef<'_>, b: FaceRef<'_>) -> bool {
        matches!(a.surface(), Surface::Plane(_))
            && matches!(b.surface(), Surface::Plane(_))
            && (a.id() == b.id() || matches!(a.shares_surface(b), Ok(true)))
    }

    /// Builds the patched Body beside the original. Each strip extends the plane bordering the gap.
    /// The Boolean must leave exactly one solid with the expected surviving Faces.
    ///
    /// # Preconditions
    /// The original Body is unchanged since recognition.
    ///
    /// # Errors
    /// None when the prism, subtraction, merge or resulting boundary fails. Removes all temporary Bodies.
    ///
    /// # Cost
    /// One copy of the Body, an extrusion of the polygon, a subtraction, a merge along the affected Edges
    /// and a check for crossing Faces. Temporary storage for the copy, the prism and their Boolean.
    pub(super) fn close(&self, world: &mut World) -> Option<BodyId> {
        let body = world.face(self.side).body();
        let (original, rest) = (body.id(), body.name().clone());
        let profile = world.copy_face_sheet(self.side, rest.clone());
        let names: BTreeMap<_, _> = world
            .body(profile)
            .faces()
            .flat_map(|f| f.lanes())
            .map(|lane| lane.edge().id())
            .zip(&self.strips)
            .collect();
        let tool = world.extrude(profile, self.across, rest.clone(), |_, cell| match cell {
            SweepCell::Side(edge, _) => Some(names[&edge].clone()),
            SweepCell::Cap(..) => Some(rest.clone()),
            _ => None,
        });
        world.remove_body(profile);
        let tool = tool.ok()?;
        let copy = world.copy_body(original);
        let Ok(result) = world.boolean(copy, &[tool], BoolOp::Subtract) else {
            world.remove_body(copy);
            world.remove_body(tool);
            return None;
        };
        let [made] = result.bodies[..] else {
            for id in result.bodies {
                world.remove_body(id);
            }
            return None;
        };
        world.merge_faces_along(&result.edges);
        let body = world.body(made);
        let mut names: Vec<_> = body.faces().map(|f| f.name().clone()).collect();
        names.sort_unstable();
        if names != self.survivors || body.crossing_faces().is_some() {
            world.remove_body(made);
            return None;
        }
        Some(made)
    }
}
