//! Terminal sections shared by consecutive rolls at a change of support.

use super::*;

/// A section at a crossing on the neighbouring band. The two places are
/// expressed in the order and parameter frames of the next supports.
struct Terminal {
    neighbour: usize,
    end: usize,
    u: f64,
    contacts: [Vec2; 2],
}

impl EdgeBlended {
    /// The unique section on this roll that crosses to the prescribed pair
    /// of supports in the direction of the joint. A crossing of either
    /// contact has to carry both to the same section.
    fn terminal(
        &self,
        world: &World,
        (edge, neighbour, end): (EdgeId, usize, usize),
        mut next: [FaceId; 2],
        reversed: bool,
        radius: f64,
    ) -> Option<Terminal> {
        if reversed {
            next.reverse();
        }
        let (lo, hi) = self.holds(world.edge(edge));
        let mut at = None;
        let mut reached = [None; 2];
        for (s, &face) in next.iter().enumerate() {
            if self.supports[s] == face {
                continue;
            }
            // Only a crossing inside this run can shorten it. A contact
            // already on its Face at the joint keeps its ordinary limit.
            let places = self.blended.start_places([lo, hi][end])?;
            if on_support(world, (self.supports[s], places[s])) {
                return None;
            }
            let former = world.face(self.supports[s]);
            let contact = self
                .blended
                .contact([SupportSide::Left, SupportSide::Right][s], lo, hi)
                .ok()?;
            let crossings = former
                .crossings(&contact.curve, &contact.on_support, lo, hi, contact.tolerance())
                .ok()?;
            let kind = [Transition::Entering, Transition::Leaving][end];
            let crossing = if end == 0 {
                crossings.first()?
            } else {
                crossings.last()?
            };
            if crossing.kind != kind || !crossing.in_a_point() {
                return None;
            }
            let mut candidates = crossing
                .lanes
                .iter()
                .filter_map(|hit| former.lane_at(hit.lane).edge().lane_in(face));
            reached[s] = Some(candidates.next()?);
            if candidates.next().is_some() {
                return None;
            }
            let u = [crossing.t1, crossing.t0][end];
            if at.is_some_and(|other| !same_parameter(other, u)) {
                return None;
            }
            at = Some(u);
        }
        let u = at?;
        let (_, points) = self.blended.ball_and_contacts(u).ok()?;
        let mut contacts = self.blended.start_places(u)?;
        for (s, &face) in next.iter().enumerate() {
            if let Some(lane) = reached[s] {
                let t = on_edge_within(lane.edge(), points[s], (LINEAR_RESOLUTION, radius))?;
                if !lane.edge().joins_smoothly_at(t, radius) {
                    return None;
                }
                contacts[s] = lane.pcurve().eval(t);
            }
            if !on_support(world, (face, contacts[s])) {
                return None;
            }
        }
        if reversed {
            contacts.reverse();
        }
        Some(Terminal {
            neighbour,
            end,
            u,
            contacts,
        })
    }
}

/// The two bounding transitions of a constant roll. Both must be
/// found on the same initial set of bands, before any trim is committed.
fn limits(
    world: &World,
    edge: EdgeId,
    chain: &Chain,
    rolling: &BTreeMap<EdgeId, usize>,
    blends: &[EdgeBlended],
) -> Option<([FaceId; 2], [Terminal; 2])> {
    let radius = chain.radius;
    let [a, b] = [chain.joined_to((edge, false))?, chain.joined_to((edge, true))?];
    let faces = support_lanes(world.edge(edge), chain.convex).map(|l| l.face().id());
    let bound = |at_end, (id, end): End| {
        let i = *rolling.get(&id)?;
        blends[i].terminal(world, (id, i, usize::from(end)), faces, end == at_end, radius)
    };
    Some((faces, [bound(false, a)?, bound(true, b)?]))
}

impl Rolls {
    /// Replace nominal joint planes by the two actual changes of support.
    /// A roll that crosses both limits of a neighbour, or overlapping cuts
    /// of the same neighbour, do not define an ordered interval.
    /// Returns false where no pair of transitions bounds a roll.
    ///
    /// # Errors
    /// Returns the construction error for a bounded run with no regular band.
    ///
    /// # Cost
    /// At most two contact walks and one centre march per internal Edge,
    /// with O(Edges) storage for the limits and the index.
    pub(super) fn resolve(&mut self, world: &World, chosen: usize, chain: &Chain) -> Result<bool, BlendError> {
        let Rolls {
            rolling,
            blends,
            unseeded,
            ..
        } = self;
        let mut index: BTreeMap<_, _> = rolling.iter().enumerate().map(|(i, &(_, e))| (e, i)).collect();
        let mut plans = BTreeMap::new();
        for (c, edge) in rolling.iter().copied().chain(unseeded.iter().map(|&(c, e, _)| (c, e))) {
            if c == chosen
                && let Some(bounds) = limits(world, edge, chain, &index, blends)
            {
                plans.insert(edge, bounds);
            }
        }
        if plans.is_empty() {
            return Ok(false);
        }
        let mut cuts = BTreeMap::new();
        for (_, ends) in plans.values() {
            for t in ends {
                if plans.contains_key(&rolling[t.neighbour].1) {
                    return Err(BlendError::NoSection(rolling[t.neighbour].1, SectionStop::limit(t.u)));
                }
                cuts.entry(t.neighbour).or_insert([None; 2])[t.end] = Some(t.u);
            }
        }
        for (i, limits) in cuts {
            let edge = rolling[i].1;
            blends[i].terminal = limits;
            let (lo, hi) = blends[i].holds(world.edge(edge));
            if compare_parameters(lo, hi) != Comparison::Less {
                return Err(BlendError::NoSection(edge, SectionStop::limit(lo)));
            }
        }
        for (edge, (faces, ends)) in plans {
            let e = world.edge(edge);
            let supports = faces.map(|id| {
                let f = world.face(id);
                BlendSupport::Surface(f.surface().clone(), centre_side(f.facing(), chain.convex))
            });
            let fit = BlendSurface::between_contacts(
                supports,
                chain.section_along(edge),
                e.curve().clone(),
                (e.t0(), e.t1()),
                ends.map(|t| t.contacts),
            )
            .map_err(|why| surface_failure(edge, why))?;
            let band = Blended::new(fit).map_err(|why| surface_failure(edge, why))?;
            let result = edge_blended(
                world,
                (edge, chain),
                band,
                chain.run_outs[&edge],
                (faces, [Vec::new(), Vec::new()]),
                None,
            )?;
            if let Some(&i) = index.get(&edge) {
                blends[i] = result;
            } else {
                index.insert(edge, rolling.len());
                rolling.push((chosen, edge));
                blends.push(result);
            }
        }
        unseeded.retain(|(_, edge, _)| !index.contains_key(edge));
        Ok(true)
    }
}
