//! The hash of the bits of a world: every arena in the order of its IDs, every object with its fields in the order of
//! their declaration and its references as the numbers of the IDs. After [`World::compact`] it depends only on the
//! result, not on the IDs used up on the way to it.

use std::hash::Hasher;

use pm_arena::{Arena, Id};
use pm_numerics::BitHash;

use crate::objects::{BlendKind, BodyKind, Direction, Facing};
use crate::world::World;

impl BitHash for World {
    /// See the module documentation.
    ///
    /// # Cost
    /// O(objects of the world), no allocation.
    fn bit_hash<H: Hasher>(&self, state: &mut H) {
        arena(&self.bodies, state, |b, state| {
            kind(b.kind).bit_hash(state);
            b.name.bit_hash(state);
            ids(b.shells.as_slice(), state);
        });
        arena(&self.shells, state, |s, state| s.body.index().bit_hash(state));
        arena(&self.faces, state, |f, state| {
            f.shell.index().bit_hash(state);
            ids(f.loops.as_slice(), state);
            f.surface.bit_hash(state);
            facing(f.facing).bit_hash(state);
            f.name.bit_hash(state);
            f.blend.as_ref().map(blend).bit_hash(state);
            if let Some(BlendKind::Section(section)) = &f.blend {
                section.bit_hash(state);
            }
        });
        arena(&self.loops, state, |l, state| {
            l.face.index().bit_hash(state);
            ids(l.lanes.as_slice(), state);
        });
        arena(&self.lanes, state, |l, state| {
            l.r#loop.index().bit_hash(state);
            l.edge.index().bit_hash(state);
            direction(l.direction).bit_hash(state);
            l.pcurve.bit_hash(state);
        });
        arena(&self.edges, state, |e, state| {
            for lane in e.lanes {
                lane.map(|l| l.index()).bit_hash(state);
            }
            e.start.map(|v| v.index()).bit_hash(state);
            e.end.map(|v| v.index()).bit_hash(state);
            e.curve.bit_hash(state);
            e.t0.bit_hash(state);
            e.t1.bit_hash(state);
            e.tol.bit_hash(state);
            e.smooth.bit_hash(state);
            e.name.bit_hash(state);
        });
        arena(&self.vertices, state, |v, state| {
            ids(v.edges.as_slice(), state);
            v.point.bit_hash(state);
            v.tol.bit_hash(state);
            v.name.bit_hash(state);
        });
    }
}

/// The number of live objects, then every object with the number of its ID.
fn arena<I: Id, T, H: Hasher>(arena: &Arena<I, T>, state: &mut H, mut object: impl FnMut(&T, &mut H)) {
    arena.live().bit_hash(state);
    for (id, item) in arena.iter() {
        id.index().bit_hash(state);
        object(item, state);
    }
}

/// The number of IDs, then their numbers.
fn ids<I: Id, H: Hasher>(ids: &[I], state: &mut H) {
    (ids.len() as u64).bit_hash(state);
    for id in ids {
        id.index().bit_hash(state);
    }
}

/// The number of the variant in the order of declaration.
fn kind(kind: BodyKind) -> u32 {
    match kind {
        BodyKind::Solid => 0,
        BodyKind::Sheet => 1,
    }
}

/// The number of the variant in the order of declaration.
fn facing(facing: Facing) -> u32 {
    match facing {
        Facing::Outward => 0,
        Facing::Inward => 1,
    }
}

/// The number of the variant in the order of declaration.
fn direction(direction: Direction) -> u32 {
    match direction {
        Direction::Along => 0,
        Direction::Against => 1,
    }
}

/// The number of the variant in the order of declaration.
fn blend(blend: &BlendKind) -> u32 {
    match blend {
        BlendKind::Section(_) => 0,
        BlendKind::Corner => 1,
        BlendKind::End => 2,
    }
}
