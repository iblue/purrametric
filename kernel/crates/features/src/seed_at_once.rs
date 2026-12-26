//! The copies of a seed feature that removes material, made in one operation: a pattern of features regenerates its
//! seed again in every copy ([`crate::seed`]), with a boolean and a check of the whole body each, so that the n-th hole
//! costs the n − 1 before it again. Where the copies have nothing to do with each other, one boolean with the tools of
//! all copies and one check leave the same bodies with the same names.
//!
//! Every copy is resolved in the state before the first one: of what it refers to, the others change nothing at the
//! place of its tools. The copies are made at once ([`copies_at_once`]) where all of these hold, otherwise one after
//! the other:
//!
//! 1. **One seed feature:** a second one may refer to what the copy of the first one made.
//! 2. **It removes material** ([`ToolOperation::Remove`]): what is added makes the bodies larger, and an end through
//!    all of them reaches farther for the next copy.
//! 3. **The tools of any two copies lie apart** by more than two tolerances: no tool then meets what another one made.
//!    One that ends at a wall another copy cut away runs on to that wall here, into the tool of that copy.
//! 4. **As many bodies are left as there were:** once a copy has cut a body of the scope in two, its name in the scope
//!    is that of the pieces.
//! 5. **The naming told no objects of one name apart** ([`Regeneration::told_apart`]): the names of the pieces of an
//!    object say which copy divided it and what lay around them then.
//! 6. **Nothing fails:** which copy fails is told by making them one after the other.

use pm_numerics::{BoxTree, Comparison, MAX_LOCAL_TOL, Transform, Vec3, compare_with_tolerance, largest_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::BodyId;
#[cfg(any(test, feature = "verify-special-cases"))]
use {
    crate::reference::Located,
    crate::seed::copies_in_turn,
    pm_analysis::prelude::*,
    pm_errors::{Bug, BugKind},
    pm_naming::Name,
    pm_numerics::{LINEAR_RESOLUTION, SolveError},
    pm_topology::{BodyKind, BodyRef},
    pm_trace::Module,
};

use crate::copies::Creator;
use crate::error::FeatureWarning;
use crate::feature::Feature;
use crate::regeneration::Regeneration;
use crate::seed::{InstanceCopy, copied_feature, placed_for_copy, used_sketches, with_values};
use crate::state::State;
use crate::tool::{ToolOperation, bodies_box, subtract};

/// A copy of the seed feature with the tools it builds, not yet applied.
struct BuiltCopy<'c> {
    /// The copy.
    instance: &'c InstanceCopy,
    /// The state in which the copy built its tools, with its warnings and its cosmetic thread.
    state: State,
    /// The tools, bodies of `state`; none where the seed feature reaches no body.
    tools: Vec<BodyId>,
}

impl<'c> BuiltCopy<'c> {
    /// The copy `instance` of `seed`, a feature that builds tools, regenerated in the state of `ctx` up to its tools.
    /// None where it fails.
    ///
    /// # Cost
    /// That of the seed feature without its operation.
    fn new(ctx: &Regeneration<'_>, seed: &Feature, instance: &'c InstanceCopy) -> Option<BuiltCopy<'c>> {
        let state = placed_for_copy(ctx.state(), &used_sketches(ctx.state(), &[seed]), instance).ok()?;
        let varied = with_values(seed, instance);
        let feature = copied_feature(
            &varied,
            &state,
            |name| instance.copy.mapped(name, &[]),
            &instance.motion,
        );
        let creator = Creator::copying(seed.name().clone(), instance.copy.clone());
        let mut building = ctx.copying(&feature, &state, creator).keeping_tools();
        feature.regenerate(&mut building).ok()?;
        let (state, tools) = building.into_tools();
        Some(BuiltCopy { instance, state, tools })
    }

    /// The largest p · `d` over the points p of the tools.
    ///
    /// # Preconditions
    /// `d` has length 1; the copy has tools.
    ///
    /// # Cost
    /// The extent of every face of the tools along `d`.
    fn reach_along(&self, d: Vec3) -> f64 {
        let faces = self
            .tools
            .iter()
            .flat_map(|&tool| self.state.world().body(tool).faces());
        largest_exact(
            faces.map(|face| face.extent_along(d).1),
            f64::NEG_INFINITY,
            "the largest of the extents of the faces of a tool",
        )
    }
}

/// The state of `ctx` with the copies `copies` of `seed` made in one operation, as they are one after the other, their
/// warnings after those the state has; with `propagate` they keep their cosmetic threads. None where a condition of the
/// module does not hold.
///
/// A copy whose tools share no volume with the bodies of the scope is not made, and the feature warns
/// ([`FeatureWarning::CopyWithoutEffect`]): the others are applied again without it.
///
/// # Preconditions
/// The motion of every copy is a rigid motion or a reflection.
///
/// # Cost
/// Per copy its tools and their copy; one boolean per body of the scope with all tools and one check, twice where a
/// copy removes nothing; to tell that the tools lie apart a box per face of each and O(tools · log tools). The
/// conditions 4 to 6 of the module only show in the result: where one of them fails, all of this comes on top of the
/// copies made one after the other, e.g. for notches across one ring edge, which the second of them divides. One
/// boolean with all tools intersects the faces that theirs do together, so it is at most as much again.
pub(crate) fn copies_at_once(
    ctx: &Regeneration<'_>,
    seed: &Feature,
    copies: &[InstanceCopy],
    propagate: bool,
) -> Option<State> {
    let (operation, first_scope) = seed.tool_operation()?;
    if copies.len() < 2 || !matches!(operation, ToolOperation::Remove(_)) {
        return None;
    }
    let built: Vec<BuiltCopy<'_>> = copies
        .iter()
        .map(|instance| BuiltCopy::new(ctx, seed, instance))
        .collect::<Option<_>>()?;
    if !lie_apart(&built) {
        return None;
    }
    let mut made: Vec<bool> = built.iter().map(|copy| !copy.tools.is_empty()).collect();
    let mut state = loop {
        match applied(ctx, seed, (&operation, first_scope), &built, &made)? {
            Applied::Whole(state) => break *state,
            Applied::Without(effects) => made = effects,
        }
    };
    let threads = ctx.state().thread_count();
    let mut warnings = ctx.state().warnings().to_vec();
    for (copy, &made) in built.iter().zip(&made) {
        if !made {
            warnings.push(FeatureWarning::CopyWithoutEffect {
                index: copy.instance.index,
                feature: seed.name().clone(),
            });
            continue;
        }
        warnings.extend(copy.state.warnings().iter().cloned());
        if propagate {
            for entry in copy.state.threads().skip(threads) {
                state.push_thread(entry.clone());
            }
        }
    }
    state.prepend_warnings(&warnings);
    Some(state)
}

/// Whether the tools of any two of `copies` lie apart by more than two tolerances: their boxes, each grown by the
/// largest tolerance, do not meet, or if they do, the tools do not reach each other along the line between the middles
/// of the boxes. Side by side in a direction oblique to the axes round holes lie apart, their boxes do not.
///
/// # Cost
/// A box per face of every tool, O(n log n) for the n copies; per pair whose boxes meet the extents of the faces of its
/// tools along the line.
fn lie_apart(copies: &[BuiltCopy<'_>]) -> bool {
    let copies: Vec<&BuiltCopy<'_>> = copies.iter().filter(|copy| !copy.tools.is_empty()).collect();
    let boxes = copies
        .iter()
        .map(|copy| bodies_box(&copy.state, &copy.tools, &Transform::IDENTITY).expanded(MAX_LOCAL_TOL))
        .collect();
    let tree = BoxTree::new(boxes);
    (0..tree.len()).all(|i| {
        let mut near = tree.query(tree.bounds_of(i)).into_iter().filter(|&j| j > i);
        near.all(|j| {
            let between = tree.bounds_of(j).center() - tree.bounds_of(i).center();
            between.normalized().is_some_and(|line| {
                let gap = -copies[i].reach_along(line) - copies[j].reach_along(-line);
                compare_with_tolerance(gap, 0.0, 2.0 * MAX_LOCAL_TOL) == Comparison::Greater
            })
        })
    })
}

/// What one operation with the tools of several copies gave ([`applied`]).
enum Applied {
    /// Every copy removed something: the state after them, named and checked.
    Whole(Box<State>),
    /// Per copy whether it was applied and removed something: at least one that was applied did not, and nothing of the
    /// operation is kept.
    Without(Vec<bool>),
}

/// The tools of those of `copies` that `made` holds for removed at once from the bodies of the scope of `seed` in the
/// state of `ctx`; the operation and the index of the first reference of its scope `operation`. None where it fails or
/// the copies one after the other would leave other bodies or other names (the conditions of the module).
///
/// # Cost
/// A copy of every tool, a boolean per body of the scope, and the end of a feature ([`Regeneration::finish`]).
fn applied(
    ctx: &Regeneration<'_>,
    seed: &Feature,
    (operation, first_scope): (&ToolOperation, usize),
    copies: &[BuiltCopy<'_>],
    made: &[bool],
) -> Option<Applied> {
    let mut applying = ctx.copying(seed, ctx.state(), Creator::of(seed.name().clone()));
    let targets = operation.resolve_scope(&mut applying, first_scope).ok()?;
    let bodies = applying.state().bodies().len();
    let mut tools: Vec<BodyId> = Vec::new();
    let mut of_copy: Vec<usize> = Vec::new();
    for (k, copy) in copies.iter().enumerate().filter(|&(k, _)| made[k]) {
        let world = applying.state_mut().world_mut();
        for &tool in &copy.tools {
            tools.push(world.copy_body_from(copy.state.world(), tool).body);
            of_copy.push(k);
        }
    }
    if !tools.is_empty() {
        let removes = subtract(&mut applying, &targets, &tools).ok()?;
        let mut effects = vec![false; copies.len()];
        for (&k, removes) in of_copy.iter().zip(removes) {
            effects[k] |= removes;
        }
        if effects != made {
            return Some(Applied::Without(effects));
        }
    }
    applying.finish().ok()?;
    let whole = !applying.told_apart() && applying.state().bodies().len() == bodies;
    whole.then(|| Applied::Whole(Box::new(applying.into_parts().state)))
}

/// The copies made in one operation against their general case: `state`, what [`copies_at_once`] gave in the state of
/// `ctx`, must be what the copies `copies` of `seed` made one after the other leave ([`copies_in_turn`]): the same
/// bodies in the same order with the same volumes, the same names of Faces, Edges and Vertices with every Vertex at the
/// same place, the same warnings and the same cosmetic threads. Unrecorded ([`pm_trace::Trace::unrecorded`]): the
/// general case is no work of the feature.
///
/// Raises [`BugKind::Inconsistent`] where they differ.
///
/// # Cost
/// That of the copies one after the other, and the volumes of all bodies twice.
#[cfg(any(test, feature = "verify-special-cases"))]
pub(crate) fn verify_at_once(
    ctx: &Regeneration<'_>,
    seed: &Feature,
    copies: &[InstanceCopy],
    propagate: bool,
    state: &State,
) {
    let difference = pm_trace::Trace::unrecorded(|| {
        let mut general = ctx.copying(seed, ctx.state(), ctx.creator().clone());
        if let Err(error) = copies_in_turn(&mut general, &[seed], copies, propagate) {
            return Some(format!("one after the other they fail with {error:?}"));
        }
        let mut general = general.into_parts().state;
        general.prepend_warnings(ctx.state().warnings());
        difference(state, &general)
    });
    if let Some(difference) = difference {
        Bug::raise(
            BugKind::Inconsistent,
            Module::Features,
            vec![seed.name().clone()],
            format!("the copies made in one operation are not those made one after the other: {difference}"),
        );
    }
}

/// What tells `at_once` from `in_turn` in the sense of [`verify_at_once`]; none where they agree.
#[cfg(any(test, feature = "verify-special-cases"))]
fn difference(at_once: &State, in_turn: &State) -> Option<String> {
    let bodies = |state: &State| -> Vec<Name> {
        let world = state.world();
        state.bodies().iter().map(|&b| world.body(b).name().clone()).collect()
    };
    if bodies(at_once) != bodies(in_turn) {
        return Some(format!("bodies {:?} and {:?}", bodies(at_once), bodies(in_turn)));
    }
    let faces = |state: &State| sorted(state.world().faces().iter().map(|(_, f)| Some(f.name().clone())));
    let edges = |state: &State| sorted(state.world().edges().iter().map(|(_, e)| e.name().cloned()));
    let vertices = |state: &State| sorted(state.world().vertices().iter().map(|(_, v)| v.name().cloned()));
    for (kind, names) in [
        ("Faces", [faces(at_once), faces(in_turn)]),
        ("Edges", [edges(at_once), edges(in_turn)]),
        ("Vertices", [vertices(at_once), vertices(in_turn)]),
    ] {
        let [once, turn] = &names;
        let only = |a: &[Option<Name>], b: &[Option<Name>]| -> Vec<String> {
            a.iter()
                .filter(|n| b.binary_search(n).is_err())
                .map(|n| n.as_ref().map_or_else(|| "no name".to_owned(), Name::to_text))
                .collect()
        };
        if once != turn {
            return Some(format!(
                "{} and {} {kind}, only at once {:?}, only in turn {:?}",
                once.len(),
                turn.len(),
                only(once, turn),
                only(turn, once)
            ));
        }
    }
    for (_, vertex) in at_once.world().vertices().iter() {
        let name = vertex.name()?;
        let (Some(Located::Vertex(a)), Some(Located::Vertex(b))) = (at_once.locate(name), in_turn.locate(name)) else {
            return Some(format!("the index does not find the Vertex {}", name.to_text()));
        };
        let (a, b) = (at_once.world().vertex(a), in_turn.world().vertex(b));
        if !a.point().coincides(b.point(), a.tolerance() + b.tolerance()) {
            return Some(format!(
                "the Vertex {} lies at {:?} and {:?}",
                name.to_text(),
                a.point(),
                b.point()
            ));
        }
    }
    for (&a, &b) in at_once.bodies().iter().zip(in_turn.bodies()) {
        let (a, b) = (at_once.world().body(a), in_turn.world().body(b));
        if a.kind() != b.kind() {
            return Some(format!("kinds {:?} and {:?} of a body", a.kind(), b.kind()));
        }
        if a.kind() == BodyKind::Solid
            && let (Ok((a, slack_a)), Ok((b, slack_b))) = (volume(a), volume(b))
            && compare_with_tolerance(a, b, slack_a + slack_b) != Comparison::Within
        {
            return Some(format!("volumes {a} and {b}"));
        }
    }
    if at_once.warnings() != in_turn.warnings() {
        return Some(format!(
            "warnings {:?} and {:?}",
            at_once.warnings(),
            in_turn.warnings()
        ));
    }
    (!at_once.threads().eq(in_turn.threads())).then(|| "other cosmetic threads".to_owned())
}

/// The volume of the solid `body` and by how much it may be off, in mm³: its boundary moved by the linear resolution,
/// and as much again for the measurement.
///
/// # Errors
/// [`SolveError::NotConverged`] if the area or the volume does not reach its accuracy.
#[cfg(any(test, feature = "verify-special-cases"))]
fn volume(body: BodyRef<'_>) -> Result<(f64, f64), SolveError> {
    let area: f64 = body.faces().map(|face| face.area()).sum::<Result<f64, SolveError>>()?;
    let moved = LINEAR_RESOLUTION * area;
    Ok((body.mass_properties(moved)?.volume, 2.0 * moved))
}

/// The names `names` in ascending order.
#[cfg(any(test, feature = "verify-special-cases"))]
fn sorted(names: impl Iterator<Item = Option<Name>>) -> Vec<Option<Name>> {
    let mut names: Vec<Option<Name>> = names.collect();
    names.sort();
    names
}
