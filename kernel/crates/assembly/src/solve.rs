//! The solve of the mates of an assembly: the poses of its free components nearest to their stored poses at which
//! every mate holds, and the analysis of the equations at the solution (degrees of freedom, redundant mates, mates
//! in conflict).
//!
//! 1. **Collect.** The free components of the assembly (not fixed, not suppressed, not declared known) are the
//!    unknowns, each with six: x = (t, ℓ·ω), the shift of the centre of its box and its turn times its lever
//!    ([`crate::motion::Unknown`]). Every member of the assembly gets its derivation from the free components
//!    ([`crate::motion::Derivation`]).
//! 2. **Elements.** Each reference of a mate is resolved through its occurrence and reduced to its element in the
//!    coordinates of the member it lies in ([`MateElement`]); the mate is compiled into its terms by the case tables.
//! 3. **Blocks.** The free components linked through mates form the blocks, each solved alone, in the order of their
//!    first component. A mate without unknowns holds or is in conflict.
//! 4. **Solve each block** with `GaussNewton` from the stored poses (x = 0) anchored there with weight 1: its
//!    restoring phase finds a solution, its sliding phase the one nearest the anchor, the least motion, and its
//!    refinement takes the residuals from the target to the rounding of the model ([`MODEL_SPACING`]). The next solve
//!    starts from the poses found: a coupling relates the motions from there, so what a solve leaves in its rows adds
//!    up over the solves of a drag only at the rounding.
//! 5. **Limits.** An active set around the solve: inactive limits whose measure lies beyond their range become active
//!    at the bound crossed, active limits whose multiplier pulls their measure into the range are released, all at
//!    once per round, until a round changes nothing. A set of active limits that comes back, or more rounds than twice
//!    the limits of the block plus one, ends with [`MateError::LimitsUnsettled`].
//! 6. **Analysis** at the solution: the degrees of freedom of each component from the rank of its columns in the
//!    null space ([`Matrix::freedom`]), the redundant mates, whose rows the other mates give
//!    ([`Matrix::removable_groups`]), and, where the solve stops above the resolution, the residual no motion
//!    removes, r⊥ = r − J·J⁺·r: the mates whose rows carry more of it than the constraint resolution are in conflict,
//!    all of them. A block in conflict, unsolved or with unsettled limits keeps its stored poses.
//!
//! A drag adds the grabbed point as three unknowns anchored at the pointer with [`DRAG_WEIGHT`]; a typed pose
//! anchors the six unknowns of its component at that pose with the same weight.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use pm_analysis::MeasureError;
use pm_features::{FeaturesReference, Located, Need};
use pm_geometry::CurveChain;
use pm_naming::Name;
use pm_numerics::{
    CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, Comparison, DRAG_WEIGHT, DisjointSets, GaussNewton, LINEAR_RESOLUTION,
    MODEL_SPACING, Mat3, Matrix, Transform, Vec3, Vector, classify, compare_exact, compare_with_tolerance,
    larger_exact, largest_exact, smaller_exact,
};
use pm_sketch::SketchPath;

use crate::assembly::Assembly;
use crate::definition::DefinitionId;
use crate::derive::{First, InstanceMotion, right_reflection};
use crate::document::AssemblyDocument;
use crate::element::{ElementForm, ElementKind, MateElement};
use crate::error::{AssemblyError, MateError};
use crate::foot::{FaceChain, Feet, Follower, Follows, Foot, FootFailure, Place, Target, starts};
use crate::mate::{Alignment, Mate, MateCode, MateKind, MateParameterError, MateReference, Side};
use crate::motion::{Covector, Dependences, Derivation, Moved, OPERAND_DEPENDENCES, Placed, RIGID, TwistMap, Unknown};
use crate::occurrence::{Member, Origin};
use crate::pose::Pose;
use crate::rows::{CompileError, Compiled, Hold, Measure, Operand, Part, Term, compile, evaluate, has_axis};

/// The lever of a definition without bodies, in mm: the unit of lengths of the model space, so that a turn of an
/// occurrence without extent weighs as a shift of its centre by the angle in mm.
const EMPTY_LEVER: f64 = 1.0;

/// What a solve keeps nearest to where it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Anchor<'a> {
    /// The stored poses: the least motion.
    Stored,
    /// A component at a pose (a typed pose): its six unknowns anchored there with [`DRAG_WEIGHT`].
    Pose {
        /// The component.
        component: &'a Name,
        /// The pose it is to have.
        pose: Pose,
    },
    /// A point of a component at a target (a drag): the point anchored there with [`DRAG_WEIGHT`].
    Grab {
        /// The component.
        component: &'a Name,
        /// The grabbed point, in the coordinates of the component's definition.
        grab: Vec3,
        /// Where the pointer wants it, in the coordinates of the assembly.
        target: Vec3,
    },
}

/// What a solve of mates is asked.
#[derive(Clone, Copy, Debug)]
pub struct SolveRequest<'a> {
    /// The mates, in their order (the assembly's, or with a mate added or edited for a preview).
    pub mates: &'a [Mate],
    /// What the solve keeps nearest.
    pub anchor: Anchor<'a>,
    /// Components treated as known besides the fixed ones (during a drag those without degrees of freedom).
    pub known: &'a [Name],
}

/// The state of a mate after a solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MateStatus {
    /// Every row holds, and the other mates do not make it superfluous.
    Holds,
    /// Every row holds, and the other mates make it superfluous: without its rows the rank of the equations is the same.
    Redundant,
    /// Its rows carry a residual no motion of its block removes.
    Conflict,
    /// Its block stopped above the resolution without a proven conflict, its limits did not settle, or a follower of
    /// it has no foot to start from or lost its foot.
    Unsolved,
    /// Suppressed itself, or a reference lies in a suppressed occurrence.
    Suppressed,
    /// Not solved: a reference does not resolve or its pair is outside the tables ([`MateSolution::errors`]).
    Failed,
}

/// The state of a component after a solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ComponentState {
    /// Fixed (or suppressed): not an unknown.
    Fixed,
    /// Free with this many degrees of freedom; 0 is fully defined.
    Free(usize),
    /// In a block with a conflict, unsolved mates or unsettled limits: it kept its stored pose.
    Conflict,
}

/// The result of a solve of mates.
#[derive(Clone, Debug)]
pub struct MateSolution {
    /// Per free component of a solved block its new pose, in the order of the components.
    pub poses: Vec<(Name, Pose)>,
    /// Per mate of the request its state, in its order.
    pub mates: Vec<(Name, MateStatus)>,
    /// Per component of the assembly its state, in the order of the components.
    pub components: Vec<(Name, ComponentState)>,
    /// Why mates failed or blocks did not solve.
    pub errors: Vec<MateError>,
}

/// One side of a prepared mate: its element in the coordinates of the member it lies in (of the assembly for a base
/// object of the assembly, and for the start of a travel measured in the assembly).
#[derive(Clone, Debug)]
struct PreparedSide {
    /// The member, by its index among the members; none for the assembly.
    member: Option<usize>,
    /// The element.
    element: MateElement,
}

/// A mate ready to evaluate.
#[derive(Clone, Debug)]
struct Prepared {
    /// Its index in the request.
    mate: usize,
    /// Its sides, as many as its kind has ([`compile`]).
    sides: Vec<PreparedSide>,
    /// Its terms and lever.
    compiled: Compiled,
    /// The unknowns it depends on, ascending.
    unknowns: Vec<usize>,
}

/// One row-producing entry of a block's system: a term of a prepared mate and the value it is held at.
#[derive(Clone, Copy, Debug)]
struct RowTerm {
    /// The prepared mate.
    prepared: usize,
    /// The term among its terms.
    term: usize,
    /// The value the measure is held at (the target, or the active bound).
    value: f64,
}

/// The state of a limit in the active set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Active {
    /// Inside its range: no row.
    No,
    /// Held at its minimum.
    Min,
    /// Held at its maximum.
    Max,
}

/// Everything a solve evaluates from.
struct System {
    /// The free components.
    unknowns: Vec<Unknown>,
    /// The names of the free components.
    names: Vec<Name>,
    /// Per member its derivation.
    derivations: Vec<Derivation>,
    /// The prepared mates.
    prepared: Vec<Prepared>,
    /// The scratch of feet.
    feet: Feet,
    /// Per foot its prepared mate and where it may start.
    foot_starts: Vec<(usize, FootStart)>,
    /// Per unknown the component where the evaluation has it (at x = 0 outside the block being solved).
    moved: Vec<Moved>,
    /// Per unknown its first column in the block being solved, none outside it.
    column: Vec<Option<usize>>,
}

/// A block's system at the unknowns: its residuals and its Jacobian.
struct Evaluated {
    residuals: Vector,
    jacobian: Matrix,
}

impl AssemblyDocument {
    /// Solves the mates `request.mates` of the assembly `id`: the poses of its free components nearest to their stored
    /// poses (or to the anchor) at which every mate holds, and the states of its mates and components.
    ///
    /// # Preconditions
    /// `id` is an assembly of the document; the document is regenerated.
    ///
    /// # Cost
    /// The resolution of every reference; per block the solve, O(m²·n + m³) per step for m rows and n unknowns, a
    /// solve per round of its limits, and the analysis, a QR of its Jacobian.
    pub fn solve_mates(&self, id: DefinitionId, request: &SolveRequest<'_>) -> MateSolution {
        let assembly = self
            .definition(id)
            .assembly()
            .expect("the mates of an assembly are solved");
        let mut errors = Vec::new();
        let mut statuses: Vec<MateStatus> = request
            .mates
            .iter()
            .map(|m| {
                if m.suppressed {
                    MateStatus::Suppressed
                } else {
                    MateStatus::Holds
                }
            })
            .collect();
        // A member that cannot be placed is reported by the members' own query; its mates fail to resolve.
        let (members, _) = self.members(id);
        let mut system = self.collect(id, assembly, &members, request);
        for (k, mate) in request.mates.iter().enumerate() {
            if mate.suppressed {
                continue;
            }
            match self.prepare(id, &members, &system, k, mate) {
                Ok(Some(prepared)) => system.prepared.push(prepared),
                Ok(None) => statuses[k] = MateStatus::Suppressed,
                Err(error) => {
                    statuses[k] = MateStatus::Failed;
                    errors.push(error);
                }
            }
        }
        system.assign_feet();
        let anchor = self.anchor_of(&system, &request.anchor);
        let mut poses = Vec::new();
        let mut states: Vec<Option<ComponentState>> = vec![None; system.unknowns.len()];
        for block in system.blocks(anchor.as_ref().map(|a| a.component)) {
            if block.unknowns.is_empty() {
                system.check_known(&block, request.mates, &mut statuses, &mut errors);
                continue;
            }
            let outcome = system.solve_block(&block, anchor.as_ref(), request.mates);
            for (k, status) in outcome.statuses {
                statuses[k] = status;
            }
            errors.extend(outcome.errors);
            for (i, &u) in block.unknowns.iter().enumerate() {
                match &outcome.solution {
                    Some((x, freedom)) => {
                        poses.push((u, system.unknowns[u].pose_at(&x[RIGID * i..RIGID * (i + 1)])));
                        states[u] = Some(ComponentState::Free(freedom[i]));
                    }
                    None => states[u] = Some(ComponentState::Conflict),
                }
            }
        }
        poses.sort_by_key(|(u, _)| *u);
        let components = assembly
            .components()
            .iter()
            .map(|c| {
                let state = match system.names.iter().position(|n| *n == c.name) {
                    Some(u) => states[u].unwrap_or(ComponentState::Free(RIGID)),
                    None if request.known.contains(&c.name) && !c.fixed => ComponentState::Free(0),
                    None => ComponentState::Fixed,
                };
                (c.name.clone(), state)
            })
            .collect();
        MateSolution {
            poses: poses
                .into_iter()
                .map(|(u, pose)| (system.names[u].clone(), pose))
                .collect(),
            mates: request
                .mates
                .iter()
                .zip(statuses)
                .map(|(m, s)| (m.name.clone(), s))
                .collect(),
            components,
            errors,
        }
    }

    /// The free components of `assembly` (the definition `id`) as unknowns, and the derivation of every member.
    fn collect(&self, id: DefinitionId, assembly: &Assembly, members: &[Member], request: &SolveRequest<'_>) -> System {
        let mut unknowns = Vec::new();
        let mut names = Vec::new();
        for c in assembly.components() {
            if c.fixed || c.suppressed || request.known.contains(&c.name) {
                continue;
            }
            let bounds = self.occurrence_box(c.definition, &Transform::IDENTITY);
            let (centre, lever) = lever_of(&bounds);
            unknowns.push(Unknown {
                stored: c.pose,
                centre: c.pose.apply_point(centre),
                lever,
            });
            names.push(c.name.clone());
        }
        let unknown_of = |name: &Name| names.iter().position(|n| n == name);
        let mut motions: BTreeMap<usize, Vec<InstanceMotion>> = BTreeMap::new();
        let derivations = members
            .iter()
            .map(|member| match &member.origin {
                Origin::Component { .. } => Derivation {
                    seed: unknown_of(&member.name),
                    seed_pose: member.pose,
                    factors: Vec::new(),
                    constant: Transform::IDENTITY,
                },
                Origin::PatternInstance { pattern, seed, index } => {
                    let at = assembly
                        .patterns()
                        .iter()
                        .position(|p| p.name == *pattern)
                        .expect("an instance comes from a pattern of its assembly");
                    let pattern = &assembly.patterns()[at];
                    let instances = motions.entry(at).or_insert_with(|| {
                        self.pattern_motions(id, assembly, pattern)
                            .expect("a pattern that placed an instance has its motions")
                    });
                    let motion_of = |at: (u32, u32)| {
                        instances
                            .iter()
                            .find(|(i, _)| *i == at)
                            .map(|(_, m)| *m)
                            .expect("the layout has the instances along each direction")
                    };
                    let carrier = |k: usize| {
                        pattern
                            .carriers
                            .get(k)
                            .or(pattern.carriers.first())
                            .and_then(|c| c.as_ref())
                            .and_then(|path| unknown_of(path.first()))
                    };
                    let mut factors = Vec::new();
                    if index.0 != pm_features::SEED.0 {
                        factors.push((carrier(0), motion_of((index.0, pm_features::SEED.1))));
                    }
                    if index.1 != pm_features::SEED.1 {
                        factors.push((carrier(1), motion_of((pm_features::SEED.0, index.1))));
                    }
                    let seed = assembly.component(seed).expect("a seed is a component");
                    Derivation {
                        seed: unknown_of(&seed.name),
                        seed_pose: seed.pose,
                        factors,
                        constant: Transform::IDENTITY,
                    }
                }
                Origin::Mirrored { mirror, seed } => {
                    let mirror = assembly
                        .mirrors()
                        .iter()
                        .find(|m| m.name == *mirror)
                        .expect("a mirrored component comes from a mirror of its assembly");
                    let reflection = self
                        .mirror_reflection(id, mirror)
                        .expect("a mirror that placed a component has its plane");
                    let carrier = match &mirror.plane {
                        crate::assembly::MirrorPlane::Base(_) => None,
                        crate::assembly::MirrorPlane::On(on) => unknown_of(on.path.first()),
                    };
                    let seed = assembly.component(seed).expect("a seed is a component");
                    Derivation {
                        seed: unknown_of(&seed.name),
                        seed_pose: seed.pose,
                        factors: vec![(carrier, reflection)],
                        constant: right_reflection(),
                    }
                }
            })
            .collect();
        let moved = unknowns.iter().map(|u| u.at(&[0.0; RIGID])).collect();
        let column = vec![None; unknowns.len()];
        System {
            unknowns,
            names,
            derivations,
            prepared: Vec::new(),
            feet: Feet::default(),
            foot_starts: Vec::new(),
            moved,
            column,
        }
    }

    /// The mate `mate` (index `k` of the request) ready to evaluate; none if a reference lies in a suppressed
    /// occurrence.
    ///
    /// # Errors
    /// Those of [`AssemblyDocument::sides`]; [`MateError::Unsupported`], [`MateError::RadiiDiffer`],
    /// [`MateError::Parameter`] from the case tables.
    fn prepare(
        &self,
        id: DefinitionId,
        members: &[Member],
        system: &System,
        k: usize,
        mate: &Mate,
    ) -> Result<Option<Prepared>, MateError> {
        let Some(sides) = self.sides(id, members, mate)? else {
            return Ok(None);
        };
        let elements: Vec<MateElement> = sides.sides.iter().map(|(_, e)| e.clone()).collect();
        let compiled = compiled(mate, mate.alignment, mate.side, &elements, sides.lever)?;
        let mut unknowns: Vec<usize> = sides
            .sides
            .iter()
            .filter_map(|(m, _)| *m)
            .flat_map(|m| {
                let d = &system.derivations[m];
                d.seed.into_iter().chain(d.factors.iter().filter_map(|(c, _)| *c))
            })
            .collect();
        unknowns.sort_unstable();
        unknowns.dedup();
        Ok(Some(Prepared {
            mate: k,
            sides: sides
                .sides
                .into_iter()
                .map(|(member, element)| PreparedSide { member, element })
                .collect(),
            compiled,
            unknowns,
        }))
    }

    /// The sides of `mate` of the assembly `id`: per side the member it lies in and its element in the member's
    /// coordinates (the sides [`compile`] names for the kind), and the lever of the mate; none if a reference lies in
    /// a suppressed occurrence.
    ///
    /// # Errors
    /// [`MateError::Reference`] for a reference that does not resolve; [`MateError::SameOccurrence`] where every side
    /// lies in one member; [`MateError::Unsupported`] for an object that gives no element or an element its role does
    /// not take; [`MateError::SidesMixed`], [`MateError::NotAGroove`], [`MateError::NotPlanar`],
    /// [`MateError::NotAChain`], [`MateError::NotASlot`] for the further references of a side.
    fn sides(&self, id: DefinitionId, members: &[Member], mate: &Mate) -> Result<Option<Sides>, MateError> {
        let name = &mate.name;
        let mut found: Vec<FoundSide> = Vec::new();
        for (reference, reduce) in reductions(&mate.kind) {
            match self.side(id, members, reference, reduce) {
                Ok(side) => found.push(side),
                Err(AssemblyError::Suppressed { .. }) => return Ok(None),
                Err(error) => {
                    return Err(MateError::Reference {
                        mate: name.clone(),
                        error: Box::new(error),
                    });
                }
            }
        }
        let kind_of = |e: &Option<MateElement>| e.as_ref().map_or(ElementKind::Other, MateElement::kind);
        let unsupported = |a: &FoundSide, b: &FoundSide| MateError::Unsupported {
            mate: name.clone(),
            kind: mate.kind.code(),
            a: kind_of(&a.element),
            b: kind_of(&b.element),
        };
        if found.iter().all(|f| f.member == found[0].member) {
            return Err(MateError::SameOccurrence { mate: name.clone() });
        }
        if let Some(i) = found.iter().position(|f| f.element.is_none()) {
            let other = usize::from(i == 0);
            return Err(unsupported(&found[i.min(other)], &found[i.max(other)]));
        }
        let element = |f: &FoundSide| f.element.clone().expect("every side has an element, checked above");
        let lever = largest_exact(
            found.iter().filter_map(|f| f.lever),
            0.0,
            "the levers of the occurrences of a mate, half the diagonals of their boxes",
        );
        let mixed = |first: &FoundSide, further: &[FoundSide]| further.iter().any(|f| f.member != first.member);
        let sides: Vec<(Option<usize>, MateElement)> = match &mate.kind {
            MateKind::Lock { relative, .. } => {
                // The frame of B where the lock holds it, in the coordinates of A's occurrence: L⁻¹ of B's frame.
                let a = MateElement::whole()
                    .transformed(relative.inverse().motion())
                    .transformed(&found[0].inner);
                let b = MateElement::whole().transformed(&found[1].inner);
                vec![(found[0].member, a), (found[1].member, b)]
            }
            MateKind::Width { a2, .. } => {
                let (tab, groove) = match a2 {
                    Some(_) => (&found[..2], &found[2..]),
                    None => (&found[..1], &found[1..]),
                };
                if mixed(&tab[0], &tab[1..]) || mixed(&groove[0], &groove[1..]) {
                    return Err(MateError::SidesMixed { mate: name.clone() });
                }
                let not_a_groove = || MateError::NotAGroove { mate: name.clone() };
                let tab_element = match tab {
                    [one] => match one.element.as_ref().map(|e| &e.form) {
                        Some(ElementForm::Cylinder { .. }) => {
                            let e = element(one);
                            MateElement::new(ElementForm::Line, e.origin, e.axis, e.tolerance)
                        }
                        _ => return Err(unsupported(one, &groove[0])),
                    },
                    [first, second] => {
                        if [first, second]
                            .iter()
                            .any(|f| kind_of(&f.element) != ElementKind::Plane)
                        {
                            return Err(unsupported(first, second));
                        }
                        mid_plane(&element(first), &element(second), lever).ok_or_else(not_a_groove)?
                    }
                    _ => unreachable!("a tab has one face or two"),
                };
                if groove.iter().any(|f| kind_of(&f.element) != ElementKind::Plane) {
                    return Err(unsupported(&groove[0], &groove[1]));
                }
                let groove_element =
                    mid_plane(&element(&groove[0]), &element(&groove[1]), lever).ok_or_else(not_a_groove)?;
                vec![(tab[0].member, tab_element), (groove[0].member, groove_element)]
            }
            MateKind::ProfileCentre { .. } => {
                for f in &found[..2] {
                    if f.face && kind_of(&f.element) != ElementKind::Plane {
                        return Err(MateError::NotPlanar { mate: name.clone() });
                    }
                }
                vec![
                    (found[0].member, element(&found[0])),
                    (found[1].member, element(&found[1])),
                ]
            }
            MateKind::Path { .. } => {
                // A piece is a curve: a base object or the assembly's gives a plane, a line or a point.
                if let Some(f) = found[1..].iter().find(|f| kind_of(&f.element) != ElementKind::Curve) {
                    return Err(unsupported(&found[0], f));
                }
                if mixed(&found[1], &found[2..]) {
                    return Err(MateError::SidesMixed { mate: name.clone() });
                }
                let chain = path_chain(&found[1..], name).ok_or_else(|| MateError::NotAChain { mate: name.clone() })?;
                let path = MateElement::in_frame(ElementForm::Path { chain }, LINEAR_RESOLUTION);
                vec![(found[0].member, element(&found[0])), (found[1].member, path)]
            }
            MateKind::LinearCoupler {
                a_reference,
                b_reference,
                ..
            } => {
                // The reference occurrences follow a and b, each where it is given; the assembly where none.
                let (a_in, b_in) = match (a_reference, b_reference) {
                    (Some(_), Some(_)) => (found[2].member, found[3].member),
                    (Some(_), None) => (found[2].member, None),
                    (None, Some(_)) => (None, found[2].member),
                    (None, None) => (None, None),
                };
                // Where each lay in its reference occurrence when the solve started.
                let start = |f: &FoundSide, within: Option<usize>| {
                    let placed = match f.member {
                        Some(m) => element(f).transformed(members[m].pose.motion()),
                        None => element(f),
                    };
                    match within {
                        Some(m) => placed.transformed(members[m].pose.inverse().motion()),
                        None => placed,
                    }
                };
                vec![
                    (found[0].member, element(&found[0])),
                    (found[1].member, element(&found[1])),
                    (a_in, start(&found[0], a_in)),
                    (b_in, start(&found[1], b_in)),
                ]
            }
            MateKind::Hinge { .. } => {
                // A2 and A3 lie with A, B2 and B3 with B.
                let with = |first: usize, further: &[usize]| {
                    further
                        .iter()
                        .any(|&i| found.get(i).is_some_and(|f| f.member != found[first].member))
                };
                if with(0, &[2, 4]) || with(1, &[3, 5]) {
                    return Err(MateError::SidesMixed { mate: name.clone() });
                }
                found.iter().map(|f| (f.member, element(f))).collect()
            }
            MateKind::Slot { .. } => {
                if mixed(&found[1], &found[2..]) {
                    return Err(MateError::SidesMixed { mate: name.clone() });
                }
                let slot = MateElement::slot(&element(&found[1]), &element(&found[2]), lever)
                    .ok_or_else(|| MateError::NotASlot { mate: name.clone() })?;
                vec![(found[0].member, element(&found[0])), (found[1].member, slot)]
            }
            MateKind::Cam { .. } => {
                if let Some(f) = found[1..].iter().find(|f| kind_of(&f.element) != ElementKind::Surface) {
                    return Err(unsupported(&found[0], f));
                }
                if mixed(&found[1], &found[2..]) {
                    return Err(MateError::SidesMixed { mate: name.clone() });
                }
                let cam = MateElement::in_frame(
                    ElementForm::Surface {
                        faces: cam_faces(&found[1..]),
                    },
                    LINEAR_RESOLUTION,
                );
                vec![(found[0].member, element(&found[0])), (found[1].member, cam)]
            }
            MateKind::UniversalJoint { pins, .. } => {
                // A shaft's pin through the point of its axis, from the coordinates of its occurrence's definition.
                let pin = |f: &FoundSide, pin: Vec3| {
                    let shaft = element(f);
                    let along = f.inner.apply_direction(pin);
                    MateElement::new(ElementForm::Line, shaft.origin, along, shaft.tolerance)
                };
                if !has_axis(kind_of(&found[0].element)) || !has_axis(kind_of(&found[1].element)) {
                    return Err(unsupported(&found[0], &found[1]));
                }
                vec![
                    (found[0].member, pin(&found[0], pins[0])),
                    (found[1].member, pin(&found[1], pins[1])),
                ]
            }
            MateKind::Coincident { .. }
            | MateKind::Concentric { .. }
            | MateKind::Parallel { .. }
            | MateKind::Perpendicular { .. }
            | MateKind::Tangent { .. }
            | MateKind::Distance { .. }
            | MateKind::Angle { .. }
            | MateKind::Symmetric { .. }
            | MateKind::Gear { .. }
            | MateKind::RackPinion { .. }
            | MateKind::Screw { .. } => found.iter().map(|f| (f.member, element(f))).collect(),
        };
        Ok(Some(Sides {
            sides,
            lever,
            poses: [found[0].pose, found[1].pose],
            faces: [found[0].face, found[1].face],
        }))
    }

    /// Completes `mate` of the assembly `id` for its elements at the stored poses. A lock takes the relative
    /// pose of its occurrences. The alignment and the side, where they are not set and change the mate's equations,
    /// each become the one under which the mate is nearer to holding (the norm of its residuals, a limit's by how far
    /// its measure lies outside its range): the sign of the cosine of two directions, the side of the plane a signed
    /// distance lies on, outside or inside by the distance of two cores. Where both are equally near within the
    /// constraint resolution, the alignment is the kind's default ([`MateKind::default_alignment`]) and the side
    /// positive. A mate with a reference in a suppressed occurrence is left as it is.
    ///
    /// # Errors
    /// Those of [`AssemblyDocument::sides`] and of the case tables, as the solve reports them.
    ///
    /// # Preconditions
    /// `id` is an assembly of the document; the document is regenerated.
    ///
    /// # Cost
    /// The resolution of the references; four compilations and evaluations of the mate.
    pub(crate) fn complete_mate(&self, id: DefinitionId, mate: &mut Mate) -> Result<(), MateError> {
        let (members, _) = self.members(id);
        let Some(sides) = self.sides(id, &members, mate)? else {
            return Ok(());
        };
        if let MateKind::Lock { relative, .. } = &mut mate.kind {
            *relative = sides.poses[0].then(&sides.poses[1].inverse());
            return Ok(());
        }
        if let MateKind::UniversalJoint { a, b, pins } = &mut mate.kind {
            *pins = self.joint_pins(id, &members, [&*a, &*b], sides.lever, &mate.name)?;
            return Ok(());
        }
        let placed: Vec<MateElement> = sides
            .sides
            .iter()
            .map(|(member, element)| match member {
                Some(m) => element.transformed(members[*m].pose.motion()),
                None => element.clone(),
            })
            .collect();
        let elements: Vec<MateElement> = sides.sides.iter().map(|(_, e)| e.clone()).collect();
        // How the first choice compares with the second: nearer (`Less`), as near (`Within`) or farther.
        let compare = |first: &Compiled, second: &Compiled| {
            compare_with_tolerance(
                residual_norm(first, &placed),
                residual_norm(second, &placed),
                CONSTRAINT_RESOLUTION,
            )
        };
        // Where both choices are as near, the directions they pair decide, as for a parallel mate: the sign of their
        // cosine; perpendicular directions take the kind's default.
        let agreeing = |a: &MateElement, b: &MateElement, default: Alignment| match a.axis.side_within(
            b.axis,
            sides.lever,
            LINEAR_RESOLUTION,
        ) {
            Comparison::Greater => Alignment::Aligned,
            Comparison::Less => Alignment::AntiAligned,
            Comparison::Within => default,
        };
        if mate.alignment.is_none() {
            let aligned = compiled(mate, Some(Alignment::Aligned), mate.side, &elements, sides.lever)?;
            let anti = compiled(mate, Some(Alignment::AntiAligned), mate.side, &elements, sides.lever)?;
            if aligned != anti {
                let planes = placed[..2].iter().all(|e| matches!(e.form, ElementForm::Plane));
                let default = mate.kind.default_alignment(planes && sides.faces == [true, true]);
                mate.alignment = Some(match compare(&aligned, &anti) {
                    Comparison::Less => Alignment::Aligned,
                    Comparison::Greater => Alignment::AntiAligned,
                    Comparison::Within => agreeing(&placed[0], &placed[1], default),
                });
            }
        }
        if let MateKind::Hinge { planes: None, .. } = mate.kind {
            let with = |planes: Alignment| {
                let mut kind = mate.kind.clone();
                if let MateKind::Hinge { planes: p, .. } = &mut kind {
                    *p = Some(planes);
                }
                let trial = Mate { kind, ..mate.clone() };
                compiled(&trial, trial.alignment, trial.side, &elements, sides.lever)
            };
            let (aligned, anti) = (with(Alignment::Aligned)?, with(Alignment::AntiAligned)?);
            let chosen = match compare(&aligned, &anti) {
                Comparison::Less => Alignment::Aligned,
                Comparison::Greater => Alignment::AntiAligned,
                Comparison::Within => agreeing(&placed[2], &placed[3], Alignment::AntiAligned),
            };
            if let MateKind::Hinge { planes, .. } = &mut mate.kind {
                *planes = Some(chosen);
            }
        }
        if mate.side.is_none() {
            let positive = compiled(mate, mate.alignment, Some(Side::Positive), &elements, sides.lever)?;
            let negative = compiled(mate, mate.alignment, Some(Side::Negative), &elements, sides.lever)?;
            if positive != negative {
                mate.side = Some(match compare(&positive, &negative) {
                    Comparison::Less | Comparison::Within => Side::Positive,
                    Comparison::Greater => Side::Negative,
                });
            }
        }
        Ok(())
    }

    /// The pins of the cross of a universal joint between the shafts `shafts` of the assembly `id` where they lie at
    /// the stored poses: y_A across both shafts (d_A × d_B), y_B across B's shaft and y_A (d_B × y_A); where the
    /// shafts are parallel within the linear resolution over `lever`, y_A is the axis of A's definition least parallel
    /// to d_A, made perpendicular to it. Each in the coordinates of its occurrence's definition.
    ///
    /// # Errors
    /// [`MateError::Reference`] for a shaft that does not resolve; [`MateError::Unsupported`] for one without an axis.
    ///
    /// # Preconditions
    /// The shafts lie in no suppressed occurrence; `lever` > 0.
    fn joint_pins(
        &self,
        id: DefinitionId,
        members: &[Member],
        shafts: [&MateReference; 2],
        lever: f64,
        mate: &Name,
    ) -> Result<[Vec3; 2], MateError> {
        let mut found = Vec::with_capacity(2);
        for shaft in shafts {
            let side = self
                .side(id, members, shaft, Reduce::Element)
                .map_err(|error| MateError::Reference {
                    mate: mate.clone(),
                    error: Box::new(error),
                })?;
            found.push(side);
        }
        let axis = |f: &FoundSide| {
            let element = f.element.as_ref().filter(|e| has_axis(e.kind()))?;
            Some(
                f.member
                    .map_or(element.axis, |m| members[m].pose.motion().apply_direction(element.axis)),
            )
        };
        let (Some(da), Some(db)) = (axis(&found[0]), axis(&found[1])) else {
            let kind = |f: &FoundSide| f.element.as_ref().map_or(ElementKind::Other, MateElement::kind);
            return Err(MateError::Unsupported {
                mate: mate.clone(),
                kind: MateCode::UniversalJoint,
                a: kind(&found[0]),
                b: kind(&found[1]),
            });
        };
        let across = |v: Vec3, d: Vec3| (v - d * v.dot(d)).normalized().expect("a direction not along the axis");
        let ya = if da.is_parallel_within(db, lever, LINEAR_RESOLUTION) {
            let frame = found[0].pose.motion();
            let mut least = frame.apply_direction(Vec3::X);
            for e in [Vec3::Y, Vec3::Z].map(|e| frame.apply_direction(e)) {
                if compare_exact(
                    e.dot(da).abs(),
                    least.dot(da).abs(),
                    "the cosines of the axes of a frame with one direction, the least of which is taken, the first of \
                     equal",
                ) == Ordering::Less
                {
                    least = e;
                }
            }
            across(least, da)
        } else {
            across(da.cross(db), da)
        };
        let yb = across(db.cross(ya), db);
        Ok([
            found[0].pose.inverse().motion().apply_direction(ya),
            found[1].pose.inverse().motion().apply_direction(yb),
        ])
    }

    /// A side of a mate as its reference resolves in the assembly `id`, reduced as `reduce` says.
    ///
    /// # Errors
    /// [`AssemblyError::Suppressed`] for a reference in a suppressed occurrence; the errors of walking its path and
    /// of resolving its object; [`AssemblyError::Measure`] where the area of a profile does not converge.
    fn side(
        &self,
        id: DefinitionId,
        members: &[Member],
        reference: &MateReference,
        reduce: Reduce,
    ) -> Result<FoundSide, AssemblyError> {
        let path = match reference {
            MateReference::Assembly(base) => {
                return Ok(FoundSide {
                    member: None,
                    element: Some(MateElement::of_base(*base)),
                    lever: None,
                    inner: Transform::IDENTITY,
                    pose: Pose::IDENTITY,
                    face: false,
                });
            }
            MateReference::Base { path, .. } => path,
            MateReference::On(on) => &on.path,
        };
        let (definition, pose) = self.walk(id, path, First::Member)?;
        let member = members
            .iter()
            .position(|m| m.name == *path.first())
            .expect("a path that walks starts at a member");
        // From the occurrence's definition into the member's coordinates: the pose less the member's own.
        let inner = pose.motion().then(members[member].pose.inverse().motion());
        let (_, lever) = lever_of(&self.occurrence_box(definition, &Transform::IDENTITY));
        let (element, face) = match reference {
            MateReference::Assembly(_) => unreachable!("handled above"),
            MateReference::Base { .. } if reduce == Reduce::Whole => (Some(MateElement::whole()), false),
            MateReference::Base { base, .. } => (Some(MateElement::of_base(*base)), false),
            MateReference::On(on) => match (&on.reference, reduce) {
                (_, Reduce::Whole) | (None, _) => (Some(MateElement::whole()), false),
                (Some(r), reduce) => {
                    let state = self
                        .state(definition)
                        .ok_or_else(|| AssemblyError::NotAPart { path: path.clone() })?;
                    let error = |error| AssemblyError::Reference {
                        path: path.clone(),
                        error,
                    };
                    let resolution = r.resolve(state, Need::One).map_err(error)?;
                    let located = *resolution.hits.first().expect("a resolution of one object has a hit");
                    let lost = |_| AssemblyError::Reference {
                        path: path.clone(),
                        error: pm_features::ReferenceError::Lost,
                    };
                    let element = match reduce {
                        Reduce::Face => MateElement::face_of(state, located),
                        Reduce::Piece => MateElement::piece_of(state, located)
                            .map_err(lost)?
                            .map(|(curve, t0, t1)| MateElement::of_free_curve(curve, t0, t1, LINEAR_RESOLUTION)),
                        Reduce::Element | Reduce::Profile => MateElement::of_located(state, located).map_err(lost)?,
                        Reduce::Whole => unreachable!("an occurrence as a whole is handled above"),
                    };
                    let element = match (reduce, located, element) {
                        (Reduce::Profile, Located::Face(f), Some(mut plane)) if plane.kind() == ElementKind::Plane => {
                            let centre = MateElement::profile_centre(state, f).map_err(|_| AssemblyError::Measure {
                                definition,
                                error: MeasureError::Area,
                            })?;
                            if let Some(centre) = centre {
                                // The point of the plane moved to the centre of the profile, which lies in it.
                                plane.origin = centre;
                            }
                            Some(plane)
                        }
                        (_, _, element) => element,
                    };
                    (element, matches!(located, Located::Face(_)))
                }
            },
        };
        Ok(FoundSide {
            member: Some(member),
            element: element.map(|e| e.transformed(&inner)),
            lever: Some(lever),
            inner,
            pose,
            face,
        })
    }

    /// The anchor of the request in the unknowns.
    fn anchor_of(&self, system: &System, anchor: &Anchor<'_>) -> Option<Anchored> {
        let unknown = |name: &Name| system.names.iter().position(|n| n == name);
        match *anchor {
            Anchor::Stored => None,
            Anchor::Pose { component, pose } => unknown(component).map(|u| Anchored {
                component: u,
                target: AnchorTarget::Pose(system.unknowns[u].unknowns_of(&pose)),
            }),
            Anchor::Grab {
                component,
                grab,
                target,
            } => unknown(component).map(|u| Anchored {
                component: u,
                target: AnchorTarget::Grab { grab, target },
            }),
        }
    }
}

/// The centre and the lever of a box of a definition: its centre and half its diagonal; the origin and
/// [`EMPTY_LEVER`] for an empty box.
fn lever_of(bounds: &pm_numerics::Box3) -> (Vec3, f64) {
    if bounds.is_empty() {
        return (Vec3::ZERO, EMPTY_LEVER);
    }
    let half = bounds.diagonal() / 2.0;
    match classify(half, pm_numerics::LINEAR_RESOLUTION) {
        Comparison::Greater => (bounds.center(), half),
        Comparison::Within | Comparison::Less => (bounds.center(), EMPTY_LEVER),
    }
}

/// The sides of a mate: per side the member it lies in (none for the assembly) and its element in the member's
/// coordinates, and the lever of the mate.
struct Sides {
    sides: Vec<(Option<usize>, MateElement)>,
    lever: f64,
    /// The poses of the occurrences of the first two references in the assembly; the identity for the assembly.
    poses: [Pose; 2],
    /// Per first two references whether its object is a face.
    faces: [bool; 2],
}

/// How a reference is reduced to the element of its side.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Reduce {
    /// To its element ([`MateElement::of_located`]).
    Element,
    /// To the frame of its occurrence: a side of a lock, the reference occurrence of a linear coupler.
    Whole,
    /// To its profile: a planar face to its plane through the centre of its profile, any other object to its element.
    Profile,
    /// To its curve over its range, as a free curve: a piece of a path.
    Piece,
    /// To its surface over the box of its parameters whatever its shape: a face of a cam.
    Face,
}

/// The references of a mate of `kind` in the order of [`MateKind::references`], each with how it is reduced.
fn reductions(kind: &MateKind) -> Vec<(&MateReference, Reduce)> {
    let references = kind.references();
    let reduce = |i: usize| match kind {
        MateKind::Lock { .. } => Reduce::Whole,
        MateKind::ProfileCentre { .. } => Reduce::Profile,
        MateKind::Path { .. } if i > 0 => Reduce::Piece,
        MateKind::LinearCoupler { .. } if i > 1 => Reduce::Whole,
        MateKind::Cam { .. } if i > 0 => Reduce::Face,
        _ => Reduce::Element,
    };
    references
        .into_iter()
        .enumerate()
        .map(|(i, r)| (r, reduce(i)))
        .collect()
}

/// The plane half-way between the planes `first` and `second` (of a groove or a tab): the points as far from both,
/// with the normal n₁ − n₂ of their normals (each out of the material), so that it lies in the middle of parallel
/// planes facing each other or away from each other and bisects planes at an angle. None where the normals agree
/// within the linear resolution over `lever`: the planes face the same way and bound no gap.
fn mid_plane(first: &MateElement, second: &MateElement, lever: f64) -> Option<MateElement> {
    let normal = first.axis - second.axis;
    let length = normal.length();
    match classify(length * lever, LINEAR_RESOLUTION) {
        Comparison::Greater => {}
        Comparison::Within | Comparison::Less => return None,
    }
    let m = normal * (1.0 / length);
    // m · x = h on the plane; its point nearest the middle of the two points of the faces.
    let h = (first.axis.dot(first.origin) - second.axis.dot(second.origin)) / length;
    let middle = (first.origin + second.origin) * 0.5;
    let origin = middle + m * (h - m.dot(middle));
    let tolerance = larger_exact(
        first.tolerance,
        second.tolerance,
        "the tolerances of two faces, the larger of which bounds a plane derived from both",
    );
    Some(MateElement::new(ElementForm::Plane, origin, m, tolerance))
}

/// The chain of the pieces of a path, each a free curve of its side in the member's coordinates: a piece alone, closed
/// where its ends meet within the linear resolution; several joined where their ends meet ([`SketchPath::joined`]).
/// None where they form no chain.
fn path_chain(pieces: &[FoundSide], mate: &Name) -> Option<CurveChain> {
    let chain_of = |f: &FoundSide| {
        let element = f
            .element
            .as_ref()
            .expect("every side has an element, checked by the caller");
        let ElementForm::Curve { chain } = &element.form else {
            unreachable!("a piece of a path is reduced to its curve")
        };
        let frame = Transform::new(
            Mat3::from_columns(element.across[0], element.across[1], element.axis),
            element.origin,
        );
        chain.transformed(&frame)
    };
    if let [one] = pieces {
        return Some(chain_of(one));
    }
    let paths: Vec<SketchPath> = pieces
        .iter()
        .map(|f| SketchPath::of_chain(chain_of(f), vec![mate.clone()], vec![None]))
        .collect();
    SketchPath::joined(&paths, LINEAR_RESOLUTION)
        .ok()
        .map(|path| path.chain)
}

/// The faces of a cam, each a chain of its one face of its side in the member's coordinates, as one chain.
fn cam_faces(faces: &[FoundSide]) -> FaceChain {
    let faces = faces
        .iter()
        .flat_map(|f| {
            let element = f
                .element
                .as_ref()
                .expect("every side has an element, checked by the caller");
            let ElementForm::Surface { faces } = &element.form else {
                unreachable!("a face of a cam is reduced to its surface")
            };
            let frame = Transform::new(
                Mat3::from_columns(element.across[0], element.across[1], element.axis),
                element.origin,
            );
            faces.transformed(&frame).faces().to_vec()
        })
        .collect();
    FaceChain::new(faces)
}

/// A side of a mate as its reference resolves.
struct FoundSide {
    /// The member it lies in; none for the assembly.
    member: Option<usize>,
    /// Its element in the member's coordinates; none for an object that gives no element.
    element: Option<MateElement>,
    /// The lever of its occurrence; none for the assembly.
    lever: Option<f64>,
    /// The motion from the coordinates of its occurrence's definition into the member's.
    inner: Transform,
    /// The pose of its occurrence in the assembly; the identity for the assembly.
    pose: Pose,
    /// Whether its object is a face.
    face: bool,
}

/// The terms of `mate` between the elements of its sides `sides` with `alignment` and `side`.
///
/// # Errors
/// The errors of the case tables as the solve reports them.
fn compiled(
    mate: &Mate,
    alignment: Option<Alignment>,
    side: Option<Side>,
    sides: &[MateElement],
    lever: f64,
) -> Result<Compiled, MateError> {
    compile(&mate.kind, alignment, side, mate.limits, sides, lever).map_err(|error| match error {
        CompileError::Unsupported(ka, kb) => MateError::Unsupported {
            mate: mate.name.clone(),
            kind: mate.kind.code(),
            a: ka,
            b: kb,
        },
        CompileError::RadiiDiffer(ra, rb) => MateError::RadiiDiffer {
            mate: mate.name.clone(),
            ra,
            rb,
        },
        CompileError::AngleOutOfRange(value) => MateError::Parameter {
            mate: mate.name.clone(),
            error: MateParameterError::AngleOutOfRange { value },
        },
    })
}

/// The element of the operand `operand` of the placed sides `placed`: the side, or its mirror image in the plane of
/// another side.
fn operand_element(placed: &[MateElement], operand: Operand) -> MateElement {
    match operand.mirror {
        None => placed[operand.side].clone(),
        Some(m) => placed[operand.side].mirrored(&reflection_in(&placed[m])),
    }
}

/// The reflection in the plane of the element `plane`: through its point, across its axis.
fn reflection_in(plane: &MateElement) -> Transform {
    Transform::from_reflection(plane.origin, plane.axis)
}

/// The norm of the residuals of `compiled` between the placed sides `placed`: of its equations, and of its limits by
/// how far their measures lie outside their ranges.
///
/// # Cost
/// O(terms); a foot its starts ([`starts`]), followed from the nearest.
fn residual_norm(compiled: &Compiled, placed: &[MateElement]) -> f64 {
    let mut compiled = compiled.clone();
    let mut feet = Feet::default();
    let lever = compiled.lever;
    assign_feet(&mut feet, &mut compiled, placed, lever);
    let mut squares = 0.0;
    for term in &compiled.terms {
        let scale = if term.is_angular() { compiled.lever } else { 1.0 };
        let (value, range) = match term.hold {
            Hold::At(value) => (value, None),
            Hold::Within(min, max) => (0.0, Some((min * scale, max * scale))),
        };
        let mut sum = 0.0;
        let parts = std::iter::once((1.0, term.part, value)).chain(term.coupled.map(|(f, part)| (f, part, 0.0)));
        for (factor, part, value) in parts {
            let (first, second) = (
                operand_element(placed, part.first),
                operand_element(placed, part.second),
            );
            evaluate(
                part.measure,
                &first,
                &second,
                compiled.lever,
                value,
                &mut feet,
                &mut |r, _, _| match term.coupled {
                    Some(_) => sum += factor * r,
                    None => {
                        // A limit's measure counts by how far it lies outside its range.
                        let r = match range {
                            None => r,
                            Some((min, max)) => match (
                                compare_with_tolerance(r, min, CONSTRAINT_RESOLUTION),
                                compare_with_tolerance(r, max, CONSTRAINT_RESOLUTION),
                            ) {
                                (Comparison::Less, _) => min - r,
                                (_, Comparison::Greater) => r - max,
                                (Comparison::Within | Comparison::Greater, Comparison::Within | Comparison::Less) => {
                                    0.0
                                }
                            },
                        };
                        squares += r * r;
                    }
                },
            );
        }
        if term.coupled.is_some() {
            squares += sum * sum;
        }
    }
    pm_numerics::sqrt(squares)
}

/// Where a foot of a mate may start: the slot of the foot, the side of its target, and the starts the poses the solve
/// starts from give it ([`starts`]).
#[derive(Clone, Debug)]
pub(crate) struct FootStart {
    /// The slot of the foot.
    slot: usize,
    /// The side of the target.
    side: usize,
    /// The places the foot may start from, the nearest first; the failure instead.
    starts: Result<Vec<Place>, FootFailure>,
}

/// The target of feet the element `element` is: its chain of curves or of faces.
///
/// # Preconditions
/// The element is a path, a free curve or faces.
fn target_of(element: &MateElement) -> Target<'_> {
    match &element.form {
        ElementForm::Path { chain } | ElementForm::Curve { chain } => Target::Curves(chain),
        ElementForm::Surface { faces } => Target::Faces(faces),
        _ => unreachable!("a foot is followed on a path, a free curve or faces"),
    }
}

/// Starts the terms of `compiled` at the placed sides `placed`: their turns and travels from there
/// ([`Measure::started`]), and their feet: one per side of a target, shared by the terms on it, as a new slot of
/// `feet`, at the nearest place its follower (the first operand of the first such term) has on the target there
/// ([`starts`]).
///
/// # Returns
/// Per new foot where it may start.
///
/// # Cost
/// Per target the search of its starts.
pub(crate) fn assign_feet(
    feet: &mut Feet,
    compiled: &mut Compiled,
    placed: &[MateElement],
    lever: f64,
) -> Vec<FootStart> {
    let mut slots: Vec<(usize, usize)> = Vec::new();
    let mut found = Vec::new();
    for term in &mut compiled.terms {
        // The turns and travels of a coupling from where its sides lie at the start.
        let start = |part: &mut Part| {
            let (first, second) = (
                operand_element(placed, part.first),
                operand_element(placed, part.second),
            );
            part.measure = part.measure.started(&first, &second, lever);
        };
        start(&mut term.part);
        if let Some((_, coupled)) = &mut term.coupled {
            start(coupled);
        }
        let (first, second) = (term.part.first, term.part.second);
        let (foot, follows) = match &mut term.part.measure {
            Measure::Surface { foot, follows } => (foot, *follows),
            Measure::Path { foot } | Measure::PathLength { foot, .. } | Measure::PathDepth { foot } => {
                (foot, Follows::Point)
            }
            _ => continue,
        };
        if let Some(&(_, slot)) = slots.iter().find(|(side, _)| *side == second.side) {
            *foot = slot;
            continue;
        }
        let target_element = &placed[second.side];
        let target = target_of(target_element);
        let follower_element = operand_element(placed, first);
        let origin = target_element.to_frame(follower_element.origin);
        let follower = match follows {
            Follows::Point => Follower::Point(origin),
            Follows::Line => Follower::Line {
                origin,
                direction: target_element.direction_to_frame(follower_element.axis),
            },
        };
        let offered = starts(target, follower, lever);
        // Without an isolated start the foot is the nearest place, for the check of a mate that moves nothing.
        let start = offered.found.as_ref().map_or(offered.nearest, |f| f[0]);
        let at = Foot::at(target, start);
        let starts = if at.is_lost() {
            Err(FootFailure::Lost)
        } else {
            offered.found
        };
        let slot = feet.push(at);
        slots.push((second.side, slot));
        found.push(FootStart {
            slot,
            side: second.side,
            starts,
        });
        *foot = slot;
    }
    found
}

/// The anchor of a solve in the unknowns.
#[derive(Clone, Copy, Debug)]
struct Anchored {
    /// The free component it acts on.
    component: usize,
    /// What it holds.
    target: AnchorTarget,
}

/// What an anchor holds.
#[derive(Clone, Copy, Debug)]
enum AnchorTarget {
    /// The six unknowns of the component at these values.
    Pose([f64; RIGID]),
    /// The point `grab` of the component's definition at `target`.
    Grab {
        /// In the coordinates of the definition.
        grab: Vec3,
        /// In the coordinates of the assembly.
        target: Vec3,
    },
}

/// A block of the solve: free components linked through mates, and the mates on them.
#[derive(Clone, Debug)]
struct Block {
    /// The unknowns, ascending.
    unknowns: Vec<usize>,
    /// The prepared mates, in their order.
    mates: Vec<usize>,
}

/// What the solve of a block gives.
struct Outcome {
    /// The unknowns of the block and per component its degrees of freedom; none if the block keeps its poses.
    solution: Option<(Vec<f64>, Vec<usize>)>,
    /// The weighted motion of the solution from the anchor, √(Σ wⱼ·(xⱼ − aⱼ)²) over every unknown of the block; 0
    /// without a solution.
    motion: f64,
    /// The states of its mates, by their index in the request.
    statuses: Vec<(usize, MateStatus)>,
    /// Why it did not solve.
    errors: Vec<MateError>,
}

impl System {
    /// Gives every term on a free surface its foot, every term on a free curve its prepared curve and every mate on a
    /// path its foot, at the first place it may start from at the stored poses.
    fn assign_feet(&mut self) {
        for (p, prepared) in self.prepared.iter_mut().enumerate() {
            let placed: Vec<MateElement> = prepared
                .sides
                .iter()
                .map(|side| place_side(side, &self.derivations, &self.moved).0)
                .collect();
            let lever = prepared.compiled.lever;
            for start in assign_feet(&mut self.feet, &mut prepared.compiled, &placed, lever) {
                self.foot_starts.push((p, start));
            }
        }
    }

    /// The blocks: the components linked through mates, in the order of their first component, each with its mates;
    /// the mates without unknowns as a block without components first. The anchored component is a block even
    /// without mates.
    fn blocks(&self, anchored: Option<usize>) -> Vec<Block> {
        let n = self.unknowns.len();
        let mut sets = DisjointSets::new(n);
        for prepared in &self.prepared {
            for pair in prepared.unknowns.windows(2) {
                sets.union(pair[0], pair[1]);
            }
        }
        let empty = || Block {
            unknowns: Vec::new(),
            mates: Vec::new(),
        };
        let mut by_root: BTreeMap<usize, Block> = BTreeMap::new();
        let mut known = empty();
        for (p, prepared) in self.prepared.iter().enumerate() {
            match prepared.unknowns.first() {
                Some(&u) => by_root.entry(sets.find(u)).or_insert_with(empty).mates.push(p),
                None => known.mates.push(p),
            }
        }
        if let Some(u) = anchored {
            by_root.entry(sets.find(u)).or_insert_with(empty);
        }
        for u in 0..n {
            if let Some(block) = by_root.get_mut(&sets.find(u)) {
                block.unknowns.push(u);
            }
        }
        let mut blocks: Vec<Block> = by_root.into_values().collect();
        blocks.sort_by_key(|b| b.unknowns.first().copied());
        std::iter::once(known)
            .filter(|b| !b.mates.is_empty())
            .chain(blocks)
            .collect()
    }

    /// The states of mates without unknowns: they hold, or are in conflict where a row or a limit does not hold.
    fn check_known(
        &mut self,
        block: &Block,
        request: &[Mate],
        statuses: &mut [MateStatus],
        errors: &mut Vec<MateError>,
    ) {
        for &p in &block.mates {
            let k = self.prepared[p].mate;
            if let Some((_, error)) = self.foot_failure(&[p], request) {
                statuses[k] = MateStatus::Unsolved;
                errors.push(error);
                continue;
            }
            let single = Block {
                unknowns: Vec::new(),
                mates: vec![p],
            };
            let limits = self.limits_of(&single.mates);
            let active = self.initial_limits(&single, &limits, &Vector::zeros(0));
            let rows = self.rows_of(&single.mates, &active);
            // Every start of its feet is a branch of the motion 0: the mate holds where it holds on one of them.
            let (feet, combinations) = self.feet_of(&single.mates);
            let mut nearest: Option<f64> = None;
            for combination in 0..combinations {
                self.start_feet(&feet, combination);
                let evaluated = self.evaluate_block(&single, &rows, None, &Vector::zeros(0));
                if self.lost_foot(&single.mates).is_some() {
                    continue;
                }
                let largest = evaluated.residuals.max_abs();
                nearest = Some(match nearest {
                    None => largest,
                    Some(n) => smaller_exact(
                        n,
                        largest,
                        "the residuals of one mate from the starts of its feet, the least of which it has",
                    ),
                });
            }
            match nearest {
                None => {
                    statuses[k] = MateStatus::Unsolved;
                    errors.push(MateError::FootLost {
                        mate: request[k].name.clone(),
                    });
                }
                Some(largest) => match classify(largest, CONSTRAINT_RESOLUTION) {
                    Comparison::Greater => {
                        statuses[k] = MateStatus::Conflict;
                        errors.push(MateError::Conflict {
                            mates: vec![request[k].name.clone()],
                            residual: largest,
                        });
                    }
                    Comparison::Within | Comparison::Less => {}
                },
            }
        }
    }

    /// The row terms of the prepared mates `mates`: their equations and the limits active in `active` (in the order
    /// of the limit terms of the mates, [`System::limits_of`]).
    fn rows_of(&self, mates: &[usize], active: &[Active]) -> Vec<RowTerm> {
        let mut rows = Vec::new();
        let mut limit = 0;
        for &p in mates {
            for (t, term) in self.prepared[p].compiled.terms.iter().enumerate() {
                let value = match term.hold {
                    Hold::At(value) => Some(value),
                    Hold::Within(min, max) => {
                        let state = active[limit];
                        limit += 1;
                        match state {
                            Active::No => None,
                            Active::Min => Some(min),
                            Active::Max => Some(max),
                        }
                    }
                };
                if let Some(value) = value {
                    rows.push(RowTerm {
                        prepared: p,
                        term: t,
                        value,
                    });
                }
            }
        }
        rows
    }

    /// The limit terms of the prepared mates `mates`, in their order: the prepared mate and the term.
    fn limits_of(&self, mates: &[usize]) -> Vec<(usize, usize)> {
        mates
            .iter()
            .flat_map(|&p| {
                self.prepared[p]
                    .compiled
                    .terms
                    .iter()
                    .enumerate()
                    .filter(|(_, t)| matches!(t.hold, Hold::Within(..)))
                    .map(move |(t, _)| (p, t))
            })
            .collect()
    }

    /// Moves the components of `block` to the unknowns `x` (six per component, in the order of the block).
    fn move_block(&mut self, block: &Block, x: &Vector) {
        for (i, &u) in block.unknowns.iter().enumerate() {
            self.moved[u] = self.unknowns[u].at(&x.values()[RIGID * i..RIGID * (i + 1)]);
        }
    }

    /// The residuals and the Jacobian of the rows `rows` of the block `block` at its unknowns `x` (six per component,
    /// then three for a grabbed point), with the rows of the anchor's grab after the rows of the mates.
    ///
    /// # Cost
    /// O(rows) evaluations of terms and members; the residuals and the Jacobian allocated, nothing else.
    fn evaluate_block(&mut self, block: &Block, rows: &[RowTerm], anchor: Option<&Anchored>, x: &Vector) -> Evaluated {
        self.move_block(block, x);
        let grab = match anchor {
            Some(&Anchored {
                component,
                target: AnchorTarget::Grab { grab, .. },
            }) => Some((component, grab)),
            _ => None,
        };
        let count: usize = rows
            .iter()
            .map(|r| self.prepared[r.prepared].compiled.terms[r.term].rows())
            .sum();
        let m = count + if grab.is_some() { 3 } else { 0 };
        let columns = x.len();
        let mut residuals = Vector::zeros(m);
        let mut jacobian = Matrix::zeros(m, columns);
        let System {
            unknowns,
            derivations,
            prepared,
            feet,
            moved,
            column,
            ..
        } = self;
        let mut row = 0;
        for term_row in rows {
            let mate = &prepared[term_row.prepared];
            let term: Term = mate.compiled.terms[term_row.term];
            let lever = mate.compiled.lever;
            let first = place_operand(&mate.sides, term.part.first, derivations, moved);
            let second = place_operand(&mate.sides, term.part.second, derivations, moved);
            match term.coupled {
                None => evaluate(
                    term.part.measure,
                    &first.element,
                    &second.element,
                    lever,
                    term_row.value,
                    feet,
                    &mut |r, cf, cs| {
                        residuals[row] = r;
                        add_covector(&mut jacobian, row, cf, &first.dependences, moved, column);
                        add_covector(&mut jacobian, row, cs, &second.dependences, moved, column);
                        row += 1;
                    },
                ),
                Some((factor, part)) => {
                    let third = place_operand(&mate.sides, part.first, derivations, moved);
                    let fourth = place_operand(&mate.sides, part.second, derivations, moved);
                    let mut sum = 0.0;
                    let pairs = [
                        (&first, &second, term.part.measure, term_row.value, 1.0),
                        (&third, &fourth, part.measure, 0.0, factor),
                    ];
                    for (one, other, measure, value, scale) in pairs {
                        evaluate(
                            measure,
                            &one.element,
                            &other.element,
                            lever,
                            value,
                            feet,
                            &mut |r, cf, cs| {
                                sum += scale * r;
                                add_covector(&mut jacobian, row, cf.scaled(scale), &one.dependences, moved, column);
                                add_covector(&mut jacobian, row, cs.scaled(scale), &other.dependences, moved, column);
                            },
                        );
                    }
                    residuals[row] = sum;
                    row += 1;
                }
            }
        }
        if let Some((component, grab)) = grab {
            // q − P(x)·grab = 0, q the last three unknowns.
            let point = unknowns[component]
                .stored
                .motion()
                .then(&moved[component].change)
                .apply_point(grab);
            let c = column[component].expect("the anchored component is in its block");
            for (k, e) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                residuals[count + k] = x[columns - 3 + k] - point.dot(e);
                jacobian[(count + k, columns - 3 + k)] = 1.0;
                let mut covector = Covector::default();
                covector.add_point(point, -e);
                let mut gradient = [0.0; RIGID];
                moved[component].add_gradient(covector, &mut gradient);
                for (j, g) in gradient.iter().enumerate() {
                    jacobian[(count + k, c + j)] += g;
                }
            }
        }
        Evaluated { residuals, jacobian }
    }

    /// Solves the block `block`: the active set of its limits around the least-motion solve, then the analysis. Where
    /// a foot may start from several places, the block is solved from each combination of them, and the
    /// solution of least motion is taken; two of equal motion within the constraint resolution at poses that differ
    /// beyond it leave the start undecided ([`MateError::FootAmbiguous`]).
    ///
    /// # Cost
    /// A solve per combination of the starts of its feet, one where every foot has one start.
    fn solve_block(&mut self, block: &Block, anchor: Option<&Anchored>, request: &[Mate]) -> Outcome {
        for (i, &u) in block.unknowns.iter().enumerate() {
            self.column[u] = Some(RIGID * i);
        }
        let outcome = self.solve_branches(block, anchor, request);
        for &u in &block.unknowns {
            self.column[u] = None;
            self.moved[u] = self.unknowns[u].at(&[0.0; RIGID]);
        }
        outcome
    }

    /// The first foot of the prepared mates `mates` that has no start: its prepared mate and the error;
    /// none where each has one.
    fn foot_failure(&self, mates: &[usize], request: &[Mate]) -> Option<(usize, MateError)> {
        self.foot_starts
            .iter()
            .filter(|(p, _)| mates.contains(p))
            .find_map(|(p, start)| {
                let mate = request[self.prepared[*p].mate].name.clone();
                match start.starts {
                    Ok(_) => None,
                    Err(FootFailure::Ambiguous) => Some((*p, MateError::FootAmbiguous { mate })),
                    Err(FootFailure::Lost) => Some((*p, MateError::FootLost { mate })),
                }
            })
    }

    /// The outcome of a block that keeps its poses because of `error`: every mate of it unsolved.
    fn kept(&self, block: &Block, error: MateError) -> Outcome {
        Outcome {
            solution: None,
            motion: 0.0,
            statuses: block
                .mates
                .iter()
                .map(|&q| (self.prepared[q].mate, MateStatus::Unsolved))
                .collect(),
            errors: vec![error],
        }
    }

    /// The feet of the prepared mates `mates` and the number of combinations of their starts.
    ///
    /// # Preconditions
    /// Every foot of `mates` has a start ([`System::foot_failure`] none).
    fn feet_of(&self, mates: &[usize]) -> (Vec<usize>, usize) {
        let feet: Vec<usize> = (0..self.foot_starts.len())
            .filter(|&i| mates.contains(&self.foot_starts[i].0))
            .collect();
        let combinations = feet.iter().map(|&i| self.starts_of(i).len()).product();
        (feet, combinations)
    }

    /// The starts of the foot `i` of the path starts.
    fn starts_of(&self, i: usize) -> &[Place] {
        self.foot_starts[i]
            .1
            .starts
            .as_ref()
            .expect("a foot without a start ends its block before its starts are asked")
    }

    /// Sets every foot `feet` (indices of the path starts) to its start in the combination `combination`: the start of
    /// the first foot is its last digit, counted in the number of its starts, and so on.
    fn start_feet(&mut self, feet: &[usize], combination: usize) {
        let mut rest = combination;
        for &i in feet {
            let starts = self.starts_of(i);
            let start = starts[rest % starts.len()];
            rest /= starts.len();
            let (p, FootStart { slot, side, .. }) = self.foot_starts[i];
            let foot = Foot::at(target_of(&self.prepared[p].sides[side].element), start);
            self.feet.set(slot, foot);
        }
    }

    /// The first prepared mate of `mates` whose foot was lost during the last evaluation.
    fn lost_foot(&self, mates: &[usize]) -> Option<usize> {
        self.foot_starts
            .iter()
            .find(|(p, start)| mates.contains(p) && self.feet.get(start.slot).is_lost())
            .map(|(p, _)| *p)
    }

    /// [`System::solve_block`] with the columns of the block set: solved from each combination of the starts of its
    /// feet. A combination that loses a foot or gives no solution is no branch; of the others the one of
    /// least weighted motion is taken.
    fn solve_branches(&mut self, block: &Block, anchor: Option<&Anchored>, request: &[Mate]) -> Outcome {
        if let Some((_, error)) = self.foot_failure(&block.mates, request) {
            return self.kept(block, error);
        }
        let (feet, combinations) = self.feet_of(&block.mates);
        let mut best: Option<Outcome> = None;
        let mut failed: Option<Outcome> = None;
        let mut lost: Option<usize> = None;
        let mut tie = false;
        for combination in 0..combinations {
            self.start_feet(&feet, combination);
            let outcome = self.solve_columns(block, anchor, request);
            if let Some(p) = self.lost_foot(&block.mates) {
                lost.get_or_insert(p);
                continue;
            }
            let Some(held) = &best else {
                match outcome.solution {
                    Some(_) => best = Some(outcome),
                    None => {
                        failed.get_or_insert(outcome);
                    }
                }
                continue;
            };
            let (Some((x, _)), Some((y, _))) = (&outcome.solution, &held.solution) else {
                continue;
            };
            match compare_with_tolerance(outcome.motion, held.motion, CONSTRAINT_RESOLUTION) {
                Comparison::Less => {
                    best = Some(outcome);
                    tie = false;
                }
                Comparison::Within => {
                    let apart = largest_exact(
                        x.iter().zip(y).map(|(a, b)| (a - b).abs()),
                        0.0,
                        "the differences of the unknowns of two solutions, the largest of which says whether their \
                         poses differ",
                    );
                    match classify(apart, CONSTRAINT_RESOLUTION) {
                        Comparison::Greater => tie = true,
                        Comparison::Within | Comparison::Less => {}
                    }
                }
                Comparison::Greater => {}
            }
        }
        let name = |p: usize| request[self.prepared[p].mate].name.clone();
        match (best, lost, failed) {
            (Some(_), _, _) if tie => {
                let p = self.foot_starts[feet[0]].0;
                self.kept(block, MateError::FootAmbiguous { mate: name(p) })
            }
            (Some(outcome), _, _) => outcome,
            (None, Some(p), _) => self.kept(block, MateError::FootLost { mate: name(p) }),
            (None, None, Some(outcome)) => outcome,
            (None, None, None) => unreachable!("a block is solved from one combination of starts at least"),
        }
    }

    /// [`System::solve_block`] with the columns of the block set.
    fn solve_columns(&mut self, block: &Block, anchor: Option<&Anchored>, request: &[Mate]) -> Outcome {
        let anchor = anchor.filter(|a| block.unknowns.contains(&a.component));
        let grab = matches!(
            anchor,
            Some(Anchored {
                target: AnchorTarget::Grab { .. },
                ..
            })
        );
        let components = RIGID * block.unknowns.len();
        let n = components + if grab { 3 } else { 0 };
        let (start, target, weights) = self.start_of(block, anchor, n);
        if block.mates.is_empty() && !grab {
            // A component anchored at a pose without mates: it goes there.
            return Outcome {
                solution: Some((target.values().to_vec(), vec![RIGID; block.unknowns.len()])),
                motion: 0.0,
                statuses: Vec::new(),
                errors: Vec::new(),
            };
        }
        let limits = self.limits_of(&block.mates);
        let mut active = self.initial_limits(block, &limits, &start);
        let mut seen = vec![active.clone()];
        let rounds = 2 * limits.len() + 1;
        for _ in 0..rounds {
            let rows = self.rows_of(&block.mates, &active);
            let (x, evaluated, converged) = self.least_motion(block, &rows, anchor, &start, &target, &weights);
            let row_mates = self.row_mates(&rows);
            // The rows of the mates and the columns of the components: what the analysis reads.
            let mate_rows: Vec<usize> = (0..row_mates.len()).collect();
            let component_columns: Vec<usize> = (0..components).collect();
            let jacobian = evaluated.jacobian.submatrix(&mate_rows, &component_columns);
            let residuals = Vector::from_values(evaluated.residuals.values()[..row_mates.len()].to_vec());
            if !converged {
                return self.failed(block, &row_mates, &jacobian, &residuals, request);
            }
            let next = self.next_limits(
                block,
                &limits,
                &active,
                &x,
                &evaluated.jacobian,
                &rows,
                &target,
                &weights,
            );
            if next == active {
                let mut outcome = self.analysed(block, &row_mates, &x, &jacobian);
                let squares: f64 = (0..x.len())
                    .map(|j| weights[j] * (x[j] - target[j]) * (x[j] - target[j]))
                    .sum();
                outcome.motion = pm_numerics::sqrt(squares);
                return outcome;
            }
            if seen.contains(&next) {
                break;
            }
            seen.push(next.clone());
            active = next;
        }
        let mut limited: Vec<Name> = limits
            .iter()
            .map(|&(p, _)| request[self.prepared[p].mate].name.clone())
            .collect();
        limited.dedup();
        Outcome {
            solution: None,
            motion: 0.0,
            statuses: block
                .mates
                .iter()
                .map(|&p| (self.prepared[p].mate, MateStatus::Unsolved))
                .collect(),
            errors: vec![MateError::LimitsUnsettled { mates: limited }],
        }
    }

    /// The start, the anchor and the weights of the `n` unknowns of a block.
    fn start_of(&self, block: &Block, anchor: Option<&Anchored>, n: usize) -> (Vector, Vector, Vector) {
        let mut start = Vector::zeros(n);
        let mut target = Vector::zeros(n);
        let mut weights = Vector::from_values(vec![1.0; n]);
        if let Some(anchored) = anchor {
            let i = block
                .unknowns
                .iter()
                .position(|&u| u == anchored.component)
                .expect("the anchored component is in its block");
            match anchored.target {
                AnchorTarget::Pose(values) => {
                    for (j, value) in values.iter().enumerate() {
                        start[RIGID * i + j] = *value;
                        target[RIGID * i + j] = *value;
                        weights[RIGID * i + j] = DRAG_WEIGHT;
                    }
                }
                AnchorTarget::Grab { grab, target: at } => {
                    let point = self.unknowns[anchored.component].stored.apply_point(grab);
                    for (k, e) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
                        start[n - 3 + k] = point.dot(e);
                        target[n - 3 + k] = at.dot(e);
                        weights[n - 3 + k] = DRAG_WEIGHT;
                    }
                }
            }
        }
        (start, target, weights)
    }

    /// The limits active at the unknowns `x`: those whose measure lies beyond their range there.
    fn initial_limits(&mut self, block: &Block, limits: &[(usize, usize)], x: &Vector) -> Vec<Active> {
        let measures = self.measures(block, limits, x);
        limits
            .iter()
            .zip(measures)
            .map(|(&(p, t), m)| self.beyond(p, t, m))
            .collect()
    }

    /// The measures of the limit terms `limits` at the unknowns `x` (a grabbed point's left out).
    fn measures(&mut self, block: &Block, limits: &[(usize, usize)], x: &Vector) -> Vec<f64> {
        let rows: Vec<RowTerm> = limits
            .iter()
            .map(|&(p, t)| RowTerm {
                prepared: p,
                term: t,
                value: 0.0,
            })
            .collect();
        let components = Vector::from_values(x.values()[..RIGID * block.unknowns.len()].to_vec());
        let evaluated = self.evaluate_block(block, &rows, None, &components);
        rows.iter()
            .enumerate()
            .map(|(i, r)| {
                let compiled = &self.prepared[r.prepared].compiled;
                let scale = if compiled.terms[r.term].is_angular() {
                    compiled.lever
                } else {
                    1.0
                };
                evaluated.residuals[i] / scale
            })
            .collect()
    }

    /// Where a measure `m` of the limit term `t` of the prepared mate `p` lies against its range: beyond the minimum,
    /// beyond the maximum, or inside (at a bound within the resolution: inside, the bound holds).
    fn beyond(&self, p: usize, t: usize, m: f64) -> Active {
        let compiled = &self.prepared[p].compiled;
        let term = compiled.terms[t];
        let Hold::Within(min, max) = term.hold else {
            unreachable!("a limit term holds a range")
        };
        let tolerance = if term.is_angular() {
            CONSTRAINT_RESOLUTION / compiled.lever
        } else {
            CONSTRAINT_RESOLUTION
        };
        match (
            compare_with_tolerance(m, min, tolerance),
            compare_with_tolerance(m, max, tolerance),
        ) {
            (Comparison::Less, _) => Active::Min,
            (_, Comparison::Greater) => Active::Max,
            (Comparison::Within | Comparison::Greater, Comparison::Within | Comparison::Less) => Active::No,
        }
    }

    /// The next active set: inactive limits beyond their range become active at the bound crossed; active limits
    /// whose multiplier pulls their measure into the range are released.
    ///
    /// The multipliers λ of the rows (the mates' and a grab's) are the least-squares solution of Jᵀ·λ = −W·(x − a),
    /// the stationarity of the weighted motion from the anchor a under the equations: a row held at a minimum holds
    /// its measure up where λ < 0, one at a maximum holds it down where λ > 0; with the other sign it pulls the
    /// measure into the range.
    #[allow(clippy::too_many_arguments)]
    fn next_limits(
        &mut self,
        block: &Block,
        limits: &[(usize, usize)],
        active: &[Active],
        x: &Vector,
        jacobian: &Matrix,
        rows: &[RowTerm],
        anchor: &Vector,
        weights: &Vector,
    ) -> Vec<Active> {
        if limits.is_empty() {
            return Vec::new();
        }
        let measures = self.measures(block, limits, x);
        let pull = Vector::from_values(
            (0..jacobian.columns())
                .map(|j| -weights[j] * (x[j] - anchor[j]))
                .collect(),
        );
        let multipliers = jacobian.transposed().qr().solve(&pull);
        // The row of each active limit, in the order of the limits.
        let mut limit_rows = Vec::new();
        let mut row = 0;
        for r in rows {
            let term = self.prepared[r.prepared].compiled.terms[r.term];
            if matches!(term.hold, Hold::Within(..)) {
                limit_rows.push(row);
            }
            row += term.rows();
        }
        let mut held = limit_rows.into_iter();
        limits
            .iter()
            .zip(active)
            .zip(measures)
            .map(|((&(p, t), &state), m)| match state {
                Active::No => self.beyond(p, t, m),
                Active::Min | Active::Max => {
                    let lambda = multipliers[held.next().expect("every active limit has its row")];
                    match (state, classify(lambda, CONSTRAINT_RESOLUTION)) {
                        (Active::Min, Comparison::Greater) | (Active::Max, Comparison::Less) => Active::No,
                        _ => state,
                    }
                }
            })
            .collect()
    }

    /// The prepared mate of each row of the system of `rows`.
    fn row_mates(&self, rows: &[RowTerm]) -> Vec<usize> {
        rows.iter()
            .flat_map(|r| {
                let count = self.prepared[r.prepared].compiled.terms[r.term].rows();
                std::iter::repeat_n(r.prepared, count)
            })
            .collect()
    }

    /// The least-motion solve of the rows `rows` of a block from `start`, anchored at `anchor` with `weights`: the
    /// unknowns, the system there, and whether it reached the resolution (else the best iterate the solve met).
    fn least_motion(
        &mut self,
        block: &Block,
        rows: &[RowTerm],
        anchor: Option<&Anchored>,
        start: &Vector,
        target: &Vector,
        weights: &Vector,
    ) -> (Vector, Evaluated, bool) {
        let mut best: Option<(f64, Vector)> = None;
        let mut residuals = |x: &Vector| {
            let evaluated = self.evaluate_block(block, rows, anchor, x);
            let size = evaluated.residuals.max_abs();
            let better = best.as_ref().is_none_or(|(b, _)| {
                compare_exact(size, *b, "the largest residuals of two iterates of one system") == Ordering::Less
            });
            if better {
                best = Some((size, x.clone()));
            }
            (evaluated.residuals, evaluated.jacobian)
        };
        let result = GaussNewton::solve(
            &mut residuals,
            start.clone(),
            target,
            weights,
            CONSTRAINT_TARGET,
            CONSTRAINT_RESOLUTION,
        );
        // A solution is refined to the rounding of the model; where no step is left (J vanishes) it stays at the
        // target.
        let (x, converged) = match result {
            Ok(solution) => match GaussNewton::refine(&mut residuals, solution.x.clone(), weights, MODEL_SPACING) {
                Ok(refined) => (refined.x, true),
                Err(_) => (solution.x, true),
            },
            Err(_) => (best.expect("the solve evaluates its start").1, false),
        };
        let evaluated = self.evaluate_block(block, rows, anchor, &x);
        (x, evaluated, converged)
    }

    /// The outcome of a block that did not reach the resolution: the mates whose rows carry a residual no motion
    /// removes (r − J·J⁺·r above the resolution) are in conflict; without such a residual the block is unsolved.
    fn failed(
        &self,
        block: &Block,
        row_mates: &[usize],
        jacobian: &Matrix,
        residuals: &Vector,
        request: &[Mate],
    ) -> Outcome {
        let removed = jacobian.mul_vector(&jacobian.qr().solve(residuals));
        let above = |value: f64| {
            matches!(
                compare_with_tolerance(value, 0.0, CONSTRAINT_RESOLUTION),
                Comparison::Greater
            )
        };
        let mut conflict: Vec<usize> = Vec::new();
        let mut largest = 0.0_f64;
        let mut unsolved: Vec<usize> = Vec::new();
        for (i, &p) in row_mates.iter().enumerate() {
            let left = (residuals[i] - removed[i]).abs();
            if above(left) {
                largest = larger_exact(largest, left, "two residuals no motion removes");
                if !conflict.contains(&p) {
                    conflict.push(p);
                }
            }
            if above(residuals[i].abs()) && !unsolved.contains(&p) {
                unsolved.push(p);
            }
        }
        let name = |p: &usize| request[self.prepared[*p].mate].name.clone();
        let (marked, status, error) = if conflict.is_empty() {
            let mates = unsolved.iter().map(name).collect();
            (unsolved, MateStatus::Unsolved, MateError::Unsolved { mates })
        } else {
            let mates = conflict.iter().map(name).collect();
            (
                conflict,
                MateStatus::Conflict,
                MateError::Conflict {
                    mates,
                    residual: largest,
                },
            )
        };
        let statuses = block
            .mates
            .iter()
            .map(|p| {
                let status = if marked.contains(p) { status } else { MateStatus::Holds };
                (self.prepared[*p].mate, status)
            })
            .collect();
        Outcome {
            solution: None,
            motion: 0.0,
            statuses,
            errors: vec![error],
        }
    }

    /// The outcome of a solved block: its unknowns, the degrees of freedom of its components and the states of its
    /// mates, from the Jacobian `jacobian` of the mates' rows by the components' unknowns. A mate is redundant where
    /// removing its rows leaves the rank ([`Matrix::removable_groups`]): the other mates give each of its equations. A
    /// mate without rows in the system (a limit inside its range) holds.
    fn analysed(&self, block: &Block, row_mates: &[usize], x: &Vector, jacobian: &Matrix) -> Outcome {
        let freedom = jacobian.freedom();
        let degrees = (0..block.unknowns.len())
            .map(|i| freedom.rank_of(&(RIGID * i..RIGID * (i + 1)).collect::<Vec<_>>()))
            .collect();
        let groups: Vec<Vec<usize>> = block
            .mates
            .iter()
            .map(|&p| (0..row_mates.len()).filter(|&r| row_mates[r] == p).collect())
            .collect();
        let removable = jacobian.removable_groups(&groups);
        let statuses = block
            .mates
            .iter()
            .zip(groups.iter().zip(removable))
            .map(|(&p, (rows, removable))| {
                let status = if removable && !rows.is_empty() {
                    MateStatus::Redundant
                } else {
                    MateStatus::Holds
                };
                (self.prepared[p].mate, status)
            })
            .collect();
        Outcome {
            solution: Some((x.values()[..RIGID * block.unknowns.len()].to_vec(), degrees)),
            motion: 0.0,
            statuses,
            errors: Vec::new(),
        }
    }
}

/// A side where the evaluation has its member: its element placed, and the member at the unknowns (none for the
/// assembly).
fn place_side(side: &PreparedSide, derivations: &[Derivation], moved: &[Moved]) -> (MateElement, Option<Placed>) {
    match side.member {
        Some(m) => {
            let placed = derivations[m].at(moved);
            (side.element.transformed(&placed.motion), Some(placed))
        }
        None => (side.element.clone(), None),
    }
}

/// An operand where the evaluation has it: its element, and the components its twist depends on.
struct PlacedOperand {
    element: MateElement,
    dependences: Dependences<OPERAND_DEPENDENCES>,
}

/// The operand `operand` of the sides `sides` where the evaluation has their members: a side as its member moves; a
/// mirror image as the side moves (its twist by the adjoint of the reflection) and as the plane moves (by the
/// conjugation of the reflection, the motion of a mirror whose plane moves).
fn place_operand(
    sides: &[PreparedSide],
    operand: Operand,
    derivations: &[Derivation],
    moved: &[Moved],
) -> PlacedOperand {
    let (element, placed) = place_side(&sides[operand.side], derivations, moved);
    let mut dependences = Dependences::none();
    match operand.mirror {
        None => {
            if let Some(placed) = placed {
                placed.dependences.mapped(&TwistMap::IDENTITY, &mut dependences);
            }
            PlacedOperand { element, dependences }
        }
        Some(m) => {
            let (plane, placed_plane) = place_side(&sides[m], derivations, moved);
            let reflection = reflection_in(&plane);
            if let Some(placed) = placed {
                placed
                    .dependences
                    .mapped(&TwistMap::adjoint(&reflection), &mut dependences);
            }
            if let Some(placed) = placed_plane {
                placed
                    .dependences
                    .mapped(&TwistMap::conjugation(&reflection), &mut dependences);
            }
            PlacedOperand {
                element: element.mirrored(&reflection),
                dependences,
            }
        }
    }
}

/// Adds the gradient of the row `row` by the twist of an operand, `covector`, to the columns of the components the
/// operand depends on.
fn add_covector(
    jacobian: &mut Matrix,
    row: usize,
    covector: Covector,
    dependences: &Dependences<OPERAND_DEPENDENCES>,
    moved: &[Moved],
    column: &[Option<usize>],
) {
    for &(k, map) in dependences.entries() {
        let c = column[k].expect("a mate of a block depends on the unknowns of the block only");
        let mut gradient = [0.0; RIGID];
        moved[k].add_gradient(map.pull_back(covector), &mut gradient);
        for (j, g) in gradient.iter().enumerate() {
            jacobian[(row, c + j)] += g;
        }
    }
}
