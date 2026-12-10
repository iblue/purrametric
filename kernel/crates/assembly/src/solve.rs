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
//!    restoring phase finds a solution, its sliding phase the one nearest the anchor, the least motion.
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

use pm_features::{FeaturesReference, Located, Need};
use pm_geometric_algorithms::PreparedCurve;
use pm_naming::Name;
use pm_numerics::{
    CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, Comparison, DRAG_WEIGHT, DisjointSets, GaussNewton, Matrix, Transform,
    Vec3, Vector, classify, compare_exact, compare_with_tolerance, larger_exact, largest_exact,
};

use crate::assembly::Assembly;
use crate::definition::DefinitionId;
use crate::derive::{First, InstanceMotion, right_reflection};
use crate::document::AssemblyDocument;
use crate::element::{ElementForm, ElementKind, MateElement};
use crate::error::{AssemblyError, MateError};
use crate::mate::{Alignment, Mate, MateKind, MateParameterError, MateReference, Side};
use crate::motion::{Covector, Derivation, Moved, RIGID, Unknown};
use crate::occurrence::{Member, Origin};
use crate::pose::Pose;
use crate::rows::{CompileError, Compiled, Feet, Hold, Measure, Term, compile, evaluate};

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
    /// Its block stopped above the resolution without a proven conflict, or its limits did not settle.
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
/// object of the assembly).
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
    /// Its two sides.
    sides: [PreparedSide; 2],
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
    /// The scratch of feet and curves.
    feet: Feet,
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
            feet: Feet {
                surface: Vec::new(),
                curves: Vec::new(),
            },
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
        let [(a_member, a), (b_member, b)] = sides.sides;
        let compiled = compiled(mate, mate.alignment, mate.side, &a, &b, sides.lever)?;
        let mut unknowns: Vec<usize> = [a_member, b_member]
            .into_iter()
            .flatten()
            .flat_map(|m| {
                let d = &system.derivations[m];
                d.seed.into_iter().chain(d.factors.iter().filter_map(|(c, _)| *c))
            })
            .collect();
        unknowns.sort_unstable();
        unknowns.dedup();
        Ok(Some(Prepared {
            mate: k,
            sides: [
                PreparedSide {
                    member: a_member,
                    element: a,
                },
                PreparedSide {
                    member: b_member,
                    element: b,
                },
            ],
            compiled,
            unknowns,
        }))
    }

    /// The two sides of `mate` of the assembly `id`: per reference the member it lies in and its element in the
    /// member's coordinates, and the lever of the mate; none if a reference lies in a suppressed occurrence.
    ///
    /// # Errors
    /// [`MateError::Reference`] for a reference that does not resolve; [`MateError::SameOccurrence`];
    /// [`MateError::Unsupported`] for an object that gives no element.
    fn sides(&self, id: DefinitionId, members: &[Member], mate: &Mate) -> Result<Option<Sides>, MateError> {
        let name = &mate.name;
        let lock = matches!(mate.kind, MateKind::Lock { .. });
        let mut found = Vec::new();
        for reference in mate.kind.references() {
            match self.side(id, members, reference, lock) {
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
        let b = found.pop().expect("two sides");
        let a = found.pop().expect("two sides");
        if a.member == b.member {
            return Err(MateError::SameOccurrence { mate: name.clone() });
        }
        let kind_of = |e: &Option<MateElement>| e.as_ref().map_or(ElementKind::Other, MateElement::kind);
        let (Some(mut a_element), Some(mut b_element)) = (a.element.clone(), b.element.clone()) else {
            return Err(MateError::Unsupported {
                mate: name.clone(),
                kind: mate.kind.code(),
                a: kind_of(&a.element),
                b: kind_of(&b.element),
            });
        };
        if let MateKind::Lock { relative, .. } = &mate.kind {
            // The frame of B where the lock holds it, in the coordinates of A's occurrence: L⁻¹ of B's frame.
            a_element = MateElement::whole()
                .transformed(relative.inverse().motion())
                .transformed(&a.inner);
            b_element = MateElement::whole().transformed(&b.inner);
        }
        Ok(Some(Sides {
            sides: [(a.member, a_element), (b.member, b_element)],
            lever: largest_exact(
                [a.lever, b.lever].into_iter().flatten(),
                0.0,
                "the levers of two occurrences, half the diagonals of their boxes",
            ),
            poses: [a.pose, b.pose],
            faces: [a.face, b.face],
        }))
    }

    /// Completes `mate` of the assembly `id` for its pair of elements at the stored poses. A lock takes the relative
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
    /// The resolution of both references; four compilations and evaluations of the mate.
    pub(crate) fn complete_mate(&self, id: DefinitionId, mate: &mut Mate) -> Result<(), MateError> {
        let (members, _) = self.members(id);
        let Some(sides) = self.sides(id, &members, mate)? else {
            return Ok(());
        };
        if let MateKind::Lock { relative, .. } = &mut mate.kind {
            *relative = sides.poses[0].then(&sides.poses[1].inverse());
            return Ok(());
        }
        let placed = |(member, element): &(Option<usize>, MateElement)| match member {
            Some(m) => element.transformed(members[*m].pose.motion()),
            None => element.clone(),
        };
        let (a, b) = (placed(&sides.sides[0]), placed(&sides.sides[1]));
        // How the first choice compares with the second: nearer (`Less`), as near (`Within`) or farther.
        let compare = |first: &Compiled, second: &Compiled| {
            compare_with_tolerance(
                residual_norm(first, &a, &b),
                residual_norm(second, &a, &b),
                CONSTRAINT_RESOLUTION,
            )
        };
        if mate.alignment.is_none() {
            let aligned = compiled(mate, Some(Alignment::Aligned), mate.side, &a, &b, sides.lever)?;
            let anti = compiled(mate, Some(Alignment::AntiAligned), mate.side, &a, &b, sides.lever)?;
            if aligned != anti {
                let planes = [&a, &b].iter().all(|e| matches!(e.form, ElementForm::Plane));
                mate.alignment = Some(match compare(&aligned, &anti) {
                    Comparison::Less => Alignment::Aligned,
                    Comparison::Greater => Alignment::AntiAligned,
                    Comparison::Within => mate.kind.default_alignment(planes && sides.faces == [true, true]),
                });
            }
        }
        if mate.side.is_none() {
            let positive = compiled(mate, mate.alignment, Some(Side::Positive), &a, &b, sides.lever)?;
            let negative = compiled(mate, mate.alignment, Some(Side::Negative), &a, &b, sides.lever)?;
            if positive != negative {
                mate.side = Some(match compare(&positive, &negative) {
                    Comparison::Less | Comparison::Within => Side::Positive,
                    Comparison::Greater => Side::Negative,
                });
            }
        }
        Ok(())
    }

    /// A side of a mate as its reference resolves in the assembly `id`.
    ///
    /// # Errors
    /// [`AssemblyError::Suppressed`] for a reference in a suppressed occurrence; the errors of walking its path and
    /// of resolving its object.
    fn side(
        &self,
        id: DefinitionId,
        members: &[Member],
        reference: &MateReference,
        lock: bool,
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
            MateReference::Base { base, .. } => (Some(MateElement::of_base(*base)), false),
            MateReference::On(on) => match (&on.reference, lock) {
                (_, true) | (None, false) => (Some(MateElement::whole()), false),
                (Some(r), false) => {
                    let state = self
                        .state(definition)
                        .ok_or_else(|| AssemblyError::NotAPart { path: path.clone() })?;
                    let error = |error| AssemblyError::Reference {
                        path: path.clone(),
                        error,
                    };
                    let resolution = r.resolve(state, Need::One).map_err(error)?;
                    let located = *resolution.hits.first().expect("a resolution of one object has a hit");
                    let element = MateElement::of_located(state, located).map_err(|_| AssemblyError::Reference {
                        path: path.clone(),
                        error: pm_features::ReferenceError::Lost,
                    })?;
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

/// The two sides of a mate: per reference the member it lies in (none for the assembly) and its element in the
/// member's coordinates, and the lever of the mate.
struct Sides {
    sides: [(Option<usize>, MateElement); 2],
    lever: f64,
    /// The poses of the two occurrences in the assembly; the identity for the assembly.
    poses: [Pose; 2],
    /// Per side whether its object is a face.
    faces: [bool; 2],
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

/// The terms of `mate` between `a` and `b` with `alignment` and `side`.
///
/// # Errors
/// The errors of the case tables as the solve reports them.
fn compiled(
    mate: &Mate,
    alignment: Option<Alignment>,
    side: Option<Side>,
    a: &MateElement,
    b: &MateElement,
    lever: f64,
) -> Result<Compiled, MateError> {
    compile(&mate.kind, alignment, side, mate.limits, a, b, lever).map_err(|error| match error {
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

/// The norm of the residuals of `compiled` between the placed elements `a` and `b`: of its equations, and of its
/// limits by how far their measures lie outside their ranges.
///
/// # Cost
/// O(terms); a foot on a free surface or curve its search from the middle of its range.
fn residual_norm(compiled: &Compiled, a: &MateElement, b: &MateElement) -> f64 {
    let mut prepared = Prepared {
        mate: 0,
        sides: [
            PreparedSide {
                member: None,
                element: a.clone(),
            },
            PreparedSide {
                member: None,
                element: b.clone(),
            },
        ],
        compiled: compiled.clone(),
        unknowns: Vec::new(),
    };
    let mut feet = Feet {
        surface: Vec::new(),
        curves: Vec::new(),
    };
    assign_feet(&mut feet, &mut prepared);
    let mut squares = 0.0;
    for term in &prepared.compiled.terms {
        let (first, second) = if term.a_first { (a, b) } else { (b, a) };
        let scale = if term.measure.is_angular() { compiled.lever } else { 1.0 };
        let (value, range) = match term.hold {
            Hold::At(value) => (value, None),
            Hold::Within(min, max) => (0.0, Some((min * scale, max * scale))),
        };
        evaluate(
            term.measure,
            first,
            second,
            compiled.lever,
            value,
            &mut feet,
            &mut |r, _, _| {
                // A limit's measure counts by how far it lies outside its range.
                let r = match range {
                    None => r,
                    Some((min, max)) => match (
                        compare_with_tolerance(r, min, CONSTRAINT_RESOLUTION),
                        compare_with_tolerance(r, max, CONSTRAINT_RESOLUTION),
                    ) {
                        (Comparison::Less, _) => min - r,
                        (_, Comparison::Greater) => r - max,
                        (Comparison::Within | Comparison::Greater, Comparison::Within | Comparison::Less) => 0.0,
                    },
                };
                squares += r * r;
            },
        );
    }
    pm_numerics::sqrt(squares)
}

/// Gives every term of `prepared` on a free surface its foot and every term on a free curve its prepared curve, as
/// new slots of `feet`.
fn assign_feet(feet: &mut Feet, prepared: &mut Prepared) {
    for term in &mut prepared.compiled.terms {
        let second = if term.a_first {
            &prepared.sides[1]
        } else {
            &prepared.sides[0]
        };
        match (&mut term.measure, &second.element.form) {
            (Measure::Surface { foot }, ElementForm::Surface { region, .. }) => {
                *foot = feet.surface.len();
                feet.surface.push(region.center());
            }
            (Measure::Curve { curve }, ElementForm::Curve { curve: c, range }) => {
                *curve = feet.curves.len();
                feet.curves.push(PreparedCurve::new(c, range.0, range.1));
            }
            _ => {}
        }
    }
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
    /// The states of its mates, by their index in the request.
    statuses: Vec<(usize, MateStatus)>,
    /// Why it did not solve.
    errors: Vec<MateError>,
}

impl System {
    /// Gives every term on a free surface its foot and every term on a free curve its prepared curve.
    fn assign_feet(&mut self) {
        for prepared in &mut self.prepared {
            assign_feet(&mut self.feet, prepared);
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
            let single = Block {
                unknowns: Vec::new(),
                mates: vec![p],
            };
            let limits = self.limits_of(&single.mates);
            let active = self.initial_limits(&single, &limits, &Vector::zeros(0));
            let rows = self.rows_of(&single.mates, &active);
            let evaluated = self.evaluate_block(&single, &rows, None, &Vector::zeros(0));
            let largest = evaluated.residuals.max_abs();
            let k = self.prepared[p].mate;
            if let Comparison::Greater = classify(largest, CONSTRAINT_RESOLUTION) {
                statuses[k] = MateStatus::Conflict;
                errors.push(MateError::Conflict {
                    mates: vec![request[k].name.clone()],
                    residual: largest,
                });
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
            .map(|r| self.prepared[r.prepared].compiled.terms[r.term].measure.rows())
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
            let place = |side: &PreparedSide| match side.member {
                Some(m) => {
                    let placed = derivations[m].at(moved);
                    (side.element.transformed(&placed.motion), Some(placed))
                }
                None => (side.element.clone(), None),
            };
            let (a, placed_a) = place(&mate.sides[0]);
            let (b, placed_b) = place(&mate.sides[1]);
            let (first, second) = if term.a_first { (&a, &b) } else { (&b, &a) };
            evaluate(
                term.measure,
                first,
                second,
                mate.compiled.lever,
                term_row.value,
                feet,
                &mut |r, cf, cs| {
                    let (ca, cb) = if term.a_first { (cf, cs) } else { (cs, cf) };
                    residuals[row] = r;
                    for (covector, placed) in [(ca, &placed_a), (cb, &placed_b)] {
                        let Some(placed) = placed else { continue };
                        for &(k, map) in placed.dependences() {
                            let c = column[k].expect("a mate of a block depends on the unknowns of the block only");
                            let mut gradient = [0.0; RIGID];
                            moved[k].add_gradient(map.pull_back(covector), &mut gradient);
                            for (j, g) in gradient.iter().enumerate() {
                                jacobian[(row, c + j)] += g;
                            }
                        }
                    }
                    row += 1;
                },
            );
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

    /// Solves the block `block`: the active set of its limits around the least-motion solve, then the analysis.
    fn solve_block(&mut self, block: &Block, anchor: Option<&Anchored>, request: &[Mate]) -> Outcome {
        for (i, &u) in block.unknowns.iter().enumerate() {
            self.column[u] = Some(RIGID * i);
        }
        let outcome = self.solve_columns(block, anchor, request);
        for &u in &block.unknowns {
            self.column[u] = None;
            self.moved[u] = self.unknowns[u].at(&[0.0; RIGID]);
        }
        outcome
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
                return self.analysed(block, &row_mates, &x, &jacobian);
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
                let scale = if compiled.terms[r.term].measure.is_angular() {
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
        let tolerance = if term.measure.is_angular() {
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
            row += term.measure.rows();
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
                let count = self.prepared[r.prepared].compiled.terms[r.term].measure.rows();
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
        let result = GaussNewton::solve(
            |x: &Vector| {
                let evaluated = self.evaluate_block(block, rows, anchor, x);
                let size = evaluated.residuals.max_abs();
                let better = best.as_ref().is_none_or(|(b, _)| {
                    compare_exact(size, *b, "the largest residuals of two iterates of one system") == Ordering::Less
                });
                if better {
                    best = Some((size, x.clone()));
                }
                (evaluated.residuals, evaluated.jacobian)
            },
            start.clone(),
            target,
            weights,
            CONSTRAINT_TARGET,
            CONSTRAINT_RESOLUTION,
        );
        let (x, converged) = match result {
            Ok(solution) => (solution.x, true),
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
            statuses,
            errors: Vec::new(),
        }
    }
}
