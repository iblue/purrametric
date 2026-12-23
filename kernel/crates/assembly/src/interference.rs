//! Interference detection over the occurrences of an assembly: which solids of its parts, each at the pose of its
//! occurrence in the root, share volume, by how much and where, and which only touch. The check is that of the
//! operations ([`pm_operations::interference`]); this module chooses the solids, names the pairs to skip, and turns
//! the pairs back into occurrences.
//!
//! **What is checked.** Every solid of the final state of a part definition (or of the mirror image of one) at every
//! occurrence of the scope that is neither suppressed nor, without [`InterferenceOptions::hidden`], hidden: every
//! occurrence of the root for an empty scope, else those at or under a path of the scope. Sheets are passed over:
//! only volume interferes. A solid of a definition is handed to the check once, however many occurrences place it.
//!
//! **What is skipped.** An occurrence whose inside is not checked is a sub-assembly, taken as one component with
//! [`InterferenceOptions::sub_assemblies_as_components`], or the occurrence of a part, whose bodies are one component
//! without [`InterferenceOptions::multi_body`]. The group of a solid is the outermost such occurrence on its path (none
//! where there is none), and two solids of one group are not checked against each other. As every sub-assembly is
//! taken as a component, the outermost one on a path is its first component, which places a sub-assembly whenever the
//! path is longer than one name.
//!
//! The poses are the solved poses in the root, not those of an exploded view shown.

use std::collections::BTreeMap;

use pm_features::{Located, Need, ReferenceError};
use pm_naming::Name;
use pm_operations::{
    InterferenceCache, InterferenceFrame, InterferenceItem, InterferenceSolid, Meeting, PairRegion, interference,
    pair_region,
};
use pm_topology::{BodyId, BodyKind};

use crate::definition::DefinitionId;
use crate::document::AssemblyDocument;
use crate::error::AssemblyError;
use crate::occurrence::{Occurrence, OccurrencePath, OccurrenceReference};

/// What a check of interference over an assembly lists and which solids it takes (see the module).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct InterferenceOptions {
    /// Whether pairs that only touch are listed too.
    pub contacts: bool,
    /// Whether every sub-assembly is taken as one component, so that the solids inside one sub-assembly of the root
    /// are not checked against each other.
    pub sub_assemblies_as_components: bool,
    /// Whether the bodies of one occurrence of a multi-body part are checked against each other.
    pub multi_body: bool,
    /// Whether hidden occurrences are checked.
    pub hidden: bool,
}

/// A solid of an occurrence: a body of the final state of the definition the occurrence places.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct OccurrenceSolid {
    /// The occurrence, from the root.
    pub path: OccurrencePath,
    /// The name of the body in the final state of the definition at the end of `path`.
    pub body: Name,
}

/// Two solids of occurrences and how they meet, in the coordinates of the root.
#[derive(Clone, Debug, PartialEq)]
pub struct OccurrencePair {
    /// The first solid, before `b` in the order of the solids checked.
    pub a: OccurrenceSolid,
    /// The second solid.
    pub b: OccurrenceSolid,
    /// How they meet.
    pub meeting: Meeting,
}

/// The answer of a check of interference over an assembly ([`AssemblyDocument::interference`]).
#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyInterference {
    /// The solids checked: the occurrences depth first in the order of the tree, the solids of each in the order of
    /// its definition's state.
    pub solids: Vec<OccurrenceSolid>,
    /// The pairs that share volume, touch (with [`InterferenceOptions::contacts`]) or are undecided, sorted by `a`,
    /// then `b` in the order of `solids`.
    pub pairs: Vec<OccurrencePair>,
}

impl AssemblyDocument {
    /// Which solids of the occurrences of `scope` share volume and, with [`InterferenceOptions::contacts`], which
    /// touch: the check of [`interference`] over the solids the module names, each at the pose of its occurrence in
    /// the root. Two solids of one sub-assembly meet by their poses in it, so what a sub-assembly holds is decided once,
    /// however many occurrences place it.
    ///
    /// # Parameters
    /// - `scope`: the occurrences whose solids are checked, each with those under it; empty for every occurrence of
    ///   the root.
    /// - `options`: what is listed and which solids are taken (see [`InterferenceOptions`]).
    /// - `cache`: the results of the last check, reused for the pairs of the same versions of the worlds of the
    ///   definitions at the same relative poses, and replaced.
    ///
    /// # Returns
    /// The solids checked and the pairs, sorted by the first solid, then the second.
    ///
    /// # Errors
    /// [`AssemblyError::ComponentLost`] for a path of `scope` that names no occurrence of the root, with the path up to
    /// its first name that names none.
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// The occurrences of the root ([`AssemblyDocument::occurrences`]), O(s log s) for the s solids of the scope, and
    /// [`interference`] over them; O(scope × depth × occurrences) for the paths of the scope.
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// # use pm_assembly::{AssemblyDocument, Content, Incoming, InterferenceOptions, Pose};
    /// # use pm_features::{
    /// #     BasePlane, BugFile, BugSink, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeaturesReference,
    /// #     Part, PlaneChoice, ProfileResult, SketchFeature, ToolOperation,
    /// # };
    /// # use pm_naming::{Reference, Token};
    /// # use pm_numerics::Vec3;
    /// # use pm_operations::{InterferenceCache, Meeting};
    /// # use pm_sketch::{EntityGeometry, LineEntity, Sketch, SketchEdit, SketchRef};
    /// # struct NoBugs;
    /// # impl BugSink for NoBugs {
    /// #     fn write(&self, _file: BugFile) -> pm_errors::BugId { unreachable!("no bug") }
    /// # }
    /// # fn cube() -> Part {
    /// #     let mut edits: Vec<SketchEdit> = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    /// #         .iter()
    /// #         .map(|&(x, y)| SketchEdit::AddPoint { position: Vec3::new(x, y, 0.0) })
    /// #         .collect();
    /// #     for i in 0..4 {
    /// #         let point = |k: usize| SketchRef::Created { edit: k % 4, index: 0 };
    /// #         let geometry = EntityGeometry::Line(LineEntity { start: point(i), end: point(i + 1) });
    /// #         edits.push(SketchEdit::AddEntity { geometry, construction: false });
    /// #     }
    /// #     let mut part = Part::new(Arc::new(NoBugs));
    /// #     let name = part.new_feature_name(Token::Sketch);
    /// #     let (sketch, _) = Sketch::new(name.clone(), BasePlane::Top.frame(false)).edit(&edits).expect("solves");
    /// #     part.insert(Feature::Sketch(SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch)));
    /// #     part.regenerate(0).expect("regenerates");
    /// #     let state = part.state_after(0).expect("computed");
    /// #     let region = state.sketches().next().expect("a sketch").regions[0].name.clone();
    /// #     let region = Reference::new(state, region).expect("a region");
    /// #     let extent = ExtrudeExtent::OneSide(EndCondition::Blind(10.0));
    /// #     let name = part.new_feature_name(Token::Extrude);
    /// #     let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// #     let at = part.insert(Feature::Extrude(ExtrudeFeature::new(name, vec![region], extent, false, result)));
    /// #     part.regenerate(at).expect("regenerates");
    /// #     part
    /// # }
    /// # let canonical = |content: &Content| format!("{content:?}").into_bytes();
    /// // A cube of 10 mm placed twice, the second shifted by 8 mm along x: they share 2 × 10 × 10 mm³.
    /// let mut document = AssemblyDocument::new("Top".into());
    /// for x in [0.0, 8.0] {
    ///     let incoming = Incoming::Part { part: Box::new(cube()), label: "Cube".into(), source: None };
    ///     document.insert_component(incoming, Pose::translation(Vec3::X * x), &canonical).expect("inserted");
    /// }
    /// document.regenerate();
    /// let options = InterferenceOptions::default();
    /// let check = document.interference(&[], options, &mut InterferenceCache::default()).expect("every occurrence");
    /// assert_eq!((check.solids.len(), check.pairs.len()), (2, 1));
    /// let Meeting::Decided { shared: Some(shared), .. } = &check.pairs[0].meeting else { panic!("they overlap") };
    /// assert!((shared.volume - 200.0).abs() < 1e-6);
    /// ```
    pub fn interference(
        &self,
        scope: &[OccurrencePath],
        options: InterferenceOptions,
        cache: &mut InterferenceCache,
    ) -> Result<AssemblyInterference, AssemblyError> {
        let occurrences = self.occurrences().list;
        for path in scope {
            if let Some(lost) = (1..=path.names().len())
                .map(|len| path.prefix(len))
                .find(|prefix| !occurrences.iter().any(|o| o.path == *prefix))
            {
                return Err(AssemblyError::ComponentLost { path: lost });
            }
        }
        let mut solids: Vec<InterferenceSolid<'_>> = Vec::new();
        let mut solid_of: BTreeMap<(DefinitionId, BodyId), usize> = BTreeMap::new();
        let frames = frames(&occurrences);
        let mut items = Vec::new();
        let mut checked = Vec::new();
        for (index, occurrence) in occurrences.iter().enumerate() {
            let path = &occurrence.path;
            let taken = (scope.is_empty() || scope.iter().any(|s| path.starts_with(s)))
                && !occurrence.suppressed
                && (options.hidden || !occurrence.hidden);
            if !taken {
                continue;
            }
            let definition = occurrence.member.definition;
            // An assembly has no state: its solids are those of the occurrences under it.
            let Some(state) = self.state(definition) else {
                continue;
            };
            let world = state.world();
            // A group is numbered by the index of its occurrence, which is that of its frame.
            let group = group_depth(path, options).map(|depth| {
                (depth..path.names().len()).fold(index, |at, _| {
                    frames[at]
                        .within
                        .expect("an occurrence below the first level has its parent's frame")
                })
            });
            for &body in state.bodies() {
                if world.body(body).kind() != BodyKind::Solid {
                    continue;
                }
                let solid = *solid_of.entry((definition, body)).or_insert_with(|| {
                    solids.push(InterferenceSolid { world, body });
                    solids.len() - 1
                });
                items.push(InterferenceItem {
                    solid,
                    frame: frames[index].within,
                    motion: frames[index].motion,
                    group,
                });
                checked.push(OccurrenceSolid {
                    path: path.clone(),
                    body: world.body(body).name().clone(),
                });
            }
        }
        let pairs = interference(&solids, &frames, &items, options.contacts, cache)
            .into_iter()
            .map(|pair| OccurrencePair {
                a: checked[pair.a].clone(),
                b: checked[pair.b].clone(),
                meeting: pair.meeting,
            })
            .collect();
        Ok(AssemblyInterference { solids: checked, pairs })
    }

    /// The region the solids `a` and `b` share and where they touch, in the world of the pair with its motion into
    /// the root: what [`AssemblyDocument::interference`] decides their pair by, for a view of the pair.
    ///
    /// # Errors
    /// [`AssemblyError::ComponentLost`] and [`AssemblyError::Suppressed`] for a path that does not reach an occurrence
    /// ([`AssemblyDocument::resolve`]); [`AssemblyError::NotAPart`] for an occurrence of an assembly;
    /// [`AssemblyError::Reference`] with [`ReferenceError::Lost`] for a body its definition does not have, with
    /// [`ReferenceError::WrongKind`] for a sheet; [`AssemblyError::InterferenceUndecided`] where the classification
    /// of the pair fails.
    ///
    /// # Preconditions
    /// The document is regenerated; `a` and `b` are two solids, not one.
    ///
    /// # Cost
    /// A resolution of each path, a lookup of each body, the occurrences of the root ([`AssemblyDocument::occurrences`])
    /// and one pair of [`interference`] without its measurement ([`pair_region`]).
    ///
    /// # Examples
    /// ```
    /// # use std::sync::Arc;
    /// # use pm_assembly::{AssemblyDocument, Content, Incoming, InterferenceOptions, Pose};
    /// # use pm_features::{
    /// #     BasePlane, BugFile, BugSink, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeaturesReference,
    /// #     Part, PlaneChoice, ProfileResult, SketchFeature, ToolOperation,
    /// # };
    /// # use pm_naming::{Reference, Token};
    /// # use pm_numerics::Vec3;
    /// # use pm_operations::InterferenceCache;
    /// # use pm_sketch::{EntityGeometry, LineEntity, Sketch, SketchEdit, SketchRef};
    /// # struct NoBugs;
    /// # impl BugSink for NoBugs {
    /// #     fn write(&self, _file: BugFile) -> pm_errors::BugId { unreachable!("no bug") }
    /// # }
    /// # fn cube() -> Part {
    /// #     let mut edits: Vec<SketchEdit> = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    /// #         .iter()
    /// #         .map(|&(x, y)| SketchEdit::AddPoint { position: Vec3::new(x, y, 0.0) })
    /// #         .collect();
    /// #     for i in 0..4 {
    /// #         let point = |k: usize| SketchRef::Created { edit: k % 4, index: 0 };
    /// #         let geometry = EntityGeometry::Line(LineEntity { start: point(i), end: point(i + 1) });
    /// #         edits.push(SketchEdit::AddEntity { geometry, construction: false });
    /// #     }
    /// #     let mut part = Part::new(Arc::new(NoBugs));
    /// #     let name = part.new_feature_name(Token::Sketch);
    /// #     let (sketch, _) = Sketch::new(name.clone(), BasePlane::Top.frame(false)).edit(&edits).expect("solves");
    /// #     part.insert(Feature::Sketch(SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch)));
    /// #     part.regenerate(0).expect("regenerates");
    /// #     let state = part.state_after(0).expect("computed");
    /// #     let region = state.sketches().next().expect("a sketch").regions[0].name.clone();
    /// #     let region = Reference::new(state, region).expect("a region");
    /// #     let extent = ExtrudeExtent::OneSide(EndCondition::Blind(10.0));
    /// #     let name = part.new_feature_name(Token::Extrude);
    /// #     let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// #     let at = part.insert(Feature::Extrude(ExtrudeFeature::new(name, vec![region], extent, false, result)));
    /// #     part.regenerate(at).expect("regenerates");
    /// #     part
    /// # }
    /// # let canonical = |content: &Content| format!("{content:?}").into_bytes();
    /// // A cube of 10 mm placed twice, the second shifted by 8 mm along x: the region they share is the box from x = 8
    /// // to x = 10, bounded by six faces.
    /// let mut document = AssemblyDocument::new("Top".into());
    /// for x in [0.0, 8.0] {
    ///     let incoming = Incoming::Part { part: Box::new(cube()), label: "Cube".into(), source: None };
    ///     document.insert_component(incoming, Pose::translation(Vec3::X * x), &canonical).expect("inserted");
    /// }
    /// document.regenerate();
    /// let check = document.interference(&[], InterferenceOptions::default(), &mut InterferenceCache::default());
    /// let pair = &check.expect("every occurrence").pairs[0];
    /// let region = document.interference_region(&pair.a, &pair.b).expect("decided");
    /// assert_eq!(region.region.faces.len(), 6);
    /// ```
    pub fn interference_region(&self, a: &OccurrenceSolid, b: &OccurrenceSolid) -> Result<PairRegion, AssemblyError> {
        assert!(
            a != b,
            "the region of a pair is that of two solids, {a:?} is asked twice"
        );
        let solids = [self.solid_of(a)?, self.solid_of(b)?];
        let occurrences = self.occurrences().list;
        let frames = frames(&occurrences);
        let at = [a, b].map(|solid| {
            occurrences
                .iter()
                .position(|occurrence| occurrence.path == solid.path)
                .expect("a path that resolves is that of an occurrence")
        });
        let item = |solid: usize| InterferenceItem {
            solid,
            frame: frames[at[solid]].within,
            motion: frames[at[solid]].motion,
            group: None,
        };
        pair_region(&solids, &frames, &[item(0), item(1)])
            .map_err(|undecided| AssemblyError::InterferenceUndecided(Box::new(undecided)))
    }

    /// The solid `solid` in the world of its definition.
    ///
    /// # Errors
    /// As [`AssemblyDocument::interference_region`], but for a failed classification.
    fn solid_of(&self, solid: &OccurrenceSolid) -> Result<InterferenceSolid<'_>, AssemblyError> {
        let occurrence = OccurrenceReference {
            path: solid.path.clone(),
            reference: None,
        };
        let resolved = self.resolve(&occurrence, Need::One)?;
        let state = resolved.state.ok_or_else(|| AssemblyError::NotAPart {
            path: solid.path.clone(),
        })?;
        let refused = |error| AssemblyError::Reference {
            path: solid.path.clone(),
            error,
        };
        let world = state.world();
        match state.locate(&solid.body) {
            Some(Located::Body(body)) if world.body(body).kind() == BodyKind::Solid => {
                Ok(InterferenceSolid { world, body })
            }
            Some(Located::Body(_)) => Err(refused(ReferenceError::WrongKind)),
            _ => Err(refused(ReferenceError::Lost)),
        }
    }
}

/// The frames of `occurrences`, the occurrences of the root depth first, each with the index of its occurrence: every
/// occurrence placed at its pose in its assembly, within the frame of the occurrence of that assembly, those of the
/// root in the common frame. So the solids of one occurrence of a sub-assembly meet by their poses in it, the same at
/// every occurrence of it.
///
/// # Cost
/// O(occurrences).
fn frames(occurrences: &[Occurrence]) -> Vec<InterferenceFrame> {
    // The indices of the occurrences on the path of the current one, outermost first: as the occurrences come depth
    // first, each before those under it, the last one met at a depth is the one on the path there.
    let mut on_path: Vec<usize> = Vec::new();
    occurrences
        .iter()
        .enumerate()
        .map(|(index, occurrence)| {
            on_path.truncate(occurrence.path.names().len() - 1);
            let within = on_path.last().copied();
            on_path.push(index);
            InterferenceFrame {
                within,
                motion: *occurrence.member.pose.motion(),
            }
        })
        .collect()
}

/// The group of the solids of the occurrence at `path`, as the number of names of its path: the outermost
/// occurrence on the path whose inside is not checked (see the module), none where there is none.
fn group_depth(path: &OccurrencePath, options: InterferenceOptions) -> Option<usize> {
    let len = path.names().len();
    (1..=len).find(|&depth| {
        if depth < len {
            options.sub_assemblies_as_components
        } else {
            !options.multi_body
        }
    })
}

#[cfg(test)]
#[path = "interference_tests.rs"]
mod tests;
