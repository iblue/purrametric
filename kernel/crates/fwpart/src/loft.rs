//! The translation of the old `loft` into a Loft, field by field:
//!
//! | Old field | Loft |
//! |---|---|
//! | `profiles` | the sections in their order where the list is not empty: an entry `{"sketch"}` is the regions of that sketch (a solid) or its curves (a surface), an entry `{"edges"}` the edges of a surface loft, which form a section per chain, an open chain closed along the rim of its sheet where another section is closed, as the old loft closed it; edges for a solid are unsupported, as the kernel lofts a solid through regions only |
//! | `sketches` | the sections where `profiles` is absent or empty, one per sketch, as an entry `{"sketch"}`; beside a list of `profiles` nothing, as in the old loft |
//! | `guides` | the guides, each a curve of a sketch, a curve feature or an edge ([`Builder::curve`]) |
//! | `guides[].influence` | the influence of the guides of the Loft, one for all: `next`, the default, to the next guide ([`GuideInfluence::ToNextGuide`]); `sharp`, to the next sharp side edge ([`GuideInfluence::ToNextSharp`]); `global`, by the inverse square of the distance to every guide, is unsupported, and so are guides of different influences |
//! | `guides[].tangency` | none only: a guide tangent to or of the curvature of the faces beside its edges is unsupported |
//! | `connectors` | nothing with guides, which the old loft matched the sections by alone; without guides a number among them (the start of a section at a fraction of its loop, or points matched across the sections) is unsupported |
//! | `centreLine` | unsupported where set: the kernel has no loft along a centre line |
//! | `followNormal`, `sections` | nothing without a centre line, as in the old loft |
//! | `startNormal`, `endNormal`, `startTangent`, `endTangent` | unsupported where a condition is set (a length or `true`): the kernel has no conditions at the ends of a loft |
//! | `startContinuity`, `endContinuity` | nothing without a tangent at that end, as in the old loft |
//! | `surface` | the result: a surface, the sheets the old sheet of the feature, or a solid |
//! | `op` | the operation of a solid on the old solid ([`Builder::swept`]) |
//!
//! One guide is unsupported: the old loft faded its move out halfway round a closed section, where the influence to
//! the next guide carries the whole section along with it.

use pm_features::{Feature, LoftFeature, LoftPoints, ProfileResult};
use pm_naming::{Name, Reference, Token};
use pm_operations::GuideInfluence;
use pm_topology::{EdgeId, World};
use serde_json::Value;

use super::document::{Fields, OldEdge, OldFeature};
use super::{Builder, Step, TranslationError, unsupported};

/// The fields of the old loft that set a condition at an end of it where they hold anything but `null` or `false`.
const END_CONDITIONS: [&str; 4] = ["startNormal", "endNormal", "startTangent", "endTangent"];

impl Builder {
    /// An old `loft` as a Loft (see the module).
    ///
    /// # Errors
    /// [`TranslationError::Unsupported`] for a field the Loft has no counterpart for (see the module);
    /// [`TranslationError::Unresolved`] for a section or a guide that is not there; [`TranslationError::Malformed`]
    /// for an entry of a section that is neither a sketch nor edges, and for an influence or a tangency of a guide
    /// that is none of the old names.
    pub(super) fn loft(&mut self, f: &OldFeature<'_>) -> Step {
        if set(f.get("centreLine")) {
            return Err(unsupported("a loft along a centre line"));
        }
        // The old loft read the following of the normal and the count of sections only along a centre line.
        f.unused(&["followNormal", "sections"]);
        if let Some(&key) = END_CONDITIONS.iter().find(|&&key| set(f.get(key))) {
            return Err(unsupported(format!("a loft with a condition at an end ({key})")));
        }
        // The old loft read the continuity at an end only with a tangent there.
        f.unused(&["startContinuity", "endContinuity"]);
        let surface = f.flag("surface");
        let profile = self.loft_sections(f, surface)?;
        let old_guides = f.list("guides");
        let influence = guide_influence(&old_guides)?;
        if old_guides.len() == 1 {
            return Err(unsupported("a loft with one guide"));
        }
        let guides = old_guides
            .iter()
            .map(|g| self.curve(f, g))
            .collect::<Result<Vec<Reference>, TranslationError>>()?;
        if !guides.is_empty() {
            // The old loft matched the sections by its guides alone.
            f.unused(&["connectors"]);
        } else if f
            .get("connectors")
            .and_then(Value::as_array)
            .is_some_and(|c| c.iter().any(|x| !x.is_null()))
        {
            return Err(unsupported("a loft with connectors"));
        }
        let make = |name: Name, profile: Vec<Reference>, result: ProfileResult| {
            let loft = LoftFeature::new(
                name,
                profile,
                None,
                Vec::new(),
                guides.clone(),
                LoftPoints::NONE,
                result,
            );
            Feature::Loft(loft.with_influence(influence).with_radial_alignment(false))
        };
        self.swept(f, Token::Loft, surface, profile, &make)
    }

    /// The sections of the old loft `f`, a surface where `surface`: its `profiles` where they are not empty, else its
    /// `sketches` (see the module).
    ///
    /// # Errors
    /// As [`Builder::loft`].
    fn loft_sections(&mut self, f: &OldFeature<'_>, surface: bool) -> Result<Vec<Reference>, TranslationError> {
        let listed = f.list("profiles");
        let entries: Vec<Section<'_>> = if listed.is_empty() {
            f.strings("sketches").into_iter().map(Section::Sketch).collect()
        } else {
            // The old loft took the listed profiles in place of the sketches.
            f.unused(&["sketches"]);
            listed.iter().map(section).collect::<Result<_, _>>()?
        };
        // Per section its references, and for a section of edges its edges and whether they chain into closed
        // loops: the old loft closed an open chain of edges along the rim of its sheet where another section is
        // closed.
        let mut sections: Vec<(Vec<Reference>, Option<Vec<EdgeId>>)> = Vec::new();
        let mut any_closed = !surface;
        for entry in entries {
            match entry {
                Section::Sketch(id) => {
                    let sketch = self.old_sketch(Some(id))?.clone();
                    if surface {
                        // A chain of curves of a planar sketch is closed where it bounds a region.
                        any_closed |= self.regions(&sketch).is_ok_and(|regions| !regions.is_empty());
                        sections.push((self.curves(&sketch, None)?, None));
                    } else {
                        sections.push((self.regions(&sketch)?, None));
                    }
                }
                Section::Edges(_) if !surface => return Err(unsupported("a solid loft through edges")),
                Section::Edges(edges) => {
                    let ids: Vec<EdgeId> = edges.iter().map(|e| self.edge_id(f, e)).collect::<Result<_, _>>()?;
                    any_closed |= closed_chains(self.state().world(), &ids);
                    let refs = ids.iter().map(|&e| self.edge_reference(e)).collect::<Result<_, _>>()?;
                    sections.push((refs, Some(ids)));
                }
            }
        }
        let mut profile = Vec::new();
        for (refs, ids) in sections {
            match ids {
                Some(ids) if any_closed && !closed_chains(self.state().world(), &ids) => {
                    let rim = rim_loop(self.state().world(), &ids)?;
                    for e in rim {
                        profile.push(self.edge_reference(e)?);
                    }
                }
                _ => profile.extend(refs),
            }
        }
        Ok(profile)
    }
}

/// Whether the edges `edges` join into chains that are all closed ([`World::edge_chains`]); a branch is no closed
/// chain.
fn closed_chains(world: &World, edges: &[EdgeId]) -> bool {
    world
        .edge_chains(edges)
        .is_ok_and(|chains| !chains.is_empty() && chains.iter().all(|c| c.chain.is_closed()))
}

/// The closed rim of a sheet that holds the open chain of the edges `edges`: the edges of their body with one lane
/// (its boundary), joined into chains, the closed one through the first of `edges`. The old loft closed an open
/// chain of picked edges so along the rim where another section of it was closed.
///
/// # Errors
/// [`TranslationError::Unsupported`] where the edges are no edges of a rim, or their rim does not close into one loop
/// through them.
///
/// # Cost
/// A pass over the edges of the body and the chaining of its rim, O(e log e).
fn rim_loop(world: &World, edges: &[EdgeId]) -> Result<Vec<EdgeId>, TranslationError> {
    let open_rim = || unsupported("an open section of edges whose rim does not close through it");
    let first = *edges.first().ok_or_else(open_rim)?;
    let body = world.edge(first).faces().next().ok_or_else(open_rim)?.body();
    let rim: Vec<EdgeId> = body
        .edges()
        .filter(|e| e.lanes().count() == 1)
        .map(|e| e.id())
        .collect();
    if !edges.iter().all(|e| rim.contains(e)) {
        return Err(open_rim());
    }
    let chains = world.edge_chains(&rim).map_err(|_| open_rim())?;
    let through = chains
        .into_iter()
        .find(|c| c.edges.contains(&first))
        .filter(|c| c.chain.is_closed() && edges.iter().all(|e| c.edges.contains(e)))
        .ok_or_else(open_rim)?;
    Ok(through.edges)
}

/// An entry of the old `profiles`.
enum Section<'a> {
    /// The sketch of this id.
    Sketch(&'a str),
    /// These edges.
    Edges(Vec<OldEdge>),
}

/// The entry `entry` of the old `profiles`: `{"sketch": id}` or `{"edges": [...]}`.
///
/// # Errors
/// [`TranslationError::Malformed`] for anything else and for an edge that is no edge reference;
/// [`TranslationError::Unsupported`] for a continuity of an edge this kernel does not know.
fn section<'a>(entry: &Fields<'a>) -> Result<Section<'a>, TranslationError> {
    if let Some(id) = entry.text("sketch") {
        return Ok(Section::Sketch(id));
    }
    if entry.get("edges").and_then(Value::as_array).is_some() {
        return Ok(Section::Edges(entry.edges("edges")?));
    }
    Err(TranslationError::Malformed(
        "a section of a loft that is neither a sketch nor edges".to_string(),
    ))
}

/// Whether an old field, as [`Fields::get`] gives it (none for `null`), sets something: present and not `false`.
fn set(value: Option<&Value>) -> bool {
    value.is_some_and(|v| v.as_bool() != Some(false))
}

/// The influence of the Loft for the old guides `guides` (see the module): that of each, all alike, to the next guide
/// where none is given (a missing or not textual `influence` or `tangency` is the default, as the old loft read it).
///
/// # Errors
/// [`TranslationError::Unsupported`] for the influence `global`, guides of different influences and a guide with a
/// tangency; [`TranslationError::Malformed`] for an influence or a tangency that is not one of the old names.
fn guide_influence(guides: &[Fields<'_>]) -> Result<GuideInfluence, TranslationError> {
    let mut all = None;
    for g in guides {
        match g.text("tangency") {
            None | Some("none") => {}
            Some("tangent" | "curvature") => return Err(unsupported("a guide tangent to the faces beside it")),
            Some(other) => return Err(TranslationError::Malformed(format!("the tangency {other} of a guide"))),
        }
        let influence = match g.text("influence") {
            None | Some("next") => GuideInfluence::ToNextGuide,
            Some("sharp") => GuideInfluence::ToNextSharp,
            Some("global") => return Err(unsupported("a guide of global influence")),
            Some(other) => return Err(TranslationError::Malformed(format!("the influence {other} of a guide"))),
        };
        if all.is_some_and(|a| a != influence) {
            return Err(unsupported("guides of different influences"));
        }
        all = Some(influence);
    }
    Ok(all.unwrap_or(GuideInfluence::ToNextGuide))
}

#[cfg(test)]
mod tests;
