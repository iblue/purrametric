# Interference detection: which bodies share volume

Status: draft, not signed off.

This document specifies interference detection: which pairs of solids of an assembly or of a multi-body part overlap, by how much volume and where, how touching is told apart from overlapping, what is reused of the Boolean, the broad phase, tolerances, costs, how the results are shown, and where the new behaviour differs from the earlier application's. Assemblies are in [assemblies.md](assemblies.md), mates in [mates.md](mates.md). How the code is documented is in [writing-docs.md](../writing-docs.md).

## Goal

The user asks which components (or bodies of a part) interfere, and gets the list of pairs with the volume each pair shares, can select a pair and see the shared region, and optionally sees the contacts as well. The earlier application had this (`interference.rs`, the dialog of pairs with volumes): it intersected pairs of lumps whose boxes overlapped and counted a pair with a volume of at most `LINEAR_RES × max(area, 1)` as touching. That threshold is not taken over (see the principle).

## Principle

**Two solids interfere if and only if they share volume, as the Boolean decides it: the region inside both is bounded by faces of each that lie inside the other. Where they meet only in faces, edges or points within the sum of their tolerances, they are in contact. Otherwise they are apart.**

1. The decision is the Boolean's classification at its tolerances, the same that decides whether a union or a subtraction changes anything (`BooleanResult::overlaps`: "whether it shares volume"). There is no volume threshold: a large flat face contact is contact however large its area, and a real overlap is interference however thin, as long as it is thicker than the tolerance.
2. The volume, the centroid and the region are measurements of the shared region, not part of the decision.
3. The same function serves assemblies and parts: it takes bodies, each in its World, with a rigid motion into a common frame.

### Cases

| Case | What the Boolean finds | Result |
|---|---|---|
| Apart: the gap exceeds the sum of the tolerances | no intersection events, no containment | not listed |
| Touch in a point | vertex events only, no face of either inside the other | contact: point |
| Touch along a curve (a cylinder on a plane, two edges) | edge events, no face inside | contact: curve, with its length |
| Touch in an area (coincident faces facing each other) | coincident faces of opposite sense | contact: area, with its area |
| Gap or penetration within the sum of the tolerances | the faces are merged as coincident | contact, as above |
| Overlap | faces of each inside the other | interference: volume, centroid, region |
| One inside the other | no intersection events; a point of one classifies inside the other | interference: the inner solid's volume |
| Identical or overlapping coincident faces of the same sense (two copies at one place) | coincident faces of the same sense bound the region | interference: their volume |
| Overlap and contact together (a press-fit pin against a shoulder) | both | interference, with the contacts listed beside it |
| Overlap of matching cosmetic threads (a screw at its major diameter in a hole at its minor diameter) | overlap inside the threads' annulus | thread engagement: its own category, not interference |
| A sheet with anything | — | not checked (open point 1) |
| A Boolean that fails on the pair | its error | undecided, with the error's code; never dropped and never counted as either |
| Bodies of one occurrence (a multi-body part) | as any pair | listed only with "include multi-body parts" |
| Two occurrences of one rigid sub-assembly | as any pair | listed unless "treat sub-assemblies as components" is on |
| Hidden or suppressed occurrences | — | excluded (hidden ones included with an option) |

Thread engagement: the pair carries cosmetic threads (`State::threads`) of the same designation, coaxial within the linear tolerance, one external and one internal, and every face of the shared region lies radially between the threads' minor and major diameters about the common axis (`compare_with_tolerance` of its radial range against both, with the faces' tolerances; `Within` lies inside). A region that reaches beyond the annulus is interference.

## Definition

The request names a scope and options; nothing is stored in a file (it is a command, not a feature).

```text
InterferenceRequest
  scope:   All | Selected(Vec<OccurrencePath or BodyReference>)
  options: { contacts: bool                       list contacts too
             sub_assemblies_as_components: bool
             multi_body: bool
             hidden: bool
             threads: bool }                      thread engagement as its own category (on) or as interference (off)

InterferencePair
  a, b:    (OccurrencePath, body Reference) in an assembly; body Reference in a part; a before b in the order of the scope
  kind:    Interference { volume (mm³), centroid (mm), region box }
         | Contact { kind: Point | Curve { length } | Area { area } }
         | ThreadEngagement { volume }
         | Undecided { error }
```

## Algorithm

### Function

One function in `pm-operations` (both parts and assemblies use it, and it is the Boolean's machinery):

`interference(items: &[Item { world: &World, body: BodyId, motion: Transform }], pairs to skip, options) -> Vec<InterferencePair>` with `motion` rigid. For a part all items share the part's World and the identity; for an assembly each item is a body of an occurrence's definition with the occurrence's pose. The assembly maps occurrences to items and results back to occurrences.

### Steps

1. **Boxes.** Per body an `OrientedBox` in its own coordinates (cached per definition revision for assemblies), grown by the body's tolerance (the largest tolerance of its edges, at least `LINEAR_RESOLUTION`); per item its box moved by its motion (a new method of `OrientedBox` in `pm-numerics` that rotates its axes and shifts its ranges under a rigid motion).
2. **Broad phase.** A `BoxTree` of the axis-aligned boxes of the moved oriented boxes; each item queries it; the pairs found are tested by the separating test of `OrientedBox` (`parts_from`, with the sum of the two tolerances). Pairs to skip (the same body; bodies of one occurrence without the multi-body option; occurrences inside one sub-assembly with that option) are dropped here.
3. **The pair in one World.** The Boolean works on bodies of one World. For two bodies of one World with the same motion (a part), the World is cloned (O(1)) and used as it is. Otherwise the clone of A's World receives B by `World::copy_body_from` and `World::transform_body` with the relative motion M_A⁻¹ ∘ M_B: A stays exact in its own coordinates, and only B is moved, once.
4. **Classification.** The Boolean's phases up to classification (candidates, events, cut curves, groups, imprint, classify) on the pair: which faces (and pieces of faces after imprinting) of each lie inside the other, which are coincident and with which sense, and which edges and vertices touch. A new entry point of the Boolean returns this as a shared region instead of assembling a body: the faces of A inside B, the faces of B inside A, the coincident faces of the same sense (once), and the contacts (coincident faces of opposite sense, touching edges and vertices). It is the same code as the Boolean's, stopped after classification, not a second implementation. Assembling the intersection body is not needed for the decision or the volume, so a pair whose intersection would not be manifold (two regions touching in an edge, `NotManifold`) is still decided.
5. **Decision.** The region's boundary is not empty → interference (or thread engagement, by the test above); else contacts → contact; else apart.
6. **Measurement.** Volume and centroid of the region by the divergence theorem over its boundary faces (each face's oriented integral, as `MassProperties` computes them for a body, over the region's faces with their senses), moved into the common frame for the centroid. Contact areas and lengths likewise by the measures of the faces and edges.
7. **Region for display**, only for the selected pair and on request: the region's faces tessellated in the common frame and sent as a view of its own.

Pairs are independent: they run in parallel on the pool and are written in the order of the scope (a before b, pairs sorted by a then b), so the result does not depend on the threads.

### Cache

Per pair the key is (the two definitions' revisions, the two bodies, the relative motion bit for bit). A pair whose key is unchanged returns its last result: the exact key gives exactly the result a recomputation would, so this is an optimization and is tested against recomputation. After a drag or a solve only the pairs of occurrences that moved relative to each other are computed again. Reusing results for relative motions that differ within a tolerance is not done: it would be a second decision beside the Boolean's.

### Tolerances

| Quantity | Comparison | Tolerance | `Within` |
|---|---|---|---|
| Boxes in the broad phase | growing each box | the body's tolerance, at least `LINEAR_RESOLUTION` | — (a conservative filter; nothing is decided here) |
| Gap, penetration, coincidence | the Boolean's own rules | the sum of the tolerances of the faces and edges involved | coincident: contact |
| Containment | the Boolean's point classification | its tolerance | on the boundary: the classification of the Boolean, which then has events |
| Thread annulus | `compare_with_tolerance` of radial extents with the minor and major radii | the faces' tolerances | inside the annulus |
| Coaxial threads | `is_parallel_within` and the distance of the axes | linear, over the thread's length | coaxial |

No tolerance is added for interference: what the Boolean calls coincident is contact, what it classifies inside is interference.

## Contracts

Per pair: `Undecided { error }` with the Boolean's error as its code (`Interference.Undecided.<the BooleanError path>`, e.g. `Interference.Undecided.IntersectionFailed`), the objects named in the error. For the request: `Interference.Unresolved { path }` (an occurrence of the scope that does not resolve), `Interference.NotSolid { body }` (a selected sheet, open point 1). Preconditions: each item's motion is rigid; each body is a closed solid of its World (`OpenOperand` otherwise, which is a bug of the caller).

## Costs

The broad phase costs O(n log n) for n bodies. The expensive part is the Boolean classification per candidate pair. In an assembly, mated neighbours touch, so the candidates are roughly every pair of mated components, two to three times the number of components; a realistic assembly of 300 components gives about 1,000 pairs. A pair's classification costs what the candidate and event phases of a Boolean cost on the faces near the other body (the Boolean's face box trees limit it to those), from under a millisecond for blocks to tens of milliseconds for curved faces meeting along long curves. The whole check is a command (seconds for a large assembly, divided by the cores of the pool), not something done per frame; the cache makes a repeated check after a drag cost only the moved pairs.

Memory per pair: the clone of A's World (O(1)), the copy of B (its faces and edges, released after the pair), and the imprinted faces. Results: a few dozen bytes per pair.

## UI

- **Command** Interference Detection on the tabs Assembly and Evaluate (for parts with several solids).
- **Page:** the scope (all, or the selected components or bodies), the options, a button Calculate; the result list: per pair the two components (as in the tree, `Label<k>`) or bodies, the kind and the volume; contacts and thread engagements in their own groups, undecided pairs with their error. Selecting a row shows the two occurrences, the rest translucent, and the region in the colour of interference (the kernel sends the region's mesh; the UI only draws it). The earlier application's dialog had the list of pairs and volumes.
- **i18n keys** (the earlier application's `interf.*` keys are the source): `command.interference`; `interf.title`, `interf.calculate`, `interf.scope.all`, `interf.scope.selected`, `interf.option.contacts`, `interf.option.subAssemblies`, `interf.option.multiBody`, `interf.option.hidden`, `interf.option.threads`, `interf.none`, `interf.group.interferences`, `interf.group.contacts`, `interf.group.threads`, `interf.group.undecided`, `interf.volume`, `interf.contact.point`, `interf.contact.curve`, `interf.contact.area`, `interf.length`, `interf.area`; `error.Interference.<code>`.

## Translation of old files

Interference results are not stored in old files, so nothing is translated. The new behaviour differs from the old in one way the user may notice: the old counted a pair as touching when its intersection's volume was at most `LINEAR_RES × max(area, 1)`; the new decides by the Boolean's classification. A shallow overlap (thicker than the tolerance, thinner than about the old threshold's ratio of volume to area) is now interference; a face contact whose old intersection happened to have a volume above the threshold (by noise in the old Boolean) is now contact.

## Tests

Unit tests of `interference` and of the classification entry point of the Boolean, each case of the table on blocks, cylinders and spheres: apart (a gap of twice the tolerance); point, curve and area contact, with the length and the area; overlap of two boxes with a known volume (2 × 3 × 4 = 24 mm³ within `MEASURE_ACCURACY` relative to the size) and centroid; containment; identical bodies; a press-fit pin (volume π(R² − r²)·L); overlap and contact together; a gap and a penetration of half the tolerance (contact) against twice the tolerance (apart; interference); an intersection that is not manifold (two boxes overlapping in two regions touching in an edge) still decided with its volume; matching cosmetic threads (thread engagement) against mismatched designations (interference).

Special cases against the general case: the part path (one World, identity) against the assembly path (copy and motion) for the same geometry; the cache against recomputation; the broad phase against testing every pair.

Invariance: the same pair under a random common rigid motion gives the same volume within `MEASURE_ACCURACY`; the order of the scope does not change the set of pairs; parallel and sequential runs give the same list.

Assembly tests: the translated assemblies of the earlier application ([assemblies.md](assemblies.md)) with their expected list of interferences and contacts.

## Open points

1. **Sheets.** Recommendation: solids only; a sheet crossing a solid could later be listed as a crossing with the length of the intersection curve.
2. **Contacts by default.** Recommendation: off; the list then shows only what overlaps, as the earlier application did.
3. **Thread engagement** needs the radial extent of a face about an axis (`pm-analysis`, a new function if no distance function gives it) and the threads' minor diameters (from the designation). Recommendation: in the first stage the option exists and is off when the data are missing; a thread pair then counts as interference.
4. **Clearance verification**: the same broad phase with grown boxes and `AnalysisWorld::come_within`; later.
5. **Collision during drag** ([mates.md](mates.md), open point 6): the same function on the moving mechanism per frame, with the cache, would be the basis.
6. **The classification entry point of the Boolean** is new public API of `pm-operations`; if its owners prefer, interference could call the full intersect Boolean instead and fall back to nothing on `NotManifold`. Recommendation: the entry point, because the decision must not depend on whether the shared region is manifold.

## Links to add

- README.md, list of features: Interference Detection under the entry for assemblies, and as a check for parts with several solids.
- The module documentation of the Boolean (`pm-operations`): the classification entry point serves interference detection.
- [assemblies.md](assemblies.md) and [mates.md](mates.md) link here (they do).
