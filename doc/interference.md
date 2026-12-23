# Interference detection: which bodies share volume

Status: signed off. Built for the bodies of a part (row 19 of [fwpart-compatibility.md](fwpart-compatibility.md)) and for the occurrences of an assembly (row 22). The corrections the build made to this design are in the text, each marked *Corrected while building*.

This document specifies interference detection: which pairs of solids of an assembly or of a multi-body part overlap, by how much volume and where, how touching is told apart from overlapping, what is reused of the Boolean, the broad phase, tolerances, costs, how the results are shown, and where the new behaviour differs from the earlier application's. Assemblies are in [assemblies.md](assemblies.md), mates in [mates.md](mates.md). How the code is documented is in [writing-docs.md](writing-docs.md).

## Goal

The user asks which components (or bodies of a part) interfere, and gets the list of pairs with the volume each pair shares, can select a pair and see the shared region, and optionally sees the contacts as well. The earlier application had this (`interference.rs`, the dialog of pairs with volumes): it intersected pairs of lumps whose boxes overlapped and counted a pair with a volume of at most `LINEAR_RES × max(area, 1)` as touching. That threshold is not taken over (see the principle).

## Principle

**Two solids interfere if and only if they share volume, as the Boolean decides it: the region inside both is bounded by faces of each that lie inside the other. Where they meet only in faces, edges or points within the sum of their tolerances, they are in contact. Otherwise they are apart.**

1. The decision is the Boolean's classification at its tolerances, the same that decides whether a union or a subtraction changes anything (`BooleanResult::overlaps`: "whether it shares volume"). There is no volume threshold: a large flat face contact is contact however large its area, and a real overlap is interference however thin, as long as it is thicker than the tolerance.
2. The volume, the centroid and the region are measurements of the shared region, not part of the decision.
3. The same function serves assemblies and parts: it takes bodies, each in its World, with a rigid motion into a common frame.
4. *Corrected while building* (the draft named the kinds of contact, not the rule that picks one): a place where the boundaries meet and no piece of the shared region lies is a contact. The kind of a pair's contact is the largest dimension among those places (area, then curve, then point), its measure the sum over the places of that dimension. A place on the boundary of the region bounds it and is no contact: the circle where a pin pressed into a hole leaves the plate, the line where a cylinder touches the wall of a box from inside.

### Contacts

The candidates come from the Boolean's classification of the pair; the rule above decides among them.

| Place where the boundaries meet | Source in the classification | A contact where |
|---|---|---|
| pieces of each lying on the other with opposite sense | the pieces of the first solid classified on the second with opposite sense | always: an area, which bounds no region (the materials lie on either side of it) |
| a cut edge and its counterpart, imprinted | the pairs of edges the imprint made | no face at either edge is a piece of the region: a curve, its length that of the first edge |
| a tangential cut piece that is not imprinted (a mere touch along a curve) | the pieces of the arrangement that the imprint did not take | no piece of the region carries its middle: a curve |
| a group of points of the arrangement, or a point where two surfaces touch | the groups and the touches of the arrangement | no piece of the region carries it: a point |

"Carries" is the test the Boolean's assembly uses for a point on a face: within the touch tolerance of its surface and not outside its boundary.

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
| Overlap and contact together (a press-fit pin against a shoulder) | both | interference and contact: the pair is listed twice, once as each (*corrected while building*: the draft did not say how a pair of both kinds is listed) |
| A screw modelled at its major diameter in a tapped hole | overlap in the annulus of the thread | interference, with its volume: the kernel knows the thread of the hole but none on the screw (section Not part of this design) |
| A sheet with anything | — | not checked: only volume interferes. A sheet in the scope `All` is passed over; a selected sheet is refused with `Interference.NotSolid` |
| A Boolean that fails on the pair | its error | undecided, with the error's code; never dropped and never counted as either |
| A measure of the region that does not converge | — | undecided, `Interference.Undecided.Measure` (*corrected while building*: the draft had no case for it) |
| Bodies of one occurrence (a multi-body part) | as any pair | listed only with "include multi-body parts" (off in an assembly). In a part every pair of its bodies is checked, without an option: the check of a part is the check of its bodies |
| Two occurrences of one rigid sub-assembly | as any pair | listed unless "treat sub-assemblies as components" is on |
| Hidden or suppressed occurrences | — | excluded (hidden ones included with an option) |

## Definition

The request names a scope and options; nothing is stored in a file (it is a command, not a feature).

```text
InterferenceRequest
  scope:   All | Selected(Vec<OccurrencePath or BodyReference>)
  options: { contacts: bool                       list contacts too, off by default: the list then shows what
                                                  overlaps, as the earlier application's did
             sub_assemblies_as_components: bool
             multi_body: bool
             hidden: bool }

InterferencePair
  a, b:    (OccurrencePath, body Reference) in an assembly; body Reference in a part; a before b in the order of the scope
  kind:    Interference { volume (mm³), centroid (mm), region box }
         | Contact { kind: Point | Curve { length } | Area { area } }
         | Undecided { error }
```

A pair that shares volume and touches beside it comes twice, once with each kind. For a part the request is `Interference { bodies, contacts }` (no bodies: every solid of the part) and `InterferenceRegion { a, b, quality }` for the region of a pair; the answers are `BodyInterferenceView` and `InterferenceRegionView` (`pm-protocol`). For an assembly the requests are `AssemblyRequest::Interference { scope: [path], options: { contacts, subAssemblies, multiBody, hidden } }` (no path: every occurrence) and `AssemblyRequest::InterferenceRegion { a, b, quality }` with each solid as `{ path, body }`, its body named as in the meshes of its definition; the answers are `AssemblyInterferenceView` and the same `InterferenceRegionView`, in the coordinates of the root.

*Corrected while building:* the scope of an assembly names occurrences only. A path takes the occurrence and every occurrence under it, so that a sub-assembly picked checks its components; a body of an occurrence is not named in the scope, as the user picks components, and `Interference.NotSolid` remains the refusal of a part. The poses are the solved poses in the root, not those of an exploded view shown.

## Algorithm

### Function

One function in `pm-operations` (both parts and assemblies use it, and it is the Boolean's machinery):

`interference(solids: &[InterferenceSolid { world: &World, body: BodyId }], frames: &[InterferenceFrame { within: Option<usize>, motion: Transform }], items: &[InterferenceItem { solid, frame: Option<usize>, motion: Transform, group: Option<usize> }], contacts: bool, cache: &mut InterferenceCache) -> Vec<InterferencePair>` with every `motion` rigid. For a part all items share the part's World and the identity, and there are no frames; for an assembly each occurrence is a frame within that of the sub-assembly it lies in, and each item is a body of an occurrence's definition at the occurrence's pose in its assembly. Two items of one group are not checked against each other: that is how the pairs to skip are named. The assembly maps occurrences to items and results back to occurrences (`AssemblyDocument::interference` in `pm-assembly`, each solid of a definition handed over once however many occurrences place it). `pair_region` gives the region of one pair in the common frame, for display (`AssemblyDocument::interference_region` for two solids of occurrences).

*Corrected while building* (the draft listed the pairs to skip as cases, not the rule that names them): an occurrence whose inside is not checked is a sub-assembly taken as one component ("treat sub-assemblies as components") or, without "include multi-body parts", the occurrence of a part, whose bodies are then one component. The group of a solid is the outermost such occurrence on its path, none where there is none. As every sub-assembly is taken as a component with that option, the outermost one on a path longer than one name is its first component. The table of the cases:

| Sub-assemblies as components | Multi-body | Group of a solid of a component of the root | Group of a solid inside a sub-assembly |
|---|---|---|---|
| off | off | its occurrence | its occurrence |
| off | on | none | none |
| on | off | its occurrence | the sub-assembly of the root it lies in |
| on | on | none | the sub-assembly of the root it lies in |

### Steps

1. **Boxes.** Per body an `OrientedBox` in its own coordinates, grown by the body's tolerance (the largest tolerance of its edges, at least `LINEAR_RESOLUTION`); per item its box moved by its motion (`OrientedBox::moved` in `pm-numerics`, which rotates its axes and shifts its ranges under a rigid motion). *Corrected while building:* the boxes are computed per call, not cached per definition revision: the box of a body is linear in its faces, far below the classification of one pair, and a cache would need the revisions of the definitions as a key of its own.
2. **Broad phase.** A `BoxTree` of the axis-aligned boxes of the moved oriented boxes; each item queries it; the pairs found are tested by the separating test of `OrientedBox` (`parts_from`). *Corrected while building:* each box is grown by its own body's tolerance and the test parts at a gap of 0, which is the same as the sum of the two tolerances. Pairs to skip (the same body; items of one group: bodies of one occurrence without the multi-body option, occurrences inside one sub-assembly with that option) are dropped here.
3. **Different pairs.** Two items meet by their relative motion. It is taken in the innermost frame that holds both, so for two solids of one sub-assembly from their poses in it, never through the root: composed through the root, the same two solids would have a relative motion that differs in its last bits at every occurrence. Pairs of the same two solids at the same relative motion, bit for bit, are one question and are asked once: what a sub-assembly holds is decided once, however often it is placed. Two relative motions that differ in a bit stay two questions (section Cache). In an assembly without sub-assemblies, whose components were placed one by one, the poses are rounded one by one, and pairs that look alike are different pairs.
4. **Proof of being apart.** Most pairs the boxes of whole solids leave are apart: a screw in the hollow of a housing, a shaft in its bore with a gap. `EnclosedBody` in `pm-face-algorithms` proves it without a Boolean: the faces of a solid in pieces of their parameter planes, each with an oriented box, laid out on demand in the coordinates of the solid and kept for all pairs of the check. Two faces are apart where every pair of their pieces parts by more than twice the sum of the tolerances of both solids, a piece that lies beside its face (in a hole of it) left out. Two solids are apart where every two faces are, and no shell of either lies in the other, which one point per shell decides, as the shells are connected and nothing of the boundaries meets. Such a pair is decided: the Boolean would find no event, and its classification by a point of each region would say outside. Any other pair goes to the Boolean with the list of the faces that may meet (`EnclosedBody::near_faces`), which leaves the pairs of faces proven apart, with their edges and vertices, unasked; of two parts with a hundred faces each that touch in one, that is all but a few. The proof is one-sided: what it leaves open (faces that meet, a gap within the tolerances or one that would take too many pieces, a solid that is not closed) the Boolean decides as before. So it has no threshold that changes an answer, and it is tested against the classification that is asked everything. One answer can become better: a pair of faces far apart whose intersection does not converge left the pair of solids undecided, and is no longer asked.
5. **The pair in one World.** The Boolean works on bodies of one World. For two bodies of one World with the same motion (a part), the World is cloned (O(1)) and used as it is. Otherwise the clone of one World receives the other body by `World::copy_body_from` and `World::transform_body` with the relative motion: the body of the cloned World stays exact in its own coordinates, and only the other is moved, once. *Corrected while building:* the World cloned is the one with the larger bound of the local tolerances (A's on a tie), not always A's, so that the copied body keeps its tolerances.
6. **Classification.** The Boolean's phases up to classification (candidates, events, cut curves, groups, imprint, classify) on the pair: which faces (and pieces of faces after imprinting) of each lie inside the other, which are coincident and with which sense, and which edges and vertices touch. A new entry point of the Boolean, public in `pm-operations` (`OperationsWorld::shared_region(a, b) -> SharedRegion { faces, contacts }`), returns this as a shared region instead of assembling a body: the faces of A inside B, the faces of B inside A, the coincident faces of the same sense (once), and the contacts (coincident faces of opposite sense, touching edges and vertices). It is the same code as the Boolean's, stopped after classification, not a second implementation. The check gives it the pairs of faces that may meet (step 4); every other caller asks all. Assembling the intersection body is not needed for the decision or the volume, so a pair whose intersection would not be manifold (two regions touching in an edge, `NotManifold`) is still decided. Rejected: calling the intersecting Boolean and measuring its body. The answer would then depend on whether the shared region can be assembled into a manifold body, which has nothing to do with whether the solids share volume, and such a pair could only be reported as undecided.
7. **Decision.** The region's boundary is not empty → interference; else contacts → contact; else apart.
8. **Measurement.** Volume and centroid of the region by the divergence theorem over its boundary faces (`AnalysisWorld::enclosed_mass_properties` in `pm-analysis`: each face's oriented integral, as `MassProperties` computes them for a body, over the region's faces with their senses, to `MEASURE_ACCURACY` times the cube of the diagonal of their box), moved into the common frame for the centroid. Contact areas and lengths likewise by the measures of the faces and of the curves over their ranges.
9. **Region for display**, only for the selected pair and on request: the region's faces and the faces of its area contacts tessellated in the common frame, its contact curves as polylines and its contact points, sent as the answer of a request of its own.

The different pairs are independent: they run in parallel on the pool, and the pairs are written in the order of the scope (a before b, pairs sorted by a then b), so the result does not depend on the threads.

### Cache

Per pair the key is (the two bodies, the relative motion bit for bit, whether contacts are asked for), and an entry holds the two Worlds it was computed from. A pair whose key is unchanged and whose two Worlds are the same versions (`World::same_version`) returns its last result: the exact key gives exactly the result a recomputation would, so this is an optimization and is tested against recomputation. After a drag or a solve only the pairs of occurrences that moved relative to each other are computed again. Reusing results for relative motions that differ within a tolerance is not done: it would be a second decision beside the Boolean's.

*Corrected while building:* the draft keyed the cache by the revisions of the definitions. A World has no revision number of its own; a clone of it shares its storage, and `World::same_version` tells whether two Worlds are one version, so the entry keeps the clones (O(1) each) instead of a number that would have to be kept in step with every edit. The cache holds the pairs of the last call only, so that it does not grow with the history of the session. Two solids of one sub-assembly keep their relative motion bit for bit when the sub-assembly moves (Steps, step 3), so they hit the cache; a common motion of two components of the root hits it only where the relative motion comes out the same bit for bit, which a composition of poses does not promise. Such a pair is then computed again, which is correct and only costs time.

### Tolerances

| Quantity | Comparison | Tolerance | `Within` |
|---|---|---|---|
| Boxes in the broad phase | growing each box | the body's tolerance, at least `LINEAR_RESOLUTION` | — (a conservative filter; nothing is decided here) |
| Gap, penetration, coincidence | the Boolean's own rules | the sum of the tolerances of the faces and edges involved | coincident: contact |
| Proof of being apart | the gap of two oriented boxes | twice the sum of the tolerances of both solids: an edge or a vertex lies within its tolerance of the surfaces the boxes hold, and two objects meet within the sum of their tolerances | not proven: the Boolean decides |
| Containment | the Boolean's point classification | its tolerance | on the boundary: the classification of the Boolean, which then has events |

No tolerance is added for interference: what the Boolean calls coincident is contact, what it classifies inside is interference.

## Contracts

Per pair: `Undecided { error }` with the Boolean's error as its code (`Interference.Undecided.Operation.Boolean.<the BooleanError path>`, e.g. `Interference.Undecided.Operation.Boolean.IntersectionFailed.Tangential`: the code the Boolean has in a feature, wrapped, so that the UI words it with the same text), the objects named in the error; `Interference.Undecided.Measure` where a measure of the region does not converge. For the request: `Reference.Lost` with the path up to its first name that names no occurrence, for a path of the scope that does not resolve; `Interference.NotSolid { body }` (a selected sheet of a part). For the region of a pair of an assembly: the codes of a reference through the path (`Reference.Lost`, `Reference.Suppressed`, `Component.NotAPart`), `Reference.Lost` for a body its definition does not have, `Reference.WrongKind` for a sheet, and the code of the undecided pair (`AssemblyError::InterferenceUndecided`).

*Corrected while building:* the draft had `Interference.Unresolved { path }` for a path of the scope that does not resolve. The assembly has a code for exactly that failure, which a reference through the same path gives (`AssemblyError::ComponentLost`, `Reference.Lost`), so the check takes it instead of a second code for the same thing. The objects of a classification that fails are named in the World of the pair, where the pieces the imprint made live, for the list and for the region alike (`Undecided::Classification`, the error of `pair_region`); the region of a part first named them in the part's World, which does not hold those pieces. Preconditions: each item's motion is rigid; each body is a solid of its World. *Corrected while building:* a solid that is not closed (`OpenOperand`) leaves the pair undecided instead of being a bug of the caller: whether a solid is closed is a property of the model, which the caller cannot promise for every body of a part.

## Costs

The broad phase costs O(n log n) for n bodies. A pair it leaves costs a lookup of its key; a different pair the proof that it is apart: at most 1,024 tests of two oriented boxes per pair of faces and 16,384 per pair of solids, a fraction of a millisecond where few faces meet, and the pieces it lays out, which stay with their solid (about 250 bytes each, for the length of the check), so that a housing with a hundred parts in it is laid out once. The expensive part is the Boolean classification of the pairs that proof leaves open: those whose boundaries really come near each other. In an assembly, mated neighbours touch, so the candidates are roughly every pair of mated components, two to three times the number of components; a realistic assembly of 300 components gives about 1,000 pairs. A pair's classification costs what the candidate and event phases of a Boolean cost on the faces near the other body (those the proof left open), from under a millisecond for blocks to tens of milliseconds for curved faces meeting along long curves. The whole check is a command (seconds for a large assembly, divided by the cores of the pool), not something done per frame; the cache makes a repeated check after a drag cost only the moved pairs.

Memory per pair: the clone of A's World (O(1)), the copy of B (its faces and edges, released after the pair), and the imprinted faces. Results: a few dozen bytes per pair.

## UI

- **Command** Interference Detection on the tabs Assembly and Evaluate (for parts with several solids).
- **Page:** the scope (all, or the selected components or bodies), the options, a button Calculate; the result list: per pair the two components (as in the tree, `Label<k>`) or bodies, the kind and the volume; contacts in their own group, undecided pairs with their error. Selecting a row shows the two occurrences, the rest faded, and the region in the colour of interference (the kernel sends the region's mesh; the UI only draws it). The earlier application's dialog had the list of pairs and volumes.
- **The page of an assembly** (built, the page Interference Detection of the feature settings, from the panel Tools of the Assembly tab): the scope (every occurrence, or the components picked in the 3D view or the tree, the selection taken when the page opens), the four options, Calculate. The list is of the assembly as it was when asked and is gone once it changes; a solid is named by its occurrence as in the tree (`Label<k>`), with its body's name where the check took several solids of that occurrence. A chosen row shows the region of its pair as on the page of a part, the two occurrences as they are and every other occurrence faded; while no pair is chosen the components picked show as selected. OK and Cancel close the page: the check changes nothing. *Corrected while building:* the emphasis of the view is per occurrence, so the two bodies of a multi-body part are shown with their whole occurrence.
- **The page of a part** (built, `InterferencePanel` on the Evaluate tab): the scope (every solid of the applied part, or the bodies owning the selection), the option to list contacts, Calculate. The other options are an assembly's: in a part every pair of bodies is checked, and a part has no sub-assemblies and no hidden occurrences. The list is of the part as it was when asked; once the part changes it is gone until Calculate asks again. A chosen row asks for the region of its pair: the faces of what the two share as translucent red areas, seen faintly through the two solids that enclose them, where they touch in amber (areas, curves, points), and the rest of the model faded. *Corrected while building:* "translucent" became faded, as the 3D view shows what a page works on; the region inside the two solids is seen through them, which is what translucency was for.
- **i18n keys** of the assembly's page, *added while building*: `interf.scopeComponents`, `interf.scope.assembly`, `interf.scope.components`, `interf.components`, `interf.pickComponents`, `interf.solid`; its command takes the label and the tip of the part's.
- **i18n keys** (the earlier application's `interf.*` keys are the source): `command.interference`, `tip.interference`; `interf.check`, `interf.scope`, `interf.scope.all`, `interf.scope.selected`, `interf.pickBodies`, `interf.option.contacts`, `interf.calculate`, `interf.pending`, `interf.unavailable`, `interf.none`, `interf.noContacts`, `interf.group.interferences`, `interf.group.contacts`, `interf.group.undecided`, `interf.pair`, `interf.volume`, `interf.contact.point`, `interf.contact.curve`, `interf.contact.area`, `interf.regionPending`; for the assembly `interf.option.subAssemblies`, `interf.option.multiBody`, `interf.option.hidden`; `error.Interference.<code>`, where `error.Interference.Undecided` wraps the Boolean's message. *Corrected while building:* `interf.title`, `interf.length` and `interf.area` were dropped (the title is the command's, the measures stand in the texts of the contacts).
- **Icon** `interference`: two grey cubes of the isometric family overlapping, the block they share in the accent.

## Translation of old files

Interference results are not stored in old files, so nothing is translated. The new behaviour differs from the old in one way the user may notice: the old counted a pair as touching when its intersection's volume was at most `LINEAR_RES × max(area, 1)`; the new decides by the Boolean's classification. A shallow overlap (thicker than the tolerance, thinner than about the old threshold's ratio of volume to area) is now interference; a face contact whose old intersection happened to have a volume above the threshold (by noise in the old Boolean) is now contact.

## Tests

Unit tests of `interference` and of the classification entry point of the Boolean, each case of the table on blocks, cylinders and spheres: apart (a gap of twice the tolerance); point, curve and area contact, with the length and the area; overlap of two boxes with a known volume (2 × 3 × 4 = 24 mm³ within `MEASURE_ACCURACY` relative to the size) and centroid; containment; identical bodies; a press-fit pin (volume π(R² − r²)·L); overlap and contact together; a gap and a penetration of half the tolerance (contact) against twice the tolerance (apart; interference); an intersection that is not manifold (two boxes overlapping in two regions touching in an edge) still decided with its volume; a sheet passed over in the scope `All` and refused when selected.

Special cases against the general case: the part path (one World, identity) against the assembly path (copy and motion) for the same geometry; the cache against recomputation; the broad phase against testing every pair.

Invariance: the same pair under a random common rigid motion gives the same volume within `MEASURE_ACCURACY`; the order of the scope does not change the set of pairs; parallel and sequential runs give the same list.

Assembly tests: the translated assemblies of the earlier application ([assemblies.md](assemblies.md)) with their expected list of interferences and contacts. *Not built:* the corpus files of the old assemblies have no located block yet, so they are not translated (see [assemblies.md](assemblies.md), Translation of old files); the assembly path is tested on assemblies built in the tests instead: the scope, the options and their groups, suppressed and hidden occurrences, a sub-assembly, a mirror image, the cache after a component moved, the region and its refusals, and the pair of the assembly against the operations' check of the same two solids.

## Not part of this design

- **Thread engagement as its own category.** The rule would be: the pair carries threads of the same designation, coaxial, one external and one internal, and every face of the shared region lies radially between their minor and major diameters; a region that reaches beyond is interference. This kernel has cosmetic threads on holes only (`ThreadEntry`, made by the Hole), none on the outside of a cylinder, so the rule has nothing to test on the screw. It comes with external cosmetic threads; until then such a pair is interference, with its volume, as in the earlier application.
- **A sheet crossing a solid,** listed as a crossing with the length of the intersection curve.
- **Clearance verification** (pairs closer than a given clearance). It would use the same broad phase with grown boxes and `AnalysisWorld::come_within`.
- **Collision during a drag** ([mates.md](mates.md)). This function on the moving mechanism per frame, with the cache, would be its basis.

## Open points

- **Equal parts at nearly equal relative poses.** In a flat assembly the pose of every component is rounded by itself, so the same two parts at the same relative pose differ in the last bits and are asked again each time (Measurements: four legs flat cost five times what they cost as sub-assemblies). Taking poses within the tolerance as equal would decide them once, but it would be a second decision beside the Boolean's: two pairs a hair apart can differ in whether they touch. Not built; it is the user's choice.
- **Two searches by boxes.** `EnclosedBody` (step 4) and `EnclosedSurface` of `pm-geometric-algorithms` both walk pairs of boxes and split the larger. They keep different trees: that of `EnclosedSurface` refines its patches while it is asked, so that its answers depend on the questions before and one thread owns it, and it knows no motion between the two; that of `EnclosedBody` is read by all threads, answers alike in any order, and takes about 250 bytes per piece instead of up to 5 KB. One search over both trees, with the trees behind an interface, would remove the repetition of the walk.

What the draft asked is decided in the text: solids only (the row of the sheet in "Cases"); contacts are listed on request ("Definition"); the Boolean gets an entry point that stops after classification ("Steps", step 6).

## Links to add

- README.md, list of features: Interference Detection under the entry for assemblies (with row 22), and as a check for parts with several solids (added).
- The module documentation of the Boolean (`pm-operations`): the classification entry point serves interference detection (added).
- [assemblies.md](assemblies.md) and [mates.md](mates.md) link here (they do).

## Measurements

Measured on 2026-12-10 with a release build on a machine of 16 threads, the check of a part (`interference` over its solids at the identity, contacts not asked for), each time a new cache unless said otherwise:

| Check | Time |
|---|---|
| two blocks overlapping in a box | 0.77 ms |
| two cylinders of radius 10 crossing at right angles (curved walls meeting along two intersection curves) | 0.85 ms |
| a pin pressed into the hole of a plate | 1.3 ms |
| two balls overlapping | 4.8 ms |
| 5 × 5 blocks, each overlapping its eight neighbours: 72 pairs | 6.6 ms; again from the cache 0.33 ms |
| 10 × 10 blocks: 342 pairs | 28 ms; again from the cache 1.9 ms |
| 20 × 20 blocks: 1,482 pairs | 118 ms; again from the cache 11 ms |

A pair of blocks alone costs under a millisecond, as the costs section expects, and 0.08 ms of wall time per pair in the largest grid, whose pairs run in parallel; the curved pairs measured stay in the low milliseconds, below the tens of milliseconds the costs section allows for curved faces. A check served from the cache still computes the boxes and the broad phase and compares the versions of the Worlds; it costs about a tenth of the first.

The check of an assembly (`AssemblyDocument::interference`, row 22), measured the same way on 2026-12-10: no translated assembly of the earlier application is available (section Tests), so an assembly of the size the costs section names stands in for it. 300 occurrences of one block of 20 × 10 × 5 mm in a grid of 15 rows and 20 columns, each overlapping its neighbours in its row by 2 mm and touching those in its column and on its diagonals, checked with the contacts: 1,097 pairs (285 that share volume, 812 that touch).

| Check | Time |
|---|---|
| every occurrence, a new cache | 114 to 144 ms over four runs |
| again after one occurrence moved, from the cache of the first | 4.0 to 4.4 ms |

A pair of the assembly costs about what a pair of blocks of a part costs (0.1 ms of wall time per pair on 16 threads, against 0.08 ms in the grid of 400 blocks of a part), and the number of pairs is the one the costs section estimates for 300 components. After a move the cache serves every pair but the three of the moved occurrence, and the check costs about a thirtieth of the first: the broad phase, the comparison of versions and those three pairs.

The assemblies of a robot, measured on 2026-12-22 and 2026-12-23 with a release build without link-time optimization, contacts not asked for, a new cache each time. The machine was busy with other builds, so the times scatter by up to a third; the work does not depend on the load. "Before" asks the Boolean about every pair of solids the boxes leave, about all their faces.

| Assembly | Threads | Before | Now | Pairs the boxes leave | Pairs for the Boolean |
|---|---|---|---|---|---|
| a joint of 205 solids | 1 | 2.3 s | 1.7 s | | 155 |
| | 4 | 0.68 s | 0.44 s | | |
| a leg of 698 solids | 1 | 49 s | 6.3 s | 2,457 | 554 |
| | 4 | 16 s | 1.7 s | | |
| four legs as sub-assemblies, 2,792 solids | 1 | | 5.9 s | | 554 |
| | 4 | | 1.7 s | | |
| four legs flat in one assembly, 2,792 solids | 1 | | 32 s | | 2,191 |

Two things made the leg slow. A vertex near a lofted Face was projected onto the whole Surface to learn that it does not lie on it, which was 84% of the time; the question now ends at the boxes of the Surface where these are beyond the reach (`project_within`). And four fifths of the pairs whose boxes meet are apart, each found out by a Boolean that laid out the same large part again; that is the proof of step 4. A sub-assembly placed four times is decided once (`InterferenceFrame`); in a flat assembly, whose poses are rounded one by one, equal parts at equal relative poses differ in the last bits and are asked each time.

How many pairs of pieces a pair of faces is given hardly matters: between 128 and 2,048 the processor cycles of the check of the leg and the joint change by less than a tenth, as what the proof saves the Boolean it spends itself.

The lists are the same bit for bit as before, volumes, centroids and contacts, for the joint, the leg and five variants of them with components moved so that up to 698 pairs overlap. `assembly_bench` measures an assembly file ([development.md](development.md)).
