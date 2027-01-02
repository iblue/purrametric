# Names: the index of a state

## Goal

A reference names an object of an earlier state; resolving it relates its name to the names of the objects of the state now (`Name::relate`) and takes those that are not `Disjoint`. Relating to every object of a state costs a relation per object; the index of a state (`NameIndex`) offers the few that can relate, so that a reference is resolved in the time of a lookup. The index is an optimization of that general case and nothing more: it may offer objects that `relate` then finds `Disjoint`, it never leaves out one that `relate` would not. Merged names, whose parts the index has to find, come from stretches several entities share ([thin-features.md](thin-features.md#shared-with-the-regions-one-arrangement-for-entities-and-for-any-named-curves), [surface-features.md](surface-features.md#4-names)) and from Faces that a Boolean joins.

## Principle

**The index offers every object that `Name::relate` does not find `Disjoint`, and `relate` decides.** An object is found through the elements of its name, not through the product of their variants. Every name has a set of **keys**, defined by the structure of the name, so that two names that `relate` does not find `Disjoint` share a key; a **query** of a reference asks, for each element of the reference that `relate` requires a partner for, the objects under any key of that element, and intersects over the elements. Its answer is a superset of the related objects. Nothing is left out above a limit: where a bound is needed, it bounds the cost (a coarser key that every related name also has), never what is found.

`Name::relate` is not changed by the index. The keys and the query are taken of the root of a name (every link stripped, also the links of embedded names), as the old roots were: `relate` compares the stems first and the links only where the stems are not `Disjoint`, so a link never makes two names related that their roots are not. One place compares the names themselves differently from their roots: a vertex takes the merged objects around it apart, but a merged object that carries a link (a piece of a merged face) stays one object there, while its root is merged again. The query of a vertex therefore asks for a merged object around it through any of its parts, which holds in both cases (see the cases below).

## Coincident members on different Bodies

The feature assigns names before the index records them. A group of same-named Faces, Edges or Vertices normally takes its distinguishing names from immediate neighbours. Names common to every member and names already marked ambiguous carry no information. For equal neighbourhoods the bounding boxes in the feature frame give the order. The order of IDs cannot establish a reference to coincident members.

Two Bodies can share a geometric boundary. For example, a cut through a circular join can leave one copy of the ring on each Body. Neither ring has end Vertices, and their boxes agree. Two independently extruded sheets can also contain coincident Faces. Use the Face names of their respective Bodies as a second neighbourhood in these cases. The Body names themselves may still depend on the names being assigned. All neighbourhoods use the names at the beginning of the naming step.

| Evidence | Assignment |
|---|---|
| Local names and boxes distinguish the group | Keep the local keys. |
| All members belong to one Body | Keep unresolved members ambiguous. |
| Different Bodies, with distinguishing Face names | Recompute the unresolved keys with those names, excluding shared and ambiguous names. Accept the ranking only if it resolves at least one member and preserves every previously reliable key. |
| No improvement or a change to an already reliable key | Keep the local keys and refuse references to the remaining ambiguous members. |

The ordinary path scans the m keys once. Only an unresolved group across Bodies needs another ranking. Gathering the Body neighbourhoods scans the Faces of the World per member. Sorting and comparing up to F Face names per Body costs O(m F log F) time and O(m F) temporary space in addition to ranking. The index and the stored link format are unchanged.

## Members that were joined

Several objects of one name are a group, and a reference holds the group of its time: the key and the box of each member. Where a later version of a part, or of the kernel, makes one object of them, e.g. one Edge of two that lay along one Curve and met where its range starts, a reference to one of them has to find the whole. `SplitGroup::choose` asks for the neighbourhood first; among the members it does not tell apart, the box decides:

| The box of the member today is | It is |
|---|---|
| the hull of the boxes of all the candidates, and that of none of them alone | all of them in one (`Choice::Joined`); each of them lies in it (`Relation::Contains`) |
| the hull, and one candidate reaches around all the others (two circles about one centre, a long arc beside a short one within its box) | that one candidate. A reference to another one is lost: the object can be the one that was left over as well as the joined one, and nothing stored tells which |
| nearest to one candidate by a clear margin | that candidate |
| anything else | unclear, and the feature fails |

The numbers of two boxes count as equal within 1/500 of the diagonal of the hull, as they do for the order of a group: the box of a Curve is a bound on it and moves with its nodes.

## The direction of an Edge

An Edge runs along its Curve, and later features read which way: an unequal chamfer takes its first width on the right of the first Edge of its set and its second on the left. The name says which Edge a feature means, so the direction has to stay with the name. An operation that builds an Edge anew does not see to that by itself: the Edge between two moved Faces is a new intersection, which runs the way it was constructed.

**Rule: a new Edge with the name of an Edge of the input has the Face on its left that this Edge had on its left**, seen from outside the material. The naming applies it at the end of every feature, when the Edges have their names (`keep_directions` in `Namer`), and turns the Edge around with its Lanes where the Face lies on the other side (`World::reverse_edge`).

| New Edge | Direction |
|---|---|
| no Edge of the input has its name: the inner side of a Hollow, an Edge a cut creates | as the operation built it |
| an Edge of the input has its name, and both border a Face of one name | the Face stays on its side, wherever both have moved |
| that Face was turned over where it lies, as the outside of a tool becomes the wall of a pocket | as the operation built it: the Face has exchanged the sides of all its Edges, and the Edges have stayed |
| one Face lies on both sides of the Edge: a slit, a meridian of a torus | as the operation built it |

**Decided on 2026-12-24**, after an unequal chamfer behind a Move Face had come out with its widths exchanged. The rule stands in the naming and not in the operations, because there it holds for all of them: Move Face, Draft, Extend Surface and the rounds that a Fillet or a Move Face takes out and rolls again all turned Edges around, each at a place of its own. It costs one lookup per new Edge.

**What it changes in parts saved before.** Behind a feature that had turned an Edge around, whatever reads the direction of that Edge now reads the other one:

| Saved behind the turned Edge | From now on |
|---|---|
| an unequal chamfer on it | its two widths change sides, to where they would have been without the feature in between |
| a place on the round over it, stored as a share of the data of the round (`CarriedParameters` with `ranges`, in files since 2026-12-04): the origin of a Surface Sketch | the place lies turned by half a turn on the round, because the parameters of a round run along its Edge |
| the same as bare values of the parameters, in older files | the same where the values still lie on the round; where they lie beyond its data the sketch fails with a lost reference (`ReferenceError::Lost`) and has to be placed again |

Of the 1,372 part tests one held such a place, as bare values beyond the data; it now stores the same point in the new parameters. There is no flag in the file that would keep the old direction for old parts: the direction such a part was saved with is the accident the rule removes, and it could change with any edit upstream.

It does not reach further than the names. Turning every Edge of a skin into the direction of the Edge it is the image of, those of the inner side of a Hollow too, was tried and dropped: which piece of a divided Face keeps its ID and its name can still depend on the direction of the Edges that divide it, and references stored in parts break when that changes.

## The keys of a name

A key is a path from the name down to one of its leaves, written as the steps it passes and the leaf it ends at, and stored as its hash (`NameKey`, 64 bits). The steps and leaves:

| Case of the root | Keys |
|---|---|
| `Numbered` (a feature, an object of a sketch) | one leaf: the name itself |
| `Created(c, r, [])` | one leaf: creator `c` and role `r` without a source |
| `Created(c, r, S)` | per source `s` of `S` and per key `k` of `s`: the step "created by `c` in the role `r`" above `k` |
| `Edge(F)` | per face `f` of `F` and per key `k` of `f`: the step "edge" above `k` |
| `Vertex(A)` | per object `a` of `A` and per key `k` of `a`: the step "vertex" above `k` |
| `Merged(P)` | the keys of every part `p` of `P`, without a step |

The keys of a name are the union of these, each once. Their number is the **sum** over the leaves of the name, not the product over its elements: an Edge between a Face merged from 3 parts and one merged from 7 has 10 keys, where the old roots needed the 21 combinations (and gave up above 16, see below).

Two names `a` (of the reference) and `b` (of the object) that `relate` does not find `Disjoint` share a key, by induction over the cases of `relate`:

| Case of `relate` | Not `Disjoint` when | Shared key |
|---|---|---|
| `Numbered` / `Numbered` | equal | the name |
| `Created` / `Created` | same creator and role, and every source of `a` has a partner in `b` that is not `Disjoint` (none at all: both have no source) | the step of `c, r` above a key the source and its partner share (by induction); the leaf of `c, r` without a source |
| `Edge` / `Edge` | every face of `a` has a partner in `b` that is not `Disjoint` | the step "edge" above a key a face and its partner share |
| `Vertex` / `Vertex` | every object around `a`, merged ones without a link taken apart, has such a partner around `b`, merged ones taken apart | the step "vertex" above a key they share; a part of a merged object has the keys it adds to the object |
| `Merged` / `Merged` | some part of `a` has a partner among the parts of `b` | a key that part and its partner share |
| `Merged` / other | some part of `a` relates to `b` | a key of that part |
| other / `Merged` | `a` relates to some part of `b` | a key of that part |
| every other pair | never | |

The keys of a node are computed from the keys of its embedded names, which are cached in their nodes, and are cached in the node of the root: a name occurs in many others (a side face in every edge at it) and its keys are computed once.

## The query of a reference

The query follows the same cases, so that it holds what `relate` requires and no more:

| Case of the root | Query |
|---|---|
| `Numbered` | the objects under its leaf |
| `Created(c, r, [])` | the objects under the leaf of `c, r` without a source |
| `Created(c, r, S)` | the intersection over the sources `s` of `S` of the query of `s` with the step of `c, r` above each of its keys |
| `Edge(F)` | the intersection over the faces of the query of the face with the step "edge" above each key |
| `Vertex(A)` | the intersection over the objects of `A` of their queries with the step "vertex" above each key; a merged object asks through the union of its parts |
| `Merged(P)` | the union over the parts of their queries |

An object related to the reference is in the answer: for each element of the reference it has a partner element that relates, and by induction it stands under a key of that element with the same steps above it. A query also admits the keys of its own name (by the same induction), which covers the shortcut of `relate` for the same node. The same query also decides for a single name whether it can relate (`KeyQuery::admits`), which the readers that walk a few objects (bodies, sketches, planes, regions) use instead of the index; the index answers what `admits` answers for every object it holds.

An object with exactly the name of the reference (the fast path of a resolution, the check that names are unique, the objects the naming compares with) is found through the same query, its answer compared by equality: the exact name relates as `Same`, so it is in the answer.

## Other readers of the old roots

The roots with their variants were read in three more places, each of which takes the rule it means:

- **The look of a face by the feature that created it** takes the first part of the root (by name order) that a feature with a look created: the parts of a merged root, else the root itself.
- **The faces of a thread** are those whose root, or a part of it, the feature created in the role of the thread.
- **The faces of one hole of a thread** are those whose name relates to the name the feature gives the faces of that hole (`relate` not `Disjoint`), the query of that name admitting them first.

## Costs

The index maps a key to the sorted list of the objects under it (`PersistentMap<NameKey, Vec<IndexEntry>>`, an entry 8 bytes). Per object, one entry per key:

| Object | Entries, usual case | With merged Faces of k and l parts | The old roots |
|---|---|---|---|
| Face `Side(a)`, `End(R)` | 1 | k | 1, or k + 1 up to 16 |
| Face of several sources, `Side(a, q)` of a Sweep | 2 | one per source and part | 1, or the product up to 16 |
| Edge between two Faces | the sum of the keys of both, 2 for Faces of one source | k + l | 1, or (k + 1)(l + 1) up to 16, else 1 |
| Vertex of three Faces | the sum of the keys of the three, 3 for Faces of one source | the sum over the parts | 1, or the product up to 16 |
| Face created from an Edge (a blend) | the keys of the Edge | k + l | as the Edge |

A lookup costs one list per key of the query and the merge of the lists:

- a Face of one key: one list (the Face, its pieces, the merged Faces it is a part of);
- an Edge between Faces of m and n Edges: the two lists of the Edges of each Face, m and n long, intersected in O(min(m, n) · log max(m, n)) by searching the shorter in the longer; one allocation for the answer;
- a reference of a merged name: the union over its parts.

Changing the index takes the changes of a feature at once (`NameIndex::update`): per key that changes, one copy of its list and one merge with what is added and removed, O(list + changes). A Face of m Edges created by one feature costs O(m) entries in the list of the Face, not O(m²) copies. A Face merged from p parts puts each of its m Edges under p keys: m · p entries; a coarser key that bounds this is not built (see the measurements below).

The keys of the Edges and Vertices of a Face are shared: every Edge at a Face stands under the step "edge" above each key of the Face, in one list. The index therefore holds fewer keys than the old roots (one per object), with longer lists, and a feature that changes one Edge of a Face rewrites the lists of the keys of both its Faces, where the old index rewrote the root of the Edge alone.

### Measurements

Over the final states of the 906 part tests, in the optimized test profile, before (the roots) and after (the keys). The times are sums over all part tests, measured one test at a time on a machine shared with other work (load average 30 to 70 on 16 processors), in two runs each; they compare within a run, not between runs.

| | Roots | Keys |
|---|---|---|
| objects | 103 828 | 103 932 |
| entries | 125 033 | 410 039 |
| entries per Face, Edge, Vertex | 1.17, 1.28, 1.09 | 2.16, 3.73, 5.87 |
| distinct keys (leaves of the map) | 114 372 | 73 638 |
| most entries of one object | 16 (the limit) | 68 (a Vertex of the twice mirrored round of a Sweep, `bugs/mirror-united-across-a-round-touching-a-side-of-a-sweep-tilted-by-its-sketch`) |
| insert, per object | 217 ns, 436 ns | 554 ns, 848 ns |
| lookup, per lookup | 319 ns, 689 ns | 1 579 ns, 2 557 ns |
| objects offered per lookup | 1.30 | 1.48 |
| regeneration of all part tests | 33.5 s, 55.8 s | 30.7 s, 44.2 s |

A Face has more than one key where its name has several sources: the sides of a Sweep (profile and path), blends (the keys of both Faces of their Edge), copies of merged Faces. An Edge and a Vertex add the keys of their Faces. With an entry of 8 bytes and a leaf of about 100 bytes (the key, its hash, the list and its allocation), the index of all final states together takes about the same memory as before (about 10 MB against 12 MB): fewer leaves, longer lists.

A lookup builds the query of the reference, which hashes every step above every leaf of the root and is not cached; it is the larger part of the time of a lookup. The slowest lookups, about 150 µs, are Vertices of the twice mirrored round of a Sweep above, whose names nest copies of blends of merged Faces; no lookup through a large Face shows up. Neither insert nor lookup shows in the regeneration, which is not slower.

The memory a feature newly occupies (`LeafCopies`, the leaves of the persistent maps the feature copies, the World's included) grows where a feature changes Edges and Vertices of Faces that already have many: their shared lists are copied. Summed over every feature of the part tests it rose from 51 988 to 74 361 leaves (× 1.43); per part test the median is × 1.44, the 90th percentile × 1.83 and the largest × 3.07 (`meownurbs/earlier-delete-fill-folding`, 41 to 126); one feature rose from 149 to 619 (`Mirror 6` of the twice mirrored round of a Sweep above, whose copies have the most keys). The snapshots of the part tests hold the new counts. Not indexing Edges and Vertices at all, and finding them through the Edges and Vertices of the Faces the index offers, would remove this cost; it requires that the name of every Edge and Vertex relate to the names of the Faces it lies on now, which is not established, and it is not built.

## `NAME_ROOT_LIMIT` is gone

The old index entered an object under its root and its variants: every combination of one root per element of the name. Above `NAME_ROOT_LIMIT` (16) combinations it entered the root only, and a reference that related to the object through a variant was lost without a word: the Edges of a Face merged from enough parts lost their references. The keys replace the product by the sum, so the limit has nothing left to bound, and it goes rather than up: any limit on what is found loses references, a limit on the cost need not.

## The check

The invariant is the special case of relating to every object, tested against it: with the check on (`Part::set_index_check`), every lookup of a Face, an Edge, a Vertex or a piece of an Edge relates the reference to every object of that kind of the living Bodies of the state and raises `Inconsistent` for an object the index did not offer that `relate` does not find `Disjoint`. It costs a relation per object per reference, which over the part tests is too little to measure (16.51 against 16.52 CPU seconds for 23 of them). It is off in the application; it is on in the unit tests of the kernel, in the comparison run of the special cases (the feature `verify-special-cases`) and in one of the three regenerations of every part test, the one with the trace at `Full`: a run of the part tests checks the index at every lookup of every part. The models and counters are those without the check.
