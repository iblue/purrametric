# Full round

Status: signed off, not built.

This document specifies the full round: a round that replaces a set of Faces (the centre) by a band tangent to it and to the Faces on both sides of it, with no radius given. It builds on the rule of [fillet-variable.md](fillet-variable.md) (a cross section is a ball and a curve; the cross section at a place is that of the ball of the place) and on the rules of the band in the rules of Vertex, Edge and Face, the rule of the end of a chain, the rule of the joints of a blend and the rule of the run-out of a blend.

## Goal

**Old files.** The earlier application has the fillet type "Full round" (`filletType: "fullRound"`). It takes three Faces by name: `side1`, `center` and `side2` (of each name the first Face); the field `radius` is ignored and `edges` is empty. It builds only two kinds of full round:

- parallel side planes with the centre plane perpendicular to them;
- coaxial side cylinders with a centre plane across their axis.

The radius is half the gap between the sides. The round is two fillets of that radius on the Edges of the centre Face with either side, built together so that they touch along the middle of the centre Face; the centre Face goes whole. Anything else fails with `fullRoundUnsupported` ("A full round needs parallel planar or coaxial cylindrical side faces."). `propagate` is honoured, default true. The corpus has 4 full rounds in 2 files: F24 and F25 of `fillet-mitre-at-a-sharp-third-edge-011322` and of `hole-and-cut-through-a-blend-beside-its-torus-piece-011322` (e.g. `side1: "F2.S.e8~2", center: "F2.S.e7", side2: "F2.S.e6~2"`).

**Kernel today.** A full round arises only indirectly: two fillets whose radius is half the width of the centre Face. Their contact curves on the centre Face lie on each other and are one Curve of the sheet (`shared_contact` and `overlapping_contact` in `trace.rs`). The centre Face, left without area, goes (`close_empty_faces`), and `merge_blended` joins the two halves into one Face where they lie on one Surface. The user has to know and type the half width, and sides that are not parallel do not build, because a radius that varies along the Edge is not given by one number.

**Goal.** A full round on any three supports the blend operation takes, whose result in the old cases equals the old result (and today's two halves merged), and which builds where the sides are not parallel.

## Principle

**The full round is the blend whose ball touches three sets of Faces at every place: side set 1, the centre set and side set 2. Its radius is not a parameter: at every place it is the radius of the ball that touches all three. Its cross section is the arc of the circle on the ball through the three contacts, from the contact A on side 1 over the contact D on the centre to the contact B on side 2. The band runs between A and B, and what lies between them goes: the centre set and the Edges on both sides of it.**

From this follows:

1. **The band is the envelope of its balls.**
   - Each contact lies on the circle in which the ball meets the balls beside it: a point of a support lies outside every ball or on it, and on the ball of its own place, so the distance of the contact from the balls beside it is stationary at its own. Three points of a sphere lie on one circle, so the circle through A, D and B is that circle.
   - So the band is tangent to its ball along the whole arc, and G1 to all three supports.
   - This is the rule of [fillet-variable.md](fillet-variable.md), Principle 3, with three contacts. With two contacts the circle through them and the centre is not the envelope where the radius varies; with three the circle is given and is the envelope, whatever the radius does. The family of balls is fixed by the three supports alone, and its direction (the motion of the centre and the rate of the radius) by their normals at the contacts. So where the supports stay tangent across a jump of their curvature, the family has no kink and the band no crease, unlike a course over such a place ([fillet-variable.md](fillet-variable.md), Principle 6).
2. **The radius is solved, not given.**
   - The ball at a place has four unknowns (the centre and r) and four equations: the plane across the guide Edge at the place and the three distances.
   - The system is regular where the three supports and the plane are independent. It stays regular for parallel sides, where the ball of a given radius has a whole line of centres (`BlendSupport::centre_touching` is singular there): the radius as an unknown takes that line away.
3. **One band, one guide.**
   - The Edges between the centre set and side set 1 are the guide: the places of the band are the places of these Edges, and the plane of a place is the plane across the guide there. The Surface does not depend on which side guides, since the family of balls is the same; the pieces of the band do, since a piece is the blend of one Edge of the guide.
   - The band is the blend of the guide between side set 1 and side set 2. Its rim is the contact curves A and B. The contact curve D lies inside the band and bounds nothing.
   - The centre set and the Edges between it and side set 2 lie between A and B. Sewing removes what the rim of a band encloses (the rules of Vertex, Edge and Face, "The band is closed before it is sewn"), so they go without a rule of their own, as the Edge of every blend does.
4. **Each contact is a contact like any other.**
   - Across a smooth Edge between two Faces of its set, the support of a contact changes, and the band has a joint there (the rule of the joints of a blend).
   - At a sharp Edge between two Faces of its set, the band on the one Face ends and the band on the other begins: their balls do not meet in a common cross section, so they are two rounds that meet in a mitre (Proposal G of the rule of the joints of a blend). For side set 1 this is the kink of the guide itself, where two chains end today. For the centre set and side set 2 the guide is split at the place whose ball has its contact on that Edge, as it is split at a place where the blend runs out.
   - At a sharp Edge beyond which the Face is not in the set, the contact leaves its set, and the table of overflows decides, as for every blend.
5. **Ends follow from the walk of the rim.** At the end of the centre strip the rim runs along A to the foot of the Face that ends the strip, across that Face on its cut with the band, and back along B (the rules of Vertex, Edge and Face, table "Turns": a contact curve that reaches a sharp Edge of its support goes on on the cut with the Face beyond; a cut that reaches a contact curve of its band closes the end). The two sides need not end at the same place: an end Face oblique to the strip trims the band as it trims any band.
6. **Where the sides meet, the band ends in a point.** Where side set 1 and side set 2 meet at the end of the centre strip (a rib that tapers to an Edge), all three contacts fall together in the Vertex where the guide ends, the radius is 0 there, and the band closes in that point: the apex of [fillet-variable.md](fillet-variable.md), Principle 7, given by the Vertex and not searched.
7. **A constant ball folds.** Where the guide Edge and all three supports keep their shape under one motion (`Symmetry::Translation` or `Rotation`), the ball is the same at every place and the band is a cylinder or a torus. This is the special case, tested against the general one, and the old cases are among it.
8. **No profile.** The cross section is the arc of the ball through three contacts. A conic or a curvature-continuous curve through three contacts is not defined by the principle of [conic-fillet.md](conic-fillet.md) or of [fillet-profiles.md](fillet-profiles.md), so the full round has no cross-section choice.

**Where there is no ball.** The ball lies on the side of the centre set that the round keeps or removes (in the material for a convex guide, outside it for a concave one) and touches each support on that side. So the Edges of the centre set with both sides have one convexity; a centre between a convex and a concave Edge (a step) has no ball. Where the sides open away from the centre, no ball touches all three. Both fail with `NoFullRound` at the place.

## How the signed-off rules take the full round

| Rule | What changes | What follows unchanged |
|---|---|---|
| The band is closed before it is sewn (the rules of Vertex, Edge and Face) | the supports of the rim are side set 1 and side set 2; side set 2 holds no Face of the guide Edge. The walk, the stretches and the turns are asked as written | the five rules and both tables; the centre set is what the rim encloses |
| Chain end (the rule of the end of a chain) | nothing in the rule: the wall is the Faces the walk meets from A to B. The cap points are the ball at its own place, with r solved there ([fillet-variable.md](fillet-variable.md), Principle 5) | the rule |
| Joint (the rule of the joints of a blend) | a joint has three contacts; the gap of Proposal G is asked on all three sides with the radius of the ball at the place | common cross section, Proposal G, Proposal M |
| Runout (the rule of the run-out of a blend) | where the radius goes to 0 all three contact curves meet in the end Vertex of the guide (Principle 6) | consequence 2 (a point), rows 5 and 9; a run-out is no joint |
| Overflow (cliff, notch, `KeepEdge`, `KeepSurface`) | a contact that leaves its set overflows; the contact on the centre is a contact like the others | the table |
| Something in the strip (`Unsupported.Strip`) | the centre set is strip as a whole: a hole or a boss in a centre Face fails as it does in the strip of any blend | the rule |
| Corners (sphere, mitre) | a sphere where every piece at the Vertex is constant with one radius; else the mitre with each ball at its place | the rule of [fillet-variable.md](fillet-variable.md), Principle 5 |
| Folding (`Surface::folded_blend`) | the symmetry is asked of all three supports; the guide Edge lies on side 1 and the centre, not on side 2, which the fold has to take as given (`on_supports` today means both supports) | cylinder and torus as for the constant fillet |
| Merge of today's two halves (`merge_blended`) | not used by the full round (one band) | stays for two fillets that the user makes a full round by hand |

## Cases

| No. | Supports | Ball | Surface | Result |
|---|---|---|---|---|
| 1 | parallel side planes, centre plane perpendicular (the old case) | r = half the gap, constant; D in the middle | cylinder, half turn | one Face; the same shape as today's two folded halves merged, and as the old |
| 2 | parallel side planes, centre plane oblique | r = half the gap, constant; D off the middle | cylinder, half turn (A and B opposite on the ball) | one Face |
| 3 | side planes with draft, straight rib (one cross section along the rib) | constant | cylinder, less than a half turn | one Face |
| 4 | coaxial side cylinders, centre plane across the axis (the rim of a tube wall; the old case) | constant | torus | a closed band, one Face |
| 5 | coaxial side cones (a drafted tube), centre plane across the axis | constant | torus | as 4 |
| 6 | side planes that converge along the rib (tapered in plan) | r varies linearly | procedural: the circles through three contacts | one Face |
| 7 | free-form sides or centre | varies | procedural | one Face per piece between joints |
| 8 | the sides meet at the end of the rib (a rib tapering to an Edge) | r → 0 at the end Vertex | the band closes in a point | apex (the rule of the run-out of a blend, row 5); stage 2 |
| 9 | a set of several Faces joined by smooth Edges | the contact changes its support where it crosses one | a joint there | one Face per piece |
| 10 | a set with a sharp Edge between two of its Faces that a contact reaches (a side that kinks, a centre creased across the strip) | no common cross section | two bands that meet in a mitre | stage 2; until then `Unsupported.Overflow(edge, that Edge)` for the centre set and side set 2 (the kink of side set 1 ends the guide and builds) |
| 11 | a sharp Edge of the centre set along the strip (a ridge or a valley between the sides) | the ball touches the Face of the set it reaches first, or rolls on the Edge | – | not built: `Unsupported.Overflow(edge, that Edge)` |
| 12 | a side set shares no Edge with the centre set (a Face lies between them) | – | – | `FullRoundNotAdjacent(side)` |
| 13 | the Edges of the centre set with the two sides have different convexity, or the sides open away from the centre | no ball | – | `NoFullRound(edge, t)` |
| 14 | a side Face ends before the ball does (A or B runs off its set) | – | – | the overflow table, as for any blend |
| 15 | a hole or a boss in a centre Face | – | – | `Unsupported.Strip(face)`, as in the strip of any blend |
| 16 | the end of the rib: an end Face across the centre strip, square or oblique | the ball at its own place | the end Face loses its section | chain end by the walk of the rim |
| 17 | the band meets another blend of the same feature or an older round at its end | – | mitre or corner by the existing rules | as for any chain end |
| 18 | propagation on, the guide continues tangentially beyond the Faces of the sets | the sets grow across the smooth Edges the band passes | as for a fillet's chain | one band over the whole tangent run |
| 19 | a Face in two sets, or an empty set | – | – | parameter error |
| 20 | the band folds (a support curved more tightly than the ball) | `band_folds` | – | `TooBig(edge, t)` |

## Feature definition

The full round is a kind of the fillet feature. `FilletKind::Sets` holds the constant and variable sets of [fillet-variable.md](fillet-variable.md) with the size kind and cross section of [fillet-profiles.md](fillet-profiles.md):

```
FilletFeature { header, kind: FilletKind, propagation, overflow }
FilletKind::Sets { sets: Vec<FilletSet>, size, cross_section, transition }
FilletKind::FullRound(FullRoundFaces)
FullRoundFaces { side1: Vec<Reference>, centre: Vec<Reference>, side2: Vec<Reference> }
```

| Field | Meaning | Range | Default |
|---|---|---|---|
| `side1`, `side2` | the Faces on either side of the centre; references to Faces. The Edges of `side1` with the centre guide the band | at least one Face each | – |
| `centre` | the Faces the round replaces | at least one Face | – |
| `propagation` | whether the guide goes on across tangent Edges beyond the sets | as for the fillet | on |
| `overflow` | the overflow policy | as for the fillet | as for the fillet |

There is no radius, no cross section and no transition. The feature has no numeric parameter and no drag handle.

**Naming.**

- A Face of the band is named `Blend` after the Edge of the guide it runs along, as the Face of a fillet is (`BlendCell::Blend(edge)`): no Edge can guide two full rounds or a full round and a fillet. The name stays as long as that Edge does. Exchanging `side1` and `side2` builds the same shape and names it after the Edges of the other side.
- An end Face (where the section lies beside the wall) is named `End` after the guide Edge and its end Vertex, as today.
- The centre Faces are consumed; a later reference to them fails as for any consumed Face. The side Faces keep their names.

**Regeneration.** The three sets are resolved anew each time. A Face an earlier feature split resolves to its pieces, so the set grows with them. The full round depends on the Faces, not on a radius, so a change of the width of the rib changes the round without an edit.

## Algorithm

### Steps

1. **Feature: references.** Each set resolves to Faces (`Need::Many`). An empty set fails with `FullRoundSetEmpty(which)`, a Face in two sets with `FullRoundSetsOverlap(face)`.
2. **Feature: the guide.**
   - The guide is the Edges with one Lane in a Face of the centre set and the other in a Face of side set 1.
   - A side with no Edge to the centre set fails with `FullRoundNotAdjacent(side)`.
   - The feature hands the guide Edges to the blend operation as today's `BlendChainSpec`, with the section `BallSize::Touching` and a `FullRoundSpec { centre: Vec<FaceId>, far: Vec<FaceId> }`.
3. **Phase A: runs and pieces.**
   - The guide Edges form runs and chains as a fillet's do ([fillet-variable.md](fillet-variable.md), steps 3 to 7), with propagation. The lever of every decision at a Vertex is the radius of the ball there, solved from the three supports; it needs no course.
   - `check` samples the ball along each guide Edge, with r as an unknown: a place without a ball fails with `NoFullRound`; a piece whose band is nowhere certainly wider than the minimum size fails with `TooSmall`; an end Vertex of the guide where the Edge of side set 2 ends too is an apex.
   - Stage 2: where a contact reaches a sharp Edge between two Faces of its set, the guide Edge is split at that place (a root search between two samples, as for a place where the blend runs out), and the two parts are two chains.
4. **Phase B.**
   - A piece is the blend of one guide Edge between its Face of side set 1 and the Face of side set 2 its ball touches, with the centre as the third support. The far support is found from the Face of the centre across its Edges, as the support beyond a smooth Edge is found today.
   - Where the guide Edge and all three supports share a symmetry, the ball at one place is the ball everywhere: `folded_blend` builds the cylinder or the torus through the arc A–D–B. The check of the symmetry is today's, applied to the third support as well.
   - Otherwise the procedural surface holds per station the centre of the circle through the three contacts, its two radius vectors, and the parameters of the three contacts.
   - The rim, the ends, the joints and the mitres are built as for any band.
5. **Phase C** is unchanged: the sides are cut along A and B, and what the rim encloses goes. A centre Face that reaches beyond the ends of the band keeps what lies beyond the end sections.

### Stages

1. **Smooth sets:** steps 1 to 5 with every set smooth along the band. This opens the old files and builds the tapered rib.
2. **The apex** (case 8), with the apex of [fillet-variable.md](fillet-variable.md).
3. **Sharp Edges inside a set** (case 10): the split of the guide and the mitre.

### New and changed functions, by crate

| Crate | Function or type | What |
|---|---|---|
| pm-geometry | `BlendSupport::centre_touching` | extended where it lives: the radius given (today), or solved together with the centre in a given plane. Both are the same rows of distances by Newton; the second has one unknown and one equation more |
| pm-geometry | `BlendSection::Ball { size: BallSize::Touching(BlendSupport), curve: BallCurve::Arc }` | new, in the refactor of [fillet-profiles.md](fillet-profiles.md): the size is fixed by a third support |
| pm-geometry | `Surface::folded_blend` with a third support | changed: the ball is solved in the plane of the cross section from the three sections of the supports (lines and circles); the guide need not lie on the far support |
| pm-geometry | `BlendSurface` with three contacts | changed: the circle through them; two coordinates more per station (the parameters of the third contact) |
| pm-geometric-algorithms | the system of the cross section with three supports (`blend_build`) | changed: seven unknowns (the parameters of three contacts and r), seven equations (the three centres agree, and the plane); the march and the fit with the third contact |
| pm-operations | `FullRoundSpec`; the far support of a piece; `BlendError::NoFullRound(EdgeId, f64)` | new |
| pm-features | `FilletKind`, `FullRoundFaces`; the regeneration of the kind | new |
| pm-features | `ParameterError::FullRoundSetEmpty`, `FullRoundSetsOverlap`, `FullRoundNotAdjacent` | new |
| pm-protocol, pm-api | `FeatureSpec::Fillet` with `kind`; the file reads a fillet without `kind` as `Sets` (the files written before) | changed |

### Tolerances

| Quantity | Kind | Comparison | `Within` |
|---|---|---|---|
| the three distances of the ball's centre to the supports against r | length | Newton to `CORRECTOR_TARGET`, as `centre_touching` | – (converged) |
| the band of a sample against the tolerance of the Edge | length | as for every blend (`check`) | not open |
| r at the end Vertex of the guide where the Edge of side set 2 ends too | – | none: the apex is given by the Vertex | – |
| the symmetry of the three supports | as today's fold | as today | as today |
| the opening of an Edge inside a set where a contact crosses it | angle times r | `joins_smoothly_at(t, r)`, the [side of an Edge](edge-side.md) | smooth: a change of support |

### Representation of the surfaces

- **Folded (cases 1 to 5):** a cylinder or a torus, the arc from A over D to B. A half turn where A and B are opposite on the ball.
- **Otherwise:** the procedural `BlendSurface` with three contacts. Its section is the circle through A, D and B on the ball (generally not a great circle); its centre lies off the centre of the ball along the motion of the ball, as the envelope's does.

## Contracts

- **`FullRoundFaces`.** Invariant: three non-empty sets, pairwise disjoint; the feature checks it at regeneration (parameter errors).
- **`FullRoundSpec`.**
  - Precondition: every guide Edge has one Lane in a Face of `centre` and the other in a Face of side set 1; `far` holds a Face that shares an Edge with a Face of `centre`. Violated is a bug of the feature.
  - Postcondition of the operation: one band tangent to all three supports at every place; the centre Faces between A and B removed; A and B smooth Edges with the sides.
  - Errors: `NoFullRound`, and the errors of the band as for any blend (`TooBig`, `TooSmall`, `Overflow`, `NoCap`, `Unsupported`).
- **`BlendSupport::centre_touching` with the radius solved.**
  - Precondition: three supports that are Surfaces, a plane, a finite start.
  - Postcondition: the centre in the plane at the distance r from all three, each on the side of its centre, with r > 0, to `CORRECTOR_TARGET`.
  - Errors: `SolveError::Singular` where the normals at the feet and the normal of the plane do not span the four unknowns (three planes through one line); `NotConverged` where no ball is near the start.

## Costs

| Item | Two folded halves today | Full round |
|---|---|---|
| ball per station | today's system of four equations, r given | seven equations in seven unknowns: a few more rows per Newton step, and the derivatives of a third support |
| folded cases | two cylinders and a merge of the halves (`merge_blended`: a closed-form test per pair of Faces) | one cylinder or torus, no merge |
| procedural cases | not buildable | as a procedural blend of one Edge, plus the third contact in the fit's coordinates |
| phase C | the halves sewn with each other along D | one band; D is no Edge |

## UI

- **Fillet type** (`fillet.kind`, shared with [fillet-variable.md](fillet-variable.md)): "Full round".
- **Three selection boxes** for Faces: side faces 1, centre faces, side faces 2. A pick fills the active box, and the active box moves on after a pick (side 1, then centre, then side 2) as in the old application.
- **Options:** "Propagate" and "Overflow" as for the fillet; no radius, no cross section, no transition.
- **Preview** as for the fillet: the band as a ghost, the centre Faces marked as removed. Hovering an entry highlights its Face.
- **Hint:** `fillet.fullRound.hint`, e.g. "The round touches the side faces and the centre faces; its radius follows from them."

**i18n keys**, each in `en.ts` and `de.ts`:

- **Labels:** `fillet.kind.fullRound`, `fillet.fullRound.side1`, `fillet.fullRound.centre`, `fillet.fullRound.side2`, `fillet.fullRound.side1Hint`, `fillet.fullRound.centreHint`, `fillet.fullRound.side2Hint`, `fillet.fullRound.hint`.
- **Errors:** `error.Parameter.FullRoundSetEmpty`, `error.Parameter.FullRoundSetsOverlap`, `error.Parameter.FullRoundNotAdjacent`, `error.Operation.Blend.NoFullRound`.

## Translation of old files

In `Builder::fillet` (`kernel/crates/fwpart/src/solids.rs`), `filletType: "fullRound"`:

| Old field | New |
|---|---|
| `side1`, `center`, `side2` | one Face each, as `side1`, `centre` and `side2`: the old took the first Face of that name (`faces_matching(…).first()`). The translator takes the new Face at the point that `located.faces` records first for that name (`face_points`, `face_at` within `AT_REACH`); a name without located points, or a point on no new Face, is a `TranslationError::Query` |
| `radius` | ignored, as the old ignored it |
| `edges` | ignored (empty) |
| `profile`, `rho`, `shape`, `g3` | ignored: the old built every full round with the circular profile |
| `propagate` | honoured; default true |
| `num` | as for every feature |

The locator must record the points of the three Faces in `located.faces` under the names the full round uses, in the order in which the old Body holds its Faces, so that the first point is the Face the old took. The two fixtures have `located: null` and need to be located first.

**Expected differences.**

- The old full round is two fillets that touch along the middle of the centre Face. Where the old result kept them as two Faces, the new result has one Face (case 1). The volume and the shape are the same.
- The old refused every full round outside its two kinds. Such a feature failed in the old regeneration and is treated as every failed old feature; it is not translated into a round that now builds.

## Tests

### Unit tests

- **`centre_touching` with the radius solved:**
  - three planes (closed form);
  - two parallel planes and a perpendicular one: r = half the gap, where the solve with the radius given is `Singular`;
  - two converging planes and a third: r against the closed form of the tapered rib;
  - two coaxial cylinders and a plane across the axis;
  - `Singular` for three planes through one line;
  - the special case: with the radius given it is today's function, and with the radius solved and then given back it returns the same centre.
- **The section through three contacts is the envelope:** at sample points X of the arc on a tapered rib, the distance of X from the balls beside its own is stationary: ∂/∂s of |X − M(s)|² − r(s)² vanishes within the tolerance.
- **Folding with a third support:** cylinder and torus, each against the procedural surface of the same supports (the special case against the general).
- **No ball:** sides that open away from the centre; a centre between a convex and a concave Edge.
- **Feature:** the parameter errors; the guide found from the three sets.

### Part tests

1. **A rib with parallel walls.**
   - One Face; the centre Face gone.
   - The removed volume per length is w²/2 − π·w²/8 for a rib of width w.
   - Equal in counts and volume to today's two fillets of w/2 merged.
   - The same with `side1` and `side2` exchanged: the same shape.
2. **The rim of a tube wall** (coaxial cylinders): a torus, a closed band.
3. **A rib with an oblique top** (case 2) and **a drafted rib** (case 3).
4. **A rib tapered in plan** (case 6): procedural, one Face; the radius at both ends against the half widths there.
5. **A rib whose top is a plane and a cylinder joined smoothly along its length** (case 9): a joint where D crosses.
6. **A rib that ends at a square end Face, at an oblique one, and one that runs into a wall** (cases 16, 17).
7. **A step** (case 13): `NoFullRound`. **A rib with a hole in its top** (case 15): `Unsupported.Strip`.
8. **A rib tapering to an Edge** (case 8, stage 2): the band ends in a point.
9. **A rib whose far side kinks** (case 10, stage 3): two bands and a mitre; until then `Unsupported.Overflow`.
10. **The 4 full rounds of the old corpus,** after locating them: counts and volume.

## Open points

None. Decided at the sign-off:

1. **Sharp Edges inside a set are stage 3,** after the smooth sets. The rule gives a mitre (Principle 4), which needs the split of the guide at a place found on a far contact; until then such a round fails with `Unsupported.Overflow`. No old file has one.
2. **A ridge or a valley of the centre set along the strip** (case 11) is not built. The ball would touch one Face of the centre and pass the other, or roll on the Edge (`BlendSupport::Curve`).
3. **Sides that share no Edge with the centre fail** (`FullRoundNotAdjacent`). A band between side sets that reach the centre only across other Faces would consume those Faces; the rule gives that (they lie between A and B), but a pick that leaves Faces out is more likely a mistake than a wish.

## Rejected

- **Two chains that must pair** (one on each side of the centre, both open with facing ends or both closed). The band needs one guide for its places; the other side is met by the contact B and by the walk of the rim, which closes an end wherever the Faces there cut the band. A test that the ends face each other would refuse a rib with an oblique end Face.
- **Two halves that meet along D** (a blend of each side with the centre, the radius solved, as today's two fillets). Each half would be a Face of its own wherever the band does not fold, with an Edge along D that bounds nothing, and both would have to be cut at the places where a contact of the other changes its support.
- **A name after the Edges of both sides.** The Edges of the far side are not in step with the pieces of the band.

## Links to add

- [README.md](../README.md): the fillet in the feature list, full round, with a link here.

- the rules of Vertex, Edge and Face, the blend sections: a band whose far support holds no Face of its Edge, and a third support.
- the rule of the joints of a blend, Proposal G: a sharp Edge inside a set of a full round.
- [fillet-variable.md](fillet-variable.md) and [fillet-profiles.md](fillet-profiles.md): cross-links, already present.
