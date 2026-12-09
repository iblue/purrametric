# Full round

Status: draft, not signed off.

This document specifies the full round: a round that replaces a set of faces (the centre) by a band tangent to it and to the faces on both sides of it, with no radius given. It builds on the rule of [fillet-variable.md](fillet-variable.md) (a cross section is a ball and a curve; the cross section at a place is that of the ball of the place) and on the rules of the band in the bottom-up construction, the chain end design, the blend joint design and the run-out design.

## Goal

**Old files.** The earlier application has the fillet type "Full round" (`filletType: "fullRound"`). It takes three faces by name: `side1`, `center` and `side2`; the field `radius` is ignored and `edges` is empty. It builds only two kinds of full round:
- parallel side planes with the centre plane perpendicular to them;
- coaxial side cylinders with a centre plane across their axis.

The radius is half the gap between the sides. The round is two fillets of that radius on the edges of the centre face with either side, built together so that they touch along the middle of the centre face; the centre face goes whole. Anything else fails with `fullRoundUnsupported` ("A full round needs parallel planar or coaxial cylindrical side faces."). `propagate` is honoured, default true. The corpus has 4 full rounds, e.g. the fixture `fillet-mitre-at-a-sharp-third-edge-011322`, F24 and F25 (`side1: "F2.S.e8~2", center: "F2.S.e7", side2: "F2.S.e6~2"`).

**Kernel today.** A full round arises only indirectly: two fillets whose radius is half the width of the centre face. Their folded blends have contact curves that lie on each other on the centre face (`overlapping_contact` in `trace.rs`). The empty centre face closes (`close_empty_faces`), and `merge_blended` joins the two halves into one face where they lie on one surface. The user has to know and type the half width, and sides that are not parallel do not build, because a radius that varies does not fold.

**Goal.** A full round on any three supports the blend operation takes, whose result in the old cases equals the old result (and today's two halves merged), and which builds where the sides are not parallel.

## Principle

**The full round is the blend whose ball touches three supports at every place: side set 1, the centre set and side set 2. Its radius is not a parameter: at every place it is the radius of the ball that touches all three. Its cross section is the arc of the circle on the ball through the three contacts, from the contact on side 1 over the contact on the centre to the contact on side 2. It replaces the centre set between its edges with the two side sets.**

This is the frozen rule of [fillet-variable.md](fillet-variable.md) with three contacts. From it follows:

1. **One band, two chains.**
   - The band runs along two chains: chain 1, the edges between the centre set and side set 1, and chain 2, the edges between the centre set and side set 2.
   - Its rim on the sides consists of the contact curves A (on side 1) and B (on side 2).
   - The contact curve D on the centre lies inside the band: the centre set is consumed between the two chains.
   - The places of the band are those of chain 1 (the station plane across its edge). The surface does not depend on the choice: every ball of the family is the same whichever chain parametrises it.
2. **Tangent to the ball everywhere.**
   - The contacts lie on the characteristic circle of the family of balls (the argument of [fillet-variable.md](fillet-variable.md), Principle 3), and three points on a sphere lie on one circle.
   - So the circle through the three contacts is the characteristic circle: the full round is the envelope of its balls. It is tangent to the ball along the whole arc, and G1 to all three supports.
   - For two contacts the frozen arc and the envelope differ where the radius varies. For three contacts they coincide.
3. **The radius is solved, not given.**
   - The ball at a place has four unknowns (the centre and r) and four equations: the station plane and the three distances.
   - This is the system of the constant blend with r as one more unknown and the third support as one more equation, as the chord width of [fillet-profiles.md](fillet-profiles.md) solves r from its width.
   - The ball of a given radius touching three supports exists as `BlendSupport::centre_touching`, the ball of the sphere corner. With r as an unknown it is the same Newton with one more row.
4. **A constant width folds.** Where the three supports share a symmetry, the ball is the same at every place and the band folds:
   - along a line (parallel side planes or side planes with equal draft, a centre plane): a cylinder;
   - about an axis (coaxial side cylinders or cones, a centre plane across the axis): a torus.
   This is the special case, tested against the general one, and the old cases are among it.
5. **Ends, caps, overflow, runout and corners follow from the existing rules.**
   - The band has one end at each end of the centre strip. There both chains end, and the wall is the faces around the end vertices of both (the chain end design: the band continued along its surface ends where it reaches the wall).
   - Where the sides close in on each other (a rib tapering to an edge), the radius goes to 0 and the band closes in a point (the run-out design: the contact curves meet).
   - Where a contact leaves its support, the overflow table decides, as for any blend.
6. **No profile.** The cross section is the arc of the ball through three contacts. A conic or a curvature-continuous curve through three contacts is not defined by the principle of [conic-fillet.md](../conic-fillet.md) or of [fillet-profiles.md](fillet-profiles.md), so the full round has no cross-section choice.

## How the signed-off rules take the full round

| Rule | What changes | What follows unchanged |
|---|---|---|
| The band is closed before it is sewn (the bottom-up construction) | the rim of the band is A and B; the walk of the rim runs along side 1 and side 2; D is no rim | the walk, the wall, the sections, the side rule |
| Chain end (the chain end design) | an end of the band is the end of two chains; the wall is the faces around both end vertices | the cap points P (the ball at the end place, held beyond, as for any course), the turns Q, the cross section as wall |
| Joint (the blend joint design) | the band has a joint wherever one of the chains has one (a vertex of chain 1 or chain 2, a change of support of A, D or B across a smooth edge) | common cross section, Proposal G with the gap measured at the joint's vertex with the radius of its ball |
| Runout (the run-out design) | where the radius of the ball goes to 0, all three contact curves meet | rows 3, 5, 9 and 10 |
| Overflow (cliff, notch, `KeepEdge`, `KeepSurface`) | the contact on the centre is a contact like the others | the table |
| Corners (sphere, mitre) | the ball of the full round at a vertex is one ball with r solved; a sphere where it is every blend's ball at its place | the rule of [fillet-variable.md](fillet-variable.md), Principle 5 |
| Folding (`folded_blend`) | the symmetry must hold for all three supports | cylinder and torus as for the constant fillet |
| Merge of today's two halves (`merge_blended`) | not used by the full round (one band) | stays for two fillets that the user makes a full round by hand |

## Cases

| No. | Supports | Ball | Surface | Result |
|---|---|---|---|---|
| 1 | parallel side planes, centre plane perpendicular (the old case) | r = half the gap, constant; D in the middle | cylinder, half turn | one face; the same shape as today's two folded halves merged, and as the old |
| 2 | parallel side planes, centre plane oblique | r = half the gap, constant; D off the middle | cylinder, half turn (A and B opposite on the ball) | one face |
| 3 | side planes with draft, straight rib (constant cross section along the rib) | constant | cylinder, less than a half turn | one face |
| 4 | coaxial side cylinders, centre plane across the axis (the rim of a tube wall; the old case) | constant | torus | a closed band, one face |
| 5 | coaxial side cones (a drafted tube), centre plane across the axis | constant | torus | as 4 |
| 6 | side planes that converge along the rib (tapered in plan) | r varies linearly | procedural: small circles through three contacts | one face |
| 7 | free-form sides or centre | varies | procedural | one face per piece between joints |
| 8 | the sides meet at the end of the rib (a rib tapering to an edge) | r → 0 there | the band closes in a point | runout (the run-out design, row 5) |
| 9 | centre set of several faces joined by smooth edges | D changes support where it crosses a smooth edge | a joint there | one face per piece |
| 10 | a side set of several faces joined by smooth edges | A or B changes support | a joint there | as 9 |
| 11 | centre set with a sharp edge inside the strip (a ridge) | the ball would touch the ridge, a fourth support | – | `FullRoundCentreNotSmooth(edge)` (open point 2) |
| 12 | a side set shares no edge with the centre set (a face lies between them) | – | – | `FullRoundNotAdjacent(side)` (open point 1) |
| 13 | chain 1 and chain 2 do not run alongside each other (one closed and one open, or ends that do not face each other) | – | – | `FullRoundChainsApart` |
| 14 | no ball touches the three supports at a place (the sides open away from the centre) | – | – | `NoFullRound(edge, t)` |
| 15 | a side face is shorter than the ball (A runs off side 1) | – | – | the overflow table, as for any blend |
| 16 | the contact D leaves the centre set (a hole in the centre face, a centre narrower than its own surface under the ball) | – | – | the overflow table: D is a contact leaving its support |
| 17 | the end of the rib: an end face across the centre strip | the ball at the end place | the end face loses the section | chain end with the wall |
| 18 | the band meets another blend of the same feature or an older round at its end | – | mitre or corner by the existing rules | as for any chain end |
| 19 | propagation on, the chains continue tangentially beyond the faces of the sets | the sets grow across the smooth edges along the chains | as for a fillet's chain | one band over the whole tangent run |
| 20 | a face in two sets, or an empty set | – | – | parameter error |

## Feature definition

The full round is a kind of the fillet feature. `FilletKind::Sets` holds the constant and variable sets of [fillet-variable.md](fillet-variable.md) with the size kind and cross section of [fillet-profiles.md](fillet-profiles.md):

```
FilletFeature { header, kind: FilletKind, propagation, overflow }
FilletKind::Sets { sets: Vec<FilletSet>, size, cross_section, transition }
FilletKind::FullRound(FullRoundFaces)
FullRoundFaces { side1: Vec<Reference>, center: Vec<Reference>, side2: Vec<Reference> }
```

| Field | Meaning | Range | Default |
|---|---|---|---|
| `side1`, `side2` | the faces on either side of the centre; references to faces | at least one face each | – |
| `center` | the faces the round replaces | at least one face | – |
| `propagation` | whether the chains go on across tangent edges beyond the sets | as for the fillet | on |
| `overflow` | the overflow policy | as for the fillet | as for the fillet |

There is no radius, no cross section and no transition. The feature has no numeric parameter and no drag handle.

**Naming.**
- A face of the band is named `Blend` after the two edges it runs along, one of chain 1 and one of chain 2: `creator.created(Token::Blend, vec![edge1, edge2])`. This is a new cell `BlendCell::Round(EdgeId, EdgeId)` in `cell_name`, beside `Blend(edge)`. The name stays as long as those two edges do.
- An end face (where the section lies beside the wall) is named `End` after the edge of chain 1 and its end vertex, as today.
- The centre faces are consumed; a later reference to them fails as for any consumed face. The side faces keep their names.

**Regeneration.** The three sets are resolved anew each time. A face an earlier feature split resolves to its pieces, so the set grows with them. The full round depends on the faces, not on a radius, so a change of the rib's width changes the round without an edit.

## Algorithm

### Steps

1. **Feature: references.** Each set resolves to faces (`Need::Many`). An empty set fails with `FullRoundSetEmpty(which)`, a face in two sets with `FullRoundSetsOverlap(face)`.
2. **Feature: chains.**
   - Chain 1 is the edges with one lane in the centre set and one in side set 1, chain 2 likewise with side set 2.
   - A side with no such edge fails with `FullRoundNotAdjacent(side)`.
   - The feature hands a `FullRoundSpec { centre: Vec<FaceId>, sides: [Vec<FaceId>; 2], edges: [Vec<EdgeId>; 2] }` to the blend operation.
3. **Phase A: chains.**
   - Each side's edges form chains as today (`links`), with propagation.
   - Before linking, the ball at each vertex is solved from the three supports, and its radius is the lever of `continues` and `meet_at_the_cross_section`. This is the radius of the ball at its place, known from the geometry without a course.
   - Chain 1 and chain 2 must pair: both open with facing ends, or both closed. Otherwise `FullRoundChainsApart`.
   - A sharp edge inside the centre set between the chains fails with `FullRoundCentreNotSmooth`.
4. **Phase A: places and sizes.** `check` samples the ball along chain 1, solved with r as an unknown:
   - a place without a ball fails with `NoFullRound`;
   - where r goes to 0 the contacts meet: a runout place;
   - `TooSmall` applies where the band along a whole edge is not certainly wider than the minimum size.
5. **Phase A: folding.**
   - If the edge of chain 1 and all three supports share a symmetry (`Symmetry::Translation` or `Rotation`), the ball at one place is the ball everywhere.
   - `folded_blend` builds the cylinder or the torus through the arc A–D–B.
   - The check of the symmetry is today's, applied to the third support as well.
6. **Phase B.**
   - The band is one blend with three supports. Its procedural surface holds per station the ball's centre, r, the three contacts and their parameters, and its section is the arc through the three contacts.
   - The rim walk follows A and B.
   - The ends follow the chain-end rule with the wall of both end vertices.
   - Joints sit wherever chain 1 or chain 2 has a vertex, or where a contact changes support.
7. **Phase C.**
   - The sides are cut along A and B.
   - The centre faces between the chains go, as today's empty centre face does after the two halves (`close_empty_faces`).
   - A centre face that reaches beyond the band's ends keeps what lies beyond the end sections.

### New and changed functions, by crate

| Crate | Function or type | What |
|---|---|---|
| pm-geometry | the ball of a full round: `BlendSupport::centre_touching` with the radius as an unknown and a station plane (new method `ball_touching_three`) | new; `centre_touching` stays for a given radius |
| pm-geometry | `BlendSection::Ball { size: BallSize::Touching, curve: BallCurve::Arc }` (the refactor recommended in [fillet-profiles.md](fillet-profiles.md)), or a variant `FullRound` until then | new |
| pm-geometry | `folded_blend` with a third support | changed |
| pm-geometric-algorithms | the system of the cross section with three supports: r and the third foot as unknowns, the third distance as an equation; the march and the fit with the third contact | changed (`blend_build`) |
| pm-geometric-algorithms | `BlendSurface` with three contacts: the arc through them | changed |
| pm-operations | `FullRoundSpec`, the pairing of the chains, `BlendCell::Round(EdgeId, EdgeId)` | new |
| pm-operations | `BlendError::NoFullRound(EdgeId, f64)`, `FullRoundChainsApart`, `FullRoundCentreNotSmooth(EdgeId)` | new |
| pm-features | `FilletKind`, `FullRoundFaces`; the regeneration of the kind | new |
| pm-features | `ParameterError::FullRoundSetEmpty`, `FullRoundSetsOverlap`, `FullRoundNotAdjacent` | new |
| pm-features | `cell_name` for `BlendCell::Round` | changed |
| pm-protocol, pm-api | `FeatureSpec::Fillet` with `kind`; the file reads a fillet without `kind` as `Sets` (the files written before) | changed |

### Tolerances

| Quantity | Kind | Comparison | `Within` |
|---|---|---|---|
| the three distances of the ball's centre to the supports against r | length | Newton to `CORRECTOR_TARGET`, as `centre_touching` | – (converged) |
| r against 0 at a place | length | `classify(r, tol)` with the tolerance of the edge | zero: the runout place |
| the symmetry of the three supports | as today's fold | as today | as today |
| the opening of an edge inside the centre set | angle times r | `classify(opening · r, tol)` as `smooth_for_ball` | smooth: D crosses it as a change of support |
| the facing ends of chain 1 and chain 2: the ball at the end of chain 1 touches side 2 at the end of chain 2 | length | `coincides(contact, vertex, tol)` with the sum of the tolerances | they face each other |

### Representation of the surfaces

- **Folded (cases 1 to 5):** a cylinder or a torus, the arc from A over D to B. A half turn where A and B are opposite on the ball.
- **Otherwise:** the procedural `BlendSurface` with three contacts. Its section is the circle through A, D and B on the ball (generally not a great circle), and it is fitted as today.

## Contracts

- **`FullRoundFaces`.** Invariant: three non-empty sets, pairwise disjoint; the feature checks it at regeneration (parameter errors).
- **`FullRoundSpec`.**
  - Precondition: every edge of `edges[i]` has one lane in a face of `centre` and one in a face of `sides[i]`. Violated is a bug of the feature.
  - Postcondition of the operation: one band tangent to all three supports at every place; the centre faces between the chains removed; A and B smooth edges with the sides.
  - Errors: `NoFullRound`, `FullRoundChainsApart`, `FullRoundCentreNotSmooth`, and the errors of the band as for any blend (`Overflow`, `NoCap`, `Unsupported`).
- **`ball_touching_three(supports, plane, start)`.**
  - Precondition: three supports, a station plane, a finite start.
  - Postcondition: the centre in the plane at distance r from all three, each on the side of its centre, with r > 0.
  - Errors: `SolveError::Singular` where the normals at the feet are dependent; `NotConverged` where no ball is near the start.

## Costs

| Item | Two folded halves today | Full round |
|---|---|---|
| ball per station | today's system of four equations, r given | the same system grown by r, the foot on the third support and their equations: a few more rows per Newton step, and the derivatives of a third support |
| folded cases | two cylinders and a merge of the halves (`merge_blended`: a closed-form test per pair of faces) | one cylinder or torus, no merge |
| procedural cases | not buildable | as a procedural blend of one edge, plus the third contact in the fit's coordinates |
| phase C | the halves sewn with each other along D | one band; D is no edge |

## UI

- **Fillet type** (`fillet.kind`, shared with [fillet-variable.md](fillet-variable.md)): "Full round".
- **Three selection boxes** for faces: side faces 1, centre faces, side faces 2. A pick fills the active box, and the active box moves on after a pick (side 1, then centre, then side 2) as in the old application.
- **Options:** "Propagate" and "Overflow" as for the fillet; no radius, no cross section, no transition.
- **Preview** as for the fillet: the band as a ghost, the centre faces marked as removed. Hovering an entry highlights its face.
- **Hint:** `fillet.fullRound.hint`, e.g. "The round touches the side faces and the centre faces; its radius follows from them."

**i18n keys**, each in `en.ts` and `de.ts`:
- **Labels:** `fillet.kind.fullRound`, `fillet.fullRound.side1`, `fillet.fullRound.center`, `fillet.fullRound.side2`, `fillet.fullRound.side1Hint`, `fillet.fullRound.centerHint`, `fillet.fullRound.side2Hint`, `fillet.fullRound.hint`.
- **Errors:** `error.Parameter.FullRoundSetEmpty`, `error.Parameter.FullRoundSetsOverlap`, `error.Parameter.FullRoundNotAdjacent`, `error.Operation.Blend.NoFullRound`, `error.Operation.Blend.FullRoundChainsApart`, `error.Operation.Blend.FullRoundCentreNotSmooth`.

## Translation of old files

In `Builder::fillet` (`kernel/crates/testing/src/fwpart/solids.rs`), `filletType: "fullRound"`:

| Old field | New |
|---|---|
| `side1`, `center`, `side2` | one face each: the old took the first face with that name (`faces_matching(…).first()`). The translator takes the new face at the points that `located.faces` records for that name (`face_points`, `face_at` within `AT_REACH`); a name without located points, or points on no single new face, is a `TranslationError::Query` |
| `radius` | ignored, as the old ignored it |
| `edges` | ignored (empty) |
| `profile`, `rho`, `shape`, `g3` | ignored: the old built every full round with the circular profile |
| `propagate` | honoured; default true |
| `num` | as for every feature |

The locator must record the points of the three faces in `located.faces` under the names the full round uses, which it does for every face name a feature refers to. The four fixtures have `located: null` and need to be located first.

**Expected difference.** The old full round is two fillets that touch along the middle of the centre face. Where the old result kept them as two faces, the new result has one face (case 1). The volume and the shape are the same.

## Tests

### Unit tests

- **`ball_touching_three`:**
  - three planes (closed form);
  - two parallel planes and a perpendicular one: r = half the gap;
  - two converging planes and a third: r against the closed form of the tapered rib;
  - two coaxial cylinders and a plane across the axis;
  - `Singular` for three planes through one line.
- **The section through three contacts is the characteristic circle:** at sample points of the arc, ∂/∂s of |X − M(s)|² − r(s)² vanishes within the tolerance, on a tapered rib.
- **Folding with a third support:** cylinder and torus.
- **Feature:** the parameter errors; the chains found from the three sets.

### Part tests

Each folded part test also runs the general (procedural) path where a test hook allows it, as the special case against the general.

1. **A rib with parallel walls.**
   - One face; the centre face gone.
   - The removed volume per length is w²/2 − π·w²/8 for a rib of width w.
   - Equal in counts and volume to today's two fillets of w/2 merged.
2. **The rim of a tube wall** (coaxial cylinders): a torus, a closed band.
3. **A rib with an oblique top** (case 2) and **a drafted rib** (case 3).
4. **A rib tapered in plan** (case 6): procedural, one face; the radius at both ends against the half widths there.
5. **A rib tapering to an edge** (case 8): the band ends in a point.
6. **A rib whose top is a plane and a cylinder joined smoothly** (case 9): a joint where D crosses.
7. **A rib that ends at an end face, and one that runs into a wall** (cases 17, 18).
8. **The 4 full rounds of the old corpus,** after locating them: counts and volume.

### Comparisons (not run here)

1. **A full round on a rib tapered in plan:** the number of faces, the radius at both ends, and three points of the section at the middle (whether they lie on the circle through the three contacts).
2. **A full round on a drafted rib and on a rib with an oblique top.**
3. **The end of a full round at the rib's end face:** the shape of the cut in the end face.
4. **A full round whose centre set has two faces joined smoothly, and one with a ridge:** whether the reference builds the ridge.
5. **The 4 old full rounds** rebuilt in the reference: faces and volume.

## Open points

1. **Sides that share no edge with the centre.** Recommendation: fail (`FullRoundNotAdjacent`) in the first build. Later the band may consume the faces between a side and the centre, as an overflow consumes a face that the ball passes over; that needs the rule of which faces a band may consume, which does not exist yet.
2. **A ridge in the centre set.** Recommendation: fail (`FullRoundCentreNotSmooth`).
3. **A profile for the full round.** Recommendation: none (Principle 6).
4. **Propagation.** Recommendation: the chains propagate across tangent edges as a fillet's do, and the sets grow by the faces the band then runs on. The old honoured `propagate` the same way.
5. **Naming.** Recommendation: `Blend` after the two edges of the band (above). Naming after the centre face would be shorter, but a band over several centre faces has no single one.
6. **One face where the old had two.**
7. **The refactor of `BlendSection` into a ball and a curve** ([fillet-profiles.md](fillet-profiles.md), open point 9). The full round is the case `BallSize::Touching`. Recommendation: do the refactor before the full round, so that it does not add a variant of its own.

## Links to add

- [README.md](../../README.md): the fillet in the feature list, full round, with a link here.
- The bottom-up construction, the blend sections: a band with three supports.
- The chain end design: an end of two chains.
- [fillet-variable.md](fillet-variable.md) and [fillet-profiles.md](fillet-profiles.md): cross-links, already present.
