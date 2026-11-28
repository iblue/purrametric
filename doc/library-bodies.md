# Number of bodies in the library run

Part of [library-goal.md](library-goal.md): the built parts (`Built`) whose first reason is a different number of bodies than that of the reference (`2 bodies (2 solids) instead of 1 bodies (1 solids)`, the first number ours).

## Goal

The translator builds as many bodies from a program as CADFS, because it translates its operations with the same rule for uniting. No rule for individual parts: every rule below explains all parts it affects, including those already correct.

## Principle: the seeds are tools

An `ADD` or `REMOVE` of CADFS acts with its **tools** on the other bodies:

- The tools are the new bodies of the operation (the bodies of an extrude, revolve, sweep or loft, the copies of a mirror or pattern) and, for a mirror or pattern of bodies, additionally the **seeds**, the bodies it copies.
- `ADD`: the scope is all seeds and every other body that a tool touches; everything in it is united. A body that no tool touches stays as it is, even if it touches a body that a tool touches.
- **Touching** means: sharing volume or meeting within the tolerance in a face, an edge or a point. The union of the scope with the tools then connects what shares volume or a face; bodies that meet only in an edge or a point stay separate. So a tool that abuts a body only in an edge brings it into the scope, and if this body shares a face with another body of the scope, both become one body.
- A tool that touches nothing stays a body of its own: the bodies of an extrude as well as the copies of a mirror or pattern.
- `REMOVE`: the tools are subtracted from every other body; afterwards the seeds have vanished like the copies, even where they share volume with no body. If there is no body other than the seeds, the operation fails (`EmptyScope`).
- `INTERSECT` stays as it is: every body, including the seed, intersected with the copies (one piece of evidence, 00236995, fits; it does not decide whether the seed is a tool there).

In the kernel: `ADD` is `ToolOperation::Add` with this scope; the copies are the tools of the kernel, the seeds bodies of its scope (like merge solids for the mirror, [pattern.md](pattern.md) section 5). The translator determines the scope (`Builder::touched`): the tools are the new bodies of a preview of the feature without Boolean and the seeds; whether a tool touches a body is decided by `AnalysisWorld::bodies_touch` (two faces within the sum of their tolerances, or one body inside the other). If a tool stays separate, `ToolOperation::Add` reports `NoContact`, because in the kernel the user wanted to add material; the translator then builds what CADFS builds: for the extrude a second feature with the separate regions as new bodies (`Builder::separate`), for mirror and pattern the copies as new bodies and a union of the scope with all copies as a further feature, in which the copies that touch nothing stay as they are (`Builder::insert_copies`). `REMOVE` is `ToolOperation::Remove` on all bodies except the seeds, then a further feature of the program feature: the subtraction of the seeds from these bodies without keeping the tools, or, where it subtracts nothing, the deletion of the seeds (`Builder::insert_copies`).

| Operation | Tool | touches / intersects | Result |
|---|---|---|---|
| `ADD` | new body | a body | united |
| `ADD` | copy | its seed | united (half mirrored and joined) |
| `ADD` | copy | another body | united, with its seed if it touches it |
| `ADD` | seed | another body that no copy touches | united |
| `ADD` | – | body touches only a body that a tool touches | separate |
| `ADD` | new body or copy | a body only in an edge or a point | in the scope; united with the bodies with which it shares a face or volume |
| `ADD` | new body or copy | nothing | body of its own |
| `REMOVE` | copy and seed | another body | subtracted, seed vanished |
| `REMOVE` | seed | no body | seed vanished |

### Evidence

Measured on the references (STEP) and on the touching of the bodies before the operation, checked pairwise with the kernel's union:

- Seed touches a body, the copy too: all three one body (00042600, 00079505, 00296595, 00316719; circular pattern 00388318, 00927239, 00938995).
- Seed touches a body that no copy touches: one body (00926642).
- Copy touches only its seed: one body (00031210 and more, 54 mirrors of this kind in 61 correct parts).
- Circular pattern `REMOVE`: the seed is missing in the reference, and its volume is smaller by its share in the body (00078364: 2460.605 − 2 · 15.760 = 2429.086; 00197783, 00320981, 00363260, 00634094; in the correct 00748654 exactly by the volume of the seed, 20.713).

- A tool touches a body only in an edge, and this body shares a face with another body the tool touches: all one body. 00749404: the plate (a body of its own, `NEW`) lies with its bottom side on the frame; the tool of a later `ADD` (up to the bottom side of the plate) shares a face with the frame and abuts the plate only along the edge y = −600; the reference has frame and plate as one solid. 00702254: a plug in the pipe, the tool touches the plug in a face and the pipe only in a circular edge; the reference unites pipe and plug. Likewise correct with the rule: 00160388, 00551518, 00944092, 00962773.
- Copies of a mirror or circular pattern `ADD` that touch nothing stay bodies of their own (00017759: four of five images without touching, the reference has them as solids of their own; the part then fails at an edge of the copy of a blend). Correct with the rule: 00066361, 00304532, 00951959; 00351731 already through touching in an edge.
- Run of the original models: 00160388 and 00962773 are no longer correct there. In 00962773 geometry and volume of both references are the same (8,670,072); the prepared one unites the rod that touches the cylinder only in an edge with it, the original one does not. The references contradict each other; the goal is the prepared run (as in [library-imprint.md](library-imprint.md), "Coinciding sources").

Of 101 parts with mirror or circular pattern `ADD` (correct, with a wrong number of bodies or `NoContact`), only 00545722 contradicts the rule: there the mirror plane is a face of the seed itself, seed and image share the face, and the reference leaves both separate. That stays open.

Counter-evidence from the run of the original models, 00555008 (mirror `ADD` of two seeds): seed A is the large body, seed B sits on it with a whole face (z = 210) and ends 0.1 mm before the mirror plane, its image misses it by 0.2 mm. The reference of the original model unites A with both images and leaves B separate (2 solids, volume 543,716.635 and 17,963,592.914). The rule above makes B as a seed a tool that touches A, and unites everything into one body. In the prepared program (other directions of the circles) B touches its image, and the reference has one solid, like the rule. So seeds that only touch each other stay separate here, while in 00926642 a seed is united with a body that no copy touches. Which rule explains both (kind of touching, seed against seed, order of the union) cannot be decided with these parts; open.

## Groups of the 74 parts

Status `0819afd7a`, 74 parts with a wrong number of bodies, plus the 7 parts whose mirror or circular pattern `ADD` fails with `NoContact`. Grouped as below; "overlapping lines" means: a sketch of the program has a line on an earlier one, and a query names one of the two (scan of the programs).

| Group | Parts | Cause | Status |
|---|---|---|---|
| tool touches a body only in an edge | 6 | body not in the scope | built (rule above): 6 correct, plus the bodies set aside in the kernel's union |
| copy of a mirror/pattern `ADD` that touches nothing (`NoContact`) | 7 | kernel fails, reference keeps the copy | built (rule above): 4 correct, 3 fail differently afterwards (00017759 edge of the copy of a blend, 00228192 order of intersections, 00711879 `BelowMinimumSize` in the Boolean) |
| overlapping lines, a query names one of the two | 28 | regions of the imprint queries (the earliest source does not explain all, e.g. 00711062 in the volume; no rule explains all, at most eight parts depend on it: [library-imprint.md](library-imprint.md), "Who names a shared piece: candidates") | block IMPRINT queries, measured |
| overlapping lines that no query names | 8 | not investigated | open |
| reference has bodies several times, congruent | 8 | 00410232: a surface extrude of a line, the reference has three equal sheets; 00945432 six equal cylinders; 00057299, 00076476 duplicate solids. The program does not carry this | not derivable |
| further selection of regions (volume deviates) | ~19 | region queries, mostly the first extrude | block IMPRINT queries |
| text: glyphs 2 µm beside the edges of the model | 1 | 00346500: the body of the glyphs stays separate, the tool comes only within 2.2 · 10⁻³ mm of it | block text |
| touching on an area of 10⁻⁵ mm² | 1 | 00138138: two bodies share a tiny face, the reference leaves them separate | open |
| mirror plane is a face of the seed | 1 | 00545722 | open (see above) |
| rest | 2 | sheets (00190091), thin tool (00237521) | open |

## Groups of the 140 parts (earlier status)

Status `b16624b95`, 140 parts with a wrong number of bodies. Grouped by the first feature from which our number deviates from that of the reference, and by the difference of the volume (same total volume means: the same geometry, united differently).

| Group | Parts | Cause | Status |
|---|---|---|---|
| mirror/pattern `ADD`, seed as tool | 21 | seeds not tools of the union | built (rule above) |
| circular pattern `REMOVE`, seed as tool | 5 | seed stayed a body | built (rule above) |
| regions of a query: a line lies on an earlier line | ≥ 51 | imprint edge of an entity lying on an earlier one | built, [library-imprint.md](library-imprint.md) |
| further selection of regions (our volume larger, mostly an extrude) | ~30 | region queries | open |
| `ADD` with several bodies in the scope | 5 | kernel reported a tool as separate that touches a body after the first | 1 built (00852609), see below |
| copy of a mirror/pattern `ADD` that touches nothing | 4 | kernel fails with `NoContact`, reference keeps the copy | built (rule above) |
| rest (thin tools, contact only at edges, geometry) | ~30 | various | open |

### Imprint edges of an entity lying on an earlier one

If a line of a sketch lies wholly or partly on an earlier line, then a region query with an imprint edge `derivedFrom` the later line does not name the region on its side in the reference (00080756: `E1.bottom` on `E0.bottom`, the region above `E2` is missing in the reference; 00067951: the arms of a cross whose ends lie on the inner rectangle). The translator, by contrast, lets each coinciding source name its shared piece (module docs of the translator, commit `d6c8383f5` for the original models). Of the programs with this pattern, 40 are correct, 51 have a wrong number of bodies and 62 another reason in `Built`. The rule belongs to the block IMPRINT queries; a change must also check the original models. Built is the rule of the earliest source (decision and measurement in [library-imprint.md](library-imprint.md), "Coinciding sources"): a shared piece is an edge of the earliest entity, a later one names no face there; prepared 69 → 139 of the programs with overlapping lines, original 127 → 58 as a known consequence of the lost order of the original models.

### `ADD` with several bodies in the scope

The kernel's union takes the first body of the scope as the target and the others together with the tools as tools. A body of the scope that touches the first only at an edge is set aside and united again later; if a tool that was already a piece of its own then takes it in, the result carries the name of the tool. The kernel therefore reported the tool as separate (`NoContact`), although it touches a body of the scope (00852609: shaft and head, which touches the shaft only at the rim, each with a cross piece from an extrude). Built: a tool stays separate if the body in which it lies has no face of a body of the scope, recognized by the names of these faces before the union; the name of the body does not decide (`tool.rs`, `add`). With this the contract of `ToolOperation::apply` ("a tool that touches no body of the scope") holds independently of the order in which the union takes in the pieces.

00702254 (a pipe is united in the reference with a plug that only the tool touches; the tool touches the pipe only in a circular edge) is explained by touching in an edge (principle above): the pipe is in the scope, and pipe and plug share a face. 00852609 does not contradict this: shaft and head are both in the scope, but touch only in an edge and stay separate.

### Union of bodies that are set aside

The kernel's union (`OperationsWorld::boolean` with `Unite`) takes the tools one after another and sets aside a tool that touches the bodies only in an edge or a point; it is united again as soon as the bodies have grown. If all following tools were set aside as well, they stayed separate, even where they share a face among themselves: the result was not the union of the operands and depended on the order of the tools. With touching in an edge this occurs in the scope (00050353, 00558140, 00566680: frame in the scope via an edge, the tool shares a face with another body of the scope). Built: the bodies that lie set aside at the end are united among themselves, and what that leaves is added to the bodies (`steps` in `boolean.rs`).
