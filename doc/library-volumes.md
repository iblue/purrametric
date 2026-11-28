# Volume and area in the library run

Part of [library-goal.md](library-goal.md): the built parts (`Built`) whose first reason is a different volume (`volume <ours> instead of <reference> (tolerance 1 %)`) or a different area than that of the reference. The method is that of [library-bodies.md](library-bodies.md): per part the volume and the bodies after each feature and the solids of the reference; grouped by the first feature from which our build leaves the path of the reference, and by the piece that explains the difference in volume.

## Goal

The translator builds the same geometry from a program as CADFS, because it translates each operation with the same rule. No rule for individual parts: every rule below explains all parts it affects, including those already correct.

## Principle: an extrude has one direction

An `extrude` of CADFS has exactly one direction: the normal of the plane of its first entity (the first query of `entities`; a region of a sketch has the normal of the sketch, a planar face of the model its outer normal), reversed with `oppositeDirection` or a negative depth. All entities are extruded in this direction, including those whose plane points the other way: such a face goes into the material instead of out of it.

The kernel extrudes the regions of a sketch along its normal (`flip` against it); the translator turns an extrude of the program into one feature per sketch or per face of the model ([library-goal.md](library-goal.md), section Principle). From this follows the rule of the translator (`Builder::group_sweeps`): each of these features gets `flip` such that it goes in the one direction of the program, i.e. the `flip` of the program, reversed for a group whose plane is antiparallel to that of the first.

| Plane of the group against that of the first entity | Result |
|---|---|
| parallel, same normal | like the first |
| parallel, opposite normal | against its own normal, i.e. in the direction of the first |
| oblique | along the normal of the first, oblique to its own plane: the direction of the extrude as a parameter of the kernel ([extrude-start-draft.md](extrude-start-draft.md), section 7), every length along the direction |

The same holds for the curves of a surface extrude of several sketches (`Builder::surface`). Revolve, sweep and loft are not affected by the rule: their direction comes from the axis, the path or the sections.

### Evidence

Measured on the boxes and volumes of the references (STEP):

- End cap and start cap of an extrude extruded together, end cap first: the start cap goes into the material, the box of the reference ends at the start plane (00792995, 00970880). Start cap first: the other way round (00718219).
- Regions of a sketch on the bottom side and the top side of the model: the top side goes down into the material (00733239: the reference has the face at z = −0.5 mm, which the top side at 8.5 mm reaches with the depth 9; 00884135, 00533160 as `REMOVE`, which removes nothing on the side of the face).
- Oblique planes: in 00098000, 20 bodies from regions of equal area and equal depth have different volumes in the reference (88 to 266 instead of 343), as an extrude oblique to the plane yields with the factor of the cosine. Of the six parts with oblique groups, none was correct.

Measured over the 225 parts with an extrude or revolve of several groups and the sample of 300 correct parts: 18 parts newly correct, 0 regressions; 6 parts with oblique groups are Unsupported instead of `Built`, `FeatureFailed` or `Timeout`.

## Groups of the 101 parts

Status `0819afd7a`: 91 parts with wrong volume, 10 with wrong area. Per part the pieces our build has more than the reference and the reference more than our build (difference of both in the kernel's Boolean, the reference read into the world of the model), and for each piece the last feature after which its center of mass lies in the material or no longer lies in it. "Overlapping lines" as in [library-bodies.md](library-bodies.md).

| Group | Parts | Cause | Status |
|---|---|---|---|
| overlapping lines, a query names one of the two | 37 | regions of the imprint queries. 00711062: `E3` lies on the earlier `E2.top`, the query of `E2.top` in the reference names only the region that `E3` does not touch; the rule of the earliest source names both. No rule from the program explains all cases; at most eight parts depend on the choice of who names the shared piece ([library-imprint.md](library-imprint.md), "Who names a shared piece: candidates") | block IMPRINT queries, measured |
| the first extrude has more material than the reference | 10 | regions of the imprint queries of the first sketch (00008265: 9 notches are missing in the reference) | block IMPRINT queries |
| loft | 10 | surface between the sections, sections from faces of the model | open |
| spline in the sketch | 5 | regions of a fit spline | open |
| text in the sketch | 3 | regions of the glyphs | block text |
| rest | 36 | various; the difference often fails in the Boolean (reference made of B-splines) and then shows no feature. Among them 00830868 (`MERGE` with `TDD`), 00678439 (`CAP_FACE` of a removed cap), 00141112 (program contradicts the reference) | open |

The rule of touching ([library-bodies.md](library-bodies.md)) makes none of these parts correct.

## Groups of the 157 parts (earlier status)

Status `ed7844fd1`: 145 parts with wrong volume, 12 with wrong area. Grouped by the first feature from which our build deviates from the reference; where a part has several characteristics, the first one in the table counts.

| Group | Parts | Cause | Status |
|---|---|---|---|
| extrude of several groups in different directions | 15 | each group along its own normal | built (rule above): 11 correct, 3 oblique and Unsupported, 1 `TranslationFailed` (00733239, see below) |
| a line lies on an earlier line, a query names one of the two | 83 | regions and edges of an entity lying on an earlier one ([library-bodies.md](library-bodies.md), section Open) | block IMPRINT queries, not touched |
| further selection of regions (filter of the imprint faces, intersection points by their order) | 31 | region queries; mostly an extrude with more or less area than the reference | block IMPRINT queries, not touched |
| sketch on a region or face whose edges close the regions | 13 | imprint of the geometry of the model: the reference cuts the regions off at the edges of the plane of the sketch (00315069: the ring between two rectangles instead of the whole outer one; 00220922: the half circle inside the face instead of both halves; 00133988: the hole stays free) | block IMPRINT queries, not touched |
| loft | 5 | different surface between the sections (0.3 to 3%; 00611964 more) | open |
| spline in the sketch | 4 | different regions of a fit spline (00140145: closed spline with self-intersection) | open |
| text in the sketch | 3 | regions of the glyphs | open |
| query of a face | 2 | 00830868: `MERGE` with `TDD` names both side faces, the reference one (fillet twice as big); 00678439: `CAP_FACE` of a cap that the shell removed names the rim of the wall in ours | open |
| program contradicts the reference | 1 | 00141112: an `ADD` of depth 1 mm, in the reference a body of depth 5 mm | open |

## Open

- An extrude oblique to the plane of its profile (6 parts): built, the direction is a parameter of the extrude ([extrude-start-draft.md](extrude-start-draft.md), section 7).
- 00733239: With the one direction, the top side goes through the material and creates the face at z = −0.5 mm like the reference; after that the `CAP_EDGE` query of the last fillet (start edge of `E4.top` of the first extrude) no longer names an edge, and the translation fails. The reference builds the fillet; which edge it names is open.
- 00707798 and 00964630 (in the group of lines on lines): a `CAP_FACE` or `CAP_EDGE` query names a later line that lies on an earlier one; the translator finds no edge or one edge too many. This is the same open rule as for the regions.
