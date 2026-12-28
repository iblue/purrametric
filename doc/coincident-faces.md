# Coincident Faces in the Boolean

This document specifies how the Boolean decides that Faces of two Bodies lie on each other: where it asks, the rule that tells it for Surfaces whose definitions show them to be one map, the cases, the costs, the tests and what is open. The Boolean as a whole is in [features.md](features.md) (the bullet Boolean); how the code is documented is in [writing-docs.md](writing-docs.md).

**Status:** built. The rule of one map was decided on 2026-12-20.

## Goal

Where a Face of the target and a Face of a tool lie on each other, wholly, partly or only touching along an Edge or a ring of Edges, the Boolean takes what they share as one region and never as a Curve of crossing. For example, the end of a disc raised from a Surface Sketch and the end of the rest of the sketch, raised after it, lie on one Surface and touch along the circle. Two Surfaces that lie on each other have no Curve of intersection to trace. The search of the intersection without a closed form finds that they lie on each other only from a candidate: a pair of pieces at its minimum size, or a nearly flat piece asked for a tangency, at which both Surfaces stay within the tolerance of each other across the whole region. Every piece of one Surface lies on a piece of the other, so no pair of pieces parts, and the pairs grow fourfold with every level of the subdivision. Whether a candidate ends the search before the limit of pairs depends on the region and the curvature. Measured on two slabs on a saddle over ±0.8 whose ends lie on one offset Surface and touch along the rim of a hole, an octagon of radius 0.25 or a square of ±0.25 along the parameter lines: the search ends at the limit of pairs (`UncertainReason::PairLimit`), and the Boolean fails with `IntersectionFailed(FaceFace, NotConverged)`. Pieces of one map that only touch fare no better without the sections as hints: two equal NURBS patches over u [−5, 0] and [0, 5] end at the limit of pairs after 3.96 s, and two equal offset tubes touching one period apart give one branch and an undecided region. The goal is that every pair of Surfaces whose definitions show that they lie on each other is known as such before it is searched.

For isolated crossings between branches, see [Crossing branches in a Boolean](surface-junctions.md).

## Where the Boolean asks

In phase 3 the Boolean asks each pair of Faces whose boxes meet one of three questions, in this order (`Table::cut_through` in `pm-operations`):

1. **Both Faces are whole closed Surfaces** (Faces without Loops, a ball, a torus): the samples of one Surface lie on the other (`whole_surfaces_on_each_other`).
2. **The sections on the pair form a ring:** the Faces lie on each other inside the ring if samples inside it lie on both (`FaceRef::coincidence`).
3. **Otherwise**, and wherever the Faces only touch along the ring: the intersection of the two Surfaces over the search region, the parameter boxes of the Faces or of the ring, with the sections as known branches (`FaceRef::intersect`). The intersection says where the Surfaces lie on each other, and the Faces keep the known branches there.

Question 3 meets every pair of Faces that lie on one Surface and only touch: the disc and the rest of a sketch, two halves of a Face split along a line, two Faces side by side. For them the intersection must know that the Surfaces lie on each other. It knows this in two ways and searches otherwise:

- **A closed form** for the analytic kinds and the families: two planes, Surfaces about one axis, ruled Surfaces along one direction, sweeps of one motion (see the module `surface_surface` of `pm-geometric-algorithms`). Two equal spheres, cylinders, planes or tori lie on each other by their closed form, wherever their ranges lie. None of these covers a NURBS Surface or a procedural Surface without a family (loft, guided loft, blend, offset Surface).
- **The rule of one map** below, for every pair that no closed form covers or that the closed form of its family leaves to the search (an extrusion of a profile that does not lie across its direction).

**Faces that question 3 meets share no region.** A region they share is bounded by their Edges, and every such Edge is a section, so the sections would close a ring. If the Faces lie on one Surface and share a region all the same, a part of its boundary is missing among the sections. The Boolean then fails with `IntersectionFailed(FaceFace, Coincident)` at an open end of the sections. It asks this of Surfaces whose definitions show that they are one (`Surface::coincidence`). That the intersection finds them on each other is no proof: a front that runs out of a wall without curvature stays within the tolerance of the wall over a stretch and only touches it. And the search covers only the common part of the boxes of both Faces: where a chamfer meets a Plane in its rim, that part is a slab as thin as the tolerances, in which the piece of the Cone lies within the tolerance of the Plane although the two cross at an angle. Two Surfaces whose definitions do not tell, such as two offsets of one map, are not checked. Taken as a touch, the region would stay on both Bodies, and a union would leave two Bodies that share a Face and call it a success. The sections tell it without samples: an Edge of one Face inside the other bounds a common region, and two Edges on each other bound one where both Faces lie on the same side of them (`Table::bounds_common_region`).

## Principle

**Two Surfaces that their definitions show to be one map over the parameter ranges of the search region lie on each other where those ranges overlap, and nowhere else. They are not searched.** (Decided on 2026-12-20.)

One map means one function of (u, v) that each Surface is, within the tolerance, at every parameter of its range. Over their ranges the two Surfaces are then pieces of the same map. They share exactly the points of the parameters both ranges hold, because a map that does not meet itself gives different points at different parameters. The definitions decide this; no samples, no search, and no tolerance other than that of the pair.

What two ranges hold in common is decided per direction: they overlap (by more than the parameter resolution), touch (within it, whether they share a sliver or lie apart by one) or lie apart. The place of a touch is the middle of what the ranges share there, or of the gap between them, also where one range is a sliver inside the other. In a periodic direction this holds at every multiple of the period by which one range is moved, and ranges where either covers a whole period overlap. From the two directions follow the cases, with nothing else to decide:

| u | v | The Surfaces share |
|---|---|---|
| overlap | overlap | a region, the normals the same way: the whole result |
| touch | overlap, or the other way | the rim: the parameter line of the first Surface at the place of the touch, over what the ranges share along it, a touch (`Tangential`); off the second Surface by nothing where the definitions are one map exactly, by at most the tolerance otherwise, which is its deviation |
| touch | touch | the corner: a point (`Touching`) |
| apart in either direction | | nothing |

A periodic direction can give several touches and overlaps, one per multiple of the period; each pair of them gives its piece. Where a rim would run along a direction in which a range covers a whole period, along a pole, or over an unbounded range, the pair is searched.

Which pairs are one map (`Surface::equals_within_over` in `pm-geometry`):

| Pair | One map where |
|---|---|
| equal values of any kind | always |
| two NURBS Surfaces | they are the same map within the tolerance over all their parameters (`Surface::coincidence`, `Same`) |
| two lofts | one blend, and each section one piece of a Curve or one point over the range in u of its side; a section run straight on beyond the ends of a range (`LoftSurface::straight_beyond`) is its piece between those ends |
| two offset Surfaces | distances within the tolerance, and bases that are one map over the ranges exactly |
| every other pair | never: the definitions do not tell |

**A continuation is its definition inside the range it continues from.** Skin builds the image of a Face on the straight continuation of its Surface beyond the parameter box of the Face. Two Faces of one Surface Sketch thus get the continuations of one loft from two boxes: the disc from [0, 1] in u, the rest of the Face from [−1.17·10⁻¹⁰, 1 + 1.17·10⁻¹⁰], because its Curves along the ends of the loft stray that far. The two values differ, yet over each Face's own range both are the loft. The rule compares the ranges exactly. A range that reaches the ray of a section, even by a rounding, is not inside its continuation, and that pair is searched as before.

**Offsets need bases that are one map exactly.** One map has one normal at every parameter, so offsets of it by distances d₁ and d₂ lie |d₁ − d₂| apart there. Two bases that are one map only within the tolerance can have normals that differ by any angle at a ripple below the tolerance, and their offsets can lie far apart. This is the same demand as the separation within a normal family ([offset-surface.md](offset-surface.md), "Separation within a normal family"), which proves two offsets of one base by different distances apart.

**Why the sphere worked and the spline did not.** The offset of a sphere is a sphere ([offset-surface.md](offset-surface.md), "Which surface gets which offset"). Two raised regions of a Surface Sketch on a dome have spheres as their ends, and the closed form of two spheres about one centre lies them on each other. The offset of a NURBS Surface, a loft or a SubD patch is an offset Surface. Before this rule, only two NURBS Surfaces of one map were known to lie on each other without a search. So two equal offset Surfaces, and two offset Surfaces on continuations of one loft, went to the search, which ended at its limit of pairs in the report and in the cases marked "failed before" below. The rule makes the pairs without a closed form what the closed forms are for the analytic kinds: known where the definitions show them to be one, the same rule for every kind.

## Cases

Measured with regions of one Surface Sketch on a Face of each kind, each raised by an Extrude of depth 0.5 (0.3 on the torus), by Add and by Remove:

- **Touch:** a disc, then the rest of the Face around it, one Extrude after the other.
- **Split:** the halves of the Face on either side of a line, one after the other.
- **Wholly:** the disc as a new Body, united with the Body after the disc was raised into it, or subtracted from it after the disc was sunk into it (the Boolean feature).
- **Partly:** two crossing circles. The union of one circle with the lens is a new Body, united with or subtracted from the Body after the lens and the other circle were raised into it or sunk into it.

| Face | Touch | Split | Wholly | Partly |
|---|---|---|---|---|
| plane | builds | builds | builds | builds |
| cylinder | builds | (the sketch has no regions at the line) | builds | builds |
| sphere | builds | (Thicken fails alone with `EdgeLost`) | builds | builds |
| torus | builds | (the sketch fails with `OverlapsItself`) | builds | builds |
| round of a block (a cylinder) | builds | builds | builds | builds |
| NURBS (a Freeform rebuild of the top, degree 3) | builds, failed before | builds | builds | builds |
| SubD | builds, failed before | builds, failed before | builds | builds, failed before |
| offset of a NURBS (the end of a raised disc) | builds, failed before by Add | builds | builds, failed before | builds |

"Failed before" is `IntersectionFailed(FaceFace, NotConverged)` without the rule. Where a case builds, touch and split change the volume by that of each region raised or sunk alone, within 10⁻⁸ mm³. Partly changes it by the new Body less the lens. Wholly by Add changes nothing. Wholly by Remove fails with `NothingRemoved` on every kind, as it must: the new Body lies in the pocket of the disc.

## Cost

O(1) per pair for equal values and for pairs without a rule. For two lofts, a comparison of the pieces per section. For two NURBS Surfaces, that of `Surface::coincidence` (some evaluations, then the Bernstein pieces of both). For a periodic direction, the periods at which the ranges meet. Per rim the parameter line of the first Surface, per corner one evaluation. Each pair this decides saves the search to its limit of pairs, which costs its subdivision at every level.

## Tests

- `pm-geometry`, `coincidence::tests`: equal values of any kind against other kinds without a rule; two NURBS Surfaces within and beyond the tolerance; two continuations of one loft over ranges inside and beyond those they continue from; offsets by distances within and beyond the tolerance, of bases one map exactly and only within the tolerance, and of continuations of one loft; a negative tolerance and an empty range.
- `pm-geometric-algorithms`, `surface_surface::tests`: two NURBS Surfaces and two offsets of one map lie on each other where their ranges overlap, have nothing in common apart, touch along the rim where the ranges touch, within the parameter resolution on either side and where one is a sliver inside the other, off the second Surface by the tolerance where they are one map within it and by nothing where exactly, and in the corner where they touch in both directions; ranges overlap and touch across a period, near-touches and slivers with and across a period, and touches at both ends at two multiples of it; two equal extrusions that the family of extrusions leaves to the search are one map.
- `pm-operations`, `boolean_tests::slabs_whose_ends_lie_on_one_offset_surface_and_touch_along_a_rim_unite`: the smallest case of the Boolean, two thickened sheets on a saddle that touch along the rim of an octagonal hole; without the rule it fails at the limit of pairs.
- `pm-features`, `surface_extrude_tests`: the cases of the table that failed before. Touch on the NURBS top and on the SubD cube, and split on the SubD cube, raised and sunk, each change as the region alone (`regions_of_one_sketch_on_a_spline_raised_one_after_the_other_change_the_volume_as_each_alone`); partly on the SubD cube raised and sunk, and wholly on the offset of the NURBS top raised, through the Boolean feature, each the Body with every region raised or sunk alone (`bodies_raised_from_overlapping_regions_on_a_spline_unite_or_subtract_as_all_raised_at_once`).
- `kernel/parts/bugs/the-rest-of-a-lofted-belly-raised-by-add-after-a-circle-of-the-same-surface-sketch`: the bug report, both Extrudes by Add.

## Open

- Two bases that are one map only within the tolerance (one NURBS refined on other knots) do not make their offsets one map. Their pairs are searched.
- A rim along a direction in which a range covers a whole period, along a pole, or over an unbounded range is searched: the rule gives no Curve for it. What the ranges share along a whole period is the other range, but a range that covers a period holds some of its points at two places or more (both ends of one period, or more than a period), so the multiples of the period give that piece more than once or cut it at the seam, and a rule for one place of it is still missing. Measured on two equal offset tubes touching in v, without hints: one over a whole period and one over a part give one `Tangential` branch from the search in 2.9 ms; a over u [0.3, 0.3 + 2π] and b over u [0, 1], across the seam of a, give one branch and an undecided region (`PairLimit`), with both PCurves a period outside their ranges (0.7 beyond that of a, 6.28 beyond that of b).
- A Face whose box reaches beyond the range its continuation was built from, even by a rounding, is not covered.
- Merging Faces after the Boolean (`shares_surface_with` in `pm-face-algorithms`) knows equal values and the analytic closed forms, not the rule: the End Faces of the disc and of the rest on the loft of the report lie on offsets of two continuations and stay two Faces with a ring of Edges between them.
