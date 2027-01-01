# Loft: how far a guide reaches

Part of the goal of opening the part files of the earlier application ([fwpart-compatibility.md](fwpart-compatibility.md), package `loft`). How a loft moves onto its guides is described in the module `guided_loft_surface` of `pm-geometry` and in `outer_guidance` of the loft in `pm-operations`; this document gives the rule by which a Loft chooses what a guide moves, and the translation of the old loft onto it.

## Goal

The guided loft of the earlier application and the one of this kernel differed by up to 12 % of the volume on the same sections and guides (the Loft Sample: 8591.07 here against 9765.62 there). The kernel moved a loft onto its guides as CADFS does (the system the reference parts of the test library come from); the earlier application let the move of each guide reach to the next guide by default. Both are a choice of the user, as in other systems ("guide influence"): the Loft gets it as a parameter, and the translation maps the old choice onto it.

## Principle: a guide moves its anchor, and a stretch follows its anchors

A guide moves the point of the side edge it runs along onto itself. The outer loop of the sections is cut into **stretches**; the **anchors** of a stretch are its guides and the side edges at its ends that no guide runs along, which stay where the loft without guides puts them. Every point of a stretch moves by the **map** of its stretch, and what the map misses at the anchors is blended between the two anchors the point lies between, in proportion to the fraction of the length of the loop between them (the lengths of the pieces averaged over the sections). So every guide lies on the surface, and the influence of the guides is the one choice of where stretches end and which map they follow:

| Influence | A stretch ends at | Map |
|---|---|---|
| to the next sharp side edge (`ToNextSharp`, the default) | the sharp side edges, and the ends of an open contour | the affine map that carries the anchors onto their targets by least squares and keeps the normal of the sections (`StretchMap::Affine`) |
| to the next guide (`ToNextGuide`) | the ends of an open contour only | none (`StretchMap::Identity`): every point moves by the blend of the moves of its two anchors, S = L + (1 − f) δ_a + f δ_b |

The cases follow:

| Case | To the next sharp side edge | To the next guide |
|---|---|---|
| guides between sharp side edges (a guide in the middle of each side of a rectangle) | each side tilts about its kept corners out to its guide, the other sides stay | every corner moves by the blend of the guides beside it: a sixth of the way round from one, by 5/6 of its move and 1/6 of the move of the other |
| a guide at a corner of a polygon | the two sides at the corner tilt about their other ends | the whole polygon moves along with the guide |
| two guides opposite each other on a circle | the circle becomes an ellipse out to the guides, as wide across them as before (the affine map) | every point moves along the line of the guides by the blend of their moves, those halfway between them not at all |
| four guides around a circle that bulge alike | the circle stays round | the points between the guides move by the blend of the moves, the circle does not stay round |
| one guide on a closed loop without sharp side edges | the ring is scaled and turned about its centre where the guide makes a surface of revolution (`LoftGuidance::Ring`), else moved along unscaled | moved along unscaled |
| an open contour | its ends are kept where no guide runs; the stretches between them are cut at sharp side edges | its ends are kept where no guide runs; the move reaches past sharp side edges to them |
| only straight guides between two sections | the loft without guides | the same |
| a side Edge between two anchors | the added correction can turn there | the same |

The section maps share speed where the sections join smoothly and the guide correction cannot turn. This determines the parametrization. The continuity of each finished side Edge follows from its two Faces. Once both Lanes exist, the kernel checks their oriented normals along the Edge with the same tolerance as for other joins. Two opposite guides on circles illustrate the distinction. An affine stretch gives two halves of one ellipse, tangent at both guides. Blending the guide displacements by length can leave a crease at each guide, even though the same sections and guides meet there.

Without guides the influence has no effect. A loft with the affine map and two anchors on a straight stretch moves as the blend does: the affine map carries every point of a segment to the same fraction of the way between the targets of its ends (tested against each other in `pm-geometry`).

## Edges of a guide that a blend takes whole

A Fillet that stops short of an end of its Edge leaves a piece of the Edge there, and a guide along both is chosen as two references: the piece, and the Edge where the round meets its support. A small change before it, e.g. a fill that meets a wall more exactly, can let the round reach that end. The piece is then gone, and the Edge of the round goes on in its place, so the chain is whole without it.

| The lost Edge | The other guides | Result |
|---|---|---|
| was rounded or chamfered | one of them is an Edge of the Face that blend made from it | it is left out, with the warning `Loft.GuideEdgeTaken` |
| was rounded or chamfered | none is an Edge of that Face | `Reference.Lost`: nothing runs where the Edge was |
| is gone for another reason | any | `Reference.Lost` |

The names decide, not positions: the Face of a blend is named after the Edges it was made from (`Name::borders_blend_of`). The loft then checks as always that every chain meets every section, so a chain that is not whole after all is refused.

## The old loft

The old loft (earlier code base, `fw-ops/src/loft/guides.rs`) gave each guide an influence: `next` (the default) to the next guide or free end, `sharp` to the next sharp joint of the first profile, `global` by the inverse square of the distance to every guide. Its weights were hat functions of the fraction of the loop, falling linearly to the end of the reach, and the sections were the plain loft moved by the weighted moves of the guides. That is the blend of this kernel; with `next` it is `ToNextGuide`, with `sharp` the stretches of `ToNextSharp` with the blend instead of the affine map. Every guide of the files at hand has the default `next`; the column `sharp` is measured with the influence changed by hand. Measured on the same sections and guides (old against this kernel):

| Part | `next` | `sharp` |
|---|---|---|
| two rectangles 20 × 10, guides through the middles of two opposite sides (the unit test of the translation) | 2229.1787 against 2229.1789 (the rule: 2000 + 50/3 of the area of the arc) | 2136.0960 against 2135.6780 (0.020 %) |
| Loft Sample (two rectangles turned against each other) | 9765.62 against 9768.31 (0.028 %) | 8593.87 against 8591.07 (0.033 %) |
| `2026-10-19-183054-cannot-shell` | 180383.1 against 180348.4 (0.019 %) | 178677.9 against 178736.9 |
| `2026-10-19-194044-fillet-on-loft` (circle to square, four guides) | 963978 against 965052 (0.11 %) | |
| `2026-10-19-131741-thicken-creates-invalid-geom` (surface) | 2352.3 against 2352.33 | |
| `2026-10-19-131921-cannot-fillet` (surface, area; two rectangles at a right angle, guides through the middles of two opposite sides) | 2352.285 against 2352.334 (0.002 %) | 2203.01 against 2188.06 (0.68 %) |

The rest of the difference is the old surface: it moved the control points of each piece of the sections by the weights at its ends with a smooth step between, and interpolated the sections between stations, where this kernel moves the exact loft. On lines the smooth step gives the same area as the linear blend; on arcs (the circle to the square) the two kernels differ by 0.11 %.

What follows the loft can still differ. In `2026-10-19-131921-cannot-fillet` the sheet is thickened by 1 to its back: 2239.34 here against 2303.94 there (2.8 %), to its front 2464.63 against 2461.53 (0.13 %). The volumes of the two sides of a thickened sheet add up to twice its area times the thickness, up to the integral of the Gaussian curvature times t³: 4703.97 here against 2 · 2352.33 = 4704.67 (0.015 %), 4765.47 there; the earlier kernel's back side is 61.5 too large, the difference is not the loft. In `2026-10-19-195652-cannot-extend-surface` and `2026-10-19-201054-extend-surface-c0-knots` the fillet along the side edges of the loft between its guides stops (`Blend(Unsupported(Surface))`: the blend folds only along lines and circles between supports that keep their shape along them); in `2026-10-19-131741-thicken-creates-invalid-geom` and its twin the fillet on the surface loft is not manifold, with either influence it fails. Those are fillets on a loft, not the loft.

Lofts without guides that the translation now reaches differ by the matching of the sections, not by the guides:

| Part | Here | There | Why |
|---|---|---|---|
| `p13-loft-unlike-profiles` (the loft alone: a square 40 × 40 with corners of radius 8 to a circle of radius 12, 60 apart) | 56920.47 | 55567.21 (2.4 %) | a different number of pieces: the old loft halved its longest piece until the sections had as many, and joined piece to piece; this kernel matches by the fraction of the arc length |
| `p20a-propeller` (whole part) | 13884.08 | 13618.21 (1.9 %; the loft alone 0.53 %) | ellipses of one piece each: the old loft started each at its own start and turned it for the least twist; this kernel starts each ring at its point nearest the start of the ring before |

The translation (module `loft` of `pm-fwpart`, its table) maps `next` onto `ToNextGuide` and `sharp` onto `ToNextSharp`; `global`, guides of different influences and a single guide are unsupported (the old loft faded a single guide out halfway round a closed section, the influence to the next guide moves the whole section). The old loft matched the sections by the guides alone and ignored its `connectors` where it had guides: the translation leaves them out there.

The old sweep with guides (`guideMode` scale, stretch, turn) is not served by this: its guides scale, stretch or turn the profile about the path, which is the map of a stretch applied to a sweep surface. The guided loft surface is built on a loft surface; a guided sweep would be the same construction over the sweep surface, not built.

## Open

Options of the old loft without a counterpart here, each unsupported in the translation:

1. **A centre line** (`centreLine`, 3 lofts in the corpus, one counted: `p14-loft-s-centre-line`, with `followNormal`): the sections stand across the line in a frame that turns least about it (or follows its principal normal), the profiles blended in the coordinates of that frame and their twist about the line interpolated. A loft surface whose sections move along a frame of a curve, as a sweep moves its profile; not designed further.
2. **Conditions at the ends** (`startNormal`, `endNormal`: 4 lofts, all of files the earlier kernel fails; `startTangent`, `endTangent` with `startContinuity`, `endContinuity` up to G2: 2 lofts of the `y-pipe` files, tangent to the faces beside profiles of edges): the rule for the normal is in [loft-ends.md](loft-ends.md#conditions-at-the-ends-open), the tangent to faces beside the section needs the faces of the edges of a section.
3. **Guides tangent to faces** (`tangency` of a guide of edges): none in the files at hand.
4. **Connectors without guides** (3 files: `surface-loft-thicken-delete`, `Bug-Surface-Loft-Returns-From-Dead`, `Part1(24)`): the start of each section at a fraction of its loop, the others turned for the least twist, or points matched across all sections. The kernel matches sections by its own rules (centroids, start, connections); the old start at a fraction of a loop is no corner, and the least twist is not the kernel's matching, so these are unsupported until the matching of the old loft has a counterpart.
5. **The matching of sections without guides** (the table above): the halving of the longest piece and the least twist of the old loft against the fraction of arc length and the nearest start of this kernel. A different rule of the matching for every loft, not an option of the old file; a change of the rule of the kernel, not of the translation.
