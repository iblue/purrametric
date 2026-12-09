# Opening part files of the earlier application

Status: plan. The feature documents it links are drafts, not signed off.

## Goal

Every part file of the earlier application (`.fwpart`, format `formwerk-part`) opens in this application as a part of this kernel that builds the same bodies, and stays editable: its sketches keep their constraints and dimensions, its features their parameters and references, its variables their expressions. Users of the earlier application lose no part and no capability they relied on.

## Principle

**An old file is translated, feature by feature, into features of this kernel that do the same; it is never interpreted by a second implementation.** Where this kernel lacks a feature or an option the earlier application had, the feature is built in this kernel by its own rule, signed off first, and the translation maps onto it. The translator holds no geometry of its own.

The references of an old file name objects by the names of the earlier kernel, whose split and history suffixes (`F15.S.e2~1`, `F65.S.e9@F73.1~8`) follow its own order of computation and cannot be derived from the file. So the earlier kernel regenerates each file once and adds where its references resolved to, in space (the block `located`, described in the module documentation of the translator, `kernel/crates/testing/src/fwpart.rs`); the translator finds the objects of this kernel at those places.

## Open points

### Prerequisites

1. **The locator.** The tool of the earlier code base that writes the block `located` is lost: no file on disk carries one. It is rebuilt in the earlier code base. Several feature documents below name further data it has to write (placements of inserted parts and mates, the side a rib was built on, the ends of a variable fillet, the nets and edits of a freeform, the curves of curve features).
2. **Sketch constraints.** The translator brings sketches as solved geometry without constraints and dimensions; it maps them onto the constraints of this kernel (each old constraint has a counterpart; `raddiff` gets one by [sketch-radius-difference.md](sketch-radius-difference.md)).
3. **The translator in the product.** It moves from `pm-testing` into a crate of the product, reports codes for the i18n instead of English text, keeps a feature that fails in the tree as failed, and `OpenPart` recognises the old format.

### Features to build (drafts, each to be signed off)

| Old feature or option | Document |
|---|---|
| Draft, Move Face, Dome | [local-face-operations.md](local-face-operations.md), [draft.md](draft.md), [move-face.md](move-face.md), [dome.md](dome.md) |
| Thin Extrude and Revolve, Rib | [thin-features.md](thin-features.md), [rib.md](rib.md) |
| Lip/Groove, Pipe Cut | [edge-sweeps.md](edge-sweeps.md), [lip.md](lip.md), [pipe-cut.md](pipe-cut.md) |
| Variable fillet, full round, curvature-continuous and chord-width profiles | [fillet-variable.md](fillet-variable.md), [fillet-full-round.md](fillet-full-round.md), [fillet-profiles.md](fillet-profiles.md) |
| Project Curve, Edit Curve, curve features as sweep paths and guides | [curve-features.md](curve-features.md), [project-curve.md](project-curve.md), [edit-curve.md](edit-curve.md) |
| Freeform, Rebuild Face | [freeform.md](freeform.md) |
| Variables and expressions, radius difference dimension | [variables.md](variables.md), [sketch-radius-difference.md](sketch-radius-difference.md) |
| Assemblies, mates, interference | [assemblies.md](assemblies.md), [mates.md](mates.md), [interference.md](interference.md) |
| STL export | [stl-export.md](stl-export.md) |

### Not yet designed

Options of the earlier application without a counterpart and without a document yet: the vertex chamfer, Extrude from a face, sweep guides (modes scale, stretch, turn), loft start and end conditions, tangency per guide and centre line, the fairings of the old fill (thin plate, minimum variation, minimum curvature, tension), Extend Surface with the shapes linear, soft and reflective and up to a surface, the mutual trim, a knit with its own tolerance, a cutting thicken, Cut With Surface, the plane tangent to a surface, the axis feature, the curve, fill and sketch-driven patterns, Delete Body keeping the bodies named, a mirror of a sheet onto its own image, drawings, and the materials `pom` and `nylon`. Features this kernel has and the translator does not map yet: Helix, Hole, rotating Transform, Scale, mirror of bodies, the second direction and skipped instances of a Linear Pattern, the remaining plane modes, appearance and material, names and visibility.

### Links

Each feature document ends with the links that existing documents and `README.md` get when it is signed off and built; they are added then, since before that the existing documents describe what is built.
