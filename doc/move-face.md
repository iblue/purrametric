# Move Face

Status: signed off, built. Rounds and chamfers beside a moved Face follow it by the rule of [local-face-operations.md](local-face-operations.md#rounds-and-chamfers), built with all four of its stages: rounds of a constant circle or conic and chamfers, also rings around a closed Edge, rounds with a course along an open run or around a closed one, and the corner Faces and end Faces they make are taken out and built again, a round that stands on another round taken out before it and built again after it (Layers, not yet signed off), a round over several pairs of supports taken out and built again as one chain (Chains, not yet signed off); what stays in the way is refused (`Operation.Offset.BlendInTheWay`), as the table of the rule lists. The drag handle of the distance is built.

This document specifies the feature Move Face (in German "Fläche verschieben", in the earlier application `moveFace`): Faces of a solid moved along their normals by a distance, the Faces around them following. It is a local face operation; the rule, the decision of Edges and Vertices and the regularization are in [local-face-operations.md](local-face-operations.md).

## Goal

The Faces chosen move by a distance out of the material (the solid grows) or into it (it shrinks), every Face around them grows or is cut back to meet them, and nothing else changes. Every part of the earlier application with a `moveFace` opens with the shape it had there.

## Principle

**Rule: every chosen Face is replaced by its offset by the distance d along its normal, out of the material, or into it with `flip`; every other Face keeps its Surface. The result is the local operation with these images: the offset of the solid with the distance d on the chosen Faces and 0 on all others, with the rule of rounds and chamfers of the local operations: a blend beside what changes is taken out and built again on the result with its cross section, and a chosen blend gets no offset of its own.**

Without its blends this is the offset O of Hollow with other distances ([hollow.md](hollow.md), Principle), the solid read as what it is made of ([local-face-operations.md](local-face-operations.md), "What the solid hides stays hidden"): Hollow keeps the difference of the solid and O, Move Face keeps O. So the operation exists (`OperationsWorld::local_operation`, which takes the blends out, takes the image of the solid and builds them again), and every case follows from its tables, without a rule of Move Face.

### Cases

| Situation | Result | From |
|---|---|---|
| a Face moved, its neighbours at an angle to it | the neighbours grow (moved out of the material at a convex Edge) or are cut back to the new Edge | sharp Edges |
| a Face and the Faces tangent to it all chosen | they move together, the smooth Edges between them are images | images agree |
| a Face moved, a tangent neighbour not chosen that is no blend (the Cylinder of an arc of the profile) | a step Face `Side(Edge)` between the old Edge and its image, on the ruled Surface between the two | step |
| a Face moved beside a round a Fillet made (on an Edge of the Face, or capping it) | the round is taken out, the Face moves on the sharp solid, and the round is built again on the Edge between its supports, with its radius and its name: it follows the Face, no step | [local-face-operations.md](local-face-operations.md#rounds-and-chamfers), rule 1 |
| a round chosen with its supports | the supports move, the round is built again with its radius: its own offset is not applied | rule 2 |
| only rounds or chamfers chosen (on a solid) | `Parameter.OnlyBlends` with the Faces: their size is changed in their feature | rule 2 |
| rounds that meet a round taken out in a mitre | taken out and built again with it | rule 3 |
| a chamfer beside a moved Face | the same as a round: taken out and built again on the Edge between its supports, each offset or length at the support it was at; a Face that only caps it is no support, and the chamfer stays and grows up to it | rule 1, what the Body records |
| a ring round (around the rim or the foot of a boss) beside a moved Face | taken out as a closed sharp Edge and built again around the new one | rule 1 |
| rounds that meet in a corner Face (a corner of a part rounded all around), or a round that ends in an end Face | taken out with the corner or end Face and built again: the corner and the end Face keep their names | rule 3, step 4 |
| a round with a course around a closed run (the rim of a boss) beside a moved Face | taken out as a ring with a Vertex on its sharp Edge where the run closes, and built again from the image of that Vertex by its control places at the same shares; each Face keeps its name | A course on a closed run ([local-face-operations.md](local-face-operations.md#rounds-and-chamfers)) |
| a round that stands on another round beside a moved Face (a round on the Edge where a round meets the top, on along the top Edges beside it) | the upper round is taken out first, then the lower; the Face moves on the sharp solid, and the lower round is built again first, then the upper, each under its name | Layers ([local-face-operations.md](local-face-operations.md#rounds-and-chamfers)) |
| rounds that stand on each other in a ring | `Operation.Offset.BlendInTheWay` with a round of the ring | Layers |
| a round that runs over several pairs of supports, also with several Faces on one pair or over two Edges between the same pair (the round of 10 over the mitres of the rounds of 6 at the foot of a column and the rim between them, report 2026-12-10-180655) | taken out as one chain of bands read in one direction, the Faces on one pair one band; built again on the one path of its Edges in the result, every Face under its name | Chains ([local-face-operations.md](local-face-operations.md#rounds-and-chamfers), stage 6, not yet signed off) |
| a round whose supports share another Edge that the path of its chain does not tell apart, or an end of rounds with fewer than three supports and no Edge that arrives | `Operation.Offset.BlendInTheWay` with the blend | the table of the rule |
| the supports of a round no longer meet once moved (the Edge it rounded is gone) | the round is gone with its Edge | The Edge of a blend in the result |
| the Edge a round stood on opens, closes, splits or comes to lie in two solids | the round is built on every Edge between its supports | The Edge of a blend in the result |
| a round no support of which moves (it only ends at a moved Face, or lies away from it) | it stays a Face, and one that ends at the moved Face grows or is cut with it; where the solid with it has no image, such rounds are taken out and built again like a round on a moved Face, first those at the moved Faces, then all | The blends left in the solid |
| the round does not fit its new Edge | `Operation.Offset.Blend` with the round | |
| a hole wall moved out of the material by less than its radius | the hole narrows (the material lies outside the Cylinder); the floor of a blind hole is cut back to the new wall | the offset of the Cylinder, sharp Edges |
| a moved Face runs into a boss or a hole beside it | the regularization: decomposition, then the Boolean | [local-face-operations.md](local-face-operations.md#regularization) |
| a Face of a feature that stands on a Face reaching beyond its Loops, or that Face, moved so that where the feature meets the rest changes (a column standing in a ball: its end moved past where it enters the ball, its start or side moved over the ball or off it, the ball moved over the start or off the column: reports 2026-12-10-180316 to -180511) | the solid without the feature and the feature, closed by its own Faces, each with its Face moved, united: the Boolean finds every Edge between them anew; where they part, two solids | [local-face-operations.md](local-face-operations.md#the-solid-taken-by-its-features) |
| a narrow neighbour with one Loop of three to five Edges that is no blend runs out entirely (a narrow Face of the profile whose two long Edges meet) | it vanishes, and the Faces around close over it | Faces that vanish ([hollow.md](hollow.md#faces-that-vanish)) |
| a band between two rings that is no blend keeps no region once moved or beside a moved Face (the chamfer of a bore in the profile of a sleeve, its top raised past it: report 2026-12-09-184437) | it vanishes, and the Faces across its two rings meet in one ring Edge (the raised top and the bore) | Faces that vanish ([local-face-operations.md](local-face-operations.md#faces-that-vanish)) |
| the Boolean of decomposed pieces leaves nothing | `Parameter.NothingLeft` | an empty list from `offset_solid` |
| the offset falls into several solids (by the Boolean of decomposed pieces) | several Bodies, all with the name of the solid, which the namer distinguishes as pieces | the namer of `pm-features` |
| a Surface with no offset at d over the Face (a Cone beyond its apex, a Torus beyond its tube) and no Faces around that close over it | `Operation.Offset.SurfaceEnds` | the skin |

**What the rule gives and this stage does not build.** The rule (w ≥ 1) defines these results; the skin fails with the object that shows it, for every operation on it ([local-face-operations.md](local-face-operations.md#what-the-rule-gives-and-the-skin-does-not-build)):

| Situation | By the rule | Today |
|---|---|---|
| a hole wall moved out of the material by its radius or more | the hole closes | `Operation.Offset.SurfaceEnds` with the wall: the top and the bottom across its rings do not meet, and that each covers its own ring is not built ([local-face-operations.md](local-face-operations.md#faces-that-vanish)) |
| a Face moved into the material beyond the opposite Face (a plate thinner than d) | nothing is left | `Operation.Offset.Collapses` with an Edge of a side |
| a Face moved past a boss standing on it or past the floor of a pocket in it | the boss or the pocket drops out | `Operation.Offset.LoopsPass` with a Face of the boss or the pocket |
| a neighbour runs out partly | two Faces exchange their neighbours | `Operation.Offset.Collapses` with the Edge |

**Distance and side.** The distance is positive; `flip` moves into the material. The earlier application took a signed distance and a flip; the translation folds both into the side (section "Translation of old files").

## The motion: Edit Face

Status: drafted and signed off on 2026-12-11 by delegation of the user (the request: Move Face extended to an Edit Face command with the manipulator of the SubD mode, to translate, rotate and scale a Face, where some directions do nothing). The command shows as Edit Face ("Fläche bearbeiten"); the feature keeps its kind `moveFace`, its token and its module, so that every file and every name stays valid.

**Rule: every chosen Face is replaced by the image of its Surface under one similarity A, taken as a set, and that image offset by the distance d along its normal; every other Face keeps its Surface. A Face moves by what A does to its Surface as a set: the part of A that slides the Surface along itself moves nothing.** With A the identity this is the rule above. The result is again the local operation with these images, so every case of the table above holds for a moved Face as for an offset one.

**The motion** A is given as the manipulator gives it, in a frame F at a pivot c: a turn by the angle θ about one axis of F through c, a scaling by the factor k about c, and a shift t along the axes of F: A(p) = c + k · R(p − c) + t. The three commute as far as the handles go: the turn and the scaling keep c, so the manipulator stands at c + t, and a drag of an arrow, of an arc about the axis of the turn or of the centre box changes exactly its own number. It is a similarity because under a similarity every Surface keeps its kind (`SurfaceEval::similar`); a scaling along one axis makes Surfaces the kernel does not represent of all but Planes and is no part of it.

- **The pivot** c is the centroid of the area of the chosen Faces, in the state before the feature (`AnalysisFaceRef::area_centroid`, weighted by the areas): the middle of what is chosen, as the manipulator of the SubD mode stands at the middle of the selection. For one Plane Face it lies in the Plane, so a scaling does nothing to it; for a whole Cylinder or Sphere it lies on the axis or at the centre, so a scaling changes the radius; for several Faces (the four sides of a block) a scaling moves them apart about their common middle.
- **The frame** F is that of the world (`World`), or that of the first chosen Face (`Face`: z the normal of the Face out of the material at its inner point, x the direction of u of its Surface there, y = z × x), so that the blue arrow moves the Face along its normal.
- **One turn.** The feature holds one axis and one angle. A turn about a second axis is a second feature: two turns compose to a turn about an axis that is none of the frame, which no handle of the manipulator stands for.

**The image of a Surface as a set.** Each kind is defined by a few elements (a point and a normal; an axis and a radius), and its image is the kind built from the images of those elements, with the parameters of the Face (μ is the identity: a place (u, v) of the Face goes to the place (u, v) of the image). What A does beyond that slides the Surface along itself and is left out. The frame of the image is the frame of the Surface carried by the rigid motion G: the smallest turn Q that takes the direction of the Surface to its image, about the place p₀ of the Face (its inner point), and the shift that takes the elements onto their images, less its part along the directions in which the image slides.

| Surface | Its elements and their images | Slides along itself (left out) | The image |
|---|---|---|---|
| Plane | a point o ↦ A(o), the normal n ↦ R n | every shift in it, the turn about its normal, every scaling about a point of it | the Plane turned by Q about p₀ and shifted along R n onto A(o) |
| Cylinder | the axis ℓ ↦ A(ℓ), the radius r ↦ k r | the shift along the axis, the turn about it, the scaling along it | the Cylinder of radius k r whose frame is turned by Q about p₀ and shifted across R a onto A(ℓ) |
| Cone | the apex ↦ its image, the axis direction a ↦ R a; the half angle stays | the turn about the axis, the scaling about the apex | the Cone turned by Q and shifted so that its apex lies at the image of the apex |
| Sphere | the centre m ↦ A(m), the radius r ↦ k r | every turn about the centre | the Sphere of radius k r shifted to A(m), its frame not turned |
| Torus | the centre m ↦ A(m), the axis direction a ↦ R a, both radii times k | the turn about the axis | the Torus of the radii k R and k r, turned by Q and shifted to A(m) |
| Extrusion | the section curve c ↦ A(c), the direction a ↦ R a | the shift along the direction, the scaling along it | the extrusion of A(c) along R a, shifted back along R a by as much as A moves p₀ along it; the length along the direction stays a parameter, so under a scaling a place (u, v) slides along R a. None under a scaling where the parameter of the section is a length |
| every other kind (NURBS, sweep, loft, offset) | – | nothing known | `similar(A)` where it keeps the parameters (a rigid motion, or a scaling of a Surface no parameter of which is a length); otherwise none |
| a blend (a round, a chamfer, a corner of blends) | – | – | none of its own: taken out and built again (rule 2 of the rounds) |

**What a Face does under the image.**

| Situation | Result |
|---|---|
| the image is the Surface itself and d = 0: G moves no point of the box of the Face by more than the linear resolution, and no radius changes by more (a shift in a Plane or along a Cylinder or the direction of an extrusion, a turn about the normal of a Plane, about the axis of a Cylinder, a Cone or a Torus, about the centre of a Sphere, a scaling about a point of a Plane) | the Face does not move: `FaceImage::identity()` |
| every chosen Face of a solid so | the solid stays as it is; no failure, and no solid is replaced |
| the image is another Surface, or d > 0 | the Face on the image at the distance d: `FaceImage::onto(image, identity)` at d along the normal of the image, out of the material, into it with `flip` |
| the Surface has no image (the last row but one of the table above) | `Operation.Image.Surface` with the Face, as a Transform of a body fails for it |
| the image runs through the solid so that the Faces around no longer close it (a Face turned by a right angle) | the failure of the local operation, as for an offset too far |

**Parameters** (beside those below; `distance` may now be 0):

| Parameter | Type | Meaning | Valid |
|---|---|---|---|
| `motion.space` | `World` or `Face` | the frame F | – |
| `motion.shift` | three lengths, mm | t in the axes of F | finite (`Parameter.MotionUndetermined`) |
| `motion.axis` | `X`, `Y` or `Z` | the axis of F the turn is about | – |
| `motion.angle` | rad | θ, right-handed about the axis | finite (`Parameter.MotionUndetermined`) |
| `motion.factor` | a number | k | finite, above 0 (`Parameter.ScaleNotPositive`) |

The numbers are those a Transform has (`FeatureParameter::Vector`, `Angle`, `Factor`) beside `Distance`, so each takes an expression of variables. A new feature moves nothing: `distance` 0, the neutral motion in the frame `Face`.

**The manipulator.** With the preview the kernel tells where the manipulator stands (`MoveFaceFeature::manipulator`: the frame F at c + t, in the state before the feature; with the reply as `manipulator`), as it tells where a number lies. The 3D view draws the handles of a similarity there (the arrows, the squares, the arcs and the centre box of the manipulator of the SubD mode; the boxes that scale along one axis are left out) and turns a drag into its amount on the screen, as in the SubD mode; the module turns the amount into the parameters:

| Handle | Amount | Parameters |
|---|---|---|
| an arrow, a square | a shift in the axes of F | `shift` at the start of the drag plus the shift |
| an arc, while the angle is 0 | an angle | `axis` that of the arc, `angle` the angle |
| the arc about the axis of the turn, while the angle is not 0 | an angle | `angle` at the start plus the angle |
| the centre box | a factor | `factor` at the start times the factor |

While the motion turns, the arcs about the two other axes are not shown: the feature has one turn, and a drag of another arc would have to drop it; the axis of a turn is changed in the page. A number a drag changes goes to the nearest step (1 mm, 1°, a tenth of the factor), the others stay as typed. A handle that would change a number that follows an expression is not shown. The mark of the distance stays, on the normal of the image of the first chosen Face.

**Contracts** (beside those below): `Parameter.DistanceNegative` for a distance below 0 or not finite (it replaces `Parameter.LengthNotPositive`: 0 is valid now); `Parameter.MotionUndetermined`; `Parameter.ScaleNotPositive`; `Operation.Image.Surface` with the Face.

**Costs.** Per chosen Face the quadrature of its area for the pivot (as `AnalysisFaceRef::area`, once per regeneration and once per preview for the manipulator) and O(1) for its image; then the local operation.

**Tests.** The image of each kind against the motion applied to points of the Surface (every point of the image of the set lies on the image; a slide gives the Surface itself); operation tests against solids built directly: the top of a block shifted along z (the offset), shifted in its plane (unchanged), turned about an axis in it (the wedge, volume by hand), turned about its normal (unchanged); a hole wall scaled (the radius) and shifted across (the hole moved); a ball scaled and shifted; the four sides of a block scaled about their middle; a turned side beside a round (the round built again); feature tests of the pivot, the frame, the numbers and the manipulator; UI tests of the amounts.

**Not built.** A scaling along one axis (the boxes of the manipulator on the axes); a pivot or an axis picked by the user (a Face turned about one of its Edges); several turns in one feature; the slide of an extrusion Surface (above).

## Feature definition

**Parameters.**

| Parameter | Type | Meaning | Valid |
|---|---|---|---|
| `faces` | `Vec<Reference>` | the Faces to move | at least one (precondition of the constructor); each resolves (`Need::Many`) to Faces of solids |
| `distance` | `f64`, mm | how far along the normals, after the motion | finite, at least 0 |
| `flip` | `bool` | into the material instead of out of it | – |
| `motion` | `FaceMotion` | the similarity before the offset (section "The motion: Edit Face") | there |

A new feature on the page: the Faces of solids in the selection, `distance` = `DEFAULT_MOVE_DISTANCE` (0), `flip` off, the motion that moves nothing (`NEUTRAL_MOTION`): it changes nothing until a handle is dragged or a number typed.

**Header and token.** `MoveFaceFeature` in `pm-features`, module `move_face`, with a `FeatureHeader` (name `MoveFace n` from `Part::new_feature_name(Token::MoveFace)`; the token exists, value 19, unused so far) and `Feature::MoveFace`. The token `OffsetFace` (18), which also exists unused, stays unused: Offset is a type of Move Face, and the types Translate and Rotate join it under the one feature (open point 3).

**Regeneration.** Check the numbers; resolve the Faces; the frame F at the pivot (`MoveFaceFeature::frame`) and from it the similarity A; group the Faces by Body; per Body `OperationsWorld::move_faces(body, faces, A, ±distance, name)`, where the sign is that of the side; plan all Bodies, then each result replaces its Body under its name. A Body none of whose chosen Faces moves (`None`) stays as it is; an empty result fails with `NothingLeft`.

**Names.** Every Face keeps its name (`SkinCell::Face(source)` gives `source`), a step Face is `Side(Edge)` (`SkinCell::Step`), the result carries the name of the Body (`SkinCell::Body`); new Edges and Vertices get their names from the namer.

**Suppression and rollback.** Suppressed or rolled back, the feature does nothing; the moved Faces keep their names, so the references of later features resolve with and without it.

**As a seed of a pattern or a mirror** ([pattern.md](pattern.md), sections 8 and 17): its Faces follow rules 2 and 3 there, a reflection reverses nothing (the distance is a magnitude along the normal of a Face), and like a Fillet it is patterned only together with the feature that makes its Faces.

**Protocol and file.** `FeatureSpec::MoveFace { faces, distance, flip, motion }` in `pm-protocol`, with `FaceMotion { space, shift, axis, angle, factor }`; the reply to a preview carries `manipulator`, the frame of the manipulator, for a feature that has one (`Feature::manipulator`), none for every other kind and where the frame is not found. The part file stores the same `FeatureSpec::MoveFace` with the references of the file; files of version 1 left out a `flip` that is false and the neutral `motion`.

## Algorithm

1. Resolve the Faces; a Face of a sheet fails with `NotSolid`.
2. The pivot c, the area centroid of the chosen Faces (`Parameter.NoPivot` where they have no area to weigh), the frame F and the similarity A.
3. Per Body the images (`move_faces`): on a chosen Face the image of its Surface under A as a set (`Surface::set_image`), at the distance s · distance with s = +1 out of the material and −1 with `flip`, measured along the normal the Face faces; `FaceImage::identity()` where the image is the Surface itself and the distance 0, and on every other Face. With A the identity this is `FaceImage::offset(s · distance)`.
4. Per Body `local_operation` with the chosen Faces of the Body that move ([local-face-operations.md](local-face-operations.md#new-or-changed), change 9); none moves: the Body stays; an empty list of solids is `NothingLeft`.
5. Every result replaces its Body under its name, after all Bodies are planned.

**New functions.** In the operations `OperationsWorld::move_faces`, which forms the images and calls `local_operation`, as Draft forms its own; in the geometry `Surface::set_image`; in the analysis `AnalysisFaceRef::area_centroid`. In `pm-features`: `MoveFaceFeature`, its failures through the mapping it shares with Draft and Hollow (`local_face`), `ParameterError::NothingLeft { body }` and `ParameterError::OnlyBlends { faces }`, and `MoveFaceFeature::parameter_locations` for the drag handle.

**Tolerances.** The distance is a parameter as given: finite and at least 0 (`DistanceNegative`, as the distance of a Transform along a direction); exactly 0 offsets nothing. Whether the image of a Surface is the Surface itself is measured against the linear resolution over the box of the Face (`Surface::set_image`). Everything else is the shared rule ([local-face-operations.md](local-face-operations.md#tolerances)) and the skin.

### A shared smooth Edge under a rigid motion

Taking the image of a Surface as a set removes motion along that Surface. For example, a translation of a conical corner along its axis carries the corner by the full translation, while an adjoining plane needs only its component normal to the plane. The two sets still touch. Applying these different maps to the shared Edge would place its two images at different Points.

| Condition | Image used for the Face |
|---|---|
| The Surface stays in place as a set | Keep the original parameters and apply only the requested normal offset. |
| A rigid motion changes both this Surface and a selected neighbour across a smooth Edge | Carry the parameters of both Faces by the common rigid motion before offsetting. Equal displacements at the join and equal normals keep the images together. |
| Other selection, joint or similarity | Use the individual set image and the usual local operation. |

The choice depends on which Surfaces move, independent of the order of selection. The extra pass visits at most the Lanes of the selected Faces and looks up each neighbour in the existing ordered map. For *n* selected Faces and *l* Lanes this costs O((*n* + *l*) log *n*) time and constant extra storage besides the carried Surface.

### Advancing a planar end into another wall

When moving a single planar Face makes its boundary pass through a wall, the original Loops may no longer bound the exposed end. The [end construction](../kernel/crates/operations/src/sides.rs) measures the advance from an interior point of the Face to the target plane along the common direction of its walls. The plane must keep its orientation. Each neighboring Face must carry straight generators along the advance, either a plane parallel to the motion or a cylinder with a parallel axis.

| Condition | Result |
| --- | --- |
| The local edit already builds | Keep its result. |
| A cylinder borders the end | Use the axis of the cylinder with the least Face ID and choose the outward direction. |
| All bordering Faces are planar | Take the wall of least Face ID and the wall most transverse to it, breaking ties by least Face ID. Take the intersection direction pointing out of the solid. Reject parallel walls or a direction tangent to the end. |
| A simple planar end advances outwards along straight walls | Extrude the Face over the advance, unite the prism with the solid and merge the continued walls along affected Edges. |
| The end retreats, tilts or has a different support, or the union cannot give one solid without crossing Faces | Keep the local failure. |

Check every wall over the full length of the advance and the span of the end. A plane must be parallel to the proposed direction and a cylinder must have a parallel axis. The choice and verification each take linear time in the number of Lanes. Try the ordinary edit with all applicable reaches and readings of imported blends first. The prism continues only the exposed boundary, which may omit part of a component hidden by another. Only if the ordinary edit fails, remove the rounds standing on the moving Face and try the prism on the resulting solid. If it succeeds the operation must still rebuild them and check the rounds left in place.

On the [diagonal partition](../kernel/parts/bugs/translate-a-face-of-a-knitted-bin.test.toml) a 6 mm normal advance moves the wall intersections by 6√2 mm. The new partition reaches a round in the imported compartment and keeps the modeled round along the top.

The cap keeps the name of the end. Each strip takes the name of its neighbor, even when the end disappears inside a wall. The [partition across a stepped compartment](../kernel/parts/bugs/grow-a-partition-into-the-opposite-wall.test.toml) reaches the far wall at three different depths along its height.

### Turning a partition in its compartment

A partition can lose both of its original end walls when it turns. When continuing the old neighbors fails, use the same [partition recognition and closure](delete-and-patch.md#continuing-the-walls-across-a-partition) as Delete Face. Keep the exposed end in the selection even when its motion lies in its own plane.

| Condition | Result |
|---|---|
| A rigid motion of the two sides and exposed end keeps the end in its own plane and the partition has one parallel floor | Close the original gap in a scratch World. Intersect the inward sides of the two moved planes and the exposed end with the space above the floor. |
| Subtracting the closed solid from this slab leaves a unique bounded component containing the moved middle of the partition | Unite that component with the solid and merge only along affected Edges. |
| The middle lies on a boundary, the space runs out through the enclosing cube, or the result is disconnected or crosses itself | Retain the original failure. |

The middle is halfway across the exposed rectangle and halfway down to the floor. Testing that Point chooses the compartment independently of the order of connected components. Another cavity on the same line stays empty. This costs a copy of the solid with the names of its image, a patch, four plane intersections, a subtraction, a classification per component, a union and the Face checks. Temporary storage for the copies and the Boolean pieces is released with the scratch World.

## Contracts

| Error | Data | When |
|---|---|---|
| `Reference` | the index | a Face does not resolve |
| `Parameter.DistanceNegative` | the distance | below 0 or not finite |
| `Parameter.MotionUndetermined` | – | a component of the shift or the angle is not finite |
| `Parameter.ScaleNotPositive` | the factor | not above 0 or not finite |
| `Parameter.NoPivot` (new) | the first chosen Face | the chosen Faces have no area to weigh their middle by |
| `Operation.Image.Surface` | the Face | the Surface of a chosen Face has no image under the motion |
| `Parameter.NotSolid` | the Body | a Face of a sheet |
| `Parameter.NothingLeft` (new) | the Body | the operation returns no solid |
| `Parameter.OnlyBlends` (new) | the chosen Faces of the Body | every chosen Face of a Body is a blend |
| `Operation.Offset.*` | the objects of the skin | the local operation fails ([local-face-operations.md](local-face-operations.md#contracts)) |
| `Operation.Offset.BlendInTheWay`, `Blend` (new) | the blend | a blend is not taken out, or it does not fit its new Edge |
| `Operation.Boolean.*` | – | the Boolean of a decomposition fails |

## Costs

The [local operation](local-face-operations.md#costs) handles the ordinary edit. The two partition constructions work on a copy of the solid. Advancing an end adds a prism, a union, a merge and a crossing check. Turning a partition also requires closing the original gap and cutting the slab to the compartment.

## UI

- **Module** `app/packages/ui/src/features/move-face-feature.tsx`, `MOVE_FACE_FEATURE`, registered in `features/registry.ts`; group `modify`, on the features tab.
- **Command** Edit Face (`token.MoveFace`, "Fläche bearbeiten"), id `moveFace`.
- **Page**, three sections. `moveFace.section`: the Faces to edit (`SelectionBox`, kind `face`, only Faces of solids, hint `moveFace.facesHint`). `moveFace.motionSection`: the frame (`ChoiceField`, `moveFace.space`: of the first Face or of the world), the three components of the shift (`MeasureField`, lengths of any sign, `moveFace.dx`, `.dy`, `.dz`), the axis of the turn (`ChoiceField`, `moveFace.axis`) and its angle (`moveFace.angle`, of any sign), the factor (`moveFace.factor`, above 0). `moveFace.offsetSection`: the distance (`MeasureField`, a length that is not negative, `moveFace.distance`) with the reversal in front of it (`DirectionToggle`, `moveFace.reverse`, hint `moveFace.reverseHint`). The numbers are marked invalid on `Parameter.DistanceNegative`, `Parameter.MotionUndetermined` and `Parameter.ScaleNotPositive`.
- **Preview:** the ghost preview with its modes (`ghostPreview`), as Hollow.
- **Manipulator** (`FeatureModule.manipulator`, `MOVE_FACE_MANIPULATOR`; the controller `modes/page-manipulator.ts`, one of the handles of a feature's page beside the marks and the markers): the handles of the shared manipulator (`modes/manipulator.ts`, which the SubD mode and the assembly use) at the frame the preview reports. The controller reads a drag on the screen (`shiftOf`, `turnAbout`, `scaleAbout`), in the frame the drag began at, and asks the module for the parameters after it, from those the drag began with; it sends a step only when the parameters change, and tells the store that a drag lasts, which previews coarse meanwhile. The frame knows no feature: any module can have a manipulator.
- **Drag handle** of the distance, as Extrude has for its length: the kernel places it (`MoveFaceFeature::parameter_locations`), the module reads and writes the number (`MOVE_FACE_MEASURES`, a length that is not negative). **Rule:** one handle, on the line from the inner point of the first chosen Face (the first hit of the first reference, the Face the user picked first) along its normal out of the material, against it with `flip`. The value 0 lies on the Face, and the knob at the distance is where that point of the Face moves to, so the knob rides on the moved Face. Only the first Face carries it: the feature has one distance, which every chosen Face moves by.
- **Complete** when at least one Face is chosen.

**i18n keys** (the English texts; the German dictionary gets its entries when the feature is built):

| Key | Text |
|---|---|
| `tip.moveFace` | Edit faces of a solid: shift, turn or scale them with the handles, or move them along their normals by a distance; the faces around them follow. |
| `token.MoveFace` | Edit face |
| `moveFace.section` | Edit face |
| `moveFace.faces` | Faces to edit |
| `moveFace.facesHint` | Pick faces of solids. |
| `moveFace.motionSection` | Motion |
| `moveFace.space`, `.space.face`, `.space.world` | Axes; Of the first face; Of the world |
| `moveFace.dx`, `.dy`, `.dz` | ΔX, ΔY, ΔZ |
| `moveFace.axis` | Turn about |
| `moveFace.angle` | Angle |
| `moveFace.factor` | Factor |
| `moveFace.offsetSection` | Along the normals |
| `moveFace.distance` | Distance |
| `moveFace.reverse` | Into the material |
| `moveFace.reverseHint` | Off: the faces move outward and add material. On: they move inward and remove it. |
| `error.Parameter.NothingLeft` | Nothing of {o0} is left. |
| `error.Parameter.NoPivot` | The middle of the chosen faces cannot be found ({o0}). Choose other faces. |
| `error.Parameter.OnlyBlends` (shared with Draft) | {objects} are rounds or chamfers, which follow the faces they stand on and are not moved or drafted themselves. Choose the faces beside them, or change the size in the fillet or chamfer. |
| `error.Operation.Offset.BlendInTheWay` (shared) | {o0} cannot yet be taken out and built again on the changed faces, so they are not changed. |
| `error.Operation.Offset.Blend` (shared) | {objects} cannot be built again on the changed faces: they no longer fit there. |

The German dictionary has every key.

## Translation of old files

The translator of old part files (`pm-fwpart`) gets `"moveFace" => self.move_face(f)`. Every field:

| Old field | In the earlier application | Translated |
|---|---|---|
| `id`, `name`, `num`, `suppressed`, the document's `rollback` | key, display name, number, suppression, rollback | as for every feature |
| `faces` | names of Faces | `Builder::faces` per name, by the points of the block `located` |
| `distance` | mm, signed, default 0; positive adds material | `distance` = \|distance\|; an expression is refused, as the translator refuses every expression until [variables.md](variables.md) is built (the sign of an expression is then that of its value at translation) |
| `flip` | negates the distance | `flip` = old `flip` XOR (old distance below 0) |

An old distance of 0 failed there (`InvalidValue`); the translator writes the feature with the distance 0, which moves nothing here. An old feature has no motion.

**Old errors.** A feature the old regeneration failed is suppressed by the translator when features follow it. For comparison:

| Old code | New |
|---|---|
| `NoFaces` | precondition of the constructor; no feature written |
| `MissingReference` | `Reference` |
| `InvalidValue` | `Parameter.DistanceNegative` for a distance that is not finite; a distance of 0 moves nothing |
| `OffsetUnsupported` | `Operation.Offset.SurfaceEnds`, or built (the skin offsets every Surface kind with an offset) |
| `MoveFaceFailed` (among others a tangent neighbour not chosen) | built by the rule (a step Face), or `Operation.Offset.*` |

## Tests

**Operation tests** (`pm-operations`, through `image_of_solid`) and **feature tests** (`pm-features`), volumes by hand:

| Case | Expected |
|---|---|
| block 20 × 10 × 10, its top moved 5 | 20 × 10 × 15, volume 3000; the four sides grew, their names kept |
| the same with `flip` | volume 1000 |
| a side of the block moved 2 | 22 × 10 × 10, volume 2200 |
| block 40 × 40 × 20 with a through hole Ø10, the hole wall moved 1 out of the material | hole Ø8, volume 32000 − 320π = 30994.690 |
| the same moved 5 and 6 | `Operation.Offset.SurfaceEnds` with the wall (by the rule the hole closes; the test fixes the clean failure until the skin builds it) |
| block 40 × 40 × 20 with a blind hole Ø10 of depth 10, the hole wall moved 1 out of the material | hole Ø8 with its floor cut back, volume 32000 − 160π = 31497.345 |
| cube of 10 with the three Edges at a corner rounded by 2, the top moved 3 out of the material | the rounds and the corner Face built again under their names: 1300 − 27(4 − π) − 8(1 − π/6) = 1273.012 |
| plate 110 × 210 × 10 rounded by 2 on every Edge, the top moved 3 out of the material | the plate of 13 rounded on every Edge, every corner Face under its name: 299167.315 |
| block 40 × 40 × 20 with a through hole Ø10 whose rim is chamfered 1 × 1, the top and the chamfer moved d | by 2 the chamfer narrows to the width 3 − 2√2; by 3, and by 1 + √2, where its rings fall together, it drops out and the raised top meets the bore in a sharp ring: (1600 − 25π)(20 + d), one Face fewer |
| block 40 × 40 × 20 with one vertical Edge rounded R5, the side next to the round moved 1 | the round follows: 40 × 41 × 20 less the round R5, volume 32800 − 107.301 = 32692.699, seven Faces, the round under its name; the same as the sharp block moved, then rounded |
| the same with the round and the other side chosen too | no step; the round keeps R5 on the Edge at (41, 41): 33620 − 107.301 = 33512.699 |
| the round alone | `Parameter.OnlyBlends` with the round |
| block 20 × 10 × 5 with a slot profile (two half circles joined by lines), the side y = 0 moved 1 | the half Cylinders are no blends: two step Faces `Side(Edge)`; 5 · (200 + 25π) + 100 |
| block 40 × 40 × 20 with its vertical Edge at (40, 40) rounded R5 and the Edge of that round on the top rounded R2, on along the top Edges beside it; the side x = 40 moved 1 | both rounds built again under their names, the round of 5 first: the same as the block 41 × 40 × 20 rounded so (`pm-operations`) |
| a ball of radius 30 and a column of radius 18 standing in it, the Edges where its side and its start enter the ball rounded R6, a mitre of those rounds rounded R10 on over the rim to the other mitre; the start moved 4 | the rounds built again, the R10 as one chain of five bands, every Face under its name: the same as the longer column rounded so (`pm-operations`) |
| block 40 × 40 × 20 with a chamfer 1 × 1 on a top Edge, its top moved 2 with `flip` | the chamfer is built again on the new Edge, 40 × 40 × 18 less the chamfer, 28780 |
| the drag handle of the top of a block moved 2 | one location of the distance on the line from a point inside the top along +z (−z with `flip`), the point at the distance 2 above it |
| plate 40 × 40 × 2, its top moved 3 with `flip` | `Operation.Offset.Collapses` (by the rule nothing is left) |
| block 40 × 40 × 20 with a hole Ø10 whose axis lies 7 from a side, that side moved 3 with `flip` | the wall runs into the hole: decomposed, the hole subtracted from the moved block; volume by hand |
| two Faces of one Body, one of another Body | both Bodies changed, each replaced under its name |
| the ball of radius 30 about (−30, 0, 0) united with the column of radius 18 about the axis through (3, 0, 0) along −y, 60 long (`blend_tests::ball_and_column`): the end moved by 42 into the material, the start by 10 out of it, the ball by 23 out and by 19 into it, the side by 46 out and by 17 into it | each the same as the ball and the column built apart, the Face moved on its own primitive and the two united (faces, edges, vertices and volume): 4, 6, 4; 4, 4, 2; 3, 2, 0; two solids, the ball of radius 11 (1, 0, 0) and the column (3, 2, 0); 4, 4, 2 with π · 64² · 60 + half the ball; two solids, the column of radius 1 (3, 2, 0) and the ball (`local_face_tests`) |
| two balls united, the smaller moved into the material off the other | two balls, each a feature of the other, one decomposition |
| a Face of a sheet | `NotSolid` |

**Part tests of the reports** (`kernel/parts/bugs/report-1803…`, `-1804…`, `-1805…`): the six reports of 2026-12-10 of a column standing in a ball, each against the general case of the plan of the Move Face reports.

**Part tests** (`kernel/parts/move-face`): the cases above as parts, and the translated fixtures of the earlier application (`earlier-<fixture>`), each with the earlier volume in its description: `pipe-moved-end` (75653.288), `pipe-filleted-end` (75402.271), `pipe-tee` (81971.854), `move-face-of-a-sphere-wedge-off-its-poles-105105` (53466.36), `fillet-boss-round-end-and-side-185122` (179261.232), `fillet-boss-side-past-round-end-185345` (178130.832), `fillet-concave-taller-than-its-boss-122333` (180359.665), `fillet-corner-rounds-down-into-a-big-round-190639` (146522.451), `fillet-large-round-through-boss-185536` (147123.99), `fillet-mitre-at-a-sharp-third-edge-011322` (59856.01), `hole-and-cut-through-a-blend-beside-its-torus-piece-011322` (54986.448), and the tutorial part `tut-moveHole`. The cases are built; the translated fixtures are not, because the files of the corpus carry no block `located` yet, without which the translator finds no Face.

**Comparison checks** (for the user to run; none run here):

| # | Part and feature | Measure | Decides |
|---|---|---|---|
| M1 | block 40 × 40 × 20 with one vertical Edge rounded R5; Move Face, Offset 1 outward, of the side next to the round only | the round follows (volume 32692.699, the rule of rounds), builds with a step Face (32592.699), or refuses | a round beside a moved Face |
| M2 | block 40 × 40 × 20 with a through hole Ø10; Move Face, Offset 1 of the hole wall towards its axis | Ø8, volume 30994.690 | the side of the material at holes |
| M3 | the same with 5 and with 6 | builds (no hole, 32000) or refuses | a hole that closes |
| M4 | block 40 × 40 × 20 with a chamfer 1 × 1 on a top Edge; Move Face, Offset 2 of the top into the material | the chamfer is built again (volume 28780), builds without it (28800), or refuses | a chamfer on a moved Face |
| M5 | Move Face of the types Translate and Rotate on a boss, and on a Face with a tangent neighbour | the shapes | the stage of rigid motions |
| M6 | block 40 × 40 × 20 with a boss Ø10 of height 3 on its top; Move Face, Offset 5 of the top outward | builds without the boss (volume 40000), or refuses | a Face moved past a boss |

## Open points

None. Decided at the sign-off:

1. **A step at a tangent neighbour is built** where the neighbour is no blend (the Cylinder of an arc of the profile). The earlier application refused it and asked for the tangent neighbours to be chosen. By the rule it is a step Face, which the skin builds for Hollow. A round a Fillet made is no such neighbour: it follows the moved Face.
2. **Holes that close, Faces passed over and plates that vanish** (M3, M6) are defined by the rule and not built by the skin; they fail cleanly and are left to the skin ([local-face-operations.md](local-face-operations.md#open-points), item 2).
3. **Translate, Rotate and Scale** are built as one motion of the feature beside its distance (section "The motion: Edit Face"); the file writes `motion` only when it is not neutral, so files of the stage before load unchanged.
4. **One distance per feature,**; the operation takes one per Face, and the feature gets several when a part needs it.
5. **Faces of sheets** are a later stage ([local-face-operations.md](local-face-operations.md#open-points), item 3).

## Links

Linked from [hollow.md](hollow.md) (Decisions), [pattern.md](pattern.md) (sections 8 and 17), [fwpart-compatibility.md](fwpart-compatibility.md) (row 4) and `README.md`.
