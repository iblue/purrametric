# Fillets at smaller radii

## Goal and principle

For a fixed selection, a working round should keep working as the radius decreases wherever the intended boundary can be represented at model resolution. The topology may change. Test the material that remains, including continuity of the bore or the disappearance of a flat strip, and check every resulting Body.

Follow Vertex, Edge, Face. The construction supplies the boundary. Each object must fit the geometry it actually receives within its own tolerance. A failed optimization leaves the general construction available. A radius sweep is a test of the result, never an input to the construction.

## Open points

The [hexagonal ring](../kernel/parts/fillet/library-part-00537991-whose-rounds-mitre-through-a-wall-thinner-than-their-radius.test.toml) now builds at every tenth of a millimetre from 0.1 to 14. Its narrow wall measures 5.131859 mm, leaving 0.131859 mm of flat support beside an outer round of radius 5. The oriented strip boundary preserves all 43 Faces down to a measured gap of one nanometre between the radius and half the wall thickness. The contact construction and measurements cover the change from rolling to trimming, the behaviour of the translated selection at the full wall thickness and smaller unresolved intervals around the transitions.

There is a separate size limit. Two opposed rounds on a plate of thickness h leave a strip of width h − 2r. At exactly half thickness the strip disappears. Slightly smaller radii can require an Edge shorter than the [minimum length](../kernel/crates/analysis/src/check.rs) of ten times the largest tolerance of the Edge and its Vertices. At 2.499975 mm on a 5 mm thickness the nominal width is 50 nm, below the 100 nm minimum even at the 10 nm linear resolution. A failed build there calls for an explicit decision about the intended boundary at that scale.

The later shell in report `2026-12-16-013925` has a separate cost in [the fold check](../kernel/crates/analysis/src/check.rs). At 33 and 34 mm the fillet builds and the check passes. The check took most of the 92 and 30 seconds of the respective part runs. Near a change of support a span of the fitted Surface about 0.0000015 wide in the Edge parameter gives a normal cone spanning all directions. The checker halves cells along the longer side in space. It subdivides across the width of the band down to model resolution while the short span still lies in the cell. The [grip cut](../kernel/parts/bugs/report-013925-drafted-cut-through-the-grip.test.toml) supplies the part for this radius sweep.

At 34 mm the [quintic fit](../kernel/crates/geometric-algorithms/src/blend_build/chunks.rs) briefly reverses orientation near the trim. For u between 0.3820435856713916 and 0.38204510812132253 and v = −0.5175724143704178, project the cross product of the Surface derivatives onto the unit normal at the start of the interval. At 30% of the interval the result is −0.455. Replacing the u derivative with a central difference of rolling-ball sections one hundredth of the interval to either side gives +33.258. The points differ by just 0.302 nm. The sample classifies on the boundary, so this measurement alone does not establish a fold in the interior.

The fit interpolates positions and first derivatives with C³ continuity and measures position and contact errors between nodes. Those errors cannot certify orientation. The open question is how to fit each span with the continuity of the actual contact and verify its orientation through a change of support. This requires comparing the fit with the section derivatives and checking the adjoining spans together. Skipping small cells in the fold check would hide the discrepancy.

On a plate 20 × 40 × 40 whose top rim carries rounds of 2.5, one vertical Edge rounded with 5 gives either of two valid Bodies. The round either ends on the rounds of the rim, 11 Faces, or these are built again around it, 12 Faces. Moving the sketch by 10⁻¹² to 10⁻⁷ mm changes one into the other. The band crosses the continuations of both rounds of the rim below the rim, and these two cuts cross each other in a point that is no Vertex. [Which of them divides the band](#two-cuts-that-cross-on-a-band) follows the order of the Faces, and so do the regions. Where they do not close, the older rounds are built again. With 4 instead of 5 the round always ends on those of the rim. Dividing the cuts where they cross would settle the regions. Which of the two Bodies a round larger than the older one should give is a decision to be taken first, since it changes existing parts.

## Contacts at a wall

A contact Curve ends where the wall caps it, as in the rule for closing the band. Its continuation supplies working room to intersect the Surfaces. Two continuations can return to the same support and meet well past both caps.

Measure the distance needed to find the wall on both contacts. Where the wall and both cap points are known, measure the remaining clearance along the selected Edge. Scaling that clearance by the ratio of travel to chord length has no finite bound as a contact turns back to its starting point. Where the end is still unknown, the whole extension is a search interval on both contacts. On a closed Edge the required distance and the padded distance still share the same limit on winding.

The [round at the foot of a web](../kernel/crates/operations/src/blend_tests.rs) illustrates the difference. When the round stops at a tangent Edge, the end of the torus runs out against the side of the web. Both contacts have to be searched for that wall. Shortening the search to the same length along the Edge would close the torus early with a flat Face and change the volume.

Check that every open end has the supports and an available wall or mitre before tracing the wall caps. Each wall cap supplies a parameter on each contact. A crossing contributes a shared corner only if both parameters lie on the retained contacts, including their endpoints. This applies to the ends of coincident stretches too. Apply the same tests for a mitre, a cap on the wrong branch, a contact leaving its support early and intersecting caps as on the full sheet. If the set fails validation the whole sheet stays open. Rebuild the meetings over the original ranges if any crossing was excluded. The intersections themselves are computed once.

This costs a pass over the ends and at most four lookups in the map of candidate caps per crossing. The map and the list of walls are linear in the number of open ends. Deferring the decision on crossings can cost an extra wall intersection where the cap ultimately fails validation.

## Where the inner wall of an opening can continue

A rounded rim removes a strip from a support. The turn of each Edge between the strip and a wall determines which kind of band can expose a continuation of that wall. A convex rim can expose it to a concave band and a concave rim to a convex band. A smooth Edge supplies no such evidence. Collect both possibilities per original Face before intersecting the band. On an offset wall, the base can reach a centre of curvature beyond its trim. Its offset can then fold back into the search. Use the following bounds for an Offset Surface. Other Surfaces keep their ordinary search.

| Exposure across the strip | Search for the wall |
| --- | --- |
| The band can expose the wall, including a wall with both turns | Include the continuation within reach of the band. |
| Only the opposite kind of band could expose it | Keep the trimmed parameter box with the allowance for both local tolerances. The old wall recedes. |
| No turn settles the question | Keep the ordinary adjacent wall search, including its retry when the cut leaves the search range. |

The distinction matters on the [hollow Loft](../kernel/parts/bugs/round-the-circular-mouth-of-a-hollow-loft-past-its-wall.test.toml). The outer round crosses the four inner Faces. Extending an offset Face by the diameter of a band can repeat part of its generating arc beyond the adjacent Faces. Two branches then pass through the same spatial neighbourhood on different parts of the Surface. Only the branch on the old wall can bound the retained solid.

The test uses the two existing flags per wall and the same ordered lookup as the adjacency check. A receding offset wall needs one search within its own range. Other walls retain the cost of the general search.

## Extending an intersection on a plane

The [continuation of an Edge](../kernel/crates/face-algorithms/src/lower.rs) seeds its position and derivatives from three Curves. A Lane on a plane may have been fitted independently. Its PCurve can be cubic while the intersection in space is quintic. A common endpoint and tangent alone cannot join these as consecutive spans of a single spline.

| Data on the Lane | PCurve for the continuation |
| --- | --- |
| The knot vector, unweighted basis and bounded domain already match | Use the stored PCurve. |
| A different fit on a plane, with the entire bounded intersection proven in the plane | Convert the control points to plane coordinates and keep the original knots and end limits. |
| A different Surface, unbounded data or an inconclusive height check | Keep the stored PCurve and the usual join checks. |

The same representation seeds the branch and joins the returned pieces. The stored Lane remains unchanged. Conversion takes a height check and one PCurve allocation proportional to the data. The [rib on a hollow wall](../kernel/parts/bugs/continue-an-intersection-across-a-refitted-planar-lane.test.toml) needs this continuation for the cap of its 1 mm Fillet.

## Where a Fillet closes against an earlier round

The last section of the moving ball need not pass through the Vertex at the guide parameter of that Vertex. In particular, the ball can move obliquely to the guide near a tangent end. The [section search](../kernel/crates/operations/src/blend/trace.rs) uses the signed distance from the Vertex to the section plane, positive toward the interior of the Edge.

| End condition | Search |
| --- | --- |
| The section closes in a point and the miss is within the minimum feature size | The Vertex holds the point. |
| A closing Edge is required and the plane misses inward by more than the Edge tolerance | Solve for the plane through the Vertex even if the remaining trim is shorter than the minimum Edge length. |
| The miss requires continuing a run-out past the Edge | Keep the endpoint only within the minimum feature size. Refuse a larger miss. |

The distance trimmed off the guide creates no new Edge. The closing Edge itself must satisfy the minimum size test. At its fixed end use the largest distance to the contact Curve and the two lifted PCurves, bounded below by the contact and Vertex tolerances. The extra cost is two Surface evaluations at a closing Edge. The plane search uses the same bounded bracket and bisection as for a longer trim.

When two events on a spring belong to one corner, removing the intervening Curve requires a separate check. An interval whose arc length plus the smaller endpoint distance fits in the corner is contained in its tolerance ball. An unresolved length or a longer interval keeps the Curve. A chord to the endpoint or midpoint can rule this out before measuring the arc length. The [drafted rib](../kernel/parts/bugs/close-a-rib-fillet-at-the-end-of-two-earlier-rounds.test.toml) has two short closing Edges between earlier rounds.

### An Edge that ends where its Faces are tangent

A Fillet of an Edge whose two Faces become tangent at its end narrows to that end and closes in a point. An Edge lies on both Faces within its tolerance. Where they open by an angle θ, it can lie beside their intersection by that tolerance over θ. Close to the tangent end this is more than the width of the round, and a contact point that lies beyond the Edge there says nothing about the Faces. The [check of the Edge](../kernel/crates/operations/src/blend/definition.rs) therefore asks for the sides of the contact points only down to the opening at which a cross section is still conditioned (`run_out_opening`, about 0.003). From there on the round runs into its limit at the end.

| Contact points at that opening | End of the round |
| --- | --- |
| Neither lies beyond the Edge | The tangent end, closed in a point. |
| One lies beyond the Edge | The place where its contact Curve crosses the Edge. The Edge is split there. |
| The Faces open less than this at the next sample as well | The tangent end. The sample already told the sides. |

The limit belongs to the Faces only if they are tangent at the end. Two fitted Faces usually lack a small angle there, or lie a little beside each other. They still count as tangent where the band of the round is no wider at the end than the tolerance of the Edge.

The opening is the angle by which the Faces turn against each other about the Edge. What they part along it, within the tolerance of the Edge, is no part of it ([The side of an Edge](edge-side.md)).

#### As the Faces tell, or closed

Often such Faces still tell where the round between them ends and how its sections run up to there. Sometimes they do not: closer to the end a slight waviness of a Face decides on which side of the Edge a contact point lies and whether a ball is found at all. So there are two ways to close a round (`TangentEnds`):

| | As the Faces tell (`Told`) | Closed at the end itself (`Closed`) |
| --- | --- | --- |
| Faces that lack more than the accuracy of a fit to be tangent | The sides are asked closer to the end, where the band is as narrow as the tolerance of the Edge. Where a contact Curve crosses the Edge there, the round ends at that place. | The sides are asked at the opening of a conditioned section, as between Faces that are tangent. |
| Faces that open to the other side at the end, by a band that is a point in the Vertex | The Edge is split where they turn, and the piece beyond has to be rounded on the other side. | Tangent. That band is no wider than the Vertex, so its side says nothing. |
| Sections beside the tangent end | All solved from both Faces. | [Modelled](#sections-beside-the-tangent-end) from the last conditioned section on. |
| [Between the knots of a support](#between-the-knots-of-a-support) | Not looked at. | Looked at. |

The first way comes first, and what can be built that way stays: later Features refer to its Faces and Edges. The [blend](../kernel/crates/operations/src/blend.rs) goes the second way only after the first has failed and met an end that the Faces do not tell: the check found no end there, or the solved sections do not run into the limit within the accuracy of the fit. Both ways hold for the whole call. The Edges of one call can meet each other at a corner or in a mitre and share cross sections, so their rounds are built as one, and no order among them decides which of them closes how. Which way a round is built follows from the input of the blend alone, never from what was built before. The round records its way with its call (`BlendCall`), and an operation that builds it again later closes it the same way.

Where a contact point lies beyond the Edge at the conditioned section, both Faces tell it. It has passed the Edge farther from the end, where they open wider, and the round ends there in either way. This happens where the Edge lies beside the intersection of its Faces: 9·10⁻⁵ mm at an opening of 0.003 are 0.03 mm, ten times the width of a round of 1 mm there. Then both contact points lie on one side of the Edge, and no Face of the Body holds the one beyond it.

Only the arc of a ball of a given radius is closed at the end itself. The band of a conic or of a cross section of continuous curvature has the first way only and can end only before the tangent end, where one contact Curve alone meets the Edge. Its sides are therefore asked closer to the end, where the band is as narrow as the tolerance of the Edge, however little the Faces lack to be tangent.

An end inside the Edge needs an Edge of its own across the band, unless a single Vertex holds the whole width. That Edge has to be as long as the kernel admits: ten times the tolerance of the Edge it stands on (`MIN_FEATURE_FACTOR`). Where it would be shorter there is no such end, and the first way fails.

#### Sections beside the tangent end

Towards a tangent end the opening θ goes to zero, and with it what the two Faces tell about a section. A Face that leaves its ideal shape by δ moves the place of the section across the Edge by δ / θ, and its motion along the Edge by δ / θ². A fill of 40 mm that starts tangent to its wall can lie 4·10⁻⁸ mm beside it. At an opening of 10⁻⁵ no section can be solved there, although [a round of 6 mm](../kernel/parts/bugs/round-r6-of-the-foot-of-a-fill-that-starts-tangent-to-its-wall.test.toml) is only 6·10⁻⁵ mm wide at that place.

The [build of the round](../kernel/crates/geometric-algorithms/src/blend_build/run_out.rs) solves its sections up to the last one at which the Faces open by `run_out_opening`, the anchor. A round that closes as its Faces tell solves the sections beyond the anchor as well. At the end itself the section closes in the point where the Faces touch, and its motion there follows from four sections beside it. A section whose solve does not resolve its motion takes one between that at the anchor and that at the end. A round closed at the end itself has a model of the ball from the anchor on:

| Part of the section | Comes from |
| --- | --- |
| Place of the ball across the Edge | A cubic over the way, seen from the guide. It continues the place, the motion and the acceleration of the ball at the anchor and ends at the ball over the point where the Faces touch. |
| Height of the ball | Each Face by itself, which tells it well at any opening: the centre lies at the distance of the radius from it. The ball is the middle between the two centres. |
| Contact points | A point of each Face in the plane of the section, and there across the Edge where the ball that touches this Face alone touches it. They move together with the cube of the way, so that they meet at the end even if the Faces lack a small angle there. Where they come to lie the wrong way round, both take the place halfway between them. |

An error of the modelled place slides the ball along two Faces that are almost one. It moves the round off a Face only by that error times the opening, at most 0.003 of it. Where the two centres differ by more than the largest local tolerance, no ball touches both Faces, and the round is refused.

A fill holds the direction of the wall it starts tangent to within the accuracy of a fit. Beside the end it can open to the other side for a short way, for example by 1.1·10⁻⁵ over 0.2 mm, which is 2·10⁻⁶ mm in height. A ball of 1 mm on each Face alone then touches the left one 1.1·10⁻⁵ mm to the right of the right one. The round has no width there: both contact points are one place, which lies on both Faces, and the round opens from where the Faces open to its side. Contact points that lie the wrong way round by more than the largest local tolerance have no such place, and the round is refused.

#### Supports that miss each other at the tangent end

At the end both supports should touch in one point. They do so within a tolerance: their points there lie a gap g apart. A cross section near the end lies g / θ from the place it would have if they touched. With g = 4·10⁻⁸ mm and θ = 10⁻³ this is 4·10⁻⁵ mm, forty times the accuracy of the fit, and it grows without a bound towards the end. No smooth round meets such sections.

The [blend](../kernel/crates/geometric-algorithms/src/blend_build/support.rs) therefore builds against a support that is displaced by the gap at the tangent end (`Closing`). Both supports touch there, and the sections close in that point.

| Place | Displacement |
| --- | --- |
| The tangent end | The whole gap. |
| Between the end and the middle of the Edge | A part of the gap that fades out smoothly, with three continuous derivatives. |
| From the middle of the Edge on | None. The round and its neighbour at the other end share the same ball. |

The displacement never exceeds the gap, so the round lies on the real support within it. The displaced support has its own tangents and normals. The contact points stay in the plane of the cross section, whatever the size of the gap.

#### How far a fitted section leaves its supports

Near the tangent end a cross section hardly knows where it lies along the supports. A slide by δ changes the surface of the round only by about δ · θ, because the supports open by θ. The fit measures the error of the contact points accordingly:

| Part of the error | Counts |
| --- | --- |
| Both contact points slide the same way | Times the opening θ, never more than the plain distance. |
| The contact points move differently | In full. |
| No tangent end | In full. |

#### Between the knots of a support

The fit checks every span at its middle. That tells the error over the span only where the exact sections run smoothly, and their contact places do so only between the knots of the supports. An earlier round can be a support. Its parameter follows the Edge it was rolled along, and that Edge can have a short piece with an end that lies 2·10⁻⁸ mm beside its place. Within a piece of 0.006 mm the parameter then runs back and forth by 10⁻⁵ mm. A new round whose fit steps over that piece would carry contact points that lie this far beside the ball.

Where sections are modelled, the [fit](../kernel/crates/geometric-algorithms/src/blend_build/chunks.rs) therefore looks at the middle between every two knots its contact places pass. It carries each contact point twice, as the point of the support at its place and as the point of the ball next to that, and compares both:

| Distance of the two points | Then |
| --- | --- |
| At most twice the accuracy of the fit | Nothing. Each of them may miss the one contact point by that accuracy. |
| More, and the fit misses the exact section there | The knots become breaks of the fit, and it is solved again. |
| More, and the fit meets the exact section there | Nothing. Beside a tangent end the exact section itself holds the two apart, by what the supports lack to touch one ball. |

The contact Curve takes what is left of the distance into its tolerance.

A round that closes as its Faces tell does without this look, and its fit has breaks only where the middle of a span asks for them. The sewing verifies its contact Curves on their Faces. Where one leaves its Face by more than its tolerance, the blend fails.

#### Faces that touch a round only in its last point

At a tangent end a third Face is often tangent to both supports as well: the wall two earlier rounds run out on, when the Edge between those rounds is rounded. The new round touches that wall in the point where its band ends and nowhere beside it, because the band lies between its two contact Curves and over its two supports. The intersection of the two Surfaces about that point is made of the tolerances of both. The [sewing](../kernel/crates/operations/src/blend/stitch.rs) cuts the round with such a Face only if they also meet somewhere else.

The same holds for a ball that rolls along a cliff Edge up to the tangent end. It passes the Vertex there only if its contact Curve goes on beyond it by more than the tolerance; otherwise the band ends at the Vertex, and no part of it belongs to the next Edge.

## A cap on the continuation of an earlier Fillet

An earlier round can be split into several Faces with overlapping Surface extensions. The [sewing search](../kernel/crates/operations/src/blend/stitch.rs) can find a complete cap Curve on the extension of a neighbour even when the cap only trims the round on its own Face.

| Intersection of a rim with a blend Surface | Treatment |
| --- | --- |
| A partial section, or one known by construction | Process the ordinary intersection results. |
| A single complete section within tolerance on a cap belonging to another Face | Place the section PCurve in the period of the trimmed Face. Test the midpoint and every boundary crossing, including touches. A disjoint cap supplies no extra hint. |
| A complete section that meets the trimmed Face or lacks an unambiguous cap carrier | Refuse the unresolved overlap. |

Only the second case adds a point classification and, for an outside midpoint, one boundary search. Isolated intersection points still supply their own hints. The [Fillet on a cut wall](../kernel/parts/bugs/cap-a-fillet-outside-the-trim-of-a-neighbouring-round.test.toml) exercises the search across the periodic coordinate.

## Two cuts that cross on a band

A Face beside the strip can grow, and its Surface goes on beyond the Face. The search therefore also finds the cuts of the band with that continuation, as far as it runs. Such a cut can cross the whole band. A round that ends at the smooth Edge between its wall and the cylinder of a rounded corner is an example: beyond that Edge the cylinder goes on inside the round, up to beyond the wall in which the round ends on its other side. There it crosses the cut with that wall.

Two cuts that cross between their ends cannot both divide the band. Which one does is a matter of what is there, never of the order in which the Faces are stored.

| The two cuts | Which divides the band |
| --- | --- |
| Do not cross, or meet only at an end | Both, each where it runs from border to border. |
| Cross, one of them on its Face, the other on the continuation beyond its Face | The one on its Face, and then the other does not. It does only where the one on its Face runs from no border to another. |
| Cross, both on their Faces or both beyond | The first in the order of the cuts, see the [open points](#open-points). |

A cut lies on its Face where its middle does. A cut beyond its Face whose box meets that of a cut on its Face costs one intersection of two Curves.

The [round beside a rounded corner](../kernel/parts/bugs/round-that-ends-at-a-smooth-edge-to-a-rounded-corner.test.toml) shows it. A noise of 10⁻⁹ mm in its sketch changes nothing but the order of its Faces, and that decided whether the round was built.

## A wall tangent to a Fillet at a joint

At the foot of a post tangent to the side wall of a plate, the two guide Edges share the cylindrical support. The top of the plate consists of separate Faces on opposite sides of the tangency. Both pieces of the round meet the continuation of the same wall at their common contact on the post.

Where one contact crosses the guide Edge near a tangent end, the section may be too small to form an Edge of its own. In that case the new Vertex must hold both contacts. Its required tolerance includes the section width and at least the linear resolution of the far contact Curve. Compare the distance to the existing end against the minimum feature size at that tolerance before splitting the guide. A crossing farther away still gets a separate Vertex.

A further Fillet along the plate can taper to a single Vertex on the post. At that tip a search against the post can follow the continuation of its Surface below the rim. A tangency alone cannot rule out a cut.

* Keep every branch and every region on a Face that may grow subject to the usual intersection checks.
* For a stationary Face with only touches, require the two rims of the procedural band to coincide at the shared Vertex. Take the inward direction of the incident Lane as a candidate plane normal. The projection of the entire Face parameter box must put the Face on the inward side of that plane.
* Across the band use a fixed fraction between the two rims. Its rate in the transverse parameter is bounded by the larger of the two rim rates. Bound the longitudinal derivative about the middle of the band box by the two second partials and add the transverse contribution. Only if the outward component stays strictly positive over the whole interval and gives more than the linear tolerance of separation at the far end is the contact confined to the tip. Missing bounds leave the region unresolved.

For a joint between two unrolled pieces, follow the two rim Edges incident to the guide Vertex. When both border the same wall, require the projected contact on its extension to agree with both contacts within their individual tolerances. The wall normal there must agree with the common support. Under the default policy, the outward crossing of that rim bounds the contact. The nearest crossing can also lie beyond smooth wall seams, as on a plate with an older corner Fillet. The walk visits at most one support Loop and stops at a sharp seam or the guide. Explicit requests to roll take precedence.

### Which side a tangent cut keeps

At a wall Vertex shared by two cuts on different bands, both cuts must establish the side of the wall they retain. Let `w` point into the wedge of a band, `n` be the wall normal and `t` the unit tangent of the cut with increasing parameter. The sign of `w · (n × t)` gives the side at an ordinary crossing. At parallel normals the value vanishes. Differentiate along the cut. The term in the derivative of `t` vanishes because `w` and `n` are parallel. The rate is

```
(w′ − (w · n) n′) · (n × t).
```

The two normal velocities come from the second derivatives of the Surfaces, for the direction `t` has in the tangent plane. The cut lies on both Surfaces only within its tolerance, so `t` itself leaves that plane, by up to the tolerance over the lever. Between the last node of a traced branch and its end nothing corrects the points: where a curvature-continuous round of 1.5 mm passes a post whose top line lies in the top of the block, the cut climbs 3.4·10⁻⁹ mm over the last 3.5·10⁻³ mm, and `t` stands 6·10⁻⁸ rad out of the plane at the joint. A tangent that leaves the plane by more than the tolerance belongs to no cut of the two Surfaces. Reverse the sign at the upper end of the interval to measure departure into the retained span. The shorter of the chord and the radius bounds the lever. Multiply the rate by its square for a length and compare with the cut deviation plus linear resolution.

| At a joint on the selected wall path | Decision |
| --- | --- |
| Transverse end | Use the side given by the end itself. |
| Parallel normals, resolved departure, same side at the middle of the cut | Accept the side on this bounded branch. |
| Unresolved velocity, higher order contact or conflicting sides | Refuse the wall path. |
| The ball of the band crosses the wall at the joint: it lies beyond a centre of curvature of the wall | Refuse the wall path. The ball cannot roll on there. |

The ball touches the wall at such a joint as well as the band does. In the end of a plate 10 thick whose rim carries a round of 2.5, both Edges are rounded with 5. The two bands meet on the round of the rim, in the middle of the end. There the ball lies in the material and is larger than the round it touches from inside. The bands do not close on that wall, and the older round is built again around the new one.

Behind a curvature-continuous round the rate along the exact cut is zero. The round leaves the wall to the third order, and the cut, an arm of a cusp, leaves the joint in the one direction in which the other Surface does not bend either. What `t` tells there is the side from which the cut comes in over its last piece. Where the last node lies beside the joint within the rounding of the Surfaces, the sign of that is rounding as well, and the path can be refused although it closes. It is never accepted on the other side, since the middle of the cut has to agree.

This test concerns an already selected path. It cannot choose between competing branches or provide incidence to construct a new seam between walls. Its cost is constant per end.

## A ridge at a joint between guide Edges

Two continuing guide Edges can share one support while a wedge separates the other two supports at their common Vertex. The wedge has two walls. Each wall has a rim against one of the separate supports, and the walls share a ridge. The continuation of the ridge can meet the contact on the common support exactly at the joint. This is a tangency on the boundary of the band. An intersection search for a point strictly inside the band will miss it.

| At the joint | Wall treatment |
| --- | --- |
| The guide ends do not share the original Vertex, a piece has an apex or already rolls on a rim | Use the ordinary support changes. |
| Either rim or the common ridge is ambiguous, or the continued ridge misses either contact | Use the ordinary support changes. |
| The ridge reaches both contacts | Keep the crossing of the rim as a cut of the wall. In the default overflow policy, omit the outward roll there unless explicitly requested. Retain the continuation once as a link of both wall boundaries. |

Project the midpoint of the two contacts on the continuation and check against each contact with its own tolerance. The search walks only the Edges at the guide Vertex and uses one continuation. Sewing uses the same curves and PCurves as for a ridge that reaches the interior of a band.

For the sloping rib in the regression, a triangular wedge occupies a fraction `d / h` of the width at depth `d` from its crest of height `h`. If the full width is `w`, the removed volume is `w (r² A − r³ M / h)`, where `A` and `M` are the area and first moment about the top of the removed corner at unit radius. The test checks both starting Edges up to the loss of the top Face.

## An Edge that the contact crosses

In the middle of a chain a contact can leave its support across a sharp Edge. Either the ball rolls along that Edge from there on and the Edge stays (a cliff), or the band runs on over it and the Faces behind it grow or are trimmed (a notch). The convexity of the Edge and the policy of the Fillet choose between the two. Before that stands a question of the shape alone: whether the strip of the band reaches over the Edge at all. It is asked at the crossing, about the cross sections that follow ([`place_of_rim`](../kernel/crates/operations/src/blend/trace.rs)).

| From the crossing on the Edge lies | Example | What becomes of it |
| --- | --- | --- |
| Between the blended Edge and the contact | A support that gets narrower than the band; a hole or a boss whose axis lies beyond the contact | The convexity and the policy decide. |
| In the plane of the cross section | A step square to the chain; a hole or a boss whose axis lies on the contact | A notch |
| Behind the contact | The far side of a hole or of the foot of a boss, whose axis the contact has passed | A notch |

The Edge behind the contact stays where it is whatever the band does: the support ends at the near side of the opening and goes on behind the far one, and the ball passes in between. Rolled along the far side it would leave its place and touch an Edge from behind that it does not reach. The near side of the opening lies in the strip, so the wall that stands on it grows down to the band, or the wall of the hole is trimmed by it. Where the policy keeps every Edge and allows no notch, the last two rows are refused with the name of the Edge.

A Face lies to the left of its Lanes. The Lanes on the two sides of a strip therefore run against each other, that of the blended Edge and that of an Edge between it and the contact, and an Edge behind the contact runs along with the blended Edge. The angle between the two counts over the width of the band, at most over the radius of curvature of the crossed Edge, and has to exceed the linear resolution there. The question costs two derivatives of the crossed Edge and one of the blended one.

At a Vertex the contact can leave its support over an Edge of another Face. That Edge has no Lane on the support, so nothing tells on which side of the contact it lies. Only the second row is asked there, of the Edge alone. Otherwise the convexity and the policy decide, as in the first.

The round of 5.08 mm past [the feet of two bosses](../kernel/parts/fillet/round-past-the-foot-of-a-round-boss.test.toml) of 2 mm passes their axes by 1.396 mm. It is one Face, and both bosses stand on it.

## Which contact ends on a wall

For the default overflow policy a wall can cap a chain across smooth seams. A contact can meet the rim one or more Faces beyond the guide Vertex, inside the length of the guide. On a wall of a single Face it can meet the rim behind a Vertex that divides the foot, as the pole of a Sphere on its foot does. The Edge there plays the same role as a terminal Edge incident to that Vertex. Decide from the cap walk before splitting the band for a change of support.

| Condition | Contact |
| --- | --- |
| The policy requires keeping Edges, the specific Edge has been selected for rolling, or the ball is already rolling on an Edge | Keep the requested roll. |
| The wall has a sharp joint, a contact needs an extension, or a contact returns to its support | Keep the general support walk. |
| Both contacts land on rim Edges of a wall of one Face, or of several joined across smooth seams | A crossing directed out of the support at the matching cap point ends that contact. Other crossings keep their support changes. |

The cap must still close across all its Faces. The test scans the joints and the changes at an open end and uses the existing cap points. It needs no new intersections.

The division of a smooth wall into Faces is no part of its shape, so the contact ends there whether or not the round builds a cap. At a Vertex where another selected Edge ends, in the same round or a later one, no cap is built and the band reaches past the end for the Faces to cut it. The walk of the cap then runs for the decision alone, and only where a contact would roll along the foot of the wall. The Edges at that foot count as the end of the chain for the table of overflows, as an Edge at the Vertex does.

A wall that grows along the continuation of a smooth Edge keeps that Edge smooth, by measurement on the continuation. A later band of the same call goes over it as over any smooth Edge; taken for sharp, it became a cliff Edge between two Faces of one smooth wall.

The [ankle on a SubD paw](../kernel/parts/bugs/round-r1-5-of-the-foot-of-a-leaning-cylinder-whose-end-face-leaves-a-subd-paw.test.toml) needs both. The end Face of the cylinder leaves the paw as a sickle 3.1 mm wide whose foot crosses six Faces of the paw. The contact of the convex round of its rim ends on the Face at the Vertex up to 1.25 mm and on the one behind it from 1.4 mm. The concave round of the foot then closes over the walls that the first round cut.

### How far a wall is carried on

A Face that supports another blend caps no end, and where one end of a sheet has no cap, none is built at the others. There each contact is ended on its own: the Edge of its support at the Vertex, carried on beyond it, crosses the contact Curve. A wall at the angle α to the blended Edge comes to the contact of a strip of the width w at the distance w / tan α along that Edge, after a way of w / sin α. Neither has to do with the length of the Edge or the reach of the sheet: at 25 degrees the way is 2.4 widths long, and on a short Edge the place lies beyond the middle, or beyond the other end where the wall there leans away.

| The wall, carried on from the Vertex | The contact |
|---|---|
| Meets it before the middle of the Edge or beyond the Vertex, within the reach of the sheet | Ends there. |
| Crosses it farther on, at a place that the search for a cap has found as well | Ends there. The wall is followed up to that place. |
| Only touches it there, or comes back to it from the far side, which the search for a cap does not find | Goes on. |
| Would cross it behind the place that ends it at the other end of the chain | Has no end there: both walls meet before the contact, and the band runs out between them. A flat end Face would stand in front of a wall, so the blend is refused. |

The [unit tests](../kernel/crates/operations/src/blend_tests.rs) build the foot of the end Face of a rib between walls that lean in and away, up to the size at which they close the band. What the blend adds there is known in closed form.

## Direction across a smooth wall

A cap of a Fillet is a directed path between the two contacts. Across a smooth joint the tangent planes of the two walls agree. This determines a tangent line of the cap and leaves its direction undecided. Check the directed tangents of the two bounded segments where they meet, including a joint on the continuation of an Edge. The outgoing tangent must point forward at the scale of the strip width and the combined tolerances of the two segments. A reversal, an unresolved direction or a stationary end disqualifies this wall path. Sharp joints keep their separate material-side test. This costs a single pass over the joints with two Curve derivatives per smooth joint and constant additional space.

At the [through cut in a rounded Sweep](../kernel/parts/bugs/report-231255-round-r10-whose-ball-rolls-on-a-cliff-edge-up-to-the-end-of-its-chain.test.toml), the two wall seams bound a short arc on a sphere at 17 mm. At 18 mm they meet the band in reverse order. Joining them would make the cap cross itself and the band Loop visit one Vertex twice.

## A contact beyond a whole support

When the ball clears a narrow support along the entire Edge, it can stand on the Face beyond a smooth rim. The tangent contact there is the first choice. If that arrangement leaves a gap in the shell, a notch can instead trim the original blend against the adjoining wall.

| Contact and policy | Construction |
| --- | --- |
| The ball stands on the original support over part of its run | Change support at the crossing. |
| The ball clears the whole support and the transferred band sews | Keep the tangent contact on the next Face. |
| The transfer leaves the sheet unclosed or nonmanifold, with a notch allowed | Restart from the input World and trim the band on its original supports. |
| The rim is explicitly kept, the Edge is a named cliff, or notches are disabled | Preserve the requested policy. |
| A section fails before sewing | The transfer alone gives no grounds for a second attempt. |

The trace records a transfer only after both contacts stand on their Faces. This reuses the single retry for whole supports, which costs at most one more construction and a copy of the input World. The regression sweeps the four end rounds of a Loft and its returning Sweep over the transition from a straight wall to a cone.

The Face beyond the rim can carry the ball at the middle of the Edge and end before the Edge does. The transferred band then reaches only as far as its contact stays on that Face, and the change of support there carries it on to the joint. This is the rule for a band seeded by its neighbour. A Face on the way to the contact that carries no ball at all is passed, towards the last contact found.

This holds for every cross section whose contacts are those of one ball: the arc, a conic round and a chamfer with the same offset from both supports. Only a sharp rim differs: the arc of a ball can roll along it, a chamfer or a conic round notches it.

A chamfer of two lengths, or of a length and an angle, has no ball: its measures are taken from its Edge ([chamfer-lengths.md](chamfer-lengths.md)). Neither has one of two different offsets, as it is recognized on a Body without a record. Their measures describe a chord between the two supports of the Edge, and on a Face at another angle the same measures are another chord. What such a chamfer does where its contact lies beyond a smooth rim along its whole Edge (where the contact crosses the rim it goes on over the Face beyond, as every contact does):

| Chamfer | Face beyond the rim | What happens |
|---|---|---|
| new | continues the surface of the support | It stands on that Face: the chord is the same. |
| new | the next support of its chain on the same side | It stands on that Face, as the band of the next Edge does there with the same measures. |
| new | another surface | It keeps its chord on the continuation of its support, and the Face beyond trims it. |
| built again after a change of the body | carries the section, and so does every Face on the way | It stands on that Face with the offsets or lengths it had. The contact moves over the rims steadily as the body changes. |
| built again after a change of the body | a Face on the way carries no section, e.g. a round smaller than the offset or length | It does not stand there: the contact would jump, and the chamfer with it. |

In the [block whose top moves down](../kernel/parts/bugs/face-moved-down-until-the-side-below-is-lower-than-its-chamfer.test.toml) the side under the chamfer shrinks to a strip lower than the chamfer. Built again, the chamfer stands on the round below that strip, and the volume falls evenly with the depth.

## Where a band is split at its changes of support

A contact Curve can leave its Face over a smooth rim and come back onto it, beside the Edge as well as beyond its ends, where the band is extended to find its caps. One part of the band keeps its supports, and from the ends of that part the band is carried on over the next Faces, away from it.

| Parts in which both contacts lie on their supports | The part that is kept |
| --- | --- |
| Beside the Edge, whatever lies beyond its ends | The lowest one there: the walk upwards meets the others |
| Only beyond the ends of the Edge | The one nearest to the Edge |
| None | The part below the lower of two places: the highest where a contact comes onto its support, and the lowest where one leaves it |

Beyond the end of a chain only the search for its cap asks for the band. A walk away from the Edge may end there early; one that began at a far part and led towards the Edge would have to cross a range in which there need not be any cross section. In the chamfer [around the floor of a blind bore](../kernel/parts/bugs/chamfer-0-75-at-60-degrees-around-the-floor-of-a-blind-bore.test.toml) both contacts leave their Faces towards the end of the chain and come back onto them farther on, where there is no Edge.

The walk carries the band on as far as it has cross sections and does not fold:

| Where the band ends | A contact leaves its support before | No contact does |
| --- | --- | --- |
| Beside the Edge | The walk goes on from there | Refused: the size does not fit there |
| Beyond the end of the chain, for want of a cross section | The walk goes on from there: without its support on one side the ball has nothing to touch | The sheet ends there. If the Faces at the Vertex have not ended the contacts before, the band cannot be extended |
| Beyond the end of the chain, where it folds | The sheet ends there, and is split at the changes before | The sheet ends there, as above |

Right behind a change there may be nothing to build at all, not even a short part of the band. If the change lies beyond the end of the chain, the sheet ends at it. On the Edge the band would stop short of the end of that Edge, so there it is refused; and where the table of overflows had sent the ball along a sharp Edge at that change, the blend notches over that Edge instead, as at the top of the round [between a drafted bar and its boss](../kernel/parts/bugs/round-r2-of-the-corners-between-a-drafted-bar-and-its-boss-under-a-falling-top.test.toml).

A sheet that folds is not carried on to its full length over other Faces: that length is an estimate of what the search for the cap needs, and the longer sheet can run into the band itself, as in the round [whose contact Curve crosses an Edge that is smooth without the flag](../kernel/parts/bugs/report-164054-round-r3-whose-contact-curve-crosses-an-edge-that-is-smooth-without-the-flag.test.toml).

## A Face beside the Edge that no ball touches

An Edge can border a Face that is both narrow and more tightly curved than the ball: an older round whose one rim is the Edge itself, as a round leaves it that rolled along that Edge. A ball larger than the older round touches it nowhere from inside, so the Edge has no cross section on its own two Faces, and there is no band whose contact could change its support.

| The Edge has no cross section on its own Faces | The ball stands on |
| --- | --- |
| A neighbour at a joint of the chain has a band | The Faces that band gives it at the joint |
| No neighbour has one, and across one of the Faces lies a smooth rim beside the middle of the Edge | The Face beyond that rim and the other Face of the Edge |
| The Face beyond the rim does not carry the contact at the middle, the ball cuts the Face between at the middle or at an end, or the two Faces of the Edge become tangent at an end | Nothing: the original failure |

The Face between lies in the strip and is removed. A ball as large as the older round is the same case: it would lie in that round along a whole arc, with its centre on the axis, and from there it reaches the other Face of the Edge only by chance. Such an Edge does not run out, its opening tells on which side the ball rolls. Only where a blend joins the Edge at an end can that ball stand still and close a corner there instead. A smaller ball can touch the older round and then leaves it.

At the [waist of a plate](../kernel/parts/bugs/rounds-r8-at-the-waist-of-a-plate-beside-an-older-round-of-6.test.toml) the older round has 6 mm and meets the side of the belt at an Edge. The round of 8 mm runs from that side to the flat Face behind the older round.

## A hollow tighter than the ball

Where one side of the chain has a hollow more tightly curved than the ball across the direction of the chain, the ball touches both flanks and passes over the bottom. Along either half of the chain the band is regular up to the bottom, so neither band folds by itself and every cross section exists. The two bands meet the joint with the same or a deeper ball and with contacts on different flanks: the round folds between them, as [over any arc more tightly curved than it is wide](blend-folds.md). That is no limit of the size, since the round goes forward on both sides of the hollow.

| At the joint of two bands | Failure |
| --- | --- |
| On one side both contacts lie on Faces of the Body, farther apart than a joint carries, and one ball holds the contact of the other | A fold (`Unsupported.Fold`), at that Edge |
| A contact lies off its Face, on an apex or on a cliff Edge, or neither ball holds the other's contact | The change of support is not resolved (`Unsupported.Support`) |

On the paw of the ankle the floor in front of the cylinder dips to a groove between two toes. A ball of 2.43 mm still touches the bottom of the groove. At 2.45 mm it lies 0.06 µm deep in both flanks when it touches the bottom, and at 2.5 mm it rests on them 0.94 mm apart, 2 µm above the bottom. The round builds up to 2.4 mm, and from 2.45 mm it is refused as a fold on the Edge in front.

## A corner beyond a narrow wall

Three rounds meet at a Vertex, and one of the Faces there is narrower than the radius and continues tangentially across a smooth Edge. The ball that touches the three Faces at the Vertex then touches the narrow one outside its boundary. The [corner](../kernel/crates/operations/src/blend/trace/advance.rs) moves on: where the ball leaves a Face over a smooth Edge, the Face beyond takes its place and the ball is sought again, until every touch lies inside its Face. A Face left is never entered again, so the walk ends after at most as many steps as there are Faces.

| The Edge of a round at the corner | Then |
|---|---|
| Runs up to the Edge crossed, and its chain goes on there on the Face beyond | The corner takes the Edge whole. The next Edge of the chain ends at the corner. |
| Runs up to the Edge crossed, and its chain ends there | The corner takes the Edge whole and gets a flat end Face in the plane through the centre of the ball and its two touches, across the Edge that continues. |
| As before, and the ball touches the Edge crossed | The flat end Face stands at the end of the chain, along the Edge crossed. |
| Runs beside the Edge crossed | Its round is built on the Face beyond over the whole Edge and passes the narrow one. |
| Runs beside the Edge crossed, and the ball touches that Edge | Its round stays on the narrow Face, whose far Edge is its contact. The ball touches both Faces there. |

The corner does not move, and the Fillet is refused with `CornerFailed`, where the ball would have to come back to a Face it left, where the blend may not go over the smooth Edge, where a second side would need a flat end Face, and where a round cannot be built on the Face reached. Only corners of three rounds of one constant radius move.

An open end of a round that passes a narrow Face has its flat end Face on more than one Face of that side. Its border then follows every Face from the Vertex to the contact, one Curve per Face, with a corner on each smooth Edge between them.

The checks are boxes with a wall divided into two coplanar Faces, at radii below, at and above the width of the first: the rounded box must have the volume of the undivided one. The part tests take the [frame of the report](../kernel/parts/bugs/round-a-corner-wider-than-a-wall-that-a-cylinder-continues.test.toml), where a cylinder continues the wall, [without the Edges that go on](../kernel/parts/bugs/round-a-corner-wider-than-a-wall-without-the-edge-that-goes-on.test.toml), with [the radius equal to the width](../kernel/parts/bugs/round-a-corner-as-wide-as-a-wall-that-a-cylinder-continues.test.toml) and for [the upright Edge alone](../kernel/parts/bugs/round-an-upright-edge-wider-than-the-wall-beside-it.test.toml).

## Contact paths that meet on an intermediate wall

An Edge can end at the tip of a third Face. Both incoming strips can then move onto the third Face before they reach the Vertex. Once both contacts run over the same pair of supports, the strips can overlap. Continuing each strip independently past the other strip's change of support duplicates the shared band. Both an equal-setback chamfer and a constant-radius Fillet can reach this configuration.

| Evidence at the original Vertex | Result |
|---|---|
| Exactly two open ends of different Edges with equal constant sections and equal convexity | Compare the successive pairs of supports along both extensions. |
| Each strip changes support on its own Edge, reaches the same two Faces in matching orientation and reaches or passes the other change | Project both inner sections onto the opposite strip. At each station both contacts must agree within their combined tolerances. |
| Exactly one such interval, a common interior section on both supports and sufficient length for both remaining pieces | Share that section, stop both paths there and discard the later extensions and their contact events. |
| Any other configuration | Keep the ordinary individual paths and their intersections. |

Walk inwards to the original pair of supports. A change can lie before the original Vertex in the Edge parameter, so a walk that stops as soon as it reaches the parameter of the Vertex can miss a whole common interval. The station is halfway between the changes in the parameter of the lower-ID Edge's strip. Projecting its two contacts onto the other strip preserves the cross section when the two parameters differ. Both original Edges keep a named piece. The order of selection has no role in the choice. The search compares the two lists of extension pieces at each paired end, with at most three projections per matching pair. Storage is linear in the number of pieces.

## A contact at the terminal station

A guide ends at a Vertex. A contact Curve can exit its support at a separate Point on a rim Edge incident to that Vertex. The exit and the guide end are determined independently. If a point crossing near the station bounds the outside interval, compare the entire intervening contact segment with the sum of the contact and Edge tolerances. The diagonal of its box bounds its extent. Within that tolerance, use the measured crossing for the Lane and retain the terminal station for the section. A return to the same Point after a longer excursion, a crossing of a remote Edge and a run along the rim do not qualify.

The same holds for the intervals between the crossings along a contact, on which the choice of its Face, of a cliff Edge and of a notch rests. Two places on a contact between which it covers no more than the sum of its own tolerance and that of the Edges crossed there are one place. An interval between them is the noise of a crossing and no part of the contact.

| Two neighbouring places on the contact | Treatment |
|---|---|
| An end of the stretch asked about, and a crossing within the tolerances of it | The crossing lies at that end. |
| Two crossings within the tolerances of each other | The first of them stands for both. |
| Farther apart | An interval of its own, on the Face or off it by its middle. |

The [boss beside the Edge of a block](../kernel/parts/bugs/round-below-a-boss-that-reaches-0-23-beyond-a-wall.test.toml) shows it: the contact crosses the Edge of the wall where the blended Edge starts. With the wall tilted by 10⁻¹⁰ mm the crossing lay 1.5 · 10⁻¹¹ mm inside the range of the Edge, and this interval was taken for a part of the contact on its Face.

## A chain that ends where the Edges go on

An Edge can continue tangentially beyond the end of its chain because the selection leaves the next Edge out: the arc at the corner of a plate, rounded without the straight Edges beside it. The Face on one side then ends at a smooth Edge, and over it the ball would only roll on along the Edge left out. The choice of the selection decides: the chain ends where its Edge ends, and no contact changes its Face there or past it.

| At the open end | End |
|---|---|
| A Face at the Vertex caps the strip, with its contacts on the Faces of the last Edge | The strip runs on to the cap. |
| No cap, and the next Edge continues tangentially and was left out | A flat end Face at the cross section of the end. |
| As before, but the end Face cannot be built | Refuse with the failure of the search for a cap, `NoCap`. |
| No cap, and the next Edge continues tangentially and was taken up, but its own check refused it: the blend does not exist along it | The chain ends at the joint, with the same flat end Face. |
| As before, but the end Face cannot be built | Refuse with the reason the next Edge was refused for. |
| No cap, and no Edge continues tangentially | Refuse, or use one of the other ends described here. |

That the search finds no cap does not say that there is none. A flat end Face in front of Faces of the Body that do close the band would be wrong, so every such Face is asked once more before it stands, apart from the search. [End Faces of a blend](blend-end-faces.md) states when it may stand and how that is told. An end that would be refused with `NoCap` is asked the same: where Faces of the Body close its band, the refusal is `WallBeyondEnd` and names one of them.

A contact that leaves its Face across the smooth Edge at the end does so on its own Curve, a rounding away from the Vertex. The crossing counts as at the end where the blended Edge covers no more from there to the Vertex than the tolerances of the Vertex and of the contact together. Taken before the end, it would leave a strip of that length on the next Face, on which no end can stand.

An Edge taken up is refused e.g. where its Faces become tangent at its far end, or where it bends more tightly than the contact points are far, so that they would run backwards along it. The flat end Face can then stand free: a chamfer on the upright inner Edge of a hollow box ends where the inner rounds of the floor begin, whose crease goes on from that Edge, and its end Face faces the floor at some height above it.

The [corner arcs of a plate](../kernel/parts/bugs/round-and-chamfer-of-a-corner-arc-without-the-edges-beside-it.test.toml) show both a round and a chamfer that end this way, and the [rim of a hole through a concave round](../kernel/parts/bugs/round-the-rim-of-a-hole-in-a-round-without-the-edges-that-go-on.test.toml) a round between two smooth Edges.

## A rim that leaves the Vertex obliquely

At the end of a chain one contact can stay on its Face while the other leaves its Face across a rim that starts at the end Vertex but falls away from the cross section: the sloping ledge under an overhang, or the sloping underside of a boss. The second contact then ends on that rim before the station of the Vertex. The wall is the Face beyond the rim.

| The wall and the rim | End |
|---|---|
| The wall is a plane that looks the way an end Face would (towards the chain of a convex blend, away from that of a concave one), and the free contact reaches its plane inside its own Face | The wall grows over the end. |
| The Face that the rim sweeps along the chord from the Vertex to the free contact, at the station of the Vertex, leans from the cross section by at most half a right angle and leaves the rim strictly inside the material (concave: strictly outside), everywhere between the Vertex and the contact on the rim | That Face closes the end. |
| Anything else: a wall turned away in the same plane, a steeper lean, both contacts on curved rims | No end Face by this construction. |

The swept Face holds everything that bounds the end: the rim, the Vertex, the chord to the free contact and that contact. Of a straight rim it is a plane, of a circle square to the chord a cylinder, otherwise an extrusion of the rim. Where the wall itself goes on along the chord, as an upright cylinder on a plate does, both lie on one Surface and become one Face. The band is cut by that Surface between the two contacts, so the cut can bow along the blend as the rim does. A curved rim is tested at the ends of four equal parts, since its lean and its opening change along it. The rim is carried together with its continuation beyond the Vertex: a round leaves a flat support tangentially, so the cut touches the chord in the free contact, and that touch has to lie inside the Surface, not on its border. Only the cut through both contacts is traced. The Surface can meet the band again elsewhere, as at the [rim of an obliquely capped disc](../kernel/parts/bugs/fillet-ending-on-both-curved-rims-of-an-obliquely-capped-disc.test.toml), whose two ends lie almost on one line.

A rim whose two Faces are tangent with opposite normals counts by what lies between them: a crack, the closing gap between a round and the wall it runs out on, is concave; a knife, material that runs out to nothing, is convex. Their curvatures across the rim tell the two apart.

A rim of the opposite convexity to the blend leaves room for the end Face on every side. At a rim of the same convexity the normal of the wall decides, compared over the width of the strip. The limit on the lean keeps an end from running along the blend instead of across it.

A contact can also reach a straight rim through the end Vertex only past the station of the Vertex: a round ends beside the corner of a plate whose edge crosses it at a slant. A flat end at the station would then stand beside that rim and leave a sliver of the support between the two.

| The contacts past the end Vertex | End |
|---|---|
| One contact leaves its Face across an Edge through the Vertex, and the wall beyond grows over the end or a flat Face can stand on that Edge, both by the table above and with its limit on the lean | The contact ends on that Edge. |
| Both contacts leave across such Edges, or neither does | The end at the cross section. |
| The Edge is curved, or a flat Face on it would lean more | The end at the cross section. |
| Another blend of the same call works on the wall beyond the Edge | The end at the cross section: that blend moves the boundary of the wall beside the Edge. |

The Edge may be smooth here, as where the plate itself is rounded: the Face beyond continues the support, and the chain has ended before the ball gets there. A smooth Edge counts by the normal of the Face beyond, as a rim of the convexity of the blend.

Four parts show the rule for outer and inner Edges, each checked against the prism it removes or adds: the [ledge](../kernel/parts/bugs/fillet-ending-below-the-overhang-over-a-sloping-ledge.test.toml) and [its hollow](../kernel/parts/bugs/chamfer-ending-above-the-floor-of-a-sloping-ledge.test.toml), the [boss](../kernel/parts/bugs/chamfer-ending-at-the-sloping-underside-of-a-boss.test.toml) and [its hollow](../kernel/parts/bugs/fillet-ending-at-the-sloping-top-of-a-recess.test.toml). Two more end on curved rims: a round on [the arc in which a plane cuts a boss](../kernel/parts/bugs/fillet-ending-on-the-arc-a-plane-cuts-from-a-boss.test.toml) and one on [the rim of a loft](../kernel/parts/bugs/fillet-ending-on-the-curved-rim-of-a-loft.test.toml).

## A straight rim along a cylindrical boss

Where one contact ends on a generator of an outward cylindrical wall and the other runs across its support, a convex round can need an oblique end Face. The tangent plane at the generator puts the whole cylinder on the material side. The free contact is straight, so when it approaches the exterior it crosses this plane once. Intersect the actual band with that plane, retaining each contact up to its own station. This uses the same bounded cut as an end across a crease.

| Free contact at the square section | End |
|---|---|
| Outside the tangent plane or within tolerance | Keep the square section. |
| On the material side, with a unique intersection on the retained contact inside its support | Cut the band with the tangent plane. |
| On the material side without such an intersection, or separated from it by another trim | No end Face by this construction. |

The rim must lie in the plane over its full retained length. A competing cap, a shared section, and a mitre keep their own boundaries.

### How far the search may cross a boss

A straight guide between planar supports ends at a cylindrical boss. One straight contact reaches the same generator as the guide end. For both convex and concave rounds, measure the clearance of the other line from the cylinder.

| Clearance at the nearest station | Bound on the extension |
| --- | --- |
| The line crosses the cylinder | Keep the full search for a cap. |
| Within the joint tolerance and nearest the axis at the same station as the guide | Keep the station of tangency as a possible end. |
| The line clears the cylinder | Stop at the station of the guide nearest the axis. |

If the nearest stations differ in the tolerance case, keep the full search. The guide Point nearest the axis is the midpoint of the chord inside the cylinder. Searching through this Point includes the near side and excludes the far wall of the boss. The [inside corner of a rib](../kernel/parts/bugs/round-an-inside-corner-up-to-a-cylindrical-boss.test.toml) reaches tangency at a radius of 0.625 mm. At 1 mm the end Face closes against the generator before the opposite wall can intervene.

## A convex rim interrupted by a cut

Two disjoint Edges of the same two Faces can end at opposite tips of a single cut. Each tip then has its own end section, and the original solid between the end sections limits the reach of each round. At larger radii those end sections can cross the cut or the two bands can meet past it. The material of the continuous round inside the original Body gives the common boundary even when part of the cut survives as a hole in the band.

| Condition | Construction |
|---|---|
| Keep Surface on two equal rounds, the restored band stays connected across the cut | Continue along the common supports. The cut may leave an indentation or a hole, or disappear entirely. |
| Keep Surface with the band still split, or the default treatment, and the separate bands close with clear support Loops | Keep both bands and any end Faces. Later features can refer to those ends. |
| An open boundary or a crossing on a support, two separate single-Edge convex chains, one equal constant circular section, a solid and one intervening two-Lane Face | Restore the rim beside the original Body, round the complete Edge and intersect the two solids. |
| Ambiguous cut, different sections, explicit overflow Edges, a protrusion, an ambiguous restored path, a further corner, multiple result Bodies or an invalid boundary | Keep the failure of the separate construction. |

A helical cut through a circular rim illustrates the distinction. When both contact Curves clear the cut, the default can still close the two rounds on cross sections through the tips. To continue the same torus across the opening, select both arcs in one Fillet and choose Keep Surface. A later Fillet on the separate cross sections depends on the default construction.

A keyway along a shaft shows the default at two walls. [A round](../kernel/parts/bugs/round-r2-of-both-rims-of-a-shaft-across-a-key.test.toml) or [a chamfer](../kernel/parts/bugs/chamfer-w2-of-both-rims-of-a-shaft-across-a-key.test.toml) that is wider than the keyway is deep passes beneath its floor on the end of the shaft. The band still ends in the planes of both walls, and what stands between them beneath the floor stays.

The cut's two Lanes must face the two different supports. The recovered Edge must join the unchanged outer Vertices, pass through both tips within their local tolerances and run outside the solid between them. The band takes the name of the selected Edge with the smaller ID, independent of selection order. The intersection must retain one band and a single solid with clear Loops and no transverse Face crossings. A successful construction replaces the original Body atomically. It costs a copy of the World, a local patch, one single-chain Fillet and one solid intersection.

## A second rim in the corner

The balls that touch both supports of an Edge shrink to nothing towards it. Where the same supports meet again near by, they shrink to nothing there as well, and between the two rims lies a narrowest place. A ball that does not fit through it rolls around both rims. Its band is a right round of the two together: every contact is tangent, the Body closes, and nothing about the band says that one of the Edges was never chosen.

| Part | The rim chosen | The second rim | Largest ball that leaves the second rim |
|---|---|---|---|
| [A shaft](../kernel/parts/fillet/second-rim/round-r0-51-of-a-mouth-of-a-bore-that-would-take-the-other-mouth.test.toml) of radius 10 with a bore of radius 2 across it, 7 from the axis | One mouth of the bore | The other mouth | 0.5, half the wall above the bore |
| [Half a cone](../kernel/parts/fillet/second-rim/round-r3-6-of-an-edge-of-half-a-cone-that-would-take-the-other-edge.test.toml) whose radius grows from 6 with a slope of 1 | One straight Edge of the cut | The other one | 3.515: beyond it no point of the ball comes through the narrow end any more |
| [A block with a nick](../kernel/parts/fillet/second-rim/round-r3-6-of-an-edge-that-would-pass-a-nick.test.toml) 2 deep across one of its Edges | The longer part of the Edge | The part beyond the nick | 2: beyond it both contacts pass the nick |

The corner of a chain is what its blend takes away from convex Edges, or fills at concave ones, and the strips of the supports bound it. **No strip on the left side of a chain may meet one on its right side in a second rim.** The strips of several chains can hang together, as those around the foot of a rib do. At each place of their common rim they belong to the chains whose blended Edges or contacts come next along it in either direction, and a rim without any, such as a whole mouth of a bore, to all of them. What lies between a left strip and a right strip of one chain decides, by the first line that applies:

| Between the two strips | Second rim |
|---|---|
| A blended Edge, of the same chain or of another one of the selection | No. |
| Two pieces of one Face, on either side of a Curve of the sheet | No. |
| An Edge that is not blended and opens like the chain | Yes. |
| An Edge that opens the other way: no ball of the blend shrinks towards it | No. |
| Faces with an Edge or a Vertex of the chain: they close the corner at its end | No. |
| Any other Face, where the normals of the supports are nearly opposite, as on the two sides of a thin wall: the middle of the normals has no direction of its own there | No. |
| Other Faces towards which the two supports part from each other, as the round back of a wedge ([a teardrop](../kernel/parts/bugs/round-of-the-tip-of-a-revolved-teardrop-wider-than-its-round-end.test.toml)): behind them the supports do not meet again in an Edge that opens like the chain | No. |
| Beside an open chain, other Faces that cross the line in which the two supports meet, as [two](../kernel/parts/fillet/second-rim/rounds-r1-to-r8-of-edges-beneath-two-slanted-cuts-the-upper-one-steeper.test.toml) or [three](../kernel/parts/fillet/second-rim/rounds-r1-to-r8-of-edges-beneath-three-slanted-cuts.test.toml) slanted cuts one after the other across the corner at the end of the Edge: they close the corner there, and so does [what stands on them](../kernel/parts/bugs/report-112328-round-through-the-inner-loop-of-a-cone.test.toml). A chamfer or a round runs along the line of its rim | No. |
| Other Faces that stand between the two supports: over every Edge from the one strip to the other, their normal is as near to the middle of the normals of both supports as those are themselves | Yes: an earlier [round](../kernel/parts/fillet/second-rim/round-r1-of-a-mouth-of-a-bore-whose-other-mouth-is-rounded.test.toml) or [chamfer](../kernel/parts/fillet/second-rim/round-r1-of-a-mouth-of-a-bore-whose-other-mouth-is-chamfered.test.toml) of such an Edge, also one with [rounds of its own rims](../kernel/parts/fillet/second-rim/round-r1-of-a-mouth-of-a-bore-whose-other-mouth-has-a-chamfer-with-rounded-rims.test.toml). |
| Other Faces that lead from the one strip to the other, such as the wall of a bore beneath the Edge: at some place their normal turns away from that middle | No. |

A blend with a second rim is refused as `TakesAnotherEdge`, with the first Edge of the chain and the second rim. The [check](../kernel/crates/operations/src/blend/second_rim.rs) runs on the imprinted supports, before anything is taken away, and so holds for every way in which a band is made. Choosing both rims is another blend, and the check does not concern it.

On a closed chain the refusal is final. A band around the chosen rim alone would lie between that rim and the band that was found, and the ball that grew from the Edge would have met it first. On an open chain a round may exist that ends before the ball turns around, as on the half cone. It is not built yet.

The check does not find a corner that takes too much without a second rim in it: a ball that does not fit through a neck between the supports cuts off what lies behind the neck even where the supports do not meet there again. Nor does it find an earlier chamfer beside an open chain that gets wider or narrower by more than a tenth of the way along it: that one counts as a cut across the corner.

## Contracts through sewing

**Sections.** At every parameter t, compare C(t) with S(P(t)), where P is the returned PCurve. On a generator the displacement is affine and its norm is largest at an endpoint. A projection to a point cannot define a Line2. On a parallel of a Surface of revolution the displacement is a + b cos t + d sin t. Its squared length is the sum of two sinusoids, one at t and one at 2t, including the constant term. Adding their range bounds covers the whole arc. If the proposed section cannot meet the tolerance, the existing intersection algorithms decide. The same distance at equal parameters measures the second Lane of a cross Curve on either a blend or a spherical corner.

**Separation.** Distance to a Surface can decrease by at most the distance travelled. Measure that motion after removing translation along a cylinder or rotation around the axis of a Surface of revolution. For a Line the transverse travel from its middle is half the transverse span. For a Circle of radius r with axis tilt α the changes in height and radial coordinate from the untilted parallel are each bounded by r sin α. Add the offset of the centre from the axis to √2 r sin α. Twice this sum bounds travel from the middle in the meridian plane. A gap at the middle greater than the tolerance plus this travel excludes the entire interval.

**Ownership.** The key of a cut identifies one place at which to count Lanes. Each physical Edge there has its own lifetime. Retain the pieces after splitting the Body and the registration table of sheet Edges through joining. After the regions have been chosen, remove each remaining temporary Edge without a Lane, even where its counterpart is already gone.

**Merging.** Ask for a section at the tolerance at which the Edge will accept it. The sum of the tolerances tells whether two objects can meet. Using that larger budget for a new Lane can stop the intersection at an approximation the Edge cannot accept, even where a fit could meet its tolerance. A replacement Lane must also fit each end Vertex. Two perpendicular displacements of 9.8 nm fit separately inside 10 nm, yet their resultant is 13.86 nm. Removing an intermediate Vertex can change which endpoints a Face has to transfer. Reconsider incomplete groups after Edge merges. Every pass that continues removes a Vertex.

**Cost.** During intersection searches the band and its space box are fixed for each piece. Store them once with the rim and cross Curves, and compute each rim Curve box once. This needs space linear in the number of pieces and rim uses. Pair enumeration remains quadratic, with the same order and box tests.

## Measurements

The [hair dryer grip](../kernel/parts/bugs/report-200322-grip-round-on-a-hair-dryer-shell.test.toml) reproduces the first round in report `2026-12-14-200322`. Its name in that file is `Fillet 2`. The two contacts on the barrel meet again on their continuations near parameters −53.42 and 52.25 at 23 mm. The parting plane closes the band near −5.65 and 5.63. With the distant meeting counted as a corner, the first piece grew to over 1,350 mm and the run on `4fd46430a` was stopped after 600 seconds. The regression sweeps 21, 22, 23 and 36 mm and checks a single valid Body with 13 Faces and strictly increasing volume. The 23 mm part also checks 31 Edges, 20 Vertices, genus zero and mass properties.

With the native test profile, one part at a time on one core, the median fillet time across five runs was 121 ms at 23 mm and 221 ms at 36 mm. On the later shell the medians were 128 and 153 ms respectively. Both versions of the grip through the first round built and passed the Body checks at all integer radii from 1 to 40 mm and twelve intermediate radii around 23 and 36 mm. Each retained one solid with the same counts and strictly increasing volume.

The five existing parts whose counters moved outside their snapshot tolerances kept their topology, area and volume. In six alternating runs on one core their median total feature time went from 190 to 189 ms. The [mitre at walls of different heights](../kernel/parts/fillet/mitre-of-rounds-reaching-the-edge-between-their-walls-at-different-heights.test.toml) took 9.2 ms against 7.8 ms with the additional wall checks.

The fillet audit gives the original cases. Of the eight inputs that hit internal errors, five now build. Both versions of the comb at 0.99999 mm report an unclosed blend and the partial round at 2.499975 mm reports a short Edge. The two successful controls keep their Body snapshots.

The [regression sweeps](../kernel/crates/testing/tests/sweeps.rs) check the approach to a full round, the bore on both sides of the limit for rolling, the comb near full contact and a round ending on an older round. In the initial two sweeps 19 internal failures in 86 samples became valid solids. The earlier 67 successes kept their Body snapshots. The extended bore sweep checks decreasing volume separately on either side of the change in contact.

On the [round ending on an older round](../kernel/parts/fillet/library-part-00280426-whose-round-ends-on-the-edge-of-an-earlier-round.test.toml), reduce the last radius from 12.7 mm in 1 nm steps through 20 nm. The four rounds still meet within the sum of their tolerances. The resulting Body keeps its nine Faces and their names. With the larger budget for the section and the smaller budget for acceptance, a tenth Face appeared at reductions of 10 through 14 nm and disappeared again at 15 nm.

For a wider comparison, take the 155 successful parts under `kernel/parts/fillet` whose last feature is an active Fillet with numeric radii and no controls or drivers. Scale every set of that feature together, holding the earlier features and all selections fixed. Compare against `b5121c166` with the full checks.

| Radius multiplier | Built | Ordinary failures | Internal errors |
|---|---:|---:|---:|
| 0.1 | 155 | 0 | 0 |
| 0.25 | 155 | 0 | 0 |
| 0.5 | 153 | 2 | 0 |
| 0.8 | 152 | 3 | 0 |
| 0.9 | 151 | 4 | 0 |
| 0.99999 | 136 | 19 | 0 |
| 0.999999 | 152 | 3 | 0 |

Of 1,085 variants at smaller radii, 1,054 built. The change to contact boundaries recovered three samples on the ring at 1, 2.5 and 5 mm. All 1,049 previously successful variants kept their Body snapshots. Four internal errors became two successful builds, one short Edge and one unclosed blend. Of the 31 failures, 15 report a short Edge and 16 fail in blend construction. These results do not establish that every smaller radius works or that the remaining failures are inevitable.

As a control in the other direction, the multipliers 1.00001 and 1.2 gave 134 and 135 successful builds respectively. The internal error on the hexagonal ring at 1.2 became a successful build. There were no internal errors in either set.

## Cost of building the parts

These measurements compare the native test-profile executables at `b5121c166` and after the changes to sections, ownership and merging. See boundary costs for the next measurement. Run `pm-testing build --jobs 1` with `RAYON_NUM_THREADS=1`, alternating the order of the two executables between pairs. Record median wall time inside the runner and median user instructions for the process. Time the phases separately with `pm-testing phases --jobs 1` and the same thread limit. Build includes opening and regenerating all features. It excludes tessellation and the separate checks of the finished Body.

| Work | Pairs | Before | After |
|---|---:|---:|---:|
| [Comb](../kernel/parts/fillet/rim-of-a-comb-of-teeth-as-wide-as-its-thickness-rounded-as-full-rounds.test.toml), build | 8 | 196.42 ms | 154.93 ms |
| Comb, user instructions | 8 | 2.250 billion | 1.802 billion |
| Comb, sewing | 8 | 146.36 ms | 103.45 ms |
| All 285 Fillet features in the 205 parts | 4 | 2.872 s | 2.810 s |
| Sewing within those Fillets | 4 | 1.324 s | 1.272 s |
| All 205 fillet parts, build | 4 | 4.690 s | 4.664 s |
| All 205 fillet parts, user instructions | 4 | 49.821 billion | 49.339 billion |

The comb takes about a fifth less time and a fifth fewer instructions. Across the whole set the difference in wall time is smaller than the variation between runs. Other features dominate some of the slowest builds. For example, in one run of the lofted handle, Hollow took 1,128 ms and the two Fillets together took 101 ms.

## Comparison with the general construction

The optional native `verify-special-cases` run in the development profile passed 977 of 979 part tests. Both remaining failures also occur on `b5121c166` with the same diagnostic and the same objects. Both parts pass the normal checks.

- On the [curvature-continuous rim](../kernel/parts/fillet/rounded-rim-by-propagation-curvature-continuous.test.toml) the cut between pieces 1 and 2 fails to converge. The check of `joined_closely` reports `Internal.Inconsistent`.
- On the [hyperbolic rim](../kernel/parts/fillet/top-rim-of-a-rounded-rectangle-rounded-with-a-hyperbola.test.toml) a sweep Surface violates the regularity precondition and reports `Internal.Unspecified`.

The exclusion uses shared cross Curves, directly or across short pieces, except where the pieces have a common open end. To verify it, the general intersection has to account for the known joint and establish whether an additional branch lies inside both pieces. This requires tracing the branch through its ends and bounding the regular domain of the sweep Surface there. The failures leave that question open.
