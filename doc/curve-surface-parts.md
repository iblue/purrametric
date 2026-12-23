# The parts of the band of a curve on a surface

**Status: signed off by the coordinator on 2026-12-07 for the SubD goal; built.** A curve against a surface over its range gives points and sections. This document names the one rule by which a stretch where the curve is within the tolerance of the surface becomes a point or a section, with the table of its cases, and shows that what the kernel does today follows from it. It extends the rule of the design notes section 9.2 (the band in one dimension) to a surface that ends: a Face on a NURBS patch is bounded by the rim of its parameter range, and a curve that lies on it over part of its range leaves it there.

## Occasion

A SubD solid whose bottom is flat in the middle has there four Faces (one per cell round the Vertex at its middle), each a bicubic NURBS patch that is planar in the middle. A cylinder whose cap lies in that bottom across the four Faces (the cap circle meets each Face in a quarter) united with the solid or cut from it failed: `Parameter.NothingMerged` and `Operation.Boolean.NotManifold`. The circle against each patch gave one point (a touch in the middle of its quarter) and no section, so the cap and the Faces of the bottom were not found lying on each other, and the Boolean joined nothing. With the cap inside one Face it worked: there the whole circle lies on the patch, and a curve that lies on the surface over its whole range was always a section. [subd-interop.md](subd-interop.md) has the case.

## Principle

A curve lies on a surface where it is within the tolerance τ of it. Over the range of the curve these places form the **band**, which falls into **parts**, its maximal intervals. **One question decides each part: what the curve does against the surface inside it.** How the part ends bounds the result and decides nothing.

- The **surface** of a part is the surface over its range `uv`: for a Face on a NURBS or a procedural surface its patch with its rim; for a plane, a cylinder, a cone, a sphere and a torus the whole surface, which has no rim. The distance of a point from a surface with a rim, beyond the rim, is its distance from the rim: the foot of the point is held on the rim.
- An **end of a part** is a border, where the distance reaches τ, on a side of the surface or beyond the rim (the foot held on the rim, no side); the seam of a closed curve, where the part goes on at the other end of the range; the end of a run, where a way of the search certified the curve farther than τ from the surface beyond it; or the end of the range of an open curve.
- A place **faces** the surface where its foot is not held on the rim. Where it is held, the distance is that from the rim and the curve bends against nothing.

## The rule

**A part of the band is a section where the curve lies on the surface over it, and otherwise points, by what the curve does inside it:**

| What the curve does inside the part | How it is told (the probes; the closed forms and the band prove the same by enclosures and formulas) | Result |
|---|---|---|
| it **crosses** the surface | the borders that have a side lie on different sides | points: the piercings; points closer than their zone, a shallow cut, one touch where the curve comes closest |
| it **runs through** the band | at every place that faces the surface the rate of the signed distance leads one way, by more than the accuracy of the distance over the part | the points as found: a piercing at the zero, or at the end |
| it **bends against** the surface | at every place that faces the surface the normal curvatures of curve and surface differ, with one sign, by more than the accuracy of the distance over the part | one point of contact `Tangential` at the extremum |
| it **lies on** the surface | anywhere else: at some place the curve runs along the surface to the first and the second order | one **section from border to border**, its curve in the parameter plane fitted |
| it **passes the rim** without facing the surface | every place of the part is held on the rim | one point `Tangential` at the nearest approach: the touch of the rim, which the question of the boundary of the Face answers |
| it faces the surface **over no more than the tolerance** | the places that face it span a stretch not longer than τ | a point: the zone of the crossing or touch, not a section |
| the part **covers the whole range** | the start values all lie within τ | the question of the whole range: the curve lies within τ of the whole surface (not clipped to `uv`) at every start value, a section over the range |

The ends decide the extent of a section and nothing else:

| End | Where the section ends |
|---|---|
| border on a side | where the distance reaches τ |
| border beyond the rim | where the curve has left the rim by τ, at most τ over the sine of the angle between the curve and the rim beyond it; the Faces cut the section at their loops, so the stretch beyond the rim lies in the zone of the Edge there and is no end of its own |
| end of a run | at that end; the curve beyond it stays farther than τ |
| seam of a closed curve | the part goes on at the other end of the range; as an interval of the range, a section on each side of the seam |
| end of the range of an open curve | **not decided here:** the part keeps its point (see below) |

A section is not a point because its end lies at the rim: its ends are places where the curve meets the boundary of the Face. In the arrangement of a Boolean the ends of a section are events, and the events of the Edge against the Edges of the Face at the same place join them.

### Following the foot of a Curve

To fit a PCurve, the kernel finds parameters of each sample starting from the preceding foot or an interpolation between feet. Near a change of speed in a Loft section the squared distance can have another stationary point, including one on the continuation. A small gradient alone cannot distinguish it from the point on the section.

| Result of the local projection or its fallback on the held region | Choice |
|---|---|
| The residual is within the projection target, or the solve came at least as close as the starting point within that accuracy | Keep the foot. |
| The result is farther away than the starting point and the tangent prediction is unresolved or its local solve fails | Keep the foot. |
| Both results are available | Use the second foot in the nearest turn only if it reduces the spatial residual by more than the projection target. A tie keeps the first result. |

The prediction projects the displacement onto the tangent plane and converts its unit direction into rates of the Surface parameters, then scales by the tangential length. Checking the result costs one Surface evaluation and checking the starting point costs another only when the first residual exceeds the projection target. A second local solve needs one set of first derivatives for the prediction. Storage per model object is unchanged.

### When a line of contact ends between opposite rims

A round can touch its mirror along a Curve that crosses several Faces. Two successive pieces on opposite sides of the mirror plane may share only the endpoint. The stationary point of the distance can slide along the common tangent onto a continuation of either Surface. Use the already observed boundary point to locate the contact.

For one flat eigenvalue of the relative second fundamental form, let w be the second order reach across the line of contact. The test considers boundary events within w in space and at the corresponding places on both Surfaces. At the event the two feet must meet, the normals must be parallel within the linear tolerance over w, and the same separation into flat and curved directions must hold. At a bounded rim take the normal to the rim in the tangent plane, oriented into the range. A parameter derivative alone can be skew to the rim.

| Geometry at the candidate | Result |
|---|---|
| An established contact Curve covers the candidate | Keep the Curve and its branch ends. |
| Each direction of the flat axis points into one range and out of the other, perpendicular to both rims within tolerance over w, with a single boundary event and no incident branch | Return that event as a single point of tangency. Multiple observations use the smallest gap between feet, then coordinate order. |
| Both pieces extend in the same direction, a rim is missing, distinct events compete, or a branch still needs an end | Leave the tangency unresolved for the enclosing intersection search. |

The endpoint test scans the supplied events only after the Curve search has failed to explain a flat candidate. It uses constant extra storage and evaluates second derivatives only near the candidate. A plane tangent to a cylinder along a generator exercises both choices of range. The mirror cases check the resulting solid through the stops of successive rounds.

## What exists, as cases of the rule

- **The whole range lying on a surface** is a part that covers the range. Closed forms (a line or a conic in a plane, a line along a cylinder, a circle about an axis, a section the curve already carries), the band (a part lying over the whole range) and the probes (every start value within τ of the whole surface, then the fit) all give the section over the range.
- **A curve that crosses an analytic surface** is a part whose borders lie on different sides: the piercings of the closed forms; at a flat angle a chain of piercings within τ is one touch, as the closed forms decide a conic that is not parallel to the plane (it cuts less deeply than τ: it touches once where it comes closest).
- **A curve that touches** (a line tangent to a cylinder, a circle tangent to a sphere) is a part with borders on one side over which the normal curvatures differ: one `Tangential` point, in the closed forms by depth, in the band by the sign of g″ (over the part but for at most two widths of the search in total, below which nothing is resolved: a span of a fitted curve that short has the error of its fit as its second derivative), in the probes by the curvature at the places.
- **A curve that lies on a surface over a part of its range and leaves it on both sides** (a conic over a plane within τ over an arc, a line of a loft along a ruling) is a part with borders on one side that is not curved: a section from border to border (the situation `Part` of the matrix of the tolerance model).
- **A curve that ends within the band** (the end of its range inside the band) is the part that runs to the end of the range: the rule at an end is that of the band (a crossing at the zero where the distance changes its sign over the part, a touch or a lying part where the part holds an extremum of the distance, otherwise a crossing at the end). The band decides it for the curves with Taylor pieces against the surfaces with a signed distance, and every closed form of a line or a conic against such a surface follows it (`Job::with_ends` in `curve_surface/monotone.rs`, tested against the band for every position of every closed form in `every_closed_form_decides_the_ends_of_its_range_as_the_band`). Not yet the probes (the design notes, deviation 5d of section 9.2): there **a part that reaches the end of the range of an open curve keeps its point**, as before; nor a range that lies within the band as a whole, which the closed forms decide as before (step 2 of 5d). Aligning it changes what twelve part tests of fillets and sweeps compute (lines of lofts along a loft face, contact curves ending on the rim of a support), and what the consumers of the sections (the sewing of blends, the knit of sheets) make of a part of an Edge lying on a Face needs the measurement the decision of the coordinator asks for first.
- **A curve on a surface with a rim**, which this document adds: the part ends beyond the rim, and is decided by the same question. A circle across the rim of a flat patch lies on it over the arc inside: a section from rim to rim, where it was one touch in the middle of the arc.
- **A range no longer than τ** is a part that covers the range and faces the surface over no more than τ: a point, not a section, whatever the curve does over it. A range of no width (t0 = t1, which the precondition allows) is the single place at its parameter: a point where it lies within τ of the surface, otherwise nothing, as the same curve over a range about the place gives. The probes ask the question of the whole range only for a range longer than τ (`Job::decided`; before, only the check of a surface the probes take over the whole curve asked it, `Job::check_whole`, and `Job::lying_on` fitted a section of no length); with nothing left out the spans are one run, also the single place of a range of no width, which has no span (`Job::probed_runs`, where an empty list of runs was indexed); and the way on patches does not apply where the range has no span but slivers, which no piece of the curve covers (`Job::curve_pieces`). Found by the random layout 2/4: the sharp end of an unblend asked for the curve of an Edge beyond its Vertex over a reach of no length, and the general way aborted on the index.

## What changed in the code

The probes (`Job::parts_of_touches` in `curve_surface.rs`) decided a part only where it had two borders on one side and no foot held on the rim; every other part kept its touch. Now:

- a **border beyond the rim** is a border: it has no side, and the borders that have one are compared (a part with one border beside the rim and one on a side is not a crossing for that reason);
- the places a part is decided at are those that **face** the surface (the feet not held on the rim); a part with none keeps its point;
- a **seam of a closed curve** (a ring Edge) ends no part, and the **end of a run** left out by the way on patches is a border;
- a part is decided by the rule above in one place: curved, runs through, shorter than the tolerance or not, section; the order of the tests changes no result, since each is a reason for a point.

The rule at the end of the range of an open curve and the whole range stay as they were.

## Tests

- `curve_surface/place_tests.rs`: a NURBS segment over a range of no width against a plane and a flat NURBS patch, where it pierces them (against the same segment over a range about the place), away from them, and lying on them; and lying on the patch over half the tolerance, a touch as over no width.

- `curve_surface/parts_tests.rs`: a circle and a line across the rim of flat patches (bilinear and bicubic), beside the patch within τ, across two and four patches with the seam of the circle in one of them and on a rim, a crossing near the rim, a curve passing a corner, a part at the end of an open range (keeps its point), the whole range, and the predicates of the rule.
- `boolean_tests.rs`: a cylinder whose cap lies across two coplanar Faces of the bottom of a box (the analytic counterpart), united and cut, with the circle centred on the Edge, beside it and with its seam in a Face.
- Part tests `subd/interop/boolean/pebble-{united-with,cut-by}-a-cylinder-across-its-flat-bottom`, and the same with `-beside-its-middle` (the circle centred at (0.5, 0.3), its start inside one Face), and the volume test of `subd_interop.rs`: V(pebble) ± V(cylinder) within 10⁻⁶.

## Measured

Against `subd/integration` (851 part and SSI tests, debug build): no outcome, topology, name or body changes besides the two new part tests. Three tests of fillets of lofts (`bugs/report-181653-…`, `bugs/report-181707-…`, `bugs/round-whose-ball-leaves-a-cliff-edge-…`) have sections where they had points (a contact curve lying on a loft over a stretch and leaving through its rim); their results and counters are unchanged within the tolerances of the runner. A first version that let every end of the range end a part changed the outcome of two tests (`Knit.ToleranceExceeded`, `IntersectionFailed.NotConverged`) and raised the counters of ten by more than 60 %; the rule at the end of the range of an open curve is therefore not built here.

## Cost

A part that was a touch and now is a section costs what any section costs: two root searches for its borders, a probe at each and the fit of its curve in the parameter plane. A part that stays a point costs the same as before, or less: its bracket is found, its curvature asked and its borders sought only where the first questions do not decide.
