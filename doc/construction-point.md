# Construction point

This document specifies what the feature Construction Point (`PointFeature`) does: a point as an object of its own with a name (ConstructionPoint 1), through which construction planes pass as through a vertex or a point of a sketch. The model is the operation `cPoint` of CADFS ([library-goal.md](library-goal.md)); like the construction plane (`PlaneFeature`), the point does not change the World.

## Goal

21 parts of the 10,000 fail first at `Unsupported cPoint`. Their programs write `cPoint(context, id + "F4", {"entities" : qUnion([Q0]), "parameter" : 0.5})` with an edge or an entity of a sketch as Q0 and then use the point as `qCreatedBy(id + "F4", VERTEX)`: as one of the points of a plane through three points, of a plane parallel to a plane through a point, of a plane perpendicular to a line through a point, and as the point of a translation (`transformLine`).

## Principle

A construction point is a point of the World with the name of its feature. It lives in the state next to the construction planes (`State::points`, `Located::Point`, `EntityKind::Point`) and can be selected wherever a point is selected (`PointChoice::KINDS`); whatever resolves it takes its location via `State::point_of`, like that of a vertex. It has no topology, no box other than its point, and is not consumed.

How it is created is given by its definition (`PointDefinition`). The library's programs use exactly one:

| Definition | Inputs | Point |
|---|---|---|
| `OnCurve` | curve (edge or entity of a sketch), share s ∈ [0, 1] | the point up to which the arc length of the curve from its start is s · L (L its whole length) |

The share measures length, not the parameter of the curve: the point at 0.5 is the middle of the curve by its length; on a line and a circular arc it is the same as the one by parameter, on an ellipse, a NURBS and an intersection curve it is a different one. CADFS evaluates an edge at a parameter by its arc length; length is moreover the only measure that does not depend on the representation of the curve (the same arc as a NURBS would otherwise have a different middle). All 21 programs use 0.5 on lines, circular arcs and intersection curves; the built parts with intersection curves (00808203, 00943231) agree with the reference.

The start is the start of the edge in its direction, or the start of the entity. At 0.5 the direction does not matter.

Converting the share into the parameter is a method of the curve, `Curve::at_length_share`: the root of s(t) − share · L with the speed |C′| as derivative (`Roots::find_in`), accurate to the linear resolution of the length. Line and circle, whose parameter is proportional to arc length, have the closed form t0 + share · (t1 − t0); it is the special case and is tested against the search.

## Cases and errors

| Case | Result |
|---|---|
| share below 0, above 1 or not a number | `ParameterError::ShareOutOfRange` |
| reference does not resolve or is not an edge or entity | `FeatureError::Reference` |
| entity without a curve (point of a sketch) | `ParameterError::NoCurve` |
| length of the curve does not converge | `ParameterError::LengthUnmeasured` |

## Protocol, file, UI

- Protocol: `FeatureSpec::Point { definition }`, `PointDefinition::OnCurve { curve, share }`; the Model View carries the points as `PointDisplay` (name, location), always complete like the planes.
- File: `FeatureFile::Point` with `hidden`, `KindFile::Point` for references to it.
- UI: the feature Construction Point with a selection of the curve and the share; the points are drawn as points in the 3D view and selected as `point` wherever a point is selected; hiding and showing as with the plane.
- Translator: `cPoint` with `entities` (one curve) and `parameter`; any other key is `Unsupported`. `qCreatedBy(id + "F4", VERTEX)` of a `cPoint` names the point.

## Open points

- Further definitions (at a vertex, center of a circle, intersection of two curves, projection onto a face) are added when a program needs them.
- A point as the source of a derivation into a sketch (Convert) and as the target of an `UpTo` of a pattern is not connected; both take vertices and points of sketches today.
- After the build, 10 of the 21 parts fail for other reasons (see History).

## History

- 11-22: 21 parts `Unsupported cPoint` → 11 correct; the rest fail elsewhere: queries (`CAP_VERTEX`, `CAP_EDGE` of a sweep, an intersection edge made of several edges, a direction made of several entities), `loft spine`, Extrude `EndPlaneNotAhead`, Fillet `NoCap`, Loft `Folds`, a wrong number of bodies and a timeout.
