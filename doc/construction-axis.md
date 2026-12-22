# Construction axis

This document specifies what the feature Construction Axis (`AxisFeature`) does: a line as an object of its own with a name (Axis 1), about which features turn and along which they run as about a base axis, a straight edge or the axis of a cylinder. The model is the feature `axis` of the earlier application ([fwpart-compatibility.md](fwpart-compatibility.md)). Like the construction plane and the construction point ([construction-point.md](construction-point.md)), the axis does not change the World. How the code is documented is in [writing-docs.md](writing-docs.md).

Status: rule and cases written, not built. Decided without the user, to be confirmed (listed in [fwpart-compatibility.md](fwpart-compatibility.md) under "Decided while building without the user, to be confirmed").

## Goal

A user makes an axis once and uses it wherever an axis or a direction is chosen: a Circular Pattern about it, a Revolve about it, a Plane at an angle about it or normal to it, a Transform about or along it, a mate to it. The earlier application had such a feature (`axis`): the old part `js-throttle-pinion` patterns its teeth about the axis of the cylindrical face of its root, and the assembly of the joystick holds that part. Until now the translation stopped there (`Unsupported("the feature type axis")`).

## Principle

**A construction axis is a line of the World with the name of its feature.** It lives in the state beside the construction planes and points (`State::axes`, `Located::Axis`, `EntityKind::Axis`) and is chosen wherever an axis or a direction is chosen (`AxisChoice::KINDS`): it gives its line by the one rule of `AxisChoice::chosen`, as a base axis does. So every feature that takes an axis takes it without code of its own: a Revolve, a Linear and a Circular Pattern, a Plane at an angle about a line or normal to it, a Transform along a direction or about an axis, an Extrude along a direction, and a mate takes it as a line. Like a plane it is unbounded, has no box and no topology and is not consumed.

The line has a place and a sense. The place is the point of the line nearest to the origin of the world, as the origin of the frame of a construction plane is the foot of the origin of the world on it: it depends on the line alone, not on how the axis was made. The sense is the direction the definition gives (below); a feature that turns about the axis turns right-handed about it, and each such feature has its own switch to turn the other way, as it has for a base axis. The axis itself has no switch: a second one would do what the switch of the feature does.

How it is made is given by its definition (`AxisDefinition`); the same object, a line with a name, results from all of them.

| Definition | Inputs | The line | Its sense |
|---|---|---|---|
| `Along` | one object (`AxisChoice`): a base axis, a straight edge or line of a sketch, a circular edge, circle or arc of a sketch, a face of revolution (cylinder, cone, torus), another construction axis, a dimension of a sketch | the line the object gives (`AxisChoice::chosen`): the line of a straight curve, the axis of a circle or of a face of revolution | that of the line the object gives: along rising parameter, the normal of the circle, the axis of the surface |
| `PlanesMeet` | two planes (`PlaneChoice`): base planes, construction planes, planar faces | where the planes meet | n₁ × n₂, the normals of the first and the second plane |
| `ThroughPoints` | two points (`PointChoice`): the origin, vertices, points of sketches, construction points, points of construction curves | through both | from the first to the second |
| `NormalToPlane` | a point and a plane | through the point, perpendicular to the plane | the normal of the plane (out of the material for a face) |

The row `Along` covers a straight line and the axis of a surface of revolution, because both are what `AxisChoice` already takes; a planar face, a construction plane and a sketch give only a normal there, no line, and are not taken as the object of `Along`. A dimension gives the line `AxisChoice` gives it ([pattern.md](pattern.md), section 13).

The line of two planes is computed where the Plane in the middle of two crossing planes computes it (`ChosenPlane::meeting`, which `ChosenPlane::between` uses): crossing planes meet in the line through the point (m × a · d + a × n · e) / |a|² along a = n × m, n and m the normals and d, e the distances of the planes from the origin; that point is the foot of the origin on the line. Planes are parallel where their normals are parallel over `PLANE_EXTENT` within the linear resolution, the test of the plane in the middle.

## Cases and errors

| Case | Result |
|---|---|
| `Along`: the object gives a line | that line |
| `Along`: the object gives only a normal (a planar face, a construction plane, a sketch) or nothing (an ellipse, a free form, a sphere) | `ParameterError::NoAxisLine`, naming the object |
| `PlanesMeet`: the planes cross | their line |
| `PlanesMeet`: the planes are parallel, either way | `ParameterError::AxisUndetermined` |
| `ThroughPoints`: the points lie apart by more than the linear resolution | the line through them |
| `ThroughPoints`: the points coincide within the linear resolution | `ParameterError::AxisUndetermined` |
| `NormalToPlane` | the line through the point along the normal |
| a reference does not resolve or is of a kind its place does not take | `FeatureError::Reference` |

## What it gives other features

| Feature | Takes the axis as |
|---|---|
| Revolve | the axis it turns about |
| Linear Pattern, Circular Pattern | a direction, an axis |
| Plane at an angle, Plane normal to a line | the line |
| Transform: along a direction, rotate | the direction, the axis |
| Extrude along a direction | the direction |
| Construction Axis `Along` | the line: an axis along another axis |
| a mate of an assembly | a line element of the part (`MateElement`) |

A sketch does not take an axis (no Convert, no dimension to it), as it takes no construction plane but as the plane it lies on.

## Protocol, file, UI

- Protocol: `FeatureSpec::Axis { definition }`, `AxisDefinition` with the four definitions, its inputs as the choices of the protocol (`AxisChoice`, `PlaneChoice`, `PointChoice`); the model view carries the axes as `AxisDisplay` (name, the point of the line nearest to the origin, the unit direction), always complete like the planes and points.
- File: `FeatureSpec::Axis` with the references of the file, `KindFile::Axis` for references to it.
- UI: the feature Construction Axis with the choice of the definition and a selection field per input; the axes are drawn as dashed lines through the model, of the length the planes are drawn with, and picked as `axis` wherever an axis or a direction is picked; hiding and showing as with the plane.
- Translator: the old `axis` with one reference (`refs`: an axis of the world, a line of a sketch, an Edge, a face, or another axis) is `Along` of that object; with two references it is `PlanesMeet` of the two planes, in the order that gives the old sense (pa.z × pb.z of the old planes). An old reference to the axis (`{"kind": "feature", "id"}` where an axis is taken) takes the construction Axis. Where the translator does not know whether the line of the kernel runs the way the old one ran (an Edge and a face of revolution: the earlier kernel took the axis of its own surface, whose sense the file does not hold), the translation takes the axis only where the feature that uses it builds the same either way: a Circular Pattern whose instances are the same set about either sense, and a Plane, which is checked against the plane the earlier code base located.

## Open points

- A point on a face that is not planar: `NormalToPlane` takes planes and planar faces; added when a part needs it.
- An axis as a seed of a pattern and as an object of a Transform ([pattern.md](pattern.md), section 14; [transform.md](transform.md), section 7): planes and points are patterned and moved, axes not yet.
- The planes and axes of an assembly.
