# Conic fillet

## Goal

Next to the circular cross section, the fillet gets the conic cross section of CADFS (`FilletCrossSection.CONIC` with `rho`), as a feature of the kernel with file, protocol and UI, not as an emulation in the translator. In the library, 26 parts fail on this alone (status `01705077`, [library-goal.md](library-goal.md)).

## Principle

A conic cross section is the circular cross section with a different arc: ball, contact points and contact curves are those of the fillet with the same radius r; only the curve between the contact points is a conic instead of the circular arc.

- **Contacts:** The ball of radius r rolls as for the circle; its foot points L and R on the supports are the contact points.
- **Curve:** the rational quadratic Bézier curve with the control points L, P1, R and the weights 1, w, 1. P1 is the intersection point of the tangents of the supports in the plane of the cross section, which are the tangents of the circle at L and R: P1 = C + (L + R − 2C) / (1 + cos 2α) with cos 2α = (L − C) · (R − C) / r² and C the center of the ball. So the conic is tangent to the supports at L and R (G1, smooth edges as for the circle).
- **rho:** The shoulder point (the point at t = 1/2, on the axis of symmetry of the isosceles triangle L, P1, R) lies at M + rho · (P1 − M), M the midpoint of L and R. This gives w = rho / (1 − rho): rho < 1/2 an ellipse, rho = 1/2 a parabola, rho > 1/2 a hyperbola. The circular arc itself is the case w = cos α; at a right-angled edge rho = √2 − 1 ≈ 0.414.
- **Evidence:** Part 00115252 (U-profile, 2500 mm long, concave edges, r = 10, rho = 0.5): the kernel with circular cross section builds 23,967 mm³ more than the reference, 4.79 mm² per cross section. Circle minus parabola between the same contact points: r²(1 − π/4) − r²/6 = 21.46 − 16.67 = 4.79 mm².
- **Cross parameter:** The place v on the cross section is linear in the parameter t of the Bézier curve, v = (t − 1/2) · |R − L|: the contact points at ±|R − L| / 2, as for the cross section of a chamfer that folds; on the procedural surface v = 2t − 1, the contact points at ±1 at every place, as for a procedural chamfer. Beyond the contact points the surface continues as the same conic, on each side by at most half the parameter of the band (one width of the band for the parabola), as one rational quadratic curve over the whole reach (a curve of degree 2 has no inner knots, the kernel requires C2): only as far as each of its weights keeps half of its value on the band. For the hyperbola the end weights fall (toward the asymptote), for the ellipse the middle one (toward the half turn, from which on it would become negative); a flat ellipse (rho = 0.15) therefore reaches only about 5% of its parameter beyond the contact points.

## Cases

| Case | What the kernel does | Follows from |
|---|---|---|
| edge and supports keep their shape along a straight line | extrusion of the conic along the edge, exact | folding as for the circle (cylinder) |
| ... about an axis | sweep of the conic along the circle of the edge, exact (surface of revolution) | folding as for the circle (torus) |
| reach beyond the contact points would come close to the axis | the reach ends before (every control point of the curve farther than `ON_AXIS` from the axis) | the surface of revolution of the conic is not regular at the axis |
| the band itself (contact points and apex) lies at the axis or beyond | not folded: the procedural surface | likewise |
| change of support across a smooth edge, older round rebuilt | the blend there is procedural | the edge does not lie on the new support, folding knows only edges on their supports |
| edge or support without symmetry (procedural) | the procedural surface of the conic: the same rational quadratic in the frame of the middle of the contact points, half the chord and the apex, fitted along the edge ([fillet-profiles.md](fillet-profiles.md), stage 4) | a conic of one rho is one curve in the frame of its triangle, whatever the angle between the supports |
| rho varies along an edge without symmetry | `Unsupported.Surface` | the shape of the conic in its frame changes along the edge: no profile ([fillet-profiles.md](fillet-profiles.md), stage 4) |
| tangents almost parallel (edge with almost no opening) | `TooBig` (no cross section) | P1 not decided: rotating a support by the angular resolution moves P1 by more than the linear resolution |
| corner of three or more conic fillets | `Unsupported.Vertex` | a sphere exists only for the circle, the corner patch is missing |
| corner of two fillets, end of a chain, cap | as for the circle and the chamfer: the surfaces intersect each other or the cap | sewing in, which does not know the kind of cross section |
| cliff edge (ball rolls along an edge) | as for the chamfer: notch instead of cliff | without a tangent at an edge the conic has no control points there |
| runout (supports become tangent) | as for the circle where one contact curve meets the edge; one [closing row](fillet-curvature.md#the-closing-row) into the point where both meet in one, for a constant rho; `Unsupported.RunOut` for a varying one | the conic keeps its shape in the frame of L, P1, R while the three come together ([fillet-profiles.md](fillet-profiles.md#6-the-section-where-the-blend-runs-out)); where they coincide the band closes in a pole |

What the operation asks about the cross section, the cross section answers itself: `is_ball_arc` is false (no cliff, no sphere at the corner), `shrinks_where_tangent` is true (a runout), `is_chord` is false (no corner of the chamfer), `contacts_tangential` is true (smooth edges, second-order contact with the radius of curvature of the conic at the contact).

Where the operation asks for a region of the surface, it converts it into the parameters of the surface via the mapping of the places (`Blended::surface_region`, `Blended::ends_within`): for extrusion and sweep of the conic, u of the surface runs across and v along the edge, unlike the procedural surface. The region of a band stays within the region the cross section holds (`Blended::section_range`), so for the conic within its reach.

## Open

- The procedural surface for conic cross sections of a constant rho (edges without symmetry, free-form surfaces as supports, change of support) is built: the profile of the conic in the frame of its fitted vectors ([fillet-profiles.md](fillet-profiles.md), stage 4); the library parts 00263318, 00542344, 00703026 are not measured with it yet. A conic whose rho varies along such an edge has no profile and stays `Unsupported.Surface`. The question the operation asked as `rolls_a_ball` is now two, `is_ball_arc` (the cliff edge, the sphere corner) and `shrinks_where_tangent` (the run-out) ([fillet-profiles.md](fillet-profiles.md), Principle 4); the conic answers no to the first and yes to the second.
- The band of a conic does not close in a point where the Faces are tangent (`Unsupported.RunOut`). The [closing row](fillet-curvature.md#the-closing-row) of the curvature-continuous band can be formed for the three fitted Curves M, X and Y in the same way: X falls with the angle between the walls, Y with its square. What is missing is the Surface they span, which is computed from the Curves and knows no pole. It needs:
  - an end of the domain that is a pole, where all v name one point,
  - the limit of the normal there,
  - a regularity proof that takes the zero of the width out of the normal before it bounds the rest,
  - patches and a tessellation that end in the point,
  - the export to STEP, which writes the band as a net with a collapsed side.
- The corner patch for three conic fillets at a corner: 00291226, 00980192.
- Rho as a course along the run ([fillet-variable.md](fillet-variable.md)): the feature takes control values of the rho, and a constant piece folds as here or is procedural; a piece whose radius varies is procedural, one whose rho varies fails with `Unsupported.Surface` (its conic has no profile).
- The STEP reader now reads the conic surfaces of the reference as rings of strips ([spline-kinks.md](spline-kinks.md)): 00119756, 00264719, 00388616, 00576130 are correct; 00545102 and 00829924 are built, their volume deviates by 3.5% and 5%.

## History

- 11-22: conic cross section folded (extrusion and sweep); of the 26 parts of the library 10 are correct (00023477, 00113712, 00115252, 00185661, 00297012, 00403316, 00609305, 00653597, 00682162, 00785149). The reach was at first additionally limited to one width of the band; that stopped the hyperbola of 00403316 before its intersection, the limit has been dropped.
