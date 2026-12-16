# Fillets at smaller radii

## Goal and principle

For a fixed selection, a working round should keep working as the radius decreases wherever the intended boundary can be represented at model resolution. The topology may change. Test the material that remains, including continuity of the bore or the disappearance of a flat strip, and check every resulting Body.

Follow Vertex, Edge, Face. The construction supplies the boundary. Each object must fit the geometry it actually receives within its own tolerance. A failed optimization leaves the general construction available. A radius sweep is a test of the result, never an input to the construction.

## Open points

The [hexagonal ring](../kernel/parts/fillet/library-part-00537991-whose-rounds-mitre-through-a-wall-thinner-than-their-radius.test.toml) now builds at every tenth of a millimetre from 0.1 to 14. Its narrow wall measures 5.131859 mm, leaving 0.131859 mm of flat support beside an outer round of radius 5. The oriented strip boundary preserves all 43 Faces down to a measured gap of one nanometre between the radius and half the wall thickness. The contact construction and measurements cover the change from rolling to trimming, the behaviour of the translated selection at the full wall thickness and smaller unresolved intervals around the transitions.

There is a separate size limit. Two opposed rounds on a plate of thickness h leave a strip of width h − 2r. At exactly half thickness the strip disappears. Slightly smaller radii can require an Edge shorter than the [minimum length](../kernel/crates/analysis/src/check.rs) of ten times the largest tolerance of the Edge and its Vertices. At 2.499975 mm on a 5 mm thickness the nominal width is 50 nm, below the 100 nm minimum even at the 10 nm linear resolution. A failed build there calls for an explicit decision about the intended boundary at that scale.

## Contracts through sewing

**Sections.** At every parameter t, compare C(t) with S(P(t)), where P is the returned PCurve. On a generator the displacement is affine and its norm is largest at an endpoint. A projection to a point cannot define a Line2. On a parallel of a Surface of revolution the displacement is a + b cos t + d sin t. Its squared length is the sum of two sinusoids, one at t and one at 2t, including the constant term. Adding their range bounds covers the whole arc. If the proposed section cannot meet the tolerance, the existing intersection algorithms decide. The same distance at equal parameters measures the second Lane of a cross Curve on either a blend or a spherical corner.

**Separation.** Distance to a Surface can decrease by at most the distance travelled. Measure that motion after removing translation along a cylinder or rotation around the axis of a Surface of revolution. For a Line the transverse travel from its middle is half the transverse span. For a Circle of radius r with axis tilt α the changes in height and radial coordinate from the untilted parallel are each bounded by r sin α. Add the offset of the centre from the axis to √2 r sin α. Twice this sum bounds travel from the middle in the meridian plane. A gap at the middle greater than the tolerance plus this travel excludes the entire interval.

**Ownership.** The key of a cut identifies one place at which to count Lanes. Each physical Edge there has its own lifetime. Retain the pieces after splitting the Body and the registration table of sheet Edges through joining. After the regions have been chosen, remove each remaining temporary Edge without a Lane, even where its counterpart is already gone.

**Merging.** Ask for a section at the tolerance at which the Edge will accept it. The sum of the tolerances tells whether two objects can meet. Using that larger budget for a new Lane can stop the intersection at an approximation the Edge cannot accept, even where a fit could meet its tolerance. A replacement Lane must also fit each end Vertex. Two perpendicular displacements of 9.8 nm fit separately inside 10 nm, yet their resultant is 13.86 nm. Removing an intermediate Vertex can change which endpoints a Face has to transfer. Reconsider incomplete groups after Edge merges. Every pass that continues removes a Vertex.

**Cost.** During intersection searches the band and its space box are fixed for each piece. Store them once with the rim and cross Curves, and compute each rim Curve box once. This needs space linear in the number of pieces and rim uses. Pair enumeration remains quadratic, with the same order and box tests.

## Measurements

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
