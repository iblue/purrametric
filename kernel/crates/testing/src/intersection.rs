//! The tests of intersections: two faces intersected in isolation, the second kind of test of the suite besides the
//! part tests. The intersection of two surfaces is the core of the kernel and of every boolean and blend; a part test
//! measures it only together with everything else a feature does. A test here measures one call of
//! [`FaceAlgorithmsFaceRef::intersect`] between two sheets: deterministically by the counters, and by the time where
//! the run checks times in a release build, against the budget of the test (see [`crate::Budget`]).
//!
//! A test `ssi/torus-touching-a-plane` consists of two files below the directory of the parts:
//!
//! - `ssi/torus-touching-a-plane.ssi.toml`, written by hand:
//!
//!   ```text
//!   description = "Why the case matters, and why its result has the pieces and points it has."
//!   through = [[0.0, 0.0, 6.0]]           # points every piece through which is split there, optional
//!   touching = [0]                        # indices into `through` where the surfaces touch, optional
//!
//!   [[known]]                             # branches known to the caller, taken over, optional
//!   curve = { type = "line", origin = [0.0, 0.0, 6.0], direction = [0.0, 1.0, 0.0] }   # a curve, see below
//!   pcurve_a = { type = "line", origin = [0.0, 0.5], direction = [1.0, 0.0] }          # line or nurbs in (u, v)
//!   pcurve_b = { type = "line", origin = [0.5, 0.0], direction = [0.0, 1.0] }          # over the same parameter
//!   range = [0.0, 1.0]
//!   ends = [0, 1]                         # indices into `through`; without, a closed branch
//!   contact = "tangential"                # or "transversal", the default
//!   deviation = 0.0                       # optional
//!
//!   [a]                                   # the first face, a sheet of one face
//!   facing = "outward"                    # or "inward": the normal of the face against that of the surface
//!   polygon = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]   # the outer loop in (u, v), counterclockwise
//!   holes = []                            # further loops in (u, v), clockwise, optional
//!   [a.surface]
//!   type = "torus"                        # plane, cylinder, cone, sphere, torus: a frame and the sizes
//!   origin = [0.0, 0.0, 0.0]
//!   axis = [0.0, 0.0, 1.0]                # the z axis of the frame
//!   x = [1.0, 0.0, 0.0]                   # the hint for its x axis, optional (the x axis of the world, or its y
//!   major = 5.0                           # axis where the frame's axis is parallel to it)
//!   minor = 1.0
//!
//!   [b]                                   # the second face, the same way
//!   # type = "nurbs": degree = [3, 3], u_knots, v_knots (complete, clamped), points (rows of constant u, each a
//!   #   list of points along v), weights (the same shape, optional: not rational), periodic = [false, true]
//!   #   (optional, both false by default: a periodic direction gives one period of knots k_0 … k_N and N points)
//!   # type = "blend": range = [t0, t1] of the edge; radius = r, or [r0, r1] growing linearly along the arc length
//!   #   of the edge; [b.surface.left] and [b.surface.right] with side = "negative" or "positive" (where the centre
//!   #   lies against the normal of the support) and surface = an analytic surface; [b.surface.edge] a curve
//!   # type = "extrusion": profile = a curve, direction (made a unit vector)
//!   # type = "sweep": profile and spine = curves, binormal (the normal of the plane of the spine), at = the
//!   #   parameter of the spine where the profile lies as given (0 by default), twist = a rate in radians per length
//!   #   (0 by default)
//!   # type = "loft": sections = [{ curve = a curve, map = [t_start, t_end] or { t_start, t_end, slope_start,
//!   #   slope_end } }], nodes = the parameter v of each section
//!   # type = "guided_loft": sections and nodes as for a loft, and guidance = { type = "ring", guide, centres,
//!   #   normals } or { type = "span", anchors, normals, between = [i, j], fractions = [f0, f1] }; an anchor is
//!   #   { type = "guide", chain, closed (false by default), parameters } or { type = "kept", points }, a guide of a
//!   #   ring { chain, closed, parameters }, a chain a list of { curve, range = [t0, t1], reversed (false by default) }
//!   # A curve: type = "line" (origin, direction), "circle" (origin, axis, x, radius), "ellipse" (origin, axis, x,
//!   #   major, minor) or "nurbs" (degree, knots complete and clamped, points, weights optional).
//!
//!   [expect]                              # hard expectations, optional
//!   pieces = 1
//!   closed = 0                            # of the pieces the closed ones
//!   points = 2
//!   uncertain = 0                         # regions left undecided beside the faces (without it none, also without
//!                                         # [expect])
//!   error = "NotConverged"                # instead of the counts: the error the intersection must fail with
//!   [[expect.curves]]                     # the closed form: every piece lies within the tolerance of one of these
//!   curve = { type = "line", origin = [6.0, 0.0, 0.0], direction = [0.0, 0.0, 1.0] }   # curves, and each curve
//!   range = [-1.0, 1.0]                   # within the tolerance of the pieces
//!
//!   [budget]                              # the bounds of the counters and of the time of the intersection, optional
//!   surface_evaluations = 20000
//!   time_ms = 10.0
//!   ```
//!
//! - `ssi/torus-touching-a-plane.snap.json`: the approved result ([`IntersectionSnapshot`]), written only by
//!   approving: per piece its contact, range, ends, deviation and its points at [`PIECE_SAMPLES`] equal steps; per point
//!   its kind and position; or the error; the hash of the bits of the result and the counters.
//!
//! **What is measured.** The surfaces and the sheets are built before the measurement (a blend surface fits its
//! cross sections over the range of its edge when it is built); the counters and the time are those of the call of
//! the intersection alone, which includes what the intersection builds on demand: the fit of a blend surface beyond
//! that range, the tracing of the intersection curves and the classification of their pieces against both faces. The
//! points of the snapshot are evaluated afterwards. Every run builds the surfaces anew, so that no cache of an earlier
//! run (the chunks of a fit, the nodes of a traced curve) makes a later one cheaper.
//!
//! **Checks of every test.** Besides its expectations every test checks three properties of the intersection that hold
//! for every pair: the **symmetry**, b with a gives the result of a with b with the roles swapped; the **reflection**,
//! the mirror images of both faces give the mirror image of the result, whatever the handedness of their frames and
//! the side their surfaces face; and the
//! **divisibility**, the intersection of the surfaces over the region of the faces and over its two halves, divided at
//! the middle of the longer side of the range of a, gives the same pieces once those of the halves are joined at the
//! line of the split. All compare the topology of the results with their points within the tolerance of the
//! intersection (see the functions `symmetry`, `reflection` and `divisibility` for what they leave out). The **data**
//! of every traced piece are what tracing promises: quintic B-splines over one set of knots, C2, bounded at the ends
//! of an open piece, built again by their constructors (see the function `data_of_branches`). Two more: the
//! undecided regions the intersection of the surfaces dropped beside the faces are as many as `uncertain` in `[expect]`
//! says, none without it; and a result without a piece, a point and such a region is empty indeed: where one surface
//! has a signed distance, its sign over a grid on the other face changes nowhere (see the function `proven_empty`).
//! And the **rims**: every point where a piece of the intersection of the surfaces leaves their search region on a rim
//! line is a point of the intersection of that line, as a curve, with the other surface, and every crossing of such a
//! line with the other surface within its range is such a point (see the function `rims`).
//!
//! **Budgets.** The budgets of the tests of the repository are the measurements of their first version: a counter
//! rounded up to a round number at most 10 % above it, a time rounded up and at least [`crate::PERF_MIN_TIME`]. The
//! work on the performance of the intersection lowers them step by step, down to the 30 ms a whole round may take.
//!
//! **Why sheets.** The kernel never intersects unbounded surfaces: a boolean or a blend intersects faces, whose loops
//! bound the search in the parameter planes and in space ([`FaceAlgorithmsFaceRef::intersect`]). A test of the
//! unbounded surfaces would measure a search the kernel never makes, over regions far larger than any face. A sheet of
//! one face on the surface, bounded by a polygon in its parameter plane, is the smallest model the kernel itself
//! intersects ([`pm_operations::OperationsWorld::surface_sheet`]).
//!
//! Deviation: the test is the boundary of its intersection, as the part is of its features: it catches a bug of the
//! kernel ([`Bug::guard`]) and reports it as the outcome `bug` with its kind, since no feature holds the call.

use std::cmp::Ordering;
use std::fs;
use std::hash::Hasher;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use pm_errors::{Bug, BugPayload};
use pm_face_algorithms::prelude::*;
use pm_face_algorithms::{Containment, FaceIntersection, FacePiece};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{
    BranchEnds, Contact, CurveSurfacePoint, Hints, IntersectionBranch, IntersectionError, IntersectionPoint, PointKind,
    SearchRegion, SurfaceIntersection, UncertainRegion,
};
use pm_geometry::{
    BlendSection, BlendStart, BlendSupport, BlendSurface, ChainPiece, Circle, Cone, Curve, CurveChain, CurveEval,
    Cylinder, DomainLimit, Ellipse, ExtrusionSurface, Frame, GuidedLoftSurface, Implicit, KnotVector, Law, Line, Line2,
    LoftAnchor, LoftBlend, LoftGuidance, LoftGuide, LoftSection, LoftSurface, NormalSide, NurbsCurve, NurbsCurve2,
    NurbsSurface, PCurve, PCurveEval, ParameterAxis, Plane, Sample, SectionMap, Sphere, Surface, SurfaceEval,
    SweepSurface, Torus, Twist,
};
use pm_naming::{Name, Token};
use pm_numerics::{
    BitHash, Box2, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, Placement, Range, StableHasher, Transform, Vec2,
    Vec3, classify, compare_exact, equal_exact, larger_tolerance, largest_exact, part_bounds, same_parameter,
    smallest_exact,
};
use pm_operations::prelude::*;
use pm_oriented_geometry::prelude::*;
use pm_protocol::testing::{
    FeatureTime, IntersectionOutcome, IntersectionSnapshot, IntersectionTestResult, PieceContact, PieceEnds,
    PieceSnapshot, PointKindSnapshot, PointSnapshot, TestFailure, TimeCheck,
};
use pm_topology::{FaceId, FaceRef, Facing, World};
use pm_trace::{Trace, TraceLevel, TraceRecord, monotonic_clock};
use serde::{Deserialize, Serialize};

use crate::budget::{Budget, RELEASE, median};
use crate::certify::Certification;
use crate::runner::{NANOS_PER_MILLI, TestRunner, compare_counters, counters, failure, verdict};
use crate::test::{DiscoveryError, collect, name_below, name_matches};

/// The extension of the file of a test of an intersection.
pub const INTERSECTION_EXTENSION: &str = ".ssi.toml";

/// The number of equal steps of the parameter at which the snapshot keeps the points of a piece, its ends included:
/// enough to see the shape of a piece in a diff (a quarter of a circle per step on a full one), few enough to read.
pub const PIECE_SAMPLES: usize = 8;

/// The name of the one entry of the counters and the times of a test of an intersection, in the place of the name of
/// a feature.
pub const INTERSECT: &str = "Intersect";

/// A test of the intersection of two faces.
///
/// Invariant: `name` is the path of the file below the directory of the parts, without extension, with `/` as
/// separator. Established by [`IntersectionTest::discover`].
#[derive(Debug)]
pub struct IntersectionTest {
    /// Unique and stable, e.g. `ssi/torus-touching-a-plane`; the key of the snapshot.
    pub name: String,
    /// What the test is about, for developers.
    pub description: String,
    /// The file the test was read from.
    pub path: PathBuf,
    /// The bounds of its counters and of the time of the intersection.
    pub budget: Budget,
    file: IntersectionFile,
}

impl IntersectionTest {
    /// Every test of an intersection below `parts`, sorted by name.
    ///
    /// # Errors
    /// The first file that cannot be read or is not valid.
    ///
    /// # Cost
    /// One pass over the directory tree and one read per file.
    pub fn discover(parts: &Path) -> Result<Vec<IntersectionTest>, DiscoveryError> {
        let mut files = Vec::new();
        collect(parts, INTERSECTION_EXTENSION, &mut files)?;
        let mut tests = Vec::with_capacity(files.len());
        for path in files {
            let text = fs::read_to_string(&path).map_err(|e| DiscoveryError::Io(path.clone(), e))?;
            tests.push(IntersectionTest::read(parts, path, &text)?);
        }
        tests.sort_by(|a, b| a.name.cmp(&b.name));
        Ok(tests)
    }

    /// The test of the file `path` below `parts` with the content `text`.
    ///
    /// # Errors
    /// [`DiscoveryError::Expectations`] if the text is not a valid file of a test of an intersection.
    fn read(parts: &Path, path: PathBuf, text: &str) -> Result<IntersectionTest, DiscoveryError> {
        let file: IntersectionFile =
            toml::from_str(text).map_err(|e| DiscoveryError::Expectations(path.clone(), e.to_string()))?;
        let outside = file.indices_outside_through();
        if !outside.is_empty() {
            return Err(DiscoveryError::Expectations(
                path,
                format!(
                    "the indices {outside:?} of `touching` or of the ends of known branches lie beyond the {} \
                     points of `through`",
                    file.through.len()
                ),
            ));
        }
        let budget = match &file.budget {
            Some(table) => {
                Budget::read(table, Some(INTERSECT)).map_err(|e| DiscoveryError::Expectations(path.clone(), e))?
            }
            None => Budget::default(),
        };
        Ok(IntersectionTest {
            name: name_below(parts, &path, INTERSECTION_EXTENSION),
            description: file.description.clone(),
            path,
            budget,
            file,
        })
    }

    /// The test of the file `file`, made in memory under the name `name` instead of read from a file: e.g. a pair of
    /// the robust run. Its budget is empty: such a test is measured, not judged by counters.
    pub(crate) fn generated(name: String, file: IntersectionFile) -> IntersectionTest {
        IntersectionTest {
            path: PathBuf::from(format!("{name}{INTERSECTION_EXTENSION}")),
            description: file.description.clone(),
            budget: Budget::default(),
            name,
            file,
        }
    }

    /// The text of the file of the test in the format of the module: a test made in memory written out, to be read
    /// back as the same test or kept as a new one in the directory of the parts.
    ///
    /// # Errors
    /// A text for the developer if the file has a value the format cannot write (a number that is not finite).
    pub fn text(&self) -> Result<String, String> {
        toml::to_string(&self.file).map_err(|e| format!("the file of {}: {e}", self.name))
    }

    /// True if `filters` is empty or one of them is the name of the test or a directory above it, as for
    /// [`crate::PartTest::matches`].
    pub fn matches(&self, filters: &[String]) -> bool {
        name_matches(&self.name, filters)
    }

    /// The path of the snapshot of this test below `parts`.
    pub fn snapshot_path(&self, parts: &Path) -> PathBuf {
        parts.join(format!("{}{}", self.name, crate::test::SNAPSHOT_EXTENSION))
    }

    /// The two sheets of the test in a new world, and their faces.
    ///
    /// # Errors
    /// A text for the developer if a surface cannot be built or a polygon cannot become a sheet.
    pub fn sheets(&self) -> Result<(World, [FaceId; 2]), String> {
        let mut world = World::new();
        let mut faces = Vec::with_capacity(2);
        for (i, face) in [&self.file.a, &self.file.b].into_iter().enumerate() {
            let label = ["a", "b"][i];
            let surface = face
                .surface
                .build()
                .map_err(|e| format!("the surface of {label}: {e}"))?;
            let mut loops = vec![face.polygon.iter().map(|&p| Vec2::from(p)).collect::<Vec<_>>()];
            loops.extend(face.holes.iter().map(|h| h.iter().map(|&p| Vec2::from(p)).collect()));
            // The sheet is the creator of its blend surface and names its window, as the operation of a blend does: the
            // range of u of its loops, which may reach beyond the edge, as a round does before the faces at its ends
            // cut it, and beyond it the largest size of the cross section along the edge, the scale of the strip, so
            // that the face does not end at the end of the data, where the search finds the end as well.
            let surface = match surface {
                Surface::Blend(blend) => {
                    let us = || loops.iter().flatten().map(|p| p.x);
                    let (t0, t1) = blend.range();
                    let lo = smallest_exact(us(), t0, "places of a polygon, the least of which bounds the window");
                    let hi = largest_exact(us(), t1, "places of a polygon, the greatest of which bounds the window");
                    let size = blend.section().max_size();
                    let (before, beyond) = (
                        blend.edge().parameter_reach(t0, size),
                        blend.edge().parameter_reach(t1, size),
                    );
                    Surface::Blend(Arc::new(blend.extended(lo - before, hi + beyond)))
                }
                other => other,
            };
            let number = i as u32 + 1;
            let body = world
                .surface_sheet(
                    surface,
                    &loops,
                    face.facing.into(),
                    Name::numbered(None, Token::Region, number),
                    Name::numbered(None, Token::Body, number),
                )
                .map_err(|e| format!("the sheet of {label}: {e:?}"))?;
            faces.push(world.body(body).faces().next().expect("a sheet of one face").id());
        }
        Ok((world, [faces[0], faces[1]]))
    }

    /// The hints of the intersection: the points every piece through which is split there, the known branches and
    /// the points of those at which the surfaces touch.
    ///
    /// # Errors
    /// A text for the developer if a curve of a known branch cannot be built.
    pub fn hints(&self) -> Result<Hints, String> {
        self.file.hints()
    }
}

/// Where the parameter range of a is divided for the check of divisibility: at the parameter `at` of the direction
/// `axis` (0 for u, 1 for v).
#[derive(Clone, Copy, Debug, PartialEq)]
struct Split {
    axis: usize,
    at: f64,
}

impl Split {
    /// The split of `range` at the middle of its longer side, u on a tie.
    fn of(range: Box2) -> Split {
        let size = range.max - range.min;
        let axis = match compare_exact(size.x, size.y, "sides of a range of parameters, a choice of the check") {
            Ordering::Less => 1,
            Ordering::Equal | Ordering::Greater => 0,
        };
        Split {
            axis,
            at: (range.min.component(axis) + range.max.component(axis)) / 2.0,
        }
    }

    /// The halves of `range` on either side of the split, the lower first.
    fn halves(&self, range: Box2) -> [Box2; 2] {
        let (low, high) = range.split(self.axis, self.at);
        [low, high]
    }
}

/// One intersection of the faces of a test: its result, or the bug it aborted with; the recording of the trace; the
/// time of the call.
pub(crate) struct Intersected {
    pub(crate) result: Result<Result<FaceIntersection, IntersectionError>, BugPayload>,
    pub(crate) record: Option<TraceRecord>,
    pub(crate) nanos: u64,
}

impl TestRunner {
    /// Runs every test of an intersection that matches `filters`, in the order of their names.
    pub fn run_intersections(&self, tests: &[IntersectionTest], filters: &[String]) -> Vec<IntersectionTestResult> {
        tests
            .iter()
            .filter(|t| t.matches(filters))
            .map(|t| self.run_intersection(t))
            .collect()
    }

    /// Builds the sheets of the test and intersects their faces three times, with the trace at `Spans` (the counters
    /// of the result), at `Off` (the time) and at `Full`, each in a world built anew; checks that the three give the
    /// same result, checks the expectations, the symmetry and the divisibility (see the module) and the
    /// budget, forms the snapshot and compares it with the approved one.
    ///
    /// # Cost
    /// Three builds of the sheets and three intersections (the one without a trace [`crate::PERF_RUNS`] times in a
    /// release build where the run checks times and the test has a time budget), the third with every event of the
    /// trace; for the checks two builds more, the faces intersected the other way round and their surfaces three times,
    /// none of them counted or timed.
    pub fn run_intersection(&self, test: &IntersectionTest) -> IntersectionTestResult {
        let failed = |reason: String| IntersectionTestResult {
            test: test.name.clone(),
            description: test.description.clone(),
            verdict: pm_protocol::testing::Verdict::Failed,
            failures: vec![failure(reason)],
            changes: vec![],
            times: vec![],
            counter_budgets: vec![],
            snapshot: None,
        };
        let timed = || -> Result<Vec<Intersected>, String> {
            (0..test.budget.runs(self.timing()))
                .map(|_| intersect(test, TraceLevel::Off))
                .collect()
        };
        let (main, quiet, full) = match (
            intersect(test, TraceLevel::Spans),
            timed(),
            intersect(test, TraceLevel::Full),
        ) {
            (Ok(main), Ok(quiet), Ok(full)) => (main, quiet, full),
            (Err(reason), ..) | (_, Err(reason), _) | (.., Err(reason)) => return failed(reason),
        };
        let mut failures = Vec::new();
        let (outcome, hash) = (outcome(&main), hash(&main));
        let expected_error = test.file.expect.as_ref().and_then(|e| e.error.as_deref());
        if let IntersectionOutcome::Failed { error, near } = &outcome
            && expected_error != Some(error.as_str())
        {
            failures.push(failure(format!("the intersection fails with {error} near {near:?}")));
        }
        if let Err(bug) = &main.result {
            failures.push(failure(format!("the intersection aborts with the bug {:?}", bug.kind)));
        }
        let others = quiet.iter().map(|q| ("Off", q)).chain([("Full", &full)]);
        for (level, other) in others {
            if hash != self::hash(other) || outcome != self::outcome(other) {
                failures.push(failure(format!("the trace at {level} changes the result")));
            }
        }
        failures.extend(test.file.expect.iter().flat_map(|e| e.violations(&outcome)));
        failures.extend(uncertain(test, &main));
        failures.extend(proven_empty(test, &main));
        failures.extend(closed_form(test, &main));
        failures.extend(data_of_branches(&main));
        failures.extend(symmetry(test, &main));
        failures.extend(reflection(test, &main));
        failures.extend(divisibility(test));
        failures.extend(rims(test));
        let snapshot = IntersectionSnapshot {
            test: test.name.clone(),
            outcome,
            hash,
            counters: main.record.iter().map(counters).collect(),
        };
        let measured = FeatureTime {
            feature: INTERSECT.to_string(),
            time: median(quiet.iter().map(|q| q.nanos as f64 / NANOS_PER_MILLI).collect()),
            budget: None,
            check: TimeCheck::Unbudgeted,
        };
        let (times, time_failures) = test.budget.check_times(&[measured], RELEASE, self.timing());
        let (counter_budgets, budget_failures) = test.budget.check_counters(&snapshot.counters);
        failures.extend(time_failures);
        failures.extend(budget_failures);
        let approved = match crate::runner::approved(&test.snapshot_path(self.parts())) {
            Ok(approved) => approved,
            Err(reason) => {
                failures.push(failure(reason));
                None
            }
        };
        let (changes, counter_failures) = compare(&snapshot, approved.as_ref());
        failures.extend(counter_failures);
        IntersectionTestResult {
            test: test.name.clone(),
            description: test.description.clone(),
            verdict: verdict(&failures, &changes),
            failures,
            changes,
            times,
            counter_budgets,
            snapshot: Some(snapshot),
        }
    }
}

/// Builds the sheets of `test` and intersects their faces once with the trace at `level`, inside the boundary of bugs.
///
/// # Errors
/// A text for the developer if the sheets cannot be built, or their building aborts.
fn intersect(test: &IntersectionTest, level: TraceLevel) -> Result<Intersected, String> {
    ask(test, level, false)
}

/// Builds the sheets of `test` and intersects a with b, or b with a where `swapped`, once with the trace at `level`,
/// inside the boundary of bugs ([`ask_in`]).
///
/// # Errors
/// A text for the developer if the sheets cannot be built, or their building aborts.
pub(crate) fn ask(test: &IntersectionTest, level: TraceLevel, swapped: bool) -> Result<Intersected, String> {
    let (world, faces) = built(test)?;
    Ok(ask_in(&world, faces, &test.hints()?, level, swapped))
}

/// The sheets of `test` in a new world and their faces, inside the boundary of bugs.
///
/// # Errors
/// A text for the developer if the sheets cannot be built, or their building aborts.
pub(crate) fn built(test: &IntersectionTest) -> Result<(World, [FaceId; 2]), String> {
    Bug::guard(|| test.sheets())
        .map_err(|bug| format!("building the sheets aborts with the bug {:?}: {}", bug.kind, bug.detail))?
}

/// Intersects the faces `[a, b]` of `world` with `hints`, a with b, or b with a where `swapped`, once with the trace
/// at `level`, inside the boundary of bugs; the result of b with a read back with the roles swapped (the known
/// branches swapped on the way in). The time is that of the call alone.
pub(crate) fn ask_in(
    world: &World,
    [a, b]: [FaceId; 2],
    hints: &Hints,
    level: TraceLevel,
    swapped: bool,
) -> Intersected {
    let mut hints = hints.clone();
    let (first, second) = if swapped { (b, a) } else { (a, b) };
    if swapped {
        hints.known = hints.known.iter().map(IntersectionBranch::swapped).collect();
    }
    let start = monotonic_clock();
    let (result, record) = Trace::record(level, INTERSECT.to_string(), monotonic_clock, || {
        Bug::guard(|| world.face(first).intersect(world.face(second), &hints))
    });
    let nanos = monotonic_clock().saturating_sub(start);
    let result = if swapped {
        result.map(|r| r.map(swapped_roles))
    } else {
        result
    };
    Intersected { result, record, nanos }
}

/// The intersection `x` of two faces with the roles of both swapped: the curves of each piece in the parameter planes
/// and the parameters of each point.
fn swapped_roles(x: FaceIntersection) -> FaceIntersection {
    FaceIntersection {
        pieces: x
            .pieces
            .into_iter()
            .map(|p| FacePiece {
                pcurve_a: p.pcurve_b,
                pcurve_b: p.pcurve_a,
                ..p
            })
            .collect(),
        points: x
            .points
            .into_iter()
            .map(|p| IntersectionPoint {
                uv_a: p.uv_b,
                uv_b: p.uv_a,
                ..p
            })
            .collect(),
        uncertain: x.uncertain.iter().map(UncertainRegion::swapped).collect(),
    }
}

/// The failure where the intersection `main` of the faces of `test` dropped another number of undecided regions beside
/// them than the test expects ([`ExpectFile`]; without an expectation none). An intersection that failed is reported
/// elsewhere.
fn uncertain(test: &IntersectionTest, main: &Intersected) -> Vec<TestFailure> {
    let Ok(Ok(found)) = &main.result else {
        return Vec::new();
    };
    let expected = test.file.expect.as_ref().and_then(|e| e.uncertain).unwrap_or(0);
    let got = found.uncertain.len();
    if got == expected {
        return Vec::new();
    }
    vec![failure(format!("{got} undecided regions instead of {expected}"))]
}

/// The points per direction of the grid over the face whose signs of the distance [`proven_empty`] compares: 128, a
/// cell of a face 100 mm across under 1 mm, at the cost of 16 641 evaluations of a surface, which only a result
/// without anything takes, in the run of every test. The robust run takes 512 over random pairs, outside the gate, and
/// compares every result with its grid ([`SignGrid::missed`]).
const SIGN_GRID: usize = 128;

/// How much longer than its chord the arc of a surface between two neighbouring points of a grid may be, for the
/// reach within which a change of sign between them finds its piece: the arc exceeds the chord by a term of second
/// order in the size of a cell over the radius of curvature, under a few percent on any grid the checks take; twice
/// the chord holds that with room for the zero lying anywhere between the points.
const ARC_OVER_CHORD: f64 = 2.0;

/// The samples of a piece per point of the grid along a side, for [`SignGrid::unseen`]: two, so that a piece across
/// the face visits every cell it crosses at least once.
const SAMPLES_PER_GRID_POINT: usize = 2;

/// The longest run of a piece, in cells of the grid, that the grid may not see without a failure: two, since a
/// branch shorter than that may cross a cell and leave it between the same neighbours, with no change of sign at all.
const UNSEEN_CELLS: usize = 2;

/// What a point of a [`SignGrid`] says of the distance from the implicit surface there.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mark {
    /// The point lies outside the face of the grid.
    Outside,
    /// The distance is within the tolerance: the point may lie on the surface.
    Within,
    /// The distance is beyond the tolerance, positive (true) or negative.
    Side(bool),
}

/// The signs of the signed distance from the surface of one face (the implicit one, where one has a signed distance)
/// over a grid on the other face: the reference by sampling of the intersection of two faces. Between two points of
/// a row or a column of the grid of different signs, with only points within the tolerance between them, the surfaces
/// cross; a cell without a change may still hold a branch that enters and leaves it between the same neighbours.
///
/// Invariant: `marks` holds `points`² entries, row-major in u. Established by [`SignGrid::of`].
pub(crate) struct SignGrid<'w> {
    implicit: Implicit<'w>,
    implicit_face: FaceRef<'w>,
    other: FaceRef<'w>,
    /// True if the implicit face is a, so that the grid lies on b.
    implicit_is_a: bool,
    points: usize,
    range: Box2,
    tol: f64,
    marks: Vec<Mark>,
}

impl<'w> SignGrid<'w> {
    /// The grid of `points` per direction over the box of the face without a signed distance in its parameter plane
    /// (b where both have one), the signs those of the distance from the surface of the other face, against the
    /// larger tolerance of the edges of both plus the linear resolution. Empty where neither surface has a signed
    /// distance.
    ///
    /// # Preconditions
    /// `points` ≥ 2.
    ///
    /// # Cost
    /// `points`² evaluations of a surface, signed distances and classifications against the face; two bytes per
    /// point.
    pub(crate) fn of(a: FaceRef<'w>, b: FaceRef<'w>, points: usize) -> Option<SignGrid<'w>> {
        assert!(points >= 2, "a grid has two points per direction, got {points}");
        let tol = larger_tolerance(a.largest_edge_tolerance(), b.largest_edge_tolerance()) + LINEAR_RESOLUTION;
        let (implicit, implicit_face, other, implicit_is_a) = [(a, b, true), (b, a, false)]
            .into_iter()
            .find_map(|(i, o, is_a)| i.surface().implicit().map(|d| (d, i, o, is_a)))?;
        let mut grid = SignGrid {
            implicit,
            implicit_face,
            other,
            implicit_is_a,
            points,
            range: other.uv_box(),
            tol,
            marks: Vec::with_capacity(points * points),
        };
        for i in 0..points {
            for j in 0..points {
                let mark = grid.mark_at(grid.uv(i, j));
                grid.marks.push(mark);
            }
        }
        Some(grid)
    }

    /// The point (i, j) of the grid in the parameter plane of its face: the corners of the box at 0 and `points` − 1.
    fn uv(&self, i: usize, j: usize) -> Vec2 {
        let f = |k: usize, lo: f64, hi: f64| lo + (hi - lo) * k as f64 / (self.points - 1) as f64;
        Vec2::new(
            f(i, self.range.min.x, self.range.max.x),
            f(j, self.range.min.y, self.range.max.y),
        )
    }

    /// The point (i, j) of the grid in space.
    fn point(&self, i: usize, j: usize) -> Vec3 {
        let uv = self.uv(i, j);
        self.other.surface().eval(uv.x, uv.y)
    }

    /// What the point `uv` says: outside the face, or the side of the implicit surface on which it lies, against the
    /// tolerance.
    fn mark_at(&self, uv: Vec2) -> Mark {
        if self.other.classify(uv) != Containment::Inside {
            return Mark::Outside;
        }
        let d = self.implicit.signed_distance(self.other.surface().eval(uv.x, uv.y)).0;
        match classify(d, self.tol) {
            Comparison::Less => Mark::Side(false),
            Comparison::Greater => Mark::Side(true),
            Comparison::Within => Mark::Within,
        }
    }

    /// What the point (i, j) says.
    fn mark(&self, i: usize, j: usize) -> Mark {
        self.marks[i * self.points + j]
    }

    /// True if the foot of `p` on the implicit surface lies inside its face: the surfaces crossing near `p` cross on
    /// both faces, not beside the implicit one.
    fn foot_inside(&self, p: Vec3) -> bool {
        let uv = self.implicit.uv_of(p, self.implicit_face.uv_box().center());
        self.implicit_face.classify(uv) == Containment::Inside
    }

    /// Every pair of points of a row or a column of the grid of different signs with only points within the
    /// tolerance between them (the second further in u or in v), whose feet on the implicit surface both lie inside
    /// its face: a place where the faces cross, between the two.
    ///
    /// # Cost
    /// One pass over the grid in each direction; two closed-form feet and classifications per change of sign.
    pub(crate) fn changes(&self) -> Vec<[(usize, usize); 2]> {
        let mut changes = Vec::new();
        let n = self.points;
        let lines = (0..n)
            .map(|i| (0..n).map(move |j| (i, j)).collect::<Vec<_>>())
            .chain((0..n).map(|j| (0..n).map(move |i| (i, j)).collect()));
        for line in lines {
            // The last point of the line beyond the tolerance, while no point outside the face followed it.
            let mut last: Option<((usize, usize), bool)> = None;
            for (i, j) in line {
                match self.mark(i, j) {
                    Mark::Outside => last = None,
                    Mark::Within => {}
                    Mark::Side(here) => {
                        if let Some(((k, l), before)) = last
                            && before != here
                            && self.foot_inside(self.point(k, l))
                            && self.foot_inside(self.point(i, j))
                        {
                            changes.push([(k, l), (i, j)]);
                        }
                        last = Some(((i, j), here));
                    }
                }
            }
        }
        changes
    }

    /// R2 of the robust run, both ways, against the intersection `found` of the faces of the grid: every change of
    /// sign ([`SignGrid::changes`]) lies within the tolerance plus the reach of its cells (the chord between its two
    /// points times [`ARC_OVER_CHORD`]) of a piece or a point of `found`; and every transversal piece is seen by
    /// the grid ([`SignGrid::unseen`]). One failure per way that does not hold, with the first place.
    ///
    /// # Cost
    /// Per change of sign one projection on every piece; per piece `points` · [`SAMPLES_PER_GRID_POINT`] evaluations
    /// of its curve in the parameter plane of the grid.
    pub(crate) fn missed(&self, found: &FaceIntersection) -> Vec<TestFailure> {
        let near = |p: Vec3, reach: f64| {
            let tol = self.tol + reach;
            found
                .pieces
                .iter()
                .any(|piece| within(piece.curve.project(p, piece.t0, piece.t1).1, tol))
                || found.points.iter().any(|q| q.position.coincides(p, tol))
        };
        let mut failures = Vec::new();
        let missed: Vec<Vec3> = self
            .changes()
            .into_iter()
            .filter_map(|[(i, j), (k, l)]| {
                let (p, q) = (self.point(i, j), self.point(k, l));
                let reach = ARC_OVER_CHORD * (p - q).length();
                (!near(p, reach) && !near(q, reach)).then_some(p)
            })
            .collect();
        if let Some(p) = missed.first() {
            failures.push(failure(format!(
                "{} changes of the sign of the distance on a grid of {} without a piece within the tolerance and a \
                 cell, the first near {p:?}",
                missed.len(),
                self.points
            )));
        }
        failures.extend(self.unseen(found));
        failures
    }

    /// The converse of [`SignGrid::changes`]: every transversal piece of `found`, sampled in the parameter plane of
    /// the grid, passes cells whose corners change their sign or say nothing (within the tolerance, or outside the
    /// face), except over runs of at most [`UNSEEN_CELLS`] cells. A failure per piece with a longer run; the pieces
    /// along which the faces touch have no change of sign and are left out, as are samples beyond the box of the grid.
    fn unseen(&self, found: &FaceIntersection) -> Vec<TestFailure> {
        let mut failures = Vec::new();
        for (index, piece) in found.pieces.iter().enumerate() {
            if piece.contact == Contact::Tangential {
                continue;
            }
            let pcurve = if self.implicit_is_a {
                &piece.pcurve_b
            } else {
                &piece.pcurve_a
            };
            // The run of samples the grid does not see, by its first and its last cell, and the longest such run.
            let mut run: Option<[(usize, usize); 2]> = None;
            let mut longest: Option<[(usize, usize); 2]> = None;
            for t in part_bounds(piece.t0, piece.t1, self.points * SAMPLES_PER_GRID_POINT) {
                let cell = self.cell(pcurve.eval(t));
                match cell.filter(|&(i, j)| !self.sees(i, j)) {
                    Some(here) => {
                        let first = run.map_or(here, |[first, _]| first);
                        run = Some([first, here]);
                        if cells_apart(run) > cells_apart(longest) {
                            longest = run;
                        }
                    }
                    None => run = None,
                }
            }
            if let Some([f, l]) = longest.filter(|_| cells_apart(longest) > UNSEEN_CELLS) {
                failures.push(failure(format!(
                    "the piece {index} runs from {:?} to {:?} where the sign of the distance does not change",
                    self.point(f.0, f.1),
                    self.point(l.0, l.1)
                )));
            }
        }
        failures
    }

    /// The cell of the grid whose lower corner is nearest below `uv`: empty beyond the box of the grid.
    fn cell(&self, uv: Vec2) -> Option<(usize, usize)> {
        let cells = (self.points - 1) as f64;
        let at = |x: f64, lo: f64, hi: f64| {
            let c = (x - lo) / (hi - lo) * cells;
            match (
                compare_exact(
                    c,
                    0.0,
                    "a sample against the box of the grid: one on its rim lies in the grid",
                ),
                compare_exact(
                    c,
                    cells,
                    "a sample against the box of the grid: one on its rim lies in the grid",
                ),
            ) {
                (Ordering::Less, _) | (_, Ordering::Greater) => None,
                _ => Some((c as usize).min(self.points - 2)),
            }
        };
        Some((
            at(uv.x, self.range.min.x, self.range.max.x)?,
            at(uv.y, self.range.min.y, self.range.max.y)?,
        ))
    }

    /// True if the grid sees a crossing at the cell (i, j) or a neighbour of it: among the corners of these cells a
    /// point says nothing, or two have different signs.
    fn sees(&self, i: usize, j: usize) -> bool {
        let span = |k: usize| k.saturating_sub(1)..=(k + 2).min(self.points - 1);
        let mut signs = [false; 2];
        for k in span(i) {
            for l in span(j) {
                match self.mark(k, l) {
                    Mark::Outside | Mark::Within => return true,
                    Mark::Side(s) => signs[usize::from(s)] = true,
                }
            }
        }
        signs == [true; 2]
    }
}

/// How many cells of a grid the run from its first to its last cell spans, the larger of both directions; 0 without a
/// run.
fn cells_apart(run: Option<[(usize, usize); 2]>) -> usize {
    run.map_or(0, |[f, l]| f.0.abs_diff(l.0).max(f.1.abs_diff(l.1)))
}

/// U4: an intersection of the faces of `test` without a piece, a point and an undecided region says that the faces have
/// no common point: the grid of the signs of the distance ([`SignGrid`], [`SIGN_GRID`] points per direction) changes
/// its sign nowhere inside both faces; a change is a branch the intersection missed. A pair without a signed distance
/// on either side is not checked, nor a result with anything.
///
/// Decision: a change of sign counts only where the surfaces cross inside the implicit face as well (the feet of both
/// neighbours on the implicit surface lie in its face): the signed distance is that of the whole surface, which may
/// cross the other face beside the implicit one, where the faces have no common point.
///
/// # Cost
/// Only for an empty result with a signed distance: [`SIGN_GRID`]² evaluations and classifications.
fn proven_empty(test: &IntersectionTest, main: &Intersected) -> Vec<TestFailure> {
    let Ok(Ok(found)) = &main.result else {
        return Vec::new();
    };
    if !(found.pieces.is_empty() && found.points.is_empty() && found.uncertain.is_empty()) {
        return Vec::new();
    }
    let Ok((world, [a, b])) = test.sheets() else {
        return Vec::new();
    };
    let Some(grid) = SignGrid::of(world.face(a), world.face(b), SIGN_GRID) else {
        return Vec::new();
    };
    match grid.changes().first() {
        Some(&[_, (k, l)]) => vec![failure(format!(
            "no piece, point or region, but the distance from the surface with one changes its sign near {:?}",
            grid.point(k, l)
        ))],
        None => Vec::new(),
    }
}

/// The comparison of the intersection `main` with the curves of the closed form the test expects
/// ([`ExpectFile::closed_form`]), with the tolerance of the intersection. Nothing to compare where it fails, which the
/// test reports already.
fn closed_form(test: &IntersectionTest, main: &Intersected) -> Vec<TestFailure> {
    let (Some(expect), Ok(Ok(found))) = (&test.file.expect, &main.result) else {
        return Vec::new();
    };
    let (world, [a, b]) = match test.sheets() {
        Ok(sheets) => sheets,
        Err(reason) => return vec![failure(reason)],
    };
    match expect.closed_form(found, world.face(a).intersection_tolerance(world.face(b))) {
        Ok(failures) => failures,
        Err(reason) => vec![failure(reason)],
    }
}

/// The degree of the data of a traced branch (D1): quintic pieces, the degree of its Hermite pieces from the 2-jets of
/// its nodes.
const DATA_DEGREE: usize = 5;

/// The multiplicity of a knot between two pieces of the data of a traced branch (D1): the degree less 2, so that the
/// curves are C2 at the nodes.
const DATA_INNER_MULTIPLICITY: usize = DATA_DEGREE - 2;

/// The check of the data of the traced branches (D1): every piece of the result `main` whose curve and both curves in
/// the parameter planes are NURBS is data of tracing, and is
///
/// - of degree [`DATA_DEGREE`], not rational, all three curves over the same knots;
/// - C2: every knot inside of multiplicity [`DATA_INNER_MULTIPLICITY`], an open curve clamped at its ends;
/// - open with both ends bounded (its domain ends at both with a reason) where the piece is open, periodic where it is
///   closed;
/// - built again from its knots, control points, weights and winding by the constructor of its type, which proves
///   its invariants (the regularity among them).
///
/// A closed form gives the curves of its definitions instead: a line, a circle or an ellipse, or a profile moved into a
/// plane with a line of constant parameter on the extrusion; those are no data and are not checked. Nothing to check
/// where the intersection fails, which the test reports already.
fn data_of_branches(main: &Intersected) -> Vec<TestFailure> {
    let Ok(Ok(found)) = &main.result else {
        return Vec::new();
    };
    found
        .pieces
        .iter()
        .enumerate()
        .filter_map(|(i, piece)| {
            data_violation(piece).map(|reason| failure(format!("the data of the piece {i}: {reason}")))
        })
        .collect()
}

/// The proof of the data of the branches of `test` (test case N2, see [`crate::certify`]): each branch on the
/// surface of a and on that of b over its range, against the deviation it reports, at least the linear resolution.
///
/// # Errors
/// A text for the developer if the sheets cannot be built or the intersection aborts. An intersection that fails has
/// no data: nothing to prove.
///
/// # Cost
/// One intersection and [`Certification::add_curve`] per branch and surface.
pub(crate) fn certification(test: &IntersectionTest) -> Result<Certification, String> {
    let (world, [a, b]) = built(test)?;
    let found = match ask_in(&world, [a, b], &test.hints()?, TraceLevel::Off, false).result {
        Ok(Ok(found)) => found,
        // An intersection that fails has no data to prove; whether it should fail is the run's question.
        Ok(Err(_)) => return Ok(Certification::default()),
        Err(bug) => {
            return Err(format!(
                "the intersection aborts with the bug {:?}: {}",
                bug.kind, bug.detail
            ));
        }
    };
    let surfaces = [world.face(a).surface(), world.face(b).surface()];
    let mut out = Certification::default();
    for (i, piece) in found.pieces.iter().enumerate() {
        let Curve::Nurbs(curve) = &piece.curve else {
            continue;
        };
        let tolerance = larger_tolerance(piece.deviation, LINEAR_RESOLUTION);
        for (side, pcurve) in [&piece.pcurve_a, &piece.pcurve_b].into_iter().enumerate() {
            if let PCurve::Nurbs2(pcurve) = pcurve {
                let what = format!("piece {i} on {}", ["a", "b"][side]);
                out.add_curve(&what, (curve, pcurve), surfaces[side], (piece.t0, piece.t1), tolerance);
            }
        }
    }
    Ok(out)
}

/// What the piece `piece` violates of the rules of [`data_of_branches`], the first rule broken; empty where it keeps
/// them or is no data of tracing.
fn data_violation(piece: &FacePiece) -> Option<String> {
    let (Curve::Nurbs(curve), PCurve::Nurbs2(on_a), PCurve::Nurbs2(on_b)) =
        (&piece.curve, &piece.pcurve_a, &piece.pcurve_b)
    else {
        return None;
    };
    let knots = curve.knots();
    if knots.degree() != DATA_DEGREE || curve.is_rational() {
        return Some(format!(
            "a curve of degree {}, rational: {}, not a quintic B-spline",
            knots.degree(),
            curve.is_rational()
        ));
    }
    for (side, pcurve) in [("a", on_a), ("b", on_b)] {
        if pcurve.knots().as_ref() != knots.as_ref() || pcurve.is_rational() {
            return Some(format!(
                "the curve on {side} has other knots than the curve, or weights"
            ));
        }
    }
    // The runs of equal knots: the ends of an open curve clamped, every node inside of the inner multiplicity. A
    // periodic curve lists one period k_0 … k_N, and k_N is k_0 a period on: the node at k_0 holds both runs, less the
    // one knot k_N that closes the period.
    let mut runs: Vec<usize> = Vec::new();
    let mut last = None;
    for &k in knots.knots() {
        match last {
            Some(l) if equal_exact(&k, &l, "knots of one vector, equal where a node repeats them") => {
                *runs.last_mut().expect("a run started at the first knot") += 1;
            }
            _ => runs.push(1),
        }
        last = Some(k);
    }
    let inner = if knots.is_periodic() {
        let mut nodes = runs[..runs.len() - 1].to_vec();
        nodes[0] += runs[runs.len() - 1] - 1;
        nodes
    } else {
        runs[1..runs.len() - 1].to_vec()
    };
    let clamped = knots.is_periodic() || (runs[0] == DATA_DEGREE + 1 && runs[runs.len() - 1] == DATA_DEGREE + 1);
    if !clamped || inner.iter().any(|&m| m != DATA_INNER_MULTIPLICITY) {
        return Some(format!("knots of the multiplicities {runs:?}, not C2 quintic pieces"));
    }
    match piece.ends {
        BranchEnds::Open(..) => {
            let domain = CurveEval::domain(curve.as_ref(), f64::NEG_INFINITY, f64::INFINITY);
            if knots.is_periodic() || domain.start.is_none() || domain.end.is_none() {
                return Some(format!(
                    "an open piece whose curve is not bounded at both ends: {:?}, {:?}",
                    domain.start, domain.end
                ));
            }
        }
        BranchEnds::Closed if !knots.is_periodic() => return Some("a closed piece on an open curve".to_string()),
        BranchEnds::Closed => {}
    }
    let built = NurbsCurve::wound(
        knots.clone(),
        curve.points().to_vec(),
        curve.weights().to_vec(),
        curve.winding(),
    );
    let rebuilt = |c: &NurbsCurve2| {
        NurbsCurve2::wound(
            c.knots().clone(),
            c.points().to_vec(),
            c.weights().to_vec(),
            c.winding(),
        )
    };
    match (built, rebuilt(on_a), rebuilt(on_b)) {
        (Ok(_), Ok(_), Ok(_)) => None,
        (Err(e), ..) | (_, Err(e), _) | (.., Err(e)) => Some(format!("a curve fails its construction: {e:?}")),
    }
}

/// The check of symmetry: b with a gives the topology of a with b (`main`, the result read back with the roles
/// swapped), its points within the tolerance of the intersection ([`Topology`]). Nothing to check where a with b fails,
/// which the test reports already; b with a must not fail where it does not.
///
/// Deviation: the topology within the tolerance, not the same bits. The search makes choices on ties by the order of
/// the pair (which side is split or enters by its signed distance, which start point is traced first), and b with a
/// gives other bits than a with b in eleven of the thirteen first tests of the repository, a closed form among them.
/// One order for every pair at the entry of the intersection makes the bits equal by construction, but it changes
/// the bits of every intersection asked the other way round, and the cost of the search depends on the order: the
/// round touching its support took 939 Newton solves instead of 167 with the plane first. Which order the search takes
/// and how its cost is made independent of it is open; until then the check holds what both orders must share.
pub(crate) fn symmetry(test: &IntersectionTest, main: &Intersected) -> Vec<TestFailure> {
    let Ok(Ok(given)) = &main.result else {
        return Vec::new();
    };
    let swapped = match ask(test, TraceLevel::Off, true) {
        Ok(Intersected {
            result: Ok(Ok(swapped)),
            ..
        }) => swapped,
        Ok(other) => return vec![failure(format!("b with a: {}", summary(&outcome(&other))))],
        Err(reason) => return vec![failure(format!("b with a: {reason}"))],
    };
    let (world, [a, b]) = match test.sheets() {
        Ok(sheets) => sheets,
        Err(reason) => return vec![failure(reason)],
    };
    let places = Places::of(world.face(a), world.face(b));
    let same = Topology::of(&[given.into()], &places)
        .and_then(|given| given.matches(&Topology::of(&[(&swapped).into()], &places)?, places.tol, true));
    match same {
        Ok(()) => Vec::new(),
        Err(reason) => vec![failure(format!("b with a differs from a with b: {reason}"))],
    }
}

/// The reflection of the check of reflection, in the plane x = 0: it negates one coordinate exactly, so the images of
/// the faces lie to each other exactly as the faces do, also where a test places them at the limit of a tolerance, and
/// only the handedness of their frames and the normals of their surfaces differ.
pub(crate) fn mirror() -> Transform {
    Transform::from_reflection(Vec3::ZERO, Vec3::X)
}

/// The check of reflection: the mirror images of both faces ([`mirror`], by [`World::transform_body`]) give the mirror
/// image of the intersection of the faces (`main`). The image of a surface keeps its parameters and turns its normal
/// around, the image of a surface of revolution has a left-handed frame, and the image of a face faces the other way;
/// no result may depend on any of that. Checked are:
///
/// - the outcome: where a with b fails, the images fail with the same error; where it does not, they must not;
/// - every piece of the images lies on both image surfaces: its curve against its curves in the parameter planes, at
///   [`PIECE_SAMPLES`] steps, within the tolerance of the intersection and its own deviation;
/// - the topology of the images, read back through the reflection, is that of a with b, its points within the
///   tolerance of the intersection ([`Topology`]); the parameters of a point are the same on a surface and its image.
///
/// Nothing to check where a with b aborts with a bug, which the test reports already.
///
/// Decision: a reflection in a plane of the axes, not in an oblique one. An oblique placement rounds otherwise, and
/// the results of some tests at the limit of a tolerance (a touch without a hint, branches ending at an apex) change
/// under an oblique rotation as well: that is the sensitivity to the placement, which the rigid motions of the robust
/// run measure, and no matter of handedness.
pub(crate) fn reflection(test: &IntersectionTest, main: &Intersected) -> Vec<TestFailure> {
    let mirror = mirror();
    let mirrored = || -> Result<(World, [FaceId; 2], Intersected), String> {
        let (mut world, faces) = built(test)?;
        for face in faces {
            let body = world.face(face).body().id();
            world.transform_body(body, &mirror);
        }
        let mut hints = test.hints()?;
        hints.through = hints.through.iter().map(|&p| mirror.apply_point(p)).collect();
        hints.known = hints
            .known
            .iter()
            .map(|known| IntersectionBranch {
                curve: known.curve.transformed(&mirror),
                ..known.clone()
            })
            .collect();
        let asked = ask_in(&world, faces, &hints, TraceLevel::Off, false);
        Ok((world, faces, asked))
    };
    let checked = || -> Result<(), String> {
        let given = match &main.result {
            Err(_) => return Ok(()),
            Ok(given) => given,
        };
        let (world, [a, b], image) = mirrored()?;
        let found = match (given, &image.result) {
            (Ok(_), Ok(Ok(found))) => found,
            (Err(e), Ok(Err(f))) if std::mem::discriminant(e) == std::mem::discriminant(f) => return Ok(()),
            _ => return Err(summary(&outcome(&image))),
        };
        let Ok(given) = given else {
            return Ok(());
        };
        let (a, b) = (world.face(a), world.face(b));
        let tol = a.intersection_tolerance(b);
        for (i, piece) in found.pieces.iter().enumerate() {
            for t in part_bounds(piece.t0, piece.t1, PIECE_SAMPLES) {
                let on_curve = piece.curve.eval(t);
                for (label, face, pcurve) in [("a", a, &piece.pcurve_a), ("b", b, &piece.pcurve_b)] {
                    let off = on_curve.dist(face.point(pcurve.eval(t)));
                    match classify(off, tol + piece.deviation) {
                        Comparison::Less | Comparison::Within => {}
                        Comparison::Greater => {
                            return Err(format!(
                                "piece {i} lies {off} off its curve on the image of {label} at the parameter {t}"
                            ));
                        }
                    }
                }
            }
        }
        // Read back through the reflection, which undoes itself; the parameters are those on the surfaces as built.
        let back = FaceIntersection {
            pieces: found
                .pieces
                .iter()
                .map(|p| FacePiece {
                    curve: p.curve.transformed(&mirror),
                    ..p.clone()
                })
                .collect(),
            points: found
                .points
                .iter()
                .map(|p| IntersectionPoint {
                    position: mirror.apply_point(p.position),
                    ..*p
                })
                .collect(),
            uncertain: found.uncertain.clone(),
        };
        let (plain, [a, b]) = built(test)?;
        let places = Places::of(plain.face(a), plain.face(b));
        Topology::of(&[given.into()], &places)?.matches(&Topology::of(&[(&back).into()], &places)?, places.tol, true)
    };
    match checked() {
        Ok(()) => Vec::new(),
        Err(reason) => vec![failure(format!(
            "the mirror images of the faces differ from the faces: {reason}"
        ))],
    }
}

/// How the checks of a test tell the points of an intersection apart: points are one where they coincide within the
/// tolerance `tol` of the intersection and are one place on each surface (within the minimum size, as the intersection
/// tells places apart, [`pm_geometry::SurfaceEval::is_same_place`]). A surface that runs on beyond a closed curve
/// reaches one point at two places, a turn apart, and points there are two.
pub(crate) struct Places<'s> {
    surfaces: [&'s Surface; 2],
    tol: f64,
}

impl<'s> Places<'s> {
    /// The places of the intersection of the faces `a` and `b`, with its tolerance
    /// ([`pm_face_algorithms::FaceAlgorithmsFaceRef::intersection_tolerance`]).
    pub(crate) fn of(a: FaceRef<'s>, b: FaceRef<'s>) -> Places<'s> {
        Places {
            surfaces: [a.surface(), b.surface()],
            tol: a.intersection_tolerance(b),
        }
    }

    /// True if `p` and `q` are one point.
    fn same(&self, p: &IntersectionPoint, q: &IntersectionPoint) -> bool {
        let reach = MIN_FEATURE_FACTOR * self.tol;
        p.position.coincides(q.position, self.tol)
            && self.surfaces[0].is_same_place(p.uv_a, q.uv_a, reach)
            && self.surfaces[1].is_same_place(p.uv_b, q.uv_b, reach)
    }
}

/// The check of divisibility: the intersection of the surfaces of the faces over the region of the intersection of
/// the faces ([`pm_face_algorithms::FaceAlgorithmsFaceRef::search_region`]), and over the two halves of that region
/// divided at the middle of the longer side of the range of a ([`Split::of`]); the pieces of both halves joined where
/// they end at the same point of the line of the split form the topology of the whole, its points within the tolerance
/// of the intersection ([`Topology`]). Nothing to check where the faces have no region; a failure of the whole or of a
/// half is one.
///
/// Decision: the regions of the surfaces, not halves of the face a. A branch on the line of the split lies on the
/// boundary of both halves of a face, which the intersection of faces refuses as an edge the questions of the edges
/// did not find (two squares crossing in a line through the middle of one of them); on the rim of a region it is a
/// branch as any other.
///
/// Deviation: without the points `Touching`. Their place is determined only to the zone of their touch, which the
/// result does not carry, and a touch on the line of the split is found by both halves: a torus touching a plane on
/// that line gave a point in each half, 9·10⁻⁵ apart within a zone of 4.5·10⁻³, against one of the whole. Where the
/// result carries the band in which the surfaces touch, the points become comparable.
pub(crate) fn divisibility(test: &IntersectionTest) -> Vec<TestFailure> {
    let checked = || -> Result<(), String> {
        let (world, [a, b]) = test.sheets()?;
        let (a, b) = (world.face(a), world.face(b));
        let hints = test.hints()?;
        let Some(region) = a.search_region(b, &hints) else {
            return Ok(());
        };
        let places = Places::of(a, b);
        let tol = places.tol;
        let split = Split::of(region.uv_a);
        let intersect = |uv_a: Box2| {
            surfaces(a, b, &SearchRegion { uv_a, ..region }, &hints)
                .map_err(|bug| format!("aborts with the bug {:?}", bug.kind))?
                .map_err(|e| format!("fails with {e:?}"))
        };
        let whole = intersect(region.uv_a).map_err(|e| format!("the surfaces over the region: {e}"))?;
        let [low, high] = split.halves(region.uv_a).map(intersect);
        let (low, high) = (
            low.map_err(|e| format!("the surfaces over the lower half: {e}"))?,
            high.map_err(|e| format!("the surfaces over the upper half: {e}"))?,
        );
        let whole = Topology::of(&[(&whole).into()], &places)?;
        let halves = Topology::of(&[(&low).into(), (&high).into()], &places)?;
        whole
            .matches(&halves, tol, false)
            .map_err(|e| format!("divided at {} = {}: {e}", ["u", "v"][split.axis], split.at))
    };
    checked().err().map(failure).into_iter().collect()
}

/// The rims of the search region against the intersection of the surfaces over it (the test C6 of the plan of the
/// intersections): each of the four rim lines of the range of a surface, as a curve ([`SurfaceEval::parameter_line`]),
/// intersected with the other surface over its range ([`GeometricAlgorithmsCurve::intersect_surface`]). Every point of
/// the intersection of the surfaces at which a piece leaves the region (`Boundary`) on that line is a point of the
/// curve against the surface, within its zone along the line or within the tolerance in space, or lies on a section of
/// it; and every crossing (`Transversal`) of the line is such a point. The intersection of a curve and a surface is the
/// special case, and the leaving of a piece the general one: both find the same crossings of the rim.
///
/// Deviation: a touch of a rim line is no point where a piece leaves: the touches are left out of the second
/// direction. The second direction asks for a point of the intersection of the surfaces within the tolerance of the
/// crossing, of any kind, not for a `Boundary` point on that rim: a rim through a pole or an apex meets the pieces that
/// end there with the parameter of their own line, and at a corner of the region a piece leaves on the other rim.
/// Asked against a `Boundary` point of the same rim, nine of the tests of intersections fail: four through a pole or
/// an apex (`branch-through-the-apex-of-a-cone`, `branch-through-the-pole-of-a-sphere`, `-of-a-revolved-patch`,
/// `branches-ending-at-the-apex-of-a-revolved-patch`) and five with a crossing of a rim that the pieces meet elsewhere
/// (`nurbs-against-a-cylinder-leaving-a-half-past-its-corner`, `plane-cutting-a-cone-in-a-conic-that-leaves-a-half-and-
/// comes-back`, `two-cylinders-of-equal-radius-with-crossing-axes`, `touch-beside-the-face-within-its-box`,
/// `touch-inside-the-face`). A rim line that is unbounded or contracts to a point has no curve to intersect.
fn rims(test: &IntersectionTest) -> Vec<TestFailure> {
    let checked = || -> Result<(), String> {
        let (world, [a, b]) = test.sheets()?;
        let (a, b) = (world.face(a), world.face(b));
        let hints = test.hints()?;
        let Some(region) = a.search_region(b, &hints) else {
            return Ok(());
        };
        let tol = a.intersection_tolerance(b);
        let Ok(Ok(x)) = surfaces(a, b, &region, &hints) else {
            return Ok(());
        };
        let sides = [
            (a.surface(), region.uv_a, b.surface(), region.uv_b, false),
            (b.surface(), region.uv_b, a.surface(), region.uv_a, true),
        ];
        for (surface, uv, other, other_uv, second) in sides {
            for (axis, k) in [(ParameterAxis::U, 0), (ParameterAxis::V, 1)] {
                let across = 1 - k;
                let (lo, hi) = (uv.min.component(k), uv.max.component(k));
                for at in [uv.min.component(across), uv.max.component(across)] {
                    if !(lo.is_finite() && hi.is_finite() && at.is_finite()) {
                        continue;
                    }
                    let Some(curve) = surface.parameter_line(axis, at) else {
                        continue;
                    };
                    let line = curve
                        .intersect_surface(other, lo, hi, other_uv, tol)
                        .map_err(|e| format!("the rim {axis:?} = {at} fails with {e:?}"))?;
                    let own = |p: &IntersectionPoint| if second { p.uv_b } else { p.uv_a };
                    let leaving: Vec<&IntersectionPoint> = x
                        .points
                        .iter()
                        .filter(|p| matches!(p.kind, PointKind::Boundary(_)))
                        .filter(|p| same_parameter(own(p).component(across), at))
                        .collect();
                    // A point of the curve against the surface and one where a piece leaves are the same where the
                    // parameter of the one lies in the zone of the other, or they are within the tolerance in space.
                    let holds = |range: Range, t: f64| range.holds(t) == Placement::Within;
                    let meets = |p: &IntersectionPoint, q: &CurveSurfacePoint| {
                        let along = own(p).component(k);
                        holds(q.zone, along) || same_parameter(along, q.t) || within(p.position.dist(q.position), tol)
                    };
                    for p in &leaving {
                        let along = own(p).component(k);
                        let found = line.points.iter().any(|q| meets(p, q))
                            || line.sections.iter().any(|s| holds(Range::new(s.t0, s.t1), along));
                        if !found {
                            return Err(format!(
                                "a piece leaves the region at {:?} on the rim {axis:?} = {at} of {}, where the rim does \
                                 not meet the other surface: {:?}",
                                p.position,
                                if second { "b" } else { "a" },
                                line.points
                            ));
                        }
                    }
                    // The other way round by the place alone: where the rim passes a pole, the piece ends at the pole
                    // with the parameter of its own line there, and at a corner it leaves on the other rim.
                    for q in line.points.iter().filter(|q| q.contact == Contact::Transversal) {
                        if !x.points.iter().any(|p| within(p.position.dist(q.position), tol)) {
                            return Err(format!(
                                "the rim {axis:?} = {at} of {} crosses the other surface at {:?}, where no piece \
                                 leaves the region",
                                if second { "b" } else { "a" },
                                q.position
                            ));
                        }
                    }
                }
            }
        }
        Ok(())
    };
    checked()
        .err()
        .map(|e| failure(format!("rims: {e}")))
        .into_iter()
        .collect()
}

/// The intersection of the surfaces of the faces `a` and `b` over `region` with `hints` and the tolerance of the
/// intersection of the faces, inside the boundary of bugs: what the intersection of the faces trims to them, with the
/// undecided regions and their reasons, which it drops beside the faces or fails at inside them.
///
/// # Errors
/// The payload of the bug the intersection aborts with.
pub(crate) fn surfaces(
    a: FaceRef<'_>,
    b: FaceRef<'_>,
    region: &SearchRegion,
    hints: &Hints,
) -> Result<Result<SurfaceIntersection, IntersectionError>, BugPayload> {
    let tol = a.intersection_tolerance(b);
    Bug::guard(|| a.surface().intersect(b.surface(), region, hints, tol))
}

/// The topology of an intersection for the checks of symmetry and divisibility: the pieces as edges between their end
/// points, a point at which one piece of each half of a divided region ends (and that is no point of the
/// hints: the end of a piece at the line of the split) dissolved into the edge through it; the closed pieces and the
/// cycles of edges counted; the points that end no piece kept, the points `Touching` apart.
#[derive(Debug, Default)]
pub(crate) struct Topology {
    closed: usize,
    edges: Vec<[Vec3; 2]>,
    isolated: Vec<Vec3>,
    touches: Vec<Vec3>,
}

/// What a [`Topology`] reads of an intersection of faces or of surfaces: the ends of its pieces and its points.
pub(crate) struct Ends<'x> {
    /// Per piece its ends and its point at the middle of its range.
    pieces: Vec<(BranchEnds, Vec3)>,
    points: &'x [IntersectionPoint],
}

impl<'x> From<&'x FaceIntersection> for Ends<'x> {
    fn from(x: &'x FaceIntersection) -> Ends<'x> {
        Ends {
            pieces: x
                .pieces
                .iter()
                .map(|p| (p.ends, p.curve.eval((p.t0 + p.t1) / 2.0)))
                .collect(),
            points: &x.points,
        }
    }
}

impl<'x> From<&'x SurfaceIntersection> for Ends<'x> {
    fn from(x: &'x SurfaceIntersection) -> Ends<'x> {
        Ends {
            pieces: x
                .branches
                .iter()
                .map(|b| (b.ends, b.curve.eval((b.t0 + b.t1) / 2.0)))
                .collect(),
            points: &x.points,
        }
    }
}

/// A point of a [`Topology`] while it is formed: the point, whether it is a point of the hints or a point `Touching`,
/// and per part of the intersection how many pieces end there.
#[derive(Debug)]
struct TopologyNode {
    point: IntersectionPoint,
    hint: bool,
    touching: bool,
    pole: bool,
    ends: [usize; 2],
}

impl TopologyNode {
    /// True if the node is the end of one piece of each half and neither a point of the hints nor a pole: a piece of
    /// the whole crosses the line of the split there. At a pole the pieces of the whole end too (a branch through a
    /// pole is two, see the local procedure at a pole of the intersection), and the pole lies on every line of the
    /// split across it.
    fn dissolved(&self) -> bool {
        !self.hint && !self.pole && self.ends == [1, 1]
    }
}

impl Topology {
    /// The topology of the intersections `parts`: one whole, or the two halves of a divided region, joined where a
    /// piece of each ends at the same point; points one as `places` tells them apart.
    ///
    /// # Preconditions
    /// One or two parts.
    ///
    /// # Errors
    /// A text for the developer where a chain of joined pieces does not have two ends or none.
    pub(crate) fn of(parts: &[Ends<'_>], places: &Places<'_>) -> Result<Topology, String> {
        assert!(
            (1..=2).contains(&parts.len()),
            "a topology of one whole or two halves, got {} parts",
            parts.len()
        );
        let mut topology = Topology::default();
        let mut nodes: Vec<TopologyNode> = Vec::new();
        let mut edges: Vec<[usize; 2]> = Vec::new();
        // Per edge the part it comes from and the point at its middle.
        let mut from: Vec<(usize, Vec3)> = Vec::new();
        for (k, x) in parts.iter().enumerate() {
            let mut node = |p: &IntersectionPoint, end: usize| {
                let i = match nodes.iter().position(|q| places.same(p, &q.point)) {
                    Some(i) => i,
                    None => {
                        nodes.push(TopologyNode {
                            point: *p,
                            hint: false,
                            touching: false,
                            pole: false,
                            ends: [0, 0],
                        });
                        nodes.len() - 1
                    }
                };
                nodes[i].hint |= p.hint.is_some();
                nodes[i].touching |= p.kind == PointKind::Touching;
                nodes[i].pole |= p.kind == PointKind::Boundary(Some(DomainLimit::Pole));
                nodes[i].ends[k] += end;
                i
            };
            let mut ended = vec![false; x.points.len()];
            for &(ends, middle) in &x.pieces {
                match ends {
                    BranchEnds::Closed => topology.closed += 1,
                    BranchEnds::Open(s, e) => {
                        (ended[s], ended[e]) = (true, true);
                        edges.push([node(&x.points[s], 1), node(&x.points[e], 1)]);
                        from.push((k, middle));
                    }
                }
            }
            for (p, _) in x.points.iter().zip(&ended).filter(|(_, ended)| !**ended) {
                node(p, 0);
            }
        }
        // A branch along the line of the split lies in both halves: a piece of the upper half with the ends and the
        // middle of a piece of the lower half is that piece once.
        let (mut kept, mut taken) = (vec![true; edges.len()], vec![false; edges.len()]);
        for f in (0..edges.len()).filter(|&f| from[f].0 == 1) {
            let same = |e: &usize| {
                let [(p, q), (r, t)] = [edges[*e], edges[f]].map(|[x, y]| (x.min(y), x.max(y)));
                from[*e].0 == 0 && !taken[*e] && (p, q) == (r, t) && from[*e].1.coincides(from[f].1, places.tol)
            };
            if let Some(e) = (0..edges.len()).find(same) {
                (taken[e], kept[f]) = (true, false);
                for n in edges[f] {
                    nodes[n].ends[1] -= 1;
                }
            }
        }
        let edges: Vec<[usize; 2]> = edges
            .into_iter()
            .zip(kept)
            .filter(|(_, k)| *k)
            .map(|(e, _)| e)
            .collect();
        // The chains of edges through the dissolved nodes, each named by the edge of the least index in it.
        let mut chain: Vec<usize> = (0..edges.len()).collect();
        let root = |chain: &[usize], mut i: usize| {
            while chain[i] != i {
                i = chain[i];
            }
            i
        };
        for n in (0..nodes.len()).filter(|&n| nodes[n].dissolved()) {
            let incident: Vec<usize> = (0..edges.len()).filter(|&e| edges[e].contains(&n)).collect();
            // One edge of each half; an edge that ends at the node both ways would be one half's.
            let [e, f] = incident[..] else {
                unreachable!("a dissolved node ends one piece of each half")
            };
            let (x, y) = (root(&chain, e), root(&chain, f));
            chain[x.max(y)] = x.min(y);
        }
        for c in (0..edges.len()).filter(|&e| root(&chain, e) == e) {
            let ends: Vec<usize> = (0..edges.len())
                .filter(|&e| root(&chain, e) == c)
                .flat_map(|e| edges[e])
                .filter(|&n| !nodes[n].dissolved())
                .collect();
            match ends[..] {
                [] => topology.closed += 1,
                [s, e] => topology.edges.push([nodes[s].point.position, nodes[e].point.position]),
                _ => {
                    let at: Vec<Vec3> = ends.iter().map(|&n| nodes[n].point.position).collect();
                    return Err(format!("a chain of pieces with the ends {at:?}"));
                }
            }
        }
        for n in nodes.iter().filter(|n| n.ends == [0, 0]) {
            if n.touching && !n.hint {
                topology.touches.push(n.point.position);
            } else {
                topology.isolated.push(n.point.position);
            }
        }
        Ok(topology)
    }

    /// The topology with every point moved by `motion`: the topology of an intersection of the moved faces, read
    /// back where `motion` undoes their move.
    pub(crate) fn moved(&self, motion: &Transform) -> Topology {
        let at = |p: &Vec3| motion.apply_point(*p);
        Topology {
            closed: self.closed,
            edges: self.edges.iter().map(|e| e.each_ref().map(at)).collect(),
            isolated: self.isolated.iter().map(at).collect(),
            touches: self.touches.iter().map(at).collect(),
        }
    }

    /// Ok where `other` has as many closed pieces as this one, and its edges and the points that end no piece are
    /// those of this one, each within `tol`; the points `Touching` among them only where `touches`.
    ///
    /// # Errors
    /// A text for the developer naming the first difference.
    pub(crate) fn matches(&self, other: &Topology, tol: f64, touches: bool) -> Result<(), String> {
        if self.closed != other.closed {
            return Err(format!("{} closed pieces instead of {}", other.closed, self.closed));
        }
        let mut left: Vec<[Vec3; 2]> = other.edges.clone();
        for &[p, q] in &self.edges {
            let found = left.iter().position(|&[r, s]| {
                (p.coincides(r, tol) && q.coincides(s, tol)) || (p.coincides(s, tol) && q.coincides(r, tol))
            });
            match found {
                Some(i) => {
                    left.remove(i);
                }
                None => return Err(format!("no piece from {p:?} to {q:?}")),
            }
        }
        if let Some([p, q]) = left.first() {
            return Err(format!("a piece from {p:?} to {q:?} more"));
        }
        let points = [
            (&self.isolated, &other.isolated, true),
            (&self.touches, &other.touches, touches),
        ];
        for (mine, theirs, _) in points.into_iter().filter(|(.., compared)| *compared) {
            let mut left = theirs.clone();
            for p in mine {
                match left.iter().position(|q| p.coincides(*q, tol)) {
                    Some(i) => {
                        left.remove(i);
                    }
                    None => return Err(format!("no point at {p:?}")),
                }
            }
            if let Some(p) = left.first() {
                return Err(format!("a point at {p:?} more"));
            }
        }
        Ok(())
    }
}

/// The result of an intersection as the snapshot keeps it.
pub(crate) fn outcome(x: &Intersected) -> IntersectionOutcome {
    match &x.result {
        Ok(Ok(found)) => IntersectionOutcome::Intersected {
            pieces: found
                .pieces
                .iter()
                .map(|p| PieceSnapshot {
                    contact: match p.contact {
                        Contact::Transversal => PieceContact::Transversal,
                        Contact::Tangential => PieceContact::Tangential,
                    },
                    t0: p.t0,
                    t1: p.t1,
                    ends: match p.ends {
                        BranchEnds::Closed => PieceEnds::Closed,
                        BranchEnds::Open(start, end) => PieceEnds::Open {
                            start: start as u32,
                            end: end as u32,
                        },
                    },
                    deviation: p.deviation,
                    samples: part_bounds(p.t0, p.t1, PIECE_SAMPLES)
                        .map(|t| p.curve.eval(t).into())
                        .collect(),
                })
                .collect(),
            points: found
                .points
                .iter()
                .map(|p| PointSnapshot {
                    kind: match p.kind {
                        PointKind::Touching => PointKindSnapshot::Touching,
                        PointKind::Junction => PointKindSnapshot::Junction,
                        PointKind::Boundary(limit) => PointKindSnapshot::Boundary {
                            limit: limit.map(|l| format!("{l:?}")),
                        },
                        PointKind::Uncertain(_) => unreachable!(
                            "a piece of two faces never ends in an undecided region: the rule for the regions fails \
                             the intersection there"
                        ),
                    },
                    position: p.position.into(),
                    hint: p.hint.map(|h| h as u32),
                })
                .collect(),
        },
        Ok(Err(e)) => IntersectionOutcome::Failed {
            error: match e {
                IntersectionError::NotConverged(_) => "NotConverged",
                IntersectionError::Coincident(_) => "Coincident",
                IntersectionError::Tangential(_) => "Tangential",
                IntersectionError::Unsupported(_) => "Unsupported",
            }
            .to_string(),
            near: e.near().into(),
        },
        Err(bug) => IntersectionOutcome::Bug {
            kind: format!("{:?}", bug.kind),
        },
    }
}

/// The hash of the bits of the result, as 16 hexadecimal digits: per piece its curves, range, ends, contact and
/// deviation, per point its position, parameters, kind and hint; of an error its variant and place; of a bug its kind.
///
/// Decision: the values of the geometric algorithms (the ends, the contact, the kind of a point) are fed as the numbers
/// of their variants here, from the one place that reads a result for a test, instead of giving them a [`BitHash`] of
/// their own, which nothing else needs.
fn hash(x: &Intersected) -> String {
    let mut h = StableHasher::new();
    match &x.result {
        Ok(Ok(found)) => {
            0u64.bit_hash(&mut h);
            (found.pieces.len() as u64).bit_hash(&mut h);
            for p in &found.pieces {
                p.curve.bit_hash(&mut h);
                p.pcurve_a.bit_hash(&mut h);
                p.pcurve_b.bit_hash(&mut h);
                p.t0.bit_hash(&mut h);
                p.t1.bit_hash(&mut h);
                let (kind, start, end) = match p.ends {
                    BranchEnds::Closed => (0u64, 0, 0),
                    BranchEnds::Open(start, end) => (1, start as u64, end as u64),
                };
                [kind, start, end, p.contact as u64]
                    .iter()
                    .for_each(|n| n.bit_hash(&mut h));
                p.deviation.bit_hash(&mut h);
            }
            (found.points.len() as u64).bit_hash(&mut h);
            for p in &found.points {
                p.position.bit_hash(&mut h);
                p.uv_a.bit_hash(&mut h);
                p.uv_b.bit_hash(&mut h);
                let (kind, limit) = match p.kind {
                    PointKind::Touching => (0u64, 0u64),
                    PointKind::Junction => (1, 0),
                    PointKind::Boundary(limit) => (2, limit.map_or(0, |l| l as u64 + 1)),
                    PointKind::Uncertain(region) => (3, region as u64),
                };
                [kind, limit, p.hint.map_or(0, |i| i as u64 + 1)]
                    .iter()
                    .for_each(|n| n.bit_hash(&mut h));
            }
        }
        Ok(Err(e)) => {
            let variant: u64 = match e {
                IntersectionError::NotConverged(_) => 0,
                IntersectionError::Coincident(_) => 1,
                IntersectionError::Tangential(_) => 2,
                IntersectionError::Unsupported(_) => 3,
            };
            [1, variant].iter().for_each(|n: &u64| n.bit_hash(&mut h));
            e.near().bit_hash(&mut h);
        }
        Err(bug) => {
            2u64.bit_hash(&mut h);
            h.write(format!("{:?}", bug.kind).as_bytes());
        }
    }
    format!("{:016x}", h.finish())
}

/// The outcome `o` in a few words: the counts of pieces and points, or the failure.
pub(crate) fn summary(o: &IntersectionOutcome) -> String {
    match o {
        IntersectionOutcome::Intersected { pieces, points } => {
            format!("{} pieces, {} points", pieces.len(), points.len())
        }
        IntersectionOutcome::Failed { error, .. } => format!("fails with {error}"),
        IntersectionOutcome::Bug { kind } => format!("aborts with the bug {kind}"),
    }
}

/// What differs between the new snapshot and the approved one, and the counters that grew beyond their tolerance.
/// Without an approved snapshot the only change is `new`.
fn compare(new: &IntersectionSnapshot, approved: Option<&IntersectionSnapshot>) -> (Vec<String>, Vec<TestFailure>) {
    let Some(old) = approved else {
        return (vec!["new".to_string()], vec![]);
    };
    let mut changes = Vec::new();
    let (was, is) = (summary(&old.outcome), summary(&new.outcome));
    if was != is {
        changes.push(format!("{was} → {is}"));
    }
    if let (
        IntersectionOutcome::Intersected { pieces: before, .. },
        IntersectionOutcome::Intersected { pieces: after, .. },
    ) = (&old.outcome, &new.outcome)
    {
        for (i, (b, a)) in before.iter().zip(after).enumerate() {
            let same = compare_exact(
                b.deviation,
                a.deviation,
                "deviations of two snapshots, written and read back exactly: every change is one to report",
            );
            if same != Ordering::Equal {
                changes.push(format!("piece {i}: deviation {} → {}", b.deviation, a.deviation));
            }
        }
    }
    if new.hash != old.hash {
        changes.push(format!("hash {} → {}", old.hash, new.hash));
    }
    let (counter_changes, failures) = compare_counters(&new.counters, &old.counters);
    changes.extend(counter_changes);
    (changes, failures)
}

/// The file of a test of an intersection as written; see the module.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct IntersectionFile {
    pub(crate) description: String,
    #[serde(default)]
    pub(crate) through: Vec<[f64; 3]>,
    #[serde(default)]
    pub(crate) touching: Vec<usize>,
    #[serde(default)]
    pub(crate) known: Vec<KnownFile>,
    pub(crate) a: FaceFile,
    pub(crate) b: FaceFile,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) expect: Option<ExpectFile>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) budget: Option<toml::Table>,
}

impl IntersectionFile {
    /// The hints of the file as the intersection takes them: `through`, the known branches built and `touching`.
    ///
    /// # Errors
    /// A text for the developer if a curve of a known branch cannot be built.
    fn hints(&self) -> Result<Hints, String> {
        let known = self
            .known
            .iter()
            .enumerate()
            .map(|(i, k)| k.build().map_err(|e| format!("the known branch {i}: {e}")))
            .collect::<Result<Vec<_>, _>>()?;
        Ok(Hints {
            through: self.through.iter().map(|&p| Vec3::from(p)).collect(),
            known,
            touching: self.touching.clone(),
        })
    }

    /// The indices the file gives that do not lie in `through`: of `touching` and of the ends of the known branches.
    /// They break a precondition of the intersection; a file with one is refused when it is read.
    fn indices_outside_through(&self) -> Vec<usize> {
        let ends = self.known.iter().flat_map(|k| k.ends.into_iter().flatten());
        self.touching
            .iter()
            .copied()
            .chain(ends)
            .filter(|&i| i >= self.through.len())
            .collect()
    }
}

/// A known branch as written: its curve in space, its curves in both parameter planes over the same parameter, its
/// range, the indices of its ends in `through` (none: closed), its contact and its deviation.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct KnownFile {
    pub(crate) curve: CurveFile,
    pub(crate) pcurve_a: Curve2File,
    pub(crate) pcurve_b: Curve2File,
    pub(crate) range: [f64; 2],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) ends: Option<[usize; 2]>,
    #[serde(default)]
    pub(crate) contact: ContactFile,
    #[serde(default)]
    pub(crate) deviation: f64,
}

impl KnownFile {
    /// The branch.
    ///
    /// # Errors
    /// A text for the developer if a curve cannot be built.
    fn build(&self) -> Result<IntersectionBranch, String> {
        Ok(IntersectionBranch {
            curve: self.curve.build()?,
            pcurve_a: self.pcurve_a.build()?,
            pcurve_b: self.pcurve_b.build()?,
            t0: self.range[0],
            t1: self.range[1],
            ends: match self.ends {
                Some([start, end]) => BranchEnds::Open(start, end),
                None => BranchEnds::Closed,
            },
            contact: match self.contact {
                ContactFile::Transversal => Contact::Transversal,
                ContactFile::Tangential => Contact::Tangential,
            },
            deviation: self.deviation,
        })
    }
}

/// The contact of a known branch as written.
#[derive(Clone, Copy, Debug, Default, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub(crate) enum ContactFile {
    #[default]
    Transversal,
    Tangential,
}

/// One face as written: its surface, the polygon in its parameter plane with the holes, the facing.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct FaceFile {
    pub(crate) surface: SurfaceFile,
    pub(crate) facing: FacingFile,
    pub(crate) polygon: Vec<[f64; 2]>,
    #[serde(default)]
    pub(crate) holes: Vec<Vec<[f64; 2]>>,
}

/// The facing as written.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub(crate) enum FacingFile {
    Outward,
    Inward,
}

impl From<FacingFile> for Facing {
    fn from(f: FacingFile) -> Facing {
        match f {
            FacingFile::Outward => Facing::Outward,
            FacingFile::Inward => Facing::Inward,
        }
    }
}

/// A surface as written; see the module.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub(crate) enum SurfaceFile {
    Plane {
        origin: [f64; 3],
        axis: [f64; 3],
        #[serde(skip_serializing_if = "Option::is_none")]
        x: Option<[f64; 3]>,
    },
    Cylinder {
        origin: [f64; 3],
        axis: [f64; 3],
        #[serde(skip_serializing_if = "Option::is_none")]
        x: Option<[f64; 3]>,
        radius: f64,
    },
    Cone {
        origin: [f64; 3],
        axis: [f64; 3],
        #[serde(skip_serializing_if = "Option::is_none")]
        x: Option<[f64; 3]>,
        radius: f64,
        half_angle: f64,
    },
    Sphere {
        origin: [f64; 3],
        axis: [f64; 3],
        #[serde(skip_serializing_if = "Option::is_none")]
        x: Option<[f64; 3]>,
        radius: f64,
    },
    Torus {
        origin: [f64; 3],
        axis: [f64; 3],
        #[serde(skip_serializing_if = "Option::is_none")]
        x: Option<[f64; 3]>,
        major: f64,
        minor: f64,
    },
    Nurbs {
        degree: [usize; 2],
        u_knots: Vec<f64>,
        v_knots: Vec<f64>,
        points: Vec<Vec<[f64; 3]>>,
        #[serde(default)]
        weights: Vec<Vec<f64>>,
        #[serde(default)]
        periodic: [bool; 2],
    },
    Blend {
        left: Box<SupportFile>,
        right: Box<SupportFile>,
        edge: CurveFile,
        radius: RadiusFile,
        range: [f64; 2],
    },
    Extrusion {
        profile: CurveFile,
        direction: [f64; 3],
    },
    Sweep {
        profile: CurveFile,
        spine: CurveFile,
        binormal: [f64; 3],
        #[serde(default)]
        at: f64,
        #[serde(default)]
        twist: f64,
    },
    Loft {
        sections: Vec<SectionFile>,
        nodes: Vec<f64>,
    },
    #[serde(rename = "guided_loft")]
    GuidedLoft {
        sections: Vec<SectionFile>,
        nodes: Vec<f64>,
        guidance: GuidanceFile,
    },
}

/// A support of a blend as written: the side of its normal on which the centre lies, and its surface.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct SupportFile {
    pub(crate) side: SideFile,
    pub(crate) surface: SurfaceFile,
}

/// The side of the normal of a support as written.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(rename_all = "lowercase")]
pub(crate) enum SideFile {
    Positive,
    Negative,
}

/// A section of a loft as written: its curve and the map from the parameter of the loft across onto it.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct SectionFile {
    pub(crate) curve: CurveFile,
    pub(crate) map: MapFile,
}

/// The map of a section as written: affine between the parameters of its ends, or the cubic of its ends and slopes.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(untagged)]
pub(crate) enum MapFile {
    Affine([f64; 2]),
    Hermite {
        t_start: f64,
        t_end: f64,
        slope_start: f64,
        slope_end: f64,
    },
}

impl From<MapFile> for SectionMap {
    fn from(m: MapFile) -> SectionMap {
        match m {
            MapFile::Affine([t_start, t_end]) => SectionMap::Affine { t_start, t_end },
            MapFile::Hermite {
                t_start,
                t_end,
                slope_start,
                slope_end,
            } => SectionMap::Hermite {
                t_start,
                t_end,
                slope_start,
                slope_end,
            },
        }
    }
}

/// What a guided loft follows, as written.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub(crate) enum GuidanceFile {
    Ring {
        guide: GuideFile,
        centres: Vec<[f64; 3]>,
        normals: Vec<[f64; 3]>,
    },
    Span {
        anchors: Vec<AnchorFile>,
        normals: Vec<[f64; 3]>,
        between: [usize; 2],
        fractions: [f64; 2],
    },
}

/// An anchor of a stretch of a guided loft as written: a guide, or the points of a vertex that stays.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub(crate) enum AnchorFile {
    Guide {
        chain: Vec<ChainPieceFile>,
        #[serde(default)]
        closed: bool,
        parameters: Vec<f64>,
    },
    Kept {
        points: Vec<[f64; 3]>,
    },
}

/// The guide of a ring of a guided loft as written: the pieces of its chain, whether it is closed, and per section the
/// parameter of the chain where it meets the section.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct GuideFile {
    pub(crate) chain: Vec<ChainPieceFile>,
    #[serde(default)]
    pub(crate) closed: bool,
    pub(crate) parameters: Vec<f64>,
}

/// A piece of the chain of a guide as written.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ChainPieceFile {
    pub(crate) curve: CurveFile,
    pub(crate) range: [f64; 2],
    #[serde(default)]
    pub(crate) reversed: bool,
}

/// A curve in space as written; see the module.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub(crate) enum CurveFile {
    Line {
        origin: [f64; 3],
        direction: [f64; 3],
    },
    Circle {
        origin: [f64; 3],
        axis: [f64; 3],
        #[serde(skip_serializing_if = "Option::is_none")]
        x: Option<[f64; 3]>,
        radius: f64,
    },
    Ellipse {
        origin: [f64; 3],
        axis: [f64; 3],
        #[serde(skip_serializing_if = "Option::is_none")]
        x: Option<[f64; 3]>,
        major: f64,
        minor: f64,
    },
    Nurbs {
        degree: usize,
        knots: Vec<f64>,
        points: Vec<[f64; 3]>,
        #[serde(default)]
        weights: Vec<f64>,
    },
}

/// A curve in a parameter plane as written: a line or a NURBS curve.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(tag = "type", rename_all = "lowercase", deny_unknown_fields)]
pub(crate) enum Curve2File {
    Line {
        origin: [f64; 2],
        direction: [f64; 2],
    },
    Nurbs {
        degree: usize,
        knots: Vec<f64>,
        points: Vec<[f64; 2]>,
        #[serde(default)]
        weights: Vec<f64>,
    },
}

/// The radius of a blend as written: constant, or growing linearly from the first value at the start of the edge to
/// the second at its end, along the arc length.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(untagged)]
pub(crate) enum RadiusFile {
    Constant(f64),
    Linear([f64; 2]),
}

/// The hard expectations as written: the counts of the pieces, of the closed ones among them and of the points, and
/// the curves of the closed form.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ExpectFile {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) pieces: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) closed: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) points: Option<usize>,
    /// The regions the intersection of the surfaces leaves undecided, which the intersection of the faces drops beside
    /// them; without it none.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) uncertain: Option<usize>,
    /// The error the intersection of the faces must fail with (e.g. `NotConverged` at an undecided region inside a
    /// face), instead of the counts; without it the intersection must not fail.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub(crate) error: Option<String>,
    #[serde(default)]
    pub(crate) curves: Vec<ExpectedCurveFile>,
}

/// A curve of the closed form of an intersection as written: the curve over its range.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct ExpectedCurveFile {
    pub(crate) curve: CurveFile,
    pub(crate) range: [f64; 2],
}

/// The number of equal steps of the parameter at which a piece is compared with the curves of the closed form and a
/// curve of the closed form with the pieces, its ends included: dense enough that a piece missing a part of a curve
/// longer than a sixty-fourth of it is seen, few enough for a check in every run.
const CLOSED_FORM_SAMPLES: usize = 64;

impl ExpectFile {
    /// The failures of the expectations against `outcome`: a count that differs, or no result at all.
    fn violations(&self, outcome: &IntersectionOutcome) -> Vec<TestFailure> {
        if let Some(expected) = &self.error {
            return match outcome {
                IntersectionOutcome::Failed { error, .. } if error == expected => Vec::new(),
                other => vec![failure(format!(
                    "{} instead of failing with {expected}",
                    summary(other)
                ))],
            };
        }
        let IntersectionOutcome::Intersected { pieces, points } = outcome else {
            return vec![failure("there is no intersection to count".to_string())];
        };
        let closed = pieces.iter().filter(|p| p.ends == PieceEnds::Closed).count();
        [
            ("pieces", self.pieces, pieces.len()),
            ("closed pieces", self.closed, closed),
            ("points", self.points, points.len()),
        ]
        .into_iter()
        .filter_map(|(what, expected, got)| {
            expected
                .filter(|&n| n != got)
                .map(|n| failure(format!("{got} {what} instead of {n}")))
        })
        .collect()
    }

    /// The failures of the curves of the closed form against the intersection `found` with the tolerance `tol`: every
    /// piece lies within the tolerance of one of the curves, and every curve within the tolerance of the pieces, both
    /// at [`CLOSED_FORM_SAMPLES`] steps. None without curves.
    ///
    /// # Errors
    /// A text for the developer if a curve cannot be built.
    fn closed_form(&self, found: &FaceIntersection, tol: f64) -> Result<Vec<TestFailure>, String> {
        if self.curves.is_empty() {
            return Ok(Vec::new());
        }
        let curves = self
            .curves
            .iter()
            .map(|c| Ok((c.curve.build()?, c.range)))
            .collect::<Result<Vec<_>, String>>()?;
        let mut failures = Vec::new();
        for (i, piece) in found.pieces.iter().enumerate() {
            let off = part_bounds(piece.t0, piece.t1, CLOSED_FORM_SAMPLES)
                .map(|t| piece.curve.eval(t))
                .find(|&p| !curves.iter().any(|(c, [t0, t1])| within(c.project(p, *t0, *t1).1, tol)));
            if let Some(p) = off {
                failures.push(failure(format!("the piece {i} leaves the closed form at {p:?}")));
            }
        }
        for (k, (curve, [t0, t1])) in curves.iter().enumerate() {
            let missed = part_bounds(*t0, *t1, CLOSED_FORM_SAMPLES)
                .map(|t| curve.eval(t))
                .find(|&p| {
                    !found
                        .pieces
                        .iter()
                        .any(|piece| within(piece.curve.project(p, piece.t0, piece.t1).1, tol))
                });
            if let Some(p) = missed {
                failures.push(failure(format!(
                    "no piece passes the curve {k} of the closed form at {p:?}"
                )));
            }
        }
        Ok(failures)
    }
}

/// True if the distance `d` of a point from a curve is within the tolerance `tol`, a value at it included: a measured
/// distance against the tolerance of the intersection.
fn within(d: f64, tol: f64) -> bool {
    match classify(d, tol) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The frame at `origin` with the axis `axis` and the hint `x` for its x axis; without a hint the x axis of the world,
/// or its y axis where `axis` is parallel to it.
///
/// # Errors
/// A text for the developer if the axis is zero or parallel to the hint.
fn frame(origin: [f64; 3], axis: [f64; 3], x: Option<[f64; 3]>) -> Result<Frame, String> {
    let (origin, z) = (Vec3::from(origin), Vec3::from(axis));
    if equal_exact(&z, &Vec3::ZERO, "an axis as a test file gives it, checked as given") {
        return Err("an axis is not zero".to_string());
    }
    match x {
        Some(x) => {
            Frame::new(origin, z, Vec3::from(x)).ok_or_else(|| format!("the hint {x:?} is parallel to {axis:?}"))
        }
        None => Frame::new(origin, z, Vec3::X)
            .or_else(|| Frame::new(origin, z, Vec3::Y))
            .ok_or_else(|| format!("no frame about {axis:?}")),
    }
}

/// The unit vector along `v` as a test file gives it.
///
/// # Errors
/// A text for the developer naming `what` if `v` is zero.
fn unit(v: [f64; 3], what: &str) -> Result<Vec3, String> {
    Vec3::from(v)
        .normalized()
        .ok_or_else(|| format!("the {what} is not zero"))
}

/// The knots of a NURBS of `degree` as a test file gives them: complete and clamped, or one period of a `periodic`
/// direction.
///
/// # Errors
/// A text for the developer if they are no valid knot vector of that degree.
fn knots(degree: usize, k: &[f64], periodic: bool) -> Result<Arc<KnotVector>, String> {
    KnotVector::new(degree, k.to_vec(), periodic)
        .map(Arc::new)
        .map_err(|e| format!("the knots {k:?}: {e:?}"))
}

impl SurfaceFile {
    /// The surface; a blend surface is the procedural one, fitted over the range of its edge.
    ///
    /// Decision: a blend is always built as [`BlendSurface`], also where [`Surface::blend`] would fold it to a cylinder
    /// or a torus: the analytic surfaces have tests of their own type, and the procedural surface is the one whose
    /// intersections the blends of the kernel spend their time in. Likewise an extrusion, a sweep, a loft and a guided
    /// loft are built as what they are, also where a closed form describes the same surface.
    ///
    /// # Errors
    /// A text for the developer if the data do not make a surface: an axis parallel to its hint, knots or points of a
    /// NURBS that do not fit, a blend without a cross section, a support of a blend that is not analytic, a direction
    /// that is zero, counts of a loft that differ. Data that break a precondition of a procedural surface (a guide
    /// that misses its sections) abort its constructor, which the test reports as a bug of building its sheets.
    pub(crate) fn build(&self) -> Result<Surface, String> {
        Ok(match *self {
            SurfaceFile::Plane { origin, axis, x } => Surface::Plane(Plane::new(frame(origin, axis, x)?)),
            SurfaceFile::Cylinder {
                origin,
                axis,
                x,
                radius,
            } => Surface::Cylinder(Cylinder::new(frame(origin, axis, x)?, radius)),
            SurfaceFile::Cone {
                origin,
                axis,
                x,
                radius,
                half_angle,
            } => Surface::Cone(Cone::new(frame(origin, axis, x)?, radius, half_angle)),
            SurfaceFile::Sphere {
                origin,
                axis,
                x,
                radius,
            } => Surface::Sphere(Sphere::new(frame(origin, axis, x)?, radius)),
            SurfaceFile::Torus {
                origin,
                axis,
                x,
                major,
                minor,
            } => Surface::Torus(Torus::new(frame(origin, axis, x)?, major, minor)),
            SurfaceFile::Nurbs {
                degree,
                ref u_knots,
                ref v_knots,
                ref points,
                ref weights,
                periodic,
            } => {
                let nurbs = NurbsSurface::new(
                    knots(degree[0], u_knots, periodic[0])?,
                    knots(degree[1], v_knots, periodic[1])?,
                    points.iter().flatten().map(|&p| Vec3::from(p)).collect(),
                    weights.iter().flatten().copied().collect(),
                )
                .map_err(|e| format!("the NURBS: {e:?}"))?;
                Surface::Nurbs(Arc::new(nurbs))
            }
            SurfaceFile::Blend {
                ref left,
                ref right,
                ref edge,
                ref radius,
                range,
            } => {
                let edge = edge.build()?;
                let start = edge.eval(range[0]);
                let mut supports = Vec::with_capacity(2);
                let mut seeds = [Vec2::ZERO; 2];
                for (i, support) in [left, right].into_iter().enumerate() {
                    let surface = support.surface.build()?;
                    seeds[i] = surface
                        .uv_of(start, Vec2::ZERO)
                        .ok_or("a support of a blend is an analytic surface")?;
                    let side = match support.side {
                        SideFile::Positive => NormalSide::Positive,
                        SideFile::Negative => NormalSide::Negative,
                    };
                    supports.push(BlendSupport::Surface(surface, side));
                }
                let law = match *radius {
                    RadiusFile::Constant(r) => Law::Constant(r),
                    RadiusFile::Linear([r0, r1]) => {
                        Law::linear(vec![Sample { at: 0.0, value: r0 }, Sample { at: 1.0, value: r1 }])
                    }
                };
                let right = supports.pop().expect("two supports");
                let left = supports.pop().expect("two supports");
                let blend = BlendSurface::new(
                    left,
                    right,
                    Arc::new(BlendSection::Circular(law)),
                    edge,
                    range[0],
                    range[1],
                    BlendStart::Edge(seeds),
                )
                .map_err(|e| format!("the blend: {e:?}"))?;
                Surface::Blend(Arc::new(blend))
            }
            SurfaceFile::Extrusion { ref profile, direction } => Surface::Extrusion(Arc::new(ExtrusionSurface::new(
                profile.build()?,
                unit(direction, "direction of an extrusion")?,
            ))),
            SurfaceFile::Sweep {
                ref profile,
                ref spine,
                binormal,
                at,
                twist,
            } => Surface::Sweep(Arc::new(SweepSurface::new(
                profile.build()?,
                spine.build()?,
                unit(binormal, "binormal of a sweep")?,
                at,
                Twist::Rate(twist),
            ))),
            SurfaceFile::Loft {
                ref sections,
                ref nodes,
            } => Surface::Loft(Arc::new(loft(sections, nodes)?)),
            SurfaceFile::GuidedLoft {
                ref sections,
                ref nodes,
                ref guidance,
            } => Surface::GuidedLoft(Arc::new(GuidedLoftSurface::new(
                loft(sections, nodes)?,
                guidance.build()?,
            ))),
        })
    }
}

/// The loft through `sections` at the parameters `nodes` along it.
///
/// # Errors
/// A text for the developer if a curve cannot be built or the counts differ.
fn loft(sections: &[SectionFile], nodes: &[f64]) -> Result<LoftSurface, String> {
    if sections.len() != nodes.len() {
        return Err(format!(
            "a loft of {} sections has as many nodes, not {}",
            sections.len(),
            nodes.len()
        ));
    }
    let sections = sections
        .iter()
        .map(|s| Ok(LoftSection::new(s.curve.build()?, s.map.into())))
        .collect::<Result<Vec<_>, String>>()?;
    Ok(LoftSurface::new(sections, LoftBlend::new(nodes)))
}

impl GuidanceFile {
    /// The guidance.
    ///
    /// # Errors
    /// A text for the developer if a curve or a normal cannot be built.
    fn build(&self) -> Result<LoftGuidance, String> {
        let normals = |n: &[[f64; 3]]| {
            n.iter()
                .map(|&v| unit(v, "normal of a section"))
                .collect::<Result<Vec<_>, _>>()
        };
        Ok(match self {
            GuidanceFile::Ring {
                guide: g,
                centres,
                normals: n,
            } => LoftGuidance::Ring {
                guide: guide(&g.chain, g.closed, &g.parameters)?,
                centres: centres.iter().map(|&c| Vec3::from(c)).collect(),
                normals: normals(n)?,
            },
            GuidanceFile::Span {
                anchors,
                normals: n,
                between,
                fractions,
            } => LoftGuidance::Span {
                anchors: anchors
                    .iter()
                    .map(|a| {
                        Ok(match a {
                            AnchorFile::Guide {
                                chain,
                                closed,
                                parameters,
                            } => LoftAnchor::Guide(guide(chain, *closed, parameters)?),
                            AnchorFile::Kept { points } => {
                                LoftAnchor::Kept(points.iter().map(|&p| Vec3::from(p)).collect())
                            }
                        })
                    })
                    .collect::<Result<Vec<_>, String>>()?,
                normals: normals(n)?,
                between: *between,
                fractions: *fractions,
            },
        })
    }
}

/// The guide along the pieces `chain`, closed or not, meeting the sections at `parameters` of the chain.
///
/// # Errors
/// A text for the developer if a curve cannot be built or the chain is empty.
fn guide(chain: &[ChainPieceFile], closed: bool, parameters: &[f64]) -> Result<LoftGuide, String> {
    if chain.is_empty() {
        return Err("the chain of a guide has a piece".to_string());
    }
    let pieces = chain
        .iter()
        .map(|p| Ok(ChainPiece::new(p.curve.build()?, p.range[0], p.range[1], p.reversed)))
        .collect::<Result<Vec<_>, String>>()?;
    Ok(LoftGuide {
        chain: CurveChain::new(pieces, closed),
        parameters: parameters.to_vec(),
        alone: None,
    })
}

impl CurveFile {
    /// The curve.
    ///
    /// # Errors
    /// A text for the developer if a direction or an axis is zero or parallel to its hint, or the knots or points of
    /// a NURBS do not fit.
    fn build(&self) -> Result<Curve, String> {
        Ok(match *self {
            CurveFile::Line { origin, direction } => {
                Curve::Line(Line::new(Vec3::from(origin), unit(direction, "direction of a line")?))
            }
            CurveFile::Circle {
                origin,
                axis,
                x,
                radius,
            } => Curve::Circle(Circle::new(frame(origin, axis, x)?, radius)),
            CurveFile::Ellipse {
                origin,
                axis,
                x,
                major,
                minor,
            } => Curve::Ellipse(Ellipse::new(frame(origin, axis, x)?, major, minor)),
            CurveFile::Nurbs {
                degree,
                knots: ref k,
                ref points,
                ref weights,
            } => Curve::Nurbs(Arc::new(
                NurbsCurve::new(
                    knots(degree, k, false)?,
                    points.iter().map(|&p| Vec3::from(p)).collect(),
                    weights.clone(),
                )
                .map_err(|e| format!("the NURBS curve: {e:?}"))?,
            )),
        })
    }
}

impl Curve2File {
    /// The curve in the parameter plane.
    ///
    /// # Errors
    /// A text for the developer if a direction is zero, or the knots or points of a NURBS do not fit.
    fn build(&self) -> Result<PCurve, String> {
        Ok(match *self {
            Curve2File::Line { origin, direction } => {
                let d = Vec2::from(direction);
                if equal_exact(&d, &Vec2::ZERO, "a direction as a test file gives it, checked as given") {
                    return Err("the direction of a line in a parameter plane is not zero".to_string());
                }
                PCurve::Line2(Line2::new(Vec2::from(origin), d))
            }
            Curve2File::Nurbs {
                degree,
                knots: ref k,
                ref points,
                ref weights,
            } => PCurve::Nurbs2(Arc::new(
                NurbsCurve2::new(
                    knots(degree, k, false)?,
                    points.iter().map(|&p| Vec2::from(p)).collect(),
                    weights.clone(),
                )
                .map_err(|e| format!("the NURBS curve in a parameter plane: {e:?}"))?,
            )),
        })
    }
}

/// How [`IntersectionFile::mapped`] changes the data of a file: its points in space and its directions. A rigid motion
/// moves both; a disturbance of the points leaves the directions. Scalars (radii, angles, knots, weights, ranges) and
/// everything in a parameter plane stay.
pub(crate) trait FileMap {
    /// The new place of the point `p`.
    fn point(&mut self, p: [f64; 3]) -> [f64; 3];

    /// The new direction of `d`.
    fn direction(&mut self, d: [f64; 3]) -> [f64; 3];
}

impl FileMap for Transform {
    fn point(&mut self, p: [f64; 3]) -> [f64; 3] {
        self.apply_point(Vec3::from(p)).into()
    }

    fn direction(&mut self, d: [f64; 3]) -> [f64; 3] {
        self.apply_vector(Vec3::from(d)).into()
    }
}

impl IntersectionFile {
    /// The file with every point and direction in space changed by `map`, in the order the file lists them: the
    /// points of `through`, the curves of the known branches, the surfaces of a and b and the curves of the closed
    /// form. A hint of the x axis of a frame that the file leaves out becomes the axis the frame takes, changed, so
    /// that a rigid motion moves the frame with the surface.
    pub(crate) fn mapped(&self, map: &mut impl FileMap) -> IntersectionFile {
        IntersectionFile {
            description: self.description.clone(),
            through: self.through.iter().map(|&p| map.point(p)).collect(),
            touching: self.touching.clone(),
            known: self
                .known
                .iter()
                .map(|k| KnownFile {
                    curve: k.curve.mapped(map),
                    ..k.clone()
                })
                .collect(),
            a: self.a.mapped(map),
            b: self.b.mapped(map),
            expect: self.expect.as_ref().map(|e| ExpectFile {
                curves: e
                    .curves
                    .iter()
                    .map(|c| ExpectedCurveFile {
                        curve: c.curve.mapped(map),
                        range: c.range,
                    })
                    .collect(),
                ..e.clone()
            }),
            budget: self.budget.clone(),
        }
    }
}

impl FaceFile {
    /// The face on its surface changed by `map` ([`IntersectionFile::mapped`]); the polygon in the parameter plane
    /// stays.
    pub(crate) fn mapped(&self, map: &mut impl FileMap) -> FaceFile {
        FaceFile {
            surface: self.surface.mapped(map),
            ..self.clone()
        }
    }
}

/// The hint of the x axis of the frame at `origin` about `axis` changed by `map`: `x`, or without it the axis the
/// frame takes ([`frame`]); empty where the frame cannot be built, which building the surface reports.
fn mapped_x(map: &mut impl FileMap, origin: [f64; 3], axis: [f64; 3], x: Option<[f64; 3]>) -> Option<[f64; 3]> {
    let x = x.or_else(|| frame(origin, axis, None).ok().map(|f| f.x().into()))?;
    Some(map.direction(x))
}

impl SurfaceFile {
    /// The surface changed by `map` ([`IntersectionFile::mapped`]).
    pub(crate) fn mapped(&self, map: &mut impl FileMap) -> SurfaceFile {
        match *self {
            SurfaceFile::Plane { origin, axis, x } => SurfaceFile::Plane {
                x: mapped_x(map, origin, axis, x),
                origin: map.point(origin),
                axis: map.direction(axis),
            },
            SurfaceFile::Cylinder {
                origin,
                axis,
                x,
                radius,
            } => SurfaceFile::Cylinder {
                x: mapped_x(map, origin, axis, x),
                origin: map.point(origin),
                axis: map.direction(axis),
                radius,
            },
            SurfaceFile::Cone {
                origin,
                axis,
                x,
                radius,
                half_angle,
            } => SurfaceFile::Cone {
                x: mapped_x(map, origin, axis, x),
                origin: map.point(origin),
                axis: map.direction(axis),
                radius,
                half_angle,
            },
            SurfaceFile::Sphere {
                origin,
                axis,
                x,
                radius,
            } => SurfaceFile::Sphere {
                x: mapped_x(map, origin, axis, x),
                origin: map.point(origin),
                axis: map.direction(axis),
                radius,
            },
            SurfaceFile::Torus {
                origin,
                axis,
                x,
                major,
                minor,
            } => SurfaceFile::Torus {
                x: mapped_x(map, origin, axis, x),
                origin: map.point(origin),
                axis: map.direction(axis),
                major,
                minor,
            },
            SurfaceFile::Nurbs {
                degree,
                ref u_knots,
                ref v_knots,
                ref points,
                ref weights,
                periodic,
            } => SurfaceFile::Nurbs {
                degree,
                u_knots: u_knots.clone(),
                v_knots: v_knots.clone(),
                points: points
                    .iter()
                    .map(|row| row.iter().map(|&p| map.point(p)).collect())
                    .collect(),
                weights: weights.clone(),
                periodic,
            },
            SurfaceFile::Blend {
                ref left,
                ref right,
                ref edge,
                ref radius,
                range,
            } => SurfaceFile::Blend {
                left: Box::new(left.mapped(map)),
                right: Box::new(right.mapped(map)),
                edge: edge.mapped(map),
                radius: radius.clone(),
                range,
            },
            SurfaceFile::Extrusion { ref profile, direction } => SurfaceFile::Extrusion {
                profile: profile.mapped(map),
                direction: map.direction(direction),
            },
            SurfaceFile::Sweep {
                ref profile,
                ref spine,
                binormal,
                at,
                twist,
            } => SurfaceFile::Sweep {
                profile: profile.mapped(map),
                spine: spine.mapped(map),
                binormal: map.direction(binormal),
                at,
                twist,
            },
            SurfaceFile::Loft {
                ref sections,
                ref nodes,
            } => SurfaceFile::Loft {
                sections: sections.iter().map(|s| s.mapped(map)).collect(),
                nodes: nodes.clone(),
            },
            SurfaceFile::GuidedLoft {
                ref sections,
                ref nodes,
                ref guidance,
            } => SurfaceFile::GuidedLoft {
                sections: sections.iter().map(|s| s.mapped(map)).collect(),
                nodes: nodes.clone(),
                guidance: guidance.mapped(map),
            },
        }
    }
}

impl SupportFile {
    /// The support changed by `map` ([`IntersectionFile::mapped`]).
    fn mapped(&self, map: &mut impl FileMap) -> SupportFile {
        SupportFile {
            side: self.side,
            surface: self.surface.mapped(map),
        }
    }
}

impl SectionFile {
    /// The section changed by `map` ([`IntersectionFile::mapped`]).
    fn mapped(&self, map: &mut impl FileMap) -> SectionFile {
        SectionFile {
            curve: self.curve.mapped(map),
            map: self.map,
        }
    }
}

impl GuidanceFile {
    /// The guidance changed by `map` ([`IntersectionFile::mapped`]).
    fn mapped(&self, map: &mut impl FileMap) -> GuidanceFile {
        match self {
            GuidanceFile::Ring {
                guide,
                centres,
                normals,
            } => GuidanceFile::Ring {
                guide: guide.mapped(map),
                centres: centres.iter().map(|&c| map.point(c)).collect(),
                normals: normals.iter().map(|&n| map.direction(n)).collect(),
            },
            GuidanceFile::Span {
                anchors,
                normals,
                between,
                fractions,
            } => GuidanceFile::Span {
                anchors: anchors.iter().map(|a| a.mapped(map)).collect(),
                normals: normals.iter().map(|&n| map.direction(n)).collect(),
                between: *between,
                fractions: *fractions,
            },
        }
    }
}

impl AnchorFile {
    /// The anchor changed by `map` ([`IntersectionFile::mapped`]).
    fn mapped(&self, map: &mut impl FileMap) -> AnchorFile {
        match self {
            AnchorFile::Guide {
                chain,
                closed,
                parameters,
            } => AnchorFile::Guide {
                chain: chain.iter().map(|p| p.mapped(map)).collect(),
                closed: *closed,
                parameters: parameters.clone(),
            },
            AnchorFile::Kept { points } => AnchorFile::Kept {
                points: points.iter().map(|&p| map.point(p)).collect(),
            },
        }
    }
}

impl GuideFile {
    /// The guide changed by `map` ([`IntersectionFile::mapped`]).
    fn mapped(&self, map: &mut impl FileMap) -> GuideFile {
        GuideFile {
            chain: self.chain.iter().map(|p| p.mapped(map)).collect(),
            closed: self.closed,
            parameters: self.parameters.clone(),
        }
    }
}

impl ChainPieceFile {
    /// The piece of the chain changed by `map` ([`IntersectionFile::mapped`]).
    fn mapped(&self, map: &mut impl FileMap) -> ChainPieceFile {
        ChainPieceFile {
            curve: self.curve.mapped(map),
            range: self.range,
            reversed: self.reversed,
        }
    }
}

impl CurveFile {
    /// The curve changed by `map` ([`IntersectionFile::mapped`]).
    pub(crate) fn mapped(&self, map: &mut impl FileMap) -> CurveFile {
        match *self {
            CurveFile::Line { origin, direction } => CurveFile::Line {
                origin: map.point(origin),
                direction: map.direction(direction),
            },
            CurveFile::Circle {
                origin,
                axis,
                x,
                radius,
            } => CurveFile::Circle {
                x: mapped_x(map, origin, axis, x),
                origin: map.point(origin),
                axis: map.direction(axis),
                radius,
            },
            CurveFile::Ellipse {
                origin,
                axis,
                x,
                major,
                minor,
            } => CurveFile::Ellipse {
                x: mapped_x(map, origin, axis, x),
                origin: map.point(origin),
                axis: map.direction(axis),
                major,
                minor,
            },
            CurveFile::Nurbs {
                degree,
                ref knots,
                ref points,
                ref weights,
            } => CurveFile::Nurbs {
                degree,
                knots: knots.clone(),
                points: points.iter().map(|&p| map.point(p)).collect(),
                weights: weights.clone(),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_errors::BugKind;
    use pm_protocol::testing::{FeatureCounters, PartTestReport, Verdict};

    use super::*;
    use crate::budget::Timing;

    /// A fresh directory below the temporary directory of the system for one test, with a directory `ssi` in it.
    fn directory(test: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("pm-testing-ssi-{test}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(dir.join("ssi")).expect("a temporary directory");
        dir
    }

    /// A square from −`size` to `size` on the plane through `origin` with the normal `axis`, as a face of a file.
    fn square(origin: &str, axis: &str, size: f64) -> String {
        format!(
            "facing = \"outward\"\npolygon = [[{n:?}, {n:?}], [{size:?}, {n:?}], [{size:?}, {size:?}], [{n:?}, {size:?}]]\n\
             surface = {{ type = \"plane\", origin = {origin}, axis = {axis} }}\n",
            n = -size
        )
    }

    /// The file of two squares of `size` about the origin, the first in z = 0, the second in x = 0, with `extra` at its
    /// end: they cross in the line x = z = 0 from y = −size to size.
    fn crossing(size: f64, extra: &str) -> String {
        format!(
            "description = \"two squares that cross\"\n[a]\n{}[b]\n{}{extra}",
            square("[0.0, 0.0, 0.0]", "[0.0, 0.0, 1.0]", size),
            square("[0.0, 0.0, 0.0]", "[1.0, 0.0, 0.0]", size)
        )
    }

    /// The tests below `dir`, with the file `text` as `ssi/<name>.ssi.toml`.
    fn written(dir: &Path, name: &str, text: &str) -> Vec<IntersectionTest> {
        fs::write(dir.join(format!("ssi/{name}{INTERSECTION_EXTENSION}")), text).expect("writes");
        IntersectionTest::discover(dir).expect("reads")
    }

    #[test]
    fn the_grid_finds_a_missed_branch_and_a_piece_where_the_surfaces_do_not_cross() {
        let dir = directory("grid");
        let tests = written(&dir, "cross", &crossing(1.0, ""));
        let (world, [a, b]) = tests[0].sheets().expect("sheets");
        let (a, b) = (world.face(a), world.face(b));
        let found = a.intersect(b, &Hints::default()).expect("intersects");
        let grid = SignGrid::of(a, b, 33).expect("a plane has a signed distance");
        assert!(!grid.changes().is_empty());
        assert!(grid.missed(&found).is_empty(), "{:?}", grid.missed(&found));
        // Nothing where the squares cross: every change of sign is missed.
        let nothing = grid.missed(&FaceIntersection::default());
        assert_eq!(nothing.len(), 1, "{nothing:?}");
        assert!(nothing[0].reason.contains("changes of the sign"));
        // A piece half a unit off the line where they cross, along the parameter u of b: missed both ways.
        let (start, end) = (Vec2::new(-1.0, 0.5), Vec2::new(1.0, 0.5));
        let (p, q) = (b.surface().eval(start.x, start.y), b.surface().eval(end.x, end.y));
        // Both of unit speed, over the length 2 of the side of the square.
        let line = Line2::new(start, (end - start) * 0.5);
        let off = FaceIntersection {
            pieces: vec![FacePiece {
                curve: Curve::Line(Line::new(p, (q - p) * 0.5)),
                pcurve_a: PCurve::Line2(line),
                pcurve_b: PCurve::Line2(line),
                t0: 0.0,
                t1: 2.0,
                ends: BranchEnds::Closed,
                contact: Contact::Transversal,
                deviation: 0.0,
                known: None,
            }],
            ..FaceIntersection::default()
        };
        let missed = grid.missed(&off);
        assert_eq!(missed.len(), 2, "{missed:?}");
        assert!(missed[1].reason.contains("the piece 0 runs"));
        // Touching along it, the piece says nothing the signs could see.
        let touching = FaceIntersection {
            pieces: vec![FacePiece {
                contact: Contact::Tangential,
                ..off.pieces[0].clone()
            }],
            ..FaceIntersection::default()
        };
        assert_eq!(grid.missed(&touching).len(), 1);
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_moved_pair_is_the_same_test_moved() {
        let dir = directory("moved");
        let tests = written(&dir, "cross", &crossing(1.0, ""));
        let motion = Transform::from_rotation(Vec3::new(1.0, 2.0, 3.0), 0.7)
            .then(&Transform::from_translation(Vec3::new(5.0, -2.0, 1.0)));
        let moved = IntersectionTest::generated("moved".to_string(), tests[0].file.mapped(&mut motion.clone()));
        let [(w, [a, b]), (v, [c, d])] = [&tests[0], &moved].map(|t| t.sheets().expect("sheets"));
        let x = w.face(a).intersect(w.face(b), &Hints::default()).expect("intersects");
        let y = v.face(c).intersect(v.face(d), &Hints::default()).expect("intersects");
        let places = Places::of(w.face(a), w.face(b));
        let given = Topology::of(&[(&x).into()], &places).expect("a topology");
        let other = Topology::of(&[(&y).into()], &Places::of(v.face(c), v.face(d))).expect("a topology");
        given
            .matches(&other.moved(&motion.inverse()), places.tol, true)
            .expect("the same moved back");
        assert!(
            given.matches(&other, places.tol, true).is_err(),
            "not without moving back"
        );
        // A frame without a hint of its x axis moves with its surface.
        let p = Vec2::new(0.3, -0.4);
        let [e, f] = [(&w, b), (&v, d)].map(|(w, f)| w.face(f).surface().eval(p.x, p.y));
        assert!(motion.apply_point(e).coincides(f, 1e-12));
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn an_empty_intersection_is_one_where_the_sign_of_the_distance_does_not_change() {
        let dir = directory("empty");
        let apart = format!(
            "description = \"two parallel squares apart\"\n[a]\n{}[b]\n{}",
            square("[0.0, 0.0, 0.0]", "[0.0, 0.0, 1.0]", 1.0),
            square("[0.0, 0.0, 1.0]", "[0.0, 0.0, 1.0]", 1.0)
        );
        let tests = written(&dir, "apart", &apart);
        let runner = TestRunner::new(dir.clone(), Timing::Reported);
        let result = runner.run_intersection(&tests[0]);
        assert!(result.failures.is_empty(), "{:?}", result.failures);
        // The crossing squares taken for empty: the sign changes across their line.
        let crossing = written(&dir, "cross", &crossing(1.0, ""));
        let cross = crossing.iter().find(|t| t.name.ends_with("cross")).expect("the test");
        let nothing = Intersected {
            result: Ok(Ok(FaceIntersection::default())),
            record: None,
            nanos: 0,
        };
        assert_eq!(proven_empty(cross, &nothing).len(), 1);
        assert!(proven_empty(&tests[0], &nothing).is_empty());
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn tests_of_intersections_are_found_by_their_extension_and_named_by_their_path() {
        let dir = directory("discover");
        fs::write(dir.join("ssi/b.ssi.toml"), crossing(1.0, "")).expect("writes");
        fs::write(dir.join("ssi/a.ssi.toml"), crossing(2.0, "")).expect("writes");
        fs::write(dir.join("ssi/c.test.toml"), "description = \"a part test\"\n").expect("writes");
        let tests = IntersectionTest::discover(&dir).expect("reads");
        let names: Vec<&str> = tests.iter().map(|t| t.name.as_str()).collect();
        assert_eq!(names, ["ssi/a", "ssi/b"]);
        assert_eq!(tests[0].description, "two squares that cross");
        assert_eq!(tests[0].snapshot_path(&dir), dir.join("ssi/a.snap.json"));
        assert!(tests[0].matches(&[]) && tests[0].matches(&["ssi".to_string()]));
        assert!(!tests[0].matches(&["ssi/b".to_string()]));
        fs::write(dir.join("ssi/a.ssi.toml"), crossing(2.0, "unknown = 1\n")).expect("writes");
        assert!(matches!(
            IntersectionTest::discover(&dir),
            Err(DiscoveryError::Expectations(..))
        ));
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn two_crossing_squares_meet_in_one_piece_that_its_snapshot_keeps() {
        let dir = directory("crossing");
        let tests = written(&dir, "cross", &crossing(1.0, "[expect]\npieces = 1\npoints = 2\n"));
        let runner = TestRunner::new(dir.clone(), Timing::Reported);
        let result = runner.run_intersection(&tests[0]);
        assert_eq!(result.verdict, Verdict::Changed, "{:?}", result.failures);
        assert_eq!(result.changes, ["new"]);
        assert_eq!(result.times.len(), 1);
        assert_eq!(result.times[0].feature, INTERSECT);
        let snapshot = result.snapshot.clone().expect("a snapshot");
        let IntersectionOutcome::Intersected { pieces, points } = &snapshot.outcome else {
            panic!("an intersection: {:?}", snapshot.outcome);
        };
        assert_eq!((pieces.len(), points.len()), (1, 2));
        assert_eq!(pieces[0].samples.len(), PIECE_SAMPLES + 1);
        for p in &pieces[0].samples {
            assert!(
                p[0].abs() < 1e-12 && p[2].abs() < 1e-12 && p[1].abs() <= 1.0 + 1e-12,
                "{p:?}"
            );
        }
        assert_eq!(snapshot.counters.len(), 1);
        assert_eq!(snapshot.counters[0].feature, INTERSECT);
        let counted = |name: &str| snapshot.counters[0].counters.get(name).copied();
        assert_eq!(counted("FaceIntersections"), Some(1), "one intersection of faces");
        assert_eq!(counted("SurfaceIntersections"), Some(1), "of their surfaces, once");
        let report = PartTestReport {
            tests: Vec::new(),
            intersections: vec![result],
        };
        assert_eq!(runner.approve(&report, false).expect("writes"), 1);
        let again = runner.run_intersection(&tests[0]);
        assert_eq!(again.verdict, Verdict::Unchanged, "{:?}", again.changes);
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_budget_bounds_the_counters_and_the_one_time_of_the_intersection() {
        let dir = directory("budget");
        let tests = written(
            &dir,
            "cross",
            &crossing(1.0, "[budget]\nface_intersections = 0\ntime_ms = 1000.0\n"),
        );
        assert_eq!(tests[0].budget.times, vec![(INTERSECT.to_string(), 1000.0)]);
        let result = TestRunner::new(dir.clone(), Timing::Reported).run_intersection(&tests[0]);
        assert_eq!(result.verdict, Verdict::Failed);
        assert_eq!(
            result.failures[0].reason,
            "FaceIntersections: 1, more than its budget of 0"
        );
        assert_eq!(result.counter_budgets[0].count, 1);
        assert_eq!(result.times[0].budget, Some(1000.0));
        let refused = crossing(1.0, "[budget]\n[budget.time_ms]\nIntersect = 1.0\n");
        fs::write(dir.join("ssi/cross.ssi.toml"), refused).expect("writes");
        assert!(matches!(
            IntersectionTest::discover(&dir),
            Err(DiscoveryError::Expectations(..))
        ));
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn known_branches_and_touching_points_are_hints_and_indices_beyond_through_are_refused() {
        let dir = directory("hints");
        // The line x = z = 0 from y = −1 to 1, known: the piece is taken over, not traced.
        let known = "through = [[0.0, -1.0, 0.0], [0.0, 1.0, 0.0]]\ntouching = []\n[[known]]\n\
                     curve = { type = \"line\", origin = [0.0, -1.0, 0.0], direction = [0.0, 1.0, 0.0] }\n\
                     pcurve_a = { type = \"line\", origin = [0.0, -1.0], direction = [0.0, 1.0] }\n\
                     pcurve_b = { type = \"nurbs\", degree = 1, knots = [0.0, 0.0, 2.0, 2.0], \
                     points = [[-1.0, 0.0], [1.0, 0.0]] }\n\
                     range = [0.0, 2.0]\nends = [0, 1]\ncontact = \"transversal\"\n";
        let text = format!(
            "description = \"two squares that cross\"\n{known}[a]\n{}[b]\n{}",
            square("[0.0, 0.0, 0.0]", "[0.0, 0.0, 1.0]", 1.0),
            square("[0.0, 0.0, 0.0]", "[1.0, 0.0, 0.0]", 1.0)
        );
        let tests = written(&dir, "known", &text);
        let hints = tests[0].hints().expect("hints");
        assert_eq!((hints.through.len(), hints.known.len()), (2, 1));
        assert_eq!(hints.known[0].ends, BranchEnds::Open(0, 1));
        let (world, [a, b]) = tests[0].sheets().expect("sheets");
        let x = world.face(a).intersect(world.face(b), &hints).expect("an intersection");
        assert_eq!(x.pieces.len(), 1);
        assert_eq!(x.pieces[0].known, Some(0));
        for (given, refused) in [
            ("touching = []\n", "touching = [2]\n"),
            ("ends = [0, 1]\n", "ends = [0, 2]\n"),
        ] {
            fs::write(dir.join("ssi/known.ssi.toml"), text.replacen(given, refused, 1)).expect("writes");
            assert!(
                matches!(IntersectionTest::discover(&dir), Err(DiscoveryError::Expectations(..))),
                "{refused}"
            );
        }
        fs::remove_dir_all(&dir).expect("removes");
    }

    /// The face of a file over the square [0, 1]² of the parameter plane on the surface `surface`, written inline.
    fn unit_face(surface: &str) -> String {
        format!(
            "facing = \"outward\"\npolygon = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]\n[{{face}}.surface]\n\
             {surface}"
        )
    }

    #[test]
    fn extrusions_sweeps_lofts_and_guided_lofts_are_built_as_what_they_are() {
        let dir = directory("procedural");
        let quarter = "{ type = \"circle\", origin = [0.0, 0.0, 0.0], axis = [0.0, 0.0, 1.0], radius = 2.0 }";
        let at = |z: f64| {
            format!(
                "{{ curve = {{ type = \"circle\", origin = [0.0, 0.0, {z:?}], axis = [0.0, 0.0, 1.0], \
                 radius = 3.0 }}, map = [0.0, {PI:?}] }}"
            )
        };
        let surfaces = [
            (
                format!("type = \"extrusion\"\nprofile = {quarter}\ndirection = [0.0, 0.0, 2.0]\n"),
                "extrusion",
            ),
            (
                format!(
                    "type = \"sweep\"\nprofile = {quarter}\nspine = {{ type = \"line\", origin = [0.0, 0.0, 0.0], \
                     direction = [0.0, 0.0, 1.0] }}\nbinormal = [0.0, 1.0, 0.0]\ntwist = 0.1\n"
                ),
                "sweep",
            ),
            (
                format!(
                    "type = \"loft\"\nsections = [{}, {}]\nnodes = [0.0, 2.0]\n",
                    at(0.0),
                    at(2.0)
                ),
                "loft",
            ),
            (
                format!(
                    "type = \"guided_loft\"\nsections = [{}, {}]\nnodes = [0.0, 2.0]\n\
                     [{{face}}.surface.guidance]\ntype = \"span\"\nnormals = [[0.0, 0.0, 1.0], [0.0, 0.0, 1.0]]\n\
                     between = [0, 1]\nfractions = [0.0, 1.0]\n\
                     [[{{face}}.surface.guidance.anchors]]\ntype = \"guide\"\nparameters = [0.0, 2.0]\n\
                     chain = [{{ curve = {{ type = \"line\", origin = [3.0, 0.0, 0.0], direction = [0.0, 0.0, 1.0] }}, \
                     range = [0.0, 2.0] }}]\n\
                     [[{{face}}.surface.guidance.anchors]]\ntype = \"kept\"\n\
                     points = [[-3.0, 0.0, 0.0], [-3.0, 0.0, 2.0]]\n",
                    at(0.0),
                    at(2.0)
                ),
                "guided loft",
            ),
        ];
        for (surface, kind) in surfaces {
            let text = format!(
                "description = \"a procedural surface and a plane\"\n[a]\n{}[b]\n{}",
                unit_face(&surface).replace("{face}", "a"),
                square("[0.0, 0.0, 1.0]", "[0.0, 0.0, 1.0]", 10.0)
            );
            let tests = written(&dir, "procedural", &text);
            let (world, [a, _]) = tests[0].sheets().unwrap_or_else(|e| panic!("{kind}: {e}"));
            let built = match world.face(a).surface() {
                Surface::Extrusion(_) => "extrusion",
                Surface::Sweep(_) => "sweep",
                Surface::Loft(_) => "loft",
                Surface::GuidedLoft(_) => "guided loft",
                other => panic!("{kind}: built as {other}"),
            };
            assert_eq!(built, kind);
        }
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_range_is_divided_at_the_middle_of_its_longer_side() {
        let range = |x0: f64, y0: f64, x1: f64, y1: f64| Box2::new(Vec2::new(x0, y0), Vec2::new(x1, y1));
        let wide = range(0.0, -1.0, 10.0, 1.0);
        let split = Split::of(wide);
        assert_eq!((split.axis, split.at), (0, 5.0));
        assert_eq!(
            split.halves(wide),
            [range(0.0, -1.0, 5.0, 1.0), range(5.0, -1.0, 10.0, 1.0)]
        );
        let tall = Split::of(range(0.0, 0.0, 1.0, 4.0));
        assert_eq!((tall.axis, tall.at), (1, 2.0));
        // On a tie u.
        assert_eq!(Split::of(range(0.0, 0.0, 2.0, 2.0)).axis, 0);
    }

    /// The point `p` of an intersection, on no hint.
    fn point(p: Vec3, kind: PointKind) -> IntersectionPoint {
        IntersectionPoint {
            position: p,
            uv_a: Vec2::ZERO,
            uv_b: Vec2::ZERO,
            kind,
            hint: None,
        }
    }

    /// An intersection of faces of the pieces from `from` through `via` to `to` (quadratic curves through `via` at the
    /// middle of their range) between its points, or of a closed piece where `from` and `to` are the same, and the
    /// points `Touching` of `touches`.
    fn pieces(ends: &[(Vec3, Vec3, Vec3)], touches: &[Vec3]) -> FaceIntersection {
        let mut x = FaceIntersection::default();
        let knots = Arc::new(KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("clamped knots"));
        for &(from, via, to) in ends {
            // The quadratic Bézier curve through `via` at the middle: B(1/2) = (P₀ + 2 P₁ + P₂) / 4. A closed piece is
            // only counted; its curve runs straight from `from` to `via`.
            let (control, end) = if from == to {
                ((from + via) * 0.5, via)
            } else {
                (via * 2.0 - (from + to) * 0.5, to)
            };
            let curve = NurbsCurve::new(knots.clone(), vec![from, control, end], Vec::new()).expect("a quadratic");
            let piece_ends = if from == to {
                BranchEnds::Closed
            } else {
                x.points.push(point(from, PointKind::Boundary(None)));
                x.points.push(point(to, PointKind::Boundary(None)));
                BranchEnds::Open(x.points.len() - 2, x.points.len() - 1)
            };
            x.pieces.push(FacePiece {
                curve: Curve::Nurbs(Arc::new(curve)),
                pcurve_a: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
                pcurve_b: PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X)),
                t0: 0.0,
                t1: 1.0,
                ends: piece_ends,
                contact: Contact::Transversal,
                deviation: 0.0,
                known: None,
            });
        }
        x.points.extend(touches.iter().map(|&p| point(p, PointKind::Touching)));
        x
    }

    #[test]
    fn the_pieces_of_two_halves_joined_at_the_split_have_the_topology_of_the_whole() {
        const TOL: f64 = 1e-5;
        // The points of the fixture have no parameters: one place on a plane.
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        ));
        let places = Places {
            surfaces: [&plane, &plane],
            tol: TOL,
        };
        let topology = |parts: &[&FaceIntersection]| {
            let ends: Vec<Ends<'_>> = parts.iter().map(|&x| x.into()).collect();
            Topology::of(&ends, &places).expect("a topology")
        };
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let (p, q, r) = (at(0.0, 0.0), at(1.0, 0.0), at(2.0, 0.0));
        let whole = topology(&[&pieces(&[(p, q, r)], &[])]);
        let (low, high) = (
            pieces(&[(p, at(0.5, 0.0), q)], &[]),
            pieces(&[(q, at(1.5, 0.0), r)], &[]),
        );
        let halves = topology(&[&low, &high]);
        assert_eq!(halves.edges.len(), 1);
        assert!(whole.matches(&halves, TOL, true).is_ok());
        // A gap at the split: the halves end apart, two pieces where the whole has one.
        let apart = pieces(&[(at(1.0, 1e-3), at(1.5, 0.0), r)], &[]);
        assert!(whole.matches(&topology(&[&low, &apart]), TOL, true).is_err());
        // A loop across the split: two pieces of the halves that close.
        let (s, t) = (at(1.0, 1.0), at(1.0, -1.0));
        let loop_halves = topology(&[
            &pieces(&[(s, at(0.0, 0.0), t)], &[]),
            &pieces(&[(t, at(2.0, 0.0), s)], &[]),
        ]);
        assert_eq!((loop_halves.closed, loop_halves.edges.len()), (1, 0));
        assert!(
            topology(&[&pieces(&[(p, q, p)], &[])])
                .matches(&loop_halves, TOL, true)
                .is_ok()
        );
        // A piece along the line of the split, in both halves, is one piece.
        let along = pieces(&[(s, q, t)], &[]);
        let both = topology(&[&along, &along]);
        assert_eq!((both.closed, both.edges.len()), (0, 1));
        assert!(topology(&[&along]).matches(&both, TOL, true).is_ok());
        // Points `Touching` count only where asked for.
        let touched = topology(&[&pieces(&[(p, q, r)], &[s])]);
        assert!(touched.matches(&halves, TOL, false).is_ok());
        assert!(touched.matches(&halves, TOL, true).is_err());
    }

    #[test]
    fn the_pieces_are_compared_with_the_closed_form_both_ways() {
        let dir = directory("closed-form");
        let line = |x: f64, from: f64, length: f64| {
            format!(
                "[[expect.curves]]\ncurve = {{ type = \"line\", origin = [{x:?}, {from:?}, 0.0], \
                 direction = [0.0, 1.0, 0.0] }}\n\
                 range = [0.0, {length:?}]\n"
            )
        };
        let expect = |curves: &str| format!("[expect]\npieces = 1\nclosed = 0\npoints = 2\n{curves}");
        // The line x = z = 0 from y = −1 to 1, the closed form of the crossing.
        let tests = written(&dir, "cross", &crossing(1.0, &expect(&line(0.0, -1.0, 2.0))));
        let runner = TestRunner::new(dir.clone(), Timing::Reported);
        assert!(runner.run_intersection(&tests[0]).failures.is_empty());
        // A closed form beside the piece: the piece leaves it, and no piece passes it.
        let tests = written(&dir, "cross", &crossing(1.0, &expect(&line(0.01, -1.0, 2.0))));
        let reasons: Vec<String> = runner
            .run_intersection(&tests[0])
            .failures
            .into_iter()
            .map(|f| f.reason)
            .collect();
        assert_eq!(reasons.len(), 2, "{reasons:?}");
        assert!(
            reasons[0].starts_with("the piece 0 leaves the closed form"),
            "{reasons:?}"
        );
        assert!(reasons[1].starts_with("no piece passes the curve 0"), "{reasons:?}");
        // A closed form longer than the piece: the piece lies on it, but does not cover it.
        let tests = written(&dir, "cross", &crossing(1.0, &expect(&line(0.0, -1.0, 3.0))));
        let reasons: Vec<String> = runner
            .run_intersection(&tests[0])
            .failures
            .into_iter()
            .map(|f| f.reason)
            .collect();
        assert_eq!(reasons.len(), 1, "{reasons:?}");
        assert!(reasons[0].starts_with("no piece passes the curve 0"), "{reasons:?}");
        let tests = written(&dir, "cross", &crossing(1.0, "[expect]\nclosed = 1\n"));
        assert_eq!(
            runner.run_intersection(&tests[0]).failures[0].reason,
            "0 closed pieces instead of 1"
        );
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_count_other_than_expected_fails() {
        let dir = directory("expect");
        let tests = written(&dir, "cross", &crossing(1.0, "[expect]\npieces = 2\n"));
        let result = TestRunner::new(dir.clone(), Timing::Reported).run_intersection(&tests[0]);
        assert_eq!(result.verdict, Verdict::Failed);
        assert_eq!(result.failures[0].reason, "1 pieces instead of 2");
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_surface_that_cannot_be_built_fails_the_test_without_a_snapshot() {
        let dir = directory("broken");
        let text = crossing(1.0, "").replacen(
            "axis = [0.0, 0.0, 1.0]",
            "axis = [0.0, 0.0, 1.0], x = [0.0, 0.0, 2.0]",
            1,
        );
        let tests = written(&dir, "broken", &text);
        let result = TestRunner::new(dir.clone(), Timing::Reported).run_intersection(&tests[0]);
        assert_eq!(result.verdict, Verdict::Failed);
        assert!(result.snapshot.is_none());
        assert!(
            result.failures[0].reason.starts_with("the surface of a:"),
            "{:?}",
            result.failures
        );
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn traced_branches_are_bounded_quintic_data_and_closed_forms_are_not_checked() {
        // A flat bilinear NURBS patch in z = 0 against the plane x = 0.5: traced (no closed form takes a NURBS), one
        // open piece across the patch, its data quintic, C2, bounded at both ends.
        let dir = directory("data");
        let patch = "facing = \"outward\"\npolygon = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]\n\
                     surface = { type = \"nurbs\", degree = [1, 1], u_knots = [0.0, 0.0, 1.0, 1.0], \
                     v_knots = [0.0, 0.0, 1.0, 1.0], \
                     points = [[[0.0, 0.0, 0.0], [0.0, 1.0, 0.0]], [[1.0, 0.0, 0.0], [1.0, 1.0, 0.0]]] }\n";
        let text = format!(
            "description = \"a patch and a plane\"\n[a]\n{patch}[b]\n{}",
            square("[0.5, 0.0, 0.0]", "[1.0, 0.0, 0.0]", 2.0)
        );
        let tests = written(&dir, "data", &text);
        let main = intersect(&tests[0], TraceLevel::Off).expect("sheets");
        let Ok(Ok(found)) = &main.result else {
            panic!("the patch and the plane intersect");
        };
        assert_eq!(found.pieces.len(), 1, "{found:?}");
        let piece = &found.pieces[0];
        assert!(matches!(piece.curve, Curve::Nurbs(_)), "traced, so data");
        assert_eq!(data_violation(piece), None);
        assert!(data_of_branches(&main).is_empty());
        // The same curve continued at its ends, as a NURBS built from its knots and points: no data of an open branch.
        let Curve::Nurbs(curve) = &piece.curve else {
            unreachable!("checked above")
        };
        let continued = NurbsCurve::new(curve.knots().clone(), curve.points().to_vec(), Vec::new()).expect("regular");
        let unbounded = FacePiece {
            curve: Curve::Nurbs(Arc::new(continued)),
            ..piece.clone()
        };
        let reason = data_violation(&unbounded).expect("a violation");
        assert!(reason.contains("not bounded"), "{reason}");
        // On other knots than its curves in the parameter planes.
        let elsewhere = KnotVector::new(
            DATA_DEGREE,
            curve.knots().knots().iter().map(|k| 2.0 * k).collect(),
            false,
        )
        .expect("knots");
        let moved = NurbsCurve::new(Arc::new(elsewhere), curve.points().to_vec(), Vec::new())
            .expect("regular")
            .bounded([DomainLimit::EndOfData; 2]);
        let other_knots = FacePiece {
            curve: Curve::Nurbs(Arc::new(moved)),
            ..piece.clone()
        };
        assert!(
            data_violation(&other_knots)
                .expect("a violation")
                .contains("other knots")
        );
        // A closed form: the line of two crossing squares is no data and is not checked.
        let tests = written(&dir, "cross", &crossing(1.0, ""));
        let main = intersect(&tests[0], TraceLevel::Off).expect("sheets");
        assert!(matches!(&main.result, Ok(Ok(x)) if matches!(x.pieces[0].curve, Curve::Line(_))));
        assert!(data_of_branches(&main).is_empty());
        fs::remove_dir_all(&dir).expect("removes");
    }

    #[test]
    fn a_bug_and_an_error_are_outcomes_with_their_kind() {
        let bug = Intersected {
            result: Err(BugPayload {
                kind: BugKind::Inconsistent,
                module: None,
                objects: Vec::new(),
                detail: String::new(),
            }),
            record: None,
            nanos: 0,
        };
        assert_eq!(
            outcome(&bug),
            IntersectionOutcome::Bug {
                kind: "Inconsistent".to_string()
            }
        );
        let error = Intersected {
            result: Ok(Err(IntersectionError::Tangential(Vec3::new(1.0, 2.0, 3.0)))),
            record: None,
            nanos: 0,
        };
        assert_eq!(
            outcome(&error),
            IntersectionOutcome::Failed {
                error: "Tangential".to_string(),
                near: [1.0, 2.0, 3.0]
            }
        );
        assert_ne!(hash(&bug), hash(&error));
    }

    #[test]
    fn the_comparison_names_the_counts_the_hash_and_the_counters_that_grew() {
        let counters = |n: u64| {
            vec![FeatureCounters {
                feature: INTERSECT.to_string(),
                counters: [("SurfaceEvaluations".to_string(), n)].into(),
            }]
        };
        let old = IntersectionSnapshot {
            test: "ssi/x".to_string(),
            outcome: IntersectionOutcome::Intersected {
                pieces: Vec::new(),
                points: Vec::new(),
            },
            hash: "0".repeat(16),
            counters: counters(100),
        };
        assert_eq!(compare(&old, None), (vec!["new".to_string()], vec![]));
        assert_eq!(compare(&old, Some(&old)), (vec![], vec![]));
        let new = IntersectionSnapshot {
            outcome: IntersectionOutcome::Bug {
                kind: "Inconsistent".to_string(),
            },
            hash: "1".repeat(16),
            counters: counters(120),
            ..old.clone()
        };
        let (changes, failures) = compare(&new, Some(&old));
        assert_eq!(changes[0], "0 pieces, 0 points → aborts with the bug Inconsistent");
        assert!(changes[1].starts_with("hash "));
        assert_eq!(failures.len(), 1);
        assert!(failures[0].counter);
    }
}
