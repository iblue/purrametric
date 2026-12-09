//! The walkthroughs of the documentation: reads the catalogs of test cases, runs every stop through the kernel with the
//! trace at `Full` and its times at `Steps`, checks what each stop must give and its steps against their snapshot, and
//! writes what happened, drawn, as JSON for the pages of the documentation.
//!
//! ```text
//! walkthrough <kernel directory> <output directory> [approve | check]
//! ```
//!
//! The catalogs are `walkthroughs/*.toml` below the kernel, the snapshots `walkthroughs/steps`. With `approve` it
//! writes the snapshots that changed. With `check` it runs every stop for what it checks alone: the times of the steps
//! come from one run at `Steps` instead of the median of [`TIMING_RUNS`], which only the pages of the documentation
//! show. It ends with status 1 if a stop gives something else than its catalog says, if
//! two runs of a stop differ, if a step changed and is not approved, or if an error has neither a case nor an entry
//! `uncovered`. The environment variable `ONLY` restricts it to one catalog.
//!
//! Steps are compared as what they say, not digit by digit: the same text around the same numbers, a count the same,
//! a measured number within 1 % (`STEP_NUMBER_TOLERANCE`). So a snapshot follows the course of an algorithm and
//! not the last digits of a fit.
//!
//! The environment variable `WALKTHROUGH_CODE` lets it reuse the output directory of an earlier run: its value is a
//! key of everything that decides a stop besides its own lines in the catalog and its snapshot, that is the code of
//! the kernel without comments and the parts. A stop that passed under the same key is not run again. Without the
//! variable every stop runs, which is what the test of the catalogs relies on.
#![cfg_attr(
    dylint_lib = "float_comparison",
    allow(
        float_comparison,
        reason = "a tool for the documentation: it sizes drawings and reports runs, and decides nothing of the kernel"
    )
)]

use std::collections::BTreeMap;
use std::fs;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::{Arc, Mutex, PoisonError};

use pm_analysis::{TracedSurface, TracedWorld};
use pm_api::errors::error_view;
use pm_api::file::read_part;
use pm_api::names::NameTable;
use pm_api::{TraceLevel, TraceRecord, TraceSink, monotonic_clock};
use pm_face_algorithms::prelude::*;
use pm_features::{Feature, FeatureError, Part};
use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Hints, IntersectionError, SearchRegion};
use pm_geometry::{
    BlendSection, Curve, CurveEval, Cylinder, Frame, KnotVector, Law, Line, NurbsCurve, NurbsSurface, Plane, Surface,
    Torus,
};
use pm_naming::{Name, Token};
use pm_numerics::{Box2, Box3, LINEAR_RESOLUTION, Vec2, Vec3, cos, sin};
use pm_operations::prelude::*;
use pm_operations::{
    BlendChainSpec, BlendError, BlendOptions, BlendUnsupported, BoundaryEdge, BoundaryFace, BoundarySolid,
    BoundarySpec, OverflowPolicy, Propagation, SectionCourses,
};
use pm_testing::{BugFiles, IntersectionTest};
use pm_topology::{BodyId, Direction, EdgeId, Facing, World};
use pm_trace::{DrawnShape, RenderedValue, Span, Trace, TraceItem, TraceShape, TraceValue};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};

#[derive(Deserialize)]
struct Catalog {
    function: String,
    case: Vec<Case>,
    uncovered: Option<Vec<Uncovered>>,
}

#[derive(Deserialize)]
struct Case {
    id: String,
    title: String,
    group: String,
    why: String,
    part: Option<String>,
    model: Option<String>,
    test: Option<String>,
    #[serde(default)]
    stops: Vec<(f64, String)>,
}

#[derive(Deserialize)]
struct Uncovered {
    error: String,
    reason: String,
}

/// Every code a blend can fail with. The match has no default arm: a new variant does not compile until it is listed.
fn blend_code(e: &BlendError) -> &'static str {
    match e {
        BlendError::LaminarEdge(_) => "Operation.Blend.LaminarEdge",
        BlendError::SlitEdge(_) => "Operation.Blend.SlitEdge",
        BlendError::SmoothEdge(_) => "Operation.Blend.SmoothEdge",
        BlendError::TooSmall(_) => "Operation.Blend.TooSmall",
        BlendError::ChainConflict(_) => "Operation.Blend.ChainConflict",
        BlendError::Consumed(_) => "Operation.Blend.Consumed",
        BlendError::TooBig(..) => "Operation.Blend.TooBig",
        BlendError::CannotRunOut(..) => "Operation.Blend.CannotRunOut",
        BlendError::NoCap(_) => "Operation.Blend.NoCap",
        BlendError::CornerFailed(_) => "Operation.Blend.CornerFailed",
        BlendError::Overflow(..) => "Operation.Blend.Overflow",
        BlendError::CannotExtend(..) => "Operation.Blend.CannotExtend",
        BlendError::ToleranceExceeded(..) => "Operation.Blend.ToleranceExceeded",
        BlendError::BelowMinimumSize(..) => "Operation.Blend.BelowMinimumSize",
        BlendError::Unclosed(_) => "Operation.Blend.Unclosed",
        BlendError::Breakthrough(_) => "Operation.Blend.Breakthrough",
        BlendError::ConsumesBody(_) => "Operation.Blend.ConsumesBody",
        BlendError::SplitsBody(_) => "Operation.Blend.SplitsBody",
        BlendError::NotManifold(_) => "Operation.Blend.NotManifold",
        BlendError::IntersectionFailed(..) => "Operation.Blend.IntersectionFailed",
        BlendError::ControlOffRun(_) => "Operation.Blend.ControlOffRun",
        BlendError::ControlsCoincide(..) => "Operation.Blend.ControlsCoincide",
        BlendError::CourseWithoutLength(_) => "Operation.Blend.CourseWithoutLength",
        BlendError::Unsupported(u) => match u {
            BlendUnsupported::RunOut(_) => "Operation.Blend.Unsupported.RunOut",
            BlendUnsupported::Surface(_) => "Operation.Blend.Unsupported.Surface",
            BlendUnsupported::Overflow(..) => "Operation.Blend.Unsupported.Overflow",
            BlendUnsupported::Support(..) => "Operation.Blend.Unsupported.Support",
            BlendUnsupported::Ring(_) => "Operation.Blend.Unsupported.Ring",
            BlendUnsupported::Vertex(_) => "Operation.Blend.Unsupported.Vertex",
            BlendUnsupported::Strip(_) => "Operation.Blend.Unsupported.Strip",
            BlendUnsupported::Fold(_) => "Operation.Blend.Unsupported.Fold",
            BlendUnsupported::Crease(_) => "Operation.Blend.Unsupported.Crease",
        },
    }
}

const BLEND_CODES: [&str; 32] = [
    "Operation.Blend.LaminarEdge",
    "Operation.Blend.SlitEdge",
    "Operation.Blend.SmoothEdge",
    "Operation.Blend.TooSmall",
    "Operation.Blend.ChainConflict",
    "Operation.Blend.Consumed",
    "Operation.Blend.TooBig",
    "Operation.Blend.CannotRunOut",
    "Operation.Blend.NoCap",
    "Operation.Blend.CornerFailed",
    "Operation.Blend.Overflow",
    "Operation.Blend.CannotExtend",
    "Operation.Blend.ToleranceExceeded",
    "Operation.Blend.BelowMinimumSize",
    "Operation.Blend.Unclosed",
    "Operation.Blend.Breakthrough",
    "Operation.Blend.ConsumesBody",
    "Operation.Blend.SplitsBody",
    "Operation.Blend.NotManifold",
    "Operation.Blend.IntersectionFailed",
    "Operation.Blend.ControlOffRun",
    "Operation.Blend.ControlsCoincide",
    "Operation.Blend.CourseWithoutLength",
    "Operation.Blend.Unsupported.RunOut",
    "Operation.Blend.Unsupported.Surface",
    "Operation.Blend.Unsupported.Overflow",
    "Operation.Blend.Unsupported.Support",
    "Operation.Blend.Unsupported.Ring",
    "Operation.Blend.Unsupported.Vertex",
    "Operation.Blend.Unsupported.Strip",
    "Operation.Blend.Unsupported.Fold",
    "Operation.Blend.Unsupported.Crease",
];

/// The same for an intersection.
fn intersection_code(e: &IntersectionError) -> &'static str {
    match e {
        IntersectionError::NotConverged(_) => "NotConverged",
        IntersectionError::Coincident(_) => "Coincident",
        IntersectionError::Tangential(_) => "Tangential",
        IntersectionError::Unsupported(_) => "Unsupported",
    }
}

const INTERSECTION_CODES: [&str; 4] = ["NotConverged", "Coincident", "Tangential", "Unsupported"];

fn round(x: f64, digits: i32) -> f64 {
    if !x.is_finite() {
        return 0.0;
    }
    let k = pm_numerics::pow(10.0, f64::from(digits));
    (x * k).round() / k
}

fn numbers(xs: &[f64], digits: i32) -> Value {
    json!(xs.iter().map(|&x| round(x, digits)).collect::<Vec<f64>>())
}

fn shape(s: &DrawnShape, digits: i32) -> Value {
    let object = s.object.map(|o| format!("{:?}{}", o.kind, o.index));
    match &s.shape {
        TraceShape::Points(xyz) => json!({"k": "pts", "xyz": numbers(xyz, digits + 2), "o": object}),
        TraceShape::Polyline(xyz) => json!({"k": "line", "xyz": numbers(xyz, digits + 1), "o": object}),
        TraceShape::Segments(xyz) => json!({"k": "seg", "xyz": numbers(xyz, digits + 1), "o": object}),
        TraceShape::Triangles { xyz, normals, indices } => {
            json!({"k": "tri", "xyz": numbers(xyz, digits), "nrm": numbers(normals, 2), "idx": indices, "o": object})
        }
        TraceShape::Frame(_) | TraceShape::Arrow(_) => json!({"k": "none"}),
    }
}

/// The chord of a drawing as a share of the size of the model: a curve looks smooth at the width of a panel.
const DRAWN_CHORD_SHARE: f64 = 0.0016;

/// The largest angle between neighbouring chords of a drawing, in radians: about 18°, which still reads as round.
const DRAWN_ANGLE: f64 = 0.32;

/// The size of a model above which a drawing keeps fewer digits, to stay small.
const COARSE_MODEL_SIZE: f64 = 200.0;

/// The decimal digits of a drawing of a large model.
const COARSE_DIGITS: i32 = 2;

/// The decimal digits of a drawing of a small model.
const FINE_DIGITS: i32 = 3;

#[derive(Clone, Copy)]
struct Quality {
    chord: f64,
    angle: f64,
    digits: i32,
}

impl Quality {
    /// The accuracy of a drawing of a model of this size: fine enough to look smooth, coarse enough to stay small.
    fn of(size: f64) -> Quality {
        let digits = if size > COARSE_MODEL_SIZE {
            COARSE_DIGITS
        } else {
            FINE_DIGITS
        };
        Quality {
            chord: size * DRAWN_CHORD_SHARE,
            angle: DRAWN_ANGLE,
            digits,
        }
    }
}

fn drawn(value: &dyn TraceValue, q: Quality) -> Value {
    let description = value.describe();
    let (role, rest) = description.split_once(": ").unwrap_or(("value", &description));
    match catch_unwind(AssertUnwindSafe(|| RenderedValue::of(value, q.chord, q.angle))) {
        Ok(r) => {
            let shapes: Vec<Value> = r.shapes.iter().map(|s| shape(s, q.digits)).collect();
            json!({"role": role, "text": rest, "shapes": shapes})
        }
        Err(_) => json!({"role": role, "text": rest, "shapes": [], "unrendered": true}),
    }
}

/// The runs at [`TraceLevel::Steps`] per stop whose median is the time of a step: odd for a unique median, and three,
/// as one slow run should not show while a stop stays quick enough to run often.
const TIMING_RUNS: usize = 3;

/// The runs at [`TraceLevel::Steps`] per stop of a run that only checks (`check`): one, which still shows that the
/// trace at `Steps` takes the steps of the trace at `Full`; its times are those of that run.
const CHECK_TIMING_RUNS: usize = 1;

/// The key and the time of every step of a recording.
fn stamps(record: &TraceRecord) -> Vec<(&'static str, u64)> {
    record
        .entries
        .iter()
        .filter_map(|e| match &e.item {
            TraceItem::Event(event) if !event.step.is_empty() => Some((event.step, e.time)),
            _ => None,
        })
        .collect()
}

/// The time of every step of `record` in ms since the start of the call, the median of `runs` runs of `measure`, which
/// record at [`TraceLevel::Steps`]: a recording at `Full` also takes the time its pictures take.
///
/// # Preconditions
/// A run takes the same steps as `record`, which the determinism of the kernel guarantees.
fn times(record: &TraceRecord, runs: usize, mut measure: impl FnMut() -> Option<TraceRecord>) -> Vec<f64> {
    let keys = stamps(record);
    let runs: Vec<Vec<(&'static str, u64)>> = (0..runs).filter_map(|_| measure()).map(|r| stamps(&r)).collect();
    (0..keys.len())
        .map(|i| {
            let mut at: Vec<u64> = runs
                .iter()
                .map(|run| {
                    assert_eq!(
                        run.get(i).map(|s| s.0),
                        Some(keys[i].0),
                        "a timing run differs at step {i}"
                    );
                    run[i].1
                })
                .collect();
            at.sort_unstable();
            at.get(at.len() / 2).map_or(0.0, |&ns| round(ns as f64 / 1e6, 3))
        })
        .collect()
}

fn entries(record: &TraceRecord, q: Quality, times: &[f64]) -> Value {
    let mut steps = times.iter();
    let mut out = Vec::new();
    let mut opened: Vec<u64> = Vec::new();
    for entry in &record.entries {
        match &entry.item {
            TraceItem::Begin(span) => {
                opened.push(entry.time);
                out.push(json!({"t": "begin", "span": span.name()}));
            }
            TraceItem::End(span, counters) => {
                let begin = opened.pop().unwrap_or(entry.time);
                let ms = entry.time.saturating_sub(begin) as f64 / 1e6;
                let counters: Vec<Value> = counters.nonzero().map(|(c, n)| json!([c.name(), n])).collect();
                out.push(json!({"t": "end", "span": span.name(), "ms": round(ms, 3), "counters": counters}));
            }
            TraceItem::Event(event) if !event.step.is_empty() => {
                out.push(json!({
                    "t": "step",
                    "ms": steps.next(),
                    "step": event.step,
                    "text": event.text,
                    "values": event.values.iter().map(|v| drawn(v.as_ref(), q)).collect::<Vec<_>>(),
                }));
            }
            TraceItem::Event(_) => {}
        }
    }
    json!(out)
}

/// The steps of a recording without times, one line each: what a snapshot keeps and what a change of the code shows.
fn fingerprint(record: &TraceRecord) -> String {
    let mut out = String::new();
    for entry in &record.entries {
        if let TraceItem::Event(event) = &entry.item
            && !event.step.is_empty()
        {
            out.push_str(event.step);
            out.push_str(" | ");
            out.push_str(&event.text);
            out.push('\n');
        }
    }
    out
}

/// The share of its size by which a measured number of a step may differ between a run and its snapshot, or between
/// two runs of one stop: 1 %, as the figures of the part tests. A step that runs the same way shows the same numbers
/// far closer; another course of the algorithm changes its counts or its numbers by more.
const STEP_NUMBER_TOLERANCE: f64 = 0.01;

/// A piece of a line of steps: a number, or the text between numbers.
#[derive(Debug, PartialEq)]
enum Piece<'a> {
    Text(&'a str),
    Number(&'a str),
}

/// The line `line` as text and numbers in turn. A number starts at a digit that no letter, digit or underscore
/// precedes (the 2 of `Vec2` and the 1 of `blend.B1` are text), with a minus sign before it that no letter, digit or
/// closing bracket precedes; it goes on over its digits, a fraction and an exponent.
fn pieces(line: &str) -> Vec<Piece<'_>> {
    let bytes = line.as_bytes();
    let word = |c: u8| c.is_ascii_alphanumeric() || c == b'_';
    let digits = |mut at: usize| {
        while at < bytes.len() && bytes[at].is_ascii_digit() {
            at += 1;
        }
        at
    };
    let (mut out, mut text, mut at) = (Vec::new(), 0, 0);
    while at < bytes.len() {
        let starts = bytes[at].is_ascii_digit() && (at == 0 || !word(bytes[at - 1]));
        if !starts {
            at += 1;
            continue;
        }
        let signed = at > 0
            && bytes[at - 1] == b'-'
            && (at == 1 || !(word(bytes[at - 2]) || bytes[at - 2] == b')' || bytes[at - 2] == b']'));
        let start = if signed { at - 1 } else { at };
        let mut end = digits(at);
        if end + 1 < bytes.len() && bytes[end] == b'.' && bytes[end + 1].is_ascii_digit() {
            end = digits(end + 1);
        }
        if end < bytes.len() && (bytes[end] == b'e' || bytes[end] == b'E') {
            let sign = usize::from(end + 1 < bytes.len() && (bytes[end + 1] == b'-' || bytes[end + 1] == b'+'));
            if end + 1 + sign < bytes.len() && bytes[end + 1 + sign].is_ascii_digit() {
                end = digits(end + 1 + sign);
            }
        }
        if text < start {
            out.push(Piece::Text(&line[text..start]));
        }
        out.push(Piece::Number(&line[start..end]));
        (text, at) = (end, end);
    }
    if text < line.len() {
        out.push(Piece::Text(&line[text..]));
    }
    out
}

/// Whether two lines of steps say the same: the same text around the same numbers. A count, a number written without
/// a fraction and an exponent in both lines, is the same number; a measured number, written with one in either line,
/// lies within [`STEP_NUMBER_TOLERANCE`] of the larger of the two, and of 1 for numbers below it.
fn same_line(a: &str, b: &str) -> bool {
    let (a, b) = (pieces(a), pieces(b));
    a.len() == b.len()
        && a.iter().zip(&b).all(|pair| match pair {
            (Piece::Text(x), Piece::Text(y)) => x == y,
            (Piece::Number(x), Piece::Number(y)) => {
                let measured = |n: &str| n.contains(['.', 'e', 'E']);
                x == y
                    || ((measured(x) || measured(y))
                        && x.parse::<f64>().ok().zip(y.parse::<f64>().ok()).is_some_and(|(x, y)| {
                            (x - y).abs() <= STEP_NUMBER_TOLERANCE * x.abs().max(y.abs()).max(1.0)
                        }))
            }
            _ => false,
        })
}

/// The first line in which two prints of steps differ ([`same_line`]), a line only one of them has among them; none
/// if they say the same.
fn first_difference(a: &str, b: &str) -> Option<usize> {
    let (mut a, mut b) = (a.lines(), b.lines());
    let mut line = 0;
    loop {
        match (a.next(), b.next()) {
            (None, None) => return None,
            (Some(x), Some(y)) if same_line(x, y) => line += 1,
            _ => return Some(line),
        }
    }
}

fn counters(record: &TraceRecord) -> Value {
    json!(
        record
            .counters
            .nonzero()
            .map(|(c, n)| json!([c.name(), n]))
            .collect::<Vec<_>>()
    )
}

struct Tagged2(&'static str, Box<dyn TraceValue>);

impl TraceValue for Tagged2 {
    fn describe(&self) -> String {
        format!("{}: {}", self.0, self.1.describe())
    }

    fn render(&self, canvas: &mut pm_trace::TraceCanvas) {
        self.1.render(canvas);
    }
}

#[derive(Default)]
struct Records(Vec<TraceRecord>);

impl TraceSink for Records {
    fn write(&mut self, record: TraceRecord) {
        self.0.push(record);
    }
}

fn bug_sink(name: &str) -> Arc<BugFiles> {
    Arc::new(BugFiles::new(
        std::env::temp_dir().join("pm-walkthrough"),
        name.to_string(),
    ))
}

/// The world before the last fillet of a part.
fn before_fillet(parts: &Path, part: &str) -> World {
    let content = fs::read_to_string(parts.join(format!("{part}.part.json"))).expect("the part file");
    let mut opened = read_part(&content, &pm_font::NoFonts).expect("a valid part file");
    let at = opened
        .features
        .iter()
        .rposition(|f| matches!(f, Feature::Fillet(_)))
        .expect("a fillet");
    opened.rollback = at;
    let mut built = Part::restore(
        bug_sink(part),
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply");
    built.regenerate(0).expect("the part builds up to its fillet");
    built.current().world().clone()
}

/// A built part, every feature.
fn built(parts: &Path, part: &str) -> World {
    let content = fs::read_to_string(parts.join(format!("{part}.part.json"))).expect("the part file");
    let opened = read_part(&content, &pm_font::NoFonts).expect("a valid part file");
    let mut p = Part::restore(
        bug_sink(part),
        opened.features,
        opened.rollback,
        opened.counters,
        opened.variables,
    )
    .expect("the variables of the part apply");
    p.regenerate(0).expect("the part builds");
    p.current().world().clone()
}

fn only_body(world: &World) -> BodyId {
    world.bodies().iter().map(|(b, _)| b).next().expect("a body")
}

fn circular(r: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::circular(Law::Constant(r)))
}

fn chain(edges: Vec<EdgeId>, r: f64) -> BlendChainSpec {
    BlendChainSpec {
        edges,
        section: circular(r),
        skip_unblendable: false,
        courses: SectionCourses::default(),
    }
}

fn size_of(world: &World) -> f64 {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for (v, _) in world.vertices().iter() {
        let p = <[f64; 3]>::from(world.vertex(v).point());
        for i in 0..3 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    let d = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
    pm_numerics::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).max(1.0)
}

/// A block of 60 x 60 whose top is a bicubic NURBS patch, as a boundary.
fn freeform_block() -> (World, [EdgeId; 4], [EdgeId; 4]) {
    const N: usize = 6;
    const L: f64 = 60.0;
    let height = |i: usize, j: usize| {
        let (x, y) = (i as f64 / 5.0, j as f64 / 5.0);
        24.0 + 3.0 * sin(5.0 * x + 0.4) * cos(4.0 * y) + 1.5 * sin(6.0 * y)
    };
    let point = |i: usize, j: usize| Vec3::new(L * i as f64 / 5.0, L * j as f64 / 5.0, height(i, j));
    let knots = || Arc::new(KnotVector::new(3, vec![0., 0., 0., 0., 1., 2., 3., 3., 3., 3.], false).expect("clamped"));
    let mut points = Vec::with_capacity(N * N);
    for i in 0..N {
        for j in 0..N {
            points.push(point(i, j));
        }
    }
    let surface = Surface::Nurbs(Arc::new(
        NurbsSurface::new(knots(), knots(), points, vec![1.0; N * N]).expect("a valid patch"),
    ));
    let boundary = |f: &dyn Fn(usize) -> Vec3| {
        let pts: Vec<Vec3> = (0..N).map(f).collect();
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(knots(), pts, vec![1.0; N]).expect("a valid curve"),
        ))
    };
    let corner = [(0, 0), (5, 0), (5, 5), (0, 5)];
    let mut vertices: Vec<Vec3> = corner
        .iter()
        .map(|&(i, j)| Vec3::new(L * i as f64 / 5.0, L * j as f64 / 5.0, 0.0))
        .collect();
    vertices.extend(corner.iter().map(|&(i, j)| point(i, j)));
    let line = |a: Vec3, b: Vec3| Curve::Line(Line::new(a, (b - a).normalized().expect("distinct points")));
    let mut edges = Vec::new();
    for k in 0..4 {
        edges.push(BoundaryEdge {
            curve: line(vertices[k], vertices[(k + 1) % 4]),
            start: k,
            end: (k + 1) % 4,
        });
    }
    for k in 0..4 {
        edges.push(BoundaryEdge {
            curve: line(vertices[k], vertices[k + 4]),
            start: k,
            end: k + 4,
        });
    }
    edges.push(BoundaryEdge {
        curve: boundary(&|i| point(i, 0)),
        start: 4,
        end: 5,
    });
    edges.push(BoundaryEdge {
        curve: boundary(&|j| point(5, j)),
        start: 5,
        end: 6,
    });
    edges.push(BoundaryEdge {
        curve: boundary(&|i| point(i, 5)),
        start: 7,
        end: 6,
    });
    edges.push(BoundaryEdge {
        curve: boundary(&|j| point(0, j)),
        start: 4,
        end: 7,
    });
    let plane = |origin: Vec3, normal: Vec3, x: Vec3| {
        Surface::Plane(Plane::new(Frame::new(origin, normal, x).expect("a frame")))
    };
    let (along, against) = (Direction::Along, Direction::Against);
    let face = |surface: Surface, lanes: Vec<(usize, Direction)>| BoundaryFace {
        surface,
        facing: Facing::Outward,
        loops: vec![lanes],
        points: Vec::new(),
    };
    let faces = vec![
        face(surface, vec![(8, along), (9, along), (10, against), (11, against)]),
        face(
            plane(Vec3::ZERO, Vec3::new(0.0, -1.0, 0.0), Vec3::X),
            vec![(0, along), (5, along), (8, against), (4, against)],
        ),
        face(
            plane(Vec3::new(L, 0.0, 0.0), Vec3::X, Vec3::Y),
            vec![(1, along), (6, along), (9, against), (5, against)],
        ),
        face(
            plane(Vec3::new(L, L, 0.0), Vec3::Y, Vec3::X),
            vec![(2, along), (7, along), (10, along), (6, against)],
        ),
        face(
            plane(Vec3::new(0.0, L, 0.0), Vec3::new(-1.0, 0.0, 0.0), Vec3::Y),
            vec![(3, along), (4, along), (11, along), (7, against)],
        ),
        face(
            plane(Vec3::ZERO, Vec3::new(0.0, 0.0, -1.0), Vec3::X),
            vec![(3, against), (2, against), (1, against), (0, against)],
        ),
    ];
    let spec = BoundarySpec {
        sheets: Vec::new(),
        vertices,
        edges,
        solids: vec![BoundarySolid { shells: vec![faces] }],
    };
    let mut world = World::new();
    let mut n = 0;
    world
        .import_bodies(&spec, |_| {
            n += 1;
            Some(Name::numbered(None, Token::Body, n))
        })
        .expect("the block imports");
    let find = |world: &World, a: Vec3, b: Vec3| -> EdgeId {
        world
            .edges()
            .iter()
            .map(|(e, _)| e)
            .find(|&e| {
                let (s, t) = (world.edge(e).start(), world.edge(e).end());
                let (Some(s), Some(t)) = (s, t) else { return false };
                let (s, t) = (s.point(), t.point());
                (s.dist(a) < 1e-6 && t.dist(b) < 1e-6) || (s.dist(b) < 1e-6 && t.dist(a) < 1e-6)
            })
            .expect("an edge between the points")
    };
    let c = |k: usize| spec.vertices[k];
    let top = [
        find(&world, c(4), c(5)),
        find(&world, c(5), c(6)),
        find(&world, c(7), c(6)),
        find(&world, c(4), c(7)),
    ];
    let vertical = [
        find(&world, c(0), c(4)),
        find(&world, c(1), c(5)),
        find(&world, c(2), c(6)),
        find(&world, c(3), c(7)),
    ];
    (world, top, vertical)
}

/// A cube of 10 with a slit in its lid: an edge from a corner of the lid into the lid, with both lanes in the lid.
fn slit_block() -> Option<(World, EdgeId)> {
    const L: f64 = 10.0;
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let vertices = vec![
        at(0., 0., 0.),
        at(L, 0., 0.),
        at(L, L, 0.),
        at(0., L, 0.),
        at(0., 0., L),
        at(L, 0., L),
        at(L, L, L),
        at(0., L, L),
        at(4., 4., L),
    ];
    let line = |a: Vec3, b: Vec3| Curve::Line(Line::new(a, (b - a).normalized().expect("distinct points")));
    let pairs = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
        (4, 8),
    ];
    let edges: Vec<BoundaryEdge> = pairs
        .iter()
        .map(|&(s, e)| BoundaryEdge {
            curve: line(vertices[s], vertices[e]),
            start: s,
            end: e,
        })
        .collect();
    let plane = |origin: Vec3, normal: Vec3, x: Vec3| {
        Surface::Plane(Plane::new(Frame::new(origin, normal, x).expect("a frame")))
    };
    let (along, against) = (Direction::Along, Direction::Against);
    let face = |surface: Surface, lanes: Vec<(usize, Direction)>| BoundaryFace {
        surface,
        facing: Facing::Outward,
        loops: vec![lanes],
        points: Vec::new(),
    };
    let faces = vec![
        face(
            plane(at(0., 0., L), Vec3::Z, Vec3::X),
            vec![
                (12, along),
                (12, against),
                (4, along),
                (5, along),
                (6, along),
                (7, along),
            ],
        ),
        face(
            plane(at(0., 0., 0.), Vec3::new(0., 0., -1.), Vec3::X),
            vec![(3, against), (2, against), (1, against), (0, against)],
        ),
        face(
            plane(at(0., 0., 0.), Vec3::new(0., -1., 0.), Vec3::X),
            vec![(0, along), (9, along), (4, against), (8, against)],
        ),
        face(
            plane(at(L, 0., 0.), Vec3::X, Vec3::Y),
            vec![(1, along), (10, along), (5, against), (9, against)],
        ),
        face(
            plane(at(L, L, 0.), Vec3::Y, Vec3::X),
            vec![(2, along), (11, along), (6, against), (10, against)],
        ),
        face(
            plane(at(0., L, 0.), Vec3::new(-1., 0., 0.), Vec3::Y),
            vec![(3, along), (8, along), (7, against), (11, against)],
        ),
    ];
    let spec = BoundarySpec {
        sheets: Vec::new(),
        vertices,
        edges,
        solids: vec![BoundarySolid { shells: vec![faces] }],
    };
    let mut world = World::new();
    let mut n = 0;
    let done = catch_unwind(AssertUnwindSafe(|| {
        world.import_bodies(&spec, |_| {
            n += 1;
            Some(Name::numbered(None, Token::Body, n))
        })
    }));
    if !matches!(done, Ok(Ok(_))) {
        eprintln!("the slit block does not import: {:?}", done.map(|r| r.map(|_| ())));
        return None;
    }
    let slit = world.edges().iter().map(|(e, _)| e).find(|&e| {
        let mut lanes = world.edge(e).lanes();
        match (lanes.next(), lanes.next()) {
            (Some(a), Some(b)) => a.face().id() == b.face().id(),
            _ => false,
        }
    })?;
    Some((world, slit))
}

/// The blend of a model: its world, chains and options.
fn blend_model(parts: &Path, model: &str, r: f64) -> Option<(World, Vec<BlendChainSpec>, BlendOptions)> {
    let plain = BlendOptions::default();
    let no_propagation = BlendOptions {
        propagation: Propagation::None,
        ..BlendOptions::default()
    };
    Some(match model {
        "smooth-edge" => {
            let world = built(parts, "fillet/one-edge-of-a-block");
            let edge = world
                .edges()
                .iter()
                .map(|(e, _)| e)
                .find(|&e| world.edge(e).is_smooth())
                .expect("the round has smooth edges");
            (world, vec![chain(vec![edge], r)], no_propagation)
        }
        "laminar-edge" => {
            let tests = IntersectionTest::discover(parts).expect("the tests");
            let test = tests
                .iter()
                .find(|t| t.name == "ssi/torus-touching-a-plane-with-a-hint")?;
            let (world, [a, _]) = test.sheets().ok()?;
            let edge = world.face(a).lanes().next()?.edge().id();
            (world, vec![chain(vec![edge], r)], plain)
        }
        "slit-edge" => {
            let (world, edge) = slit_block()?;
            (world, vec![chain(vec![edge], r)], no_propagation)
        }
        "chain-conflict" => {
            let world = before_fillet(parts, "fillet/rounded-rim-by-propagation");
            let top = world
                .edges()
                .iter()
                .map(|(e, _)| e)
                .filter(|&e| {
                    let z = |p: Vec3| p.z;
                    world
                        .edge(e)
                        .start()
                        .zip(world.edge(e).end())
                        .is_some_and(|(s, t)| z(s.point()) > 0.5 && (z(s.point()) - z(t.point())).abs() < 1e-9)
                })
                .collect::<Vec<_>>();
            let first = top[0];
            let second = *top[1..]
                .iter()
                .find(|&&e| {
                    world
                        .edge(e)
                        .vertices()
                        .any(|v| world.edge(first).vertices().any(|w| w.id() == v.id()))
                })
                .expect("a neighbour");
            (
                world,
                vec![chain(vec![first], r), chain(vec![second], r * 1.5)],
                no_propagation,
            )
        }
        "corner-radii" => {
            let world = before_fillet(parts, "fillet/corner-of-a-cube");
            let corner = Vec3::new(0.0, 0.0, 10.0);
            let v = world
                .vertices()
                .iter()
                .map(|(v, _)| v)
                .min_by(|a, b| {
                    world
                        .vertex(*a)
                        .point()
                        .dist(corner)
                        .total_cmp(&world.vertex(*b).point().dist(corner))
                })
                .expect("a vertex");
            let edges: Vec<EdgeId> = world.vertex(v).edges().map(|e| e.id()).collect();
            let chains = edges
                .iter()
                .enumerate()
                .map(|(i, &e)| chain(vec![e], r * (1.0 + 0.5 * i as f64)))
                .collect();
            (world, chains, no_propagation)
        }
        "overflow-denied" => {
            let world = before_fillet(parts, "fillet/round-of-an-edge-of-a-cube-r12");
            let edge = world
                .edges()
                .iter()
                .map(|(e, _)| e)
                .find(|&e| {
                    world
                        .edge(e)
                        .start()
                        .zip(world.edge(e).end())
                        .is_some_and(|(s, t)| s.point().z > 9.0 && t.point().z > 9.0)
                })
                .expect("a top edge");
            let options = BlendOptions {
                overflow: OverflowPolicy {
                    cliff: false,
                    notch: false,
                    keep: false,
                    keep_before_rounds: false,
                },
                ..no_propagation
            };
            (world, vec![chain(vec![edge], r)], options)
        }
        "freeform-edge" => {
            let (world, top, _) = freeform_block();
            (world, vec![chain(vec![top[0]], r)], no_propagation)
        }
        "freeform-mitre" => {
            let (world, top, _) = freeform_block();
            (world, vec![chain(top.to_vec(), r)], no_propagation)
        }
        "freeform-cap" => {
            let (world, top, vertical) = freeform_block();
            (world, vec![chain(vec![top[0], top[3], vertical[0]], r)], no_propagation)
        }
        other => panic!("an unknown model {other}"),
    })
}

struct Stopped {
    actual: String,
    detail: String,
    data: Value,
    print: String,
    deterministic: Option<bool>,
}

fn run_blend_model(parts: &Path, model: &str, r: f64, timing_runs: usize) -> Option<Stopped> {
    let run = |level: TraceLevel| {
        let (world, specs, options) = blend_model(parts, model, r)?;
        let mut world = world;
        let body = specs[0]
            .edges
            .first()
            .and_then(|&e| world.edge(e).lanes().next().map(|l| l.face().body().id()))
            .unwrap_or_else(|| only_body(&world));
        let size = size_of(&world);
        let before = world.clone();
        let mut n = 1000;
        let (result, record) = Trace::record(level, model.to_string(), monotonic_clock, || {
            catch_unwind(AssertUnwindSafe(|| {
                world.blend(body, &specs, options.clone(), |_, _| {
                    n += 1;
                    Some(Name::numbered(None, Token::Body, n))
                })
            }))
        });
        Some((result, record.expect("a recording"), size, before))
    };
    let (result, record, size, before) = run(TraceLevel::Full)?;
    let second = run(TraceLevel::Full)?;
    let deterministic = Some(first_difference(&fingerprint(&record), &fingerprint(&second.1)).is_none());
    let at = times(&record, timing_runs, || run(TraceLevel::Steps).map(|r| r.1));
    let q = Quality::of(size);
    let (actual, detail) = match &result {
        Ok(Ok(_)) => ("Built".to_string(), String::new()),
        Ok(Err(failure)) => (blend_code(&failure.error).to_string(), format!("{:?}", failure.error)),
        Err(_) => ("Panic".to_string(), "panic".to_string()),
    };
    let data = json!({
        "actual": actual, "detail": detail, "counters": counters(&record), "entries": entries(&record, q, &at),
        "base": drawn(&Tagged2("world", Box::new(TracedWorld::new(before))), q),
    });
    Some(Stopped {
        actual,
        detail,
        data,
        print: fingerprint(&record),
        deterministic,
    })
}

/// `feature` with the size of its blend changed and its options kept: the size of a fillet, its radius or its chord
/// width ([`pm_features::FilletFeature::with_size`]), that of a chamfer ([`pm_features::ChamferFeature::with_size`]),
/// the one number the stops of a case vary; empty for a feature that is no blend.
fn sized(feature: &Feature, size: f64) -> Option<Feature> {
    match feature {
        Feature::Fillet(f) => Some(Feature::Fillet(f.with_size(size))),
        Feature::Chamfer(f) => Some(Feature::Chamfer(f.with_size(size))),
        _ => None,
    }
}

fn run_part(parts: &Path, part: &str, radius: Option<f64>, timing_runs: usize) -> Stopped {
    let run = |level: TraceLevel| {
        let content = fs::read_to_string(parts.join(format!("{part}.part.json"))).expect("the part file");
        let mut opened = read_part(&content, &pm_font::NoFonts).expect("a valid part file");
        if let Some(size) = radius {
            let at = opened
                .features
                .iter()
                .rposition(|f| matches!(f, Feature::Fillet(_) | Feature::Chamfer(_)))
                .expect("a fillet or a chamfer");
            opened.features[at] = sized(&opened.features[at], size).expect("a fillet or a chamfer");
            opened.rollback = at + 1;
        }
        let mut p = Part::restore(
            bug_sink(part),
            opened.features,
            opened.rollback,
            opened.counters,
            opened.variables,
        )
        .expect("the variables of the part apply");
        let records = Arc::new(Mutex::new(Records::default()));
        p.set_trace(level, Some(records.clone()), monotonic_clock);
        let result = catch_unwind(AssertUnwindSafe(|| p.regenerate(0)));
        p.set_trace(TraceLevel::Off, None, monotonic_clock);
        let mut records = std::mem::take(&mut records.lock().unwrap_or_else(PoisonError::into_inner).0);
        let (actual, detail) = match &result {
            Ok(Ok(())) => ("Built".to_string(), String::new()),
            Ok(Err(failure)) => {
                let code = error_view(&failure.error, &mut NameTable::new()).code;
                let detail = match &failure.error {
                    FeatureError::Internal(report) => format!("{report:?}"),
                    other => format!("{other:?}"),
                };
                (code, detail)
            }
            Err(_) => ("Panic".to_string(), "panic outside the boundary".to_string()),
        };
        let wanted = |r: &TraceRecord| {
            radius.map_or(
                r.entries
                    .iter()
                    .any(|e| matches!(&e.item, TraceItem::Event(x) if x.step == "ssi.failed")),
                |_| {
                    r.entries
                        .iter()
                        .any(|e| matches!(&e.item, TraceItem::Begin(Span::Blend)))
                },
            )
        };
        let position = records.iter().rposition(wanted);
        let record = position.map(|i| records.swap_remove(i));
        let size = p
            .current()
            .world()
            .vertices()
            .iter()
            .next()
            .map_or(100.0, |_| size_of(p.current().world()));
        (actual, detail, record, size, p.current().world().clone())
    };
    let (actual, detail, record, size, world) = run(TraceLevel::Full);
    let q = Quality::of(size);
    let again = run(TraceLevel::Full);
    let deterministic = record
        .as_ref()
        .zip(again.2.as_ref())
        .map(|(a, b)| first_difference(&fingerprint(a), &fingerprint(b)).is_none());
    let data = json!({
        "actual": actual, "detail": detail,
        "counters": record.as_ref().map(counters),
        "entries": record.as_ref().map(|r| entries(r, q, &times(r, timing_runs, || run(TraceLevel::Steps).2))),
        "base": drawn(&Tagged2("world", Box::new(TracedWorld::new(world))), q),
    });
    let print = record.as_ref().map(fingerprint).unwrap_or_default();
    Stopped {
        actual,
        detail,
        data,
        print,
        deterministic,
    }
}

/// `sample`: the polyline of a curve for every chord and angle.
fn sample() -> Value {
    let knots = KnotVector::new(3, vec![0., 0., 0., 0., 1., 2., 3., 4., 4., 4., 4.], false).expect("clamped knots");
    let points = [
        (-34., -8.),
        (-22., 22.),
        (-8., -24.),
        (2., 30.),
        (14., -2.),
        (26., 16.),
        (36., -14.),
    ]
    .map(|(x, y)| Vec3::new(x, y, 0.0));
    let n = points.len();
    let curve = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points.to_vec(), vec![1.0; n]).expect("a valid curve"),
    ));
    let (t0, t1) = (0.0, 4.0);
    let chords = [2.0, 1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01];
    let angles: [Option<f64>; 3] = [None, Some(0.4), Some(0.15)];
    let mut runs = Vec::new();
    for angle in angles {
        for chord in chords {
            let ts = curve.sample(t0, t1, chord, angle);
            let xyz = Vec3::flatten(ts.iter().map(|&t| curve.eval(t)));
            runs.push(
                json!({"chord": chord, "angle": angle, "n": ts.len(), "ts": numbers(&ts, 4), "xyz": numbers(&xyz, 3)}),
            );
        }
    }
    let truth = Vec3::flatten((0..=600).map(|i| curve.eval(4.0 * i as f64 / 600.0)));
    json!({"curve": format!("{curve}"), "chords": chords, "angles": angles, "truth": numbers(&truth, 3), "runs": runs})
}

fn frame(origin: Vec3, z: Vec3, x: Vec3) -> Frame {
    Frame::new(origin, z, x).expect("not parallel")
}

fn plane_at(normal: Vec3, d: f64) -> Surface {
    let x = if normal.z.abs() > 0.9 { Vec3::X } else { Vec3::Z };
    Surface::Plane(Plane::new(frame(normal * d, normal, x)))
}

/// A patch over x in [−10, 10] and y in [−10, 10] with z = k · x² / 100, touching the plane z = 0 along x = 0.
fn parabolic_patch(k: f64) -> Surface {
    let knots_u = Arc::new(KnotVector::new(2, vec![0., 0., 0., 1., 1., 1.], false).expect("clamped"));
    let knots_v = Arc::new(KnotVector::new(1, vec![0., 0., 1., 1.], false).expect("clamped"));
    let mut points = Vec::new();
    for (x, z) in [(-10.0, k), (0.0, -k), (10.0, k)] {
        for y in [-10.0, 10.0] {
            points.push(Vec3::new(x, y, z));
        }
    }
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(knots_u, knots_v, points, vec![1.0; 6]).expect("a valid patch"),
    ))
}

fn wavy_patch() -> Surface {
    let knots = || Arc::new(KnotVector::new(3, vec![0., 0., 0., 0., 1., 2., 3., 3., 3., 3.], false).expect("clamped"));
    let mut points = Vec::new();
    for i in 0..6 {
        for j in 0..6 {
            let (x, y) = (i as f64 * 4.0, j as f64 * 4.0);
            points.push(Vec3::new(x, y, 2.0 * sin(0.6 * x) * cos(0.5 * y)));
        }
    }
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(knots(), knots(), points, vec![1.0; 36]).expect("a valid patch"),
    ))
}

/// The surfaces and regions of a model of an intersection.
fn intersection_model(model: &str, p: f64) -> (Surface, Surface, Box2, Box2, f64) {
    let tau = std::f64::consts::TAU;
    let window = |w: f64| Box2::new(Vec2::new(-w, -w), Vec2::new(w, w));
    let turn = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(tau, tau));
    let axis = frame(Vec3::ZERO, Vec3::Z, Vec3::X);
    match model {
        "plane-plane" => {
            let alpha = p.to_radians();
            (
                plane_at(Vec3::Z, 0.0),
                plane_at(Vec3::new(sin(alpha), 0.0, cos(alpha)), 1.0),
                window(20.0),
                window(20.0),
                60.0,
            )
        }
        "plane-cylinder" => {
            let alpha = p.to_radians();
            let plane = plane_at(Vec3::new(sin(alpha), 0.0, cos(alpha)), 0.0);
            let cylinder = Surface::Cylinder(Cylinder::new(axis, 6.0));
            (
                plane,
                cylinder,
                window(40.0),
                Box2::new(Vec2::new(0.0, -30.0), Vec2::new(tau, 30.0)),
                80.0,
            )
        }
        "plane-torus" => {
            // The stop −3 stands for the plane perpendicular to the axis at the height 3, the closed form.
            let (alpha, d) = if p < 0.0 { (0.0f64, -p) } else { (30.0f64, p) };
            let alpha = alpha.to_radians();
            let plane = plane_at(Vec3::new(sin(alpha), 0.0, cos(alpha)), d);
            let torus = Surface::Torus(Torus::new(axis, 20.0, 6.0));
            (plane, torus, window(34.0), turn, 60.0)
        }
        "cylinder-torus" => {
            let tilt = 0.5f64;
            let direction = Vec3::new(sin(tilt), 0.0, cos(tilt));
            let cylinder = Surface::Cylinder(Cylinder::new(
                frame(Vec3::new(14.0 + p, 0.0, 0.0), direction, Vec3::Y),
                5.0,
            ));
            let torus = Surface::Torus(Torus::new(axis, 20.0, 6.0));
            (
                cylinder,
                torus,
                Box2::new(Vec2::new(0.0, -40.0), Vec2::new(tau, 40.0)),
                turn,
                60.0,
            )
        }
        "identical-patches" => {
            let patch = wavy_patch();
            let range = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(3.0, 3.0));
            (patch.clone(), patch, range, range, 60.0)
        }
        "parabola-touch" => {
            let range = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
            (plane_at(Vec3::Z, 0.0), parabolic_patch(4.0), window(30.0), range, 60.0)
        }
        "patches-touch" => {
            let range = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
            (parabolic_patch(4.0), parabolic_patch(-p), range, range, 60.0)
        }
        "coincident" => {
            let half = p / 20.0;
            let range = Box2::new(Vec2::new(0.5 - half, 0.5 - half), Vec2::new(0.5 + half, 0.5 + half));
            (
                plane_at(Vec3::Z, 0.0),
                parabolic_patch(0.0),
                window(p * 2.0),
                range,
                p * 3.0,
            )
        }
        "tangential" => {
            let half = p / 20.0;
            let range = Box2::new(Vec2::new(0.5 - half, 0.5 - half), Vec2::new(0.5 + half, 0.5 + half));
            (
                plane_at(Vec3::Z, 0.0),
                parabolic_patch(100.0),
                window(p * 2.0),
                range,
                p * 3.0,
            )
        }
        other => panic!("an unknown model {other}"),
    }
}

fn outcome_of(result: &std::thread::Result<Result<(usize, Vec<String>), IntersectionError>>) -> (String, String) {
    match result {
        Ok(Ok((branches, points))) => {
            let mut text = format!("{branches} branches");
            for p in points {
                text.push_str(", ");
                text.push_str(p);
            }
            (text, String::new())
        }
        Ok(Err(e)) => (intersection_code(e).to_string(), format!("{e:?}")),
        Err(_) => ("Panic".to_string(), "panic".to_string()),
    }
}

fn run_intersection_model(model: &str, p: f64, timing_runs: usize) -> Stopped {
    let (a, b, uv_a, uv_b, reach) = intersection_model(model, p);
    let run = |level: TraceLevel| {
        let region = SearchRegion {
            uv_a,
            uv_b,
            space: Box3::new(Vec3::new(-reach, -reach, -reach), Vec3::new(reach, reach, reach)),
        };
        let (result, record) = Trace::record(level, model.to_string(), monotonic_clock, || {
            catch_unwind(AssertUnwindSafe(|| {
                a.intersect(&b, &region, &Hints::default(), LINEAR_RESOLUTION).map(|r| {
                    let points: Vec<String> = r
                        .points
                        .iter()
                        .filter(|p| !format!("{:?}", p.kind).starts_with("Boundary"))
                        .map(|p| format!("{:?}", p.kind))
                        .chain((!r.regions.is_empty()).then(|| format!("{} regions", r.regions.len())))
                        .chain((!r.uncertain.is_empty()).then(|| format!("{} undecided", r.uncertain.len())))
                        .collect();
                    (r.branches.len(), points)
                })
            }))
        });
        (result, record.expect("a recording"))
    };
    let (result, record) = run(TraceLevel::Full);
    let (_, again) = run(TraceLevel::Full);
    let deterministic = Some(first_difference(&fingerprint(&record), &fingerprint(&again)).is_none());
    let at = times(&record, timing_runs, || Some(run(TraceLevel::Steps).1));
    let (actual, detail) = outcome_of(&result);
    let q = Quality::of(reach * 2.0);
    let surfaces = [
        drawn(&Tagged2("surface.a", Box::new(TracedSurface::new(a.clone(), uv_a))), q),
        drawn(&Tagged2("surface.b", Box::new(TracedSurface::new(b.clone(), uv_b))), q),
    ];
    let data = json!({
        "actual": actual, "detail": detail, "counters": counters(&record), "entries": entries(&record, q, &at),
        "surfaces": surfaces,
    });
    Stopped {
        actual,
        detail,
        data,
        print: fingerprint(&record),
        deterministic,
    }
}

fn run_intersection_test(test: &IntersectionTest, timing_runs: usize) -> Stopped {
    let run = |level: TraceLevel| {
        let (world, [a, b]) = test.sheets().expect("the sheets of the test");
        let hints = test.hints().expect("the hints of the test");
        let (result, record) = Trace::record(level, test.name.clone(), monotonic_clock, || {
            catch_unwind(AssertUnwindSafe(|| {
                world.face(a).intersect(world.face(b), &hints).map(|f| {
                    let points: Vec<String> = f
                        .points
                        .iter()
                        .filter(|p| !format!("{:?}", p.kind).starts_with("Boundary"))
                        .map(|p| format!("{:?}", p.kind))
                        .collect();
                    (f.pieces.len(), points)
                })
            }))
        });
        (result, record.expect("a recording"), world, [a, b])
    };
    let (result, record, world, [a, b]) = run(TraceLevel::Full);
    let again = run(TraceLevel::Full).1;
    let deterministic = Some(first_difference(&fingerprint(&record), &fingerprint(&again)).is_none());
    let at = times(&record, timing_runs, || Some(run(TraceLevel::Steps).1));
    let (actual, detail) = outcome_of(&result);
    let q = Quality::of(size_of(&world));
    let surfaces = [
        drawn(
            &Tagged2("surface.a", Box::new(TracedWorld::faces(world.clone(), vec![a]))),
            q,
        ),
        drawn(
            &Tagged2("surface.b", Box::new(TracedWorld::faces(world.clone(), vec![b]))),
            q,
        ),
    ];
    let data = json!({
        "actual": actual, "detail": detail, "counters": counters(&record), "entries": entries(&record, q, &at),
        "surfaces": surfaces,
    });
    Stopped {
        actual,
        detail,
        data,
        print: fingerprint(&record),
        deterministic,
    }
}

/// A stop that passed: what the next run under the same key takes from it instead of running it. A stop that ends in a
/// bug is reused like any other, though its detail names a line of the code that a comment can move without changing
/// the key.
///
/// Invariant: its output file was written by the run that wrote this record.
#[derive(Deserialize, Serialize)]
struct Settled {
    key: String,
    actual: String,
    deterministic: Option<bool>,
}

impl Settled {
    /// The record at `path` if it was written under `key`.
    fn read(path: &Path, key: &str) -> Option<Settled> {
        let settled: Settled = serde_json::from_str(&fs::read_to_string(path).ok()?).ok()?;
        (settled.key == key).then_some(settled)
    }
}

/// The key of a stop: `code`, what the stop runs and must give, and its snapshot. The title and the explanation of its
/// case stay out of it, they change no run.
fn stop_key(code: &str, file: &str, case: &Case, p: f64, expect: Option<&str>, snapshot: &[u8]) -> String {
    let (part, model, test) = (&case.part, &case.model, &case.test);
    let bits = p.to_bits();
    let mut hasher = Sha256::new();
    hasher.update(format!(
        "{code}\0{file}\0{part:?}\0{model:?}\0{test:?}\0{bits}\0{expect:?}\0"
    ));
    hasher.update(snapshot);
    hasher.finalize().iter().map(|byte| format!("{byte:02x}")).collect()
}

/// Whether an outcome counts as an error the catalog reached.
fn is_error(actual: &str) -> bool {
    actual != "Built" && !actual.contains("branches")
}

/// The parameter of a stop as the pages read it: null for a case without stops.
fn param_value(p: f64) -> Value {
    if p.is_nan() { Value::Null } else { json!(p) }
}

fn main() -> ExitCode {
    std::panic::set_hook(Box::new(|_| {}));
    let mut args = std::env::args().skip(1);
    let kernel = PathBuf::from(args.next().expect("the directory of the kernel"));
    let out = PathBuf::from(args.next().expect("the output directory"));
    let mode = args.next();
    let approve = mode.as_deref() == Some("approve");
    let timing_runs = if mode.as_deref() == Some("check") {
        CHECK_TIMING_RUNS
    } else {
        TIMING_RUNS
    };
    let snapshots = kernel.join("walkthroughs").join("steps");
    let parts = kernel.join("parts");
    fs::create_dir_all(&out).expect("the output directory");
    let tests = IntersectionTest::discover(&parts).expect("the tests of intersections");
    fs::write(out.join("sample.json"), serde_json::to_string(&sample()).expect("json")).expect("write");
    let mut report = Vec::new();
    let mut coverage = BTreeMap::new();
    let (mut changed, mut uncovered_errors) = (0, 0);
    let only = std::env::var("ONLY").ok();
    let code = std::env::var("WALKTHROUGH_CODE").ok();
    for (file, codes) in [
        ("blend", &BLEND_CODES[..]),
        ("surface_intersect", &INTERSECTION_CODES[..]),
    ] {
        if only.as_ref().is_some_and(|o| o != file) {
            continue;
        }
        let text = fs::read_to_string(kernel.join("walkthroughs").join(format!("{file}.toml"))).expect("the catalog");
        let catalog: Catalog = toml::from_str(&text).expect("a valid catalog");
        let mut cases = Vec::new();
        let mut reached: BTreeMap<String, String> = BTreeMap::new();
        for case in &catalog.case {
            let mut stops: Vec<(f64, Option<String>)> = case.stops.iter().map(|(p, e)| (*p, Some(e.clone()))).collect();
            if stops.is_empty() {
                stops.push((f64::NAN, None));
            }
            let mut runs = Vec::new();
            for (k, (p, expect)) in stops.iter().enumerate() {
                let dir = out.join(file);
                let output = dir.join(format!("{}-{k}.json", case.id));
                let settled_path = dir.join(format!("{}-{k}.settled", case.id));
                let path = snapshots.join(file).join(format!("{}-{k}.steps", case.id));
                let key = code.as_ref().map(|code| {
                    let snapshot = fs::read(&path).unwrap_or_default();
                    stop_key(code, file, case, *p, expect.as_deref(), &snapshot)
                });
                if let Some(settled) = key.as_ref().and_then(|key| Settled::read(&settled_path, key))
                    && output.is_file()
                {
                    println!("{file}/{} stop {p}: {} (unchanged)", case.id, settled.actual);
                    report.push(json!({"case": case.id, "ok": true, "det": settled.deterministic}));
                    if is_error(&settled.actual) {
                        reached.entry(settled.actual.clone()).or_insert_with(|| case.id.clone());
                    }
                    runs.push(json!({"param": param_value(*p), "expect": expect, "actual": settled.actual}));
                    continue;
                }
                let start = std::time::Instant::now();
                let stopped = if let Some(model) = &case.model {
                    if file == "blend" {
                        run_blend_model(&parts, model, *p, timing_runs)
                    } else {
                        Some(run_intersection_model(model, *p, timing_runs))
                    }
                } else if let Some(name) = &case.test {
                    let test = tests.iter().find(|t| &t.name == name).expect("the test");
                    Some(run_intersection_test(test, timing_runs))
                } else {
                    let part = case.part.as_ref().expect("a case names a part, a model or a test");
                    let radius = (!p.is_nan() && file == "blend").then_some(*p);
                    Some(run_part(&parts, part, radius, timing_runs))
                };
                let Some(stopped) = stopped else {
                    println!("{file}/{} stop {p}: no model", case.id);
                    runs.push(json!({"param": p, "expect": expect, "actual": "NoModel", "ok": false}));
                    continue;
                };
                let ok = expect.as_ref().is_none_or(|e| e == &stopped.actual);
                let ms = start.elapsed().as_secs_f64() * 1e3;
                println!(
                    "{}{file}/{} stop {p}: {} (expected {:?}) {:.0} ms det {:?}",
                    if ok { "" } else { "MISMATCH " },
                    case.id,
                    stopped.actual,
                    expect,
                    ms,
                    stopped.deterministic
                );
                report.push(json!({"case": case.id, "ok": ok, "det": stopped.deterministic}));
                if is_error(&stopped.actual) {
                    reached.entry(stopped.actual.clone()).or_insert_with(|| case.id.clone());
                }
                let mut matches_snapshot = false;
                let old = fs::read_to_string(&path).unwrap_or_default();
                let first = first_difference(&old, &stopped.print);
                if approve {
                    // Only a snapshot that says something else is written: one whose numbers moved within the
                    // tolerance stays as it is.
                    if first.is_some() || !path.is_file() {
                        fs::create_dir_all(path.parent().expect("a directory")).expect("the snapshots");
                        fs::write(&path, &stopped.print).expect("write");
                    }
                } else {
                    matches_snapshot = first.is_none();
                    if let Some(line) = first {
                        println!(
                            "CHANGED {file}/{} stop {p}, line {line}\n  - {}\n  + {}",
                            case.id,
                            old.lines().nth(line).unwrap_or(""),
                            stopped.print.lines().nth(line).unwrap_or("")
                        );
                        changed += 1;
                    }
                }
                let mut data = stopped.data;
                data["param"] = param_value(*p);
                data["expect"] = json!(expect);
                data["ok"] = json!(ok);
                data["detail"] = json!(stopped.detail.chars().take(500).collect::<String>());
                fs::create_dir_all(&dir).expect("the output");
                fs::write(&output, serde_json::to_string(&data).expect("json")).expect("write");
                if let Some(key) = key
                    && ok
                    && matches_snapshot
                    && stopped.deterministic != Some(false)
                {
                    let settled = Settled {
                        key,
                        actual: stopped.actual,
                        deterministic: stopped.deterministic,
                    };
                    fs::write(&settled_path, serde_json::to_string(&settled).expect("json")).expect("write");
                }
                runs.push(json!({"param": data["param"], "expect": expect, "actual": data["actual"]}));
            }
            cases.push(
                json!({"id": case.id, "title": case.title, "group": case.group, "why": case.why,
                              "part": case.part, "model": case.model, "test": case.test, "runs": runs}),
            );
        }
        let uncovered: Vec<Value> = catalog
            .uncovered
            .iter()
            .flatten()
            .map(|u| json!({"error": u.error, "reason": u.reason}))
            .collect();
        for code in codes {
            let listed = catalog.uncovered.iter().flatten().any(|u| u.error == *code);
            if !reached.contains_key(*code) && !listed {
                println!("UNCOVERED {file}: {code}");
                uncovered_errors += 1;
            }
        }
        coverage.insert(
            file.to_string(),
            json!({"function": catalog.function, "codes": codes, "reached": reached, "uncovered": uncovered}),
        );
        fs::write(
            out.join(format!("{file}.index.json")),
            serde_json::to_string(&json!({"function": catalog.function, "cases": cases})).expect("json"),
        )
        .expect("write");
    }
    fs::write(
        out.join("coverage.json"),
        serde_json::to_string(&coverage).expect("json"),
    )
    .expect("write");
    let oks = report.iter().filter(|r| r["ok"] == true).count();
    let det = report.iter().filter(|r| r["det"] == true).count();
    let undetermined = report.iter().filter(|r| r["det"] == false).count();
    println!(
        "{oks} of {} stops as expected, {det} checked deterministic, {changed} changed, {uncovered_errors} uncovered",
        report.len()
    );
    if oks == report.len() && undetermined == 0 && changed == 0 && uncovered_errors == 0 {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_is_text_and_numbers_in_turn() {
        assert_eq!(
            pieces("blend.B4 | edge over [0.000, 106.900], Vec2 { x: -0.5 } on FaceId(20), 6.7e-7"),
            vec![
                Piece::Text("blend.B4 | edge over ["),
                Piece::Number("0.000"),
                Piece::Text(", "),
                Piece::Number("106.900"),
                Piece::Text("], Vec2 { x: "),
                Piece::Number("-0.5"),
                Piece::Text(" } on FaceId("),
                Piece::Number("20"),
                Piece::Text("), "),
                Piece::Number("6.7e-7"),
            ]
        );
        // A minus between two numbers or after a bracket is text; a digit in a word is.
        assert_eq!(
            pieces("t1-2 (3)-4 line2"),
            vec![
                Piece::Text("t1-"),
                Piece::Number("2"),
                Piece::Text(" ("),
                Piece::Number("3"),
                Piece::Text(")-"),
                Piece::Number("4"),
                Piece::Text(" line2"),
            ]
        );
    }

    #[test]
    fn lines_say_the_same_with_measured_numbers_within_the_tolerance_and_counts_the_same() {
        let line =
            |v: f64, spans: u32| format!("procedural.fit | {spans} spans, range [-2.5, {v}], deviation 6.743e-7");
        assert!(same_line(&line(113.3398618436178, 96), &line(113.3398618436178, 96)));
        // A measured number within a hundredth of its size, and a small one within a hundredth of 1.
        assert!(same_line(
            &line(113.3398618436178, 96),
            &line(113.3398618436178 * 1.005, 96)
        ));
        assert!(!same_line(
            &line(113.3398618436178, 96),
            &line(113.3398618436178 * 1.02, 96)
        ));
        assert!(same_line("deviation 6.743e-7", "deviation 5.5e-7"));
        // A count is exact, also where a measured number of that size would pass; so is the text.
        assert!(!same_line(&line(113.3398618436178, 96), &line(113.3398618436178, 97)));
        assert!(!same_line("blend.B1 | radius 1", "blend.B2 | radius 1"));
        // A measured number that prints without a fraction in one line is still measured.
        assert!(same_line("radius 1", "radius 0.9999999"));
        assert!(!same_line("radius 1", "radius 2"));
        // Another number of numbers is another line.
        assert!(!same_line("at 1.0", "at 1.0, 2.0"));
    }

    #[test]
    fn the_first_difference_of_two_prints_is_the_first_line_that_says_something_else() {
        let print = "a | at 1.0\nb | 3 pieces\nc | at 2.5\n";
        assert_eq!(first_difference(print, print), None);
        assert_eq!(
            first_difference(print, "a | at 1.001\nb | 3 pieces\nc | at 2.5\n"),
            None
        );
        assert_eq!(
            first_difference(print, "a | at 1.0\nb | 4 pieces\nc | at 2.5\n"),
            Some(1)
        );
        // A line only one of them has.
        assert_eq!(first_difference(print, "a | at 1.0\nb | 3 pieces\n"), Some(2));
        assert_eq!(first_difference("", print), Some(0));
    }
}
