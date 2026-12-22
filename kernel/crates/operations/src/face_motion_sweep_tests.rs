//! A sweep of Edit Face ([`crate::OperationsWorld::move_faces`]) over the ball and the column of the sweep of the local
//! operation ([`crate::local_sweep_tests`]): each of their faces moved by shifts, turns and scalings about a pivot, and
//! some offset as well, each against the general case. The general case is the solid built with the face already
//! moved as the rule moves a surface taken as a set: the ball with its centre moved and its radius scaled, the column
//! with its axis moved and its radius scaled between its end planes, or one end plane moved; the parts united, and the
//! edges between the same faces rounded alike. A motion that slides a surface along itself moves nothing: the
//! operation gives no new solid ([`crate::OperationsWorld::move_faces`] returns none), which is the solid unchanged,
//! and the general case is that solid. A case passes as in the sweep of the local operation
//! ([`crate::local_sweep_tests::Outcome::passes`]).
//!
//! [`explore`] runs the whole sweep, chosen by the environment, and prints it; the tests of this module run the parts
//! of it whose cases all pass.

use std::f64::consts::PI;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::{Frame, Surface};
use pm_numerics::{Transform, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, FaceId, World};

use crate::boolean_tests::{ball_in, column_on, extruded_from, name_all};
use crate::local_sweep_tests::{
    Assembled, Layout, Measure, Outcome, Part, Solids, general_of, judged, keep, layouts, measures, measures_to,
    orientations, round_sets, run_all, shown_anew,
};
use crate::prelude::*;
use crate::tests::segment;
use crate::{BoolOp, ProfileLoop};

/// A plane that bounds the column: a point of it and its normal out of the column, a unit vector.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct EndPlane {
    pub point: Vec3,
    pub normal: Vec3,
}

/// A ball and a column in general position: the column a cylinder about its axis between two planes, each at any
/// angle to the axis.
///
/// Invariant: `axis` and `seam` are perpendicular unit vectors; the normals of `start` and `end` are unit vectors.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BallAndColumn {
    /// The centre of the ball.
    pub centre: Vec3,
    /// The radius of the ball.
    pub radius: f64,
    /// A point of the axis of the column.
    pub origin: Vec3,
    /// The direction of the axis, from the start towards the end.
    pub axis: Vec3,
    /// Where the seam of the side lies, across the axis.
    pub seam: Vec3,
    /// The radius of the column.
    pub width: f64,
    /// The plane of the start.
    pub start: EndPlane,
    /// The plane of the end.
    pub end: EndPlane,
}

impl From<Layout> for BallAndColumn {
    fn from(layout: Layout) -> BallAndColumn {
        BallAndColumn {
            centre: layout.centre,
            radius: layout.radius,
            origin: layout.start,
            axis: layout.along,
            seam: layout.seam,
            width: layout.width,
            start: EndPlane {
                point: layout.start,
                normal: -layout.along,
            },
            end: EndPlane {
                point: layout.start + layout.along * layout.length,
                normal: layout.along,
            },
        }
    }
}

/// How far an end plane may lean off the plane across the axis and still count as across it: an angle well below the
/// smallest turn of the sweep, so that a column is built as the column of a layout only where nothing turned its ends.
const ACROSS_THE_AXIS: f64 = 1e-12;

/// How far the long column that the end planes cut reaches beyond them, and how far the boxes that cut it reach beyond
/// the column, in mm: more than any column of the sweep is wide.
const BEYOND: f64 = 200.0;

impl BallAndColumn {
    /// The solid with the face `part` moved by `motion` as the rule of Edit Face moves its surface taken as a set: the
    /// sphere with its centre at the image of the centre and its radius scaled; the side with its axis on the image of
    /// the axis and its radius scaled, between the same end planes; an end with its plane on the image of the plane.
    pub(crate) fn moved(self, part: Part, motion: &Transform) -> BallAndColumn {
        let k = motion.length_factor();
        let plane = |p: EndPlane| EndPlane {
            point: motion.apply_point(p.point),
            normal: motion.apply_direction(p.normal),
        };
        let mut moved = self;
        match part {
            Part::Sphere => {
                moved.centre = motion.apply_point(self.centre);
                moved.radius = self.radius * k;
            }
            Part::Side => {
                moved.origin = motion.apply_point(self.origin);
                moved.axis = motion.apply_direction(self.axis);
                moved.seam = motion.apply_direction(self.seam);
                moved.width = self.width * k;
            }
            Part::Start => moved.start = plane(self.start),
            Part::End => moved.end = plane(self.end),
        }
        moved
    }

    /// The solid with the face `part` offset by `distance` along its normal out of the material.
    pub(crate) fn offset(self, part: Part, distance: f64) -> BallAndColumn {
        let mut offset = self;
        match part {
            Part::Sphere => offset.radius += distance,
            Part::Side => offset.width += distance,
            Part::Start => offset.start.point = self.start.point + self.start.normal * distance,
            Part::End => offset.end.point = self.end.point + self.end.normal * distance,
        }
        offset
    }

    /// The layout of the sweep of the local operation that is this solid, where both end planes lie across the axis:
    /// the special case that [`Layout::united`] builds. None where an end plane leans.
    pub(crate) fn as_layout(self) -> Option<Layout> {
        let across = |p: EndPlane, outward: Vec3| {
            p.normal.cross(outward).length() <= ACROSS_THE_AXIS && p.normal.dot(outward) > 0.0
        };
        if !(across(self.start, -self.axis) && across(self.end, self.axis)) {
            return None;
        }
        let at = |p: EndPlane| (p.point - self.origin).dot(self.axis);
        let (from, to) = (at(self.start), at(self.end));
        Some(Layout {
            centre: self.centre,
            radius: self.radius,
            start: self.origin + self.axis * from,
            along: self.axis,
            seam: self.seam,
            width: self.width,
            length: to - from,
        })
    }

    /// The ball and the column united, built in general: a column longer than the part between the end planes, cut by
    /// a box beyond each plane, united with the ball. A primitive whose radius is not positive is not there; a column
    /// whose end planes leave nothing of it is not there either.
    ///
    /// # Errors
    /// The failure of a Boolean, as text.
    pub(crate) fn united_cut(self, world: &mut World) -> Result<Vec<BodyId>, String> {
        let ball = (self.radius > 0.0).then(|| {
            let frame = Frame::new(self.centre, Vec3::Z, Vec3::X).expect("the axis of the ball is not parallel to x");
            ball_in(world, 1, frame, self.radius)
        });
        let mut column = Vec::new();
        if self.width > 0.0 {
            // Along the axis from before the start plane to beyond the end plane, over the whole width: a plane at the
            // angle α to the axis cuts the column over the length 2 · width / tan α along it.
            let reach = |p: EndPlane| -> Result<f64, String> {
                let along = p.normal.dot(self.axis).abs();
                if along <= ACROSS_THE_AXIS {
                    return Err("an end plane along the axis bounds no column".into());
                }
                Ok((p.point - self.origin).dot(self.axis).abs() + self.width / along + BEYOND)
            };
            let half = reach(self.start)?.max(reach(self.end)?);
            let frame = Frame::new(self.origin - self.axis * half, self.axis, self.seam)
                .expect("the seam is not parallel to the axis");
            let long = column_on(world, 2, frame, self.width, 2.0 * half);
            let boxes: Vec<BodyId> = [self.start, self.end]
                .into_iter()
                .enumerate()
                .map(|(k, p)| beyond(world, 3 + k as u32, p, 2.0 * half + BEYOND))
                .collect();
            column = world
                .boolean(long, &boxes, BoolOp::Subtract)
                .map_err(|error| format!("cut: {error:?}"))?
                .bodies;
        }
        let bodies = match (ball, &column[..]) {
            (Some(ball), [_, ..]) => {
                world
                    .boolean(ball, &column, BoolOp::Unite)
                    .map_err(|error| format!("unite: {error:?}"))?
                    .bodies
            }
            (ball, _) => ball.into_iter().chain(column).collect(),
        };
        name_all(world);
        Ok(bodies)
    }

    /// The plane of the end `part` (start or end), none for the sphere and the side.
    fn plane(self, part: Part) -> Option<EndPlane> {
        match part {
            Part::Start => Some(self.start),
            Part::End => Some(self.end),
            Part::Sphere | Part::Side => None,
        }
    }
}

/// A box on the side of the plane `p` away from the column, `size` wide and deep: a square in the plane about its point
/// extruded along its normal. Named after `n`.
pub(crate) fn beyond(world: &mut World, n: u32, p: EndPlane, size: f64) -> BodyId {
    let x = p.normal.any_perpendicular();
    let y = p.normal.cross(x);
    let half = size / 2.0;
    let corners =
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(a, b)| p.point + x * (a * half) + y * (b * half));
    let loops = [ProfileLoop {
        segments: (0..4)
            .map(|i| segment(corners[i], corners[(i + 1) % 4], i as u32 + 1))
            .collect(),
        corners: corners.to_vec(),
    }];
    let frame = Frame::new(p.point, p.normal, x).expect("the normal is not parallel to a direction across it");
    extruded_from(world, n, frame, &loops, size)
}

impl Assembled for BallAndColumn {
    type Face = Part;

    fn parts(&self) -> Vec<Part> {
        vec![Part::Sphere, Part::Side, Part::Start, Part::End]
    }

    /// [`Layout::united`] where both end planes lie across the axis ([`BallAndColumn::as_layout`]), the column cut by
    /// its planes otherwise ([`BallAndColumn::united_cut`]).
    fn united(&self, world: &mut World) -> Result<Vec<BodyId>, String> {
        match self.as_layout() {
            Some(layout) => layout.united(world),
            None => self.united_cut(world),
        }
    }

    /// The sphere, the side, and of the planar faces those whose normal lies nearer the normal of the plane of the
    /// part.
    fn faces(&self, world: &World, body: BodyId, part: Part) -> Vec<FaceId> {
        world
            .body(body)
            .faces()
            .filter(|f| f.blend().is_none())
            .filter(|f| match (part, f.surface()) {
                (Part::Sphere, Surface::Sphere(_)) | (Part::Side, Surface::Cylinder(_)) => true,
                (Part::Start | Part::End, Surface::Plane(_)) => {
                    let n = f.normal(f.inner_point());
                    let other = if part == Part::Start { Part::End } else { Part::Start };
                    let (own, other) = (self.plane(part), self.plane(other));
                    own.zip(other)
                        .is_some_and(|(own, other)| n.dot(own.normal) > n.dot(other.normal))
                }
                _ => false,
            })
            .map(|f| f.id())
            .collect()
    }
}

/// A case of the sweep of Edit Face.
#[derive(Clone, Debug)]
pub(crate) struct MotionCase {
    /// The solid before the motion.
    pub layout: Layout,
    /// The pairs of faces whose edges are rounded.
    pub rounds: Vec<[Part; 2]>,
    /// The radius of the rounds.
    pub radius: f64,
    /// The face moved.
    pub part: Part,
    /// The similarity.
    pub motion: Transform,
    /// The offset after the motion, out of the material.
    pub distance: f64,
}

/// The operation of `case`, measured to `target`: the solid built, rounded, and the face moved; none moved is the solid
/// unchanged. The outer error is that of building the solid before the motion.
fn operated(case: &MotionCase, solids: &Solids<Layout>, target: f64) -> Result<Result<Vec<Measure>, String>, String> {
    if solids.united(&case.layout)?.bodies.len() != 1 {
        return Err("the ball and the column lie apart".into());
    }
    let before = solids.before(&case.layout, &case.rounds, case.radius)?;
    let (mut world, body) = (before.world, before.bodies[0]);
    let chosen = case.layout.faces(&world, body, case.part);
    if chosen.is_empty() {
        return Err("no such face".into());
    }
    Ok(
        match world.move_faces(body, &chosen, &case.motion, case.distance, keep) {
            Ok(Some(result)) => measures_to(&mut world, &result, target),
            Ok(None) => measures_to(&mut world, &[body], target),
            Err(error) => Err(format!("{error:?}")),
        },
    )
}

/// The solid of `case` built with its face already moved and offset ([`BallAndColumn::moved`],
/// [`BallAndColumn::offset`]).
fn after(case: &MotionCase) -> BallAndColumn {
    BallAndColumn::from(case.layout)
        .moved(case.part, &case.motion)
        .offset(case.part, case.distance)
}

/// Runs `case` against its general case.
pub(crate) fn run(case: &MotionCase) -> Outcome {
    run_among(case, &Solids::default())
}

/// [`run`] for one of several cases, which have the solids of `solids` before their motions in common. The solid after
/// the motion is that of the case alone.
fn run_among(case: &MotionCase, solids: &Solids<Layout>) -> Outcome {
    let after = after(case);
    let moved = Solids::default();
    judged(
        |target| operated(case, solids, target),
        || Ok(shown_anew(&solids.united(&case.layout)?, &moved.united(&after)?)),
        |target| {
            general_of(
                &solids.united(&case.layout)?,
                moved.united(&after)?,
                &case.rounds,
                case.radius,
                target,
            )
        },
        |_| None,
    )
}

/// The middle of what is seen of the faces `faces`: the centroid of their areas, weighted by them
/// ([`AnalysisFaceRef::area_centroid`]), where the feature puts its pivot.
pub(crate) fn pivot_of(world: &World, faces: &[FaceId]) -> Option<Vec3> {
    let mut area = 0.0;
    let mut moment = Vec3::ZERO;
    for &f in faces {
        let (a, c) = world.face(f).area_centroid().ok()?;
        area += a;
        moment = moment + c * a;
    }
    (area > 0.0).then(|| moment * (1.0 / area))
}

/// The lengths the sweep shifts a face by, in mm: within the rounds, about the radius of a column, and beyond the
/// radius of a ball.
const SHIFTS: [f64; 3] = [3.0, 12.0, 40.0];

/// The angles the sweep turns a face by, in degrees.
const TURNS: [f64; 3] = [5.0, 20.0, 60.0];

/// The factors the sweep scales a face by.
const FACTORS: [f64; 4] = [0.5, 0.8, 1.3, 2.0];

/// How far the second pivot lies from the middle of the face, across the axis, in mm.
const PIVOT_OFF: f64 = 7.0;

/// The offset of the cases that offset a face after its motion, in mm.
const OFFSET: f64 = 2.0;

/// One degree in radians.
const DEGREE: f64 = PI / 180.0;

/// The motions of the sweep for a solid whose column runs along `axis` with its seam towards `seam`, about the middle
/// `pivot` of the face moved: each with its kind (`shift`, `turn`, `scale`, `combined`, `slide`, `offset`), a label,
/// the similarity and the offset after it. `slides` are the motions that slide the face along its surface, which move
/// nothing.
fn motions(
    axis: Vec3,
    seam: Vec3,
    pivot: Vec3,
    slides: &[(String, Transform)],
) -> Vec<(&'static str, String, Transform, f64)> {
    let across = axis.cross(seam);
    let directions = [("axis", axis), ("seam", seam), ("across", across)];
    let pivots = [("middle", pivot), ("off", pivot + seam * PIVOT_OFF)];
    let mut all = Vec::new();
    for &(name, direction) in &directions[..2] {
        for length in SHIFTS {
            for sign in [1.0, -1.0] {
                let t = Transform::from_translation(direction * (sign * length));
                all.push(("shift", format!("shift {name} {}", sign * length), t, 0.0));
            }
        }
    }
    for &(pivot_name, at) in &pivots {
        for &(name, direction) in &directions {
            for angle in TURNS {
                for sign in [1.0, -1.0] {
                    let t = Transform::from_rotation_about(at, direction, sign * angle * DEGREE);
                    all.push(("turn", format!("turn {name}@{pivot_name} {}", sign * angle), t, 0.0));
                }
            }
        }
        for factor in FACTORS {
            let t = Transform::from_scale_about(at, factor);
            all.push(("scale", format!("scale@{pivot_name} {factor}"), t, 0.0));
        }
    }
    let combined = [
        (
            "shift seam 12, turn across@middle 20",
            Transform::from_translation(seam * 12.0).then(&Transform::from_rotation_about(
                pivot,
                across,
                20.0 * DEGREE,
            )),
        ),
        (
            "turn axis@off 20, scale@middle 1.3",
            Transform::from_rotation_about(pivots[1].1, axis, 20.0 * DEGREE)
                .then(&Transform::from_scale_about(pivot, 1.3)),
        ),
        (
            "scale@middle 0.8, shift axis 12",
            Transform::from_scale_about(pivot, 0.8).then(&Transform::from_translation(axis * 12.0)),
        ),
    ];
    for (label, t) in combined {
        all.push(("combined", label.to_string(), t, 0.0));
    }
    for (label, t) in slides {
        all.push(("slide", label.clone(), *t, 0.0));
    }
    for (label, t) in [
        ("offset, no motion", Transform::IDENTITY),
        (
            "offset, turn seam@middle 20",
            Transform::from_rotation_about(pivot, seam, 20.0 * DEGREE),
        ),
        ("offset, scale@middle 1.3", Transform::from_scale_about(pivot, 1.3)),
    ] {
        all.push(("offset", format!("{label} d {OFFSET}"), t, OFFSET));
    }
    all
}

/// The motions that slide the face `part` of `layout` along its own surface: a turn of the sphere about its centre, a
/// turn of the side about its axis and a shift along it, a shift of an end in its plane, a turn about its normal and a
/// scaling about a point of it.
fn slides(layout: Layout, part: Part) -> Vec<(String, Transform)> {
    let turn = |at: Vec3, about: Vec3| Transform::from_rotation_about(at, about, 20.0 * DEGREE);
    let end_point = |part: Part| match part {
        Part::End => layout.start + layout.along * layout.length,
        _ => layout.start,
    };
    match part {
        Part::Sphere => vec![(
            "slide: turn about the centre".to_string(),
            turn(layout.centre, layout.seam),
        )],
        Part::Side => vec![
            (
                "slide: turn about the axis".to_string(),
                turn(layout.start, layout.along),
            ),
            (
                "slide: shift along the axis".to_string(),
                Transform::from_translation(layout.along * 12.0),
            ),
        ],
        Part::Start | Part::End => vec![
            (
                "slide: shift in the plane".to_string(),
                Transform::from_translation(layout.seam * 12.0),
            ),
            (
                "slide: turn about the normal".to_string(),
                turn(end_point(part), layout.along),
            ),
            (
                "slide: scale about a point of the plane".to_string(),
                Transform::from_scale_about(end_point(part), 1.3),
            ),
        ],
    }
}

/// The cases of the sweep for the layout `layout` (turned by `axes`), the rounds `rounds` and the face `part`, each
/// with the kind of its motion and a label; none where the solid has no such face or cannot be built. The solid is one
/// of `solids`, for the run of the cases ([`run_among`]).
fn cases_of(
    layout: Layout,
    rounds: &[[Part; 2]],
    radius: f64,
    part: Part,
    solids: &Solids<Layout>,
) -> Vec<(&'static str, String, MotionCase)> {
    if !solids.united(&layout).is_ok_and(|sharp| sharp.bodies.len() == 1) {
        return Vec::new();
    }
    let Ok(before) = solids.before(&layout, rounds, radius) else {
        return Vec::new();
    };
    let faces = layout.faces(&before.world, before.bodies[0], part);
    let Some(pivot) = pivot_of(&before.world, &faces) else {
        return Vec::new();
    };
    motions(layout.along, layout.seam, pivot, &slides(layout, part))
        .into_iter()
        .map(|(kind, label, motion, distance)| {
            let case = MotionCase {
                layout,
                rounds: rounds.to_vec(),
                radius,
                part,
                motion,
                distance,
            };
            (kind, label, case)
        })
        .collect()
}

/// The threads [`explore`] runs on where the environment names none.
const THREADS: usize = 6;

/// The most characters of the detail of an outcome that [`explore`] prints.
const DETAIL_SHOWN: usize = 600;

/// The radius of the rounds where the environment names none.
const ROUND_RADIUS: f64 = 3.0;

/// The cases the environment chooses, with their labels: `FM_LAYOUT`, `FM_TURN`, `FM_ROUNDS`, `FM_PART` and `FM_KIND`
/// a list of names each, separated by commas (all where unset), `FM_RADIUS` the radius of the rounds.
fn chosen_cases(solids: &Solids<Layout>) -> Vec<(String, MotionCase)> {
    let chosen = |key: &str, name: &str| std::env::var(key).map_or(true, |v| v.split(',').any(|w| w == name));
    let radius: f64 = std::env::var("FM_RADIUS").map_or(ROUND_RADIUS, |v| v.parse().expect("a radius"));
    let mut cases = Vec::new();
    for (layout_name, layout) in layouts() {
        for (turn_name, axes) in orientations() {
            for (rounds_name, rounds) in round_sets() {
                for part in [Part::Sphere, Part::Side, Part::Start, Part::End] {
                    if !(chosen("FM_LAYOUT", layout_name)
                        && chosen("FM_TURN", turn_name)
                        && chosen("FM_ROUNDS", rounds_name)
                        && chosen("FM_PART", &format!("{part:?}")))
                    {
                        continue;
                    }
                    for (kind, label, case) in cases_of(layout.turned(axes), &rounds, radius, part, solids) {
                        if chosen("FM_KIND", kind) {
                            cases.push((
                                format!("{layout_name} {turn_name} {rounds_name} {part:?} {kind} | {label}"),
                                case,
                            ));
                        }
                    }
                }
            }
        }
    }
    cases
}

/// Explores the sweep of Edit Face and prints one line per case: not a test of its own. The environment chooses the
/// cases ([`chosen_cases`]) and `FM_THREADS` the threads.
#[test]
#[ignore = "an exploration that prints, chosen by the environment"]
fn explore() {
    let threads: usize = std::env::var("FM_THREADS").map_or(THREADS, |v| v.parse().expect("a number of threads"));
    let solids = Solids::default();
    let (labels, cases): (Vec<String>, Vec<MotionCase>) = chosen_cases(&solids).into_iter().unzip();
    std::panic::set_hook(Box::new(|_| {}));
    let results = run_all(&cases, threads, |case| run_among(case, &solids));
    for (label, (outcome, seconds)) in labels.iter().zip(&results) {
        let detail: String = outcome.detail().chars().take(DETAIL_SHOWN).collect();
        println!("FMSWEEP {:12} {seconds:7.2}s {label} | {detail}", outcome.kind());
    }
    let passed = results.iter().filter(|(outcome, _)| outcome.passes()).count();
    println!("FMSWEEP passed {passed} of {}", results.len());
}

/// Runs the sharp cases of the layouts `layout_names` as they lie (the orientation `y`), for each of `parts` the
/// motions of the kinds `kinds` ([`motions`]), and asserts that each that is a case passes ([`Outcome::passes`]).
fn assert_motions_pass(layout_names: &[&str], parts: &[Part], kinds: &[&str]) {
    let solids = Solids::default();
    let mut failed = Vec::new();
    for (name, layout) in layouts().into_iter().filter(|(name, _)| layout_names.contains(name)) {
        for &part in parts {
            for (kind, label, case) in cases_of(layout, &[], ROUND_RADIUS, part, &solids) {
                if !kinds.contains(&kind) {
                    continue;
                }
                let outcome = run_among(&case, &solids);
                if !outcome.passes() && !matches!(outcome, Outcome::NoCase(_)) {
                    let detail: String = outcome.detail().chars().take(DETAIL_SHOWN).collect();
                    failed.push(format!("{name} {part:?} {label}: {} {detail}", outcome.kind()));
                }
            }
        }
    }
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}

/// Every layout of the sweep.
const ALL_LAYOUTS: [&str; 7] = [
    "report",
    "off-centre",
    "wide",
    "through",
    "start-inside",
    "ball-on-side",
    "ball-on-rim",
];

/// Every kind of motion of the sweep.
const ALL_KINDS: [&str; 6] = ["shift", "turn", "scale", "combined", "slide", "offset"];

#[test]
fn the_sphere_moved_in_every_way_gives_the_general_case() {
    assert_motions_pass(&ALL_LAYOUTS, &[Part::Sphere], &ALL_KINDS);
}

#[test]
fn the_ends_shifted_scaled_and_offset_give_the_general_case() {
    assert_motions_pass(
        &ALL_LAYOUTS,
        &[Part::Start, Part::End],
        &["shift", "scale", "combined", "slide", "offset"],
    );
}

#[test]
fn the_ends_turned_give_the_general_case_where_the_column_is_narrower_than_the_ball() {
    assert_motions_pass(
        &["report", "off-centre", "through", "ball-on-side", "ball-on-rim"],
        &[Part::Start, Part::End],
        &["turn"],
    );
}

#[test]
fn the_side_scaled_or_slid_along_itself_gives_the_general_case() {
    assert_motions_pass(&ALL_LAYOUTS, &[Part::Side], &["scale", "slide"]);
}

/// The case of the sweep with the layout `layout_name` in the orientation `turn_name`, the rounds `rounds_name`, the
/// face `part` and the motion labelled `label` ([`motions`]).
fn the_case(layout_name: &str, turn_name: &str, rounds_name: &str, part: Part, label: &str) -> MotionCase {
    let layout = layouts()
        .into_iter()
        .find(|(name, _)| *name == layout_name)
        .expect("a layout")
        .1;
    let axes = orientations()
        .into_iter()
        .find(|(name, _)| *name == turn_name)
        .expect("an orientation")
        .1;
    let rounds = round_sets()
        .into_iter()
        .find(|(name, _)| *name == rounds_name)
        .expect("a set of rounds")
        .1;
    cases_of(layout.turned(axes), &rounds, ROUND_RADIUS, part, &Solids::default())
        .into_iter()
        .find(|(_, l, _)| l == label)
        .expect("a motion of the sweep")
        .2
}

/// Asserts that the case `case` passes ([`Outcome::passes`]): the solids of its general case, or a failure where the
/// general case fails.
fn assert_case_passes(case: &MotionCase) {
    let outcome = run(case);
    assert!(outcome.passes(), "{}: {}", outcome.kind(), outcome.detail());
}

#[test]
fn a_column_between_planes_across_its_axis_is_the_column_of_its_layout() {
    // The special case against the general one: each layout of the sweep built as a layout and as a long column cut
    // by its two end planes, the same solids.
    for (name, layout) in layouts() {
        let general = BallAndColumn::from(layout);
        assert!(general.as_layout().is_some(), "{name}: its ends lie across its axis");
        let mut special = World::new();
        let bodies = layout.united(&mut special).expect("the layout");
        let special = measures(&mut special, &bodies).expect("the full check");
        let mut cut = World::new();
        let bodies = general.united_cut(&mut cut).expect("the cut column");
        let cut = measures(&mut cut, &bodies).expect("the full check");
        assert!(
            crate::local_sweep_tests::same_solids(&cut, &special),
            "{name}: {cut:?} against {special:?}"
        );
    }
}

#[test]
fn a_column_cut_by_a_leaning_plane_has_the_volume_of_its_length_at_the_axis() {
    // A column of radius 5 without a ball, from the plane across its axis at 0 to a plane through the axis at 40 that
    // leans by 30°: what the leaning plane cuts off on one side it adds on the other, π · 5² · 40.
    let layout = Layout {
        centre: Vec3::ZERO,
        radius: 0.0,
        start: Vec3::ZERO,
        along: Vec3::Z,
        seam: Vec3::X,
        width: 5.0,
        length: 40.0,
    };
    let turn = Transform::from_rotation_about(Vec3::new(0.0, 0.0, 40.0), Vec3::X, 30.0 * DEGREE);
    let leaning = BallAndColumn::from(layout).moved(Part::End, &turn);
    assert!(leaning.as_layout().is_none());
    let mut world = World::new();
    let bodies = leaning.united(&mut world).expect("the cut column");
    let measured = measures(&mut world, &bodies).expect("the full check");
    let [one] = measured[..] else {
        panic!("one solid: {measured:?}");
    };
    assert!((one.volume - PI * 25.0 * 40.0).abs() < 1e-6, "{one:?}");
    let [body] = bodies[..] else { panic!("one solid") };
    assert_eq!(leaning.faces(&world, body, Part::End).len(), 1);
    assert_eq!(leaning.faces(&world, body, Part::Start).len(), 1);
}

#[test]
fn a_part_moved_as_a_set_moves_its_elements() {
    // The sphere about a pivot: its centre to the image, its radius scaled; the side: its axis to the image, the ends
    // stay; an end: its plane to the image, the rest stays.
    let layout = layouts()[0].1;
    let solid = BallAndColumn::from(layout);
    let pivot = Vec3::new(1.0, 2.0, 3.0);
    let motion = Transform::from_scale_about(pivot, 2.0).then(&Transform::from_rotation_about(pivot, Vec3::Z, 0.3));
    let ball = solid.moved(Part::Sphere, &motion);
    assert!(ball.centre.coincides(motion.apply_point(solid.centre), 1e-12));
    assert!((ball.radius - 2.0 * solid.radius).abs() < 1e-12);
    assert!(ball.origin.coincides(solid.origin, 0.0));
    let side = solid.moved(Part::Side, &motion);
    assert!((side.width - 2.0 * solid.width).abs() < 1e-12);
    assert!(side.axis.coincides(motion.apply_direction(solid.axis), 1e-12));
    assert!(side.start.point.coincides(solid.start.point, 0.0));
    let end = solid.moved(Part::End, &motion);
    assert!(
        end.end
            .normal
            .coincides(motion.apply_direction(solid.end.normal), 1e-12)
    );
    assert!(end.start.point.coincides(solid.start.point, 0.0) && (end.width - solid.width).abs() < 1e-12);
    // Offset along the outward normal of each part.
    let offset = solid.offset(Part::Start, 2.0);
    assert!(
        offset
            .start
            .point
            .coincides(solid.start.point - layout.along * 2.0, 1e-12)
    );
    // A turned end plane is no layout; one in its place is.
    assert!(end.as_layout().is_none());
    assert!(
        solid
            .moved(Part::End, &Transform::from_translation(layout.along * 3.0))
            .as_layout()
            .is_some()
    );
}

#[test]
#[ignore = "open: building the rounds again aborts in the blend (stitch::sew, add_region: the lanes of a loop are not \
            chained); the general case builds"]
fn the_ball_scaled_and_shifted_beside_the_rounded_wide_column() {
    let label = "scale@middle 0.8, shift axis 12";
    assert_case_passes(&the_case("wide", "y", "sphere-column", Part::Sphere, label));
}

#[test]
#[ignore = "open: building the rounds again aborts in the blend (stitch::sew, check_sheet: a rim curve lies off its \
            piece); the general case fails cleanly with CannotExtend"]
fn the_start_of_the_rounded_column_through_the_ball_turned_by_60_degrees() {
    assert_case_passes(&the_case(
        "through",
        "x",
        "sphere-side",
        Part::Start,
        "turn seam@middle 60",
    ));
}

#[test]
#[ignore = "open: building the rounds again aborts in the blend (stitch::sew, imprint_supports: the curves of the \
            lanes of a loop are no chain in (u, v)); the general case builds"]
fn the_end_of_the_rounded_column_on_the_rim_of_the_ball_turned_by_5_degrees() {
    assert_case_passes(&the_case("ball-on-rim", "y", "all", Part::End, "turn across@middle 5"));
}

#[test]
#[ignore = "open: the loop of the moved sphere is not chained (the full check); the general case builds"]
fn the_ball_shifted_along_the_rounded_column_lying_obliquely() {
    assert_case_passes(&the_case(
        "report",
        "oblique",
        "side-end",
        Part::Sphere,
        "shift axis 40",
    ));
}
