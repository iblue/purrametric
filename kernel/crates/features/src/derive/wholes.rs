//! Curves that are in several pieces now as the wholes they were.
//!
//! A sketch knows a curve by the object it took it from, and that object can come into pieces: a slot is cut across an
//! edge, a line of an earlier sketch is split, another line cuts the edge of a region in two, a groove parts the face
//! of a shaft. What the sketch put on the curve means the curve as it was, e.g. the point in its middle. So for every
//! object the sketch uses something of, the pieces of it on one line, one circle or one other curve are also given as
//! one curve from where the first of them starts to where the last one ends, across the gaps between them.
//!
//! The pieces of an edge lie on the curve of the edge, each on a range of its own, so the whole is their range on it.
//! The pieces of a line or an arc of a sketch are curves of their own: those of a line are measured along the first of
//! them, those of a circle about its axis. Around a closed curve the pieces have no first and no last; there the whole
//! leaves out the widest gap between them, and nothing where there is none.
//!
//! An object several sources of a derivation have, e.g. the edge between two faces that are both converted, is one
//! object, not two pieces. Which objects of today are the pieces of one that is not there itself follows as for a
//! reference: those that are it by their names, of which a piece that came into pieces again has several, else its
//! parts.

use std::cmp::Ordering;

use pm_geometry::{Curve, CurveEval, representative_from};
use pm_naming::{FIRST_NUMBER, NO_RANK, Name, Relation, Token};
use pm_numerics::{Vec3, atan2, compare_exact, equal_exact, first_of_least, larger_tolerance};
use pm_sketch::{DerivedKey, SourceInUse};

use super::{CurveSource, Source};

/// A curve that is in several pieces now as one curve, with the keys of the pieces.
pub(super) struct Whole {
    /// The curve from its first piece to its last, keyed by the object the sketch knows, the points at its ends as
    /// those of the pieces there; closed where the pieces go all the way around.
    pub(super) source: CurveSource,
    /// The keys of the images of the pieces.
    pub(super) pieces: Vec<DerivedKey>,
}

/// A piece on the curve of a whole: the range of it there and the points at its ends, by key and place in the world.
struct Stretch {
    from: f64,
    to: f64,
    ends: [(DerivedKey, Vec3); 2],
}

/// Every object of `in_use` that is in several pieces among `sources`, as the wholes it was (see the module): one if
/// the pieces lie on one curve, one per curve several of them lie on otherwise, ranked in the order of their first
/// pieces. An object of which the sketch already knows several pieces of one name, told apart by ranks, has no whole.
///
/// # Parameters
/// - `sources`: what the derivation takes from the objects of today.
/// - `in_use`: the objects the sketch uses something of, by the names it knows them by, sorted.
/// - `relate`: how the object with the second name relates to the one with the first.
///
/// # Cost
/// A pass over the sources per object; a relation of names per source the name of an object that has none of its own
/// can relate to.
pub(super) fn wholes(
    sources: &[Source],
    in_use: &[SourceInUse],
    relate: impl Fn(&Name, &Name) -> Relation,
) -> Vec<Whole> {
    let curves: Vec<&CurveSource> = sources
        .iter()
        .filter_map(|source| match source {
            Source::Curve(curve) => Some(&**curve),
            Source::Point(..) => None,
        })
        .collect();
    let source_of = |curve: &CurveSource| match &curve.key.sources[..] {
        [source] => Some(source.clone()),
        _ => None,
    };
    let mut found = Vec::new();
    for used in in_use.chunk_by(|a, b| a.name == b.name) {
        let name = &used[0].name;
        let own = distinct(curves.iter().copied().filter(|&c| source_of(c).as_ref() == Some(name)));
        let pieces = match own.len() {
            1 => continue,
            0 => {
                let query = name.query();
                let related: Vec<(&CurveSource, Relation)> = curves
                    .iter()
                    .copied()
                    .filter_map(|curve| {
                        let other = source_of(curve).filter(|other| query.admits_name(other))?;
                        Some((curve, relate(name, &other)))
                    })
                    .collect();
                let that_are = |rule: fn(Relation) -> bool| {
                    let which = related.iter().filter(move |&&(_, relation)| rule(relation));
                    distinct(which.map(|&(curve, _)| curve))
                };
                let same = that_are(|r| r == Relation::Same);
                match same.is_empty() {
                    true => that_are(|r| matches!(r, Relation::Inside | Relation::Overlaps)),
                    false => same,
                }
            }
            _ if used.iter().all(|u| u.ranked) => continue,
            _ => own,
        };
        // The pieces on one curve each, the curves in the order of their first pieces.
        let mut along: Vec<Vec<&CurveSource>> = Vec::new();
        for piece in pieces {
            let same = along
                .iter_mut()
                .find(|on| on[0].key.role == piece.key.role && on[0].runs_along(piece));
            match same {
                Some(on) => on.push(piece),
                None => along.push(vec![piece]),
            }
        }
        let ranked = along.len() > 1;
        for (rank, on) in (FIRST_NUMBER..).zip(&along) {
            if on.len() > 1
                && let Some(source) = joined(on, name, if ranked { rank } else { NO_RANK })
            {
                found.push(Whole {
                    source,
                    pieces: on.iter().map(|piece| piece.key.clone()).collect(),
                });
            }
        }
    }
    found
}

/// The curves in their order, each once: without those that are an earlier one under the same key at the same place.
///
/// # Cost
/// Quadratic in the number of curves.
fn distinct<'a>(curves: impl Iterator<Item = &'a CurveSource>) -> Vec<&'a CurveSource> {
    let mut kept: Vec<&CurveSource> = Vec::new();
    for curve in curves {
        if !kept.iter().any(|other| other.key == curve.key && other.lies_on(curve)) {
            kept.push(curve);
        }
    }
    kept
}

/// The curves `pieces` on one curve as one source of the object named `source`, with the rank `rank` among its wholes;
/// none where a piece has no points at its ends.
///
/// # Preconditions
/// At least one piece; every piece runs along the first ([`CurveSource::runs_along`]).
fn joined(pieces: &[&CurveSource], source: &Name, rank: u32) -> Option<CurveSource> {
    let first = pieces[0];
    let mut stretches = pieces
        .iter()
        .map(|piece| first.stretch_of(piece))
        .collect::<Option<Vec<Stretch>>>()?;
    let tol = pieces
        .iter()
        .fold(first.tol, |tol, piece| larger_tolerance(tol, piece.tol));
    let closes = |[start, end]: [&Stretch; 2]| first.curve.eval(start.from).coincides(first.curve.eval(end.to), tol);
    let mut closed = None;
    if let Some(period) = first.curve.period() {
        // Pieces of one edge keep their places on its range; elsewhere the gap that is left out is looked for.
        if !pieces.iter().all(|piece| first.has_curve_of(piece)) || closes(outermost(&stretches)) {
            around(&mut stretches, period);
        }
        closed = closes(outermost(&stretches)).then_some(period);
    }
    let [start, end] = outermost(&stretches);
    let in_role = |role: Token| DerivedKey::of_rank(role, vec![source.clone()], rank);
    // The pieces of an arc of a sketch are built on one centre.
    let center = match pieces.iter().all(|piece| piece.center == first.center) {
        true => first.center.clone(),
        false => in_role(Token::Center),
    };
    Some(CurveSource {
        name: source.clone(),
        key: in_role(first.key.role),
        curve: first.curve.clone(),
        t0: start.from,
        t1: closed.map_or(end.to, |period| start.from + period),
        tol,
        ends: match closed {
            Some(_) => None,
            None => Some([start.ends[0].clone(), end.ends[1].clone()]),
        },
        center,
        mid: in_role(Token::Mid),
        on_faces: None,
        faces: first.faces.clone(),
    })
}

/// The piece that starts first and the one that ends last.
///
/// # Preconditions
/// At least one piece.
fn outermost(stretches: &[Stretch]) -> [&Stretch; 2] {
    let along = |a: f64, b: f64| {
        compare_exact(
            a,
            b,
            "the ends of the pieces along one curve, of which the outermost are looked for: ends that agree but for \
             rounding are the same place",
        )
    };
    [
        stretches.iter().min_by(|a, b| along(a.from, b.from)),
        stretches.iter().max_by(|a, b| along(a.to, b.to)),
    ]
    .map(|piece| piece.expect("a whole has a piece"))
}

/// Turns the pieces on a closed curve of the period `period` so that they follow one another from the end of the widest
/// gap between them on: the outermost ends then leave that gap out.
fn around(stretches: &mut [Stretch], period: f64) {
    let start = stretches[0].from;
    for stretch in stretches.iter_mut() {
        let from = representative_from(stretch.from, start, period);
        stretch.to += from - stretch.from;
        stretch.from = from;
    }
    stretches.sort_by(|a, b| {
        compare_exact(
            a.from,
            b.from,
            "the starts of the pieces of a closed curve, which do not lie on one another: the order around it",
        )
    });
    // The gap before every piece, the widest as the least of their negatives.
    let count = stretches.len();
    let before: Vec<f64> = (0..count)
        .map(|k| match k {
            0 => stretches[count - 1].to - period - stretches[0].from,
            _ => stretches[k - 1].to - stretches[k].from,
        })
        .collect();
    let first = first_of_least(&before, 0.0);
    for stretch in &mut stretches[..first] {
        stretch.from += period;
        stretch.to += period;
    }
}

impl CurveSource {
    /// Whether `other` has the very curve of this source.
    fn has_curve_of(&self, other: &CurveSource) -> bool {
        equal_exact(
            &self.curve,
            &other.curve,
            "the curves of two pieces of one edge are copies of one curve",
        )
    }

    /// Whether `other` lies on the line, the circle or the other curve this source lies on: the same curve, or a line
    /// or a circle that agrees with it within the tolerances of both.
    fn runs_along(&self, other: &CurveSource) -> bool {
        let tol = self.tol + other.tol;
        match (&self.curve, &other.curve) {
            (Curve::Line(a), Curve::Line(_)) => {
                let foot = |p: Vec3| a.origin() + a.direction() * (p - a.origin()).dot(a.direction());
                let mut ends = [other.t0, other.t1].into_iter().map(|t| other.curve.eval(t));
                ends.all(|p| p.coincides(foot(p), tol))
            }
            (Curve::Circle(a), Curve::Circle(b)) => a.coincides(b, tol),
            _ => self.has_curve_of(other),
        }
    }

    /// Whether `other` lies where this source lies, from end to end within the tolerances of both, whichever way the
    /// two run.
    fn lies_on(&self, other: &CurveSource) -> bool {
        let tol = self.tol + other.tol;
        let places = |c: &CurveSource| [c.t0, 0.5 * (c.t0 + c.t1), c.t1].map(|t| c.curve.eval(t));
        let ([a, b, c], [p, q, r]) = (places(self), places(other));
        self.runs_along(other)
            && b.coincides(q, tol)
            && ((a.coincides(p, tol) && c.coincides(r, tol)) || (a.coincides(r, tol) && c.coincides(p, tol)))
    }

    /// Where `piece`, which runs along this source, lies on its curve; none for a piece without points at its ends.
    fn stretch_of(&self, piece: &CurveSource) -> Option<Stretch> {
        let [a, b] = piece.ends.clone()?;
        if self.has_curve_of(piece) {
            return Some(Stretch {
                from: piece.t0,
                to: piece.t1,
                ends: [a, b],
            });
        }
        let [start, end] = [piece.t0, piece.t1].map(|t| piece.curve.eval(t));
        let (from, to, along) = match (&self.curve, &piece.curve) {
            (Curve::Line(line), Curve::Line(other)) => {
                let at = |p: Vec3| (p - line.origin()).dot(line.direction());
                (at(start), at(end), line.direction().dot(other.direction()))
            }
            (Curve::Circle(circle), Curve::Circle(other)) => {
                let at = |p: Vec3| {
                    let local = circle.frame().local(p);
                    atan2(local.y, local.x)
                };
                let along = circle.frame().z().dot(other.frame().z());
                let turned = piece.t1 - piece.t0;
                match runs_with(along) {
                    true => (at(start), at(start) + turned, along),
                    false => (at(end) + turned, at(end), along),
                }
            }
            _ => unreachable!("a piece on a curve that is no line and no circle has the curve itself"),
        };
        Some(match runs_with(along) {
            true => Stretch { from, to, ends: [a, b] },
            false => Stretch {
                from: to,
                to: from,
                ends: [b, a],
            },
        })
    }
}

/// Whether two directions on one line run the same way, by their product `along`.
///
/// # Preconditions
/// The directions are parallel or opposite.
fn runs_with(along: f64) -> bool {
    match compare_exact(
        along,
        0.0,
        "the product of two unit vectors that are parallel or opposite is 1 or -1 but for their tolerance",
    ) {
        Ordering::Greater => true,
        Ordering::Less | Ordering::Equal => false,
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{PI, TAU};

    use pm_geometry::{Circle, Frame, Line};
    use pm_naming::{Evidence, Key, Link, LinkKind};
    use pm_numerics::LINEAR_RESOLUTION;

    use super::*;
    use crate::derive::{projected, role};

    /// The object the sketch knows as number 1, every other number a piece of it.
    fn object(number: u32) -> Name {
        let feature = |n| Name::numbered(None, Token::Extrude, n);
        let line = Name::numbered(None, Token::Line, FIRST_NUMBER);
        let whole = Name::created(feature(1), Token::Side, vec![line]);
        if number == 1 {
            return whole;
        }
        let key = Key {
            evidence: Evidence::Stored(vec![number]),
            rank: NO_RANK,
            ambiguous: false,
        };
        Name::linked(whole, Link::new(LinkKind::Piece, feature(2), key, None))
    }

    /// A vertex of the model by its number.
    fn vertex(number: u32) -> Name {
        Name::numbered(None, Token::Import, number)
    }

    /// The piece [t0, t1] of a curve as the image of `name`, from vertex `a` to vertex `b`.
    fn piece(name: u32, curve: &Curve, (t0, t1): (f64, f64), (a, b): (u32, u32)) -> Source {
        let name = object(name);
        let ends = [(vertex(a), curve.eval(t0)), (vertex(b), curve.eval(t1))];
        let (center, mid) = (role(Token::Center, &name), role(Token::Mid, &name));
        let source = CurveSource::named(name, curve.clone(), t0, t1, LINEAR_RESOLUTION, Some(ends), center, mid);
        Source::Curve(Box::new(source))
    }

    /// Object 1, of which the sketch uses something.
    fn known(ranked: bool) -> [SourceInUse; 1] {
        [SourceInUse {
            name: object(1),
            ranked,
        }]
    }

    /// Every other object is a piece of object 1.
    fn all_pieces(_: &Name, _: &Name) -> Relation {
        Relation::Inside
    }

    fn line(from: Vec3, to: Vec3) -> (Curve, f64) {
        let (line, length) = Line::from_to(from, to).expect("two places");
        (Curve::Line(line), length)
    }

    fn circle(radius: f64) -> Curve {
        let frame = Frame::new(Vec3::new(3.0, 1.0, 0.0), Vec3::Z, Vec3::X).expect("a frame");
        Curve::Circle(Circle::new(frame, radius))
    }

    /// The only whole, with its range and the vertices at its ends.
    fn only(found: Vec<Whole>) -> (Whole, (f64, f64), Option<[DerivedKey; 2]>) {
        let [whole] = <[Whole; 1]>::try_from(found).unwrap_or_else(|found| panic!("{} wholes", found.len()));
        let (range, ends) = ((whole.source.t0, whole.source.t1), whole.source.ends.clone());
        (whole, range, ends.map(|[a, b]| [a.0, b.0]))
    }

    #[test]
    fn the_pieces_of_an_edge_are_its_range_from_the_first_to_the_last() {
        let (edge, _) = line(Vec3::ZERO, Vec3::X * 40.0);
        let pieces = [
            piece(3, &edge, (25.0, 30.0), (5, 6)),
            piece(2, &edge, (0.0, 15.0), (1, 4)),
            piece(4, &edge, (33.0, 40.0), (7, 2)),
        ];
        let (whole, range, ends) = only(wholes(&pieces, &known(false), all_pieces));
        assert_eq!(range, (0.0, 40.0));
        assert_eq!(
            ends,
            Some([projected(&vertex(1)), projected(&vertex(2))]),
            "the outermost vertices"
        );
        assert_eq!(
            (whole.source.name.clone(), whole.source.key.clone()),
            (object(1), projected(&object(1)))
        );
        assert_eq!(whole.pieces, [3, 2, 4].map(|n| projected(&object(n))));
    }

    #[test]
    fn the_pieces_of_a_split_line_are_measured_along_the_first_whichever_way_they_run() {
        let (first, l1) = line(Vec3::new(10.0, 0.0, 0.0), Vec3::new(20.0, 0.0, 0.0));
        let (second, l2) = line(Vec3::new(40.0, 0.0, 0.0), Vec3::new(20.0, 0.0, 0.0));
        let pieces = [
            piece(2, &first, (0.0, l1), (1, 2)),
            piece(3, &second, (0.0, l2), (3, 2)),
        ];
        let (whole, range, ends) = only(wholes(&pieces, &known(false), all_pieces));
        assert_eq!(range, (0.0, 30.0));
        assert_eq!(ends, Some([projected(&vertex(1)), projected(&vertex(3))]));
        assert!(
            whole
                .source
                .curve
                .eval(30.0)
                .coincides(Vec3::X * 40.0, LINEAR_RESOLUTION)
        );
        // A line beside the other is no piece of the same curve, so there is nothing to join.
        let (beside, l3) = line(Vec3::new(30.0, 1.0, 0.0), Vec3::new(50.0, 1.0, 0.0));
        let apart = [
            piece(2, &first, (0.0, l1), (1, 2)),
            piece(3, &beside, (0.0, l3), (3, 4)),
        ];
        assert!(wholes(&apart, &known(false), all_pieces).is_empty());
    }

    #[test]
    fn around_a_circle_the_widest_gap_is_left_out() {
        // Two arcs of circles of their own, as those of a sketch are: from 0 to 1 and from 2 to 6, the gaps between
        // them 1 and 2π − 6 wide.
        let (one, other) = (circle(5.0), circle(5.0 + 0.5 * LINEAR_RESOLUTION));
        let arcs = [piece(2, &one, (0.0, 1.0), (1, 2)), piece(3, &other, (2.0, 6.0), (3, 4))];
        let (_, (from, to), ends) = only(wholes(&arcs, &known(false), all_pieces));
        assert!(
            (from - 2.0).abs() < 1e-9 && (to - TAU - 1.0).abs() < 1e-9,
            "{from} to {to}"
        );
        assert_eq!(ends, Some([projected(&vertex(3)), projected(&vertex(2))]));
        // Two halves close it, and it has no ends.
        let halves = [piece(2, &one, (0.0, PI), (1, 2)), piece(3, &one, (PI, TAU), (2, 1))];
        let (_, (from, to), ends) = only(wholes(&halves, &known(false), all_pieces));
        assert!((to - from - TAU).abs() < 1e-12 && ends.is_none());
    }

    #[test]
    fn what_is_whole_or_known_in_pieces_has_no_whole() {
        let (edge, _) = line(Vec3::ZERO, Vec3::X * 40.0);
        let there = [
            piece(1, &edge, (0.0, 40.0), (1, 2)),
            piece(2, &edge, (5.0, 10.0), (3, 4)),
        ];
        assert!(
            wholes(&there, &known(false), all_pieces).is_empty(),
            "the object itself is there"
        );
        let one = [piece(2, &edge, (0.0, 15.0), (1, 4))];
        assert!(wholes(&one, &known(false), all_pieces).is_empty(), "a single piece");
        // Two pieces under one name, e.g. of an edge of a region: they are joined unless the sketch knows both.
        let own = [
            piece(1, &edge, (0.0, 15.0), (1, 3)),
            piece(1, &edge, (15.0, 40.0), (3, 2)),
        ];
        assert_eq!(
            only(wholes(&own, &known(false), |_, _| Relation::Disjoint)).1,
            (0.0, 40.0)
        );
        assert!(wholes(&own, &known(true), |_, _| Relation::Disjoint).is_empty());
        // An edge that two faces have is there twice, and is one, in whichever direction either has it.
        let (back, length) = line(Vec3::X * 40.0, Vec3::ZERO);
        for again in [
            piece(1, &edge, (0.0, 40.0), (1, 2)),
            piece(1, &back, (0.0, length), (2, 1)),
        ] {
            let twice = [piece(1, &edge, (0.0, 40.0), (1, 2)), again];
            assert!(wholes(&twice, &known(false), |_, _| Relation::Disjoint).is_empty());
        }
        let twice = [(0.0, 15.0, 1, 3), (0.0, 15.0, 1, 3)].map(|(a, b, p, q)| piece(2, &edge, (a, b), (p, q)));
        assert!(wholes(&twice, &known(false), all_pieces).is_empty(), "one piece twice");
        // The object under another name, next to a part of it.
        let under_another_name = |_: &Name, now: &Name| match *now == object(2) {
            true => Relation::Same,
            false => Relation::Inside,
        };
        assert!(wholes(&there[1..], &known(false), under_another_name).is_empty());
        let and_a_part = [
            piece(2, &edge, (0.0, 40.0), (1, 2)),
            piece(3, &edge, (5.0, 10.0), (3, 4)),
        ];
        assert!(wholes(&and_a_part, &known(false), under_another_name).is_empty());
        // Unrelated objects are no pieces.
        let others = [
            piece(2, &edge, (0.0, 15.0), (1, 4)),
            piece(3, &edge, (25.0, 40.0), (5, 2)),
        ];
        assert!(wholes(&others, &known(false), |_, _| Relation::Disjoint).is_empty());
    }

    #[test]
    fn several_objects_that_are_it_by_their_names_are_its_pieces() {
        // A piece of an edge that a further cut parts: by their neighbours both parts are the piece.
        let (edge, _) = line(Vec3::ZERO, Vec3::X * 40.0);
        let pieces = [
            piece(2, &edge, (0.0, 15.0), (1, 4)),
            piece(3, &edge, (25.0, 30.0), (5, 6)),
            piece(4, &edge, (35.0, 40.0), (7, 2)),
        ];
        let by_neighbours = |_: &Name, now: &Name| match *now == object(4) {
            true => Relation::Disjoint,
            false => Relation::Same,
        };
        let (whole, range, _) = only(wholes(&pieces, &known(false), by_neighbours));
        assert_eq!(range, (0.0, 30.0));
        assert_eq!(whole.pieces, [2, 3].map(|n| projected(&object(n))));
    }

    #[test]
    fn pieces_on_two_curves_are_two_wholes_told_apart_by_ranks() {
        let ((low, _), (high, _)) = (
            line(Vec3::ZERO, Vec3::X * 40.0),
            line(Vec3::Y * 9.0, Vec3::new(40.0, 9.0, 0.0)),
        );
        let pieces = [
            piece(2, &low, (0.0, 15.0), (1, 2)),
            piece(3, &high, (0.0, 10.0), (3, 4)),
            piece(4, &low, (25.0, 40.0), (5, 6)),
            piece(5, &high, (30.0, 40.0), (7, 8)),
        ];
        let found = wholes(&pieces, &known(false), all_pieces);
        let ranks: Vec<u32> = found.iter().map(|whole| whole.source.key.rank).collect();
        assert_eq!(ranks, [FIRST_NUMBER, FIRST_NUMBER + 1]);
        assert!(
            found
                .iter()
                .all(|whole| (whole.source.t0, whole.source.t1) == (0.0, 40.0))
        );
    }
}
