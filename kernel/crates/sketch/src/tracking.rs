//! Tracking: which of the objects a derivation yields now is which of those the sketch has of it.
//!
//! A derivation names what it yields after the objects it takes it from, and tells several from one object apart by a
//! rank. Both change with the model although the objects are still there: a face that is split or bounds a changed
//! region gives another name to every edge and vertex at it, and a curve that crosses the plane once more has its
//! crossings counted anew. So an object of the sketch is not found by its name alone. It goes on in what the
//! derivation yields
//!
//! 1. from the same objects in the same role,
//! 2. else from the same objects under the names they have now ([`Relation::Same`]),
//! 3. else from a piece of them, from what they are a piece of, or from both ([`Relation::Inside`],
//!    [`Relation::Contains`], [`Relation::Overlaps`]),
//! 4. else from one of several alike of which the names do not tell which it is ([`Relation::Unclear`]), where the
//!    places do ([`by_place`]),
//!
//! each of either at most once and as many as can. Where a rule leaves a choice, e.g. between two crossings of one
//! curve, the places decide: of all assignments the one with the least sum of the squares of the distances between
//! where the objects lay and where they lie now ([`least_assignment`]). A move of all of them together changes nothing
//! about it, however far it goes, which looking for the nearest would not survive; and objects that lie equally far,
//! e.g. the two crossings that a curve touching the plane falls into, are taken in their order, so that rounding
//! decides nothing.
//!
//! Names tell those that are alike, e.g. the edges a slot leaves on both sides of a column, by how far they moved in
//! space, and no longer where the model moved far at once. A sketch goes along with what it lies in, so in it the same
//! edges may lie where they lay. Where it moved relative to them as well, nothing tells which one is meant, and an
//! object that something uses is lost: a visible error is better than a silent swap.
//!
//! An object that finds nothing of its own although what it was taken from is still there, as a part of something
//! larger in which another object goes on (two edges that became one), or because two objects of it fall together (the
//! two crossings of a curve that only touches the plane now, or two points of one vertex, which lay at one place
//! before), is told so: it is not gone.

use std::collections::BTreeMap;

use pm_naming::{Choice, Evidence, Name, NameKey, Relation, SplitGroup};
use pm_numerics::{
    Box3, DisjointSets, LINEAR_RESOLUTION, Vec3, first_of_least, largest_exact, least_assignment, smaller_exact, sqrt,
};

/// Where an object lies: a point at one place three times, a curve at its start, its middle and its end, a closed one
/// at the ends of a diameter and its centre.
///
/// # Cost
/// 72 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Place(pub(crate) [Vec3; 3]);

impl Place {
    /// The sum of the squares of the distances from the places of `other`, taken along the curve or against it,
    /// whichever is less: which way a curve runs is no matter of where it lies.
    fn apart(&self, other: &Place) -> f64 {
        let ([a, b, c], [p, q, r]) = (self.0, other.0);
        let square = |d: Vec3| d.dot(d);
        smaller_exact(
            square(a - p) + square(c - r),
            square(a - r) + square(c - p),
            "two sums over the same places, of which the smaller is the distance: a tie changes nothing",
        ) + square(b - q)
    }

    /// The box around it.
    fn bounds(&self) -> Box3 {
        self.0
            .iter()
            .fold(Box3::empty(), |bounds, &p| bounds.union(&Box3::new(p, p)))
    }

    /// Whether both are the same place, each of the three within `tol`, whichever way the curve runs.
    pub(crate) fn coincides(&self, other: &Place, tol: f64) -> bool {
        let ([a, b, c], [p, q, r]) = (self.0, other.0);
        b.coincides(q, tol)
            && ((a.coincides(p, tol) && c.coincides(r, tol)) || (a.coincides(r, tol) && c.coincides(p, tol)))
    }
}

/// An object of a derivation for finding it again.
#[derive(Clone, Debug)]
pub(crate) struct Image {
    /// What it is named after: `created(derivation, role, sources)` without its rank, its own name first, then those
    /// after further sources of the same object. The creator is the same in all names that are compared, whichever
    /// derivation gave them.
    pub(crate) stems: Vec<Name>,
    /// Where it lies.
    pub(crate) place: Place,
    /// Whether two objects of its name fall together in it.
    pub(crate) double: bool,
}

/// In what an object goes on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Tracked {
    /// In an object yielded now that is its own.
    At {
        /// The position among what the derivation yields now.
        at: usize,
        /// Whether that is only one of several pieces the object it was taken from is in now.
        one_of_pieces: bool,
    },
    /// In the object at this position, in which another object goes on as well: what it was taken from is a part of
    /// what that one is taken from now, or both fall together.
    With(usize),
    /// In nothing.
    Gone,
}

/// The relation of an object of the sketch to one yielded now, by their positions in the lists.
type Related = (usize, Relation);

/// In what each of the objects `had` goes on among those yielded now, by the rules of the module.
///
/// # Parameters
/// - `had`: the objects the sketch has, in the order that decides a tie; none for one that is not looked for.
/// - `now`: the objects the derivation yields now, in the order that decides a tie.
/// - `relate`: how the object with the second name, one of now, relates to the one the first names.
///
/// # Returns
/// Per object of `had` its continuation, `Gone` for one that is not looked for; no object of `now` occurs twice as
/// [`Tracked::At`].
///
/// # Cost
/// For the objects found under their own names a lookup each; for every other one a query of an index of the names of
/// now, and a relation per name it offers. Where several can go on in several, [`least_assignment`] among them.
pub(crate) fn tracked(
    had: &[Option<Image>],
    now: &[Image],
    relate: &impl Fn(&Name, &Name) -> Relation,
) -> Vec<Tracked> {
    let mut found: Vec<Option<usize>> = vec![None; had.len()];
    let mut taken = vec![false; now.len()];
    let mut by_hash: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    for (j, image) in now.iter().enumerate() {
        for stem in &image.stems {
            by_hash.entry(stem.hash()).or_default().push(j);
        }
    }
    let same_name = |image: &Image| -> Vec<usize> {
        let Some(stem) = image.stems.first() else {
            return Vec::new();
        };
        let named = by_hash.get(&stem.hash()).map_or(&[][..], Vec::as_slice);
        let mut named: Vec<usize> = named.iter().copied().filter(|&j| now[j].stems.contains(stem)).collect();
        named.dedup();
        named
    };
    let candidates = had
        .iter()
        .map(|image| image.as_ref().map_or_else(Vec::new, same_name))
        .collect();
    assign(candidates, had, now, &mut found, &mut taken);
    let related = relations(had, now, &found, relate);
    let by_relation = |rule: fn(Relation) -> bool| -> Vec<Vec<usize>> {
        let of = |list: &Vec<Related>| list.iter().filter(|(_, r)| rule(*r)).map(|(j, _)| *j).collect();
        related.iter().map(of).collect()
    };
    assign(by_relation(|r| r == Relation::Same), had, now, &mut found, &mut taken);
    let in_part = |r: Relation| matches!(r, Relation::Inside | Relation::Contains | Relation::Overlaps);
    let unfound: Vec<bool> = found.iter().map(Option::is_none).collect();
    assign(by_relation(in_part), had, now, &mut found, &mut taken);
    let unclear = by_place(&by_relation(|r| r == Relation::Unclear), had, now, &found, &taken);
    assign(unclear, had, now, &mut found, &mut taken);
    let with = |i: usize, rule: fn(Relation) -> bool| related[i].iter().filter(move |(_, r)| rule(*r)).map(|(j, _)| *j);
    found
        .iter()
        .enumerate()
        .map(|(i, &at)| match (at, &had[i]) {
            (Some(at), _) => Tracked::At {
                at,
                one_of_pieces: unfound[i]
                    && with(i, |r| matches!(r, Relation::Inside | Relation::Overlaps)).count() > 1,
            },
            (None, None) => Tracked::Gone,
            (None, Some(image)) => {
                let wholes = with(i, |r| matches!(r, Relation::Contains | Relation::Overlaps));
                let lay_together = |j: usize| {
                    let took = found
                        .iter()
                        .position(|&at| at == Some(j))
                        .and_then(|taker| had[taker].as_ref());
                    took.is_some_and(|taker| {
                        taker.stems.first() == image.stems.first()
                            && taker.place.coincides(&image.place, LINEAR_RESOLUTION)
                    })
                };
                let doubles = same_name(image)
                    .into_iter()
                    .filter(|&j| now[j].double || lay_together(j));
                let others: Vec<usize> = doubles.chain(wholes).collect();
                match others.is_empty() {
                    true => Tracked::Gone,
                    false => Tracked::With(others[nearest(image, &others, now)]),
                }
            }
        })
        .collect()
}

/// Which of the objects of now that the names relate to an object of `had` as unclear lies clearly where that one lay,
/// for those of both that have found nothing yet: by the measure the names themselves tell pieces by where they lie
/// ([`SplitGroup::choose`]), over the places in the sketch.
///
/// # Parameters
/// - `unclear`: per object of `had` the objects of `now` of which the names do not tell whether they are it.
///
/// # Returns
/// The same lists without those that lie clearly nearest to none of `had`, or to another one.
///
/// # Cost
/// Per object of `now` that may be several, a comparison of its box with that of each of them.
fn by_place(
    unclear: &[Vec<usize>],
    had: &[Option<Image>],
    now: &[Image],
    found: &[Option<usize>],
    taken: &[bool],
) -> Vec<Vec<usize>> {
    let mut alike: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, list) in unclear.iter().enumerate().filter(|&(i, _)| found[i].is_none()) {
        for &j in list.iter().filter(|&&j| !taken[j]) {
            alike.entry(j).or_default().push(i);
        }
    }
    let mut clear = vec![Vec::new(); had.len()];
    for (j, among) in alike {
        let bounds = |i: &usize| {
            let image = had[*i].as_ref().expect("an object the names relate is looked for");
            image.place.bounds()
        };
        // Their names tell nothing more, so nothing but the places is given.
        let nothing = vec![Evidence::Around(Vec::new()); among.len()];
        let lay = SplitGroup::ranked(nothing, among.iter().map(bounds).collect());
        if let Choice::Member(k) = lay.choose(&SplitGroup::single(now[j].place.bounds()), 0) {
            clear[among[k as usize]].push(j);
        }
    }
    clear
}

/// The place in `among`, positions of objects of `now`, at least one, of the object nearest to `image`; the first of
/// those equally far.
fn nearest(image: &Image, among: &[usize], now: &[Image]) -> usize {
    let apart: Vec<f64> = among.iter().map(|&j| image.place.apart(&now[j].place)).collect();
    let largest = largest_exact(
        apart.iter().copied(),
        0.0,
        "the largest of the distances bounds what a tolerance of the places changes in each of them",
    );
    first_of_least(&apart, tie(largest))
}

/// How every object of `had` that has not gone on yet relates to those of `now`, the best relation over the names of
/// each: those it relates to, ascending.
///
/// # Cost
/// An index of the names of `now` where an object is looked for, a query of it per object, and a relation per name it
/// offers.
fn relations(
    had: &[Option<Image>],
    now: &[Image],
    found: &[Option<usize>],
    relate: &impl Fn(&Name, &Name) -> Relation,
) -> Vec<Vec<Related>> {
    let mut related: Vec<Vec<Related>> = vec![Vec::new(); had.len()];
    if (0..had.len()).all(|i| had[i].is_none() || found[i].is_some()) {
        return related;
    }
    let mut by_key: BTreeMap<NameKey, Vec<usize>> = BTreeMap::new();
    for (j, image) in now.iter().enumerate() {
        for key in image.stems.iter().flat_map(Name::keys) {
            let under = by_key.entry(key).or_default();
            if under.last() != Some(&j) {
                under.push(j);
            }
        }
    }
    let under = |key: NameKey| by_key.get(&key).map_or(&[][..], Vec::as_slice);
    for (i, image) in had.iter().enumerate() {
        let (Some(image), None) = (image, found[i]) else {
            continue;
        };
        let Some(stem) = image.stems.first() else {
            continue;
        };
        for &j in stem.query().answer(&under).iter() {
            let relation = now[j]
                .stems
                .iter()
                .map(|other| relate(stem, other))
                .fold(Relation::Disjoint, Relation::better);
            if relation != Relation::Disjoint {
                related[i].push((j, relation));
            }
        }
    }
    related
}

/// Assigns the objects of `had` that have not gone on yet to their `candidates` that are still to be had: as many as
/// can, at the least sum of the squares of their distances ([`Place::apart`]).
///
/// # Cost
/// Linear where every object has at most one candidate of its own; else [`least_assignment`] per group of objects that
/// share candidates.
fn assign(
    candidates: Vec<Vec<usize>>,
    had: &[Option<Image>],
    now: &[Image],
    found: &mut [Option<usize>],
    taken: &mut [bool],
) {
    let open: Vec<Vec<usize>> = candidates
        .into_iter()
        .enumerate()
        .map(|(i, list)| match found[i] {
            Some(_) => Vec::new(),
            None => list.into_iter().filter(|&j| !taken[j]).collect(),
        })
        .collect();
    // The objects and their candidates that hang together: `had` first, then `now`.
    let mut sets = DisjointSets::new(had.len() + now.len());
    for (i, list) in open.iter().enumerate() {
        for &j in list {
            sets.union(i, had.len() + j);
        }
    }
    let involved: Vec<usize> = (0..had.len()).filter(|&i| !open[i].is_empty()).collect();
    let mut groups: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for i in involved {
        groups.entry(sets.find(i)).or_default().push(i);
    }
    for rows in groups.into_values() {
        let mut columns: Vec<usize> = rows.iter().flat_map(|&i| open[i].iter().copied()).collect();
        columns.sort_unstable();
        columns.dedup();
        let apart = |row: usize, column: usize| -> Option<f64> {
            let (i, j) = (rows[row], columns[column]);
            let image = had[i].as_ref().expect("an object with candidates is looked for");
            open[i].contains(&j).then(|| image.place.apart(&now[j].place))
        };
        let largest = largest_exact(
            (0..rows.len()).flat_map(|r| (0..columns.len()).filter_map(move |c| apart(r, c))),
            0.0,
            "the largest of the distances bounds what a tolerance of the places changes in each of them",
        );
        for (row, column) in least_assignment(rows.len(), columns.len(), apart, tie(largest))
            .into_iter()
            .enumerate()
        {
            if let Some(column) = column {
                found[rows[row]] = Some(columns[column]);
                taken[columns[column]] = true;
            }
        }
    }
}

/// How far two sums of squares of distances of at most `largest` may lie apart and still say that both distances are
/// the same: two places are known within the linear resolution each, so a distance d within twice that, r, and its
/// square within 2·d·r.
fn tie(largest: f64) -> f64 {
    let resolution = LINEAR_RESOLUTION + LINEAR_RESOLUTION;
    2.0 * sqrt(largest) * resolution
}

#[cfg(test)]
mod tests {
    use pm_naming::Token;

    use super::*;

    /// What the object from source `source` in the role `Pierce` is called.
    fn stem(source: u32) -> Name {
        let creator = Name::numbered(None, Token::Sketch, 1);
        Name::created(
            creator,
            Token::Pierce,
            vec![Name::numbered(None, Token::Import, source)],
        )
    }

    /// A point from source `source` at (x, 0, 0).
    fn at(source: u32, x: f64) -> Image {
        Image {
            stems: vec![stem(source)],
            place: Place([Vec3::X * x; 3]),
            double: false,
        }
    }

    fn looked_for(images: &[Image]) -> Vec<Option<Image>> {
        images.iter().cloned().map(Some).collect()
    }

    /// Names that relate only to themselves.
    fn unrelated(_: &Name, _: &Name) -> Relation {
        Relation::Disjoint
    }

    fn found(list: &[Tracked]) -> Vec<Option<usize>> {
        list.iter()
            .map(|t| match t {
                Tracked::At { at, .. } => Some(*at),
                Tracked::With(_) | Tracked::Gone => None,
            })
            .collect()
    }

    #[test]
    fn objects_of_one_name_are_told_apart_by_where_they_lie() {
        let had = looked_for(&[at(1, 0.0), at(1, 10.0)]);
        // Counted the other way around, moved together by more than they lie apart, and one more at either side.
        let cases: [(&[f64], [usize; 2]); 5] = [
            (&[10.0, 0.0], [1, 0]),
            (&[25.0, 35.0], [0, 1]),
            (&[35.0, 25.0], [1, 0]),
            (&[-9.0, 0.5, 10.5], [1, 2]),
            (&[0.5, 10.5, 19.0], [0, 1]),
        ];
        for (places, [first, second]) in cases {
            let now: Vec<Image> = places.iter().map(|&x| at(1, x)).collect();
            let went = tracked(&had, &now, &unrelated);
            assert_eq!(found(&went), [Some(first), Some(second)], "{places:?}");
        }
        // One of two is gone: the other goes on where it lies.
        let went = tracked(&had, &[at(1, 11.0)], &unrelated);
        assert_eq!(found(&went), [None, Some(0)]);
        assert_eq!(went[0], Tracked::Gone, "it is no part of the other");
        // Unless both fall together in what is left.
        let touch = Image {
            double: true,
            ..at(1, 11.0)
        };
        let went = tracked(&had, &[touch], &unrelated);
        assert_eq!((found(&went), went[0]), (vec![None, Some(0)], Tracked::With(0)));
        // Two that lay at one place are both in the one there is, wherever it lies now.
        let together = looked_for(&[at(1, 5.0), at(1, 5.0)]);
        let went = tracked(&together, &[at(1, 11.0)], &unrelated);
        assert_eq!((found(&went), went[1]), (vec![Some(0), None], Tracked::With(0)));
    }

    #[test]
    fn of_two_that_lie_equally_far_the_first_is_taken() {
        let had = looked_for(&[at(1, 5.0)]);
        for noise in [0.0, LINEAR_RESOLUTION / 10.0, -LINEAR_RESOLUTION / 10.0] {
            let went = tracked(&had, &[at(1, 3.0 - noise), at(1, 7.0)], &unrelated);
            assert_eq!(found(&went), [Some(0)], "{noise}");
        }
        let went = tracked(&had, &[at(1, 3.0 - 10.0 * LINEAR_RESOLUTION), at(1, 7.0)], &unrelated);
        assert_eq!(found(&went), [Some(1)], "beyond the resolution the nearer one");
    }

    /// Edge 1 between face 1 and face 2, with face 1 in several pieces told apart by numbers: the edge at piece
    /// `piece`, the edge as it was for none.
    fn edge(piece: Option<u32>) -> Name {
        use pm_naming::{Evidence, Key, Link, LinkKind, NO_RANK};
        let face = |n: u32| Name::created(Name::numbered(None, Token::Extrude, 1), Token::Side, vec![stem(n)]);
        let first = match piece {
            None => face(1),
            Some(number) => {
                let key = Key {
                    evidence: Evidence::Stored(vec![number]),
                    rank: NO_RANK,
                    ambiguous: false,
                };
                let cut = Name::numbered(None, Token::Extrude, 2);
                Name::linked(face(1), Link::new(LinkKind::Piece, cut, key, None))
            }
        };
        Name::edge(vec![first, face(2)])
    }

    fn line(name: Name, from: f64, to: f64) -> Image {
        Image {
            stems: vec![name],
            place: Place([from, (from + to) / 2.0, to].map(|x| Vec3::X * x)),
            double: false,
        }
    }

    fn by_name(had: &Name, now: &Name) -> Relation {
        had.relate(now, &crate::test_support::Nowhere).relation
    }

    #[test]
    fn its_own_name_goes_before_the_same_object_and_that_before_a_piece_and_a_place_goes_last() {
        // What was the edge is the one at piece 1 now, and the one at piece 2 is a piece of it. The one at piece 3 lies
        // where it lay, and its name does not tell whether it is it.
        let relate = |_: &Name, now: &Name| match (1..4).find(|&piece| *now == edge(Some(piece))) {
            Some(1) => Relation::Same,
            Some(2) => Relation::Inside,
            _ => Relation::Unclear,
        };
        let had = [Some(line(edge(None), 0.0, 10.0))];
        let now = |piece: Option<u32>, by: f64| line(edge(piece), by, by + 10.0);
        // Whatever goes before is farther away.
        let all = [now(Some(3), 0.0), now(Some(2), 1.0), now(Some(1), 2.0), now(None, 3.0)];
        for (count, expected) in [(1, Some(0)), (2, Some(1)), (3, Some(2)), (4, Some(3))] {
            assert_eq!(found(&tracked(&had, &all[..count], &relate)), [expected], "of {count}");
        }
    }

    #[test]
    fn of_two_alike_goes_on_the_one_that_clearly_lies_where_what_is_left_does() {
        // Their names do not tell which of them is left. They lie in a stretch of 40.
        let unclear = |_: &Name, _: &Name| Relation::Unclear;
        let had = looked_for(&[line(edge(Some(1)), 0.0, 10.0), line(edge(Some(2)), 30.0, 40.0)]);
        let cases = [
            (0.0, [Some(0), None]),
            (30.0, [None, Some(0)]),
            // Moved by less than a quarter of the stretch, and twice as near to the one as to the other.
            (9.0, [Some(0), None]),
            (22.0, [None, Some(0)]),
            // Nearer to the one, but not by enough, or too far from both.
            (12.0, [None, None]),
            (45.0, [None, None]),
        ];
        for (from, expected) in cases {
            let went = tracked(&had, &[line(edge(None), from, from + 10.0)], &unclear);
            assert_eq!(found(&went), expected, "at {from}");
        }
        // Both are left: each goes on where it lies, whatever their order.
        let now = [line(edge(Some(3)), 31.0, 41.0), line(edge(Some(4)), 1.0, 11.0)];
        assert_eq!(found(&tracked(&had, &now, &unclear)), [Some(1), Some(0)]);
    }

    #[test]
    fn an_object_goes_on_in_the_nearest_of_its_pieces_and_a_piece_in_the_whole() {
        let whole = line(edge(None), 0.0, 40.0);
        let pieces = [line(edge(Some(1)), 0.0, 10.0), line(edge(Some(2)), 12.0, 40.0)];
        assert_eq!(
            tracked(&[Some(whole.clone())], &pieces, &by_name),
            [Tracked::At {
                at: 1,
                one_of_pieces: true
            }]
        );
        // The only piece left is no one of several.
        assert_eq!(
            tracked(&[Some(whole.clone())], &pieces[..1], &by_name),
            [Tracked::At {
                at: 0,
                one_of_pieces: false
            }]
        );
        // Back again: one piece goes on in the whole, of which the other is a part.
        assert_eq!(
            tracked(&looked_for(&pieces), std::slice::from_ref(&whole), &by_name),
            [
                Tracked::With(0),
                Tracked::At {
                    at: 0,
                    one_of_pieces: false
                }
            ]
        );
        // A piece that is there itself is not looked for among the others.
        let went = tracked(&looked_for(&pieces[1..]), &pieces, &by_name);
        assert_eq!(found(&went), [Some(1)]);
    }

    #[test]
    fn an_object_is_found_under_a_further_name_and_only_where_it_is_looked_for() {
        let mut shared = at(9, 0.0);
        shared.stems.push(stem(3));
        assert_eq!(
            found(&tracked(
                &looked_for(&[at(3, 0.0)]),
                std::slice::from_ref(&shared),
                &unrelated
            )),
            [Some(0)]
        );
        assert_eq!(tracked(&[None], &[at(3, 0.0)], &unrelated), [Tracked::Gone]);
        assert_eq!(tracked(&[], &[shared], &unrelated), []);
        assert_eq!(tracked(&looked_for(&[at(3, 0.0)]), &[], &unrelated), [Tracked::Gone]);
    }

    #[test]
    fn a_place_is_the_same_whichever_way_a_curve_runs() {
        let along = Place([0.0, 1.0, 3.0].map(|x| Vec3::X * x));
        let back = Place([3.0, 1.0, 0.0].map(|x| Vec3::X * x));
        assert!(along.coincides(&back, LINEAR_RESOLUTION));
        assert_eq!(along.apart(&back), 0.0);
        let moved = Place([0.0, 1.0, 4.0].map(|x| Vec3::X * x));
        assert!(!along.coincides(&moved, LINEAR_RESOLUTION));
        assert_eq!(along.apart(&moved), 1.0);
        // Another middle between the same ends is another curve.
        let bent = Place([Vec3::ZERO, Vec3::X + Vec3::Y, Vec3::X * 3.0]);
        assert!(!along.coincides(&bent, LINEAR_RESOLUTION));
    }
}
