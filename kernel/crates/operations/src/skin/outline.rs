//! Whether a point lies in a polygon whose sides have moved, told from each of its sides alone ([`Sides`]).
//!
//! An image covers of its surface what a polygon covers whose sides, the edges of the face, have each gone as far out
//! or in as the image of the face across lets them. Such sides run past each other where one is shorter than what its
//! neighbours go: a notch closes over, a tab drowns. What the moved sides bound is what they wind around at least once.
//!
//! How often they do so follows from the sides one by one, without cutting them with each other. A chain of sides is
//! the sum of its corners, each of the two half-lines that leave it, less the lines that two corners share. The
//! half-lines at a corner that looks outwards wind around a point where both sides have it on their inner side, at one
//! that looks into the polygon where one of them has:
//!
//! | | adds to the number |
//! |---|---|
//! | a side that has the point on its inner side | 1 |
//! | a corner that looks outwards, one of its two sides has the point on its inner side | −1 |
//! | a corner that looks into the polygon, both its sides have | −1 |
//!
//! So of three sides the middle one tells which of its neighbours counts: at the mouth of a notch in the outline of a
//! face a point that the side of the notch has on its inner side lies in the polygon where the outline has it too, and
//! one past that side where the floor of the notch has moved past it.

/// How two sides that follow each other meet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Joint {
    /// In a corner that looks outwards: the polygon turns less than straight on around it.
    LooksOut,
    /// In a corner that looks into the polygon.
    LooksIn,
    /// Straight on, and of the two moved apart the first lies beside the point.
    BesideFirst,
    /// Straight on, and of the two moved apart the second lies beside the point.
    BesideSecond,
}

impl Joint {
    /// What the joint takes away from what its two sides add, that have the point on their inner side or not.
    fn takes(self, first: bool, second: bool) -> i32 {
        i32::from(match self {
            Joint::LooksOut => first || second,
            Joint::LooksIn => first && second,
            Joint::BesideFirst => second,
            Joint::BesideSecond => first,
        })
    }
}

/// The least and the greatest of some numbers.
type Bounds = (i32, i32);

/// The bounds of the numbers of both.
fn over_both(a: Option<Bounds>, b: Option<Bounds>) -> Option<Bounds> {
    match (a, b) {
        (Some((low, high)), Some((lower, higher))) => Some((low.min(lower), high.max(higher))),
        (told, None) | (None, told) => told,
    }
}

/// How often a chain of moved sides, run on beyond its two ends, winds around a point: per what its first side tells of
/// the point (beyond it, on its inner side) and what its last one tells the least and the greatest number, which differ
/// where a side between them does not tell; none where the first or the last tells otherwise.
///
/// # Examples
/// ```ignore
/// // Past the side of a notch in the outline of a face, past which the floor of the notch has moved.
/// let notch = Sides::of(Some(false)).with(Joint::LooksIn, Some(true));
/// let outline = Sides::of(Some(false)).with(Joint::LooksOut, Some(true));
/// assert_eq!(notch.told_with(outline), Some(true));
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Sides([[Option<Bounds>; 2]; 2]);

impl Sides {
    /// One side, which has the point on its inner side or beyond it, or does not tell.
    pub(super) fn of(first: Option<bool>) -> Sides {
        Sides([
            [(first != Some(true)).then_some((0, 0)), None],
            [None, (first != Some(false)).then_some((1, 1))],
        ])
    }

    /// The chain with one more side, which meets its last one in `joint` and has the point on its inner side or not.
    pub(super) fn with(self, joint: Joint, next: Option<bool>) -> Sides {
        let adds = |last: usize, second: usize| i32::from(second == 1) - joint.takes(last == 1, second == 1);
        Sides(self.0.map(|by_last| {
            [0, 1].map(|second| {
                let on = |last: usize| {
                    let adds = adds(last, second);
                    by_last[last].map(|(low, high)| (low + adds, high + adds))
                };
                let is_told_otherwise = next == Some(second == 0);
                (!is_told_otherwise).then(|| over_both(on(0), on(1))).flatten()
            })
        }))
    }

    /// Whether the point lies in what this chain bounds together with `back`, which goes the other way from the same
    /// first side; none where that hangs on a side that does not tell.
    ///
    /// # Preconditions
    /// The two chains begin with the same side.
    pub(super) fn told_with(self, back: Sides) -> Option<bool> {
        let number = [0, 1].map(|first| {
            let [on, back] = [self, back].map(|chain| over_both(chain.0[first][0], chain.0[first][1]));
            let ((low, high), (lower, higher)) = (on?, back?);
            // Both count the side they begin with.
            let twice = i32::from(first == 1);
            Some((low + lower - twice, high + higher - twice))
        });
        match over_both(number[0], number[1])? {
            (1.., _) => Some(true),
            (_, ..=0) => Some(false),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec2;

    use super::*;

    /// A polygon whose sides have moved, each by its own length along its outward normal.
    struct Moved {
        corners: Vec<Vec2>,
        by: Vec<f64>,
    }

    impl Moved {
        /// The unit direction of side `k` and its outward normal, to its right.
        fn along(&self, k: usize) -> (Vec2, Vec2) {
            let way = self.corners[(k + 1) % self.corners.len()] - self.corners[k];
            let along = way.normalized().expect("a side with a length");
            (along, Vec2::new(along.y, -along.x))
        }

        /// Whether side `k` has `p` on its inner side.
        fn has_inside(&self, k: usize, p: Vec2) -> Option<bool> {
            let out = self.along(k).1;
            Some((p - self.corners[k]).dot(out) < self.by[k])
        }

        /// How side `k` meets the next one.
        fn joint(&self, k: usize) -> Joint {
            let next = (k + 1) % self.corners.len();
            let turn = self.along(k).0.cross(self.along(next).0);
            if turn > 0.0 { Joint::LooksOut } else { Joint::LooksIn }
        }

        /// What the sides tell of `p`, from the side `first` on one after the other in both directions, the loop opened
        /// at its corner farthest from `p`.
        fn told(&self, first: usize, p: Vec2) -> Option<bool> {
            let n = self.corners.len();
            let far = |k: &usize| (self.corners[*k] - p).length();
            let opened_at = (0..n).max_by(|a, b| far(a).total_cmp(&far(b))).expect("a corner");
            let (mut on, mut back) = (
                Sides::of(self.has_inside(first, p)),
                Sides::of(self.has_inside(first, p)),
            );
            let mut k = first;
            while (k + 1) % n != opened_at {
                on = on.with(self.joint(k), self.has_inside((k + 1) % n, p));
                k = (k + 1) % n;
            }
            k = first;
            while k != opened_at {
                let before = (k + n - 1) % n;
                back = back.with(self.joint(before), self.has_inside(before, p));
                k = before;
            }
            on.told_with(back)
        }

        /// How often the sides `corners` moved by nothing, or moved and cut with each other, wind around `p`.
        fn winding(&self, is_moved: bool, p: Vec2) -> i32 {
            let n = self.corners.len();
            let meet = |k: usize| {
                let before = (k + n - 1) % n;
                let [(d, out), (e, across)] = [self.along(before), self.along(k)];
                let at = self.corners[k] + out * self.by[before];
                at + d * ((self.corners[k] + across * self.by[k] - at).cross(e) / d.cross(e))
            };
            let corner = |k: usize| if is_moved { meet(k % n) } else { self.corners[k % n] };
            let crosses = |k: usize| {
                let (a, b) = (corner(k), corner(k + 1));
                let is_left = (b - a).cross(p - a) > 0.0;
                match (a.y <= p.y, b.y <= p.y) {
                    (true, false) => i32::from(is_left),
                    (false, true) => -i32::from(!is_left),
                    _ => 0,
                }
            };
            (0..n).map(crosses).sum()
        }
    }

    /// Corners given in pairs of coordinates.
    fn corners(at: &[(f64, f64)]) -> Vec<Vec2> {
        at.iter().map(|&(x, y)| Vec2::new(x, y)).collect()
    }

    /// Points on a grid over the outlines of the tests, clear of their sides and of these moved.
    fn grid() -> impl Iterator<Item = Vec2> {
        let along = |k: i32| f64::from(k) * 0.4937 - 2.031;
        (0..28).flat_map(move |i| (0..22).map(move |j| Vec2::new(along(i), along(j) + 0.017)))
    }

    #[test]
    fn moved_sides_hold_the_points_the_polygon_they_bound_winds_around() {
        // A block with a notch in its top, one with a tab on it, one with a step, and a triangle: every side goes out
        // on its own, past its neighbours as well, so that the notch closes over and the tab drowns.
        let outlines = [
            corners(&[
                (0.0, 0.0),
                (9.0, 0.0),
                (9.0, 5.0),
                (5.0, 5.0),
                (5.0, 4.0),
                (4.0, 4.0),
                (4.0, 5.0),
                (0.0, 5.0),
            ]),
            corners(&[
                (0.0, 0.0),
                (9.0, 0.0),
                (9.0, 5.0),
                (5.0, 5.0),
                (5.0, 6.0),
                (4.0, 6.0),
                (4.0, 5.0),
                (0.0, 5.0),
            ]),
            corners(&[(0.0, 0.0), (9.0, 0.0), (8.0, 3.0), (4.0, 3.5), (5.0, 5.0), (0.0, 6.0)]),
            corners(&[(0.0, 0.0), (6.0, 0.5), (1.0, 5.0)]),
        ];
        let mut in_the_notch = 0;
        for outline in outlines {
            let n = outline.len();
            for start in 0..5 {
                let by = (0..n)
                    .map(|k| [0.0, 2.1, 0.7, 1.3, 0.05][(start + k * (start + 1)) % 5])
                    .collect();
                let polygon = Moved {
                    corners: outline.clone(),
                    by,
                };
                for p in grid().filter(|&p| polygon.winding(false, p) == 0) {
                    let is_held = polygon.winding(true, p) >= 1;
                    in_the_notch += u32::from(is_held);
                    for first in 0..n {
                        assert_eq!(
                            polygon.told(first, p),
                            Some(is_held),
                            "{outline:?} by {:?} at {p:?}",
                            polygon.by
                        );
                    }
                }
            }
        }
        assert!(in_the_notch > 0);
    }

    #[test]
    fn a_hole_past_which_all_its_sides_have_moved_is_gone() {
        // The polygon lies around a square of 3, clockwise.
        let told = |by: [f64; 4], x: f64, y: f64| {
            let polygon = Moved {
                corners: corners(&[(0.0, 0.0), (0.0, 3.0), (3.0, 3.0), (3.0, 0.0)]),
                by: by.to_vec(),
            };
            let p = Vec2::new(x, y);
            let told = [0, 1, 2, 3].map(|first| polygon.told(first, p));
            assert_eq!(told, [told[0]; 4]);
            told[0]
        };
        // One side has moved by 2, over the middle.
        let one = [2.0, 0.5, 0.5, 0.5];
        assert_eq!(told(one, 1.5, 1.5), Some(true));
        assert_eq!(told(one, 2.25, 1.5), Some(false));
        assert_eq!(told(one, 2.75, 1.5), Some(true));
        assert_eq!(told(one, 2.25, 0.25), Some(true));
        // All of them have: the sides wind around the middle as they did before, with every corner on its other side.
        assert_eq!(told([2.0; 4], 1.4, 1.6), Some(true));
        assert_eq!(told([1.0; 4], 1.4, 1.6), Some(false));
    }

    #[test]
    fn of_three_sides_the_middle_one_tells_which_neighbour_counts_from_whichever_the_chain_begins() {
        // The outline, the side of a notch in it and the floor of the notch.
        let alone = |first: Option<bool>| Sides::of(first);
        for case in 0..8 {
            let [outline, side, floor] = [1, 2, 4].map(|bit| Some(case & bit != 0));
            let told = if side == Some(true) { outline } else { floor };
            let on = alone(outline).with(Joint::LooksOut, side).with(Joint::LooksIn, floor);
            let back = alone(floor).with(Joint::LooksIn, side).with(Joint::LooksOut, outline);
            let (to_floor, to_outline) = (
                alone(side).with(Joint::LooksIn, floor),
                alone(side).with(Joint::LooksOut, outline),
            );
            let all = [
                on.told_with(alone(outline)),
                back.told_with(alone(floor)),
                to_floor.told_with(to_outline),
            ];
            assert_eq!(all, [told; 3], "{outline:?} {side:?} {floor:?}");
        }
    }

    #[test]
    fn a_side_that_does_not_tell_leaves_open_only_what_hangs_on_it() {
        let told = |a, joint, b| Sides::of(a).with(joint, b).told_with(Sides::of(a));
        assert_eq!(told(None, Joint::LooksOut, Some(false)), Some(false));
        assert_eq!(told(None, Joint::LooksOut, Some(true)), None);
        assert_eq!(told(None, Joint::LooksIn, Some(true)), Some(true));
        assert_eq!(told(None, Joint::LooksIn, Some(false)), None);
        assert_eq!(told(Some(false), Joint::LooksIn, None), None);
        assert_eq!(told(Some(true), Joint::LooksIn, None), Some(true));
        // Of three the middle one leaves nothing open where both its neighbours have the point on their inner side.
        let between = |a, b| {
            let middle = Sides::of(None);
            middle
                .with(Joint::LooksIn, a)
                .told_with(middle.with(Joint::LooksOut, b))
        };
        assert_eq!(between(Some(true), Some(true)), Some(true));
        assert_eq!(between(Some(false), Some(false)), Some(false));
        assert_eq!(between(Some(true), Some(false)), None);
    }

    #[test]
    fn of_two_sides_in_one_line_the_one_beside_the_point_counts() {
        for (first, second) in [(true, false), (false, true), (true, true), (false, false)] {
            let first_side = Sides::of(Some(first));
            let told = |joint| first_side.with(joint, Some(second)).told_with(first_side);
            assert_eq!(told(Joint::BesideFirst), Some(first));
            assert_eq!(told(Joint::BesideSecond), Some(second));
        }
    }
}
