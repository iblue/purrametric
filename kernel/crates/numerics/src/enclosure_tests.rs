//! The arithmetic of ranges and of the jets over ranges against an exact reference: for numbers drawn from a fixed
//! seed, every operation of [`Range`] holds the exact result of the operation on its ranges and is at most one step of
//! the numbers wider than needed at either end (two units in the last place together), and every operation of the jets
//! over ranges holds the exact jet of every choice of points of its input ranges. The exact results are expansions,
//! sums of numbers that do not overlap, as the exact predicates of the plane compute them; a quotient or a square root,
//! which no expansion holds, is compared by its defining product.
//!
//! The inputs of a test come in batches, each drawn from a generator of its own, and the batches are checked side by
//! side on the threads of the pool.

use std::cell::RefCell;
use std::cmp::Ordering;

use crate::bernstein::binomial;
use crate::hasher::{SplitMix64, StableHasher};
use crate::jet::Jet;
use crate::predicates::Large;
use crate::range::Range;

/// The inputs per operation: a million, so that the rare roundings (a sum exact by cancellation, a product at a
/// power of two, a quotient by a negative range) all occur.
const INPUTS: usize = 1_000_000;

/// The batches the inputs of a test are split into: many more than the threads of a machine, so that the threads
/// finish within about one batch of each other, and few enough that seeding a generator per batch costs nothing.
const BATCHES: u64 = 100;

/// The seed of the inputs.
const SEED: u64 = 0x005e_ed0f_4a11_0e17;

/// The binary exponents of the inputs lie within ± this: far from overflow and from the subnormal numbers, where the
/// exact products of the reference would lose their bits, and wide enough to mix magnitudes in every sum.
const EXPONENT_SPREAD: i32 = 40;

/// The bias of the exponent field of an `f64`. Follows from the format.
const EXPONENT_BIAS: i32 = f64::MAX_EXP - 1;

/// The bits of the fraction of an `f64`. Follows from the format.
const FRACTION_BITS: u32 = f64::MANTISSA_DIGITS - 1;

/// The places of the jets: the value and three derivatives, the order the surfaces use.
const PLACES: usize = 4;

/// Runs `check` once per input, [`INPUTS`] times in all: in [`BATCHES`] batches, each drawing from a generator
/// seeded by the hash of `seed` and the number of the batch, the batches side by side on the threads of the pool. An
/// assertion of `check` reaches the caller, of several the one of the first batch.
fn for_every_input(seed: u64, check: impl Fn(&mut Numbers) + Sync) {
    const {
        assert!(
            INPUTS.is_multiple_of(BATCHES as usize),
            "the batches share the inputs evenly"
        )
    };
    let batches: Vec<u64> = (0..BATCHES).collect();
    let per_batch = INPUTS / BATCHES as usize;
    pm_trace::map_parallel(&batches, pm_trace::threads(), |_, &batch| {
        let mut n = Numbers(SplitMix64::new(StableHasher::hash_one(&(seed, batch))));
        for _ in 0..per_batch {
            check(&mut n);
        }
    });
}

/// The generator of the inputs.
struct Numbers(SplitMix64);

impl Numbers {
    /// The next 64 random bits.
    fn bits(&mut self) -> u64 {
        self.0.next_u64()
    }

    /// A number below `n`.
    fn below(&mut self, n: u64) -> u64 {
        self.bits() % n
    }

    /// A number: mostly of a random significand and exponent, sometimes one an exact operation meets (0, ±1, a power
    /// of two, a small integer).
    fn number(&mut self) -> f64 {
        let sign = if self.bits() & 1 == 0 { 1.0 } else { -1.0 };
        match self.below(16) {
            0 => 0.0,
            1 => sign,
            2 => sign * f64::from(1_u32 << self.below(8)) / 16.0,
            3 => sign * self.below(100) as f64,
            _ => {
                let significand = 1.0 + (self.bits() >> 12) as f64 / (1_u64 << 52) as f64;
                let exponent = self.below(2 * EXPONENT_SPREAD as u64 + 1) as i32 - EXPONENT_SPREAD;
                sign * significand * f64::from_bits(((exponent + EXPONENT_BIAS) as u64) << FRACTION_BITS)
            }
        }
    }

    /// A range: a point, two numbers in order, or a number and one a few steps above it.
    fn range(&mut self) -> Range {
        let a = self.number();
        match self.below(4) {
            0 => Range::point(a),
            // A few steps above a number that is not 0: the steps above 0 are subnormal, where the exact products of
            // the reference lose their bits.
            1 if a != 0.0 => {
                let steps = self.below(4) + 1;
                Range::new(a, (0..steps).fold(a, |x, _| x.next_up()))
            }
            1 => Range::point(a),
            _ => Range::spanning(a, self.number()),
        }
    }

    /// A range of positive numbers.
    fn positive(&mut self) -> Range {
        loop {
            let r = self.range();
            if r.lo() > 0.0 {
                return r;
            }
            if r.hi() < 0.0 {
                return Range::new(-r.hi(), -r.lo());
            }
        }
    }

    /// A range that does not hold 0, on either side.
    fn divisor(&mut self) -> Range {
        let r = self.positive();
        if self.bits() & 1 == 0 {
            r
        } else {
            Range::new(-r.hi(), -r.lo())
        }
    }
}

/// An exact real number: an expansion of numbers that do not overlap, smallest first.
///
/// # Cost
/// An operation allocates its result only: it computes in the buffers of its thread ([`Scratch`]).
#[derive(Clone, Debug)]
struct Exact(Vec<f64>);

/// A buffer of an expansion that grows to the largest operation asked of it.
///
/// Invariant: `capacity` is the capacity of `expansion`.
struct Buffer {
    capacity: usize,
    expansion: Large,
}

impl Buffer {
    fn new() -> Buffer {
        Buffer {
            capacity: 0,
            expansion: Large::with_capacity(0),
        }
    }

    /// The expansion, with room for at least `parts` components: a new one of the next power of two where it has
    /// less.
    fn with_room(&mut self, parts: usize) -> &mut Large {
        if self.capacity < parts {
            self.capacity = parts.next_power_of_two();
            self.expansion = Large::with_capacity(self.capacity);
        }
        &mut self.expansion
    }
}

/// The buffers of the exact operations of one thread: the partial sums of a product and their spare, a scaled factor,
/// and the negated subtrahend of a difference.
struct Scratch {
    sum: Buffer,
    spare: Buffer,
    scaled: Buffer,
    negated: Vec<f64>,
}

thread_local! {
    /// The buffers of the exact operations of this thread, kept from one operation to the next.
    static SCRATCH: RefCell<Scratch> = RefCell::new(Scratch {
        sum: Buffer::new(),
        spare: Buffer::new(),
        scaled: Buffer::new(),
        negated: Vec::new(),
    });
}

impl Exact {
    fn of(x: f64) -> Exact {
        Exact(if x == 0.0 { Vec::new() } else { vec![x] })
    }

    fn plus(&self, other: &Exact) -> Exact {
        SCRATCH.with_borrow_mut(|s| {
            let sum = s.sum.with_room(self.0.len() + other.0.len());
            sum.set_sum(&self.0, &other.0);
            Exact(sum.parts().to_vec())
        })
    }

    fn negated(&self) -> Exact {
        Exact(self.0.iter().map(|x| -x).collect())
    }

    fn minus(&self, other: &Exact) -> Exact {
        SCRATCH.with_borrow_mut(|s| Exact(s.difference(&self.0, &other.0).parts().to_vec()))
    }

    fn scaled(&self, b: f64) -> Exact {
        SCRATCH.with_borrow_mut(|s| {
            let scaled = s.scaled.with_room(2 * self.0.len());
            scaled.set_scaled(&self.0, b);
            Exact(scaled.parts().to_vec())
        })
    }

    /// The product: `self` scaled by each component of `other`, summed.
    fn times(&self, other: &Exact) -> Exact {
        SCRATCH.with_borrow_mut(|s| {
            let capacity = 2 * self.0.len() * other.0.len();
            let (mut sum, mut spare) = (s.sum.with_room(capacity), s.spare.with_room(capacity));
            let scaled = s.scaled.with_room(2 * self.0.len());
            sum.set_sum(&[], &[]);
            for &b in &other.0 {
                scaled.set_scaled(&self.0, b);
                spare.set_sum(sum.parts(), scaled.parts());
                std::mem::swap(&mut sum, &mut spare);
            }
            Exact(sum.parts().to_vec())
        })
    }

    fn sign(&self) -> Ordering {
        self.0.last().map_or(Ordering::Equal, |x| x.total_cmp(&0.0))
    }

    /// The order of the exact number against the number `x`.
    fn against(&self, x: f64) -> Ordering {
        // An expansion holds no zero component.
        let parts = [x];
        self.compare(if x == 0.0 { &[] } else { &parts })
    }

    /// The order of the exact number against the expansion `other`: the sign of their difference.
    fn compare(&self, other: &[f64]) -> Ordering {
        SCRATCH.with_borrow_mut(|s| s.difference(&self.0, other).sign())
    }
}

impl Scratch {
    /// The exact difference of the expansions `e` and `f`, in the buffer of the sums.
    fn difference(&mut self, e: &[f64], f: &[f64]) -> &Large {
        self.negated.clear();
        self.negated.extend(f.iter().map(|x| -x));
        let sum = self.sum.with_room(e.len() + f.len());
        sum.set_sum(e, &self.negated);
        sum
    }
}

/// Checks that `lo` lies at or below every candidate (it holds the least of them) and that it lies less than two steps
/// below the least: at most one step beyond the lower end rounded down.
fn check_lower(lo: f64, candidates: &[Exact], what: &str) {
    for c in candidates {
        assert!(
            c.against(lo) != Ordering::Less,
            "{what}: {lo} above the exact {:?}",
            c.0
        );
    }
    let above = lo.next_up().next_up();
    assert!(
        candidates.iter().any(|c| c.against(above) == Ordering::Less),
        "{what}: {lo} more than a step below the least of {candidates:?}"
    );
}

/// Checks that `hi` lies at or above every candidate and less than two steps above the largest.
fn check_upper(hi: f64, candidates: &[Exact], what: &str) {
    for c in candidates {
        assert!(
            c.against(hi) != Ordering::Greater,
            "{what}: {hi} below the exact {:?}",
            c.0
        );
    }
    let below = hi.next_down().next_down();
    assert!(
        candidates.iter().any(|c| c.against(below) == Ordering::Greater),
        "{what}: {hi} more than a step above the largest of {candidates:?}"
    );
}

/// Checks both ends of `r` against the exact candidates of its ends.
fn check_range(r: Range, candidates: &[Exact], what: &str) {
    check_lower(r.lo(), candidates, what);
    check_upper(r.hi(), candidates, what);
}

/// The products of the ends of two ranges, exactly.
fn corners(a: Range, b: Range) -> [Exact; 4] {
    let (x, y) = ([a.lo(), a.hi()], [b.lo(), b.hi()]);
    [(0, 0), (0, 1), (1, 0), (1, 1)].map(|(i, j)| Exact::of(x[i]).times(&Exact::of(y[j])))
}

#[test]
fn range_arithmetic_encloses_the_exact_result() {
    for_every_input(SEED, |n| {
        let (a, b) = (n.range(), n.range());
        let ends = |r: Range| [Exact::of(r.lo()), Exact::of(r.hi())];
        let ([alo, ahi], [blo, bhi]) = (ends(a), ends(b));
        check_lower(a.plus(b).lo(), &[alo.plus(&blo)], "the sum");
        check_upper(a.plus(b).hi(), &[ahi.plus(&bhi)], "the sum");
        check_lower(a.minus(b).lo(), &[alo.minus(&bhi)], "the difference");
        check_upper(a.minus(b).hi(), &[ahi.minus(&blo)], "the difference");
        check_range(a.times(b), &corners(a, b), "the product");
        let factor = n.number();
        check_range(
            a.scaled(factor),
            &corners(a, Range::point(factor))[..3],
            "the scaled range",
        );
    });
}

#[test]
fn a_quotient_of_ranges_encloses_the_exact_quotients() {
    for_every_input(SEED ^ 1, |n| {
        let (a, d) = (n.range(), n.divisor());
        let q = a.over(d);
        // lo ≤ x / y for every pair of ends, as lo · y against x by the sign of y; and some x / y below lo + 2 steps.
        let pairs = [(a.lo(), d.lo()), (a.lo(), d.hi()), (a.hi(), d.lo()), (a.hi(), d.hi())];
        let order = |bound: f64, x: f64, y: f64| {
            // The order of x / y against `bound`.
            let o = Exact::of(x).compare(&Exact::of(bound).times(&Exact::of(y)).0);
            if y > 0.0 { o } else { o.reverse() }
        };
        let (lo2, hi2) = (q.lo().next_up().next_up(), q.hi().next_down().next_down());
        for &(x, y) in &pairs {
            assert!(order(q.lo(), x, y) != Ordering::Less, "{a:?} / {d:?}: {q:?}");
            assert!(order(q.hi(), x, y) != Ordering::Greater, "{a:?} / {d:?}: {q:?}");
        }
        // An end at 0 is exact where a quotient is 0; two steps from it are subnormal, beyond the reference.
        let zero = pairs.iter().any(|&(x, _)| x == 0.0);
        assert!(
            (q.lo() == 0.0 && zero) || pairs.iter().any(|&(x, y)| order(lo2, x, y) == Ordering::Less),
            "{a:?} / {d:?}: {q:?}"
        );
        assert!(
            (q.hi() == 0.0 && zero) || pairs.iter().any(|&(x, y)| order(hi2, x, y) == Ordering::Greater),
            "{a:?} / {d:?}: {q:?}"
        );
    });
    assert_eq!(Range::point(1.0).over(Range::new(-1.0, 1.0)), Range::ALL, "a pole");
}

#[test]
fn a_root_of_a_range_encloses_the_exact_roots() {
    for_every_input(SEED ^ 2, |n| {
        let a = if n.bits().is_multiple_of(8) {
            n.range()
        } else {
            n.positive()
        };
        let r = a.root();
        let square = |x: f64| Exact::of(x).times(&Exact::of(x));
        // The lower end: 0 where the range reaches below 0; else lo² ≤ a.lo < (lo + 2 steps)².
        if a.lo() <= 0.0 {
            assert_eq!(r.lo(), 0.0, "√{a:?}");
        } else {
            assert!(
                r.lo() <= 0.0 || square(r.lo()).against(a.lo()) != Ordering::Greater,
                "√{a:?}: {r:?}"
            );
            assert!(
                square(r.lo().next_up().next_up()).against(a.lo()) == Ordering::Greater,
                "√{a:?}: {r:?}"
            );
        }
        let hi = a.hi().max(0.0);
        assert!(square(r.hi()).against(hi) != Ordering::Less, "√{a:?}: {r:?}");
        let below = r.hi().next_down().next_down();
        assert!(
            below < 0.0 || square(below).against(hi) == Ordering::Less,
            "√{a:?}: {r:?}"
        );
    });
}

/// A jet of ranges and a jet of points in them, one end of each range taken at random.
fn jets(n: &mut Numbers, first: impl Fn(&mut Numbers) -> Range) -> (Jet<Range, PLACES>, [f64; PLACES]) {
    let ranges: [Range; PLACES] = std::array::from_fn(|k| if k == 0 { first(n) } else { n.range() });
    let points = ranges.map(|r| if n.bits() & 1 == 0 { r.lo() } else { r.hi() });
    (Jet::new(ranges), points)
}

/// Checks that each range of `jet` holds the exact number its place stands for: the order of the bound against it
/// given by `order(k, bound)`.
fn check_jet(jet: Jet<Range, PLACES>, order: impl Fn(usize, f64) -> Ordering, what: &str) {
    for k in 0..PLACES {
        let r = jet.derivative(k);
        assert!(order(k, r.lo()) != Ordering::Greater, "{what}, derivative {k}: {r:?}");
        assert!(order(k, r.hi()) != Ordering::Less, "{what}, derivative {k}: {r:?}");
    }
}

/// The order of the exact `numerator` / `denominator` against `bound`: the sign of bound · denominator − numerator,
/// turned by the sign of the denominator.
fn quotient_order(bound: f64, numerator: &Exact, denominator: &Exact) -> Ordering {
    let o = Exact::of(bound).times(denominator).compare(&numerator.0);
    if denominator.sign() == Ordering::Less {
        o.reverse()
    } else {
        o
    }
}

/// The exact powers g⁰ … g^PLACES.
fn powers(g: &Exact) -> Vec<Exact> {
    (0..=PLACES)
        .scan(Exact::of(1.0), |p, _| {
            let now = p.clone();
            *p = p.times(g);
            Some(now)
        })
        .collect()
}

#[test]
fn jets_of_ranges_enclose_the_exact_jets_of_their_points() {
    for_every_input(SEED ^ 3, |n| {
        let (f, x) = jets(n, Numbers::range);
        let (g, y) = jets(n, Numbers::range);
        let (x, y) = (x.map(Exact::of), y.map(Exact::of));
        let exact = |values: &[Exact]| {
            let values = values.to_vec();
            move |k: usize, bound: f64| values[k].against(bound).reverse()
        };
        let sum: Vec<Exact> = (0..PLACES).map(|k| x[k].plus(&y[k])).collect();
        check_jet(f.plus(g), exact(&sum), "the sum");
        let difference: Vec<Exact> = (0..PLACES).map(|k| x[k].minus(&y[k])).collect();
        check_jet(f.minus(g), exact(&difference), "the difference");
        let factor = n.number();
        let scaled: Vec<Exact> = x.iter().map(|e| e.scaled(factor)).collect();
        check_jet(f.scaled(factor), exact(&scaled), "the scaled jet");
        // The rule of Leibniz, exactly.
        let product: Vec<Exact> = (0..PLACES)
            .map(|m| {
                (0..=m).fold(Exact(Vec::new()), |s, k| {
                    s.plus(&x[k].times(&y[m - k]).scaled(binomial(m, k)))
                })
            })
            .collect();
        check_jet(f.times(g), exact(&product), "the product");
    });
}

#[test]
fn reciprocals_quotients_and_roots_of_jets_of_ranges_enclose_the_exact_ones() {
    for_every_input(SEED ^ 4, |n| {
        let (g, y) = jets(n, Numbers::divisor);
        let (f, x) = jets(n, Numbers::range);
        let (x, y) = (x.map(Exact::of), y.map(Exact::of));
        // 1 / g: rₘ = qₘ / g₀^(m+1) with q₀ = 1 and qₘ = −Σₖ₍ₖ<ₘ₎ C(m, k) qₖ gₘ₋ₖ g₀^(m−k−1), from r g = 1.
        let g0 = powers(&y[0]);
        let mut q: Vec<Exact> = vec![Exact::of(1.0)];
        for m in 1..PLACES {
            let s = (0..m).fold(Exact(Vec::new()), |s, k| {
                s.plus(&q[k].times(&y[m - k]).times(&g0[m - k - 1]).scaled(binomial(m, k)))
            });
            q.push(s.negated());
        }
        check_jet(
            g.reciprocal(),
            |k, bound| quotient_order(bound, &q[k], &g0[k + 1]),
            "the reciprocal",
        );
        // f / g: (f / g)ₘ g₀^(m+1) = Σₖ C(m, k) fₖ qₘ₋ₖ g₀ᵏ.
        let over: Vec<Exact> = (0..PLACES)
            .map(|m| {
                (0..=m).fold(Exact(Vec::new()), |s, k| {
                    s.plus(&x[k].times(&q[m - k]).times(&g0[k]).scaled(binomial(m, k)))
                })
            })
            .collect();
        check_jet(
            f.over(g),
            |k, bound| quotient_order(bound, &over[k], &g0[k + 1]),
            "the quotient",
        );
        // √h for h > 0: sₘ = √h₀ · pₘ / (2h₀)ᵐ with p₀ = 1 and pₘ = (2h₀)^(m−1) hₘ − ½ Σ₀<ₖ<ₘ C(m, k) pₖ pₘ₋ₖ.
        let (h, z) = jets(n, Numbers::positive);
        let z = z.map(Exact::of);
        let twice = powers(&z[0].scaled(2.0));
        let mut p: Vec<Exact> = vec![Exact::of(1.0)];
        for m in 1..PLACES {
            let s = (1..m).fold(Exact(Vec::new()), |s, k| {
                s.plus(&p[k].times(&p[m - k]).scaled(binomial(m, k)))
            });
            p.push(twice[m - 1].times(&z[m]).minus(&s.scaled(0.5)));
        }
        // h₀ · pₖ², the square of √h₀ · pₖ, for both ends of each place.
        let squared: Vec<Exact> = p.iter().map(|pk| z[0].times(pk).times(pk)).collect();
        check_jet(
            h.root(),
            |k, bound| {
                // The order of bound · (2h₀)ᵏ = L against √h₀ · pₖ, by the signs and the squares.
                let l = Exact::of(bound).times(&twice[k]);
                let squares = l.times(&l).compare(&squared[k].0);
                match (l.sign(), p[k].sign()) {
                    (Ordering::Less | Ordering::Equal, Ordering::Greater) => Ordering::Less,
                    (Ordering::Greater, Ordering::Less | Ordering::Equal) | (Ordering::Equal, Ordering::Less) => {
                        Ordering::Greater
                    }
                    (Ordering::Equal, Ordering::Equal) => Ordering::Equal,
                    (Ordering::Less, Ordering::Less | Ordering::Equal) => squares.reverse(),
                    (Ordering::Greater, Ordering::Greater) => squares,
                }
            },
            "the root",
        );
    });
}
