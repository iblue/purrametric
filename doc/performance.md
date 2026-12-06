# Speed of opening a part

## Goal

Opening the 741 part tests of commit `9b7a606ac` takes 1160 ms on the development machine (native release build, 16 threads), or 100 times fewer instructions than the first measurement: 11.3 G instead of 1132.7 G. The parts are not changed.

## Principle

Do less work for the same result. A change that only makes the kernel faster leaves every reply of `pm-testing open` identical, byte for byte. A change that gives other results, a new rule or a cache that lives longer than one operation is a design decision: it is written down and signed off before it is built. No tolerance is loosened and no check is removed to gain speed. Progress is measured in instructions (`perf stat`), which do not depend on the load of the machine.

## Where it stands

The goal is not met and cannot be met by this principle.

- Meshing the result for display is about a quarter of all instructions, about 180 G. That alone is 16 times the whole budget.
- The times of the requests sum to about 50 s. Spread perfectly over 16 threads they would still be 3 s, and the machine has 8 cores.
- The profile is flat: no single function is more than a small share, so there is no one thing whose removal changes the order of magnitude.

All decisions below together are estimated to give a factor of two to three, far from 100.

## Open points

### Work counters to approve

The branch `perf/kernel-speed-counters` holds further changes with identical replies. 530 part tests fail on it, each only because a work counter fell more than 60 % below its snapshot: the work the changes save. Merging it needs the approval of these snapshots. It branches off before the second round (below) and has to be rebased; conflicts are expected in `classify.rs`, `surface_distance.rs` and `blend_build/system.rs`.

| Change | Counters that fall |
|---|---|
| Face coincidence classifies a sample only where it can change the answer | Classifications, Projections |
| Each face is laid out once for the search region and the extent; shared surfaces compare definitions first | QuadratureIntervals |
| Point in face computes no box twice | QuadratureIntervals |
| The sign of a loop area is integrated exactly for polynomial curves | QuadratureIntervals |
| The feature check proves most edges long enough by a chord | QuadratureIntervals, SurfaceEvaluations |
| Blend sewing takes each face and edge box once | QuadratureIntervals, RootSteps |
| A blend cross section takes the derivatives of its courses once per solve | CurveEvaluations |

Measured on top of the first round, they save 57 G (801.3 G to 744.0 G).

### Design decisions

The savings are estimates from the profiles, as instructions of the whole run at the time of the estimate. Several overlap.

| Idea | What it changes | Estimated saving |
|---|---|---|
| Decide that two faces that only touch along their ring (a blend against its sphere or torus) do not coincide, before sampling | A new rule for coincidence | up to 65 G |
| Classify points against monotone pieces of the curves, with the general intersection only near tangency | Another algorithm for point in face; degenerate cases are found differently | up to 80 G |
| Keep each face's layout in the parameter plane with the World | Who owns the cache and what invalidates it | 30 to 40 G |
| Show a coarser first mesh and refine on demand | Replies change | about 15 % of the run |
| Give a blend march the Newton budget of an intersection march | One reply changes (`fillet/round-over-a-hole-keeping-its-rim`) | 30 G (measured) |
| Find the end of a blend's cross sections from where the march stopped | Another algorithm; results change in their bits | 20 to 30 G |
| Skip the contact probe where a ray clearly crosses an edge | Results can change at kinks | about 25 G |
| Mixed derivative bounds from one difference table | Rounding changes, so bounds change | 2 to 3 % |
| A persistent thread pool, and parallel phases in the regeneration | Needs `unsafe` or a dependency; saves time, not instructions | the regeneration runs almost on one thread |

### Build settings

Measured before the changes below, with identical replies; both take about 20 minutes to build on a loaded machine, so neither is set.

| Setting | Instructions saved |
|---|---|
| Link-time optimization and one codegen unit | 4 % |
| The same with `-C target-cpu=native`, which binds the binary to this processor | 14 % |

Profile-guided optimization is not measured; it needs the `llvm-tools` component.

### No decision needed

| Work | Estimated saving |
|---|---|
| Reuse the surface projector across calls of `inverse_at` (`create.rs`) | 7 to 9 G |
| `Patch::normal_coefficients` writes into a buffer of the caller instead of returning 26 KB | 4 to 5 G |
| Cut a Bernstein segment in place after its extraction | 3 to 4 G |

### Found on the way

- Tessellating `bugs/apple-under-a-cone-united-with-a-slab-beside-its-axis` at a chord of 0.5 mm raises a bug (`strip_ends` in `pm-analysis`); chords of 0.25 mm and finer work. The UI asks for coarse chords while dragging. Not fixed.
- `OntoSurface` in `surface_distance.rs` projects onto sweep surfaces the general way while `project` uses the special one, against what its doc comment says.

## How to measure

In `kernel/`, with `<names>` the 741 tests (the part tests of commit `9b7a606ac`):

```sh
cargo build --release -p pm-testing
perf stat -e instructions:u -- target/release/pm-testing open --runs 1 <names>
target/release/pm-testing open --runs 1 --json <names> > open.json   # the checksums of the replies, to compare builds
```

## Measurements and history

2026-12-05 and 2026-12-06, Ryzen 7 5800X, WSL2.

| State | Instructions |
|---|---|
| First measurement (`main` at `88188535f`) | 1132.7 G |
| `main` at `055f5bd27` | 1087.5 G |
| First round on it: tessellation, bounds, NURBS evaluation, blend | 801.3 G |
| Second round: curve boxes, copies and allocations, surface bounds | 684.9 G |
| Goal | 11.3 G |

All replies are identical between `055f5bd27` and the second round. The time of the requests, on a loaded machine and so only indicative, went from 68 s to 52 s.
