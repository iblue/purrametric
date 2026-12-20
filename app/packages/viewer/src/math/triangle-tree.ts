// The triangles of a mesh in a tree of boxes, so that a ray tests only those near it: picking asks at every move of the
// pointer, and drawing over the model for every point the model may hide. Finds the triangle of a mesh a ray hits
// first, with the tree or without one.
import { element, ViewerBug } from '../bug';
import { sameValue } from '../same';
import type { Ray } from './ray';
import { BOX_MARGIN, hitSlack, rayEntersBox, rayTriangle } from './ray';

/** The coordinates of a point and the corners of a triangle. */
const AXES = 3;
const TRIANGLE_CORNERS = 3;

/** The numbers of a box: its lower corner, then its upper one. */
const BOX_NUMBERS = 2 * AXES;

/**
 * The most triangles of a leaf of the tree. A box costs about as much to test as a triangle, so smaller leaves save no
 * time, and each halving doubles the boxes.
 */
const LEAF_TRIANGLES = 4;

/** Where a ray hits a mesh first: the parameter along the ray and the place of the triangle among the mesh's. */
export interface TriangleHit {
  readonly t: number;
  readonly triangle: number;
}

/** The best hit so far, replaced by every better one; `triangle` is −1 while there is none. */
interface Best {
  t: number;
  triangle: number;
}

/**
 * Tests a triangle against the ray and keeps it in `best` if it is hit nearer, or as near with a lower place in the
 * mesh (so that the order of the tests does not matter), at a parameter `accept` takes.
 */
function testTriangle(
  ray: Ray,
  positions: ArrayLike<number>,
  triangles: ArrayLike<number>,
  triangle: number,
  accept: (t: number) => boolean,
  best: Best,
): void {
  const first = triangle * TRIANGLE_CORNERS;
  const t = rayTriangle(
    ray,
    positions,
    element(triangles, first),
    element(triangles, first + 1),
    element(triangles, first + 2),
  );
  if (t !== null && (t < best.t || (t === best.t && triangle < best.triangle)) && accept(t)) {
    best.t = t;
    best.triangle = triangle;
  }
}

/** The hit of a search, or none if it found no triangle. */
function found(best: Best): TriangleHit | null {
  return best.triangle < 0 ? null : best;
}

/**
 * The triangle of a mesh the ray hits first, nearer than `limit` and at a parameter `accept` takes, by testing every
 * triangle; of triangles hit at one parameter the first of the mesh.
 *
 * # Preconditions
 * The indices of `triangles` lie within `positions`.
 *
 * # Cost
 * O(t) for t triangles; one allocation.
 */
export function nearestOfAll(
  ray: Ray,
  positions: ArrayLike<number>,
  triangles: ArrayLike<number>,
  limit: number,
  accept: (t: number) => boolean,
): TriangleHit | null {
  const best: Best = { t: limit, triangle: -1 };
  for (let triangle = 0; (triangle + 1) * TRIANGLE_CORNERS <= triangles.length; triangle++) {
    testTriangle(ray, positions, triangles, triangle, accept, best);
  }
  return found(best);
}

/** The boxes of a tree and the order of its triangles; see [`TriangleTree`]. */
interface Nodes {
  readonly order: Uint32Array;
  readonly boxes: Float32Array;
  /** The first leaf: the nodes before it have two children, those from it on none. */
  readonly firstLeaf: number;
  /** How far beyond its box a triangle may be hit. */
  readonly margin: number;
}

/**
 * The triangles of a mesh in a tree of boxes. It is built when the first ray asks, so that a mesh no ray comes near
 * costs nothing.
 *
 * Invariant: the mesh does not change. Once built, the tree is complete: node `i` has the children `2i + 1` and
 * `2i + 2`, every leaf lies at the same depth, and a node holds a run of `order`, its children the two halves of that
 * run (the root all of it); the box of a node holds every corner of its triangles, exactly, as both are single
 * precision. Established by `build`.
 */
export class TriangleTree {
  readonly #positions: Float32Array;
  readonly #triangles: Uint32Array;
  #nodes: Nodes | null = null;

  /**
   * The tree of the mesh with the points `positions` (`x, y, z` each) and the triangles `triangles` (three indices of
   * points each).
   *
   * # Preconditions
   * The indices lie within `positions`, and neither array changes from now on.
   *
   * # Cost
   * O(1): the first call of [`TriangleTree.nearest`] builds the tree, in O(t log t) for t triangles, about 0.5 µs per
   * triangle on a desktop machine (30 ms for 64,000 triangles, 0.55 to 0.75 s for a million), and keeps at most 28
   * bytes per triangle (4 for the order, at most one node of 24 bytes).
   */
  constructor(positions: Float32Array, triangles: Uint32Array) {
    this.#positions = positions;
    this.#triangles = triangles;
  }

  /**
   * The tree of a mesh that follows the one of `before` in a view: where both hold the same numbers, it takes over the
   * boxes of `before` instead of finding them again, but not its arrays, which may lie in a buffer that is to be freed.
   *
   * # Preconditions
   * As for a new tree.
   *
   * # Cost
   * O(p + t) to compare p points and t triangles if a ray has built `before`, else O(1).
   */
  static following(before: TriangleTree | undefined, positions: Float32Array, triangles: Uint32Array): TriangleTree {
    const tree = new TriangleTree(positions, triangles);
    if (before?.built === true && sameValue(before.#positions, positions) && sameValue(before.#triangles, triangles)) {
      tree.#nodes = before.#nodes;
    }
    return tree;
  }

  /** Whether the boxes are there: a ray has asked, or they were taken over (see [`TriangleTree.following`]). */
  get built(): boolean {
    return this.#nodes !== null;
  }

  /**
   * The triangle the ray hits first, nearer than `limit` and at a parameter `accept` takes: the one [`nearestOfAll`]
   * finds, but for triangles the ray sees almost edge on. The parameter [`rayTriangle`] finds for such a triangle is
   * the rounding of the ray's distance to it divided by the sine of their angle: from 10 m away and within about
   * 1e-11 rad of edge on it is noise, by which the triangle may count as hit outside its box. This search does not test
   * it where the ray misses the box, [`nearestOfAll`] does.
   *
   * # Errors
   * Throws `ViewerBug` at the first call when a corner of a triangle lies beyond the points of the mesh.
   *
   * # Cost
   * O(log t) for t triangles where few of them lie one behind the other along the ray; O(t) at worst. One allocation.
   */
  nearest(ray: Ray, limit: number, accept: (t: number) => boolean): TriangleHit | null {
    const count = Math.floor(this.#triangles.length / TRIANGLE_CORNERS);
    if (count === 0) {
      return null;
    }
    this.#nodes ??= build(this.#positions, this.#triangles, count);
    const best: Best = { t: limit, triangle: -1 };
    if (this.#entry(this.#nodes, ray, 0) < best.t) {
      this.#visit(this.#nodes, ray, 0, 0, count, accept, best);
    }
    return found(best);
  }

  /** Where the ray enters the box of a node; infinity if it misses it. */
  #entry({ boxes, margin }: Nodes, ray: Ray, node: number): number {
    const first = node * BOX_NUMBERS;
    return rayEntersBox(ray, boxes, first, boxes, first + AXES, margin);
  }

  /** Searches the node `node`, which holds the run `from` … `to − 1` of the order: the child the ray enters first. */
  #visit(
    nodes: Nodes,
    ray: Ray,
    node: number,
    from: number,
    to: number,
    accept: (t: number) => boolean,
    best: Best,
  ): void {
    if (node >= nodes.firstLeaf) {
      for (let i = from; i < to; i++) {
        testTriangle(ray, this.#positions, this.#triangles, element(nodes.order, i), accept, best);
      }
      return;
    }
    const middle = middleOf(from, to);
    const left = 2 * node + 1;
    const right = left + 1;
    const enterLeft = this.#entry(nodes, ray, left);
    const enterRight = this.#entry(nodes, ray, right);
    // A box entered behind the best hit holds no nearer one. The margin puts the entry before every hit in the box, so
    // a triangle hit at the same parameter as the best is still found.
    if (enterLeft <= enterRight) {
      if (enterLeft < best.t) this.#visit(nodes, ray, left, from, middle, accept, best);
      if (enterRight < best.t) this.#visit(nodes, ray, right, middle, to, accept, best);
    } else {
      if (enterRight < best.t) this.#visit(nodes, ray, right, middle, to, accept, best);
      if (enterLeft < best.t) this.#visit(nodes, ray, left, from, middle, accept, best);
    }
  }
}

/** Where a run of the order is halved. */
function middleOf(from: number, to: number): number {
  return Math.floor((from + to) / 2);
}

/**
 * Builds the tree of `count` triangles: every run is halved at the median of its triangles' middles along the axis on
 * which those spread the most.
 *
 * # Preconditions
 * `count` ≥ 1.
 *
 * # Errors
 * Throws `ViewerBug` when a corner of a triangle lies beyond the points.
 */
function build(positions: Float32Array, triangles: Uint32Array, count: number): Nodes {
  // The indices checked once, so that the passes below read the arrays directly: every index they compute is in range.
  const points = Math.floor(positions.length / AXES);
  for (const point of triangles) {
    if (point >= points) {
      throw new ViewerBug(`corner ${point} of a triangle outside the ${points} points of its mesh`);
    }
  }
  let leaves = 1;
  while (leaves * LEAF_TRIANGLES < count) {
    leaves *= 2;
  }
  const firstLeaf = leaves - 1;
  const order = Uint32Array.from({ length: count }, (_, triangle) => triangle);
  const boxes = new Float32Array((firstLeaf + leaves) * BOX_NUMBERS);
  // Three times the middle of each triangle: the sum of its corners, which orders them as their middles do.
  const middles = new Float32Array(count * AXES);
  for (let i = 0; i < count * TRIANGLE_CORNERS; i++) {
    const triangle = Math.floor(i / TRIANGLE_CORNERS);
    const point = triangles[i] ?? 0;
    for (let axis = 0; axis < AXES; axis++) {
      const at = triangle * AXES + axis;
      middles[at] = (middles[at] ?? 0) + (positions[point * AXES + axis] ?? 0);
    }
  }
  const low = [0, 0, 0];
  const high = [0, 0, 0];
  const split = (node: number, from: number, to: number): void => {
    const box = node * BOX_NUMBERS;
    if (node >= firstLeaf) {
      boxes.fill(Infinity, box, box + AXES);
      boxes.fill(-Infinity, box + AXES, box + BOX_NUMBERS);
      for (let i = from; i < to; i++) {
        const first = (order[i] ?? 0) * TRIANGLE_CORNERS;
        for (let corner = first; corner < first + TRIANGLE_CORNERS; corner++) {
          const point = (triangles[corner] ?? 0) * AXES;
          for (let axis = 0; axis < AXES; axis++) {
            const value = positions[point + axis] ?? 0;
            boxes[box + axis] = Math.min(boxes[box + axis] ?? 0, value);
            boxes[box + AXES + axis] = Math.max(boxes[box + AXES + axis] ?? 0, value);
          }
        }
      }
      return;
    }
    low.fill(Infinity);
    high.fill(-Infinity);
    for (let i = from; i < to; i++) {
      const at = (order[i] ?? 0) * AXES;
      for (let axis = 0; axis < AXES; axis++) {
        const value = middles[at + axis] ?? 0;
        low[axis] = Math.min(low[axis] ?? 0, value);
        high[axis] = Math.max(high[axis] ?? 0, value);
      }
    }
    let widest = 0;
    for (let axis = 1; axis < AXES; axis++) {
      if ((high[axis] ?? 0) - (low[axis] ?? 0) > (high[widest] ?? 0) - (low[widest] ?? 0)) {
        widest = axis;
      }
    }
    const middle = middleOf(from, to);
    partition(order, middles, widest, from, to, middle);
    const left = 2 * node + 1;
    split(left, from, middle);
    split(left + 1, middle, to);
    const [a, b] = [left * BOX_NUMBERS, (left + 1) * BOX_NUMBERS];
    for (let axis = 0; axis < AXES; axis++) {
      boxes[box + axis] = Math.min(boxes[a + axis] ?? 0, boxes[b + axis] ?? 0);
      boxes[box + AXES + axis] = Math.max(boxes[a + AXES + axis] ?? 0, boxes[b + AXES + axis] ?? 0);
    }
  };
  split(0, 0, count);
  // A triangle is hit at most by its size beyond its sides, and none is larger than the mesh.
  const size = Math.hypot(
    (boxes[AXES] ?? 0) - (boxes[0] ?? 0),
    (boxes[AXES + 1] ?? 0) - (boxes[1] ?? 0),
    (boxes[AXES + 2] ?? 0) - (boxes[2] ?? 0),
  );
  return { order, boxes, firstLeaf, margin: BOX_MARGIN + hitSlack(size) };
}

/**
 * Reorders the run `from` … `to − 1` of `order` so that the triangles before `middle` have no larger middle along
 * `axis` than those from it on (Hoare's selection).
 *
 * # Preconditions
 * `from` ≤ `middle` < `to`; the middles are finite.
 *
 * # Cost
 * O(n) for a run of n triangles on average.
 */
function partition(
  order: Uint32Array,
  middles: Float32Array,
  axis: number,
  from: number,
  to: number,
  middle: number,
): void {
  const key = (i: number): number => middles[(order[i] ?? 0) * AXES + axis] ?? 0;
  let first = from;
  let last = to - 1;
  while (first < last) {
    const pivot = key(middleOf(first, last));
    let i = first;
    let j = last;
    while (i <= j) {
      while (key(i) < pivot) i++;
      while (key(j) > pivot) j--;
      if (i <= j) {
        const swapped = order[i] ?? 0;
        order[i] = order[j] ?? 0;
        order[j] = swapped;
        i++;
        j--;
      }
    }
    // Everything up to j is no larger than the pivot, everything from i on no smaller, and what lies between equals it.
    if (middle <= j) {
      last = j;
    } else if (middle >= i) {
      first = i;
    } else {
      return;
    }
  }
}
