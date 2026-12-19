import { describe, expect, it } from 'vitest';

import type { Vec3 } from '../api';
import { ViewerBug } from '../bug';
import type { Ray } from './ray';
import { hitSlack } from './ray';
import { nearestOfAll, TriangleTree } from './triangle-tree';
import { normalize, sub } from './vec3';

/** Numbers in [0, 1), the same ones in every run (a linear congruential generator modulo 2³²). */
function sequence(seed: number): () => number {
  let state = seed;
  return () => {
    state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
    return state / 2 ** 32;
  };
}

interface Mesh {
  readonly positions: Float32Array;
  readonly triangles: Uint32Array;
}

/** A closed wavy tube of `around` × `along` quadrilaterals: layers behind each other, shared sides and corners. */
function tube(around: number, along: number): Mesh {
  const positions: number[] = [];
  const triangles: number[] = [];
  for (let j = 0; j <= along; j++) {
    for (let i = 0; i < around; i++) {
      const angle = (2 * Math.PI * i) / around;
      const radius = 10 + 2 * Math.sin(5 * angle) + Math.cos(j / 3);
      positions.push(radius * Math.cos(angle), radius * Math.sin(angle), j);
      if (j < along) {
        const [a, b] = [j * around + i, j * around + ((i + 1) % around)];
        triangles.push(a, b, b + around, a, b + around, a + around);
      }
    }
  }
  return { positions: Float32Array.from(positions), triangles: Uint32Array.from(triangles) };
}

/** Triangles of any size and place, crossing each other. */
function scattered(count: number, size: number): Mesh {
  const next = sequence(7);
  const positions = Float32Array.from({ length: count * 9 }, (_, i) => (i % 9 < 3 ? 0 : size * (next() - 0.5)));
  for (let t = 0; t < count; t++) {
    const at = [0, 1, 2].map(() => 40 * (next() - 0.5));
    for (let k = 0; k < 9; k++) {
      positions[9 * t + k] = (positions[9 * t + k] ?? 0) + (at[k % 3] ?? 0);
    }
  }
  return { positions, triangles: Uint32Array.from({ length: count * 3 }, (_, i) => i) };
}

/** A ray from `from` through `to`. */
function through(from: Vec3, to: Vec3): Ray {
  return { origin: from, direction: normalize(sub(to, from)) };
}

const everyHit = () => true;

/**
 * Throws unless the tree finds what testing every triangle finds, for a ray, a limit and an accepting function; returns
 * that hit.
 */
function sameHit(
  { positions, triangles }: Mesh,
  tree: TriangleTree,
  ray: Ray,
  limit = Infinity,
  accept: (t: number) => boolean = everyHit,
) {
  const plain = nearestOfAll(ray, positions, triangles, limit, accept);
  const hit = tree.nearest(ray, limit, accept);
  // Compared here, not by an assertion per ray: there are thousands of rays, and an assertion costs more than a search.
  if (hit?.t !== plain?.t || hit?.triangle !== plain?.triangle) {
    throw new Error(`the tree finds ${JSON.stringify(hit)}, testing every triangle ${JSON.stringify(plain)}`);
  }
  return plain;
}

describe('TriangleTree', () => {
  const meshes: readonly (readonly [string, Mesh])[] = [
    ['a closed tube', tube(24, 14)],
    ['small scattered triangles', scattered(700, 3)],
    ['large crossing triangles', scattered(300, 60)],
    ['one triangle', scattered(1, 20)],
    ['one more than a leaf holds', scattered(5, 30)],
  ];

  it.each(meshes)('finds what testing every triangle finds, for rays from anywhere: %s', (_, mesh) => {
    const tree = new TriangleTree(mesh.positions, mesh.triangles);
    const next = sequence(1);
    const anywhere = (reach: number): Vec3 => [
      reach * (next() - 0.5),
      reach * (next() - 0.5),
      reach * (next() - 0.5) + 10,
    ];
    let hits = 0;
    let nearer = 0;
    for (let i = 0; i < 600; i++) {
      const ray = through(anywhere(200), anywhere(30));
      const first = sameHit(mesh, tree, ray);
      // Nearer than the hit nothing is found; beyond it, as a section asks, the next layer.
      const t = first?.t ?? 0;
      nearer += sameHit(mesh, tree, ray, t) === null ? 0 : 1;
      sameHit(mesh, tree, ray, Infinity, (other) => other > t + 0.5);
      hits += first === null ? 0 : 1;
    }
    expect(hits).toBeGreaterThan(0);
    expect(nearer).toBe(0);
  });

  it('finds the first of the triangles that share the corner, or the side, a ray goes through', () => {
    const mesh = tube(24, 12);
    const tree = new TriangleTree(mesh.positions, mesh.triangles);
    const corner = (i: number): Vec3 => [
      mesh.positions[3 * i] ?? 0,
      mesh.positions[3 * i + 1] ?? 0,
      mesh.positions[3 * i + 2] ?? 0,
    ];
    let hits = 0;
    const corners = 24 * 10;
    for (let i = 24; i < 24 + corners; i++) {
      const [a, b] = [corner(i), corner(i + 24)];
      for (const to of [a, [a[0], a[1], (a[2] + b[2]) / 2] as const]) {
        // Where the tube only touches the ray, rounding may miss it, with the tree and without alike.
        hits += sameHit(mesh, tree, through([60, 45, 80], to)) === null ? 0 : 1;
        // Along an axis the ray runs in the planes of boxes.
        sameHit(mesh, tree, { origin: [to[0], to[1], 100], direction: [0, 0, -1] });
        sameHit(mesh, tree, { origin: [100, to[1], to[2]], direction: [-1, 0, 0] });
      }
    }
    expect(hits).toBeGreaterThan(corners);
  });

  it('keeps triangles that lie on each other apart by their place in the mesh', () => {
    const { positions } = scattered(1, 20);
    const triangles = Uint32Array.from({ length: 3 * 50 }, (_, i) => i % 3);
    const tree = new TriangleTree(positions, triangles);
    const middle = [0, 1, 2].map(
      (axis) => ((positions[axis] ?? 0) + (positions[3 + axis] ?? 0) + (positions[6 + axis] ?? 0)) / 3,
    );
    const ray = through([90, 70, 80], [middle[0] ?? 0, middle[1] ?? 0, middle[2] ?? 0]);
    expect(sameHit({ positions, triangles }, tree, ray)?.triangle).toBe(0);
  });

  it('takes a hit beyond the side of a large triangle that rounding still counts as inside', () => {
    const size = 1e5;
    // Enough triangles for several leaves: the large one at z = 0, small ones far from the ray.
    const small = scattered(40, 1);
    const positions = Float32Array.from([...small.positions, 0, 0, -500, size, 0, -500, 0, size, -500]);
    const triangles = Uint32Array.from({ length: positions.length / 3 }, (_, i) => i);
    const tree = new TriangleTree(positions, triangles);
    const ray: Ray = { origin: [size / 4, -hitSlack(size) / 4, 100], direction: [0, 0, -1] };
    expect(sameHit({ positions, triangles }, tree, ray)?.triangle).toBe(40);
  });

  it('takes over the boxes of the tree before it for the same numbers, once a ray has built them', () => {
    const mesh = tube(12, 6);
    const again = (): Mesh => ({ positions: mesh.positions.slice(), triangles: mesh.triangles.slice() });
    const before = new TriangleTree(mesh.positions, mesh.triangles);
    const ray = through([60, 45, 3.2], [0, 0, 3]);
    const { positions, triangles } = again();
    expect(TriangleTree.following(before, positions, triangles).built).toBe(false);
    sameHit(mesh, before, ray);
    expect(before.built).toBe(true);
    const same = TriangleTree.following(before, positions, triangles);
    expect(same.built).toBe(true);
    expect(sameHit({ positions, triangles }, same, ray)).not.toBeNull();
    // Another point, or another triangle, makes another mesh.
    const moved = again();
    moved.positions[0] = 50;
    const turned = again();
    turned.triangles.set([1, 0], 0);
    for (const other of [moved, turned]) {
      const tree = TriangleTree.following(before, other.positions, other.triangles);
      expect(tree.built).toBe(false);
      sameHit(other, tree, ray);
    }
    expect(TriangleTree.following(undefined, positions, triangles).built).toBe(false);
  });

  it('throws at the first ray when a corner of a triangle lies beyond the points', () => {
    const { positions } = scattered(2, 5);
    const tree = new TriangleTree(positions, Uint32Array.from([0, 1, 2, 3, 4, 6]));
    expect(() => tree.nearest(through([0, 0, 90], [0, 0, 0]), Infinity, everyHit)).toThrow(ViewerBug);
    expect(tree.built).toBe(false);
  });

  it('finds nothing in a mesh without triangles', () => {
    const empty = { positions: new Float32Array(0), triangles: new Uint32Array(0) };
    expect(
      sameHit(empty, new TriangleTree(empty.positions, empty.triangles), through([0, 0, 9], [0, 0, 0])),
    ).toBeNull();
  });
});
