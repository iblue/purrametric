import { describe, expect, it } from 'vitest';

import { ViewerBug } from '../bug';
import { fakeGl } from '../testing/fake-gl';
import { POOL_PLAIN_CORNER_FLOATS, POOL_SLOTTED_CORNER_FLOATS, TrianglePool } from './triangle-pool';

/** A mesh of `triangles` triangles whose records are all `fill`. */
function mesh(triangles: number, fill: number, floatsPerCorner = POOL_PLAIN_CORNER_FLOATS): Float32Array {
  return new Float32Array(triangles * 3 * floatsPerCorner).fill(fill);
}

function pool(slotted = false) {
  const fake = fakeGl({ parallel: true, complete: () => true });
  return { fake, pool: new TrianglePool(fake.gl, slotted) };
}

const BYTES = Float32Array.BYTES_PER_ELEMENT;

describe('TrianglePool', () => {
  it('holds meshes one after the other and draws all their corners with one call', () => {
    const { fake, pool: p } = pool();
    p.clear();
    p.set(1, mesh(2, 1), 6);
    p.set(2, mesh(3, 2), 9);
    expect(p.count).toBe(15);
    expect(p.liveCorners).toBe(15);
    expect(p.meshes).toBe(2);
    expect(p.firstCorner(1)).toBe(0);
    expect(p.firstCorner(2)).toBe(6);
    fake.drawn.length = 0;
    p.draw(fake.gl.TRIANGLES);
    expect(fake.drawn.map((d) => d.count)).toEqual([15]);
  });

  it('draws nothing while it is empty', () => {
    const { fake, pool: p } = pool();
    p.draw(fake.gl.TRIANGLES);
    expect(fake.drawn).toEqual([]);
  });

  it('overwrites a mesh of the same size in place, writing only its bytes', () => {
    const { fake, pool: p } = pool(true);
    p.clear();
    p.set(1, mesh(1, 1, POOL_SLOTTED_CORNER_FLOATS), 3);
    p.set(2, mesh(4, 2, POOL_SLOTTED_CORNER_FLOATS), 12);
    p.set(3, mesh(1, 3, POOL_SLOTTED_CORNER_FLOATS), 3);
    fake.uploads.length = 0;
    p.set(2, mesh(4, 9, POOL_SLOTTED_CORNER_FLOATS), 12);
    expect(fake.uploads).toEqual([
      {
        method: 'bufferSubData',
        offset: 3 * POOL_SLOTTED_CORNER_FLOATS * BYTES,
        size: 12 * POOL_SLOTTED_CORNER_FLOATS * BYTES,
      },
    ]);
    expect(p.count).toBe(18);
    expect(p.firstCorner(2)).toBe(3);
  });

  it('appends a mesh that changed its size and zeroes the hole it left, which a later pack removes', () => {
    const { fake, pool: p } = pool();
    p.clear();
    p.set(1, mesh(2, 1), 6);
    p.set(2, mesh(2, 2), 6);
    p.set(3, mesh(2, 3), 6);
    fake.uploads.length = 0;
    p.set(1, mesh(3, 4), 9);
    // The old range [0, 6) is written as zeros, the new mesh at the end.
    expect(fake.uploads[0]).toEqual({ method: 'bufferSubData', offset: 0, size: 6 * POOL_PLAIN_CORNER_FLOATS * BYTES });
    expect(fake.uploads[1]?.offset).toBe(18 * POOL_PLAIN_CORNER_FLOATS * BYTES);
    expect(p.firstCorner(1)).toBe(18);
    expect(p.count).toBe(27);
    expect(p.liveCorners).toBe(21);
  });

  it('gives the range of the last mesh back when it is removed, and nothing is written for it', () => {
    const { fake, pool: p } = pool();
    p.clear();
    p.set(1, mesh(1, 1), 3);
    p.set(2, mesh(1, 2), 3);
    fake.uploads.length = 0;
    p.remove(2);
    expect(fake.uploads).toEqual([]);
    expect(p.count).toBe(3);
    p.set(3, mesh(2, 3), 6);
    expect(p.firstCorner(3)).toBe(3);
  });

  it('packs its meshes into a new buffer when holes take more than half of what it draws', () => {
    const { fake, pool: p } = pool();
    p.clear(3 * 100);
    for (let key = 0; key < 10; key++) {
      p.set(key, mesh(1, key), 3);
    }
    for (let key = 0; key < 8; key++) {
      p.remove(key);
    }
    expect(p.count).toBe(30);
    expect(p.liveCorners).toBe(6);
    fake.uploads.length = 0;
    // A mesh of another size needs room at the end: the holes are over half, so the pool packs first.
    p.set(20, mesh(2, 7), 6);
    expect(fake.uploads.some((upload) => upload.method === 'copyBufferSubData')).toBe(true);
    expect(p.count).toBe(12);
    expect(p.firstCorner(8)).toBe(0);
    expect(p.firstCorner(9)).toBe(3);
    expect(p.firstCorner(20)).toBe(6);
  });

  it('grows by half when it is full, copying what it holds', () => {
    const { fake, pool: p } = pool();
    p.clear(3);
    const before = p.capacityCorners;
    let key = 0;
    while (p.liveCorners + 300 <= before) {
      p.set(key++, mesh(100, key), 300);
    }
    const used = p.count;
    fake.uploads.length = 0;
    p.set(key, mesh(100, 1), 300);
    expect(p.capacityCorners).toBe(Math.ceil(before * 1.5));
    const copy = fake.uploads.find((upload) => upload.method === 'copyBufferSubData');
    expect(copy?.size).toBe(used * POOL_PLAIN_CORNER_FLOATS * BYTES);
    expect(p.count).toBe(used + 300);
  });

  it('loads packed meshes with one upload', () => {
    const { fake, pool: p } = pool(true);
    fake.uploads.length = 0;
    p.load([6, 3, 12], mesh(7, 1, POOL_SLOTTED_CORNER_FLOATS));
    expect(fake.uploads.length).toBe(1);
    expect([p.firstCorner(0), p.firstCorner(1), p.firstCorner(2)]).toEqual([0, 6, 9]);
    expect(p.count).toBe(21);
    // A mesh loaded this way is overwritten in place like any other.
    fake.uploads.length = 0;
    p.set(1, mesh(1, 5, POOL_SLOTTED_CORNER_FLOATS), 3);
    expect(fake.uploads.length).toBe(1);
  });

  it('refuses meshes of the wrong shape and keys that are not in it', () => {
    const { pool: p } = pool();
    p.clear();
    expect(() => {
      p.set(1, mesh(1, 0), 4);
    }).toThrow(ViewerBug);
    expect(() => {
      p.set(1, new Float32Array(3), 3);
    }).toThrow(ViewerBug);
    expect(() => {
      p.remove(9);
    }).toThrow(ViewerBug);
    expect(() => {
      p.load([3], new Float32Array(5));
    }).toThrow(ViewerBug);
  });

  it('draws with the attributes the records leave out set to constants', () => {
    const { fake, pool: p } = pool();
    p.clear();
    p.set(1, mesh(1, 1), 3);
    fake.calls.length = 0;
    p.draw(fake.gl.TRIANGLES);
    expect(fake.calls.filter((call) => call === 'vertexAttrib4f')).toHaveLength(3);
    expect(fake.calls).toContain('vertexAttrib1f');
    const slotted = pool(true);
    slotted.pool.clear();
    slotted.pool.set(1, mesh(1, 1, POOL_SLOTTED_CORNER_FLOATS), 3);
    slotted.fake.calls.length = 0;
    slotted.pool.draw(slotted.fake.gl.TRIANGLES);
    expect(slotted.fake.calls).not.toContain('vertexAttrib1f');
  });
});
