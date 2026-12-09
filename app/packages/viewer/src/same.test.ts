import { describe, expect, it } from 'vitest';

import { sameValue } from './same';

/** Plain data of every kind `sameValue` looks into, made anew at every call. */
function plainData() {
  return {
    name: 'box',
    size: [1, 2, 3],
    meshes: new Map([[7, { positions: Float32Array.from([0, 1, 2]), shown: true }]]),
    kinds: new Set(['face', 'edge']),
    parent: null,
    missing: undefined,
  };
}

describe('sameValue', () => {
  it('takes plain data with equal parts as the same, nested, though every object is new', () => {
    expect(sameValue(plainData(), plainData())).toBe(true);
  });

  it('takes a value that differs in one part, at any depth, as another', () => {
    const base = { size: [1, 2, 3], meshes: new Map([[7, Float32Array.from([0, 1, 2])]]), kinds: new Set(['face']) };
    expect(sameValue(base, { ...base, size: [1, 2, 4] })).toBe(false);
    expect(sameValue(base, { ...base, meshes: new Map([[7, Float32Array.from([0, 1, 3])]]) })).toBe(false);
    expect(sameValue(base, { ...base, meshes: new Map([[8, Float32Array.from([0, 1, 2])]]) })).toBe(false);
    expect(sameValue(base, { ...base, kinds: new Set(['edge']) })).toBe(false);
    expect(sameValue<unknown>(base, { ...base, extra: 1 })).toBe(false);
    expect(sameValue<unknown>({ a: undefined }, { b: undefined })).toBe(false);
    expect(sameValue([1, 2], [1, 2, 3])).toBe(false);
  });

  it('takes the same object as the same without looking into it, and NaN as no value equal to itself', () => {
    const shared = { cycle: null as unknown };
    shared.cycle = shared;
    expect(sameValue(shared, shared)).toBe(true);
    expect(sameValue({ part: shared }, { part: shared })).toBe(true);
    expect(sameValue(Number.NaN, Number.NaN)).toBe(false);
    expect(sameValue([Number.NaN], [Number.NaN])).toBe(false);
  });

  it('compares typed arrays by their bytes, of one kind only', () => {
    expect(sameValue(Uint32Array.from([1, 2]), Uint32Array.from([1, 2]))).toBe(true);
    expect(sameValue<unknown>(Uint32Array.from([1, 2]), Int32Array.from([1, 2]))).toBe(false);
    expect(sameValue(Float32Array.from([0]), Float32Array.from([-0]))).toBe(false);
    const buffer = Float32Array.from([5, 1, 2, 5]);
    expect(sameValue(buffer.subarray(1, 3), Float32Array.from([1, 2]))).toBe(true);
  });

  it('takes objects of other kinds, or of different kinds, as the same only when they are the same object', () => {
    class Point {
      constructor(readonly x: number) {}
    }
    expect(sameValue(new Point(1), new Point(1))).toBe(false);
    expect(sameValue<unknown>([1], { 0: 1 })).toBe(false);
    expect(sameValue<unknown>(new Map(), new Set())).toBe(false);
    expect(sameValue<unknown>(null, {})).toBe(false);
    expect(sameValue<unknown>(1, '1')).toBe(false);
  });
});
