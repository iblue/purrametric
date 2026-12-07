import { describe, expect, it } from 'vitest';

import { DepthRaster, NO_DEPTH } from './depth-raster';

describe('DepthRaster', () => {
  const raster = (): DepthRaster => new DepthRaster({ left: 0, top: 0, right: 10, bottom: 10 });

  it('is empty until a triangle is drawn, also outside its rectangle', () => {
    const r = raster();
    expect(r.depthAt(5, 5)).toBe(NO_DEPTH);
    expect(r.depthAt(-1, 5)).toBe(NO_DEPTH);
    expect(r.depthAt(5, 10.5)).toBe(NO_DEPTH);
  });

  it('interpolates the depth over a triangle, and leaves the pixels outside it', () => {
    const r = raster();
    // Depth grows with x: 0 at the left side, 10 at the right corner.
    r.addTriangle(0, 0, 0, 10, 0, 10, 0, 10, 0);
    // The pixel centre (2.5, 2.5) lies inside: weight of the right corner 2.5 / 10.
    expect(r.depthAt(2.5, 2.5)).toBeCloseTo(2.5, 5);
    expect(r.depthAt(8.5, 8.5)).toBe(NO_DEPTH);
  });

  it('keeps the nearest depth where triangles overlap, whichever is drawn first', () => {
    const nearFirst = raster();
    const farFirst = raster();
    const flat = (r: DepthRaster, depth: number): void => {
      r.addTriangle(0, 0, depth, 10, 0, depth, 0, 10, depth);
    };
    flat(nearFirst, 7);
    flat(nearFirst, 3);
    flat(farFirst, 3);
    flat(farFirst, 7);
    expect(nearFirst.depthAt(1, 1)).toBeCloseTo(7, 5);
    expect(farFirst.depthAt(1, 1)).toBeCloseTo(7, 5);
  });

  it('leaves no pixel uncovered between two triangles that share a side, and ignores a triangle without area', () => {
    const r = raster();
    r.addTriangle(0, 0, 1, 10, 0, 1, 10, 10, 1);
    r.addTriangle(0, 0, 1, 10, 10, 1, 0, 10, 1);
    r.addTriangle(1, 1, 99, 5, 5, 99, 9, 9, 99);
    for (let i = 0; i < 10; i++) {
      for (let j = 0; j < 10; j++) {
        expect(r.depthAt(i + 0.5, j + 0.5)).toBeCloseTo(1, 5);
      }
    }
  });

  it('draws only the part inside its rectangle', () => {
    const r = new DepthRaster({ left: 4, top: 4, right: 6, bottom: 6 });
    r.addTriangle(-100, -100, 5, 100, -100, 5, 0, 100, 5);
    expect(r.depthAt(5, 5)).toBeCloseTo(5, 5);
    expect(r.depthAt(3, 5)).toBe(NO_DEPTH);
    expect(r.width).toBe(2);
    expect(r.height).toBe(2);
  });
});
