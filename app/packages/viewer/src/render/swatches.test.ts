import { describe, expect, it } from 'vitest';

import { look } from '../testing/looks';

import { ViewerBug } from '../bug';
import { cameraBasis } from '../camera/camera';
import { element } from '../bug';
import { fakeGl } from '../testing/fake-gl';
import { Renderer } from './renderer';
import { surfaceFragment } from './shaders/surface';
import { flipRows, sphereMesh, SWATCH_SUPERSAMPLING, swatchPose } from './swatches';
import { cubeFrame } from '../testing/frames';

describe('sphereMesh', () => {
  it('lays its points on the sphere, along their normals, closed from pole to pole', () => {
    const radius = 3;
    const mesh = sphereMesh(radius, 4, 6);
    const points = mesh.positions.length / 3;
    expect(points).toBe(5 * 7);
    expect(mesh.triangles.length).toBe(4 * 6 * 2 * 3);
    for (let i = 0; i < points; i++) {
      const n = [0, 1, 2].map((k) => element(mesh.normals, i * 3 + k));
      expect(Math.hypot(...n)).toBeCloseTo(1, 6);
      for (let k = 0; k < 3; k++) {
        expect(element(mesh.positions, i * 3 + k)).toBeCloseTo(radius * (n[k] ?? 0), 6);
      }
    }
    expect(element(mesh.positions, 1)).toBeCloseTo(radius, 6);
    expect(mesh.sideNormals?.length).toBe(mesh.triangles.length * 3);
  });

  it('rejects a sphere without radius or with too few rings or segments', () => {
    expect(() => sphereMesh(0, 4, 6)).toThrow(ViewerBug);
    expect(() => sphereMesh(1, 1, 6)).toThrow(ViewerBug);
    expect(() => sphereMesh(1, 4, 2)).toThrow(ViewerBug);
  });
});

describe('swatchPose', () => {
  it('looks down on the sphere a little, with y up', () => {
    const basis = cameraBasis(swatchPose());
    expect(basis.back[1]).toBeGreaterThan(0);
    expect(basis.back[2]).toBeGreaterThan(basis.back[1]);
    expect(basis.up[1]).toBeGreaterThan(0.9);
  });
});

describe('flipRows', () => {
  it('puts the top row of the image first', () => {
    const pixels = Uint8Array.from([1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4]);
    expect(Array.from(flipRows(pixels, 2))).toEqual([3, 3, 3, 3, 4, 4, 4, 4, 1, 1, 1, 1, 2, 2, 2, 2]);
    expect(() => flipRows(new Uint8Array(3), 2)).toThrow(ViewerBug);
  });
});

describe('the swatches of a renderer', () => {
  it('waits for the variant of the look, then renders the sphere and encodes it', async () => {
    const brushed = surfaceFragment('anisotropy,brushed');
    let ready = false;
    const fake = fakeGl({ parallel: true, complete: (fragment) => fragment !== brushed || ready });
    const encoded: [number, number][] = [];
    const renderer = new Renderer(fake.gl, (_pixels, side, size) => {
      encoded.push([side, size]);
      return 'data:image/png;base64,';
    });
    const frame = cubeFrame(fake.gl);
    const swatch = renderer.lookSwatch(look('aluBrushed'), 8);
    renderer.draw(frame);
    renderer.draw(frame);
    renderer.draw(frame);
    expect(encoded).toEqual([]);
    expect(renderer.pending).toBe(true);
    ready = true;
    renderer.draw(frame);
    await expect(swatch).resolves.toBe('data:image/png;base64,');
    expect(encoded).toEqual([[8 * SWATCH_SUPERSAMPLING, 8]]);
    expect(fake.calls).toContain('readPixels');
    expect(renderer.pending).toBe(false);
  });

  it('rejects a swatch of no size, and the waiting ones when disposed', async () => {
    const fake = fakeGl({ parallel: true, complete: () => false });
    const renderer = new Renderer(fake.gl, () => '');
    expect(() => renderer.lookSwatch(look('gold'), 0)).toThrow(ViewerBug);
    const swatch = renderer.lookSwatch(look('gold'), 4);
    renderer.dispose();
    await expect(swatch).rejects.toThrow(Error);
  });
});
