import { describe, expect, it, vi } from 'vitest';

import { look } from '../testing/looks';

import type { Rendering } from '../api';
import { ViewerBug } from '../bug';
import { cameraBasis } from '../camera/camera';
import { element } from '../bug';
import { fakeGl } from '../testing/fake-gl';
import { Renderer } from './renderer';
import { surfaceFragment } from './shaders/surface';
import {
  flipRows,
  sphereMesh,
  SWATCH_SUPERSAMPLING,
  swatchPose,
  SWATCH_FRAME_BUDGET_MS,
  SWATCHES_PER_FRAME,
} from './swatches';
import { GLASS_LAYERS } from './face-shading';
import { IMAGE_FRAGMENT } from './shaders/flat';
import { cubeFrame, drawFrame } from '../testing/frames';

/** Encodes every image as the same empty PNG, for tests that compare swatches by what they are made of. */
const encodeEmpty = (): string => 'data:image/png;base64,';

/** A gold swatch of a renderer of `rendering`, and the programs the renderer used to draw it in a few frames. */
async function swatchOf(rendering: Rendering): Promise<{ readonly swatch: string; readonly used: readonly string[] }> {
  const fake = fakeGl({ parallel: true, complete: () => true });
  const renderer = new Renderer(fake.gl, rendering, 'light', encodeEmpty);
  const swatch = renderer.lookSwatch(look('gold'), 8);
  const frame = cubeFrame(fake.gl);
  for (let i = 0; i < 6; i++) {
    drawFrame(renderer, frame);
  }
  return { swatch: await swatch, used: fake.used };
}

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
    const renderer = new Renderer(fake.gl, 'full', 'light', (_pixels, side, size) => {
      encoded.push([side, size]);
      return 'data:image/png;base64,';
    });
    const frame = cubeFrame(fake.gl);
    const swatch = renderer.lookSwatch(look('aluBrushed'), 8);
    drawFrame(renderer, frame);
    drawFrame(renderer, frame);
    drawFrame(renderer, frame);
    expect(encoded).toEqual([]);
    expect(renderer.pending).toBe(true);
    ready = true;
    drawFrame(renderer, frame);
    // The pixels are read back in the next frame, once the GPU has drawn the swatch.
    expect(encoded).toEqual([]);
    expect(fake.calls).toContain('fenceSync');
    expect(renderer.pending).toBe(true);
    drawFrame(renderer, frame);
    await expect(swatch).resolves.toBe('data:image/png;base64,');
    expect(encoded).toEqual([[8 * SWATCH_SUPERSAMPLING, 8]]);
    expect(fake.calls).toContain('readPixels');
    expect(fake.calls).toContain('getBufferSubData');
    expect(renderer.pending).toBe(false);
  });

  it('gives the same promise for the same look at the same size, rendered once', async () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    let encodings = 0;
    const renderer = new Renderer(fake.gl, 'full', 'light', () => {
      encodings++;
      return 'data:image/png;base64,';
    });
    const first = renderer.lookSwatch(look('gold'), 8);
    expect(renderer.lookSwatch(look('gold'), 8)).toBe(first);
    expect(renderer.lookSwatch(look('gold'), 16)).not.toBe(first);
    expect(renderer.lookSwatch(look('gold', { roughness: 0.5 }), 8)).not.toBe(first);
    const frame = cubeFrame(fake.gl);
    for (let i = 0; i < 6; i++) {
      drawFrame(renderer, frame);
    }
    await first;
    expect(encodings).toBe(3);
    expect(renderer.lookSwatch(look('gold'), 8)).toBe(first);
    drawFrame(renderer, frame);
    expect(encodings).toBe(3);
  });

  it('renders a swatch under the basic rendering as under the full one, in the studio light it then prefilters', async () => {
    const full = await swatchOf('full');
    const basic = await swatchOf('basic');
    expect(basic.swatch).toBe(full.swatch);
    expect(basic.used).toContain(surfaceFragment(''));
  });

  it('renders a few swatches per frame, in the order asked for', async () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    let encodings = 0;
    const renderer = new Renderer(fake.gl, 'full', 'light', () => {
      encodings++;
      return 'data:image/png;base64,';
    });
    const looks = ['gold', 'copper', 'brass', 'chrome', 'steel', 'titanium', 'pla'];
    const swatches = looks.map((material) => renderer.lookSwatch(look(material), 8));
    const frame = cubeFrame(fake.gl);
    // The programs are asked for in the second frame at the earliest.
    drawFrame(renderer, frame);
    drawFrame(renderer, frame);
    const perFrame: number[] = [];
    while (renderer.pending) {
      const before = encodings;
      drawFrame(renderer, frame);
      perFrame.push(encodings - before);
    }
    expect(perFrame.every((n) => n <= SWATCHES_PER_FRAME)).toBe(true);
    expect(encodings).toBe(looks.length);
    await expect(Promise.all(swatches)).resolves.toHaveLength(looks.length);
  });

  it('renders one swatch per frame where each takes longer than the budget of a frame', async () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    let encodings = 0;
    const renderer = new Renderer(fake.gl, 'full', 'light', () => {
      encodings++;
      return 'data:image/png;base64,';
    });
    let clock = 0;
    const slow = vi.spyOn(performance, 'now').mockImplementation(() => {
      clock += 2 * SWATCH_FRAME_BUDGET_MS;
      return clock;
    });
    const swatches = ['gold', 'copper', 'brass'].map((material) => renderer.lookSwatch(look(material), 8));
    const frame = cubeFrame(fake.gl);
    const perFrame: number[] = [];
    drawFrame(renderer, frame);
    while (renderer.pending) {
      const before = encodings;
      drawFrame(renderer, frame);
      perFrame.push(encodings - before);
    }
    slow.mockRestore();
    expect(perFrame.filter((n) => n > 0)).toEqual([1, 1, 1]);
    await expect(Promise.all(swatches)).resolves.toHaveLength(3);
  });

  it('renders the swatch of a glass through its layers over the backdrop', async () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light', () => 'data:image/png;base64,');
    const swatch = renderer.lookSwatch(look('glassTinted'), 8);
    const frame = cubeFrame(fake.gl);
    drawFrame(renderer, frame);
    let frames = 1;
    while (renderer.pending) {
      drawFrame(renderer, frame);
      frames++;
    }
    await expect(swatch).resolves.toBe('data:image/png;base64,');
    expect(fake.used).toContain(IMAGE_FRAGMENT);
    // The layers of the glass over its backdrop, and the two copies that resolve each multisampled frame of the view.
    expect(fake.calls.filter((call) => call === 'blitFramebuffer')).toHaveLength(GLASS_LAYERS + 2 * frames);
  });

  it('rejects a swatch of no size, and the waiting ones when disposed', async () => {
    const fake = fakeGl({ parallel: true, complete: () => false });
    const renderer = new Renderer(fake.gl, 'full', 'light', () => '');
    expect(() => renderer.lookSwatch(look('gold'), 0)).toThrow(ViewerBug);
    const swatch = renderer.lookSwatch(look('gold'), 4);
    renderer.dispose();
    await expect(swatch).rejects.toThrow(Error);
  });
});
