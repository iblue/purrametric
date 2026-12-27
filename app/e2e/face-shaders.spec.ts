// Test the viewer's fragment programs with known inputs and read the framebuffer directly.
import type { Page } from '@playwright/test';

import { MULTISAMPLE_SAMPLES } from '../packages/viewer/src/render/frame-target';
import { LATTICE_VALUE } from '../packages/viewer/src/render/shaders/analysis';
import {
  FULLSCREEN_VERTEX,
  HEADER,
  SLOT_TEXTURE_WIDTH,
  TABLE_TEXEL,
} from '../packages/viewer/src/render/shaders/common';
import { BLUR_FRAGMENT } from '../packages/viewer/src/render/shaders/occlusion';
import { PLAIN_FRAGMENT, SURFACE_INPUTS } from '../packages/viewer/src/render/shaders/surface';
import { type LatticeLayout, latticeNodes, latticeValue } from '../packages/viewer/src/scene/value-lattices';
import { SLOT_FLAG_SHEET } from '../packages/viewer/src/scene/view-geometry';

import { expect, test } from './fixtures';

/** A square offscreen WebGL target with the given shaders and one triangle per draw. */
function target(page: Page, vertexSource: string, fragmentSource: string, size: number) {
  return page.evaluateHandle(
    ({ vertex, fragment, side }) => {
      const canvas = document.createElement('canvas');
      canvas.width = canvas.height = side;
      const gl = canvas.getContext('webgl2', { antialias: false });
      if (!gl) throw new Error('The test needs WebGL 2');
      const program = gl.createProgram();
      for (const [kind, source] of [
        [gl.VERTEX_SHADER, vertex],
        [gl.FRAGMENT_SHADER, fragment],
      ] as const) {
        const shader = gl.createShader(kind);
        if (!shader) throw new Error('Cannot create a shader');
        gl.shaderSource(shader, source);
        gl.compileShader(shader);
        gl.attachShader(program, shader);
        gl.deleteShader(shader);
      }
      gl.linkProgram(program);
      if (!gl.getProgramParameter(program, gl.LINK_STATUS)) {
        throw new Error(gl.getProgramInfoLog(program) ?? 'Cannot link the program');
      }
      gl.useProgram(program);
      gl.disable(gl.DITHER);
      const draw = (channel: number) => {
        gl.clear(gl.COLOR_BUFFER_BIT);
        gl.drawArrays(gl.TRIANGLES, 0, 3);
        const channels = 4;
        const pixels = new Uint8Array(side * side * channels);
        gl.readPixels(0, 0, side, side, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
        return pixels.filter((_, i) => i % channels === channel);
      };

      return { gl, program, side, draw };
    },
    { vertex: vertexSource, fragment: fragmentSource, side: size },
  );
}

test('ambient occlusion preserves isolated depths and averages a flat patch', async ({ page }) => {
  // A central texel with two full blur radii on either side keeps the impulse clear of the border.
  const blurRadius = 2;
  const screen = await target(page, FULLSCREEN_VERTEX, BLUR_FRAGMENT, 4 * blurRadius + 1);
  const result = await screen.evaluate(({ gl, program, side, draw }, radius) => {
    const middle = (side - 1) / 2;
    const center = middle * side + middle;
    const white = 255;
    const red = 0;
    gl.uniform2f(gl.getUniformLocation(program, 'uSize'), side, side);
    gl.uniform1f(gl.getUniformLocation(program, 'uReach'), 1);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    const bind = (unit: number, name: string, filter: GLenum) => {
      gl.uniform1i(gl.getUniformLocation(program, name), unit);
      gl.activeTexture(gl.TEXTURE0 + unit);
      gl.bindTexture(gl.TEXTURE_2D, gl.createTexture());
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, filter);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, filter);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      return (values: Uint8Array) => {
        gl.activeTexture(gl.TEXTURE0 + unit);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.R8, side, side, 0, gl.RED, gl.UNSIGNED_BYTE, values);
      };
    };
    const depth = bind(0, 'uDepth', gl.NEAREST);
    const occlusion = bind(1, 'uOcclusion', gl.LINEAR);
    const samples = new Uint8Array(side * side);
    samples[center] = white;
    occlusion(samples);
    // A single unoccluded texel surrounded by a different depth, then the same signal on a flat patch.
    depth(samples);
    const isolated = draw(red)[center];
    depth(new Uint8Array(samples.length));
    const flat = draw(red);
    return {
      isolated,
      middle: flat[center],
      edge: flat[center + radius],
      corner: flat[center + radius * (side + 1)],
    };
  }, blurRadius);

  // The box covers sixteen texels of area. Its centre, outer column and corner contribute one,
  // half and a quarter of a texel respectively, rounded to the nearest byte.
  const white = 255;
  const area = 16;
  expect(result).toEqual({
    isolated: white,
    middle: Math.round(white / area),
    edge: Math.round(white / (2 * area)),
    corner: Math.round(white / (4 * area)),
  });
});

// A single triangle over the centre pixel, with a constant unit normal and no sag or emphasis.
// Use the viewer's interface for the varyings so that the test links the actual basic shading.
const FACE_VERTEX = `${HEADER}
${SURFACE_INPUTS.replaceAll('in ', 'out ')}
uniform uint uFlags;
void main() {
  vec2 corners[3] = vec2[3](vec2(-1.0, -1.0), vec2(1.0, -1.0), vec2(0.0, 1.0));
  gl_Position = vec4(corners[gl_VertexID], 0.0, 1.0);
  vFlags = uFlags;
  vNormal = vec3(0.0, 0.0, 1.0);
  vWorld = vSide0 = vSide1 = vSide2 = vSag = vec3(0.0);
  vBarycentric = vec3(1.0, 0.0, 0.0);
  vEmphasis = vLook = vThread = 0u;
}`;

test('only sheets and section caps show the reverse side of an opaque Face', async ({ page }) => {
  const screen = await target(page, FACE_VERTEX, PLAIN_FRAGMENT, 1);
  const coverage = await screen.evaluate(({ gl, program, draw }, sheet) => {
    // All surviving fragments write full alpha. A discarded fragment leaves the transparent clear colour.
    const alpha = 3;
    const flags = gl.getUniformLocation(program, 'uFlags');
    gl.uniformMatrix3fv(gl.getUniformLocation(program, 'uViewRotation'), false, [1, 0, 0, 0, 1, 0, 0, 0, 1]);
    const front = draw(alpha)[0];
    gl.frontFace(gl.CW);
    const inside = draw(alpha)[0];
    gl.uniform1ui(flags, sheet);
    const reverse = draw(alpha)[0];
    gl.uniform1ui(flags, 0);
    gl.uniform4f(gl.getUniformLocation(program, 'uSection'), 0, 0, 1, 1);
    const cap = draw(alpha)[0];
    return { front, inside, reverse, cap };
  }, SLOT_FLAG_SHEET);
  const opaque = 255;
  expect(coverage).toEqual({ front: opaque, inside: 0, reverse: opaque, cap: opaque });
});

// One triangle with its corners at `uCorners` on the screen and values over it.
const LATTICE_VERTEX = `${HEADER}
centroid out vec3 vPlace;
flat out uvec2 vLattice;
uniform uvec2 uTriangle;
uniform vec2 uCorners[3];
void main() {
  gl_Position = vec4(uCorners[gl_VertexID], 0.0, 1.0);
  vPlace = vec3(gl_VertexID == 0, gl_VertexID == 1, gl_VertexID == 2);
  vLattice = uTriangle;
}`;

const LATTICE_FRAGMENT = `${HEADER}
out vec4 outColor;
${TABLE_TEXEL}
${LATTICE_VALUE}
void main() {
  outColor = vec4(latticeValue(), 1.0);
}`;

/** Gives the programs of `LATTICE_VERTEX` and `LATTICE_FRAGMENT` their corners on the screen, their triangle and nodes. */
function layLattice(
  screen: Awaited<ReturnType<typeof target>>,
  corners: readonly number[],
  layout: LatticeLayout,
): Promise<void> {
  const [first = 0, level = 0] = layout.triangles;
  return screen.evaluate(
    ({ gl, program }, { at, values, triangle, width }) => {
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, gl.createTexture());
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
      const table = new Float32Array(width * 2);
      table.set(values);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RG32F, width, 1, 0, gl.RG, gl.FLOAT, table);
      gl.uniform1i(gl.getUniformLocation(program, 'uLatticeNodes'), 0);
      gl.uniform2ui(gl.getUniformLocation(program, 'uTriangle'), ...triangle);
      gl.uniform2fv(gl.getUniformLocation(program, 'uCorners'), at);
    },
    {
      at: [...corners],
      values: [...layout.nodes],
      triangle: [first, level] as [number, number],
      width: SLOT_TEXTURE_WIDTH,
    },
  );
}

for (const level of [0, 1, 2, 4, 8, 16]) {
  test(`the shader lays the values of an analysis between the nodes of a triangle of level ${level}`, async ({
    page,
  }) => {
    // The value of each node is its own, so that every wrong node or weight shows; other nodes lie before those read.
    const before = 5;
    const side = 64;
    const screen = await target(page, LATTICE_VERTEX, LATTICE_FRAGMENT, side);
    const nodeCount = before + latticeNodes(level);
    const nodes = Float32Array.from({ length: nodeCount * 2 }, (_, i) => 0.3 + 0.4 * ((i * 0.381966) % 1));
    const triangles = Uint32Array.from([before + 1, level]);
    const layout: LatticeLayout = { triangles, triangleCount: 1, nodes, nodeCount, components: 2 };
    // The lower left half of the screen: corner 1 at the lower right, corner 2 at the upper left.
    await layLattice(screen, [-1, -1, 1, -1, -1, 1], layout);
    const shown = await screen.evaluate(({ draw }) => [[...draw(0)], [...draw(1)]]);
    const white = 255;
    let worst = 0;
    for (let row = 0; row < side; row++) {
      for (let column = 0; column + row < side - 1; column++) {
        const [x, y] = [(column + 0.5) / side, (row + 0.5) / side];
        const expected = latticeValue(layout, 0, [1 - x - y, x, y]);
        for (const [k, value] of expected.entries()) {
          const byte = Math.min(1, Math.max(0, value)) * white;
          worst = Math.max(worst, Math.abs((shown[k]?.[row * side + column] ?? 0) - byte));
        }
      }
    }
    // The rounding to a byte.
    expect(worst).toBeLessThan(0.75);
  });
}

test('a pixel at the side of a triangle narrower than a pixel has the value of its own place along the side', async ({
  page,
}) => {
  // The values: how far along the long side, and 1, whose share of the colour is how much of the pixel is covered.
  const [level, side] = [1, 64];
  const nodes = new Float32Array(latticeNodes(level) * 2);
  // The corners along the side at 0, 1 and at the middle, where the triangle is highest: row by row from corner 0 to 1.
  for (const [i, along] of [0, 0.5, 1, 0.25, 0.75, 0.5].entries()) nodes.set([along, 1], 2 * i);
  const layout: LatticeLayout = {
    triangles: Uint32Array.from([1, level]),
    triangleCount: 1,
    nodes,
    nodeCount: latticeNodes(level),
    components: 2,
  };
  const screen = await target(page, LATTICE_VERTEX, LATTICE_FRAGMENT, side);
  const pixel = 2 / side;
  // Between the middles of two rows of pixels, 0.4 pixels high.
  const low = 0.05 * pixel;
  await layLattice(screen, [-1, low, 1, low, 0, low + 0.4 * pixel], layout);
  const shown = await screen.evaluate(({ gl, side: size }, samples) => {
    // The four samples of a pixel of the 3D view, brought together to floats.
    gl.getExtension('EXT_color_buffer_float');
    const buffers = [samples, 0].map((count) => {
      const [frame, color] = [gl.createFramebuffer(), gl.createRenderbuffer()];
      gl.bindFramebuffer(gl.FRAMEBUFFER, frame);
      gl.bindRenderbuffer(gl.RENDERBUFFER, color);
      gl.renderbufferStorageMultisample(gl.RENDERBUFFER, count, gl.RGBA16F, size, size);
      gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.RENDERBUFFER, color);
      if (gl.checkFramebufferStatus(gl.FRAMEBUFFER) !== gl.FRAMEBUFFER_COMPLETE) throw new Error('The target');
      return frame;
    });
    const [drawn = null, resolved = null] = buffers;
    gl.bindFramebuffer(gl.FRAMEBUFFER, drawn);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
    gl.bindFramebuffer(gl.READ_FRAMEBUFFER, drawn);
    gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, resolved);
    gl.blitFramebuffer(0, 0, size, size, 0, 0, size, size, gl.COLOR_BUFFER_BIT, gl.NEAREST);
    gl.bindFramebuffer(gl.READ_FRAMEBUFFER, resolved);
    const pixels = new Float32Array(size * size * 4);
    gl.readPixels(0, 0, size, size, gl.RGBA, gl.FLOAT, pixels);
    return [...pixels];
  }, MULTISAMPLE_SAMPLES);
  const misses = Array.from({ length: side * side }, (_, i) => i)
    .filter((i) => (shown[4 * i + 1] ?? 0) > 0)
    .map((i) => Math.abs(((shown[4 * i] ?? 0) / (shown[4 * i + 1] ?? 1)) * side - ((i % side) + 0.5)));
  expect(misses.length).toBeGreaterThan(side / 4);
  // The place lies in the pixel.
  expect(Math.max(...misses)).toBeLessThan(0.51);
});
