// Exercise the actual depth-weighted blur in WebGL. Each pixel on a steep slope can have a depth
// distinct from all its neighbours. Even there the blur must retain the centre sample.
import { FULLSCREEN_VERTEX } from '../packages/viewer/src/render/shaders/common';
import { BLUR_FRAGMENT } from '../packages/viewer/src/render/shaders/occlusion';

import { expect, test } from './fixtures';

test('ambient occlusion preserves isolated depths and averages a flat patch', async ({ page }) => {
  const result = await page.evaluate(
    ({ vertex, fragment }) => {
      // A central texel with two full blur radii on either side keeps the impulse clear of the border.
      const radius = 2;
      const side = 4 * radius + 1;
      const middle = (side - 1) / 2;
      const center = middle * side + middle;
      const white = 255;
      const canvas = document.createElement('canvas');
      canvas.width = canvas.height = side;
      const gl = canvas.getContext('webgl2');
      if (!gl) throw new Error('The blur needs WebGL 2');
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
        throw new Error(gl.getProgramInfoLog(program) ?? 'Cannot link the blur program');
      }
      gl.useProgram(program);
      gl.uniform2f(gl.getUniformLocation(program, 'uSize'), side, side);
      gl.uniform1f(gl.getUniformLocation(program, 'uReach'), 1);
      gl.disable(gl.DITHER);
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
      const draw = () => {
        gl.drawArrays(gl.TRIANGLES, 0, 3);
        const channels = 4;
        const pixels = new Uint8Array(side * side * channels);
        gl.readPixels(0, 0, side, side, gl.RGBA, gl.UNSIGNED_BYTE, pixels);
        return pixels.filter((_, i) => i % channels === 0);
      };
      const samples = new Uint8Array(side * side);
      samples[center] = white;
      occlusion(samples);
      // A single unoccluded texel surrounded by a different depth, then the same signal on a flat patch.
      depth(samples);
      const isolated = draw()[center];
      depth(new Uint8Array(samples.length));
      const flat = draw();
      return {
        isolated,
        middle: flat[center],
        edge: flat[center + radius],
        corner: flat[center + radius * (side + 1)],
      };
    },
    { vertex: FULLSCREEN_VERTEX, fragment: BLUR_FRAGMENT },
  );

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
