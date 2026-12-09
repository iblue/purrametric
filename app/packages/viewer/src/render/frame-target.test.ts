import { describe, expect, it } from 'vitest';

import { fakeGl, FAKE_MAX_SAMPLES } from '../testing/fake-gl';
import { FrameTarget, MULTISAMPLE_SAMPLES, singleSampled } from './frame-target';

/** A fake context whose `bindFramebuffer` calls are recorded with their arguments. */
function recordingGl(): {
  gl: WebGL2RenderingContext;
  bound: [number, WebGLFramebuffer | null][];
  fake: ReturnType<typeof fakeGl>;
} {
  const fake = fakeGl({ parallel: true, complete: () => true });
  const bound: [number, WebGLFramebuffer | null][] = [];
  const gl = new Proxy(fake.gl, {
    get: (target, key, receiver) => {
      if (key === 'bindFramebuffer') {
        return (kind: number, framebuffer: WebGLFramebuffer | null) => {
          bound.push([kind, framebuffer]);
        };
      }
      const value: unknown = Reflect.get(target, key, receiver);
      return value;
    },
  });
  return { gl, bound, fake };
}

describe('the target of the frames', () => {
  it('draws a single-sampled frame onto the canvas and reads it there, with nothing to resolve', () => {
    const { gl, bound, fake } = recordingGl();
    const target = new FrameTarget(gl, false);
    target.begin(400, 200);
    expect(target.framebuffer).toBeNull();
    expect(bound).toEqual([[gl.FRAMEBUFFER, null]]);
    target.bindForReading();
    expect(bound.at(-1)).toEqual([gl.READ_FRAMEBUFFER, null]);
    target.end();
    expect(fake.calls).not.toContain('blitFramebuffer');
    expect(fake.renderbuffers).toEqual([]);
  });

  it('draws a multisampled frame into its own target, reads it resolved, and resolves it onto the canvas at its end', () => {
    const { gl, bound, fake } = recordingGl();
    const target = new FrameTarget(gl, true);
    target.begin(400, 200);
    const drawn = target.framebuffer;
    expect(drawn).not.toBeNull();
    expect(bound.at(-1)).toEqual([gl.FRAMEBUFFER, drawn]);
    expect(fake.renderbuffers.map((storage) => storage.samples)).toEqual([
      Math.min(MULTISAMPLE_SAMPLES, FAKE_MAX_SAMPLES),
      Math.min(MULTISAMPLE_SAMPLES, FAKE_MAX_SAMPLES),
      0,
    ]);
    target.bindForReading();
    const [kind, read] = bound.at(-1) ?? [];
    expect(kind).toBe(gl.READ_FRAMEBUFFER);
    expect(read).not.toBe(drawn);
    expect(read).not.toBeNull();
    target.end();
    // One resolve for the reading, one at the end, and the copy onto the canvas.
    expect(fake.calls.filter((call) => call === 'blitFramebuffer')).toHaveLength(3);
    expect(bound.at(-1)).toEqual([gl.FRAMEBUFFER, null]);
  });

  it('releases the multisampled target when it stops being multisampled, and on dispose', () => {
    const { gl, fake } = recordingGl();
    const target = new FrameTarget(gl, true);
    target.begin(400, 200);
    target.setMultisampled(false);
    expect(fake.calls.filter((call) => call === 'deleteRenderbuffer')).toHaveLength(3);
    target.begin(400, 200);
    expect(target.framebuffer).toBeNull();
    target.setMultisampled(true);
    target.begin(400, 200);
    target.dispose();
    expect(fake.calls.filter((call) => call === 'deleteRenderbuffer')).toHaveLength(6);
  });
});

describe('a single-sampled draw target', () => {
  it('is read where it is drawn', () => {
    const { gl, bound } = recordingGl();
    const framebuffer = gl.createFramebuffer();
    const target = singleSampled(gl, framebuffer);
    expect(target.framebuffer).toBe(framebuffer);
    target.bindForReading();
    expect(bound).toEqual([[gl.READ_FRAMEBUFFER, framebuffer]]);
  });
});
