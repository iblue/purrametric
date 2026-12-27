// A viewer on fake canvases and a fake WebGL context, with the animation frames it asks for run by hand. Only test
// files import this module.
import { vi } from 'vitest';

import type { Viewer, ViewerSettings } from '../api';
import { createViewer } from '../viewer';
import { silentContext } from './context';
import type { FakeGl, FakeGlOptions } from './fake-gl';
import { fakeGl } from './fake-gl';

/** The animation frame asked for and not yet run, or none. */
let pending: (() => void) | null = null;

/** The answers of a context whose programs are all done at once. */
const ALL_DONE: FakeGlOptions = { parallel: true, complete: () => true };

/**
 * Replaces the browser's animation frames by one that waits until [`runFrame`] runs it. Call it before the viewer is
 * made and undo it with `vi.unstubAllGlobals()`.
 */
export function stubAnimationFrames(): void {
  pending = null;
  vi.stubGlobal('window', { devicePixelRatio: 1 });
  vi.stubGlobal('requestAnimationFrame', (callback: () => void) => {
    pending = callback;
    return 1;
  });
  vi.stubGlobal('cancelAnimationFrame', () => {
    pending = null;
  });
}

/** Runs the animation frame asked for, if any; returns whether there was one. */
export function runFrame(): boolean {
  const frame = pending;
  pending = null;
  frame?.();
  return frame !== null;
}

/** Whether an animation frame is asked for. */
export function frameAsked(): boolean {
  return pending !== null;
}

/**
 * A viewer on fake canvases of 1000 by 1000 pixels and a fake context answering as `options` say, and a way to run the
 * frame it asked for.
 *
 * # Preconditions
 * [`stubAnimationFrames`] was called.
 */
export function viewerOnFakes(
  options: FakeGlOptions = ALL_DONE,
  settings: ViewerSettings = { motion: 'full', rendering: 'full', theme: 'light' },
): {
  viewer: Viewer;
  fake: FakeGl;
  frames: () => void;
  /** The model canvas: its `clientWidth` and `clientHeight` may be changed before `Viewer.resize`. */
  model: EventTarget & { clientWidth: number; clientHeight: number };
} {
  const fake = fakeGl(options);
  const model = Object.assign(new EventTarget(), {
    clientWidth: 1000,
    clientHeight: 1000,
    width: 1000,
    height: 1000,
    getContext: () => fake.gl,
  });
  const overlay = {
    clientWidth: 1000,
    clientHeight: 1000,
    width: 1000,
    height: 1000,
    getContext: () => silentContext(),
  };
  const viewer = createViewer(
    {
      // The fakes have what the viewer asks of a canvas.
      // oxlint-disable-next-line typescript/no-unsafe-type-assertion
      model: model as unknown as HTMLCanvasElement,
      // oxlint-disable-next-line typescript/no-unsafe-type-assertion
      overlay: overlay as unknown as HTMLCanvasElement,
    },
    settings,
  );
  return { viewer, fake, frames: () => void runFrame(), model };
}
