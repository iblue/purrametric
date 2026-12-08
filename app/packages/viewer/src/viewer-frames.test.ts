import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import type { CageElementSet, CameraState } from './api';
import { standardOrientation } from './camera/camera';
import { FRAMES_IN_FLIGHT } from './render/renderer';
import { BACKGROUND_FRAGMENT } from './render/shaders/flat';
import { cubeCage, edgeId, quadMesh, vertexId } from './testing/cage-fixtures';
import type { FakeGl } from './testing/fake-gl';
import { frameAsked, runFrame, stubAnimationFrames, viewerOnFakes } from './testing/viewer-fakes';

/** How many animation frames a viewer may take to come to rest: far more than the few it needs. */
const FRAMES_TO_REST = 50;

/** How many changes of one kind a test makes within one frame: more than one, so that coalescing shows. */
const CHANGES = 8;

/** How many frames the programs stay in compilation in a test of waiting frames. */
const WAITING_FRAMES = 10;

/** A view from above on the cube cage. */
const FROM_ABOVE: CameraState = {
  orientation: [...standardOrientation('top')],
  target: [5, 5, 5],
  height: 40,
};

const none: CageElementSet = { vertices: new Set(), edges: new Set(), faces: new Set() };

/** How many frames the viewer drew: every frame draws the background once. */
function drawnFrames(fake: FakeGl): number {
  return fake.drawn.filter((draw) => draw.fragment === BACKGROUND_FRAGMENT).length;
}

/** Runs animation frames until none is asked for, and returns how many ran. */
function runUntilRest(): number {
  let ran = 0;
  while (runFrame()) {
    ran++;
    expect(ran).toBeLessThan(FRAMES_TO_REST);
  }
  return ran;
}

beforeEach(() => {
  stubAnimationFrames();
});

afterEach(() => {
  vi.unstubAllGlobals();
});

describe('the frames of the viewer', () => {
  it('draws once in the frame that follows any number of changes of the cage, the surface, the emphasis and the camera', () => {
    const { viewer, fake } = viewerOnFakes();
    viewer.setCage(cubeCage());
    runUntilRest();
    const before = drawnFrames(fake);
    for (let i = 0; i < CHANGES; i++) {
      viewer.updateCage({ moved: { indices: Uint32Array.from([7]), positions: Float32Array.from([10 + i, 10, 10]) } });
      viewer.setCageEmphasis({ selected: none, hovered: { ...none, edges: new Set([edgeId(i)]) } });
      viewer.setCageEmphasis({ selected: { ...none, vertices: new Set([vertexId(i)]) }, hovered: none });
      viewer.setCageDisplay(i % 2 === 0 ? 'both' : 'smooth');
      viewer.setCamera({ ...FROM_ABOVE, height: 40 + i });
      viewer.setSubdSurface([
        quadMesh(
          1,
          [
            [0, 0, 6 + i],
            [5, 0, 6 + i],
            [5, 10, 6 + i],
            [0, 10, 6 + i],
          ],
          1,
        ),
      ]);
      viewer.requestRender();
    }
    expect(frameAsked()).toBe(true);
    expect(drawnFrames(fake)).toBe(before);
    expect(runFrame()).toBe(true);
    expect(drawnFrames(fake)).toBe(before + 1);
    expect(frameAsked()).toBe(false);
  });

  it('asks for no frame, and draws none, without a change', () => {
    const { viewer, fake } = viewerOnFakes();
    viewer.setCage(cubeCage());
    runUntilRest();
    const before = drawnFrames(fake);
    expect(frameAsked()).toBe(false);
    expect(runFrame()).toBe(false);
    expect(drawnFrames(fake)).toBe(before);
  });

  it('draws nothing in a frame that only waits for programs being compiled, and once more when they are ready', () => {
    // The background is ready at once, the other programs are being compiled for a while.
    const compiled = { done: false };
    const { viewer, fake } = viewerOnFakes({
      parallel: true,
      complete: (fragment) => compiled.done || fragment === BACKGROUND_FRAGMENT,
    });
    viewer.setCage(cubeCage());
    // The frames that deliver the background, and the programs asked for in them.
    for (let i = 0; i < WAITING_FRAMES; i++) {
      runFrame();
    }
    const waiting = drawnFrames(fake);
    expect(frameAsked()).toBe(true);
    for (let i = 0; i < WAITING_FRAMES; i++) {
      expect(runFrame()).toBe(true);
    }
    expect(drawnFrames(fake)).toBe(waiting);
    compiled.done = true;
    runUntilRest();
    // Every program was delivered in the same frame: one draw shows them all.
    expect(drawnFrames(fake)).toBe(waiting + 1);
  });

  it('gives a GPU that has not finished no more than the frames in flight, and shows the latest state when it has', () => {
    const { viewer, fake } = viewerOnFakes();
    viewer.setCage(cubeCage());
    runUntilRest();
    const before = drawnFrames(fake);
    fake.holdFences = true;
    // A transition of the camera asks for a frame at every frame, as a hand that drags does.
    const frames = FRAMES_IN_FLIGHT + WAITING_FRAMES;
    for (let i = 0; i < frames; i++) {
      viewer.setCamera({ ...FROM_ABOVE, height: 40 + i });
      expect(runFrame()).toBe(true);
    }
    expect(drawnFrames(fake)).toBe(before + FRAMES_IN_FLIGHT);
    // The draw that is refused waits: a frame is asked for until the GPU has finished.
    expect(frameAsked()).toBe(true);
    fake.holdFences = false;
    fake.finishFences();
    expect(runFrame()).toBe(true);
    expect(drawnFrames(fake)).toBe(before + FRAMES_IN_FLIGHT + 1);
    expect(frameAsked()).toBe(false);
  });

  it('tells the size of a pixel in a frame that draws nothing because the GPU is behind', () => {
    const { viewer, fake } = viewerOnFakes();
    viewer.setCage(cubeCage());
    runUntilRest();
    const told: number[] = [];
    viewer.onPixelSize((pixel) => told.push(pixel));
    fake.holdFences = true;
    for (let i = 0; i < FRAMES_IN_FLIGHT; i++) {
      viewer.setCamera({ ...FROM_ABOVE, height: 40 + i });
      runFrame();
    }
    const drawn = drawnFrames(fake);
    const known = told.length;
    viewer.setCamera({ ...FROM_ABOVE, height: 80 });
    expect(runFrame()).toBe(true);
    expect(drawnFrames(fake)).toBe(drawn);
    expect(told.length).toBe(known + 1);
    expect(told.at(-1)).toBeCloseTo(80 / 1000, 6);
  });

  it('draws at once when the drawing buffer is resized, also while the GPU has not finished', () => {
    const { viewer, fake, model } = viewerOnFakes();
    viewer.requestRender();
    runUntilRest();
    const before = drawnFrames(fake);
    fake.holdFences = true;
    for (let i = 0; i < FRAMES_IN_FLIGHT; i++) {
      viewer.requestRender();
      runFrame();
    }
    expect(drawnFrames(fake)).toBe(before + FRAMES_IN_FLIGHT);
    model.clientWidth = 800;
    viewer.resize();
    expect(drawnFrames(fake)).toBe(before + FRAMES_IN_FLIGHT + 1);
  });

  it('draws at once when the drawing buffer is resized, with the changes before it, and asks for no frame after it', () => {
    const { viewer, fake, model } = viewerOnFakes();
    viewer.requestRender();
    runUntilRest();
    const before = drawnFrames(fake);
    viewer.setCamera({ ...FROM_ABOVE, height: 50 });
    viewer.requestRender();
    expect(drawnFrames(fake)).toBe(before);
    viewer.resize();
    expect(drawnFrames(fake)).toBe(before);
    model.clientWidth = 800;
    viewer.resize();
    expect(drawnFrames(fake)).toBe(before + 1);
    expect(frameAsked()).toBe(false);
  });
});
