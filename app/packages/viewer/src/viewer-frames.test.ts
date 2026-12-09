import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import type { CageElementSet, CameraState } from './api';
import { standardOrientation } from './camera/camera';
import { TRANSITION_MILLISECONDS } from './camera/camera-animation';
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
      viewer.requestPaint();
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

  it('is drawn once no frame waits: not after a change, nor while programs compile, nor while the GPU holds a draw', () => {
    const compiled = { done: false };
    const { viewer, fake } = viewerOnFakes({
      parallel: true,
      complete: (fragment) => compiled.done || fragment === BACKGROUND_FRAGMENT,
    });
    viewer.setCage(cubeCage());
    expect(viewer.drawn()).toBe(false);
    for (let i = 0; i < WAITING_FRAMES; i++) {
      runFrame();
    }
    expect(viewer.drawn()).toBe(false);
    compiled.done = true;
    runUntilRest();
    expect(viewer.drawn()).toBe(true);
    fake.holdFences = true;
    for (let i = 0; i < FRAMES_IN_FLIGHT; i++) {
      viewer.setCamera({ ...FROM_ABOVE, height: 40 + i });
      runFrame();
    }
    viewer.setCamera({ ...FROM_ABOVE, height: 80 });
    runFrame();
    expect(viewer.drawn()).toBe(false);
    fake.holdFences = false;
    fake.finishFences();
    runUntilRest();
    expect(viewer.drawn()).toBe(true);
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

  it('paints the overlay without drawing the model when only what a painter shows changed', () => {
    const { viewer, fake } = viewerOnFakes();
    viewer.setCage(cubeCage());
    runUntilRest();
    let painted = 0;
    viewer.addOverlay(() => {
      painted += 1;
    });
    runUntilRest();
    const drawn = drawnFrames(fake);
    const before = painted;
    viewer.requestPaint();
    viewer.requestPaint();
    expect(runFrame()).toBe(true);
    expect(painted).toBe(before + 1);
    expect(drawnFrames(fake)).toBe(drawn);
    expect(frameAsked()).toBe(false);
    // A change of the model draws it and paints the overlay over it, in one frame.
    viewer.setCamera({ ...FROM_ABOVE, height: 80 });
    viewer.requestPaint();
    runUntilRest();
    expect(painted).toBe(before + 2);
    expect(drawnFrames(fake)).toBe(drawn + 1);
  });

  it('paints the overlay again when the kinds to pick change, as it shows the pickable sketch points', () => {
    const { viewer, fake } = viewerOnFakes();
    viewer.setCage(cubeCage());
    runUntilRest();
    let painted = 0;
    viewer.addOverlay(() => {
      painted += 1;
    });
    runUntilRest();
    const drawn = drawnFrames(fake);
    const before = painted;
    viewer.setPickable(['sketchPoint']);
    expect(frameAsked()).toBe(true);
    runUntilRest();
    expect(painted).toBe(before + 1);
    expect(drawnFrames(fake)).toBe(drawn);
  });

  it('paints the overlay in a frame whose draw the GPU holds back, once per change, and with the draw that follows', () => {
    const { viewer, fake } = viewerOnFakes();
    viewer.setCage(cubeCage());
    runUntilRest();
    const painted: number[] = [];
    viewer.addOverlay((overlay) => painted.push(overlay.pixel));
    runUntilRest();
    fake.holdFences = true;
    for (let i = 0; i < FRAMES_IN_FLIGHT; i++) {
      viewer.setCamera({ ...FROM_ABOVE, height: 40 + i });
      runFrame();
    }
    const drawn = drawnFrames(fake);
    const before = painted.length;
    // The GPU is behind: the model waits, the overlay shows the camera the change set.
    viewer.setCamera({ ...FROM_ABOVE, height: 80 });
    runFrame();
    expect(drawnFrames(fake)).toBe(drawn);
    expect(painted).toHaveLength(before + 1);
    expect(painted.at(-1)).not.toBe(painted.at(-2));
    // Frames without a change paint nothing more while the draw waits.
    runFrame();
    runFrame();
    expect(painted).toHaveLength(before + 1);
    fake.holdFences = false;
    fake.finishFences();
    runUntilRest();
    expect(drawnFrames(fake)).toBe(drawn + 1);
    expect(painted).toHaveLength(before + 2);
  });

  it('draws at once when the drawing buffer is resized, also while the GPU has not finished', () => {
    const { viewer, fake, model } = viewerOnFakes();
    viewer.setCamera(FROM_ABOVE);
    runUntilRest();
    const before = drawnFrames(fake);
    fake.holdFences = true;
    for (let i = 0; i < FRAMES_IN_FLIGHT; i++) {
      viewer.setCamera({ ...FROM_ABOVE, height: 40 + i });
      runFrame();
    }
    expect(drawnFrames(fake)).toBe(before + FRAMES_IN_FLIGHT);
    model.clientWidth = 800;
    viewer.resize();
    expect(drawnFrames(fake)).toBe(before + FRAMES_IN_FLIGHT + 1);
  });

  it('draws at once when the drawing buffer is resized, with the changes before it, and asks for no frame after it', () => {
    const { viewer, fake, model } = viewerOnFakes();
    viewer.setCamera(FROM_ABOVE);
    runUntilRest();
    const before = drawnFrames(fake);
    viewer.setCamera({ ...FROM_ABOVE, height: 50 });
    viewer.requestPaint();
    expect(drawnFrames(fake)).toBe(before);
    viewer.resize();
    expect(drawnFrames(fake)).toBe(before);
    model.clientWidth = 800;
    viewer.resize();
    expect(drawnFrames(fake)).toBe(before + 1);
    expect(frameAsked()).toBe(false);
  });

  it('reports the camera as moving during a transition and at rest before and after it, and after a jump', () => {
    let now = 1000;
    const clock = vi.spyOn(performance, 'now').mockImplementation(() => now);
    const { viewer } = viewerOnFakes();
    expect(viewer.moving()).toBe(false);
    viewer.turnTo(FROM_ABOVE);
    expect(viewer.moving()).toBe(true);
    now += TRANSITION_MILLISECONDS / 2;
    expect(viewer.moving()).toBe(true);
    now += TRANSITION_MILLISECONDS;
    expect(viewer.moving()).toBe(false);
    viewer.turnTo({ ...FROM_ABOVE, height: 80 });
    expect(viewer.moving()).toBe(true);
    viewer.setCamera(FROM_ABOVE);
    expect(viewer.moving()).toBe(false);
    clock.mockRestore();
  });

  it('created for reduced motion, shows a new view at once where a transition of full motion ends', () => {
    let now = 1000;
    const clock = vi.spyOn(performance, 'now').mockImplementation(() => now);
    const corner: [number, number, number] = [10, 10, 10];
    const full = viewerOnFakes().viewer;
    full.turnTo(FROM_ABOVE);
    now += TRANSITION_MILLISECONDS;
    const arrived = full.project(corner);
    const reduced = viewerOnFakes(undefined, { motion: 'reduced', rendering: 'full' }).viewer;
    reduced.turnTo(FROM_ABOVE);
    expect(reduced.moving()).toBe(false);
    expect(reduced.project(corner)).toEqual(arrived);
    clock.mockRestore();
  });

  it('ends a running transition at its end when reduced motion is set, and asks for the frame that shows it', () => {
    let now = 1000;
    const clock = vi.spyOn(performance, 'now').mockImplementation(() => now);
    const corner: [number, number, number] = [10, 10, 10];
    const farther: CameraState = { ...FROM_ABOVE, height: 80 };
    const jumped = viewerOnFakes().viewer;
    jumped.setCamera(farther);
    const { viewer, fake } = viewerOnFakes();
    viewer.setCamera(FROM_ABOVE);
    runUntilRest();
    viewer.turnTo(farther);
    now += TRANSITION_MILLISECONDS / 2;
    expect(viewer.moving()).toBe(true);
    const before = drawnFrames(fake);
    viewer.setMotion('reduced');
    expect(viewer.moving()).toBe(false);
    expect(viewer.project(corner)).toEqual(jumped.project(corner));
    expect(runUntilRest()).toBe(1);
    expect(drawnFrames(fake)).toBe(before + 1);
    clock.mockRestore();
  });
});
