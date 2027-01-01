import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import type { CageElementSet, CameraState, Emphasis, ShownAssembly, Theme, Vec3, Viewer } from './api';
import { standardOrientation } from './camera/camera';
import { TRANSITION_MILLISECONDS } from './camera/camera-animation';
import { DEFAULT_LIGHTING } from './render/lighting';
import { FRAMES_IN_FLIGHT } from './render/renderer';
import { BACKGROUND_FRAGMENT } from './render/shaders/flat';
import { cubeCage, edgeId, quadMesh, vertexId } from './testing/cage-fixtures';
import { basePlaneView, composedView, cube, debugPoints, debugValue, modelViews } from './testing/fixtures';
import { look } from './testing/looks';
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

/** A quad of the surface of a cage, above the cube cage. */
const SURFACE_QUAD: readonly [Vec3, Vec3, Vec3, Vec3] = [
  [0, 0, 6],
  [5, 0, 6],
  [5, 10, 6],
  [0, 10, 6],
];

/**
 * Every setter of what the view shows, with a value it makes anew from a variant at every call: equal values (new
 * objects) for one variant, different ones for two; and whether a change draws the model or only paints the overlay.
 */
const SETTERS: readonly (readonly [string, (viewer: Viewer, variant: number) => void, 'draw' | 'paint'])[] = [
  [
    'setModelViews',
    (viewer, n) => {
      const { body: box, faces } = cube([0, 0, 0], [10 + n, 10, 10]);
      viewer.setModelViews(modelViews({ Main: composedView({ bodies: [box], faces }) }));
    },
    'draw',
  ],
  ['setActiveView', (viewer, n) => viewer.setActiveView(n === 0 ? 'Main' : 'Preview'), 'draw'],
  ['setGhost', (viewer, n) => viewer.setGhost([10 + n]), 'draw'],
  ['setReferenceView', (viewer, n) => viewer.setReferenceView(n === 0 ? null : 'Preview'), 'draw'],
  ['setDisplayStyle', (viewer, n) => viewer.setDisplayStyle(n === 0 ? 'shadedWithEdges' : 'shaded'), 'draw'],
  ['setModelShown', (viewer, n) => viewer.setModelShown(n === 0), 'draw'],
  ['setEmphasis', (viewer, n) => viewer.setEmphasis([{ emphasis: 'selected', names: [10 + n] }]), 'draw'],
  ['setMaterialsShown', (viewer, n) => viewer.setMaterialsShown(n === 0), 'draw'],
  ['setTheme', (viewer, n) => viewer.setTheme(n === 0 ? 'light' : 'dark'), 'draw'],
  ['setLighting', (viewer, n) => viewer.setLighting({ ...DEFAULT_LIGHTING, exposure: n }), 'draw'],
  ['previewLooks', (viewer, n) => viewer.previewLooks(new Map([[10, look(n === 0 ? 'gold' : 'glass')]])), 'draw'],
  ['setSection', (viewer, n) => viewer.setSection({ normal: [0, 0, 1], offset: n }), 'draw'],
  [
    'setFaceAnalysis',
    (viewer, n) => viewer.setFaceAnalysis({ kind: 'draft', pull: [0, 0, 1], angle: n / 10, normals: new Map() }),
    'draw',
  ],
  [
    'setAnalysisMarks',
    (viewer, n) =>
      viewer.setAnalysisMarks({ lines: [], points: [{ point: [n, 0, 0], style: { color: [0, 0, 0, 1], width: 2 } }] }),
    'draw',
  ],
  ['setBasePlanes', (viewer, n) => viewer.setBasePlanes([{ ...basePlaneView(n === 0 ? 'Top' : 'Front') }]), 'draw'],
  ['setConstructionPlanesShown', (viewer, n) => viewer.setConstructionPlanesShown(n === 0), 'draw'],
  ['setDebug', (viewer, n) => viewer.setDebug([debugValue('points', [debugPoints([[n, 0, 0]])])]), 'draw'],
  ['setCage', (viewer, n) => viewer.setCage(cubeCage(10 + n)), 'draw'],
  [
    'updateCage',
    (viewer, n) =>
      viewer.updateCage({ moved: { indices: Uint32Array.from([7]), positions: Float32Array.from([20 + n, 10, 10]) } }),
    'draw',
  ],
  ['setSubdSurface', (viewer, n) => viewer.setSubdSurface([quadMesh(1, SURFACE_QUAD, 1 + n)]), 'draw'],
  ['setCageDisplay', (viewer, n) => viewer.setCageDisplay(n === 0 ? 'both' : 'smooth'), 'draw'],
  ['setSubdSurfaceDimmed', (viewer, n) => viewer.setSubdSurfaceDimmed(n === 1), 'draw'],
  [
    'setCageEmphasis',
    (viewer, n) => viewer.setCageEmphasis({ selected: { ...none, vertices: new Set([vertexId(n)]) }, hovered: none }),
    'draw',
  ],
  ['setRendering', (viewer, n) => viewer.setRendering(n === 0 ? 'full' : 'basic'), 'draw'],
  ['setCamera', (viewer, n) => viewer.setCamera({ ...FROM_ABOVE, target: [5, 5, 5 + n] }), 'draw'],
  ['setAxisLabels', (viewer, n) => viewer.setAxisLabels([`x${n}`, 'y', 'z']), 'paint'],
  [
    'setBasePlaneLabels',
    (viewer, n) => viewer.setBasePlaneLabels({ Front: `Front ${n}`, Top: 'Top', Right: 'Right' }),
    'paint',
  ],
  ['setOriginShown', (viewer, n) => viewer.setOriginShown(n === 0), 'paint'],
  ['setErrorMarkers', (viewer, n) => viewer.setErrorMarkers([[n, 0, 0]]), 'paint'],
  ['setPickable', (viewer, n) => viewer.setPickable(n === 0 ? ['face', 'edge'] : ['face']), 'paint'],
];

/**
 * How many frames the viewer drew: every frame ends with one fence, by which the renderer learns that the GPU finished
 * it, whatever the rendering (no swatch, which is fenced too, is asked for here).
 */
function drawnFrames(fake: FakeGl): number {
  return fake.calls.filter((call) => call === 'fenceSync').length;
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

  it('tells a painter what the faces hide in its frame, after every change of camera, section and model', () => {
    const { viewer } = viewerOnFakes();
    const show = (high: number) => {
      const { body, faces } = cube([-10, -10, 0], [10, 10, high]);
      viewer.setModelViews(modelViews({ Main: composedView({ bodies: [body], faces }) }));
    };
    show(20);
    viewer.setCamera(FROM_ABOVE);
    const told: boolean[] = [];
    viewer.addOverlay((overlay) => told.push(overlay.occluded([0, 0, 15])));
    const shown = () => {
      runUntilRest();
      expect(told.at(-1)).toBe(viewer.occluded([0, 0, 15]));
      return told.at(-1);
    };
    expect(shown()).toBe(true);
    // Lower than the point, the cube hides it from below only.
    show(10);
    expect(shown()).toBe(false);
    viewer.setCamera({ ...FROM_ABOVE, orientation: standardOrientation('bottom') });
    expect(shown()).toBe(true);
    viewer.setCamera(FROM_ABOVE);
    expect(shown()).toBe(false);
    show(20);
    expect(shown()).toBe(true);
    // Without its faces the cube hides nothing.
    viewer.setDisplayStyle('wireframe');
    expect(shown()).toBe(false);
    viewer.setDisplayStyle('shaded');
    expect(shown()).toBe(true);
    // Cut at the point, whose inside the cap then shows.
    viewer.setSection({ normal: [0, 0, 1], offset: 15 });
    expect(shown()).toBe(false);
    viewer.setSection(null);
    expect(shown()).toBe(true);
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
    // Heights other than the one shown: each is a change.
    for (let i = 0; i < FRAMES_IN_FLIGHT; i++) {
      viewer.setCamera({ ...FROM_ABOVE, height: FROM_ABOVE.height + 1 + i });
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
    const reduced = viewerOnFakes(undefined, { motion: 'reduced', rendering: 'full', theme: 'light' }).viewer;
    reduced.turnTo(FROM_ABOVE);
    expect(reduced.moving()).toBe(false);
    expect(reduced.project(corner)).toEqual(arrived);
    clock.mockRestore();
  });

  it('tells the painters of the overlay the theme it was created with, and the one set later', () => {
    const { viewer } = viewerOnFakes(undefined, { motion: 'reduced', rendering: 'full', theme: 'dark' });
    const told: Theme[] = [];
    viewer.addOverlay((overlay) => told.push(overlay.theme));
    runUntilRest();
    expect(new Set(told)).toEqual(new Set(['dark']));
    viewer.setTheme('light');
    runUntilRest();
    expect(told.at(-1)).toBe('light');
  });

  it.each(SETTERS)(
    '%s: given a value equal to the one it shows (a new object), asks for no frame; given another, for one',
    (_name, set, effect) => {
      const { viewer, fake } = viewerOnFakes();
      viewer.setCage(cubeCage());
      let painted = 0;
      viewer.addOverlay(() => {
        painted += 1;
      });
      set(viewer, 0);
      runUntilRest();
      const drawn = drawnFrames(fake);
      const before = painted;
      set(viewer, 0);
      expect(frameAsked()).toBe(false);
      expect(runUntilRest()).toBe(0);
      set(viewer, 1);
      expect(frameAsked()).toBe(true);
      runUntilRest();
      expect(painted).toBe(before + 1);
      expect(drawnFrames(fake)).toBe(effect === 'draw' ? drawn + 1 : drawn);
    },
  );

  it('asks for no frame for changes of the cage and of the surface that change nothing', () => {
    const { viewer, fake } = viewerOnFakes();
    viewer.setCage(cubeCage());
    viewer.setSubdSurface([quadMesh(1, SURFACE_QUAD, 1)]);
    runUntilRest();
    const drawn = drawnFrames(fake);
    // Vertex 7 of the cube cage lies at (10, 10, 10) already.
    viewer.updateCage({ moved: { indices: Uint32Array.from([7]), positions: Float32Array.from([10, 10, 10]) } });
    viewer.updateCage({});
    viewer.updateSubdSurface([], []);
    expect(frameAsked()).toBe(false);
    // After an update of a piece, the surface given as a whole before is a change again.
    viewer.updateSubdSurface([quadMesh(2, SURFACE_QUAD, 1)], []);
    runUntilRest();
    viewer.setSubdSurface([quadMesh(1, SURFACE_QUAD, 1)]);
    expect(frameAsked()).toBe(true);
    runUntilRest();
    // So is the cage set before, after a change that moved a vertex.
    viewer.updateCage({ moved: { indices: Uint32Array.from([7]), positions: Float32Array.from([20, 10, 10]) } });
    runUntilRest();
    viewer.setCage(cubeCage());
    expect(frameAsked()).toBe(true);
    runUntilRest();
    expect(drawnFrames(fake)).toBe(drawn + 4);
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

describe('an assembly in the viewer', () => {
  const { body, faces } = cube([0, 0, 0], [10, 10, 10]);
  const definitions = new Map([[1, composedView({ bodies: [body], faces })]]);
  const shown = (origin: Vec3, emphasis: Emphasis | null): ShownAssembly => ({
    definitions,
    placements: [
      {
        definition: 1,
        pose: { origin, x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
        bodies: [],
        emphasis,
        look: null,
        known: null,
      },
    ],
    role: 'model',
  });

  it('draws it once per change of its placements, an equal one asking for no frame, and its units uploaded once', () => {
    const { viewer, fake } = viewerOnFakes();
    viewer.setAssembly(shown([100, 0, 0], null));
    runUntilRest();
    expect(fake.calls).toContain('drawArraysInstanced');
    viewer.setAssembly(shown([100, 0, 0], null));
    expect(frameAsked()).toBe(false);
    fake.calls.length = 0;
    const before = drawnFrames(fake);
    viewer.setAssembly(shown([100, 0, 0], 'hover'));
    runUntilRest();
    expect(drawnFrames(fake)).toBe(before + 1);
    expect(fake.calls).not.toContain('createVertexArray');
    viewer.setAssembly(null);
    fake.calls.length = 0;
    runUntilRest();
    expect(fake.calls).not.toContain('drawArraysInstanced');
  });

  it('fits the camera to the placed bodies and picks a placement under the pointer', () => {
    const { viewer } = viewerOnFakes(undefined, { motion: 'reduced', rendering: 'full', theme: 'light' });
    viewer.setAssembly(shown([100, 0, 0], null));
    viewer.setPickable(['placement']);
    viewer.fit();
    runUntilRest();
    expect(viewer.camera().target[0]).toBeCloseTo(105);
    const at = viewer.project([105, 5, 10]);
    const hit = at === null ? null : viewer.pick(at);
    expect(hit?.kind).toBe('placement');
  });

  it('draws nothing once the graphics context is lost, asks for it back and tells when it comes', () => {
    const { viewer, fake, model } = viewerOnFakes(undefined, { motion: 'reduced', rendering: 'full', theme: 'light' });
    let restored = 0;
    const stop = viewer.onContextRestored(() => restored++);
    runUntilRest();
    const lost = new Event('webglcontextlost', { cancelable: true });
    model.dispatchEvent(lost);
    expect(lost.defaultPrevented).toBe(true);
    const calls = fake.calls.length;
    viewer.setAssembly(shown([100, 0, 0], null));
    viewer.fit();
    runUntilRest();
    model.clientWidth = 500;
    viewer.resize();
    expect(fake.calls).toHaveLength(calls);
    expect(restored).toBe(0);
    model.dispatchEvent(new Event('webglcontextrestored'));
    expect(restored).toBe(1);
    stop();
    viewer.dispose();
    model.dispatchEvent(new Event('webglcontextrestored'));
    expect(restored).toBe(1);
    const afterwards = new Event('webglcontextlost', { cancelable: true });
    model.dispatchEvent(afterwards);
    expect(afterwards.defaultPrevented).toBe(false);
  });

  it('fits the camera to what a painter of the overlay reaches, as long as it is there', () => {
    const { viewer } = viewerOnFakes(undefined, { motion: 'reduced', rendering: 'full', theme: 'light' });
    const remove = viewer.addOverlay(
      () => {},
      () => [
        [1000, 0, 0],
        [3000, 0, 0],
      ],
    );
    viewer.showStandardView('top');
    expect(viewer.camera().target[0]).toBeCloseTo(2000);
    expect(viewer.camera().height).toBeGreaterThan(1000);
    remove();
    viewer.fit();
    expect(viewer.camera().target[0]).toBeCloseTo(0);
  });
});
