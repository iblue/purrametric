// Frames for the tests of the renderer: what a frame shows, on a (fake) context. Only test files import this module.
import type { BodyView, FaceMesh, Revived } from '@purrametric/protocol';

import { depthReach, INITIAL_POSE } from '../camera/camera';
import { EMPHASIS_NONE } from '../emphasis';
import { DEFAULT_LIGHTING } from '../render/lighting';
import { LookTable } from '../render/looks';
import type { FrameInput, Renderer } from '../render/renderer';
import { ViewBuffers } from '../render/view-buffers';
import { assembleViewGeometry, defaultLookRow } from '../scene/view-geometry';
import { ViewState } from '../scene/view-state';
import { body, composedView, cube, quadFace } from './fixtures';

/** One animation frame of the viewer that draws: the renderer advances what waits for the browser, then draws. */
export function drawFrame(renderer: Renderer, frame: FrameInput): void {
  renderer.advance();
  renderer.draw(frame);
}

/** A frame of a cube in the default looks, shaded with edges, on the given context. */
export function cubeFrame(gl: WebGL2RenderingContext): FrameInput {
  const { body: solid, faces } = cube([0, 0, 0], [10, 10, 10]);
  return frameOf(gl, [solid], faces);
}

/**
 * A frame of a cube and a sheet of one face that lies on the cube's bottom, in the default looks, shaded with edges, on
 * the given context. Names of the sheet: body 5, face 50, edges 51…54, vertices 55…58.
 */
export function sheetOnCubeFrame(gl: WebGL2RenderingContext): FrameInput {
  const { body: solid, faces } = cube([0, 0, 0], [10, 10, 10]);
  const sheet = quadFace({ face: 50, body: 5, edges: [51, 52, 53, 54], vertices: [55, 56, 57, 58] }, [
    [2, 2, 0],
    [8, 2, 0],
    [8, 8, 0],
    [2, 8, 0],
  ]);
  return frameOf(gl, [solid, body(5, [50], false)], [...faces, sheet]);
}

/** A frame of the faces of bodies in the default looks, shaded with edges, on the given context. */
function frameOf(
  gl: WebGL2RenderingContext,
  bodies: readonly Revived<BodyView>[],
  faces: readonly Revived<FaceMesh>[],
): FrameInput {
  const view = new ViewState();
  view.set(composedView({ bodies, faces }));
  const geometry = assembleViewGeometry(view);
  const buffers = new ViewBuffers(gl);
  buffers.upload(geometry, () => EMPHASIS_NONE, geometry.slots.lookRows(defaultLookRow));
  return {
    pose: INITIAL_POSE,
    viewport: { width: 200, height: 100 },
    width: 400,
    height: 200,
    reach: depthReach(INITIAL_POSE, geometry.bounds),
    style: 'shadedWithEdges',
    active: { buffers, faceBounds: geometry.faceBounds },
    ghost: null,
    references: [],
    planes: null,
    debug: null,
    marks: null,
    cage: null,
    looks: new LookTable([]),
    section: null,
    analysis: null,
    lighting: DEFAULT_LIGHTING,
  };
}
