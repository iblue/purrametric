// Frames for the tests of the renderer: what a frame shows, on a (fake) context. Only test files import this module.
import { depthReach, INITIAL_POSE } from '../camera/camera';
import { EMPHASIS_NONE } from '../emphasis';
import { DEFAULT_LIGHTING } from '../render/lighting';
import { LookTable } from '../render/looks';
import type { FrameInput } from '../render/renderer';
import { ViewBuffers } from '../render/view-buffers';
import { assembleViewGeometry, defaultLookRow } from '../scene/view-geometry';
import { ViewState } from '../scene/view-state';
import { composedView, cube } from './fixtures';

/** A frame of a cube in the default looks, shaded with edges, on the given context. */
export function cubeFrame(gl: WebGL2RenderingContext): FrameInput {
  const { body: solid, faces } = cube([0, 0, 0], [10, 10, 10]);
  const view = new ViewState();
  view.set(composedView({ bodies: [solid], faces }));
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
    looks: new LookTable([]),
    section: null,
    analysis: null,
    lighting: DEFAULT_LIGHTING,
  };
}
