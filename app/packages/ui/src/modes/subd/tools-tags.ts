// The tools that tag the cage and lock it: Crease, Uncrease, Sharpness, Freeze and Unfreeze, and the tools of symmetry:
// Mirror Symmetry, Radial Symmetry and Clear Symmetry. Each builds the operations of the wire from the selected elements
// and the values of its parameters.
import { SHARPNESS_MAX } from '@purrametric/store';

import { type Frame, flippedFrame, WORLD_AXES, WORLD_AXIS_FRAMES } from './frames';
import { type SubdTool, numberOf, textOf } from './tool';
import { choiceParameter, countParameter, optionsOf, planeFrameOf, ratioParameter } from './tool-parts';

/** The share of the largest sharpness a new Sharpness starts with: half, two refinement steps. */
export const DEFAULT_SHARPNESS = 0.5;

/** The tool Crease: the selected edges become sharp and the selected vertices corners. */
export const CREASE_TOOL: SubdTool = {
  id: 'crease',
  creates: false,
  icon: 'subdCrease',
  needs: [{ edge: { min: 1 } }, { vertex: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'crease', edges: selected.edge, vertices: selected.vertex }],
};

/** The tool Uncrease: the selected edges become smooth and the selected vertices lose their corner tag. */
export const UNCREASE_TOOL: SubdTool = {
  id: 'uncrease',
  creates: false,
  icon: 'subdUncrease',
  needs: [{ edge: { min: 1 } }, { vertex: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'uncrease', edges: selected.edge, vertices: selected.vertex }],
};

/** The tool Sharpness: the selected edges get a semi-sharp crease, as a share of the largest sharpness. */
export const SHARPNESS_TOOL: SubdTool = {
  id: 'sharpness',
  creates: false,
  icon: 'subdSharpness',
  needs: [{ edge: { min: 1 } }],
  preview: true,
  parameters: [ratioParameter('sharpness', 'subd.param.sharpness', DEFAULT_SHARPNESS, 'share')],
  build: (selected, values) => [
    { type: 'sharpness', edges: selected.edge, steps: numberOf(values, 'sharpness') * SHARPNESS_MAX },
  ],
};

/** The tool Freeze: the selected vertices are locked against every operation. */
export const FREEZE_TOOL: SubdTool = {
  id: 'freeze',
  creates: false,
  icon: 'subdFreeze',
  needs: [{ vertex: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'freeze', vertices: selected.vertex }],
};

/** The tool Unfreeze: the selected vertices are unlocked. */
export const UNFREEZE_TOOL: SubdTool = {
  id: 'unfreeze',
  creates: false,
  icon: 'subdUnfreeze',
  needs: [{ vertex: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'unfreeze', vertices: selected.vertex }],
};

/** What the page offers for each base plane of a mirror symmetry: no plane, or the side of it that is kept. */
const SIDES = ['off', 'positive', 'negative'] as const;

/** The base planes a mirror symmetry can have, at most one each: three mutually perpendicular planes. */
const MIRROR_PLANES = ['Top', 'Front', 'Right'] as const;

/** The tool Mirror Symmetry: the components of the selected faces become symmetric at up to three base planes. */
export const MIRROR_SYMMETRY_TOOL: SubdTool = {
  id: 'mirrorSymmetry',
  creates: false,
  icon: 'subdMirrorSymmetry',
  needs: [{ face: { min: 1 } }],
  preview: true,
  parameters: [
    choiceParameter('Top', 'plane.Top', optionsOf('side', SIDES), 'off'),
    choiceParameter('Front', 'plane.Front', optionsOf('side', SIDES), 'off'),
    choiceParameter('Right', 'plane.Right', optionsOf('side', SIDES), 'off'),
  ],
  build(selected, values, context) {
    const planes: Frame[] = [];
    for (const plane of MIRROR_PLANES) {
      const side = SIDES.find((candidate) => candidate === textOf(values, plane)) ?? 'off';
      if (side === 'off') {
        continue;
      }
      const frame = planeFrameOf(context, plane);
      if (frame === null) {
        return null;
      }
      planes.push(side === 'negative' ? flippedFrame(frame) : frame);
    }
    return planes.length === 0 ? null : [{ type: 'mirrorSymmetry', faces: selected.face, planes }];
  },
};

/** The fewest sectors of a radial symmetry a page offers: two, which is a mirror symmetry about the axis. */
export const SECTORS_MIN = 2;

/** The most sectors of a radial symmetry a page offers. */
export const SECTORS_MAX = 64;

/** The sectors a radial symmetry starts with: four. */
export const DEFAULT_SECTORS = 4;

/** The tool Radial Symmetry: the components of the selected faces become symmetric about an axis of the world. */
export const RADIAL_SYMMETRY_TOOL: SubdTool = {
  id: 'radialSymmetry',
  creates: false,
  icon: 'subdRadialSymmetry',
  needs: [{ face: { min: 1 } }],
  preview: true,
  parameters: [
    choiceParameter(
      'axis',
      'subd.param.axis',
      [
        { value: 'x', label: 'axis.x' },
        { value: 'y', label: 'axis.y' },
        { value: 'z', label: 'axis.z' },
      ],
      'z',
    ),
    countParameter('count', 'subd.param.sectors', DEFAULT_SECTORS, SECTORS_MIN, SECTORS_MAX),
  ],
  build(selected, values) {
    const axis = WORLD_AXES.find((candidate) => candidate === textOf(values, 'axis')) ?? 'z';
    return [
      { type: 'radialSymmetry', faces: selected.face, axis: WORLD_AXIS_FRAMES[axis], count: numberOf(values, 'count') },
    ];
  },
};

/** The tool Clear Symmetry: the images of the symmetric components of the selected faces become cage of their own. */
export const CLEAR_SYMMETRY_TOOL: SubdTool = {
  id: 'clearSymmetry',
  creates: false,
  icon: 'subdClearSymmetry',
  needs: [{ face: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'clearSymmetry', faces: selected.face }],
};
