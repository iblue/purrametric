// The tools that work with the limit surface of the cage or put it on geometry of the model: Interpolate, Thicken, Pull
// and Match. Pull and Match pick their targets in the 3D view (see `tool-fields`); the kernel finds where the vertices go.
import type { Revived, SubdMatchContinuity, SubdPullMode } from '@purrametric/protocol';

import {
  choiceParameter,
  CURVE_PICKS,
  distinctNames,
  FACE_PICKS,
  flagParameter,
  lengthParameter,
  objectsParameter,
  optionsOf,
} from './tool-parts';
import { flagOf, namesOf, numberOf, textOf, type SubdTool } from './tool';

/** The thickness a new Thicken starts with, in mm. */
export const DEFAULT_THICKNESS = 2;

/** The modes of a Pull: the vertex is put on the target, or its limit point. */
const PULL_MODES: readonly Revived<SubdPullMode>[] = ['cage', 'limit'];

/** The continuities of a Match. */
const CONTINUITIES: readonly Revived<SubdMatchContinuity>[] = ['g0', 'g1'];

/** The tool Interpolate: the cage is changed so that the surface passes through where the selected vertices are now. */
export const INTERPOLATE_TOOL: SubdTool = {
  id: 'interpolate',
  creates: false,
  icon: 'subdInterpolate',
  needs: [{ vertex: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'interpolate', vertices: selected.vertex }],
};

/** The tool Thicken: the component of the selected faces is copied along its normal and the copy joined to it. */
export const THICKEN_TOOL: SubdTool = {
  id: 'thicken',
  creates: false,
  icon: 'subdThicken',
  needs: [{ face: { min: 1 } }],
  preview: true,
  parameters: [
    lengthParameter('distance', 'subd.param.distance', DEFAULT_THICKNESS, 'any'),
    flagParameter('bothSides', 'subd.param.bothSides'),
    flagParameter('withSides', 'subd.param.withSides', true),
  ],
  build: (selected, values) => [
    {
      type: 'thicken',
      faces: selected.face,
      distance: numberOf(values, 'distance'),
      bothSides: flagOf(values, 'bothSides'),
      withSides: flagOf(values, 'withSides'),
    },
  ],
};

/**
 * The tool Pull: the selected vertices are moved onto the picked Faces and Bodies, as cage points or so that their limit
 * points lie there, by an offset along the normal of the target.
 */
export const PULL_TOOL: SubdTool = {
  id: 'pull',
  creates: false,
  icon: 'subdPull',
  needs: [{ vertex: { min: 1 } }],
  preview: true,
  parameters: [
    objectsParameter('faces', 'subd.param.targetFaces', 'subd.hint.pickTargetFaces', FACE_PICKS),
    objectsParameter('bodies', 'subd.param.targetBodies', 'subd.hint.pickTargetBodies', FACE_PICKS, 'body'),
    choiceParameter('mode', 'subd.param.pullMode', optionsOf('pull', PULL_MODES)),
    lengthParameter('offset', 'subd.param.targetOffset', 0, 'any'),
  ],
  build(selected, values) {
    const targets = distinctNames([namesOf(values, 'faces'), namesOf(values, 'bodies')]);
    const mode = PULL_MODES.find((candidate) => candidate === textOf(values, 'mode')) ?? 'cage';
    return targets.length === 0
      ? null
      : [{ type: 'pull', vertices: selected.vertex, mode, offset: numberOf(values, 'offset'), targets }];
  },
};

/**
 * The tool Match: the boundary chain of the selected vertices, in the order they were selected, is placed so that the
 * boundary of the surface follows the picked curves; with G1 the surface leaves it tangent to the Face beside the target;
 * associative keeps the match in the feature.
 */
export const MATCH_TOOL: SubdTool = {
  id: 'match',
  creates: false,
  icon: 'subdMatch',
  needs: [{ vertex: { min: 2 } }],
  preview: true,
  parameters: [
    objectsParameter('target', 'subd.param.matchTarget', 'subd.hint.pickTarget', CURVE_PICKS),
    choiceParameter('continuity', 'subd.param.continuity', optionsOf('continuity', CONTINUITIES)),
    flagParameter('associative', 'subd.param.associative'),
  ],
  build(selected, values) {
    const target = namesOf(values, 'target');
    const continuity = CONTINUITIES.find((candidate) => candidate === textOf(values, 'continuity')) ?? 'g0';
    return target.length === 0
      ? null
      : [
          {
            type: 'match',
            chain: selected.vertex,
            target,
            continuity,
            associative: flagOf(values, 'associative'),
          },
        ];
  },
};

/** Every tool of this module: Interpolate, Thicken, Pull and Match. */
export const SURFACE_TOOLS: readonly SubdTool[] = [INTERPOLATE_TOOL, THICKEN_TOOL, PULL_TOOL, MATCH_TOOL];
