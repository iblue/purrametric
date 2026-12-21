// The tools that make a cage from geometry of the model: Extrude Curves, Revolve, Sweep, Pipe and Loft take curves of
// sketches, Edges and pieces of them, From Faces takes four-sided Faces. Each picks its objects in the 3D view (see
// `tool-fields`); the kernel fits the cage to them and joins the curves into chains. Outside the mode a command of them
// inserts the feature first.
import type { Revived, SubdPipeEnd } from '@purrametric/protocol';

import { AXIS_DIRECTIONS, WORLD_AXES } from './frames';
import {
  angleParameter,
  choiceParameter,
  countParameter,
  CURVE_PICKS,
  FACE_PICKS,
  flagParameter,
  lengthParameter,
  objectsParameter,
  optionsOf,
  pickedPoint,
  pointParameters,
  sectionsParameter,
  vectorOf,
  vectorParameters,
} from './tool-parts';
import { flagOf, namesOf, numberOf, sectionsOf, type SubdTool, textOf } from './tool';
import { PRIMITIVE_FACES_MAX, PRIMITIVE_SIZE } from './tools-create';
import { FACES_AROUND_MIN } from './tools-round';

/** The faces along a curve a new tool starts with: eight, enough to follow a bend, few enough to move by hand. */
export const FACES_ALONG_CURVE = 8;

/** The faces across a new strip, around a new revolution or between the sections of a loft. */
export const FACES_ACROSS = 4;

/** The faces around a new pipe. */
export const FACES_AROUND_PIPE = 8;

/** The faces around the axis of a new revolution: twice those along its curves, so that a face is about as long as wide. */
export const FACES_AROUND_REVOLUTION = FACES_ALONG_CURVE * 2;

/** The radius of a new pipe: a quarter of the size of a new box. */
export const PIPE_RADIUS = PRIMITIVE_SIZE / 4;

/** The rings of quads of a round end of a pipe. */
export const END_RINGS = 2;

/** The faces per direction on a Face a new From Faces samples: four. */
export const FACES_PER_FACE_SIDE = 4;

/** The fewest sections of a loft. */
export const SECTIONS_MIN = 2;

/** The angle of a new revolution: a full turn, which closes the cage. */
export const FULL_TURN = 2 * Math.PI;

/** The ends of a pipe. */
const PIPE_ENDS: readonly Revived<SubdPipeEnd>[] = ['open', 'flat', 'round'];

/** The end of a pipe a text names; open if it names none. */
function pipeEndOf(text: string): Revived<SubdPipeEnd> {
  return PIPE_ENDS.find((end) => end === text) ?? 'open';
}

/** The tool Extrude Curves: a strip of quads along the picked curves, moved by a vector. */
export const EXTRUDE_CURVES_TOOL: SubdTool = {
  id: 'extrudeCurves',
  creates: true,
  icon: 'subdExtrudeCurves',
  needs: [{}],
  preview: true,
  parameters: [
    objectsParameter('curves', 'subd.param.curves', 'subd.hint.pickCurves', CURVE_PICKS),
    ...vectorParameters(
      'direction',
      ['subd.param.directionX', 'subd.param.directionY', 'subd.param.directionZ'],
      [0, 0, 1],
    ),
    lengthParameter('distance', 'subd.param.distance', PRIMITIVE_SIZE, 'any'),
    countParameter('along', 'subd.param.facesAlongCurves', FACES_ALONG_CURVE, 1, PRIMITIVE_FACES_MAX),
    countParameter('across', 'subd.param.facesAcross', FACES_ACROSS, 1, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values) {
    const curves = namesOf(values, 'curves');
    const direction = vectorOf(values, 'direction');
    if (curves.length === 0 || direction.every((component) => component === 0)) {
      return null;
    }
    return [
      {
        type: 'extrudeCurves',
        curves,
        direction,
        distance: numberOf(values, 'distance'),
        faces: [numberOf(values, 'along'), numberOf(values, 'across')],
      },
    ];
  },
};

/** The tool Revolve: the picked curves turned about an axis of the world, a full turn closing the cage. */
export const REVOLVE_TOOL: SubdTool = {
  id: 'revolve',
  creates: true,
  icon: 'subdRevolve',
  needs: [{}],
  preview: true,
  parameters: [
    objectsParameter('curves', 'subd.param.curves', 'subd.hint.pickCurves', CURVE_PICKS),
    choiceParameter(
      'axis',
      'subd.param.axis',
      WORLD_AXES.map((axis) => ({ value: axis, label: `axis.${axis}` as const })),
      'z',
    ),
    ...vectorParameters(
      'axisOrigin',
      ['subd.param.axisOriginX', 'subd.param.axisOriginY', 'subd.param.axisOriginZ'],
      [0, 0, 0],
    ),
    angleParameter('angle', 'subd.param.angle', FULL_TURN, 'positive'),
    countParameter('along', 'subd.param.facesAlongCurves', FACES_ALONG_CURVE, 1, PRIMITIVE_FACES_MAX),
    countParameter('around', 'subd.param.facesAround', FACES_AROUND_REVOLUTION, 1, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values) {
    const curves = namesOf(values, 'curves');
    const named = WORLD_AXES.find((axis) => axis === textOf(values, 'axis')) ?? 'z';
    if (curves.length === 0) {
      return null;
    }
    return [
      {
        type: 'revolve',
        curves,
        axis: { origin: vectorOf(values, 'axisOrigin'), direction: AXIS_DIRECTIONS[named] },
        angle: numberOf(values, 'angle'),
        faces: [numberOf(values, 'along'), numberOf(values, 'around')],
      },
    ];
  },
};

/** The tool Sweep: the picked profiles carried along the picked path, optionally kept on a second rail. */
export const SWEEP_TOOL: SubdTool = {
  id: 'sweep',
  creates: true,
  icon: 'subdSweep',
  needs: [{}],
  preview: true,
  parameters: [
    objectsParameter('profiles', 'subd.param.profiles', 'subd.hint.pickProfiles', CURVE_PICKS),
    objectsParameter('path', 'subd.param.path', 'subd.hint.pickPath', CURVE_PICKS),
    objectsParameter('rail', 'subd.param.rail', 'subd.hint.pickRail', CURVE_PICKS),
    ...pointParameters('mark', 'subd.param.railMark', 'subd.hint.pickRailMark', CURVE_PICKS),
    countParameter('along', 'subd.param.facesAlongProfile', FACES_ALONG_CURVE, 1, PRIMITIVE_FACES_MAX),
    countParameter('across', 'subd.param.facesAlongPath', FACES_ALONG_CURVE, 1, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values) {
    const [profiles, path, rail] = [namesOf(values, 'profiles'), namesOf(values, 'path'), namesOf(values, 'rail')];
    const mark = pickedPoint(values, 'mark');
    if (profiles.length === 0 || path.length === 0 || (rail.length > 0 && mark === null)) {
      return null;
    }
    return [
      {
        type: 'sweep',
        profiles,
        path,
        rail: rail.length > 0 && mark !== null ? { curves: rail, mark } : null,
        faces: [numberOf(values, 'along'), numberOf(values, 'across')],
      },
    ];
  },
};

/** The tool Pipe: a tube of quads around the picked path. */
export const PIPE_TOOL: SubdTool = {
  id: 'pipe',
  creates: true,
  icon: 'subdPipe',
  needs: [{}],
  preview: true,
  parameters: [
    objectsParameter('path', 'subd.param.path', 'subd.hint.pickPath', CURVE_PICKS),
    lengthParameter('radius', 'subd.param.radius', PIPE_RADIUS),
    countParameter('around', 'subd.param.facesAround', FACES_AROUND_PIPE, FACES_AROUND_MIN, PRIMITIVE_FACES_MAX),
    countParameter('along', 'subd.param.facesAlongCurves', FACES_ALONG_CURVE, 1, PRIMITIVE_FACES_MAX),
    choiceParameter('start', 'subd.param.startEnd', optionsOf('end', PIPE_ENDS)),
    choiceParameter('end', 'subd.param.endEnd', optionsOf('end', PIPE_ENDS)),
    countParameter('capRings', 'subd.param.capRings', END_RINGS, 1, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values) {
    const path = namesOf(values, 'path');
    if (path.length === 0) {
      return null;
    }
    return [
      {
        type: 'pipe',
        path,
        radius: numberOf(values, 'radius'),
        faces: [numberOf(values, 'around'), numberOf(values, 'along')],
        ends: [pipeEndOf(textOf(values, 'start')), pipeEndOf(textOf(values, 'end'))],
        capRings: numberOf(values, 'capRings'),
      },
    ];
  },
};

/** The tool Loft: a surface through sections of curves, in the order of the sections. */
export const LOFT_TOOL: SubdTool = {
  id: 'loft',
  creates: true,
  icon: 'subdLoft',
  needs: [{}],
  preview: true,
  parameters: [
    sectionsParameter('sections', 'subd.param.sections', 'subd.hint.pickSection', CURVE_PICKS, SECTIONS_MIN),
    countParameter('along', 'subd.param.facesAlongSection', FACES_ALONG_CURVE, 1, PRIMITIVE_FACES_MAX),
    countParameter('between', 'subd.param.facesBetween', FACES_ACROSS, 1, PRIMITIVE_FACES_MAX),
    flagParameter('closed', 'subd.param.closedLoft'),
  ],
  build(_selected, values) {
    const sections = sectionsOf(values, 'sections');
    if (sections.length < SECTIONS_MIN || sections.some((section) => section.length === 0)) {
      return null;
    }
    return [
      {
        type: 'loft',
        sections,
        faces: [numberOf(values, 'along'), numberOf(values, 'between')],
        closed: flagOf(values, 'closed'),
      },
    ];
  },
};

/** The tool From Faces: a cage whose surface follows the picked quadrilateral or annular Faces. */
export const FROM_FACES_TOOL: SubdTool = {
  id: 'fromFaces',
  creates: true,
  icon: 'subdFromFaces',
  needs: [{}],
  preview: true,
  parameters: [
    objectsParameter('faces', 'subd.param.modelFaces', 'subd.hint.pickFaces', FACE_PICKS),
    countParameter('first', 'subd.param.facesFirstSide', FACES_PER_FACE_SIDE, 1, PRIMITIVE_FACES_MAX),
    countParameter('second', 'subd.param.facesSecondSide', FACES_PER_FACE_SIDE, 1, PRIMITIVE_FACES_MAX),
  ],
  build(_selected, values) {
    const faces = namesOf(values, 'faces');
    return faces.length === 0
      ? null
      : [{ type: 'fromFaces', faces, counts: [numberOf(values, 'first'), numberOf(values, 'second')] }];
  },
};

/** Every tool that makes a cage from geometry of the model, in the order of the tab. */
export const CURVE_TOOLS: readonly SubdTool[] = [
  EXTRUDE_CURVES_TOOL,
  REVOLVE_TOOL,
  SWEEP_TOOL,
  PIPE_TOOL,
  LOFT_TOOL,
  FROM_FACES_TOOL,
];
