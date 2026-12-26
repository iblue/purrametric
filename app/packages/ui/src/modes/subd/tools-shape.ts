// The tools that change where the vertices of the cage lie: Transform (which the manipulator in the view drives),
// Slide, Smooth, Flatten, Straighten, Circularize, Set Position and Mirror. Each builds the operations of the wire from
// the selected elements and the values of its parameters; the kernel moves the vertices, the UI only chooses the motion.
import type {
  Revived,
  SubdCoordinate,
  SubdElement,
  SubdMotion,
  SubdMoved,
  SubdSoftSelection,
  SubdSpace,
} from '@purrametric/protocol';

import type { MessageKey } from '../../i18n/i18n';
import { type Frame, AXIS_DIRECTIONS, WORLD_AXES } from './frames';
import { type Point, type SelectedElements, type SubdTool, flagOf, numberOf, textOf } from './tool';
import { extrudeInPlace } from './tools-topology';
import {
  angleParameter,
  choiceParameter,
  chosenPlane,
  countParameter,
  factorParameter,
  flagParameter,
  hiddenVector,
  lengthParameter,
  optionsOf,
  PLANE_OPTIONS,
  planeParameters,
  ratioParameter,
  vectorOf,
  vectorParameters,
} from './tool-parts';

/** The ratio of the way a vertex moves toward the average of its neighbours per step: half. */
export const DEFAULT_STRENGTH = 0.5;

/** The most steps of a Smooth a page offers. */
export const SMOOTH_STEPS_MAX = 32;

/** The reach of a soft selection a page starts with: ten millimetres along the edges of the cage. */
export const DEFAULT_REACH = 10;

/** The rings of a soft selection a page starts with: two. */
export const DEFAULT_RINGS = 2;

/** The most rings of a soft selection a page offers. */
export const RINGS_MAX = 16;

/** The ratio of an edge a Slide starts with: a quarter. */
export const DEFAULT_SLIDE = 0.25;

const IDENTITY_FRAME: readonly [Point, Point, Point] = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

/**
 * The spaces of the manipulator: the axes of the world, of the view, of the selection (the frame the kernel reports for
 * it) and of the normal (each vertex in the frame of its own surface point).
 */
export const SPACES = ['world', 'view', 'selection', 'normal'] as const;

/** How the reach of a soft selection is given: as a length along the edges of the cage, or as a number of rings of edges. */
export const REACHES = ['length', 'rings'] as const;

/** How the influence of a soft selection falls off from the selection to its reach, as the kernel names it. */
export const FALLOFFS = ['smooth', 'linear', 'bulge'] as const;

/**
 * The space the kernel is asked to read the motion in: the world for every space with one set of axes for the whole
 * selection (the UI turns the amount into world vectors with them), the normal for the space whose axes differ per
 * vertex (the amount is in coordinates).
 */
function spaceOf(values: Parameters<SubdTool['build']>[1]): Revived<SubdSpace> {
  return textOf(values, 'space') === 'normal' ? 'normal' : 'world';
}

/** The elements a Transform moves: every selected element; the kernel moves the vertices of each. */
function movedElements(selected: SelectedElements): readonly Revived<SubdElement>[] {
  return [...selected.vertex, ...selected.edge, ...selected.face];
}

/** Whether a vector is not the zero vector. */
function nonZero(v: Point): boolean {
  return v.some((component) => component !== 0);
}

/** The soft selection the values describe, or none if it is off. */
export function softOf(values: Parameters<SubdTool['build']>[1]): Revived<SubdSoftSelection> | null {
  if (!flagOf(values, 'soft')) {
    return null;
  }
  const falloff = textOf(values, 'falloff');
  return {
    reach:
      textOf(values, 'reach') === 'rings'
        ? { type: 'rings', count: numberOf(values, 'rings') }
        : { type: 'length', value: numberOf(values, 'reachLength') },
    falloff: FALLOFFS.find((candidate) => candidate === falloff) ?? 'smooth',
  };
}

/** The axis the values choose for a rotation: an axis of the world, or the one a drag of the manipulator set. */
function turnAxis(values: Parameters<SubdTool['build']>[1]): Point {
  const about = textOf(values, 'about');
  const named = WORLD_AXES.find((axis) => axis === about);
  return named === undefined ? vectorOf(values, 'axis') : AXIS_DIRECTIONS[named];
}

/**
 * The tool Transform: the selected elements moved, turned and scaled by the motion the values hold, as the
 * manipulator in the view sets them while it is dragged and as they are typed. The motions are applied in the order
 * move, turn, scale; a motion of no amount is left out. The pivot is the centre of the selection, or where the manipulator
 * stood when it was dragged. With `extrude` the selected faces or boundary edges are extruded in place first, in the same
 * step, and the motion moves what the extrusion made.
 */
export const TRANSFORM_TOOL: SubdTool = {
  id: 'transform',
  creates: false,
  icon: 'transform',
  needs: [{ vertex: { min: 1 } }, { edge: { min: 1 } }, { face: { min: 1 } }],
  preview: true,
  parameters: [
    choiceParameter('space', 'subd.param.space', optionsOf('space', SPACES)),
    flagParameter('extrude', 'subd.param.extrudeFirst'),
    ...vectorParameters('move', ['subd.param.moveX', 'subd.param.moveY', 'subd.param.moveZ'], [0, 0, 0]),
    choiceParameter('about', 'subd.param.about', optionsOf('about', ['x', 'y', 'z', 'drag']), 'z'),
    angleParameter('turn', 'subd.param.turn', 0, 'any'),
    ...hiddenVector('axis', [0, 0, 1]),
    factorParameter('scaleX', 'subd.param.scaleX', 1),
    factorParameter('scaleY', 'subd.param.scaleY', 1),
    factorParameter('scaleZ', 'subd.param.scaleZ', 1),
    ...hiddenVector('pivot', [0, 0, 0]),
    { kind: 'hidden', id: 'pivotSet', default: 0 },
    ...hiddenVector('frameX', IDENTITY_FRAME[0]),
    ...hiddenVector('frameY', IDENTITY_FRAME[1]),
    ...hiddenVector('frameZ', IDENTITY_FRAME[2]),
    flagParameter('soft', 'subd.param.soft'),
    choiceParameter('reach', 'subd.param.reach', optionsOf('reach', REACHES), 'length', {
      visible: (v) => v['soft'] === true,
    }),
    lengthParameter('reachLength', 'subd.param.reachLength', DEFAULT_REACH, 'positive', {
      visible: (v) => v['soft'] === true && v['reach'] === 'length',
    }),
    countParameter('rings', 'subd.param.rings', DEFAULT_RINGS, 1, RINGS_MAX, {
      visible: (v) => v['soft'] === true && v['reach'] === 'rings',
    }),
    choiceParameter('falloff', 'subd.param.falloff', optionsOf('falloff', FALLOFFS), 'smooth', {
      visible: (v) => v['soft'] === true,
    }),
  ],
  build(selected, values, context) {
    const extrude = flagOf(values, 'extrude');
    const leading = extrude ? extrudeInPlace(selected, context) : [];
    if (leading === null) {
      return null;
    }
    // After an extrusion the elements are those it left selected, which exist only once it has run.
    const elements: Revived<SubdMoved> = extrude
      ? { type: 'left' }
      : { type: 'elements', elements: movedElements(selected) };
    const space = spaceOf(values);
    const soft = softOf(values);
    const pivot = numberOf(values, 'pivotSet') === 0 ? context.pivot : vectorOf(values, 'pivot');
    const motions: Revived<SubdMotion>[] = [];
    const offset = vectorOf(values, 'move');
    if (nonZero(offset)) {
      motions.push({ type: 'translation', offset });
    }
    const angle = numberOf(values, 'turn');
    const axis = turnAxis(values);
    if (angle !== 0 && pivot !== null && nonZero(axis)) {
      motions.push({ type: 'rotation', pivot, axis, angle });
    }
    const factors: Point = [numberOf(values, 'scaleX'), numberOf(values, 'scaleY'), numberOf(values, 'scaleZ')];
    if (factors.some((factor) => factor !== 1) && pivot !== null) {
      const frame: Frame = {
        origin: pivot,
        x: vectorOf(values, 'frameX'),
        y: vectorOf(values, 'frameY'),
        z: vectorOf(values, 'frameZ'),
      };
      motions.push({ type: 'scaling', frame, factors });
    }
    return motions.length === 0
      ? null
      : [...leading, ...motions.map((motion) => ({ type: 'transform' as const, elements, motion, soft, space }))];
  },
};

/**
 * The tool Slide: the selected vertices move along the edges beside them. A chain of selected vertices slides along the
 * edges that cross it; one vertex with one selected edge slides along that edge. The order of the chain is the order
 * the vertices were selected in.
 */
export const SLIDE_TOOL: SubdTool = {
  id: 'slide',
  creates: false,
  icon: 'subdSlide',
  needs: [{ vertex: { min: 2 } }, { vertex: { min: 1, max: 1 }, edge: { min: 1, max: 1 } }],
  preview: true,
  parameters: [ratioParameter('ratio', 'subd.param.ratio', DEFAULT_SLIDE, 'any')],
  build(selected, values) {
    const ratio = numberOf(values, 'ratio');
    const [vertex] = selected.vertex;
    const [edge] = selected.edge;
    if (selected.vertex.length === 1 && vertex !== undefined && edge !== undefined) {
      return [{ type: 'slide', target: { type: 'vertex', vertex, edge }, ratio }];
    }
    return selected.vertex.length < 2
      ? null
      : [{ type: 'slide', target: { type: 'chain', vertices: selected.vertex }, ratio }];
  },
};

/** The tool Smooth: the selected vertices move toward the average of their neighbours. */
export const SMOOTH_TOOL: SubdTool = {
  id: 'smooth',
  creates: false,
  icon: 'subdSmooth',
  needs: [{ vertex: { min: 1 } }],
  preview: true,
  parameters: [
    ratioParameter('strength', 'subd.param.strength', DEFAULT_STRENGTH, 'share'),
    countParameter('steps', 'subd.param.steps', 1, 1, SMOOTH_STEPS_MAX),
  ],
  build: (selected, values) => [
    {
      type: 'smooth',
      vertices: selected.vertex,
      strength: numberOf(values, 'strength'),
      steps: numberOf(values, 'steps'),
    },
  ],
};

/** The fit: the plane or the line through the best fit of the vertices, which the kernel finds. */
const FIT = 'fit';

/** The tool Flatten: the selected vertices are projected onto a plane. */
export const FLATTEN_TOOL: SubdTool = {
  id: 'flatten',
  creates: false,
  icon: 'subdFlatten',
  needs: [{ vertex: { min: 1 } }],
  preview: true,
  parameters: [
    choiceParameter('plane', 'subd.param.plane', [{ value: FIT, label: 'subd.option.flatten.fit' }, ...PLANE_OPTIONS]),
    ...planeParameters({ visible: (v) => v['plane'] !== FIT }).slice(1),
  ],
  build(selected, values, context) {
    if (textOf(values, 'plane') === FIT) {
      return [{ type: 'flatten', vertices: selected.vertex, plane: null }];
    }
    const plane = chosenPlane(values, context);
    return plane === null ? null : [{ type: 'flatten', vertices: selected.vertex, plane }];
  },
};

/** The tool Straighten: the selected vertices are projected onto a line. */
export const STRAIGHTEN_TOOL: SubdTool = {
  id: 'straighten',
  creates: false,
  icon: 'subdStraighten',
  needs: [{ vertex: { min: 2 } }],
  preview: true,
  parameters: [
    choiceParameter('line', 'subd.param.line', [
      { value: FIT, label: 'subd.option.straighten.fit' },
      { value: 'x', label: 'axis.x' },
      { value: 'y', label: 'axis.y' },
      { value: 'z', label: 'axis.z' },
    ]),
  ],
  build(selected, values) {
    const named = WORLD_AXES.find((axis) => axis === textOf(values, 'line'));
    const line = named === undefined ? null : { origin: [0, 0, 0] as const, direction: AXIS_DIRECTIONS[named] };
    return [{ type: 'straighten', vertices: selected.vertex, line }];
  },
};

/** The fewest vertices of a loop a circle is fitted to. */
export const CIRCLE_VERTICES_MIN = 3;

/** The tool Circularize: the vertices of a loop are placed on their best-fit circle at equal angles, in the order selected. */
export const CIRCULARIZE_TOOL: SubdTool = {
  id: 'circularize',
  creates: false,
  icon: 'subdCircularize',
  needs: [{ vertex: { min: CIRCLE_VERTICES_MIN } }],
  preview: true,
  parameters: [
    flagParameter('fixedRadius', 'subd.param.fixedRadius'),
    lengthParameter('radius', 'subd.param.radius', DEFAULT_REACH, 'positive', {
      visible: (v) => v['fixedRadius'] === true,
    }),
  ],
  build: (selected, values) => [
    {
      type: 'circularize',
      loopVertices: selected.vertex,
      radius: flagOf(values, 'fixedRadius') ? numberOf(values, 'radius') : null,
    },
  ],
};

/** What Set Position does with one coordinate. */
const COORDINATE_CHOICES = ['keep', 'value', 'mean'] as const;

/** The coordinate the values describe for the axis `axis`: none keeps it. */
function coordinateOf(values: Parameters<SubdTool['build']>[1], axis: string): Revived<SubdCoordinate> | null {
  const choice = COORDINATE_CHOICES.find((candidate) => candidate === textOf(values, `set${axis}`)) ?? 'keep';
  switch (choice) {
    case 'keep':
      return null;
    case 'mean':
      return { type: 'mean' };
    case 'value':
      return { type: 'value', value: numberOf(values, `value${axis}`) };
  }
}

/** The two parameters of one coordinate of Set Position: what is done with it, and the value it is set to. */
function coordinateParameters(axis: 'X' | 'Y' | 'Z', setLabel: MessageKey, valueLabel: MessageKey) {
  return [
    choiceParameter(`set${axis}`, setLabel, optionsOf('coordinate', COORDINATE_CHOICES)),
    lengthParameter(`value${axis}`, valueLabel, 0, 'any', { visible: (v) => v[`set${axis}`] === 'value' }),
  ];
}

/** The tool Set Position: chosen coordinates of the selected vertices are set to a value or to their mean. */
export const SET_POSITION_TOOL: SubdTool = {
  id: 'setPosition',
  creates: false,
  icon: 'subdSetPosition',
  needs: [{ vertex: { min: 1 } }],
  preview: true,
  parameters: [
    ...coordinateParameters('X', 'subd.param.setX', 'subd.param.valueX'),
    ...coordinateParameters('Y', 'subd.param.setY', 'subd.param.valueY'),
    ...coordinateParameters('Z', 'subd.param.setZ', 'subd.param.valueZ'),
  ],
  build(selected, values) {
    const coordinates: [
      Revived<SubdCoordinate> | null,
      Revived<SubdCoordinate> | null,
      Revived<SubdCoordinate> | null,
    ] = [coordinateOf(values, 'X'), coordinateOf(values, 'Y'), coordinateOf(values, 'Z')];
    return coordinates.every((coordinate) => coordinate === null)
      ? null
      : [{ type: 'setPosition', vertices: selected.vertex, coordinates }];
  },
};

/** The tool Mirror: the components of the selected faces are reflected at a plane, in place. */
export const MIRROR_TOOL: SubdTool = {
  id: 'mirror',
  creates: false,
  icon: 'mirror',
  needs: [{ face: { min: 1 } }],
  preview: true,
  parameters: planeParameters(),
  build(selected, values, context) {
    const plane = chosenPlane(values, context);
    return plane === null ? null : [{ type: 'mirror', faces: selected.face, plane }];
  },
};
