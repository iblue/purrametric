// The tools that change which elements the cage has and how they join: extruding, insetting, cutting loops, bevelling,
// bridging, filling, welding, deleting, dissolving, duplicating, slicing and the like. Each builds the operations of the
// wire from the selected elements and the values of its parameters; whether they fit the cage is the kernel's decision.
import type {
  Revived,
  SubdOp,
  SubdBridgeSide,
  SubdCagePoint,
  SubdEdgeDirection,
  SubdElement,
  SubdExtrudeDirection,
  SubdGrouping,
  SubdHoleFill,
  SubdOffsetSide,
  SubdSliceKeep,
  SubdStitchPosition,
  SubdSubdivideKind,
  SubdWeldTarget,
} from '@purrametric/protocol';

import {
  type BuildContext,
  defaultValues,
  elementsOf,
  flagOf,
  meetsNeed,
  numberOf,
  type Point,
  type SelectedElements,
  type SubdTool,
  textOf,
} from './tool';
import {
  choiceParameter,
  chosenPlane,
  countParameter,
  flagParameter,
  lengthParameter,
  optionsOf,
  planeParameters,
  ratioParameter,
  vectorOf,
  vectorParameters,
} from './tool-parts';

/** The distance a new extrusion or inset starts with, in mm. */
export const DEFAULT_DISTANCE = 5;

/** The ratio a new inset, offset or loop starts with: a quarter of the way, so that the new edges stay clear of both sides. */
export const DEFAULT_RATIO = 0.25;

/** The ratio of the middle of an edge. */
export const MIDDLE_RATIO = 0.5;

/** The most loops, segments or steps a page offers: a cage of a few thousand faces stays editable. */
export const COUNT_MAX = 64;

/** The width of a bevel a new tool starts with, in mm. */
export const DEFAULT_WIDTH = 2;

/** The distance within which Weld by distance joins vertices a new tool starts with, in mm: a tenth of a millimetre. */
export const DEFAULT_WELD_DISTANCE = 0.1;

/** The grid a Fill Hole starts with: faces along the first side. */
export const DEFAULT_GRID_SIDE = 2;

/** The corners of the loop a grid can start at, at most: a loop of at most this many vertices. */
export const LOOP_CORNER_MAX = 256;

const GROUPINGS: readonly Revived<SubdGrouping>[] = ['region', 'perFace'];

/** The grouping a text names; a region if it names none. */
function groupingOf(text: string): Revived<SubdGrouping> {
  return GROUPINGS.find((grouping) => grouping === text) ?? 'region';
}

/** Whether a direction is not the zero vector: a push along no direction is no operation. */
function hasDirection(direction: Point): boolean {
  return direction.some((component) => component !== 0);
}

/**
 * The tool Extrude: the selected faces pushed out with a wall of new faces around them, or, where only edges of the
 * boundary are selected, a strip of quads from them.
 */
export const EXTRUDE_TOOL: SubdTool = {
  id: 'extrude',
  creates: false,
  icon: 'subdExtrude',
  needs: [{ face: { min: 1 } }, { edge: { min: 1 } }],
  preview: true,
  parameters: [
    lengthParameter('distance', 'subd.param.distance', DEFAULT_DISTANCE, 'any'),
    choiceParameter('direction', 'subd.param.direction', optionsOf('direction', ['normal', 'fixed'])),
    ...vectorParameters(
      'direction',
      ['subd.param.directionX', 'subd.param.directionY', 'subd.param.directionZ'],
      [0, 0, 1],
      { visible: (v) => v['direction'] === 'fixed' },
    ),
    choiceParameter('grouping', 'subd.param.grouping', optionsOf('grouping', GROUPINGS)),
  ],
  build(selected, values) {
    const distance = numberOf(values, 'distance');
    const fixed = textOf(values, 'direction') === 'fixed';
    const direction = vectorOf(values, 'direction');
    if (fixed && !hasDirection(direction)) {
      return null;
    }
    if (selected.face.length > 0) {
      const along: Revived<SubdExtrudeDirection> = fixed ? { type: 'fixed', direction } : { type: 'normal' };
      return [
        {
          type: 'extrudeFaces',
          faces: selected.face,
          grouping: groupingOf(textOf(values, 'grouping')),
          direction: along,
          distance,
        },
      ];
    }
    const along: Revived<SubdEdgeDirection> = fixed ? { type: 'fixed', direction } : { type: 'outward' };
    return selected.edge.length === 0
      ? null
      : [{ type: 'extrudeEdges', edges: selected.edge, direction: along, distance }];
  },
};

/**
 * The extrusion by no distance that an Alt drag of the manipulator begins with: the selected faces, or boundary edges,
 * are extruded in place, so that the copies of their boundary exist for the motion that follows. None if nothing selected
 * can be extruded.
 */
export function extrudeInPlace(selected: SelectedElements, context: BuildContext): readonly Revived<SubdOp>[] | null {
  if (!meetsNeed(EXTRUDE_TOOL.needs, selected)) {
    return null;
  }
  return EXTRUDE_TOOL.build(selected, { ...defaultValues(EXTRUDE_TOOL), distance: 0 }, context);
}

/** The tool Inset: a ring of faces inside the selected faces. */
export const INSET_TOOL: SubdTool = {
  id: 'inset',
  creates: false,
  icon: 'subdInset',
  needs: [{ face: { min: 1 } }],
  preview: true,
  parameters: [
    choiceParameter('amount', 'subd.param.amount', optionsOf('amount', ['distance', 'ratio'])),
    lengthParameter('distance', 'subd.param.distance', DEFAULT_DISTANCE, 'positive', {
      visible: (v) => v['amount'] === 'distance',
    }),
    ratioParameter('ratio', 'subd.param.ratio', DEFAULT_RATIO, 'fraction', { visible: (v) => v['amount'] === 'ratio' }),
    choiceParameter('grouping', 'subd.param.grouping', optionsOf('grouping', GROUPINGS)),
  ],
  build(selected, values) {
    const byRatio = textOf(values, 'amount') === 'ratio';
    return [
      {
        type: 'inset',
        faces: selected.face,
        grouping: groupingOf(textOf(values, 'grouping')),
        amount: byRatio
          ? { type: 'ratio', value: numberOf(values, 'ratio') }
          : { type: 'distance', value: numberOf(values, 'distance') },
      },
    ];
  },
};

/** The tool Insert Loop: new edge loops across the ring of edges the picked edge names. */
export const INSERT_LOOP_TOOL: SubdTool = {
  id: 'insertLoop',
  creates: false,
  icon: 'subdInsertLoop',
  needs: [{ edge: { min: 1, max: 1 } }],
  preview: true,
  parameters: [
    countParameter('count', 'subd.param.loops', 1, 1, COUNT_MAX),
    choiceParameter('spacing', 'subd.param.spacing', optionsOf('spacing', ['equal', 'around'])),
    ratioParameter('ratio', 'subd.param.position', MIDDLE_RATIO, 'share', {
      visible: (v) => v['spacing'] === 'around',
    }),
  ],
  build(selected, values) {
    const [edge] = selected.edge;
    if (edge === undefined) {
      return null;
    }
    const spacing =
      textOf(values, 'spacing') === 'around'
        ? ({ type: 'around', ratio: numberOf(values, 'ratio') } as const)
        : ({ type: 'equal' } as const);
    return [{ type: 'insertLoop', edge, count: numberOf(values, 'count'), spacing }];
  },
};

/** The tool Offset Edges: new edges beside the selected edges. */
export const OFFSET_EDGES_TOOL: SubdTool = {
  id: 'offsetEdges',
  creates: false,
  icon: 'subdOffsetEdges',
  needs: [{ edge: { min: 1 } }],
  preview: true,
  parameters: [
    ratioParameter('ratio', 'subd.param.ratio', DEFAULT_RATIO, 'fraction'),
    choiceParameter('side', 'subd.param.side', optionsOf('side', ['both', 'selected'])),
  ],
  build(selected, values) {
    const selectedFaces = textOf(values, 'side') === 'selected';
    if (selectedFaces && selected.face.length === 0) {
      return null;
    }
    const side: Revived<SubdOffsetSide> = selectedFaces ? { type: 'faces', faces: selected.face } : { type: 'both' };
    return [{ type: 'offsetEdges', edges: selected.edge, ratio: numberOf(values, 'ratio'), side }];
  },
};

/** The ratio on the edge at which a new point of an Insert Point lies. */
const POINT_RATIO_ID = 'ratio';

/**
 * The tool Insert Point: an edge between two points on the boundary of one face, each a selected vertex or a point on a
 * selected edge at a ratio. The vertices come first, then the edges, each in the order they were selected.
 */
export const INSERT_POINT_TOOL: SubdTool = {
  id: 'insertPoint',
  creates: false,
  icon: 'subdInsertPoint',
  needs: [
    { vertex: { min: 2, max: 2 } },
    { edge: { min: 2, max: 2 } },
    { vertex: { min: 1, max: 1 }, edge: { min: 1, max: 1 } },
  ],
  preview: true,
  parameters: [ratioParameter(POINT_RATIO_ID, 'subd.param.position', MIDDLE_RATIO, 'share')],
  build(selected, values) {
    const ratio = numberOf(values, POINT_RATIO_ID);
    const points: Revived<SubdCagePoint>[] = [
      ...selected.vertex.map((vertex): Revived<SubdCagePoint> => ({ type: 'vertex', vertex })),
      ...selected.edge.map((edge): Revived<SubdCagePoint> => ({ type: 'onEdge', edge, ratio })),
    ];
    return points.length === 2 ? [{ type: 'insertPoint', points }] : null;
  },
};

/** The tool Subdivide: the selected faces split as one refinement step splits them. */
export const SUBDIVIDE_TOOL: SubdTool = {
  id: 'subdivide',
  creates: false,
  icon: 'subdSubdivide',
  needs: [{ face: { min: 1 } }],
  preview: true,
  parameters: [choiceParameter('kind', 'subd.param.kind', optionsOf('subdivide', ['simple', 'exact']))],
  build(selected, values) {
    const kind: Revived<SubdSubdivideKind> = textOf(values, 'kind') === 'exact' ? 'exact' : 'simple';
    return [{ type: 'subdivide', faces: selected.face, kind }];
  },
};

/** The tool Bevel: the selected edges replaced by a strip of faces. */
export const BEVEL_TOOL: SubdTool = {
  id: 'bevel',
  creates: false,
  icon: 'subdBevel',
  needs: [{ edge: { min: 1 } }],
  preview: true,
  parameters: [
    lengthParameter('width', 'subd.param.width', DEFAULT_WIDTH),
    countParameter('segments', 'subd.param.segments', 1, 1, COUNT_MAX),
  ],
  build: (selected, values) => [
    { type: 'bevel', edges: selected.edge, width: numberOf(values, 'width'), segments: numberOf(values, 'segments') },
  ],
};

/** The sides of a bridge a text names. */
function bridgeSide(chain: boolean, elements: readonly Revived<SubdElement>[]): Revived<SubdBridgeSide> {
  return chain ? { type: 'chain', vertices: elements } : { type: 'faces', faces: elements };
}

/**
 * The tool Bridge: faces between two boundary chains or two sets of faces. Which elements are the first side and which
 * the second the selection cannot tell, so a button of the page takes the selection as the one side and then as the
 * other.
 */
export const BRIDGE_TOOL: SubdTool = {
  id: 'bridge',
  creates: false,
  icon: 'subdBridge',
  needs: [{}],
  preview: true,
  parameters: [
    choiceParameter('sides', 'subd.param.sides', optionsOf('sides', ['faces', 'chains'])),
    {
      kind: 'elements',
      id: 'firstFaces',
      label: 'subd.param.firstSide',
      elements: 'face',
      hint: 'subd.hint.takeFaces',
      visible: (v) => v['sides'] === 'faces',
    },
    {
      kind: 'elements',
      id: 'secondFaces',
      label: 'subd.param.secondSide',
      elements: 'face',
      hint: 'subd.hint.takeFaces',
      visible: (v) => v['sides'] === 'faces',
    },
    {
      kind: 'elements',
      id: 'firstChain',
      label: 'subd.param.firstSide',
      elements: 'vertex',
      hint: 'subd.hint.takeChain',
      visible: (v) => v['sides'] === 'chains',
    },
    {
      kind: 'elements',
      id: 'secondChain',
      label: 'subd.param.secondSide',
      elements: 'vertex',
      hint: 'subd.hint.takeChain',
      visible: (v) => v['sides'] === 'chains',
    },
    countParameter('segments', 'subd.param.segments', 1, 1, COUNT_MAX),
    countParameter('twist', 'subd.param.twist', 0, 0, COUNT_MAX),
    flagParameter('twistBack', 'subd.param.twistBack'),
  ],
  build(_selected, values) {
    const chains = textOf(values, 'sides') === 'chains';
    const first = elementsOf(values, chains ? 'firstChain' : 'firstFaces');
    const second = elementsOf(values, chains ? 'secondChain' : 'secondFaces');
    if (first.length === 0 || second.length === 0) {
      return null;
    }
    const twist = numberOf(values, 'twist');
    return [
      {
        type: 'bridge',
        first: bridgeSide(chains, first),
        second: bridgeSide(chains, second),
        segments: numberOf(values, 'segments'),
        twist: flagOf(values, 'twistBack') ? -twist : twist,
      },
    ];
  },
};

/** The tool Fill Hole: faces that close the boundary loop the selected edge lies on. */
export const FILL_HOLE_TOOL: SubdTool = {
  id: 'fillHole',
  creates: false,
  icon: 'subdFillHole',
  needs: [{ edge: { min: 1, max: 1 } }],
  preview: true,
  parameters: [
    choiceParameter('fill', 'subd.param.fill', optionsOf('fill', ['face', 'fan', 'grid'])),
    countParameter('gridSide', 'subd.param.gridSide', DEFAULT_GRID_SIDE, 1, COUNT_MAX, {
      visible: (v) => v['fill'] === 'grid',
    }),
    countParameter('corner', 'subd.param.corner', 0, 0, LOOP_CORNER_MAX, { visible: (v) => v['fill'] === 'grid' }),
  ],
  build(selected, values) {
    const [edge] = selected.edge;
    if (edge === undefined) {
      return null;
    }
    const kind = textOf(values, 'fill');
    const fill: Revived<SubdHoleFill> =
      kind === 'grid'
        ? { type: 'grid', a: numberOf(values, 'gridSide'), corner: numberOf(values, 'corner') }
        : { type: kind === 'fan' ? 'fan' : 'face' };
    return [{ type: 'fillHole', edge, fill }];
  },
};

/** The tool Weld: the selected vertices become one. */
export const WELD_TOOL: SubdTool = {
  id: 'weld',
  creates: false,
  icon: 'subdWeld',
  needs: [{ vertex: { min: 2 } }],
  preview: true,
  parameters: [choiceParameter('target', 'subd.param.target', optionsOf('weld', ['centre', 'first', 'last']))],
  build(selected, values) {
    const text = textOf(values, 'target');
    const target: Revived<SubdWeldTarget> = text === 'first' ? 'first' : text === 'last' ? 'last' : 'centre';
    return [{ type: 'weld', vertices: selected.vertex, target }];
  },
};

/** The tool Weld by distance: the selected vertices that lie closer than a distance become one, group by group. */
export const WELD_BY_DISTANCE_TOOL: SubdTool = {
  id: 'weldByDistance',
  creates: false,
  icon: 'subdWeldByDistance',
  needs: [{ vertex: { min: 2 } }],
  preview: true,
  parameters: [lengthParameter('distance', 'subd.param.distance', DEFAULT_WELD_DISTANCE)],
  build: (selected, values) => [
    { type: 'weldByDistance', vertices: selected.vertex, distance: numberOf(values, 'distance') },
  ],
};

/** The tool Stitch: two boundary chains become one, their vertices paired in order. */
export const STITCH_TOOL: SubdTool = {
  id: 'stitch',
  creates: false,
  icon: 'subdStitch',
  needs: [{}],
  preview: true,
  parameters: [
    {
      kind: 'elements',
      id: 'first',
      label: 'subd.param.firstChain',
      elements: 'vertex',
      hint: 'subd.hint.takeChain',
    },
    {
      kind: 'elements',
      id: 'second',
      label: 'subd.param.secondChain',
      elements: 'vertex',
      hint: 'subd.hint.takeChain',
    },
    choiceParameter('position', 'subd.param.target', optionsOf('stitch', ['middle', 'first', 'second'])),
  ],
  build(_selected, values) {
    const first = elementsOf(values, 'first');
    const second = elementsOf(values, 'second');
    if (first.length === 0 || second.length === 0) {
      return null;
    }
    const text = textOf(values, 'position');
    const position: Revived<SubdStitchPosition> = text === 'first' ? 'first' : text === 'second' ? 'second' : 'middle';
    return [{ type: 'stitch', first, second, position }];
  },
};

/** The tool Unweld: the selected inner edges are cut open into two boundary edges each. */
export const UNWELD_TOOL: SubdTool = {
  id: 'unweld',
  creates: false,
  icon: 'subdUnweld',
  needs: [{ edge: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'unweld', edges: selected.edge }],
};

/** Every selected element, of any kind, in the order of its kind. */
function allSelected(selected: SelectedElements): readonly Revived<SubdElement>[] {
  return [...selected.face, ...selected.edge, ...selected.vertex];
}

/** The tool Delete: the selected faces, and the faces around the selected edges and vertices, are removed. */
export const DELETE_TOOL: SubdTool = {
  id: 'delete',
  creates: false,
  icon: 'subdDelete',
  needs: [{ face: { min: 1 } }, { edge: { min: 1 } }, { vertex: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'delete', elements: allSelected(selected) }],
};

/** The tool Dissolve: the selected edges and vertices are removed and the faces around them joined. */
export const DISSOLVE_TOOL: SubdTool = {
  id: 'dissolve',
  creates: false,
  icon: 'subdDissolve',
  needs: [{ edge: { min: 1 } }, { vertex: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'dissolve', edges: selected.edge, vertices: selected.vertex }],
};

/** The tool Collapse: the selected edges shrink to their middle. */
export const COLLAPSE_TOOL: SubdTool = {
  id: 'collapse',
  creates: false,
  icon: 'subdCollapse',
  needs: [{ edge: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'collapse', edges: selected.edge }],
};

/** The tool Spin Edge: the selected edge between two faces is turned to the next pair of vertices. */
export const SPIN_EDGE_TOOL: SubdTool = {
  id: 'spinEdge',
  creates: false,
  icon: 'subdSpinEdge',
  needs: [{ edge: { min: 1, max: 1 } }],
  preview: false,
  parameters: [],
  build(selected) {
    const [edge] = selected.edge;
    return edge === undefined ? null : [{ type: 'spinEdge', edge }];
  },
};

/** The tool Duplicate: a copy of the selected faces as a new component, moved by an offset. */
export const DUPLICATE_TOOL: SubdTool = {
  id: 'duplicate',
  creates: false,
  icon: 'subdDuplicate',
  needs: [{ face: { min: 1 } }],
  preview: true,
  parameters: vectorParameters(
    'offset',
    ['subd.param.offsetX', 'subd.param.offsetY', 'subd.param.offsetZ'],
    [DEFAULT_DISTANCE, 0, 0],
  ),
  build: (selected, values) => [
    { type: 'duplicate', faces: selected.face, motion: { type: 'translation', offset: vectorOf(values, 'offset') } },
  ],
};

/** The tool Detach: the selected faces become a component of their own. */
export const DETACH_TOOL: SubdTool = {
  id: 'detach',
  creates: false,
  icon: 'subdDetach',
  needs: [{ face: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'detach', faces: selected.face }],
};

/** The tool Flip: the orientation of the components of the selected faces is reversed. */
export const FLIP_TOOL: SubdTool = {
  id: 'flip',
  creates: false,
  icon: 'flip',
  needs: [{ face: { min: 1 } }],
  preview: false,
  parameters: [],
  build: (selected) => [{ type: 'flip', faces: selected.face }],
};

/** The sides of a plane a Slice keeps. */
const SLICE_KEEPS: readonly Revived<SubdSliceKeep>[] = ['both', 'front', 'back'];

/** The tool Slice: every face a plane crosses is cut along it; one side is optionally deleted. */
export const SLICE_TOOL: SubdTool = {
  id: 'slice',
  creates: false,
  icon: 'subdSlice',
  needs: [{}],
  preview: true,
  parameters: [...planeParameters(), choiceParameter('keep', 'subd.param.keep', optionsOf('keep', SLICE_KEEPS))],
  build(_selected, values, context) {
    const plane = chosenPlane(values, context);
    const keep = SLICE_KEEPS.find((side) => side === textOf(values, 'keep')) ?? 'both';
    return plane === null ? null : [{ type: 'slice', plane, keep }];
  },
};
