import type { LoftConnectorsView, LoftConnectorView, OutlinePointView, Revived } from '@purrametric/protocol';
import type { Mode } from '@purrametric/store';
import type { ScreenPoint, Viewer } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import {
  knobAt,
  movedConnections,
  pageConnectors,
  paintConnector,
  sameKnob,
  shownConnectors,
  slidTo,
} from './loft-connectors';
import { KNOB_HIT_PX } from './parameter-marks';

/** The view from above, one pixel per millimetre: the world's x to the right, its y up the screen. */
const TOP_VIEW: Pick<Viewer, 'project'> = {
  project(point) {
    const [x, y] = point;
    return { x, y: 0 - y };
  },
};

/** The entities of the square [0, 100]², its lines from the lower one counterclockwise. */
const LINES = [11, 12, 13, 14] as const;

/** The outline of the square [0, 100]² at the height `z`: each line from its start to its end. */
function squareOutline(z: number): Revived<OutlinePointView>[] {
  const corners = [
    [0, 0],
    [100, 0],
    [100, 100],
    [0, 100],
  ] as const;
  return LINES.flatMap((entity, i) => {
    const [a, b] = [corners[i], corners[(i + 1) % 4]];
    return a === undefined || b === undefined
      ? []
      : [
          { entity, at: 0, position: [a[0], a[1], z] as const },
          { entity, at: 1, position: [b[0], b[1], z] as const },
        ];
  });
}

/** The outline of the circle of radius 100 about the origin, entity 20, in `samples` chords once around. */
function circleOutline(samples: number): Revived<OutlinePointView>[] {
  return Array.from({ length: samples + 1 }, (_, i) => {
    const angle = (2 * Math.PI * i) / samples;
    return { entity: 20, at: i / samples, position: [100 * Math.cos(angle), 100 * Math.sin(angle), 0] as const };
  });
}

/** Where the pointer is outside the circle of `circleOutline` in the direction of `degrees`. */
function toward(degrees: number): ScreenPoint {
  const angle = (degrees * Math.PI) / 180;
  return { x: 120 * Math.cos(angle), y: -120 * Math.sin(angle) };
}

/** A connector through the corner `corner` of the square below and the corner `above` of the one 100 above. */
function connector(corner: number, above: number, connection: number | null): Revived<LoftConnectorView> {
  const below = squareOutline(0)[2 * corner];
  const up = squareOutline(100)[2 * above];
  if (below === undefined || up === undefined) {
    throw new Error('a corner of the square');
  }
  return { points: [below, up], connection };
}

describe('slidTo', () => {
  it('slides along an entity at the fraction interpolated between its samples', () => {
    const slid = slidTo(TOP_VIEW, squareOutline(0), { x: 40, y: -3 });
    expect(slid?.point).toEqual({ entity: 11, at: 0.4 });
    expect(slid?.screen).toEqual({ x: 40, y: 0 });
  });

  it('snaps to a corner, an end of an entity, within the reach of a knob', () => {
    const near = slidTo(TOP_VIEW, squareOutline(0), { x: 100 - KNOB_HIT_PX / 2, y: -1 });
    expect(near?.point).toEqual({ entity: 11, at: 1 });
    expect(near?.screen).toEqual({ x: 100, y: 0 });
    const far = slidTo(TOP_VIEW, squareOutline(0), { x: 100 - KNOB_HIT_PX - 1, y: 0 });
    expect(far?.point.entity).toBe(11);
    expect(far?.point.at).toBeCloseTo((100 - KNOB_HIT_PX - 1) / 100);
  });

  it('knows no corner on a ring and slides past where its curve begins', () => {
    const outline = circleOutline(8);
    // Halfway along the first chord, from 0° to 45°.
    expect(slidTo(TOP_VIEW, outline, toward(22.5))?.point.at).toBeCloseTo(1 / 16);
    // At the start of the curve: the first sample wins over the last at the same place.
    expect(slidTo(TOP_VIEW, outline, { x: 120, y: 0 })?.point).toEqual({ entity: 20, at: 0 });
    // Halfway along the last chord, from 315° to 360°.
    expect(slidTo(TOP_VIEW, outline, toward(-22.5))?.point.at).toBeCloseTo(15 / 16);
  });

  it('gives no point for an outline behind the camera', () => {
    expect(slidTo({ project: () => null }, squareOutline(0), { x: 0, y: 0 })).toBeNull();
  });
});

describe('shownConnectors', () => {
  const free = [connector(0, 0, null), connector(1, 1, null), connector(2, 2, null)];

  it('are all with all asked for', () => {
    expect(shownConnectors(free, true)).toEqual([0, 1, 2]);
  });

  it('are those of the connections, or the first without any', () => {
    expect(shownConnectors(free, false)).toEqual([0]);
    expect(shownConnectors([free[0] ?? connector(0, 0, null), connector(1, 2, 0)], false)).toEqual([1]);
    expect(shownConnectors([], false)).toEqual([]);
  });
});

describe('knobAt', () => {
  const connectors = [connector(0, 0, null), connector(1, 2, 0)];

  it('finds the knob of a shown connector under the pointer, with its section', () => {
    // The knob of connector 1 above, at the corner (100, 100, 100).
    expect(knobAt(TOP_VIEW, connectors, [0, 1], { x: 100, y: -100 })).toEqual({ connector: 1, section: 1 });
    expect(knobAt(TOP_VIEW, connectors, [0, 1], { x: 1, y: -1 })).toEqual({ connector: 0, section: 0 });
    expect(knobAt(TOP_VIEW, connectors, [1], { x: 1, y: -1 })).toBeNull();
    expect(knobAt(TOP_VIEW, connectors, [0, 1], { x: 50, y: -50 })).toBeNull();
  });

  it('tells knobs apart by connector and section', () => {
    expect(sameKnob({ connector: 1, section: 0 }, { connector: 1, section: 0 })).toBe(true);
    expect(sameKnob({ connector: 1, section: 0 }, { connector: 1, section: 1 })).toBe(false);
    expect(sameKnob(null, null)).toBe(true);
    expect(sameKnob(null, { connector: 0, section: 0 })).toBe(false);
  });
});

describe('movedConnections', () => {
  const kept = {
    points: [
      { entity: 11, at: 0.5 },
      { entity: 13, at: 0.5 },
    ],
  };

  it('makes a connection of a connector the matching put, with the slid point', () => {
    const moved = movedConnections([kept], connector(0, 0, null), null, 1, { entity: 12, at: 0 });
    expect(moved.connection).toBe(1);
    expect(moved.connections).toEqual([
      kept,
      {
        points: [
          { entity: 11, at: 0 },
          { entity: 12, at: 0 },
        ],
      },
    ]);
  });

  it('moves the point of the connection of a connector', () => {
    const moved = movedConnections([kept], connector(0, 0, 0), 0, 0, { entity: 14, at: 0.25 });
    expect(moved).toEqual({
      connections: [
        {
          points: [
            { entity: 14, at: 0.25 },
            { entity: 13, at: 0.5 },
          ],
        },
      ],
      connection: 0,
    });
  });
});

describe('paintConnector', () => {
  it('draws the line through the points of a connector and a knob at each point in front of the camera', () => {
    const arcs: number[] = [];
    const lines: number[] = [];
    const context = silentContext({
      arc: (x: number) => arcs.push(x),
      lineTo: (x: number) => lines.push(x),
    });
    paintConnector({ context, project: TOP_VIEW.project, pixel: 1 }, connector(1, 2, null), 'red');
    expect(arcs).toEqual([100, 100]);
    expect(lines).toEqual([100]);
    arcs.length = 0;
    paintConnector({ context, project: () => null, pixel: 1 }, connector(1, 2, null), 'red');
    expect(arcs).toEqual([]);
  });
});

describe('the connectors of the open page', () => {
  const connectors: Revived<LoftConnectorsView> = {
    outlines: [squareOutline(0), squareOutline(100)],
    connectors: [connector(0, 0, null)],
  };
  const editing = (type: 'loft' | 'sweep'): Mode => ({
    kind: 'editFeature',
    draft: {
      target: null,
      spec:
        type === 'loft'
          ? {
              type,
              profile: [1, 2],
              start: null,
              connections: [],
              guides: [],
              result: { type: 'solid', operation: { type: 'newBody' } },
            }
          : { type, profile: [1], path: [2], twist: 0, result: { type: 'solid', operation: { type: 'newBody' } } },
      awaiting: [],
      previewable: true,
      previewMode: 'ghost',
      reference: 'Main',
      preview: { status: 'shown', feature: null, parameters: [], connectors, changedObjects: [] },
    },
  });

  it('are those of the preview of a loft', () => {
    expect(pageConnectors({ mode: editing('loft') })).toBe(connectors);
  });

  it('are none in the model and on the page of another feature', () => {
    expect(pageConnectors({ mode: { kind: 'model' } })).toBeNull();
    expect(pageConnectors({ mode: editing('sweep') })).toBeNull();
  });
});
