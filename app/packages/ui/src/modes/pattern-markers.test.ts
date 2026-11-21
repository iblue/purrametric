import type { InstanceMarkerView, Revived } from '@purrametric/protocol';
import type { Mode } from '@purrametric/store';
import type { Viewer } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { KNOB_HIT_PX } from './parameter-marks';
import { markerAt, pageMarkers, paintMarker } from './pattern-markers';

/** The view from above, one pixel per millimetre: the world's x to the right, its y up the screen. */
const TOP_VIEW: Pick<Viewer, 'project'> = {
  project(point) {
    const [x, y] = point;
    return { x, y: 0 - y };
  },
};

/** The markers of a row of three copies 30 apart along x, the seed at the origin. */
const ROW: readonly Revived<InstanceMarkerView>[] = [2, 3, 4].map((first) => ({
  index: { first, second: 1 },
  position: [30 * (first - 1), 0, 0] as const,
}));

describe('markerAt', () => {
  it('finds the marker under the pointer, the nearest within the reach of a knob', () => {
    expect(markerAt(TOP_VIEW, ROW, { x: 31, y: 1 })?.index).toEqual({ first: 2, second: 1 });
    expect(markerAt(TOP_VIEW, ROW, { x: 60 - KNOB_HIT_PX + 1, y: 0 })?.index).toEqual({ first: 3, second: 1 });
  });

  it('finds none between the markers or on the seed', () => {
    expect(markerAt(TOP_VIEW, ROW, { x: 45, y: 0 })).toBeNull();
    expect(markerAt(TOP_VIEW, ROW, { x: 0, y: 0 })).toBeNull();
  });
});

describe('paintMarker', () => {
  it('draws a filled knob for an instance that is made and a ring for a skipped one', () => {
    const fills: string[] = [];
    const strokes: number[] = [];
    const context = silentContext({
      fill: () => fills.push('fill'),
      stroke: () => strokes.push(1),
    });
    const marker = ROW[0];
    if (marker === undefined) {
      throw new Error('a marker');
    }
    paintMarker({ context, project: TOP_VIEW.project, pixel: 1 }, marker, false, 'red');
    expect(fills).toEqual(['fill']);
    fills.length = 0;
    strokes.length = 0;
    paintMarker({ context, project: TOP_VIEW.project, pixel: 1 }, marker, true, 'red');
    expect(fills).toEqual([]);
    expect(strokes).toEqual([1, 1]);
  });

  it('draws nothing behind the camera', () => {
    const fills: string[] = [];
    const context = silentContext({ fill: () => fills.push('fill'), stroke: () => fills.push('stroke') });
    const marker = ROW[0];
    if (marker === undefined) {
      throw new Error('a marker');
    }
    paintMarker({ context, project: () => null, pixel: 1 }, marker, false, 'red');
    expect(fills).toEqual([]);
  });
});

describe('the markers of the open page', () => {
  const skip = [{ first: 3, second: 1 }];
  const editing = (type: 'linearPattern' | 'mirror'): Mode => ({
    kind: 'editFeature',
    draft: {
      target: null,
      spec:
        type === 'linearPattern'
          ? {
              type,
              seed: { type: 'bodies', bodies: [1], operation: { type: 'newBody' } },
              first: {
                direction: { type: 'base', axis: 'X' },
                flip: false,
                spacing: 30,
                count: 4,
                upTo: null,
                increment: 0,
                varySketch: false,
              },
              second: null,
              seedOnly: false,
              skip,
              propagate: false,
              vary: { variations: [], modified: [] },
            }
          : {
              type,
              plane: { type: 'base', plane: 'Right' },
              seed: { type: 'bodies', bodies: [1], operation: { type: 'newBody' } },
              propagate: false,
            },
      awaiting: [],
      previewable: true,
      previewMode: 'ghost',
      reference: 'Main',
      preview: {
        status: 'shown',
        feature: null,
        parameters: [],
        connectors: null,
        instances: ROW,
        seedParameters: [],
        changedObjects: [],
      },
    },
  });

  it('are those of the preview of a pattern, with its instances to skip', () => {
    expect(pageMarkers({ mode: editing('linearPattern') })).toEqual({ markers: ROW, skip });
  });

  it('are none in the model and on the page of another feature', () => {
    expect(pageMarkers({ mode: { kind: 'model' } })).toBeNull();
    expect(pageMarkers({ mode: editing('mirror') })).toBeNull();
  });
});
