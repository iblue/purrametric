import type { Mode } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { NO_VARY, pageSeedParameters, parameterKey, withModifiedPlace, withModifiedValue, withVariation } from './vary';

/** The length of the extrusion 4 and the radius of the second set of the fillet 7. */
const LENGTH = {
  feature: 4,
  number: { type: 'parameter' as const, parameter: { type: 'extent' as const } },
  value: 10,
  angle: false,
};
const RADIUS = {
  feature: 7,
  number: { type: 'parameter' as const, parameter: { type: 'radius' as const, set: 1 } },
  value: 2,
  angle: false,
};

/** The dimension 31 of the sketch 3. */
const WIDTH = { feature: 3, number: { type: 'dimension' as const, dimension: 31 }, value: 4, angle: false };

/** The key of the radius at the control `index` of the second set of the fillet 7. */
function controlKey(index: number): string {
  return parameterKey(7, { type: 'parameter', parameter: { type: 'controlSize', set: 1, control: index } });
}

describe('the instances to vary', () => {
  it('tell numbers apart by feature, kind and set', () => {
    expect(parameterKey(4, LENGTH.number)).toBe('4:extent');
    expect(parameterKey(7, RADIUS.number)).not.toBe(
      parameterKey(7, { type: 'parameter', parameter: { type: 'radius', set: 0 } }),
    );
    expect(parameterKey(3, WIDTH.number)).toBe('3:dimension:31');
    // Two controls of one set are two numbers.
    expect(controlKey(0)).not.toBe(controlKey(1));
  });

  it('vary a number once, by no increment yet', () => {
    const varied = withVariation(NO_VARY, LENGTH);
    expect(varied.variations).toEqual([{ feature: 4, number: LENGTH.number, first: 0, second: 0 }]);
    expect(withVariation(varied, LENGTH)).toBe(varied);
  });

  it('give an instance a value of its own, in place of the one it had for the number', () => {
    const once = withModifiedValue(NO_VARY, 3, 1, LENGTH, 12);
    const twice = withModifiedValue(once, 3, 1, LENGTH, 14);
    expect(twice.modified).toEqual([
      {
        index: { first: 3, second: 1 },
        values: [{ feature: 4, number: LENGTH.number, value: 14 }],
        first: null,
        second: null,
      },
    ]);
    const other = withModifiedValue(twice, 3, 1, WIDTH, 3);
    expect(other.modified[0]?.values).toHaveLength(2);
    expect(withModifiedValue(other, 2, 1, LENGTH, 11).modified).toHaveLength(2);
  });

  it('give an instance a place of its own along a direction, and take it back', () => {
    const placed = withModifiedPlace(NO_VARY, 3, 1, 'first', 45);
    expect(placed.modified).toEqual([{ index: { first: 3, second: 1 }, values: [], first: 45, second: null }]);
    const valued = withModifiedValue(placed, 3, 1, LENGTH, 12);
    expect(valued.modified[0]).toMatchObject({ first: 45, values: [{ value: 12 }] });
    expect(withModifiedPlace(valued, 3, 1, 'first', null).modified[0]?.first).toBeNull();
  });

  it('take the numbers of the seed features from the preview of the page', () => {
    const mode = (seedParameters: readonly (typeof LENGTH)[]): Mode => ({
      kind: 'editFeature',
      draft: {
        target: null,
        spec: { type: 'deleteBody', bodies: [1] },
        awaiting: [],
        previewable: true,
        accepted: null,
        previewMode: 'ghost',
        reference: 'Main',
        preview: {
          status: 'shown',
          feature: null,
          parameters: [],
          connectors: null,
          instances: [],
          seedParameters,
          fillet: null,
          changedObjects: [],
        },
      },
    });
    expect(pageSeedParameters({ mode: mode([LENGTH]) })).toEqual([LENGTH]);
    expect(pageSeedParameters({ mode: { kind: 'model' } })).toEqual([]);
  });
});
