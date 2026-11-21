import type { Mode } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { NO_VARY, pageSeedParameters, parameterKey, withModifiedValue, withVariation } from './vary';

/** The length of the extrusion 4 and the radius of the second set of the fillet 7. */
const LENGTH = { feature: 4, parameter: { type: 'extent' as const }, value: 10, angle: false };
const RADIUS = { feature: 7, parameter: { type: 'radius' as const, set: 1 }, value: 2, angle: false };

describe('the instances to vary', () => {
  it('tell numbers apart by feature, kind and set', () => {
    expect(parameterKey(4, { type: 'extent' })).toBe('4:extent');
    expect(parameterKey(7, { type: 'radius', set: 1 })).not.toBe(parameterKey(7, { type: 'radius', set: 0 }));
  });

  it('vary a number once, by no increment yet', () => {
    const varied = withVariation(NO_VARY, LENGTH);
    expect(varied.variations).toEqual([{ feature: 4, parameter: { type: 'extent' }, first: 0, second: 0 }]);
    expect(withVariation(varied, LENGTH)).toBe(varied);
  });

  it('give an instance a value of its own, in place of the one it had for the number', () => {
    const once = withModifiedValue(NO_VARY, 3, 1, LENGTH, 12);
    const twice = withModifiedValue(once, 3, 1, LENGTH, 14);
    expect(twice.modified).toEqual([
      { index: { first: 3, second: 1 }, values: [{ feature: 4, parameter: { type: 'extent' }, value: 14 }] },
    ]);
    const other = withModifiedValue(twice, 3, 1, RADIUS, 3);
    expect(other.modified[0]?.values).toHaveLength(2);
    expect(withModifiedValue(other, 2, 1, LENGTH, 11).modified).toHaveLength(2);
  });

  it('take the numbers of the seed features from the preview of the page', () => {
    const mode = (seedParameters: readonly (typeof LENGTH)[]): Mode => ({
      kind: 'editFeature',
      draft: {
        target: null,
        spec: { type: 'deleteBody', bodies: [1] },
        awaiting: [],
        previewable: true,
        previewMode: 'ghost',
        reference: 'Main',
        preview: {
          status: 'shown',
          feature: null,
          parameters: [],
          connectors: null,
          instances: [],
          seedParameters,
          changedObjects: [],
        },
      },
    });
    expect(pageSeedParameters({ mode: mode([LENGTH]) })).toEqual([LENGTH]);
    expect(pageSeedParameters({ mode: { kind: 'model' } })).toEqual([]);
  });
});
