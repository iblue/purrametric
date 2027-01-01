// Tests of what the features that build from a profile share about what they build: solids of regions, a wall of the
// contours, or sheets; what the profile of each kind takes, what a change of kind keeps, the sides of a wall and its
// numbers.
import type { AppState } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { newExtrude, turnedWithProfile } from './extrude-feature';
import { DEFAULT_THICKNESS } from './thicken-feature';
import { PLANAR_CURVE, PLANAR_REGION, PLANAR_SKETCH, stateWithSketches } from './testing';
import {
  DEFAULT_WALL,
  gapsToTell,
  newResult,
  profileComplete,
  resultNumbers,
  selectedProfile,
  wallNumbers,
  withResultKind,
  withWallSide,
} from './tool-body';

/** A thickness other than the default, to tell kept thicknesses from new ones. */
const THICKNESS = 3;

/** A second thickness other than `THICKNESS`. */
const SECOND_THICKNESS = 5;

/** A wall of the default thickness with the operation of a new body. */
const DEFAULT_RESULT = { type: 'thin' as const, operation: { type: 'newBody' as const }, wall: DEFAULT_WALL };

/** The state with a region of a 3D sketch for each of `reversed`, which a feature made of it starts reversed or not. */
function stateWithStarts(reversed: readonly boolean[]): {
  readonly state: AppState;
  readonly names: readonly number[];
} {
  const state = stateWithSketches([], false);
  const [sketch] = state.views.Main.sketches;
  const [region] = sketch?.regions ?? [];
  if (sketch === undefined || region === undefined) {
    throw new Error('the state shows the planar sketch with a region');
  }
  const regions = reversed.map((startsReversed, i) => ({ ...region, name: PLANAR_REGION + 100 + i, startsReversed }));
  return {
    state: { ...state, views: { ...state.views, Main: { ...state.views.Main, sketches: [{ ...sketch, regions }] } } },
    names: regions.map(({ name }) => name),
  };
}

describe('an extrusion of regions of a 3D sketch', () => {
  const { state, names } = stateWithStarts([true, false, true]);
  const [down = 0, up = 0, other = 0] = names;

  it('starts to the side the kernel says for its first region', () => {
    expect(newExtrude({ ...state, selection: [down, up] }, 'solid').flip).toBe(true);
    expect(newExtrude({ ...state, selection: [up, down] }, 'solid').flip).toBe(false);
    expect(newExtrude(state, 'solid').flip).toBe(false);
  });

  it('keeps the side it goes to while its first region changes, and what the user turned', () => {
    const empty = newExtrude(state, 'solid');
    const pick = (spec: typeof empty, name: number) => ({ ...spec, profile: [...spec.profile, name] });
    const first = turnedWithProfile(empty, pick(empty, down), state);
    expect(first.flip).toBe(true);
    const both = turnedWithProfile(first, pick(first, up), state);
    expect(both.flip).toBe(true);
    const second = turnedWithProfile(both, { ...both, profile: [up] }, state);
    expect(second.flip).toBe(false);
    expect(turnedWithProfile(second, { ...second, profile: [] }, state).flip).toBe(false);
    const turned = { ...first, flip: false };
    expect(turnedWithProfile(turned, { ...turned, profile: [other] }, state).flip).toBe(false);
    expect(turnedWithProfile(turned, { ...turned, profile: [up] }, state).flip).toBe(true);
  });
});

describe('the gaps in the regions of 3D sketches', () => {
  const [sketch] = stateWithSketches([], false).views.Main.sketches;
  const NOT_FLAT = { type: 'notFlat' as const, entities: [], deviation: 0.02 };
  const NOT_CLOSED = { type: 'notClosed' as const };

  it('are told where a contour is not flat, and where nothing closes only if there is no region to pick', () => {
    if (sketch === undefined) {
      throw new Error('the state shows the planar sketch');
    }
    const bent = { ...sketch, feature: 90, regions: [], regionGaps: [NOT_FLAT] };
    const open = { ...sketch, feature: 91, regions: [], regionGaps: [NOT_CLOSED] };
    expect(gapsToTell([sketch, bent, open])).toEqual([{ sketch: 90, gap: NOT_FLAT }]);
    expect(gapsToTell([bent, open])).toEqual([
      { sketch: 90, gap: NOT_FLAT },
      { sketch: 91, gap: NOT_CLOSED },
    ]);
    expect(gapsToTell([sketch])).toEqual([]);
  });
});

describe('what a feature builds from its profile', () => {
  const state = stateWithSketches([PLANAR_REGION, PLANAR_CURVE], false);

  it('is newly a wall of the default thickness in front of the contours, with the operation of solids', () => {
    expect(DEFAULT_WALL).toEqual({ type: 'front', thickness: DEFAULT_THICKNESS });
    const solid = newResult(state, 'solid');
    expect(newResult(state, 'thin')).toEqual({
      type: 'thin',
      operation: solid.type === 'solid' ? solid.operation : null,
      wall: DEFAULT_WALL,
    });
    expect(newResult(state, 'surface')).toEqual({ type: 'surface' });
  });

  it('takes of the selection the regions for solids, and the curves of sketches besides for a wall and sheets', () => {
    expect(selectedProfile(state, 'solid')).toEqual([PLANAR_REGION]);
    expect(selectedProfile(state, 'thin')).toEqual([PLANAR_REGION, PLANAR_CURVE]);
    expect(selectedProfile(state, 'surface')).toEqual([PLANAR_REGION, PLANAR_CURVE]);
    // A wall lies in the plane of its sketch: it takes the curves of sketches whatever sheets take.
    expect(selectedProfile(state, 'thin', [], { curves: ['edge'] })).toEqual([PLANAR_REGION, PLANAR_CURVE]);
    expect(selectedProfile(state, 'surface', [], { curves: ['edge'] })).toEqual([PLANAR_REGION]);
    expect(selectedProfile(state, 'thin', [PLANAR_CURVE])).toEqual([PLANAR_REGION]);
  });

  it('takes a selected sketch by its profile as a whole, or by its curves if it encloses no region', () => {
    const [sketch] = state.views.Main.sketches;
    if (sketch === undefined) {
      throw new Error('the state shows the planar sketch');
    }
    const whole = { name: PLANAR_REGION + 100, inSketchProfile: true };
    const [region] = sketch.regions;
    const regions = region === undefined ? [] : [region, { ...region, ...whole }];
    const withRegions = (shown: typeof regions): AppState => ({
      ...state,
      views: { ...state.views, Main: { ...state.views.Main, sketches: [{ ...sketch, regions: shown }] } },
      selection: [PLANAR_SKETCH],
    });
    expect(selectedProfile(withRegions(regions), 'solid')).toEqual([whole.name]);
    expect(selectedProfile({ ...withRegions(regions), selection: [whole.name, PLANAR_SKETCH] }, 'solid')).toEqual([
      whole.name,
    ]);
    expect(selectedProfile(withRegions([]), 'solid')).toEqual([]);
    expect(selectedProfile(withRegions([]), 'thin')).toEqual([PLANAR_CURVE]);
    expect(selectedProfile(withRegions([]), 'surface', [PLANAR_CURVE])).toEqual([]);
  });

  it('keeps the operation and what the new kind takes of the profile when the kind changes', () => {
    const solid = {
      ...newExtrude(state, 'solid'),
      result: { type: 'solid' as const, operation: { type: 'add' as const, scope: [7] } },
    };
    const thin = withResultKind({ ...solid, profile: [PLANAR_REGION, PLANAR_CURVE] }, 'thin', state);
    expect(thin.result).toEqual({ type: 'thin', operation: solid.result.operation, wall: DEFAULT_WALL });
    expect(thin.profile).toEqual([PLANAR_REGION, PLANAR_CURVE]);
    const back = withResultKind(thin, 'solid', state);
    expect(back.result).toEqual(solid.result);
    expect(back.profile).toEqual([PLANAR_REGION]);
    const sheets = withResultKind(thin, 'surface', state);
    expect(sheets.result).toEqual({ type: 'surface' });
    expect(sheets.profile).toEqual(thin.profile);
    // From sheets a wall keeps the curves of sketches and takes the operation of a new feature.
    expect(withResultKind(sheets, 'thin', state)).toEqual({ ...thin, result: newResult(state, 'thin') });
    expect(withResultKind(thin, 'thin', state)).toBe(thin);
  });

  it('is complete as a wall with a profile and the scope its operation needs', () => {
    const thin = { ...newExtrude(state, 'thin'), result: DEFAULT_RESULT };
    expect(profileComplete(thin)).toBe(true);
    expect(profileComplete({ ...thin, profile: [] })).toBe(false);
    const scoped = { ...thin, result: { ...DEFAULT_RESULT, operation: { type: 'remove' as const, scope: [] } } };
    expect(profileComplete(scoped)).toBe(false);
  });
});

describe('the side of a wall', () => {
  it('keeps its thickness, for both sides as the total, and takes it for each of two sides', () => {
    const front = { type: 'front' as const, thickness: THICKNESS };
    expect(withWallSide(front, 'front')).toBe(front);
    expect(withWallSide(front, 'back')).toEqual({ type: 'back', thickness: THICKNESS });
    expect(withWallSide(front, 'symmetric')).toEqual({ type: 'symmetric', thickness: THICKNESS });
    expect(withWallSide(front, 'twoSides')).toEqual({ type: 'twoSides', front: THICKNESS, back: THICKNESS });
  });

  it('keeps of two sides the thickness in front', () => {
    const two = { type: 'twoSides' as const, front: THICKNESS, back: SECOND_THICKNESS };
    expect(withWallSide(two, 'back')).toEqual({ type: 'back', thickness: THICKNESS });
    expect(withWallSide(two, 'twoSides')).toBe(two);
  });
});

describe('the numbers of what a feature builds', () => {
  it('are of a wall its thickness, and of two sides the second as well; none of solids of regions and sheets', () => {
    expect(resultNumbers(DEFAULT_RESULT)).toEqual([{ type: 'thickness' }]);
    expect(
      resultNumbers({ ...DEFAULT_RESULT, wall: { type: 'twoSides', front: THICKNESS, back: SECOND_THICKNESS } }),
    ).toEqual([{ type: 'thickness' }, { type: 'secondThickness' }]);
    expect(resultNumbers({ type: 'solid', operation: { type: 'newBody' } })).toEqual([]);
    expect(resultNumbers({ type: 'surface' })).toEqual([]);
  });

  it('are of a wall on its own the same as of what builds it', () => {
    for (const wall of [
      DEFAULT_WALL,
      { type: 'symmetric' as const, thickness: THICKNESS },
      { type: 'twoSides' as const, front: THICKNESS, back: SECOND_THICKNESS },
    ]) {
      expect(wallNumbers(wall)).toEqual(resultNumbers({ ...DEFAULT_RESULT, wall }));
    }
  });
});
