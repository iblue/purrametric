import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { InstanceMarkerView, Revived } from '@purrametric/protocol';
import { type AppState, createApp, memoryFonts, memoryLibrary, type Mode, type Spec } from '@purrametric/store';
import type { Viewer } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import type { FeatureMarker } from '../features/feature-module';
import { instanceMarkers } from '../features/pattern';
import { toggledSkip } from '../features/pattern-instances';
import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import { KNOB_HIT_PX } from './knob';
import { markerAt, markerEmphasized, pageMarkers, paintMarker, TAG_HIT_PX } from './page-markers';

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

/** A marker at `x` on the x axis with `look`, standing for the object 7 if it is a tag; a click changes nothing. */
function marker(x: number, look: FeatureMarker<null>['look']): FeatureMarker<null> {
  return { key: String(x), position: [x, 0, 0], look, object: look.kind === 'tag' ? 7 : null, clicked: null };
}

/** The instances to skip of the drafts of `editing`. */
const SKIP = [{ first: 3, second: 1 }];

/** The page of a feature of `type` with the instances of `ROW` previewed. */
function editing(type: 'linearPattern' | 'mirror'): Mode {
  const spec: Spec =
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
          skip: SKIP,
          propagate: false,
          vary: { variations: [], modified: [] },
        }
      : {
          type,
          plane: { type: 'base', plane: 'Right' },
          seed: { type: 'bodies', bodies: [1], operation: { type: 'newBody' } },
          propagate: false,
        };
  return {
    kind: 'editFeature',
    draft: {
      target: null,
      spec,
      awaiting: [],
      previewable: true,
      expressions: [],
      accepted: null,
      previewMode: 'ghost',
      reference: 'Main',
      preview: {
        status: 'shown',
        feature: null,
        parameters: [],
        connectors: null,
        instances: ROW,
        seedParameters: [],
        fillet: null,
        curve: null,
        freeform: null,
        manipulator: null,
        changedObjects: [],
      },
    },
  };
}

/** A state of an app in `mode`. */
function stateIn(mode: Mode): AppState {
  const state = createApp({
    transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  }).store.getState();
  return { ...state, mode };
}

describe('markerAt', () => {
  const row = instanceMarkers(stateIn(editing('linearPattern')), { skip: SKIP });

  it('finds the marker under the pointer, the nearest within the reach of a knob', () => {
    expect(markerAt(TOP_VIEW, row, { x: 31, y: 1 })?.key).toBe('2-1');
    expect(markerAt(TOP_VIEW, row, { x: 60 - KNOB_HIT_PX + 1, y: 0 })?.key).toBe('3-1');
  });

  it('finds none between the markers or on the seed', () => {
    expect(markerAt(TOP_VIEW, row, { x: 45, y: 0 })).toBeNull();
    expect(markerAt(TOP_VIEW, row, { x: 0, y: 0 })).toBeNull();
  });

  it('takes the pointer within the reach of the look: farther for a tag than for a knob', () => {
    const off = KNOB_HIT_PX + 1;
    expect(TAG_HIT_PX).toBeGreaterThan(off);
    const markers = [marker(0, { kind: 'knob' }), marker(100, { kind: 'tag', text: 'meowNurbs.tag.G1' })];
    expect(markerAt(TOP_VIEW, markers, { x: off, y: 0 })).toBeNull();
    expect(markerAt(TOP_VIEW, markers, { x: 100 + off, y: 0 })?.key).toBe('100');
    expect(markerAt(TOP_VIEW, markers, { x: 100 + TAG_HIT_PX + 1, y: 0 })).toBeNull();
  });
});

/** What painting a marker at the origin with `look` calls on the canvas. */
function paints(look: FeatureMarker<null>['look'], project: Pick<Viewer, 'project'>['project']): readonly string[] {
  const calls: string[] = [];
  const context = silentContext({
    fill: () => calls.push('fill'),
    stroke: () => calls.push('stroke'),
    fillRect: () => calls.push('box'),
    fillText: (text: string) => calls.push(`text ${text}`),
    measureText: (text: string) => ({ width: text.length }),
  });
  paintMarker({ context, project, pixel: 1, occluded: () => false, theme: 'light' }, marker(0, look), 'en', false);
  return calls;
}

describe('paintMarker', () => {
  it('draws a filled knob, a ring, or the text of a tag in its box in the language of the UI', () => {
    expect(paints({ kind: 'knob' }, TOP_VIEW.project)).toEqual(['fill', 'stroke']);
    expect(paints({ kind: 'ring' }, TOP_VIEW.project)).toEqual(['stroke', 'stroke']);
    expect(paints({ kind: 'tag', text: 'meowNurbs.tag.G2' }, TOP_VIEW.project)).toEqual(['box', 'text G2']);
  });

  it('draws nothing behind the camera', () => {
    expect(paints({ kind: 'knob' }, () => null)).toEqual([]);
    expect(paints({ kind: 'tag', text: 'meowNurbs.tag.G2' }, () => null)).toEqual([]);
  });
});

describe('markerEmphasized', () => {
  const tag = marker(0, { kind: 'tag', text: 'meowNurbs.tag.G0' });
  const knob = marker(1, { kind: 'knob' });

  it('emphasizes the marker under the pointer and the one whose object is hovered', () => {
    expect(markerEmphasized(tag, '0', null)).toBe(true);
    expect(markerEmphasized(tag, null, 7)).toBe(true);
    expect(markerEmphasized(tag, '1', 8)).toBe(false);
  });

  it('emphasizes a marker that stands for no object only under the pointer', () => {
    expect(markerEmphasized(knob, null, 7)).toBe(false);
    expect(markerEmphasized(knob, '1', null)).toBe(true);
  });
});

describe('the markers of the open page', () => {
  it('are those of the module of its kind: for a pattern a knob per instance made, a ring per skipped one', () => {
    const state = stateIn(editing('linearPattern'));
    const markers = pageMarkers(state);
    expect(markers.map(({ key, position, look, object }) => ({ key, position, look, object }))).toEqual([
      { key: '2-1', position: [30, 0, 0], look: { kind: 'knob' }, object: null },
      { key: '3-1', position: [60, 0, 0], look: { kind: 'ring' }, object: null },
      { key: '4-1', position: [90, 0, 0], look: { kind: 'knob' }, object: null },
    ]);
  });

  it('of a pattern skip their instance on a click, or bring it back', () => {
    const markers = instanceMarkers(stateIn(editing('linearPattern')), { skip: SKIP });
    expect(markers.map((m) => m.clicked.skip)).toEqual(ROW.map(({ index }) => toggledSkip(SKIP, index)));
  });

  it('are none in the model and on the page of a kind that shows none', () => {
    expect(pageMarkers(stateIn({ kind: 'model' }))).toEqual([]);
    expect(pageMarkers(stateIn(editing('mirror')))).toEqual([]);
  });

  it('of a pattern are none without a preview shown', () => {
    const mode = editing('linearPattern');
    if (mode.kind !== 'editFeature') {
      throw new Error('a page');
    }
    const pending: Mode = { ...mode, draft: { ...mode.draft, preview: { status: 'none' } } };
    expect(pageMarkers(stateIn(pending))).toEqual([]);
  });
});
