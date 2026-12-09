// Tests of the fillet page's control places: the control a picked vertex or edge adds, the numbers of the controls,
// when a fillet with controls is complete, the names its controls hold, and the markers of the places the kernel
// reported.
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { ControlMarkerView, Revived } from '@purrametric/protocol';
import { createApp, memoryFonts, memoryLibrary, type Mode, type Spec } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import type { SpecOf } from './feature-module';
import {
  controlMarkersOf,
  DEFAULT_CONTROL_FRACTION,
  FILLET_FEATURE,
  FILLET_MEASURES,
  filletMarkers,
  filletNumbers,
  newControl,
  placeName,
  withControlValue,
} from './fillet-feature';
import { SPEC_NAMES, SPEC_NUMBERS } from './registry';

type FilletSpec = SpecOf<'fillet'>;

const EDGE = 11;
const START = 21;
const END = 22;
const OTHER_EDGE = 12;
const FACE = 30;

/** A fillet of edge 11 with radius 2: a control of radius 1 at vertex 21, and one inside edge 11 measured from 21. */
const VARIABLE: FilletSpec = {
  type: 'fillet',
  sets: [
    {
      targets: [EDGE],
      radius: 2,
      controls: [
        { place: { type: 'vertex', vertex: START }, size: 1, rho: null },
        { place: { type: 'along', edge: EDGE, from: START, fraction: 0.25 }, size: 3, rho: 0.4 },
      ],
    },
  ],
  propagate: true,
  propagatesOver: 'bodyAsRounded',
  overflow: 'byConvexity',
  crossSection: { type: 'circular' },
  transition: 'straight',
};

/** The state of an app without a part, which picking a control place does not read. */
const STATE = createApp({
  transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
  storage: null,
  library: memoryLibrary(() => 0),
  fonts: memoryFonts(),
  now: () => 0,
  specNames: SPEC_NAMES,
  specNumbers: SPEC_NUMBERS,
}).store.getState();

/** The parameters `spec` as those of a fillet. */
function asFillet(spec: Spec): FilletSpec {
  if (spec.type !== 'fillet') {
    throw new Error('renaming keeps the kind of the parameters');
  }
  return spec;
}

/** The only set of `spec`. */
function onlySet(spec: FilletSpec) {
  const [set] = spec.sets;
  if (!set) {
    throw new Error('the fillet has a set');
  }
  return set;
}

/** The selection field of the control places of the first set. */
function controlsField() {
  const field = FILLET_FEATURE.fields(VARIABLE).find((f) => f.id === 'controls:0');
  if (!field) {
    throw new Error('a fillet has a field of control places per set');
  }
  return field;
}

/** The page of a fillet with `controls` reported by the kernel for its preview. */
function previewing(controls: readonly Revived<ControlMarkerView>[] | null): { readonly mode: Mode } {
  return {
    mode: {
      kind: 'editFeature',
      draft: {
        target: null,
        spec: VARIABLE,
        expressions: [],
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
          seedParameters: [],
          fillet: controls === null ? null : { controls },
          curve: null,
          changedObjects: [],
        },
      },
    },
  };
}

describe('newControl', () => {
  it('is at a picked vertex, or in the middle of a picked edge, with the radius of the set', () => {
    const set = onlySet(VARIABLE);
    expect(newControl(set, 'vertex', END)).toEqual({ place: { type: 'vertex', vertex: END }, size: 2, rho: null });
    expect(newControl(set, 'edge', OTHER_EDGE)).toEqual({
      place: { type: 'along', edge: OTHER_EDGE, from: null, fraction: DEFAULT_CONTROL_FRACTION },
      size: 2,
      rho: null,
    });
    expect(placeName(newControl(set, 'edge', OTHER_EDGE))).toBe(OTHER_EDGE);
  });
});

describe('the field of control places', () => {
  it('adds a control at a picked vertex or edge and removes it when picked again', () => {
    const field = controlsField();
    const added = field.pick(VARIABLE, { kind: 'vertex', name: END }, STATE);
    expect(added && onlySet(added).controls.map(placeName)).toEqual([START, EDGE, END]);
    const removed = added && field.pick(added, { kind: 'vertex', name: END }, STATE);
    expect(removed).toEqual(VARIABLE);
    const inside = field.pick(VARIABLE, { kind: 'edge', name: OTHER_EDGE }, STATE);
    expect(inside && onlySet(inside).controls[2]?.place.type).toBe('along');
  });

  it('takes no face', () => {
    expect(controlsField().pick(VARIABLE, { kind: 'face', name: FACE }, STATE)).toBeNull();
  });

  it('lists the places, and the names of the draft include the vertex a place inside an edge is measured from', () => {
    expect(controlsField().items(VARIABLE)).toEqual([
      { kind: 'name', name: START },
      { kind: 'name', name: EDGE },
    ]);
    expect(SPEC_NAMES.names(VARIABLE)).toEqual([EDGE, START]);
  });

  it('renames every name of the controls once', () => {
    const renamed = asFillet(SPEC_NAMES.renamed(VARIABLE, (name) => name + 100));
    expect(onlySet(renamed).controls.map((c) => c.place)).toEqual([
      { type: 'vertex', vertex: START + 100 },
      { type: 'along', edge: EDGE + 100, from: START + 100, fraction: 0.25 },
    ]);
  });
});

describe('the numbers of the controls', () => {
  it('are the radius, the rho and the fraction of each control, by its index', () => {
    const size = { type: 'controlSize', set: 0, control: 1 } as const;
    const rho = { type: 'controlRho', set: 0, control: 1 } as const;
    const fraction = { type: 'controlFraction', set: 0, control: 1 } as const;
    expect(FILLET_MEASURES.value(VARIABLE, size)).toBe(3);
    expect(FILLET_MEASURES.value(VARIABLE, rho)).toBe(0.4);
    expect(FILLET_MEASURES.value(VARIABLE, fraction)).toBe(0.25);
    expect(FILLET_MEASURES.unit(size)).toBe('length');
    expect(FILLET_MEASURES.range(size)).toBe('nonNegative');
    expect(FILLET_MEASURES.range(fraction)).toBe('fraction');
    const changed = FILLET_MEASURES.withValue(VARIABLE, size, 4);
    expect(onlySet(changed).controls[1]?.size).toBe(4);
    expect(onlySet(changed).controls[0]).toEqual(onlySet(VARIABLE).controls[0]);
  });

  it('are listed as the kernel lists them: a radius and a rho where a control has one, the rho on a conic only', () => {
    expect(filletNumbers(VARIABLE)).toEqual([
      { type: 'radius', set: 0 },
      { type: 'controlSize', set: 0, control: 0 },
      { type: 'controlSize', set: 0, control: 1 },
      { type: 'controlFraction', set: 0, control: 1 },
    ]);
    // The control inside the edge gives only its rho.
    const conic: FilletSpec = {
      ...VARIABLE,
      sets: [
        {
          ...onlySet(VARIABLE),
          controls: [
            { place: { type: 'vertex', vertex: START }, size: 1, rho: null },
            { place: { type: 'along', edge: EDGE, from: START, fraction: 0.25 }, size: null, rho: 0.4 },
          ],
        },
      ],
      crossSection: { type: 'conic', rho: 0.5 },
    };
    expect(filletNumbers(conic)).toEqual([
      { type: 'radius', set: 0 },
      { type: 'controlSize', set: 0, control: 0 },
      { type: 'controlRho', set: 0, control: 1 },
      { type: 'controlFraction', set: 0, control: 1 },
      { type: 'conicShape' },
    ]);
  });

  it('have no fraction at a vertex, which no value changes', () => {
    const atVertex = { type: 'controlFraction', set: 0, control: 0 } as const;
    expect(FILLET_MEASURES.value(VARIABLE, atVertex)).toBeNull();
    const control = onlySet(VARIABLE).controls[0];
    expect(control && withControlValue(control, 'controlFraction', 0.5)).toEqual(control);
    expect(FILLET_MEASURES.withValue(VARIABLE, atVertex, 0.5)).toEqual(VARIABLE);
  });

  it('make a fillet incomplete where a control has no value', () => {
    expect(FILLET_FEATURE.complete(VARIABLE)).toBe(true);
    const set = onlySet(VARIABLE);
    const empty: FilletSpec = {
      ...VARIABLE,
      sets: [{ ...set, controls: [{ ...newControl(set, 'vertex', END), size: null }] }],
    };
    expect(FILLET_FEATURE.complete(empty)).toBe(false);
  });
});

describe('the markers of the control places', () => {
  const MARKERS: readonly Revived<ControlMarkerView>[] = [
    { set: 0, control: 0, position: [0, 0, 5], vertex: START, value: 1 },
    { set: 0, control: 1, position: [5, 0, 5], vertex: null, value: 3 },
    { set: 0, control: null, position: [20, 0, 5], vertex: END, value: 2.5 },
  ];

  it('are a knob where a control gives a value and a ring at a vertex without one', () => {
    const markers = filletMarkers(previewing(MARKERS), VARIABLE);
    expect(markers.map((m) => [m.key, m.look.kind, m.object])).toEqual([
      ['0-c0', 'knob', START],
      ['0-c1', 'knob', null],
      ['0-v22', 'ring', END],
    ]);
    expect(markers[0]?.clicked).toBe(VARIABLE);
  });

  it('add a control at a ring with the radius the course takes there', () => {
    const ring = filletMarkers(previewing(MARKERS), VARIABLE)[2];
    expect(ring && onlySet(ring.clicked).controls[2]).toEqual({
      place: { type: 'vertex', vertex: END },
      size: 2.5,
      rho: null,
    });
  });

  it('are none before the kernel reported any', () => {
    expect(controlMarkersOf(previewing(null))).toEqual([]);
    expect(controlMarkersOf({ mode: { kind: 'model' } })).toEqual([]);
  });
});
