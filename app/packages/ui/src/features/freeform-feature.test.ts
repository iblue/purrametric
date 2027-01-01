// Tests of the Freeform feature: its place in the registry, the field of its faces, the pick of the target of an edge,
// what taking an edge out of the field does, the tags of the edges in the 3D view with what they miss, and the way from
// a rebuilt face back to its net.
import { composeView, EMPTY_VIEW, type FeatureView, type Revived } from '@purrametric/protocol';
import { change, mesh } from '@purrametric/protocol/testing';
import { addNames, type AppState, createApp, memoryFonts, memoryLibrary, type Mode } from '@purrametric/store';
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';

import { draggedPage } from '../modes/dragged-page.fixture';
import { type FreeformReport, freeformReportOf, type FreeformSpec, newFreeform, withEdge } from './freeform';
import { EDGE_CHOICES, edgeView, NET, REPORT, SPLIT_REPORT } from './freeform.fixture';
import { edgeTags, FACES, FREEFORM_FEATURE, missText, selectedFreeform } from './freeform-feature';
import { faceMenu, FEATURES, shapingFeature, SPEC_NAMES, SPEC_NUMBERS } from './registry';

/** The state of an app without a part. */
const STATE = createApp({
  transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
  storage: null,
  library: memoryLibrary(() => 0),
  fonts: memoryFonts(),
  now: () => 0,
  specNames: SPEC_NAMES,
  specNumbers: SPEC_NUMBERS,
  earlier: null,
}).store.getState();

/** The page of `spec` whose preview the kernel answered with the nets `freeform`. */
function previewing(spec: FreeformSpec, freeform: FreeformReport | null): { readonly mode: Mode } {
  return {
    mode: {
      kind: 'editFeature',
      draft: {
        target: null,
        spec,
        expressions: [],
        awaiting: [],
        previewable: true,
        accepted: null,
        previewMode: 'full',
        reference: 'Main',
        preview: {
          status: 'shown',
          feature: null,
          parameters: [],
          connectors: null,
          instances: [],
          seedParameters: [],
          fillet: null,
          curve: null,
          freeform,
          manipulator: null,
          changedObjects: [],
        },
      },
    },
  };
}

/** The field `id` of the page for `spec`. */
function field(spec: ReturnType<typeof newFreeform>, id: string) {
  const found = FREEFORM_FEATURE.fields(spec).find((one) => one.id === id);
  if (found === undefined) {
    throw new Error(`the page has the field ${id}`);
  }
  return found;
}

describe('the registry', () => {
  it('has the feature with the commands Freeform, Rebuild Face, Edit Net and Align on the Surfaces tab', () => {
    expect(FEATURES.freeform).toBe(FREEFORM_FEATURE);
    expect(FREEFORM_FEATURE.commands.map(({ id }) => id)).toEqual([
      'freeform',
      'rebuildFace',
      'editNet',
      'alignSurface',
    ]);
    expect(FREEFORM_FEATURE.tabs).toEqual(['surfaces']);
    expect(FREEFORM_FEATURE.defaultPreview(newFreeform([7]))).toBe('full');
  });
});

describe('the edges brought to others', () => {
  const spec = withEdge(newFreeform([7]), edgeView(13, 2, null), { condition: 'G1', blend: 1 });

  it('await their target before anything else, and no longer once they have it', () => {
    const target = field(spec, 'target0');
    expect(target.vacant?.(spec)).toBe(true);
    const picked = withEdge(spec, edgeView(13, 2, null), { target: { edge: 21, part: 'whole' } });
    expect(target.vacant?.(picked)).toBe(false);
    expect(target.items(picked)).toEqual([{ kind: 'name', name: 21 }]);
  });

  it('are free again without their target', () => {
    const align = field(spec, 'align');
    expect(align.items(spec)).toEqual([{ kind: 'name', name: 13 }]);
    expect(align.remove(spec, { kind: 'name', name: 13 }).edges).toEqual([{ edge: 13, condition: null }]);
  });
});

describe('edgeTags', () => {
  it('are none before the kernel reports the nets', () => {
    const { app, shown } = draggedPage(newFreeform([7]), {});
    expect(shown()).toEqual(newFreeform([7]));
    expect(edgeTags(app.store.getState(), newFreeform([7]))).toEqual([]);
  });

  it('say the gap at the edge a face came off along', () => {
    const [edge, ...others] = NET.edges;
    if (edge === undefined) {
      throw new Error('the net has four edges');
    }
    const spec = newFreeform([7]);
    const off = { ...edge, missed: [{ level: 'G0', value: 0.226 } as const] };
    const report: FreeformReport = { ...REPORT, faces: [{ ...NET, edges: [off, ...others] }] };
    const { app } = draggedPage(spec, { freeform: report, freeformEdges: EDGE_CHOICES });
    const views = {
      ...app.store.getState().views,
      Main: composeView(EMPTY_VIEW, change({ faces: [mesh(7, 1, [11, 12])] })),
    };
    // The tag stands at the edge as the input has it, where the body that is left keeps it.
    const [tag] = edgeTags({ ...app.store.getState(), views }, spec);
    expect(tag).toMatchObject({ object: 11, look: { text: 'freeform.tagMissed', warns: true } });
    expect(missText('en', off)).toContain('0.226 mm');
  });

  it('say what the edge misses, and warn', () => {
    const [edge, ...others] = NET.edges;
    if (edge === undefined) {
      throw new Error('the net has four edges');
    }
    const spec = newFreeform([7]);
    const missing: FreeformReport = {
      ...REPORT,
      faces: [{ ...NET, edges: [{ ...edge, missed: [{ level: 'G1', value: 0.01 }] }, ...others] }],
    };
    const { app } = draggedPage(spec, { freeform: missing, freeformEdges: EDGE_CHOICES });
    const views = {
      ...app.store.getState().views,
      Main: composeView(EMPTY_VIEW, change({ faces: [mesh(7, 1, [11, 12])] })),
    };
    const looks = edgeTags({ ...app.store.getState(), views }, spec).map(({ look }) => look);
    expect(looks).toMatchObject([
      { text: 'freeform.tagMissed', warns: true },
      { text: 'freeform.tag', warns: false },
    ]);
  });
});

describe('the field of the faces', () => {
  const other = { kind: 'face', name: 9 } as const;
  const face = { kind: 'face', name: 7 } as const;
  const spec = newFreeform([7]);

  it('keeps the face whose net the view shows when a click lands between its control points', () => {
    expect(FACES.pick(spec, face, { ...STATE, ...previewing(spec, REPORT) })).toEqual(spec);
    // Its row on the page still takes it off, and another face joins it.
    expect(FACES.remove(spec, { kind: 'name', name: 7 }).faces).toEqual([]);
    expect(FACES.pick(spec, other, { ...STATE, ...previewing(spec, REPORT) })?.faces).toEqual([7, 9]);
  });

  it('keeps a split face, whose nets the view shows under the names of its pieces', () => {
    expect(FACES.pick(spec, face, { ...STATE, ...previewing(spec, SPLIT_REPORT) })).toEqual(spec);
  });

  it('takes a face off by a second click where it has no net or is not the only one', () => {
    expect(FACES.pick(spec, face, { ...STATE, ...previewing(spec, null) })?.faces).toEqual([]);
    const both = newFreeform([7, 9]);
    expect(FACES.pick(both, face, { ...STATE, ...previewing(both, REPORT) })?.faces).toEqual([9]);
  });
});

describe('freeformReportOf', () => {
  it('is the nets of the preview shown, none without a page or a preview', () => {
    expect(freeformReportOf(previewing(newFreeform([7]), REPORT))).toBe(REPORT);
    expect(freeformReportOf(previewing(newFreeform([7]), null))).toBeNull();
    expect(freeformReportOf({ mode: { kind: 'model' } })).toBeNull();
  });
});

/** A feature of a part as the kernel reports it, regenerated without warnings. */
const feature = (name: number, spec: Revived<FeatureView>['spec']): Revived<FeatureView> => ({
  name,
  spec,
  suppressed: false,
  hidden: false,
  consumedBy: null,
  drivers: [],
  status: { type: 'ok' },
  warnings: [],
});

describe('the way from a rebuilt face to its net', () => {
  const [LOFT, FIRST, SECOND, SPLIT] = [19, 20, 21, 22];
  const spec = newFreeform([7]);
  /** The face 7 of a loft, rebuilt twice and then split into 7 (which keeps its name) and 8, and the face 9 beside it. */
  const selecting = (selection: readonly number[], rollback = 4, suppressed = false): AppState => ({
    ...STATE,
    names: addNames(new Map(), [
      { id: 7, body: { type: 'created', creator: LOFT, role: 'Side', sources: [] } },
      {
        id: 8,
        body: {
          type: 'linked',
          base: 7,
          link: {
            kind: 'Split',
            feature: SPLIT,
            evidence: { kind: 'None', names: [], numbers: [] },
            rank: 1,
            ambiguous: false,
          },
        },
      },
    ]),
    views: {
      ...STATE.views,
      Main: composeView(
        EMPTY_VIEW,
        change({ faces: [{ ...mesh(7, 1), feature: LOFT }, { ...mesh(8, 1), feature: LOFT }, mesh(9, 1)] }),
      ),
    },
    part: {
      features: [
        feature(LOFT, { type: 'subd', faces: 'merged' }),
        feature(FIRST, spec),
        { ...feature(SECOND, newFreeform([7, 9])), suppressed },
        feature(SPLIT, { type: 'subd', faces: 'merged' }),
      ],
      rollback,
      canUndo: false,
      canRedo: false,
      variables: [],
      appearance: { part: null, features: [], faces: [] },
    },
    selection,
  });

  it('is the one feature selected if it is a Freeform, with its parameters', () => {
    expect(selectedFreeform(selecting([FIRST]))).toEqual({ name: FIRST, spec });
    for (const selection of [[LOFT], [FIRST, SECOND], []]) {
      expect([selection, selectedFreeform(selecting(selection))]).toEqual([selection, null]);
    }
  });

  it('leads from a face, and from a piece cut from it later, to the last Freeform in effect that rebuilt it', () => {
    expect([7, 8, 9].map((face) => selectedFreeform(selecting([face]))?.name)).toEqual([SECOND, SECOND, SECOND]);
    expect(selectedFreeform(selecting([7], 2))?.name).toBe(FIRST);
    expect(selectedFreeform(selecting([7], 4, true))?.name).toBe(FIRST);
    expect(selectedFreeform(selecting([7], 1))).toBeNull();
  });

  it('leads from several faces to the Freeform that rebuilt them all last, and to none where another one did', () => {
    expect(selectedFreeform(selecting([7, 9]))?.name).toBe(SECOND);
    // Without the second one only the face 7 was rebuilt.
    expect(selectedFreeform(selecting([7, 9], 2))).toBeNull();
  });

  it('is what a double click opens, and the menu of the face offers its net before the feature that made the face', () => {
    expect(shapingFeature(selecting([]), 7)?.name).toBe(SECOND);
    expect(shapingFeature(selecting([], 1), 7)?.name).toBe(LOFT);
    expect(shapingFeature(selecting([], 1), 9)).toBeNull();
    expect(faceMenu(selecting([]), 7)).toEqual(['editNet', 'editFeature']);
    expect(faceMenu(selecting([], 1), 7)).toEqual(['editFeature']);
    expect(faceMenu(selecting([]), 9)).toEqual(['editNet']);
    expect(faceMenu(selecting([], 1), 9)).toEqual([]);
  });
});
