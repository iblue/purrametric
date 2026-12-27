// An open page of a feature with a preview shown, for the tests of the handles that are dragged on it: the app on a
// kernel double that answers no preview, so that the page keeps the reports it was opened with, and the viewer double,
// which looks from above at one pixel per millimetre.
import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { CurvePreviewView, FreeformEdgeChoiceView, FreeformView, Revived } from '@purrametric/protocol';
import { createApp, memoryFonts, memoryLibrary, type Spec } from '@purrametric/store';

import { ViewerDouble } from '../components/shell.fixture';
import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import { createUiStore } from '../ui-store';
import type { PointerInput } from './controller';

/** What the kernel reported with the preview the page shows. */
export interface Reports {
  readonly curve?: Revived<CurvePreviewView>;
  readonly freeform?: Revived<FreeformView>;
  readonly freeformEdges?: readonly Revived<FreeformEdgeChoiceView>[];
}

/** The page of `spec` open with its preview shown, which brought `reports`. */
export function draggedPage(spec: Spec, reports: Reports) {
  const app = createApp({
    transport: new ScriptedTransport((): ScriptedAnswer => ({ kind: 'failed', error: { type: 'stopped' } })),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  app.store.setState({
    mode: {
      kind: 'editFeature',
      draft: {
        target: null,
        spec,
        awaiting: [],
        previewable: false,
        expressions: [],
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
          fillet: null,
          curve: reports.curve ?? null,
          freeform: reports.freeform ?? null,
          freeformEdges: reports.freeformEdges ?? [],
          manipulator: null,
          changedObjects: [],
        },
      },
    },
  });
  /** The parameters of the page now. */
  const shown = (): Spec => {
    const { mode } = app.store.getState();
    if (mode.kind !== 'editFeature') {
      throw new Error('the page is open');
    }
    return mode.draft.spec;
  };
  return { app, ui: createUiStore('en'), viewer: new ViewerDouble(), shown };
}

/** The pointer with the left button at a point of the model seen from above. */
export function pointerAt(x: number, y: number): PointerInput {
  return { screen: { x, y: -y }, button: 0, toggle: false, suppressSnap: false, behind: false, fine: false };
}
