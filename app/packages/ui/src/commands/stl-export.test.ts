import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { Request } from '@purrametric/protocol';
import { createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { answer, EnvironmentDouble, MemoryPreferences } from '../components/shell.fixture';
import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import { createUiStore, initialStlSettings, keepStlSettings } from '../ui-store';
import { currentCommandContext } from './current-context';
import {
  DEFAULT_STL_SETTINGS,
  exportStlFiles,
  parseStlSettings,
  STL_PRESETS,
  STL_SETTINGS_KEY,
  stlAccuracy,
  type StlSettings,
} from './stl-export';

/** Two solids as the user sees them. */
const SOLIDS = [
  { body: 14, name: 'Body of Extrude 1' },
  { body: 21, name: 'Lid/Top' },
];

/** Choices that differ from the defaults in every field. */
const CHOSEN: StlSettings = { accuracy: 'custom', deviation: 0.002, angle: 0.25, format: 'ascii', files: 'perBody' };

/** The scripted kernel, which refuses to write the second solid as too fine. */
function refusingTheSecondSolid(request: Request): ScriptedAnswer {
  return request.body.type === 'exportStl' && request.body.bodies[0]?.body === SOLIDS[1]?.body
    ? {
        kind: 'failed',
        error: { type: 'refused', error: { code: 'ExportStl.TooFine', objects: [], numbers: [0.5], position: null } },
      }
    : answer(request);
}

/** A started application on the scripted kernel, the environment that records the files, and the commands' context. */
async function started(kernel: (request: Request) => ScriptedAnswer = answer) {
  const transport = new ScriptedTransport(kernel);
  const app = createApp({
    transport,
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  await app.actions.start();
  const environment = new EnvironmentDouble();
  const context = currentCommandContext(app, createUiStore('en'), environment, null, null, null);
  return { app, environment, context, transport };
}

describe('parseStlSettings', () => {
  it('takes the defaults when nothing or no JSON is stored', () => {
    expect(parseStlSettings(null)).toEqual(DEFAULT_STL_SETTINGS);
    expect(parseStlSettings('{')).toEqual(DEFAULT_STL_SETTINGS);
    expect(parseStlSettings('[1]')).toEqual(DEFAULT_STL_SETTINGS);
  });

  it('reads what it wrote', () => {
    expect(parseStlSettings(JSON.stringify(CHOSEN))).toEqual(CHOSEN);
  });

  it('takes the default of each field that is invalid and keeps the others', () => {
    const invalid: readonly (readonly [keyof StlSettings, unknown])[] = [
      ['accuracy', 'medium'],
      ['deviation', 0],
      ['deviation', -1],
      ['deviation', '0.1'],
      ['angle', Math.PI / 2],
      ['angle', 0],
      ['format', 'stl'],
      ['files', 'all'],
    ];
    for (const [key, value] of invalid) {
      const parsed = parseStlSettings(JSON.stringify({ ...CHOSEN, [key]: value }));
      expect(parsed).toEqual({ ...CHOSEN, [key]: DEFAULT_STL_SETTINGS[key] });
    }
  });
});

describe('stlAccuracy', () => {
  it('asks for a preset as a fraction of the size of the solids, with its angle', () => {
    for (const preset of ['coarse', 'standard', 'fine'] as const) {
      const { fraction, angle } = STL_PRESETS[preset];
      expect(stlAccuracy({ ...CHOSEN, accuracy: preset })).toEqual({
        deviation: { type: 'relative', fraction },
        angle,
      });
    }
  });

  it('asks for Custom as the deviation in mm, with its angle', () => {
    expect(stlAccuracy(CHOSEN)).toEqual({ deviation: { type: 'absolute', mm: 0.002 }, angle: 0.25 });
  });
});

describe('initialStlSettings and keepStlSettings', () => {
  it('start from the stored choices and store every change', () => {
    const preferences = new MemoryPreferences();
    expect(initialStlSettings(preferences)).toEqual(DEFAULT_STL_SETTINGS);
    expect(initialStlSettings(null)).toEqual(DEFAULT_STL_SETTINGS);
    const ui = createUiStore('en');
    const stop = keepStlSettings(ui, preferences);
    ui.setState({ stlSettings: CHOSEN });
    expect(preferences.read(STL_SETTINGS_KEY)).toBe(JSON.stringify(CHOSEN));
    expect(initialStlSettings(preferences)).toEqual(CHOSEN);
    stop();
    ui.setState({ stlSettings: DEFAULT_STL_SETTINGS });
    expect(initialStlSettings(preferences)).toEqual(CHOSEN);
  });
});

describe('exportStlFiles', () => {
  it('writes the solids into one file named after the part, and tells its triangles and deviation', async () => {
    const { app, environment, context, transport } = await started();
    const settings = { ...DEFAULT_STL_SETTINGS, format: 'ascii' as const };
    const before = app.store.getState().notices.length;
    expect(await exportStlFiles(context, 'Bracket 1/2', SOLIDS, settings)).toBe(true);
    expect(transport.requestsOf('exportStl')).toEqual([
      { type: 'exportStl', bodies: SOLIDS, accuracy: stlAccuracy(settings), format: 'ascii' },
    ]);
    expect(environment.saved).toEqual([{ content: new Uint8Array(6).fill(7), fileName: 'Bracket 1_2.stl' }]);
    const deviation = STL_PRESETS.standard.fraction * 100;
    expect(
      app.store
        .getState()
        .notices.slice(before)
        .map((n) => n.message),
    ).toEqual([{ kind: 'stlWritten', file: 'Bracket 1_2.stl', triangles: 24, deviation }]);
  });

  it('writes each solid into a file of its own named after the part and the solid, one request each', async () => {
    const { environment, context, transport } = await started();
    expect(await exportStlFiles(context, 'Bracket', SOLIDS, CHOSEN)).toBe(true);
    expect(transport.requestsOf('exportStl')).toEqual(
      SOLIDS.map((solid) => ({ type: 'exportStl', bodies: [solid], accuracy: stlAccuracy(CHOSEN), format: 'ascii' })),
    );
    expect(environment.saved.map((file) => file.fileName)).toEqual([
      'Bracket - Body of Extrude 1.stl',
      'Bracket - Lid_Top.stl',
    ]);
  });

  it('saves no file the kernel refuses, and resolves that not every file was written', async () => {
    const { app, environment, context } = await started(refusingTheSecondSolid);
    const before = app.store.getState().notices.length;
    expect(await exportStlFiles(context, 'Bracket', SOLIDS, CHOSEN)).toBe(false);
    expect(environment.saved.map((file) => file.fileName)).toEqual(['Bracket - Body of Extrude 1.stl']);
    const told = app.store.getState().notices.slice(before);
    expect(told.map((n) => n.message.kind)).toEqual(['stlWritten', 'requestFailed']);
  });

  it('tells no file as written that the user did not save, and resolves that not every file was', async () => {
    const { app, environment, context } = await started();
    environment.saving = 'cancelled';
    const before = app.store.getState().notices.length;
    expect(await exportStlFiles(context, 'Bracket', SOLIDS, CHOSEN)).toBe(false);
    expect(environment.saved).toHaveLength(SOLIDS.length);
    expect(app.store.getState().notices.slice(before)).toEqual([]);
  });
});
