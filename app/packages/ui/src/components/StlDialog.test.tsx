// @vitest-environment jsdom
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { Request } from '@purrametric/protocol';
import { nameLabel } from '@purrametric/store';
import { cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { STL_PRESETS, STL_SETTINGS_KEY } from '../commands/stl-export';
import { type MessageKey, translate } from '../i18n/i18n';
import { nameVocabulary } from '../i18n/vocabulary';
import { answer, isEnabled, MemoryPreferences, renderShell, titleCommand } from './shell.fixture';

afterEach(cleanup);

/** A text in English. */
const t = (key: MessageKey, params?: Record<string, string | number>) => translate('en', key, params);

/** The solid of the test part. */
const SOLID = 14;

/** The name the tests give the part. */
const PART = 'Bracket 1/2';

/** The shell in English on the test part, unnamed, once the kernel is ready. */
async function unnamed(options: Parameters<typeof renderShell>[0] = {}) {
  const rendered = renderShell({ languages: ['en'], ...options });
  await waitFor(() => expect(rendered.app.store.getState().part).not.toBeNull());
  return rendered;
}

/** The shell in English on the test part, named `PART` in the title bar. */
async function started(options: Parameters<typeof renderShell>[0] = {}) {
  const rendered = await unnamed(options);
  const title = screen.getByTitle(t('title.renameTip'));
  await waitFor(() => expect(title.hasAttribute('disabled')).toBe(false));
  fireEvent.click(title);
  const field = screen.getByRole('textbox', { name: t('title.rename') });
  fireEvent.change(field, { target: { value: PART } });
  fireEvent.keyDown(field, { key: 'Enter' });
  await waitFor(() => expect(rendered.app.store.getState().document.name).toBe(PART));
  return rendered;
}

/** The scripted kernel, which refuses every STL file as too fine. */
function refusing(request: Request): ScriptedAnswer {
  return request.body.type === 'exportStl'
    ? {
        kind: 'failed',
        error: { type: 'refused', error: { code: 'ExportStl.TooFine', objects: [], numbers: [0.25], position: null } },
      }
    : answer(request);
}

/** The scripted kernel, with every Body of the test part a sheet. */
function withoutSolids(request: Request): ScriptedAnswer {
  const scripted = answer(request);
  return scripted.kind === 'ok' && scripted.body.type === 'part'
    ? {
        ...scripted,
        body: {
          ...scripted.body,
          views: scripted.body.views.map((view) => ({
            ...view,
            bodies: view.bodies.map((body) => ({ ...body, solid: false })),
          })),
        },
      }
    : scripted;
}

/** Runs the command of the export as STL from the bar and resolves with its dialog. */
async function openDialog(): Promise<HTMLElement> {
  fireEvent.click(titleCommand(t('command.exportStl')));
  const dialog = await screen.findByRole('dialog');
  expect(within(dialog).getByRole('heading').textContent).toBe(t('stl.title'));
  return dialog;
}

/** The radio button or check box of a label in the dialog. */
function choice(dialog: HTMLElement, label: string): HTMLInputElement {
  const input = within(dialog).getByLabelText(label);
  if (!(input instanceof HTMLInputElement)) {
    throw new Error(`no input for ${label}`);
  }
  return input;
}

/** The label of the solid of the test part, as the dialog and the request name it. */
function solidName(app: ReturnType<typeof renderShell>['app']): string {
  return nameLabel(app.store.getState().names, SOLID, nameVocabulary('en'));
}

describe('The export as STL', () => {
  it('opens with every solid on and the default choices, and writes one binary file named after the part', async () => {
    const { app, environment, transport } = await started();
    const dialog = await openDialog();
    const name = solidName(app);
    expect(choice(dialog, name).checked).toBe(true);
    expect(choice(dialog, t('stl.filesOne')).checked).toBe(true);
    // One solid makes no files of their own.
    expect(choice(dialog, t('stl.filesPerBody')).disabled).toBe(true);
    expect(choice(dialog, t('stl.standard')).checked).toBe(true);
    expect(choice(dialog, t('stl.binary')).checked).toBe(true);
    expect(within(dialog).queryByLabelText(t('stl.deviation'))).toBeNull();
    fireEvent.click(within(dialog).getByRole('button', { name: t('command.exportStl') }));
    await waitFor(() => expect(screen.queryByRole('dialog')).toBeNull());
    expect(transport.requestsOf('exportStl')).toEqual([
      {
        type: 'exportStl',
        bodies: [{ body: SOLID, name }],
        accuracy: { deviation: { type: 'relative', fraction: STL_PRESETS.standard.fraction }, angle: 0.3 },
        format: 'binary',
      },
    ]);
    expect(environment.saved).toEqual([{ content: new Uint8Array(3).fill(7), fileName: 'Bracket 1_2.stl' }]);
    const deviation = `${STL_PRESETS.standard.fraction * 100} ${t('unit.mm')}`;
    expect(
      await screen.findByText(t('notice.stlWritten', { file: 'Bracket 1_2.stl', triangles: 12, deviation })),
    ).toBeDefined();
  });

  it('asks for a deviation of the user in mm and an angle in degrees, as ASCII, and keeps the choices', async () => {
    const preferences = new MemoryPreferences();
    const { transport } = await started({ preferences });
    const dialog = await openDialog();
    fireEvent.click(choice(dialog, t('stl.custom')));
    fireEvent.click(choice(dialog, t('stl.ascii')));
    fireEvent.change(within(dialog).getByLabelText(t('stl.deviation')), { target: { value: '0.05' } });
    fireEvent.change(within(dialog).getByLabelText(t('stl.angle')), { target: { value: '9' } });
    // An angle of a right angle or more is no angle between neighbouring normals: it is not taken, and nothing written.
    fireEvent.change(within(dialog).getByLabelText(t('stl.angle')), { target: { value: '90' } });
    const write = within(dialog).getByRole('button', { name: t('command.exportStl') });
    expect(write).toHaveProperty('disabled', true);
    fireEvent.change(within(dialog).getByLabelText(t('stl.angle')), { target: { value: '9' } });
    fireEvent.click(write);
    await waitFor(() => expect(transport.requestsOf('exportStl')).toHaveLength(1));
    const [request] = transport.requestsOf('exportStl');
    expect(request?.format).toBe('ascii');
    expect(request?.accuracy.deviation).toEqual({ type: 'absolute', mm: 0.05 });
    expect(request?.accuracy.angle).toBeCloseTo((9 * Math.PI) / 180, 12);
    expect(JSON.parse(preferences.read(STL_SETTINGS_KEY) ?? 'null')).toMatchObject({
      accuracy: 'custom',
      deviation: 0.05,
      format: 'ascii',
    });
    // The next export starts from them.
    await waitFor(() => expect(screen.queryByRole('dialog')).toBeNull());
    expect(choice(await openDialog(), t('stl.custom')).checked).toBe(true);
  });

  it('exports nothing without a solid chosen, and closes on Cancel', async () => {
    const { app, transport } = await started();
    const dialog = await openDialog();
    fireEvent.click(choice(dialog, solidName(app)));
    expect(
      within(dialog)
        .getByRole('button', { name: t('command.exportStl') })
        .hasAttribute('disabled'),
    ).toBe(true);
    fireEvent.click(within(dialog).getByRole('button', { name: t('common.cancel') }));
    expect(screen.queryByRole('dialog')).toBeNull();
    expect(transport.requestsOf('exportStl')).toEqual([]);
    expect(app.store.getState().document.name).toBe(PART);
  });

  it('names an unnamed part first, then opens the dialog of its choices', async () => {
    const { app } = await unnamed();
    fireEvent.click(titleCommand(t('command.exportStl')));
    expect(await screen.findByText(t('naming.titleExportStl'))).toBeDefined();
    fireEvent.submit(await screen.findByRole('textbox', { name: t('naming.name') }));
    await waitFor(() => expect(screen.getByRole('heading', { name: t('stl.title') })).toBeDefined());
    expect(within(screen.getByRole('dialog')).getByLabelText(t('stl.standard'))).toBeDefined();
    expect(app.store.getState().document.name).toBe(t('document.defaultName', { number: 1 }));
  });

  it('keeps the dialog open and tells why when the kernel refuses the file', async () => {
    const { environment } = await started({ answer: refusing });
    await openDialog();
    fireEvent.click(within(screen.getByRole('dialog')).getByRole('button', { name: t('command.exportStl') }));
    expect(await screen.findByText(t('error.ExportStl.TooFine', { n0: 0.25 }))).toBeDefined();
    expect(screen.getByRole('dialog')).toBeDefined();
    expect(environment.saved).toEqual([]);
  });

  it('is offered only for a part with a solid', async () => {
    await unnamed({ answer: withoutSolids });
    expect(isEnabled(titleCommand(t('command.exportStl')))).toBe(false);
  });
});
