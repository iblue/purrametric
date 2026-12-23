// @vitest-environment jsdom
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { Request } from '@purrametric/protocol';
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, barCommand, renderShell, ViewerDouble } from '../../components/shell.fixture';
import { type MessageKey, translate } from '../../i18n/i18n';

afterEach(cleanup);

/** A text in English, the language the tests render in. */
function t(key: MessageKey): string {
  return translate('en', key);
}

/** The line of the opened sketch, from its origin to the point 61. */
const LINE = 60;

/** The test kernel, whose opened sketch holds the line. */
function withLine(request: Request): ScriptedAnswer {
  const answered = answer(request);
  if (request.body.type !== 'openSketch' || answered.kind !== 'ok' || answered.body.type !== 'sketch') {
    return answered;
  }
  const { sketch } = answered.body;
  const free = { defined: false, derivation: null, copy: null };
  return {
    ...answered,
    body: {
      ...answered.body,
      sketch: {
        ...sketch,
        points: [...sketch.points, { name: 61, position: [9, 0, 0], ...free }],
        entities: [
          {
            name: LINE,
            geometry: { type: 'line', start: sketch.origin, end: 61 },
            construction: false,
            polylines: [],
            ...free,
          },
        ],
      },
    },
  };
}

/** Opens the sketch of the shell's part. */
async function openSketch() {
  const { app } = renderShell({ languages: ['en'], viewer: new ViewerDouble(), answer: withLine });
  await waitFor(() => expect(app.store.getState().part).not.toBeNull());
  fireEvent.doubleClick(await screen.findByText(`${t('token.Sketch')} 1`));
  await waitFor(() => expect(app.store.getState().sketch).not.toBeNull());
  return app;
}

describe('the page of the mirror tool', () => {
  it('asks for entities until there is something to mirror, then for the line, and goes back', async () => {
    const app = await openSketch();
    fireEvent.click(barCommand(t('tool.mirror')));
    await screen.findByText(t('sketch.mirrorPicks.sources'));
    const next = () => screen.getByRole('button', { name: t('sketch.mirrorPick.line') });
    expect(next()).toHaveProperty('disabled', true);
    // Something selected, the tool asks for the line, and its button goes back to the entities and on again.
    await act(async () => app.actions.select([LINE]));
    await screen.findByText(t('sketch.mirrorPicks.line'));
    fireEvent.click(screen.getByRole('button', { name: t('sketch.mirrorPick.sources') }));
    await screen.findByText(t('sketch.mirrorPicks.sources'));
    fireEvent.click(next());
    await screen.findByText(t('sketch.mirrorPicks.line'));
    // Another tool and back: with the selection it asks for the line again, whatever was chosen before.
    fireEvent.click(screen.getByRole('button', { name: t('sketch.mirrorPick.sources') }));
    fireEvent.click(barCommand(t('tool.line')));
    fireEvent.click(barCommand(t('tool.mirror')));
    await screen.findByText(t('sketch.mirrorPicks.line'));
  });
});
