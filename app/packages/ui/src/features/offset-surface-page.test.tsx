// @vitest-environment jsdom
// The page of an offset surface in the frame: which distances its field takes.
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, barCommand, renderShell, ViewerDouble } from '../components/shell.fixture';
import { type MessageKey, translate } from '../i18n/i18n';

afterEach(cleanup);

/** A text in the language these tests render in. */
const t = (key: MessageKey): string => translate('en', key);

/** The planar face of the test part. */
const FACE = 13;

const isConfirmable = () => document.querySelector('.pm-ok')?.hasAttribute('disabled') === false;

describe('the distance of an offset surface', () => {
  it('may be 0, which copies the faces, and not below', async () => {
    const { app } = renderShell({ viewer: new ViewerDouble(), answer, languages: ['en'] });
    await waitFor(() => expect(app.store.getState().part?.features).not.toHaveLength(0));
    act(() => app.store.setState({ selection: [FACE] }));
    fireEvent.click(screen.getByRole('tab', { name: t('tab.surfaces') }));
    fireEvent.click(barCommand(t('token.OffsetSurface')));
    const field = await screen.findByRole('textbox', { name: t('offsetSurface.distance') });
    const distance = () => {
      const { mode } = app.store.getState();
      return mode.kind === 'editFeature' && mode.draft.spec.type === 'offsetSurface' ? mode.draft.spec.distance : null;
    };

    fireEvent.change(field, { target: { value: '0' } });
    expect(distance()).toBe(0);
    expect(field.getAttribute('aria-invalid')).toBe('false');
    await waitFor(() => expect(isConfirmable()).toBe(true));

    fireEvent.change(field, { target: { value: '-1' } });
    expect(distance()).toBe(0);
    expect(field.getAttribute('aria-invalid')).toBe('true');
    expect(isConfirmable()).toBe(false);
  });
});
