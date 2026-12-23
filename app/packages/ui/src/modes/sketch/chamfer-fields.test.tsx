// @vitest-environment jsdom
import { cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { barCommand, renderShell, ViewerDouble } from '../../components/shell.fixture';
import { type MessageKey, translate } from '../../i18n/i18n';

afterEach(cleanup);

/** A text in English, the language the tests render in. */
function t(key: MessageKey): string {
  return translate('en', key);
}

describe('the page of the chamfer tool', () => {
  it('shows the numbers of the way, keeps them across ways, and swaps the sides of an unequal chamfer', async () => {
    const { app } = renderShell({ languages: ['en'], viewer: new ViewerDouble() });
    await waitFor(() => expect(app.store.getState().part).not.toBeNull());
    fireEvent.doubleClick(await screen.findByText(`${t('token.Sketch')} 1`));
    await waitFor(() => expect(app.store.getState().sketch).not.toBeNull());
    fireEvent.click(barCommand(t('tool.chamfer')));
    await screen.findAllByText(t('hint.tool.chamfer'));
    const field = (key: MessageKey) => screen.getByLabelText(t(key));
    const way = (value: string) => fireEvent.change(field('chamfer.measure'), { target: { value } });

    fireEvent.change(field('chamfer.width'), { target: { value: '3' } });
    expect(screen.queryByLabelText(t('chamfer.flip'))).toBeNull();
    way('distances');
    expect(field('chamfer.first')).toHaveProperty('value', '3');
    fireEvent.change(field('chamfer.second'), { target: { value: '5' } });
    fireEvent.click(field('chamfer.flip'));
    way('distanceAngle');
    expect(field('chamfer.width')).toHaveProperty('value', '3');
    fireEvent.change(field('chamfer.angle'), { target: { value: '30' } });
    expect(field('chamfer.angle')).toHaveProperty('value', '30');
    expect(field('chamfer.angle').getAttribute('aria-invalid')).toBe('false');
    way('distances');
    expect(field('chamfer.second')).toHaveProperty('value', '5');
    expect(field('chamfer.flip').getAttribute('aria-pressed')).toBe('true');
  });
});
