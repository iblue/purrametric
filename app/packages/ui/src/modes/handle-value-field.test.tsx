// @vitest-environment jsdom
// The field of the value of a handle: what it shows, how an entry begins and ends, what it applies, and where it stands.
import { type ScriptedAnswer, ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { Request } from '@purrametric/protocol';
import { createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { act, cleanup, render, screen, waitFor } from '@testing-library/react';
import { userEvent } from '@testing-library/user-event';
import { useState } from 'react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, EnvironmentDouble, RAY_HEIGHT, ViewerDouble } from '../components/shell.fixture';
import { UiProvider } from '../context';
import { SPEC_NAMES, SPEC_NUMBERS } from '../features/registry';
import { translate } from '../i18n/i18n';
import { createUiStore } from '../ui-store';
import { type HandleValue, hideHandleValue, showHandleValue } from './handle-value';
import { HandleValueField } from './handle-value-field';
import { HANDLE_LENGTH_PX } from './manipulator';

afterEach(cleanup);

/** The size of the view the field lies in, in CSS pixels: that of a small window. */
const VIEW = { width: 800, height: 600 };

/** The kernel, which gives the expression `10 + 15` its value and refuses every other. */
function evaluating(request: Request): ScriptedAnswer {
  const { body } = request;
  if (body.type === 'evaluate' && body.text === '10 + 15') {
    return {
      kind: 'ok',
      body: { type: 'evaluated', result: { type: 'value', value: 25, quantity: 'length' }, namesVariable: false },
    };
  }
  return answer(request);
}

/** The element of the view with the field over it, as the viewport has them. */
function View() {
  const [view, setView] = useState<HTMLElement | null>(null);
  return (
    <div
      ref={(area) => {
        // The test DOM lays nothing out.
        if (area !== null) {
          Object.defineProperty(area, 'clientWidth', { value: VIEW.width, configurable: true });
          Object.defineProperty(area, 'clientHeight', { value: VIEW.height, configurable: true });
        }
      }}
    >
      <canvas ref={setView} tabIndex={0} aria-label="view" />
      <HandleValueField view={view} />
    </div>
  );
}

/** A view with the value of a handle that moved 12.3456 mm, and what was applied to it. */
async function shown(change: Partial<HandleValue> = {}) {
  const app = createApp({
    transport: new ScriptedTransport(evaluating),
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  await app.actions.start();
  const ui = createUiStore('en');
  const viewer = new ViewerDouble();
  ui.setState({ viewer });
  const applied: number[] = [];
  const value: HandleValue = {
    label: 'handle.moved',
    unit: 'length',
    value: 12.3456,
    range: 'any',
    at: [100, -200, 0],
    apply: (typed) => applied.push(typed),
    ...change,
  };
  render(
    <UiProvider
      app={app}
      ui={ui}
      createViewer={null}
      environment={new EnvironmentDouble()}
      debugger={null}
      partTests={null}
      bugReporter={null}
    >
      <View />
    </UiProvider>,
  );
  act(() => showHandleValue(ui, value));
  const field = screen.getByRole<HTMLInputElement>('textbox', { name: translate('en', value.label) });
  const view = screen.getByLabelText('view');
  act(() => view.focus());
  return { ui, applied, value, field, view, user: userEvent.setup() };
}

describe('the field of the value of a handle', () => {
  it('shows the value rounded in the unit of the field, follows it, and is gone with it', async () => {
    const { ui, field, value } = await shown();
    expect(field.value).toBe('12.35');
    expect(document.activeElement).not.toBe(field);
    act(() => showHandleValue(ui, { ...value, value: 4 }));
    expect(field.value).toBe('4');
    act(() => hideHandleValue(ui));
    expect(screen.queryByRole('textbox')).toBeNull();
  });

  it('takes a number typed with the focus in the view, applies it on Enter and gives the focus back', async () => {
    const { applied, field, view, user } = await shown();
    await user.keyboard('25');
    expect(document.activeElement).toBe(field);
    expect(field.value).toBe('25');
    expect(applied).toEqual([]);
    await user.keyboard('{Enter}');
    expect(applied).toEqual([25]);
    expect(document.activeElement).toBe(view);
  });

  it('takes an angle in degrees', async () => {
    const { applied, user } = await shown({ label: 'handle.turned', unit: 'angle', value: 0.1 });
    await user.keyboard('-90{Enter}');
    expect(applied).toHaveLength(1);
    expect(applied[0]).toBeCloseTo(-Math.PI / 2);
  });

  it('is reached with Tab with its text selected, and leaves the exact value on Enter without an entry', async () => {
    const { applied, field, view, user } = await shown();
    await user.keyboard('{Tab}');
    expect(document.activeElement).toBe(field);
    expect([field.selectionStart, field.selectionEnd]).toEqual([0, field.value.length]);
    await user.keyboard('{Enter}');
    expect(applied).toEqual([]);
    expect(document.activeElement).toBe(view);
  });

  it('drops the entry on Escape and where the focus leaves it', async () => {
    const { applied, field, view, user } = await shown();
    await user.keyboard('99{Escape}');
    expect(field.value).toBe('12.35');
    expect(document.activeElement).toBe(view);
    await user.keyboard('99');
    await user.click(view);
    expect(field.value).toBe('12.35');
    expect(applied).toEqual([]);
  });

  it('keeps an entry outside its range, marked', async () => {
    const { applied, field, user } = await shown({ label: 'handle.scaled', unit: 'factor', range: 'positive' });
    await user.keyboard('0{Enter}');
    expect(field.getAttribute('aria-invalid')).toBe('true');
    expect(document.activeElement).toBe(field);
    expect(applied).toEqual([]);
  });

  it('applies the value of an expression, also where Enter comes before the answer of the kernel', async () => {
    const { applied, user } = await shown();
    await user.keyboard('10 + 15{Enter}');
    await waitFor(() => expect(applied).toEqual([25]));
  });

  it('only shows the value while the drag lasts', async () => {
    const { field, view, user } = await shown({ apply: null });
    await user.keyboard('25');
    expect(field.readOnly).toBe(true);
    expect(document.activeElement).toBe(view);
  });

  it('stands beside the handle, inside the view, and is hidden with a handle behind the camera', async () => {
    const { ui, field, value } = await shown();
    const box = field.closest<HTMLElement>('.handle-value');
    expect(Number.parseFloat(box?.style.left ?? '')).toBeGreaterThan(100 + HANDLE_LENGTH_PX);
    expect(box?.style.top).toBe('200px');
    act(() => showHandleValue(ui, { ...value, at: [VIEW.width - 1, -VIEW.height, 0] }));
    expect(Number.parseFloat(box?.style.left ?? '')).toBeLessThan(VIEW.width);
    expect(Number.parseFloat(box?.style.top ?? '')).toBeLessThan(VIEW.height);
    expect(box?.hidden).toBe(false);
    act(() => showHandleValue(ui, { ...value, at: [0, 0, 2 * RAY_HEIGHT] }));
    expect(box?.hidden).toBe(true);
  });
});
