// @vitest-environment jsdom
// The list with icons: what a pointer and the keyboard do to it.
import { cleanup, fireEvent, render, screen } from '@testing-library/react';
import { useState } from 'react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { translate } from '../i18n/i18n';
import { ChoiceField, enteredWholeNumber, ErrorPlaceMark, IconSelectField, type IconSelectOption } from './fields';

// The field needs nothing of the context but the language.
vi.mock('../context', async (original) => ({
  ...(await original<typeof import('../context')>()),
  useTranslate: () => (key: Parameters<typeof translate>[1]) => translate('en', key),
}));

type Mode = 'none' | 'ghost' | 'full';

const OPTIONS: readonly IconSelectOption<Mode>[] = [
  { value: 'none', label: 'preview.none', tip: 'preview.noneTip', icon: 'previewNone' },
  { value: 'ghost', label: 'preview.ghost', tip: 'preview.ghostTip', icon: 'previewGhost' },
  { value: 'full', label: 'preview.full', tip: 'preview.fullTip', icon: 'previewFull' },
];

/** The text of a message in the language of the tests. */
const t = (key: Parameters<typeof translate>[1]) => translate('en', key);

/** Renders the field at `ghost`, reporting changes to `change`, and returns its button. */
function renderField(change: (value: Mode) => void): HTMLElement {
  function Field() {
    const [value, setValue] = useState<Mode>('ghost');
    return (
      <IconSelectField
        label="preview.label"
        value={value}
        options={OPTIONS}
        change={(next) => {
          setValue(next);
          change(next);
        }}
      />
    );
  }
  render(<Field />);
  return screen.getByRole('combobox', { name: t('preview.label') });
}

describe('IconSelectField', () => {
  afterEach(cleanup);

  it('shows the chosen option with its icon and is closed at first', () => {
    const button = renderField(vi.fn<(value: Mode) => void>());
    expect(button.textContent).toBe(t('preview.ghost'));
    expect(button.querySelector('svg')).not.toBeNull();
    expect(button.getAttribute('aria-expanded')).toBe('false');
    expect(screen.queryByRole('listbox')).toBeNull();
  });

  it('lists every option with an icon and chooses by pointer', () => {
    const change = vi.fn<(value: Mode) => void>();
    const button = renderField(change);
    fireEvent.click(button);
    const options = screen.getAllByRole('option');
    expect(options.map((option) => option.textContent)).toEqual([
      t('preview.none'),
      t('preview.ghost'),
      t('preview.full'),
    ]);
    expect(options.every((option) => option.querySelector('svg') !== null)).toBe(true);
    expect(options.map((option) => option.getAttribute('aria-selected'))).toEqual(['false', 'true', 'false']);
    fireEvent.pointerDown(screen.getByRole('option', { name: t('preview.full') }));
    expect(change).toHaveBeenCalledExactlyOnceWith('full');
    expect(screen.queryByRole('listbox')).toBeNull();
    expect(button.textContent).toBe(t('preview.full'));
  });

  it('does not report choosing the option it has', () => {
    const change = vi.fn<(value: Mode) => void>();
    fireEvent.click(renderField(change));
    fireEvent.pointerDown(screen.getByRole('option', { name: t('preview.ghost') }));
    expect(change).not.toHaveBeenCalled();
    expect(screen.queryByRole('listbox')).toBeNull();
  });

  it('opens and moves by the arrow keys, stops at the ends and chooses by Enter or Space', () => {
    const change = vi.fn<(value: Mode) => void>();
    const button = renderField(change);
    fireEvent.keyDown(button, { key: 'ArrowDown' });
    expect(button.getAttribute('aria-expanded')).toBe('true');
    expect(change).not.toHaveBeenCalled();
    fireEvent.keyDown(button, { key: 'ArrowDown' });
    fireEvent.keyDown(button, { key: 'ArrowDown' });
    fireEvent.keyDown(button, { key: 'Enter' });
    expect(change).toHaveBeenLastCalledWith('full');
    fireEvent.keyDown(button, { key: 'ArrowUp' });
    fireEvent.keyDown(button, { key: 'Home' });
    fireEvent.keyDown(button, { key: 'ArrowUp' });
    fireEvent.keyDown(button, { key: ' ' });
    expect(change).toHaveBeenLastCalledWith('none');
  });

  it('closes without a change by Escape and when it loses the focus', () => {
    const change = vi.fn<(value: Mode) => void>();
    const button = renderField(change);
    fireEvent.click(button);
    fireEvent.keyDown(button, { key: 'End' });
    fireEvent.keyDown(button, { key: 'Escape' });
    expect(screen.queryByRole('listbox')).toBeNull();
    fireEvent.click(button);
    fireEvent.blur(button);
    expect(screen.queryByRole('listbox')).toBeNull();
    expect(change).not.toHaveBeenCalled();
  });
});

const noChange = () => undefined;

/** A list of one option, marked or not. */
const choiceField = (invalid: boolean) => (
  <ChoiceField
    label="preview.label"
    value="none"
    options={[{ value: 'none', label: 'preview.none' }]}
    change={noChange}
    invalid={invalid}
  />
);

describe('ChoiceField', () => {
  it('marks the list only where its choice is why the feature failed', () => {
    const { rerender } = render(choiceField(false));
    const list = screen.getByRole('combobox');
    expect(list.className).not.toContain('invalid');
    expect(list.getAttribute('aria-invalid')).toBe('false');
    rerender(choiceField(true));
    expect(list.className).toContain('invalid');
    expect(list.getAttribute('aria-invalid')).toBe('true');
  });
});

describe('enteredWholeNumber', () => {
  it('takes digits alone as a whole number of at least the least value', () => {
    expect(enteredWholeNumber(' 12 ', 1)).toBe(12);
    expect(enteredWholeNumber('1', 1)).toBe(1);
    expect(enteredWholeNumber('0', 1)).toBeNull();
    expect(enteredWholeNumber('2.5', 1)).toBeNull();
    expect(enteredWholeNumber('-3', 1)).toBeNull();
    expect(enteredWholeNumber('', 1)).toBeNull();
    expect(enteredWholeNumber('1e3', 1)).toBeNull();
    expect(enteredWholeNumber('99999999999999999999', 1)).toBeNull();
  });

  it('takes no number above the largest value', () => {
    expect(enteredWholeNumber('100', 3, 100)).toBe(100);
    expect(enteredWholeNumber('101', 3, 100)).toBeNull();
  });
});

describe('ErrorPlaceMark', () => {
  afterEach(cleanup);

  it('underlines the characters of the error after the text before it, shifted by the scroll of the input', () => {
    const { container } = render(<ErrorPlaceMark text="1+*2" place={[2, 3]} scrolled={7} />);
    expect(container.querySelector('.pm-error-chars')?.textContent).toBe('*');
    const line = container.querySelector('.pm-error-place > span');
    expect(line?.textContent).toBe('1+*');
    expect(line instanceof HTMLElement && line.style.transform).toBe('translateX(-7px)');
  });

  it('marks an error at the end of the text as one character after it, and nothing without a place', () => {
    const { container } = render(<ErrorPlaceMark text="10 +" place={[4, 5]} scrolled={0} />);
    expect(container.querySelector('.pm-error-chars')?.textContent).toBe(' ');
    cleanup();
    const none = render(<ErrorPlaceMark text="10" place={null} scrolled={0} />);
    expect(none.container.innerHTML).toBe('');
  });
});
