// @vitest-environment jsdom
import { cleanup, fireEvent, renderHook } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';

import { useEscape } from './use-escape';

afterEach(cleanup);

describe('useEscape', () => {
  it('calls back on Escape while active, and keeps the key from the page', () => {
    const escaped = vi.fn<() => void>();
    const seen = vi.fn<(event: KeyboardEvent) => void>();
    document.body.addEventListener('keydown', seen);
    renderHook(() => useEscape(true, escaped));
    const event = new KeyboardEvent('keydown', { key: 'Escape', bubbles: true, cancelable: true });
    document.body.dispatchEvent(event);
    document.body.removeEventListener('keydown', seen);
    expect(escaped).toHaveBeenCalledTimes(1);
    expect(event.defaultPrevented).toBe(true);
    expect(seen).not.toHaveBeenCalled();
  });

  it('leaves other keys alone', () => {
    const escaped = vi.fn<() => void>();
    renderHook(() => useEscape(true, escaped));
    fireEvent.keyDown(document.body, { key: 'Enter' });
    expect(escaped).not.toHaveBeenCalled();
  });

  it('does nothing while inactive, and stops when it unmounts', () => {
    const escaped = vi.fn<() => void>();
    const { rerender, unmount } = renderHook(({ active }) => useEscape(active, escaped), {
      initialProps: { active: false },
    });
    fireEvent.keyDown(document.body, { key: 'Escape' });
    expect(escaped).not.toHaveBeenCalled();
    rerender({ active: true });
    unmount();
    fireEvent.keyDown(document.body, { key: 'Escape' });
    expect(escaped).not.toHaveBeenCalled();
  });
});
