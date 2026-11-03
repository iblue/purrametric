// @vitest-environment jsdom
// Rollback dragging keeps a stable capture target while the bar moves between feature rows; only release commits.
import { cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { answer, renderShell } from './shell.fixture';

/** The height of a feature row in the layout supplied to the test DOM, in CSS pixels. */
const ROW_HEIGHT = 24;

/** Records the element holding capture while the rendered rollback bar changes parents. */
const capture = vi.fn<(this: Element, pointerId: number) => void>();
const release = vi.fn<(pointerId: number) => void>();

/** Renders the tree and lets rollback edits update the part as the kernel does. */
async function treeFixture() {
  const rendered = renderShell({ languages: ['en'] });
  const tree = await screen.findByRole('tree');
  await waitFor(() => expect(rendered.app.store.getState().part?.features).toHaveLength(3));
  rendered.transport.setScript((request) => {
    if (request.body.type === 'edit' && request.body.edit.type === 'setRollback') {
      const initial = answer({ ...request, body: { type: 'newPart', quality: null } });
      if (initial.kind !== 'ok' || initial.body.type !== 'part') {
        throw new Error('the fixture opens a part');
      }
      return {
        kind: 'ok',
        body: { type: 'part', part: { ...initial.body.part, rollback: request.body.edit.position }, views: [] },
      };
    }
    return answer(request);
  });
  return { ...rendered, tree };
}

/** Points a captured move at the upper or lower half of a feature row. */
function move(tree: HTMLElement, index: number, after = false, pointerId = 1): void {
  const row = tree.querySelector(`[data-feature-index="${index}"] .tree-row`);
  if (!(row instanceof HTMLElement)) {
    throw new Error('the feature row exists');
  }
  Object.assign(document, { elementFromPoint: () => row });
  fireEvent.pointerMove(tree, { pointerId, clientX: 20, clientY: (index + (after ? 0.75 : 0.25)) * ROW_HEIGHT });
}

afterEach(() => {
  cleanup();
  vi.restoreAllMocks();
});

beforeEach(() => {
  capture.mockReset();
  release.mockReset();
  // The test DOM has no pointer capture or layout. The connected capture target is asserted explicitly below.
  Object.assign(Element.prototype, {
    setPointerCapture: capture,
    hasPointerCapture: () => true,
    releasePointerCapture: release,
  });
  vi.spyOn(Element.prototype, 'getBoundingClientRect').mockImplementation(function (this: Element) {
    const index = Number(this.parentElement?.getAttribute('data-feature-index') ?? 0);
    return new DOMRect(0, index * ROW_HEIGHT, 200, ROW_HEIGHT);
  });
});

describe('rollback bar', () => {
  it('crosses several rows in one drag and commits the last position, then reaches the end again', async () => {
    const { tree, app, transport } = await treeFixture();
    const bar = screen.getByRole('separator', { name: 'Rollback bar' });
    fireEvent.pointerDown(bar, { pointerId: 1, button: 0 });
    move(tree, 2);
    expect(capture).toHaveBeenCalledWith(1);
    expect(capture.mock.instances[0]).toBe(tree);
    expect(tree.isConnected).toBe(true);
    expect(bar.isConnected).toBe(false);
    move(tree, 0, false, 2);
    expect(screen.getByRole('separator', { name: 'Rollback bar' }).parentElement?.dataset['featureIndex']).toBe('2');
    move(tree, 0);
    expect(transport.requestsOf('edit')).toHaveLength(0);
    fireEvent.pointerUp(tree, { pointerId: 1 });
    await waitFor(() => expect(app.store.getState().part?.rollback).toBe(0));
    expect(transport.requestsOf('edit')).toEqual([
      { type: 'edit', edit: { type: 'setRollback', position: 0 }, quality: null },
    ]);

    fireEvent.pointerDown(screen.getByRole('separator', { name: 'Rollback bar' }), { pointerId: 1, button: 0 });
    move(tree, 1);
    move(tree, 2, true);
    fireEvent.pointerUp(tree, { pointerId: 1 });
    await waitFor(() => expect(app.store.getState().part?.rollback).toBe(3));
    expect(transport.requestsOf('edit')).toHaveLength(2);
  });

  it('ignores secondary buttons and leaves an unchanged marker alone', async () => {
    const { tree, transport } = await treeFixture();
    const bar = screen.getByRole('separator', { name: 'Rollback bar' });
    fireEvent.pointerDown(bar, { pointerId: 1, button: 2 });
    move(tree, 0);
    fireEvent.pointerUp(tree, { pointerId: 1 });
    expect(capture).not.toHaveBeenCalled();
    fireEvent.pointerDown(bar, { pointerId: 1, button: 0 });
    fireEvent.pointerUp(tree, { pointerId: 1 });
    expect(transport.requestsOf('edit')).toHaveLength(0);
  });

  it.each(['pointerCancel', 'lostPointerCapture'] as const)(
    'abandons a drag on %s without changing the part',
    async (end) => {
      const { tree, transport } = await treeFixture();
      fireEvent.pointerDown(screen.getByRole('separator', { name: 'Rollback bar' }), { pointerId: 1, button: 0 });
      move(tree, 0);
      fireEvent[end](tree, { pointerId: 1 });
      move(tree, 1);
      fireEvent.pointerUp(tree, { pointerId: 1 });
      expect(transport.requestsOf('edit')).toHaveLength(0);
      expect(screen.getByRole('separator', { name: 'Rollback bar' }).parentElement?.dataset['featureIndex']).toBe('3');
    },
  );
});
