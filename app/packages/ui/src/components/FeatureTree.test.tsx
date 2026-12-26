// @vitest-environment jsdom
// Rollback dragging keeps a stable capture target while the bar moves between feature rows; only release commits.
// Consumed sketches and planes stand inside the features that consume them, closed until opened.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { FeatureView, NameId, Request } from '@purrametric/protocol';
import { cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';

import { featureTree } from './FeatureTree';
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
        body: {
          type: 'part',
          part: { ...initial.body.part, rollback: request.body.edit.position },
          views: [],
          around: null,
          translated: null,
        },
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

/**
 * Answers as for the test part, reordered as the kernel reports a sketch on Plane 1 that the extrusion consumes: Plane
 * 1 (consumed by the sketch), Sketch 1 on it (consumed by the extrusion), both hidden, then the extrusion; the marker
 * stands at `rollback`, and moves where an edit sets it.
 */
function consuming(rollback: number): (request: Request) => ScriptedAnswer {
  let marker = rollback;
  return (request) => {
    const body = request.body;
    if (body.type === 'edit' && body.edit.type === 'setRollback') {
      marker = body.edit.position;
    }
    const answered = answer(
      body.type === 'edit' && body.edit.type === 'setRollback'
        ? { ...request, body: { type: 'newPart', quality: null } }
        : request,
    );
    if (answered.kind !== 'ok' || answered.body.type !== 'part') {
      return answered;
    }
    const features = answered.body.part.features;
    const feature = (name: NameId): FeatureView => {
      const found = features.find((f) => f.name === name);
      if (found === undefined) {
        throw new Error('the test part holds the feature');
      }
      return found;
    };
    const plane: FeatureView = { ...feature(17), hidden: true, consumedBy: 10 };
    const sketch: FeatureView = {
      ...feature(10),
      spec: { type: 'sketch', placement: { type: 'on', reference: 17 }, flip: false },
      hidden: true,
      consumedBy: 11,
      drivers: [],
    };
    const part = { ...answered.body.part, features: [plane, sketch, feature(11)], rollback: marker };
    return { ...answered, body: { ...answered.body, part } };
  };
}

/** A sketch named `name` that `consumedBy` consumes, or none. */
function view(name: NameId, consumedBy: NameId | null): FeatureView {
  return {
    name,
    spec: { type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false },
    suppressed: false,
    drivers: [],
    hidden: false,
    consumedBy,
    status: { type: 'ok' },
    warnings: [],
  };
}

/** The tree row named `text`. */
function treeRow(text: string): HTMLElement {
  const found = screen.getAllByRole('treeitem').find((item) => item.textContent === text);
  if (found === undefined) {
    throw new Error(`a row ${text}`);
  }
  return found;
}

/** The names of the rows of features, from the top. */
function featureRows(): (string | null)[] {
  return screen
    .getAllByRole('treeitem')
    .filter((item) => item.closest('[data-feature-index]') !== null)
    .map((item) => item.textContent);
}

/** Clicks the chevron of a row. */
function toggle(item: HTMLElement): void {
  const chevron = item.querySelector('.tree-toggle');
  if (!(chevron instanceof HTMLElement)) {
    throw new Error('the row has a chevron');
  }
  fireEvent.click(chevron);
}

describe('row of a feature', () => {
  it('has its name as the tooltip, so that a name cut off can be read, or why it failed', async () => {
    const { tree } = await treeFixture();
    const rows = Array.from(tree.querySelectorAll<HTMLElement>('[data-feature-index] .tree-row'));
    const failed = rows.filter((row) => row.classList.contains('has-error'));
    expect([rows.length, failed.length]).toEqual([3, 1]);
    for (const row of rows) {
      const name = row.querySelector('.tree-name')?.textContent;
      expect(row.title === name).toBe(!failed.includes(row));
      expect(row.title).not.toBe('');
    }
  });
});

describe('consumed features', () => {
  it('nests each consumed feature inside its consumer, in the order of the features', () => {
    expect(featureTree([])).toEqual([]);
    const plane = view(17, 10);
    const sketch = view(10, 11);
    const other = view(20, 11);
    const extrusion = view(11, null);
    // A consumer the list does not hold leaves the feature at the top.
    const lost = view(21, 99);
    const nested = featureTree([plane, sketch, other, extrusion, lost]);
    expect(nested.map((node) => [node.feature.name, node.index])).toEqual([
      [11, 3],
      [21, 4],
    ]);
    const children = nested[0]?.children ?? [];
    expect(children.map((node) => node.feature.name)).toEqual([10, 20]);
    expect(children[0]?.children.map((node) => node.feature.name)).toEqual([17]);
  });

  it('closes a consumer until its chevron opens it, without selecting it', async () => {
    const { app } = renderShell({ languages: ['en'], answer: consuming(3) });
    await waitFor(() => expect(featureRows()).toEqual(['Extrude 1']));
    const extrusion = treeRow('Extrude 1');
    expect(extrusion.getAttribute('aria-expanded')).toBe('false');
    toggle(extrusion);
    expect(featureRows()).toEqual(['Extrude 1', 'Sketch 1']);
    expect(app.store.getState().selection).toEqual([]);
    const sketch = treeRow('Sketch 1');
    expect(sketch.classList.contains('hidden-feature')).toBe(true);
    expect(sketch.style.paddingLeft).not.toBe(extrusion.style.paddingLeft);
    toggle(sketch);
    expect(featureRows()).toEqual(['Extrude 1', 'Sketch 1', 'Plane 1']);
    expect(treeRow('Plane 1').getAttribute('aria-expanded')).toBeNull();
    fireEvent.click(treeRow('Plane 1'));
    expect(app.store.getState().selection).toEqual([17]);
    toggle(treeRow('Extrude 1'));
    expect(featureRows()).toEqual(['Extrude 1']);
  });

  it('lights a closed consumer when what it consumes is hovered', async () => {
    const { app } = renderShell({ languages: ['en'], answer: consuming(3) });
    await waitFor(() => expect(featureRows()).toEqual(['Extrude 1']));
    app.actions.setHover(17);
    await waitFor(() => expect(treeRow('Extrude 1').classList.contains('hovered')).toBe(true));
    toggle(treeRow('Extrude 1'));
    expect(treeRow('Extrude 1').classList.contains('hovered')).toBe(false);
    expect(treeRow('Sketch 1').classList.contains('hovered')).toBe(true);
  });

  it('keeps the rollback bar between the features at the top and rolls what it covers', async () => {
    const { transport } = renderShell({ languages: ['en'], answer: consuming(1) });
    await waitFor(() => expect(featureRows()).toEqual(['Extrude 1']));
    const tree = screen.getByRole('tree');
    const bar = within(tree).getByRole('separator', { name: 'Rollback bar' });
    expect(bar.parentElement?.dataset['featureIndex']).toBe('2');
    toggle(treeRow('Extrude 1'));
    toggle(treeRow('Sketch 1'));
    expect(treeRow('Extrude 1').classList.contains('rolled')).toBe(true);
    expect(treeRow('Sketch 1').classList.contains('rolled')).toBe(true);
    expect(treeRow('Plane 1').classList.contains('rolled')).toBe(false);

    // Dropped on the lower half of the extrusion, below what it consumes, the bar goes behind the extrusion; on its
    // upper half before everything the extrusion consumes, so that the part rolls back to its start.
    fireEvent.pointerDown(bar, { pointerId: 1, button: 0 });
    move(tree, 2, true);
    fireEvent.pointerUp(tree, { pointerId: 1 });
    await waitFor(() => expect(treeRow('Plane 1').classList.contains('rolled')).toBe(false));
    fireEvent.pointerDown(within(tree).getByRole('separator', { name: 'Rollback bar' }), { pointerId: 1, button: 0 });
    move(tree, 2);
    fireEvent.pointerUp(tree, { pointerId: 1 });
    await waitFor(() => expect(treeRow('Plane 1').classList.contains('rolled')).toBe(true));
    expect(transport.requestsOf('edit')).toEqual([
      { type: 'edit', edit: { type: 'setRollback', position: 3 }, quality: null },
      { type: 'edit', edit: { type: 'setRollback', position: 0 }, quality: null },
    ]);
  });
});
