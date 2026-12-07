import type { Revived, SubdElement } from '@purrametric/protocol';
import { subdView } from '@purrametric/protocol/testing';
import { describe, expect, it } from 'vitest';

import {
  applySubdView,
  elementKey,
  EMPTY_SUBD,
  heldSelection,
  selectedOfKind,
  selectionOf,
  toggledElement,
  vertexKeysOf,
  withElements,
} from './subd';
import { cageView, TWO_QUADS, triangleMesh } from './subd.fixture';

const vertex = (number: number, image = 0): Revived<SubdElement> => ({ kind: 'vertex', number, image });
const edge = (number: number, image = 0): Revived<SubdElement> => ({ kind: 'edge', number, image });
const face = (number: number, image = 0): Revived<SubdElement> => ({ kind: 'face', number, image });

describe('the key of an element', () => {
  it('differs for every kind, number and image', () => {
    const keys = [vertex(1), edge(1), face(1), vertex(2), vertex(1, 1), vertex(4_294_967_295, 65_535)].map(elementKey);
    expect(new Set(keys).size).toBe(keys.length);
    expect(keys.every((key) => Number.isSafeInteger(key))).toBe(true);
  });
});

describe('applying the first view', () => {
  const held = applySubdView(EMPTY_SUBD, cageView(TWO_QUADS.points, TWO_QUADS.faces));

  it('holds every element the view lists, with its place, its ends and its corners', () => {
    expect([held.cage.vertices.size, held.cage.edges.size, held.cage.faces.size]).toEqual([6, 7, 2]);
    expect(held.cage.vertices.get(elementKey(vertex(5)))?.position).toEqual([1, 1, 0]);
    const first = held.cage.faces.get(elementKey(face(1)));
    expect(first?.corners).toEqual([1, 2, 5, 4].map((number) => elementKey(vertex(number))));
    // The edge shared by both faces is inner; the others lie on the boundary.
    const flags = [...held.cage.edges.values()].map((entry) => entry.flags & 2);
    expect(flags.filter((boundary) => boundary !== 0)).toHaveLength(6);
  });
});

describe('applying a difference', () => {
  const first = applySubdView(EMPTY_SUBD, cageView(TWO_QUADS.points, TWO_QUADS.faces));

  it('replaces the elements it lists and shares the entries it does not touch', () => {
    const moved = subdView({
      vertices: {
        numbers: Uint32Array.of(5),
        images: Uint32Array.of(0),
        positions: Float32Array.of(1, 1, 3),
        flags: Uint32Array.of(1),
      },
    });
    const next = applySubdView(first, moved);
    expect(next.cage.vertices.get(elementKey(vertex(5)))).toMatchObject({ position: [1, 1, 3], flags: 1 });
    expect(next.cage.vertices.get(elementKey(vertex(4)))).toBe(first.cage.vertices.get(elementKey(vertex(4))));
    expect(next.cage.faces.get(elementKey(face(1)))).toBe(first.cage.faces.get(elementKey(face(1))));
    expect(first.cage.vertices.get(elementKey(vertex(5)))?.position).toEqual([1, 1, 0]);
  });

  it('removes the elements it names, and drops everything first when it resets', () => {
    const removed = applySubdView(first, subdView({ removed: [face(2), edge(7)] }));
    expect([removed.cage.edges.size, removed.cage.faces.size]).toEqual([6, 1]);
    const reset = applySubdView(first, subdView({ reset: true }));
    expect([reset.cage.vertices.size, reset.cage.edges.size, reset.cage.faces.size]).toEqual([0, 0, 0]);
  });

  it('keeps the surface apart from the cage: set by id, removed by id, never reset', () => {
    const shown = applySubdView(first, subdView({ surface: [triangleMesh(7), triangleMesh(8)] }));
    expect([...shown.surface.keys()]).toEqual([7, 8]);
    const changed = applySubdView(shown, subdView({ reset: true, surface: [triangleMesh(7, 2)], removedSurface: [8] }));
    expect([...changed.surface.keys()]).toEqual([7]);
    expect(changed.surface.get(7)?.positions[2]).toBe(2);
  });

  it('holds copies of the meshes, nothing of the envelope they came in', () => {
    const mesh = triangleMesh(7);
    const shown = applySubdView(first, subdView({ surface: [mesh] }));
    expect(shown.surface.get(7)?.positions).not.toBe(mesh.positions);
    expect(shown.surface.get(7)?.positions).toEqual(mesh.positions);
  });

  it('refuses a buffer that is not as long as its numbers', () => {
    const bad = subdView({
      vertices: {
        numbers: Uint32Array.of(5),
        images: Uint32Array.of(0),
        positions: Float32Array.of(1, 1),
        flags: Uint32Array.of(0),
      },
    });
    expect(() => applySubdView(first, bad)).toThrow(/vertex positions/);
  });
});

describe('the elements an element stands for', () => {
  const { cage } = applySubdView(EMPTY_SUBD, cageView(TWO_QUADS.points, TWO_QUADS.faces));

  it('are the vertex itself, the ends of an edge and the corners of a face', () => {
    expect(vertexKeysOf(cage, vertex(3))).toEqual([elementKey(vertex(3))]);
    expect(vertexKeysOf(cage, edge(1))).toEqual([elementKey(vertex(1)), elementKey(vertex(2))]);
    expect(vertexKeysOf(cage, face(2))).toHaveLength(4);
    expect(vertexKeysOf(cage, vertex(99))).toEqual([]);
  });
});

describe('the selection', () => {
  const { cage } = applySubdView(EMPTY_SUBD, cageView(TWO_QUADS.points, TWO_QUADS.faces));

  it('keeps the order of selecting, toggles and extends', () => {
    let selection = selectionOf([vertex(3), face(1)]);
    selection = toggledElement(selection, vertex(1));
    expect([...selection.values()].map((element) => element.number)).toEqual([3, 1, 1]);
    selection = toggledElement(selection, vertex(3));
    expect(selectedOfKind(selection, 'vertex').map((element) => element.number)).toEqual([1]);
    selection = withElements(selection, [vertex(1), edge(2)]);
    expect([...selection.values()].map((element) => element.kind)).toEqual(['face', 'vertex', 'edge']);
  });

  it('drops the elements the cage no longer holds, and is the same selection if none goes', () => {
    const selection = selectionOf([vertex(3), vertex(99), face(1)]);
    const kept = heldSelection(selection, cage);
    expect([...kept.values()].map((element) => element.number)).toEqual([3, 1]);
    expect(heldSelection(kept, cage)).toBe(kept);
  });
});
