// Tests of the Freeform feature: its place in the registry, the pick of the target of an edge, what taking an edge out
// of the field does, and the tags of the edges in the 3D view.
import { describe, expect, it } from 'vitest';

import { draggedPage } from '../modes/dragged-page.fixture';
import { newFreeform, withEdge } from './freeform';
import { edgeView } from './freeform.fixture';
import { edgeTags, FREEFORM_FEATURE } from './freeform-feature';
import { FEATURES } from './registry';

/** The field `id` of the page for `spec`. */
function field(spec: ReturnType<typeof newFreeform>, id: string) {
  const found = FREEFORM_FEATURE.fields(spec).find((one) => one.id === id);
  if (found === undefined) {
    throw new Error(`the page has the field ${id}`);
  }
  return found;
}

describe('the registry', () => {
  it('has the feature with the commands Freeform, Rebuild Face and Align on the Surfaces tab', () => {
    expect(FEATURES.freeform).toBe(FREEFORM_FEATURE);
    expect(FREEFORM_FEATURE.commands.map(({ id }) => id)).toEqual(['freeform', 'rebuildFace', 'alignSurface']);
    expect(FREEFORM_FEATURE.tabs).toEqual(['surfaces']);
    expect(FREEFORM_FEATURE.defaultPreview(newFreeform([7]))).toBe('full');
  });
});

describe('the edges brought to others', () => {
  const spec = withEdge(newFreeform([7]), edgeView(13, 2, null), { condition: 'G1', blend: 1 });

  it('await their target before anything else, and no longer once they have it', () => {
    const target = field(spec, 'target0');
    expect(target.vacant?.(spec)).toBe(true);
    const picked = withEdge(spec, edgeView(13, 2, null), { target: { edge: 21, part: 'whole' } });
    expect(target.vacant?.(picked)).toBe(false);
    expect(target.items(picked)).toEqual([{ kind: 'name', name: 21 }]);
  });

  it('are free again without their target', () => {
    const align = field(spec, 'align');
    expect(align.items(spec)).toEqual([{ kind: 'name', name: 13 }]);
    expect(align.remove(spec, { kind: 'name', name: 13 }).edges).toEqual([{ edge: 13, condition: null }]);
  });
});

describe('edgeTags', () => {
  it('are none before the kernel reports the nets', () => {
    const { app, shown } = draggedPage(newFreeform([7]), {});
    expect(shown()).toEqual(newFreeform([7]));
    expect(edgeTags(app.store.getState(), newFreeform([7]))).toEqual([]);
  });
});
