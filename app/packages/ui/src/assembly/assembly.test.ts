import type { AssemblyRequest, BomRowView, Revived } from '@purrametric/protocol';
import type { MateDraft } from '@purrametric/store';
import { describe, expect, it, vi } from 'vitest';

import { COMMAND_TAB_PANELS, commandById } from '../commands/registry';
import { currentCommandContext, SEPARATOR } from '../commands/command';
import { documentTabs } from '../components/CommandToolbar';
import { EnvironmentDouble } from '../components/shell.fixture';
import { formatNumber, translate, type Translate } from '../i18n/i18n';
import {
  appHolding,
  assemblyDocument,
  BOLT,
  BRACKET,
  BRACKET_EDGE,
  BRACKET_FACE,
  BRACKET_VERTEX,
  BRACKET_IMAGE,
  editedView,
  EXPLODE,
  MATE,
  MATE_KINDS,
  MIRROR,
  PATTERN,
  PIN,
  startedAssembly,
  VIEW,
} from './assembly.fixture';
import { childOccurrences } from './AssemblyTree';
import { bomCsv, CSV_LINE_END, itemNumbers, rowPart } from './bom';
import {
  ASSEMBLY_OBJECT_MENU,
  componentText,
  COMPONENT_MENU,
  inAssembly,
  MATE_MENU,
  openObjectPage,
  placementMenu,
  selectedMembers,
} from './commands';
import { componentStatus, definitionText, mateReferenceText, occurrenceText, stateMarker } from './labels';
import {
  MATE_A_FIELD,
  MATE_B_FIELD,
  mateDraft,
  matePage,
  matePreviewRequest,
  mateReferences,
  mateSpec,
  newMate,
  NEW_MATE_ANGLE,
  NEW_MATE_DISTANCE,
  offeredMateKinds,
  PAGE_MATE_KINDS,
  withMateKind,
  withMateKinds,
} from './mate-draft';
import {
  AXIS_FIELD,
  basePlaneInto,
  closeAssemblyPage,
  explodeMotion,
  explodeRequest,
  fieldAfterPick,
  firstField,
  FIRST_FIELD,
  gizmoFrame,
  memberInto,
  moveRequest,
  newCircularPattern,
  newLinearPattern,
  openAssemblyPage,
  NEW_SPACING,
  pageComplete,
  pageComponents,
  pageRequest,
  pickableOn,
  pickedInto,
  placeRequest,
  placingDefinition,
  PLANE_FIELD,
  SEEDS_FIELD,
  withSecondDirection,
} from './pages';
import {
  drawnOccurrences,
  emphasizedMembers,
  insertedPose,
  mateComponents,
  placedComponent,
  placedOccurrence,
  shownAssembly,
} from './shown';

const t: Translate = (key, params) => translate('en', key, params);

/** A chosen file of the library entry `Bolt` with the content of `hash`. */
function boltFile(hash: string) {
  return {
    source: { type: 'file', content: '', label: 'Bolt', library: { library: 'Bolt', hash } },
    label: 'Bolt',
  } as const;
}

/** A row of a bill of materials of two of `definition` at `level`. */
function row(level: number, definition: number, volume: number | null): Revived<BomRowView> {
  return { level, definition, quantity: 2, volume };
}

/** The paths of the occurrences drawn, in the order of the placements. */
function drawnPaths(view = VIEW) {
  return drawnOccurrences(assemblyDocument(view)).map((occurrence) => occurrence.path);
}

describe('the assembly the 3D view draws', () => {
  it('draws every occurrence whose definition has meshes, not suppressed, hidden or edited in context', () => {
    expect(drawnPaths()).toEqual([[11], [12], [14, 15], [16], [17]]);
    expect(drawnPaths(editedView([12]))).toEqual([[11], [14, 15], [16], [17]]);
  });

  it('emphasizes the components of the root, hovered before selected, and nothing in the context of an edit', () => {
    const shown = shownAssembly(assemblyDocument(), { selected: [11, 14], hover: 11, focus: null }, null);
    expect(shown.role).toBe('model');
    expect(shown.placements.map((placement) => placement.emphasis)).toEqual(['hover', null, 'selected', null, null]);
    const context = shownAssembly(assemblyDocument(editedView([12])), { selected: [11], hover: 11, focus: null }, null);
    expect(context.role).toBe('context');
    expect(context.placements.every((placement) => placement.emphasis === null)).toBe(true);
  });

  it('draws a component being placed where the kernel will place it, if the document holds its definition', () => {
    const placed = shownAssembly(
      assemblyDocument(),
      { selected: [], hover: null, focus: null },
      { definition: BOLT, at: [1, 2, 3] },
    );
    expect(placed.placements.at(-1)).toMatchObject({
      definition: BOLT,
      emphasis: 'offered',
      pose: { origin: [1, 2, 3] },
    });
    const unknown = shownAssembly(
      assemblyDocument(),
      { selected: [], hover: null, focus: null },
      { definition: null, at: [1, 2, 3] },
    );
    expect(unknown.placements).toHaveLength(5);
  });

  it('gives the placements of the components around the names the open sketch knows their objects by', () => {
    const document = assemblyDocument(editedView([12]));
    const [occurrence] = document.view.occurrences;
    if (occurrence === undefined) {
      throw new Error('the assembly has components');
    }
    const known = new Map([[BRACKET_EDGE, 800]]);
    const shown = shownAssembly(document, { selected: [], hover: null, focus: null }, null, [{ occurrence, known }]);
    expect(shown.placements.map((placement) => placement.known)).toEqual([known, null, null, null]);
  });

  it('places an inserted component at its point, not turned', () => {
    expect(insertedPose([1, 2, 3])).toEqual({ origin: [1, 2, 3], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] });
  });

  it('tells the component of a placement, none in the context of an edit or for the one being placed', () => {
    const document = assemblyDocument();
    expect(placedOccurrence(document, 2)?.path).toEqual([14, 15]);
    expect(placedComponent(document, 2)).toBe(14);
    expect(placedComponent(document, 5)).toBeNull();
    expect(placedComponent(assemblyDocument(editedView([12])), 0)).toBeNull();
    expect(placedComponent(null, 0)).toBeNull();
  });
});

describe('the texts of an assembly', () => {
  it('names a component by its label and instance, an instance by its index, a mirror image as the opposite hand', () => {
    const [first, , , , pin, instance, image] = VIEW.occurrences;
    if (!first || !pin || !instance || !image) {
      throw new Error('the fixture has these occurrences');
    }
    expect(occurrenceText(VIEW, first, t)).toBe('Bracket<1>');
    expect(occurrenceText(VIEW, pin, t)).toBe('Pin<1>');
    expect(occurrenceText(VIEW, instance, t)).toBe('Bracket (2, 1)');
    expect(occurrenceText(VIEW, image, t)).toBe('Bracket (opposite hand)');
    const mirror = VIEW.definitions.find((definition) => definition.id === BRACKET_IMAGE);
    expect(mirror && definitionText(mirror, t)).toBe('Bracket (opposite hand)');
  });

  it('marks a component by its state, an instance or a mirror image not at all', () => {
    const [free, fixed, unsolved, , , instance, image] = VIEW.occurrences;
    if (!free || !fixed || !unsolved || !instance || !image) {
      throw new Error('the fixture has these occurrences');
    }
    expect(stateMarker(free, 'en')).toEqual({ text: 'tree.state.free', tip: t('component.dof.other', { count: '3' }) });
    expect(stateMarker({ ...free, state: { type: 'free', freedom: 1 } }, 'en')?.tip).toBe(
      t('component.dof.one', { count: '1' }),
    );
    expect(stateMarker(fixed, 'en')?.text).toBe('tree.state.fixed');
    expect(stateMarker({ ...free, state: { type: 'free', freedom: 0 } }, 'en')).toBeNull();
    expect(stateMarker({ ...free, state: { type: 'conflict' } }, 'en')?.text).toBe('tree.state.conflict');
    // Before a solve, the flag tells.
    expect(stateMarker(unsolved, 'en')).toEqual({ text: 'tree.state.free', tip: t('tree.state.freeTip') });
    expect(stateMarker({ ...unsolved, fixed: true }, 'en')?.text).toBe('tree.state.fixed');
    expect(stateMarker(instance, 'en')).toBeNull();
    expect(stateMarker(image, 'en')).toBeNull();
  });

  it('says in words the state of a component: the tip of its marker, or fully defined; none for one that follows a seed', () => {
    const [free, fixed, , , , instance, image] = VIEW.occurrences;
    if (!free || !fixed || !instance || !image) {
      throw new Error('the fixture has these occurrences');
    }
    for (const occurrence of [free, fixed, { ...free, state: { type: 'conflict' } as const }]) {
      expect(componentStatus(occurrence, 'en')).toBe(stateMarker(occurrence, 'en')?.tip);
    }
    expect(componentStatus({ ...free, state: { type: 'free', freedom: 0 } }, 'en')).toBe(t('component.fullyDefined'));
    expect(componentStatus(instance, 'en')).toBeNull();
    expect(componentStatus(image, 'en')).toBeNull();
  });

  it('lists the occurrences one level below a path', () => {
    expect(childOccurrences(VIEW, []).map((o) => o.path)).toEqual([[11], [12], [13], [14], [16], [17]]);
    expect(childOccurrences(VIEW, [14]).map((o) => o.path)).toEqual([[14, 15]]);
    expect(childOccurrences(VIEW, [11])).toEqual([]);
  });
});

describe('the pages of an assembly', () => {
  it('start a linear pattern along x and a circular one around z over a full turn', () => {
    const linear = newLinearPattern([11]);
    expect(linear.layout).toMatchObject({ type: 'linear', first: { spacing: NEW_SPACING }, second: null });
    expect(linear.carriers).toEqual([null]);
    const circular = newCircularPattern([11]);
    expect(circular.layout).toMatchObject({ type: 'circular', axis: { type: 'base', axis: 'Z' } });
  });

  it('add and drop the second direction of a linear pattern with its carrier, keeping that of the first', () => {
    const linear = { ...newLinearPattern([11]), carriers: [[14]] };
    const two = withSecondDirection(linear, true);
    expect(two.layout.type === 'linear' && two.layout.second?.direction).toEqual({ type: 'base', axis: 'Y' });
    expect(two.carriers).toEqual([[14], null]);
    expect(withSecondDirection(two, false).carriers).toEqual([[14]]);
    expect(() => withSecondDirection(newCircularPattern([11]), true)).toThrow('second direction');
  });

  it('open with the field that needs a pick first, and let the view pick what the page takes', () => {
    const mirror = { kind: 'mirror', target: null, seeds: [11], plane: null } as const;
    expect(firstField(mirror)).toBe(PLANE_FIELD);
    expect(firstField({ ...mirror, seeds: [] })).toBe(SEEDS_FIELD);
    expect(firstField({ kind: 'move', component: null })).toBeNull();
    expect(pickableOn(mirror, PLANE_FIELD)).toEqual(['placement', 'basePlane']);
    expect(pickableOn({ kind: 'insert', source: null }, null)).toEqual([]);
    const source = { source: { type: 'existing', definition: BOLT }, label: 'Bolt' } as const;
    expect(pickableOn({ kind: 'insert', source }, null)).toContain('placement');
  });

  it('take a component the user placed as the one moved or a seed, any member into a step', () => {
    const move = { kind: 'move', component: null } as const;
    expect(memberInto(move, null, 12, VIEW)).toEqual({ kind: 'move', component: 12 });
    expect(memberInto(move, null, 16, VIEW)).toBeNull();
    const pattern = { kind: 'pattern', target: null, spec: newLinearPattern([11]) } as const;
    const toggled = memberInto(pattern, SEEDS_FIELD, 11, VIEW);
    expect(toggled?.kind === 'pattern' && toggled.spec.seeds).toEqual([]);
    expect(memberInto(pattern, FIRST_FIELD, 12, VIEW)).toBeNull();
    const explode = { kind: 'explode', view: EXPLODE, moved: [] } as const;
    expect(memberInto(explode, null, 16, VIEW)).toEqual({ ...explode, moved: [16] });
  });

  it('skip an instance of the pattern edited that is clicked, whatever field is active, and bring it back', () => {
    const app = appHolding();
    const page = { kind: 'pattern', target: PATTERN, spec: newLinearPattern([11]) } as const;
    const skipped = memberInto(page, SEEDS_FIELD, 16, VIEW);
    expect(skipped?.kind === 'pattern' && skipped.spec.skip).toEqual([{ first: 2, second: 1 }]);
    expect(skipped && memberInto(skipped, FIRST_FIELD, 16, VIEW)).toMatchObject({ spec: { skip: [] } });
    // A click on its face in the view skips it too: the faces of an instance cannot carry the pattern's own direction.
    const face = {
      kind: 'placement',
      placement: 3,
      object: 'face',
      name: 99,
      point: [0, 0, 0],
      local: [0, 0, 0],
    } as const;
    expect(pickedInto(page, FIRST_FIELD, face, app)).toMatchObject({
      spec: { skip: [{ first: 2, second: 1 }], carriers: [null] },
    });
    // A new pattern has no instances yet; another pattern's instance is neither a seed nor skipped.
    expect(memberInto({ ...page, target: null }, SEEDS_FIELD, 16, VIEW)).toBeNull();
    expect(memberInto({ ...page, target: MIRROR }, SEEDS_FIELD, 16, VIEW)).toBeNull();
  });

  it('take a face as a direction or a plane, and a base plane as a plane', () => {
    const app = appHolding();
    const face = {
      kind: 'placement',
      placement: 2,
      object: 'face',
      name: 99,
      point: [0, 0, 0],
      local: [0, 0, 0],
    } as const;
    const pattern = { kind: 'pattern', target: null, spec: newCircularPattern([11]) } as const;
    const onFace = pickedInto(pattern, AXIS_FIELD, face, app);
    expect(onFace?.kind === 'pattern' && onFace.spec.layout.type === 'circular' && onFace.spec.layout.axis).toEqual({
      type: 'on',
      reference: 99,
    });
    expect(onFace?.kind === 'pattern' && onFace.spec.carriers).toEqual([[14, 15]]);
    const mirror = { kind: 'mirror', target: null, seeds: [11], plane: null } as const;
    expect(pickedInto(mirror, PLANE_FIELD, { kind: 'basePlane', plane: 'Top', point: [0, 0, 0] }, app)).toMatchObject({
      plane: { type: 'base', plane: 'Top' },
    });
    expect(pickedInto(mirror, PLANE_FIELD, face, app)).toMatchObject({
      plane: { type: 'on', source: { path: [14, 15], reference: 99 } },
    });
    expect(pickedInto(mirror, SEEDS_FIELD, face, app)).toMatchObject({ seeds: [11, 14] });
  });

  it('place a chosen definition where a click hits, and at the origin on OK', () => {
    const source = { source: { type: 'existing', definition: BOLT }, label: 'Bolt' } as const;
    const page = { kind: 'insert', source } as const;
    const hit = {
      kind: 'placement',
      placement: 0,
      object: 'face',
      name: 3,
      point: [4, 5, 6],
      local: [4, 5, 6],
    } as const;
    expect(placeRequest(page, hit)).toMatchObject({ type: 'insertComponent', at: [4, 5, 6] });
    expect(placeRequest(page, null)).toBeNull();
    expect(placeRequest({ kind: 'insert', source: null }, hit)).toBeNull();
    expect(pageRequest(page)).toMatchObject({ type: 'insertComponent', at: [0, 0, 0] });
  });

  it('send a pattern or a mirror only once it has seeds and a plane; the pages that move send nothing on OK', () => {
    const pattern = { kind: 'pattern', target: null, spec: newLinearPattern([]) } as const;
    expect(pageComplete(pattern)).toBe(false);
    expect(pageRequest({ ...pattern, spec: newLinearPattern([11]) })).toMatchObject({ type: 'addComponentPattern' });
    expect(pageRequest({ ...pattern, target: 20, spec: newLinearPattern([11]) })).toMatchObject({
      type: 'editComponentPattern',
      pattern: 20,
    });
    const mirror = { kind: 'mirror', target: null, seeds: [11], plane: null } as const;
    expect(pageComplete(mirror)).toBe(false);
    expect(pageRequest({ ...mirror, plane: { type: 'base', plane: 'Right' } })).toMatchObject({
      type: 'addComponentMirror',
    });
    expect(pageComplete({ kind: 'move', component: null })).toBe(true);
    expect(pageRequest({ kind: 'move', component: 11 })).toBeNull();
  });

  it('move a component by a shift or a turn, and step an exploded view by a direction and its distance', () => {
    const move = { kind: 'move', component: 11 } as const;
    expect(moveRequest(move, { kind: 'shift', shift: [1, 2, 3] })).toMatchObject({
      motion: { type: 'translate', shift: [1, 2, 3] },
    });
    expect(moveRequest({ kind: 'move', component: null }, { kind: 'shift', shift: [1, 2, 3] })).toBeNull();
    expect(explodeMotion({ kind: 'shift', shift: [0, 3, 4] })).toEqual({
      type: 'translate',
      direction: [0, 0.6, 0.8],
      distance: 5,
    });
    expect(explodeMotion({ kind: 'shift', shift: [0, 0, 0] })).toBeNull();
    const explode = { kind: 'explode', view: EXPLODE, moved: [11] } as const;
    expect(explodeRequest(explode, { type: 'spread', factor: 2 })).toMatchObject({
      type: 'editExplodeStep',
      step: null,
      moved: [{ path: [11], body: null }],
    });
    expect(explodeRequest({ ...explode, moved: [] }, { type: 'spread', factor: 2 })).toBeNull();
  });

  it('find the definition a component being placed will be of: chosen, or the same version of a library entry', () => {
    const existing = { source: { type: 'existing', definition: BRACKET }, label: 'Bracket' } as const;
    expect(placingDefinition(VIEW, existing)).toBe(BRACKET);
    expect(placingDefinition(VIEW, boltFile('abc'))).toBe(BOLT);
    expect(placingDefinition(VIEW, boltFile('other'))).toBeNull();
  });

  it('show what a page holds as selected and stand the handles at the first component it moves', () => {
    expect(pageComponents({ kind: 'explode', view: EXPLODE, moved: [12, 11] })).toEqual([12, 11]);
    expect(gizmoFrame({ kind: 'explode', view: EXPLODE, moved: [12, 11] }, VIEW)?.origin).toEqual([12, 0, 0]);
    expect(gizmoFrame({ kind: 'move', component: null }, VIEW)).toBeNull();
  });
});

/** A click on the face 7 of the placement `placement`. */
const face = (placement: number) =>
  ({ kind: 'placement', placement, object: 'face', name: 7, point: [0, 0, 0], local: [0, 0, 0] }) as const;

/** The base plane Top of the root, clicked. */
const top = { kind: 'basePlane', plane: 'Top', point: [0, 0, 0] } as const;

/** A reference on the face `reference` of the occurrence at `path`, or on the whole occurrence. */
const on = (path: number[], reference: number | null) => ({ type: 'on', source: { path, reference } }) as const;

describe('the page of a mate', () => {
  it('starts coincident without references, and a distance or an angle with its value, all choices reset', () => {
    expect(newMate()).toEqual({
      kind: { type: 'coincident' },
      a: null,
      b: null,
      alignment: null,
      side: null,
      limits: null,
    });
    const chosen: MateDraft = { ...newMate(), alignment: 'aligned', side: 'negative', limits: [1, 2] };
    expect(withMateKind(chosen, 'distance')).toEqual({
      ...newMate(),
      kind: { type: 'distance', distance: NEW_MATE_DISTANCE },
    });
    expect(withMateKind(chosen, 'angle').kind).toEqual({ type: 'angle', angle: NEW_MATE_ANGLE });
    expect(withMateKind(chosen, 'lock').kind).toEqual({ type: 'lock' });
    // The same kind keeps everything.
    expect(withMateKind(chosen, 'coincident')).toBe(chosen);
  });

  it('takes a face or a base plane as a reference, then the second, and for a lock whole components', () => {
    const app = appHolding();
    const page = matePage(null, newMate());
    expect(firstField(page)).toBe(MATE_A_FIELD);
    expect(pickableOn(page, MATE_A_FIELD)).toEqual(['placement', 'placementEdge', 'placementVertex', 'basePlane']);
    const first = pickedInto(page, MATE_A_FIELD, face(0), app);
    expect(first?.kind === 'mate' && first.draft.a).toEqual({ type: 'on', source: { path: [11], reference: 7 } });
    expect(first && fieldAfterPick(first, MATE_A_FIELD)).toBe(MATE_B_FIELD);
    expect(first && firstField(first)).toBe(MATE_B_FIELD);
    const second = first && pickedInto(first, MATE_B_FIELD, top, app);
    expect(second?.kind === 'mate' && second.draft.b).toEqual({
      type: 'assembly',
      base: { type: 'plane', plane: 'Top' },
    });
    expect(second && fieldAfterPick(second, MATE_B_FIELD)).toBe(MATE_B_FIELD);
    // Once both are set, a pick replaces the active one; the field stays.
    const nested = second && pickedInto(second, MATE_A_FIELD, face(2), app);
    expect(nested?.kind === 'mate' && nested.draft.a).toEqual({ type: 'on', source: { path: [14, 15], reference: 7 } });
    expect(nested && fieldAfterPick(nested, MATE_A_FIELD)).toBe(MATE_A_FIELD);
    expect(nested && pageComponents(nested)).toEqual([14]);
    const lock = matePage(null, withMateKind(newMate(), 'lock'));
    expect(pickableOn(lock, MATE_A_FIELD)).toEqual(['placement']);
    expect(pickedInto(lock, MATE_A_FIELD, top, app)).toBeNull();
    const locked = pickedInto(lock, MATE_A_FIELD, face(2), app);
    expect(locked?.kind === 'mate' && locked.draft.a).toEqual({ type: 'on', source: { path: [14], reference: null } });
    expect(memberInto(lock, MATE_B_FIELD, 12, VIEW)).toMatchObject({
      draft: { b: { type: 'on', source: { path: [12], reference: null } } },
    });
    expect(memberInto(page, MATE_A_FIELD, 12, VIEW)).toBeNull();
    expect(basePlaneInto({ kind: 'mirror', target: null, seeds: [], plane: null }, SEEDS_FIELD, 'Top')).toBeNull();
  });

  it('is sent and previewed once both references are set, as a new mate or the edit of its target', () => {
    const [mate] = VIEW.mates;
    if (!mate) {
      throw new Error('the fixture has a mate');
    }
    const half = matePage(null, { ...newMate(), a: mate.spec.a });
    expect([pageRequest(half), matePreviewRequest(half), pageComplete(half)]).toEqual([null, null, false]);
    const draft = mateDraft(mate.spec);
    expect(mateSpec(draft)).toEqual(mate.spec);
    expect(pageRequest(matePage(null, draft))).toEqual({ type: 'addMate', spec: mate.spec, quality: null });
    const edited = matePage(MATE, draft);
    expect(pageRequest(edited)).toEqual({ type: 'editMate', mate: MATE, spec: mate.spec, quality: null });
    expect(matePreviewRequest(edited)).toEqual({ type: 'previewMate', mate: MATE, spec: mate.spec });
    expect(matePreviewRequest({ kind: 'move', component: 11 })).toBeNull();
    expect(pageComponents(edited)).toEqual([11, 12]);
  });

  it('offers the kinds the kernel answers for its pair, keeping a kind the pair supports, else taking the first', () => {
    const [mate] = VIEW.mates;
    if (!mate) {
      throw new Error('the fixture has a mate');
    }
    const { a, b } = mate.spec;
    const page = matePage(null, { ...newMate(), a, b });
    expect(page.offered).toBeNull();
    expect(offeredMateKinds(page)).toEqual(PAGE_MATE_KINDS);
    // Coincident is supported: it stays, and the page offers the pair's kinds in its own order, with the kinds a further
    // role decides (the plane of a symmetric mate, the groove of a width, the second end of a slot, the planes of a
    // hinge), which the kernel cannot answer for a pair.
    const answered = withMateKinds(page, a, b, MATE_KINDS);
    expect(answered).toEqual({ ...page, offered: { a, b, kinds: MATE_KINDS.kinds } });
    expect(answered.kind === 'mate' && offeredMateKinds(answered)).toEqual([
      'coincident',
      'parallel',
      'lock',
      'distance',
      'symmetric',
      'width',
      'slot',
      'hinge',
    ]);
    // Such a kind stays whatever the pair supports.
    const symmetric = matePage(null, { ...withMateKind(newMate(), 'symmetric'), a, b });
    expect(withMateKinds(symmetric, a, b, MATE_KINDS)).toMatchObject({ draft: symmetric.draft });
    // A kind the pair does not support becomes the pair's first, its choices reset as on a change of the kind.
    const tangent = matePage(null, { ...withMateKind(newMate(), 'tangent'), a, b, side: 'negative' });
    const switched = withMateKinds(tangent, a, b, { kinds: ['parallel', 'distance', 'lock'], first: 'distance' });
    expect(switched.kind === 'mate' && switched.draft).toEqual(withMateKind(tangent.draft, 'distance'));
    // A reference picked again is another object, even with the same value: the answer is not for it.
    const repicked = matePage(null, { ...page.draft, b: { ...b } });
    expect(withMateKinds(repicked, a, b, MATE_KINDS)).toBe(repicked);
    expect(offeredMateKinds({ ...repicked, offered: { a, b, kinds: MATE_KINDS.kinds } })).toEqual(PAGE_MATE_KINDS);
    const move = { kind: 'move', component: null } as const;
    expect(withMateKinds(move, a, b, MATE_KINDS)).toBe(move);
  });

  it('names a reference by what it lies on, and shows the components of a selected mate as selected', () => {
    const document = assemblyDocument();
    const bracket = { component: 'Bracket<1>' };
    expect(mateReferenceText(document, on([11], BRACKET_FACE), t)).toBe(t('asm.onFace', bracket));
    expect(mateReferenceText(document, on([11], BRACKET_EDGE), t)).toBe(t('asm.onEdge', bracket));
    expect(mateReferenceText(document, on([11], BRACKET_VERTEX), t)).toBe(t('asm.onVertex', bracket));
    // An object the meshes of its definition do not show is an object of its component.
    expect(mateReferenceText(document, on([11], 99), t)).toBe(t('asm.onObject', bracket));
    expect(mateReferenceText(document, on([14, 15], null), t)).toBe('Pin<1>');
    // What lay on a component that is gone.
    expect(mateReferenceText(document, on([99], BRACKET_FACE), t)).toBe(t('asm.onDeleted'));
    expect(mateReferenceText(document, { type: 'base', path: [99], base: { type: 'origin' } }, t)).toBe(
      t('asm.onDeleted'),
    );
    expect(mateReferenceText(document, { type: 'assembly', base: { type: 'plane', plane: 'Top' } }, t)).toBe(
      t('plane.Top'),
    );
    expect(mateReferenceText(document, { type: 'base', path: [12], base: { type: 'axis', axis: 'X' } }, t)).toBe(
      t('mate.baseOf', { base: t('pattern.worldAxis.X'), component: 'Bracket<2>' }),
    );
    expect(mateReferenceText(document, { type: 'assembly', base: { type: 'origin' } }, t)).toBe(t('mate.origin'));
    expect(mateComponents([on([11], 7), on([11], 8)])).toEqual([11]);
    expect(mateComponents([])).toEqual([]);
    // Every reference of a mate relates its component, the further ones too.
    const coupler = withMateKind({ ...newMate(), a: on([11], 7), b: on([12], 7) }, 'linearCoupler');
    const measured = coupler.kind.type === 'linearCoupler' ? { ...coupler.kind, aReference: on([13], null) } : null;
    expect(measured && mateComponents(mateReferences({ ...coupler, kind: measured }))).toEqual([11, 12, 13]);
    expect(emphasizedMembers(assemblyDocument(), [MATE])).toEqual([MATE, 11, 12]);
    expect(emphasizedMembers(assemblyDocument(), [13])).toEqual([13]);
  });
});

describe('the bill of materials', () => {
  it('numbers the rows by their levels', () => {
    expect(itemNumbers([row(0, 1, 1), row(1, 4, 1), row(1, 4, 1), row(2, 4, 1), row(0, 2, 1)])).toEqual([
      '1',
      '1.1',
      '1.2',
      '1.2.1',
      '2',
    ]);
    expect(itemNumbers([row(0, 1, 1), row(0, 2, 1)])).toEqual(['1', '2']);
    expect(() => itemNumbers([row(1, 1, 1)])).toThrow('at most one level below');
  });

  it('names the part of a row as the tree does, and nothing for a definition the assembly lacks', () => {
    expect(rowPart(VIEW, row(0, BRACKET, 1), t)).toBe('Bracket');
    expect(rowPart(VIEW, row(0, BRACKET_IMAGE, 1), t)).toBe('Bracket (opposite hand)');
    expect(rowPart(VIEW, row(0, 99, 1), t)).toBe('');
  });

  it('writes a line of titles and a line per row, quoting a field with a separator and leaving out no volume', () => {
    const definitions = VIEW.definitions.filter((definition) => definition.id !== PIN);
    definitions.push({ id: PIN, label: 'Pin; long', kind: { type: 'part' }, source: null, failure: null });
    const view = { ...VIEW, definitions };
    const csv = bomCsv(view, [row(0, BRACKET, 1234.5), row(0, PIN, null)], t, 'en');
    expect(csv.split(CSV_LINE_END)).toEqual([
      'Item;Part;Quantity;Volume (mm³)',
      `1;Bracket;2;${formatNumber('en', 1234.5)}`,
      '2;"Pin; long";2;',
      '',
    ]);
  });
});

describe('the commands of an assembly', () => {
  it('lists only commands of the registry on its tab and in its menus', () => {
    for (const id of [
      ...COMMAND_TAB_PANELS.assembly.flatMap((panel) => panel.sections.flat()),
      ...COMPONENT_MENU,
      ...ASSEMBLY_OBJECT_MENU,
      ...MATE_MENU,
    ]) {
      expect(id === SEPARATOR || commandById(id).id === id).toBe(true);
    }
  });

  it('take the members of the root the selection holds, none while a part is edited in context', () => {
    const app = appHolding();
    app.store.setState({ selection: [12, 16, 99] });
    expect(selectedMembers(app.store.getState()).map((o) => o.path)).toEqual([[12], [16]]);
    app.store.setState({ assembly: assemblyDocument(editedView([12])) });
    expect(selectedMembers(app.store.getState())).toEqual([]);
  });

  it('open the menu of a component on it, selected, and on another component in context the menu of its face', () => {
    const app = appHolding();
    expect(placementMenu(app, 1, 7)).toEqual({ commands: COMPONENT_MENU, occurrence: null });
    expect(app.store.getState().selection).toEqual([12]);
    app.store.setState({ assembly: assemblyDocument(editedView([12])) });
    expect(placementMenu(app, 0, 7)).toEqual({
      commands: ['inContextPlane'],
      occurrence: { path: [11], reference: 7 },
    });
  });

  it('run on the assembly as the model only: not on a part, while a part is edited in context or a page is open', async () => {
    const { app, ui } = await startedAssembly();
    const contextOf = () => currentCommandContext(app, ui, new EnvironmentDouble(), null, null, null);
    expect(inAssembly(contextOf())).toBe(true);
    openAssemblyPage(app, ui, { kind: 'move', component: null });
    expect(inAssembly(contextOf())).toBe(false);
    app.actions.closeAssemblyPage();
    app.store.setState({ assembly: assemblyDocument(editedView([11])) });
    expect(inAssembly(contextOf())).toBe(false);
    app.store.setState({ assembly: null });
    expect(inAssembly(contextOf())).toBe(false);
  });

  it('name a component of the root for the pages, none that the assembly lacks', () => {
    const app = appHolding();
    const context = { state: app.store.getState(), t };
    expect(componentText(context, 12)).toBe('Bracket<2>');
    expect(componentText(context, 15)).toBeNull();
    expect(componentText({ state: appHolding(null).store.getState(), t }, 12)).toBeNull();
  });

  it('open the page of a mirror or an exploded view by its name, and none for a component', async () => {
    const { app, ui } = await startedAssembly();
    expect(openObjectPage(app, ui, VIEW, MIRROR)).toBe(true);
    expect(app.store.getState().mode).toMatchObject({
      kind: 'assembly',
      page: { kind: 'mirror', target: MIRROR, seeds: [11] },
    });
    expect(openObjectPage(app, ui, VIEW, EXPLODE)).toBe(true);
    expect(app.store.getState().mode).toMatchObject({ kind: 'assembly', page: { kind: 'explode', view: EXPLODE } });
    expect(openObjectPage(app, ui, VIEW, MATE)).toBe(true);
    expect(app.store.getState().mode).toMatchObject({
      kind: 'assembly',
      page: { kind: 'mate', target: MATE, draft: { kind: { type: 'coincident' }, alignment: 'antiAligned' } },
    });
    expect(openObjectPage(app, ui, VIEW, 11)).toBe(false);
  });

  it('open a new mate, edit, suppress and delete a selected one, and delete components with their mates', async () => {
    const { app, ui, transport } = await startedAssembly();
    const sentOf = (type: AssemblyRequest['type']) =>
      transport
        .requestsOf('assembly')
        .map((body) => body.request)
        .filter((request) => request.type === type);
    const contextOf = () => currentCommandContext(app, ui, new EnvironmentDouble(), null, null, null);
    const enabled = (id: string) => commandById(id).enabled(contextOf());
    commandById('mate').run(contextOf());
    expect(app.store.getState().mode).toMatchObject({ kind: 'assembly', page: { kind: 'mate', target: null } });
    expect(ui.getState().activeField).toBe(MATE_A_FIELD);
    closeAssemblyPage(app, ui);
    app.actions.select([MATE]);
    expect(['editAssemblyObject', 'suppressMate', 'unsuppressMate'].map(enabled)).toEqual([true, true, false]);
    commandById('suppressMate').run(contextOf());
    await vi.waitFor(() =>
      expect(sentOf('suppressMate')).toEqual([{ type: 'suppressMate', mate: MATE, suppressed: true, quality: null }]),
    );
    app.actions.select([MATE, MIRROR]);
    expect(enabled('editAssemblyObject')).toBe(false);
    app.actions.select([11, MATE]);
    commandById('deleteAssemblySelection').run(contextOf());
    await vi.waitFor(() => expect(sentOf('deleteMates')).toHaveLength(1));
    expect(sentOf('deleteComponents')).toEqual([
      { type: 'deleteComponents', components: [11], withMates: false, quality: null },
    ]);
    expect(sentOf('deleteMates')).toEqual([{ type: 'deleteMates', mates: [MATE], quality: null }]);
    app.actions.select([MATE]);
    expect(enabled('deleteWithMates')).toBe(false);
    app.actions.select([12]);
    commandById('deleteWithMates').run(contextOf());
    await vi.waitFor(() => expect(sentOf('deleteComponents')).toHaveLength(2));
    expect(sentOf('deleteComponents').at(1)).toEqual({
      type: 'deleteComponents',
      components: [12],
      withMates: true,
      quality: null,
    });
  });

  it('show the tab of the assembly in place of those of a part', () => {
    expect(documentTabs(true, false)).toEqual(['assembly']);
    expect(documentTabs(true, true)).toEqual(['assembly', 'debug']);
    expect(documentTabs(false, false)).not.toContain('assembly');
  });
});
