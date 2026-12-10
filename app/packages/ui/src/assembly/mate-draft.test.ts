import type { MateKindCode, MateReferenceView, Revived } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { appHolding, MATE_KINDS, VIEW } from './assembly.fixture';
import {
  activeRole,
  firstMateField,
  MATE_A2_FIELD,
  MATE_A3_FIELD,
  MATE_A_FIELD,
  MATE_A_REFERENCE_FIELD,
  MATE_B2_FIELD,
  MATE_B3_FIELD,
  MATE_B_FIELD,
  MATE_B_REFERENCE_FIELD,
  MATE_GROUPS,
  MATE_KIND_GROUPS,
  MATE_PLANE_FIELD,
  mateDraft,
  mateFieldAfterPick,
  matePage,
  matePreviewRequest,
  mateReferences,
  mateRoles,
  mateSpec,
  NEW_COUPLER_RATIO,
  NEW_GEAR_RATIO,
  NEW_PER_REVOLUTION,
  NEW_PITCH,
  newAlong,
  newMate,
  offeredMateGroups,
  offeredMateKinds,
  PAGE_MATE_KINDS,
  roleReferences,
  withMateGroup,
  withMateKind,
  withMateKinds,
  withPicked,
  withRoleReferences,
} from './mate-draft';
import { basePlaneInto, memberInto, pickableOn, pickedInto } from './pages';

/** A reference on the object `reference` of the occurrence at `path`, or on the whole occurrence. */
const on = (path: number[], reference: number | null) => ({ type: 'on', source: { path, reference } }) as const;

/** A click on the object `name` of the kind `object` of the placement `placement`. */
const hit = (placement: number, object: 'face' | 'edge' | 'vertex', name: number) =>
  ({ kind: 'placement', placement, object, name, point: [0, 0, 0], local: [0, 0, 0] }) as const;

/** The draft of a new mate of the kind `kind`. */
const kindOf = (kind: MateKindCode) => withMateKind(newMate(), kind);

/** The fields of the roles of the kind `kind`, in their order. */
const fields = (kind: MateKindCode) => mateRoles(kind).map((role) => role.field);

describe('the kinds of the page of a mate', () => {
  it('are every kind in the order of their groups, each group once in the order of its first kind', () => {
    expect(PAGE_MATE_KINDS).toEqual(Object.keys(MATE_KIND_GROUPS));
    expect(MATE_GROUPS).toEqual(['standard', 'advanced', 'mechanical']);
    // A group's kinds stand together: the groups of the kinds in their order never go back.
    const places = PAGE_MATE_KINDS.map((kind) => MATE_GROUPS.indexOf(MATE_KIND_GROUPS[kind]));
    expect(places).toEqual(places.toSorted((first, second) => first - second));
  });

  it('start with their values and empty further roles, a path free and a coupler in the assembly', () => {
    expect(kindOf('symmetric').kind).toEqual({ type: 'symmetric', plane: null });
    expect(kindOf('width').kind).toEqual({ type: 'width', a2: null, b2: null });
    expect(kindOf('profileCentre').kind).toEqual({ type: 'profileCentre', offset: 0 });
    expect(kindOf('path').kind).toEqual({ type: 'path', further: [], along: { type: 'free' } });
    expect(kindOf('linearCoupler').kind).toEqual({
      type: 'linearCoupler',
      ratio: NEW_COUPLER_RATIO,
      aReference: null,
      bReference: null,
    });
    expect(newAlong('distance')).toEqual({ type: 'distance', distance: 0 });
    expect(newAlong('share')).toEqual({ type: 'share', share: 0 });
    // A further reference goes with its kind; the first two stay.
    const a = on([11], 7);
    const b = on([12], 7);
    const symmetric = { ...kindOf('symmetric'), a, b, kind: { type: 'symmetric', plane: on([13], 3) } } as const;
    expect(withMateKind(symmetric, 'width')).toMatchObject({ a, b, kind: { type: 'width', a2: null, b2: null } });
  });

  it('start the mechanical kinds with their values, none reversed, and their further roles empty', () => {
    expect(kindOf('hinge').kind).toEqual({ type: 'hinge', a2: null, b2: null, a3: null, b3: null, planes: null });
    expect(kindOf('slot').kind).toEqual({ type: 'slot', b2: null, along: { type: 'free' } });
    expect(kindOf('cam').kind).toEqual({ type: 'cam', further: [] });
    expect(kindOf('gear').kind).toEqual({ type: 'gear', ratio: NEW_GEAR_RATIO, reverse: false });
    expect(kindOf('rackPinion').kind).toEqual({
      type: 'rackPinion',
      perRevolution: NEW_PER_REVOLUTION,
      reverse: false,
    });
    expect(kindOf('screw').kind).toEqual({ type: 'screw', pitch: NEW_PITCH, reverse: false });
    expect(kindOf('universalJoint').kind).toEqual({ type: 'universalJoint' });
  });

  it('are offered by group: a group the pair offers no kind of is not offered, and a group takes its first kind', () => {
    const a = on([11], 7);
    const b = on([12], 7);
    const page = matePage(null, { ...newMate(), a, b });
    expect(offeredMateGroups(page)).toEqual(['standard', 'advanced', 'mechanical']);
    expect(withMateGroup(page, 'mechanical').kind.type).toBe('cam');
    expect(withMateGroup(page, 'advanced').kind.type).toBe('profileCentre');
    expect(withMateGroup(page, 'standard')).toBe(page.draft);
    const answered = withMateKinds(page, a, b, MATE_KINDS);
    if (answered.kind !== 'mate') {
      throw new Error('the answer keeps the mate page');
    }
    // The pair answers no advanced or mechanical kind, but symmetric, width, slot and hinge are decided by their
    // further roles.
    expect(offeredMateGroups(answered)).toEqual(['standard', 'advanced', 'mechanical']);
    expect(withMateGroup(answered, 'advanced').kind.type).toBe('symmetric');
    expect(withMateGroup(answered, 'mechanical').kind.type).toBe('slot');
    const lock = withMateKinds(page, a, b, { kinds: ['lock'], first: 'lock' });
    expect(lock.kind === 'mate' && offeredMateKinds(lock)).toEqual(['lock', 'symmetric', 'width', 'slot', 'hinge']);
  });
});

describe('the roles of a mate', () => {
  it('are the two references of every kind, the further roles of the kinds of more sides, whole for a lock', () => {
    for (const kind of ['coincident', 'distance', 'angle', 'profileCentre', 'lock'] as const) {
      expect(fields(kind)).toEqual([MATE_A_FIELD, MATE_B_FIELD]);
    }
    expect(fields('symmetric')).toEqual([MATE_A_FIELD, MATE_B_FIELD, MATE_PLANE_FIELD]);
    expect(fields('width')).toEqual([MATE_A_FIELD, MATE_A2_FIELD, MATE_B_FIELD, MATE_B2_FIELD]);
    expect(fields('path')).toEqual([MATE_A_FIELD, MATE_B_FIELD]);
    expect(fields('linearCoupler')).toEqual([
      MATE_A_FIELD,
      MATE_B_FIELD,
      MATE_A_REFERENCE_FIELD,
      MATE_B_REFERENCE_FIELD,
    ]);
    expect(mateRoles('lock').every((role) => role.whole && role.required)).toBe(true);
    expect(mateRoles('width').map((role) => role.required)).toEqual([true, false, true, true]);
    expect(mateRoles('linearCoupler').map((role) => [role.required, role.whole])).toEqual([
      [true, false],
      [true, false],
      [false, true],
      [false, true],
    ]);
    expect(mateRoles('path').map((role) => role.many)).toEqual([false, true]);
    expect(fields('hinge')).toEqual([
      MATE_A_FIELD,
      MATE_B_FIELD,
      MATE_A2_FIELD,
      MATE_B2_FIELD,
      MATE_A3_FIELD,
      MATE_B3_FIELD,
    ]);
    expect(mateRoles('hinge').map((role) => role.required)).toEqual([true, true, true, true, false, false]);
    expect(fields('slot')).toEqual([MATE_A_FIELD, MATE_B_FIELD, MATE_B2_FIELD]);
    expect(mateRoles('cam').map((role) => role.many)).toEqual([false, true]);
    for (const kind of ['gear', 'rackPinion', 'screw', 'universalJoint'] as const) {
      expect(fields(kind)).toEqual([MATE_A_FIELD, MATE_B_FIELD]);
    }
    // A field the kind has no role for is its first role.
    expect(activeRole(kindOf('coincident'), MATE_PLANE_FIELD).field).toBe(MATE_A_FIELD);
    expect(activeRole(kindOf('coincident'), null).field).toBe(MATE_A_FIELD);
  });

  it('hold their references, which a field the kind has not is not', () => {
    const plane = on([13], 3);
    const symmetric = withRoleReferences(kindOf('symmetric'), MATE_PLANE_FIELD, [plane]);
    expect(roleReferences(symmetric, MATE_PLANE_FIELD)).toEqual([plane]);
    expect(withRoleReferences(symmetric, MATE_PLANE_FIELD, []).kind).toEqual({ type: 'symmetric', plane: null });
    const coincident = kindOf('coincident');
    expect(withRoleReferences(coincident, MATE_PLANE_FIELD, [plane])).toBe(coincident);
    expect(roleReferences(coincident, MATE_PLANE_FIELD)).toEqual([]);
    expect(roleReferences(coincident, 'another')).toEqual([]);
    const width = withRoleReferences(withRoleReferences(kindOf('width'), MATE_A2_FIELD, [on([11], 2)]), MATE_B2_FIELD, [
      on([12], 4),
    ]);
    expect(width.kind).toEqual({ type: 'width', a2: on([11], 2), b2: on([12], 4) });
    const coupler = withRoleReferences(kindOf('linearCoupler'), MATE_B_REFERENCE_FIELD, [on([13], null)]);
    expect(roleReferences(coupler, MATE_B_REFERENCE_FIELD)).toEqual([on([13], null)]);
    expect(roleReferences(coupler, MATE_A_REFERENCE_FIELD)).toEqual([]);
  });

  it('take a pick in place of what a role of one holds, and add or take out a piece of a path', () => {
    const first = on([12], 21);
    const second = on([12], 22);
    const path = withPicked(withPicked(kindOf('path'), MATE_B_FIELD, first), MATE_B_FIELD, second);
    expect(path).toMatchObject({ b: first, kind: { further: [second] } });
    expect(roleReferences(path, MATE_B_FIELD)).toEqual([first, second]);
    // The same piece picked again, as another object of the same value, is taken out; the next one moves up.
    const without = withPicked(path, MATE_B_FIELD, on([12], 21));
    expect(without).toMatchObject({ b: second, kind: { further: [] } });
    const point = withPicked(path, MATE_A_FIELD, on([11], 9));
    expect(withPicked(point, MATE_A_FIELD, on([11], 8)).a).toEqual(on([11], 8));
  });

  it('take the next pick in the first required role still empty, else the role picked into', () => {
    const width = kindOf('width');
    expect(firstMateField(width)).toBe(MATE_A_FIELD);
    const tab = withPicked(width, MATE_A_FIELD, on([11], 1));
    // The second face of a tab is optional: the groove comes next.
    expect(mateFieldAfterPick(tab, MATE_A_FIELD)).toBe(MATE_B_FIELD);
    const groove = withPicked(tab, MATE_B_FIELD, on([12], 2));
    expect(mateFieldAfterPick(groove, MATE_B_FIELD)).toBe(MATE_B2_FIELD);
    expect(firstMateField(groove)).toBe(MATE_B2_FIELD);
    const filled = withPicked(groove, MATE_B2_FIELD, on([12], 3));
    expect(mateFieldAfterPick(filled, MATE_B2_FIELD)).toBe(MATE_B2_FIELD);
    expect(mateFieldAfterPick(filled, MATE_A2_FIELD)).toBe(MATE_A2_FIELD);
    expect(firstMateField(filled)).toBe(MATE_A_FIELD);
    // A path's pieces take every pick once its point is set.
    const path = withPicked(withPicked(kindOf('path'), MATE_A_FIELD, on([11], 9)), MATE_B_FIELD, on([12], 21));
    expect(mateFieldAfterPick(path, MATE_B_FIELD)).toBe(MATE_B_FIELD);
  });

  it('give the spec once the required roles are filled, with every reference the mate relates', () => {
    const a = on([11], 7);
    const b = on([12], 7);
    const plane: Revived<MateReferenceView> = { type: 'assembly', base: { type: 'plane', plane: 'Right' } };
    const symmetric = { ...kindOf('symmetric'), a, b };
    expect(mateSpec(symmetric)).toBeNull();
    expect(matePreviewRequest(matePage(null, symmetric))).toBeNull();
    const complete = withPicked(symmetric, MATE_PLANE_FIELD, plane);
    expect(mateSpec(complete)?.kind).toEqual({ type: 'symmetric', plane });
    expect(mateReferences(complete)).toEqual([a, b, plane]);
    const width = { ...kindOf('width'), a, b };
    expect(mateSpec(width)).toBeNull();
    // The second face of a tab is optional.
    expect(mateSpec(withPicked(width, MATE_B2_FIELD, on([12], 8)))?.kind).toEqual({
      type: 'width',
      a2: null,
      b2: on([12], 8),
    });
    expect(mateSpec({ ...kindOf('path'), a, b })?.kind).toEqual({
      type: 'path',
      further: [],
      along: { type: 'free' },
    });
  });

  it('give a hinge its stops where both are picked, none where neither is, and no spec with one', () => {
    const a = on([11], 7);
    const b = on([12], 7);
    const [planeA, planeB, stopA, stopB] = [on([11], 1), on([12], 2), on([11], 3), on([12], 4)];
    const hinge = { ...kindOf('hinge'), a, b, limits: [0.1, 1] as const };
    expect(mateSpec(hinge)).toBeNull();
    const planes = withPicked(withPicked(hinge, MATE_A2_FIELD, planeA), MATE_B2_FIELD, planeB);
    // Without stops, the hinge has no angle to limit.
    expect(mateSpec(planes)).toMatchObject({
      kind: { type: 'hinge', a2: planeA, b2: planeB, stops: null, planes: null },
      limits: null,
    });
    const one = withPicked(planes, MATE_A3_FIELD, stopA);
    expect(mateSpec(one)).toBeNull();
    const both = withPicked(one, MATE_B3_FIELD, stopB);
    const spec = mateSpec(both);
    expect(spec).toMatchObject({ kind: { stops: [stopA, stopB] }, limits: [0.1, 1] });
    expect(mateReferences(both)).toEqual([a, b, planeA, planeB, stopA, stopB]);
    // An edit opens the hinge with its stops in their roles again.
    expect(spec !== null && mateDraft(spec)).toEqual(both);
  });

  it('give a slot its second end, and a cam its faces in the order they were picked', () => {
    const a = on([11], 7);
    const b = on([12], 7);
    const slot = { ...kindOf('slot'), a, b };
    expect(mateSpec(slot)).toBeNull();
    expect(mateSpec(withPicked(slot, MATE_B2_FIELD, on([12], 8)))?.kind).toEqual({
      type: 'slot',
      b2: on([12], 8),
      along: { type: 'free' },
    });
    const cam = withPicked(withPicked({ ...kindOf('cam'), a }, MATE_B_FIELD, b), MATE_B_FIELD, on([12], 9));
    expect(mateSpec(cam)?.kind).toEqual({ type: 'cam', further: [on([12], 9)] });
    expect(withPicked(cam, MATE_B_FIELD, on([12], 7))).toMatchObject({ b: on([12], 9), kind: { further: [] } });
  });
});

describe('the picks of the page of a mate', () => {
  it('take faces, edges, vertices and base planes into a role of objects, and components into a whole one', () => {
    const app = appHolding();
    const coupler = matePage(null, kindOf('linearCoupler'));
    expect(pickableOn(coupler, MATE_A_FIELD)).toEqual(['placement', 'placementEdge', 'placementVertex', 'basePlane']);
    expect(pickableOn(coupler, MATE_A_REFERENCE_FIELD)).toEqual(['placement']);
    const edge = pickedInto(coupler, MATE_A_FIELD, hit(0, 'edge', 8), app);
    expect(edge?.kind === 'mate' && edge.draft.a).toEqual(on([11], 8));
    // A face picked into a whole role takes its component, as a component in the tree does.
    const measured = pickedInto(coupler, MATE_A_REFERENCE_FIELD, hit(2, 'face', 7), app);
    expect(measured?.kind === 'mate' && measured.draft.kind).toMatchObject({ aReference: on([14], null) });
    expect(memberInto(coupler, MATE_B_REFERENCE_FIELD, 12, VIEW)).toMatchObject({
      draft: { kind: { bReference: on([12], null) } },
    });
    expect(memberInto(coupler, MATE_A_FIELD, 12, VIEW)).toBeNull();
    expect(basePlaneInto(coupler, MATE_A_REFERENCE_FIELD, 'Top')).toBeNull();
    const symmetric = matePage(null, kindOf('symmetric'));
    expect(basePlaneInto(symmetric, MATE_PLANE_FIELD, 'Right')).toMatchObject({
      draft: { kind: { plane: { type: 'assembly', base: { type: 'plane', plane: 'Right' } } } },
    });
    // The pieces of a path: a vertex as its point, edges one after the other.
    const path = matePage(null, kindOf('path'));
    const point = pickedInto(path, MATE_A_FIELD, hit(0, 'vertex', 9), app);
    const piece = point && pickedInto(point, MATE_B_FIELD, hit(1, 'edge', 21), app);
    const pieces = piece && pickedInto(piece, MATE_B_FIELD, hit(1, 'edge', 22), app);
    expect(pieces?.kind === 'mate' && pieces.draft).toMatchObject({
      a: on([11], 9),
      b: on([12], 21),
      kind: { further: [on([12], 22)] },
    });
  });
});
