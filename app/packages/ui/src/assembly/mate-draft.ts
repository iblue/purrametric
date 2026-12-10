// The page of a mate as the commands and the 3D view work with it: the kinds it offers in their groups, the roles of
// each kind (the boxes its references are picked into), what a pick puts into a role, which role takes the next pick,
// and the spec the kernel takes once every required role is filled. The kernel decides which kinds a pair of
// references supports and completes the mate; the page only names what the user chose.
import type {
  AssemblyRequest,
  MateKindCode,
  MateKindView,
  MateReferenceView,
  MateSpec,
  NameId,
  PathAlongView,
  Revived,
} from '@purrametric/protocol';
import { type AssemblyPage, type MateDraft, type MateKindDraft, sameMateReference } from '@purrametric/store';

import type { MessageKey } from '../i18n/i18n';

/** The field of the first reference of a mate. */
export const MATE_A_FIELD = 'mateA';

/** The field of the second reference of a mate; of a path, its pieces. */
export const MATE_B_FIELD = 'mateB';

/** The field of the second face of the tab of a width mate. */
export const MATE_A2_FIELD = 'mateA2';

/** The field of the second face of the groove of a width mate. */
export const MATE_B2_FIELD = 'mateB2';

/** The field of the plane of a symmetric mate. */
export const MATE_PLANE_FIELD = 'matePlane';

/** The field of the occurrence the travel of the first reference of a linear coupler is measured in. */
export const MATE_A_REFERENCE_FIELD = 'mateAReference';

/** The field of the occurrence the travel of the second reference of a linear coupler is measured in. */
export const MATE_B_REFERENCE_FIELD = 'mateBReference';

/** The distance a mate starts with when its kind becomes Distance, in mm: a step the user sees at once. */
export const NEW_MATE_DISTANCE = 10;

/** The angle a mate starts with when its kind becomes Angle: a right angle, in radians. */
export const NEW_MATE_ANGLE = Math.PI / 2;

/** The ratio a linear coupler starts with: the second reference travels as far as the first, the same way. */
export const NEW_COUPLER_RATIO = 1;

/** A group of kinds of mates on the page, as in the earlier application. */
export type MateGroup = 'standard' | 'advanced';

/**
 * The group of every kind of mate. The page offers the kinds in the order of this table, the groups in the order of
 * their first kinds: within Standard and Advanced the order of the earlier application.
 */
export const MATE_KIND_GROUPS: Readonly<Record<MateKindCode, MateGroup>> = {
  coincident: 'standard',
  parallel: 'standard',
  perpendicular: 'standard',
  tangent: 'standard',
  concentric: 'standard',
  lock: 'standard',
  distance: 'standard',
  angle: 'standard',
  profileCentre: 'advanced',
  symmetric: 'advanced',
  width: 'advanced',
  path: 'advanced',
  linearCoupler: 'advanced',
};

/** Whether a text is a kind of mate. */
function isMateKind(kind: string): kind is MateKindCode {
  return kind in MATE_KIND_GROUPS;
}

/** Every kind of mate, in the order the page offers them. */
export const PAGE_MATE_KINDS: readonly MateKindCode[] = Object.keys(MATE_KIND_GROUPS).filter(isMateKind);

/** The groups of the kinds, in the order the page offers them. */
export const MATE_GROUPS: readonly MateGroup[] = [...new Set(PAGE_MATE_KINDS.map((kind) => MATE_KIND_GROUPS[kind]))];

/** A box of the page that takes references of a mate from the view. */
export interface MateRole {
  /** The field the box is, which takes the picks of the view while it is active. */
  readonly field: string;
  readonly label: MessageKey;
  /** What the empty box asks for. */
  readonly hint: MessageKey;
  /** Whether the mate needs the role filled; an optional role is filled only where the user picks into its box. */
  readonly required: boolean;
  /** Whether the role takes components as a whole (a pick on a face takes its component) rather than objects. */
  readonly whole: boolean;
  /** Whether the role takes several references, a pick adding one or taking it out again. */
  readonly many: boolean;
}

/** A required role that takes one object: a face, an edge, a vertex or a base plane. */
function objectRole(field: string, label: MessageKey): MateRole {
  return { field, label, hint: 'mate.refHint', required: true, whole: false, many: false };
}

/** A role that takes one component as a whole, required or not. */
function wholeRole(field: string, label: MessageKey, required: boolean): MateRole {
  const hint = required ? 'mate.refHintLock' : 'mate.refHintOccurrence';
  return { field, label, hint, required, whole: true, many: false };
}

/**
 * The roles of a kind in the order of the page: the first and the second reference, and the further roles of the
 * kinds of more sides (the plane of a symmetric mate; the tab and the groove of a width; the pieces of a path; the
 * reference occurrences of a linear coupler). A lock relates whole components.
 *
 * # Preconditions
 * None.
 */
export function mateRoles(kind: MateKindCode): readonly [MateRole, ...MateRole[]] {
  switch (kind) {
    case 'lock':
      return [wholeRole(MATE_A_FIELD, 'mate.ref.a', true), wholeRole(MATE_B_FIELD, 'mate.ref.b', true)];
    case 'symmetric':
      return [
        objectRole(MATE_A_FIELD, 'mate.ref.a'),
        objectRole(MATE_B_FIELD, 'mate.ref.b'),
        objectRole(MATE_PLANE_FIELD, 'mate.ref.plane'),
      ];
    case 'width':
      return [
        objectRole(MATE_A_FIELD, 'mate.ref.tab'),
        { ...objectRole(MATE_A2_FIELD, 'mate.ref.a2'), required: false },
        objectRole(MATE_B_FIELD, 'mate.ref.groove'),
        objectRole(MATE_B2_FIELD, 'mate.ref.b2'),
      ];
    case 'path':
      return [
        objectRole(MATE_A_FIELD, 'mate.ref.point'),
        { ...objectRole(MATE_B_FIELD, 'mate.ref.path'), hint: 'mate.refHintPath', many: true },
      ];
    case 'linearCoupler':
      return [
        objectRole(MATE_A_FIELD, 'mate.ref.a'),
        objectRole(MATE_B_FIELD, 'mate.ref.b'),
        wholeRole(MATE_A_REFERENCE_FIELD, 'mate.ref.aReference', false),
        wholeRole(MATE_B_REFERENCE_FIELD, 'mate.ref.bReference', false),
      ];
    case 'coincident':
    case 'concentric':
    case 'parallel':
    case 'perpendicular':
    case 'tangent':
    case 'distance':
    case 'angle':
    case 'profileCentre':
      return [objectRole(MATE_A_FIELD, 'mate.ref.a'), objectRole(MATE_B_FIELD, 'mate.ref.b')];
  }
}

/**
 * The role of the draft's kind that takes the picks while `field` is active; its first role where the field is none of
 * the kind's.
 *
 * # Preconditions
 * None.
 */
export function activeRole(draft: MateDraft, field: string | null): MateRole {
  const roles = mateRoles(draft.kind.type);
  return roles.find((role) => role.field === field) ?? roles[0];
}

/** A reference that may be missing, as the list of the references it is. */
function present(reference: Revived<MateReferenceView> | null): readonly Revived<MateReferenceView>[] {
  return reference === null ? [] : [reference];
}

/**
 * The references the role `field` of the draft holds, in their order: none while it is empty or the kind has no such
 * role, the pieces of a path in the order of the path.
 *
 * # Preconditions
 * None.
 */
export function roleReferences(draft: MateDraft, field: string): readonly Revived<MateReferenceView>[] {
  const { kind } = draft;
  switch (field) {
    case MATE_A_FIELD:
      return present(draft.a);
    case MATE_B_FIELD:
      return kind.type === 'path' ? [...present(draft.b), ...kind.further] : present(draft.b);
    case MATE_A2_FIELD:
      return kind.type === 'width' ? present(kind.a2) : [];
    case MATE_B2_FIELD:
      return kind.type === 'width' ? present(kind.b2) : [];
    case MATE_PLANE_FIELD:
      return kind.type === 'symmetric' ? present(kind.plane) : [];
    case MATE_A_REFERENCE_FIELD:
      return kind.type === 'linearCoupler' ? present(kind.aReference) : [];
    case MATE_B_REFERENCE_FIELD:
      return kind.type === 'linearCoupler' ? present(kind.bReference) : [];
    default:
      return [];
  }
}

/**
 * The draft with the role `field` holding `references`: the first of them in a role of one (none for an empty list),
 * all of them, in their order, in the pieces of a path. The draft as it is for a field its kind has no role for.
 *
 * # Preconditions
 * At most one reference for a role of one.
 */
export function withRoleReferences(
  draft: MateDraft,
  field: string,
  references: readonly Revived<MateReferenceView>[],
): MateDraft {
  const [first = null, ...rest] = references;
  const { kind } = draft;
  switch (field) {
    case MATE_A_FIELD:
      return { ...draft, a: first };
    case MATE_B_FIELD:
      return kind.type === 'path' ? { ...draft, b: first, kind: { ...kind, further: rest } } : { ...draft, b: first };
    case MATE_A2_FIELD:
      return kind.type === 'width' ? { ...draft, kind: { ...kind, a2: first } } : draft;
    case MATE_B2_FIELD:
      return kind.type === 'width' ? { ...draft, kind: { ...kind, b2: first } } : draft;
    case MATE_PLANE_FIELD:
      return kind.type === 'symmetric' ? { ...draft, kind: { ...kind, plane: first } } : draft;
    case MATE_A_REFERENCE_FIELD:
      return kind.type === 'linearCoupler' ? { ...draft, kind: { ...kind, aReference: first } } : draft;
    case MATE_B_REFERENCE_FIELD:
      return kind.type === 'linearCoupler' ? { ...draft, kind: { ...kind, bReference: first } } : draft;
    default:
      return draft;
  }
}

/**
 * The draft with `reference` picked into the role active while `field` is (see `activeRole`): it replaces what a role
 * of one holds; a role of several takes it in after the others, or takes it out where it holds it already.
 *
 * # Preconditions
 * None.
 */
export function withPicked(draft: MateDraft, field: string | null, reference: Revived<MateReferenceView>): MateDraft {
  const role = activeRole(draft, field);
  if (!role.many) {
    return withRoleReferences(draft, role.field, [reference]);
  }
  const held = roleReferences(draft, role.field);
  const kept = held.filter((other) => !sameMateReference(other, reference));
  return withRoleReferences(draft, role.field, kept.length < held.length ? kept : [...held, reference]);
}

/**
 * Every reference of the draft, role by role in the order of its kind's roles: those of the components it relates.
 *
 * # Preconditions
 * None.
 */
export function mateReferences(draft: MateDraft): readonly Revived<MateReferenceView>[] {
  return mateRoles(draft.kind.type).flatMap((role) => roleReferences(draft, role.field));
}

/**
 * The role that takes the next pick on the page of the draft after a pick into `field`: the first required role of
 * its kind that is empty, else `field`, so that a pick then replaces what the active box holds or, in the pieces of a
 * path, adds one.
 *
 * # Preconditions
 * None.
 */
export function mateFieldAfterPick(draft: MateDraft, field: string | null): string | null {
  return emptyRequiredRole(draft)?.field ?? field;
}

/**
 * The role whose box takes the picks when the page of the draft opens: the first required role that is empty, else
 * the first role.
 *
 * # Preconditions
 * None.
 */
export function firstMateField(draft: MateDraft): string {
  return emptyRequiredRole(draft)?.field ?? activeRole(draft, null).field;
}

/** The first required role of the draft's kind that holds nothing, if any. */
function emptyRequiredRole(draft: MateDraft): MateRole | null {
  const roles = mateRoles(draft.kind.type);
  return roles.find((role) => role.required && roleReferences(draft, role.field).length === 0) ?? null;
}

/**
 * Whether a kind has a required role beyond the first two references (the plane of a symmetric mate, the second face
 * of a groove): the kernel cannot say from a pair whether the kind holds, so the page offers it whenever the pair is
 * set, and the kernel decides once the role is filled.
 */
function decidedBeyondPair(kind: MateKindCode): boolean {
  return mateRoles(kind).some((role) => role.required && role.field !== MATE_A_FIELD && role.field !== MATE_B_FIELD);
}

/**
 * A new mate: coincident, without references, its alignment and side left to the kernel.
 *
 * # Preconditions
 * None.
 */
export function newMate(): MateDraft {
  return { kind: { type: 'coincident' }, a: null, b: null, alignment: null, side: null, limits: null };
}

/**
 * The page of a mate with `draft`: the edit of the mate `target`, or a new mate without one. The kernel has not been
 * asked which kinds its references support.
 *
 * # Preconditions
 * None.
 */
export function matePage(target: NameId | null, draft: MateDraft): AssemblyPage & { kind: 'mate' } {
  return { kind: 'mate', target, draft, offered: null };
}

/**
 * The kinds the page of a mate offers, in the page's order: those the kernel answered the draft's pair of references
 * supports, and those whose further required roles decide them (see `decidedBeyondPair`); every kind while a reference
 * is missing or the pair is not answered yet.
 *
 * # Preconditions
 * None.
 */
export function offeredMateKinds(page: AssemblyPage & { kind: 'mate' }): readonly MateKindCode[] {
  const { offered, draft } = page;
  return offered === null || offered.a !== draft.a || offered.b !== draft.b
    ? PAGE_MATE_KINDS
    : PAGE_MATE_KINDS.filter((kind) => offered.kinds.includes(kind) || decidedBeyondPair(kind));
}

/**
 * The groups the page of a mate offers kinds of (see `offeredMateKinds`), in their order.
 *
 * # Preconditions
 * None.
 */
export function offeredMateGroups(page: AssemblyPage & { kind: 'mate' }): readonly MateGroup[] {
  const offered = offeredMateKinds(page);
  return MATE_GROUPS.filter((group) => offered.some((kind) => MATE_KIND_GROUPS[kind] === group));
}

/**
 * The draft of the page with a kind of the group `group`: as it is where its kind is of the group, else with the first
 * kind of the group the page offers (see `withMateKind`); as it is where the page offers none.
 *
 * # Preconditions
 * None.
 */
export function withMateGroup(page: AssemblyPage & { kind: 'mate' }, group: MateGroup): MateDraft {
  const { draft } = page;
  if (MATE_KIND_GROUPS[draft.kind.type] === group) {
    return draft;
  }
  const first = offeredMateKinds(page).find((kind) => MATE_KIND_GROUPS[kind] === group);
  return first === undefined ? draft : withMateKind(draft, first);
}

/**
 * The page with the kernel's answer for the pair `a`, `b`: the kinds it supports, which the page then offers (see
 * `offeredMateKinds`), and `first`, the kind a mate of the pair takes first. The kind stays where the page offers it,
 * else it becomes `first` (with the choices `withMateKind` resets). The page as it is if it is no longer a mate page
 * with that pair: the answer is for a pair the user has since replaced.
 *
 * # Preconditions
 * `first` is one of `kinds`.
 */
export function withMateKinds(
  page: AssemblyPage,
  a: Revived<MateReferenceView>,
  b: Revived<MateReferenceView>,
  answer: { readonly kinds: readonly MateKindCode[]; readonly first: MateKindCode },
): AssemblyPage {
  if (page.kind !== 'mate' || page.draft.a !== a || page.draft.b !== b) {
    return page;
  }
  const { kinds, first } = answer;
  const { type } = page.draft.kind;
  const draft = kinds.includes(type) || decidedBeyondPair(type) ? page.draft : withMateKind(page.draft, first);
  return { ...page, draft, offered: { a, b, kinds } };
}

/**
 * The draft of an existing mate, to edit: its kind and references, and the alignment and side it was completed with.
 *
 * # Preconditions
 * None.
 */
export function mateDraft(spec: Revived<MateSpec>): MateDraft {
  return { ...spec };
}

/**
 * Where a path mate holds its point in the mode `mode`, as the mode starts: anywhere, or at the start of the path.
 *
 * # Preconditions
 * None.
 */
export function newPathAlong(mode: PathAlongView['type']): Revived<PathAlongView> {
  switch (mode) {
    case 'free':
      return { type: 'free' };
    case 'distance':
      return { type: 'distance', distance: 0 };
    case 'share':
      return { type: 'share', share: 0 };
  }
}

/**
 * The kind `kind` as a new mate's page starts it: a distance or an angle with `NEW_MATE_DISTANCE` or `NEW_MATE_ANGLE`,
 * a linear coupler with `NEW_COUPLER_RATIO` in the assembly, a profile centre without offset, a path of one piece where
 * the point is free; further references empty.
 */
function newKind(kind: MateKindCode): MateKindDraft {
  switch (kind) {
    case 'distance':
      return { type: 'distance', distance: NEW_MATE_DISTANCE };
    case 'angle':
      return { type: 'angle', angle: NEW_MATE_ANGLE };
    case 'symmetric':
      return { type: 'symmetric', plane: null };
    case 'width':
      return { type: 'width', a2: null, b2: null };
    case 'profileCentre':
      return { type: 'profileCentre', offset: 0 };
    case 'path':
      return { type: 'path', further: [], along: newPathAlong('free') };
    case 'linearCoupler':
      return { type: 'linearCoupler', ratio: NEW_COUPLER_RATIO, aReference: null, bReference: null };
    case 'coincident':
    case 'concentric':
    case 'parallel':
    case 'perpendicular':
    case 'tangent':
    case 'lock':
      return { type: kind };
  }
}

/**
 * The draft with the kind `kind` as a new mate starts it (see `newKind`): the first and second references stay, the
 * further references of the former kind go; the alignment and side go back to the kernel's choice, which depends on
 * the kind; limits stay only on the same kind. The draft as it is for its own kind.
 *
 * # Preconditions
 * None.
 */
export function withMateKind(draft: MateDraft, kind: MateKindCode): MateDraft {
  if (kind === draft.kind.type) {
    return draft;
  }
  return { ...draft, kind: newKind(kind), alignment: null, side: null, limits: null };
}

/** The kind of the kernel's a draft's kind is once its required further references are set; none before. */
function kindView(kind: MateKindDraft): Revived<MateKindView> | null {
  switch (kind.type) {
    case 'symmetric':
      return kind.plane === null ? null : { ...kind, plane: kind.plane };
    case 'width':
      return kind.b2 === null ? null : { ...kind, b2: kind.b2 };
    case 'coincident':
    case 'concentric':
    case 'parallel':
    case 'perpendicular':
    case 'tangent':
    case 'distance':
    case 'angle':
    case 'lock':
    case 'profileCentre':
    case 'path':
    case 'linearCoupler':
      return kind;
  }
}

/**
 * The spec of a mate the kernel takes from a draft, or none while a required role is empty.
 *
 * # Preconditions
 * None.
 */
export function mateSpec(draft: MateDraft): Revived<MateSpec> | null {
  const { a, b, limits } = draft;
  const kind = kindView(draft.kind);
  return a === null || b === null || kind === null
    ? null
    : { ...draft, kind, a, b, limits: limits === null ? null : [limits[0], limits[1]] };
}

/**
 * The request that previews the mate of a page whose required roles are filled: the poses the kernel finds with it,
 * without a step; none on another page or while a required role is empty.
 *
 * # Preconditions
 * None.
 */
export function matePreviewRequest(page: AssemblyPage): Revived<AssemblyRequest> | null {
  const spec = page.kind === 'mate' ? mateSpec(page.draft) : null;
  return page.kind === 'mate' && spec !== null ? { type: 'previewMate', mate: page.target, spec } : null;
}
