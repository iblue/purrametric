// The extrude feature: the profile of a sketch extruded along the normal of its plane or along the direction a picked
// object gives, from the plane of the sketch or one offset from it, with how far (blind, up to the next body, a face, a
// body or a vertex with an offset from it, through all on one or both sides, symmetric, or two sides), the sense of
// the direction, a draft of each side of a solid, and what it builds: solids from regions, with what happens to them
// (a new body, added to, removed from or intersected with bodies of a scope), or sheets from the contours of regions
// and curves. Cutting is an extrusion that removes, chosen as its operation, and a surface is an extrusion that builds
// sheets: there is neither a feature nor a command of their own, so that references to the extrusion's faces survive
// switching between them. The regions of a Surface Sketch extrude along the normals of its Faces by a depth: their
// page offers nothing that needs the plane of a sketch.
import type {
  Draft,
  EndCondition,
  ExtrudeExtent,
  ExtrudeStart,
  FeatureParameter,
  OfTwo,
  Revived,
} from '@purrametric/protocol';
import { type AppState, inputView, sketchOfRegion, startsReversed, surfaceSketchOfRegion } from '@purrametric/store';
import type { ReactNode } from 'react';

import { command, inModel, key } from '../commands/command';
import { useAppState, useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  DirectionToggle,
  MeasureField,
  Section,
  SelectionBox,
} from './fields';
import {
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  openPage,
  pickedBody,
  type PickedItem,
  type SelectionField,
  type SpecOf,
  ON_BOTH_TABS,
} from './feature-module';
import { axisChoiceField } from './pattern';
import { pickedChoice, pickedPoint } from './plane-choice';
import {
  type CurvePickKind,
  newResult,
  OperationSection,
  profileComplete,
  profileFields,
  ProfileSection,
  type ResultKind,
  scopeField,
  profilePreview,
  selectedProfile,
  tabResultKind,
  withResultKind,
  resultNumbers,
  ThinSection,
} from './tool-body';

type ExtrudeSpec = SpecOf<'extrude'>;
type Extent = Revived<ExtrudeExtent>;
type End = Revived<EndCondition>;

/**
 * The length of a new extrusion in millimetres: visible against a sketch of usual size (tens of millimetres) without
 * reaching far beyond it.
 */
export const DEFAULT_EXTRUDE_LENGTH = 10;

/** How one end is chosen: as the kinds of end the kernel has. */
export type EndKind = End['type'];

/**
 * How the extent is chosen on the page: one side by the kind of its end, through all on both sides, symmetric, or two
 * sides. Through all on both sides is two sides, each through all: the kernel has no symmetric extent through all,
 * since the end of a side through all is no dimension of the design. The page shows such an extent as through all on
 * both sides however it was chosen, so that one extent has one kind.
 */
export type ExtentKind = EndKind | 'throughAllBoth' | 'symmetric' | 'twoSides';

/**
 * The angle of a new draft on the wire, in radians: 3°, a draft common for parts that leave a mould.
 */
export const DEFAULT_DRAFT_ANGLE = (3 * Math.PI) / 180;

/** A new draft: by the default angle, inward as a draft is by default. */
const NEW_DRAFT: Draft = { angle: DEFAULT_DRAFT_ANGLE, outward: false };

/**
 * The parameters with the extent `extent`: the second draft kept where the extent has two sides, gone otherwise, since
 * only two sides have a second.
 *
 * # Preconditions
 * None.
 */
export function withExtent(spec: ExtrudeSpec, extent: Extent): ExtrudeSpec {
  return { ...spec, extent, secondDraft: extent.type === 'twoSides' ? spec.secondDraft : null };
}

/** How the start of an extrusion is chosen: as the kinds of start the kernel has. */
export type StartKind = ExtrudeStart['type'];

const START_OPTIONS: readonly ChoiceOption<StartKind>[] = [
  { value: 'sketch', label: 'extrude.start.sketch' },
  { value: 'offset', label: 'extrude.start.offset' },
];

/** The start from the plane of the sketch. */
const FROM_SKETCH: ExtrudeStart = { type: 'sketch' };

/**
 * The start after the user chose another kind: an offset by the default length, so that the start plane is seen apart
 * from the sketch; the start unchanged where the kind is the same.
 *
 * # Preconditions
 * None.
 */
export function withStartKind(start: ExtrudeStart, kind: StartKind): ExtrudeStart {
  if (start.type === kind) {
    return start;
  }
  return kind === 'offset' ? { type: 'offset', distance: DEFAULT_EXTRUDE_LENGTH } : FROM_SKETCH;
}

/** The kinds of ends up to an object the user picks, each with a selection field per end (see `endField`). */
export type PickedEndKind = Extract<EndKind, 'upToFace' | 'upToBody' | 'upToVertex'>;

const PICKED_ENDS: readonly PickedEndKind[] = ['upToFace', 'upToBody', 'upToVertex'];

/** Whether an end of the kind `kind` goes up to an object the user picks. */
function isPicked(kind: ExtentKind): kind is PickedEndKind {
  return PICKED_ENDS.some((picked) => picked === kind);
}

const END_OPTIONS: readonly ChoiceOption<EndKind>[] = [
  { value: 'blind', label: 'extent.blind' },
  { value: 'upToNext', label: 'extrude.extent.upToNext' },
  { value: 'upToFace', label: 'extrude.extent.upToFace' },
  { value: 'upToBody', label: 'extrude.extent.upToBody' },
  { value: 'upToVertex', label: 'extrude.extent.upToVertex' },
  { value: 'throughAll', label: 'extent.throughAll' },
];

const EXTENT_OPTIONS: readonly ChoiceOption<ExtentKind>[] = [
  ...END_OPTIONS,
  { value: 'throughAllBoth', label: 'extrude.extent.throughAllBoth' },
  { value: 'symmetric', label: 'extent.symmetric' },
  { value: 'twoSides', label: 'extent.twoSides' },
];

/**
 * The kinds of end at which the kernel cuts the extruded body where it meets bodies. A sheet has no such end: it ends
 * where its profile arrives after a length, so the page does not offer them while the extrusion builds sheets.
 */
const CUTTING_ENDS: ReadonlySet<ExtentKind> = new Set<ExtentKind>(['upToNext', 'upToBody']);

/** Whether an end of the kind `kind` cuts the extruded body at bodies (see `CUTTING_ENDS`). */
function cuts(kind: ExtentKind): boolean {
  return CUTTING_ENDS.has(kind);
}

/**
 * The options of `options` an extrusion that builds `result` can take: all for solids, those that are no cutting ends
 * for sheets.
 *
 * # Preconditions
 * None.
 */
export function optionsFor<T extends ExtentKind>(
  options: readonly ChoiceOption<T>[],
  result: ResultKind,
): readonly ChoiceOption<T>[] {
  return result === 'surface' ? options.filter((option) => !cuts(option.value)) : options;
}

/** An end through all: the kernel derives its length from the bodies the extrusion acts on. */
const THROUGH_ALL: End = { type: 'throughAll' };

/** Through all on both sides: two sides, each through all (see `ExtentKind`). */
const THROUGH_ALL_BOTH: Extent = { type: 'twoSides', first: THROUGH_ALL, second: THROUGH_ALL };

/** Whether an extent goes through all on both sides. */
function isThroughAllBoth(extent: Extent): boolean {
  return extent.type === 'twoSides' && extent.first.type === 'throughAll' && extent.second.type === 'throughAll';
}

/** An end up to the next body at its faces: the kernel finds the faces the profile meets. */
const UP_TO_NEXT: End = { type: 'upToNext', offset: 0 };

/** An end up to an object: of the next body, a face, a body or a vertex, each with its offset. */
type ObjectEnd = Extract<End, { readonly offset: number }>;

/** Whether `end` goes up to an object, which it may end before or beyond by an offset. */
function isObjectEnd(end: End | null): end is ObjectEnd {
  return end !== null && end.type !== 'blind' && end.type !== 'throughAll';
}

/**
 * The offset of an end up to an object; 0, the object itself, for any other end and for none.
 *
 * # Preconditions
 * None.
 */
export function offsetOf(end: End | null): number {
  return isObjectEnd(end) ? end.offset : 0;
}

/** A length the extent has, to keep when its kind changes. */
function lengthOf(extent: Extent): number {
  if (extent.type === 'symmetric') {
    return extent.length;
  }
  const ends = extent.type === 'oneSide' ? [extent.end] : [extent.first, extent.second];
  for (const end of ends) {
    if (end.type === 'blind') {
      return end.length;
    }
  }
  return DEFAULT_EXTRUDE_LENGTH;
}

/**
 * The extent after the user chose another kind. An extent up to a face, a body or a vertex keeps the extent it has until
 * the object is picked, as a blind one if it was not one-sided: the parameters have no extent waiting for its object, so
 * the page awaits the object's field instead (see `awaitedEnds`).
 */
export function withExtentKind(extent: Extent, kind: ExtentKind): Extent {
  const length = lengthOf(extent);
  const blind: End = { type: 'blind', length };
  switch (kind) {
    case 'blind':
      return { type: 'oneSide', end: blind };
    case 'upToFace':
    case 'upToBody':
    case 'upToVertex':
      return extent.type === 'oneSide' ? extent : { type: 'oneSide', end: blind };
    case 'upToNext':
      return { type: 'oneSide', end: UP_TO_NEXT };
    case 'throughAll':
      return { type: 'oneSide', end: THROUGH_ALL };
    case 'throughAllBoth':
      return THROUGH_ALL_BOTH;
    case 'symmetric':
      return { type: 'symmetric', length };
    case 'twoSides':
      return { type: 'twoSides', first: extent.type === 'oneSide' ? extent.end : blind, second: blind };
  }
}

/** The ends of an extent: the one end of one side, or the first and the second of two. */
type EndSlot = 'end' | 'first' | 'second';

const END_SLOTS: readonly EndSlot[] = ['end', 'first', 'second'];

/** The id of the selection field of the object the end at `slot` goes up to while it is of the kind `kind`. */
export function endFieldId(slot: EndSlot, kind: PickedEndKind): string {
  return `${slot}.${kind}`;
}

/** The kind of the end at `slot` whose object the draft awaits, if any. */
function awaitedKind(slot: EndSlot, awaiting: readonly string[]): PickedEndKind | null {
  return PICKED_ENDS.find((kind) => awaiting.includes(endFieldId(slot, kind))) ?? null;
}

/**
 * The fields the page awaits after the user chose the extent kind `kind`: that of the object of a one-sided extent up
 * to a face, a body or a vertex until the object is picked, else none.
 */
export function awaitedEnds(extent: Extent, kind: ExtentKind): readonly string[] {
  return isPicked(kind) && endAt(extent, 'end')?.type !== kind ? [endFieldId('end', kind)] : [];
}

/**
 * How an end is chosen on the page: up to an object while the draft awaits its field (the end is as before until the
 * object is picked), else as the parameters have it.
 */
export function endKind(extent: Extent, slot: EndSlot, awaiting: readonly string[]): EndKind {
  return awaitedKind(slot, awaiting) ?? endAt(extent, slot)?.type ?? 'blind';
}

/**
 * How the extent is chosen on the page: as the parameters have it (two sides each through all as through all on both
 * sides), or up to an object while the draft awaits the object of a one-sided extent.
 */
export function extentKind(extent: Extent, awaiting: readonly string[]): ExtentKind {
  if (extent.type === 'oneSide') {
    return endKind(extent, 'end', awaiting);
  }
  return isThroughAllBoth(extent) ? 'throughAllBoth' : extent.type;
}

/** The fields of the objects of every end, by id. */
const END_FIELD_IDS: ReadonlySet<string> = new Set(
  END_SLOTS.flatMap((slot) => PICKED_ENDS.map((kind) => endFieldId(slot, kind))),
);

/** The awaited fields with those of the ends of the extent replaced by `ends`. */
function withAwaitedEnds(awaiting: readonly string[], ends: readonly string[]): readonly string[] {
  return [...awaiting.filter((id) => !END_FIELD_IDS.has(id)), ...ends];
}

function endAt(extent: Extent, slot: EndSlot): End | null {
  if (slot === 'end') {
    return extent.type === 'oneSide' ? extent.end : null;
  }
  return extent.type === 'twoSides' ? extent[slot] : null;
}

function withEnd(extent: Extent, slot: EndSlot, end: End): Extent {
  if (slot === 'end') {
    return { type: 'oneSide', end };
  }
  const first = extent.type === 'twoSides' ? extent.first : end;
  const second = extent.type === 'twoSides' ? extent.second : end;
  return slot === 'first' ? { type: 'twoSides', first: end, second } : { type: 'twoSides', first, second: end };
}

/**
 * The end a number of the kernel's names stands for: the one end of a one-sided extent (`extent`), or one of two
 * sides; none for the total of a symmetric extent, which is no end, and for a radius or a distance.
 */
function parameterSlot(extent: Extent, parameter: Revived<FeatureParameter>): EndSlot | null {
  switch (parameter.type) {
    case 'extent':
      return extent.type === 'oneSide' ? 'end' : null;
    case 'first':
    case 'second':
      return parameter.type;
    case 'size':
    case 'controlSize':
    case 'controlRho':
    case 'controlFraction':
    case 'chamferFirst':
    case 'chamferSecond':
    case 'chamferAngle':
    case 'distance':
    case 'angle':
    case 'twist':
    case 'holeDiameter':
    case 'holeDepth':
    case 'headDiameter':
    case 'headDepth':
    case 'endOffset':
    case 'startOffset':
    case 'draft':
    case 'secondDraft':
    case 'conicShape':
    case 'curvatureShape':
    case 'headAngle':
    case 'tipAngle':
    case 'threadDiameter':
    case 'threadPitch':
    case 'threadDepth':
    case 'engagement':
    case 'pitch':
    case 'height':
    case 'revolutions':
    case 'taper':
    case 'startAngle':
    case 'spacing':
    case 'count':
    case 'increment':
    case 'upToOffset':
    case 'modifiedPlace':
    case 'thickness':
    case 'secondThickness':
    case 'strength':
    case 'vector':
    case 'factor':
    case 'share':
    case 'degree':
    case 'controlPoints':
    case 'tolerance':
    case 'moveOffset':
    case 'moveWeight':
    case 'width':
    case 'moveRadius':
    case 'softness':
    case 'tension':
    case 'fullness':
      return null;
  }
}

/** The lengths of an extrusion: of each blind end, or the total of a symmetric extent. */
export const EXTRUDE_MEASURES: FeatureMeasures<ExtrudeSpec> = {
  unit: () => 'length',
  range: () => 'positive',
  value({ extent }, parameter) {
    if (parameter.type === 'extent' && extent.type === 'symmetric') {
      return extent.length;
    }
    const slot = parameterSlot(extent, parameter);
    const end = slot === null ? null : endAt(extent, slot);
    return end?.type === 'blind' ? end.length : null;
  },
  withValue(spec, parameter, length) {
    if (parameter.type === 'extent' && spec.extent.type === 'symmetric') {
      return { ...spec, extent: { type: 'symmetric', length } };
    }
    const slot = parameterSlot(spec.extent, parameter);
    return slot === null ? spec : { ...spec, extent: withEnd(spec.extent, slot, { type: 'blind', length }) };
  },
};

/**
 * The curves the profile of an extrusion into sheets takes besides regions: curves of sketches, edges of bodies and
 * construction curves.
 */
const PROFILE_CURVES: readonly CurvePickKind[] = ['sketchCurve', 'edge', 'curve'];

const PROFILE = profileFields<ExtrudeSpec>(
  {
    solid: { label: 'toolBody.regions', hint: 'toolBody.regionsHint' },
    surface: { label: 'toolBody.contours', hint: 'extrude.contoursHint' },
  },
  { curves: PROFILE_CURVES },
);

/**
 * Whether the profile of the extrusion holds regions of a Surface Sketch, which extrude along the normals of its Faces
 * (see `onFaces`).
 *
 * # Cost
 * O(profile · (regions of the view's sketches + features)).
 */
export function onSurfaceSketch(spec: ExtrudeSpec, state: Pick<AppState, 'mode' | 'views' | 'part'>): boolean {
  return spec.profile.some((name) => surfaceSketchOfRegion(state, name) !== null);
}

/**
 * The parameters of an extrusion of regions of a Surface Sketch: solids of them with the operation they have (see
 * `withResultKind`), one side by the length the extent has, from the sketch, without drafts and a direction of their
 * own, which need the plane of a sketch.
 *
 * # Preconditions
 * None.
 */
export function onFaces(spec: ExtrudeSpec, state: AppState): ExtrudeSpec {
  return {
    ...withResultKind(spec, 'solid', state),
    extent: { type: 'oneSide', end: { type: 'blind', length: lengthOf(spec.extent) } },
    start: FROM_SKETCH,
    draft: null,
    secondDraft: null,
    direction: null,
  };
}

/**
 * The parameters `next` after the profile of `spec` changed, so that the extrusion goes to the same side as before of
 * where one of its profile starts (`startsReversed`). The first region of the profile gives the normal: that of a 3D
 * sketch has one that serves its name, not the user, and the kernel says whether a feature made of it starts out
 * reversed. The sense is stored with the profile alone, so that nothing turns over later, when the contour tilts.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(profile · regions of the view's sketches).
 */
export function turnedWithProfile(spec: ExtrudeSpec, next: ExtrudeSpec, state: AppState): ExtrudeSpec {
  const view = inputView(state);
  const reversed = ({ profile }: ExtrudeSpec): boolean => {
    const first = profile.find((name) => sketchOfRegion(view, name) !== null);
    return first !== undefined && startsReversed(view, first);
  };
  return reversed(spec) === reversed(next) ? next : { ...next, flip: !next.flip };
}

/**
 * The field `field` of the profile, which makes an extrusion of the regions of a Surface Sketch one (see `onFaces`) and
 * keeps the side it goes to (see `turnedWithProfile`).
 */
function followingPick(field: SelectionField<'extrude'>): SelectionField<'extrude'> {
  return {
    ...field,
    pick(spec, hit, state) {
      const next = field.pick(spec, hit, state);
      if (next === null) {
        return null;
      }
      return turnedWithProfile(spec, onSurfaceSketch(next, state) ? onFaces(next, state) : next, state);
    },
  };
}

/** The fields of the profile of solids, of walls and of sheets (see `followingPick`). */
const PROFILE_FIELDS = {
  solid: followingPick(PROFILE.solid),
  thin: followingPick(PROFILE.thin),
  surface: followingPick(PROFILE.surface),
};

const SCOPE: SelectionField<'extrude'> = scopeField<ExtrudeSpec>();

/** The texts of the fields of an end up to an object, by its kind: the label per end, and the hint. */
const END_FIELD_TEXTS: {
  readonly [K in PickedEndKind]: { readonly labels: Readonly<Record<EndSlot, MessageKey>>; readonly hint: MessageKey };
} = {
  upToFace: {
    labels: { end: 'extrude.face', first: 'extrude.firstFace', second: 'extrude.secondFace' },
    hint: 'extrude.faceHint',
  },
  upToBody: {
    labels: { end: 'extrude.body', first: 'extrude.firstBody', second: 'extrude.secondBody' },
    hint: 'extrude.bodyHint',
  },
  upToVertex: {
    labels: { end: 'extrude.vertex', first: 'extrude.firstVertex', second: 'extrude.secondVertex' },
    hint: 'extrude.vertexHint',
  },
};

/** What the 3D view lets the user pick for an end up to an object of the kind: a face picks the body it belongs to. */
const END_FIELD_KINDS: { readonly [K in PickedEndKind]: SelectionField<'extrude'>['kinds'] } = {
  upToFace: ['basePlane', 'face', 'plane'],
  upToBody: ['face'],
  upToVertex: ['vertex', 'sketchPoint'],
};

/** The item of an end up to an object: the object; none for another end. */
function endItems(end: End | null): readonly PickedItem[] {
  switch (end?.type) {
    case 'upToFace':
      return end.face.type === 'base'
        ? [{ kind: 'basePlane', plane: end.face.plane }]
        : [{ kind: 'name', name: end.face.reference }];
    case 'upToBody':
      return [{ kind: 'name', name: end.body }];
    case 'upToVertex':
      return [{ kind: 'name', name: end.vertex }];
    case 'blind':
    case 'upToNext':
    case 'throughAll':
    case undefined:
      return [];
  }
}

/** The end of an end of the kind `kind` up to an object, with every name replaced by `rename`. */
function renamedEnd(end: End, rename: (name: number) => number): End {
  switch (end.type) {
    case 'upToFace':
      return end.face.type === 'base' ? end : { ...end, face: { type: 'on', reference: rename(end.face.reference) } };
    case 'upToBody':
      return { ...end, body: rename(end.body) };
    case 'upToVertex':
      return { ...end, vertex: rename(end.vertex) };
    case 'blind':
    case 'upToNext':
    case 'throughAll':
      return end;
  }
}

/**
 * The field of the object the end at `slot` goes up to while it is of the kind `kind`: a face (planar or curved), a base
 * plane or a construction plane up to a face, a body by one of its faces, a vertex or a point of a sketch. It holds one
 * item, which a pick replaces; removing it makes the end blind again.
 */
function endField(slot: EndSlot, kind: PickedEndKind): SelectionField<'extrude'> {
  const { labels, hint } = END_FIELD_TEXTS[kind];
  const at = (spec: ExtrudeSpec): End | null => {
    const end = endAt(spec.extent, slot);
    return end?.type === kind ? end : null;
  };
  const withEndOf = (spec: ExtrudeSpec, end: End | null): ExtrudeSpec | null =>
    end === null ? null : { ...spec, extent: withEnd(spec.extent, slot, end) };
  return {
    id: endFieldId(slot, kind),
    label: labels[slot],
    hint,
    kinds: END_FIELD_KINDS[kind],
    items: (spec) => endItems(at(spec)),
    pick(spec, hit, state) {
      // A new object of the same kind keeps the offset from the one it replaces.
      const offset = offsetOf(at(spec));
      switch (kind) {
        case 'upToFace': {
          const face = pickedChoice(hit);
          return withEndOf(spec, face === null ? null : { type: 'upToFace', face, offset });
        }
        case 'upToBody': {
          const body = pickedBody(hit, state);
          return withEndOf(spec, body === null ? null : { type: 'upToBody', body, offset });
        }
        case 'upToVertex': {
          const point = pickedPoint(hit);
          return withEndOf(spec, point?.type === 'on' ? { type: 'upToVertex', vertex: point.reference, offset } : null);
        }
      }
    },
    remove: (spec) => ({
      ...spec,
      extent: withEnd(spec.extent, slot, { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH }),
    }),
    renamed(spec, rename) {
      const end = at(spec);
      return end === null ? spec : { ...spec, extent: withEnd(spec.extent, slot, renamedEnd(end, rename)) };
    },
  };
}

/**
 * The field of the direction of the extrusion: a picked edge, line or circle of a sketch, face or construction plane;
 * empty for the normal of the sketch.
 */
const DIRECTION: SelectionField<'extrude'> = axisChoiceField<ExtrudeSpec, null>(
  { id: 'direction', label: 'extrude.direction', hint: 'extrude.directionHint' },
  (spec) => spec.direction,
  (spec, direction) => ({ ...spec, direction }),
  null,
);

/** The fields of the objects of the ends, by end and kind. */
const END_FIELDS: Readonly<Record<EndSlot, { readonly [K in PickedEndKind]: SelectionField<'extrude'> }>> = {
  end: {
    upToFace: endField('end', 'upToFace'),
    upToBody: endField('end', 'upToBody'),
    upToVertex: endField('end', 'upToVertex'),
  },
  first: {
    upToFace: endField('first', 'upToFace'),
    upToBody: endField('first', 'upToBody'),
    upToVertex: endField('first', 'upToVertex'),
  },
  second: {
    upToFace: endField('second', 'upToFace'),
    upToBody: endField('second', 'upToBody'),
    upToVertex: endField('second', 'upToVertex'),
  },
};

/**
 * Whether an end is valid: up to an object always (it has its object), up to next and through all always (the kernel
 * finds the end), blind with a positive length.
 */
function positive(end: End): boolean {
  return end.type !== 'blind' || end.length > 0;
}

/** Whether an extent's lengths are valid. */
function validExtent(extent: Extent): boolean {
  switch (extent.type) {
    case 'oneSide':
      return positive(extent.end);
    case 'twoSides':
      return positive(extent.first) && positive(extent.second);
    case 'symmetric':
      return extent.length > 0;
  }
}

/** Whether the parameters describe an extrusion the kernel can build. */
function complete(spec: ExtrudeSpec): boolean {
  return profileComplete(spec) && validExtent(spec.extent);
}

/**
 * The parameters of a new extrusion that builds `kind`: what the selection holds for its profile (see
 * `selectedProfile`), from the plane of the sketch, one side blind by the default length without a draft, and sheets,
 * or solids added to every body of the part, or a new body if it has none (see `newResult`), to the side the kernel says
 * for its first region (see `turnedWithProfile`).
 *
 * # Preconditions
 * None.
 */
export function newExtrude(state: AppState, kind: ResultKind): ExtrudeSpec {
  const spec: ExtrudeSpec = {
    type: 'extrude',
    profile: selectedProfile(state, kind, [], { curves: PROFILE_CURVES }),
    extent: { type: 'oneSide', end: { type: 'blind', length: DEFAULT_EXTRUDE_LENGTH } },
    flip: false,
    result: newResult(state, kind),
    start: FROM_SKETCH,
    draft: null,
    secondDraft: null,
    direction: null,
  };
  const placed = onSurfaceSketch(spec, state) ? onFaces(spec, state) : spec;
  return turnedWithProfile({ ...spec, profile: [] }, placed, state);
}

/**
 * The parameters after the user chose what the extrusion builds: the result of the other kind (see `withResultKind`),
 * and for sheets every cutting end (see `CUTTING_ENDS`) blind by a length the extent has and no draft, which a contour
 * without an area does not have.
 *
 * # Preconditions
 * None.
 */
export function withExtrudeResult(spec: ExtrudeSpec, kind: ResultKind, state: AppState): ExtrudeSpec {
  const solid = withResultKind(spec, kind, state);
  if (kind !== 'surface') {
    return solid;
  }
  const next = { ...solid, draft: null, secondDraft: null };
  const blind: End = { type: 'blind', length: lengthOf(spec.extent) };
  const kept = (end: End): End => (cuts(end.type) ? blind : end);
  const { extent } = spec;
  switch (extent.type) {
    case 'oneSide':
      return { ...next, extent: { type: 'oneSide', end: kept(extent.end) } };
    case 'twoSides':
      return { ...next, extent: { type: 'twoSides', first: kept(extent.first), second: kept(extent.second) } };
    case 'symmetric':
      return next;
  }
}

/** Properties of the editor of one end. */
interface EndEditorProps extends Omit<FeaturePageProps<'extrude'>, 'failure'> {
  readonly slot: EndSlot;
  /** Whether the user chooses how the end is given; else the extent's kind decides it. */
  readonly choosable: boolean;
  /** The control in front of the end's length, if it has one (see `directionShownAtLength`). */
  readonly leading?: ReactNode;
}

/**
 * The editor of one end: blind with its length, up to the next body or through all without anything to choose, or up
 * to a face, a body or a vertex with its field. Choosing one of those, and removing the picked object, makes the draft
 * await the object's field; picking one, or choosing another kind, ends that.
 */
function EndEditor({ spec, awaiting, change, slot, choosable, leading }: EndEditorProps) {
  const { ui } = useUiContext();
  const end = endAt(spec.extent, slot);
  const kind = endKind(spec.extent, slot, awaiting);
  const own = new Set(PICKED_ENDS.map((picked) => endFieldId(slot, picked)));
  const others = awaiting.filter((id) => !own.has(id));
  return (
    <>
      {choosable && (
        <ChoiceField
          label={slot === 'first' ? 'extrude.firstEnd' : 'extrude.secondEnd'}
          value={kind}
          options={optionsFor(END_OPTIONS, spec.result.type)}
          change={(next) => {
            if (next === 'blind') {
              const blind: End = { type: 'blind', length: lengthOf(spec.extent) };
              change({ ...spec, extent: withEnd(spec.extent, slot, blind) }, others);
            } else if (next === 'throughAll') {
              change({ ...spec, extent: withEnd(spec.extent, slot, THROUGH_ALL) }, others);
            } else if (next === 'upToNext') {
              change({ ...spec, extent: withEnd(spec.extent, slot, UP_TO_NEXT) }, others);
            } else {
              ui.setState({ activeField: endFieldId(slot, next) });
              change(spec, end?.type === next ? others : [...others, endFieldId(slot, next)]);
            }
          }}
        />
      )}
      {kind === 'blind' && end?.type === 'blind' && (
        <MeasureField
          label="extrude.length"
          number={slot === 'end' ? { type: 'extent' } : { type: slot }}
          unit="length"
          value={end.length}
          leading={leading}
          change={(length) => change({ ...spec, extent: withEnd(spec.extent, slot, { type: 'blind', length }) })}
        />
      )}
      {isPicked(kind) && (
        <SelectionBox
          field={END_FIELDS[slot][kind]}
          spec={spec}
          change={(next) => change(next, [...others, endFieldId(slot, kind)])}
        />
      )}
      {isObjectEnd(end) && end.type === kind && (
        <MeasureField
          label="extrude.endOffset"
          number={{ type: 'endOffset', side: slot === 'second' ? 'second' : 'first' }}
          unit="length"
          range="any"
          value={end.offset}
          change={(offset) => change({ ...spec, extent: withEnd(spec.extent, slot, { ...end, offset }) })}
        />
      )}
    </>
  );
}

/** The direction of the extrusion: the picked object whose direction it goes along, none for the sketch's normal. */
function DirectionSection({ spec, change }: Omit<FeaturePageProps<'extrude'>, 'failure'>) {
  return (
    <Section title="extrude.directionSection" icon="extrude">
      <SelectionBox field={DIRECTION} spec={spec} change={(next) => change(next)} />
    </Section>
  );
}

/**
 * Whether the button that reverses the direction stands in front of a length: that of the end in the direction (the
 * one end of a one-sided extent, the first of two sides) if the end is blind; else it stands in front of the extent's
 * choice. An extent symmetric or through all on both sides has no direction to reverse (see `directionShown`).
 */
export function directionShownAtLength(extent: Extent, awaiting: readonly string[]): boolean {
  const kind = extentKind(extent, awaiting);
  if (!directionShown(kind)) {
    return false;
  }
  const slot: EndSlot = kind === 'twoSides' ? 'first' : 'end';
  return endKind(extent, slot, awaiting) === 'blind' && endAt(extent, slot)?.type === 'blind';
}

/**
 * Whether the page shows the button that reverses the direction for an extent of the kind `kind`: not for a symmetric
 * one, nor for one through all on both sides, which reversed is the same.
 */
export function directionShown(kind: ExtentKind): boolean {
  return kind !== 'symmetric' && kind !== 'throughAllBoth';
}

/** The number of the draft of the one side, the first of two, or both halves of a symmetric extrusion. */
const DRAFT: Revived<FeatureParameter> = { type: 'draft' };

/** The number of the draft of the second of two sides. */
const SECOND_DRAFT: Revived<FeatureParameter> = { type: 'secondDraft' };

/** Properties of the editor of the draft of one side. */
interface DraftEditorProps {
  readonly label: MessageKey;
  /** The number of the angle: the draft of the one or the first side, or of the second. */
  readonly number: Revived<FeatureParameter>;
  readonly draft: Draft | null;
  readonly change: (draft: Draft | null) => void;
}

/** The draft of one side: on or off, its angle below a right angle, and whether it goes outward. */
function DraftEditor({ label, number, draft, change }: DraftEditorProps) {
  return (
    <>
      <CheckField label={label} checked={draft !== null} change={(on) => change(on ? NEW_DRAFT : null)} />
      {draft !== null && (
        <>
          <MeasureField
            label="extrude.draftAngle"
            number={number}
            unit="angle"
            range="acute"
            value={draft.angle}
            change={(angle) => change({ ...draft, angle })}
          />
          <CheckField
            label="extrude.draftOutward"
            checked={draft.outward}
            change={(outward) => change({ ...draft, outward })}
          />
        </>
      )}
    </>
  );
}

/** Where the extrusion starts: the plane of the sketch, or one offset from it by a distance of either sign. */
function StartSection({ spec, change }: Omit<FeaturePageProps<'extrude'>, 'failure'>) {
  const { start } = spec;
  return (
    <Section title="extrude.startSection" icon="extrude">
      <ChoiceField
        label="extrude.start"
        value={start.type}
        options={START_OPTIONS}
        change={(kind) => change({ ...spec, start: withStartKind(start, kind) })}
      />
      {start.type === 'offset' && (
        <MeasureField
          label="extrude.startOffset"
          number={{ type: 'startOffset' }}
          unit="length"
          range="any"
          value={start.distance}
          change={(distance) => change({ ...spec, start: { type: 'offset', distance } })}
        />
      )}
    </Section>
  );
}

function ExtrudePage({ spec, awaiting, failure, change }: FeaturePageProps<'extrude'>) {
  const { app, ui } = useUiContext();
  const { extent } = spec;
  const kind = extentKind(extent, awaiting);
  const props = { spec, awaiting, change };
  const atLength = directionShownAtLength(extent, awaiting);
  const direction = <DirectionToggle pressed={spec.flip} change={(flip) => change({ ...spec, flip })} />;
  const faces = useAppState((state) => onSurfaceSketch(spec, state));
  if (faces) {
    // Along the normals of the Faces: the depth and its sense, and what becomes of the solids.
    return (
      <>
        <ProfileSection {...props} fields={PROFILE_FIELDS} kinds={['solid']} changeKind={() => undefined} />
        <Section title="extrude.depthSection" icon="extrude">
          <EndEditor {...props} slot="end" choosable={false} leading={direction} />
        </Section>
        <OperationSection {...props} scope={SCOPE} />
      </>
    );
  }
  return (
    <>
      <ProfileSection
        {...props}
        change={(next) => change(turnedWithProfile(spec, next, app.store.getState()))}
        fields={PROFILE_FIELDS}
        changeKind={(result) => {
          // An end up to a body that the draft still awaits is no end of a sheet either.
          const cutting = new Set(END_SLOTS.map((slot) => endFieldId(slot, 'upToBody')));
          change(
            withExtrudeResult(spec, result, app.store.getState()),
            result === 'surface' ? awaiting.filter((id) => !cutting.has(id)) : awaiting,
          );
        }}
      />
      <StartSection {...props} />
      <Section title="extrude.extentSection" icon="extrude">
        <ChoiceField
          label="extent.label"
          value={kind}
          options={optionsFor(EXTENT_OPTIONS, spec.result.type)}
          leading={directionShown(kind) && !atLength ? direction : undefined}
          change={(next) => {
            if (isPicked(next)) {
              ui.setState({ activeField: endFieldId('end', next) });
            }
            const nextExtent = withExtentKind(extent, next);
            change(withExtent(spec, nextExtent), withAwaitedEnds(awaiting, awaitedEnds(nextExtent, next)));
          }}
        />
        {(kind === 'blind' || kind === 'upToNext' || isPicked(kind)) && (
          <EndEditor {...props} slot="end" choosable={false} leading={atLength ? direction : undefined} />
        )}
        {kind === 'symmetric' && extent.type === 'symmetric' && (
          <MeasureField
            label="extrude.totalLength"
            number={{ type: 'extent' }}
            unit="length"
            value={extent.length}
            change={(length) => change({ ...spec, extent: { type: 'symmetric', length } })}
          />
        )}
        {kind === 'twoSides' && (
          <>
            <EndEditor {...props} slot="first" choosable leading={atLength ? direction : undefined} />
            {spec.result.type !== 'surface' && (
              <DraftEditor
                label="extrude.draft"
                number={DRAFT}
                draft={spec.draft}
                change={(draft) => change({ ...spec, draft })}
              />
            )}
            <EndEditor {...props} slot="second" choosable />
            {spec.result.type !== 'surface' && (
              <DraftEditor
                label="extrude.secondDraft"
                number={SECOND_DRAFT}
                draft={spec.secondDraft}
                change={(secondDraft) => change({ ...spec, secondDraft })}
              />
            )}
          </>
        )}
        {kind !== 'twoSides' && spec.result.type !== 'surface' && (
          <DraftEditor
            label="extrude.draft"
            number={DRAFT}
            draft={spec.draft}
            change={(draft) => change({ ...spec, draft })}
          />
        )}
      </Section>
      <ThinSection {...props} failure={failure} />
      <DirectionSection {...props} />
      <OperationSection {...props} scope={SCOPE} />
    </>
  );
}

/**
 * The numbers of the end `end` on the side `side` of an extrusion: its length, the number `blind`, if it is blind; its
 * offset if it goes up to something; none through all.
 */
function endNumbers(end: End, blind: 'extent' | 'first' | 'second', side: OfTwo): Revived<FeatureParameter>[] {
  switch (end.type) {
    case 'blind':
      return [{ type: blind }];
    case 'throughAll':
      return [];
    case 'upToVertex':
    case 'upToFace':
    case 'upToNext':
    case 'upToBody':
      return [{ type: 'endOffset', side }];
  }
}

/**
 * The numbers of an extrusion: of each end its length if it is blind, its offset if it goes up to something, none
 * through all; the distance of an offset start; the angle of each draft; the thicknesses of a wall (see
 * `resultNumbers`).
 */
function extrudeNumbers(spec: ExtrudeSpec): readonly Revived<FeatureParameter>[] {
  const { extent } = spec;
  const ends: Revived<FeatureParameter>[] =
    extent.type === 'oneSide'
      ? endNumbers(extent.end, 'extent', 'first')
      : extent.type === 'twoSides'
        ? [...endNumbers(extent.first, 'first', 'first'), ...endNumbers(extent.second, 'second', 'second')]
        : [{ type: 'extent' }];
  return [
    ...ends,
    ...(spec.start.type === 'offset' ? [{ type: 'startOffset' } as const] : []),
    ...(spec.draft === null ? [] : [{ type: 'draft' } as const]),
    ...(spec.secondDraft === null ? [] : [{ type: 'secondDraft' } as const]),
    ...resultNumbers(spec.result),
  ];
}

/** The extrude feature in the registry. */
export const EXTRUDE_FEATURE: FeatureModule<'extrude'> = {
  kind: 'extrude',
  icon: 'extrude',
  label: 'token.Extrude',
  numbers: extrudeNumbers,
  fields: (spec) => [
    PROFILE_FIELDS[spec.result.type],
    ...END_SLOTS.flatMap((slot) => PICKED_ENDS.map((kind) => END_FIELDS[slot][kind])),
    DIRECTION,
    SCOPE,
  ],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: ExtrudePage,
  measures: EXTRUDE_MEASURES,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'extrude',
      icon: 'extrude',
      label: 'token.Extrude',
      tip: 'tip.extrude',
      shortcut: key('e'),
      enabled: inModel,
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, EXTRUDE_FEATURE, newExtrude(state, tabResultKind(uiState)), null),
    }),
  ],
  defaultPreview: profilePreview,
  toolbar: ['extrude'],
  group: 'shapes',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
