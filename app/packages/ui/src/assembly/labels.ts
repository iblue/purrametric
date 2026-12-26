// The texts the frame shows for the definitions, occurrences and mates of an assembly: a definition by the label the
// kernel keeps with it (the mirror image of a definition by the label of its original, as the opposite hand), an
// occurrence of a component as `Label<k>` with the instance number the kernel gave it, and the marker of its state; a
// reference of a mate by what it lies on, and the icon of a kind of mate.
import {
  type AssemblyView,
  type BaseGeometryView,
  type DefinitionView,
  type MateKindCode,
  type MateReferenceView,
  meshObjectKind,
  type OccurrenceView,
  type Revived,
} from '@purrametric/protocol';
import { type AssemblyDocument, definitionOf, occurrenceAt } from '@purrametric/store';

import { type Locale, type MessageKey, pluralKey, translate, type Translate } from '../i18n/i18n';
import type { IconName } from '../icons';

/**
 * The text of a definition: its label, for the mirror image of a definition the label as the opposite hand.
 *
 * # Preconditions
 * None.
 */
export function definitionText(definition: Revived<DefinitionView>, t: Translate): string {
  return definition.kind.type === 'mirror'
    ? t('asm.definition.oppositeHand', { label: definition.label })
    : definition.label;
}

/**
 * The text of an occurrence: `Label<k>` for a component, the label with the index of the instance for an instance of a
 * component pattern, the text of the mirror image for a mirrored component.
 *
 * # Preconditions
 * The occurrence is one of `view`.
 */
export function occurrenceText(view: Revived<AssemblyView>, occurrence: Revived<OccurrenceView>, t: Translate): string {
  const definition = definitionOf(view, occurrence.definition);
  const label = definition === null ? '' : definitionText(definition, t);
  const { origin } = occurrence;
  switch (origin.type) {
    case 'component':
      return t('asm.component.instance', { label, number: origin.instance });
    case 'patternInstance':
      return t('asm.component.patternInstance', { label, first: origin.index.first, second: origin.index.second });
    case 'mirrored':
      return label;
  }
}

/** The text of a base object: a base plane, a base axis or the origin. */
function baseText(base: Revived<BaseGeometryView>, t: Translate): string {
  switch (base.type) {
    case 'plane':
      return t(`plane.${base.plane}`);
    case 'axis':
      return t(`pattern.worldAxis.${base.axis}`);
    case 'origin':
      return t('mate.origin');
  }
}

/**
 * The text of a reference of a mate: a base object of the assembly by its own text, one of a component with the
 * component's, a face, an edge or a vertex as that of its component (by the meshes of the component's definition; an
 * object of a definition without them as an object of the component), a component as a whole as the component, and one
 * of a component that is no longer there as deleted.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(occurrences · path length).
 */
export function mateReferenceText(
  assembly: AssemblyDocument,
  reference: Revived<MateReferenceView>,
  t: Translate,
): string {
  if (reference.type === 'assembly') {
    return baseText(reference.base, t);
  }
  const { view } = assembly;
  const path = reference.type === 'base' ? reference.path : reference.source.path;
  const occurrence = occurrenceAt(view, path);
  if (occurrence === null) {
    return t('asm.onDeleted');
  }
  const component = occurrenceText(view, occurrence, t);
  if (reference.type === 'base') {
    return t('mate.baseOf', { base: baseText(reference.base, t), component });
  }
  const { reference: object } = reference.source;
  if (object === null) {
    return component;
  }
  const meshes = assembly.meshes.get(occurrence.definition);
  switch (meshes === undefined ? null : meshObjectKind(meshes, object)) {
    case 'face':
      return t('asm.onFace', { component });
    case 'edge':
      return t('asm.onEdge', { component });
    case 'vertex':
      return t('asm.onVertex', { component });
    case null:
      return t('asm.onObject', { component });
  }
}

/** The icon of each kind of mate: the sketch relation of the nearest meaning, its lines drawn as parts. */
export const MATE_KIND_ICONS: Readonly<Record<MateKindCode, IconName>> = {
  coincident: 'mateCoincident',
  parallel: 'mateParallel',
  perpendicular: 'matePerpendicular',
  tangent: 'mateTangent',
  concentric: 'mateConcentric',
  lock: 'mateLock',
  distance: 'mateDistance',
  angle: 'mateAngle',
  profileCentre: 'mateProfileCentre',
  symmetric: 'mateSymmetric',
  width: 'mateWidth',
  path: 'matePath',
  linearCoupler: 'mateLinearCoupler',
  cam: 'mateCam',
  slot: 'mateSlot',
  hinge: 'mateHinge',
  gear: 'mateGear',
  rackPinion: 'mateRackPinion',
  screw: 'mateScrew',
  universalJoint: 'mateUniversalJoint',
};

/**
 * What the status bar says of the state of a component: the tip of its marker, or that its mates define it fully; none
 * for an occurrence that follows a seed (an instance of a pattern, a mirrored component) and has no state of its own.
 *
 * # Preconditions
 * None.
 */
export function componentStatus(occurrence: Revived<OccurrenceView>, locale: Locale): string | null {
  if (occurrence.origin.type !== 'component') {
    return null;
  }
  return stateMarker(occurrence, locale)?.tip ?? translate(locale, 'component.fullyDefined');
}

/** The marker of a state: the key of its short text, and its explanation. */
export interface StateMarker {
  readonly text: MessageKey;
  readonly tip: string;
}

/**
 * The marker of an occurrence's state in the tree, by the state the solve of its mates gave it: fixed; placed freely
 * with the degrees of freedom left; over-defined where its mates conflict; none for a component its mates define
 * fully, as for an instance of a pattern or a mirrored component, which follow their seeds. Before a solve gave it a
 * state, fixed or placed freely by its flag.
 *
 * # Preconditions
 * None.
 */
export function stateMarker(occurrence: Revived<OccurrenceView>, locale: Locale): StateMarker | null {
  const t: Translate = (key, params) => translate(locale, key, params);
  if (occurrence.origin.type !== 'component') {
    return null;
  }
  const fixed: StateMarker = { text: 'tree.state.fixed', tip: t('tree.state.fixedTip') };
  const { state } = occurrence;
  if (state === null) {
    return occurrence.fixed ? fixed : { text: 'tree.state.free', tip: t('tree.state.freeTip') };
  }
  switch (state.type) {
    case 'fixed':
      return fixed;
    case 'free':
      return state.freedom === 0
        ? null
        : {
            text: 'tree.state.free',
            tip: t(pluralKey(locale, 'component.dof', state.freedom), { count: String(state.freedom) }),
          };
    case 'conflict':
      return { text: 'tree.state.conflict', tip: t('tree.state.conflictTip') };
  }
}
