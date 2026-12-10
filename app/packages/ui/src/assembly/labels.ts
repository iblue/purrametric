// The texts the frame shows for the definitions and occurrences of an assembly: a definition by the label the kernel
// keeps with it (the mirror image of a definition by the label of its original, as the opposite hand), an occurrence of
// a component as `Label<k>` with the instance number the kernel gave it, and the marker of its state.
import type { AssemblyView, DefinitionView, OccurrenceView, Revived } from '@purrametric/protocol';
import { definitionOf } from '@purrametric/store';

import type { MessageKey, Translate } from '../i18n/i18n';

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

/** The keys of the marker of a state: its short text and its explanation. */
export interface StateMarker {
  readonly text: MessageKey;
  readonly tip: MessageKey;
}

/**
 * The marker of an occurrence's state in the tree: fixed or placed freely for a component; none for an instance of a
 * pattern or a mirrored component, which follow their seeds.
 *
 * # Preconditions
 * None.
 */
export function stateMarker(occurrence: Revived<OccurrenceView>): StateMarker | null {
  if (occurrence.origin.type !== 'component') {
    return null;
  }
  return occurrence.fixed
    ? { text: 'tree.state.fixed', tip: 'tree.state.fixedTip' }
    : { text: 'tree.state.free', tip: 'tree.state.freeTip' };
}
