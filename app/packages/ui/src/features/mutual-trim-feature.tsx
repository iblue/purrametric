// The mutual trim feature: surface bodies that cut each other along their intersections, and a solid that may cut them
// too. The kernel finds the pieces and reports each with a point inside it (`TrimPieceView`); the user picks those to
// drop or to keep, by the tags in the 3D view or by the list of the page. Which pieces there are, what they are named
// and how they are joined the kernel decides.
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { useAppState, useNameLabel, useTranslate } from '../context';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  noNumbers,
  ON_SURFACES_TAB,
  openPage,
  optionalNameField,
  pickedSolid,
  selectedBodies,
  type SpecOf,
} from './feature-module';
import { CheckField, ChoiceField, type ChoiceOption, Section, SelectionBox } from './fields';
import { DEFAULT_MEANING, LostPicks, type Meaning, pagePieces, PieceList, pieceTags, withMeaning } from './piece-picks';
import { pickedSheet } from './trim-surface-feature';

type MutualTrimSpec = SpecOf<'mutualTrim'>;

const MEANINGS: readonly ChoiceOption<Meaning>[] = [
  { value: 'drop', label: 'mutualTrim.meaning.drop' },
  { value: 'keep', label: 'mutualTrim.meaning.keep' },
];

/** The field of the surface bodies that cut each other, each picked by one of its faces; a pick toggles one. */
const SHEETS = nameListField<MutualTrimSpec>(
  { id: 'sheets', label: 'mutualTrim.sheets', hint: 'mutualTrim.sheetsHint', kinds: ['face'] },
  (spec) => spec.sheets,
  (spec, sheets) => ({ ...spec, sheets }),
  (hit, _, state) => pickedSheet(hit, state),
);

/** The field of the solid that cuts the surface bodies too, picked by one of its faces. */
const SOLID = optionalNameField<MutualTrimSpec>(
  { id: 'solid', label: 'mutualTrim.solid', hint: 'mutualTrim.solidHint', kinds: ['face'] },
  (spec) => spec.solid,
  (spec, solid) => ({ ...spec, solid }),
  (hit, _, state) => pickedSolid(hit, state),
);

/**
 * The field of the picked pieces. No object of the model is a piece, so the 3D view picks none into it: the tags and the
 * list of the page do (see `withPieceToggled`).
 */
const PICKS = nameListField<MutualTrimSpec>(
  { id: 'picks', label: 'mutualTrim.pieces', hint: 'mutualTrim.piecesHint', kinds: [] },
  (spec) => spec.picks,
  (spec, picks) => ({ ...spec, picks }),
  () => null,
);

/** Whether there are two bodies or more that can cut each other, one of them a surface body. */
function complete(spec: MutualTrimSpec): boolean {
  return spec.sheets.length > 0 && spec.sheets.length + (spec.solid === null ? 0 : 1) > 1;
}

/**
 * The parameters of a new mutual trim: of the selected surface bodies (see `selectedBodies`), with no piece picked, and
 * the pieces that stay joined.
 *
 * # Preconditions
 * None.
 */
export function newMutualTrim(state: AppState): MutualTrimSpec {
  return {
    type: 'mutualTrim',
    sheets: selectedBodies(state, false),
    solid: null,
    picks: [],
    meaning: DEFAULT_MEANING,
    join: true,
  };
}

function MutualTrimPage({ spec, change }: FeaturePageProps<'mutualTrim'>) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const pieces = useAppState(pagePieces);
  return (
    <>
      <Section title="mutualTrim.section" icon="mutualTrim">
        <SelectionBox field={SHEETS} spec={spec} change={change} />
        <SelectionBox field={SOLID} spec={spec} change={change} />
      </Section>
      <Section title="mutualTrim.result" icon="trimSurface">
        <PieceList
          spec={spec}
          pieces={pieces}
          change={change}
          label="mutualTrim.pieces"
          hint="mutualTrim.piecesHint"
          called={(number, sheet) => t('mutualTrim.piece', { sheet: sheet === null ? '' : nameLabel(sheet), number })}
        />
        <LostPicks spec={spec} pieces={pieces} change={change} />
        <ChoiceField
          label="pieces.meaning"
          value={spec.meaning}
          options={MEANINGS}
          change={(meaning) => change(withMeaning(spec, pieces, meaning))}
        />
        <CheckField label="mutualTrim.join" checked={spec.join} change={(join) => change({ ...spec, join })} />
      </Section>
    </>
  );
}

/** The mutual trim feature in the registry. */
export const MUTUAL_TRIM_FEATURE: FeatureModule<'mutualTrim'> = {
  kind: 'mutualTrim',
  icon: 'mutualTrim',
  label: 'token.MutualTrim',
  numbers: noNumbers,
  fields: () => [SHEETS, SOLID, PICKS],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: MutualTrimPage,
  measures: null,
  markers: pieceTags,
  manipulator: null,
  commands: [
    command({
      id: 'mutualTrim',
      icon: 'mutualTrim',
      label: 'token.MutualTrim',
      tip: 'tip.mutualTrim',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, MUTUAL_TRIM_FEATURE, newMutualTrim(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['mutualTrim'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
