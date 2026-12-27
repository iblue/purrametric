// The enclose feature: solids from the regions that surface bodies enclose together, which need no trimming before, and
// whose sides the faces of solids may close too. The kernel finds the regions and reports each with a point inside it;
// the user picks those to leave out or to make solids of, as the pieces of a mutual trim are picked (`piece-picks`).
import type { AppState } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { useAppState, useTranslate } from '../context';
import {
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  noNumbers,
  ON_SURFACES_TAB,
  openPage,
  pickedSolid,
  selectedBodies,
  type SpecOf,
} from './feature-module';
import { ChoiceField, type ChoiceOption, Section, SelectionBox } from './fields';
import { DEFAULT_MEANING, LostPicks, type Meaning, pagePieces, PieceList, pieceTags, withMeaning } from './piece-picks';
import { pickedSheet } from './trim-surface-feature';

type EncloseSpec = SpecOf<'enclose'>;

const MEANINGS: readonly ChoiceOption<Meaning>[] = [
  { value: 'drop', label: 'enclose.meaning.drop' },
  { value: 'keep', label: 'enclose.meaning.keep' },
];

/** The field of the surface bodies around the regions, each picked by one of its faces; a pick toggles one. */
const SHEETS = nameListField<EncloseSpec>(
  { id: 'sheets', label: 'enclose.sheets', hint: 'enclose.sheetsHint', kinds: ['face'] },
  (spec) => spec.sheets,
  (spec, sheets) => ({ ...spec, sheets }),
  (hit, _, state) => pickedSheet(hit, state),
);

/** The field of the solids whose faces close regions too, each picked by one of its faces; a pick toggles one. */
const SOLIDS = nameListField<EncloseSpec>(
  { id: 'solids', label: 'enclose.solids', hint: 'enclose.solidsHint', kinds: ['face'] },
  (spec) => spec.solids,
  (spec, solids) => ({ ...spec, solids }),
  (hit, _, state) => pickedSolid(hit, state),
);

/** The field of the picked regions. No object of the model is a region: the tags and the list of the page pick them. */
const PICKS = nameListField<EncloseSpec>(
  { id: 'picks', label: 'enclose.regions', hint: 'enclose.regionsHint', kinds: [] },
  (spec) => spec.picks,
  (spec, picks) => ({ ...spec, picks }),
  () => null,
);

/** Whether there is a surface body: one alone may close around a region. */
function complete(spec: EncloseSpec): boolean {
  return spec.sheets.length > 0;
}

/**
 * The parameters of a new enclose: of the selected surface bodies (see `selectedBodies`), every region a solid.
 *
 * # Preconditions
 * None.
 */
export function newEnclose(state: AppState): EncloseSpec {
  return {
    type: 'enclose',
    sheets: selectedBodies(state, false),
    solids: [],
    picks: [],
    meaning: DEFAULT_MEANING,
  };
}

function EnclosePage({ spec, change }: FeaturePageProps<'enclose'>) {
  const t = useTranslate();
  const regions = useAppState(pagePieces);
  return (
    <>
      <Section title="enclose.section" icon="enclose">
        <SelectionBox field={SHEETS} spec={spec} change={change} />
        <SelectionBox field={SOLIDS} spec={spec} change={change} />
      </Section>
      <Section title="enclose.result" icon="solidBody">
        <PieceList
          spec={spec}
          pieces={regions}
          change={change}
          label="enclose.regions"
          hint="enclose.regionsHint"
          called={(number) => t('enclose.region', { number })}
        />
        <LostPicks spec={spec} pieces={regions} change={change} />
        <ChoiceField
          label="pieces.meaning"
          value={spec.meaning}
          options={MEANINGS}
          change={(meaning) => change(withMeaning(spec, regions, meaning))}
        />
      </Section>
    </>
  );
}

/** The enclose feature in the registry. */
export const ENCLOSE_FEATURE: FeatureModule<'enclose'> = {
  kind: 'enclose',
  icon: 'enclose',
  label: 'token.Enclose',
  numbers: noNumbers,
  fields: () => [SHEETS, SOLIDS, PICKS],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: EnclosePage,
  measures: null,
  markers: pieceTags,
  manipulator: null,
  commands: [
    command({
      id: 'enclose',
      icon: 'enclose',
      label: 'token.Enclose',
      tip: 'tip.enclose',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, ENCLOSE_FEATURE, newEnclose(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['enclose'],
  group: 'modify',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
