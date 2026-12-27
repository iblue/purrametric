// The mutual trim feature: surface bodies that cut each other along their intersections, and a solid that may cut them
// too. The kernel finds the pieces and reports each with a point inside it (`TrimPieceView`); the user picks those to
// drop or to keep, by the tags in the 3D view or by the list of the page. Which pieces there are, what they are named
// and how they are joined the kernel decides.
import type { NameId, Revived, TrimPieceView } from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';

import { command, hasBody, inModel } from '../commands/command';
import { useAppState, useNameLabel, useTranslate, useUiContext } from '../context';
import {
  type FeatureMarker,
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
import { pickedSheet } from './trim-surface-feature';

type MutualTrimSpec = SpecOf<'mutualTrim'>;

/** What picking a piece means. */
type Meaning = MutualTrimSpec['meaning'];

/** A piece as the kernel reports it with the preview. */
type Piece = Revived<TrimPieceView>;

/**
 * What picking a piece of a new feature means: the picked ones go. The pieces to drop are few and hang over, so all
 * others need no pick.
 */
export const DEFAULT_MEANING: Meaning = 'drop';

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
 * The picks of `spec` that are none of `pieces`: made when the bodies cut each other differently. Such a pick stands
 * for the pieces it was cut into since, which the kernel reports as picked, or for none where its cut is gone.
 *
 * # Preconditions
 * None.
 */
export function earlierPicks(spec: MutualTrimSpec, pieces: readonly Piece[]): readonly NameId[] {
  const now = new Set(pieces.map(({ piece }) => piece));
  return spec.picks.filter((name) => !now.has(name));
}

/**
 * The earlier picks of `spec` (see `earlierPicks`) where the kernel reports none of `pieces` as picked by one of them:
 * their pieces are gone. None without pieces, which leaves open what became of the picks.
 *
 * # Preconditions
 * None.
 */
export function lostPicks(spec: MutualTrimSpec, pieces: readonly Piece[]): readonly NameId[] {
  const byEarlier = pieces.some(({ piece, picked }) => picked && !spec.picks.includes(piece));
  return pieces.length === 0 || byEarlier ? [] : earlierPicks(spec, pieces);
}

/**
 * The pieces of `pieces` that `spec` picks, by their own names or by an earlier pick they were cut from. Taken from the
 * parameters first, so that it is right while the preview that reports `pieces` is older than they are.
 *
 * # Preconditions
 * None.
 */
export function pickedPieces(spec: MutualTrimSpec, pieces: readonly Piece[]): readonly NameId[] {
  const byEarlier = earlierPicks(spec, pieces).length > 0;
  return pieces
    .filter(({ piece, picked }) => spec.picks.includes(piece) || (picked && byEarlier))
    .map(({ piece }) => piece);
}

/**
 * The parameters with the pick of `piece` toggled. All picks are pieces of `pieces` afterwards: an earlier pick gives
 * way to the pieces cut from it, and one that stands for none is dropped.
 *
 * # Preconditions
 * `piece` is one of `pieces`.
 */
export function withPieceToggled(spec: MutualTrimSpec, pieces: readonly Piece[], piece: NameId): MutualTrimSpec {
  const picked = pickedPieces(spec, pieces);
  const picks = picked.includes(piece) ? picked.filter((name) => name !== piece) : [...picked, piece];
  return { ...spec, picks };
}

/**
 * The parameters with `meaning` as what a pick means, and the picks turned over, so that the same pieces of `pieces`
 * stay.
 *
 * # Preconditions
 * None.
 */
export function withMeaning(spec: MutualTrimSpec, pieces: readonly Piece[], meaning: Meaning): MutualTrimSpec {
  if (meaning === spec.meaning) {
    return spec;
  }
  const picked = new Set(pickedPieces(spec, pieces));
  const others = pieces.filter(({ piece }) => !picked.has(piece)).map(({ piece }) => piece);
  return { ...spec, meaning, picks: others };
}

/** The pieces of the page in `state`, as the preview shown reports them (or the one still in view while the next is
 * pending); none without a preview. */
function pagePieces(state: Pick<AppState, 'mode'>): readonly Piece[] {
  const { mode } = state;
  const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
  return answer?.status === 'shown' ? (answer.pieces ?? NO_PIECES) : NO_PIECES;
}

/** No pieces, one value for all, so that a component that reads them is not rendered again. */
const NO_PIECES: readonly Piece[] = [];

/**
 * The tags of the pieces in the 3D view, each at a point inside its piece, with whether it stays or goes; a click turns
 * that over.
 *
 * # Preconditions
 * None; without a page or a preview, none.
 */
export function pieceTags(
  state: Pick<AppState, 'mode'>,
  spec: MutualTrimSpec,
): readonly FeatureMarker<MutualTrimSpec>[] {
  const pieces = pagePieces(state);
  const picked = new Set(pickedPieces(spec, pieces));
  return pieces.map(({ piece, position }) => ({
    key: String(piece),
    position,
    look: { kind: 'tag', text: stays(spec, picked.has(piece)) ? 'mutualTrim.stays' : 'mutualTrim.goes' },
    object: piece,
    clicked: withPieceToggled(spec, pieces, piece),
  }));
}

/** Whether a piece stays that is picked or not. */
function stays(spec: MutualTrimSpec, picked: boolean): boolean {
  return picked === (spec.meaning === 'keep');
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

/** Properties of the list of the pieces. */
interface PieceListProps {
  readonly spec: MutualTrimSpec;
  readonly pieces: readonly Piece[];
  readonly change: (spec: MutualTrimSpec) => void;
}

/**
 * The pieces, those of a surface body one after the other under its name and numbered, each with a box that is checked
 * while it stays. Hovering a row emphasizes the tag of its piece in the 3D view, and the other way round.
 */
function PieceList({ spec, pieces, change }: PieceListProps) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { app } = useUiContext();
  const hover = useAppState((state) => state.hover);
  const picked = new Set(pickedPieces(spec, pieces));
  const numbers = new Map<NameId, number>();
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t('mutualTrim.pieces')}</div>
      {pieces.length === 0 && <div className="pm-selhint">{t('mutualTrim.piecesHint')}</div>}
      {pieces.map(({ piece, sheet }) => {
        const number = (numbers.get(sheet) ?? 0) + 1;
        numbers.set(sheet, number);
        return (
          <label
            key={piece}
            className={`pm-check${hover === piece ? ' hover' : ''}`}
            onPointerEnter={() => app.actions.setHover(piece, true)}
            onPointerLeave={() => app.actions.setHover(null)}
          >
            <input
              type="checkbox"
              checked={stays(spec, picked.has(piece))}
              onChange={() => change(withPieceToggled(spec, pieces, piece))}
            />
            {t('mutualTrim.piece', { sheet: nameLabel(sheet), number })}
          </label>
        );
      })}
    </div>
  );
}

/**
 * The picks whose piece is gone, each with a button that drops it: none of the pieces was cut from them. Such a pick
 * makes the feature fail until it is dropped here or by another pick.
 */
function LostPicks({ spec, pieces, change }: PieceListProps) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const lost = lostPicks(spec, pieces);
  if (lost.length === 0) {
    return null;
  }
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t('mutualTrim.lost')}</div>
      <div className="pm-selbox" role="listbox" aria-label={t('mutualTrim.lost')}>
        {lost.map((name) => (
          <div key={name} className="pm-selitem" role="option" aria-selected="true">
            <span>{nameLabel(name)}</span>
            <button
              className="pm-x"
              title={t('pm.removeItem')}
              aria-label={t('pm.removeItem')}
              onClick={() => change({ ...spec, picks: spec.picks.filter((pick) => pick !== name) })}
            >
              {t('pm.removeSymbol')}
            </button>
          </div>
        ))}
      </div>
    </div>
  );
}

function MutualTrimPage({ spec, change }: FeaturePageProps<'mutualTrim'>) {
  const pieces = useAppState(pagePieces);
  return (
    <>
      <Section title="mutualTrim.section" icon="mutualTrim">
        <SelectionBox field={SHEETS} spec={spec} change={change} />
        <SelectionBox field={SOLID} spec={spec} change={change} />
      </Section>
      <Section title="mutualTrim.result" icon="trimSurface">
        <PieceList spec={spec} pieces={pieces} change={change} />
        <LostPicks spec={spec} pieces={pieces} change={change} />
        <ChoiceField
          label="mutualTrim.meaning"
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
