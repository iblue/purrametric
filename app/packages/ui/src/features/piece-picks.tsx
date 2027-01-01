// Picking pieces that a feature makes on its way: the pieces surface bodies cut each other into (mutual trim) and the
// regions they enclose (enclose). The kernel finds them and reports each with its name and a point inside it
// (`TrimPieceView`); the user picks them by the tags in the 3D view or by the list of the page.
import type { NameId, PiecePick, Revived, TrimPieceView } from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';

import { useAppState, useNameLabel, useTranslate, useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import type { FeatureMarker } from './feature-module';

/** What picking a piece means. */
export type Meaning = PiecePick;

/** The parameters of a feature that picks pieces. */
export interface PickedSpec {
  /** The picked pieces, by the names the kernel gives them. */
  readonly picks: readonly NameId[];
  /** What picking a piece means. */
  readonly meaning: Meaning;
}

/** A piece as the kernel reports it with the preview. */
export type Piece = Revived<TrimPieceView>;

/**
 * What picking a piece of a new feature means: the picked ones go. The pieces to drop are few and hang over, so all
 * others need no pick.
 */
export const DEFAULT_MEANING: Meaning = 'drop';

/**
 * The picks of `spec` that are none of `pieces`: made when the pieces were others. Such a pick stands
 * for the pieces it was cut into since, which the kernel reports as picked, or for none where its cut is gone.
 *
 * # Preconditions
 * None.
 */
export function earlierPicks(spec: PickedSpec, pieces: readonly Piece[]): readonly NameId[] {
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
export function lostPicks(spec: PickedSpec, pieces: readonly Piece[]): readonly NameId[] {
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
export function pickedPieces(spec: PickedSpec, pieces: readonly Piece[]): readonly NameId[] {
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
export function withPieceToggled<S extends PickedSpec>(spec: S, pieces: readonly Piece[], piece: NameId): S {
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
export function withMeaning<S extends PickedSpec>(spec: S, pieces: readonly Piece[], meaning: Meaning): S {
  if (meaning === spec.meaning) {
    return spec;
  }
  const picked = new Set(pickedPieces(spec, pieces));
  const others = pieces.filter(({ piece }) => !picked.has(piece)).map(({ piece }) => piece);
  return { ...spec, meaning, picks: others };
}

/** The pieces of the page in `state`, as the preview shown reports them (or the one still in view while the next is
 * pending); none without a preview. */
export function pagePieces(state: Pick<AppState, 'mode'>): readonly Piece[] {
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
export function pieceTags<S extends PickedSpec>(state: Pick<AppState, 'mode'>, spec: S): readonly FeatureMarker<S>[] {
  const pieces = pagePieces(state);
  const picked = new Set(pickedPieces(spec, pieces));
  return pieces.map(({ piece, position }) => ({
    key: String(piece),
    position,
    look: { kind: 'tag', text: stays(spec, picked.has(piece)) ? 'pieces.stays' : 'pieces.goes' },
    object: piece,
    clicked: withPieceToggled(spec, pieces, piece),
  }));
}

/** Whether a piece stays that is picked or not. */
function stays(spec: PickedSpec, picked: boolean): boolean {
  return picked === (spec.meaning === 'keep');
}

/** Properties of what shows the pieces on a page. */
interface PiecesProps<S extends PickedSpec> {
  readonly spec: S;
  readonly pieces: readonly Piece[];
  readonly change: (spec: S) => void;
}

/** Properties of the list of the pieces. */
interface PieceListProps<S extends PickedSpec> extends PiecesProps<S> {
  /** The label of the list. */
  readonly label: MessageKey;
  /** What it says while there are none. */
  readonly hint: MessageKey;
  /** What a piece is called: its number among those of its surface body, and that body, if it is a piece of one. */
  readonly called: (number: number, sheet: NameId | null) => string;
}

/**
 * The pieces in the order of the kernel, numbered per surface body, each with a box that is checked
 * while it stays. Hovering a row emphasizes the tag of its piece in the 3D view, and the other way round.
 */
export function PieceList<S extends PickedSpec>({ spec, pieces, change, label, hint, called }: PieceListProps<S>) {
  const t = useTranslate();
  const { app } = useUiContext();
  const hover = useAppState((state) => state.hover);
  const picked = new Set(pickedPieces(spec, pieces));
  const numbers = new Map<NameId | null, number>();
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t(label)}</div>
      {pieces.length === 0 && <div className="pm-selhint">{t(hint)}</div>}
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
            {called(number, sheet)}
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
export function LostPicks<S extends PickedSpec>({ spec, pieces, change }: PiecesProps<S>) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const lost = lostPicks(spec, pieces);
  if (lost.length === 0) {
    return null;
  }
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t('pieces.lost')}</div>
      <div className="pm-selbox" role="listbox" aria-label={t('pieces.lost')}>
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
