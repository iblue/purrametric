// The fields of the mirror tool on the page of the sketch: what the next click picks, and the way on to the line or
// back to the entities. The entities themselves are the selection, which the page lists.
import type { NameId } from '@purrametric/protocol';

import { useTranslate, useUi, useUiContext } from '../../context';
import { Icon } from '../../icons';
import { mirrorPicks } from './mirror-tool';
import { imageSources } from './picks';
import type { SketchLookup } from './sketch-model';

/** Properties of the fields of the mirror tool. */
interface MirrorFieldsProps {
  readonly lookup: SketchLookup;
  readonly selection: readonly NameId[];
}

/** What the next click of the mirror tool picks, with the button to go on or back. */
export function MirrorFields({ lookup, selection }: MirrorFieldsProps) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const chosen = useUi((state) => state.mirrorPicks);
  const picks = mirrorPicks(chosen, selection, lookup);
  const next = picks === 'line' ? 'sources' : 'line';
  const none = imageSources(selection, lookup).length === 0;
  return (
    <>
      <div className="pm-note" role="status">
        {t(`sketch.mirrorPicks.${picks}`)}
      </div>
      <div className="pm-buttons">
        <button className="pm-btn" disabled={none} onClick={() => ui.setState({ mirrorPicks: next })}>
          <Icon name={next === 'line' ? 'symmetric' : 'select'} />
          {t(`sketch.mirrorPick.${next}`)}
        </button>
      </div>
    </>
  );
}
