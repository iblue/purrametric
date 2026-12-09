// The dialog of the export as STL: which solids, in one file or one per solid, how accurately and in which form. It
// starts with every solid of the main view on and the choices the user made last (kept as preferences, not in the
// part); Export writes the files and closes it.
import type { NameId } from '@purrametric/protocol';
import { useState } from 'react';

import { namedSolids } from '../commands/part-document';
import {
  exportStlFiles,
  STL_ACCURACY_CHOICES,
  type StlAccuracyChoice,
  type StlFiles,
  type StlSettings,
} from '../commands/stl-export';
import { useTranslate, useUi } from '../context';
import { MeasureField } from '../features/fields';
import type { MessageKey } from '../i18n/i18n';
import { Icon } from '../icons';
import { useCommandContext } from './use-commands';

/** The label of each accuracy. */
const ACCURACY_LABELS: Readonly<Record<StlAccuracyChoice, MessageKey>> = {
  coarse: 'stl.coarse',
  standard: 'stl.standard',
  fine: 'stl.fine',
  custom: 'stl.custom',
};

/** The label of each choice of files. */
const FILES_LABELS: Readonly<Record<StlFiles, MessageKey>> = {
  one: 'stl.filesOne',
  perBody: 'stl.filesPerBody',
};

/** Properties of a group of choices of which one is on. */
interface ChoiceGroupProps<T extends string> {
  readonly legend: MessageKey;
  readonly choices: readonly T[];
  readonly labels: Readonly<Record<T, MessageKey>>;
  readonly value: T;
  readonly change: (value: T) => void;
  /** Whether a choice can be taken; all can by default. */
  readonly enabled?: (value: T) => boolean;
}

/** A group of radio buttons under a legend. */
function ChoiceGroup<T extends string>({ legend, choices, labels, value, change, enabled }: ChoiceGroupProps<T>) {
  const t = useTranslate();
  return (
    <fieldset className="dialog-group">
      <legend className="dialog-legend">{t(legend)}</legend>
      {choices.map((choice) => (
        <label key={choice} className="pm-check">
          <input
            type="radio"
            checked={choice === value}
            disabled={!(enabled?.(choice) ?? true)}
            onChange={() => change(choice)}
          />
          {t(labels[choice])}
        </label>
      ))}
    </fieldset>
  );
}

/** The dialog of the export as STL. */
export function StlDialog() {
  const context = useCommandContext();
  const { ui, t, state } = context;
  const settings = useUi((s) => s.stlSettings);
  const solids = namedSolids(context);
  /** The solids the user turned off; every solid is on when the dialog opens. */
  const [off, setOff] = useState<ReadonlySet<NameId>>(() => new Set());
  /** Set while the files are written. */
  const [working, setWorking] = useState(false);
  const chosen = solids.filter((solid) => !off.has(solid.body));
  const change = (changed: Partial<StlSettings>) => ui.setState({ stlSettings: { ...settings, ...changed } });
  const close = () => ui.setState({ partDialog: null });
  const part = state.document.name;
  // One file per solid needs two solids; with fewer they go into one file whatever was chosen last.
  const files: StlFiles = chosen.length > 1 ? settings.files : 'one';
  return (
    <div className="dialog-backdrop">
      <form
        className="dialog part-dialog stl-dialog"
        role="dialog"
        aria-modal="true"
        aria-labelledby="stl-title"
        onSubmit={(event) => {
          event.preventDefault();
          // The command names an unnamed part before it opens the dialog, so the part has a name here.
          if (part === null || chosen.length === 0 || working) {
            return;
          }
          setWorking(true);
          void exportStlFiles(context, part, chosen, { ...settings, files }).then((done) =>
            done ? close() : setWorking(false),
          );
        }}
      >
        <h2 id="stl-title" className="dialog-title">
          <Icon name="exportStl" />
          {t('stl.title')}
        </h2>
        <fieldset className="dialog-group">
          <legend className="dialog-legend">{t('stl.bodies')}</legend>
          {solids.map((solid) => (
            <label key={solid.body} className="pm-check">
              <input
                type="checkbox"
                checked={!off.has(solid.body)}
                onChange={(event) => {
                  const next = new Set(off);
                  if (event.target.checked) {
                    next.delete(solid.body);
                  } else {
                    next.add(solid.body);
                  }
                  setOff(next);
                }}
              />
              {solid.name}
            </label>
          ))}
        </fieldset>
        <ChoiceGroup
          legend="stl.files"
          choices={['one', 'perBody']}
          labels={FILES_LABELS}
          value={files}
          change={(value) => change({ files: value })}
          enabled={(value) => value === 'one' || chosen.length > 1}
        />
        <ChoiceGroup
          legend="stl.accuracy"
          choices={STL_ACCURACY_CHOICES}
          labels={ACCURACY_LABELS}
          value={settings.accuracy}
          change={(value) => change({ accuracy: value })}
        />
        {settings.accuracy === 'custom' && (
          <div className="dialog-group">
            <MeasureField
              label="stl.deviation"
              unit="length"
              value={settings.deviation}
              change={(value) => change({ deviation: value })}
            />
            <MeasureField
              label="stl.angle"
              unit="angle"
              range="acute"
              value={settings.angle}
              change={(value) => change({ angle: value })}
            />
          </div>
        )}
        <ChoiceGroup
          legend="stl.format"
          choices={['binary', 'ascii']}
          labels={{ binary: 'stl.binary', ascii: 'stl.ascii' }}
          value={settings.format}
          change={(value) => change({ format: value })}
        />
        <div className="dialog-buttons">
          <button type="submit" className="dialog-button primary" disabled={chosen.length === 0 || working}>
            {t('command.exportStl')}
          </button>
          <button type="button" className="dialog-button" onClick={close}>
            {t('common.cancel')}
          </button>
        </div>
      </form>
    </div>
  );
}
