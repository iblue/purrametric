// The dialog of the bill of materials: the structure to list (the components at the top, the parts alone, or indented
// by nesting), the rows the kernel counts in it, and the export of the rows as a CSV file.
import type { AssemblyView, BomRowView, BomStructureView, Revived } from '@purrametric/protocol';
import { modelAssembly } from '@purrametric/store';
import { useEffect, useState } from 'react';

import { offerFile } from '../commands/command';
import { DOCUMENT_TEXTS } from '../commands/part-document';
import { useCommandContext } from '../components/use-commands';
import { useAppState, useUi } from '../context';
import { formatNumber, type MessageKey } from '../i18n/i18n';
import { Icon } from '../icons';
import { bomCsv, itemNumbers, rowPart } from './bom';

/** The structures of a bill of materials, with their labels. */
const STRUCTURES: readonly { readonly value: BomStructureView; readonly label: MessageKey }[] = [
  { value: 'topLevel', label: 'bom.structure.topLevel' },
  { value: 'partsOnly', label: 'bom.structure.partsOnly' },
  { value: 'indented', label: 'bom.structure.indented' },
];

/** The rows of a bill of materials the kernel counted, with what it counted them for. */
interface Counted {
  readonly structure: BomStructureView;
  readonly view: Revived<AssemblyView>;
  /** None if the kernel refused. */
  readonly rows: readonly Revived<BomRowView>[] | null;
}

/** The file extension of the CSV export. */
const CSV_EXTENSION = '.csv';

/** The bill of materials of the assembly that is the model. */
export function BomDialog() {
  const context = useCommandContext();
  const { app, ui, t } = context;
  const locale = useUi((state) => state.locale);
  const assembly = useAppState((state) => modelAssembly(state.assembly));
  const documentName = useAppState((state) => state.document.name);
  const [structure, setStructure] = useState<BomStructureView>('indented');
  const view = assembly?.view ?? null;
  /** The rows the kernel counted last, with the structure and the assembly it counted them for. */
  const [counted, setCounted] = useState<Counted | null>(null);
  useEffect(() => {
    if (view === null) {
      return;
    }
    let current = true;
    void app.actions.bom(structure).then((rows) => {
      if (current) {
        setCounted({ structure, view, rows });
      }
    });
    return () => {
      current = false;
    };
  }, [app, structure, view]);
  // Undefined while the kernel counts the structure of the assembly shown, none if it refused.
  const rows = counted?.structure === structure && counted.view === view ? counted.rows : undefined;
  const close = () => ui.setState({ partDialog: null });
  if (assembly === null || view === null) {
    return null;
  }
  const numbers = rows == null ? [] : itemNumbers(rows);
  const name = documentName ?? t(DOCUMENT_TEXTS.assembly.unnamed);
  return (
    <div className="dialog-backdrop">
      <div className="dialog part-dialog bom-dialog" role="dialog" aria-modal="true" aria-labelledby="bom-title">
        <h2 id="bom-title" className="dialog-title">
          <Icon name="bom" />
          {t('bom.title')}
        </h2>
        <fieldset className="dialog-group">
          <legend className="dialog-legend">{t('bom.structure')}</legend>
          {STRUCTURES.map((choice) => (
            <label key={choice.value} className="pm-check">
              <input type="radio" checked={structure === choice.value} onChange={() => setStructure(choice.value)} />
              {t(choice.label)}
            </label>
          ))}
        </fieldset>
        {rows === undefined && <p className="dialog-note">{t('bom.loading')}</p>}
        {rows?.length === 0 && <p className="dialog-note">{t('bom.empty')}</p>}
        {rows != null && rows.length > 0 && (
          <table className="bom-table">
            <thead>
              <tr>
                <th>{t('bom.column.item')}</th>
                <th>{t('bom.column.part')}</th>
                <th>{t('bom.column.quantity')}</th>
                <th>{t('bom.column.volume')}</th>
              </tr>
            </thead>
            <tbody>
              {rows.map((row, i) => (
                <tr key={numbers[i]}>
                  <td>{numbers[i]}</td>
                  <td style={{ paddingLeft: `${row.level + 1}em` }}>{rowPart(assembly.view, row, t)}</td>
                  <td className="bom-number">{row.quantity}</td>
                  <td className="bom-number">
                    {row.volume === null ? t('bom.noVolume') : formatNumber(locale, row.volume)}
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        )}
        <div className="dialog-buttons">
          <button
            type="button"
            className="dialog-button primary"
            disabled={rows == null || rows.length === 0}
            onClick={() => {
              if (rows != null) {
                void offerFile(
                  context,
                  bomCsv(assembly.view, rows, t, locale),
                  t('bom.fileName', { name }) + CSV_EXTENSION,
                );
              }
            }}
          >
            {t('bom.export')}
          </button>
          <button type="button" className="dialog-button" onClick={close}>
            {t('common.close')}
          </button>
        </div>
      </div>
    </div>
  );
}
