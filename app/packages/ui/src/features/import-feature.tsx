// The import feature: the solids and sheets of a STEP file as new bodies of the part. The command lets the user choose
// the file and opens the page with it; the page shows which file is read and reads another one. The kernel reads the
// file and keeps its text with the part; the UI sends the text only where it changes.
import { command, type CommandContext, inModel } from '../commands/command';
import { FileField, Section } from './fields';
import {
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  noNumbers,
  openPage,
  type SpecOf,
} from './feature-module';

type ImportSpec = SpecOf<'import'>;

/** The extensions of the STEP files the chooser offers. */
export const STEP_FILE_EXTENSIONS = '.step,.stp';

/**
 * The parameters of an import of the file `name` with the content `text`.
 *
 * # Preconditions
 * None.
 */
export function importOf(name: string, text: string): ImportSpec {
  return { type: 'import', file: name, text };
}

/**
 * Whether the import names its file. A new import has the file the user chose; an existing one names the file its text
 * was read from and keeps that text while none is sent.
 */
export function complete(spec: ImportSpec): boolean {
  return spec.file !== '';
}

/**
 * Lets the user choose a STEP file and opens the page of a new import of it; tells the user if the file could not be
 * read.
 *
 * # Preconditions
 * None.
 */
export async function importFromFile({ app, ui, environment }: CommandContext): Promise<void> {
  const opened = await environment.openFile(STEP_FILE_EXTENSIONS);
  switch (opened.kind) {
    case 'read':
      openPage(app, ui, IMPORT_FEATURE, importOf(opened.name, opened.content), null);
      return;
    case 'unreadable':
      app.actions.notify('error', { kind: 'fileUnreadable' });
      return;
    case 'cancelled':
      return;
  }
}

function ImportPage({ spec, change }: FeaturePageProps<'import'>) {
  return (
    <Section title="import.section" icon="importStep">
      <FileField
        label="import.file"
        hint="import.chooseFileHint"
        accept={STEP_FILE_EXTENSIONS}
        shown={spec.file}
        read={(name, text) => change(importOf(name, text))}
      />
    </Section>
  );
}

/** The import feature in the registry. */
export const IMPORT_FEATURE: FeatureModule<'import'> = {
  kind: 'import',
  icon: 'importStep',
  label: 'token.Import',
  numbers: noNumbers,
  fields: () => [],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: ImportPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'importStep',
      icon: 'importStep',
      label: 'command.importStep',
      tip: 'tip.importStep',
      enabled: inModel,
      run: (context) => void importFromFile(context),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: [],
  group: null,
  tabs: [],
  treeMenu: [],
  placement: null,
  open: null,
};
