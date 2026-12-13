// The export of the solids of the part as STL files: the accuracies the dialog offers, the choices it remembers as
// preferences of the user, the request of every file they ask for, and the download of each file.
import type { NamedBody, StlAccuracyView, StlFormatView } from '@purrametric/protocol';

import { isRecord } from '../evaluate/settings';
import { type CommandContext, offerFile } from './command';
import { stlBodyFileName, stlFileName } from './part-document';

/** The accuracies the dialog offers as presets. */
export type StlPreset = 'coarse' | 'standard' | 'fine';

/** An accuracy the user chooses: a preset, or a deviation and an angle of the user's own. */
export type StlAccuracyChoice = StlPreset | 'custom';

/** Whether the solids go into one file, or each into a file of its own. */
export type StlFiles = 'one' | 'perBody';

/** A preset: the deviation as a fraction of the diagonal of the box of the solids, and the angle in rad. */
export interface StlPresetAccuracy {
  readonly fraction: number;
  readonly angle: number;
}

/**
 * The presets: Standard is the accuracy of the earlier application (1/2500 of the size, 0.3 rad); Coarse holds 2.5
 * times its deviation for quick prints and previews, Fine a quarter of it for curved parts printed finely.
 */
export const STL_PRESETS: Readonly<Record<StlPreset, StlPresetAccuracy>> = {
  coarse: { fraction: 1 / 1000, angle: 0.5 },
  standard: { fraction: 1 / 2500, angle: 0.3 },
  fine: { fraction: 1 / 10000, angle: 0.1 },
};

/** The accuracies in the order the dialog lists them. */
export const STL_ACCURACY_CHOICES: readonly StlAccuracyChoice[] = ['coarse', 'standard', 'fine', 'custom'];

/** The choices of the dialog of the export, kept across reloads as preferences of the user, not in the part. */
export interface StlSettings {
  readonly accuracy: StlAccuracyChoice;
  /** The deviation of the accuracy Custom, in mm. */
  readonly deviation: number;
  /** The angle of the accuracy Custom, in rad. */
  readonly angle: number;
  readonly format: StlFormatView;
  readonly files: StlFiles;
}

/**
 * The choices before the user made any: Standard, binary, one file. Custom starts at a hundredth of a millimetre, about
 * Standard for a part of 25 mm, and the angle of Standard.
 */
export const DEFAULT_STL_SETTINGS: StlSettings = {
  accuracy: 'standard',
  deviation: 0.01,
  angle: STL_PRESETS.standard.angle,
  format: 'binary',
  files: 'one',
};

/** The key under which the choices of the dialog are stored. */
export const STL_SETTINGS_KEY = 'purrametric.stl';

/** The largest angle of the accuracy Custom: a right angle, as the dialog takes it (`acute`). */
const RIGHT_ANGLE = Math.PI / 2;

/** `value` if it is one of `choices`. */
function oneOf<T extends string>(value: unknown, choices: readonly T[]): T | null {
  return choices.find((choice) => choice === value) ?? null;
}

/** `value` if it is a number above 0 and below `limit`. */
function positiveBelow(value: unknown, limit: number): number | null {
  return typeof value === 'number' && value > 0 && value < limit ? value : null;
}

/**
 * The choices as stored in `text`; every field missing or invalid takes its default, none stored all defaults.
 *
 * # Preconditions
 * None.
 */
export function parseStlSettings(text: string | null): StlSettings {
  let parsed: unknown = null;
  try {
    parsed = text === null ? null : JSON.parse(text);
  } catch {
    // Not JSON: as if nothing were stored.
  }
  const s = isRecord(parsed) ? parsed : {};
  const d = DEFAULT_STL_SETTINGS;
  return {
    accuracy: oneOf(s.accuracy, STL_ACCURACY_CHOICES) ?? d.accuracy,
    deviation: positiveBelow(s.deviation, Number.POSITIVE_INFINITY) ?? d.deviation,
    angle: positiveBelow(s.angle, RIGHT_ANGLE) ?? d.angle,
    format: oneOf<StlFormatView>(s.format, ['binary', 'ascii']) ?? d.format,
    files: oneOf<StlFiles>(s.files, ['one', 'perBody']) ?? d.files,
  };
}

/**
 * The accuracy a request asks for with `settings`: a preset as a fraction of the size of the solids, Custom as the
 * deviation in mm.
 *
 * # Preconditions
 * None.
 */
export function stlAccuracy(settings: StlSettings): StlAccuracyView {
  if (settings.accuracy === 'custom') {
    return { deviation: { type: 'absolute', mm: settings.deviation }, angle: settings.angle };
  }
  const preset = STL_PRESETS[settings.accuracy];
  return { deviation: { type: 'relative', fraction: preset.fraction }, angle: preset.angle };
}

/**
 * Exports `bodies` of the applied part named `part` as STL files with `settings`: one file named after the part, or
 * with `perBody` one file per solid named after the part and the solid, one request each. Every file the kernel writes
 * is offered to save, and once saved told with its triangles and its deviation; a file the kernel refuses is not, and
 * the store tells the user why. Resolves whether every file was written and saved.
 *
 * # Preconditions
 * `part` is a part name; `bodies` is not empty.
 */
export async function exportStlFiles(
  context: CommandContext,
  part: string,
  bodies: readonly NamedBody[],
  settings: StlSettings,
): Promise<boolean> {
  const { app, t } = context;
  const files =
    settings.files === 'perBody'
      ? bodies.map((body) => ({ fileName: stlBodyFileName(part, body.name, t), bodies: [body] }))
      : [{ fileName: stlFileName(part), bodies }];
  const accuracy = stlAccuracy(settings);
  let all = true;
  for (const file of files) {
    // One after the other: each file is offered and told before the next is asked for, so that the messages come in
    // the order of the files and the bytes of one file at a time are held.
    // oxlint-disable-next-line eslint/no-await-in-loop
    const written = await app.actions.exportStl({ bodies: [...file.bodies], accuracy, format: settings.format });
    if (written === null) {
      all = false;
      continue;
    }
    // oxlint-disable-next-line eslint/no-await-in-loop
    if (!(await offerFile(context, written.bytes, file.fileName))) {
      all = false;
      continue;
    }
    app.actions.notify('info', {
      kind: 'stlWritten',
      file: file.fileName,
      triangles: written.triangles,
      deviation: written.deviation,
    });
  }
  return all;
}
