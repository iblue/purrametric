// What the build of the application says of itself (its version, the commit it was built from, when), and the versions
// the dialog Version lists: those of the application, of the kernel it is connected to and of their protocol.
import { PROTOCOL_VERSION } from '@purrametric/protocol';

import { formatTime, type Locale, type Translate } from './i18n/i18n';

/**
 * The build of the application, as the entry point that builds it knows it.
 *
 * # Invariants
 * `version` is not empty; `commit` is the full hash of a commit where it is not none. The entry point establishes both.
 */
export interface AppBuild {
  /** The version of the application, e.g. `2.0.0`. */
  readonly version: string;
  /** The commit the application was built from, or none where the build could not tell (e.g. outside a repository). */
  readonly commit: string | null;
  /** Whether the files the application was built from had changes that were not committed. */
  readonly modified: boolean;
  /** When the application was built, in milliseconds since 1970 (UTC). */
  readonly builtAt: number;
}

/** A line of the dialog Version: what it names and its value. */
export interface VersionRow {
  readonly label: string;
  readonly value: string;
}

/**
 * The lines of the dialog Version: the version of the application, the commit it was built from (marked where the
 * files had changes not committed), when it was built, the version of the kernel's build (`kernel`, none while no
 * kernel is connected) and that of the protocol between them.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(1).
 */
export function versionRows(build: AppBuild, kernel: string | null, locale: Locale, t: Translate): VersionRow[] {
  const commit =
    build.commit === null
      ? t('version.unknown')
      : build.modified
        ? t('version.commitModified', { commit: build.commit })
        : build.commit;
  return [
    { label: t('version.application'), value: build.version },
    { label: t('version.commit'), value: commit },
    { label: t('version.built'), value: formatTime(locale, build.builtAt) },
    { label: t('version.kernel'), value: kernel ?? t('version.notConnected') },
    { label: t('version.protocol'), value: String(PROTOCOL_VERSION) },
  ];
}

/**
 * The lines of the dialog Version as text to copy: one line per row, its label, a colon and its value.
 *
 * # Preconditions
 * None.
 */
export function versionText(rows: readonly VersionRow[]): string {
  return rows.map((row) => `${row.label}: ${row.value}`).join('\n');
}
