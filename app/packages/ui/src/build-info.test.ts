import { PROTOCOL_VERSION } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { type AppBuild, versionRows, versionText } from './build-info';
import { formatTime, type MessageKey, type MessageParams, translate } from './i18n/i18n';

/** The English text of a key. */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('en', key, params);
}

/** A build from a commit, its files as committed. */
const BUILD: AppBuild = {
  version: '2.0.0',
  commit: '0123456789abcdef0123456789abcdef01234567',
  modified: false,
  builtAt: 1_700_000_000_000,
};

describe('versionRows', () => {
  it('lists the application, its commit and build time, the kernel and the protocol', () => {
    expect(versionRows(BUILD, '1.17.12', 'en', t)).toEqual([
      { label: t('version.application'), value: '2.0.0' },
      { label: t('version.commit'), value: BUILD.commit },
      { label: t('version.built'), value: formatTime('en', BUILD.builtAt) },
      { label: t('version.kernel'), value: '1.17.12' },
      { label: t('version.protocol'), value: String(PROTOCOL_VERSION) },
    ]);
  });

  it('marks the commit of a build whose files had changes not committed', () => {
    const rows = versionRows({ ...BUILD, modified: true }, '1.17.12', 'en', t);
    expect(rows[1]?.value).toBe(t('version.commitModified', { commit: BUILD.commit ?? '' }));
  });

  it('says where the commit is unknown and where no kernel is connected', () => {
    const rows = versionRows({ ...BUILD, commit: null, modified: true }, null, 'en', t);
    expect(rows[1]?.value).toBe(t('version.unknown'));
    expect(rows[3]?.value).toBe(t('version.notConnected'));
  });
});

describe('versionText', () => {
  it('puts every row on a line of its own, its label before its value', () => {
    expect(
      versionText([
        { label: 'Kernel', value: '1.17.12' },
        { label: 'Protocol', value: '98' },
      ]),
    ).toBe('Kernel: 1.17.12\nProtocol: 98');
  });

  it('gives no text for no rows', () => {
    expect(versionText([])).toBe('');
  });
});
