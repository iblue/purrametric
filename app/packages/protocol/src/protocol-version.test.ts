// The version of the protocol the app compares in the handshake is the one the kernel of the same sources has. The tests
// of the kernel write it anew without comparing it, so a number raised in one of the two places alone shows here.
import { describe, expect, it } from 'vitest';

// The suffix `?raw` makes the import the text of the file, whose default export the plugin cannot see.
// oxlint-disable-next-line import/default
import kernelSource from '../../../../kernel/crates/protocol/src/lib.rs?raw';
import { PROTOCOL_VERSION } from './generated/ProtocolVersion';

describe('PROTOCOL_VERSION', () => {
  it('is that of the kernel', () => {
    const [, version] = /^pub const PROTOCOL_VERSION: u32 = (\d+);$/m.exec(kernelSource) ?? [];
    expect(version).toBe(String(PROTOCOL_VERSION));
  });
});
