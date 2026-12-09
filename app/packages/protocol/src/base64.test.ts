import { describe, expect, it } from 'vitest';

import { encodeBase64 } from './base64';

describe('encodeBase64', () => {
  it('writes bytes as the standard gives them', () => {
    const encoded = ['', 'f', 'fo', 'foo', 'foob', 'fooba', 'foobar'].map((text) =>
      encodeBase64(new TextEncoder().encode(text)),
    );
    expect(encoded).toEqual(['', 'Zg==', 'Zm8=', 'Zm9v', 'Zm9vYg==', 'Zm9vYmE=', 'Zm9vYmFy']);
  });

  it('writes every byte value in a long run of bytes', () => {
    const bytes = Uint8Array.from({ length: 300_000 }, (_, i) => i % 256);
    const back = Uint8Array.from(atob(encodeBase64(bytes)), (c) => c.charCodeAt(0));
    expect(back).toEqual(bytes);
  });
});
