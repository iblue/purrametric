import { describe, expect, it } from 'vitest';

import { BUFFER_ALIGNMENT, decodeEnvelope, EnvelopeError } from './envelope';
import type { F32Buffer, U32Buffer } from './generated';

/** Builds an envelope as the kernel does: header length, JSON header, padding, aligned buffers. */
function envelope(header: object, buffers: Uint8Array): ArrayBuffer {
  const json = new TextEncoder().encode(JSON.stringify(header));
  const base = Math.ceil((4 + json.length) / BUFFER_ALIGNMENT) * BUFFER_ALIGNMENT;
  const bytes = new Uint8Array(base + buffers.length);
  new DataView(bytes.buffer).setUint32(0, json.length, true);
  bytes.set(json, 4);
  bytes.set(buffers, base);
  return bytes.buffer;
}

describe('decodeEnvelope', () => {
  it('turns buffer references into typed array views', () => {
    const buffers = new Uint8Array(16);
    new Float32Array(buffers.buffer, 0, 2).set([1.5, 2.5]);
    new Uint32Array(buffers.buffer, 8, 2).set([7, 9]);
    const header = {
      mesh: {
        positions: { $buffer: 'f32', offset: 0, len: 2 } satisfies F32Buffer,
        triangles: { $buffer: 'u32', offset: 8, len: 2 } satisfies U32Buffer,
      },
      label: 'x',
    };

    const decoded = decodeEnvelope<{ mesh: { positions: F32Buffer; triangles: U32Buffer }; label: string }>(
      envelope(header, buffers),
    );

    expect(Array.from(decoded.mesh.positions)).toEqual([1.5, 2.5]);
    expect(Array.from(decoded.mesh.triangles)).toEqual([7, 9]);
    expect(decoded.label).toBe('x');
  });

  it('rejects a buffer outside the envelope', () => {
    const header = { positions: { $buffer: 'f32', offset: 0, len: 4 } };
    expect(() => decodeEnvelope(envelope(header, new Uint8Array(8)))).toThrow(EnvelopeError);
  });

  it('rejects bytes without a header', () => {
    expect(() => decodeEnvelope(new ArrayBuffer(2))).toThrow(EnvelopeError);
  });
});
