import { describe, expect, it } from 'vitest';

import { BUFFER_ALIGNMENT, decodeEnvelope, encodeEnvelope, EnvelopeError } from './envelope';
import type { F32Buffer, F64Buffer, U8Buffer, U32Buffer } from './generated';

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
      encodeEnvelope(header, buffers),
    );

    expect(Array.from(decoded.mesh.positions)).toEqual([1.5, 2.5]);
    expect(Array.from(decoded.mesh.triangles)).toEqual([7, 9]);
    expect(decoded.label).toBe('x');
  });

  it('turns a buffer of bytes into a byte view, and the buffer after it starts aligned', () => {
    // Five bytes, padded to the alignment, then a u32: as the kernel lays out a file followed by another buffer.
    const buffers = new Uint8Array(BUFFER_ALIGNMENT + 4);
    buffers.set([1, 2, 3, 4, 5]);
    new Uint32Array(buffers.buffer, BUFFER_ALIGNMENT, 1).set([9]);
    const header = {
      file: { $buffer: 'u8', offset: 0, len: 5 } satisfies U8Buffer,
      after: { $buffer: 'u32', offset: BUFFER_ALIGNMENT, len: 1 } satisfies U32Buffer,
    };

    const decoded = decodeEnvelope<{ file: U8Buffer; after: U32Buffer }>(encodeEnvelope(header, buffers));

    expect(decoded.file).toBeInstanceOf(Uint8Array);
    expect(Array.from(decoded.file)).toEqual([1, 2, 3, 4, 5]);
    expect(Array.from(decoded.after)).toEqual([9]);
    const outside = { file: { $buffer: 'u8', offset: 0, len: 6 } };
    expect(() => decodeEnvelope(encodeEnvelope(outside, new Uint8Array(5)))).toThrow(EnvelopeError);
  });

  it('turns a buffer of doubles into a view that keeps every bit', () => {
    const values = [0.1, -1 / 3];
    const header = { points: { $buffer: 'f64', offset: 0, len: 2 } satisfies F64Buffer };
    const buffers = new Uint8Array(new Float64Array(values).buffer);
    const decoded = decodeEnvelope<{ points: F64Buffer }>(encodeEnvelope(header, buffers));
    expect(decoded.points).toBeInstanceOf(Float64Array);
    expect(Array.from(decoded.points)).toEqual(values);
  });

  it('leaves an object alone whose $buffer names no type of elements', () => {
    const header = { odd: { $buffer: 'toString', offset: 0, len: 1 } };
    expect(decodeEnvelope(encodeEnvelope(header))).toEqual(header);
  });

  it('rejects a buffer outside the envelope', () => {
    const header = { positions: { $buffer: 'f32', offset: 0, len: 4 } };
    expect(() => decodeEnvelope(encodeEnvelope(header, new Uint8Array(8)))).toThrow(EnvelopeError);
  });

  it('rejects bytes without a header', () => {
    expect(() => decodeEnvelope(new ArrayBuffer(2))).toThrow(EnvelopeError);
  });

  it('starts the buffers at the next multiple of the alignment after the header', () => {
    for (const label of ['', 'a', 'abcdefgh']) {
      const buffers = new Uint8Array(new Float32Array([3.5, 4.5]).buffer);
      const header = { label, positions: { $buffer: 'f32', offset: 0, len: 2 } satisfies F32Buffer };
      const bytes = encodeEnvelope(header, buffers);
      expect((bytes.byteLength - buffers.length) % BUFFER_ALIGNMENT).toBe(0);
      const decoded = decodeEnvelope<{ label: string; positions: F32Buffer }>(bytes);
      expect(decoded.label).toBe(label);
      expect(Array.from(decoded.positions)).toEqual([3.5, 4.5]);
    }
  });
});
