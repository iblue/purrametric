import { base64, encodeEnvelope } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';

import { addressIn, decodeDrawing, drawingCall, memberExpression } from './debug-drawing';

describe('drawingCall', () => {
  it('passes the address of a value and a pointer or reference as it is', () => {
    expect(drawingCall('pm_geometry::curve::Curve', 'curve')).toEqual({
      draw: 'pm_server::debug::pm_debug_curve(&curve)',
      length: 'pm_server::debug::pm_debug_len()',
    });
    expect(drawingCall('&pm_topology::world::World', 'world')?.draw).toBe('pm_server::debug::pm_debug_world(world)');
    expect(drawingCall('*mut pm_features::state::State', 'self.state')?.draw).toBe(
      'pm_server::debug::pm_debug_state(self.state)',
    );
    expect(drawingCall('pm_topology::handles::FaceRef', 'face')?.draw).toBe('pm_server::debug::pm_debug_face(&face)');
  });

  it('has no call for a type no function draws', () => {
    expect(drawingCall('&[u8]', 'request')).toBeNull();
    expect(drawingCall('*mut pm_api::session::Session', 'self')).toBeNull();
  });
});

describe('memberExpression', () => {
  it('reaches a field of a value directly and of a pointer or reference through it', () => {
    expect(memberExpression('extruded', 'pm_geometric_algorithms::create::Extruded', 'surface')).toBe(
      'extruded.surface',
    );
    expect(memberExpression('world', '*mut pm_topology::world::World', 'faces')).toBe('(*world).faces');
    expect(memberExpression('(*world).faces', 'pm_arena::arena::Arena', 'root')).toBe('(*world).faces.root');
  });

  it('has none for a member that is no field', () => {
    expect(memberExpression('loops', 'alloc::vec::Vec<u32>', '[0]')).toBeNull();
    expect(memberExpression('loops', 'alloc::vec::Vec<u32>', 'len()')).toBeNull();
  });
});

describe('addressIn', () => {
  it('takes the address from a pointer as the debugger writes it', () => {
    expect(addressIn('(*mut u8) 0x7ffff0001190')).toBe('0x7ffff0001190');
    expect(addressIn('Cannot access memory')).toBeNull();
  });
});

describe('decodeDrawing', () => {
  it('reads the view of an envelope in base64', () => {
    const envelope = encodeEnvelope({ values: [{ description: 'line over [0, 1]', shapes: [] }] });
    expect(decodeDrawing(base64(envelope)).values[0]?.description).toBe('line over [0, 1]');
  });
});
