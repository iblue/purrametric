import { base64 } from '@purrametric/kernel-client/testing';
import { encodeEnvelope } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import {
  addressIn,
  decodeDrawing,
  drawingCall,
  drawingKey,
  isIdType,
  memberExpression,
  worldAmong,
} from './debug-drawing';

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

  it('passes an ID by its index with the address of the world it is drawn in', () => {
    const world = { expression: 'world', type: '&mut pm_topology::world::World' };
    expect(drawingCall('pm_topology::ids::EdgeId', 'EdgeId(16)', world)?.draw).toBe(
      'pm_server::debug::pm_debug_edge_id(16, world)',
    );
    const owned = { expression: 'result', type: 'pm_topology::world::World' };
    expect(drawingCall('&pm_topology::ids::FaceId', 'FaceId(0)', owned)?.draw).toBe(
      'pm_server::debug::pm_debug_face_id(0, &result)',
    );
  });

  it('has no call for an ID without a world or that is not written as an ID', () => {
    expect(drawingCall('pm_topology::ids::EdgeId', 'EdgeId(16)')).toBeNull();
    const world = { expression: 'world', type: 'pm_topology::world::World' };
    expect(drawingCall('pm_topology::ids::EdgeId', 'edge', world)).toBeNull();
  });

  it('has no call for a type no function draws', () => {
    expect(drawingCall('&[u8]', 'request')).toBeNull();
    expect(drawingCall('*mut pm_api::session::Session', 'self')).toBeNull();
  });
});

describe('drawingKey', () => {
  it('keys an ID by the ID its printer writes, also without an expression, and any other value by its expression', () => {
    expect(drawingKey('pm_topology::ids::EdgeId', null, 'EdgeId(16)')).toBe('EdgeId(16)');
    expect(drawingKey('pm_topology::ids::EdgeId', 'id', 'EdgeId(16)')).toBe('EdgeId(16)');
    expect(drawingKey('pm_geometry::curve::Curve', 'curve', 'Line(…)')).toBe('curve');
  });

  it('has none for a value without an expression, an ID written otherwise, or a type no function draws', () => {
    expect(drawingKey('pm_geometry::curve::Curve', null, 'Line(…)')).toBeNull();
    expect(drawingKey('pm_topology::ids::EdgeId', null, 'pm_topology::ids::EdgeId {__0: 17}')).toBeNull();
    expect(drawingKey('u32', 'count', '3')).toBeNull();
    expect(isIdType('*const pm_topology::ids::VertexId')).toBe(true);
    expect(isIdType('pm_topology::world::World')).toBe(false);
  });
});

describe('worldAmong', () => {
  it('finds the first world, also behind a pointer or reference', () => {
    const variables = [
      { expression: 'p', type: 'pm_operations::sweep::Profile' },
      { expression: 'world', type: '&mut pm_topology::world::World' },
      { expression: 'other', type: 'pm_topology::world::World' },
    ];
    expect(worldAmong(variables)).toEqual(variables[1]);
    expect(worldAmong(variables.slice(0, 1))).toBeNull();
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
    const envelope = encodeEnvelope({ values: [{ description: 'line over [0, 1]', shapes: [], names: [] }] });
    expect(decodeDrawing(base64(envelope)).values[0]?.description).toBe('line over [0, 1]');
  });
});
