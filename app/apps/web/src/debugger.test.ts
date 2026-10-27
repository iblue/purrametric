import { DAP_EVENT, type DebugProtocol } from '@purrametric/kernel-client';
import { describe, expect, it } from 'vitest';

import { type HotEvents, hotChannel } from './debugger';

/** Vite's hot events in memory: what was sent, and the listeners by event. */
function hotEvents() {
  const sent: [string, DebugProtocol.ProtocolMessage][] = [];
  const listeners = new Map<string, Set<(message: DebugProtocol.ProtocolMessage) => void>>();
  const hot: HotEvents = {
    send: (event, payload) => {
      sent.push([event, payload]);
    },
    on: (event, listener) => {
      const known = listeners.get(event) ?? new Set();
      known.add(listener);
      listeners.set(event, known);
    },
    off: (event, listener) => {
      listeners.get(event)?.delete(listener);
    },
  };
  const emit = (event: string, message: DebugProtocol.ProtocolMessage) =>
    listeners.get(event)?.forEach((listener) => listener(message));
  return { hot, sent, emit };
}

describe('hotChannel', () => {
  const message: DebugProtocol.Request = { seq: 1, type: 'request', command: 'threads' };

  it('sends the messages of the client as events of the bridge', () => {
    const { hot, sent } = hotEvents();
    hotChannel(hot).send(message);
    expect(sent).toEqual([[DAP_EVENT, message]]);
  });

  it('passes the events of the bridge to the listener until it stops listening', () => {
    const { hot, emit } = hotEvents();
    const received: unknown[] = [];
    const stop = hotChannel(hot).listen((m) => received.push(m));
    emit(DAP_EVENT, message);
    stop();
    emit(DAP_EVENT, message);
    expect(received).toEqual([message]);
  });
});
