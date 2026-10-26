import type { DebugProtocol } from '@vscode/debugprotocol';
import { describe, expect, it } from 'vitest';

import { type DapChannel, DapClient, DapError } from './dap-client';

/** A channel that records what the client sends and lets the test answer. */
class FakeChannel implements DapChannel {
  readonly sent: DebugProtocol.ProtocolMessage[] = [];
  private listener: ((message: DebugProtocol.ProtocolMessage) => void) | null = null;

  send(message: DebugProtocol.ProtocolMessage): void {
    this.sent.push(message);
  }

  listen(listener: (message: DebugProtocol.ProtocolMessage) => void): () => void {
    this.listener = listener;
    return () => {
      this.listener = null;
    };
  }

  get listening(): boolean {
    return this.listener !== null;
  }

  receive(message: DebugProtocol.ProtocolMessage): void {
    this.listener?.(message);
  }

  respond(requestSeq: number, command: string, body: unknown, success = true, message?: string): void {
    const response: DebugProtocol.Response = {
      seq: 0,
      type: 'response',
      request_seq: requestSeq,
      command,
      success,
      body,
      ...(message === undefined ? {} : { message }),
    };
    this.receive(response);
  }
}

describe('DapClient', () => {
  it('numbers its requests and resolves each with the body of its response, in any order', async () => {
    const channel = new FakeChannel();
    const client = new DapClient(channel);
    const threads = client.request('threads', {});
    const stack = client.request('stackTrace', { threadId: 3 });
    expect(channel.sent.map((m) => m.seq)).toEqual([1, 2]);
    expect(channel.sent[1]).toMatchObject({ type: 'request', command: 'stackTrace', arguments: { threadId: 3 } });
    channel.respond(2, 'stackTrace', { stackFrames: [], totalFrames: 0 });
    channel.respond(1, 'threads', { threads: [{ id: 3, name: 'main' }] });
    await expect(threads).resolves.toEqual({ threads: [{ id: 3, name: 'main' }] });
    await expect(stack).resolves.toEqual({ stackFrames: [], totalFrames: 0 });
  });

  it('rejects a refused request with the message of the debugger', async () => {
    const channel = new FakeChannel();
    const client = new DapClient(channel);
    const step = client.request('next', { threadId: 1 });
    channel.respond(1, 'next', undefined, false, 'the program is not being run');
    await expect(step).rejects.toEqual(new DapError('next', 'the program is not being run'));
  });

  it('hands events to its listeners until they unsubscribe', () => {
    const channel = new FakeChannel();
    const client = new DapClient(channel);
    const seen: string[] = [];
    const stop = client.onEvent((event) => seen.push(event.event));
    const stopped: DebugProtocol.Event = { seq: 1, type: 'event', event: 'stopped' };
    channel.receive(stopped);
    stop();
    const continued: DebugProtocol.Event = { seq: 2, type: 'event', event: 'continued' };
    channel.receive(continued);
    expect(seen).toEqual(['stopped']);
  });

  it('rejects waiting requests and stops listening when disposed', async () => {
    const channel = new FakeChannel();
    const client = new DapClient(channel);
    const waiting = client.request('threads', {});
    client.dispose();
    await expect(waiting).rejects.toBeInstanceOf(DapError);
    expect(channel.listening).toBe(false);
  });
});
