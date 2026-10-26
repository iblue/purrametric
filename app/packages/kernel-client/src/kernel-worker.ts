// The entry of the web worker that runs the kernel: it instantiates the module on `start` and passes each request to
// it. A panic kills the instance; the worker reports it and the main thread ends the worker.
import { KernelDied, KernelInstance } from './kernel-instance';
import type { FromWorker, ToWorker } from './worker-messages';

let instance: KernelInstance | null = null;

/** Posts a message to the main thread, transferring the reply's bytes. */
function post(message: FromWorker): void {
  postMessage(message, { transfer: message.type === 'reply' ? [message.bytes] : [] });
}

/** Loads the module and reports the new session. */
async function start(wasmUrl: string): Promise<void> {
  try {
    const response = await fetch(wasmUrl);
    if (!response.ok) {
      post({ type: 'failed', detail: `HTTP ${response.status} for ${wasmUrl}` });
      return;
    }
    instance = await KernelInstance.instantiate(await response.arrayBuffer());
    post({ type: 'ready', build: instance.build });
  } catch (error) {
    post({ type: 'failed', detail: String(error) });
  }
}

/** Processes one request on the instance. */
function request(bytes: ArrayBuffer): void {
  if (!instance) {
    post({ type: 'failed', detail: 'request before the module was ready' });
    return;
  }
  try {
    post({ type: 'reply', bytes: instance.request(new Uint8Array(bytes)) });
  } catch (error) {
    post({ type: 'died', detail: error instanceof KernelDied ? error.detail : String(error) });
  }
}

addEventListener('message', (event: MessageEvent<ToWorker>) => {
  const message = event.data;
  switch (message.type) {
    case 'start':
      void start(message.wasmUrl);
      break;
    case 'request':
      request(message.bytes);
      break;
  }
});
