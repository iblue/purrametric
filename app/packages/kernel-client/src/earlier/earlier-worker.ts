// The entry of the web worker that runs the kernel of the earlier application: it loads the module, lets it locate
// one file and reports the outcome. The main thread ends the worker afterwards.
import { EarlierInstance } from './earlier-instance';
import type { FromEarlierWorker, ToEarlierWorker } from './earlier-messages';
import { locateWith } from './locate';

/** Loads the module at `wasmUrl` and locates `content` with it. */
async function locate(wasmUrl: string, content: string): Promise<FromEarlierWorker> {
  const response = await fetch(wasmUrl);
  if (!response.ok) {
    return { type: 'failed', detail: `HTTP ${response.status} for ${wasmUrl}` };
  }
  const instance = await EarlierInstance.instantiate(await response.arrayBuffer(), {
    now: () => performance.now(),
    unixMs: () => Date.now(),
  });
  return locateWith(instance, content);
}

addEventListener('message', (event: MessageEvent<ToEarlierWorker>) => {
  const { wasmUrl, content } = event.data;
  locate(wasmUrl, content).then(
    (outcome) => postMessage(outcome),
    (error: unknown) => {
      const failed: FromEarlierWorker = { type: 'failed', detail: String(error) };
      postMessage(failed);
    },
  );
});
