// Locating a file of the earlier application with an instance of its kernel: the message `locate` of the earlier
// kernel's service takes the document of the file and answers it with what its references resolve to, in space.
import { EarlierAbiError, EarlierDied, type EarlierInstance } from './earlier-instance';
import type { FromEarlierWorker } from './earlier-messages';

/**
 * Lets `instance` locate the file `content` and gives the outcome as the worker reports it: the located file as
 * text, the reason the earlier kernel refuses it, or the failure of the instance. A text that is no JSON is refused
 * here: the earlier kernel takes a document.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * One regeneration of the part by the earlier kernel, and the document parsed and written once on each side.
 */
export function locateWith(instance: Pick<EarlierInstance, 'request' | 'commit'>, content: string): FromEarlierWorker {
  let part: unknown;
  try {
    part = JSON.parse(content);
  } catch {
    return { type: 'refused', detail: 'the file is no JSON' };
  }
  try {
    const answer = instance.request({ type: 'locate', part });
    return answer.ok
      ? { type: 'located', content: JSON.stringify(answer.result), commit: instance.commit }
      : { type: 'refused', detail: answer.error };
  } catch (error) {
    if (error instanceof EarlierDied || error instanceof EarlierAbiError) {
      return { type: 'failed', detail: error.message };
    }
    throw error;
  }
}
