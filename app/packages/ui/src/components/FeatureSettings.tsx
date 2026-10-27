// The feature settings: the page of the mode, which its module in the registry of modes provides (the page of the
// feature being edited, of the open sketch or of a value it asks for, or a hint in the model).
import { useAppState } from '../context';
import { MODES } from '../modes/registry';

/** The feature settings. */
export function FeatureSettings() {
  const { Page, confirmation } = MODES[useAppState((state) => state.mode.kind)];
  return (
    <div className="pm">
      <Page confirmation={confirmation} />
    </div>
  );
}
