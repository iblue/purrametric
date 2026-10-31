// The X-Ray of the Evaluate tab: the inspector on its own, for looking into the kernel's representation of the model
// without a debugger. A click on a face, an edge or a vertex shows its fields, and the 3D view its mesh.
import { useTranslate } from '../context';
import { Icon } from '../icons';
import { Inspector } from './Inspector';

/** The X-Ray. */
export function XRayPanel() {
  const t = useTranslate();
  return (
    <div className="debug-panel">
      <div className="debug-title">
        <Icon name="xray" />
        <div className="debug-state">{t('command.xray')}</div>
      </div>
      <Inspector title="xray.fields" hint="xray.hint" />
    </div>
  );
}
