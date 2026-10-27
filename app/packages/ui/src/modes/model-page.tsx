// The page of the feature settings in the model, where no page or sketch is open: a hint.
import { useTranslate } from '../context';

/** The hint in the model. */
export function ModelPage() {
  const t = useTranslate();
  return <div className="pm-empty">{t('pm.empty')}</div>;
}
