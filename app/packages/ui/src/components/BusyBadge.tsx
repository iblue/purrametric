// The badge of a running request: shown when the kernel works longer than a moment, with the time it has worked and
// a button that cancels it where the transport can.
import { useEffect, useState } from 'react';

import { useAppState, useTranslate, useUiContext } from '../context';

/** How long a request runs before the badge shows, in milliseconds: shorter requests would only make it flicker. */
export const BUSY_BADGE_DELAY_MS = 300;

/** How often the shown time is updated, in milliseconds: a tenth of a second, the precision it is shown with. */
export const BUSY_TICK_MS = 100;

/** Milliseconds per second, for showing the time in seconds. */
const MS_PER_SECOND = 1000;

/** The busy badge. */
export function BusyBadge() {
  const t = useTranslate();
  const { app } = useUiContext();
  const busy = useAppState((state) => state.busy);
  const canCancel = useAppState((state) => state.canCancel);
  const [now, setNow] = useState(() => performance.now());
  useEffect(() => {
    if (!busy) {
      return;
    }
    const timer = setInterval(() => setNow(performance.now()), BUSY_TICK_MS);
    return () => clearInterval(timer);
  }, [busy]);
  const elapsed = busy ? now - busy.since : 0;
  const shown = busy !== null && elapsed >= BUSY_BADGE_DELAY_MS;
  return (
    <div className={`busy-badge${shown ? ' on' : ''}`} role="status" aria-hidden={!shown}>
      {shown && (
        <>
          <span className="busy-spin" />
          <span>{t('busy.working', { seconds: elapsed / MS_PER_SECOND })}</span>
          {canCancel && busy.cancellable && (
            <button className="busy-cancel" onClick={() => app.actions.cancel()}>
              {t('common.cancel')}
            </button>
          )}
        </>
      )}
    </div>
  );
}
