// The badge of what the user waits for: a request the kernel works on, or a file of the earlier application its
// kernel locates. Shown when that takes longer than a moment, with the time it has taken and a button that cancels it:
// a request where the transport can, the locating always.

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
  const locating = useAppState((state) => state.locating);
  const canCancel = useAppState((state) => state.canCancel);
  const [now, setNow] = useState(() => performance.now());
  // What the user waits for: the earlier kernel comes first, as the request of the file follows it.
  const since = locating ?? busy?.since ?? null;
  const cancellable = locating !== null || (canCancel && busy !== null && busy.cancellable);
  useEffect(() => {
    if (since === null) {
      return;
    }
    const timer = setInterval(() => setNow(performance.now()), BUSY_TICK_MS);
    return () => clearInterval(timer);
  }, [since]);
  const elapsed = since === null ? 0 : now - since;
  const shown = since !== null && elapsed >= BUSY_BADGE_DELAY_MS;
  return (
    <div className={`busy-badge${shown ? ' on' : ''}`} role="status" aria-hidden={!shown}>
      {shown && (
        <>
          <span className="busy-spin" />
          <span>{t(locating === null ? 'busy.working' : 'busy.locating', { seconds: elapsed / MS_PER_SECOND })}</span>
          {cancellable && (
            <button className="busy-cancel" onClick={() => app.actions.cancel()}>
              {t('common.cancel')}
            </button>
          )}
        </>
      )}
    </div>
  );
}
