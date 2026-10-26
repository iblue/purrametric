// The state of the connection to the kernel while it is not ready: connecting, unreachable (with a retry), or a
// kernel that speaks another version of the protocol.
import { PROTOCOL_VERSION } from '@purrametric/protocol';

import { useAppState, useTranslate, useUiContext } from '../context';

/** The connection banner. */
export function ConnectionBanner() {
  const t = useTranslate();
  const { app } = useUiContext();
  const connection = useAppState((state) => state.connection);
  switch (connection.status) {
    case 'ready':
      return null;
    case 'connecting':
      return (
        <div className="connection" role="status">
          {t('connection.connecting')}
        </div>
      );
    case 'unreachable':
      return (
        <div className="connection error" role="alert">
          <span>{t('connection.unreachable')}</span>
          <button className="btn" onClick={() => void app.actions.start()}>
            {t('connection.retry')}
          </button>
        </div>
      );
    case 'incompatible':
      return (
        <div className="connection error" role="alert">
          {t('connection.incompatible', { kernel: String(connection.kernelVersion), ui: String(PROTOCOL_VERSION) })}
        </div>
      );
  }
}
