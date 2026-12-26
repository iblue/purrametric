// The request log for developers, like a browser's network panel: every request with its kind, purpose, status,
// times and sizes, newest first. Beside the time until its reply was handled stands the time until the reply arrived,
// where the browser tells it. The detail column shows what the transport or the kernel reported for developers,
// as it was reported.
import { useAppState, useTranslate, useUiContext } from '../context';
import { Icon } from '../icons';

/** The request log. */
export function RequestLog() {
  const t = useTranslate();
  const { ui } = useUiContext();
  const entries = useAppState((state) => state.requestLog);
  return (
    <div className="klog" role="log" aria-label={t('log.title')}>
      <div className="klog-bar">
        <span className="klog-title">
          <Icon name="log" />
          {t('log.title')}
        </span>
        <span className="klog-count">{t('log.count', { count: entries.length })}</span>
        <span className="tb-spacer" />
        <button
          className="pm-x"
          title={t('common.close')}
          aria-label={t('common.close')}
          onClick={() => ui.setState({ logOpen: false })}
        >
          {t('pm.removeSymbol')}
        </button>
      </div>
      <div className="klog-list">
        <table className="klog-table">
          <thead>
            <tr>
              <th>{t('log.id')}</th>
              <th>{t('log.type')}</th>
              <th>{t('log.purpose')}</th>
              <th>{t('log.status')}</th>
              <th>{t('log.waited')}</th>
              <th>{t('log.arrived')}</th>
              <th>{t('log.ran')}</th>
              <th>{t('log.up')}</th>
              <th>{t('log.down')}</th>
              <th>{t('log.detail')}</th>
            </tr>
          </thead>
          <tbody>
            {entries.toReversed().map((entry) => (
              <tr key={entry.id} className={`st-${entry.status}`}>
                <td>{entry.id}</td>
                <td>{t(`log.request.${entry.type}`)}</td>
                <td>{t(`log.purpose.${entry.purpose}`)}</td>
                <td>{t(`log.status.${entry.status}`)}</td>
                <td>{entry.sentAt === null ? '' : t('log.ms', { ms: entry.sentAt - entry.queuedAt })}</td>
                <td>
                  {entry.sentAt === null || entry.network === null
                    ? ''
                    : t('log.ms', { ms: entry.network.receivedAt - entry.sentAt })}
                </td>
                <td>
                  {entry.sentAt === null || entry.doneAt === null
                    ? ''
                    : t('log.ms', { ms: entry.doneAt - entry.sentAt })}
                </td>
                <td>{entry.requestBytes ?? ''}</td>
                <td>{entry.replyBytes ?? ''}</td>
                <td>{entry.detail ?? ''}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </div>
  );
}
