// The page of the feature settings while a feature is edited: the page of the feature's module under a head with its
// name, the error or the warnings of the preview, and the commands that apply or drop the draft.
import type { FeatureDraft, PreviewMode } from '@purrametric/store';
import { shownAnswer } from '@purrametric/store';

import { commandAction, ErrorBox, PageHeader, WarningBox } from '../components/PageHeader';
import { PageKeys } from '../components/PageKeys';
import { useCommandContext } from '../components/use-commands';
import { useAppState, useNameLabel, useNameText, useTranslate, useUi } from '../context';
import { changeDraft } from '../features/pages';
import { IconSelectField, type IconSelectOption } from '../features/fields';
import { withFeature } from '../features/registry';
import { errorMessage, requestErrorMessage, warningMessage } from '../i18n/errors';
import { type Message, translateMessage } from '../i18n/i18n';
import type { ModeConfirmation, ModePageProps } from './mode';

/** The display modes of a draft, from showing the least of the change to showing all of it. */
const PREVIEW_OPTIONS: readonly IconSelectOption<PreviewMode>[] = [
  { value: 'none', label: 'preview.none', tip: 'preview.noneTip', icon: 'previewNone' },
  { value: 'ghost', label: 'preview.ghost', tip: 'preview.ghostTip', icon: 'previewGhost' },
  { value: 'full', label: 'preview.full', tip: 'preview.fullTip', icon: 'previewFull' },
];

/** The code of the error with which the previewed feature failed, or none; it stays as the error of the page does. */
function draftFailure(draft: FeatureDraft): string | null {
  const answer = shownAnswer(draft.preview);
  return answer?.status === 'shown' && answer.feature?.status.type === 'failed'
    ? answer.feature.status.error.code
    : null;
}

/**
 * The error of the preview the page shows: the kernel refused it, or the previewed feature failed. It stays while the
 * next preview is pending, like the preview itself.
 */
function useDraftError(draft: FeatureDraft): Message | null {
  const nameLabel = useNameLabel();
  const locale = useUi((state) => state.locale);
  const answer = shownAnswer(draft.preview);
  if (answer?.status === 'refused') {
    return requestErrorMessage(locale, answer.error, nameLabel);
  }
  if (answer?.status === 'shown' && answer.feature?.status.type === 'failed') {
    return errorMessage(locale, answer.feature.status.error, nameLabel);
  }
  return null;
}

/**
 * The warnings of the previewed feature, which built: what the user is to know before applying it. They stay while the
 * next preview is pending, like the preview itself.
 */
function useDraftWarnings(draft: FeatureDraft): readonly Message[] {
  const nameLabel = useNameLabel();
  const locale = useUi((state) => state.locale);
  const answer = shownAnswer(draft.preview);
  const feature = answer?.status === 'shown' ? answer.feature : null;
  return feature?.warnings.map((warning) => warningMessage(locale, warning, nameLabel)) ?? [];
}

/** The page of the feature being edited, under a head with the commands that end the mode. */
export function FeaturePage({ confirmation }: ModePageProps) {
  const mode = useAppState((state) => state.mode);
  return mode.kind === 'editFeature' && confirmation !== null ? (
    <DraftPage draft={mode.draft} confirmation={confirmation} />
  ) : null;
}

/** The page of a draft. */
function DraftPage({ draft, confirmation }: { readonly draft: FeatureDraft; readonly confirmation: ModeConfirmation }) {
  const t = useTranslate();
  const nameText = useNameText();
  const context = useCommandContext();
  const { app } = context;
  const locale = useUi((state) => state.locale);
  const error = useDraftError(draft);
  const warnings = useDraftWarnings(draft);
  const ok = commandAction(context, confirmation.ok);
  const cancel = commandAction(context, confirmation.cancel);
  return withFeature(draft.spec, (module, spec) => (
    <PageKeys enter={() => ok.enabled && ok.run()} escape={cancel.run}>
      <PageHeader
        icon={module.icon}
        title={draft.target === null ? t(module.label) : nameText(draft.target)}
        ok={ok}
        cancel={cancel}
      />
      {module.previewModes && (
        <div className="pm-preview">
          <IconSelectField
            label="preview.label"
            value={draft.previewMode}
            options={PREVIEW_OPTIONS}
            change={(mode) => app.actions.setPreviewMode(mode)}
          />
        </div>
      )}
      {draft.preview.status === 'lost' && <ErrorBox message={translateMessage(locale, 'preview.lost')} />}
      {error && <ErrorBox message={error} />}
      {warnings.map((warning) => (
        <WarningBox key={JSON.stringify(warning)} message={warning} />
      ))}
      <module.Page
        spec={spec}
        awaiting={draft.awaiting}
        failure={draftFailure(draft)}
        change={(next, awaiting) => changeDraft(app, next, awaiting)}
      />
    </PageKeys>
  ));
}
