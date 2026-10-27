// The page of the feature settings while a feature is edited: the page of the feature's module under a head with its
// name, the error of the preview, and the commands that apply or drop the draft.
import type { FeatureDraft } from '@purrametric/store';
import { shownAnswer } from '@purrametric/store';

import { commandAction, ErrorBox, PageHeader } from '../components/PageHeader';
import { useCommandContext } from '../components/use-commands';
import { useAppState, useNameText, useTranslate, useUi } from '../context';
import { changeDraft } from '../features/pages';
import { withFeature } from '../features/registry';
import { errorText, requestErrorText } from '../i18n/errors';
import type { ModeConfirmation, ModePageProps } from './mode';

/**
 * The error of the preview the page shows: the kernel refused it, or the previewed feature failed. It stays while the
 * next preview is pending, like the preview itself.
 */
function useDraftError(draft: FeatureDraft): string | null {
  const nameText = useNameText();
  const locale = useUi((state) => state.locale);
  const answer = shownAnswer(draft.preview);
  if (answer?.status === 'refused') {
    return requestErrorText(locale, answer.error, nameText);
  }
  if (answer?.status === 'shown' && answer.feature?.status.type === 'failed') {
    return errorText(locale, answer.feature.status.error, nameText);
  }
  return null;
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
  const error = useDraftError(draft);
  return withFeature(draft.spec, (module, spec) => (
    <>
      <PageHeader
        icon={module.icon}
        title={draft.target === null ? t(module.label) : nameText(draft.target)}
        ok={commandAction(context, confirmation.ok)}
        cancel={commandAction(context, confirmation.cancel)}
      />
      {error && <ErrorBox text={error} />}
      <module.Page
        spec={spec}
        awaiting={draft.awaiting}
        change={(next, awaiting) => changeDraft(app, next, awaiting)}
      />
    </>
  ));
}
