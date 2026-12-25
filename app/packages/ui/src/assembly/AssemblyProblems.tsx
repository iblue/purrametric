// What of the assembly the kernel could not place, show or bring up to date, above the tree of the document: that of
// the assembly, and that of the part while one is edited in context, where an update of what the part took is asked
// for.
import { ErrorBox } from '../components/PageHeader';
import { useAppState, useNameLabel, useUi } from '../context';
import { errorMessage } from '../i18n/errors';

/** The problems of the open assembly, each as an alert, as long as they hold; nothing for a part. */
export function AssemblyProblems() {
  const problems = useAppState((state) => state.assembly?.view.problems);
  const nameLabel = useNameLabel();
  const locale = useUi((state) => state.locale);
  return problems?.map((problem) => (
    <ErrorBox key={JSON.stringify(problem)} message={errorMessage(locale, problem, nameLabel)} />
  ));
}
