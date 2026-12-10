// The tree of an assembly: the assembly, its base planes, its components as `Label<k>` with their state (fixed, placed
// freely with the degrees of freedom its mates leave, over-defined, suppressed, hidden, a part that does not build, a
// library part the library holds another version of), the components of a nested assembly and the mates of a component
// under it, the component patterns and mirrors with the occurrences they make, the folder of the mates with their
// states, and the exploded views with their steps. A click selects a member of the root or a mate (or, with a page
// open, puts it into the page), the context menu offers the commands of a component, a mate, a pattern, a mirror or an
// exploded view, a double click on a mate opens its page, on an exploded view shows it or the assembly as it is placed.
import type { AssemblyView, BasePlane, MateView, NameId, OccurrenceView, Revived } from '@purrametric/protocol';
import { type App, contentHash, definitionOf, rootComponent, samePath } from '@purrametric/store';
import { Fragment, type ReactNode, useEffect, useMemo, useState } from 'react';

import { DOCUMENT_TEXTS } from '../commands/part-document';
import { TreeRow } from '../components/TreeRow';
import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { errorMessage } from '../i18n/errors';
import { messageText } from '../i18n/i18n';
import { ASSEMBLY_OBJECT_MENU, COMPONENT_MENU, MATE_MENU, openObjectPage } from './commands';
import { MATE_KIND_ICONS, occurrenceText, stateMarker } from './labels';
import { mateDraft, mateReferences } from './mate-draft';
import { basePlaneInto, fieldAfterPick, memberInto } from './pages';
import { mateComponents } from './shown';

/** The base planes in the order the tree lists them. */
const BASE_PLANES: readonly BasePlane[] = ['Front', 'Top', 'Right'];

/**
 * The occurrences one level below `path` (the root for an empty path): the components of the definition placed there.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(occurrences · path length).
 */
export function childOccurrences(
  view: Revived<AssemblyView>,
  path: readonly NameId[],
): readonly Revived<OccurrenceView>[] {
  return view.occurrences.filter(
    (occurrence) => occurrence.path.length === path.length + 1 && samePath(occurrence.path.slice(0, path.length), path),
  );
}

/**
 * The hash of the content the library holds now under each name a definition of the assembly was inserted from; a name
 * the library no longer holds has none. Read again whenever the library sources of the definitions change.
 */
function useLibraryHashes(app: App, view: Revived<AssemblyView>): ReadonlyMap<string, string> {
  const libraries = useMemo(
    () =>
      [
        ...new Set(
          view.definitions.flatMap((definition) => (definition.source === null ? [] : [definition.source.library])),
        ),
      ]
        .toSorted()
        .join('\n'),
    [view],
  );
  const [hashes, setHashes] = useState<ReadonlyMap<string, string>>(new Map());
  useEffect(() => {
    let current = true;
    const names = libraries === '' ? [] : libraries.split('\n');
    void libraryHashes(app, names).then((read) => {
      if (current) {
        setHashes(read);
      }
    });
    return () => {
      current = false;
    };
  }, [app, libraries]);
  return hashes;
}

/** The hash of what the library holds under each of `names` it holds. */
async function libraryHashes(app: App, names: readonly string[]): Promise<ReadonlyMap<string, string>> {
  const held = new Set((await app.actions.listStored())?.map((entry) => entry.name) ?? []);
  const read = await Promise.all(
    names.filter((name) => held.has(name)).map(async (name) => [name, await app.actions.loadStored(name)] as const),
  );
  const hashes = new Map<string, string>();
  for (const [name, content] of read) {
    if (content !== null) {
      hashes.set(name, contentHash(content));
    }
  }
  return hashes;
}

/** The tree of the assembly that is the model. */
export function AssemblyTree({ view }: { readonly view: Revived<AssemblyView> }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { app, ui } = useUiContext();
  const documentName = useAppState((state) => state.document.name);
  const selection = useAppState((state) => state.selection);
  const hover = useAppState((state) => state.hover);
  const mode = useAppState((state) => state.mode);
  const hoverPlane = useUi((state) => state.hoverPlane);
  const activeField = useUi((state) => state.activeField);
  const locale = useUi((state) => state.locale);
  const hashes = useLibraryHashes(app, view);
  // The rows whose children are shown: nested assemblies, patterns, mirrors and exploded views, by their path or name.
  const [open, setOpen] = useState<ReadonlySet<string>>(new Set());
  const toggle = (key: string) => {
    const next = new Set(open);
    if (!next.delete(key)) {
      next.add(key);
    }
    setOpen(next);
  };

  /** Selects a member of the root, or puts it into the open page. */
  const pick = (member: NameId, multiple: boolean) => {
    if (mode.kind === 'assembly') {
      const next = memberInto(mode.page, activeField, member, view);
      if (next !== null) {
        app.actions.setAssemblyPage(next);
        ui.setState({ activeField: fieldAfterPick(next, activeField) });
      }
    } else if (multiple) {
      app.actions.toggleSelected(member);
    } else {
      app.actions.select([member]);
    }
  };

  /** Opens `commands` at `at` on `name`, selected unless the selection holds it already. */
  const menu = (name: NameId, commands: readonly string[], at: { x: number; y: number }) => {
    if (mode.kind !== 'model') {
      return;
    }
    if (!app.store.getState().selection.includes(name)) {
      app.actions.select([name]);
    }
    ui.setState({ menu: { at, commands, target: null, occurrence: null } });
  };

  const hoverRow = (name: NameId) => ({
    hovered: hover === name,
    onPointerEnter: () => app.actions.setHover(name),
    onPointerLeave: () => app.actions.setHover(null),
  });

  /** The row of an occurrence and, if it is open, those of the occurrences inside it. */
  const occurrenceRows = (occurrence: Revived<OccurrenceView>, depth: number): ReactNode => {
    const member = rootComponent(occurrence);
    const definition = definitionOf(view, occurrence.definition);
    const children = childOccurrences(view, occurrence.path);
    const key = occurrence.path.join('/');
    const top = occurrence.path.length === 1 && occurrence.origin.type === 'component';
    const mates = top
      ? view.mates.filter((mate) => mateComponents(mateReferences(mateDraft(mate.spec))).includes(member))
      : [];
    const expanded = children.length > 0 || mates.length > 0 ? open.has(key) : undefined;
    const marker = stateMarker(occurrence, locale);
    const failure = definition?.failure ?? null;
    const outdated =
      definition?.source != null &&
      hashes.has(definition.source.library) &&
      hashes.get(definition.source.library) !== definition.source.hash;
    const classes = [occurrence.suppressed ? 'suppressed' : '', occurrence.hidden ? 'hidden-feature' : ''].join(' ');
    return (
      <Fragment key={key}>
        <TreeRow
          icon={definition?.kind.type === 'assembly' ? 'assembly' : 'part'}
          text={occurrenceText(view, occurrence, t)}
          tag={marker === null ? null : { text: t(marker.text), tip: marker.tip }}
          depth={depth}
          className={classes}
          selected={occurrence.path.length === 1 && selection.includes(member)}
          {...hoverRow(member)}
          error={failure === null ? null : messageText(errorMessage(locale, failure.error, nameLabel))}
          warning={outdated ? t('asm.outdatedTip') : null}
          expanded={expanded}
          onToggle={expanded === undefined ? undefined : () => toggle(key)}
          onClick={(multiple) => pick(member, multiple)}
          onMenu={(at) => menu(member, COMPONENT_MENU, at)}
        />
        {expanded && children.map((child) => occurrenceRows(child, depth + 1))}
        {expanded && mates.map((mate) => mateRow(mate, depth + 1, `${key}/${mate.name}`))}
      </Fragment>
    );
  };

  /** The row of a mate, in the folder Mates or under a component it relates. */
  const mateRow = (mate: Revived<MateView>, depth: number, key: string): ReactNode => (
    <TreeRow
      key={key}
      icon={MATE_KIND_ICONS[mate.spec.kind.type]}
      text={nameLabel(mate.name)}
      depth={depth}
      className={mate.suppressed ? 'suppressed' : ''}
      selected={selection.includes(mate.name)}
      {...hoverRow(mate.name)}
      tag={mate.status === 'redundant' ? { text: t('mate.state.redundant'), tip: t('mate.state.redundantTip') } : null}
      error={mate.error === null ? null : messageText(errorMessage(locale, mate.error, nameLabel))}
      onClick={(multiple) => (multiple ? app.actions.toggleSelected(mate.name) : app.actions.select([mate.name]))}
      onDoubleClick={() => {
        if (mode.kind === 'model') {
          openObjectPage(app, ui, view, mate.name);
        }
      }}
      onMenu={(at) => menu(mate.name, MATE_MENU, at)}
    />
  );

  /** The row of a pattern or a mirror and, if it is open, the occurrences it makes. */
  const makerRows = (
    name: NameId,
    icon: 'componentLinearPattern' | 'componentCircularPattern' | 'mirrorComponents',
    made: readonly Revived<OccurrenceView>[],
  ): ReactNode => {
    const key = String(name);
    const expanded = made.length > 0 ? open.has(key) : undefined;
    return (
      <Fragment key={key}>
        <TreeRow
          icon={icon}
          text={nameLabel(name)}
          depth={1}
          selected={selection.includes(name)}
          {...hoverRow(name)}
          expanded={expanded}
          onToggle={expanded === undefined ? undefined : () => toggle(key)}
          onClick={(multiple) => (multiple ? app.actions.toggleSelected(name) : app.actions.select([name]))}
          onDoubleClick={() => {
            if (mode.kind === 'model') {
              openObjectPage(app, ui, view, name);
            }
          }}
          onMenu={(at) => menu(name, ASSEMBLY_OBJECT_MENU, at)}
        />
        {expanded && made.map((occurrence) => occurrenceRows(occurrence, 2))}
      </Fragment>
    );
  };

  const top = childOccurrences(view, []);
  const components = top.filter((occurrence) => occurrence.origin.type === 'component');
  const explodesOpen = open.has('explodes');
  const matesOpen = open.has('mates');
  return (
    <div className="tree" role="tree" aria-label={t('left.assemblyTree')}>
      <TreeRow
        icon="assembly"
        text={documentName ?? definitionOf(view, view.root)?.label ?? t(DOCUMENT_TEXTS.assembly.unnamed)}
        depth={0}
        className="tree-root"
      />
      {BASE_PLANES.map((plane) => (
        <TreeRow
          key={plane}
          icon="plane"
          text={t(`plane.${plane}`)}
          depth={1}
          hovered={hoverPlane === plane}
          onClick={() => {
            const next = mode.kind === 'assembly' ? basePlaneInto(mode.page, activeField, plane) : null;
            if (next !== null) {
              app.actions.setAssemblyPage(next);
              ui.setState({ activeField: fieldAfterPick(next, activeField) });
            }
          }}
          onPointerEnter={() => ui.setState({ hoverPlane: plane })}
          onPointerLeave={() => ui.setState({ hoverPlane: null })}
        />
      ))}
      {components.map((occurrence) => occurrenceRows(occurrence, 1))}
      {view.patterns.map((pattern) =>
        makerRows(
          pattern.name,
          pattern.spec.layout.type === 'linear' ? 'componentLinearPattern' : 'componentCircularPattern',
          top.filter(({ origin }) => origin.type === 'patternInstance' && origin.pattern === pattern.name),
        ),
      )}
      {view.mirrors.map((mirror) =>
        makerRows(
          mirror.name,
          'mirrorComponents',
          top.filter(({ origin }) => origin.type === 'mirrored' && origin.mirror === mirror.name),
        ),
      )}
      {view.mates.length > 0 && (
        <TreeRow
          icon="folder"
          text={t('tree.mates')}
          depth={1}
          className="tree-folder"
          expanded={matesOpen}
          onClick={() => toggle('mates')}
        />
      )}
      {matesOpen && view.mates.map((mate) => mateRow(mate, 2, `mates/${mate.name}`))}
      {view.explodes.length > 0 && (
        <TreeRow
          icon="folder"
          text={t('tree.explodedViews')}
          depth={1}
          className="tree-folder"
          expanded={explodesOpen}
          onClick={() => toggle('explodes')}
        />
      )}
      {explodesOpen &&
        view.explodes.map((explode) => {
          const key = `explode-${explode.name}`;
          const expanded = explode.steps.length > 0 ? open.has(key) : undefined;
          return (
            <Fragment key={key}>
              <TreeRow
                icon="explodedView"
                text={nameLabel(explode.name)}
                depth={2}
                className={view.exploded === explode.name ? 'shown-view' : ''}
                selected={selection.includes(explode.name)}
                expanded={expanded}
                onToggle={expanded === undefined ? undefined : () => toggle(key)}
                onClick={() => app.actions.select([explode.name])}
                onDoubleClick={() =>
                  void app.actions.assemblyRequest({
                    type: 'showExploded',
                    view: view.exploded === explode.name ? null : explode.name,
                    quality: null,
                  })
                }
                onMenu={(at) => menu(explode.name, ASSEMBLY_OBJECT_MENU, at)}
              />
              {expanded &&
                explode.steps.map((step) => (
                  <TreeRow
                    key={step.name}
                    icon="moveComponent"
                    text={nameLabel(step.name)}
                    depth={3}
                    selected={selection.includes(step.name)}
                    onClick={() => app.actions.select([step.name])}
                    onMenu={(at) => menu(step.name, ['deleteAssemblySelection'], at)}
                  />
                ))}
            </Fragment>
          );
        })}
    </div>
  );
}
