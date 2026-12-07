// The feature tree: the part, its bodies (a folder that opens with its chevron), the base planes and the features in
// the order of regeneration, with the rollback bar between them. A sketch or construction plane that a feature consumes
// stands inside that feature, which opens with its chevron, as the kernel reports it (`consumedBy`): the sketch of an
// extrusion, the plane under the sketch that lies on it. A feature shows its status (failed with the reason as
// tooltip, not computed, suppressed, behind the rollback bar, a hidden sketch or plane); the 3D view marks the objects
// and the place of the reason while the row of a failed feature is hovered or selected. A double click edits a
// feature, the context menu offers the feature commands. The context menu of a base plane offers the features placed
// on it (a sketch, a construction plane) and to look at it; that of a plane feature offers both, as its plane and as a
// feature. The rollback bar can be dragged between the features at the top; dropped before one, it rolls back what
// that feature consumes too. Hovering a row emphasizes what it stands for in the 3D view; hovering an object anywhere
// lights up the rows of the features that made it and of the body it belongs to.
import type { BasePlane, FeatureView, NameId, Revived } from '@purrametric/protocol';
import { hoveredRows } from '@purrametric/store';
import { Fragment, type PointerEvent, type ReactNode, useMemo, useRef, useState } from 'react';

import { SEPARATOR } from '../commands/command';
import { featureMenu, PLANE_MENU } from '../commands/registry';
import { useAppState, useNameLabel, useNameText, useTranslate, useUi, useUiContext } from '../context';
import { FEATURES, openFeature, openPlacedOn, placementCommands } from '../features/registry';
import { pickIntoDraft } from '../features/pages';
import { framePlaneOf } from '../modes/sketch/sketch-model';
import { errorMessage, warningMessage } from '../i18n/errors';
import { messageText } from '../i18n/i18n';
import { Icon, type IconName } from '../icons';

/** The base planes in the order the tree lists them. */
const BASE_PLANES: readonly BasePlane[] = ['Front', 'Top', 'Right'];

/** Indentation of a tree row per level, in CSS pixels. */
const INDENT = 16;

/** Indentation of the first level, in CSS pixels. */
const ROOT_INDENT = 8;

/**
 * A feature in the tree with the sketches and planes it consumes, in the order of regeneration.
 *
 * Invariant: every child names this feature in `consumedBy` and lies before it (`index` below), as the kernel reports
 * them. Established by `featureTree`.
 */
interface TreeNode {
  readonly feature: Revived<FeatureView>;
  /** Its position in the list of features. */
  readonly index: number;
  readonly children: TreeNode[];
}

/**
 * The features as the tree nests them: every feature no feature consumes at the top, in the order of regeneration,
 * and every consumed one inside its consumer.
 *
 * # Preconditions
 * None; a consumer the list does not hold leaves the feature at the top.
 *
 * # Cost
 * O(features), a node and a map entry per feature.
 */
export function featureTree(features: readonly Revived<FeatureView>[]): TreeNode[] {
  const nodes = features.map((feature, index): TreeNode => ({ feature, index, children: [] }));
  const byName = new Map(nodes.map((node) => [node.feature.name, node]));
  const roots: TreeNode[] = [];
  for (const node of nodes) {
    const consumer = node.feature.consumedBy === null ? undefined : byName.get(node.feature.consumedBy);
    (consumer?.children ?? roots).push(node);
  }
  return roots;
}

/** The smallest position among the feature of `node` and everything it consumes, directly or not. */
function firstIndex(node: TreeNode): number {
  return node.children.reduce((first, child) => Math.min(first, firstIndex(child)), node.index);
}

/** Whether `node` consumes, directly or through a consumed feature, a feature whose name `lit` holds. */
function consumesLit(node: TreeNode, lit: ReadonlySet<NameId>): boolean {
  return node.children.some((child) => lit.has(child.feature.name) || consumesLit(child, lit));
}

interface RowProps {
  readonly icon: IconName;
  readonly text: string;
  readonly depth: number;
  readonly className?: string;
  readonly selected?: boolean;
  /** Whether the row stands for what is hovered, here or in the 3D view. */
  readonly hovered?: boolean;
  readonly error?: string | null;
  /** What the feature of the row says about its result, for a row that built; none without anything to say. */
  readonly warning?: string | null;
  /** Whether the row's children are shown, for a row that has children; none for a row without. */
  readonly expanded?: boolean | undefined;
  readonly onClick?: (toggle: boolean) => void;
  /** Opens or closes the children of a row that has them; without it a click on the chevron is a click on the row. */
  readonly onToggle?: (() => void) | undefined;
  readonly onDoubleClick?: () => void;
  readonly onMenu?: (at: { x: number; y: number }) => void;
  readonly onPointerEnter?: () => void;
  readonly onPointerLeave?: () => void;
}

function Row(props: RowProps) {
  const {
    icon,
    text,
    depth,
    className,
    selected,
    hovered,
    error,
    warning,
    expanded,
    onClick,
    onToggle,
    onDoubleClick,
    onMenu,
    ...hover
  } = props;
  return (
    <div
      className={`tree-row ${className ?? ''}${selected ? ' selected' : ''}${hovered ? ' hovered' : ''}`}
      style={{ paddingLeft: ROOT_INDENT + depth * INDENT }}
      role="treeitem"
      aria-selected={selected ?? false}
      aria-expanded={expanded}
      title={error ?? warning ?? text}
      onClick={(event) => onClick?.(event.ctrlKey || event.metaKey || event.shiftKey)}
      onDoubleClick={onDoubleClick}
      onContextMenu={(event) => {
        if (onMenu) {
          event.preventDefault();
          onMenu({ x: event.clientX, y: event.clientY });
        }
      }}
      {...hover}
    >
      <span
        className={`tree-toggle${expanded ? ' open' : ''}`}
        onClick={
          onToggle &&
          ((event) => {
            event.stopPropagation();
            onToggle();
          })
        }
        onDoubleClick={onToggle && ((event) => event.stopPropagation())}
      >
        {expanded !== undefined && <Icon name="chevron" />}
      </span>
      <span className="tree-icon">
        <Icon name={icon} />
      </span>
      <span className="tree-name">{text}</span>
      {error && (
        <span className="tree-err" aria-label={error}>
          <Icon name="error" />
        </span>
      )}
      {!error && warning && (
        <span className="tree-err" aria-label={warning}>
          <Icon name="warning" />
        </span>
      )}
    </div>
  );
}

/** The pointer dragging the rollback marker and its latest position, including moves not yet rendered by React. */
interface RollbackDrag {
  readonly pointerId: number;
  position: number;
}

/** The feature tree. */
export function FeatureTree() {
  const t = useTranslate();
  const nameText = useNameText();
  const nameLabel = useNameLabel();
  const { app, ui } = useUiContext();
  const part = useAppState((state) => state.part);
  const partName = useAppState((state) => state.document.name);
  const bodies = useAppState((state) => state.views.Main.bodies);
  const selection = useAppState((state) => state.selection);
  const mode = useAppState((state) => state.mode);
  const modeKind = mode.kind;
  const hover = useAppState((state) => state.hover);
  const hoverReference = useAppState((state) => state.hoverReference);
  const names = useAppState((state) => state.names);
  const views = useAppState((state) => state.views);
  const hoverPlane = useUi((state) => state.hoverPlane);
  const sketch = useAppState((state) => state.sketch);
  const locale = useUi((state) => state.locale);
  const [bodiesOpen, setBodiesOpen] = useState(false);
  // The features whose consumed sketches and planes are shown; closed by default, as consumed input is a detail.
  const [open, setOpen] = useState<ReadonlySet<NameId>>(new Set());
  const [dropAt, setDropAt] = useState<number | null>(null);
  const tree = useRef<HTMLDivElement>(null);
  const rollbackDrag = useRef<RollbackDrag | null>(null);
  const features = useMemo(() => part?.features ?? [], [part]);
  const roots = useMemo(() => featureTree(features), [features]);
  const rollback = part?.rollback ?? 0;
  const lit = useMemo(
    () => hoveredRows({ hover, hoverReference, views, part, mode, names }),
    [hover, hoverReference, views, part, mode, names],
  );
  const hoverRow = (name: NameId) => ({
    hovered: lit.has(name),
    onPointerEnter: () => app.actions.setHover(name),
    onPointerLeave: () => app.actions.setHover(null),
  });

  const select = (name: NameId, toggle: boolean) => {
    if (modeKind !== 'model') {
      return;
    }
    if (toggle) {
      app.actions.toggleSelected(name);
    } else {
      app.actions.select([name]);
    }
  };

  // In a 3D sketch a base plane is the plane of its frame, which the user selects to put points and lines on it.
  const framePlane = (plane: BasePlane) => (sketch === null ? null : framePlaneOf(sketch, plane));
  const basePlane = (plane: BasePlane) => {
    const inSketch = framePlane(plane);
    if (modeKind === 'editFeature') {
      pickIntoDraft(app, ui, { kind: 'basePlane', plane });
    } else if (modeKind === 'sketch' && inSketch !== null) {
      app.actions.toggleSelected(inSketch);
    }
  };

  // The bar moves between different parents as its preview follows the pointer. Capture on the tree, which stays
  // mounted throughout the drag: capturing on the bar loses the pointer when React replaces that bar after a move.
  const moveRollback = (event: PointerEvent<HTMLDivElement>) => {
    const drag = rollbackDrag.current;
    if (drag === null || drag.pointerId !== event.pointerId) {
      return;
    }
    const hit = document.elementFromPoint(event.clientX, event.clientY);
    const slot = hit?.closest<HTMLElement>('[data-feature-index]');
    if (!slot || !event.currentTarget.contains(slot)) {
      return;
    }
    const index = Number(slot.dataset['featureIndex']);
    const before = Number(slot.dataset['rollbackBefore']);
    const valid = (position: number) => Number.isInteger(position) && position >= 0 && position <= features.length;
    if (!valid(index) || !valid(before)) {
      return;
    }
    const row = slot.querySelector('.tree-row');
    const bounds = row?.getBoundingClientRect();
    // The lower half of the last row also reaches the end, whose empty slot has no height away from the marker.
    const after = bounds !== undefined && event.clientY >= bounds.top + bounds.height / 2;
    drag.position = after ? Math.min(features.length, index + 1) : before;
    setDropAt(drag.position);
  };

  const endRollback = (event: PointerEvent<HTMLDivElement>, apply: boolean) => {
    const drag = rollbackDrag.current;
    if (drag === null || drag.pointerId !== event.pointerId) {
      return;
    }
    rollbackDrag.current = null;
    setDropAt(null);
    if (event.currentTarget.hasPointerCapture(event.pointerId)) {
      event.currentTarget.releasePointerCapture(event.pointerId);
    }
    if (apply && modeKind === 'model' && drag.position !== rollback) {
      void app.actions.edit({ type: 'setRollback', position: drag.position });
    }
  };

  const bar = (position: number) => (
    <div
      key={`rollback-${position}`}
      className={`rollback${dropAt === null ? '' : ' dragging'}`}
      title={t('tree.rollbackTip')}
      role="separator"
      aria-label={t('tree.rollback')}
      onPointerDown={(event) => {
        const container = tree.current;
        if (modeKind !== 'model' || event.button !== 0 || rollbackDrag.current !== null || container === null) {
          return;
        }
        event.preventDefault();
        container.setPointerCapture(event.pointerId);
        rollbackDrag.current = { pointerId: event.pointerId, position };
        setDropAt(position);
      }}
    />
  );

  const toggle = (name: NameId) => {
    const next = new Set(open);
    if (!next.delete(name)) {
      next.add(name);
    }
    setOpen(next);
  };

  /** The row of the feature of `node` at `depth` and, if it is open, the rows of what it consumes below it. */
  const featureRows = (node: TreeNode, depth: number): ReactNode => {
    const { feature, index } = node;
    // The tip of a row is plain text: it names the objects by their labels. Which objects they are shows in the view
    // while the row is hovered or selected.
    const failed =
      feature.status.type === 'failed' ? messageText(errorMessage(locale, feature.status.error, nameLabel)) : null;
    const warned = feature.warnings
      .map((warning) => messageText(warningMessage(locale, warning, nameLabel)))
      .join('\n');
    const classes = [
      feature.suppressed ? 'suppressed' : '',
      feature.hidden ? 'hidden-feature' : '',
      index >= rollback || feature.status.type === 'notComputed' ? 'rolled' : '',
      failed ? 'has-error' : '',
    ].join(' ');
    const parent = node.children.length > 0;
    const expanded = parent ? open.has(feature.name) : undefined;
    const rowHover = hoverRow(feature.name);
    // A closed feature stands for what it consumes: hovering one of them lights the feature too.
    const hovered = rowHover.hovered || (expanded === false && consumesLit(node, lit));
    return (
      <Fragment key={feature.name}>
        <Row
          icon={FEATURES[feature.spec.type].icon}
          text={nameText(feature.name)}
          depth={depth}
          className={classes}
          selected={selection.includes(feature.name)}
          {...rowHover}
          hovered={hovered}
          error={failed}
          warning={warned}
          expanded={expanded}
          onClick={(multiple) => {
            if (modeKind === 'editFeature' && feature.spec.type === 'plane') {
              // A plane feature is also its plane: with a page open, its row is picked like the plane in the view.
              pickIntoDraft(app, ui, { kind: 'plane', name: feature.name });
            } else if (modeKind !== 'editFeature' || !pickIntoDraft(app, ui, { kind: 'feature', name: feature.name })) {
              // With a page open, a field that takes features (e.g. those a pattern copies) takes the row first.
              select(feature.name, multiple);
            }
          }}
          onToggle={parent ? () => toggle(feature.name) : undefined}
          onDoubleClick={() => {
            if (modeKind === 'model') {
              openFeature(app, ui, feature);
            }
          }}
          onMenu={(at) => {
            if (modeKind === 'model') {
              app.actions.select([feature.name]);
              // A plane feature is also its plane: its menu offers what a plane's does before the feature commands.
              const target = feature.spec.type === 'plane' ? ({ kind: 'plane', name: feature.name } as const) : null;
              const placed = target === null ? [] : placementCommands(app.store.getState(), target);
              const own = featureMenu(feature.spec.type);
              const commands = target === null ? own : [...placed, SEPARATOR, ...PLANE_MENU, SEPARATOR, ...own];
              ui.setState({ menu: { at, commands, target } });
            }
          }}
        />
        {expanded && node.children.map((child) => featureRows(child, depth + 1))}
      </Fragment>
    );
  };

  const barAt = dropAt ?? rollback;
  return (
    <div
      ref={tree}
      className="tree"
      role="tree"
      aria-label={t('left.tree')}
      onPointerMove={moveRollback}
      onPointerUp={(event) => endRollback(event, true)}
      onPointerCancel={(event) => endRollback(event, false)}
      onLostPointerCapture={(event) => endRollback(event, false)}
    >
      <Row icon="part" text={partName ?? t('document.unnamed')} depth={0} className="tree-root" />
      {bodies.length > 0 && (
        <>
          <Row
            icon="folder"
            text={t('tree.bodies', { count: bodies.length })}
            depth={1}
            className="tree-folder"
            expanded={bodiesOpen}
            hovered={bodies.some((body) => lit.has(body.name))}
            onClick={() => setBodiesOpen(!bodiesOpen)}
          />
          {bodiesOpen &&
            bodies.map((body) => (
              <Row
                key={body.name}
                icon={body.solid ? 'solidBody' : 'sheetBody'}
                text={nameLabel(body.name)}
                depth={2}
                selected={selection.includes(body.name)}
                {...hoverRow(body.name)}
              />
            ))}
        </>
      )}
      {BASE_PLANES.map((plane) => (
        <Row
          key={plane}
          icon="plane"
          text={t(`plane.${plane}`)}
          depth={1}
          hovered={hoverPlane === plane}
          selected={selection.some((name) => name === framePlane(plane))}
          onClick={() => basePlane(plane)}
          onPointerEnter={() => ui.setState({ hoverPlane: plane })}
          onPointerLeave={() => ui.setState({ hoverPlane: null })}
          onDoubleClick={() => {
            if (modeKind === 'model') {
              openPlacedOn(app, ui, { kind: 'basePlane', plane });
            }
          }}
          onMenu={(at) => {
            if (modeKind === 'model') {
              const target = { kind: 'basePlane', plane } as const;
              const placed = placementCommands(app.store.getState(), target);
              const commands = placed.length > 0 ? [...placed, SEPARATOR, ...PLANE_MENU] : PLANE_MENU;
              ui.setState({ menu: { at, commands, target } });
            }
          }}
        />
      ))}
      {roots.map((node, slot) => {
        // The bar stands before the first feature at the top whose position is not before the marker; the consumed
        // features inside show by their own positions whether they are computed. Dropped before a feature at the top,
        // it rolls back what that feature consumes too, as far as the features at the top above it stay computed.
        const previous = roots[slot - 1]?.index ?? -1;
        const before = Math.max(firstIndex(node), previous + 1);
        return (
          <div key={node.feature.name} data-feature-index={node.index} data-rollback-before={before}>
            {barAt > previous && barAt <= node.index && bar(barAt)}
            {featureRows(node, 1)}
          </div>
        );
      })}
      <div data-feature-index={features.length} data-rollback-before={features.length}>
        {barAt >= features.length && bar(barAt)}
      </div>
    </div>
  );
}
