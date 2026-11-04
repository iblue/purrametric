// The feature tree: the part, its bodies (a folder that opens with its chevron), the base planes and the features in
// the order of regeneration, with the rollback bar between them. A feature shows its status (failed with the reason as
// tooltip, not computed, suppressed, behind the rollback bar, a hidden sketch or plane); a double click edits it, the
// context menu offers the feature commands. The context menu of a base plane offers the features placed on it (a
// sketch, a construction plane) and to look at it; that of a plane feature offers both, as its plane and as a feature. The rollback bar can be dragged to another place. Hovering a row
// emphasizes what it stands for in the 3D view; hovering an object anywhere lights up the rows of the features that
// made it and of the body it belongs to.
import type { BasePlane, NameId } from '@purrametric/protocol';
import { hoveredRows } from '@purrametric/store';
import { type PointerEvent, useMemo, useRef, useState } from 'react';

import { SEPARATOR } from '../commands/command';
import { FEATURE_MENU, PLANE_MENU } from '../commands/registry';
import { useAppState, useNameLabel, useNameText, useTranslate, useUi, useUiContext } from '../context';
import { FEATURES, openFeature, openPlacedOn, placementCommands } from '../features/registry';
import { pickIntoDraft } from '../features/pages';
import { errorText, warningText } from '../i18n/errors';
import { Icon, type IconName } from '../icons';

/** The base planes in the order the tree lists them. */
const BASE_PLANES: readonly BasePlane[] = ['Front', 'Top', 'Right'];

/** Indentation of a tree row per level, in CSS pixels. */
const INDENT = 16;

/** Indentation of the first level, in CSS pixels. */
const ROOT_INDENT = 8;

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
  readonly expanded?: boolean;
  readonly onClick?: (toggle: boolean) => void;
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
      <span className={`tree-toggle${expanded ? ' open' : ''}`}>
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
  const bodies = useAppState((state) => state.views.Main.bodies);
  const selection = useAppState((state) => state.selection);
  const mode = useAppState((state) => state.mode);
  const modeKind = mode.kind;
  const hover = useAppState((state) => state.hover);
  const hoverReference = useAppState((state) => state.hoverReference);
  const names = useAppState((state) => state.names);
  const views = useAppState((state) => state.views);
  const hoverPlane = useUi((state) => state.hoverPlane);
  const locale = useUi((state) => state.locale);
  const [bodiesOpen, setBodiesOpen] = useState(false);
  const [dropAt, setDropAt] = useState<number | null>(null);
  const tree = useRef<HTMLDivElement>(null);
  const rollbackDrag = useRef<RollbackDrag | null>(null);
  const features = part?.features ?? [];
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

  const basePlane = (plane: BasePlane) => {
    if (modeKind === 'editFeature') {
      pickIntoDraft(app, ui, { kind: 'basePlane', plane });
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
    if (!Number.isInteger(index) || index < 0 || index > features.length) {
      return;
    }
    const row = slot.querySelector('.tree-row');
    const bounds = row?.getBoundingClientRect();
    // The lower half of the last row also reaches the end, whose empty slot has no height away from the marker.
    const after = bounds !== undefined && event.clientY >= bounds.top + bounds.height / 2;
    drag.position = Math.min(features.length, index + (after ? 1 : 0));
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
      <Row icon="part" text={t('tree.part')} depth={0} className="tree-root" />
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
      {features.map((feature, index) => {
        const failed = feature.status.type === 'failed' ? errorText(locale, feature.status.error, nameText) : null;
        const warned = feature.warnings.map((warning) => warningText(locale, warning, nameText)).join('\n');
        const classes = [
          feature.suppressed ? 'suppressed' : '',
          feature.hidden ? 'hidden-feature' : '',
          index >= rollback || feature.status.type === 'notComputed' ? 'rolled' : '',
          failed ? 'has-error' : '',
        ].join(' ');
        return (
          <div key={feature.name} data-feature-index={index}>
            {index === barAt && bar(index)}
            <Row
              icon={FEATURES[feature.spec.type].icon}
              text={nameText(feature.name)}
              depth={1}
              className={classes}
              selected={selection.includes(feature.name)}
              {...hoverRow(feature.name)}
              error={failed}
              warning={warned}
              onClick={(toggle) => select(feature.name, toggle)}
              onDoubleClick={() => {
                if (modeKind === 'model') {
                  openFeature(app, ui, feature);
                }
              }}
              onMenu={(at) => {
                if (modeKind === 'model') {
                  app.actions.select([feature.name]);
                  // A plane feature is also its plane: its menu offers what a plane's does before the feature commands.
                  const target =
                    feature.spec.type === 'plane' ? ({ kind: 'plane', name: feature.name } as const) : null;
                  const placed = target === null ? [] : placementCommands(app.store.getState(), target);
                  const commands =
                    target === null ? FEATURE_MENU : [...placed, SEPARATOR, ...PLANE_MENU, SEPARATOR, ...FEATURE_MENU];
                  ui.setState({ menu: { at, commands, target } });
                }
              }}
            />
          </div>
        );
      })}
      <div data-feature-index={features.length}>{barAt >= features.length && bar(features.length)}</div>
    </div>
  );
}
