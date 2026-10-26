// The feature tree: the part, its bodies, the base planes and the features in the order of regeneration, with the
// rollback bar between them. A feature shows its status (failed with the reason as tooltip, not computed, suppressed,
// behind the rollback bar, a hidden sketch); a double click edits it, the context menu offers the feature commands. The rollback bar
// can be dragged to another place.
import type { BasePlane, NameId } from '@purrametric/protocol';
import { useState } from 'react';

import { FEATURE_MENU } from '../commands/registry';
import { useAppState, useNameText, useTranslate, useUi, useUiContext } from '../context';
import { FEATURES } from '../features/registry';
import { openFeaturePage, pickIntoDraft } from '../features/pages';
import { errorText } from '../i18n/errors';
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
  readonly error?: string | null;
  readonly onClick?: (toggle: boolean) => void;
  readonly onDoubleClick?: () => void;
  readonly onMenu?: (at: { x: number; y: number }) => void;
  readonly onPointerEnter?: () => void;
  readonly onPointerLeave?: () => void;
}

function Row({ icon, text, depth, className, selected, error, onClick, onDoubleClick, onMenu, ...hover }: RowProps) {
  return (
    <div
      className={`tree-row ${className ?? ''}${selected ? ' selected' : ''}`}
      style={{ paddingLeft: ROOT_INDENT + depth * INDENT }}
      role="treeitem"
      aria-selected={selected ?? false}
      title={error ?? text}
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
      <span className="tree-toggle" />
      <span className="tree-icon">
        <Icon name={icon} />
      </span>
      <span className="tree-name">{text}</span>
      {error && (
        <span className="tree-err" aria-label={error}>
          <Icon name="error" />
        </span>
      )}
    </div>
  );
}

/** The feature tree. */
export function FeatureTree() {
  const t = useTranslate();
  const nameText = useNameText();
  const { app, ui } = useUiContext();
  const part = useAppState((state) => state.part);
  const bodies = useAppState((state) => state.views.Main.bodies);
  const selection = useAppState((state) => state.selection);
  const modeKind = useAppState((state) => state.mode.kind);
  const locale = useUi((state) => state.locale);
  const [bodiesOpen, setBodiesOpen] = useState(false);
  const [dropAt, setDropAt] = useState<number | null>(null);
  const features = part?.features ?? [];
  const rollback = part?.rollback ?? 0;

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
      pickIntoDraft(app, ui, { kind: 'basePlane', plane, point: [0, 0, 0] });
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
        if (modeKind === 'model') {
          event.currentTarget.setPointerCapture(event.pointerId);
          setDropAt(position);
        }
      }}
      onPointerMove={(event) => {
        if (dropAt === null) {
          return;
        }
        const row = document.elementFromPoint(event.clientX, event.clientY)?.closest('[data-feature-index]');
        const index = row instanceof HTMLElement ? Number(row.dataset['featureIndex']) : null;
        if (index !== null && Number.isInteger(index)) {
          setDropAt(index);
        }
      }}
      onPointerUp={() => {
        if (dropAt !== null && dropAt !== rollback) {
          void app.actions.edit({ type: 'setRollback', position: dropAt });
        }
        setDropAt(null);
      }}
    />
  );

  const barAt = dropAt ?? rollback;
  return (
    <div className="tree" role="tree" aria-label={t('left.tree')}>
      <Row icon="part" text={t('tree.part')} depth={0} className="tree-root" />
      {bodies.length > 0 && (
        <>
          <Row
            icon="folder"
            text={t('tree.bodies', { count: bodies.length })}
            depth={1}
            className="tree-folder"
            onClick={() => setBodiesOpen(!bodiesOpen)}
          />
          {bodiesOpen &&
            bodies.map((body) => (
              <Row
                key={body.name}
                icon={body.solid ? 'solidBody' : 'sheetBody'}
                text={nameText(body.name)}
                depth={2}
                selected={selection.includes(body.name)}
                onPointerEnter={() => app.actions.setHover(body.name)}
                onPointerLeave={() => app.actions.setHover(null)}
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
          onClick={() => basePlane(plane)}
          onPointerEnter={() => ui.setState({ hoverPlane: plane })}
          onPointerLeave={() => ui.setState({ hoverPlane: null })}
          onDoubleClick={() => {
            if (modeKind === 'model') {
              openFeaturePage(app, ui, { type: 'sketch', placement: { type: 'base', plane }, flip: false }, null);
            }
          }}
        />
      ))}
      {features.map((feature, index) => {
        const failed = feature.status.type === 'failed' ? errorText(locale, feature.status.error, nameText) : null;
        const classes = [
          feature.suppressed ? 'suppressed' : '',
          feature.hidden ? 'hidden-sketch' : '',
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
              error={failed}
              onClick={(toggle) => select(feature.name, toggle)}
              onDoubleClick={() => {
                if (modeKind !== 'model') {
                  return;
                }
                if (feature.spec.type === 'sketch') {
                  ui.setState({ sketchTool: 'select' });
                  void app.actions.openSketch(feature.name);
                } else {
                  openFeaturePage(app, ui, feature.spec, feature.name);
                }
              }}
              onMenu={(at) => {
                if (modeKind === 'model') {
                  app.actions.select([feature.name]);
                  ui.setState({ menu: { at, commands: FEATURE_MENU } });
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
