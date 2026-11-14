// Appearance: the look of the part, of features (their faces) or of faces, chosen from the library of the viewer
// (prints, metals, machined metals, plastics, glass, others) with the settings the look takes. The 3D view previews
// the look on the target while it is edited, without the kernel; Apply stores it in the part (one step of the undo),
// Clear removes the target's own look, Reset all every look of the part. A look is optics only.
import type { BuildDirection, NameId } from '@purrametric/protocol';
import { makersOf, viewObjects } from '@purrametric/store';
import {
  cssHexColor,
  DEFAULT_SHEET_LOOK,
  DEFAULT_SOLID_LOOK,
  isLookId,
  linearOfPacked,
  type Look,
  type LookAxis,
  type LookAxisKind,
  type LookGroup,
  type LookId,
  LOOK_GROUPS,
  LOOK_IDS,
  lookColor,
  lookProperties,
  MIN_LAYER_HEIGHT,
  MIN_TOOL_DIAMETER,
  parseCssHexColor,
  plainLook,
  SCALE_RANGE,
  switchLook,
  type Viewer,
} from '@purrametric/viewer/api';
import { useEffect, useMemo, useRef, useState } from 'react';

import { useAppState, useTranslate, useUi, useUiContext } from '../../context';
import { ChoiceField, CountField, FactorField, MeasureField, Section } from '../../features/fields';
import type { MessageKey } from '../../i18n/i18n';
import { EvaluateFrame, SegmentedField, SelectHint } from './EvaluateFrame';
import { LightingSettings } from '../LightingSettings';

/** What a look is applied to. */
type TargetKind = 'part' | 'features' | 'faces';

/** The size of a swatch of the library, in CSS pixels. */
const SWATCH_PX = 44;

/** Percent per share, for the roughness. */
const PERCENT = 100;

/** The roughness as a range of percent. */
const ROUGHNESS_PERCENT = { min: 0, max: 100 } as const;

/** The labels of the groups of the library. */
const GROUP_LABELS: Readonly<Record<LookGroup, MessageKey>> = {
  print: 'appearance.group.print',
  metal: 'appearance.group.metal',
  machined: 'appearance.group.machined',
  plastic: 'appearance.group.plastic',
  glass: 'appearance.group.glass',
  other: 'appearance.group.other',
};

/** The labels of the axis of a look, by what it means. */
const AXIS_LABELS: Readonly<Record<LookAxisKind, MessageKey>> = {
  brush: 'appearance.axis.brush',
  tool: 'appearance.axis.tool',
  turn: 'appearance.axis.turn',
  grain: 'appearance.axis.grain',
  veins: 'appearance.axis.veins',
};

/** The build directions, as the list offers them. */
const BUILD_DIRECTIONS: readonly BuildDirection[] = ['plusX', 'minusX', 'plusY', 'minusY', 'plusZ', 'minusZ'];

/** The axes, as the list offers them. */
const AXES: readonly LookAxis[] = ['x', 'y', 'z'];

/**
 * The looks of the library as their swatches show them, each with the library's settings: one object per look for the
 * life of the page, so that a swatch is asked for once, not at every render of the panel.
 */
const SWATCH_LOOKS: ReadonlyMap<LookId, Look> = new Map(LOOK_IDS.map((id) => [id, plainLook(id)]));

/** The time a setting rests before it is stored in the part, in ms: a drag of a slider is one step of the undo. */
const COMMIT_DELAY_MS = 400;

/** The swatch of a look: rendered by the viewer once its shading is compiled, a dot of its colour until then. */
function Swatch({
  viewer,
  look,
  label,
}: {
  readonly viewer: Viewer | null;
  readonly look: Look;
  readonly label: string;
}) {
  const [image, setImage] = useState<string | null>(null);
  useEffect(() => {
    let live = true;
    void viewer?.lookSwatch(look, SWATCH_PX).then((url) => {
      if (live) {
        setImage(url);
      }
    });
    return () => {
      live = false;
    };
  }, [viewer, look]);
  return image === null ? (
    <span
      className="appearance-dot"
      role="img"
      aria-label={label}
      style={{ background: cssHexColor(lookColor(look)) }}
    />
  ) : (
    <img className="appearance-swatch" src={image} alt={label} width={SWATCH_PX} height={SWATCH_PX} />
  );
}

/** The faces a look of the target shows on, for the preview: all, those the features made, or those selected. */
function targetFaces(
  kind: TargetKind,
  targets: readonly NameId[],
  faces: readonly NameId[],
  makers: (face: NameId) => ReadonlySet<NameId>,
): readonly NameId[] {
  switch (kind) {
    case 'part':
      return faces;
    case 'features':
      return faces.filter((face) => targets.some((feature) => makers(face).has(feature)));
    case 'faces':
      return targets;
  }
}

/** The settings of the chosen look that it takes: colour, print, axis, cutter, texture size and roughness. */
function LookSettings({ look, change }: { readonly look: Look; readonly change: (look: Look) => void }) {
  const t = useTranslate();
  const id: LookId = LOOK_IDS.find((candidate) => candidate === look.material) ?? 'paint';
  const properties = lookProperties(id);
  const color = cssHexColor(lookColor(look));
  return (
    <>
      {properties.tints !== null && (
        <div className="pm-row">
          <span className="pm-label">{t('appearance.color')}</span>
          <span className="pm-field appearance-tints">
            {properties.tints.map((tint) => (
              <button
                key={tint}
                type="button"
                className={`appearance-tint${lookColor(look) === tint ? ' active' : ''}`}
                style={{ background: cssHexColor(tint) }}
                aria-label={cssHexColor(tint)}
                onClick={() => change({ ...look, color: linearOfPacked(tint) })}
              />
            ))}
            <input
              type="color"
              aria-label={t('appearance.customColor')}
              value={color}
              onChange={(event) => {
                const packed = parseCssHexColor(event.target.value);
                if (packed !== null) {
                  change({ ...look, color: linearOfPacked(packed) });
                }
              }}
            />
          </span>
        </div>
      )}
      {properties.layer !== null && (
        <>
          <MeasureField
            label="appearance.layer"
            unit="length"
            value={look.layer ?? properties.layer}
            change={(layer) => change({ ...look, layer: Math.max(layer, MIN_LAYER_HEIGHT) })}
          />
          <ChoiceField
            label="appearance.buildDirection"
            value={look.buildDirection ?? 'plusY'}
            options={BUILD_DIRECTIONS.map((direction) => ({
              value: direction,
              label: `appearance.build.${direction}`,
            }))}
            change={(buildDirection) => change({ ...look, buildDirection })}
          />
        </>
      )}
      {properties.axis !== null && (
        <ChoiceField
          label={AXIS_LABELS[properties.axis.kind]}
          value={look.axis ?? properties.axis.default}
          options={AXES.map((axis) => ({ value: axis, label: `axis.${axis}` }))}
          change={(axis) => change({ ...look, axis })}
        />
      )}
      {properties.toolDiameter !== null && (
        <MeasureField
          label="appearance.toolDiameter"
          unit="length"
          value={look.toolDiameter ?? properties.toolDiameter}
          change={(toolDiameter) => change({ ...look, toolDiameter: Math.max(toolDiameter, MIN_TOOL_DIAMETER) })}
        />
      )}
      {properties.scale !== null && (
        <FactorField
          label={properties.scale.label === 'flakeSize' ? 'appearance.flakeSize' : 'appearance.textureSize'}
          value={(look.scale ?? properties.scale.size) / properties.scale.size}
          min={1 / SCALE_RANGE}
          max={SCALE_RANGE}
          change={(factor) => change({ ...look, scale: factor * (properties.scale?.size ?? 1) })}
        />
      )}
      <CountField
        label="appearance.roughness"
        value={Math.round((look.roughness ?? properties.roughness) * PERCENT)}
        min={ROUGHNESS_PERCENT.min}
        max={ROUGHNESS_PERCENT.max}
        change={(percent) => change({ ...look, roughness: percent / PERCENT })}
      />
    </>
  );
}

/**
 * A commit of a value that may wait until the value rests: `later` commits after `delay` ms without a newer value,
 * `now` at once (dropping one that waits); a value still waiting when the component goes is committed then.
 */
function useRestingCommit<T>(commit: (value: T) => void, delay: number) {
  const latest = useRef(commit);
  useEffect(() => {
    latest.current = commit;
  });
  const waiting = useRef<{ readonly value: T; readonly timer: ReturnType<typeof setTimeout> } | null>(null);
  const drop = () => {
    if (waiting.current !== null) {
      clearTimeout(waiting.current.timer);
      waiting.current = null;
    }
  };
  useEffect(
    () => () => {
      const left = waiting.current;
      if (left !== null) {
        clearTimeout(left.timer);
        latest.current(left.value);
      }
    },
    [],
  );
  return {
    now(value: T) {
      drop();
      latest.current(value);
    },
    later(value: T) {
      drop();
      waiting.current = {
        value,
        timer: setTimeout(() => {
          waiting.current = null;
          latest.current(value);
        }, delay),
      };
    },
  };
}

/** The panel of the appearance. */
export function AppearancePanel() {
  const t = useTranslate();
  const { app } = useUiContext();
  const viewer = useUi((state) => state.viewer);
  const view = useAppState((state) => state.views.Main);
  const names = useAppState((state) => state.names);
  const part = useAppState((state) => state.part);
  const selection = useAppState((state) => state.selection);
  const [kind, setKind] = useState<TargetKind>('part');
  const targets = useMemo(() => {
    const objects = viewObjects(view);
    switch (kind) {
      case 'part':
        return [];
      case 'features':
        return selection.filter((name) => part?.features.some((feature) => feature.name === name) === true);
      case 'faces':
        return selection.filter((name) => objects.get(name)?.kind === 'face');
    }
  }, [kind, view, selection, part]);
  const allFaces = useMemo(() => [...view.faces.keys()], [view]);
  const faces = useMemo(
    () => targetFaces(kind, targets, allFaces, (face) => makersOf(names, face)),
    [kind, targets, allFaces, names],
  );
  // The look shown on the target: the one being changed while its storing waits, else that of the target's first face.
  const [edited, setEdited] = useState<Look | null>(null);
  const firstFace = faces[0];
  const stored =
    firstFace === undefined
      ? DEFAULT_SOLID_LOOK
      : (view.looks.get(firstFace) ??
        (view.bodies.some((body) => !body.solid && body.faces.includes(firstFace))
          ? DEFAULT_SHEET_LOOK
          : DEFAULT_SOLID_LOOK));
  const look = edited ?? stored;
  const ready = kind === 'part' || targets.length > 0;
  const [group, setGroup] = useState<LookGroup>(() =>
    isLookId(look.material) ? lookProperties(look.material).group : 'metal',
  );
  useEffect(() => {
    if (viewer === null || edited === null) {
      return;
    }
    viewer.previewLooks(new Map(faces.map((face) => [face, edited])));
    return () => viewer.previewLooks(null);
  }, [viewer, faces, edited]);
  // Stores a look in the part; the preview stays until the kernel's views show it, unless a newer change came.
  const changes = useRef(0);
  const store = async (shown: Look) => {
    const asked = changes.current;
    const target =
      kind === 'part'
        ? ({ type: 'part' } as const)
        : kind === 'features'
          ? ({ type: 'features', features: [...targets] } as const)
          : ({ type: 'faces', faces: [...targets] } as const);
    await app.actions.edit({ type: 'setAppearance', target, look: shown });
    if (asked === changes.current) {
      setEdited(null);
    }
  };
  const commit = useRestingCommit((shown: Look) => void store(shown), COMMIT_DELAY_MS);
  const change = (next: Look, immediately: boolean) => {
    if (!ready) {
      return;
    }
    changes.current += 1;
    setEdited(next);
    if (immediately) {
      commit.now(next);
    } else {
      commit.later(next);
    }
  };
  return (
    <EvaluateFrame icon="appearance" title="command.appearance">
      <SegmentedField<TargetKind>
        label="appearance.target"
        stacked
        value={kind}
        options={[
          { value: 'part', label: 'appearance.target.part' },
          { value: 'features', label: 'appearance.target.features' },
          { value: 'faces', label: 'appearance.target.faces' },
        ]}
        change={setKind}
      />
      {!ready && <SelectHint text={kind === 'features' ? 'appearance.pickFeatures' : 'appearance.pickFaces'} />}
      <div className="appearance-groups" role="tablist" aria-label={t('appearance.library')}>
        {LOOK_GROUPS.map((candidate) => (
          <button
            key={candidate}
            type="button"
            role="tab"
            aria-selected={group === candidate}
            className={`appearance-group${group === candidate ? ' active' : ''}`}
            onClick={() => setGroup(candidate)}
          >
            {t(GROUP_LABELS[candidate])}
          </button>
        ))}
      </div>
      <div className="appearance-library" role="tabpanel">
        {LOOK_IDS.filter((id) => lookProperties(id).group === group).map((id) => (
          <button
            key={id}
            type="button"
            className={`appearance-look${look.material === id ? ' active' : ''}`}
            aria-pressed={look.material === id}
            title={t(`look.${id}`)}
            disabled={!ready}
            onClick={() => change(switchLook(look, id), true)}
          >
            <Swatch viewer={viewer} look={SWATCH_LOOKS.get(id) ?? DEFAULT_SOLID_LOOK} label={t(`look.${id}`)} />
            <span className="appearance-look-name">{t(`look.${id}`)}</span>
          </button>
        ))}
      </div>
      <Section title="appearance.settings">
        <LookSettings look={look} change={(next) => change(next, false)} />
      </Section>
      <div className="evaluate-actions">
        <button
          type="button"
          className="pm-btn"
          disabled={!ready}
          onClick={() => {
            changes.current += 1;
            setEdited(null);
            void app.actions.edit({
              type: 'setAppearance',
              target:
                kind === 'part'
                  ? { type: 'part' }
                  : kind === 'features'
                    ? { type: 'features', features: [...targets] }
                    : { type: 'faces', faces: [...targets] },
              look: null,
            });
          }}
        >
          {t('appearance.clear')}
        </button>
        <button type="button" className="pm-btn" onClick={() => void app.actions.edit({ type: 'resetAppearance' })}>
          {t('appearance.resetAll')}
        </button>
      </div>
      <Section title="appearance.light" icon="lighting">
        <LightingSettings />
      </Section>
    </EvaluateFrame>
  );
}
