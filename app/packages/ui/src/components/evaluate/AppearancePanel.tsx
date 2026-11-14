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
import { useEffect, useMemo, useState } from 'react';

import { useAppState, useTranslate, useUi, useUiContext } from '../../context';
import { ChoiceField, CountField, FactorField, MeasureField } from '../../features/fields';
import type { MessageKey } from '../../i18n/i18n';
import { EvaluateFrame } from './EvaluateFrame';

/** What a look is applied to. */
type TargetKind = 'part' | 'features' | 'faces';

/** The size of a swatch of the library, in CSS pixels. */
const SWATCH_PX = 64;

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
  const [group, setGroup] = useState<LookGroup>('metal');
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
  // The look being edited: it starts from the look of the target's first face as shown.
  const [edited, setEdited] = useState<Look | null>(null);
  const firstFace = faces[0];
  const shownLook =
    firstFace === undefined
      ? DEFAULT_SOLID_LOOK
      : (view.looks.get(firstFace) ??
        (view.bodies.some((body) => !body.solid && body.faces.includes(firstFace))
          ? DEFAULT_SHEET_LOOK
          : DEFAULT_SOLID_LOOK));
  const look = edited ?? shownLook;
  useEffect(() => {
    if (viewer === null || edited === null) {
      return;
    }
    viewer.previewLooks(new Map(faces.map((face) => [face, edited])));
    return () => viewer.previewLooks(null);
  }, [viewer, faces, edited]);
  const ready = kind === 'part' || targets.length > 0;
  const target = () =>
    kind === 'part'
      ? ({ type: 'part' } as const)
      : kind === 'features'
        ? ({ type: 'features', features: [...targets] } as const)
        : ({ type: 'faces', faces: [...targets] } as const);
  const apply = async () => {
    if (edited !== null && (await app.actions.edit({ type: 'setAppearance', target: target(), look: edited }))) {
      setEdited(null);
    }
  };
  const lookIds = LOOK_IDS.filter((id) => lookProperties(id).group === group);
  return (
    <EvaluateFrame icon="appearance" title="command.appearance">
      <ChoiceField
        label="appearance.target"
        value={kind}
        options={[
          { value: 'part', label: 'appearance.target.part' },
          { value: 'features', label: 'appearance.target.features' },
          { value: 'faces', label: 'appearance.target.faces' },
        ]}
        change={setKind}
      />
      {!ready && (
        <p className="evaluate-hint">{t(kind === 'features' ? 'appearance.pickFeatures' : 'appearance.pickFaces')}</p>
      )}
      <div className="pm-segments appearance-groups" role="tablist">
        {LOOK_GROUPS.map((candidate) => (
          <button
            key={candidate}
            type="button"
            role="tab"
            aria-selected={group === candidate}
            className={`pm-segment${group === candidate ? ' active' : ''}`}
            onClick={() => setGroup(candidate)}
          >
            {t(GROUP_LABELS[candidate])}
          </button>
        ))}
      </div>
      <div className="appearance-library">
        {lookIds.map((id) => (
          <button
            key={id}
            type="button"
            className={`appearance-look${look.material === id ? ' active' : ''}`}
            aria-pressed={look.material === id}
            onClick={() => setEdited(switchLook(look, id))}
          >
            <Swatch viewer={viewer} look={plainLook(id)} label={t(`look.${id}`)} />
            <span>{t(`look.${id}`)}</span>
          </button>
        ))}
      </div>
      <LookSettings look={look} change={setEdited} />
      <div className="pm-buttons">
        <button type="button" className="pm-btn" disabled={edited === null || !ready} onClick={() => void apply()}>
          {t('appearance.apply')}
        </button>
        <button type="button" className="pm-btn" disabled={edited === null} onClick={() => setEdited(null)}>
          {t('common.cancel')}
        </button>
      </div>
      <div className="pm-buttons">
        <button
          type="button"
          className="pm-btn"
          disabled={!ready}
          onClick={() => void app.actions.edit({ type: 'setAppearance', target: target(), look: null })}
        >
          {t('appearance.clear')}
        </button>
        <button type="button" className="pm-btn" onClick={() => void app.actions.edit({ type: 'resetAppearance' })}>
          {t('appearance.resetAll')}
        </button>
      </div>
    </EvaluateFrame>
  );
}
