// The meowNURBS feature: a closed boundary of edges of bodies and curves of sketches, or pieces of them between the
// points where other curves cut them, filled with the fairest NURBS surface, a surface body of its own. Each piece of the boundary has its own continuity with the face beside it (G0 to
// G3), set in a list on the page, one row per piece, or for all pieces at once, or by a click on the tag with its
// continuity at the middle of the piece in the 3D view; optional guide curves draw the fill toward them by a strength.
// The fill is faired by meowNURBS or by the thin plate of the earlier application, which takes no guides. It lies on the
// net it is solved on, or between four sides on one of a chosen degree and number of spans, a light patch to shape on.
// Which pieces join into a loop, which face lies beside a piece, whether a continuity can hold there and where the
// middle of a piece lies the kernel decides.
import type { ContinuityLevel, Fairing, FeatureParameter, NameId, Revived } from '@purrametric/protocol';
import { type AppState, inputView, viewMiddle, viewObjects } from '@purrametric/store';
import { useId } from 'react';

import { command, inModel } from '../commands/command';
import { useAppState, useNameLabel, useTranslate, useUiContext } from '../context';
import { CONTINUITY_LEVELS, CONTINUITY_NAMES, CONTINUITY_OPTIONS } from '../evaluate/settings';
import type { MessageKey } from '../i18n/i18n';
import { ChoiceField, MeasureField, Section, SelectionBox } from './fields';
import {
  type FeatureMarker,
  type FeatureModule,
  type FeaturePageProps,
  fullPreview,
  nameListField,
  ON_SURFACES_TAB,
  openPage,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import { DEFAULT_NET_SIZE, type NetSize, NetSizeFields } from './net-space';

type MeowSpec = SpecOf<'meowNurbs'>;

/** The continuity of a piece picked into the boundary: position only, which every piece can hold. */
export const DEFAULT_CONTINUITY: ContinuityLevel = 'G0';

/** The strength of the guides of a new fill: the kernel's default, about half of the way to a guide. */
export const DEFAULT_MEOW_STRENGTH = 0.5;

/** The fairing of a new fill: meowNURBS, the kernel's default. */
export const DEFAULT_FAIRING: Fairing = 'meowNurbs';

/** The fairings the page offers, each by its name. */
const FAIRING_OPTIONS: readonly { readonly value: Fairing; readonly label: MessageKey }[] = [
  { value: 'meowNurbs', label: 'meowNurbs.fairing.meowNurbs' },
  { value: 'thinPlate', label: 'meowNurbs.fairing.thinPlate' },
];

/** Whether the fill lies on the net it is solved on, or on one the user chooses. */
type NetChoice = 'solved' | 'chosen';

/** The choices of the net, as the page offers them. */
const NET_OPTIONS: readonly { readonly value: NetChoice; readonly label: MessageKey }[] = [
  { value: 'solved', label: 'meowNurbs.net.solved' },
  { value: 'chosen', label: 'meowNurbs.net.chosen' },
];

/** The code of the error of a strength outside 0 to 1. */
const STRENGTH_FAILURE = 'Parameter.StrengthOutOfRange';

/** The text of the tag of each level of continuity in the 3D view. */
const TAG_TEXTS: Readonly<Record<ContinuityLevel, MessageKey>> = {
  G0: 'meowNurbs.tag.G0',
  G1: 'meowNurbs.tag.G1',
  G2: 'meowNurbs.tag.G2',
  G3: 'meowNurbs.tag.G3',
};

/** What the choice for all pieces shows while the pieces have different levels; choosing it changes nothing. */
const MIXED = 'mixed';

/**
 * The kinds of objects that bound a fill or guide it: pieces of curves of sketches, where the curve under the pointer
 * is cut, else the curve, pieces of edges of bodies, where the edge under the pointer is cut, else the edge, and
 * construction curves.
 */
const CURVE_KINDS = ['sketchPiece', 'sketchCurve', 'edgePiece', 'edge', 'curve'] as const;

/**
 * The field of the boundary: edges and curves of sketches and pieces of either, in the order picked; a pick toggles one. A
 * piece picked anew has `DEFAULT_CONTINUITY`, one that stays keeps its own.
 */
const BOUNDARY: SelectionField<'meowNurbs'> = {
  ...nameListField<MeowSpec>(
    { id: 'boundary', label: 'meowNurbs.boundary', hint: 'meowNurbs.boundaryHint', kinds: CURVE_KINDS },
    (spec) => spec.boundary.map((piece) => piece.piece),
    (spec, names) => ({
      ...spec,
      boundary: names.map((piece) => ({
        piece,
        continuity: spec.boundary.find((old) => old.piece === piece)?.continuity ?? DEFAULT_CONTINUITY,
      })),
    }),
  ),
  // Renamed piece by piece, so that each keeps its continuity under its new name.
  renamed: (spec, rename) => ({
    ...spec,
    boundary: spec.boundary.map((piece) => ({ ...piece, piece: rename(piece.piece) })),
  }),
};

/** The field of the guides: edges, curves of sketches and pieces of them; a pick toggles one. */
const GUIDES = nameListField<MeowSpec>(
  { id: 'guides', label: 'meowNurbs.guides', hint: 'meowNurbs.guidesHint', kinds: CURVE_KINDS },
  (spec) => spec.guides,
  (spec, guides) => ({ ...spec, guides }),
);

/** Whether the feature has something that could bound a fill. */
function complete(spec: MeowSpec): boolean {
  return spec.boundary.length > 0;
}

/**
 * The level every piece of the boundary has, or `MIXED` if they differ; `DEFAULT_CONTINUITY` for an empty boundary.
 *
 * # Preconditions
 * None.
 */
export function commonContinuity(spec: MeowSpec): ContinuityLevel | typeof MIXED {
  const [first, ...rest] = spec.boundary;
  if (first === undefined) {
    return DEFAULT_CONTINUITY;
  }
  return rest.every((piece) => piece.continuity === first.continuity) ? first.continuity : MIXED;
}

/**
 * The parameters with every piece of the boundary at `continuity`.
 *
 * # Preconditions
 * None.
 */
export function withContinuity(spec: MeowSpec, continuity: ContinuityLevel): MeowSpec {
  return { ...spec, boundary: spec.boundary.map((piece) => ({ ...piece, continuity })) };
}

/**
 * The parameters with the piece `piece` at `continuity`; the others stay.
 *
 * # Preconditions
 * None; a name that is no piece changes nothing.
 */
export function withPieceContinuity(spec: MeowSpec, piece: NameId, continuity: ContinuityLevel): MeowSpec {
  return {
    ...spec,
    boundary: spec.boundary.map((old) => (old.piece === piece ? { ...old, continuity } : old)),
  };
}

/**
 * The parameters faired by `fairing`: by the thin plate without guides, which it does not take; the strength stays.
 *
 * # Preconditions
 * None.
 */
export function withFairing(spec: MeowSpec, fairing: Fairing): MeowSpec {
  return { ...spec, fairing, guides: fairing === 'thinPlate' ? [] : spec.guides };
}

/**
 * The parameters on a net of `size`, or for none on the net the fill is solved on.
 *
 * # Preconditions
 * None.
 */
export function withNet(spec: MeowSpec, size: NetSize | null): MeowSpec {
  const { net: _, ...others } = spec;
  return size === null
    ? others
    : {
        ...others,
        net: { degree: [size.degree[0], size.degree[1]], spans: [size.spans[0], size.spans[1]] },
      };
}

/**
 * The level after `continuity` in the order of the levels, after the highest the lowest again: what a click on the tag
 * of a piece makes of its continuity.
 *
 * # Preconditions
 * None.
 */
export function nextContinuity(continuity: ContinuityLevel): ContinuityLevel {
  const next = CONTINUITY_LEVELS[(CONTINUITY_LEVELS.indexOf(continuity) + 1) % CONTINUITY_LEVELS.length];
  return next ?? DEFAULT_CONTINUITY;
}

/**
 * The tags of the pieces of the boundary in the 3D view: each with the continuity of its piece, at the middle of the
 * edge, the curve of a sketch or the piece of one in the input of the page as the kernel reports it, standing for the
 * piece; a click on one steps the continuity of its piece to the next level (see `nextContinuity`). A piece the input
 * does not show, or a text of a sketch, which has no middle, has no tag.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(pieces) lookups in the input view once it is indexed (see `viewMiddle`).
 */
export function continuityTags(
  state: Pick<AppState, 'mode' | 'views'>,
  spec: MeowSpec,
): readonly FeatureMarker<MeowSpec>[] {
  const view = inputView(state);
  return spec.boundary.flatMap(({ piece, continuity }) => {
    const middle = viewMiddle(view, piece);
    return middle === null
      ? []
      : [
          {
            key: String(piece),
            position: middle,
            look: { kind: 'tag', text: TAG_TEXTS[continuity] },
            object: piece,
            clicked: withPieceContinuity(spec, piece, nextContinuity(continuity)),
          },
        ];
  });
}

/**
 * The parameters of a new fill: what the selection holds of edges and curves of sketches and pieces of either as its
 * boundary, in the order selected, each at `DEFAULT_CONTINUITY`, no guides, `DEFAULT_MEOW_STRENGTH`,
 * `DEFAULT_FAIRING`.
 *
 * # Preconditions
 * None.
 */
export function newMeowNurbs(state: AppState): MeowSpec {
  const objects = viewObjects(inputView(state));
  return {
    type: 'meowNurbs',
    boundary: state.selection
      .filter((name) => {
        const kind = objects.get(name)?.kind;
        return kind === 'sketchCurve' || kind === 'sketchPiece' || kind === 'edge' || kind === 'edgePiece';
      })
      .map((piece) => ({ piece, continuity: DEFAULT_CONTINUITY })),
    guides: [],
    strength: DEFAULT_MEOW_STRENGTH,
    fairing: DEFAULT_FAIRING,
  };
}

/** Properties of the row of a piece of the boundary. */
interface PieceRowProps {
  readonly piece: NameId;
  readonly continuity: ContinuityLevel;
  readonly change: (continuity: ContinuityLevel) => void;
}

/**
 * A piece of the boundary by its label, with the choice of its continuity. Hovering the row emphasizes the piece in the
 * input of the page, and with it its tag in the 3D view; the row is emphasized while the piece is hovered, e.g. by its
 * tag.
 */
function PieceRow({ piece, continuity, change }: PieceRowProps) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const { app } = useUiContext();
  const hovered = useAppState((state) => state.hover === piece);
  const id = useId();
  return (
    <div
      className={`pm-row${hovered ? ' hover' : ''}`}
      onPointerEnter={() => app.actions.setHover(piece, true)}
      onPointerLeave={() => app.actions.setHover(null)}
    >
      <label className="pm-label" htmlFor={id}>
        {nameLabel(piece)}
      </label>
      <span className="pm-field">
        <select
          id={id}
          className="pm-input"
          value={continuity}
          onChange={(event) => {
            const chosen = CONTINUITY_LEVELS.find((level) => level === event.target.value);
            if (chosen !== undefined) {
              change(chosen);
            }
          }}
        >
          {CONTINUITY_LEVELS.map((level) => (
            <option key={level} value={level}>
              {t(CONTINUITY_NAMES[level])}
            </option>
          ))}
        </select>
      </span>
    </div>
  );
}

function MeowNurbsPage({ spec, failure, change }: FeaturePageProps<'meowNurbs'>) {
  const t = useTranslate();
  const common = commonContinuity(spec);
  return (
    <>
      <Section title="meowNurbs.section" icon="meowNurbs">
        <SelectionBox field={BOUNDARY} spec={spec} change={change} />
        <ChoiceField<Fairing>
          label="meowNurbs.fairing"
          value={spec.fairing}
          options={FAIRING_OPTIONS}
          change={(fairing) => change(withFairing(spec, fairing))}
        />
        <div className="pm-note">{t('meowNurbs.fairingHint')}</div>
      </Section>
      <Section title="meowNurbs.continuity">
        <ChoiceField<ContinuityLevel | typeof MIXED>
          label="meowNurbs.allEdges"
          value={common}
          options={
            common === MIXED ? [{ value: MIXED, label: 'meowNurbs.mixed' }, ...CONTINUITY_OPTIONS] : CONTINUITY_OPTIONS
          }
          change={(level) => {
            if (level !== MIXED) {
              change(withContinuity(spec, level));
            }
          }}
        />
        {spec.boundary.map(({ piece, continuity }) => (
          <PieceRow
            key={piece}
            piece={piece}
            continuity={continuity}
            change={(level) => change(withPieceContinuity(spec, piece, level))}
          />
        ))}
        <div className="pm-note">{t('meowNurbs.continuityHint')}</div>
        <div className="pm-note">{t('meowNurbs.tagsHint')}</div>
      </Section>
      <Section title="meowNurbs.net">
        <ChoiceField<NetChoice>
          label="meowNurbs.net"
          value={spec.net === undefined ? 'solved' : 'chosen'}
          options={NET_OPTIONS}
          change={(choice) => change(withNet(spec, choice === 'chosen' ? DEFAULT_NET_SIZE : null))}
        />
        {spec.net !== undefined && (
          <NetSizeFields size={spec.net} failure={failure} change={(size) => change(withNet(spec, size))} />
        )}
        <div className="pm-note">{t('meowNurbs.netHint')}</div>
      </Section>
      {spec.fairing === 'meowNurbs' && (
        <Section title="meowNurbs.guides">
          <SelectionBox field={GUIDES} spec={spec} change={change} />
          <MeasureField
            label="meowNurbs.strength"
            number={{ type: 'strength' }}
            unit="percent"
            range="share"
            value={spec.strength}
            change={(strength) => change({ ...spec, strength })}
            invalid={failure === STRENGTH_FAILURE}
          />
        </Section>
      )}
    </>
  );
}

/** The numbers of a meowNURBS sheet: the strength of its fairing. */
const STRENGTH_NUMBERS: readonly Revived<FeatureParameter>[] = [{ type: 'strength' }];

/** The meowNURBS feature in the registry. */
export const MEOW_NURBS_FEATURE: FeatureModule<'meowNurbs'> = {
  kind: 'meowNurbs',
  icon: 'meowNurbs',
  label: 'token.MeowNurbs',
  numbers: () => STRENGTH_NUMBERS,
  fields: () => [BOUNDARY, GUIDES],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: MeowNurbsPage,
  measures: null,
  markers: continuityTags,
  manipulator: null,
  commands: [
    command({
      id: 'meowNurbs',
      icon: 'meowNurbs',
      label: 'token.MeowNurbs',
      tip: 'tip.meowNurbs',
      enabled: inModel,
      run: ({ app, ui, state }) => openPage(app, ui, MEOW_NURBS_FEATURE, newMeowNurbs(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['meowNurbs'],
  group: 'boundaries',
  tabs: ON_SURFACES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
