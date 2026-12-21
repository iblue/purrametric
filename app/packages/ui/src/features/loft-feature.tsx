// The loft feature: the profiles of several sketches, one section per sketch in the order they are picked, and for
// sheets chains of edges of bodies, one section per chain, lofted through the sections; optionally the corner point or
// vertex of a section where the matching of the sections begins; the
// connections the user sets by dragging the connectors in the 3D view; optionally guides, curves of sketches or edges
// the side of the loft follows, with how far the move of a guide reaches (to the next sharp side edge or to the next
// guide); optionally a point it begins in and one it ends in, where it closes in an apex; and
// what it builds: a solid from the regions of the sections, with what happens to it
// (a new body, added to, removed from or intersected with bodies of a scope), or sheets from their contours, where a
// section is its regions, a chain of its curves or a chain of edges, all sections closed or all open.
import type { GuideInfluence, NameId } from '@purrametric/protocol';
import type { PickKind } from '@purrametric/viewer/api';

import { command, inModel } from '../commands/command';
import { useTranslate, useUi, useUiContext } from '../context';
import { Icon } from '../icons';
import { CheckField, ChoiceField, type ChoiceOption, Section, SelectionBox, ValueRow } from './fields';
import { optionalPointChoiceField } from './plane-choice';
import {
  type FeatureModule,
  type FeaturePageProps,
  nameItems,
  nameListField,
  noNumbers,
  ON_BOTH_TABS,
  openPage,
  optionalNameField,
  type SelectionField,
  type SpecOf,
} from './feature-module';
import {
  newResult,
  OperationSection,
  profileComplete,
  profileFields,
  ProfileSection,
  scopeField,
  profilePreview,
  type ProfileOptions,
  type ResultKind,
  selectedProfile,
  tabResultKind,
  withResultKind,
  LOFT_RESULTS,
} from './tool-body';
import type { AppState } from '@purrametric/store';

type LoftSpec = SpecOf<'loft'>;

/**
 * The fewest sections a loft can be built from: a first and a last, each regions or curves or a point it begins or
 * ends in. Whether the regions lie in enough sketches the kernel decides, and says so if they do not.
 */
export const MIN_LOFT_SECTIONS = 2;

/** Each planar Face is one section. Sheets also take chains of Sketch curves or Edges. */
const SECTION_OPTIONS: ProfileOptions = { curves: ['sketchCurve', 'edge'], planarFaces: true };

/**
 * The fields of the sections: planar Faces and regions of sketches in the order the loft runs through them, and for sheets also
 * curves, which form one chain per sketch, and edges of bodies, which form a section per chain.
 */
const SECTIONS = profileFields<LoftSpec>(
  {
    solid: { label: 'loft.sections', hint: 'loft.sectionsHint' },
    surface: { label: 'loft.sections', hint: 'loft.contourSectionsHint' },
  },
  SECTION_OPTIONS,
);

const SCOPE: SelectionField<'loft'> = scopeField<LoftSpec>();

/**
 * The field of the start: one point of a sketch, or a vertex of a section of edges, which a new pick replaces; none
 * for the kernel's default.
 */
const START: SelectionField<'loft'> = optionalNameField(
  { id: 'start', label: 'loft.start', hint: 'loft.startHint', kinds: ['sketchPoint', 'vertex'] },
  (spec) => spec.start,
  (spec, start) => ({ ...spec, start }),
);

/**
 * The field of the guides: curves of sketches or edges of bodies, in any order; curves that touch each other form one
 * guide, a chain that meets the outer boundary of every section once; a pick toggles one curve. Which curves form a
 * guide and whether it meets the sections the kernel decides.
 */
const GUIDES: SelectionField<'loft'> = nameListField(
  { id: 'guides', label: 'loft.guides', hint: 'loft.guidesHint', kinds: ['sketchCurve', 'edge', 'curve'] },
  (spec) => spec.guides,
  (spec, guides) => ({ ...spec, guides }),
);

/** The influences of the guides, the kernel's default first. */
const INFLUENCE_OPTIONS: readonly ChoiceOption<GuideInfluence>[] = [
  { value: 'toNextSharp', label: 'loft.influence.toNextSharp' },
  { value: 'toNextGuide', label: 'loft.influence.toNextGuide' },
];

/**
 * The field of the connections: the entities of their points, which the user sets by dragging the connectors in the 3D
 * view, not by picking. It lets nothing be picked and the page shows no box for it; it holds the names of the
 * connections like every name of the parameters, e.g. to keep the draft across a new session. Removing an entity drops
 * the connections with a point on it.
 */
export const CONNECTIONS: SelectionField<'loft'> = {
  id: 'connections',
  label: 'loft.connections',
  hint: 'loft.connectionsHint',
  kinds: [],
  items: (spec) => nameItems([...new Set(spec.connections.flatMap((c) => c.points.map((p) => p.entity)))]),
  pick: () => null,
  remove: (spec, item) =>
    item.kind === 'name'
      ? { ...spec, connections: spec.connections.filter((c) => !c.points.some((p) => p.entity === item.name)) }
      : spec,
  renamed: (spec, rename: (name: NameId) => NameId) => ({
    ...spec,
    connections: spec.connections.map((c) => ({ points: c.points.map((p) => ({ ...p, entity: rename(p.entity) })) })),
  }),
};

/** What the point a loft begins or ends in can be: a vertex, a point of a sketch or of a curve, or the origin. */
const LOFT_POINT_KINDS: readonly PickKind[] = ['vertex', 'sketchPoint', 'curvePoint', 'origin'];

/** The field of the point the loft begins in, before its first section: a vertex, a point of a sketch or the origin. */
const FIRST_POINT: SelectionField<'loft'> = optionalPointChoiceField(
  { id: 'firstPoint', label: 'loft.firstPoint', hint: 'loft.firstPointHint', kinds: LOFT_POINT_KINDS },
  (spec) => spec.firstPoint,
  (spec, firstPoint) => ({ ...spec, firstPoint }),
);

/** The field of the point the loft ends in, after its last section. */
const LAST_POINT: SelectionField<'loft'> = optionalPointChoiceField(
  { id: 'lastPoint', label: 'loft.lastPoint', hint: 'loft.lastPointHint', kinds: LOFT_POINT_KINDS },
  (spec) => spec.lastPoint,
  (spec, lastPoint) => ({ ...spec, lastPoint }),
);

/** Whether the parameters describe a loft the kernel can try to build: two sections at least, the points counted. */
function complete(spec: LoftSpec): boolean {
  const points = (spec.firstPoint === null ? 0 : 1) + (spec.lastPoint === null ? 0 : 1);
  return spec.profile.length > 0 && spec.profile.length + points >= MIN_LOFT_SECTIONS && profileComplete(spec);
}

/**
 * The parameters of a new loft that builds `kind`: what the selection holds for its sections in the order selected
 * (see `selectedProfile`), no start, no connections, no guides with the influence to the next sharp side edge, no
 * points at its ends, and sheets, or a solid added to
 * every body of the part, or a new body if it has none (see `newResult`).
 *
 * # Preconditions
 * None.
 */
export function newLoft(state: AppState, kind: ResultKind): LoftSpec {
  return {
    type: 'loft',
    profile: selectedProfile(state, kind, [], SECTION_OPTIONS),
    start: null,
    connections: [],
    guides: [],
    radial: true,
    influence: 'toNextSharp',
    firstPoint: null,
    lastPoint: null,
    result: newResult(state, kind),
  };
}

/** Properties of the section of the connections. */
interface ConnectionsSectionProps {
  readonly spec: LoftSpec;
  readonly change: (spec: LoftSpec) => void;
}

/**
 * The connections: how many the user set by dragging connectors, whether the 3D view shows all connectors or only
 * those of the connections, and a button that removes all connections, so that the rules of the matching hold again.
 */
function ConnectionsSection({ spec, change }: ConnectionsSectionProps) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const all = useUi((state) => state.allConnectors);
  return (
    <Section title="loft.connections" icon="loft">
      <div className="pm-note">{t('loft.connectionsHint')}</div>
      <ValueRow label="loft.connectionCount" value={String(spec.connections.length)} />
      <CheckField
        label="loft.allConnectors"
        checked={all}
        change={(checked) => ui.setState({ allConnectors: checked })}
      />
      <div className="pm-buttons">
        <button
          type="button"
          className="pm-btn"
          disabled={spec.connections.length === 0}
          onClick={() => change({ ...spec, connections: [] })}
        >
          <Icon name="trash" />
          {t('loft.resetConnections')}
        </button>
      </div>
    </Section>
  );
}

function LoftPage({ spec, awaiting, change }: FeaturePageProps<'loft'>) {
  const { app } = useUiContext();
  const props = { spec, awaiting, change };
  return (
    <>
      <ProfileSection
        {...props}
        fields={SECTIONS}
        title="loft.sections"
        kinds={LOFT_RESULTS}
        changeKind={(kind) => change(withResultKind(spec, kind, app.store.getState(), SECTION_OPTIONS))}
      />
      <Section title="loft.start" icon="loft">
        <SelectionBox field={START} spec={spec} change={change} />
        {spec.start === null && spec.guides.length === 0 && (
          <CheckField label="loft.radial" checked={spec.radial} change={(radial) => change({ ...spec, radial })} />
        )}
      </Section>
      <Section title="loft.guides" icon="loft">
        <SelectionBox field={GUIDES} spec={spec} change={change} />
        <ChoiceField
          label="loft.influence"
          value={spec.influence}
          options={INFLUENCE_OPTIONS}
          change={(influence) => change({ ...spec, influence })}
        />
      </Section>
      <Section title="loft.points" icon="loft">
        <SelectionBox field={FIRST_POINT} spec={spec} change={change} />
        <SelectionBox field={LAST_POINT} spec={spec} change={change} />
      </Section>
      <ConnectionsSection spec={spec} change={change} />
      <OperationSection {...props} scope={SCOPE} />
    </>
  );
}

/** The loft feature in the registry. */
export const LOFT_FEATURE: FeatureModule<'loft'> = {
  kind: 'loft',
  icon: 'loft',
  label: 'token.Loft',
  numbers: noNumbers,
  fields: (spec) => [SECTIONS[spec.result.type], START, GUIDES, FIRST_POINT, LAST_POINT, SCOPE, CONNECTIONS],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: LoftPage,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'loft',
      icon: 'loft',
      label: 'token.Loft',
      tip: 'tip.loft',
      enabled: inModel,
      run: ({ app, ui, state, uiState }) =>
        openPage(app, ui, LOFT_FEATURE, newLoft(state, tabResultKind(uiState)), null),
    }),
  ],
  defaultPreview: profilePreview,
  toolbar: ['loft'],
  group: 'shapes',
  tabs: ON_BOTH_TABS,
  treeMenu: [],
  placement: null,
  open: null,
};
