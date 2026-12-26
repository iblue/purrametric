// The hole feature: holes at points of sketches, each along the normal of its sketch, cut into the bodies of a scope.
// A hole has a bore of a diameter and a head that widens it at its start (none, a counterbore or a countersink), starts
// where its axis enters the part or in the plane of its sketch, ends at a depth (with the drill point beyond) or goes
// through all, and may carry a cosmetic thread, which is data and no geometry. The page fills the measures of the
// standard holes of metric screws from presets (see `hole-standards`) and shows the faces the kernel puts the thread on
// in the preview.
import type { FeatureParameter, HoleEnd, HoleHead, NameId, Revived, Thread, ThreadExtent } from '@purrametric/protocol';
import { type AppState, bodyNames, shownAnswer } from '@purrametric/store';
import { useMemo } from 'react';

import { command, hasBody, inModel } from '../commands/command';
import { useAppState } from '../context';
import { HALF_TURN, RIGHT_ANGLE, withinRange } from './expression';
import {
  CheckField,
  ChoiceField,
  type ChoiceOption,
  DirectionToggle,
  MeasureField,
  ObjectList,
  Section,
  SelectionBox,
  ValueRow,
} from './fields';
import {
  type FeatureMeasures,
  type FeatureModule,
  type FeaturePageProps,
  ghostPreview,
  nameListField,
  openPage,
  pickedBody,
  type SelectionField,
  type SpecOf,
  ON_FEATURES_TAB,
} from './feature-module';
import {
  DEFAULT_FIT,
  DEFAULT_SIZE,
  FIT_OPTIONS,
  hasFit,
  type HolePreset,
  PRESET_OPTIONS,
  presetMeasures,
  presetOf,
  sizeOptions,
  type StandardHole,
} from './hole-standards';

type HoleSpec = SpecOf<'hole'>;
type Head = Revived<HoleHead>;
type End = Revived<HoleEnd>;
type CosmeticThread = Revived<Thread>;
type Extent = Revived<ThreadExtent>;

/** The kind of the head of a hole, as the page offers it. */
export type HeadKind = Head['type'];

/** The kind of the end of a hole, as the page offers it. */
export type EndKind = End['type'];

/** The kind of the extent of a thread, as the page offers it. */
export type ExtentKind = Extent['type'];

/**
 * The diameter of the bore of a new hole in millimetres: the tap drill of an M6, a common size, visible on a part of
 * usual size (tens of millimetres).
 */
export const DEFAULT_HOLE_DIAMETER = 5;

/** The depth of a new blind hole in millimetres: twice its default diameter, the depth of a usual tapped hole. */
export const DEFAULT_HOLE_DEPTH = 10;

/**
 * The full angle of the drill point of a new hole in radians: 118°, the point of the usual twist drill (DIN 1412). The
 * kernel names the same angle as its standard drill point; it takes the angle every hole holds and fills in none, so
 * the page chooses what a new hole starts with, as it does for every other measure.
 */
export const DEFAULT_TIP_ANGLE = (118 * Math.PI) / 180;

/**
 * The diameter of a new counterbore per millimetre of the bore: 5/3, the counterbore of an M6 socket head cap screw
 * (ISO 4762) of 11 mm over its medium clearance hole of 6.6 mm; screws of other sizes come close.
 */
export const COUNTERBORE_DIAMETER_PER_BORE = 5 / 3;

/**
 * The depth of a new counterbore per millimetre of the bore: 1, since the head of a socket head cap screw (ISO 4762) is
 * as tall as its shank is thick, which its clearance hole is close to.
 */
export const COUNTERBORE_DEPTH_PER_BORE = 1;

/**
 * The diameter of a new countersink per millimetre of the bore: 2, the head of a countersunk screw (ISO 10642) is about
 * twice its clearance hole wide.
 */
export const COUNTERSINK_DIAMETER_PER_BORE = 2;

/** The full angle of a new countersink in radians: 90°, the countersink of metric countersunk screws (ISO 10642). */
export const DEFAULT_COUNTERSINK_ANGLE = RIGHT_ANGLE;

/**
 * The pitch of a new thread per millimetre of the bore: 1/5, the pitch of 1 mm of an M6 over its tap drill of 5 mm;
 * the coarse ISO threads of other sizes come close.
 */
export const THREAD_PITCH_PER_BORE = 1 / 5;

/** The codes of the errors the head diameter is why a hole failed: its field is marked. */
const HEAD_DIAMETER_FAILURES: ReadonlySet<string> = new Set(['Parameter.HeadNotWiderThanBore']);

/** The codes of the errors the depth of the head is why a hole failed: the field of the depth is marked. */
const HEAD_DEPTH_FAILURES: ReadonlySet<string> = new Set(['Parameter.HeadTooDeep']);

/** The codes of the errors the major diameter of the thread is why a hole failed: its field is marked. */
const MAJOR_DIAMETER_FAILURES: ReadonlySet<string> = new Set(['Parameter.ThreadNotWiderThanBore']);

/** The codes of the errors the depth of the thread is why a hole failed: its field is marked. */
const THREAD_DEPTH_FAILURES: ReadonlySet<string> = new Set(['Parameter.ThreadTooDeep']);

const HEAD_OPTIONS: readonly ChoiceOption<HeadKind>[] = [
  { value: 'plain', label: 'hole.head.plain' },
  { value: 'counterbore', label: 'hole.head.counterbore' },
  { value: 'countersink', label: 'hole.head.countersink' },
];

const START_OPTIONS: readonly ChoiceOption<HoleSpec['start']>[] = [
  { value: 'part', label: 'hole.start.part' },
  { value: 'sketch', label: 'hole.start.sketch' },
];

const END_OPTIONS: readonly ChoiceOption<EndKind>[] = [
  { value: 'blind', label: 'extent.blind' },
  { value: 'throughAll', label: 'extent.throughAll' },
];

const EXTENT_OPTIONS: readonly ChoiceOption<ExtentKind>[] = [
  { value: 'full', label: 'hole.threadExtent.full' },
  { value: 'depth', label: 'hole.threadExtent.depth' },
];

/** The diameter of a head, if it has one. */
function headDiameter(head: Head): number | null {
  return head.type === 'plain' ? null : head.diameter;
}

/**
 * The head of another kind for a bore of `diameter`. A counterbore and a countersink keep the diameter of the head they
 * replace; whatever the head lacks takes the default for the bore (see `COUNTERBORE_DIAMETER_PER_BORE`,
 * `COUNTERBORE_DEPTH_PER_BORE`, `COUNTERSINK_DIAMETER_PER_BORE`, `DEFAULT_COUNTERSINK_ANGLE`).
 *
 * # Preconditions
 * None.
 */
export function headOfKind(head: Head, kind: HeadKind, diameter: number): Head {
  switch (kind) {
    case 'plain':
      return { type: 'plain' };
    case 'counterbore':
      return {
        type: 'counterbore',
        diameter: headDiameter(head) ?? diameter * COUNTERBORE_DIAMETER_PER_BORE,
        depth: diameter * COUNTERBORE_DEPTH_PER_BORE,
      };
    case 'countersink':
      return {
        type: 'countersink',
        diameter: headDiameter(head) ?? diameter * COUNTERSINK_DIAMETER_PER_BORE,
        angle: DEFAULT_COUNTERSINK_ANGLE,
      };
  }
}

/**
 * The end of another kind: a blind end has the depth of `previous` if it was blind, else the default depth.
 *
 * # Preconditions
 * None.
 */
export function endOfKind(previous: End, kind: EndKind): End {
  switch (kind) {
    case 'blind':
      return previous.type === 'blind' ? previous : { type: 'blind', depth: DEFAULT_HOLE_DEPTH };
    case 'throughAll':
      return { type: 'throughAll' };
  }
}

/**
 * The thread a hole with a bore of `diameter` gets when the user turns it on: over the full length, of the pitch of
 * `THREAD_PITCH_PER_BORE`, its major diameter the bore and one pitch (an ISO metric tap drill is the major diameter
 * less one pitch), and of no standard.
 *
 * # Preconditions
 * None.
 */
export function newThread(diameter: number): CosmeticThread {
  const pitch = diameter * THREAD_PITCH_PER_BORE;
  return { majorDiameter: diameter + pitch, pitch, extent: { type: 'full' }, designation: null };
}

/**
 * The thread with another major diameter or pitch. It is no standard thread any more: the designation of a standard
 * names both numbers.
 *
 * # Preconditions
 * None.
 */
export function withThreadNumbers(
  thread: CosmeticThread,
  numbers: Partial<Pick<CosmeticThread, 'majorDiameter' | 'pitch'>>,
): CosmeticThread {
  return { ...thread, ...numbers, designation: null };
}

/**
 * The extent of a thread of another kind: a depth takes the depth of a blind hole, else the default depth of a hole.
 *
 * # Preconditions
 * None.
 */
export function threadExtentOfKind(kind: ExtentKind, end: End): Extent {
  switch (kind) {
    case 'full':
      return { type: 'full' };
    case 'depth':
      return { type: 'depth', depth: end.type === 'blind' ? end.depth : DEFAULT_HOLE_DEPTH };
  }
}

/** The lengths of a hole: the diameter, the depth of a blind hole, the diameter of a head and the depth of a counterbore. */
export const HOLE_MEASURES: FeatureMeasures<HoleSpec> = {
  unit: () => 'length',
  range: () => 'positive',
  value({ shape, end }, parameter) {
    switch (parameter.type) {
      case 'holeDiameter':
        return shape.diameter;
      case 'holeDepth':
        return end.type === 'blind' ? end.depth : null;
      case 'headDiameter':
        return headDiameter(shape.head);
      case 'headDepth':
        return shape.head.type === 'counterbore' ? shape.head.depth : null;
      case 'extent':
      case 'first':
      case 'second':
      case 'size':
      case 'controlSize':
      case 'controlRho':
      case 'controlFraction':
      case 'chamferFirst':
      case 'chamferSecond':
      case 'chamferAngle':
      case 'distance':
      case 'angle':
      case 'twist':
      case 'endOffset':
      case 'startOffset':
      case 'draft':
      case 'secondDraft':
      case 'conicShape':
      case 'curvatureShape':
      case 'headAngle':
      case 'tipAngle':
      case 'threadDiameter':
      case 'threadPitch':
      case 'threadDepth':
      case 'engagement':
      case 'pitch':
      case 'height':
      case 'revolutions':
      case 'taper':
      case 'startAngle':
      case 'spacing':
      case 'count':
      case 'increment':
      case 'upToOffset':
      case 'modifiedPlace':
      case 'thickness':
      case 'secondThickness':
      case 'strength':
      case 'vector':
      case 'factor':
      case 'share':
      case 'degree':
      case 'controlPoints':
      case 'tolerance':
      case 'moveOffset':
      case 'moveWeight':
      case 'width':
      case 'moveRadius':
      case 'softness':
      case 'tension':
      case 'fullness':
        return null;
    }
  },
  withValue(spec, parameter, value) {
    const { shape, end } = spec;
    const { head } = shape;
    switch (parameter.type) {
      case 'holeDiameter':
        return { ...spec, shape: { ...shape, diameter: value } };
      case 'holeDepth':
        return end.type === 'blind' ? { ...spec, end: { type: 'blind', depth: value } } : spec;
      case 'headDiameter':
        return head.type === 'plain' ? spec : { ...spec, shape: { ...shape, head: { ...head, diameter: value } } };
      case 'headDepth':
        return head.type === 'counterbore' ? { ...spec, shape: { ...shape, head: { ...head, depth: value } } } : spec;
      case 'extent':
      case 'first':
      case 'second':
      case 'size':
      case 'controlSize':
      case 'controlRho':
      case 'controlFraction':
      case 'chamferFirst':
      case 'chamferSecond':
      case 'chamferAngle':
      case 'distance':
      case 'angle':
      case 'twist':
      case 'endOffset':
      case 'startOffset':
      case 'draft':
      case 'secondDraft':
      case 'conicShape':
      case 'curvatureShape':
      case 'headAngle':
      case 'tipAngle':
      case 'threadDiameter':
      case 'threadPitch':
      case 'threadDepth':
      case 'engagement':
      case 'pitch':
      case 'height':
      case 'revolutions':
      case 'taper':
      case 'startAngle':
      case 'spacing':
      case 'count':
      case 'increment':
      case 'upToOffset':
      case 'modifiedPlace':
      case 'thickness':
      case 'secondThickness':
      case 'strength':
      case 'vector':
      case 'factor':
      case 'share':
      case 'degree':
      case 'controlPoints':
      case 'tolerance':
      case 'moveOffset':
      case 'moveWeight':
      case 'width':
      case 'moveRadius':
      case 'softness':
      case 'tension':
      case 'fullness':
        return spec;
    }
  },
};

/** The field of the points the holes stand at: points of sketches. */
const LOCATIONS: SelectionField<'hole'> = nameListField(
  { id: 'locations', label: 'hole.locations', hint: 'hole.locationsHint', kinds: ['sketchPoint'] },
  (spec) => spec.locations,
  (spec, locations) => ({ ...spec, locations }),
);

/** The field of the bodies the holes are cut into, picked by their faces. */
const SCOPE: SelectionField<'hole'> = nameListField(
  { id: 'scope', label: 'hole.scope', hint: 'hole.scopeHint', kinds: ['face'] },
  (spec) => spec.scope,
  (spec, scope) => ({ ...spec, scope }),
  (hit, _spec, state) => pickedBody(hit, state),
);

/** Whether an angle is the full angle of a cone: above 0 and below a half turn. */
function coneAngle(angle: number): boolean {
  return angle > 0 && angle < HALF_TURN;
}

/** Whether the measures of a head are valid for themselves. Whether it is wider than the bore is the kernel's decision. */
function validHead(head: Head): boolean {
  switch (head.type) {
    case 'plain':
      return true;
    case 'counterbore':
      return head.diameter > 0 && head.depth > 0;
    case 'countersink':
      return head.diameter > 0 && coneAngle(head.angle);
  }
}

/** Whether the numbers of a thread are valid for themselves; how they fit the hole is the kernel's decision. */
function validThread(thread: CosmeticThread | null): boolean {
  return (
    thread === null ||
    (thread.majorDiameter > 0 && thread.pitch > 0 && (thread.extent.type === 'full' || thread.extent.depth > 0))
  );
}

/**
 * Whether the parameters describe holes the kernel can build: at least one point, bodies to cut into, and valid
 * measures.
 *
 * # Preconditions
 * None.
 */
export function complete(spec: HoleSpec): boolean {
  const { shape, end } = spec;
  return (
    spec.locations.length > 0 &&
    spec.scope.length > 0 &&
    shape.diameter > 0 &&
    withinRange('upToHalfTurn', shape.tipAngle) &&
    validHead(shape.head) &&
    (end.type === 'throughAll' || end.depth > 0) &&
    validThread(spec.thread)
  );
}

/**
 * The parameters of a new hole: no point yet (the page awaits them), the default diameter without a head and with the
 * standard drill point, starting where the axis enters the part, blind by the default depth, into every body of the
 * part, without a thread.
 *
 * # Preconditions
 * None.
 */
export function newHole(state: AppState): HoleSpec {
  return {
    type: 'hole',
    locations: [],
    shape: { diameter: DEFAULT_HOLE_DIAMETER, head: { type: 'plain' }, tipAngle: DEFAULT_TIP_ANGLE },
    start: 'part',
    end: { type: 'blind', depth: DEFAULT_HOLE_DEPTH },
    flip: false,
    scope: bodyNames(state),
    thread: null,
  };
}

/**
 * The faces the thread of the previewed hole lies on in the preview, in the order the kernel sends them; none while the
 * kernel has not previewed it or it has no thread.
 *
 * # Cost
 * O(threads of the preview + their faces).
 */
export function previewedThreadFaces(state: Pick<AppState, 'mode' | 'views'>): readonly NameId[] {
  const { mode } = state;
  const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
  const feature = answer?.status === 'shown' ? (answer.feature?.name ?? null) : null;
  return feature === null
    ? []
    : state.views.Preview.threads.filter((thread) => thread.feature === feature).flatMap((thread) => thread.faces);
}

/** Properties of a section of the page. */
type SectionProps = Pick<FeaturePageProps<'hole'>, 'spec' | 'change' | 'failure'>;

/**
 * The standard hole the measures of `spec` are, if any ([`presetOf`]).
 *
 * # Cost
 * That of [`presetOf`].
 */
export function standardOf(spec: HoleSpec): StandardHole | null {
  return presetOf({ diameter: spec.shape.diameter, head: spec.shape.head, thread: spec.thread });
}

/**
 * The hole made the standard hole `standard`: its bore, its head and its thread as the preset gives them
 * ([`presetMeasures`]); everything else as it was.
 *
 * # Preconditions
 * None.
 */
export function withStandard(spec: HoleSpec, standard: StandardHole): HoleSpec {
  const measures = presetMeasures(standard, spec.thread);
  return {
    ...spec,
    shape: { ...spec.shape, diameter: measures.diameter, head: measures.head },
    thread: measures.thread,
  };
}

/**
 * The presets the page offers for a hole: the standard ones, and the custom one only while the hole is custom, since
 * it is no choice but what a hole is whose measures no preset gives: a measure changed by hand makes it.
 */
function presetOptions(standard: StandardHole | null) {
  return standard === null ? PRESET_OPTIONS : PRESET_OPTIONS.filter((option) => option.value !== 'custom');
}

/** The fields of the presets: which standard hole, of which size and, for a screw that passes, of which series. */
function PresetFields({ spec, change }: Pick<SectionProps, 'spec' | 'change'>) {
  const standard = standardOf(spec);
  const choose = (preset: HolePreset) => {
    if (preset !== 'custom') {
      change(withStandard(spec, { preset, size: standard?.size ?? DEFAULT_SIZE, fit: standard?.fit ?? DEFAULT_FIT }));
    }
  };
  return (
    <>
      <ChoiceField
        label="hole.preset"
        value={standard?.preset ?? 'custom'}
        options={presetOptions(standard)}
        change={choose}
      />
      {standard !== null && (
        <ChoiceField
          label="hole.size"
          value={standard.size}
          options={sizeOptions(standard.preset)}
          change={(size) => change(withStandard(spec, { ...standard, size }))}
        />
      )}
      {standard !== null && hasFit(standard.preset) && (
        <ChoiceField
          label="hole.fit"
          value={standard.fit}
          options={FIT_OPTIONS}
          change={(fit) => change(withStandard(spec, { ...standard, fit }))}
        />
      )}
    </>
  );
}

/** The section of the shape: the preset, the head with its measures and the diameter of the bore. */
function ShapeSection({ spec, change, failure }: SectionProps) {
  const { shape } = spec;
  const { head } = shape;
  const withHead = (next: Head) => change({ ...spec, shape: { ...shape, head: next } });
  return (
    <Section title="hole.shapeSection" icon="hole">
      <PresetFields spec={spec} change={change} />
      <ChoiceField
        label="hole.head"
        value={head.type}
        options={HEAD_OPTIONS}
        change={(kind) => withHead(headOfKind(head, kind, shape.diameter))}
      />
      <MeasureField
        label="hole.diameter"
        number={{ type: 'holeDiameter' }}
        unit="length"
        value={shape.diameter}
        change={(diameter) => change({ ...spec, shape: { ...shape, diameter } })}
      />
      {head.type === 'counterbore' && (
        <>
          <MeasureField
            label="hole.counterboreDiameter"
            number={{ type: 'headDiameter' }}
            unit="length"
            value={head.diameter}
            invalid={failure !== null && HEAD_DIAMETER_FAILURES.has(failure)}
            change={(diameter) => withHead({ ...head, diameter })}
          />
          <MeasureField
            label="hole.counterboreDepth"
            number={{ type: 'headDepth' }}
            unit="length"
            value={head.depth}
            invalid={failure !== null && HEAD_DEPTH_FAILURES.has(failure)}
            change={(depth) => withHead({ ...head, depth })}
          />
        </>
      )}
      {head.type === 'countersink' && (
        <>
          <MeasureField
            label="hole.countersinkDiameter"
            number={{ type: 'headDiameter' }}
            unit="length"
            value={head.diameter}
            invalid={failure !== null && (HEAD_DIAMETER_FAILURES.has(failure) || HEAD_DEPTH_FAILURES.has(failure))}
            change={(diameter) => withHead({ ...head, diameter })}
          />
          <MeasureField
            label="hole.countersinkAngle"
            number={{ type: 'headAngle' }}
            unit="angle"
            range="belowHalfTurn"
            value={head.angle}
            change={(angle) => withHead({ ...head, angle })}
          />
        </>
      )}
    </Section>
  );
}

/**
 * The section of the extent: where the holes start, how they end, the depth with the drill point of a blind hole, and
 * the button that reverses the direction, in front of the depth or, through all, of the choice of the end.
 */
function ExtentSection({ spec, change }: SectionProps) {
  const { end, shape } = spec;
  const direction = <DirectionToggle pressed={spec.flip} change={(flip) => change({ ...spec, flip })} />;
  return (
    <Section title="hole.extentSection" icon="hole">
      <ChoiceField
        label="hole.start"
        value={spec.start}
        options={START_OPTIONS}
        change={(start) => change({ ...spec, start })}
      />
      <ChoiceField
        label="extent.label"
        value={end.type}
        options={END_OPTIONS}
        leading={end.type === 'throughAll' ? direction : undefined}
        change={(kind) => change({ ...spec, end: endOfKind(end, kind) })}
      />
      {end.type === 'blind' && (
        <>
          <MeasureField
            label="hole.depth"
            number={{ type: 'holeDepth' }}
            unit="length"
            value={end.depth}
            leading={direction}
            change={(depth) => change({ ...spec, end: { type: 'blind', depth } })}
          />
          <MeasureField
            label="hole.tipAngle"
            number={{ type: 'tipAngle' }}
            unit="angle"
            range="upToHalfTurn"
            value={shape.tipAngle}
            change={(tipAngle) => change({ ...spec, shape: { ...shape, tipAngle } })}
          />
        </>
      )}
    </Section>
  );
}

/** The faces the kernel puts the thread of the previewed hole on. */
function ThreadFaces() {
  const mode = useAppState((state) => state.mode);
  const views = useAppState((state) => state.views);
  const faces = useMemo(() => previewedThreadFaces({ mode, views }), [mode, views]);
  return <ObjectList label="hole.threadFaces" names={faces} empty="hole.threadFacesEmpty" />;
}

/** The section of the cosmetic thread: on or off, its numbers, how far it runs, and the faces it lies on. */
function ThreadSection({ spec, change, failure }: SectionProps) {
  const { thread } = spec;
  const withThread = (next: CosmeticThread | null) => change({ ...spec, thread: next });
  return (
    <Section title="hole.threadSection" icon="hole">
      <CheckField
        label="hole.thread"
        checked={thread !== null}
        change={(on) => withThread(on ? newThread(spec.shape.diameter) : null)}
      />
      {thread !== null && (
        <>
          {thread.designation !== null && <ValueRow label="hole.designation" value={thread.designation.size} />}
          <MeasureField
            label="hole.majorDiameter"
            number={{ type: 'threadDiameter' }}
            unit="length"
            value={thread.majorDiameter}
            invalid={failure !== null && MAJOR_DIAMETER_FAILURES.has(failure)}
            change={(majorDiameter) => withThread(withThreadNumbers(thread, { majorDiameter }))}
          />
          <MeasureField
            label="hole.pitch"
            number={{ type: 'threadPitch' }}
            unit="length"
            value={thread.pitch}
            change={(pitch) => withThread(withThreadNumbers(thread, { pitch }))}
          />
          <ChoiceField
            label="hole.threadExtent"
            value={thread.extent.type}
            options={EXTENT_OPTIONS}
            change={(kind) => withThread({ ...thread, extent: threadExtentOfKind(kind, spec.end) })}
          />
          {thread.extent.type === 'depth' && (
            <MeasureField
              label="hole.threadDepth"
              number={{ type: 'threadDepth' }}
              unit="length"
              value={thread.extent.depth}
              invalid={failure !== null && THREAD_DEPTH_FAILURES.has(failure)}
              change={(depth) => withThread({ ...thread, extent: { type: 'depth', depth } })}
            />
          )}
          <ThreadFaces />
        </>
      )}
    </Section>
  );
}

function HolePage({ spec, change, failure }: FeaturePageProps<'hole'>) {
  const props = { spec, change, failure };
  return (
    <>
      <Section title="hole.locationsSection" icon="point">
        <SelectionBox field={LOCATIONS} spec={spec} change={change} />
      </Section>
      <ShapeSection {...props} />
      <ExtentSection {...props} />
      <ThreadSection {...props} />
      <Section title="hole.scopeSection" icon="part">
        <SelectionBox field={SCOPE} spec={spec} change={change} />
      </Section>
    </>
  );
}

/**
 * The numbers of a hole: the diameter of the bore, its depth if it is blind, the measures of its head, the angle of the
 * drill point, and of a thread its diameter, its pitch, its depth if it does not run the full length and the share of
 * engagement of its designation.
 */
function holeNumbers(spec: HoleSpec): readonly Revived<FeatureParameter>[] {
  const { shape, end, thread } = spec;
  const numbers: Revived<FeatureParameter>[] = [{ type: 'holeDiameter' }];
  if (end.type === 'blind') {
    numbers.push({ type: 'holeDepth' });
  }
  if (shape.head.type === 'counterbore') {
    numbers.push({ type: 'headDiameter' }, { type: 'headDepth' });
  } else if (shape.head.type === 'countersink') {
    numbers.push({ type: 'headDiameter' }, { type: 'headAngle' });
  }
  numbers.push({ type: 'tipAngle' });
  if (thread !== null) {
    numbers.push({ type: 'threadDiameter' }, { type: 'threadPitch' });
    if (thread.extent.type === 'depth') {
      numbers.push({ type: 'threadDepth' });
    }
    if (thread.designation?.engagement !== undefined && thread.designation.engagement !== null) {
      numbers.push({ type: 'engagement' });
    }
  }
  return numbers;
}

/** The hole feature in the registry. */
export const HOLE_FEATURE: FeatureModule<'hole'> = {
  kind: 'hole',
  icon: 'hole',
  label: 'token.Hole',
  numbers: holeNumbers,
  fields: () => [LOCATIONS, SCOPE],
  previewable: complete,
  previewModes: true,
  kernelDecides: false,
  focus: null,
  complete,
  Page: HolePage,
  measures: HOLE_MEASURES,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'hole',
      icon: 'hole',
      label: 'token.Hole',
      tip: 'tip.hole',
      enabled: (context) => inModel(context) && hasBody(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, HOLE_FEATURE, newHole(state), null),
    }),
  ],
  defaultPreview: ghostPreview,
  toolbar: ['hole'],
  group: 'shapes',
  tabs: ON_FEATURES_TAB,
  treeMenu: [],
  placement: null,
  open: null,
};
