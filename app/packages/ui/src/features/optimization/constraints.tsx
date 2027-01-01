// Repeatable material, shape, fixture, load and response constraints of a study.

import { useTranslate, useUiContext } from '../../context';
import { PERCENT_PER_SHARE, RIGHT_ANGLE } from '../expression';
import { ChoiceField, MeasureField, SelectionBox, WholeNumberField } from '../fields';
import { WorldAxisField } from '../pattern';
import {
  type Load,
  type Limit,
  type Region,
  type Shape,
  INITIAL_OFFSET,
  LIMIT_UNITS,
  Z_AXIS,
  changed,
  loadUnits,
  newLimit,
  newLoad,
  newShape,
} from './definition';
import { Add, Components, type Editor, Entry, Quantity } from './inputs';
import { circleField, fixtureField, loadField, regionField, shapeField } from './selection';

/** A set of masking solids or an offset about source Faces. */
export function Regions({ spec, change }: Editor) {
  const { ui } = useUiContext();
  const t = useTranslate();
  const { regions } = spec.study;
  const add = (keep: boolean) => {
    const region: Region = { type: 'faces', keep, faces: [], offset: INITIAL_OFFSET };
    change(changed(spec, { regions: [...regions, region] }));
    ui.setState({ activeField: regionField(regions.length, region).id });
  };
  return (
    <>
      <div className="pm-note">{t('opt.masksNote')}</div>
      {regions.map((r, i) => {
        const set = (next: Region) => change(changed(spec, { regions: regions.with(i, next) }));
        const field = regionField(i, r);
        return (
          <Entry
            key={field.id}
            index={i}
            title={r.keep ? 'opt.keepIn' : 'opt.keepOut'}
            remove={() => change(changed(spec, { regions: regions.toSpliced(i, 1) }))}
          >
            <ChoiceField
              label="opt.condition"
              value={r.keep ? 'keep' : 'exclude'}
              options={[
                { value: 'keep', label: 'opt.keepIn' },
                { value: 'exclude', label: 'opt.keepOut' },
              ]}
              change={(type) => set({ ...r, keep: type === 'keep' })}
            />
            <ChoiceField
              label="opt.selectBy"
              value={r.type}
              options={[
                { value: 'faces', label: 'opt.offsetFaces' },
                { value: 'bodies', label: 'opt.bodies' },
              ]}
              change={(type) => {
                set(
                  type === 'bodies'
                    ? { type, keep: r.keep, bodies: [] }
                    : { type, keep: r.keep, faces: [], offset: INITIAL_OFFSET },
                );
                ui.setState({ activeField: field.id });
              }}
            />
            <SelectionBox field={field} spec={spec} change={change} />
            {r.type === 'faces' && (
              <MeasureField
                label="opt.offset"
                unit="length"
                value={r.offset}
                change={(offset) => set({ ...r, offset })}
              />
            )}
          </Entry>
        );
      })}
      <div className="pm-buttons">
        <Add label="opt.addKeepIn" run={() => add(true)} />
        <Add label="opt.addKeepOut" run={() => add(false)} />
      </div>
    </>
  );
}

/** A single repeat would impose no symmetry. */
const MIN_SECTORS = 2;
/** Maximum number exactly representable by the unsigned count on the wire. */
const MAX_COUNT = 2 ** 32 - 1;
const SHAPES = ['mirror', 'rotation', 'extrude', 'print'] as const;

/** A selected base plane or model plane, axis or vector, with its world-space diagram. */
function ShapeRows({
  spec,
  change,
  shape,
  index,
  set,
}: Editor & {
  readonly shape: Shape;
  readonly index: number;
  readonly set: (next: Shape) => void;
}) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const field = shapeField(index, shape);
  const pick = field && <SelectionBox field={field} spec={spec} change={change} />;
  if (shape.type === 'mirror') {
    return (
      <>
        <ChoiceField
          label="opt.plane"
          value={shape.plane.type === 'base' ? shape.plane.plane : 'on'}
          options={[
            { value: 'Top', label: 'plane.Top' },
            { value: 'Front', label: 'plane.Front' },
            { value: 'Right', label: 'plane.Right' },
            { value: 'on', label: 'opt.pickedPlane' },
          ]}
          change={(plane) => {
            if (plane === 'on') ui.setState({ activeField: field?.id ?? null });
            else set({ ...shape, plane: { type: 'base', plane } });
          }}
        />
        {pick}
      </>
    );
  }
  if (shape.type === 'rotation') {
    return (
      <>
        <WorldAxisField axis={shape.axis} setWorldAxis={(axis) => set({ ...shape, axis: { type: 'base', axis } })} />
        {pick}
        <WholeNumberField
          label="opt.sectors"
          min={MIN_SECTORS}
          max={MAX_COUNT}
          value={shape.count}
          change={(count) => set({ ...shape, count })}
        />
        <div className="pm-note">{t('opt.rotationNote', { count: shape.count })}</div>
      </>
    );
  }
  const d = shape.direction;
  return (
    <>
      <ChoiceField
        label="opt.direction"
        value={d.type}
        options={[
          { value: 'axis', label: 'opt.axisPlane' },
          { value: 'vector', label: 'opt.vector' },
        ]}
        change={(type) => {
          const next: Shape = {
            ...shape,
            direction: type === 'axis' ? { type, axis: Z_AXIS, flip: false } : { type, vector: [0, 0, 1] },
          } as const;
          set(next);
          ui.setState({ activeField: shapeField(index, next)?.id ?? null });
        }}
      />
      {d.type === 'vector' ? (
        <Components
          label="opt.vector"
          values={d.vector}
          change={(vector) => set({ ...shape, direction: { ...d, vector } })}
        />
      ) : (
        <>
          <WorldAxisField
            axis={d.axis}
            flip={d.flip}
            setFlip={(flip) => set({ ...shape, direction: { ...d, flip } })}
            setWorldAxis={(axis) => set({ ...shape, direction: { ...d, axis: { type: 'base', axis } } })}
          />
          {pick}
        </>
      )}
      {shape.type === 'print' && (
        <MeasureField
          label="opt.overhang"
          unit="angle"
          range="nonNegative"
          invalid={shape.overhang >= RIGHT_ANGLE}
          value={shape.overhang}
          change={(overhang) => set({ ...shape, overhang })}
        />
      )}
      <div className="pm-note">{t(shape.type === 'print' ? 'opt.printNote' : 'opt.extrudeNote')}</div>
    </>
  );
}

/** Symmetries and manufacturing constraints. */
export function Shapes({ spec, change }: Editor) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const { shapes } = spec.study;
  return (
    <>
      {shapes.map((shape, i) => {
        const set = (next: Shape) => change(changed(spec, { shapes: shapes.with(i, next) }));
        // Shapes may repeat with the same references. Their position identifies them in the study.
        return (
          <Entry
            // oxlint-disable-next-line react/no-array-index-key
            key={i}
            index={i}
            title={`opt.${shape.type}`}
            remove={() => change(changed(spec, { shapes: shapes.toSpliced(i, 1) }))}
          >
            <ShapeRows spec={spec} change={change} shape={shape} index={i} set={set} />
          </Entry>
        );
      })}
      <div className="pm-note">{t('opt.addShape')}</div>
      <div className="opt-options">
        {SHAPES.map((type) => (
          <Add
            key={type}
            label={`opt.${type}`}
            run={() => {
              const next = newShape(type);
              change(changed(spec, { shapes: [...shapes, next] }));
              ui.setState({ activeField: null });
            }}
          />
        ))}
      </div>
    </>
  );
}

/** The translational degrees of freedom of a fixed Face are all zero. */
export function Fixtures({ spec, change }: Editor) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const { fixtures } = spec.study;
  return (
    <>
      <div className="pm-note">{t('opt.fixedNote')}</div>
      {fixtures.map((_, i) => (
        <Entry
          key={fixtureField(i).id}
          index={i}
          title="opt.fixture"
          remove={() => change(changed(spec, { fixtures: fixtures.toSpliced(i, 1) }))}
        >
          <SelectionBox field={fixtureField(i)} spec={spec} change={change} />
        </Entry>
      ))}
      <Add
        label="opt.addFixture"
        run={() => {
          change(changed(spec, { fixtures: [...fixtures, []] }));
          ui.setState({ activeField: fixtureField(fixtures.length).id });
        }}
      />
    </>
  );
}

type LoadKind = 'force' | 'pressure' | 'torque';

/** Common title for the two ways of specifying a force or moment. */
export function loadKind(load: Load): LoadKind {
  switch (load.loading.type) {
    case 'normal':
    case 'force':
      return 'force';
    case 'pressure':
      return 'pressure';
    case 'circle':
    case 'torque':
      return 'torque';
  }
}

/** All loads act simultaneously. The field obtains its Faces strictly from the source Body. */
export function Loads({ spec, change }: Editor) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const { loads } = spec.study;
  return (
    <>
      <div className="pm-note">{t('opt.loadNote')}</div>
      {loads.map((load, i) => {
        const kind = loadKind(load);
        const action = load.loading;
        const set = (next: Load) => change(changed(spec, { loads: loads.with(i, next) }));
        const field = loadField(i, load);
        const choose = (type: Load['loading']['type']) => {
          set(newLoad(type, load));
          ui.setState({ activeField: type === 'circle' ? circleField(i).id : field.id });
        };
        return (
          <Entry
            key={field.id}
            index={i}
            title={`opt.${kind}`}
            remove={() => change(changed(spec, { loads: loads.toSpliced(i, 1) }))}
          >
            <ChoiceField
              label="opt.load"
              value={kind}
              options={[
                { value: 'force', label: 'opt.force' },
                { value: 'pressure', label: 'opt.pressure' },
                { value: 'torque', label: 'opt.torque' },
              ]}
              change={choose}
            />
            {kind === 'force' && (
              <ChoiceField
                label="opt.direction"
                value={action.type}
                options={[
                  { value: 'force', label: 'opt.vector' },
                  { value: 'normal', label: 'opt.normal' },
                ]}
                change={choose}
              />
            )}
            {kind === 'torque' && (
              <ChoiceField
                label="opt.direction"
                value={action.type}
                options={[
                  { value: 'torque', label: 'opt.vector' },
                  { value: 'circle', label: 'opt.circle' },
                ]}
                change={choose}
              />
            )}
            <SelectionBox field={field} spec={spec} change={change} />
            {action.type === 'circle' && <SelectionBox field={circleField(i)} spec={spec} change={change} />}
            {(action.type === 'force' || action.type === 'torque') && (
              <Components
                label="opt.vector"
                values={action.vector}
                change={(vector) => set({ ...load, loading: { ...action, vector } })}
              />
            )}
            <Quantity
              label="opt.magnitude"
              measure={load.magnitude}
              units={loadUnits(action.type)}
              signed
              invalid={load.magnitude.value === 0}
              change={(magnitude) => set({ ...load, magnitude })}
            />
            <div className="pm-note">{t(`opt.sense.${action.type}`)}</div>
          </Entry>
        );
      })}
      <Add
        label="opt.addLoad"
        run={() => {
          const next = newLoad('force');
          change(changed(spec, { loads: [...loads, next] }));
          ui.setState({ activeField: loadField(loads.length, next).id });
        }}
      />
    </>
  );
}

const LIMITS = ['mass', 'stress', 'displacement'] as const;

/** Independent upper bounds. Percent stress uses the selected material's tensile strength. */
export function Limits({ spec, change }: Editor) {
  const t = useTranslate();
  const { limits } = spec.study;
  return (
    <>
      {limits.some((limit) => limit.type !== 'mass') && <div className="pm-note">{t('opt.sizeForLoads')}</div>}
      {limits.map((limit, i) => {
        const set = (next: Limit) => change(changed(spec, { limits: limits.with(i, next) }));
        const percent = limit.maximum.unit === 'percent';
        // A limit is identified by its position, including when several bound the same quantity.
        return (
          <Entry
            // oxlint-disable-next-line react/no-array-index-key
            key={i}
            index={i}
            title={`opt.max.${limit.type}`}
            remove={() => change(changed(spec, { limits: limits.toSpliced(i, 1) }))}
          >
            <Quantity
              label="opt.maximum"
              units={LIMIT_UNITS[limit.type]}
              measure={limit.maximum}
              invalid={percent && limit.maximum.value > PERCENT_PER_SHARE}
              change={(maximum) => set({ ...limit, maximum })}
            />
            {percent && <div className="pm-note">{t(limit.type === 'mass' ? 'opt.massBasis' : 'opt.stressBasis')}</div>}
          </Entry>
        );
      })}
      <div className="pm-note">{t('opt.addLimit')}</div>
      <div className="pm-buttons">
        {LIMITS.map((type) => (
          <Add
            key={type}
            label={`opt.max.${type}`}
            run={() => change(changed(spec, { limits: [...limits, newLimit(type)] }))}
          />
        ))}
      </div>
    </>
  );
}
