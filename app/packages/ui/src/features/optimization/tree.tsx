// The page sections and the corresponding groups in feature history use the same order,
// first pick, summary and labels. Individual rows can activate a particular selection.

import type { NameId } from '@purrametric/protocol';
import { useState, type ComponentProps } from 'react';

import { TreeRow } from '../../components/TreeRow';
import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { FieldChoices, fieldNumber } from '../../evaluate/structural';
import type { MessageKey } from '../../i18n/i18n';
import type { IconName } from '../../icons';
import { displayValue } from '../expression';
import type { FeatureModule } from '../feature-module';
import type { Axis } from '../pattern';
import { loadKind } from './constraints';
import type { Magnitude, Shape, Spec, Triple } from './definition';
import { massShare } from './results';
import { SOURCE, fixtureField, loadField, regionField, shapeField } from './selection';
import { materialName, useBudgetLabel } from './setup';

/** One expandable set of parameters, in page order. */
export type Section = 'setup' | 'material' | 'regions' | 'shapes' | 'fixtures' | 'loads' | 'limits';

interface Item {
  readonly label: MessageKey;
  readonly text: string;
  readonly field?: string;
}

interface Group {
  readonly id: Section;
  readonly icon: IconName;
  readonly summary: string;
  readonly items: readonly Item[];
  readonly missing?: boolean;
}

/** All selected options, in their original engineering units. */
export function useGroups({ study: s }: Spec): readonly Group[] {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const object = useNameLabel();
  const number = (x: number) => fieldNumber(locale, x);
  const value = (n: number, unit: MessageKey) => t('opt.value', { value: number(n), unit: t(unit) });
  const quantity = (m: Magnitude) => value(m.value, `opt.unit.${m.unit}`);
  const vector = (v: Triple) => t('opt.vectorValue', { x: number(v[0]), y: number(v[1]), z: number(v[2]) });
  const list = (strings: readonly string[]) => new Intl.ListFormat(locale, { type: 'unit' }).format(strings);
  const names = (ids: readonly NameId[]) => list(ids.map(object));
  const axis = (a: Axis) =>
    a.type === 'base' ? t(`pattern.worldAxis.${a.axis}`) : object(a.type === 'on' ? a.reference : a.dimension);
  const shapeText = (shape: Shape) => {
    switch (shape.type) {
      case 'mirror':
        return shape.plane.type === 'base' ? t(`plane.${shape.plane.plane}`) : object(shape.plane.reference);
      case 'rotation':
        return t('opt.repeat', { count: number(shape.count), axis: axis(shape.axis) });
      case 'print':
      case 'extrude': {
        const d = shape.direction;
        const direction =
          d.type === 'vector' ? vector(d.vector) : d.flip ? t('opt.reversed', { axis: axis(d.axis) }) : axis(d.axis);
        return shape.type === 'print'
          ? list([direction, value(displayValue('angle', shape.overhang), 'unit.deg')])
          : direction;
      }
    }
  };
  const e = s.elasticity;
  const duration = useBudgetLabel(s.timeSeconds);
  const source = s.source === null ? t('opt.select') : object(s.source);
  const stiffness: Item[] =
    e.type === 'isotropic'
      ? [
          { label: 'opt.young', text: value(e.young, 'opt.unit.megapascal') },
          { label: 'opt.poisson', text: number(e.poisson) },
        ]
      : [
          { label: 'opt.build', text: vector(e.build) },
          { label: 'opt.bead', text: vector(e.bead) },
          { label: 'opt.moduli', text: vector(e.young) },
          { label: 'opt.shear', text: vector(e.shear) },
          { label: 'opt.poisson', text: vector(e.poisson) },
        ];
  return [
    {
      id: 'setup',
      icon: 'solidBody',
      summary: source,
      missing: s.source === null,
      items: [
        { label: 'opt.source', text: source, field: SOURCE.id },
        { label: 'opt.objective', text: t('opt.stiffness') },
        { label: 'opt.time', text: duration },
        { label: 'opt.loss', text: value(s.stiffnessLoss, 'unit.percent') },
        {
          label: 'opt.minimumFeature',
          text: s.minimumFeature === null ? t('opt.autoFeature') : value(s.minimumFeature, 'unit.mm'),
        },
      ],
    },
    {
      id: 'material',
      icon: 'massProperties',
      summary: t(materialName(s)),
      items: [
        { label: 'opt.law', text: t(`opt.${e.type}`) },
        { label: 'opt.density', text: value(s.density, 'opt.kgM3') },
        { label: 'opt.strength', text: value(s.strength, 'opt.unit.megapascal') },
        ...stiffness,
      ],
    },
    {
      id: 'regions',
      icon: 'operationIntersect',
      summary: number(s.regions.length),
      missing: s.regions.some((r) => (r.type === 'bodies' ? r.bodies : r.faces).length === 0),
      items: s.regions.map((r, i) => ({
        field: regionField(i, r).id,
        label: r.keep ? 'opt.keepIn' : 'opt.keepOut',
        text: r.type === 'bodies' ? names(r.bodies) : list([names(r.faces), value(r.offset, 'unit.mm')]),
      })),
    },
    {
      id: 'shapes',
      icon: 'mirror',
      summary: number(s.shapes.length),
      items: s.shapes.map((shape, i) => {
        const field = shapeField(i, shape);
        return { ...(field && { field: field.id }), label: `opt.${shape.type}`, text: shapeText(shape) };
      }),
    },
    {
      id: 'fixtures',
      icon: 'fix',
      summary: number(s.fixtures.length),
      missing: s.fixtures.length === 0 || s.fixtures.some((f) => f.length === 0),
      items: s.fixtures.map((f, i) => ({ label: 'opt.fixed', text: names(f), field: fixtureField(i).id })),
    },
    {
      id: 'loads',
      icon: 'moveFace',
      summary: number(s.loads.length),
      missing:
        s.loads.length === 0 ||
        s.loads.some(
          (l) =>
            l.faces.length === 0 || l.magnitude.value === 0 || (l.loading.type === 'circle' && l.loading.edge === null),
        ),
      items: s.loads.map((l, i) => {
        const a = l.loading;
        const direction =
          a.type === 'circle'
            ? a.edge === null
              ? t('opt.circle')
              : object(a.edge)
            : a.type === 'force' || a.type === 'torque'
              ? vector(a.vector)
              : t('opt.normal');
        return {
          field: loadField(i, l).id,
          label: `opt.${loadKind(l)}`,
          text: list([quantity(l.magnitude), direction, names(l.faces)]),
        };
      }),
    },
    {
      id: 'limits',
      icon: 'dimension',
      summary: number(s.limits.length),
      items: s.limits.map((l) => ({ label: `opt.max.${l.type}`, text: quantity(l.maximum) })),
    },
  ];
}

type TreeDetails = NonNullable<FeatureModule<'optimizeTopology'>['TreeDetails']>;

/** An expandable branch for each group. A double click on a row opens the corresponding settings. */
export const StudyTree: TreeDetails = ({ feature, depth, edit }) => {
  return feature.spec.type === 'optimizeTopology' ? (
    <Branches feature={feature} depth={depth} edit={edit} spec={feature.spec} />
  ) : null;
};

const Branches: TreeDetailsWithSpec = ({ feature, depth, edit, spec }) => {
  const groups = useGroups(spec);
  const [open, setOpen] = useState<readonly Section[]>([]);
  const t = useTranslate();
  const locale = useUi((s) => s.locale);
  const report = feature.optimization;
  const cages = feature.optimizationCages;
  const { app } = useUiContext();
  const editing = useAppState((state) => state.mode.kind === 'model');
  const openCage = (thickness = false) => {
    if (app.store.getState().mode.kind === 'model') void app.actions.openSubd(feature.name, thickness);
  };
  return (
    <>
      {groups.map(({ id, items, summary, icon }) => {
        const expanded = items.length > 0 ? open.includes(id) : undefined;
        const title = t(`opt.${id}`);
        const toggle = () => setOpen(expanded ? open.filter((s) => s !== id) : [...open, id]);
        const first = items.find((item) => item.field !== undefined)?.field ?? null;
        return (
          <div key={id} role="group" aria-label={title}>
            <TreeRow
              depth={depth}
              text={title}
              icon={icon}
              note={{ text: summary, tip: summary }}
              expanded={expanded}
              onToggle={expanded === undefined ? undefined : toggle}
              onClick={expanded === undefined ? () => edit(id, first) : toggle}
              onDoubleClick={() => edit(id, first)}
            />
            {expanded &&
              items.map((item, index) => {
                const text = t(item.label);
                return (
                  <TreeRow
                    // Identical limits and shape constraints have only their position in this group.
                    // oxlint-disable-next-line react/no-array-index-key
                    key={index}
                    icon="edit"
                    depth={depth + 1}
                    text={text}
                    note={{ text: item.text, tip: item.text }}
                    onClick={() => edit(id, item.field ?? null)}
                  />
                );
              })}
          </div>
        );
      })}
      {spec.study.deferred && (
        <TreeRow depth={depth} icon="edit" text={t('opt.unfinished')} onClick={() => edit('setup', null)} />
      )}
      {(report || cages) && (
        <div className="opt-tree-result" role="group" aria-label={t('opt.result')}>
          <TreeRow
            icon="subd"
            depth={depth}
            text={t(cages?.edited ? 'opt.edited' : 'opt.result')}
            note={
              report
                ? { text: massShare(locale, report.mass, report.best.originalMass), tip: t('opt.sourceMass') }
                : null
            }
            onDoubleClick={cages && editing ? () => openCage() : undefined}
          />
          {cages && editing && (
            <>
              <TreeRow
                icon="edit"
                depth={depth + 1}
                text={t(cages.thickness ? 'opt.editProfile' : 'command.editSubd')}
                onClick={() => openCage()}
              />
              {cages.thickness && (
                <TreeRow icon="edit" depth={depth + 1} text={t('opt.editThickness')} onClick={() => openCage(true)} />
              )}
            </>
          )}
          {report && cages?.edited && <p className="pm-note">{t('opt.analyzedEdit')}</p>}
          {report && <FieldChoices feature={feature.name} />}
        </div>
      )}
    </>
  );
};

type TreeDetailsWithSpec = (
  props: ComponentProps<TreeDetails> & {
    readonly spec: Spec;
  },
) => React.JSX.Element;
