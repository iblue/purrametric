// The list of a check of interference and the marks of a pair's region, as the page of a part and the page of an
// assembly show them: the pairs grouped by how they meet (what they share, where they touch, what is undecided), each
// row the two solids and the volume, the contact or the error the kernel sent, and the region of the chosen pair in
// the colours of interference and contact. The kernel classifies and measures; this only lists and draws.
import type { ContactView, InterferenceRegionView, MeetingView, RegionMeshView, Revived } from '@purrametric/protocol';
import type { AnalysisMarks, MarkArea, MarkStyle, Rgba } from '@purrametric/viewer/api';
import { type ReactNode, useMemo } from 'react';

import { useNameLabel, useTranslate, useUi } from '../../context';
import { errorMessage, type NameTextOf } from '../../i18n/errors';
import { formatMeasures, type Locale, type Translate } from '../../i18n/i18n';
import { MessageText } from '../MessageText';
import { pointsOf } from './marks';

/** The colour of the region two solids share: red, translucent where nothing lies in front of it. */
const SHARED_COLOR: Rgba = [0.86, 0.13, 0.13, 0.8];

/** The colour of where two solids touch: amber, apart from the red of what they share. */
const CONTACT_COLOR: Rgba = [0.95, 0.6, 0.05, 0.9];

/** The width of a curve along which two solids touch, in CSS pixels: wider than the model's edges it lies on. */
const CONTACT_LINE_PX = 3.5;

/** The diameter of a point where two solids touch, in CSS pixels. */
const CONTACT_POINT_PX = 9;

/** The curves where two solids touch, seen faintly through the faces in front of them. */
const CONTACT_LINE: MarkStyle = { color: CONTACT_COLOR, width: CONTACT_LINE_PX, behind: 'faint' };

/** The points where two solids touch, seen faintly through the faces in front of them. */
const CONTACT_POINT: MarkStyle = { color: CONTACT_COLOR, width: CONTACT_POINT_PX, behind: 'faint' };

/** A pair of a check: of bodies of a part or of solids of occurrences, with how they meet. */
export interface MeetingPair {
  readonly meeting: Revived<MeetingView>;
}

/** The pairs of an answer by how they meet, each group in the order of the answer. */
export interface PairGroups<P extends MeetingPair> {
  readonly interferences: readonly P[];
  readonly contacts: readonly P[];
  readonly undecided: readonly P[];
}

/** The pairs of an answer by how they meet. */
export function pairGroups<P extends MeetingPair>(pairs: readonly P[]): PairGroups<P> {
  return {
    interferences: pairs.filter((pair) => pair.meeting.type === 'interference'),
    contacts: pairs.filter((pair) => pair.meeting.type === 'contact'),
    undecided: pairs.filter((pair) => pair.meeting.type === 'undecided'),
  };
}

/**
 * The marks of the region of a pair: the faces of what both share in red, translucent and seen faintly through the
 * two solids, which enclose it; the faces, curves and points where they touch in amber.
 */
export function regionMarks(region: Revived<InterferenceRegionView>): AnalysisMarks {
  return {
    lines: region.curves.map((curve) => ({ points: pointsOf(curve), style: CONTACT_LINE })),
    points: pointsOf(region.points).map((point) => ({ point, style: CONTACT_POINT })),
    areas: [
      ...region.shared.map((mesh) => regionArea(mesh, SHARED_COLOR)),
      ...region.areas.map((mesh) => regionArea(mesh, CONTACT_COLOR)),
    ],
  };
}

/** The mesh of faces of a region as an area of the marks in `color`, seen faintly through the faces in front of it. */
function regionArea(mesh: Revived<RegionMeshView>, color: Rgba): MarkArea {
  return { positions: mesh.positions, normals: mesh.normals, triangles: mesh.triangles, color, behind: 'faint' };
}

/** Where two solids touch, with the measure of its kind. */
function contactText(contact: Revived<ContactView>, locale: Locale, t: Translate): string {
  const number = (value: number) => formatMeasures(locale, [value]).join('');
  switch (contact.type) {
    case 'point':
      return t('interf.contact.point');
    case 'curve':
      return t('interf.contact.curve', { length: number(contact.length) });
    case 'area':
      return t('interf.contact.area', { area: number(contact.area) });
  }
}

/** What a row says of how its pair meets: the volume shared, where it touches, or why it is undecided. */
function meetingText(meeting: Revived<MeetingView>, locale: Locale, t: Translate, nameOf: NameTextOf): ReactNode {
  switch (meeting.type) {
    case 'interference':
      return t('interf.volume', { volume: formatMeasures(locale, [meeting.volume]).join('') });
    case 'contact':
      return contactText(meeting.contact, locale, t);
    case 'undecided':
      return <MessageText message={errorMessage(locale, meeting.error, nameOf)} />;
  }
}

/** Properties of the table of a group of pairs. */
interface PairTableProps<P extends MeetingPair> {
  readonly caption: string;
  readonly pairs: readonly P[];
  /** The text of the two solids of a pair. */
  readonly label: (pair: P) => string;
  /** What tells the pairs of a group apart: their two solids. */
  readonly pairKey: (pair: P) => string;
  readonly chosen: P | null;
  readonly choose: (pair: P | null) => void;
}

/** A group of pairs: a row per pair, the two solids and how they meet; a click chooses the pair or lets it go. */
function PairTable<P extends MeetingPair>({ caption, pairs, label, pairKey, chosen, choose }: PairTableProps<P>) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const nameOf = useNameLabel();
  return (
    <table className="interference-table">
      <caption>{caption}</caption>
      <tbody>
        {pairs.map((pair) => (
          <tr key={pairKey(pair)} aria-selected={pair === chosen} onClick={() => choose(pair === chosen ? null : pair)}>
            <th scope="row">{label(pair)}</th>
            <td className={pair.meeting.type === 'undecided' ? 'interference-problem' : undefined}>
              {meetingText(pair.meeting, locale, t, nameOf)}
            </td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

/** Properties of the list of a check. */
export interface InterferenceListProps<P extends MeetingPair> {
  /** The pairs the kernel answered, in its order. */
  readonly pairs: readonly P[];
  /** How many solids were checked. */
  readonly solids: number;
  /** Whether the check listed contacts. */
  readonly contacts: boolean;
  /** The text of the two solids of a pair. */
  readonly label: (pair: P) => string;
  /** What tells two pairs of one kind apart: their two solids, as a group lists a pair once. */
  readonly pairKey: (pair: P) => string;
  /** The pair whose region is shown, one of `pairs`; none for none. */
  readonly chosen: P | null;
  readonly choose: (pair: P | null) => void;
}

/**
 * The list of a check: the pairs that share volume (or that none does), those that touch where contacts were asked
 * for (or that none does), and the undecided ones, each group a table whose rows choose their pair.
 */
export function InterferenceList<P extends MeetingPair>({
  pairs,
  solids,
  contacts,
  label,
  pairKey,
  chosen,
  choose,
}: InterferenceListProps<P>) {
  const t = useTranslate();
  const groups = useMemo(() => pairGroups(pairs), [pairs]);
  const table = (caption: string, group: readonly P[]) => (
    <PairTable caption={caption} pairs={group} label={label} pairKey={pairKey} chosen={chosen} choose={choose} />
  );
  return (
    <>
      {groups.interferences.length === 0 ? (
        <p className="evaluate-hint">{t('interf.none', { count: solids })}</p>
      ) : (
        table(t('interf.group.interferences', { count: groups.interferences.length }), groups.interferences)
      )}
      {contacts && groups.contacts.length === 0 && <p className="evaluate-hint">{t('interf.noContacts')}</p>}
      {groups.contacts.length !== 0 &&
        table(t('interf.group.contacts', { count: groups.contacts.length }), groups.contacts)}
      {groups.undecided.length !== 0 &&
        table(t('interf.group.undecided', { count: groups.undecided.length }), groups.undecided)}
    </>
  );
}
