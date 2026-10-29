import { mkdtemp, readdir, readFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';

import { describe, expect, it } from 'vitest';

import { bugReportRequest, reportName, writeReport } from './bug-reports.ts';

describe('bug reports', () => {
  it('names a report by the local time it was made', () => {
    expect(reportName(new Date(2026, 9, 6, 9, 5, 3))).toBe('2026-10-06-090503');
  });

  it('reads a report and nothing else', () => {
    const object = { kind: 'face', id: 3, name: 'Face', note: 'here', fields: [{ label: 'id', value: 'FaceId(1)' }] };
    const report = {
      note: 'n',
      part: '{}',
      attempted: null,
      unopened: null,
      kernelBugs: [2],
      objects: [object],
      context: { a: 1 },
    };
    expect(bugReportRequest(report)).toEqual(report);
    expect(bugReportRequest({ ...report, unopened: 'U' })).toEqual({ ...report, unopened: 'U' });
    expect(bugReportRequest({ ...report, objects: [{ ...object, note: 1 }] })).toBeNull();
    expect(bugReportRequest({ ...report, attempted: 3 })).toBeNull();
    expect(bugReportRequest({ ...report, unopened: 3 })).toBeNull();
    expect(bugReportRequest({ ...report, kernelBugs: [-1] })).toBeNull();
    expect(bugReportRequest('x')).toBeNull();
  });

  it('writes the parts and the report into a directory of its own, also twice in a second', async () => {
    const reports = join(await mkdtemp(join(tmpdir(), 'pm-reports-')), 'bug-reports');
    const date = new Date(2026, 9, 26, 14, 30, 5);
    const report = {
      note: 'extrude fails',
      part: 'P',
      attempted: 'A',
      unopened: 'U',
      kernelBugs: [],
      objects: [{ kind: 'edge', id: 5, name: 'Edge', note: 'too short', fields: [] }],
      context: { mode: 'x' },
    };
    const first = await writeReport(reports, report, date);
    const second = await writeReport(reports, { ...report, attempted: null, unopened: null }, date);
    expect(first).toBe(join(reports, '2026-10-26-143005'));
    expect(second).toBe(join(reports, '2026-10-26-143005-2'));
    expect((await readdir(first)).toSorted()).toEqual([
      'attempted.part.json',
      'part.part.json',
      'report.json',
      'unopened.part.json',
    ]);
    expect((await readdir(second)).toSorted()).toEqual(['part.part.json', 'report.json']);
    expect(await readFile(join(first, 'attempted.part.json'), 'utf8')).toBe('A');
    expect(await readFile(join(first, 'unopened.part.json'), 'utf8')).toBe('U');
    const written: unknown = JSON.parse(await readFile(join(first, 'report.json'), 'utf8'));
    expect(written).toMatchObject({
      note: 'extrude fails',
      attempted: true,
      unopened: true,
      objects: [{ kind: 'edge', note: 'too short' }],
      context: { mode: 'x' },
    });
  });
});
