// @vitest-environment jsdom
import { act, cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import type { FaceAnalysis } from '@purrametric/viewer/api';

import { translate } from '../../i18n/i18n';
import { EVALUATE_SETTINGS_KEY, parseEvaluateSettings } from '../../evaluate/settings';
import {
  answer,
  barCommand,
  CONTINUITY_EDGES,
  finerFaceAnswer,
  MemoryPreferences,
  renderShell,
  SECOND_SOLID,
  THIRD_SOLID,
  threeSolidsAnswer,
  ViewerDouble,
} from '../shell.fixture';
import { pairGroups, regionMarks } from './InterferenceList';
import { pointsOf } from './marks';

afterEach(cleanup);

/** Starts the shell in English on the Evaluate tab with a viewer double and opens a tool by its command. */
async function openTool(label: string, options: Parameters<typeof renderShell>[0] = {}) {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ languages: ['en'], viewer, ...options });
  await waitFor(() => expect(rendered.app.store.getState().part).not.toBeNull());
  await waitFor(() => expect(viewer.calls).toContain('enableNavigation'));
  fireEvent.click(screen.getByRole('tab', { name: translate('en', 'tab.evaluate') }));
  fireEvent.click(barCommand(label));
  return { ...rendered, viewer };
}

/** Presses a key that no field takes. */
function press(key: string): void {
  act(() => void fireEvent.keyDown(window, { key }));
}

describe('section view', () => {
  it('cuts along a base plane through the middle of the model, reverses, and stays on until switched off', async () => {
    const { viewer } = await openTool('Section view');
    // The test kernel knows only the right plane; the section starts on the front plane, which it cannot cut along.
    expect(screen.getByRole('radio', { name: 'Front' }).getAttribute('aria-checked')).toBe('true');
    expect(viewer.section).toBeNull();
    fireEvent.click(screen.getByRole('radio', { name: 'Right' }));
    // The right plane's normal is x; the box of the model reaches from 0 to 10 along it.
    await waitFor(() => expect(viewer.section).toEqual({ normal: [1, 0, 0], offset: 5 }));
    fireEvent.click(screen.getByRole('button', { name: 'Keep the other side' }));
    await waitFor(() => expect(viewer.section?.normal[0]).toBe(-1));
    expect(viewer.section?.offset).toBe(-5);
    // Closing the tool keeps the cut, and the view names it with a switch.
    fireEvent.click(screen.getByRole('button', { name: 'Section view' }));
    expect(viewer.section).not.toBeNull();
    const chip = screen.getByText('Section view', { selector: '.hud-chip' });
    fireEvent.click(within(chip).getByRole('button', { name: 'Switch off' }));
    await waitFor(() => expect(viewer.section).toBeNull());
    // Switched on again, the section comes back where it was.
    fireEvent.click(screen.getByRole('button', { name: 'Section view' }));
    await waitFor(() => expect(viewer.section?.normal[0]).toBe(-1));
    expect(viewer.section?.offset).toBe(-5);
  });
});

/** The values an analysis colours the faces by, by face; none for one of another kind. */
function valuesOf(analysis: FaceAnalysis | null): ReadonlyMap<number, unknown> {
  return analysis?.kind === 'curvature' ? analysis.values : normalsOf(analysis);
}

describe('the maps after a zoom', () => {
  it.each([
    ['Curvature', 'curvatureMap'],
    ['Zebra stripes', 'normalMap'],
    ['Draft analysis', 'normalMap'],
  ] as const)('%s keeps its colours and its meshes until those of the finer meshes are there', async (label, map) => {
    const { app, viewer, transport } = await openTool(label);
    await waitFor(() => expect([...valuesOf(viewer.analysis).keys()]).toEqual([15]));
    const before = valuesOf(viewer.analysis).get(15);
    const shown = () => viewer.views.at(-1)?.Main.faces.get(15);
    const coarse = shown();
    const set = viewer.views.length;
    transport.setScript((request) =>
      request.body.type === 'refresh'
        ? finerFaceAnswer()
        : request.body.type === map
          ? { kind: 'hold', answer: answer(request) }
          : answer(request),
    );
    act(() => app.actions.setPixelSize(0.1));
    // The finer mesh has come, its map has not: the view has taken neither.
    await waitFor(() => expect(transport.requestsOf(map)).toHaveLength(2));
    await waitFor(() => expect(transport.holding).toBe(true));
    const finer = app.store.getState().views.Main.faces.get(15);
    expect(finer).not.toBe(coarse);
    expect(viewer.views.slice(set).every((views) => views.Main.faces.get(15) === coarse)).toBe(true);
    expect(valuesOf(viewer.analysis).get(15)).toBe(before);
    act(() => transport.release());
    await waitFor(() => expect(shown()).toBe(finer));
    expect(valuesOf(viewer.analysis).get(15)).not.toBe(before);
    expect([...valuesOf(viewer.analysis).keys()]).toEqual([15]);
    // Without an analysis the view shows the meshes as they come.
    fireEvent.click(screen.getByRole('switch', { name: 'Show in the view' }));
    transport.setScript((request) => (request.body.type === 'refresh' ? finerFaceAnswer() : answer(request)));
    act(() => app.actions.setPixelSize(0.001));
    await waitFor(() => expect(app.store.getState().views.Main.faces.get(15)).not.toBe(finer));
    await waitFor(() => expect(shown()).toBe(app.store.getState().views.Main.faces.get(15)));
  });
});

/** The normals an analysis colours by; none for one that colours by something else. */
function normalsOf(analysis: FaceAnalysis | null): ReadonlyMap<number, unknown> {
  return analysis?.kind === 'zebra' || analysis?.kind === 'draft' ? analysis.normals : new Map();
}

describe('zebra stripes', () => {
  it('colours the faces by stripes of the settings, one analysis at a time', async () => {
    const { viewer, transport } = await openTool('Zebra stripes');
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'zebra', mode: 'world', stripes: 24 }));
    // The stripes follow the normals of the surface, which the kernel gives for the meshes shown.
    expect(transport.requestsOf('normalMap')).toEqual([{ type: 'normalMap', view: 'Main', faces: [] }]);
    await waitFor(() => expect([...normalsOf(viewer.analysis).keys()]).toEqual([15]));
    fireEvent.change(screen.getByLabelText('Number of stripes'), { target: { value: '32' } });
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'zebra', stripes: 32 }));
    fireEvent.click(screen.getByRole('radio', { name: 'View' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'zebra', mode: 'view' }));
    // Another analysis replaces it.
    fireEvent.click(barCommand('Draft analysis'));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'draft', pull: [0, 0, 1] }));
    // It colours by the same normals.
    expect([...normalsOf(viewer.analysis).keys()]).toEqual([15]);
    expect(transport.requestsOf('normalMap')).toHaveLength(1);
    fireEvent.click(screen.getByRole('switch', { name: 'Show in the view' }));
    await waitFor(() => expect(viewer.analysis).toBeNull());
  });
});

describe('contour lines', () => {
  it('lie at an automatic distance until the user sets one, along the direction or the view', async () => {
    const { viewer } = await openTool('Contour lines');
    await waitFor(() =>
      expect(viewer.analysis).toMatchObject({ kind: 'contours', axis: [0, 0, 1], strongEvery: 5, color: null }),
    );
    const distance = viewer.analysis?.kind === 'contours' ? viewer.analysis.distance : null;
    expect(screen.getByRole('checkbox', { name: 'Distance from the size' })).toHaveProperty('checked', true);
    fireEvent.change(screen.getByLabelText('Distance'), { target: { value: '0.3' } });
    fireEvent.blur(screen.getByLabelText('Distance'));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ distance: 0.3 }));
    fireEvent.click(screen.getByRole('checkbox', { name: 'Distance from the size' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ distance }));
    fireEvent.click(screen.getByRole('radio', { name: 'View' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ axis: 'view' }));
  });

  it('take the colour and the stronger lines of the settings, and show the legend of their bands', async () => {
    const { viewer } = await openTool('Contour lines');
    fireEvent.click(screen.getByRole('checkbox', { name: 'Stronger lines' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ strongEvery: 0 }));
    expect(screen.queryByLabelText('Every')).toBeNull();
    fireEvent.click(screen.getByRole('checkbox', { name: 'Colour by the face' }));
    fireEvent.change(screen.getByLabelText('Colour'), { target: { value: '#ff0000' } });
    await waitFor(() => expect(viewer.analysis).toMatchObject({ color: [1, 0, 0] }));
    expect(screen.queryByRole('figure', { name: 'Colours of the heights' })).toBeNull();
    fireEvent.click(screen.getByRole('checkbox', { name: 'Bands by height' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ banded: true }));
    expect(screen.getByRole('figure', { name: 'Colours of the heights' })).toBeDefined();
  });
});

describe('the sides of the faces', () => {
  it('are shown with their legend and switched off in the panel', async () => {
    const { viewer } = await openTool('Sides');
    await waitFor(() => expect(viewer.analysis).toEqual({ kind: 'sides' }));
    expect(screen.getByText('Back')).toBeDefined();
    fireEvent.click(screen.getByRole('switch', { name: 'Show in the view' }));
    await waitFor(() => expect(viewer.analysis).toBeNull());
  });
});

describe('the keys of the displays', () => {
  it('switch each on and off from another tab, one at a time', async () => {
    const viewer = new ViewerDouble();
    const { app } = renderShell({ languages: ['en'], viewer });
    await waitFor(() => expect(app.store.getState().part).not.toBeNull());
    await waitFor(() => expect(viewer.calls).toContain('enableNavigation'));
    press('z');
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'zebra' }));
    press('h');
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'contours' }));
    press('i');
    await waitFor(() => expect(viewer.analysis).toEqual({ kind: 'sides' }));
    press('i');
    await waitFor(() => expect(viewer.analysis).toBeNull());
  });
});

describe('draft analysis', () => {
  it('takes the pull direction from the selected object, as the kernel tells it', async () => {
    const { app, viewer, transport } = await openTool('Draft analysis');
    await act(async () => app.actions.select([13]));
    fireEvent.click(screen.getByRole('button', { name: 'Take from the selection' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'draft', pull: [0, 1, 0] }));
    expect(transport.requestsOf('direction')).toEqual([
      { type: 'direction', view: 'Main', target: { type: 'object', object: 13 } },
    ]);
    fireEvent.click(screen.getByRole('radio', { name: 'X' }));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ pull: [1, 0, 0] }));
  });
});

describe('curvature map', () => {
  it('asks the kernel for the curvatures of the meshes shown and colours the faces over the automatic range', async () => {
    const { viewer, transport } = await openTool('Curvature');
    await waitFor(() =>
      expect(transport.requestsOf('curvatureMap')).toEqual([
        { type: 'curvatureMap', view: 'Main', faces: [], scale: null },
      ]),
    );
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'curvature', range: { min: -0.01, max: 0.01 } }));
    const analysis = viewer.analysis;
    expect(analysis?.kind === 'curvature' ? [...analysis.values.keys()] : null).toEqual([15]);
    // A fixed range starts from the automatic one.
    fireEvent.click(screen.getByLabelText('Automatic range'));
    expect(screen.getByLabelText('Minimum')).toBeDefined();
    // The kernel is told the range, for which its values must be dense enough, and the map stays while it answers.
    const scale = { quantity: 'gaussian', range: [-0.01, 0.01] };
    await waitFor(() => expect(transport.requestsOf('curvatureMap').at(-1)).toMatchObject({ scale }));
    expect(viewer.analysis?.kind === 'curvature' ? [...viewer.analysis.values.keys()] : null).toEqual([15]);
    fireEvent.change(screen.getByLabelText('Quantity'), { target: { value: 'radius' } });
    await waitFor(() => expect(viewer.analysis).toMatchObject({ quantity: 'radius', range: { min: 5, max: 20 } }));
  });
});

describe('the faces of a curvature map', () => {
  it('are asked for again when they change, not with every selection', async () => {
    const { app, transport } = await openTool('Curvature');
    await waitFor(() => expect(transport.requestsOf('curvatureMap')).toHaveLength(1));
    await act(async () => app.actions.select([15]));
    await act(async () => app.actions.select([13]));
    expect(transport.requestsOf('curvatureMap')).toHaveLength(1);
    fireEvent.click(screen.getByLabelText('Only the selected faces'));
    await waitFor(() => expect(transport.requestsOf('curvatureMap').at(-1)).toMatchObject({ faces: [13] }));
    await act(async () => app.actions.select([15]));
    await waitFor(() => expect(transport.requestsOf('curvatureMap').at(-1)).toMatchObject({ faces: [15] }));
    expect(transport.requestsOf('curvatureMap')).toHaveLength(3);
  });
});

describe('measure', () => {
  it('measures the last two selected faces and draws their distance', async () => {
    const { app, viewer, transport } = await openTool('Measure');
    expect(screen.getByText('Select one or two faces, edges or vertices.')).toBeDefined();
    await act(async () => app.actions.select([13, 15]));
    await waitFor(() =>
      expect(transport.requestsOf('measure').at(-1)).toEqual({ type: 'measure', view: 'Main', objects: [13, 15] }),
    );
    const pair = await screen.findByRole('table', { name: 'Between both' });
    expect(pair.textContent).toContain('Minimum distance4.000 mm');
    expect(pair.textContent).toContain('Centre distance2.500 mm');
    await waitFor(() =>
      expect(viewer.marks?.lines[0]?.points).toEqual([
        [1, 2, 3],
        [1, 2, 7],
      ]),
    );
    // The tool closed, the marks go.
    fireEvent.click(screen.getByRole('button', { name: 'Measure' }));
    await waitFor(() => expect(viewer.marks).toBeNull());
  });
});

describe('a third object to measure', () => {
  it('drops the oldest from the selection as well, so that two are measured and shown', async () => {
    const { app } = await openTool('Measure', { answer: threeSolidsAnswer });
    await act(async () => app.actions.select([13, 15]));
    await act(async () => app.actions.toggleSelected(SECOND_SOLID.face));
    expect(app.store.getState().selection).toEqual([15, SECOND_SOLID.face]);
    await act(async () => app.actions.toggleSelected(15));
    expect(app.store.getState().selection).toEqual([SECOND_SOLID.face]);
  });
});

describe('interference detection', () => {
  it('checks the solids on Calculate, lists the pairs by how they meet and shows the region of a chosen pair', async () => {
    const { app, viewer, transport } = await openTool('Interference detection', { answer: threeSolidsAnswer });
    fireEvent.click(screen.getByRole('checkbox', { name: 'List contacts' }));
    fireEvent.click(screen.getByRole('button', { name: 'Calculate' }));
    await waitFor(() =>
      expect(transport.requestsOf('interference')).toEqual([{ type: 'interference', bodies: [], contacts: true }]),
    );
    const interferences = await screen.findByRole('table', { name: 'Interferences (1)' });
    expect(within(interferences).getByRole('rowheader').textContent).toBe('Body of Extrude 1 and Body of Extrude 2');
    expect(within(interferences).getByRole('cell').textContent).toBe('24 mm³');
    const contacts = screen.getByRole('table', { name: 'Contacts (1)' });
    expect(within(contacts).getByRole('cell').textContent).toBe('In an area of 6 mm²');
    // A chosen pair: its region is asked for and drawn, and the two solids are what the view focuses on.
    const row = within(interferences).getAllByRole('row')[0];
    if (row === undefined) {
      throw new Error('the table of interferences has no row');
    }
    fireEvent.click(row);
    await waitFor(() =>
      expect(transport.requestsOf('interferenceRegion')).toEqual([
        { type: 'interferenceRegion', a: 14, b: SECOND_SOLID.body, quality: null },
      ]),
    );
    await waitFor(() => expect(viewer.marks?.areas?.length).toBe(1));
    expect(viewer.marks?.lines[0]?.points).toEqual([
      [0, 0, 4],
      [2, 0, 4],
    ]);
    // The two solids of the pair show as they are, the third fades.
    const faded = () => viewer.emphasis.find((set) => set.emphasis === 'faded')?.names;
    await waitFor(() => expect(faded()).toEqual([THIRD_SOLID.face]));
    // Chosen again, the pair lets go: the region goes and nothing fades.
    fireEvent.click(row);
    await waitFor(() => expect(viewer.marks).toBeNull());
    expect(faded()).toEqual([]);
    // A changed part drops the list, which held the part as it was.
    fireEvent.click(row);
    await waitFor(() => expect(viewer.marks).not.toBeNull());
    await act(async () => app.actions.undo());
    await waitFor(() => expect(screen.queryByRole('table', { name: 'Interferences (1)' })).toBeNull());
    expect(viewer.marks).toBeNull();
    expect(faded()).toEqual([]);
  });

  it('checks the selected bodies only once a body is selected', async () => {
    const { app, transport } = await openTool('Interference detection', { answer: threeSolidsAnswer });
    fireEvent.click(screen.getByRole('radio', { name: 'The selected bodies' }));
    expect(screen.getByText('Select a body, face, edge or vertex of each solid to check.')).toBeDefined();
    expect(screen.getByRole('button', { name: 'Calculate' }).hasAttribute('disabled')).toBe(true);
    await act(async () => app.actions.select([13, SECOND_SOLID.body]));
    fireEvent.click(screen.getByRole('button', { name: 'Calculate' }));
    await waitFor(() =>
      expect(transport.requestsOf('interference')).toEqual([
        { type: 'interference', bodies: [14, SECOND_SOLID.body], contacts: false },
      ]),
    );
    expect(await screen.findByRole('table', { name: 'Interferences (1)' })).toBeDefined();
    expect(screen.queryByRole('table', { name: /Contacts/ })).toBeNull();
  });

  it('groups the pairs of an answer by how they meet, keeping their order', () => {
    const shared = { type: 'interference', volume: 1, centroid: [0, 0, 0], min: [0, 0, 0], max: [1, 1, 1] } as const;
    const touch = { type: 'contact', contact: { type: 'point' } } as const;
    const undecided = {
      type: 'undecided',
      error: { code: 'Interference.Undecided.Measure', objects: [], numbers: [], position: null },
    } as const;
    const pairs = [
      { a: 1, b: 2, meeting: touch },
      { a: 1, b: 3, meeting: shared },
      { a: 2, b: 3, meeting: undecided },
      { a: 2, b: 4, meeting: shared },
    ];
    const groups = pairGroups(pairs);
    expect(groups.interferences.map((pair) => [pair.a, pair.b])).toEqual([
      [1, 3],
      [2, 4],
    ]);
    expect(groups.contacts.map((pair) => [pair.a, pair.b])).toEqual([[1, 2]]);
    expect(groups.undecided.map((pair) => [pair.a, pair.b])).toEqual([[2, 3]]);
  });

  it('draws what two solids share in one colour and where they touch in another, seen faintly through the model', () => {
    const mesh = {
      positions: new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0]),
      normals: new Float32Array([0, 0, 1, 0, 0, 1, 0, 0, 1]),
      triangles: new Uint32Array([0, 1, 2]),
    };
    const marks = regionMarks({
      shared: [mesh],
      areas: [mesh],
      curves: [new Float32Array([0, 0, 0, 1, 1, 1])],
      points: new Float32Array([2, 2, 2]),
    });
    const [shared, touch] = marks.areas ?? [];
    expect(shared?.color).not.toEqual(touch?.color);
    expect([shared?.behind, touch?.behind]).toEqual(['faint', 'faint']);
    expect(marks.lines[0]?.style.color).toEqual(touch?.color);
    expect(marks.points.map((point) => point.point)).toEqual([[2, 2, 2]]);
  });
});

describe('the points of a buffer', () => {
  it('are its coordinates by threes, none for an empty buffer', () => {
    expect(pointsOf(new Float32Array([1, 2, 3, 4, 5, 6]))).toEqual([
      [1, 2, 3],
      [4, 5, 6],
    ]);
    expect(pointsOf(new Float32Array([]))).toEqual([]);
  });
});

describe('curvature comb', () => {
  it('combs the selection and draws a tooth per point and the envelope through their tips', async () => {
    const { app, viewer, transport } = await openTool('Curvature comb');
    await act(async () => app.actions.select([16]));
    await waitFor(() =>
      expect(transport.requestsOf('comb').at(-1)).toMatchObject({ objects: [16], density: 50, lines: 5 }),
    );
    // Three teeth and the envelope.
    await waitFor(() => expect(viewer.marks?.lines).toHaveLength(4));
    const envelope = viewer.marks?.lines[3];
    expect(envelope?.points).toHaveLength(3);
  });
});

describe('continuity', () => {
  it('checks the whole model, lists the edges with their states and copies the table', async () => {
    const { environment, transport } = await openTool('Continuity');
    await waitFor(() =>
      expect(transport.requestsOf('continuity').at(-1)).toMatchObject({ scope: { type: 'whole' }, required: 'G2' }),
    );
    const table = await screen.findByRole('table', { name: 'Edges' });
    expect(within(table).getAllByRole('row')).toHaveLength(1 + CONTINUITY_EDGES.length);
    expect(screen.getByText('Warning: 1')).toBeDefined();
    expect(screen.getByText('Corner: 1')).toBeDefined();
    // The second edge lies along one of another sheet.
    expect(within(table).getByTitle('Two open edges of different sheets, checked against each other').textContent).toBe(
      '2 ∥',
    );
    fireEvent.click(screen.getByRole('button', { name: 'Copy the table' }));
    expect(environment.copied[0]?.split('\n')).toHaveLength(1 + CONTINUITY_EDGES.length);
  });
});

describe('appearance', () => {
  it('applies a look of the library to the part at once, as one edit', async () => {
    const { viewer, transport } = await openTool('Material and Light');
    fireEvent.click(screen.getByRole('tab', { name: 'Metal' }));
    fireEvent.click(screen.getByRole('button', { name: /Gold, matte/ }));
    await waitFor(() =>
      expect(transport.requestsOf('edit').at(-1)?.edit).toMatchObject({
        type: 'setAppearance',
        target: { type: 'part' },
        look: { material: 'goldMatte' },
      }),
    );
    // The preview ends once the kernel stored the look.
    await waitFor(() => expect(viewer.lookPreview).toBeNull());
  });

  it('previews a setting while it changes and stores it once it rests', async () => {
    const { viewer, transport } = await openTool('Material and Light');
    fireEvent.click(screen.getByRole('tab', { name: 'Metal' }));
    fireEvent.click(screen.getByRole('button', { name: /Gold, matte/ }));
    await waitFor(() => expect(transport.requestsOf('edit')).toHaveLength(1));
    fireEvent.change(screen.getByLabelText('Roughness (%)'), { target: { value: '40' } });
    fireEvent.change(screen.getByLabelText('Roughness (%)'), { target: { value: '45' } });
    expect(viewer.lookPreview?.get(13)?.roughness).toBeCloseTo(0.45);
    expect(transport.requestsOf('edit')).toHaveLength(1);
    await waitFor(() => expect(transport.requestsOf('edit')).toHaveLength(2));
    expect(transport.requestsOf('edit').at(-1)?.edit).toMatchObject({ look: { roughness: 0.45 } });
  });
});

describe('rendering', () => {
  it('lights the view as the page of materials and light sets it, and offers the materials switch only with looks', async () => {
    const { viewer } = await openTool('Material and Light');
    await waitFor(() => expect(viewer.lighting).not.toBeNull());
    expect(viewer.materialsShown).toBe(true);
    fireEvent.change(screen.getByLabelText('Brightness'), { target: { value: '1' } });
    await waitFor(() => expect(viewer.lighting?.exposure).toBe(1));
    fireEvent.click(screen.getByLabelText('Shadows'));
    await waitFor(() => expect(viewer.lighting?.shadows).toBe(false));
    // The test part has no look: the menu of the display styles has no switch of the materials.
    fireEvent.click(screen.getByRole('button', { name: 'Display style' }));
    expect(screen.queryByRole('button', { name: 'Material rendering' })).toBeNull();
  });

  it('renders the faces fully until the basic rendering is switched on in the menu of the display styles, and keeps it', async () => {
    const preferences = new MemoryPreferences();
    const { viewer } = await openTool('Material and Light', { preferences });
    await waitFor(() => expect(viewer.rendering).toBe('full'));
    fireEvent.click(screen.getByRole('button', { name: 'Display style' }));
    fireEvent.click(screen.getByRole('button', { name: 'Basic rendering' }));
    await waitFor(() => expect(viewer.rendering).toBe('basic'));
    expect(parseEvaluateSettings(preferences.read(EVALUATE_SETTINGS_KEY)).display.rendering).toBe('basic');
    fireEvent.click(screen.getByRole('button', { name: 'Display style' }));
    fireEvent.click(screen.getByRole('button', { name: 'Basic rendering' }));
    await waitFor(() => expect(viewer.rendering).toBe('full'));
  });
});
