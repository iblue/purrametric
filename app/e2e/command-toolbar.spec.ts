// The command toolbar as a user meets it: every tab shows all its panels without the bar scrolling in a window of the
// guaranteed width and wider, the menu under the name of a panel runs a command the bar does not show and puts it
// first, the keys open and move through a menu, and the search finds a command of any tab by what it is called.
// Checked against what the store holds and what the page shows, never against pixels.
import type { Page } from '@playwright/test';

import { appUrl, expect, snapshot, test, settled } from './fixtures';
import {
  applyTool,
  cage,
  chooseTool,
  createBox,
  edgeBetweenPoints,
  faceAtCentre,
  openSubdTab,
  selectElements,
  startNewPart,
} from './subd';

/** The window widths the bar is checked at, in CSS pixels: the narrowest it is guaranteed to fit, and a wide one. */
const WINDOW_WIDTHS = [1280, 1920] as const;

/** The height of the windows, in CSS pixels. */
const WINDOW_HEIGHT = 800;

/**
 * Waits until the page is connected to the kernel and holds the part it opens then (the kept one, or a new one): the
 * commands of the model are enabled only with a part, and the connection comes before it.
 */
async function connected(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await expect.poll(() => page.evaluate(() => (window.purrametric?.store.getState().part ?? null) !== null)).toBe(true);
}

/** The ids of the commands a panel shows as buttons, in order. */
async function shown(page: Page, panel: string): Promise<readonly (string | null)[]> {
  return page
    .getByRole('group', { name: panel, exact: true })
    .locator('.cm-buttons [data-command], .cm-segments [data-command]')
    .evaluateAll((buttons) => buttons.map((button) => button.getAttribute('data-command')));
}

for (const width of WINDOW_WIDTHS) {
  test(`no tab of the command toolbar scrolls in a window ${width} px wide`, async ({ page, kernel }) => {
    await page.setViewportSize({ width, height: WINDOW_HEIGHT });
    await page.goto(appUrl(kernel));
    await connected(page);
    const tabs = await page.locator('.cm-tabs [role=tab]').allTextContents();
    expect(tabs.length).toBeGreaterThanOrEqual(5);
    for (const tab of tabs) {
      // oxlint-disable-next-line no-await-in-loop
      await page.locator('.cm-tabs').getByRole('tab', { name: tab, exact: true }).click();
      // oxlint-disable-next-line no-await-in-loop
      const overflow = await page.locator('.cm-tools').evaluate((bar) => bar.scrollWidth - bar.clientWidth);
      expect(overflow, `the tab ${tab} scrolls by ${overflow} px`).toBeLessThanOrEqual(0);
    }
  });
}

/**
 * The labels of the buttons of the tab that is open that are cut off: those whose text is higher than the two lines a
 * button has for it.
 */
async function cutLabels(page: Page): Promise<readonly (string | null)[]> {
  return page
    .locator('.cm-btn > span')
    .evaluateAll((labels) =>
      labels.filter((label) => label.scrollHeight > label.clientHeight + 1).map((label) => label.textContent),
    );
}

for (const language of ['en', 'de'] as const) {
  test(`every button of the command toolbar shows its whole label, in ${language}`, async ({ page, kernel }) => {
    await page.setViewportSize({ width: WINDOW_WIDTHS[0], height: WINDOW_HEIGHT });
    await page.goto(appUrl(kernel));
    await connected(page);
    await page.getByRole('combobox', { name: 'Language', exact: true }).selectOption(language);
    const cut: (string | null)[] = [];
    let seen = 0;
    const visitTabs = async () => {
      const tabs = page.locator('.cm-tabs [role=tab]');
      const count = await tabs.count();
      for (let index = 0; index < count; index += 1) {
        // oxlint-disable-next-line no-await-in-loop
        await tabs.nth(index).click();
        // oxlint-disable-next-line no-await-in-loop
        cut.push(...(await cutLabels(page)));
        seen += 1;
      }
    };
    await visitTabs();
    // The commands of the assembly are in a tab an assembly shows.
    await page.evaluate(() => window.purrametric?.actions.newAssembly('A'));
    await settled(page);
    const ofParts = seen;
    await visitTabs();
    expect(seen - ofParts, 'the assembly has a tab of its own').toBeGreaterThan(0);
    expect(cut).toEqual([]);
  });
}

test('a SubD tool the bar does not show runs from the menu of its panel and becomes the first button of the panel', async ({
  page,
  kernel,
}) => {
  await startNewPart(page, appUrl(kernel));
  await openSubdTab(page);
  expect(await shown(page, 'Create')).toEqual(['subd.box', 'subd.sphere', 'subd.cylinder']);
  // The torus is in the menu only.
  await expect(page.locator('.cmdmgr [data-command="subd.torus"]')).toHaveCount(0);
  await page.getByRole('button', { name: 'Create, all commands', exact: true }).click();
  await expect(page.getByRole('menu', { name: 'Create' })).toBeVisible();
  await page.getByRole('menuitem', { name: 'Torus', exact: true }).click();
  await expect(page.getByRole('menu')).toHaveCount(0);
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  expect((await cage(page)).tool).toBe('torus');
  await applyTool(page);
  await expect.poll(async () => (await cage(page)).faces.length).toBeGreaterThan(0);
  expect(await shown(page, 'Create')).toEqual(['subd.torus', 'subd.box', 'subd.sphere']);
  // Kept across a reload, as the other settings of the page are.
  await page.reload();
  await connected(page);
  await openSubdTab(page);
  expect(await shown(page, 'Create')).toEqual(['subd.torus', 'subd.box', 'subd.sphere']);
});

test('the keys open the menu of a panel, move through its commands and run one', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await connected(page);
  const name = page.getByRole('button', { name: 'Create, all commands', exact: true });
  await name.focus();
  await expect(name).toHaveAttribute('aria-haspopup', 'menu');
  await expect(name).toHaveAttribute('aria-expanded', 'false');
  await page.keyboard.press('Enter');
  await expect(name).toHaveAttribute('aria-expanded', 'true');
  const focused = () => page.evaluate(() => document.activeElement?.getAttribute('data-command') ?? null);
  expect(await focused()).toBe('extrude');
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('ArrowDown');
  expect(await focused()).toBe('loft');
  await page.keyboard.press('Escape');
  await expect(page.getByRole('menu')).toHaveCount(0);
  await expect(name).toBeFocused();
  // Space opens it as well; Enter on the command in focus runs it and closes the menu.
  await page.keyboard.press('Space');
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('Enter');
  await expect(page.getByRole('menu')).toHaveCount(0);
  await expect.poll(async () => (await snapshot(page)).mode).toBe('editFeature');
});

test('S opens the search, "fill" and Enter run Fill hole on a cage with a hole, and Escape closes it', async ({
  page,
  kernel,
}) => {
  await startNewPart(page, appUrl(kernel));
  await createBox(page);
  const box = await cage(page);
  // The top face deleted leaves a hole.
  await selectElements(page, [faceAtCentre(box, [5, 5, 20])]);
  await chooseTool(page, 'delete');
  if ((await cage(page)).tool !== null) {
    await applyTool(page);
  }
  const hole = await cage(page);
  expect(hole.findings.boundaryLoops).toBe(1);
  await selectElements(page, [edgeBetweenPoints(hole, [0, 0, 20], [10, 0, 20])]);
  // S opens the field only where no text field has the focus.
  await page.keyboard.press('s');
  const field = page.getByRole('combobox', { name: 'Search commands', exact: true });
  await expect(field).toBeFocused();
  await page.keyboard.type('fill');
  const matches = page.getByRole('listbox', { name: 'Matching commands' }).getByRole('option');
  await expect(matches.first()).toContainText('Fill hole');
  await expect(matches.first()).toContainText('SubD');
  // The commands of the other tabs that match are there too, greyed out where the cage does not let them run.
  await expect(matches.filter({ hasText: 'Fillet' }).first()).toHaveAttribute('aria-disabled', 'true');
  await page.keyboard.press('Enter');
  await expect(field).toHaveCount(0);
  await expect.poll(async () => (await cage(page)).tool).toBe('fillHole');
  await applyTool(page);
  expect((await cage(page)).findings.boundaryLoops).toBe(0);
  await settled(page);
  // Escape closes the field without running anything.
  await page.keyboard.press('s');
  await expect(field).toBeFocused();
  await page.keyboard.press('Escape');
  await expect(field).toHaveCount(0);
});
