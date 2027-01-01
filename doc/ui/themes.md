# Themes

The application has a light and a dark theme. This document says who decides which one is shown, where the colors live and how a new color is chosen. The colors of the icons are in [icons.md](icons.md).

## Principle

One value, the theme shown (`Theme`: `light` or `dark`), decides every color: of the page, of the icons, of what is painted over the 3D view and of the 3D view itself. Nothing reads the system's setting on its own, so no part can show another theme than the rest.

## Which theme is shown

| Choice in the title bar | System | Shown |
|---|---|---|
| System theme (the default) | light | light |
| System theme (the default) | dark | dark |
| Light theme | any | light |
| Dark theme | any | dark |

The choice is kept across reloads under `purrametric.theme`. A change of the system shows at once while the choice is the system's. Until the application has started, the page takes the system's theme by its `color-scheme`.

## Where the colors live

| What | Where | How |
|---|---|---|
| the page | `packages/ui/src/styles.css` | `light-dark(light, dark)` in the variables of `:root`; `data-theme` on the document's element sets `color-scheme`, which the browser's own controls follow too |
| the icons | the variables `--icon-…` of the same file | the constants of `icons.tsx` name them |
| what is painted over the view | the module of each painter | a table by theme (`Record<Theme, …>`), chosen by the `theme` of the `OverlayContext` |
| the 3D view | `VIEW_COLORS` in the viewer's `palette.ts` | a table by theme, set with `Viewer.setTheme` |

## Choosing a color

- **The title bar is dark in both themes.** Its colors have one value.
- **The appearance of the model does not change.** Materials, the light on them and the colors of the analyses (zebra stripes, curvature, draft) say something about the part, not about the page. So the faces stay light on a dark background.
- **Icons are mirrored in lightness:** pale faces and dark lines on the light ground, deep faces and bright lines on the dark one (see [icons.md](icons.md)).
- **Emphasis does not change.** Hover, selection and error are the same colors in both themes.
- **A plain color is light where it was dark, in the same hue.** Black for "fully defined" becomes white.
- **What is drawn over the model must read on a light face and on the dark background.** In the dark theme a sketch curve crosses both. A color of middle lightness (blue) is enough for marks and for the curves of closed sketches. The lines of the open sketch, some of which are white, lie on a casing: a translucent dark line, one pixel wider on each side, drawn under all lines before the first of them (`casing.ts`). In the light theme the lines are dark, read on both grounds by themselves and have no casing.
- **The control points of a net keep their dark color where a light rim sets them off**, as the knobs do. Where they have no rim (the small dots of a net of many, the ring at its corner), the dark theme draws them in a slate of middle lightness, as the lines of the net are in their hues.
- **Contrast on the background of the view:** thin lines at least 3 : 1, what must read clearly at least 4.5 : 1. The test of the palette checks both for each theme.

## Decisions

**`light-dark()` instead of a second set of variables.** Both values of a color stand side by side, so a new color cannot miss its dark value unnoticed, and what is not a variable can use it too. Rejected was a block of overrides for the dark theme: it would repeat the names of all variables and need every rule with a color of its own twice.

**The choice stands in the title bar**, beside the language, as the only other setting of the application itself.
