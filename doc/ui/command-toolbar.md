# The Command Toolbar

The Command Toolbar is the bar of tool buttons under the tabs. This document specifies how its tabs are built from panels, what a panel shows and does, how the command last used and the search work, and the width every tab keeps. The code is `app/packages/ui/src/commands/panel.ts` (the panels), `commands/registry.ts`, `features/registry.ts` and `modes/subd/commands.ts` (the panels of each tab), and `components/CommandToolbar.tsx` with its parts (the bar).

## Rule

**Signed off by the user on 2026-12-08** (the rule, the panels of every tab, the key S for the search and Shift+S for a sketch).

**A tab is a list of panels; a panel is a group of commands under a name, shows the few commands it promotes as buttons, and lists every command of the group in the menu under its name. No tab scrolls in a window of 1280 px or wider.**

The terms of the rule:

- **Panel:** a group of commands that belong together (create, modify, select, …). Every command of a tab is in exactly one panel of it. A panel has a name (from the dictionaries, English and German), its commands in sections, and the commands it promotes.
- **Promoted:** the commands of a panel the bar shows as buttons, one to three (`MAX_PROMOTED`). They are the commands a user reaches for first in the group; the registry names them, the frame does not know any of them.
- **Menu:** the list under the name of a panel (the name with an arrow, a button with `aria-haspopup="menu"`). It lists every command of the panel, each with its icon, name and shortcut, greyed where the command is not enabled, in sections that stand side by side as columns.
- **Segmented control:** a panel whose promoted commands are the states of one setting (the display of a cage: box, both, smooth; the kinds of elements a click selects) shows them as one control of icons instead of as buttons.

## The menu

| Part          | Rule                                                                                                                                                                                                           |
| ------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Content       | every command of the panel, in its sections; a section is a column                                                                                                                                             |
| Item          | icon, name, shortcut; the tooltip of the command as `title`; `aria-current` while the command is active (a chosen tool, a shown option)                                                                        |
| Disabled item | greyed, `aria-disabled`, not run by a click or a key, and skipped by the arrow keys                                                                                                                            |
| Open          | a click on the name, or Enter or Space with the focus on it; the first enabled item takes the focus                                                                                                            |
| Move          | Down and Up go through the enabled items in reading order and wrap around; Home and End go to the first and the last; Right and Left go to the enabled item of the neighbouring column nearest to the same row |
| Run           | click, or Enter or Space on the item in focus; the menu closes                                                                                                                                                 |
| Close         | Escape (wherever the focus is) or Tab (the focus returns to the name), or a press beside the menu                                                                                                              |
| Keys          | while a menu is open its keys belong to it: no shortcut of a command runs                                                                                                                                      |

The context menus of the 3D view and the feature tree use the same menu component with their sections stacked instead of side by side.

## The command last used

**A command run from the menu of a panel becomes the first button of that panel**, and the last of the promoted commands makes room for it, so that the panel shows as many buttons as it promotes. A promoted command run from the menu moves to the first place, the others keep their order. A click on a button changes nothing: the user already has that command in reach. A panel with a segmented control keeps its segments as they are, since they are all the states of one setting.

The command is kept per tab and panel in the state of the UI (`recentCommands`) and across reloads in the preferences of the browser, like the other settings of the page. A stored command that is no longer a command of its panel is ignored.

## The search

A button at the right end of the tabs ("Search commands", with its key) opens a field; the key S opens it too, wherever no text field has the focus. As the user types, the field lists the commands of every tab whose name, further names and tooltip hold every word typed, case-insensitively, best match first:

| Rank | The word typed …                |
| ---- | ------------------------------- |
| 0    | starts the name                 |
| 1    | starts a word of the name       |
| 2    | is inside the name              |
| 3    | starts a word of a further name |
| 4    | starts a word of the tooltip    |
| 5    | is inside the tooltip           |

A command's match is the sum of the ranks of the words. Equal matches list the enabled commands first, then in the order of the tabs. A command that is on several tabs is listed once, under the open tab if it is on it. Each match shows its icon, its name, its tab and its shortcut; one that is not enabled is greyed and does not run.

A command can supply a longer localized name for search. The field matches and displays that name while the toolbar keeps the short label. For example, “Transform (Move and Copy)” ranks Move and Copy as words of the name.

**Further names.** A command can say what it is called in other software (one text of the dictionary per command and language under the key `find.<id of the command>`, the names separated by commas; the German text holds the English names too, since many know those). They only help to find it: the toolbar and the tooltip never show them. A match whose own name does not hold every word typed shows the further name that holds most of the others beside its name, so that it is clear why it is in the list: "extract" lists "Unknit Extract face".

The first match that can run is chosen to begin with; Down and Up choose another (and wrap around), Enter or a click runs the chosen one and closes the field, Escape or leaving the field closes it without running anything. The Debug tab is searched only where it is shown.

The key S belongs to the search, so the Sketch feature has Shift+S.

## The width

**The bar of a tab is as wide as its panels, and its panels are as wide as their promoted commands; the name of a panel never widens it.**

| Part                                                                            | Width in CSS pixels |
| ------------------------------------------------------------------------------- | ------------------- |
| promoted button (`BUTTON_WIDTH`)                                                | 72                  |
| segment of a segmented control (`SEGMENT_WIDTH`)                                | 36                  |
| panel, besides its commands (`PANEL_PADDING` on both sides, `PANEL_LINE_WIDTH`) | 4 + 4 + 1           |
| bar, at both ends (`BAR_PADDING`)                                               | 6                   |

`command-bar-layout.ts` holds these numbers; the bar sets them as CSS variables, so that the style and the check read the same. A test adds them up for every tab and requires at most `GUARANTEED_WINDOW_WIDTH` (1280); another requires that the name of every panel in both languages fits under its commands (at most `LABEL_CHARACTER_WIDTH` per character beside the arrow). An end-to-end test measures that no tab scrolls at 1280 and at 1920. **If a tab does not fit, fewer commands are promoted; the buttons stay as wide as they are.** Below 1280 the bar scrolls sideways.

## The tabs

The widths are those of the check above.

| Tab      | Panel             | Promoted                                  | In the menu besides                                                                                                                                                                                                            |
| -------- | ----------------- | ----------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Features | Sketch            | Sketch                                    | 3D Sketch, Surface Sketch, Transform Sketch, Paste sketch                                                                                                                                                                      |
|          | Reference         | Plane                                     | Construction Point, Helix                                                                                                                                                                                                      |
|          | Create            | Extrude, Revolve, Sweep                   | Loft, Hole                                                                                                                                                                                                                     |
|          | Modify            | Fillet, Chamfer, Hollow                   |                                                                                                                                                                                                                                |
|          | Copies            | Mirror, Linear Pattern, Circular Pattern  | Transform                                                                                                                                                                                                                      |
|          | Combine           | Boolean, Delete Face                      | Delete Body, Split Line                                                                                                                                                                                                        |
|          |                   |                                           | 1002 px                                                                                                                                                                                                                        |
| Surfaces | Sketch, Reference | as on Features                            |                                                                                                                                                                                                                                |
|          | Create            | Extrude, Revolve, Sweep                   | Loft                                                                                                                                                                                                                           |
|          | Boundary          | Planar Surface, meowNURBS                 |                                                                                                                                                                                                                                |
|          | Modify            | Trim Surface, Knit, Thicken               | Offset Surface, Extend Surface                                                                                                                                                                                                 |
|          | Copies, Combine   | as on Features                            |                                                                                                                                                                                                                                |
|          |                   |                                           | 1155 px                                                                                                                                                                                                                        |
| SubD     | Cage              | Edit SubD, Finish                         |                                                                                                                                                                                                                                |
|          | Create            | Box, Sphere, Cylinder                     | Plane, Disc, Cone, Quadball, Torus; Extrude Curves, Revolve, Sweep, Pipe, Loft, From Faces, Import Mesh                                                                                                                        |
|          | Modify            | Extrude, Insert Loop, Bevel               | Face, Inset, Offset Edges, Insert Point, Slice, Subdivide, Bridge, Thicken; Delete, Dissolve, Collapse, Fill Hole, Weld, Weld by Distance, Stitch, Unweld; Spin Edge, Duplicate, Detach, Flip                                  |
|          | Shape             | Transform, Smooth, Crease                 | Slide, Flatten, Straighten, Circularize, Set Position; Pull, Match, Interpolate, Mirror; Uncrease, Sharpness, Freeze, Unfreeze                                                                                                 |
|          | Symmetry          | Mirror Symmetry                           | Radial Symmetry, Clear Symmetry                                                                                                                                                                                                |
|          | Select            | the kinds of elements (segmented)         | Loop, Ring, Face Loop, Grow, Shrink, Between, Linked, Select All, Invert; the sets of Select Similar                                                                                                                           |
|          | Display           | Box, Both, Smooth (segmented)             |                                                                                                                                                                                                                                |
|          | Inspect           | Check                                     | Export Cage, Export Surface                                                                                                                                                                                                    |
|          |                   |                                           | 1236 px                                                                                                                                                                                                                        |
| Sketch   | Sketch            | Exit Sketch, Select                       | Surface Sketch                                                                                                                                                                                                                 |
|          | Draw              | Line, Rectangle, Circle                   | Center Rectangle, Slot, Polygon; Ellipse, Arc, 3-Point Arc, Tangent Arc; Spline, Control Point Spline, Text, Point                                                                                                             |
|          | Constrain         | Dimension, Coincident, Tangent            | Equal Length, Equal Radius; the directions (Horizontal, Vertical, Depth, Parallel, Perpendicular, Collinear); the positions (Midpoint, Point on Curve, Concentric, Symmetric, Fix, Pierce, On Plane); Curvature Continuous, G3 |
|          | Modify            | Trim, Extend, Fillet                      | Split, Bridge, Delete; Show Handles, Insert Spline Point, Raise Degree, Convert Spline                                                                                                                                         |
|          | Derive            | Convert Entities, Offset Entities         | Silhouette, Intersection Points                                                                                                                                                                                                |
|          | Aids              | Construction, Grid, Curvature Comb        | Angle Raster, Strain Tint, Strain Tint (Angles)                                                                                                                                                                                |
|          |                   |                                           | 1218 px                                                                                                                                                                                                                        |
| Evaluate | Measure           | Measure, Mass Properties, Section         |                                                                                                                                                                                                                                |
|          | Analyze           | Zebra, Draft, Curvature                   | Comb, Continuity                                                                                                                                                                                                               |
|          | Display           | Appearance, X-Ray                         |                                                                                                                                                                                                                                |
|          |                   |                                           | 615 px                                                                                                                                                                                                                         |
| Debug    | Run               | Continue, Pause                           |                                                                                                                                                                                                                                |
|          | Step              | Step Over, Step Into, Step Out            |                                                                                                                                                                                                                                |
|          | Tests             | Part Tests, Save as Test, Approve Changed |                                                                                                                                                                                                                                |
|          | Tools             | Hide Model, Docs                          |                                                                                                                                                                                                                                |
|          |                   |                                           | 768 px                                                                                                                                                                                                                         |

## Keys and names for assistive technology

- Space and Enter belong to a focused control, which they press: the keys of the 3D view and of the shortcuts do not take them, so that the name of a panel opens its menu in every mode.
- A tool of the sketcher takes Enter and Escape itself (`takesKeys` of its command), so the focus leaves the menu or the button it is chosen in, and the keys reach the view at once. After every other command run from a menu the focus returns to the name of the panel.
- The panel is a group named by the panel; its name button is named "{panel}, all commands", so that it never has the name of a command (the panel Sketch beside the command Sketch).
- Every promoted button and every item keeps the accessible name of its command, wherever the command is shown.
- The menu is `role="menu"` named by its panel; its columns are groups.
- The field of the search is a combobox that controls a listbox; the match in focus is its `aria-activedescendant`, a match that is not enabled is `aria-disabled`.
