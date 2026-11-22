# Volumen und Fläche im Lauf der Library

Teil von [library-goal.md](library-goal.md): die gebauten Teile (`Built`), deren erster Grund ein anderes Volumen (`volume <unseres> instead of <Referenz> (tolerance 1 %)`) oder eine andere Fläche als die der Referenz ist. Die Methode ist die von [library-bodies.md](library-bodies.md): Pro Teil das Volumen und die Bodies nach jedem Feature und die Solids der Referenz; gruppiert nach dem ersten Feature, ab dem unser Bau den Weg der Referenz verlässt, und nach dem Stück, das die Differenz des Volumens erklärt.

## Ziel

Der Translator baut aus einem Programm dieselbe Geometrie wie CADFS, weil er jede Operation mit derselben Regel übersetzt. Keine Regel für einzelne Teile: Jede Regel unten erklärt alle Teile, die sie betrifft, auch die bereits korrekten.

## Prinzip: ein Extrude hat eine Richtung

Ein `extrude` von CADFS hat genau eine Richtung: die Normale der Ebene seiner ersten Entity (der ersten Query von `entities`; eine Region eines Sketches hat die Normale des Sketches, eine planare Face des Modells ihre äußere Normale), umgekehrt mit `oppositeDirection` oder einer negativen Tiefe. Alle Entities werden in diese Richtung extrudiert, auch die, deren Ebene in die andere Richtung zeigt: Eine solche Face geht in das Material hinein, statt aus ihm heraus.

Der Kernel extrudiert die Regionen eines Sketches entlang dessen Normale (`flip` dagegen); der Translator macht aus einem Extrude des Programms ein Feature pro Sketch bzw. pro Face des Modells ([library-goal.md](library-goal.md), Abschnitt Prinzip). Daraus folgt die Regel des Translators (`Builder::group_sweeps`): Jedes dieser Features bekommt `flip` so, dass es in die eine Richtung des Programms geht, also das `flip` des Programms, umgekehrt für eine Gruppe, deren Ebene antiparallel zu der der ersten liegt.

| Ebene der Gruppe gegen die der ersten Entity | Ergebnis |
|---|---|
| parallel, gleiche Normale | wie die erste |
| parallel, entgegengesetzte Normale | gegen die eigene Normale, also in die Richtung der ersten |
| schräg | Unsupported (`extrude of profiles in planes oblique to that of the first`): CADFS extrudiert schräg zur Ebene, der Kernel nur entlang der Normale |

Dasselbe gilt für die Kurven eines Surface-Extrudes mehrerer Sketches (`Builder::surface`). Revolve, Sweep und Loft betrifft die Regel nicht: Ihre Richtung kommt aus der Achse, dem Pfad oder den Abschnitten.

### Belege

Gemessen an den Boxen und Volumina der Referenzen (STEP):

- Endkappe und Startkappe eines Extrudes zusammen extrudiert, Endkappe zuerst: Die Startkappe geht ins Material, die Box der Referenz endet an der Startebene (00792995, 00970880). Startkappe zuerst: umgekehrt (00718219).
- Regionen eines Sketches auf der Unterseite und die Oberseite des Modells: Die Oberseite geht nach unten in das Material (00733239: die Referenz hat die Fläche bei z = −0,5 mm, die die Oberseite bei 8,5 mm mit der Tiefe 9 erreicht; 00884135, 00533160 als `REMOVE`, das auf der Seite der Face nichts abzieht).
- Schräge Ebenen: In 00098000 haben 20 Bodies aus Regionen gleicher Fläche und gleicher Tiefe in der Referenz verschiedene Volumina (88 bis 266 statt 343), wie es ein Extrude schräg zur Ebene mit dem Faktor des Kosinus ergibt. Von den sechs Teilen mit schrägen Gruppen war keines korrekt.

Gemessen über die 225 Teile mit einem Extrude oder Revolve mehrerer Gruppen und die Stichprobe von 300 korrekten Teilen: 18 Teile neu korrekt, 0 Regressionen; 6 Teile mit schrägen Gruppen sind Unsupported statt `Built`, `FeatureFailed` oder `Timeout`.

## Offen

- Ein Extrude schräg zur Ebene seines Profils (6 Teile): Der Kernel bräuchte die Richtung als Parameter des Extrudes (eine Gerade oder Normale als Referenz), mit Protokoll, Datei und UI.
