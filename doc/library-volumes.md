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
| schräg | entlang der Normale der ersten, schräg zur eigenen Ebene: die Richtung des Extrudes als Parameter des Kernels ([extrude-start-draft.md](extrude-start-draft.md), Abschnitt 7), jede Länge entlang der Richtung |

Dasselbe gilt für die Kurven eines Surface-Extrudes mehrerer Sketches (`Builder::surface`). Revolve, Sweep und Loft betrifft die Regel nicht: Ihre Richtung kommt aus der Achse, dem Pfad oder den Abschnitten.

### Belege

Gemessen an den Boxen und Volumina der Referenzen (STEP):

- Endkappe und Startkappe eines Extrudes zusammen extrudiert, Endkappe zuerst: Die Startkappe geht ins Material, die Box der Referenz endet an der Startebene (00792995, 00970880). Startkappe zuerst: umgekehrt (00718219).
- Regionen eines Sketches auf der Unterseite und die Oberseite des Modells: Die Oberseite geht nach unten in das Material (00733239: die Referenz hat die Fläche bei z = −0,5 mm, die die Oberseite bei 8,5 mm mit der Tiefe 9 erreicht; 00884135, 00533160 als `REMOVE`, das auf der Seite der Face nichts abzieht).
- Schräge Ebenen: In 00098000 haben 20 Bodies aus Regionen gleicher Fläche und gleicher Tiefe in der Referenz verschiedene Volumina (88 bis 266 statt 343), wie es ein Extrude schräg zur Ebene mit dem Faktor des Kosinus ergibt. Von den sechs Teilen mit schrägen Gruppen war keines korrekt.

Gemessen über die 225 Teile mit einem Extrude oder Revolve mehrerer Gruppen und die Stichprobe von 300 korrekten Teilen: 18 Teile neu korrekt, 0 Regressionen; 6 Teile mit schrägen Gruppen sind Unsupported statt `Built`, `FeatureFailed` oder `Timeout`.

## Gruppen der 101 Teile

Stand `0819afd7a`: 91 Teile mit falschem Volumen, 10 mit falscher Fläche. Pro Teil die Stücke, die unser Bau mehr hat als die Referenz und die Referenz mehr als unser Bau (Differenz beider im Boolean des Kernels, die Referenz in die Welt des Modells gelesen), und für jedes Stück das letzte Feature, nach dem sein Schwerpunkt im Material liegt oder nicht mehr liegt. „Übereinanderliegende Linien“ wie in [library-bodies.md](library-bodies.md).

| Gruppe | Teile | Ursache | Stand |
|---|---|---|---|
| übereinanderliegende Linien, eine Query nennt eine von beiden | 37 | Regionen der Imprint-Queries. 00711062: `E3` liegt auf dem früheren `E2.top`, die Query von `E2.top` nennt in der Referenz nur die Region, die `E3` nicht berührt; die Regel der frühesten Quelle nennt beide. Keine Regel aus dem Programm erklärt alle Fälle; höchstens acht Teile hängen an der Wahl, wer das gemeinsame Stück nennt ([library-imprint.md](library-imprint.md), „Wer ein gemeinsames Stück nennt: Kandidaten“) | Block IMPRINT-Queries, gemessen |
| das erste Extrude hat mehr Material als die Referenz | 10 | Regionen der Imprint-Queries des ersten Sketches (00008265: 9 Kerben fehlen in der Referenz) | Block IMPRINT-Queries |
| Loft | 10 | Fläche zwischen den Abschnitten, Abschnitte aus Flächen des Modells | offen |
| Spline im Sketch | 5 | Regionen einer Fit-Spline | offen |
| Text im Sketch | 3 | Regionen der Glyphen | Block Text |
| Rest | 36 | verschieden; die Differenz scheitert oft im Boolean (Referenz aus B-Splines) und zeigt dann kein Feature. Darunter 00830868 (`MERGE` mit `TDD`), 00678439 (`CAP_FACE` einer entfernten Kappe), 00141112 (Programm widerspricht der Referenz) | offen |

Die Regel der Berührung ([library-bodies.md](library-bodies.md)) macht keines dieser Teile korrekt.

## Gruppen der 157 Teile (früherer Stand)

Stand `ed7844fd1`: 145 Teile mit falschem Volumen, 12 mit falscher Fläche. Gruppiert nach dem ersten Feature, ab dem unser Bau von der Referenz abweicht; wo ein Teil mehrere Merkmale hat, zählt das erste der Tabelle.

| Gruppe | Teile | Ursache | Stand |
|---|---|---|---|
| Extrude mehrerer Gruppen in verschiedene Richtungen | 15 | jede Gruppe entlang ihrer eigenen Normale | gebaut (Regel oben): 11 korrekt, 3 schräg und Unsupported, 1 `TranslationFailed` (00733239, siehe unten) |
| eine Linie liegt auf einer früheren Linie, eine Query nennt eine von beiden | 83 | Regionen und Kanten einer Entity, die auf einer früheren liegt ([library-bodies.md](library-bodies.md), Abschnitt Offen) | Block IMPRINT-Queries, nicht angefasst |
| weitere Auswahl von Regionen (Filter der Imprint-Faces, Schnittpunkte nach ihrer Reihenfolge) | 31 | Region-Queries; meist ein Extrude mit mehr oder weniger Fläche als die Referenz | Block IMPRINT-Queries, nicht angefasst |
| Sketch auf einer Region oder Face, deren Kanten die Regionen schließen | 13 | Imprint der Geometrie des Modells: Die Referenz schneidet die Regionen an den Kanten der Ebene des Sketches ab (00315069: der Ring zwischen zwei Rechtecken statt des ganzen äußeren; 00220922: der Halbkreis innerhalb der Face statt beider Hälften; 00133988: das Loch bleibt frei) | Block IMPRINT-Queries, nicht angefasst |
| Loft | 5 | andere Fläche zwischen den Abschnitten (0,3 bis 3 %; 00611964 stärker) | offen |
| Spline im Sketch | 4 | andere Regionen einer Fit-Spline (00140145: geschlossene Spline mit Selbstschnitt) | offen |
| Text im Sketch | 3 | Regionen der Glyphen | offen |
| Query einer Face | 2 | 00830868: `MERGE` mit `TDD` nennt beide Seitenflächen, die Referenz eine (Fillet doppelt so groß); 00678439: `CAP_FACE` einer Kappe, die der Shell entfernt hat, nennt bei uns den Rand der Wand | offen |
| Programm widerspricht der Referenz | 1 | 00141112: ein `ADD` der Tiefe 1 mm, in der Referenz ein Körper der Tiefe 5 mm | offen |

## Offen

- Ein Extrude schräg zur Ebene seines Profils (6 Teile): gebaut, die Richtung ist ein Parameter des Extrudes ([extrude-start-draft.md](extrude-start-draft.md), Abschnitt 7).
- 00733239: Mit der einen Richtung geht die Oberseite durch das Material und erzeugt die Fläche bei z = −0,5 mm wie die Referenz; danach nennt die `CAP_EDGE`-Query des letzten Fillets (Startkante von `E4.top` des ersten Extrudes) keine Kante mehr, und die Übersetzung scheitert. Die Referenz baut den Fillet; welche Kante sie nennt, ist offen.
- 00707798 und 00964630 (in der Gruppe der Linien auf Linien): Eine `CAP_FACE`- bzw. `CAP_EDGE`-Query nennt eine spätere Linie, die auf einer früheren liegt; der Translator findet keine bzw. eine Kante zu viel. Das ist dieselbe offene Regel wie bei den Regionen.
