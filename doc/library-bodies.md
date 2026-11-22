# Zahl der Bodies im Lauf der Library

Teil von [library-goal.md](library-goal.md): die gebauten Teile (`Built`), deren erster Grund eine andere Zahl von Bodies als die der Referenz ist (`2 bodies (2 solids) instead of 1 bodies (1 solids)`, die erste Zahl unsere).

## Ziel

Der Translator baut aus einem Programm so viele Bodies wie CADFS, weil er dessen Operationen mit derselben Regel für das Vereinigen übersetzt. Keine Regel für einzelne Teile: Jede Regel unten erklärt alle Teile, die sie betrifft, auch die bereits korrekten.

## Prinzip: die Seeds sind Tools

Ein `ADD` oder `REMOVE` von CADFS wirkt mit seinen **Tools** auf die anderen Bodies:

- Die Tools sind die neuen Bodies der Operation (die Körper eines Extrude, Revolve, Sweep oder Loft, die Kopien eines Mirror oder Pattern) und bei einem Mirror oder Pattern von Bodies zusätzlich die **Seeds**, die Bodies, die er kopiert.
- `ADD`: Der Scope sind alle Seeds und jeder andere Body, den ein Tool berührt; alles darin wird vereinigt. Ein Body, den kein Tool berührt, bleibt, wie er ist, auch wenn er einen Body berührt, den ein Tool berührt.
- `REMOVE`: Die Tools werden von jedem anderen Body abgezogen; die Seeds sind danach verschwunden wie die Kopien, auch wo sie mit keinem Body Volumen teilen. Ist außer den Seeds kein Body da, scheitert die Operation (`EmptyScope`).
- `INTERSECT` bleibt, wie es ist: jeder Body, auch der Seed, geschnitten mit den Kopien (ein Beleg, 00236995, passt dazu; ob der Seed dort Tool ist, entscheidet er nicht).

Im Kernel: `ADD` ist `ToolOperation::Add` mit diesem Scope; die Kopien sind die Tools des Kernels, die Seeds Bodies seines Scope (wie Merge solids beim Mirror, [pattern.md](pattern.md) Abschnitt 5). Der Translator bestimmt den Scope (`Builder::touched`): ob die neuen Bodies einen Body berühren, mit einer Vorschau des Features mit diesem Body als einzigem Scope (`NoContact`, wenn alle Tools getrennt bleiben); ob ein Seed ihn berührt, mit einer Vorschau der Vereinigung beider (`NothingMerged`, wenn sie getrennt bleiben). `REMOVE` ist `ToolOperation::Remove` auf allen Bodies außer den Seeds, danach ein weiteres Feature des Programm-Features: die Subtraktion der Seeds von diesen Bodies ohne Behalten der Tools, oder, wo sie nichts abzieht, das Löschen der Seeds (`Builder::insert_copies`).

| Operation | Tool | berührt / schneidet | Ergebnis |
|---|---|---|---|
| `ADD` | neuer Body | einen Body | vereinigt |
| `ADD` | Kopie | ihren Seed | vereinigt (Hälfte gespiegelt und zusammengefügt) |
| `ADD` | Kopie | einen anderen Body | vereinigt, mit ihrem Seed, wenn sie ihn berührt |
| `ADD` | Seed | einen anderen Body, den keine Kopie berührt | vereinigt |
| `ADD` | – | Body berührt nur einen Body, den ein Tool berührt | getrennt |
| `REMOVE` | Kopie und Seed | einen anderen Body | abgezogen, Seed verschwunden |
| `REMOVE` | Seed | keinen Body | Seed verschwunden |

### Belege

Gemessen an den Referenzen (STEP) und an der Berührung der Bodies vor der Operation, paarweise mit der Vereinigung des Kernels geprüft:

- Seed berührt einen Body, die Kopie auch: alle drei ein Body (00042600, 00079505, 00296595, 00316719; Circular Pattern 00388318, 00927239, 00938995).
- Seed berührt einen Body, den keine Kopie berührt: ein Body (00926642).
- Kopie berührt nur ihren Seed: ein Body (00031210 und weitere, 54 Mirror dieser Art in 61 korrekten Teilen).
- Circular Pattern `REMOVE`: Der Seed fehlt in der Referenz, und ihr Volumen ist um seinen Anteil im Body kleiner (00078364: 2460,605 − 2 · 15,760 = 2429,086; 00197783, 00320981, 00363260, 00634094; im korrekten 00748654 genau um das Volumen des Seeds, 20,713).

Von 101 Teilen mit Mirror oder Circular Pattern `ADD` (korrekt, mit falscher Zahl von Bodies oder `NoContact`) widerspricht der Regel nur 00545722: Dort ist die Spiegelebene eine Fläche des Seeds selbst, Seed und Bild teilen die Fläche, und die Referenz lässt beide getrennt. Das bleibt offen.

Gegenbeleg aus dem Lauf der Originalmodelle, 00555008 (Mirror `ADD` zweier Seeds): Seed A ist der große Body, Seed B sitzt mit einer ganzen Fläche auf ihm (z = 210) und endet 0,1 mm vor der Spiegelebene, sein Bild verfehlt ihn um 0,2 mm. Die Referenz des Originalmodells vereinigt A mit beiden Bildern und lässt B getrennt (2 Solids, Volumen 543 716,635 und 17 963 592,914). Die Regel oben macht B als Seed zum Tool, das A berührt, und vereinigt alles zu einem Body. Im aufbereiteten Programm (andere Richtungen der Kreise) berührt B sein Bild, und die Referenz hat einen Solid, wie die Regel. Seeds, die sich nur gegenseitig berühren, bleiben hier also getrennt, während in 00926642 ein Seed mit einem Body vereinigt wird, den keine Kopie berührt. Welche Regel beide erklärt (Art der Berührung, Seed gegen Seed, Reihenfolge der Vereinigung), ist mit diesen Teilen nicht zu entscheiden; offen.

## Gruppen der 140 Teile

Stand `b16624b95`, 140 Teile mit falscher Zahl von Bodies. Gruppiert nach dem ersten Feature, ab dem unsere Zahl von der der Referenz abweicht, und nach der Differenz des Volumens (gleiches Gesamtvolumen heißt: dieselbe Geometrie, anders vereinigt).

| Gruppe | Teile | Ursache | Stand |
|---|---|---|---|
| Mirror/Pattern `ADD`, Seed als Tool | 21 | Seeds nicht Tools der Vereinigung | gebaut (Regel oben) |
| Circular Pattern `REMOVE`, Seed als Tool | 5 | Seed blieb ein Body | gebaut (Regel oben) |
| Regionen einer Query: eine Linie liegt auf einer früheren Linie | ≥ 51 | Imprint-Kante einer Entity, die auf einer früheren liegt | gebaut, [library-imprint.md](library-imprint.md) |
| weitere Auswahl von Regionen (unser Volumen größer, meist ein Extrude) | ~30 | Region-Queries | offen |
| `ADD` mit mehreren Bodies im Scope | 5 | Kernel meldete ein Tool als getrennt, das einen Body nach dem ersten berührt | 1 gebaut (00852609), siehe unten |
| Kopie eines Mirror/Pattern `ADD`, die nichts berührt | 4 | Kernel scheitert mit `NoContact`, Referenz behält die Kopie | offen |
| Rest (dünne Tools, Kontakt nur an Kanten, Geometrie) | ~30 | verschieden | offen |

### Imprint-Kanten einer Entity, die auf einer früheren liegt

Liegt eine Linie eines Sketches ganz oder teilweise auf einer früheren Linie, so nennt eine Region-Query mit einer Imprint-Kante `derivedFrom` der späteren Linie in der Referenz die Region auf ihrer Seite nicht (00080756: `E1.bottom` auf `E0.bottom`, die Region über `E2` fehlt in der Referenz; 00067951: die Arme eines Kreuzes, deren Enden auf dem inneren Rechteck liegen). Der Translator lässt dagegen jede zusammenfallende Quelle ihr gemeinsames Stück nennen (Modul-Doku des Translators, Commit `d6c8383f5` für die Originalmodelle). Von den Programmen mit diesem Muster sind 40 korrekt, 51 haben eine falsche Zahl von Bodies und 62 einen anderen Grund in `Built`. Die Regel gehört zum Block IMPRINT-Queries; eine Änderung muss die Originalmodelle mitprüfen. Gebaut ist die Regel der frühesten Quelle (Entscheidung und Messung in [library-imprint.md](library-imprint.md), „Zusammenfallende Quellen“): Ein gemeinsames Stück ist eine Kante der frühesten Entity, eine spätere nennt dort keine Face; aufbereitet 69 → 139 der Programme mit übereinanderliegenden Linien, ursprünglich 127 → 58 als bekannte Folge der verlorenen Reihenfolge der Originalmodelle.

### `ADD` mit mehreren Bodies im Scope

Die Vereinigung des Kernels nimmt den ersten Body des Scope als Target und die anderen mit den Tools als Tools. Ein Body des Scope, der den ersten nur an einer Kante berührt, wird beiseitegelegt und später wieder vereinigt; nimmt ihn dann ein Tool auf, das schon ein eigenes Stück war, trägt das Ergebnis den Namen des Tools. Der Kernel meldete das Tool deshalb als getrennt (`NoContact`), obwohl es einen Body des Scope berührt (00852609: Schaft und Kopf, der den Schaft nur am Rand berührt, je mit einem Querstück aus einem Extrude). Gebaut: Ein Tool bleibt getrennt, wenn der Body, in dem es liegt, keine Fläche eines Body des Scope hat, erkannt an den Namen dieser Flächen vor der Vereinigung; der Name des Body entscheidet nicht (`tool.rs`, `add`). Damit gilt der Vertrag von `ToolOperation::apply` („ein Tool, das keinen Body des Scope berührt“) unabhängig davon, in welcher Reihenfolge die Vereinigung die Stücke aufnimmt.

Offen: 00702254 (ein Rohr wird in der Referenz mit einem Stopfen vereinigt, den nur das Tool berührt; das Tool berührt das Rohr nur in einer Kreiskante). Ob die Referenz Kanten als Berührung zählt oder Bodies über eine Fläche weiter vereinigt, ist mit einem Teil nicht zu entscheiden; 00852609 (zwei Bodies, die sich an einer Kante berühren, bleiben getrennt) spricht gegen beides als allgemeine Regel.
