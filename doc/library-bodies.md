# Zahl der Bodies im Lauf der Library

Teil von [library-goal.md](library-goal.md): die gebauten Teile (`Built`), deren erster Grund eine andere Zahl von Bodies als die der Referenz ist (`2 bodies (2 solids) instead of 1 bodies (1 solids)`, die erste Zahl unsere).

## Ziel

Der Translator baut aus einem Programm so viele Bodies wie CADFS, weil er dessen Operationen mit derselben Regel für das Vereinigen übersetzt. Keine Regel für einzelne Teile: Jede Regel unten erklärt alle Teile, die sie betrifft, auch die bereits korrekten.

## Prinzip: die Seeds sind Tools

Ein `ADD` oder `REMOVE` von CADFS wirkt mit seinen **Tools** auf die anderen Bodies:

- Die Tools sind die neuen Bodies der Operation (die Körper eines Extrude, Revolve, Sweep oder Loft, die Kopien eines Mirror oder Pattern) und bei einem Mirror oder Pattern von Bodies zusätzlich die **Seeds**, die Bodies, die er kopiert.
- `ADD`: Der Scope sind alle Seeds und jeder andere Body, den ein Tool berührt; alles darin wird vereinigt. Ein Body, den kein Tool berührt, bleibt, wie er ist, auch wenn er einen Body berührt, den ein Tool berührt.
- **Berühren** heißt: Volumen teilen oder sich innerhalb der Toleranz in einer Fläche, einer Kante oder einem Punkt treffen. Die Vereinigung des Scope mit den Tools verbindet dann, was Volumen oder eine Fläche teilt; Bodies, die sich nur in einer Kante oder einem Punkt treffen, bleiben getrennt. Ein Tool, das nur in einer Kante an einen Body stößt, holt ihn also in den Scope, und teilt dieser Body eine Fläche mit einem anderen Body des Scope, werden beide ein Body.
- Ein Tool, das nichts berührt, bleibt ein Body für sich: die Körper eines Extrudes ebenso wie die Kopien eines Mirror oder Pattern.
- `REMOVE`: Die Tools werden von jedem anderen Body abgezogen; die Seeds sind danach verschwunden wie die Kopien, auch wo sie mit keinem Body Volumen teilen. Ist außer den Seeds kein Body da, scheitert die Operation (`EmptyScope`).
- `INTERSECT` bleibt, wie es ist: jeder Body, auch der Seed, geschnitten mit den Kopien (ein Beleg, 00236995, passt dazu; ob der Seed dort Tool ist, entscheidet er nicht).

Im Kernel: `ADD` ist `ToolOperation::Add` mit diesem Scope; die Kopien sind die Tools des Kernels, die Seeds Bodies seines Scope (wie Merge solids beim Mirror, [pattern.md](pattern.md) Abschnitt 5). Der Translator bestimmt den Scope (`Builder::touched`): Die Tools sind die neuen Bodies einer Vorschau des Features ohne Boolean und die Seeds; ob ein Tool einen Body berührt, entscheidet `AnalysisWorld::bodies_touch` (zwei Faces innerhalb der Summe ihrer Toleranzen, oder ein Body im anderen). Bleibt ein Tool getrennt, meldet `ToolOperation::Add` `NoContact`, weil der Anwender im Kernel Material hinzufügen wollte; der Translator baut dann, was CADFS baut: beim Extrude ein zweites Feature mit den getrennten Regionen als neue Bodies (`Builder::separate`), beim Mirror und Pattern die Kopien als neue Bodies und eine Vereinigung des Scope mit allen Kopien als weiteres Feature, in der die Kopien, die nichts berühren, bleiben, wie sie sind (`Builder::insert_copies`). `REMOVE` ist `ToolOperation::Remove` auf allen Bodies außer den Seeds, danach ein weiteres Feature des Programm-Features: die Subtraktion der Seeds von diesen Bodies ohne Behalten der Tools, oder, wo sie nichts abzieht, das Löschen der Seeds (`Builder::insert_copies`).

| Operation | Tool | berührt / schneidet | Ergebnis |
|---|---|---|---|
| `ADD` | neuer Body | einen Body | vereinigt |
| `ADD` | Kopie | ihren Seed | vereinigt (Hälfte gespiegelt und zusammengefügt) |
| `ADD` | Kopie | einen anderen Body | vereinigt, mit ihrem Seed, wenn sie ihn berührt |
| `ADD` | Seed | einen anderen Body, den keine Kopie berührt | vereinigt |
| `ADD` | – | Body berührt nur einen Body, den ein Tool berührt | getrennt |
| `ADD` | neuer Body oder Kopie | einen Body nur in einer Kante oder einem Punkt | im Scope; mit den Bodies vereinigt, mit denen er eine Fläche oder Volumen teilt |
| `ADD` | neuer Body oder Kopie | nichts | eigener Body |
| `REMOVE` | Kopie und Seed | einen anderen Body | abgezogen, Seed verschwunden |
| `REMOVE` | Seed | keinen Body | Seed verschwunden |

### Belege

Gemessen an den Referenzen (STEP) und an der Berührung der Bodies vor der Operation, paarweise mit der Vereinigung des Kernels geprüft:

- Seed berührt einen Body, die Kopie auch: alle drei ein Body (00042600, 00079505, 00296595, 00316719; Circular Pattern 00388318, 00927239, 00938995).
- Seed berührt einen Body, den keine Kopie berührt: ein Body (00926642).
- Kopie berührt nur ihren Seed: ein Body (00031210 und weitere, 54 Mirror dieser Art in 61 korrekten Teilen).
- Circular Pattern `REMOVE`: Der Seed fehlt in der Referenz, und ihr Volumen ist um seinen Anteil im Body kleiner (00078364: 2460,605 − 2 · 15,760 = 2429,086; 00197783, 00320981, 00363260, 00634094; im korrekten 00748654 genau um das Volumen des Seeds, 20,713).

- Ein Tool berührt einen Body nur in einer Kante, und dieser Body teilt eine Fläche mit einem anderen Body, den das Tool berührt: alle ein Body. 00749404: Die Platte (ein eigener Body, `NEW`) liegt mit ihrer Unterseite auf dem Rahmen; das Tool eines späteren `ADD` (bis zur Unterseite der Platte) teilt eine Fläche mit dem Rahmen und stößt nur entlang der Kante y = −600 an die Platte; die Referenz hat Rahmen und Platte als einen Solid. 00702254: ein Stopfen im Rohr, das Tool berührt den Stopfen in einer Fläche und das Rohr nur in einer Kreiskante; die Referenz vereinigt Rohr und Stopfen. Mit der Regel ebenso korrekt: 00160388, 00551518, 00944092, 00962773.
- Kopien eines Mirror oder Circular Pattern `ADD`, die nichts berühren, bleiben Bodies für sich (00017759: vier von fünf Bildern ohne Berührung, die Referenz hat sie als eigene Solids; das Teil scheitert danach an einer Kante der Kopie eines Blends). Mit der Regel korrekt: 00066361, 00304532, 00951959; 00351731 schon durch die Berührung in einer Kante.
- Lauf der Originalmodelle: 00160388 und 00962773 sind dort nicht mehr korrekt. In 00962773 sind Geometrie und Volumen beider Referenzen gleich (8 670 072); die aufbereitete vereinigt die Stange, die den Zylinder nur in einer Kante berührt, mit ihm, die ursprüngliche nicht. Die Referenzen widersprechen sich; das Ziel ist der aufbereitete Lauf (wie in [library-imprint.md](library-imprint.md), „Zusammenfallende Quellen“).

Von 101 Teilen mit Mirror oder Circular Pattern `ADD` (korrekt, mit falscher Zahl von Bodies oder `NoContact`) widerspricht der Regel nur 00545722: Dort ist die Spiegelebene eine Fläche des Seeds selbst, Seed und Bild teilen die Fläche, und die Referenz lässt beide getrennt. Das bleibt offen.

Gegenbeleg aus dem Lauf der Originalmodelle, 00555008 (Mirror `ADD` zweier Seeds): Seed A ist der große Body, Seed B sitzt mit einer ganzen Fläche auf ihm (z = 210) und endet 0,1 mm vor der Spiegelebene, sein Bild verfehlt ihn um 0,2 mm. Die Referenz des Originalmodells vereinigt A mit beiden Bildern und lässt B getrennt (2 Solids, Volumen 543 716,635 und 17 963 592,914). Die Regel oben macht B als Seed zum Tool, das A berührt, und vereinigt alles zu einem Body. Im aufbereiteten Programm (andere Richtungen der Kreise) berührt B sein Bild, und die Referenz hat einen Solid, wie die Regel. Seeds, die sich nur gegenseitig berühren, bleiben hier also getrennt, während in 00926642 ein Seed mit einem Body vereinigt wird, den keine Kopie berührt. Welche Regel beide erklärt (Art der Berührung, Seed gegen Seed, Reihenfolge der Vereinigung), ist mit diesen Teilen nicht zu entscheiden; offen.

## Gruppen der 74 Teile

Stand `0819afd7a`, 74 Teile mit falscher Zahl von Bodies, dazu die 7 Teile, deren Mirror oder Circular Pattern `ADD` mit `NoContact` scheitert. Gruppiert wie unten; „übereinanderliegende Linien“ heißt: ein Sketch des Programms hat eine Linie auf einer früheren, und eine Query nennt eine von beiden (Scan der Programme).

| Gruppe | Teile | Ursache | Stand |
|---|---|---|---|
| Tool berührt einen Body nur in einer Kante | 6 | Body nicht im Scope | gebaut (Regel oben): 6 korrekt, in der Vereinigung des Kernels dazu die beiseitegelegten Bodies |
| Kopie eines Mirror/Pattern `ADD`, die nichts berührt (`NoContact`) | 7 | Kernel scheitert, Referenz behält die Kopie | gebaut (Regel oben): 4 korrekt, 3 scheitern danach anders (00017759 Kante der Kopie eines Blends, 00228192 Reihenfolge von Schnitten, 00711879 `BelowMinimumSize` im Boolean) |
| übereinanderliegende Linien, eine Query nennt eine von beiden | 28 | Regionen der Imprint-Queries (die früheste Quelle erklärt nicht alle, z. B. 00711062 im Volumen; keine Regel erklärt alle, höchstens acht Teile hängen an ihr: [library-imprint.md](library-imprint.md), „Wer ein gemeinsames Stück nennt: Kandidaten“) | Block IMPRINT-Queries, gemessen |
| übereinanderliegende Linien, die keine Query nennt | 8 | nicht untersucht | offen |
| Referenz hat Bodies mehrfach, deckungsgleich | 8 | 00410232: ein Surface-Extrude einer Linie, die Referenz hat drei gleiche Sheets; 00945432 sechs gleiche Zylinder; 00057299, 00076476 doppelte Solids. Das Programm trägt das nicht | nicht herleitbar |
| weitere Auswahl von Regionen (Volumen weicht ab) | ~19 | Region-Queries, meist das erste Extrude | Block IMPRINT-Queries |
| Text: Glyphen 2 µm neben den Kanten des Modells | 1 | 00346500: der Body der Glyphen bleibt getrennt, das Tool kommt ihm nur auf 2,2 · 10⁻³ mm nahe | Block Text |
| Berührung auf einer Fläche von 10⁻⁵ mm² | 1 | 00138138: zwei Bodies teilen eine winzige Fläche, die Referenz lässt sie getrennt | offen |
| Spiegelebene ist eine Fläche des Seeds | 1 | 00545722 | offen (siehe oben) |
| Rest | 2 | Sheets (00190091), dünnes Tool (00237521) | offen |

## Gruppen der 140 Teile (früherer Stand)

Stand `b16624b95`, 140 Teile mit falscher Zahl von Bodies. Gruppiert nach dem ersten Feature, ab dem unsere Zahl von der der Referenz abweicht, und nach der Differenz des Volumens (gleiches Gesamtvolumen heißt: dieselbe Geometrie, anders vereinigt).

| Gruppe | Teile | Ursache | Stand |
|---|---|---|---|
| Mirror/Pattern `ADD`, Seed als Tool | 21 | Seeds nicht Tools der Vereinigung | gebaut (Regel oben) |
| Circular Pattern `REMOVE`, Seed als Tool | 5 | Seed blieb ein Body | gebaut (Regel oben) |
| Regionen einer Query: eine Linie liegt auf einer früheren Linie | ≥ 51 | Imprint-Kante einer Entity, die auf einer früheren liegt | gebaut, [library-imprint.md](library-imprint.md) |
| weitere Auswahl von Regionen (unser Volumen größer, meist ein Extrude) | ~30 | Region-Queries | offen |
| `ADD` mit mehreren Bodies im Scope | 5 | Kernel meldete ein Tool als getrennt, das einen Body nach dem ersten berührt | 1 gebaut (00852609), siehe unten |
| Kopie eines Mirror/Pattern `ADD`, die nichts berührt | 4 | Kernel scheitert mit `NoContact`, Referenz behält die Kopie | gebaut (Regel oben) |
| Rest (dünne Tools, Kontakt nur an Kanten, Geometrie) | ~30 | verschieden | offen |

### Imprint-Kanten einer Entity, die auf einer früheren liegt

Liegt eine Linie eines Sketches ganz oder teilweise auf einer früheren Linie, so nennt eine Region-Query mit einer Imprint-Kante `derivedFrom` der späteren Linie in der Referenz die Region auf ihrer Seite nicht (00080756: `E1.bottom` auf `E0.bottom`, die Region über `E2` fehlt in der Referenz; 00067951: die Arme eines Kreuzes, deren Enden auf dem inneren Rechteck liegen). Der Translator lässt dagegen jede zusammenfallende Quelle ihr gemeinsames Stück nennen (Modul-Doku des Translators, Commit `d6c8383f5` für die Originalmodelle). Von den Programmen mit diesem Muster sind 40 korrekt, 51 haben eine falsche Zahl von Bodies und 62 einen anderen Grund in `Built`. Die Regel gehört zum Block IMPRINT-Queries; eine Änderung muss die Originalmodelle mitprüfen. Gebaut ist die Regel der frühesten Quelle (Entscheidung und Messung in [library-imprint.md](library-imprint.md), „Zusammenfallende Quellen“): Ein gemeinsames Stück ist eine Kante der frühesten Entity, eine spätere nennt dort keine Face; aufbereitet 69 → 139 der Programme mit übereinanderliegenden Linien, ursprünglich 127 → 58 als bekannte Folge der verlorenen Reihenfolge der Originalmodelle.

### `ADD` mit mehreren Bodies im Scope

Die Vereinigung des Kernels nimmt den ersten Body des Scope als Target und die anderen mit den Tools als Tools. Ein Body des Scope, der den ersten nur an einer Kante berührt, wird beiseitegelegt und später wieder vereinigt; nimmt ihn dann ein Tool auf, das schon ein eigenes Stück war, trägt das Ergebnis den Namen des Tools. Der Kernel meldete das Tool deshalb als getrennt (`NoContact`), obwohl es einen Body des Scope berührt (00852609: Schaft und Kopf, der den Schaft nur am Rand berührt, je mit einem Querstück aus einem Extrude). Gebaut: Ein Tool bleibt getrennt, wenn der Body, in dem es liegt, keine Fläche eines Body des Scope hat, erkannt an den Namen dieser Flächen vor der Vereinigung; der Name des Body entscheidet nicht (`tool.rs`, `add`). Damit gilt der Vertrag von `ToolOperation::apply` („ein Tool, das keinen Body des Scope berührt“) unabhängig davon, in welcher Reihenfolge die Vereinigung die Stücke aufnimmt.

00702254 (ein Rohr wird in der Referenz mit einem Stopfen vereinigt, den nur das Tool berührt; das Tool berührt das Rohr nur in einer Kreiskante) ist mit der Berührung in einer Kante erklärt (Prinzip oben): Das Rohr ist im Scope, und Rohr und Stopfen teilen eine Fläche. 00852609 widerspricht dem nicht: Schaft und Kopf sind beide im Scope, berühren sich aber nur in einer Kante und bleiben getrennt.

### Vereinigung von Bodies, die beiseitegelegt sind

Die Vereinigung des Kernels (`OperationsWorld::boolean` mit `Unite`) nimmt die Tools nacheinander und legt ein Tool beiseite, das die Bodies nur in einer Kante oder einem Punkt berührt; es wird wieder vereinigt, sobald die Bodies gewachsen sind. Wurden alle folgenden Tools ebenfalls beiseitegelegt, blieben sie getrennt, auch wo sie untereinander eine Fläche teilen: Das Ergebnis war nicht die Vereinigung der Operanden und hing von der Reihenfolge der Tools ab. Mit der Berührung in einer Kante kommt das im Scope vor (00050353, 00558140, 00566680: Rahmen im Scope über eine Kante, das Tool teilt eine Fläche mit einem anderen Body des Scope). Gebaut: Die Bodies, die am Ende beiseiteliegen, werden untereinander vereinigt, und was das lässt, kommt zu den Bodies (`steps` in `boolean.rs`).
