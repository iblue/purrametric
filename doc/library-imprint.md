# IMPRINT-Queries von Sketch-Regionen

Teil des Ziels [library-goal.md](library-goal.md), Block IMPRINT-Queries. Daneben: [library-bodies.md](library-bodies.md) (falsche Zahl von Bodies, dort „Offen“ 1 zu übereinanderliegenden Linien).

## Ziel

Eine Query `makeQuery(id + "F0.imprint", "IMPRINT", FACE, …)` nennt Faces des Imprints eines Sketches über Imprint-Kanten (`IMPRINT`, `EDGE`, `derivedFrom` einer Entity oder einer Kante des Modells) mit einem Sense ±1 und Vertices (`INTERSECT` zweier Quellen, ggf. mit `OD(k)`). Der Translator übersetzt sie strukturell in Regionen des Kernel-Sketches (`Builder::imprint_region`, `ImprintEdge::bounds`, `Builder::runs_against_face` in `kernel/crates/testing/src/translator.rs`), nie über Positionen oder Sonderregeln für einzelne Teile.

## Prinzip

**Die Query ist ein Filter über die Imprint-Faces von CADFS:** Sie nennt jede Face, die neben jeder ihrer Kanten liegt, auf deren Seite und zwischen deren Vertices – eine, mehrere oder keine. Die Imprint-Faces sind die Regionen des Sketches; liegt der Sketch auf einer Face des Modells, sind deren Kanten mit imprintet und teilen und schließen die Regionen. Außerhalb davon (jenseits der Kanten der Face, auf einer Konstruktions- oder Basisebene außerhalb aller Regionen) gibt es keine Face.

**Die Seite einer Kante wird in der Richtung gelesen, die CADFS dem Stück gibt:** der Richtung der Entity; liegt das Stück auf einer Kante der Face, der Richtung dieser Kante, denn CADFS behält dort die Kante der Face. Diese Richtung folgt aus der Konstruktion der Kante: Eine Cap-Kante läuft wie ihre Entity, eine Rail zwischen zwei Sides desselben Sweeps gegen die Bewegung. Hat eine Kante mehrere Konstruktionen (Faces, die ein Boolean vereinigt hat, z. B. Cap-Kante des einen Extrudes und Rail des anderen), ist ihre Richtung nur bekannt, wenn alle übereinstimmen, nicht nach der Reihenfolge ihrer Prüfung.

**Ein Stück, auf dem mehrere Entities des Sketches liegen, ist eine Kante der frühesten von ihnen:** der mit dem kleinsten Namen, deren Kurve das Arrangement trägt (Schritt 4 der Regionen); bei Entities einer Art (Linien, Kreise, Bögen) ist das die im Programm früheste. Eine Query einer späteren Entity nennt an diesem Stück keine Face. Eine projizierte Kante der Face, die auf dem Stück liegt, nimmt es keiner Entity weg.

**Der Translator wendet den Filter auf die Regionen des Kernels an und ist genau dort unsupported, wo etwas, das er nicht kennt, das Ergebnis ändern könnte.**

## Herkunft der Leserichtung

| Kante der Face unter dem Stück | Leserichtung (`Reading`) |
|---|---|
| keine | die der Entity (Quelle, bei Kreisen mit der Richtung aus den Original-Sketches) – `Own` |
| Cap-Kante (Side und Start/End), deren Entities dieselbe Quellrichtung haben | die der Entities, gemessen an der Kurve der Kante im Kernel – `Inherited` |
| Rail zwischen zwei Sides desselben Sweeps | gegen die Bewegung – `Inherited` |
| Kante mit beiden Konstruktionen, die übereinstimmen | diese – `Inherited` |
| Cap-Kante, deren Entities verschiedene Quellrichtungen haben (Kreise aus den Original-Sketches), oder Konstruktionen, die nicht übereinstimmen | unbekannt – `Unknown` |
| Kante ohne Sweep (Boolean-Schnitt verschiedener Features, Blend, Bohrung, Loft, Wand eines Hollow …) | die der Entity, mangels Konstruktion – `Unconstructed` |

Die letzte Zeile ist keine abgeleitete Richtung, sondern das bisherige Verhalten: Die Richtung solcher Kanten in CADFS leitet der Translator nicht her. Ob sie bekannt ist, entscheidet sich nicht am einzelnen Teil (siehe „Offen“).

## Fälle

Nach der Zahl der Regionen, die neben allen Kanten der Query liegen (`Beside`):

| Regionen | was unbekannt ist | Ergebnis |
|---|---|---|
| eine | – | sie |
| eine | die Seite entlang einer Kante unbekannter Richtung (`Beside::Unread`) | sie: die Query wurde für eine Face neben dem Stück gemacht |
| eine | ein Vertex, den der Sketch nicht hat | sie: der Vertex unterscheidet nur |
| mehrere | – | alle |
| mehrere | ein Vertex, den der Sketch nicht hat | keine: der Vertex hätte sie unterschieden |
| mehrere | die Seite entlang einer Kante unbekannter Richtung | unsupported (`an imprint edge on an edge of the face whose direction is unknown`) |
| keine | – | keine (Query für eine Face, die der Sketch nicht mehr hat) |
| keine | die Kanten der Face, die der Translator nicht imprinten konnte (`Imprint::Unknown`, z. B. ein Sketch auf einer Region eines anderen Sketches) | unsupported (`a region closed by the face of the sketch`) |
| keine | die Leserichtung eines Stücks auf einer Kante ohne Sweep (`Unconstructed`) | unsupported (`a region closed by the face of the sketch`) |
| keine | eine Entity der Query begrenzt keine Region (Bridge in einer Region) | unsupported (`an imprint edge that bounds no region`) |

Neu gegenüber dem Stand vorher: „keine Region auf der Seite“ heißt auf einer imprinteten Face und auf einer Konstruktionsebene, dass die Query nichts nennt (vorher pauschal unsupported für jeden Sketch auf einer Face oder Ebene); die Richtungen von Kanten vereinigter Faces werden aus ihren Konstruktionen bestimmt (vorher blieben vereinigte Faces ausgenommen); eine Kante, deren Konstruktionen sich widersprechen, gilt als unbekannt (vorher nach der Reihenfolge der Prüfung „Rail vor Cap“ entschieden), ebenso eine Cap-Kante, deren Entities verschiedene Quellrichtungen haben (vorher unsupported); ein Stück unter mehreren Entities gehört der frühesten (vorher konnte jede es nennen).

## Befunde, die nicht gebaut werden

### Reihenfolge von Schnitten (`OD(k)`)

221 Teile (195 + 26) nennen eine Imprint-Kante über die Reihenfolge der Schnitte zweier Entities, wo diese Reihenfolge die Regionen entscheidet. Beobachtet: Jedes Teil wurde mit jeder der ersten sechs Reihenfolgen gebaut und mit der Referenz verglichen.

- Aufbereitet: 104 Teile sind unter mindestens einer Reihenfolge korrekt, 117 unter keiner. 44 Teile mit genau einem Paar von zwei Schnitten haben genau eine korrekte Reihenfolge (eindeutiges Label).
- Keine geometrische Ordnung erklärt diese 44: entlang der ersten Entity (Kernel-Parameter) 21 von 44, entlang der zweiten 19, entlang des Kreises ab jedem Startwinkel (in 5°-Schritten) und in beiden Richtungen höchstens 15 von 22 bzw. 22 von 31, lexikographisch nach Sketch-Koordinaten (x, y) 28 bzw. (y, x) 31, nach Weltkoordinaten in jeder Achsenfolge und jedem Vorzeichen höchstens 30 von 44. Ob ein Schnitt ein Endpunkt ist, erklärt sie auch nicht (30 der 44 sind reine Kreuzungen).
- Beide Läufe zusammen: 47 Teile haben in beiden Läufen ein eindeutiges Label, bei 13 davon widersprechen sich die Läufe. Beispiel 00034012: derselbe Kreis (in den Original-Sketches gegen den Uhrzeigersinn, wie im aufbereiteten Programm), dieselbe Linie, dieselbe Query `OD(0)` – die aufbereitete Referenz nimmt den unteren Schnitt, die ursprüngliche den oberen.

Schluss: Die Reihenfolge ist keine Funktion der Geometrie des Programms. Dasselbe Programm mit denselben Richtungen ergibt in den zwei Referenzen verschiedene Reihenfolgen; sie ist eine innere Ordnung von CADFS, die sich zwischen der Entstehung der Modelle und der Erzeugung der aufbereiteten Referenzen geändert hat. Eine Regel, die beide Läufe erklärt, gibt es nicht. Die Teile bleiben unsupported.

### Zusammenfallende Quellen

Liegt eine Linie auf einer früheren Linie desselben Sketches und nennt eine Imprint-Query die spätere, so nennt sie in der aufbereiteten Referenz keine Face (00080756, 00067951, 00036976), in der ursprünglichen die Face neben dem gemeinsamen Stück. Ein Scan aller 10.000 Programme findet 263 Programme mit übereinanderliegenden Linien, die eine Imprint-Kante nennt. Gemessen vor der Entscheidung:

| Regel | aufbereitet korrekt | ursprünglich korrekt |
|---|---|---|
| jede Quelle nennt das gemeinsame Stück (`d6c8383f5`) | 65 | 124 |
| nur die früheste Quelle, deren Kurve das Arrangement trägt | 133 | 54 |

Programme, Sketches und die Reihenfolge der Entities sind in beiden Läufen gleich; nur die Referenzen unterscheiden sich. **Entscheidung (Koordinator, 22.11.): gebaut ist die zweite Regel**, siehe Prinzip. Begründung: Ziel ist der aufbereitete Lauf. Seine Referenzen sind das Ergebnis von CADFS für genau die aufbereiteten Programme, die der Translator liest. Die Referenzen der Originalmodelle stammen aus den nicht aufbereiteten Modellen, deren Reihenfolge und Geschichte der Entities die Aufbereitung verliert; eine Regel, die aus dem Programm gelesen wird, kann nur die aufbereiteten Referenzen erklären. Die Verluste im ursprünglichen Lauf sind die bekannte Folge dieser verlorenen Information, keine Fälle für eigene Regeln; sie stehen unter „Messungen“.

## Offen

- **Wände eines Hollow.** Eine Kante zwischen einer Face und der Wand eines Hollow (`Offset` einer Face) ist keine Kante eines Sweeps, sondern eine, die der Hollow erzeugt. Sie als Rail oder Cap-Kante der Face zu lesen, deren Offset die Wand ist (Stand `6dee0060b`), machte 00247639 falsch (Kante einer Side mit der Wand einer anderen Side desselben Extrudes, gelesen als Rail) und 00609052 richtig (Kante einer Cap mit der Wand einer Side, gelesen als Cap-Kante). Zwei Fälle mit entgegengesetztem Ergebnis tragen keine Regel; die Lesart ist zurückgenommen, solche Kanten sind Kanten ohne Sweep. 00609052 ist damit wieder unsupported (`a region closed by the face of the sketch`).
- **Identische Duplikate.** Von 15 Programmen, in denen eine spätere Linie eine frühere genau deckt (gleich oder entgegengesetzt gezeichnet) und eine Query die spätere nennt, bestätigen 14 die Regel der frühesten Quelle; 00710981 widerspricht ihr (`E11.MirrorCS` deckt `E5` in gleicher Richtung, die Referenz extrudiert die Region, die die Query von `E11.MirrorCS` nennt). Weder die Richtung noch die Ordnung der Ids als Zeichenketten erklärt das: Die Ordnung der Ids widerspricht in vier Programmen, die mit der Regel korrekt werden (00198819, 00618622, 00630901, 00676373). 00710981 bleibt die eine Regression des aufbereiteten Laufs.
- **Kanten ohne Sweep.** Ihre Richtung in CADFS ist unbekannt. Wird sie als unbekannt behandelt (`Unknown` statt `Unconstructed`), werden aufbereitet 3 und ursprünglich 5 Teile mehr korrekt, aber in beiden Läufen 5 bisher korrekte Teile (00297916, 00408250, 00439991, 00719594, 00743159: Stücke auf Schnittkanten zweier Features mit Regionen auf beiden Seiten) unsupported – sie sind heute nur korrekt, weil die Richtung der Entity zufällig die von CADFS ist. Gebaut ist das bisherige Verhalten; eine Regel für die Richtung solcher Kanten fehlt.
- **Cap-Kanten vereinigter Faces, deren Entities entgegengesetzt laufen.** Gemessen wird die Richtung an der Kurve der Kante im Kernel, die nach der Vereinigung der Kurve einer der Entities folgt (der des älteren Bodies). Eine geometrische Prüfung, ob alle Entities gleich entlang der Kante laufen (sonst unbekannt), macht 9 bisher korrekte Teile unsupported (u. a. 00284508, 00417151, 00677248, 00729307, 00841331): CADFS gibt der vereinigten Kante dort die Richtung der älteren Kante. Die Hypothese „eine vereinigte Kante läuft wie die Kante des Bodies, zu dem vereinigt wird“ ist nicht gebaut und nicht geprüft; gebaut ist das bisherige Messen an der Kurve des Kernels.
- **Imprint fehlt** (Teil der 22 bzw. 19 mit `a region closed by the face of the sketch`): Sketches auf einer Region eines anderen Sketches (`Located::Region`, die Kanten sind Imprint-Kanten des anderen Sketches) und Faces, die nicht auf eine Face auflösen.
- **Imprint of model geometry** (52): Kanten des Imprints eines anderen Sketches (Sketch auf dessen Region) und Kanten des Modells, die nicht auf der Face des Sketches liegen.
- **Bridges** (`an imprint edge that bounds no region`, 18): Ein Versuch, die Region zu nennen, in der das Stück liegt, macht 3 von 18 korrekt; die übrigen nennen Linien außerhalb aller Regionen oder Konstruktionslinien.
- Vier vorher unsupported Teile scheitern jetzt mit `a region: qUnion` (00528446, 00783628, 00877147 aus der Gruppe „closed by the face“, 00994825 vorher `face query qUnion`): Ihre Queries nennen keine Region, die Referenz hat dort eine Face; die Ursache ist nicht untersucht.

## Messungen

### Früheste Quelle, Hollow-Kanten ohne Sweep

Gegen main `6dee0060b`, beide Läufe; gegen main `a94e1202e` nach dem Merge dieselben Unterschiede (Gruppen und Stichprobe aufbereitet 396 → 465, ursprünglich 445 → 375, alle im Bericht korrekten Teile +00247639, −00710981). Gruppen und Stichprobe wie unten (884 Teile), dazu alle 7756 Teile, die im Bericht des aufbereiteten Laufs korrekt sind, und die 1519 Teile der zweiten Stichprobe im ursprünglichen Lauf.

| Menge | aufbereitet | ursprünglich |
|---|---|---|
| Gruppen und Stichprobe (884) | 394 → 463 (+71, −2: 00609052, 00710981) | 444 → 374 (−70) |
| davon übereinanderliegende Linien (262) | 69 → 139 | 127 → 58 |
| alle im Bericht korrekten Teile (7756) | 7755 → 7755 (+00247639, −00710981) | – |
| zweite Stichprobe (1519) | – | 1519 → 1519 |

Die Verluste des ursprünglichen Laufs sind die bekannte Folge der Information, die die Aufbereitung verliert (siehe „Zusammenfallende Quellen“), keine Fälle für eigene Regeln. Bis auf 00609052 (Hollow-Kanten, siehe „Offen“) folgen sie aus der Regel der frühesten Quelle: 00024747, 00030537, 00067951, 00076476, 00077974, 00080439, 00080756, 00091320, 00095315, 00103681, 00114643, 00126918, 00165475, 00198819, 00199497, 00214365, 00249543, 00257572, 00275507, 00301391, 00307354, 00319081, 00320097, 00349308, 00364778, 00384923, 00405817, 00427570, 00449080, 00450518, 00484555, 00489479, 00496847, 00511359, 00525752, 00537680, 00541138, 00550102, 00551518, 00566916, 00591452, 00607187, 00615329, 00618622, 00628070, 00630901, 00631338, 00643483, 00675602, 00676373, 00686492, 00699942, 00710981, 00719986, 00735000, 00749404, 00772922, 00783553, 00803840, 00821514, 00845207, 00855901, 00917443, 00934883, 00966682, 00966994, 00968253, 00996037, 00998775.

### Filter, Leserichtung, Konstruktionen

Stand `64ac839bf` (main), das Binary dieses Stands gegen das Binary von main auf denselben Teilen, beide Läufe. Gruppen nach dem ersten Grund auf main (Vereinigung der Teile beider Läufe); korrekt vorher → nachher.

| Gruppe | Teile | aufbereitet | ursprünglich |
|---|---|---|---|
| `an imprint edge named by the order of intersections` | 195 | 0 → 0 | 0 → 0 |
| `… of many intersections` | 26 | 0 → 0 | 0 → 0 |
| `a region closed by the face of the sketch` | 80 | 0 → 34 | 12 → 26 |
| `imprint of model geometry makeQuery IMPRINT` | 53 | 1 → 1 | 1 → 1 |
| `an imprint edge that bounds no region` | 18 | 0 → 0 | 0 → 0 |
| übereinanderliegende Linien mit Imprint-Query (Scan) | 263 | 65 → 69 | 123 → 127 |
| Stichprobe, auf main in beiden Läufen korrekt (davon 200 mit Imprint-Queries eines Sketches auf einer Face) | 300 | 299 → 299 | 299 → 299 |
| alle übrigen auf main in beiden Läufen korrekten Teile mit Imprint-Queries eines Sketches auf einer Face oder Ebene, dazu 300 weitere | 1519 | 1519 → 1519 | 1519 → 1519 |

Über alle 884 Teile der Gruppen und der ersten Stichprobe: aufbereitet 360 → 394 korrekt (+34, 0 Regressionen), ursprünglich 430 → 444 (+14, 0 Regressionen). In der Gruppe „closed by the face“ bleiben 22 (aufbereitet) bzw. 19 (ursprünglich) unsupported mit demselben Grund: Sketches, deren Face der Translator nicht imprinten kann, und Stücke auf Kanten ohne Sweep.
