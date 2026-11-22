# IMPRINT-Queries von Sketch-Regionen

Teil des Ziels [library-goal.md](library-goal.md), Block IMPRINT-Queries. Daneben: [library-bodies.md](library-bodies.md) (falsche Zahl von Bodies, dort „Offen“ 1 zu übereinanderliegenden Linien).

## Ziel

Eine Query `makeQuery(id + "F0.imprint", "IMPRINT", FACE, …)` nennt Faces des Imprints eines Sketches über Imprint-Kanten (`IMPRINT`, `EDGE`, `derivedFrom` einer Entity oder einer Kante des Modells) mit einem Sense ±1 und Vertices (`INTERSECT` zweier Quellen, ggf. mit `OD(k)`). Der Translator übersetzt sie strukturell in Regionen des Kernel-Sketches (`Builder::imprint_region`, `ImprintEdge::bounds`, `Builder::runs_against_face` in `kernel/crates/testing/src/translator.rs`), nie über Positionen oder Sonderregeln für einzelne Teile.

## Prinzip

**Die Query ist ein Filter über die Imprint-Faces von CADFS:** Sie nennt jede Face, die neben jeder ihrer Kanten liegt, auf deren Seite und zwischen deren Vertices – eine, mehrere oder keine. Die Imprint-Faces sind die Regionen des Sketches; liegt der Sketch auf einer Face des Modells, sind deren Kanten mit imprintet und teilen und schließen die Regionen. Außerhalb davon (jenseits der Kanten der Face, auf einer Konstruktions- oder Basisebene außerhalb aller Regionen) gibt es keine Face.

**Die Seite einer Kante wird in der Richtung gelesen, die CADFS dem Stück gibt:** der Richtung der Entity; liegt das Stück auf einer Kante der Face, der Richtung dieser Kante, denn CADFS behält dort die Kante der Face. Diese Richtung folgt aus der Konstruktion der Kante: Eine Cap-Kante läuft wie ihre Entity, eine Rail zwischen zwei Sides desselben Sweeps gegen die Bewegung. Hat eine Kante mehrere Konstruktionen (Faces, die ein Boolean vereinigt hat, z. B. Cap-Kante des einen Extrudes und Rail des anderen), ist ihre Richtung nur bekannt, wenn alle übereinstimmen, nicht nach der Reihenfolge ihrer Prüfung.

**Ein Stück, auf dem mehrere Entities des Sketches liegen, ist eine Kante der frühesten von ihnen:** der mit dem kleinsten Namen, deren Kurve das Arrangement trägt (Schritt 4 der Regionen); bei Entities einer Art (Linien, Kreise, Bögen) ist das die im Programm früheste. Eine Query einer späteren Entity nennt an diesem Stück keine Face. Eine projizierte Kante der Face, die auf dem Stück liegt, nimmt es keiner Entity weg.

**Der Translator wendet den Filter auf die Regionen des Kernels an und ist genau dort unsupported, wo etwas, das er nicht kennt, das Ergebnis ändern könnte.**

## Was ein Sketch imprintet

**Die Imprint-Faces eines Sketches S sind die Faces der ebenen Anordnung aus seinen Entities und den Kanten der Face, auf der er liegt.** Dazu zählen:

1. die Entities von S, die keine Konstruktionsgeometrie sind;
2. die Kanten der Face, auf der S liegt: einer Face des Modells ihre Kanten; einer Imprint-Face oder Region eines anderen Sketches T (`makeQuery(T.imprint, "IMPRINT", FACE, …)`, `qSketchRegion(T)`) deren Kanten, also die Stücke der Entities von T und der Kanten, die T selbst imprintet, auf ihrem Rand; eine Konstruktions- oder Basisebene hat keine.

**Eine Kante einer Face ist ein Stück ihres Randes.** Ein Stück, neben dem keine Face als Rand liegt, ist keine Imprint-Kante: Konstruktionsgeometrie, eine Linie außerhalb jeder Face und eine Bridge (ein Stück im Innern einer Region, das keine Fläche begrenzt). Eine Query, die nur dort eine Face sucht, nennt keine.

**Eine Kante, die aus der Face von S stammt, ist dieselbe Kante wie die, aus der sie stammt:** Eine Query nennt sie über `derivedFrom` der Kante von T (`makeQuery(T.imprint, "IMPRINT", EDGE, …)`) oder der Kante des Modells; ihre Leserichtung ist die dieser Kante (siehe Prinzip), und ein Feature aus Regionen von S nennt die Faces, die es aus ihr macht, über die Entity von T, aus der sie stammt (`OSD([sQuery(T, …)])`).

Der Kernel trägt das so: Eine Region eines Sketches steht in einer Projektion (`Convert`, auch `Offset` und `Intersection`) für ihre Kanten, die Stücke ihrer Loops, wie eine Face für ihre Kanten steht; der Translator gibt dem Sketch S die Projektion der Face, auf der er liegt. Eine Projektion einer Entity steht in den Queries für die Entity (`entity_origins` im Translator, wie schon die Projektion einer Kante für die Entities steht, aus denen ihre Faces gesweept sind).

| Face von S | Kante der Query | Stück im Kernel | Leserichtung |
|---|---|---|---|
| Basis- oder Konstruktionsebene | Entity von S | Segment eines Loops einer Region | Entity |
| Face des Modells | Entity von S | Segment | Kante der Face darunter, sonst Entity |
| Face des Modells | Kante des Modells | Projektion der Kante | Kante |
| Region von T | Entity von S | Segment | Kante von T darunter (Entity von T oder Kante der Face von T), sonst Entity |
| Region von T | Imprint-Kante von T | Projektion des Stücks von T | Kante von T |
| Region von T | Kante des Modells, die T imprintet | Projektion der Projektion in T | Kante |
| jede | Konstruktions-Entity | – | nennt keine Face |
| jede | Bridge in einer Region | – | nennt keine Face |
| jede | Stück außerhalb jeder Face | – | nennt keine Face |

Vorher: Ein Sketch auf einer Region eines anderen Sketches bekam nur die Kanten der Face des Modells unter beiden (oder keine), und eine Query einer Imprint-Kante des anderen Sketches war unsupported (`imprint of model geometry`); eine Query einer Konstruktions-Entity, einer Bridge oder eines Stücks außerhalb jeder Face war unsupported (`an imprint edge that bounds no region`).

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
| keine | die Kanten der Face, die der Translator nicht imprinten konnte (`Imprint::Unknown`: eine Face, die nicht auf eine Face des Modells oder Regionen eines Sketches auflöst, oder deren Kanten keine Projektion haben) | unsupported (`a region closed by the face of the sketch`) |
| keine | die Leserichtung eines Stücks auf einer Kante ohne Sweep (`Unconstructed`) | unsupported (`a region closed by the face of the sketch`) |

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

### Wer ein gemeinsames Stück nennt: Kandidaten

Gesucht war eine Regel, die auch die Gegenbeispiele der frühesten Quelle erklärt (00710981, 00711062). Ergebnis: Es gibt keine aus dem Programm lesbare Regel, die alle Fälle erklärt; die früheste Quelle bleibt die beste und ist weiter gebaut.

**Messung.** Ein Scan aller 10.000 Programme findet 1213 Programme mit einer Linie, die ganz oder teilweise auf einer anderen Linie desselben Sketches liegt (keine Konstruktionsgeometrie); in 344 davon nennt eine Imprint-Query eine der beiden (die frühere E oder die spätere L, `derivedFrom` einer `IMPRINT`-Kante). Jedes dieser Programme wurde mit vier globalen Regeln für das gemeinsame Stück P gebaut, Binary gegen Binary auf denselben Teilen, in beiden Läufen:

| Regel: P nennt … | aufbereitet korrekt | ursprünglich korrekt |
|---|---|---|
| die früheste Entity (gebaut) | 186 | 91 |
| keine Entity | 157 | 85 |
| jede Entity | 95 | 180 |
| die späteste Entity | 78 | 181 |
| für jedes Programm die beste der vier (Obergrenze) | 195 | – |

Aus den Regeln, unter denen ein Programm korrekt ist, folgt pro abgefragtem Paar eine Beobachtung: E nennt P, E nennt P nicht, L nennt P, L nennt P nicht (aufbereitet 322 Beobachtungen in 123 Programmen, ursprünglich 350 in 120). Daran gemessen, Beobachtungen erklärt / nicht erklärt:

| Kandidat | aufbereitet | ursprünglich |
|---|---|---|
| Reihenfolge im Programm, früheste nennt P | 311 / 11 | 65 / 285 |
| Reihenfolge der Namen als Zeichenketten | 283 / 39 | 92 / 258 |
| Reihenfolge einer Hash-Tabelle der Namen | 184 / 138 | – |
| die längere Entity nennt P | 254 / 68 | 59 / 291 |
| die kürzere Entity nennt P | 95 / 227 | 278 / 72 |
| die Entity, die ganz auf P liegt (Gleichstand: früheste / späteste / jede) | 101 / 221, 61 / 261, 73 / 249 | 274 / 76, 292 / 58, 308 / 42 |
| gleiche Richtung: früheste, entgegengesetzt: späteste / jede | 177 / 145, 213 / 109 | 150 / 200, 180 / 170 |
| keine Entity nennt P | 240 / 82 | 24 / 326 |
| jede Entity nennt P | 82 / 240 | 326 / 24 |

Die Reihenfolge im Programm erklärt den aufbereiteten Lauf fast ganz: Eine spätere Linie nennt das gemeinsame Stück nie (230 Beobachtungen, Ausnahme 00710981), die frühere fast immer. Die Reihenfolge der Namen und eine Hash-Ordnung scheiden aus (die Hash-Ordnung liegt beim Zufall). Im ursprünglichen Lauf nennt die spätere das Stück fast immer und die frühere meistens auch.

**Die Ausnahmen des aufbereiteten Laufs** (acht Programme, korrekt nur mit einer anderen Regel): Die frühere E nennt ihr Stück unter der späteren L nicht in 00017467, 00333466, 00711062, 00736806, 00887872 (L liegt ganz auf E) und 00562968, 00643030 (teilweise Überdeckung); die spätere nennt es in 00710981 (`E11.MirrorCS` deckt `E5` genau). Keine Eigenschaft der beiden Entities trennt sie von den Fällen, in denen E ihr Stück nennt (36 Beobachtungen mit L ganz auf E): Paare gleicher Gestalt verhalten sich entgegengesetzt.

| Programm | E, L | Gestalt | E nennt P |
|---|---|---|---|
| 00017467 | `E4`, `E6` | L am Anfang von E, gleiche Richtung, am Ende von L beginnt eine Linie, die E verlässt, E auf dem äußeren Rand | nein |
| 00702748 | `E0.left`, `E5.left` | ebenso | ja |
| 00573988 | `E0.bottom`, `E1.bottom` | ebenso | ja |
| 00887872 | `E0.bottom`, `E1.bottom` | Seite eines geschlossenen Rechtecks im Innern der Seite eines anderen, gleiche Richtung | nein |
| 00778205 | `E0.right`, `E1.right` | ebenso | ja |

Damit scheiden Richtung, Lage der gemeinsamen Enden, Länge, Art und Namen der Entities, ganze oder teilweise Überdeckung und Kopien eines Mirror oder Pattern als Regel aus. Der Scan der Verbindungen ergab einen Kandidaten: In sieben der acht Beobachtungen, in denen E schweigt, ist L mit ihrem Nachbarn im Programm verbunden (Ende von L ist Anfang der nächsten Entity oder Anfang von L Ende der vorigen, ein gezeichneter Linienzug), in keiner der 36, in denen E nennt. Gebaut zur Messung: „liegt eine verbundene spätere Linie ganz auf der frühesten, nennt das Stück keine Entity“. Aufbereitet +4 (00017467, 00333466, 00711062, 00736806), −1 (00971951: `E1` ganz auf `E0`, verbunden mit `E2`, beide abgefragt, die Referenz extrudiert die Region am gemeinsamen Stück); ursprünglich 91 → 95. **Nicht gebaut:** Die Bedingung wäre eine weitere Fallunterscheidung in der Entscheidung über das gemeinsame Stück, begründet mit vier Teilen, mit einem Gegenbeispiel, und ohne bekannten Mechanismus, warum die Nachbarschaft im Programm in CADFS zählt. 00887872, 00562968, 00643030 und 00710981 erklärt auch sie nicht.

**Was bleibt.** Von den 344 Programmen sind 149 unter keiner der vier Regeln korrekt: 112 mit demselben Ergebnis unter allen vier (40 `an imprint edge named by the order of intersections`, 21 `FeatureFailed`, 22 mit falschem Volumen oder falscher Zahl von Bodies, 29 mit verstreuten Gründen), 37 mit einem Ergebnis, das sich mit der Regel ändert, aber unter keiner stimmt (eine Mischung je Stück oder ein weiterer Grund; nicht aufgeteilt). Die etwa 100 Teile, die [library-bodies.md](library-bodies.md) und [library-volumes.md](library-volumes.md) den übereinanderliegenden Linien zuordnen, sind damit überwiegend keine Fälle der Regel für das gemeinsame Stück: Eine andere Wahl, wer es nennt, macht höchstens die acht Ausnahmen korrekt.

### Bridges sind keine Kanten

Gebaut und gemessen wurde zuerst die Lesart, eine Bridge (ein Stück im Innern einer Region, das keine Fläche begrenzt) sei eine Kante ihrer Region auf beiden Seiten (`Region::bridges` im Kernel). Von 31 Teilen, deren Queries eine Bridge oder ein Stück ohne Region nennen, sind damit 9 korrekt, mit „eine Bridge nennt keine Face“ 14: die Lesart als Kante macht 00199013 (bisher korrekt; die Bridge liegt zugleich auf einer späteren Linie), 00486068, 00627841, 00774601 und 00863248 falsch, und kein Teil braucht sie (00456287 und 00703236 sind in beiden Lesarten korrekt). Gebaut ist darum: Eine Bridge ist keine Imprint-Kante.

## Offen

- **Wände eines Hollow.** Eine Kante zwischen einer Face und der Wand eines Hollow (`Offset` einer Face) ist keine Kante eines Sweeps, sondern eine, die der Hollow erzeugt. Sie als Rail oder Cap-Kante der Face zu lesen, deren Offset die Wand ist (Stand `6dee0060b`), machte 00247639 falsch (Kante einer Side mit der Wand einer anderen Side desselben Extrudes, gelesen als Rail) und 00609052 richtig (Kante einer Cap mit der Wand einer Side, gelesen als Cap-Kante). Zwei Fälle mit entgegengesetztem Ergebnis tragen keine Regel; die Lesart ist zurückgenommen, solche Kanten sind Kanten ohne Sweep. 00609052 ist damit wieder unsupported (`a region closed by the face of the sketch`).
- **Identische Duplikate.** Von 15 Programmen, in denen eine spätere Linie eine frühere genau deckt (gleich oder entgegengesetzt gezeichnet) und eine Query die spätere nennt, bestätigen 14 die Regel der frühesten Quelle; 00710981 widerspricht ihr (`E11.MirrorCS` deckt `E5` in gleicher Richtung, die Referenz extrudiert die Region, die die Query von `E11.MirrorCS` nennt). Weder die Richtung noch die Ordnung der Ids als Zeichenketten erklärt das: Die Ordnung der Ids widerspricht in vier Programmen, die mit der Regel korrekt werden (00198819, 00618622, 00630901, 00676373). 00710981 bleibt die eine Regression des aufbereiteten Laufs. Mit den übrigen Ausnahmen der frühesten Quelle gemessen unter „Wer ein gemeinsames Stück nennt: Kandidaten“: keine Regel erklärt sie.
- **Kanten ohne Sweep.** Ihre Richtung in CADFS ist unbekannt. Wird sie als unbekannt behandelt (`Unknown` statt `Unconstructed`), werden aufbereitet 3 und ursprünglich 5 Teile mehr korrekt, aber in beiden Läufen 5 bisher korrekte Teile (00297916, 00408250, 00439991, 00719594, 00743159: Stücke auf Schnittkanten zweier Features mit Regionen auf beiden Seiten) unsupported – sie sind heute nur korrekt, weil die Richtung der Entity zufällig die von CADFS ist. Gebaut ist das bisherige Verhalten; eine Regel für die Richtung solcher Kanten fehlt.
- **Cap-Kanten vereinigter Faces, deren Entities entgegengesetzt laufen.** Gemessen wird die Richtung an der Kurve der Kante im Kernel, die nach der Vereinigung der Kurve einer der Entities folgt (der des älteren Bodies). Eine geometrische Prüfung, ob alle Entities gleich entlang der Kante laufen (sonst unbekannt), macht 9 bisher korrekte Teile unsupported (u. a. 00284508, 00417151, 00677248, 00729307, 00841331): CADFS gibt der vereinigten Kante dort die Richtung der älteren Kante. Die Hypothese „eine vereinigte Kante läuft wie die Kante des Bodies, zu dem vereinigt wird“ ist nicht gebaut und nicht geprüft; gebaut ist das bisherige Messen an der Kurve des Kernels.
- **Imprint fehlt** (`a region closed by the face of the sketch`): Faces, die nicht auf eine Face auflösen.
- **Imprint of model geometry** (35 nach dem Imprint von Regionen): Kanten des Modells, die nicht auf der Face des Sketches liegen. Drei Arten: die Query der Kante nennt im Kernel nichts (16, z. B. `COPY` oder `CAP_EDGE` eines Features, dessen Kante der Kernel anders benennt); sie nennt eine Kante einer anderen Face in derselben Ebene (8, z. B. 00193605: die Cap eines Extrudes benachbarter Regionen ist in CADFS eine Face, die `CAP_FACE` des Sketches nennt im Kernel eine von mehreren); die Face des Sketches ließ sich nicht imprinten (4). Das sind Fragen der Faces und Kanten des Modells, nicht des Imprints.
- Ein Sketch auf `qSketchRegion(T)` mit Filter imprintet die Stücke der Regionen, in die die Face von T die Regionen von T teilt; ob die Face von CADFS die ungeteilte Region ist, ist nicht geprüft.
- Vier vorher unsupported Teile scheitern jetzt mit `a region: qUnion` (00528446, 00783628, 00877147 aus der Gruppe „closed by the face“, 00994825 vorher `face query qUnion`): Ihre Queries nennen keine Region, die Referenz hat dort eine Face; die Ursache ist nicht untersucht.

## Messungen

### Imprint der Face, auf der ein Sketch liegt

Gegen main `a17a41faf`, beide Läufe, Binary gegen Binary auf denselben Teilen. Gruppen nach dem ersten Grund auf main; dazu alle Programme mit einem Sketch auf einer Imprint-Face oder Region eines anderen Sketches, dessen eigene Imprint-Faces eine Query nennt (161, davon 71 korrekt im letzten vollen Lauf). Korrekt vorher → nachher.

| Menge | Teile | aufbereitet | ursprünglich |
|---|---|---|---|
| `imprint of model geometry makeQuery IMPRINT` | 55 | 0 → 13 (35 bleiben mit demselben Grund) | 0 → 12 (35 bleiben) |
| `an imprint edge that bounds no region` | 24 | 0 → 13 (der Grund entfällt) | 0 → 10 |
| `a region: qUnion` | 17 | 0 → 2 | 0 → 2 |
| `a region closed by the face of the sketch` | 26 (ursprünglich 23) | 0 → 0 | 0 → 0 |
| Sketches auf Regionen eines anderen Sketches (Scan, ohne die Gruppen) | 132 | 72 → 83 | 59 → 72 |
| alle obigen zusammen | 252 | 72 → 111 (+39, 0 Regressionen) | 60 → 96 (+36, 0 Regressionen) |
| Gruppen und Stichproben des vorigen Branches (884, 300, 1519) ohne die obigen | 2457 | 2152 → 2152 (0 Regressionen) | davon die zweite Stichprobe (1481): 1481 → 1481 |
| alle übrigen im letzten vollen Lauf korrekten Teile mit Imprint-Queries eines Sketches auf einer Face | 465 | 465 → 465 | – |

Von den 35 übrigen `imprint of model geometry` sind alle Sketches auf Faces des Modells (siehe „Offen“); die 26 `closed by the face` sind Stücke auf Kanten ohne Sweep oder Faces, die der Translator nicht imprinten kann.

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
