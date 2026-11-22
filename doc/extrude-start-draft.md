# Extrude: Start-Offset, Draft, Richtung und Offset am Ende

Dieses Dokument legt fest, wie ein Extrude in einer Ebene parallel zum Sketch beginnt (Start-Offset), wie seine Seiten sich verjüngen oder weiten (Draft), in welche Richtung es geht (Richtung) und wie ein Ende an einem Objekt davor oder dahinter liegen kann (Offset am Ende). Es nennt Ziel, Prinzip, die Tabellen der Fälle, die Fehler, die Namen und die Übersetzung aus den Programmen der Library. Wie der Code dokumentiert wird, steht in [doku-schreiben.md](doku-schreiben.md); das übergeordnete Ziel der Library steht in [library-goal.md](library-goal.md).

## Ziel

Ein Extrude kann

1. **an einer Startebene beginnen**, die um einen Abstand s parallel zum Sketch liegt. in CADFS ist das ein Extrude mit zweiter Richtung auf derselben Seite wie die erste: Der Körper liegt zwischen den beiden Tiefen. Belegt durch die Referenzen: 00231205 extrudiert `foot_servo_width + 1.5` und als zweite Richtung `1.5` auf derselben Seite, der Körper ist `foot_servo_width` dick; 00435445 baut eine Platte zwischen 700 und 725 mm, unter der weitere Features die Beine von 0 bis 700 bauen.
2. **jede Seite mit einem Draft bauen**: Winkel α und Richtung (nach außen oder nach innen), je Seite. in CADFS `hasDraft`, `draftAngle`, `draftPullDirection` und für die zweite Richtung `hasSecondDirectionDraft`, `secondDirectionDraftAngle`, `secondDirectionDraftPullDirection`.

3. **in eine Richtung schräg zum Sketch gehen**, die eine Kante, eine Linie eines Sketches, eine planare Face, eine Konstruktionsebene oder eine Basisachse gibt. in CADFS ist das ein Extrude mehrerer Gruppen in Ebenen schräg zu der der ersten Entity: Es extrudiert alle in die Richtung der ersten ([library-volumes.md](library-volumes.md), Prinzip). Ein Parameter für die Richtung eines einzelnen Sketches kommt in den Programmen nicht vor; es ist derselbe Parameter.
4. **an einem Objekt mit einem Offset enden**: ein Ende bis zu einem Vertex, einer Face, dem nächsten Body oder einem Body, das um einen Abstand vor dem Objekt (zum Start hin) oder hinter ihm liegt. in CADFS `hasOffset`, `offsetDistance`, `offsetOppositeDirection` und für die zweite Richtung `hasSecondDirectionOffset`, `secondDirectionOffsetDistance`, `secondDirectionOffsetOppositeDirection`.

Alles ist ein Parameter des einen Extrude-Features mit Protokoll, Datei und UI, keine Nachbildung im Translator.

## Prinzip

### 1. Die Startebene ersetzt die Ebene des Sketches

Das Profil wird vor allem anderen um s · n in die Startebene verschoben, n die Richtung des Extrudes (die Normale des Sketches, mit `flip` umgekehrt). Von dort wird das Extrude gebaut, als läge der Sketch in der Startebene: Jede Länge, jedes Ende, die Kappe am Start und die Orte der Parameter beziehen sich auf die Startebene. s darf negativ sein (die Startebene liegt hinter dem Sketch). Ohne Offset (`ExtrudeStart::Sketch`) ist die Startebene die Ebene des Sketches; das ist der Spezialfall s = 0 und liefert dasselbe.

Weil s entlang n gemessen wird, wechselt die Startebene mit `flip` die Seite: Umgekehrt wird das ganze Extrude. Ein gespiegeltes Feature braucht deshalb nichts weiter als das umgekehrte `flip`, das es schon hat.

| Ende | mit Startebene |
|---|---|
| Blind L | von s bis s + L entlang n |
| Zwei Seiten | die erste ab der Startebene entlang n, die zweite ab ihr gegen n |
| Symmetric L | L/2 auf jeder Seite der Startebene |
| Up To Vertex | der Abstand des Punkts von der Startebene; er muss vor ihr liegen (`EndOnWrongSide`, `EndInSketchPlane` beziehen sich auf die Startebene) |
| Up To Face | die Ebene bzw. Fläche muss vor der Startebene liegen, gemessen von jedem Punkt des verschobenen Profils |
| Up To Next, Up To Body | die Faces, die das Profil jenseits der Startebene trifft; eine Startebene im Material beginnt im Material wie ein Sketch auf einer Face |
| Through All | die Bodies müssen vor der Startebene enden; die Länge ist die Diagonale der Box der Bodies und des verschobenen Profils |
| Surface | die Sheets aus den verschobenen Konturen, wie ohne Offset |

Der Offset hat keine eigenen Fehler; die vorhandenen gelten relativ zur Startebene. Ein Offset, der nicht endlich ist, ist eine verletzte Vorbedingung.

### 2. Draft: Der Rand wandert in seiner Ebene, Ecken bleiben Ecken

Eine Seite mit Draft (α, Richtung) ist der Körper, den das Profil überstreicht, während es von der Startebene aus entlang der Seite wandert und sein Rand in jeder Höhe h (dem Abstand von der Startebene) um h · tan α senkrecht zu sich in der Ebene wandert: von der Region weg (nach außen) oder in sie hinein (nach innen). Jede Edge des Profils wandert so für sich; benachbarte Edges werden bis dahin verlängert oder gekürzt, wo sie sich wieder treffen: Eine Ecke bleibt eine Ecke (keine Rundung), ein tangentialer Übergang bleibt tangential. Der Querschnitt in der Höhe 0 ist das Profil selbst, die Startebene ist die neutrale Ebene.

Daraus folgen die Flächen und Kanten, ohne weitere Regel:

| Zelle des Profils | Zelle der Seite | Geometrie |
|---|---|---|
| Line | Side Face | Ebene durch die Line, um α gegen die Richtung n geneigt |
| Arc, Circle | Side Face | Kegel um die Achse des Kreises mit dem halben Öffnungswinkel α; Radius r ± h · tan α (+, wo die Region im Kreis liegt und der Draft nach außen geht, oder außerhalb und nach innen) |
| Ellipse, Spline, andere | – | nicht gebaut: `Unsupported` (eine Fläche konstanten Drafts über einer solchen Kurve hat die Geometrie noch nicht) |
| Vertex, tangentialer Übergang | Side Edge | die gemeinsame Erzeugende beider Flächen: eine Gerade |
| Vertex zwischen zwei Lines | Side Edge | Schnitt zweier Ebenen: eine Gerade |
| Vertex zwischen Line und Arc, zwei Arcs | Side Edge | ein Kegelschnitt: Ebene ∩ Kegel liegt in der Ebene; zwei Kegel mit parallelen Achsen und demselben Winkel schneiden sich in einer Ebene, weil die quadratischen Glieder der beiden Gleichungen gleich sind. Exakt als rationale quadratische Kurve; wo er durch die Spitze eines Kegels läuft, eine Gerade |
| Face des Profils | Start Cap | das Profil in der Startebene |
| Face des Profils | End Cap | das gewanderte Profil am Ende: Lines und Kreise in der Ebene am Ende, geschnitten an den Enden der Side Edges |

Die Ecke am Ende ist der Punkt, an dem die Side Edge die Ebene am Ende trifft. Er ist eindeutig, weil die Side Edge auf demselben Zweig bleibt, auf dem sie am Vertex beginnt: Für Line–Arc ist die Ecke in jeder Höhe eine Wurzel einer quadratischen Gleichung, für Arc–Arc einer der zwei Schnittpunkte zweier Kreise; der Zweig ist durch das Vorzeichen am Vertex festgelegt und bleibt es, solange die Diskriminante über [0, H] positiv ist. Die Diskriminante ist in h quadratisch, ihr Minimum über das Intervall hat eine geschlossene Form.

**Geprüft wird am Ende.** Zwischen Start und Ende verläuft jede Größe so, dass ein gültiges Ende einen gültigen Körper bedeutet: Die Länge einer Line zwischen zwei Ecken und der Radius eines Kreises sind linear in h, also zwischen zwei positiven Werten positiv; eine Ecke existiert durchgehend, wenn die Diskriminante über das ganze Intervall positiv ist; ein Rand, der sich an einer Stelle überlappt, überlappt weiter, denn alle Edges wandern mit derselben Geschwindigkeit in dieselbe Richtung relativ zur Region.

**Ein Loop, der sich schließt.** Ein Loop endet, wo der gewanderte Loop keine Fläche mehr umschließt; seine Side Faces treffen sich in dem, was von ihm bleibt. Belegt durch die Referenzen: ein Quadrat von 10 nach innen mit 12° über 25 wird zur Doppelpyramide (00166866: 8 ebene Faces, Spitzen bei ±5/tan 12°), ein Loch, das bei einem Draft nach außen zuwächst, endet als Kegelspitze im Material (00324043).

| Was bleibt | Loop | Ergebnis |
|---|---|---|
| ein Punkt | ein Kreis allein, der auf seinen Mittelpunkt schrumpft | Kegel bis zur Spitze (Pol der Fläche), ohne Kante am Ende |
| ein Punkt | Lines, deren Ecken sich alle dort treffen, wo die erste Edge verschwindet (Quadrat, gleichseitiges Dreieck, jedes Tangentenpolygon) | Pyramide: jede Side Face ein Dreieck, die Side Edges laufen in einem Vertex zusammen |
| ein First | Lines, von denen zwei gegenüberliegende zusammenfallen (Rechteck) | nicht gebaut: `DraftCollapses` |
| eine Edge verschwindet allein, der Loop bleibt | Lines oder Arcs | nicht gebaut: `DraftCollapses` (ein früheres Ereignis des Straight Skeletons) |

Ein Loch, das sich schließt, fehlt in der Kappe am Ende. Ein äußerer Loop, der sich schließt, beendet den Körper: Es gibt keine Kappe am Ende. Ein äußerer Loop schließt sich nur, wo die Fläche schrumpft (Draft nach innen); jedes Loch wächst dann in ihn hinein, bevor er sich schließt (`DraftCrosses`). Welcher Loop außen liegt, folgt daher aus der Richtung: Bei einem Draft nach innen schließt sich nur ein äußerer Loop, nach außen nur ein Loch.

### 3. Draft je Seite

| Extent | Draft |
|---|---|
| One Side | der Draft der Seite (`draft`) |
| Two Sides | `draft` für die erste Seite, `secondDraft` für die zweite, jede für sich |
| Symmetric | `draft` für beide Hälften: jede verjüngt bzw. weitet sich von der Startebene weg |

Eine Seite ohne Draft ist das Prisma wie bisher. Der Spezialfall eines Prismas durch beide Seiten gilt nur, wo keine Seite einen Draft hat; eine Seite mit Draft ist immer ein Tool für sich, die Tools beider Seiten werden vereinigt (wie bei Enden an Flächen und Bodies). Das deckt sich mit den Referenzen: 00568407 (Symmetric, 45°) hat zehn ebene Faces, die vier Seiten sind an der Ebene des Sketches geteilt.

Endet eine Seite mit Draft nicht an einer Länge (Up To Face, Up To Next, Up To Body, Through All), reicht ihr Tool so weit wie das gerade Tool (bis zur Reichweite der Seite) und wird dort geschnitten wie dieses; der Draft gilt bis zur Reichweite. Ein Draft nach innen, der das Profil vor der Reichweite schließt, scheitert dann, auch wenn das Ende näher läge (siehe Offene Punkte).

Ein Surface (Sheets aus Konturen) hat keinen Draft: Eine offene Kontur hat kein Außen und kein Innen (`DraftOnSurface`).

### 4. Fehler

| Fall | Fehler |
|---|---|
| α nicht in (0°, 90°) | `ParameterError::DraftAngleOutOfRange` |
| Draft eines Surface | `ParameterError::DraftOnSurface` |
| eine Edge, die weder Line noch Kreis ist | `SweepError::Unsupported(edge)`, derselbe Code wie für eine Edge, die sich nicht drehen lässt: Es gibt keine Fläche dafür |
| eine Edge schrumpft bis zum Ende auf nichts oder kehrt sich um (Line zwischen zwei Ecken, Arc), ohne dass der Loop sich in einem Punkt schließt, oder zwei benachbarte gewanderte Edges treffen sich nicht mehr | `SweepError::DraftCollapses(edge)` |
| ein äußerer Loop schließt sich, während ein Loch in ihn wächst | `SweepError::DraftCrosses(edge, edge)` |
| das gewanderte Profil am Ende kreuzt sich selbst oder einen anderen Loop | `SweepError::DraftCrosses(edge, edge)` |

### 5. Namen

Die Namen hängen nicht vom Draft und nicht vom Offset ab: Side Faces `Side(entity)`, die Kappe an der Startebene `Start(regions)`, die am Ende `End(regions)`, wie beim geraden Extrude. Wer Draft oder Offset ein- oder ausschaltet, behält die Referenzen auf die Faces. Die Zellen sind dieselben (`SweepCell`): Die Side Face einer Edge, die Kopie der Edge am Start und ihre gewanderte Kopie am Ende, die Side Edge eines Vertex.

### 6. Übersetzung aus den Programmen

CADFS misst beide Tiefen vom Sketch. Die zweite Richtung liegt auf der Seite der ersten, wo `secondDirectionOppositeDirection` (true, wenn das Programm nichts sagt) gleich der Richtung der ersten ist, jeweils mit dem Vorzeichen einer Blind-Tiefe (siehe `Builder::extrude`).

| erste | zweite (auf derselben Seite) | Kernel |
|---|---|---|
| Blind d₁ | Blind d₂, 0 < d₂ < d₁ | Start-Offset d₂, One Side Blind d₁ − d₂ |
| Blind d₁ | Blind d₂ ≥ d₁ | nicht übersetzt (die zweite Tiefe reicht über die erste) |
| beliebig | Blind 0 | One Side ohne Offset |
| Through All, Up To … | Blind d₂ > 0 | Start-Offset d₂, One Side mit dem Ende der ersten |
| beliebig | Up To … | nicht übersetzt (From: Surface ist nicht gebaut) |

Draft: `hasDraft` mit `draftAngle` (Vorgabe 3°) und `draftPullDirection` (false: nach außen, true: nach innen; belegt durch 00052995, ein Kreis mit 5°, der mit der Vorgabe wächst, und 00137536, ein Kreis mit 10° und `true`, der schrumpft) ist der Draft der ersten Seite bzw. bei Symmetric beider Hälften; `hasSecondDirectionDraft` mit den Feldern der zweiten Richtung der Draft der zweiten Seite. Ein Winkel von 0 ist kein Draft; ein negativer Winkel ist der Draft der anderen Richtung.

### 7. Richtung: jede Länge entlang d, die Kappen parallel zum Sketch

Das Extrude hat eine Richtung d, einen Einheitsvektor. Ohne Wahl ist d die Normale z des Sketches. Mit Wahl (`direction`, eine `AxisChoice` wie die Richtung eines linearen Musters) ist d die Richtung, die das Objekt gibt (`AxisChoice::chosen`: eine gerade Kante oder Linie ihre Richtung, ein Kreis, Bogen oder eine Face auf einer Rotationsfläche ihre Achse, eine planare Face oder Konstruktionsebene ihre Normale, eine Basisachse ihre Richtung), umgedreht auf die Seite der Normale des Sketches (d · z > 0). `flip` kehrt d um, wie es ohne Wahl die Normale umkehrt. Das n der Abschnitte 1 bis 6 ist dieses d: Jede Seite geht entlang d (die erste) oder gegen d (die zweite).

Daraus folgt alles, ohne weitere Regel:

- **Jede Länge wird entlang d gemessen**: die Tiefe ist die Länge der Side Edges, nicht die Höhe über dem Sketch. Ein Profil der Fläche A, um L extrudiert, hat das Volumen A · L · (d · z). Belegt durch 00098000: 20 Bodies aus Regionen gleicher Fläche und gleicher Tiefe haben in der Referenz die Volumina 88 bis 266 statt 343, der Faktor des Kosinus.
- **Die Kappen bleiben parallel zum Sketch**: Die Kappe am Start ist das Profil in der Startebene, die am Ende das um L · d verschobene Profil. Die Ebene am Ende einer Seite der Länge L liegt in der Höhe L · (d · z) über der Startebene.
- **Der Start-Offset** s verschiebt das Profil um s · d.
- **Ein Ende bis zu einem Vertex oder einer Ebene parallel zum Sketch** endet in der Ebene durch den Punkt parallel zum Sketch: L = h / (d · z), h die Höhe des Punkts über der Startebene, gemessen entlang der Normale auf der Seite. Ob der Punkt vor der Startebene liegt (`EndOnWrongSide`, `EndInSketchPlane`), entscheidet h.
- **Ein Ende an einer geneigten Ebene, einer gekrümmten Fläche, an Bodies** schneidet die Linien vom Profil entlang d mit dem Objekt, wie bisher; die Reichweite des Tools ist die Länge entlang d, mit der jeder Punkt des Profils über das Objekt hinauskommt.
- **Through All und das Ende an Bodies** messen die Lage der Bodies gegen die Startebene als Höhe entlang der Normale auf der Seite: Liegen sie dahinter, findet die Seite nichts (`BodiesBehindSketch`, `EndNotReached`). Die Länge durch alles ist die Diagonale der Box plus Rand, entlang d: Jeder Punkt des Profils verlässt damit die Box.
- **Surface**: die Sheets aus den Konturen entlang d.

| Wahl | d |
|---|---|
| keine | z, mit `flip` −z: der Spezialfall, er liefert dasselbe wie eine Wahl entlang z |
| Objekt, dessen Richtung nicht in der Ebene des Sketches liegt | die Richtung des Objekts auf der Seite von z, mit `flip` umgekehrt |
| Objekt, dessen Richtung in der Ebene des Sketches liegt (\|d · z\| · Größe des Profils ≤ lineare Auflösung) | nicht gebaut: `DirectionInSketchPlane` |
| Objekt, das keine Richtung gibt (Kugel, Ellipse, Freiform) | nicht gebaut: `NoDirection`, wie beim linearen Muster |

Die Objekte sind die der Richtung eines linearen Musters (`AxisChoice`), dazu ein Sketch, der wie eine Konstruktionsebene die Normale seiner Ebene gibt.

Ein **Draft** ist über die Normale definiert (die Side Faces sind um α gegen sie geneigt, die neutrale Ebene ist die Startebene), die Operation baut ihn nur senkrecht zum Sketch. Eine Seite mit Draft und einer Richtung schräg zum Sketch scheitert mit `DraftOblique`; eine Richtung, die parallel zu z ist, ist der Spezialfall und baut den Draft.

**Spiegeln:** Ein gespiegeltes Feature dreht `flip` um, weil der gespiegelte Sketch die umgekehrte Normale hat. Weil d auf die Seite der Normale gedreht wird, bevor `flip` wirkt, bleibt die Seite richtig. Das Objekt der Richtung folgt den Regeln des Seeds ([`seed`](../kernel/crates/features/src/seed.rs) Regel 1 und 3): Eine Linie des Sketches wandert mit ihm, ein Objekt des Modells wird für die Kopie neu aufgelöst, wie eine Achse aus einer Kante des Modells.

**Namen** hängen nicht von der Richtung ab.

**Referenzen** in der Reihenfolge des Features: das Profil, die Objekte der Enden, das Objekt der Richtung, der Scope.

**Übersetzung:** Der Translator gibt einer Gruppe, deren Ebene schräg zu der der ersten Entity liegt, die Richtung der Normale der ersten Gruppe: deren Sketch als Wahl (`AxisChoice::On` mit dem Sketch; ein Sketch gibt die Normale seiner Ebene, wie eine Konstruktionsebene), und `flip` so, dass sie in die eine Richtung des Programms geht, wie für eine Gruppe in einer antiparallelen Ebene. Parallele und antiparallele Gruppen brauchen keine Wahl: Ihre Normale ist die Richtung. Der Sketch und nicht die Face, auf der er liegt, gibt die Richtung, weil der Translator ein Extrude des Programms als ein Feature je Gruppe baut: Die erste Gruppe kann die Face schon verändert haben, wenn die schräge folgt (00908503: `Reference.Lost`, solange die Face die Richtung gab).

### 8. Offset am Ende: Das Objekt wird entlang der Seite verschoben

Ein Ende an einem Objekt (bis zu einem Vertex, einer Face oder Ebene, dem nächsten Body, einem Body) hat einen Offset o in mm, mit Vorzeichen. Die Seite endet an dem Objekt, verschoben um −o · d_s, d_s die Richtung der Seite (d für die erste Seite, −d für die zweite): Ein positiver Offset rückt das Ende zum Start hin, ein negativer über das Objekt hinaus. Am verschobenen Objekt endet die Seite nach derselben Regel wie ohne Offset; o = 0 ist das Objekt selbst. Blind, Symmetric und Through All enden an keinem Objekt und haben keinen Offset: Eine Länge ist schon die Lage des Endes.

| Ende | mit Offset o |
|---|---|
| Up To Vertex | der Punkt um −o · d_s verschoben: L − o |
| Up To Face, Ebene parallel zum Sketch | die Ebene verschoben: L − o |
| Up To Face, geneigte Ebene | die Ebene um −o · d_s verschoben, nicht entlang ihrer Normale: Jede Linie vom Profil endet um o früher |
| Up To Face, gekrümmte Fläche | die Fläche um −o · d_s verschoben (eine Translation, keine Offsetfläche): Jede Linie endet um o früher |
| Up To Next, Up To Body | die Bodies um −o · d_s verschoben: Jede Linie endet an der ersten Face der verschobenen Bodies jenseits des Starts; ein Sketch auf einer Face beginnt im verschobenen Material, wenn der Offset es über den Start schiebt |

Die Fehler sind die des Endes ohne Offset, bezogen auf das verschobene Objekt: Ein Offset, der das Ende hinter den Start rückt, scheitert wie ein Objekt hinter dem Sketch (`EndOnWrongSide`, `EndPlaneNotAhead`, `EndNotReached`). Ein Offset, der nicht endlich ist, ist eine verletzte Vorbedingung.

**Translation, nicht Offsetfläche.** CADFS verschiebt das Objekt entlang der Richtung: Sein `opExtrude` nennt den Parameter `endTranslationalOffset`, und das Ende eines Extrudes bis zur Endkappe eines Blocks der Höhe 100 mit o = 10 liegt bei 90 (00629112). Die Teile der Library entscheiden es nicht: Alle, die korrekt werden, enden an Ebenen parallel zum Sketch, wo Translation und Offsetfläche dasselbe sind; das einzige mit einer geneigten Ebene (00603367, o = −5,5) scheitert vorher an einem anderen Feature. Eine Offsetfläche entlang der Normale der Face wäre eine andere Art des Endes mit eigener Geometrie und kein Spezialfall hiervon.

**Datenlayout.** Der Offset ist Teil des Endes an einem Objekt: `EndCondition::UpTo { object, offset }` mit `EndObject` (Vertex, Face, Next, Body). So hat ein Ende ohne Objekt keinen Offset, schon im Typ, und die eine Regel steht an einer Stelle (`side_end`): das Objekt verschieben, dann enden wie ohne Offset. Das Protokoll und die Datei behalten die flachen Arten des Endes, wie die UI sie anbietet (`upToFace`, `upToNext`, …), jede mit dem Feld `offset`; die Datei schreibt es nur, wo es nicht 0 ist, so bleiben alte Dateien gleich.

**Übersetzung:** `hasOffset` mit `offsetDistance` d: o = d, mit `offsetOppositeDirection` o = −d; `hasSecondDirectionOffset` mit den Feldern der zweiten Richtung ist der Offset der zweiten Seite und wirkt nur mit `hasSecondDirection`. An einem Ende ohne Objekt (blind, symmetric, through all) wirkt der Schalter nicht.

## Offene Punkte

- **Offsetfläche als Ende**: nicht gebaut; CADFS verschiebt.
- **Draft entlang einer schrägen Richtung**: nicht gebaut (`DraftOblique`); die Operation baut den Draft nur entlang der Normale.
- **Richtung in der UI**: Die Seite wählt eine Kante, eine Linie oder einen Kreis eines Sketches, eine Face oder eine Ebene; einen Sketch als Richtung setzt nur der Translator (die 3D-Ansicht bietet Sketches nicht zum Wählen an).
- **Schräge Gruppen, die noch scheitern**: 00324564 (Schnitt durch alles auf zwei Seiten entlang der schrägen Richtung: `Check.EdgeTooShort`), 00056282 (scheitert jetzt früher an einem Extrude bis zu einer Ebene in der Ebene des Sketches, `EndPlaneNotAhead` mit −1,5 · 10⁻¹⁴), 00908503 (`Timeout` nach dem schrägen Extrude).

- **Ein Loop, der sich in einem First schließt, und Edges, die einzeln verschwinden.** Die Regel (Abschnitt 2, „Ein Loop, der sich schließt“) ist gebaut, wo ein Punkt bleibt. Ein Rechteck endet in CADFS als Walm mit First; Edges, die vor dem Schließen einzeln verschwinden, sind die früheren Ereignisse des Straight Skeletons des Profils. Beides scheitert sauber mit `DraftCollapses`.
- **Through All mit Draft nach innen** reicht bis zur Diagonale der Box der Bodies; ein Draft nach innen schließt das Profil dort früher als nötig. Die Reichweite einer Seite durch alles auf die ferne Seite der Box entlang der Seite zu verkürzen, wäre eine Regel für alle Extrudes durch alles.
- From: Surface/Face/Plane und From: Vertex (Startebene an einem Objekt) sind nicht gebaut; vier Teile der Library brauchen sie (zweite Richtung bis zu einem Objekt auf der Seite der ersten).
- Draft über Ellipsen und Splines braucht eine Fläche konstanten Drafts über einer beliebigen ebenen Kurve (2 Teile).
- Ein Draft zusammen mit einem Start-Offset aus der zweiten Richtung von CADFS: dessen neutrale Ebene ist der Sketch, nicht die Startebene; nicht übersetzt.

## Verlauf

- 22.11.: Start-Offset gebaut. Die 75 Teile, die mit „extrude second direction on the side of the first“ abgelehnt waren: 51 korrekt, 5 gebaut mit Abweichung, 5 scheitern an späteren Features, 1 Referenz, 1 Übersetzung, 12 aus anderen Gründen nicht übersetzt (4 davon die zweite Richtung bis zu einem Objekt).
- 22.11.: Draft gebaut. Die 105 Teile mit `hasDraft` oder `hasSecondDirectionDraft` als erstem Grund: 46 korrekt, 2 gebaut mit Abweichung, 30 gescheitert (15 `DraftCollapses`, siehe oben; 2 Ellipsen; der Rest spätere Features), 1 Bug, 1 Übersetzung (ein Winkel aus `atan`, den der Leser nicht rechnet), 25 aus anderen Gründen nicht übersetzt (13 `shell`). Die Richtung ist belegt: Vorgabe nach außen, `draftPullDirection` nach innen, ebenso für die zweite Richtung (00132029); Schnitte (`REMOVE`) wie neue Bodies (00812539, 00878171); Symmetric zieht beide Hälften von der Ebene des Sketches weg (00568407).
- 22.11.: Loops, die sich in einem Punkt schließen, gebaut (Kegel- und Pyramidenspitze, Loch, das zuwächst); auf main mit Shell und Splines. Die 180 Teile beider Blöcke: 113 korrekt (Start-Offset 54 von 75, Draft 59 von 105), 7 gebaut mit Abweichung, 33 gescheitert, 1 Bug, 2 Referenz, 3 Übersetzung, 21 aus anderen Gründen nicht übersetzt. Unter dem Draft scheitern noch 3 an `DraftCollapses` (First, einzelne Edges), 1 an `DraftCrosses`, 2 an Ellipsen; der Bug ist eine Prüfung nach einem späteren Schnitt (00365458, Edges 2·10⁻⁵ neben ihrer Fläche).
- 22.11.: Richtung des Extrudes und Offset am Ende gebaut (Abschnitte 7 und 8). Die 12 Teile mit `hasOffset` oder `hasSecondDirectionOffset` als erstem Grund: 8 korrekt (00323958, 00627673, 00629112, 00690527, 00701250, 00947906, 00958368, 00959511), 4 mit einem anderen ersten Grund (00603367 Profil einer Face, die keine Ebene ist; 00680452 `booleanBodies offset`; 00967736 `SWEPT_EDGE`; 00872774 `a region: qUnion`). Die 6 Teile mit schrägen Gruppen: 3 korrekt (00026188, 00098000, 00219753), 3 scheitern später (siehe Offene Punkte). Über die 198 Teile mit Extrudes mehrerer Gruppen oder einem Offset: 11 neu korrekt, 0 Regressionen; Stichprobe von 300 korrekten Teilen: 0 Regressionen. Originalmodelle (200 korrekte und die 17 Teile oben): 6 neu korrekt, 0 Regressionen; 00098000 ist dort mit 21 statt 2 Bodies gebaut (die Referenz des Originalmodells vereinigt sie).
