# Extrude: Start-Offset und Draft

Dieses Dokument legt fest, wie ein Extrude in einer Ebene parallel zum Sketch beginnt (Start-Offset) und wie seine Seiten sich verjüngen oder weiten (Draft). Es nennt Ziel, Prinzip, die Tabellen der Fälle, die Fehler, die Namen und die Übersetzung aus den Programmen der Library. Wie der Code dokumentiert wird, steht in [doku-schreiben.md](doku-schreiben.md); das übergeordnete Ziel der Library steht in [library-goal.md](library-goal.md).

## Ziel

Ein Extrude kann

1. **an einer Startebene beginnen**, die um einen Abstand s parallel zum Sketch liegt. in CADFS ist das ein Extrude mit zweiter Richtung auf derselben Seite wie die erste: Der Körper liegt zwischen den beiden Tiefen. Belegt durch die Referenzen: 00231205 extrudiert `foot_servo_width + 1.5` und als zweite Richtung `1.5` auf derselben Seite, der Körper ist `foot_servo_width` dick; 00435445 baut eine Platte zwischen 700 und 725 mm, unter der weitere Features die Beine von 0 bis 700 bauen.
2. **jede Seite mit einem Draft bauen**: Winkel α und Richtung (nach außen oder nach innen), je Seite. in CADFS `hasDraft`, `draftAngle`, `draftPullDirection` und für die zweite Richtung `hasSecondDirectionDraft`, `secondDirectionDraftAngle`, `secondDirectionDraftPullDirection`.

Beides ist ein Parameter des einen Extrude-Features mit Protokoll, Datei und UI, keine Nachbildung im Translator.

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
| eine Edge schrumpft bis zum Ende auf nichts oder kehrt sich um (Line zwischen zwei Ecken, Arc), ein Kreis schließt sich, oder zwei benachbarte gewanderte Edges treffen sich nicht mehr | `SweepError::DraftCollapses(edge)` |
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

## Offene Punkte

- **Ein Loop, den der Draft vor dem Ende schließt.** CADFS baut dann bis dorthin, wo der gewanderte Loop keine Fläche mehr umschließt: ein Quadrat nach innen wird zur Pyramide mit Spitze (00166866: 8 ebene Faces, Spitzen bei ±5/tan 12°), ein Rechteck zum Walm mit First, ein Kreis zum Kegel mit Spitze, ein Loch, das zuwächst, endet als Kegelspitze im Material (00324043, 00213824). Das ist das letzte Ereignis des Straight Skeletons des Profils; Edges, die vorher einzeln verschwinden, sind weitere Ereignisse davor. Der Kernel baut beides noch nicht und scheitert sauber mit `DraftCollapses` (15 der 105 Teile mit Draft). Die Regel dafür wäre: Der Querschnitt in der Höhe h ist der gewanderte Loop, solange er eine Fläche umschließt; wo er sie verliert, endet der Loop in dem, was von ihm bleibt (Punkt oder First), und seine Side Faces treffen sich dort.
- **Through All mit Draft nach innen** reicht bis zur Diagonale der Box der Bodies; ein Draft nach innen schließt das Profil dort früher als nötig. Die Reichweite einer Seite durch alles auf die ferne Seite der Box entlang der Seite zu verkürzen, wäre eine Regel für alle Extrudes durch alles.
- From: Surface/Face/Plane und From: Vertex (Startebene an einem Objekt) sind nicht gebaut; vier Teile der Library brauchen sie (zweite Richtung bis zu einem Objekt auf der Seite der ersten).
- Draft über Ellipsen und Splines braucht eine Fläche konstanten Drafts über einer beliebigen ebenen Kurve (2 Teile).
- Ein Draft zusammen mit einem Start-Offset aus der zweiten Richtung von CADFS: dessen neutrale Ebene ist der Sketch, nicht die Startebene; nicht übersetzt.

## Verlauf

- 22.11.: Start-Offset gebaut. Die 75 Teile, die mit „extrude second direction on the side of the first“ abgelehnt waren: 51 korrekt, 5 gebaut mit Abweichung, 5 scheitern an späteren Features, 1 Referenz, 1 Übersetzung, 12 aus anderen Gründen nicht übersetzt (4 davon die zweite Richtung bis zu einem Objekt).
- 22.11.: Draft gebaut. Die 105 Teile mit `hasDraft` oder `hasSecondDirectionDraft` als erstem Grund: 46 korrekt, 2 gebaut mit Abweichung, 30 gescheitert (15 `DraftCollapses`, siehe oben; 2 Ellipsen; der Rest spätere Features), 1 Bug, 1 Übersetzung (ein Winkel aus `atan`, den der Leser nicht rechnet), 25 aus anderen Gründen nicht übersetzt (13 `shell`). Die Richtung ist belegt: Vorgabe nach außen, `draftPullDirection` nach innen, ebenso für die zweite Richtung (00132029); Schnitte (`REMOVE`) wie neue Bodies (00812539, 00878171); Symmetric zieht beide Hälften von der Ebene des Sketches weg (00568407).
