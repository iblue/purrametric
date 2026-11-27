# Hollow (Shell)

Dieses Dokument legt fest, wie das Feature Hollow (im UI „Shell“ bzw. „Wandung“, in CADFS `shell`) einen Volumenkörper zu Wänden einer Dicke macht: das Ziel, das Prinzip, die Tabellen der Fälle, die Fehler und was offen ist. Wie der Code dokumentiert wird, steht in [doku-schreiben.md](doku-schreiben.md); der Weg zu 9000 korrekten Teilen der Library steht in [library-goal.md](library-goal.md).

## Ziel

Ein Solid B wird zu Wänden der Dicke t. Die gewählten Faces R werden geöffnet, alle anderen Faces werden zu Wänden. Die Wände liegen innen (B behält seine Größe) oder außen (B wächst um t). Ohne gewählte Face wird B geschlossen ausgehöhlt: Es bekommt einen Hohlraum.

Das Ergebnis ist das von CADFS: Die Wand steht an jeder Stelle senkrecht zu ihrer Face mit der Dicke t, die Kanten zwischen den Wänden sind scharf, wo sich die versetzten Faces schneiden (keine Verrundung, die im Original nicht war), und der Rand einer Öffnung liegt auf der Fläche der geöffneten Face.

## Prinzip

**Die Wände sind die Differenz eines Körpers und seines Offsets.** Der Offset O von B ist der Solid, dessen Faces die Faces von B sind, jede entlang ihrer Normalen um ihren Abstand verschoben:

| Face von B | Abstand d | Wände innen | Wände außen |
|---|---|---|---|
| bleibt geschlossen | ∓t | −t (in das Material) | +t (aus dem Material) |
| wird geöffnet | 0 | 0 | 0 |

Innen sind die Wände B − O, außen O − B (Boolean `Subtract`; wo die beiden verschachtelt sind, ohne ihn, siehe [Verschachtelte Differenz](#verschachtelte-differenz)). Damit folgt alles, was die Öffnung betrifft, aus dem Boolean, ohne eigene Regel: Eine geöffnete Face liegt mit Abstand 0 auf ihrem eigenen Offset. Wo B und O dort aufeinander liegen (dieselbe Fläche, dieselbe Seite), bleibt nichts: Das ist die Öffnung. Was von der einen nicht von der anderen bedeckt ist, ist der Rand der Öffnung, die Stirnfläche der Wand:

| Wo die Wand an die Öffnung stößt | Rand | woher |
|---|---|---|
| die Wand neigt sich von der Öffnung weg (Kasten oben offen) | Ring auf der Fläche der Öffnung zwischen B und O | Stück der Face von B, behält ihren Namen |
| die Wand neigt sich über die Öffnung (Boden einer Tasche geöffnet) | Streifen auf der Fläche der Öffnung jenseits der Face von B | Stück der Face von O, `Side(Face)` |

Ohne geöffnete Face liegt O ganz in B (innen) bzw. B ganz in O (außen), und der Boolean macht daraus einen Hohlraum: eine zweite Shell.

**Der Offset ist der regularisierte rohe Offset.** Der rohe Offset R von B ist das Bild des Randes von B: jede Face auf dem Offset ihrer Fläche, jede Edge dort, wo sich die Offsets ihrer Faces treffen, jeder Vertex dort, wo sich seine Edges treffen (Tabellen unten). R ist eine geschlossene, orientierte Fläche wie der Rand von B, aber sie darf sich selbst durchdringen und stellenweise umgestülpt sein: Eine Rundung vom Radius r < t liegt nach innen versetzt auf der anderen Seite ihrer Achse, zwei Loops einer Face, deren Offsets aneinander vorbeilaufen, beranden ein Stück, das andersherum umlaufen wird. **Der Offset O ist die Menge der Punkte, die R mindestens einmal umläuft** (Windungszahl w ≥ 1). Das ist die Regel der Offsetter mit Gehrung in der Ebene (roher Offset, dann Vereinigung nach der Windungszahl), in den Raum übertragen. Sie erklärt jeden Wechsel der Topologie, ohne eigene Regel für ihn:

| R an einer Stelle | w | in O |
|---|---|---|
| eingebettet, mit der Topologie von B | 1 innen, 0 außen | das Innere von R |
| umgestülpt: eine Face, deren Ränder aneinander vorbeigelaufen sind oder deren Fläche über ein Krümmungszentrum hinaus versetzt ist | −1 oder 0 | fällt weg, die Nachbarn treffen sich direkt |
| durchdrungen: zwei Teile von R laufen ineinander (Bohrung nahe der Wand) | 2 im gemeinsamen Teil | vereinigt, die Durchdringung wird zur Edge |

**Der rohe Offset, Objekt für Objekt** (Modul `skin` in `pm-operations`, dieselben Regeln wie für Offset Surface und Thicken, mit einem Abstand je Face). Gebaut wird in der Reihenfolge der Dimension, siehe „Aufbau von unten nach oben“: zuerst Punkte der neuen Edges und Vertices, jeder ein Punkt in gegebenen Abständen von den Flächen der alten Faces, gefunden von einem bekannten Punkt aus; dann der Offset jeder Fläche über der Box ihrer Face und dieser Punkte; dann die Edges als Zweige durch ihre Punkte; zuletzt die Vertices auf den Edges. Wie weit eine Face über ihren Rand hinaus versetzt wird, folgt damit aus den Punkten und wird nicht geschätzt.

| Edge von B | in R |
|---|---|
| zwischen zwei Faces, deren Bilder eines Punktes übereinstimmen (\|n_a − n_b\| · d innerhalb der Auflösung): tangential mit demselben Abstand, oder beide mit dem Abstand 0 | ihr Bild, auf beiden Offsets dasselbe |
| scharf | Schnitt der beiden Offsets: zur konvexen Seite wachsen die Faces bis dorthin, zur konkaven werden sie dort beschnitten. Die neue Edge ist der Zweig durch den Punkt beider Offsets neben der Mitte der alten Edge ([Kanten aus ihrer Nachbarschaft](#kanten-aus-ihrer-nachbarschaft)) |
| glatt, Faces mit verschiedenem Abstand (eine geschlossene Face tangential an eine geöffnete) | zwei Bilder, eines auf jedem Offset, und zwischen ihnen die Stufenfläche (siehe Stufen) |

| Vertex von B | in R |
|---|---|
| alle Faces mit demselben Abstand und übereinstimmenden Bildern (eine Normale, oder der Abstand 0) | sein Bild P + d·n |
| sonst | der Punkt, an dem die Ecken seiner Faces enden, durch den jede seiner neuen Edges läuft. Je Ecke ist er ein Punktproblem auf den alten Flächen (Bild des Vertex, Bild einer Edge gegen den Abstand einer Face, drei Abstände), siehe „Aufbau von unten nach oben“ |
| die Ecken enden an verschiedenen Punkten | siehe [Vertices, die sich teilen](#vertices-die-sich-teilen) |
| an einer Stufe | siehe Stufen |

**Stufen.** An einer glatten Edge zwischen Faces verschiedenen Abstands (eine geschlossene Rundung tangential an eine geöffnete Face) liegen die Offsets parallel auseinander; R verbindet sie mit der Stufenfläche, der Regelfläche C(t) + s·n(t) entlang der gemeinsamen Normalen zwischen den beiden Bildern (dieselbe Fläche wie die Seitenfläche von Thicken). Die Edge hat zwei Bilder, eines auf jedem Offset. Für die Vertices an ihr gilt: Eine Edge, die an einem Vertex endet, an dem eine ihrer Faces eine Stufe hat, endet dort, wo sie das Bild der Stufe auf dieser Face trifft, sonst dort, wo sie ihre Nachbarn trifft. Enden die beiden Edges einer Ecke einer Face an verschiedenen Punkten, ist die Strecke zwischen ihnen eine Edge dieser Face und der Stufenfläche; Strecken mit denselben Enden sind eine Edge. Das erklärt die drei Fälle der Library: den Vertex aus Stufe, Wand und Boden (die Bodenface bekommt die Strecke), die Kugelecke dreier Rundungen an der Öffnung und die Gehrung zweier Rundungen (beide Stufen teilen die Strecke).

**Berechnung: Die Windungszahl ist additiv.** R wird nie als sich durchdringende Fläche gebaut. Gebaut werden nur gültige Solids, und O folgt aus ihnen mit dem Boolean:

1. Behält R die Topologie von B und durchdringt sich nicht (Prüfungen unten), ist O der Solid, den R berandet.
2. Zerfällt der Rand von B in Zyklen, ∂B = ∂B₀ ∓ ∂M, deren Hilfsfaces sich gegenseitig aufheben und dabei wie die Face verschoben werden, auf deren Fläche sie liegen, dann ist R(B) = R(B₀) ∓ R(M) und w = w₀ ∓ w_M. Wo R(B₀) und R(M) eingebettet sind, ist O = O(B₀) ∖ O(M) bzw. O(B₀) ∪ O(M), exakt und ohne Annahme über die Lage der beiden. Die Zerlegung, die gebaut ist, sind die Merkmale an inneren Loops.
3. Was weder eingebettet noch zerlegbar ist, scheitert mit dem Objekt, an dem R die Topologie wechselt (Gültigkeit).

**Merkmale an inneren Loops.** Ein Loop L einer Face F, der auf der Fläche von F eine Scheibe berandet (jeder innere Loop einer Ebene, auf einer periodischen Fläche einer, der sie nicht umläuft), ist der Fuß eines Merkmals M: der Faces jenseits von L, gesammelt über ihre Edges bis zu Faces, die sie nur an inneren Loops erreichen (das andere Ende einer Durchgangsbohrung). Die Art folgt aus den Edges seiner Füße:

| Edges an den Füßen von M | M | B | O |
|---|---|---|---|
| alle konvex (Bohrung, Tasche, Nut) | Vertiefung: der Raum, den die Faces von M umschließen | B₀ − M | O(B₀) ∖ O(M) |
| alle konkav (Boss oder Rippe innerhalb der Face) | Aufsatz | B₀ ∪ M | O(B₀) ∪ O(M) |
| gemischt oder glatt | kein Merkmal | – | – |

B₀ ist B ohne die Faces von M, jede Face mit einem Fuß über ihm geschlossen. M ist durch Kappen geschlossen: die Stücke der Flächen der Füße innerhalb der Loops. Jede Face von M wird verschoben wie in B, jede Kappe wie die Face ihres Fußes, sodass sich die Kappen in R(B₀) ∓ R(M) aufheben. Zerlegt wird, wenn R(B) an einer Face mit inneren Loops die Topologie nicht hält (`LoopsPass`, `Crosses`): an allen inneren Loops von B, die Merkmale sind. B₀ und jedes M werden wieder nach derselben Regel versetzt. Ist O leer (ein Ring oder eine Platte, die nicht dicker als 2t ist), scheitert das Feature mit `NoRoomForWalls`: Es wird nichts ausgehöhlt (Reports 2026-11-26-234046 und -234137, „Shell 9 does nothing. Should error.“; bis zum 27.11.2026 blieb der ganze Körper Wand und das Feature tat nichts).

**Namen.** Die Wand einer Face heißt `Offset(Face)` nach der Face, deren Offset sie ist (Token `Offset`); eine Face von O auf einer geöffneten Face heißt `Side(Face)`. Die Faces von B behalten ihre Namen, auch die Stücke einer geöffneten Face, die Rand bleiben. Der Körper behält den Namen von B. Edges und Vertices benennt der Namer am Ende des Features. Eine Query von CADFS nach `OFFSET_FACE` einer Face nennt die Wand `Offset(Face)`, eine nach `OFFSET_EDGE` einer Edge die Edge zwischen den Wänden (oder Wand und Rand) der beiden Faces dieser Edge.

## Gültigkeit des Offsets

Der rohe Offset wird gebaut, wenn er die Topologie von B halten kann. Der Plan prüft das, bevor die World sich ändert, und der Offset wird nach dem Bauen geprüft; was nicht hält und sich nicht zerlegen lässt, ist ein sauberes Scheitern mit dem Objekt, das es zeigt, nie ein ungültiger Körper für den Boolean:

| Prüfung | Fehler (`SkinError`) | Beispiel |
|---|---|---|
| Die Fläche hat über der Face einen Offset | `SurfaceEnds(Face)` | Kegel über seine Spitze; eine Rundung vom Radius r ≤ t nach innen verschwindet ([Faces, die verschwinden](#faces-die-verschwinden)) und scheitert nur, wo ihre Nachbarn die Lücke nicht schließen |
| Jede Edge behält Länge und Richtung | `Collapses(Edge)` | Wand zwischen parallelen Faces, die aneinander vorbeilaufen; eine Face, die dabei kein Gebiet behält, verschwindet |
| Die Offsets einer scharfen Edge treffen sich bei ihr | `EdgeLost(Edge)` | Messerkante, deren Offsets weit von ihr auseinanderlaufen |
| Die Ecken eines Vertex enden in einem Punkt, durch den seine Edges laufen | `VertexSplits(Vertex)` | Vertex mit vier Faces, an dem eine neue Edge entstehen müsste |
| Die Stufenfläche hat eine Fläche, und ihre Ecken schließen | `Steps(Edge)` | Ecke einer Face, deren Edges an Stufen verschiedener Edges enden |
| Die Loops einer Face behalten ihre Seiten | `LoopsPass(Face)` | Platte dünner als 2t, Bohrung, deren Offset über die Außenkontur wächst |
| Keine zwei Faces ohne gemeinsame Edge schneiden sich | `Crosses(Face, Face)` | Hohlraum, der in die Wand wächst |

Die Seite eines Loops gegenüber einem anderen wird am nächsten Punkt des anderen Loops gelesen: in einer Lane links von ihr, an einer Ecke, die zur Face hin dreht, links beider Lanes, an einer Ecke, die von ihr weg dreht, links einer der beiden. Geprüft werden Anfang und Mitte jeder Lane; ein Loop, der einen anderen zwischen diesen Punkten kreuzt, bleibt unentdeckt.

## Kanten aus ihrer Nachbarschaft

**Prinzip.** *Der rohe Offset behält die Topologie von B. Also ist jede seiner scharfen Edges die Fortsetzung einer alten, und ein Punkt von ihr folgt aus einem Punkt der alten Edge.* Der Schnitt zweier Offsets ist hier keine Frage „wo treffen sich diese Flächen?“, sondern „wohin ist dieser Punkt gewandert?“. Nur wo sich Teile treffen können, die in B nicht benachbart sind, wird gesucht.

Die Regel für eine scharfe Edge:

1. **Punkte.** An fünf Stellen der alten Edge (Anfang, Ende, drei dazwischen) der Punkt in den Abständen ihrer zwei Faces in der Ebene durch die Stelle senkrecht zur Tangente der alten Edge (`beside`, `MeetingPoint::at_distances`: drei Gleichungen in den drei Koordinaten, die Jacobi-Matrix sind die drei Normalen). Gerechnet wird auf den alten Flächen, gestartet am alten Punkt. Wo die Faces an einer Stelle tangential sind und denselben Abstand haben, ist der Punkt das Bild der Stelle.
2. **Bereiche.** Jedes Stück der alten Kurve der Edge zwischen zwei Stellen, verschoben um das, was der Punkt an jedem seiner Enden von ihr entfernt liegt, dazu die Fußpunkte der Punkte der Vertices: Das legt fest, über welchem Bereich jede Fläche versetzt wird. Daneben bekommt die Fläche Raum für das Verfolgen, soweit ihr Offset ihn hat (`offset_with_room`): den ganzen; sonst bei einer geschlossenen Form, was sie davon hat (ein Kegel bis zur Spitze), und bei einem bewiesenen oder gefitteten Offset den größten Anteil des Raums auf jeder Seite, über dem er eine Fläche ist, auf ein Achtel des Raums gesucht. In einer Richtung, in der der Bereich damit eine Periode der Fläche überdeckt (neben einem Pol hat ein Schritt entlang des Pols keine Länge), ist er genau eine Periode um die Mitte dessen, was gehalten wird.
3. **Kurve.** Vom Punkt nahe der Mitte wird der Zweig nach beiden Seiten bis zum Ende der Bereiche verfolgt, ohne Suche, mit den Beweisen, die jede verfolgte Schnittkurve hat (`GeometricAlgorithmsSurface::branch_near`).
4. **Enden.** Aus den Vertices.

Eine Auswahl unter Zweigen gibt es nicht, weil nur der eine entsteht.

| Edge | bekannte Punkte | Kurve |
|---|---|---|
| zwischen Faces mit demselben Bild (glatt, oder beide Abstand 0) | keine | ihr Bild |
| am Rand der Faces (eine Face) | keine | ihr Bild |
| glatt, verschiedene Abstände (Stufe) | keine | zwei Bilder und die Stufenfläche |
| scharf, offen | fünf | der Zweig durch den nahe der Mitte |
| scharf, geschlossen (Ring) | fünf | der Zweig durch ihn, der sich schließen muss, sonst `EdgeLost` |
| scharf, Offsets mit geschlossener Form (zwei Ebenen, gemeinsame Achse) | fünf | von der geschlossenen Form der Zweig durch ihn |
| scharf, eine der Faces mit Abstand 0 (Rand einer Öffnung) | fünf | der Zweig durch ihn |
| scharf, kein Punkt zwischen den Enden (die Offsets treffen sich neben der Edge nicht) | keiner | `EdgeLost` |
| scharf, die Offsets berühren sich am Punkt, statt sich zu schneiden | – | `EdgeLost` |
| scharf, der Zweig verlässt zwischen zwei bekannten Punkten den Bereich (die Edge verschiebt sich dazwischen anders als an ihren Punkten) | – | was folgt, scheitert an `VertexSplits` oder `EdgeLost` |

Die Suche bleibt der allgemeine Fall, gegen den `branch_near` getestet ist. Offset Surface und Thicken verwenden denselben `skin`.

## Edges mit einem tangentialen Ende

Abgenommen und gebaut am 25.11.2026. Anlass ist der Bug-Report 2026-11-25-182236: Loft von einem Kreis auf ein Rechteck, Hollow 9 mm nach innen, beide Enden offen. Die Seiten gehen am Kreis tangential ineinander über und stoßen zum Rechteck hin scharf aneinander.

**Prinzip.** *Was der rohe Offset von einer scharfen Edge schon weiß, wird nicht gesucht: Sind ihre Faces an einem Punkt P tangential und haben sie denselben Abstand d, dann ist Q = P + d·n ein Punkt beider Offsets und damit ein Punkt der neuen Edge. Die neue Edge läuft durch jeden solchen Punkt geradeaus.*

Warum „geradeaus“ dort nicht von selbst geschieht: In Q haben beide Offsets dieselbe Normale. Ihr Unterschied quer zur Tangentialebene ist dort von zweiter Ordnung, im häufigen Fall eine indefinite Form Q(x, x), und der Schnitt besteht aus zwei Zweigen, die sich in Q kreuzen. Der eine setzt die alte Edge fort, der andere ist das Nebenprodukt der verlängerten Flächen. Auf dem ersten wechselt n_a × n_b in Q das Vorzeichen (der Winkel zwischen den Faces geht durch null), auf jedem Weg, der in Q auf den anderen Zweig abbiegt, nicht. Die Verfolgung hält das Vorzeichen und biegt deshalb ab.

Die Enden der Edge kommen wie bisher aus den Vertices. Ob das neue Ende vor oder hinter Q liegt, ist deshalb kein Fall: Die Kurve läuft immer durch Q bis zum Ende der Bereiche, und der Vertex schneidet sie ab.

| Faces der scharfen Edge an ihrem Ende P | Form der Offsets in Q | Kurve |
|---|---|---|
| schneiden sich | – | der Zweig durch den Startpunkt, wie oben |
| tangential, derselbe Abstand | indefinit: zwei Zweige kreuzen sich | der Zweig durch den Startpunkt bis Q, jenseits von Q derselbe Zweig geradeaus weiter: von den vier halben Richtungen in Q die, die der ankommenden gegenüberliegt. Eine Kurve, ihre Tangente ist in Q stetig |
| tangential, derselbe Abstand | definit: die Offsets berühren sich nur in Q | `EdgeLost` |
| tangential, derselbe Abstand | entartet: höhere Ordnung, die Richtungen fallen zusammen | `EdgeLost` |
| tangential, verschiedene Abstände | – (die Offsets liegen dort parallel auseinander, Q gibt es nicht) | der Zweig durch den Punkt nahe der Mitte; neben dem Ende hat die Edge keinen Punkt |

Die erste Zeile ist die heutige Regel. Ist Q zugleich der neue Vertex (alle Faces des Vertex mit demselben Abstand), gilt die Zeile „sein Bild“ der Tabelle der Vertices unverändert, und die Kurve läuft über ihr Ende hinaus.

**Wo es steht:** Der Skin (`edge_plan` in `pm-operations`) sammelt je scharfer, offener Edge die Enden, an denen ihre Faces tangential sind und denselben Abstand haben, und gibt ihre Punkte Q mit. `branch_near` nimmt sie als bekannte Punkte der Schnittkurve; die Verfolgung endet in ihnen, und `branch_through` setzt die gegenüberliegende Hälfte an. Innerhalb der Zone s₀ = √(tol/\|Q(x, x)\|) liegen die Flächen quer zum Zweig weiter beisammen, als Q entfernt ist, die Punkte der Hälften sind dort nicht exakt. Die gemeinsame Kurve ist deshalb die erste Hälfte bis zu ihrem letzten Knoten außerhalb der Zone, zwei quintische Stücke, die sich in Q treffen (Punkt, halbe Richtung, Krümmung), und die andere Hälfte ab ihrem ersten Knoten außerhalb. Hälften in geschlossener Form auf einer Kurve sind diese Kurve über beide Bereiche. Der Offset des Lofts ist exakt ([offset-flaeche.md](offset-flaeche.md#stufen), Stufe 3); mit einem Fit hätten die Flächen statt der Kreuzung zwei Äste einer engen Hyperbel.

Die Zeile „indefinit“ trifft auch zwei gleich große Rundungen, die sich in einer Ellipse schneiden und an einem Ende ihrer Edge tangential sind (6 Teile der Library): Dort ist die Kurve die Ellipse über beide Seiten von Q.

**Der Vertex an einem tangentialen Ende.** Die Ecke dreier Faces, von denen zwei am Vertex tangential sind, hat ihren Punkt nicht aus drei Abständen vom Vertex aus: Die drei Normalen liegen dort in einer Ebene.

| Die zwei tangentialen Faces | Punkt der Ecke |
|---|---|
| derselbe Abstand: Die Offsets berühren sich in Q und kreuzen sich in zwei Zweigen, und jeder Zweig erreicht die dritte Face | der Punkt auf dem Zweig, der Q entlang der alten Edge verlässt: Newton startet dort, wo die Gerade durch Q entlang der Edge den Abstand der dritten Face in erster Ordnung erreicht (`MeetingPoint::leaving_touch`). Liegt Q selbst im Abstand der dritten Face, ist es der Punkt |
| verschiedene Abstände: Die Offsets liegen am Vertex parallel auseinander | der Punkt in den drei Abständen, gesucht vom Punkt einer neuen Edge der Ecke neben dem Vertex aus; er liegt um ein Vielfaches des Abstands entfernt, dort, wo die gerade verlängerte Wand die andere Face trifft ([Verlängerung des Lofts](#verlängerung-des-lofts)) |
| eine glatte Edge zwischen ihnen | wo das Bild dieser Edge den Abstand der dritten Face erreicht |

**Nicht abgedeckt:** eine Edge, deren Faces in ihrem Inneren tangential werden (konvex, dann konkav). Für sie gälte dieselbe Regel, der Punkt P müsste aber auf der Edge gesucht werden.

### Messung (Teil 182236)

25.11.2026. Alle drei Dicken werden ohne Fehler gebaut: 10 Faces, jede Wand eine Offset-Fläche mit vier Edges, keine Ecke in Q. Verglichen ist eine der vier Ecken in z = 0 mit der Newton-Lösung auf den exakten Offsets der geradlinig über z = 0 verlängerten Regelflächen:


Der Neuaufbau ist der des ganzen Dokuments (Import und Shell).

Unser Stand (Release, nativ, ein Thread): vorher `VertexSplits` nach rund 2,6 s; mit der Offset-Fläche über dem Loft statt des Fits kam dasselbe Scheitern nach 24 ms; mit der Regel oben baut das Hollow in 88 ms. Volumen 277945,95136 mm³ gegen 277945,95162 mm³ aus einer unabhängigen Integration der Querschnitte (exakte Offsets der Regelflächen, je Höhe die Ecken mit Newton).

## Vertices, die sich teilen

Abgenommen am 25.11.2026, gebaut am 26.11.2026 für Hollow und Offset Surface (Modul `skin/split` im Kernel).

Anlass sind die Bug-Reports 2026-11-25-201929 (Hollow), -202059 und -202134 (Offset Surface) sowie die 11 Teile der Library, die an `VertexSplits` scheitern. Er ersetzt den offenen Punkt 3.

**Prinzip.** *Eine Ecke einer Face endet dort, wo sich ihre beiden neuen Kanten auf dem Offset der Face treffen. Ein Vertex wird zu so vielen Punkten, wie seine Ecken verschiedene haben; die Strecke zwischen zwei Punkten gehört genau den Faces, deren Ecken sie trennt.* Die Regel der Stufen („enden die beiden Edges einer Ecke an verschiedenen Punkten, ist die Strecke zwischen ihnen eine Edge dieser Face und der Stufenfläche“) ist ihr Fall mit einer Stufe.

Ob die Faces der Skin den Vertex ganz umlaufen, entscheidet, wem die Strecke gehört:

| Vertex | Ecken | in R |
|---|---|---|
| ein Punkt für alle Ecken | treffen sich | der Vertex, wie heute |
| an einer Stufe | enden verschieden | wie heute: Strecke zwischen Face und Stufenfläche |
| am Rand der Faces (Sheet): die Faces laufen von einer Randkante zur anderen | die Ecken zweier Nachbarn f, g enden an verschiedenen Punkten ihrer gemeinsamen neuen Edge | die Edge f–g endet am ersten der beiden Punkte; von dort bis zum zweiten läuft die Face, die weiter reicht, auf derselben Kurve mit einer freien Edge weiter |
| umlaufen, vier oder mehr Faces | enden verschieden | zwei Faces, die an dem Vertex nicht benachbart waren, werden Nachbarn: je drei Faces ein Punkt, zwischen zwei Punkten eine neue Edge, die der Schnitt der Offsets der beiden neuen Nachbarn ist (Zerlegung des Umlaufs in Dreiecke, k − 2 Punkte und k − 3 neue Edges bei k Faces) |
| umlaufen, drei Faces | enden verschieden | `VertexSplits` (drei Faces haben einen gemeinsamen Punkt, oder ihre Schnittkurven sind nicht die, die zusammengehören) |

**Welche Zerlegung.** Bei k Faces gibt es mehrere. Es gilt die eine, in der keine Face am Vertex umgestülpt ist: Ihre Ecke läuft von der ankommenden Kante über die neuen Edges zur abgehenden, ohne dass sie sich überschlägt. Das ist die Regel der Windungszahl (w ≥ 1), am Vertex gelesen. Erfüllt sie keine Zerlegung oder mehr als eine (Sattel), ist es `VertexSplits`.

| Fall | Faces im Umlauf | Zerlegung |
|---|---|---|
| 201929: Verrundung, die in einem tangentialen Ende ausläuft (Breite 0) | Boden, A, Verrundung, B | A–B werden Nachbarn: Die Verrundung endet in Q mit einer Spitze, von Q bis zum Boden läuft die Edge A–B. Die andere (Verrundung bis zum Boden) schneidet die beiden Kanten der Verrundung vor dem Boden: überschlagen |
| Vertex mit vier Wänden, deren Offsets sich nicht in einem Punkt treffen | vier | die Diagonale, deren Edge in allen vier Faces richtig herum läuft |
| 202059, 202134: zwei Faces eines Sheets mit zwei Randkanten, deren Bilder die neue Edge an verschiedenen Stellen treffen | A, B, Rand | freie Edge der weiter reichenden Face |


**Gebaut:** der Plan eines Vertex mit mehreren Punkten für die zwei neuen Zeilen, die neue Edge als Schnitt zweier Offsets mit bekanntem Anfangspunkt, die Namen der neuen Edges und Vertices.

**Thicken an einer geteilten Ecke** (Bug-Report 2026-11-25-213724, gebaut am 26.11. für ebene Seiten). An einer Randecke, an der zwei Faces in einem Winkel aneinanderstoßen, wird der Vertex V im Skin zu zwei Punkten P1 und P2 mit der freien Edge P1–P2 zwischen ihnen (der Rand der Face, die weiter reicht); in der anderen Lage bleibt er einer.

**Gekrümmte Seiten an einer geteilten Ecke: Regel (b), entschieden am 27.11.2026** (Reports 2026-11-25-213724, 2026-11-26-223028 und -222920; gemessen am 27.11.2026). Im Report 213724 ist die Randkante eine Gerade auf der gekrümmten Seite des Lofts; ihre Normale dreht sich entlang der Kante, die Seitenfläche C(t) + s·n(t) ist keine Ebene, und das Bild der Kante reicht über ihr Ende hinaus (bis P1). Die Regelfläche über dem Bereich der Kante trägt diese Verlängerung nicht, und die Linie V–P1 liegt nicht auf ihr: Thicken scheitert sauber mit `SideFails` bzw. `SidesDoNotClose`. Zwei Regeln kommen in Frage: (a) die Regelfläche entlang der Normalen über das Ende der Kante hinaus verlängert, auf der die Linie V–P1 im Allgemeinen nicht liegt (die Seitenfläche braucht eine gekrümmte Edge von V nach P1), oder (b) die Fläche der Linien zwischen Kante und Bild nach gleichem Anteil ihrer Bereiche, die mit der Linie V–P1 endet und im ebenen Fall dieselbe Ebene ist.


An der Ecke V = (−27,472432, −1,685045, −4,150346) von 223028 liegen P1 = (−26,973413, −1,972501, −5,153587) und P2 = (−27,017298, −2,050031, −5,149033), die freie Edge zwischen ihnen ist 0,0892 mm lang und gerade. Die Seitenfläche einer Randkante ist die Regelfläche entlang der Normalen, über beide Enden der Kante hinaus verlängert (Kontrollnetz 3 × 16, quer von −0,01 bis 1, längs 0,64 mm über V hinaus). Die Edges V–P1 und V–P2 sind Kurven auf ihr, 2,06·10⁻³ mm neben ihrer Sehne. Die Eck-Face ist die Ebene durch V, P1 und P2; V–P1 liegt bis 1,5·10⁻⁴ mm neben dieser Ebene.

**Entscheidung.** Regel (b), als die eine Regel aller Seiten (der Anwender hat die Entscheidung am 27.11.2026 freigegeben; gewählt, weil sie exakt ist, ohne Schnitt zweier Seitenflächen und ohne Toleranz auskommt und im gewöhnlichen Fall die Regelfläche entlang der Normalen bleibt): *Die Seite einer Randkante ist die Regelfläche zwischen dem, was die Kante in den beiden Lagen ist; Punkte gleichen Anteils ihrer Bereiche sind durch eine Linie verbunden.*

| In der einen Lage | in der anderen Lage | Seite |
|---|---|---|
| Kante | ihr Bild über demselben Bereich | die Regelfläche entlang der Normalen wie heute, mit ihren Spezialfällen (Ebene, Zylinder, Kegel, Extrusion) |
| Kante | ihr Bild, das über ein Ende hinaus reicht oder davor endet (eine scharfe Edge des Sheets endet an dem Randvertex) | die Regelfläche zwischen beiden; sie endet mit der Linie V–P. Wo alles in einer Ebene liegt, die Ebene |
| Vertex | freie Edge P1–P2 (geteilte Ecke) | der Kegel von V über der Edge (gebaut) |
| Kante einer Face, die verschwindet | Punkt des Knotens | der Kegel vom Punkt über der Kante |
| Kante einer Face, die verschwindet | freie Edge des Knotens | die Regelfläche zwischen Kante und freier Edge |

Jede Edge zwischen den Lagen ist dann eine Gerade, die beide Flächen neben ihr als Erzeugende enthalten: exakt, ohne Schnitt zweier Seitenflächen und ohne Toleranz. Der Preis: An einem Randvertex, an dem eine scharfe Edge endet, steht die Seite nicht mehr genau entlang der Normalen, und eine Seite, die dort ein Zylinder oder Kegel wäre (Kreisbogen als Randkante), wird eine Regelfläche als NURBS. Regel (a) hielte diese Seiten analytisch, braucht aber für jede Edge zwischen den Lagen den Schnitt zweier Flächen, für die Eck-Face eine Toleranz oder ebene Schnitte, und für die Kante einer verschwundenen Face eine zweite Regel.

**Gebaut am 27.11.2026** in `ruled_side` (`crate::ruled`), für Thicken und die Stufen des Skins: Die Bezugsfläche, gegen die jeder Kandidat gemessen wird, und der Fit sind die Fläche der Linien zwischen den beiden Bildern nach gleichem Anteil ihrer Bereiche, in Richtung der Kante gezählt (`SideImage`). Der Unit Test, der an den Bögen zweier gefalteter Faces `SidesDoNotClose` erwartete, baut jetzt einen gültigen Solid (`sides_whose_images_end_off_the_normal_lean_and_close_with_the_straight_edge`). Offen bleibt 222920 (`SurfaceEnds` bei r = t): der Umbau unten.

Dazu gehört der Umbau, den der Report 222920 verlangt („should use the same algo altogether“): Eine Randkante ist eine Stufe zwischen den beiden Lagen derselben Face (tangential, verschiedene Abstände). `side_plan` und `cone_plans` in `thicken` und `step_plan` und `step_vertex_plan` im Skin lösen dieselbe Aufgabe über derselben `ruled_side`; als eine Implementierung gelten die Regel der Vertices und die der Lücken auch im Thicken, und die Zeile „Lücke am Rand eines Sheets, oder an einer Stufe“ der Tabelle der Lücken folgt aus ihr.

## Faces, die verschwinden

Abgenommen und gebaut am 26.11.2026 (Modul `skin/gap` im Kernel). Anlass sind die Bug-Reports 2026-11-26-213351 (Hollow 12 mm, `Collapses`), -213448 (Hollow 4 mm, `SurfaceEnds`) und -221452 (Hollow 2,1 mm an einem verdrehten Sweep, `SurfaceEnds`): Alle drei Hollows sollten bauen, und in allen hat eine Face innen keinen Platz. Der Abschnitt ersetzt für Faces mit einem Loop den offenen Punkt 1.

**Prinzip.** *Eine Face, die auf ihrem Offset kein Gebiet behält, verschwindet, und ihre Nachbarn schließen die Lücke. Die Lücke wird zu einem Vertex zusammengezogen, und für ihn gilt die Regel der Vertices: Die Faces um ihn treffen sich in einem Punkt, oder er teilt sich.* Das ist die Zeile „umgestülpt“ der Windungszahl (w ≤ 0 fällt weg, die Nachbarn treffen sich direkt), als Rechnung: Die neuen Edges in der Lücke bilden einen Baum zwischen den Faces des Umlaufs, dual zu einer Zerlegung des Umlaufs in Dreiecke, und welche Zerlegung gilt, entscheidet die Regel von [Vertices, die sich teilen](#vertices-die-sich-teilen) (keine Face umgestülpt).

Wann eine Face kein Gebiet behält:

| Die Face | woran erkannt | Beispiel |
|---|---|---|
| ihre Fläche ist um ihren Abstand überall umgestülpt, oder was vom Radius bleibt, ist an der linearen Auflösung keine Fläche mehr (unter der kleinsten Größe eines Features, 10 Auflösungen = 10⁻⁴ mm, `Principal::radius_clears`) | an der Fläche allein, vor allen Punkten (`inverted_by`): Zylinder, Kugel, Rohr eines Torus und Rundung, zur Achse hin versetzt | Rundung r = 3 bei Wand 4 (213448), Rundungen r = 2 bei Wand 2,1, 2 und 1,9999 (221452) |
| jede ihrer Edges ist an der Ecke gegenüber vorbeigelaufen: Keine Ecke ihres neuen Loops liegt auf ihrer Seite aller anderen Edges (`keeps_no_region`) | wenn eine ihrer Edges kollabiert, für Faces mit drei bis fünf Edges: Ein Gebiet ohne eine alte Ecke bräuchte drei Edges, von denen keine zwei Nachbarn waren | Eckstück einer Deckfläche neben einer Fußrundung (213351), Band einer Fase, das schmaler ist, als seine Nachbarn wachsen |

Der Umlaufsinn des Loops taugt dafür nicht: Eine Face, die durch einen Punkt schrumpft, kommt punktgespiegelt wieder heraus, mit demselben Umlaufsinn und jeder Edge rückwärts.

**Reichweite am Knoten.** Um eine Lücke reicht eine Face über sich selbst und die Lücke neben ihr, nicht weiter: ihre Box in ihrer Parameterebene mit den Fußpunkten der Vertices des Knotens, dazu der Raum des längsten Abstands. Die Flächen der Faces an den zwei Enden einer langen Lücke können sich weit entfernt noch einmal treffen (221452: die zwei Endflächen des Sweeps und eine Seite 30 bis 70 mm neben dem Teil); ein solcher Punkt ist keiner des Knotens.

Zusammengezogen wird die Face mit allen Edges ihres Loops; ihre Vertices werden einer (ein **Knoten**). Verschwinden Faces, die aneinander grenzen, sind sie zusammen eine Lücke mit einem Knoten. Jede Face um die Lücke behält ihre übrigen Edges: In ihrem Loop folgt auf die Edge vor der Lücke die Edge nach ihr, das ist ihre Ecke am Knoten. Danach wird der Plan neu gemacht, auf der Topologie mit dem Knoten; kollabiert dort wieder etwas, wiederholt sich das.

| Lücke | Faces im Umlauf | in R |
|---|---|---|
| Dreieck: eine Face mit drei Nachbarn | 3 | ein Punkt der drei Nachbarn (213351: Torus und zwei Wände) |
| Streifen zwischen zwei Faces A und B mit zwei Enden (Rundung, Fase) | 4: A, Ende, B, Ende | A und B werden Nachbarn: je ein Punkt an jedem Ende, dazwischen die Edge A–B als Schnitt ihrer Offsets (213448: die scharfe Kante zwischen den Wänden) |
| Face mit k Nachbarn, oder mehrere Faces, die zusammen eine Scheibe sind (drei Rundungen mit ihrer Kugelecke) | k | Zerlegung des Umlaufs in Dreiecke, k − 2 Punkte und k − 3 neue Edges |
| keine Zerlegung, in der keine Face umgestülpt ist: Die Nachbarn treffen sich nicht (Rippe dünner als 2t zwischen parallelen Seiten) | – | der Fehler, an dem die Lücke erkannt wurde: `SurfaceEnds(Face)` oder `Collapses(Edge)` |
| Lücke am Rand eines Sheets, oder an einer Stufe | offen | wie bisher der Fehler |
| Lücke, die keine Scheibe ist: Face mit mehreren Loops (Zapfen dünner als 2t, soweit ihn die Merkmale an inneren Loops nicht lösen), Ring von Rundungen um eine Face | mehrere Umläufe | offen: wie bisher der Fehler |
| Face, die nur in einem Teil umgestülpt ist (Spline mit engem Bogen, Kegel über seine Spitze) | – | offen: wie bisher `SurfaceEnds` |
| Edge, die kollabiert, ohne dass eine ihrer Faces verschwindet (zwei Faces tauschen die Nachbarschaft) | 4 | offen: wie bisher `Collapses` |
| Face, die wiederkommt, weil ihre Nachbarn verschwinden | – | offen: scheitert an dem, was verschwindet |


213448: 23 Faces, 55 Edges, 186.124,83 mm³, 7 ms. 221452: 21 Faces, 3.817,35 mm³, 203 ms; von Hand ist der Hohlraum das scharfe Sechseck mit Inkreis 2,05 über 84,4 mm, 1.229 mm³. Alle drei sind Part-Tests mit Zeitbudget. Alle 674 Part-Tests davor bauen dieselben Formen; `offset/a-block-offset-into-itself-by-more-than-half-its-height` scheitert weiter mit `Collapses` (parallele Nachbarn), braucht dafür eine Runde mehr.

**Offen: Freiform-Rundung mit kleinem Rest-Radius** (221452 bei 1,99 und 1,999: `EdgeLost`). Zwischen der Dicke, bei der die innere Rundung noch gut baut (1,9: r = 0,1), und der, ab der sie verschwindet (1,9999: r = 10⁻⁴), müsste die Rundung mit r = 0,01 oder 0,001 gebaut werden. Das scheitert an den Punkten ihrer scharfen Edges an den Enden: Sie werden in den Ebenen quer zur alten Edge gesucht ([Kanten aus ihrer Nachbarschaft](#kanten-aus-ihrer-nachbarschaft)), und die neue Edge ist ein Bogen vom Radius 0,01 um die Mittelpunktskurve, den diese Ebenen an einem gekrümmten und verdrehten Sweep nach 1,99 mm Weg nicht mehr treffen (die Mittelpunktskurve weicht dort weiter aus, als der Bogen groß ist). Eine Fortsetzung im Abstand am Punktproblem hilft nicht, weil es keine Lösung in diesen Ebenen gibt. Es braucht die scharfe Edge von Vertex zu Vertex: Ihre Enden sind Punkte dreier Faces, die es gibt, und die Edge ist der Zweig zwischen ihnen (offener Punkt 4 in „Aufbau von unten nach oben“).

## Verlängerung des Lofts

Abgenommen am 25.11.2026, gebaut am 26.11.2026 mit der Abweichung unten.

Anlass ist der Bug-Report 2026-11-25-201055: derselbe Loft, Hollow 4 mm nach innen, offen ist eine der vier Seiten. Am Kreis ist die geöffnete Seite A (Abstand 0) tangential zu ihren Nachbarn B (Abstand −4). Das ist die Zeile „tangential, verschiedene Abstände“ der Tabelle oben: Die Offsets liegen am Kreis parallel auseinander, und ob sie sich weiter hinten treffen, entscheidet allein, wie B über sein Ende hinaus verlängert wird.

| | Verlängerung in u | Folge |
|---|---|---|
| unser Loft | Die Abbildung des Parameters wird verlängert, der Punkt läuft auf der Kurve des Schnitts weiter: am Kreis auf dem Kreis | Die versetzte Wand läuft am Kreis konzentrisch zu A (45,6 und 49,6 mm) und trifft A dort nie. Der Zweig A ∩ B' kommt bis z = 10,6 mm herunter und steigt wieder; die Ebene des Bodens (z = 4) erreicht er nicht |

**Prinzip.** *Ein Loft verlängert sich wie die Fläche, die er ist, nicht wie die Kurven, aus denen er gebaut ist: über sein Ende in u hinaus läuft jeder Schnitt geradeaus weiter, nach derselben Regel wie ein NURBS (C2-Übergang, dann Strahl).* In v tut er das schon. Das gilt für Loft und Guided Loft.

| Schnitt | heute | dann |
|---|---|---|
| Linie | geradeaus | geradeaus (dasselbe) |
| Kreisbogen, Ellipse | auf dem Kreis bzw. der Ellipse | Übergang und Strahl |
| Stück eines Splines | auf dem Rest des Splines, dahinter dessen Verlängerung | Übergang und Strahl |

Die Regel, dass die Bereiche der Faces wachsen, bis der Zweig einer Edge ihren Vertex erreicht, war als Versuch gebaut und ist wieder herausgenommen: Ohne die Verlängerung geradeaus wuchs der Bereich, und der Vertex kam trotzdem nicht. Seit dem Aufbau von unten folgt der Bereich aus dem Punkt des Vertex, der vor den Edges bekannt ist.

**Kosten:** die Auswertung, die Einschlüsse und die Schranken eines Schnitts jenseits von [0, 1] (`CurvePiece`, der Guided Loft entsprechend), die Enden der Spans dort. **Risiko:** Extend, Boolean und Verrundung, die einen Loft über sein u-Ende hinaus verwenden, ändern dort ihre Form.

**Abweichung beim Bau.** Das Risiko ist eingetreten: Ein Loft, der überall geradeaus weiterläuft, brach Extend, Boolean und Verrundung (Report 214759 ist die Regression des ersten Versuchs). Extend braucht die natürliche Fortsetzung, weil seine Randkurven ihrer Kurve folgen. Gebaut ist deshalb: Der Loft bleibt, wie er ist; der Skin (Offset Surface, Hollow, Thicken) nimmt für jede Face den Loft, der über den Bereich der Face hinaus geradeaus weiterläuft (`LoftSurface::straight_beyond`, `Surface::straight_beyond`; der Schnitt jenseits ist der Strahl entlang der Tangente am Ende, ohne den C2-Übergang), und versetzt diesen. Innerhalb des Bereichs der Face sind beide derselbe Loft. Der Guided Loft bleibt natürlich, gemessen ist er nicht.

## Verschachtelte Differenz

**Prinzip.** *Treffen sich die Ränder zweier Solids nur entlang der Ränder ihrer gemeinsamen Faces und liegt der innere im äußeren, dann ist der Rand der Differenz der äußere ohne die gemeinsamen Stücke und der innere umgedreht.* Nichts wird geschnitten, und jede Edge bleibt, was sie war (`OperationsWorld::subtract_nested`, Modul `nested` in `pm-operations`).

| Bedingung | Prüfung | sonst |
|---|---|---|
| beide sind Solids mit genau einer Shell | Topologie | Boolean |
| eine gemeinsame Face liegt auf derselben Fläche mit derselben Seite (gleiche Daten, auch dieselben Parameter) | Vergleich der Fläche | keine gemeinsame Face: Die Faces treffen sich, also Boolean |
| die Face des inneren hat einen Loop, und ihre Nachbarn sind nicht gemeinsam; ebenso die Nachbarn der Face des äußeren | Topologie | Boolean (zwei offene Faces nebeneinander, offene Face mit Loch) |
| keine andere Face des inneren trifft eine Face des äußeren, außer entlang ihrer Edges auf gemeinsamen Faces | die Boxen trennen sich (`EnclosedFace`), sonst der Schnitt der Faces | Boolean |
| die gemeinsame Face des inneren liegt im Inneren der des äußeren | ein Punkt je Loop | Boolean (die Wand neigt sich über die Öffnung) |
| der innere läuft von den gemeinsamen Faces in das Material des äußeren | die Edges sind konvex; ohne gemeinsame Face ein Punkt | Boolean |

Das Hollow ruft sie, wenn der Offset aus genau einem Solid besteht. Der Boolean ist der allgemeine Fall und der Test dagegen. Keine der Bedingungen beruht darauf, dass der innere ein Offset ist: Was der Boolean gefragt hätte, ist hier geprüft und nicht vorausgesetzt.

**Getrennt ohne Schnitt.** Ob zwei Faces sich treffen, entscheidet im häufigsten Fall der Baum der Boxen, den auch die Suche der Schnitte benutzt: Trennen sich die (orientierten) Boxen aller Paare von Knoten um mehr als die Toleranz, treffen sich die Faces nicht. `EnclosedSurface` hält den Baum einer Fläche über alle Paare, sodass ihre Boxen nur einmal entstehen. Er beweist nur „getrennt“; was er nicht trennt, entscheidet der Schnitt.

## Messung (Teil 204146)

Regelmäßiges Sechseck (Umkreis 4,79 mm), mit 71° Twist entlang eines Splines gesweept, Hollow 1,5 mm nach innen, beide Enden offen. 25.11.2026, Release, nativ, ein Thread.

| Stand | Hollow |
|---|---|
| Fit der Offsets, Suche je Edge, Boolean | 14 bis 20 s |
| Offset-Flächen | 9,4 s |
| Kanten aus ihrer Nachbarschaft | 5,7 s |
| Knoten ohne Patch werden an der Linie geteilt, die ihnen den Patch nimmt; Kurve gegen Fläche nimmt denselben Baum wie Fläche gegen Fläche | 3,3 s |
| Bogenlänge des Spines als gehaltene Stammfunktion | 2,3 s |
| Schranken der Offset-Fläche aus Längen statt aus Intervallen je Achse | 0,66 s |
| verschachtelte Differenz statt Boolean | 0,35 s |
| ein Baum je Fläche über alle Paare | 0,16 s |

## Fälle der Library

Die Teile der Library, deren Programm `shell(` ruft (445), nach dem ersten Grund, an dem das Hollow-Feature auf dem Stand von main am Offset scheiterte (96), und was die Regel für sie sagt:

| Fall | Teile | R | Berechnung | Stand |
|---|---|---|---|---|
| Edges und Vertices zwischen Faces, die bleiben (zwei oder drei geöffnete Faces an einer Ecke) | 6 | eingebettet | die Bilder stimmen überein: die Edge und der Vertex selbst | gebaut |
| Edge, an der eine Face nicht bis zu ihrer neuen Edge wuchs | 5 | eingebettet | der Bereich der Face folgt aus den Punkten der neuen Edge | gebaut |
| weitere Edge eines Vertex, die weiter als der Abstand von ihrem alten Ende läuft | 3 | eingebettet | der Punkt des Vertex ist vor den Edges bekannt | gebaut |
| Stufe (Rundung tangential an die Öffnung) | 8 | eingebettet | Stufenfläche | gebaut |
| Bohrung oder Boss nahe der Wand, Ring dünner als 2t (`LoopsPass` an inneren Loops) | 16 | durchdrungen | Zerlegung an inneren Loops und Shells | gebaut |
| Rundung, Bogen, Kugel- oder Torusecke mit r ≤ t, Kegel über seine Spitze (`SurfaceEnds`) | 18 | umgestülpt | | offen |
| Spline-, Loft- oder NURBS-Fläche mit einem Krümmungsradius < t in der Face | 14 | in einem Teil der Face umgestülpt | | offen |
| schmale Face, deren Edges kollabieren (`Collapses`), Band dünner als 2t | 12 | umgestülpt | | offen |
| Vertex mit vier Faces, deren Offsets sich nicht in einem Punkt treffen | 5 | eingebettet, mit einer Edge mehr | | offen |
| Messerkante, Offsets ohne Schnitt nahe der Edge (`EdgeLost`) | 9 | | | offen |

Gemessen mit `library run --out` über die 445 Teile, auf main mit diesem Branch: 237 korrekt (main 209), keine Regression. Von den 105, an denen das Hollow-Feature auf main scheitert, sind 28 korrekt; 66 scheitern weiter am Offset (`SurfaceEnds` 39, `VertexSplits` 11, `Collapses` 11, `LoopsPass` 3, `EdgeLost` 2), eines am Boolean B − O (00474069: der Boolean und das Mergen allein geben einen gültigen Körper, `LoopNotChained` meldet erst die volle Prüfung am Ende des Features), die übrigen an späteren Features oder am Vergleich (Built 3).

## Offene Punkte

1. **Umgestülpte Faces** (`SurfaceEnds`, `Collapses`): gebaut für Faces mit einem Loop, die ganz verschwinden, siehe [Faces, die verschwinden](#faces-die-verschwinden); offen bleibt, was dort als offen steht (Lücke ohne Scheibe, teilweise umgestülpt, Freiform-Rundung mit kleinem Rest-Radius). Der Text unten ist der Stand davor. Rundungen und Bögen mit r ≤ t, schmale Fasen, Kegel, deren Offset über die Spitze läuft. Ihr Stück von R hat w = −1 und fällt weg; die Nachbarn treffen sich direkt. Für Rundungen eines Blends ist das der Offset von B ohne die Rundung (`unblend` des Moduls `reblend`, die scharfe Kante kommt zurück), was für t ≥ r exakt dasselbe ergibt; `unblend` kennt noch keine Eckfaces (Kugelecken), und für Zylinder aus Bögen eines Sketches fehlt die Erkennung als Rundung. Allgemein braucht es den Bau von R mit umgestülpten Faces (die Fläche jenseits des Krümmungszentrums, mit umgekehrter Normale) und seine Regularisierung durch eine Selbstvereinigung, für die das Arrangement des Booleans Paare von Faces desselben Körpers und eine Auswahl nach der Windungszahl braucht.
2. **Dünne Bereiche ohne inneren Loop** (Rippe dünner als 2t, Band einer Fase): Die Zerlegung an inneren Loops greift nicht. Es braucht einen Schnitt durch B, dessen Faces bleiben (Abstand 0) und sich in R(B₁) + R(B₂) aufheben, oder die Selbstvereinigung. Ein Fall dafür ist der Bug-Report 2026-11-26-230700 (untersucht am 27.11.2026): Thicken um 8 einer Innenwand, die ein Kegel ist (halber Öffnungswinkel 0,622, Fase 76 an einer Kugel r = 80), deren kleiner Randkreis 3 mm vor der Spitze liegt (Radius 1,74). Nach innen versetzt geht der Offset über die Achse, die Normalen des Randkreises treffen sie schon nach 2,15 mm; `offset_with_room` meldet `SurfaceEnds(Pole)`. Gültig ist nur der dicke Körper nach der Selbstvereinigung: die Seite des Randkreises bis zu ihrem Schnitt mit dem Offset der Gegenseite, der Offset-Kegel von dort an.
3. **Thicken an einer geteilten Ecke mit gekrümmten Seiten und an Faces, die verschwinden** (siehe [Vertices, die sich teilen](#vertices-die-sich-teilen)): welche Fläche die Seite jenseits des Endes ihrer Kante hat; ebene Seiten sind gebaut. Offen ist 222920 (`SurfaceEnds`): Faces, die im Thicken verschwinden, und eine Implementierung für Seiten und Stufen.
4. **Splines mit engen Bögen**: Ein Teil einer Face ist umgestülpt (Schwalbenschwanz in der Face); nur die Selbstvereinigung erklärt ihn.
5. **Extend über eine Faltung des Lofts** (Report 213439): Die natürliche Fortsetzung des Lofts faltet etwa eine Viertel- bis halbe Drehung jenseits des Kreisbogens (S_u → 0, wo Kreis und Linie gegeneinander laufen). Extend findet das richtig (`CrossesItself`), aber erst nach 3,4 s: Die Geodäten der Länge 64 nähern sich der Faltung mit winzigen Schritten (du/ds ≈ 1/|S_u|), und der Fit der Randkurve braucht rund 4000 von ihnen. Keine Geodäte kreuzt die Faltung, eine Prüfung im Pfad greift also nicht; eine Faltprüfung vor dem Fit kennt den Bereich der Face noch nicht. Sauber wäre, dass der Bereich eines Lofts dort endet, wo seine Fläche faltet (S_u × S_v = 0 in der Fortsetzung), wie `DomainLimit::Folds` für die Abbildung eines Schnitts. Dann endete die Geodäte an der Faltung, und Extend scheiterte schnell mit `SurfaceEnds(face, Folds)` statt `CrossesItself`. Das kostet eine Suche nach Nullstellen von S_u × S_v in `LoftSurface::domain` und trifft Extend, Boolean und Blend auf jedem Loft jenseits seiner Schnitte; zu entscheiden ist, ob die Fehlerart wechseln darf und was `domain` kosten darf.
6. **Offset dicht an einem Krümmungszentrum** (Report 223109: Sechseck, 5,7 mm neben dem Pfad verdreht entlang eines Bogens gesweept, Hollow nach außen). Wir bauen bis 3,1 mm; 3,2 bis 3,4 scheitern sauber mit `VertexSplits`, ab 3,5 mit `SurfaceEnds` (der Offset ist über der Face selbst nicht mehr bewiesen). Dazwischen liegt das Krümmungszentrum näher an der neuen Edge als ein Achtel des Raums, der Offset behält keinen Raum, und die neue Edge läuft aus ihrem Bereich. Eine feinere Suche des Raums (zehn Halbierungen) endet bei 3,2 und 3,3 in einem Kernel-Bug weiter hinten und ist nicht übernommen. Sauber wäre die Reihenfolge Vertex, Edge, Face auch hier: die Edge auf den Offsets entlang ihrer Kurve verfolgen und den Beweis der Fläche erst über dem Gebiet führen, das die neuen Loops beranden, statt über einer Box, die vor den Edges geschätzt wird.

## Fehler des Features

| Fehler | wann |
|---|---|
| `Parameter.LengthNotPositive` | Dicke nicht über 0 oder nicht endlich |
| `Reference` | eine Face oder ein Body löst sich nicht auf |
| `Parameter.NotSolid` | ein Body ist ein Sheet |
| `Operation.Offset.*` | der Offset scheitert (Tabelle oben) |
| `Operation.Boolean.*` | der Boolean zwischen B und O scheitert |

## Entscheidungen

- **Direkter Aufbau, wo er bewiesen ist, sonst die Differenz.** Der Rand einer Öffnung ist im Allgemeinen die symmetrische Differenz der geöffneten Face und ihres Offsets (siehe die Tabelle der Ränder), und genau das entscheidet der Boolean mit seinen Regeln für Faces, die aufeinander liegen. Der direkte Aufbau ist sein Spezialfall für verschachtelte Solids: eine Regel mit geprüften Bedingungen, keine Tabelle von Randformen. Er war nötig, weil der Boolean für zwölf Paare von Wänden, die einander nie treffen, mehr Zeit brauchte als alles andere.
- **Der Offset ist eine eigene Operation** (`OperationsWorld::offset_solid`), keine Hilfe des Features: Er ist dieselbe Operation wie Offset Surface mit einem Abstand je Face und taugt für ein späteres Offset Face und Thicken eines Solids.
- **Mitre, keine Rolling-Ball-Verrundung** an Edges, an denen die Offsets auseinanderlaufen: CADFS verlängert und schneidet.
- **Name `Hollow`** im Code (Token `Hollow` gab es schon), weil `Shell` der Klassenname der Topologie ist; im UI heißt das Feature „Shell“ bzw. „Wandung“.

## Verlauf

- 22.11.: Ohne Feature 0 der 317 Teile korrekt. Erster Lauf mit Offset und Boolean: 124 korrekt. Mit `OFFSET_FACE`/`OFFSET_EDGE` im Translator: 157 korrekt; die übrigen scheitern am Offset (Tabelle der offenen Punkte) oder an anderen Gründen. Lauf über alle 10.000 Teile: 6400 korrekt (vorher 6242), 0 Regressionen. Auf dem Stand von main mit den Queries der echten Abhängigkeit (TDD) und dem Transform: 180 der 317 Teile korrekt; erste Gründe der übrigen: Hollow scheitert am Offset 72 (LoopsPass 16, SurfaceEnds 16, EdgeLost 12, VertexSplits 12, Collapses 9, Steps 7), andere Features 8, Unsupported 35 (z. B. skText 6), TranslationFailed 12, Built 6, Bug 1 (Boolean, Teil 00474069), Timeout 1 (Loft, Teil 00955558).
- 22.11. (Branch des Regularisierens): Bilder, die übereinstimmen (Abstand 0), Wachstum vom eigenen Bild, die Suche weiterer Edges eines Vertex, Zerlegung an Shells und inneren Loops, Stufen: 226 der 445 Teile mit `shell(` korrekt (vorher 198); auf dem neueren main 237 (main 209).
- Zeit: Bei Lofts bestimmen die Fits der Offsets der NURBS-Flächen und der Boolean die Kosten (Teil 00495736: Plan 17 s, Boolean 17 s, Prüfung auf Durchdringung 0,2 s); Teil 00955558 läuft in die Zeitgrenze.
- 26.11.: Vertices, die sich teilen, und die gerade Verlängerung des Lofts für den Skin gebaut, dazu die Knicke der Offset-Fläche (siehe [offset-flaeche.md](offset-flaeche.md#knicke)). Die Reports 181832, 182236, 201055, 201929, 202059, 202134 und 214759 bauen; 213439 scheitert sauber an `CrossesItself` (nach 3,4 s, offener Punkt 5). Thicken an einer geteilten Randecke ist für ebene Seiten gebaut; 213724 scheitert an der gekrümmten Seite sauber mit `SideFails` (offener Punkt 3).
- 26.11. (Aufbau von unten): Der Skin baut erst Punkte, dann Faces, dann Edges, dann Vertices („Aufbau von unten nach oben“). Die Schätzung der Gehrung, das Verdoppeln der Bereiche und die Suche der Vertices als Treffen zweier Kurven sind entfernt. Alle Part-Tests bauen dieselben Formen.
- 26.11. (Faces, die verschwinden): Eine Face ohne Gebiet auf ihrem Offset wird mit ihren Edges zu einem Knoten zusammengezogen, und die Regel der Vertices schließt die Lücke ([Faces, die verschwinden](#faces-die-verschwinden)). Was vom Radius einer Fläche bleiben muss, damit ihr Offset eine Fläche ist, ist jetzt die kleinste Größe eines Features (10 Auflösungen) statt einer Auflösung.
- 26.11. (Reports nach 221452): Das Bild einer geschlossenen Edge auf dem Offset schließt mit der Periode der Edge (225111, Thicken einer Kugel mit einem Loch neben ihrer Achse: 3 Faces, 34.556,72 mm³).
