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

**Der rohe Offset, Objekt für Objekt** (Modul `skin` in `pm-operations`, dieselben Regeln wie für Offset Surface und Thicken, mit einem Abstand je Face). Jede Face wird über ihren Rand hinaus so weit versetzt, wie ihre Edges es brauchen: bis zur Gehrung, gemessen vom Bild der Edge auf ihrem eigenen Offset, und auf ihrer Fläche gestreckt um 1 / (1 − d · k) mit der Normalkrümmung k in der Richtung, in die sie wächst (der Offset verkürzt Längen dort, wo er zu einem Krümmungszentrum hin läuft). Die Gehrung ist der Schnitt der Tangentialebenen, eine Schätzung erster Ordnung; wo sich die Offsets einer Edge nicht innerhalb der Bereiche ihrer Faces treffen (gekrümmte Faces unter flachem Winkel), werden beide Faces doppelt so weit versetzt, bis zu sechs Mal, wie die Suche nach den Vertices wächst.

| Edge von B | in R |
|---|---|
| zwischen zwei Faces, deren Bilder eines Punktes übereinstimmen (\|n_a − n_b\| · d innerhalb der Auflösung): tangential mit demselben Abstand, oder beide mit dem Abstand 0 | ihr Bild, auf beiden Offsets dasselbe |
| scharf | Schnitt der beiden Offsets (Gehrung): zur konvexen Seite wachsen die Faces bis dorthin, zur konkaven werden sie dort beschnitten. Der erste Näherungspunkt ist p + m·(a + b)/(1 + c) + h·(a − b)/(1 − c) mit den Normalen a, b, c = a·b, dem Mittel m und der halben Differenz h der beiden Abstände; die neue Edge ist der Zweig durch den Punkt beider Offsets bei ihm in der Mitte der Edge, innerhalb des Abstands und der Toleranz ([Kanten aus ihrer Nachbarschaft](#kanten-aus-ihrer-nachbarschaft)) |
| glatt, Faces mit verschiedenem Abstand (eine geschlossene Face tangential an eine geöffnete) | zwei Bilder, eines auf jedem Offset, und zwischen ihnen die Stufenfläche (siehe Stufen) |

| Vertex von B | in R |
|---|---|
| alle Faces mit demselben Abstand und übereinstimmenden Bildern (eine Normale, oder der Abstand 0) | sein Bild P + d·n |
| sonst | der Punkt, an dem sich seine neuen Edges treffen: die zwei, die sich am steilsten treffen, geben ihn, jede weitere läuft durch ihn. Jede Edge wird dafür von ihrem alten Ende aus entlang ihrer Kurve gesucht, über eine Länge, die vom Abstand an wächst, solange der nächste Punkt am Ende des Gesuchten liegt |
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

B₀ ist B ohne die Faces von M, jede Face mit einem Fuß über ihm geschlossen. M ist durch Kappen geschlossen: die Stücke der Flächen der Füße innerhalb der Loops. Jede Face von M wird verschoben wie in B, jede Kappe wie die Face ihres Fußes, sodass sich die Kappen in R(B₀) ∓ R(M) aufheben. Zerlegt wird, wenn R(B) an einer Face mit inneren Loops die Topologie nicht hält (`LoopsPass`, `Crosses`): an allen inneren Loops von B, die Merkmale sind. B₀ und jedes M werden wieder nach derselben Regel versetzt. Ist O leer (ein Ring, der dünner als 2t ist), bleibt der ganze Körper Wand.

**Namen.** Die Wand einer Face heißt `Offset(Face)` nach der Face, deren Offset sie ist (Token `Offset`); eine Face von O auf einer geöffneten Face heißt `Side(Face)`. Die Faces von B behalten ihre Namen, auch die Stücke einer geöffneten Face, die Rand bleiben. Der Körper behält den Namen von B. Edges und Vertices benennt der Namer am Ende des Features. Eine Query von CADFS nach `OFFSET_FACE` einer Face nennt die Wand `Offset(Face)`, eine nach `OFFSET_EDGE` einer Edge die Edge zwischen den Wänden (oder Wand und Rand) der beiden Faces dieser Edge.

## Gültigkeit des Offsets

Der rohe Offset wird gebaut, wenn er die Topologie von B halten kann. Der Plan prüft das, bevor die World sich ändert, und der Offset wird nach dem Bauen geprüft; was nicht hält und sich nicht zerlegen lässt, ist ein sauberes Scheitern mit dem Objekt, das es zeigt, nie ein ungültiger Körper für den Boolean:

| Prüfung | Fehler (`SkinError`) | Beispiel |
|---|---|---|
| Die Fläche hat über der Face einen Offset | `SurfaceEnds(Face)` | Rundung vom Radius r ≤ t nach innen |
| Jede Edge behält Länge und Richtung | `Collapses(Edge)` | Kante einer Face, die schmaler als die Dicke wird |
| Die Offsets einer scharfen Edge treffen sich bei ihr | `EdgeLost(Edge)` | Messerkante, deren Offsets weit von ihr auseinanderlaufen |
| Die Edges eines Vertex treffen sich in einem Punkt | `VertexSplits(Vertex)` | Vertex mit vier Faces, an dem eine neue Edge entstehen müsste |
| Die Stufenfläche hat eine Fläche, und ihre Ecken schließen | `Steps(Edge)` | Ecke einer Face, deren Edges an Stufen verschiedener Edges enden |
| Die Loops einer Face behalten ihre Seiten | `LoopsPass(Face)` | Platte dünner als 2t, Bohrung, deren Offset über die Außenkontur wächst |
| Keine zwei Faces ohne gemeinsame Edge schneiden sich | `Crosses(Face, Face)` | Hohlraum, der in die Wand wächst |

Die Seite eines Loops gegenüber einem anderen wird am nächsten Punkt des anderen Loops gelesen: in einer Lane links von ihr, an einer Ecke, die zur Face hin dreht, links beider Lanes, an einer Ecke, die von ihr weg dreht, links einer der beiden. Geprüft werden Anfang und Mitte jeder Lane; ein Loop, der einen anderen zwischen diesen Punkten kreuzt, bleibt unentdeckt.

## Kanten aus ihrer Nachbarschaft

**Prinzip.** *Der rohe Offset behält die Topologie von B. Also ist jede seiner scharfen Edges die Fortsetzung einer alten, und ein Punkt von ihr folgt aus einem Punkt der alten Edge.* Der Schnitt zweier Offsets ist hier keine Frage „wo treffen sich diese Flächen?“, sondern „wohin ist dieser Punkt gewandert?“. Nur wo sich Teile treffen können, die in B nicht benachbart sind, wird gesucht.

Die Regel für eine scharfe Edge:

1. **Näherung.** Am alten Punkt p in der Mitte der Edge die Gehrung p + m·(a + b)/(1 + c) + h·(a − b)/(1 − c) (`mitre`).
2. **Startpunkt.** Newton zieht sie auf beide Offsets, in der Ebene durch die Gehrung senkrecht zur Tangente der alten Edge (vier Unbekannte: zwei Parameter je Fläche; drei Gleichungen aus demselben Punkt auf beiden Offsets, eine aus der Ebene). Gestartet wird in den Parametern der alten Edge auf beiden Flächen.
3. **Kurve.** Von dort wird der Zweig nach beiden Seiten bis zum Ende der Bereiche verfolgt, ohne Suche, mit den Beweisen, die jede verfolgte Schnittkurve hat (`GeometricAlgorithmsSurface::branch_near`).
4. **Enden.** Aus den Vertices.

Eine Auswahl unter Zweigen gibt es nicht, weil nur der eine entsteht.

| Edge | Startpunkt | Kurve |
|---|---|---|
| zwischen Faces mit demselben Bild (glatt, oder beide Abstand 0) | keiner | ihr Bild |
| am Rand der Faces (eine Face) | keiner | ihr Bild |
| glatt, verschiedene Abstände (Stufe) | keiner | zwei Bilder und die Stufenfläche |
| scharf, offen | Newton in der Mitte | der Zweig durch ihn |
| scharf, geschlossen (Ring) | Newton in der Mitte | der Zweig durch ihn, der sich schließen muss, sonst `EdgeLost` |
| scharf, Offsets mit geschlossener Form (zwei Ebenen, gemeinsame Achse) | Newton in der Mitte | von der geschlossenen Form der Zweig durch ihn |
| scharf, eine der Faces mit Abstand 0 (Rand einer Öffnung) | Newton in der Mitte | der Zweig durch ihn |
| scharf, Newton konvergiert nicht oder verlässt die Bereiche | – | beide Faces doppelt so weit versetzt und neu, bis zu sechs Mal, dann `EdgeLost` |
| scharf, der Startpunkt liegt weiter als der Abstand von der Gehrung | – | wie die Zeile darüber |
| scharf, die Offsets berühren sich am Startpunkt, statt sich zu schneiden | Newton | `EdgeLost` |
| scharf, zwei Zweige kreuzen sich am Startpunkt | Newton | `EdgeLost` |
| scharf, die neue Edge existiert in der Mitte der alten nicht | Newton | was folgt, scheitert an `Collapses`, `LoopsPass` oder `VertexSplits` |

Die Suche bleibt der allgemeine Fall, gegen den `branch_near` getestet ist. Offset Surface und Thicken verwenden denselben `skin`.

## Edges mit einem tangentialen Ende (Vorschlag, nicht abgenommen, nicht gebaut)

Anlass ist der Bug-Report 2026-11-25-182236: Loft von einem Kreis auf ein Rechteck, Hollow 9 mm nach innen, beide Enden offen. Die Seiten gehen am Kreis tangential ineinander über und stoßen zum Rechteck hin scharf aneinander.

**Prinzip.** *Was der rohe Offset von einer scharfen Edge schon weiß, wird nicht gesucht: Sind ihre Faces an einem Punkt P tangential und haben sie denselben Abstand d, dann ist Q = P + d·n ein Punkt beider Offsets und damit ein Punkt der neuen Edge. Die neue Edge läuft durch jeden solchen Punkt geradeaus.*

Warum „geradeaus“ dort nicht von selbst geschieht: In Q haben beide Offsets dieselbe Normale. Ihr Unterschied quer zur Tangentialebene ist dort von zweiter Ordnung, im häufigen Fall eine indefinite Form Q(x, x), und der Schnitt besteht aus zwei Zweigen, die sich in Q kreuzen. Der eine setzt die alte Edge fort, der andere ist das Nebenprodukt der verlängerten Flächen. Auf dem ersten wechselt n_a × n_b in Q das Vorzeichen (der Winkel zwischen den Faces geht durch null), auf jedem Weg, der in Q auf den anderen Zweig abbiegt, nicht. Die Verfolgung hält das Vorzeichen und biegt deshalb ab.

Die Enden der Edge kommen wie bisher aus den Vertices. Ob das neue Ende vor oder hinter Q liegt, ist deshalb kein Fall: Die Kurve läuft immer durch Q bis zum Ende der Bereiche, und der Vertex schneidet sie ab.

| Faces der scharfen Edge an ihrem Ende P | Form der Offsets in Q | Kurve |
|---|---|---|
| schneiden sich | – | der Zweig durch den Startpunkt, wie oben |
| tangential, derselbe Abstand | indefinit: zwei Zweige kreuzen sich | der Zweig durch den Startpunkt bis Q, jenseits von Q derselbe Zweig geradeaus weiter: von den vier halben Richtungen in Q die, die der ankommenden gegenüberliegt. Eine Kurve, ihre Tangente ist in Q stetig |
| tangential, derselbe Abstand | definit: die Offsets berühren sich nur in Q | `EdgeLost` |
| tangential, derselbe Abstand | entartet: höhere Ordnung, die Richtungen fallen zusammen | `EdgeLost` |
| tangential, verschiedene Abstände | – (die Offsets liegen dort parallel auseinander, Q gibt es nicht) | der Zweig durch den Startpunkt; was er nicht erreicht, scheitert wie bisher an `VertexSplits` |

Die erste Zeile ist die heutige Regel. Ist Q zugleich der neue Vertex (alle Faces des Vertex mit demselben Abstand), gilt die Zeile „sein Bild“ der Tabelle der Vertices unverändert, und die Kurve läuft über ihr Ende hinaus.

**Was dafür gebaut werden müsste:**

1. **Offset-Fläche über dem Loft** ([offset-flaeche.md](offset-flaeche.md#stufen), Stufe 3). Heute ist der Offset eines Lofts ein Fit. Q liegt dann nur bis auf die Abweichung des Fits auf beiden Flächen, und statt der Kreuzung haben die Fits dort zwei Äste einer engen Hyperbel.
2. **`branch_near` mit bekannten Kreuzungen.** Der Aufrufer gibt die Punkte Q mit; die Verfolgung endet in ihnen (die Zonen dafür gibt es: `TouchZone`, `crossing_directions`), setzt auf der anderen Seite in der gegenüberliegenden Richtung neu an und gibt beide Stücke als eine Kurve zurück. Sie erkennt keine Kreuzung selbst, sie weiß sie. Die Länge der Zone folgt wie überall aus der Toleranz, hier rund 0,03 mm (√(tol/|Q(x, x)|) bei einer Toleranz von 2·10⁻⁵ mm und einem Winkel, der um 0,018 je mm wächst).
3. **Der Skin** gibt je scharfer Edge die Enden mit, an denen ihre Faces tangential sind (`agree`, die Prüfung gibt es) und denselben Abstand haben.

Tests: zwei Regelflächen, die sich an einem Ende ihrer gemeinsamen Kante berühren, gegen die Punkte aus einer Newton-Lösung auf beiden Offsets; je ein Test für die Zeilen `EdgeLost`; der Bug-Report als Part-Test gegen die Ecken unten.

**Nicht abgedeckt:** eine Edge, deren Faces in ihrem Inneren tangential werden (konvex, dann konkav). Für sie gälte dieselbe Regel, der Punkt P müsste aber auf der Edge gesucht werden.

### Messung (Teil 182236)

25.11.2026. Alle drei Dicken werden ohne Fehler gebaut: 10 Faces, jede Wand eine Offset-Fläche mit vier Edges, keine Ecke in Q. Verglichen ist eine der vier Ecken in z = 0 mit der Newton-Lösung auf den exakten Offsets der geradlinig über z = 0 verlängerten Regelflächen:


Der Neuaufbau ist der des ganzen Dokuments (Import und Shell). Unser Stand: `VertexSplits` nach rund 2,6 s (Release, nativ, ein Thread), davon 0,35 s in den 12 Schnitten zweier Flächen; wie sich der Rest auf die Fits der Offsets und die Suche der Vertices verteilt, ist nicht gemessen.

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
| Edge, an der eine Face nicht bis zur Gehrung wuchs (gemessen am Bild der anderen Face, ohne Krümmung) | 5 | eingebettet | Wachstum vom eigenen Bild aus, gestreckt, und verdoppelt, wo die Offsets sich nicht treffen | gebaut |
| weitere Edge eines Vertex, die weiter als der Abstand von ihrem alten Ende läuft | 3 | eingebettet | die Suche wächst wie für die ersten zwei | gebaut |
| Stufe (Rundung tangential an die Öffnung) | 8 | eingebettet | Stufenfläche | gebaut |
| Bohrung oder Boss nahe der Wand, Ring dünner als 2t (`LoopsPass` an inneren Loops) | 16 | durchdrungen | Zerlegung an inneren Loops und Shells | gebaut |
| Rundung, Bogen, Kugel- oder Torusecke mit r ≤ t, Kegel über seine Spitze (`SurfaceEnds`) | 18 | umgestülpt | | offen |
| Spline-, Loft- oder NURBS-Fläche mit einem Krümmungsradius < t in der Face | 14 | in einem Teil der Face umgestülpt | | offen |
| schmale Face, deren Edges kollabieren (`Collapses`), Band dünner als 2t | 12 | umgestülpt | | offen |
| Vertex mit vier Faces, deren Offsets sich nicht in einem Punkt treffen | 5 | eingebettet, mit einer Edge mehr | | offen |
| Messerkante, Offsets ohne Schnitt nahe der Edge (`EdgeLost`) | 9 | | | offen |

Gemessen mit `library run --out` über die 445 Teile, auf main mit diesem Branch: 237 korrekt (main 209), keine Regression. Von den 105, an denen das Hollow-Feature auf main scheitert, sind 28 korrekt; 66 scheitern weiter am Offset (`SurfaceEnds` 39, `VertexSplits` 11, `Collapses` 11, `LoopsPass` 3, `EdgeLost` 2), eines am Boolean B − O (00474069: der Boolean und das Mergen allein geben einen gültigen Körper, `LoopNotChained` meldet erst die volle Prüfung am Ende des Features), die übrigen an späteren Features oder am Vergleich (Built 3).

## Offene Punkte

1. **Umgestülpte Faces** (`SurfaceEnds`, `Collapses`): Rundungen und Bögen mit r ≤ t, schmale Fasen, Kegel, deren Offset über die Spitze läuft. Ihr Stück von R hat w = −1 und fällt weg; die Nachbarn treffen sich direkt. Für Rundungen eines Blends ist das der Offset von B ohne die Rundung (`unblend` des Moduls `reblend`, die scharfe Kante kommt zurück), was für t ≥ r exakt dasselbe ergibt; `unblend` kennt noch keine Eckfaces (Kugelecken), und für Zylinder aus Bögen eines Sketches fehlt die Erkennung als Rundung. Allgemein braucht es den Bau von R mit umgestülpten Faces (die Fläche jenseits des Krümmungszentrums, mit umgekehrter Normale) und seine Regularisierung durch eine Selbstvereinigung, für die das Arrangement des Booleans Paare von Faces desselben Körpers und eine Auswahl nach der Windungszahl braucht.
2. **Dünne Bereiche ohne inneren Loop** (Rippe dünner als 2t, Band einer Fase): Die Zerlegung an inneren Loops greift nicht. Es braucht einen Schnitt durch B, dessen Faces bleiben (Abstand 0) und sich in R(B₁) + R(B₂) aufheben, oder die Selbstvereinigung.
3. **Vertices mit mehr als drei Faces**, deren Offsets sich nicht in einem Punkt treffen: R bekommt eine neue Edge zwischen den zwei Faces, die die beiden Punkte tragen, an denen sich je drei benachbarte Faces treffen; bei vier Faces eine der zwei Diagonalen, die, deren Offsets sich schneiden.
4. **Splines mit engen Bögen**: Ein Teil einer Face ist umgestülpt (Schwalbenschwanz in der Face); nur die Selbstvereinigung erklärt ihn.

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
