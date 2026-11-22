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

Innen sind die Wände B − O, außen O − B (Boolean `Subtract`). Damit folgt alles, was die Öffnung betrifft, aus dem Boolean, ohne eigene Regel: Eine geöffnete Face liegt mit Abstand 0 auf ihrem eigenen Offset. Wo B und O dort aufeinander liegen (dieselbe Fläche, dieselbe Seite), bleibt nichts: Das ist die Öffnung. Was von der einen nicht von der anderen bedeckt ist, ist der Rand der Öffnung, die Stirnfläche der Wand:

| Wo die Wand an die Öffnung stößt | Rand | woher |
|---|---|---|
| die Wand neigt sich von der Öffnung weg (Kasten oben offen) | Ring auf der Fläche der Öffnung zwischen B und O | Stück der Face von B, behält ihren Namen |
| die Wand neigt sich über die Öffnung (Boden einer Tasche geöffnet) | Streifen auf der Fläche der Öffnung jenseits der Face von B | Stück der Face von O, `Side(Face)` |

Ohne geöffnete Face liegt O ganz in B (innen) bzw. B ganz in O (außen), und der Boolean macht daraus einen Hohlraum: eine zweite Shell.

**Der Offset behält die Topologie von B** (Modul `skin` in `pm-operations`, dieselben Regeln wie für Offset Surface und Thicken, mit einem Abstand je Face): Jede Face liegt auf dem Offset ihrer Fläche, jede Edge dort, wo sich die Offsets ihrer Faces treffen, jeder Vertex dort, wo sich seine Edges treffen.

| Edge von B | im Offset |
|---|---|
| scharf | Schnitt der beiden Offsets (Mitre): zur konvexen Seite wachsen die Faces bis dorthin, zur konkaven werden sie dort beschnitten. Der erste Näherungspunkt ist p + m·(a + b)/(1 + c) + h·(a − b)/(1 − c) mit den Normalen a, b, c = a·b, dem Mittel m und der halben Differenz h der beiden Abstände |
| glatt, beide Faces mit demselben Abstand | Bild der Edge, auf beiden Offsets dasselbe |
| glatt, Faces mit verschiedenem Abstand (eine geschlossene Face tangential an eine geöffnete) | keine: die Offsets liegen parallel auseinander (Fehler `Steps`, siehe Offene Punkte) |

| Vertex von B | im Offset |
|---|---|
| alle Faces haben dort eine Normale und denselben Abstand | sein Bild P + d·n |
| sonst | der gemeinsame Punkt seiner neuen Edges |

**Namen.** Die Wand einer Face heißt `Offset(Face)` nach der Face, deren Offset sie ist (Token `Offset`); eine Face von O auf einer geöffneten Face heißt `Side(Face)`. Die Faces von B behalten ihre Namen, auch die Stücke einer geöffneten Face, die Rand bleiben. Der Körper behält den Namen von B. Edges und Vertices benennt der Namer am Ende des Features. Eine Query von CADFS nach `OFFSET_FACE` einer Face nennt die Wand `Offset(Face)`, eine nach `OFFSET_EDGE` einer Edge die Edge zwischen den Wänden (oder Wand und Rand) der beiden Faces dieser Edge.

## Gültigkeit des Offsets

Der Offset ist nur dann ein Solid, wenn seine Topologie die von B bleiben kann. Der Plan prüft das, bevor die World sich ändert, und der Offset wird nach dem Bauen geprüft; was nicht hält, ist ein sauberes Scheitern mit dem Objekt, das es zeigt, nie ein ungültiger Körper für den Boolean:

| Prüfung | Fehler (`SkinError`) | Beispiel |
|---|---|---|
| Die Fläche hat über der Face einen Offset | `SurfaceEnds(Face)` | Rundung vom Radius r ≤ t nach innen |
| Jede Edge behält Länge und Richtung | `Collapses(Edge)` | Kante einer Face, die schmaler als die Dicke wird |
| Die Offsets einer scharfen Edge treffen sich bei ihr | `EdgeLost(Edge)` | |
| Die Edges eines Vertex treffen sich in einem Punkt | `VertexSplits(Vertex)` | Vertex, an dem eine neue Edge entstehen müsste |
| Glatte Edge zwischen Faces mit demselben Abstand | `Steps(Edge)` | geschlossene Face tangential an eine geöffnete |
| Die Loops einer Face behalten ihre Seiten | `LoopsPass(Face)` | Platte dünner als 2t, Bohrung, deren Offset über die Außenkontur wächst |
| Keine zwei Faces ohne gemeinsame Edge schneiden sich | `Crosses(Face, Face)` | Hohlraum, der in die Wand wächst |

Die Seite eines Loops gegenüber einem anderen wird am nächsten Punkt des anderen Loops gelesen: in einer Lane links von ihr, an einer Ecke, die zur Face hin dreht, links beider Lanes, an einer Ecke, die von ihr weg dreht, links einer der beiden. Geprüft werden Anfang und Mitte jeder Lane; ein Loop, der einen anderen zwischen diesen Punkten kreuzt, bleibt unentdeckt.

## Fehler des Features

| Fehler | wann |
|---|---|
| `Parameter.LengthNotPositive` | Dicke nicht über 0 oder nicht endlich |
| `Reference` | eine Face oder ein Body löst sich nicht auf |
| `Parameter.NotSolid` | ein Body ist ein Sheet |
| `Operation.Offset.*` | der Offset scheitert (Tabelle oben) |
| `Operation.Boolean.*` | der Boolean zwischen B und O scheitert |

## Entscheidungen

- **Differenz statt direktem Aufbau.** Die Wände hätten sich auch direkt bauen lassen (Faces von B, Faces von O umgedreht, Ränder dazwischen). Der Rand ist aber im Allgemeinen die symmetrische Differenz der geöffneten Face und ihres Offsets (siehe die Tabelle der Ränder), und genau das entscheidet der Boolean mit seinen Regeln für Faces, die aufeinander liegen. Eine Regel statt einer Tabelle von Randformen.
- **Der Offset ist eine eigene Operation** (`OperationsWorld::offset_solid`), keine Hilfe des Features: Er ist dieselbe Operation wie Offset Surface mit einem Abstand je Face und taugt für ein späteres Offset Face und Thicken eines Solids.
- **Mitre, keine Rolling-Ball-Verrundung** an Edges, an denen die Offsets auseinanderlaufen: CADFS verlängert und schneidet.
- **Name `Hollow`** im Code (Token `Hollow` gab es schon), weil `Shell` der Klassenname der Topologie ist; im UI heißt das Feature „Shell“ bzw. „Wandung“.

## Offene Punkte

Jeder dieser Punkte ist ein Wechsel der Topologie des Offsets, den der Offset heute als Fehler meldet. Gemessen auf den 317 Teilen der Library, deren erster Grund `shell` war (Verlauf unten).

1. **Faces, die im Offset verschwinden** (`SurfaceEnds`): konvexe Rundungen und Bögen mit Radius ≤ t, schmale Fasen. Prinzip: Eine Face, deren Offset über ihr nicht existiert, gehört nicht zum Offset; ihre Nachbarn treffen sich direkt. Für Rundungen ist das der Offset von B ohne die Rundung (`unblend` des Moduls `reblend`, die scharfe Kante unter der Rundung kommt zurück), was für t ≥ r exakt dasselbe ergibt. Für Zylinder aus Bögen eines Sketches fehlt die Erkennung als Rundung.
2. **Stufen** (`Steps`): An einer glatten Edge zwischen einer geschlossenen und einer geöffneten Face legt CADFS eine Stufenfläche zwischen die beiden Offsets: die Regelfläche entlang der gemeinsamen Normalen, wie die Seitenfläche von Thicken (`thicken::side_plan`, dafür in ein gemeinsames Modul zu ziehen). Die Edge hat dann zwei Bilder, eines auf jedem Offset. Regel für die Vertices an einer solchen Edge: Eine Edge, die an einem Vertex endet, an dem eine ihrer Faces eine Stufe hat, endet dort, wo sie das Bild der Stufe auf dieser Face trifft, sonst dort, wo sie ihre Nachbarn trifft. Enden die beiden Edges einer Ecke einer Face an verschiedenen Punkten, ist die Strecke zwischen ihnen eine Edge dieser Face und der Stufenfläche; Strecken mit denselben Enden sind eine Edge. Das erklärt die drei Fälle der Library: den Vertex aus Stufe, Wand und Boden (die Bodenface bekommt die Strecke), die Kugelecke dreier Rundungen an der Öffnung und die Gehrung zweier Rundungen (beide Stufen teilen die Strecke). Der Plan des Skins wird dafür von einer Abbildung 1 : 1 der Topologie auf eine Abbildung mit geteilten Edges und Vertices erweitert.
3. **Durchdringungen** (`LoopsPass`, `Crosses`): Bereiche dünner als 2t, Bohrungen und Taschen nahe einer Wand. Prinzip: Der Offset ist die Menge der Punkte, die der rohe Offset mindestens einmal umläuft (Regularisierung durch Selbstvereinigung). Dafür braucht das Arrangement des Booleans Paare von Faces desselben Körpers.
4. **Kollabierende Edges und Vertices** (`Collapses`, `VertexSplits`, `EdgeLost`): kurze Edges, deren Vertices im Offset zusammenfallen, und Vertices, an denen eine neue Edge entsteht.

## Verlauf

- 22.11.: Ohne Feature 0 der 317 Teile korrekt. Erster Lauf mit Offset und Boolean: 124 korrekt. Mit `OFFSET_FACE`/`OFFSET_EDGE` im Translator: 157 korrekt; die übrigen scheitern am Offset (Tabelle der offenen Punkte) oder an anderen Gründen. Lauf über alle 10.000 Teile: 6400 korrekt (vorher 6242), 0 Regressionen. Auf dem Stand von main mit den Queries der echten Abhängigkeit (TDD) und dem Transform: 180 der 317 Teile korrekt; erste Gründe der übrigen: Hollow scheitert am Offset 72 (LoopsPass 16, SurfaceEnds 16, EdgeLost 12, VertexSplits 12, Collapses 9, Steps 7), andere Features 8, Unsupported 35 (z. B. skText 6), TranslationFailed 12, Built 6, Bug 1 (Boolean, Teil 00474069), Timeout 1 (Loft, Teil 00955558).
- Zeit: Bei Lofts bestimmen die Fits der Offsets der NURBS-Flächen und der Boolean die Kosten (Teil 00495736: Plan 17 s, Boolean 17 s, Prüfung auf Durchdringung 0,2 s); Teil 00955558 läuft in die Zeitgrenze.
