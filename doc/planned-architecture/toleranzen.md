# Toleranzmodell

Geometrie wird mit Gleitkommazahlen berechnet und ist deshalb nie exakt. Zwei Kurven, die sich treffen sollen, treffen sich nur ungefähr; eine Edge, die auf einer Fläche liegen soll, liegt nur ungefähr darauf. Das Toleranzmodell legt fest, wo solche Gleichheiten gespeichert werden, wie genau sie erfüllt sein müssen und wie Widersprüche vermieden werden.

## Gleichheit wird in der Topologie gespeichert

Jede Verbindung in der [Topologie](topologie.md) ist eine gespeicherte Gleichheit bzw. eine gespeicherte Aussage „liegt auf“:

| Gespeichert | Bedeutet |
|---|---|
| Zwei Edges haben denselben Vertex | Ihre Endpunkte sind gleich. |
| Zwei Faces teilen sich eine Edge (je eine Lane) | Die Ränder beider Faces sind dieselbe Kurve. |
| Eine Lane liegt in einem Loop eines Faces | Die Edge liegt auf der Surface dieses Faces. |
| Die Lane hat eine PCurve | Zusätzlich: **wo** die Edge auf der Surface liegt, in (u, v). |
| `start` und `end` der Edge sind Vertices | Der Vertex liegt auf der Curve, bei `t0` bzw. `t1`. |

Dass eine Edge auf einer Fläche liegt, ist also nicht implizit, sondern doppelt gespeichert: topologisch durch die Zugehörigkeit der Lane zum Face und geometrisch durch die PCurve, die jede Lane hat.

### Topologie sagt dass, Toleranz sagt wie genau

Jede gespeicherte Gleichheit hat geometrisch mehrere Darstellungen, die nie exakt übereinstimmen. Eine Edge zwischen zwei Faces hat z. B. drei Darstellungen derselben Kurve:

```
Curve der Edge (3D)
Surface A ∘ PCurve der Lane in Face A
Surface B ∘ PCurve der Lane in Face B
```

Die Toleranz der Edge gibt an, wie weit diese Darstellungen höchstens voneinander abweichen (ein Schlauch um die Curve). Weil die PCurves denselben Parameter wie die Curve haben (siehe [Parametrisierung der PCurve](geometrie.md#parametrisierung-der-pcurve)), gilt das punktweise: Für jeden Parameter t liegen `surface(pcurve(t))` und `curve(t)` höchstens die Toleranz der Edge auseinander. Die Toleranz eines Vertex gibt an, wie weit sein Point höchstens von den Endpunkten der Curves seiner Edges und von Surface ∘ PCurve an den Enden seiner Lanes entfernt ist (eine Kugel um den Point).

- Die **Topologie** sagt, *dass* etwas gleich ist. Das ist kombinatorisch und transitiv (siehe [Topologische Entscheidungen sind kombinatorisch](topologie.md#topologische-entscheidungen-sind-kombinatorisch)).
- Die **Toleranz** sagt, *wie genau* die Geometrie diese Aussage erfüllt.
- `check_geometry` prüft, ob die Geometrie die Toleranz einhält (siehe [Prüfung](schichtenmodell.md#prufung)).

### Was nicht gespeichert ist

Geometrische Beziehungen ohne Verbindung in der Topologie gelten als unbekannt, z. B.:

- Eine Edge liegt zufällig auch auf der Surface eines dritten Faces, mit dem sie nicht verbunden ist.
- Zwei benachbarte Faces liegen auf derselben Ebene.
- Zwei Edges verschiedener Bodies liegen übereinander.

Braucht eine Operation solche Beziehungen (z. B. ein Boolean), berechnet sie sie selbst, und zwar jede Frage nur einmal (siehe unten). Das Ergebnis schreibt sie als Topologie fest; erst dann ist es eine gespeicherte Gleichheit.

Benachbarte Faces auf derselben Surface sind erlaubt und müssen nicht zu einem Face verschmolzen werden, ebenso Edges, die glatt ineinander übergehen. Dass zwei Faces auf derselben Fläche liegen, ist eine solche nicht gespeicherte Beziehung. Verschmelzen ist eine eigene Operation, die das Feature aufruft, weil sie Namen vereinigt (siehe [Zusammenbauen im Boolean](boolean.md#7-zusammenbauen)).

### Wann zwei Objekte zusammenfallen

Zwei Objekte mit Toleranz fallen zusammen, wenn ihr Abstand höchstens die **Summe** ihrer Toleranzen ist, ihre Toleranzkugeln bzw. -schläuche sich also überschneiden. Das folgt aus der Bedeutung der Toleranz: Der wahre Punkt liegt irgendwo in der Kugel, und zwei Kugeln, die sich überschneiden, können denselben Punkt enthalten. Ein Face zählt mit der linearen Auflösung. So rechnen auch manche Kernel; andere nehmen das Maximum der beiden Toleranzen, das ist strenger.

## Nicht-Transitivität

Vergleiche mit Toleranz sind nicht transitiv:

```
a ●──── 0,8 tol ────● b ──── 0,8 tol ────● c
         a ≈ b              b ≈ c         aber a ≉ c  (1,6 tol)
```

Vereinigt ein Algorithmus a mit b und ein anderer b mit c, hängt das Ergebnis davon ab, wer zuerst gefragt hat. Am gefährlichsten ist es, wenn dieselbe Frage zweimal gestellt wird und unterschiedlich beantwortet wird, z. B. einmal von a aus und einmal von c aus gerechnet. Dann sagt ein Teil des Modells „Schnitt“ und ein anderer „kein Schnitt“, und die Topologie passt nicht mehr zusammen.

Eine vollständige Lösung hat kein Kernel. Die folgenden Strategien halten das Problem klein; die Grundidee ist bei allen: **Jede Gleichheit wird einmal geometrisch entschieden und danach topologisch festgehalten.**

### Einmal entscheiden, topologisch festhalten

Sind zwei Punkte als gleich erkannt, werden sie zu einem Vertex. Danach fragt niemand mehr die Geometrie, ob sie gleich sind, sondern vergleicht IDs. Die Toleranz wird nur beim Entstehen einer Verbindung gebraucht, nie beim späteren Lesen.

### Toleranz wächst beim Vereinigen

Werden a und b zu einem Vertex vereinigt, bekommt der Vertex eine Toleranz, die beide Positionen umfasst. Kommt danach c hinzu, wird gegen den vereinigten Vertex mit seiner neuen Toleranz geprüft, nicht gegen b. Der Vertex sagt damit selbst, wie ungenau er ist. Dasselbe gilt für Edges. Manche Kernel kennen dafür tolerante Vertices und Edges, andere eine Toleranz an jedem Vertex, jeder Edge und jedem Face.

### Obergrenze

Lokale Toleranzen dürfen `MAX_LOCAL_TOL` nicht überschreiten (siehe [Lokale Toleranzen](#lokale-toleranzen)). Würde eine Vereinigung die Toleranz darüber hinaus vergrößern, schlägt die Operation fehl, statt das Modell aufzuweichen. Ohne Obergrenze wachsen Toleranzen von Operation zu Operation, bis das Modell für keine Operation mehr brauchbar ist.

### Mindestgröße für Features

Ketten wie a–b–c entstehen nur, wenn Dinge in der Größenordnung der Toleranz im Modell vorkommen. Edges, Faces und Abstände müssen deshalb deutlich größer als die Toleranz sein: Die **Mindestgröße** eines Objekts ist `MIN_FEATURE_FACTOR` mal die größte Toleranz unter ihm und seinen Rändern (bei einer Edge ihre eigene und die ihrer Vertices, bei einem Face die seiner Edges und Vertices), mindestens `MIN_FEATURE_FACTOR` mal die lineare Auflösung. Bei einem Abstand zwischen zwei Objekten zählt die größere der beiden Toleranzen. `deep_check` meldet zu kurze Edges und zu schmale Faces als Fehler; Operationen, die ein Maß unter der Mindestgröße erzeugen würden, scheitern vorher (z. B. `TooShort` beim Extrude, `BelowMinimumSize` beim Boolean).

### Gruppen gemeinsam entscheiden

Fallen viele Kandidaten auf einmal an (z. B. beim Vernähen nach einem Import), werden zuerst alle Paare gesammelt, die nah beieinander liegen. Daraus werden Gruppen gebildet (Zusammenhangskomponenten). Pro Gruppe wird dann entschieden: Ist ihr Durchmesser klein genug, wird sie vereinigt, sonst ist es ein Fehler. Das Ergebnis hängt so nicht von der Reihenfolge ab.

### Jede Frage nur einmal stellen

Innerhalb einer Operation wird jede geometrische Frage genau einmal beantwortet, z. B. jeder Schnitt zwischen einer Edge und einem Face. Alle Teile der Operation verwenden dasselbe Ergebnis. Dadurch können sich zwei Teile eines Algorithmus nicht widersprechen.

### Vergleiche sind dreiwertig

Ein Vergleich gemessener Größen hat drei Antworten: kleiner, innerhalb der Toleranz, größer. Die Funktion dafür steht einmal in der Numerik (`compare_with_tolerance(a, b, tol)` → `Less | Within | Greater`, mit `classify(value, tol)` für das Vorzeichen einer Größe gegen null), und wer sie aufruft, behandelt `Within` ausdrücklich. Außerhalb der Numerik gibt es auf Gleitkommazahlen keine Vergleichsoperatoren und keine vergleichenden Methoden (`min`, `max`, `clamp`, `signum`, `partial_cmp`, `total_cmp`): Jeder Vergleich ist ein Aufruf von `compare_with_tolerance` oder von `compare_exact(a, b, reason)`, dessen Begründung als String-Literal am Aufruf steht; ein Lint prüft das (`kernel/lints/`). Integer vergleichen mit Operatoren; Tests sind ausgenommen, weil sie prüfen und nicht entscheiden. Ein zweiwertiger Vergleich (`a < b`, oder `a < b − ε`) macht aus dem Rauschen eine Seite: Beim Vorzeichen eines Skalarprodukts von −7·10⁻¹⁰ entschied das Rauschen zwischen „die nächste Kante liegt hinter dem Vertex“ und „sie ist fast tangential“, obwohl beides falsch war; die Kante war parallel, und die Antwort stand in der Kreuzung der Kontaktkurve. Ein ε verschiebt eine solche Kippstelle nur. `Within` heißt: Die Messung entscheidet nicht, und die Antwort kommt von der Konstruktion (das Ende des Bereichs ist das Ende; die Kante ist die eigene; das Face liegt auf der Surface des Trägers) oder die Operation scheitert sauber, mit Stelle.

Die Toleranz ist die des Modells für die Größe und ihre Ordnung: linear für Abstände, Winkel mal Hebel für Richtungen, die Parameterauflösung für Parameter einer Kurve, die Reichweite der zweiten Ordnung √(2·tol/|Δκ|) für Berührungen; sie heißt im Code beim Namen und wird abgeleitet, nie am Aufruf gewählt.

Nicht jeder Vergleich ist eine Messung. Knoten derselben Kurve, Indizes als Zahl, Werte derselben Herkunft, deren Ordnung die Konstruktion garantiert, und der nähere von zwei Kandidaten, bei dem ein Gleichstand nichts ändert, werden exakt verglichen. Ein ε dort macht den Vergleich nicht-transitiv (a ≈ b, b ≈ c, aber a ≉ c), bricht Sortierungen und versteckt, dass eine Frage zweimal gestellt wird. Am exakten Vergleich steht, warum die Größen exakt vergleichbar sind.

## Toleranzen in den Schichten

Toleranzen werden in den [Schichten](schichtenmodell.md) unterschiedlich verwendet:

| Art | Was | Schichten |
|---|---|---|
| Entscheidung | Gleich oder ungleich, Schnitt oder kein Schnitt, berührend oder schneidend | Operationen, Face-Algorithmen, geometrische Algorithmen |
| Gespeicherte Daten | Lokale Toleranz an Vertex und Edge, Ergebnisse von Entscheidungen als Verbindungen | Topologie |
| Rechengenauigkeit | Abbruchkriterium, maximaler Fehler einer Näherung | Geometrie, Numerik |

Entschieden wird schon in den geometrischen Algorithmen, z. B. ob sich zwei Kurven schneiden, berühren oder aufeinander liegen. Diese Schicht kennt keine Topologie und merkt sich nichts: Sie bekommt die Toleranz als Parameter vom Aufrufer und gibt ihr Ergebnis zurück. Festgehalten wird das Ergebnis von den Operationen, die es als Topologie eintragen (z. B. als gemeinsamen Vertex). Ab dann ist es eine gespeicherte Gleichheit und wird nur noch über IDs verglichen. Die Topologie selbst entscheidet nie mit Toleranz.

Damit dieselbe Frage nicht zweimal unterschiedlich beantwortet wird, merken sich die Aufrufer der geometrischen Algorithmen (Face-Algorithmen und Operationen) die Ergebnisse und fragen jede Frage nur einmal (siehe [Jede Frage nur einmal stellen](#jede-frage-nur-einmal-stellen)).

## Globale Genauigkeit

Feste Konstanten in der [Numerik](numerik.md):

| Konstante | Wert | Bedeutung |
|---|---|---|
| Einheit | mm, rad | Alle Längen sind Millimeter, alle Winkel Radiant. |
| Modellraum | ±5·10⁵ mm | Jede Koordinate jedes Bodys liegt in diesem Bereich. |
| Lineare Auflösung | 1·10⁻⁵ mm | Zwei Punkte, die näher beieinander liegen, sind derselbe Punkt. Untergrenze jeder Toleranz. |
| Sketch-Auflösung | 1·10⁻⁶ mm | Ein [Sketch](sketch.md#solver) gilt als gelöst, wenn alle Residuen höchstens so groß sind. Ein Zehntel der linearen Auflösung, damit gelöste Sketches sicher innerhalb der linearen Auflösung liegen. |
| Sketch-Zielgenauigkeit | 1·10⁻⁸ mm | Der Solver eines Sketches hört auf, sobald alle Residuen darunter liegen. Muss kleiner als die Sketch-Auflösung sein, damit der Solver nicht schon an der Grenze von „gelöst“ aufhört. |
| Winkelauflösung | 1·10⁻¹¹ rad | Winkel darunter gelten als 0. |
| Parameterauflösung | 1·10⁻¹² relativ | Zwei Parameter a und b sind gleich, wenn \|a − b\| ≤ 10⁻¹² · (1 + max(\|a\|, \|b\|)). |

Ein leeres `tol` an Vertex oder Edge bedeutet die lineare Auflösung.

Warum:

- **Konstanten statt Einstellung:** Ein leeres `tol` bedeutet so überall dasselbe, und ein gespeicherter Body baut immer gleich. Eine einstellbare Genauigkeit wäre globaler Zustand.
- **Feste Einheit:** Andere Einheiten werden an der Grenze des Kernels umgerechnet (Import, Export, API), ebenso werden Koordinaten außerhalb des Modellraums dort verschoben. Wäre die Einheit im Kernel wählbar, würde ein Body je nach Einheit anders bauen, weil Gleitkommazahlen nicht skalierungsinvariant sind.
- **Werte:** Die lineare Auflösung liegt etwa 10⁵-mal über der Schrittweite einer `f64`-Zahl am Rand des Modellraums. Dieser Abstand fängt angesammelte Rundungsfehler auf. Eine feinere Auflösung oder ein größerer Modellraum würde ihn verkleinern. Der Modellraum reicht für Objekte bis einige 100 m, die Auflösung für Strukturen ab etwa 1 µm.
- **Keine absoluten Schwellen im Code:** Jede Schwelle wird aus diesen Konstanten oder aus lokalen Toleranzen abgeleitet, damit klar ist, wovon sie abhängt.

## Lokale Toleranzen

Feste Konstanten in der [Numerik](numerik.md#konstanten), wie die globale Genauigkeit:

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `MAX_LOCAL_TOL` | 100 × lineare Auflösung = 10⁻³ mm | [Obergrenze](#obergrenze) jeder lokalen Toleranz an Vertex und Edge | Groß genug, dass Rundung, Fits (`FIT_ACCURACY`) und Importe aus Systemen mit gröberer Auflösung darunter bleiben; darüber hinaus entstehen Toleranzen nur aus Fehlern im Modell, nicht aus der Rechnung. Kernel lassen tolerante Edges in lokalen Operationen ebenfalls bis zum Hundertfachen ihrer Auflösung zu. Hängt von der linearen Auflösung ab. |

## Genauigkeit von Näherungen

| Konstante | Modul | Wert | Bedeutung |
|---|---|---|---|
| `FIT_ACCURACY` | Geometrie | 10⁻⁶ mm | Höchste Abweichung eines Fits von der exakten Geometrie, z. B. des Fits einer [IntersectionCurve](geometrie.md#intersectioncurve) vom exakten Schnitt oder des Fits einer [BlendSurface](geometrie.md#blend). Geht in die Toleranz der Edge ein und liegt deshalb ein Zehntel unter der linearen Auflösung, wie die Sketch-Auflösung: Weil keine Toleranz unter die lineare Auflösung fällt, vergrößert ein Fit die Toleranz einer Edge nicht, auch wenn das an `FIT_SAMPLES_PER_SPAN` Stellen gemessene Maximum das wahre unterschätzt. Feiner ginge auf Kosten der Spans (bei einem kubischen Fit etwa das 1,8-Fache je Zehnerpotenz, weil der Fehler wie h⁴ fällt), gröber würde die Toleranz an jeder Schnitt- und Kontakt-Edge spürbar. Zwei Größenordnungen über `CORRECTOR_TARGET`, damit die exakten Punkte, gegen die gemessen wird, genau genug sind. Hängt von der linearen Auflösung ab. |
| `CORRECTOR_TARGET` | Geometrie | 10⁻⁸ mm | Ziel des [Korrektors](geometrie.md#verfolgen-eines-asts), der einen Punkt auf beide Surfaces eines Schnitts zieht: Newton hört auf, wenn alle Residuen darunter liegen. Drei Größenordnungen unter der linearen Auflösung, damit der Korrektor nichts von `FIT_ACCURACY` verbraucht; zwei über der Schrittweite einer `f64`-Zahl am Rand des Modellraums (etwa 10⁻¹⁰ mm), damit Newton es sicher erreicht. Hängt von der linearen Auflösung und vom Modellraum ab. |

## Entscheidungen

| Regel | Gilt für |
|---|---|
| Jede Verbindung in der Topologie ist eine gespeicherte Gleichheit. Geometrische Beziehungen ohne Verbindung gelten als unbekannt. | Topologie und alles darüber |
| Gleichheit wird einmal entschieden und als gemeinsame Topologie festgehalten. Danach wird nur noch über IDs verglichen. | Operationen |
| Schichten ohne Topologie bekommen die Toleranz als Parameter, entscheiden damit und geben das Ergebnis zurück, ohne es sich zu merken. | Geometrische Algorithmen, Geometrie |
| Zwei Objekte fallen zusammen, wenn ihr Abstand höchstens die Summe ihrer Toleranzen ist. | Operationen, Face-Algorithmen, geometrische Algorithmen |
| Lokale Toleranzen haben die Obergrenze `MAX_LOCAL_TOL` = 10⁻³ mm. Wird sie überschritten, schlägt die Operation fehl. | Operationen |
| Gruppen werden gemeinsam entschieden, unabhängig von der Reihenfolge. | Operationen, z. B. Vernähen und Import |
| Jede geometrische Frage wird pro Operation nur einmal gestellt. | Operationen, Face-Algorithmen |
| Edges, Faces und Abstände haben eine Mindestgröße von `MIN_FEATURE_FACTOR` = 10 mal ihrer Toleranz. `deep_check` meldet Verstöße, Operationen scheitern vorher. | Auswertung (`deep_check`), Operationen |
| Benachbarte Faces auf derselben Surface sind erlaubt; verschmolzen wird nur durch eine eigene Operation. | Topologie, Operationen |
| Dass zwei Faces entlang einer Edge tangential anschließen, hält die Operation fest, die den Anschluss baut (`Edge.smooth`); gemessen wird es nicht, weil gefittete Anschlüsse nur bis auf den Fit tangential sind. | Topologie, Operationen, Face-Algorithmen ([Konvexität einer Edge](face-algorithmen.md#konvexitat-einer-edge)) |
| Vertex und Edge haben eine eigene Toleranz `tol`, die beim Vereinigen wächst. Sie ist nur gesetzt, wenn sie größer als die lineare Auflösung ist. | Topologie |
| Die globale Genauigkeit besteht aus festen Konstanten in der Numerik: Einheit mm und rad, Modellraum ±5·10⁵ mm, lineare Auflösung 10⁻⁵ mm, Sketch-Auflösung 10⁻⁶ mm, Sketch-Zielgenauigkeit 10⁻⁸ mm, Winkelauflösung 10⁻¹¹ rad, Parameterauflösung 10⁻¹² relativ. | alle Schichten |
| Andere Einheiten und Koordinaten außerhalb des Modellraums werden an der Grenze des Kernels umgerechnet bzw. verschoben. | Import, Export, API |
| Schwellen im Code werden aus der globalen Genauigkeit oder lokalen Toleranzen abgeleitet, nie als absolute Zahl geschrieben. | alle Schichten |
| Zwei Richtungen gelten als gleich (parallel, senkrecht, koaxial), wenn sie über die Ausdehnung des Bereichs, in dem es darauf ankommt, höchstens um die Toleranz voneinander abweichen: Winkel mal Länge höchstens `tol`, z. B. die Diagonale des Suchbereichs eines Schnitts oder die Länge der Kurve, die extrudiert wird. Ein fester Winkel entschiede bei langen Teilen zu grob und bei kleinen zu fein. Die Winkelauflösung ist die Untergrenze. | geometrische Algorithmen ([Geschlossene Formen](geometrische-algorithmen.md#geschlossene-formen), [Erzeugen von Geometrie](geometrische-algorithmen.md#erzeugen-von-geometrie)) |
| Außerhalb der Numerik vergleicht niemand Gleitkommazahlen mit Operatoren oder vergleichenden Methoden. Gemessene Größen: `compare_with_tolerance(a, b, tol)` → `Less | Within | Greater` mit benannter Toleranz der richtigen Ordnung, `Within` ausdrücklich behandelt. Exakt vergleichbare Größen: `compare_exact(a, b, reason)` mit der Begründung am Aufruf. Ein Lint prüft es ([Vergleiche sind dreiwertig](#vergleiche-sind-dreiwertig)). | alle Schichten; die Funktion in der Numerik |

## Offene Fragen

- Braucht auch das Face eine Toleranz, oder reichen Vertex und Edge?
- Wo wird exakt gerechnet (exakte oder adaptive Prädikate), und wo genügt Gleitkomma?
- Gemeinsame Geometrie: Geometrie wird geteilt (siehe [Unveränderlich und geteilt](geometrie.md#unveranderlich-und-geteilt)). Offen ist, ob das eine Aussage ist: Bedeutet dasselbe Surface-Objekt an zwei Faces „liegen auf derselben Fläche“, so dass Operationen sich darauf verlassen dürfen?
