# Linear Pattern und Circular Pattern

Dieses Dokument legt fest, wie Linear Pattern und Circular Pattern Kopien erzeugen: welche Instanzen es gibt, wo sie liegen, aus welchen Referenzen Richtung und Achse kommen, wie die Kopien heißen und woran ein Pattern scheitert. Wie der Code dokumentiert wird, steht in [doku-schreiben.md](doku-schreiben.md).

## Ziel

Achse mit Reverse, Abstand bzw. Winkel oder Up to reference, Anzahl der Instanzen einschließlich des Seeds, eine zweite Richtung, Instances to Skip, Instances to Vary, Vary sketch, Geometry pattern und Propagate visual properties.

Vorhanden ist bereits, was eine Kopie unter einer Bewegung braucht: Mirror kopiert Bodies (`World::copy_body`), bewegt sie (`World::transform_body`) und benennt sie nach ihren Originalen (`Copy`). Pattern verwendet dieselbe Funktion; sie wird dazu um die Instanz erweitert, nicht verdoppelt.

## Prinzip

### 1. Ein Pattern ist eine Menge von Starrbewegungen

Ein Pattern bestimmt eine Menge von Instanzen. Jede Instanz hat einen Index (i, j), beginnend bei 1, und eine Starrbewegung M(i, j). Die Instanz (1, 1) ist der Seed: M(1, 1) ist die Identität, er wird nicht kopiert. Jede andere Instanz ist eine Kopie des Seeds unter ihrer Bewegung. Was eine Kopie ist, hängt davon ab, was gemustert wird (Abschnitt 5); wo sie liegt, hängt nur von M ab.

| Pattern | Instanzen | Bewegung M(i, j) |
|---|---|---|
| Linear, eine Richtung | (i, 1), i = 1 … n₁ | Translation um (i − 1) · s₁ · d₁ |
| Linear, zwei Richtungen | alle (i, j), i = 1 … n₁, j = 1 … n₂ | Translation um (i − 1) · s₁ · d₁ + (j − 1) · s₂ · d₂ |
| Linear, zwei Richtungen, Pattern seed only | (i, 1) und (1, j) | wie oben |
| Circular, eine Richtung | (i, 1), i = 1 … n₁ | Rotation um die Achse um (i − 1) · Δ₁ |
| Circular, zwei Richtungen | (i, 1) und (1, j) | (i, 1) wie oben; (1, j) Rotation um −(j − 1) · Δ₂ |

d₁, d₂ sind Einheitsvektoren (Abschnitt 2), s₁, s₂ die Abstände, Δ₁, Δ₂ die Winkel zwischen benachbarten Instanzen (Abschnitt 3).

n = 1 in einer Richtung ist erlaubt und erzeugt in dieser Richtung nichts.

### 2. Richtung und Achse aus einer Referenz

Ein Element gibt entweder eine **Gerade** (Punkt und Richtung) oder nur eine **Normale** (Richtung). Das Linear Pattern nimmt die Richtung von beidem, das Circular Pattern braucht eine Gerade. Das ist eine Regel für alle Referenzen:

| Referenz | gibt | Linear | Circular |
|---|---|---|---|
| Base Axis X, Y, Z | Gerade durch den Ursprung | ✅ | ✅ |
| gerade Edge, Line eines Sketches | Gerade der Kurve | ✅ | ✅ |
| Kreis-Edge, Circle oder Arc eines Sketches | Achse des Kreises (Mittelpunkt, Normale seiner Ebene) | ✅ | ✅ |
| Face auf Zylinder, Kegel, Torus | Achse der Rotationsfläche | ✅ | ✅ |
| planare Face, Konstruktionsebene | Normale | ✅ | ❌ `NoAxisLine` |
| alles andere (Freiform, Ellipse, Kugel) | nichts | ❌ `NoDirection` | ❌ `NoAxisLine` |

Eine Base Plane ist als Richtung nicht wählbar: ihre Normale ist eine Base Axis (Top Z, Front −Y, Right X). Die Richtung einer Geraden ist die Richtung der Kurve mit steigendem Parameter, die einer Rotationsfläche die ihrer Achse, die einer planaren Face die Normale aus dem Material: dieselben Größen, die `Shape` in `pm-analysis` für das Messen liefert. **Reverse** kehrt d bzw. den Drehsinn um. Der Drehsinn ist rechtshändig um die Richtung der Achse.

Zwei Richtungen eines Linear Pattern dürfen nicht parallel sein (`DirectionsParallel`, nach der Regel für Richtungen: |d₁ × d₂| · Größe ≤ tol mit der Größe des Seeds). Antiparallel ist parallel.

### 3. Abstände und Winkel

| Pattern | Modus | Eingabe | Abstand zwischen Nachbarn |
|---|---|---|---|
| Linear | Spacing and instances | s > 0, n ≥ 1 | s |
| Circular | Instance spacing | Δ > 0, n ≥ 1 | Δ |
| Circular | Equal spacing | Gesamtwinkel θ ∈ (0, 2π], n ≥ 1 | θ / n bei einer vollen Umdrehung, sonst θ / (n − 1) |

**Equal spacing** verteilt die n Instanzen gleichmäßig auf den Bogen [0, θ], die letzte am Ende des Bogens. Bei einer vollen Umdrehung ist das Ende des Bogens sein Anfang, der Seed; der Bogen ist geschlossen, und die n Instanzen teilen ihn in n gleiche Teile. Beides ist dieselbe Regel: n Punkte gleichmäßig auf einem Bogen, wobei auf einem geschlossenen Bogen Anfang und Ende ein Punkt sind. Eine volle Umdrehung ist θ innerhalb der Winkelauflösung von 2π; θ wird dann genau 2π, wie beim Revolve. Equal spacing mit n = 1 ergibt keine Kopie, unabhängig von θ.

### 4. Instanzen, die nichts sind

- **Instances to Skip:** eine Liste von Indizes (i, j). Eine übersprungene Instanz wird nicht erzeugt. Ein Index außerhalb der Menge der Instanzen wird ignoriert und bleibt gespeichert, damit er wieder wirkt, wenn die Anzahl wächst. Der Seed (1, 1) kann nicht übersprungen werden (`SkipSeed`).
- **Zusammenfallende Instanzen:** Zwei Instanzen fallen zusammen, wenn ihre Bewegungen jede Ecke der Box des Seeds auf denselben Punkt innerhalb der linearen Auflösung bringen. Das ist eine Regel für beide Patterns: beim Circular Pattern z. B. Instance spacing 90° mit n = 5 oder zwei Arme, die sich nach einer halben Umdrehung treffen, beim Linear Pattern ein Abstand unter der linearen Auflösung. Übersprungene Instanzen zählen dabei nicht; die Marker bleiben.
- **Instanzen ohne Wirkung:** Hat ein Seed-Feature in einer Instanz keine Wirkung, weil seine Tools keinen Körper seines Scope erreichen (`NoContact`, `NothingRemoved`, `NoOverlap`), wird die Instanz nicht erzeugt. Jeder andere Fehler eines Seed-Features scheitert (Abschnitt 8).

### 5. Was gemustert wird

Ein Pattern hat eine Art von Seed. Wo eine Instanz liegt, hängt nur von M ab (Abschnitt 1); was sie ist, von der Art des Seeds:

| Seed | Instanz | Abschnitt |
|---|---|---|
| Bodies (Solids und Sheets) | Kopie jedes Bodies unter M; die Kopien aller Instanzen sind die Tools der Operation des Seeds (unten) | gebaut |
| Features | die Seed-Features an der bewegten Stelle neu regeneriert | 8 |
| Features mit Geometry pattern | die Tools der Seed-Features kopiert, bewegt und mit der Operation des Seeds angewendet | 9 |
| Reference Geometry (Konstruktionsebenen) | eine neue Konstruktionsebene durch das Bild der Ebene | 14 |
| Faces | Faces to Pattern | 16 |

**Operation der Kopien von Bodies.** Die Kopien eines Seeds aus Bodies sind Tools wie die eines Extrude: Ein Seed aus Bodies hat eine `ToolOperation`, und nachdem alle Instanzen kopiert sind, wendet `ToolOperation::apply` sie einmal auf alle Kopien an, nach denselben Regeln und mit denselben Fehlern wie beim Extrude (`NoContact`, `NothingRemoved`, `NoOverlap`). Add, Remove und Intersect mit einem Scope gehen darüber hinaus (Onshape: Result body operation des Part Pattern und Mirror). Merge solids des Mirror ist Add mit den Bodies des Seeds als Scope; der eigene Fehler `ImageApart` entfällt, ein Bild, das keinen Body des Scope berührt, ist `NoContact`. Ein Tool bleibt getrennt, wenn der Body, in dem es nach der Vereinigung liegt, keine Fläche eines Body des Scope hat (erkannt an den Namen, die diese Flächen vor der Vereinigung trugen); welches Tool es ist, sagt sein Marker. Der Name des Body entscheidet nicht: Nimmt ein Tool einen Body des Scope auf, kann das Ergebnis den Namen des Tools tragen. Die Operation gehört zum Seed aus Bodies: Features wirken durch ihre eigenen Operationen, Ebenen haben keine. Abschnitt 4 (Instanzen ohne Wirkung) gilt für Seed-Features in einer Instanz, nicht für die Operation der Kopien von Bodies, die als Ganzes scheitert wie die Tools eines Extrude.

**Add mit Sheets** (Bug-Report 2026-11-26-234543, „Extend function to sheet bodies please“, gebaut am 27.11.2026). Für Sheets ist das Gegenstück der Vereinigung das Vernähen: Sind alle Bodies des Seeds und des Scope Sheets, vernäht Add die Sheets des Scope und die Kopien entlang der Randkanten, die sie teilen ([`knit`](../kernel/crates/operations/src/knit.rs), dieselbe Operation wie das Feature Knit), statt sie zu vereinigen. Remove und Intersect bleiben bei Solids.

| Bodies des Seeds und des Scope | Kopien | Ergebnis |
|---|---|---|
| alle Solids | | die Vereinigung wie bisher |
| alle Sheets | hängen über gemeinsame Randkanten mit dem Scope zusammen | ein Sheet im Body des ersten Scope-Body, der seinen Namen behält |
| alle Sheets | eine Kopie teilt keine Randkante mit den anderen | `NoContact`, wie ein Tool, das keinen Body des Scope berührt |
| alle Sheets | zwei Faces kreuzen sich, berühren sich oder liegen aufeinander, Edges mit mehr als zwei Faces, nicht orientierbar | der Fehler des Vernähens, wie beim Feature Knit |
| gemischt | | `NotSolid` wie bisher |


### 6. Namen

Die Instanz (i, j) des Features P heißt `P / Instance i / Instance j` (zwei geschachtelte nummerierte Namen mit dem neuen Token `Instance`). Die Kopie eines Bodies oder einer Face mit dem Namen x heißt in Instanz I `P · Copy(x, I)`: dieselbe Regel wie bei Mirror (`P · Copy(x)`), um die Instanz als zweite Quelle erweitert. Edges und Vertices wie bei Mirror: ein vorgeschriebener Name wird als `Copy` übernommen, ein impliziter am Ende des Features aus den neuen Namen der Faces gebildet.

Der Name einer Instanz hängt nur von ihrem Index ab, nicht von n oder von übersprungenen Instanzen: Wer n₁ von 4 auf 6 erhöht, behält die Referenzen auf die Faces der Instanzen 2 bis 4. Die Features heißen `Linear Pattern n` und `Circular Pattern n` (zwei neue Feature-Tokens; das reservierte `Pattern` bleibt unbelegt).

### 7. Scheitern

| Fehler | Wann |
|---|---|
| `Reference` | Richtung, Achse oder ein Body löst nicht auf |
| `NoDirection` | die Referenz gibt keine Richtung (Linear), Tabelle in Abschnitt 2 |
| `NoAxisLine` | die Referenz gibt keine Gerade (Circular), Tabelle in Abschnitt 2 |
| `TooFewBodies` | kein Body gewählt |
| `LengthNotPositive`, `AngleNotPositive` | s ≤ 0, Δ ≤ 0 oder θ ≤ 0, auch keine endliche Zahl |
| `AngleAboveFullTurn` | θ > 2π (Equal spacing) |
| `InstanceCountZero` | n < 1 |
| `DirectionsParallel` | zwei Richtungen eines Linear Pattern parallel |
| `SkipSeed` | der Seed steht in Instances to Skip |

Ein Pattern, das nach dem Überspringen keine Kopie erzeugt, ist kein Fehler: Es lässt das Teil, wie es ist, wie n = 1.

### 8. Features als Seed

**Regel:** Eine Instanz ist dieselbe Folge von Seed-Features, regeneriert in einem Zustand, in dem sich die Seed-Features an der Stelle M befinden. Was dabei mit einer Eingabe eines Seed-Features geschieht, folgt aus ihrer Herkunft, nicht aus dem Feature:

1. **Ein Sketch, den ein Seed-Feature verwendet, wird bewegt.** Die Instanz sieht ihn mit dem Frame M ∘ F statt F. Mit ihm bewegt sich alles, was aus ihm folgt: Profil, Pfad, Querschnitte, Guides und Punkte aus dem Sketch, die Normale des Sketches als Richtung eines Extrude und als Achse einer Hole, eine Line des Sketches als Achse eines Revolve. Das ist die eine Stelle, an der ein Feature seinen Sketch in den Raum trägt (der Frame des `SketchEntry`); kein Feature bekommt dafür eigenen Code.
2. **Ein Objekt, das ein früheres Seed-Feature erzeugt hat, wird durch dasselbe Objekt der Instanz ersetzt.** Die Referenz auf x wird in Instanz I zur Referenz auf `P · Copy(x, I)` (Abschnitt 6). So wird ein Fillet mit dem Extrude gemustert, dessen Edges es verrundet.
3. **Alles andere bleibt, wo es ist, und wird für jede Instanz neu gelöst:** das Ende an einem Vertex, einer Face, einer Ebene oder einem Body, Up to next, Through all, der Scope, eine Edge des Modells als Achse oder Guide, die Face, auf der ein Sketch liegt.

Die Instanzen werden in der Reihenfolge ihrer Indizes regeneriert, in jeder Instanz die Seed-Features in ihrer Reihenfolge im Baum. Jede Instanz wirkt auf den Zustand nach der vorigen Instanz, mit der Operation des Seeds (Add, Remove, Intersect, New Body).

Ein Seed-Feature, an dem sich nach Regel 1 und 2 nichts bewegt, würde in jeder Instanz dasselbe tun: `NotPatternable`. Sketch und Plane verändern keinen Body; sie sind keine Seeds, sondern Eingaben (ein Sketch bewegt sich mit dem Feature, das ihn verwendet; eine Plane ist Reference Geometry, Abschnitt 14).

| Feature | bewegt (Regel 1) | ersetzt, wenn von einem Seed-Feature erzeugt (Regel 2), sonst neu gelöst (Regel 3) |
|---|---|---|
| Extrude | Profil, Richtung (Normale des Sketches) | Ende Up to vertex, Up to face/plane, Up to body; Scope. Up to next, Through all neu gelöst |
| Revolve | Profil; Achse als Line des Sketches | Achse als Edge des Modells; Scope |
| Sweep | Profil, Pfad | Scope |
| Loft | Querschnitte, Guides aus Sketches, Start und Connections (Punkte der Querschnitte) | Guides als Edges des Modells; Scope |
| Hole | Punkte, Achse (Normale des Sketches) | Start an der Part (wo die Achse eintritt), Through all; Scope |
| Planar Surface | Rand aus Sketch | Rand aus Edges des Modells |
| Fillet, Chamfer | – | Edges und Faces der Sets |
| Delete Face, Offset Surface, Thicken, Extend Surface, Trim Surface, Knit | – | Faces, Edges, Sheets und Tool |
| Boolean, Delete Body, Mirror, Linear Pattern, Circular Pattern | – | Bodies, Ebene bzw. Richtung und Achse |

Die letzten drei Zeilen sind nur zusammen mit dem Feature musterbar, das ihre Objekte erzeugt (sonst `NotPatternable`): ein Fillet mit seinem Extrude, ein Boolean mit den Features, die seine Bodies erzeugen. Ein Pattern als Seed ergibt ein Pattern von Patterns.

**Scheitern:** Scheitert ein Seed-Feature in einer Instanz aus einem anderen Grund als fehlender Wirkung (Abschnitt 4), scheitert das Pattern mit dem Fehler des Features, dem Feature und dem Index der Instanz (`FeatureError::Instance`, Code `Instance.<Code des Features>`; beim Mirror `Image.<…>` ohne Index). Ob zwei Instanzen zusammenfallen, entscheidet die Regel aus Abschnitt 4 mit der Box der Objekte, die die Seed-Features erzeugt haben.

**Namen:** Ein Objekt, das ein Seed-Feature in Instanz I erzeugt, heißt `P · Copy(x, I)`, wobei x der Name ist, den es im Seed trägt: dieselbe Regel wie für Bodies (Abschnitt 6). Ein Fillet auf der Edge einer Instanz referenziert also `Copy(…, I)`, und der Name überlebt, wenn n wächst.

### 9. Geometry pattern

Option für Features als Seed. Die Tools, die die Seed-Features bauen (Extrude, Revolve, Sweep, Loft, Hole: ein Body je Profil oder Punkt), werden einmal im Seed gebaut, je Instanz kopiert und bewegt (`copies::image`) und mit Operation und Scope des Seeds angewendet; die Enden werden nicht neu gelöst. Alle Tools einer Operation gehen in einen Boolean je Body, wie bei der Hole. Ein Seed-Feature ohne Tool (Fillet, Chamfer, Surface-Features) hat mit Geometry pattern nichts zu kopieren: `NotPatternable`.

### 10. Instances to Skip in der UI

Der Kernel liefert zu einem Pattern für jede Instanz außer dem Seed ihren Index und einen Marker: das Bild des Mittelpunkts der Box des Seeds unter M(i, j), derselbe Punkt, den die Prüfung auf zusammenfallende Instanzen verwendet. Übersprungene Instanzen haben ihren Marker auch, damit man sie zurückholen kann. Wie die Connectors des Loft ist das eine Abfrage am Feature (`PatternFeature::markers`), kein Teil des Ergebnisses. Der Viewer zeichnet die Marker, solange die Seite offen ist; ein Klick schaltet die Instanz in Instances to Skip ein oder aus. Die Seite zeigt die Liste mit den Indizes (i, j).

### 11. Up to reference (Linear Pattern)

Anstelle von Spacing and instances legt eine Referenz fest, wo die letzte Instanz liegt, für jede der beiden Richtungen.

- **Referenz:** ein Vertex oder Punkt eines Sketches (Punkt q), eine planare Face oder Konstruktionsebene (Ebene durch q mit Normale m).
- **Länge:** L = Abstand vom Seed-Punkt p zur Referenz entlang d. Punkt: L = (q − p) · d. Ebene: L = ((q − p) · m) / (d · m); d parallel zur Ebene (|d · m| · Ausdehnung einer Ebene ≤ lineare Auflösung) ist `ReferenceParallel`. Die letzte Instanz liegt bei L − o (Reverse offset: L + o); o ≥ 0, sonst `DistanceNegative`.
- **Seed-Punkt:** der Mittelpunkt der Box des Seeds (derselbe Punkt wie für Marker und zusammenfallende Instanzen) oder ein gewählter Vertex bzw. Punkt eines Sketches (Selected reference). Eine Regel für alle Arten von Seeds (Bodies, Features, Ebenen) statt dreier Schwerpunkte.
- **Spacing gegeben:** n = ⌊(L − o) / s⌋ + 1, eine Instanz genau auf L − o (innerhalb der linearen Auflösung) zählt mit; mehr Instanzen als ein Zähler fasst: `TooManyInstances`. **Anzahl gegeben:** s = (L − o) / (n − 1).
- L − o ≤ lineare Auflösung (Referenz hinter oder am Seed) ist `ReferenceBehind`.

UI: je Richtung die Wahl „Abstand und Anzahl“ / „Bis Referenz“; die Referenz wird erwartet, bis sie gewählt ist (wie ein Ende Up to vertex beim Extrude).

### 12. Instances to Vary

- **Spacing increment** δ je Richtung (gebaut): Abstand zwischen Instanz k und k + 1 ist s + (k − 1) · δ, die Instanz i liegt also bei (i − 1) · s + δ · (i − 1)(i − 2) / 2 (eine Funktion `position` für beide Patterns); für das Circular Pattern dasselbe mit Winkeln. Nur wo der Abstand gegeben ist: Spacing and instances bzw. Instance spacing, sonst `IncrementNotApplicable`. Jeder Abstand muss über 0 bleiben (der erste s, der letzte s + (n − 2) · δ), sonst `LengthNotPositive` bzw. `AngleNotPositive`. Das ist nur eine andere Bewegung M und gilt deshalb auch für Bodies und Ebenen.
- **Dimension increments** (gebaut für Parameter der Seed-Features): eine Liste aus Parameter eines Seed-Features (`FeatureParameter`: Länge, Winkel, Radius …, derselbe Bezeichner wie für die Maßmarken; jedes Feature gibt seine Zahl über `parameter_mut` heraus) und den Inkrementen δ₁, δ₂. Wert in Instanz (i, j): v + (i − 1) · δ₁ + (j − 1) · δ₂. Ein Wert, den das Feature nicht annimmt (z. B. Länge ≤ 0), scheitert als `FeatureError::Instance` mit dem Fehler des Features. Ein Feature, das kein Seed-Feature ist, ist `VariedNotSeed`; eine Zahl, die es so nicht hat, `NoSuchParameter`. Welche Zahlen ein Seed-Feature hat, mit Wert und Einheit, liefert der Kernel mit der Vorschau (`Feature::parameters`). Ebenso eine Dimension eines Sketches, den die Seed-Features verwenden (`VariedNumber::Dimension`, die Dimension über den Namen ihres Constraints): Die Instanz löst den Sketch mit dem neuen Wert neu (`Sketch::edit` mit `SetValue`; aus dem Modell abgeleitete Geometrie bleibt, wie sie abgeleitet wurde), bildet die Regionen neu und bewegt ihn dann. Ein Fehler beim Lösen scheitert als `FeatureError::Instance` mit dem Sketch.
- **Modified instances** (gebaut): je Index (i, j) überschriebene Werte der Zahlen (nur Features als Seed) und eine eigene Lage je Richtung bzw. Arm (Abstand oder Winkel vom Seed, für jede Art von Seed); ein überschriebener Wert ersetzt den aus den Inkrementen, eine eigene Lage die aus Abstand und Zuwachs (eine Stelle: `Vary::place`, auch für Vary sketch).

### 13. Richtung aus einer Dimension, Vary sketch

- **Dimension als Richtung** (gebaut, `AxisChoice::Dimension`, die Dimension über den Namen ihres Constraints): wo die Dimension im gelösten Sketch liegt (`Sketch::measure`), mit dem Frame des Sketches in den Raum getragen. Eine lineare Dimension gibt die Gerade von ihrem ersten Punkt zum zweiten (bei horizontal und vertikal entlang der Achse des Sketches, mit dem Vorzeichen von b − a; bei einem Abstand von einer Linie ist b der Fußpunkt); Reverse kehrt sie um. Eine Winkel-Dimension gibt die Gerade senkrecht zur Ebene des Sketches durch den Scheitel; Radius, Durchmesser und Bogenwinkel die Achse des Kreises, wie ein Kreis in Abschnitt 2. Das ergänzt die Tabelle aus Abschnitt 2 um Zeilen, die Regel bleibt. Ein Pattern hängt von den Sketches seiner Dimensionen ab (`Feature::named`).
- **Vary sketch** (gebaut, nur Linear Pattern, Features als Seed, Richtung eine Dimension eines Sketches, den die Seed-Features verwenden): Statt den Sketch der Dimension entlang dieser Richtung zu bewegen, löst die Instanz i ihn mit dem Wert v + Lage der Instanz (Abschnitt 12, `position`) neu; die Bewegung entlang dieser Richtung fällt für die Kopie weg. Was im Sketch an fester oder aus dem Modell abgeleiteter Geometrie hängt, passt sich an. Ohne Dimension als Richtung: `VarySketchWithoutDimension`. Ohne Vary sketch ist die Dimension nur eine Richtung.
- **UI:** Die Dimensionen der Sketches der Seed-Features liefert der Kernel mit der Vorschau (dieselbe Liste wie für Instances to Vary); die Seite bietet sie neben den Achsen der Welt an.

### 14. Reference Geometry

Konstruktionsebenen als Seed: Instanz I ist eine neue Konstruktionsebene `P · Copy(Ebene, I)` durch das Bild der Ebene, ihr Frame nach der Regel jeder Ebene (`ChosenPlane::free` aus Ursprung und Normale des Bilds, rechtshändig auch nach einer Spiegelung). Sketches auf der Ebene werden nicht mitgemustert. Mehrere Ebenen in einem Pattern sind erlaubt. Die Box des Seeds für zusammenfallende Instanzen und Marker ist die der Einheitsquadrate um die Ursprünge (Ursprung ± x ± y), damit gedrehte Ebenen mit gleichem Ursprung verschieden bleiben. Achsen kommen dazu, sobald es eine Reference Axis gibt.

### 15. Propagate visual properties

Option für alle Arten von Seeds, bei Pattern und Mirror. Ein Pattern oder Mirror mit der Option vermerkt sich im State (`State::propagates`).

- **Looks:** Eine Face `P · Copy(x, I)` ohne eigene Look und ohne Look ihres Features P bekommt die Look, die x nach derselben Reihenfolge hat: die Look der Face x selbst, sonst die des Features, das x erzeugt hat, sonst die, die x von seinem eigenen Original übernimmt. Die Regel sitzt in der Auflösung der Looks (`Appearance::resolve`), nicht in den Features. Reihenfolge damit: eigene Look, Look des Features, übernommene Look, Look der Part.
- **Cosmetic Threads:** Ein Thread hält fest, wie sein Feature die Faces benannt hat (`Creator`), nicht nur dessen Namen. Eine Hole, die als Seed-Feature neu regeneriert wird, hinterlässt mit der Option den Thread ihrer Kopie, ohne die Option keinen. Ein Thread auf einem kopierten Body wird mit der Option mitkopiert: derselbe Creator, um die Kopie erweitert (`Creator::copied`, er benennt die Faces so, wie die Kopie der Faces sie benennt), die Achsen bewegt.

### 16. Faces to Pattern

Faces als Seed: eine Menge von Faces, die zusammen mit der Face, in der sie sitzen, einen Boss oder eine Tasche begrenzen. Dafür fehlt eine Operation (eine Menge von Faces mit der Fläche der Host-Face zu einem Tool schließen). Das bekommt ein eigenes Dokument, bevor es gebaut wird.

### 17. Mirror mit denselben Seeds

Mirror ist ein Pattern mit genau einer Instanz, deren Bewegung die Spiegelung an der Ebene ist. Alles aus den Abschnitten 5, 8, 9, 15 und 16 gilt für Mirror unverändert, mit M = Spiegelung und der Instanz ohne Index (Namen `Mirror n · Copy(x)` wie heute). Merge solids ist die Operation der Kopien von Bodies (Abschnitt 5): Add mit den Bodies des Seeds als Scope.

**Eine Spiegelung kehrt die Orientierung um.** Ein Frame eines Sketches ist rechtshändig; das Bild eines Frames unter einer Spiegelung R ist es nicht. Regel: Der gespiegelte Sketch bekommt den rechtshändigen Frame (R x, R y, −R z). Seine Geometrie in der Ebene bleibt damit dieselbe (ein Punkt o + u x + v y geht auf R o + u R x + v R y), nur die Normale zeigt nach −R z statt R z. Deshalb kehrt die Instanz jede Angabe um, die ein Feature relativ zur Normalen des Sketches oder als Drehsinn macht. Was relativ zu einer Face (deren Normale die Spiegelung mitnimmt) oder als Betrag angegeben ist, bleibt:

| Feature | unter einer Spiegelung umgekehrt |
|---|---|
| Extrude | `flip` (Richtung zur Normalen des Sketches) |
| Revolve | `flip` (Drehsinn) |
| Sweep | Vorzeichen von `twist` |
| Hole | `flip` (Seite der Normalen, auf der gebohrt wird) |
| Loft, Planar Surface | nichts |
| Fillet, Chamfer, Delete Face, Offset Surface, Thicken, Extend Surface, Trim Surface, Knit, Boolean | nichts: ihre Angaben beziehen sich auf Faces und Edges oder sind Beträge |

Das ist eine Methode je Feature (`reflected`), die die Tabelle umsetzt; die Regeneration ruft sie für eine Instanz mit Orientierungsumkehr auf, für eine Starrbewegung nicht.

## Kosten

- **Bodies:** pro Instanz und Body eine Kopie, O(Objekte des Bodies), plus O(Faces der World) zum Finden. Bei k Bodies und N Instanzen O(k · N · Objekte). Die Bewegungen sind Daten (eine `Transform` pro Instanz), keine Allokation pro Objekt. Die Prüfung auf zusammenfallende Instanzen sortiert die Bilder des Mittelpunkts der Box nach x und vergleicht nur Instanzen, deren Mittelpunkte in x innerhalb der linearen Auflösung liegen: O(N log N) plus 8 Punkte je verglichenem Paar.
- **Features:** N-mal die Regeneration der Seed-Features, mit ihren Booleans. Der bewegte Sketch ist ein neuer Frame, keine Kopie der Geometrie.
- **Geometry pattern:** die Tools einmal, N Kopien und ein Boolean je Body der Scope mit allen N Tools.
- **Vary sketch, Dimension increments:** zusätzlich ein Lösen des Sketches je Instanz.

## Stufen

1. **Bodies** (gebaut): Abschnitte 1 bis 4, 6, 7; Protokoll, Datei, UI. Die Operation der Kopien (Abschnitt 5) gebaut für Pattern und Mirror, in Protokoll (`Seed::Bodies.operation`), Datei (`operation`; ältere Dateien mit `merge` werden als Add gelesen) und UI (Operation mit Scope bei den Seeds wie beim Extrude).
2. **Instances to Skip in der UI** (gebaut, Abschnitt 10): `PatternFeature::markers`, die Marker in der Antwort auf die Vorschau, Marker im Viewer, Liste auf der Seite.
3. **Features als Seed** für Pattern und Mirror (gebaut, Abschnitte 8 und 17): `Seed` und die Regeneration als Kopie in `pm-features` (`seed.rs`), die eine Stelle der Namen (`Creator`, `CopyOf`, `Name::substituted`), `Feature::reflect`, Fehler `InstanceFailed` als `FeatureError::Instance`, Protokoll (`Seed`), Datei, UI (Wahl Features/Körper, Features per Klick im Baum oder auf eine ihrer Faces: Der Kernel nennt in der Ansicht zu jeder Face ihr Feature, `Name::owning_feature`).
   **Geometry pattern** (Abschnitt 9) ist noch offen.
4. **Propagate visual properties** (gebaut, Abschnitt 15), für Pattern und Mirror; Kernel, Protokoll, Datei, UI (Checkbox bei den Seeds).
5. **Reference Geometry** (gebaut, Abschnitt 14): `Seed::Planes`, Protokoll, Datei, UI (Art „Ebenen“, Wahl in der Ansicht oder im Baum).
6. **Up to reference** (gebaut, Abschnitt 11): `UpTo` je lineare Richtung, Protokoll, Datei, UI.
7. **Instances to Vary** (Abschnitt 12): Spacing increment, Dimension increments (Parameter der Seed-Features und Dimensionen ihrer Sketches) und Modified instances (Werte und eigene Lagen) gebaut.
8. **Dimension als Richtung, Vary sketch** (gebaut, Abschnitt 13).
9. **Faces to Pattern** (Abschnitt 16), nach eigenem Dokument.

Jede Stufe hat Kernel, Protokoll, Datei und UI und hält main grün.

### Offene Punkte

- Ob sie in einem Pattern zusammen vorkommen dürfen, ist zu prüfen; bis dahin hat ein Pattern eine Art.

## Nicht in diesem Umbau

Eigene Features mit eigenem Dokument, die die Bewegungen anders bestimmen und alles andere (Seeds, Namen, Skip, Scheitern) von hier übernehmen: Sketch Patterns, Curve Driven, Sketch Driven, Table Driven, Fill und Variable Pattern. Eine Reference Axis als Feature (Abschnitt 14 und die Tabelle in Abschnitt 2 nehmen sie dann auf).
