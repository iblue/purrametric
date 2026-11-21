# Linear Pattern und Circular Pattern

Dieses Dokument legt fest, wie Linear Pattern und Circular Pattern Kopien erzeugen: welche Instanzen es gibt, wo sie liegen, aus welchen Referenzen Richtung und Achse kommen, wie die Kopien heißen und woran ein Pattern scheitert. Wie der Code dokumentiert wird, steht in [doku-schreiben.md](doku-schreiben.md).

## Ziel

Ein Teil kann Bodies und, in einer zweiten Stufe, Features entlang einer oder zweier Richtungen (Linear Pattern) oder um eine Achse (Circular Pattern) vervielfältigen, mit denselben Eingaben: Richtung bzw. Achse mit Reverse, Abstand bzw. Winkel, Anzahl der Instanzen einschließlich des Seeds, eine zweite Richtung, Instances to Skip.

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

Die Hilfe sagt nur „Sets Angle to 360°“.

### 4. Instanzen, die nichts sind

- **Instances to Skip:** eine Liste von Indizes (i, j). Eine übersprungene Instanz wird nicht erzeugt. Ein Index außerhalb der Menge der Instanzen wird ignoriert und bleibt gespeichert, damit er wieder wirkt, wenn die Anzahl wächst. Der Seed (1, 1) kann nicht übersprungen werden (`SkipSeed`).
- **Zusammenfallende Instanzen:** Zwei Instanzen mit derselben Bewegung wären zwei identische Kopien. Zwei Instanzen fallen zusammen, wenn ihre Bewegungen jede Ecke der Box des Seeds auf denselben Punkt innerhalb der linearen Auflösung bringen. Das ist eine Regel für beide Patterns: beim Circular Pattern z. B. Instance spacing 90° mit n = 5 oder zwei Arme, die sich nach einer halben Umdrehung treffen, beim Linear Pattern ein Abstand unter der linearen Auflösung. Das Pattern scheitert dann (`InstancesCoincide` mit den beiden Indizes, der kleinere zuerst), statt doppelte Bodies zu erzeugen. Übersprungene Instanzen zählen dabei nicht.

### 5. Was gemustert wird

| Stufe | Seed | Kopie einer Instanz | Ergebnis |
|---|---|---|---|
| 1 | Bodies (Solids und Sheets) | Kopie jedes Bodies unter M | jede Kopie ein eigener Body, nie vereinigt |
| 2 | Features, die ein Tool aus einem Sketch bauen: Extrude, Revolve, Sweep, Loft, Hole | das Feature an der bewegten Stelle neu regeneriert | dieselbe `ToolOperation` wie der Seed (Add, Remove, Intersect, NewBody) |

**Stufe 2, Prinzip:** Eine Instanz eines Features ist dasselbe Feature mit bewegter Lage. Was die Form des Tools bestimmt, wird bewegt: der Sketch des Profils, des Pfads oder der Punkte, und damit Achse und Richtung, die aus ihm kommen. Was bestimmt, wo das Tool endet oder worauf es wirkt, wird nicht bewegt und für jede Instanz neu gelöst: Ende an einer Face, einem Vertex oder einem Body, Through All, das Scope. Technisch bekommt das Bauen des Tools eine Lage (eine Starrbewegung, sonst die Identität), die an der einen Stelle wirkt, an der ein Feature seinen Sketch in den Raum trägt. Fillet, Chamfer und die Features der Surfaces sind in Stufe 2 nicht musterbar (`NotPatternable`). Stufe 2 wird erst gebaut, wenn dieser Abschnitt im Detail (Tabelle je Feature: was bewegt wird, was nicht) abgenommen ist.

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
| `InstancesCoincide` | zwei Instanzen fallen zusammen (Abschnitt 4) |
| `SkipSeed` | der Seed steht in Instances to Skip |

Ein Pattern, das nach dem Überspringen keine Kopie erzeugt, ist kein Fehler: Es lässt das Teil, wie es ist, wie n = 1.

## Kosten

Pro Instanz und Body eine Kopie, O(Objekte des Bodies), plus O(Faces der World) zum Finden. Bei k Bodies und N Instanzen O(k · N · Objekte). Die Bewegungen sind Daten (eine `Transform` pro Instanz), keine Allokation pro Objekt. Die Prüfung auf zusammenfallende Instanzen sortiert die Bilder des Mittelpunkts der Box nach x und vergleicht nur Instanzen, deren Mittelpunkte in x innerhalb der linearen Auflösung liegen: O(N log N) plus 8 Punkte je verglichenem Paar.

## Stufen

1. **Bodies** (gebaut): Linear Pattern und Circular Pattern im Kernel (`PatternFeature` in `pm-features`, ein Feature mit dem Layout als Enum, die Tokens `LinearPattern` und `CircularPattern` je nach Layout), Abschnitte 1 bis 4, 6, 7; die Kopierfunktion von Mirror (`copies::image`) um die Instanz erweitert; Protokoll (`FeatureSpec::LinearPattern`, `FeatureSpec::CircularPattern`), Datei, UI (Commands, Seiten, Icons, Texte).
2. **Features:** Abschnitt 5, Stufe 2, nach Abnahme der Tabelle je Feature.

### Offene Punkte

- **Instances to Skip in der UI:** Der Kernel, das Protokoll und die Datei kennen die Liste; die Seiten zeigen sie noch nicht.

## Nicht in diesem Umbau

Up to reference (Abstand oder Anzahl aus einer Referenzgeometrie), Instances to Vary und Vary sketch, Faces to Pattern, Reference Geometry to Pattern, Geometry pattern als Option, Propagate visual properties, Feature Scope; Sketch Patterns; Curve/Sketch/Table Driven, Fill und Variable Pattern.
