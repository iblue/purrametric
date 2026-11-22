# Transform: Bodies verschieben, kopieren und skalieren

Dieses Dokument legt fest, wie das Feature Transform Bodies bewegt: welche Bewegungen es gibt, woraus sie sich bestimmen, was mit den Namen eines verschobenen und eines kopierten Bodies geschieht, was mit dem Body mitgeht und woran das Feature scheitert. Wie der Code dokumentiert wird, steht in [doku-schreiben.md](doku-schreiben.md).

## Ziel

Ein Teil kann Bodies (Solids und Sheets) verschieben, drehen und gleichmäßig skalieren, an ihrem Platz oder als Kopie. Die Programme der Library schreiben das als `transform` mit `transformType` und `makeCopy`; 101 Teile scheitern zuerst daran, 189 verwenden es.

Vorhanden ist, was eine Kopie unter einer Bewegung braucht: Mirror und Pattern kopieren Bodies (`World::copy_body`), bewegen sie (`World::transform_body`) und benennen sie nach ihren Originalen (`copies::image`, `CopyOf`). Transform verwendet dieselben Funktionen, nicht eine zweite Fassung.

## Prinzip

### 1. Eine Transformation ist eine Ähnlichkeitsabbildung

Ein Transform-Feature bestimmt genau eine Abbildung T: eine Translation, eine Rotation oder eine gleichmäßige Skalierung. T wirkt auf jeden gewählten Body gleich. Was die Bodies sind, ändert sich nicht: Ein Solid bleibt ein Solid, ein Sheet ein Sheet; Faces, Edges und Vertices behalten ihre Topologie, nur ihre Geometrie wird durch ihr Bild unter T ersetzt.

| Bewegung | Eingaben | T |
|---|---|---|
| Translate | Vektor v (mm, Weltkoordinaten) | p ↦ p + v |
| Along | Richtung d (`AxisChoice`), Abstand s ≥ 0, Reverse | p ↦ p ± s · d |
| Between | Punkt a, Punkt b (`PointChoice`) | p ↦ p + (b − a) |
| Rotate | Achse (`AxisChoice`, muss eine Gerade geben), Winkel θ, Reverse | Rotation um die Achse um ±θ, rechtshändig um ihre Richtung |
| Scale | Zentrum c (`PointChoice`), Faktor k > 0 | p ↦ c + k · (p − c) |

Richtung und Achse folgen der einen Regel von `AxisChoice` ([pattern.md](pattern.md), Abschnitt 2): Eine gerade Edge oder Line gibt ihre Gerade, ein Kreis seine Achse, eine Rotationsfläche ihre Achse, eine planare Face oder Konstruktionsebene ihre Normale. Along nimmt die Richtung von beidem, Rotate braucht eine Gerade. Reverse kehrt die Richtung bzw. den Drehsinn um. Der Winkel hat ein Vorzeichen; ein negativer Winkel dreht in die andere Richtung, 0 ist erlaubt. Der Vektor darf null sein: Das ist eine Kopie an Ort und Stelle (`TransformType.COPY`) oder eine Bewegung, die nichts ändert.

Eine Base Plane ist als Richtung nicht wählbar, wie beim Pattern: Ihre Normale ist eine Base Axis (Top Z, Front −Y, Right X), `BasePlane::normal_axis` gibt sie mit ihrem Vorzeichen.

Die Rotation und die Translation sind Starrbewegungen; die Skalierung ist eine Ähnlichkeit, die Längen um k ändert. Beides ist dieselbe Regel (T wirkt auf die Geometrie); die Skalierung verlangt aber, dass jede Kurve und jede Fläche ein Bild unter einer Ähnlichkeit hat, deren Parameter sich dabei linear ändern kann (Abschnitt 6).

### 2. Verschieben oder Kopieren

Ein Flag `copy` entscheidet, was aus dem Bild wird:

- **Verschieben** (`copy` aus): Der Body selbst wird durch sein Bild ersetzt. Er behält seine ID, seinen Platz in der Reihenfolge der Bodies und jeden Namen: den des Bodies, jeder Face, Edge und jedes Vertex. Spätere Referenzen auf ihn und seine Objekte bleiben gültig und finden ihn an seinem neuen Ort.
- **Kopieren** (`copy` an): Das Original bleibt, wie es ist. Das Bild ist ein neuer Body hinter den vorhandenen, in der Reihenfolge der Namen der Originale, benannt wie die Kopie eines Mirror (`copies::image`): der Body und jede Face `Transform n · Copy(x)` mit dem Namen x des Originals, ein vorgeschriebener Name einer Edge oder eines Vertex ebenso, jeder andere am Ende des Features aus den Namen der Faces um ihn. Ein Transform macht eine Kopie je Body, wie ein Mirror; ihr Name hat keine Instanz.

Ein Bild wird nicht mit anderen Bodies vereinigt, auch nicht, wenn es sie berührt oder durchdringt: Transform ist keine Boolean-Operation. Zwei Bodies, die sich danach durchdringen, bleiben zwei Bodies.

### 3. Was mitgeht und was stehen bleibt

Was zu einem Body gehört, geht mit ihm; was nicht zu ihm gehört, bleibt.

| Objekt | Verschieben | Kopieren |
|---|---|---|
| Geometrie der Faces, Edges, Vertices | Bild unter T | Kopie mit dem Bild unter T |
| Namen | bleiben | `Copy` des Originals (Abschnitt 2) |
| Looks (Appearance nach Namen) | bleiben, die Namen bleiben | die Kopie nimmt die Looks ihres Originals (`State::propagate`) |
| Kosmetische Gewinde | die Platzierung jedes Lochs, dessen Faces auf einem verschobenen Body liegen, wird mit T bewegt | jedes Gewinde mit einer Face auf einem kopierten Body wird für die Kopie kopiert (`copy_threads`, wie Mirror und Pattern mit Propagate) |
| Sketches, Konstruktionsebenen | bleiben | bleiben |
| andere Bodies | bleiben | bleiben |

Die Kopie übernimmt alles, was ihr Original trägt, ohne Option: Ein kopierter Body ist dasselbe Teil an einem anderen Ort. Das ist der Unterschied zu Mirror und Pattern, die dafür Propagate visual properties haben.

Ein Loch, das ein Hole-Feature durch mehrere Bodies gebohrt hat, hat eine Platzierung mit Faces auf jedem dieser Bodies. Wird nur ein Teil davon verschoben, kann das Gewinde nur an einer Achse liegen: Es bleibt, wo die Faces stehen bleiben. Ein Gewinde hat eine Achse je Loch; das ist eine Grenze des Modells der Gewinde, keine Regel des Transforms.

### 4. Reihenfolge der Auflösung

Alle Referenzen werden im Zustand vor dem Feature aufgelöst: die Bodies, die Richtung, die Achse, die Punkte. Liegt eine Achse auf einer Edge des Bodies, der sich bewegt, gilt die Edge an ihrem Ort vor der Bewegung. Dann wird T einmal bestimmt und auf jeden Body angewendet.

### 5. Als Seed-Feature eines Patterns oder Mirrors

Ein Transform von Bodies, die ein Seed-Feature erzeugt hat, ist selbst ein mögliches Seed-Feature (Regel 2 von `seed.rs`: Es referenziert ein Objekt eines früheren Seed-Features). In der Kopie gilt Regel 3: Richtung, Achse und Punkte werden neu aufgelöst, eine Referenz auf ein Objekt eines Seed-Features nennt dessen Kopie; ein Vektor und ein Faktor sind Zahlen und bleiben. Unter einer Spiegelung kehrt sich der Drehsinn einer Rotation um (`Feature::reflect`), wie bei Revolve; der Spiegel nimmt die Achse mit, aber nicht ihren Drehsinn.

### 6. Skalieren

Eine Kurve und eine Fläche behalten unter einer Starrbewegung ihre Parametrisierung (`CurveEval::transformed`, `SurfaceEval::transformed`). Unter einer Skalierung um k bleibt der Typ jeder analytischen Geometrie erhalten (ein Kreis bleibt ein Kreis), aber ein Parameter, der eine Länge ist (Bogenlänge einer Linie, u und v einer Ebene, die Höhe eines Zylinders oder Kegels, die Länge einer Extrusion), wird mit k multipliziert; ein Winkel oder ein freier Parameter (NURBS) bleibt. Für die Topologie heißt das: Die Bereiche der Edges werden mit dem Faktor ihrer Kurve abgebildet, die PCurves mit den Faktoren ihrer Fläche, die Toleranzen mit k. Das ist eine Regel für alle Typen; sie ist nicht Teil des ersten Schritts (offene Punkte).

## Fälle und Fehler

| Fall | Ergebnis |
|---|---|
| Body-Referenz löst nicht auf | `FeatureError::Reference` |
| keine Bodies | `ParameterError::TooFewBodies` |
| derselbe Body mehrfach gewählt | einmal bewegt bzw. kopiert (`resolve_bodies`) |
| Along: das Objekt gibt keine Richtung | `ParameterError::NoDirection` |
| Rotate: das Objekt gibt keine Gerade (planare Face, Ebene, nichts) | `ParameterError::NoAxisLine` |
| Along: Abstand unter 0 oder keine Zahl | `ParameterError::DistanceNegative` |
| Translate, Rotate: eine Komponente des Vektors oder der Winkel ist keine endliche Zahl | `ParameterError::MotionUndetermined` |
| Between: a = b | Translation um 0 |
| Vektor 0, Winkel 0 | T ist die Identität; verschoben ändert sich nichts, kopiert entsteht eine Kopie am Ort des Originals |
| Kopie berührt oder durchdringt einen Body | zwei Bodies, kein Fehler |
| Kopie eines Sheets | ein Sheet |
| Edge unter der Mindestgröße | kann nicht entstehen: Starrbewegungen erhalten Längen |

## Übersetzung der Programme

`transform(context, id, {…})` wird ein Transform-Feature; der Translator steht in `translator/transform.rs`.

| `transformType` | Parameter | Bewegung |
|---|---|---|
| `TRANSLATION_3D` | `dx`, `dy`, `dz` | Translate (dx, dy, dz) |
| `TRANSLATION_DISTANCE` | `transformDirection`, `distance`, `oppositeDirection` | Along; eine Base Plane gibt ihre Normale als Base Axis |
| `TRANSLATION_ENTITY` | `transformLine` (eine Line eines Sketches oder zwei Punkte), `oppositeDirectionEntity` | Between: vom Anfang zum Ende der Line bzw. vom ersten zum zweiten Punkt; Reverse vertauscht die Punkte |
| `ROTATION` | `transformAxis`, `angle`, `oppositeDirection` | Rotate |
| `SCALE_UNIFORMLY` | `scale`, `scalePoint` | Scale (offen) |
| `COPY` | – | Translate um 0, kopiert |

**Richtung einer Edge.** Eine Achse oder Richtung aus einer Line oder Edge hat im Programm die Richtung, die CADFS der Kurve gibt, und die ist nicht immer die des Kernels. Es gilt dieselbe Regel wie für die Imprints (`Builder::swept_reversal`): Eine Schiene zwischen zwei Seiten desselben Sweeps (die gerade Edge einer Extrusion, die ein Vertex des Profils überstreicht) läuft dort gegen die Bewegung, im Kernel mit ihr; eine Cap-Edge hat die Richtung ihrer Entity; eine Line eines Sketches läuft vom Anfang zum Ende, in beiden Systemen. Wo die Richtungen auseinandergehen, kehrt der Translator Reverse um. Die Regel gilt für Rotate und Along des Transforms und für die Achse des Circular Pattern gleich (`Builder::axis_object`). Gemessen: Die Teile 00459903 (Rotation um eine Schiene) und 00877838 (Translation entlang einer Schiene) bauen erst mit ihr wie CADFS.

`makeCopy` true kopiert, sonst wird verschoben; `COPY` kopiert immer. Spätere Queries nennen eine Kopie wie die eines Mirror: `makeQuery(id + "F8.opPattern", "COPY", …, {"derivedFrom": q, "instanceName": "1"})` ist die Kopie des Bodies, der Face oder der Edge, die q nennt, durch die Kopie des Transforms gesehen (`Builder::copy_query`). Ein verschobener Body behält seine Namen; die Queries seiner Objekte ändern sich nicht.

## Offene Punkte

1. **Skalieren** (Abschnitt 6): ein Bild unter einer Ähnlichkeit für jede Kurve und Fläche mit der linearen Abbildung ihrer Parameter, `World::transform_body` für Ähnlichkeiten, dann Scale im Feature, im Protokoll, in der Datei, in der UI und im Translator. 14 der 101 Programme skalieren.
2. **Achse einer Seitenfläche:** Die Achse eines Zylinders, den eine Extrusion aus einem Kreis macht, ist im Kernel die Normale des Kreises, unabhängig von der Richtung der Extrusion. in CADFS lief sie im einzigen beobachteten Fall (00873734, Extrusion gegen die Normale des Sketches, Rotation um 5°) entgegengesetzt, also mit der Extrusion. Ein Fall trägt keine Regel; ob die Achse dort der Bewegung folgt oder immer gegen den Kernel läuft, entscheidet erst ein zweiter Fall mit einer Extrusion entlang der Normalen.
