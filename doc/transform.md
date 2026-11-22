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

**Regel.** T ist eine Ähnlichkeit p ↦ s · Q p + b mit dem Faktor s > 0 und Q orthogonal (`Transform`). Das Bild jeder Kurve und jeder Fläche unter T hat denselben Typ; jede Länge ihrer Definition (Radius, Halbachse, Lage) wird mit s multipliziert, jeder Winkel bleibt, jede Richtung wird mit Q gedreht. Jeder Parameter, der eine Länge misst, wird mit s multipliziert, jeder andere (ein Winkel, ein freier Parameter) bleibt: Das Bild C′ einer Kurve erfüllt C′(k · t) = T(C(t)), das Bild S′ einer Fläche S′(k_u · u, k_v · v) = T(S(u, v)), mit den Parameterfaktoren k ∈ {1, s}, die der Typ festlegt (`CurveEval::parameter_is_length`, `SurfaceEval::parameters_are_lengths`). Eine Starrbewegung ist der Fall s = 1: alle Faktoren 1, die Parametrisierung bleibt, wie bisher.

| Typ | Parameter | Faktor | Bild |
|---|---|---|---|
| Line | Bogenlänge t | s | Ursprung T, Richtung Q |
| Circle | Winkel | 1 | Frame T, Radius · s |
| Ellipse | Winkel | 1 | Frame T, Halbachsen · s |
| NURBS-Kurve | frei | 1 | Kontrollpunkte T, Knoten und Gewichte bleiben |
| Kurve auf einer Fläche (`SurfaceCurve`) | der ihrer PCurve | 1 | Fläche T, PCurve mit den Faktoren der Fläche abgebildet (s. u.) |
| Plane | u, v Längen | (s, s) | Frame T |
| Cylinder | u Winkel, v Länge längs der Achse | (1, s) | Frame T, Radius · s |
| Cone | u Winkel, v Länge längs der Mantellinie | (1, s) | Frame T, Radius · s, halber Öffnungswinkel bleibt |
| Sphere | Winkel | (1, 1) | Frame T, Radius · s |
| Torus | Winkel | (1, 1) | Frame T, beide Radien · s |
| NURBS-Fläche | frei | (1, 1) | Kontrollpunkte T |
| Extrusion | u der des Profils, v Länge | (k des Profils, s) | Profil T, Richtung Q |
| Sweep | u der des Profils, v der der Spine | (k des Profils, k der Spine) | Profil und Spine T, Binormale Q, Parameter `at` · k der Spine, Twist-Rate / s (Radiant pro Länge), ganze Windungen bleiben |
| Loft | u ∈ [0, 1], v die Knoten | (1, 1) | jede Section T, ihre Abbildung u ↦ t der Kurve mit dem Faktor ihrer Kurve |
| Guided Loft | wie Loft | (1, 1) | Loft wie oben, jede Führung T mit ihrer Kette (s. u.), Zentren und Kept-Punkte T, Normalen Q |
| Blend | u der Parameter der Edge der Definition, v Winkel bzw. Sehne | (1, 1) | unter einer Starrbewegung die Placement gefolgt von T; unter einer Skalierung noch keines (s. u.) |

Eine Kette (`CurveChain`) hat als Parameter die Bogenlänge ab der ersten Fuge (Abschnitt im Modul): Faktor s, außer bei einem einzigen Stück, das den Parameter seiner Kurve behält (dessen Faktor).

Ein Blend liegt mit seiner Placement im Raum; Fit, Stützflächen und Edge bleiben im Raum der Definition. Das Bild unter einer Skalierung wäre die Placement gefolgt von T, wenn der Blend alles, was er im Raum der Definition misst und als Länge der World ausgibt (der Radius seiner Röhre, die Abstände der Suche nach dem nächsten Punkt und nach dem Fuß auf den Zentren, die Schranken seiner Ableitungen), mit dem Faktor der Placement multipliziert und jede Toleranz der World, gegen die er dort prüft, durch ihn teilt. Das betrifft `tube.rs`, `nearest.rs`, `spine.rs` und die Schranken in `blend_surface.rs` und ist nicht gebaut: `SurfaceEval::similar` eines Blends ist unter einer Skalierung leer, und der Transform scheitert sauber mit `Operation.Image.Surface` an der Face (offener Punkt 1).

**Topologie** (`World::transform_body`, die eine Stelle, die Bodies bewegt):

- Vertex: Punkt T, Toleranz · s.
- Edge: Kurve wie oben, Bereich [k · t0, k · t1] mit dem Faktor k ihrer Kurve, Toleranz · s.
- Lane: Ihre PCurve p (Parameter der Edge, Werte in (u, v) der Face) wird q(t′) = D · p(t′ / k) mit k dem Faktor der Edge und D = diag(k_u, k_v) dem der Fläche (`PCurve::mapped`). Line2 und NURBS2 bilden jedes D und k ab. Circle2, Ellipse2 und Sinusoid2 haben einen Winkel als Parameter; sie liegen nur auf Edges mit Winkelparameter (k = 1). Circle2 und Ellipse2 bilden ein D mit k_u = k_v ab; ein D mit k_u ≠ k_v macht aus ihnen eine Ellipse mit schiefen Halbmessern, die kein Typ der PCurves darstellt: Das ist ein sauberes Scheitern (`TransformError::PCurveUnmapped`), kein Fall, der im Modell vorkommt, solange solche PCurves nur auf Flächen mit gleichen Faktoren liegen (Plane, Sphere, Torus, NURBS, Blend).
- Face: Fläche wie oben; der Querschnitt eines Blends (`BlendSection`) hat Längen als Verläufe (Radius, Offsets): mit s multipliziert, die Anteile der Bogenlänge bleiben; ein Spiegel tauscht zusätzlich die Offsets eines Chamfers wie bisher.

Eine Starrbewegung ist der Spezialfall s = 1 jeder Zeile; die Tests prüfen das Bild jedes Typs unter einer Ähnlichkeit gegen T(C(t)) bzw. T(S(u, v)) und die Starrbewegung als Fall davon.

**Skalierte Kleinheit.** Eine Skalierung mit s < 1 kann eine Edge unter die Mindestgröße bringen oder Faces näher als die Auflösung rücken; das prüft der Kernel nach dem Feature wie nach jedem anderen (`CheckError::EdgeTooShort`). Dieselbe Geometrie wäre mit Maßen des Ergebnisses ebenso zu klein.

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
| Edge unter der Mindestgröße | Starrbewegungen erhalten Längen; eine Skalierung mit s < 1 kann sie erzeugen, der Check nach dem Feature meldet sie (`CheckError::EdgeTooShort`) |
| Scale: Faktor ≤ 0 oder keine endliche Zahl | `ParameterError::ScaleNotPositive` |
| Scale: eine Fläche (Blend), eine Kurve oder eine PCurve hat kein Bild, oder eine Toleranz wächst über die Grenze (Abschnitt 6) | `OperationError::Image` (`Operation.Image.Surface`, `.Curve`, `.Tolerance`) mit dem Objekt |

## Übersetzung der Programme

`transform(context, id, {…})` wird ein Transform-Feature; der Translator steht in `translator/transform.rs`.

| `transformType` | Parameter | Bewegung |
|---|---|---|
| `TRANSLATION_3D` | `dx`, `dy`, `dz` | Translate (dx, dy, dz) |
| `TRANSLATION_DISTANCE` | `transformDirection`, `distance`, `oppositeDirection` | Along; eine Base Plane gibt ihre Normale als Base Axis |
| `TRANSLATION_ENTITY` | `transformLine` (eine Line eines Sketches oder zwei Punkte), `oppositeDirectionEntity` | Between: vom Anfang zum Ende der Line bzw. vom ersten zum zweiten Punkt; Reverse vertauscht die Punkte |
| `ROTATION` | `transformAxis`, `angle`, `oppositeDirection` | Rotate |
| `SCALE_UNIFORMLY` | `scale`, `scalePoint` | Scale um den Punkt mit dem Faktor |
| `COPY` | – | Translate um 0, kopiert |

**Richtung einer Edge.** Eine Achse oder Richtung aus einer Line oder Edge hat im Programm die Richtung, die CADFS der Kurve gibt, und die ist nicht immer die des Kernels. Es gilt dieselbe Regel wie für die Imprints (`Builder::swept_reversal`): Eine Schiene zwischen zwei Seiten desselben Sweeps (die gerade Edge einer Extrusion, die ein Vertex des Profils überstreicht) läuft dort gegen die Bewegung, im Kernel mit ihr; eine Cap-Edge hat die Richtung ihrer Entity; eine Line eines Sketches läuft vom Anfang zum Ende, in beiden Systemen. Wo die Richtungen auseinandergehen, kehrt der Translator Reverse um. Die Regel gilt für Rotate und Along des Transforms und für die Achse des Circular Pattern gleich (`Builder::axis_object`). Gemessen: Die Teile 00459903 (Rotation um eine Schiene) und 00877838 (Translation entlang einer Schiene) bauen erst mit ihr wie CADFS.

`makeCopy` true kopiert, sonst wird verschoben; `COPY` kopiert immer. Spätere Queries nennen eine Kopie wie die eines Mirror: `makeQuery(id + "F8.opPattern", "COPY", …, {"derivedFrom": q, "instanceName": "1"})` ist die Kopie des Bodies, der Face oder der Edge, die q nennt, durch die Kopie des Transforms gesehen (`Builder::copy_query`). Ein verschobener Body behält seine Namen; die Queries seiner Objekte ändern sich nicht.

## Offene Punkte

1. **Skalieren eines Blends:** die Messungen des Blends im Raum der Definition mit dem Faktor seiner Placement (Abschnitt 6). Von den 20 Teilen der Library scheitert eines daran (00788829). Kosten: jede öffentliche Funktion von `tube.rs`, `nearest.rs` und `spine.rs` und die Schranken von `blend_surface.rs` prüfen und mit dem Faktor versehen, mit Tests unter einer skalierten Placement gegen die unskalierte.
2. **Gewinde unter einer Skalierung:** Die Platzierung eines kosmetischen Gewindes folgt T, seine Daten (Nenndurchmesser, Steigung, Tiefe) bleiben; ein skaliertes Loch trägt dann ein Gewinde, das nicht mehr passt. Ob es fällt, mitskaliert oder bleibt, ist eine Entscheidung über Daten der Fertigung, keine der Geometrie.
3. **Achse einer Seitenfläche:** Die Achse eines Zylinders, den eine Extrusion aus einem Kreis macht, ist im Kernel die Normale des Kreises, unabhängig von der Richtung der Extrusion. in CADFS lief sie im einzigen beobachteten Fall (00873734, Extrusion gegen die Normale des Sketches, Rotation um 5°) entgegengesetzt, also mit der Extrusion. Ein Fall trägt keine Regel; ob die Achse dort der Bewegung folgt oder immer gegen den Kernel läuft, entscheidet erst ein zweiter Fall mit einer Extrusion entlang der Normalen.

## Verlauf

- 22.11.: Skalieren gebaut (Abschnitt 6) für alle Typen außer dem Blend. Von den 20 Teilen `Unsupported transform transformType SCALE_UNIFORMLY` sind 16 korrekt; 00788829 scheitert am Blend (`Operation.Image.Surface`), 00141417 an einer Imprint-Query, 00162784 an der Referenz, 00617065 an einer Query `SWEPT_BODY`. 395 korrekte Teile (300 zufällig, alle 96 mit `transform`) und 200 der Originalmodelle: keine Regression.
