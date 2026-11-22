# Konstruktionspunkt

Dieses Dokument legt fest, was das Feature Construction Point (`PointFeature`) macht: ein Punkt als eigenes Objekt mit Namen (ConstructionPoint 1), durch den Konstruktionsebenen gehen wie durch einen Vertex oder einen Punkt eines Sketches. Vorbild ist die Operation `cPoint` von CADFS ([library-goal.md](library-goal.md)); wie die Konstruktionsebene (`PlaneFeature`) ändert der Punkt die World nicht.

## Ziel

21 Teile der 10.000 scheitern zuerst an `Unsupported cPoint`. Ihre Programme schreiben `cPoint(context, id + "F4", {"entities" : qUnion([Q0]), "parameter" : 0.5})` mit einer Edge oder einer Entity eines Sketches als Q0 und verwenden den Punkt danach als `qCreatedBy(id + "F4", VERTEX)`: als einen der Punkte einer Ebene durch drei Punkte, einer Ebene parallel zu einer Ebene durch einen Punkt, einer Ebene senkrecht zu einer Linie durch einen Punkt, und als Punkt einer Verschiebung (`transformLine`).

## Prinzip

Ein Konstruktionspunkt ist ein Punkt der World mit dem Namen seines Features. Er steht im Zustand neben den Konstruktionsebenen (`State::points`, `Located::Point`, `EntityKind::Point`) und ist überall wählbar, wo ein Punkt gewählt wird (`PointChoice::KINDS`); was ihn auflöst, nimmt seine Lage über `State::point_of` wie die eines Vertex. Er hat keine Topologie, keine Box außer seinem Punkt und wird nicht verbraucht.

Wie er entsteht, sagt seine Definition (`PointDefinition`). Die Programme der Library verwenden genau eine:

| Definition | Eingaben | Punkt |
|---|---|---|
| `OnCurve` | Kurve (Edge oder Entity eines Sketches), Anteil s ∈ [0, 1] | der Punkt, bis zu dem die Bogenlänge der Kurve von ihrem Anfang s · L ist (L ihre ganze Länge) |

Der Anteil misst die Länge, nicht den Parameter der Kurve: Der Punkt bei 0.5 ist die Mitte der Kurve nach ihrer Länge, auf einer Linie und einem Kreisbogen dieselbe wie die nach dem Parameter, auf einer Ellipse, einem NURBS und einer Schnittkurve eine andere. CADFS wertet eine Edge an einem Parameter nach ihrer Bogenlänge aus; die Länge ist zudem die einzige Messung, die nicht von der Darstellung der Kurve abhängt (derselbe Bogen als NURBS hätte sonst eine andere Mitte). Alle 21 Programme verwenden 0.5 auf Linien, Kreisbögen und Schnittkurven; die gebauten Teile mit Schnittkurven (00808203, 00943231) stimmen mit der Referenz überein.

Der Anfang ist der Anfang der Edge in ihrer Richtung bzw. der Anfang der Entity. Bei 0.5 spielt die Richtung keine Rolle.

Die Umrechnung des Anteils in den Parameter ist eine Methode der Kurve, `Curve::at_length_share`: die Nullstelle von s(t) − Anteil · L mit der Geschwindigkeit |C′| als Ableitung (`Roots::find_in`), auf die lineare Auflösung der Länge genau. Linie und Kreis, deren Parameter proportional zur Bogenlänge ist, haben die geschlossene Form t0 + Anteil · (t1 − t0); sie ist der Spezialfall und wird gegen die Suche getestet.

## Fälle und Fehler

| Fall | Ergebnis |
|---|---|
| Anteil unter 0, über 1 oder keine Zahl | `ParameterError::ShareOutOfRange` |
| Referenz löst nicht auf oder ist keine Edge oder Entity | `FeatureError::Reference` |
| Entity ohne Kurve (Punkt eines Sketches) | `ParameterError::NoCurve` |
| Länge der Kurve konvergiert nicht | `ParameterError::LengthUnmeasured` |

## Protokoll, Datei, UI

- Protokoll: `FeatureSpec::Point { definition }`, `PointDefinition::OnCurve { curve, share }`; die Model View trägt die Punkte als `PointDisplay` (Name, Lage), immer vollständig wie die Ebenen.
- Datei: `FeatureFile::Point` mit `hidden`, `KindFile::Point` für Referenzen auf ihn.
- UI: das Feature Construction Point mit einer Auswahl der Kurve und dem Anteil; die Punkte werden in der 3D-Ansicht als Punkte gezeichnet und als `point` gewählt, wo ein Punkt gewählt wird; Ausblenden und Einblenden wie bei der Ebene.
- Translator: `cPoint` mit `entities` (eine Kurve) und `parameter`; jeder andere Schlüssel ist `Unsupported`. `qCreatedBy(id + "F4", VERTEX)` eines `cPoint` nennt den Punkt.

## Offene Punkte

- Weitere Definitionen (am Vertex, Mittelpunkt eines Kreises, Schnitt zweier Kurven, Projektion auf eine Face) entstehen, wenn ein Programm sie braucht.
- Ein Punkt als Quelle einer Ableitung in einen Sketch (Convert) und als Ziel eines `UpTo` eines Patterns ist nicht angebunden; beide nehmen heute Vertices und Punkte von Sketches.
- Nach dem Bau scheitern von den 21 Teilen 10 an anderen Gründen (siehe Verlauf).

## Verlauf

- 22.11.: 21 Teile `Unsupported cPoint` → 11 korrekt; die übrigen scheitern an anderen Stellen: Queries (`CAP_VERTEX`, `CAP_EDGE` eines Sweeps, eine Schnittkante aus mehreren Edges, eine Richtung aus mehreren Entities), `loft spine`, Extrude `EndPlaneNotAhead`, Fillet `NoCap`, Loft `Folds`, eine falsche Zahl von Bodies und ein Timeout.
