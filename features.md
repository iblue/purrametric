# Features

Ein Feature übersetzt seine Parameter in Aufrufe von [Operationen](operationen.md). Es löst dafür Referenzen auf das Modell auf und vergibt die Namen der neuen Objekte. Bauteil, Feature-Historie, Regenerierung, Referenzen und Namen stehen in [Historie und Topological Naming](naming.md). Zur Einordnung in die Schichten siehe [Schichtenmodell](schichtenmodell.md#features).

Bisher beschrieben ist das Feature Extrude.

## Extrude

Extrudiert gewählte Regions eines ebenen Sketches senkrecht zu seiner Ebene. Das Ergebnis sind neue Bodies, einer pro Profil.

```
class ExtrudeFeature implements Feature
  Name name                    # z. B. Extrude 1
  bool suppressed
  Reference regions[]          # Regions eines ebenen Sketches, je mit Need Many aufgelöst
  ExtrudeExtent extent
  bool flip                    # Richtung umkehren: entgegen der Normale des Sketches statt in ihrer Richtung

  def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
    # Siehe Ablauf
  end
end

enum ExtrudeExtent
  OneSide(EndCondition end)                       # Vom Sketch in Richtung der Normale (bzw. dagegen mit flip)
  TwoSides(EndCondition first, EndCondition second)   # first in Richtung, second in die Gegenrichtung
  Symmetric(f64 length)                           # Gesamtlänge, je die Hälfte auf beiden Seiten des Sketches
end

enum EndCondition
  Blind(f64 length)            # Abstand vom Sketch, größer als 0
  UpToVertex(Reference vertex) # Bis zur Ebene durch den Vertex parallel zum Sketch, aufgelöst mit Need One
end
```

Längen sind fertige Zahlen. Ausdrücke mit Variablen des Bauteils wertet die Anwendung aus, bevor sie das Feature regeneriert, wie beim [Sketch](sketch.md#aufbau).

### Ablauf

1. **Regions auflösen:** Jede Referenz in `regions` wird mit `Many` aufgelöst. Alle Treffer müssen Regions desselben ebenen Sketches sein, sonst schlägt das Feature mit `Parameter(RegionsFromDifferentSketches)` fehl.
2. **Profile bilden:** Benachbarte Regions werden zu einem Profil zusammengefasst, ihr gemeinsamer Rand fällt weg. Jedes Profil ist eine Menge von Loops aus Stücken von Entities mit ihren Ecken, in Koordinaten des Sketches. Das liefert `Sketch.profiles` (siehe [Profile für Features](sketch.md#profile-fur-features)).
3. **Richtung:** `n` ist die z-Achse des Sketches, mit `flip` umgekehrt.
4. **Längen:** Aus `extent` werden die Abstände `a` und `b` des Anfangs und des Endes entlang `n` berechnet, mit `a < b`:

   | `extent` | `a` | `b` |
   |---|---|---|
   | `OneSide(end)` | 0 | L(end) |
   | `TwoSides(first, second)` | −L(second) | L(first) |
   | `Symmetric(length)` | −length / 2 | length / 2 |

   L(`Blind(length)`) ist `length`. L(`UpToVertex(vertex)`) ist der Abstand des Points des Vertex von der Ebene des Sketches, gemessen in der Richtung, in die die Seite zeigt. Ist er nicht positiv, liegt der Vertex auf der falschen Seite, und das Feature schlägt mit `Parameter(EndOnWrongSide)` fehl. `Blind(length)` und `Symmetric(length)` mit `length` ≤ 0 schlagen mit `Parameter(LengthNotPositive)` fehl.
5. **Pro Profil:**
   1. Die Curves und Ecken der `SketchLoop`s werden mit dem Koordinatensystem des Sketches in den Raum gebracht und um `a · n` verschoben. Daraus werden `ProfileLoop`s, Segment für Segment, mit dem Namen der Entity an jedem.
   2. `sheet = ctx.state.world.planar_sheet!(plane, loops, ctx.created(Start, regions), ctx.created(Body, []))`. `plane` ist die Ebene des Sketches, um `a · n` verschoben. `regions` sind die Namen der Regions des Profils.
   3. `body = ctx.state.world.extrude!(sheet, (b − a) · n, ctx.created(Body, []), name)` mit dem Callback `name` (siehe unten).
   4. `ctx.state.world.remove_body!(sheet)`: Das Sheet war ein Zwischenergebnis. `body` steht in der World des Zustands.
6. **Benennen:** `ctx.finish!` (siehe [Benennen am Ende eines Features](naming.md#benennen-am-ende-eines-features)). Die neuen Bodies heißen `created(Body, [])` und werden bei mehreren Profilen unterschieden. Gleichnamige Seitenflächen, z. B. aus zwei Stücken derselben Entity, werden als Twins unterschieden.

Schlägt eine Operation fehl, schlägt das Feature mit `FeatureError.Operation` fehl und übersetzt die IDs des Fehlers in Namen (siehe [Was zurückkommt](fehler.md#was-zuruckkommt)). `NotPlanarSheet`, `GapAtCorner` und `Unnamed` kann ein gültiges Feature nicht auslösen; kommen sie trotzdem, sind sie Bugs (`ImpossibleFailure`).

Der Callback für die Namen, für ein Profil mit den Regions `regions`:

```
|cell| match cell
  Side(e)          -> Some(ctx.created(Side, [ctx.state.world.edge(e).name]))   # Name der Entity, siehe planar_sheet!
  Cap(_, Start)    -> Some(ctx.created(Start, regions))
  Cap(_, End)      -> Some(ctx.created(End, regions))
  Rail(_)          -> None
  EdgeCopy(_, _)   -> None
  VertexCopy(_, _) -> None
end
```

Edges und Vertices bleiben implizit und heißen am Ende des Features nach ihren Faces (siehe [Namen an den Objekten](naming.md#namen-an-den-objekten)).

### Beispiel: Quader

Sketch 1 enthält ein Rechteck aus Line 1 bis Line 4, R ist seine Region. Extrude 1 mit `OneSide(Blind(20))`:

| Schritt | Ergebnis |
|---|---|
| Profil | ein Loop aus 4 Segmenten mit 4 Ecken |
| `planar_sheet!` | 1 Face, 1 Loop, 4 Lanes, 4 Edges mit den Namen Line 1 bis Line 4, 4 Vertices |
| `extrude!` mit `vector = 20 · n` | 6 Faces, 6 Loops, 24 Lanes, 12 Edges, 8 Vertices |
| Namen | `Side(Sketch 1 / Line 1)` bis `Side(Sketch 1 / Line 4)`, `Start(R)`, `End(R)`, Edges und Vertices implizit |

Das Sheet hat facing `Outward`, seine Normale ist die Normale des Sketches. `vector` zeigt in dieselbe Richtung, also wird der Deckel `Start` umgedreht und `End` behält die Orientierung des Profils (siehe [Orientierung](operationen.md#orientierung)).

## Offene Fragen

- Ergebnis „mit Body X vereinigen“ statt „neuer Body“: braucht den Boolean (siehe [Offene Fragen der Operationen](operationen.md#offene-fragen)).
- End Conditions „Up to Face“, „Up to Next“, „Through All“, ebenso ein Versatz des Anfangs vom Sketch („From: Offset“).
- Richtung, die nicht senkrecht zum Sketch steht, z. B. entlang einer gewählten Edge. `extrude!` kann das bereits, das Feature bräuchte eine Referenz dafür.
- Draft und Thin Feature.
- Regions aus räumlichen Sketches gibt es nicht. Ob Extrude auch Kurven eines räumlichen Sketches zu einem Sheet extrudiert, ist offen.
