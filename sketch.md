# Sketch

Sketches und ihr Solver gehören zum Kernel, als eigenes Modul (z. B. eigener Crate in Rust). Der Sketch hängt nur von dem ab, was er braucht (Teile der [geometrischen Algorithmen](schichtenmodell.md#geometrische-algorithmen), [Geometrie](geometrie.md), [Numerik](numerik.md)), nicht von Topologie und den Schichten darüber (siehe [Schichtenmodell](schichtenmodell.md#sketch)).

Damit lässt er sich für sich allein kompilieren und z. B. als WebAssembly im Frontend ausführen, während der übrige Kernel im Backend läuft. Wo er läuft, wird beim Ausliefern entschieden, nicht in der Architektur.

Anforderung: Der Solver ist deterministisch. Gleiche Eingabe (einschließlich der Startwerte) und gleiche Version ergeben auf jeder Plattform bitgleich dasselbe Ergebnis. Nur so kommen Frontend und Backend mit demselben Code zum selben Ergebnis.

## Aufbau

Ein Sketch besteht aus:

| Teil | Bedeutung |
|---|---|
| Koordinatensystem | Ursprung und Achsen des Sketches im Raum. Der Sketch bekommt es fertig vom [Feature](schichtenmodell.md#features). Alle Koordinaten im Sketch beziehen sich darauf. |
| Eben oder räumlich | Ein ebener Sketch liegt in der xy-Ebene seines Koordinatensystems, ein räumlicher Sketch ist frei im Raum. |
| Punkte | Eigene Objekte mit Koordinaten. Entities verweisen auf Punkte, statt Koordinaten zu speichern. |
| Entities | Linien, Kreise, Bögen, Ellipsen, Splines, einzelne Punkte. Jede Entity kann Konstruktionsgeometrie sein. |
| Constraints | Geometrische Bedingungen (`GeometricConstraint`, z. B. parallel, tangential) und Bemaßungen mit Wert (`ValueConstraint`, z. B. Abstand, Radius). |

Nicht im Sketch gespeichert:

- **Regions** werden aus den Entities berechnet.
- **Ausdrücke** (z. B. `breite / 2` mit Variablen des Bauteils) wertet das Feature aus. Der Sketch bekommt nur die fertige Zahl. So bleibt er unabhängig von den Variablen des Bauteils.
- **Bezüge auf das Modell** (z. B. Convert Entities, Bridge Curves zwischen Edges) sind noch nicht spezifiziert. Sie sind in ebenen und räumlichen Sketches möglich.

### Eben oder räumlich

Jeder Sketch ist grundsätzlich 3D: ein Datenmodell und ein Solver für alle Sketches. Ob er eben ist, wird gespeichert, nicht gemessen:

| | Eben (`planar = true`) | Räumlich (`planar = false`) |
|---|---|---|
| Punkte | z ist immer genau 0 und keine Unbekannte des Solvers | x, y und z sind Unbekannte |
| Kreise, Bögen, Ellipsen | liegen in der xy-Ebene | Kreise haben eine eigene Normale, Bögen und Ellipsen legen ihre Ebene durch ihre Punkte fest |
| Regions | ja | nein |

Begründung: Ob alle Punkte in einer Ebene liegen, nachträglich zu prüfen, wäre eine Entscheidung mit Toleranz. Davon hinge ab, ob der Sketch Regions hat und z. B. extrudiert werden kann. Bei einem ebenen Sketch ist die Ebenheit dagegen exakt, weil z nie verändert wird.

In der UI können ebene und räumliche Sketches als „2D-Sketch“ und „3D-Sketch“ angeboten werden.

### Geteilte Punkte

Treffen sich zwei Entities an einem Punkt, teilen sie sich denselben Punkt. Zwei Linien an einer Ecke verweisen also auf denselben `SketchPointId`. Einen Constraint „Punkt auf Punkt“ gibt es nicht.

Begründung: Gleichheit wird gespeichert statt numerisch erzwungen, wie in der [Topologie](toleranzen.md#gleichheit-wird-in-der-topologie-gespeichert). Der Solver hat weniger Unbekannte und Gleichungen, und ein Profil aus Entities mit geteilten Punkten ist garantiert geschlossen.

### Konstruktionsgeometrie

Entities mit `construction = true` werden vom Solver gelöst wie alle anderen, gehören aber zu keiner Region. Beispiele: die Centerline für Revolve, Hilfslinien für Symmetrie.

### Gelöster Zustand

Die Koordinaten aller Punkte, die Radien und die Normalen sind zugleich das Ergebnis des letzten Lösens und die Startwerte für das nächste. Sie werden mit dem Sketch gespeichert. Ein Sketch hat oft mehrere Lösungen (z. B. ein Dreieck, nach oben oder unten geklappt); der Solver nimmt die, die den Startwerten am nächsten liegt.

## Klassen

### IDs

```
value class SketchPointId
  u32 index
end

value class EntityId
  u32 index
end

value class ConstraintId
  u32 index
end
```

Wie in der Topologie liegen die Objekte in [Arenas](arena.md), adressiert über eigene ID-Typen. Der Sketch, seine Entities und seine Regions haben außerdem Namen (z. B. Sketch 1 / Line 3), auf die sich das Topological Naming stützt, siehe [Sketch](naming.md#sketch) im Naming.

### Sketch

```
class Sketch
  Name name                                     # Name des Sketch-Features, z. B. Sketch 1
  NameCounters counters                         # Nächste Nummer pro Art von Entity und für Stücke nach split und trim (siehe Naming)
  Frame frame                                   # Koordinatensystem: Ursprung, x-, y- und z-Achse
  bool planar                                   # Eben: alles liegt in der xy-Ebene von frame
  Arena<SketchPointId, SketchPoint> points
  Arena<EntityId, Entity> entities
  Arena<ConstraintId, Constraint> constraints

  def solve -> Result<Sketch, SketchError>
    # Löst alle Constraints, ausgehend vom gespeicherten Zustand als Startwert. Gibt einen neuen Sketch mit den gelösten Koordinaten, Radien und Normalen zurück.
  end

  def regions -> Result<Region[], SketchError>
    # Berechnet die geschlossenen Bereiche aus allen Entities, die keine Konstruktionsgeometrie sind, und benennt sie (siehe Naming).
    # Nur bei ebenen Sketches, sonst PlanarOnly.
  end
end

class Region
  Name name       # Siehe Sketch im Naming
  Bound bounds[]  # Begrenzende Entities mit der Seite, auf der die Region liegt, auch die der Löcher
end
```

`Frame` und die Darstellung des Rands einer Region (Stücke von Entities zwischen Schnittpunkten) sind noch nicht spezifiziert. Die Methoden zum Bearbeiten stehen unter [Bearbeiten](#bearbeiten).

### SketchPoint

```
class SketchPoint
  Vec3 position   # Gelöste Koordinaten im Koordinatensystem des Sketches. Bei ebenen Sketches ist z immer 0.
end
```

### Entity

```
class Entity
  Name name                 # Beim Anlegen vergeben, siehe Sketch im Naming
  EntityGeometry geometry   # Siehe unten
  bool construction         # Konstruktionsgeometrie: wird gelöst, gehört zu keiner Region
end
```

```
enum EntityGeometry
  Point(PointEntity)
  Line(Line)
  Circle(Circle)
  Arc(Arc)
  Ellipse(Ellipse)
  EllipticalArc(EllipticalArc)
  InterpolatingSpline(InterpolatingSpline)
  ControlPointSpline(ControlPointSpline)
end

class PointEntity
  SketchPointId point
end

class Line
  SketchPointId start
  SketchPointId end
end

class Circle
  SketchPointId center
  f64 radius
  Vec3? normal             # Nur bei räumlichen Sketches. Bei ebenen gilt die z-Achse des Koordinatensystems.
end

class Arc
  SketchPointId center
  SketchPointId start      # Der Bogen läuft von start über mid nach end
  SketchPointId mid        # Punkt auf dem Bogen, gleich weit von start und end
  SketchPointId end
end

class Ellipse
  SketchPointId center
  SketchPointId axis1      # Endpunkt der ersten Halbachse
  SketchPointId axis2      # Endpunkt der zweiten Halbachse, senkrecht zur ersten
end

class EllipticalArc
  SketchPointId center
  SketchPointId axis1
  SketchPointId axis2
  SketchPointId start      # Gegen den Uhrzeigersinn von start nach end, gesehen aus Richtung (axis1 − center) × (axis2 − center)
  SketchPointId end
end

class InterpolatingSpline
  SketchPointId points[]   # Die Spline läuft durch diese Punkte
  bool closed
end

class ControlPointSpline
  SketchPointId control_points[]   # Kontrollpunkte sind gewöhnliche Sketch-Punkte
  u32 degree
  f64 knots[]
  f64 weights[]                    # Leer: nicht rational
  bool closed
end
```

Bei räumlichen Sketches ist `normal` eines Kreises eine Unbekannte des Solvers (ein Einheitsvektor).

Ein Bogen hat statt einer Normale den Punkt `mid`. `start`, `mid` und `end` liegen nie auf einer Geraden, auch nicht bei einem Bogen über 180°, bei dem `start`, `center` und `end` auf einer Geraden liegen. Damit legen sie die Ebene des Bogens und seine Richtung immer eindeutig fest. Mit einer Normale könnte der Solver sie umkehren und so aus dem Bogen sein Gegenstück machen.

Bei Ellipse und Ellipsenbogen sind beide Halbachsen Punkte. So lassen sich beide gleich behandeln, z. B. `HorizontalPoints(center, axis2)` oder `PointPointDistance(center, axis2, …)` für die Länge der zweiten Halbachse. Welche Halbachse die längere ist, ist nicht festgelegt, deshalb heißen sie `axis1` und `axis2` statt groß und klein.

`ControlPointSpline`: Knoten und Gewichte sind feste Daten, keine Unbekannten des Solvers. Nur die Kontrollpunkte bewegen sich.

Implizite Gleichungen, die der Solver für jede Entity selbst erzwingt, ohne dass ein Constraint nötig ist:

| Entity | Eben | Zusätzlich räumlich |
|---|---|---|
| `Line`, `PointEntity`, `InterpolatingSpline`, `ControlPointSpline` | keine | keine |
| `Circle` | keine | \|`normal`\| = 1 |
| `Arc` | `start`, `mid` und `end` gleich weit von `center`, `mid` gleich weit von `start` und `end` | alle vier Punkte in einer Ebene |
| `Ellipse` | `axis1 − center` senkrecht zu `axis2 − center` | keine, die Ebene ist durch die drei Punkte festgelegt |
| `EllipticalArc` | wie `Ellipse`, dazu liegen `start` und `end` auf der Ellipse | `start` und `end` liegen in der Ebene der Ellipse |

`PointEntity` ist ein einzelner Punkt, der für sich etwas bedeutet (z. B. Mittelpunkt einer Bohrung). Punkte, die nur Enden oder Mittelpunkte anderer Entities sind, brauchen keine `PointEntity`.

### Constraint

Beide Arten liegen in derselben Arena, damit der Solver z. B. widersprüchliche Constraints einheitlich über `ConstraintId` melden kann. Jede Variante trägt genau die Punkte und Entities, die sie braucht. Ob eine `EntityId` die passende Art hat (z. B. eine Linie), wird beim Anlegen des Constraints geprüft.

```
enum Constraint
  Geometric(GeometricConstraint)
  Value(ValueConstraint)
end

enum GeometricConstraint
  HorizontalLine(EntityId line)                          # Parallel zur x-Achse des Koordinatensystems
  HorizontalPoints(SketchPointId a, SketchPointId b)
  VerticalLine(EntityId line)                            # Parallel zur y-Achse
  VerticalPoints(SketchPointId a, SketchPointId b)
  AlongZLine(EntityId line)                              # Parallel zur z-Achse, nur räumlich
  AlongZPoints(SketchPointId a, SketchPointId b)
  Parallel(EntityId line_a, EntityId line_b)
  Perpendicular(EntityId line_a, EntityId line_b)
  Collinear(EntityId line_a, EntityId line_b)            # Auf derselben Geraden
  Tangent(EntityId curve_a, EntityId curve_b)            # G1, am gemeinsamen Punkt oder irgendwo
  CurvatureContinuous(EntityId curve_a, EntityId curve_b)  # G2 am gemeinsamen Punkt
  G3(EntityId curve_a, EntityId curve_b)                 # G3 am gemeinsamen Punkt
  Concentric(EntityId a, EntityId b)                     # Kreise, Bögen, Ellipsen: gleicher Mittelpunkt
  EqualLength(EntityId line_a, EntityId line_b)
  EqualRadius(EntityId a, EntityId b)                    # Kreise und Bögen
  Midpoint(SketchPointId point, EntityId line)           # Punkt in der Mitte der Linie
  Symmetric(SketchPointId a, SketchPointId b, EntityId line)  # a und b spiegelbildlich zur Linie
  PointOnCurve(SketchPointId point, EntityId curve)
  Fix(SketchPointId point)                               # Punkt bleibt, wo er ist
end

enum ValueConstraint
  PointPointDistance(SketchPointId a, SketchPointId b, f64 value)
  PointLineDistance(SketchPointId point, EntityId line, f64 value)
  LineLineDistance(EntityId line_a, EntityId line_b, f64 value)    # Parallele Linien
  HorizontalDistance(SketchPointId a, SketchPointId b, f64 value)  # Abstand in x
  VerticalDistance(SketchPointId a, SketchPointId b, f64 value)    # Abstand in y
  ZDistance(SketchPointId a, SketchPointId b, f64 value)           # Abstand in z, nur räumlich
  Angle(EntityId line_a, EntityId line_b, f64 value)
  Radius(EntityId circle, f64 value)                               # Kreis oder Bogen
  Diameter(EntityId circle, f64 value)                             # Kreis oder Bogen
  ArcAngle(EntityId arc, f64 value)                                # Öffnungswinkel des Bogens, 0 bis 2π
end
```

Längen sind in mm, Winkel in rad. `ArcAngle` ist eine eigene Bemaßung und kein Winkel zwischen zwei Linien, weil ein Bogen über 180° gehen kann, der Winkel zwischen zwei Linien aber nicht. Die UI kann dafür Hilfslinien anzeigen, ohne dass sie Entities sind.

## Solver

### Unbekannte und Gleichungen

| Unbekannte | Eben | Räumlich |
|---|---|---|
| Koordinaten jedes Punkts | x, y | x, y, z |
| Radius jedes Kreises | ja | ja |
| Normale jedes Kreises | – | ja |

Jeder Constraint und jede [implizite Gleichung](#entity) einer Entity ergibt eine oder mehrere Gleichungen r(x) = 0. Gelöst ist der Sketch, wenn alle Residuen r höchstens die [Sketch-Auflösung](toleranzen.md#globale-genauigkeit) betragen.

### Iteration

Gedämpftes Gauß-Newton-Verfahren mit minimaler Norm:

```
dx = −W⁻¹ Jᵀ (J W⁻¹ Jᵀ + λI)⁻¹ r
```

- J ist die Jacobi-Matrix der Residuen nach den Unbekannten.
- **Minimale Norm:** Ein Sketch ist beim Zeichnen meist unterbestimmt. Von allen Lösungen nimmt das Verfahren die, bei der sich die Geometrie am wenigsten bewegt. Dadurch springt nichts.
- **Gewichte W:** Normal 1. Ein gezogener Punkt wird auf das Ziel gesetzt und bekommt ein hohes Gewicht (Konstante), der Rest folgt ihm.
- **Dämpfung λ:** Ein kleiner Wert relativ zur größten Diagonale (Konstante). Ohne ihn wäre die Matrix bei redundanten, aber widerspruchsfreien Constraints singulär.
- **Schrittweite:** Macht der volle Schritt das größte Residuum nicht kleiner (weit weg von der Lösung kann er über das Ziel hinausschießen), wird er um einen Faktor verkleinert und erneut versucht, höchstens eine feste Anzahl von Malen (beides Konstanten). Wird auch dann kein kleineres Residuum gefunden, bricht der Solver ab.
- **Abbruch:** nach der Höchstzahl der Schritte (Konstante), wenn ein Schritt auch verkleinert nichts mehr verbessert, oder wenn das größte Residuum die [Sketch-Zielgenauigkeit](toleranzen.md#globale-genauigkeit) unterschreitet. Endet er darüber, aber innerhalb der Sketch-Auflösung, ist der Sketch trotzdem gelöst. Sonst ist das Ergebnis `SketchError::NotConverged`.
- **Lineares Gleichungssystem:** J W⁻¹ Jᵀ + λI ist symmetrisch und positiv definit und wird mit Cholesky gelöst, dicht bei wenigen Unbekannten, dünn besetzt (sparse) ab einer Anzahl von Unbekannten (Konstante).

### Konstanten

Die Parameter des Solvers sind Konstanten im Code, keine Zahlen, die in den Algorithmen stehen. Die Parameter des Verfahrens selbst liegen in der [Numerik](numerik.md#konstanten), weil das Verfahren dort liegt. Was nur den Sketch betrifft, liegt im Sketch:

| Konstante | Wert | Definiert in |
|---|---|---|
| Gewicht eines gezogenen Punkts | 10⁴ | Sketch |
| Zuschlag für Längen in Divisoren der Residuen | 10⁻⁴ × Sketch-Zielgenauigkeit | Sketch |

Die Genauigkeiten (Sketch-Auflösung, Sketch-Zielgenauigkeit) stehen im [Toleranzmodell](toleranzen.md#globale-genauigkeit).

### Exakte Ableitungen

Jede Gleichung wird einmal geschrieben, generisch über einen Zahlentyp. Mit `f64` ausgewertet liefert sie das Residuum, mit Dual Numbers (Forward-Mode Automatic Differentiation) zusätzlich die exakten Ableitungen nach ihren Unbekannten. Es gibt keine numerischen Differenzen und keine von Hand abgeleiteten Formeln, die vom Residuum abweichen könnten.

Das gilt auch für Gleichungen entlang von Kurven, z. B. `PointOnCurve` auf einer Spline: Die Auswertung der Kurve muss dafür ebenfalls generisch über den Zahlentyp sein.

### Formulierung einzelner Gleichungen

Manche naheliegenden Formulierungen haben an wichtigen Stellen einen verschwindenden Gradienten, und das Verfahren kommt dort nicht weiter. Beispiel `Tangent` am gemeinsamen Endpunkt: Statt „Abstand Linie zu Kreis = Radius“ wird „Radius senkrecht zur Linie“ (Linie und Bogen) bzw. „Mittelpunkte und gemeinsamer Punkt auf einer Geraden“ (zwei Bögen) verwendet. Divisionen durch Längen bekommen einen kleinen Zuschlag (Konstante), damit sie bei zusammenfallenden Punkten endlich bleiben.

### Analyse

Nach dem Lösen wird die Jacobi-Matrix zerlegt (QR mit Spaltenpivotisierung):

- **Rang** ergibt die Freiheitsgrade: Anzahl der Unbekannten minus Rang.
- **Nullraum** ergibt, welche Unbekannten bestimmt sind. Daraus folgt, welche Punkte und Entities voll bestimmt sind (z. B. für die Farbe in der UI).
- **Abhängige Zeilen** (Householder in der Reihenfolge der Constraints) ergeben redundante Constraints. Ein redundanter Constraint, dessen Residuum nicht verschwindet, widerspricht den anderen. Das sind die Constraints in `SketchError::Overconstrained`.

### Wo was liegt

| Teil | Crate |
|---|---|
| Dual Numbers, generischer Zahlentyp | Numerik |
| Dichte und dünn besetzte lineare Algebra (Cholesky, QR mit Pivotisierung, Householder) | Numerik |
| Gauß-Newton mit minimaler Norm, Gewichten, Dämpfung und Schrittweitensteuerung, generisch über eine Funktion, die Residuen und Jacobi-Matrix liefert (Callback) | Numerik |
| Auswertung von Kurven, generisch über den Zahlentyp | Geometrie |
| Schnitte von Kurven (für `trim`, `extend` und `regions`) | Geometrische Algorithmen |
| Gleichungssystem aus dem Sketch aufbauen: Unbekannte zuordnen, Residuen je Constraint und Entity, Gewichte beim Ziehen, Analyse auf Punkte und Constraints zurückführen | Sketch |

Der Solver der Numerik weiß nichts von Sketches. Er bekommt die Residuen über einen Callback (siehe [Callbacks](pseudocode.md#callbacks)) und kann deshalb auch für andere Gleichungssysteme verwendet werden.

Der Solver ist deterministisch: keine Threads, keine Reihenfolgen, die nicht festliegen (z. B. beim Durchlaufen einer `HashMap`), eine feste Reihenfolge der Unbekannten bei der Sparse-Zerlegung.

## Bearbeiten

Ein Sketch wird nie verändert. Jede Operation ändert und löst in einem Schritt und gibt einen neuen Sketch zurück, oder einen Fehler. Der alte Sketch bleibt unverändert, einen halb geänderten Sketch gibt es nicht. Nur weil jede Operation auch löst, kann sie feststellen, dass das Ergebnis nicht mehr lösbar ist.

```
class Sketch
  def add_point(Vec3 position) -> Result<Sketch, SketchError>
    # Legt einen Punkt an
  end

  def add_entity(EntityGeometry geometry, bool construction) -> Result<Sketch, SketchError>
    # Legt eine Entity auf bestehenden Punkten an. Sie heißt nach Sketch, Art und der nächsten Nummer ihrer Art, z. B. Sketch 1 / Line 4.
  end

  def add_constraint(Constraint constraint) -> Result<Sketch, SketchError>
    # Prüft, ob die Entities die passende Art haben (z. B. eine Linie bei Parallel, sonst WrongEntityKind) und ob der Constraint
    # zum Sketch passt (AlongZ und ZDistance nur räumlich, sonst SpatialOnly), und legt den Constraint an
  end

  def remove_constraint(ConstraintId id) -> Result<Sketch, SketchError>
    # Löscht den Constraint
  end

  def remove_entity(EntityId id) -> Result<Sketch, SketchError>
    # Löscht die Entity und alle Constraints, die sie verwenden
  end

  def merge_points(SketchPointId keep, SketchPointId remove) -> Result<Sketch, SketchError>
    # Ersetzt überall remove durch keep und löscht remove
  end

  def split(EntityId id, SketchPointId at) -> Result<Sketch, SketchError>
    # Teilt die Entity am Punkt at, der auf ihr liegen muss, in zwei Stücke. Die Stücke heißen nach dem Original mit einem Glied
    # Piece und je einer neuen Nummer aus counters, ebenso bei trim (siehe Sketch im Naming).
  end

  def trim(EntityId id, Vec3 pick) -> Result<Sketch, SketchError>
    # Teilt die Entity an allen Schnittpunkten mit anderen Entities und löscht das Stück, das pick am nächsten liegt. Die neuen Enden bekommen PointOnCurve auf die schneidende Entity.
  end

  def extend(EntityId id, SketchPointId end, EntityId target) -> Result<Sketch, SketchError>
    # Verlängert die Entity an end bis zum Schnitt mit target. Das neue Ende bekommt PointOnCurve auf target.
  end

  def drag(SketchPointId point, Vec3 target) -> Result<Sketch, SketchError>
    # Zieht den Punkt Richtung target und löst. Für das Ziehen mit der Maus, wird viele Male pro Sekunde aufgerufen.
  end
end

enum SketchError
  Overconstrained(ConstraintId conflicting[])         # Widersprüchliche Constraints, siehe Analyse
  NotConverged(ConstraintId? worst)                   # Der Solver hat keine Lösung gefunden. worst: der Constraint mit dem größten Residuum am Ende
  WrongEntityKind(EntityId entity)                    # Die Entity hat nicht die Art, die der Constraint bzw. die Operation braucht, z. B. ein Kreis bei Parallel
  Degenerate(EntityId entity)                         # Die Operation machte die Entity entartet, z. B. merge_points mit beiden Enden einer Linie
  NotOnEntity(SketchPointId point, EntityId entity)   # split: Der Punkt liegt nicht auf der Entity
  NoIntersection(EntityId entity)                     # trim bzw. extend: kein Schnittpunkt mit einer anderen Entity bzw. mit target
  PlanarOnly                                          # regions auf einem räumlichen Sketch
  SpatialOnly(ConstraintId constraint)                # Ein Constraint, der nur räumlich gilt, in einem ebenen Sketch
end
```

Unterbestimmt ist kein Fehler, das ist der Normalfall beim Zeichnen. Was die UI mit jedem Fehler tut, steht im [Verzeichnis der Fehler](fehler.md#ungultige-operationen).

### SketchHistory

Undo und Redo beim Bearbeiten eines Sketches. Die History liegt im Sketch-Modul, damit sie auch im Frontend läuft. Sie speichert Snapshots, also jeden Zwischenstand als ganzen Sketch. Sketches sind klein, das Kopieren kostet praktisch nichts.

```
class SketchHistory
  Sketch states[]
  usize current          # Index des aktuellen Sketches in states

  def current -> &Sketch
    # Der aktuelle Sketch
  end

  def push!(move Sketch sketch)
    # Verwirft alle Sketches nach current, hängt sketch an und macht ihn zum aktuellen
  end

  def undo! -> &Sketch?
    # Geht einen Schritt zurück. Leer, wenn es keinen vorigen gibt.
  end

  def redo! -> &Sketch?
    # Geht einen Schritt vor. Leer, wenn es keinen nächsten gibt.
  end

  def compact!
    # Behält nur den aktuellen Sketch, z. B. beim Verlassen des Sketches
  end
end
```

Beim Ziehen eines Punkts kommt nichts in die History. Die Ergebnisse von `drag` dienen nur der Anzeige, erst beim Loslassen wird der letzte Sketch mit `push` eingetragen.

### Übergabe an den Kernel

Der Kernel braucht nur den fertigen Sketch, nicht die History. Beim Verlassen des Sketches, oder wenn ein Feature neu gebaut werden muss, bekommt er den aktuellen Sketch mit seinen gelösten Koordinaten. Er löst ihn noch einmal. Weil die gelösten Koordinaten die Startwerte sind und der Solver deterministisch ist, kommt dasselbe heraus. Eine Abweichung ist ein Fehler (z. B. verschiedene Versionen).

## Werkzeuge

Rechteck, Polygon, Langloch und ähnliche Formen sind keine eigenen Entities. Sie sind Werkzeuge, die mehrere Entities und Constraints auf einmal anlegen, z. B.:

| Werkzeug | Legt an |
|---|---|
| Rechteck | 4 Linien mit 4 geteilten Punkten, 2 × `HorizontalLine`, 2 × `VerticalLine` |
| Polygon | n Linien mit n geteilten Punkten, Konstruktionskreis, alle Ecken `PointOnCurve` auf dem Kreis, alle Linien `EqualLength` |
| Ellipse | Ellipse, die beiden Halbachsen als Konstruktionslinien von `center` nach `axis1` bzw. `axis2` |
| Langloch | 2 Linien, 2 Bögen, 4 geteilte Punkte, 4 × `Tangent`, `EqualRadius` für die Bögen. Die Linien sind dadurch parallel, ein zusätzliches `Parallel` wäre redundant. |

Nach dem Anlegen sind es gewöhnliche Entities und Constraints, die einzeln bearbeitet werden können.

## Offene Fragen

- Wie `split`, `trim` und `extend` mit Constraints und IDs umgehen, siehe [Trim, Split und Extend](#trim-split-und-extend).
- Ob `remove_entity` Punkte löscht, die danach von nichts mehr verwendet werden.
- Weitere Operationen wie Spiegeln, Verschieben, Kopieren, Offset.
- Bemaßungen, die nur anzeigen statt zu bestimmen (Reference Dimensions).
- `Region`: Darstellung des Rands. [Extrude](features.md#ablauf) braucht ihn als Loops aus Stücken von Entities mit ihren Ecken und den Namen der Entities, benachbarte Regions zu Profilen zusammengefasst. Wie eine Auswahl von Regions Änderungen am Sketch überdauert, steht im [Naming](naming.md#sketch).
- Bezüge auf das Modell (z. B. Bridge Curves zwischen Edges, Convert Entities): wie sie an den Solver übergeben werden. Wie sie aufgelöst werden und heißen, steht im [Naming](naming.md#sketch).
- Was Operationen wie Extrude und Revolve vom Sketch bekommen: Bei ebenen Sketches baut das Feature aus den Regions ein ebenes Sheet (siehe [Extrude](features.md#extrude)). Offen sind offene Profile und Kurven räumlicher Sketches, die ein Sheet ergeben.
- Welche Teile des Kernels geschützt sind und nie ins Frontend dürfen, und wie das geprüft wird.
- Wo die Werkzeuge liegen: im Sketch-Modul (dann teilen Frontend und Backend denselben Code) oder in der Anwendung.

### Trim, Split und Extend

Offen ist, wie die Constraints einer Entity erhalten bleiben, wenn sie geteilt oder getrimmt wird. Wie die Stücke heißen, steht im [Naming](naming.md#sketch). Ziel: Nach einem Trim fliegt nichts auseinander, und keine Bedingung geht verloren.

Erfahrung anderer Systeme: Die meisten teilen die Entity und übertragen die Constraints nach Heuristiken (z. B. „an das nächstgelegene Stück“, Radius auf beide Stücke kopieren, manche Constraints gar nicht übertragen). Dabei gehen Constraints verloren oder werden redundant, und es gibt viele Fehlerberichte dazu. Was in der Praxis hilft: Bemaßungen an Endpunkte statt an Segmente setzen, und getrimmte Stücke als Konstruktionsgeometrie behalten statt sie zu löschen. Beides wirkt, weil dabei keine Punkte verschwinden.

Gemeinsam für alle Ansätze offen:

- Ein Schnittpunkt, der auf einen bestehenden Punkt fällt, muss diesen verwenden. Das ist eine Entscheidung mit Toleranz (Sketch-Auflösung), beim Bearbeiten vertretbar, weil das Ergebnis danach als geteilter Punkt gespeichert ist.
- Berührende Schnitte (z. B. eine Linie tangential an einem Kreis, ein doppelter Schnittpunkt) müssen definiert behandelt werden.
- Wie getrimmte Stücke heißen und wie eine Auswahl von Regions eine Änderung der Entities überdauert, steht im [Naming](naming.md#sketch). Offen ist hier nur, wie die Constraints übertragen werden.

#### A: Getrimmtes Stück löschen, Constraints nach Heuristik übertragen

Die Entity wird geteilt, das getrimmte Stück gelöscht, die Constraints des Originals werden nach Regeln wie „an das nächstgelegene Stück“ verteilt.

- Vorteile: einfaches Datenmodell, keine zusätzliche Geometrie im Sketch.
- Nachteile: Constraints, die an der Ausdehnung des Originals hängen (z. B. gleiche Länge, Mittelpunkt, Öffnungswinkel), passen zu keinem Stück mehr und gehen verloren oder ändern ihre Bedeutung. Constraints auf Punkten des gelöschten Stücks gehen verloren.
- Probleme: „Nächstgelegen“ ist eine geometrische Entscheidung, die knapp ausfallen kann. Die Heuristiken wachsen mit jeder Art von Constraint und Entity und sind fehleranfällig. Nach dem Trim kann die Geometrie springen.

#### B: Original ganz als Konstruktionsgeometrie behalten, sichtbares Stück darüberlegen

Das Original wird als Ganzes zu Konstruktionsgeometrie und behält ID, Punkte und alle Constraints. Das sichtbare Stück wird als neue Entity darübergelegt, auf geteilten Punkten und mit `PointOnCurve` auf das Original.

- Vorteile: Es wird nichts übertragen. Alle Constraints gelten unverändert für eine Geometrie, die sich durch den Trim nicht verändert hat.
- Nachteile: Sichtbares Stück und Original überlappen sich. Das Original müsste unter dem sichtbaren Stück versteckt werden, die UI müsste wissen, was sie verstecken soll.
- Probleme: Das sichtbare Stück hat eine neue ID. Mehrfaches Trimmen erzeugt Ketten übereinanderliegender Konstruktionsgeometrie, außer man kürzt ein Stück, das selbst aus einem Trim entstanden ist, einfach weiter.

#### C: Teilen, getrimmtes Stück wird Konstruktion, Constraints auf die Ausdehnung beim Trimmen umschreiben

Die Entity wird geteilt, alle Punkte bleiben erhalten und werden von den Stücken geteilt. Das getrimmte Stück wird Konstruktionsgeometrie. Regeln:

1. Constraints auf Punkten bleiben unverändert.
2. Die Stücke bleiben über geteilte Punkte auf demselben Träger (Kreis, Bogen, Ellipse automatisch, Linien über `Collinear`).
3. Constraints auf den Träger gehen an das sichtbare Stück.
4. Constraints an einem Endpunkt gehen an das Stück, das ihn hat.
5. Constraints auf die Ausdehnung des Originals werden beim Trimmen in Constraints auf seine Punkte umgeschrieben (z. B. `Midpoint` auf die Endpunkte des Originals).

- Vorteile: keine Überlappung in der Ansicht, feste Regeln statt Heuristiken, nichts geht verloren.
- Nachteile: Für Regel 5 braucht es zu jedem Constraint auf die Ausdehnung eine Variante auf Punkten, und das Umschreiben muss für jede Art einzeln definiert werden.
- Probleme: `PointOnCurve` muss sich auf den Träger beziehen, nicht auf das Stück. Splines haben keinen Träger über sich hinaus, und ihr Teilen ändert ihre Darstellung (neue Kontrollpunkte).

#### D: Getrimmte Entities mit Abschnitten

Jede Kurven-Entity bekommt optionale Trim-Daten: geordnete Schnittpunkte auf der Kurve und pro Abschnitt, ob er echt oder herausgetrimmt ist. Die Entity selbst bleibt ganz.

```
class Trim
  SketchPointId cuts[]        # Schnittpunkte, geordnet entlang der Kurve
  bool kept[]                 # Pro Abschnitt: echt oder herausgetrimmt
end
```

- Vorteile: Es wird nichts übertragen, die `EntityId` bleibt erhalten. Splines lassen sich genauso trimmen. Mehrfaches Trimmen und Rückgängigmachen fügen nur Schnittpunkte hinzu oder entfernen sie.
- Nachteile: Constraints auf der Entity beziehen sich auf die ungetrimmte Entity (z. B. die Länge der ganzen Linie), nicht auf das, was der Anwender sieht. Weggetrimmte Endpunkte bestimmen weiter die Geometrie, sind aber unsichtbar.
- Probleme: Die Reihenfolge der Schnittpunkte muss beim Lösen erhalten bleiben, eine Vertauschung macht unklar, welcher Abschnitt echt ist. Jeder Algorithmus, der Kurven verwendet (Regions, Schnitte, Anzeige), muss die Abschnitte berücksichtigen.

#### E: Constraints von vornherein nur am Träger, Ausdehnung immer über Punkte

Wie C, aber Constraints auf die Ausdehnung gibt es gar nicht erst. Constraints auf Entities hängen nur am Träger (Richtung, Radius, `Concentric`, `Tangent`, `PointOnCurve`). Alles, was an der Ausdehnung hängt, wird immer über Punkte gespeichert (z. B. gleiche Länge als `EqualDistance(a, b, c, d)`, Mittelpunkt über die Endpunkte, Öffnungswinkel über `center`, `start`, `end`). Teilen behält alle Punkte, das getrimmte Stück wird Konstruktionsgeometrie, die Constraints auf den Träger gehen an das Stück, das die ID behält.

- Vorteile: Eine einzige Regel zum Übertragen, keine Heuristik, kein Umschreiben, keine unsichtbare Geometrie, keine Überlappung. Entspricht der Praxis „an Endpunkte bemaßen“, nur dass es nicht anders geht.
- Nachteile: Die Menge der Constraints ist eingeschränkt. Die UI muss z. B. „gleiche Länge zweier Linien“ in eine Bedingung auf Punkten übersetzen. Linienstücke brauchen weiterhin ein `Collinear`.
- Probleme: Splines haben keinen Träger über sich hinaus, und ihr Teilen ändert ihre Darstellung (neue Kontrollpunkte), das ist auch hier offen. Es muss für jede bestehende Art von Constraint geprüft werden, ob sie nur am Träger hängt.
