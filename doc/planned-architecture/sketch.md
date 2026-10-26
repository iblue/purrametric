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

Wie in der Topologie liegen die Objekte in [Arenas](arena.md), adressiert über eigene ID-Typen. Die IDs sind intern (siehe [IDs bleiben im Kernel](topologie.md#zugriff)). Nach außen hat jedes Objekt des Sketches einen Namen: der Sketch, jeder Punkt, jede Entity, jeder Constraint und jede Region (z. B. Sketch 1 / Line 3, Sketch 1 / Point 7, Sketch 1 / Constraint 12), siehe [Sketch](naming.md#sketch) im Naming. Die Methoden unter [Bearbeiten](#bearbeiten) nehmen Namen an und geben Namen zurück; ein Index Name → ID pro Sketch übersetzt, ein Nachschlagen pro Verweis. Die Typen `Constraint` und `EntityGeometry` sind dafür generisch über die Art des Verweises: innen IDs, an der Schnittstelle Namen.

### Sketch

```
class Sketch
  Name name                                     # Name des Sketch-Features, z. B. Sketch 1
  NameCounters counters                         # Nächste Nummer pro Art von Entity und für Stücke nach split und trim (siehe Naming)
  Frame frame                                   # Koordinatensystem: Ursprung, x-, y- und z-Achse
  bool planar                                   # Eben: alles liegt in der xy-Ebene von frame
  Arena<SketchPointId, SketchPoint> points
  Arena<EntityId, Entity> entities
  Arena<ConstraintId, SketchConstraint> constraints
  PersistentMap<Name, SketchObject> index       # Name → ID für die Schnittstelle, siehe IDs
  SketchAnalysis analysis                       # Ergebnis der letzten Analyse, siehe Analyse

  def solve -> Result<Sketch, SketchError>
    # Löst alle Constraints, ausgehend vom gespeicherten Zustand als Startwert. Gibt einen neuen Sketch mit den gelösten Koordinaten, Radien und Normalen zurück.
  end

  def regions -> Result<Region[], SketchError>
    # Berechnet die geschlossenen Bereiche aus allen Entities, die keine Konstruktionsgeometrie sind, und benennt sie (siehe Naming).
    # Nur bei ebenen Sketches, sonst PlanarOnly. Algorithmus und die Klasse Region siehe Regions.
  end
end

enum SketchObject
  # Was ein Name im Sketch bezeichnet, für den Index Name → ID
  Point(SketchPointId)
  Entity(EntityId)
  Constraint(ConstraintId)
end
```

`Frame` ist das Koordinatensystem der [Geometrie](geometrie.md#analytische-geometrie), hier rechtshändig (`Frame.new`): z ist die Normale der Ebene, x und y die Achsen des Sketches. Wie Regions entstehen, steht unter [Regions](#regions), den Rand gewählter Regions für ein Feature liefert `profiles` (siehe [Profile für Features](#profile-fur-features)). Die Methoden zum Bearbeiten stehen unter [Bearbeiten](#bearbeiten).

### SketchPoint

```
class SketchPoint
  Name name       # Sketch 1 / Point 7, beim Anlegen vergeben, siehe Sketch im Naming
  Vec3 position   # Gelöste Koordinaten im Koordinatensystem des Sketches. Bei ebenen Sketches ist z immer 0.
end
```

### Entity

```
class Entity
  Name name                 # Beim Anlegen vergeben, siehe Sketch im Naming
  EntityGeometry<SketchPointId> geometry   # Siehe unten
  bool construction         # Konstruktionsgeometrie: wird gelöst, gehört zu keiner Region
end
```

```
enum EntityGeometry<P>
  # P: Verweis auf einen Punkt. Innen SketchPointId, an der Schnittstelle Name (siehe IDs).
  Point(PointEntity<P>)
  Line(LineEntity<P>)
  Circle(CircleEntity<P>)
  Arc(ArcEntity<P>)
  Ellipse(EllipseEntity<P>)
  EllipticalArc(EllipticalArcEntity<P>)
  InterpolatingSpline(InterpolatingSplineEntity<P>)
  ControlPointSpline(ControlPointSplineEntity<P>)
end

class PointEntity<P>
  P point
end

class LineEntity<P>
  P start
  P end
end

class CircleEntity<P>
  P center
  f64 radius
  Vec3? normal             # Nur bei räumlichen Sketches. Bei ebenen gilt die z-Achse des Koordinatensystems.
end

class ArcEntity<P>
  P center
  P start                  # Der Bogen läuft von start über mid nach end
  P mid                    # Punkt auf dem Bogen, gleich weit von start und end
  P end
end

class EllipseEntity<P>
  P center
  P axis1                  # Endpunkt der ersten Halbachse
  P axis2                  # Endpunkt der zweiten Halbachse, senkrecht zur ersten
end

class EllipticalArcEntity<P>
  P center
  P axis1
  P axis2
  P start                  # Gegen den Uhrzeigersinn von start nach end, gesehen aus Richtung (axis1 − center) × (axis2 − center)
  P end
end

class InterpolatingSplineEntity<P>
  P points[]               # Die Spline läuft durch diese Punkte
  bool closed
end

class ControlPointSplineEntity<P>
  P control_points[]       # Kontrollpunkte sind gewöhnliche Sketch-Punkte; bei closed laufen sie um (auf den letzten folgt der erste)
  u32 degree               # 1 bis MAX_NURBS_DEGREE, bei closed mindestens 3
  f64 knots[]              # Offen: vollständig und geklemmt; closed: eine Periode (siehe NURBS)
  f64 weights[]            # Leer: nicht rational
  bool closed
end
```

Die Klassen tragen das Suffix `Entity`, weil sie Solver-Objekte mit Verweisen auf Punkte sind und nicht die unveränderlichen Kurven der [Geometrie](geometrie.md) (`Line`, `Circle`, …), in die sie für Regions und Profile übersetzt werden ([Kurven der Entities](#kurven-der-entities)). Verschiedene Dinge heißen verschieden.

Bei räumlichen Sketches ist `normal` eines Kreises eine Unbekannte des Solvers (ein Einheitsvektor).

Ein Bogen hat statt einer Normale den Punkt `mid`. `start`, `mid` und `end` liegen nie auf einer Geraden, auch nicht bei einem Bogen über 180°, bei dem `start`, `center` und `end` auf einer Geraden liegen. Damit legen sie die Ebene des Bogens und seine Richtung immer eindeutig fest. Mit einer Normale könnte der Solver sie umkehren und so aus dem Bogen sein Gegenstück machen.

Bei Ellipse und Ellipsenbogen sind beide Halbachsen Punkte. So lassen sich beide gleich behandeln, z. B. `HorizontalPoints(center, axis2)` oder `PointPointDistance(center, axis2, …)` für die Länge der zweiten Halbachse. Welche Halbachse die längere ist, ist nicht festgelegt, deshalb heißen sie `axis1` und `axis2` statt groß und klein.

`ControlPointSplineEntity`: Knoten und Gewichte sind feste Daten, keine Unbekannten des Solvers. Nur die Kontrollpunkte bewegen sich. Grad, Knoten und Gewichte erfüllen die [Invarianten der NURBS](nurbs.md#invarianten), insbesondere C2: Innere Knoten haben höchstens die Vielfachheit `degree` − 2 ([Keine Krümmungssprünge](geometrie.md#keine-krummungssprunge)). `add_entity` prüft das mit `KnotVector.new` und `check_weights` und meldet sonst `InvalidSpline`. Eine Spline mit Knick oder Krümmungssprung sind zwei Splines, die an einem gemeinsamen Punkt enden. Die Regularität hängt von den Kontrollpunkten ab und damit von der Lösung; fallen Kontrollpunkte so zusammen, dass die Spline eine Spitze bekommt, meldet die Übersetzung in eine `NurbsCurve` für Regions und Profile `Degenerate`.

Verworfen: **Splines, die nur C1 sind, beim Übersetzen an den Knoten teilen.** Die Entity hätte dann keine einzelne Curve mehr, Schnitte und Regions bräuchten eine zusammengesetzte Kurve, und die gibt es mit Absicht nicht ([Bewusst nicht vorhanden](geometrie.md#bewusst-nicht-vorhanden)).

Implizite Gleichungen, die der Solver für jede Entity selbst erzwingt, ohne dass ein Constraint nötig ist:

| Entity | Eben | Zusätzlich räumlich |
|---|---|---|
| `LineEntity`, `PointEntity`, `InterpolatingSplineEntity`, `ControlPointSplineEntity` | keine | keine |
| `CircleEntity` | keine | \|`normal`\| = 1 |
| `ArcEntity` | `start`, `mid` und `end` gleich weit von `center`, `mid` gleich weit von `start` und `end` | alle vier Punkte in einer Ebene |
| `EllipseEntity` | `axis1 − center` senkrecht zu `axis2 − center` | keine, die Ebene ist durch die drei Punkte festgelegt |
| `EllipticalArcEntity` | wie `EllipseEntity`, dazu liegen `start` und `end` auf der Ellipse | `start` und `end` liegen in der Ebene der Ellipse |

`PointEntity` ist ein einzelner Punkt, der für sich etwas bedeutet (z. B. Mittelpunkt einer Bohrung). Punkte, die nur Enden oder Mittelpunkte anderer Entities sind, brauchen keine `PointEntity`.

### Constraint

Beide Arten liegen in derselben Arena, damit der Solver z. B. widersprüchliche Constraints einheitlich melden kann, nach außen mit ihren Namen. Jede Variante trägt genau die Punkte und Entities, die sie braucht, über die Typparameter `P` (Punkt) und `E` (Entity): innen `SketchPointId` und `EntityId`, an der Schnittstelle `Name` und `Name` (siehe [IDs](#ids)). Ob eine Entity die passende Art hat (z. B. eine Linie), wird beim Anlegen des Constraints geprüft.

```
class SketchConstraint
  Name name                                     # Sketch 1 / Constraint 12, beim Anlegen vergeben, siehe Sketch im Naming
  Constraint<SketchPointId, EntityId> constraint
end

enum Constraint<P, E>
  # P: Verweis auf einen Punkt, E: auf eine Entity. Innen SketchPointId und EntityId, an der Schnittstelle Name und Name (siehe IDs).
  Geometric(GeometricConstraint<P, E>)
  Value(ValueConstraint<P, E>)
end

enum GeometricConstraint<P, E>
  HorizontalLine(E line)                                 # Parallel zur x-Achse des Koordinatensystems
  HorizontalPoints(P a, P b)
  VerticalLine(E line)                                   # Parallel zur y-Achse
  VerticalPoints(P a, P b)
  AlongZLine(E line)                                     # Parallel zur z-Achse, nur räumlich
  AlongZPoints(P a, P b)
  Parallel(E line_a, E line_b)
  Perpendicular(E line_a, E line_b)
  Collinear(E line_a, E line_b)                          # Auf derselben Geraden
  Tangent(E curve_a, E curve_b)                          # G1, am gemeinsamen Punkt oder irgendwo
  CurvatureContinuous(E curve_a, E curve_b)              # G2 am gemeinsamen Punkt
  G3(E curve_a, E curve_b)                               # G3 am gemeinsamen Punkt
  Concentric(E a, E b)                                   # Kreise, Bögen, Ellipsen: gleicher Mittelpunkt
  EqualLength(E line_a, E line_b)
  EqualRadius(E a, E b)                                  # Kreise und Bögen
  Midpoint(P point, E line)                              # Punkt in der Mitte der Linie
  Symmetric(P a, P b, E line)                            # a und b spiegelbildlich zur Linie
  PointOnCurve(P point, E curve)
  Fix(P point)                                           # Punkt bleibt, wo er ist
end

enum ValueConstraint<P, E>
  PointPointDistance(P a, P b, f64 value)
  PointLineDistance(P point, E line, f64 value)
  LineLineDistance(E line_a, E line_b, f64 value)        # Parallele Linien
  HorizontalDistance(P a, P b, f64 value)                # Abstand in x
  VerticalDistance(P a, P b, f64 value)                  # Abstand in y
  ZDistance(P a, P b, f64 value)                         # Abstand in z, nur räumlich
  Angle(E line_a, E line_b, f64 value)
  Radius(E circle, f64 value)                            # Kreis oder Bogen
  Diameter(E circle, f64 value)                          # Kreis oder Bogen
  ArcAngle(E arc, f64 value)                             # Öffnungswinkel des Bogens, 0 bis 2π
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

### Ableitungen

Die Jacobi-Matrix entsteht aus expliziten Ableitungen in zwei Stufen, die über die Kettenregel zusammenkommen. Von Hand pro Kombination aus Constraint und Entity abzuleiten, wäre zu viel: `Tangent`, `CurvatureContinuous` und `G3` gibt es für jedes Paar von Kurvenarten.

1. **Jede Art von Entity** liefert an einer Stelle t ihre Werte C(t), C′(t), C″(t) und C‴(t), so weit eine Gleichung sie braucht, und deren Ableitungen nach den eigenen Unbekannten und nach t. Das ist einmal pro Art geschrieben:
   - `LineEntity`, `EllipseEntity`, `EllipticalArcEntity`: linear in ihren Punkten, für feste t.
   - `ControlPointSplineEntity`: C(t) = Σ N_i(t) · P_i, also ∂C/∂P_i = N_i(t) und ebenso für die Ableitungen nach t. Die Basisfunktionen N_i mit ihren Ableitungen nach t liefert `KnotVector.basis` der [NURBS](nurbs.md#klassen), bei `closed` mit umlaufenden Indizes; bei Gewichten kommt die Quotientenregel dazu. Knoten und Gewichte sind keine Unbekannten.
   - `InterpolatingSplineEntity`: über ihre Kontrollpunkte, die aus den Punkten folgen, durch die sie läuft (siehe Offene Fragen).
   - `CircleEntity`, `ArcEntity`: nichtlinear (Winkel, Normale), mit kurzen Formeln.
2. **Jeder Constraint und jede implizite Gleichung** liefert sein Residuum als Funktion der Werte, die er verwendet (Punkte, Radien, Normalen, C, C′, C″, C‴ an einer Stelle), mit den Ableitungen danach. Das ist einmal pro Constraint geschrieben.

Die Zeile der Jacobi-Matrix ist das Produkt beider Stufen, eingetragen bei den Unbekannten der Entities, die die Gleichung berührt. Eine neue Art von Entity kostet eine Stufe 1, ein neuer Constraint eine Stufe 2, und Kombinationen kosten nichts. Gleichungssysteme z. B. von FreeCAD (PlaneGCS) schreiben die Gradienten ebenfalls von Hand pro Constraint.

Dass jede Ableitung zu ihrem Residuum passt, prüfen die Tests: Jede Stufe 1 und jede Stufe 2 wird an zufälligen Lagen gegen zentrale Differenzenquotienten geprüft (siehe [Unit Tests](testen.md#unit-tests)). Im Solver gibt es keine Differenzenquotienten, weil die [Analyse](#analyse) den Rang aus der Jacobi-Matrix bestimmt und dafür genaue Ableitungen braucht.

Verworfen: **Dual Numbers** (Forward-Mode Automatic Differentiation). Sie gäben die Ableitungen aus derselben Formel wie das Residuum, hätten aber einen eigenen Zahlentyp durch Numerik und Geometrie gezogen, und die Geometrie rechnet ihre Ableitungen ohnehin explizit (siehe [Ableitungen in der Numerik](numerik.md#ableitungen)).

### Formulierung einzelner Gleichungen

Manche naheliegenden Formulierungen haben an wichtigen Stellen einen verschwindenden Gradienten, und das Verfahren kommt dort nicht weiter. Beispiel `Tangent` am gemeinsamen Endpunkt: Statt „Abstand Linie zu Kreis = Radius“ wird „Radius senkrecht zur Linie“ (Linie und Bogen) bzw. „Mittelpunkte und gemeinsamer Punkt auf einer Geraden“ (zwei Bögen) verwendet. Divisionen durch Längen bekommen einen kleinen Zuschlag (Konstante), damit sie bei zusammenfallenden Punkten endlich bleiben.

### Analyse

Nach jeder strukturellen Änderung (Entity oder Constraint hinzu oder weg, `split`, `trim`, `extend`, `merge_points`), nicht nach `drag`, wird die Jacobi-Matrix an der Lösung zerlegt (QR mit Spaltenpivotisierung):

- **Rang** ergibt die Freiheitsgrade: Anzahl der Unbekannten minus Rang.
- **Nullraum** ergibt, welche Unbekannten bestimmt sind. Daraus folgt, welche Punkte und Entities voll bestimmt sind (z. B. für die Farbe in der UI).
- **Abhängige Zeilen** (Householder in der Reihenfolge der Constraints) ergeben redundante Constraints. Ein redundanter Constraint, dessen Residuum nicht verschwindet, widerspricht den anderen. Das sind die Constraints in `SketchError::Overconstrained`.

```
class SketchAnalysis
  usize degrees_of_freedom     # Unbekannte minus Rang
  Name determined[]            # Punkte und Entities, deren Unbekannte alle bestimmt sind
end
```

Warum nicht nach jedem Lösen: Rang, Nullraum und Redundanz hängen von der Struktur ab, nicht von den Werten. `drag` ändert nur Werte, dreißigmal pro Sekunde, und die dichte QR kostet O(m·n²), bei 2.000 Unbekannten Sekunden. `Overconstrained` kann nur beim Hinzufügen entstehen und wird dort gemeldet. Die Anzeige, welche Punkte bestimmt sind, behält beim Ziehen die letzte Analyse (`Sketch.analysis`); in einer singulären Lage (drei Punkte werden kollinear) ändert sich der Rang nur an der Stelle selbst, und die Dämpfung fängt das Lösen ab. Eine dünn besetzte Zerlegung für große Sketches ist eine spätere Optimierung.

### Wo was liegt

| Teil | Crate |
|---|---|
| Dichte und dünn besetzte lineare Algebra (Cholesky, QR mit Pivotisierung, Householder) | Numerik |
| Gauß-Newton mit minimaler Norm, Gewichten, Dämpfung und Schrittweitensteuerung, generisch über eine Funktion, die Residuen und Jacobi-Matrix liefert (Callback) | Numerik |
| Basisfunktionen eines Knotenvektors mit Ableitungen nach t, für Splines | Geometrie |
| Schnitte von Kurven (für `trim`, `extend` und `regions`) | Geometrische Algorithmen |
| Regions: Kurven der Entities, Graph, Zyklen, Verschachtelung, Namen; Profile | Sketch |
| Gleichungssystem aus dem Sketch aufbauen: Unbekannte zuordnen, Ableitungen in zwei Stufen (Entity und Constraint), Residuen je Constraint und Entity, Gewichte beim Ziehen, Analyse auf Punkte und Constraints zurückführen | Sketch |

Der Solver der Numerik weiß nichts von Sketches. Er bekommt die Residuen über einen Callback (siehe [Callbacks](pseudocode.md#callbacks)) und kann deshalb auch für andere Gleichungssysteme verwendet werden.

Der Solver ist deterministisch: keine Threads, keine Reihenfolgen, die nicht festliegen (z. B. beim Durchlaufen einer `HashMap`), eine feste Reihenfolge der Unbekannten bei der Sparse-Zerlegung.

## Bearbeiten

Ein Sketch wird nie verändert. Jede Operation ändert und löst in einem Schritt und gibt einen neuen Sketch zurück, oder einen Fehler. Strukturelle Operationen, also alle außer `drag`, analysieren danach (siehe [Analyse](#analyse)). Der alte Sketch bleibt unverändert, einen halb geänderten Sketch gibt es nicht. Nur weil jede Operation auch löst, kann sie feststellen, dass das Ergebnis nicht mehr lösbar ist.

```
class Sketch
  def add_point(Vec3 position) -> Result<(Sketch, Name), SketchError>
    # Legt einen Punkt an und gibt seinen Namen zurück, z. B. Sketch 1 / Point 7
  end

  def add_entity(EntityGeometry<Name> geometry, bool construction) -> Result<(Sketch, Name), SketchError>
    # Legt eine Entity auf bestehenden Punkten an. Sie heißt nach Sketch, Art und der nächsten Nummer ihrer Art, z. B. Sketch 1 / Line 4.
  end

  def add_constraint(Constraint<Name, Name> constraint) -> Result<(Sketch, Name), SketchError>
    # Prüft, ob die Entities die passende Art haben (z. B. eine Linie bei Parallel, sonst WrongEntityKind) und ob der Constraint
    # zum Sketch passt (AlongZ und ZDistance nur räumlich, sonst SpatialOnly), und legt den Constraint an, z. B. Sketch 1 / Constraint 12
  end

  def remove_constraint(Name constraint) -> Result<Sketch, SketchError>
    # Löscht den Constraint
  end

  def remove_entity(Name entity) -> Result<Sketch, SketchError>
    # Löscht die Entity und alle Constraints, die sie verwenden
  end

  def merge_points(Name keep, Name remove) -> Result<Sketch, SketchError>
    # Ersetzt überall remove durch keep und löscht remove
  end

  def split(Name entity, Name at) -> Result<(Sketch, Name[]), SketchError>
    # Teilt die Entity am Punkt at, der auf ihr liegen muss, in zwei Stücke und gibt deren Namen zurück. Die Stücke heißen nach dem
    # Original mit einem Glied Piece und je einer neuen Nummer aus counters, ebenso bei trim (siehe Sketch im Naming).
  end

  def trim(Name entity, Vec3 pick) -> Result<Sketch, SketchError>
    # Teilt die Entity an allen Schnittpunkten mit anderen Entities und löscht das Stück, das pick am nächsten liegt. Die neuen Enden bekommen PointOnCurve auf die schneidende Entity.
  end

  def extend(Name entity, Name end, Name target) -> Result<Sketch, SketchError>
    # Verlängert die Entity an end bis zum Schnitt mit target. Das neue Ende bekommt PointOnCurve auf target.
  end

  def drag(Name point, Vec3 target) -> Result<Sketch, SketchError>
    # Zieht den Punkt Richtung target und löst, ohne Analyse. Für das Ziehen mit der Maus, wird viele Male pro Sekunde aufgerufen.
  end
end

enum SketchError
  Overconstrained(Name conflicting[])                 # Widersprüchliche Constraints, siehe Analyse
  NotConverged(Name? worst)                           # Der Solver hat keine Lösung gefunden. worst: der Constraint mit dem größten Residuum am Ende
  Unknown(Name name)                                  # Der Name bezeichnet kein Objekt dieses Sketches
  WrongEntityKind(Name entity)                        # Die Entity hat nicht die Art, die der Constraint bzw. die Operation braucht, z. B. ein Kreis bei Parallel
  Degenerate(Name entity)                             # Die Operation machte die Entity entartet, z. B. merge_points mit beiden Enden einer Linie
  NotOnEntity(Name point, Name entity)                # split: Der Punkt liegt nicht auf der Entity
  NoIntersection(Name entity)                         # trim bzw. extend: kein Schnittpunkt mit einer anderen Entity bzw. mit target
  PlanarOnly                                          # regions bzw. profiles auf einem räumlichen Sketch
  IntersectionFailed(Name a, Name b)                  # regions: Der Schnitt zweier Entities konvergiert nicht, oder sie berühren sich an einem
                                                      # Knoten bis zur zweiten Ordnung, ohne als aufliegend erkannt zu sein
  Crowded(Name entities[])                            # regions: End- und Schnittpunkte liegen so dicht, dass sie weder ein Punkt noch getrennt sind
  BelowMinimumSize(Name entities[])                   # profiles: Ein Stück des Rands ist kürzer als die Mindestgröße
  SpatialOnly(Name constraint)                        # Ein Constraint, der nur räumlich gilt, in einem ebenen Sketch
  InvalidSpline(NurbsError error)                     # add_entity: Grad, Knoten oder Gewichte einer Spline verletzen die Invarianten der NURBS
end
```

Alle Methoden nehmen Namen an und geben Namen zurück (siehe [IDs](#ids)); ein Name, der kein Objekt dieses Sketches bezeichnet, ist `Unknown`. Unterbestimmt ist kein Fehler, das ist der Normalfall beim Zeichnen. Was die UI mit jedem Fehler tut, steht im [Verzeichnis der Fehler](fehler.md#ungultige-operationen).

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

## Regions

Eine Region ist ein zusammenhängendes Gebiet der Ebene, das die Entities eines ebenen Sketches begrenzen, ohne dass eine von ihnen hindurchläuft: die Fläche eines Rechtecks, jede der beiden Hälften eines Kreises, durch den eine Linie läuft, der Ring zwischen zwei Kreisen. `regions` berechnet sie aus dem gelösten Sketch, das Sketch-Feature bei jeder Regenerierung und die UI beim Bearbeiten, mit demselben Code und deshalb mit denselben Namen. Verwendet werden alle Entities außer der Konstruktionsgeometrie und den `PointEntity`.

Das Verfahren ist das übliche für ein Arrangement von Kurven in der Ebene: Kurven an ihren Schnittpunkten teilen, einen ebenen Graphen bilden, an jedem Knoten die Kanten nach ihrem Winkel ordnen und die Ränder der Gebiete als Zyklen verfolgen. Jedes Gebiet liegt links seines Rands.

```
class Region
  Name name               # Siehe Sketch im Naming
  Bound bounds[]          # Begrenzende Entities mit der Seite, auf der die Region liegt, auch die der Löcher; sortiert wie Evidence::Bounded
  SketchLoop loops[]      # Der Rand: zuerst die äußere Kontur gegen den Uhrzeigersinn (von +z gesehen), dann die Löcher im Uhrzeigersinn.
                          # Ein Segment je Kante des Graphen, auch wo eine Entity an einem Knoten weiterläuft (siehe profiles).
  Box3 box                # Box der äußeren Kontur, in Koordinaten des Sketches
end
```

Alle Entscheidungen über Lage fallen mit der [linearen Auflösung](toleranzen.md#globale-genauigkeit) als Toleranz. Das passt zu `planar_sheet!`, das an jeder Ecke höchstens die lineare Auflösung Abstand erlaubt ([Ebenes Sheet](operationen.md#ebenes-sheet)), und liegt eine Zehnerpotenz über der [Sketch-Auflösung](toleranzen.md#globale-genauigkeit), bis auf die ein gelöster Sketch seine Constraints erfüllt: Ein Punkt mit `PointOnCurve` liegt also sicher auf seiner Kurve.

### Kurven der Entities

```
class EntityCurve
  Curve curve             # In Koordinaten des Sketches, z = 0
  f64 t0                  # t0 < t1; bei einer geschlossenen Entity ist t1 − t0 die Periode
  f64 t1
  bool closed             # Kreis, Ellipse, geschlossene Spline: keine Endpunkte
  SketchPointId? start    # Der Punkt der Entity bei t0, leer bei closed
  SketchPointId? end      # Bei t1
end

class Sketch
  def entity_curve(EntityId entity) -> Result<EntityCurve?, SketchError>
    # Die Entity als Curve der Geometrie, nach der Tabelle unten. Leer bei einer PointEntity. Degenerate, wenn die Entity bei
    # der gelösten Lage keine gültige Curve ergibt (eine Linie oder ein Radius unter der linearen Auflösung, eine Spline mit Spitze).
    # Die Curve läuft in Richtung der Entity; auf diese Richtung bezieht sich die Seite einer Region (RegionSide).
  end
end
```

| Entity | Curve | Bereich und Richtung |
|---|---|---|
| `LineEntity` | `Line` von `start` mit der Richtung (end − start) / \|end − start\| | [0, \|end − start\|] |
| `CircleEntity` | `Circle` um `center` mit `radius`, Frame mit z = z-Achse des Sketches und x = x-Achse des Sketches | [0, 2π], gegen den Uhrzeigersinn: das Innere liegt links |
| `ArcEntity` | `Circle` um `center` mit dem Radius \|start − center\|, Frame mit x in Richtung start − center und z = ±z-Achse des Sketches: +z, wenn die Folge start → mid → end gegen den Uhrzeigersinn dreht ((mid − start) × (end − mid) hat positives z), sonst −z | [0, φ] mit φ dem Winkel von start nach end um das z des Frames, in (0, 2π): Der Bogen läuft von start über mid nach end |
| `EllipseEntity` | `Ellipse` um `center`, die längere der beiden Halbachsen als `major` und x-Achse des Frames (bei gleicher Länge `axis1`), z = z-Achse des Sketches | [0, 2π], gegen den Uhrzeigersinn |
| `EllipticalArcEntity` | wie `EllipseEntity`, aber mit z in Richtung (axis1 − center) × (axis2 − center), also gegen den Uhrzeigersinn, wie die Entity es festlegt | vom Parameter von start bis zu dem von end in Richtung steigender Parameter |
| `ControlPointSplineEntity` | `NurbsCurve` aus den Positionen der Kontrollpunkte, `degree`, `knots` und `weights`, periodisch bei `closed` | ihr Bereich; ein `NurbsError` wird `Degenerate` |
| `InterpolatingSplineEntity` | `NurbsCurve` aus den Kontrollpunkten der Interpolation (siehe [Offene Fragen](#offene-fragen)) | ebenso |

Der Parameter eines Punkts p auf der Ellipse ist atan2((p − center) · y / b, (p − center) · x / a) mit den Achsen x, y des Frames. Kreis und Ellipse eines ebenen Sketches laufen immer gegen den Uhrzeigersinn, unabhängig davon, wie sie gezeichnet wurden. So ist die Seite einer Region an einem Kreis eindeutig ([Sketch im Naming](naming.md#sketch)).

### Algorithmus

```
class Sketch
  def regions -> Result<Region[], SketchError>
    # Die Regions des gelösten Sketches, siehe Ablauf. Nur bei ebenen Sketches, sonst PlanarOnly. Nach Name.cmp sortiert.
  end
end
```

1. **Kurven:** `entity_curve` jeder Entity, die keine Konstruktionsgeometrie ist; leere fallen weg.
2. **Schnitte:** Kandidaten sind die Paare von Kurven, deren Boxen (`Curve.box`, um die lineare Auflösung erweitert) sich überlappen, aus einem [`BoxTree`](numerik.md#raumlicher-index), nach den IDs der Entities sortiert. Für jedes Paar [`Curve.intersect_curve`](geometrische-algorithmen.md#schnitt-zweier-curves) über die beiden Bereiche mit der linearen Auflösung als Toleranz. Punkte (kreuzend oder berührend) und die Enden aufliegender Abschnitte werden Schnittpunkte mit ihrem Parameter auf beiden Kurven; aufliegende Abschnitte merkt sich Schritt 4.
   - **Splines schneiden sich selbst:** Eine Spline wird an ihren Spans geteilt und jedes Stück so lange halbiert, bis der halbe Winkel seines [Tangentenkegels](geometrie.md#darstellung) (`tangent_cone`) unter π/2 liegt. Ein solches Stück schneidet sich nicht selbst, weil es in Richtung der Achse seines Kegels monoton läuft. Dann `intersect_curve` für jedes Paar von Stücken, ohne den gemeinsamen Endpunkt benachbarter Stücke. Wird ein Stück kürzer als die [Parameterauflösung](toleranzen.md#globale-genauigkeit), bevor der Kegel schmal genug ist, hat die Spline dort eine Spitze: `Degenerate`. Linien, Kreise, Bögen und Ellipsen schneiden sich nie selbst.
   - **Scheitern:** Liefert ein Schnitt `IntersectionError`, schlägt `regions` mit `IntersectionFailed` für die beiden Entities fehl.
3. **Knoten:** die Endpunkte der Kurven (ihre `SketchPointId`) und die Schnittpunkte. Liegen zwei davon höchstens die lineare Auflösung auseinander, sind sie ein Knoten (Zusammenhangskomponenten, Paare aus einem `BoxTree`). Seine Lage ist die des Sketch-Punkts mit der kleinsten ID unter ihnen, sonst die des ersten Schnittpunkts in der Reihenfolge der Paare. Ein Schnittpunkt am Ende einer Kurve wird so ihr Endpunkt, z. B. das Ende einer Linie, das mit `PointOnCurve` auf einer anderen liegt. Liegt ein Mitglied weiter als die lineare Auflösung von der Lage seines Knotens (eine Kette dicht beieinander liegender Punkte), schlägt `regions` mit `Crowded` fehl: Die Punkte sind weder einer noch getrennt.
4. **Kanten:** Jede Kurve wird an den Parametern ihrer Knoten geteilt, nach t sortiert; jedes Stück zwischen zwei aufeinander folgenden Knoten ist eine Kante, gerichtet wie die Entity. Eine geschlossene Kurve ohne Knoten ist eine Kante ohne Knoten. Stücke, die nach Schritt 2 aufeinanderliegen (zwei Linien übereinander gezeichnet), sind eine Kante mit mehreren Entities. Ihre Richtung und ihre Curve sind die der Entity mit dem kleinsten Namen (`Name.cmp`), die übrigen merkt sie sich mit ihrer Richtung.
5. **Brücken entfernen:** Eine Kante, die auf keinem Kreis des Graphen liegt (eine Brücke, nach Tarjan in O(Knoten + Kanten)), begrenzt kein Gebiet: Auf ihren beiden Seiten liegt dasselbe. Das sind offene Linienzüge, Enden, die über eine Ecke hinausragen, und Verbindungen zwischen zwei sonst getrennten Konturen. Alle Brücken fallen auf einmal weg; das ändert an den übrigen Kanten nichts, weil eine Kante, die auf einem Kreis liegt, das auch danach tut.
6. **Ordnen an den Knoten:** An jedem Knoten werden die Kanten, die dort beginnen oder enden, nach dem Winkel ihrer Tangente vom Knoten weg geordnet, gegen den Uhrzeigersinn ab der x-Achse. Bei Gleichstand innerhalb der [Winkelauflösung](toleranzen.md#globale-genauigkeit) (Kurven, die sich dort berühren) entscheidet die Krümmung mit Vorzeichen: Die Kurve, die stärker nach links abbiegt, kommt zuerst. Ist auch sie gleich, liegen die Kurven bis zur zweiten Ordnung aufeinander, ohne dass Schritt 2 sie als aufliegend erkannt hat: `IntersectionFailed`.
7. **Zyklen verfolgen:** Jede Kante hat zwei Seiten, eine in ihrer Richtung und eine dagegen. Von jeder noch nicht besuchten Seite aus, in der Reihenfolge der Kanten, wird ein Zyklus verfolgt: Am Endknoten geht es mit der Kante weiter, die im Uhrzeigersinn auf die Gegenrichtung der ankommenden folgt, also mit der, die am stärksten nach links abbiegt. Das Gebiet liegt so immer links. Eine Kante ohne Knoten ist mit jeder ihrer Seiten ein Zyklus für sich.
8. **Orientierung:** die Fläche mit Vorzeichen jedes Zyklus, ½ ∮ (x dy − y dx), in geschlossener Form für Line, Circle und Ellipse, sonst mit der [Quadratur](numerik.md#quadratur) je Span, mit dem Ziel lineare Auflösung mal Länge des Zyklus. Positiv: Der Zyklus läuft gegen den Uhrzeigersinn und ist die äußere Kontur eines beschränkten Gebiets. Negativ: Er ist der äußere Rand einer Zusammenhangskomponente des Graphen, von außen gesehen. Jede Komponente hat genau einen solchen.
9. **Verschachteln:** Jeder negative Zyklus ist ein Loch des kleinsten positiven Zyklus einer anderen Komponente, der ihn enthält; liegt er in keinem, begrenzt er das unbeschränkte Gebiet und fällt weg. „Enthält“ wird an einem Punkt p geprüft, der Mitte der ersten Kante des negativen Zyklus: Kandidaten sind die positiven Zyklen, deren Box p enthält. Für jeden zählt ein Strahl von p in Richtung +x seine Kreuzungen mit den Kanten des Zyklus (`intersect_curve` mit einer `Line`), mit Vorzeichen: von unten nach oben +1, von oben nach unten −1. Summe 1: enthalten, 0: nicht. Trifft der Strahl einen Knoten des Kandidaten, berührt er eine Kante nur oder schneidet er eine Kante näher als die lineare Auflösung an p, wird die Mitte der nächsten Kante des negativen Zyklus genommen; sind alle entartet, ist das ein Bug. Zwei Komponenten schneiden sich nicht, sonst wären sie nach Schritt 2 verbunden. Also liegt jeder Punkt des einen Zyklus eindeutig innerhalb oder außerhalb des anderen, und die Zyklen sind ineinander geschachtelt.
10. **Regions:** jeder positive Zyklus mit seinen Löchern. `loops` sind die Zyklen als `SketchLoop`, ein Segment je Kante (Curve, Bereich, `reversed` für eine Seite gegen die Richtung der Kante, Name der Entity der Kante), die Ecken an den Knoten; eine Kante ohne Knoten ist ein Loop aus einem Segment ohne Ecken.
11. **Bounds:** Für jede Kante der Loops jede ihrer Entities mit `Left`, wenn die Region in Richtung der Entity links liegt (die Seite läuft mit der Entity), sonst `Right`. Doppelte fallen weg, sortiert nach Entity (`Name.cmp`), dann Seite.
12. **Namen** ([Sketch im Naming](naming.md#sketch)): Basis ist `Name.created(sketch.name, Region, [])`. Schlüssel jeder Region ist `Evidence::Bounded(bounds)`; Regions mit gleichen Bounds bekommen einen Rang nach ihrer `box`, lexikographisch nach (min.x, min.y, min.z, max.x, max.y, max.z), ab `FIRST_NUMBER`, und `ambiguous`, wenn zwei Boxes in allen sechs Zahlen innerhalb der linearen Auflösung übereinstimmen; sonst `NO_RANK`. Alle Regions des Sketches teilen eine `SplitGroup` aus ihren Schlüsseln und Boxes. Der Name ist `Name.linked(base, Link(Twin, sketch.name, key, group))`, wie bei [Gleichnamige Objekte unterscheiden](naming.md#gleichnamige-objekte-unterscheiden), nur mit `Bounded` statt `Around`.

Beispiele:

| Sketch | Graph nach Schritt 5 | Regions |
|---|---|---|
| Rechteck aus Line 1 bis Line 4 | 4 Knoten, 4 Kanten, ein positiver und ein negativer Zyklus | eine, Bounded(Line 1 Left, …, Line 4 Left) |
| Circle 1, Line 1 quer hindurch, über den Kreis hinaus | 2 Knoten an den Schnittpunkten; die beiden Enden der Linie außerhalb sind Brücken und fallen weg | zwei Hälften, Bounded(Circle 1 Left, Line 1 Left) und Bounded(Circle 1 Left, Line 1 Right) |
| Circle 2 ganz in Circle 1 | zwei Komponenten aus je einer Kante ohne Knoten | der Ring Bounded(Circle 1 Left, Circle 2 Right) mit Circle 2 als Loch, die Scheibe Bounded(Circle 2 Left) |
| Rechteck und eine Linie von einer Ecke nach außen | Die Linie ist eine Brücke | eine, wie ohne die Linie |
| Zwei Kreise, die sich in einem Punkt berühren | ein Knoten am Berührpunkt, an dem beide Kreise geteilt sind | zwei Scheiben; sie teilen nur den Knoten, keine Kante |

**Kosten** bei n Entities, k Schnittpunkten und e Kanten: O(n log n) für die Kandidaten, je Kandidatenpaar ein Schnitt (geschlossen für Linien, Kreise und Ellipsen, geschätzt etwa 1 µs; verfolgt für Splines, etwa die Kosten von [Curve × Curve](geometrische-algorithmen.md#schnitt-zweier-curves)), O(e log e) für das Ordnen an den Knoten, O(e) für das Verfolgen, für das Verschachteln je negativem Zyklus die Kandidaten nach Box und ein Strahl je Kandidat. Ein typischer Sketch mit 50 Entities braucht deutlich unter 1 ms. Allokationen: die Listen der Kurven, Schnitte, Knoten und Kanten je Aufruf; `regions` liegt in keiner inneren Schleife, wird aber nach jedem Lösen aufgerufen, nicht beim Ziehen (`drag`).

Verworfen:

- **Ein Strahl mit Paritätszählung für jede Region statt des Verfolgens.** Er sagt nur, ob ein Punkt in einem Gebiet liegt, nicht, welche Kanten es begrenzen; die Bounds und die Loops braucht es aber ohnehin.
- **Regions nur aus geschlossenen Ketten von Entities mit geteilten Punkten** (ohne Schnitte). Einfacher, aber eine Linie quer durch einen Kreis ergäbe keine Hälften, und genau das zeichnen Anwender, um ein Profil zu teilen.
- **Überlappende Entities ablehnen.** Übereinander gezeichnete Linien sind ein häufiges Versehen beim Zeichnen; als eine Kante stören sie nicht, und der kleinste Name macht das Ergebnis eindeutig.
- **Brücken als Schlitz in der Region behalten.** `planar_sheet!` könnte sie als Edge mit beiden Lanes im selben Face anlegen, Extrude machte daraus aber eine Wand ohne Dicke.

## Profile für Features

Features wie Extrude, Revolve, Sweep und Loft brauchen den Rand gewählter Regions als Loops. Dafür gibt es eine Funktion im Sketch-Modul, damit nicht jedes Feature sie neu schreibt:

```
class Sketch
  def profiles(Name regions[]) -> Result<SketchProfile[], SketchError>
    # Fasst benachbarte der gewählten Regions zu Profilen zusammen; ihr gemeinsamer Rand fällt weg. Pro Profil die Loops aus
    # Stücken von Entities mit ihren Ecken, in Koordinaten des Sketches: die äußere Kontur gegen den Uhrzeigersinn (von +z gesehen),
    # Löcher im Uhrzeigersinn, die Fläche also links jedes Loops. Siehe Ablauf. Unknown, wenn ein Name keine Region dieses Sketches
    # ist. Nur bei ebenen Sketches, sonst PlanarOnly. Profile nach dem kleinsten Namen ihrer Regions sortiert.
  end
end

class SketchProfile
  SketchLoop loops[]        # Zuerst die äußere Kontur, dann die Löcher
  Name regions[]            # Die Regions, aus denen das Profil besteht, nach Name.cmp, als Quellen für die Namen der Deckel
end

class SketchLoop
  SketchSegment segments[]  # In Durchlaufrichtung, die Fläche liegt links
  Vec3 corners[]            # corners[i] ist der Punkt am Anfang von segments[i]. Leer bei einem Loop aus einem Segment auf einer geschlossenen Curve.
end

class SketchSegment
  Curve curve               # Die Curve der Entity in Koordinaten des Sketches (z = 0)
  f64 t0                    # Bereich der Curve, t0 < t1
  f64 t1
  bool reversed             # Der Loop durchläuft die Curve von t1 nach t0
  Name entity               # Name der Entity, aus der das Stück stammt; wird der Name der Edge
end
```

Ablauf von `profiles`:

1. **Regions:** die Regions des Sketches (`regions`) zu den Namen.
2. **Benachbart** sind zwei gewählte Regions, wenn sie eine Kante teilen: ein Segment mit derselben Entity und demselben Bereich, gegenläufig. Verglichen wird exakt, weil beide Segmente aus derselben Kante stammen. Regions, die sich nur in einem Knoten berühren, sind nicht benachbart; zusammen ergäben sie ein Face, das sich in einem Punkt selbst berührt. Profile sind die Zusammenhangskomponenten.
3. **Gemeinsamen Rand streichen:** Alle Segmente der Loops der Regions eines Profils; jedes, das gegenläufig auch in einer anderen Region des Profils vorkommt, fällt mit seinem Gegenstück weg. So verschwinden die Linie zwischen zwei gewählten Hälften und der Rand eines Lochs, dessen Inneres auch gewählt ist.
4. **Loops neu verfolgen:** Die übrigen Segmente schließen sich an ihren Ecken zu Loops zusammen. Beginnen an einer Ecke mehrere (die Regions des Profils berühren sich dort außerdem in einem Punkt), geht es mit dem weiter, das am stärksten nach links abbiegt, nach derselben Ordnung wie in Schritt 6 von `regions`. Die Ecken sind dieselben Knoten, also bitgleich.
5. **Zusammenfassen:** Folgen zwei Segmente derselben Entity an einer Ecke aufeinander, deren Bereiche dort aneinander anschließen, in derselben Richtung, und beginnt an dieser Ecke kein anderes Segment, werden sie ein Segment, und die Ecke fällt weg. So hat ein Rechteck, das eine gestrichene Linie halbiert hat, wieder vier Ecken, und ein Kreis, dessen beide Hälften gewählt sind, ist wieder ein Loop aus einem Segment ohne Ecken.
6. **Ordnen:** Der Loop mit positiver Fläche ist die äußere Kontur, er kommt zuerst; die Löcher danach, nach ihrer ersten Ecke lexikographisch (x, dann y). Jedes Loop beginnt an der lexikographisch kleinsten Ecke, damit dieselben Regions dieselben Loops ergeben, egal in welcher Reihenfolge sie gewählt wurden.
7. **Mindestgröße:** Ist ein Segment kürzer als die [Mindestgröße](toleranzen.md#mindestgrosse-fur-features) zur linearen Auflösung (`Curve.length`), entstünde eine Edge, an der Extrude und jede spätere Operation scheitern: `BelowMinimumSize` mit den Entities der zu kurzen Segmente. Geprüft wird nur hier und nicht in `regions`, damit ein Sketch mit einer winzigen Kante seine Regions trotzdem zeigt; scheitern soll nur das Feature, das sie verwendet.

Ein Profil ist zusammenhängend und hat deshalb genau eine äußere Kontur. Seine Loops schneiden sich nicht und sind richtig geschachtelt, weil sie Ränder von Gebieten des Arrangements sind; das ist die Vorbedingung von [`planar_sheet!`](operationen.md#ebenes-sheet), die es selbst nicht prüft.

**Kosten:** O(s log s) bei s Segmenten der gewählten Regions für das Finden der Gegenstücke, O(s) für das Verfolgen und Zusammenfassen, je Segment eine Länge.

Das Feature bringt Curves und Ecken mit dem Koordinatensystem des Sketches in den Raum und baut daraus `ProfileLoop`s für `planar_sheet!` (siehe [Extrude](features.md#ablauf)). `SketchSegment` und `ProfileSegment` spiegeln sich absichtlich: Das eine liegt im Sketch und kennt keine Topologie, das andere in den Operationen und kennt keinen Sketch.

## Werkzeuge

Rechteck, Polygon, Langloch und ähnliche Formen sind keine eigenen Entities. Sie sind Werkzeuge, die mehrere Entities und Constraints auf einmal anlegen, z. B.:

| Werkzeug | Legt an |
|---|---|
| Rechteck | 4 Linien mit 4 geteilten Punkten, 2 × `HorizontalLine`, 2 × `VerticalLine` |
| Polygon | n Linien mit n geteilten Punkten, Konstruktionskreis, alle Ecken `PointOnCurve` auf dem Kreis, alle Linien `EqualLength` |
| Ellipse | Ellipse, die beiden Halbachsen als Konstruktionslinien von `center` nach `axis1` bzw. `axis2` |
| Langloch | 2 Linien, 2 Bögen, 4 geteilte Punkte, 4 × `Tangent`, `EqualRadius` für die Bögen. Die Linien sind dadurch parallel, ein zusätzliches `Parallel` wäre redundant. |

Nach dem Anlegen sind es gewöhnliche Entities und Constraints, die einzeln bearbeitet werden können.

## Verworfene Alternativen

- **Sketch als Wire Body in der World** (Punkte als Vertices, Entities als Edges): Ein Sketch ist von Natur aus nicht mannigfaltig (Konstruktionsgeometrie, offene Ketten, eine Linie durch einen Kreis, Entities ohne Region), viele seiner Punkte sind keine Vertices (Mittelpunkte, Achsenendpunkte, Kontrollpunkte, der `mid`-Punkt eines Bogens), der Solver gewönne nichts, und das Frontend bräuchte Topologie, Arena und World. Die Topologie bleibt mannigfaltig (siehe [Topologie](topologie.md#nur-mannigfaltige-solids-und-sheets)), der Sketch ein eigenes Modell. Kernel haben keinen Sketcher; die Anwendungen darauf benutzen einen eigenen Constraint-Solver mit eigenem Modell (z. B. D-Cubed 2D DCM) und übergeben dem Kernel das Profil.
- **Sketch-Body:** Das Sketch-Feature legt bei der Regenerierung einen ebenen Sheet-Body mit einem Face pro Region in die World, und Features extrudieren dessen Faces. Spart keinen Algorithmus, weil das Frontend die Regions ohnehin berechnet (der Anwender klickt sie an), aber ein unsichtbarer Body in der World bräuchte eine Kennung, müsste aus der Body-Liste des Zustands herausgehalten werden, und Konstruktionsgeometrie, offene Ketten und Entities ohne Region passten nicht hinein. Stattdessen `profiles` und `planar_sheet!` pro Feature; ein Profil hat wenige Segmente.

## Offene Fragen

- Wie eine `InterpolatingSplineEntity` parametrisiert ist. Bei festen Knoten sind ihre Kontrollpunkte linear in den Punkten, durch die sie läuft, und ihre Ableitungen nach den Punkten folgen aus den Basisfunktionen und der Lösung des Interpolationssystems. Hängen die Knoten von den Abständen der Punkte ab (Sehnenlänge, bei Interpolation üblich), ist die Abbildung nichtlinear, und die Ableitung muss die Knoten mitnehmen.
- Wie `split`, `trim` und `extend` mit Constraints und IDs umgehen, siehe [Trim, Split und Extend](#trim-split-und-extend).
- Ob `remove_entity` Punkte löscht, die danach von nichts mehr verwendet werden.
- Weitere Operationen wie Spiegeln, Verschieben, Kopieren, Offset.
- Bemaßungen, die nur anzeigen statt zu bestimmen (Reference Dimensions).
- Bezüge auf das Modell (z. B. Bridge Curves zwischen Edges, Convert Entities): wie sie an den Solver übergeben werden. Wie sie aufgelöst werden und heißen, steht im [Naming](naming.md#sketch).
- Offene Profile und Kurven räumlicher Sketches, die ein Sheet ergeben: `profiles` liefert nur geschlossene Loops aus Regions (siehe [Profile für Features](#profile-fur-features)).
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
