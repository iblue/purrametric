# Geometrische Algorithmen

Schnitte, Projektionen und das Erzeugen von Geometrie auf unbeschnittenen Kurven und Flächen. Diese Schicht kennt Geometrie und Numerik, aber keine Topologie. Zur Einordnung in die Schichten siehe [Schichtenmodell](schichtenmodell.md#geometrische-algorithmen).

## Aufrufform

Die Algorithmen hängen als [Extensions](pseudocode.md#extensions) an den Enums der [Geometrie](geometrie.md#darstellung), z. B. `surface_a.intersect(surface_b, region, hints, tol)`, `curve.intersect(surface, …)` oder `surface.project(point)`. Die Geometrie weiß davon nichts.

Jede Extension unterscheidet die Typen mit einem `match`:

- **Ohne Platzhalter.** Jede Kombination steht ausdrücklich da, auch die, die allgemein numerisch gerechnet wird (dann ruft der Arm den allgemeinen Algorithmus auf). Bei einem neuen Typ meldet der Compiler jede Stelle, an der entschieden werden muss, wie er behandelt wird. Mit einem Platzhalter landete er still im langsamen allgemeinen Pfad.
- **Jedes ungeordnete Paar einmal.** Bei Operationen auf zwei Objekten gleicher Klasse ist jedes Paar einmal implementiert. Die umgekehrte Reihenfolge vertauscht nur die Argumente und das Ergebnis (`swapped`).

Toleranzen bekommen die Algorithmen als Parameter. Sie entscheiden damit, merken sich aber nichts (siehe [Toleranzen in den Schichten](toleranzen.md#toleranzen-in-den-schichten)).

## Schnitt zweier Surfaces

```
extension Surface
  def intersect(Surface other, SearchRegion region, Hints hints, f64 tol) -> Result<SurfaceIntersection, IntersectionError>
    # Schneidet die unbeschnittenen Surfaces self (a) und other (b) innerhalb von region. tol entscheidet über
    # schneidend, berührend und aufeinanderliegend.
    match (self, other)
      (Plane(a), Plane(b))          -> plane_plane(a, b, region, tol)
      (Plane(a), Cylinder(b))       -> plane_cylinder(a, b, region, tol)
      (Cylinder(a), Plane(b))       -> plane_cylinder(b, a, region.swapped, tol).swapped
      ...
      (Nurbs(a), Torus(b))          -> traced(self, other, region, hints, tol)
      ...
    end
  end
end
```

Paare mit geschlossener Form liefern Line, Circle oder Ellipse als Curve. Alle anderen werden verfolgt (`traced`) und liefern eine [IntersectionCurve](geometrie.md#intersectioncurve) mit den zugehörigen IntersectionPCurves. Welche Paare eine geschlossene Form haben: offen.

### Suchbereich und Hinweise

```
class SearchRegion
  # Wo gesucht wird. Nötig, weil der Schnitt zweier unbeschnittener Surfaces unendlich sein kann.
  Box2 uv_a                     # Parameterbereich auf a
  Box2 uv_b                     # Parameterbereich auf b
  Box3 space                    # Bereich im Raum

  def swapped -> SearchRegion
    # Vertauscht uv_a und uv_b
  end
end

class Hints
  # Was der Aufrufer schon über den Schnitt weiß
  Vec3 through[]                # Punkte, durch die ein Ast sicher läuft, z. B. die exakten Anschlusspunkte einer Verrundung, die Ereignisse eines Booleans oder die Führung des vorigen Schritts beim Ziehen
  Vec3 near[]                   # Punkte, in deren Nähe ein Ast liegen kann, z. B. kurze Äste, die die Suche nach Startpunkten verfehlen würde
  IntersectionBranch known[]    # Äste, die schon bekannt sind, z. B. eine Edge, die auf beiden Surfaces liegt; sie werden übernommen, nicht verfolgt
end
```

`known` gibt es, weil ein Ast entlang einer Edge, die auf beiden Surfaces liegt, oft fast tangential ist, und fast tangentiale Schnitte sind instabil. Der Aufrufer hat ihn schon aus einer Frage niedrigerer Dimension ([Curve × Surface](#schnitt-von-curve-und-surface)) und gibt ihn mit; gesucht wird nur nach weiteren Ästen. Ein bekannter Ast hat Curve, beide PCurves, Bereich und `deviation` wie jeder andere; seine `ends` verweisen auf Punkte des Ergebnisses. Kernel rechnen solche Kurven ebenfalls nicht nach.

Die Face-Algorithmen geben als Suchbereich die Ausdehnung der Faces mit, eine Verrundung einen größeren Bereich, weil ihre Kurven über die Faces hinausreichen können.

### Ergebnis

Das Ergebnis ist ein Graph: Punkte sind die Knoten, Äste verbinden sie, Gebiete sind von Ästen berandet.

```
class SurfaceIntersection
  IntersectionPoint points[]
  IntersectionBranch branches[]
  CoincidentRegion regions[]

  def swapped -> SurfaceIntersection
    # Vertauscht die Rollen von a und b: uv_a und uv_b der Punkte, pcurve_a und pcurve_b der Äste,
    # IntersectionCurve.swapped, die Orientierung der Gebiete bleibt
  end
end

class IntersectionPoint
  Vec3 position
  Vec2 uv_a
  Vec2 uv_b
  PointKind kind
  usize? hint                   # Index in Hints.through, wenn der Punkt ein Hinweispunkt ist
end

enum PointKind
  Touching    # Isolierter Berührpunkt, kein Ast
  Junction    # Äste laufen zusammen oder kreuzen sich, ein Ast wechselt zwischen schneidend und berührend, oder ein Gebiet beginnt
  Boundary    # Ein Ast verlässt den Suchbereich
end

class IntersectionBranch
  Curve curve                   # Line, Circle, Ellipse oder IntersectionCurve
  PCurve pcurve_a               # Auf a, mit demselben Parameter wie curve
  PCurve pcurve_b               # Auf b, mit demselben Parameter wie curve
  f64 t0
  f64 t1
  BranchEnds ends
  Contact contact
  f64 deviation                 # Größte Abweichung von curve, a ∘ pcurve_a und b ∘ pcurve_b, aus dem Verfolgen bzw. exakt bei geschlossener Form
end

enum BranchEnds
  Closed                        # Geschlossener Ast ohne Enden
  Open(usize start, usize end)  # Index in points
end

enum Contact
  Transversal   # Die Surfaces schneiden sich
  Tangential    # Die Surfaces berühren sich entlang des Asts
end

class CoincidentRegion
  # Gebiet, in dem a und b aufeinanderliegen. Keine Abbildung zwischen den Parameterräumen: Jeder Ast des Rands hat PCurves auf
  # beiden Surfaces, und was innerhalb liegt, entscheidet der Aufrufer jeweils in seinem eigenen Parameterraum.
  BranchLoop boundary[]         # Geschlossene Folgen von Ästen, die das Gebiet beranden
  Orientation orientation
end

class BranchLoop
  BranchUse uses[]
end

class BranchUse
  usize branch                  # Index in branches
  bool reversed                 # Gegen die Richtung des Asts durchlaufen
end

enum Orientation
  Same          # Normalen von a und b gleichläufig
  Opposite
end
```

Regeln:

- **Äste werden an jedem Sonderpunkt geteilt**: an Kreuzungen, am Wechsel zwischen schneidend und berührend, am Rand eines Gebiets und an jedem Hinweispunkt aus `through`. Jeder Ast hat damit überall denselben `Contact`, und schlecht konditionierte Stellen liegen nur an seinen Enden. Nur bis dorthin wird verfolgt.
- **Jeder Hinweispunkt aus `through` erscheint im Ergebnis** als Punkt mit gesetztem `hint`: als Ende der Äste, die durch ihn laufen, oder als `Touching`, wenn sich die Surfaces dort nur berühren. Der Aufrufer muss nicht danach suchen, auf welchem Ast und bei welchem Parameter sein Punkt liegt. Liegt ein Hinweispunkt nicht innerhalb von `tol` auf beiden Surfaces, ist das ein Fehler des Aufrufers (Bug).
- **Jeder Punkt hat (u, v) auf beiden Surfaces**, jeder Ast Curve und beide PCurves mit demselben Parameter. Damit hat ein Ast alles, was eine Edge mit zwei Lanes braucht, und die Face-Algorithmen müssen nicht projizieren.
- **Ob ein Ast geschlossen ist, entscheidet das Verfolgen**, nicht der Abstand seiner Enden.
- **Periodische Surfaces werden entrollt**: Beim Verfolgen läuft u (bzw. v) über die Naht der Parametrisierung weiter, statt zu springen. Die Guide und die PCurves eines Asts sind durchgehend (siehe [Periodische Flächen](geometrie.md#periodische-flachen)).
- **Nahezu berührende Surfaces**: Liegen die Surfaces in einem Gebiet überall höchstens `tol` auseinander und schneiden sie sich darin nur in einer Tiefe unter `tol`, ist das Ergebnis ein `Touching`-Punkt bzw. ein Ast mit `Tangential` an der Stelle des kleinsten Abstands, kein kleiner Schnittkreis. Sonst entstünden an solchen Stellen winzige Faces.
- **Gebiete gibt es nur, wo ihr Rand bekannt ist.** Ein Gebiet entsteht, wenn die bekannten Äste aus `known` einen geschlossenen Ring bilden und die Surfaces im Inneren aufeinanderliegen, geprüft mit [`max_distance`](#abstande); oder wo es sich exakt erkennen lässt: gleiche analytische Surfaces, gerade bzw. kreisförmige Stücke im Profil von Extrusion und Revolution, identische NURBS. Ein Gebiet, dessen Rand keine bekannte Kurve ist, wäre von der Linie berandet, an der sich die Surfaces tangential trennen, und die lässt sich nicht stabil verfolgen. Bleiben die Surfaces beim Verfolgen über eine Strecke länger als die [Mindestgröße](toleranzen.md#mindestgrosse-fur-features) innerhalb von `tol`, ohne dass das ein bekannter Rand erklärt, ist das Ergebnis `Coincident` statt eines Gebiets (siehe [Boolean](boolean.md#aufliegende-gebiete)).
- **Scheitern:** Konvergiert das Verfolgen nicht, `NotConverged` mit der Stelle. Beides sind Scheitern, keine Bugs; der Aufrufer meldet das Paar.

```
enum IntersectionError
  NotConverged(Vec3 near)       # Das Verfolgen bzw. der Solver findet bei near keinen Punkt
  Coincident(Vec3 near)         # Die Objekte liegen bei near aufeinander, ohne dass ein bekannter Rand das Gebiet begrenzt
end
```

Dieselben Fehler liefern [Curve × Surface](#schnitt-von-curve-und-surface) und [Curve × Curve](#schnitt-zweier-curves).

## Schnitt von Curve und Surface

```
extension Curve
  def intersect_surface(Surface surface, f64 t0, f64 t1, Box2 uv, f64 tol) -> Result<CurveSurfaceIntersection, IntersectionError>
    # Schneidet die Curve über [t0, t1] mit der unbeschnittenen Surface über uv. tol entscheidet über durchstoßend, berührend
    # und aufliegend. Jedes Paar von Typen einmal, wie bei Surface × Surface.
  end
end

class CurveSurfaceIntersection
  CurveSurfacePoint points[]        # Nach t aufsteigend
  CurveSurfaceSection sections[]    # Nach t0 aufsteigend; Punkte liegen nie im Inneren eines Abschnitts
end

class CurveSurfacePoint
  f64 t
  Vec2 uv
  Vec3 position
  Contact contact                   # Transversal: die Curve durchstößt die Surface; Tangential: sie berührt sie nur
end

class CurveSurfaceSection
  # Die Curve liegt über [t0, t1] innerhalb von tol auf der Surface
  f64 t0
  f64 t1
  PCurve pcurve                     # Die Curve auf der Surface, im Parameter der Curve
  f64 deviation                     # Größter Abstand der Curve von der Surface im Abschnitt, aus max_distance
end
```

1. **Exakte Fälle** ohne Abtasten: Paare mit geschlossener Form (Line × Plane, Circle × Plane, Line × Cylinder usw.) und aufliegende Fälle, die sich an den Daten erkennen lassen: eine Line oder ein Circle in einer Plane, ein Circle auf einem Cylinder, Cone, einer Sphere oder einem Torus als Parameterlinie, eine Line oder ein Circle im Profil einer Extrusion oder Revolution, eine [Kurve auf Fläche](geometrie.md#kurve-auf-flache), deren Surface genau diese ist (dasselbe geteilte Objekt). Die PCurve eines exakten Abschnitts ist exakt, `deviation` die lineare Auflösung.
2. **Allgemein:** Die Nullstellen des Abstands der Curve zur Surface über [t0, t1], mit Startwerten aus `DISTANCE_SAMPLES` Punkten pro Span der Curve (siehe [Abstände](#abstande)) und Newton auf dem Abstand mit Vorzeichen in Richtung der Normale der Surface. Ein Vorzeichenwechsel ist ein Durchstoßpunkt (`Transversal`), ein Minimum des Betrags unter `tol` ohne Wechsel eine Berührung (`Tangential`).
3. **Abschnitte:** Bleibt der Betrag zwischen zwei benachbarten Startwerten unter `tol`, ist das Intervall ein Kandidat. Seine Enden sind die Stellen, an denen der Betrag `tol` erreicht, mit dem Solver der Numerik verfeinert, bzw. t0 oder t1. Bestätigt wird mit `Curve.max_distance`: Ist der größte Abstand im Intervall höchstens `tol`, ist es ein Abschnitt, sonst zerfällt es in Berührungen an den Minima. Die PCurve entsteht aus den Projektionen, im Parameter der Curve gefittet mit `FIT_ACCURACY` ([Toleranzmodell](toleranzen.md#genauigkeit-von-naherungen)).

## Schnitt zweier Curves

```
extension Curve
  def intersect_curve(Curve other, f64 t0, f64 t1, f64 s0, f64 s1, f64 tol) -> Result<CurveIntersection, IntersectionError>
    # Schneidet self über [t0, t1] mit other über [s0, s1]. tol entscheidet über kreuzend, berührend und aufliegend.
  end
end

class CurveIntersection
  CurvePoint points[]               # Nach t aufsteigend
  CurveOverlap overlaps[]           # Nach t0 aufsteigend
end

class CurvePoint
  f64 t                             # Auf self
  f64 s                             # Auf other
  Vec3 position
  Contact contact                   # Transversal: die Curves kreuzen sich; Tangential: sie berühren sich
end

class CurveOverlap
  # self über [t0, t1] und other über [s0, s1] liegen innerhalb von tol aufeinander
  f64 t0
  f64 t1
  f64 s0                            # Parameter von other am Anfang des Abschnitts von self
  f64 s1
  bool same_direction
  f64 deviation                     # Größter Abstand, aus max_distance
end
```

Dasselbe Muster wie Curve × Surface: exakte Fälle zuerst (zwei Lines, zwei Circles, Line × Circle; aufliegend, wenn die Daten übereinstimmen, z. B. zwei Circles mit gleichem Mittelpunkt, Achse und Radius), allgemein die Minima des Abstands mit Startwerten aus `DISTANCE_SAMPLES` Punkten pro Span von self, aufliegende Abschnitte bestätigt mit `Curve.max_distance_to_curve`. Abstände werden im Raum gemessen. Für Curves in (u, v) (PCurve × PCurve, z. B. für [`crossings`](face-algorithmen.md#pcurve-gegen-die-loops)) gilt dasselbe in der Ebene, mit der Toleranz im Raum umgerechnet vom Aufrufer.

## Abstände

```
extension Curve
  def project(Vec3 point, f64 t0, f64 t1) -> (f64 t, f64 distance)
    # Der nächste Punkt der Curve über [t0, t1] zu point
  end

  def max_distance(Surface surface, f64 t0, f64 t1, f64 tol) -> DistanceCheck
    # Größter Abstand der Curve über [t0, t1] von der Surface, gemessen über die Projektion jedes Punkts
  end

  def max_distance_to_curve(Curve other, f64 t0, f64 t1, f64 tol) -> DistanceCheck
    # Ebenso von other
  end
end

extension Surface
  def project(Vec3 point, Box2 uv) -> (Vec2 uv, f64 distance)
    # Der nächste Punkt der Surface über uv zu point
  end

  def max_distance(Surface other, Box2 uv, Fn(Vec2) -> bool inside, f64 tol) -> DistanceCheck
    # Größter Abstand von self über den Punkten (u, v) in uv, für die inside wahr ist, zu other. inside kommt vom Aufrufer, z. B.
    # classify eines Face; die geometrischen Algorithmen kennen keine Faces.
  end
end

enum DistanceCheck
  Within(f64 max)                   # Der größte gefundene Abstand ist höchstens tol
  Exceeds(Vec3 at, f64 distance)    # Mindestens ein Punkt liegt weiter als tol; die Suche bricht beim ersten ab
end
```

**Projektion:** Bei analytischen Typen in geschlossener Form. Allgemein mit Startwerten aus `DISTANCE_SAMPLES` Punkten pro Span (bei Surfaces `DISTANCE_SAMPLES`² pro Span-Fläche) und Newton auf der Ableitung des quadrierten Abstands, von jedem Startwert aus; das Ergebnis ist das kleinste Minimum, bei gleichen Abständen das mit dem kleinsten Parameter, damit es nicht von der Reihenfolge abhängt. Die Ränder des Bereichs sind Kandidaten.

**Größter Abstand:** dieselben Startwerte, von jedem aus lokal maximiert (Newton auf der Ableitung des Abstands, an jedem Punkt mit `project` gemessen); das Ergebnis ist das größte Maximum. Das ist kein Beweis: Eine Abweichung, die schmaler als der Abstand der Startwerte ist und deren Einzugsgebiet keinen trifft, bleibt unentdeckt. Aber es ist deterministisch, und weil jede Frage nur einmal gestellt wird, widerspricht sich kein Teil einer Operation.

**Spans** sind bei NURBS die Knotenintervalle, bei analytischen Curves ein Viertel ihrer Periode bzw. bei einer Line der ganze Bereich, bei Surfaces das Produkt der Spans beider Richtungen (eine Plane hat eine Span-Fläche), bei prozeduralen Typen die Spans ihres Fits bzw. ihrer Basis.

### Konstanten

Definiert im Modul der geometrischen Algorithmen.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `DISTANCE_SAMPLES` | 8 | Startwerte pro Span (pro Richtung einer Span-Fläche) für die Suche nach dem kleinsten bzw. größten Abstand | Annahme: Der Abstand zweier glatter Formen hat auf einem kubischen Span nur wenige lokale Extrema, und 8 Startwerte treffen jedes Einzugsgebiet. Hängt vom Grad der Splines ab. Zu prüfen mit den Tests (siehe [Offene Fragen](#offene-fragen)). |

## Erzeugen von Geometrie

Konstruktionen, die nach der Regel [Analytisch, wenn möglich](geometrie.md#typen) einen analytischen Typ ergeben können, liegen hier, weil die Entscheidung eine Toleranz braucht (z. B. ob eine Linie parallel zur Achse liegt):

```
extension Curve
  def extrude(Vec3 vector, f64 tol) -> Extruded
    # Surface, die die Curve entlang vector überstreicht, mit den PCurves ihrer Ränder.
    # Plane oder Cylinder, wenn die Form innerhalb von tol einer ist, sonst ExtrusionSurface.
  end

  def on_plane(Plane plane) -> PCurve
    # PCurve der Curve, die in plane liegt, mit demselben Parameter: Line2, Circle2, Ellipse2 bzw. NurbsCurve2 aus den Kontrollpunkten
    # in den Koordinaten der Plane. Exakt, weil die Abbildung in die Ebene affin ist.
  end

  def revolve(Vec3 axis_origin, Vec3 axis_direction, f64 tol) -> Surface
    # Plane, Cylinder, Cone, Sphere oder Torus, wenn die Form innerhalb von tol einer ist, sonst RevolutionSurface
  end
end

extension PCurve
  def on(Surface surface, f64 tol) -> Curve
    # Die Curve, die diese PCurve auf surface beschreibt, mit demselben Parameter. Spiegel von Curve.on_plane.
    # Analytisch, wenn möglich, sonst eine Kurve auf Fläche (siehe Tabelle)
  end
end
```

| PCurve | Surface | Curve |
|---|---|---|
| Line2, Circle2, Ellipse2, Nurbs2 | Plane | Line, Circle, Ellipse, NurbsCurve: exakt, weil die Abbildung affin ist |
| Line2 mit konstantem v | Cylinder, Cone, Sphere, Torus | Circle |
| Line2 mit konstantem u | Cylinder, Cone | Line |
| Line2 mit konstantem u | Sphere, Torus | Circle |
| alles andere | alle | [SurfaceCurve](geometrie.md#kurve-auf-flache) |

Gefaltet wird nur, wenn auch der Parameter passt, z. B. eine `Line2`, die in v mit Steigung 1 läuft, wo v die Bogenlänge ist, oder in u mit Steigung 1, wo u der Winkel ist. Eine Helix (`Line2` mit Steigung in u und v) wird nie gefaltet.

```
class Extruded
  Surface surface
  PCurve start             # PCurve der Curve selbst, mit ihrem Parameter
  PCurve end               # PCurve der um vector verschobenen Curve, mit ihrem Parameter
  bool normal_reversed     # Die Normale von surface ist −(curve' × vector) statt curve' × vector

  def side(f64 t) -> PCurve
    # PCurve der Line vom Punkt curve(t) in Richtung vector, Parameter von 0 bis |vector| (Bogenlänge)
  end
end
```

`Extruded` liefert alles, was [Extrude](operationen.md#extrude) für eine Seitenfläche braucht. Wer die Surface baut, kennt ihre Parametrisierung und damit die PCurves exakt. Ein späteres Projizieren wäre langsamer und nur genähert. `normal_reversed` sagt, wie die Normale der gewählten Surface zur Richtung von Curve und `vector` liegt. Bei einer `ExtrusionSurface` ist es immer `false`, bei einer Plane hängt es von ihren Achsen ab.

Ab wann zwei Richtungen als gleich gelten, ist offen (siehe [Offene Fragen im Toleranzmodell](toleranzen.md#offene-fragen)).

## Ausrichten eines Loops

Auf einer periodischen Surface hat jede PCurve unendlich viele Darstellungen, um Vielfache der Periode verschoben, und verschiedene Erzeuger liefern verschiedene (siehe [Periodische Flächen](geometrie.md#periodische-flachen)). Bevor eine Operation ein Face anlegt, richtet sie die PCurves jedes Loops aneinander aus:

```
class LoopPiece
  # Eine Lane, bevor es sie gibt: ohne Topologie, nur was das Ausrichten braucht
  PCurve pcurve
  f64 t0
  f64 t1
  bool reversed             # Der Loop durchläuft die PCurve von t1 nach t0
end

extension Surface
  def align_loop(LoopPiece pieces[]) -> PCurve[]
    # Die PCurves der Stücke, so verschoben, dass sie in (u, v) eine Kette bilden: Für jedes Stück ab dem zweiten wird aus dem
    # Abstand zwischen seinem Anfang (in Durchlaufrichtung) und dem Ende des vorigen je periodischer Richtung das Vielfache n der
    # Periode gerundet und die PCurve mit shifted um −n·P verschoben. Zum Schluss wird der ganze Loop so verschoben, dass der
    # Anfang des ersten Stücks in [0, P) liegt. Ohne periodische Richtung kommt die Eingabe unverändert zurück.
    # Die Rundung ist eindeutig, weil der Abstand bis auf die Toleranz der Vertices ein Vielfaches von P ist; ein Rest über der
    # Toleranz ist ein Fehler des Aufrufers (die Stücke passen nicht zusammen), der an check_geometry scheitert.
  end
end
```

Die Normierung des Anfangs macht die Darstellung eindeutig: Zwei Operationen, die denselben Loop bauen, bekommen dieselben Zahlen, und [`Arena.diff`](arena.md#vergleichen) meldet keine Änderung, wo keine ist. Das Ausrichten liegt hier und nicht in `add_face!`, weil es Geometrie auswertet (die Periode der Surface, die Enden der PCurves), und die Topologie das nicht tut.

## Offene Fragen

- Welche Paare von Surfaces eine geschlossene Form haben.
- Wie verfolgt wird: Suche nach Startpunkten, Schrittweite, Erkennen von Kreuzungen und Berührungen.
- Ob `DISTANCE_SAMPLES` reicht, insbesondere für NURBS hohen Grades und für prozedurale Typen. Eine Frage an die Tests.
- `Curve.on_plane` für prozedurale Curves (IntersectionCurve, SurfaceCurve, OffsetCurve): Es gibt keinen prozeduralen Typ von PCurve außer der IntersectionPCurve.
- Der Suchbereich eines Schnitts geht nie über den Definitionsbereich einer Surface hinaus; wer mehr braucht, verlängert die Surface vorher ([Verlängern](geometrie.md#verlangern)). Offen ist, wie `Surface.intersect` einen Ast meldet, der am Rand des Definitionsbereichs endet, damit die Operation weiß, welche Seite sie verlängern muss (der [Blend](blend.md#c-anheften) braucht das in C2).
- Bedarf aus dem [Blend](blend.md#b-geometrie): `fill_patch(PatchSide sides[]) -> Result<NurbsSurface, FillError>` füllt einen Ring aus Kurven mit einer NURBS-Fläche, die an jeder Seite G1 an die angegebene Fläche anschließt, für Eckflächen. Wie gefüllt wird, ist offen: Coons- bzw. Gregory-Konstruktion mit anschließendem Fit, Setback-Split in Vierecke, oder Minimierung einer Energie.
