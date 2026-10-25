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
  def intersect(Surface other, SearchRegion region, Hints hints, f64 tol) -> SurfaceIntersection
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
  Vec3 through[]                # Punkte, durch die ein Ast sicher läuft, z. B. die exakten Anschlusspunkte einer Verrundung oder die Führung des vorigen Schritts beim Ziehen
  Vec3 near[]                   # Punkte, in deren Nähe ein Ast liegen kann, z. B. kurze Äste, die die Suche nach Startpunkten verfehlen würde
end
```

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
  # Gebiet, in dem a und b aufeinanderliegen
  BranchLoop boundary[]         # Geschlossene Folgen von Ästen, die das Gebiet beranden
  Orientation orientation
  # Abbildung zwischen den Parameterräumen von a und b: offen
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

- **Äste werden an jedem Sonderpunkt geteilt**: an Kreuzungen, am Wechsel zwischen schneidend und berührend, am Rand eines Gebiets. Jeder Ast hat damit überall denselben `Contact`, und schlecht konditionierte Stellen liegen nur an seinen Enden. Nur bis dorthin wird verfolgt.
- **Jeder Punkt hat (u, v) auf beiden Surfaces**, jeder Ast Curve und beide PCurves mit demselben Parameter. Damit hat ein Ast alles, was eine Edge mit zwei Lanes braucht, und die Face-Algorithmen müssen nicht projizieren.
- **Ob ein Ast geschlossen ist, entscheidet das Verfolgen**, nicht der Abstand seiner Enden.
- **Periodische Surfaces werden entrollt**: Beim Verfolgen läuft u (bzw. v) über die Naht der Parametrisierung weiter, statt zu springen. Die Guide und die PCurves eines Asts sind durchgehend (siehe [Periodische Flächen](geometrie.md#periodische-flachen)).
- **Nahezu berührende Surfaces**: Liegen die Surfaces in einem Gebiet überall höchstens `tol` auseinander und schneiden sie sich darin nur in einer Tiefe unter `tol`, ist das Ergebnis ein `Touching`-Punkt bzw. ein Ast mit `Tangential` an der Stelle des kleinsten Abstands, kein kleiner Schnittkreis. Sonst entstünden an solchen Stellen winzige Faces.
- **Gebiete** sind in der Datenstruktur von Anfang an vorgesehen, damit sich das Interface später nicht ändert. Erzeugt werden sie zunächst nur, wo sie sich exakt erkennen lassen: gleiche analytische Surfaces, gerade bzw. kreisförmige Stücke im Profil von Extrusion und Revolution, identische NURBS.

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
- Gebiete: Wie teilweise aufeinanderliegende Surfaces allgemein erkannt werden (z. B. ein NURBS, das stellenweise eben ist), wie die Abbildung zwischen den Parameterräumen aussieht, und ob der Rand eines Gebiets am Suchbereich aus eigenen Ästen besteht.
- Wann ein Gebiet, das innerhalb der Toleranz aufeinanderliegt, zu einem Punkt bzw. einem Ast zusammengezogen wird und wann es ein Gebiet bleibt. Die Regel für nahezu berührende Surfaces oben ist ein Spezialfall davon.
- Ergebnisse von Curve × Curve und Curve × Surface: gleiches Muster (Punkte, aufliegende Abschnitte), noch nicht ausgearbeitet.
- Projektion eines Punkts auf Curve und Surface.
- `Curve.on_plane` für prozedurale Curves (IntersectionCurve, SurfaceCurve, OffsetCurve): Es gibt keinen prozeduralen Typ von PCurve außer der IntersectionPCurve.
- Der Suchbereich eines Schnitts geht nie über den Definitionsbereich einer Surface hinaus; wer mehr braucht, verlängert die Surface vorher ([Verlängern](geometrie.md#verlangern)). Offen ist, wie `Surface.intersect` einen Ast meldet, der am Rand des Definitionsbereichs endet, damit die Operation weiß, welche Seite sie verlängern muss (der [Blend](blend.md#c-anheften) braucht das in C2).
- Bedarf aus dem [Blend](blend.md#b-geometrie): `fill_patch(PatchSide sides[]) -> Result<NurbsSurface, FillError>` füllt einen Ring aus Kurven mit einer NURBS-Fläche, die an jeder Seite G1 an die angegebene Fläche anschließt, für Eckflächen. Wie gefüllt wird, ist offen: Coons- bzw. Gregory-Konstruktion mit anschließendem Fit, Setback-Split in Vierecke, oder Minimierung einer Energie.
