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

Paare mit geschlossener Form liefern Line, Circle oder Ellipse als Curve (siehe [Geschlossene Formen](#geschlossene-formen)). Alle anderen werden verfolgt (`traced`, siehe [Ohne geschlossene Form](#ohne-geschlossene-form)) und liefern [IntersectionCurves](geometrie.md#intersectioncurve) mit den zugehörigen IntersectionPCurves.

Die Surfaces sind unbeschränkt (siehe [Fortsetzung](geometrie.md#fortsetzung)). Der Suchbereich darf deshalb über die Faces und über den Knotenbereich eines NURBS hinausgehen; wo der Bereich einer Surface endet, meldet das Ergebnis den Grund (`Boundary`).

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
  Boundary(DomainLimit? limit)  # Ein Ast verlässt den Suchbereich. limit gesetzt: Dort endet der Bereich einer Surface, aus diesem
                                # Grund (siehe Fortsetzung in der Geometrie); leer: Dort endet nur der Suchbereich.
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
- **Nahezu berührende Surfaces**: Liegen die Surfaces in einem Gebiet überall höchstens `tol` auseinander und schneiden sie sich darin nur in einer Tiefe unter `tol`, ist das Ergebnis ein `Touching`-Punkt an der Stelle des kleinsten Abstands, kein kleiner Schnittkreis (siehe [Sonderpunkte](#sonderpunkte)). Sonst entstünden an solchen Stellen winzige Faces. Äste mit `Tangential` gibt es nur aus einer geschlossenen Form oder aus `known`.
- **Gebiete gibt es nur, wo ihr Rand bekannt ist.** Ein Gebiet entsteht, wenn die bekannten Äste aus `known` einen geschlossenen Ring bilden und die Surfaces im Inneren aufeinanderliegen, geprüft mit [`max_distance`](#abstande); oder wo es sich exakt erkennen lässt: gleiche analytische Surfaces, gerade bzw. kreisförmige Stücke im Profil von Extrusion und Revolution, identische NURBS. Ein Gebiet, dessen Rand keine bekannte Kurve ist, wäre von der Linie berandet, an der sich die Surfaces tangential trennen, und die lässt sich nicht stabil verfolgen. Liegen die Surfaces um einen Sonderpunkt im ganzen Suchbereich innerhalb von `tol` aufeinander, ohne dass das ein bekannter Rand erklärt, ist das Ergebnis `Coincident` statt eines Gebiets (siehe [Sonderpunkte](#sonderpunkte) und [Boolean](boolean.md#aufliegende-gebiete)).
- **Scheitern:** Konvergiert das Verfolgen nicht, `NotConverged` mit der Stelle; berühren sich die Surfaces entlang einer Kurve, die niemand kennt, `Tangential`. Alle sind Scheitern, keine Bugs; der Aufrufer meldet das Paar.

```
enum IntersectionError
  NotConverged(Vec3 near)       # Das Verfolgen bzw. der Solver findet bei near keinen Punkt
  Coincident(Vec3 near)         # Die Objekte liegen bei near aufeinander, ohne dass ein bekannter Rand das Gebiet begrenzt
  Tangential(Vec3 near)         # Nur Surface × Surface: Die Surfaces berühren sich bei near entlang einer Kurve, die weder aus einer
                                # geschlossenen Form noch aus known kommt (siehe Sonderpunkte)
end
```

Dieselben Fehler bis auf `Tangential` liefern [Curve × Surface](#schnitt-von-curve-und-surface) und [Curve × Curve](#schnitt-zweier-curves).

### Geschlossene Formen

Die meisten Paare mit geschlossener Form lassen sich auf den Schnitt zweier Kurven in einer Ebene zurückführen ([Curve × Curve](#schnitt-zweier-curves)). Sie bilden zwei Familien, dazu kommen einige Sonderfälle. Jeder Arm des `match`, für dessen Paar eine davon in Frage kommt, prüft zuerst die Lage, in dieser Reihenfolge: gleiche Drehachse, parallele Richtung, Sonderfälle. Passt keine, ruft er `traced`.

**Gleiche Drehachse.** Rotationsflächen sind Cylinder, Cone, Sphere, Torus, eine RevolutionSurface (ihr Profil liegt immer in einer Ebene durch die Achse, siehe [Extrusion und Revolution](geometrie.md#extrusion-und-revolution)) und eine Plane senkrecht zur Achse. Eine Sphere hat jede Achse durch ihren Mittelpunkt, eine Plane jede Achse senkrecht zu ihr; zwei Spheres liegen also immer auf der Geraden durch ihre Mittelpunkte, eine Plane und eine Sphere auf der Normale durch den Mittelpunkt. Haben zwei Rotationsflächen dieselbe Achse, werden ihre Profile in eine gemeinsame Halbebene durch die Achse gedreht (Cylinder und Cone: eine Gerade, Sphere: ein Halbkreis, Torus: ein Kreis, Plane: eine Gerade senkrecht zur Achse, RevolutionSurface: ihr Profil) und dort geschnitten:

| Schnitt der Profile | Ergebnis |
|---|---|
| Kreuzung im Abstand ρ > 0 von der Achse | ein Circle um die Achse mit Radius ρ, `Transversal` |
| Berührung im Abstand ρ > 0 | ein Circle, `Tangential` |
| Schnitt auf der Achse | ein Punkt |
| aufliegender Abschnitt | ein aufliegendes Gebiet, berandet von den Circles an den Enden des Abschnitts |

**Parallele Richtung.** Gerade Flächen sind die Plane (mit jeder Richtung in ihr), der Cylinder (mit seiner Achse) und die ExtrusionSurface (mit ihrer Richtung). Haben zwei davon dieselbe Richtung, werden ihre Profile längs der Richtung in eine gemeinsame Ebene senkrecht dazu projiziert (Plane: eine Gerade, Cylinder: ein Kreis, Extrusion: ihr Profil) und dort geschnitten. Jede Kreuzung ergibt eine Line in Richtung der Extrusion, jede Berührung eine Line mit `Tangential`, jeder aufliegende Abschnitt ein aufliegendes Gebiet zwischen zwei Lines. Die Projektion ist affin, also exakt für Line, Circle (er wird eine Ellipse, wenn das Profil schräg steht), Ellipse und NURBS. Ein prozedurales Profil (IntersectionCurve, OffsetCurve, SurfaceCurve) wird nicht projiziert; das Paar wird verfolgt.

**Sonderfälle:**

| Paar | Lage | Ergebnis |
|---|---|---|
| Plane × Plane | nicht parallel | eine Line in Richtung n_a × n_b; parallel: kein Schnitt, oder bei einem Abstand bis `tol` aufliegend |
| Plane × Cylinder | schräg zur Achse | eine Ellipse: Mittelpunkt der Schnittpunkt von Achse und Plane, kleine Halbachse der Radius in Richtung Achse × Normale der Plane, große Halbachse der Radius geteilt durch den Kosinus des Winkels zwischen Achse und Normale |
| Plane × Cone | schräg zur Achse, nicht durch die Spitze | ein Kegelschnitt: Ellipse in geschlossener Form; Parabel und Hyperbel als IntersectionCurve, deren Seed die geschlossene Form liefert (der Scheitel des Asts auf der Hälfte des Cone), sodass keine Startpunkte gesucht werden |
| Plane × Cone | durch die Spitze | null, eine (`Tangential`) oder zwei Mantellinien als Lines, die an der Spitze in einem Punkt `Junction` enden; oder nur die Spitze als Punkt `Touching` |
| Plane × ExtrusionSurface | senkrecht zur Richtung | das Profil, verschoben in die Plane (`transformed`) |
| Plane × Rotationsfläche | die Achse liegt in der Plane | das Profil, in die beiden Halbebenen der Plane gedreht (`transformed`): bei Cone und Cylinder Mantellinien, bei Sphere ein Großkreis, bei Torus zwei Kreise |
| Cone × Cone | gemeinsame Spitze | die gemeinsamen Mantellinien: die Richtungen, die mit beiden Achsen den halben Öffnungswinkel ihres Cone bilden, zwei Kreise auf der Einheitskugel, also null, eine (`Tangential`) oder zwei; sie enden an der Spitze in einem Punkt `Junction` |
| Cylinder × Cylinder | gleicher Radius, Achsen schneiden sich in O, nicht parallel | Mit d₁ und d₂ den Richtungen der Achsen liegt jeder gemeinsame Punkt p in einer der Ebenen (p − O) · (d₁ − d₂) = 0 und (p − O) · (d₁ + d₂) = 0, weil sein Abstand zu beiden Achsen gleich ist. Der Schnitt ist also zweimal Plane × Cylinder mit dem ersten Cylinder: zwei Ellipsen. Sie kreuzen sich in O ± r · (d₁ × d₂) / \|d₁ × d₂\|, wo sich die Cylinder berühren; das sind zwei Punkte `Junction`, und jede Ellipse wird dort in zwei Äste geteilt. |

Welche Familie für welches Paar in Frage kommt (D: gleiche Drehachse, P: parallele Richtung, S: Sonderfall, –: nur verfolgt):

| | Plane | Cylinder | Cone | Sphere | Torus | Extrusion | Revolution |
|---|---|---|---|---|---|---|---|
| **Plane** | S | D, P, S | D, S | D | D, S | P, S | D, S |
| **Cylinder** | | D, P, S | D | D | D | P | D |
| **Cone** | | | D, S | D | D | – | D |
| **Sphere** | | | | D | D | – | D |
| **Torus** | | | | | D | – | D |
| **Extrusion** | | | | | | P | – |
| **Revolution** | | | | | | | D |

Alle Paare mit NurbsSurface, OffsetSurface oder BlendSurface werden verfolgt. Offsets analytischer Typen, Extrusionen und Revolutionen sind schon zu ihrem Typ gefaltet (siehe [Typen](geometrie.md#typen)) und fallen unter die Tabelle.

Regeln für alle geschlossenen Formen:

- **Dieselben Regeln wie beim Verfolgen** ([Ergebnis](#ergebnis)): Die Äste werden auf den Suchbereich zugeschnitten und enden dort in Punkten `Boundary`; sie werden an jedem Punkt aus `through` geteilt; ein Ast, der mit einem Ast aus `known` zusammenfällt, wird durch diesen ersetzt; Surfaces, die sich in einer Tiefe unter `tol` schneiden, ergeben einen einzigen Ast bzw. Punkt mit `Tangential` bzw. `Touching` an der Stelle des kleinsten Abstands, z. B. eine Line statt zweier Lines dicht nebeneinander, wenn eine Plane einen Cylinder fast tangential anschneidet.
- **Tangentiale Äste kommen von hier.** `traced` erzeugt keine (siehe [Zusammensetzen](#zusammensetzen)); jede Berührung entlang einer Kurve, z. B. ein Cylinder auf einer Plane, stammt aus einer geschlossenen Form oder aus `known`.
- **Liegen die Surfaces im ganzen Suchbereich aufeinander** (dieselbe Plane, koaxiale Cylinder mit gleichem Radius), ist das Ergebnis ein aufliegendes Gebiet ohne Rand; begrenzt wird es vom Aufrufer mit seinen Edges.
- **PCurves** haben den Parameter der Curve. Exakt sind sie, wo die Curve eine Parameterlinie der Surface ist (ein Circle der gleichen Drehachse ist eine `Line2` mit konstantem v, eine Line der parallelen Richtung eine `Line2` mit konstantem u, eine Mantellinie eine `Line2` mit konstantem u) oder auf einer Plane liegt (`Curve.on_plane`, affin). Sonst sind sie ein Fit mit `FIT_ACCURACY`, z. B. eine Ellipse auf einem Cylinder, die in (u, v) eine Wellenlinie ist. `deviation` ist die lineare Auflösung, bzw. der Fehler des Fits, wo eine PCurve gefittet ist.
- **Lagen werden mit `tol` entschieden.** Zwei Richtungen gelten als parallel bzw. senkrecht, wenn sie über die Ausdehnung des Suchbereichs höchstens `tol` voneinander abweichen: Winkel (bzw. Abweichung von 90°) mal Diagonale von `region.space` höchstens `tol`. Zwei Achsen sind dieselbe, wenn sie parallel sind und ihr Abstand höchstens `tol` ist; ebenso schneiden sich zwei Achsen, liegt ein Mittelpunkt auf einer Achse, haben zwei Cones dieselbe Spitze, sind zwei Radien gleich, wenn der Abstand bzw. die Differenz höchstens `tol` ist (siehe [Entscheidungen im Toleranzmodell](toleranzen.md#entscheidungen)).

### Ohne geschlossene Form

Paare ohne geschlossene Form schneidet `traced`: Es findet alle Äste im Suchbereich, verfolgt sie als [IntersectionCurve](geometrie.md#intersectioncurve) und setzt das Ergebnis nach den Regeln oben zusammen. Das Verfolgen eines Asts ab einem Punkt gehört zur Definition der IntersectionCurve und liegt in der Geometrie ([Verfolgen eines Asts](geometrie.md#verfolgen-eines-asts)). Hier liegt, was mit `tol` entscheidet: wo Äste beginnen, wo sie enden und was ein Sonderpunkt ist.

```
extension Surface
  def traced(Surface other, SearchRegion region, Hints hints, f64 tol) -> Result<SurfaceIntersection, IntersectionError>
    # Schnitt von self (a) und other (b) ohne geschlossene Form: Suchbereich begrenzen, Form wählen, Startpunkte, Verfolgen,
    # Sonderpunkte, Zusammensetzen (siehe unten)
  end
end
```

1. **Suchbereich begrenzen.** `uv_a` und `uv_b` werden auf `domain` ihrer Surface beschnitten (siehe [Fortsetzung](geometrie.md#fortsetzung)). Eine Seite, an der das geschieht, trägt den Grund der Surface. Ein Ast, der dort endet, endet in einem Punkt `Boundary(limit)` mit diesem Grund. So erfährt der Aufrufer, dass eine Fläche nicht weiter reicht und warum, z. B. der Blend, dass sich eine Lochwand vorher faltet.
2. **Form wählen.** Ist eine der Surfaces eine Plane, ein Cylinder, eine Sphere, ein Cone oder ein Torus mit R > r, geht sie über ihren Abstand ein ([Reduktion](geometrie.md#reduktion)). Sind es beide, die mit der früheren Variante im Enum `Surface`, bei gleicher Variante a. Sonst das volle System.
3. **Startpunkte**, so dass auf jedem Ast mindestens einer liegt (siehe unten).
4. **Verfolgen** von jedem Startpunkt, der noch auf keinem Ast liegt.
5. **Sonderpunkte** klassifizieren und an ihnen teilen.
6. **Zusammensetzen** zu Punkten, Ästen und Gebieten.

#### Startpunkte

Abtasten kann kleine geschlossene Äste übersehen, und ein fehlender Ast ergäbe still einen ungültigen Body. Die Startpunkte kommen deshalb mit Garantie, aus einem Satz von Sederberg und Meyers (1988): Haben zwei Flächenstücke einen geschlossenen Ast gemeinsam, gibt es einen Punkt auf dem einen und einen auf dem anderen mit parallelen Normalen. Haben die Normalen zweier Stücke umgekehrt keine Richtung gemeinsam, auch nicht mit umgekehrtem Vorzeichen, hat das Paar weder geschlossene Äste noch Sonderpunkte, und jeder Ast darin kreuzt den Rand eines der beiden Stücke. So arbeitet z. B. auch das Verfahren von Hohmeyer (1991): unterteilen, bis kein Paar mehr eine Schleife haben kann, und die Startpunkte auf den Rändern suchen. Kernel suchen Startpunkte dagegen über den Schnitt zweier Dreiecksnetze und übersehen kleine Schleifen.

1. **Unterteilen.** Eine Liste von Paaren (Stück von a, Stück von b) beginnt mit `uv_a` und `uv_b`. Für jedes Paar, in der Reihenfolge der Liste:
   - Überlappen die Boxen der beiden Stücke im Raum (`Surface.box`), jede um `tol` erweitert, einander oder `region.space` nicht, fällt das Paar weg.
   - Trennen sich die Normalenkegel (`Surface.normal_cone`), ist also der Winkel zwischen ihren Achsen und der zwischen der einen Achse und der umgedrehten anderen jeweils größer als die Summe der halben Öffnungswinkel, ist das Paar ein **Blatt**.
   - Sind beide Stücke im Raum kleiner als die [Mindestgröße](toleranzen.md#mindestgrosse-fur-features) zu `tol`, ist das Paar ein **Blatt mit Verdacht** (siehe 4).
   - Sonst wird das Stück mit der größeren Box im Raum in seiner längeren Richtung in (u, v) halbiert, und beide neuen Paare kommen ans Ende der Liste. Mehr als `SUBDIVISION_MAX_PAIRS` Paare: `NotConverged` in der Mitte des Paars.
2. **Ränder.** Die vier Randlinien jedes Stücks eines Blatts sind Iso-Kurven, als [Kurve auf Fläche](geometrie.md#kurve-auf-flache) mit einer `Line2`. Jede wird mit [Curve × Surface](#schnitt-von-curve-und-surface) gegen die andere Surface über deren Stück geschnitten. Durchstoß- und Berührpunkte werden Startpunkte. Ein Abschnitt, auf dem die Randlinie auf der anderen Surface liegt, wird ein Ast mit bekannter Curve, der Iso-Kurve; `Contact` folgt aus den Normalen (innerhalb der Winkelauflösung parallel: `Tangential`).
3. **Hinweise.** Jeder Punkt aus `through` ist ein Startpunkt. Von jedem Punkt aus `near` aus sucht `IntersectionCurve.correct` einen Punkt auf beiden Surfaces; liegt er im Suchbereich, ist er ein Startpunkt.
4. **Blätter mit Verdacht.** Im Blatt wird der kritische Punkt des Abstands der beiden Surfaces gesucht, `Newton` auf dem Gradienten von ½ · |a(u_a, v_a) − b(u_b, v_b)|², vier Unbekannte, mit dem Start in der Mitte beider Stücke. Liegen die Surfaces dort höchstens `tol` auseinander, ist der Punkt ein Kandidat für einen Sonderpunkt (siehe unten). Ein Ast, der ganz in einem Blatt liegt, ist kleiner als die Mindestgröße und wird nicht gesucht; er verletzte die Mindestgröße ohnehin.
5. **Aufräumen.** Startpunkte, die innerhalb von `tol` auf einem Ast aus `known` liegen, fallen weg: Der Ast ist bekannt. Startpunkte, die näher als `tol` beieinander liegen, werden einer, der erste in der Reihenfolge. Zum Schluss werden die Startpunkte nach (u_a, v_a, u_b, v_b) lexikographisch sortiert, damit die Reihenfolge nicht von der Unterteilung abhängt.

Teuer wird die Unterteilung nur, wo sich die Normalenkegel überlappen: an Sonderpunkten und wo sich die Surfaces fast berühren. Ein gewöhnlicher Schnitt ist nach dem ersten Paar ein Blatt und kostet acht Schnitte von Iso-Kurven.

#### Verfolgen

Für jeden Startpunkt in der Reihenfolge, der noch auf keinem Ast liegt:

1. **Seed.** `IntersectionCurve.correct` zieht den Startpunkt exakt auf beide Surfaces, mit der Tangente n_a × n_b. Ist |n_a × n_b| dort unter der Winkelauflösung oder konvergiert der Korrektor nicht, ist der Punkt ein Kandidat für einen Sonderpunkt statt eines Seeds.
2. **Kurve.** Eine IntersectionCurve mit diesem Seed, ohne `closed`.
3. **Ablaufen.** Die Knoten der Führung werden in beiden Richtungen gelesen, bis der Ast endet:
   - **Er verlässt den Suchbereich** (`uv_a`, `uv_b` oder `region.space`): Der Austrittspunkt wird mit dem Korrektor bestimmt, bei dem die Gleichung der Ebene durch die Gleichung des Rands ersetzt ist. Er wird ein Punkt `Boundary`, mit dem Grund der Seite aus Schritt 1, falls sie einen hat.
   - **Die Kette endet** (siehe [Ende eines Asts](geometrie.md#ende-eines-asts)): mit dem Grund einer Surface ein Punkt `Boundary(limit)`; mit `Singular` ein Kandidat für einen Sonderpunkt.
   - **Er kehrt zum Seed zurück**, nach der Regel für `closed` in der Geometrie: Die Kurve wird mit demselben Seed und `closed` neu gebaut. Ihre Knoten sind bis zum letzten Schritt dieselben.
4. **Unterwegs.** Jeder Startpunkt, dessen Abstand zur Kurve zwischen zwei Knoten höchstens `tol` ist (`Curve.project`), liegt jetzt auf einem Ast. Jeder Punkt aus `through` ebenso, und er wird mit seinem Parameter ein Teilungspunkt. Kommt der Ast einem Ast aus `known` näher als `tol`, ohne dass dort ein Hinweispunkt liegt, wird er an der nächsten Stelle mit einem neuen Punkt `Junction` geteilt.

Verfolgt wird nacheinander, nicht parallel: Parallel läuft schon der Aufrufer über die Paare, und die Reihenfolge der Startpunkte legt fest, welcher Seed einen Ast definiert.

#### Sonderpunkte

Kandidaten kommen aus den Blättern mit Verdacht, aus Startpunkten mit parallelen Normalen und aus Ästen, die mit `Singular` enden. Kandidaten, die näher als `tol` beieinander liegen, werden einer. Für jeden Kandidaten p:

1. **Abstand.** Liegen die Surfaces bei p weiter als `tol` auseinander, ist p eine Engstelle, die keine Berührung ist und die das Verfolgen nicht auflöst: `NotConverged(p)`.
2. **Zweite Ordnung.** In einer Orthonormalbasis der gemeinsamen Tangentialebene ist Q = σ · II_b − II_a, mit II den zweiten Fundamentalformen und σ dem Vorzeichen von n_a · n_b. Q beschreibt, wie sich die Surfaces von p weg trennen: Ihr Abstand in Richtung x ist etwa ½ · Q(x, x) · s² im Abstand s. Mit λ₁, λ₂ den Eigenwerten von Q, |λ₁| ≤ |λ₂|, bleiben die Surfaces in Richtung des Eigenvektors i bis zum Abstand w_i = √(2 · `tol` / |λ_i|) innerhalb von `tol`. D ist die halbe Diagonale von `region.space`.
3. **Klassifikation:**

| Fall | Bedeutung | Ergebnis |
|---|---|---|
| w₁ ≥ D und w₂ ≥ D | Die Surfaces liegen im ganzen Suchbereich innerhalb von `tol` aufeinander, ohne dass ein bekannter Rand das Gebiet begrenzt | `Coincident(p)` |
| w₁ ≥ D, w₂ < D | Sie berühren sich entlang einer Kurve, die weder aus einer geschlossenen Form noch aus `known` kommt | `Tangential(p)` |
| λ₁ · λ₂ > 0 | Q ist definit: Die Surfaces trennen sich in alle Richtungen, p ist ein isolierter Berührpunkt | Punkt `Touching`. Ein geschlossener Ast, dessen Box ganz in der Kugel um p mit Radius w₂ liegt, ist ein Schnitt in einer Tiefe unter `tol` und fällt weg (Regel „Nahezu berührende Surfaces“). Endet ein Ast in p, ist das ein Widerspruch: `NotConverged(p)`. |
| λ₁ · λ₂ < 0 | Q ist indefinit: Zwei Äste kreuzen sich in p | Punkt `Junction`, siehe unten |

**Kreuzung.** Die Richtungen x mit Q(x, x) = 0 sind zwei Geraden, also vier abgehende Halbäste. Entlang x wächst der Winkel zwischen den Normalen etwa wie c · s mit c = |Q · x|; das Band, in dem die Surfaces innerhalb von `tol` liegen, ist dort etwa `tol` / (c · s) breit und so breit wie der Abstand von p bei s₀ = √(`tol` / c). Für jeden Halbast, auf dem noch kein verfolgter Ast nach p läuft (zugeordnet über den kleinsten Winkel zwischen x und der Tangente am Ende des Asts), wird bei p + s₀ · x mit dem Korrektor ein Seed gesetzt und verfolgt. Auf allen vier Halbästen endet der Ast in p, mit einer Berührzone der Länge s₀ an diesem Ende (siehe [Berührzonen](geometrie.md#beruhrzonen)). Ein Ast, der p näher als `tol` passiert, ohne dort zu enden, wird an der nächsten Stelle geteilt und endet ebenfalls in p.

#### Zusammensetzen

- **Punkte** sind die Austrittspunkte (`Boundary`), die Sonderpunkte (`Junction`, `Touching`) und die Punkte aus `through`, mit `hint`.
- **Äste:** Jede IntersectionCurve wird an ihren Teilungspunkten in `IntersectionBranch`es geteilt, alle mit derselben Curve und verschiedenem [t0, t1], `pcurve_a` und `pcurve_b` als `IntersectionPCurve` dieser Kurve, `Contact` immer `Transversal`. `deviation` ist das größte `JointFit.error` der Stücke des Fits über [t0, t1]. Ein geschlossener Ast ohne Teilungspunkt ist `Closed`.
- **Bekannte Äste** aus `known` und Äste aus den Rändern (Schritt 2 der Startpunkte) kommen mit ihrer Curve dazu.
- **Gebiete** nur nach der Regel oben, aus bekannten Rändern.
- **Reihenfolge:** Äste in der Reihenfolge ihrer Seeds und dann nach t, Punkte in der Reihenfolge, in der sie entstehen. Alles hängt nur von a, b, `region`, `hints` und `tol` ab.

Tangentiale Äste entstehen hier nicht. Ein Ast, entlang dessen sich zwei Surfaces berühren, ist numerisch schlecht konditioniert; es gibt ihn nur aus einer geschlossenen Form oder aus `known` (z. B. die Kontaktkurve eines Blends). Findet `traced` selbst eine solche Berührung, scheitert es benannt mit `Tangential`.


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

**Spans** sind bei NURBS die Knotenintervalle, bei einem Grad über `SPAN_REFERENCE_DEGREE` gleichmäßig geteilt, dazu die Stücke der Fortsetzung (siehe [Spans der NURBS](nurbs.md#spans)), bei analytischen Curves ein Viertel ihrer Periode bzw. bei einer Line der ganze Bereich, bei Surfaces das Produkt der Spans beider Richtungen (eine Plane hat eine Span-Fläche), bei prozeduralen Typen die Spans ihres Fits bzw. ihrer Basis.

### Konstanten

Definiert im Modul der geometrischen Algorithmen.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `DISTANCE_SAMPLES` | 8 | Startwerte pro Span (pro Richtung einer Span-Fläche) für die Suche nach dem kleinsten bzw. größten Abstand | Annahme: Der Abstand zweier glatter Formen hat auf einem kubischen Span nur wenige lokale Extrema, und 8 Startwerte treffen jedes Einzugsgebiet. NURBS höheren Grads teilen ihre Knotenintervalle so, dass ein Span im Mittel nicht mehr Extrema hat als ein kubischer ([Spans der NURBS](nurbs.md#spans)); der Wert gilt deshalb für jeden Grad. Zu prüfen mit den Tests (siehe [Offene Fragen](#offene-fragen)). |
| `SUBDIVISION_MAX_PAIRS` | 16.384 (2¹⁴) | Höchstzahl der Paare, die die Suche nach [Startpunkten](#startpunkte) für ein Paar von Surfaces anlegt | Schützt vor einer Unterteilung ohne Ende, wo sich die Normalenkegel bis zur Mindestgröße überlappen, z. B. entlang einer Berührung, die niemand kennt. Bemessen an Sonderpunkten: Um einen isolierten Sonderpunkt wird unterteilt, bis beide Stücke kleiner als die Mindestgröße sind, je Stück und Richtung log₂(D / Mindestgröße) Halbierungen, bei D am Rand des [Modellraums](toleranzen.md#globale-genauigkeit) (10⁶ mm) und der kleinsten Mindestgröße (10⁻⁴ mm) etwa 33, für zwei Stücke in zwei Richtungen etwa 133 Stufen. Je Stufe bleiben höchstens etwa 8 Paare, die den Punkt enthalten (er kann auf den Rändern der Hälften liegen), zusammen etwa 1.000 Paare je Sonderpunkt. Die Grenze reicht für 16 Sonderpunkte in einem Paar von Faces, mehr als ein realistisches Paar hat. Eine Berührung entlang einer Kurve braucht dagegen Paare proportional zur Länge geteilt durch die Mindestgröße und überschreitet die Grenze; das ist gewollt, denn eine solche Berührung, die weder eine geschlossene Form noch `known` liefert, scheitert ohnehin (`Tangential`). Kosten bis zum Abbruch: je Paar zwei Boxen und zwei Kegel, einige µs, zusammen unter 0,1 s; die Liste der Paare (etwa 80 Byte je Paar, 1,3 MB) wird einmal je Aufruf angelegt. Hängt vom Modellraum und von der Mindestgröße ab. |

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
    # Plane, Cylinder, Cone, Sphere oder Torus, wenn die Form innerhalb von tol einer ist, sonst RevolutionSurface mit einem Frame,
    # dessen x in die Halbebene des Profils zeigt. Vorbedingung: Die Curve liegt innerhalb von tol in einer Ebene durch die Achse,
    # oder sie ist eine Line; eine zur Achse windschiefe Line wird durch ihren Meridian ersetzt, eine Hyperbel als rationale NURBS
    # vom Grad 2 (siehe Extrusion und Revolution in der Geometrie).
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

Ab wann zwei Richtungen als gleich gelten, steht in den [Entscheidungen im Toleranzmodell](toleranzen.md#entscheidungen): wenn sie über die Ausdehnung der Form höchstens `tol` voneinander abweichen.

Der Blend faltet dagegen in der Geometrie ([Falten](geometrie.md#falten)): Ob er analytisch ist, folgt aus den Typen von Kante und Trägern und aus der Topologie, die festhält, dass die Kante auf beiden Trägern liegt. Eine zweite Entscheidung mit Toleranz, z. B. ob die Kante parallel zur Achse eines Cylinders liegt, könnte der ersten widersprechen.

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

## Eckfläche eines Blends

Füllt den Ring an einer Ecke, an der Blends mit Setback enden ([B5 im Blend](blend.md#b-geometrie)), mit einer Fläche, die an jeder Seite G1 an ihren Nachbarn anschließt. Der Ring besteht aus höchstens 2k Seiten: k Querkurven, je ein Querschnitt eines Blends (eine Parameterlinie seiner Fläche, siehe `Blended.cross` in [Falten](geometrie.md#falten)), und dazwischen Verbindungskurven auf den Faces, von denen jede entfällt, deren Enden zusammenfallen. Die Funktion ist auf diesen Fall zugeschnitten, nicht auf beliebige Löcher: Sie nutzt, dass Lage und Tangentialebene an jedem Punkt des Rands exakt bekannt sind, dass benachbarte Seiten an ihrem gemeinsamen Punkt dieselbe Tangentialebene haben (Blend und Träger schließen dort G1 an) und dass eine Ecke eine Kappe ist.

```
class CornerSide
  Curve curve                   # Die Querkurve bzw. Verbindungskurve
  f64 t0                        # Ihr Bereich im Ring
  f64 t1
  bool reversed                 # Der Ring durchläuft die Kurve von t1 nach t0
  Surface neighbor              # Die Fläche jenseits der Seite: der Blend bzw. das Face, an das G1 angeschlossen wird
  Facing facing                 # Wie die Normale von neighbor zum Material liegt; die Normale aus dem Material heraus geht ein
  PCurve on_neighbor            # curve auf neighbor, im Parameter von curve: bei einer Querkurve die Parameterlinie, bei einer
                                # Verbindungskurve die PCurve ihrer Kurve auf Fläche
end

class CornerPatch
  NurbsSurface surface          # Kubisch, ein Höhenfeld über der Ebene der Ecke (siehe unten)
  PCurve pcurves[]              # Je Seite die Kurve auf surface, im Parameter der Kurve
  f64 deviation                 # Größte gemessene Abweichung des Rands von surface, für die Toleranz der Edges

  def new(CornerSide sides[]) -> Result<CornerPatch, CornerError>
    # Vorbedingungen: mindestens drei Seiten; jede endet höchstens die Toleranz ihrer Ecke vom Anfang der nächsten entfernt;
    # die Ecke liegt links des Rings, von der Seite der Normalen der Nachbarn aus gesehen; an jedem Punkt, an dem zwei Seiten
    # zusammenstoßen, haben ihre Nachbarn dieselbe Tangentialebene. Siehe Ablauf.
  end
end

enum CornerError
  Tilted(Vec3 at)               # Eine Normale der Definition oder eines Nachbarn am Rand ist um mehr als CORNER_MAX_TILT gegen die
                                # Ebene der Ecke geneigt: Die Ecke ist kein Höhenfeld über ihr
  RingNotSimple                 # Der in die Ebene projizierte Ring schneidet sich selbst
  NotConverged                  # Der Fit erreicht die Genauigkeit nicht innerhalb von FIT_MAX_SPANS
end
```

### Ablauf

1. **Bänder.** Für jede Seite i ist C_i(s), s ∈ [0, 1], ihre Kurve in Richtung des Rings, linear auf [t0, t1] abgebildet, und N_i(s) die Normale ihres Nachbarn aus dem Material heraus bei `on_neighbor`. Das Band ist R_i(s, d) = C_i(s) + d · |C_i′(s)| · m_i(s) mit m_i = (N_i × C_i′) / |N_i × C_i′|, der Richtung in die Ecke hinein in der Tangentialebene des Nachbarn, wie [`LaneRef.inward`](orientierte-geometrie.md#methoden). Der Faktor |C_i′| gibt dem Band quer zur Seite dieselbe Länge wie entlang, passend zum Parameterraum unten.
2. **Exakte Definition: das Patch von Kato** über ein regelmäßiges n-Eck P mit Seitenlänge 1 als Parameterraum: S(p) = Σ_i R_i(s_i(p), d_i(p)) · B_i(p) mit d_i dem Abstand von p zur Geraden der Seite i, s_i = d_{i−1} / (d_{i−1} + d_{i+1}) und B_i = Π_{j≠i} d_j² / Σ_k Π_{j≠k} d_j². Es nimmt an jeder Seite die Lage und die Tangentialebene seines Bands an: Auf der Seite i ist B_i = 1, und die quadratischen Abstände lassen die übrigen B_j dort mit ihrer ersten Ableitung verschwinden. Weil benachbarte Bänder an ihrem gemeinsamen Punkt denselben Punkt und dieselbe Tangentialebene haben, sind Lage und Tangentialebene an den Ecken des Rings stetig (Kato 1991, „Generation of N-sided surface patches with holes“; Salvi, Várady, Rockwood 2014, „Ribbon-based transfinite surfaces“). An den Ecken von P sind die B_i nur als Grenzwert definiert; ausgewertet wird dort nicht, weil die Ränder selbst aus den Kurven kommen.
3. **Ebene der Ecke.** n ist die normierte Summe der Normalen N_i an den Anfängen aller Seiten, in der Reihenfolge der Seiten; o der Mittelwert dieser Punkte; e1, e2 ergänzen n zu einem rechtshändigen Frame (`Frame.new(o, n, x)` mit x der Richtung von o zum Anfang der ersten Seite, projiziert). Jeder Punkt X hat in der Ebene die Koordinaten (u, v) = ((X − o) · e1, (X − o) · e2) und die Höhe h = (X − o) · n.
4. **Höhenfeld.** Gefittet wird nur die Höhe h(u, v) als kubischer Spline über dem Rechteck, das die Projektionen der Seiten (aus ihren Boxen) umfasst; die Fläche ist S(u, v) = o + u · e1 + v · e2 + h(u, v) · n. Als NURBS: die Kontrollpunkte o + ū_i · e1 + v̄_j · e2 + h_ij · n mit ū_i, v̄_j den Greville-Abszissen der Knoten, weil ein B-Spline mit Kontrollpunkten an den Greville-Abszissen lineare Funktionen exakt wiedergibt. Daten:
   - **Inneres:** S(p) an den Knoten eines Dreiecksgitters in P, so fein, dass auf jeden Span des Fits in jeder Richtung mindestens `FIT_SAMPLES_PER_SPAN` Punkte fallen; halbiert der Fit Spans, wird das Gitter mit verfeinert.
   - **Rand:** je Seite `FIT_SAMPLES_PER_SPAN` Punkte je Span, den sie quert: die Höhe von C_i (Lage) und die Steigung aus N_i, h_u = −(N_i · e1) / (N_i · n) und h_v = −(N_i · e2) / (N_i · n) (G1). Die Gleichungen für die Steigung werden mit L multipliziert, der Diagonale des Rechtecks, damit alle Residuen Längen sind.
5. **Lösen** mit `LeastSquares` der [Numerik](numerik.md#kleinste-quadrate). Ein Kontrollpunkt, auf dessen Träger kein Datenpunkt fällt, wirkt nicht auf das Face; er wird danach so gesetzt, dass die zweiten Differenzen des Netzes bei ihm verschwinden, mit den übrigen als Randwerten (das Netz läuft dort linear weiter, die Fläche ist für ihre [Fortsetzung](geometrie.md#fortsetzung) glatt).
6. **Prüfen und verfeinern** wie beim [Fit](geometrie.md#fit): Jedes Residuum, auch das der Steigung mal L, höchstens `FIT_ACCURACY`; ein Span mit einem größeren wird halbiert, und es geht bei 4 weiter. Mehr als `FIT_MAX_SPANS` Spans: `NotConverged`. Begonnen wird mit `CORNER_START_SPANS` Spans je Richtung.
7. **Kappe prüfen.** Jede Normale N_i an den Punkten des Rands und jede Normale der Definition an den Punkten des Gitters hat mit n einen Winkel unter `CORNER_MAX_TILT`, sonst `Tilted` an dieser Stelle. Die projizierten Seiten schneiden sich nur an ihren gemeinsamen Enden (Schnitt zweier Kurven in der Ebene, siehe [Schnitt zweier Curves](#schnitt-zweier-curves)), sonst `RingNotSimple`. Diese Prüfung läuft vor dem Fit, an den Punkten des ersten Gitters, und noch einmal an denen des letzten.
8. **PCurves:** die Projektion jeder Kurve in die Ebene, (u(t), v(t)), im Parameter der Kurve. Exakt, wo die Projektion einen Typ mit demselben Parameter ergibt (Line → Line2, NurbsCurve → NurbsCurve2 aus den projizierten Kontrollpunkten mit denselben Gewichten), sonst ein Fit mit `FIT_ACCURACY` (z. B. ein Circle, dessen Projektion eine Ellipse mit verschobenem Parameter ist). `deviation` ist das größte Residuum der Lage am Rand.

Die Normale der Fläche ist S_u × S_v = n − h_u · e1 − h_v · e2 bis auf positive Faktoren, nie null und mit positiver Komponente entlang n. Das Höhenfeld ist also regulär und eindeutig über der Ebene, durch seine Bauart; Schritt 7 prüft nur, dass die exakte Definition es auch ist. Weil n aus den Normalen aus dem Material heraus gebildet ist, zeigt die Normale der Fläche ebenfalls aus dem Material heraus: Das Face bekommt `Outward`.

### Warum so

- **Exakte Definition, gespeichert als Fit**, wie bei der [BlendSurface](geometrie.md#blend) und der [IntersectionCurve](geometrie.md#intersectioncurve). Das Innere legt das Patch von Kato fest, nicht eine Energie: deterministisch, ohne Gewichte, und an jeder Seite mit genau der Tangentialebene des Nachbarn. Gespeichert wird eine `NurbsSurface`, für die alles gilt, was es für NURBS gibt: Fortsetzung, Box, Normalenkegel, Schnitte, Export.
- **Ein Höhenfeld** macht den Parameterraum eindeutig und die Fläche regulär, ohne dass das geprüft werden muss, und es reduziert den Fit auf eine skalare Funktion. Eine Ecke ist eine Kappe; was kein Höhenfeld über der gemittelten Ebene ist, ist eine Ecke, die ohnehin keine glatte Eckfläche verträgt.
- **Ein Face pro Ecke**, wie bei Kerneln.

Verworfen:

- **Eine n-seitige prozedurale Fläche als eigener Typ.** Ihr Parameterraum ist ein n-Eck, nicht das Rechteck, das `domain`, die Fortsetzung, die Bernstein-Formen für Box und Kegel und die PCurves voraussetzen; jede dieser Stellen bräuchte einen zweiten Weg. Die exakte Definition ist hier dieselbe Art Patch, aber nur als Ziel des Fits.
- **Setback-Split in Vierecke** nach Várady und Rockwood. Exakt darstellbar, aber 2k Faces pro Ecke mit glatten Edges dazwischen, und G1 zwischen den inneren Vierecken verlangt eigene Konstruktionen an der Mitte.
- **Eine Plate-Fläche mit minimaler Energie.** Das Innere hinge von einer Energie und ihren Gewichten ab, und Rand und Tangenten wären nur Nebenbedingungen einer Minimierung statt exakt vorgegebener Bänder.
- **Das Patch von Charrot und Gregory** statt Kato. Es mischt Interpolanten an den Ecken des Rings und braucht dort verträgliche Twists, also gemischte zweite Ableitungen der Nachbarn, die bei einer Querkurve und einer Verbindungskurve nicht zueinander passen; Gregory behebt das mit rationalen Korrekturen. Kato mischt die Bänder der Seiten und braucht an den Ecken nur die gemeinsame Tangentialebene, die der Blend garantiert.

### Kosten

Mit n Seiten und m Spans je Richtung des Fits: Das Gitter hat etwa (`FIT_SAMPLES_PER_SPAN` · m)² Punkte, jeder kostet n Bänder (eine Auswertung von Kurve und Normale des Nachbarn je Band) und O(n²) für die B_i. Der Fit ist ein dünn besetztes Problem kleinster Quadrate mit (m + 3)² Unbekannten; bei m = 8 und n = 6 sind das etwa 4.000 Punkte, 24.000 Bänder und 121 Unbekannte, einige ms, einmal je Ecke. Allokationen: das Gitter und das System, einmal je Fit.

### Konstanten

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `CORNER_MAX_TILT` | 75° (5π/12) | Größter Winkel einer Normale der Ecke gegen die Normale n ihrer Ebene | Die Steigung des Höhenfelds ist der Tangens dieses Winkels, bei 75° etwa 3,7. Darüber wird der Fit steil, seine Spans müssen klein werden, und die Gleichungen für die Steigung werden schlecht konditioniert (1 / (N · n) wächst gegen unendlich). Eine Würfelecke liegt bei 54,7° (arccos(1/√3)), eine Ecke mit vier Kanten an einer flachen Pyramide darunter; eine Ecke, deren Nachbarn sich um mehr als 150° gegeneinander neigen, ist eine Schneide und keine Kappe. Hängt nicht vom Maßstab ab. |
| `CORNER_START_SPANS` | 4 | Spans je Richtung, mit denen der Fit der Eckfläche beginnt | Eine Eckfläche ist eine glatte Kappe zwischen n ≤ 2k Seiten; vier kubische Spans geben jeder Seite und dem Inneren Freiheit, bevor die Verfeinerung nach Fehler übernimmt. Weniger hieße fast immer einen zusätzlichen Durchlauf, mehr unnötige Unbekannte bei kleinen Ecken. |

## Offene Fragen

- Unterteilung entlang eines bekannten tangentialen Asts (z. B. zwei Faces, die sich entlang einer Edge aus `known` berühren): Die Normalenkegel überlappen sich dort bis zur Mindestgröße, und die Zahl der Paare wächst mit der Länge des Asts geteilt durch die Mindestgröße. Offen, wie die Umgebung des bekannten Asts aus dem Test der Kegel herausgenommen wird; bis dahin begrenzt `SUBDIVISION_MAX_PAIRS`.
- Ob `DISTANCE_SAMPLES` reicht, insbesondere für prozedurale Typen. Eine Frage an die Tests. Für NURBS hohen Grads sorgt die Teilung der Spans dafür, dass die Annahme dieselbe bleibt wie für kubische.
- `Curve.on_plane` für prozedurale Curves (IntersectionCurve, SurfaceCurve, OffsetCurve): Es gibt keinen prozeduralen Typ von PCurve außer der IntersectionPCurve.
