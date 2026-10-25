# Geometrie

Die Geometrie beschreibt die Form: Kurven und Flächen und ihre Auswertung in ihrer eigenen Parametrisierung. Sie weiß nichts von Topologie. Welche Geometrie zu welchem Topologie-Objekt gehört, speichert die [Topologie](topologie.md#zuordnung-zur-geometrie). Zur Einordnung in die Schichten siehe [Schichtenmodell](schichtenmodell.md#geometrie).

## Klassen

| Klasse | Abbildung | Bedeutung | Gehört in der Topologie zu |
|---|---|---|---|
| Surface | (u, v) → (x, y, z) | Fläche im Raum | Face |
| Curve | t → (x, y, z) | Kurve im Raum | Edge |
| PCurve | t → (u, v) | Kurve im Parameterraum einer Surface, derart dass Surface(PCurve(t)) = Curve(t) für jedes t im Bereich [`t0`, `t1`] der Edge, innerhalb der Toleranz der Edge (siehe [Parametrisierung der PCurve](#parametrisierung-der-pcurve)). Die Surface ist die des Faces der Lane, die Curve die der Edge der Lane. | Lane |
| Point | (x, y, z) | Punkt im Raum | Vertex |

Die PCurve selbst kennt weder Surface noch Curve, sie ist nur eine Kurve in der Ebene (u, v). Welche Surface und welche Curve zu ihr gehören, ergibt sich erst aus der Topologie über ihre Lane. Ausnahme ist die [IntersectionPCurve](#intersectioncurve), die eine Seite einer Schnittkurve ist. Umgekehrt hält die [Kurve auf Fläche](#kurve-auf-flache) eine PCurve zusammen mit ihrer Surface und ist dadurch eine Curve.

## Darstellung

**Entscheidung:** `Surface`, `Curve` und `PCurve` sind geschlossene Enums mit Daten. Jede Variante ist eine eigene Klasse, die einen gemeinsamen Trait der Geometrie implementiert (`SurfaceEval`, `CurveEval`, `PCurveEval`). Die Enums implementieren den Trait ebenfalls, indem sie mit einem einzigen `match` an die Variante weitergeben.

```
enum Surface
  Plane(Plane)
  Cylinder(Cylinder)
  Cone(Cone)
  Sphere(Sphere)
  Torus(Torus)
  Nurbs(Shared<NurbsSurface>)
  Extrusion(Shared<ExtrusionSurface>)
  Revolution(Shared<RevolutionSurface>)
  Blend(Shared<BlendSurface>)
  Offset(Shared<OffsetSurface>)
end

enum Curve
  Line(Line)
  Circle(Circle)
  Ellipse(Ellipse)
  Nurbs(Shared<NurbsCurve>)
  Intersection(Shared<IntersectionCurve>)
  OnSurface(Shared<SurfaceCurve>)
  Offset(Shared<OffsetCurve>)
end

enum PCurve
  Line2(Line2)
  Circle2(Circle2)
  Ellipse2(Ellipse2)
  Nurbs2(Shared<NurbsCurve2>)
  Intersection(IntersectionPCurve)
end

trait SurfaceEval
  def eval(f64 u, f64 v) -> Vec3
    # Für alle u und v definiert. In einer periodischen Richtung wiederholt sich die Fläche, siehe Periodische Flächen.
  end
  def periods -> (f64?, f64?)
    # Periode in u und in v, leer, wenn die Richtung nicht periodisch ist. Cylinder: (2π, leer), Torus: (2π, 2π), Spindeltorus: (2π, leer), Plane: (leer, leer).
  end
  # Weitere Methoden (Ableitungen, Normale, Parameterbereich, Pole): offen
end

trait CurveEval
  def eval(f64 t) -> Vec3
  def period -> f64?
    # Periode einer geschlossenen Kurve (Circle, Ellipse, periodische NURBS), sonst leer
  end
  # Weitere Methoden: offen
end

trait PCurveEval
  def eval(f64 t) -> Vec2
  def period -> f64?
    # Periode einer geschlossenen PCurve (Circle2, Ellipse2, periodische Nurbs2), sonst leer
  end
  def shifted(Vec2 d) -> PCurve
    # Dieselbe Kurve, um d verschoben. Für das Ausrichten auf periodischen Surfaces, siehe Periodische Flächen.
  end
  # Weitere Methoden: offen
end
```

Gespeichert, von der Topologie referenziert und an die oberen Schichten weitergegeben wird immer das Enum. Der Trait vereinheitlicht nur die Methoden, die ein einzelnes Objekt betreffen.

Warum:

- **Die oberen Schichten fügen Operationen hinzu, keine Typen.** Projektion, Schnitte, Annäherung, Erkennen von Formen liegen über der Geometrie und brauchen den konkreten Typ. Mit dem Enum ist das ein `match` in der oberen Schicht (als [Extension](pseudocode.md#extensions)), ohne dass die Geometrie davon weiß. Mit einem Trait-Objekt bliebe der oberen Schicht nur ein Downcast.
- **Operationen auf zwei Objekten**: Ein Schnitt hängt vom Typ beider Partner ab. Mit dem Enum steht die Unterscheidung an einer Stelle, jedes ungeordnete Paar ist einmal implementiert (siehe [Geometrische Algorithmen](geometrische-algorithmen.md#schnitt-zweier-surfaces)).
- **Vollständigkeit**: Bei einem `match` ohne Platzhalter meldet der Compiler jede Stelle, die einen neuen Typ noch nicht behandelt.

Verworfen: **offener Trait für Fremdgeometrie und Formeln.** Manche Kernel lassen die Anwendung Callbacks für unbekannte Typen registrieren (Foreign Geometry), andere werten Kurven und Flächen aus symbolischen Ausdrücken aus (Laws). Beides gibt es, weil die Kunden dieser Kernel den Kernel nicht ändern können. Wir sind unser eigener Kunde: Ein neuer Typ ist eine neue Variante mit allem, was dazugehört. Gegen einen offenen Trait sprechen drei Dinge. Callbacks brechen den [Determinismus](numerik.md#determinismus), weil wir die Mathematik der Anwendung nicht kontrollieren. Boxen, Krümmungsschranken für Offsets, Perioden und Pole bekämen nur generische Näherungen statt der Garantien, die die Traits versprechen. Und ein Modell mit Fremdgeometrie wäre ohne die Anwendung nicht ladbar. Formeln ließen sich deterministisch auswerten, aber jede Fläche, die wir brauchen, beschreiben wir besser als Typ mit benannten Parametern als durch einen Ausdruck.

## Typen

| Klasse | Analytisch | NURBS | Prozedural |
|---|---|---|---|
| Surface | Plane, Cylinder, Cone, Sphere, Torus | NurbsSurface | ExtrusionSurface, RevolutionSurface, BlendSurface, OffsetSurface |
| Curve | Line, Circle, Ellipse | NurbsCurve | IntersectionCurve, SurfaceCurve, OffsetCurve |
| PCurve | Line2, Circle2, Ellipse2 | NurbsCurve2 | IntersectionPCurve |

**Regel: Analytisch, wenn möglich.** Ist das Ergebnis einer Konstruktion ein analytischer Typ, wird es als dieser Typ erzeugt, nie als NURBS oder prozedural. Dieselbe Form ergibt so immer denselben Typ, und Algorithmen, die nach einem Typ fragen (z. B. Schnitte in geschlossener Form, Erkennen von Bohrungen), finden ihn. Beispiele:

| Konstruktion | Ergebnis |
|---|---|
| Extrusion einer Linie | Plane |
| Extrusion eines Kreises senkrecht zu seiner Ebene | Cylinder |
| Revolution einer Linie | Plane, Cylinder oder Cone, je nach Lage zur Achse |
| Revolution eines Kreisbogens mit Mittelpunkt auf der Achse | Sphere |
| Revolution eines Kreisbogens mit Mittelpunkt in einer Ebene mit der Achse | Torus |
| Rolling Ball mit konstantem Radius zwischen zwei Planes | Cylinder |
| Rolling Ball mit konstantem Radius an einer Kreiskante um eine Achse (Plane, Cylinder, Cone, Sphere, Torus um dieselbe Achse) | Torus, auch Apple; Sphere, wenn die Kugelmitte auf der Achse liegt |
| Chamfer mit konstanten Abständen zwischen zwei Planes | Plane |
| Chamfer mit konstanten Abständen an einer Kreiskante um eine Achse | Cone |
| Offset von Plane, Cylinder, Cone, Sphere, Torus | derselbe Typ, versetzt bzw. mit geändertem Radius |
| Offset von Line, Circle in einer Ebene | Line bzw. Circle |
| Offset einer Extrusion bzw. Revolution | Extrusion bzw. Revolution des versetzten Profils |
| Offset eines Blends mit kreisförmigem Querschnitt um t | Blend zwischen den um t versetzten Nachbarn mit dem um t verringerten Verlauf des Radius, dieselben Mitten |
| Offset eines Offsets | Offset der Basis um die Summe |

Ob eine Konstruktion einen analytischen Typ ergibt, ist oft eine Entscheidung mit Toleranz (z. B. „Linie parallel zur Achse“). Sie liegt deshalb in den [geometrischen Algorithmen](geometrische-algorithmen.md#erzeugen-von-geometrie), nicht hier.

Nicht analytisch bei uns sind z. B. Hyperboloid (Revolution einer zur Achse windschiefen Linie), Rotationsellipsoid und elliptischer Zylinder. Sie werden als Extrusion bzw. Revolution dargestellt.

**Keine Parabel und Hyperbel.** Sie entstehen als Schnitt einer Plane mit einem Cone und sind bei uns eine [IntersectionCurve](#intersectioncurve), also exakt, nur ohne eigenen Typ. Manche Kernel haben sie ebenfalls nicht; andere haben sie, weil STEP sie hat. Beim Import werden beide exakt als rationale NURBS vom Grad 2 dargestellt, es geht nichts verloren. Ein analytischer Typ ist teuer, weil jede Paarung mit jedem anderen analytischen Typ eine geschlossene Form für Schnitt, PCurve und Projektion braucht; mit fünf analytischen Surfaces sind das 15 Paare, mit sechs 21. Analytische Typen bleiben deshalb auf die beschränkt, die Algorithmen erkennen müssen (Bohrungen, Wellen, ebene Flächen) oder die Skizzen liefern (Ellipse).

**Der Torus schließt Apple und Lemon ein.** Ein Torus entsteht, wenn ein Kreis mit Radius r um eine Achse im Abstand R von seinem Mittelpunkt rotiert. Ist R kleiner als r, schneidet der Kreis die Achse, und die Fläche durchdringt sich selbst, aber nur in den zwei Punkten auf der Achse. Sie zerfällt in zwei Teile: den äußeren (Apple, von der Hälfte des Kreises, die von der Achse weg zeigt) und den inneren (Lemon, von der Hälfte, die über die Achse hinausragt). Mathematisch heißt das Ganze Spindeltorus. In v ist die Fläche dann nicht periodisch, sondern auf diesen Bogen beschränkt, dessen Enden die beiden [Pole](#pole) auf der Achse sind, wie bei der Sphere, die nur in u periodisch ist.

| Fall | Form | Wo er entsteht |
|---|---|---|
| R > r | Ring | Verrundung einer Bohrungskante |
| R = r | Ring, dessen Loch sich zu einem Punkt schließt | Grenzfall, der Punkt ist ein Pol |
| 0 < R < r | Apple | Verrundeter Stift: Radius 10, Verrundung 8 ergibt R = 2, r = 8. Ebenso ein Offset nach außen, der r über R hebt, also Aushöhlen oder Aufdicken |
| R < 0 und \|R\| < r | Lemon | Revolve eines Bogens, dessen Kreis die Achse schneidet: Spindel, Knauf, Linse |

Der verrundete Stift ist der wichtige Fall: Jede Verrundung einer konvexen Kreiskante mit einem Radius über der Hälfte des Kantenradius ist ein Apple. Ein Torus, der nur R > r könnte, wäre für Verrundungen unbrauchbar.

## Vergleich mit anderen Kerneln

PCurves: Manche Kernel speichern sie nur als 2D-B-Curves und nur, wo nötig; andere speichern 2D-B-Splines, explizit oder implizit berechnet; wieder andere haben die volle 2D-Familie. Unsere fünf Varianten liegen dazwischen. Eine analytische Kurve auf einer gekrümmten analytischen Fläche hat meist keine analytische PCurve: Die Ellipse aus Plane ∩ Cylinder ist auf dem Cylinder eine Sinuskurve in (u, v). Dort wird mit `Nurbs2` gefittet, mit demselben Parameter (siehe [Parametrisierung der PCurve](#parametrisierung-der-pcurve)), wie bei anderen Kerneln.

Ein prozeduraler Typ ist billig (eval, Ableitungen, Normale, Box, Perioden, `transformed`, eine Offset-Regel; Schnitte laufen generisch über den Tracer), ein analytischer teuer (siehe oben). Deshalb wenig analytisch, exakt prozedural.

### Bewusst nicht vorhanden

| Typ | Warum nicht |
|---|---|
| Bézier | Sonderfall von NURBS mit einem Span |
| Trimmed Curve, Composite Curve | Die Edge trägt `t0` und `t1`, eine Kette ist eine Kette von Edges. Wegen [Keine Knicke](#keine-knicke) ist jeder Knick ohnehin eine Edge |
| Rechteckig beschnittene Fläche | Das Face begrenzt über seine Loops |
| Polyline | Kette von Line-Edges, aus demselben Grund |
| Parabel, Hyperbel | IntersectionCurve von Plane und Cone, siehe [Typen](#typen) |
| Helix | `Line2` auf einem Cylinder oder Cone, siehe [Kurve auf Fläche](#kurve-auf-flache) |
| Elliptischer Cylinder und Cone | Extrusion einer Ellipse bzw. NURBS |
| Fremdgeometrie, Formeln | Siehe [Darstellung](#darstellung) |
| Polygonnetz als Face-Geometrie | Ein anderes Modell ohne (u, v). Facettenmodelle bleiben außerhalb des Kernels |

## Invarianten

### Unveränderlich und geteilt

**Geometrie-Objekte sind unveränderlich.** Ändern heißt: ein neues Objekt bauen und es über die World austauschen (z. B. `world.lane_mut!(l).set_pcurve!(p)`). So läuft jede Änderung über die World, die ihre Invarianten prüfen kann.

**Geometrie wird geteilt.** Ein Geometrie-Objekt kann von mehreren Stellen verwendet werden, z. B. von mehreren Topologie-Objekten oder von anderer Geometrie: Eine IntersectionCurve verweist auf ihre zwei Surfaces, eine Kurve auf Fläche auf ihre Surface, eine Extrusion auf ihr Profil, ein Blend auf seine beiden Nachbarn und seine Kante, ein Offset auf seine Basis. Geteilt wird über Referenzen, nicht über Kopien. Weil die Objekte unveränderlich sind, ist das gefahrlos.

**Entscheidung:** Geteilt wird innerhalb der Enums. Jede Variante, die Daten auf dem Heap hat (NURBS und alle prozeduralen Typen), trägt ihre Klasse als [`Shared<T>`](pseudocode.md#attribute). Die analytischen Varianten sind klein und werden kopiert. `IntersectionPCurve` verweist selbst nur geteilt auf ihre IntersectionCurve und braucht deshalb kein `Shared`. Ein `Surface`, `Curve` oder `PCurve` zu klonen ist damit immer billig, und Attribute und Parameter schreiben einfach den Enum-Typ (z. B. `Surface surface`), ohne `Shared`. Methoden, deren Ergebnis auf `self` verweist (z. B. `offset`, `extrude`, `intersect`), klonen dafür `self`.

Ein [Cache](cache.md) an einem Geometrie-Objekt ist erlaubt, wenn er kein Ergebnis ändert und deterministisch ist.

### Keine Knicke

**Jede Surface und jede Curve ist G1.** Ein Knick wird immer als Edge dargestellt, nie innerhalb einer Geometrie. Ein importierter NURBS mit Knick (Knoten der Vielfachheit p, siehe [NURBS](#nurbs)) wird beim Import an der Knickstelle in mehrere Faces bzw. Edges geteilt.

Warum: Die Normale ist dann überall definiert, außer an Polen. Offsets haben keine Lücken oder Überlappungen an Knicken, und Algorithmen brauchen keine Sonderfälle für Knicke innerhalb einer Fläche.

### Pole

Eine Surface kennt ihre Pole (z. B. die Pole einer Sphere, die Spitze eines Cone, die beiden Punkte eines Spindeltorus auf der Achse, eine zu einem Punkt zusammengezogene Reihe von Kontrollpunkten eines NURBS) und liefert dort die Normale als Grenzwert, statt sie numerisch aus einer Ableitung der Länge null zu berechnen.

## Parametrisierung der PCurve

**Entscheidung:** Die PCurve einer [Lane](topologie.md#lane) hat dieselbe Richtung und denselben Parameter wie die Curve ihrer [Edge](topologie.md#edge). Das ist eine Invariante, kein optionales Merkmal.

- **Richtung:** Die PCurve läuft in Richtung der Edge, nicht in Laufrichtung der Lane. Beide PCurves einer Edge laufen also wie die Curve, unabhängig von `direction`.
- **Parameter:** Für jeden Parameter t im Bereich [`t0`, `t1`] der Edge gilt: `surface(pcurve(t))` liegt höchstens die Toleranz der Edge von `curve(t)` entfernt. Die PCurve ist über denselben Bereich [`t0`, `t1`] definiert.

Exakt gleich kann der Parameter im Allgemeinen nicht sein, z. B. lässt sich ein Kreis auf einer NURBS-Fläche nicht exakt als Surface ∘ PCurve mit der Parametrisierung des Kreises darstellen. Deshalb gilt die Gleichheit innerhalb der Toleranz der Edge (siehe [Toleranzmodell](toleranzen.md#topologie-sagt-dass-toleranz-sagt-wie-genau)). Die Bedingung ist strenger als „liegen nah beieinander“, denn auch die Parameter müssen zueinander passen.

Begründung:

- Ein Parameter t bezeichnet überall denselben Punkt der Edge: auf der Curve in 3D und auf jeder PCurve in (u, v). Methoden wie `lane_tangent(LaneId, f64 t)` der [orientierten Geometrie](schichtenmodell.md#orientierte-geometrie) sind damit eindeutig.
- Zwischen 3D und (u, v) wechselt man ohne Projektion: Zu `curve(t)` gehört `pcurve(t)`.
- `check_geometry` wertet Curve und Surface ∘ PCurve an denselben Parametern aus und vergleicht die Punkte. Projektionen sind dafür nicht nötig.
- Die PCurve bleibt beim Umdrehen einer Shell unverändert, weil sie der Edge folgt und nicht der Lane (siehe [Umdrehen einer Shell](topologie.md#umdrehen-einer-shell)). `direction` wird von der orientierten Geometrie angewendet, in 3D wie in (u, v).

Preis: Wer eine Edge erzeugt, muss die PCurves passend parametrisieren. Gelingt das nicht genau genug, wird die Toleranz der Edge erhöht. Der Aufwand fällt einmal beim Erzeugen an statt bei jeder Verwendung. Bei Schnittkurven entfällt er: Die [IntersectionCurve](#intersectioncurve) liefert Curve und beide PCurves mit demselben Parameter.

Verworfene Alternativen:

- **PCurve in Laufrichtung der Lane.**
- **Eigener Parameter der PCurve, nur geometrische Nähe.**
- **Gleicher Parameter als optionales Merkmal.**

## Periodische Flächen

Periodische Flächen (Cylinder, Cone, Sphere, Torus, periodische NURBS) haben keine Naht-Edges (siehe [Topologie](topologie.md#keine-naht-edges-bei-periodischen-flachen)). Die Folgen für die Parametrisierung:

- **Der Parameter ist unbeschränkt.** In einer periodischen Richtung mit Periode P gilt `surface(u + P, v) = surface(u, v)` für alle u. `eval` nimmt u modulo P in den Bereich, in dem die Fläche definiert ist (bei NURBS in den Knotenbereich). (u, v) und (u + P, v) bezeichnen denselben Punkt. Mathematisch ist die Parameterebene die universelle Überlagerung der Fläche.
- **Eine PCurve springt nicht.** Innerhalb einer PCurve läuft u durchgehend, auch über die Naht der Parametrisierung hinweg: Ein Bogen von 270° über 0° nach 90° auf einem Zylinder läuft von u = 4,71 über 6,28 nach 7,85, nicht zurück auf 0. Wer eine PCurve erzeugt, entrollt sie: Das Verfolgen einer [Schnittkurve](#intersectioncurve) schreibt u fort, statt es nach jedem Schritt in [0, P) zu holen; `uv_a` und `uv_b` der Guide sind entrollt.
- **Die PCurves eines Loops bilden in (u, v) eine Kette.** Jede Lane endet dort, wo die nächste beginnt, exakt, nicht modulo P. Weil dieselbe Kurve unendlich viele Darstellungen hat (um Vielfache von P verschoben), richtet `align_loop` der [geometrischen Algorithmen](geometrische-algorithmen.md#ausrichten-eines-loops) die PCurves aneinander aus, bevor ein Face angelegt wird: Jede PCurve wird als Ganzes um das Vielfache von P verschoben, das sie an die vorige anschließt, und der Loop so normiert, dass der Anfang seiner ersten Lane in [0, P) liegt. `check_geometry` prüft die Kette mit der Toleranz der Vertices.
- **Ein Loop muss in der Ebene nicht geschlossen sein.** Die Kreise eines Zylindermantels enden um P neben ihrem Anfang. Die Windungszahl (Ende minus Anfang geteilt durch P, ganzzahlig, je periodischer Richtung) liefert `LoopRef.winding`. Ein Loop mit Windungszahl 0 ist geschlossen; ±1 windet einmal um die Fläche. Ein Face kann sich in u über mehr als eine Periode erstrecken (ein Streifen zwischen zwei Helices über fünf Umdrehungen).
- **Die Region eines Face ist periodisch.** Was dazugehört, entscheidet der [Punkt-im-Face-Test](face-algorithmen.md#punkt-im-face) mit einem Bezugspunkt und den um Vielfache von P verschobenen Kopien der Loops. Tessellierung und Massenberechnung arbeiten je Face im entrollten Bereich und werten mit u modulo P aus.

Für Kurven gilt dasselbe in einer Richtung: Ein Circle ist für alle t definiert, `period` ist 2π, eine Ring-Edge hat `t0` und `t1 = t0 + 2π`.

Warum so und nicht anders:

| Variante | Warum verworfen |
|---|---|
| **PCurves an der Naht teilen** (u bleibt in [0, P), eine kreuzende PCurve wird zu Stücken) | Eine zusammengesetzte PCurve ist eine Naht durch die Hintertür: Jeder Algorithmus auf PCurves sieht die Stücke. Genau das, was „keine Naht-Edges“ vermeiden soll. |
| **Ein Fenster [u₀, u₀ + P) pro Face** | Deckt Mäntel und Kappen, aber kein Face, das sich über mehr als eine Periode erstreckt (Gewindeflanke). |
| **Naht-Edges** | Vereinfacht Punkt im Face und Tessellierung und verteuert alles andere: Jede Schnittkurve wird an der Naht geteilt, Nahtvertices und entartete Edges an Polen tragen Namen ohne Bedeutung, die Topologie hängt davon ab, wo u = 0 liegt, und Stücke eines Kreises tauschen, wenn die Naht wandert (siehe [Topologie](topologie.md#keine-naht-edges-bei-periodischen-flachen)). |

## Prozedurale Geometrie

Prozedurale Geometrie ist durch eine Vorschrift definiert, nicht durch Kontrollpunkte: ein Schnitt zweier Surfaces, ein Offset, eine Extrusion. Sie ist exakt, wo eine NURBS-Darstellung nur angenähert wäre.

Eine prozedurale Geometrie darf die Solver der [Numerik](schichtenmodell.md#numerik) verwenden, um ihre eigene Definition auszuwerten (z. B. ein Newton-Verfahren, das einen Punkt auf beide Surfaces einer Schnittkurve zieht). Das ist ihr eigenes `eval`, keine Projektion. Die numerischen Verfahren selbst bleiben in der Numerik, damit kein Solver doppelt gebaut wird.

### IntersectionCurve

Schnittkurve zweier Surfaces. Die Definition ist der exakte Schnitt. Die Führung legt fest, welcher Ast gemeint ist und welcher Parameter zu welchem Punkt gehört. Erzeugt wird sie von den [geometrischen Algorithmen](geometrische-algorithmen.md#schnitt-zweier-surfaces) beim Verfolgen eines Asts.

Ausgewertet wird über einen gemeinsamen Fit von Curve und beiden PCurves, der beim ersten Auswerten gebaut und dann behalten wird ([Cache](cache.md)).

```
class IntersectionCurve
  Surface a                     # Geteilt, nicht kopiert (siehe Unveränderlich und geteilt)
  Surface b
  Guide guide
  f64? touch_zone_start         # Länge der Zone am Anfang, in der sich a und b berühren. Leer: Sie schneiden sich dort.
  f64? touch_zone_end           # Ebenso am Ende
  Cache<JointFit> fit

  def eval(f64 t) -> Vec3
    # Punkt der Curve bei t, aus dem Fit
    fit.get_or_build(build_fit).curve.eval(t)
  end

  def uv_a(f64 t) -> Vec2
    # (u, v) auf a bei t, aus dem Fit. Grundlage der PCurve auf a.
    fit.get_or_build(build_fit).pcurve_a.eval(t)
  end

  def uv_b(f64 t) -> Vec2
    # Ebenso auf b
    fit.get_or_build(build_fit).pcurve_b.eval(t)
  end

  def exact(f64 t) -> GuidePoint
    # Exakter Punkt des Schnitts bei t mit (u, v) auf a und auf b. Der Punkt der Führung bei t wird mit einem Solver
    # der Numerik auf beide Surfaces gezogen, in der Ebene senkrecht zur Führung. In einer Berührzone wird stattdessen
    # der Fußpunkt der Führung auf a genommen, weil der Schnitt dort nicht genauer als die Toleranz definiert ist.
    # Für Prüfungen (z. B. check_geometry) und zum Bauen des Fits.
  end

  def swapped -> IntersectionCurve
    # Dieselbe Kurve mit vertauschten Rollen von a und b. Parameter, Führung und Zonen bleiben gleich.
  end

  def build_fit -> JointFit
    # Fittet Curve und beide PCurves gemeinsam durch die exakten Punkte (exact), siehe Fit unten
  end
end

class Guide
  GuidePoint points[]           # Beim Verfolgen gefundene Punkte, geordnet entlang des Asts. uv_a und uv_b entrollt, siehe Periodische Flächen.
  f64 params[]                  # Parameter t je Punkt, aufsteigend

  def at(f64 t) -> GuidePoint
    # Punkt der Führung bei t, zwischen den Punkten interpoliert. Wie interpoliert wird: offen.
  end
end

value class GuidePoint
  Vec3 position
  Vec2 uv_a
  Vec2 uv_b
end

class JointFit
  NurbsCurve curve
  NurbsCurve2 pcurve_a          # Gleicher Knotenvektor und Parameter wie curve
  NurbsCurve2 pcurve_b
  f64 error                     # Größte gemessene Abweichung des Fits vom exakten Schnitt
end

class IntersectionPCurve implements PCurveEval
  # Eine Seite einer IntersectionCurve, als PCurve auf der Surface dieser Seite
  Shared<IntersectionCurve> curve   # Dieselbe Kurve wie in der Curve, geteilt
  Side side
  Vec2 shift                        # Verschiebung um Vielfache der Perioden der Surface, vom Ausrichten (siehe Periodische Flächen).
                                    # Steht hier und nicht in der Kurve, weil zwei Lanes derselben Schnittkurve auf derselben Surface
                                    # verschieden ausgerichtet sein können.

  def eval(f64 t) -> Vec2
    match side
      A -> curve.uv_a(t) + shift
      B -> curve.uv_b(t) + shift
    end
  end
end

enum Side
  A
  B
end
```

Warum prozedural mit Fit-Cache:

- **PCurves mit demselben Parameter ohne Aufwand.** Jeder exakte Punkt liefert 3D und (u, v) auf beiden Surfaces gleichzeitig. Curve und PCurves werden gemeinsam gefittet und erfüllen die [Parametrisierung der PCurve](#parametrisierung-der-pcurve) von selbst.
- **Nur auswerten, was gebraucht wird.** Ein Fit entsteht erst beim ersten Auswerten. Wer nur die Führung braucht (z. B. die Anzeige beim Ziehen einer Verrundung), baut keinen.
- **Weiterführen.** Die Definition bleibt erhalten. Muss eine Kurve über ihr Ende hinaus verlängert werden (z. B. bei Verrundungen), wird weiter verfolgt, und es entsteht eine längere IntersectionCurve derselben Surfaces statt eines zweiten Fits neben dem ersten.
- **Schnelle Auswertung.** Nach dem ersten Zugriff kostet `eval` so viel wie ein NURBS.

Preis: `eval` weicht vom exakten Schnitt um `JointFit.error` ab, höchstens um [`FIT_ACCURACY`](toleranzen.md#genauigkeit-von-naherungen). Diese Abweichung geht in die Toleranz der Edge ein.

**Berührzonen:** Wo sich die Surfaces berühren, sind ihre Normalen parallel und der Solver schlecht konditioniert. Ein Ast wird deshalb an jeder Stelle geteilt, an der die Surfaces sich berühren (siehe [Ergebnis](geometrische-algorithmen.md#ergebnis)), und eine Zone an seinem Ende sagt, wie weit dort nur der Fußpunkt der Führung gilt.

### Kurve auf Fläche

Eine Curve, die durch eine PCurve auf einer Surface definiert ist: `surface(pcurve(t))`. Sie liegt exakt auf ihrer Surface. Kernel nennen das SP-Curve, STEP `pcurve`.

```
class SurfaceCurve implements CurveEval
  Surface surface               # Geteilt, nicht kopiert (siehe Unveränderlich und geteilt)
  PCurve pcurve                 # In (u, v) von surface, entrollt (siehe Periodische Flächen)

  def eval(f64 t) -> Vec3
    surface.eval(pcurve.eval(t))
  end

  def derivative(f64 t) -> Vec3
    # Kettenregel: S_u·u' + S_v·v'. Die zweite Ableitung braucht die zweiten Ableitungen der Surface.
  end

  def period -> f64?
    # Die Periode der PCurve, wenn sie geschlossen ist, sonst leer
  end

  def box(f64 t0, f64 t1) -> Box3
    # surface.box(pcurve.box(t0, t1)), konservativ
  end
end
```

**Die Lane auf der definierenden Surface trägt die PCurve selbst.** Sie erfüllt die [Parametrisierung der PCurve](#parametrisierung-der-pcurve) exakt, mit Fehler null. Die PCurve der Lane auf der anderen Seite der Edge liefert, wer die Edge erzeugt: exakt, wenn die andere Surface die Kurve ebenfalls als Parameterlinie enthält (die beiden Stücke eines geteilten Face haben dieselbe Surface, ein Sweep entlang einer Helix hat die Helix als Parameterlinie), sonst als Fit mit demselben Parameter aus den bekannten (u, v) auf der anderen Surface, wie bei der IntersectionCurve.

Wofür:

- **Helix.** Eine `Line2` auf einem Cylinder. Das ist kein Fit, sondern exakt: eval ist der Cylinder an einer linear laufenden Stelle, die Geschwindigkeit ist konstant, die Bogenlänge linear im Parameter. Dank der unbeschränkten Parameter sind fünf Windungen u von 0 bis 10π ohne Teilung an einer Naht. Dieselbe Konstruktion liefert die konische Spirale als `Line2` auf einem Cone, die Helix mit variabler Steigung als `Nurbs2` auf dem Cylinder und die zum Ring gebogene Feder als `Line2` auf einem Torus. Gewinde und Federn sind Sweeps entlang solcher Kurven.
- **Projektion auf ein Face.** Split Face, Project Curve, Wrap: Die Projektion einer Skizze auf eine gekrümmte Surface ergibt eine PCurve (im Allgemeinen ein `Nurbs2`-Fit), und die Kurve liegt dann exakt auf dem Face. Wie genau die Projektion ist, ist eine Toleranz der Operation, kein Fehler der Geometrie. Eine Projektion ohne Einprägen ist ein `Curve`-Objekt und kein Body (siehe [Topologie](topologie.md#projektion-ohne-imprint)).
- **Kontaktkurven von Verrundungen.** Blend und Nachbarfläche berühren sich tangential, der Tracer wäre dort schlecht konditioniert. Die Kontaktkurve ist eine Parameterlinie des Blends, siehe [Offene Fragen](#offene-fragen).
- **Import.** Eine Edge, deren 3D-Kurve nicht innerhalb der Toleranz zu ihren PCurves passt (Kernel erlauben das), wird als Kurve auf Fläche einer Seite neu definiert. Diese Seite ist dann exakt, die andere bekommt einen Fit, und die Toleranz der Edge wächst nur um den Fehler des Fits. Damit stellt der Import die Parametrisierung der PCurve her, ohne die 3D-Kurve zu fitten.

**Analytisch, wenn möglich** gilt auch hier: `PCurve.on` in den [geometrischen Algorithmen](geometrische-algorithmen.md#erzeugen-von-geometrie) faltet eine `Line2` auf einer Plane zur Line, eine `Line2` mit konstantem v auf einem Cylinder zum Circle usw. Eine Kurve auf Fläche hat deshalb nie eine Plane als Surface.

Verworfen:

- **Eigener Typ Helix.** Er brächte wenig: Das Erkennen ist ein zweistufiges `match` (OnSurface, dann Line2 auf Cylinder), und Schnitte einer Helix mit Flächen sind ohnehin transzendent, also numerisch. Die Kurve auf Fläche deckt dazu Spiralen, variable Steigung und gebogene Federn ohne weitere Typen ab.
- **3D-Kurve fitten.** Dann wäre das Gewinde eine Näherung und die PCurve der Helix auf dem Cylinder ein Fit einer Geraden.

### Offset

```
class OffsetSurface implements SurfaceEval
  Surface base                  # Nur Typen, deren Offset nicht im eigenen Typ darstellbar ist: NURBS, Blend mit Chamfer-Querschnitt,
                                # später Sweep entlang eines gekrümmten Pfads. Alles andere wird gefaltet, siehe Typen.
  f64 distance                  # Entlang der Normale von base, negativ: gegen die Normale

  def new(Surface base, f64 distance, Box2 region) -> Result<OffsetSurface, OffsetError>
    # Prüft die Krümmung von base in region (dem Parameterbereich, in dem der Offset gebraucht wird).
    # Ist 1 − distance·κ für eine Hauptkrümmung κ irgendwo ≤ 0, wird kein Offset gebaut.
  end

  def eval(f64 u, f64 v) -> Vec3
    # base(u, v) + distance · normal(u, v). Gleiche Parametrisierung wie base.
  end
end

class OffsetCurve implements CurveEval
  Curve base
  Vec3 plane_normal             # Ebene, in der versetzt wird (z. B. die Ebene senkrecht zur Richtung einer Extrusion)
  f64 distance

  def new(Curve base, Vec3 plane_normal, f64 distance, f64 t0, f64 t1) -> Result<OffsetCurve, OffsetError>
    # Wie bei OffsetSurface, mit der Krümmung von base in der Ebene im Bereich [t0, t1]
  end

  def eval(f64 t) -> Vec3
  end
end

enum OffsetError
  TooCurved(Vec2 uv)            # 1 − distance·κ ≤ 0 bei uv (bei Kurven: u = t)
end

extension Surface
  def offset(f64 distance, Box2 region) -> Result<Surface, OffsetError>
    # Gefaltet, wenn möglich (siehe Typen): analytische Typen, Extrusion, Revolution, Blend mit kreisförmigem Querschnitt und Offset
    # bleiben ihr Typ. Sonst OffsetSurface. Bei Cylinder, Sphere, Torus und Blend ist ein Radius ≤ 0 ein Fehler.
  end
end
```

**Offsets werden nie angenähert.** Der Offset eines NURBS ist im Allgemeinen kein NURBS (die Normale enthält eine Wurzel). Woher Offsets von Blends und Sweeps kommen: vom Aushöhlen und Aufdicken eines Gehäuses mit Verrundungen und Freiformflächen. Die Innenwand ist dort der Offset von allem, was außen ist. Eine Annäherung durch Abtasten und Fitten schwingt in der Nähe hoher Krümmung und erzeugt Spitzen, die spätere Operationen verstärken. Die exakte Auswertung hat diese Fehler nicht.

**Ungültige Offsets werden nicht gebaut.** Es gibt drei Ursachen:

| Ursache | Beispiel | Zuständig |
|---|---|---|
| Lokal: \|distance\| erreicht den Krümmungsradius auf der konkaven Seite | Kreis nach innen um seinen Radius, NURBS mit Spitze oder Schleife | Geometrie: Der Konstruktor gibt `OffsetError` zurück |
| Global: Entfernte Teile des Offsets treffen sich | U-Profil nach innen um mehr als die halbe Spaltbreite | Die Operation, die den Offset verwendet: Selbstschnitt berechnen und wegschneiden |
| Basis: Knick oder Pol | | Ausgeschlossen durch die [Invarianten](#invarianten) |

Die Geometrie prüft exakt (Radius > 0, 1 − distance·κ > 0). Ob ein Ergebnis „fast null“ ist und z. B. die Topologie geändert werden muss, entscheidet die Operation mit Toleranz, bevor sie den Offset baut.

### Verlängern

Eine Surface oder Curve über ihren Definitionsbereich hinaus fortsetzen. Gebraucht wird das vom [Blend](blend.md#verlangern) für Träger, kappende Flächen und Kanten, die nicht weit genug reichen, und später von jeder Operation, die Flächen neu schneidet (Move Face, Draft). Die Verlängerung ist ein Konstruktor mit Prüfung, wie der Offset: Der alte Bereich bleibt exakt dieselbe Fläche mit derselben Parametrisierung, alle PCurves auf ihr gelten weiter, und das Ergebnis ist ein neues, unveränderliches Objekt; das Face bekommt es mit [`FaceMut.set_surface!`](topologie.md#handles), Faces, die die alte Surface teilen, behalten sie.

```
extension Surface
  def extended(SurfaceSide side, f64 length) -> Result<Surface, ExtendError>
    # Dieselbe Fläche, auf der Seite side um length verlängert, im Raum gemessen entlang der Querableitung am Rand. Analytische Flächen
    # und periodische Richtungen kommen unverändert zurück. Ungültige Verlängerungen werden nicht gebaut.
  end
end

extension Curve
  def extended(CurveEnd end, f64 length) -> Result<Curve, ExtendError>
    # Entsprechend für Kurven
  end
end

enum SurfaceSide
  UMin
  UMax
  VMin
  VMax
end

enum CurveEnd
  Start
  End
end

enum ExtendError
  Pole(SurfaceSide side)                          # Die Randkurve ist zu einem Punkt entartet (Pol): keine Richtung, in die verlängert werden könnte
  Folds(SurfaceSide side, f64 needed, f64 max)    # Die Regelgeraden der Fortsetzung kreuzen sich vor der nötigen Länge, oder ein Gewicht würde null; max ist die größte gültige Länge
  Ends(CurveEnd end, f64 needed, f64 max)         # Eine prozedurale Kurve lässt sich nur bis max fortsetzen, weil ihr Ast oder ein Bestandteil dort endet
end
```

| Typ | Verlängerung |
|---|---|
| Plane, Cylinder, Sphere, Torus; Line, Circle, Ellipse | Unverändert: unbeschränkt oder geschlossen |
| Cone | Unverändert; über die Spitze hinaus `Pole` |
| NurbsSurface, NurbsCurve | Ein Span wird angehängt, als **tangentiale Fortsetzung**: das Regelstück aus der Randkurve und der Querableitung dort (bei Kurven die Tangente), C1 zum Alten. Der Knoten am alten Rand bekommt die Vielfachheit p − 1, die Kontrollpunkte am Rand werden dafür umgerechnet wie beim Entfernen eines Knotens; die alte Fläche bleibt exakt. Bei rationalen Flächen geschieht die Fortsetzung in homogenen Koordinaten, damit der Übergang C1 bleibt; die Gewichte setzen sich linear fort und müssen positiv bleiben, sonst `Folds` mit der Länge, bei der eines null würde. Eine periodische Richtung wird nicht verlängert. |
| ExtrusionSurface | In u das Profil mit `Curve.extended`; in v unverändert |
| RevolutionSurface | In u periodisch, unverändert; in v das Profil; über die Achse hinaus `Pole` |
| BlendSurface | In u derselbe Blend mit erweitertem [t0, t1]; Kante und Träger müssen dort definiert sein, das stellt die Operation vorher sicher. In v unbeschränkt (siehe [Blend](#blend)) |
| OffsetSurface, OffsetCurve | Die Basis wird verlängert, dann der Offset mit der Prüfung aus `new`; ihr Scheitern ist `Folds` |
| IntersectionCurve | Die Verfolgung läuft über das Ende der Führung hinaus auf denselben Surfaces weiter; endet der Ast, weil die Surfaces sich trennen oder eine endet: `Ends` |
| SurfaceCurve | Die PCurve wird verlängert (`Line2` unbeschränkt, `Nurbs2` ein Span); liegt die Fortsetzung außerhalb der Surface: `Ends`. Die Operation verlängert dann erst die Surface und baut die Kurve darauf neu. |

Warum die tangentiale Fortsetzung und nicht die Fortsetzung des Polynoms: Die größte gültige Länge folgt konservativ aus dem Kontrollnetz, wie die Krümmungsschranke des Offsets. Die Naht zur alten Fläche ist eine C1-Linie im Inneren des Face; das genügt [Keine Knicke](#keine-knicke), und die Verlängerung ist nie die vom Anwender entworfene Form, sondern Material, das eine Operation hinzufügt oder freilegt, und kurz.

### Extrusion und Revolution

```
class ExtrusionSurface implements SurfaceEval
  Curve profile                 # Beliebige Curve, auch prozedural
  Vec3 direction

  def eval(f64 u, f64 v) -> Vec3
    # profile(u) + v · direction
  end
end

class RevolutionSurface implements SurfaceEval
  Curve profile                 # Beliebige Curve, auch prozedural
  Vec3 axis_origin
  Vec3 axis_direction

  def eval(f64 u, f64 v) -> Vec3
    # profile(v), um die Achse um den Winkel u gedreht
  end
end
```

Warum ein eigener Typ, obwohl die Extrusion bzw. Revolution eines NURBS-Profils exakt als NURBS darstellbar wäre:

- Profile, die keine NURBS sind (IntersectionCurve, OffsetCurve), wären sonst nur angenähert.
- Algorithmen werden zu 2D-Problemen: Die Projektion auf eine Revolution ist die Projektion auf das Profil in der Meridianebene, der Schnitt einer Extrusion mit einer Ebene ist das verschobene Profil.

### Blend

Die Fläche einer Verrundung oder Fase zwischen zwei Trägern: meist den beiden Nachbarflächen der Kante, an einer Klippenkante eine Kante (siehe `BlendSupport`). Die Operation, die sie in den Body einbaut, steht in [Blend](blend.md). Die Definition ist exakt, die Auswertung läuft wie bei der [IntersectionCurve](#intersectioncurve) über einen Fit, der beim ersten Auswerten gebaut wird. So machen es Kernel auch.

**Definition:** Zu jedem Parameter t der verrundeten Kante gehört ein Querschnitt. Seine Mitte liegt in der Ebene senkrecht zur Kante bei `edge(t)`, seine Größe gibt der Verlauf des Querschnitts an der Stelle von t vor (siehe Verläufe unten). Beim kreisförmigen Querschnitt ist das die Kugel mit Radius r(t), die beide Nachbarn berührt. Die Fläche ist die Einhüllende dieser Kugeln, eine Kanalfläche: Jeder Querschnitt ist der Bogen des Kreises, in dem benachbarte Kugeln ineinander übergehen, zwischen den beiden Kontaktpunkten. Bei konstantem Radius steht dieser Kreis senkrecht auf der Bahn der Mitte, bei variablem Radius ist er dagegen gekippt, umso stärker, je schneller sich r ändert. Die Kontaktpunkte liegen exakt auf diesem Kreis, und die Fläche schließt dort tangential an die Nachbarn an. Der konstante Radius ist der Sonderfall mit konstantem Verlauf, nicht umgekehrt.

**Die Fläche reicht über die Kontaktpunkte hinaus.** Der Querschnitt bei t ist der volle Kreis bzw. die über die Kontaktpunkte hinaus fortgesetzte Gerade oder der fortgesetzte Kegelschnitt, nicht nur das Stück zwischen den Kontaktpunkten, und v misst die Lage darauf unabhängig von den Kontaktpunkten: v = 0 am Schulterpunkt, dem Punkt des Querschnitts, der der Kante am nächsten liegt; beim Kreis ist v der Winkel um die Mitte, beim Chamfer der Abstand auf der Geraden, beim Kegelschnitt sein rationaler Bézier-Parameter, um ½ verschoben. Die Kontaktkurven sind PCurves v_left(u) < 0 < v_right(u) auf dem Blend (`contact_pcurve`), das Face der Verrundung ist der Ausschnitt dazwischen. Warum: Am Auslauf einer Kante, wo die Träger tangential werden (siehe [Blend](blend.md#b-geometrie)), fallen die Kontaktpunkte zusammen. Der Kreis um die Mitte bleibt dort ein Kreis mit Radius r, die Fläche bleibt regulär, und nur der Ausschnitt zieht sich auf einen Punkt zusammen, wie jedes Face an einem Vertex. Liefe v von Kontakt zu Kontakt, hätte die Fläche dort einen Pol. Chamfer und Conic können nicht auslaufen: Die Gerade hält den Abstand ihrer Kontaktpunkte und läge am Auslauf auf den Trägern, der Kegelschnitt zieht sich mit seinen Kontrollpunkten auf einen Punkt zusammen. Die Operation lehnt beide an einem Auslauf ab.

```
class BlendSurface implements SurfaceEval
  BlendSupport left             # Träger, geteilt, nicht kopiert (siehe Unveränderlich und geteilt). Welcher left ist: siehe Normale und Sinn von v
  BlendSupport right
  Shared<BlendSection> section  # Geteilt mit Face.blend, siehe Blend-Faces in der Topologie
  Curve edge                    # Die verrundete Kante, geteilt. Legt fest, welcher Querschnitt zu welchem t gehört (siehe Definition).
  f64 t0                        # Bereich der verrundeten Edge auf edge, für den Anteil der Bogenlänge in den Verläufen
  f64 t1
  Cache<SurfaceFit> fit         # NURBS-Näherung, beim ersten Auswerten gebaut, wie JointFit

  def new(BlendSupport left, BlendSupport right, Shared<BlendSection> section, Curve edge, f64 t0, f64 t1) -> Result<BlendSurface, BlendSurfaceError>
    # Prüft, dass es für jedes t in [t0, t1] einen Querschnitt gibt, der beide Träger berührt. Das scheitert, wenn sich der Radius
    # schneller ändert, als die Mitte wandert, oder die Kante stärker gekrümmt ist als der Radius. Wie OffsetSurface.new: Ungültige
    # Blends werden nicht gebaut. Ausnahme ist ein Auslauf: An t0 oder t1 dürfen die Träger tangential sein. Der Querschnitt dort ist
    # der Grenzwert, seine Mitte S + r·n mit dem gemeinsamen Punkt S und der gemeinsamen Normale n, in geschlossener Form. Nur bei
    # Circular; Chamfer und Conic haben dort keinen Querschnitt (siehe Definition).
  end

  def eval(f64 u, f64 v) -> Vec3
    # u ist der Parameter t der Kante, v die Lage auf dem Querschnitt (siehe Definition), aus dem Fit
    fit.get_or_build(build_fit).surface.eval(u, v)
  end

  def exact(f64 u, f64 v) -> Vec3
    # Exakter Punkt über den Solver der Numerik: vier Unbekannte, (u, v) auf left und auf right, vier Gleichungen: Kontaktpunkt plus
    # Normale mal Radius ergibt auf beiden Seiten dieselbe Mitte, und die Mitte liegt in der Ebene senkrecht zur Kante bei u. Bei einem
    # Träger Curve ist der Kontaktpunkt ein Punkt der Kurve und die Mitte liegt im Abstand r senkrecht zu ihr, eine Unbekannte weniger.
    # Die Ableitung der Mitte nach u kommt über Duals aus demselben System und legt die Ebene des Querschnitts fest (siehe Definition).
    # Dann der Punkt bei v auf dem Querschnitt. Am Auslauf ist das System singulär, weil die Träger tangential sind; dort gilt die
    # geschlossene Form der Mitte, und der Fit läuft mit der Führung des vorigen Querschnitts darauf zu, wie die IntersectionCurve
    # mit ihrer Führung. Für Prüfungen (z. B. check_geometry) und zum Bauen des Fits.
  end

  def contact(f64 u, Side side) -> ContactPoint
    # Kontaktpunkt mit left bzw. right bei u: im Raum, auf dem Träger und auf dem Blend. Grundlage der PCurves der Kontaktkurve.
  end

  def contact_pcurve(Side side) -> PCurve
    # Die Kontaktkurve im Parameterraum des Blends: v_side(u) als Nurbs2 mit dem Parameter u, ein Fit durch die v aus contact.
    # Das Face der Verrundung ist der Ausschnitt zwischen den beiden Kontaktkurven.
  end

  def build_fit -> SurfaceFit
    # Fittet die Fläche durch die exakten Punkte, adaptiv wie der Fit einer Kurve (siehe Fit): in u über [t0, t1], in v über den
    # Bereich, den die Kontaktkurven überstreichen. Eine Auswertung außerhalb erweitert den Fit (siehe Offene Fragen, stückweiser Fit).
  end
end

enum BlendSupport
  Surface(Surface surface)      # Der Querschnitt berührt die Fläche tangential; der Normalfall, die beiden Nachbarflächen der Kante
  Curve(Curve curve)            # Klippenkante: Der Querschnitt berührt die Kurve, die Kugel rollt an ihr entlang (siehe Überlauf im Blend)
end

class SurfaceFit
  NurbsSurface surface
  f64 error                     # Größte gemessene Abweichung des Fits von der exakten Fläche
end

value class ContactPoint
  Vec3 position
  Vec2 uv                       # Auf dem Träger; bei einem Träger Curve ist u der Parameter der Kurve und v = 0
  f64 v                         # Auf dem Blend: die Lage auf dem Querschnitt
end

enum BlendSection
  Circular(Law radius)          # Rolling Ball: Kreisbogen, tangential an beide Träger
  Chamfer(Law left, Law right)  # Gerade zwischen den Kontaktpunkten in den Abständen left und right von der Kante, eine Regelfläche
  Conic(Law radius, Law rho)    # Kegelschnitt durch dieselben Kontaktpunkte wie Circular, rho steuert die Fülle von flach bis voll
  Curvature                     # G2 zu beiden Trägern, offen

  def restricted(f64 f0, f64 f1) -> Shared<BlendSection>
    # Der Anteil [f0, f1] der Kette als eigener Querschnitt: dieselbe Art, jeder Verlauf mit Law.restricted auf den Anteil beschränkt.
    # Ein Querschnitt gilt für eine Kette von Kanten; jede Kante bekommt mit ihrem Anteil an der Länge der Kette ihren eigenen (siehe Blend).
  end
end

enum BlendSurfaceError
  NoSection(f64 t)              # Bei t gibt es keinen Querschnitt, der beide Träger berührt. Die Operation macht daraus BlendError.TooBig.
end
```

**Verläufe:** Jeder Parameter eines Querschnitts ist ein Verlauf entlang der Kante. Der Anwender gibt Stützstellen mit Werten an, die Position als Anteil der Kantenlänge, und die Art des Übergangs dazwischen. Kernel definieren den Radius ebenfalls als Law über der Definitionskurve; bei uns ist es eine geschlossene Menge von Verläufen statt einer Ausdruckssprache (siehe [Darstellung](#darstellung)).

```
enum Law
  Constant(f64 value)
  Linear(Sample samples[])      # Stückweise linear zwischen den Stützstellen
  Smooth(Sample samples[])      # Kubischer Spline durch die Stützstellen, C²
  Part(Shared<Law> whole, f64 f0, f64 f1)   # Der Anteil [f0, f1] eines Verlaufs über eine Kette, siehe restricted

  def at(f64 fraction) -> f64
    # Wert an der Stelle fraction der Bogenlänge der Kante, von 0 bis 1; bei Part whole.at(f0 + fraction · (f1 − f0))
  end

  def restricted(f64 f0, f64 f1) -> Law
    # Derselbe Verlauf auf dem Anteil [f0, f1] der Kette, mit fraction neu von 0 bis 1: Constant bleibt Constant, alles andere wird
    # Part. Der Anteil verweist auf das Ganze, statt den Spline neu zu fitten, damit er exakt derselbe bleibt.
  end

  def min -> f64
    # Untere Schranke des Verlaufs, nie über dem wahren Minimum: Constant der Wert, Linear die kleinste Stützstelle, Smooth die Schranke
    # aus dem Kontrollpolygon des Splines, der zwischen den Stützstellen unterschwingen kann, Part die Schranke des Ganzen über dem Anteil.
  end
end

value class Sample
  f64 at                        # Anteil der Bogenlänge der Kante, von 0 bis 1
  f64 value
end
```

Warum prozedural und nicht NURBS-Näherung: Eine Näherung schwingt und erzeugt Fehler, die spätere Operationen verstärken, und die Definition bleibt erhalten, wenn der Blend verlängert oder sein Radius geändert wird. Der Fit-Cache macht eval nach dem ersten Zugriff so schnell wie ein NURBS.

- **Analytisch, wenn möglich** (siehe [Typen](#typen)): Rolling Ball mit konstantem Radius zwischen zwei Planes ist ein Cylinder, an einer Kreiskante ein Torus, auch ein Apple, bei passendem Radius eine Sphere. Ein Chamfer mit konstanten Abständen zwischen Planes ist eine Plane, an einer Kreiskante ein Cone. Mit variablem Verlauf bleibt alles ein Blend, auch zwischen zwei Planes. Die Geometrie weiß nach dem Falten nicht mehr, dass die Fläche eine Verrundung ist; das steht am Face (siehe [Blend-Faces](topologie.md#blend-faces)).
- **Variabler Radius ist kein Sonderfall**, nicht im Typ, nicht am Face, nicht beim Offset. Nur `Law` unterscheidet konstant und variabel. Die Stützstellen liegen als Anteil der Bogenlänge vor, damit derselbe Verlauf auf eine anders lange Kante abgebildet werden kann (Direct Editing, siehe Blend-Faces). Den Anteil liefert `Curve.length` über die Quadratur der Numerik.
- **Kontaktkurven.** Blend und Träger berühren sich tangential, der Tracer wäre dort schlecht konditioniert. Die Kontaktkurve ist eine [Kurve auf Fläche](#kurve-auf-flache) des Blends mit der PCurve aus `contact_pcurve`; die PCurve auf dem Träger ist ein Fit mit demselben Parameter u durch die `uv` aus `contact`. Am Auslauf enden beide PCurves auf dem Blend im selben Punkt (u, 0).
- **Normale und Sinn von v.** Mit T der Tangente der Kante (steigendes u) und e der Normale des Querschnitts im Schulterpunkt, zur Kante hin, wächst v in Richtung e × T; `right` ist der Träger auf dieser Seite, `left` der andere. Dann ist ∂u × ∂v im Schulterpunkt e: Die Normale der Fläche zeigt von der Mitte des Querschnitts weg, zur verrundeten Kante hin. Die Operation leitet daraus das Facing ab, konvex `Outward`, konkav `Inward` (siehe [C5 im Blend](blend.md#c-anheften)).
- **Eckflächen**, wo drei oder mehr Verrundungen zusammenlaufen, sind NURBS, wie bei anderen Kerneln.
- **Offset** eines Blends mit kreisförmigem Querschnitt um t ist der Blend zwischen den um t versetzten Nachbarn mit dem um t verringerten Verlauf des Radius, exakt: Die Mitten bleiben dieselben, weil der Abstand zu den versetzten Nachbarn um t kleiner ist, und die Einhüllende der um t kleineren Kugeln ist der Offset der Kanalfläche. Der Offset eines Chamfers ist keine Regelfläche mehr und wird eine OffsetSurface mit dem Blend als Basis.
- **Deterministisch**, weil der Solver der Numerik und der Fit es sind.

Preis: eval weicht von der exakten Fläche um `SurfaceFit.error` ab, höchstens um [`FIT_ACCURACY`](toleranzen.md#genauigkeit-von-naherungen). Diese Abweichung geht in die Toleranz der Kontakt-Edges ein. Dazu die Bogenlänge der Kante für die Verläufe, eine Quadratur pro exaktem Punkt, die nur beim Bauen des Fits und bei Prüfungen anfällt.

## NURBS

**Vorläufig, nicht abschließend entschieden.**

- Allgemeine rationale B-Splines, beliebiger Grad. Der Import bringt beliebige Grade mit. Nicht-rational (alle Gewichte gleich) ist ein Merkmal mit schnellem Pfad, kein eigener Typ.
- Nur geklemmte Knotenvektoren (Endknoten mit Vielfachheit p + 1). Periodische Kurven und Flächen sind geklemmt mit einer Markierung „periodisch“, aus der `periods` bzw. `period` die Länge des Knotenbereichs liefert; `eval` nimmt den Parameter modulo der Periode in den Knotenbereich. Die Markierung ist nötig, weil es keine [Naht-Edges](topologie.md#keine-naht-edges-bei-periodischen-flachen) gibt (siehe [Periodische Flächen](#periodische-flachen)).
- Knoten innerhalb des Knotenvektors haben eine Vielfachheit < p, sonst wäre dort ein Knick (siehe [Keine Knicke](#keine-knicke)).

### Fit

Selbst erzeugte NURBS (z. B. der Fit einer [IntersectionCurve](#intersectioncurve)) haben den Grad `FIT_DEGREE` und werden adaptiv gebaut:

1. Startknoten an den Punkten der Führung.
2. Kleinste Quadrate auf die exakten Punkte (Solver der Numerik).
3. Fehler pro Span an `FIT_SAMPLES_PER_SPAN` Stellen gegen die exakten Punkte messen.
4. Spans mit Fehler über [`FIT_ACCURACY`](toleranzen.md#genauigkeit-von-naherungen) halbieren, weiter bei 2.
5. Mehr als `FIT_MAX_SPANS` Spans: Abbruch mit Fehler.

## Konstanten

Modul: Geometrie.

| Konstante | Wert | Bedeutung |
|---|---|---|
| `FIT_DEGREE` | 3 | Grad selbst erzeugter Fits. Kubisch ist der kleinste Grad mit stetiger Krümmung (C²) und billig auszuwerten. |
| `FIT_SAMPLES_PER_SPAN` | offen | Stellen pro Span, an denen der Fehler eines Fits gemessen wird. Muss reichen, damit das Maximum des Fehlers zwischen zwei Knoten nicht übersehen wird. |
| `FIT_MAX_SPANS` | offen | Obergrenze der Spans eines Fits. Schützt vor Endlosschleifen, wenn ein Fit nicht konvergiert (z. B. in der Nähe einer Berührzone). |

Die Genauigkeit eines Fits (`FIT_ACCURACY`) steht im [Toleranzmodell](toleranzen.md#genauigkeit-von-naherungen).

## Offene Fragen

- Attribute und Methoden der einzelnen Typen und was im Trait `SurfaceEval`, `CurveEval` bzw. `PCurveEval` steht (Ableitungen, Normale, Parameterbereich, Pole).
- NURBS: Die Festlegungen oben sind vorläufig.
- Bedarf aus [Extrude](operationen.md#bedarf-an-die-schichten-darunter): `transformed(Transform)` für Curve und Surface, wobei eine verschobene Plane ihre Parametrisierung behält. `Line` mit Startpunkt, Richtung und Parameter in Bogenlänge. `Plane` mit Ursprung und zwei orthonormalen Achsen.
- Bedarf aus der [orientierten Geometrie](orientierte-geometrie.md#bedarf-an-die-geometrie): `Surface.normal(u, v)` (an Polen als Grenzwert), `Surface.domain -> Box2`, `Curve.derivative(t)`, `PCurve.derivative(t)`, `PCurve.box(t0, t1) -> Box2`.
- Bedarf aus der [Kurve auf Fläche](#kurve-auf-flache): die zweiten Ableitungen der Surface für die Kettenregel.
- Bedarf aus dem [Blend](#blend): `Curve.length(f64 t0, f64 t1) -> f64`, die Bogenlänge über die Quadratur der Numerik, deterministisch, für den Anteil der Bogenlänge in den Verläufen.
- Bedarf aus der [Auswertung](auswertung.md): `Curve.second_derivative(t)` für Tangente und Krümmung der Netzkanten; `Surface.box(Box2 region) -> Box3` und `Curve.box(f64 t0, f64 t1) -> Box3` als konservative, deterministische Boxen aus Extremen (analytisch) bzw. Kontrollpunkten der berührten Spans (NURBS) bzw. Fit oder Basis (prozedural).
- Wird der Fit einer IntersectionCurve gespeichert oder beim Laden neu gebaut? Dank Determinismus geht beides. Gespeichert werden muss mindestens die Führung.
- Fit für den ganzen Ast oder stückweise nur für die angefragten Abschnitte? Bei langen Ästen, von denen ein Face nur ein kleines Stück braucht, spart stückweise Arbeit, ist aber aufwendiger.
- Wie die Führung zwischen ihren Punkten interpoliert (`Guide.at`).
- Wie die Krümmungsschranken für die Prüfung im Konstruktor von `OffsetSurface` und die größte gültige Länge einer [Verlängerung](#verlangern) (`ExtendError.Folds`) berechnet werden (z. B. über das Kontrollnetz, durch Unterteilen verschärft) und wie weit unterteilt wird.
- [Verlängern](#verlangern) einer `IntersectionCurve`: ob die Verfolgung fortgesetzt wird oder die Operation die Surfaces verlängert und neu schneidet. Hängt von der Verfolgung ab, die in den [geometrischen Algorithmen](geometrische-algorithmen.md#offene-fragen) offen ist.
- [Blend](#blend): die Kontaktdefinition des Chamfers (Abstand auf der Fläche oder senkrecht zur Kante), der Querschnitt `Curvature` (G2), weitere Arten wie konstante Sehnenbreite (eher ein eigener Querschnitt als ein Verlauf, siehe [Offene Fragen des Blends](blend.md#offene-fragen)). Der Fit der Blend-Fläche in v: ob er den Bereich zwischen den Kontaktkurven abdeckt und bei Bedarf wächst (wie der stückweise Fit oben) oder von vornherein einen Rand bekommt.
- Wie Blend-Faces bei importierten Modellen geometrisch erkannt werden, um [`Face.blend`](topologie.md#blend-faces) zu füllen.
