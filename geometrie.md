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

**Jede Surface ist unendlich.** Eine Surface ist nicht das Stück, das ein Face von ihr zeigt, sondern die ganze Fläche, definiert überall, wo sie regulär ist: Eine Plane ist die ganze Ebene, ein Cylinder der ganze Zylinder, ein NURBS setzt sich über seinen Knotenbereich hinaus fort, und prozedurale Typen reichen so weit wie ihre Bestandteile. Grenzen gibt es nur, wo die Fläche selbst endet: an einem Pol (Spitze eines Cone, Achse einer Revolution), wo sich die Fortsetzung eines NURBS falten würde, wo ein Offset seinen Brennpunkt erreicht, wo ein Blend keinen Querschnitt mehr hat. Periodische Richtungen sind geschlossen. Für Curves und PCurves gilt dasselbe. Den Bereich liefert `domain`, die Konstruktion und die Grenzen jedes Typs stehen in [Fortsetzung](#fortsetzung). Begrenzt wird erst in der Topologie: Ein Face ist ein Stück seiner Surface, eine Edge ein Stück ihrer Curve. Operationen schneiden deshalb Flächen über ihre Faces hinaus, ohne vorher etwas zu verlängern, und ein Face, das wächst, behält dieselbe Surface.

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
    # Für alle (u, v) in domain definiert. In einer periodischen Richtung wiederholt sich die Fläche, siehe Periodische Flächen.
  end
  def derivatives(f64 u, f64 v, usize order) -> SurfaceDerivatives
    # Punkt und alle partiellen Ableitungen bis order (höchstens MAX_DERIVATIVE_ORDER, bei OffsetSurface höchstens
    # MAX_DERIVATIVE_ORDER − 1, siehe Methoden der prozeduralen Typen) in einem Aufruf
  end
  def normal(f64 u, f64 v) -> Vec3
    # Einheitsnormale in Richtung S_u × S_v; an einem Pol der Grenzwert (siehe Pole)
  end
  def periods -> (f64?, f64?)
    # Periode in u und in v, leer, wenn die Richtung nicht periodisch ist. Cylinder: (2π, leer), Torus: (2π, 2π), Spindeltorus: (2π, leer), Plane: (leer, leer).
  end
  def domain(Box2 within) -> Domain
    # Der Teil von within, in dem die Fläche definiert und regulär ist, mit dem Grund an jeder Seite, an der sie endet (siehe
    # Fortsetzung). Für den ganzen Bereich: within unbeschränkt. Z. B. für uv_box eines Face ohne Loop.
  end
  def box(Box2 region) -> Box3
    # Box im Raum, die das Bild von region sicher enthält: konservativ und deterministisch
  end
  def normal_cone(Box2 region) -> NormalCone
    # Kegel, der alle Normalen über region sicher enthält: konservativ und deterministisch
  end
  def spans(Box2 region) -> (f64[], f64[])
    # Grenzen der Spans in u und in v, die region schneiden, aufsteigend, mit den Rändern von region (Spans siehe Abstände in den
    # geometrischen Algorithmen)
  end
  def transformed(Transform t) -> Surface
    # Das Bild unter t, mit derselben Parametrisierung: eval(u, v) des Ergebnisses ist t.apply_point(eval(u, v)). Nur starre
    # Bewegungen (t.scale gleich 1 bis auf die Parameterauflösung), auch mit Spiegelung; Skalierung ist offen (siehe Offene Fragen).
  end
end

trait CurveEval
  def eval(f64 t) -> Vec3
    # Für alle t in domain definiert
  end
  def derivatives(f64 t, usize order) -> CurveDerivatives
    # Punkt und Ableitungen bis order (höchstens MAX_DERIVATIVE_ORDER, bei OffsetCurve höchstens MAX_DERIVATIVE_ORDER − 1, bei
    # SurfaceCurve höchstens so viel wie ihre Surface)
  end
  def period -> f64?
    # Periode einer geschlossenen Kurve (Circle, Ellipse, periodische NURBS, geschlossene IntersectionCurve), sonst leer
  end
  def tangent_cone(f64 t0, f64 t1) -> NormalCone
    # Kegel, der alle Richtungen von C′ über [t0, t1] sicher enthält: konservativ und deterministisch. Für die Normalenkegel von
    # Extrusion und Revolution, deren Normalen aus den Tangenten ihres Profils folgen.
  end
  def domain(f64 t0, f64 t1) -> CurveDomain
    # Der Teil von [t0, t1], in dem die Kurve definiert und regulär ist, mit dem Grund an jedem Ende, an dem sie endet
  end
  def box(f64 t0, f64 t1) -> Box3
    # Konservativ und deterministisch, wie bei SurfaceEval
  end
  def spans(f64 t0, f64 t1) -> f64[]
    # Grenzen der Spans in [t0, t1], aufsteigend, mit t0 und t1
  end
  def length(f64 t0, f64 t1) -> Result<f64, SolveError>
    # Bogenlänge über [t0, t1]; in geschlossener Form, wo es eine gibt, sonst mit der Quadratur der Numerik, je Span, mit dem Ziel
    # Parameterauflösung mal Länge der Sehnen. Deterministisch.
  end
  def transformed(Transform t) -> Curve
    # Wie bei SurfaceEval
  end
end

trait PCurveEval
  def eval(f64 t) -> Vec2
  def derivatives(f64 t, usize order) -> PCurveDerivatives
  def period -> f64?
    # Periode einer geschlossenen PCurve (Circle2, Ellipse2, periodische Nurbs2), sonst leer
  end
  def domain(f64 t0, f64 t1) -> CurveDomain
    # Wie bei CurveEval
  end
  def box(f64 t0, f64 t1) -> Box2
    # Konservativ und deterministisch
  end
  def spans(f64 t0, f64 t1) -> f64[]
  def shifted(Vec2 d) -> PCurve
    # Dieselbe Kurve, um d verschoben. Für das Ausrichten auf periodischen Surfaces, siehe Periodische Flächen.
  end
end

value class SurfaceDerivatives
  usize order
  Vec3 values[DERIVATIVE_SLOTS]     # ∂^(i+j)S / ∂u^i ∂v^j für i + j ≤ order, nach i + j und dann nach fallendem i geordnet:
                                    # (0,0), (1,0), (0,1), (2,0), (1,1), (0,2), (3,0), (2,1), (1,2), (0,3)

  def at(usize i, usize j) -> Vec3
    # Die Ableitung i-mal nach u, j-mal nach v. i + j ≤ order, sonst Bug.
  end

  def normal -> Vec3?
    # S_u × S_v normiert; leer, wo das Produkt verschwindet (an einem Pol liefert SurfaceEval.normal den Grenzwert)
  end

  def fundamental_forms -> FundamentalForms?
    # Ab order 2: erste und zweite Fundamentalform zur Normale oben; leer, wo die Normale leer ist
  end
end

value class FundamentalForms
  f64 e                         # S_u · S_u
  f64 f                         # S_u · S_v
  f64 g                         # S_v · S_v
  f64 l                         # S_uu · n
  f64 m                         # S_uv · n
  f64 n                         # S_vv · n

  def normal_curvature(Vec2 direction) -> f64
    # Normalkrümmung in Richtung direction = (du, dv): (l du² + 2 m du dv + n dv²) / (e du² + 2 f du dv + g dv²)
  end
end

value class CurveDerivatives
  usize order
  Vec3 values[MAX_DERIVATIVE_ORDER + 1]   # C, C′, C″, C‴ bis order

  def at(usize k) -> Vec3
    # Die k-te Ableitung, k ≤ order, sonst Bug
  end

  def curvature -> Vec3?
    # Ab order 2: Krümmungsvektor (C″ − (C″ · T) T) / |C′|² mit T = C′ / |C′|; leer, wo C′ verschwindet
  end
end

value class PCurveDerivatives
  usize order
  Vec2 values[MAX_DERIVATIVE_ORDER + 1]

  def at(usize k) -> Vec2
end

value class NormalCone
  # Kegel von Richtungen: meist Normalen einer Surface, bei tangent_cone Tangenten einer Curve
  Vec3 axis                     # Einheitsvektor
  f64 half_angle                # Von 0 bis π; π heißt: keine Aussage

  def separated?(NormalCone other) -> bool
    # Weder eine Richtung von self noch ihr Gegenteil liegt in other: Der Winkel zwischen axis und other.axis und der zwischen axis
    # und −other.axis sind beide größer als half_angle + other.half_angle. Für die Startpunkte der geometrischen Algorithmen.
  end

  def merged(NormalCone other) -> NormalCone
    # Der kleinste Kegel, der beide enthält. Mit γ dem Winkel zwischen den Achsen: Liegt other in self (γ + other.half_angle ≤ half_angle),
    # self; umgekehrt other. Sonst ist der halbe Winkel h = (γ + half_angle + other.half_angle) / 2, und die Achse wird von axis um
    # h − half_angle in der Ebene beider Achsen zu other.axis gedreht. Ist h mindestens π, eine der beiden Aussagen π oder liegen die
    # Achsen entgegengesetzt (γ = π bis auf die Winkelauflösung), π. Für Typen, deren Kegel aus Stücken entsteht (z. B. NURBS).
  end

  def projected(Vec3 d) -> NormalCone
    # Kegel der Richtungen, die die Richtungen von self bei der Projektion auf die Ebene senkrecht zum Einheitsvektor d annehmen.
    # Mit γ dem Winkel zwischen axis und d: Enthält self d oder −d (half_angle ≥ γ oder half_angle ≥ π − γ), π. Sonst ist die Achse
    # die Projektion von axis, normiert, und der halbe Winkel δ mit sin δ = sin(half_angle) / sin γ, vergrößert um die
    # Winkelauflösung: Von d aus gesehen erscheint der Kegel unter diesem Winkel (rechtwinkliges sphärisches Dreieck aus d, axis und
    # dem Berührpunkt des Großkreises durch d). Für Extrusion und Revolution.
  end
end
```

**Entscheidung:** Ableitungen berechnet jeder Typ explizit, mit seinen eigenen Formeln: analytische Typen in geschlossener Form, NURBS über de Boor, zusammengesetzte Typen mit der Kettenregel aus ihren Bestandteilen, IntersectionCurve und BlendSurface aus ihrem Fit. Keine Automatic Differentiation (siehe [Ableitungen in der Numerik](numerik.md#ableitungen)); jede Ableitung wird in den Tests gegen Differenzenquotienten geprüft.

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
| Rolling Ball mit konstantem Radius entlang einer Line zwischen Trägern, die entlang der Line gleich bleiben (Plane, Cylinder mit Achse parallel zur Line, ExtrusionSurface in Richtung der Line) | Cylinder |
| Rolling Ball mit konstantem Radius an einer Kreiskante um eine Achse (Plane, Cylinder, Cone, Sphere, Torus um dieselbe Achse) | Torus, auch Apple; Sphere, wenn die Kugelmitte auf der Achse liegt |
| Chamfer mit konstanten Abständen entlang einer Line zwischen solchen Trägern | Plane |
| Chamfer mit konstanten Abständen an einer Kreiskante um eine Achse | Cone; Cylinder bzw. Plane, wenn die Gerade parallel bzw. senkrecht zur Achse liegt |
| Offset von Plane, Cylinder, Cone, Sphere, Torus | derselbe Typ, versetzt bzw. mit geändertem Radius |
| Offset von Line, Circle in einer Ebene | Line bzw. Circle |
| Offset einer Extrusion bzw. Revolution | Extrusion bzw. Revolution des versetzten Profils |
| Offset eines Blends mit kreisförmigem Querschnitt um d | Blend zwischen den um d von der Mitte weg versetzten Nachbarn mit dem um d vergrößerten Verlauf des Radius, dieselben Mitten |
| Offset eines Offsets | Offset der Basis um die Summe |

Ob eine Konstruktion einen analytischen Typ ergibt, ist oft eine Entscheidung mit Toleranz (z. B. „Linie parallel zur Achse“). Sie liegt deshalb in den [geometrischen Algorithmen](geometrische-algorithmen.md#erzeugen-von-geometrie), nicht hier. Folgt der Typ dagegen aus den Typen der Eingaben und aus Vorbedingungen, die der Aufrufer garantiert, faltet die Geometrie selbst und prüft exakt: der Offset (`Surface.offset`, siehe [Offset](#offset)) und der Blend (`Surface.blend`, siehe [Falten](#falten)).

Nicht analytisch bei uns sind z. B. Hyperboloid (Revolution einer zur Achse windschiefen Linie), Rotationsellipsoid und elliptischer Zylinder. Sie werden als Extrusion bzw. Revolution dargestellt; das Hyperboloid als Revolution seines Meridians, einer Hyperbel, weil das Profil einer Revolution in einer Ebene durch die Achse liegt (siehe [Extrusion und Revolution](#extrusion-und-revolution)).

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

**Jede Surface und jede Curve ist G1.** Ein Knick wird immer als Edge dargestellt, nie innerhalb einer Geometrie. Ein importierter NURBS mit Knick (Knoten der Vielfachheit p, siehe [NURBS](nurbs.md#invarianten)) wird beim Import an der Knickstelle in mehrere Faces bzw. Edges geteilt.

Warum: Die Normale ist dann überall definiert, außer an Polen. Offsets haben keine Lücken oder Überlappungen an Knicken, und Algorithmen brauchen keine Sonderfälle für Knicke innerhalb einer Fläche.

### Keine Krümmungssprünge

**Jede NURBS ist C2 in ihrer Parametrisierung, im Inneren und an der Naht einer periodischen Richtung.** Ein Übergang, an dem nur die Tangente stetig ist und die Krümmung springt, wird wie ein Knick als Edge dargestellt, mit der Konvexität `Smooth`. Innere Knoten haben deshalb höchstens die Vielfachheit p − 2 ([Invarianten der NURBS](nurbs.md#invarianten)). Analytische Typen sind ohnehin glatt. Prozedurale Typen erben die Stetigkeit ihrer Bestandteile: Extrusion, Revolution und Kurve auf Fläche über C2-Bestandteilen sind C2. Offset und Blend rechnen mit der Normale ihrer Träger und verlieren eine Ordnung; über einer NURBS sind sie an deren Knotenlinien nur C1. Ihr Fit konvergiert dort trotzdem (siehe unten), braucht aber mehr Spans.

Warum:

- **An der Naht zwingend.** Es gibt keine [Naht-Edges](topologie.md#keine-naht-edges-bei-periodischen-flachen). Ein Krümmungssprung an der Naht ließe sich nicht in die Topologie verschieben, und weil die Lage der Naht (u = 0) willkürlich ist, hinge ein Ergebnis davon ab, wo die Parametrisierung beginnt.
- **Fits konvergieren.** Ein Blend über einem Träger, der nur C1 ist, ist in seiner Parametrisierung nur C0: Seine Mitte ist Kontaktpunkt plus Radius mal Normale, ihre Ableitung enthält die Krümmung des Trägers, und springt die, springt die Geschwindigkeit des Spines. Der Fehler eines C2-Fits fällt dort beim Halbieren der Spans nur wie h, der Fit braucht sehr viele Spans oder bricht mit `FIT_MAX_SPANS` ab. Über einem C2-Träger ist der Blend C1, und der Fehler fällt wie h². Für Offsets gilt dasselbe.
- **Verfolgen.** Die Führung einer [IntersectionCurve](#intersectioncurve) interpoliert aus dem Krümmungsvektor an ihren Knoten. An einem Krümmungssprung einer der Surfaces ist er nicht eindeutig.
- **Dieselbe Regel wie die [Fortsetzung](#fortsetzung-eines-nurbs)**, die aus demselben Grund C2 ist.

Preis: Daten, die nur C1 sind, z. B. kubische NURBS mit doppelten Knoten aus einem Import, werden an diesen Knoten geteilt, wenn sich die Knoten nicht innerhalb der linearen Auflösung entfernen lassen. Splines im [Sketch](sketch.md#entity) unterliegen derselben Regel. Der Blend behandelt eine glatte Edge ohnehin als [Trägerwechsel](blend.md#b-geometrie); in den Operationen ändert sich dadurch nichts.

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

## Fortsetzung

Jede Surface und jede Curve ist auf ihrem ganzen natürlichen Bereich definiert, nicht nur dort, wo ein Face oder eine Edge liegt (siehe [Klassen](#klassen)). Bei analytischen Typen ist das die Fläche bzw. Kurve selbst. Bei NURBS gehört eine Fortsetzung über den Knotenbereich hinaus zur Definition (siehe unten). Prozedurale Typen sind überall definiert, wo ihre Bestandteile es sind und ihre eigene Vorschrift gilt.

Verlängern ist damit keine Operation. Ein Face, das wächst (der Deckel unter einem konkaven Blend, eine Fläche hinter einer Kerbe, später Draft und Move Face), bekommt einen größeren Ausschnitt derselben Surface: dasselbe geteilte Objekt, dieselbe Parametrisierung, alle PCurves gelten weiter, und nichts wird ersetzt. Eine Kurve, die auf einer Surface liegt, liegt nach dem Wachsen noch auf demselben Objekt, und die exakten Fälle der [geometrischen Algorithmen](geometrische-algorithmen.md#schnitt-von-curve-und-surface), die das am geteilten Objekt erkennen, greifen weiter.

```
value class Domain
  Box2 box                      # Bereich, in dem die Surface definiert und regulär ist, innerhalb des angefragten within; Grenzen dürfen ±∞ sein
  DomainLimit? limits[4]        # Je Seite in der Reihenfolge von SurfaceSide: warum box dort endet. Leer: Dort endet within,
                                # oder die Richtung ist periodisch.
end

value class CurveDomain
  f64 t0
  f64 t1
  DomainLimit? start            # Warum der Bereich bei t0 endet; leer: Dort endet der angefragte Bereich
  DomainLimit? end              # Ebenso bei t1
end

enum DomainLimit
  Pole          # Die Fläche läuft in einen Punkt zusammen: Spitze eines Cone, Pole einer Sphere, Achse einer Revolution, eines Apple oder Lemon,
                # Reihe von Kontrollpunkten eines NURBS, die ein Punkt ist
  Folds         # Die Fortsetzung eines NURBS ist dahinter nicht mehr sicher regulär (siehe Regulärer Bereich)
  Focal         # Offset: Eine Hauptkrümmung der Basis erreicht 1 / distance
  NoSection     # BlendSurface: Es gibt keinen Querschnitt mehr, der beide Träger auf den Seiten center berührt, die beiden Lösungen
                # an einem Träger Curve fallen zusammen, oder der Verlauf wird ≤ 0; beim Kegelschnitt in v jenseits der Kontaktpunkte
  Singular      # IntersectionCurve: Der Ast läuft in einen Punkt, an dem die Normalen beider Surfaces parallel werden
end

enum SurfaceSide
  UMin
  UMax
  VMin
  VMax
end
```

Regeln:

- **Kanonisch.** `domain(within)` ist der Schnitt eines festen Bereichs, der nur von der Definition abhängt, mit within. Zwei Fragen mit verschiedenem within widersprechen sich deshalb nie. Typen, die entlang eines Parameters verfolgt werden (IntersectionCurve, BlendSurface in u), verfolgen dafür höchstens bis zum Rand von within.
- **Konservativ.** Der Bereich darf kleiner sein als der Bereich, in dem die Fläche wirklich regulär ist, nie größer.
- **Zusammengesetzte Typen melden die Grenze ihres Bestandteils.** Eine Extrusion eines NURBS-Profils endet mit dessen `Folds`, eine IntersectionCurve, deren Ast eine Surface verlässt, mit deren Grund.

| Typ | Bereich |
|---|---|
| Plane | unbeschränkt |
| Cylinder | u periodisch, v unbeschränkt |
| Cone | u periodisch, v bis zur Spitze (`Pole`) |
| Sphere | u periodisch, v zwischen den Polen (`Pole`) |
| Torus | R ≥ r: beide Richtungen periodisch, bei R = r mit einem Pol. R < r (Apple, Lemon): u periodisch, v zwischen den beiden Punkten auf der Achse (`Pole`) |
| Line, Line2 | unbeschränkt |
| Circle, Ellipse, Circle2, Ellipse2 | periodisch |
| NurbsSurface, NurbsCurve, NurbsCurve2 | Knotenbereich und Fortsetzung bis zum regulären Bereich (`Folds`); periodische Richtungen periodisch; an einer Seite mit Pol endet der Bereich dort (`Pole`) |
| ExtrusionSurface | in u der Bereich des Profils, in v unbeschränkt |
| RevolutionSurface | u periodisch, v der Bereich des Profils, bis es die Achse erreicht (`Pole`) |
| OffsetSurface, OffsetCurve | Bereich der Basis, bis eine Hauptkrümmung 1 / distance erreicht (`Focal`) |
| SurfaceCurve | Bereich der PCurve, soweit sie im Bereich der Surface liegt |
| IntersectionCurve | so weit der Ast reicht: bis zu einem Sonderpunkt (`Singular`) oder bis er den Bereich einer Surface verlässt; geschlossen: periodisch |
| BlendSurface | in u, so weit die Kante definiert ist, die Kontaktpunkte im Bereich der Träger liegen und es einen Querschnitt gibt (`NoSection`); in v nach dem Querschnitt: Kreis periodisch, Gerade unbeschränkt, Kegelschnitt von Kontakt zu Kontakt (v ∈ [−½, ½], dahinter `NoSection`) |

### Fortsetzung eines NURBS

Für die Seite UMax mit s = u − u_max ≥ 0 und den Ableitungen am Rand aus dem letzten Span, B(v) = S(u_max, v), D(v) = S_u(u_max, v) und E(v) = S_uu(u_max, v):

```
S(u_max + s, v) = B(v) + s · D(v) + φ(s) · E(v)

φ(s) = s²/2 − s³/(6ℓ)            für 0 ≤ s ≤ ℓ
φ(s) = ℓ²/3 + (s − ℓ) · ℓ/2       für s ≥ ℓ

ℓ = EXTENSION_TRANSITION_SPANS · Breite des letzten Knotenintervalls in u
```

Die Krümmung quer zum Rand klingt über den Übergang der Länge ℓ linear auf null ab, danach läuft die Fortsetzung geradeaus, als Strahl in Richtung D + ℓ/2 · E. Eigenschaften:

- **C2 an der Naht** (φ(0) = φ′(0) = 0, φ″(0) = 1) und **C2 am Ende des Übergangs** (φ″(ℓ) = 0). In der Parametrisierung, nicht nur geometrisch, damit eine PCurve, die über die Naht läuft, im Raum so glatt bleibt, wie sie in (u, v) ist.
- **Asymptotisch linear:** Die Fortsetzung biegt beschränkt ab, um höchstens ℓ/2 · |E|, und schlingt nie.
- **Exakt ein NURBS:** Bei nicht-rationalen NURBS ist der Übergang ein kubischer Span, der Strahl linear. Die Fortsetzung ist also selbst ein NURBS mit einem Span mehr und einem unbeschränkten Strahl, und die Algorithmen für NURBS (Boxen und Normalenkegel aus dem Kontrollnetz, Projektion, Export) gelten ohne zweiten Fall, nur der Strahl braucht eine Box in geschlossener Form.
- **Die anderen Seiten** entsprechend: UMin mit s = u_min − u und D = −S_u (nach außen), VMin und VMax in v. **An den Ecken** werden beide Fortsetzungen angewendet; sie vertauschen, weil sie lineare Vorschriften in verschiedenen Variablen sind, das Ergebnis ist also eindeutig.
- **Rationale NURBS** werden im Raum fortgesetzt, mit den Ableitungen der rationalen Funktion, nicht in homogenen Koordinaten: Dort könnte ein Gewicht null werden, und die Fortsetzung bekäme einen Pol. Als NURBS ist sie dann nur mit dem Gewicht w³ exakt darstellbar (dreifacher Grad in der Richtung entlang des Rands).
- **Periodische Richtungen** werden nicht fortgesetzt, ebenso wenig eine Seite mit Pol.
- **Kurven** (NurbsCurve, NurbsCurve2) entsprechend in einer Variablen.
- **Auswertung, Boxen und Normalenkegel** der Fortsetzung stehen in [NURBS](nurbs.md#fortsetzung).

Warum so:

- **Nicht C1.** Die tangentiale Fortsetzung B + s · D allein ist nur C1: Innen ist die Fläche quer zum Rand gekrümmt, die Fortsetzung nicht, die Krümmung springt an der Naht, gegen [Keine Krümmungssprünge](#keine-krummungssprunge). Ein Blend, der über die Naht rollt, knickt dabei nicht: Die Richtung seines Spines ist n₁ × n₂ der beiden um den Radius versetzten Träger, und deren Normalen sind die der Träger, laufen also stetig weiter. Aber die Mitte des Querschnitts ist Kontaktpunkt plus Radius mal Normale, ihre Ableitung enthält die Ableitung der Normale, also die Krümmung des Trägers. Springt sie, springt die Geschwindigkeit des Spines, die Blend-Fläche ist in u nur C0 parametrisiert, und ihr Fit, der C2 ist, konvergiert dort nur langsam.
- **Nicht die Taylorentwicklung** B + s · D + s²/2 · E: C2, aber das Quadrat dominiert mit wachsendem s, die Fortsetzung krümmt sich zurück und faltet sich früher als die lineare.
- **Nicht das Polynom des letzten Spans.**
- **Nicht weggebogen** (z. B. wie ein Trichter, der sich einer Achse anschmiegt): Das bliebe für beliebige Länge regulär, aber die Form wäre willkürlich, und Schnitte mit ihr ergäben Ergebnisse, die niemand erwartet. Ein benannter Fehler ist besser.

### Regulärer Bereich

**Falten lässt sich nicht verhindern.** Eine Fortsetzung, die geradeaus läuft, faltet sich, wo ihre Geraden zusammenlaufen: die Wand einer Bohrung, über ihren Rand ins Loch hinein fortgesetzt, nach etwa einem Bohrungsradius; ein Stück Kugel über einen Breitenkreis hinaus an der Spitze seines Tangentialkegels. Das ist ein Brennpunkt im Abstand von etwa 1/κ, mit κ der Krümmung des Rands in der Fläche, dasselbe wie beim Offset einer konkaven Kurve über ihren Radius hinaus, und keine Schwäche der NURBS. Deshalb ist der reguläre Bereich eine Eigenschaft der Surface, und wer weiter will, scheitert benannt.

Er ist je Seite eine Länge, bis zu der die Fortsetzung sicher regulär ist (∂s × ∂v ≠ 0), einmal berechnet und gecacht ([Cache](cache.md)), deterministisch und konservativ:

- **Übergang:** regulär, wenn m · (S_s × S_v) > 0 auf dem ganzen Stück, mit m der Normale am Rand in der Mitte des Spans in v. Geprüft an den Bernstein-Koeffizienten dieses Polynoms je Span in v (bei rationalen mit dem gemeinsamen positiven Nenner). Ist ein Koeffizient nicht positiv, wird das Stück in s und v halbiert, bis zur Tiefe `REGULARITY_MAX_DEPTH`; wo die Regularität dann nicht bewiesen ist, endet der Bereich am Anfang dieses Stücks in s.
- **Strahl:** Mit S = P(v) + σ · R(v), σ = s − ℓ, ist S_σ × S_v = A + σ · C mit A = R × P′ und C = R × R′. Wegen (A + σ · C) · A = |A|² + σ · (A · C) ist die Fläche regulär für alle σ, wo A · C ≥ 0, und sonst bis σ < |A|² / (−A · C). Die Schranken für |A|² und A · C kommen aus den Bernstein-Koeffizienten je Span in v.
- **Ecken:** Zuerst die Seiten in u über den Knotenbereich in v, dann die Seiten in v über den schon fortgesetzten Bereich in u, also mit den Ecken. Ist eine Ecke nicht regulär, wird die Seite in v entsprechend gekürzt. Die Reihenfolge ist fest, damit der Bereich eindeutig ist.
- **Kurven:** regulär, solange die Ableitung nicht null wird. Im Übergang ist sie D + φ′(s) · E mit φ′ zwischen 0 und ℓ/2, also regulär, wenn |D|² + ℓ/2 · min(E · D, 0) > 0; der Strahl hat die feste Richtung D + ℓ/2 · E.

### Was die Fortsetzung nicht entscheidet

- **Wie weit eine Operation geht.** Weit draußen hat die Fortsetzung mit der entworfenen Form nichts mehr zu tun. Wie weit eine Operation Flächen wachsen lässt, entscheidet die Operation mit einer eigenen Grenze, z. B. der Blend mit `BLEND_EXTENSION_LIMIT` Streifenbreiten (siehe [Verlängern im Blend](blend.md#verlangern)), nicht die Geometrie.
- **Die Form.** Die Fortsetzung gehört zur Darstellung: Zwei NURBS, die dasselbe Stück Fläche mit verschiedenen Knoten beschreiben, setzen sich verschieden fort, und ein NURBS, der einen Zylinder annähert, wird draußen flacher und ist kein Zylinder mehr. Deshalb erkennt der Import analytische Formen, wo er kann ([Analytisch, wenn möglich](#typen)), und Identität hängt am geteilten Objekt, nicht an der Form.
- **Durchdringen.** Eine Fortsetzung kann weit draußen den alten Teil der eigenen Fläche durchstoßen, ohne sich lokal zu falten. Das regelt der reguläre Bereich nicht (siehe Offene Fragen).
- **Export.** Ein Face, das in die Fortsetzung reicht, wird beim Export (z. B. nach STEP) mit einem NURBS geschrieben, der die Fortsetzung als zusätzliche Spans ausschreibt, soweit das Face sie braucht.

## Analytische Geometrie

Die analytischen Typen sind klein und werden kopiert (siehe [Unveränderlich und geteilt](#unveranderlich-und-geteilt)). Ihre Lage im Raum trägt ein Koordinatensystem:

```
value class Frame
  Vec3 origin
  Vec3 x                        # Einheitsvektoren, paarweise senkrecht
  Vec3 y
  Vec3 z
  bool mirrored                 # z = −(x × y), linkshändig: nach einer Spiegelung

  def new(Vec3 origin, Vec3 z, Vec3 x_hint) -> Frame?
    # Rechtshändig: z normiert, x = x_hint ohne seinen Anteil entlang z, normiert, y = z × x. Leer, wenn x_hint parallel zu z ist
    # (innerhalb der Winkelauflösung).
  end

  def transformed(Transform t) -> Frame
    # origin mit apply_point, die Achsen mit apply_vector; mirrored umgeschaltet, wenn t.mirror?. Nur starre Bewegungen.
  end

  def local(Vec3 p) -> Vec3
    # Die Koordinaten von p in diesem Frame: ((p − origin) · x, (p − origin) · y, (p − origin) · z)
  end
end

value class Frame2
  Vec2 origin
  Vec2 x                        # Einheitsvektoren, senkrecht
  Vec2 y                        # x um +90° oder −90° gedreht: Ein Kreis kann in (u, v) im Uhrzeigersinn laufen
end
```

Alle drei Achsen werden gespeichert, nicht aus zweien berechnet: So hat ein transformiertes Frame genau die Bits, die die Transformation liefert, und eine gespiegelte Fläche behält ihre Parametrisierung. Dafür darf ein Frame linkshändig sein (`mirrored`). Die Normale ist immer S_u × S_v; in den Formeln unten ist σ = 1 und bei `mirrored` σ = −1.

Kurz: c_u = cos u, s_u = sin u, ebenso für v und t, und r(u) = c_u · x + s_u · y die radiale Richtung.

### Flächen

| Typ | Attribute | S(u, v) | S_u, S_v | Normale |
|---|---|---|---|---|
| Plane | `Frame frame` | o + u · x + v · y | x, y | σ · z |
| Cylinder | `Frame frame`, `f64 radius` (> 0) | o + ρ · r(u) + v · z, ρ = radius | ρ · r′(u), z | σ · r(u) |
| Cone | `Frame frame`, `f64 radius` (≥ 0, bei v = 0), `f64 half_angle` α (0 < α < π/2) | o + ρ(v) · r(u) + v · cos α · z, ρ(v) = radius + v · sin α | ρ(v) · r′(u), sin α · r(u) + cos α · z | σ · (cos α · r(u) − sin α · z) |
| Sphere | `Frame frame`, `f64 radius` (> 0) | o + ρ · (c_v · r(u) + s_v · z) | ρ c_v · r′(u), ρ · (−s_v · r(u) + c_v · z) | σ · (c_v · r(u) + s_v · z) |
| Torus | `Frame frame`, `f64 major` R, `f64 minor` r (> 0), R > −r und R ≠ 0 (das wäre eine Sphere) | o + (R + r c_v) · r(u) + r s_v · z | (R + r c_v) · r′(u), r · (−s_v · r(u) + c_v · z) | σ · (c_v · r(u) + s_v · z) |

Mit r′(u) = −s_u · x + c_u · y. Die höheren Ableitungen folgen in geschlossener Form durch Ableiten der Formeln (r″ = −r, Ableitungen von c_v und s_v entsprechend); bei Plane und Cylinder sind die meisten null.

| Typ | Perioden | Bereich (`domain`) | Parameter |
|---|---|---|---|
| Plane | keine | unbeschränkt | u, v Bogenlänge |
| Cylinder | (2π, leer) | v unbeschränkt | u Winkel, v Bogenlänge entlang der Achse |
| Cone | (2π, leer) | v > −radius / sin α, an der Spitze `Pole` | u Winkel, v Bogenlänge entlang der Mantellinie |
| Sphere | (2π, leer) | v ∈ [−π/2, π/2], beide Enden `Pole` | u Länge, v Breite |
| Torus, R > r | (2π, 2π) | unbeschränkt | u Winkel um die Achse, v Winkel um den Kreis des Rohrs |
| Torus, R = r | (2π, 2π) | unbeschränkt, Pol bei v = π | ebenso |
| Torus, \|R\| < r (Apple bei R > 0, Lemon bei R < 0) | (2π, leer) | v ∈ (−v_a, v_a) mit cos v_a = −R / r, an beiden Enden `Pole` | ebenso; im Bereich ist R + r c_v > 0 |

Warum diese Parametrisierungen: **u ist der Winkel, v die Bogenlänge**, wo die Fläche eine gerade Richtung hat. Davon gehen die Faltungen von [`PCurve.on`](geometrische-algorithmen.md#erzeugen-von-geometrie) aus (eine `Line2` mit konstantem v auf einem Cylinder ist ein Circle, eine mit Steigung 1 in v eine Line), und eine verschobene oder gedrehte Fläche behält ihre Parametrisierung, wie [Extrude](operationen.md#bedarf-an-die-schichten-darunter) es braucht. Die Normale zeigt bei rechtshändigem Frame nach außen, vom Inneren der Fläche weg. An den Polen sind die Formeln der Normale stetig und liefern den Grenzwert: bei der Sphere ±σ · z, an der Spitze des Cone die Normale der Mantellinie, die nur von u abhängt.

**Boxen** kommen aus den Extremen in geschlossener Form und sind bis auf den Torus exakt:

- **Bogen** eines Kreises mit Radius ρ über [u0, u1]: die Endpunkte und je Achse k des Raums die Punkte bei u = atan2(y_k, x_k) und u + π, soweit sie in [u0, u1] liegen.
- **Cylinder, Cone:** Bei festem u ist S linear in v, die Extreme liegen also auf den Rändern v0 und v1: die Box der beiden Bögen dort.
- **Sphere:** die Ecken, die Extreme der vier Randbögen und die sechs Punkte o ± radius · e_k (e_k die Achsen des Raums), soweit ihr (u, v) in region liegt.
- **Torus:** konservativ die Box der beiden Bögen mit Radius min und max von R + r c_v über [v0, v1], erweitert um [min, max] von r s_v entlang z.
- **Plane:** die vier Ecken.

**Normalenkegel:** Plane: Achse σ · z, Öffnung 0. Cylinder: Achse σ · r(u_m) in der Mitte u_m von [u0, u1], halber Winkel (u1 − u0) / 2; ab u1 − u0 ≥ π die Achse z mit halbem Winkel π/2. Cone: ebenso mit der Normale bei u_m und dem Winkel zu den Normalen bei u0 und u1; ab u1 − u0 ≥ π die Achse −σ · z mit halbem Winkel π/2 − α. Sphere und Torus haben dieselbe Abbildung (u, v) → Normale; der Winkel zwischen der Normale in der Mitte von region und jeder anderen ist nach der Dreiecksungleichung höchstens (v1 − v0) / 2 + (u1 − u0) / 2 · max cos v über [v0, v1], das ist der halbe Winkel.

**Spans** sind bei Winkeln die Viertel der Periode, bei Bogenlängen der ganze Bereich (eine Plane hat einen Span).

**`transformed`** wendet die Transformation auf das Frame an, alle anderen Attribute bleiben. Weil u und v am Frame hängen, behält die Fläche ihre Parametrisierung; eine Spiegelung kehrt über σ die Normale um, und die Operation, die spiegelt, dreht deshalb die Shells um.

#### Abstand und Umkehrung

Für die [Reduktion](#reduktion) beim Verfolgen und für Projektionen in geschlossener Form:

```
trait AnalyticSurface
  def signed_distance(Vec3 p) -> (f64, Vec3)
    # Abstand von p zur Fläche mit Vorzeichen (positiv auf der Seite der Normale) und sein Gradient, ein Einheitsvektor. Glatt in der
    # Nähe der Fläche; die Stellen, an denen er es nicht ist, nennt die Tabelle.
  end

  def uv_of(Vec3 p, Vec2 near) -> Vec2
    # (u, v) des Fußpunkts von p, periodische Richtungen um Vielfache der Periode so verschoben, dass sie near am nächsten liegen
    # (entrollt, siehe Periodische Flächen)
  end
end
```

Mit (a, b, h) = `frame.local(p)` und ρ_p = √(a² + b²) dem Abstand von der Achse:

| Typ | Abstand | (u, v) | Nicht glatt |
|---|---|---|---|
| Plane | σ · h | (a, b) | nirgends |
| Cylinder | σ · (ρ_p − radius) | (atan2(b, a), h) | auf der Achse, im Abstand radius von der Fläche |
| Cone | σ · ((ρ_p − radius) · cos α − h · sin α) | (atan2(b, a), (ρ_p − radius) · sin α + h · cos α) | an der Spitze und auf der Achse; gilt nur für Punkte, deren Fußpunkt auf der Hälfte des Cone liegt |
| Sphere | σ · (\|p − o\| − radius) | (atan2(b, a), atan2(h, ρ_p)) | im Mittelpunkt |
| Torus, R > r | σ · (√((ρ_p − R)² + h²) − r) | (atan2(b, a), atan2(h, ρ_p − R)) | auf dem Mittelkreis des Rohrs und auf der Achse |

Torus mit \|R\| ≤ r implementiert `AnalyticSurface` nicht: Sein Abstand ist auch auf dem Teil des Torus null, der nicht zur Fläche gehört.

### Kurven

| Typ | Attribute | C(t) | C′(t) | Periode | Länge über [t0, t1] |
|---|---|---|---|---|---|
| Line | `Vec3 origin`, `Vec3 direction` (Einheitsvektor) | origin + t · direction | direction | keine | t1 − t0 |
| Circle | `Frame frame`, `f64 radius` (> 0) | o + radius · r(t) | radius · r′(t) | 2π | radius · (t1 − t0) |
| Ellipse | `Frame frame`, `f64 major` a, `f64 minor` b (a ≥ b > 0) | o + a c_t · x + b s_t · y | −a s_t · x + b c_t · y | 2π | Quadratur |
| Line2 | `Vec2 origin`, `Vec2 direction` (≠ 0, beliebige Länge) | origin + t · direction | direction | keine | |
| Circle2 | `Frame2 frame`, `f64 radius` | o + radius · (c_t · x + s_t · y) | | 2π | |
| Ellipse2 | `Frame2 frame`, `f64 major`, `f64 minor` | o + a c_t · x + b s_t · y | | 2π | |

- **Line hat eine Richtung der Länge 1, Line2 nicht.** Der Parameter einer Line im Raum ist frei, also die Bogenlänge. Eine PCurve muss den Parameter ihrer Edge übernehmen, und dafür muss ihre Geschwindigkeit wählbar sein, z. B. die Line2 einer Helix auf einem Cylinder.
- **`Frame2` darf linkshändig sein**, damit ein Kreis, dessen Achse gegen die Normale der Plane zeigt, in (u, v) im Uhrzeigersinn läuft und trotzdem den Parameter des Kreises im Raum behält.
- **Boxen** exakt aus den Extremen wie bei den Bögen oben: bei der Ellipse je Achse k bei t = atan2(b · y_k, a · x_k) und t + π.
- **Tangentenkegel:** Line: Achse direction, halber Winkel 0. Circle: Achse r′(t_m) in der Mitte t_m von [t0, t1], halber Winkel (t1 − t0) / 2. Ellipse: Der Winkel ψ(t) der Tangente in der Ebene der Ellipse, atan2(b · c_t, −a · s_t) entrollt, wächst monoton mit t; Achse die Tangente beim mittleren Winkel (ψ(t0) + ψ(t1)) / 2, halber Winkel (ψ(t1) − ψ(t0)) / 2. Ab einem halben Winkel von π/2 bei beiden: Achse z, halber Winkel π/2, weil alle Tangenten in der Ebene liegen. Jeweils um die Winkelauflösung vergrößert.
- **Bereich:** Line und Line2 unbeschränkt, die anderen periodisch.
- **Spans:** Viertel der Periode, bei Line und Line2 der ganze Bereich.

## Prozedurale Geometrie

Prozedurale Geometrie ist durch eine Vorschrift definiert, nicht durch Kontrollpunkte: ein Schnitt zweier Surfaces, ein Offset, eine Extrusion. Sie ist exakt, wo eine NURBS-Darstellung nur angenähert wäre.

Eine prozedurale Geometrie darf die Solver der [Numerik](schichtenmodell.md#numerik) verwenden, um ihre eigene Definition auszuwerten (z. B. ein Newton-Verfahren, das einen Punkt auf beide Surfaces einer Schnittkurve zieht). Das ist ihr eigenes `eval`, keine Projektion. Die numerischen Verfahren selbst bleiben in der Numerik, damit kein Solver doppelt gebaut wird.

### IntersectionCurve

Schnittkurve zweier Surfaces. Definiert ist sie durch die beiden Surfaces und einen Startpunkt auf ihrem Schnitt: Sie ist der Ast des Schnitts durch diesen Punkt, so weit er reicht. Seine Punkte findet das [Verfolgen](#verfolgen-eines-asts), das zur Definition gehört und deshalb hier liegt. Welche Äste es gibt, wo sie beginnen und was an ihren Enden geschieht, entscheiden die [geometrischen Algorithmen](geometrische-algorithmen.md#ohne-geschlossene-form), die die Kurve erzeugen.

Die Führung, also die Punkte des Asts, wächst bei Bedarf: Verfolgt wird so weit, wie jemand die Kurve auswertet, in Stücken, von denen jedes nur aus seinem Vorgänger entsteht ([Kette](cache.md#kette)). Ausgewertet wird über einen Fit von Curve und beiden PCurves, der in denselben Stücken wächst. So ist die Kurve so weit fortgesetzt, wie ihr Ast reicht (siehe [Fortsetzung](#fortsetzung)), ohne dass jemand verlängern muss, und sie bleibt dasselbe unveränderliche Objekt.

```
class IntersectionCurve
  Surface a                     # Geteilt, nicht kopiert (siehe Unveränderlich und geteilt). Im Raum der World: die Surface aus branch,
  Surface b                     # mit placement transformiert (bei placement = Identität dasselbe Objekt)
  Shared<TracedBranch> branch   # Definition und Caches des Asts, in der Reihenfolge (a, b), in der er gebaut wurde; geteilt mit swapped
                                # und mit transformierten Kopien
  bool swapped                  # a und b sind gegenüber branch vertauscht: uv_a und uv_b werden beim Lesen getauscht
  Transform placement           # Starre Bewegung vom Raum, in dem branch verfolgt wurde, in die World; Identität, außer nach transformed

  def new(Surface a, Surface b, GuidePoint seed, bool closed, Side? implicit, f64? touch_zone_start, f64? touch_zone_end) -> IntersectionCurve
    # seed muss mit correct auf beiden Surfaces liegen. closed: Der Erzeuger hat beim Verfolgen festgestellt, dass der Ast zu seed
    # zurückkehrt (siehe Ende eines Asts). implicit: siehe Reduktion. Die Zonen: siehe Berührzonen.
  end

  def eval(f64 t) -> Vec3
    # Punkt der Curve bei t, aus dem Stück des Fits, das t enthält
  end

  def uv_a(f64 t) -> Vec2
    # (u, v) auf a bei t, aus dem Fit. Grundlage der PCurve auf a.
  end

  def uv_b(f64 t) -> Vec2
    # Ebenso auf b
  end

  def domain(f64 t0, f64 t1) -> CurveDomain
    # Der Teil von [t0, t1], über den der Ast reicht. Verfolgt dafür höchstens bis t0 bzw. t1. Endet der Ast vorher, ist der Grund
    # Singular oder der Grund der Surface, deren Bereich er verlässt (siehe Ende eines Asts).
  end

  def period -> f64?
    # Die Länge des Asts, wenn er geschlossen ist (closed), sonst leer
  end

  def exact(f64 t) -> GuidePoint
    # Exakter Punkt des Schnitts bei t: Der Punkt der Führung bei t (Guide.at) wird mit correct auf beide Surfaces gezogen, in der
    # Ebene senkrecht zur Tangente der Führung. In einer Berührzone wird stattdessen der Fußpunkt der Führung auf a genommen, weil der
    # Schnitt dort nicht genauer als die Toleranz definiert ist. Für Prüfungen (z. B. check_geometry) und zum Bauen des Fits.
  end

  def correct(Vec3 near, Vec3 tangent, Vec2 uv_a, Vec2 uv_b) -> Result<GuidePoint, SolveError>
    # Der Korrektor: zieht near auf beide Surfaces, in der Ebene durch near senkrecht zu tangent, mit uv_a und uv_b als Startwerten
    # (siehe Verfolgen eines Asts). Verwendet von exact, vom Verfolgen und von den geometrischen Algorithmen für Startpunkte, damit
    # alle denselben Punkt bitgleich gleich rechnen.
  end

  def swapped -> IntersectionCurve
    # Dieselbe Kurve mit vertauschten Rollen von a und b: dasselbe branch, swapped umgeschaltet. Parameter, Führung, Fit und Zonen
    # bleiben bitgleich, weil sie geteilt sind und nicht neu gerechnet werden.
  end
end

class TracedBranch
  # Der Ast in der Reihenfolge (a, b), in der er gebaut wurde, im Raum, in dem er verfolgt wurde
  Surface a                     # Die Surfaces, auf denen verfolgt wird; geteilt mit IntersectionCurve, solange placement die Identität ist
  Surface b
  GuidePoint seed               # Bei t = 0, exakt auf beiden Surfaces
  bool closed
  Side? implicit
  f64? touch_zone_start         # Länge der Zone am Anfang des Bereichs, in der sich a und b berühren. Leer: Sie schneiden sich dort.
  f64? touch_zone_end           # Ebenso am Ende
  Guide guide
  ChainCache<JointFit> fit_ahead    # Je Stück von guide.ahead ein Fit, jedes C2 an seinen Vorgänger (siehe Fit)
  ChainCache<JointFit> fit_behind   # Ebenso für guide.behind
end

class Guide
  # Die Punkte des Asts, wie das Verfolgen sie findet, in zwei Ketten von Stücken ab seed
  ChainCache<GuideChunk> ahead      # In Richtung wachsender t
  ChainCache<GuideChunk> behind     # In Richtung fallender t. Bei einem geschlossenen Ast nicht verwendet: t wird modulo period genommen.

  def at(f64 t) -> GuideNode
    # Punkt der Führung bei t: zwischen den beiden Knoten um t quintisch nach Hermite interpoliert aus Lage, Tangente und Krümmungsvektor
    # (stetig bis zur zweiten Ableitung, lokal, also unabhängig davon, wie weit schon verfolgt ist); uv_a und uv_b kubisch nach Hermite
    # aus ihren Ableitungen, die sich aus der Tangente über die Ableitungen der Surfaces ergeben. Nur ein Startwert für den Korrektor.
    # Baut die Stücke bis t.
  end
end

class GuideChunk
  GuideNode nodes[]             # In Richtung des Verfolgens; der erste ist der letzte des Vorgängers bzw. seed
  DomainLimit? limit            # Der Ast endet in diesem Stück aus diesem Grund; es ist das letzte der Kette
  bool closes                   # Nur bei closed: Der letzte Knoten ist seed bei t = period; es ist das letzte der Kette
end

value class GuideNode
  f64 t                         # Länge des Polygons der Knoten ab seed, in Richtung fallender t negativ
  Vec3 position
  Vec3 tangent                  # Einheitstangente in Richtung wachsender t
  Vec3 curvature                # Krümmungsvektor des Schnitts
  Vec2 uv_a                     # Entrollt, siehe Periodische Flächen
  Vec2 uv_b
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
  f64 error                     # Größte gemessene Abweichung dieses Stücks vom exakten Schnitt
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

#### Verfolgen eines Asts

Ein Stück der Führung entsteht aus dem letzten Knoten seines Vorgängers (beim ersten Stück aus seed) mit bis zu `GUIDE_CHUNK_STEPS` Schritten. `ahead` läuft in Richtung n_a × n_b, `behind` dagegen; n_a und n_b sind die Normalen von a und b. Ein Schritt vom Knoten k:

1. **Tangente und Krümmung.** T = ±(n_a × n_b) / |n_a × n_b|. Der Krümmungsvektor des Schnitts ist κ = α · n_a + β · n_b mit α + c · β = κ_a und c · α + β = κ_b, wobei c = n_a · n_b und κ_a, κ_b die Normalkrümmungen von a und b in Richtung T sind (zweite Fundamentalform). Die Determinante des Systems ist 1 − c² = sin² des Winkels zwischen den Normalen: Je tangentialer sich die Surfaces schneiden, desto größer wird κ.
2. **Schrittweite.** h = `MARCH_MAX_ANGLE` / |κ|, höchstens so groß, dass sich (u, v) jeder Surface in jeder Richtung um höchstens 1 / `MARCH_STEPS_PER_SPAN` der Breite des Spans ändert, in dem der Knoten liegt (Spans wie bei den [Abständen](geometrische-algorithmen.md#abstande)).
3. **Prädiktor.** p = position + h · T + h²/2 · κ. Startwerte in (u, v) aus der Verschiebung über die Ableitungen beider Surfaces (kleinste Quadrate, eine Gleichung im Raum, zwei Unbekannte).
4. **Korrektor** (`correct`): `Newton` der [Numerik](numerik.md#newton-fur-kleine-systeme) mit den vier Unbekannten (u_a, v_a, u_b, v_b) und den vier Gleichungen a(u_a, v_a) − b(u_b, v_b) = 0 und (a(u_a, v_a) − p) · T = 0, Ziel [`CORRECTOR_TARGET`](toleranzen.md#genauigkeit-von-naherungen), Schranken der Unbekannten aus `domain` beider Surfaces. Mit Reduktion zwei Unbekannte (siehe unten).
5. **Annehmen oder halbieren.** Der Schritt wird halbiert und wiederholt, wenn der Korrektor nicht konvergiert, wenn er p weiter als h · `MARCH_MAX_ANGLE` verschiebt (doppelt so weit, wie die Krümmung erwarten lässt: Er hätte einen anderen Ast gefunden) oder wenn sich die Tangente am neuen Punkt um mehr als `MARCH_MAX_ANGLE` gegen T gedreht hat. Wird h dabei kleiner als `MARCH_MIN_STEP`, endet der Ast (siehe unten).
6. **Neuer Knoten** mit t = t_k ± |neue Lage − Lage von k|, Tangente und Krümmung am neuen Punkt. In periodischen Richtungen läuft (u, v) über die Naht weiter (siehe [Periodische Flächen](#periodische-flachen)).

Alles ist deterministisch: Jeder Schritt hängt nur vom vorigen Knoten und den Surfaces ab. Ein Stück, das einmal gebaut ist, ist dasselbe, gleich wie weit danach noch verfolgt wird.

#### Ende eines Asts

| Ereignis | Ende |
|---|---|
| Newton kürzt den Schritt auf den Rand von `domain` einer Surface | Der Punkt auf dem Rand wird mit dem Korrektor bestimmt, bei dem die Gleichung der Ebene durch die Randbedingung ersetzt ist (u bzw. v gleich dem Randwert). Er ist der letzte Knoten, `limit` der Grund der Surface an dieser Seite. |
| h wird kleiner als `MARCH_MIN_STEP` | `limit` = `Singular`. Der letzte Knoten ist der kritische Punkt des Abstands der beiden Surfaces nahe dem letzten angenommenen Knoten (`Newton` auf dem Gradienten von ½ · \|a(u_a, v_a) − b(u_b, v_b)\|², vier Unbekannte), mit Tangente und Krümmung des vorigen Knotens; findet Newton ihn nicht, der letzte angenommene Knoten. Was dieser Punkt ist (Kreuzung, Berührung, Engstelle), entscheiden die geometrischen Algorithmen mit ihrer Toleranz. |
| Bei `closed`: Ein Knoten liegt näher als die nächste Schrittweite an seed, nachdem der Ast sich weiter als zwei Schrittweiten entfernt hatte, und seine Tangente weicht um weniger als `MARCH_MAX_ANGLE` von der an seed ab | Der letzte Schritt endet exakt auf seed, sein t ist `period`, das Stück `closes`. |

Ohne `closed` wird an seed nie geschlossen: Ein Ast, den der Erzeuger nur offen gesehen hat, läuft bei Bedarf weiter, auch um eine Schleife herum. Ob ein Ast geschlossen ist, steht damit in der Definition fest, statt davon abzuhängen, wie weit schon verfolgt wurde.

#### Reduktion

Ist eine der Surfaces eine Plane, ein Cylinder, eine Sphere, ein Cone (eine Hälfte, bis zur Spitze) oder ein Torus mit R > r, kann sie über ihren Abstand mit Vorzeichen eingehen statt über ihre Parametrisierung (`implicit`, siehe [Abstand und Umkehrung](#abstand-und-umkehrung)). Mit f ihrem Abstand (in geschlossener Form, Gradient der Länge 1, auf der Fläche die Normale) und s der anderen Surface löst der Korrektor nur noch zwei Unbekannte, (u, v) auf s, mit f(s(u, v)) = 0 und (s(u, v) − p) · T = 0. (u, v) auf der impliziten Fläche folgt aus dem Punkt in geschlossener Form, entrollt zum vorigen Knoten. Die Tangente ist dieselbe, n der impliziten Fläche ist der Gradient von f.

Apple, Lemon und Spindeltorus gehen nicht implizit ein: Ihr Abstand ist auch auf dem jeweils anderen Teil des Torus null, der nicht zur Fläche gehört. Welche Surface implizit eingeht, wählen die geometrischen Algorithmen; es steht in der Definition, damit `swapped` dieselbe Rechnung behält.

#### Warum so

- **PCurves mit demselben Parameter ohne Aufwand.** Jeder exakte Punkt liefert 3D und (u, v) auf beiden Surfaces gleichzeitig. Curve und PCurves werden gemeinsam gefittet und erfüllen die [Parametrisierung der PCurve](#parametrisierung-der-pcurve) von selbst.
- **Nur auswerten, was gebraucht wird.** Ein Stück der Führung und sein Fit entstehen erst, wenn jemand dort auswertet. Ein langer Ast, von dem ein Face nur ein kleines Stück braucht, kostet nur dieses Stück.
- **Fortgesetzt ohne Verlängern.** Braucht eine Operation die Kurve über ihre Edge hinaus (z. B. ein Blend, der über das Ende einer Kette hinausreicht), wertet sie dort aus. Es entsteht kein zweites Objekt, und alles, was auf die Kurve verweist, bleibt gültig.
- **Gespeichert wird die Definition.** a, b, seed, closed, implicit und die Zonen legen alles fest. Führung und Fit lassen sich beim Laden bitgleich neu bauen oder als Cache mitspeichern.
- **Schnelle Auswertung.** Nach dem ersten Zugriff kostet `eval` so viel wie ein NURBS.

Preis: `eval` weicht vom exakten Schnitt um `JointFit.error` ab, höchstens um [`FIT_ACCURACY`](toleranzen.md#genauigkeit-von-naherungen). Diese Abweichung geht in die Toleranz der Edge ein.

#### Berührzonen

Wo sich die Surfaces berühren, sind ihre Normalen parallel und der Korrektor schlecht konditioniert. Ein Ast endet deshalb an jedem Sonderpunkt (`Singular`), und eine Zone an diesem Ende sagt, wie weit dort nur der Fußpunkt der Führung gilt. Die Länge der Zone ist eine Entscheidung mit Toleranz; sie setzt der Erzeuger (siehe [Sonderpunkte](geometrische-algorithmen.md#sonderpunkte)).

### Kurve auf Fläche

Eine Curve, die durch eine PCurve auf einer Surface definiert ist: `surface(pcurve(t))`. Sie liegt exakt auf ihrer Surface. Kernel nennen das SP-Curve, STEP `pcurve`.

```
class SurfaceCurve implements CurveEval
  Surface surface               # Geteilt, nicht kopiert (siehe Unveränderlich und geteilt)
  PCurve pcurve                 # In (u, v) von surface, entrollt (siehe Periodische Flächen)

  def eval(f64 t) -> Vec3
    surface.eval(pcurve.eval(t))
  end

  def derivatives(f64 t, usize order) -> CurveDerivatives
    # Kettenregel aus den Ableitungen der PCurve und der Surface bis order: C′ = S_u·u′ + S_v·v′, die höheren Ordnungen ebenso
    # (Formel von Faà di Bruno)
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
- **Kontaktkurven von Verrundungen.** Blend und Nachbarfläche berühren sich tangential, der Tracer wäre dort schlecht konditioniert. Die Kontaktkurve ist eine Kurve auf Fläche des Blends mit der PCurve aus `contact_pcurve`, keine Parameterlinie, weil v unabhängig von den Kontaktpunkten ist (siehe [Blend](#blend)). Ein gefalteter Blend hat stattdessen exakte Lines bzw. Circles ([Falten](#falten)).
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
  Curve base                    # Liegt in einer Ebene senkrecht zu plane_normal, innerhalb der linearen Auflösung (Vorbedingung)
  Vec3 plane_normal             # Einheitsnormale der Ebene, in der versetzt wird (z. B. die Richtung einer Extrusion)
  f64 distance                  # Positiv: nach links, von der Seite von plane_normal aus gesehen, wie die Region links eines Loops

  def new(Curve base, Vec3 plane_normal, f64 distance, f64 t0, f64 t1) -> Result<OffsetCurve, OffsetError>
    # Wie bei OffsetSurface, mit der Krümmung von base in der Ebene im Bereich [t0, t1]: 1 − distance · κ > 0 mit κ der Krümmung mit
    # Vorzeichen, positiv, wo base nach links dreht
  end

  def eval(f64 t) -> Vec3
    # base(t) + distance · m(t) mit m = (plane_normal × base′(t)) / |plane_normal × base′(t)|, der Richtung nach links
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

Der Konstruktor garantiert den Offset in `region`. Außerhalb ist er wie jede Surface fortgesetzt (siehe [Fortsetzung](#fortsetzung)): `domain` ist der Bereich der Basis, gekürzt, wo 1 − distance·κ null wird (`Focal`). Wie die Schranken der Krümmung dafür berechnet werden, ist offen (siehe [Offene Fragen](#offene-fragen)).

### Extrusion und Revolution

```
class ExtrusionSurface implements SurfaceEval
  Curve profile                 # Beliebige Curve mit einem Tangentenkegel, auch prozedural, aber keine SurfaceCurve (siehe unten)
  Vec3 direction                # Einheitsvektor, v ist die Bogenlänge entlang direction

  def new(Curve profile, Vec3 direction) -> ExtrusionSurface
    # Vorbedingung: profile′ × direction ≠ 0 überall in domain des Profils, die Fläche ist also regulär. Die Erzeuger erfüllen sie,
    # weil sie ebene Profile entlang einer Richtung außerhalb ihrer Ebene extrudieren (Extrude scheitert sonst mit TooShort).
  end

  def eval(f64 u, f64 v) -> Vec3
    # profile(u) + v · direction
  end
end

class RevolutionSurface implements SurfaceEval
  Curve profile                 # Liegt in der Halbebene, die frame.x und frame.z aufspannen (Vorbedingung), keine SurfaceCurve
  Frame frame                   # origin auf der Achse, z die Achse, x zeigt in die Halbebene des Profils

  def eval(f64 u, f64 v) -> Vec3
    # profile(v), um die Achse um den Winkel u gedreht: o + ρ(v) · r(u) + h(v) · z mit ρ(v) = (profile(v) − o) · x, dem Abstand von
    # der Achse, und h(v) = (profile(v) − o) · z, der Höhe (r(u) siehe Analytische Geometrie)
  end
end
```

**Das Profil einer Revolution liegt in einer Ebene durch die Achse.** Dann ist die Fläche durch ihren Meridian (ρ(v), h(v)) bestimmt, ihre Formeln sind die des Torus mit einem allgemeinen Meridian statt eines Kreises, und regulär ist sie überall, wo das Profil es ist und die Achse nicht erreicht. Ein Profil außerhalb einer solchen Ebene (die windschiefe Linie des Hyperboloids) ersetzt `Curve.revolve` durch seinen Meridian, die Kurve aus Abstand und Höhe, bei einer Linie eine Hyperbel, exakt als rationale NURBS vom Grad 2. Verworfen: allgemeine Profile. Ihre Fläche ist dort singulär, wo die Tangente des Profils in Umfangsrichtung zeigt (eine zur Achse senkrechte windschiefe Linie ergibt einen Kreis, entlang dessen S_u ∥ S_v), und für ihren Normalenkegel gäbe es keine Schranke aus dem Tangentenkegel des Profils. Der Frame trägt alle drei Achsen, damit die Revolution unter einer Spiegelung ihre Parametrisierung behält, wie die analytischen Typen ([Frame](#analytische-geometrie)).

Warum ein eigener Typ, obwohl die Extrusion bzw. Revolution eines NURBS-Profils exakt als NURBS darstellbar wäre:

- Profile, die keine NURBS sind (IntersectionCurve, OffsetCurve), wären sonst nur angenähert.
- Algorithmen werden zu 2D-Problemen: Die Projektion auf eine Revolution ist die Projektion auf das Profil in der Meridianebene, der Schnitt einer Extrusion mit einer Ebene ist das verschobene Profil.

### Blend

Die Fläche einer Verrundung oder Fase zwischen zwei Trägern: meist den beiden Nachbarflächen der Kante, an einer Klippenkante eine Kante (siehe `BlendSupport`). Die Operation, die sie in den Body einbaut, steht in [Blend](blend.md). Die Definition ist exakt, die Auswertung läuft wie bei der [IntersectionCurve](#intersectioncurve) über einen Fit, der beim ersten Auswerten gebaut wird. So machen es Kernel auch.

**Definition:** Zu jedem Parameter t der verrundeten Kante gehört ein Querschnitt. Seine Mitte liegt in der Ebene senkrecht zur Kante bei `edge(t)`, seine Größe gibt der Verlauf des Querschnitts an der Stelle von t vor (siehe Verläufe unten). Beim kreisförmigen Querschnitt ist das die Kugel mit Radius r(t), die beide Nachbarn berührt. Davon gibt es in der Ebene senkrecht zur Kante vier, eine in jedem der vier Keile, in die die beiden Träger den Raum an der Kante teilen; gemeint ist die, deren Mitte auf der Seite `center` jedes Trägers liegt (siehe `BlendSupport` und Seite der Mitte unten). Die Fläche ist die Einhüllende dieser Kugeln, eine Kanalfläche: Jeder Querschnitt ist der Bogen des Kreises, in dem benachbarte Kugeln ineinander übergehen, zwischen den beiden Kontaktpunkten. Bei konstantem Radius steht dieser Kreis senkrecht auf der Bahn der Mitte, bei variablem Radius ist er dagegen gekippt, umso stärker, je schneller sich r ändert. Die Kontaktpunkte liegen exakt auf diesem Kreis, und die Fläche schließt dort tangential an die Nachbarn an. Der konstante Radius ist der Sonderfall mit konstantem Verlauf, nicht umgekehrt.

**Die Fläche reicht über die Kontaktpunkte hinaus.** Der Querschnitt bei t ist der volle Kreis bzw. die über die Kontaktpunkte hinaus fortgesetzte Gerade, nicht nur das Stück zwischen den Kontaktpunkten, und v misst die Lage darauf unabhängig von den Kontaktpunkten: v = 0 am Schulterpunkt, dem Punkt des Querschnitts, der der Kante am nächsten liegt; beim Kreis ist v der Winkel um die Mitte, beim Chamfer der Abstand auf der Geraden, beim Kegelschnitt sein rationaler Bézier-Parameter, um ½ verschoben. Die Kontaktkurven sind PCurves v_left(u) < 0 < v_right(u) auf dem Blend (`contact_pcurve`), das Face der Verrundung ist der Ausschnitt dazwischen. Warum: Am Auslauf einer Kante, wo die Träger tangential werden (siehe [Blend](blend.md#b-geometrie)), fallen die Kontaktpunkte zusammen. Der Kreis um die Mitte bleibt dort ein Kreis mit Radius r, die Fläche bleibt regulär, und nur der Ausschnitt zieht sich auf einen Punkt zusammen, wie jedes Face an einem Vertex. Liefe v von Kontakt zu Kontakt, hätte die Fläche dort einen Pol. Chamfer und Conic können nicht auslaufen: Die Gerade hält den Abstand ihrer Kontaktpunkte und läge am Auslauf auf den Trägern, der Kegelschnitt zieht sich mit seinen Kontrollpunkten auf einen Punkt zusammen. Die Operation lehnt beide an einem Auslauf ab. Der Kegelschnitt reicht deshalb genau von Kontakt zu Kontakt, v von −½ bis ½: Er braucht keine Fortsetzung für einen Auslauf, und fortgesetzt liefe ein hyperbolischer Kegelschnitt (rho über ½) bei einem Parameter in einen Pol, der von rho und damit von u abhängt, sodass der Bereich kein Rechteck wäre.

```
class BlendSurface implements SurfaceEval
  BlendSupport left             # Träger, geteilt, nicht kopiert (siehe Unveränderlich und geteilt). Welcher left ist: siehe Normale und Sinn von v
  BlendSupport right
  Shared<BlendSection> section  # Geteilt mit Face.blend, siehe Blend-Faces in der Topologie
  Curve edge                    # Die verrundete Kante, geteilt. Legt fest, welcher Querschnitt zu welchem t gehört (siehe Definition).
  f64 t0                        # Bereich der verrundeten Edge auf edge, für den Anteil der Bogenlänge in den Verläufen. Die Fläche
  f64 t1                        # reicht darüber hinaus, so weit domain (siehe Fortsetzung).
  Shared<BlendFits> fits        # NURBS-Näherung in Stücken, geteilt mit transformierten Kopien
  Transform placement           # Starre Bewegung vom Raum der Definition (left, right, edge) in die World; Identität, außer nach transformed

  def new(BlendSupport left, BlendSupport right, Shared<BlendSection> section, Curve edge, f64 t0, f64 t1) -> Result<BlendSurface, BlendSurfaceError>
    # Vorbedingung: Höchstens einer von left und right ist ein Träger Curve.
    # Prüft, dass es für jedes t in [t0, t1] einen Querschnitt gibt, der beide Träger berührt, mit der Mitte auf den Seiten center
    # beider Träger. Das scheitert, wenn sich der Radius schneller ändert, als die Mitte wandert, oder die Kante stärker gekrümmt ist
    # als der Radius; bei einem Träger Curve auch, wenn die beiden Lösungen zusammenfallen (siehe BlendSupport). Wie OffsetSurface.new: Ungültige
    # Blends werden nicht gebaut. Ausnahme ist ein Auslauf: An t0 oder t1 dürfen die Träger tangential sein. Der Querschnitt dort ist
    # der Grenzwert, seine Mitte S + r·n mit dem gemeinsamen Punkt S und der gemeinsamen Normale n, in geschlossener Form. Nur bei
    # Circular; Chamfer und Conic haben dort keinen Querschnitt (siehe Definition). Außerhalb von [t0, t1] endet domain in u dort, wo
    # es keinen Querschnitt mehr gibt (NoSection), die Kante endet oder ein Kontaktpunkt den Bereich seines Trägers verlässt.
  end

  def eval(f64 u, f64 v) -> Vec3
    # u ist der Parameter t der Kante, v die Lage auf dem Querschnitt (siehe Definition): die Kurven des Stücks des Fits, das u
    # enthält, bei u ausgewertet, und der Querschnitt in v in geschlossener Form (siehe Darstellung des Fits)
  end

  def exact(f64 u, f64 v) -> Vec3
    # Exakter Punkt über den Solver der Numerik: vier Unbekannte, (u, v) auf left und auf right, vier Gleichungen: Kontaktpunkt plus
    # σ · Radius · Normale ergibt auf beiden Seiten dieselbe Mitte, mit σ = 1 bei center Positive und σ = −1 bei Negative, und die Mitte
    # liegt in der Ebene senkrecht zur Kante bei u. Die Vorzeichen wählen eine der vier Lösungen, unabhängig vom Startwert. Bei einem
    # Träger Curve ist der Kontaktpunkt ein Punkt der Kurve und die Mitte liegt im Abstand r senkrecht zu ihr, eine Unbekannte weniger;
    # von den beiden Lösungen gilt die mit dem Drehsinn aus Turn.
    # Die Ableitung der Mitte nach u folgt aus demselben System nach dem Satz über implizite Funktionen: Mit F(x, u) = 0 dem System
    # und x seiner Lösung ist dx/du = −F_x⁻¹ · F_u, F_x die Jacobi-Matrix des letzten Newton-Schritts, F_u aus den Ableitungen der Kante
    # und des Verlaufs. dx/du legt die Ebene des Querschnitts fest (siehe Definition).
    # Dann der Punkt bei v auf dem Querschnitt. Am Auslauf ist das System singulär, weil die Träger tangential sind; dort gilt die
    # geschlossene Form der Mitte, und der Fit läuft mit der Führung des vorigen Querschnitts darauf zu, wie die IntersectionCurve
    # mit ihrer Führung. Für Prüfungen (z. B. check_geometry) und zum Bauen des Fits.
  end

  def contact(f64 u, SupportSide side) -> ContactPoint
    # Kontaktpunkt mit left bzw. right bei u: im Raum, auf dem Träger und auf dem Blend. Grundlage der PCurves der Kontaktkurve.
  end

  def contact_pcurve(SupportSide side, f64 u0, f64 u1) -> PCurve
    # Die Kontaktkurve im Parameterraum des Blends über [u0, u1]: v_side(u) als Nurbs2 mit dem Parameter u, ein Fit durch die v aus
    # contact. Der Bereich ist ein Parameter, weil die Fortsetzung eines Nurbs2 außerhalb seines Fits nicht mehr die Kontaktkurve ist.
    # Das Face der Verrundung ist der Ausschnitt zwischen den beiden Kontaktkurven.
  end

  def build_fit(SectionFit? previous) -> SectionFit?
    # Das nächste Stück des Fits: die Kurven des Querschnitts in u durch die exakten Querschnitte, adaptiv wie der Fit einer Kurve
    # (siehe Fit), über das Stück, C2 an previous. Leer, wo domain in u endet. Siehe Darstellung des Fits.
  end
end

enum BlendSupport
  # Invariante: center ist über den ganzen Bereich der BlendSurface konstant, auch über [t0, t1] hinaus. Hergestellt von der Operation:
  # Sie teilt jede Edge an ihren Auslaufpunkten, sodass ihre Konvexität einheitlich ist, und legt bei jedem Trägerwechsel ein neues
  # Stück mit neuer BlendSurface an (siehe Blend, Phasen A und B). Die Mitte kann die Seite eines Trägers nicht wechseln, ohne durch
  # ihn hindurchzugehen, also ohne dass r null wird.
  Surface(Surface surface, NormalSide center)
    # Der Querschnitt berührt die Fläche tangential; der Normalfall, die beiden Nachbarflächen der Kante.
    # center: Seite von surface, auf der die Mitte des Querschnitts liegt, relativ zur Normale von surface
  Curve(Curve curve, Turn center)
    # Klippenkante: Der Querschnitt berührt die Kurve, die Kugel rollt an ihr entlang (siehe Überlauf im Blend).
    # center: Drehsinn von der Normale n des anderen Trägers zur Richtung vom Fußpunkt P auf curve zur Mitte M, um die Tangente T
    # der Kante: Positive, wenn (n × (M − P)) · T > 0
end

enum NormalSide
  Positive                      # Die Mitte liegt auf der Seite, zu der die Normale der Surface zeigt
  Negative                      # Die Mitte liegt auf der Gegenseite
end

enum Turn
  Positive                      # Rechte-Hand-Regel um die Tangente der Kante
  Negative
end

enum SupportSide
  # Welcher Träger einer BlendSurface gemeint ist (siehe Normale und Sinn von v). Ein eigener Typ statt Side (A, B) der
  # IntersectionCurve, weil left und right eine Bedeutung haben (die Richtung von v), A und B nur eine Reihenfolge.
  Left
  Right
end

class BlendFits
  # Die Stücke des Fits einer BlendSurface, im Raum ihrer Definition
  ChainCache<SectionFit> ahead  # Das erste über [t0, t1], jedes weitere über die Länge t1 − t0 in Richtung wachsender u, C2 an seinen
                                # Vorgänger (siehe Fit)
  ChainCache<SectionFit> behind # Ebenso in Richtung fallender u, das erste C2 an das erste von ahead
end

class SectionFit
  # Ein Stück des Fits: die Kurven, die den Querschnitt über u beschreiben, kubisch, auf einem gemeinsamen Knotenvektor
  NurbsCurve curves[]           # Circular: (M, X, Y); Chamfer: (M, X); Conic: (L, H, R), siehe Darstellung des Fits
  f64 weight[]                  # Nur Conic: Kontrollwerte des Gewichts w(u) als kubischer Spline auf demselben Knotenvektor, alle positiv
  f64 error                     # Größte gemessene Abweichung der Fläche des Fits von der exakten Fläche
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
    # Wert an der Stelle fraction der Bogenlänge der Kante, von 0 bis 1; bei Part whole.at(f0 + fraction · (f1 − f0)).
    # Außerhalb von [0, 1] fortgesetzt, damit der Blend über seine Kante hinaus reicht (siehe Fortsetzung) und dabei so glatt bleibt
    # wie innen: Constant bleibt konstant, Linear setzt das erste bzw. letzte Stück als Gerade fort, Smooth wie eine NURBS-Kurve
    # mit abklingender Krümmung, Part über whole. Ein konstant fortgesetzter Radius hätte am Ende einen Knick in der Ableitung und
    # damit der Blend eine Kante. Wird der Wert ≤ 0, endet domain des Blends dort (NoSection).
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

Warum prozedural und nicht NURBS-Näherung: Eine Näherung schwingt und erzeugt Fehler, die spätere Operationen verstärken, und die Definition bleibt erhalten, wenn der Blend über seine Kante hinaus gebraucht oder sein Radius geändert wird. Der Fit-Cache macht eval nach dem ersten Zugriff so schnell wie ein NURBS.

- **Analytisch, wenn möglich** (siehe [Typen](#typen)): Rolling Ball mit konstantem Radius zwischen zwei Planes ist ein Cylinder, an einer Kreiskante ein Torus, auch ein Apple, bei passendem Radius eine Sphere. Ein Chamfer mit konstanten Abständen zwischen Planes ist eine Plane, an einer Kreiskante ein Cone. Mit variablem Verlauf bleibt alles ein Blend, auch zwischen zwei Planes. Wann und wie gefaltet wird, steht in [Falten](#falten). Die Geometrie weiß nach dem Falten nicht mehr, dass die Fläche eine Verrundung ist; das steht am Face (siehe [Blend-Faces](topologie.md#blend-faces)).
- **Variabler Radius ist kein Sonderfall**, nicht im Typ, nicht am Face, nicht beim Offset. Nur `Law` unterscheidet konstant und variabel. Die Stützstellen liegen als Anteil der Bogenlänge vor, damit derselbe Verlauf auf eine anders lange Kante abgebildet werden kann (Direct Editing, siehe Blend-Faces). Den Anteil liefert `Curve.length` über die Quadratur der Numerik.
- **Kontaktkurven.** Blend und Träger berühren sich tangential, der Tracer wäre dort schlecht konditioniert. Die Kontaktkurve ist eine [Kurve auf Fläche](#kurve-auf-flache) des Blends mit der PCurve aus `contact_pcurve`; die PCurve auf dem Träger ist ein Fit mit demselben Parameter u durch die `uv` aus `contact`. Beides zusammen liefert `Blended.contact` (siehe [Falten](#falten)). Am Auslauf enden beide PCurves auf dem Blend im selben Punkt (u, 0).
- **Normale und Sinn von v.** Mit T der Tangente der Kante (steigendes u) und e der Normale des Querschnitts im Schulterpunkt, zur Kante hin, wächst v in Richtung e × T; `right` ist der Träger auf dieser Seite, `left` der andere. Dann ist ∂u × ∂v im Schulterpunkt e: Die Normale der Fläche zeigt von der Mitte des Querschnitts weg, zur verrundeten Kante hin. Die Operation leitet daraus das Facing ab, konvex `Outward`, konkav `Inward` (siehe [Das Sheet im Blend](blend.md#das-sheet)).
- **Seite der Mitte.** Welche der vier Kugeln gemeint ist, steht in der Surface selbst (`BlendSupport.center`), weil `exact`, der Fit und `check_geometry` sie ohne Topologie auswerten und die Normale eines Trägers aus seiner Parametrisierung kommt, nicht aus dem `facing` seines Face. Die Operation setzt die Seiten aus Konvexität und `facing` ([B1 im Blend](blend.md#b-geometrie)). Bei einem Träger `Curve` liegen die beiden möglichen Mitten auf dem Kreis mit Radius r um den Fußpunkt P und auf dem Offset des anderen Trägers, spiegelbildlich zur Geraden durch P in Richtung von dessen Normale n; das Vorzeichen von (n × (M − P)) · T trennt sie genau. Fallen sie zusammen (M − P parallel zu n), endet der Querschnitt (`NoSection`). Dieselben Seiten bestimmen beim Chamfer und beim Kegelschnitt, auf welcher Seite der Kante die Kontaktpunkte liegen: Der Kontaktpunkt auf einem Träger liegt auf der Seite, auf der die Mitte bezüglich des anderen Trägers liegt. Beim Kreis zwischen ebenen Trägern folgt das aus σ_B · n_B · (C_A − E) = r · (1 − σ_A σ_B cos θ) ≥ 0 mit C_A dem Kontaktpunkt auf A, E dem Punkt der Kante und θ dem Winkel zwischen den Normalen, gleich null nur, wo die Träger tangential sind. `transformed` ändert die Seiten nicht: Die Träger bleiben im Raum der Definition, `placement` bildet erst das Ergebnis ab, auch unter einer Spiegelung. Kosten: ein Byte pro Träger, keine Rechnung. Verworfen: die Seite am Face (`Face.blend`), denn dann wäre die Surface nicht mehr in sich vollständig, `exact`, Fit und Prüfung bräuchten die Topologie, und geteilte Geometrie hätte keine eindeutige Bedeutung; die Mitte, die der Kante am nächsten liegt, denn bei zwei senkrechten Planes liegen alle vier Mitten im Abstand r√2 von der Kante; nur Stetigkeit (Newton vom vorigen Querschnitt aus), denn `exact` wird an beliebigem u aufgerufen und der Fit beginnt bei t0 ohne Vorgänger, sodass die Lösung von der Reihenfolge der Aufrufe abhinge, was weder deterministisch ist noch zum [Cache](cache.md) passt; ein Vorzeichen am Radius, denn ein Bit für zwei Träger unterscheidet nur zwei der vier Keile.
- **Eckflächen**, wo drei oder mehr Verrundungen zusammenlaufen, sind NURBS: getrimmte Höhenfelder, gefittet an ein n-seitiges Patch (siehe [Eckfläche eines Blends](geometrische-algorithmen.md#eckflache-eines-blends)). Kernel haben dafür einen eigenen prozeduralen Typ mit n-seitigem Parameterraum.
- **Offset** eines Blends mit kreisförmigem Querschnitt um d, entlang seiner Normale wie jeder Offset, also von der Mitte weg: der Blend zwischen den Nachbarn, jeder um d von der Mitte weg versetzt (ein Träger mit `center` σ um −σ · d entlang seiner Normale), mit dem um d vergrößerten Verlauf des Radius und denselben Seiten `center`, exakt: Die Mitten bleiben dieselben, weil der Abstand zu den versetzten Nachbarn um d größer ist, und die Einhüllende der um d größeren Kugeln ist der Offset der Kanalfläche. Ein negatives d verkleinert den Radius; wo r + d nicht positiv ist, endet der Bereich (`NoSection`). Die Seiten bleiben, weil die Mitte im Abstand r + d auf derselben Seite jedes versetzten Trägers liegt. Der Offset eines Chamfers ist keine Regelfläche mehr und wird eine OffsetSurface mit dem Blend als Basis.
- **Deterministisch**, weil der Solver der Numerik und der Fit es sind.

**Darstellung des Fits.** Gefittet werden nicht Punkte der Fläche, sondern die Kurven, die den Querschnitt über u beschreiben; in v wird der Querschnitt in geschlossener Form ausgewertet. Mit M(u), X(u), Y(u) usw. den Kurven eines `SectionFit`:

| Querschnitt | Fläche | Kurven | Bereich in v |
|---|---|---|---|
| `Circular` | S = M + cos v · X + sin v · Y | M die Mitte des Querschnitts, X der Radius-Vektor zum Schulterpunkt, Y der Radius-Vektor um 90° weiter in der Ebene des Kreises, in Richtung wachsender v (siehe Normale und Sinn von v) | periodisch, 2π |
| `Chamfer` | S = M + v · X | M der Schulterpunkt, X die Einheitsrichtung der Geraden in Richtung wachsender v | unbeschränkt |
| `Conic` | S = ((1 − s)² · L + 2 s (1 − s) · H + s² · R) / ((1 − s)² + 2 s (1 − s) · w + s²) mit s = v + ½ | L und R die Kontaktpunkte links und rechts, H = w · K mit K dem Schnittpunkt der Tangenten der Träger in der Ebene des Querschnitts und w = rho / (1 − rho) | [−½, ½] |

Warum so und nicht als NURBS-Fläche über (u, v):

- **Kein Bereich in v zu wählen.** Eine Fläche als Fit braucht einen Bereich und Knoten in v, die über alle Stücke in u gleich bleiben müssen, damit die Stücke C2 aneinander anschließen; ein Bereich, der die Kontaktkurven überall enthält, ließe sich nicht vorab und nicht kanonisch festlegen, weil die Kurve nur so weit gebaut wird, wie jemand auswertet. Mit Kurven über u entfällt die Frage: Der Querschnitt ist in v exakt, über jeden Winkel und jede Länge.
- **Billiger.** Pro Stelle in u ein exakter Querschnitt (ein Newton-System für die Mitte), statt eines Rasters exakter Punkte in u und v. Gespeichert werden drei kubische Kurven statt eines Netzes, das in v so viele Spans bräuchte, wie der Winkel des Querschnitts verlangt (etwa 19 je Radiant bei r = 10 mm und `FIT_ACCURACY`).
- **Exakt in v.** Der Kreis bleibt ein Kreis mit konstantem Radius über v, auch am Auslauf; nur die Lage, Größe und Neigung des Querschnitts über u ist gefittet.

Der **Fehler** eines Stücks wird an `FIT_SAMPLES_PER_SPAN` Stellen je Span in u gegen den exakten Querschnitt gemessen: bei `Circular` als |ΔM| + √(|ΔX|² + |ΔY|²), eine Schranke über alle v, weil |cos v · a + sin v · b| ≤ √(|a|² + |b|²); bei `Chamfer` als |ΔM| + v_max · |ΔX| mit v_max dem doppelten größten Abstand eines Kontaktpunkts vom Schulterpunkt im Stück, weil der Fehler mit v wächst und niemand den Blend weiter als den Querschnitt zwischen den Kontakten braucht; bei `Conic` als Abstand der Fläche vom exakten Kegelschnitt an `FIT_SAMPLES_PER_SPAN` Stellen in s. Ein Kontrollwert von w, der nicht positiv ist, gilt wie ein zu großer Fehler: Der Span wird halbiert.

**Boxen und Normalenkegel** kommen aus derselben Fläche in Bernstein-Form, je Span in u und Stück in v, und werden mit den Funktionen der [NURBS](nurbs.md#box) auf diesem Stück berechnet (`PatchBuffer`, `NormalBuffer.cone`). Die Form ist exakt die ausgewertete Fläche, also eine harte Schranke:

- **`Circular`:** Ein Bogen über [v0, v1] mit θ = v1 − v0 ≤ π/2 und m seiner Mitte ist ein rationaler quadratischer Bézier-Bogen mit den Kontrollpunkten (cos v0, sin v0), (cos m, sin m) / cos(θ/2) und (cos v1, sin v1) und den Gewichten 1, cos(θ/2), 1. Mit P_i der i-ten Bézier-Kontrollpunkte von M, X, Y im Span in u sind die homogenen Kontrollpunkte der Fläche (M_i + cos v0 · X_i + sin v0 · Y_i, 1), (cos(θ/2) · M_i + cos m · X_i + sin m · Y_i, cos(θ/2)) und (M_i + cos v1 · X_i + sin v1 · Y_i, 1): rational vom Grad (3, 2), alle Gewichte positiv. Ein Bereich in v wird an den Vierteln der Periode in Stücke geteilt; die Parametrisierung des Bézier-Bogens ist nicht der Winkel, aber Bild und Normalen sind dieselben, und mehr brauchen Box und Kegel nicht.
- **`Chamfer`:** linear in v, die Kontrollpunkte M_i + v0 · X_i und M_i + v1 · X_i, Grad (3, 1); ein unbeschränkter Bereich in v ergibt eine unbeschränkte Box und den Kegel π, wie der Strahl einer NURBS.
- **`Conic`:** die homogenen Kontrollpunkte (L_i, 1), (H_i, w_i), (R_i, 1), Grad (3, 2) über s, alle Gewichte positiv. Gefittet wird deshalb der homogene Mittelpunkt H = w · K und nicht K: Getrennt gefittet wäre w · K ein Produkt zweier kubischer Splines vom Grad 6 in u.

Die **Ableitungen** folgen aus den Formeln der Tabelle: nach u aus den Ableitungen der Kurven (und von w), nach v in geschlossener Form (bei `Circular` die Ableitungen von cos und sin, bei `Conic` die einer rationalen Funktion in s).

Preis: eval weicht von der exakten Fläche um `SectionFit.error` ab, höchstens um [`FIT_ACCURACY`](toleranzen.md#genauigkeit-von-naherungen). Diese Abweichung geht in die Toleranz der Kontakt-Edges ein. Dazu die Bogenlänge der Kante für die Verläufe, eine Quadratur pro exaktem Punkt, die nur beim Bauen des Fits und bei Prüfungen anfällt.

#### Falten

Ob ein Blend analytisch ist, folgt aus den Typen seiner Kante und seiner Träger, wenn die Kante auf beiden Trägern liegt. Ist die Kante eine Line und bleiben beide Träger unter Verschiebung entlang der Line gleich, ist jeder Querschnitt derselbe, nur verschoben; ist sie ein Circle und bleiben beide Träger unter Drehung um seine Achse gleich, ist jeder Querschnitt derselbe, nur gedreht. Dann genügt ein einziger Querschnitt, und die Fläche ist die Verschiebung bzw. Drehung seiner Kurve: Ein Kreis ergibt Cylinder, Torus oder Sphere, eine Gerade Plane, Cone oder Cylinder. Eine Toleranz braucht das nicht: Ob die Kante auf den Trägern liegt, hat die Topologie festgehalten, als die Edge entstand, und der Rest sind Typen.

```
extension Surface
  def blend(BlendSupport left, BlendSupport right, Shared<BlendSection> section, Curve edge, f64 t0, f64 t1, bool on_supports) -> Result<Blended, BlendSurfaceError>
    # Fläche eines Blend-Stücks mit ihren Kontakt- und Querkurven, gefaltet, wenn möglich. Parameter wie BlendSurface.new.
    # on_supports: edge liegt auf beiden Trägern, z. B. weil sie die Edge zwischen deren Faces ist. Das weiß nur der Aufrufer aus
    # der Topologie; ohne es wird nie gefaltet.
    # Vorbedingung bei on_supports: Eine Line auf einer ExtrusionSurface ist eine ihrer Mantellinien (siehe Wann).
    # 1. Symmetrie: symmetry = Symmetry.of(edge). Gefaltet wird nur, wenn on_supports, symmetry nicht leer, beide Träger
    #    BlendSupport.Surface, beide surface.invariant_under?(symmetry) und section Circular oder Chamfer mit nur Law.Constant.
    #    Sonst: Blended.new(BlendSurface.new(left, right, section, edge, t0, t1)?).
    # 2. Querschnitt bei t0 (siehe Querschnitt): Mitte M bzw. Schulterpunkt S, Kontaktpunkte links und rechts, ihr v auf dem Blend.
    # 3. Fläche aus Querschnitt und Symmetrie (siehe Ergebnis). Bei Rotation wird nicht gefaltet, wenn M jenseits der Achse liegt
    #    (R < 0) oder ein Kontaktpunkt nicht echt auf der Seite der Achse, auf der edge(t0) liegt; weiter wie im Sonst von Schritt 1.
    # 4. normal_reversed: Skalarprodukt der Normale von surface und der Normale des Blends im Schulterpunkt bei t0 (von der Mitte des
    #    Querschnitts weg, siehe Normale und Sinn von v) ist negativ. Beide sind dort parallel, das Vorzeichen ist eindeutig.
  end

  def invariant_under?(Symmetry symmetry) -> bool
    # Ob die Fläche unter der Bewegung von symmetry gleich bleibt. Vorbedingung: Die Kante, aus der symmetry stammt, liegt auf der
    # Fläche. Siehe Wann.
  end
end

enum Symmetry
  # Eine Bewegung, unter der die Kante gleich bleibt und die den Querschnitt bei t in den bei t + dt bringt
  Translation(Vec3 direction)   # Kante Line: ihre Richtung, ein Einheitsvektor; der Parameter der Line ist die Bogenlänge
  Rotation(Frame frame)         # Kante Circle: Frame.new(o, x × y, x) aus o, x, y ihres Frames, rechtshändig; ihr Parameter ist
                                # der Winkel um frame.z, von frame.x nach frame.y

  def of(Curve edge) -> Symmetry?
    # Translation bei einer Line, Rotation bei einem Circle, sonst leer
  end

  def motion(f64 dt) -> Transform
    # Verschiebung um dt · direction bzw. Drehung um die Achse (frame.origin, frame.z) um den Winkel dt
  end
end

class Blended
  # Die Fläche eines Blend-Stücks mit allem, was die Operation für ein Stück braucht, gefaltet oder nicht, wie Extruded für Extrude:
  # Wer die Fläche baut, kennt die Kurven auf ihr exakt, ein späteres Projizieren wäre langsamer und nur genähert.
  Surface surface               # Gefaltet: Cylinder, Torus, Sphere, Plane oder Cone; sonst eine BlendSurface
  bool normal_reversed          # Die Normale von surface zeigt gegen die Normale des Blends (von der Mitte des Querschnitts weg)
  Symmetry? symmetry            # Gefaltet: die Symmetrie; leer bei einer BlendSurface
  f64 t_ref                     # Gefaltet: Parameter der Kante des Querschnitts, aus dem gefaltet wurde (t0)
  ContactPoint contact_ref[2]   # Gefaltet: die Kontaktpunkte links und rechts bei t_ref, mit (u, v) auf ihrem Träger und v auf dem Blend

  def new(BlendSurface surface) -> Blended
    # Nicht gefaltet: normal_reversed false, symmetry leer
  end

  def contact(SupportSide side, f64 u0, f64 u1) -> ContactCurve
    # Die Kontaktkurve mit dem Träger side über [u0, u1], im Parameter der Kante.
    # Gefaltet: die Bahn von contact_ref[side] unter symmetry.motion(t − t_ref), eine Line bzw. ein Circle um die Achse; auf surface
    # die Isolinie, auf die das v des Kontaktpunkts nach der Tabelle in Ergebnis fällt; auf dem Träger die Isolinie durch sein (u, v),
    # auf einer Plane die Line2 bzw. der Circle2 in den Koordinaten ihres Frames. Alle exakt, über [u0, u1] hinaus definiert.
    # Sonst: SurfaceCurve auf der BlendSurface mit contact_pcurve(side, u0, u1), auf dem Träger ein Fit mit FIT_ACCURACY durch die
    # (u, v) aus contact, mit demselben Parameter.
  end

  def cross(f64 u) -> PCurve
    # Die Querkurve bei u als PCurve auf surface, mit v des Blends als Parameter: gefaltet die Isolinie nach der Tabelle in Ergebnis,
    # sonst die Line2 u = const der BlendSurface. Die Curve dazu liefert PCurve.on.
  end
end

class ContactCurve
  Curve curve                   # Im Raum, im Parameter der Kante: gefaltet Line bzw. Circle, sonst SurfaceCurve auf der BlendSurface
  PCurve on_blend               # Auf Blended.surface
  PCurve on_support             # Auf dem Träger
  f64 deviation                 # Größte Abweichung zwischen curve und den beiden PCurves: gefaltet 0, sonst die Fehler der Fits
end
```

**Wann.** `invariant_under?` braucht keine Toleranz, weil die Vorbedingung festlegt, wie die Kante auf der Fläche liegt:

| Träger | Translation (Kante Line) | Rotation (Kante Circle) | Warum |
|---|---|---|---|
| Plane | ja | ja | Eine Line in der Plane: Die Plane enthält ihre Richtung. Ein Circle in der Plane: Die Plane steht senkrecht auf seiner Achse. |
| Cylinder | ja | ja | Eine Line auf einem Cylinder ist eine Mantellinie, parallel zur Achse. Ein Circle auf ihm ist ein Breitenkreis, weil jeder schräge ebene Schnitt eine Ellipse ist. |
| Cone | nein | ja | Eine Line auf einem Cone ist eine Mantellinie durch die Spitze; entlang ihr bleibt er nicht gleich. Ein Circle auf ihm ist ein Breitenkreis. |
| Sphere | – | ja | Jeder Circle auf einer Sphere hat seine Achse durch ihre Mitte. Lines gibt es auf ihr nicht. |
| Torus | – | wenn der Abstand δ der Mitte des Circle von der Achse des Torus näher an 0 liegt als an min(r, \|R\|) | Circles auf einem Torus sind Breitenkreise (Mitte auf der Achse), Meridiane (δ = \|R\|) und Villarceau-Kreise (δ = r). Die Vorbedingung legt δ auf einen dieser Werte fest; einen knappen Fall gibt es nicht. |
| ExtrusionSurface | ja | nein | Vorbedingung: Eine Line auf ihr ist eine Mantellinie. Lines auf einer ExtrusionSurface entstehen nur als Seitenkanten von [Extrude](operationen.md#extrude) und aus der geschlossenen Form der parallelen Richtung (Familie P in [Geschlossene Formen](geometrische-algorithmen.md#geschlossene-formen)); ein Schnitt quer über ein gerades Stück des Profils wird verfolgt und ist eine IntersectionCurve. |
| alle anderen | nein | nein | RevolutionSurface: Ob ein Circle auf ihr ein Breitenkreis ist, lässt sich nicht ohne Toleranz entscheiden, weil ihr Profil Kreisbögen enthalten kann; sie entsteht weder aus Extrude noch aus Boolean oder Blend. NURBS, Offset und Blend haben keine Symmetrie, die ihr Typ verrät. |

**Querschnitt.** Gerechnet wird in der Ebene Π senkrecht zur Kante durch E = edge(t0), bei einer Rotation in der Halbebene von E mit den Koordinaten ρ (Abstand von der Achse, positiv auf der Seite von E) und h (entlang frame.z). In Π ist jeder Träger eine Kurve: bei Translation die Plane eine Gerade, der Cylinder ein Kreis, die ExtrusionSurface ihr Profil, in Π verschoben; bei Rotation die Plane eine Gerade h = const, der Cylinder eine Gerade ρ = const, der Cone eine schräge Gerade, Sphere und Torus ein Kreis.

- **Circular:** M ist der Schnitt der beiden Kurven, jede um r zur Seite `center` ihres Trägers versetzt (`Positive` entlang der Normale, `Negative` dagegen). Ein versetzter Kreis ist ein Kreis, eine versetzte Gerade eine Gerade; ihr Schnitt ist linear (Gerade mit Gerade) oder quadratisch (mit einem Kreis), bis zu zwei Lösungen. Die Seiten `center` legen den Keil fest; von zwei Lösungen gilt die, die näher an E liegt, denn die andere gehört zur gegenüberliegenden Seite des Kreises. Jeder Kontaktpunkt ist der Fußpunkt von M auf seinem Träger, M minus r mal die Normale zur Seite `center`, sein (u, v) auf dem Träger aus `uv_of` ([Abstand und Umkehrung](#abstand-und-umkehrung)); beim Torus mit \|R\| ≤ r, der `AnalyticSurface` nicht implementiert, aus derselben Formel für (u, v), die für Punkte auf der Fläche gilt. Mit einer ExtrusionSurface gibt es keine geschlossene Form; M und die Kontaktpunkte kommen aus demselben System wie `exact`, ein Newton bei t0. Das Ergebnis ist trotzdem ein Cylinder.
- **Chamfer:** Die Kontaktpunkte liegen nach der Definition des Chamfers in den Abständen left und right von der Kante (zur Definition auf gekrümmten Trägern siehe [Offene Fragen](#offene-fragen)); auf Geraden und Kreisen in Π in geschlossener Form. Der Querschnitt ist die Gerade durch beide, mit S und X wie in [Darstellung des Fits](#blend).

Weil M in geschlossener Form entsteht, ist R = ρ(M) bei einem Radius gleich dem Radius des Zapfens oder der Bohrung exakt null (R = ρ − r), nicht nur fast. Daraus folgt die Sphere in der Tabelle unten.

**Ergebnis.** e ist die Einheitsrichtung von M zum Schulterpunkt, d die Richtung der Translation, o, x, y, z das Frame der Rotation und β der Winkel von e in der Halbebene, also e = cos β · r(t0) + sin β · z. (u, v) sind die Parameter des Blends, u = t.

| Symmetrie | Querschnitt | Fläche | (u, v) auf surface |
|---|---|---|---|
| Translation | Kreis | Cylinder, `Frame.new(M − t0 · d, −d, e)`, Radius r | (v, −u) |
| Translation | Gerade | Plane, `Frame.new(S − t0 · d, d × X, d)`, also x = d, y = X | (u, v) |
| Rotation | Kreis, R > 0 | Torus, `Frame.new(o + h(M) · z, z, x)`, major R, minor r; Apple, wenn R < r | (u, v + β) |
| Rotation | Kreis, R = 0 | Sphere, `Frame.new(M, z, x)`, Radius r | (u, v + β) |
| Rotation | Kreis, R < 0 | nicht gefaltet: Die Kante ist stärker gekrümmt als der Radius, `BlendSurface.new` scheitert mit `NoSection` | – |
| Rotation | Gerade, X_ρ ≠ 0 und X_h ≠ 0 | Cone mit ε = Vorzeichen von X_ρ, η = Vorzeichen von ε · X_h: `Frame.new(o + h(S) · z, η · z, x)`, radius ρ(S), α = atan2(\|X_ρ\|, \|X_h\|) | (η · u, ε · v) |
| Rotation | Gerade, X_ρ = 0 | Cylinder, `Frame.new(o + h(S) · z, z, x)`, Radius ρ(S) | (u, X_h · v) |
| Rotation | Gerade, X_h = 0 | Plane, `Frame.new(o + h(S) · z, z, x)` | nicht affin: (ρ(S) + X_ρ · v) · (cos u, sin u); Querkurven sind radiale Line2, Kontaktkurven Circle2 um (0, 0) |

X_ρ und X_h sind die Komponenten von X entlang r(t0) und z. Die Vergleiche mit 0 sind exakt, wie die Prüfungen im Konstruktor des Offsets: Ob ein Wert fast null ist und z. B. die Topologie sich ändert (ein Deckel, der bei R ≈ 0 auf einen Punkt schrumpft), entscheidet die Operation, nicht die Geometrie. Die Frames sind so gewählt, dass u auf surface linear in t ist und Querkurven und Kontaktkurven Isolinien mit Steigung ±1 sind. Eine Querkurve, die ein gefaltetes Stück mit einem ungefalteten Nachbarn teilt, hat deshalb auf beiden Seiten v des Blends als Parameter.

**Was das Falten nicht ändert.** Kante und Träger sind entlang der Symmetrie unbeschränkt bzw. periodisch, die Kontaktpunkte bleiben auf ihren Isolinien und verlassen den Bereich ihres Trägers nie. Die gefaltete Fläche reicht also so weit, wie die BlendSurface reichen würde, und [Verlängern im Blend](blend.md#verlangern) bleibt, wie es ist. Einen Auslauf gibt es nicht, weil die Öffnung entlang der Kante gleich bleibt. Kontaktkurven laufen nie rückwärts: Bei Translation sind sie parallele Lines, bei Rotation Circles mit ρ > 0 (Schritt 3) im Drehsinn der Kante.

**Nach einem Trägerwechsel** bekommt ein Stück `on_supports` = false, weil die Kante nicht auf dem neuen Träger liegt; ohne diese Vorbedingung müsste das Falten mit Toleranz entscheiden. Häufige Fälle gehen dabei nicht verloren: War das Stück vor dem Wechsel gefaltet, bleibt die glatte Kante zwischen altem und neuem Träger unter der Symmetrie gleich, wenn auch der neue Träger es tut, ist also eine Gerade parallel zu d bzw. ein Breitenkreis, und die Kontaktkurve, selbst eine solche Linie, überquert sie nie. Ein Stück hinter einem Trägerwechsel ist deshalb nur in Fällen faltbar, in denen schon das Stück davor nicht gefaltet war.

**Prüfung gegen den allgemeinen Fall.** Wie jeder Spezialfall liefert das Falten innerhalb der linearen Auflösung dieselbe Fläche wie die BlendSurface und wird dagegen getestet: `surface` bei den Parametern nach der Tabelle gegen `exact` derselben BlendSurface, `contact` gegen ihr `contact`, an Stichproben für jede Zeile der Tabellen, dazu R knapp über null und Kontaktpunkte nahe der Achse.

**Kosten.** In geschlossener Form O(1): ein Schnitt zweier Geraden oder einer quadratischen Gleichung, einige Dutzend Gleitkommaoperationen, keine Allokation außer dem Ergebnis (eine analytische Fläche, Frame und bis zu zwei f64). Mit einer ExtrusionSurface ein Newton, je Schritt eine Auswertung des Profils. Der Fit einer BlendSurface (`BlendFits`, einige KB je Stück) wird für gefaltete Stücke nie gebaut, und spätere Booleans und Blends über diese Faces schneiden in geschlossener Form, statt zu verfolgen.

Verworfen:

- **In den geometrischen Algorithmen mit Toleranz**, wie `Curve.extrude`: Ob die Kante parallel zur Achse eines Trägers liegt, ist mit der Edge schon entschieden. Ein zweites Fragen widerspräche [Jede Frage nur einmal stellen](toleranzen.md#jede-frage-nur-einmal-stellen) und könnte im Grenzfall anders ausfallen als beim Anlegen der Edge.
- **In der Operation:** `blend!` müsste die Formeln der analytischen Typen kennen, und Offset und Direct Editing, die Blends neu anlegen, bräuchten sie ebenfalls.
- **Im Konstruktor `BlendSurface.new`:** Er liefert eine BlendSurface, keine Surface; das Falten steht deshalb wie `Surface.offset` neben dem Konstruktor des prozeduralen Typs.
- **Eine Tabelle der Typpaare:** Sie wächst quadratisch mit den Typen und hat die ExtrusionSurface übersehen, die häufigste Wand eines Extrude-Kernels. Die Symmetrie wächst linear: eine Zeile je Typ.
- **Mitte über `exact` auch für analytische Träger:** ein Newton, wo eine geschlossene Form genügt, und nur die geschlossene Form liefert R = 0 exakt.

### Methoden der prozeduralen Typen

Die Traits versprechen für jeden Typ dasselbe: Ableitungen bis `MAX_DERIVATIVE_ORDER`, Boxen und Kegel, die das Bild eines Bereichs sicher enthalten, Spans, auf die sich die Konstanten pro Span beziehen, und `transformed` mit derselben Parametrisierung. Die prozeduralen Typen erfüllen das nach diesen Regeln:

1. **Zusammengesetzte Typen rechnen aus ihren Bestandteilen.** Extrusion, Revolution, Offset, Kurve auf Fläche und OffsetCurve rufen die Methoden ihrer Bestandteile und setzen das Ergebnis in geschlossener Form zusammen: Ableitungen mit der Kettenregel, Boxen und Kegel mit Schranken, die konservativ sind, wenn die der Bestandteile es sind. Es wird nicht abgetastet.
2. **Typen mit Fit rechnen aus dem Fit.** IntersectionCurve und BlendSurface werten über ihren Fit aus (`eval`). Alle Methoden gelten deshalb für den Fit: Ableitungen, Normale, Box, Kegel, Spans und Länge kommen aus den NURBS seiner Stücke ([NURBS](nurbs.md)), bei der BlendSurface aus den gefitteten Kurven des Querschnitts und seiner Formel in v ([Darstellung des Fits](#blend)). Box und Kegel sind damit harte Schranken für genau die Geometrie, die jeder Algorithmus sieht, auch der Korrektor beim Verfolgen, und die Garantie der [Startpunkte](geometrische-algorithmen.md#startpunkte) gilt auch für Paare mit einer BlendSurface. Vom exakten Schnitt bzw. Blend weicht der Fit um sein gemessenes `error` ab, höchstens `FIT_ACCURACY`; das trägt die Toleranz der Edges. Verworfen: der Kegel aus den exakten Normalen entlang des Querschnitts. Er wäre eine Schranke für eine Fläche, die niemand auswertet, und hart wäre er nur mit Schranken der Krümmung der Träger, die es für prozedurale Träger nicht gibt.
3. **Der Bereich liegt im Bereich der Fläche.** Vorbedingung jeder Methode mit Bereich ist, dass er in `domain` liegt; der Aufrufer beschneidet ihn vorher, wie die [geometrischen Algorithmen](geometrische-algorithmen.md#ohne-geschlossene-form) beim Suchbereich. Bestandteile werden nur in ihrem Bereich gefragt.
4. **Unbeschränkt heißt: keine Aussage, ohne zu verfolgen.** Reicht ein Bereich in einer Richtung, die verfolgt wird (IntersectionCurve, BlendSurface in u), ins Unendliche, ist die Box unbeschränkt und der halbe Winkel des Kegels π; es wird nicht verfolgt. Bei zusammengesetzten Typen entscheidet der Bestandteil, z. B. liefert der Strahl der Fortsetzung eines NURBS eine unbeschränkte Box.
5. **Feste Reihenfolge.** Boxen und Kegel mehrerer Stücke werden in der Reihenfolge ihrer Parameter vereinigt (`Box3.union`, `NormalCone.merged`), damit dasselbe Ergebnis dieselben Bits hat ([Determinismus](numerik.md#determinismus)).
6. **Ordnung der Ableitungen.** Ein Offset enthält die Normale seiner Basis, seine Ableitung der Ordnung k also die der Basis bis k + 1. OffsetSurface und OffsetCurve liefern deshalb höchstens `MAX_DERIVATIVE_ORDER` − 1, eine Kurve auf Fläche höchstens so viel wie ihre Surface. Gebraucht wird höchstens die zweite (Krümmung, Fundamentalformen, Führung einer IntersectionCurve, C2-Anschluss der Fits); die dritte braucht nur der Constraint `G3` im Sketch, und der wirkt auf Entities, nie auf Offsets. Eine höhere Anfrage ist ein Bug.
7. **`transformed` verfolgt nicht neu.** Zusammengesetzte Typen transformieren ihre Bestandteile. Typen mit Fit behalten Definition, Führung und Fit und bekommen eine Transformation `placement` dazu. Neu verfolgt ergäbe sich der Parameter t einer IntersectionCurve (die Länge des Polygons der Führung) aus anderen Rundungen anders, und die Parameter der Edges und ihrer PCurves passten nicht mehr. Die Normale bleibt S_u × S_v der transformierten Fläche; unter einer Spiegelung kehrt sie sich deshalb gegenüber dem Bild der alten Normale um, wie bei den analytischen Typen.

Mit C das Profil bzw. die Basis, P = C(u) ihr Punkt, C′, C″ ihre Ableitungen, gilt im Einzelnen:

#### ExtrusionSurface

S(u, v) = P(u) + v · d mit d = `direction`.

| Methode | Vorschrift |
|---|---|
| `derivatives` | Die i-te Ableitung nach u ist C^(i)(u) für i ≥ 1, die erste nach v ist d, alle gemischten und alle höheren nach v sind null. Ein Aufruf `profile.derivatives(u, order)`. |
| `normal` | (C′ × d) / \|C′ × d\| |
| `periods` | (`profile.period`, leer) |
| `box` | B = `profile.box(u0, u1)`; je Koordinate k [B.min_k + min(v0 d_k, v1 d_k), B.max_k + max(v0 d_k, v1 d_k)]. Das ist die Minkowski-Summe der Box mit der Strecke von v0 · d bis v1 · d, exakt für die Box des Profils. |
| `normal_cone` | Die Normale ist C′ × d, hängt nur von der Komponente von C′ senkrecht zu d ab und ist diese um 90° um d gedreht. Also: c = `profile.tangent_cone(u0, u1).projected(d)`, Achse c.axis × d, halber Winkel der von c. |
| `spans` | (`profile.spans(u0, u1)`, [v0, v1]): in v ein Span wie bei einer Plane |
| `transformed` | `ExtrusionSurface(profile.transformed(t), t.apply_vector(d))` |

Die Vorbedingung C′ × d ≠ 0 schließt ein, dass `profile.tangent_cone` d nicht enthält, solange der Bereich klein genug ist; enthält ein großer Bereich d, ist der Kegel π, und die Unterteilung der Startpunkte halbiert ihn, bis er es nicht mehr tut. Kosten: die des Profils plus O(1).

#### RevolutionSurface

S(u, v) = o + ρ(v) · r(u) + h(v) · z mit ρ(v) = (C(v) − o) · x und h(v) = (C(v) − o) · z, alles im Frame der Revolution. Ausgewertet wird über ρ und h, also über die Projektion des Profils in die Ebene von x und z; Abweichungen des Profils aus dieser Ebene bis zur linearen Auflösung (Rundung) gehen nicht ein.

| Methode | Vorschrift |
|---|---|
| `derivatives` | S mit i Ableitungen nach u und j nach v: ρ^(j) · r^(i)(u) für i ≥ 1, ρ^(j) · r(u) + h^(j) · z für i = 0 (bei j = 0 plus o), mit ρ^(j) = C^(j) · x, h^(j) = C^(j) · z für j ≥ 1 und r^(i) aus r″ = −r. Ein Aufruf `profile.derivatives(v, order)`. |
| `normal` | S_u × S_v = ρ · σ · (h′ · r(u) − ρ′ · z), also σ · (h′ · r(u) − ρ′ · z) / \|(ρ′, h′)\|. Die Formel gilt auch auf der Achse (ρ = 0), wo S_u verschwindet: Sie ist der Grenzwert und hängt dort von u ab, wie an der Spitze eines Cone. |
| `periods` | (2π, `profile.period`) |
| `box` | Die Box `profile.box(v0, v1)` mit ihren acht Ecken in Koordinaten des Frames (`frame.local`) ergibt [ρ_min, ρ_max] (die Koordinate x, unten bei 0 abgeschnitten) und [h_min, h_max] (die Koordinate z). Bei festem u ist S linear in ρ und h, die Extreme liegen also auf den vier Bögen mit Radius ρ_min bzw. ρ_max in Höhe h_min bzw. h_max über [u0, u1]; ihre Boxen nach der Regel für [Bögen](#flachen), vereinigt. |
| `normal_cone` | Die Normale bei u ist die Normale des Meridians bei u = 0, um u um z gedreht. Meridian: τ = `profile.tangent_cone(v0, v1).projected(y)` ist der Kegel seiner Tangenten in der Ebene von x und z, ν = y × τ (Achse y × τ.axis, gleicher halber Winkel β) der seiner Normalen; das gilt für σ = 1 und σ = −1, weil beide Seiten S_u × S_v sind. Drehung: Eine Drehung um z um den Winkel φ bewegt eine Richtung n um höchstens φ · sin∠(n, z). Für u1 − u0 < π ist die Achse ν.axis um u_m gedreht, u_m die Mitte von [u0, u1], und der halbe Winkel β + (u1 − u0) / 2 · s mit s = 1, wenn der Kegel ν eine Richtung senkrecht zu z enthält, sonst dem größeren Sinus der Winkel seines Rands zu z. Für u1 − u0 ≥ π: Liegt ν ganz auf einer Seite der Ebene senkrecht zu z, die Achse ±z dieser Seite mit dem größten Winkel von ν zu ihr als halbem Winkel, sonst π. Ab einem halben Winkel von π: π. |
| `spans` | (die Viertel der Periode in [u0, u1] mit den Rändern, `profile.spans(v0, v1)`) |
| `transformed` | `RevolutionSurface(profile.transformed(t), frame.transformed(t))`. ρ und h bleiben unter einer starren Bewegung gleich, also auch die Parametrisierung. |

Kosten: die des Profils plus O(1), bei der Box vier Bögen.

#### OffsetSurface

O(u, v) = B(u, v) + d · n(u, v) mit B der Basis, n ihrer Normale und d = `distance`.

| Methode | Vorschrift |
|---|---|
| `derivatives` | O mit Ableitungen (i, j) ist B_(i,j) + d · n_(i,j), bis zur Ordnung `MAX_DERIVATIVE_ORDER` − 1, aus einem Aufruf `base.derivatives(u, v, order + 1)`. Die Ableitungen von n: N = B_u × B_v und seine Ableitungen nach der Produktregel aus denen von B_u und B_v; mit L = \|N\| und n = N / L, für x, y je eine der Variablen u, v: L_x = n · N_x, n_x = (N_x − L_x · n) / L, L_xy = n_y · N_x + n · N_xy, n_xy = (N_xy − L_xy · n − L_x · n_y − L_y · n_x) / L. Das folgt aus N = L · n durch zweimaliges Ableiten und n · n_x = 0. |
| `normal` | `base.normal(u, v)`. Mit κ₁, κ₂ den Hauptkrümmungen ist O_u × O_v = (1 − d κ₁)(1 − d κ₂) · N, und beide Faktoren sind positiv, weil der Konstruktor das in seinem Bereich prüft und `domain` dort endet, wo einer null wird (`Focal`). An einem Pol der Basis ist die Normale der Grenzwert der Basis. |
| `periods` | `base.periods` |
| `box` | `base.box(region)`, vergrößert um d mal die Box der Richtungen im Kegel c = `base.normal_cone(region)`: je Achse e_k des Raums mit γ_k = ∠(c.axis, e_k) liegt n · e_k in [cos(min(π, γ_k + α)), cos(max(0, γ_k − α))] mit α = c.half_angle, bei d < 0 mit vertauschten Grenzen. Exakt für den Kegel und schmaler als die Vergrößerung um \|d\| in jede Richtung, wo die Basis flach ist. |
| `normal_cone` | `base.normal_cone(region)`: dieselben Normalen |
| `spans` | `base.spans(region)` |
| `transformed` | `OffsetSurface(base.transformed(t), t.mirror? ? −d : d)`: Unter einer Spiegelung zeigt die Normale der gespiegelten Basis gegen das Bild der alten Normale, ohne Vorzeichenwechsel läge der Offset auf der anderen Seite. |

Kosten: die der Basis mit einer Ordnung mehr, plus O(Ordnung²) Kreuzprodukte für N und seine Ableitungen.

#### OffsetCurve

C(t) = B(t) + d · m(t) mit m = M / \|M\|, M = p × B′, p = `plane_normal`. Weil B in der Ebene senkrecht zu p liegt, ist m′ = −κ · B′ mit κ der Krümmung mit Vorzeichen, also C′ = (1 − d κ) · B′, ein positives Vielfaches von B′ im Bereich, den der Konstruktor prüft.

| Methode | Vorschrift |
|---|---|
| `derivatives` | C^(k) = B^(k) + d · m^(k) bis `MAX_DERIVATIVE_ORDER` − 1, mit M^(k) = p × B^(k+1) und denselben Formeln für die Normierung wie bei der OffsetSurface in einer Variablen; ein Aufruf `base.derivatives(t, order + 1)` |
| `tangent_cone` | `base.tangent_cone(t0, t1)`: C′ hat die Richtung von B′ |
| `period` | `base.period` |
| `box` | `base.box(t0, t1)`, je Achse e_k um \|d\| · √(1 − (p · e_k)²) vergrößert: m ist ein Einheitsvektor senkrecht zu p, seine Komponente entlang e_k ist höchstens so groß |
| `spans` | `base.spans(t0, t1)` |
| `length` | Quadratur wie im Trait |
| `transformed` | `OffsetCurve(base.transformed(t), t.apply_vector(p), t.mirror? ? −d : d)`, aus demselben Grund wie bei der OffsetSurface |

#### SurfaceCurve

C(t) = S(c(t)) mit S der Surface und c = (u, v) der PCurve.

| Methode | Vorschrift |
|---|---|
| `derivatives` | Kettenregel bis zur Ordnung 3, aus `pcurve.derivatives(t, order)` und `surface.derivatives(c(t), order)`: C′ = S_u u′ + S_v v′; C″ = S_uu u′² + 2 S_uv u′ v′ + S_vv v′² + S_u u″ + S_v v″; C‴ = S_uuu u′³ + 3 S_uuv u′² v′ + 3 S_uvv u′ v′² + S_vvv v′³ + 3 (S_uu u′ u″ + S_uv (u′ v″ + u″ v′) + S_vv v′ v″) + S_u u‴ + S_v v‴ |
| `tangent_cone` | keine Aussage (π): C′ mischt die Richtungen der Surface mit denen der PCurve, und die Traits liefern keine Schranken für die Ableitungen einer Surface über einem Bereich. Eine Kurve auf Fläche ist deshalb kein Profil einer Extrusion oder Revolution; als Profil kommen Kurven aus Sketches, ihre Offsets und Schnittkurven. |
| `period`, `box` | siehe [Kurve auf Fläche](#kurve-auf-flache) |
| `spans` | Die Spans der PCurve, jeder in so viele gleiche Teile geteilt, wie die Box der PCurve über ihm Spans der Surface schneidet, das Maximum über u und v. Sonst läge eine `Line2`, die viele Spans einer NURBS-Fläche quert, in einem einzigen Span, und die Annahmen pro Span (z. B. [`DISTANCE_SAMPLES`](geometrische-algorithmen.md#konstanten)) gälten nicht. |
| `length` | Quadratur wie im Trait |
| `transformed` | `SurfaceCurve(surface.transformed(t), pcurve)` |

#### IntersectionCurve und IntersectionPCurve

Das **Stück** zu t ist das Stück des Fits (`JointFit`), dessen Bereich t enthält; auf der Grenze zweier Stücke das näher an seed, bei einem geschlossenen Ast mit t modulo `period`. Das Stück wird gebaut, wenn es noch nicht da ist (Regel 4 gilt für unbeschränkte Bereiche).

| Methode | Vorschrift |
|---|---|
| `eval`, `derivatives` | `curve.derivatives` des Stücks; Punkt mit `placement.apply_point`, Ableitungen mit `apply_vector` |
| `tangent_cone` | `tangent_cone` der Kurven der Stücke über [t0, t1], vereinigt, Achse mit `placement.apply_vector` |
| `box` | `box` der Kurven der Stücke über [t0, t1], vereinigt; ist placement nicht die Identität, die Box der acht Ecken nach `placement.apply_point` |
| `spans` | die Knoten der Stücke in [t0, t1] mit den Grenzen der Stücke und den Rändern |
| `length` | Summe von `curve.length` der Stücke, in der Reihenfolge der Stücke |
| `transformed` | Dasselbe `branch` und `swapped`, `placement.then(t)`, a und b mit `transformed(t)` |
| `exact`, `correct` | im Raum von `branch` mit dessen Surfaces: Lage und Tangente mit `placement.inverse` dorthin, das Ergebnis mit `placement` zurück; (u, v) bleiben, weil transformierte Surfaces ihre Parametrisierung behalten |

`IntersectionPCurve` liest aus demselben Stück `pcurve_a` bzw. `pcurve_b`: `derivatives` von dort (in Ordnung 0 plus `shift`), `box` vereinigt über die Stücke und um `shift` verschoben, `period`, `domain` und `spans` wie die Kurve, `shifted` mit demselben `curve` und `shift + d`. placement geht nicht ein, weil (u, v) unter einer Transformation gleich bleiben.

#### BlendSurface

Das **Stück** zu u ist das Stück aus `fits`, dessen Bereich u enthält, auf der Grenze das näher an [t0, t1].

| Methode | Vorschrift |
|---|---|
| `eval`, `derivatives` | aus den Kurven des Stücks und der Formel des Querschnitts ([Darstellung des Fits](#blend)), mit placement wie bei der IntersectionCurve |
| `normal` | (S_u × S_v) / \|S_u × S_v\| aus diesen Ableitungen, mit `placement.apply_normal`, bei `placement.mirror?` negiert (Regel 7) |
| `periods` | in u die Periode der Kante, wenn sie geschlossen ist und [t0, t1] eine Periode umfasst, sonst leer; in v 2π bei `Circular`, sonst leer |
| `box` | Box der Bernstein-Stücke über region ([Darstellung des Fits](#blend)), vereinigt, mit placement wie bei der IntersectionCurve |
| `normal_cone` | Kegel der Bernstein-Stücke über region, vereinigt, Achse mit `placement.apply_normal`, bei Spiegelung negiert |
| `spans` | in u die Knoten der Stücke in region mit ihren Grenzen; in v bei `Circular` die Viertel der Periode, sonst der ganze Bereich |
| `transformed` | Dieselben left, right, section, edge, t0, t1 und `fits`, `placement.then(t)`. Wer die Träger oder die Kante im Raum der World braucht, nimmt sie mit `transformed(placement)`. |
| `exact`, `contact` | im Raum der Definition, das Ergebnis im Raum mit placement |

Ist placement die Identität, entfallen alle Transformationen; das ist eine Optimierung mit demselben Ergebnis. Kosten der Typen mit Fit: die NURBS der Stücke, die der Bereich berührt (bei der Box die Bernstein-Form je Span in einem vorab angelegten Puffer, ohne Allokation, siehe [Box der NURBS](nurbs.md#box)), plus beim ersten Zugriff der Bau der fehlenden Stücke. Eine Transformation kostet acht `apply_point` je Box.

## NURBS

Allgemeine rationale B-Splines bis zum Grad `MAX_NURBS_DEGREE` (11); nicht rational ist ein Merkmal mit schnellem Pfad, kein eigener Typ. Offene Richtungen sind geklemmt, periodische haben einen Knotenvektor über eine Periode, über den die Kontrollpunkte umlaufen. Jede NURBS ist C2 ([Keine Krümmungssprünge](#keine-krummungssprunge)). Klassen, Invarianten, Auswertung, Boxen, Normalenkegel, Spans und Kosten stehen in [NURBS](nurbs.md).

### Fit

Selbst erzeugte NURBS (z. B. der Fit einer [IntersectionCurve](#intersectioncurve)) haben den Grad `FIT_DEGREE`, einfache Knoten und keine Gewichte, erfüllen also die [Invarianten der NURBS](nurbs.md#invarianten) durch ihre Bauart. Sie werden adaptiv gebaut:

1. Startknoten an den Punkten der Führung.
2. Kleinste Quadrate auf die exakten Punkte (Solver der Numerik).
3. Fehler pro Span an `FIT_SAMPLES_PER_SPAN` Stellen gegen die exakten Punkte messen.
4. Spans mit Fehler über [`FIT_ACCURACY`](toleranzen.md#genauigkeit-von-naherungen) halbieren, weiter bei 2.
5. Mehr als `FIT_MAX_SPANS` Spans: Abbruch mit Fehler.

**In Stücken.** Die Fits prozeduraler Typen, die bei Bedarf wachsen (IntersectionCurve, BlendSurface in u), werden in Stücken gebaut, eines je Stück der Führung bzw. des Bereichs ([Kette](cache.md#kette)). Jedes Stück wird mit den Schritten oben gebaut, mit Lage, erster und zweiter Ableitung am Anfang als Nebenbedingung, gleich denen seines Vorgängers am Ende. So ist der Fit über die Stücke hinweg C2, und jedes Stück hängt nur von der Definition und seinem Vorgänger ab, nicht davon, wie weit schon ausgewertet wurde: Dieselbe Stelle hat immer dieselben Bits. Das erste Stück in Gegenrichtung schließt an das erste in Richtung an; bei einem geschlossenen Ast schließt das letzte zusätzlich an das erste an.

## Konstanten

Modul: Geometrie.

| Konstante | Wert | Bedeutung |
|---|---|---|
| `MAX_DERIVATIVE_ORDER` | 3 | Höchste Ordnung der Ableitungen, die `derivatives` liefert. Gebraucht wird die zweite überall (Krümmung, Fundamentalformen, Newton auf kritischen Punkten, Fits mit C2-Anschluss), die dritte für die zweite Ableitung eines Offsets, die die Ableitung der Normale seiner Basis enthält, und für `G3` im Sketch. |
| `DERIVATIVE_SLOTS` | 10 | Anzahl der partiellen Ableitungen einer Fläche bis `MAX_DERIVATIVE_ORDER`: (o + 1)(o + 2) / 2 mit o = `MAX_DERIVATIVE_ORDER`. Folgt aus ihr. |
| `FIT_DEGREE` | 3 | Grad selbst erzeugter Fits. Kubisch ist der kleinste Grad mit stetiger Krümmung (C²) und billig auszuwerten. |
| `FIT_SAMPLES_PER_SPAN` | 8 | Stellen pro Span, an denen der Fehler eines Fits gemessen wird. Dieselbe Annahme wie bei [`DISTANCE_SAMPLES`](geometrische-algorithmen.md#konstanten): Der Fehler ist auf einem kubischen Span eine glatte Funktion mit wenigen Extrema, und 8 Stellen treffen jedes. Das gemessene Maximum kann das wahre zwischen zwei Stellen unterschätzen; das trägt der Abstand von `FIT_ACCURACY` zur linearen Auflösung (Faktor 10), unter die keine Toleranz einer Edge fällt. Zu prüfen mit den Tests. |
| `FIT_MAX_SPANS` | 4.096 | Obergrenze der Spans eines Fits je Stück und Richtung. Schützt vor Endlosschleifen, wenn ein Fit nicht konvergiert (z. B. in der Nähe einer Berührzone). Bemessen am größten glatten Fall: Ein Stück der Führung ist höchstens etwa ein Vollkreis (`GUIDE_CHUNK_STEPS`), und ein Vollkreis vom Radius R braucht mit einem kubischen Spline bei der Genauigkeit A etwa 2π · (5R / (384 A))^(1/4) Spans (Fehlerschranke der kubischen Spline-Interpolation 5/384 · h⁴ · \|C⁗\| mit \|C⁗\| = 1/R³). Mit R am Rand des [Modellraums](toleranzen.md#globale-genauigkeit) (5·10⁵ mm) und A = `FIT_ACCURACY` sind das etwa 1.800; die Grenze lässt das Doppelte als Reserve für schwankende Krümmung. Hängt von `FIT_ACCURACY`, dem Modellraum und `FIT_DEGREE` ab. |
| `EXTENSION_TRANSITION_SPANS` | 1 | Länge ℓ des Übergangs der [Fortsetzung eines NURBS](#fortsetzung-eines-nurbs), in Breiten des letzten Knotenintervalls. Der Übergang baut die Krümmung über dieselbe Strecke ab, über die die Fläche am Rand ihre Form festlegt. Kürzer hieße schnell wechselnde Krümmung (große dritte Ableitung, unruhige Fits über die Naht), länger mehr Abbiegen (der Strahl zeigt in Richtung D + ℓ/2 · E) und ein früheres Falten, wo der Rand konkav ist. Hängt von der Parametrisierung der Fläche ab, nicht von ihrer Größe. Zu prüfen mit den Tests. |
| `REGULARITY_MAX_DEPTH` | 10 | Wie oft ein Stück der Fortsetzung höchstens halbiert wird, um seine Regularität zu beweisen ([Regulärer Bereich](#regularer-bereich)); dieselbe Grenze gilt im [Konstruktor der NURBS](nurbs.md#prufung-im-konstruktor). Nach 10 Halbierungen ist ein Stück ein Tausendstel (2⁻¹⁰) eines Spans breit: So genau liegt die Grenze des regulären Bereichs, und um höchstens so viel ist der berechnete Bereich kleiner als der wahre. Halbiert wird nur, wo ein Koeffizient nicht positiv ist, also entlang der Linie, an der die Fortsetzung zu falten beginnt; das sind je Tiefe etwa vier Stücke je Span entlang des Rands, zusammen etwa 2⁽ᵈ⁺²⁾ ≈ 4.000 Bernstein-Formen je Seite im ungünstigsten Fall, einige ms, einmal je Surface gerechnet und gecacht. Mehr Tiefe brächte weniger als ein Tausendstel eines Spans an Bereich für doppelte Kosten; im Konstruktor lehnt die Tiefe eine Fläche erst ab, wenn sie auf einem Tausendstel eines Intervalls fast singulär ist, und dort wären Normalen und Tracer ohnehin schlecht konditioniert. Hängt nicht von der Größe der Fläche ab, nur von ihrer Parametrisierung. Zu prüfen mit den Tests. |
| `MARCH_MAX_ANGLE` | 0,1 rad | Größte Drehung der Tangente pro Schritt beim [Verfolgen eines Asts](#verfolgen-eines-asts). Der Prädiktor zweiter Ordnung trifft den Ast dann bis auf etwa h · θ²/6 ≈ h/600, Newton braucht wenige Schritte, und der Korrektor darf p um h · θ = h/10 verschieben, sechzigmal mehr als erwartet, bevor der Schritt als Sprung auf einen anderen Ast gilt. Ein Vollkreis bekommt etwa 63 Knoten, dicht genug für die Startknoten eines kubischen Fits. |
| `MARCH_MIN_STEP` | 10⁻⁴ mm | Kleinste Schrittweite beim Verfolgen: `MIN_FEATURE_FACTOR` mal die lineare Auflösung, also die [Mindestgröße](toleranzen.md#mindestgrosse-fur-features) bei der kleinsten Toleranz. Ein Ast, der kürzere Schritte braucht, läuft in einen Sonderpunkt oder durch eine Engstelle unter der Mindestgröße, und Topologie darunter darf es nicht geben. Hängt von der linearen Auflösung und `MIN_FEATURE_FACTOR` ab. |
| `MARCH_STEPS_PER_SPAN` | 2 | Mindestzahl der Schritte, mit denen das Verfolgen einen Span jeder beteiligten Surface durchquert. So liegt in jedem Span mindestens ein innerer Knoten, und eine Form innerhalb eines Spans kann nicht zwischen zwei Knoten verschwinden, deren Tangenten zufällig passen. Dieselbe Annahme wie bei [`DISTANCE_SAMPLES`](geometrische-algorithmen.md#konstanten): Auf einem kubischen Span ändert sich die Form nur wenig; NURBS höheren Grads liefern entsprechend kürzere Spans ([Spans der NURBS](nurbs.md#spans)). Zu prüfen mit den Tests. |
| `GUIDE_CHUNK_STEPS` | 64 | Höchstzahl der Schritte in einem Stück der Führung. Bei voller Drehung pro Schritt ist ein Stück etwa ein Vollkreis (2π / `MARCH_MAX_ANGLE` ≈ 63): Ein Schnitt von der Größe eines Face braucht ein bis zwei Stücke, und verfolgt wird höchstens ein Stück weiter als nötig. Hängt von `MARCH_MAX_ANGLE` ab. |

Die Genauigkeit eines Fits (`FIT_ACCURACY`) steht im [Toleranzmodell](toleranzen.md#genauigkeit-von-naherungen).

## Offene Fragen

- Skalierung in `transformed`: Unter einer Skalierung um s ändern sich die Längenparameter (u und v der Plane, v von Cylinder und Cone), und jede PCurve auf der Fläche müsste umgerechnet werden; auf Cylinder und Cone ungleich in u und v, sodass aus einem Circle2 ein Ellipse2 würde. Offen, bis ein Feature (z. B. Scale) es braucht.
- Wie die Krümmungsschranken für die Prüfung im Konstruktor von `OffsetSurface` und für die Grenze `Focal` in `domain` berechnet werden (z. B. über das Kontrollnetz, durch Unterteilen verschärft) und wie weit unterteilt wird. Liegt eine Brennstelle im Inneren von within statt an einer Seite, ist der reguläre Bereich kein Rechteck; offen, wie `domain` das meldet.
- [Fortsetzung eines NURBS](#fortsetzung-eines-nurbs): wie die Regularität einer Ecke geprüft wird, an der beide angrenzenden Seiten unbeschränkt sind.
- Wer prüft, dass ein Face, das in die Fortsetzung seiner Surface reicht, die eigene Surface dort nicht durchdringt, ohne sich lokal zu falten: `check_geometry` oder die Operation, die das Face wachsen lässt.
- [Blend](#blend): die Kontaktdefinition des Chamfers (Abstand auf der Fläche oder senkrecht zur Kante), der Querschnitt `Curvature` (G2), weitere Arten wie konstante Sehnenbreite (eher ein eigener Querschnitt als ein Verlauf, siehe [Offene Fragen des Blends](blend.md#offene-fragen)).
- Wie Blend-Faces bei importierten Modellen geometrisch erkannt werden, um [`Face.blend`](topologie.md#blend-faces) zu füllen.
