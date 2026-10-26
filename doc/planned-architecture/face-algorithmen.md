# Face-Algorithmen

Name im Code: `FaceAlgorithms`. Schnitte und Klassifikation unter Berücksichtigung der Topologie: ob ein Punkt in einem Face liegt, welche Stücke der Schnittkurve zweier Surfaces innerhalb beider Faces liegen, ob ein Punkt in einem Body liegt. Die Schicht kennt die [orientierte Geometrie](schichtenmodell.md#orientierte-geometrie) und alles darunter. Sie verwendet die [geometrischen Algorithmen](geometrische-algorithmen.md) für die unbeschnittenen Schnitte und beschneidet deren Ergebnis mit den Loops der Faces. Zur Einordnung siehe [Schichtenmodell](schichtenmodell.md#face-algorithmen).

Die Algorithmen hängen als [Extensions](pseudocode.md#extensions) an den [Handles](topologie.md#handles) der Topologie, z. B. `world.face(f).classify(uv)`. Toleranzen bekommen sie von den Objekten (`tol` an Edge und Vertex) oder als Parameter; was sie entscheiden, merken sie sich nicht (siehe [Toleranzen in den Schichten](toleranzen.md#toleranzen-in-den-schichten)).

Ausgearbeitet sind der Punkt im Face mit dem inneren Punkt eines Face, die Konvexität einer Edge, der Schnitt einer PCurve mit den Loops, die Schnitte von Vertices und Edges mit einem Face, der Schnitt zweier Faces und der Punkt im Body. Gebraucht werden sie vom [Boolean](boolean.md), vom [Blend](blend.md) und vom [Einprägen](einpraegen.md), das beide verwenden. Die Algorithmen für ein Face gelten auch für ein Face, das noch nicht angelegt ist ([Angelegte und geplante Faces](#angelegte-und-geplante-faces)).

## Angelegte und geplante Faces

Der Blend teilt und klassifiziert seine Sheet-Stücke, bevor er sie als Faces anlegt ([Geplante Faces](topologie.md#geplante-faces)). Damit es jeden Algorithmus trotzdem nur einmal gibt, lesen die Algorithmen ein Face über ein Interface:

```
trait FaceSource
  # Was die Face-Algorithmen von einem Face lesen. Implementiert von FaceRef (ein angelegtes Face) und FaceSpecRef (ein FaceSpec
  # mit der World, auf deren Edges seine Lanes verweisen).
  def world -> &World
  def surface -> &Surface
  def facing -> Facing
  def loop_count -> usize
  def lane_count(usize loop) -> usize
  def lane_edge(LanePos lane) -> EdgeRef
  def lane_direction(LanePos lane) -> Direction
  def lane_pcurve(LanePos lane) -> &PCurve
  def uv_tangent(LanePos lane, f64 t) -> Vec2     # Wie LaneRef.uv_tangent der orientierten Geometrie: das Face liegt links
  def uv_box -> Box2                              # Wie FaceRef.uv_box der orientierten Geometrie
end
```

Alle Methoden dieses Dokuments, die unten an `FaceRef` stehen, sind über `FaceSource` geschrieben und stehen ebenso an `FaceSpecRef`: `classify`, `classify_against`, `inner_point`, `crossings`, `VertexRef.on_face`, `EdgeRef.intersect_face`, `intersect` und `coincidence`, die beiden letzten für jede Kombination aus `FaceRef` und `FaceSpecRef`. Ausgenommen sind `EdgeRef.convexity`, das die zwei angelegten Faces einer Edge braucht, und `BodyRef.classify`, das über die Faces eines Bodys läuft. Generisch übergeben (siehe [Kosten von Callbacks](schichtenmodell.md#kosten-von-callbacks)), also ohne dynamischen Aufruf in den Schleifen über die Lanes; ein `FaceSpecRef` liest seine Lanes direkt aus den `LaneSpec`, ein `FaceRef` über die Arena.

Wo ein Ergebnis eine Lane nennt (`Containment.Boundary`, `LaneSpan`, `EdgeFaceSection.along`), nennt es ihre Stelle im Face (`LanePos`), nicht ihre ID, weil ein geplantes Face keine LaneIds hat. Bei einem `FaceRef` ist es die Lane `lanes[index]` im Loop `loops[loop]` des Face.

Verworfen: **eigene Methoden für geplante Faces neben denen für angelegte**, z. B. `on_spec` neben `on_face`. Zwei Implementierungen desselben Algorithmus können sich widersprechen, und der Blend fragte dann an einem Sheet-Stück anders als an einem Face.

## Punkt im Face

```
extension FaceRef
  def classify(Vec2 uv) -> Containment
    # Ob der Punkt (u, v) der Surface im Face liegt, siehe Algorithmus
  end
end

enum Containment
  Inside
  Outside
  Boundary(LanePos lane, f64 t)  # Auf dem Rand innerhalb der Toleranz der Edge, mit der Stelle der Lane und dem Parameter der Stelle
end
```

Die Region eines Face in (u, v) ist durch seine Loops bestimmt: Das Face liegt links von jedem Loop, von der Seite der Normale des Face gesehen (siehe [Loop](topologie.md#loop)). In der (u, v)-Ebene heißt das links der Lane, wenn `facing` `Outward` ist, und rechts, wenn `Inward`; die orientierte Geometrie liefert mit `LaneRef.uv_tangent` die Richtung in (u, v) so, dass das Face immer links liegt. Auf periodischen Surfaces ist die Region periodisch, und ein Loop muss in der Ebene nicht geschlossen sein (siehe [Periodische Flächen](geometrie.md#periodische-flachen)). Der Test braucht deshalb einen Bezugspunkt, der sicher innen liegt, statt eines Punkts im Unendlichen, denn auf einer Kugel oder einem Torus gibt es kein Außen: Ein Face kann die ganze Fläche minus ein Loch sein.

Algorithmus:

1. Hat das Face keinen Loop, ist jeder Punkt `Inside` (Kugel, Torus).
2. Liegt der Punkt innerhalb der Toleranz einer Edge des Face, ist das Ergebnis `Boundary` (siehe [Rand im Raum](#rand-im-raum)).
3. Der Bezugspunkt m ist der Punkt in der Mitte der ersten Lane des ersten Loops, `pcurve((t0 + t1) / 2)`. Links davon in Richtung `uv_tangent` liegt das Face. Der Weg ist die Strecke von m nach `uv`.
4. Für jeden Loop des Face und jede Verschiebung um Vielfache der Perioden, deren (u, v)-Bereich die Strecke treffen kann, werden die Kreuzungen der Strecke mit den Lanes gezählt, mit Vorzeichen: von links nach rechts (aus dem Face heraus) −1, von rechts nach links +1. Die Lane, auf der m liegt, zählt an m selbst nicht; die Strecke beginnt dort auf der linken Seite. Verschiebungen gibt es höchstens ⌈Ausdehnung des Loops / Periode⌉ + 1 je periodischer Richtung, bei den meisten Faces eine oder zwei.
5. Summe 0: `Inside`. Summe −1: `Outside`. Jede andere Summe ist ein Bug: Das Face überlappt sich selbst, oder die Kette eines Loops ist nicht geschlossen (siehe [Fehler](fehler.md#kernel-bugs)).

Sonderfälle: Läuft die Strecke durch einen Vertex, berührt sie eine Lane nur, oder liegt sie auf einer Lane, ist die Kreuzung nicht entscheidbar. Dann wird m um `CLASSIFY_RETRY_FRACTION` der Lane verschoben, abwechselnd zu beiden Seiten der Mitte, und neu gezählt, höchstens `CLASSIFY_MAX_RETRIES` Mal. Das ist deterministisch, weil die Verschiebung feststeht und nicht vom Zufall abhängt. Danach ist es ein Bug: Eine Lane, auf der jeder Punkt eine entartete Strecke ergibt, verletzt die [Mindestgröße](toleranzen.md#mindestgrosse-fur-features).

Beispiele, mit P = 2π:

| Face | Loops in (u, v) | Punkt | Weg von m | Summe |
|---|---|---|---|---|
| Zylindermantel zwischen v = 0 und v = h | zwei Kreise mit Windungszahl ±1, unten in +u, oben in −u | (3, h/2) | von m auf dem unteren Kreis nach oben, keine Kreuzung | 0, `Inside` |
| derselbe | | (3, 2h) | kreuzt den oberen Kreis von links nach rechts | −1, `Outside` |
| Halbmantel von 270° über 0° nach 90°, ein Loop von u = 4,71 bis 7,85 | ein in der Ebene geschlossener Loop, der die Naht bei 6,28 schneidet | (0,5, h/2), also 6,78 modulo 2π | Die Kopie des Loops um −2π deckt u = 0,5 ab, keine Kreuzung | 0, `Inside` |
| Gewindeflanke, ein Loop über u = 0 bis 10π | ein Loop, dessen Ausdehnung fünf Perioden ist | beliebig | sechs Kopien kommen in Frage, meist treffen ein oder zwei die Strecke | |
| Torus minus ein Loch | ein Loop im Uhrzeigersinn, Windungszahl 0 | außerhalb des Lochs | m liegt links des Loops, also außerhalb des Lochs; der Weg kreuzt das Loch zweimal oder nie | 0, `Inside` |
| derselbe | | im Loch | eine Kreuzung von links nach rechts | −1, `Outside` |

Verworfen: ein Strahl von `uv` ins Unendliche mit Paritätszählung. Auf geschlossenen Flächen gibt es kein Unendlich, und an den Polen einer Kugel endet der Parameterbereich, ohne dass dort ein Loop liegt; dann müsste bekannt sein, ob der Pol zum Face gehört, und das ist dieselbe Frage noch einmal.

### Rand im Raum

Ob ein Punkt auf dem Rand liegt, wird im Raum entschieden, nicht in (u, v), weil die Toleranz einer Edge eine Länge im Raum ist. Eine Umrechnung nach (u, v) bräuchte Schranken der Ableitungen der Surface, und die sind an Polen null (an einem Pol einer Kugel ist jedes u derselbe Punkt) und bei NURBS nicht billig zu haben. Kernel rechnen die Toleranz mit einer Auflösung pro Parameterrichtung um (`UResolution`) und sind dadurch an solchen Stellen ungenau.

1. x = `surface(uv)`, einmal pro Aufruf ausgewertet. Auf periodischen Surfaces ist x für alle Verschiebungen derselbe Punkt; Kopien der Loops braucht dieser Schritt deshalb nicht.
2. Für jede Lane des Face: Liegt x nicht in der Box der Curve ihrer Edge (`Curve.box` über [t0, t1]), erweitert um die Toleranz der Edge, ist sie kein Kandidat. Das kostet keine Auswertung der Surface und schließt fast alle Lanes aus.
3. Für die übrigen: `Curve.project` von x auf die Curve ([Abstände](geometrische-algorithmen.md#abstande)). Ist der Abstand höchstens die Toleranz der Edge: `Boundary` mit der Stelle der Lane und t. Treffen mehrere Lanes (an einem Vertex), gilt die mit dem kleinsten Abstand, bei gleichem Abstand die erste in der Reihenfolge der Loops und Lanes.

### Gegen Loops, die es noch nicht gibt

```
extension FaceRef
  def classify_against(LoopSpec loops[], Vec2 uv) -> Containment
    # Wie classify, aber gegen die Region, die loops auf der Surface dieses Face und mit seinem facing beranden würden, statt gegen
    # die Loops des Face. Vorbedingungen: Die Edges von loops sind angelegt; jeder Loop ist eine Kette, die PCurves sind mit
    # align_loop ausgerichtet. loops darf leer sein, dann ist jeder Punkt Inside. Ebenso an FaceSpecRef.
  end
end
```

Gebraucht, bevor ein Face geteilt wird: Welche Loops in welches Stück fallen, entscheidet der Aufrufer, bevor es die Stücke gibt. Für [`cut_ring!`](topologie.md#faces-teilen) gegen den Ring allein, für `split_face!` gegen den Loop, den das neue Face bekommt (die Kette in Richtung `path` und den Bogen des geteilten Loops), jeweils an einem Punkt jedes vorhandenen Loops, der Mitte seiner ersten Lane. `Inside` heißt: Der Loop fällt ins neue Face.

Der Algorithmus ist derselbe wie beim [Punkt im Face](#punkt-im-face), Schritte 1 bis 5: `classify` eines `FaceSource`, das Surface und `facing` von diesem Face nimmt und die Lanes aus loops, ohne die Loops zu kopieren. Edge und Toleranz für den Rand im Raum kommen aus `LaneSpec.edge`, die PCurve aus `LaneSpec.pcurve`, die Richtung in (u, v) aus [`spec_uv_tangent`](orientierte-geometrie.md#methoden), damit die Vorzeichenregel an einer Stelle bleibt. `classify` ist `classify_against` mit den Loops des Face. Kosten wie `classify`: O(Lanes × Verschiebungen um Perioden), keine Allokation.

### Innerer Punkt

```
extension FaceRef
  def inner_point -> Vec2
    # Ein Punkt (u, v) sicher im Inneren des Face, deterministisch, siehe Algorithmus
  end
end
```

Gebraucht als Ziel der Strahlen im [Punkt im Body](#punkt-im-body) und als Prüfpunkt für ein Gebiet im [Boolean](boolean.md#6-klassifizieren).

1. Hat das Face keinen Loop: die Mitte von `uv_box`.
2. Sonst eine Linie konstanten Parameters v = c durch das Face, als `Line2` über den u-Bereich von `uv_box`. Kandidaten für c, der Reihe nach: die Mitte des v-Bereichs von `uv_box`, dann das v der Mitte jeder Lane in der Reihenfolge der Loops und Lanes.
3. [`crossings`](#pcurve-gegen-die-loops) der Linie mit den Loops, mit der linearen Auflösung. Liegt die Linie ein Stück weit auf einer Lane, wird der nächste Kandidat genommen.
4. Zwischen den Kreuzungen (und den Enden der Linie) zerfällt sie in Stücke; `classify` an der Mitte jedes Stücks. Das Ergebnis ist die Mitte des längsten Stücks, das `Inside` ist (gemessen in u, bei gleicher Länge das mit dem kleinsten u).
5. Hat kein Kandidat ein Stück `Inside`, ist das ein Bug: Ein Face, das keine Linie v = c an einer Lane-Mitte schneidet, ist schmaler als die Mindestgröße.

Kein Abstand vom Rand als Konstante: Die Mitte des längsten Stücks liegt so weit vom Rand, wie es das Face entlang dieser Linie zulässt.

## Konvexität einer Edge

```
extension EdgeRef
  def convexity(f64 t) -> Convexity
    # Öffnung der Edge bei t: konvex, konkav oder tangential, siehe Algorithmus
  end
end

enum Convexity
  Convex(f64 angle)    # Die Faces knicken nach außen; angle ist der Winkel zwischen den Normalen, 0 < angle ≤ π
  Concave(f64 angle)   # Die Faces knicken nach innen (Hohlkante)
  Smooth               # Die Edge ist als glatt gespeichert (Edge.smooth), oder die Normalen stimmen innerhalb der Winkelauflösung überein
end
```

Voraussetzung ist eine Edge mit zwei Lanes in verschiedenen Faces. Für eine Rand-Edge eines Sheets oder einen Schlitz ist die Öffnung nicht definiert; der Aufrufer schließt beide vorher aus (der [Blend](blend.md#a-definition) mit `LaminarEdge` und `SlitEdge`). Die [orientierte Geometrie](orientierte-geometrie.md#was-nicht-hierher-gehort) weist die Entscheidung hierher, weil sie eine Toleranz braucht.

Algorithmus, mit den Lanes a und b der Edge:

0. Ist die Edge als glatt gespeichert (`Edge.smooth`, siehe [Topologie](topologie.md#edge)), `Smooth`, ohne Geometrie auszuwerten.
1. n_a und n_b sind die Normalen der beiden Faces bei t: `FaceRef.normal` an `pcurve(t)` der jeweiligen Lane ([orientierte Geometrie](orientierte-geometrie.md#methoden)), also aus dem Material heraus.
2. angle ist der Winkel zwischen n_a und n_b aus dem Skalarprodukt, in [0, π]. Liegt er unter der [Winkelauflösung](toleranzen.md#globale-genauigkeit): `Smooth`.
3. Das Vorzeichen kommt aus `LaneRef.inward` der Lane a, der Richtung in das Face von a hinein, senkrecht zur Edge. Zeigt sie gegen n_b (Skalarprodukt negativ), liegt das Face von a unter der Tangentialebene von b: `Convex(angle)`. Zeigt sie mit n_b: `Concave(angle)`. Mit b statt a kommt dasselbe heraus.

Beispiele: Kante eines Würfels zwischen Deckel (n_a = +z) und Seite (n_b = +x), `inward` des Deckels ist −x, Skalarprodukt −1: konvex, π/2. Innenkante eines Winkelstücks zwischen Steg (x = t, n = +x) und Boden (y = t, n = +y), `inward` des Stegs vom Boden weg ist +y, Skalarprodukt +1: konkav, π/2. Winkel π ist eine Schneide (konvex) oder ein Schlitz im Material (konkav), beide gültig.

Entlang einer Edge zwischen G1-Flächen ist die Öffnung eine glatte Funktion von t. Wo sie das Vorzeichen wechselt oder null berührt, läuft ein Blend aus; an wie vielen Stellen geprüft wird und ab wann ein kleiner Winkel als null gilt, entscheidet der Aufrufer mit seiner eigenen Länge (`CONVEXITY_SAMPLES` und der Querschnitt im [Blend](blend.md#a-definition)).

**Glatt entlang der ganzen Edge wird gespeichert, nicht gemessen.** Ob zwei Faces entlang einer Edge tangential anschließen, weiß die Operation, die die Edge anlegt: der Blend an seinen Kontaktkurven, Extrude an einer Seitenkante zwischen tangential anschließenden Stücken des Profils. Sie hält es in `Edge.smooth` fest ([Einmal entscheiden, topologisch festhalten](toleranzen.md#einmal-entscheiden-topologisch-festhalten)). Gemessen ließe es sich nicht verlässlich: Gefittete Flächen (Blend, Eckfläche, Schnittkurven auf NURBS) schließen nur bis auf ihren Fit an, ihre Normalen weichen am Rand um etwa `FIT_ACCURACY` geteilt durch die Länge eines Spans ab, bei Spans von 10 mm also um 10⁻⁷ rad und damit um das Zehntausendfache der Winkelauflösung. Eine Schwelle aus Winkel mal Länge nach der Regel für Richtungen hätte keine passende Länge: Die Länge der Edge machte lange glatte Edges scharf, und die Länge eines Spans kennt nur die Fläche selbst. Verworfen deshalb: **jede Schwelle auf dem gemessenen Winkel für die ganze Edge.** Der Preis ist, dass eine Edge, deren Glätte keine Operation festgehalten hat (z. B. aus einem Import, bevor ihn ein Erkennen ergänzt), als konvex oder konkav mit sehr kleinem Winkel gilt; das ist die Regel des Toleranzmodells, dass nicht Gespeichertes unbekannt ist ([Was nicht gespeichert ist](toleranzen.md#was-nicht-gespeichert-ist)).

## PCurve gegen die Loops

Wo eine Kurve im Parameterraum eines Face dessen Rand trifft, und in welche Richtung. Der [Blend](blend.md#b-geometrie) verfolgt damit die Kontaktkurven auf den Trägern, [Edge gegen Face](#vertices-und-edges-gegen-ein-face) beschneidet damit die aufliegenden Abschnitte, der [innere Punkt](#innerer-punkt) teilt damit eine Linie.

```
extension FaceRef
  def crossings(PCurve pcurve, f64 t0, f64 t1, f64 tol) -> Result<Crossing[], IntersectionError>
    # Alle Stellen in [t0, t1], an denen pcurve den Rand des Face trifft oder ein Stück weit auf ihm liegt, nach t0 aufsteigend,
    # mit der Richtung des Übergangs. tol: die Toleranz der Kurve, die pcurve beschreibt (z. B. die deviation eines Abschnitts);
    # dazu kommt die der getroffenen Edge.
  end
end

value class Crossing
  f64 t0                # Parameter der PCurve, an dem die Stelle beginnt
  f64 t1                # An dem sie endet: gleich t0 bei einem Treffer in einem Punkt, größer, wenn die PCurve dazwischen auf dem Rand liegt
  LaneSpan lanes[]      # Die getroffenen Lanes in der Reihenfolge entlang der PCurve: eine bei einem Treffer im Inneren einer Lane,
                        # zwei an einem Vertex (die endende und die beginnende), eine Kette, wenn die PCurve über einen Vertex hinweg auf dem Rand liegt
  Transition kind       # Von der Seite vor t0 zur Seite nach t1
end

value class LaneSpan
  LanePos lane
  f64 lane_t0           # Parameter der Edge, wo die PCurve auf diese Lane trifft
  f64 lane_t1           # Wo sie sie verlässt; gleich lane_t0 bei einem Treffer in einem Punkt
end

enum Transition
  Entering              # Von außen ins Face
  Leaving               # Aus dem Face hinaus
  Touching              # Ohne Seitenwechsel: berührt oder ein Stück weit entlang des Rands und zurück; für eine Verfolgung kein Ereignis
end
```

**Im Raum geschnitten, nicht in (u, v).** Die Toleranz einer Edge ist eine Länge im Raum (siehe [Rand im Raum](#rand-im-raum)), deshalb schneidet `crossings` die Kurve auf der Fläche, nicht ihre PCurve:

1. x ist die Kurve `surface ∘ pcurve` über [t0, t1] als [`SurfaceCurve`](geometrie.md#kurve-auf-flache). Ist die Surface eine Plane, wird in (u, v) gerechnet: Ihre Parametrisierung ist isometrisch (Ursprung und zwei orthonormale Achsen), Abstände in (u, v) sind Abstände im Raum.
2. Kandidaten sind die Lanes, deren Edge-Curve mit ihrer Box (erweitert um die Summe der Toleranzen) die Box von x trifft.
3. Für jeden Kandidaten [Curve × Curve](geometrische-algorithmen.md#schnitt-zweier-curves) von x mit der Curve der Edge, mit der Summe aus tol und der Toleranz der Edge. Punkte werden Treffer in einem Punkt, aufliegende Abschnitte Treffer mit t1 > t0. Der Parameter der Edge ist auch der der Lane, weil jede PCurve den Parameter ihrer Curve hat ([Parametrisierung der PCurve](geometrie.md#parametrisierung-der-pcurve)). Verschiebungen um Perioden braucht das nicht: Im Raum gibt es nur eine Kopie jedes Loops.
4. **Zusammenfassen:** Treffer an einem Vertex (innerhalb seiner Toleranz am Ende beider Lanes) werden ein Treffer mit beiden Lanes. Aufliegende Treffer, die über einen Vertex aneinander anschließen, werden ein Treffer mit der Kette ihrer Lanes.
5. **Richtung:** Bei einem Treffer in einem Punkt im Inneren einer Lane mit `Transversal` aus dem Vorzeichen des Kreuzprodukts von `LaneRef.uv_tangent` und der Tangente der PCurve in (u, v): Das Face liegt links der Lane, eine Kreuzung von rechts nach links ist `Entering`. Sonst (an einem Vertex, tangential, aufliegend, oder Kreuzprodukt innerhalb der Winkelauflösung bei null) mit `classify` an der Mitte zwischen diesem Treffer und dem vorigen bzw. nächsten (oder t0 bzw. t1). Vorher außen und nachher innen: `Entering`, umgekehrt `Leaving`, gleich: `Touching`. Am Anfang bzw. Ende des Bereichs gilt die fehlende Seite als die andere: Ein Treffer bei t0 ist `Entering`, wenn die PCurve danach innen liegt, sonst `Leaving`.
6. Liefert `classify` an einer dieser Mitten `Boundary`, liegt dort ein Stück Rand, das Schritt 3 nicht gefunden hat; zwei Antworten widersprechen sich. Ergebnis `NotConverged` an dieser Stelle, damit der Aufrufer scheitert.

Für die Verfolgung im Blend zählen nur `Entering` und `Leaving`; Kernel behandeln einen Rand, den die Kurve nur streift („merely grazed“), ebenso.

## Vertices und Edges gegen ein Face

Die Fragen niedriger Dimension, die der [Boolean](boolean.md#2-ereignisse) und der [Blend](blend.md#c2-schnitte) vor dem Schnitt zweier Faces stellen. Jede verwendet die Summe der Toleranzen der beiden Objekte ([Wann zwei Objekte zusammenfallen](toleranzen.md#wann-zwei-objekte-zusammenfallen)); ein Face zählt mit der linearen Auflösung. Jede liefert nur, was im **Inneren** beider Objekte liegt: Ein Treffer am Ende einer Edge (innerhalb der Toleranz ihres Vertex) oder auf dem Rand eines Face (`Boundary`) gehört der Frage niedrigerer Dimension, die mit mindestens derselben Toleranz fragt und ihn deshalb findet. So hat jede Stelle genau eine Quelle.

```
extension VertexRef
  def on_edge(EdgeRef edge) -> f64?
    # Parameter des nächsten Punkts der Edge (Curve.project), wenn er im Inneren der Edge liegt und höchstens die Summe der
    # Toleranzen von Vertex und Edge entfernt ist
  end

  def on_face(FaceRef face) -> Vec2?
    # (u, v) des nächsten Punkts der Surface (Surface.project über uv_box), wenn er höchstens die Summe der Toleranz des Vertex
    # und der linearen Auflösung entfernt ist und classify Inside liefert
  end
end

extension EdgeRef
  def intersect_edge(EdgeRef other) -> Result<CurveIntersection, IntersectionError>
    # Curve × Curve über den Bereichen beider Edges, mit der Summe ihrer Toleranzen. Punkte an einem Ende einer der Edges fallen
    # weg (die liefern on_edge bzw. der Vergleich der Vertices); aufliegende Abschnitte bleiben vollständig, auch wenn sie an
    # einem Vertex enden.
  end

  def intersect_face(FaceRef face) -> Result<EdgeFaceIntersection, IntersectionError>
    # Curve × Surface der Edge mit dem Face, beschnitten mit seinen Loops, siehe Algorithmus
  end
end

class EdgeFaceIntersection
  EdgeFacePoint points[]            # Im Inneren von Edge und Face, nach t aufsteigend
  EdgeFaceSection sections[]        # Stücke der Edge, die auf der Surface und im Face liegen, nach t0 aufsteigend
end

class EdgeFacePoint
  f64 t                             # Parameter der Edge
  Vec2 uv
  Vec3 position
  Contact contact                   # Transversal: die Edge durchstößt das Face; Tangential: sie berührt es
end

class EdgeFaceSection
  f64 t0
  f64 t1
  PCurve pcurve                     # Die Curve der Edge auf der Surface des Face, im Parameter der Curve
  f64 deviation
  LanePos? along                    # Die Lane des Face, auf deren Edge der Abschnitt liegt; leer im Inneren des Face
end
```

Algorithmus von `intersect_face`:

1. [`Curve.intersect_surface`](geometrische-algorithmen.md#schnitt-von-curve-und-surface) über [t0, t1] der Edge und `uv_box` des Face, mit der Toleranz der Edge plus der linearen Auflösung.
2. **Punkte:** `classify` an `uv`. `Inside` und nicht am Ende der Edge: behalten. `Boundary` und `Outside`: verworfen.
3. **Abschnitte** werden mit dem Face beschnitten: `crossings` ihrer PCurve mit den Loops, mit ihrer `deviation` als Toleranz. Ein Treffer mit t1 > t0 ist ein Abschnitt entlang einer Lane: je `LaneSpan` ein Abschnitt mit `along`; die Edge liegt dann auf einer Edge des Face, und der Boolean braucht davon nur die PCurve (siehe [`SectionPartner.OnEdge`](boolean.md#2-ereignisse)). Zwischen den Treffern `classify` an der Mitte jedes Stücks: `Inside` ist ein Abschnitt im Inneren, `Outside` wird verworfen.

## Schnitt zweier Faces

```
extension FaceRef
  def intersect(FaceRef other, Vec3 through[], IntersectionBranch known[]) -> Result<FaceIntersection, IntersectionError>
    # Die Stücke der Schnittkurven von self (a) und other (b), die in beiden Faces liegen. through: Punkte, an denen Stücke enden
    # (im Boolean die Ereignisse des Paars); known: Äste, die schon bekannt sind (im Boolean die aufliegenden Abschnitte).
  end

  def coincidence(FaceRef other) -> Result<Orientation?, IntersectionError>
    # Ob self und other in ihrem gemeinsamen Gebiet aufeinanderliegen, siehe unten. Leer, wenn nicht.
  end
end

class FaceIntersection
  FacePiece pieces[]
  IntersectionPoint points[]        # Enden der Stücke; hint gesetzt, wenn der Punkt aus through kommt
end

class FacePiece
  Curve curve
  PCurve pcurve_a                   # Auf der Surface von self, im Parameter von curve
  PCurve pcurve_b                   # Auf der Surface von other
  f64 t0
  f64 t1
  BranchEnds ends                   # Index in points
  Contact contact
  f64 deviation
end
```

Algorithmus von `intersect`:

1. [`Surface.intersect`](geometrische-algorithmen.md#schnitt-zweier-surfaces) mit einer `SearchRegion` aus den (u, v)-Bereichen beider Faces (entrollt, siehe [Periodische Flächen](geometrie.md#periodische-flachen)) und ihren Boxen, `Hints.through` = through, `Hints.known` = known. Die Toleranz ist das Maximum der Toleranzen der Edges beider Faces und der linearen Auflösung.
2. Die Äste sind an jedem Hinweispunkt geteilt ([Regeln](geometrische-algorithmen.md#ergebnis)); zusätzlich werden sie an den Punkten geteilt, an denen sie den Parameterbereich eines Face verlassen.
3. **Beschneiden:** `classify` in beiden Faces an der Mitte jedes Teilstücks (`pcurve_a` in self, `pcurve_b` in other). `Inside` in beiden: ein `FacePiece`. `Outside` in einem: verworfen. `Boundary` an der Mitte eines Stücks, das kein bekannter Ast ist: Das Stück liegt auf einer Edge, die die Frage niedrigerer Dimension nicht als aufliegend erkannt hat, und das ist ein Widerspruch zwischen zwei Antworten. Ergebnis `NotConverged` an der Mitte, damit der Aufrufer scheitert, statt eine doppelte Kante anzulegen.
4. Bekannte Äste kommen unverändert als Stücke zurück, mit `contact` aus dem Ast.

Weil die Stücke an den Hinweispunkten enden und nicht an selbst gesuchten Kreuzungen mit den Loops, enden die Schnittkurven zweier Faces, die eine Edge teilen, an derselben Stelle: Beide bekommen denselben Punkt aus Edge gegen Face. Kernel schneiden aus demselben Grund erst die Edges und dann die Faces.

Algorithmus von `coincidence`: [`Surface.max_distance`](geometrische-algorithmen.md#abstande) der Surface von self zur Surface von other über `uv_box` von self, mit `inside(uv)` = self `classify` ist `Inside` und die Projektion von `surface(uv)` auf other liegt in other (`Inside`); die Toleranz wie bei `intersect`. `Within`: `Same`, wenn `FaceRef.normal` beider Faces am ersten Startwert im Gebiet in dieselbe Richtung zeigen (Skalarprodukt positiv), sonst `Opposite`. `Exceeds`: leer. Der Aufrufer fragt nur, wenn er schon weiß, dass das gemeinsame Gebiet von aufliegenden Edges berandet ist (siehe [Aufliegende Gebiete im Boolean](boolean.md#aufliegende-gebiete)).

## Punkt im Body

```
extension BodyRef
  def classify(Vec3 p, FaceIndex? index) -> Containment3
    # Ob p im Material des Solids liegt, siehe Algorithmus. index: ein vorher gebauter Index über die Faces des Bodys; leer, dann
    # baut classify ihn selbst. Wer viele Punkte gegen denselben Body prüft, baut ihn einmal.
  end
end

enum Containment3
  Inside
  Outside
  OnFace(FaceId face, Vec2 uv)      # p liegt innerhalb der Toleranz auf dem Rand des Bodys, an dieser Stelle dieses Face
end

class FaceIndex
  # Räumlicher Index über die Faces eines Bodys
  FaceId faces[]                    # Nach ID aufsteigend
  BoxTree tree                      # Über die Boxen der Faces, gleicher Index wie faces

  def new(BodyRef body) -> FaceIndex
    # Box jedes Face aus Surface.box über seine uv_box, wie die Boxen der Auswertung; der Baum aus der Numerik
  end
end
```

Nur für Solids; für einen Sheet gibt es kein Innen, und der Aufruf ist ein Bug.

**Der nächste Treffer entscheidet, nicht die Parität.** Ein Strahl von p zu einem Punkt q, der sicher im Inneren eines Face liegt, trifft den Rand des Bodys zuerst an einer Stelle h. Zeigt der Strahl dort in Richtung der Normale des Face (aus dem Material heraus), kommt er von innen: p ist `Inside`; zeigt er gegen sie, `Outside`. Die Normale ist die orientierte (`FaceRef.normal`), also gilt das auch an Hohlräumen, deren Faces in den Hohlraum zeigen. Gegenüber der Parität zählt nur ein Treffer: Ein Fehler oder eine Entartung weiter weg auf dem Strahl ändert nichts.

Algorithmus:

1. Liegt p außerhalb der Hülle aller Boxen des Index, erweitert um `MAX_LOCAL_TOL`: `Outside`.
2. Die Ziel-Faces werden der Reihe nach versucht, nach dem Abstand von p zu ihrer Box aufsteigend, bei gleichem Abstand nach ID. Für jedes: q = `surface(inner_point)` ([Innerer Punkt](#innerer-punkt)).
3. Die Strecke von p nach q als Line; Kandidaten sind die Faces, deren Box sie trifft (`BoxTree.query_segment`). Für jeden: [`Curve.intersect_surface`](geometrische-algorithmen.md#schnitt-von-curve-und-surface), jeder Treffer mit `classify` im Face; behalten werden `Inside` und `Boundary`. Das Ziel-Face trifft die Strecke spätestens bei q.
4. h ist der Treffer mit dem kleinsten Abstand von p.
   - Ist dieser Abstand höchstens die Toleranz der Stelle (die Toleranz der Edge bei `Boundary`, sonst die lineare Auflösung): `OnFace(face, uv)` von h, auch wenn h auf einem Rand liegt.
   - **Entartet** ist h, wenn er auf dem Rand seines Face liegt (`Boundary`), wenn die Strecke die Surface dort nur berührt (`Tangential`, oder der Winkel zwischen Strecke und Tangentialebene liegt unter der Winkelauflösung), oder wenn ein zweiter Treffer innerhalb der Summe der Toleranzen gleich weit von p liegt. Dann das nächste Ziel-Face.
   - Sonst entscheidet das Vorzeichen des Skalarprodukts von (q − p) und `FaceRef.normal` an h: positiv `Inside`, negativ `Outside`.
5. Ist jedes Ziel-Face entartet, ist das ein Bug: Jede Strecke zu einem inneren Punkt eines jeden Face träfe zuerst eine Kante oder streifte eine Fläche.

Meist entscheidet das erste Ziel-Face, weil die Strecke zu einem inneren Punkt fast nie genau eine Kante trifft. Die Kosten sind ein `inner_point` und die Schnitte der Strecke mit den Faces, die der Index liefert; bei einem nahen Ziel-Face sind das wenige.

Verworfen: der Winkel, unter dem p den Rand sieht (Windungszahl über alle Faces). Er ist unabhängig von Entartungen, braucht aber ein Flächenintegral über jedes Face, auch über die weit entfernten, und ist damit bei großen Bodies um Größenordnungen teurer.

## Konstanten

Definiert im Modul der Face-Algorithmen.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `CLASSIFY_RETRY_FRACTION` | 0,1 | Anteil des Parameterbereichs der Lane, um den der Bezugspunkt bei einem entarteten Weg verschoben wird | Ein Zehntel verlässt eine isolierte Entartung (ein Vertex auf dem Weg, eine Berührung) sicher und bleibt weit von den Enden der Lane. |
| `CLASSIFY_MAX_RETRIES` | 4 | Höchstzahl der Verschiebungen | Zweimal zu jeder Seite, zusammen höchstens zwei Zehntel von der Mitte weg, also noch auf der Lane. Mehr Entartungen auf einer Lane verletzen die Mindestgröße. |

## Offene Fragen

- Caches für Faces, die oft klassifiziert werden (Tessellierung, Boolean): z. B. die (u, v)-Bereiche der Loops, siehe die offene Frage zu abgeleiteten Daten im [Schichtenmodell](schichtenmodell.md#offene-fragen).
