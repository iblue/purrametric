# Face-Algorithmen

Name im Code: `FaceAlgorithms`. Schnitte und Klassifikation unter Berücksichtigung der Topologie: ob ein Punkt in einem Face liegt, welche Stücke der Schnittkurve zweier Surfaces innerhalb beider Faces liegen, ob ein Punkt in einem Body liegt. Die Schicht kennt die [orientierte Geometrie](schichtenmodell.md#orientierte-geometrie) und alles darunter. Sie verwendet die [geometrischen Algorithmen](geometrische-algorithmen.md) für die unbeschnittenen Schnitte und beschneidet deren Ergebnis mit den Loops der Faces. Zur Einordnung siehe [Schichtenmodell](schichtenmodell.md#face-algorithmen).

Die Algorithmen hängen als [Extensions](pseudocode.md#extensions) an den [Handles](topologie.md#handles) der Topologie, z. B. `world.face(f).classify(uv)`. Toleranzen bekommen sie von den Objekten (`tol` an Edge und Vertex) oder als Parameter; was sie entscheiden, merken sie sich nicht (siehe [Toleranzen in den Schichten](toleranzen.md#toleranzen-in-den-schichten)).

Bisher ausgearbeitet sind der Punkt-im-Face-Test und die Konvexität einer Edge. Der Schnitt einer PCurve mit den Loops, der Schnitt zweier Faces und der Punkt im Body sind skizziert.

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
  Boundary(LaneId lane, f64 t)   # Auf dem Rand innerhalb der Toleranz der Edge, mit der Lane und dem Parameter der Stelle
end
```

Die Region eines Face in (u, v) ist durch seine Loops bestimmt: Das Face liegt links von jedem Loop, von der Seite der Normale des Face gesehen (siehe [Loop](topologie.md#loop)). In der (u, v)-Ebene heißt das links der Lane, wenn `facing` `Outward` ist, und rechts, wenn `Inward`; die orientierte Geometrie liefert mit `LaneRef.uv_tangent` die Richtung in (u, v) so, dass das Face immer links liegt. Auf periodischen Surfaces ist die Region periodisch, und ein Loop muss in der Ebene nicht geschlossen sein (siehe [Periodische Flächen](geometrie.md#periodische-flachen)). Der Test braucht deshalb einen Bezugspunkt, der sicher innen liegt, statt eines Punkts im Unendlichen, denn auf einer Kugel oder einem Torus gibt es kein Außen: Ein Face kann die ganze Fläche minus ein Loch sein.

Algorithmus:

1. Hat das Face keinen Loop, ist jeder Punkt `Inside` (Kugel, Torus).
2. Liegt `uv` innerhalb der Toleranz einer Edge auf einer ihrer Lanes (im Raum gemessen: `surface(uv)` gegen `surface(pcurve(t))` am nächsten Parameter), ist das Ergebnis `Boundary`.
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

## Konvexität einer Edge

```
extension EdgeRef
  def convexity(f64 t) -> Convexity
    # Öffnung der Edge bei t: konvex, konkav oder tangential, entschieden mit der Winkelauflösung, siehe Algorithmus
  end
end

enum Convexity
  Convex(f64 angle)    # Die Faces knicken nach außen; angle ist der Winkel zwischen den Normalen, 0 < angle ≤ π
  Concave(f64 angle)   # Die Faces knicken nach innen (Hohlkante)
  Smooth               # Die Normalen stimmen innerhalb der Winkelauflösung überein
end
```

Voraussetzung ist eine Edge mit zwei Lanes in verschiedenen Faces. Für eine Rand-Edge eines Sheets oder einen Schlitz ist die Öffnung nicht definiert; der Aufrufer schließt beide vorher aus (der [Blend](blend.md#a-definition) mit `LaminarEdge` und `SlitEdge`). Die [orientierte Geometrie](orientierte-geometrie.md#was-nicht-hierher-gehort) weist die Entscheidung hierher, weil sie eine Toleranz braucht.

Algorithmus, mit den Lanes a und b der Edge:

1. n_a und n_b sind die Normalen der beiden Faces bei t: `FaceRef.normal` an `pcurve(t)` der jeweiligen Lane ([orientierte Geometrie](orientierte-geometrie.md#methoden)), also aus dem Material heraus.
2. angle ist der Winkel zwischen n_a und n_b aus dem Skalarprodukt, in [0, π]. Liegt er unter der [Winkelauflösung](toleranzen.md#globale-genauigkeit): `Smooth`.
3. Das Vorzeichen kommt aus `LaneRef.inward` der Lane a, der Richtung in das Face von a hinein, senkrecht zur Edge. Zeigt sie gegen n_b (Skalarprodukt negativ), liegt das Face von a unter der Tangentialebene von b: `Convex(angle)`. Zeigt sie mit n_b: `Concave(angle)`. Mit b statt a kommt dasselbe heraus.

Beispiele: Kante eines Würfels zwischen Deckel (n_a = +z) und Seite (n_b = +x), `inward` des Deckels ist −x, Skalarprodukt −1: konvex, π/2. Innenkante eines Winkelstücks zwischen Steg (x = t, n = +x) und Boden (y = t, n = +y), `inward` des Stegs vom Boden weg ist +y, Skalarprodukt +1: konkav, π/2. Winkel π ist eine Schneide (konvex) oder ein Schlitz im Material (konkav), beide gültig.

Entlang einer Edge zwischen G1-Flächen ist die Öffnung eine glatte Funktion von t. Wo sie das Vorzeichen wechselt oder null berührt, läuft ein Blend aus; an wie vielen Stellen geprüft wird, entscheidet der Aufrufer (`CONVEXITY_SAMPLES` im [Blend](blend.md#a-definition)).

## PCurve gegen die Loops

Skizze, noch nicht ausgearbeitet: Wo eine Kurve im Parameterraum eines Face dessen Rand kreuzt, und in welche Richtung. Der [Blend](blend.md#b-geometrie) verfolgt damit die Kontaktkurven auf den Trägern, der [Schnitt zweier Faces](#schnitt-zweier-faces) beschneidet damit die Äste.

```
extension FaceRef
  def crossings(PCurve pcurve, f64 t0, f64 t1) -> Crossing[]
    # Alle Stellen in [t0, t1], an denen pcurve eine Lane des Face trifft, nach t aufsteigend, mit der Richtung des Übergangs
  end
end

value class Crossing
  f64 t                # Parameter der PCurve
  LaneId lane          # Die getroffene Lane
  f64 lane_t           # Parameter der Edge an der Stelle
  Transition kind
end

enum Transition
  Entering             # Von außen ins Face
  Leaving              # Aus dem Face hinaus
  Touching             # Berührung ohne Seitenwechsel; für eine Verfolgung kein Ereignis
end
```

Curve × Curve in (u, v) aus den [geometrischen Algorithmen](geometrische-algorithmen.md#offene-fragen) zwischen der PCurve und den PCurves aller Lanes, auf periodischen Surfaces mit den Verschiebungen um Vielfache der Perioden wie beim [Punkt im Face](#punkt-im-face). Die Richtung folgt aus dem Vorzeichen des Kreuzprodukts von `uv_tangent` der Lane und der Tangente der PCurve: Das Face liegt links der Lane, eine Kreuzung von rechts nach links ist `Entering`. Ein Treffer in einem Vertex zählt einmal; seine Richtung ergibt sich aus den Seiten, auf denen die PCurve kurz vor und kurz nach dem Vertex liegt (`classify` an zwei Punkten). Die Toleranz ist die der getroffenen Edge, im Raum gemessen wie bei `Boundary`.

## Schnitt zweier Faces

Skizze, noch nicht ausgearbeitet: `FaceRef.intersect(FaceRef other, f64 tol) -> FaceIntersection` ruft [`Surface.intersect`](geometrische-algorithmen.md#schnitt-zweier-surfaces) mit einer `SearchRegion` aus den (u, v)-Bereichen beider Faces (entrollt, siehe [Periodische Flächen](geometrie.md#periodische-flachen)) und ihren Bereichen im Raum. Jeder Ast des Ergebnisses wird an den Loops beider Faces beschnitten: `crossings` der PCurve des Asts mit den Lanes, dazwischen `classify` an einem Punkt in der Mitte jedes Stücks. Übrig bleiben die Stücke, die in beiden Faces liegen, mit ihren Parameterbereichen; Punkte und Gebiete ebenso. Die Toleranz ist das Maximum der Toleranzen der beteiligten Edges und der linearen Auflösung.

## Punkt im Body

Skizze: `BodyRef.classify(Vec3 p) -> Containment3` mit `Inside`, `Outside`, `OnFace(FaceId, Vec2 uv)`. Ein Strahl von p wird mit den Faces des Bodys geschnitten (Curve × Surface aus den geometrischen Algorithmen, dann `classify` im Face), die Parität der Treffer entscheidet; Treffer in einer Edge oder einem Vertex oder tangential zur Surface sind Sonderfälle, bei denen der Strahl gedreht wird, deterministisch wie oben. Für Sheets gibt es kein Innen.

## Konstanten

Definiert im Modul der Face-Algorithmen.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `CLASSIFY_RETRY_FRACTION` | 0,1 | Anteil des Parameterbereichs der Lane, um den der Bezugspunkt bei einem entarteten Weg verschoben wird | Ein Zehntel verlässt eine isolierte Entartung (ein Vertex auf dem Weg, eine Berührung) sicher und bleibt weit von den Enden der Lane. |
| `CLASSIFY_MAX_RETRIES` | 4 | Höchstzahl der Verschiebungen | Zweimal zu jeder Seite, zusammen höchstens zwei Zehntel von der Mitte weg, also noch auf der Lane. Mehr Entartungen auf einer Lane verletzen die Mindestgröße. |

## Offene Fragen

- Schnitt zweier Faces, PCurve gegen die Loops und Punkt im Body sind nur skizziert; Ergebnis-Typen und Toleranzen fehlen.
- `crossings` mit einer PCurve, die ein Stück weit auf einer Lane liegt (eine Kontaktkurve genau auf einer vorhandenen Kante, siehe [C3 im Blend](blend.md#c-anheften)): ein aufliegender Abschnitt statt einer Kreuzung, wie bei Curve × Curve.
- Wie die Toleranz einer Edge für `Boundary` von (u, v) in den Raum umgerechnet wird, ohne für jeden Kandidaten `surface` auszuwerten (z. B. über eine Schranke der Ableitungen der Surface).
- Caches für Faces, die oft klassifiziert werden (Tessellierung, Boolean): z. B. die (u, v)-Bereiche der Loops, siehe die offene Frage zu abgeleiteten Daten im [Schichtenmodell](schichtenmodell.md#offene-fragen).
