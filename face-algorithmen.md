# Face-Algorithmen

Name im Code: `FaceAlgorithms`. Schnitte und Klassifikation unter Berücksichtigung der Topologie: ob ein Punkt in einem Face liegt, welche Stücke der Schnittkurve zweier Surfaces innerhalb beider Faces liegen, ob ein Punkt in einem Body liegt. Die Schicht kennt die [orientierte Geometrie](schichtenmodell.md#orientierte-geometrie) und alles darunter. Sie verwendet die [geometrischen Algorithmen](geometrische-algorithmen.md) für die unbeschnittenen Schnitte und beschneidet deren Ergebnis mit den Loops der Faces. Zur Einordnung siehe [Schichtenmodell](schichtenmodell.md#face-algorithmen).

Die Algorithmen hängen als [Extensions](pseudocode.md#extensions) an den [Handles](topologie.md#handles) der Topologie, z. B. `world.face(f).classify(uv)`. Toleranzen bekommen sie von den Objekten (`tol` an Edge und Vertex) oder als Parameter; was sie entscheiden, merken sie sich nicht (siehe [Toleranzen in den Schichten](toleranzen.md#toleranzen-in-den-schichten)).

Bisher ausgearbeitet ist der Punkt-im-Face-Test. Schnitt zweier Faces und Punkt im Body sind skizziert.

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

## Schnitt zweier Faces

Skizze, noch nicht ausgearbeitet: `FaceRef.intersect(FaceRef other, f64 tol) -> FaceIntersection` ruft [`Surface.intersect`](geometrische-algorithmen.md#schnitt-zweier-surfaces) mit einer `SearchRegion` aus den (u, v)-Bereichen beider Faces (entrollt, siehe [Periodische Flächen](geometrie.md#periodische-flachen)) und ihren Bereichen im Raum. Jeder Ast des Ergebnisses wird an den Loops beider Faces beschnitten: Schnittpunkte der PCurve des Asts mit den PCurves der Lanes (Curve × Curve in (u, v)), dazwischen `classify` an einem Punkt in der Mitte jedes Stücks. Übrig bleiben die Stücke, die in beiden Faces liegen, mit ihren Parameterbereichen; Punkte und Gebiete ebenso. Die Toleranz ist das Maximum der Toleranzen der beteiligten Edges und der linearen Auflösung.

## Punkt im Body

Skizze: `BodyRef.classify(Vec3 p) -> Containment3` mit `Inside`, `Outside`, `OnFace(FaceId, Vec2 uv)`. Ein Strahl von p wird mit den Faces des Bodys geschnitten (Curve × Surface aus den geometrischen Algorithmen, dann `classify` im Face), die Parität der Treffer entscheidet; Treffer in einer Edge oder einem Vertex oder tangential zur Surface sind Sonderfälle, bei denen der Strahl gedreht wird, deterministisch wie oben. Für Sheets gibt es kein Innen.

## Konstanten

Definiert im Modul der Face-Algorithmen.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `CLASSIFY_RETRY_FRACTION` | 0,1 | Anteil des Parameterbereichs der Lane, um den der Bezugspunkt bei einem entarteten Weg verschoben wird | Ein Zehntel verlässt eine isolierte Entartung (ein Vertex auf dem Weg, eine Berührung) sicher und bleibt weit von den Enden der Lane. |
| `CLASSIFY_MAX_RETRIES` | 4 | Höchstzahl der Verschiebungen | Zweimal zu jeder Seite, zusammen höchstens zwei Zehntel von der Mitte weg, also noch auf der Lane. Mehr Entartungen auf einer Lane verletzen die Mindestgröße. |

## Offene Fragen

- Schnitt zweier Faces und Punkt im Body sind nur skizziert; Ergebnis-Typen und Toleranzen fehlen.
- Wie die Toleranz einer Edge für `Boundary` von (u, v) in den Raum umgerechnet wird, ohne für jeden Kandidaten `surface` auszuwerten (z. B. über eine Schranke der Ableitungen der Surface).
- Caches für Faces, die oft klassifiziert werden (Tessellierung, Boolean): z. B. die (u, v)-Bereiche der Loops, siehe die offene Frage zu abgeleiteten Daten im [Schichtenmodell](schichtenmodell.md#offene-fragen).
