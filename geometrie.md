# Geometrie

Die Geometrie beschreibt die Form: Kurven und Flächen und ihre Auswertung in ihrer eigenen Parametrisierung. Sie weiß nichts von Topologie. Welche Geometrie zu welchem Topologie-Objekt gehört, speichert die [Topologie](topologie.md#zuordnung-zur-geometrie). Zur Einordnung in die Schichten siehe [Schichtenmodell](schichtenmodell.md#geometrie).

## Klassen

| Klasse | Abbildung | Bedeutung | Gehört in der Topologie zu |
|---|---|---|---|
| Surface | (u, v) → (x, y, z) | Fläche im Raum | Face |
| Curve | t → (x, y, z) | Kurve im Raum | Edge |
| PCurve | t → (u, v) | Kurve im Parameterraum einer Surface, derart dass Surface(PCurve(t)) = Curve(t) für jedes t im Bereich [`t0`, `t1`] der Edge, innerhalb der Toleranz der Edge (siehe [Parametrisierung der PCurve](#parametrisierung-der-pcurve)). Die Surface ist die des Faces der Lane, die Curve die der Edge der Lane. | Lane |
| Point | (x, y, z) | Punkt im Raum | Vertex |

Die PCurve selbst kennt weder Surface noch Curve, sie ist nur eine Kurve in der Ebene (u, v). Welche Surface und welche Curve zu ihr gehören, ergibt sich erst aus der Topologie über ihre Lane.

Attribute und Methoden der Klassen sind noch nicht spezifiziert.

**Geometrie-Objekte sind unveränderlich.** Ändern heißt: ein neues Objekt bauen und es über den Body austauschen (z. B. `body.lane_mut(l).set_pcurve(p)`). So läuft jede Änderung über den Body, der seine Invarianten prüfen kann, und Geometrie kann gefahrlos von mehreren Objekten geteilt werden.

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

Preis: Wer eine Edge erzeugt (z. B. aus dem Schnitt zweier Flächen, bei dem Curve und PCurves getrennt angenähert werden), muss die PCurves passend parametrisieren. Gelingt das nicht genau genug, wird die Toleranz der Edge erhöht. Der Aufwand fällt einmal beim Erzeugen an statt bei jeder Verwendung.

Verworfene Alternativen:

- **PCurve in Laufrichtung der Lane.**
- **Eigener Parameter der PCurve, nur geometrische Nähe.**
- **Gleicher Parameter als optionales Merkmal.**

## Offene Fragen

- Attribute und Methoden von `Surface`, `Curve`, `PCurve` und `Point`, welche Kurven- und Flächentypen es gibt.
