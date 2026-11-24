# Objekte außerhalb des Sketches

Dieses Dokument sagt, was ein offener Sketch von den Objekten vor ihm nimmt (Vertices, Edges und Faces des Modells, Kurven und Punkte früherer Sketches), und was die Relation Pierce für Kurven tut, die seine Ebene durchstoßen. Die Splines des Sketches stehen in [sketch-spline.md](sketch-spline.md).

## Bilder in der Ebene

### Ziel

Ein Punkt des Sketches liegt dort, wo eine Kurve außerhalb des Sketches beginnt oder endet, z. B. die Mitte eines Vielecks am Anfang der Spline, entlang der es ausgetragen wird.

### Prinzip

**Ein Objekt außerhalb des Sketches zählt als das, was es im Sketch wird.** Wer es in einer Relation, einer Bemaßung oder beim Zeichnen nennt, nennt sein Bild in der Ebene; der Kernel nimmt das Bild durch eine implizite Ableitung `Convert` als Konstruktionsgeometrie in den Sketch. Ein Punkt wird immer ein Punkt. Deshalb sind die Punkte einer Kurve unabhängig von der Art der Kurve da: Eine Spline, für die ein Sketch kein Bild hat, gibt ihm trotzdem ihre Enden und Fit-Punkte.

| Objekt außerhalb | Bild | Relationen |
|---|---|---|
| Vertex, Punkt eines früheren Sketches (Ende, Mittelpunkt, Fit-Punkt, Ursprung) | Punkt | wie ein Punkt des Sketches, der nicht wandert |
| Edge oder Kurve auf einer Linie | Linie | wie eine Linie |
| auf einem Kreis | Kreis, Bogen, Ellipse oder Strecke, je nach Lage | wie ein Kreis oder Bogen |
| auf einer Ellipse | Ellipse oder Strecke | Punkt auf Kurve |
| NURBS, Schnittkurve, Text | keins (`ProjectionUnsupported`) | keine auf der Projektion; ihre Punkte zählen nach der ersten Zeile |
| Face | ihre Edges | keine, nur als Ganzes ableitbar |

Wählbar sind die Punkte der gezeigten früheren Sketches, auch die von Konstruktionsgeometrie, so wie in jedem Feature, das einen Punkt eines Sketches nimmt; sie erscheinen dazu als Punkte in der Ansicht. Ein Punkt des Sketches selbst geht vor, dann folgen die Punkte des Modells, dann die Kurven.

Liegt ein Ende in der Ebene des Sketches (die Ebene steht am Ende senkrecht auf der Kurve), ist sein Bild der Ort, an dem die Kurve die Ebene durchstößt; das prüft ein Test gegen die Ableitung `Intersection`. Liegt es daneben, ist es die Projektion.

### Durchstoßpunkte

Den Ort, an dem eine Kurve irgendwo auf ihrer Länge die Ebene durchstößt, gibt die Ableitung `Intersection` (Befehl Intersection Points) für jede Art von Kurve: Sie legt einen festen Punkt je Durchstoß in den Sketch, der dann wie jeder Punkt coincident wird. In einem Schritt, für einen Punkt, tut es die Relation Pierce.

## Die Relation Pierce

### Ziel

Ein Punkt des Sketches und eine Kurve außerhalb, zusammen gewählt, bieten eine Relation an, die den Punkt auf den Durchstoß der Kurve durch die Ebene legt, z. B. die Mitte eines Profils auf den Pfad seines Sweeps.

### Prinzip

**Eine Kurve außerhalb hat in der Ebene des Sketches zwei Bilder: ihre Projektion und ihre Durchstoßpunkte.** Punkt auf Kurve, Tangente usw. meinen die Projektion, Pierce meint einen Durchstoßpunkt. Pierce ist keine Gleichung: Der Punkt wird eins mit dem Punkt einer impliziten Ableitung `Intersection` dieser Kurve, so wie coincident mit einem Vertex ihn eins mit dem Punkt einer impliziten `Convert` macht. Der Sketch folgt dem Modell über die Ableitung, ein Widerspruch zu anderen Relationen meldet sich wie bei jedem festen Punkt, und die Relation gilt für jede Art von Kurve gleich, weil `plane_crossings` für jede gilt.

Welcher Durchstoßpunkt gemeint ist, entscheidet eine Regel: **der Ort, der dem Punkt des Sketches jetzt am nächsten liegt** (`Vec2::nearest_of`). Durchstoßpunkte, die innerhalb der Toleranz zusammenfallen, sind ein Ort, von dem der erste entlang der Kurve genommen wird; zwei verschiedene Orte, deren Abstände sich nur innerhalb der Toleranz unterscheiden, sind gleich nah, und weder das Rauschen noch die Reihenfolge entscheidet. Die Toleranz ist die Summe der Toleranzen zweier Orte, zweimal die lineare Auflösung. Die Ableitung enthält alle Durchstoßpunkte, die Relation hängt am Namen des gewählten (`Pierce(Kurve)`, mehrere nach ihrer Ordnung entlang der Kurve). Jeder weitere Punkt auf derselben Kurve nimmt dieselbe Ableitung.

### Fälle

| Fall | Orte | Ergebnis |
|---|---|---|
| Kurve kreuzt die Ebene einmal, innen oder an einem Ende | 1 | der Punkt liegt darauf |
| Kurve kreuzt mehrmals (Kreis, Spline) | n | der nächste |
| zwei Orte gleich weit vom Punkt, innerhalb der Toleranz | n | `PierceTied`: den Punkt näher schieben |
| Kurve berührt die Ebene nur | wie `plane_crossings` es meldet | wie ein Durchstoß |
| Kurve trifft die Ebene nicht, liegt in ihr oder parallel zu ihr | 0 | `NotPierced`; liegt sie in der Ebene, ist Punkt auf Kurve gemeint |
| Suche scheitert | – | `PierceFailed` |
| nach einer Änderung des Modells ein anderer Satz von Durchstoßpunkten | – | wie bei jeder Ableitung `Intersection`, siehe offene Punkte |
| Auswahl: Ursprung, Punkt außerhalb, mehrere Punkte, mehrere Kurven | – | nicht angeboten |
| Auswahl: Text, Face | – | nicht angeboten (mehrere Kurven) |
| Auswahl: Kurve des Sketches selbst | – | nicht angeboten; sie liegt in der Ebene |

### Wo es gebaut ist und was es kostet

- **Protokoll** (Version 36): die Referenz `SketchRef::Pierce { curve, near }` neben `PointOf`; `near` ist der Punkt des Sketches, wie er vor dem Batch liegt. Aufgelöst wird sie in `sketch_edits` wie ein Name außerhalb, mit `Intersection` statt `Convert`. Die UI kann den Durchstoßpunkt nicht selbst nennen: Sie kennt ihre Zahl nicht.
- **UI:** die Art `pierce` in `constraints.ts`; sie erzeugt `mergePoints`. Sie steht neben „Punkt auf Kurve“ auch für Linien, Kreise und Edges.
- **Kernel:** keine neue Constraint, keine Gleichung, keine Änderung am Solver und an der Datei. Je Kurve eine Ableitung mit einer Quelle (rund 60 Byte und n Punkte) und bei jeder Regeneration ein `plane_crossings`: O(1) für Linie, Kreis und Ellipse, der allgemeine Weg für NURBS und Schnittkurven.

## Offene Punkte

- **Ränge der Durchstoßpunkte:** Ein einziger heißt `Pierce(Kurve)` ohne Rang. Wird die Kurve so geändert, dass sie ein zweites Mal kreuzt, heißen beide anders, und der bisherige Punkt ist `Lost`, obwohl es ihn noch gibt; kommt bei mehreren einer davor hinzu, wandert die Relation auf einen anderen. Das galt schon für den Befehl Intersection Points und gilt ebenso für Pierce. Ein anderer Name (nach der Richtung des Durchstoßes) oder ein Wiederfinden nach der Lage ändert Namen in gespeicherten Teilen.
- **Fangen beim Zeichnen:** Durchstoßpunkte werden nicht gefangen. Als Art der Punkte des Kernels (`SnapKind`) kostete das ein `plane_crossings` je Kurve der Ansicht.

## Verlauf

- 24.11.: Bug Report 2026-11-24-192942. Der Kernel nahm die Punkte früherer Sketches schon als Referenzgeometrie, die Ansicht des Sketches bot sie nicht an (`SKETCH_PICKABLE` ohne `sketchPoint`, `viewObjects` ohne Punkte). Die Auswahl des Berichts, Punkt und Spline, deckt die Relation Pierce; Entwurf am selben Tag abgenommen.
