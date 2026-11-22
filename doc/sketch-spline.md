# Splines im Sketch

## Ziel

Der Sketch hat Splines durch Fit-Punkte (`InterpolatingSpline`) als Entity wie jede andere: im Solver, in Regionen und Loops, in jedem Feature, das Regionen oder Kurven nimmt (Extrude, Revolve, Loft, Sweep, Planar Surface), im Protokoll, in der Datei, in der UI und im Translator der Library (`skFitSpline`, 542 Teile der Library scheitern zuerst daran, siehe [library-goal.md](library-goal.md)). Die Kurve ist dieselbe, die CADFS baut, so dass Volumen, Fläche und Lage eines Teils innerhalb der Toleranzen der Library übereinstimmen.

## Prinzip

**Eine Spline ist eine Kurve ihrer Fit-Punkte und sonst nichts.** Die Fit-Punkte sind Punkte des Sketches wie alle anderen: andere Entities teilen sie, Constraints halten sie, der Solver bewegt sie. Die Spline selbst bringt keine Gleichung in den Solver; ihre Kurve folgt aus der Lage ihrer Punkte, so wie die Kurve eines Bogens aus Mittelpunkt, Anfang, Mitte und Ende folgt. Die Ableitungen an den Enden sind gegebene Vektoren der Ebene (wie der Radius eines Kreises gespeichert ist, aber keine Unbekannte); sie bleiben, wie sie sind, wenn sich die Punkte bewegen.

**Die Kurve:** die kubische B-Spline durch die Fit-Punkte, C2 überall, mit einfachen Knoten an den Parametern der Punkte. Die Parameter sind zentripetal: 0 am ersten Punkt, dann die Wurzeln der Abstände aufeinanderfolgender Punkte aufsummiert und durch ihre Summe geteilt, so dass der letzte Punkt bei 1 liegt. An einem offenen Ende gilt die gegebene erste Ableitung nach diesem Parameter, ohne sie ist das Ende natürlich (zweite Ableitung null). Eine geschlossene Spline ist periodisch, C2 auch am Anfang. Die Interpolation ist eine Methode der Geometrie (`NurbsCurve::interpolating`, `centripetal_nodes`), die Wahl der Parameter gehört zur Definition der Entity (Tabelle der Kurven in `pm-sketch`).

**Die Flächen der Features:** Extrude und Sweep nehmen die Kurve, wie sie ist (`Surface::Extrusion`, `SweepSurface`). Für Revolve hat die Geometrie keine eigene Rotationsfläche; die Rotation einer B-Spline ohne Gewichte ist eine NURBS-Fläche (`NurbsSurface::revolution`): längs exakt die Kurve selbst (ihr Stück über den Bereich der Edge, `NurbsCurve::piece`), quer der Kreis der Drehung als kubische Spline durch seine Punkte in gleichen Winkeln (periodisch bei voller Drehung, sonst mit den Tangenten des Kreises eingespannt). Der Abstand der Stützstellen folgt aus der Fehlerschranke der kubischen Spline, √2 · 5/384 · h⁴ mal dem größten Abstand eines Kontrollpunkts von der Achse, so dass die Fläche innerhalb von `FIT_ACCURACY` an der exakten Rotationsfläche liegt; bei u = 0 ist sie die Kurve selbst, u ist der Drehwinkel. Ein Ende der Kurve innerhalb seiner Toleranz auf der Achse wird auf die Achse gelegt: eine Reihe von Kontrollpunkten in einem Punkt, ein Pol, den die NURBS-Fläche kennt.

**Was eine Kurve kann, kann die Spline.** Die Regionen arbeiten auf `Curve` (Schnitte, Knoten, Ordnung an den Knoten, Zyklen, Fläche); die Fläche einer Kurve ohne Gewichte ist in geschlossener Form exakt (Kronrod-Regel je Span, exakt für den Grad 2p − 1 des Integranden). Was eine Entity eigens behandelt (Split, Trim, Extend, Offset, Constraints auf der Kurve, Bemaßung), nimmt die Spline nicht, so wie die Ellipse; das ist abwesend, nicht halb vorhanden.

## Fälle

| Fall | Kurve | Fehler |
|---|---|---|
| offen, beide Ableitungen gegeben | kubisch, eingespannt an beiden Enden | – |
| offen, eine Ableitung gegeben | eingespannt an diesem Ende, natürlich am anderen | – |
| offen, keine Ableitung | natürlich an beiden Enden; zwei Punkte: die Strecke | – |
| geschlossen | periodisch C2; unter vier Intervallen wird jedes halbiert (gleiche Kurve, der periodische Knotenvektor braucht vier Kontrollpunkte) | – |
| zwei aufeinanderfolgende Fit-Punkte innerhalb der linearen Auflösung | – | `Degenerate` (kein Parameterintervall) |
| ein Punkt zweimal, offen unter zwei, geschlossen unter drei Punkten | – | `Degenerate` beim Einfügen |
| Kurve nicht regulär (Spitze) | – | `Degenerate` |
| `PointOnCurve`, Tangente usw. mit der Spline | – | `WrongEntityKind` |
| Split, Trim, Extend, Offset | – | `WrongEntityKind`, `NotOffsettable` |

Im Translator: `points` sind die Fit-Punkte, der erste und der letzte als Enden (wie bei Linien innerhalb `JOIN_DISTANCE` verbunden), die inneren als Punkte ihrer Koordinaten. Ist der letzte Punkt bitgleich der erste, ist die Spline geschlossen (ohne den wiederholten Punkt). `startDerivative`, `endDerivative` werden wie Punkte in den Frame des Kernels gedreht. Eine geschlossene Spline mit Ableitung und unbekannte Schlüssel sind `Unsupported`.

## Messung der Parametrisierung

Abgeglichen mit den B-Splines, die CADFS in die STEP-Dateien der Library schreibt (Kontrollpunkte gegen die eigenen, invariant unter Bewegungen der Ebene, Skript im Verlauf dieser Arbeit). Kandidaten: Sehnenlänge, zentripetal, uniform; Enden natürlich oder dritte Ableitung null; periodisch.

| Art (erste 120 Programme der 542) | Splines | zentripetal exakt (< 10⁻⁹ mm) | ein anderer Kandidat exakt |
|---|---|---|---|
| offen mit Ableitungen | 219 | 81 (18 davon Zwei-Punkt-Splines, bei denen jede Parametrisierung gleich ist) | nur bei Zwei-Punkt-Splines |
| offen ohne Ableitungen | 21 | 8 (natürliche Enden) | keiner |
| geschlossen | 51 | 31 (periodisch) | keiner |

Die übrigen Splines finden keine Kurve gleicher Zahl von Kontrollpunkten in der STEP-Datei: Ihre Edges sind im Ergebnis geteilt oder gehören zu keinem Körper. Bei jeder gefundenen Kurve trifft zentripetal mit natürlichen bzw. gegebenen Enden auf 10⁻¹³ mm; die Ableitungen sind Ableitungen nach dem auf [0, 1] normierten Parameter (zweiter Kontrollpunkt = P₀ + D₀ · t₁ / 3).

## Offene Punkte

- Revolve einer Ellipse oder einer rationalen Kurve: weiter keine Fläche (`Sweep.Unsupported`); die Rotation als NURBS gilt nur für B-Splines ohne Gewichte. Eine eigene prozedurale Rotationsfläche würde die Näherung quer ersetzen, kostet aber einen neuen Flächentyp in jedem Algorithmus.
- Eine Spline, die sich selbst schneidet: Die Regionen schneiden nur verschiedene Kurven miteinander, nicht eine Kurve mit sich selbst.
- Projektion von B-Spline-Edges des Modells in einen Sketch (`Convert`) als Spline.
- Constraints auf der Spline (Punkt auf Kurve, Tangente an den Enden über die Ableitung) und Ableitungen als Griffe im Sketcher.
