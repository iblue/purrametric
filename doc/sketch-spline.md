# Splines im Sketch

## Ziel

Der Sketch hat Splines durch Fit-Punkte (`InterpolatingSpline`) als Entity wie jede andere: im Solver, in Regionen und Loops, in jedem Feature, das Regionen oder Kurven nimmt (Extrude, Revolve, Loft, Sweep, Planar Surface), im Protokoll, in der Datei, in der UI und im Translator der Library (`skFitSpline`, 542 Teile der Library scheitern zuerst daran, siehe [library-goal.md](library-goal.md)). Die Kurve ist dieselbe, die CADFS baut, so dass Volumen, Fläche und Lage eines Teils innerhalb der Toleranzen der Library übereinstimmen.

## Prinzip

**Eine Spline ist die Kurve ihrer Fit-Punkte an ihren Parametern.** Die Parameter folgen aus den Punkten, außer ein Stück einer Spline bringt die des Originals mit (siehe Stücke). Die Fit-Punkte sind Punkte des Sketches wie alle anderen: andere Entities teilen sie, Constraints halten sie, der Solver bewegt sie. Die Spline selbst bringt keine Gleichung in den Solver; ihre Kurve folgt aus der Lage ihrer Punkte, so wie die Kurve eines Bogens aus Mittelpunkt, Anfang, Mitte und Ende folgt. Die Ableitungen an den Enden sind gegebene Vektoren der Ebene (wie der Radius eines Kreises gespeichert ist, aber keine Unbekannte); sie bleiben, wie sie sind, wenn sich die Punkte bewegen.

**Die Kurve:** die kubische B-Spline durch die Fit-Punkte, C2 überall, mit einfachen Knoten an den Parametern der Punkte. Die Parameter sind zentripetal: 0 am ersten Punkt, dann die Wurzeln der Abstände aufeinanderfolgender Punkte aufsummiert und durch ihre Summe geteilt, so dass der letzte Punkt bei 1 liegt. An einem offenen Ende gilt die gegebene erste Ableitung nach diesem Parameter, ohne sie ist das Ende natürlich (zweite Ableitung null). Eine geschlossene Spline ist periodisch, C2 auch am Anfang. Die Interpolation ist eine Methode der Geometrie (`NurbsCurve::interpolating`, `centripetal_nodes`), die Wahl der Parameter gehört zur Definition der Entity (Tabelle der Kurven in `pm-sketch`).

**Die Flächen der Features:** Extrude und Sweep nehmen die Kurve, wie sie ist (`Surface::Extrusion`, `SweepSurface`). Für Revolve hat die Geometrie keine eigene Rotationsfläche; die Rotation einer B-Spline ohne Gewichte ist eine NURBS-Fläche (`NurbsSurface::revolution`): längs exakt die Kurve selbst (ihr Stück über den Bereich der Edge, `NurbsCurve::piece`), quer der Kreis der Drehung als kubische Spline durch seine Punkte in gleichen Winkeln (periodisch bei voller Drehung, sonst mit den Tangenten des Kreises eingespannt). Der Abstand der Stützstellen folgt aus der Fehlerschranke der kubischen Spline, √2 · 5/384 · h⁴ mal dem größten Abstand eines Kontrollpunkts von der Achse, so dass die Fläche innerhalb von `FIT_ACCURACY` an der exakten Rotationsfläche liegt; bei u = 0 ist sie die Kurve selbst, u ist der Drehwinkel. Ein Ende der Kurve innerhalb seiner Toleranz auf der Achse wird auf die Achse gelegt: eine Reihe von Kontrollpunkten in einem Punkt, ein Pol, den die NURBS-Fläche kennt.

**Was eine Kurve kann, kann die Spline.** Die Regionen arbeiten auf `Curve` (Schnitte, Knoten, Ordnung an den Knoten, Zyklen, Fläche); die Fläche einer Kurve ohne Gewichte ist in geschlossener Form exakt (Kronrod-Regel je Span, exakt für den Grad 2p − 1 des Integranden).

**Die Schnitte im Sketch sind Schnitte in seiner Ebene.** Alle Kurven eines Sketches liegen in z = 0; der Sketch schneidet sie mit `intersect_curve_in_plane`. Gegen eine Linie oder einen Kreis nimmt der allgemeine Weg dann den vorzeichenbehafteten Abstand (m · (B − o) bzw. |B − c| − r) statt des Abstands ohne Vorzeichen: Seine Nullstellen und Extrema zwischen den Startwerten finden zwei Schnitte, die näher beieinander liegen als zwei Startwerte. Der Fall, an dem das sichtbar wurde: eine Spline, die am gemeinsamen Ende eines Bogens unter 0,34° gegen dessen Tangente ankommt und ihn 0,8 mm davor flach schneidet (eine Familie von etwa 40 Teilen der Library, die bisher an „an imprint edge that bounds no region“ scheiterten); ohne Vorzeichen zeigt der Abstand dort nur ein Minimum am Ende.

**Eine Kurve, die sich selbst schneiden kann, wird mit sich selbst geschnitten.** Linien, Kreise und Ellipsen schneiden sich nie selbst; eine Spline wird an ihren Spans geteilt und dann halbiert, bis die Tangenten jedes Stücks innerhalb weniger als eines rechten Winkels um eine Richtung liegen (ihr Tangentenkegel): Ein solches Stück läuft entlang dieser Richtung vorwärts und kann sich nicht selbst treffen. Je zwei Stücke, deren Boxen sich treffen, werden geschnitten; die Stoßstelle zweier Nachbarn ist kein Schnitt. Eine Kurve, die einen Knoten verlässt und zu ihm zurückkehrt, passiert ihn zweimal, mit der Schleife dazwischen als Edge; zwei Durchgänge, zwischen denen sie am Knoten bleibt (ihre Mitte innerhalb der linearen Auflösung), sind einer, wie bisher. Was eine Entity eigens behandelt (Extend, Offset, Constraints auf der Kurve, Bemaßung), nimmt die Spline nicht; das ist abwesend, nicht halb vorhanden. Split und Trim nehmen sie wie jede Kurve (siehe Stücke).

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
| Spline schneidet sich selbst | Knoten am Schnitt, die Schleife eine Edge vom Knoten zu ihm zurück | – |
| `PointOnCurve`, Tangente usw. mit der Spline | – | `WrongEntityKind` |
| Split, Trim | Stücke mit den Parametern des Originals (siehe Stücke) | – |
| Extend, Offset | – | `WrongEntityKind`, `NotOffsettable` |
| eigene Parameter, die keine sind (nicht einer pro Punkt, nicht aufsteigend von 0 bis 1) oder an einer geschlossenen Spline | – | `Degenerate` beim Einfügen |
| ein Fit-Punkt wird gelöscht, genug bleiben (offen zwei, geschlossen drei) | durch die übrigen Punkte; eine Ableitung am gelöschten Ende geht mit ihm, das neue Ende ist natürlich | – |
| ein Fit-Punkt wird gelöscht, zu wenige bleiben | keine: der Punkt ist für die Spline nötig, sie geht mit ihm wie eine Linie mit ihrem Ende (die UI bietet das Löschen des Punktes dann nicht an) | – |

Im Translator: `points` sind die Fit-Punkte, der erste und der letzte als Enden (wie bei Linien innerhalb `JOIN_DISTANCE` verbunden), die inneren als Punkte ihrer Koordinaten. Ist der letzte Punkt bitgleich der erste, ist die Spline geschlossen (ohne den wiederholten Punkt). `startDerivative`, `endDerivative` werden wie Punkte in den Frame des Kernels gedreht. Eine geschlossene Spline mit Ableitung und unbekannte Schlüssel sind `Unsupported`.

## Stücke

**Ziel:** Split und Trim nehmen jede Kurve, die der Sketch als Entity hat, und verändern ihre Form nicht.

**Prinzip 1: Ein Stück ist die Entity derselben Kurve über einem Teil ihres Bereichs.** Split und Trim bestimmen nur noch, welche Teile des Bereichs bleiben; was ein Teil ist, sagt eine einzige Funktion der Entity.

**Prinzip 2: Eine Spline ist die Kurve ihrer Fit-Punkte an ihren Parametern** (statt: ihrer Fit-Punkte und sonst nichts). Ohne eigene Parameter sind sie zentripetal, wie bisher. Ein Stück behält die Parameter des Originals: Seine Fit-Punkte sind die des Originals im Teil und die Schnittpunkte als Enden, an jedem Schnitt ist die Ableitung des Originals gegeben, an einem Ende des Originals bleibt dessen Bedingung. Die eingespannte kubische Spline durch gegebene Punkte an gegebenen Parametern ist eindeutig, das Stück ist deshalb das Original. Liegt sein Ende auf einem Punkt, der nur innerhalb der linearen Auflösung auf der Kurve liegt (unten), weicht es höchstens um diese ab.

**Prinzip 3: Stellen einer Kurve unterscheidet ihr Parameter, nicht ihr Ort.** Eine Spline, die sich selbst schneidet, ist an einem Ort zweimal; sie wird an beiden Parametern geteilt, und ein Fit-Punkt ist die Stelle seines Parameters.

| Entity | Stück | Trim braucht Schnitte | Split |
|---|---|---|---|
| Linie | Linie | 1 | ja |
| Bogen | Bogen mit demselben Mittelpunkt | 1 | ja |
| Kreis | Bogen mit demselben Mittelpunkt | 2 | nein (keine Enden) |
| Ellipse | Ellipsenbogen mit denselben drei Punkten | 2 | nein (keine Enden) |
| Ellipsenbogen | Ellipsenbogen mit denselben drei Punkten | 1 | ja |
| offene Spline | offene Spline nach Prinzip 2 | 1 | ja |
| geschlossene Spline | offene Spline nach Prinzip 2, auch über den Anfang hinweg | 2 | nein (keine Enden) |
| Punkt, Text | – (`WrongEntityKind`) | – | – |

- **Punkt am Schnitt:** Liegt er innerhalb der linearen Auflösung auf einem Fit-Punkt auf einem Ende der schneidenden Entity oder auf dem Punkt des anderen Schnitts derselben Operation (Selbstkreuzung), wird dieser Punkt genommen, sonst ein neuer, den die schneidende Entity hält, wenn sie `PointOnCurve` nimmt. Die beiden Enden einer einzelnen Schleife bleiben zwei Punkte am selben Ort. Zwei Stücke einer Spline teilen ihn als gemeinsames Ende.
- **Danach ziehen:** Die Parameter und die gegebenen Ableitungen bleiben, wie sie sind, wie heute eine gegebene Ableitung an einem Ende. Zwei Stücke bleiben an ihrem gemeinsamen Punkt tangential, weil beide dieselbe Ableitung haben.
- **Fit-Punkt eines Stücks löschen:** Sein Parameter geht mit ihm; nach einem Ende laufen die übrigen wieder von 0 bis 1, und die Ableitung am anderen Ende wird mit ihnen skaliert.
- **Constraints:** Eine Spline hat keine eigenen; die auf ihren Punkten bleiben bei den Punkten.
- **Nicht dabei:** Extend einer Spline oder Ellipse, Constraints und Bemaßungen auf der Spline.

**Kosten:** eine Zahl pro Fit-Punkt, nur bei Stücken; `nodes` (optional) an der Entity, im Protokoll (Version 35) und in der Datei (ohne neue Version, ein älterer Kernel lehnt sie ab). `cut.rs` verliert seine Fallunterscheidungen pro Art in Split und Trim.

## Messung der Parametrisierung

Abgeglichen mit den B-Splines, die CADFS in die STEP-Dateien der Library schreibt (Kontrollpunkte gegen die eigenen, invariant unter Bewegungen der Ebene, Skript im Verlauf dieser Arbeit). Kandidaten: Sehnenlänge, zentripetal, uniform; Enden natürlich oder dritte Ableitung null; periodisch.

| Art (erste 120 Programme der 542) | Splines | zentripetal exakt (< 10⁻⁹ mm) | ein anderer Kandidat exakt |
|---|---|---|---|
| offen mit Ableitungen | 219 | 81 (18 davon Zwei-Punkt-Splines, bei denen jede Parametrisierung gleich ist) | nur bei Zwei-Punkt-Splines |
| offen ohne Ableitungen | 21 | 8 (natürliche Enden) | keiner |
| geschlossen | 51 | 31 (periodisch) | keiner |

Die übrigen Splines finden keine Kurve gleicher Zahl von Kontrollpunkten in der STEP-Datei: Ihre Edges sind im Ergebnis geteilt oder gehören zu keinem Körper. Bei jeder gefundenen Kurve trifft zentripetal mit natürlichen bzw. gegebenen Enden auf 10⁻¹³ mm; die Ableitungen sind Ableitungen nach dem auf [0, 1] normierten Parameter (zweiter Kontrollpunkt = P₀ + D₀ · t₁ / 3).

## Messung in der Library

Die 542 Teile, deren erster Grund `skFitSpline` war (Ergebnisse von `5997914a`), gebaut mit `library run --ids` außerhalb von `kernel/library`:

| Ergebnis | vorher | Spline-Entity und Extrude | + Revolve | + Schnitte in der Ebene, Selbstschnitt |
|---|---|---|---|---|
| Correct | 0 | – | 173 | 212 |
| Unsupported | 542 | – | 225 | 189 |
| FeatureFailed | 0 | – | 68 | 64 |
| ReferenceFailed | 0 | – | 36 | 39 |
| Invalid | 0 | – | 23 | 19 |
| TranslationFailed | 0 | – | 8 | 7 |
| Built | 0 | – | 5 | 6 |
| Bug | 0 | – | 4 | 4 |
| Timeout | 0 | – | 0 | 2 (zwei Teile von 60 bis 70 s, unter Last über der Grenze) |

Die neuen ersten Gründe der nicht korrekten Teile (letzte Spalte): Unsupported vor allem `shell` (24), `region query makeQuery CAP_FACE` (18), Imprint-Queries nach der Reihenfolge von Schnitten (17) und mit mehreren Regionen (17), `skText` (15), `face query makeQuery IMPRINT` (14), `extrude surfaceEntities` (11), `transform` (9); FeatureFailed vor allem Sweep `NotNormalToPath` (12) und `UnsupportedPath` (10) entlang Splines, Fillet `TooBig` (8), Sketch `Degenerate` (6, Fit-Punkte innerhalb der linearen Auflösung); Invalid 19 Extrudes, deren Flächenempfindlichkeit nicht konvergiert (siehe unten); ReferenceFailed sind STEP-Dateien der Referenz, die der Import nicht liest.

## Offene Punkte

- Erledigt (22.11.): Die Flächenempfindlichkeit (`area_sensitivity`, Toleranz der Fläche im Vergleich der Library) konvergierte auf Extrusionen von Splines mit Wendepunkten nicht. Ursache war nicht der Knick der Dichte √(2·(κ₁² + κ₂²)) entlang der Wendelinien allein, sondern die Regel der Quadratur, die jede Zelle gegen ihren Anteil am Ziel nach Fläche prüfte: An einer Linie mit Knick braucht das Zellen umgekehrt proportional zum Ziel (eine Glättung der Dichte verschiebt das nur), und das absolute Ziel von 1 % der Diagonale verlangte von einer Spline, die hin und her läuft (S bis zum 80-fachen der Diagonale), Stellen, die niemand liest. Jetzt schränkt das Ziel die Summe der Fehlerschätzungen ein, und S wird auf 1 % von sich selbst berechnet. Regel, Fälle und Messung: [quadrature.md](quadrature.md). 37 der 48 Teile sind korrekt, der Rest scheitert an der Referenz oder an anderen Blöcken.
- Sweep entlang einer Spline: `NotNormalToPath` (das Profil steht nicht senkrecht auf dem Pfad, was CADFS nicht verlangt) und `UnsupportedPath` (eine NURBS-Strecke, deren Tangente sich um mehr als einen rechten Winkel dreht); die Strecke könnte an denselben Stellen geteilt werden wie für den Selbstschnitt.
- Revolve einer Ellipse oder einer rationalen Kurve: weiter keine Fläche (`Sweep.Unsupported`); die Rotation als NURBS gilt nur für B-Splines ohne Gewichte. Eine eigene prozedurale Rotationsfläche würde die Näherung quer ersetzen, kostet aber einen neuen Flächentyp in jedem Algorithmus.
- Zwei Splines, die fast aufeinander liegen und erst gegen ein Ende auseinanderlaufen (eine Spline und dieselbe ohne ihren letzten Punkt): Der allgemeine Weg ohne Vorzeichen entscheidet den Abschnitt nicht (`Sketch.IntersectionFailed`). Ein vorzeichenbehafteter Abstand von einer Spline bräuchte die Projektion; offen.
- Projektion von B-Spline-Edges des Modells in einen Sketch (`Convert`) als Spline.
- Eine Spline außerhalb des Sketches gibt ihm ihre Punkte und ihre Durchstoßpunkte, aber keine Projektion: [sketch-outside.md](sketch-outside.md).
- Constraints auf der Spline (Punkt auf Kurve, Tangente an den Enden über die Ableitung) und Ableitungen als Griffe im Sketcher; das Werkzeug im Sketcher setzt nur Fit-Punkte (natürliche Enden).
- Bugs unter den 542: Projektion auf eine Sweep-Fläche mit unbegrenztem Bereich (2, `Sweep Internal.Unspecified`), Loft (1), Klassifikation im Mirror (1).

## Messung der Stücke

An der Spline durch (−30, 0), (0, 30), (30, 0), geteilt bei 10, 20 und 35 % des Parameters (Bug Report 2026-11-24-192723): Mit den Parametern des Originals weicht das Stück 10⁻¹⁴ mm ab, mit neuen zentripetalen Parametern 0,56, 1,19 und 2,45 mm.
