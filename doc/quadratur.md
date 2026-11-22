# Adaptive Quadratur

## Ziel

Jedes Integral des Kernels (Fläche, Masseneigenschaften, Flächenempfindlichkeit, Bogenlänge, Fläche einer Kurve) konvergiert, wo sein Integrand integrierbar ist, mit Kosten, die der Rauheit des Integranden folgen und nicht der Feinheit der Zerlegung, die der Aufrufer wählt. Anlass: 48 Teile der Library (34 `Invalid`, 14 `ReferenceFailed`) scheiterten daran, dass `area_sensitivity` nicht konvergierte (siehe [sketch-spline.md](sketch-spline.md), Offene Punkte, und [library-goal.md](library-goal.md)).

## Prinzip

**Das Ziel einer Integration ist eine Schranke der Summe der Fehlerschätzungen aller ihrer Stücke.** Solange die Summe darüber liegt, wird das Stück mit der größten Schätzung geteilt (Intervall halbiert, Zelle geviertelt). Nicht: jedes Stück gegen seinen Anteil am Ziel nach Länge oder Fläche. Der Anteil nach Fläche verlangt von einer Zelle, die einen Knick des Integranden entlang einer Linie überdeckt, einen Fehler im Verhältnis ihrer Fläche; ihr Fehler fällt aber nur mit h³ (Knick wie |x|, Zelle der Breite h), ihr Anteil mit h², so dass die Breite der Zellen an der Linie proportional zum Ziel wird und ihre Zahl umgekehrt proportional. Mit der Summe als Schranke tragen die Zellen entlang der Linie das Ziel gemeinsam: Fehler g · h² · L ≤ Ziel, die Zahl der Zellen wächst nur mit der Wurzel aus dem Kehrwert des Ziels.

**Eine Integration kann mit mehreren Stücken beginnen** (die Teile eines Dreiecks in den Zellen der Spans einer Fläche, `integrate_triangle_in_cells`). Sie teilen das Ziel nach derselben Regel, und jedes Stück bringt ein Budget von `QUADRATURE_MAX_INTERVALS` Teilungen mit; das Budget ist eine Schranke der Kosten, die nicht von der Zahl der Spans abhängen darf.

**Ein Ziel kann relativ sein** (`QuadratureTarget::relative_or_absolute`): die Summe der Schätzungen höchstens das Größere aus einer absoluten Schranke und einem Anteil am Betrag des Integrals (größte Komponente). Das ist das Ziel einer Größe, die auf eine Zahl von Stellen gebraucht wird, unabhängig von ihrer Größe; die absolute Schranke hält ein Integral nahe 0 davon ab, dem Rundungsrauschen seines Integranden nachzujagen. Ein Anteil an einem Ziel (`QuadratureTarget::share`) teilt die absolute Schranke und behält den relativen Anteil: Teile, die je ihr Ziel einhalten, halten zusammen das Ziel des Ganzen ein, wenn ihre Integrale ein Vorzeichen haben; sonst die absolute Schranke plus den relativen Anteil an der Summe ihrer Beträge.

**Determinismus:** Gleich große Schätzungen teilt die Integration in der Reihenfolge, in der die Stücke entstanden; summiert wird am Ende in dieser Reihenfolge. Die laufenden Summen der Schätzungen und der Integrale werden vor dem Ende neu gebildet, damit die Rundung der Subtraktionen nicht entscheidet. Eine Schätzung NaN scheitert sofort.

## Fälle

| Stelle | Vorher | Jetzt |
|---|---|---|
| `Quadrature::integrate`, `integrate_2d`, `integrate_triangle` | jedes Stück gegen seinen Anteil nach Länge bzw. Fläche, 1000 Stücke | Summe der Schätzungen gegen das Ziel, 1000 Teilungen |
| `Quadrature::integrate_triangle_in_cells` | je Teil eine eigene Integration mit dem Anteil nach Fläche und je 1000 Stücken | eine Integration über alle Teile, 1000 Teilungen je Teil |
| Fläche einer Face (`face_density_integral`) | Ziel zu gleichen Teilen je Dreieck und Seite | unverändert (absoluter Teil nach Anzahl, relativer Teil bleibt) |
| Fläche, Masseneigenschaften, Bogenlänge | absolutes Ziel | unverändert, absolut |
| `area_sensitivity` in der Library (`measured`) | absolut 1 % der Diagonale | 1 % von S, mindestens 1 % der Diagonale |

Die Flächenempfindlichkeit S = ∫ √(2(κ₁² + κ₂²)) dA + ∫ θ ds skaliert nur eine Toleranz, die zwei Stellen braucht. Ihre Dichte ist nirgends negativ, die relativen Anteile der Faces und Edges addieren sich also zu dem von S (bis auf die Korrekturen der Seiten zwischen Sehne und Kurve, die negativ sein können, aber von der Größe der Pfeilhöhe sind). Die Annahme des absoluten Ziels, S sei einige Male die Diagonale (Würfel etwa 5·L, Kugel etwa 7·L), gilt nicht für das Extrude einer Spline, die hin und her läuft: Dort ist S ein Vielfaches davon, und das absolute Ziel verlangte Stellen, die niemand liest.

## Messung (22. November 2026, auf `214125198`)

Ursache, gemessen an den Teilen:

- 00127058 (Extrude einer `InterpolatingSpline`): S = 6680 bei einer Diagonale von 175. Die Dichte √2·|κ|·|S_u × S_v| hat entlang der Wendelinien Nullstellen mit Knick (z. B. u = 0,2993 und 0,3221 auf einer Face), dazwischen Knoten der Spline. Anteil am Ziel je Dreieck etwa 10⁻⁴; ein Teildreieck über einem Knick brauchte mehr als 1000 Zellen. Die Glättung √(2(κ₁² + κ₂²) + ε²) mit ε aus dem Anteil der Face änderte nichts, weil die Zone, die sie auflöst, so breit ist wie ε / g und damit wieder proportional zum Ziel: dieselbe Zahl von Zellen.
- 00867384: mit der Summe als Schranke allein noch nicht: S = 8939 bei einer Diagonale von 111, das Ziel 1,11 ist 1,2 · 10⁻⁴ von S; eine Face mit 178 Dreiecken und 178 Seiten brauchte 32.152 Zellen. Mit dem relativen Ziel konvergiert sie.
- 00184006: Eine erste Fassung gab den Teilen eines Dreiecks zusammen 1000 Teilungen; ein Dreieck auf der NURBS-Fläche eines Revolve, an 46 Knoten in u geschnitten, brauchte mehr. Daher das Budget je Teil.

Läufe (`--jobs 6`, Vergleich mit `kernel/library/results` auf main):

| Auswahl | vorher | nachher |
|---|---|---|
| die 48 Teile | 34 `Invalid`, 14 `ReferenceFailed` (S konvergiert nicht) | 37 `Correct`, 9 `ReferenceFailed` (7 `Fit` der Referenz konvergiert nicht, 1 `Unbounded`, 1 Bug der Tessellierung der Referenz), 2 `Built` (Zahl der Bodies, Schwerpunkt) |
| 500 Teile `Correct` auf main | 500 `Correct`, 93,5 s | 500 `Correct`, 93,1 s |
| 10 Teile `Built` mit falscher Fläche | 10 `Built` | 10 `Built`, Toleranz höchstens in der 6. Stelle anders |
| 306 Teile des ursprünglichen Laufs (35 mit S, 265 `Correct`, 6 `Built` mit Fläche), `--jobs 4` | – | keine Regression, 1 besser (00297350); 34 der 35 scheitern jetzt am STEP-Leser (`SURFACE_OF_LINEAR_EXTRUSION`) |

## Offene Punkte

- Die Ziele je Dreieck und Seite einer Face und je Face und Edge eines Bodys werden noch nach Anzahl verteilt. Eine Integration je Face (alle Teile der Dreiecke und Seiten in einer Warteschlange) verteilte das Ziel auch dort nach der Rauheit; gebraucht wurde das für die gemessenen Teile nicht.
