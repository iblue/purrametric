# Splines mit Knicken aus STEP

## Ziel

Der STEP-Leser liest jede B-Spline-Kurve und -Fläche einer Datei, auch wenn ein innerer Knoten eine Vielfachheit über Grad − 2 hat, die sich nicht entfernen lässt (ein Sprung der Krümmung oder ein Knick). Bisher lehnte der Leser solche Splines ab (`Nurbs(…, Multiplicity(…))`), außer bei Flächen mit Knicken entlang v, deren andere Richtung offen ist. Ausgangslage (Lauf vom 22.11.2026, `ed7844fd1`): 53 Referenzen der aufbereiteten Programme mit `Multiplicity` und 7 mit `a bound that closes over a kink`; in den Originalmodellen 704 und 84.

| Gruppe | aufbereitet | Original |
|---|---|---|
| Fläche, Knicke entlang u, u offen | 19 | 54 |
| Fläche, Knicke entlang u, u geschlossen | 15 | 24 |
| Fläche, Knicke in u und v | 9 | 7 |
| Fläche, Knicke entlang v, u geschlossen | 0 | 1 |
| Kurve (Edge) | 9 | 619 |
| geschlossen, geklemmt, Knicke innen (`a bound that closes over a kink`) | 7 | 84 |

## Prinzip

Der Kernel hält jeden NURBS als C2 (Invariante von `KnotVector`). Ein Spline einer Datei mit einem Knoten zu hoher Vielfachheit, der nach `repaired_knots` bleibt, wird deshalb als **Stücke zwischen diesen Knoten** gehalten, in jeder Richtung und bei Kurven ebenso. Die Stücke behalten die Parameter der Datei.

1. **Stücke einer Richtung.** Eine Richtung (die einzige einer Kurve, u oder v einer Fläche) mit einem solchen Knoten im Inneren ihres Bereichs k_p … k_n wird an jedem solchen Knoten geteilt; jedes Stück ist der Spline über seinem Bereich, geklemmt (`clamp_ends`). Ist die Richtung ein **Ring** (die Datei nennt sie geschlossen, und jede Linie des Splines über seinem Bereich endet, wo sie beginnt, in der ungeklemmten wie in der geklemmten Form), wird sie auch an ihrer Naht geteilt, dem Anfang ihres Bereichs: Das letzte Stück endet, wo das erste beginnt. Eine einzige Funktion (`Cut`) teilt Kurven und beide Richtungen einer Fläche.
2. **Kurven.** Eine Edge auf einer Kurve mit Knicken wird eine Edge je Stück, das sie durchläuft, mit einem neuen Vertex an jedem Knick im Inneren ihres Bereichs. Knicke außerhalb ihres Bereichs und an ihren Vertices zählen nicht.
3. **Flächen.** Eine Fläche mit Knicken wird ein Gitter von Patches. Eine Face darauf wird nacheinander je Richtung mit Knicken geteilt, jedes Mal nach derselben Regel: Die Edges ihrer Bounds bekommen Vertices, wo sie eine Knicklinie kreuzen; jede Lane gehört zum Streifen, in dem sie liegt, und liegt sie auf einer Knicklinie, zum Streifen links von ihr, auf dem die Face liegt; die Lanes eines Streifens werden über Edges entlang der Knicklinien zu Loops geschlossen. Zuerst wird die Face in Streifen zwischen den Knicklinien der ersten Richtung geteilt, dann jeder Streifen zwischen denen der zweiten. Eine Knicklinie der ersten Richtung kreuzt die der zweiten; eine Edge entlang ihr ist eine Edge auf einer Kurve mit Knicken und wird nach Regel 2 an diesen Ecken geteilt. Danach liegen die Ecken als Vertices auf den Rändern der Streifen, und die zweite Teilung findet sie wie jeden anderen Vertex auf einer Knicklinie.
4. **Reihenfolge.** Eine Knicklinie läuft entlang der anderen Richtung. Ist diese ein Ring ohne Knick, wäre die Knicklinie eine Schleife ohne Vertex; das ist abgelehnt. Hat auch sie Knicke, wird der Ring zuerst geteilt: Seine Knicklinien laufen entlang der offenen Richtung, und die Knicklinien der zweiten Teilung sind auf einen Streifen des Rings begrenzt und haben Enden. Sind beide Richtungen Ringe, ist das abgelehnt.
5. **Lage auf einem Knick.** Ein Vertex innerhalb der größten lokalen Toleranz (`MAX_LOCAL_TOL`) einer Knicklinie liegt auf ihr, und ein Schnitt innerhalb dieser Toleranz vom Fußpunkt eines Vertex auf seiner Kurve ist dieser Vertex: Der Import gibt einem Vertex der Datei, der so weit neben seinen Edges und Faces liegt, eine eigene Toleranz, und zwei Vertices, die näher beieinander liegen, begrenzten eine Edge, die kürzer ist, als eine Edge sein darf.
6. **Reichweite eines Knicks.** Eine Edge, die neben ihrer Fläche liegt (Dateien liegen dort oft weiter daneben als jede Toleranz), kreuzt einen Knick, wenn sie ihm näher kommt als der Mitte der Streifen neben ihm, also innerhalb der halben Breite des schmaleren. So zählt auch bei einem Ring aus zwei Streifen die gegenüberliegende Seite nicht als am Knick.

### Fälle

| Fall | Ergebnis | Folgt aus |
|---|---|---|
| Fläche, Knicke in einer Richtung, die andere offen | ein Streifen je Stück | 1, 3 |
| Fläche, Knicke in beiden Richtungen, beide offen | erst u, dann v | 1, 3 |
| Fläche, Knicke in beiden Richtungen, eine ein Ring | erst der Ring | 1, 3, 4 |
| Fläche, Knicke in einer Richtung, die andere ein Ring ohne Knick | abgelehnt (`Unsupported`) | 4 |
| Fläche, beide Richtungen Ringe mit Knicken | abgelehnt (`Unsupported`) | 4 |
| Ring der ungeklemmten Form, Naht zu vielfach (Hermite-Ring) | die Naht teilt | 1 |
| Ring der ungeklemmten Form, Naht glatt, Knicke innen | die Naht teilt auch, eine Edge über eine glatte Stelle | 1 |
| geklemmte Richtung, geschlossen genannt, Enden fallen zusammen | Ring, die Naht teilt | 1 |
| geklemmte Richtung, geschlossen genannt, Enden getrennt | offen | 1 |
| ungeklemmt, geschlossen genannt, Enden getrennt | offen über seinem Bereich | 1 |
| Ring mit Knick nur an der Naht, kein Knick innen | kein Schnitt: der Spline über seinem Bereich, dessen Enden sich treffen (`spline_knots`, wie bisher) | 1 |
| Edge auf einer Kurve mit Knicken | eine Edge je durchlaufenem Stück | 2 |
| Knick innerhalb der größten lokalen Toleranz vom Fußpunkt eines Vertex | kein neuer Vertex | 2, 5 |
| Edge der Datei entlang einer Knicklinie (z. B. die Naht-Edge eines geklemmten Rings) | Lane zum Streifen links von ihr | 3 |
| Edge entlang einer Knicklinie der ersten Richtung, die Knicke der zweiten kreuzt | eine Edge je Patch | 2, 3 |
| Ring aus zwei Streifen | Vertices gegenüber zählen nicht als am Knick | 6 |
| Knotenwert mehrfach in der Liste, Vielfachheiten zusammen über Grad + 1 | `Malformed` (vorher Panic in `remove_knot`) | – |

## Messung

Stichproben, Vergleich mit den Ergebnissen auf main (`kernel/library/results`, `kernel/library/original/results`):

| Stichprobe | vorher | nachher |
|---|---|---|
| aufbereitet: die 109 ReferenceFailed | 109 ReferenceFailed | 46 Correct, 7 Built, 55 ReferenceFailed, 1 Timeout |
| aufbereitet: 300 Correct, 100 Built (zufällig) | 300 Correct, 100 Built | unverändert, 0 Regressionen |
| Original: 250 ReferenceFailed mit Knick (zufällig aus 788) | 250 ReferenceFailed | 200 Correct, 22 Built, 27 ReferenceFailed, 1 Timeout |
| Original: 150 Correct (zufällig) | 150 Correct | unverändert, 0 Regressionen |

Von den 60 Referenzen der aufbereiteten Programme mit Knick lesen 51; davon sind 44 Correct und 7 Built (Volumen oder Zahl der Bodies weichen ab; bei 00748216 stimmt das gelesene Volumen der Referenz mit dem STL des Originalmodells überein, die Abweichung liegt im Bau). Es bleiben:

- `kinks of a B-spline across a closed direction` (00265262): Regel 4, abgelehnt.
- Kurven, die weiter als `MAX_LOCAL_TOL` neben ihren Faces liegen (00029066, 00037756) und Grad-2-Kurven mit einem Stück von 1 % des Bereichs vor einem Knick (00804302, 00827381, 00583654: `EdgeTooShort`, `OutOfTolerance`); der neue Vertex am Knick liegt auf der Kurve der Datei, nicht auf dem Schnitt der Knicklinie mit der anderen Face.
- Ein Patch, dessen Regularität nicht beweisbar ist (00295205, `Singular`), ein Fit, der nicht konvergiert (00499333), die Flächenempfindlichkeit (00297350), ein Timeout (00061147).

## Offene Punkte

- Der Vertex, an dem eine Edge zwischen zwei Faces eine Knicklinie kreuzt, liegt auf der Kurve der Datei. Weicht diese um mehr als `MAX_LOCAL_TOL` von der Fläche mit Knicken ab, ersetzt der Import die Kurve durch den Schnitt der Flächen, findet ihn aber nicht durch den neuen Vertex. Der Vertex gehörte auf den Schnitt der Knicklinie mit der Fläche der anderen Face (3 Teile der Stichprobe).
- Eine Knicklinie, die sich schließt (die andere Richtung ein Ring ohne Knick), bräuchte eine geschlossene Edge mit einem Vertex, der auf keiner Bound liegt; abgelehnt.
- Die 7 Built der aufbereiteten Programme sind nicht gegen ein unabhängiges Volumen der Referenz geprüft (das STL des Originalmodells weicht bei 4 von ihnen in der Geometrie ab).
