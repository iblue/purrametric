# Loft: was an den Enden liegt

Teil des Ziels [library-goal.md](library-goal.md). Erste Gründe im aufgezeichneten Lauf (`162733320`): `loft point section` 23, `loft startCondition` 16, `loft endCondition` 3, `loft addSections` 4, `MID_CAP_EDGE` von `opLoft` 11. Gebaut sind der Punkt als Abschnitt und die Kanten der Kappen; die Bedingungen an den Enden und `addSections` sind unten beschrieben und offen.

## Ziel

Der Loft des Kernels baut, was der Loft von CADFS an seinen Enden baut: einen Abschnitt, der ein Punkt ist (die Spitze eines Kegels oder einer Pyramide), und später die Bedingungen der Ableitung quer zu den Abschnitten am ersten und letzten Abschnitt. Jedes davon ist ein Parameter des Features mit Protokoll, Datei und UI; der Translator übersetzt nur.

## Prinzip: ein Punkt ist ein Abschnitt, dessen Kurve auf einen Punkt geschrumpft ist

Alles, was für Abschnitte gilt, gilt für den Punkt weiter, mit der Kurve Pⱼ(u) = A für jedes u:

- **Fläche:** S(u, v) = Σⱼ Lⱼ(v) · Pⱼ(u) bleibt dieselbe Interpolation; der Punkt trägt mit seinem Gewicht bei wie jeder Abschnitt. Zwischen zwei Abschnitten ist sie wie jeder Loft linear in v, also ein Kegel über dem Stück des anderen Abschnitts mit der Spitze A (über einer Strecke ein ebenes Dreieck, über einem Kreis um eine Achse durch A ein Kreiskegel).
- **Pol:** Am Knoten v_A des Punktes ist S_u = 0: die u-Linie dort ist ein Pol, wie die Spitze eines Kegels. Die Fläche endet dort (ihre Domain), ihre Normale dort ist der Grenzwert entlang der v-Linie in den Pol (S_uv × S_v, mit dem Vorzeichen der Seite). Die Gewichte der übrigen Abschnitte verschwinden an v_A, also ist S_u = Π_A (v − v_A) · R(u, v) mit R = Σⱼ Mⱼ(v) · Pⱼ′(u) und den dividierten Gewichten Mⱼ = Lⱼ / Π_A (v − v_A); die Normalen liegen im Kegel von ±R × S_v, und Mⱼ liegt über einem Bereich im Schnitt zweier Einschlüsse: dem Quotienten der Bereiche (fern vom Pol) und dem Mittelwert Lⱼ⁽ᵐ⁾(ξ)/m! über der Hülle des Bereichs und der Pole (m Punkte; nah am Pol). So prüft der Loft die Regularität seiner Seitenflächen bis an die Spitze, ohne einen Streifen auszunehmen.
- **Zuordnung:** Ein Punkt hat eine Schleife ohne Fläche; jedes Stück des Abschnitts daneben läuft in ihn. Er wird nicht gesplittet, hat keine Ecke, an der die Zuordnung beginnt, und braucht keine. Seine Lage zählt für den Verlauf (die Richtung des Lofts am Abschnitt daneben läuft vom Schwerpunkt zum Punkt) und für die Knoten (die Sehne vom Schwerpunkt des Nachbarn zum Punkt), wie der Schwerpunkt eines Abschnitts.
- **Topologie:** Die Seitenkanten aller Stücke enden in einem Vertex, der Spitze; am Ende des Punktes gibt es keine Kopie des Abschnitts und keine Kappe (ihre Fläche ist null). Eine Seitenfläche hat dort keine Kante, ihr Loop schließt an der Spitze ([`SideLoops::Apex`] des Produkts, wie der Seitenfläche einer geneigten Extrusion bis zur Spitze); ein Ring (ein Kreis gegen den Punkt) hat nur die Kopie seines Abschnitts und keine Seitenkante, also auch keinen Vertex an der Spitze: Seine Fläche schließt dort im Pol, wie ein Kegel aus einer Rotation. Zwischen zwei Punkten hat eine Seitenfläche nur ihre zwei Seitenkanten, ein Ring keinen Loop.
- **Orientierung:** Die Regeln des Produkts lesen die Richtung des Abschnitts und S_v an einem Abschnitt, der eine Kurve hat. Der Bezugsabschnitt ist der erste Abschnitt, der kein Punkt ist; an ihm gelten dieselben Regeln wie bisher am ersten.

## Fälle

| Fall | Ergebnis | Folgt aus |
|---|---|---|
| Region → Punkt, zwei Abschnitte | Kegel bzw. Pyramide; eine Kappe, eine Spitze | Fläche linear in v, Pol am Punkt |
| Punkt → Region | dasselbe, die Kappe am Ende | symmetrisch, Bezugsabschnitt ist die Region |
| Punkt → Region → … → Region | glatter Übergang, Spitze am Anfang | Interpolation in v unverändert |
| Punkt → Region(en) → Punkt | Spindel, zwei Spitzen, keine Kappe | zwei Pole; dividiertes Gewicht mit m = 2 |
| Strecke + Punkt (zwei Abschnitte) | ebenes Dreieck | als Punktmenge die Ebene, gefaltet wie zwei Strecken in einer Ebene |
| Kreis + Punkt auf seiner Achse (zwei Abschnitte) | Kreiskegel | als Punktmenge die Rotation der Strecke vom Kreis zur Spitze, gefaltet wie zwei Kreise um eine Achse |
| Kreis + Punkt neben der Achse, Ellipse, Spline | schiefer Kegel als Loft-Fläche mit Pol | kein analytischer Fall |
| Region mit Löchern neben einem Punkt | Fehler `HolesToPoint` | ein Punkt hat eine Schleife; Löcher schlössen sich in derselben Spitze, nicht manifold |
| Punkt in der Ebene des Abschnitts daneben | Fehler `PointTooNear` | wie `TooShort` zwischen zwei Abschnitten |
| Punkt zwischen zwei Abschnitten | nicht vorgesehen (CADFS lässt Punkte nur am Anfang und Ende zu) | Pol im Inneren: der Körper hinge an einem Punkt |
| Punkt mit Führungskurven | Fehler des Parameters `PointWithGuides` (offen) | die Führung müsste in der Spitze enden; das geführte Flächenmodell kennt keinen Pol |
| Punkt bei offenen Konturen (Fläche aus Kurven) | Fehler des Parameters `PointBesideOpenSections` (offen) | ein Fächer von Dreiecken; nicht in der Bibliothek |
| Verbindungen (`connections`) | jede Verbindung hat einen Punkt je Abschnitt mit Kurve; am Punkt ist sie der Punkt | der Punkt hat nur einen Ort |

Der Punkt ist ein `PointChoice`: der Ursprung, ein Vertex eines Bodies oder ein Punkt eines Sketches (z. B. der Mittelpunkt eines Kreises oder das Ende einer Linie). CADFS nennt ihn in `sheetProfilesArray` als ersten oder letzten Eintrag mit einer Query auf einen `VERTEX`.

## Bedingungen an den Enden (offen)

`startCondition`/`endCondition` mit `startMagnitude`/`endMagnitude`: `NORMAL_TO_PROFILE` (16 + 10 Programme), `TANGENT_TO_PROFILE` (4 + 6), `MATCH_CURVATURE` (1). Etwa zehn der 19 Teile haben nur `NORMAL_TO_PROFILE`.

Beobachtet an 00780250 (Kreis r = 8,75 auf Top, Rechteck 20 × 3 auf 20 mm Höhe, `endCondition` `NORMAL_TO_PROFILE`, `endMagnitude` 1): Die Seitenflächen der Referenz sind kubisch in v mit einem Bézier-Segment (Knoten (0, 1)). Am Rechteck liegt der vorletzte Kontrollpunkt genau in Richtung der Normalen unter dem letzten, im Abstand 20/3 mm: S_t = 3 · (P₃ − P₂) = 20 mm · n, also die Magnitude 1 mal der Abstand der Abschnitte (hier zugleich die Sehne zwischen den Schwerpunkten). Am Kreis ohne Bedingung liegt P₁ in der Mitte von P₀ und P₂: S_tt = 0, das natürliche Ende. Das passt zum Prinzip der Interpolation des Kernels: Mit v als Sehnenlänge ist die Bedingung S_v = m · n (n die Normale der Ebene des Abschnitts in Richtung des Lofts), ein Ende ohne Bedingung bleibt natürlich (Lⱼ″ = 0), und die Gewichte werden auch zwischen zwei Abschnitten kubisch. Ob die Länge die Sehne zwischen den Schwerpunkten oder der Abstand der Ebenen ist, entscheidet erst ein Teil, dessen Schwerpunkte seitlich versetzt sind.

Was der Bau kostet: `LoftBlend` mit eingespannten Enden (eine Zeile der ersten statt der zweiten Ableitung im Gleichungssystem) und je Bedingung eine Gewichtsfunktion H mit H(vⱼ) = 0, H′ = 1 am Ende; die Fläche bekommt den Term H(v) · T(u), den jede Einschließung (Box, Ableitungen, Normalenkegel, höhere Schranken) und die geführte Fläche mitführen muss. `TANGENT_TO_PROFILE` braucht zusätzlich die Faces neben einem Abschnitt, der eine Face des Modells ist (T(u) tangential an sie), `MATCH_CURVATURE` die zweite Ableitung.

## Kanten der Kappen (`MID_CAP_EDGE`), Abschnitte im Inneren

`MID_CAP_EDGE` von `opLoft` (11) nennt die Kante eines Abschnitts auf einer Seitenfläche: `capPos` ist der Index des Abschnitts unter denen des Programms (0, 1, 2, 3 kommen vor), die Original-Set-Daten nennen die Seitenfläche wie bei `SWEPT_FACE` (die Entities je Abschnitt, oder die Entity und ihre Nachbarn im Loop). In allen elf Teilen ist es der erste oder der letzte Abschnitt, also die Kante zwischen der Seitenfläche und der Kappe dort: `Start` für den ersten, `End` für den letzten. So übersetzt der Translator die Query (`Builder::loft_cap_edge` in `kernel/crates/testing/src/translator.rs`); ein Abschnitt dazwischen ist nicht unterstützt, denn die Seitenflächen des Kernels laufen dort ohne Kante weiter, ein Ende in einem Punkt hat keine Kappe.

`addSections` mit `spine` und `sectionCount` (4) sind Zwischenabschnitte entlang einer Spine, kein Loft durch mehr als zwei Abschnitte; offen.

## Messung

Lauf auf dem Branch (`162733320` und diese Änderung) über die 23 Teile mit `loft point section`: 20 korrekt. Übrig: 00183899 (`a true dependency on makeQuery INTERSECT`), 00421556 (`vertex query makeQuery INTERSECT`), 00500604 (Referenz nicht lesbar, `Nurbs … Singular`). Die einzige Kappe eines Lofts mit Punkt nennt CADFS immer `isStart: true`, auch wenn der Punkt der erste Abschnitt ist (00306695); der Translator liest die Kappe am Sketch ihres Abschnitts. `MID_CAP_EDGE` von `opLoft`: 5 von 11 korrekt; übrig 00014088 (`Fillet 5` `TooBig`), 00170898 (`Fillet 2` `Overflow`), 00032003 und 00826610 (`MERGE`), 00327696 (`loft startCondition`), 00728372 (`SWEPT_EDGE`). Keine Regression: 76 von 76 korrekten Teilen mit Loft, 300 von 300 einer Stichprobe korrekter Teile, 160 von 160 einer Stichprobe des Originallaufs (60 mit Loft).
