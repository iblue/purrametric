# Offset-Fläche

Dieses Dokument legt fest, wie der Kernel die Fläche im Abstand von einer anderen darstellt: das Ziel, das Prinzip, die Tabellen der Fälle, die Kosten, die Stufen und was offen ist. Die Regeln des Skins, der sie verwendet (Offset Surface, Thicken, Hollow), stehen in [surface-features.md](surface-features.md#offset-surface-und-thicken) und [hollow.md](hollow.md). Wie der Code dokumentiert wird, steht in [doku-schreiben.md](doku-schreiben.md).

## Ziel

Der Offset einer Fläche S um den Abstand d ist die Fläche O(u, v) = S(u, v) + d · n(u, v). Für Ebene, Zylinder, Kegel, Kugel und Torus ist O wieder eine Fläche derselben Art. Für jede andere Fläche (NURBS, Extrusion, Blend, Sweep, Loft, Guided Loft) war O bisher ein Fit: ein NURBS, das S + d · n innerhalb von `FIT_ACCURACY` trifft. Das ist langsam und bläht alles auf, was danach kommt (siehe [Anlass](#anlass)).

Kein Fit, keine Kontrollpunkte, keine Abweichung.

## Prinzip

**Die Offset-Fläche ist ihre Definition: Basis und Abstand. Alles, was der Kernel von einer Fläche verlangt, folgt aus O = S + d · n durch dieselbe Formel**: Werte und Ableitungen durch Differenzieren, Schranken über einem Bereich aus den Längen der Ableitungen der Basis durch die Produktregel, und was die Parameterebene betrifft (Perioden, Spans, singuläre Linien, Enden), von der Basis, weil O die Parameter von S hat.

Drei Folgen tragen den Entwurf:

1. **O hat die Normale von S.** Wo O regulär ist, gilt O_u × O_v = (1 − d·κ₁)(1 − d·κ₂) · S_u × S_v mit den Hauptkrümmungen κ₁, κ₂ von S (positiv, wo S sich zu seiner Normalen hin krümmt). Die Normale, der Kegel der Normalen über einem Bereich und die Krümmungslinien sind die der Basis; die Hauptkrümmungen von O sind κᵢ / (1 − d·κᵢ).
2. **O braucht eine Ableitung mehr, als sie liefert.** n enthält die ersten Ableitungen von S, also enthält die k-te Ableitung von O die (k + 1)-te von S. Der Vertrag jeder Fläche sind Ableitungen bis zur Ordnung 3 (`MAX_DERIVATIVE_ORDER`); die Basis muss also an einem Punkt die vierten Ableitungen liefern. Das ist dieselbe Lage wie beim Sweep, dessen Rahmen die Tangente des Spines enthält und der dafür `Curve::fourth_derivative` nimmt.
3. **O endet, wo d ein Krümmungszentrum erreicht.** Bei 1 − d·κᵢ = 0 laufen die Punkte von O zusammen, dahinter ist O umgestülpt. Wie bei jedem Typ, der falten kann (Blend, Sweep, Loft), ist die Regularität über dem verwendeten Bereich eine Vorbedingung, die der Erzeuger herstellt, keine Eigenschaft des Typs.

### Welche Fläche welchen Offset bekommt

Eine Regel, eine Stelle (`GeometricAlgorithmsSurface::offset` in `pm-geometric-algorithms`):

| Fläche | Offset | ein Punkt bei (u, v) liegt bei | Abweichung |
|---|---|---|---|
| jede, Abstand 0 | die Fläche selbst | (u, v) | 0 |
| Plane | die Ebene, entlang ihrer Normalen verschoben | (u, v) | 0 |
| Cylinder, Sphere | dieselbe Art um dieselbe Achse bzw. denselben Mittelpunkt, Radius r + σ·d | (u, v) | 0 |
| Torus | derselbe mit dem kleinen Radius r + σ·d | (u, v) | 0 |
| Cone | der Kegel derselben Achse und desselben halben Winkels α, Radius R + σ·d / cos α | (u, v − σ·d·tan α) | 0 |
| Offset-Fläche über B mit Abstand e | der Offset von B um e + d (nach dieser Tabelle; bei e + d = 0 also B selbst) | (u, v) | 0 |
| jede andere, die vierte Ableitungen hat | die Offset-Fläche über ihr | (u, v) | 0 |
| Rundung: eine Blend-Fläche mit einem Kreis von einem Radius r zwischen zwei Flächen, die an keinem Ende ausläuft | die Rundung vom Radius r ± d zwischen den Offsets ihrer Stützflächen, entlang derselben Edge, gestartet am Querschnitt bei t0 mit den Kontaktpunkten der Basis | (u, v) | gemessen gegen die Punkte der Basis, versetzt entlang des Radius ihres exakten Querschnitts; innerhalb der linearen Auflösung, sonst scheitert der Offset (`NotConverged`) |
| jede andere | Fit von S + d·n über dem Bereich (`NurbsSurface::fit`) | (u, v) | die gemessene des Fits |

Der Fit ist der allgemeine Fall, den jede Fläche hat; alle Zeilen darüber sind exakt und Optimierungen von ihm, gegen ihn getestet. Welche Zeile gilt, folgt aus der Art der Fläche allein: Hinter keiner Zeile steht eine zweite. Eine Rundung, deren neue Rundung sich nicht bauen lässt (eine Stützfläche hat keinen Offset, zwischen den Offsets gibt es nicht überall einen Querschnitt) oder nicht auf den versetzten Punkten liegt, hat keinen Offset; der Fit springt nicht ein.

**Die Normale einer Rundung.** Die Daten einer Blend-Fläche sind ein Fit ihrer Hüllfläche innerhalb `FIT_ACCURACY`. Der Fit bindet die Punkte, nicht die Ableitungen: Seine Normale weicht um die Steigung des Fehlers vom Radius des Querschnitts ab (gemessen an Bug-Report 2026-11-26-193930: bis 6,6·10⁻⁷ rad), und über einen Abstand von vielen Radien verschiebt das einen Punkt um mehr, als zwei Fits voneinander abweichen (dort 22 mm · 6,6·10⁻⁷ = 1,45·10⁻⁵ mm). Die Normale der Rundung ist deshalb die ihrer Hüllfläche, der Radius des exakten Querschnitts (`section_at`): An ihr entlang werden die Punkte der Basis versetzt, gegen die die neue Rundung gemessen wird. Nach dem Umbau trifft die letzte Zeile nur noch Flächen, deren Definition auf einer Kurve auf einer Offset-Fläche ruht (siehe [Vierte Ableitungen](#vierte-ableitungen)).

Eine Offset-Fläche über einer analytischen Fläche oder über einer Offset-Fläche gibt es nie: Die Tabelle faltet beides. Das ist eine Invariante des Typs.

### Der Vertrag der Fläche, Methode für Methode

O über der Basis S mit Abstand d (`SurfaceEval` und die Methoden von `Surface`):

| Methode | Offset-Fläche | woher |
|---|---|---|
| `eval`, `normal` | S + d·n; n | Basis |
| `derivatives` bis 3 | durch Differenzieren von S + d·N/\|N\| mit N = S_u × S_v | Basis bis 3 und `fourth_derivatives` |
| `fourth_derivatives` | keine (bräuchte die fünften der Basis) | – |
| `periods`, `spans`, `span_widths`, `singularities`, `parameters_are_lengths`, `defined_region`, `held_at_ends` | die der Basis | Basis |
| `poles` | keine: An einem Pol der Basis endet O (siehe `domain`) | – |
| `domain` | die der Basis, an einem Pol der Basis mit `DomainLimit::Pole` beendet | Basis |
| `normal_cone` | der der Basis | Basis |
| `bounding_box`, `extent_along` | die der Basis, je Richtung erweitert um d mal den Bereich dieser Koordinate über dem Kegel der Normalen | Basis |
| `derivative_bounds`, `higher_derivative_bounds` (dritte; vierte ∞) | aus Längen, die keine Wahl der Achsen lockert: N = S_u × S_v und g = \|N\| mit der Produktregel, n aus N = g·n; die ersten und zweiten Ableitungen von g, n und O aus der Mitte des Bereichs über die Schranken der nächsten Ordnung, wo das kleiner ist; über den Vierteln, wo \|N\| nicht innerhalb eines Faktors 2 feststeht | `higher_derivative_bounds` der Basis; leer, wo sie keine hat |
| `derivative_enclosures`, `exact_piece` | keine | – |
| `approximate` | Taylor-Patch vom Grad 2 mit dem Rest dritter Ordnung (`taylor_patch`) | wie jeder prozedurale Typ ohne vierte Schranke |
| `has_taylor_patches`, `has_principal_parameter_lines` | wie die Basis | Basis |
| `parameter_line` | die Kurve der Linie auf O (`Curve::Surface`) | wie der Sweep abseits seiner geschlossenen Formen |
| `similar` | die Offset-Fläche über dem Bild der Basis, Abstand mal Längenfaktor, bei einer Spiegelung mit umgekehrtem Vorzeichen (die Normale bleibt S_u × S_v des Bildes) | Basis |
| `is_analytic`, `implicit`, `uv_of` | nein | – |
| `is_procedural`, `can_fold` | ja | Folge 3 |

Die Einschlüsse konvergieren mit dem Bereich: Der Kasten von O ist der von S plus d mal dem Kasten des Kegels, und der Kegel wird mit dem Bereich eng. Ein Kasten, der pauschal um \|d\| wächst, würde die Unterteilung des Schnitts nie unter 2·\|d\| bringen.

### Regularität

Der Erzeuger (`offset` mit Fläche, Abstand und Bereich) gibt die Offset-Fläche nur, wo sie über dem ganzen Bereich regulär ist:

| Prüfung | Fehler |
|---|---|
| Die Basis ist über dem Bereich definiert und regulär, ohne Pol | `SurfaceEnds` mit dem Grund der Basis |
| An der Mitte des Bereichs sind beide Faktoren 1 − d·κᵢ positiv, und was vom Krümmungsradius bleibt, ist an der linearen Auflösung eine Fläche: länger als die kleinste Größe eines Features, 10 Auflösungen, um mehr als eine Auflösung (`Principal::radius_clears`, seit dem 26.11.2026; vorher eine Auflösung) | `Focal` |
| Über dem ganzen Bereich ist (1 − d·κ₁)(1 − d·κ₂) > 0, bewiesen aus denselben Schranken: \|S_u × S_v\| und (O_u × O_v)·n sind in der Mitte positiv und bleiben es bis zum Rand, weil ihre Steigungen mal der Reichweite weniger wegnehmen (die Steigung des Zweiten enthält n_u nicht, weil n_u senkrecht auf n steht: höchstens \|O_uu\|·\|O_v\| + \|O_u\|·\|O_uv\| in u). Wo das nicht reicht, wird in der Richtung halbiert, die von der ersten unbewiesenen der beiden Aussagen mehr wegnimmt | `Focal`, wo zwölf Halbierungen nicht reichen oder ein Punkt mit einem Faktor ≤ 0 gefunden ist |

Aus dem Zweiten und dem Dritten folgt, dass beide Faktoren überall im Bereich positiv sind: Sie sind stetig, ihr Produkt verschwindet nirgends, also wechselt keiner das Vorzeichen. Das ersetzt die Stichprobe des Fits (die Hauptradien an den Stellen, an denen der Fit einen Punkt nimmt) durch einen Beweis über dem Bereich. Der Fit behält seine Stichprobe.

### Vierte Ableitungen

`SurfaceEval::fourth_derivatives(u, v)` gibt die fünf partiellen Ableitungen vierter Ordnung an einem Punkt, oder nichts, wo der Typ sie nicht in geschlossener Form hat. Sie ist das Gegenstück zu `Curve::fourth_derivative` und hat genau einen Abnehmer: die dritte Ableitung einer Offset-Fläche.

| Typ | vierte Ableitungen | woher |
|---|---|---|
| Extrusion | ∂u⁴ S = P⁗(u), die übrigen 0 | `Curve::fourth_derivative` des Profils |
| Sweep | R⁽ʲ⁾ q⁽ⁱ⁾ + δᵢ₀ P⁽ʲ⁾ mit der Winkelgeschwindigkeit ω des Rahmens bis ω‴ | vierte Ableitung des Profils, fünfte des Spines |
| NURBS | aus dem Bézier-Stück, das (u, v) hält; rational mit der Quotientenregel | wie `Nurbs::fourth_derivative_at` |
| Loft | die Gewichte in v und die Schnitte in u je bis zur vierten Ordnung | vierte Ableitung der Schnittkurven |
| Guided Loft | der Loft und die Bewegung auf die Guides auf Jets der Ordnung 4 | vierte Ableitung der Guides |
| Blend | die Daten des Bands bis zur vierten Ordnung | die Stücke des Fits |
| Plane, Cylinder, Cone, Sphere, Torus | geschlossene Formen | nur für Kurven auf ihnen (unten) |
| Offset | keine | bräuchte die fünften |

Eine Fläche, die auf einer Kurve ruht, hat vierte Ableitungen nur, wo die Kurve eine vierte Ableitung hat. Eine Kurve auf einer Fläche (`Curve::Surface`) hat sie, wo ihre Fläche vierte Ableitungen und ihre Kurve in der Parameterebene eine vierte Ableitung hat; auf einer Offset-Fläche also nie. Deshalb bleibt für den Turm „Offset einer Fläche, die auf einer Kurve auf einer Offset-Fläche ruht“ der Fit: der allgemeine Fall der Tabelle oben. Der Turm entsteht nur, wenn eine Kante einer Wand (einer Offset-Face) als Profil, Spine, Schnitt oder Guide einer neuen Fläche dient und diese wieder versetzt wird.

### Knicke

Wo die Basis nur C1 ist (an der Linie, an der ein Loft in seinen geraden Strahl übergeht, an der Fuge zweier Abschnitte eines Lofts), springt ihre Krümmung und mit ihr die ersten Ableitungen des Offsets: O ist dort nur G1, ein Knick in den Parametern, keiner im Raum (`singularities` meldet die Linie als Gelenk der Ordnung 1). Fläche und Normale sind stetig, die Geschwindigkeit S_u und mit ihr jede Größe aus ersten Ableitungen springt.

Ob eine Linie ein Knick ist, folgt aus der Ordnung, die die Basis für sie meldet. Der Loft meldet je Schnitt die Gelenke mit ihrer genauen Ordnung: die der Kurve (`Curve::joints`, Linie, Kreis und Ellipse keine), die Enden einer kubischen Abbildung mit C2 (ihre Verlängerung schließt dort C2 an) und die Enden eines geraden Strahls mit C1. Am Ende eines natürlich verlängerten Lofts liegt also kein Knick seines Offsets. Vorher meldete er jede Grenze der Spannen pauschal als C1-Gelenk; an Stellen ohne Sprung rechneten Schnitte (Richtungen einer Kreuzung je Seite) dann mit Rauschen statt mit einer Größe (Library 00475432, Boolean NotConverged).

**Prinzip.** *Was im Raum glatt über einen Knick läuft, läuft in den Parametern geknickt: Jeder Algorithmus, der dort erste Ableitungen voraussetzt, teilt an der Linie und rechnet auf jeder Seite mit deren eigenen Ableitungen. Die Linien eines Bereichs liefert eine Stelle (`Surface::joints_in`, auch die am Rand des Bereichs), die Seiten einer Linie eine zweite (`Singularity::sides`).*

| Wo | was an einem Knick geschieht |
|---|---|
| Geodäte und Pfad (`Surface::path`) | kein Schritt läuft über die Linie: einer endet an ihr, alle seine Stufen auf seiner Seite ausgewertet; der nächste beginnt dahinter mit der Rate derselben Richtung im Raum. Ein Pfad, der auf der Linie beginnt, beginnt auf der Seite, in die er läuft |
| Fit einer Kurve im Parameterraum (`Surface::fit_pcurve`) | ein Bruch dort, wo die Kurve die Linie kreuzt, und je einer `FIT_ACCURACY` davor und dahinter |
| Offset einer Kurve auf der Fläche (`Offsets`) | Tangente, Geschwindigkeit und Krümmung aus der Kurve im Raum, wo sie bekannt ist (`offsets_along`, die Lane einer Edge) |
| Fläche und Masse (Seiten der Triangulierung) | eine Spalte zwischen Sehne und Kurve wird in Zellen zwischen den Linien integriert, die Summe der Zellen auf einmal; die Sehne bricht, wo sie eine Linie kreuzt |
| Kreuzung zweier Zweige auf einer Linie (Schnitt) | die Richtungen je Paar von Seiten, und zwei Knoten der Kurve davor und dahinter (siehe [hollow.md](hollow.md#edges-mit-einem-tangentialen-ende)) |

Anlass: Bug-Report 2026-11-25-181832. Die Geodäten, die die Wände zum Extend verschieben, liefen ohne die Regel über den Knick mit der Rate der anderen Seite weiter, und ihre Enden rauschten um 10⁻⁴; der Fit der verschobenen Kante erreichte seine Genauigkeit nicht (`NotConverged`), danach die Messung der Fläche.

## Kosten

Für eine realistische World: ein Körper mit 20 Faces auf prozeduralen Flächen, jede 100 mm lang.

| | Fit (bisher) | Offset-Fläche |
|---|---|---|
| Erzeugen | 10⁵ Auswertungen der Basis je Fläche (zweite Ableitungen) und die Normalgleichungen des Fits, Sekunden | der Beweis der Regularität: Schranken über einigen Zellen, unter 1 ms |
| Speicher | 10³ bis 10⁵ Kontrollpunkte je Fläche (24 Byte je Punkt) | 24 Byte: ein `Arc` auf Basis und Abstand |
| Auswertung | eine NURBS-Auswertung | eine Auswertung der Basis eine Ordnung höher und O(1) Arithmetik |
| Einschlüsse je Bereich | ein Durchlauf über alle Bézier-Stücke im Bereich (bei Hunderten Spans je Richtung Millisekunden) | die Schranken der Basis und rund 800 Operationen (Mikrosekunden) |
| Schnittkurven | ein Knoten an jeder Knotenlinie beider Fits: über 1000 Punkte je Kante | so viele Stücke, wie die Kurve selbst braucht |
| Abweichung | bis `FIT_ACCURACY` je Fläche, geht in die Toleranz der Kanten | 0 |

## Stufen

1. **Der Typ.** `OffsetSurface` in `pm-geometry`, die Variante `Surface::Offset`, jede Stelle des Kernels, die über die Arten der Flächen unterscheidet. Die Arithmetik für n und seine Ableitungen in zwei Variablen steht einmal, über Zahlen und über Bereichen (wie die Jets in einer Variablen). `fourth_derivatives` für Sweep und Extrusion.
2. **Die Regel.** `offset` gibt die Offset-Fläche nach der Tabelle; der Skin nimmt sie unverändert (Verschiebung 0, Abweichung 0). Die analytischen Formen und die Offset-Fläche sind gegen den Fit getestet. Die Part-Tests mit versetzten Freiformflächen werden neu freigegeben, nachdem Volumen und Fläche gegen die alten Werte innerhalb der Abweichung des Fits geprüft sind.
3. **Vierte Ableitungen der übrigen Typen:** NURBS, Loft, Guided Loft, Blend; danach die analytischen Typen und `Curve::Surface`. Jeder Typ, der sie bekommt, wechselt damit von der letzten Zeile der Tabelle in die vorletzte.
4. **STEP.** Die Offset-Fläche wird als `OFFSET_SURFACE` über ihrer Basis geschrieben, wo die Basis exakt geschrieben wird (NURBS, Extrusion), und gelesen; sonst wie jeder prozedurale Typ als Fit.

## Offen

1. **Die Offset-Fläche gegen ihre Basis.** Lokal schneidet eine Fläche ihren Offset nie. Der Schnitt weiß das nicht und beweist es durch Unterteilung, bis die Kästen sich trennen. Die Beziehung gehört an die Fläche (`Surface::constructed_contacts` des SSI-Plans, Abschnitt 8.7), sobald sie dort gebaut ist.
2. **Vierte Schranke und Einschlüsse der Offset-Fläche.** Sie bräuchten die der Basis bis zur fünften Ordnung. Ohne sie nimmt der Schnitt Taylor-Patches vom Grad 2 (der Rest fällt mit der dritten statt der vierten Potenz des Bereichs), und der Beweis eines Kurvenstücks auf einer Offset-Fläche hat nur die Schranken der Längen. Zu messen an den Zählern der Unterteilung, bevor es gebaut wird.
3. **Blend-Fläche als Basis einer Offset-Fläche.** Versucht am 26.11.: Die Blend-Fläche hat die vierten Ableitungen aus den quintischen Stücken ihres Fits; mit ihnen trüge sie eine Offset-Fläche. Der Boolean B − O des Hollows von Library 00463446 konvergierte damit aber nicht mehr; über die Knoten des Fits hinweg hat die vierte Ableitung keine Schranke, die Unterteilung teilt dort. Nicht übernommen; die Rundung mit einem Radius hat seitdem ihre geschlossene Form (Tabelle oben), für die übrigen Blend-Flächen bleibt der Fit. Die NURBS-Fläche trägt seit dem 26.11. eine Offset-Fläche: Ihre vierten Ableitungen kommen aus dem Bézier-Stück, das den Punkt hält (`Patch::fourth_derivatives_at`), ihre Schranken gelten je Paar von Knotenintervallen, und über einen Knoten hinweg hat der Offset ein Gelenk eine Ordnung unter dem der Fläche. In der Library scheitert damit ein Teil, das vorher am Fit scheiterte, am Boolean (00474220, `IntersectionFailed.NotConverged`): derselbe Mangel wie beim Blend, der Schnitt trägt nicht über jedes Gelenk des Offsets.
4. **Offset einer Blend-Fläche mit veränderlichem Radius, einer Fase oder einer Stütze, die eine Kurve ist.** Gebaut ist die Rundung mit einem Radius zwischen zwei Flächen (Tabelle oben, `offset_round`): Ihre Kugeln behalten ihre Mittelpunkte, der Radius ändert sich um den Abstand, und die Stützflächen werden um ebenso viel versetzt. Sie berührt die Offsets ihrer Stützflächen so genau wie die Basis ihre Stützflächen; gegen die versetzten Punkte der Basis liegt sie um das daneben, was die Fits beider Rundungen abweichen (Library 00463446: höchstens 3,2·10⁻⁶ mm, im Median 4·10⁻¹⁰). Für die übrigen Blend-Flächen bleibt der Fit: Bei veränderlichem Radius liegt der Kreis nicht im Großkreis der Kugel, und der Offset ist die Hülle der Kugeln vom Radius r(u) ± d, deren Kreis sich verschiebt. Auch die Rundung, die an einem Ende ausläuft (`BlendStart::RunOuts`), wird gefittet: Ihre neue Rundung müsste innerhalb ihres Bereichs mit vollem Radius starten, die Edge liegt aber nicht auf den versetzten Stützflächen, und einen solchen Start hat die Blend-Fläche nicht (Reports 201929 und 204152; der Hollow von 201929 braucht 0,26 s). Ein solcher Fit kostet bei großen Faces Sekunden (Report 193930: 7 s für 334 Spans); der Start „Querschnitt im Inneren“ ist der nächste Schritt, wenn ein Teil das braucht.

## Anlass

Bug-Reports 2026-11-24-204146 und -204319: ein regelmäßiges Sechseck (Umkreis 4,79 mm), mit 71° Twist entlang eines Splines durch drei Punkte gesweept (Länge etwa 95 mm), Hollow 1,5 mm nach innen, beide Endflächen offen. Gemessen auf main (Release, nativ, ein Thread): Hollow 14 bis 20 s; im Browser 33 s.

| Wo die Zeit bleibt | Anteil |
|---|---|
| Fit der sechs Offsets (`fitted_offset`), davon gut die Hälfte Auswertungen des Sweeps | etwa 25 % |
| Bézier-Stücke und Schranken der gefitteten NURBS in Schnitt und Boolean (`interval_patch`, `higher_derivative_bounds`, `KnotVector::basis`, Kopien) | etwa 60 % |
| Bogenlänge des Spines je Auswertung des Sweeps (1,5 Mio. Intervalle der Quadratur) | 17 % (in beiden enthalten) |

Zähler des Hollow: 774.175 Auswertungen von Flächen, 1.936.339 von Kurven, 85 Schnitte zweier Flächen (zusammen 8,4 s: NURBS × NURBS bis 860 ms je Aufruf, Sweep × NURBS um 150 ms, Ebene × NURBS um 150 ms), 198 Schnitte von Kurve und Fläche. Die Kanten zwischen den Wänden tragen über 1000 Punkte, weil die Schnittkurve an jeder Knotenlinie beider Fits einen Knoten bekommt. Ein C2-Fit dritten Grades auf 10⁻⁶ mm braucht über 95 mm verdrehter Fläche Hunderte Spans; alles danach skaliert mit ihnen.

## Stand

Abgenommen am 25.11.2026. Gebaut sind die Stufen 1 und 2 und von Stufe 3 der Loft und die NURBS-Fläche ohne Pol (26.11.: Hollow von Library 00592132 8,6 → 1,4 s; 00270055 und 00038267, deren Fit die Genauigkeit nicht erreichte, bauen korrekt; die 445 Teile mit `shell(` 272 statt 270 korrekt). Die Zeiten stehen in [hollow.md](hollow.md#messung-teil-204146).

## Entscheidungen

- **Eigener Typ statt besserem Fit.** Ein Fit höheren Grades oder mit weniger Knoten bliebe eine zweite Darstellung derselben Fläche mit einer Abweichung, die in jede Kante eingeht. Die Offset-Fläche ist exakt und ihre Kosten hängen nicht von einer Genauigkeit ab.
- **Vertrag bis zur dritten Ableitung auch für die Offset-Fläche.** Eine Verrundung auf einer Wand eines Hollow braucht die dritten Ableitungen ihrer Stützfläche (`SupportPoint::bent`); ein Typ, der nur zwei liefert, bräuchte an jedem solchen Abnehmer eine Fallunterscheidung.
- **Der Fit bleibt der allgemeine Fall.** Er ist die Referenz, gegen die jede exakte Zeile getestet ist, und trägt den Turm über Kurven auf Offset-Flächen.
- **Kein Fit hinter der Rundung** (26.11.2026, Bug-Report 193930 „Shell 1 is too slow“). Bis dahin wurde die neue Rundung gegen S + d·n mit der Normalen des Fits gemessen und bei mehr als der linearen Auflösung durch den Fit ersetzt. Bei einer Wandstärke von 22 mm lag die Rundung vom Radius 28 zwischen einer Ebene und einem Torus so um 1,45·10⁻⁵ mm „daneben“, obwohl ihre exakten Querschnitte die der Basis sind (Mittelpunkte auf 2·10⁻⁹, Richtungen auf 4·10⁻¹¹): Gemessen wurde das Rauschen der Normalen, und der Hollow fittete 7 s lang. Jetzt wird entlang des Radius des exakten Querschnitts versetzt (Abweichung dort 9,9·10⁻⁷ mm, die zwei Fits; über alle Part-Tests 7,9·10⁻⁷ bis 9,9·10⁻⁷), und eine Rundung, die die Prüfung nicht besteht, scheitert. Hollow des Reports 7,17 s → 0,06 s; die 197 Teile mit `shell(` unter 5.000 der Library liefern dieselben Ergebnisse.
- **Die Rundung wird neu gebaut, nicht skaliert und nicht als Offset-Fläche über dem Fit getragen** (26.11.2026). Die Offset-Fläche über der Blend-Fläche war versucht (offener Punkt 3) und scheiterte an den Knoten des Fits. Die Rundung zwischen den versetzten Stützflächen ist eine gewöhnliche Blend-Fläche mit ihrer eigenen Definition: Alles, was der Kernel von Blend-Flächen weiß (Querschnitte, Kontaktkurven, der Weg „Sections“ des Schnitts), gilt für sie unverändert, weil sie ihre Stützflächen wirklich berührt. Gemessen: Hollow von Library 00463446 18,1 s → 0,75 s (zwei Fits von je 3 s und die Schnitte mit den gefitteten Flächen entfallen), Thicken von Report 173931 4,0 → 1,5 s; die 445 Teile der Library mit `shell(` zusammen 389 → 305 s bei denselben Ergebnissen.
