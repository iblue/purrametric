# Ziel: 9000 korrekte Teile in CADFS 10000

## Ziel

Der Lauf der Library über 10.000 Teile der aufbereiteten Programme (`cargo run --release -p pm-testing -- library run --data <daten> --limit 10000`, Bericht `kernel/library/report.md`) baut mindestens 9000 Teile korrekt. Stand beim Start (22. November 2026, `5997914a`): 6242 korrekt, 3335 Unsupported, 194 FeatureFailed, 136 Built, 59 TranslationFailed, 26 ReferenceFailed, 6 Bug, 2 Invalid.

## Prinzip

Jede Operation von CADFS wird zum Feature des Kernels, das dasselbe tut; fehlt es, bekommt der Kernel das Feature (mit Protokoll, Datei und UI, wie jedes Feature), nicht der Translator eine Nachbildung. Jede Query wird strukturell übersetzt, nie über Positionen oder über Sonderregeln für einzelne Teile. Fortschritt wird am Lauf gemessen: Jeder Schritt läuft über die 10.000 Teile, wird mit 0 Regressionen aufgezeichnet und committet.

Der Bericht nennt pro Teil nur den ersten Grund. Hinter jedem Block können weitere stehen; die Zahlen sind obere Schranken dessen, was ein Block bringt.

## Blöcke (erster Grund, Teile)

Voller Lauf auf `a94e1202e`: 8210 korrekt (eine Regression, 00247639, beim IMPRINT-Zweig). Danach auf main: Knicke in Splines aus STEP (Zweig, ~+46), Domain des Extrude, Schalter des Circular Patterns, Sketch auf Regionen (+24). Vorher seit 8089 (`d6c14cfdc`): Achse des Revolve aus Kreis, Bogen oder Rotationsfläche (+34 gemessen), elliptische Bögen aus der Startschätzung (+16), Naht der Kurvenschnitte über mehr als eine Periode (6 Bugs weg, +2).

| Block | Teile | Art | Wer |
|---|---|---|---|
| IMPRINT-Queries (Reihenfolge von Schnitten ~224 nicht herleitbar, Modellgeometrie im Imprint 55, Kante ohne Region 19, Bridges, Linie auf früherer Linie) | ~350 | Translator, Naming; Regel, Fälle und Befunde in [library-imprint.md](library-imprint.md) | Zweig IMPRINT: Kanten der Face nach ihrer Konstruktion gelesen (+34) |
| Falsches Volumen (`Built`, Volumen 91, Fläche 10) | 101 | Gruppen in [library-volumes.md](library-volumes.md); die meisten sind Imprint-Queries (Linie auf früherer Linie 37, erstes Extrude 10), Loft 10 | Zweig Volumen: ein Extrude hat eine Richtung (+18) |
| Falsche Zahl von Bodies (`Built`) | 74 | Gruppen in [library-bodies.md](library-bodies.md); Berührung in einer Kante und Kopien, die nichts berühren, gebaut (+10 in den Stichproben); Gegenbeleg 00555008 offen | Zweig Bodies |
| Referenz nicht lesbar (Knoten der Vielfachheit p − 1 quer und in Kurven 53, Flächenempfindlichkeit 13 + 24 Invalid, Fit) | ~140 | STEP-Leser, Analyse | Zweig Referenzen |
| Fillet/Chamfer (Unclosed 51, TooBig 35, NoCap 29, NotManifold 27, …) | ~200 | Kernel, Blend | offen |
| Hollow (SurfaceEnds 41, VertexSplits 12, Collapses 11) | ~64 | Kernel: Selbstvereinigung des rohen Offsets | offen ([hollow.md](hollow.md)) |
| Sweep (PathCorner, TooShort, UnsupportedPath) | ~50 | Kernel | offen ([sweep.md](sweep.md)) |
| `SWEPT_EDGE` mit Entities, die das Programm nicht hat | 47 | nicht übersetzbar ohne Raten | – |
| Projektion einer Spline in einen Sketch (`ProjectionUnsupported`) | 17 | Kernel: Entity mit fester Kurve im Sketch | offen |
| Uniformes Skalieren (`transform SCALE_UNIFORMLY`) | 23 | Kernel: Ähnlichkeit für Topologie und PCurves ([transform.md](transform.md), Abschnitt 6) | Zweig Skalieren: gebaut außer für Blends, 16 der 20 Teile korrekt; Blend offen |
| `cPoint`, Loft zu einem Punkt, Muster von Faces, `loft startCondition` | ~75 | Kernel-Features; Prinzip und Fälle der Enden des Lofts in [loft-ends.md](loft-ends.md) | Zweig Loft: Loft zu einem Punkt (`loft point section` 20 von 23 korrekt); Bedingungen an den Enden offen; Zweig Konstruktionspunkt: `cPoint` gebaut ([construction-point.md](construction-point.md)), 11 der 21 Teile korrekt; Rest offen |
| Offset eines Endes an einem Objekt (`hasOffset` 11, `hasSecondDirectionOffset` 1), Extrude schräg zur Ebene (6) | 18 | Kernel-Feature: Offset am Ende, Richtung des Extrudes ([extrude-start-draft.md](extrude-start-draft.md), Abschnitte 7 und 8) | Zweig Extrude (Ergebnis siehe dort) |
| Queries, die nichts nennen (`CAP_FACE`, `COPY`, `CAP_EDGE`, `SWEPT_FACE`, `MERGE`, …) | ~100 | Translator, je Fall | offen |
| Sketch auf einer Region eines anderen Sketches: Imprint des Regionsrands fehlt (`a region: qUnion` 16, Rest von `a region closed by the face of the sketch`) | ~40 | Translator, Imprint; Regel in [library-imprint.md](library-imprint.md) („Was ein Sketch imprintet“) | Zweig Imprint der Face: Projektion der Region, Bridges und Konstruktionsgeometrie nennen keine Face (+39 auf den Gruppen); übrig `imprint of model geometry` 35 (Kanten anderer Faces des Modells) |
| Sweep entlang Kanten von Bodies (`sweep path makeQuery CAP_EDGE` 11) | 11 | Kernel: Rahmen eines Pfads ohne Sketch-Normale | offen ([sweep.md](sweep.md)) |
| Kanten der Kappen eines Lofts (`MID_CAP_EDGE` von `opLoft`, `capPos` ist der Index des Abschnitts) | 11 | Translator, [loft-ends.md](loft-ends.md) | Zweig Loft: 5 von 11 korrekt, der Rest an anderen Blöcken |
| True Dependency auf einen Schnittpunkt (`INTERSECT` mit `OD`) | ~12 | Reihenfolge der Schnitte, nicht herleitbar | – |

## Arbeitsweise

- Branches arbeiten in Worktrees an je einem Block, mit vollem Gate, und committen auf ihrem Branch; zusammengeführt wird auf main nach grünem Gate und einem Lauf ohne Regressionen.
- Translator-Code eines Blocks steht in einem eigenen Untermodul von `translator/`, damit sich Branches nur im Verteiler `Builder::call` berühren.
- Jeder Wakeup (stündlich um xx:23) prüft den Stand: Branches, Läufe, Bericht, und macht mit dem nächsten offenen Block weiter.

## Verlauf

- 22.11.: Start bei 6242.
- Variablen der Part (`assignVariable`), `surfaceEntities` bei Solids: 6409.
- IMPRINT-Faces als Ebenen, Modellkanten im Imprint, verschachtelte Unions: 6693.
- Faces des Modells als Profil: 6882. Surfaces (Sheets gebaut, Vergleich der Sheets mit der Referenz offen): 6884. TDD bei einem Objekt: 6896.
- IMPRINT-Face-Query als Filter über alle passenden Regionen, Transform-Feature (Zweig): 7018.
- Shell (Hollow), Splines, Sheets im Vergleich, TDD-Stücke, Start-Offset und Draft beim Extrude (Branches), Schnittpunkt von Kurven bei der größten Annäherung: 7693. Originalmodelle 6542; ihr Lauf braucht `--jobs 4`, mehr Worker überschreiten zusammen 6 GB.
- Faces des Modells als Abschnitte eines Lofts, B-Splines aus STEP ohne Klemmung oder Periode über ihrem Bereich geklemmt, Sweep mit Gehrung an Ecken und Pfaden aus mehreren Sketches (Zweig), Hollow mit regularisiertem Offset (Zweig): 7756. Originalmodelle 6587.
- Text in Sketches (Zweig, [sketch-text.md](sketch-text.md)), Seeds von Mirror und Pattern als Tools ([library-bodies.md](library-bodies.md)), konischer Fillet (Zweig, [conic-fillet.md](conic-fillet.md)), Suche auf Surfaces ohne geschlossene Inverse über ihren definierten Bereich: 8089. Originalmodelle 6627 mit einer Regression (00555008, Mirror ADD mit zwei Seeds: ein Body statt zwei), daher nicht aufgezeichnet.
- Achse des Revolve aus Kreis, Bogen und Rotationsfläche, elliptische Bögen aus der Startschätzung, Naht der Kurvenschnitte, `TWEAK_EDGE`, Body-Query eines Lofts, Domain des Extrude, Sketch auf Regionen, ein Extrude hat eine Richtung (Zweig Volumen), Knicke in Splines aus STEP in jeder Richtung (Zweig Referenzen), Kanten der Face nach ihrer Konstruktion und die früheste von zusammenfallenden Quellen (Zweig IMPRINT): 8379. Eine Ausnahme der Regel der frühesten Quelle, 00710981, steht in [library-imprint.md](library-imprint.md). Originalmodelle 7257 (+670, vor allem Knicke) mit 90 Regressionen: 70 sind die dort gelisteten Folgen der Regel der frühesten Quelle, 00555008 der Gegenbeleg in [library-bodies.md](library-bodies.md), 17 weitere sind im aufbereiteten Lauf korrekt (die Referenzen beider Läufe widersprechen sich, das Ziel ist der aufbereitete), 3 sind in beiden Läufen nicht korrekt (00418760, 00463619, 00463204).
- Versatz des Endes und Richtung beim Extrude (Zweig), Flächen-Loft, Blends am Sattel (Zweig), Imprint des Randes von Face oder Region (Zweig): 8435. Originalmodelle 7305, eine Regression (00188847, Timeout unter der Last mehrerer Branches).
- Quadratur mit der Summe als Schranke ihres Fehlers (Zweig), Berührung über Kante und Punkt und Kopien ohne Berührung als Bodies (Zweig), Punkt als Abschnitt eines Lofts und `MID_CAP_EDGE` (Zweig): 8508 (Binary von `e08abcc12`). Danach gemergt, noch nicht gemessen: Konstruktionspunkte (+11) und uniformes Skalieren (+16) aus ihrem Zweig, `6639d378a`. Der Lauf der Originalmodelle wurde für den Neustart der Maschine abgebrochen. Offen beim Abbruch: Branches für Bugs und Timeouts und für Queries, die nichts nennen (ihre Worktrees `branch-a2ef36e0824e89aa0` und `branch-a4ceb4a122e34d939` mit unfertiger Arbeit).

Nicht erreichbar in den aufbereiteten Programmen: `skEllipticalArc` (34), deren Programme keine Geometrie tragen (`{}`). `skText` ist erreichbar: Lage, Richtung und Höhe eines Textes stehen im Initial Guess seines Sketches (`skSetInitialGuess`), siehe [sketch-text.md](sketch-text.md); von den 363 Teilen sind damit 282 korrekt.
