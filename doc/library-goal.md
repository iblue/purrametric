# Ziel: 9000 korrekte Teile in CADFS 10000

## Ziel

Der Lauf der Library über 10.000 Teile der aufbereiteten Programme (`cargo run --release -p pm-testing -- library run --data <daten> --limit 10000`, Bericht `kernel/library/report.md`) baut mindestens 9000 Teile korrekt. Stand beim Start (22. November 2026, `5997914a`): 6242 korrekt, 3335 Unsupported, 194 FeatureFailed, 136 Built, 59 TranslationFailed, 26 ReferenceFailed, 6 Bug, 2 Invalid.

## Prinzip

Jede Operation von CADFS wird zum Feature des Kernels, das dasselbe tut; fehlt es, bekommt der Kernel das Feature (mit Protokoll, Datei und UI, wie jedes Feature), nicht der Translator eine Nachbildung. Jede Query wird strukturell übersetzt, nie über Positionen oder über Sonderregeln für einzelne Teile. Fortschritt wird am Lauf gemessen: Jeder Schritt läuft über die 10.000 Teile, wird mit 0 Regressionen aufgezeichnet und committet.

Der Bericht nennt pro Teil nur den ersten Grund. Hinter jedem Block können weitere stehen; die Zahlen sind obere Schranken dessen, was ein Block bringt.

## Blöcke (erster Grund, Teile)

| Block | Teile | Art | Wer |
|---|---|---|---|
| `skFitSpline`: Splines im Sketch | 542 | Kernel (Sketch-Entity, Regionen, Tools) + Translator | Zweig Spline, [sketch-spline.md](sketch-spline.md) |
| `shell` | 317 | Kernel-Feature + Translator | Zweig Shell |
| IMPRINT-Queries (`face query IMPRINT`, `imprint of model geometry`, mehrere Regionen, Reihenfolge von Schnitten, Kante ohne Region) | ~800 | Translator, Naming | ich |
| `skText` | 363 | Kernel (Text-Entity, Schriften) + Translator: Lage und Größe stehen im Initial Guess | Zweig Text, [sketch-text.md](sketch-text.md) |
| Surface-Extrude/Revolve (`surfaceEntities`, `bodyType SURFACE`) | ~260 | Translator (Solid ignoriert `surfaceEntities`), Kernel hat Surface | ich |
| Faces als Profil (`region query CAP_FACE`, `SWEPT_FACE`, `SPLIT`, `COPY`, `MERGE`, `qUnion`) | ~290 | Kernel: Extrude einer planaren Face | ich |
| `assignVariable` | 131 | Programmleser: `getVariable` durch den Wert ersetzen | ich |
| `transform` | 101 | Kernel-Feature Transform (gebaut, 58 korrekt; Skalieren offen) | Zweig Transform, fertig |
| `hasDraft` | 100 | Kernel: Extrude mit Draft | Zweig Extrude |
| TDD-Disambiguierung | 70 | Translator | offen |
| zweite Richtung auf der Seite der ersten | 72 | Kernel: Extrude mit Start-Offset | Zweig Extrude |
| Rest (Loft-Optionen, Chamfer, Ellipsenbogen ohne Geometrie …) | ~300 | verschieden | offen |
| falsche Zahl von Bodies | 140 | Translator (Scope eines ADD), [library-bodies.md](library-bodies.md) | Zweig Bodies |
| falsches Volumen oder falsche Fläche | 157 | Translator (Richtung eines Extrudes mehrerer Gruppen u. a.), [library-volumes.md](library-volumes.md) | Zweig Volumen |

Daneben die Fehlschläge unter den unterstützten Teilen (FeatureFailed 194, Built 136, TranslationFailed 59, ReferenceFailed 26, Bug 6, Invalid 2).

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

Nicht erreichbar in den aufbereiteten Programmen: `skEllipticalArc` (34), deren Programme keine Geometrie tragen (`{}`). `skText` ist erreichbar: Lage, Richtung und Höhe eines Textes stehen im Initial Guess seines Sketches (`skSetInitialGuess`), siehe [sketch-text.md](sketch-text.md); von den 363 Teilen sind damit 282 korrekt.
