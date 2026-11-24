# Text im Sketch

## Ziel

Der Sketch hat Text als Entity wie jede andere: im Solver über seine Punkte, in Regionen und Profilen, in jedem Feature, das Regionen nimmt (Extrude, Revolve, Planar Surface …), im Protokoll, in der Datei, in der UI und im Translator der Library (`skText`, 363 Teile der Library scheitern zuerst daran, siehe [library-goal.md](library-goal.md)). Die Kurven sind dieselben, die CADFS baut: die Umrisse der Glyphen der TrueType-Schrift, gesetzt nach derselben Regel, so dass Volumen, Fläche und Lage eines Teils innerhalb der Toleranzen der Library übereinstimmen.

## Prinzip

**Ein Text ist eine Kurvenschar zweier Punkte.** Die Entity `Text` hat zwei Punkte des Sketches, `origin` und `top`, und ihren Inhalt: die Zeichenkette, den Namen der Schrift und den Umriss, den die Schrift für die Zeichenkette setzt (in Einheiten des Em). `origin` liegt auf der Grundlinie der ersten Zeile am linken Ende der Vorschubbox des ersten Zeichens (der Stift am Anfang), `top` über ihm senkrecht zur Grundlinie im Abstand der Höhe h des Textes. Die Richtung von `origin` nach `top` ist „oben“, die Grundlinie läuft rechtwinklig dazu nach rechts (oben um −90° gedreht). Gespiegelter Text existiert nicht (CADFS dreht nur: die Richtung (−1, 0) ist der um 180° gedrehte Text, gemessen an 00747554). Der Text bringt keine Gleichung in den Solver, seine Kurven folgen aus der Lage seiner Punkte wie die einer Spline aus ihren Fit-Punkten. Constraints halten die Punkte wie alle anderen; eine Bemaßung von `origin` nach `top` ist die Höhe.

**Die Kurven sind die Strokes.** Jedes Stück eines Umrisses (eine Strecke zwischen zwei Punkten auf der Kontur oder ein quadratisches Stück mit seinem Kontrollpunkt) ist ein Stroke, eine eigene Kurve des Textes mit eigenem Namen: `Sketch 1 / Text 1 / Stroke n`. Eine Strecke ist eine `Line`, ein quadratisches Stück eine NURBS vom Grad 2 ohne innere Knoten (eine Bézier-Kurve, die dem Kern ohne Weiteres C2 ist); eine Kontur als eine Kurve ginge nicht, ihre Stöße sind nur C0 oder C1. Die Strokes sind keine Entities und haben keine Punkte des Sketches: Sie sind Kurven einer Entity, so wie die Bögen einer Polylinie Kurven eines Werkzeugs wären. Die Regionen nehmen jeden Stroke als Kurve (Schritt 1 der Regionen: die Kurven jeder Entity), ihre Enden als Knoten ihrer Lage, und benennen Grenzen und Seitenflächen nach den Strokes. Was eine Entity eigens behandelt (Split, Trim, Extend, Offset, Constraints auf der Kurve, Bemaßung einer Kurve, Pfad eines Sweeps, Achse, Schnitt zweier Entities), nimmt der Text nicht.

**Der Umriss gehört zum Inhalt, die Schrift kommt von außen.** Der Sketch kennt keine Schriftdateien. Wer den Inhalt eines Textes setzt (die Session bei einer Anfrage des Anwenders und beim Lesen einer Datei, der Translator der Library), holt die Schrift über das Interface `FontSource` aus `pm-font` und lässt sie den Umriss setzen (`Font::outline`); der Sketch rechnet nur noch die Lage. Eine Regeneration braucht deshalb keine Schrift: Der Sketch trägt den Umriss als unveränderlichen Wert (`Arc`). Die Datei speichert Zeichenkette und Schriftname, nicht den Umriss; beim Lesen setzt die Session ihn neu, und eine fehlende Schrift ist ein Fehler der Datei. Die Library liest sie mit `FontDirectory` aus einem Verzeichnis (`<verzeichnis>/<name>`, `--fonts`, Vorgabe: `fonts` neben dem Verzeichnis der Daten); das sind Eingabedaten wie der Datensatz, sie liegen außerhalb des Repositorys.

**Die Session bekommt ihre Schriften von der UI, auf jedem Transport gleich.** Sie beginnt ohne Schriften; die Anfrage `AddFont { name, data }` gibt ihr eine (`FontSet`), als Bytes der Datei, nie als Pfad. Ein Name bleibt bei der ersten Schrift, die ihn bekam (`Font.Taken`), damit ein Text, der zweimal gesetzt wird, zweimal denselben Umriss hat; dieselbe Datei noch einmal ändert nichts. Der Kernel-Client gibt jeder Session, auch der nach einem Absturz, alle Schriften, bevor er das Teil öffnet. Die App liest ihre Schriften, bevor sie sich verbindet: Zwischen der Verbindung und dem Öffnen des behaltenen Teils liegt so keine Wartezeit, in der der Anwender ein Teil öffnen könnte, das das behaltene dann ersetzt. Die App hat zwei Arten von Schriften: die mitgelieferten (`app/apps/web/public/fonts`, mit ihren Lizenzen) und die, die der Anwender lädt; diese behält der Browser in seiner IndexedDB. Ein Teil enthält keine Schrift, nur ihren Namen: Wer ein Teil mit einer Schrift öffnet, die er nicht hat, lädt sie zuerst.

**Eine Schrift ist fremde Eingabe.** Was auch immer in der Datei steht: Sie wird gelesen oder abgelehnt, nie ist sie ein Bug. Der Parser ist Rust ohne `unsafe`, jeder Zugriff prüft seine Grenze, und der Kernel führt nichts aus der Datei aus (kein Hinting, keine Layout-Tabellen). Was Speicher und Zeit kostet, ist begrenzt: die Datei (`MAX_FONT_BYTES`), die Komponenten und Punkte einer Glyphe (`MAX_GLYPH_PARTS`; die Tiefe allein begrenzt nichts, zusammengesetzte Glyphen wachsen mit der Potenz der Tiefe) und die Stücke eines Textes (`MAX_TEXT_PIECES`). Ein Test beschädigt die Testschrift an jeder Stelle und kürzt sie auf jede Länge.

**TrueType liest der Kernel selbst**, nach der öffentlichen Spezifikation von OpenType, ohne fremden Code: die Tabellen `head`, `maxp`, `hhea`, `hmtx`, `cmap` (Formate 4 und 12), `loca` und `glyf` mit zusammengesetzten Glyphen. Schriften mit CFF-Umrissen (`.otf`, z. B. Noto Sans CJK) sind `FontError::Unsupported`.

## Satz

| Größe | Regel |
|---|---|
| Em | h / 0,72: Die Höhe eines Textes ist 0,72 Em, etwa die Höhe der Großbuchstaben üblicher Schriften (Open Sans 0,714, Arimo 0,688). Gemessen: Der Maßstab passt bei allen Schriften (Einheiten pro Em 1024 und 2048) auf 10⁻⁴, der Rundung von h im Programm. |
| Zeichen | in der Reihenfolge der Zeichenkette (Codepoints), jedes über `cmap` zu einer Glyphe; ein Zeichen ohne Glyphe nimmt die Glyphe 0 (`.notdef`), wie die Schrift sie zeichnet. |
| Vorschub | die Breite der Glyphe aus `hmtx`, ohne Unterschneidung (`kern`, `GPOS`): gemessen passt der Satz ohne Unterschneidung (z. B. „Flex“ 100 % der Punkte, mit `kern` 68 %). |
| Zeilen | `\n` beginnt eine neue Zeile am linken Rand; ihre Grundlinie liegt eine Zeilenhöhe unter der vorigen. Die Zeilenhöhe ist Ascender − Descender + LineGap aus `hhea`, gerundet auf ganze Hundertstel des Em (Open Sans und Noto Sans 1,36, Roboto Slab 1,32, Allerta Stencil 1,28 gemessen; ungerundet wären es 1,3618, 1,3188, 1,2783). |
| Konturen | in der Reihenfolge der Glyphe; eine zusammengesetzte Glyphe in der Reihenfolge ihrer Komponenten, jede mit ihrer Matrix (F2Dot14) und ihrem Versatz (ohne `SCALED_COMPONENT_OFFSET` unskaliert). |
| Stücke einer Kontur | ab dem Anfang der Kontur, wie TrueType ihn festlegt: ihr erster Punkt, wenn er auf der Kontur liegt, sonst der Punkt auf der Kontur davor (der letzte Punkt, oder die Mitte zwischen letztem und erstem); jeder Punkt auf der Kontur beendet ein Stück, zwei Kontrollpunkte hintereinander haben den Punkt in ihrer Mitte auf der Kontur, das letzte Stück schließt die Kontur. Ein Stück, dessen Enden in Einheiten der Schrift derselbe Punkt sind, ist keines. |
| Strokes | durchgezählt über alle Stücke aller Konturen aller Zeichen in dieser Reihenfolge, ab `FIRST_NUMBER`; CADFS zählt dieselben Stücke ab 0 (`E0.sketch_text.stroke-k` ist Stroke k + 1). Gemessen an „SWE“ (Open Sans: S die Strokes 0–24, W 25–44, E 45–56), „N“, „1“ und „L“ (Stroke 1 die obere Kante, Stroke 5 die untere). |

## Fälle

| Fall | Ergebnis |
|---|---|
| Text mit Zeichen, die Umrisse haben | ein Stroke je Stück; die Regionen wie bei jeder anderen Kurve |
| Text ohne Umriss (leer, nur Leerzeichen) | keine Kurve, wie eine Punkt-Entity |
| \|top − origin\| nicht über der linearen Auflösung | `Degenerate` |
| `origin` und `top` derselbe Punkt | `Degenerate` beim Einfügen |
| Glyphen, die sich überlappen (Kursive, enge Paare) | die Regionen schneiden die Strokes wie jede andere Kurve; die Flächen entstehen aus dem Arrangement |
| Schrift fehlt im Verzeichnis | `FontError::Missing` (Session: Ablehnung der Anfrage bzw. der Datei; Translator: `Unsupported`) |
| Schrift mit CFF-Umrissen, defekte Tabellen | `FontError::Unsupported`, `FontError::Malformed` |
| Datei, Glyphe oder Text über den Grenzen | `FontError::TooLarge`, `FontError::TooComplex` |
| ein anderer Inhalt unter einem vergebenen Namen | `FontError::Taken` |
| Zeichen von rechts nach links (Hebräisch, Arabisch) | `FontError::RightToLeft`: Der Satz wäre ohne die Regeln der Bidirektionalität falsch, er wird nicht halb gebaut |
| Split, Trim, Extend, Offset, Constraint auf dem Text, Pfad, Achse | `WrongEntityKind` bzw. `NotOffsettable` |

## Translator

`skText(sketch, "E0", {"text": …, "fontName": …})` mit `skSetInitialGuess(sketch, {"E0": [x, y, dx, dy, h]})`: Die fünf Zahlen sind die gelöste Lage des Textes in CADFS, `origin` = (x, y), Richtung der Grundlinie (dx, dy), Höhe h, in Metern. Der Translator liest die Lage aus dem Initial Guess (ohne ihn ist der Text `Unsupported`), setzt `origin` und `top` = `origin` + h · (−dy, dx) und dreht beide wie jeden Punkt in den Frame des Kernels. `sQuery(…, EDGE, "E0.sketch_text.stroke-k")` nennt Stroke k + 1 des Textes.

## Im Kernel und in der UI

| Ort | Was |
|---|---|
| `pm-font` (neues Crate unter `sketch`) | `Font` (Tabellen, Glyphen, `outline`, `line_height`), `TextOutline` aus `OutlinePiece` (Strecke oder quadratisches Stück in Em), `FontSource` mit `FontDirectory` und `NoFonts`, `FontError` |
| `pm-sketch` | `EntityGeometry::Text(TextEntity { origin, top, content })`, `TextContent::set`, `Sketch::entity_curves` (alle Kurven einer Entity mit Namen), `Sketch::named_curve` (Kurve einer Entity oder eines Strokes nach Namen), `Sketch::curve_intersections` (nach Namen statt nach IDs), `SketchEdit::SetText`; die Regionen nehmen die Kurven aller Entities, die Enden ohne Punkt des Sketches als Knoten ihrer Lage |
| `pm-geometry` | `Nurbs::bezier` |
| Protokoll 29 | `EntitySpec::Text { origin, top, text, font }`, `SketchOp::SetText`, `polylines` statt `polyline` an `SketchEntityView` und `SketchCurveView` (ein Polygonzug je zusammenhängendem Stück, bei einem Text je Kontur) |
| Datei | `GeometryFile::Text { origin, top, text, font }` ohne neue Version (ein älterer Kernel lehnt die Variante als unbekannt ab); beim Lesen setzt die Session den Umriss aus ihren Schriften |
| Protokoll 34 | `RequestBody::AddFont`, `ReplyBody::FontAdded`, `Bytes` (Base64), `ShapeSpec::Text { origin, height, text, font }` |
| Session | `FontSet` im Zustand der Session, gefüllt von `AddFont`; `Shape::Text` setzt `top` um die Höhe über `origin`, ohne Constraint, so dass der Text sich daran drehen und skalieren lässt |
| `kernel-client`, `store` | der Client gibt jeder Session die Schriften vor dem Teil; `FontLibrary` (mitgelieferte und geladene), `AppActions::addFont` |
| Fehler | `Font.Missing`, `Font.Unsupported`, `Font.Malformed`, `Font.TooLarge`, `Font.TooComplex`, `Font.Taken`, `Font.RightToLeft` (Codes mit Texten der i18n) |
| UI | Werkzeug `text`: Ein Klick setzt den Text (der Kernel zeigt ihn vorher am Zeiger), danach hat das Feld der Zeichenkette den Fokus und der Sketch zeigt, was getippt wird. Das Feld zu verlassen übernimmt es als einen Schritt, Escape verwirft es, eine leere Zeichenkette löscht den Text. Schrift und Höhe eines neuen Textes stehen auf der Seite des Werkzeugs, Zeichenkette und Schrift des ausgewählten Textes auf der Seite des Sketches; ein Klick mit dem Werkzeug oder ein Doppelklick mit der Auswahl auf einen Text beginnt das Tippen |

## Schriften

Die Library braucht die Schriften, die CADFS verwendet: die statischen Fassungen aus der Geschichte von github.com/google/fonts, Stand `4e24bf1805f1526cd1ce3e39447d5f8e6f1f6b67` (Open Sans 1.10 vor der variablen Fassung von 2021, Roboto Slab, Allerta Stencil, Tinos, Arimo, Droid Sans Mono, Noto Sans, Noto Serif; Apache 2.0 bzw. OFL). Sie liegen in `/home/user/data/fonts/` (die Library findet sie als `fonts` neben dem Verzeichnis der Daten), z. B. `https://raw.githubusercontent.com/google/fonts/<stand>/apache/opensans/OpenSans-Bold.ttf`. Die Noto-Sans-CJK-Schriften (`.otf`, CFF) fehlen dort; ihre 16 Texte sind `Unsupported` mit der fehlenden Schrift als Grund, und auch mit der Datei blieben sie es (CFF).

## Messung der Regeln

An den Referenzen der 363 Teile (STEP in Metern, Punkte der Umrisse gegen die Punkte der STEP-Datei, Ursprung und Maßstab je Text frei angepasst, Skripte im Verlauf dieser Arbeit):

| Frage | Ergebnis |
|---|---|
| Maßstab | Em = h / 0,72 bei allen Schriften (1024 und 2048 Einheiten pro Em) auf 10⁻⁴, der Rundung von h im Programm |
| Unterschneidung | ohne: „Flex“ 100 % der Punkte ohne, 68 % mit `kern`; „Andrew Lee“ 91 % gegen 45 % |
| Richtung | Drehung: „BUZZUP“ mit (−1, 0) 100 % als Drehung um 180°; gespiegelt passen bei keinem Text mehr als 31 % |
| Zeilen | Open Sans, Noto Sans 1,36 Em, Roboto Slab 1,32, Allerta Stencil 1,28, über bis zu sechs Zeilen konstant (0,0002 Em) |
| Strokes | ein Stroke je Stück, durchgezählt über Zeichen und Konturen (SWE, N, 1, L) |

## Messung in der Library

Die 363 Teile, deren erster Grund `skText` war (Ergebnisse von main), gebaut mit `library run --ids` außerhalb von `kernel/library`:

| Ergebnis | vorher | mit Text |
|---|---|---|
| Correct | 0 | 282 |
| Unsupported | 363 | 34 |
| FeatureFailed | 0 | 17 |
| Built | 0 | 12 |
| Invalid | 0 | 8 |
| ReferenceFailed | 0 | 5 |
| TranslationFailed | 0 | 3 |
| Bug | 0 | 2 |

Die neuen ersten Gründe der nicht korrekten Teile: Unsupported vor allem die fehlenden CJK-Schriften (9 Teile), Imprint-Queries nach der Reihenfolge von Schnitten (3) und mit Geometrie des Modells (3), `skEllipticalArc` (3), Transform mit Skalierung (3); FeatureFailed vor allem Fillets (`Blend.IntersectionFailed` 2, `Blend.Unsupported.RunOut` 2) und Booleans der Extrusion; Invalid 8 Teile, deren Flächenempfindlichkeit nicht konvergiert (der offene Punkt aus [sketch-spline.md](sketch-spline.md), hier an Extrusionen der quadratischen Stücke); Built 12 Teile mit anderem Volumen oder anderer Zahl von Körpern, deren Texte nach der Messung der Regeln richtig liegen. 300 zufällig gewählte, auf main korrekte Teile: 300 korrekt, 0 Regressionen.

## Offene Punkte

- Unterschneidung, Bidirektionalität und Ligaturen (`GSUB`) setzt der Kernel nicht; CADFS setzt nach der Messung auch keine Unterschneidung.
- CFF-Umrisse (kubische Stücke) für `.otf`-Schriften.
- Fehlt beim Öffnen eines Teils eine Schrift, nennt die Meldung sie nicht: Die Fehler des Protokolls tragen Objekte und Zahlen, keine Zeichenketten.
- Eine geladene Schrift lässt sich nicht wieder entfernen.
- Die 12 Teile `Built` und die 8 `Invalid` einzeln ansehen.
