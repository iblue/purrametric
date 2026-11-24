# Icons

Die Icons der UI stehen in `app/packages/ui/src/icons.tsx`: Jedes Icon ist SVG-Markup auf einem Raster von 24 × 24 Einheiten, die Komponente `Icon` zeichnet es in der Größe, die das CSS ihres Containers vorgibt. Dieses Dokument beschreibt die Regeln, nach denen die Icons gezeichnet sind, und wie ein neues Icon entsteht.

## Größen in der App

Ein Icon muss in jeder Größe lesbar sein, in der die App es zeigt (`styles.css`):

| Ort | Größe in px |
|---|---|
| Command Toolbar (`.cm-btn`), Häkchen und Kreuz am Rand der 3D-Ansicht (`.cc-btn`) | 26 |
| Kopf des Feature Settings, Dimension-Editor, Titel des Bug-Reports | 22 |
| Buttons in der 3D-Ansicht (`.hud-btn`), Titel des Debuggers | 20 |
| Titelleiste (`.tb-btn`) | 19 |
| Tabs der linken Spalte, Toasts | 18 |
| Feature-Baum, Abschnitte des Feature Settings, Kontextmenü | 17 |
| kleine Buttons in Listen und im Debugger | 14–16 |

Die Titelleiste ist dunkel, alles andere hell. Ein deaktivierter Button im Command Toolbar zeigt sein Icon mit der Deckkraft 0.35.

## Regeln

**Eine Farbregel für alle Icons:** Grau (bzw. die aktuelle Textfarbe) ist, was schon existiert; der Akzent ist, was der Befehl erzeugt oder ändert. Extrude zeigt also einen blauen Körper auf einer grauen Ebene, Revolve einen blauen Zylinder, dem ein Viertel fehlt, mit seiner grauen Achse, Sweep einen blauen gebogenen Stab, der am grauen Profil beginnt, Hole einen grauen Block mit einer Bohrung, deren Wand und Rand im Akzent sind, Mirror einen grauen Körper, die Spiegelebene und sein blaues Spiegelbild, Linear Pattern einen grauen Würfel und zwei blaue in einer Reihe, Circular Pattern eine graue Achse mit gestrichelter Bahn, einen grauen Würfel und drei blaue darauf, Transform einen kleinen grauen Würfel, einen Pfeil im Akzent und den bewegten Körper in Blau, Parallel eine graue Referenzlinie und eine blaue Linie, die parallel gemacht wird.

Die Icons gehören zu sechs Familien:

| Familie | Formensprache | Icons |
|---|---|---|
| Volumen und Ebenen | isometrisch, Flächen schattiert, Kontur in `INK` | `part`, `solidBody`, `sheetBody`, `views`, `viewFront`, `viewTop`, `viewRight`, `viewIsometric`, `displayShadedWithEdges`, `displayShaded`, `displayWireframe`, `plane`, `planes`, `normalTo`, `extrude`, `revolve`, `sweep`, `boolean`, `mirror`, `linearPattern`, `circularPattern`, `transform`, `fillet`, `chamfer`, `hole`, `massProperties`, `xray`, `measure`, `section`, `draft`, `continuity`, `appearance`, `sketch`, `exitSketch`, `pierce`, `silhouette`, `convert`, `origin` |
| Analysen | flach, mit dem, was die Analyse zeigt, im Akzent | `zebra`, `curvature`, `comb` |
| Sketch und Constraints | flach; Referenz dünn und grau (`REFERENCE`), das Erzeugte bzw. Eingeschränkte breit (`ACTION`) im Akzent, Punkte als dunkle Scheiben mit weißem Rand | `line`, `rect`, `polygon`, `circle`, `ellipse`, `arc`, `threePointArc`, `spline`, `sketchText`, `point`, `trim`, `split`, `extend`, `dimension`, `construction`, `offset`, `horizontal`, `vertical`, `parallel`, `perpendicular`, `collinear`, `tangent`, `equalLength`, `equalRadius`, `pointOnCurve`, `coincident`, `midpoint`, `symmetric`, `concentric`, `fix` |
| Operationen auf Körpern | flach wie ein Venn-Diagramm: die Körper als Kreise, die Referenz dünn in `REFERENCE`, das Ergebnis mit Rand `ACTION` im Akzent und gefüllt in `ACCENT_LIGHT` | `operationNew`, `operationAdd`, `operationRemove`, `operationIntersect` |
| Bedienelemente | Linien in `currentColor` (`LINE_WIDTH`) mit höchstens einem Akzent, damit sie auch auf der dunklen Titelleiste funktionieren | Titelleiste, Navigation, Feature-Baum, Debugger, z. B. `new`, `open`, `save`, `download`, `exportStep`, `undo`, `fit`, `show`, `edit`, `stepOver`, `debug`, `bugReport` |
| Zustände | feste Signalfarben, unabhängig vom Theme | `ok`, `cancel`, `warning`, `error`, `info` |

`origin` folgt der Farbregel wie die anderen Schalter der Ansicht (`planes`): Die Achsen, die der Befehl zeigt, sind im Akzent, der Ursprung ist ein Punkt in `INK`. Der Ursprung in der 3D-Ansicht behält seine eigene Farbe.

`flip` (Richtung umkehren) zeigt eine Ebene von der Seite, den bisherigen Pfeil in `REFERENCE` und den umgekehrten im Akzent.

### Volumen und Ebenen

- **Projektion:** isometrisch, ohne Fluchtpunkte. x zeigt nach rechts unten, y nach links unten, z nach oben; Kanten in x und y liegen 30° zur Horizontalen, gleiche Längen in x, y und z bleiben gleich lang. Ein Punkt (x, y, z) liegt auf dem Bildschirm bei

  ```text
  sx = ox + (x − y) · cos 30° · k
  sy = oy + (x + y) · sin 30° · k − z · k
  ```

  mit dem Maßstab k und dem Versatz (ox, oy), der die Zeichnung im Raster zentriert.
- **Licht von oben:** Bei einem Quader sind drei Flächen sichtbar, die obere (z = max), die links im Bild (y = max) und die rechts im Bild (x = max). Bestehende Geometrie hat oben `GREY_LIGHT`, links `GREY_MID`, rechts `GREY_DARK`; Geometrie, die der Befehl erzeugt, entsprechend `ACCENT_LIGHT`, `ACCENT_MID`, `ACCENT_DARK`. Die Reihenfolge wird nie vertauscht, damit alle Körper gleich beleuchtet sind. Innere Flächen (die Wände einer Tasche, die Wand von Hole) bekommen die Schattierung der Außenfläche mit derselben Normalen.
- **Kontur:** Silhouette und sichtbare Kanten in `INK` mit der Breite `OUTLINE`; verdeckte Kanten nur, wo sie die Aussage tragen (X-Ray), gestrichelt im Akzent.
- **Kreise:** Ein waagrechter Kreis mit Radius r wird zur achsparallelen Ellipse mit den Halbachsen √(3/2) · r · k und √(1/2) · r · k. Ein Kreis in einer anderen Ebene wird als Folge kubischer Béziers gezeichnet: den Bogen in 3D in Stücke von höchstens 90° teilen, die Kontrollpunkte jedes Stücks im Abstand 4/3 · tan(Δ/4) · r entlang der Tangenten setzen und die vier Punkte projizieren. Die Projektion ist affin, die Kurve bleibt also exakt.
- **Zylinder** mit senkrechter Achse: Die Silhouettenlinien liegen bei den Winkeln −45° und 135° des Kreises (dort ist die Tangente auf dem Bildschirm senkrecht).
- **Ebenen** (Basisebenen, Sketch-Ebenen) sind Rauten der Projektion: eine Ebene, die der Befehl erzeugt oder zeigt, in `ACCENT_LIGHT` mit Rand im Akzent; die Ebene, auf der ein Sketch liegt, in `GREY_LIGHT` mit Rand in `REFERENCE`. Mehrere Ebenen (`planes`) liegen übereinander, die untere in `ACCENT_MID`, damit sich beide trennen.
- **Standardansichten** zeigen den Würfel von `part`; die Fläche, auf die die Ansicht blickt, ist in `ACCENT_MID`, unabhängig von ihrer Beleuchtung (die obere Fläche in `ACCENT_LIGHT` wäre neben `GREY_LIGHT` zu blass). Die isometrische Ansicht hat alle drei Flächen im Akzent, das Menü der Ansichten (`views`) einen grauen Würfel mit einem Pfeil im Akzent, der um ihn herumführt.
- **Darstellungsarten** zeigen den Würfel von `part` und haben im Akzent, was die Ansicht zeigt: `displayShadedWithEdges` graue Flächen mit Kanten im Akzent, `displayShaded` Flächen im Akzent ohne Kontur, `displayWireframe` nur die Kanten im Akzent, auch die drei verdeckten, ohne Flächen.
- **Mass properties** zeigt einen grauen isometrischen Körper mit Schwerpunkt und drei Achsen im Akzent.
- **X-Ray** ist ein grauer Würfel unter einer Lupe, in der die verdeckten Kanten gestrichelt im Akzent erscheinen.
- **Measure** zeigt einen grauen Würfel mit einer Bemaßung im Akzent über ihm, Maßhilfslinien zu seinen Ecken und Pfeilspitzen.
- **Section** zeigt einen grauen Block, der an einer Ebene aufgeschnitten ist: die Schnittfläche in `ACCENT_MID`, die Ebene als Rahmen im Akzent um sie.
- **Draft** zeigt einen grauen Pyramidenstumpf, dessen Seitenflächen (die geprüften Flächen) im Akzent schattiert sind, und die Entformungsrichtung als Pfeil im Akzent nach oben.
- **Continuity** zeigt die obere und die linke Fläche eines grauen Blocks, die Edge zwischen ihnen breit im Akzent und darauf die aufgetragenen Abweichungen als Balken mit ihrer Hüllkurve.
- **Material und Licht** (`appearance`) zeigt den Würfel von `part` ganz im Akzent mit einem weißen Glanzstreifen auf der oberen Fläche: das Aussehen, das der Befehl gibt.
- **Zebra** ist eine Kugel in `GREY_LIGHT` mit gebogenen Streifen in `ACCENT_DARK`, **Curvature** eine Kugel in drei Stufen des Akzents, zur Lichtseite heller, **Comb** eine graue Kurve (`REFERENCE`) mit Zähnen im Akzent und ihrer Hüllkurve breit im Akzent.
- **Lighting** (Abschnitt Licht) ist eine Sonne: Strahlen in der Textfarbe, die Scheibe im Akzent.

### Sketch und Constraints

- Das erzeugte bzw. eingeschränkte Element hat die Breite `ACTION`, die Referenz die Breite `LINE_WIDTH` in `REFERENCE`, Hilfslinien (Radien, Projektionsstrahlen) die Breite `GUIDE_WIDTH` in `GUIDE`, meist gestrichelt.
- Punkte sind Scheiben mit Radius 1.75 in `INK` und einem Rand in `PAPER`, damit sie sich von Linien abheben, die durch sie gehen; ein hervorgehobener Punkt (der erzeugte Punkt, der Punkt von Coincident) ist größer und im Akzent.
- Kein 3D: Sketch-Icons sind flach wie der Sketch selbst.

### Bedienelemente und Zustände

- Linien in `currentColor` mit der Breite `LINE_WIDTH` (das ist der Standard der Komponente, ein Element braucht dann keine eigenen Attribute), runde Enden und Ecken.
- Ein Akzent markiert das, worum es geht (das Plus von `new`, der Inhalt von `save`, der Pfeil von `exportStep`, der aus der Datei hinaus zu einem anderen System führt, die Pfeile der Debugger-Schritte). Füllungen nur in `ACCENT_LIGHT`, damit das Icon auf hellem und dunklem Grund funktioniert.
- Zustände: Bestätigen in `OK`, Abbrechen und Fehler in `ERR`, Warnung in `WARN` auf `WARN_FILL`. Symbole auf farbigen Scheiben (Ausrufezeichen, Häkchen) in `PAPER`.

### Farben und Breiten

Alle Farben und Breiten, die das Set teilt, sind Konstanten in `icons.tsx`; ein Icon verwendet keine anderen. Die Koordinaten in den Bodies sind die Zeichnung selbst und werden nicht benannt.

| Konstante | Wert | Bedeutung |
|---|---|---|
| `A` | `var(--accent)` | Akzent aus dem Theme: was der Befehl erzeugt oder ändert |
| `INK` | `#2a3442` | Konturen von Volumen und Ebenen, Punkte |
| `GREY_LIGHT`, `GREY_MID`, `GREY_DARK` | `#f2f4f7`, `#c8cfd9`, `#9ca7b6` | obere, linke, rechte Fläche bestehender Geometrie |
| `ACCENT_LIGHT`, `ACCENT_MID`, `ACCENT_DARK` | `#c2ddfa`, `#69a9ee`, `#2b7fd4` | dieselben Flächen in Tönen des Akzents; `ACCENT_LIGHT` auch für helle Füllungen |
| `REFERENCE` | `#7f8a99` | Referenzgeometrie in Sketch-Icons |
| `GUIDE` | `#97a1ae` | Hilfslinien |
| `PAPER` | `#ffffff` | Rand von Punkten, Symbole auf farbigen Scheiben |
| `OK`, `ERR`, `WARN`, `WARN_FILL` | `#2da44e`, `#d1242f`, `#b58100`, `#f5c542` | Zustände |
| `LINE_WIDTH` | 1.6 | Linien in `currentColor` |
| `OUTLINE` | 1.1 | Konturen von Volumen und Ebenen: dünner als Linien, damit kleine Flächen ihre Farbe behalten |
| `ACTION` | 1.9 | was ein Sketch-Befehl erzeugt |
| `GUIDE_WIDTH` | 1 | Hilfslinien |

### Raster und Rand

Die Zeichnung bleibt mitsamt ihren Strichen im Bereich von etwa 1.5 bis 22.5 und ist optisch zentriert. Ein Icon füllt das Raster nicht ganz aus; vergleichbare Icons (z. B. alle Würfel) haben dieselbe Größe.

## Ein Icon erstellen

1. **Familie wählen** und die zwei nächsten fertigen Icons derselben Familie ansehen, z. B. `extrude` und `revolve` für ein neues Feature. Das neue Icon übernimmt deren Projektion, Größe, Breiten und Farben; es fügt nur hinzu, was die Operation erklärt.
2. **Zeichnen:** Ein Grundkörper oder eine Grundfigur plus ein Hinweis auf die Operation, keine Dekoration, kein Text, keine Verläufe oder Schatten. Volumen werden mit der Projektion oben berechnet, nicht nach Augenmaß. Die Koordinaten rechnet man mit einem Wegwerfskript (z. B. Python oder TypeScript) aus, das die Projektion, Bögen als Béziers und Quader mit ihren drei Flächen kennt; das Ergebnis ist SVG-Markup mit höchstens zwei Nachkommastellen.
3. **Reihenfolge im Markup:** zuerst die Flächen von hinten nach vorne, dann die Konturen. Eine Fläche ohne Kontur bekommt `stroke="none"`, sonst erbt sie die Linie der Komponente. Jeder Pfad beginnt mit `M`; ohne den Move zeichnet der Browser nichts davon.
4. **Einfügen:** als Eintrag in `BODIES`, Farben und Breiten über die Konstanten (`${INK}`, `${OUTLINE}` …), Zeilen höchstens 120 Zeichen (lange Bodies als mit `+` verbundene Template-Strings, getrennt an Elementen oder Befehlen des Pfads).
5. **Ansehen:** jedes neue oder geänderte Icon bei 16, 26, 48 und 96 px auf dem Panel, in 19 px auf der dunklen Titelleiste und deaktiviert (Deckkraft 0.35), am besten neben den Nachbarn seiner Familie auf einem Kontaktbogen (eine HTML-Seite mit den Icons, die Playwright als PNG aufnimmt). Bei 16 px muss die Operation noch erkennbar sein. Geprüft werden Perspektive und Schattierung, Verdeckung, Übergänge von Pfeilspitzen, zu feine Details und die Größe im Vergleich zu den Nachbarn.
6. **Prüfen:** `npm run check`. `icons.test.tsx` stellt sicher, dass jedes Icon gültiges SVG ist, jeder Pfad mit einem Move beginnt und keine Farbe oder Breite leer bleibt.
7. **Abnehmen:** Der Kontaktbogen geht an den, der die UI verantwortet; erst nach seiner Freigabe kommt das Icon in den Code.

## Entscheidungen

**Das Markup in `icons.tsx` ist die einzige Quelle.** Verworfen wurden (a) ein Generator im Repository, der die Icons aus Code erzeugt: Generator und Ergebnis wären zwei Quellen derselben Zeichnung, und jede Hand-Korrektur am Ergebnis ginge beim nächsten Lauf verloren; und (b) SVG-Dateien pro Icon: Sie bräuchten einen Import pro Icon und eine eigene Auflösung der Farbkonstanten, ohne dass die Zeichnungen dadurch einfacher zu pflegen wären. Rechenhilfen für Projektion und Bögen bleiben deshalb Wegwerfskripte.

**Eigene Regeln, keine übernommenen Icons.** Die Idee eines einheitlichen isometrischen Sets mit grauer Referenz und farbigem Ergebnis kennt man aus anderen CAD-Programmen. Fremde Icons, Screenshots oder deren Koordinaten dienen nie als Vorlage, auch nicht als versteckte Referenz, damit das Set keiner fremden Lizenz unterliegt.

**Feste Farben statt Theme-Variablen für Flächen und Zustände.** Nur der Akzent (`A`) kommt aus dem Theme. Die Töne der Flächen sind auf das jetzige Akzentblau abgestimmt; ein zweites Theme bräuchte eigene Werte für sie, die dann als CSS-Variablen ins Theme wandern.
