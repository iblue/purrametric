# Surfaces aus Extrude, Revolve, Sweep und Loft

Dieses Dokument legt fest, wie die vier Features, die das Profil eines Sketches bewegen, außer Solids auch Sheet Bodies bauen: aus geschlossenen und aus offenen Konturen, mit demselben Feature. Es nennt das Ziel, das Prinzip, die Tabellen der Fälle und die Stufen des Umbaus. Wie der Code dokumentiert wird, steht in [doku-schreiben.md](doku-schreiben.md).

## Ziel

Extrude, Revolve, Sweep und Loft haben eine Ergebnisart: Solid oder Surface. Als Surface bewegt das Feature die Konturen seines Profils, offen oder geschlossen, und baut daraus Sheet Bodies. Es bleibt dasselbe Feature mit denselben Namen: Wer zwischen Solid und Surface umschaltet, behält die Referenzen auf die Seitenflächen.

Vorhanden ist bereits alles, was ein Sheet nach seiner Entstehung braucht: `BodyKind::Sheet`, der Namer für Randkanten, `BodyView.solid`, der Viewer, der Feature Tree, Mass Properties, Mirror. Es fehlt ein Feature, das ein Sheet erzeugt, und im Kernel ein Profil, das keine Face ist.

## Prinzip

### 1. Die Dimension des Profils bestimmt die Art des Ergebnisses

Ein Sweep ist das Produkt eines Profils mit einem Pfad: Jede Zelle des Ergebnisses ist das Produkt einer Zelle des Profils mit einer Zelle des Pfads.

| Profil | × Joint des Pfads | × Segment des Pfads |
|---|---|---|
| Vertex | Vertex (Kopie) | Edge (Side Edge) |
| Edge | Edge (Kopie) | Face (Side Face) |
| Face | Face (Cap an den Enden eines offenen Pfads) | das Volumen |

Ein Profil mit Face ergibt einen Solid, ein Profil nur aus Kurven ein Sheet. Es ist dasselbe Produkt und derselbe Code; dem Profil aus Kurven fehlt die dritte Zeile. Der Loft folgt derselben Regel mit seinen Sections statt eines bewegten Profils. Daraus folgt alles Weitere, ohne eigene Regel:

- **Keine Caps.** Ein Sheet hat an beiden Enden eines offenen Pfads Randkanten, die Kopien der Edges des Profils.
- **Was kein Segment bewegt, gehört nicht zum Ergebnis.** Eine Edge auf der Achse jedes Segments erzeugt keine Side Face; im Solid halten die Caps ihre Kopie, ohne Caps hält sie nichts. Dasselbe gilt für einen Vertex, dem keine Edge bleibt.
- **Jedes zusammenhängende Stück ist ein eigener Body.** Ein Sheet hat genau eine Shell. Zwei Konturen, oder eine Kontur, die an einer Edge auf der Achse zerfällt, ergeben mehrere Sheets, alle mit dem Namen `Body()` des Features; der Namer unterscheidet sie wie mehrere Tools eines Solids.
- **Orientierung wie die Side Faces des Solids.** Die Regel der Side Faces bleibt unverändert: Die Fläche des Profils liegt links der Kontur, gesehen von der Seite der Normale der Profilebene. Die Vorderseite eines Sheets zeigt also nach rechts der Laufrichtung. Für den Loop einer Region ist das von der Region weg, genau wie beim Solid, unabhängig von der Richtung des Sweeps.

### 2. Das Profil aus Kurven ist kein Body

Die Topologie kennt nur Solids und Sheets, keine Wire Bodies; das bleibt so. Das Profil aus Kurven kommt als Daten: Konturen in einer Ebene (`ProfileContour`: Segmente mit ihren Ecken, geschlossen oder offen), wie `planar_sheet` seine Loops bekommt. `curve_profile` legt daraus Vertices und Edges ohne Face und ohne Body in der World an (`CurveProfile`), die drei `*_curves` bilden das Produkt, und wer das Profil angelegt hat, entfernt es danach mit `remove_curve_profile`, so wie das Feature das Sheet eines Profils mit Face nach dem Sweep entfernt. Eine World mit Edges ohne Body ist nicht gültig; das Profil lebt deshalb nur innerhalb eines Features, zwischen zwei Operationen.

So bleiben die Zellen (`SweepCell`) und die Callbacks für Namen dieselben wie beim Profil mit Face: Die Edges des Profils tragen die Namen ihrer Entities, die Vertices an den Enden einer offenen Kontur die Namen ihrer Punkte, und ein Fehler nennt die Edges des Profils, solange es lebt.

### 3. Ein Feature, eine Ergebnisart

Jedes der vier Features hat ein Profil, eine Liste von Referenzen in der Reihenfolge der Auswahl, und statt `operation` ein `result`:

| `ProfileResult` | Referenzen des Profils | Bewegt wird | Ergebnis |
|---|---|---|---|
| `Solid(ToolOperation)` | Regionen | ihre Flächen (benachbarte vereinigt, wie bisher) | ein Tool pro Profil; `NewBody`, `Add`, `Remove`, `Intersect` wie bisher |
| `Surface` | Regionen und Kurven (Entities eines Sketches) | die Konturen: die Loops der Profile der Regionen (Außenkontur und Löcher) und die Ketten der Kurven | ein Sheet pro zusammenhängendem Stück, immer neue Bodies |

Eine Kurve umschließt keine Fläche: Im Profil eines Solids scheitert sie als Referenz der falschen Art (`ReferenceError::WrongKind`), es braucht dafür keine eigene Regel. Ein Surface hat kein Scope: Sheets mit anderen Bodies zu verbinden oder zu beschneiden sind eigene Werkzeuge (Knit, Trim), keine Ergebnisart. Die Reihenfolge des Profils zählt nur für den Loft, der sie als Reihenfolge seiner Sections liest; deshalb ist das Profil eine Liste und nicht eine Liste von Regionen neben einer Liste von Kurven.

So entsteht eine Kontur:

| Quelle | Kontur | Laufrichtung |
|---|---|---|
| Region | jeder Loop des Profils (`Sketch::profiles`): Stücke von Entities bis zu den Schnittpunkten | Außenkontur gegen den Uhrzeigersinn, Löcher im Uhrzeigersinn, wie beim Solid |
| Sketch Entity | ganze Entities, an gemeinsamen Endpunkten zu Ketten verbunden (`Sketch::paths`); drei Entities an einem Punkt sind ein Fehler (`SketchError::NotAChain`) | geschlossene Kette gegen den Uhrzeigersinn (dieselbe Seite wie der Loop einer Region); offene Kette wie `Sketch::paths` sie liefert: vom Ende der Entity mit dem kleinsten Namen |

Alle Regionen und Kurven eines Profils liegen in einem Sketch. Konturen dürfen sich überdecken oder kreuzen: Jede ist ein eigener Body, und Bodies sind voneinander unabhängig.

### 4. Namen

Die Namen hängen nur davon ab, was das Feature erzeugt. Side Faces heißen in beiden Ergebnisarten gleich.

| Zelle | Solid | Surface |
|---|---|---|
| Side Face | `Side(entity[, path entity])` | gleich |
| Cap | `Start(regions)`, `End(regions)` | entfällt |
| Kopie einer Edge am Anfang eines offenen Pfads | implizit (zwischen Side und Start) | `StartEdge(entity)` |
| Kopie einer Edge am Ende eines offenen Pfads | implizit (zwischen Side und End) | `EndEdge(entity)` |
| Kopie einer Edge an einem inneren Joint | implizit (zwischen zwei Side Faces) | gleich |
| Side Edge an einem Vertex zwischen zwei Edges | implizit (zwischen zwei Side Faces) | gleich |
| Side Edge am Ende einer offenen Kontur | kommt nicht vor | `SideEdge(sketch point[, path entity])` |
| Vertices | implizit | implizit (Faces und Randkanten, wie der Namer es schon tut) |

Die Tokens `StartEdge`, `EndEdge` und `SideEdge` gibt es bereits. Der Punkt des Sketches am Ende einer offenen Kontur unterscheidet die beiden Side Edges einer Kontur aus einer einzigen Entity.

## Fälle

### Extrude: Enden

Ein Sheet endet dort, wo sein Profil nach der Länge ankommt. Ein Ende, das den Tool Body beschneidet, bräuchte den Schnitt eines Sheets mit einer Fläche oder einem Body; den gibt es erst mit Trim.

| Ende | Solid | Surface |
|---|---|---|
| `Blind`, `Symmetric` | Länge | Länge |
| `UpToVertex` | Länge | Länge |
| `UpToFace`, Ebene parallel zum Sketch | Länge | Länge |
| `ThroughAll` | Länge aus der Box aller Bodies | gleich |
| `UpToFace`, geneigte Ebene oder gekrümmte Fläche | Tool an einem Sheet beschnitten | `ParameterError::EndTrimsSurface` |
| `UpToNext`, `UpToBody` | Tool an Bodies beschnitten | `ParameterError::EndTrimsSurface` |

Die UI bietet `UpToNext` und `UpToBody` für ein Surface nicht an. `UpToFace` bleibt wählbar, weil erst der Kernel weiß, ob die Fläche parallel liegt.

### Revolve und Sweep: das Profil an der Achse

| Lage | Solid | Surface |
|---|---|---|
| Profil auf beiden Seiten der Achse | `SweepError::CrossesAxis` | gleich |
| Edge auf der Achse | keine Side Face, eine Edge zwischen den Caps | fällt weg; die Kontur zerfällt dort |
| Vertex auf der Achse am Ende einer Kontur oder neben einer Edge auf der Achse | kein Side Edge, ein Vertex (Spitze, Pol) | gleich |
| Vertex auf der Achse zwischen zwei Edges neben der Achse | gültig, die Caps schließen den Körper | `SweepError::TouchesAxis`: das Sheet würde sich in einem Punkt berühren |

Der häufigste Fall, das halbe Profil einer Region, das eine Line auf der Achse schließt, ergibt damit als Surface die Rotationsfläche ohne die Line, z. B. eine geschlossene Kugel aus einem Halbkreis.

### Sweep

| Fall | Solid | Surface |
|---|---|---|
| Tool läuft durch sich selbst | Union der Stücke des Pfads, mit Warnung | `ParameterError::SurfaceCrossesItself`: die Union zweier Sheets gibt es nicht |
| geschlossener Pfad, Twist kein ganzer Umlauf | Union der zwei Hälften | `SweepError::TwistDoesNotClose` |
| Twist, der das Profil auf sich selbst abbildet | Band über mehrere Umläufe | gleich, solange die Edges ihre Richtung behalten; sonst `TwistDoesNotClose` (ein Möbiusband ist nicht orientierbar) |

### Loft

Eine Section ist wie bisher ein Sketch. Als Surface ist jede Section eine Kontur.

| Sections | Matching | Ergebnis |
|---|---|---|
| alle geschlossen (Regionen, oder je eine geschlossene Kette) | wie der Solid: über die Schwerpunkte der Flächen, die die Konturen umschließen | die Side Faces des Solids ohne Caps: ein Sheet für die Außenkontur, eines je Kette von Löchern |
| alle offen (je eine offene Kette) | Enden auf Enden, dazwischen wie die Bögen zwischen zwei Connections (`in_order`): gleich viele Stücke der Reihe nach, sonst nach dem Anteil der Bogenlänge | ein Sheet; die Side Edges an den Enden sind Randkanten |
| offen und geschlossen gemischt | | `ParameterError::SectionsOpenAndClosed` |
| mehrere Ketten in einer Section aus Kurven | | `ParameterError::SectionNotConnected` |

Für offene Sections gilt zusätzlich:

- **Schwerpunkt:** der Schwerpunkt der Kurve (nach Länge gewichtet) statt der Fläche; er ordnet und richtet nur, wie beim Solid.
- **Welches Ende der Anfang ist:** Section 0 läuft, wie ihre Kette läuft. Jede weitere läuft so, dass die Summe der Abstände einander entsprechender Enden (relativ zu den Schwerpunkten, quer zum Verlauf) kleiner ist als mit vertauschten Enden; sind beide innerhalb der Toleranz gleich, scheitert der Loft mit `LoftError::EndsAmbiguous`.
- **Guides und Connections** wirken wie beim Solid; ein Guide trifft jede Kontur einmal.

Die Schnittstelle des Lofts für Konturen (wie Start, Connections und Connectors eine Kontur adressieren) wird zu Beginn von Stufe 5 hier ergänzt.

## Schnittstellen

| Schicht | Änderung |
|---|---|
| `pm-operations` | `ProfileContour`, `CurveProfile`, `curve_profile`, `remove_curve_profile`; `extrude_curves`, `revolve_curves`, `sweep_curves` neben den drei Sweeps für Faces, auf demselben `product`; `SweepError::TouchesAxis`; das Aufteilen eines Sheets in Bodies nach Shells, gemeinsam mit dem Boolean |
| `pm-sketch` | `Sketch::contours`: die Konturen aus Regionen und Entities nach der Tabelle oben |
| `pm-features` | `ProfileResult` in `tool.rs`; Extrude, Revolve, Sweep, Loft bauen nach `result`; Reihenfolge der Referenzen: das Profil, die des Features, Scope |
| `pm-protocol`, `pm-api` | `FeatureSpec`: `profile` statt `regions`, `result` statt `operation`; neue Fehlercodes |
| Datei | die Variante `surface` der Operation; das Feld `regions` hält das Profil und behält seinen Namen. Ohne neue Version, ein älterer Kernel lehnt die unbekannte Variante ab |
| UI | Umschalter Solid/Surface auf den vier Seiten; als Surface nimmt das Feld des Profils Regionen und Kurven, der Abschnitt des Ergebnisses entfällt |

## Kosten

Wie der Solid: O(Objekte des Profils × Segmente des Pfads). Pro Segment einer Kontur kommen ein Vertex und eine Edge des Profils hinzu, die das Feature wieder entfernt; die Caps und ihre Lanes entfallen. Das Aufteilen in Bodies kostet einen Durchlauf über die Faces der World pro Aufruf.

## Stufen

1. **Operations:** das Profil aus Konturen im Produkt, die drei `*_curves`. Jeder Test prüft das Sheet gegen den Solid derselben Kontur: gleiche Side Faces.
2. **Sketch und Features:** `Sketch::contours`, `ProfileResult`, Extrude, Revolve, Sweep.
3. **API, Protokoll, Datei.**
4. **UI:** die Seiten von Extrude, Revolve, Sweep.
5. **Loft:** erst geschlossene Sections, dann offene; Feature, Protokoll und UI ziehen nach.

Jede Stufe hält main grün.

## Stand

Stufen 1 bis 4 sind gebaut: Extrude, Revolve und Sweep bauen Solids oder Sheets, vom Kernel bis zur Seite des Features. Offen ist Stufe 5, der Loft.

Was beim Bauen dazukam und aus dem Prinzip folgt, ohne eigene Regel:

- Side Faces auf derselben Fläche verschmelzen wie beim Solid (`merge_swept`), z. B. Boden und Decke eines Quadrats entlang einer Line und eines Bogens in derselben Ebene; die verschmolzene Face trägt beide Namen.
- Bei einer halben Umdrehung liegen die Kopien einer radialen Line am Anfang und am Ende auf einer Geraden; sie werden zu einer Edge mit beiden Namen.
- Der Fehler für ein Profil aus mehreren Sketches heißt jetzt `ProfileFromDifferentSketches` (vorher `RegionsFromDifferentSketches`), weil er auch Kurven betrifft.

Eine Abweichung vom abgenommenen Entwurf: Dort stand `Surface { curves }` neben den Regionen des Features. Zwei Listen verlieren aber die Reihenfolge, in der Regionen und Kurven gewählt wurden, und der Loft liest sie als Reihenfolge seiner Sections. Gebaut ist deshalb eine Liste `profile` und `Surface` ohne Daten (siehe Abschnitt 3).

## Nicht in diesem Umbau

- Trim, Knit, Thicken, Cut With Surface, Planar Surface: eigene Features auf dieser Grundlage.
- Enden eines Extrude, die ein Sheet beschneiden (siehe Tabelle).
- Ein Vertex auf der Achse zwischen zwei Edges neben der Achse: bräuchte einen Vertex je Fächer von Faces.
- STEP-Export von Sheets (`StepWriteError::NotSolid` bleibt).
