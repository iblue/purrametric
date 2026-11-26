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

### Extrude: ein Solid endet an einem Sheet

Die Spalte „Solid“ oben gilt, gleich ob die Bodies am Ende Solids oder Sheets sind. **Regel:** Die Bodies des Endes zerschneiden das Tool; es bleiben die Stücke, die am Sketch beginnen, und sie enden an der ersten Face, die sie treffen.

| Body am Ende | zerschneidet ein Stück in | Folge |
|---|---|---|
| Solid | den Teil außerhalb und den Teil innerhalb | wie bisher |
| Sheet, das quer durch das ganze Stück reicht | den Teil vor ihm und den Teil hinter ihm | das Stück endet am Sheet |
| Sheet, dessen Rand im Stück liegt | nichts | neben dem Rand hat das Tool kein Ende: `ParameterError::EndNotReached` |
| Sheet, das das Stück nicht trifft | nichts, das Stück bleibt ganz | ohne Wirkung |

Solids schneiden zuerst, dann jedes Sheet einzeln. Ein Sheet, dessen Rand im verbliebenen Stück liegt, wartet, bis die anderen Sheets geschnitten haben: Der Teil mit seinem Rand kann hinter einem von ihnen liegen. Das Ergebnis hängt so nicht von der Reihenfolge ab, in der die Sheets gebaut wurden. `UpToNext` zählt alle Bodies des Zustands vor dem Feature, `UpToBody` den gewählten, Solid oder Sheet.

`UpToFace` auf eine gekrümmte Face schneidet das Tool an einem Sheet auf der Fläche der Face, die so weit verlängert wird, wie das Profil sie braucht. Die Fläche wird dafür über die Parameter der Face gesucht, vergrößert um die Reichweite des Tools als Schritt der Parameter (Länge durch die Geschwindigkeit der Fläche in der Mitte der Face). Parameter sind nicht überall Längen: Eine Loft-Fläche läuft quer zu ihren Sections von 0 bis 1.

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
| mehrere Ketten in einer Section aus Kurven, mehrere Profile aus Regionen, oder Regionen und Kurven in einer Section | | `ParameterError::SectionNotConnected` |

#### Geschlossene Sections (gebaut)

Eine Section ist, was das Profil von einem Sketch enthält: seine Regionen, die ein Profil mit seinen Löchern bilden, oder seine Kurven, die eine geschlossene Kette bilden. Die Kette ist der Loop der Region, die sie umschließt (gegen den Uhrzeigersinn, ohne Löcher); der Loft liest sie wie diesen. Deshalb adressieren Start, Connections, Guides und Connectors eine geschlossene Kontur unverändert: als den äußeren Loop des Profils der Section.

| Zelle | Name |
|---|---|
| Side Face | `Side(Entities…)` wie beim Solid: je Section die Entity des Stücks, dazu die Stücke der Guides |
| Kopie einer Edge der ersten Section | `StartEdge(Entity)`: Randkante, wo der Solid sein Cap hat |
| Kopie einer Edge der letzten Section | `EndEdge(Entity)` |
| Side Edges, Vertices | implizit |

Die Operation ist `loft_sheets`: der Loft des Solids ohne Caps, danach das Aufteilen des Sheets in Bodies nach Shells (`sheet_bodies`), weil die Kette der Außenkonturen und jede Kette von Löchern ohne Caps keine Edge teilen. `LoftError::Reverses` bleibt: Die Side Faces müssen die erste und die letzte Section zu einer Seite verlassen, denn daraus folgt, wo ihre Vorderseite liegt (weg von der umschlossenen Fläche, wie beim Solid).

#### Offene Sections

**Prinzip:** Eine offene Kette ist ein Bogen zwischen zwei Connections, die jede Section von sich aus hat: ihre beiden Enden. Der Loft matcht sie mit derselben Regel wie die Bögen eines Loops zwischen zwei Connections (`in_order`: gleich viele Stücke der Reihe nach, sonst nach dem Anteil der Bogenlänge); es fehlt nur der Bogen, der den Loop schließt. Eine Kette aus m Stücken hat deshalb m + 1 Side Edges, die erste und die letzte sind Randkanten.

- **Schwerpunkt:** der Schwerpunkt der Kurve (nach Länge gewichtet) statt der Fläche; er ordnet und richtet nur, wie beim Solid.
- **Welches Ende der Anfang ist:** Section 0 läuft, wie ihre Kette läuft. Jede weitere läuft in der zulässigen Richtung mit den kleinsten Kosten. Zulässig ist eine Richtung, in der die Punkte der Connections und Guides in derselben Reihenfolge entlang der Kette liegen wie in Section 0, die Enden eingeschlossen: Ein Punkt am Anfang bleibt am Anfang, einer am Ende am Ende. Die Kosten sind die Summe der Abstände einander entsprechender Enden zur Section davor (relativ zu den Schwerpunkten, quer zum Verlauf). Ist keine Richtung zulässig, scheitert der Loft mit `LoftError::ConnectionsCross`; sind beide zulässig und ihre Kosten innerhalb der Toleranz gleich, mit `LoftError::EndsAmbiguous`. Eine Connection oder ein Guide durch die Enden löst eine solche Mehrdeutigkeit also auf.
- **Verlauf:** wie beim Solid. Jede Section liegt sicher jenseits der Mindestgröße vor der Ebene der Section davor (`TooShort`), und ihre Ebene enthält den Verlauf nicht (`SectionAlongLoft`). Ein Loft zwischen Kurven in einer Ebene ist damit nicht abgedeckt.

| Frage | Regel | Folgt aus |
|---|---|---|
| Vorderseite des Sheets | rechts der Kette von Section 0, von der Normalen ihrer Ebene aus gesehen | Prinzip 1: dieselbe Regel wie bei Extrude, Revolve und Sweep einer offenen Kontur |
| Start | ohne Wirkung, wie bei einem Solid mit Connections: Die Kette beginnt an ihrem Ende. Er muss ein Eckpunkt seiner Section sein, sonst `StartNotOnSection` | die Enden sind Connections |
| Connection | Punkte auf der Kette, die sie dort schneiden; die Bögen zwischen Enden und Connections werden einzeln gematcht | wie beim Solid |
| Guide | trifft jede Kette einmal; ein Guide durch die Enden der Sections führt die Randkante | wie ein Guide an einer Connection des Solids |
| Connectors | je Side Edge ohne Guide; die beiden Randkanten erscheinen als feste Connectors ohne Griff: Ihre Punkte sind die Enden und lassen sich nicht verschieben | die Vorschau zeigt den Verlauf jeder Side Edge, die der Loft baut |
| Namen der Randkanten | `SideEdge(Punkte…)` nach den Punkten des Sketches an den Enden, je Section einer; wo die Joints eines Guides die Randkante teilen, dazu die Stücke der Guides wie bei der Side Face daneben | Tabelle der Namen in Abschnitt 4 |
| offen und geschlossen gemischt | `ParameterError::SectionsOpenAndClosed` | Tabelle oben |

Gebaut ist das im Matching und im Aufbau des Lofts in `pm-operations`: Eine Section ist ein Sheet oder ein Profil aus Kurven (`CurveProfile`), eine gematchte Kette trägt, ob sie geschlossen ist, und alles, was um den Loop herum zählt (Side Edges, glatte Übergänge, die Strecken der Guides zwischen scharfen Side Edges), zählt bei einer offenen Kette von Ende zu Ende. Die Operation ist `loft_curves`, die Side Edges für die Connectors liefert `loft_curve_rails`. Im Feature werden Sections aus offenen Ketten zu `CurveProfile` statt zu Sheets.

Eine Folge der Regel für den Anfang: Zwei Connections, deren Punkte auf einer Section in umgekehrter Reihenfolge liegen, kreuzen sich nicht, sondern drehen die Section um; erst ab drei Connections gibt es eine Reihenfolge, die keine Richtung zulässt.

## Schnittstellen

| Schicht | Änderung |
|---|---|
| `pm-geometry` | `CurveEval::length_moment`: Länge und erstes Moment eines Bogens, für den Schwerpunkt einer offenen Section |
| `pm-operations` | `ProfileContour`, `CurveProfile`, `curve_profile`, `remove_curve_profile`; `extrude_curves`, `revolve_curves`, `sweep_curves` neben den drei Sweeps für Faces, auf demselben `product`; `loft_sheets` und `loft_curves` neben `loft`, `loft_curve_rails` neben `loft_rails`, auf demselben Matching und Aufbau; `SweepError::TouchesAxis`, `LoftError::EndsAmbiguous`; das Aufteilen eines Sheets in Bodies nach Shells, gemeinsam mit dem Boolean |
| `pm-sketch` | `Sketch::contours`: die Konturen aus Regionen und Entities nach der Tabelle oben |
| `pm-features` | `ProfileResult` in `tool.rs`; Extrude, Revolve, Sweep, Loft bauen nach `result`; Reihenfolge der Referenzen: das Profil, die des Features, Scope |
| `pm-protocol`, `pm-api` | `FeatureSpec`: `profile` statt `regions`, `result` statt `operation`; neue Fehlercodes; die Connectors eines Lofts melden, ob die Umrisse geschlossen sind (`closed`) und welche Connectors fest sind (`fixed`) |
| Datei | die Variante `surface` der Operation; das Feld `regions` hält das Profil und behält seinen Namen. Ohne neue Version, ein älterer Kernel lehnt die unbekannte Variante ab |
| UI | Auswahl Solid/Surface auf den vier Seiten als Liste mit Icon und Text; als Surface nimmt das Feld des Profils Regionen und Kurven, der Abschnitt des Ergebnisses entfällt; feste Connectors eines offenen Lofts als Linie ohne Griff; der Tab „Flächen“ (siehe unten) |

### Der Tab „Flächen“

Der Command Toolbar hat neben „Features“ einen Tab „Flächen“ (Surfaces). **Regel:** Der Tab, auf dem der Anwender zuletzt gearbeitet hat (`featureTab`), sagt, was ein neues Feature baut: auf „Features“ Solids, auf „Flächen“ Sheets. Das gilt auch, während ein anderer Tab vorn ist (Sketch, Evaluate), und nach einem Sketch kehrt der Command Toolbar auf diesen Tab zurück.

Der Tab listet die Commands der Features, die mit Sheets arbeiten, dazu Sketch und Plane, auf denen sie aufbauen. Welche das sind, sagt jedes Feature-Modul selbst (`FeatureModule.tabs`: die Tabs, die seine Commands führen; ein Feature, das nur mit Sheets arbeitet, steht nur auf „Flächen“); geprüft ist es gegen den Kernel:

| Feature | Auf dem Tab | Mit Sheets | Neu auf dem Tab „Flächen“ |
|---|---|---|---|
| Sketch, Plane | ja | Grundlage; eine Plane liegt auch auf der planaren Face eines Sheets | wie auf „Features“ |
| Extrude, Revolve, Sweep, Loft | ja | bauen Sheets | Ergebnis „Fläche“; das Profil nimmt aus der Auswahl Regionen und Kurven, die kein anderes Feld nimmt (Achse, Pfad) |
| Mirror | ja | spiegelt Sheets, vereinigt sie aber nicht mit ihrem Bild (`NotSolid`) | ohne Vereinigen |
| Boolean | ja | schneidet einen Solid mit einem Sheet, ein Sheet mit einem Solid und ein Sheet mit einem Sheet; keine Vereinigung mit einem Sheet (`SheetOperands`) | Subtrahieren |
| Trim Surface | nur dort | trimmt Sheets an Bodies oder einer Ebene | |
| Extend Surface | nur dort | schiebt Randkanten von Sheets entlang ihrer Fläche nach außen | |
| Planar Surface | nur dort | baut aus geschlossenen Kurven in einer Ebene eine ebene Face | |
| Knit | nur dort | näht Sheets an gemeinsamen Randkanten zusammen; geschlossen wird daraus ein Solid | |
| Offset Surface | nur dort | baut aus Faces ein Sheet im Abstand | |
| Thicken | nur dort | macht aus einem Sheet einen Solid der Dicke | |
| Delete Face, Delete Body | ja | entfernen Faces und Bodies von Solids und Sheets | wie auf „Features“ |
| Fillet, Chamfer | nein | die Kante eines Sheets ist für den Blend nicht mannigfaltig (`NotManifold`) | |
| Hole | nein | der Scope nimmt nur Solids (`NotSolid`) | |

**Vorschau:** Eine Seite öffnet in dem Anzeigemodus, den ihr Modul für die Parameter nennt (`FeatureModule.defaultPreview`): „Ghost“ für alles, was Bodies der Eingabe ändert, „Full“ für Parameter, die Sheets bauen, denn Sheets sind neue Bodies und ändern keinen der Eingabe. Wechselt eine Änderung der Parameter diesen Modus (Solid ↔ Surface), übernimmt die Seite ihn; ein vom Anwender gewählter Modus bleibt, solange die Änderung den Standard nicht wechselt.

### Delete Face und Delete Body

Zwei eigene Features, beide auf den Tabs „Features“ und „Flächen“. Sie bauen nichts Neues: Jede Face, Edge und jeder Vertex, die bleiben, behalten ihren Namen.

**Regel für Delete Face:** Ein Body ohne eine seiner Faces umschließt kein Material mehr. Was von ihm bleibt, sind Sheets, eines je zusammenhängendem Stück seiner übrigen Faces.

| Body | Gelöschte Faces | Was bleibt |
|---|---|---|
| Solid oder Sheet | einige, der Rest hängt zusammen | der Body, als Sheet, unter seinem Namen |
| Solid oder Sheet | einige, der Rest zerfällt in Stücke ohne gemeinsame Edge | der Body und je weiterem Stück ein neues Sheet desselben Namens; am Ende des Features werden sie unterschieden |
| Solid oder Sheet | alle | nichts, der Body ist weg |

Edges, die nur die gelöschten Faces benutzt haben, gehen mit; Edges zwischen einer gelöschten und einer bleibenden Face bleiben als Randkanten des Sheets, unter dem Namen, den sie hatten. Die Operation ist `delete_faces` in `pm-operations`; die Topologie setzt dafür die Art eines Bodies um (`BodyMut::set_kind`).

**Delete Body** entfernt die gewählten Bodies, Solids oder Sheets, mit allem, was zu ihnen gehört. Die übrigen Bodies bleiben, wie sie sind; ein Part darf ohne Body zurückbleiben.

Beide Seiten öffnen mit der Vorschau „Full“: Sie nehmen nur weg, ein Ghost über der Eingabe hätte nichts zu zeigen. Nicht gebaut sind die Varianten, die das Loch wieder schließen (Delete and Patch, Delete and Fill).

### Trim Surface

Ein eigenes Feature, nur auf dem Tab „Flächen“. Es baut nichts Neues: Die Stücke behalten die Namen ihrer Faces, und das Werkzeug bleibt, wie es ist.

**Regel:** Ein Sheet hat kein Inneres; an seiner Stelle steht die Seite hinter ihm, von der seine Normalen wegzeigen. Damit ist Trimmen der Boolean, den der Kernel schon hat: Vom Sheet bleibt, was vor dem Werkzeug liegt (`Subtract`), oder was hinter ihm liegt (`Intersect`). Keine Face des Werkzeugs geht in das Ergebnis ein, denn ein Sheet hat kein Volumen, das sie schließen könnte.

| Werkzeug | „Vor dem Werkzeug“ (`front`) | „Hinter dem Werkzeug“ (`behind`) |
|---|---|---|
| Sheet | die Stücke auf der Seite, zu der seine Normalen zeigen | die Stücke auf der anderen Seite |
| Ebene (Base Plane, planare Face, Plane) | die Stücke auf der Seite ihrer Normalen | die Stücke auf der anderen Seite |
| Solid | die Stücke außerhalb | die Stücke innerhalb |

Die Ebene ist kein eigener Fall: Das Feature trimmt mit einem ebenen Sheet in ihr, das über die Box des Ziels auf jeder Seite um deren Diagonale hinausreicht.

Was ein Werkzeug mit dem Ziel macht, folgt aus derselben Regel:

| Lage des Werkzeugs zum Ziel | Ergebnis |
|---|---|
| schneidet es von Rand zu Rand oder in einer geschlossenen Kurve | die Stücke der gewählten Seite; liegen sie getrennt, je Stück ein Sheet desselben Namens |
| endet im Ziel: Sein Rand liegt in einer Face, die Schnittkette endet dort | Fehler `NotDividing`: Das Ziel hat dort keine Seite |
| liegt auf dem Ziel und ist kleiner als es | Fehler `NotDividing`: Was vom Ziel übrig wäre, liegt in der Fläche des Werkzeugs jenseits seines Rands |
| trifft das Ziel nicht, berührt nur seinen Rand oder liegt auf dem ganzen Ziel | Fehler `NothingTrimmed`: Das Sheet bliebe ganz oder ginge ganz |
| Ziel ist ein Solid | Fehler `NotSheet` |

Ein Stück des Ziels, das auf einem Sheet als Werkzeug liegt, zählt wie bei jedem Boolean: hinter dem Werkzeug, wo beide gleich orientiert sind, davor, wo sie einander zugewandt sind.

**Im Kernel:** `boolean` lässt ein Sheet als Werkzeug eines Sheets zu (vorher `SheetOperands`; der Fehler bleibt für die Vereinigung). Ob ein Sheet als Werkzeug ein Sheet teilt, sagt die Schnittkette, die in einer Face endet; ein Rand „im Material“ wie beim Solid gibt es nicht. `FaceAlgorithmsBodyRef::side` meldet „keine Seite“ für einen Punkt in der Fläche eines Sheets jenseits seines Rands, statt das als Bug zu werten. Das Feature ist `TrimSurfaceFeature` mit `targets`, `tool` (`Bodies` oder `Plane`) und `keep`; ob getrimmt wurde, liest es an einer neuen Edge unter denen, die der Boolean meldet.

**Auf der Seite** hat das Werkzeug ein Feld, gleich welcher Art es ist. Eine Base Plane oder eine Plane, die in dieses Feld gewählt wird, ist das Werkzeug: Die Wahl „Trimmen an“ muss dafür nicht vorher umgestellt werden, und das Feld bleibt aktiv. Eine Face steht für ihren Body, solange an Körpern getrimmt wird, und für ihre Ebene, sobald an einer Ebene getrimmt wird; nur dafür braucht es die Wahl. Eine Plane lässt sich auch im Feature Tree wählen, während eine Seite offen ist, wie eine Base Plane.

**Nicht gebaut:** das gegenseitige Trimmen mehrerer Flächen in einem Schritt (heute: einzeln trimmen und mit Knit zusammenfügen), ein Sketch als Werkzeug (heute: seine Kurven als Fläche extrudieren und daran trimmen) und die Wahl einzelner Stücke durch Anklicken; wer von mehreren Stücken einer Seite eines nicht will, löscht es mit Delete Body.

### Extend Surface

Ein eigenes Feature, nur auf dem Tab „Flächen“: Es schiebt Randkanten eines Sheets um einen Abstand d nach außen.

**Regel: Bewegt wird der Rand des Sheets. Die gewählte Kante wandert; alles, was schon da ist, wächst nach seiner eigenen Definition.**

1. **Jede Face wächst auf ihrer eigenen Fläche.** Jede Fläche ist auf ihrem ganzen natürlichen Bereich definiert (`domain`); es entsteht keine Face.
2. **Jede Edge, die an einem Ende der gewählten Kante endet, wächst entlang ihrer eigenen Kurve.** Ihr neues Ende ist der neue Vertex. Die Kurve ist ihre Definition, nicht eine Fortsetzung ihrer Daten; nichts wird extrapoliert.
3. **Die gewählte Kante ist die einzige neue Kurve.** Sie verbindet die neuen Vertices ihrer beiden Enden.

Woher eine Edge ihr weiteres Stück bekommt:

| Kurve der Edge | Ihre Definition | Jenseits ihres Endes |
|---|---|---|
| Line, Circle, Ellipse | sie selbst | dieselbe Kurve, nur ihr Bereich wächst; exakt |
| Kurve auf einer Fläche mit einer Line oder einem Circle in der Parameterebene | sie selbst | ebenso |
| Schnittkurve einer Edge zwischen zwei Faces | der Schnitt ihrer beiden Flächen | der Schnitt wird vom Ende der Daten aus weiter verfolgt und an die Kurve gefügt (`FaceAlgorithmsEdgeRef::continuation`, `extended_beyond`), wie es der Blend an einer Edge tut |
| Kontaktkurve eines Blends | der Blend: Stützflächen, Radius, Edge | die Blend-Fläche wird auf ein größeres Fenster erweitert (`BlendSurface::extended`), und die Kontaktkurve bekommt die Stücke über die neuen Daten, C2 an die vorhandenen gefügt |
| Randkante aus einem Schnitt auf einer gekrümmten Fläche, Spline | keine, die über ihre Daten hinausreicht | Fehler `EdgeEnds` |

In diesem Kernel sind die Daten jeder nicht analytischen Kurve und Fläche ein Fit ihrer Definition über ein Fenster. „Nach ihrer Definition wachsen“ heißt deshalb: Daten aus derselben Definition rechnen, nie die vorhandenen Daten über ihr Ende hinaus auswerten oder verlängern. Die Edge bleibt dabei dieselbe Edge mit ihrem Namen; ihre Daten sind danach die der Kurve über den längeren Bereich, die neuen Stücke C2 an die vorhandenen gefügt.

**Regel: Erst wachsen die Flächen, dann die Kurven auf ihnen.** Eine Kurve auf einer Fläche gibt es nur, wo die Fläche Daten hat. Braucht ein Wachstum eine Fläche jenseits des Fensters ihrer Daten, wird zuerst die Fläche aus ihrer Definition über ein größeres Fenster gerechnet, dann die Kurve auf ihr. Das gilt für jede Rolle, in der eine Fläche vorkommt:

| Rolle der Fläche | Was jenseits ihrer Daten geschieht |
|---|---|
| Fläche einer Face, die wächst | die Face bekommt dieselbe Fläche mit dem größeren Fenster (`FaceMut::set_surface`); eine Blend-Fläche rechnet dafür die Querschnitte der weiteren Chunks auf ihren Stützflächen (`BlendSurface::extended`) |
| Blend-Fläche, auf der eine Kontaktkurve wächst | ebenso; die Kontaktkurve liegt danach auf der Fläche mit dem größeren Fenster |
| Stützfläche eines Blends, der weiter gerechnet wird | analytische Flächen sind überall definiert; eine Stützfläche, deren eigene Daten enden (ein Blend auf einem Blend), endet den Blend dort: Sie wird nicht mit vergrößert (siehe „Nicht gebaut“) |
| Fläche, deren Definition endet (Pol, Faltung, kein Querschnitt mehr, Rand des Modellraums) | nichts: `SurfaceEnds` mit diesem Grund |

Das Fenster wird so lange vergrößert, bis die Daten das Wachstum tragen oder die Definition endet (`Surface::with_more_data`, je Schritt der nächste Chunk an jedem Ende, an dem die Daten vor der Definition enden); ein Chunk einer Blend-Fläche ist doppelt so lang wie der vor ihm, die Zahl der Schritte ist also logarithmisch im Abstand. Bekommt eine Edge ihre Kurve auf einem größeren Fenster der Fläche einer ihrer Faces, bekommt die Face diese Fläche (`Surface::with_data_of`): Eine Face hält immer die Fläche, die ihre Kurven trägt. Scheitert das Feature, haben die Faces wieder die Flächen von vorher.

**Die Kontaktkurven eines Blends sind C2-Quintiken auf den Knoten des Fits der Querschnitte.** Der Fit der Querschnitte ist ein Quintik-Spline, der die Kontaktpunkte auf den Stützflächen mitführt; die Kontaktkurve auf der Stützfläche ist dieser Spline selbst. Auf dem Blend ist die Kontaktkurve (u, v(u)) mit dem Platz v des Kontaktpunkts auf dem gefitteten Kreis; sie wird je Spanne des Fits als Quintik durch Wert, erste und zweite Ableitung von v an den beiden Enden der Spanne gelegt, und eine Spanne wird halbiert, wo die Quintik den Kontaktpunkt nicht innerhalb der Genauigkeit des Fits trifft. Jedes Stück hängt damit nur von der Definition in seiner Spanne ab, nicht vom Bereich, über den jemand die Kurve verlangt: Über einem größeren Fenster hat die Kurve dieselben Stücke und weitere dazu, wie die Daten eines Schnitts.

Die neuen Vertices folgen je Ende aus dem, was dort anschließt. Keiner wird gesucht: Jeder ist eine Länge auf einer bekannten Kurve oder eine lokale Lösung am alten Vertex.

| Was am Ende der gewählten Kante anschließt | Wie es wächst | Neuer Vertex |
|---|---|---|
| eine Edge im Inneren des Sheets (zwischen zwei Faces) | um die Länge d entlang ihrer Kurve, gleich ob eine ihrer Faces wächst oder beide | ihr neues Ende |
| eine Randkante, nicht gewählt, im Winkel | entlang ihrer Kurve, bis sie den Abstand d von der gewählten Kante hat | ihr neues Ende |
| eine Randkante, auch gewählt, in derselben Face, im Winkel | gar nicht; beide wandern | der Punkt, der von beiden den Abstand d hat (in der Ebene die Gehrung) |
| eine Randkante, auch gewählt, glatt anschließend | gar nicht; beide wandern | das Ende der Geodäte vom alten Vertex senkrecht zur Kante, Länge d |
| eine Kante, nicht gewählt, die glatt anschließt | gar nicht: Sie kann nicht zur Seite wachsen | das Ende dieser Geodäte; sie ist eine neue Kante, der alte Vertex bleibt |
| nichts: Die Kante ist ein Ring | | keiner; der neue Ring ist geschlossen |

**Die Edge im Inneren bleibt gemeinsam.** Wachsen beide Faces, ist ihr neues Stück die Edge zwischen ihnen. Wächst nur eine, ist es deren Randkante; wächst die andere später, wird sie an dieses Stück genäht, soweit es reicht, statt eine zweite Kante auf derselben Kurve zu bekommen. Ob zwei Faces in einem Feature oder nacheinander verlängert werden, gibt bei gleichem Abstand dasselbe vernähte Sheet.

**Der Abstand von der gewählten Kante** zählt entlang der Geodäten, die sie senkrecht verlassen. Jenseits eines Endes der Kante zählt er von dem Weg aus, der sie dort mit ihrer Richtung und ihrer geodätischen Krümmung fortsetzt: Eine Gerade läuft gerade weiter, ein Kreis als derselbe Kreis, und jede andere Kurve als der Kreis der Fläche, der an ihr Ende passt. Dieser Weg ist nur das Maß für die neue Kante, wo ein Nachbar von der Kante wegläuft; keine Edge wächst entlang ihm.

**Die gewählte Kante wandert als Ganzes.** Ihre neue Kurve läuft zwischen den Stellen der Kante, denen ihre beiden neuen Vertices gegenüberliegen (den Fußpunkten), in dem Abstand, den jeder von ihr hat; dazwischen ändert sich der Abstand im Verhältnis der durchlaufenen Länge der Kante. An einem Rand sind alle Abstände d, und die neue Kurve ist der Versatz der Kante um d, bei Bedarf über ihre Enden hinaus. Nur das neue Ende einer Edge im Inneren hat einen anderen Abstand, weil sie um ihre eigene Länge wächst: Zwischen ihm und dem anderen Ende läuft die neue Kante leicht schräg zum Versatz (bei einer Geraden in der Ebene als Gerade). Für einen Ring ist die neue Kurve geschlossen.

„Glatt“ heißt: Die Tangenten am Vertex weichen um weniger ab, als einen Punkt im Abstand d um die lineare Auflösung verschiebt.

Scheitern, immer als Fehler des Features, nie als halbes Ergebnis:

| Lage | Fehler |
|---|---|
| die Kante liegt zwischen zwei Faces | `NotBoundary` |
| eine Edge, die wachsen müsste, hat jenseits ihres Endes keine Definition: der Rand aus einem Schnitt auf einer gekrümmten Fläche, eine Spline | `EdgeEnds` mit der Edge |
| eine Randkante erreicht den Abstand nicht (sie läuft neben der gewählten Kante her), oder die neuen Vertices einer Kante überholen einander (die Seiten treffen sich vor dem Abstand) | `SidesDoNotMeet` |
| die Fläche endet vor dem Abstand: ein Pol, die Faltung eines NURBS jenseits seiner Knoten | `SurfaceEnds` |
| die neue Kante kreuzt sich selbst (der Abstand ist größer als der Krümmungsradius einer nach außen hohlen Kante), oder die Face läge auf sich selbst (einmal um eine periodische Fläche herum) | `CrossesItself` |

**Regel: Der neue Rand deckt keine Stelle der Fläche zweimal.** Eine Face, die wächst, bleibt eine Face: Ihr Rand ist danach der gültige Rand eines Stücks ihrer Fläche. Sonst lehnt das Feature mit `CrossesItself` ab. Geprüft wird an vier Stellen, von früh und billig zu vollständig; die ersten drei sind Schranken, die Arbeit sparen, die Regel selbst ist die letzte:

| Wann | Was gilt | Was es fängt |
|---|---|---|
| an den Ecken, vor jedem Fit | die verschobene Kante läuft zwischen ihren Füßen über höchstens eine Periode ihrer Kurve, wenn diese geschlossen ist | einen Nachbarn, der den Abstand erst nach mehr als einem Umlauf um die geschlossene Kurve erreicht: Die verschobene Kante läge über sich selbst |
| an der verschobenen Kurve | der Versatz ist an jeder Stützstelle regulär, die Geodäten haben sich nicht gekreuzt | einen Abstand jenseits des Krümmungsradius einer nach außen hohlen Kante |
| am geplanten Rand | jede Loop führt je periodischer Richtung der Fläche gar nicht oder genau einmal herum; eine Loop mit Seiten ist schmaler als die Periode | eine Face, die nach einem Umlauf um eine periodische Fläche auf sich selbst läge |
| an den gewachsenen Faces, bevor das Ergebnis gilt | die Prüfung, die am Ende jedes Features läuft, auf diese Faces beschränkt (`AnalysisWorld::check_faces`): jede Kurve auf ihrer Fläche, jeder Vertex an den Enden seiner Kurven, die Kurven jeder Loop in der Parameterebene verkettet, keine Loop auf einer anderen | jeden Rand, den die Prüfung am Ende des Features als Fehler des Kernels gemeldet hätte |

Scheitert eine der vier, hat die World den Stand von vor der Operation. Nicht geprüft wird ein Rand, der sich innerhalb einer Periode selbst kreuzt, ohne dass eine der vier Stellen es sieht: Die Prüfung am Ende eines Features schneidet die Kurven eines Randes nicht miteinander.


Nur so gibt das Verlängern nacheinander dasselbe wie das Verlängern in einem Zug. Und eine freie Seite wächst hier immer, bis sie den Abstand d von der gewählten Kante hat (5,590 im Beispiel), auch wenn am anderen Ende der Kante eine Edge im Inneren liegt; dort wächst sie in diesem Fall um d entlang sich selbst.

**Kosten:** Je Ende einer gewählten Kante eine Länge auf einer Kurve oder ein paar Newton-Schritte mit je einer Geodäte; je gewählter Kante eine Schar von Geodäten und ein Fit, einmal gerechnet. Eine Geodäte wird mit Schrittweitensteuerung integriert (ein Schritt, wo sie in der Parameterebene gerade ist; ein paar Dutzend über eine Blend-Fläche). Analytische Fälle (Gerade oder Kreis in einer Ebene, Mantellinie oder Kreis eines Zylinders) haben die neue Kante in geschlossener Form und sind Optimierungen, gegen den allgemeinen Fall getestet.

**Stand:** Gebaut sind alle Zeilen der Tabelle „Woher eine Edge ihr weiteres Stück bekommt“.

- Line, Circle und Ellipse wachsen als sie selbst.
- Eine Edge zwischen zwei Faces, deren Daten vor dem neuen Ende aufhören, wächst nach ihrer Definition. Die Edge nennt sie selbst (`FaceAlgorithmsEdgeRef::continuation`), und die Definition liefert die Kurve über den längeren Bereich (`Continuation::extended`):

  | Kurve der Edge | Definition | Wie die Daten wachsen |
  |---|---|---|
  | Daten eines Schnitts (`Curve::Nurbs`) | der Schnitt der Flächen ihrer beiden Faces | der Schnitt wird vom Ende der Daten aus weiter verfolgt und C2 an die Daten gefügt (`IntersectionContinuation`) |
  | Kontaktkurve eines Blends (Kurve auf der Blend-Fläche, die an beiden Enden ihrer Daten im Kontaktpunkt mit einer Stützfläche liegt, der Fläche der anderen Face) | der Blend | die Blend-Fläche wird auf das größere Fenster erweitert; die Kontaktkurve hat über den längeren Bereich die Stücke, die sie hatte, und die über den neuen Daten, C2 gefügt (`ContactContinuation`) |

- Die Edge, ihr neues Stück und eine Grenze, die eine früher verlängerte Face dort schon hat, bekommen alle diese eine Kurve (`EdgeMut::set_curve`): Die Stücke einer gewachsenen Edge tragen eine Kurve und verschmelzen wieder zu einer Edge. Wächst eine Edge an beiden Enden, wird sie am zweiten Ende von der Kurve aus erweitert, die sie am ersten bekommen hat; alle neuen Grenzen werden erst geplant, wenn jedes Wachstum bekannt ist.
- Eine Randkante ohne Definition jenseits ihrer Daten scheitert sauber mit `EdgeEnds`.

**Die Daten einer Kontaktkurve enden, wo ihr Fit endet.** Die Fits der Kontaktkurven (auf dem Blend und auf der Stützfläche) sind mit `EndOfData` begrenzt, wie die Daten eines Schnitts: Jenseits davon gibt es die Kurve nur aus ihrer Definition. Damit braucht jede Frage, die einer Kurve über ihr Ende hinaus folgt, die Definition statt der Daten:

| Frage | Wo | Jenseits des Endes der Daten |
|---|---|---|
| eine Edge wächst (Extend Surface, der Blend jenseits eines Vertex) | `FaceAlgorithmsEdgeRef::extended_beyond` | `Continuation::extended` |
| die Art des Kontakts einer Kurve mit einer Fläche an einem Punkt (durchstoßend oder berührend) | `intersect_surface_knowing`, für eine Edge `FaceAlgorithmsEdgeRef::intersect_surface` | die Kurve wird Stück für Stück entlang ihrer Fortsetzung verfolgt (`Continuation::beyond`), bis sie die Fläche verlassen hat |
| die Art des Kontakts zweier Kurven an einem Punkt | `intersect_curve_knowing`, für Edges `intersect_edge` und die Kreuzungen mit den Lanes einer Face | ebenso, für jede der beiden Kurven |

Ohne Fortsetzung endet eine Kurve mit ihren Daten, und es gilt wie bisher die Konvention (durchstoßend bzw. kreuzend). Die Fortsetzung wird erst gefragt, wenn ein Kontakt über ein Ende der Daten hinaus verfolgt wird; das trifft auch Edges auf Schnittkurven, deren Kontakt an einem Ende ihrer Daten vorher nach der Konvention entschieden wurde. Eine Tasche, deren Ecke im Vertex am Ende einer Kontaktkurve liegt (`bugs/pocket-in-a-side-face-up-to-the-end-of-the-round-along-a-spilled-foot-round`), hängt an beiden Kontaktfragen: Die Kontaktkurve berührt dort die Wand der Tasche und eine ihrer Kanten.

Grenzen: Die Schnittstücke eines laufenden Booleans und die Kurven eines Blend-Sheets, die noch keine Edges sind, werden nur so weit verfolgt, wie ihre Daten reichen (ihr Aufrufer nennt keine Fortsetzung). Die Kreuzungen einer Kurve mit den Lanes einer Face kennen nur die Fortsetzung der Lanes, nicht die der Kurve.

Die Reports, an denen frühere Fassungen scheiterten, sind Regressionstests unter `kernel/parts/bugs/`: `report-184355` (die Schnittkante quer über einen Blend wandert in den Ausschnitt zurück, der Nachbar läuft an einem Ende weg), `report-184456` (ein Ring ohne geschlossene Form; die Fläche wächst um Länge mal Abstand, 47,650255 · 5), `report-192932` (zwei Faces und dann der Blend zwischen ihnen, nacheinander verlängert: vernäht, 29 statt 35 Edges, 24 / 250 / 67 ms statt 18 / 5 664 / 1 536 ms), `report-202331` (Ränder neben Faces, die schon weiter verlängert sind: Jede Face wird an die Grenze genäht, die der Nachbar dort hat) und `report-202455` (der Rand neben einer Schnittkurve, deren Daten am Rand enden: Die Edge wächst entlang des weiterverfolgten Schnitts). Die Flächen der letzten beiden sind Feature für Feature von Hand nachgerechnet (Halbscheibe, deren Durchmesser zwischen zwei wachsenden Kreisbögen wandert: h · R · cos(d / R) + R · d mit h = R · sin(d / R)). Dazu verlängert ein Test jede Randkante jedes Sheets aller Part-Tests einzeln um 1 und um 5 als Feature: Jede Verlängerung besteht die Prüfung am Ende des Features oder wird sauber abgelehnt. In den drei Reports mit der Verrundung zwischen Zylinder und Torus (`192932`, `202331`, `202455`) wachsen die Kontaktkurven beim ersten Verlängern an beiden Enden über ihren Fit hinaus; seit sie dort dem Blend folgen statt der Fortsetzung des Fits, sind die Flächen um 0,0033 mm² kleiner (32 941,0743 statt 32 941,0776 im ersten), die Topologie ist dieselbe.

**Schnittstellen:** `Surface::path` (ein Weg konstanter geodätischer Krümmung mit seiner Auffächerung, die Geodäte als Sonderfall), `Offsets` (die Punkte und Kurven im Abstand von einer Kurve auf einer Fläche, zwischen zwei Fußpunkten). `OperationsWorld::extend_edges(edges, distance)` plant alle neuen Grenzen, bevor es die World ändert. Das Feature `ExtendSurfaceFeature` (Token `ExtendSurface`) hält die Referenzen auf die Kanten und den Abstand; im Protokoll `FeatureSpec::ExtendSurface { edges, distance }`, in der Datei `extendSurface`. Die Fehler der Operation kommen als `Operation.Extend.*` mit der Kante oder der Face als Objekt, ein Abstand ≤ 0 als `Parameter.LengthNotPositive`. Die Seite steht nur auf dem Tab „Flächen“: ein Feld für die Kanten und der Abstand; die Vorschau liegt als Ghost über der Eingabe.

**Nicht gebaut:** die lineare Verlängerung (tangential, als neue Face), die Enden „bis Punkt“ und „bis Fläche“, das Verkürzen (negativer Abstand), das Mitnehmen tangential anschließender Kanten (Propagate), ein Maß zum Ziehen in der 3D-Ansicht. Eine Randkante aus einem Schnitt merkt sich die Fläche nicht, die sie geschnitten hat; bis sie das tut, hat sie auf einer gekrümmten Fläche keine Definition jenseits ihres Endes (`EdgeEnds`). Grenzen beim Wachsen eines Blends:

- Eine Stützfläche, deren eigene Daten enden (ein Blend, der auf einem anderen Blend liegt), wird nicht mit vergrößert: Der Blend endet, wo ihre Daten enden.
- Läuft die verrundete Edge auf einer geschlossenen Kurve (z. B. der Schnitt zweier Zylinder), wächst der Blend nur, bis er sein eigenes anderes Ende erreicht (`Loop`).
- Eine Edge, die über das Ende ihrer Daten wächst, fragt ihre Definition nach dem Anderthalbfachen der Strecke, die sie bei der Geschwindigkeit ihres Endes braucht. Endet die Definition vor dieser Reichweite, aber nach dem Ziel, scheitert das Feature mit `EdgeEnds`, obwohl die Kurve gereicht hätte.
- Die Kontaktkurve auf dem Blend ist nur dort eine Quintik je Spanne, wo der Fit der Querschnitte die Kontaktpunkte genau genug mitführt und die Stützfläche eine Fläche ist. Sonst (Stützfläche ist eine Kurve, oder die mitgeführten Punkte reichen nicht) sind beide Kontaktkurven wie bisher kubische Fits durch die exakten Kontaktpunkte und werden beim Wachsen über den ganzen Bereich neu gefittet.
- Die Fläche wird an beiden Enden vergrößert, an denen ihre Daten enden, auch wenn die Face nur an einem wächst.

### Planar Surface

Ein eigenes Feature, nur auf dem Tab „Flächen“: Aus Kurven, die in einer Ebene liegen und sich schließen, wird eine ebene Face.

**Regel:** Gewählt wird die Grenze, nicht die Fläche. Die gewählten Kurven werden an gemeinsamen Endpunkten zu Ketten verbunden, gleich woher sie stammen; jede geschlossene Kette ist ein Loop. Alle Loops liegen in einer Ebene. Ein Loop, der in keinem anderen liegt, ist die Außenkontur einer Face; die Loops direkt in ihm sind ihre Löcher; ein Loop in einem Loch ist wieder eine Außenkontur. Jede Face ist ein eigenes Sheet.

Was gewählt werden kann:

| Gewählt | Trägt zur Grenze bei |
|---|---|
| Region eines Sketches | ihre Loops (Außenkontur und Löcher), wie im Profil eines Surface |
| Kurve eines Sketches (Entity) | die ganze Entity |
| Edge eines Bodies (Solid oder Sheet) | die Kurve der Edge zwischen ihren Vertices |

Kurven aus Sketch und Body dürfen gemischt werden: Eine Kette darf aus Edges eines Bodies und einer Linie eines Sketches bestehen, die sie schließt. Ein offener Sketch allein schließt nichts; er zählt nur zusammen mit den Edges, die ihn schließen.

| Lage | Ergebnis |
|---|---|
| eine geschlossene Kette in einer Ebene | eine Face, ein Sheet |
| geschlossene Ketten ineinander | die äußere mit denen direkt in ihr als Löchern; eine Kette in einem Loch ist eine weitere Face |
| geschlossene Ketten nebeneinander | je Kette eine Face, je Face ein Sheet desselben Namens |
| eine Kette bleibt offen (ein Ende ohne Anschluss) | Fehler `NotClosed` mit der Kurve am offenen Ende |
| drei Kurven an einem Punkt | Fehler `NotAChain`, wie bei `Sketch::paths` |
| zwei Kurven kreuzen oder berühren sich oder liegen aufeinander, anderswo als an einem gemeinsamen Ende | Fehler `Crosses` mit beiden; wer die Stücke bis zu den Schnittpunkten will, wählt die Regionen des Sketches |
| eine Kette umschließt keine Fläche | Fehler `NoArea` |
| die Kurven liegen nicht in einer Ebene | Fehler `NotPlanar` mit der ersten Kurve neben der Ebene |
| alle Kurven liegen auf einer Geraden, und kein gewählter Sketch gibt die Ebene | Fehler `NoPlane`: Sie legen keine Ebene fest |

**Die Ebene** ist die durch die gewählten Kurven: ihr Ursprung im ersten Punkt der ersten Kurve, ihre x-Achse zum entferntesten Punkt der Kurven, ihre Normale so, dass der Punkt, der am weitesten neben dieser Geraden liegt, auf der Seite der y-Achse liegt. Liegen alle Kurven in der Ebene eines gewählten Sketches, ist es genau diese, bei mehreren die des zuerst gewählten. Ein Sketch allein legt die Ebene nicht fest: Eine Linie liegt in vielen Ebenen, und die Sehne eines Bogens schließt ihn in der Ebene des Bogens, gleich auf welcher Ebene ihr Sketch liegt. Jede Kurve muss innerhalb ihrer Toleranz in der Ebene liegen (die Toleranz ihrer Edge, die lineare Auflösung für die Kurve eines Sketches).

**Die Enden:** Zwei Enden sind eine Ecke, wenn sie innerhalb der Summe der Toleranzen ihrer Kurven liegen, höchstens der größten Toleranz, die ein Vertex halten kann. Der Vertex bekommt den Abstand der beiden Enden als Toleranz.

**Die Orientierung** sagt, wer die Ebene der Face mit einer Seite kennt: ein Sketch in ihr, sonst eine Face an ihr, sonst nur die Kurven selbst.

| Gewählt | Ebene | Die Face zeigt |
|---|---|---|
| alle Kurven liegen in der Ebene eines gewählten Sketches, auch zusammen mit Edges | die des Sketches | entlang seiner Normalen |
| nur Edges | durch die Kurven | so, dass ihr Loop entgegen der Lane der ersten gewählten Edge läuft: Die neue Face setzt den Body dort mit gleicher Orientierung fort, wie ein Deckel |
| Edges und Kurven von Sketches, die in der Ebene keines der Sketches liegen, z. B. ein Bogen und seine Sehne aus einem Sketch auf einer anderen Ebene | durch die Kurven | wie mit Edges allein: entgegen der Lane der ersten gewählten Edge |
| nur Kurven von Sketches, die in der Ebene keines der Sketches liegen, z. B. Linien aus Sketches zweier Ebenen | durch die Kurven | entlang der Normalen der Ebene durch die Kurven |

**Das Ergebnis** ist immer ein neuer Body. Die Face wird nicht an die Bodies genäht, deren Edges gewählt wurden; das ist Knit.

**Namen:** der Body `Body()`, die Face `Face(Quellen der Außenkontur)`, jede Edge `Copy(Quelle)` nach der Entity des Sketches oder der Edge des Bodies, aus der sie stammt; die Vertices sind implizit. Die Edge trägt nicht den Namen der Quelle selbst: Zwei lebende Edges hätten sonst denselben Namen.

**Im Kernel:** `OperationsWorld::planar_faces(side, loops, curves, name)` bekommt die Loops der Regionen (`Sketch::profiles`, schon geschlossen, mit ihren Ecken) und die losen Kurven, und entscheidet alles, bevor es die World ändert: die Ebene (die erste der Ebenen der Sketches, in der alle Kurven liegen, sonst die durch die Kurven), die Ketten, die Kreuzungen (jedes Paar von Kurven, deren Boxen sich treffen, einmal geschnitten), die Laufrichtung jedes Loops am Vorzeichen seiner Fläche und die Schachtelung mit Strahlen von Punkten des inneren Loops. Die letzten beiden sind Geometrie einer Ebene und stehen in `pm-geometric-algorithms` (`PlanarLoop::signed_area`, `winding`, `probes`); die Regionen des Sketches nehmen dieselben Funktionen, statt eigener. Eine Kurve, die beweisbar in der Ebene liegt (`in_plane`), bekommt dort ihre exakte Kurve, jede andere einen Fit, dessen Abweichung in die Toleranz der Edge eingeht. Die Schritte sind auch die Reihenfolge der Fehler: Eine Kurve, die an ihren Stützpunkten neben der Ebene liegt, scheitert mit `NotPlanar`, bevor Ketten und Flächen geprüft werden; ein Loop ohne Fläche (`NoArea`) ist danach einer, der in seiner Ebene keine umschließt.

**Stand:** gebaut. Das Feature `PlanarSurfaceFeature` (Token `PlanarSurface`) hält die Referenzen der Grenze in der Reihenfolge der Auswahl; im Protokoll `FeatureSpec::PlanarSurface { boundary }`, in der Datei `planarSurface`. Es verbraucht die Sketches seiner Regionen und Kurven. Die Fehler der Operation kommen als `Operation.Planar.*` mit den Quellen als Objekten. Die Seite steht nur auf dem Tab „Flächen“ und hat ein Feld für die Grenze (Regionen, Kurven von Sketches, Edges); die Vorschau ist „Full“, weil ein neuer Body entsteht. Part-Tests unter `kernel/parts/planar/`: die Region eines Rechtecks, der Deckel auf dem Rand von vier Wänden, die Platte mit Loch aus Kurven, die Linie eines Sketches zusammen mit drei Edges; unter `kernel/parts/bugs/` der Bogen am Ende eines Sweeps mit seiner Sehne aus einem Sketch auf einer anderen Ebene.

**Nicht gebaut:** Eine einzelne Kurve, die sich selbst kreuzt, wird nicht erkannt: Geschnitten wird jede Kurve nur mit den anderen.

### Knit

Ein eigenes Feature, nur auf dem Tab „Flächen“: Sheets werden entlang ihrer gemeinsamen Randkanten zu einem Sheet vernäht; ist das Ergebnis geschlossen, kann es ein Solid werden.

**Regel:** Knit näht, was aufeinander liegt. Keine Face geht verloren und keine entsteht: Zwei Randkanten auf derselben Kurve werden eine Edge mit zwei Faces. Das Ergebnis ist ein Body: Jedes gewählte Sheet hängt danach mit den anderen zusammen. Eine Shell ohne Randkante schließt ein Volumen ein und kann ein Solid werden; ihre Normalen zeigen dann nach außen.

| Lage zweier Randkanten | Ergebnis |
|---|---|
| dieselbe Kurve über dieselbe Länge, innerhalb der Summe ihrer Toleranzen | eine Edge; ihre Vertices fallen zusammen |
| dieselbe Kurve, aber eine endet mitten auf der anderen | beide werden an den Vertices der anderen geteilt; das gemeinsame Stück wird eine Edge, der Rest bleibt Rand |
| sie berühren sich nur in einem Punkt | nichts wird dort verbunden: Vertices fallen nur an den Enden einer vernähten Edge zusammen |
| drei oder mehr Randkanten auf einer Kurve | Fehler `NonManifold`: Eine Edge hat höchstens zwei Faces |
| weiter auseinander als die Toleranz | sie bleiben Rand |

| Lage der Sheets | Ergebnis |
|---|---|
| alle hängen über gemeinsame Randkanten zusammen | ein Sheet: der Body des ersten gewählten, mit seinem Namen; die anderen gehen in ihm auf |
| eines teilt mit keinem anderen eine Randkante | Fehler `Apart` mit diesem Sheet; nichts wird vernäht |
| eines kreuzt ein anderes im Inneren einer Face, oder ein Rand endet im Inneren einer Face | Fehler `Crosses`: Das ist Trim, nicht Knit |
| die Faces an einer vernähten Edge sind entgegengesetzt orientiert | das später gewählte Sheet wird umgedreht, das erste behält seine Seite; lässt sich die Shell nicht einheitlich orientieren (ein Möbiusband), Fehler `NotOrientable` |
| das Ergebnis ist geschlossen, verlangt ist ein Solid | ein Solid; die Normalen zeigen nach außen |
| das Ergebnis hat noch einen Rand, verlangt ist ein Solid | Fehler `NotClosed` mit den Randkanten |
| ein einzelnes Sheet, das schon geschlossen ist, verlangt ist ein Solid | ein Solid |

**Das Ergebnis** wählt der Anwender: `Sheet` (nur vernähen) oder `Solid` (vernähen und schließen). `Solid` scheitert, statt stillschweigend ein Sheet zu liefern.

**Die Toleranz** ist die Summe der Toleranzen der beiden Kanten, wie überall im Kernel. Was dieser Kernel selbst baut (Planar Surface an den Edges eines Bodies, Trim, Extend), liegt nach Konstruktion aufeinander.

**Im Kernel:** `OperationsWorld::knit(sheets, solid)` läuft auf der Anordnung (`arrangement`), die auch der Boolean nimmt: ihre Tabelle der Paare von Objekten zweier Teilnehmer, das Stempeln, das Edges an den Vertices der anderen teilt und die Paare von Gegenstücken nennt, und das Verbinden der Paare (`join`). Jedes Sheet ist ein Teilnehmer; zwischen Stempeln und Verbinden steht keine Auswahl, weil jede Face bleibt. Der Boolean lässt die Vereinigung mit einem Sheet weiter nicht zu (`SheetOperands`): Nähen ist kein Boolean, weil nichts klassifiziert und nichts verworfen wird.

| Schritt | Was |
|---|---|
| 1 Treffen | die Tabelle der Anordnung, ein Teilnehmer je Sheet |
| 2 Kreuzen | nichts trifft sich im Inneren einer Face: keine Schnittkurve, keine Randkante in einer Face, keine Faces aufeinander, keine Berührung (`Crosses`) |
| 3 Zusammenhang | jedes Sheet teilt eine Edge mit den anderen, direkt oder über andere (`Apart`) |
| 4 Teilen | Edges an den Vertices der anderen geteilt, die Paare der Gegenstücke |
| 5 Drehen | keine Kurve trägt mehr als zwei Edges (`NonManifold`); Sheets so gedreht, dass die Lanes jedes Paars gegeneinander laufen, vom ersten Sheet aus (`NotOrientable`) |
| 6 Verbinden | die Paare verbunden; die Edge des früher gewählten Sheets bleibt, mit ihrem Namen |
| 7 Ein Body | alle Faces im Body des ersten Sheets, die anderen Bodies entfernt |
| 8 Ein Solid | wo verlangt: keine Randkante bleibt (`NotClosed`), die Normalen zeigen nach außen |

Bis Schritt 3 bleibt die World unverändert; ab Schritt 4 ist sie geändert, und ein Fehler überlässt sie dem Feature, das seinen Zustand dann verwirft. Dazu kommen die Fehler der Anordnung mit denselben Codes wie beim Boolean: `IntersectionFailed`, `ToleranceExceeded`, `BelowMinimumSize`, `SeamedRing`.

Eine Korrektur an der Anordnung kam beim Bauen dazu: Beim Stempeln bekam jeder Teilnehmer an jeder benutzten Gruppe einen Vertex. Mit zwei Teilnehmern ist das dasselbe wie „jeder, der dort beteiligt ist“; mit mehr blieben Vertices ohne Edges übrig. Jetzt bekommt ein Teilnehmer einen Vertex nur dort, wo ein Event der Gruppe auf ihm liegt.

**Stand:** gebaut. Das Feature `KnitFeature` (Token `Knit`) hält die Referenzen der Sheets in der Reihenfolge der Auswahl und das Ergebnis (`KnitResult::Sheet` oder `Solid`); im Protokoll `FeatureSpec::Knit { bodies, result }`, in der Datei `knit`. Ein Solid unter den gewählten Bodies ist `Parameter.NotSheet`; die Fehler der Operation kommen als `Operation.Knit.*` mit dem Sheet, den Faces oder den Edges als Objekten. Die Seite steht nur auf dem Tab „Flächen“: ein Feld für die Flächenkörper (je über eine Face gewählt) und die Wahl des Ergebnisses, die mit „Volumenkörper“ beginnt. Part-Tests unter `kernel/parts/knit/`: Wände, Boden und Deckel als Solid (Volumen 2000), Wände und Boden als Sheet, dieselben als Solid (scheitert mit `NotClosed`), ein Boden über der halben Grundfläche (die langen Randkanten werden geteilt: 15 Edges, 10 Vertices).

**Nicht geplant in diesem Schritt:** eine einstellbare Toleranz für Lücken in importierter Geometrie, das Verschmelzen von Faces auf derselben Fläche (`merge_faces_along` gibt es; die Faces behalten hier ihre Namen), mehrere geschlossene Shells ineinander (Hohlraum).

### Offset Surface und Thicken

Zwei Features auf einer Operation: Der **Skin** eines Verbunds von Faces ist sein Offset um einen Abstand d entlang der Normalen der Faces (d > 0 zur Vorderseite, d < 0 nach hinten). Offset Surface baut einen Skin als neues Sheet; Thicken baut den Solid zwischen zwei Skins eines Sheets.

**Regel des Skins: Der Offset behält die Topologie und ersetzt die Geometrie.**

1. **Jede Face liegt auf dem Offset ihrer Fläche,** der Fläche der Punkte S(u, v) + d · n(u, v). Er hat die Parameter der Fläche, sodass ein Punkt der Face und sein Bild dieselben Parameter haben (bis auf eine feste Verschiebung, z. B. entlang der Achse eines Kegels).
2. **Jede Edge liegt dort, wo sich die Offsets ihrer Faces treffen.**
3. **Jeder Vertex liegt dort, wo sich seine Edges treffen.**

Was nicht aufgeht, scheitert; die Topologie ändert sich nie (keine Face verschwindet, keine entsteht).

| Edge | Neue Kurve |
|---|---|
| Randkante (eine Face) | ihr Bild: die Kurve mit derselben Kurve in der Parameterebene auf dem Offset der Fläche |
| glatte Edge zwischen zwei Faces (ihre Normalen stimmen entlang der Edge überein) | ihr Bild; es ist auf beiden Offsets dasselbe |
| scharfe Edge | die Schnittkurve der beiden Offset-Flächen: Zur konvexen Seite wachsen die Faces bis zu ihr (Gehrung), zur konkaven werden sie an ihr gekürzt |

„Glatt“ heißt wie beim Verlängern: Die Normalen weichen um weniger ab, als einen Punkt im Abstand d um die lineare Auflösung verschiebt.

| Vertex | Neuer Punkt |
|---|---|
| alle seine Faces haben dort dieselbe Normale (eine Face, oder nur glatte Edges) | sein Bild P + d · n |
| sonst | der gemeinsame Punkt seiner neuen Edges: Das Paar, das sich am steilsten trifft, bestimmt ihn; jede weitere Edge muss durch ihn laufen |

Eine Edge, die an ihrem Vertex über ihr altes Ende hinaus muss (die Randkanten am Ende einer Falte zur konvexen Seite), läuft auf ihrer Kurve weiter; die Suche nach dem Treffpunkt ist die des Verlängerns (eine Reichweite, die wächst, bis sich die Kurven treffen oder eine endet).

| Lage | Fehler |
|---|---|
| der Abstand erreicht einen Krümmungsmittelpunkt der Fläche: ein Zylinder vom Radius 20 um 25 nach innen, der Brennabstand einer Freiformfläche | `SurfaceEnds` mit der Face |
| eine Face oder Edge behielte keine Ausdehnung oder kehrte sich um: die mittlere von drei Wänden, 20 breit, um 12 von beiden Seiten gekürzt | `Collapses` mit der Edge |
| die neuen Edges eines Vertex treffen sich nicht in einem Punkt: Dort müsste eine Edge oder Face entstehen | `VertexSplits` mit dem Vertex |
| zwei Offset-Flächen einer scharfen Edge schneiden sich nicht bei der Edge, oder ihre Schnittkurve lässt sich nicht bestimmen | `EdgeLost` mit der Edge |

**Der Offset einer Fläche:** Ebene, Zylinder, Kegel, Kugel und Torus haben einen Offset derselben Art (exakt). Jede andere Fläche (NURBS, Extrusion, Sweep, Loft, Blend) bekommt einen Fit: ein NURBS mit den Parametern der Fläche, das S + d · n über dem Bereich der Face in der Parameterebene (um die Reichweite vergrößert) innerhalb der Genauigkeit eines Fits trifft; seine Abweichung geht in die Toleranz der Edges ein. Das ist der allgemeine Fall, die analytischen sind Optimierungen und werden gegen ihn getestet.

**Regel des Thicken: Der Solid zwischen zwei Skins eines Sheets,** dem Skin um +`front` und dem um −`behind` (ein Skin um 0 ist das Sheet selbst), **geschlossen durch eine Seitenfläche je Randkante:** die Regelfläche, die die Normale der Face entlang der Kante überstreicht, C(t) + s · n(t).

| Wo | Was entsteht |
|---|---|
| Face des Sheets | zwei Faces, eine je Skin; die hintere ist umgekehrt orientiert. Bei einem Skin um 0 ist es die Face des Sheets selbst unter ihrem Namen |
| Randkante | eine Seitenfläche zwischen ihren beiden Bildern |
| Vertex des Rands | eine Kante zwischen seinen beiden Bildern: die Strecke zwischen ihnen. Sie liegt auf beiden angrenzenden Seitenflächen, sonst scheitert der Thicken (`SidesDoNotClose`) |
| Edge im Inneren, Vertex im Inneren | nichts Eigenes: Sie kommen in beiden Skins vor |

Seitenflächen, die nebeneinander auf einer Fläche liegen (die beiden Enden einer Falte in einer Ebene), verschmelzen wie bei jedem Feature (`merge_faces_along`).

**Die Seitenfläche** ist als allgemeiner Fall ein Fit der Regelfläche. Optimierungen, jede gegen die Regelfläche gemessen und nur genommen, wenn sie sie trifft: die Ebene (eine Gerade auf einer ebenen Face; ein Kreis oder eine Mantellinie eines Zylinders), die Extrusion der Kante entlang der Normalen (jede Kante einer ebenen Face) und die Rotationsfläche (ein Kreis, mit dem sich die Normale dreht: Kegel, Zylinder, Ebene).

**Das Sheet wird verbraucht:** Der Solid tritt an seine Stelle und trägt seinen Namen. Die Faces eines Skins um 0 behalten ihre Namen; die Faces der anderen Skins, die Seitenflächen und alle neuen Edges und Vertices bekommen ihre Namen am Ende des Features.

| Seite | `front` | `behind` |
|---|---|---|
| Vorderseite (`front`) | t | 0 |
| Rückseite (`behind`) | 0 | t |
| beide (`both`) | t | t |

**Im Kernel (der Skin):** `GeometricAlgorithmsSurface::offset(distance, region)` gibt den Offset einer Fläche mit der Verschiebung in der Parameterebene und der Abweichung eines Fits; die analytischen Formen sind gegen den Fit getestet. `OperationsWorld::offset_faces(faces, distance, name)` plant die neue Geometrie aller Objekte, bevor es die World ändert, und baut dann ein neues Sheet mit derselben Topologie:

| Schritt | Was |
|---|---|
| 1 Faces | je Face der Offset ihrer Fläche über ihren Bereich, vergrößert um die längste Gehrung an ihren scharfen Edges (d · tan(θ / 2) für den Winkel θ zwischen den Normalen) (`SurfaceEnds`) |
| 2 Edges | Bild oder Schnittkurve nach der Tabelle oben. Das Bild ist die Kurve auf dem Offset mit der verschobenen Kurve in der Parameterebene; auf einer Ebene die verschobene Kurve, für eine Line und einen Circle dieselbe Art, gegen die Kurve auf dem Offset gemessen. Die Schnittkurve ist der Zweig des Schnitts der beiden Offsets, der der Gehrung in der Mitte der Edge am nächsten liegt, höchstens d davon entfernt (`EdgeLost`) |
| 3 Vertices | Bild, wo alle Normalen übereinstimmen; sonst der Punkt, an dem sich die neuen Kurven der beiden steilsten Edges am nächsten kommen, gesucht entlang beider über eine Reichweite, die sich verdoppelt, bis sie sich treffen (von d bis 32 · d); jede weitere Edge muss ihn innerhalb ihrer Toleranz treffen (`VertexSplits`) |
| 4 Bereiche | je Edge der Bereich zwischen ihren neuen Vertices in der Richtung der alten Edge; überholen sie sich oder bleibt keine Länge, `Collapses`; endet eine Kurve davor, `EdgeLost` |

Eine als glatt gespeicherte Edge gilt als glatt; sonst entscheiden die Normalen an fünf Stellen der Edge. Wo eine Falte schräg auf den Rand trifft, treffen die Bilder der beiden Randkanten die neue Falte an zwei verschiedenen Stellen: Dort entsteht eine Edge, ebenso wie bei vier Faces an einem Vertex, deren Offsets keinen gemeinsamen Punkt haben; die Regel steht in [hollow.md](hollow.md#vertices-die-sich-teilen). Thicken scheitert an einer solchen Ecke noch mit `VertexSplits`. Der Skin versetzt einen Loft, der über den Bereich der Face hinaus geradeaus weiterläuft ([hollow.md](hollow.md#verl%C3%A4ngerung-des-lofts)).

**Stand Offset Surface:** gebaut. Das Feature `OffsetSurfaceFeature` (Token `OffsetSurface`) hält die Referenzen der Faces (von Sheets oder Solids), den Abstand (> 0) und `flip` (hinter den Faces statt auf ihrer Vorderseite); im Protokoll `FeatureSpec::OffsetSurface { faces, distance, flip }`, in der Datei `offsetSurface`. Faces ohne gemeinsame Edge werden getrennte Sheets, eines je zusammenhängendem Stück; jedes heißt `Body()`, jede Face `Face(Quelle)`; Edges und Vertices bekommen ihre Namen am Ende des Features. Fehler: `Parameter.LengthNotPositive` und `Operation.Offset.{SurfaceEnds, Collapses, VertexSplits, EdgeLost}` mit der Face, der Edge oder dem Vertex. Die Seite steht nur auf dem Tab „Flächen“: ein Feld für die Faces, der Abstand und die Richtung. Part-Tests unter `kernel/parts/offset/`: die sechs Faces eines Blocks von 20 × 10 × 10 um 2 nach außen (ein Kasten von 24 × 14 × 14, 1736 mm²) und nach innen (16 × 6 × 6, 456 mm²), um 6 nach innen (`Collapses`), die vier Wände einer offenen Box nach außen (760 mm²) und nach innen (440 mm²).

**Im Kernel (Thicken):** `OperationsWorld::thicken(sheet, front, behind, name)` plant beide Skins und jede Seitenfläche, bevor es die World ändert. Dann baut es die Skins (ein Skin um 0 ist das Sheet selbst), dreht die hintere Lage um (`reverse_shell`), legt alle Faces in einen neuen Solid mit dem Namen des Sheets und fügt je Randkante die Seitenfläche und je Vertex des Rands die Strecke zwischen seinen beiden Bildern ein. Das Sheet und die Bodies der Skins verschwinden.

Die Seitenfläche einer Randkante ist der erste Kandidat, auf dem die beiden Bilder der Kante und die Strecken an ihren Vertices innerhalb der Toleranz liegen und der die Regelfläche C(t) + s · n(t) an 5 × 5 Stellen trifft:

| Kandidat | Wann er die Regelfläche ist |
|---|---|
| die Ebene durch die Tangente der Kante und die Normale in ihrer Mitte | eine Gerade auf einer ebenen Face; ein Kreis oder eine Mantellinie eines Zylinders; ein Meridian einer Kugel |
| der Zylinder oder der Kegel um die Achse eines Kreises | die Normale läuft entlang der Achse (der Rand einer ebenen Scheibe) oder dreht sich geneigt mit dem Kreis (ein Breitenkreis einer Kugel oder eines Kegels) |
| die Extrusion der Kante entlang der Normalen | die Normale ist entlang der Kante dieselbe: jede Kante einer ebenen Face |
| der Fit der Regelfläche | immer; der allgemeine Fall |

Liegen die Bilder auf einem Kandidaten, die Strecke an einem Vertex aber auf keinem, ist das `SidesDoNotClose` mit dem Vertex; trägt kein Kandidat die Bilder, oder beginnt und endet die Randkante am selben Vertex, `SideFails` mit der Kante. Die Fehler eines Skins kommen als die des Thicken. Die Seitenflächen, die nebeneinander auf einer Fläche liegen, verschmilzt das Feature nach der Operation (`merge_faces_along` entlang der Strecken an den Vertices).

**Stand Thicken:** gebaut. Das Feature `ThickenFeature` (Token `Thicken`) hält die Referenzen der Sheets, die Dicke (> 0) und die Seite (`ThickenSide::Front`, `Behind`, `Both`); im Protokoll `FeatureSpec::Thicken { bodies, thickness, side }`, in der Datei `thicken`. Der Solid trägt den Namen seines Sheets; die Faces auf einem neuen Skin heißen `Front(Quelle)` und `Back(Quelle)`, die Seitenflächen `Side(Randkante)`. Fehler: `Parameter.LengthNotPositive`, `Parameter.NotSheet` und `Operation.Thicken.{SurfaceEnds, Collapses, VertexSplits, EdgeLost, SidesDoNotClose, SideFails}`. Die Seite steht nur auf dem Tab „Flächen“: ein Feld für die Flächenkörper (je über eine Face gewählt), die Dicke und die Seite. Part-Tests unter `kernel/parts/thicken/`: die vier Wände einer offenen Box um 2 vorn (1360 mm³), hinten (1040 mm³) und auf beiden Seiten (2400 mm³), je zehn Faces, und um 6 hinten (`Collapses`). Die Tests der Operation rechnen die zwei Wände im rechten Winkel aus der Beobachtung unten nach (3870, 3330 und 7200 mm³, acht Faces), ein Rohr, eine Scheibe und ein Stück einer Kugel.

**Nicht gebaut:** ein Offset, der die Topologie ändert (eine Face verschwindet, an einem Vertex entsteht eine Edge), gekrümmte Kanten zwischen zwei Seitenflächen am Ende einer Falte, der Offset eines ganzen Solids (Shell) und das Vereinigen des Thicken mit vorhandenen Solids (dafür gibt es den Boolean).

## Kosten

Wie der Solid: O(Objekte des Profils × Segmente des Pfads). Pro Segment einer Kontur kommen ein Vertex und eine Edge des Profils hinzu, die das Feature wieder entfernt; die Caps und ihre Lanes entfallen. Das Aufteilen in Bodies kostet einen Durchlauf über die Faces der World pro Aufruf.

## Stufen

1. **Operations:** das Profil aus Konturen im Produkt, die drei `*_curves`. Jeder Test prüft das Sheet gegen den Solid derselben Kontur: gleiche Side Faces.
2. **Sketch und Features:** `Sketch::contours`, `ProfileResult`, Extrude, Revolve, Sweep.
3. **API, Protokoll, Datei.**
4. **UI:** die Seiten von Extrude, Revolve, Sweep.
5. **Loft:** erst geschlossene Sections (5a), dann offene (5b); Feature, Protokoll und UI ziehen nach.

Jede Stufe hält main grün.

## Stand

Alle Stufen sind gebaut: Extrude, Revolve, Sweep und Loft bauen Solids oder Sheets aus offenen und geschlossenen Konturen, vom Kernel bis zur Seite des Features.

Was beim Bauen dazukam und aus dem Prinzip folgt, ohne eigene Regel:

- Side Faces auf derselben Fläche verschmelzen wie beim Solid (`merge_swept`), z. B. Boden und Decke eines Quadrats entlang einer Line und eines Bogens in derselben Ebene; die verschmolzene Face trägt beide Namen.
- Bei einer halben Umdrehung liegen die Kopien einer radialen Line am Anfang und am Ende auf einer Geraden; sie werden zu einer Edge mit beiden Namen.
- Der Fehler für ein Profil aus mehreren Sketches heißt jetzt `ProfileFromDifferentSketches` (vorher `RegionsFromDifferentSketches`), weil er auch Kurven betrifft.
- Das Profil eines Features wird an einer Stelle je Sketch aufgelöst (`resolve_profiles`): eine Gruppe für ein Profil, das gesweept wird, eine je Section für den Loft.

Eine Abweichung vom abgenommenen Entwurf: Dort stand `Surface { curves }` neben den Regionen des Features. Zwei Listen verlieren aber die Reihenfolge, in der Regionen und Kurven gewählt wurden, und der Loft liest sie als Reihenfolge seiner Sections. Gebaut ist deshalb eine Liste `profile` und `Surface` ohne Daten (siehe Abschnitt 3).

## Nicht in diesem Umbau

- Cut With Surface: ein eigenes Feature auf dieser Grundlage. Planar Surface, Knit, Offset Surface und Thicken sind gebaut (siehe oben).
- Enden eines Extrude, die ein Sheet beschneiden (siehe Tabelle).
- Ein Vertex auf der Achse zwischen zwei Edges neben der Achse: bräuchte einen Vertex je Fächer von Faces.
- STEP-Export von Sheets (`StepWriteError::NotSolid` bleibt).
- Ein Loft zwischen Kurven, die in einer Ebene liegen (`TooShort`): Der Verlauf des Lofts verlässt die Ebene jeder Section, wie beim Solid.
- Ein Loft durch geschlossene Ketten von Kurven ohne Fläche als Bezug, z. B. gemischt mit offenen (`SectionsOpenAndClosed`).
