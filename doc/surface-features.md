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

**Nicht gebaut:** das gegenseitige Trimmen mehrerer Flächen mit Zusammenfügen (dazu fehlt Knit), ein Sketch als Werkzeug (heute: seine Kurven als Fläche extrudieren und daran trimmen) und die Wahl einzelner Stücke durch Anklicken; wer von mehreren Stücken einer Seite eines nicht will, löscht es mit Delete Body.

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
| Kontaktkurve eines Blends | der Blend: Stützflächen, Radius, Edge | die Blend-Fläche wird auf ein größeres Fenster erweitert (`BlendSurface::extended`): weitere Stücke ihrer Daten aus derselben Definition, C2 an die vorhandenen gefügt; die vorhandenen bleiben Bit für Bit |
| Randkante aus einem Schnitt auf einer gekrümmten Fläche, Spline | keine, die über ihre Daten hinausreicht | Fehler `EdgeEnds` |

In diesem Kernel sind die Daten jeder nicht analytischen Kurve ein Fit ihrer Definition. „Nach ihrer Definition wachsen“ heißt deshalb: weitere Daten aus derselben Definition rechnen, nie die vorhandenen Daten über ihr Ende hinaus auswerten oder verlängern. Die Edge behält dabei ihre Kurve und ihren Namen.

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


Nur so gibt das Verlängern nacheinander dasselbe wie das Verlängern in einem Zug. Und eine freie Seite wächst hier immer, bis sie den Abstand d von der gewählten Kante hat (5,590 im Beispiel), auch wenn am anderen Ende der Kante eine Edge im Inneren liegt; dort wächst sie in diesem Fall um d entlang sich selbst.

**Kosten:** Je Ende einer gewählten Kante eine Länge auf einer Kurve oder ein paar Newton-Schritte mit je einer Geodäte; je gewählter Kante eine Schar von Geodäten und ein Fit, einmal gerechnet. Eine Geodäte wird mit Schrittweitensteuerung integriert (ein Schritt, wo sie in der Parameterebene gerade ist; ein paar Dutzend über eine Blend-Fläche). Analytische Fälle (Gerade oder Kreis in einer Ebene, Mantellinie oder Kreis eines Zylinders) haben die neue Kante in geschlossener Form und sind Optimierungen, gegen den allgemeinen Fall getestet.

**Stand:** Gebaut sind alle Zeilen der Tabelle „Woher eine Edge ihr weiteres Stück bekommt“ bis auf die Kontaktkurve eines Blends.

- Line, Circle und Ellipse wachsen als sie selbst.
- Eine Edge zwischen zwei Faces auf einer Schnittkurve, deren Daten vor dem neuen Ende aufhören, wächst entlang des weiterverfolgten Schnitts ihrer beiden Flächen (`FaceAlgorithmsEdgeRef::continuation`, `extended_beyond`). Die Edge, ihr neues Stück und eine Grenze, die eine früher verlängerte Face dort schon hat, bekommen alle die gefügte Kurve (`EdgeMut::set_curve`): Die Stücke einer gewachsenen Edge tragen eine Kurve und verschmelzen wieder zu einer Edge. Je Edge und Ende wird der Schnitt einmal verfolgt, auch wenn beide Faces wachsen.
- Eine Randkante ohne Definition jenseits ihrer Daten scheitert sauber mit `EdgeEnds`.

**Offen, und ein Verstoß gegen die Regel:** die Kontaktkurve eines Blends jenseits ihres Fits. Der Fit der Kontaktkurve reicht nur über den Bereich, den die Verrundung angefordert hat (meist etwas über ihre Enden hinaus), aber er gibt sein Ende nicht an: Ein NURBS gilt als fortgesetzt, solange es niemand mit `EndOfData` begrenzt, und die Kontaktkurven werden nicht begrenzt. Innerhalb des Fits wächst die Edge nach ihrer Definition. Jenseits davon wächst sie heute entlang der Fortsetzung des Fits, also nicht entlang der Kontaktkurve. Die Operation nimmt das nur an, solange das neue Ende innerhalb der linearen Auflösung auf der Stützfläche liegt (im Report `202455` etwa 4 mm weit), und lehnt sonst ab, mit dem unpassenden Fehler `SidesDoNotMeet`. Der nächste Schritt: Die Kontaktkurven enden mit ihren Daten (`EndOfData`), und eine Kontakt-Edge bekommt ihr weiteres Stück aus dem Blend (`contact_pcurves` über ein größeres Fenster; `BlendSurface::extended`, wo auch dessen Daten enden), gefügt wie bei der Schnittkurve.

Was dieser Schritt kostet, hat ein Versuch gezeigt (die Fits der Kontaktkurven mit `EndOfData` begrenzt, sonst nichts; nicht übernommen). Von den 606 Part-Tests ändert sich bei 601 die Geometrie nicht, nur Zähler und der Hash (das Ende einer Kurve gehört zu ihren Daten). Drei Dinge hängen aber an der Fortsetzung des Fits und müssen mit umgebaut werden:

1. **Der Boolean.** Die Art eines Kontakts zwischen Kurve und Fläche (`contact_of`) folgt der Kurve „entlang ihrer ganzen Ausdehnung“ zu beiden Seiten des Punkts. Endet die Kurve dort mit ihren Daten, gilt die Konvention „durchstoßend“. Bei einer Tasche, deren Ecke im Vertex am Ende einer Kontaktkurve liegt (`bugs/pocket-in-a-side-face-up-to-the-end-of-the-round-along-a-spilled-foot-round`), wird aus einem berührenden Kontakt so ein durchstoßender, und der Boolean scheitert (`Internal.Inconsistent`). Die Frage nach dem Kontakt braucht dort die Fortsetzung der Kurve nach ihrer Definition, nicht die Konvention.
2. **Die Fortsetzung einer Kontakt-Edge.** `FaceAlgorithmsEdgeRef::continuation` kennt nur die Daten eines Schnitts (`Curve::Nurbs`), die ein Verfolger fortsetzt; ein tangentialer Kontakt lässt sich so nicht verfolgen. Die Kontakt-Edge braucht eine zweite Fortsetzung, die den Blend fragt, und `CurveContinuation::joined` muss außer C2-Quintiken auch ihre Fits fügen (oder die Edge bekommt den Fit über das größere Fenster).
3. **Eine Funktion für „die Edge jenseits ihres Vertex“.** Der Blend hat sie schon (`beyond_vertex`: die eigene Kurve, soweit sie reicht, sonst die gefügte Fortsetzung, je Edge einmal verfolgt). Extend Surface fragt dasselbe mit eigenem Code; beide sollen dieselbe Funktion nehmen.

Die Reports, an denen frühere Fassungen scheiterten, sind Regressionstests unter `kernel/parts/bugs/`: `report-184355` (die Schnittkante quer über einen Blend wandert in den Ausschnitt zurück, der Nachbar läuft an einem Ende weg), `report-184456` (ein Ring ohne geschlossene Form; die Fläche wächst um Länge mal Abstand, 47,650255 · 5), `report-192932` (zwei Faces und dann der Blend zwischen ihnen, nacheinander verlängert: vernäht, 29 statt 35 Edges, 24 / 250 / 67 ms statt 18 / 5 664 / 1 536 ms), `report-202331` (Ränder neben Faces, die schon weiter verlängert sind: Jede Face wird an die Grenze genäht, die der Nachbar dort hat) und `report-202455` (der Rand neben einer Schnittkurve, deren Daten am Rand enden: Die Edge wächst entlang des weiterverfolgten Schnitts). Die Flächen der letzten beiden sind Feature für Feature von Hand nachgerechnet (Halbscheibe, deren Durchmesser zwischen zwei wachsenden Kreisbögen wandert: h · R · cos(d / R) + R · d mit h = R · sin(d / R)). Dazu verlängert ein Test jede Randkante jedes Sheets aller Part-Tests einzeln um 1 und um 5 als Feature: Jede Verlängerung besteht die Prüfung am Ende des Features oder wird sauber abgelehnt.

**Schnittstellen:** `Surface::path` (ein Weg konstanter geodätischer Krümmung mit seiner Auffächerung, die Geodäte als Sonderfall), `Offsets` (die Punkte und Kurven im Abstand von einer Kurve auf einer Fläche, zwischen zwei Fußpunkten). `OperationsWorld::extend_edges(edges, distance)` plant alle neuen Grenzen, bevor es die World ändert. Das Feature `ExtendSurfaceFeature` (Token `ExtendSurface`) hält die Referenzen auf die Kanten und den Abstand; im Protokoll `FeatureSpec::ExtendSurface { edges, distance }`, in der Datei `extendSurface`. Die Fehler der Operation kommen als `Operation.Extend.*` mit der Kante oder der Face als Objekt, ein Abstand ≤ 0 als `Parameter.LengthNotPositive`. Die Seite steht nur auf dem Tab „Flächen“: ein Feld für die Kanten und der Abstand; die Vorschau liegt als Ghost über der Eingabe.

**Nicht gebaut:** die lineare Verlängerung (tangential, als neue Face), die Enden „bis Punkt“ und „bis Fläche“, das Verkürzen (negativer Abstand), das Mitnehmen tangential anschließender Kanten (Propagate), ein Maß zum Ziehen in der 3D-Ansicht. Und: Eine Randkante aus einem Schnitt merkt sich die Fläche nicht, die sie geschnitten hat; bis sie das tut, hat sie auf einer gekrümmten Fläche keine Definition jenseits ihres Endes (`EdgeEnds`).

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

- Knit, Thicken, Cut With Surface, Planar Surface: eigene Features auf dieser Grundlage.
- Enden eines Extrude, die ein Sheet beschneiden (siehe Tabelle).
- Ein Vertex auf der Achse zwischen zwei Edges neben der Achse: bräuchte einen Vertex je Fächer von Faces.
- STEP-Export von Sheets (`StepWriteError::NotSolid` bleibt).
- Ein Loft zwischen Kurven, die in einer Ebene liegen (`TooShort`): Der Verlauf des Lofts verlässt die Ebene jeder Section, wie beim Solid.
- Ein Loft durch geschlossene Ketten von Kurven ohne Fläche als Bezug, z. B. gemischt mit offenen (`SectionsOpenAndClosed`).
