# Operationen

Name im Code: `Operations`. Operationen erzeugen und verändern Bodies in einer [World](topologie.md#world). Sie bekommen alles als fertige Parameter und kennen weder Feature-Historie noch Referenzen (siehe [Schichtenmodell](schichtenmodell.md#operationen)). Sie sind `!`-Methoden der World (als [Extensions](pseudocode.md#extensions)): Sie bekommen IDs, schreiben in die World und geben die IDs der neuen Objekte zurück. Die World, auf der sie laufen, ist die Arbeitskopie des Features; der Eingangszustand bleibt unverändert (siehe [Zugriff](topologie.md#zugriff)).

Bisher beschrieben sind die Operationen, die das Feature [Extrude](features.md#extrude) braucht: `planar_sheet!` baut aus einem Profil ein ebenes Sheet, `extrude!` macht daraus einen Solid. Dazu kommt `import_solids!`, der [Import](#import) aus einer Beschreibung des Randes. Der [Boolean](boolean.md) und der [Blend](blend.md) (Verrundung und Fase) haben eigene Dokumente, ebenso die Bausteine, die beide verwenden ([Einprägen](einpraegen.md)).

## Namen

Operationen erfinden keine Namen (siehe [Vergabe durch die Features](naming.md#vergabe-durch-die-features)). Jedes neue Face und jeder neue Body bekommt seinen Namen vom Feature: als Parameter, wenn das Feature das Objekt schon vor dem Aufruf kennt, sonst über einen [Callback](pseudocode.md#callbacks), den die Operation für jedes neue Objekt aufruft. Der Callback bekommt, woraus das Objekt entsteht, und gibt den Namen zurück. Die Operation weiß nicht, was ein Name bedeutet, und das Feature nicht, in welcher Reihenfolge die Operation anlegt.

## Ebenes Sheet

```
class ProfileSegment
  Curve curve             # Liegt in der Ebene des Profils
  f64 t0                  # Bereich der Curve, t0 < t1
  f64 t1
  Direction direction     # Along: Der Loop durchläuft die Curve von t0 nach t1, Against: umgekehrt
  Name name               # Wird der Name der Edge, z. B. der Name der Sketch-Entity
end

class ProfileLoop
  ProfileSegment segments[]   # In Durchlaufrichtung: Die Fläche liegt links, von der Seite der Normale der Ebene aus gesehen
  Vec3 corners[]              # corners[i] ist der Punkt am Anfang von segments[i] in Durchlaufrichtung.
                              # Leer bei einem Loop aus einem einzigen Segment auf einer geschlossenen Curve (Ring-Edge).
end

enum ProfileError
  GapAtCorner(usize loop, usize corner)   # Ende oder Anfang eines Segments liegt weiter als die lineare Auflösung von seiner Ecke
end

extension World
  def planar_sheet!(Plane plane, ProfileLoop loops[], Name face, Name body) -> Result<BodyId, ProfileError>
    # Legt einen Sheet-Body aus einem Face auf plane mit den Loops an und gibt seine ID zurück.
    # 1. Prüft jede Ecke: curve(t1) bzw. curve(t0) der angrenzenden Segmente (je nach direction) liegt höchstens die
    #    lineare Auflösung von corners[i] entfernt. Sonst GapAtCorner.
    # 2. Ein Body (Sheet, mit name body), eine Shell, ein Vertex pro Ecke mit dem Point aus corners.
    # 3. Eine Edge pro Segment mit curve, t0, t1 und name. start und end sind die Vertices der Ecken, je nach direction vertauscht.
    #    Ein Loop ohne Ecken ergibt eine Ring-Edge.
    # 4. Das Face mit surface plane, facing Outward und name face. Jede Lane hat die direction ihres Segments
    #    und als PCurve curve.on_plane(plane) (siehe Bedarf an die Schichten darunter).
  end
end
```

Die Ecken werden übergeben, statt aus den Curves berechnet zu werden. Zwei Segmente, die sich in einem Punkt treffen, teilen sich damit einen Vertex, weil sie im Loop aufeinander folgen. Das ist eine gespeicherte Gleichheit (siehe [Toleranzmodell](toleranzen.md#gleichheit-wird-in-der-topologie-gespeichert)), keine Entscheidung mit Toleranz. Die Prüfung in Schritt 1 fängt nur Fehler des Aufrufers ab. Ein gelöster Sketch erfüllt sie, weil die [Sketch-Auflösung](toleranzen.md#globale-genauigkeit) ein Zehntel der linearen Auflösung ist.

`planar_sheet!` prüft nicht, ob sich die Loops schneiden oder richtig verschachtelt sind. Das garantiert der Aufrufer, z. B. weil die Loops der Rand einer Region eines Sketches sind.

Die Namen der Edges sind die Namen der Sketch-Entities, aus denen sie stammen. Das Sheet ist ein Zwischenergebnis, das nie in einen [Zustand](naming.md#zustand-nach-einem-feature) gelangt. Es transportiert die Namen nur bis zu `extrude!`, wo das Feature daraus die Namen der Seitenflächen bildet, und wird danach vom Feature gelöscht (`remove_body!`). Deshalb gilt für sie die Forderung „eindeutig im Zustand“ nicht. Trägt eine Entity mehrere Stücke zum Rand bei, haben mehrere Edges denselben Namen.

## Sweep als Produkt

Extrude ist ein Sweep: Ein Profil wird entlang einer Leitkurve bewegt. Jedes Objekt des Ergebnisses ist das Produkt eines Objekts des Profils mit einem Objekt der Leitkurve. Bei Extrude ist die Leitkurve eine Strecke mit zwei Vertices (`Start`, `End`) und einer Edge:

| Profil | × Vertex `Start` bzw. `End` | × Edge der Strecke |
|---|---|---|
| Vertex | Vertex (unten bzw. oben) | Edge (Seitenkante, eine Line) |
| Edge | Edge (unten bzw. oben) | Face (Seitenfläche) |
| Face | Face (Deckel) | das Volumen, kein eigenes Objekt |

Jede Zelle wird direkt angelegt, mit Verbindungen, die aus der Tabelle folgen: Die Seitenfläche einer Edge wird von ihrer unteren und oberen Kopie und den Seitenkanten ihrer zwei Vertices begrenzt. Es wird nichts gesucht und nichts geometrisch entschieden, außer einmal die Richtung und je Vertex, ob seine Seitenkante glatt ist (siehe [Orientierung](#orientierung)). Die Kosten sind proportional zur Größe des Profils.

Kernel bauen Extrude und Revolve auf demselben Produkt auf (`BRepSweep`) und unterscheiden sie nur in der Geometrie. Revolve passt in dasselbe Schema: Die Leitkurve ist ein Bogen, bei 360° eine Ring-Edge ohne Vertices. Dann gibt es keine Deckel, und die Seitenkanten sind Ring-Edges. Ausgearbeitet ist bisher nur Extrude.

```
enum SweepEnd
  Start   # Anfang der Leitkurve, bei Extrude das Profil an seiner Stelle
  End     # Ende der Leitkurve, bei Extrude das Profil um vector verschoben
end

enum SweepCell
  # Woraus ein Objekt des Ergebnisses entsteht. Die IDs sind die des Profils, das in derselben World liegt wie das Ergebnis.
  Side(EdgeId edge)                     # Edge × Edge der Leitkurve: Seitenfläche
  Cap(FaceId face, SweepEnd end)        # Face × Vertex der Leitkurve: Deckel
  Rail(VertexId vertex)                 # Vertex × Edge der Leitkurve: Seitenkante
  EdgeCopy(EdgeId edge, SweepEnd end)   # Edge × Vertex der Leitkurve: Kopie der Edge unten bzw. oben
  VertexCopy(VertexId vertex, SweepEnd end)
end
```

## Extrude

```
enum SweepError
  NotPlanarSheet        # Das Profil ist kein Sheet aus genau einem Face auf einer Plane
  TooShort(f64 height)  # Die Höhe von vector über der Ebene liegt unter der Mindestgröße. height: die gemessene Höhe mit Vorzeichen
  Unnamed(SweepCell cell)   # Der Callback hat für ein Face keinen Namen geliefert
end

extension World
  def extrude!(BodyId profile, Vec3 vector, Name body, Fn(SweepCell) -> Name? name) -> Result<BodyId, SweepError>
    # profile ist ein Sheet aus einem Face auf einer Plane, z. B. aus planar_sheet!, und bleibt unverändert. Ergebnis ist ein neuer
    # Solid in derselben World mit dem Namen body: das Profil, um vector gesweept. name liefert die Namen der übrigen Objekte.
    # Für Faces muss er einen Namen liefern, für Edges und Vertices heißt leer: implizit.
    face = das eine Face von profile, sonst Err(NotPlanarSheet)
    edges, vertices, lanes = Edges, Vertices und Lanes des Profils, über die Loops von face gesammelt
    height = vector · self.face(face).normal(uv)            # Normale des Faces bei einem beliebigen uv, auf einer Plane überall gleich
    if |height| liegt unter der Mindestgröße -> Err(TooShort(height))
    up = height > 0
    shift = Transform-Verschiebung um vector
    result = self.add_body!(Solid, body)
    shell = self.add_shell!(result)

    # Vertices und Edges: Kopien unten und oben, Seitenkanten
    for v in vertices
      bottom_vertex[v] = self.add_vertex!(v.point, v.tol, name(VertexCopy(v, Start)))
      top_vertex[v] = self.add_vertex!(shift.apply_point(v.point), v.tol, name(VertexCopy(v, End)))
    end
    for e in edges
      bottom_edge[e] = self.add_edge!(e.curve, e.t0, e.t1, bottom_vertex[e.start], bottom_vertex[e.end], e.tol, name(EdgeCopy(e, Start)))
      top_edge[e] = self.add_edge!(e.curve.transformed(shift), e.t0, e.t1, top_vertex[e.start], top_vertex[e.end], e.tol, name(EdgeCopy(e, End)))
    end
    for v in vertices
      rail[v] = self.add_edge!(Line von v.point in Richtung vector, 0, |vector|, bottom_vertex[v], top_vertex[v], v.tol, name(Rail(v)))
      if die beiden Edges des Profils an v schließen tangential an (siehe Orientierung)
        self.edge_mut!(rail[v]).set_smooth!(true)
      end
    end

    # Deckel: Einer behält die Orientierung des Profils, der andere wird umgedreht (siehe Orientierung)
    add_cap!(shell, face, Start, reversed = up)?
    add_cap!(shell, face, End, reversed = !up)?

    # Seitenflächen: eine pro Lane des Profils
    for l in lanes
      add_side!(shell, l, up, vector)?
    end
    Ok(result)
  end

  def add_cap!(ShellId shell, FaceId face, SweepEnd end, bool reversed) -> Result<(), SweepError>
    # Kopie des Faces unten (Start) bzw. oben (End) in shell, mit name(Cap(face, end)), sonst Err(Unnamed).
    # Surface: die Plane des Profils bzw. plane.transformed(shift). Loops aus den kopierten Edges, PCurves der Lanes des Profils.
    # reversed: facing umgeschaltet, Reihenfolge jedes Loops umgedreht, direction jeder Lane umgeschaltet, wie bei reverse_shell!.
  end

  def add_side!(ShellId shell, LaneId lane, bool up, Vec3 vector) -> Result<(), SweepError>
    # Seitenfläche der Edge e der Lane, mit name(Side(e)), sonst Err(Unnamed).
    # extruded = e.curve.extrude(vector, tol der Edge) liefert Surface und PCurves (siehe Bedarf an die Schichten darunter).
    # bottom = lane.direction, wenn up, sonst umgeschaltet. top = bottom umgeschaltet.
    # a, b: Vertices der Edge am Anfang und Ende in Richtung bottom, t_a, t_b ihre Parameter auf der Curve.
    # Loop: (bottom_edge[e], bottom, extruded.start), (rail[b], Along, extruded.side(t_b)),
    #       (top_edge[e], top, extruded.end), (rail[a], Against, extruded.side(t_a))
    # Ring-Edge: zwei Loops, (bottom_edge[e], bottom, extruded.start) und (top_edge[e], top, extruded.end).
    # facing: Outward, wenn (lane.direction == Along) == up, sonst Inward. Umgeschaltet, wenn extruded.normal_reversed.
    # Vor add_face! werden die PCurves des Loops mit surface.align_loop ausgerichtet (siehe Geometrische Algorithmen); bei einer
    # Plane ohne Wirkung, bei einem Cylinder aus einem Bogen normiert es den Anfang.
  end
end
```

Die untere Kopie teilt sich alle Geometrie mit dem Profil: dieselben Points, Curves, PCurves und dieselbe Plane. Die obere Kopie verwendet die verschobene Geometrie. Weil eine Verschiebung die Parametrisierung einer Plane nicht ändert, passen die PCurves des Profils auch zum oberen Deckel. Beide Deckel verwenden also dieselben PCurves.

Die Seitenkante beginnt im Point des Vertex, die Seitenfläche bei `curve(t)`. Beide liegen höchstens die Toleranz des Vertex auseinander. Die Seitenkante übernimmt deshalb die Toleranz des Vertex.

Ein ebenes Profil, das entlang eines Vektors außerhalb seiner Ebene gesweept wird, durchdringt sich nicht selbst. Das Ergebnis ist ohne weitere Prüfung gültig, wenn das Profil gültig ist. `check_topology` am Ende des Features prüft die Topologie trotzdem (siehe [Prüfung](schichtenmodell.md#prufung)).

Welche dieser Fehler ein gültiges Feature auslösen kann (nur `TooShort`) und was die UI damit tut, steht im [Verzeichnis der Fehler](fehler.md#ungultige-operationen). Die übrigen sind Verletzungen des Vertrags durch den Aufrufer; ein Feature behandelt sie als Bug.

### Orientierung

**Glatte Seitenkanten.** Schließen die beiden Edges des Profils an einem Vertex tangential an, sind auch ihre Seitenflächen entlang der Seitenkante tangential, und `extrude!` hält das mit `set_smooth!` fest (siehe [Edge](topologie.md#edge)). Tangential nach der Regel für Richtungen im [Toleranzmodell](toleranzen.md#entscheidungen): Der Winkel zwischen den Tangenten der beiden Edges am Vertex mal der Länge der kürzeren der beiden ist höchstens die Toleranz des Vertex. Ein Sketch mit einem Constraint `Tangent` löst bis auf die Sketch-Auflösung, der Winkel ist also etwa Sketch-Auflösung durch Länge, und das Produkt bleibt ein Zehntel der linearen Auflösung, gleich wie lang die Stücke sind; von Hand nur fast tangential gezeichnete Stücke bleiben scharf. Das ist die zweite Entscheidung mit Toleranz in `extrude!`.

Die einzige Entscheidung über die Orientierung ist, auf welcher Seite des Profils `vector` liegt: `up` ist wahr, wenn `vector` zur Seite der Normale des Faces zeigt. Liegt `vector` zu nahe an der Ebene, ist die Höhe kleiner als die [Mindestgröße](toleranzen.md#mindestgrosse-fur-features), und `extrude!` schlägt mit `TooShort` fehl. Alles Weitere folgt kombinatorisch:

| | `up` | nicht `up` |
|---|---|---|
| Deckel `Start` | umgedreht | wie das Profil |
| Deckel `End` | wie das Profil | umgedreht |
| Kopie unten in der Seitenfläche | in Richtung der Lane des Profils | gegen die Richtung der Lane |
| Kopie oben in der Seitenfläche | gegen die Kopie unten | gegen die Kopie unten |
| Seitenkanten | am Ende der Kopie unten aufwärts (`Along`), am Anfang abwärts (`Against`) | ebenso |

Damit hat jede Edge eine Lane `Along` und eine `Against`:

- **Kopien unten und oben:** Der Deckel, der wie das Profil läuft, und die Seitenfläche laufen gegenläufig, ebenso der umgedrehte Deckel und die Seitenfläche.
- **Seitenkanten:** Eine Seitenkante liegt zwischen zwei Seitenflächen. Für die eine ist ihr Vertex das Ende der Kopie unten, für die andere der Anfang, weil die Lanes des Profils im Loop aneinander anschließen.

Warum der Deckel gegenüber von `vector` umgedreht wird: Das Material liegt zwischen den Deckeln. Die Normale des Deckels auf der Seite, zu der `vector` zeigt, zeigt also in Richtung `vector`. Bei `up` ist das die Normale des Profils.

`facing` der Seitenfläche: Das Profil liegt links seiner Lanes, also zeigt `Richtung der Lane × Normale des Profils` in der Ebene vom Profil weg. Die Normale einer Extrusion ist `curve' × vector`. Das Skalarprodukt der beiden ist `±(vector · Normale des Profils)`, mit Plus, wenn die Lane in Richtung der Curve läuft. Daraus folgt die Regel in `add_side`. `normal_reversed` gleicht aus, wenn die Surface anders parametrisiert ist, z. B. eine Plane mit eigenem Koordinatensystem.

### Namen

Für jedes Objekt ruft `extrude!` den Callback mit seiner Zelle auf. Beim Quader aus einem Rechteck aus Line 1 bis Line 4 mit der Region R:

| Zelle | Name vom Feature |
|---|---|
| `Side(e)` | `Extrude 1 · Side(Sketch 1 / Line i)` aus dem Namen der Edge `e` des Profils |
| `Cap(f, Start)` | `Extrude 1 · Start(R)` |
| `Cap(f, End)` | `Extrude 1 · End(R)` |
| `Rail`, `EdgeCopy`, `VertexCopy` | leer: implizit aus den Faces, z. B. Edge(Side(Line 1), End(R)) |

Bei einem offenen Profil würde das Feature auch Rand-Edges benennen (siehe [Vergabe durch die Features](naming.md#vergabe-durch-die-features)). Offene Profile kann `extrude!` bisher nicht verarbeiten (siehe [Offene Fragen](#offene-fragen)).

## Import

`import_solids!` baut Solids aus einer Beschreibung des Randes, wie eine Datei sie liefert: Vertices, Edges auf Curves, Faces auf Surfaces mit Loops aus orientierten Edges. Sie ergänzt, was eine Datei nicht mitbringt: die Bereiche der Edges auf ihren Curves, die PCurves, die Orientierung der Shells und die Toleranzen, die die Geometrie der Datei wirklich braucht. Die Namen kommen über einen Callback aus dem Index des Objekts in der Beschreibung. Beschrieben im [Austausch](austausch.md#die-operation-import_solids), der sie aufruft.

## Bedarf an die Schichten darunter

Was `planar_sheet!` und `extrude!` voraussetzen, aber noch nicht spezifiziert ist:

| Schicht | Was |
|---|---|
| [Topologie](topologie.md#anlegen) | Die Methoden zum Anlegen: `World.new`, `add_body!`, `add_shell!`, `add_vertex!`, `add_edge!`, `add_face!`, dazu `remove_body!` für das Sheet |
| [Geometrische Algorithmen](geometrische-algorithmen.md#erzeugen-von-geometrie) | `Curve.extrude` liefert neben der Surface die PCurves ihrer Ränder mit dem Parameter der jeweiligen Curve (`Extruded`). `Curve.on_plane(Plane)` liefert zu einer Curve in einer Ebene die PCurve. |
| [Geometrie](geometrie.md#analytische-geometrie) | `transformed(Transform)` für Curve und Surface, mit derselben Parametrisierung; `Line` mit Startpunkt, Richtung und Parameter in Bogenlänge; `Plane` mit einem Frame. Festgelegt. |
| [Orientierte Geometrie](schichtenmodell.md#orientierte-geometrie) | `FaceRef.normal` |
| [Sketch](sketch.md#profile-fur-features) | `Sketch.profiles`: der Rand gewählter Regions als Loops aus Stücken von Entities mit Ecken, benachbarte Regions zu Profilen zusammengefasst |

## Offene Fragen

- **End Conditions „Up to Face“, „Up to Next“, „Through All“:** Kernel extrudieren über das Ziel hinaus und schneiden das Ergebnis am Face bzw. Body ab. Das braucht Boolean bzw. Trim.
- **Draft:** Als eigene Operation, die Faces neigt, gemeinsam mit Offset Face und Move Face: Surfaces ersetzen, die betroffenen Edges und Vertices aus den Surfaces neu schneiden, die Topologie reparieren, wo Edges oder Faces verschwinden. Kernel fassen das als lokale Operationen zusammen. Bei Splines braucht die geneigte Seitenfläche einen Typ, den die Geometrie noch nicht hat. Alternativ ein Draft im Sweep über einen Offset des Profils.
- **Thin Feature:** Extrude mit Wandstärke, braucht einen Offset des Profils.
- **Direct Editing:** Eine Operation, die Faces verschiebt (nicht `World.move_face!`, das ein Face in eine andere Shell umhängt), mit der Vorgabe, ob angrenzende Blends mitgezogen oder entfernt und neu angelegt werden, und eine Operation, die eine Kette von Blend-Faces entfernt und die Nachbarn neu schneidet. Beide stützen sich auf [`Face.blend`](topologie.md#blend-faces) und auf die [Fortsetzung](geometrie.md#fortsetzung) von Surfaces. Kommt mit Move Face; die Verrundung steht in [Blend](blend.md).
- **Offene Profile:** Ein offenes Profil ergibt ein Sheet. Es lässt sich nicht als Sheet übergeben, und Wire Bodies gibt es nicht (siehe [Topologie](topologie.md#nur-mannigfaltige-solids-und-sheets)). Es braucht eine eigene Form der Eingabe, z. B. eine Kette von `ProfileSegment`.
- **Allgemeinere Profile:** Sheets aus mehreren Faces oder auf gekrümmten Surfaces, z. B. ein Face eines Bodys. Dann kann sich das Ergebnis selbst durchdringen.
- **Revolve und Sweep entlang eines Pfads** auf demselben Produkt. Bei Revolve wird ein Vertex auf der Achse zu einem Punkt statt zu einer Seitenkante.
- **Das Profil weiterverwenden statt kopieren.** Weil Profil und Ergebnis in derselben World liegen, könnte `extrude!` das Face des Sheets zum Deckel `Start` machen (bei `up` mit `reverse_shell!` umgedreht, solange die Shell nur dieses Face hat), seine Edges und Vertices zu den unteren Kopien, und den Body zum Solid. Es entfielen die Zellen `Cap(_, Start)`, `EdgeCopy(_, Start)` und `VertexCopy(_, Start)` und das Löschen des Sheets im Feature. Das entspricht der Regel „Was eine Operation nicht berührt, bleibt dasselbe Objekt“ und ist offen, bis das Produkt auch für Revolve ausgearbeitet ist.
