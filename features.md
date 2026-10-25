# Features

Ein Feature übersetzt seine Parameter in Aufrufe von [Operationen](operationen.md). Es löst dafür Referenzen auf das Modell auf und vergibt die Namen der neuen Objekte. Bauteil, Feature-Historie, Regenerierung, Referenzen und Namen stehen in [Historie und Topological Naming](naming.md). Zur Einordnung in die Schichten siehe [Schichtenmodell](schichtenmodell.md#features).

Beschrieben sind die Features Sketch, Extrude, Boolean und Fillet.

## Gemeinsame Regeln

**Bodies als Referenzen.** Wo ein Feature auf Bodies wirkt (Scope von Extrude, Operanden von Boolean), löst es jede Referenz mit `Many` auf, prüft, dass sie die Art `Body` hat (sonst `Reference(index, WrongKind)`), entfernt doppelte Treffer und ordnet die Bodies nach der [Ordnung](naming.md#ordnung) ihrer Namen. Nicht nach der Reihenfolge der Referenzen: Die Reihenfolge der Bodies bestimmt, welcher Body bei einem Unite Ziel ist und seinen Namen behält, und sie soll nicht davon abhängen, in welcher Reihenfolge der Anwender geklickt hat. Jeder Body muss ein Solid sein, weil der [Boolean](boolean.md) nur Solids verarbeitet; ein Sheet ergibt `Parameter(NotSolid)`.

**Ohne Wirkung ist ein Fehler.** Verlangt der Anwender, Material hinzuzufügen, zu entfernen oder zu schneiden, und das Ergebnis zeigt keine Wirkung, schlägt das Feature fehl, statt still einen neuen Body anzulegen oder das Teil unverändert zu lassen. Der Anwender sähe sonst nicht, dass sein Werkzeug danebenliegt. Woran die Wirkung erkannt wird, steht bei den einzelnen Features; es sind immer kombinatorische Merkmale des Ergebnisses (Namen der Bodies, `BooleanResult.overlaps`), keine neue geometrische Frage.

**Werkzeuge werden kopiert, wenn sie mehrmals gebraucht werden.** `boolean!` verbraucht seine Werkzeuge. Braucht ein Feature dasselbe Werkzeug für mehrere Ziele, verwendet es für alle außer dem letzten eine Kopie aus [`World.copy_body!`](topologie.md#world) und für das letzte das Original. Kopien tragen die Namen des Originals; landen Faces derselben Kopiervorlage in mehreren Bodies, unterscheidet sie das [Benennen am Ende des Features](naming.md#gleichnamige-objekte-unterscheiden).

**Fehler der Operationen** werden zu `FeatureError.Operation`, die IDs übersetzt das Feature in Namen (siehe [Was zurückkommt](fehler.md#was-zuruckkommt)). Fehler, die ein gültiges Feature nicht auslösen kann, sind Bugs (`ImpossibleFailure`).

## Sketch

Legt einen Sketch in eine Ebene, löst ihn und stellt ihn mit seinen Regions in den Zustand. Das Bearbeiten des Sketches (Entities, Constraints, Ziehen) steht im [Sketch](sketch.md); das Feature bestimmt nur, wo er liegt, und löst ihn beim Regenerieren.

```
class SketchFeature implements Feature
  Name name                    # z. B. Sketch 1, zugleich Sketch.name
  bool suppressed
  SketchPlacement placement
  bool flip                    # Normale umkehren: Der Sketch schaut von der anderen Seite auf seine Ebene
  Sketch sketch                # Punkte, Entities und Constraints in Koordinaten des Sketches, wie die Anwendung sie bearbeitet hat;
                               # frame setzt regenerate

  def references -> &Reference[]
    # Bei OnFace das Face, sonst keine
  end

  def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
    # Siehe Ablauf
  end
end

enum SketchPlacement
  Base(BasePlane plane)        # Eine der drei Grundebenen durch den Weltursprung
  OnFace(Reference face)       # Ein ebenes Face, aufgelöst mit Need One
end

enum BasePlane
  Top                          # Normale Z, x = X, y = Y
  Front                        # Normale −Y, x = X, y = Z
  Right                        # Normale X, x = Y, y = Z
end
```

**Die Grundebenen sind Werte, keine Objekte.** Sie ändern sich nie und brauchen deshalb weder Referenz noch Namen. Ihre Frames folgen aus derselben Regel wie die eines Face (unten); die Tabelle ist das Ergebnis, kein zweiter Fall. Ebenen aus Referenzen (versetzt, durch drei Punkte) wären eine weitere Variante von `SketchPlacement` (siehe [Offene Fragen](#offene-fragen)).

### Frame eines Sketches

Mit n der Normale der Ebene und q einem Punkt in ihr:

1. **Ursprung** ist die Projektion des Weltursprungs auf die Ebene, (q · n) · n.
2. **x-Achse:** Liegt n parallel zu Z, die Projektion von X auf die Ebene, sonst die Richtung Z × n, die waagerechte Richtung in der Ebene. Parallel nach der Regel für Richtungen im [Toleranzmodell](toleranzen.md#entscheidungen): |Z × n| mal L höchstens die lineare Auflösung, mit L der Diagonale der Box des Face (bei Grundebenen exakt).
3. **Frame** = `Frame.new(Ursprung, n, x)`, rechtshändig, y = n × x.

n ist bei `Base` die Normale aus der Tabelle, bei `OnFace` die Normale des Face (`FaceRef.normal`, aus dem Material heraus), mit `flip` jeweils umgekehrt. Für Top, Front und Right ergibt die Regel genau die Achsen der Tabelle: Z × (−Y) = X, Z × X = Y.

Warum so, wie es z. B. auch Onshape macht: Der Frame hängt nur von der Ebene ab, nicht davon, wo das Face in ihr liegt oder wie seine Surface parametrisiert ist. Wandert das Face in seiner Ebene, weil ein Maß sich ändert, bleibt der Sketch stehen, und eine Bohrung, die zum Ursprung bemaßt ist, bleibt, wo sie war. Verworfen: **der Frame der Plane des Face**. Er hängt davon ab, wie die Plane entstanden ist, bei einer Seitenfläche vom Startpunkt und der Richtung einer Linie im Sketch darunter; zeichnet der Anwender die Linie andersherum, dreht sich der Sketch auf dem Face. **Bezüge des Anwenders** (Ursprung an einem Vertex, x entlang einer Edge): am stabilsten bei passender Wahl, aber zwei Referenzen mehr, die verloren gehen können; als Option über die Regel hier hinaus (siehe [Offene Fragen](#offene-fragen)).

Preis: Die x-Achse wechselt an der Schwelle zwischen „parallel zu Z“ und „geneigt“: Ein Face, das um mehr als die Toleranz geneigt ist, bekommt seine x-Achse entlang der Neigungsachse, statt entlang der Projektion von X. Das ist stetig, solange die Neigung bleibt; nur ein Face, dessen Neigung über die Schwelle wandert, dreht seinen Sketch. Der Frame bestimmt auch das [Koordinatensystem der Lage](naming.md#koordinatensystem-der-lage) im Naming.

### Ablauf

1. **Ebene:** Bei `OnFace` die Referenz mit `One` auflösen; ist die Surface des Face keine Plane, `Parameter(NotPlanarFace)`. Treffer mit derselben Surface (Stücke eines geteilten Face) sind dieselbe Ebene.
2. **Frame** nach der Regel oben; der Sketch bekommt ihn als `frame`. Seine Koordinaten sind die des Sketches und ändern sich dadurch nicht.
3. **Lösen:** `sketch.solve`, ausgehend vom gespeicherten Zustand. Scheitert es, `FeatureError.Sketch` mit `NotConverged` oder `Overconstrained` (siehe [Verzeichnis](fehler.md#ungultige-operationen)).
4. **Regions:** bei einem ebenen Sketch `regions` des gelösten Sketches ([Regions](sketch.md#regions)). Scheitert es, `FeatureError.Sketch` mit dem Fehler.
5. **Zustand:** `ctx.state.sketches` bekommt den `SketchEntry` mit Name, gelöstem Sketch und Regions. Die World ändert sich nicht.
6. **Benennen:** `ctx.finish!`; es gibt nichts Neues in der World, die Namen des Sketches vergibt der Sketch selbst ([Sketch im Naming](naming.md#sketch)).

Das Feature schreibt den gelösten Sketch nicht in sich zurück: Ein Feature ist Beschreibung und wird beim Regenerieren nicht verändert ([Bauteil](naming.md#bauteil)). Den Startwert für das nächste Lösen hält die Anwendung aktuell, wenn sie bearbeitet.

**Kosten:** das Lösen ([Solver](sketch.md#solver)), dazu eine Box des Face für die Schwelle in Schritt 2, O(Lanes des Face).

## Extrude

Extrudiert gewählte Regions eines ebenen Sketches senkrecht zu seiner Ebene. Das Ergebnis ist ein Werkzeug-Body pro Profil, der je nach `operation` ein neuer Body wird oder mit vorhandenen Bodies vereinigt, von ihnen abgezogen oder mit ihnen geschnitten wird.

```
class ExtrudeFeature implements Feature
  Name name                    # z. B. Extrude 1
  bool suppressed
  Reference regions[]          # Regions eines ebenen Sketches, je mit Need Many aufgelöst
  ExtrudeExtent extent
  bool flip                    # Richtung umkehren: entgegen der Normale des Sketches statt in ihrer Richtung
  ExtrudeOperation operation   # Was mit den Werkzeug-Bodies geschieht

  def references -> &Reference[]
    # In dieser Reihenfolge: regions, die Vertices der End Conditions (erst first bzw. end, dann second), der Scope von operation
  end

  def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
    # Siehe Ablauf
  end
end

enum ExtrudeExtent
  OneSide(EndCondition end)                       # Vom Sketch in Richtung der Normale (bzw. dagegen mit flip)
  TwoSides(EndCondition first, EndCondition second)   # first in Richtung, second in die Gegenrichtung
  Symmetric(f64 length)                           # Gesamtlänge, je die Hälfte auf beiden Seiten des Sketches
end

enum EndCondition
  Blind(f64 length)            # Abstand vom Sketch, größer als 0
  UpToVertex(Reference vertex) # Bis zur Ebene durch den Vertex parallel zum Sketch, aufgelöst mit Need One
end

enum ExtrudeOperation
  NewBody                      # Jedes Werkzeug wird ein eigener Body
  Add(Reference scope[])       # Die Werkzeuge werden mit den Bodies aus scope vereinigt
  Remove(Reference scope[])    # Die Werkzeuge werden von den Bodies aus scope abgezogen
  Intersect(Reference scope[]) # Von den Bodies aus scope bleibt, was in einem Werkzeug liegt
end
```

Längen sind fertige Zahlen. Ausdrücke mit Variablen des Bauteils wertet die Anwendung aus, bevor sie das Feature regeneriert, wie beim [Sketch](sketch.md#aufbau).

**Ein Feature mit Ergebnisart statt eines eigenen Cut.** Die Art des Features steckt im Namen jedes Face, das es erzeugt (`Extrude 3 · Side(…)`). Wäre Cut ein eigenes Feature, verlöre jede Referenz auf seine Faces ihr Ziel, sobald der Anwender zwischen „neuer Body“ und „abziehen“ umschaltet, weil aus `Extrude 3` ein `Cut 1` würde. Mit `operation` bleibt der Name des Features, und die Namen der Faces bleiben dieselben. Systeme wie z. B. Onshape haben ebenfalls ein Extrude mit Ergebnisart. Das Token `Cut` bleibt reserviert, wird aber nicht vergeben (siehe [Token](naming.md#token)).

**Der Scope ist ausdrücklich.** Es wird nie automatisch vereinigt ([Zustand nach einem Feature](naming.md#zustand-nach-einem-feature)): Welche Bodies betroffen sind, steht in `scope`. Bietet die Anwendung „mit allen Bodies vereinigen“ an, füllt sie `scope` mit Referenzen auf alle Bodies, die beim Anlegen existieren.

### Ablauf

1. **Regions auflösen:** Jede Referenz in `regions` wird mit `Many` aufgelöst. Alle Treffer müssen Regions desselben ebenen Sketches sein, sonst schlägt das Feature mit `Parameter(RegionsFromDifferentSketches)` fehl.
2. **Scope auflösen:** Bei `Add`, `Remove` und `Intersect` nach den [gemeinsamen Regeln](#gemeinsame-regeln) zu einer Liste `targets`. Ohne Referenz in `scope`: `Parameter(EmptyScope)`.
3. **Profile bilden:** Benachbarte Regions werden zu einem Profil zusammengefasst, ihr gemeinsamer Rand fällt weg. Jedes Profil ist eine Menge von Loops aus Stücken von Entities mit ihren Ecken, in Koordinaten des Sketches. Das liefert `Sketch.profiles` (siehe [Profile für Features](sketch.md#profile-fur-features)); scheitert es, z. B. an einem Stück unter der Mindestgröße, `FeatureError.Sketch` mit dem Fehler.
4. **Richtung:** `n` ist die z-Achse des Sketches, mit `flip` umgekehrt.
5. **Längen:** Aus `extent` werden die Abstände `a` und `b` des Anfangs und des Endes entlang `n` berechnet, mit `a < b`:

   | `extent` | `a` | `b` |
   |---|---|---|
   | `OneSide(end)` | 0 | L(end) |
   | `TwoSides(first, second)` | −L(second) | L(first) |
   | `Symmetric(length)` | −length / 2 | length / 2 |

   L(`Blind(length)`) ist `length`. L(`UpToVertex(vertex)`) ist der Abstand des Points des Vertex von der Ebene des Sketches, gemessen in der Richtung, in die die Seite zeigt. Ist er nicht positiv, liegt der Vertex auf der falschen Seite, und das Feature schlägt mit `Parameter(EndOnWrongSide)` fehl. `Blind(length)` und `Symmetric(length)` mit `length` ≤ 0 schlagen mit `Parameter(LengthNotPositive)` fehl.
6. **Werkzeuge, pro Profil:**
   1. Die Curves und Ecken der `SketchLoop`s werden mit dem Koordinatensystem des Sketches in den Raum gebracht und um `a · n` verschoben. Daraus werden `ProfileLoop`s, Segment für Segment, mit dem Namen der Entity an jedem.
   2. `sheet = ctx.state.world.planar_sheet!(plane, loops, ctx.created(Start, regions), ctx.created(Body, []))`. `plane` ist die Ebene des Sketches, um `a · n` verschoben. `regions` sind die Namen der Regions des Profils.
   3. `tool = ctx.state.world.extrude!(sheet, (b − a) · n, ctx.created(Body, []), name)` mit dem Callback `name` (siehe unten). `tool` kommt in die Liste `tools`, in der Reihenfolge der Profile.
   4. `ctx.state.world.remove_body!(sheet)`: Das Sheet war ein Zwischenergebnis.
7. **Ergebnis** nach `operation` (siehe [Ergebnisarten](#ergebnisarten)).
8. **Benennen:** `ctx.finish!` (siehe [Benennen am Ende eines Features](naming.md#benennen-am-ende-eines-features)). Neue Bodies heißen `created(Body, [])` und werden bei mehreren Profilen unterschieden. Gleichnamige Seitenflächen, z. B. aus zwei Stücken derselben Entity oder aus Kopien eines Werkzeugs in mehreren Bodies, werden als Twins unterschieden.

`NotPlanarSheet`, `GapAtCorner` und `Unnamed` kann ein gültiges Feature nicht auslösen. `OpenOperand` des Booleans kann es auslösen, wenn ein Body des Scope ein Solid mit offener Shell ist (z. B. nach Delete Face).

Der Callback für die Namen, für ein Profil mit den Regions `regions`:

```
|cell| match cell
  Side(e)          -> Some(ctx.created(Side, [ctx.state.world.edge(e).name]))   # Name der Entity, siehe planar_sheet!
  Cap(_, Start)    -> Some(ctx.created(Start, regions))
  Cap(_, End)      -> Some(ctx.created(End, regions))
  Rail(_)          -> None
  EdgeCopy(_, _)   -> None
  VertexCopy(_, _) -> None
end
```

Edges und Vertices bleiben implizit und heißen am Ende des Features nach ihren Faces (siehe [Namen an den Objekten](naming.md#namen-an-den-objekten)). Die Namen hängen nicht von `operation` ab: Die Faces eines Werkzeugs, die bei `Remove` im Ergebnis landen (die Wand und der Boden einer Tasche), heißen wie die Faces desselben Werkzeugs bei `NewBody`. Faces, die der Boolean verwirft, erscheinen nicht; ein Ende, das außerhalb des Materials liegt, erzeugt also kein Face (siehe [Vergabe durch die Features](naming.md#vergabe-durch-die-features)).

### Ergebnisarten

```
match operation
  NewBody ->
    nil                                            # Die Werkzeuge stehen als Bodies in der World des Zustands

  Add(_) ->
    result = world.boolean!(targets[0], targets[1..] ++ tools, Unite)?
    separate = Bodies in result.bodies mit dem Namen ctx.created(Body, [])
    if !separate.empty
      return Err(Parameter(NoContact(Regions der Profile, deren Deckel Start in einem Body aus separate liegt)))
    end

  Remove(_) ->
    overlap = false
    for t, i in targets
      ts = i == targets.len − 1 ? tools : tools.map(|w| world.copy_body!(w))
      overlap = overlap or world.boolean!(t, ts, Subtract)?.overlaps.any?
    end
    if !overlap -> return Err(Parameter(NothingRemoved))

  Intersect(_) ->
    for t, i in targets
      t_name = world.body(t).name
      left = []
      for w, j in tools
        target = j == tools.len − 1 ? t : world.copy_body!(t)   # t wird erst vom letzten Werkzeug verbraucht
        tool = i == targets.len − 1 ? w : world.copy_body!(w)
        left += world.boolean!(target, [tool], Intersect)?.bodies
      end
      if left.empty -> return Err(Parameter(NoOverlap([t_name])))
    end
end
```

`world` ist `ctx.state.world`. Die Fehler aus `boolean!` werden wie oben zu `FeatureError.Operation`.

- **`Add`:** Ein einziger Unite mit dem ersten Body des Scope als Ziel und allen übrigen Bodies und Werkzeugen als Werkzeuge. Was sich berührt, wird ein Body mit dem Namen des Ziels bzw. des ersten Operanden, dessen Faces er enthält ([Namen der Stücke](boolean.md#7-zusammenbauen)). Bodies des Scope, die kein Werkzeug erreicht, bleiben unverändert und behalten ihren Namen. Ein Werkzeug, das keinen Body des Scope berührt (oder ihn nur in einer Kante oder einem Punkt berührt), bleibt ein eigener Body und trägt dann den Namen `ctx.created(Body, [])`: Das ist der Fehler `NoContact`. Ein Werkzeug ist zusammenhängend und wird ganz oder gar nicht vereinigt; der Deckel `Start` liegt also in genau einem getrennten Body und nennt die Regions seines Profils.
- **`Remove`:** Pro Body des Scope ein Subtract mit allen Werkzeugen. Gewirkt hat das Feature, wenn mindestens ein Werkzeug mit einem Body Volumen teilt (`BooleanResult.overlaps`, siehe [Klassifizieren](boolean.md#6-klassifizieren)). Ein Werkzeug, das nur einen Teil des Scope trifft, ist kein Fehler; ein Muster von Taschen, die nicht alle denselben Body treffen, ist üblich.
- **`Intersect`:** Pro Body t des Scope bleibt t ∩ (Vereinigung der Werkzeuge). Ein Intersect mit allen Werkzeugen nacheinander ergäbe t ∩ T₁ ∩ T₂, bei zwei getrennten Profilen also nichts. Deshalb wird t pro Werkzeug einzeln geschnitten, mit einer Kopie von t für alle Werkzeuge außer dem letzten. Die Ergebnisse überlappen sich nicht: Verschiedene Profile eines Sketches sind getrennt, weil benachbarte Regions zu einem Profil zusammengefasst werden; ihre Werkzeuge berühren sich höchstens in einer Seitenkante, ihre Stücke von t also auch, und solche Stücke sind ohnehin getrennte Bodies. Alle Stücke tragen den Namen von t und werden am Ende des Features unterschieden. Bleibt von einem Body nichts übrig, ist das `NoOverlap`: Der Anwender hätte einen Body vollständig gelöscht, ohne es zu wollen.

**Kosten:** Die Booleans wie in [Leistung](boolean.md#leistung). Dazu die Kopien, O(Objekte) mit einer Änderung der Arena pro Objekt, bei der [realistischen World](arena.md#realistische-world) etwa 11 Objekte und 1,08 KB pro Face, also etwa 6 µs pro Face bei etwa 0,5 µs pro Änderung:

| Fall | Kopien | Kosten |
|---|---|---|
| `NewBody`, `Add`, ein Body im Scope bei `Remove` | keine | nur Booleans |
| `Remove` mit k Bodies im Scope | k − 1 Kopien jedes Werkzeugs | Größe der Werkzeuge, ein Prisma aus einem Profil mit p Segmenten hat p + 2 Faces; vernachlässigbar |
| `Intersect` mit m Profilen an einem Body mit F Faces | m − 1 Kopien des Bodys | (m − 1) · F · 6 µs und (m − 1) · F · 1,08 KB; bei F = 20.000 und m = 2 etwa 0,1 s und 22 MB |

Der teure Fall ist selten (Intersect mit mehreren Profilen an einem großen Teil) und bleibt unter dem Boolean selbst. Verworfen: `boolean!` um eine Semantik „Ziel ∩ Vereinigung der Werkzeuge“ zu erweitern. Phase 4 müsste dann Gruppen über Werkzeuge bilden, die sich berühren (zwei Prismen aus Profilen, die sich in einer Ecke treffen, teilen eine Seitenkante), und das ist genau die gemeinsame Tabelle für mehrere Werkzeuge, die der Boolean erst einführt, wenn eine Messung sie verlangt ([Mehrere Werkzeuge](boolean.md#mehrere-werkzeuge)).

### Beispiel: Quader

Sketch 1 enthält ein Rechteck aus Line 1 bis Line 4, R ist seine Region. Extrude 1 mit `OneSide(Blind(20))` und `NewBody`:

| Schritt | Ergebnis |
|---|---|
| Profil | ein Loop aus 4 Segmenten mit 4 Ecken |
| `planar_sheet!` | 1 Face, 1 Loop, 4 Lanes, 4 Edges mit den Namen Line 1 bis Line 4, 4 Vertices |
| `extrude!` mit `vector = 20 · n` | 6 Faces, 6 Loops, 24 Lanes, 12 Edges, 8 Vertices |
| Namen | `Side(Sketch 1 / Line 1)` bis `Side(Sketch 1 / Line 4)`, `Start(R)`, `End(R)`, Edges und Vertices implizit |

Das Sheet hat facing `Outward`, seine Normale ist die Normale des Sketches. `vector` zeigt in dieselbe Richtung, also wird der Deckel `Start` umgedreht und `End` behält die Orientierung des Profils (siehe [Orientierung](operationen.md#orientierung)).

### Beispiel: Tasche

Sketch 2 liegt in der Ebene des Deckels `End(R)` des Quaders und enthält einen Kreis Circle 1 mit der Region C, ganz innerhalb des Deckels. Extrude 2 mit `OneSide(Blind(5))`, `flip` (in den Quader hinein) und `Remove([Extrude 1 · Body()])`:

| Schritt | Ergebnis |
|---|---|
| Werkzeug | Zylinder mit `Side(Sketch 2 / Circle 1)`, `Start(C)` in der Ebene des Deckels, `End(C)` 5 tiefer |
| `boolean!` Subtract | `End(R)` bekommt ein Loch; vom Werkzeug bleiben der Mantel (`Inside`) und `End(C)` (`Inside`), umgedreht; `Start(C)` liegt gleichläufig auf dem Stück von `End(R)` innerhalb des Kreises auf, und beide fallen weg ([Aufliegende Gebiete](boolean.md#aufliegende-gebiete)) |
| `overlaps` | wahr, das Feature hat gewirkt |
| Namen | Der Quader behält `Extrude 1 · Body()`. Neu sind `Extrude 2 · Side(Sketch 2 / Circle 1)` (Wand der Tasche) und `Extrude 2 · End(C)` (Boden). Kein Face heißt `Extrude 2 · Start(C)`. |

Mit `NewBody` hieße die Wand genauso; Referenzen auf sie überdauern das Umschalten.

## Boolean

Vereinigt, subtrahiert oder schneidet vorhandene Bodies. Es entstehen keine neuen Faces, nur Stücke vorhandener ([Vergabe durch die Features](naming.md#vergabe-durch-die-features)).

```
class BooleanFeature implements Feature
  Name name                    # z. B. Boolean 1
  bool suppressed
  BooleanSpec spec

  def references -> &Reference[]
    # bodies bzw. erst targets, dann tools
  end

  def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
    # Siehe Ablauf
  end
end

enum BooleanSpec
  Unite(Reference bodies[])                                        # Alle Bodies vereinigt, mindestens zwei
  Subtract(Reference targets[], Reference tools[], bool keep_tools) # Die Werkzeuge von jedem Ziel abgezogen; keep_tools: Werkzeuge bleiben als Bodies erhalten
  Intersect(Reference bodies[])                                    # Was in allen Bodies liegt, mindestens zwei
end
```

Die Formen folgen dem, was der Anwender meint: Bei Unite und Intersect sind alle Bodies gleichberechtigt, bei Subtract nicht. Systeme wie z. B. Onshape bieten dieselben drei Formen an. Bei Intersect ist das Ergebnis A ∩ B ∩ C; das passt zur Semantik von `boolean!`, das die Werkzeuge nacheinander verarbeitet ([Mehrere Werkzeuge](boolean.md#mehrere-werkzeuge)).

### Ablauf

1. **Auflösen** nach den [gemeinsamen Regeln](#gemeinsame-regeln), je Liste für sich. `Unite` und `Intersect` brauchen mindestens zwei Bodies, `Subtract` mindestens ein Ziel und ein Werkzeug, sonst `Parameter(TooFewBodies)`. Ein Body, der bei `Subtract` Ziel und Werkzeug ist: `Parameter(BodyInBothRoles)`.
2. **Ausführen** (`world` ist `ctx.state.world`):

   ```
   match spec
     Unite(_) ->
       result = world.boolean!(bodies[0], bodies[1..], Unite)?
       if result.bodies.len == bodies.len -> return Err(Parameter(NothingMerged(Namen von bodies)))

     Subtract(_, _, keep_tools) ->
       overlap = false
       for t, i in targets
         copy = keep_tools or i < targets.len − 1
         ts = copy ? tools.map(|w| world.copy_body!(w)) : tools
         overlap = overlap or world.boolean!(t, ts, Subtract)?.overlaps.any?
       end
       if !overlap -> return Err(Parameter(NothingRemoved))

     Intersect(_) ->
       result = world.boolean!(bodies[0], bodies[1..], Intersect)?
       if result.bodies.empty -> return Err(Parameter(NoOverlap(Namen von bodies)))
   end
   ```

3. **Benennen:** `ctx.finish!`.

- **`Unite`:** Ein Unite zerlegt keinen Body, das Ergebnis hat also höchstens so viele Bodies wie die Eingabe; weniger heißt, dass mindestens zwei verschmolzen sind. Gleich viele heißt, dass nichts verschmolzen ist: `NothingMerged`. Bodies, die keinen anderen berühren, während andere verschmelzen, sind kein Fehler und bleiben unverändert. Der verschmolzene Body behält den Namen des ersten Bodys darin ([Namen der Stücke](boolean.md#7-zusammenbauen)).
- **`Subtract`:** Wirkung wie bei Extrude mit `Remove`. Mit `keep_tools` bekommt jedes Ziel Kopien, die Originale bleiben unverändert als Bodies im Zustand; Faces der Werkzeuge, die in einem Ziel landen, tragen dann denselben Namen wie das Original und werden als Twins unterschieden, während das unveränderte Original seinen Namen behält ([Gleichnamige Objekte unterscheiden](naming.md#gleichnamige-objekte-unterscheiden)).
- **`Intersect`:** Ein leeres Ergebnis heißt, dass die Bodies kein gemeinsames Volumen haben, und hätte alle gelöscht: `NoOverlap`.

`OpenOperand` kann ein gültiges Feature auslösen (ein Solid mit offener Shell nach Delete Face), alle übrigen Fehler von `boolean!` ebenso.

**Kosten:** die Booleans, dazu bei `keep_tools` oder mehreren Zielen die Kopien der Werkzeuge wie bei Extrude: etwa 6 µs und 1,08 KB pro Face eines Werkzeugs und Ziel.

## Fillet

Verrundet Edges eines oder mehrerer Bodies mit konstantem Radius. Die Operation ist [`blend!`](blend.md); das Feature sammelt die Edges, teilt sie auf die Bodies auf und vergibt die Namen.

```
class FilletFeature implements Feature
  Name name                    # z. B. Fillet 1
  bool suppressed
  FilletSet sets[]             # Mindestens ein Set
  bool propagate               # Tangential anschließende Edges mitnehmen (BlendOptions.propagate). Vorgabe: ja

  def references -> &Reference[]
    # Die targets aller Sets, Set für Set
  end

  def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
    # Siehe Ablauf
  end
end

class FilletSet
  Reference targets[]          # Edges oder Faces, je mit Need Many aufgelöst
  f64 radius                   # Größer als 0
end
```

**Was eine Referenz bezeichnet** (siehe [Referenzen](naming.md#referenzen)): Eine Referenz auf eine Edge verrundet alle Edges, die ihr beim Regenerieren entsprechen, nach einer Teilung also alle Stücke. Eine Referenz auf ein Face verrundet alle Edges, die das Face beim Regenerieren hat, auch neu entstandene. Edges aus einer Edge-Referenz heißen hier **ausdrücklich**, Edges aus einer Face-Referenz **mitgenommen**.

### Ablauf

1. **Radien prüfen:** `radius` ≤ 0 in einem Set: `Parameter(LengthNotPositive)`.
2. **Auflösen:** Jede Referenz wird mit `Many` aufgelöst. Art `Edge`: Die Treffer sind ausdrückliche Edges. Art `Face`: Die Edges aller Loops jedes getroffenen Face sind mitgenommene Edges. Jede andere Art: `Reference(index, WrongKind)`.
3. **Zusammenführen:** Pro Edge der Radius und ob sie ausdrücklich ist. Kommt dieselbe Edge in zwei Sets mit verschiedenem Radius vor, ausdrücklich oder mitgenommen: `Parameter(EdgeInTwoSets)`. Bei gleichem Radius zählt sie einmal, ausdrücklich, wenn sie es in einem der Sets ist.
4. **Nach Bodies aufteilen:** Der Body jeder Edge über eine ihrer Lanes (Lane → Loop → Face → Shell → Body). Bodies nach der Ordnung ihrer Namen, Edges innerhalb eines Bodys ebenso, damit die Reihenfolge der Ketten nicht von IDs abhängt.
5. **Pro Body** ein Aufruf von `blend!`:

   ```
   chains = edges.map(|e| BlendChainSpec([e], Shared(Circular(Constant(radius[e]))), skip_unblendable = !explicit[e]))
   options = BlendOptions(propagate, corner = None, order = MinorityFirst, overflow = OverflowPolicy(cliff = true, notch = true),
                          setbacks = [], cliff_edges = [])
   result = ctx.state.world.blend!(body, chains, options, name)?
   ```

   mit dem Callback `name` (siehe unten). Scheitert ein Body, scheitert das ganze Feature ([Fehlschläge](naming.md#fehlschlage)).
6. **Wirkung:** Liefern alle Aufrufe zusammen kein Face (`BlendResult.faces` überall leer, weil alle Edges mitgenommen und nicht verrundbar waren): `Parameter(NothingToBlend)`.
7. **Benennen:** `ctx.finish!`.

Der Callback für die Namen:

```
|cell| match cell
  Blend(e)  -> Some(ctx.created(Blend, [ctx.input.world.edge(e).name]))
  Corner(v) -> Some(ctx.created(Corner, [ctx.input.world.vertex(v).name]))
end
```

Die Namen kommen aus dem Eingangszustand, nicht aus der Arbeitskopie: `blend!` ruft den Callback, nachdem die verrundeten Edges gelöscht sind, und nennt in `BlendCell` nur Objekte des Bodys vor der Operation ([Namen im Blend](blend.md#namen)). Die Bodies sind voneinander unabhängig, also haben die Edges eines späteren Bodys beim Aufruf noch dieselben IDs wie im Eingangszustand.

**Eine Kette pro Edge.** Welche Edges eine Kette bilden, entscheidet der Blend in Phase A: Übergebene Ketten, die sich tangential ineinander fortsetzen, werden vereinigt, mit oder ohne `propagate` ([Ketten](blend.md#a-definition)). Bildete das Feature die Ketten selbst, stellte es die Frage „tangential?“ ein zweites Mal ([Jede Frage nur einmal stellen](toleranzen.md#jede-frage-nur-einmal-stellen)), und beide Antworten könnten sich widersprechen. Bei konstantem Radius stimmen die Querschnitte zweier Edges am Vertex überein, wenn ihre Radien gleich sind; verschiedene Radien an tangential anschließenden Edges ergeben `ChainConflict`. Ein variabler Radius bräuchte einen Verlauf über eine Kette, die der Anwender als Einheit wählt; dann wird ein Set zu einer Kette (siehe [Offene Fragen](#offene-fragen)).

**Mitgenommene Edges, die nicht verrundbar sind, übergeht der Blend.** Eine Referenz auf ein Face meint „alle Kanten dieses Face, die eine Kante sind“: nicht die glatten Übergänge zu einer vorhandenen Verrundung, nicht den Rand eines Sheets. Ob eine Edge glatt ist, entscheidet Phase A des Blends mit `CONVEXITY_SAMPLES`; das Feature fragt es nicht selbst, sondern markiert die Kette mit `skip_unblendable`. Eine ausdrücklich gewählte Edge, die nicht verrundbar ist, ergibt dagegen den Fehler des Blends (`SmoothEdge`, `LaminarEdge`, `SlitEdge`), weil der Anwender sie gemeint hat.

**Optionen:** Ecken, Überlauf und die Reihenfolge bei gemischter Konvexität bleiben auf den Vorgaben des Blends. Ecken mit gleichen Radien werden Kugeln, alle anderen eine [Eckfläche](geometrische-algorithmen.md#eckflache-eines-blends) mit Setbacks.

`Unnamed` kann ein gültiges Feature nicht auslösen, alle übrigen Fehler von `blend!` schon.

**Kosten:** Zum Sammeln O(Lanes der getroffenen Faces + ausdrückliche Edges), ein Weg zum Body pro Edge mit vier `get` (etwa 0,2 µs), eine Liste der Edges pro Body. Vernachlässigbar gegen den Blend.

### Beispiel: Deckel eines Quaders

Fillet 1 auf dem Quader aus dem [Beispiel](#beispiel-quader) mit einem Set: `targets = [Extrude 1 · End(R)]`, `radius = 2`.

| Schritt | Ergebnis |
|---|---|
| Auflösen | Das Face `End(R)` liefert 4 mitgenommene Edges, Edge(Side(Line i), End(R)) |
| Ketten | 4 Ketten aus je einer Edge; an den Ecken setzt keine tangential fort, also bleiben es 4 |
| Phase A | An jeder oberen Ecke enden 2 Ketten gleicher Konvexität, die senkrechte Kante bleibt unverrundet: Gehrung |
| Ergebnis | 10 Faces: der kleinere Deckel, 4 gekürzte Seiten, 4 Blend-Faces (Cylinder), die sich an den Ecken in Gehrungskurven schneiden |
| Namen | `Fillet 1 · Blend(Edge(Side(Sketch 1 / Line i), End(R)))` für i = 1 bis 4. Die Faces des Quaders behalten ihre Namen. |

## Offene Fragen

- End Conditions „Up to Face“, „Up to Next“, „Through All“, ebenso ein Versatz des Anfangs vom Sketch („From: Offset“).
- Richtung, die nicht senkrecht zum Sketch steht, z. B. entlang einer gewählten Edge. `extrude!` kann das bereits, das Feature bräuchte eine Referenz dafür.
- Draft und Thin Feature.
- Regions aus räumlichen Sketches gibt es nicht. Ob Extrude auch Kurven eines räumlichen Sketches zu einem Sheet extrudiert, ist offen.
- Sketch: Ebenen aus Referenzen (versetzt zu einem Face, durch drei Vertices, senkrecht zu einer Edge) als weitere Varianten von `SketchPlacement`; ein ausgerichteter Sketch mit Ursprung an einem Vertex und x entlang einer Edge; Ableitungen aus dem Modell (Convert, Offset von Edges), deren Namen im [Naming](naming.md#sketch) stehen, beim Regenerieren auflösen und in die Ebene abbilden.
- Fillet: variabler Radius (ein Set als Kette mit einem Verlauf über die Bogenlänge), Conic, die Optionen des Blends (Ecken als Gehrung, Klippenkanten, Setbacks), Chamfer als eigenes Feature mit dem Token `Chamfer` auf demselben Ablauf.
