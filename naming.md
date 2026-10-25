# Historie und Topological Naming

Dieses Dokument beschreibt, wie das Bauteil seine Features hält und regeneriert, wie Bodies, Faces, Edges, Vertices, Sketches, Sketch-Entities und Regions benannt werden und wie ein Feature über Referenzen auf sie verweist, sodass die Verweise Änderungen am Modell überdauern. Es gehört zur Schicht [Features](schichtenmodell.md#features). Das Modul [Namen](#namen) liegt ganz unten und wird von Topologie, Sketch und Features verwendet.

Anforderungen:

- **Eindeutig:** In einem Zustand tragen keine zwei Objekte denselben Namen, über alle Bodies und alle Arten von Objekten hinweg. Ebenso tragen keine zwei Features, Sketches, Sketch-Entities oder Regions denselben Namen.
- **Nie falsch:** Ein Feature trifft nie ein falsches Objekt. Lässt sich eine Referenz nicht verlässlich zuordnen, schlägt das Feature fehl.
- **Robust:** Eingefügte Features, geänderte Maße, Teilungen und Verschmelzungen brechen keine Referenz, solange sich das Objekt verlässlich wiederfinden lässt. Wird ein referenziertes Objekt geteilt, trifft die Referenz alle Stücke.
- **Schnell:** Die Kosten pro Feature hängen von der Zahl der Objekte ab, die es ändert, nicht von der Größe des Bodys. Eine Referenz wird im Mittel in O(1) Nachschlagen aufgelöst.

## Überblick

| Begriff | Was | Wo |
|---|---|---|
| Name | Identität eines Objekts, abgeleitet aus seiner Entstehung, z. B. „Seitenfläche von Extrude 1 aus Circle 1 von Sketch 1“. Hängt nie von Maßen, IDs oder der Reihenfolge eines Algorithmus ab. Eindeutig im Zustand. | am Objekt |
| Referenz | Verweis eines Features auf ein Objekt des Zustands vor ihm, z. B. die Edge, die ein Fillet verrundet, oder das Face, auf dem ein Sketch liegt. Gespeichert wird der Name, den das Objekt beim Anlegen der Referenz hatte. | in den Parametern des Features |
| Auflösen | Beim Regenerieren sucht das Feature zu jeder Referenz die Objekte, die ihr im aktuellen Zustand entsprechen. | Feature-Layer |

Ein Name besteht aus einem **Stamm** und **Gliedern**. Der Stamm sagt, was das Objekt ist: wer es erzeugt hat, in welcher Rolle, woraus. Ein Glied sagt, welches von mehreren: Entstehen in einem Feature mehrere Objekte mit demselben Namen, z. B. weil ein Face geteilt wird, bekommt jedes ein Glied mit dem Feature und einem Schlüssel, der es von den anderen unterscheidet.

```
Extrude 1 · End(Region(Sketch 1) ‹Sketch 1: Twin, Bounded(Circle 1 Left)›)                        Deckel von Extrude 1
Extrude 1 · End(Region(Sketch 1) ‹Sketch 1: Twin, Bounded(Circle 1 Left)›) ‹Extrude 2: Piece, Rank 1›   eines der zwei Stücke, nachdem Extrude 2 ihn geteilt hat
```

Beim Auflösen vergleicht der Feature-Layer den Namen der Referenz mit den Namen der Objekte, die dieselbe Wurzel haben (der Name ohne alle Glieder). Das Ergebnis pro Objekt ist eine [Relation](#relation):

| Relation | Das Objekt im Zustand … | Wird getroffen |
|---|---|---|
| `Same` | ist das referenzierte | ja |
| `Inside` | ist ein Stück des referenzierten, das inzwischen geteilt ist | ja, zusammen mit allen anderen Stücken |
| `Contains` | enthält das referenzierte, weil es die Teilung nicht mehr gibt oder weil es verschmolzen wurde | ja |
| `Overlaps` | ist an einer Stelle des Namens ein Stück, an einer anderen ein Ganzes | ja |
| `Unclear` | lässt sich nicht verlässlich zuordnen | Feature schlägt fehl |
| `Disjoint` | ist ein anderes Objekt | nein |

Unterscheiden sich die Schlüssel, weil sich weiter oben im Modell etwas geändert hat, gleicht der [Abgleich](#abgleich) die Gruppe von damals mit der von heute ab: zuerst über die Umgebung der Objekte, dann über ihre Lage, jeweils mit Sicherheitsabstand. Was nicht eindeutig zuzuordnen ist, ist `Unclear`.

## Bauteil

- **Lineare Liste von Features.** Der Feature Tree ist nur die Darstellung, z. B. ein Sketch unter seiner Extrusion. Abhängigkeiten ergeben sich aus den Referenzen und werden nicht gesondert gespeichert.
- **Jedes Feature hat einen Namen** aus Art und Nummer, z. B. Extrude 1. Nummern werden pro Bauteil und Art ab `FIRST_NUMBER` hochgezählt und nie wiederverwendet. Wird ein Feature eingefügt oder verschoben, ändert sich kein Name. Wird Extrude 2 gelöscht, heißt die nächste Extrusion Extrude 3, sonst übernähme sie still die Referenzen der gelöschten.
- **Ein Feature ist Beschreibung:** Parameter und Referenzen, keine Geometrie. Es übersetzt sie beim Regenerieren in Aufrufe von Operationen.
- **Die Wahrheit ist die Feature-Liste.** Die Zustände nach jedem Feature sind ein Cache und lassen sich jederzeit neu berechnen. Gespeichert werden die Features, optional der letzte Zustand (nach `compact`, mit den Namen), damit eine Datei schnell geöffnet ist.
- **Rollback-Marke:** Features dahinter werden nicht berechnet. Neue Features werden an der Marke eingefügt.

Warum: Eine lineare Liste ist für den Anwender vorhersagbar, und jedes Feature hat genau eine Eingabe, den Zustand nach seinem Vorgänger.

```
class Part
  Feature features[]           # In der Reihenfolge der Regenerierung
  usize rollback               # Anzahl der Features vor der Rollback-Marke
  NameCounters counters        # Nächste Nummer pro Art von Feature
  State? states[]              # Cache: states[i] ist der Zustand nach features[i], leer, wenn noch nicht berechnet
  BugSink sink                 # Schreibt die Reproduktionsdatei bei einem Bug im Kernel, von der Anwendung gesetzt (siehe Fehler)
  TraceLevel trace_level       # Stufe des Traces für jedes Feature, anfangs Off (siehe Trace)
  TraceSink? trace_sink        # Bekommt den Trace jedes Features, von der Anwendung gesetzt. Leer: Es wird nicht aufgezeichnet.
  u64 revision                 # Zählt jede Änderung an features, für den Tausch nach einem Neubau der Familie

  def regenerate!(usize from) -> Result<(), FeatureFailure>
    # Berechnet features[from] bis vor die Rollback-Marke neu, ersetzt den Cache und führt die Referenzen nach (siehe Nachführen).
    # Hält beim ersten Fehlschlag an. Jedes Feature läuft in Bug.guard: Ein Bug im Kernel wird gefangen, über sink aufgezeichnet
    # und als FeatureError.Internal gemeldet, die Zustände ab dem Feature werden geleert (siehe Fehler, Die Grenze).
    # Jedes Feature wird mit trace_level aufgezeichnet und an trace_sink gegeben (siehe Trace, An der Grenze).
  end

  def preview(usize from) -> Result<State, FeatureFailure>
    # Wie regenerate!, ändert aber weder den Cache noch eine Referenz. Gibt den letzten berechneten Zustand zurück.
  end

  def insert!(usize at, move Feature feature)
    # Fügt das Feature an der Stelle at ein (at ≤ rollback) und schiebt die Rollback-Marke dahinter
  end

  def move!(usize from, usize to) -> Result<(), ReorderError>
    # Verschiebt ein Feature. Fehler, wenn es danach vor einem Feature stünde, dessen Name in einer seiner Referenzen vorkommt
    # (Name.features), oder wenn ein Feature hinter to danach vor einem Feature stünde, auf das es verweist.
  end

  def remove!(usize at)
    # Löscht das Feature. Referenzen auf seine Objekte werden beim Regenerieren zu Fehlschlägen (siehe Fehlschläge).
  end

  def suppress!(usize at, bool suppressed)
    # Ein unterdrücktes Feature wirkt beim Regenerieren wie ein Feature, das nichts tut
  end

  def new_feature_name!(Token kind) -> Name
    # Zieht die nächste Nummer für die Art, z. B. Extrude 4, und gibt Name.numbered(leer, kind, Nummer) zurück
  end

  def rebuild!
    # Baut alle Zustände von vorn in eine neue World-Familie, siehe Neubau der Familie. Läuft in einem eigenen Thread,
    # der Tausch erfolgt im nächsten ruhigen Moment, wenn revision seit dem Start unverändert ist.
  end
end

class NameCounters
  u32 next[]     # Index: Wert des Tokens, Inhalt: nächste freie Nummer, anfangs FIRST_NUMBER

  def next!(Token kind) -> u32
    # Gibt die nächste Nummer für die Art zurück und zählt hoch
  end
end
```

```
trait Feature
  def name -> Name
    # Name des Features, z. B. Extrude 1, vergeben beim Anlegen über Part.new_feature_name!
  end

  def suppressed? -> bool

  def references -> &Reference[]
    # Alle Referenzen des Features, in fester Reihenfolge. Für das Umsortieren und das Nachführen.
  end

  def references_mut! -> &mut Reference[]
    # Für das Nachführen, gleiche Reihenfolge wie references
  end

  def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
    # Löst seine Referenzen über ctx auf, ruft Operationen auf und trägt das Ergebnis in ctx.state ein.
    # Gibt jedem neuen Face den Namen, den es nach den Regeln unter "Vergabe durch die Features" bekommt.
  end
end

class Regeneration
  &Part part
  Name feature                 # Name des Features, das gerade regeneriert wird
  State input                  # Zustand vor dem Feature, wird nicht verändert
  State state                  # Zustand, den das Feature aufbaut, anfangs ein Klon von input (O(1), siehe Arena)
  Resolution? resolutions[]    # Ergebnis je Referenz des Features, in der Reihenfolge von Feature.references, für das Nachführen

  def resolve!(usize index, Need need) -> Result<Resolution, ReferenceError>
    # Löst die Referenz Nummer index des Features gegen input auf (Reference.resolve) und merkt sich das Ergebnis
  end

  def created(Token role, Name sources[]) -> Name
    # Name.created(feature, role, sources): Name eines Objekts, das dieses Feature in der Rolle role aus sources erzeugt
  end

  def finish!
    # Ruft Namer.finish! auf, nachdem das Feature fertig ist (siehe Benennen am Ende eines Features). Kein Result: Ein Verstoß
    # gegen die Eindeutigkeit ist ein Bug (siehe Fehler).
  end
end
```

### Zustand nach einem Feature

- **Der Zustand ist eine [World](topologie.md#world)** mit allen Bodies in einer Familie von IDs, dazu eine geordnete Liste ihrer Bodies und die gelösten Sketches mit ihren Regions. Ein Body ist ein Körper aus Anwendersicht und immer ein zusammenhängendes Stück.
- **Wer ein Teil in der Mitte durchschneidet, erwartet zwei Körper.** Eine Operation, die einen Body zerlegt, legt die Stücke als weitere Bodies in derselben World an; die Topologie kann nichts anderes darstellen, und kopiert wird dabei nichts (siehe [Body](topologie.md#body)). Die Stücke tragen zunächst den Namen des Bodys und werden am Ende des Features unterschieden wie geteilte Faces.
- **Bodies dürfen sich berühren und überschneiden.** Die Invarianten der Topologie gelten nur innerhalb eines Bodys. Anwender brauchen getrennte Körper, die sich berühren, z. B. einen Formeinsatz in seiner Form.
- **Es wird nie automatisch vereinigt.** Features sagen ausdrücklich, was mit ihrem Ergebnis passiert, z. B. bei einer Extrusion „neuer Body“ oder „mit Body X vereinigen“.
- Solids und Sheets stehen in derselben Liste. Zwei getrennte Flächen sind zwei Sheet-Bodies.
- **Bodies haben Namen** wie alle anderen Objekte (siehe [Vergabe durch die Features](#vergabe-durch-die-features)). Bodies, die aus einem Body hervorgehen, treten an seine Stelle in der Liste, untereinander nach der [Ordnung](#ordnung) ihrer Namen geordnet. Nicht nach Geometrie, z. B. dem Schwerpunkt: Die Reihenfolge würde sich vertauschen, sobald sich ein Parameter ändert. Der Anzeigename („Körper 3“, umbenennbar) wird im Bauteil gespeichert und gehört nicht zum Kernel.

Assemblies sind etwas anderes (Instanzen von Bauteilen mit Transformation) und nicht Teil dieses Dokuments.

```
class State
  World world                  # Alle Bodies des Zustands, siehe Topologie
  BodyId bodies[]              # Die Bodies der World, geordnet, siehe oben
  NameIndex index              # Siehe Index
  SketchEntry sketches[]       # Alle bisher gelösten Sketches, in der Reihenfolge ihrer Features

  def candidates(Name name, EntityKind kind) -> Located[]
    # Alle Objekte der Art kind, die eine Wurzel mit name teilen: Faces, Edges und Vertices über den Index (siehe Index),
    # Bodies, Sketches, Sketch-Entities und Regions durch Durchlaufen der wenigen Bodies bzw. des Sketches, dessen Name in name vorkommt
  end

  def name_of(Located object) -> Name
    # Name des Objekts
  end

  def box(Name name, Name base) -> Box3?
    # Bounding Box des lebenden Objekts mit genau dem Namen name, im Koordinatensystem der Lage von base (frame_of).
    # Leer, wenn es kein solches Objekt gibt. Für den Abgleich, siehe Relation.
  end

  def frame_of(Name base) -> Transform
    # Koordinatensystem der Lage für Objekte, deren Name aus base hervorgeht, siehe Koordinatensystem der Lage
  end

  def same_geometry?(Located objects[]) -> bool
    # Wahr, wenn alle Objekte dieselbe Surface (Faces), Curve (Edges) bzw. denselben Point (Vertices) haben:
    # dasselbe geteilte Objekt oder bitgleiche analytische Daten. Rein kombinatorisch, ohne Toleranz.
  end

  def sketch(Name name) -> &SketchEntry?
    # Der gelöste Sketch mit diesem Namen
  end
end

class SketchEntry
  Name name                    # Name des Sketch-Features, z. B. Sketch 1
  Sketch sketch                # Gelöst
  Region regions[]             # Mit Namen, siehe Sketch
end

enum Located
  # Intern, für Index, Auflösen und Unterscheiden. Nach außen gehen Namen (siehe IDs bleiben im Kernel in der Topologie).
  Body(BodyId body)                              # IDs sind in der World des Zustands eindeutig, ein Body-Index ist nicht nötig
  Face(FaceId face)
  Edge(EdgeId edge)
  Vertex(VertexId vertex)
  Sketch(u32 sketch)                             # Index in State.sketches
  SketchEntity(u32 sketch, EntityId entity)
  Region(u32 sketch, u32 region)                 # Index in SketchEntry.regions
end

enum EntityKind
  Body
  Face
  Edge
  Vertex
  Sketch
  SketchEntity
  Region
end
```

### Regenerierung

- Ändert sich ein Feature, werden es und alle Features dahinter neu berechnet. Eine Analyse, welche davon unberührt bleiben, gibt es nicht. In einer linearen Liste bekommt jedes spätere Feature ohnehin eine neue Eingabe.
- **Vorschau** (z. B. beim Ziehen an einem Punkt): `Part.preview` rechnet neu, ohne den Cache zu ersetzen und ohne Referenzen nachzuführen. Übernommen wird erst beim Bestätigen mit `regenerate!`. Eine verworfene Vorschau gibt ihren Speicher über die [Arena](arena.md#freigeben) automatisch frei.
- **Am Ende jedes Features** benennt der Feature-Layer die neuen Objekte und macht gleichnamige eindeutig (siehe [Benennen am Ende eines Features](#benennen-am-ende-eines-features)).
- **Fehlschläge** halten die Regenerierung an (siehe [Fehlschläge](#fehlschlage)).

### Neubau der Familie

Jede Regenerierung verbraucht IDs, auch eine verworfene Vorschau, und die Familie einer World vergibt keine ID zweimal (siehe [Fallstricke der Arena](arena.md#fallstricke)). Überschreitet `id_count` einer Arena der aktuellen World `ID_REBUILD_THRESHOLD`, baut das Bauteil seine Zustände in eine neue Familie:

1. **Auslöser:** `regenerate!` und `preview` prüfen nach ihrem Lauf `id_count` aller Arenas des letzten Zustands.
2. **Neubau:** `rebuild!` regeneriert die Feature-Liste von vorn in eine neue World (`World.new`), derselbe Weg wie beim Öffnen einer Datei, in einem eigenen Thread. Er liest nur `features` und die Sketches, beides unveränderliche Werte, und schreibt in keine lebende World, verletzt also keine Regel der [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit). Dank [Determinismus](numerik.md#determinismus) entsteht bitgenau dasselbe Modell mit denselben Namen.
3. **Tausch:** Im nächsten ruhigen Moment, wenn `revision` seit dem Start des Neubaus unverändert ist, ersetzen die neuen Zustände `states`. Wurde geändert, wird der Neubau verworfen und später wiederholt. Zustände der alten Familie, die die Anwendung noch hält, bleiben gültige Werte, bis sie sie loslässt.

Warum das geht: IDs verlassen den Kernel nicht (siehe [IDs bleiben im Kernel](topologie.md#zugriff)). Referenzen sind Namen, die Anzeige kennt Namen, und der Neubau liefert dieselben Namen. Nichts außerhalb hält etwas, das ungültig würde.

Kosten: eine vollständige Regenerierung im Hintergrund (Sekunden), währenddessen doppelter Speicher für die Zustände. Weil jede Sitzung mit einer frischen Familie beginnt, läuft der Neubau erst nach etwa einer Stunde Ziehen in Summe an einem Bauteil, also selten. Wenn er stört, lassen sich alle Zustände der Familie auch gemeinsam umnummerieren, mit Erhalt der geteilten Knoten, in O(Speicher der Historie); das ist ein eigener Algorithmus und kommt erst, wenn Messungen ihn verlangen.

### Fehlschläge

- **Ein Feature schlägt ganz oder gar nicht fehl.** Gelingt es nur teilweise (z. B. 3 von 4 Edges einer Verrundung), schlägt es fehl. Ebenso, wenn das Ergebnis eine Prüfung nicht besteht oder eine Referenz nicht aufgelöst werden kann (siehe [Fehler beim Auflösen](#fehler-beim-auflosen)).
- **Ein Bug im Kernel** verhält sich nach außen wie ein Scheitern: Das Feature schlägt mit `FeatureError.Internal` fehl, der Zustand davor ist unversehrt, und eine Reproduktionsdatei wird geschrieben (siehe [Die Grenze](fehler.md#die-grenze)).
- **Die Regenerierung hält am fehlgeschlagenen Feature an.** Die Anwendung bleibt dort stehen, damit der Anwender es reparieren kann. Die Features dahinter werden erst berechnet, wenn es wieder gelingt.
- **Identitäten werden nie automatisch umgeschrieben.** Das [Nachführen](#nachfuhren) ersetzt nur den Namen einer Referenz durch den aktuellen Namen desselben Objekts. Auf ein anderes Objekt richtet nur der Anwender eine Referenz um.
- **Umsortieren:** Ein Feature darf nicht vor ein Feature geschoben werden, dessen Name in seinen Referenzen vorkommt (`Name.features`). Das lässt sich prüfen, ohne etwas auszuwerten.
- **Unterdrücken** wirkt für die Referenzen dahinter wie ein Feature, das nichts erzeugt. **Löschen** hinterlässt Referenzen, die der Anwender reparieren muss.

`FeatureFailure` und `FeatureError` sind unter [Was zurückkommt](fehler.md#was-zuruckkommt) definiert, alle Varianten mit ihrer Bedeutung im [Verzeichnis](fehler.md#verzeichnis).

```
enum ReorderError
  DependsOn(Name feature)      # Das verschobene Feature verweist auf feature, das danach hinter ihm stünde
end
```

## Referenzen

Eine Referenz ist der Verweis eines Features auf ein Objekt im Zustand vor ihm: die Edge eines Fillets, das Face, auf dem ein Sketch liegt, der Vertex einer End Condition „up to vertex“, der Body, auf den ein Cut wirkt, die Regions, die eine Extrusion extrudiert. Die Anwendung legt sie an, wenn der Anwender ein Objekt auswählt: Sie kennt das Objekt unter seinem Namen (siehe [IDs bleiben im Kernel](topologie.md#zugriff)) und übergibt die Referenz dem Feature als Parameter. Gespeichert wird der Name des Objekts zu diesem Zeitpunkt.

Was die Referenz bezeichnet, bestimmt, was später passiert. Ein Fillet auf einer Edge verrundet die Edges, die dieser Referenz entsprechen, nach einer Teilung also alle Stücke. Ein Fillet auf einem Face verrundet alle Edges, die das Face beim Regenerieren hat, auch neu entstandene. Ein Sketch auf einem Face braucht nur die Surface des Face, egal wie sich sein Rand ändert.

```
class Reference
  EntityKind kind
  Name name                    # Name des Objekts beim Anlegen, danach beim letzten Nachführen

  def new(State state, Name name) -> Result<Reference, ReferenceError>
    # Referenz auf das Objekt, das in state den Namen name trägt. Fehler Lost, wenn es keines gibt. Fehler Ambiguous, wenn name
    # irgendwo einen Schlüssel mit ambiguous enthält: Dann lässt es sich nicht verlässlich wiederfinden.
  end

  def resolve(State state, Need need) -> Result<Resolution, ReferenceError>
    # Sucht die Objekte, die der Referenz in state entsprechen, siehe Auflösen
  end

  def refreshed(State state, Resolution resolution) -> Reference?
    # Die nachgeführte Referenz, siehe Nachführen. Leer, wenn nichts nachzuführen ist.
  end
end

enum Need
  One      # Genau ein Objekt. Mehrere Treffer sind erlaubt, wenn sie dieselbe Geometrie haben (State.same_geometry?).
  Many     # Mindestens ein Objekt
end

class Resolution
  Located hits[]
  Relation relations[]         # Je Treffer, siehe Relation
  bool matched                 # Mindestens ein Glied wurde über den Abgleich zugeordnet, nicht über gleiche Schlüssel.
                               # Die Anwendung kann das anzeigen.
end

enum ReferenceError
  Ambiguous                    # Nur bei Reference.new: Das Objekt lässt sich nicht verlässlich wiederfinden
  WrongKind                    # Die Referenz hat eine andere Art, als das Feature an dieser Stelle braucht
  Lost                         # Kein Objekt entspricht der Referenz (bei Reference.new: kein Objekt dieses Namens)
  Unclear(Name candidates[])   # Mindestens ein Objekt lässt sich nicht verlässlich zuordnen. candidates: alle Treffer und alle unklaren.
  NotSingle(Name hits[])       # Need One, aber die Treffer haben verschiedene Geometrie
end
```

### Auflösen

```
class Reference
  def resolve(State state, Need need) -> Result<Resolution, ReferenceError>
    hits = []
    relations = []
    unclear = []
    for candidate in state.candidates(name, kind)
      relation = name.relate(state.name_of(candidate), state)
      match relation
        Disjoint -> nil
        Unclear  -> unclear.push(candidate)
        ...      -> hits.push(candidate), relations.push(relation)
      end
    end
    if hits.any?(Same)
      # Gibt es das referenzierte Objekt selbst, sind gleichnamige Neulinge (Twin) keine Stücke von ihm
      hits, relations = nur die Treffer mit Same
    end
    if !unclear.empty
      return Err(Unclear((hits + unclear).map(|c| state.name_of(c))))
    end
    if hits.empty
      return Err(Lost)
    end
    if need == One and hits.len > 1 and !state.same_geometry?(hits)
      return Err(NotSingle(hits.map(|c| state.name_of(c))))
    end
    hits, relations nach der Ordnung der Namen der Treffer sortieren
    Ok(Resolution(hits, relations, matched))
  end
end
```

- **Mehrere Treffer** sind der Normalfall nach einer Teilung: Eine Referenz auf ein Face, das inzwischen in zwei Stücke geteilt ist, trifft beide (`Inside`). Features, die mehrere Objekte verarbeiten können (Fillet, Offset Face, Draft, ein Boolean mit mehreren Ziel-Bodies), nehmen `Many`.
- **`One`** nehmen Features, die genau ein Objekt brauchen, z. B. die Ebene eines Sketches, „up to face“, ein Vertex als Bezugspunkt. Stücke eines geteilten Face haben dieselbe Surface, deshalb gelingt auch dann `One`. Treffer mit verschiedener Geometrie sind `NotSingle`, der Anwender wählt neu.
- **Ein unklarer Kandidat lässt das Feature fehlschlagen**, auch wenn es andere Treffer gibt. Sonst bliebe offen, ob das Ergebnis vollständig ist.
- **Die Reihenfolge der Treffer** ist die [Ordnung](#ordnung) ihrer Namen, nicht die Reihenfolge, in der der Index oder die Faces sie liefern. Die hängt von IDs ab, und neue Objekte bekommen bei jeder Regenerierung andere IDs (siehe [Fallstricke der Arena](arena.md#fallstricke)). Ein Feature, das Treffer nacheinander verarbeitet, bekommt sie so immer gleich.
- **Die Art prüft das Feature:** Braucht es an einer Stelle eine Edge und bekommt eine Referenz auf ein Face, ist das `WrongKind`. Ob die gefundene Geometrie passt (z. B. eine Ebene für einen Sketch), prüft das Feature selbst und schlägt sonst fehl.

### Fehler beim Auflösen

**Kein Treffer, ein unklarer Kandidat und verschiedene Geometrie bei `One` sind Fehler am Feature.** Das Feature schlägt fehl, die übrigen Referenzen bleiben erhalten, und der Anwender wählt nur die betroffene neu. Bei `Unclear` und `NotSingle` liefert der Fehler die Kandidaten als Namen, damit die Anwendung sie anzeigen kann (siehe [IDs bleiben im Kernel](topologie.md#zugriff)). Es wird nie still umgehängt: Ein stiller falscher Treffer ist schlimmer als ein sichtbarer Fehler.

### Nachführen

Nach einer erfolgreichen Regenerierung mit `regenerate!` ersetzt jede Referenz, die genau ein Objekt mit `Same` getroffen hat, ihren Namen durch den aktuellen Namen dieses Objekts, wenn beide Namen dieselben Glieder (Feature und Art, siehe [Glieder](#glieder)) haben. Sonst bleibt sie unverändert, insbesondere bei `Inside`, `Contains` und `Overlaps`.

```
class Reference
  def refreshed(State state, Resolution resolution) -> Reference?
    # Neuer Name state.name_of(hit), wenn resolution genau einen Treffer mit Same hat, dessen Name dieselben Glieder (Feature und Art)
    # hat wie name, und der Name nicht derselbe Knoten ist. Sonst leer.
  end
end
```

Warum: Der Name enthält die Belege für den Abgleich (Umgebung und Lage, siehe [SplitGroup](#gruppen)). Viele kleine Änderungen hintereinander würden die Belege von der Auswahl immer weiter vom aktuellen Modell entfernen, bis der Abgleich unklar wird. Nachgeführt vergleicht jede Regenerierung mit der vorigen.

Warum nur bei `Same` und gleichen Gliedern: Eine Referenz auf ein Stück, die nach dem Wegfall der Teilung das Ganze trifft (`Contains`), würde durch das Nachführen zur Referenz auf das Ganze. Kommt die Teilung wieder, träfe sie alle Stücke statt des gewählten. Ebenso, wenn eines von zwei Twins (siehe [Glieder](#glieder)) übrig ist und als `Same` erkannt wird.

Die Vorschau führt nicht nach, sonst veränderte ein verworfenes Ziehen die Referenzen. Das Nachführen ist Teil des Bauteils und wird mit Undo zurückgenommen.

## Benennen am Ende eines Features

Am Ende jedes Features bringt der Feature-Layer die Namen in Ordnung. Er bearbeitet nur Objekte, die das Feature verändert oder angelegt hat, die Kosten hängen also nicht von der Größe der Bodies ab.

### Ablauf

1. **Änderungen finden:** Die World wird mit der World des Eingangszustands verglichen, Arena für Arena über `Arena.diff`. Das liefert die neuen, geänderten und gelöschten Bodies, Faces, Edges und Vertices in O(Änderungen), weil unveränderte Teilbäume der Arena geteilt sind und übersprungen werden (siehe [Vergleichen](arena.md#vergleichen)). Importierte Bodies werden beim Import in die Familie der World umnummeriert und erscheinen als neu.
2. **Faces unterscheiden:** Unter den neuen und geänderten Faces werden die Namen gesucht, die mehr als ein lebendes Face trägt. Jede solche Gruppe wird [unterschieden](#gleichnamige-objekte-unterscheiden).
3. **Edges:** Neue Edges ohne Namen bekommen `Name.edge` aus den Namen ihrer Faces nach Schritt 2 eingetragen (siehe [Namen an den Objekten](#namen-an-den-objekten)). Gruppen gleichnamiger Edges werden unterschieden.
4. **Vertices:** ebenso mit `Name.vertex` aus den Faces und, am Rand eines Sheets, den Rand-Edges nach Schritt 3.
5. **Bodies:** Jeder Body trägt seinen Namen vom Anlegen, ein neuer `created(Body, [])`, also nach dem Feature. Ein Body, der aus einem Body des Eingangszustands hervorgeht, behält dessen Namen, Stücke tragen zunächst den Namen des Ganzen. Gruppen werden unterschieden.
6. **Index und Prüfung:** Der [Index](#index) wird für die geänderten Objekte nachgetragen, und die Eindeutigkeit wird geprüft (siehe [Prüfung](#prufung)).

Die Reihenfolge ist fest, damit die unterschiedenen Faces in die Namen der neuen Edges eingehen und diese in die der Vertices. Beispiel O-Ring-Nut: Der Torus der Nut zerlegt die ebene Oberseite in ein Stück innen und eins außen. Die zwei Kreise, in denen er sie trifft, heißen deshalb nach verschiedenen Stücken.

### Gleichnamige Objekte unterscheiden

Eine Gruppe sind alle lebenden Objekte einer Art mit demselben Namen `base`. Jedes Mitglied bekommt ein [Glied](#glieder) mit dem Feature, einem Schlüssel und einer gemeinsamen [SplitGroup](#gruppen):

- **Art des Glieds:** `Piece`, wenn es im Eingangszustand ein Objekt mit dem Namen `base` gab, das Objekt also geteilt wurde. Alle Stücke bekommen ein Glied, auch das, das die ID des Originals behalten hat: Sonst träfe eine Referenz auf das ungeteilte Original still eines der Stücke. Sonst `Twin`: Mehrere Objekte sind im Feature mit demselben Namen entstanden.
- **Neulinge neben einem Original:** Lebt ein Objekt mit dem Namen `base` unverändert weiter (z. B. eine Edge zwischen A und B) und entsteht im Feature ein weiteres mit demselben Namen (eine zweite Edge zwischen A und B), behält das alte seinen Namen. Nur die neuen bekommen `Twin`-Glieder, ihre Schlüssel werden aber unter Einbeziehung des alten berechnet, damit sie sich von ihm unterscheiden.

Der Schlüssel entsteht in zwei Stufen:

1. **Umgebung:** Für jedes Mitglied die Menge der Namen seiner Umgebung, wie sie zu Beginn des Schritts sind:

   | Art | Umgebung |
   |---|---|
   | Face | die Faces jenseits seiner Edges |
   | Edge | die Faces an ihren Vertices, ohne ihre eigenen Faces. Leer bei einer Ring-Edge. |
   | Vertex | seine Edges |
   | Body | seine Faces |

   Daraus wird entfernt, was alle Mitglieder gemeinsam haben. Vom Rest bilden die `NAME_AROUND_LIMIT` kleinsten Namen nach der [Ordnung](#ordnung) die `Evidence::Around`. Namen, die `ambiguous?` sind, gehen nicht ein, weil ihr Rang nicht verlässlich ist (siehe unten). Haben alle Mitglieder verschiedene Umgebungen, ist der Schlüssel damit fertig (`rank` = `NO_RANK`).
2. **Lage:** Mitglieder mit gleicher Umgebung werden nach ihrer Bounding Box im [Koordinatensystem der Lage](#koordinatensystem-der-lage) geordnet, lexikographisch nach (min.x, min.y, min.z, max.x, max.y, max.z), mit exaktem Vergleich der Zahlen. `rank` ist die Position ab `FIRST_NUMBER`. Stimmen die sechs Zahlen zweier Mitglieder innerhalb der [linearen Auflösung](toleranzen.md#globale-genauigkeit) überein, bekommen beide `ambiguous`: Ihre Bounding Boxes sind geometrisch dieselbe, nichts unterscheidet sie verlässlich.

Ein Mitglied, das sich nur über die Lage unterscheidet, behält trotzdem seine Umgebung im Schlüssel. Der Abgleich nutzt sie, wenn sich die Gruppe ändert.

```
class Namer
  def finish!(mut Regeneration ctx)
    # Die Schritte unter "Ablauf", in dieser Reihenfolge. Ein Face ohne Namen oder zwei Objekte mit demselben Namen sind Bugs:
    # Bug.raise mit Unnamed bzw. DuplicateName (siehe Fehler).
  end

  def distinguish(Regeneration ctx, Name base, Located members[], bool kept[]) -> Name[]
    # Unterscheidet eine Gruppe gleichnamiger Objekte und gibt ihre neuen Namen zurück, in der Reihenfolge von members.
    # kept[i]: members[i] ist ein Original, das seinen Namen behält (Neulinge neben einem Original). Es geht in die Schlüssel
    # der anderen ein, bekommt aber selbst kein Glied (sein Eintrag im Ergebnis ist base).
    around = members.map(|m| around_of(ctx.state, m))           # Umgebung je Mitglied, als Menge von Namen
    common = Durchschnitt aller Mengen in around
    evidence = around.map(|a| Around(smallest(a − common, NAME_AROUND_LIMIT)))    # die kleinsten nach Name.cmp
    frame = ctx.state.frame_of(base)
    boxes = members.map(|m| Bounding Box von m im Koordinatensystem frame)
    keys = []
    for jedes Mitglied i
      same = alle Mitglieder mit evidence gleich evidence[i]
      if same.len == 1
        keys[i] = Key(evidence[i], NO_RANK, false)
      else
        rank = FIRST_NUMBER + Position von i in same, geordnet lexikographisch nach boxes
        ambiguous = ein anderes Mitglied von same hat eine Box, die in allen sechs Zahlen innerhalb der linearen Auflösung liegt
        keys[i] = Key(evidence[i], rank, ambiguous)
      end
    end
    group = Shared(SplitGroup(keys, boxes))
    kind = Piece, wenn ctx.input ein Objekt mit dem Namen base hat, sonst Twin
    members.map(|m, i| kept[i] ? base : Name.linked(base, Link(kind, ctx.feature, keys[i], group)))
  end

  def around_of(State state, Located member) -> Name[]
    # Umgebung nach der Tabelle oben
  end
end
```

Ambiguous haben zwei Mitglieder nur, wenn ihre Bounding Boxes übereinstimmen und auch ihre Umgebung gleich ist, z. B. zwei ineinander gewundene Streifen auf einem Zylindermantel, die ein Split Face mit zwei Helices erzeugt. Ihr Name ist trotzdem eindeutig, weil `rank` sie durchzählt. Stimmen ihre Boxes sogar bitgenau überein, zählt die Reihenfolge, in der die Operation sie angelegt hat. Das ist die einzige Stelle, an der nicht die Struktur oder die Geometrie einen Namen festlegt. Sie ist trotzdem deterministisch, weil an einem Body nur ein Thread in fester Reihenfolge schreibt (siehe [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit)). Davon hängen keine Referenzen und keine Schlüssel ab: Auf diese Objekte und auf Objekte, deren Namen sie enthalten, gibt es keine Referenz, und sie gehen in kein `Evidence::Around` ein. Abhängig bleibt die Reihenfolge, in der eine Referenz auf ihr Ganzes sie als Treffer liefert. Sie ist bei jeder Regenerierung desselben Modells dieselbe; ob eine Änderung am Modell sie vertauschen und damit ein Ergebnis ändern kann, hängt davon ab, ob die Operationen unabhängig von der Reihenfolge ihrer Eingaben sind. Das ist nicht festgelegt (siehe [Offene Fragen](#offene-fragen)).

Warum Umgebung vor Lage: Die Umgebung gehört zu dem, was das Feature erzeugt, und hängt nicht von Maßen ab. Ein Stück behält seinen Schlüssel, solange es an dieselben Objekte grenzt, egal wohin es wandert. Nach Lage allein ließen sich häufige Fälle nicht verlässlich wiederfinden: Ein Face, das um die Mitte eines anderen herum wandert, tauscht seinen Rang.

Warum nicht alle Nachbarn, sondern ohne das Gemeinsame: Was alle Mitglieder haben, unterscheidet nichts. Ohne es bleiben die Schlüssel kurz, und eine Änderung an einem Nachbarn, den alle teilen, ändert keinen Schlüssel.

Warum höchstens `NAME_AROUND_LIMIT` Namen: Ein Face einer Platte mit tausend Bohrungen hätte sonst tausend Namen im Schlüssel, ein Body alle seine Faces. Für kleine Mengen ist die Auswahl die ganze Menge. Für große sind es die kleinsten nach der Ordnung, also vor allem Namen aus Features mit kleiner Nummer und kleinen Entities. Weil alte und neue Schlüssel nach derselben Regel ausgewählt werden, sind sie vergleichbar: Ein Name, der in beiden Mengen liegt und in beiden zu den kleinsten gehört, steht in beiden Schlüsseln.

Warum Bounding Boxes und nicht der Parameterraum der Surface: Im Parameterraum fallen Stücke auf periodischen Flächen und gegenüberliegende Stücke zusammen, z. B. die zwei Vertices, in denen sich die Mäntel eines T-Stücks aus gleich dicken Zylindern oben und unten treffen. Im Raum liegen sie weit auseinander. Die Box enthält auch die Ausdehnung, damit z. B. die innere und die äußere Hälfte eines Torus, die denselben Mittelpunkt haben, verschieden sind. Der Rang selbst kann bei kleinen Änderungen kippen. Deshalb vertraut das Auflösen einem Rang nie allein, sondern prüft ihn über den [Abgleich](#abgleich).

### Koordinatensystem der Lage

Die Bounding Boxes einer Gruppe werden im Koordinatensystem des Sketches berechnet, der unter allen Sketches, die im Namen `base` vorkommen, den kleinsten Namen hat, also die kleinste Nummer (`Name.smallest_sketch`). Kommt kein Sketch vor (z. B. bei importierten Faces), gilt das Weltkoordinatensystem.

Warum: Dreht der Anwender die Ebene eines Sketches oder kehrt ihre Normale um, dreht sich die Gruppe mit ihr. Im Weltkoordinatensystem tauschten dabei links und rechts, im Koordinatensystem des Sketches nicht. Warum der kleinste Sketch: Welche Sketches in einem Namen vorkommen, ändert sich nicht, wenn Teile neue Glieder bekommen, das Koordinatensystem bleibt also dasselbe.

Die Bounding Box kommt aus der [Auswertung](auswertung.md#bounding-boxes): aus den Extremen bzw. Kontrollpunkten der Geometrie über dem (u, v)-Bereich des Face, in das Koordinatensystem transformiert. Sie muss nicht eng sein, aber bitgenau reproduzierbar (siehe [Determinismus](numerik.md#determinismus)).

### Prüfung

**In einem Zustand tragen keine zwei Faces, Edges, Vertices oder Bodies denselben Namen.** Das gilt über alle Bodies, sonst träfe eine Referenz Objekte in mehreren Bodies. Schritt 6 prüft das für jedes neue und geänderte Objekt über den Index. Ein Verstoß ist ein Bug (`DuplicateName`, siehe [Kernel-Bugs](fehler.md#kernel-bugs)): Das Feature schlägt mit `FeatureError.Internal` fehl.

`check_topology` prüft, dass am Ende eines Features jedes Face, jede Edge und jeder Vertex einen Namen hat (siehe [Topologie](topologie.md#namen)).

## Index

Der Zustand hat einen `NameIndex` über alle Faces, Edges und Vertices seiner World, der jede [Wurzel](#wurzeln) auf die Objekte abbildet, die sie tragen. Alle Stücke eines Face teilen sich die Wurzel und stehen unter demselben Eintrag; die Edges zwischen Stücken von A und Stücken von B stehen unter `Edge(A, B)`. Ein verschmolzenes Objekt steht auch unter den Wurzeln seiner Teile. Bodies stehen nicht im Index, sie sind wenige und werden durchlaufen.

Warum über alles: Eine Referenz wird für jede Art gleich aufgelöst, mit einem Nachschlagen pro Wurzel. Edges und Vertices nur über ihre Faces zu suchen (die Faces zu A und zu B, dann die Edges dazwischen) wäre ein Fünftel so groß, aber zweistufig und nicht vollständig: Nach Delete Face trägt die Rand-Edge weiter `Edge(A, B)`, aber es gibt kein Face A mehr, über das sie zu finden wäre. Der Index kostet ≈ 390 Byte pro Face, davon ≈ 330 für Edges und Vertices (siehe [Kosten](#kosten)), ein Zehntel dessen, was die Tessellierung für die Anzeige braucht.

```
class NameIndex
  PersistentMap<Name, IndexEntry[]> entries        # Wurzel → Objekte der World mit dieser Wurzel

  def candidates(World world, Name name, EntityKind kind) -> Located[]
    # Objekte der Art kind, die eine der Wurzeln von name tragen: ein Nachschlagen pro Wurzel
  end

  def insert!(Name name, IndexEntry entry)
    # Trägt entry unter allen Wurzeln von name ein
  end

  def remove!(Name name, IndexEntry entry)
    # Entfernt entry unter allen Wurzeln von name
  end
end

enum IndexEntry
  Face(FaceId face)
  Edge(EdgeId edge)
  Vertex(VertexId vertex)
end
```

`PersistentMap` ist eine Hash Array Mapped Trie (HAMT) nach denselben Prinzipien wie die [Arena](arena.md): Knoten in `Shared`, Ändern durch Path Copying, Klonen in O(1). Der Hash des Schlüssels wird in Gruppen von `NAME_INDEX_BITS` Bits zerlegt und wählt den Weg durch den Baum. Im Blatt stehen die Schlüssel selbst, und gefunden ist ein Eintrag nur, wenn sein Schlüssel mit `==` gleich ist. Haben zwei verschiedene Schlüssel denselben Hash, stehen beide im selben Blatt. Anders als die Arena speichert ein Knoten nur seine belegten Kinder, mit einer Bitmaske, die sagt, welche der 32 Positionen belegt sind (die übliche Form einer HAMT): IDs liegen dicht, Hashes zufällig, und in den unteren Ebenen wären feste Knoten mit 32 Kindern fast leer. So teilen die Indizes aller Zustände ihre unveränderten Teile, und ein Feature, das k Objekte anlegt oder ändert, kopiert O(k log n) Knoten: etwa 15 KB für die rund 100 Objekte eines typischen Features (siehe [Kosten](#kosten)), ohne die Bitmaske wären es etwa 50 KB.

```
class PersistentMap<K, V>
  # K braucht hash und ==. Gleiche Schlüssel haben gleiche Hashes, verschiedene dürfen gleiche haben.
  def get(K key) -> &V?
  def set!(move K key, move V value)
  def remove!(K key)
  def clone -> PersistentMap<V>
    # O(1), teilt alle Knoten
  end
end
```

## Vergabe durch die Features

**Namen hängen nur davon ab, was ein Feature erzeugt, nie davon, wie es umgesetzt ist.** Ein Extrude mit `Remove` kann ein Werkzeug bauen und abziehen oder Surfaces direkt zurechtschneiden, eine Verrundung arbeitet ohne Boolean. Würde die Umsetzung die Namen bestimmen, bräche jede Optimierung gespeicherte Referenzen.

1. **Operationen erfinden keine Namen.** Jedes neue Face bekommt seinen Namen vom Feature, als Parameter der Operation, z. B. eine Extrusion für jede Profilkurve den Namen ihrer Seitenfläche. Ohne Namen kann ein Face nicht angelegt werden. Teilen und Verschmelzen pflegt die Topologie, das Unterscheiden und die Namen der Edges und Vertices der Feature-Layer.
2. **Der Erzeuger ist immer das Feature**, nie ein interner Aufruf einer Operation. Die Rolle beschreibt, was der Anwender sieht, nicht, womit eine Umsetzung arbeitet: Die Deckel eines Extrude mit `Remove` heißen `Start` und `End` wie mit `NewBody`, egal ob die Umsetzung einen Werkzeug-Body abzieht oder nicht.
3. **Quellen sind Namen**, z. B. die Sketch-Entity einer Seitenfläche oder die Edge einer Verrundungsfläche. `Name.created` behandelt sie als Menge.
4. **Nie eine laufende Nummer in der Reihenfolge eines Algorithmus**, z. B. keine Nummer für Verrundungsflächen. Mehrere Objekte mit gleichem Namen unterscheidet der Feature-Layer am Ende des Features. Gespeicherte Nummern (Instanzen eines Patterns, Index in einer importierten Datei) sind erlaubt, als `Evidence::Stored`.
5. **Was eine Operation nicht berührt, bleibt dasselbe Objekt.** Ein Face oder eine Edge darf nicht gelöscht und gleich wieder angelegt werden, sonst bekäme es einen neuen Namen.
6. **Verschiedene Umsetzungen liefern dieselben Namen.** Gibt es für ein Feature mehrere Wege (z. B. einen schnellen Pfad für einfache Fälle), prüft ein Test, dass sie dieselben Namen ergeben.

| Feature | Neue Faces: Rolle [Quellen] | Bemerkung |
|---|---|---|
| Extrude | `Side` [Entity], `Start` [Regions], `End` [Regions] | Pro Profil, also zusammenhängender Vereinigung der gewählten Regions, ein Deckel mit allen Regions des Profils als Quellen. Trägt eine Entity mehrere Stücke zum Rand bei, entstehen Twins. Bei offenem Profil als Sheet benennt das Feature auch die Rand-Edges: `StartEdge` [Entity], `EndEdge` [Entity], `SideEdge` [Entity am Ende des Profils]. |
| Extrude mit `Remove` oder `Intersect` | `Side` [Entity], `Start` [Regions], `End` [Regions] | Dieselben Namen wie mit `NewBody`, damit Referenzen das Umschalten der Ergebnisart überdauern (siehe [Extrude](features.md#extrude)); es gibt kein eigenes Cut-Feature. Ein Ende, das durch alles geht oder außerhalb des Materials liegt, erzeugt kein Face. Liegt das Werkzeug ganz im Material (z. B. ein würfelförmiger Hohlraum in einer Kugel), bleiben `Start` und `End` beide. |
| Revolve | `Side` [Entity], bei weniger als 360° `Start` und `End` [Regions] | Eine Entity auf der Achse erzeugt kein Face. Ein revolved Cut, der Material entfernt (z. B. für Bohrungen, die die Anwendung als Hole anbietet), hat dieselben Rollen. |
| Sweep | `Side` [Entity, Segment des Pfads], `Start`, `End` [Regions] | Geschlossener Pfad: keine Deckel |
| Loft | `Side` [Entities aller Schnitte, die beitragen], `Start`, `End` | Loft auf einen Punkt: kein Deckel an diesem Ende |
| Fillet, Chamfer | `Blend` [Edge], `Corner` [Vertex] | Mehrere Flächen an einer Ecke werden als Twins unterschieden. |
| Hollow | `Inner` [Face] | Entfernte Faces sind gelöscht. |
| Thicken | `Front` [Face], `Back` [Face], `Side` [Rand-Edge] | |
| Fill, Boundary Surface | `Patch` [Rand-Edges] | |
| Pattern, Mirror | `Copy` [Original], bei Pattern mit Glied `Twin` und `Stored`: Koordinate der Instanz, z. B. (2, 3) | Edges und Vertices der Kopien bekommen ihre Namen aus den kopierten Faces. Feature-Pattern: Jeder Name, den die Instanz vergibt, wird zur Kopie dieses Namens. |
| Split Body | `Front` [Werkzeug-Face], `Back` [Werkzeug-Face] | |
| Import | `Face` [], mit Glied `Twin` und `Stored`: Index des Face in der Datei | Stabil, solange sich die Datei nicht ändert |
| Boolean, Split Face, Trim, Draft, Offset Face, Move Face, Extend, Delete Face | keine | Jedes Face des Ergebnisses ist ein Face oder ein Stück eines Face der Eingabe. Neu sind nur Edges und Vertices. |
| Knit, Merge Faces | keine | Verschmolzene Faces und Edges bekommen `Merged`. |
| jedes Feature, das Bodies erzeugt | Body: `Body` [] | Ein Body, der aus einem Body der Eingabe hervorgeht, behält dessen Namen. Beim Vereinigen behält ihn das Ziel. |

Die Spalte „Neue Faces“ ist der Vertrag des Features, nicht seine Umsetzung: Ein Boolean, der intern neue Faces anlegt, muss ihnen die Namen der Faces der Eingabe geben, aus denen sie stammen.

Warum die Regions als Quellen der Deckel, auch wenn der Sketch nur eine hat: Sonst änderte sich der Name des Deckels, sobald der Anwender eine zweite Region zeichnet, und Referenzen auf ihn träfen beide Deckel. Warum ein Deckel pro Profil statt pro Region: Zwei angrenzende gewählte Regions ergeben einen Deckel, nicht zwei.

## Namen an den Objekten

Jeder Body, jedes Face, jede Edge und jeder Vertex trägt einen `Name`. Body und Face bekommen ihn beim Anlegen vom Feature. Edges und Vertices bekommen ihn am Ende des Features, in dem sie entstehen; bis dahin ist ihr `name` leer. Entweder gibt das Feature ihn vor (Rand-Edges eines Sheets), oder der Feature-Layer bildet ihn in den Schritten 3 und 4 des [Ablaufs](#ablauf): `Name.edge` aus den Namen der Faces der Edge, `Name.vertex` aus den Namen der Faces und, am Rand eines Sheets, der Rand-Edges um den Vertex. Die Methoden der World pflegen die Namen (siehe [Topologie](topologie.md#namen)):

| Was mit dem Objekt passiert | Name |
|---|---|
| verschoben oder verändert | bleibt |
| die Umgebung verändert: ein Face daran umbenannt, verschmolzen oder gelöscht (Delete Face), eine Lane dazu (Knit) | bleibt |
| geteilt | Alle Stücke bekommen den Namen des Originals. Am Ende des Features bekommen sie Glieder. |
| verschmolzen | `Name.merged` aus den Namen aller beteiligten Objekte |
| in einen anderen Body übernommen (z. B. im Boolean) | wandert mit |
| neues Face | vom Feature vorgegeben, ohne Namen kann es nicht angelegt werden |
| neue Edge, neuer Vertex | vom Feature vorgegeben (Rand-Edges eines Sheets), sonst am Ende des Features aus den Faces |

**Edges und Vertices heißen nach ihren Faces zur Zeit ihrer Entstehung**, am Ende des Features, in dem sie entstehen. Danach bleibt der Name an ihnen, auch wenn ihre Faces später geteilt, verschmolzen, umbenannt oder gelöscht werden. Ein Name wird nie aus der Umgebung neu berechnet; er ist ein Attribut wie `facing`.

Warum nicht aus den aktuellen Faces berechnet: Dann schlüge jede Änderung eines Face auf alle seine Edges durch, auch auf die, die gar nicht betroffen sind. Wird z. B. der Innenmantel eines Rohrs weiter oben geteilt, hieße die unveränderte Edge am Boden anders, und nach Delete Face hätte die Rand-Edge nur noch ein Face im Namen.

**Rand-Edges eines Sheets** haben nur ein Face, `Name.edge` hat dann einen Teil. Die vier Rand-Edges eines rechteckigen Sheets hießen alle gleich und ließen sich nur über die Lage unterscheiden. Features, die Sheets erzeugen, benennen sie deshalb selbst (siehe [Vergabe](#vergabe-durch-die-features)). Ein Vertex am Rand eines Sheets nimmt seine Rand-Edges in den Namen auf.

Kosten: ein Pointer (8 Byte) und ein Knoten (≈ 80 Byte) pro Body, Face, Edge und Vertex, siehe [Kosten](#kosten). Lanes, Loops und Shells haben keine Namen.

## Sketch

Ein Sketch ist ein Feature und heißt wie jedes Feature, z. B. Sketch 1. Seine Punkte, Entities, Constraints und Regions haben Namen nach demselben [Aufbau](#aufbau); die Anwendung bearbeitet den Sketch nur über diese Namen (siehe [IDs bleiben im Kernel](topologie.md#zugriff)). Der Sketch kennt dafür nur das Modul Namen, nicht die Topologie.

| Objekt | Name | z. B. |
|---|---|---|
| Entity, neu gezeichnet | `numbered(Sketch, Art, n)`, Nummer pro Sketch und Art ab `FIRST_NUMBER`, nie wiederverwendet | Sketch 1 / Line 3 |
| Punkt | `numbered(Sketch, SketchPoint, n)`, ebenso | Sketch 1 / Point 7 |
| Constraint | `numbered(Sketch, Constraint, n)`, ebenso | Sketch 1 / Constraint 12 |
| Stück nach Split oder Trim | Name des Originals mit Glied `Piece`, Feature ist der Sketch, Schlüssel `Stored` mit einer Nummer aus dem Zähler des Sketches für Stücke. Das Original ist gelöscht. | Sketch 1 / Line 3 ‹Sketch 1: Piece, Stored 1› |
| Stück eines Stücks | ebenso, ein weiteres Glied | Sketch 1 / Line 3 ‹Sketch 1: Piece, Stored 1› ‹Sketch 1: Piece, Stored 4› |
| Ableitung aus dem Modell (Convert Entities, Offset von Edges) | `numbered(Sketch, Convert bzw. Offset, n)` | Sketch 2 / Offset 1 |
| Entity einer Ableitung | `created(Ableitung, Projected, [Name der Edge im Modell])`, die Ecken eines Offsets `created(Ableitung, Corner, [Edge, Edge])` | Sketch 2 / Offset 1 · Projected(Edge(…)) |
| Region | `created(Sketch, Region, [])` mit Glied `Twin`, Schlüssel `Bounded`: jede begrenzende Entity mit der Seite, auf der die Region liegt | Region(Sketch 1) ‹Sketch 1: Twin, Bounded(Circle 1 Left, Circle 2 Right)› |

- **Gelöscht und neu gezeichnet ist ein neues Objekt.** Referenzen auf Faces aus der alten Entity schlagen fehl.
- **Stücke sind Stücke des Originals.** Ein Trim im Sketch lässt Referenzen auf Faces aus der Entity nicht fehlschlagen: Die Seitenfläche aus Line 3 ‹Sketch 1: Piece, Stored 1› ist `Inside` der Seitenfläche aus Line 3. Die Nummer des Stücks wird beim Trimmen vergeben und gespeichert, sie hängt also nicht von der Geometrie ab.
- **Entities einer Ableitung heißen nach ihrer Quelle, nicht nach einem Zähler.** Die Ableitung speichert eine Referenz (z. B. auf ein Face und damit seinen ganzen Rand). Bei jeder Regenerierung löst das Sketch-Feature sie auf, bildet die Curves in die Ebene des Sketches ab und übergibt sie dem Sketch als feste Entities mit ihren Namen, bevor er gelöst wird. Bekommt der Rand eine Edge dazu, kommt eine Entity dazu.
- **Regions** werden beim Lösen berechnet und benannt, nicht gespeichert. Die Seite gilt in Richtung der Entity gesehen, bei Kreisen gegen den Uhrzeigersinn (das Innere liegt links). Die Seite ist nötig, weil zwei Regions von denselben Entities begrenzt sein können: Eine Line durch einen Kreis ergibt zwei Hälften, die eine links, die andere rechts der Line. Haben mehrere Regions dieselben Bounds (z. B. die beiden Enden einer langen Ellipse außerhalb eines Kreises um denselben Mittelpunkt), werden sie wie unter [Gleichnamige Objekte unterscheiden](#gleichnamige-objekte-unterscheiden) nach Lage im Koordinatensystem des Sketches geordnet.
- **Referenzen auf Regions** (z. B. die Regions einer Extrusion) werden gegen die Regions des Sketches aufgelöst, mit `Many`. Teilt der Anwender eine gewählte Region mit einer neuen Line, entsprechen beide Hälften der alten Region (siehe [Abgleich](#abgleich)), und die Extrusion bleibt gleich.

Warum Regions nicht durchgezählt werden: In der Ebene gibt es keine natürliche Reihenfolge. Nach Lage zu zählen hieße, dass zwei Regions still ihre Nummern tauschen, wenn sie aneinander vorbeiwandern. Der Name aus den Entities bleibt an der Region, egal wohin sie wandert.

## Beispiel: Zylinder mit Nut

Sketch 1 liegt auf Top und enthält Circle 1. Extrude 1 erzeugt einen Zylinder. R steht für die Region Region(Sketch 1) ‹Sketch 1: Twin, Bounded(Circle 1 Left)›.

| Objekt | Name |
|---|---|
| Mantel | M = Extrude 1 · Side(Sketch 1 / Circle 1) |
| Boden | Extrude 1 · Start(R) |
| Deckel | D = Extrude 1 · End(R) |
| Kreis-Edge oben | Edge(M, D), am Ende von Extrude 1 vergeben |

Extrude 2 mit `Remove` schneidet mit Circle 1 aus Sketch 2 auf Front durch alle. Der Kreis liegt so, dass die Bohrung eine Nut quer über den Deckel zieht. W ist die Wand der Nut, Extrude 2 · Side(Sketch 2 / Circle 1).

| Objekt nach Extrude 2 | Name | Warum |
|---|---|---|
| zwei Hälften des Deckels | D ‹Extrude 2: Piece, Rank 1›, D ‹Extrude 2: Piece, Rank 2› | Beide grenzen an M und W, die Umgebung ohne das Gemeinsame ist leer. Rang nach x von Sketch 1. |
| zwei Bögen der Kreis-Edge oben | Edge(M, D) ‹Extrude 2: Piece, Rank 1›, … Rank 2 | Die Stücke erben den Namen aus Extrude 1, obwohl D inzwischen Glieder trägt. Beide enden an W. |
| zwei Geraden zwischen Deckel und Nut | Edge(D ‹…Rank 1›, W), Edge(D ‹…Rank 2›, W) | Neu in Extrude 2, nach Schritt 3 aus den Hälften gebildet, verschieden durch die Hälften |
| zwei Kurven zwischen Mantel und Nut, vorn und hinten | Edge(M, W) ‹Extrude 2: Twin, Rank 1›, … Rank 2 | Neu und gleichnamig, beide berühren beide Hälften des Deckels, die Umgebung ohne das Gemeinsame ist leer. Rang nach y von Sketch 1. |
| Mantel, Nut | M und W, ohne Glied | Der Mantel bleibt zusammenhängend und behält seinen Namen. |

Referenzen dahinter:

- **Fillet 1 auf der Kreis-Edge oben, angelegt, bevor Extrude 2 eingefügt wurde:** Die Referenz Edge(M, D) findet über die Faces zu M und D beide Bögen, beide `Inside`. Das Fillet verrundet beide.
- **Offset Face auf dem Deckel, angelegt vor Extrude 2:** trifft beide Hälften.
- **Fillet 2 auf dem ersten Bogen, angelegt nach Extrude 2:** Der Rang wird nie allein geglaubt. Der Abgleich vergleicht die Boxes der Bögen von damals mit denen von heute. Wandert die Nut ein wenig, bleibt die Zuordnung klar, und das Fillet trifft denselben Bogen (`Same`, nachgeführt). Wandert die Nut vom Deckel herunter, gibt es nur noch die ganze Kreis-Edge, `Contains`: Fillet 2 verrundet sie ganz.
- **Sketch 3 auf einer Hälfte des Deckels (`One`):** trifft sie, und ohne Nut den ganzen Deckel.
- **Tiefere Nut:** Ist der Kreis größer als der Zylinder, trennt Extrude 2 ihn in zwei Bodies, Extrude 1 · Body() ‹Extrude 2: Piece, Around(…)›, unterschieden durch ihre Faces. Ein Feature, das „den Body aus Extrude 1“ referenziert und `Many` nimmt (z. B. ein weiteres Extrude mit `Remove`), trifft beide. Der Mantel zerfällt in zwei Stücke, eines grenzt an den Deckel, das andere an den Boden: M ‹Extrude 2: Piece, Around(D)› und M ‹Extrude 2: Piece, Around(Extrude 1 · Start(R))›.

## Namen

Name im Code: Modul `naming`. Es liegt ganz unten, kennt nichts und enthält nur Daten und die Algorithmen, die nur auf Namen arbeiten (Relation und Abgleich). Topologie, Sketch und Features verwenden es. In der Topologie kann es nicht liegen, weil der Sketch die Topologie nicht kennt (siehe [Schichtenmodell](schichtenmodell.md#schichten)).

### Aufbau

Ein Name ist ein Pointer auf einen unveränderlichen Knoten. Knoten verweisen auf andere Namen und bilden einen gerichteten azyklischen Graphen: Ein Name kommt in vielen anderen vor (die Seitenfläche M in jeder Edge an ihr) und ist trotzdem nur einmal gespeichert. Jeder Knoten trägt einen [Hash](#hash) seines Inhalts, der Vergleiche und den Index beschleunigt, aber kein Ergebnis bestimmt.

```
value class Name
  Shared<NameNode> node

  def numbered(Name? owner, Token kind, u32 number) -> Name
    # Feature (owner leer), z. B. Extrude 3, oder Entity eines Sketches (owner: der Sketch), z. B. Sketch 1 / Line 3
  end

  def created(Name creator, Token role, Name sources[]) -> Name
    # Objekt, das creator in der Rolle role aus sources erzeugt, z. B. Extrude 1 · Side(Sketch 1 / Line 1).
    # sources ist eine Menge: nach Name.cmp sortiert, ohne Duplikate.
  end

  def edge(Name faces[]) -> Name
    # Edge zwischen den Faces: ein Face am Rand eines Sheets, sonst zwei, zweimal dasselbe, wenn beide Lanes im selben Face liegen. Nach Name.cmp sortiert.
  end

  def vertex(Name around[]) -> Name
    # Vertex: Faces und, am Rand eines Sheets, Rand-Edges um ihn herum. Nach Name.cmp sortiert, ohne Duplikate.
  end

  def merged(Name parts[]) -> Name
    # Verschmolzenes Objekt. Ein Teil, das selbst Merged ist, trägt seine Teile bei. Nach Name.cmp sortiert, ohne Duplikate, mindestens zwei.
  end

  def linked(Name base, Link link) -> Name
    # base mit einem weiteren Glied, siehe Glieder
  end

  def hash -> u64
    # Hash des Knotens, siehe Hash. Nur für == und PersistentMap.
  end

  def cmp(Name other) -> Ordering
    # Strukturelle Ordnung, siehe Ordnung. Less, Equal oder Greater.
  end

  def ==(Name other) -> bool
    # Gleiche Identität: cmp(other) == Equal. Derselbe Knoten ist sofort gleich, verschiedene Hashes sind sofort ungleich.
    # Die SplitGroups der Glieder gehören nicht zur Identität und werden nicht verglichen.
  end

  def <(Name other) -> bool
    # cmp(other) == Less
  end

  def stem -> Name
    # Der Name ohne seine äußeren Glieder
  end

  def links -> Link[]
    # Die äußeren Glieder, das älteste zuerst
  end

  def root -> Name
    # Der Name ohne alle Glieder, auch in eingebetteten Namen. Gecacht im Knoten. Siehe Wurzeln.
  end

  def roots -> Name[]
    # Die Wurzel und ihre Varianten für den Index, siehe Wurzeln. Gecacht im Knoten.
  end

  def relate(Name other, Locator locator) -> Relation
    # Wie das Objekt mit dem Namen other zu dem steht, das self bezeichnet. self kommt aus einer Referenz, other aus dem Zustand. Siehe Relation.
  end

  def ambiguous? -> bool
    # Irgendwo im Namen steht ein Schlüssel mit ambiguous
  end

  def features -> Name[]
    # Alle Namen von Features, die im Namen vorkommen (Numbered ohne owner), z. B. für das Umsortieren
  end

  def smallest_sketch -> Name?
    # Unter allen Sketches, die im Namen vorkommen, der kleinste nach cmp. Siehe Koordinatensystem der Lage.
  end

  def to_text(TokenNames names) -> String
    # Lesbare Form, z. B. "Edge(Extrude 1 · Side(Sketch 1 / Circle 1), Extrude 1 · End(…)) ‹Extrude 2: Piece, Rank 1›".
    # Numbered: "Extrude 3", mit owner "Sketch 1 / Line 3". Created: "creator · Rolle(Quellen)". Ein Glied: "‹Feature: Art, Evidence, Rank r›",
    # leeres Around und NO_RANK werden weggelassen, ambiguous als "Ambiguous" angehängt.
  end
end

class NameNode
  u64 hash                     # Siehe Hash
  Cache<Name> root
  Cache<Name[]> roots
  NameBody body
end

enum NameBody
  Numbered(Name? owner, Token kind, u32 number)
  Created(Name creator, Token role, Name sources[])
  Edge(Name faces[])
  Vertex(Name around[])
  Merged(Name parts[])
  Linked(Name base, Link link)
end

enum Ordering
  Less
  Equal
  Greater
end
```

Die Varianten `Edge` und `Vertex` sind getrennt, damit ein Vertex, an dem nur zwei Faces liegen, nicht so heißt wie die Edge zwischen ihnen. So sind Namen auch über die Arten von Objekten hinweg eindeutig.

Warum ein Graph aus geteilten Knoten statt eines Stroms von Bytes: Ein Name einer Edge enthält die Namen ihrer Faces, eine Verrundungsfläche den Namen ihrer Edge, und so weiter. Als Bytes wüchse ein Name mit jeder Stufe der Historie um die ganze Länge der eingebetteten Namen. Als Graph kostet jede Stufe einen Knoten.

### Glieder

```
class Link
  LinkKind kind
  Name feature                 # Das Feature (bzw. der Sketch), in dem die Gruppe entstand
  Key key
  Shared<SplitGroup>? group    # Belege für den Abgleich. Gehört nicht zur Identität. Leer bei Evidence::Stored.
end

enum LinkKind
  Piece    # Stück eines Objekts, das es vor dem Feature mit dem Namen base gab
  Twin     # Eines von mehreren Objekten, die im Feature mit dem Namen base entstanden
end

class Key
  Evidence evidence
  u32 rank                     # NO_RANK, wenn evidence die Gruppe unterscheidet, sonst Rang nach Lage ab FIRST_NUMBER
  bool ambiguous               # Auch die Lage unterscheidet nicht. Referenzen darauf gibt es nicht.

  def trusted? -> bool
    # rank ist NO_RANK: Gleiche Schlüssel bedeuten dasselbe Stück, ohne Abgleich
  end

  def similarity(Key other) -> f64
    # Jaccard-Ähnlichkeit |A ∩ B| / |A ∪ B| der Elemente von evidence. Zwei Elemente gelten als gleich, wenn ihre Wurzeln mit == gleich sind
    # (Around: die Namen, Bounded: Entity und Seite, Stored: die Nummern als Ganzes). 0, wenn beide leer sind oder die Arten verschieden.
  end
end

enum Evidence
  Stored(u32 numbers[])        # Gespeicherte Nummer(n): Stück im Sketch, Instanz eines Patterns, Index in einer Datei
  Bounded(Bound bounds[])      # Region: begrenzende Entities mit Seite, nach Entity (Name.cmp), dann Seite sortiert
  Around(Name names[])         # Umgebung ohne das Gemeinsame der Gruppe, die kleinsten NAME_AROUND_LIMIT nach Name.cmp, sortiert
end

value class Bound
  Name entity
  RegionSide side
end

enum RegionSide
  Left     # Die Region liegt links der Entity, in ihrer Richtung gesehen
  Right
end
```

Warum zwei Arten: Fehlt in einem Namen ein Glied, das der andere hat, bedeutet das je nach Art etwas anderes. Bei `Piece` ist der Name ohne Glied das ungeteilte Ganze, es enthält also jedes Stück. Bei `Twin` gab es nie ein Ganzes. Ist nur noch eines übrig, kann es jedes der früheren sein, und erst der Abgleich entscheidet.

Warum das Feature im Glied: Wird ein Objekt in zwei Features nacheinander geteilt und fällt eine der Teilungen später weg, müssen die übrigen Glieder einander zugeordnet werden. Das geht nur über das Feature, nicht über die Position im Namen.

Warum die SplitGroup nicht zur Identität gehört: Sie enthält Boxes, die sich mit jedem Maß ändern. Gehörte sie dazu, änderte jedes Maß den Namen jedes Stücks.

### Gruppen

```
class SplitGroup
  Key keys[]                   # Schlüssel aller Mitglieder der Gruppe
  Box3 boxes[]                 # Bounding Box je Mitglied im Koordinatensystem der Lage

  def member(Key key) -> u32
    # Index des Mitglieds mit diesem Schlüssel. Schlüssel sind in einer Gruppe eindeutig.
  end

  def choose(SplitGroup now, u32 j) -> Choice
    # self ist die Gruppe aus der Referenz, now die aus dem Zustand. Welchem Mitglied von self entspricht das Mitglied j von now?
    # Siehe Abgleich.
  end

  def correspond(u32 i, SplitGroup now, u32 j) -> Correspondence
    # Entspricht das Mitglied j von now dem Mitglied i von self?
    #   Yes, wenn keys[i] == now.keys[j] und keys[i].trusted?
    #   sonst nach choose(now, j): Member(i) → Yes, Member(anderes) → No, Unclear mit i unter den Kandidaten → Unclear, sonst No
  end

  def single(Box3 box) -> SplitGroup
    # Gruppe aus einem Mitglied ohne Schlüssel (Around leer), für ein Objekt ohne Glied, siehe Relation
  end
end

enum Choice
  Member(u32 index)
  Unclear(u32 candidates[])
  None                         # Bei Stored: keine gleiche Nummer
end

enum Correspondence
  Yes
  No
  Unclear
end
```

### Wurzeln

Die Wurzel eines Namens ist der Name ohne alle Glieder, auch ohne die Glieder eingebetteter Namen. Alle Stücke eines Face haben dieselbe Wurzel wie das Face, und alle Edges zwischen Stücken von A und Stücken von B dieselbe wie `Edge(A, B)`. Unter der Wurzel steht ein Objekt im [Index](#index).

Verschmelzen ändert die Wurzel. Damit eine Referenz auf A das verschmolzene Face `Merged(A, B)` findet und umgekehrt, hat ein Name neben der Wurzel Varianten:

| Name | Varianten |
|---|---|
| `Merged(A, B)` | die Wurzeln von A und von B |
| `Vertex(…)` mit einem `Merged` darin | die Menge, in der jedes `Merged` durch seine Teile ersetzt ist |
| `Edge(…)`, `Created(…)` mit einem `Merged` darin | jedes `Merged` einzeln durch eines seiner Teile ersetzt, alle Kombinationen |

`roots` sind die Wurzel und ihre Varianten, höchstens `NAME_ROOT_LIMIT`. Ergeben sich mehr, bleibt es bei der Wurzel selbst. Eine Referenz durch ein solches Objekt findet dann nur Objekte, die genauso verschmolzen sind.

### Relation

`relate` vergleicht den Namen einer Referenz (`self`) mit dem Namen eines Objekts im Zustand (`other`) und sagt, wie das Objekt zum referenzierten steht.

```
enum Relation
  Same       # Dasselbe Objekt
  Inside     # Das Objekt ist ein Stück des referenzierten
  Contains   # Das Objekt enthält das referenzierte
  Overlaps   # An einer Stelle des Namens Stück, an einer anderen Ganzes
  Unclear    # Nicht verlässlich zuzuordnen
  Disjoint   # Ein anderes Objekt

  def combine(Relation other) -> Relation
    # Disjoint, wenn eines Disjoint ist, sonst Unclear, wenn eines Unclear ist. Same mit x ergibt x. Inside mit Inside ergibt Inside,
    # Contains mit Contains ergibt Contains. Inside mit Contains und alles mit Overlaps ergibt Overlaps.
  end
end

trait Locator
  def box(Name name, Name base) -> Box3?
    # Bounding Box des lebenden Objekts mit genau dem Namen name im Koordinatensystem der Lage von base, leer, wenn es keines gibt.
    # Implementiert von State.
  end
end
```

```
class Name
  def relate(Name other, Locator locator) -> Relation
    if node ist derselbe Knoten wie other.node
      return Same
    end
    r = relate_stems(stem, other.stem, locator)    # Nach der Tabelle unten, eingebettete Namen wieder mit relate
    if r == Disjoint or r == Unclear
      return r
    end
    r.combine(relate_links(links, other, locator))
  end

  def relate_links(Link a[], Name other, Locator locator) -> Relation
    # a: Glieder von self, verglichen mit den Gliedern von other
    b = other.links
    r = Same
    for f in den Features, die in a oder b vorkommen
      la = Glieder von a mit Feature f, in Reihenfolge
      lb = Glieder von b mit Feature f, in Reihenfolge
      for k in 0 bis max(la.len, lb.len) − 1
        if k < la.len and k < lb.len
          r = r.combine(link_pair(la[k], lb[k]))
        elsif k < la.len and la[k].kind == Piece
          r = r.combine(Contains)                  # Das Objekt ist das ungeteilte Ganze
        elsif k < la.len and la[k].group leer
          r = r.combine(Disjoint)                  # Stored: Ohne Nummer ist es ein anderes Objekt
        elsif k < la.len
          # Twin, und das Objekt hat an dieser Stelle kein Glied: Ist es das gemeinte?
          box = locator.box(other, other.stem)
          if box leer
            r = r.combine(Unclear)
          else
            g = la[k].group
            r = r.combine(as_relation(g.correspond(g.member(la[k].key), SplitGroup.single(box), 0)))
          end
        else
          r = r.combine(Inside)                    # Das Objekt ist ein Stück bzw. Twin des referenzierten
        end
      end
    end
    r
  end

  def link_pair(Link a, Link b) -> Relation
    if a.group leer or b.group leer
      # Stored: gleiche Nummern sind dasselbe Objekt
      return a.key == b.key ? Same : Disjoint
    end
    as_relation(a.group.correspond(a.group.member(a.key), b.group, b.group.member(b.key)))
  end

  def as_relation(Correspondence c) -> Relation
    # Yes → Same, No → Disjoint, Unclear → Unclear
  end
end
```

Der Vergleich der Stämme geht rekursiv über ihren Aufbau. Eingebettete Namen werden wieder mit `relate` verglichen, mit Gliedern:

| self \ other | Ergebnis |
|---|---|
| `Numbered` / `Numbered` | `Same`, wenn owner, kind und number gleich sind, sonst `Disjoint` |
| `Created` / `Created` | `Disjoint`, wenn creator oder role verschieden sind, sonst die Mengen der Quellen verglichen wie unten |
| `Edge` / `Edge`, `Vertex` / `Vertex` | die Mengen der Teile verglichen wie unten, bei `Vertex` jedes `Merged` durch seine Teile ersetzt |
| `Merged` / `Merged` | die Mengen der Teile, Teile ohne Partner erlaubt: fehlen in other welche, `Inside`; hat other zusätzliche, `Contains` |
| `Merged` / anderes | `Inside` kombiniert mit der besten Relation eines Teils zu other, `Disjoint`, wenn kein Teil passt |
| anderes / `Merged` | `Contains` kombiniert mit der besten Relation von self zu einem Teil |
| sonst | `Disjoint` |

**Vergleich zweier Mengen** von Namen S (aus self) und T (aus other): Jedes Element von S sucht in T den Partner mit der besten Relation (in der Reihenfolge `Same`, `Inside`, `Contains`, `Overlaps`, `Unclear`), ebenso jedes Element von T in S. Hat ein Element keinen Partner, der nicht `Disjoint` ist, ist das Ergebnis `Disjoint`, außer bei `Merged` (siehe Tabelle). Sonst werden alle gefundenen Relationen kombiniert. Die Mengen sind klein (Edges 2, Vertices meist 3, Quellen meist 1), der Vergleich jedes Elements mit jedem ist billig.

Beispiele:

| Referenz | Objekt | Relation |
|---|---|---|
| D | D ‹Extrude 2: Piece, Rank 1› | `Inside` |
| D ‹Extrude 2: Piece, Rank 1› | D | `Contains` |
| Edge(A ‹F: Piece, Around(X)›, B) | Edge(A ‹F: Piece, Around(Y)›, B) | `Disjoint` |
| Edge(A, B) | Edge(A ‹F: Piece, …›, B ‹G: Piece, …›) | `Inside` |
| Edge(A ‹F: Piece, …›, B) | Edge(A, B ‹G: Piece, …›) | `Overlaps` |
| A | Merged(A, C) | `Contains` |
| Merged(A, C) | A | `Inside` |

### Abgleich

Der Abgleich entscheidet, welchem Mitglied einer Gruppe von damals (aus dem Namen der Referenz) ein Mitglied der Gruppe von heute (aus dem Namen im Zustand) entspricht, wenn ihre Schlüssel nicht gleich und vertrauenswürdig sind. Er nutzt nur die Daten der beiden SplitGroups, kennt also weder Topologie noch Geometrie.

```
class SplitGroup
  def choose(SplitGroup now, u32 j) -> Choice
    key = now.keys[j]
    if key.evidence is Stored
      return Member(i mit keys[i] == key) oder None
    end
    # 1. Umgebung
    s = keys.map(|k| k.similarity(key))
    best = max(s)
    tied = { i : s[i] ≥ best − NAME_MATCH_MARGIN }
    if best > 0 and tied.len == 1
      return Member(das eine i)
    end
    if best == 0
      tied = alle i
    end
    # 2. Lage, nur unter tied
    d[i] = distance(i, now, j) für i in tied
    i1 = i mit kleinstem d, d2 = zweitkleinstes d unter tied (unendlich, wenn tied nur i1 enthält)
    if d[i1] ≤ NAME_ANCHOR_MAX and d[i1] ≤ NAME_ANCHOR_RATIO · d2
      return Member(i1)
    end
    Unclear(tied)
  end

  def distance(u32 i, SplitGroup now, u32 j) -> f64
    # Größter Unterschied der sechs Zahlen der Boxes, normiert: Jede Gruppe wird auf die Bounding Box ihrer Mitglieder bezogen
    # (Ursprung in deren min, geteilt durch deren Diagonale). Hat now nur ein Mitglied, werden beide auf die Box von self bezogen.
  end
end
```

- **Umgebung vor Lage**, aus demselben Grund wie beim [Unterscheiden](#gleichnamige-objekte-unterscheiden). Ein Stück, dessen Umgebung sich klar einem Mitglied von damals zuordnen lässt, ist dieses, egal wo es liegt.
- **Mehrere heutige Mitglieder können demselben von damals entsprechen.** Wird ein Stück von damals heute im selben Feature weiter geteilt, entsprechen ihm alle seine Teile, und die Referenz trifft sie alle. Ebenso die zwei Hälften einer Region, die der Anwender mit einer neuen Line geteilt hat.
- **Die Lage wird normiert**, damit eine Gruppe, die als Ganzes wandert oder wächst (z. B. weil der Durchmesser des Zylinders steigt), gleich zugeordnet wird. Im [Koordinatensystem der Lage](#koordinatensystem-der-lage) dreht sie sich mit ihrem Sketch.
- **Sicherheitsabstand:** Liegt ein Stück fast gleich nah an zwei Stücken von damals, ist es `Unclear`, und das Feature schlägt fehl. Lieber ein sichtbarer Fehler als ein stiller Tausch.

### Ordnung

Namen sind strukturell geordnet. Die Ordnung sortiert Mengen in Namen, wählt die Namen für `Evidence::Around` aus, wählt den Sketch für das Koordinatensystem der Lage, ordnet Bodies und Treffer. Sie hängt nur vom Aufbau der Namen ab, nicht vom Hash, nicht von Pointern und nicht von IDs.

`cmp` vergleicht lexikographisch und hört beim ersten Unterschied auf:

1. Derselbe Knoten ist `Equal`.
2. Die Variante von `NameBody` nach ihrem festen Wert (siehe [Token](#token)).
3. Die Attribute der Variante in der Reihenfolge ihrer Deklaration: Zahlen und Tokens nach ihrem Wert, `bool` mit `false` vor `true`, ein leeres `Name?` vor einem vorhandenen, eingebettete Namen mit `cmp`, Arrays Element für Element und bei gleichem Anfang das kürzere zuerst.
4. Bei `Linked` die Attribute von `Link` ebenso (Art, Feature, Schlüssel mit Evidence, `rank`, `ambiguous`). Die SplitGroup gehört nicht zur Identität und wird nicht verglichen.

Ein Vergleich merkt sich die Paare von Knoten, die er schon als `Equal` erkannt hat. Namen sind ein DAG, derselbe Teilname kommt über viele Wege vor (eine Seitenfläche in jeder Edge an ihr, die Edge in jeder Verrundung). Ohne Gedächtnis würde er auf jedem Weg neu verglichen, und der Aufwand wüchse exponentiell mit der Tiefe der Historie. Mit Gedächtnis wird jedes Paar höchstens einmal verglichen. Dasselbe gilt für `relate`.

Warum die Struktur und nicht der Hash: Ein Hash kann für verschiedene Namen gleich sein. Ordnete der Hash, hätten zwei solche Namen keine feste Reihenfolge, und dieselbe Menge könnte verschieden gebaut werden. Außerdem hinge jedes Ergebnis, das von der Reihenfolge abhängt, vom Hash-Verfahren ab.

### Hash

Jeder Knoten trägt einen Hash mit `NAME_HASH_BITS` Bit über die Variante, ihre Zahlen und Tokens und die Hashes der eingebetteten Namen, in der Reihenfolge der Attribute, ohne die SplitGroup. Gleiche Namen haben damit gleiche Hashes. Er wird beim Anlegen des Knotens einmal berechnet, aus den schon berechneten Hashes der Kinder, in O(Anzahl der Kinder), z. B. mit XXH3.

Verwendet wird er an genau zwei Stellen, und an beiden ist das Ergebnis dasselbe wie ohne ihn:

- **`==`:** Verschiedene Hashes beweisen, dass die Namen verschieden sind, denn gleiche Namen haben gleiche Hashes. Gleiche Hashes beweisen nichts, dann vergleicht `cmp` die Struktur.
- **`PersistentMap`:** Der Hash wählt den Weg zum Blatt, gefunden wird ein Eintrag nur mit `==` (siehe [Index](#index)).

Eine Kollision kostet also nur einen Vergleich der Struktur. Das Verfahren ist nicht Teil des Dateiformats, Hashes werden nicht gespeichert und können in jeder Version anders berechnet werden.

Warum 64 Bit: Bei 10⁶ Wurzeln im Index gibt es mit 64 Bit erwartet etwa 10¹² / 2⁶⁵ ≈ 3 · 10⁻⁸ Paare mit gleichem Hash, also praktisch keine überflüssigen Vergleiche. Mit 32 Bit wären es etwa hundert. Mehr als 64 Bit bringen nichts und kosten Speicher in jedem Knoten. Gängige Hash-Maps verwenden ebenfalls 64 Bit, z. B. die von Rust und Ruby.

### Token

`Token` ist ein Enum, das als u16 gespeichert wird. Es benennt die Arten von Features, Entities und Ableitungen im Sketch und die Rollen. Jeder Wert ist Teil des Dateiformats: Er wird nie geändert und nie wiederverwendet. Ein Test prüft, dass kein Wert verändert oder doppelt vergeben wurde. Neue Tokens kommen hinten dazu. Für die lesbare Form hat jedes Token einen Text (`TokenNames`), der übersetzt werden darf, weil er nicht zum Namen gehört.

| Wert | Token | Art |
|---|---|---|
| 1 | `Sketch` | Feature |
| 2 | `Extrude` | Feature |
| 3 | `Cut` | Feature, reserviert und nicht vergeben: Material entfernt ein Extrude mit `Remove` (siehe [Extrude](features.md#extrude)) |
| 4 | `Revolve` | Feature |
| 5 | `Sweep` | Feature |
| 6 | `Loft` | Feature |
| 7 | `Fillet` | Feature |
| 8 | `Chamfer` | Feature |
| 9 | `Hollow` | Feature |
| 10 | `Thicken` | Feature |
| 11 | `Fill` | Feature |
| 12 | `Pattern` | Feature |
| 13 | `Mirror` | Feature |
| 14 | `Boolean` | Feature |
| 15 | `SplitBody` | Feature |
| 16 | `SplitFace` | Feature |
| 17 | `Draft` | Feature |
| 18 | `OffsetFace` | Feature |
| 19 | `MoveFace` | Feature |
| 20 | `DeleteFace` | Feature |
| 21 | `Knit` | Feature |
| 22 | `MergeFaces` | Feature |
| 23 | `Import` | Feature |
| 24 | `Point` | Entity im Sketch |
| 25 | `Line` | Entity im Sketch |
| 26 | `Circle` | Entity im Sketch |
| 27 | `Arc` | Entity im Sketch |
| 28 | `Ellipse` | Entity im Sketch |
| 29 | `EllipticalArc` | Entity im Sketch |
| 30 | `InterpolatingSpline` | Entity im Sketch |
| 31 | `ControlPointSpline` | Entity im Sketch |
| 32 | `Convert` | Ableitung im Sketch |
| 33 | `Offset` | Ableitung im Sketch |
| 34 | `Projected` | Rolle: Entity einer Ableitung |
| 35 | `Corner` | Rolle: Ecke eines Offsets im Sketch, Eckfläche einer Verrundung |
| 36 | `Region` | Rolle: Region eines Sketches |
| 37 | `Side` | Rolle |
| 38 | `Start` | Rolle |
| 39 | `End` | Rolle |
| 40 | `StartEdge` | Rolle: Rand-Edge eines Sheets |
| 41 | `EndEdge` | Rolle: Rand-Edge eines Sheets |
| 42 | `SideEdge` | Rolle: Rand-Edge eines Sheets |
| 43 | `Blend` | Rolle |
| 44 | `Inner` | Rolle |
| 45 | `Front` | Rolle |
| 46 | `Back` | Rolle |
| 47 | `Patch` | Rolle |
| 48 | `Copy` | Rolle |
| 49 | `Face` | Rolle: importiertes Face |
| 50 | `Body` | Rolle: Body |
| 51 | `SketchPoint` | Punkt im Sketch (die Koordinaten, nicht die Entity `Point`) |
| 52 | `Constraint` | Constraint im Sketch |

Die Varianten von `NameBody` (`Numbered` 1, `Created` 2, `Edge` 3, `Vertex` 4, `Merged` 5, `Linked` 6), `Evidence` (`Stored` 1, `Bounded` 2, `Around` 3), `LinkKind` (`Piece` 1, `Twin` 2) und `RegionSide` (`Left` 1, `Right` 2) haben ebenso feste Werte, die in die [Ordnung](#ordnung) und in die Datei eingehen.

### Speicherung in der Datei

Namen werden als Tabelle von Knoten gespeichert, jeder Knoten einmal, eingebettete Namen als Index in die Tabelle, SplitGroups ebenso in einer eigenen Tabelle. Hashes werden beim Laden neu berechnet und nicht gespeichert. Gespeichert werden die Namen in den Referenzen der Features, mit einem gespeicherten Zustand auch die an seinen Objekten.

## Konstanten

Definiert im Modul `naming`, außer wo anders angegeben.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `FIRST_NUMBER` | 1 | Erste Nummer von Features, Entities, Stücken im Sketch und Rängen | Entspricht der Anzeige (Line 1), und die 0 bleibt frei für `NO_RANK` |
| `NO_RANK` | 0 | `Key.rank`, wenn die Umgebung die Gruppe unterscheidet | Kleiner als jeder Rang |
| `TOKEN_INVALID` | 0 | Kein Token hat diesen Wert | Ein mit Nullen gefüllter Speicher fällt als Fehler auf. |
| `NAME_HASH_BITS` | 64 | Breite des Hashes eines Knotens | Siehe [Hash](#hash) |
| `NAME_AROUND_LIMIT` | 8 | Höchstzahl der Namen in `Evidence::Around` | Ein Face grenzt im Mittel an etwa 5 andere (5 Edges pro Face, siehe [Größe der Objekte](arena.md#grosse-der-objekte)), die meisten Schlüssel sind also vollständig. Begrenzt den Schlüssel bei Faces mit vielen Löchern und bei Bodies. Hängt von der typischen Zahl der Nachbarn ab. |
| `NAME_ROOT_LIMIT` | 16 | Höchstzahl der Wurzeln eines Namens | Typische Verschmelzungen haben 2 bis 3 Teile, eine Edge zwischen zwei verschmolzenen Faces also bis zu 9 Wurzeln mit der unveränderten. Begrenzt den Index bei Faces aus sehr vielen Teilen. |
| `NAME_MATCH_MARGIN` | 0,25 | Abstand der Jaccard-Ähnlichkeit, ab dem das beste Mitglied als klar besser gilt | Bei vier Namen in der Umgebung unterscheidet ein Name mehr oder weniger um etwa ein Viertel. Kleinere Unterschiede entscheiden nicht, dann entscheidet die Lage. Hängt von `NAME_AROUND_LIMIT` ab. Vorläufig, wird an echten Modellen geprüft. |
| `NAME_ANCHOR_MAX` | 0,25 | Größter normierter Abstand der Boxes, bei dem ein Stück noch als dasselbe gilt | Ein Viertel der Ausdehnung der Gruppe: Weiter gewandert ist kein Stück, das der Anwender noch als dasselbe ansieht. Vorläufig. |
| `NAME_ANCHOR_RATIO` | 0,5 | Höchstes Verhältnis des kleinsten zum zweitkleinsten Abstand | Das nächste Stück muss mindestens doppelt so nah sein wie das zweitnächste, sonst entscheidet ein Zufall der Maße. Vorläufig. |
| `NAME_INDEX_BITS` | 5 | Bits des Hashes pro Ebene der `PersistentMap` | Ergibt 32 Positionen pro Knoten, wie `ARENA_BRANCH_BITS` in der [Arena](arena.md#konstanten) und aus demselben Grund: flacher Baum, ein Kind ist ein Pointer. Anders als in der Arena speichert ein Knoten nur die belegten Positionen, mit einer Bitmaske (siehe [Index](#index)). |

Die Schwelle, ab der zwei Boxes als gleich gelten (Ambiguous), ist die [lineare Auflösung](toleranzen.md#globale-genauigkeit).

## Kosten

Speicher, geschätzt mit der [Größe der Objekte](arena.md#grosse-der-objekte) in der Arena, etwa 1,06 KB pro Face. Ein Knoten eines Namens hat Hash, zwei Caches, den Inhalt mit einem kleinen Array (Quellen bzw. Faces) und die Zähler von `Shared`, ≈ 80 Byte. Ein Eintrag im Index hat Schlüssel, eine Liste mit Platz für 2 Objekte, den Slot und seinen Anteil am Knoten der HAMT, ≈ 56 Byte.

| Was | Pro Face | Anteil an 1,06 KB |
|---|---|---|
| Pointer auf den Namen an Face, Edges und Vertices (1 + 2,5 + 1,6 Objekte) | ≈ 41 Byte | ≈ 4 % |
| Knoten des Face-Namens | ≈ 80 Byte | ≈ 8 % |
| Knoten der Namen von Edges und Vertices (4,1 Objekte) | ≈ 330 Byte | ≈ 31 % |
| Einträge im Index (5,1 Wurzeln) | ≈ 290 Byte | ≈ 27 % |
| Wurzel-Knoten von Edges und Vertices an Faces mit Gliedern: Die Wurzel von `Edge(A ‹Piece›, B)` ist `Edge(A, B)`, ein eigener Knoten, im Namen gecacht. Geschätzt ein Drittel der Edges und Vertices. | ≈ 100 Byte | ≈ 9 % |
| zusammen | ≈ 840 Byte | ≈ 80 % |

Bei 20.000 Faces also etwa 17 MB Namen und Index auf 21 MB Topologie. Zur Einordnung: Die Tessellierung für die Anzeige braucht bei dieser Größe typisch 50 bis 150 MB.

Pro Version kostet ein Feature, das k Objekte anlegt oder ändert, O(k) neue Knoten und O(k log n) kopierte Knoten des Index: bei 20 neuen Faces mit ihren 50 Edges und 32 Vertices etwa 7 KB Namen und 15 KB Index auf 292 KB Arena. Knoten werden zwischen Versionen geteilt und mit ihrer letzten Verwendung freigegeben.

Zeit:

| Was | Aufwand |
|---|---|
| Benennen am Ende eines Features | O(k · Grad), k: geänderte Objekte, Grad: Nachbarn pro Objekt. Gruppen sind klein. |
| Auflösen einer Referenz auf ein Face, eine Edge oder einen Vertex | O(1) Nachschlagen pro Wurzel, dann `relate` für jedes Objekt derselben Wurzel |
| Gleichheit zweier Namen | derselbe Knoten oder verschiedene Hashes: O(1). Sonst Vergleich der Struktur mit Gedächtnis, höchstens O(Knoten beider Namen) |

## Verworfene Alternativen

- **Nur exakte Namen, ohne Abgleich:** Jede Teilung und jedes geänderte Glied bricht alle Referenzen darauf.
- **Stücke nach dem Parameterraum ihrer Surface zählen (Piece k of n):** Die Reihenfolge kippt an Nähten periodischer Flächen und bei widersprüchlichen Richtungen, und ein exakter Treffer auf einer Nummer kann still das falsche Stück sein.
- **Ein Name trifft alles, was ihn „enthält“, ohne eindeutige Namen:** Dass eine Referenz mehrdeutig ist, zeigt sich erst beim Auflösen, und welches Objekt getroffen wird, hängt von Heuristiken ab.
- **Namen bei jeder Regenerierung aus der aktuellen Umgebung neu berechnen:** Jede Änderung am Rand eines Objekts benennt es um.
- **Nur nach Lage zuordnen (das nächste Objekt):** Verwechselt Objekte, sobald das Modell sich verschiebt oder ein Stück um ein anderes herum wandert.
- **Index nur über Faces, Edges und Vertices über ihre Faces gesucht:** ein Fünftel so groß, aber zweistufig und nicht vollständig: Nach Delete Face ist die Rand-Edge `Edge(A, B)` über kein Face A mehr zu finden.
- **Identität oder Ordnung über den Hash:** Haben zwei verschiedene Namen denselben Hash, wären sie gleich bzw. ohne feste Reihenfolge, und Ergebnisse hingen vom Hash-Verfahren ab.
- **Namen als Strom von Bytes:** Ein Name wächst mit jeder Stufe der Historie um die eingebetteten Namen, ein Graph aus geteilten Knoten nur um einen Knoten.
- **Referenzen nie nachführen:** Nach vielen kleinen Änderungen sind die Belege von der Auswahl zu weit vom Modell entfernt, und der Abgleich wird unklar.
- **Implizite Namen für Edges und Vertices**, aus den Faces berechnet, solange sich nichts ändert, und fest eingetragen, bevor sich die Umgebung ändert: spart 4,1 Knoten pro Face, ≈ 330 Byte, bei 20.000 Faces 6,6 MB, in der Historie ≈ 7 KB pro Feature. Die Invariante „vor jeder Änderung der Umgebung eines Objekts, das vor dem Feature existierte, den Namen festschreiben“ betrifft jede Methode, die `face.name`, `edge.lanes` oder `vertex.edges` ändert: Umbenennen, Verschmelzen, Teilen, Delete Face, Knit. Sicher wäre sie nur mit privaten Feldern und drei Mutatoren, die vorher festschreiben, und die müssten wissen, ob ein Objekt vor dem Feature existierte (`id < id_count` der Eingabe, weil IDs monoton sind), denn neue Edges werden Lane für Lane aufgebaut, und ein zu frühes Festschreiben fixierte den falschen Namen. Dazu ein Debug-Check in `finish!`. Verworfen, weil die Maschinerie und das Risiko stiller falscher Treffer den Speicher nicht wert sind. Wieder aufnehmbar, wenn Messungen an echten Modellen den Speicher als Engpass zeigen.

## Offene Fragen

- Die Werte von `NAME_MATCH_MARGIN`, `NAME_ANCHOR_MAX` und `NAME_ANCHOR_RATIO` müssen an echten Modellen geprüft werden, insbesondere, wie oft der Abgleich `Unclear` meldet, wo der Anwender eine klare Zuordnung erwartet.
- `PersistentMap` braucht ein eigenes Dokument wie die [Arena](arena.md), mit Messungen, insbesondere zu den Bitmasken-Knoten und den Kosten pro Feature.
- Wie die Bounding Box für den Abgleich genau berechnet wird, sodass sie bitgenau reproduzierbar und billig ist.
- Feature-Pattern: wie die Instanzen regenerieren und ihre Namen zu Kopien werden, im Einzelnen.
- Wie Ursprung und x-Achse eines Sketches auf einem Face bestimmt werden, sodass sie Änderungen am Face überdauern. Davon hängt auch das [Koordinatensystem der Lage](#koordinatensystem-der-lage) ab.
- Referenzen auf abgeleitete Geometrie, die keine Topologie ist (Achse eines Zylinders, Pol einer Kugel, Mittelpunkt eines Kreises): als Referenz auf das Face bzw. die Edge plus die Art der Ableitung.
- Assemblies: Referenzen über Bauteile hinweg.
- Ob Operationen unabhängig von der Reihenfolge ihrer Eingaben sein müssen. Davon hängt ab, ob bei Ambiguous-Objekten mit bitgleichen Bounding Boxes eine Änderung am Modell, die ihre Anlegereihenfolge vertauscht, über die Reihenfolge der Treffer ein Ergebnis ändern kann (siehe [Gleichnamige Objekte unterscheiden](#gleichnamige-objekte-unterscheiden)). Sonst brauchen sie eine weitere geometrische Unterscheidung, oder das Feature schlägt fehl.
- Hash-Consing (eine Tabelle pro Bauteil, in der gleiche Namen derselbe Knoten sind): Gleichheit würde zum Vergleich von Pointern, Vergleiche der Struktur entfielen. Dafür müssten die SplitGroups aus den Knoten heraus, und die Tabelle müsste von mehreren Threads benutzt und freigegeben werden können. Erst, wenn Messungen zeigen, dass die Vergleiche zählen.
- Undo des Bauteils und sein Zusammenspiel mit dem [Neubau der Familie](#neubau-der-familie): Hält das Undo Zustände der alten Familie, rechnet ein Undo nach dem Tausch mit einem Zähler nahe der Schwelle weiter und löst den nächsten Neubau aus. Das ist richtig, nur nicht schön.
