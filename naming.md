# Historie und Topological Naming

Dieses Dokument beschreibt, wie das Bauteil seine Features hält, wie es regeneriert wird und wie Referenzen auf Faces, Edges, Vertices und Bodies eine Regenerierung überdauern. Es gehört zur Schicht [Features](schichtenmodell.md#features) und stellt Anforderungen an die Features, die Operationen und die [Topologie](topologie.md#namen).

## Bauteil

- **Lineare Liste von Features.** Der Feature Tree ist nur die Darstellung, z. B. ein Sketch unter seiner Extrusion. Abhängigkeiten ergeben sich aus den Referenzen und werden nicht gesondert gespeichert.
- **Jedes Feature hat einen stabilen [Namen](#aufbau)**, z. B. E1. Er hängt nicht von der Position in der Liste ab. Wird ein Feature eingefügt oder verschoben, ändert sich kein Name.
- **Ein Feature ist reine Beschreibung:** Parameter und Referenzen, keine Geometrie. Es übersetzt sie beim Regenerieren in Aufrufe von Operationen.
- **Die Wahrheit ist die Feature-Liste.** Die Zustände nach jedem Feature sind ein Cache und lassen sich jederzeit neu berechnen. Gespeichert werden die Features, optional der letzte Zustand (nach `compact`, mit den Namen), damit eine Datei schnell geöffnet ist.
- **Rollback-Marke:** Features dahinter werden nicht berechnet. Neue Features werden an der Marke eingefügt.

Warum: Eine lineare Liste ist für den Anwender vorhersagbar, und jedes Feature hat genau eine Eingabe, den Zustand nach seinem Vorgänger.

### Zustand nach einem Feature

- **Der Zustand ist eine geordnete Liste von Bodies.** Ein Body ist ein Körper aus Anwendersicht.
- **Jeder Body hat genau ein Island.** Operationen dürfen unterwegs Bodies mit mehreren Islands erzeugen. Nach jeder Operation trennt der Feature-Layer sie mit `separate` in mehrere Bodies (siehe [Trennen](#trennen)). Wer ein Teil in der Mitte durchschneidet, erwartet zwei Körper.
- **Bodies dürfen sich berühren und überschneiden.** Die Invarianten der Topologie gelten nur innerhalb eines Bodys. Anwender brauchen getrennte Körper, die sich berühren, z. B. einen Formeinsatz in seiner Form.
- **Es wird nie automatisch vereinigt.** Features sagen ausdrücklich, was mit ihrem Ergebnis passiert, z. B. bei einer Extrusion „neuer Body“, „mit Body X vereinigen“, „von Body X abziehen“.
- Solids und Sheets stehen in derselben Liste. Zwei getrennte Flächen sind zwei Sheet-Bodies.

Assemblies sind etwas anderes (Instanzen von Bauteilen mit Transformation) und nicht Teil dieses Dokuments.

### Regenerierung

- Ändert sich ein Feature, werden es und alle Features dahinter neu berechnet. Eine Analyse, welche davon unberührt bleiben, gibt es nicht. In einer linearen Liste bekommt jedes spätere Feature ohnehin eine neue Eingabe.
- **Vorschau** (z. B. beim Ziehen an einem Punkt): Es wird neu berechnet, ohne den Cache zu ersetzen. Übernommen wird erst beim Bestätigen. Eine verworfene Vorschau gibt ihren Speicher über die [Arena](arena.md#freigeben) automatisch frei.
- **Fehlschläge** halten die Regenerierung an (siehe [Fehlschläge](#fehlschlage)).

## Drei Ebenen

| Ebene | Schicht | Was | Lebt | Gespeichert |
|---|---|---|---|---|
| Referenzen | Features | Query mit Kontext und Hinweis, z. B. „die Edge zwischen Deckel und Seite L1 von Extrude E1“ | so lange wie das Feature | ja |
| Namen | Topologie (vorgegeben von den Features) | Ein `Name` an jedem Face, jeder Edge und jedem Vertex | so lange wie das Objekt | nur mit einem gespeicherten Zustand |
| IDs | Topologie | Index eines Objekts in seiner [Arena](arena.md) | eine Version des Bodys und ihre Klone | nein |

IDs werden nie gespeichert und nie in Namen verwendet.

## Namen

### Aufbau

Ein Name beantwortet drei Fragen: **Wer** hat das Objekt erzeugt, **als was**, und **woraus**. Dazu kommen drei Arten, wie aus Namen neue Namen werden: ein Stück von etwas, etwas Verschmolzenes, etwas, das sich aus seinen Nachbarn ergibt. Dasselbe Konzept gilt für Features, Sketch-Entities und die Topologie.

`Name` und `Role` liegen in einem eigenen Modul ganz unten, das nichts kennt und nur Daten enthält. Topologie, Sketch und Features verwenden es. In der Topologie kann es nicht liegen, weil der Sketch die Topologie nicht kennt (siehe [Schichtenmodell](schichtenmodell.md#schichten)).

```
enum Name
  Created(Shared<Name>? creator, Role role, Source sources[])
    # creator: wer es erzeugt hat, selbst ein Name. Leer bei Features.
    # role: als was
    # sources: woraus bzw. welches
  Piece(Shared<Name> whole, Source keys[])
    # Ein Stück von whole. keys: welches Stück
  Merged(Shared<Name> parts[])
    # Aus mehreren Objekten verschmolzen
  Derived(Shared<Name> neighbors[])
    # Ohne eigenen Erzeuger, ergibt sich aus den Nachbarn bei der Erzeugung, ohne Reihenfolge
end

enum Source
  Object(Shared<Name>)   # ein anderes benanntes Objekt
  Nr(u32)                # laufende Nummer, nur bei gespeicherten Objekten (siehe unten)
end

enum Role
  Feature(FeatureKind)       # das Feature selbst, z. B. E1
  Sketch(SketchRole)         # Entities und Punkte im Sketch
  Extrude(ExtrudeRole)
  Cut(CutRole)
  Hole(HoleRole)
  Fillet(FilletRole)
  Pattern(PatternRole)
  # … eine Variante pro Art von Feature, siehe Rollen der Features
end

enum FeatureKind
  Sketch
  Extrude
  Cut
  Hole
  Fillet
  Pattern
  # …
end

enum SketchRole
  Line
  Circle
  Point
  Offset
  # …
end

enum ExtrudeRole
  Side
  Start
  End
end

enum CutRole
  Wall
  Floor
end

enum FilletRole
  Blend
  Corner
end
```

`Role` ist zweistufig: erst die Art des Erzeugers, dann seine Rolle. Eine Rolle eines Extrudes kann so nicht versehentlich bei einer Verrundung stehen. Jede Variante hat eine feste Kennung im Dateiformat, die sich zwischen Versionen nicht ändert. Ein Test prüft, dass keine Kennung verändert oder doppelt vergeben wurde. Die Topologie deutet Namen nicht: Sie kopiert sie und baut `Merged` und `Derived`, `Created` fasst sie nie an.

Hinweis: Jede neue Art von Feature erweitert `Role` und damit das unterste Modul. Das ist gewollt, die Rollen sind Vokabular des Dateiformats. Features, die Anwender selbst beschreiben, gibt es nicht: Wer Skripte schreibt, erzeugt Modelle mit den vorhandenen Features.

| Angezeigt | Was | Name |
|---|---|---|
| E1 | Feature | `Created(—, Feature(Extrude), [Nr 1])` |
| S1 | Sketch, ebenfalls ein Feature | `Created(—, Feature(Sketch), [Nr 1])` |
| P1(2, 3) | Instanz eines Patterns | `Created(P1, Pattern(Instance), [Nr 2, Nr 3])` |
| S1.L1 | Line im Sketch | `Created(S1, Sketch(Line), [Nr 1])` |
| S1.L1T1 | erstes Stück nach einem Trim | `Piece(S1.L1, [Nr 1])` |
| X(L1, L5) | Schnittpunkt im Sketch | `Derived([S1.L1, S1.L5])` |
| S2.O1 | Offset im Sketch | `Created(S2, Sketch(Offset), [Nr 1])` |
| S2.O1.{End, L1} | Entity dieses Offsets | `Created(S2.O1, Sketch(Line), [{End, L1}])` |
| L1[L4, L5] | Teilstück einer Entity im Profil | `Piece(S1.L1, [S1.L4, S1.L5])` |
| (E1, Side, L1) | Seitenfläche | `Created(E1, Extrude(Side), [S1.L1])` |
| (E1, End) | Deckel | `Created(E1, Extrude(End), [region])` |
| {End, L1} | Edge zwischen zwei Faces | `Derived([(E1, End), (E1, Side, S1.L1)])` |
| (F1, Blend, {End, L1}) | Verrundungsfläche | `Created(F1, Fillet(Blend), [{End, L1}])` |
| zwei bündige Deckflächen nach einer Union | verschmolzenes Face | `Merged([(E1, End), (E2, End)])` |

- **Eine `Nr` gibt es nur bei Objekten, die gespeichert und nie neu berechnet werden:** Features, Entities und Punkte im Sketch, Stücke nach einem Trim, Instanzen eines Patterns (ihre Koordinate). Die Nummer wird einmal vergeben und bleibt. Alles, was beim Regenerieren neu entsteht, bekommt keine Nummer, weil sie dort von der Reihenfolge des Algorithmus abhinge. Deshalb tragen die Stücke eines geteilten Face denselben Namen statt eines `Piece` mit Nummer. Ein `Piece` aus Objekten wie beim Teilstück ist dagegen stabil.
- **Eine Query nach einem Namen Q trifft ein Objekt mit dem Namen N**, wenn N gleich Q ist, wenn N ein `Piece` von etwas ist, das Q trifft, oder wenn N `Merged` ist und einen Teil enthält, der Q trifft. `Derived` trifft, wenn die Nachbarn als Menge übereinstimmen. So findet „S1.L1“ auch S1.L1T1 und die Faces daraus.
- Namen sind Bäume. Gleiche Teilbäume werden über `Shared` nur einmal gespeichert.
- Namen haben eine totale Ordnung (lexikographisch über den Baum), damit Bodies geordnet werden können.
- Operationen bekommen die Namen der Objekte, die sie erzeugen, vom Feature als Parameter (siehe [Regeln für Features](#regeln-fur-features)).
- In der Doku wird kurz geschrieben, wie in der Spalte „Angezeigt“, mit den Rollen aus dem Code. Bei Edges wird „E1, Side“ weggelassen: {End, L1}.

### Namen an den Objekten

Jedes Face, jede Edge und jeder Vertex trägt einen `Name`. Die Methoden des Bodys pflegen ihn selbst (siehe [Topologie](topologie.md#namen)):

| Was mit dem Objekt passiert | Name |
|---|---|
| unverändert oder verändert | Es ist dasselbe Objekt, der Name bleibt. |
| geteilt | Alle Stücke bekommen den Namen des Originals. |
| verschmolzen | `Merged` aus den Namen aller beteiligten Objekte |
| in einen anderen Body übernommen (z. B. im Boolean) | Der Name wandert mit. |
| neues Face | Die Operation muss den Namen angeben, den das Feature ihr vorgibt. Ein Face ohne Namen kann nicht angelegt werden. |
| neue Edge oder neuer Vertex | Hat das Feature für sie einen eigenen Namen festgelegt, gibt die Operation ihn an. Sonst leitet die Topologie ihn am Ende der Operation aus den angrenzenden Faces ab (`Derived`). |

Warum:

- **Vollständig durch Konstruktion.** Eine Operation meldet nicht, was sie getan hat, die Namen folgen den Objekten. Eine Operation kann also nichts vergessen. Eine unvollständige Liste von Änderungen ist die häufigste Ursache dafür, dass Referenzen verloren gehen.
- **Keine Zuordnung von IDs.** Übernimmt ein Boolean Objekte aus einem anderen Body, bekommen sie neue IDs in der Familie des Ergebnisses. Weil der Name am Objekt hängt, muss niemand alte auf neue IDs abbilden.
- **Edges behalten ihren Namen, wenn sich ihre Nachbarn ändern.** Nach einem Delete Face ohne Heal grenzt die Edge {X, N} nur noch an N, nach einem Knit werden zwei Rand-Edges eine. Ein Name, der jedes Mal aus den aktuellen Nachbarn berechnet würde, ginge dabei verloren.

Kosten: ein Pointer (8 Byte) pro Face, Edge und Vertex, im [realistischen Body](arena.md#grosse-der-objekte) etwa 4 % mehr Speicher. Lanes, Loops, Shells und Islands haben keine Namen.

### Regeln für Features

Namen hängen nur davon ab, was ein Feature erzeugt, nie davon, wie es umgesetzt ist. Ein Cut kann ein Werkzeug bauen und abziehen oder Surfaces direkt zurechtschneiden und Ecken einfügen, eine Verrundung arbeitet ohne Boolean, weil das zu teuer wäre. Würde die Umsetzung die Namen bestimmen, bräche jede Optimierung gespeicherte Referenzen, und zwei Wege zum selben Ergebnis (z. B. ein schneller Pfad für einfache Fälle) lieferten verschiedene Namen.

1. **Der Erzeuger ist immer das Feature** oder eine Einheit, die der Anwender sieht: eine Instanz eines Patterns, ein Durchlauf für ein gewähltes Objekt („Offset von Face N“, `Created(F, Offset, [N])`). Nie ein interner Aufruf einer Operation.
2. **Die Rollen gehören zum Feature.** Sie beschreiben, was der Anwender sieht: Ein Cut hat `Wall` und `Floor`, nicht „`End` des Werkzeugs“. Die Rollen jeder Art von Feature werden festgelegt, dokumentiert und ändern sich zwischen Versionen nicht. Sie sind Teil des Dateiformats.
3. **Operationen erfinden keine Namen.** Sie bekommen vom Feature die Namen der Objekte, die sie erzeugen, z. B. eine Extrude-Operation für jede Profilkurve den Namen ihrer Seitenfläche. Stücke und Verschmelzungen pflegt die Topologie.
4. **Auch eigene Namen für Edges und Vertices legt das Feature fest**, z. B. die Edges eines extrudierten Sheets aus den Endpunkten der Profilkurve (bei einem Sheet grenzen alle vier Rand-Edges an dasselbe Face und wären über ihre Faces nicht zu unterscheiden). Alle anderen sind `Derived`, gleich, wie sie entstanden sind. Würde die eine Umsetzung eine Edge mit eigenem Namen erzeugen und die andere dieselbe Edge als `Derived`, wären die Namen verschieden.
5. **(Rolle, Quellen) bestimmt jedes erzeugte Objekt innerhalb eines Features eindeutig.** Geht das nicht, wird entlang eines Parameters gezählt, der zur Quelle selbst gehört (z. B. die Stücke einer Kurve in Richtung ihres Parameters), nie in der Reihenfolge, in der ein Algorithmus die Objekte erzeugt. Instanzen eines Patterns werden über ihre Koordinate im Pattern benannt, z. B. (2, 3), nie über einen Schleifenindex.
6. **Ob ein Objekt verändert oder neu ist, legt das Feature fest und dokumentiert es**, wo es nicht offensichtlich ist (z. B. der Rand bei Hollow, Replace Face).
7. **Nur Booleans und Merge Faces verschmelzen Faces.** Andere Features verschmelzen nicht von selbst.
8. **Verschiedene Umsetzungen liefern dieselben Namen.** Gibt es für ein Feature mehrere Wege, prüft ein Test, dass sie dieselben Namen ergeben.

Damit hängt auch nichts davon ab, dass IDs [nicht deterministisch](arena.md#fallstricke) sind.

### Rollen der Features

| Feature | Neue Faces: `role` [sources] | Bemerkung |
|---|---|---|
| Extrude | `Side` [piece], `Start` [region], `End` [region] | Thin Extrude zusätzlich `Inner` und `Outer` und die Wände an den Enden eines offenen Profils. Wird mit einem Body vereinigt, entsteht `Start` nicht, wenn es in einem Face liegt. |
| Extrude-Cut | `Wall` [piece], `Floor` [region] | Bei einem durchgehenden Cut gibt es keinen `Floor`. |
| Hole | `Bore` [point], `Countersink` [point], `Floor` [point] | ein Satz pro Sketch-Punkt |
| Revolve | `Side` [piece], bei weniger als 360° `Start` und `End` | Eine Profilkurve auf der Achse erzeugt kein Face. |
| Sweep | `Side` [piece, path_segment], `Start`, `End` | Ein Pfad aus Edges des Modells ergibt verschachtelte Namen. Geschlossener Pfad: keine Deckel. |
| Loft | `Side` [pieces of all sections], `Start`, `End` | Die Quellen sind die beitragenden Kurven aller Schnitte. Loft auf einen Punkt: kein Deckel. |
| Fillet, Chamfer | `Blend` [edge], `Corner` [vertex] | Mehrere Flächen an einer Ecke heißen nach den Verrundungen, an die sie grenzen. |
| Hollow | `Inner` [face] | Entfernte Faces sind gelöscht. |
| Thicken | `Front` [face], `Back` [face], `Wall` [edge] | |
| Fill, Boundary Surface | `Patch` [boundary_edges] | Die Rand-Edges sind eine Menge ohne Reihenfolge. |
| Mirror, Pattern | `Copy` [instance, original] | `instance`: Koordinate im Pattern |
| Boolean | keine | Jedes Face des Ergebnisses ist ein Stück eines Eingabe-Face. Neu sind nur Edges (`Derived`). |
| Split Face, Trim | keine | Die Stücke tragen den Namen des Originals. |
| Draft, Offset, Move Face, Extend, Untrim | keine | Die Identity bleibt, auch wenn sich die Surface ändert. |
| Delete Face | keine | Mit Heal werden die Nachbarn verlängert. |
| Knit, Merge Faces | keine | Verschmolzene Edges bzw. Faces bekommen `Merged`. |
| Import | `Face` [Nr index_in_file] | Stabil nur, solange sich die Datei nicht ändert. |

Die Spalte „Neue Faces“ ist der Vertrag des Features, nicht seine Umsetzung: Ein Boolean, der intern neue Faces anlegt, muss ihnen die Namen der Eingabe-Faces geben, aus denen sie stammen.

Ein **Teilstück** ist ein Stück einer Sketch-Entity zwischen zwei Schnittpunkten mit anderen Entities. Es heißt nach seiner Entity und den Entities an seinen beiden Enden, z. B. L1[L4, L5]. Kommt dasselbe Tripel mehrfach vor, wird entlang der Entity gezählt. Eine Entity kann zu einer Region mehrere Teilstücke beitragen, z. B. wenn der linke und der rechte von drei Streifen extrudiert werden. Teilstücke werden beim Auswerten des Profils berechnet und nicht gespeichert.

### Sketch

Jede Entity und jeder Punkt eines [Sketches](sketch.md) hat einen Namen nach dem [Aufbau](#aufbau) oben. Er wird beim Anlegen vergeben, im Sketch gespeichert und nie neu berechnet. Diese Namen sind die Quellen für die Namen der Faces, Edges und Vertices, die aus dem Sketch entstehen.

| Entity | Name | Angezeigt |
|---|---|---|
| neu gezeichnet | `Created(sketch, Sketch(kind), [Nr n])`, Zähler pro Sketch und Art | S1.L1, S1.C1, S1.P1 |
| Stück nach Trim oder Split | `Piece(original, [Nr n])` | S1.L1T1, S1.L1T2 |
| Stück eines Stücks | ebenso, verschachtelt | S1.L1T1T1 |
| neuer Endpunkt nach einem Trim | `Derived` aus den beiden Entities, die sich dort schneiden. Bei mehreren Schnittpunkten derselben Entities `Piece` mit Nummer entlang der getrimmten Entity. | X(L1, L5) |
| Ableitung aus dem Modell (Offset Entity, Convert Entity) | `Created(sketch, Sketch(Offset), [Nr n])` | S2.O1 |
| deren Entities | `Created(offset, Sketch(kind), [source])`, `source` ist der Name im Modell | S2.O1.{End, L1} |
| Bogen eines Offsets nach außen an einer konvexen Ecke | `Created(offset, Sketch(Corner), [edge_a, edge_b])` | S2.O1.Corner({End, L1}, {End, L2}) |

- **Gelöscht und neu gezeichnet ist ein neues Objekt.** Nummern werden nie wiederverwendet: Wird L2 gelöscht, heißt die nächste Line L3.
- **Stücke werden entlang ihres Originals nummeriert**, ab seinem Startpunkt. Die Nummer wird beim Trimmen vergeben und bleibt.
- **Stücke zählen als Stücke des Originals.** Ein Trim im Sketch lässt Referenzen auf Faces aus L1 nicht fehlschlagen. Mehrere Treffer werden über Kontext und Hinweis unterschieden.
- **Entities einer Ableitung heißen nach ihrer Quelle, nicht nach einem Zähler.** Bekommt die Kontur eine Edge dazu, kommt eine Entity dazu. Fällt eine weg, fällt ihre Entity weg, und Constraints darauf werden zum Fehler des Sketches.

Warum: Constraints im Sketch und die Namen aller Objekte, die aus dem Sketch entstehen, hängen an diesen Namen. Ein Zähler in der Reihenfolge des Entstehens würde sie bei jeder Änderung umbenennen.

#### Ableitungen aus dem Modell

Eine Ableitung (z. B. Offset Entity, Convert Entity) ist eine Eingabe des Sketches, kein gespeicherter Zustand. Gespeichert sind nur ihre Referenz, ihre Parameter (z. B. der Abstand) und ihr Name. Bei jeder Regenerierung löst das Sketch-Feature die Referenz gegen seine Eingabe auf, bildet die Curves in die Ebene des Sketches ab, berechnet die Ableitung und übergibt sie dem Sketch als feste Entities mit ihren Namen. Erst dann wird der Sketch gelöst. Der Sketch kennt dabei nur die Namen, nicht die Topologie.

Wandert die Edge, z. B. weil der Sketch verschoben wird, aus dem sie entstanden ist, wandert die Ableitung mit, und alles, was über Constraints an ihr hängt. Geometrie, die frei im Sketch gezeichnet ist, bleibt dagegen an ihren Koordinaten im Sketch. Ob sie mitwandert, hängt davon ab, woraus Ursprung und x-Achse des Sketches bestimmt werden (siehe [Offene Fragen](#offene-fragen)).

Für eine Ableitung über einen Rand ist die Query „Kontur von Face X“ meist die richtige: Sie folgt dem Rand, wenn er Edges dazubekommt oder verliert. Einzeln gewählte Edges bleiben diese Edges.

### Bodies

- Ein Body heißt nach dem Feature, das ihn erzeugt hat, z. B. (E1, NewBody, Region). Vereinigte Bodies tragen `Merged`.
- Eine Referenz auf einen Body speichert seinen Namen und ein **Anker-Face**, das Face, das der Anwender beim Auswählen angeklickt hat. Nach einem Trennen ist es der Body, der das Anker-Face enthält.
- **Ordnung:** Bodies behalten ihren Platz in der Liste. Die Teile aus `separate` treten an die Stelle des Originals, geordnet nach dem kleinsten Namen ihrer Faces. Nicht nach Geometrie, z. B. dem Schwerpunkt: Die Reihenfolge würde sich vertauschen, sobald sich ein Parameter ändert.
- Der Anzeigename („Körper 3“, umbenennbar) wird im Bauteil zum Namen des Bodys gespeichert und gehört nicht zum Kernel.

## Referenzen

Eine Referenz ist keine ID und kein einzelnes Objekt, sondern eine Query, die gegen einen Zustand ausgewertet wird und eine Menge liefert. Dieselbe Query kann in verschiedenen Zuständen verschiedene Objekte treffen.

- **Historische Queries** wählen über Namen, z. B. „Face (E1, Side, L1)“ oder „alle Seiten von E1“.
- **Zustandsbasierte Queries** wählen über den aktuellen Zustand, z. B. „Faces durch diesen Punkt“, „Edges dieses Face“.
- **Abgeleitete Geometrie:** Pole, Achsen, Mittelpunkte sind keine Topologie (eine Kugel hat keine Vertices, siehe [Beispiele](topologie.md#kugel)). Sie werden als Query auf einem Face oder einer Edge formuliert, z. B. „Achse von Face X“, „Pol von Face X“. Welcher von zwei Polen gemeint ist, entscheidet die Quelle (z. B. der Punkt des Profils auf der Achse) oder der geometrische Hinweis.

Was die Query ausdrückt, entscheidet über das Ergebnis nach einer Änderung: Einzeln angeklickte Edges bleiben diese Edges, „alle Edges dieses Face“ umfasst auch später neu entstandene. Die UI muss beides anbieten.

Wählt der Anwender ein Objekt aus, speichert das Feature drei Dinge:

| Teil | Was | Beispiel |
|---|---|---|
| Query | der Name des Objekts | (E1, Side, L1) |
| Kontext | die Namen seiner Umgebung | Face: die angrenzenden Faces. Edge: ihre Faces, Vorgänger und Nachfolger im orientierten Loop, die Namen an ihren Vertices. Stück einer Teilung: auf welcher Seite des Werkzeugs es liegt. |
| Hinweis | geometrisch | ein Punkt auf dem Face und seine Normale |

### Auflösen

Eine Referenz wird immer gegen die **Eingabe des Features** ausgewertet, das sie hat. Jedes Feature legt für jede Referenz fest, wie viele Objekte es braucht:

- eine **Menge**: alle Treffer, z. B. die Edges einer Verrundung. Wird eine Edge geteilt, werden alle Stücke verrundet.
- **irgendeins**: Alle Treffer sind gleichwertig, z. B. die Ebene eines Sketches auf einem geteilten Face. Alle Stücke liegen in derselben Ebene.
- **genau eins**, z. B. ein Vertex als Mittelpunkt.

Braucht das Feature genau eins und liefert die Query mehrere:

1. Der **Kontext** entscheidet, aber nur, wenn genau ein Kandidat eindeutig besser passt als alle anderen.
2. Sonst entscheidet der **Hinweis**.
3. Sonst ist es ein Fehler, und der Anwender wählt aus den Kandidaten.

Verglichen werden nur Namen, nie IDs oder Reihenfolgen. Kontext kommt vor Geometrie, weil die Geometrie wandert, wenn sich ein Parameter ändert, die Nachbarschaft aber meistens nicht. Beispiel: Eine Tasche schneidet in die Vorderseite ein. Die beiden Edges, an denen sie das tut, grenzen an dieselben Faces. Die eine folgt im Loop auf den Boden der Tasche, die andere geht ihm voraus.

**Kein Treffer ist ein Fehler am Feature.** Der Kernel schlägt einen Kandidaten über Kontext und Hinweis vor, der Anwender bestätigt oder wählt neu. Es wird nie still umgehängt: Ein stiller falscher Treffer ist schlimmer als ein sichtbarer Fehler.

## Booleans

- **Verschmelzen:** Faces, die durch einen Boolean auf derselben Surface aneinanderstoßen, werden zu einem Face verschmolzen, z. B. die Deckflächen zweier bündiger Quader. Es trägt `Merged` aus beiden Namen.
- **Aufeinanderliegende Faces:** Was entfernt wird, verschwindet ohne Face. Beispiel: Bei einer Extrusion aus einem Sketch auf einem Face, die mit dem Body vereinigt wird, läge `Start` in diesem Face. Den Namen gibt es, ein Face nicht.
- **Union ohne Berührung schlägt fehl.** Der Anwender wollte vereinigen, das Ergebnis wäre aber dasselbe wie vorher.
- **Ein Cut, der alles entfernt,** löscht den Body. Referenzen auf ihn werden zu Fehlern.
- Faces an der Grenze der Toleranz können je nach Parameter entstehen oder nicht. Weil Namen aus der Historie kommen, heißt ein Face, das wieder entsteht, wie vorher, und Referenzen darauf funktionieren wieder.

## Trennen

`separate(Body) -> Body[]` macht aus einem Body mit mehreren Islands einen Body pro Island: Der Body wird pro Island geklont, und in jedem Klon werden die anderen Islands kaskadierend gelöscht.

- Klonen kostet O(1), Löschen kopiert nur die Teile, die das gelöschte Island berührt.
- Alle Objekte behalten ID und Namen.
- Die Teile bleiben in derselben [Familie](arena.md#anhangen). Eine ID aus dem einen Body ist im anderen ein Fehler.

Verworfen: Jedes Island in eine neue Arena umkopieren. Das kostet so viel wie der ganze Body, und alle IDs ändern sich.

## Fehlschläge

- **Ein Feature schlägt ganz oder gar nicht fehl.** Gelingt es nur teilweise (z. B. 3 von 4 Edges einer Verrundung), schlägt es fehl. Ebenso, wenn das Ergebnis eine Prüfung nicht besteht, eine Referenz nicht auflösbar ist oder zu einem falschen Typ auflöst (z. B. die Ebene eines Sketches ist jetzt ein Zylinder).
- **Die Regenerierung hält am fehlgeschlagenen Feature an.** Die UI bleibt dort stehen, damit der Anwender es reparieren kann. Die Features dahinter werden erst berechnet, wenn es wieder gelingt.
- **Referenzen werden nie automatisch umgeschrieben.** Nur eine Reparatur durch den Anwender schreibt eine Referenz neu.
- **Umsortieren:** Ein Feature darf nicht vor ein Feature geschoben werden, dessen Namen es in seinen Referenzen benutzt. Das lässt sich an den Namen der Features prüfen, die in den Namen der Referenzen stecken, ohne etwas auszuwerten.
- **Unterdrücken** wirkt für die Referenzen dahinter wie ein Feature, das nichts erzeugt. **Löschen** hinterlässt Referenzen, die der Anwender reparieren muss.

## Beispiel

Ein Würfel mit h = 30: x nach rechts, y nach hinten, z nach oben. Vorne ist y = 0, links x = 0, oben z = 30. „E1, Side“ wird in den Namen der Edges abgekürzt, die Teilstücke des Quadrats heißen kurz nach ihrer Line.

### Würfel

Sketch S1 auf der XY-Ebene: ein Quadrat aus den Lines L1 (vorne), L2 (rechts), L3 (hinten), L4 (links). Extrude E1 um h. Body (E1, NewBody).

| Face | Name |
|---|---|
| vorne, rechts, hinten, links | (E1, Side, L1) … (E1, Side, L4) |
| unten | (E1, Start) |
| oben | (E1, End) |

Die Edges heißen nach ihren Faces, z. B. {End, L1} oben vorne.

### Verrundung der oberen Edges

Der Anwender wählt die vier oberen Edges. Verrundung F1 speichert vier Queries: {End, L1}, {End, L2}, {End, L3}, {End, L4}. Die Edges einer Verrundung sind eine Menge.

Die 4 Edges verschwinden. Neu sind 4 Faces (F1, Blend, {End, L1}) usw. (E1, End) und die vier Seiten werden kleiner und behalten ihre Namen. Den Vertex {End, L1, L4} gibt es danach nicht mehr, die Ecke ist rund.

### Zurückrollen und Cut einfügen

Der Anwender setzt die Rollback-Marke hinter E1. Der Zustand nach E1 liegt im Cache.

Sketch S2 hat zwei Referenzen: die Ebene auf (E1, Side, L1) (irgendeins) und den Vertex {End, L1, L4}, in den Sketch projiziert (genau eins). Ein Kreis S2.C1 mit dem Mittelpunkt auf dem projizierten Vertex und dem Durchmesser h / 3. Den Durchmesser wertet das Feature als Ausdruck aus, mit Naming hat er nichts zu tun. Die Referenz auf den Vertex gelingt nur, weil S2 vor F1 steht: Gegen die Eingabe von F1 ausgewertet, gäbe es ihn nicht.

Cut C1 schneidet die Region von S2.C1 um h / 2 in den Würfel. Weil der Mittelpunkt auf der Ecke liegt, entsteht an der oberen linken Vorderkante eine Kerbe mit dem Querschnitt eines Viertelkreises, 15 tief.

| Face nach C1 | Name |
|---|---|
| Viertelzylinder | (C1, Wall, S2.C1) |
| Viertelscheibe bei y = 15 | (C1, Floor) |
| (E1, End), L1, L4 | unverändert benannt, jetzt mit Aussparung an der Ecke |

Die Edge {End, L1} wird kürzer (x von 5 bis 30), ebenso {End, L4} (y von 15 bis 30). Neu sind die Edges der Kerbe, z. B. {(C1, Wall, S2.C1), End}.

Die Liste ist jetzt S1, E1, S2, C1, F1. F1 steht an anderer Stelle, heißt aber weiter F1.

### Neu berechnen

Der Anwender setzt die Marke ans Ende, F1 wird gegen den Zustand nach C1 neu berechnet:

| Query | Ergebnis |
|---|---|
| {End, L1} | 1 Edge, kürzer |
| {End, L2} | unverändert |
| {End, L3} | unverändert |
| {End, L4} | 1 Edge, kürzer |

Die Verrundungen vorne und links laufen an der Kerbe aus statt an der Ecke. Die Verrundungsflächen heißen wie vorher. Neu sind Edges wie {(F1, Blend, {End, L1}), (C1, Wall, S2.C1)}.

Varianten:

- **Der Anwender hatte „alle Edges der Oberseite“ gewählt:** Die Query liefert jetzt auch die beiden Edges der Kerbe auf der Oberseite, und sie werden mitverrundet.
- **Der Kreis sitzt in der Mitte der Vorderkante:** {End, L1} zerfällt in zwei Edges mit demselben Namen. Die Query liefert beide, F1 verrundet beide. Bräuchte ein Feature genau eine davon, entschiede der Kontext: Die eine grenzt an L4, die andere an L2.
- **Der Anwender löscht L1 in S1 und zeichnet sie neu:** Die neue Line hat eine neue ID, (E1, Side, L1) gibt es nicht mehr. S2 verliert seine Ebene und schlägt fehl. Die Regenerierung hält bei S2 an, und der Kernel schlägt das Face vor, das an die alten Nachbarn grenzt und durch den gespeicherten Punkt geht.

## Grenzen

Hier entscheidet am Ende die Geometrie oder der Anwender:

- Stücke einer Teilung mit gleichem Kontext, z. B. in symmetrischen Teilen.
- Ein verschmolzenes Face, das später wieder geteilt wird: Beide Stücke tragen beide Namen.
- Ein Loft, bei dem sich die Anzahl der Kurven eines Schnitts ändert. Connectors, die der Anwender setzt, machen die Zuordnung stabil.
- Patterns, die ihre Positionen selbst verteilen (Fill Pattern).
- Ein Re-Import einer geänderten Datei. Hier hilft nur ein geometrischer Abgleich zwischen altem und neuem Stand.

## Offene Fragen

- Was eine Union tut, deren Bodies sich nur entlang einer Edge oder in einem Vertex berühren. Das Ergebnis wäre nicht mannigfaltig.
- Wie Regions aus Teilstücken benannt werden, sodass eine Auswahl von Regions Änderungen am Sketch überdauert.
- Ob Offset Entity eine Operation des Sketches ist (Abstand als bemaßbarer Parameter im Solver) oder vom Feature vorher berechnet wird.
- Wie Ursprung und x-Achse eines Sketches auf einem Face bestimmt werden, sodass sie Änderungen am Face überdauern. Davon hängt ab, ob frei gezeichnete Geometrie mitwandert, wenn sich das Face verschiebt (siehe [Ableitungen aus dem Modell](#ableitungen-aus-dem-modell)).
- Woraus der Kontext genau besteht und wann ein Kandidat „eindeutig besser“ passt.
- Woraus der geometrische Hinweis genau besteht.
- Wie Queries schnell ausgewertet werden, z. B. über einen [Cache](cache.md) von Name zu IDs pro Zustand.
- Die Klassen des Feature-Layers (Bauteil, Feature, Referenz, Query) sind noch nicht definiert.
- Was das für den ID-Raum der [Arena](arena.md) heißt: IDs müssen nur unter gleichzeitig lebenden Versionen eindeutig sein, nicht über die ganze Sitzung.
