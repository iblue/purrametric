# Arena

Eine Arena speichert alle Objekte einer Art, z. B. alle Faces eines Bodys, und vergibt für jedes eine ID (siehe [Speicherung und Verweise](topologie.md#speicherung-und-verweise)). Dieses Dokument beschreibt, wie sie intern aufgebaut ist und warum.

## Anforderungen

- **Der Eingangszustand eines Features wird nie verändert** (siehe [Zugriff](topologie.md#zugriff)). Jedes Feature arbeitet auf einem Klon der World, in den seine Operationen schreiben. Jedes Feature beginnt also mit einem Klon.
- **Der Kernel hält die Historie.** Für jedes Feature lebt eine Version der World. Bei 300 Features und 20.000 Faces wären vollständige Kopien 6,4 GB.
- **Eine ID wird nie zweimal vergeben**, auch nicht in verschiedenen Versionen. Zwei Versionen, die von derselben Basis abstammen (z. B. ein neu gebautes Feature neben der alten Historie oder zwei parallele Operationen), dürfen für verschiedene neue Objekte nicht dieselbe ID vergeben. Sonst zeigt eine ID aus der einen Version in der anderen still auf ein falsches Objekt.
- **Parallelität:** Versionen müssen ohne Sperren zwischen Threads geteilt werden können.
- **Automatisch freigeben:** Wird eine Version verworfen, muss alles, was nur sie benutzt hat, ohne Garbage Collector und ohne expliziten Aufruf freigegeben werden.
- **Lokalität:** Durchlaufen aller Objekte (Tessellierung, Bounding Boxes, Prüfungen) soll fast so schnell sein wie über ein Array.

## Entscheidung

Die Arena ist ein **persistenter Vektor**: ein Baum, dessen Blätter die Objekte am Stück enthalten und dessen Knoten über `Shared` geteilt werden. Eine neue Version teilt alle unveränderten Knoten mit der alten. Geändert wird durch **Path Copying**: Kopiert werden nur das betroffene Blatt und die Knoten auf dem Weg von der Wurzel dorthin. Dieselbe Datenstruktur steckt z. B. hinter den Vektoren von Clojure und den Crates `imbl` und `rpds` in Rust.

Blätter und innere Knoten haben verschiedene Breiten: **kleine Blätter** (8 Objekte), damit eine Änderung wenige unveränderte Objekte mitkopiert, und **breite innere Knoten** (32 Kinder), damit der Baum flach bleibt.

**IDs gehören der Familie, nicht der Version.** Alle Versionen, die durch Klonen aus derselben Arena entstehen, bilden eine Familie und teilen einen Zähler für die nächste ID. Wer eine ID vergibt, verbraucht sie für alle Versionen der Familie. In den anderen Versionen bleibt ihr Platz leer, und ein Zugriff ist ein Bug (`InvalidId`, siehe [Fehler](fehler.md#kernel-bugs)). Damit sich Threads nicht um den Zähler streiten, holt sich jede Version IDs in Blöcken von einem ganzen Blatt.

Nach außen ist die Arena ein Array mit IDs als Index, in dem Plätze leer sein können. Wie sie intern aufgebaut ist, sieht niemand außer ihr selbst.

Geometrie, die über `Shared` geteilt wird (NURBS und prozedurale Typen, siehe [Unveränderlich und geteilt](geometrie.md#unveranderlich-und-geteilt)), liegt nicht in der Arena. Im Objekt steht nur ein Pointer. Wird ein Blatt kopiert, wird nur dieser Pointer kopiert und der Zähler der Geometrie erhöht.

## Konstanten

Definiert im Modul der Arena.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `ARENA_LEAF_BITS` | 3 | Bits der ID für den Platz im Blatt | Ergibt `ARENA_LEAF_WIDTH` = 8. Jede Änderung kopiert ein ganzes Blatt, kleinere Blätter heißen also weniger Speicher pro Version. Kleinere Blätter heißen aber auch mehr Knoten und damit mehr Cache Misses beim Lesen. Gemessen an einer realistischen World (siehe [Messungen](#messungen)): 8 braucht pro Feature 58 % weniger Speicher als 32 und liest um 27 % langsamer. 4 spart gegenüber 8 weitere 27 %, liest aber um 6 % langsamer und durchläuft alle Objekte um 26 % langsamer (offene Frage, siehe unten). Hängt von der Größe der Objekte ab (geschätzt 32 bis 168 Byte, siehe [Größe der Objekte](#grosse-der-objekte)). |
| `ARENA_BRANCH_BITS` | 5 | Bits der ID pro Ebene innerer Knoten | Ergibt `ARENA_BRANCH_WIDTH` = 32. Breitere Knoten machen den Baum flacher, aber jede Änderung kopiert die Knoten auf dem Pfad. Gemessen: 64 liest um 17 % schneller und braucht 11 % mehr Speicher pro Feature, 16 spart 5 % Speicher und liest um 29 % langsamer. Hängt kaum von der Größe der Objekte ab, ein Kind ist immer ein Pointer (8 Byte). |
| `ARENA_LEAF_WIDTH` | 2^`ARENA_LEAF_BITS` = 8 | Plätze pro Blatt, zugleich die Anzahl IDs, die eine Version auf einmal vom Zähler der Familie holt | folgt aus `ARENA_LEAF_BITS`. Ein Block von genau einem Blatt füllt das Blatt, auch wenn mehrere Versionen gleichzeitig IDs holen. |
| `ARENA_BRANCH_WIDTH` | 2^`ARENA_BRANCH_BITS` = 32 | Kinder pro innerem Knoten | folgt aus `ARENA_BRANCH_BITS` |
| `ARENA_LEAF_MASK`, `ARENA_BRANCH_MASK` | Breite − 1 | Masken, die aus einem Index den Platz im Blatt bzw. das Kind schneiden | folgt aus den Breiten |
| `ID_REBUILD_THRESHOLD` | 2³¹ | `id_count`, ab dem das Bauteil die Familie neu baut (siehe [Neubau der Familie](naming.md#neubau-der-familie)) | Die Hälfte von `u32`: Es bleibt so viel Vorrat, wie bis dahin verbraucht wurde, also noch einmal die bisherige Sitzung, bis ein ruhiger Moment für den Neubau kommt. Hängt von der Breite der IDs ab. |

## Wie es funktioniert

### Aufbau

```
                         Wurzel (Branch)
              ┌────────────┼────────────┐
          Branch        Branch        Branch          je bis zu 32 Kinder
         ┌──┼──┐        ...           ...
   [F0…F7][F8…F15] …                                  Blätter: je 8 Plätze am Stück
```

Es gibt zwei Arten von Knoten:

- **Blatt (Leaf):** ein Array mit `ARENA_LEAF_WIDTH` Plätzen. Jeder Platz ist ein Objekt oder leer (gelöscht, von einer anderen Version der Familie vergeben oder noch nicht vergeben).
- **Innerer Knoten (Branch):** ein Array mit `ARENA_BRANCH_WIDTH` Verweisen auf Kinder. Ein Verweis kann leer sein, dann fehlt der ganze Teilbaum, und alle Plätze darin sind leer. Ob die Kinder Blätter oder innere Knoten sind, steht einmal im Knoten (`Bottom` bzw. `Inner`), nicht in jedem Kind. Ein Kind ist deshalb nur ein Pointer.

Jeder Knoten liegt in einem eigenen `Shared`, hat also einen eigenen Referenzzähler. Alle Blätter liegen auf derselben Tiefe. Die Höhe wächst nur, wenn eine ID nicht mehr in den Baum passt:

| IDs | Höhe | Sprünge bis zum Objekt |
|---|---|---|
| bis 8 | 1 (Wurzel ist ein Blatt) | 1 |
| bis 256 | 2 | 2 |
| bis 8.192 | 3 | 3 |
| bis 262.144 | 4 | 4 |
| bis 8.388.608 | 5 | 5 |
| bis 2^32 | 7 | 7 |

Bei 20.000 Faces haben also alle Arenas außer denen der Bodies und Shells 4 Ebenen (24.000 Loops, 32.000 Vertices, 50.000 Edges, 100.000 Lanes).

### Vom Index zum Objekt

Der Index einer ID wird von unten in Gruppen zerlegt: die untersten `ARENA_LEAF_BITS` Bits für den Platz im Blatt, darüber je `ARENA_BRANCH_BITS` Bits für das Kind auf jeder Ebene:

```
Index 70.000 bei Höhe 4:
  70.000 = 01000 10001 01110 000  (binär)
              8    17    14   0
  Wurzel → Kind 8 → Kind 17 → Kind 14 = Blatt → Platz 0
```

`shift` ist die Anzahl Bits unterhalb der aktuellen Ebene. Am Blatt ist sie 0, eine Ebene darüber `ARENA_LEAF_BITS`, und mit jeder weiteren Ebene kommen `ARENA_BRANCH_BITS` dazu. In einem inneren Knoten ist das Kind `(index >> shift) & ARENA_BRANCH_MASK`, im Blatt ist der Platz `index & ARENA_LEAF_MASK`. Ein Index, der größer ist, als der Baum fassen kann, und ein fehlendes Kind auf dem Weg ergeben einen leeren Platz.

### Neue Version

Klonen kopiert nur den Verweis auf die Wurzel und den auf den Zähler der Familie und zählt beide hoch. Das kostet O(1), unabhängig von der Größe.

```
Version 1:   W ──┬── K1 ── [Blatt 9]
                 └── K2 ── …
Version 2:   W   (derselbe Baum)
```

### Ändern (Path Copying)

Schreibender Zugriff geht von der Wurzel zum Blatt. Auf jedem Knoten des Wegs wird geprüft, ob er geteilt ist (Zähler > 1). Ein geteilter Knoten wird kopiert und der Verweis im Elternknoten auf die Kopie umgebogen. Ein Knoten, der nur dieser Version gehört, wird direkt verändert. In Rust erledigt `Arc::make_mut` beides in einem Aufruf.

```
Version 1:   W  ──┬── K1  ── [Blatt 9]
                  └── K2 ── …
Version 2:   W' ──┬── K1' ── [Blatt 9']       ← Pfad und Blatt kopiert
                  └── K2 ── …                   ← geteilt
```

Ändert dieselbe Version danach ein Objekt im selben Blatt oder auf demselben Pfad, gehören diese Knoten ihr schon allein, und es wird nichts mehr kopiert. Eine Operation, die viele Objekte nahe beieinander ändert, zahlt also nur einmal.

### Anhängen

`insert!` nimmt die nächste ID aus dem Block der Version. Ist der Block leer, holt es mit einer atomaren Operation den nächsten Block von `ARENA_LEAF_WIDTH` IDs vom Zähler der Familie. Die Blöcke beginnen immer an der Grenze eines Blatts, ein Block füllt also genau ein Blatt.

Ein Klon übernimmt den Block nicht, sondern beginnt mit einem leeren. Sonst würden Original und Klon dieselben IDs vergeben. Verwirft eine Version ihren Block halb benutzt, bleiben die übrigen IDs ungenutzt. Sie sind verbraucht und werden nie vergeben.

Dann läuft `insert!` wie eine Änderung zum Platz der ID. Passt die ID nicht in den Baum (Index ≥ `ARENA_LEAF_WIDTH` · `ARENA_BRANCH_WIDTH`^(Höhe − 1)), entsteht so oft eine neue Wurzel, deren erstes Kind die alte Wurzel ist, bis sie passt. Die bestehenden Knoten werden dabei nicht angefasst. Fehlt ein Knoten auf dem Weg, wird er leer angelegt.

```
Basis:      IDs 0–15 vergeben, Zähler der Familie bei 16
Version A:  insert! → holt Block 16–23, bekommt 16
Version B:  insert! → holt Block 24–31, bekommt 24
In A ist 24 leer, in B ist 16 leer. Beide Zugriffe sind Fehler.
```

### Löschen

`remove!` leert den Platz wie eine Änderung. Die ID bleibt verbraucht und wird nie wieder vergeben. Wird dabei ein Blatt ganz leer, wird es aus dem Elternknoten entfernt, und ein innerer Knoten ohne Kinder ebenso. Sonst bleibt der leere Platz im Blatt und kostet den Speicher eines Objekts, bis `compact` aufgerufen wird.

### Vergleichen

`diff` liefert die Plätze, in denen sich eine Version von einer älteren derselben Familie unterscheidet, z. B. damit das [Naming](naming.md#ablauf) am Ende eines Features nur die geänderten Objekte bearbeitet. Es geht beide Bäume gleichzeitig von der Wurzel ab. Zeigen beide auf denselben Knoten, ist der ganze Teilbaum unverändert und wird übersprungen. Sonst werden die Kinder verglichen, im Blatt jeder Platz: leer in der älteren und belegt in der neuen Version ist `Added`, umgekehrt `Removed`, belegt in beiden ist `Changed`, wenn die Objekte verschieden sind. Verglichen werden die Objekte mit `==`, weil ein kopiertes Blatt auch die Objekte enthält, die sich nicht geändert haben. Hat die neue Version mehr Ebenen, wird die ältere so behandelt, als wäre ihre Wurzel das erste Kind (so wächst der Baum beim [Anhängen](#anhangen)).

Der Aufwand ist O(geänderte Blätter · (`ARENA_LEAF_WIDTH` + Höhe)), unabhängig von der Größe der Arena, weil Path Copying genau die Blätter und Knoten kopiert, in denen sich etwas geändert hat.

### Freigeben

Wird eine Version verworfen, gibt der Compiler ihre Wurzel frei (in Rust über automatisch eingefügte `drop`-Aufrufe). Das zählt die Zähler der Kinder herunter. Knoten, die noch eine andere Version benutzt, bleiben. Alle anderen werden freigegeben, rekursiv bis zu den Objekten. Der Zähler der Familie wird mit ihrer letzten Version freigegeben. Es gibt weder einen Garbage Collector noch einen expliziten Aufruf zum Aufräumen.

### Parallelität

Ein geteilter Knoten wird nie verändert, nur kopiert. Mehrere Threads können deshalb ohne Sperre aus derselben Version lesen oder jeweils eine eigene Version verändern. Atomar sind nur die Referenzzähler und der Zähler der Familie. Den berührt eine Version nur einmal pro `ARENA_LEAF_WIDTH` neuen Objekten.

Der Kernel nutzt davon das Lesen. Geschrieben wird an einer World immer nur aus einem Thread (siehe [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit)). Die IDs sind damit eine Funktion der Eingabe. Dass auch gleichzeitiges Schreiben in Versionen derselben Basis richtig bleibt, ist eine Sicherheit, keine Zielgröße.

### compact

`compact` baut eine neue Arena ohne leere Plätze und gibt die Zuordnung alte ID → neue ID zurück. Die neue Arena gründet eine **neue Familie** mit eigenem Zähler: Ihre IDs beginnen wieder bei 0 und haben mit denen der alten Familie nichts zu tun. Weil sich dabei jede ID ändern kann, teilt das Ergebnis auch keinen Knoten mehr mit anderen Versionen. Objekte in Knoten, die keine andere Version teilt, werden verschoben statt kopiert. Für den Speicher ist `compact` selten nötig (siehe [Löschen und Lücken](#loschen-neubau-und-parallele-versionen)). Es ist nur sinnvoll, wenn keine alten Versionen mehr gebraucht werden, z. B. beim Speichern oder Exportieren.

## Klasse

```
trait Id
  # Implementiert von allen ID-Klassen (FaceId, EdgeId, …, SketchPointId, …)
  def from_index(u32 index) -> Self
  def index -> u32
end

class Arena<I: Id, T>
  ArenaRoot<T>? root        # Leer: Arena ohne belegte Plätze
  u32 shift                 # Bits unterhalb der Wurzel. 0: Die Wurzel ist ein Blatt.
  u32 live                  # Anzahl belegter Plätze
  Shared<Atomic<u64>> next_id   # Erste ID des nächsten freien Blocks. Geteilt von allen Versionen der Familie, als einziges veränderlich und deshalb atomar.
  u32 block_next            # Nächste ID im Block dieser Version
  u32 block_left            # Wie viele IDs im Block noch frei sind. 0 nach einem Klon.

  def new -> Arena<I, T>
    # Leere Arena, die eine neue Familie gründet
  end

  def clone -> Arena<I, T>
    # O(1). Teilt Baum und Zähler der Familie, übernimmt aber nicht den Block.
  end

  def get(I id) -> &T
    # Das Objekt zu id. Bug (InvalidId), wenn der Platz in dieser Version leer ist (gelöscht, in einer anderen Version vergeben oder nie vergeben).
  end

  def try_get(I id) -> &T?
    # Wie get, aber leer statt Fehler
  end

  def iter -> (I, &T)[]
    # Alle belegten Plätze in aufsteigender Reihenfolge der ID, als Iterator ohne Kopie. Fehlende Teilbäume werden übersprungen.
  end

  def id_count -> u32
    # Anzahl der IDs, die die Familie bisher vergeben hat, einschließlich der Blöcke aller Versionen. Alle IDs der Familie sind kleiner. Kann wachsen, während andere Versionen IDs holen.
  end

  def live -> u32
    # Anzahl der belegten Plätze dieser Version
  end

  def insert!(move T item) -> I
    # Hängt item an und gibt seine ID zurück, die in der ganzen Familie neu ist. Kopiert Pfad und Blatt, falls geteilt.
    # Sind 2^32 IDs vergeben, ist das ein Bug; dazu kommt es nicht, weil das Bauteil die Familie vorher neu baut (ID_REBUILD_THRESHOLD).
  end

  def get_mut!(I id) -> &mut T
    # Schreibender Zugriff. Kopiert Pfad und Blatt, falls geteilt. Bug (InvalidId), wenn der Platz leer ist.
  end

  def remove!(I id) -> T
    # Leert den Platz und gibt das Objekt zurück. Die ID bleibt verbraucht. Entfernt Blätter und Knoten, die dadurch leer werden. Bug (InvalidId), wenn der Platz leer ist.
  end

  def move compact -> (Arena<I, T>, I?[])
    # Neue Arena in einer neuen Familie, ohne leere Plätze, und die Zuordnung alte ID → neue ID (leer für IDs ohne Objekt)
  end

  def same_version?(Arena<I, T> other) -> bool
    # Wahr, wenn beide zur selben Familie gehören und denselben Baum teilen, also eine ein unveränderter Klon der anderen ist
  end

  def same_family?(Arena<I, T> other) -> bool
    # Wahr, wenn beide zur selben Familie gehören, also denselben Zähler next_id teilen
  end

  def diff(Arena<I, T> older) -> ArenaChange<I>[]
    # Alle Plätze, in denen sich self von older unterscheidet, in aufsteigender Reihenfolge der ID, als Iterator.
    # older muss zur selben Familie gehören. Teilbäume, die beide teilen, werden übersprungen. Siehe Vergleichen.
  end
end

enum ArenaChange<I>
  Added(I id)      # In older leer, in self belegt
  Removed(I id)    # In older belegt, in self leer
  Changed(I id)    # In beiden belegt, die Objekte sind verschieden
end

class ArenaLeaf<T>
  T? slots[ARENA_LEAF_WIDTH]
end

enum ArenaBranch<T>
  Inner(Shared<ArenaBranch<T>>? children[ARENA_BRANCH_WIDTH])   # Die Kinder sind innere Knoten
  Bottom(Shared<ArenaLeaf<T>>? children[ARENA_BRANCH_WIDTH])    # Die Kinder sind Blätter
end

enum ArenaRoot<T>
  Leaf(Shared<ArenaLeaf<T>>)       # Solange alle IDs der Version in ein Blatt passen
  Branch(Shared<ArenaBranch<T>>)
end
```

In Sprachen ohne Generics gibt es eine Arena-Klasse pro ID-Typ (`VertexArena` mit `VertexId`, `EdgeArena` mit `EdgeId` usw.). Die Methoden mit `!` und `compact` verlangen, dass `T` geklont werden kann, `diff`, dass `T` mit `==` verglichen werden kann, weil ein geteiltes Blatt beim Schreiben kopiert wird. `Atomic<u64>` ist eine Zahl, die mehrere Threads ohne Sperre gleichzeitig erhöhen dürfen (in Rust `AtomicU64`).

## Größe der Objekte

Geschätzt aus den Klassen der [Topologie](topologie.md#klassen), so wie Rust sie anlegen würde: eine ID 4 Byte, eine kurze Liste mit Platz für n Elemente im Objekt 8 + max(4n, 16) Byte (siehe [Konstanten der Topologie](topologie.md#konstanten); gemessen wurde unten noch mit Heap-Arrays à 24 Byte), `Surface` und `Curve` je 96 Byte (größte analytische Variante: Frame aus 3 Vektoren und 2 Radien, plus Tag), `PCurve` etwa 56 Byte. NURBS und prozedurale Geometrie sind nur ein Pointer.

| Objekt | Größe | Anzahl pro Face |
|---|---|---|
| Face | ≈ 144 Byte | 1 |
| Loop | ≈ 48 Byte (32 mit Heap-Array) | ≈ 1,2 |
| Lane | ≈ 72 Byte | ≈ 5 |
| Edge | ≈ 152 Byte (168 mit Heap-Array) | ≈ 2,5 |
| Vertex | ≈ 64 Byte | ≈ 1,6 |

Die Anzahlen sind Annahmen für typische mechanische Teile: Jedes Face hat im Schnitt etwa 5 Edges, jede Edge 2 Lanes, und an den meisten Vertices treffen sich 3 Edges (das ergäbe 1,67 Vertices pro Face, gemessen wurde mit 1,6). Mit der Euler-Formel V − E + F = 2 allein passen sie nicht zusammen, erst mit den inneren Loops (Euler-Poincaré: V − E + F − R = 2 (S − G), R ≈ 0,2 pro Face) und einigen Löchern. Zusammen sind das etwa 1,08 KB pro Face. Typische Teile haben 100 bis 2.000 Faces, komplexe Guss- oder Formteile 10.000 bis 50.000.

## Messungen

Gemessen mit der Implementierung unten, Release-Build, auf 16 Kernen unter WSL2. Zeiten sind der schnellste von 3 bis 30 Läufen. Sie schwanken um etwa 10 %, das Durchlaufen in der realistischen World auch um mehr. Speicher wurde mit einem Allokator gezählt, der alle belegten Bytes mitzählt, und ist exakt.

### Realistische World

Fünf Arenas mit den Größen und Mengen aus der Tabelle oben. Historie aus 300 Features: Jedes ändert 30 Faces und erzeugt 20 neue, die übrigen Objektarten im selben Verhältnis (z. B. 150 Lanes und 75 Edges), je zur Hälfte gehäuft (Bereiche von 64 IDs) und zufällig verteilt. „4 × `get`“ liest zufällig je eine Edge, Lane, Loop und Face. „`iter`“ durchläuft alle Edges und Lanes.

| Blatt / Knoten | Faces | Basis | Speicher pro Feature | Zeit pro Feature | 4 × `get` | `iter` |
|---|---|---|---|---|---|---|
| 4 / 32 | 2.000 | 2,2 MB | 188 KB | 210 µs | 19 ns | 17 µs |
| **8 / 32** | 2.000 | 2,2 MB | 260 KB | 233 µs | 17 ns | 13 µs |
| 4 / 16 | 20.000 | 22,5 MB | 195 KB | 226 µs | 79 ns | 197 µs |
| 4 / 32 | 20.000 | 22,4 MB | 212 KB | 232 µs | 55 ns | 185 µs |
| 4 / 64 | 20.000 | 22,4 MB | 249 KB | 288 µs | 55 ns | 193 µs |
| 8 / 16 | 20.000 | 21,7 MB | 277 KB | 270 µs | 67 ns | 147 µs |
| **8 / 32** | 20.000 | 21,7 MB | 292 KB | 283 µs | 52 ns | 147 µs |
| 8 / 64 | 20.000 | 21,7 MB | 325 KB | 332 µs | 43 ns | 144 µs |
| 16 / 32 | 20.000 | 21,3 MB | 434 KB | 369 µs | 52 ns | 125 µs |
| 32 / 32 | 20.000 | 21,2 MB | 697 KB | 559 µs | 41 ns | 128 µs |
| 4 / 32 | 200.000 | 224 MB | 249 KB | 332 µs | 183 ns | 4,9 ms |
| **8 / 32** | 200.000 | 217 MB | 331 KB | 414 µs | 177 ns | 4,5 ms |
| 8 / 64 | 200.000 | 217 MB | 375 KB | 443 µs | 135 ns | 4,4 ms |

Pro Feature sind bei 20.000 Faces nur etwa 52 KB wirklich neu oder geändert. Der Rest sind unveränderte Objekte in kopierten Blättern und kopierte innere Knoten. 300 Features kosten mit 8 / 32 also 88 MB statt 6,4 GB für vollständige Kopien.

Gegenüber einer ersten Implementierung mit einem Tag in jedem Kind (16 statt 8 Byte pro Kind) und einem Zähler pro Version braucht 8 / 32 bei 20.000 Faces 16 % weniger Speicher pro Feature (292 statt 348 KB), bei 200.000 Faces 21 % weniger (331 statt 419 KB), und `get` ist etwa ein Drittel schneller (52 statt 76 ns), weil ein innerer Knoten nur noch halb so viele Cache Lines belegt.

### Löschen, Neubau und parallele Versionen

Dieselbe World mit 20.000 Faces und 8 / 32:

| Fall | Speicher |
|---|---|
| Historie wie oben | 292 KB pro Feature |
| Historie, in der jedes Feature zusätzlich 10 Faces löscht (übrige Objektarten im selben Verhältnis) | 381 KB pro Feature |
| Letzte Version dieser Historie allein, 23.264 Faces bei 27.200 vergebenen IDs | 28,8 MB, nach `compact` 25,2 MB |
| Feature 150 geändert, Features 150 bis 300 neu gebaut, die alte Historie lebt weiter | 263 KB pro neu gebautem Feature |
| 8 Versionen derselben Basis, die je 500 Lanes anhängen, nacheinander bzw. abwechselnd | je 327 bzw. 324 KB pro Version |

Durch die gelöschten Objekte belegt die letzte Version 14 % mehr als nach `compact`. Zufällig verteilte Löschungen leeren selten ein ganzes Blatt, die Lücken kosten also etwa so viel wie die gelöschten Objekte. Weil jede Version IDs in Blöcken von einem Blatt holt, kosten abwechselnd vergebene IDs nichts zusätzlich. Ohne Blöcke wären es 588 statt 328 KB pro Version, weil jedes Blatt nur ein Achtel neue Objekte enthielte.

### Einzelne Operationen

100.000 Objekte zu 64 Byte, verglichen mit einem einfachen Array (`Vec<Option<Face>>`):

| Was | Array | Arena 8 / 32 |
|---|---|---|
| Neue Version (`clone`) | 220 µs | 20 ns |
| Neue Version mit 50 zufällig geänderten Objekten | 220 µs | 13 µs |
| Zufälliges `get` | 3,3 ns | 8,6 ns |
| Alle durchlaufen mit `iter` | 69 µs | 89 µs |
| Alle durchlaufen mit `get(i)` für jedes i | – | 172 µs |
| `get_mut`, Version ungeteilt | 3,1 ns | 23 ns |
| `insert`, 1 Thread bzw. 8 Threads gleichzeitig in eigene Versionen derselben Basis | – | 73 bzw. 145 ns |
| Speicher einer Version ohne Teilen | 7,20 MB | 7,51 MB |
| 500 Versionen mit je 50 zufälligen Änderungen und 10 neuen Objekten | 3.697 MB (ausgerechnet) | 24,1 MB |
| Diese Historie freigeben | – | 8 ms, danach kein Byte mehr belegt |

Lesen aus mehreren Threads (je 5 Mio. `get`): 1 Thread 51 ms, 4 Threads 53 ms, 8 Threads 67 ms. Lesen berührt keine Referenzzähler und skaliert deshalb, bis die Speicherbandbreite begrenzt.

### Warum ein tieferer Baum nicht schneller ist

Jeder Sprung im Baum ist ein Ladevorgang, dessen Adresse erst feststeht, wenn der vorige fertig ist. Die CPU kann diese Ladevorgänge nicht parallel ausführen, und der Prefetcher kann sie nicht vorhersagen. Selbst wenn alles im L1-Cache liegt, kostet jede Ebene etwa 1 ns (gemessen mit nur 1.000 benachbarten Objekten: 9 Ebenen 11,2 ns, 3 Ebenen 3,5 ns). Ohne Cache dominieren die Cache Misses der unteren Ebenen. Deshalb sind die inneren Knoten breit und nur die Blätter klein.

### Tests

- Vergleich mit einem einfachen Modell über 300.000 zufällige Operationen auf bis zu 40 Versionen gleichzeitig (`insert!`, `remove!`, `get_mut!`, Klonen, Verwerfen, `compact`), nach jedem 1000. Schritt alle Versionen vollständig geprüft, auch mit IDs, die nur in anderen Versionen existieren. Jede vergebene ID ist in ihrer Familie neu.
- Dasselbe mit den Breiten 2 / 4, 4 / 16, 16 / 32 und 32 / 64. Alles im Release-Build, die Breite 8 / 32 auch im Debug-Build, der Überläufe prüft.
- Geschwister vergeben nie dieselbe ID, und die ID des einen ist im anderen ein Fehler. Ein Klon übernimmt den Block nicht.
- 8 Threads hängen je 10.000 Objekte an eigene Versionen derselben Basis: 80.000 verschiedene IDs, die Basis bleibt unverändert.
- Wachsen über die Grenzen der Ebenen hinweg bis 300.000 IDs.
- Leere Blätter werden entfernt. Wird alles gelöscht, ist der Baum leer, und die nächste ID ist trotzdem neu.
- `compact` gründet eine neue Familie und erhält die Reihenfolge.
- Keine Lecks: Ein Zähler aller lebenden Objekte steht nach dem Verwerfen aller Versionen auf 0.
- 2 Mio. Einträge freigeben ohne Stack Overflow (die Rekursion ist nur so tief wie der Baum).

## Fallstricke

- **Zufälliger Zugriff ist etwa 2,6-mal langsamer als ein Array.** Wer alle Objekte braucht, nimmt `iter`, nicht `get(i)` in einer Schleife: `iter` geht den Weg nur einmal pro Blatt und ist damit fast so schnell wie ein Array.
- **`get_mut!` ist etwa 7-mal langsamer als ein Array**, auch wenn nichts kopiert wird. `Arc::make_mut` prüft auf jeder Ebene den Zähler mit einer atomaren Operation. Für Operationen, deren Laufzeit in der Geometrie steckt, ist das unerheblich. Falls es doch stört, gibt es die Technik der Transients, z. B. in Clojure: Knoten tragen eine Markierung ihres Besitzers, und eine Operation, die einen Knoten schon besitzt, braucht keinen Zähler zu prüfen.
- **Objekte mit eigenen Daten auf dem Heap** machen die erste Änderung nach einem Klon teurer, weil beim Kopieren des Blatts jedes Objekt sein Array mitkopiert. Gemessen: 19 µs statt 13 µs für einen Klon mit 50 Änderungen, als die Listen der Topologie noch Heap-Arrays waren. Deshalb liegen die kurzen Listen der Topologie im Objekt (siehe [Konstanten der Topologie](topologie.md#konstanten)); nur Listen über der Konstante liegen auf dem Heap, und die Kopie eines Blatts ist sonst ein `memcpy`.
- **IDs sind nicht lückenlos.** Gelöschte Objekte, IDs anderer Versionen der Familie und halb benutzte Blöcke hinterlassen Lücken. Wer Daten pro ID in einem eigenen Array ablegt, braucht dafür `id_count` Plätze, nicht `live`.
- **Verworfene Versionen verbrauchen IDs.** Jede Regenerierung ab Feature k baut die Objekte der Features k bis n neu und bekommt dafür neue IDs, auch eine Vorschau, die danach verworfen wird. Mit den Annahmen der [realistischen World](#realistische-world) (etwa 150 neue Lanes pro Feature) verbraucht eine Vorschau an Feature 5 von 300 etwa 40.000 Lane-IDs pro Bild; bei 30 Bildern pro Sekunde ist `u32` nach etwa einer Stunde Ziehen in Summe erschöpft. Das gilt pro Sitzung, weil jede Sitzung mit einer frischen Familie beginnt (die Datei wird beim Öffnen regeneriert). Deshalb baut das Bauteil die Familie neu, sobald `id_count` einer Arena `ID_REBUILD_THRESHOLD` überschreitet (siehe [Neubau der Familie](naming.md#neubau-der-familie)). Das geht gefahrlos, weil IDs den Kernel nie verlassen (siehe [IDs bleiben im Kernel](topologie.md#zugriff)).
- **IDs hängen von der Reihenfolge ab, in der Versionen ihre Blöcke holen.** Holten zwei Threads gleichzeitig Blöcke derselben Familie, wäre diese Reihenfolge zufällig, und alles, was von IDs abhängt (die Reihenfolge von `iter`, der Rang im [Naming](naming.md#gleichnamige-objekte-unterscheiden)), wäre nicht deterministisch. Deshalb schreibt an einer World nur ein Thread (siehe [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit)). Neue Objekte bekommen trotzdem bei jeder Regenerierung andere IDs, weil der Zähler der Familie nie zurückgesetzt wird. Wer eine Reihenfolge braucht, die Regenerierungen überdauert, nimmt Namen.
- **`compact` zerstört das Teilen und vergibt neue IDs.** Wird es nach jeder Operation aufgerufen, ist jede Version wieder eine vollständige Kopie. IDs aus der alten Familie gelten in der neuen nicht, umgerechnet wird nur über die zurückgegebene Zuordnung.
- **Kein Schreiben über geteilte Referenzen.** Eine Reference aus `get` ist nur gültig, solange die Arena nicht verändert wird. In Rust prüft das der Borrow Checker, in anderen Sprachen muss die Regel für [Handles](topologie.md#handles) eingehalten werden.
- **Atomare Zähler, die zwischen Threads wandern.** Lesen berührt keine Zähler, Schreiben schon: Jede Kopie eines inneren Knotens erhöht die Zähler seiner bis zu 31 unveränderten Kinder, jede Kopie eines Blatts die Zähler der geteilten Geometrie seiner Objekte, und das Verwerfen einer Version zählt sie wieder herunter. Dazu kommt der Zähler der Familie, einmal pro Block. Verändern mehrere Threads Versionen derselben Basis, schreiben sie auf dieselben Zähler, und deren Cache Lines wandern zwischen den Kernen. Das Ergebnis bleibt richtig, aber Schreiben skaliert schlechter als Lesen: 8 Threads, die gleichzeitig anhängen, brauchen pro `insert` doppelt so lange wie einer. Ohne Blöcke wäre es das Vierfache. Im Kernel kommt der Fall nur über geteilte Geometrie vor, weil Versionen derselben Familie nie gleichzeitig geschrieben werden (siehe [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit)).
- **Alles ist an geschätzten Objekten gemessen.** Größen, Mengen und Muster der Änderungen sind Annahmen, und die Tests und Benchmarks oben waren Code zum Ausprobieren. Sobald es echte Teile und Operationen gibt, werden Tests und Benchmarks mit ihnen wiederholt und die Konstanten daran überprüft.
- **64-Bit-Plattform.** Die Kapazität wird als `usize` berechnet und läuft bei 2^32 IDs auf einer 32-Bit-Plattform über.

## Verworfene Alternativen

- **Vollständige Kopie pro Version:** Bei der realistischen World etwa 60-mal mehr Speicher für die Historie (6,4 GB statt 110 MB, gemessen oben).
- **Ein `Shared` pro Objekt** (Array von Pointern): Eine neue Version kopiert N Pointer und erhöht N atomare Zähler, und beim Durchlaufen liegt jedes Objekt an einer anderen Stelle im Speicher.
- **Flache Blöcke** (eine Ebene von `Shared`-Blöcken): Eine neue Version kopiert N / Blockgröße Verweise statt O(1).
- **Pool mit Indizes:** Alle Objekte aller Versionen liegen in einem gemeinsamen Pool, Versionen speichern nur Indizes. Die Einheit, die der Compiler freigeben kann, ist dann der ganze Pool, also braucht es eine eigene Speicherbereinigung (Mark-and-Sweep) über alle lebenden Versionen, und das Anhängen muss synchronisiert werden.
- **In place ändern mit Undo-Log (Journal):** Flache Arrays, jedes Feature zeichnet seine Änderungen auf, Rollback wendet sie rückwärts an. Schneller (`get` wie ein Array statt 2,6×, `get_mut!` statt 7×) und kleiner (etwa 30 bis 80 KB pro Feature statt 292 KB). Trotzdem verworfen: Eine World wäre kein Wert mehr. Es gäbe nur einen lebenden Zustand, der Eingangszustand eines Features würde verändert, Versionen ließen sich nicht ohne Sperren zwischen Threads teilen, und ein Fehler ließe sich nicht an einer unveränderten Eingabe nachstellen. Die Zugriffszeiten der Arena liegen im Bereich von Nanosekunden und sind nicht der Engpass eines Kernels; der liegt in der Geometrie.
- **Gleiche Breite für Blätter und Knoten:** Mit 32 mehr als doppelt so viel Speicher pro Feature, mit 8 ein tieferer Baum und langsameres Lesen.
- **Zähler pro Version:** Zwei Versionen derselben Basis vergeben dieselbe ID für verschiedene Objekte.
- **Zähler der Familie ohne Blöcke:** Threads, die gleichzeitig anhängen, streiten sich bei jedem `insert` um den Zähler, und ihre IDs verzahnen sich, sodass jedes neue Blatt nur zum Teil gefüllt ist (gemessen oben).
- **Tag in jedem Kind** (ein Kind weiß selbst, ob es Blatt oder Knoten ist): Ein Kind ist dann 16 statt 8 Byte groß, obwohl alle Kinder eines Knotens dieselbe Art haben. Kostet 16 bis 21 % Speicher pro Feature und ein Drittel der Lesegeschwindigkeit.
- **`u64`-IDs gegen die Erschöpfung:** nie erschöpft und ohne Mechanik, aber ein Face hat mit seinen Loops, Lanes, Edges und Vertices etwa 31 IDs, also +124 Byte auf etwa 1.080, +11 % Speicher der Topologie, dauerhaft. Bleibt die Alternative, falls der [Neubau der Familie](naming.md#neubau-der-familie) sich als störend erweist.
- **Zähler nach einer verworfenen Vorschau zurücksetzen:** Die Anwendung hält den Zustand einer Vorschau, bis der nächste berechnet ist, sonst flackert die Anzeige. Die nächste Vorschau bekäme dieselben IDs für andere Objekte, und zwei lebende Versionen derselben Familie widersprächen sich. Solange IDs den Kernel nicht verlassen, wäre das nur ein innerer Widerspruch, aber „eine ID wird nie zweimal vergeben“ ist die Regel, die die Arena einfach macht, und sie wird nicht aufgeweicht. Zurücksetzen nur, wenn der Block der verworfenen Version der oberste ist, scheitert aus demselben Grund: Die nächste Vorschau holt IDs, bevor die alte verworfen ist.

## Rust-Implementierung

Vollständig, ohne Abhängigkeiten und ohne `unsafe`. Die Konstanten heißen hier ohne das Präfix `ARENA_`, weil sie im Modul der Arena liegen. `get_mut!` heißt `get_mut`, `same_version?` heißt `ptr_eq`. Die Typen heißen ohne das Präfix `Arena` (`Leaf`, `Branch`, `Root`), und der Block ist ein Tupel `block` aus `block_next` und `block_left`.

### Konstanten und IDs

```rust
//! Arena als persistenter Vektor: ein Array mit Versionen, deren unveränderte Teile geteilt werden.

use std::marker::PhantomData;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

/// Bits des Index für den Platz im Blatt.
pub const LEAF_BITS: u32 = 3;
/// Bits des Index pro Ebene innerer Knoten.
pub const BRANCH_BITS: u32 = 5;
/// Plätze pro Blatt: 2^LEAF_BITS = 8. Zugleich die Größe eines Blocks von IDs.
pub const LEAF_WIDTH: usize = 1 << LEAF_BITS;
/// Kinder pro innerem Knoten: 2^BRANCH_BITS = 32.
pub const BRANCH_WIDTH: usize = 1 << BRANCH_BITS;
/// Masken, die aus einem Index die Position innerhalb eines Knotens schneiden.
const LEAF_MASK: usize = LEAF_WIDTH - 1;
const BRANCH_MASK: usize = BRANCH_WIDTH - 1;

/// Kapazität eines Baums, dessen Wurzel diesen shift hat.
fn capacity(shift: u32) -> usize {
    if shift == 0 { LEAF_WIDTH } else { BRANCH_WIDTH << shift }
}

/// Typ einer ID, z. B. FaceId. Intern ein NonZeroU32 mit index + 1, damit Option<Id> 4 Byte groß ist.
pub trait Id: Copy {
    fn from_index(index: u32) -> Self;
    fn index(self) -> u32;
}
```

- `capacity` ist die Anzahl IDs, die ein Baum mit dieser Wurzel aufnehmen kann: 8 für ein Blatt als Wurzel, sonst `BRANCH_WIDTH << shift` (256, 8.192, 262.144, …).
- Jede ID-Klasse implementiert `Id`. Die Arena ist generisch über den ID-Typ, deshalb gibt `Arena<FaceId, Face>` nur `FaceId` heraus und nimmt nur `FaceId` an. Eine `EdgeId` an eine Arena der Faces zu geben ist ein Compile-Fehler.

### Knoten

```rust
/// Blatt: die Objekte am Stück.
type Leaf<T> = [Option<T>; LEAF_WIDTH];

/// Innerer Knoten. Ob seine Kinder Blätter oder innere Knoten sind, steht einmal im Knoten, nicht in jedem Kind.
#[derive(Clone)]
enum Branch<T> {
    Inner([Option<Arc<Branch<T>>>; BRANCH_WIDTH]),
    Bottom([Option<Arc<Leaf<T>>>; BRANCH_WIDTH]),
}

/// Wurzel: ein Blatt, solange die Arena höchstens LEAF_WIDTH IDs umfasst, sonst ein innerer Knoten.
enum Root<T> {
    Leaf(Arc<Leaf<T>>),
    Branch(Arc<Branch<T>>),
}

impl<T> Clone for Root<T> {
    fn clone(&self) -> Self {
        match self {
            Root::Leaf(l) => Root::Leaf(Arc::clone(l)),
            Root::Branch(b) => Root::Branch(Arc::clone(b)),
        }
    }
}

fn empty<X, const W: usize>() -> [Option<X>; W] {
    std::array::from_fn(|_| None)
}

/// Leerer innerer Knoten mit diesem shift.
fn new_branch<T>(shift: u32) -> Branch<T> {
    if shift == LEAF_BITS { Branch::Bottom(empty()) } else { Branch::Inner(empty()) }
}
```

- `Arc<[…; N]>` ist **eine** Allokation: Zähler und alle Plätze liegen direkt hintereinander. Ein Blatt mit Edges zu 168 Byte ist so 8 · 168 Byte plus 16 Byte für die Zähler.
- Ein Kind ist ein `Option<Arc<…>>`, also ein Pointer, der für „kein Kind“ null ist: 8 Byte. Ein innerer Knoten ist damit 32 · 8 Byte plus 8 Byte für das Tag `Inner`/`Bottom` plus 16 Byte für die Zähler. Das Tag steht im Knoten, weil alle Blätter auf derselben Tiefe liegen und alle Kinder eines Knotens deshalb dieselbe Art haben.
- `Option<T>` braucht kein eigenes Tag, wenn `T` einen Wert hat, der nie vorkommt. Bei den Objekten der Topologie ist das der Fall: Jedes trägt eine ID, die `index + 1` in einem `NonZeroU32` speichert (siehe [IDs](topologie.md#ids)), oder einen `Name`-Pointer.
- `Clone` für `Branch` wird abgeleitet und verlangt `T: Clone`. Es wird nur beim Schreiben gebraucht (`Arc::make_mut`), wo `T: Clone` ohnehin gilt. `Clone` für `Root` ist von Hand geschrieben, weil es nur den `Arc` klont und deshalb für jedes `T` gehen soll.
- `empty` baut ein Array aus leeren Plätzen, auch für Typen, die selbst nicht `Copy` oder `Default` sind. Die Länge ergibt sich aus dem Typ, in den das Ergebnis geschrieben wird.
- `new_branch` legt einen leeren inneren Knoten an: `Bottom` direkt über den Blättern (`shift` = `LEAF_BITS`), sonst `Inner`.

### Die Arena

```rust
pub struct Arena<I, T> {
    root: Option<Root<T>>,
    shift: u32,              // Bits unterhalb der Wurzel. 0: Die Wurzel ist ein Blatt.
    live: u32,               // Anzahl belegter Plätze
    next_id: Arc<AtomicU64>, // Erste ID des nächsten freien Blocks, geteilt von allen Versionen der Familie
    block: (u32, u32),       // Block dieser Version: nächste ID und wie viele noch frei sind. Leer nach einem Klon.
    _id: PhantomData<fn() -> I>,
}

impl<I, T> Clone for Arena<I, T> {
    /// O(1): Baum und Zähler der Familie werden geteilt, der Block nicht.
    fn clone(&self) -> Self {
        Arena { root: self.root.clone(), shift: self.shift, live: self.live, next_id: Arc::clone(&self.next_id), block: (0, 0), _id: PhantomData }
    }
}

impl<I: Id, T> Default for Arena<I, T> {
    fn default() -> Self {
        Self::new()
    }
}
```

- `PhantomData<fn() -> I>` bindet den ID-Typ an die Arena, ohne eine ID zu speichern. Die Form `fn() -> I` sorgt dafür, dass die Arena unabhängig von `I` zwischen Threads geteilt werden darf.
- Ob die Arena zwischen Threads geteilt werden darf, leitet Rust aus `Arc`, `AtomicU64` und `T` ab: Ist `T` threadsicher, ist es die Arena auch. Dafür ist kein Code nötig.
- `next_id` ist ein `u64`, damit er nie überläuft, auch wenn Versionen nach dem Erreichen von 2^32 IDs weiter Blöcke anfordern. Ob ein Block noch in `u32` passt, prüft `insert`.
- `clone` kopiert die Felder, erhöht zwei Zähler und setzt den Block auf leer.

### Lesen

```rust
impl<I: Id, T> Arena<I, T> {
    /// Leere Arena, die eine neue Familie gründet.
    pub fn new() -> Self {
        Arena { root: None, shift: 0, live: 0, next_id: Arc::new(AtomicU64::new(0)), block: (0, 0), _id: PhantomData }
    }

    /// Anzahl der IDs, die die Familie bisher vergeben hat. Alle IDs der Familie sind kleiner.
    pub fn id_count(&self) -> u32 {
        u32::try_from(self.next_id.load(Ordering::Relaxed)).unwrap_or(u32::MAX)
    }

    pub fn live(&self) -> u32 {
        self.live
    }

    /// Das Objekt zu id. Fehler, wenn der Platz in dieser Version leer ist.
    pub fn get(&self, id: I) -> &T {
        self.try_get(id).expect("Zugriff auf eine gelöschte oder unbekannte ID")
    }

    pub fn try_get(&self, id: I) -> Option<&T> {
        let i = id.index() as usize;
        if i >= capacity(self.shift) {
            return None;
        }
        let mut b = match self.root.as_ref()? {
            Root::Leaf(l) => return l[i & LEAF_MASK].as_ref(),
            Root::Branch(b) => b,
        };
        let mut shift = self.shift;
        loop {
            let k = (i >> shift) & BRANCH_MASK;
            match &**b {
                Branch::Inner(c) => {
                    b = c[k].as_ref()?;
                    shift -= BRANCH_BITS;
                }
                Branch::Bottom(c) => return c[k].as_ref()?[i & LEAF_MASK].as_ref(),
            }
        }
    }
```

`try_get` prüft zuerst, ob der Index in den Baum passt. Ohne die Prüfung würden die Masken die oberen Bits abschneiden, und ein zu großer Index fände ein falsches Objekt. Dann geht es von der Wurzel nach unten: In jedem inneren Knoten schneiden `>> shift` und `& BRANCH_MASK` die 5 Bits heraus, die das Kind bestimmen. Fehlt das Kind, gibt `?` sofort „leer“ zurück. In `Bottom` ist das Kind ein Blatt und `i & LEAF_MASK` der Platz. Lesen verändert keinen Zähler und braucht keine atomare Operation. Deshalb skaliert es über Threads.

`id_count` liest den Zähler der Familie. Er kann zwischen zwei Aufrufen wachsen, wenn andere Versionen Blöcke holen. `Ordering::Relaxed` reicht, weil nur die Zahl selbst gebraucht wird und keine anderen Daten über den Zähler weitergegeben werden.

```rust
    /// Alle belegten Plätze in aufsteigender Reihenfolge der ID.
    pub fn iter(&self) -> impl Iterator<Item = (I, &T)> + '_ {
        let mut leaves = Leaves { stack: Vec::new(), root_leaf: None };
        match &self.root {
            None => {}
            Some(Root::Leaf(l)) => leaves.root_leaf = Some(&**l),
            Some(Root::Branch(b)) => leaves.stack.push((&**b, 0, self.shift, 0)),
        }
        leaves.flat_map(|(base, leaf)| {
            leaf.iter().enumerate().filter_map(move |(k, slot)| slot.as_ref().map(|item| (I::from_index((base + k) as u32), item)))
        })
    }

    /// true, wenn beide Arenas zur selben Familie gehören und denselben Baum teilen (gleiche Version oder unveränderter Klon).
    pub fn ptr_eq(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.next_id, &other.next_id)
            && match (&self.root, &other.root) {
                (None, None) => true,
                (Some(Root::Branch(a)), Some(Root::Branch(b))) => Arc::ptr_eq(a, b),
                (Some(Root::Leaf(a)), Some(Root::Leaf(b))) => Arc::ptr_eq(a, b),
                _ => false,
            }
    }
}

/// Iterator über die vorhandenen Blätter mit ihrem ersten Index. Fehlende Teilbäume werden übersprungen.
struct Leaves<'a, T> {
    stack: Vec<(&'a Branch<T>, usize, u32, usize)>, // Knoten, erster Index darunter, shift, nächstes Kind
    root_leaf: Option<&'a Leaf<T>>,                 // Wurzel, wenn sie ein Blatt ist
}

impl<'a, T> Iterator for Leaves<'a, T> {
    type Item = (usize, &'a Leaf<T>);

    fn next(&mut self) -> Option<Self::Item> {
        if let Some(l) = self.root_leaf.take() {
            return Some((0, l));
        }
        loop {
            let (node, base, shift, k) = self.stack.last_mut()?;
            if *k == BRANCH_WIDTH {
                self.stack.pop();
                continue;
            }
            let (node, child, shift) = (*node, *k, *shift);
            let child_base = *base + (child << shift);
            *k += 1;
            match node {
                Branch::Inner(c) => {
                    if let Some(b) = &c[child] {
                        self.stack.push((&**b, child_base, shift - BRANCH_BITS, 0));
                    }
                }
                Branch::Bottom(c) => {
                    if let Some(l) = &c[child] {
                        return Some((child_base, &**l));
                    }
                }
            }
        }
    }
}
```

- `iter` besteht aus zwei Teilen: `Leaves` geht den Baum der Reihe nach durch und liefert jedes vorhandene Blatt mit dem Index seines ersten Platzes. `flat_map` läuft dann über die Plätze des Blatts am Stück und überspringt leere. Die Trennung ist wichtig für die Geschwindigkeit: Die Schleife über die Plätze ist eine einfache Schleife über ein Array, die der Compiler gut optimiert. Ein Iterator, der für jedes Objekt durch den Code des Baums geht, war in der realistischen World 2,5-mal langsamer.
- `Leaves` hält einen Stack mit einem Eintrag pro Ebene, höchstens so viele wie die Höhe des Baums. Der erste Index eines Kindes ist der erste Index des Knotens plus `child << shift`. Fehlende Kinder werden übersprungen, Lücken kosten beim Durchlaufen also nur den Blick auf den leeren Verweis.
- `ptr_eq` vergleicht den Zähler der Familie und die Wurzeln. Ohne den Vergleich der Familie wären zwei unabhängige leere Arenas gleich. Dieselbe Idee eine Ebene tiefer angewandt ergäbe einen schnellen Vergleich zweier Versionen: Gleiche Teilbäume werden übersprungen, verglichen werden nur die Blätter, die sich unterscheiden.

### Schreiben

```rust
impl<I: Id, T: Clone> Arena<I, T> {
    /// Hängt item an und gibt seine ID zurück. Die ID ist in der ganzen Familie neu.
    pub fn insert(&mut self, item: T) -> I {
        if self.block.1 == 0 {
            // Neuer Block: ein ganzes Blatt
            let start = self.next_id.fetch_add(LEAF_WIDTH as u64, Ordering::Relaxed);
            u32::try_from(start + LEAF_WIDTH as u64 - 1).expect("Arena voll");
            self.block = (start as u32, LEAF_WIDTH as u32);
        }
        let i = self.block.0;
        self.block = (i.wrapping_add(1), self.block.1 - 1);
        while i as usize >= capacity(self.shift) {
            self.grow();
        }
        *self.slot_mut(i, true).unwrap() = Some(item);
        self.live += 1;
        I::from_index(i)
    }

    /// Neue Wurzel über der alten, die ihr erstes Kind wird.
    fn grow(&mut self) {
        self.root = self.root.take().map(|old| {
            let top = match old {
                Root::Leaf(l) => {
                    let mut c = empty();
                    c[0] = Some(l);
                    Branch::Bottom(c)
                }
                Root::Branch(b) => {
                    let mut c = empty();
                    c[0] = Some(b);
                    Branch::Inner(c)
                }
            };
            Root::Branch(Arc::new(top))
        });
        self.shift = if self.shift == 0 { LEAF_BITS } else { self.shift + BRANCH_BITS };
    }
```

- **Block holen:** Ist der Block leer, erhöht `fetch_add` den Zähler der Familie atomar um `LEAF_WIDTH` und gibt den alten Wert zurück. Das ist der Anfang des neuen Blocks. Weil der Zähler immer um `LEAF_WIDTH` wächst, beginnt jeder Block an der Grenze eines Blatts. Passt die letzte ID des Blocks nicht mehr in `u32`, ist die Arena voll.
- **ID nehmen:** Die nächste ID des Blocks. `wrapping_add` vermeidet einen Überlauf bei der allerletzten ID `u32::MAX`. Der Wert danach wird nie benutzt, weil der Block dann leer ist.
- **Baum zu klein:** Passt die ID nicht hinein, setzt `grow` so oft eine neue Wurzel darüber, bis sie passt. Die alte Wurzel wird dabei verschoben, nicht kopiert, und bleibt mit anderen Versionen geteilt. Über einem Blatt entsteht ein `Bottom`, über einem inneren Knoten ein `Inner`. Ist die Arena leer, wächst nur `shift`, die Knoten entstehen beim Anlegen.
- **Ablegen:** `slot_mut` mit `create` legt fehlende Knoten auf dem Weg an (siehe unten).

```rust
    /// Schreibender Zugriff. Kopiert Blatt und Pfad, falls sie mit einer anderen Version geteilt sind.
    pub fn get_mut(&mut self, id: I) -> &mut T {
        self.try_get(id).expect("Zugriff auf eine gelöschte oder unbekannte ID");
        self.slot_mut(id.index(), false).unwrap().as_mut().unwrap()
    }

    /// Platz von i. create: Fehlende Knoten werden leer angelegt, sonst ist das Ergebnis leer, wenn der Weg fehlt.
    fn slot_mut(&mut self, i: u32, create: bool) -> Option<&mut Option<T>> {
        let i = i as usize;
        let shift = self.shift;
        if self.root.is_none() {
            if !create {
                return None;
            }
            self.root = Some(if shift == 0 { Root::Leaf(Arc::new(empty())) } else { Root::Branch(Arc::new(new_branch(shift))) });
        }
        let mut b = match self.root.as_mut().unwrap() {
            Root::Leaf(l) => return Some(&mut Arc::make_mut(l)[i & LEAF_MASK]),
            Root::Branch(b) => b,
        };
        let mut shift = shift;
        loop {
            let k = (i >> shift) & BRANCH_MASK;
            match Arc::make_mut(b) {
                Branch::Inner(c) => {
                    shift -= BRANCH_BITS;
                    if c[k].is_none() {
                        if !create {
                            return None;
                        }
                        c[k] = Some(Arc::new(new_branch(shift)));
                    }
                    b = c[k].as_mut().unwrap();
                }
                Branch::Bottom(c) => {
                    if c[k].is_none() {
                        if !create {
                            return None;
                        }
                        c[k] = Some(Arc::new(empty()));
                    }
                    return Some(&mut Arc::make_mut(c[k].as_mut().unwrap())[i & LEAF_MASK]);
                }
            }
        }
    }
```

- `get_mut` prüft zuerst mit `try_get`, ob der Platz belegt ist. Erst dann wird geschrieben. So kopiert ein Zugriff mit einer falschen ID keinen Knoten, bevor er scheitert.
- **Abstieg:** `Arc::make_mut` gibt einen schreibbaren Zugriff auf den Knoten. Ist der Zähler 1, ist das der Knoten selbst. Sonst wird der Knoten kopiert, der `Arc` im Elternknoten auf die Kopie umgebogen und die Kopie zurückgegeben. Das ist das ganze Path Copying.
- **Fehlender Knoten:** Bei einer neuen ID kann ein Teilbaum noch fehlen, z. B. weil ein Block in einem neuen Blatt beginnt oder weil alles darin gelöscht wurde. Mit `create` wird er leer angelegt: ein `Bottom` oder `Inner` je nach `shift`, unter einem `Bottom` ein Blatt.

```rust
    /// Leert den Platz von id und gibt das Objekt zurück. Leere Blätter und Knoten werden entfernt.
    pub fn remove(&mut self, id: I) -> T {
        self.try_get(id).expect("Zugriff auf eine gelöschte oder unbekannte ID");
        let i = id.index() as usize;
        let (item, now_empty) = match self.root.as_mut().unwrap() {
            Root::Leaf(l) => take_leaf(l, i),
            Root::Branch(b) => take_branch(b, i, self.shift),
        };
        if now_empty {
            self.root = None;
        }
        self.live -= 1;
        item
    }
```

### compact

```rust
    /// Entfernt die leeren Plätze. Gibt die neue Arena und die Zuordnung alte ID → neue ID zurück.
    /// Die neue Arena gründet eine neue Familie.
    pub fn compact(self) -> (Arena<I, T>, Vec<Option<I>>) {
        let mut out = Arena::new();
        let mut map = Vec::new();
        let mut put = |old: usize, item: T| {
            map.resize(old + 1, None);
            map[old] = Some(out.insert(item));
        };
        match self.root {
            None => {}
            Some(Root::Leaf(l)) => drain_leaf(l, 0, &mut put),
            Some(Root::Branch(b)) => drain_branch(b, 0, self.shift, &mut put),
        }
        (out, map)
    }
}

/// Gibt alle Objekte des Blatts mit ihrem Index an f. Ungeteilt werden sie verschoben, geteilt geklont.
fn drain_leaf<T: Clone>(leaf: Arc<Leaf<T>>, base: usize, f: &mut impl FnMut(usize, T)) {
    match Arc::try_unwrap(leaf) {
        Ok(slots) => slots.into_iter().enumerate().for_each(|(k, s)| if let Some(x) = s { f(base + k, x) }),
        Err(shared) => shared.iter().enumerate().for_each(|(k, s)| if let Some(x) = s { f(base + k, x.clone()) }),
    }
}

fn drain_branch<T: Clone>(branch: Arc<Branch<T>>, base: usize, shift: u32, f: &mut impl FnMut(usize, T)) {
    match Arc::try_unwrap(branch).unwrap_or_else(|shared| (*shared).clone()) {
        Branch::Inner(c) => c.into_iter().enumerate().for_each(|(k, child)| {
            if let Some(b) = child { drain_branch(b, base + (k << shift), shift - BRANCH_BITS, f) }
        }),
        Branch::Bottom(c) => c.into_iter().enumerate().for_each(|(k, child)| {
            if let Some(l) = child { drain_leaf(l, base + (k << shift), f) }
        }),
    }
}
```

- `compact` verbraucht die Arena (`self` statt `&self`, siehe [Wann verbraucht wird](pseudocode.md#wann-verbraucht-wird)). Nur deshalb kann es Knoten auflösen, statt sie zu kopieren.
- `out` ist eine neue Arena und damit eine neue Familie. Weil nur eine Version in ihr anhängt, vergibt sie die IDs lückenlos ab 0.
- `drain_branch` und `drain_leaf` gehen den Baum der Reihe nach durch und geben jedes Objekt mit seiner alten ID an `put`. `Arc::try_unwrap` gelingt, wenn der Knoten nur dieser Arena gehört: Dann werden die Objekte herausgenommen und verschoben. Ist er geteilt, gibt es den `Arc` zurück, und die Objekte werden geklont.
- `map` hat einen Eintrag für jede alte ID bis zur letzten belegten: die neue ID oder leer. Weil die alten IDs aufsteigend kommen, verlängert `resize` die Liste nur und füllt die Lücken mit leer.

### Löschen leerer Knoten

Die beiden Funktionen, auf die `remove` aufsetzt:

```rust
/// Nimmt das Objekt i aus dem Blatt. Gibt es zurück und ob das Blatt danach leer ist.
fn take_leaf<T: Clone>(leaf: &mut Arc<Leaf<T>>, i: usize) -> (T, bool) {
    let l = Arc::make_mut(leaf);
    let item = l[i & LEAF_MASK].take().unwrap();
    (item, l.iter().all(Option::is_none))
}

/// Nimmt das Objekt i aus dem Teilbaum. Leere Kinder werden entfernt.
fn take_branch<T: Clone>(branch: &mut Arc<Branch<T>>, i: usize, shift: u32) -> (T, bool) {
    let k = (i >> shift) & BRANCH_MASK;
    match Arc::make_mut(branch) {
        Branch::Inner(c) => {
            let (item, child_empty) = take_branch(c[k].as_mut().unwrap(), i, shift - BRANCH_BITS);
            if child_empty {
                c[k] = None;
            }
            (item, c.iter().all(Option::is_none))
        }
        Branch::Bottom(c) => {
            let (item, child_empty) = take_leaf(c[k].as_mut().unwrap(), i);
            if child_empty {
                c[k] = None;
            }
            (item, c.iter().all(Option::is_none))
        }
    }
}
```

`remove` geht rekursiv zum Platz, kopiert dabei wie jede Änderung geteilte Knoten und nimmt das Objekt mit `take` heraus. Ist das Blatt geteilt, wird es vorher kopiert, die andere Version behält ihr Objekt. Auf dem Rückweg meldet jede Ebene, ob sie jetzt leer ist. Ein leeres Kind wird aus dem Elternknoten entfernt, und ist am Ende die Wurzel leer, hat die Version keinen Baum mehr. `shift` bleibt dabei, wie es ist. Die Prüfung auf leer kostet einen Blick auf 8 Plätze bzw. 32 Kinder pro Ebene.

## Offene Fragen

- Eigene Implementierung (oben, etwa 350 Zeilen) oder ein Crate wie `imbl` bzw. `rpds`. Die Crates können mehr (Einfügen in der Mitte, Aufteilen), was die Arena nicht braucht, haben feste Breiten und kennen keine IDs, die über Versionen hinweg eindeutig sind.
- In welchem Modul die Arena liegt. Topologie und Sketch brauchen sie, und der Sketch soll für sich allein kompilierbar sein (wie bei [Cache](cache.md#offene-fragen)).
- Blätter mit 4 statt 8 Plätzen: 27 % weniger Speicher pro Feature und schnelleres Schreiben, dafür 6 bis 10 % langsameres `get` und ein Viertel langsameres `iter` (siehe [Messungen](#realistische-world)).
- Ob die Breite der Blätter pro Objektart gewählt werden soll, z. B. so, dass ein Blatt etwa gleich viele Bytes hat (Loops 32 pro Blatt, Edges 8). Das bräuchte einen Typparameter für die Breite und sollte erst an echten Bodies gemessen werden.
- Ob `get_mut!` mit Transients beschleunigt werden muss. Das sollte an echten Operationen gemessen werden.
- Die Größen der Objekte und die Muster der Änderungen sind geschätzt. Die Konstanten sollten mit echten Bodies und Operationen nachgemessen werden.
