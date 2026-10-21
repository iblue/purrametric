# Arena

Eine Arena speichert alle Objekte einer Art, z. B. alle Faces eines Bodys, und vergibt für jedes eine ID (siehe [Speicherung und Verweise](topologie.md#speicherung-und-verweise)). Dieses Dokument beschreibt, wie sie intern aufgebaut ist und warum.

## Anforderungen

- **Operationen lassen ihre Eingaben unverändert** und geben einen neuen Body zurück (siehe [Zugriff](topologie.md#zugriff)). Jede Operation beginnt also mit einem Klon.
- **Der Kernel hält die Historie.** Für jedes Feature lebt eine Version des Bodys. Bei 300 Features und 20.000 Faces wären vollständige Kopien 6,4 GB.
- **Parallelität:** Versionen müssen ohne Sperren zwischen Threads geteilt werden können.
- **Automatisch freigeben:** Wird eine Version verworfen, muss alles, was nur sie benutzt hat, ohne Garbage Collector und ohne expliziten Aufruf freigegeben werden.
- **Lokalität:** Durchlaufen aller Objekte (Tessellierung, Bounding Boxes, Prüfungen) soll fast so schnell sein wie über ein Array.

## Entscheidung

Die Arena ist ein **persistenter Vektor**: ein Baum, dessen Blätter die Objekte am Stück enthalten und dessen Knoten über `Shared` geteilt werden. Eine neue Version teilt alle unveränderten Knoten mit der alten. Geändert wird durch **Path Copying**: Kopiert werden nur das betroffene Blatt und die Knoten auf dem Weg von der Wurzel dorthin. Dieselbe Datenstruktur steckt z. B. hinter den Vektoren von Clojure und den Crates `imbl` und `rpds` in Rust.

Blätter und innere Knoten haben verschiedene Breiten: **kleine Blätter** (8 Objekte), damit eine Änderung wenige unveränderte Objekte mitkopiert, und **breite innere Knoten** (32 Kinder), damit der Baum flach bleibt.

Nach außen ist die Arena ein Array mit IDs als Index. Wie sie intern aufgebaut ist, sieht niemand außer ihr selbst.

Geometrie, die über `Shared` geteilt wird (NURBS und prozedurale Typen, siehe [Unveränderlich und geteilt](geometrie.md#unveranderlich-und-geteilt)), liegt nicht in der Arena. Im Objekt steht nur ein Pointer. Wird ein Blatt kopiert, wird nur dieser Pointer kopiert und der Zähler der Geometrie erhöht.

## Konstanten

Definiert im Modul der Arena.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `ARENA_LEAF_BITS` | 3 | Bits der ID für den Platz im Blatt | Ergibt `ARENA_LEAF_WIDTH` = 8. Jede Änderung kopiert ein ganzes Blatt, kleinere Blätter heißen also weniger Speicher pro Version. Kleinere Blätter heißen aber auch mehr Knoten und damit mehr Cache Misses beim Lesen. Gemessen an einem realistischen Body (siehe [Messungen](#messungen)): 8 halbiert den Speicher pro Feature gegenüber 32, Lesen wird etwa 40 % langsamer. 4 spart nur noch 20 % mehr und ist beim Lesen noch langsamer. Hängt von der Größe der Objekte ab (geschätzt 32 bis 168 Byte, siehe [Größe der Objekte](#grosse-der-objekte)). |
| `ARENA_BRANCH_BITS` | 5 | Bits der ID pro Ebene innerer Knoten | Ergibt `ARENA_BRANCH_WIDTH` = 32. Breitere Knoten machen den Baum flacher, aber jede Änderung kopiert die Knoten auf dem Pfad. 64 war in allen Messungen gleich schnell oder langsamer und brauchte mehr Speicher. Hängt nicht von der Größe der Objekte ab, ein Kind ist immer 16 Byte. |
| `ARENA_LEAF_WIDTH` | 2^`ARENA_LEAF_BITS` = 8 | Plätze pro Blatt | folgt aus `ARENA_LEAF_BITS` |
| `ARENA_BRANCH_WIDTH` | 2^`ARENA_BRANCH_BITS` = 32 | Kinder pro innerem Knoten | folgt aus `ARENA_BRANCH_BITS` |
| `ARENA_LEAF_MASK`, `ARENA_BRANCH_MASK` | Breite − 1 | Masken, die aus einem Index den Platz im Blatt bzw. das Kind schneiden | folgt aus den Breiten |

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

- **Blatt (Leaf):** ein Array mit `ARENA_LEAF_WIDTH` Plätzen. Jeder Platz ist ein Objekt oder leer (gelöscht bzw. noch nicht vergeben).
- **Innerer Knoten (Branch):** ein Array mit `ARENA_BRANCH_WIDTH` Verweisen auf Kinder.

Jeder Knoten liegt in einem eigenen `Shared`, hat also einen eigenen Referenzzähler. Alle Blätter liegen auf derselben Tiefe. Die Höhe wächst nur, wenn der Baum voll ist:

| IDs | Höhe | Sprünge bis zum Objekt |
|---|---|---|
| bis 8 | 1 (Wurzel ist ein Blatt) | 1 |
| bis 256 | 2 | 2 |
| bis 8.192 | 3 | 3 |
| bis 262.144 | 4 | 4 |
| bis 8.388.608 | 5 | 5 |
| bis 2^32 | 7 | 7 |

Bei 20.000 Faces haben die Arenas der Faces, Edges und Lanes also 4 Ebenen.

### Vom Index zum Objekt

Der Index einer ID wird von unten in Gruppen zerlegt: die untersten `ARENA_LEAF_BITS` Bits für den Platz im Blatt, darüber je `ARENA_BRANCH_BITS` Bits für das Kind auf jeder Ebene:

```
Index 70.000 bei Höhe 4:
  70.000 = 01000 10001 01110 000  (binär)
              8    17    14   0
  Wurzel → Kind 8 → Kind 17 → Kind 14 = Blatt → Platz 0
```

`shift` ist die Anzahl Bits unterhalb der aktuellen Ebene. Am Blatt ist sie 0, eine Ebene darüber `ARENA_LEAF_BITS`, und mit jeder weiteren Ebene kommen `ARENA_BRANCH_BITS` dazu. In einem inneren Knoten ist das Kind `(index >> shift) & ARENA_BRANCH_MASK`, im Blatt ist der Platz `index & ARENA_LEAF_MASK`.

### Neue Version

Klonen kopiert nur den Verweis auf die Wurzel und zählt ihren Zähler hoch. Das kostet O(1), unabhängig von der Größe.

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

`insert!` gibt immer die nächste ID (`id_count`) und läuft wie eine Änderung zu ihrem Platz. Fehlt ein Knoten auf dem Weg, wird er leer angelegt. Ist der Baum voll (`id_count` = `ARENA_LEAF_WIDTH` · `ARENA_BRANCH_WIDTH`^(Höhe − 1)), entsteht eine neue Wurzel, deren erstes Kind die alte Wurzel ist. Die bestehenden Knoten werden dabei nicht angefasst.

### Löschen

`remove!` leert den Platz, wie eine Änderung. Die ID wird nie wiederverwendet. Leere Plätze und leere Blätter bleiben im Baum, bis `compact` aufgerufen wird.

### Freigeben

Wird eine Version verworfen, gibt der Compiler ihre Wurzel frei (in Rust über automatisch eingefügte `drop`-Aufrufe). Das zählt die Zähler der Kinder herunter. Knoten, die noch eine andere Version benutzt, bleiben. Alle anderen werden freigegeben, rekursiv bis zu den Objekten. Es gibt weder einen Garbage Collector noch einen expliziten Aufruf zum Aufräumen.

### Parallelität

Ein geteilter Knoten wird nie verändert, nur kopiert. Mehrere Threads können deshalb ohne Sperre aus derselben Version lesen oder jeweils eine eigene Version verändern. Nur die Referenzzähler sind atomar.

### compact

`compact` baut eine neue Arena ohne leere Plätze und gibt die Zuordnung alte ID → neue ID zurück. Weil sich dabei jede ID ändern kann, teilt das Ergebnis keinen Knoten mehr mit anderen Versionen. Objekte in Knoten, die keine andere Version teilt, werden verschoben statt kopiert. Für den Speicher ist `compact` nicht nötig. Es ist nur sinnvoll, wenn keine alten Versionen mehr gebraucht werden, z. B. beim Speichern oder Exportieren.

## Klasse

```
trait Id
  # Implementiert von allen ID-Klassen (FaceId, EdgeId, …, SketchPointId, …)
  def from_index(u32 index) -> Self
  def index -> u32
end

class Arena<I: Id, T>
  ArenaNode<T>? root   # Leer: Arena ohne Plätze
  u32 shift            # Bits unterhalb der Wurzel. 0: Die Wurzel ist ein Blatt.
  u32 id_count         # Anzahl vergebener IDs, auch gelöschter. Die nächste ID.
  u32 live             # Anzahl belegter Plätze

  def get(I id) -> &T
    # Das Objekt zu id. Fehler, wenn der Platz leer ist oder die ID nie vergeben wurde.
  end

  def try_get(I id) -> &T?
    # Wie get, aber leer statt Fehler
  end

  def iter -> (I, &T)[]
    # Alle belegten Plätze in aufsteigender Reihenfolge der ID, als Iterator ohne Kopie. Pro Blatt ein Weg durch den Baum.
  end

  def insert!(move T item) -> I
    # Hängt item an und gibt seine ID zurück. Kopiert Pfad und Blatt, falls geteilt.
  end

  def get_mut!(I id) -> &mut T
    # Schreibender Zugriff. Kopiert Pfad und Blatt, falls geteilt. Fehler, wenn der Platz leer ist.
  end

  def remove!(I id) -> T
    # Leert den Platz und gibt das Objekt zurück. Die ID wird nicht wiederverwendet. Fehler, wenn der Platz leer ist.
  end

  def move compact -> (Arena<I, T>, I?[])
    # Neue Arena ohne leere Plätze und die Zuordnung alte ID → neue ID (leer für gelöschte Objekte)
  end

  def same_version?(Arena<I, T> other) -> bool
    # Wahr, wenn beide denselben Baum teilen, also eine ein unveränderter Klon der anderen ist
  end
end

enum ArenaNode<T>
  Branch(Shared<ArenaNode<T>? children[ARENA_BRANCH_WIDTH]>)
  Leaf(Shared<T? slots[ARENA_LEAF_WIDTH]>)
end
```

In Sprachen ohne Generics gibt es eine Arena-Klasse pro ID-Typ (`VertexArena` mit `VertexId`, `EdgeArena` mit `EdgeId` usw.). `clone` ist O(1). Die Methoden mit `!` und `compact` verlangen, dass `T` geklont werden kann, weil ein geteiltes Blatt beim Schreiben kopiert wird.

## Größe der Objekte

Geschätzt aus den Klassen der [Topologie](topologie.md#klassen), so wie Rust sie anlegen würde: eine ID 4 Byte, ein Array beliebiger Länge 24 Byte (Pointer, Kapazität, Länge, der Inhalt liegt auf dem Heap), `Surface` und `Curve` je 96 Byte (größte analytische Variante: Frame aus 3 Vektoren und 2 Radien, plus Tag), `PCurve` etwa 56 Byte. NURBS und prozedurale Geometrie sind nur ein Pointer.

| Objekt | Größe | Anzahl pro Face |
|---|---|---|
| Face | ≈ 128 Byte | 1 |
| Loop | ≈ 32 Byte | ≈ 1,2 |
| Lane | ≈ 72 Byte | ≈ 5 |
| Edge | ≈ 168 Byte | ≈ 2,5 |
| Vertex | ≈ 64 Byte | ≈ 1,6 |

Die Anzahlen folgen aus der Euler-Formel für typische mechanische Teile: Jedes Face hat im Schnitt etwa 5 Edges, jede Edge 2 Lanes, und an den meisten Vertices treffen sich 3 Edges. Zusammen sind das etwa 1,06 KB pro Face. Typische Teile haben 100 bis 2.000 Faces, komplexe Guss- oder Formteile 10.000 bis 50.000.

## Messungen

Gemessen mit der Implementierung unten, Release-Build, auf 16 Kernen unter WSL2. Zeiten sind der schnellste von 3 bis 10 Läufen und schwanken um etwa 10 %. Speicher wurde mit einem Allokator gezählt, der alle belegten Bytes mitzählt, und ist exakt.

### Realistischer Body

Fünf Arenas mit den Größen und Mengen aus der Tabelle oben. Historie aus 300 Features: Jedes ändert 30 Faces und erzeugt 20 neue, die übrigen Objektarten im selben Verhältnis (z. B. 150 Lanes und 75 Edges), je zur Hälfte gehäuft (Bereiche von 64 IDs) und zufällig verteilt. „4 × `get`“ liest zufällig je eine Edge, Lane, Loop und Face.

| Blatt / Knoten | Faces | Basis | Speicher pro Feature | Zeit pro Feature | 4 × `get` |
|---|---|---|---|---|---|
| 4 / 32 | 20.000 | 22,9 MB | 277 KB | 281 µs | 85 ns |
| **8 / 32** | 2.000 | 2,2 MB | 303 KB | 246 µs | 23 ns |
| **8 / 32** | 20.000 | 21,9 MB | 348 KB | 315 µs | 76 ns |
| **8 / 32** | 200.000 | 219 MB | 419 KB | 450 µs | 205 ns |
| 16 / 32 | 20.000 | 21,5 MB | 490 KB | 410 µs | 68 ns |
| 32 / 32 | 20.000 | 21,2 MB | 758 KB | 575 µs | 54 ns |
| 8 / 64 | 20.000 | 21,9 MB | 416 KB | 374 µs | 69 ns |

Pro Feature sind bei 20.000 Faces nur etwa 52 KB wirklich neu oder geändert. Der Rest sind unveränderte Objekte in kopierten Blättern und kopierte innere Knoten. 300 Features kosten mit 8 / 32 also 104 MB statt 6,4 GB für vollständige Kopien.

### Einzelne Operationen

100.000 Objekte zu 64 Byte, verglichen mit einem einfachen Array (`Vec<Option<Face>>`):

| Was | Array | Arena 8 / 32 |
|---|---|---|
| Neue Version (`clone`) | 220 µs | 20 ns |
| Neue Version mit 50 zufällig geänderten Objekten | 219 µs | 15 µs |
| Zufälliges `get` | 3,3 ns | 10,5 ns |
| Alle durchlaufen mit `iter` | 70 µs | 94 µs |
| Alle durchlaufen mit `get(i)` für jedes i | – | 273 µs |
| `get_mut`, Version ungeteilt | 3,2 ns | 22,7 ns |
| Speicher einer Version ohne Teilen | 7,20 MB | 7,61 MB |
| 500 Versionen mit je 50 zufälligen Änderungen und 10 neuen Objekten | 3.607 MB (ausgerechnet) | 31,7 MB |
| Diese Historie freigeben | – | 8 ms, danach kein Byte mehr belegt |

Lesen aus mehreren Threads (je 5 Mio. `get`): 1 Thread 59 ms, 4 Threads 57 ms, 8 Threads 91 ms. Lesen berührt keine Referenzzähler und skaliert deshalb, bis die Speicherbandbreite begrenzt.

### Warum ein tieferer Baum nicht schneller ist

Jeder Sprung im Baum ist ein Ladevorgang, dessen Adresse erst feststeht, wenn der vorige fertig ist. Die CPU kann diese Ladevorgänge nicht parallel ausführen, und der Prefetcher kann sie nicht vorhersagen. Selbst wenn alles im L1-Cache liegt, kostet jede Ebene etwa 1 ns (gemessen mit nur 1.000 benachbarten Objekten: 9 Ebenen 11,2 ns, 3 Ebenen 3,5 ns). Ohne Cache dominieren die Cache Misses der unteren Ebenen. Deshalb sind die inneren Knoten breit und nur die Blätter klein.

### Tests

- Vergleich mit einem einfachen Modell über 200.000 zufällige Operationen auf bis zu 40 Versionen gleichzeitig (`insert!`, `remove!`, `get_mut!`, Klonen, Verwerfen, `compact`), nach jedem 1000. Schritt alle Versionen vollständig geprüft.
- Wachsen über die Grenzen der Ebenen hinweg (8, 256, 8.192).
- Unabhängigkeit der Versionen: Änderungen an einer sind in keiner anderen sichtbar.
- Keine Lecks: Ein Zähler aller lebenden Objekte steht nach dem Verwerfen aller Versionen auf 0, auch nach einer Historie mit 300 Versionen, von denen zufällige alte verworfen werden.
- Genau ein kopiertes Blatt (8 Objekte) bei der ersten Änderung nach einem Klon, keine Kopie bei der zweiten Änderung im selben Blatt, und nach dem Verwerfen der alten Version ist das alte Blatt freigegeben.
- `compact` verschiebt Objekte ungeteilter Blätter ohne Kopie und kopiert die geteilter.
- 8 Threads verändern je ihre eigene Version derselben Basis, die Basis bleibt unverändert.
- Fehler beim Zugriff auf gelöschte und unbekannte IDs, auch bei doppeltem `remove!`.
- 2 Mio. Einträge freigeben ohne Stack Overflow (die Rekursion ist nur so tief wie der Baum).

## Fallstricke

- **Zufälliger Zugriff ist etwa 3-mal langsamer als ein Array.** Wer alle Objekte braucht, nimmt `iter`, nicht `get(i)` in einer Schleife: `iter` geht den Weg nur einmal pro Blatt und ist damit fast so schnell wie ein Array.
- **`get_mut!` ist etwa 7-mal langsamer als ein Array**, auch wenn nichts kopiert wird. `Arc::make_mut` prüft auf jeder Ebene den Zähler mit einer atomaren Operation. Für Operationen, deren Laufzeit in der Geometrie steckt, ist das unerheblich. Falls es doch stört, gibt es die Technik der Transients, z. B. in Clojure: Knoten tragen eine Markierung ihres Besitzers, und eine Operation, die einen Knoten schon besitzt, braucht keinen Zähler zu prüfen.
- **Objekte mit eigenen Daten auf dem Heap** (z. B. eine Face mit `loops` als eigenem Array) machen die erste Änderung nach einem Klon teurer, weil beim Kopieren des Blatts jedes Objekt sein Array mitkopiert. Gemessen: 20 µs statt 15 µs für einen Klon mit 50 Änderungen. Kleine Blätter halten das gering. Ganz vermeiden lässt es sich mit flacher Speicherung der Listen (offene Frage in der [Topologie](topologie.md#offene-fragen-zu-den-klassen)).
- **`compact` zerstört das Teilen.** Wird es nach jeder Operation aufgerufen, ist jede Version wieder eine vollständige Kopie.
- **Kein Schreiben über geteilte Referenzen.** Eine Reference aus `get` ist nur gültig, solange die Arena nicht verändert wird. In Rust prüft das der Borrow Checker, in anderen Sprachen muss die Regel für [Handles](topologie.md#handles) eingehalten werden.
- **64-Bit-Plattform.** Die Kapazität wird als `usize` berechnet und läuft bei 2^32 IDs auf einer 32-Bit-Plattform über.

## Verworfene Alternativen

- **Vollständige Kopie pro Version:** 60-mal mehr Speicher für die Historie (gemessen oben).
- **Ein `Shared` pro Objekt** (Array von Pointern): Eine neue Version kopiert N Pointer und erhöht N atomare Zähler, und beim Durchlaufen liegt jedes Objekt an einer anderen Stelle im Speicher.
- **Flache Blöcke** (eine Ebene von `Shared`-Blöcken): Eine neue Version kopiert N / Blockgröße Verweise statt O(1).
- **Pool mit Indizes:** Alle Objekte aller Versionen liegen in einem gemeinsamen Pool, Versionen speichern nur Indizes. Die Einheit, die der Compiler freigeben kann, ist dann der ganze Pool, also braucht es eine eigene Speicherbereinigung (Mark-and-Sweep) über alle lebenden Versionen, und das Anhängen muss synchronisiert werden.
- **In place ändern mit Undo-Log:** Am sparsamsten, aber Operationen würden ihre Eingaben verändern, und parallele Versionen bräuchten Sperren.
- **Gleiche Breite für Blätter und Knoten:** Mit 32 doppelt so viel Speicher pro Feature, mit 8 ein tieferer Baum und langsameres Lesen.

## Rust-Implementierung

Vollständig, ohne Abhängigkeiten und ohne `unsafe`. Die Konstanten heißen hier ohne das Präfix `ARENA_`, weil sie im Modul der Arena liegen. `get_mut!` heißt `get_mut`, `same_version?` heißt `ptr_eq`, das Attribut `id_count` heißt `len`.

### Konstanten und IDs

```rust
//! Arena als persistenter Vektor: ein Array mit Versionen, deren unveränderte Teile geteilt werden.

use std::marker::PhantomData;
use std::sync::Arc;

/// Bits des Index für den Platz im Blatt.
pub const LEAF_BITS: u32 = 3;
/// Bits des Index pro Ebene innerer Knoten.
pub const BRANCH_BITS: u32 = 5;
/// Plätze pro Blatt: 2^LEAF_BITS = 8.
pub const LEAF_WIDTH: usize = 1 << LEAF_BITS;
/// Kinder pro innerem Knoten: 2^BRANCH_BITS = 32.
pub const BRANCH_WIDTH: usize = 1 << BRANCH_BITS;
/// Masken, die aus einem Index die Position innerhalb eines Knotens schneiden.
const LEAF_MASK: usize = LEAF_WIDTH - 1;
const BRANCH_MASK: usize = BRANCH_WIDTH - 1;

/// shift des Kindes eines inneren Knotens mit diesem shift. 0: Das Kind ist ein Blatt.
fn down(shift: u32) -> u32 {
    if shift == LEAF_BITS { 0 } else { shift - BRANCH_BITS }
}

/// Kapazität eines Baums, dessen Wurzel diesen shift hat.
fn capacity(shift: u32) -> usize {
    if shift == 0 { LEAF_WIDTH } else { BRANCH_WIDTH << shift }
}

/// Typ einer ID, z. B. FaceId. Intern ein u32.
pub trait Id: Copy {
    fn from_index(index: u32) -> Self;
    fn index(self) -> u32;
}
```

- `down` gibt den `shift` des Kindes: Unter einem Knoten mit `shift` = `LEAF_BITS` hängen Blätter (`shift` 0), sonst innere Knoten mit `BRANCH_BITS` weniger.
- `capacity` ist die Anzahl IDs, die ein Baum mit dieser Wurzel aufnehmen kann: 8 für ein Blatt als Wurzel, sonst `BRANCH_WIDTH << shift` (256, 8.192, 262.144, …).
- Jede ID-Klasse implementiert `Id`. Die Arena ist generisch über den ID-Typ, deshalb gibt `Arena<FaceId, Face>` nur `FaceId` heraus und nimmt nur `FaceId` an. Eine `EdgeId` an eine Arena der Faces zu geben ist ein Compile-Fehler.

### Knoten

```rust
/// Knoten des Baums. Beide Varianten sind nur ein Arc, das Klonen eines Knotens ist also ein Zähler + 1.
enum Node<T> {
    Branch(Arc<[Option<Node<T>>; BRANCH_WIDTH]>),
    Leaf(Arc<[Option<T>; LEAF_WIDTH]>),
}

impl<T> Clone for Node<T> {
    fn clone(&self) -> Self {
        match self {
            Node::Branch(b) => Node::Branch(Arc::clone(b)),
            Node::Leaf(l) => Node::Leaf(Arc::clone(l)),
        }
    }
}

fn empty<X, const W: usize>() -> [Option<X>; W] {
    std::array::from_fn(|_| None)
}
```

- `Arc<[…; N]>` ist **eine** Allokation: Zähler und alle Plätze liegen direkt hintereinander. Ein Blatt mit Edges zu 168 Byte ist so 8 · 168 Byte plus 16 Byte für die Zähler.
- Ein `Node` ist nur ein Pointer mit Tag, 16 Byte. Ein innerer Knoten hat damit 32 · 16 Byte.
- `Option<T>` braucht kein eigenes Tag, wenn `T` einen Wert hat, der nie vorkommt (z. B. den Null-Pointer eines Arrays). Bei den Objekten der Topologie ist das der Fall.
- `Clone` ist von Hand geschrieben, weil ein automatisch abgeleitetes `Clone` `T: Clone` verlangen würde, obwohl nur der `Arc` geklont wird.
- `empty` baut ein Array aus leeren Plätzen, auch für Typen, die selbst nicht `Copy` oder `Default` sind. Die Länge ergibt sich aus dem Typ, in den das Ergebnis geschrieben wird.

### Die Arena

```rust
pub struct Arena<I, T> {
    root: Option<Node<T>>,
    shift: u32, // Bits unterhalb der Wurzel. 0: Die Wurzel ist ein Blatt.
    len: u32,   // Anzahl vergebener IDs, auch gelöschter
    live: u32,  // Anzahl belegter Plätze
    _id: PhantomData<fn() -> I>,
}

impl<I, T> Clone for Arena<I, T> {
    /// O(1): Nur die Wurzel wird geteilt.
    fn clone(&self) -> Self {
        Arena { root: self.root.clone(), shift: self.shift, len: self.len, live: self.live, _id: PhantomData }
    }
}

impl<I: Id, T> Default for Arena<I, T> {
    fn default() -> Self {
        Self::new()
    }
}
```

- `PhantomData<fn() -> I>` bindet den ID-Typ an die Arena, ohne eine ID zu speichern. Die Form `fn() -> I` sorgt dafür, dass die Arena unabhängig von `I` zwischen Threads geteilt werden darf.
- Ob die Arena zwischen Threads geteilt werden darf, leitet Rust aus `Arc` und `T` ab: Ist `T` threadsicher, ist es die Arena auch. Dafür ist kein Code nötig.
- `clone` kopiert vier Felder und erhöht einen Zähler.

### Lesen

```rust
impl<I: Id, T> Arena<I, T> {
    pub fn new() -> Self {
        Arena { root: None, shift: 0, len: 0, live: 0, _id: PhantomData }
    }

    pub fn id_count(&self) -> u32 {
        self.len
    }

    pub fn live(&self) -> u32 {
        self.live
    }

    /// Das Objekt zu id. Fehler, wenn der Platz leer ist.
    pub fn get(&self, id: I) -> &T {
        self.try_get(id).expect("Zugriff auf eine gelöschte oder unbekannte ID")
    }

    pub fn try_get(&self, id: I) -> Option<&T> {
        let i = id.index() as usize;
        if i >= self.len as usize {
            return None;
        }
        let mut node = self.root.as_ref()?;
        let mut shift = self.shift;
        loop {
            match node {
                Node::Branch(b) => {
                    node = b[(i >> shift) & BRANCH_MASK].as_ref()?;
                    shift = down(shift);
                }
                Node::Leaf(l) => return l[i & LEAF_MASK].as_ref(),
            }
        }
    }
```

`try_get` geht von der Wurzel nach unten. In jedem inneren Knoten schneiden `>> shift` und `& BRANCH_MASK` die 5 Bits heraus, die das Kind bestimmen, und `down` gibt den `shift` der nächsten Ebene. Im Blatt ist `i & LEAF_MASK` der Platz. Lesen verändert keinen Zähler und braucht keine atomare Operation. Deshalb skaliert es über Threads.

```rust
    /// Alle belegten Plätze in aufsteigender Reihenfolge der ID.
    pub fn iter(&self) -> impl Iterator<Item = (I, &T)> + '_ {
        (0..self.len).step_by(LEAF_WIDTH).flat_map(move |start| {
            self.leaf(start).iter().enumerate().filter_map(move |(k, slot)| {
                slot.as_ref().map(|item| (I::from_index(start + k as u32), item))
            })
        })
    }

    /// Das Blatt, das den Index i enthält. i muss kleiner als len sein.
    fn leaf(&self, i: u32) -> &[Option<T>; LEAF_WIDTH] {
        let i = i as usize;
        let mut node = self.root.as_ref().expect("leere Arena");
        let mut shift = self.shift;
        loop {
            match node {
                Node::Branch(b) => {
                    node = b[(i >> shift) & BRANCH_MASK].as_ref().expect("Pfad fehlt");
                    shift = down(shift);
                }
                Node::Leaf(l) => return l,
            }
        }
    }
```

`iter` geht in Schritten von 8 durch die IDs, holt pro Schritt einmal das Blatt und läuft dann über dessen Plätze am Stück. Leere Plätze werden übersprungen.

```rust
    /// true, wenn beide Arenas denselben Baum teilen (gleiche Version oder unveränderter Klon).
    pub fn ptr_eq(&self, other: &Self) -> bool {
        match (&self.root, &other.root) {
            (None, None) => true,
            (Some(Node::Branch(a)), Some(Node::Branch(b))) => Arc::ptr_eq(a, b),
            (Some(Node::Leaf(a)), Some(Node::Leaf(b))) => Arc::ptr_eq(a, b),
            _ => false,
        }
    }
}
```

Vergleicht nur die Wurzeln. Dieselbe Idee eine Ebene tiefer angewandt ergäbe einen schnellen Vergleich zweier Versionen: Gleiche Teilbäume werden übersprungen, verglichen werden nur die Blätter, die sich unterscheiden.

### Schreiben

```rust
impl<I: Id, T: Clone> Arena<I, T> {
    /// Hängt item hinten an und gibt seine ID zurück.
    pub fn insert(&mut self, item: T) -> I {
        let i = self.len;
        assert!(i < u32::MAX, "Arena voll");
        match &self.root {
            None => self.root = Some(Node::Leaf(Arc::new(empty()))),
            Some(_) if i as usize == capacity(self.shift) => {
                // Baum ist voll: neue Wurzel, die alte wird ihr erstes Kind
                let mut top = empty();
                top[0] = self.root.take();
                self.root = Some(Node::Branch(Arc::new(top)));
                self.shift = if self.shift == 0 { LEAF_BITS } else { self.shift + BRANCH_BITS };
            }
            Some(_) => {}
        }
        self.len += 1;
        self.live += 1;

        let idx = i as usize;
        let mut node = self.root.as_mut().unwrap();
        let mut shift = self.shift;
        loop {
            match node {
                Node::Branch(b) => {
                    let child = &mut Arc::make_mut(b)[(idx >> shift) & BRANCH_MASK];
                    shift = down(shift);
                    node = child.get_or_insert_with(|| {
                        if shift == 0 { Node::Leaf(Arc::new(empty())) } else { Node::Branch(Arc::new(empty())) }
                    });
                }
                Node::Leaf(l) => {
                    Arc::make_mut(l)[idx & LEAF_MASK] = Some(item);
                    return I::from_index(i);
                }
            }
        }
    }
```

- **Leere Arena:** Die erste ID bekommt ein Blatt als Wurzel.
- **Baum voll:** Ist die Kapazität erreicht, wird eine neue Wurzel darübergesetzt, und `shift` wächst um `LEAF_BITS` (über einem Blatt) bzw. `BRANCH_BITS`. Die alte Wurzel wird dabei verschoben, nicht kopiert, und bleibt mit anderen Versionen geteilt.
- **Abstieg:** `Arc::make_mut` gibt einen schreibbaren Zugriff auf den Knoten. Ist der Zähler 1, ist das der Knoten selbst. Sonst wird der Knoten kopiert, der `Arc` im Elternknoten auf die Kopie umgebogen und die Kopie zurückgegeben. Das ist das ganze Path Copying.
- **Fehlender Knoten:** Hinter dem bisher letzten Objekt kann ein Kind noch fehlen. `get_or_insert_with` legt es leer an, als Blatt, wenn der `shift` des Kindes 0 ist, sonst als inneren Knoten.

```rust
    /// Schreibender Zugriff. Kopiert Blatt und Pfad, falls sie mit einer anderen Version geteilt sind.
    pub fn get_mut(&mut self, id: I) -> &mut T {
        self.slot_mut(id.index()).as_mut().expect("Zugriff auf eine gelöschte oder unbekannte ID")
    }

    /// Leert den Platz von id und gibt das Objekt zurück. Die ID wird nicht wiederverwendet.
    pub fn remove(&mut self, id: I) -> T {
        let item = self.slot_mut(id.index()).take().expect("Zugriff auf eine gelöschte oder unbekannte ID");
        self.live -= 1;
        item
    }

    fn slot_mut(&mut self, i: u32) -> &mut Option<T> {
        assert!(i < self.len, "Zugriff auf eine unbekannte ID");
        let i = i as usize;
        let mut node = self.root.as_mut().unwrap();
        let mut shift = self.shift;
        loop {
            match node {
                Node::Branch(b) => {
                    node = Arc::make_mut(b)[(i >> shift) & BRANCH_MASK].as_mut().unwrap();
                    shift = down(shift);
                }
                Node::Leaf(l) => return &mut Arc::make_mut(l)[i & LEAF_MASK],
            }
        }
    }
```

`slot_mut` ist der Abstieg aus `insert` ohne das Anlegen fehlender Knoten: Für jede vergebene ID existiert der Weg. `get_mut` und `remove` setzen darauf auf. `remove` nimmt das Objekt mit `take` heraus. Ist das Blatt geteilt, wird es vorher kopiert, die andere Version behält ihr Objekt.

Der Borrow Checker garantiert, dass die zurückgegebene `&mut T` die einzige Reference in die Arena ist, solange sie lebt. Ein `get` dazwischen ist ein Compile-Fehler.

### compact

```rust
    /// Entfernt die leeren Plätze. Gibt die neue Arena und die Zuordnung alte ID → neue ID zurück.
    /// Objekte in Blättern, die keine andere Version teilt, werden verschoben statt kopiert.
    pub fn compact(self) -> (Arena<I, T>, Vec<Option<I>>) {
        let mut out = Arena::new();
        let mut map = Vec::with_capacity(self.len as usize);
        if let Some(root) = self.root {
            drain(root, &mut |slot| map.push(slot.map(|item| out.insert(item))));
        }
        map.truncate(self.len as usize);
        (out, map)
    }
}

/// Gibt alle Plätze unter node der Reihe nach an f. Ungeteilte Knoten werden aufgelöst, geteilte kopiert.
fn drain<T: Clone>(node: Node<T>, f: &mut impl FnMut(Option<T>)) {
    match node {
        Node::Branch(b) => {
            let children = Arc::try_unwrap(b).unwrap_or_else(|shared| (*shared).clone());
            children.into_iter().flatten().for_each(|child| drain(child, f));
        }
        Node::Leaf(l) => match Arc::try_unwrap(l) {
            Ok(slots) => slots.into_iter().for_each(f),
            Err(shared) => shared.iter().for_each(|slot| f(slot.clone())),
        },
    }
}
```

- `compact` verbraucht die Arena (`self` statt `&self`, siehe [Wann verbraucht wird](pseudocode.md#wann-verbraucht-wird)). Nur deshalb kann es Knoten auflösen, statt sie zu kopieren.
- `drain` geht den Baum der Reihe nach durch. `Arc::try_unwrap` gelingt, wenn der Knoten nur dieser Arena gehört: Dann werden die Objekte herausgenommen und verschoben. Ist er geteilt, gibt es den `Arc` zurück, und die Objekte werden geklont.
- Für jeden Platz wird ein Eintrag in `map` geschrieben: die neue ID oder leer. Das letzte Blatt kann Plätze hinter der letzten vergebenen ID haben, deshalb wird `map` auf `len` gekürzt.

## Offene Fragen

- Eigene Implementierung (oben, etwa 240 Zeilen) oder ein Crate wie `imbl` bzw. `rpds`. Die Crates können mehr (Einfügen in der Mitte, Aufteilen), was die Arena nicht braucht, und haben feste Breiten.
- In welchem Modul die Arena liegt. Topologie und Sketch brauchen sie, und der Sketch soll für sich allein kompilierbar sein (wie bei [Cache](cache.md#offene-fragen)).
- Ob die Breite der Blätter pro Objektart gewählt werden soll, z. B. so, dass ein Blatt etwa gleich viele Bytes hat (Loops 32 pro Blatt, Edges 8). Das bräuchte einen Typparameter für die Breite und sollte erst an echten Bodies gemessen werden.
- Ob `get_mut!` mit Transients beschleunigt werden muss. Das sollte an echten Operationen gemessen werden.
- Die Größen der Objekte und die Muster der Änderungen sind geschätzt. Die Konstanten sollten mit echten Bodies und Operationen nachgemessen werden.
