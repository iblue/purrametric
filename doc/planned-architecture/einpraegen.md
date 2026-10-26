# Einprägen

Name im Code: `Imprint`. Bausteine für Operationen, die die Ergebnisse von Schnitten in die Topologie eintragen: Punkte, die zusammenfallen, zu Gruppen zusammenfassen, Edges an den Vertices der Gruppen teilen und Ketten neuer Edges in ein Face einfügen. Der [Boolean](boolean.md) und der [Blend](blend.md) verwenden sie. Jede dieser Regeln steht deshalb einmal hier und nicht in beiden Operationen.

Das Modul liegt in der Schicht der [Operationen](schichtenmodell.md#operationen) und kennt die [Face-Algorithmen](face-algorithmen.md) und alles darunter. Eine Operation kennt es nicht: Es bekommt Punkte, Edges und Ketten als Daten und gibt Gruppen, Stücke von Edges und Faces zurück. Was die Daten bedeuten (Ereignisse eines Booleans, Ecken eines Sheets), weiß nur der Aufrufer.

| Baustein | Boolean | Blend |
|---|---|---|
| [Punkte gruppieren](#punkte-gruppieren) | [Phase 4](boolean.md#4-gruppieren) | [C3](blend.md#c3-gruppen) |
| [Edges teilen](#edges-teilen) | [Phase 5](boolean.md#5-einpragen), Schritt 2 | [C1](blend.md#c1-rand-anlegen) an den Ecken des Sheets, [C4](blend.md#c4-einpragen) an den Gruppen |
| [Ketten in ein Face einfügen](#ketten-in-ein-face-einfugen) | Phase 5, Schritt 5: die Faces beider Operanden | C4: die Träger; [C6](blend.md#c6-sheet-stucke-auswahlen): die Sheet-Stücke, die noch nicht angelegt sind |

Nicht hier liegen die Suche nach Kandidaten (der [`BoxTree`](numerik.md#raumlicher-index) der Numerik reicht dafür), die Schnitte selbst (Face-Algorithmen und [geometrische Algorithmen](geometrische-algorithmen.md)) und die Auswahl der Stücke. Die Auswahl folgt bei jeder Operation einer eigenen Regel: Der Boolean klassifiziert nach `op`, der Blend wählt kombinatorisch über die Lanes.

## Punkte gruppieren

Punkte, die innerhalb ihrer Toleranzen zusammenfallen, werden ein Vertex. Entschieden wird einmal für alle Punkte der Operation, unabhängig von der Reihenfolge ([Gruppen gemeinsam entscheiden](toleranzen.md#gruppen-gemeinsam-entscheiden)).

```
value class GroupMember
  Vec3 position
  f64 tol                       # Toleranz des Punkts, mindestens die lineare Auflösung
  VertexId? vertex              # Der vorhandene Vertex, der das Mitglied ist oder auf dem es liegt; leer bei einem neuen Punkt
  usize? owner                  # Zu welchem Body vertex gehört, als Nummer des Aufrufers (z. B. 0 für das Ziel, 1 für das Werkzeug).
                                # Leer: Der Vertex darf mit jedem anderen zusammenfallen.
end

class PointGroup
  usize members[]               # Indizes in members, aufsteigend
  Vec3 position
  f64 tol
  VertexId? vertex              # Der Vertex, der für die Gruppe bleibt, wenn ein Mitglied einen hat (siehe Lage)
end

enum GroupError
  ToleranceExceeded(Vec3 position, f64 needed)   # Die Gruppe bräuchte eine Toleranz über MAX_LOCAL_TOL
  BelowMinimumSize(VertexId a, VertexId b)       # Zwei Vertices mit demselben owner fallen in eine Gruppe
end

class PointGroups
  PointGroup groups[]
  usize group_of[]              # Die Gruppe jedes Mitglieds, gleicher Index wie members

  def new(GroupMember members[], (usize, usize) links[]) -> Result<PointGroups, GroupError>
    # Fasst die Mitglieder zu Gruppen zusammen, siehe Ablauf. links: Paare von Mitgliedern (Indizes in members), die schon als
    # derselbe Punkt feststehen, z. B. das Ende eines Schnittstücks und das Ereignis, auf dem es endet. Sie werden nicht gemessen.
    # Vorbedingung: Jeder Index in links ist kleiner als die Zahl der Mitglieder.
  end
end
```

Ablauf:

1. **Verbunden ohne Abstand:** Mitglieder mit demselben `vertex` und die Paare aus `links`. Das steht schon fest und wird nicht gemessen.
2. **Verbunden über den Abstand:** Zwei Mitglieder gehören zusammen, wenn ihr Abstand höchstens die Summe ihrer Toleranzen ist, ihre Toleranzkugeln sich also überschneiden. Die Paare kommen aus einem `BoxTree` über die Boxen der Mitglieder, jede um ihre Toleranz erweitert. So rechnen auch manche Kernel; andere nehmen das Maximum, das ist strenger. Die Summe passt zur Bedeutung der Toleranz im [Toleranzmodell](toleranzen.md#topologie-sagt-dass-toleranz-sagt-wie-genau): Der Point liegt irgendwo in seiner Kugel.
3. **Gruppen** sind die Zusammenhangskomponenten, durchnummeriert nach dem kleinsten Index ihrer Mitglieder. Die Reihenfolge der Mitglieder legt der Aufrufer fest; sie bestimmt nur die Nummerierung, kein Ergebnis.
4. **Lage:** Hat die Gruppe Mitglieder mit Vertex, bleibt der Vertex mit dem kleinsten `owner` (ein leerer zählt nach allen gesetzten), bei Gleichstand der mit der kleinsten ID, und sein Point ist die Lage. Ohne Vertex ist die Lage der Mittelwert der Mitglieder, in ihrer Reihenfolge summiert. Grund: Vorhandene Geometrie bleibt, wo sie ist, und der Boolean behält so die Geometrie seines Ziels (siehe [Grundsätze im Boolean](boolean.md#grundsatze)).
5. **Toleranz:** das Maximum über die Mitglieder von Abstand zur Lage plus Toleranz des Mitglieds, mindestens die lineare Auflösung.
6. **Scheitern:** Liegt die Toleranz über `MAX_LOCAL_TOL`: `ToleranceExceeded`. Enthält die Gruppe zwei verschiedene Vertices mit demselben `owner`: `BelowMinimumSize` mit den beiden kleinsten IDs. Der Body hat dann ein Detail unter der [Mindestgröße](toleranzen.md#mindestgrosse-fur-features).

Was mit den Gruppen geschieht, entscheidet der Aufrufer: welche er verwirft, weil nichts an ihnen endet, und wann er die Vertices einer Gruppe mit `merge_vertices!` vereinigt. Der Boolean tut das erst beim Zusammenbauen, weil er jeden Operanden für sich einprägt, der Blend sofort.

**Kosten:** Bei n Mitgliedern O(n log n) für den `BoxTree` und die Abfragen, die Zusammenhangskomponenten über Union-Find in O(n α(n)). Allokationen: der Baum, das Feld für Union-Find und die Gruppen, je eines pro Aufruf; die Schleife über die Paare allokiert nicht. Beim Schnitt zweier großer Bodies (etwa 10.000 Mitglieder, siehe [Leistung im Boolean](boolean.md#leistung)) etwa 3 ms.

## Edges teilen

Jede Edge, auf der Gruppen liegen, wird an deren Vertices geteilt. Die Topologie wertet dabei keine Geometrie aus: Parameter und Vertex kommen vom Aufrufer.

```
value class EdgeSplit
  EdgeId edge
  f64 t                         # Parameter der Stelle auf der Curve der Edge
  VertexId vertex               # Der Vertex der Gruppe an dieser Stelle
end

class EdgePieces
  EdgeId edge                   # Die Edge vor dem Teilen; sie behält ihre ID für das erste Stück
  EdgeId pieces[]               # Alle Stücke in Richtung der Curve, das erste ist edge

extension World
  def split_edges!(EdgeSplit splits[]) -> EdgePieces[]
    # Teilt jede Edge an allen ihren Stellen, siehe Ablauf. Rückgabe: je geteilte Edge ihre Stücke, nach der ID der Edge sortiert.
    # Vorbedingungen: Jede Stelle liegt im Bereich ihrer Edge (t0 < t < t1, bei einer Ring-Edge irgendwo im Bereich). Zwei Stellen
    # derselben Edge mit verschiedenen Vertices haben verschiedene t (Gleichheit wäre ein Fehler der Gruppierung des Aufrufers).
  end
end

extension FaceSpec
  def with_pieces(EdgePieces pieces[]) -> FaceSpec
    # Ersetzt jede Lane auf einer geteilten Edge durch je eine Lane auf jedem ihrer Stücke, mit derselben PCurve und direction,
    # bei Against in umgekehrter Reihenfolge der Stücke. Für Faces, die erst nach dem Teilen angelegt werden.
  end
end
```

Ablauf von `split_edges!`, für jede Edge mit Stellen:

1. Stellen, deren Vertex schon `start` oder `end` der Edge ist, fallen weg; die Edge endet dort bereits. Stellen mit demselben Vertex zählen einmal, mit dem kleinsten t.
2. Die übrigen nach t sortiert. Ist die Edge eine Ring-Edge, macht die erste Stelle sie mit `split_edge!` zu einer geschlossenen Edge mit diesem Vertex über [t, t + (t1 − t0)]; die übrigen Parameter werden in diesen Bereich verschoben (t + (t1 − t0), wenn t kleiner ist als der erste) und neu sortiert.
3. Von hinten nach vorn `split_edge!` an jeder Stelle. Von hinten, damit die Edge mit ihrer ID immer das Stück am Anfang bleibt und jede Stelle im Bereich der Edge liegt, die gerade geteilt wird.

`with_pieces` gibt es, weil ein `FaceSpec` auf Edges verweist, aber nicht in ihren Lanes steht: `split_edge!` kann es nicht nachführen. Für ein angelegtes Face führt `split_edge!` die Lanes selbst nach.

**Kosten:** O(s log s) für das Sortieren der s Stellen, dazu ein `split_edge!` pro Stelle mit etwa zehn Schreibvorgängen in der [Arena](arena.md) (etwa 5 µs). `with_pieces` ist O(Lanes des FaceSpec + Stücke) mit einer Allokation für die neuen Loops.

## Ketten in ein Face einfügen

Neue Edges, die durch ein Face laufen, werden Kette für Kette mit den drei Methoden aus [Faces teilen](topologie.md#faces-teilen) eingefügt. Hier stehen die Reihenfolge und die geometrischen Entscheidungen dazu, die die Topologie dem Aufrufer überlässt: an welcher Stelle eines Loops eine Kette ansetzt, welche Loops in welches Stück fallen und in welchem Stück eine Kette liegt.

```
value class ImprintEdge
  EdgeId edge                   # Angelegt, noch ohne Lane in diesem Face
  PCurve pcurve                 # Die Curve der Edge auf der Surface des Face, im Parameter der Curve
end

extension World
  def imprint_face!(FaceId face, ImprintEdge edges[]) -> FaceId[]
    # Fügt alle edges in das Face ein. Rückgabe: die Stücke, face zuerst, die übrigen in der Reihenfolge, in der sie entstehen.
    # Vorbedingungen: Die edges treffen einander und die Lanes des Face nur in Vertices (alle Kreuzungen hat der Aufrufer zu Vertices
    # gemacht), und sie liegen im Face. Ihre PCurves schließen an den Vertices stetig an die Lanes und aneinander an; bei
    # periodischen Surfaces hat der Aufrufer sie dafür um Vielfache der Periode verschoben (siehe Periodische Flächen in der Geometrie).
  end

  def imprint_spec(FaceSpec face, ImprintEdge edges[]) -> FaceSpec[]
    # Dasselbe für ein Face, das noch nicht angelegt ist: mit den Methoden von FaceSpec statt denen der World. Die World wird nur
    # gelesen (für die Edges, auf die die Lanes verweisen).
  end
end

trait ImprintTarget<P: FaceSource>
  # Das Ziel des Einfügens. Implementiert für ein angelegtes Face (P = FaceRef, mit den Methoden der World) und für FaceSpec
  # (P = FaceSpecRef, mit dessen Methoden). So gibt es den Ablauf unten einmal (Generics, kein dynamischer Aufruf).
  def piece_count -> usize
  def piece(usize i) -> P                                 # Lesend, für Klassifikation und Tangenten (siehe Face-Algorithmen)
  def join!(usize i, LanePos at_start, LanePos at_end, LaneSpec path[])
  def split!(usize i, LanePos at_start, LanePos at_end, LaneSpec path[], usize inner_to_new[]) -> usize   # Das neue Stück
  def cut_ring!(usize i, LoopSpec ring, usize loops_to_new[]) -> usize?                                  # Leer, wenn der Ring nicht trennt
end
```

[`FaceSource`](face-algorithmen.md#angelegte-und-geplante-faces) ist das Interface der Face-Algorithmen, das ein angelegtes Face und ein geplantes gleich behandelt. Die Entscheidungen unten verwenden deshalb für beide Ziele dieselben Methoden. Die Stücke sind nach ihrer Entstehung nummeriert, das ursprüngliche Face ist 0. Lanes werden über ihre Stelle im Stück angesprochen (`LanePos`, siehe [Topologie](topologie.md#geplante-faces)), weil ein FaceSpec keine LaneIds hat.

Ablauf:

1. **Ketten bilden.** Die edges bilden über ihre Vertices einen Graphen. Ein Vertex ist ein **Knoten**, wenn er auf einem Loop des Face liegt (Vertex einer seiner Lanes) oder wenn an ihm nicht genau zwei der edges enden. Eine **Kette** ist ein Weg aus edges zwischen zwei Knoten, der keinen Knoten in seinem Inneren hat, oder ein Kreis ohne Knoten; eine einzelne Ring-Edge ist eine geschlossene Kette. Die Ketten sind nach der kleinsten ID ihrer Edges nummeriert. Jede wird in der Richtung durchlaufen, in der ihre Edge mit der kleinsten ID in Richtung ihrer Curve läuft.
2. **Einfügen.** Solange Ketten übrig sind, wird eine eingefügt, und zwar die erste in der Nummerierung aus der ersten Zeile, die zutrifft:

   | Kette | Methode |
   |---|---|
   | beginnt und endet auf zwei verschiedenen Loops ihres Stücks | `join!`. Zuerst, damit ein Loch, das eine Kette unterbricht, mit dem Rand verbunden ist, bevor die Fortsetzung der Kette das Stück teilt. |
   | beginnt und endet auf demselben Loop | `split!` |
   | ist geschlossen und berührt keinen Loop | `cut_ring!`, unabhängig von ihrer Windungszahl |

   Endet keine übrige Kette auf einem Loop und ist keine geschlossen, liegt im Stück ein Netz aus Ketten, das keinen Loop berührt (Ketten, die sich im Inneren verzweigen). Dann wird zuerst ein Ring daraus eingefügt: Ab dem Anfang der ersten übrigen Kette wird an jedem Knoten die Kette genommen, die in (u, v) am stärksten nach links abbiegt (gemessen wie unten bei der Ansatzstelle), bis der Weg an seinen Anfang zurückkommt. Dieser Kreis kommt mit `cut_ring!` hinein, und die übrigen Ketten des Netzes beginnen danach auf einem Loop.
3. **Ansatzstelle** (`at_start`, `at_end`). Kommt der Vertex nur einmal im Loop vor, ist es die Lane, die dort beginnt. Kommt er mehrmals vor (nach `join!` oder wo mehrere Ketten in einem Vertex des Rands ansetzen), ist es die Stelle, an der die Tangente der Kette in (u, v) (`spec_uv_tangent`) im Winkel zwischen der beginnenden Lane und der umgekehrten endenden Lane liegt (`uv_tangent`), gegen den Uhrzeigersinn von der beginnenden aus, also auf der Seite des Face. Bei Gleichstand innerhalb der Winkelauflösung entscheidet die Krümmung der Kurven in (u, v).
4. **Welche Loops ins neue Stück fallen** (`inner_to_new`, `loops_to_new`): [`classify_against`](face-algorithmen.md#gegen-loops-die-es-noch-nicht-gibt) des Stücks mit dem Loop, den das neue Stück bekommen wird (bei `split!` die Kette in Richtung `path` und der Bogen von `at_end` bis vor `at_start`, bei `cut_ring!` der Ring allein), an der Mitte der ersten Lane jedes übrigen Loops. `Inside` heißt: Der Loop fällt ins neue Stück.
5. **In welchem Stück eine Kette liegt.** Nach jeder Teilung liegt jede übrige Kette ganz in einem der beiden Stücke, weil sich die Ketten eines Face nur in Vertices treffen. In welchem, entscheidet derselbe Test an der Mitte ihrer ersten Edge.

Danach sind alle edges eingefügt, und jede hat in diesem Face so viele Lanes, wie sie Seiten im Face hat: zwei, wenn beide Seiten zum Face gehören, auch wenn beide im selben Stück liegen (ein Schlitz nach `join!`).

**Scheitern** gibt es nicht. Lässt sich eine Kette nicht einfügen, weil sie einen Loop kreuzt, ohne dass dort ein Vertex liegt, oder weil der Test in Schritt 4 oder 5 `Boundary` liefert, hat der Aufrufer die Vorbedingung verletzt: ein Bug (siehe [Fehler](fehler.md#kernel-bugs)).

**Kosten:** Bei k Ketten und L Lanes des Face O(k · (k + Loops) · L) für die Tests in Schritt 4 und 5, jeder O(L) wie `classify`; meist sind es eine bis drei Ketten. Das Bilden der Ketten ist O(Edges). Allokationen: der Graph der Ketten einmal, dazu die neuen Loops und Lanes der Methoden der Topologie bzw. die neuen FaceSpecs.

## Verworfen

- **Die Bausteine im Boolean lassen und den Blend auf ihn verweisen** („wie Phase 5 des Booleans“). Das las sich so, als heftete der Blend sein Sheet mit dem Boolean an, obwohl er es direkt in den Body einnäht und mit dem Boolean nur diese Regeln teilt. Die Typen des Booleans passen dafür auch nicht: Seine `IntersectionTable` nennt Faces zweier angelegter Operanden, die Sheet-Stücke des Blends gibt es bis zum Schluss nicht als Faces.
- **Eine gemeinsame Tabelle der Schnitte für Boolean und Blend.** Die Operationen sammeln Verschiedenes (zwei Operanden gegeneinander, bzw. ein Body gegen Sheets und Sheets gegeneinander) und wählen nach verschiedenen Regeln aus. Gemeinsam ist nur, was auf Punkten, Edges und Ketten arbeitet, und das steht hier.
- **Die Reihenfolge des Einfügens dem Aufrufer überlassen.** Dann stünde sie in jeder Operation, und eine Operation, die ein Loch vor der Kette teilt, die es mit dem Rand verbindet, bekäme falsche Stücke.
