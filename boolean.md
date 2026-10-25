# Boolean

Vereinigung, Differenz und Schnitt von Bodies. Der Boolean ist die Operation, auf der die meisten Features aufbauen ([Extrude](features.md#ergebnisarten) mit `Add`, `Remove` und `Intersect`, das [Boolean-Feature](features.md#boolean), später Split Body und Trim mit Sheets), und das numerisch anspruchsvollste Stück des Kernels. Dieses Dokument beschreibt die Phasen, ihre Daten und Entscheidungen, die Methoden der Topologie, die er braucht, Namen, Fehler und Leistung. Was er von den Schichten darunter braucht, steht in [Bedarf an die Schichten darunter](#bedarf-an-die-schichten-darunter).

```
enum BoolOp
  Unite       # Ziel ∪ Werkzeuge
  Subtract    # Ziel ∖ Werkzeuge
  Intersect   # Ziel ∩ Werkzeuge
end

class BooleanResult
  BodyId bodies[]              # Die Bodies, die übrig bleiben
  bool overlaps[]              # Je Werkzeug, gleicher Index wie tools: ob es mit den Bodies, gegen die es verarbeitet wurde,
                               # Volumen teilt (siehe Klassifizieren)
end

extension World
  def boolean!(BodyId target, BodyId tools[], BoolOp op) -> Result<BooleanResult, BooleanError>
    # Operanden sind Solids in derselben World. Ergebnis sind die Bodies, die übrig bleiben: einer, mehrere (ein Subtract kann ein
    # Teil in Stücke schneiden, ein Unite kann Bodies liefern, die sich nur berühren) oder keiner (alles weggeschnitten). Das Ziel
    # behält seine ID und seinen Namen, wenn ein Stück übrig bleibt; weitere Stücke heißen nach dem ersten Operanden, dessen Faces
    # sie enthalten (siehe Zusammenbauen). Die Werkzeuge werden verbraucht. Die Werkzeuge werden nacheinander in der Reihenfolge
    # von tools verarbeitet (siehe Mehrere Werkzeuge). Phasen siehe unten.
  end
end
```

`overlaps` sagt dem Feature, ob ein Werkzeug gewirkt hat, ohne dass es eine eigene geometrische Frage stellt: Ein Werkzeug, das ein Teil nur von außen berührt, entfernt bei `Subtract` nichts, und das Feature meldet das als Fehler (siehe [Ohne Wirkung ist ein Fehler](features.md#gemeinsame-regeln)). Bei `Unite` reicht es dafür nicht: Ein Werkzeug, das auf einem Face aufsitzt, teilt kein Volumen und wird trotzdem vereinigt; dort erkennt das Feature die Wirkung an den Namen der Bodies.

Operanden sind zunächst Solids. Sheets als Werkzeug (Trim, Split Body, End Condition „Up to Face“) folgen auf demselben Gerüst; die Phasen ändern sich dafür nicht, nur die Auswahl in Phase 7. Der erste Verwender mit einem Sheet als Werkzeug ist der [Blend](blend.md#c-anheften), der seine Blend-Flächen mit den Phasen 1 bis 8 und einer eigenen, kombinatorischen Auswahl anheftet.

## Grundsätze

Das Gerüst ist das klassische. Weil beide Operanden in derselben [World](topologie.md#world) liegen, wird nichts kopiert: Faces des Werkzeugs wandern durch Umhängen ins Ergebnis. Vier Entscheidungen prägen die Phasen:

- **Niedrige Dimensionen zuerst.** Verglichen wird in der Reihenfolge Vertex–Vertex, Vertex–Edge, Edge–Edge, Vertex–Face, Edge–Face, zuletzt Face–Face. Eine Edge liegt an zwei Faces; wird sie einmal gegen das Face des anderen Operanden geschnitten und übernehmen beide Faces dieses Ergebnis, können sich die beiden Schnittkurven an der Edge nicht widersprechen. Würde jedes Face-Paar seine Schnittkurve selbst an den eigenen Loops beschneiden, wäre derselbe Punkt zweimal unabhängig gerechnet ([Jede Frage nur einmal stellen](toleranzen.md#jede-frage-nur-einmal-stellen)).
- **Erst sammeln, dann einmal entscheiden.** Alle geometrischen Antworten landen in der Tabelle der Operation; entschieden wird danach einmal für alle ([Gruppen gemeinsam entscheiden](toleranzen.md#gruppen-gemeinsam-entscheiden)). Kernel teilen dagegen nach jeder Stufe und vergleichen die Stücke neu, weil kürzere Stücke jetzt zusammenfallen können. Das ist hier nicht nötig: Jede Edge wird als Ganzes mit allen ihren Schnittpunkten und aufliegenden Abschnitten geschnitten, das Teilen stellt keine neue geometrische Frage.
- **Scheitern statt Kompression.** Hat ein Operand ein Detail unter der Toleranz (zwei seiner Vertices fallen zusammen), schlägt der Boolean fehl. Kernel verändern dann den Operanden: Sie vereinigen die Vertices, entfernen dünne Faces und Edges, die in einer Vertex-Kugel liegen. Ein solches Detail verletzt die [Mindestgröße](toleranzen.md#mindestgrosse-fur-features), und das ist ein Fehler des Modells.
- **Vorhandene Geometrie bleibt, wo sie ist.** Fällt ein neuer Punkt mit einem vorhandenen Vertex zusammen, behält der Vertex seinen Point, und seine Toleranz wächst. Kernel verschieben zwei zusammenfallende Vertices in den Mittelpunkt ihrer Hülle; das ergibt eine kleinere Toleranz, verändert aber Objekte, die die Operation nicht schneidet.

## Phasen

| Phase | Was | Schicht | Parallel |
|---|---|---|---|
| 1 Vorsortieren | Kandidatenpaare von Vertices, Edges und Faces über Bounding Boxes und einen räumlichen Index | Auswertung | lesend |
| 2 Ereignisse | Vertex–Vertex bis Edge–Face: Punkte und aufliegende Abschnitte | Face-Algorithmen | lesend, Ergebnisse in fester Reihenfolge |
| 3 Schnittkurven | Face–Face, Stücke enden auf Ereignissen; aufliegende Faces | Face-Algorithmen | lesend, Ergebnisse in fester Reihenfolge |
| 4 Gruppieren | alle Punkte einmal zu Gruppen, Lage und Toleranz jeder Gruppe | Operation | sequentiell |
| 5 Einprägen | jeder Operand für sich: Vertices, Edges teilen, Schnitt-Edges anlegen, Faces teilen | Topologie-Methoden | ein Schreiber pro Operand |
| 6 Klassifizieren | jedes Gebiet innen, außen oder aufliegend, lokal an den Schnitt-Edges | Face-Algorithmen, Operation | lesend, dann Weitergabe |
| 7 Zusammenbauen | Stücke nach `op` auswählen, die Operanden entlang der Schnitt-Edges zusammenfügen, Shells und Bodies | Topologie-Methoden | sequentiell |
| 8 Prüfen | `check_topology` | Topologie | |

Alle Ergebnisse der Phasen 1 bis 4 stehen in einer Tabelle der Operation:

```
class IntersectionTable
  # Alle geometrischen Antworten dieser Operation, jede Frage genau einmal: die Antwort auf "Jede Frage nur einmal stellen"
  # (Toleranzmodell). Parallele Phasen schreiben pro Paar in einen eigenen Platz; die Plätze werden in der Reihenfolge der
  # Paare aneinandergehängt, so hängen alle Indizes nicht von Threads ab.
  CandidatePair pairs[]             # Phase 1, nach Art (in der Reihenfolge der Dimensionen) und dann nach IDs sortiert
  BoolEvent events[]                # Phase 2 und 3: alle Punkte
  CoincidentSection sections[]      # Phase 2: aufliegende Stücke von Edges
  CutPiece pieces[]                 # Phase 3: Stücke von Schnittkurven, die in beiden Faces liegen
  CoincidentFaces coincident[]      # Phase 3: aufliegende Face-Paare
  Group groups[]                    # Phase 4
  usize group_of_event[]            # Phase 4: die Gruppe jedes Ereignisses, gleicher Index wie events
end
```

### 1 Vorsortieren

```
enum CandidatePair
  # Je ein Objekt beider Operanden, deren Boxen sich überlappen, erweitert um die Summe ihrer Toleranzen
  VertexVertex(VertexId target, VertexId tool)
  VertexEdge(VertexId vertex, EdgeId edge)      # Vertex des einen, Edge des anderen Operanden, in beiden Richtungen
  EdgeEdge(EdgeId target, EdgeId tool)
  VertexFace(VertexId vertex, FaceId face)      # ebenso in beiden Richtungen
  EdgeFace(EdgeId edge, FaceId face)            # ebenso
  FaceFace(FaceId target, FaceId tool)
end
```

Für jeden Vertex, jede Edge und jedes Face beider Operanden die Box aus der [Auswertung](auswertung.md#bounding-boxes), parallel pro Objekt gerechnet. Die Boxen des kleineren Operanden kommen in einen räumlichen Index ([`BoxTree`](numerik.md#raumlicher-index) der Numerik), die des größeren werden dagegen angefragt. Kandidat ist jedes Paar, dessen Boxen, jede um die Toleranz ihres Objekts erweitert, sich überlappen; ein Face zählt mit der linearen Auflösung. O(n log n) statt n². Die Paare werden nach Art und dann nach IDs sortiert, damit die Phasen 2 und 3 deterministisch parallel laufen können.

**Entscheidung:** Die Boxen werden bei jedem Boolean neu gerechnet, ohne Cache. Das ist O(n) im größeren Operanden, kostet aber bei 20.000 Faces etwa 1 ms (siehe [Leistung](#leistung)). Ein Cache bräuchte einen Platz für abgeleitete Daten pro Face, und der ist offen ([Schichtenmodell](schichtenmodell.md#offene-fragen)).

### 2 Ereignisse

```
enum Carrier
  # Wo ein Punkt auf einem Operanden liegt
  OnVertex(VertexId vertex)
  OnEdge(EdgeId edge, f64 t)        # Im Inneren der Edge, t in ihrem Parameter
  OnFace(FaceId face, Vec2 uv)      # Im Inneren des Face
end

class BoolEvent
  # Ein Punkt, an dem sich die Operanden treffen, mit seiner Lage auf beiden
  Vec3 position
  f64 tol                           # Größte Toleranz der Träger, mindestens die lineare Auflösung
  Carrier on_target
  Carrier on_tool
  usize pair                        # Das Paar, das den Punkt geliefert hat (für Fehler und Trace)
end

class CoincidentSection
  # Ein Stück einer Edge, das auf einer Edge oder einem Face des anderen Operanden liegt
  EdgeId edge                       # Bei OnEdge immer die Edge des Ziels
  f64 t0
  f64 t1
  SectionPartner partner
  usize start                       # Ereignis am Anfang, Index in events
  usize end                         # Ereignis am Ende
  f64 deviation                     # Größter Abstand im Abschnitt, siehe Aufliegende Gebiete
end

enum SectionPartner
  OnEdge(EdgeId edge, bool same_direction, PCurve pcurves[])
    # Die Edge des Werkzeugs. pcurves: die Curve von CoincidentSection.edge auf den Surfaces der Faces von edge, in der
    # Reihenfolge seiner Lanes, im Parameter der Curve. Sie kommen aus den Abschnitten von Edge gegen Face mit along (siehe
    # unten). Phase 7 braucht sie, um die Lanes des Werkzeugs umzuhängen.
  OnFace(FaceId face, PCurve pcurve)
    # Die Curve von CoincidentSection.edge auf der Surface von face, im Parameter der Curve
end
```

Jedes Paar aus Phase 1 bis auf `FaceFace` wird genau einmal beantwortet, parallel, jedes Ergebnis in seinem Platz (siehe [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit)). Die Fragen sind die der [Face-Algorithmen](face-algorithmen.md#vertices-und-edges-gegen-den-anderen-operanden), alle mit der Summe der Toleranzen ([Wann zwei Objekte zusammenfallen](toleranzen.md#wann-zwei-objekte-zusammenfallen)):

| Paar | Frage | Ergebnis |
|---|---|---|
| `VertexVertex` | Abstand der Points ≤ Summe der Toleranzen | Ereignis (`OnVertex`, `OnVertex`) |
| `VertexEdge` | `VertexRef.on_edge` | Ereignis (`OnVertex`, `OnEdge`) |
| `EdgeEdge` | `EdgeRef.intersect_edge` | Ereignisse (`OnEdge`, `OnEdge`) an Kreuzungen; Abschnitte (`OnEdge`), wo die Curves aufeinanderliegen |
| `VertexFace` | `VertexRef.on_face` | Ereignis (`OnVertex`, `OnFace`) |
| `EdgeFace` | `EdgeRef.intersect_face` | Ereignisse (`OnEdge`, `OnFace`) an Durchstoß- und Berührpunkten; Abschnitte (`OnFace`) im Inneren des Face; Abschnitte mit `along` liefern die PCurves eines Abschnitts `OnEdge` derselben Edge |

**Jede Stelle hat genau eine Quelle.** Die Face-Algorithmen liefern nur, was im Inneren beider Objekte liegt: ein Punkt von Edge gegen Face nicht auf dem Rand des Face und nicht an einem Ende der Edge. Dieselbe Stelle liefert das Paar der niedrigeren Dimension, hier Edge gegen Edge bzw. Vertex gegen Face. Die niedrigere Frage verwendet die Summe der Toleranzen, also mindestens die Toleranz, mit der die höhere den Rand erkannt hat; was die höhere verwirft, findet die niedrigere. Ein Abschnitt von Edge gegen Face entlang einer Lane (`along`) ist dieselbe Stelle wie ein Abschnitt von Edge gegen Edge; er wird kein eigener Abschnitt, sondern liefert dessen PCurve auf diesem Face, damit Curve × Surface nicht zweimal gefragt wird.

Ausnahme sind die **Enden der Abschnitte**: Sie sind immer Ereignisse, auch an einem Vertex. Liegt ein Ende an einem Vertex, trägt das Ereignis ihn als `OnVertex`, und Phase 4 legt es kombinatorisch mit den Ereignissen dieses Vertex zusammen.

**Aufliegende Abschnitte kommen nur aus Edge–Edge und Edge–Face.** Damit sind auch die Ränder aufliegender Faces bekannt, bevor Phase 3 beginnt (siehe [Aufliegende Gebiete](#aufliegende-gebiete)).

### 3 Schnittkurven

```
class CutPiece
  # Ein Stück einer Schnittkurve, das in beiden Faces liegt
  FaceId target_face
  FaceId tool_face
  Curve curve
  PCurve pcurve_target              # Auf der Surface von target_face, im Parameter von curve
  PCurve pcurve_tool
  f64 t0
  f64 t1
  PieceEnds ends
  Contact contact                   # Transversal oder Tangential, aus dem Ast
  f64 deviation                     # Größte Abweichung der drei Darstellungen, aus dem Verfolgen
end

enum PieceEnds
  Closed                            # Geschlossene Schnittkurve im Inneren beider Faces
  Open(usize start, usize end)      # Index in events
end

class CoincidentFaces
  # Ein Face des Ziels und eines des Werkzeugs, die in einem Gebiet aufeinanderliegen
  FaceId target_face
  FaceId tool_face
  usize sections[]                  # Die Abschnitte, die das Gebiet beranden, Index in sections
  Orientation orientation           # Same oder Opposite, siehe Aufliegende Gebiete
end
```

Für jedes Paar `FaceFace`, parallel:

1. **Aufliegend?** Bilden die Abschnitte aus Phase 2 auf diesem Paar einen geschlossenen Ring, fragt der Boolean [`FaceRef.coincidence`](face-algorithmen.md#schnitt-zweier-faces) (siehe [Aufliegende Gebiete](#aufliegende-gebiete)). Liegen die Faces aufeinander: ein Eintrag in `coincident`, nichts wird verfolgt, weiter mit dem nächsten Paar.
2. **Schneiden:** [`FaceRef.intersect`](face-algorithmen.md#schnitt-zweier-faces) mit den Positionen der Ereignisse, deren Träger auf beiden Faces oder ihren Edges liegen, als `through` und den Abschnitten auf diesem Paar als `known`. Bekannte Äste werden übernommen, nicht verfolgt; gesucht werden nur weitere. Grund: Eine Schnittkurve entlang einer Edge, die auf der anderen Fläche liegt, ist oft fast tangential, und fast tangentiale Schnitte sind instabil. Kernel rechnen solche Kurven deshalb ebenfalls nicht nach.
3. **Übernehmen:** Jedes `FacePiece` wird ein `CutPiece`. Seine Enden sind Punkte mit `hint`, also Ereignisse aus Phase 2, oder neue Punkte. Niemand sucht die Ereignisse danach auf den Ästen: Ein Stück endet auf einem Ereignis-Index, nicht auf einer Koordinate, und die Schnittkurven zweier Faces, die eine Edge teilen, enden auf demselben Ereignis aus Edge gegen Face.
4. **Neue Punkte** gibt es nur im Inneren beider Faces: Enden von Ästen (`Junction`) und Berührpunkte (`Touching`). Sie werden Ereignisse mit `OnFace` auf beiden Seiten.
5. **Scheitern:** Liefert `FaceRef.intersect` einen Fehler, z. B. weil ein Stück auf einer Edge liegt, die Phase 2 nicht als aufliegend erkannt hat, scheitert der Boolean mit `IntersectionFailed` für das Paar, statt still eine doppelte Kante anzulegen.

**Was eingeprägt wird.** Stücke mit `Tangential` und Berührpunkte werden nur eingeprägt, wenn ein Stück mit `Transversal` an ihnen endet. Eine bloße Berührung erzeugt keine Topologie, sonst entstünden Splitter. Ob die Berührung im Ergebnis zulässig ist, entscheidet Phase 7.

### 4 Gruppieren

```
enum GroupMember
  Event(usize event)                # Index in events
  Vertex(VertexId vertex)           # Ein vorhandener Vertex eines Operanden
end

class Group
  GroupMember members[]
  Vec3 position
  f64 tol
  VertexId? target_vertex           # Der Vertex des Ziels in der Gruppe, falls einer
  VertexId? tool_vertex             # Ebenso des Werkzeugs
end
```

Mitglieder sind alle Ereignisse und die vorhandenen Vertices beider Operanden, deren Box die um ihre Toleranz erweiterte Box eines Ereignisses trifft (aus dem Index von Phase 1). Ein vorhandener Vertex, der kein Ereignis trägt, kann trotzdem nah an einem liegen, z. B. das Ende einer Edge, die das andere Face knapp neben ihrem Vertex durchstößt.

1. **Verbunden ohne Abstand:** Mitglieder, die denselben Vertex tragen (als `OnVertex` oder als `Vertex`), und die Enden jedes Abschnitts und Stücks mit ihren Ereignissen. Das ist schon festgelegt und wird nicht gemessen.
2. **Verbunden über den Abstand:** Zwei Mitglieder gehören zusammen, wenn ihr Abstand höchstens die Summe ihrer Toleranzen ist, die Toleranzkugeln sich also überschneiden. So rechnen auch manche Kernel; andere nehmen das Maximum, das ist strenger. Die Summe passt zur Bedeutung der Toleranz im [Toleranzmodell](toleranzen.md#topologie-sagt-dass-toleranz-sagt-wie-genau): Der Point liegt irgendwo in seiner Kugel. Die Paare kommen aus einem `BoxTree` über die Boxen der Mitglieder, jede um ihre Toleranz erweitert.
3. **Gruppen** sind die Zusammenhangskomponenten, durchnummeriert nach dem kleinsten Index ihrer Mitglieder (Ereignisse vor Vertices, Vertices nach ID).
4. **Lage:** Hat die Gruppe einen Vertex des Ziels, ist es dessen Point; sonst der des Werkzeugs; ohne Vertex der Mittelwert der Mitglieder, in der Reihenfolge der Mitglieder summiert.
5. **Toleranz:** das Maximum über die Mitglieder von Abstand zur Lage plus Toleranz des Mitglieds, mindestens die lineare Auflösung.
6. **Scheitern:** Liegt die Toleranz über `MAX_LOCAL_TOL`, `ToleranceExceeded`. Enthält die Gruppe zwei Vertices desselben Operanden, `BelowMinimumSize` (siehe [Grundsätze](#grundsatze)).
7. **Unbenutzte Gruppen fallen weg.** Eine Gruppe, an der weder ein eingeprägtes Stück noch ein Abschnitt endet, wird verworfen. Sie teilt keine Edge und hinterlässt keinen Vertex.

### 5 Einprägen

Jeder Operand wird für sich eingeprägt; er bekommt eigene Vertices und eigene Edges für die Schnittkurven. Zusammengefügt werden die Operanden erst in Phase 7, nach der Auswahl. Zwei Gründe: Eine Edge hätte sonst vor der Auswahl vier Lanes (zwei Stücke des Ziels, zwei des Werkzeugs), und das ist eine lokale Invariante der Topologie, die jede Methode einhält. Und die beiden Operanden sind zwei Bodies mit je einem Schreiber, also werden sie parallel eingeprägt (siehe [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit)).

Für jeden Operanden:

1. **Vertices:** Für jede Gruppe der vorhandene Vertex dieses Operanden, sonst `add_vertex!` an der Lage der Gruppe mit ihrer Toleranz.
2. **Edges teilen:** Jede Edge an den Gruppen, die sie mit `OnEdge` tragen, nach t sortiert, mit `split_edge!` am Vertex der Gruppe aus Schritt 1; ein Ereignis auf einer Ring-Edge macht sie zu einer geschlossenen Edge mit diesem Vertex, das nächste teilt sie wie jede andere. Eine Gruppe, die einen Vertex dieser Edge enthält, teilt sie nicht; sie ist schon ihr Ende. Mehrere Ereignisse auf derselben Edge, die zusammenfallen, sind nach Phase 4 eine Gruppe und teilen einmal, beim t des ersten Mitglieds auf dieser Edge.
3. **Schnitt-Edges:** Jedes eingeprägte `CutPiece` wird eine Edge zwischen den Vertices seiner Gruppen (`add_edge!`), mit der Toleranz `deviation`, mindestens der linearen Auflösung. Die Curve wird zwischen den Edges beider Operanden geteilt, nicht kopiert.
4. **Abschnitte:** Ein Abschnitt `OnFace` auf einem Face dieses Operanden wird eine Edge dieses Operanden mit der Curve des Abschnitts. Liegt der Abschnitt auf einer eigenen Edge, ist er nach Schritt 2 ein Stück von ihr; es kommt keine neue Edge dazu.
5. **Faces teilen:** Jedes Face, durch das Ketten aus Schritt 3 und 4 laufen, Kette für Kette nach [Faces teilen](topologie.md#faces-teilen) der Topologie, in dieser Reihenfolge:
   1. Ketten von einem Loop zu einem anderen mit `join_loops!`, bis jede verbleibende offene Kette an einem einzigen Loop beginnt und endet. Ein Loch, das eine Schnittkurve unterbricht, wird so zuerst mit dem Rand verbunden.
   2. Ketten von Rand zu Rand mit `split_face!`.
   3. Geschlossene Ketten, die keinen Loop berühren, mit `cut_ring!`, unabhängig von ihrer Windungszahl: ein Loch in einem Deckel ebenso wie der Kreis, in dem eine Ebene einen Zylindermantel quer schneidet.

   Welche vorhandenen Loops in welches Stück fallen, entscheidet der Boolean mit [`classify_against`](face-algorithmen.md#gegen-loops-die-es-noch-nicht-gibt) der Face-Algorithmen und gibt es den Methoden mit. Ebenso, an welcher Stelle eines Loops eine Kette ansetzt (`at_start`, `at_end`): Kommt ihr Vertex nur einmal im Loop vor, ist es die Lane, die dort beginnt. Kommt er mehrmals vor (nach `join_loops!` oder wo sich mehrere Ketten in einem Vertex des Rands treffen), ist es die Stelle, an der die Tangente der Kette in (u, v) (`FaceRef.spec_uv_tangent`) im Winkel zwischen der beginnenden Lane und der umgekehrten endenden Lane liegt (`LaneRef.uv_tangent`), gegen den Uhrzeigersinn von der beginnenden aus, also auf der Seite des Face; bei Gleichstand innerhalb der Winkelauflösung entscheidet die Krümmung der Kurven in (u, v). Nach jeder Teilung liegt jede verbleibende Kette ganz in einem der beiden Stücke, weil sich die Ketten eines Face nur in Vertices treffen; in welchem, entscheidet derselbe Test an der Mitte ihrer ersten Edge.

Danach liegt jedes Face-Stück ganz innerhalb oder ganz außerhalb des anderen Bodys oder ganz auf ihm. Alle Stücke tragen den Namen des Originals (siehe [Namen an den Objekten](naming.md#namen-an-den-objekten)); unterschieden werden sie am Ende des Features. Der Boolean merkt sich zu jeder Schnitt-Edge ihr Gegenstück im anderen Operanden (dasselbe `CutPiece` bzw. derselbe Abschnitt) und zu jedem Vertex den der Gruppe im anderen.

### 6 Klassifizieren

Jedes Face-Stück eines Operanden ist `Inside`, `Outside` oder `On` (aufliegend, mit `Same` oder `Opposite` Orientierung) bezüglich des anderen. Nicht jedes Stück einzeln: Die eingeprägten Shells zerfallen entlang der Schnitt-Edges in **Gebiete**, innerhalb eines Gebiets haben alle Stücke dieselbe Klasse.

**Lokal an den Schnitt-Edges.** An einer Schnitt-Edge ist die Klasse eines anliegenden Stücks a aus der Geometrie dort entscheidbar, ohne eine neue Frage zu stellen. `LaneRef.inward` der Lane von a zeigt in das Face von a hinein ([orientierte Geometrie](orientierte-geometrie.md#methoden)):

| Gegenstück im anderen Operanden | a ist `Inside`, wenn |
|---|---|
| Liegt im Inneren eines Face mit Normale n (Schnitt-Edge, Abschnitt `OnFace`) | `inward` zeigt gegen n (Skalarprodukt negativ) |
| Ist eine Edge mit zwei Faces (Abschnitt `OnEdge`, oder die Edge eines Abschnitts `OnFace`, gesehen von den Stücken des Face, auf dem sie liegt) | `inward` liegt im Keil des Materials: bei konvexer Edge auf der Materialseite beider Tangentialebenen, bei konkaver auf der Materialseite mindestens einer ([Konvexität](face-algorithmen.md#konvexitat-einer-edge)) |

Liegt das Skalarprodukt innerhalb der Winkelauflösung bei null, liegt a auf dem anderen Face (`On`, wenn das Stück zu einem aufliegenden Gebiet gehört) oder die Schnitt-Edge ist tangential; dann ist sie für die Klasse nicht entscheidbar, und eine andere Schnitt-Edge des Gebiets wird verwendet. So klassifizieren Kernel auch ihre lokalen Booleans: innen, wenn ein Gebiet nahe den eingeprägten Edges lokal innen liegt.

**Weitergabe.** Die Klasse wird über die alten Edges innerhalb des Gebiets an alle Stücke weitergegeben. Widersprechen sich zwei Schnitt-Edges desselben Gebiets, ist das ein Bug (siehe [Fehler](fehler.md#kernel-bugs)): Ein Gebiet liegt nach Phase 5 ganz auf einer Seite.

**Gebiete ohne entscheidbare Schnitt-Edge**, z. B. ein Werkzeug, das ganz im Ziel liegt, oder ein Gebiet, das den anderen Operanden nur tangential berührt: [`BodyRef.classify`](face-algorithmen.md#punkt-im-body) des anderen Operanden am [inneren Punkt](face-algorithmen.md#innerer-punkt) des ersten Face des Gebiets (nach ID). Liefert `classify` `OnFace` (das Face berührt den anderen Operanden genau dort), wird das nächste Face des Gebiets genommen. Den `FaceIndex` über den anderen Operanden baut diese Phase einmal und verwendet ihn für alle Gebiete, ebenso Phase 7 für die Zuordnung der Shells.

**Aufliegende Gebiete** bekommen `On` mit der `Orientation` aus `CoincidentFaces`.

**Überlappung.** Nach der Klassifikation steht fest, ob ein Werkzeug mit dem Ziel Volumen teilt: genau dann, wenn ein Gebiet des Werkzeugs `Inside` ist, ein Gebiet des Ziels `Inside` bezüglich des Werkzeugs oder ein aufliegendes Gebiet `Same`. Für zwei Solids ist das vollständig: Teilen sie Volumen, liegt ein Stück des Rands des einen im anderen, oder beide Ränder fallen dort zusammen. Berühren sie sich nur (gegenläufig aufliegende Faces, eine gemeinsame Edge, ein Punkt), ist keines der drei der Fall. Das Ergebnis kommt nach `BooleanResult.overlaps` des Werkzeugs, über alle Bodies, gegen die es verarbeitet wird, mit „oder“ verknüpft. Kosten: ein Vergleich pro Gebiet.

### 7 Zusammenbauen

| `op` | Vom Ziel | Vom Werkzeug | Aufliegend, gleichläufig | Aufliegend, gegenläufig |
|---|---|---|---|---|
| `Unite` | `Outside` | `Outside` | einmal behalten (Ziel) | weg |
| `Subtract` | `Outside` | `Inside`, Shell umgedreht | weg | einmal behalten (Ziel) |
| `Intersect` | `Inside` | `Inside` | einmal behalten (Ziel) | weg |

1. **Auswählen:** Nicht gewählte Faces werden mit `remove_face!` gelöscht. Werkzeug-Stücke für `Subtract` werden mit `reverse_shell!` umgedreht (sie begrenzen danach Leerraum statt Material).
2. **Zusammenfügen:** Für jedes Paar aus Schnitt-Edge und Gegenstück (bzw. Edge und Abschnitt), von dem beide Seiten noch Lanes haben, zusammen genau zwei: erst die Vertices der Gruppen an ihren Enden mit `merge_vertices!(keep = Vertex des Ziels)`, dann `merge_edges!(keep = Edge des Ziels)`. Die Edge des Ziels überlebt, weil das Ziel seine Namen behält. Kernel nehmen dagegen ohne Option die ältere Edge (`keep_target_edges`). `opposite` ist bei einer Schnitt-Edge falsch, weil beide Seiten dieselbe Curve teilen, bei einem Abschnitt `OnEdge` das Gegenteil von `SectionPartner.same_direction`. Bei einem Abschnitt `OnEdge` bekommen die Lanes des Werkzeugs die PCurves aus `SectionPartner.pcurves`.
3. **Nicht zusammenfügbar:** Ergäbe ein Paar mehr als zwei Lanes (zwei Solids berühren sich in einer Edge), wird es nicht zusammengefügt. Ebenso bleiben Gruppen getrennt, an denen keine zusammengefügte Edge endet (Berührung in einem Punkt).
4. **Shells und Bodies:** Die gewählten Faces des Werkzeugs wandern mit `move_face!` in Shells des Ziels, dann `regroup_shells!`: Die Shells des Ergebnisses ergeben sich aus dem Zusammenhang der Faces über ihre Edges. Welche Shell äußere Shell welches Bodys ist und welche ein Hohlraum, entscheidet der Boolean geometrisch: ob eine Shell nach innen zeigt (Volumen mit Vorzeichen aus der Auswertung), und in welcher äußeren Shell ein Hohlraum liegt ([Punkt im Body](face-algorithmen.md#punkt-im-body) am inneren Punkt eines seiner Faces) und ordnet die Shells mit `add_body!`, `move_shell!` und `set_outer_shell!`; leere Bodies werden mit `remove_body!` gelöscht. Das Ziel behält seine ID, wenn es ein Stück gibt, das Faces des Ziels enthält; weitere Stücke sind neue Bodies. **Namen der Stücke:** Ein neues Stück bekommt mit `add_body!` den Namen des ersten Operanden in der Reihenfolge Ziel, dann `tools`, von dem es Faces enthält. Welche das sind, weiß der Boolean ohne Frage an die Geometrie: Jedes Face-Stück stammt aus genau einem Operanden, und der Boolean hat die Faces der Werkzeuge selbst umgehängt. So behält ein Body, den ein Unite nicht mit dem Ziel verbindet, seinen Namen, statt den des Ziels zu bekommen, und ein Werkzeug, das nichts berührt, bleibt als Body mit seinem eigenen Namen erkennbar (das nutzt Extrude mit `Add`). Mehrere Stücke mit demselben Namen unterscheidet das Feature am Ende ([Gleichnamige Objekte unterscheiden](naming.md#gleichnamige-objekte-unterscheiden)). Verworfen: alle Stücke nach dem Ziel zu benennen. Dann hieße ein unberührter Body nach einem Unite plötzlich wie das Ziel, und Referenzen auf ihn gingen verloren.
5. **Glatte Schnitt-Edges:** Eine Schnitt-Edge aus einem Stück mit `Tangential` (eingeprägt, weil ein Stück mit `Transversal` an ihm endet) liegt zwischen zwei Faces, die sich dort berühren; überleben beide an ihr, wird sie mit `set_smooth!` als glatt festgehalten, z. B. die Kante, an der eine abgezogene Bohrung eine Wand tangential trifft. Alle übrigen neuen Edges sind scharf; eine Edge, die über einen aufliegenden Abschnitt mit einer anderen zusammengefügt wird, behält das `smooth` der Edge des Ziels.
6. **Berührungen prüfen:** Landen die beiden Seiten eines nicht zusammengefügten Paars aus Schritt 3 im selben Body, scheitert der Boolean mit `NotManifold`. Ebenso, wenn beide Faces eines nicht eingeprägten tangentialen Stücks bzw. Berührpunkts aus Phase 3 überleben und im selben Body landen, mit `Touching`. In verschiedenen Bodies ist beides erlaubt: Zwei Bodies, die sich berühren, sind zwei Bodies; was sie geometrisch verbindet, ist nicht gespeichert und gilt als unbekannt ([Was nicht gespeichert ist](toleranzen.md#was-nicht-gespeichert-ist)). Ein Unite zweier Würfel, die sich nur in einer Kante berühren, liefert also zwei Bodies; ein Subtract, das einen Hohlraum hinterlässt, der die Außenhaut tangential berührt, scheitert.

**Kein Aufräumen.** Benachbarte Faces auf derselben Surface werden nicht vereinigt, ebenso Edges, die nach dem Boolean glatt ineinander übergehen. Das ist erlaubt.

### 8 Prüfen

`check_topology` nach der Operation (während der Entwicklung vollständig, siehe [Invarianten](topologie.md#invarianten)). Edges mit mehr als zwei Lanes und Berührungen im selben Body hat Phase 7 schon als Scheitern gemeldet; findet die Prüfung sie trotzdem, ist es ein Bug.

## Aufliegende Gebiete

**Ein aufliegendes Gebiet gibt es nur, wo sein Rand aus Edges besteht.** Sein Rand sind Edges des einen Operanden, die auf dem Face des anderen liegen; die liefern die Abschnitte aus Edge × Face in Phase 2, eine Frage in einer Dimension, die sich zuverlässig beantworten lässt. Liegen zwei Surfaces in einem Gebiet aufeinander, dessen Rand keine Edge ist, wäre der Rand die Linie, an der sich die Surfaces tangential trennen, und die lässt sich nicht stabil verfolgen. Das passt zum Toleranzmodell: Gleichheit wird in der Topologie festgehalten, und ein aufliegendes Gebiet ohne Edges am Rand wäre eine Gleichheit, die nirgends steht.

### Liegt eine Edge auf einer Surface?

Teil von Edge gegen Face in Phase 2, gerechnet von [Curve × Surface](geometrische-algorithmen.md#schnitt-von-curve-und-surface) der geometrischen Algorithmen: zuerst die exakten Fälle ohne Abtasten (eine Line in einer Plane, ein Circle auf einem Cylinder um dieselbe Achse, eine [Kurve auf Fläche](geometrie.md#kurve-auf-flache) auf genau dieser Surface), sonst Kandidaten aus dem Abstand, bestätigt mit dem **größten Abstand** ([Abstände](geometrische-algorithmen.md#abstande)). Das ist kein Beweis, aber deterministisch, und jede Frage wird nur einmal gestellt. Das Maximum ist die `deviation` des Abschnitts, seine PCurve wird mit `FIT_ACCURACY` gefittet ([Toleranzmodell](toleranzen.md#genauigkeit-von-naherungen)).

### Liegen zwei Faces aufeinander?

Teil von Phase 3. Ein Face-Paar ist ein Kandidat, wenn die Abschnitte auf diesem Paar (Edges des Ziels auf dem Face des Werkzeugs und umgekehrt, verbunden über ihre Ereignisse) mindestens einen geschlossenen Ring bilden.

1. **Das Innere wird geprüft wie eine Edge**, in zwei Dimensionen: [`FaceRef.coincidence`](face-algorithmen.md#schnitt-zweier-faces) sucht den größten Abstand der Surface des Ziels zur Surface des Werkzeugs über dem gemeinsamen Gebiet. Höchstens die Toleranz: `CoincidentFaces`, mit `Same` oder `Opposite` aus den Normalen. Darüber: kein Gebiet, die Surfaces treffen sich nur entlang des Rings (z. B. zwei Flächen, die sich an einer Edge tangential berühren), und das Paar wird normal verfolgt, mit den Abschnitten als bekannten Ästen.
2. **Keine Abbildung zwischen den Parameterräumen.** Jede Edge am Rand hat aus Phase 2 PCurves auf beiden Surfaces, und welche inneren Loops in welches Stück fallen, entscheidet `classify` jeweils im eigenen Face. Die offene Abbildung in `CoincidentRegion` ([Geometrische Algorithmen](geometrische-algorithmen.md#ergebnis)) wird damit nicht gebraucht.
3. **Auflösen** in Phase 7 nach der Tabelle: Wird ein aufliegendes Gebiet einmal behalten, ist es das Stück des Ziels; das des Werkzeugs wird gelöscht, und seine Edges werden mit denen des Ziels zusammengefügt.

Damit erkennt der Boolean ohne Sonderfall auch eine NURBS, die stellenweise eben ist, gegen eine Plane: Liegen die Edges des einen Operanden auf dem anderen, prüft Schritt 1 das Innere.

**Nicht unterstützt** sind aufliegende Gebiete ohne Edges am Rand, z. B. eine Beule einer NURBS, die stellenweise auf einer Plane aufliegt, ohne dass dort eine Edge liegt. Die [Sonderpunkte](geometrische-algorithmen.md#sonderpunkte) des Schnitts erkennen sie daran, dass die Surfaces um einen Berührpunkt im ganzen Suchbereich innerhalb der Toleranz bleiben (`IntersectionError.Coincident`) bzw. entlang einer Richtung (`Tangential`), und der Boolean scheitert mit `IntersectionFailed` an diesem Paar, statt still ein falsches Ergebnis zu liefern. Kernel brauchen für solche Fälle ebenfalls Vorgaben des Aufrufers („matched topology“). Solche Vorgaben für Faces kommen erst, wenn ein Feature sie braucht; der Mechanismus wäre derselbe wie `Hints.known` für Kurven.

## Mehrere Werkzeuge

Die Werkzeuge werden nacheinander verarbeitet, in der Reihenfolge von `tools`, jedes gegen alle Bodies, die das vorige übrig gelassen hat. Das Ergebnis hängt damit von der Reihenfolge ab, aber nur innerhalb der Toleranzen, und es ist deterministisch, weil die Reihenfolge feststeht. Kernel vereinigen überlappende Werkzeuge vorher; das ist ein eigener Boolean und bringt bei sich nicht überlappenden Werkzeugen (ein Muster von Bohrungen) nichts.

Die Werkzeuge teilen sich die Boxen des Ziels: Nach jedem Werkzeug werden nur die Boxen der Objekte neu gerechnet, die der Boolean selbst geändert oder angelegt hat; er weiß, welche das sind. Das bleibt innerhalb einer Operation und ist deterministisch, weil eine Box nur von den Daten ihres Objekts abhängt. Ein Muster mit 100 Bohrungen an einem Teil mit 20.000 Faces rechnet die Boxen des Teils so einmal statt hundertmal.

Eine gemeinsame Tabelle für alle Werkzeuge (alle Paare auf einmal, ein Einprägen) wäre bei Mustern schneller, verlangt aber, dass Phase 4 Gruppen über mehrere Werkzeuge bildet, die sich auch untereinander schneiden. Sie kommt erst, wenn eine Messung sie verlangt.

## Leistung

Geschätzt, nicht gemessen: mit der [realistischen World](arena.md#realistische-world) (pro Face etwa 5 Edges und 1,6 Vertices, eine Änderung in der Arena etwa 0,5 µs, ein `get` etwa 50 ns), angenommenen Kosten pro Schnitt und 16 Kernen.

| Phase | Kleines Werkzeug (20 Faces) gegen 20.000 Faces | 20.000 gegen 20.000 Faces, Schnitt entlang einer Ebene |
|---|---|---|
| 1 Vorsortieren | ≈ 1 ms (Boxen parallel, ≈ 0,5 µs pro Face) | ≈ 3 ms |
| 2 Ereignisse | ≈ 100 Paare, < 1 ms | ≈ 5.000 Paare zu ≈ 5 µs, ≈ 2 ms |
| 3 Schnittkurven | ≈ 50 Paare, analytisch ≈ 10 µs, verfolgt ≈ 0,5 ms, < 2 ms | ≈ 2.000 Paare, davon ein Fünftel verfolgt, ≈ 15 ms |
| 4 Gruppieren | < 1 ms | ≈ 10.000 Mitglieder, Index und Zusammenhangskomponenten, ≈ 3 ms |
| 5 Einprägen | ≈ 50 Änderungen, < 1 ms | ≈ 5.000 Änderungen zu ≈ 10 Schreibvorgängen, ≈ 25 ms, halbiert durch zwei Schreiber |
| 6 Klassifizieren | ≈ 1 ms | Weitergabe über ≈ 40.000 Faces, ≈ 10 ms |
| 7 Zusammenbauen | < 1 ms | ≈ 20.000 Faces umhängen, ≈ 10 ms |
| Summe | ≈ 5 ms | ≈ 60 ms |

Ein Cut oder Extrude an einem großen Teil reicht damit für eine Vorschau mit einem Bild pro Boolean. Teuer sind die verfolgten Schnitte in Phase 3, und die laufen parallel; die sequentiellen Phasen bleiben auch im großen Fall unter 50 ms.

**Die Tabelle wird zwischen Vorschau-Bildern nicht wiederverwendet.** Ein [Cache](cache.md) darf kein Ergebnis ändern; ein Treffer wäre also nur erlaubt, wenn Surfaces, Suchbereich, Hints und Toleranz bitgenau gleich sind. Beim Ziehen trifft das fast nie zu: Bewegt sich das Werkzeug, sind alle seine Surfaces neu; ändert sich nur die Tiefe, sind die Seitenflächen dieselben Ebenen, aber ihr Suchbereich ist größer. Was nur vom Ziel abhängt (die Boxen), ist zu billig, um es zu cachen. Dasselbe gilt für den Blend beim Ziehen des Radius: Alle Blend-Flächen sind neu.

**Ziele für die Tests**, zu prüfen, sobald es Code gibt (siehe [Tests](testen.md)): ein kleines Werkzeug gegen 20.000 Faces in weniger als einem Bild bei 30 Bildern pro Sekunde, 20.000 gegen 20.000 Faces in weniger als einer Sekunde. Werden sie verfehlt, wird zuerst gemessen; erst dann kommen ein Cache für die Boxen oder eine gemeinsame Tabelle für mehrere Werkzeuge.

## Topologie-Methoden

Der Boolean braucht Methoden der World, die in der [Topologie](topologie.md#world) definiert sind. Sie sind kombinatorisch: Was eine geometrische Entscheidung braucht (welche inneren Loops in welches Stück fallen, welche Shell die äußere ist, welche Toleranz ein verschmolzener Vertex braucht, welche PCurves eine umgehängte Lane bekommt), gibt der Boolean als Parameter mit.

| Methode | Phase |
|---|---|
| `add_vertex!`, `split_edge!`, `merge_vertices!`, `add_edge!`, `split_face!`, `cut_ring!`, `join_loops!` | 5 |
| `remove_face!`, `reverse_shell!`, `merge_vertices!`, `merge_edges!`, `move_face!`, `regroup_shells!`, `move_shell!`, `set_outer_shell!`, `add_body!`, `remove_body!`, `VertexMut.set_tol!`, `EdgeMut.set_tol!` | 7 |

## Namen

Der Boolean erzeugt keine Faces, nur Stücke; alle Stücke tragen den Namen ihres Originals (siehe [Vergabe durch die Features](naming.md#vergabe-durch-die-features)). Neu sind Edges (die Schnittkurven) und Vertices; sie bekommen ihre Namen am Ende des Features aus den Faces, an denen sie liegen. Beim Zusammenfügen überleben Edge und Vertex des Ziels mit ihren Namen. Neue Bodies heißen nach dem ersten Operanden, dessen Faces sie enthalten ([Zusammenbauen](#7-zusammenbauen)). Der Boolean braucht deshalb keinen Namens-Callback.

## Fehler

```
enum BooleanError
  OpenOperand(BodyId body)                       # Ein Operand ist ein Solid mit offener Shell
  ToleranceExceeded(Vec3 position, f64 needed)   # Eine Gruppe in Phase 4 bräuchte eine Toleranz über MAX_LOCAL_TOL
  BelowMinimumSize(VertexId a, VertexId b)       # Zwei Vertices desselben Operanden fallen in eine Gruppe
  NotManifold(EdgeId edges[])                    # Das Ergebnis hätte Edges mit mehr als zwei Lanes im selben Body
  Touching(FaceId a, FaceId b)                   # Zwei Faces desselben Bodys im Ergebnis berühren sich ohne gemeinsame Edge
  IntersectionFailed(CandidatePair pair, IntersectionError why)   # Ein Schnitt konvergiert nicht, zwei Surfaces liegen ohne Edges am Rand aufeinander oder berühren sich entlang einer unbekannten Kurve
end
```

Alle sind Scheitern, keine Bugs: Sie hängen vom Modell ab. Das Feature übersetzt die IDs in Namen (siehe [Fehler](fehler.md#ungultige-operationen)). Ein leeres Ergebnis ist kein Fehler.

## Bedarf an die Schichten darunter

Was der Boolean von den anderen Schichten braucht und wo es steht.

| Schicht bzw. Dokument | Was | Wo |
|---|---|---|
| [Auswertung](auswertung.md) | Boxen für Vertices, Edges und Faces | [Bounding Boxes](auswertung.md#bounding-boxes) |
| [Face-Algorithmen](face-algorithmen.md) | `VertexRef.on_edge`, `VertexRef.on_face`, `EdgeRef.intersect_edge`, `EdgeRef.intersect_face` mit Abschnitten und `along`; `FaceRef.intersect` mit Hinweispunkten und bekannten Ästen; `FaceRef.coincidence`; `LaneRef.inward` und die Konvexität für den Keil; `FaceRef.classify_against` für das Teilen in Phase 5; `FaceRef.inner_point`; `BodyRef.classify` mit `FaceIndex` | [Vertices und Edges gegen den anderen Operanden](face-algorithmen.md#vertices-und-edges-gegen-den-anderen-operanden), [Schnitt zweier Faces](face-algorithmen.md#schnitt-zweier-faces), [Innerer Punkt](face-algorithmen.md#innerer-punkt), [Punkt im Body](face-algorithmen.md#punkt-im-body) |
| [Numerik](numerik.md) | `BoxTree` für die Kandidatenpaare in Phase 1 und die Gruppen in Phase 4 | [Räumlicher Index](numerik.md#raumlicher-index) |
| [Geometrische Algorithmen](geometrische-algorithmen.md) | Curve × Curve und Curve × Surface mit aufliegenden Abschnitten; `Hints.known`; Hinweispunkte als Punkte mit `hint`, Äste dort geteilt; `IntersectionBranch.deviation`; `IntersectionError`; Projektion und größter Abstand mit `DISTANCE_SAMPLES`; `CoincidentRegion` ohne Abbildung der Parameterräume | [Schnitt zweier Surfaces](geometrische-algorithmen.md#schnitt-zweier-surfaces), [Curve und Surface](geometrische-algorithmen.md#schnitt-von-curve-und-surface), [zwei Curves](geometrische-algorithmen.md#schnitt-zweier-curves), [Abstände](geometrische-algorithmen.md#abstande) |
| [Topologie](topologie.md) | Die Methoden der World mit ihren Abläufen, insbesondere `split_edge!` an einem gegebenen Vertex, `split_face!` und `join_loops!` mit `at_start` und `at_end`, `merge_edges!` mit `opposite`, `set_outer_shell!` | [World](topologie.md#world), [Abläufe der Änderungen](topologie.md#ablaufe-der-anderungen) |
| [Toleranzmodell](toleranzen.md) | Summe der Toleranzen; `MAX_LOCAL_TOL`; `MIN_FEATURE_FACTOR`; benachbarte Faces auf derselben Surface sind erlaubt | [Wann zwei Objekte zusammenfallen](toleranzen.md#wann-zwei-objekte-zusammenfallen), [Lokale Toleranzen](toleranzen.md#lokale-toleranzen) |
| [Fehler](fehler.md) | `BelowMinimumSize` und `Touching` im Verzeichnis; `ToleranceExceeded` mit Position; `IntersectionFailed` mit `CandidatePair` und `IntersectionError` | [Verzeichnis](fehler.md#ungultige-operationen) |

## Offene Fragen

- **Sheets** als Werkzeug und als Ziel (Trim, Split): die Auswahl in Phase 7 und die Klassifikation ohne Innen.
- **`DISTANCE_SAMPLES`**: ob die Startwerte für den größten Abstand reichen (offen in den [geometrischen Algorithmen](geometrische-algorithmen.md#offene-fragen)). Eine Frage an die Tests, nicht an die Architektur.
- **Leistung**: ob die Ziele erreicht werden; wird gemessen, sobald es Code gibt.
