# Historie und Topological Naming

Dieses Dokument beschreibt, wie das Bauteil seine Features hält, wie es regeneriert wird und wie Referenzen auf Faces, Edges und Vertices eine Regenerierung überdauern. Es gehört zur Schicht [Features](schichtenmodell.md#features) und stellt Anforderungen an die Features, die Operationen und die [Topologie](topologie.md#namen).

Ziel des Namings ist allein: **Ein Feature baut nach einer Änderung nie am falschen Teil.** Findet es eine Referenz nicht mehr, schlägt es fehl, und der Anwender wählt neu. Alles darüber hinaus (Kandidaten vorschlagen, ähnliche Objekte finden) gibt es nicht.

## Bauteil

- **Lineare Liste von Features.** Der Feature Tree ist nur die Darstellung, z. B. ein Sketch unter seiner Extrusion. Abhängigkeiten ergeben sich aus den Referenzen und werden nicht gesondert gespeichert.
- **Jedes Feature hat einen stabilen [Namen](#vergabe)**, z. B. Extrude 1. Er hängt nicht von der Position in der Liste ab. Wird ein Feature eingefügt oder verschoben, ändert sich kein Name.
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
- **Bodies behalten ihren Platz in der Liste.** Die Teile aus `separate` treten an die Stelle des Originals, geordnet nach dem kleinsten Namen ihrer Faces (Vergleich der Bytes). Nicht nach Geometrie, z. B. dem Schwerpunkt: Die Reihenfolge würde sich vertauschen, sobald sich ein Parameter ändert.
- **Eine Referenz auf einen Body** ist eine Referenz auf eines seiner Faces, das, das der Anwender angeklickt hat. Der Anzeigename („Körper 3“, umbenennbar) wird im Bauteil gespeichert und gehört nicht zum Kernel.

Assemblies sind etwas anderes (Instanzen von Bauteilen mit Transformation) und nicht Teil dieses Dokuments.

### Regenerierung

- Ändert sich ein Feature, werden es und alle Features dahinter neu berechnet. Eine Analyse, welche davon unberührt bleiben, gibt es nicht. In einer linearen Liste bekommt jedes spätere Feature ohnehin eine neue Eingabe.
- **Vorschau** (z. B. beim Ziehen an einem Punkt): Es wird neu berechnet, ohne den Cache zu ersetzen. Übernommen wird erst beim Bestätigen. Eine verworfene Vorschau gibt ihren Speicher über die [Arena](arena.md#freigeben) automatisch frei.
- **Fehlschläge** halten die Regenerierung an (siehe [Fehlschläge](#fehlschlage)).

## Namen

### Aufbau

Ein `Name` ist eine Folge von Paaren aus einem Token (u16) und einer Zahl (u32). Dieselbe Struktur benennt Features, Sketches, Sketch-Entities, Faces, Edges und Vertices. Namen werden nur auf exakte Gleichheit der Bytes verglichen. Es gibt keine Regel, nach der ein Name einen anderen „enthält“ oder „ungefähr trifft“.

```
class Name
  u8 bytes[]   # Paare (u16 token, u32 number), Little Endian, je NAME_PAIR_BYTES Byte

  def new -> Name
    # Leerer Name
  end

  def push(Token token, u32 number = NO_NUMBER) -> Name
    # Neuer Name: self, hinten das Paar (token, number) angehängt
  end

  def append(Name other) -> Name
    # Neuer Name: self, hinten alle Paare von other angehängt
  end

  def new_merged(Name parts[]) -> Name
    # Konstruktor für ein verschmolzenes Face: (Merged), dann die Teile, nach ihren Bytes sortiert.
    # Ein Teil, das selbst mit Merged beginnt, trägt seine Teile bei, nicht sich selbst.
  end

  def new_edge(Name a, Name b) -> Name
    # Konstruktor: (Edge), dann a und b, nach ihren Bytes sortiert
  end

  def new_vertex(Name faces[]) -> Name
    # Konstruktor: (Vertex), dann die Namen der Faces, nach ihren Bytes sortiert, ohne Duplikate
  end

  def ==(Name other) -> bool
    # Gleichheit der Bytes
  end

  def <(Name other) -> bool
    # Lexikographischer Vergleich der Bytes. Nur für eine deterministische Reihenfolge, z. B. der Bodies.
  end

  def hash -> u64
    # Hash über die Bytes
  end

  def features -> Name[]
    # Alle Paare, deren Token ein Feature ist, als eigene Namen, z. B. (Revolve, 1). Für die Prüfung beim Umsortieren.
  end

  def to_text -> String
    # Lesbare Form über die Token-Tabelle, z. B. "Merged / Revolve 1 / Sketch 1 / Start / Revolve 1 / Sketch 1 / End".
    # Paare mit NO_NUMBER werden ohne Zahl ausgegeben.
  end
end
```

`Name` und `Token` liegen in einem eigenen Modul `naming` ganz unten, das nichts kennt und nur Daten enthält. Topologie, Sketch und Features verwenden es. In der Topologie kann es nicht liegen, weil der Sketch die Topologie nicht kennt (siehe [Schichtenmodell](schichtenmodell.md#schichten)).

Jedes Token steht in einem Paar, auch die ohne Zahl: z. B. `Merged`, `Edge`, `Vertex`, `Region`, `Start` und `End` tragen `NO_NUMBER`. Damit besteht jeder Name nur aus Paaren gleicher Länge, und der Parser liest immer abwechselnd u16 und u32. Längen oder Trenner für die Teile von `Merged`, `Edge` und `Vertex` gibt es nicht. `to_text` gibt die Paare flach hintereinander aus.

Warum ein flacher Strom statt eines Baums: Gleichheit und Hash sind ein Durchlauf über zusammenhängende Bytes, ein Name lässt sich direkt in die Datei schreiben, und es gibt keine Pointer. Weil nur auf Gleichheit verglichen wird, muss niemand wissen, wo innerhalb von `Merged` oder `Edge` ein Teil aufhört.

### Token

`Token` ist ein Enum, das als u16 gespeichert wird. Jeder Wert ist Teil des Dateiformats: Er wird nie geändert und nie wiederverwendet. Ein Test prüft, dass kein Wert verändert oder doppelt vergeben wurde. Neue Tokens kommen hinten dazu.

| Token | Wert | Zahl | Bedeutung |
|---|---|---|---|
| `Merged` | 1 | – | verschmolzenes Face, danach die Namen der Teile |
| `Edge` | 2 | – | Edge, danach die Namen ihrer Faces |
| `Vertex` | 3 | – | Vertex, danach die Namen seiner Faces |
| `Start` | 4 | – | Deckel am Anfang eines Extrude, Revolve, Sweep |
| `End` | 5 | – | Deckel am Ende |
| `Sketch` | 6 | ja | Feature Sketch |
| `Extrude` | 7 | ja | Feature Extrude |
| `Revolve` | 8 | ja | Feature Revolve |
| `Fillet` | 9 | ja | Feature Fillet |
| `Line` | 10 | ja | Entity im Sketch |
| `Arc` | 11 | ja | Entity im Sketch |
| `Circle` | 12 | ja | Entity im Sketch |
| `Point` | 13 | ja | Punkt im Sketch |
| `Offset` | 14 | ja | Offset im Sketch |
| `Cut` | 15 | ja | Feature Cut |
| `Region` | 16 | – | Region eines Sketches, danach ihre Entities mit Seite |
| `Left` | 17 | – | Die Region liegt links der Entity, in ihrer Richtung gesehen. |
| `Right` | 18 | – | Die Region liegt rechts der Entity. |
| `Piece` | 19 | ja | Stück k, siehe [Eindeutigkeit](#eindeutigkeit) |
| `Of` | 20 | ja | von n Stücken |
| … | | | eine Zeile pro Feature, Entity und Rolle |

Konstanten im Modul `naming`:

| Konstante | Wert | Bedeutung |
|---|---|---|
| `TOKEN_INVALID` | 0 | Kein Token hat diesen Wert, damit ein mit Nullen gefüllter Speicher als Fehler auffällt. |
| `NO_NUMBER` | 0 | Zahl eines Paars, dessen Token keine Zahl trägt (Spalte „Zahl“ ist –). |
| `FIRST_NUMBER` | 1 | Erste vergebene Nummer. Sie entspricht der Anzeige (Line 1), und die 0 bleibt für `NO_NUMBER` frei. |
| `NAME_PAIR_BYTES` | 6 | Bytes pro Paar: 2 für das Token (u16), 4 für die Zahl (u32). |

### Vergabe

Nummern werden pro Bauteil und Art von Feature bzw. pro Sketch und Art von Entity hochgezählt, ab `FIRST_NUMBER`. Eine Nummer wird nie wiederverwendet: Wird Line 3 gelöscht, heißt die nächste Line Line 4. Sonst übernähme die neue Line still die Referenzen der alten.

| Objekt | Name | z. B. |
|---|---|---|
| Feature | (Art, n) | Revolve 1 |
| Sketch | (Sketch, n) | Sketch 1 |
| Entity oder Punkt im Sketch | Sketch + (Art, n) | Sketch 1 / Arc 1 |
| Stück nach Trim oder Split im Sketch | neue Entity mit neuer Nummer, das Original ist gelöscht | Sketch 1 / Line 4 |
| Offset einer Edge im Sketch | Sketch + (Offset, n) + Name der Edge | Sketch 2 / Offset 1 / Edge / … |
| Region im Sketch | (Region) + jede begrenzende Entity mit (Left) bzw. (Right) | Region / Circle 1 / Left / Circle 2 / Right |
| Seitenfläche aus einer Entity | Feature + Entity | Revolve 1 / Sketch 1 / Arc 1 |
| Deckel | Feature + Sketch + Region + (Start) bzw. (End) | Revolve 1 / Sketch 1 / Region / Arc 1 / Left / Line 1 / Left / Start |
| Wand eines Cut | wie eine Seitenfläche | Cut 1 / Sketch 2 / Circle 1 |
| Boden eines Cut, der nicht durchgeht | wie ein Deckel, (End) | Cut 1 / Sketch 2 / Region / Circle 1 / Left / End |
| verschmolzenes Face | `new_merged` | Merged / Revolve 1 / Sketch 1 / End / Revolve 1 / Sketch 1 / Start |
| Verrundungsfläche | Feature + Name der verrundeten Edge | Fillet 1 / Edge / Merged / … / Revolve 1 / Sketch 1 / Arc 1 |
| Verrundungsfläche an einer Ecke | Feature + Name des Vertex | Fillet 1 / Vertex / … |
| Edge | `new_edge` aus ihren zwei Faces, bei ihrer Entstehung | Edge / Revolve 1 / Sketch 1 / Arc 1 / Revolve 1 / Sketch 1 / Start |
| Vertex | `new_vertex` aus allen angrenzenden Faces, bei seiner Entstehung | Vertex / … |

**Regions** heißen nach allen Entities, die sie begrenzen, auch denen der Löcher. Zu jeder Entity steht die Seite, auf der die Region liegt, in Richtung der Entity gesehen (bei Kreisen gegen den Uhrzeigersinn, das Innere liegt links). Die Entities sind nach Nummer geordnet, bei gleicher Nummer nach Token. Nach den Bytes zu sortieren ginge nicht, weil Little Endian nicht numerisch sortiert. Die Seite ist nötig, weil zwei Regions von denselben Entities begrenzt sein können: Eine Line durch einen Kreis ergibt zwei Hälften, beide begrenzt von Circle 1 und Line 1, die eine links, die andere rechts der Line. Die Region steht immer im Namen eines Deckels, auch wenn der Sketch nur eine hat. Sonst änderte sich der Name des Deckels, sobald der Anwender eine zweite Region zeichnet.

Warum Regions nicht durchgezählt werden: In der Ebene gibt es keine natürliche Reihenfolge. Nach Lage zu sortieren hieße, dass zwei Regions still ihre Nummern tauschen, wenn sie im Sketch aneinander vorbeiwandern. Der Name aus den Entities bleibt an der Region, egal wohin sie wandert.

Beispiel Revolve eines Halbkreises (Arc 1 und Line 1 auf der Achse): Die Kugelfläche heißt Revolve 1 / Sketch 1 / Arc 1. Bei 270° gibt es zwei Deckel, Revolve 1 / Sketch 1 / Region / Arc 1 / Left / Line 1 / Left / Start und dasselbe mit End. Bei 180° liegen beide in einer Ebene und werden zu einem Face mit `Merged` aus beiden Namen verschmolzen.

**Offsets im Sketch** heißen nach der Edge, aus der sie entstehen. Wählt der Anwender einen ganzen Loop, speichert die Ableitung als Referenz das Face. Bei jeder Regenerierung entsteht für jede Edge, die das Face dann hat, eine Entity mit dem Namen dieser Edge. Bekommt der Rand eine Edge dazu, kommt eine Entity dazu, und der Sketch baut weiter.

**Edges und Vertices bekommen ihren Namen einmal**, am Ende des Features, in dem sie entstehen, aus den Namen ihrer Faces zu diesem Zeitpunkt. Danach bleibt er an ihnen, auch wenn ihre Faces später geteilt, verschmolzen oder umbenannt werden.

Warum nicht jedes Mal aus den aktuellen Faces berechnet: Dann schlüge jede Änderung eines Face auf alle seine Edges durch, auch auf die, die gar nicht betroffen sind. Wird z. B. der Innenmantel eines Rohrs weiter oben geteilt, hieße die unveränderte Edge am Boden anders, und ein Sketch, der sie referenziert, schlüge fehl. Verworfen ist auch, die Edge aus den Faces ohne (Piece, Of) zu berechnen: Das hilft bei geteilten Faces, aber nicht bei `Merged`, weil eine Edge nach dem Verschmelzen nicht mehr weiß, an welchem Teil sie lag.

### Eindeutigkeit

**In einem Zustand tragen keine zwei Faces denselben Namen, ebenso keine zwei Edges und keine zwei Vertices.** Das gilt über alle Bodies, sonst träfe eine Referenz Objekte in mehreren Bodies. Damit trifft jede Referenz genau ein Objekt oder keins.

Ein Feature erzeugt trotzdem oft mehrere Faces mit demselben Namen:

- Ein Face wird geteilt, z. B. der Innenmantel eines Rohrs durch eine Bohrung, die größer ist als der Innendurchmesser.
- Ein Face eines Werkzeugs bleibt in mehreren Stücken übrig, z. B. die Wand einer Bohrung quer durch ein Rohr: ein Stück in der vorderen, eins in der hinteren Wand.
- Eine Entity begrenzt die Region an mehreren Stellen, z. B. eine nicht getrimmte Line über einer Kerbe, oder die obere Line, wenn von drei Streifen der linke und der rechte extrudiert werden.

**Stücke:** Am Ende jedes Features sucht der Feature-Layer die Faces (bzw. Edges, Vertices) mit gleichem Namen und hängt an jedes (Piece, k) und (Of, n) an, z. B. Cut 1 / Sketch 2 / Circle 1 / Piece 1 / Of 2. Ein einzelnes Face bekommt keinen Zusatz. Wird ein Stück später wieder geteilt, kommt ein weiteres Paar (Piece, Of) dazu.

- **k zählt im Parameterraum der Surface des Originals.** Bei einem extrudierten Face ist v die Extrusionsrichtung und u die Richtung der Entity. Die Stücke der Bohrung zählen also in Bohrrichtung, die Stücke aus einer Line entlang der Line.
- **Vor und hinter:** In einer Richtung liegt A vor B, wenn der Bereich von A endet, bevor der von B beginnt, innerhalb der Parameterauflösung (siehe [Toleranzmodell](toleranzen.md#globale-genauigkeit)). Sonst überlappen sie sich in dieser Richtung.
- **A kommt vor B**, wenn A in v oder in u vor B liegt und in der anderen Richtung nicht hinter B. Liegt A in v vor B, aber in u hinter B, widersprechen sich die Richtungen, und die Stücke lassen sich nicht ordnen. Ebenso, wenn sie sich in beiden Richtungen überlappen. Ergibt sich keine eindeutige Reihenfolge aller Stücke, schlägt das Feature fehl.
- **Periodische Richtungen** (z. B. u auf einem Zylindermantel ohne Naht): Gezählt wird ab der größten Lücke zwischen den Stücken, nicht ab Parameter 0. Sind mehrere Lücken gleich groß, innerhalb der Parameterauflösung, lassen sich die Stücke nicht ordnen.
- **n steht im Namen**, damit eine Änderung der Anzahl sichtbar wird: Kommt ein Stück dazu, ändern sich alle Namen, und Features darauf schlagen fehl. Ohne n würde aus Piece 2 still Piece 3, und eine Referenz auf Piece 2 träfe ein anderes Stück.
- **Nie nach der Reihenfolge eines Algorithmus und nie nach der Lage im Raum**, nur nach dem Parameter der eigenen Surface.

Warum diese Regeln: Stücke, die topologisch gleich sind, lassen sich nur über ihre Lage unterscheiden. Die Regeln sorgen dafür, dass jeder Wechsel der Reihenfolge über einen Fehler führt, statt still zu passieren:

- Ohne die Regel für periodische Richtungen tauschen z. B. die zwei Edges einer abgeflachten Welle still ihre Nummern, sobald die Abflachung über den Winkel 0 gedreht wird. Die größte Lücke dreht dagegen mit.
- Ohne die Regel gegen Widersprüche entschiede bei überlappendem v die Richtung u, bei getrenntem v aber v. Ein Stück links oben und eins rechts unten tauschten dann still die Plätze, nur weil sie sich in v nicht mehr überlappen.

Still tauschen können zwei Stücke nur noch, wenn sie wirklich die Plätze tauschen, z. B. das linke nach einer Änderung rechts liegt. Dann trifft die Referenz wieder das linke.

Edges werden genauso gezählt, wenn ihr Name nicht eindeutig ist: die Stücke einer geteilten Edge entlang ihrer Curve, verschiedene neue Edges zwischen denselben Faces (z. B. die zwei Edges zwischen der Fläche und dem Mantel einer abgeflachten Welle oder die vier Rand-Edges eines Sheets aus einem Face) im Parameterraum des ersten ihrer Faces. Lassen sie sich dort nicht ordnen, wird im Parameterraum des zweiten gezählt. Beispiel O-Ring-Nut: Der Torus der Nut trifft die ebene Oberseite in zwei konzentrischen Kreisen. In der Ebene liegen sie ineinander und überlappen sich in u und v, im Torus sind sie in einer Richtung getrennt. Vertices mit gleichem Namen werden ebenso gezählt, nacheinander in den Parameterräumen ihrer Faces.

**Prüfung:** `check_names` testet nach jedem Feature, dass alle Namen eindeutig sind. Lassen sich Stücke nach den Regeln oben nicht ordnen, bleibt ein Name doppelt, und das Feature schlägt fehl.

### Beispiel: Rohr mit Bohrung

Sketch 1 enthält zwei konzentrische Kreise, Circle 1 außen und Circle 2 innen. Extrude 1 erzeugt:

| Face | Name |
|---|---|
| Außenmantel | Extrude 1 / Sketch 1 / Circle 1 |
| Innenmantel | Extrude 1 / Sketch 1 / Circle 2 |
| Boden | Extrude 1 / Sketch 1 / Region / Circle 1 / Left / Circle 2 / Right / Start |
| Deckel | Extrude 1 / Sketch 1 / Region / Circle 1 / Left / Circle 2 / Right / End |

Cut 1 bohrt mit Circle 1 aus Sketch 2 quer und ganz durch. Die Deckel sind nicht beteiligt.

| Face nach Cut 1 | Name |
|---|---|
| Wand der Bohrung, vordere Wand des Rohrs | Cut 1 / Sketch 2 / Circle 1 / Piece 1 / Of 2 |
| Wand der Bohrung, hintere Wand des Rohrs | Cut 1 / Sketch 2 / Circle 1 / Piece 2 / Of 2 |
| Außen- und Innenmantel | unverändert, jetzt mit zwei Löchern |

Die vier Edges der Bohrung heißen nach ihren zwei Faces und sind damit verschieden. Wird die Bohrung größer als der Innendurchmesser, zerfällt der Innenmantel in ein Stück unter und eins über der Bohrung: Extrude 1 / Sketch 1 / Circle 2 / Piece 1 / Of 2 und Piece 2 / Of 2. Features, die den Innenmantel referenziert haben, schlagen dann fehl, und der Anwender wählt neu. Die Edges an Boden und Deckel behalten ihre Namen, weil die Bohrung sie nicht berührt. Features, die sie referenzieren, bauen weiter.

### Namen an den Objekten

Jedes Face, jede Edge und jeder Vertex trägt einen `Name`. Die Methoden des Bodys pflegen ihn selbst (siehe [Topologie](topologie.md#namen)):

| Was mit dem Objekt passiert | Name |
|---|---|
| verschoben oder verändert | bleibt |
| geteilt | Alle Stücke bekommen zunächst den Namen des Originals, am Ende des Features (Piece, k) und (Of, n). |
| verschmolzen | `new_merged` aus den Namen aller beteiligten Objekte |
| in einen anderen Body übernommen (z. B. im Boolean) | wandert mit |
| neues Face | Die Operation muss den Namen angeben, den das Feature ihr vorgibt. Ein Face ohne Namen kann nicht angelegt werden. |
| neue Edge, neuer Vertex | Am Ende des Features `new_edge` bzw. `new_vertex` aus den Namen der Faces |

Regeln für Features:

- **Namen hängen nur davon ab, was ein Feature erzeugt, nie davon, wie es umgesetzt ist.** Sonst bräche jede Optimierung gespeicherte Referenzen.
- **Operationen erfinden keine Namen.** Sie bekommen vom Feature den Namen jedes Face, das sie erzeugen. Teilen und Verschmelzen pflegt die Topologie, das Zählen der Stücke und die Namen neuer Edges und Vertices der Feature-Layer.
- **Was eine Operation nicht berührt, bleibt dasselbe Objekt.** Eine Edge oder ein Face darf nicht gelöscht und gleich wieder angelegt werden, sonst bekäme es am Ende des Features einen neuen Namen.
- **Nie eine Nummer in der Reihenfolge eines Algorithmus**, z. B. keine laufende Nummer für Verrundungsflächen. Sie hinge davon ab, in welcher Reihenfolge der Algorithmus die Faces erzeugt.

Kosten: ein Pointer (8 Byte) pro Face, Edge und Vertex, im [realistischen Body](arena.md#grosse-der-objekte) etwa 4 % mehr Speicher. Lanes, Loops, Shells und Islands haben keine Namen.

## Referenzen

Eine Referenz ist der Name eines Face, einer Edge oder eines Vertex in der Eingabe des Features, das sie hat. Weil Namen [eindeutig](#eindeutigkeit) sind, trifft sie genau ein Objekt oder keins.

Was der Anwender auswählt, bestimmt, was später passiert. Ein Fillet auf einer Edge verrundet die Edges mit diesem Namen. Ein Fillet auf einem Face verrundet alle Edges, die das Face bei der Regenerierung hat, auch neu entstandene. Ein Sketch auf einem Face braucht nur das Face, egal wie sich sein Rand ändert.

**Kein Treffer ist ein Fehler am Feature.** Das Feature schlägt fehl, die übrigen Referenzen bleiben erhalten, und der Anwender wählt nur die fehlende neu. Es wird nie still umgehängt: Ein stiller falscher Treffer ist schlimmer als ein sichtbarer Fehler.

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
- **Umsortieren:** Ein Feature darf nicht vor ein Feature geschoben werden, dessen Namen in seinen Referenzen vorkommt (`Name.features`). Das lässt sich prüfen, ohne etwas auszuwerten.
- **Unterdrücken** wirkt für die Referenzen dahinter wie ein Feature, das nichts erzeugt. **Löschen** hinterlässt Referenzen, die der Anwender reparieren muss.

## Offene Fragen

- **Patterns und Mirror:** Ohne Instanz im Namen tragen alle Kopien denselben Namen wie das Original. Die Kopien liegen auf verschiedenen Surfaces, also lassen sie sich nicht als Stücke zählen. Vermutlich gehört die Instanz in den Namen.
- **Gleichnamige Faces auf verschiedenen Surfaces**, z. B. wenn ein Draft die Stücke unterschiedlich neigt: In welchem Parameterraum gezählt wird.
- **Index:** ob ein Zustand einen [Cache](cache.md) von Name zu Objekten bekommt, statt bei jeder Referenz alle Objekte zu durchlaufen.
- **Kompression** langer Namen, z. B. ein Token „wie Name k in einer Tabelle“. Erst später und optional.
- Die Klassen des Feature-Layers (Bauteil, Feature, Referenz) sind noch nicht definiert.
- Wie Ursprung und x-Achse eines Sketches auf einem Face bestimmt werden, sodass sie Änderungen am Face überdauern.
