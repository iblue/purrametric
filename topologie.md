# Topologie

Die Topologie beschreibt, wie die Teile eines Modells zusammenhängen. Sie beschreibt nicht die Form. Die Form drückt sich durch die Geometrie aus.

## Hierarchie

```
Body
 └─ Island
     └─ Shell
         └─ Face
             └─ Loop
                 └─ Lane
                     └─ Edge
                         └─ Vertex
```

| Objekt | Bedeutung |
|---|---|
| Body | Das Objekt, mit dem der Anwender arbeitet. Besteht aus einem oder mehreren Islands. |
| Island | Ein zusammenhängendes Stück des Bodys. Hat genau eine äußere Shell und beliebig viele innere Shells (Hohlräume). |
| Shell | Eine zusammenhängende Menge von Faces. Geschlossen, wenn jede Edge genau zwei Lanes hat, sonst offen. |
| Face | Ein begrenztes Stück einer Fläche. Hat eine äußere und beliebig viele innere Loops (Löcher). |
| Loop | Ein geschlossener Rand eines Faces, gebildet aus einer Folge von Lanes. |
| Lane | Eine Edge, wie sie in einem bestimmten Loop durchlaufen wird, inklusive Richtung. |
| Edge | Eine Kante. Wird von einer oder zwei Lanes verwendet. |
| Vertex | Ein Endpunkt einer Edge. |

## Zuordnung zur Geometrie

| Topologie | Geometrie |
|---|---|
| Face | Surface |
| Edge | Curve |
| Lane | PCurve (Kurve im Parameterraum der Surface, optional) |
| Vertex | Point |

## Nur mannigfaltige Solids und Sheets

Der Kernel unterstützt nur mannigfaltige Topologie, das heißt keine Wire Bodies o.ä. Eine Edge wird von höchstens zwei Lanes verwendet. Es können nicht drei oder mehr Faces an eine Edge grenzen. Nicht-mannigfaltige Fälle (z. B. drei Faces an einer Edge), Wire Bodies und gemischte Bodies werden nicht unterstützt.

Body-Typen:

- Solid: Die Shells begrenzen Material. Alle Shells sind geschlossen, jede Edge hat genau zwei Lanes.
- Sheet: Kein Material, die Faces haben keine Dicke und auf beiden Seiten leeren Raum. Shells sind offen oder geschlossen. Edges am Rand einer offenen Shell haben genau eine Lane.

Ein geschlossenes Sheet (z. B. ein Torus als Fläche) kann dieselbe Topologie haben wie ein Solid. Der Unterschied liegt nur darin, ob die Shell Material umschließt oder leeren Raum. Geschlossene Sheets entstehen z. B. bei der Flächenmodellierung, bevor sie zu einem Solid gefüllt werden, beim Import oder als Ausgangspunkt zum Aufdicken.

Konvention für Sheets: Ein Sheet-Body hat ein Island pro zusammenhängender Fläche. Jedes Island hat genau eine Shell, offen oder geschlossen, und keine inneren Shells. Da ein Sheet kein Volumen hat, ist das Island hier nur ein Behälter für die Shell.

Folge für Operationen auf mehreren Sheets: Treffen sich z. B. drei Sheets an einer gemeinsamen Kante (Y- oder T-förmiger Querschnitt), können sie nicht als ein Sheet-Body mit gemeinsamer Edge dargestellt werden, weil diese Edge drei Lanes hätte. Jedes Sheet hat dann seine eigene Edge, und die Edges liegen geometrisch aufeinander. Operationen wie Aufdicken nehmen deshalb Listen von Sheets entgegen und erkennen gemeinsame Kanten geometrisch innerhalb der Toleranz. Das Ergebnis solcher Operationen ist wieder mannigfaltig.

## Beide Lanes einer Edge im selben Face

Die zwei Lanes einer Edge dürfen zum selben Face und sogar zum selben Loop gehören. Das passiert zum Beispiel, wenn eine Kurve in ein Face eingeprägt wird (Imprint) und mitten im Face endet. Die Edge liegt dann als Schlitz im Face, und der Loop läuft auf der einen Seite hin und auf der anderen zurück. Die Topologie bleibt mannigfaltig, weil die Edge genau zwei Lanes hat.

## Projektion ohne Imprint

Wird eine Kurve auf Faces projiziert, ohne sie einzuprägen, ist das Ergebnis ein `Curve`-Objekt und kein Body. Dadurch kommt der Kernel ohne Wire Bodies aus.

## Speicherung und Verweise

Die Topologie kommt ohne Zeiger und ohne verkettete Listen aus.

- Alle Objekte eines Bodys liegen in Arrays, eines pro Typ (Arena). Ein Verweis ist der Index in dieses Array, verpackt in einen eigenen ID-Typ pro Objektart (`FaceId`, `EdgeId`, …). Intern ist jede ID ein `u32`. Der eigene Typ verhindert, dass z. B. eine `FaceId` als `ShellId` verwendet wird.
- IDs gelten nur innerhalb ihres Bodys. Wer eine ID hat, hat immer auch den Body, deshalb speichert kein Objekt einen Verweis auf seinen Body.
- Verweise nach unten sind geordnete Arrays (z. B. `loop.lanes`). Vorgänger und Nachfolger einer Lane ergeben sich aus ihrer Position im Loop. Die Position wird nicht gespeichert, sondern bei Bedarf gesucht.
- Verweise nach oben sind einzelne IDs (z. B. `lane.loop`). Damit ist jedes Objekt in wenigen Schritten von jedem anderen erreichbar.
- Jede Beziehung wird in beide Richtungen gespeichert und darf nur über Methoden des Bodys geändert werden, die beide Richtungen gemeinsam pflegen.
- Neue Objekte werden immer hinten angehängt. Gelöschte Plätze bleiben leer, ihre IDs werden nicht wiederverwendet. Innerhalb einer Operation bleiben IDs daher stabil. Am Ende einer Operation kann der Body verdichtet werden (`compact`), dabei werden alle IDs neu vergeben.
- Für Verweise, die eine Operation überdauern müssen (z. B. eine vom Anwender ausgewählte Edge), werden keine IDs verwendet, sondern Namen (Topological Naming, noch nicht spezifiziert).

### Arenas zentral im Body

Alle Arenas liegen direkt im Body, nicht bei den jeweiligen Eltern (z. B. die Loops nicht im Face).

Begründung:

- Edges und Vertices haben keinen eindeutigen Elternteil (eine Edge gehört zu zwei Faces, ein Vertex zu vielen Edges). Sie müssten ohnehin zentral liegen, ein reiner Baum ist nicht möglich.
- Eine ID ist eine einzelne Zahl und ändert sich nicht, wenn das Objekt den Elternteil wechselt. Topologie-Operationen hängen ständig um (Face teilen, Faces verschmelzen, Shells zwischen Islands verschieben). Bei Arrays in den Eltern wären IDs Pfade (z. B. Face 3, Loop 1, Lane 2), die sich bei jedem Umhängen ändern und überall nachgezogen werden müssten.
- Alle Objekte eines Typs lassen sich direkt durchlaufen.
- Kopieren und Speichern eines Bodys bedeutet, seine Arenas zu kopieren.

Verworfene Alternative: Arrays bei den direkten Eltern. Vorteil wäre, dass Löschen automatisch rekursiv ist und Kinder im Speicher beieinander liegen. Die Nachteile (Pfad-IDs, Umnummerieren beim Umhängen, Mischform für Edges und Vertices) betreffen aber jede Operation.

### Löschen

Objekte werden nie direkt aus einer Arena gelöscht, sondern nur über Methoden des Bodys, die kaskadierend löschen:

- Ein Face löscht seine Loops, ein Loop seine Lanes.
- Eine Lane trägt sich beim Löschen aus `edge.lanes` aus.
- Edges ohne Lanes und Vertices ohne Edges werden entfernt.

Nach jedem Löschen ist der Body konsistent. Insbesondere gilt die Invariante: Von keinem Objekt des Bodys aus ist ein gelöschtes Objekt erreichbar. Ein Zugriff auf eine gelöschte ID ist ein Fehler und bricht sofort ab, statt still auf ein falsches Objekt zu zeigen.

Eine Prüffunktion nach jeder Operation testet, dass jedes Objekt in den Arenas von den Islands aus erreichbar ist. Damit fallen Fehler in den Kaskaden auf.


### Zugriff

Es gibt keinen globalen Zustand. Operationen bekommen ihre Bodies als Parameter und liefern einen neuen Body zurück, z. B. `boolean(Body a, Body b, BoolOp op) -> Body`.

| Was | Lesen | Schreiben |
|---|---|---|
| Arenas des Bodys | überall, z. B. `body.faces.get(f)` | nur innerhalb des Topologie-Moduls (`insert`, `remove`) |
| Attribute der Topologie-Objekte | überall, über Getter (z. B. `face.loops`) | nur innerhalb des Topologie-Moduls |
| Änderungen der Topologie | – | nur über Methoden des Bodys (z. B. `add_face`, `remove_face`), die beide Richtungen jeder Beziehung pflegen und kaskadierend löschen |

Operationen außerhalb des Topologie-Moduls (z. B. Boolean, Verrundung) können Verweise damit nicht direkt verändern. Die Konsistenz wird an einer einzigen Stelle garantiert.

## Klassen

Notation: `T?` ist ein optionaler Wert vom Typ `T`, kann also `T` oder `None` bzw `NULL` sein. Also "kein Wert". `Arena<I, T>` ist ein Array von `T`, das über IDs vom Typ `I` adressiert wird, eine generische Klasse, siehe weiter unten.

Die Geometrie-Klassen `Surface`, `Curve`, `PCurve` und `Point` werden hier nicht spezifiziert. Siehe dazu das entsprechende Dokument (FIXME: Wenn Dokument vorhanden, hier verlinken).

### IDs

Wir verwenden für jede Art ID einen eigenen Typen um Verwechselungsfehler wie das ansprechen einer Shell über eine Face-ID zu verhindern.

```
class VertexId
  u32 index
end

class EdgeId
  u32 index
end

class LaneId
  u32 index
end

class LoopId
  u32 index
end

class FaceId
  u32 index
end

class ShellId
  u32 index
end

class IslandId
  u32 index
end
```

### Arena

Eine Instanzen-Klasse, in Programmiersprachen, die das nicht können, also eine Klasse pro ID-Typ (VertexArena mit VertexId, EdgeArena mit EdgeId usw.)

```
class Arena<I, T>
  T? items[]   # Index = ID. Gelöschte Plätze sind leer (also NULL/None/nil)
  u32 live     # Anzahl belegter Plätze (u32 hier, weil IDs auch u32 sind, dementsprechend größer sinnlos)

  def insert(T item) -> I
    # Hängt item hinten an und gibt seine ID zurück
  end

  def remove(I id) -> T
    # Leert den Platz von id und gibt das Objekt zurück. Die ID wird nicht wiederverwendet.
  end

  def get(I id) -> T
    # Gibt das Objekt zu id zurück. Fehler, wenn der Platz leer ist.
  end

  def compact -> I?[]
    # Entfernt die leeren Plätze. Gibt die Zuordnung alte ID → neue ID zurück (leer für gelöschte Objekte).
  end
end
```

### Body

```
enum BodyKind
  Solid   # Die Shells begrenzen Material, alle sind geschlossen
  Sheet   # Kein Material, die Shells sind offen oder geschlossen (z.B. Sheet einer Kugel, das durch Aufdicken zu einer Hohlkugel wird)
end

class Body
  BodyKind kind
  Arena<IslandId, Island> islands
  Arena<ShellId, Shell> shells
  Arena<FaceId, Face> faces
  Arena<LoopId, Loop> loops
  Arena<LaneId, Lane> lanes
  Arena<EdgeId, Edge> edges
  Arena<VertexId, Vertex> vertices
end
```

### Island

```
class Island
  ShellId shells[]   # Die erste ist die äußere Shell, alle weiteren begrenzen Hohlräume
end
```

Ein Island speichert keinen Verweis auf seinen Body (siehe oben).

Zum Namen: Ein Body kann aus mehreren getrennten Stücken bestehen, wie eine Inselgruppe aus Inseln. Ein Hohlraum ist dann wie ein See auf der Insel.

### Shell

```
class Shell
  IslandId island
  FaceId faces[]   # Ohne Reihenfolge
  bool closed      # true, wenn jede Edge der Shell genau zwei Lanes hat
end
```

### Face

```
class Face
  ShellId shell
  LoopId loops[]    # Ohne festgelegte Reihenfolge, siehe unten
  Surface surface
  bool sense        # true: Die Normale des Faces zeigt in Richtung der Flächennormale, false: entgegengesetzt
end
```

Die Normale des Faces zeigt bei einem Solid aus dem Material heraus. Weil periodische Flächen keine Naht-Edges haben, gibt es nicht immer einen äußeren Loop (z. B. hat der Mantel eines Zylinders zwei gleichwertige Loops). Deshalb legt die Reihenfolge von `loops` nicht fest, welcher Loop außen ist.

### Loop

```
class Loop
  FaceId face
  LaneId lanes[]   # In Durchlaufrichtung, die letzte Lane schließt an die erste an
end
```

Die Durchlaufrichtung ist so gewählt, dass das Face links liegt, wenn man von der Seite, in die die Normale des Faces zeigt, auf den Loop schaut.

### Lane

```
class Lane
  LoopId loop
  EdgeId edge
  bool sense      # true: Die Lane läuft in Richtung der Edge, false: entgegengesetzt
  PCurve pcurve   # Die Edge im Parameterraum der Surface des Faces
end
```

Die Partner-Lane (die andere Lane derselben Edge) wird nicht gespeichert, sondern über `edge.lanes` ermittelt.

Zum Namen: Eine Edge ist wie eine Straße mit zwei Fahrspuren (Lanes), die in entgegengesetzter Richtung befahren werden. Jede Lane gehört zu dem Face auf ihrer Seite.

### Edge

```
class Edge
  LaneId lanes[]       # 1 Eintrag (Rand eines Sheets) oder 2 Einträge
  VertexId? start      # Leer bei einer Ring-Edge
  VertexId? end        # Leer bei einer Ring-Edge
  Curve curve
  f64 t0               # Parameter von curve am Anfang der Edge
  f64 t1               # Parameter von curve am Ende der Edge, t0 < t1
end
```

Die Edge läuft immer in Richtung steigender Parameter ihrer Kurve. Bei einer Ring-Edge sind `start` und `end` beide leer.

### Vertex

```
class Vertex
  EdgeId edges[]   # Alle Edges, die hier beginnen oder enden, ohne Reihenfolge
  Point point
end
```

## Offene Fragen zu den Klassen

- Gehört die Geometrie (`Surface`, `Curve`, `PCurve`) dem Topologie-Objekt allein, oder kann sie von mehreren Objekten gemeinsam genutzt werden?
- Ist die PCurve an jeder Lane Pflicht oder optional?
- Toleranzen an Vertex und Edge sind noch nicht festgelegt.
- Die Methoden des Bodys, die die Topologie ändern, sind noch nicht festgelegt.

## Beispiele

Zum besseren Verständnis einige Beispiele verschiedener Topologien mit diversen Grundkörpern.

Periodische Flächen (Zylinder, Kegel, Kugel, Torus) werden ohne Naht-Edges modelliert (siehe [Keine Naht-Edges bei periodischen Flächen](#keine-naht-edges-bei-periodischen-flachen)).

Zur Kontrolle der Gültigkeit einer dient die Euler-Formel V − E + F = 2 − 2g. Dabei ist V die Anzahl der Vertices, E die Anzahl der Edges, F die Anzahl der Faces und g die Anzahl der Löcher, die durch den Körper hindurchgehen (Genus, z. B. 0 für Würfel und Zylinder, 1 für Torus). Die Formel gilt für eine geschlossene Shell, deren Faces jeweils genau einen Loop haben und keine Löcher besitzen. Das trifft auf den Würfel zu, nicht auf Körper mit Ring-Edges oder Faces ohne Loop.

### Würfel

```
1 Body
1 Island
1 Shell
6 Faces    (je eine Plane)
6 Loops    (je Face einer, aus 4 Lanes)
24 Lanes   (jede Edge hat 2)
12 Edges   (je eine Line)
8 Vertices
```

Keine Sonderfälle: Jede Edge trennt zwei verschiedene Faces und hat zwei Vertices. V − E + F = 8 − 12 + 6 = 2.

### Zylinder

```
1 Body
1 Island
1 Shell
3 Faces    (Mantel: Cylinder, 2 Deckel: Plane)
4 Loops    (Mantel: 2, Deckel: je 1, jeder aus 1 Lane)
4 Lanes
2 Edges    (2 Kreise, geschlossen, ohne Vertex)
0 Vertices
```

Keine künstliche Edge, dafür braucht man Edges ohne Vertex (Ring-Edges) und ein Face mit mehreren Loops, die nicht „äußerer Rand + Loch“ sind.

### Torus

```
1 Body
1 Island
1 Shell
1 Face     (Torus)
0 Loops
0 Lanes
0 Edges
0 Vertices
```

Das Face hat keinen Rand.

### Kugel

```
1 Body
1 Island
1 Shell
1 Face     (Sphere)
0 Loops
0 Lanes
0 Edges
0 Vertices
```

### Hohler Würfel

Ein Würfel mit einem würfelförmigen Hohlraum in der Mitte.

```
1 Body
1 Island
2 Shells   (außen + innen, die innere begrenzt den Hohlraum)
12 Faces   (je Shell 6, jeweils eine Plane)
12 Loops   (je Face einer, aus 4 Lanes)
48 Lanes
24 Edges   (je Shell 12, jeweils eine Line)
16 Vertices
```

Der Hohlraum ist kein eigenes Island, sondern eine innere Shell desselben Islands.

### Zylinder, von einem Zylinder zerteilt

Ein Zylinder mit Radius r wird von einem quer dazu liegenden, dickeren Zylinder mit Radius R > r abgezogen. Der dicke Zylinder trennt den dünnen in der Mitte vollständig durch. Es bleiben zwei Hälften übrig, deren Enden die hohle Form des dicken Zylinders haben.

```
1 Body
2 Islands  (linke + rechte Hälfte)
2 Shells   (je Island 1)
6 Faces    (je Hälfte: 1 Deckel als Plane, 1 Mantel als Cylinder, 1 Schnittfläche als Cylinder des dicken Zylinders)
8 Loops    (je Hälfte: Deckel 1, Mantel 2, Schnittfläche 1, jeder aus 1 Lane)
8 Lanes
4 Edges    (je Hälfte: 1 Kreis am Deckel, 1 geschlossene Schnittkurve der beiden Zylinder, beide ohne Vertex)
0 Vertices
```

Ein Body kann also aus mehreren getrennten Islands bestehen. Die Schnittkurve ist eine geschlossene Raumkurve ohne Ecken und daher eine Ring-Edge ohne Vertex.

## Keine Naht-Edges bei periodischen Flächen

Periodische Flächen werden ohne Naht-Edges modelliert. Die gespeicherte Topologie enthält nur echte Kanten. Daraus folgt:

- Edges ohne Vertex (Ring-Edges) sind erlaubt, z. B. die Kreise eines Zylinders.
- Faces ohne Loop sind erlaubt, z. B. bei Kugel und Torus.
- Ein Face kann mehrere Loops haben, die nicht „äußerer Rand + Loch“ sind, z. B. der Mantel eines Zylinders.


Begründung: Mit Naht sind die einfachen Algorithmen (Tessellierung, Punkt-im-Face-Test) leichter zu bauen, die schwierigen (Booleans, Verrundungen, Faces vereinfachen, Topological Naming) aber deutlich aufwendiger, weil sie Nähte überall erkennen und behandeln müssen. Beide Varianten können dieselben Körper darstellen, aber nur ohne Naht ist die Topologie eindeutig: Dieselbe Form ergibt immer dieselbe Topologie, unabhängig von der Parametrisierung. Die Sonderfälle periodischer Flächen werden einmal zentral gekapselt statt über alle Modellierungsoperationen verstreut.
