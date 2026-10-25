# Topologie

Die Topologie beschreibt, wie die Teile eines Modells zusammenhängen. Sie beschreibt nicht die Form. Die Form drückt sich durch die Geometrie aus.

## Hierarchie

```
World
 └─ Body
     └─ Shell
         └─ Face ────────────────────── Surface
             └─ Loop
                 └─ Lane ────────────── PCurve
                     └─ Edge ────────── Curve
                         └─ Vertex ──── Point
```

| Objekt | Bedeutung |
|---|---|
| World | Alle Topologie eines Zustands: die Arenas aller Objekte, eine Familie von IDs. Der Wert, auf dem Operationen arbeiten und von dem jedes Feature eine Version hinterlässt. |
| Body | Das Objekt, mit dem der Anwender arbeitet: ein zusammenhängendes Stück, Solid oder Sheet. Hat genau eine äußere Shell und beliebig viele innere Shells (Hohlräume). |
| Shell | Eine zusammenhängende Menge von Faces. Geschlossen, wenn jede Edge genau zwei Lanes hat, sonst offen. |
| Face | Ein begrenztes Stück einer Fläche, begrenzt von null oder mehr Loops. Welcher Teil der Fläche zum Face gehört, ergibt sich aus der Richtung der Loops: Das Face liegt links von jedem Loop. Auf welcher Seite des Faces Material liegt, ergibt sich aus `facing`. |
| Loop | Ein geschlossener Rand eines Faces, gebildet aus einer Folge von Lanes. |
| Lane | Eine Edge, wie sie in einem bestimmten Loop durchlaufen wird, inklusive Richtung. |
| Edge | Eine Kante. Wird von einer oder zwei Lanes verwendet. |
| Vertex | Ein Endpunkt einer Edge. |

## Zuordnung zur Geometrie

| Topologie | Geometrie |
|---|---|
| Face | Surface |
| Edge | Curve |
| Lane | PCurve (Kurve im Parameterraum der Surface des Faces) |
| Vertex | Point |

Jede Lane hat eine PCurve, ohne Ausnahme. Punkt-im-Face-Test, Tessellierung, Schnitte und Massenberechnung arbeiten im Parameterraum der Surface und brauchen dafür den Rand des Faces als Kurven in (u, v).

Geometrie ist unveränderlich und kann von mehreren Objekten gemeinsam verwendet werden (siehe [Unveränderlich und geteilt](geometrie.md#unveranderlich-und-geteilt)).

Die Lane speichert ihre PCurve. Welche Richtung und welchen Parameter die PCurve relativ zur Curve der Edge hat, steht in [Geometrie](geometrie.md#parametrisierung-der-pcurve).

## Nur mannigfaltige Solids und Sheets

Der Kernel unterstützt nur mannigfaltige Topologie, das heißt keine Wire Bodies o.ä. Eine Edge wird von höchstens zwei Lanes verwendet. Auch Sketches sind keine Wire Bodies, sondern ein eigenes Modell (siehe [Verworfene Alternativen im Sketch](sketch.md#verworfene-alternativen)). Es können nicht drei oder mehr Faces an eine Edge grenzen. Nicht-mannigfaltige Fälle (z. B. drei Faces an einer Edge), Wire Bodies und gemischte Bodies werden nicht unterstützt.

Body-Typen:

- Solid: Die Shells begrenzen Material. Alle Shells sind geschlossen, jede Edge hat genau zwei Lanes.
- Sheet: Kein Material, die Faces haben keine Dicke und auf beiden Seiten leeren Raum. Shells sind offen oder geschlossen. Edges am Rand einer offenen Shell haben genau eine Lane.

Ein geschlossenes Sheet (z. B. ein Torus als Fläche) kann dieselbe Topologie haben wie ein Solid. Der Unterschied liegt nur darin, ob die Shell Material umschließt oder leeren Raum. Geschlossene Sheets entstehen z. B. bei der Flächenmodellierung, bevor sie zu einem Solid gefüllt werden, beim Import oder als Ausgangspunkt zum Aufdicken.

Konvention für Sheets: Ein Sheet-Body ist eine zusammenhängende Fläche und hat genau eine Shell, offen oder geschlossen, und keine inneren Shells. Zwei getrennte Flächen sind zwei Bodies.

Folge für Operationen auf mehreren Sheets: Treffen sich z. B. drei Sheets an einer gemeinsamen Kante (Y- oder T-förmiger Querschnitt), können sie nicht als ein Sheet-Body mit gemeinsamer Edge dargestellt werden, weil diese Edge drei Lanes hätte. Jedes Sheet hat dann seine eigene Edge, und die Edges liegen geometrisch aufeinander. Operationen wie Aufdicken nehmen deshalb Listen von Sheets entgegen und erkennen gemeinsame Kanten geometrisch innerhalb der Toleranz. Das Ergebnis solcher Operationen ist wieder mannigfaltig.

## Beide Lanes einer Edge im selben Face

Die zwei Lanes einer Edge dürfen zum selben Face und sogar zum selben Loop gehören. Das passiert zum Beispiel, wenn eine Kurve in ein Face eingeprägt wird (Imprint) und mitten im Face endet. Die Edge liegt dann als Schlitz im Face, und der Loop läuft auf der einen Seite hin und auf der anderen zurück. Die Topologie bleibt mannigfaltig, weil die Edge genau zwei Lanes hat.

## Projektion ohne Imprint

Wird eine Kurve auf Faces projiziert, ohne sie einzuprägen, ist das Ergebnis ein `Curve`-Objekt und kein Body, nämlich eine [Kurve auf Fläche](geometrie.md#kurve-auf-flache) je getroffenem Face. Dadurch kommt der Kernel ohne Wire Bodies aus.

## Topologische Entscheidungen sind kombinatorisch

Topologische Entscheidungen werden nie aus Zahlen abgeleitet, sondern nur aus der Struktur: IDs vergleichen, Lanes zählen, Verweisen folgen. Sie sind damit exakt und hängen weder von Rundungsfehlern noch von Toleranzen ab.

Beispiele:

- Ob eine Shell geschlossen ist, entscheidet die Anzahl der Lanes pro Edge, nicht die Frage, ob die Faces geometrisch dicht aneinanderliegen.
- Ob eine Shell eine Außenhülle oder ein Hohlraum ist, steht in der Struktur: Die erste Shell eines Bodys ist die äußere, alle weiteren sind Hohlräume. Wer eine Shell anlegt oder umhängt, gibt ihren Body an und legt fest, ob sie die äußere Shell oder ein Hohlraum ist. Die Topologie rechnet dafür nichts aus (z. B. kein Volumen mit Vorzeichen).

Muss eine Operation eine solche Frage erst geometrisch beantworten (z. B. beim Import, wenn unbekannt ist, welche Shell ein Hohlraum ist), tut sie das selbst mit Werkzeugen aus einer höheren Schicht (z. B. der Massenberechnung) und trägt das Ergebnis in die Topologie ein.

## Speicherung und Verweise

Die Topologie kommt ohne Pointer und ohne verkettete Listen aus.

- Alle Objekte einer World liegen in Arrays, eines pro Typ (Arena). Ein Verweis ist der Index in dieses Array, verpackt in einen eigenen ID-Typ pro Objektart (`FaceId`, `EdgeId`, …). Intern ist jede ID ein `u32`, das `index + 1` speichert (siehe [IDs](#ids)). Der eigene Typ verhindert, dass z. B. eine `FaceId` als `ShellId` verwendet wird.
- IDs gelten nur innerhalb ihrer World, dort aber über alle Bodies hinweg: Eine `FaceId` bezeichnet ein Face des Zustands, ohne dass man den Body dazu wissen muss. Wer eine ID hat, hat immer auch die World, deshalb speichert kein Objekt einen Verweis auf seine World. Ein solcher Verweis vom Inhalt auf seinen Behälter wäre ein zyklischer Verweis und müsste beim Kopieren überall umgeschrieben werden. Für bequemen Zugriff gibt es stattdessen [Handles](#handles).
- Verweise nach unten sind geordnete Arrays (z. B. `loop.lanes`), kurz und bis zu einer Konstante im Objekt selbst statt auf dem Heap (siehe [Konstanten](#konstanten)). Vorgänger und Nachfolger einer Lane ergeben sich aus ihrer Position im Loop. Die Position wird nicht gespeichert, sondern bei Bedarf gesucht. Die eine Ausnahme ist Shell → Face, siehe [Shell](#shell).
- Verweise nach oben sind einzelne IDs (z. B. `lane.loop`). Damit ist jedes Objekt in wenigen Schritten von jedem anderen erreichbar.
- Jede Beziehung wird in beide Richtungen gespeichert und darf nur über Methoden der World geändert werden, die beide Richtungen gemeinsam pflegen.
- Neue Objekte werden immer hinten angehängt. Gelöschte Plätze bleiben leer, ihre IDs werden nicht wiederverwendet, auch nicht in anderen Versionen der World: Zwei Versionen derselben Basis vergeben nie dieselbe ID (siehe [Arena](arena.md#anhangen)). IDs bleiben daher stabil, und eine ID aus einer anderen Version zeigt nie still auf ein falsches Objekt. Eine World kann verdichtet werden (`compact`). Das ergibt eine neue World, in der alle IDs neu vergeben sind. Weil sie danach nichts mehr mit anderen Versionen teilt, ist das nur sinnvoll, wenn keine alten Versionen mehr gebraucht werden, z. B. beim Speichern (siehe [Arena](arena.md#compact)).
- Für Verweise, die eine Operation überdauern müssen (z. B. eine vom Anwender ausgewählte Edge), werden keine IDs verwendet, sondern Namen (siehe [Namen](#namen)).

### Arenas zentral in der World

Alle Arenas liegen direkt in der World, nicht bei den jeweiligen Eltern (z. B. die Loops nicht im Face, die Faces nicht im Body).

Begründung:

- Edges und Vertices haben keinen eindeutigen Elternteil (eine Edge gehört zu zwei Faces, ein Vertex zu vielen Edges). Sie müssten ohnehin zentral liegen, ein reiner Baum ist nicht möglich.
- Eine ID ist eine einzelne Zahl und ändert sich nicht, wenn das Objekt den Elternteil wechselt. Topologie-Operationen hängen ständig um (Face teilen, Faces verschmelzen, Shells zwischen Bodies verschieben). Bei Arrays in den Eltern wären IDs Pfade (z. B. Face 3, Loop 1, Lane 2), die sich bei jedem Umhängen ändern und überall nachgezogen werden müssten.
- Alle Objekte eines Typs lassen sich direkt durchlaufen.
- Kopieren einer World bedeutet, ihre Arenas zu klonen. Das kostet O(1), unveränderte Teile werden geteilt (siehe [Arena](arena.md)).

Dass auch die Bodies in der World liegen statt jeder Body in eigenen Arenas, hat dieselben Gründe eine Ebene höher:

- Ein Cut, der ein Teil durchtrennt, legt einen zweiten Body an und hängt Shells um. Mit eigenen Arenas pro Body müssten die Objekte des zweiten Stücks in neue Arenas kopiert werden.
- Ein Boolean übernimmt Faces des Werkzeugs ins Ergebnis, indem er ihre Shell umhängt. Sie behalten ihre ID, und `Arena.diff` meldet sie als verändert, nicht als gelöscht und neu. Mit eigenen Arenas müssten sie in der Familie des Ziels neu angelegt werden.
- Eine Familie pro Zustand: IDs sind im ganzen Zustand eindeutig, das [Naming](naming.md#index) braucht einen Index statt einen pro Body, und `Located` braucht keinen Body-Index.

Verworfene Alternativen:

- **Arrays bei den direkten Eltern.** Vorteil wäre, dass Löschen automatisch rekursiv ist und Kinder im Speicher beieinander liegen. Die Nachteile (Pfad-IDs, Umnummerieren beim Umhängen, Mischform für Edges und Vertices) betreffen aber jede Operation.
- **Eigene Arenas pro Body, Stücke als „Islands“ darin.** Die Kopien beim Trennen und im Boolean wären billig (einstellige Prozent eines Booleans, weil Geometrie und Namen geteilt bleiben und nur Datensätze kopiert werden), aber die Struktur nicht: ein Konzept für Stücke, das am Ruhepunkt nie mehr als ein Exemplar hat, ein Trennschritt nach jedem Feature, ein Index pro Body. Der Preis der World ist, dass ein Body kein eigenständiger Wert ist, sondern eine ID in der World; der Wert ist die World, und das ist, was ein Zustand ohnehin ist.

### Anlegen

Neue Objekte werden über Methoden der World angelegt, von unten nach oben: erst Bodies und Shells, dann Vertices, dann Edges, zuletzt Faces mit ihren Loops und Lanes. Jede Methode trägt jede Beziehung in beide Richtungen ein, z. B. trägt `add_edge!` die neue Edge bei ihren Vertices ein und `add_face!` jede neue Lane bei ihrer Edge. Ein Face entsteht mit seinen Loops und Lanes in einem Schritt, weil ein Face ohne Loops eine andere Fläche bedeutet (die ganze Surface) und eine Lane ohne Loop nicht existieren kann.

Edges ohne Lanes und Vertices ohne Edges sind dabei erlaubte Zwischenzustände (siehe [Invarianten](#invarianten)). Ein eigener Builder, der alles sammelt und erst am Ende einträgt, ist deshalb nicht nötig.

Die Signaturen stehen unter [World](#world).

### Invarianten

Die Invarianten der Topologie gelten auf zwei Ebenen:

| Art | Beispiele | Gilt |
|---|---|---|
| Lokal | Jede Beziehung ist in beide Richtungen eingetragen. Kein Verweis zeigt auf ein gelöschtes Objekt. Eine Edge hat höchstens zwei Lanes. In einem Loop endet jede Lane an dem Vertex, an dem die nächste beginnt. | nach jeder Methode der World |
| Global | Jede Edge hat eine oder zwei Lanes, jeder Vertex mindestens eine Edge. Hat eine Edge zwei Lanes, ist eine `Along` und eine `Against`. Die Shells eines Solids sind geschlossen. Für jede Shell gilt die [Euler-Poincaré-Formel](#euler-poincare). Jeder Body, jedes Face, jede Edge und jeder Vertex hat einen Namen. Jede Shell hat Faces. Jedes Objekt ist von den Bodies aus erreichbar. | am Ende jeder Operation, geprüft mit `check_topology` |

Die lokalen Invarianten hält jede Methode selbst ein. Ein Verstoß ist ein Bug: Die Methode bricht ab (`Bug.raise` mit `LocalInvariant`), und die [Fehlergrenze](fehler.md#die-grenze) fängt den Abbruch am Feature, wie bei einem Zugriff auf eine gelöschte ID. Die globalen Invarianten kann keine Operation zwischendurch einhalten: Beim Anlegen gibt es Edges, deren Faces noch fehlen, und ein Boolean hat mitten im Ablauf offene Shells. Sie gelten erst für das Ergebnis.

**Entscheidung:** Solange der Kernel in der Entwicklung ist, prüft `check_topology` vollständig, O(World), nach jeder Operation. Das kostet bei 20.000 Faces etwa 5 bis 20 ms pro Operation und bei einer Regenerierung über 300 Features Sekunden, und das ist in dieser Phase gewollt: Jeder Fehler fällt an der Operation auf, die ihn macht. Später wird gelockert, ohne die Schnittstelle zu ändern: am Ende jedes Features eine Prüfung über [`Arena.diff`](arena.md#vergleichen) in O(Änderungen), für neue und geänderte Objekte (Lanes pro Edge, `Along` und `Against`, Edges pro Vertex, Namen, Erreichbarkeit nach oben: Face → Shell → Body lebt) und für gelöschte Objekte (ihre Kinder sind gelöscht oder umgehängt); unveränderte Objekte haben unveränderte Eltern und Kinder und bleiben per Induktion gültig. Die vollständige Prüfung bleibt dann für Debug-Build, Import und `deep_check` auf Anforderung.

### Euler-Poincaré

Die klassische Form V − E + F − R = 2 (S − G) setzt voraus, dass jedes Face eine Scheibe ist, ggf. mit Löchern (R innere Loops). Ohne [Naht-Edges](#keine-naht-edges-bei-periodischen-flachen) gilt das nicht: Der Mantel eines Zylinders ist ein Ring mit zwei Loops, Kugel und Torus sind ein Face ohne Loop, und Ring-Edges haben keinen Vertex. Deshalb gilt die Formel in allgemeiner Form, pro Shell:

V − E + Σ_f (2 − L_f − 2 g_f) = 2 − 2 G − B

| Größe | Bedeutung |
|---|---|
| V | Vertices der Shell |
| E | Edges der Shell mit Vertices. Ring-Edges zählen nicht. |
| L_f | Loops des Face f |
| g_f | Genus des Face f, siehe unten |
| G | Genus der Shell: die Anzahl der Löcher, die durch sie hindurchgehen, z. B. 0 für Würfel und Zylinder, 1 für Torus und Rohr |
| B | Anzahl der Ränder: 0 bei einer geschlossenen Shell; bei einem Sheet die geschlossenen Ketten aus Edges mit nur einer Lane (eine Ring-Edge mit einer Lane ist eine Kette für sich) |

Woher die Summanden kommen: Die Euler-Charakteristik ist die Summe über die offenen Stücke, aus denen eine Fläche besteht. Ein Vertex trägt 1 bei, eine Edge zwischen zwei Vertices −1 (eine offene Strecke), eine Ring-Edge 0 (ein Kreis), das Innere eines Face 2 − 2 g_f − L_f (eine Fläche vom Genus g_f mit L_f Rändern). Bei Faces, die Scheiben sind, ergibt das die klassische Form.

**Genus eines Face.** g_f ist 0, außer die Surface ist in beiden Richtungen periodisch (`Surface.periods` liefert zwei Perioden, z. B. der Torus, nicht der Spindeltorus). Dort ist g_f = 1, wenn kein Loop des Face um die Fläche windet (`Loop.winding` ist für alle (0, 0)), sonst 0: Der ganze Torus und ein Torus mit einem Loch haben Genus 1, ein Band zwischen zwei Meridianen hat Genus 0. Grund: Auf dem Torus begrenzt jeder geschlossene Loop ohne Windung eine Scheibe, und erst ein Loop, der windet, schneidet den Henkel durch.

**Was `check_topology` prüft.** `Loop.winding` liest die PCurves, ist also nicht rein kombinatorisch. `check_topology` prüft deshalb ohne g_f, mit χ′ = V − E + Σ_f (2 − L_f) + B:

1. **χ′ ist gerade.** Das gilt unabhängig von g_f, weil 2 g_f gerade ist.
2. **χ′ ≤ 2 + 2 T,** mit T der Anzahl der Faces der Shell auf Surfaces, die in beiden Richtungen periodisch sind. Das folgt aus G ≥ 0 und g_f ≤ 1. Bei T = 0, also bei fast allen Shells, ist das genau G = (2 − χ′) / 2 ≥ 0. Für T liest `check_topology` nur `Surface.periods`, eine Eigenschaft der gespeicherten Daten, keine Auswertung.

Ein Verstoß ist `CheckError.EulerPoincare` (siehe [Verzeichnis der Fehler](fehler.md#kernel-bugs)). Die vollständige Formel mit g_f prüft `deep_check` über `Shell.genus`, das auch den Genus für die [Tests](testen.md#snapshot) liefert.

### Löschen

Objekte werden nie direkt aus einer Arena gelöscht, sondern nur über Methoden der World, die kaskadierend löschen:

- Ein Body löscht seine Shells, eine Shell ihre Faces (gefunden über `face.shell`, siehe [Shell](#shell)).
- Ein Face löscht seine Loops, ein Loop seine Lanes.
- Eine Lane trägt sich beim Löschen aus `edge.lanes` aus.
- Edges ohne Lanes und Vertices ohne Edges werden entfernt.

Nach jedem Löschen ist die World konsistent. Insbesondere gilt die Invariante: Von keinem Objekt der World aus ist ein gelöschtes Objekt erreichbar. Ein Zugriff auf eine gelöschte ID ist ein Bug (`InvalidId`, siehe [Kernel-Bugs](fehler.md#kernel-bugs)) und bricht ab, statt still auf ein falsches Objekt zu zeigen.

Die Prüffunktion `check_topology` testet nach jeder Operation, dass jedes Objekt in den Arenas von den Bodies aus erreichbar ist (siehe [Prüfung](schichtenmodell.md#prufung)). Damit fallen Fehler in den Kaskaden auf.

### Namen

Jeder Body, jedes Face, jede Edge und jeder Vertex hat einen Namen für das [Topological Naming](naming.md#namen-an-den-objekten). `Name` liegt in einem eigenen Modul unter der Topologie (siehe [Namen](naming.md#namen)) und ist ein Pointer auf einen geteilten, unveränderlichen Knoten. Die Topologie deutet Namen nicht, sie kopiert sie und baut sie mit den Konstruktoren des Moduls. Die Methoden der World pflegen sie:

- Jedes dieser Objekte trägt einen Namen. Body und Face bekommen ihn beim Anlegen, ohne Namen können sie nicht angelegt werden. Edges und Vertices bekommen ihn am Ende des Features, in dem sie entstehen: vom Feature vorgegeben (z. B. Rand-Edges eines Sheets) oder vom Feature-Layer aus den Namen ihrer Faces gebildet (siehe [Namen an den Objekten](naming.md#namen-an-den-objekten)). Nur innerhalb dieses Features ist `name` einer neuen Edge oder eines neuen Vertex leer. Die Topologie bildet selbst nur `Name.merged`.
- Ein verändertes Objekt behält seinen Namen. Das gilt auch, wenn sich seine Umgebung ändert: Eine Edge behält `Edge(A, B)`, wenn A umbenannt, verschmolzen oder gelöscht wird (Delete Face) oder eine weitere Lane dazukommt (Knit). Ein Name wird nie aus der Umgebung neu berechnet.
- Beim Teilen bekommen alle Stücke den Namen des Originals. Eindeutig macht die Stücke der Feature-Layer am Ende des Features (siehe [Gleichnamige Objekte unterscheiden](naming.md#gleichnamige-objekte-unterscheiden)).
- Beim Verschmelzen bekommt das Ergebnis `Name.merged` aus allen Namen. Die Edges und Vertices der beteiligten Faces behalten ihre Namen.
- Wird ein Objekt aus einem anderen Body übernommen, wandert sein Name mit.

`check_topology` testet, dass am Ende eines Features jedes Face, jede Edge und jeder Vertex einen Namen hat.


### Zugriff

Es gibt keinen globalen Zustand. Die Konstanten der [globalen Genauigkeit](toleranzen.md#globale-genauigkeit) sind unveränderlich und damit kein Zustand.

**Versionen sind unveränderlich, geschrieben wird in eine Arbeitskopie.** Eine World, die ein Zustand ist, wird nie mehr geändert. Ein Feature klont die World seines Eingangszustands (O(1), siehe [Arena](arena.md)) und lässt seine Operationen in den Klon schreiben. Operationen sind deshalb `!`-Methoden der World (als [Extensions](pseudocode.md#extensions)): Sie bekommen IDs, schreiben in die World und geben die IDs der neuen Objekte zurück, z. B. `world.boolean!(BodyId target, BodyId tools[], BoolOp op) -> Result<BooleanResult, BooleanError>`. Der Eingangszustand bleibt unversehrt, egal was in der Arbeitskopie passiert, auch bei einem Abbruch (siehe [Fehler](fehler.md#die-grenze)). Wer eine World außerhalb eines Features behalten will, klont sie, bevor er eine Operation ruft, wie bei `compact` (siehe [Wann verbraucht wird](pseudocode.md#wann-verbraucht-wird)).

**IDs bleiben im Kernel.** Die öffentliche Schnittstelle bezeichnet Objekte mit [Namen](naming.md#namen), nie mit IDs. Öffentlich sind die Feature-Schicht (Bauteil, Features, Referenzen, Zustände), die Auswertung (Tessellierung, Massen, Abstände) und das Bearbeiten von Sketches; sie nehmen Namen an und geben Namen zurück. Operationen und Topologie, die mit IDs arbeiten, sind intern: Ein eigenes Feature, das eine Anwendung beisteuert, ist Code im Kernel und läuft in der Regenerierung. Warum: Eine ID gilt nur in einer Version, neue Objekte bekommen bei jeder Regenerierung andere, und nach `compact` oder einem [Neubau der Familie](naming.md#neubau-der-familie) sind alle anders. Ein Name meint über all das hinweg dasselbe Objekt. Was die Auswertung herausgibt, trägt deshalb Namen, z. B. ein Netz pro Face mit dem Namen des Face und seine Kanten mit den Namen der Edges (siehe [Namen an den Objekten](naming.md#namen-an-den-objekten)).

| Was | Lesen | Schreiben |
|---|---|---|
| Arenas der World | überall, z. B. `world.faces.get(f)` | nur innerhalb des Topologie-Moduls (`insert!`, `remove!`) |
| Attribute der Topologie-Objekte | überall, über Getter (z. B. `face.loops`) | nur innerhalb des Topologie-Moduls |
| Handles | überall, lesende Handles (z. B. `world.lane(l)`) | über schreibende Handles (z. B. `world.lane_mut!(l)`), deren Setter zum Topologie-Modul gehören |
| Änderungen der Topologie | – | nur über Methoden der World (z. B. `add_face!`, `remove_face!`), die beide Richtungen jeder Beziehung pflegen und kaskadierend löschen |

Operationen außerhalb des Topologie-Moduls (z. B. Boolean, Verrundung) können Verweise damit nicht direkt verändern. Die Konsistenz wird an einer einzigen Stelle garantiert.

### Handles

Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen, damit nicht jede Funktion World und ID getrennt bekommt. Gespeichert werden nur IDs, Handles nie.

```
world.lane(l).edge.curve           # statt world.edges.get(world.lanes.get(l).edge).curve
world.lane(l).tangent(t)           # Methode der orientierten Geometrie, siehe Schichtenmodell
world.lane_mut!(l).set_pcurve!(p)
```

| Handle | Zugriff | Regeln |
|---|---|---|
| Lesend, z. B. `LaneRef` | nur lesen | Speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach. |
| Schreibend, z. B. `LaneMut` | lesen und schreiben | Exklusiv: Solange er existiert, gibt es keinen anderen Handle auf diese World. Seine Setter gehören zum Topologie-Modul und halten die World konsistent. |

Es gibt je einen lesenden und einen schreibenden Handle pro Objektart (`BodyRef`, `ShellRef`, `FaceRef`, `LoopRef`, `LaneRef`, `EdgeRef`, `VertexRef` und entsprechend `…Mut`). Dazu kommt der lesende Handle `FaceSpecRef` für ein [geplantes Face](#geplante-faces), den `world.face_spec(spec)` liefert: Er hält die World und eine Reference auf den `FaceSpec`, damit die Face-Algorithmen ein geplantes Face behandeln können wie ein angelegtes. Die Handles der Topologie beantworten kombinatorische Fragen (Verweisen folgen, `direction` lesen). Was Geometrie in der Orientierung der Lane oder des Face auswertet (Punkte, Tangenten, Normalen), steht in der [orientierten Geometrie](orientierte-geometrie.md) als Extensions derselben Handles.

```
class LaneRef
  &World world
  LaneId id

  def edge -> EdgeRef
  def loop -> LoopRef
  def direction -> Direction
  def pcurve -> &PCurve

  def start_vertex -> VertexRef?
    # Vertex am Anfang in Laufrichtung: bei Along edge.start, bei Against edge.end. Leer bei einer Ring-Edge.
  end

  def end_vertex -> VertexRef?
    # Ebenso am Ende
  end

  def partner -> LaneRef?
    # Die andere Lane derselben Edge, leer am Rand eines Sheets
  end

  def next -> LaneRef
    # Die folgende Lane im Loop, nach der letzten die erste
  end

  def previous -> LaneRef
end

class LaneMut
  &mut World world
  LaneId id

  def set_pcurve!(move PCurve pcurve)
    # Tauscht die PCurve der Lane aus
  end
end

class FaceMut
  &mut World world
  FaceId id

  def set_surface!(move Surface surface)
    # Tauscht die Surface des Face aus, z. B. gegen ihren Offset (siehe Blend-Faces). Ein Face, das wächst, braucht das nicht: Es
    # bekommt einen größeren Ausschnitt derselben Surface (siehe Fortsetzung in der Geometrie). Die PCurves der Lanes
    # bleiben; dass sie auf der neuen Surface gelten, verantwortet der Aufrufer, check_geometry prüft es.
  end

  def set_blend!(BlendKind? blend)
    # Setzt oder löscht das Attribut, siehe Blend-Faces
  end
end

class VertexMut
  &mut World world
  VertexId id

  def set_tol!(f64 tol)
    # Setzt die lokale Toleranz. Über MAX_LOCAL_TOL (Toleranzmodell) ist das ein Bug; Operationen prüfen vorher und scheitern.
  end
end

class EdgeMut
  &mut World world
  EdgeId id

  def set_tol!(f64 tol)

  def set_smooth!(bool smooth)
    # Hält fest, dass die beiden Faces entlang der Edge tangential anschließen (siehe Edge)
  end
end

class ShellRef
  &World world
  ShellId id

  def body -> BodyRef
  def faces -> FaceRef[]
    # Alle Faces mit face.shell == id, als Iterator über world.faces.iter. Siehe Shell.
  end
end
```

Regeln:

- **Ein Handle lebt nicht über eine Änderung der World hinweg.** Nach einer Änderung (z. B. `reverse_shell!`, ein Setter) holt man sich einen neuen Handle. Verstöße müssen erkannt werden, entweder vom Compiler (z. B. in Rust über den Borrow Checker) oder zur Laufzeit über einen Versionszähler an der World, den jede Änderung erhöht und den jeder Handle bei jedem Zugriff prüft.
- **Neue Objekte werden nur über Methoden der World angelegt** (siehe [Anlegen](#anlegen)), nie über einen Handle. Die Methode trägt alle Beziehungen des neuen Objekts in beide Richtungen ein.

Innerhalb einer Operation hebt man IDs auf und benutzt Handles nur kurz.

## Klassen

Notation: `T?` ist ein optionaler Wert vom Typ `T`, kann also `T` oder `None` bzw `NULL` sein. Also "kein Wert". `Arena<I, T>` ist ein Array von `T`, das über IDs vom Typ `I` adressiert wird, eine generische Klasse, siehe [Arena](arena.md).

Die Geometrie-Klassen `Surface`, `Curve`, `PCurve` und `Point` werden hier nicht spezifiziert, siehe [Geometrie](geometrie.md).

### IDs

Wir verwenden für jede Art ID einen eigenen Typen um Verwechselungsfehler wie das ansprechen einer Shell über eine Face-ID zu verhindern.

```
value class VertexId
  u32 index
end

value class EdgeId
  u32 index
end

value class LaneId
  u32 index
end

value class LoopId
  u32 index
end

value class FaceId
  u32 index
end

value class ShellId
  u32 index
end

value class BodyId
  u32 index
end
```

Jede ID speichert `index + 1` in einem Typ ohne Null (in Rust `NonZeroU32`). Damit braucht `Id?` kein eigenes Tag (4 statt 8 Byte, z. B. `start` und `end` der Edge), und jedes Objekt, das eine ID trägt, hat einen Wert, der nie vorkommt; die [Arena](arena.md#knoten) braucht das, damit `Option<T>` in ihren Blättern nichts kostet. `Id.from_index` und `Id.index` rechnen die 1 um.

### Arena

`Arena<I, T>` ist ein Array von `T`, adressiert über IDs vom Typ `I`. Eine neue Version teilt alle unveränderten Teile mit der alten, Klonen kostet O(1). Aufbau, Methoden und Implementierung: siehe [Arena](arena.md).

### World

```
class World
  Arena<BodyId, Body> bodies
  Arena<ShellId, Shell> shells
  Arena<FaceId, Face> faces
  Arena<LoopId, Loop> loops
  Arena<LaneId, Lane> lanes
  Arena<EdgeId, Edge> edges
  Arena<VertexId, Vertex> vertices

  def lane(LaneId id) -> LaneRef
    # Lesender Handle auf die Lane, analog für alle Objektarten (body, shell, face, loop, edge, vertex)
  end

  def lane_mut!(LaneId id) -> LaneMut
    # Schreibender Handle auf die Lane, analog für alle Objektarten
  end

  def new -> World
    # Leere World ohne Objekte, gründet eine neue Familie von IDs
  end

  def add_body!(BodyKind kind, Name name) -> BodyId
    # Neuer Body ohne Shells
  end

  def add_shell!(BodyId body) -> ShellId
    # Neue Shell ohne Faces, hinten in body.shells eingetragen. Die erste Shell eines Bodys ist die äußere, jede weitere ein Hohlraum.
  end

  def move_shell!(ShellId shell, BodyId to)
    # Hängt die Shell in einen anderen Body um, hinten in to.shells. Die äußere Shell eines neuen Bodys wird deshalb zuerst umgehängt.
    # Für Operationen, die einen Body zerlegen oder Stücke zusammenführen (z. B. Boolean).
  end

  def remove_body!(BodyId body)
    # Löscht den Body kaskadierend: seine Shells, deren Faces mit Loops und Lanes, dann Edges ohne Lanes und Vertices ohne Edges (siehe Löschen)
  end

  def copy_body!(BodyId body) -> BodyId
    # Neuer Body derselben Art mit einer Kopie jeder Shell, jedes Face, Loops, jeder Lane, Edge und jedes Vertex von body, in derselben
    # Reihenfolge und mit denselben Verbindungen. Die Kopie teilt alle Geometrie (Surfaces, Curves, PCurves, Points) und übernimmt
    # Namen, facing, direction, blend und Toleranzen. body bleibt unverändert. Für Features, die ein Werkzeug für mehrere Ziele
    # brauchen, weil boolean! seine Werkzeuge verbraucht (siehe Gemeinsame Regeln in den Features).
    # Rückgabe: der neue Body.
  end

  def remove_face!(FaceId face)
    # Löscht das Face kaskadierend: Loops, Lanes (ausgetragen aus edge.lanes), dann Edges ohne Lanes und Vertices ohne Edges
  end

  def remove_edge!(EdgeId edge)
    # Löscht eine Edge, die keine Lane hat, und danach ihre Vertices, wenn sie keine Edges mehr haben. Vorbedingung: edge hat keine
    # Lanes (sonst Bug, LocalInvariant). Für Edges, die eine Operation angelegt und dann nicht gebraucht hat, z. B. Randkurven eines
    # Sheets, dessen Stück nicht angelegt wird (siehe Zusammenbauen im Blend). Kosten: O(Edges ihrer Vertices).
  end

  def move_face!(FaceId face, ShellId to)
    # Hängt das Face in eine andere Shell um (face.shell). Für das Zusammenbauen im Boolean.
  end

  def regroup_shells!(BodyId body) -> ShellId[]
    # Setzt die Shells des Bodys aus dem Zusammenhang seiner Faces neu zusammen: Faces, die über Edges verbunden sind, bilden eine
    # Shell. Welche davon die äußere ist und welche Hohlräume sind, entscheidet der Aufrufer geometrisch und ordnet mit move_shell!
    # und set_outer_shell!. Ablauf siehe Abläufe der Änderungen.
  end

  def set_outer_shell!(ShellId shell)
    # Macht shell zur ersten Shell ihres Bodys, also zur äußeren; die Reihenfolge der übrigen bleibt
  end

  def split_edge!(EdgeId edge, f64 t, VertexId vertex) -> EdgeId?
    # Teilt die Edge bei t am Vertex vertex, den der Aufrufer angelegt oder gewählt hat (die Topologie wertet curve(t) nicht aus).
    # Vorbedingung: t0 < t < t1. Die Edge behält die ID und endet bei t, die neue Edge beginnt bei t und wird zurückgegeben. Jede Lane
    # wird in ihrem Loop durch zwei Lanes mit derselben PCurve ersetzt. Eine Ring-Edge wird stattdessen eine geschlossene Edge, die bei
    # vertex beginnt und endet, über [t, t + (t1 − t0)]; Rückgabe leer. Beide Stücke tragen den Namen des Originals (siehe Namen).
  end

  def split_face!(FaceId face, LaneId at_start, LaneId at_end, LaneSpec path[], LoopId inner_to_new[]) -> FaceId
    # Teilt das Face entlang einer Kette von Edges (angelegt, noch ohne Lanes), die an zwei Vertices desselben Loops beginnt und endet.
    # at_start und at_end sind die Lanes dieses Loops, die am Anfang bzw. am Ende von path beginnen; der Aufrufer wählt sie, weil ein
    # Vertex mehrmals im Loop vorkommen kann, und dann ist es eine geometrische Frage, zwischen welchen Lanes die Kette ansetzt.
    # Das Face behält die ID, den Bogen von at_start bis vor at_end und die Kette entgegen path; das neue Face bekommt den Bogen von
    # at_end bis vor at_start und die Kette in Richtung path, sodass es links von path liegt. Rückgabe: das neue Face.
    # inner_to_new: die inneren Loops, die ins neue Face fallen (entscheidet der Aufrufer geometrisch). Beide tragen Namen und blend des Originals.
  end

  def cut_ring!(FaceId face, LoopSpec ring, LoopId loops_to_new[]) -> FaceId?
    # Fügt eine geschlossene Kette von Edges (angelegt, noch ohne Lanes in diesem Face) in das Face ein, die keinen Vertex eines
    # Loops des Face berührt, mit beliebiger Windungszahl. Eine einzelne Ring-Edge ist eine solche Kette. Siehe Faces teilen.
    # Vorbedingungen: In ring endet jede Lane an dem Vertex, an dem die nächste beginnt; die PCurves sind mit align_loop
    # ausgerichtet; loops_to_new ist eine Teilmenge der Loops von face.
    # Trennt der Ring das Face, entsteht ein neues Face links von ring (in Laufrichtung, von der Seite der Normale des Face
    # gesehen) mit ring und den Loops loops_to_new; face behält die ID, ring in Gegenrichtung und die übrigen Loops.
    # Rückgabe: das neue Face. Welche Loops ins neue Face fallen, entscheidet der Aufrufer geometrisch.
    # Der Ring trennt nicht genau dann, wenn die Surface in beiden Richtungen periodisch ist, kein Loop des Face windet und ring
    # windet (Windungszahlen aus den Endpunkten der PCurves, wie Loop.winding). Dann bekommt face ring in beiden Richtungen als
    # zwei Loops, beide Lanes jeder Edge im selben Face; loops_to_new ist leer (lokale Invariante), Rückgabe leer.
    # Beide Stücke tragen Namen und blend des Originals.
  end

  def join_loops!(FaceId face, LaneId at_start, LaneId at_end, LaneSpec path[])
    # Eine Kette von einem Loop des Face zu einem anderen (z. B. vom Rand zu einem Loch): Die beiden Loops werden mit der Kette in
    # beiden Richtungen zu einem Loop verbunden (ein Schlitz, beide Lanes jeder neuen Edge im selben Face). Das Face bleibt eines.
    # at_start ist die Lane des ersten Loops, die am Anfang von path beginnt, at_end die des zweiten, die am Ende beginnt (wie bei split_face!).
  end

  def reroute_loop!(FaceId face, LaneId from, LaneId to, LaneSpec path[])
    # Ersetzt im Loop von face die zusammenhängende Folge von Lanes von from bis to (beide einschließlich, in Durchlaufrichtung) durch
    # path, das am Start-Vertex von from beginnt und am End-Vertex von to endet. Die Edges von path sind angelegt. Die ersetzten Lanes
    # werden gelöscht und aus edge.lanes ausgetragen; ihre Edges bleiben, solange sie eine Lane haben, sonst werden sie mit ihren
    # Vertices ohne Edges gelöscht (siehe Löschen). Kombinatorisch: Ob das Face dabei wächst oder schrumpft, weiß der Aufrufer.
    # Ist die Folge der ganze Loop (to ist die Lane vor from, bei einem Loop aus einer Lane from = to), ist path eine geschlossene
    # Kette, die den Loop ersetzt, auch eine einzelne Ring-Edge; sie muss keinen Vertex des alten Loops berühren, aber auch keinen
    # Vertex eines anderen Loops von face.
    # Für das Neuberanden kreuzender Flächen im Blend (siehe C5 im Blend).
  end

  def merge_vertices!(VertexId keep, VertexId remove, f64 tol)
    # Ersetzt remove in allen Edges durch keep und löscht remove. tol ist die neue Toleranz von keep, die beide Points umfasst
    # (rechnet der Aufrufer, siehe Toleranz wächst beim Vereinigen im Toleranzmodell).
  end

  def merge_edges!(EdgeId keep, EdgeId remove, bool opposite, PCurve pcurves[], f64 tol)
    # Vereinigt zwei Edges, die dieselbe Kurve beschreiben, z. B. eine Schnitt-Edge des Ziels mit ihrem Gegenstück im Werkzeug
    # (siehe Zusammenbauen im Boolean). Die Lanes von remove werden Lanes von keep, in ihren Loops an derselben Stelle; remove
    # wird gelöscht. pcurves: die neuen PCurves dieser Lanes, in der Reihenfolge von remove.lanes, im Parameter der Curve von keep.
    # Leer, wenn beide Edges dieselbe Curve im selben Parameter haben; dann bleiben die PCurves. opposite: Die Edges laufen
    # gegeneinander, direction der umgehängten Lanes wird umgeschaltet. Ein Parameter und keine Ableitung aus den Vertices, weil
    # Ring-Edges und geschlossene Edges keine Richtung aus ihren Vertices haben. tol ist die neue Toleranz von keep (rechnet der Aufrufer).
    # Lokale Invarianten: Beide Edges haben dieselben Vertices (vorher mit merge_vertices! vereinigt), und keep hat danach
    # höchstens zwei Lanes.
  end

  def add_vertex!(Point point, f64? tol, Name? name) -> VertexId
    # Neuer Vertex ohne Edges. name leer: Der Feature-Layer vergibt ihn am Ende des Features (siehe Namen).
  end

  def add_edge!(Curve curve, f64 t0, f64 t1, VertexId? start, VertexId? end, f64? tol, Name? name) -> EdgeId
    # Neue Edge ohne Lanes, bei start und end in vertex.edges eingetragen. start und end sind beide leer (Ring-Edge) oder beide gesetzt.
    # name leer: wie bei add_vertex!.
  end

  def add_face!(ShellId shell, Surface surface, Facing facing, Name name, BlendKind? blend, LoopSpec loops[]) -> FaceId
    # Neues Face mit seinen Loops und Lanes in shell (face.shell). Jede Lane wird in edge.lanes ihrer Edge eingetragen.
    # blend ist leer, außer die Operation legt ein Blend-Face an (siehe Blend-Faces).
    # Die PCurves der Lanes hat der Aufrufer mit align_loop ausgerichtet (siehe Periodische Flächen in der Geometrie); add_face!
    # prüft das nicht, check_geometry tut es.
    # Prüft die lokalen Invarianten: Keine Edge bekommt eine dritte Lane, und in jedem Loop endet jede Lane an dem Vertex,
    # an dem die nächste beginnt (je nach direction start bzw. end der Edge). Ein Loop aus einer Lane ist nur mit einer Ring-Edge erlaubt.
  end

  def reverse_shell!(ShellId shell)
    # Dreht alle Faces der Shell um, ohne ihre Fläche zu ändern: schaltet facing um, kehrt jeden Loop um und schaltet direction jeder Lane um. Siehe "Umdrehen einer Shell".
  end

  def move compact -> World
    # Verdichtet alle Arenas (Arena.compact) und schreibt alle Verweise auf die neuen IDs um. Alle IDs ändern sich, und die neue World teilt nichts mehr mit anderen Versionen.
  end
end
```

```
class LoopSpec
  LaneSpec lanes[]       # In Durchlaufrichtung, wie Loop.lanes
end

class LaneSpec
  EdgeId edge
  Direction direction
  PCurve pcurve
end
```

`LoopSpec` und `LaneSpec` beschreiben einen Loop, bevor er angelegt ist. Sie enthalten keine IDs von Loops und Lanes, weil es diese erst nach `add_face!` gibt.

#### Geplante Faces

Manche Operationen müssen ein Face teilen und klassifizieren, bevor feststeht, ob es angelegt wird. Der [Blend](blend.md#das-sheet) wählt die Stücke seiner Sheets erst aus, nachdem sie an allen Schnittkurven geteilt sind; lägen sie vorher als Faces in der World, hätte eine Edge zwischen dem Rest eines Trägers und einem Sheet-Stück zwischendurch drei Lanes. Dafür gibt es das Face als Wert:

```
value class LanePos
  # Die Stelle einer Lane in den Loops eines Face oder FaceSpec: loops[loop].lanes[index]. Gilt, solange das Face unverändert ist.
  usize loop
  usize index
end

class FaceSpec
  # Ein Face, bevor es angelegt ist: die Daten, die add_face! außer Shell, Name und blend bekommt.
  # Invariante wie bei einem angelegten Face (siehe Invarianten): In jedem Loop endet jede Lane an dem Vertex, an dem die nächste
  # beginnt; ein Loop aus einer Lane ist nur mit einer Ring-Edge erlaubt. Hergestellt vom Aufrufer beim Bauen und von den Methoden
  # unten, die sie erhalten.
  Surface surface
  Facing facing
  LoopSpec loops[]

  def split(LanePos at_start, LanePos at_end, LaneSpec path[], usize inner_to_new[]) -> (FaceSpec, FaceSpec)
    # Wie split_face!: path beginnt am Anfang der Lane at_start und endet am Anfang der Lane at_end, beide im selben Loop K.
    # Erstes Ergebnis: der Bogen von at_start bis vor at_end mit path rückwärts, und die übrigen Loops außer inner_to_new.
    # Zweites Ergebnis: der Bogen von at_end bis vor at_start mit path, und die Loops inner_to_new (Indizes in loops).
  end

  def join_loops(LanePos at_start, LanePos at_end, LaneSpec path[]) -> FaceSpec
    # Wie join_loops!: at_start und at_end liegen in zwei verschiedenen Loops, die mit path in beiden Richtungen zu einem werden.
  end

  def cut_ring(LoopSpec ring, usize loops_to_new[]) -> (FaceSpec, FaceSpec?)
    # Wie cut_ring!, mit derselben Regel, wann der Ring nicht trennt (aus surface.periods und den Windungszahlen der PCurves).
    # Trennt er, ist das zweite Ergebnis das Stück links von ring mit den Loops loops_to_new; sonst ist es leer, und das erste
    # Ergebnis hat ring in beiden Richtungen als zwei Loops.
  end
end
```

Die Methoden haben dieselben Vorbedingungen und dieselben Ergebnisse wie die gleichnamigen Methoden der World ([Faces teilen](#faces-teilen), [Abläufe der Änderungen](#ablaufe-der-anderungen)), nur ohne IDs: Sie arbeiten auf Folgen von `LaneSpec` statt auf Lanes in Arenas und verändern keine Edge. Beide Varianten teilen deshalb eine Implementierung der Bögen und Loops, die über eine generische Quelle für die Lanes liest. Für die Klassifikation braucht ein FaceSpec die World (die Edges, auf die seine Lanes verweisen); dafür gibt es den Handle `FaceSpecRef` (siehe [Handles](#handles)).

**Kosten:** wie bei der World O(Lanes des Loops + Länge von path + Anzahl der umgehängten Loops), aber ohne Schreibvorgänge in der Arena; Allokationen für die zwei neuen Werte und ihre Loops.

Verworfen: **die Stücke als Faces anlegen und die überzähligen später löschen.** Dann müssten die Sheet-Stücke eigene Kopien der Kontaktkurven bekommen und am Ende mit `merge_edges!` vereinigt werden, wie die Operanden des Booleans, und der Blend bräuchte eine zweite Auswahl auf den Faces. Mit dem FaceSpec wird jedes Stück, das bleibt, genau einmal angelegt.

#### Kopieren eines Bodys

`copy_body!` ist die einzige Methode, die Topologie vervielfältigt. Sie ist rein kombinatorisch: Jedes Objekt wird einmal angehängt, eine Tabelle von alter auf neue ID pro Objektart schreibt die Verweise um. Dass die Kopie dieselben Namen trägt wie das Original, ist innerhalb eines Features erlaubt, wie beim Sheet in Extrude: Eine Kopie ist ein Werkzeug, das verbraucht wird, oder ihre Faces landen in einem anderen Body, und gleichnamige Objekte unterscheidet der Feature-Layer am Ende des Features ([Gleichnamige Objekte unterscheiden](naming.md#gleichnamige-objekte-unterscheiden)). Bleiben Original und Kopie unverändert im Zustand, ist das ein Bug (`DuplicateName`); kein Feature tut das, weil es dann keinen Grund für die Kopie gäbe.

Verworfen: Geometrie mitkopieren. Geometrie ist unveränderlich und geteilt ([Unveränderlich und geteilt](geometrie.md#unveranderlich-und-geteilt)), eine Kopie würde nur Speicher kosten und die exakten Fälle verhindern, die am geteilten Objekt erkennen, dass zwei Faces auf derselben Surface liegen.

**Kosten:** O(Objekte des Bodys), bei der [realistischen World](arena.md#realistische-world) etwa 11 Objekte pro Face (1 Face, 1,2 Loops, 5 Lanes, 2,5 Edges, 1,6 Vertices) und 1,08 KB pro Face neuer Speicher in den Arenas, keine Geometrie. Mit etwa 0,5 µs pro Änderung der Arena sind das etwa 6 µs pro Face, für 20.000 Faces etwa 0,1 s. Dazu die Tabellen der IDs, eine Allokation pro Objektart, O(Objekte) groß, nach der Methode freigegeben.

#### Faces teilen

Eine Operation, die Kurven in ein Face einprägt (Boolean, Blend), legt die Edges an und fügt sie dann Kette für Kette mit einer von drei Methoden in das Face ein. Welche, folgt allein daraus, wo die Kette beginnt und endet. Die Reihenfolge der Ketten und die geometrischen Entscheidungen dazu stehen einmal im Modul [Einprägen](einpraegen.md#ketten-in-ein-face-einfugen), das beide Operationen verwenden:

| Kette | Methode | Ergebnis |
|---|---|---|
| von einem Vertex eines Loops zu einem Vertex desselben Loops | `split_face!` | zwei Faces, der Loop in zwei Bögen geteilt |
| von einem Loop zu einem anderen Loop | `join_loops!` | ein Face, die beiden Loops zu einem verbunden |
| geschlossen, ohne einen Loop zu berühren | `cut_ring!` | zwei Faces, oder ein Face, wenn der Ring nicht trennt (siehe unten) |

**Ein Ring, unabhängig von seiner Windungszahl.** Die Region eines Face ist allein durch die Richtung seiner Loops bestimmt: Das Face liegt links von jeder Lane (siehe [Loops](#loops)). `cut_ring!` beschreibt deshalb nur, welches Face links vom Ring liegt, nicht, ob er ein Loch ist. Damit sind drei Fälle eine Methode:

| Ring | Beispiel | Ergebnis |
|---|---|---|
| Windungszahl 0 | ein Loch in einer Ebene, eine Kappe auf einer Kugel, der Kreis, an dem ein dünner Zylinder seitlich durch einen Zylindermantel stößt | trennt: Das neue Face ist die umschlossene Scheibe oder ihr Rest, je nach Richtung des Rings |
| Windungszahl ≠ 0 auf einem Face, das nicht in beiden Richtungen periodisch ist oder einen windenden Loop hat | ein Kreis um einen Zylindermantel, ein Ring um das Band einer Verrundung (Torus) | trennt: zwei Bänder |
| Windungszahl ≠ 0 auf einem Face vom Genus 1 (in beiden Richtungen periodisch, kein Loop windet) | ein Meridian auf einem ganzen Torus | trennt nicht: Das Face wird ein Band mit dem Ring als zwei Loops |

Ob der Ring trennt, ist eine Eigenschaft der gespeicherten Daten (`Surface.periods` und die Windungszahlen aus den Endpunkten der PCurves), keine Entscheidung mit Toleranz; `cut_ring!` stellt es deshalb selbst fest. Auf dem Torus vom Genus 1 begrenzt ein Ring ohne Windung eine Scheibe, und erst ein windender Ring schneidet den Henkel durch (siehe [Genus eines Face](#euler-poincare)); auf einem Face vom Genus 0 berandet jeder Ring, der keinen Loop berührt, eine Seite. Die [Euler-Poincaré-Formel](#euler-poincare) bleibt in allen drei Fällen erfüllt, weil ein Schnitt entlang eines Kreises die Euler-Charakteristik nicht ändert: Der Ring trägt V − E = 0 bei (eine geschlossene Kette hat so viele Vertices wie Edges, eine Ring-Edge zählt nicht), und Σ_f (2 − L_f − 2 g_f) bleibt gleich. Bei Windungszahl 0 werden aus 2 − L − 2g die Summanden 2 − (k + 1) für die Scheibe mit k übernommenen Loops und 2 − (L − k + 1) − 2g für den Rest, zusammen dasselbe; zwei Bänder aus einem Band haben je 2 − 2 − 0 = 0 wie vorher das eine; das Face vom Genus 1 (2 − 0 − 2 = 0) wird ein Band (2 − 2 − 0 = 0).

**Welche Loops ins neue Face fallen**, entscheidet der Aufrufer geometrisch, wie bei `split_face!`: mit [`FaceRef.classify_against`](face-algorithmen.md#gegen-loops-die-es-noch-nicht-gibt) an einem Punkt jedes vorhandenen Loops gegen den Ring allein. Liegt der Punkt links vom Ring, gehört der Loop in `loops_to_new`.

**Kosten:** O(Lanes des Face) für die Windungszahlen, gelesen aus den Endpunkten der PCurves ohne Auswertung einer Surface, und O(Lanes von `ring` + Lanes der Loops in `loops_to_new`) für das Anlegen und Umhängen. Allokationen nur für den neuen Loop bzw. die neuen Loops und ihre Lanes.

**Beispiel: Zylinder, obere Hälfte abgezogen.** Ein Zylinder mit Radius r und Höhe h (Mantel mit den Loops unten in +u und oben in −u, siehe [Punkt im Face](face-algorithmen.md#punkt-im-face)), davon abgezogen ein Quader, der alles oberhalb von z = h/2 enthält. Die Unterseite des Quaders schneidet den Mantel im Kreis bei z = h/2, einer Ring-Edge ohne Vertex mit Windungszahl 1. Der Boolean ruft `cut_ring!(mantel, ring, [oberer Loop])` mit dem Ring in +u auf: Links davon liegt das obere Band, es bekommt den Ring und den oberen Kreis; der Mantel behält den unteren Kreis und den Ring in −u. Auf der Unterseite des Quaders hat derselbe Kreis Windungszahl 0 und trennt mit `cut_ring!` die Scheibe ab. Nach der Auswahl bleiben Deckel unten, unteres Band und Scheibe: 3 Faces, 4 Loops, 4 Lanes, 2 Ring-Edges, 0 Vertices, für die Shell 0 − 0 + (2 − 1) + (2 − 2) + (2 − 1) = 2, also G = 0.

Verworfen:

- **`cut_hole!` behalten und eine eigene Methode für windende Ringe.** Zwei Verträge für dieselbe kombinatorische Änderung, und jeder Aufrufer müsste nach der Windungszahl verzweigen, obwohl die Topologie den Unterschied selbst kennt. „Loch im Uhrzeigersinn“ und „Insel“ beschreiben nur den Fall mit Windungszahl 0; auf einem Zylindermantel gibt es kein Innen.
- **Den Ring über eine zusätzliche Edge mit einem Loop verbinden**, damit er zu einer Kette von Rand zu Rand wird. Das wäre eine Naht-Edge mit Vertices ohne Bedeutung im Modell des Anwenders, genau das, was [Keine Naht-Edges](#keine-naht-edges-bei-periodischen-flachen) vermeidet.

#### Abläufe der Änderungen

Die Methoden der World, die Topologie umbauen, Schritt für Schritt. Jede hält die lokalen [Invarianten](#invarianten) ein; ihre Vorbedingungen sind Teil des Vertrags, ein Verstoß ist ein Bug (`LocalInvariant`). Alle sind kombinatorisch: Was eine geometrische Entscheidung braucht (welche Loops in welches Stück fallen, an welcher Stelle eines Loops eine Kette ansetzt, welche Shell die äußere ist, welche Toleranz ein Vertex bekommt), gibt der Aufrufer als Parameter mit. Ausnahme sind die Windungszahlen in `cut_ring!`, die aus den Endpunkten der PCurves gelesen werden (siehe [Faces teilen](#faces-teilen)).

**Interne Bausteine.** Das Topologie-Modul hat drei private Schritte, aus denen sich die Methoden zusammensetzen:

| Baustein | Was | Kosten |
|---|---|---|
| `new_lane(LoopId loop, usize at, LaneSpec spec) -> LaneId` | Legt eine Lane an, trägt sie in `edge.lanes` ein (eine dritte Lane ist ein Bug) und an der Stelle `at` in `loop.lanes` | O(Länge des Loops) für das Einfügen |
| `drop_lane(LaneId lane, bool cascade)` | Trägt die Lane aus `edge.lanes` und `loop.lanes` aus und löscht sie. Mit `cascade` wird eine Edge ohne Lanes gelöscht (aus `vertex.edges` ihrer Vertices ausgetragen) und ein Vertex ohne Edges ebenso | O(Länge des Loops) |
| `position(LoopId loop, LaneId lane) -> usize` | Die Stelle der Lane in ihrem Loop, gesucht | O(Länge des Loops) |

Ein Bogen eines Loops von Lane a bis vor Lane b ist die Folge `loop.lanes` ab `position(a)` zyklisch bis vor `position(b)`, leer, wenn a = b.

**`split_edge!(edge, t, vertex)`**, Edge E von A nach B über [t0, t1]:

1. Vorbedingung: t0 < t < t1 nach der Parameterauflösung, `vertex` ist kein Vertex von E.
2. **Edge mit Vertices:** E2 = `add_edge!(E.curve, t, t1, vertex, B, E.tol, E.name)` mit `smooth` von E. E bekommt t1 = t und `end` = vertex; in `B.edges` wird E durch E2 ersetzt, in `vertex.edges` kommen E und E2 dazu.
3. Für jede Lane L von E, in der Reihenfolge von `E.lanes`: eine Lane L2 von E2 mit derselben direction und derselben PCurve (dasselbe Objekt; die PCurve ist über den ganzen Parameter definiert, die Lane nutzt den Bereich ihrer Edge). Bei `Along` kommt L2 im Loop direkt nach L, weil der Loop A → vertex → B läuft; bei `Against` direkt vor L.
4. **Ring-Edge** (ohne Vertices, t1 − t0 die Periode): E bekommt den Bereich [t, t + (t1 − t0)] und `start` = `end` = vertex, `vertex.edges` bekommt E einmal. Keine neue Edge, keine neue Lane: Ein Loop aus einer Lane bleibt geschlossen. t liegt in [t0, t1); einen Parameter außerhalb holt der Aufrufer vorher um Vielfache der Periode in den Bereich.
5. Rückgabe E2 bzw. leer.

Eine Edge, die an einem Vertex beginnt und endet (geschlossene Edge), steht in dessen `edges` einmal. Für die [Euler-Poincaré-Formel](#euler-poincare) zählt sie als Edge mit Vertex; aus der Ring-Edge (0) werden ein Vertex und eine Edge (1 − 1 = 0), aus einer Edge mit Vertices ein Vertex und eine Edge mehr. Kosten: O(Länge der beiden Loops), eine neue Edge und zwei Lanes.

**`split_face!(face, at_start, at_end, path, inner_to_new)`**, mit K dem Loop von `at_start`, S und T dem Anfang und Ende von path:

1. Vorbedingungen: `at_end` liegt in K, K gehört zu face; `at_start` beginnt bei S, `at_end` bei T; path ist eine Kette (jede Lane endet, wo die nächste beginnt), alle Edges von path sind ohne Lanes; `inner_to_new` sind Loops von face außer K. S = T ist erlaubt (eine Kette, die den Loop in einem Vertex berührt); mit `at_start` = `at_end` ist der erste Bogen dann leer.
2. Bogen₁ = K von `at_start` bis vor `at_end` (S → T), Bogen₂ = K von `at_end` bis vor `at_start` (T → S).
3. Neues Face F2 mit `shell`, `surface`, `facing`, `name` und `blend` von face, ohne Loops, und ein neuer Loop K2 darin.
4. K2 = path (neue Lanes in Richtung der LaneSpecs) + Bogen₂ (dieselben Lanes, `lane.loop` = K2).
5. K = Bogen₁ + path rückwärts (neue Lanes: die LaneSpecs in umgekehrter Reihenfolge, direction umgeschaltet, dieselbe PCurve).
6. Jeder Loop aus `inner_to_new` wechselt zu F2 (`loop.face`, beide `face.loops`).
7. Rückgabe F2.

Jede Edge von path hat danach zwei Lanes, `Along` in einem Face und `Against` im anderen. Euler-Poincaré bleibt erfüllt: Eine Kette aus k Edges mit k − 1 neuen inneren Vertices ändert V − E um −1, das neue Face mit seinem Loop ändert Σ (2 − L) um +1. Kosten: O(Länge von K + Länge von path + Anzahl in `inner_to_new`), Allokationen für F2, K2 und 2 · Länge von path Lanes.

**`cut_ring!(face, ring, loops_to_new)`:**

1. Vorbedingungen wie in der Signatur; die Edges von ring sind ohne Lanes.
2. **Trennt der Ring?** Nicht genau dann, wenn `face.surface.periods` zwei Perioden hat, kein Loop von face windet und ring windet (Windungszahlen aus den Endpunkten der PCurves, wie `Loop.winding`).
3. **Trennt nicht:** zwei neue Loops in face, einer mit den Lanes von ring, einer mit ring rückwärts (wie Schritt 5 von `split_face!`). Rückgabe leer.
4. **Trennt:** neues Face F2 wie bei `split_face!` mit einem Loop aus ring; face bekommt einen neuen Loop aus ring rückwärts; die Loops aus `loops_to_new` wechseln zu F2. Rückgabe F2.

Kosten siehe [Faces teilen](#faces-teilen).

**`join_loops!(face, at_start, at_end, path)`**, mit K1 dem Loop von `at_start`, K2 dem von `at_end`:

1. Vorbedingungen: K1 ≠ K2, beide in face; `at_start` beginnt am Anfang S von path, `at_end` am Ende T; path ist eine Kette aus Edges ohne Lanes.
2. K1 wird: K1 ab `at_start` zyklisch ganz herum (zurück bei S) + path + K2 ab `at_end` ganz herum (zurück bei T) + path rückwärts. Die Lanes von K2 wechseln zu K1, die Lanes von path werden neu angelegt.
3. K2 wird aus `face.loops` ausgetragen und gelöscht.

Die Edges von path liegen danach als Schlitz im Face, beide Lanes im selben Loop (siehe [Beide Lanes einer Edge im selben Face](#beide-lanes-einer-edge-im-selben-face)). Euler-Poincaré: V − E ändert sich um −1, Σ (2 − L) um +1. S und T kommen in K1 nun zweimal vor; eine spätere Kette, die dort ansetzt, braucht deshalb `at_start` bzw. `at_end`. Kosten: O(Länge von K1 + K2 + path).

**`reroute_loop!(face, from, to, path)`**, mit K dem Loop von `from`:

1. Vorbedingungen: `to` liegt in K, K gehört zu face; path beginnt am Start-Vertex von `from` und endet am End-Vertex von `to`, oder, wenn die Folge der ganze Loop ist, path ist eine geschlossene Kette; jede Edge von path hat höchstens eine Lane.
2. Die Lanes von `from` bis `to` (zyklisch, einschließlich) werden mit `drop_lane(lane, cascade = true)` gelöscht, in der Reihenfolge des Loops.
3. An ihrer Stelle werden die Lanes von path eingefügt. War die Folge der ganze Loop, sind die Lanes von path der neue Inhalt von K.

Die lokalen Invarianten hält `reroute_loop!` ein; die [Euler-Poincaré-Formel](#euler-poincare) der Shell gilt erst wieder, wenn die Operation auch die Faces auf der anderen Seite der ersetzten Lanes umgebaut hat (im Blend: wenn die Streifen gelöscht und die Sheet-Stücke angelegt sind). `check_topology` prüft sie am Ende der Operation. Kosten: O(Länge von K + Länge von path).

**`merge_vertices!(keep, remove, tol)`:**

1. Vorbedingung: keep ≠ remove.
2. Für jede Edge e in `remove.edges`: `start` bzw. `end` = keep, wo es remove war; e kommt in `keep.edges`, wenn sie dort noch nicht steht. Eine Edge zwischen keep und remove wird dabei eine geschlossene Edge an keep; dass ihre Kurve geschlossen ist, verantwortet der Aufrufer (der Boolean scheitert vorher mit `BelowMinimumSize`).
3. remove wird gelöscht. keep bekommt `tol`, leer, wenn `tol` die lineare Auflösung nicht übersteigt, und behält seinen Namen.

Lanes ändern sich nicht, sie verweisen über ihre Edge auf Vertices. Kosten: O(Edges von remove · Edges von keep).

**`merge_edges!(keep, remove, opposite, pcurves, tol)`:**

1. Vorbedingungen: keep und remove haben dieselben Vertices (bei `opposite` vertauscht) oder sind beide Ring-Edges; zusammen haben sie höchstens zwei Lanes; `pcurves` ist leer oder hat so viele Einträge wie `remove.lanes`; leer nur, wenn beide Edges dieselbe Curve und denselben Bereich haben und nicht `opposite` sind.
2. Für jede Lane L von remove: `L.edge` = keep, bei `opposite` direction umgeschaltet, bei nicht leerem `pcurves` die PCurve ersetzt; L kommt in `keep.lanes`. Die Stelle von L in ihrem Loop ändert sich nicht.
3. remove wird aus `vertex.edges` ihrer Vertices ausgetragen und gelöscht. keep bekommt `tol` wie bei `merge_vertices!`.

Kosten: O(1) bis auf das Austragen aus `vertex.edges`.

**`move_face!(face, to)`:** `face.shell` = to. Die Zugehörigkeit zu einer Shell steht nur am Face (siehe [Shell](#shell)), also O(1). Dass danach Edges zwei Shells verbinden, ist ein erlaubter Zwischenzustand, den `regroup_shells!` auflöst.

**`move_shell!(shell, to)`:** aus `shells` des alten Bodys ausgetragen, hinten in `to.shells` eingetragen, `shell.body` = to. Ein Body ohne Shells bleibt stehen; ihn löscht der Aufrufer mit `remove_body!`. **`set_outer_shell!(shell)`:** shell wird an die erste Stelle von `shells` ihres Bodys gerückt, die übrigen behalten ihre Reihenfolge. Beide O(Shells des Bodys).

**`regroup_shells!(body)`:**

1. Die Faces aller Shells des Bodys, in einem Durchlauf über `world.faces` mit `face.shell` in `body.shells`, in der Reihenfolge ihrer IDs.
2. Zusammenhangskomponenten über Edges: Für jede Lane jedes Face wird das Face der Partner-Lane mit ihm vereinigt (Union-Find über die Positionen in der Liste aus Schritt 1). Eine Edge mit einer Lane verbindet nichts.
3. Die Komponenten werden nach ihrem kleinsten FaceId geordnet.
4. **Shells wiederverwenden:** Für jede bisherige Shell in der Reihenfolge von `body.shells` bekommt die Komponente, die ihr kleinstes Face enthält, diese Shell, wenn sie noch keine hat. Komponenten ohne Shell bekommen eine neue (`add_shell!(body)`). Bisherige Shells ohne Komponente werden gelöscht.
5. Jedes Face bekommt die Shell seiner Komponente. Rückgabe: die Shells in der Reihenfolge der Komponenten.

Warum wiederverwenden: Eine Shell, die nur Faces verloren oder dazubekommen hat, behält ihre ID, und [`Arena.diff`](arena.md#vergleichen) meldet sie als geändert statt als gelöscht und neu. Kosten: O(Faces der World) für den Durchlauf, wie `ShellRef.faces`, und O(Lanes des Bodys · α) für Union-Find; eine Allokation für die Liste der Faces und eine für Union-Find.

**`remove_face!(face)`:**

1. Für jeden Loop in `face.loops`, für jede seiner Lanes in Reihenfolge: `drop_lane(lane, cascade = false)`; die Edge merkt sich die Methode, wenn sie danach keine Lane mehr hat.
2. Die Loops und das Face werden gelöscht.
3. Die gemerkten Edges ohne Lanes werden gelöscht, in der Reihenfolge, in der sie anfielen, dann die Vertices, die dadurch keine Edge mehr haben.

Die Shell bleibt, auch wenn sie leer wird; leere Shells räumt `regroup_shells!` auf, bzw. der Aufrufer mit `remove_body!`. Erst die Lanes, dann die Edges: So wird eine Edge, deren beide Lanes im selben Face liegen (Schlitz), einmal gelöscht und nicht zweimal angefasst. Kosten: O(Lanes des Face · Länge des Loops) für das Austragen.

**`remove_body!(body)`:** die Faces aller Shells des Bodys (ein Durchlauf über `world.faces`) mit `remove_face!` in der Reihenfolge ihrer IDs, dann die Shells, dann der Body. Kosten: O(Faces der World + Lanes des Bodys).

**`copy_body!(body)`:** Die Faces des Bodys in der Reihenfolge ihrer IDs, daraus die Edges und Vertices in der Reihenfolge, in der sie beim Durchlaufen der Loops zuerst vorkommen. Dann werden angelegt: der Body, seine Shells in derselben Reihenfolge, die Vertices, die Edges (mit den neuen Vertices) und die Faces mit `add_face!`, wobei jede `LaneSpec` die neue Edge, dieselbe direction und dieselbe PCurve trägt. Kosten siehe [Kopieren eines Bodys](#kopieren-eines-bodys).

**`reverse_shell!(shell)`:** siehe [Wie umgedreht wird](#wie-umgedreht-wird). Kosten: O(Faces der World) für die Faces der Shell, O(Lanes der Shell) für das Umdrehen.

Die Reihenfolgen sind überall fest, damit dieselbe Folge von Aufrufen dieselben IDs vergibt ([Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit)).

### Body

```
enum BodyKind
  Solid   # Die Shells begrenzen Material, alle sind geschlossen
  Sheet   # Kein Material, die eine Shell ist offen oder geschlossen (z. B. Sheet einer Kugel, das durch Aufdicken zu einer Hohlkugel wird)
end

class Body
  BodyKind kind
  Name name          # Siehe Namen
  ShellId shells[BODY_SHELLS_INLINE+]   # Die erste ist die äußere Shell, alle weiteren begrenzen Hohlräume. Ein Sheet hat genau eine.
end
```

Ein Body ist immer ein zusammenhängendes Stück. Zerlegt eine Operation einen Body (z. B. ein Cut, der ein Teil durchtrennt), legt sie weitere Bodies in derselben World an und hängt die Shells um (`move_shell!`). Kopiert wird dabei nichts, und alle Objekte behalten ihre IDs. Mehrere Stücke als Einheit zu behandeln ist Sache der Features (`BodyId[]`), nicht der Topologie. Ein Body speichert keinen Verweis auf seine World (siehe oben).

Zum Namen: Bei uns ist der Behälter die World, weil ein Body das sein soll, was der Anwender als Körper sieht.

### Shell

```
class Shell
  BodyId body

  def closedness(World world) -> Closedness
    # Prüft alle Edges der Faces dieser Shell. Closed, wenn jede genau zwei Lanes hat, sonst Open.
  end

  def genus(World world) -> Result<usize, i64>
    # Genus G der Shell aus der Euler-Poincaré-Formel, mit dem Genus jedes Face aus Loop.winding (siehe Euler-Poincaré).
    # Fehler mit der linken Seite der Formel, wenn sie kein G ≥ 0 ergibt. Nicht gespeichert, wie closedness.
  end
end

enum Closedness
  Closed   # Jede Edge der Shell hat genau zwei Lanes
  Open     # Mindestens eine Edge hat nur eine Lane (Rand eines Sheets)
end
```

Ob eine Shell geschlossen ist, wird nicht gespeichert, sondern bei Bedarf aus den Edges berechnet. Dadurch muss es bei keiner Änderung der Topologie gepflegt werden und kann nicht inkonsistent werden. Die Methode bekommt die World als Parameter, weil die Shell selbst keinen Verweis auf sie hat. Falls die Berechnung zum Engpass wird, kann das Ergebnis später gespeichert werden.

**Die Shell speichert keine Liste ihrer Faces.** Die Zugehörigkeit steht an jedem Face (`face.shell`); die Faces einer Shell sind eine Abfrage: `world.faces.iter` mit `face.shell == s` (`ShellRef.faces`, siehe [Handles](#handles)). Das ist die eine Ausnahme von der Regel, dass jede Beziehung in beide Richtungen gespeichert ist.

Begründung: Die Liste wäre die einzige, die mit dem Body wächst. Alle anderen Listen nach unten sind kurz (`Edge.lanes` höchstens 2, `Loop.lanes` meist 4 bis 5, `Face.loops` meist 1, `Vertex.edges` meist 3), die Liste der Faces einer Shell hätte bei 20.000 Faces 20.000 Einträge, 80 KB in einem Objekt. In der [Arena](arena.md) kostet das zweimal proportional zur Größe des Bodys statt zur Änderung: Die erste Änderung an der Shell in jeder Version kopiert das Blatt und mit ihm die ganze Liste, und jedes Face, das aus der Shell ausgetragen wird, muss in der ungeordneten Liste gesucht werden, O(F) pro gelöschtem Face (ein Boolean, der 500 Faces löscht, macht 10⁷ Vergleiche). Niemand braucht die Liste in O(1): Operationen laufen über Nachbarschaft (Face → Loop → Lane → Edge → Partner-Lane → Face), und alles, was alle Faces einer Shell braucht (`closedness`, `reverse_shell!`, Tessellierung, Massenberechnung, Prüfung), fasst ohnehin jedes an. Der Filter über `iter` kostet 147 µs bei 20.000 Faces (siehe [Messungen](arena.md#messungen)), auch wenn nur ein Body von vielen gesucht wird.

Stellt sich der Filter als zu langsam heraus, z. B. bei sehr vielen kleinen Bodies in einer World, kommt ein Index Shell → Faces als [Cache](cache.md) dazu, ohne dass sich die Schnittstelle ändert.

Verworfen: die Position in der Liste am Face speichern (Austragen in O(1) per `swap_remove`): spart die Suche, nicht die Kopie, und wäre eine weitere Beziehung, die jede Änderung pflegt. Gelöschte IDs in der Liste stehen lassen und beim Lesen überspringen: Dann zeigte eine gespeicherte Liste auf gelöschte Objekte, gegen die Invariante.

### Face

```
class Face
  ShellId shell
  LoopId loops[FACE_LOOPS_INLINE+]   # Ohne festgelegte Reihenfolge, siehe unten
  Surface surface
  Facing facing     # In welche Richtung die Normale der Surface zeigt, siehe unten. Wird nie allein geändert, nur über World.reverse_shell!
  Name name         # Siehe Namen
  BlendKind? blend  # Leer, wenn das Face keine Verrundung oder Fase ist, siehe Blend-Faces
end

enum BlendKind
  Section(Shared<BlendSection> section)   # Verrundung oder Fase entlang einer Kante, mit Querschnitt und Verläufen (siehe Blend in der Geometrie)
  Corner                                  # Eckfläche, an der drei oder mehr Blends zusammenlaufen
end

enum Facing
  Outward   # Die Normale der Surface zeigt aus dem Material heraus
  Inward    # Die Normale der Surface zeigt ins Material hinein
end
```

#### Normalen und Facing

Es gibt zwei Normalen, die man auseinanderhalten muss:

- Die Normale der Surface ist durch die Parametrisierung der Fläche fest vorgegeben (z. B. zeigt sie bei einer Kugel immer radial nach außen). Sie weiß nichts davon, wo Material liegt.
- Die Normale des Faces zeigt immer aus dem Material heraus, ins Leere. Das gilt ohne Ausnahme.

`facing` verbindet die beiden: Bei `Outward` ist die Normale des Faces gleich der Normale der Surface, bei `Inward` ist sie ihr entgegengesetzt.

| Fall | Normale der Surface | zeigt … | `facing` | Normale des Faces |
|---|---|---|---|---|
| Vollkugel | radial nach außen | ins Leere | `Outward` | radial nach außen |
| Kugelförmiger Hohlraum in einem Block | radial nach außen | ins Material des Blocks | `Inward` | radial nach innen, in den Hohlraum |

Dieselbe Kugelfläche kann also eine Vollkugel oder einen Hohlraum begrenzen. Nur `facing` unterscheidet die beiden Fälle. Wird z. B. eine Kugel aus einem Block herausgeschnitten, wird ihre Shell umgedreht und zu einer inneren Shell des Blocks. Dabei wechselt `facing` von `Outward` zu `Inward`. Die Surface selbst bleibt unverändert. Die Vollkugel hat keine Loops, deshalb ändert sich hier nur `facing`. Hat ein Face Loops, müssen diese mit umgedreht werden (siehe [Umdrehen einer Shell](#umdrehen-einer-shell)).

Bei einem Sheet gibt es kein Material. Dort steht „außen“ für die Vorderseite des Sheets, die beim Erzeugen festgelegt wird. Bei einem geschlossenen Sheet (z. B. einem Torus als Fläche) ist die Vorderseite die Seite, die vom eingeschlossenen Raum wegzeigt. Umgedreht wird die Vorderseite ebenfalls nur mit der ganzen Shell.

#### Loops

Weil periodische Flächen keine Naht-Edges haben, gibt es nicht immer einen äußeren Loop (z. B. hat der Mantel eines Zylinders zwei gleichwertige Loops, eine Kugel gar keinen). Deshalb legt die Reihenfolge von `loops` nicht fest, welcher Loop außen ist. Welcher Teil der Fläche zum Face gehört, ergibt sich allein aus der Richtung der Loops (siehe Loop).

| Face | Loops | Welcher Teil der Fläche gehört zum Face? |
|---|---|---|
| Kugel | 0 | Die ganze Fläche |
| Kugelkappe | 1 Kreis | Die Seite links vom Kreis: je nach Richtung die Kappe oder der Rest der Kugel |
| Zylindermantel | 2 Kreise, gegenläufig | Der Bereich zwischen den Kreisen |
| Ebene mit Loch | 1 äußerer Loop gegen den Uhrzeigersinn, 1 Loch im Uhrzeigersinn | Der Bereich innerhalb des äußeren Loops ohne das Loch |

Die Richtungen „gegen den Uhrzeigersinn“ und „im Uhrzeigersinn“ gelten, wenn man aus Richtung der Normale des Faces auf die Fläche schaut.

#### Blend-Faces

Ob ein Face eine Verrundung oder Fase ist, steht nicht in seiner Geometrie, weil analytische Fälle analytische Typen bleiben (siehe [Analytisch, wenn möglich](geometrie.md#typen)): Der Cylinder einer Verrundung ist derselbe Typ wie der einer Bohrung. Der Name sagt, welches Feature das Face erzeugt hat, aber nicht, mit welchem Querschnitt, und bei importierten Modellen gar nichts. Direct Editing braucht beides: Beim Verschieben eines Face werden die angrenzenden Blends entfernt, die Nachbarn verlängert und neu geschnitten, das Face verschoben und die Blends auf den neuen Kanten mit demselben Querschnitt neu angelegt. Deshalb trägt jedes Blend-Face `blend`.

Aus der Geometrie wäre das nur mit Toleranz zu erkennen. Für solche Entscheidungen gilt [Einmal entscheiden, topologisch festhalten](toleranzen.md#einmal-entscheiden-topologisch-festhalten): Die Operation, die den Blend baut ([Blend](blend.md)), gibt `blend` jedem Face, das sie erzeugt, beim Anlegen mit (`add_face!`), `Section` den Flächen entlang der Kanten und `Corner` den Eckflächen. Bei importierten Modellen füllt ein geometrisches Erkennen das Attribut einmal (offen, siehe [Geometrie](geometrie.md#offene-fragen)). Manche Kernel erkennen Blends auf Anfrage, andere hängen Attribute an die Faces. Wir tun das Zweite und brauchen das Erste nur für den Import.

Pflege, wie beim Namen:

- Stücke eines geteilten Face erben `blend` (`split_face!`, `cut_ring!` und damit der Boolean).
- Ein Offset des Face (Aushöhlen, Aufdicken) ersetzt die Surface (`FaceMut.set_surface!`) und mit ihr den Verlauf des Radius, um den Abstand verschoben (siehe [Typen](geometrie.md#typen)). `Shared<BlendSection>` ist unveränderlich, es entsteht ein neues Objekt (`set_blend!`).
- Wächst das Face in die [Fortsetzung](geometrie.md#fortsetzung) seiner Surface (der Blend lässt Träger und kreuzende Flächen wachsen), bleibt die Surface dieselbe; `blend`, Name und PCurves bleiben.
- Wer die Surface eines Face durch etwas ersetzt, das kein Blend mehr ist, löscht `blend`.
- `deep_check` prüft, dass ein Face mit `Section` genau zwei Kontakt-Edges hat, an denen die Nachbarn tangential anschließen (`CheckError.BlendContact`, siehe [Verzeichnis der Fehler](fehler.md#verzeichnis)).
- Die Stützstellen der Verläufe liegen als Anteil der Bogenlänge vor (siehe [Blend](geometrie.md#blend)). Beim Neuanlegen auf einer anders langen Kante werden sie darauf abgebildet. Eine Kette von Blend-Faces, die sich an Vertices tangential fortsetzt, wird mit ihren Eckflächen gemeinsam entfernt und neu angelegt.

Kosten: `BlendKind?` ist Tag plus Pointer, 16 Byte pro Face. Bei einem prozeduralen Blend zeigen `BlendSurface.section` und `Face.blend` auf dasselbe Objekt, beim gefalteten Cylinder oder Torus hat das Face sein eigenes.

Verworfen:

- **Nur der Name.** Scheitert am Import und zwänge die Operation, in die Feature-Schicht zu greifen, die unter ihr nichts zu suchen hat.
- **Nur Erkennen auf Anfrage.** Wiederholt dieselbe Toleranzentscheidung bei jedem Verschieben, und sie kann kippen, etwa wenn ein Radius nach einem Offset knapp an einer Schranke liegt.
- **Den Blend-Typ auch für analytische Fälle behalten**, damit die Geometrie es weiß. Die Verrundung verlöre alle Schnitte in geschlossener Form, und Bohrung und Verrundung wären verschiedene Typen für dieselbe Form.

### Loop

```
class Loop
  FaceId face
  LaneId lanes[LOOP_LANES_INLINE+]   # In Durchlaufrichtung, die letzte Lane schließt an die erste an

  def winding(World world) -> (i32, i32)
    # Windungszahl je periodischer Richtung der Surface: Ende der Kette der PCurves minus Anfang, geteilt durch die Periode, ganzzahlig.
    # 0 bei einem in (u, v) geschlossenen Loop, ±1 bei den Kreisen eines Zylindermantels, 0 in nicht periodischen Richtungen.
    # Nicht gespeichert, wie closedness. Siehe Periodische Flächen in der Geometrie.
  end
end
```

Die Durchlaufrichtung ist so gewählt, dass das Face links liegt, wenn man von der Seite, in die die Normale des Faces zeigt, auf den Loop schaut. Das ist die übliche Konvention in der Mathematik (positiv orientierter Rand, z. B. für den Satz von Green) und in CAD-Kerneln.

Merksatz: Wir fahren auf der falschen Seite der Straße, wie die Engländer. Das Face liegt links von der Lane.

### Lane

```
class Lane
  LoopId loop
  EdgeId edge
  Direction direction   # Ob die Lane in Richtung der Edge läuft oder entgegen
  PCurve pcurve         # Die Edge im Parameterraum der Surface des Faces, in Richtung der Edge und mit demselben Parameter wie ihre Curve (siehe Geometrie)
end

enum Direction
  Along     # Die Lane läuft in Richtung der Edge
  Against   # Die Lane läuft gegen die Richtung der Edge
end
```

Die Richtung der Edge ist die Richtung steigender Parameter ihrer Kurve, wie die Kilometerangaben an einer Straße. Eine Lane mit `Along` fährt mit steigenden Kilometern, eine mit `Against` mit fallenden. Die Richtung der Lane ist die Richtung, in der ihr Loop sie durchläuft.

Invariante: Hat eine Edge zwei Lanes, ist genau eine davon `Along` und die andere `Against`. Benachbarte Faces durchlaufen ihre gemeinsame Edge in entgegengesetzter Richtung, weil jedes Face links von seinem Loop liegt. Das gilt auch, wenn beide Lanes im selben Face liegen (Schlitz). `check_topology` testet diese Invariante.

Die Partner-Lane (die andere Lane derselben Edge) wird nicht gespeichert, sondern über `edge.lanes` ermittelt.

Zum Namen: Eine Edge ist wie eine Straße mit zwei Fahrspuren (Lanes), die in entgegengesetzter Richtung befahren werden. Jede Lane gehört zu dem Face auf ihrer Seite, und zwar wie bei Linksverkehr: Das Face liegt links von der Lane.

### Edge

```
class Edge
  LaneId? lanes[2]     # Eine (Rand eines Sheets) oder zwei; fest, weil mannigfaltig
  VertexId? start      # Leer bei einer Ring-Edge
  VertexId? end        # Leer bei einer Ring-Edge
  Curve curve
  f64 t0               # Parameter von curve am Anfang der Edge
  f64 t1               # Parameter von curve am Ende der Edge, t0 < t1
  f64? tol             # Lokale Toleranz, leer = lineare Auflösung (siehe Toleranzmodell)
  bool smooth          # Die beiden Faces schließen entlang der ganzen Edge tangential an (G1); setzt die Operation, die es weiß
  Name? name           # Leer nur innerhalb des Features, das die Edge anlegt; am Ende vergeben, siehe Namen
end
```

`smooth` ist eine gespeicherte Gleichheit der Tangentialebenen, wie ein gemeinsamer Vertex eine gespeicherte Gleichheit von Punkten ist ([Toleranzmodell](toleranzen.md#gleichheit-wird-in-der-topologie-gespeichert)). Eine neue Edge hat `smooth = false`; die Operation setzt es mit `EdgeMut.set_smooth!`, wo sie den tangentialen Anschluss selbst gebaut hat (Kontaktkurven und Eckflächen im [Blend](blend.md#c7-zusammenbauen), Seitenkanten zwischen tangentialen Stücken eines Profils in [Extrude](operationen.md#extrude), Schnitt-Edges tangentialer Stücke im [Boolean](boolean.md#7-zusammenbauen)). [`EdgeRef.convexity`](face-algorithmen.md#konvexitat-einer-edge) liefert dann `Smooth`, ohne Geometrie auszuwerten. `split_edge!` gibt es an beide Stücke weiter, `merge_edges!` behält das von keep, `copy_body!` kopiert es. Kosten: ein Byte im Verschnitt der Edge, die Größe ändert sich nicht.

Die Edge läuft immer in Richtung steigender Parameter ihrer Kurve. Bei einer Ring-Edge sind `start` und `end` beide leer. Zur Bedeutung von `tol` siehe [Toleranzmodell](toleranzen.md).

### Vertex

```
class Vertex
  EdgeId edges[VERTEX_EDGES_INLINE+]   # Alle Edges, die hier beginnen oder enden, ohne Reihenfolge
  Point point
  f64? tol         # Lokale Toleranz, leer = lineare Auflösung (siehe Toleranzmodell)
  Name? name       # Leer nur innerhalb des Features, das den Vertex anlegt; am Ende vergeben, siehe Namen
end
```

### Umdrehen einer Shell

**Entscheidung:** `facing` wird nie für ein einzelnes Face geändert. Umgedreht wird immer eine ganze Shell, und zwar nur mit `World.reverse_shell!`.

#### Warum `facing` nicht allein geändert werden darf

Welcher Teil der Fläche zum Face gehört, ergibt sich aus zwei Dingen zusammen: der Richtung der Loops und der Seite, von der man schaut. Die Seite ist die Normale des Faces, und die hängt von `facing` ab (siehe [Loop](#loop)). Ändert man nur `facing`, schaut man von der anderen Seite auf denselben Loop. Links und rechts tauschen, und das Face wird zum Rest der Fläche.

Beispiel: Ein Face auf einer Kugel, deren Surface-Normale nach außen zeigt. Es ist begrenzt von einem Kreis auf 45° nördlicher Breite, der, von außen über dem Nordpol gesehen, im Uhrzeigersinn läuft.

| `facing` | Normale des Faces | Man schaut von … | Loop erscheint … | Face |
|---|---|---|---|---|
| `Outward` | nach außen | außen | im Uhrzeigersinn | alles südlich des Kreises |
| `Inward` | zum Mittelpunkt | innen | gegen den Uhrzeigersinn | die Nordkappe |

Anschaulich: Man läuft den Loop ab, mit dem Kopf in Richtung der Normale des Faces. Bei `Outward` läuft man außen auf der Kugel, bei `Inward` kopfüber innen an der Kugelwand. Der Weg ist derselbe, aber links und rechts sind vertauscht.

#### Warum nicht ein einzelnes Face

Dreht man ein Face samt seiner Loops um, laufen seine Lanes in die andere Richtung. An jeder Edge zu einem Nachbar-Face laufen dann beide Lanes in dieselbe Richtung, und die Invariante „eine Lane `Along`, die andere `Against`“ (siehe [Lane](#lane)) ist verletzt. Das ist auch geometrisch richtig so: Ein einzeln umgedrehtes Face hätte das Material auf der anderen Seite als seine Nachbarn. Ein gültiger Body entsteht nur, wenn alle zusammenhängenden Faces gemeinsam umgedreht werden, also die ganze Shell.

#### Wie umgedreht wird

`reverse_shell!` macht für jedes Face der Shell:

1. `facing` umschalten (`Outward` ↔ `Inward`).
2. Jeden Loop umkehren: Reihenfolge von `loop.lanes` umdrehen.
3. `direction` jeder Lane umschalten (`Along` ↔ `Against`).

Surface, Curve, PCurve, Point und die Parameter `t0` und `t1` bleiben unverändert. Danach gilt:

- Jedes Face umfasst denselben Teil seiner Fläche wie vorher: Loop und Blickrichtung sind beide umgedreht, das Face liegt wieder links.
- An jeder Edge sind beide Lanes umgeschaltet, also ist weiterhin genau eine `Along` und eine `Against`.
- Die Normalen aller Faces zeigen in die andere Richtung.

`reverse_shell!` ändert nur die Orientierung. Ob die Shell danach in einen anderen Body gehört oder dort ihre Rolle wechselt (äußere Shell oder Hohlraum), regelt die aufrufende Operation mit `move_shell!`.

Anwendungen sind z. B.:

- Boolean Subtract: Der abgezogene Körper wird umgedreht und begrenzt danach Leerraum statt Material.
- Vorderseite eines Sheets umdrehen.
- Import: Stellt die Operation fest, dass eine Shell falsch herum orientiert ist (z. B. über das Volumen mit Vorzeichen), dreht sie die Shell um.

#### Begründung

Die Kopplung von `facing` und Loop-Richtung kostet nur an einer Stelle etwas: beim Umdrehen. Alles andere wird einfacher, denn benachbarte Faces durchlaufen ihre gemeinsame Edge immer gegenläufig, unabhängig davon, wie ihre Surfaces parametrisiert sind und welches `facing` sie haben. Algorithmen, die durch die Topologie laufen (z. B. um einen Vertex herum, entlang einer Shell, Konvexität von Kanten), brauchen dafür kein `facing`.

Kernel machen es ebenso: Die Loop-Richtung bezieht sich dort auf die Normale des Faces, also inklusive des Face-Sense.

#### Verworfene Alternative

Die Loop-Richtung auf die Normale der Surface beziehen statt auf die Normale des Faces. Dann wäre die Fläche eines Faces unabhängig von `facing`, Umdrehen hieße nur `facing` umzuschalten, und der Punkt-im-Face-Test in (u, v) bräuchte kein `facing`.

Nachteil: Benachbarte Faces mit unterschiedlichem `facing` durchlaufen ihre gemeinsame Edge dann in derselben Richtung. Das ist kein Sonderfall, sondern kommt an jeder Bohrung, Tasche und Innenkante vor (z. B. Deckfläche `Outward`, Bohrungswand `Inward`). Die Invariante würde zu „gegenläufig, wenn beide Faces dasselbe `facing` haben, sonst gleichläufig“, und jeder Algorithmus, der durch die Topologie läuft, müsste `facing` einrechnen. Ein vergessenes Vorzeichen fiele nur bei bestimmten Körpern auf. Kernel machen es so, und ihre eigene Dokumentation warnt genau vor diesem Fehler: Wer die Edges eines umgedrehten Faces durchläuft, ohne das zu berücksichtigen, bekommt alle Orientierungen falsch herum.

Den Vorteil beim Punkt-im-Face-Test übernimmt in purrametric die [orientierte Geometrie](schichtenmodell.md#orientierte-geometrie).

## Offene Fragen zu den Klassen

- Erkennen von Handles, die über eine Änderung hinweg verwendet werden: Compiler oder Versionszähler. Wird mit der Programmiersprache entschieden.

## Konstanten

Definiert im Modul der Topologie. Die Listen nach unten sind kurz und liegen bis zu dieser Zahl von Elementen im Objekt selbst, längere auf dem Heap (Notation `[n+]`, siehe [Pseudocode](pseudocode.md#typen)). So hat die große Mehrheit der Objekte keine eigene Allokation, ein Blatt der [Arena](arena.md) wird als Ganzes kopiert, und ein Lesen springt nicht über einen Pointer. Eine solche Liste kostet 8 Byte für die Kapazität plus das Größere von n × 4 Byte und 16 Byte (der Heap-Zweig braucht Pointer und Länge). Die Werte sind an typischen mechanischen Teilen geschätzt (siehe [Größe der Objekte](arena.md#grosse-der-objekte)) und werden an echten Bodies nachgemessen.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `FACE_LOOPS_INLINE` | 2 | Loops im Face ohne Heap | Im Mittel 1,2 Loops pro Face: ein äußerer, selten ein Loch. Mit 2 Plätzen kostet die Liste 24 Byte, so viel wie ein Heap-Array. |
| `LOOP_LANES_INLINE` | 8 | Lanes im Loop ohne Heap | Im Mittel 4 bis 5 Lanes pro Loop; 8 deckt ein Rechteck mit vier Verrundungen. Kostet 40 statt 24 Byte; mit 4 bliebe der Loop kleiner, aber jedes fünfeckige Face läge auf dem Heap. |
| `VERTEX_EDGES_INLINE` | 4 | Edges im Vertex ohne Heap | An fast jedem Vertex treffen sich drei Edges. 4 Plätze kosten 24 Byte, so viel wie ein Heap-Array. |
| `BODY_SHELLS_INLINE` | 2 | Shells im Body ohne Heap | Eine äußere Shell, selten ein Hohlraum. |

`Edge.lanes` hat keine Konstante: Höchstens zwei Lanes folgt aus der Mannigfaltigkeit (siehe [Nur mannigfaltige Solids und Sheets](#nur-mannigfaltige-solids-und-sheets)), die Liste ist ein festes Array mit zwei Plätzen, 8 Byte statt 24.

Pro Face wird die Topologie dadurch nicht größer: Loops +16 Byte × 1,2, Edges −16 Byte × 2,5, zusammen −21 Byte.

Verworfen: flache Speicherung, also eine Liste pro Beziehung in einem gemeinsamen Array und im Objekt nur Anfang und Länge. Eine Lane mehr in einem Loop verschöbe die Bereiche aller folgenden Loops oder zwänge den Bereich ans Ende. Die Listen im Objekt bleiben lokal.

## Beispiele

Zum besseren Verständnis einige Beispiele verschiedener Topologien mit diversen Grundkörpern.

Periodische Flächen (Zylinder, Kegel, Kugel, Torus) werden ohne Naht-Edges modelliert (siehe [Keine Naht-Edges bei periodischen Flächen](#keine-naht-edges-bei-periodischen-flachen)).

Zur Kontrolle steht bei jedem Beispiel die [Euler-Poincaré-Formel](#euler-poincare) V − E + Σ_f (2 − L_f − 2 g_f) = 2 − 2 G für jede Shell. Ring-Edges zählen in E nicht.

Jedes Beispiel ist eine World mit einem Body, außer dem letzten.

### Würfel

```
1 Body
1 Shell
6 Faces    (je eine Plane)
6 Loops    (je Face einer, aus 4 Lanes)
24 Lanes   (jede Edge hat 2)
12 Edges   (je eine Line)
8 Vertices
```

Keine Sonderfälle: Jede Edge trennt zwei verschiedene Faces und hat zwei Vertices. 8 − 12 + 6 · (2 − 1) = 2, also G = 0. Bei Faces mit einem Loop ist das die klassische Form V − E + F = 2.

### Zylinder

```
1 Body
1 Shell
3 Faces    (Mantel: Cylinder, 2 Deckel: Plane)
4 Loops    (Mantel: 2, Deckel: je 1, jeder aus 1 Lane)
4 Lanes
2 Edges    (2 Kreise, geschlossen, ohne Vertex)
0 Vertices
```

Keine künstliche Edge, dafür braucht man Edges ohne Vertex (Ring-Edges) und ein Face mit mehreren Loops, die nicht „äußerer Rand + Loch“ sind. 0 − 0 + (2 − 2) + 2 · (2 − 1) = 2, also G = 0.

### Torus

```
1 Body
1 Shell
1 Face     (Torus)
0 Loops
0 Lanes
0 Edges
0 Vertices
```

Das Face hat keinen Rand. Die Surface ist in beiden Richtungen periodisch, und kein Loop windet, also g_f = 1: 0 − 0 + (2 − 0 − 2) = 0, also G = 1.

### Kugel

```
1 Body
1 Shell
1 Face     (Sphere)
0 Loops
0 Lanes
0 Edges
0 Vertices
```

Die Sphere ist nur in u periodisch, also g_f = 0: 0 − 0 + (2 − 0) = 2, also G = 0.

### Hohler Würfel

Ein Würfel mit einem würfelförmigen Hohlraum in der Mitte.

```
1 Body
2 Shells   (außen + innen, die innere begrenzt den Hohlraum)
12 Faces   (je Shell 6, jeweils eine Plane)
12 Loops   (je Face einer, aus 4 Lanes)
48 Lanes
24 Edges   (je Shell 12, jeweils eine Line)
16 Vertices
```

Der Hohlraum ist kein eigener Body, sondern eine innere Shell desselben Bodys. Für jede Shell 8 − 12 + 6 = 2, also G = 0.

### Zylinder, von einem Zylinder zerteilt

Ein Zylinder mit Radius r wird von einem quer dazu liegenden, dickeren Zylinder mit Radius R > r abgezogen. Der dicke Zylinder trennt den dünnen in der Mitte vollständig durch. Es bleiben zwei Hälften übrig, deren Enden die hohle Form des dicken Zylinders haben.

```
2 Bodies   (linke + rechte Hälfte, in einer World)
2 Shells   (je Body 1)
6 Faces    (je Hälfte: 1 Deckel als Plane, 1 Mantel als Cylinder, 1 Schnittfläche als Cylinder des dicken Zylinders)
8 Loops    (je Hälfte: Deckel 1, Mantel 2, Schnittfläche 1, jeder aus 1 Lane)
8 Lanes
4 Edges    (je Hälfte: 1 Kreis am Deckel, 1 geschlossene Schnittkurve der beiden Zylinder, beide ohne Vertex)
0 Vertices
```

Aus einem Body sind also zwei geworden; sie liegen in derselben World, und kein Objekt wurde dafür kopiert. Die Schnittkurve ist eine geschlossene Raumkurve ohne Ecken und daher eine Ring-Edge ohne Vertex. Für jede Shell 0 − 0 + (2 − 1) + (2 − 2) + (2 − 1) = 2, also G = 0.

## Keine Naht-Edges bei periodischen Flächen

Periodische Flächen werden ohne Naht-Edges modelliert. Die gespeicherte Topologie enthält nur echte Kanten. Daraus folgt:

- Edges ohne Vertex (Ring-Edges) sind erlaubt, z. B. die Kreise eines Zylinders.
- Faces ohne Loop sind erlaubt, z. B. bei Kugel und Torus.
- Ein Face kann mehrere Loops haben, die nicht „äußerer Rand + Loch“ sind, z. B. der Mantel eines Zylinders.


Begründung: Mit Naht sind die einfachen Algorithmen (Tessellierung, Punkt-im-Face-Test) leichter zu bauen, die schwierigen (Booleans, Verrundungen, Faces vereinfachen, Topological Naming) aber deutlich aufwendiger, weil sie Nähte überall erkennen und behandeln müssen: Jede Schnittkurve, die die Naht kreuzt, wird dort geteilt, Nahtvertices und entartete Edges an Polen sind Objekte ohne Bedeutung im Modell des Anwenders, die trotzdem Namen tragen, und die Stücke eines Kreises tauschen, wenn die Naht wandert, weil der Anwender den Sketch dreht. Beide Varianten können dieselben Körper darstellen, aber nur ohne Naht ist die Topologie eindeutig: Dieselbe Form ergibt immer dieselbe Topologie, unabhängig von der Parametrisierung. Die Sonderfälle periodischer Flächen werden einmal zentral gekapselt statt über alle Modellierungsoperationen verstreut.

Wo sie gekapselt sind: in der Geometrie unter [Periodische Flächen](geometrie.md#periodische-flachen) (unbeschränkte Parameter, PCurves ohne Sprung, die Kette eines Loops, Windungszahl), im Ausrichten eines Loops in den [geometrischen Algorithmen](geometrische-algorithmen.md#ausrichten-eines-loops), im [Punkt-im-Face-Test](face-algorithmen.md#punkt-im-face) der Face-Algorithmen und im Entrollen beim Verfolgen einer Schnittkurve. Zusammen etwa vier Stellen, einmal geschrieben; mit Naht läge die Arbeit in jeder Operation.
