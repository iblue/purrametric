# Trace

Der Trace zeichnet auf, was der Kernel während eines Features tut: welche Phasen wie lange laufen, welche Surface wo entsteht, welche Schnittkurve wann gefunden wird, wie oft ein Solver iteriert. Aus dieser einen Aufzeichnung entstehen das ausführliche Log im Debug-Modus, die Ansicht im [Visualizer](#visualizer) und die Zeiten und Zähler der [Tests](testen.md#performance). Name im Code: Modul `Trace`, ganz unten neben [Errors](fehler.md), [Arena](arena.md) und [Cache](cache.md), weil jede Schicht aufzeichnet.

Anforderungen:

- **Nachvollziehbar:** Was der Kernel tut, lässt sich Schritt für Schritt in der Reihenfolge ansehen, in der es passiert, mit der Geometrie jedes Schritts.
- **Zeit:** Jeder Eintrag hat einen Zeitstempel seit Beginn des Features, angezeigt in ms. Jede Phase hat ihre Dauer.
- **Ändert kein Ergebnis.** Ein Teil baut mit und ohne Trace bitgleich (geprüft in den [Tests](testen.md#determinismus)).
- **Deterministisch:** Ohne Zeitstempel und Threads ist der Trace zweier Läufe derselben Eingabe gleich, auch bei paralleler Arbeit. Zwei Traces lassen sich vergleichen, und der erste Unterschied zeigt, wo zwei Versionen des Kernels auseinanderlaufen.
- **Kostet nichts, wenn er aus ist,** und wenig, wenn nur Zeiten und Zähler aufgezeichnet werden. Dann läuft er auch im Release-Build.
- **Der Kernel ist eine Bibliothek:** Wohin der Trace geht, entscheidet die Anwendung über einen [`TraceSink`](#sink), wie beim [`BugSink`](fehler.md#die-reproduktionsdatei).

## Stufen

| Stufe | Was aufgezeichnet wird | Kosten | Wofür |
|---|---|---|---|
| `Off` | nichts | ein Vergleich pro Aufrufstelle | Standard |
| `Spans` | Beginn und Ende jedes [Spans](#spans) mit Zeit, dazu die [Zähler](#zahler) | eine Abfrage der Uhr pro Beginn und Ende, ein Hochzählen pro Zähler | Performance-Tests, Messungen im Release-Build, Zeitstrahl im Visualizer |
| `Full` | zusätzlich [Ereignisse](#ereignisse) mit Geometrie und Text | so viel, wie die Ereignisse kosten; nur zum Debuggen | Debug-Log, Visualizer |

Die Stufe gilt für ein ganzes Feature. Die Anwendung setzt sie am Bauteil (`Part.trace_level`).

## Aufbau

Ein Trace ist eine Folge von Einträgen pro Feature, `TraceRecord`. Es gibt drei Arten:

- **Spans** klammern einen Abschnitt der Arbeit: das Feature, eine Operation darin, eine Phase der Operation, ein Schritt der Phase. Spans sind geschachtelt und ergeben einen Baum mit der Dauer jedes Knotens (Flame Chart). Spans gehören nicht in innere Schleifen: Ein Span kostet zwei Abfragen der Uhr, also gibt es Spans für Phasen, nicht für einzelne Aufrufe von Newton.
- **Zähler** zählen Arbeit innerhalb eines Spans, z. B. die Schritte von Newton. Sie gehören in innere Schleifen. Das Ende eines Spans trägt die Summe der Zähler, die in ihm angefallen sind, einschließlich der inneren Spans.
- **Ereignisse** halten fest, was der Kernel gerade berechnet hat, mit Geometrie, z. B. eine Schnittkurve zweier Faces oder den Zustand der World nach dem Einprägen. Nur auf der Stufe `Full`.

Ein Ausschnitt des Debug-Logs, der Textform eines Traces (`TraceRecord.log`):

```
     0.000 ms  T0  Features        ┬ Feature Blend 1
     0.012 ms  T0  Operations      │┬ Blend
     0.013 ms  T0  Operations      ││┬ BlendDefinition
     0.214 ms  T0  Operations      ││┴ BlendDefinition  0.201 ms  NewtonSteps 112
     0.215 ms  T0  Operations      ││┬ BlendGeometry
     0.220 ms  T3  Geometry        │││  BlendSurface an Edge 41: Torus R=20 r=2
     ...
     3.871 ms  T0  Operations      ││┬ BlendSew
     3.902 ms  T5  FaceAlgorithms  │││┬ Slot 17
     3.950 ms  T5  FaceAlgorithms  ││││  Schnitt Face 12 × Face 88: 2 Kurven, 1 Berührpunkt
```

Spalten: Zeit seit Beginn des Features, Thread, Modul, Einrückung nach Span, Text. Am Ende eines Spans stehen seine Dauer und die Zähler, die nicht null sind. Einträge paralleler Phasen stehen in der Reihenfolge ihrer Plätze, nicht der Zeit (siehe [Parallele Phasen](#parallele-phasen)); die Zeitstempel zeigen trotzdem, was gleichzeitig lief.

## Klassen

### Aufzeichnen

Der Kernel ruft den Trace über die Klasse `Trace` auf. Sie hat keinen Zustand, den der Aufrufer übergeben muss: Die Aufzeichnung des laufenden Features hängt am Thread (Thread Local) und wird an der [Grenze](#an-der-grenze) angelegt.

```
class Trace
  def span(Span span, Module module, Fn() -> T body) -> T
    # Führt body aus und klammert es auf den Stufen Spans und Full mit Begin und End. Auf Off nur der Aufruf von body.
    # Bricht body ab, schließt die Grenze den Span (siehe An der Grenze).
  end

  def count(Counter counter, u64 n)
    # Zählt n zum Zähler im innersten offenen Span. Auf Off nichts.
  end

  def event(Module module, Fn() -> TraceEvent build)
    # Auf Full: ruft build auf und hängt das Ereignis an. Sonst wird build nicht aufgerufen, also auch nichts berechnet
    # oder kopiert. Was nur für den Trace gebraucht wird (z. B. ein Text oder ein Klon der World), steht deshalb in build.
  end

  def level -> TraceLevel
    # Stufe des laufenden Features, Off ohne laufende Aufzeichnung (z. B. in einem Unit Test)
  end

  def record(TraceLevel level, Fn() -> T body) -> (T, TraceRecord?)
    # Legt die Aufzeichnung für body auf diesem Thread an, mit Zeit 0 beim Aufruf, und gibt sie danach zurück.
    # Leer bei Off. Nur für die Grenze am Feature und für Tests.
  end

  def fork(usize slots) -> TraceFork
    # Für das Muster der Nebenläufigkeit: Vorbereitung einer parallelen Phase mit slots Plätzen im innersten offenen Span
  end
end

class TraceFork
  def run_slot(usize index, Fn() -> T body) -> (T, TraceBuffer)
    # Auf dem Thread, der den Platz index bearbeitet: zeichnet body in einen eigenen Puffer auf, geklammert vom Span Slot(index)
  end

  def move join!(move TraceBuffer buffers[])
    # Auf dem Thread, der die parallele Phase gestartet hat, nach dem Join: hängt die Puffer in der Reihenfolge der Plätze an
    # und zählt ihre Zähler zum offenen Span. buffers[i] gehört zum Platz i.
  end
end

class TraceBuffer
  # Einträge und Zähler eines Platzes, bis join! sie übernimmt
  TraceEntry entries[]
  CounterSet counters
end

enum TraceLevel
  Off
  Spans
  Full
end
```

Warum am Thread statt als Parameter: Aufgezeichnet wird in jeder Schicht bis hinunter zur Numerik, z. B. die Schritte von Newton. Ein Parameter für den Trace stünde in jeder Signatur jeder Schicht, auch in Callbacks. Das Thread Local verletzt keine Regel, die die Architektur sonst an globalen Zustand stellt, weil der Kernel ihn nie liest, um etwas zu entscheiden (siehe [Regeln](#regeln)), und weil er nur innerhalb von `record` existiert. Verworfen: der Trace als Parameter, aus dem genannten Grund; ein globaler Trace für alle Threads, weil dann parallele Features (verschiedene Worlds) ineinander schrieben.

### Aufzeichnung

```
class TraceRecord
  Name feature                 # z. B. Blend 1
  TraceLevel level
  TraceEntry entries[]         # In deterministischer Reihenfolge, siehe Parallele Phasen
  CounterSet counters          # Summe des ganzen Features
  bool aborted                 # Das Feature brach mit einem Bug ab, offene Spans wurden an der Grenze geschlossen

  def log -> String
    # Die Textform, eine Zeile pro Eintrag wie im Beispiel unter Aufbau
  end

  def first_difference(TraceRecord other) -> usize?
    # Index des ersten Eintrags, in dem sich self und other unterscheiden, ohne time und thread. Werte von Ereignissen werden
    # über ihre Zeichnung verglichen (TraceValue.render). Leer, wenn beide gleich sind.
  end

  def render(f64 chord, f64 angle) -> RenderedTrace
    # Zeichnet alle Werte aller Ereignisse mit dieser Genauigkeit (TraceValue.render) und gibt den Trace ohne Verweise auf
    # Objekte des Kernels zurück, z. B. um ihn in eine Datei zu schreiben oder an die UI zu schicken
  end
end

class TraceEntry
  u64 time                     # ns seit Beginn des Features, monotone Uhr. Angezeigt in ms. Nicht deterministisch.
  u32 thread                   # Nummer des Threads, 0 für den Thread des Features. Nicht deterministisch.
  Module module                # Schicht, die aufgezeichnet hat (Module aus Errors)
  TraceItem item
end

enum TraceItem
  Begin(Span span)
  End(Span span, CounterSet counters)   # counters: was im Span angefallen ist, einschließlich der inneren Spans
  Event(TraceEvent event)
end
```

### Ereignisse

```
class TraceEvent
  String text                  # Für Entwickler, z. B. "Schnitt Face 12 × Face 88: 2 Kurven". Nie für die UI des Anwenders.
  TraceObject objects[]        # Objekte der World, die das Ereignis betrifft, für die Auswahl im Visualizer
  Shared<TraceValue> values[]  # Was gezeichnet wird
end

value class TraceObject
  TopologyKind kind            # Aus Errors
  u32 index                    # Index der ID, z. B. FaceId.index. Gilt in der World des Features.
end

trait TraceValue
  def describe -> String
    # Kurze Beschreibung für das Log, z. B. "Torus R=20 r=2"
  end

  def render(mut TraceCanvas canvas)
    # Zeichnet sich mit den Grundformen der Leinwand, mit der Genauigkeit canvas.chord und canvas.angle
  end
end

class TraceCanvas
  f64 chord                    # Größte Abweichung der Zeichnung von der Geometrie, in mm
  f64 angle                    # Größter Winkel zwischen benachbarten Normalen bzw. Tangenten, in rad

  def points!(f64 xyz[])                                 # Punkte, je drei Koordinaten
  def polyline!(f64 xyz[])                               # Linienzug
  def triangles!(f64 xyz[], f64 normals[], u32 indices[]) # Dreiecksnetz mit Normalen pro Punkt
  def frame!(f64 axes[])                                 # Koordinatensystem, z. B. eines Sketches: Ursprung, x-, y- und z-Achse, je drei Koordinaten
end
```

Der Trace liegt ganz unten und kennt keine Kurven, Flächen oder Topologie. Werte sind deshalb ein Trait, den die Schicht implementiert, zu der sie gehören, und jede Schicht zeichnet ihre Werte mit dem, was sie kann:

| Wert | Modul | Zeichnet sich als |
|---|---|---|
| `TracedPoints` | Numerik | Punkte (`Vec3[]`) |
| `TracedCurve` | Geometrie | Curve mit Parameterbereich, als Linienzug durch Auswertung |
| `TracedSurface` | Geometrie | Surface mit Bereich in (u, v), als Netz über ein Gitter durch Auswertung. Unbeschränkte Surfaces (z. B. eine Plane) brauchen den Bereich vom Aufrufer, z. B. die Box des Face in (u, v). |
| `TracedPCurve` | Geometrie | PCurve auf ihrer Surface, als Linienzug von Surface ∘ PCurve |
| `TracedWorld` | Auswertung | ein Klon der World, als Tessellierung aller Bodies oder ausgewählter Faces, dazu die Edges als Linienzüge |

Geometrie ist unveränderlich und geteilt (siehe [Unveränderlich und geteilt](geometrie.md#unveranderlich-und-geteilt)), ein Wert hält deshalb nur einen Verweis und kopiert nichts. Ein Klon der World kostet O(1) (siehe [Arena](arena.md)); Speicher kostet er erst, wenn die World danach weiter verändert wird, weil dann die geänderten Pfade kopiert werden. Gezeichnet wird erst, wenn jemand den Trace ansieht oder schreibt (`TraceRecord.render`), nicht beim Aufzeichnen, sodass die Zeiten des Features nicht verfälscht werden.

Aufruf, z. B. in Phase 3 des Booleans:

```
# a und b sind die FaceIds des Paars, result ist das Ergebnis ihres Schnitts.
# intersection_text baut den Text, z. B. "Schnitt Face 12 × Face 88: 2 Kurven"; er wird nur auf Full berechnet.
Trace.event(FaceAlgorithms, || TraceEvent.new(
  intersection_text(a, b, result),
  [TraceObject.new(Face, a.index), TraceObject.new(Face, b.index)],
  result.curves.map(|c| Shared.new(TracedCurve.new(c.curve, c.t0, c.t1)))))
```

Welche Ereignisse eine Operation aufzeichnet, steht bei der Operation. Als Regel zeichnet jede Phase, die Geometrie erzeugt, die erzeugte Geometrie auf, und jede Phase, die die World verändert, zeichnet an ihrem Ende die World auf (`TracedWorld`). So zeigt der Visualizer erst die Surfaces, dann die Schnittkurven Paar für Paar, dann das Ergebnis jeder Phase.

## Spans

Jeder Span ist eine Variante des Enums `Span`. Eine neue Variante kommt zuerst in dieses Verzeichnis, wie die Fehler ins [Verzeichnis der Fehler](fehler.md#verzeichnis). Von oben nach unten:

```
enum Span
  # Features
  Feature(Name feature)
  Naming                       # Benennen am Ende des Features (Namer.finish!)
  # Operationen
  PlanarSheet
  Extrude
  Import                       # import_solids!: Solids aus einer Beschreibung des Randes
  Boolean
  BooleanPresort               # Phasen 1 bis 8 des Booleans
  BooleanEvents
  BooleanCurves
  BooleanGroup
  BooleanImprint
  BooleanClassify
  BooleanAssemble
  BooleanCheck
  Blend
  BlendDefinition              # Phasen A bis D des Blends
  BlendGeometry
  BlendSew
  BlendCheck
  # Auswertung
  Tessellation
  MassProperties
  DeepCheck
  # Sketch
  SketchSolve
  # Für alle Schichten
  Slot(u32 index)              # Ein Platz einer parallelen Phase, siehe Parallele Phasen
  # Wächst mit den Operationen
end
```

## Zähler

Zähler zählen Arbeit, die in inneren Schleifen anfällt. Weil der Kernel deterministisch rechnet, sind sie auf jeder Maschine gleich; die [Tests](testen.md#zahler) vergleichen sie mit dem Snapshot. Von oben nach unten:

| Zähler | Modul | Zählt |
|---|---|---|
| `CandidatePairs` | Operationen | Kandidatenpaare nach dem Vorsortieren (Boolean: Vertices, Edges und Faces; Blend: Sheet-Stücke gegen Vertices, Edges und Faces und gegeneinander) |
| `FaceIntersections` | Face-Algorithmen | Schnitte zweier Faces |
| `Classifications` | Face-Algorithmen | Klassifikationen eines Punkts bezüglich eines Face oder Bodys |
| `ClassifyRetries` | Face-Algorithmen | Verschiebungen des Punkts in `classify`, weil die Strecke nicht entscheidbar war (siehe [Punkt im Face](face-algorithmen.md#punkt-im-face)) |
| `SurfaceIntersections` | Geometrische Algorithmen | Schnitte zweier Surfaces |
| `CurveSurfaceIntersections` | Geometrische Algorithmen | Schnitte von Curve und Surface |
| `Projections` | Geometrische Algorithmen | Projektionen eines Punkts auf eine Curve oder Surface |
| `MarchingSteps` | Geometrische Algorithmen | Schritte beim Verfolgen einer Schnittkurve |
| `SurfaceEvaluations` | Geometrie | Auswertungen einer Surface (Punkt oder Ableitungen) |
| `CurveEvaluations` | Geometrie | Auswertungen einer Curve |
| `Fits` | Geometrie | gebaute Fits prozeduraler Geometrie (siehe [Cache](cache.md)) |
| `NewtonSolves` | Numerik | Aufrufe von Newton |
| `NewtonSteps` | Numerik | Schritte von Newton, über alle Aufrufe |
| `NotConverged` | Numerik | Solver, die mit `NotConverged` endeten |
| `GaussNewtonSteps` | Numerik | Schritte von Gauß-Newton, z. B. im Sketch |
| `RootSteps` | Numerik | Schritte der Nullstellensuche einer Funktion |
| `QuadratureIntervals` | Numerik | Teilintervalle bzw. Dreiecke der adaptiven Quadratur |
| `LeafCopies` | Arena | kopierte Blätter beim Schreiben (Path Copying), ein Maß für den Speicher, den ein Feature neu belegt |

```
enum Counter
  # Varianten wie in der Tabelle, in derselben Reihenfolge
end

class CounterSet
  u64 values[COUNTER_COUNT]    # Ein Wert pro Variante von Counter, Index ist die Variante

  def +(CounterSet other) -> CounterSet
  def get(Counter counter) -> u64
end
```

`COUNTER_COUNT` ist die Anzahl der Varianten von `Counter`. Das Hochzählen kostet auf der Stufe `Spans` eine Addition in den Puffer des Threads, keine atomare Operation. Die Auswertung einer Surface kostet ein Vielfaches davon; ob `SurfaceEvaluations` trotzdem messbar kostet, ist offen.

## Parallele Phasen

Parallele Phasen laufen nach dem Muster der [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit): eine Liste fester Länge, jedes Ergebnis in seinem Platz, danach ein Thread, der die Plätze in Index-Reihenfolge verarbeitet. Der Trace folgt demselben Muster:

1. `Trace.fork(n)` vor der Phase.
2. Jeder Platz läuft in `run_slot(i, …)` und zeichnet in seinen eigenen Puffer auf, ohne Sperre.
3. Nach dem Join hängt `join!` die Puffer in der Reihenfolge der Plätze an.

Damit ist die Reihenfolge der Einträge eine Funktion der Eingabe, egal welcher Thread welchen Platz wann bearbeitet hat. Die Summen der Zähler sind es ohnehin, weil die Addition ganzer Zahlen nicht von der Reihenfolge abhängt. Nicht deterministisch sind nur `time` und `thread`, und die werden beim Vergleich zweier Traces übergangen.

Die Stelle, an der der Kernel das Muster der Nebenläufigkeit umsetzt, ruft `fork`, `run_slot` und `join!` auf; die einzelnen Algorithmen tun es nicht selbst.

## An der Grenze

Die Grenze am Feature (siehe [Die Grenze](fehler.md#die-grenze)) legt die Aufzeichnung an. `Part.regenerate!` und `Part.preview` führen jedes Feature so aus:

```
(result, record) = Trace.record(part.trace_level, || Trace.span(Feature(name), Features, ||
  Bug.guard(|| feature.regenerate(ctx))))
```

`Bug.guard` liegt innerhalb von `record`, also endet `record` immer normal, auch bei einem Bug. Spans, die der Abbruch offen gelassen hat, schließt `record` mit der Zeit des Abbruchs und setzt `aborted`. Danach, in dieser Reihenfolge:

1. Bei einem Bug wird zuerst die Reproduktionsdatei geschrieben, wie bisher.
2. Ist ein `TraceSink` gesetzt, bekommt er die Aufzeichnung, bei Erfolg, Scheitern und Bug.

Zeit 0 ist der Beginn des Features. Der [Neubau der Familie](naming.md#neubau-der-familie) im Hintergrund läuft auf `Off`, weil er dieselben Ergebnisse noch einmal berechnet.

Eine Reproduktionsdatei enthält keinen Trace. Weil der Kernel deterministisch rechnet, entsteht der Trace beim Nachstellen mit `Full` genau so, wie er beim Anwender entstanden wäre.

## Sink

```
trait TraceSink
  # Von der Anwendung am Bauteil gesetzt (Part.trace_sink). Bekommt die Aufzeichnung jedes Features, sobald es fertig ist.
  # Der Kernel liefert eine Implementierung, die das Log als Text und den gezeichneten Trace in ein Verzeichnis schreibt,
  # eine Datei pro Feature, benannt nach Feature und Zeit. Die UI setzt eine, die die Aufzeichnung an den Visualizer gibt.
  def write!(move TraceRecord record)
end
```

Der Sink bekommt den Trace mit seinen Verweisen auf Geometrie und World. Will er ihn speichern oder über eine Prozessgrenze schicken, zeichnet er ihn vorher mit `TraceRecord.render`. Das Format der Datei ist offen (siehe [Offene Fragen](#offene-fragen)).

## Regeln

- **Der Kernel liest den Trace nie, um etwas zu entscheiden.** Kein Code verzweigt nach einem Zähler, einer Zeit oder der Stufe, außer um zu entscheiden, ob er aufzeichnet. Sonst wäre ein Ergebnis davon abhängig, ob jemand zusieht.
- **Was nur der Trace braucht, steht in `build`.** Ein Text, eine Kopie oder eine Berechnung für ein Ereignis wird nur auf `Full` ausgeführt.
- **Spans für Phasen, Zähler für Schleifen.** Ein Span pro Aufruf eines Solvers würde die Messung verfälschen, die er liefern soll.
- **Einträge paralleler Phasen nur über `run_slot`.** Ein Thread, der ohne Platz aufzeichnet, gehört zu keiner Reihenfolge.

## Visualizer

Der Visualizer ist Teil der UI, die parallel zum Kernel entsteht. Er zeigt einen gezeichneten Trace (`RenderedTrace`) und braucht vom Kernel nichts weiter. Was er können soll:

- **Zeitstrahl:** Die Spans als Flame Chart über der Zeit, eine Zeile pro Thread, mit Dauer und Zählern beim Darüberfahren. Parallele Phasen zeigen, wie gut die Threads ausgelastet waren.
- **Schritt für Schritt:** Ein Regler über die Einträge in ihrer Reihenfolge. Die 3D-Ansicht zeigt die letzte World vor dem gewählten Eintrag und alle Werte der Ereignisse seitdem, der gewählte Eintrag hervorgehoben. Vor und zurück mit der Tastatur.
- **Filter** nach Modul, Span und Text.
- **Auswahl:** Ein Klick auf ein Objekt zeigt alle Ereignisse, die es in `objects` nennen.
- **Vergleich zweier Traces:** Beide nebeneinander, beim ersten Unterschied (`first_difference`) angehalten, z. B. dasselbe Teil mit der alten und der neuen Version des Kernels.
- **Gescheiterte Tests:** Das Ergebnis über der Referenzform, eingefärbt nach Abstand, die Stelle der größten Abweichung (`TestFailure.position`) markiert, dazu der Trace des Features.

## Konstanten

Modul: `Trace`. Die einzige Konstante ist `COUNTER_COUNT`, die Anzahl der Varianten von `Counter`; sie folgt aus dem Enum. Die Genauigkeit der Zeichnung (`chord`, `angle`) wählt, wer zeichnet.

## Entscheidungen

| Regel | Gilt für |
|---|---|
| Log, Visualizer, Zeiten und Zähler kommen aus einer Aufzeichnung, dem Trace | alle Schichten |
| Drei Stufen: `Off`, `Spans` (Zeiten und Zähler), `Full` (dazu Ereignisse mit Geometrie). Gesetzt pro Bauteil. | Features |
| Zeit in ns seit Beginn des Features, angezeigt in ms | Trace |
| Der Trace ändert kein Ergebnis; der Kernel liest ihn nie, um etwas zu entscheiden | alle Schichten |
| Parallele Phasen zeichnen pro Platz auf und werden in Index-Reihenfolge zusammengesetzt; ohne Zeit und Thread ist der Trace deterministisch | alle Schichten |
| Die laufende Aufzeichnung hängt am Thread, nicht an einem Parameter | alle Schichten |
| Werte von Ereignissen sind ein Trait, den die Schicht implementiert, zu der sie gehören, und werden erst beim Ansehen gezeichnet | alle Schichten |
| Die Anwendung bestimmt über den `TraceSink`, wohin der Trace geht | Features |
| Eine Reproduktionsdatei enthält keinen Trace; er entsteht beim Nachstellen | Errors |

## Offene Fragen

- Das Format eines gezeichneten Traces in einer Datei und auf dem Weg zur UI, z. B. ein binäres Format für die Netze und Linienzüge und Text für den Rest. Hängt mit dem eigenen Dateiformat zusammen (siehe [Offene Fragen im Schichtenmodell](schichtenmodell.md#offene-fragen)).
- Ob der Visualizer eine Aufzeichnung schon während des Features sehen soll (live), z. B. nach jedem abgeschlossenen Span der obersten Ebene. Die Reihenfolge paralleler Phasen steht erst nach dem Join fest.
- Ob `TracedWorld` die World ganz zeichnet oder nur, was sich seit dem letzten `TracedWorld` geändert hat ([`Arena.diff`](arena.md#vergleichen)). Bei 20.000 Faces und einer Aufzeichnung pro Phase ist das ein großer Unterschied.
- Was die Stufe `Spans` im Release-Build wirklich kostet, besonders `SurfaceEvaluations` und `CurveEvaluations`. Ist es messbar, wird der Zähler im Release-Build entfernt (z. B. über eine Option beim Kompilieren), nicht die Stufe.
- Wo die Stelle liegt, die das Muster der Nebenläufigkeit umsetzt (siehe [Parallele Phasen](#parallele-phasen)). Sie ist bisher nur als Muster beschrieben.
- Welche Uhr im WebAssembly verwendet wird und wie fein sie auflöst. Browser vergröbern die Zeit aus Sicherheitsgründen.
