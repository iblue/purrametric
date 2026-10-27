# Tests

Dieses Dokument legt fest, wie der Kernel getestet wird: in welchen Suites, woran ein Test erkennt, ob ein Teil richtig gebaut wurde, wie Änderungen freigegeben werden und wie die Performance geprüft wird. Name im Code: Modul `Testing`. Es gehört nicht zum Kernel, sondern liegt über ihm und verwendet nur die öffentliche Schnittstelle (Features, Auswertung, Sketch), mit zwei Ausnahmen für Entwickler: den [Trace](trace.md) und die [Reproduktionsdatei](fehler.md#die-reproduktionsdatei). Die Unit Tests liegen dagegen in den Modulen, die sie testen.

Anforderungen:

- **Schnelle Rückmeldung.** Was vor jedem Commit läuft, dauert höchstens `UNIT_SUITE_BUDGET`. Was lange läuft, läuft in der CI oder nachts.
- **Kein bitgenauer Vergleich als Urteil.** Der Kernel rechnet bitgenau reproduzierbar (siehe [Determinismus](numerik.md#determinismus)), aber während der Entwicklung ändern sich Ergebnisse von Features ständig: Volumen, Koordinaten, die Anzahl der Faces, Edges und Vertices. Ein Test vergleicht deshalb die Form, nicht die Bits und nicht die Zerlegung in Faces. Bitgenau geprüft wird nur der Determinismus selbst.
- **Jede Änderung wird sichtbar,** auch wenn sie kein Fehler ist, damit niemand eine Änderung übersieht, die er nicht beabsichtigt hat.
- **Performance ist Teil der Tests,** damit z. B. ein schlecht konvergierender Solver früh auffällt und nicht erst beim Anwender.
- **Jeder gefundene Bug wird zum Test.**

## Suites

| Suite | Wann | Budget | Build | Inhalt | Ein Fehler |
|---|---|---|---|---|---|
| Unit | vor jedem Commit | `UNIT_SUITE_BUDGET` | Debug-Build | das Nötigste jeder Komponente, Schicht für Schicht | verhindert den Commit |
| Part | bei jedem Push in der CI | `PART_SUITE_BUDGET` | Debug-Build mit vollem `check_topology` nach jeder Operation (siehe [Invarianten](topologie.md#invarianten)); die Messung der Performance im Release-Build auf der [Referenzmaschine](#referenzmaschine) | handverlesene Teile, die funktionieren sollen, Regressionstests für Bugs, erwartete Fehlschläge, Parameter Sweeps | verhindert den Merge |
| Library | nachts | so lang wie nötig, verteilt auf Prozesse | Release-Build | alle Teile der [Library](#library), heruntergeladen und gebaut | wird im Bericht gemeldet und als Part-Test nachgestellt |

Die Suites unterscheiden sich in dem, was sie wissen: Ein Unit Test kennt das genaue Ergebnis einer Komponente. Ein Part-Test kennt die Form, die herauskommen soll, und die Erwartungen, die sein Autor als hart markiert hat. Ein Teil der Library kennt nur die Form, die ein anderer Kernel gebaut hat.

## Prüfungen

Woran ein Test erkennt, ob ein Teil richtig gebaut ist, von hart nach weich. Die Grundregel: **Verglichen wird die Form, nicht die Zerlegung.** Ein Teil mit 7 statt 6 Faces kann richtig sein, wenn es dieselbe Punktmenge ist. Ob die zusätzliche Face trotzdem ein Fehler ist (z. B. zwei Faces auf derselben Ebene, die hätten verschmolzen werden müssen), entscheidet der Autor des Tests, indem er die Anzahl als harte Erwartung angibt.

### Gültigkeit

Gilt für jedes gebaute Teil in jeder Suite, ohne dass ein Test es angibt:

- Kein Feature bricht mit einem Bug ab (`FeatureError.Internal`, siehe [Fehler](fehler.md#zwei-arten)).
- `deep_check` jedes Bodys ist leer (siehe [Prüfung](auswertung.md#prufung)). Das schließt die [Euler-Poincaré-Formel](topologie.md#euler-poincare) jeder Shell ein.

Allein diese Prüfung fängt die meisten Bugs eines Kernels: Ein falsch gebautes Teil ist fast immer auch ein ungültiges.

### Eigenschaften ohne Sollwert

Beziehungen zwischen mehreren Ergebnissen, die immer gelten müssen. Sie brauchen kein erwartetes Ergebnis und lassen sich deshalb auf jedes Teil anwenden (metamorphe Tests):

| Beziehung | Prüft |
|---|---|
| V(A ∪ B) + V(A ∩ B) = V(A) + V(B), V(A − B) = V(A) − V(A ∩ B) | Boolean: Klassifikation und Zusammenbau |
| A ∪ B und B ∪ A haben dieselbe Form, ebenso A ∩ B und B ∩ A | Boolean: keine Abhängigkeit von der Reihenfolge der Operanden |
| Ein Teil, dessen Sketches und Ebenen mit einer starren Bewegung T verschoben und gedreht sind, hat die Form T(Ergebnis) | alle Operationen: keine Abhängigkeit von der Lage im Raum, keine versteckten Sonderfälle für achsparallele Geometrie |
| [Parameter Sweep](#parameter-sweeps): Ein Parameter wird in kleinen Schritten verändert, Volumen und Topologie ändern sich stetig | Stabilität: kein „Flackern“ zwischen Erfolg und Fehlschlag, keine Sprünge |

Die Toleranz des Volumens wird nicht frei gewählt, sondern aus der Form abgeleitet: Weicht die Oberfläche eines Bodys um höchstens d von einer anderen ab, ändert sich das Volumen um höchstens A · d, mit A der Oberfläche. Für zwei Volumen gilt deshalb |V₁ − V₂| ≤ A · `SHAPE_DISTANCE` + 2 · `MASS_TARGET`.

Ebenso für den Schwerpunkt c: Verschiebt sich die Oberfläche um höchstens d, ändert sich ∫ x dV um höchstens A · d · D und das Volumen um höchstens A · d, mit D der Diagonale der Bounding Box. Daraus folgt |c₁ − c₂| ≤ 2 · A · `SHAPE_DISTANCE` · D / V. Für die Oberfläche gibt es keine solche Schranke, weil sie bei gleichem Abstand mit der Krümmung beliebig wachsen kann (eine Oberfläche, die mit kleiner Amplitude wellt, ist viel größer); sie wird relativ mit `AREA_TOLERANCE` verglichen.

In den unteren Schichten gibt es die entsprechende Prüfung ohne Sollwert über **Residuen** und eine **Referenzimplementierung**: Ein Schnittpunkt zweier Kurven muss auf beiden liegen, eine Projektion muss senkrecht stehen. Ob alle Schnitte gefunden wurden, prüft ein langsamer, einfacher Algorithmus, z. B. dichtes Abtasten oder Unterteilung bis zur linearen Auflösung, gegen den schnellen (siehe [Unit Tests](#unit-tests)).

### Vergleich mit einer Referenzform

Der Abstand zweier Formen ist der Hausdorff-Abstand ihrer Oberflächen, geschätzt über Stichproben in beide Richtungen: Punkte auf der einen Form werden auf die andere projiziert und umgekehrt, der größte Abstand zählt. Die Stichproben sind die Punkte der Tessellierung mit `SHAPE_SAMPLE_QUALITY` und die Schwerpunkte ihrer Dreiecke.

| Referenz | Woher | Höchster Abstand |
|---|---|---|
| Body | ein freigegebenes früheres Ergebnis oder ein Teil, das anders gebaut wurde (z. B. derselbe Quader aus einem Extrude und aus einem Boolean) | `SHAPE_DISTANCE` |
| Analytisch | Volumen, Fläche und Schwerpunkt, die sich ausrechnen lassen, z. B. bei Quader, Zylinder, Kugel und Torus | über das Volumen wie oben |
| B-Rep eines anderen Kernels | das STEP eines Teils der [Library](#library), importiert | über Volumen, Fläche und Schwerpunkt wie oben, siehe [Vergleich mit der Referenzform](#vergleich-mit-der-referenzform) |

Neben dem Abstand werden Kennzahlen verglichen, die nicht von der Zerlegung abhängen: Anzahl der Bodies, Shells und Löcher (Genus), Solid oder Sheet, Volumen, Oberfläche, Schwerpunkt und Bounding Box.

### Snapshot und Freigabe

Zu jedem Test liegt ein [Snapshot](#snapshot) im Repository: der Hash der Bits des Ergebnisses, die Anzahl der Objekte jeder Art, die Namen der Faces, die Kennzahlen, die Zeiten und die [Zähler](trace.md#zahler). Ein Lauf vergleicht sein Ergebnis mit dem Snapshot in drei Stufen:

| Befund | Urteil | Folge |
|---|---|---|
| Hash gleich | `Unchanged` | bestanden, still |
| Hash anders, alle Prüfungen bestanden | `Changed` | bestanden, wird gemeldet mit dem, was sich geändert hat (z. B. „Faces 6 → 7, Volumen gleich innerhalb der Toleranz“). Freigabe mit einem Befehl für alle geänderten Tests. |
| Gültigkeit, eine Eigenschaft, der Vergleich mit der Referenz, eine harte Erwartung oder die Performance verletzt | `Failed` | gescheitert, mit Diff im [Visualizer](trace.md#visualizer) |

So zeigt der Hash *jede* Änderung an, entscheidet aber nicht über Bestanden oder Gescheitert. Eine Änderung, die alle Prüfungen besteht, ist eine erwartete Folge der Entwicklung und wird gesammelt freigegeben. Die Freigabe schreibt die neuen Snapshots und wird mit der Änderung am Kernel committet, sodass im Diff des Commits steht, was sich an welchen Teilen geändert hat.

Der Hash wird über den Zustand nach `compact` im eigenen Dateiformat gebildet: `compact` nummeriert die IDs neu und deterministisch, also hängt der Hash nur vom Ergebnis ab, nicht von verbrauchten IDs (siehe [compact](arena.md#compact)).

### Determinismus

Hier und nur hier wird bitgenau verglichen, weil die Architektur es garantiert (siehe [Determinismus](numerik.md#determinismus) und [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit)). Jeder Part-Test liefert denselben Hash:

- mit einem Thread und mit allen Threads der Maschine,
- mit dem Trace auf `Off` und auf `Full` (der Trace darf kein Ergebnis beeinflussen, siehe [Trace](trace.md#regeln)),
- nativ und als WebAssembly; dieser Teil läuft nachts, weil er einen zweiten Build braucht.

Ein Unterschied ist immer ein Bug und gilt als `Failed`, auch wenn beide Ergebnisse alle anderen Prüfungen bestehen.

### Erwartete Fehlschläge

Ein Teil, das scheitern muss, z. B. ein Blend, dessen Radius größer ist als die Faces, an denen er anliegt. Der Test gibt das Feature und die Variante des `FeatureError` an. Scheitert es anders, an einem anderen Feature oder gar nicht, ist der Test gescheitert. Ein Bug ist nie ein erwarteter Fehlschlag.

## Unit Tests

Die Unit Tests prüfen das Nötigste jeder Komponente: den Normalfall jeder öffentlichen Methode und die Sonderfälle, die ihre Beschreibung nennt. Ganze Teile gehören in die Part-Tests. Ein einzelner Unit Test dauert höchstens `UNIT_TEST_MAX_TIME`; was länger braucht, gehört ebenfalls in die Part-Tests. In den unteren Schichten ist das Ergebnis genau bekannt und darf genau verglichen werden, soweit es kombinatorisch ist.

| Schicht | Was | Woran erkannt |
|---|---|---|
| [Features](features.md) | kleine Teile wie Quader und Zylinder | Namen der Objekte genau, Anzahlen genau |
| [Operationen](operationen.md) | jede Operation auf einfachen Eingaben, z. B. `extrude!` eines Rechtecks | `check_topology`, Anzahlen genau, Volumen analytisch |
| [Auswertung](auswertung.md) | Massen und Tessellierung von Körpern, die sich ausrechnen lassen | Volumen, Fläche, Schwerpunkt und Trägheit analytisch; Abweichung des Netzes höchstens `chord` |
| [Face-Algorithmen](face-algorithmen.md) | `classify` und `classify_against`, Schnitt zweier Faces | gegen eine Referenzimplementierung, z. B. die Klassifikation über ein feines Netz |
| [Topologie](topologie.md) | Navigation, Änderungen, `check_topology`; [`cut_ring!`](topologie.md#faces-teilen) mit einem Loch in einer Ebene, einer Kappe auf einer Kugel, einem Ring um einen Zylindermantel, einem Ring um ein Torus-Band und einem Meridian auf einem ganzen Torus, der nicht trennt | genau, rein kombinatorisch; auch zufällige Folgen von Änderungen, nach denen jede Invariante gelten muss |
| [Sketch](sketch.md) | Solver, Regions, Profile, [Ableitungen](sketch.md#ableitungen) | Residuen unter der Sketch-Auflösung; Regions und Profile genau; jede Ableitung beider Stufen an zufälligen Lagen gegen zentrale Differenzenquotienten |
| [Geometrische Algorithmen](geometrische-algorithmen.md) | Schnitte, Projektionen, `check_geometry` | Residuen; Vollständigkeit gegen eine Referenzimplementierung durch Unterteilung |
| [Geometrie](geometrie.md) | Auswertung jeder Kurve und Fläche; Boxen, Normalen- und Tangentenkegel jedes Typs, auch der prozeduralen ([Methoden der prozeduralen Typen](geometrie.md#methoden-der-prozeduralen-typen)); bei NURBS zusätzlich Konstruktor und Spans ([Tests der NURBS](nurbs.md#tests)) | gegen die geschlossene Formel; Ableitungen gegen Differenzenquotienten; Boxen und Kegel gegen eine dichte Abtastung; `transformed` gegen die transformierte Auswertung, mit und ohne Spiegelung |
| [Numerik](numerik.md) | Solver, lineare Algebra, Quadratur | Funktionen mit bekannten Nullstellen und Integralen; die Anzahl der Schritte ist deterministisch und wird genau geprüft |
| [Namen](naming.md), [Arena](arena.md), [Cache](cache.md) | wie in den Dokumenten beschrieben, z. B. [Tests der Arena](arena.md#tests) | genau |

## Part-Tests

Ein Part-Test ist ein Bauteil mit Erwartungen. Was immer gilt (die [Gültigkeit](#gultigkeit) und der [Determinismus](#determinismus)), steht nicht im Test; der Test gibt nur an, was darüber hinausgeht.

```
class PartTest
  String name                  # Eindeutig und stabil, z. B. "extrude/box". Schlüssel des Snapshots.
  PartSource source
  Expectation expectations[]
end

enum PartSource
  Build(Fn() -> Part build)    # Im Testcode mit der API gebaut
  File(String path)            # Bauteil im eigenen Dateiformat
  Bug(String path)             # Reproduktionsdatei eines Bugs (BugFile): Regressionstest, siehe unten
end

enum Expectation
  # Hart: verletzt heißt Failed, unabhängig vom Snapshot
  Fails(usize feature, Fn(FeatureError) -> bool matches)   # Muss an Feature Nummer feature scheitern, mit einem Fehler, auf den matches passt
  Count(Name body, TopologyKind kind, usize count)         # Genau so viele Objekte der Art im Body
  FaceNames(Name body, Name faces[])                       # Genau diese Namen der Faces, in beliebiger Reihenfolge
  Volume(Name body, f64 volume)                            # Toleranz aus der Oberfläche abgeleitet, siehe Eigenschaften ohne Sollwert
  Area(Name body, f64 area)                                # Relative Toleranz AREA_TOLERANCE
  Centroid(Name body, Vec3 centroid)                       # Toleranz aus der Oberfläche abgeleitet, siehe Eigenschaften ohne Sollwert
  Shape(Name body, String reference)                       # Abstand zum Body im Bauteil der Datei reference höchstens SHAPE_DISTANCE
end
```

`TopologyKind` steht im [Verzeichnis der Fehler](fehler.md#verzeichnis). Bodies werden über ihre [Namen](naming.md#namen) angesprochen, wie in der öffentlichen Schnittstelle.

**Regressionstests für Bugs.** Wird ein Bug behoben, wird seine Reproduktionsdatei zum Part-Test (`PartSource.Bug`). Sie enthält das Bauteil und den Zustand vor dem Feature (siehe [Die Reproduktionsdatei](fehler.md#die-reproduktionsdatei)), der Test läuft also ab dem Feature, an dem der Bug auftrat. Er besteht, wenn das Feature ohne Bug durchläuft, das Ergebnis gültig ist und die Erwartungen gelten, die der Entwickler beim Beheben hinzugefügt hat. Dasselbe gilt für ein Teil der Library, das im Bericht als Regression auftaucht: Es wird als Part-Test übernommen, sobald es untersucht ist.

### Beziehungen

Die [Eigenschaften ohne Sollwert](#eigenschaften-ohne-sollwert) bauen mehrere Teile und vergleichen sie. Sie werden als Code im Test geschrieben und verwenden diese Prüfungen:

```
class ShapeCheck
  def same_shape(State a, Name body_a, State b, Name body_b) -> Result<(), TestFailure>
    # Abstand der Formen höchstens SHAPE_DISTANCE, gleiche Kennzahlen, die nicht von der Zerlegung abhängen
    # (Bodies, Shells, Genus, Solid oder Sheet), Volumen, Oberfläche und Schwerpunkt innerhalb ihrer Toleranzen
  end

  def distance(State a, Name body_a, State b, Name body_b) -> f64
    # Geschätzter Hausdorff-Abstand: Stichproben der Tessellierung beider Bodies mit SHAPE_SAMPLE_QUALITY (Punkte und
    # Schwerpunkte der Dreiecke), jeweils projiziert auf den anderen Body (Abstände der Auswertung). Der größte Abstand.
  end

  def boolean_volumes(Fn(BoolOp) -> Part build, Name body) -> Result<(), TestFailure>
    # Baut das Teil mit Union, Intersect und Subtract sowie die beiden Operanden allein und prüft die Volumenidentitäten.
    # build(op) liefert das Bauteil, dessen letztes Feature der Boolean mit op ist.
  end

  def rigid_motion(Fn(Transform) -> Part build, Transform motion, Name body) -> Result<(), TestFailure>
    # Baut build(Identität) und build(motion) und prüft, dass der zweite Body die Form des ersten nach motion hat.
    # build(t) legt alle Sketches und Ebenen des Teils mit t in den Raum.
  end
end

class TestFailure
  String test
  String reason                # Für den Entwickler: welche Prüfung, mit den Zahlen
  Vec3? position               # Stelle der größten Abweichung, für den Visualizer
end
```

Für `rigid_motion` werden Bewegungen ohne Sonderlage gewählt, also Drehungen um schiefe Achsen mit Winkeln, die keine Vielfachen von π / 2 sind, damit achsparallele Abkürzungen im Code nicht greifen.

### Parameter Sweeps

Ein Parameter Sweep baut ein Teil für eine Folge von Werten eines Parameters, z. B. den Radius eines Blends von klein bis zu dem Wert, an dem er scheitern muss.

```
class ParameterSweep
  String name
  Fn(f64) -> Part build        # Das Bauteil für den Wert p des Parameters
  Name body                    # Der Body, dessen Volumen und Topologie verfolgt werden
  f64 from
  f64 to
  usize steps                  # Anzahl der Werte, gleichmäßig von from bis to; ohne Angabe SWEEP_STEPS
  f64 transitions[]            # Werte, an denen sich die Topologie ändern darf, z. B. wo ein Blend eine Nachbar-Face aufzehrt

  def run -> Result<SweepResult, TestFailure>
    # Baut alle Werte, prüft jedes gebaute Teil auf Gültigkeit und dann die Regeln unten
  end
end

class SweepResult
  f64 values[]
  bool built[]                 # Ob das Teil für values[i] gebaut wurde
  f64 volumes[]                # Leer, wo nicht gebaut
  usize faces[]                # Anzahl der Faces, leer, wo nicht gebaut
end
```

Regeln:

1. **Kein Flackern.** Ein Fehlschlag zwischen zwei Erfolgen oder ein Erfolg zwischen zwei Fehlschlägen ist immer ein Fehler. Erlaubt sind nur Bereiche: gebaut bis zu einem Wert, danach gescheitert, oder umgekehrt.
2. **Topologie ändert sich nur an Übergängen.** Ändert sich die Anzahl der Faces, Edges oder Vertices zwischen zwei benachbarten Werten, muss zwischen ihnen ein Wert aus `transitions` liegen.
3. **Keine Sprünge im Volumen.** Ist |V(pᵢ₊₁) − V(pᵢ)| größer als `SWEEP_JUMP_FACTOR` mal der Median aller |V(pⱼ₊₁) − V(pⱼ)|, muss zwischen den beiden Werten ein Übergang liegen.

## Library

Die Library besteht aus echten Teilen mit ihrer Feature-Historie, nicht aus importierten Bodies: Jedes Teil wird vom Kernel aus seinen Features gebaut und mit der Form verglichen, die ein anderer Kernel aus denselben Features gebaut hat. Die Teile liegen nicht im Repository. Im Repository liegen ein [Manifest](#manifest) mit der Quelle und die Ergebnisse; die Suite liest die Teile aus den Archiven des Datensatzes in einem Verzeichnis des Entwicklers.

### Quelle: CADFS

Die Teile stammen aus CADFS (CVPR 2026): etwa 450.000 Teile aus der öffentlichen Bibliothek von Onshape, nach Entfernen von Duplikaten 382.609, jedes als ausführbares FeatureScript-Programm. Zu jedem Programm gibt es das STEP, das Onshape nach dem Ausführen genau dieses Programms exportiert hat. Ein Kernel hat also aus genau diesen Features nachweislich diese Form gebaut.

| | |
|---|---|
| Ort | Hugging Face, Datensatz `VladPyatov/CADFS`, Code unter `github.com/VladPyatov/CADFS` |
| Operationen | Sketch, Extrude, Revolve, Sweep, Loft, Construction Plane, Fillet, Chamfer, Shell, Hole, Boolean (Union, Subtract, Intersect), Delete Body, Circular Pattern, Mirror, Transform |
| Was wir verwenden | das FeatureScript in voller Genauigkeit (`dataset/featurescript_fp.zip`, nicht die auf zwei Stellen gerundete Fassung), die Liste ohne Duplikate (`misc/unique_models.json`) und das STEP aus `dataset/step.zip` als Referenzform |
| Was wir nicht verwenden | das STL und das STEP des Originals aus `raw/`: Sie zeigen das Teil, aus dem das Programm gewonnen wurde, nicht das, was das Programm baut. Bei 19 % der eindeutigen Teile (8 % der heute baubaren) unterscheiden sich beide in der Anzahl der Bodies, Faces, Edges oder Vertices, oft grob (z. B. 52 gegen 4 Bodies). Ebenso wenig die Frames der Sketches aus `raw/sketch_raw.zip`, siehe [Übersetzung](#ubersetzung). |
| Testsätze im Datensatz | CADFS 9.347 Teile, DeepCAD 7.278, CADParser 6.764 |
| Größe | 90,5 GB für den ganzen Datensatz, davon liest die Library 8,2 GB (Programme 0,8 GB, STEP 7,4 GB). Eine Datei pro Art von Daten, darin die Chunks im Layout des ABC-Datensatzes (`{modality}/{chunk_id}/{model_id}.{ext}`). |
| Einheiten | Die Programme sind in mm, die STEP-Dateien in m; der [Import](austausch.md) rechnet um. |
| Lizenz | CC BY 4.0, auch kommerziell nutzbar mit Namensnennung. Das Urheberrecht an den einzelnen Modellen liegt bei ihren Erstellern (Nutzungsbedingungen von Onshape, Abschnitt 1.g.ii, wie beim ABC-Datensatz, aus dem CADFS stammt). Die Teile werden nur für Tests verwendet und nicht weitergegeben; ins Repository kommen nur unsere Ergebnisse. |

Zu zitieren ist das Paper „CADFS: A Big CAD Program Dataset and Framework for Computer-Aided Design with Large Language Models“ (Pyatov et al., CVPR 2026).

Das STEP gehört zum Programm in voller Genauigkeit, wo Onshape es ausführen konnte, sonst zur gerundeten Fassung (README des Datensatzes). An den Koordinaten der Vertices gemessen kam es bei 181 von 181 entscheidbaren Teilen einer Stichprobe aus dem Programm in voller Genauigkeit; der Rückfall ist also selten. Weicht ein Teil um mehr als die Rundung ab, unterscheidet ein Vergleich mit der gerundeten Fassung die beiden Fälle.

Abdeckung, gemessen über alle eindeutigen Programme: Mit Sketch und Extrude (Blind, Symmetric, Two Sides, Up To Vertex), die der Kernel hat, sind 41 % der Teile baubar. Die Operation, die als nächste die meisten Teile hinzunimmt, ist der Reihe nach Fillet (49,5 %), Revolve (54,8 %), Chamfer (59,7 %), Extrude Through All (64,9 %), Hole (69,0 %), Fit Spline, Text, Shell, Construction Plane (81,7 %). Der [Bericht](#bericht) führt diese Reihenfolge bei jedem Lauf fort.

### Manifest

```
class LibraryManifest
  String dataset               # z. B. "VladPyatov/CADFS"
  String revision              # Commit des Datensatzes auf Hugging Face. Fest, damit jeder Lauf dieselben Teile baut.
  LibraryFile programs         # Archiv der Programme in voller Genauigkeit
  LibraryFile references       # Archiv der STEP, die Onshape aus den Programmen exportiert hat
  LibraryFile unique           # Liste der Teile ohne Duplikate
end

class LibraryFile
  String path                  # Pfad im Datensatz
  String sha256                # Prüfsumme, mit `pm-testing library verify` geprüft
end
```

Das Manifest liegt in `kernel/library/manifest.toml`. Die Archive werden einmal heruntergeladen (`pm-testing library fetch` ruft `hf download` mit Revision und Dateien des Manifests auf und prüft danach die Prüfsummen; zusammen 8,2 GB, der ganze Datensatz hat 90,5 GB) und dort behalten; gelesen wird direkt aus den ZIP-Archiven, ohne sie zu entpacken. Ein Wechsel der `revision` ist eine eigene Änderung mit eigener Freigabe, weil er die Teile ändert.

Warum Dateien statt Chunks: Der Datensatz hat ein Archiv pro Art von Daten, nicht eines pro Chunk. Die Chunks sind Verzeichnisse in den Archiven; die Ergebnisse werden weiterhin pro Chunk geschrieben.

### Übersetzung

FeatureScript ist die Sprache von Onshape, nicht unsere. Ein Übersetzer im Modul `Testing` baut aus einem Programm ein `Part` mit unseren Features. Er gehört zum Test-Werkzeug, nicht zum Kernel.

```
class FeatureScriptTranslator
  def translate(String program, Shared<BugSink> sink) -> Result<Translation, TranslationError>
    # Liest das Programm (die Operationen im Rumpf der Feature-Funktion, Variablen durch ihren Wert ersetzt), legt für
    # jede Operation das entsprechende Feature an, löst seine Abfragen im Zustand davor auf und regeneriert es.
    # Hört beim ersten Feature auf, das scheitert.
  end
end

class Translation
  Part part
  Result<(), FeatureFailure> result    # Wie die letzte Regenerierung endete
end

enum TranslationError
  Unsupported(String what)         # Operation, Option oder Entity, die der Kernel noch nicht hat, z. B. "fillet"
  Query(String detail)             # Eine Abfrage lässt sich nicht auf eine Referenz abbilden
  Syntax(String detail)            # Das Programm ist nicht lesbar
end
```

Die Programme sind einfach gebaut: Sketches bestehen aus Entities mit expliziten Koordinaten, ohne Constraints (Line, Arc über Start, einen Punkt darauf und Ende, Circle, Ellipse, Point). Der Übersetzer legt gemeinsame Endpunkte als einen Punkt an und rechnet beim Arc den Mittelpunkt und die Mitte des Bogens aus, die der Sketch des Kernels erwartet.

**Abfragen werden strukturell übersetzt, nicht über die Lage.** Eine Abfrage in CADFS nennt ein Objekt über die Operation, die es erzeugt hat, die Art der Abfrage und die Entities, aus denen es entstand; das ist dieselbe Information, die unsere [Namen](naming.md#namen) tragen:

| Abfrage im Programm | Objekt im Kernel | Anteil der baubaren Teile |
|---|---|---|
| `qCreatedBy(makeId("Top.planeOp"))`, ebenso Front, Right | die Basisebene | |
| `IMPRINT` Face mit begrenzenden Edges von Entities und einem Vorzeichen ±1 | die Region, die von diesen Entities auf der Seite begrenzt wird (+1: links in Richtung der Entity) | 65 % |
| `CAP_FACE` eines Extrude mit `isStart` | `Start` oder `End` des Extrude, dessen Regions von den Entities begrenzt sind | 23 % |
| `SWEPT_FACE` eines Extrude aus einer Entity | `Side` des Extrude aus der Entity | 12 % |
| `qSketchRegion(sketch, filterInnerLoops)` | alle Regions des Sketches; mit dem Filter ohne die, die in einem Loch einer anderen liegen | 11 % |
| `COPY`, `MERGE`, `SPLIT` eines Boolean | als Ebene eines Sketches: das Face, aus dem es hervorgeht (es liegt in derselben Ebene) | 1–3 % |

Nennt eine Abfrage ein Stück einer Entity über den Schnittpunkt mit einer anderen (`INTERSECT`), muss die Region auch an diese andere Entity grenzen; an einem Kreuzungspunkt liegt jede Region an beiden.

Weitere Semantik von Onshape, die der Übersetzer nachbildet: Ein Extrude mit `ADD`, `REMOVE` oder `INTERSECT` ohne Angabe wirkt auf alle Bodies (`ADD` ohne Bodies legt einen neuen an). `offsetDistance` wirkt nur mit `hasOffset`. Eine negative Tiefe kehrt die Richtung um; die zweite Richtung ist der ersten entgegengesetzt, außer `secondDirectionOppositeDirection` ist falsch.

**Frame eines Sketches auf einem Face.** Der Übersetzer übernimmt die Koordinaten des Programms unverändert und den Frame, den der Kernel aus dem Face bildet. Gemessen an den Frames, die der Datensatz zu den Sketches speichert (`sketch_raw`), stimmt die Regel des Kernels bei 309.290 von 309.901 Sketches der baubaren Teile (99,8 %); die übrigen liegen auf geneigten Ebenen. Deren Teile zeigt der Vergleich mit der Referenz als falsch. Verworfen: die gespeicherten Frames zu lesen. Der Datensatz speichert sie unter den ursprünglichen Namen der Features, die die Programme nicht mehr tragen, und eine Zuordnung über die Koordinaten ist bei 8 % der Sketches mehrdeutig.

Ein Teil, das eine Operation, Option oder Entity braucht, die der Kernel noch nicht hat, zählt als **nicht unterstützt**, nicht als gescheitert. So wächst die Library mit dem Kernel: Mit jedem neuen Feature werden Teile unterstützt, die vorher übersprungen wurden. Ebenso nicht unterstützt ist eine Region, die Onshape mit den Edges des Face schließt, auf dem ein Sketch liegt: Die Regions unseres Sketches werden nur von seinen eigenen Entities begrenzt.

### Ergebnis eines Teils

| Ergebnis | Bedeutung |
|---|---|
| `Unsupported` | Der Übersetzer kennt eine Operation, Option oder Entity nicht. Zählt nicht in die Quote der gebauten Teile. |
| `TranslationFailed` | Der Übersetzer kennt alle Operationen, scheitert aber an einer Abfrage oder am Programm. Ein Fehler des Übersetzers oder des Naming. |
| `FeatureFailed` | Ein Feature schlägt fehl. Weil das Teil in Onshape baut, ist das bei einem gültigen Teil ein Fehler des Kernels, außer der Kernel lehnt bewusst etwas ab, was der andere Kernel zulässt. |
| `Bug` | Ein Bug im Kernel, mit Reproduktionsdatei |
| `Invalid` | Gebaut, aber ein Body besteht die volle Prüfung nicht oder lässt sich nicht messen |
| `ReferenceFailed` | Gebaut und gültig, aber das STEP lässt sich nicht lesen oder messen; das Teil kann nicht beurteilt werden |
| `Timeout` | Das Teil braucht länger als `FEATURE_TIMEOUT` pro Operation |
| `Crash` | Der Prozess endet ohne Ergebnis, z. B. durch einen Stack Overflow, oder der Bau gerät außerhalb der Grenze eines Features in eine Panic |
| `Built` | gebaut und gültig, aber zu weit von der Referenzform entfernt |
| `Correct` | gebaut, gültig und innerhalb der Toleranzen der Referenzform |

Die Teile laufen in Worker-Prozessen: Der Elternprozess gibt einem Worker ein Teil nach dem anderen und wartet auf das Ergebnis. Antwortet ein Worker nicht innerhalb von `FEATURE_TIMEOUT` mal der Anzahl der Operationen (plus einmal für die Referenz), wird er beendet und das Teil zählt als `Timeout`; endet er ohne Ergebnis, als `Crash`. Das nächste Teil bekommt einen neuen Worker. Warum Worker statt eines Prozesses pro Teil: Das Öffnen der Archive kostet mehr als die meisten Teile. Warum ein Budget pro Teil statt pro Feature: Nur der Worker weiß, wann ein Feature beginnt. Beides erhält, wofür die Regel da ist: Ein Teil kann keine anderen mitreißen, und ein hängendes Teil wird beendet.

### Vergleich mit der Referenzform

Die Referenz ist das STEP, das Onshape aus demselben Programm gebaut hat. Der [Import](austausch.md) liest es als Bodies in eine eigene World; sie müssen die volle Prüfung bestehen. Verglichen wird mit den Werkzeugen der Part-Tests:

1. **Anzahl:** gleich viele Solids, und keine Sheets.
2. **Pro Solid der Referenz,** gepaart mit unserem Solid mit dem nächsten Schwerpunkt: Volumen, Fläche und Schwerpunkt der Referenz als Erwartungen an unser Solid, mit den Toleranzen der [Part-Tests](#part-tests) (|V − V_ref| ≤ A · `SHAPE_DISTANCE` + 2 · Ziel der Quadratur, die Fläche relativ mit `AREA_TOLERANCE`, der Schwerpunkt mit 2 · A · `SHAPE_DISTANCE` · D / V).

Der Abstand der Oberflächen ([Vergleich mit einer Referenzform](#vergleich-mit-einer-referenzform)) kommt hinzu, sobald die [Auswertung](auswertung.md#abstande) den Abstand eines Punkts von einem Body hat. Bis dahin entgeht dem Vergleich eine Abweichung, die Volumen, Fläche und Schwerpunkt erhält, z. B. eine gespiegelte Bohrung in einem symmetrischen Teil.

Warum das STEP und nicht das Netz des Originals: Das STL des Originals zeigt bei 8 % der baubaren Teile ein anderes Teil als das Programm (siehe [Quelle](#quelle-cadfs)), es ist nur bis auf eine unbekannte Sehnenabweichung genau, und es braucht eigene Toleranzen. Das STEP ist exakt, gehört zum Programm, und der Vergleich verwendet dieselben Prüfungen wie die Part-Tests. Der Import testet sich dabei an jedem Teil mit.

### Bericht

Nach jedem Lauf entstehen die Ergebnisse pro Chunk (`kernel/library/results/<chunk>.json`, eine Zeile pro Teil, sortiert nach der ID) und der Bericht (`kernel/library/report.md`). Sie werden mit dem Code ins Repository geschrieben; der Verlauf ist die Historie des Repositorys. Der Bericht enthält:

- Anzahl der Teile je Ergebnis und die Quote `Correct` unter den unterstützten Teilen,
- **Regressionen:** Teile, die in den Ergebnissen vorher `Correct` waren und es nicht mehr sind; **Verbesserungen:** umgekehrt,
- die häufigsten Gründe je Ergebnis, nach Anzahl der Teile, mit einem Beispiel. Die Gründe für `Unsupported` sind die Reihenfolge, in der neue Features den meisten Teilen helfen; die für `FeatureFailed` und `Bug` nennen Feature und Code des Fehlers.
- die langsamsten Teile.

Regressionen verhindern keinen Merge, weil die Library nachts läuft. Jede Regression wird untersucht und als Part-Test übernommen. Die Ergebnisse der Library sind keine Snapshots mit Freigabe: Jeder Lauf schreibt sie, und der Diff im Repository zeigt, was sich geändert hat.

```
pm-testing library fetch --data <Verzeichnis>                      # Archive herunterladen und prüfen
pm-testing library verify --data <Verzeichnis>                     # Prüfsummen der Archive
pm-testing library run --data <Verzeichnis> [--limit <n> | --unlimited] [--jobs <n>] [--out <Verzeichnis>] [<id>…]
```

Ohne Angabe baut `run` höchstens `DEFAULT_LIMIT` Teile (5000), gleichmäßig über die sortierten IDs verteilt: Sie zeigen jedes häufige Ergebnis in etwa 20 Sekunden auf 16 Kernen. Alle Teile brauchen weit über eine Stunde und nur mit `--unlimited`, das davor warnt. Verworfen: alle Teile als Vorgabe, weil ein versehentlicher Aufruf den Rechner über eine Stunde belegt.

## Snapshot

```
class Snapshot
  String test                  # PartTest.name
  TestOutcome outcome
  u64 hash                     # Über den Zustand nach compact im eigenen Dateiformat, siehe Snapshot und Freigabe
  BodySnapshot bodies[]        # In der Reihenfolge des Zustands
  u64 times[]                  # Median der Zeit pro Feature in ns, gemessen auf der Referenzmaschine
  CounterSet counters[]        # Zähler pro Feature, siehe Trace
end

class BodySnapshot
  Name name
  usize shells
  usize faces
  usize edges
  usize vertices
  usize genus                  # Summe von Shell.genus über die Shells
  bool solid                   # Solid oder Sheet
  f64 volume                   # 0 bei Sheets
  f64 area
  Vec3 centroid
  Box3 box
  Name face_names[]            # Sortiert nach der Ordnung der Namen
end

enum TestOutcome
  Built
  FeatureFailed(usize feature, String error)   # Der FeatureError als Text, für den Diff im Repository
  Bug(usize feature, BugKind kind)
  Timeout(usize feature)
  Crash
end

enum Verdict
  Unchanged                    # Hash gleich
  Changed                      # Hash anders, alle Prüfungen bestanden
  Failed(TestFailure failures[])
end
```

Snapshots werden als Text gespeichert, eine Datei pro Part-Test. So zeigt der Diff eines Commits genau die Tests, die sich geändert haben. Die Library hat keine Snapshots, sondern ihre Ergebnisse (siehe [Bericht](#bericht)). Zahlen werden mit allen Stellen geschrieben, die eine `f64` braucht, um bitgenau zurückgelesen zu werden.

```
class TestRunner
  def run(PartTest test) -> TestResult
    # Baut das Teil, prüft Gültigkeit, Determinismus und Erwartungen, misst Zeiten und Zähler
  end

  def compare(TestResult result, Snapshot? snapshot) -> Verdict
    # Vergleicht mit dem Snapshot nach den Stufen unter Snapshot und Freigabe. Ohne Snapshot (neuer Test): Changed,
    # wenn alle Prüfungen bestanden sind, damit der erste Snapshot über die Freigabe entsteht.
  end

  def approve!(TestResult results[])
    # Schreibt die Snapshots aller Ergebnisse mit Verdict Changed.
    # Failed wird nie freigegeben: Ist eine harte Erwartung falsch, wird der Test geändert, nicht der Snapshot.
  end
end

class TestResult
  String test
  TestOutcome outcome
  Snapshot snapshot            # Das neue Ergebnis in der Form eines Snapshots
  TestFailure failures[]       # Verletzte Prüfungen, leer, wenn alle bestanden sind
  TraceRecord traces[]         # Trace pro Feature auf der Stufe Spans, bei Failed auf der Stufe Full (siehe Trace)
end
```

## Performance

Gemessen werden zwei Dinge: die Zeit auf einer festen Maschine als Urteil und die [Zähler](trace.md#zahler) als Erklärung.

### Referenzmaschine

Die Zeiten eines Snapshots werden auf einer festen Referenzmaschine gemessen: eine bestimmte, dokumentierte Hardware, auf der während der Messung nichts anderes läuft, mit fester Taktfrequenz (ohne Turbo und Energiesparstufen), Release-Build. Jedes Teil wird `PERF_RUNS` Mal gebaut, der Median der Zeit pro Feature zählt.

Auf der Referenzmaschine ist ein Test gescheitert, wenn die Zeit eines Features den Snapshot um mehr als `PERF_TOLERANCE` überschreitet. Ist sie um mehr als `PERF_TOLERANCE` kleiner, ist das Ergebnis `Changed`, damit die Verbesserung freigegeben wird und künftige Regressionen von ihr aus gemessen werden. Features, die kürzer laufen als `PERF_MIN_TIME`, werden nur über die Zähler beurteilt, weil dort die Streuung des Betriebssystems die Zeit bestimmt.

### Andere Maschinen

Auf jeder anderen Maschine wird die Zeit mit einem Umrechnungsfaktor auf die Referenzmaschine bezogen. Vor der Suite baut die Maschine die Teile des Kalibrierlaufs, einen festen Satz von Part-Tests, der die typische Arbeit des Kernels abdeckt (Sketch, Extrude, Boolean, Blend, Tessellierung). Der Faktor ist das geometrische Mittel der Quotienten aus eigener Zeit und Zeit der Referenzmaschine über diese Teile:

k = (∏ tᵢ / t_ref,ᵢ)^(1/n)

Erwartet wird dann t_ref · k für jedes Feature. Überschreitet die Zeit das um mehr als `PERF_WARN_TOLERANCE`, gibt es eine Warnung, kein Scheitern. Der Faktor ist eine Näherung: Er gibt nicht wieder, dass z. B. eine Maschine mit großem Cache bei großen Teilen relativ schneller ist. Verbindlich ist deshalb nur die Referenzmaschine.

### Zähler

Die Zähler (siehe [Zähler](trace.md#zahler) im Trace) zählen die Arbeit, z. B. die Schritte von Newton, die Auswertungen von Surfaces und die Kandidatenpaare im Boolean. Weil der Kernel deterministisch rechnet, sind sie auf jeder Maschine gleich und rauschen nicht. Sie werden pro Feature und pro Span im Snapshot gespeichert. Ein Test ist gescheitert, wenn ein Zähler eines Features um mehr als `COUNTER_TOLERANCE` über dem Snapshot liegt.

Zähler allein sind trügerisch: Sie sehen weder Speicherzugriffe noch Caches noch Allokationen, und ein Algorithmus kann mit weniger Schritten langsamer sein. Deshalb urteilt die Zeit, und die Zähler sagen, wo die Zeit hingeht: „Feature 3 ist 40 % langsamer, im Span Boolean / Intersect haben sich die Newton-Schritte verdreifacht.“

## Konstanten

Modul: `Testing`. Die Werte sind vorläufig und werden an den ersten Läufen der Suites kalibriert.

| Konstante | Wert | Bedeutung |
|---|---|---|
| `UNIT_SUITE_BUDGET` | 60 s | Höchste Laufzeit aller Unit Tests vor einem Commit, auf der Referenzmaschine. Länger wartet niemand vor jedem Commit, ohne die Tests zu überspringen. |
| `UNIT_TEST_MAX_TIME` | 100 ms | Höchste Laufzeit eines einzelnen Unit Tests. Bei einigen hundert Tests pro Schicht bleibt so die Summe im Budget; was länger braucht, ist ein ganzes Teil und gehört in die Part-Tests. |
| `PART_SUITE_BUDGET` | 15 min | Höchste Laufzeit der Part-Tests in der CI, damit die Rückmeldung zu einem Push kommt, solange der Entwickler noch an derselben Sache sitzt |
| `FEATURE_TIMEOUT` | 120 s | Zeit, nach der ein Feature als hängend gilt (`Timeout`); die Library gibt einem Teil diese Zeit pro Operation und einmal für die Referenz. Ein Feature eines echten Teils braucht in einem Kernel Bruchteile einer Sekunde bis wenige Sekunden; das Hundertfache davon ist kein langsamer Fall mehr, sondern eine Schleife, die nicht endet. |
| `DEFAULT_LIMIT` | 5000 | Höchste Zahl der Teile, die ein Lauf der Library ohne `--unlimited` baut, gleichmäßig verteilt. Zeigt jedes häufige Ergebnis in etwa 20 Sekunden auf 16 Kernen; alle Teile brauchen weit über eine Stunde. |
| `SHAPE_DISTANCE` | 2 · `MAX_LOCAL_TOL` = 2 · 10⁻³ mm | Höchster Abstand zweier Formen, die gleich sein sollen. Jede der beiden darf bis zur Obergrenze der lokalen Toleranzen von der idealen Form abweichen, in entgegengesetzte Richtungen also zusammen das Doppelte (siehe [Obergrenze](toleranzen.md#obergrenze)) |
| `SHAPE_SAMPLE_QUALITY` | `chord` = `SHAPE_DISTANCE`, `angle` wie in der Anzeige | Qualität der Tessellierung für die Stichproben des Formvergleichs. Eine Abweichung, die schmaler ist als der Abstand der Stichproben, wird nicht gefunden; mit `chord` in der Größe des erlaubten Abstands verfälscht das Netz selbst den Vergleich nicht. |
| `MASS_TARGET` | 10⁻⁹ · Volumen der Bounding Box | Genauigkeit, mit der Tests `mass_properties` und `area` aufrufen. Klein gegen A · `SHAPE_DISTANCE`, damit die Quadratur die Toleranz des Volumens nicht merklich verbraucht. |
| `AREA_TOLERANCE` | offen, relativ | Erlaubte relative Abweichung der Oberfläche. Verschiebt sich eine Surface um d, ändert sich ihre Fläche um etwa 2 · H · d pro Flächeneinheit, mit H der mittleren Krümmung; kleine Radien (z. B. Blends) machen das groß. Der Wert hängt deshalb von `SHAPE_DISTANCE` und den kleinsten Radien typischer Teile ab und wird an den Part-Tests festgelegt. Untergrenze ist ein Vielfaches von `MASS_TARGET` relativ, damit die Quadratur nicht zählt. |
| `SWEEP_STEPS` | 20 | Anzahl der Werte eines Parameter Sweeps ohne eigene Angabe. Genug, um Flackern zwischen zwei Werten zu sehen, und wenige genug für die Part-Tests. |
| `SWEEP_JUMP_FACTOR` | 10 | Ein Schritt im Volumen, der so viel größer ist als der Median der Schritte, gilt als Sprung. Bei einer glatten Funktion und gleichen Schritten im Parameter ändern sich benachbarte Schritte im Volumen wenig; der Faktor lässt starke Krümmung zu, aber keine Unstetigkeit. |
| `PERF_RUNS` | 5 | Anzahl der Messungen pro Teil auf der Referenzmaschine. Ungerade für einen eindeutigen Median; der Median von 5 ist unempfindlich gegen zwei Ausreißer. |
| `PERF_TOLERANCE` | 15 % | Erlaubte Abweichung der Zeit vom Snapshot auf der Referenzmaschine. Hängt von der Streuung der Maschine ab und wird an ihr gemessen: etwa das Dreifache der Streuung des Medians. |
| `PERF_MIN_TIME` | 10 ms | Features, die kürzer laufen, werden nur über die Zähler beurteilt. Darunter liegt die Streuung durch Scheduling und Caches in der Größenordnung der Zeit selbst. |
| `PERF_WARN_TOLERANCE` | 50 % | Erlaubte Abweichung von t_ref · k auf anderen Maschinen, bevor gewarnt wird. Groß, weil der Faktor die Unterschiede der Architekturen nur im Mittel wiedergibt. |
| `COUNTER_TOLERANCE` | 10 % | Erlaubter Zuwachs eines Zählers gegenüber dem Snapshot. Zähler rauschen nicht, jede Änderung ist echt; die Schwelle lässt kleine Änderungen von Algorithmen zu, ohne dass jede eine Freigabe braucht. Ein Zuwachs darunter erscheint als `Changed`. |

## Entscheidungen

| Regel | Gilt für |
|---|---|
| Drei Suites: Unit vor jedem Commit, Part bei jedem Push, Library nachts | alle Tests |
| Verglichen wird die Form, nicht die Bits und nicht die Zerlegung. Anzahlen und Namen sind nur hart, wenn der Test sie angibt. | Part, Library |
| Bitgenau verglichen wird nur der Determinismus: Threads, Trace, nativ und WebAssembly | Part |
| Jede Änderung des Hashes wird gemeldet; was alle Prüfungen besteht, wird gesammelt freigegeben. `Failed` wird nie freigegeben. | Part, Library |
| Toleranzen für Volumen und Fläche werden aus dem erlaubten Abstand der Formen abgeleitet, nicht frei gewählt | alle Vergleiche |
| Jeder behobene Bug wird über seine Reproduktionsdatei zum Part-Test, ebenso jede untersuchte Regression der Library | Part |
| Die Library ist CADFS: echte Teile mit Feature-Historie, gebaut aus FeatureScript, verglichen mit dem STEP, das Onshape aus demselben Programm gebaut hat. Die Teile liegen nicht im Repository, die Ergebnisse schon. | Library |
| Abfragen werden strukturell in Referenzen übersetzt, nicht über die Lage; Sketches auf Faces übernehmen den Frame des Kernels | Library |
| Teile mit Operationen, die der Kernel noch nicht hat, sind nicht unterstützt, nicht gescheitert | Library |
| Die Zeit auf der Referenzmaschine urteilt, andere Maschinen warnen über den Umrechnungsfaktor. Zähler laufen überall mit und erklären. | Performance |

## Offene Fragen

- Welche Maschine die Referenzmaschine wird, und ob die Library darauf jede Nacht vollständig läuft oder nachts ein fester Teil und am Wochenende alles.
- Wie viel Zeit die Library braucht. Bei etwa einer Sekunde pro Teil sind es für 382.609 Teile rund 100 Stunden auf einem Kern, also einige Stunden auf einer Maschine mit vielen Kernen.
- Wie viel Zeit die Library braucht: Ein Lauf über 5.000 Teile zeigt die Zeit pro Teil (siehe Bericht); hochgerechnet auf alle Teile.
- Das Vorzeichen der Edges einer `IMPRINT`-Abfrage: Bei etwa 2 % der Abfragen nennt +1 die rechte statt der linken Seite der Entity, ohne dass das Programm einen Unterschied zeigt. Diese Abfragen scheitern bis auf Weiteres.
- Mehrdeutige Regions: Nennt eine `IMPRINT`-Abfrage ein Stück einer Entity über einen von mehreren Schnittpunkten (`OD`), passen bei etwa 2 % mehrere Regions. Die Reihenfolge der Schnittpunkte von Onshape müsste nachgebildet werden.
- Regions, die Onshape mit den Edges des Face schließt, auf dem ein Sketch liegt: Ob der Sketch des Kernels das auch können soll (Derivation der Edges des Face) oder der Übersetzer die Edges als Entities ergänzt.
- Ob das eigene Dateiformat (offen, siehe [Offene Fragen im Schichtenmodell](schichtenmodell.md#offene-fragen)) auch für die Referenzen der Part-Tests (`Expectation.Shape`) taugt oder ob dafür ein eigenes, kleineres Format gebraucht wird.
- Die Abstände zwischen Bodies sind in der [Auswertung](auswertung.md#abstande) erst skizziert; `ShapeCheck.distance` braucht den Abstand eines Punkts von einem Body.
