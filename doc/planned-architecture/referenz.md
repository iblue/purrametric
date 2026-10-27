# Referenz

Verzeichnis aller Klassen, Value Classes, Enums, Traits und Extensions des Kernels mit ihren Attributen und Methoden, geordnet nach der Schicht, in der sie liegen sollen: oben die oberste Schicht, unten die unterste, darunter die Module, die alle Schichten verwenden. Innerhalb einer Schicht stehen die Klassen alphabetisch, in jeder Klasse die Methoden alphabetisch. Eine Extension steht in der Schicht, die sie schreibt, unter dem Namen der erweiterten Klasse; deren Definition ist verlinkt.

**Ruft auf** nennt die Methoden, die eine Methode laut Architektur verwendet. Ein Name ohne Link ist in der Architektur verwendet, aber nicht als Methode deklariert. *Nur im Text beschrieben* heißt: Die Architektur verwendet das Objekt oder die Methode, deklariert sie aber nicht im Pseudocode; die Signatur ist daraus abgeleitet. **Quelle** ist das Dokument der Architektur, in dem das Objekt beschrieben ist.

## Größenmodell

Die Größen gelten für 64 Bit mit einem Layout wie in Rust: Felder auf ihre Ausrichtung gepolstert, die Gesamtgröße auf die größte Ausrichtung gerundet. Sie sind Schätzungen für die Planung, keine Zusage an die Implementierung.

| Typ | Größe inline |
|---|---|
| `bool`, `u8` | 1 B |
| `u32`, `i32`, `f32` | 4 B |
| `u64`, `i64`, `f64`, `usize`, `isize` | 8 B |
| `Vec2` / `Vec3`, `Point` | 16 B / 24 B |
| `Box2` / `Box3` | 32 B / 48 B |
| `Mat3` / `Transform` | 72 B / 96 B |
| `Frame` / `Frame2` | 104 B / 48 B |
| IDs (`FaceId` usw.), auch `Id?` | 4 B (Wert ohne Null) |
| `Name`, auch `Name?` | 8 B (Pointer auf `NameNode`) |
| `Shared<T>` | 8 B; auf dem Heap 16 B Zähler + Größe von `T` |
| `&T`, `&mut T` | 8 B |
| `T x[]` | 24 B (Pointer, Länge, Kapazität) + Größe von `T` pro Element auf dem Heap |
| `T x[n]` | n × Größe von `T` |
| `T x[n+]` | n × Größe von `T` + 8 B; mit mehr als n Elementen alles auf dem Heap |
| `String` | 24 B + 1 B pro Byte auf dem Heap |
| Enum ohne Daten | 1 B |
| Enum mit Daten | größte Variante + Tag, gepolstert auf die größte Ausrichtung (meist 8 B) |
| `T?` | Größe von `T` + Ausrichtung von `T`; gleich Größe von `T`, wenn `T` einen ungenutzten Wert hat (Pointer, Arrays, IDs, Enums) |
| `Surface` / `Curve` / `PCurve` | 128 B / 128 B / 72 B (größte inline Variante + Tag) |

## Schichten

- [Tests](#tests): 17 Objekte, 9 Methoden
- [Features](#features): 33 Objekte, 40 Methoden
- [Operationen](#operationen): 54 Objekte, 16 Methoden
- [Auswertung](#auswertung): 12 Objekte, 12 Methoden
- [Face-Algorithmen](#face-algorithmen): 18 Objekte, 29 Methoden
- [Orientierte Geometrie](#orientierte-geometrie): 5 Objekte, 17 Methoden
- [Topologie](#topologie): 39 Objekte, 89 Methoden
- [Sketch](#sketch): 29 Objekte, 19 Methoden
- [Geometrische Algorithmen](#geometrische-algorithmen): 28 Objekte, 21 Methoden
- [Geometrie](#geometrie): 72 Objekte, 182 Methoden
- [Numerik](#numerik): 21 Objekte, 60 Methoden
- [Trace](#trace): 16 Objekte, 22 Methoden
- [Fehler](#fehler): 8 Objekte, 2 Methoden
- [Namen](#namen): 18 Objekte, 34 Methoden
- [Cache](#cache): 2 Objekte, 2 Methoden
- [Arena](#arena): 7 Objekte, 20 Methoden
- [Auffälligkeiten](#auffalligkeiten): Widersprüche und Lücken in der Architektur, gefunden beim Erstellen dieser Referenz

# Tests

Modul `Testing`: Test-Werkzeug über dem Kernel, verwendet alles darunter.

[BodySnapshot](#bodysnapshot) · [Expectation](#expectation) · [FeatureScriptTranslator](#featurescripttranslator) · [LibraryFile](#libraryfile) · [LibraryManifest](#librarymanifest) · [ParameterSweep](#parametersweep) · [PartSource](#partsource) · [PartTest](#parttest) · [ShapeCheck](#shapecheck) · [Snapshot](#snapshot) · [SweepResult](#sweepresult) · [TestFailure](#testfailure) · [TestOutcome](#testoutcome) · [TestResult](#testresult) · [TestRunner](#testrunner) · [Translation](#translation) · [TranslationError](#translationerror) · [Verdict](#verdict)

## BodySnapshot

*class* `BodySnapshot` · Modul `Testing` · Quelle: testen.md

Die Kennzahlen eines Bodys im [`Snapshot`](#snapshot): Anzahlen der Objekte, Genus, Art, Massen, Box und Namen der Faces. Daraus beschreibt ein Lauf, was sich geändert hat (z. B. Faces 6 → 7, Volumen gleich innerhalb der Toleranz). Invarianten: `genus` ist die Summe von [`Shell::genus`](#shellgenus) über die Shells, `volume` ist 0 bei Sheets, `face_names` ist nach der Ordnung der Namen sortiert; hergestellt von [`TestRunner::run`](#testrunnerrun).

**Größe:** 168 B + 8 B pro Face-Name (Heap); Länge gleich `faces`, typisch 100 bis 2.000

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name des Bodys, über den Läufe ihre Bodies zuordnen. |
| `shells` | usize | 8 B | Anzahl der Shells. |
| `faces` | usize | 8 B | Anzahl der Faces. |
| `edges` | usize | 8 B | Anzahl der Edges. |
| `vertices` | usize | 8 B | Anzahl der Vertices. |
| `genus` | usize | 8 B | Summe von [`Shell.genus`](#shellgenus) über die Shells, eine Kennzahl, die nicht von der Zerlegung abhängt. |
| `solid` | bool | 1 B | Ob der Body ein Solid oder ein Sheet ist. |
| `volume` | f64 | 8 B | Volumen, 0 bei Sheets. |
| `area` | f64 | 8 B | Oberfläche. |
| `centroid` | [Vec3](#vec3) | 24 B | Schwerpunkt. |
| `box` | [Box3](#box3) | 48 B | Bounding Box. |
| `face_names` | [Name](#name)[] | 24 B + 8 B pro Element (Heap); Länge `faces` | Namen der Faces, sortiert nach der Ordnung der Namen, damit der Diff Änderungen der Namen zeigt. |

## Expectation

*enum* `Expectation` · Modul `Testing` · Quelle: testen.md

Eine harte Erwartung eines [`PartTest`](#parttest): verletzt heißt `Failed`, unabhängig vom Snapshot. Bodies werden über ihre Namen angesprochen wie in der öffentlichen Schnittstelle. Anzahlen und Namen sind nur dann hart, wenn der Test sie hier angibt; die Toleranzen für Volumen und Schwerpunkt werden aus der Oberfläche abgeleitet (|V₁ − V₂| ≤ A · `SHAPE_DISTANCE` + 2 · `MASS_TARGET`, |c₁ − c₂| ≤ 2 · A · `SHAPE_DISTANCE` · D / V), die Fläche relativ mit `AREA_TOLERANCE`.

**Größe:** 40 B (größte Variante 32 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Fails` | usize feature, Fn([FeatureError](#featureerror)) -&gt; bool matches | 24 B (Callback als 16 B angenommen) | Erwarteter Fehlschlag: Das Feature Nummer `feature` muss mit einem Fehler scheitern, auf den `matches` passt; ein Bug ist nie ein erwarteter Fehlschlag. |
| `Count` | [Name](#name) body, [TopologyKind](#topologykind) kind, usize count | 24 B | Genau so viele Objekte der Art im Body, wenn der Autor die Zerlegung für wesentlich hält. |
| `FaceNames` | [Name](#name) body, [Name](#name) faces[] | 32 B + 8 B pro Name (Heap) | Genau diese Namen der Faces, in beliebiger Reihenfolge. |
| `Volume` | [Name](#name) body, f64 volume | 16 B | Sollvolumen mit der aus der Oberfläche abgeleiteten Toleranz. |
| `Area` | [Name](#name) body, f64 area | 16 B | Sollfläche mit der relativen Toleranz `AREA_TOLERANCE`. |
| `Centroid` | [Name](#name) body, [Vec3](#vec3) centroid | 32 B | Sollschwerpunkt mit der aus der Oberfläche abgeleiteten Toleranz. |
| `Shape` | [Name](#name) body, String reference | 32 B + Text (Heap) | Abstand zum Body im Bauteil der Datei `reference` höchstens `SHAPE_DISTANCE`. |

## FeatureScriptTranslator

*class* `FeatureScriptTranslator` · Modul `Testing` · Quelle: testen.md

Übersetzt ein FeatureScript-Programm aus CADFS in ein [`Part`](#part) mit den Features des Kernels. Er gehört zum Test-Werkzeug im Modul `Testing`, nicht zum Kernel, und verwendet nur die öffentliche Schnittstelle. Ohne Zustand und ohne Invarianten; ein Teil mit einer Operation, die er nicht kennt, zählt als nicht unterstützt, nicht als gescheitert.

**Größe:** 0 B

Keine Attribute.

**Methoden:** [translate](#featurescripttranslatortranslate)

### FeatureScriptTranslator::translate

```
def translate(String program, Shared<BugSink> sink) -> Result<Translation, TranslationError>
```

**Eingabe:**

- `program` (String): Das FeatureScript-Programm in voller Genauigkeit, Einheiten in mm.
- `sink` (Shared&lt;BugSink&gt;): Wohin das Bauteil seine Bugs meldet.

**Ausgabe:** Result&lt;[Translation](#translation), [TranslationError](#translationerror)&gt;: Das Bauteil mit den übersetzten Features und wie seine letzte Regenerierung endete, oder warum das Programm nicht übersetzbar ist.

Liest das Programm (die Operationen im Rumpf der Feature-Funktion, Variablen durch ihren Wert ersetzt) und legt für jede Operation das entsprechende Feature an. Die Abfragen werden strukturell auf Referenzen mit unseren Namen abgebildet, im Zustand vor dem Feature: über die erzeugende Operation, die Art der Abfrage und die Entities, aus denen das Objekt entstand. Danach wird das Feature regeneriert, damit das nächste seine Abfragen auflösen kann. Hört beim ersten Feature auf, das scheitert.

Scheitert mit `Unsupported`, wenn eine Operation, Option oder Entity fehlt, mit `Query`, wenn eine Abfrage keine Referenz ergibt, und mit `Syntax`, wenn das Programm nicht lesbar ist.

**Ruft auf:** [Part::insert!](#partinsert), [Part::regenerate!](#partregenerate), [Reference::new](#referencenew)

## LibraryFile

*class* `LibraryFile` · Modul `Testing` · Quelle: testen.md

Eine Datei des Datensatzes der Library. Invariante: Nach dem Herunterladen stimmt die SHA-256 der Datei mit `sha256` überein, das prüft `pm-testing library verify`; die Dateien bleiben in einem lokalen Verzeichnis außerhalb des Repositorys.

**Größe:** 48 B + Text (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `path` | String | 24 B + 1 B pro Byte Text (Heap) | Pfad im Datensatz. |
| `sha256` | String | 24 B + 1 B pro Byte Text (Heap) | Prüfsumme der Datei, 64 Hexadezimalziffern. |

## LibraryManifest

*class* `LibraryManifest` · Modul `Testing` · Quelle: testen.md

Das Manifest der Library im Repository: welcher Datensatz in welcher festen Revision und welche Dateien die Library-Suite liest. Die Teile selbst liegen nicht im Repository, nur das Manifest und die Ergebnisse. Invariante: `revision` ist fest, damit jeder Lauf dieselben Teile baut; ein Wechsel ist eine eigene Änderung.

**Größe:** 192 B + Text (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `dataset` | String | 24 B + 1 B pro Byte Text (Heap) | Name des Datensatzes, z. B. VladPyatov/CADFS. |
| `revision` | String | 24 B + 1 B pro Byte Text (Heap) | Commit des Datensatzes auf Hugging Face, fest, damit jeder Lauf dieselben Teile baut. |
| `programs` | [LibraryFile](#libraryfile) | 48 B + Text (Heap) | Archiv der Programme in voller Genauigkeit. |
| `references` | [LibraryFile](#libraryfile) | 48 B + Text (Heap) | Archiv der STEP, die Onshape aus den Programmen exportiert hat, die Referenzformen. |
| `unique` | [LibraryFile](#libraryfile) | 48 B + Text (Heap) | Liste der Teile ohne Duplikate. |

## ParameterSweep

*class* `ParameterSweep` · Modul `Testing` · Quelle: testen.md

Ein Stabilitätstest, der ein Teil für eine gleichmäßige Folge von Werten eines Parameters baut, z. B. den Radius eines Blends von klein bis zu dem Wert, an dem er scheitern muss, und Volumen und Topologie eines Bodys verfolgt. Er prüft, dass es kein Flackern zwischen Erfolg und Fehlschlag, Änderungen der Topologie nur an angegebenen Übergängen und keine Sprünge im Volumen gibt. Invarianten: `from` und `to` begrenzen die Folge, `steps` ist die Anzahl der Werte (Vorgabe `SWEEP_STEPS`); vom Autor des Tests hergestellt.

**Größe:** 96 B + Heap: Text von `name`, 8 B pro Übergang; Callback als 16 B angenommen

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | String | 24 B + 1 B pro Byte Text (Heap) | Name des Sweeps, Schlüssel für Bericht und Snapshot. |
| `build` | Fn(f64) -&gt; [Part](#part) | 16 B (angenommen: Pointer auf die Closure und vtable) | Baut das Bauteil für den Wert p des Parameters. |
| `body` | [Name](#name) | 8 B | Der Body, dessen Volumen und Topologie verfolgt werden. |
| `from` | f64 | 8 B | Erster Wert des Parameters. |
| `to` | f64 | 8 B | Letzter Wert des Parameters. |
| `steps` | usize | 8 B | Anzahl der Werte, gleichmäßig von `from` bis `to`; ohne Angabe `SWEEP_STEPS`. |
| `transitions` | f64[] | 24 B + 8 B pro Element (Heap); Länge unbegrenzt, typisch wenige | Werte, an denen sich die Topologie ändern darf, z. B. wo ein Blend eine Nachbar-Face aufzehrt. |

**Methoden:** [run](#parametersweeprun)

### ParameterSweep::run

```
def run -> Result<SweepResult, TestFailure>
```

**Eingabe:** keine

**Ausgabe:** Result&lt;[SweepResult](#sweepresult), [TestFailure](#testfailure)&gt;: Die gebauten Werte mit Volumen und Anzahl der Faces, oder die verletzte Regel.

Baut das Teil für alle `steps` Werte von `from` bis `to`, prüft jedes gebaute Teil auf Gültigkeit (kein Bug, `deep_check` leer) und dann drei Regeln. Kein Flackern: Ein Fehlschlag zwischen zwei Erfolgen oder umgekehrt ist immer ein Fehler, erlaubt sind nur zusammenhängende Bereiche. Topologie nur an Übergängen: Ändert sich die Anzahl der Faces, Edges oder Vertices zwischen benachbarten Werten, muss dazwischen ein Wert aus `transitions` liegen. Keine Sprünge: Ist |V(pᵢ₊₁) − V(pᵢ)| größer als `SWEEP_JUMP_FACTOR` mal der Median aller Schritte, muss dazwischen ein Übergang liegen.

Scheitert mit dem ersten [`TestFailure`](#testfailure), der die verletzte Regel und die Werte nennt.

**Ruft auf:** [Part::regenerate!](#partregenerate), [World::deep\_check](#worlddeep_check), [BodyRef::mass\_properties](#bodyrefmass_properties)

## PartSource

*enum* `PartSource` · Modul `Testing` · Quelle: testen.md

Woher ein [`PartTest`](#parttest) sein Bauteil bekommt. Ein behobener Bug wird über seine Reproduktionsdatei zum Regressionstest ([`Bug`](#bug)): Der Test läuft ab dem Feature, an dem der Bug auftrat, und besteht, wenn es ohne Bug durchläuft, das Ergebnis gültig ist und die beim Beheben hinzugefügten Erwartungen gelten.

**Größe:** 32 B (größte Variante 24 B + 8 B Tag); Callback als 16 B angenommen (Pointer auf die Closure und vtable)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Build` | Fn() -&gt; [Part](#part) build | 16 B (angenommen) | Ein im Testcode mit der öffentlichen API gebautes Bauteil. |
| `File` | String path | 24 B + Text (Heap) | Ein Bauteil im eigenen Dateiformat. |
| `Bug` | String path | 24 B + Text (Heap) | Die Reproduktionsdatei ([`BugFile`](#bugfile)) eines behobenen Bugs als Regressionstest. |

## PartTest

*class* `PartTest` · Modul `Testing` · Quelle: testen.md

Ein Bauteil mit Erwartungen, der Baustein der Part-Suite. Was immer gilt (Gültigkeit, Determinismus), steht nicht im Test; er gibt nur an, was darüber hinausgeht, und nur seine Erwartungen sind hart. Invariante: `name` ist eindeutig und stabil, weil er der Schlüssel des Snapshots ist; der Autor des Tests stellt das her. Liegt im Modul `Testing`, über dem Kernel.

**Größe:** 80 B + Heap: Text von `name`, 40 B pro Erwartung, Daten der Quelle

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | String | 24 B + 1 B pro Byte Text (Heap) | Eindeutiger, stabiler Name, z. B. extrude/box, Schlüssel des Snapshots. |
| `source` | [PartSource](#partsource) | 32 B | Woher das Bauteil kommt: im Testcode gebaut, aus einer Datei oder aus der Reproduktionsdatei eines Bugs. |
| `expectations` | [Expectation](#expectation)[] | 24 B + 40 B pro Element (Heap); Länge unbegrenzt | Die harten Erwartungen, deren Verletzung `Failed` heißt, unabhängig vom Snapshot. |

## ShapeCheck

*class* `ShapeCheck` · Modul `Testing` · Quelle: testen.md

Sammlung der Prüfungen für Eigenschaften ohne Sollwert (metamorphe Tests): Sie bauen mehrere Teile und vergleichen deren Formen, statt ein erwartetes Ergebnis zu kennen. Verglichen wird die Form, nicht die Zerlegung und nicht die Bits. Ohne Zustand und ohne Invarianten; liegt im Modul `Testing` und verwendet nur die öffentliche Schnittstelle.

**Größe:** 0 B

Keine Attribute.

**Methoden:** [boolean\_volumes](#shapecheckboolean_volumes) · [distance](#shapecheckdistance) · [rigid\_motion](#shapecheckrigid_motion) · [same\_shape](#shapechecksame_shape)

### ShapeCheck::boolean\_volumes

```
def boolean_volumes(Fn(BoolOp) -> Part build, Name body) -> Result<(), TestFailure>
```

**Eingabe:**

- `build` (Fn([BoolOp](#boolop)) -&gt; [Part](#part)): Liefert das Bauteil, dessen letztes Feature der Boolean mit der übergebenen Art ist.
- `body` ([Name](#name)): Name des Bodys, dessen Volumen verglichen wird.

**Ausgabe:** Result&lt;(), [TestFailure](#testfailure)&gt;: Erfolg, wenn die Volumenidentitäten innerhalb der Toleranz gelten; sonst die verletzte Identität mit den Zahlen.

Baut das Teil mit Union, Intersect und Subtract sowie die beiden Operanden allein und prüft die Volumenidentitäten V(A ∪ B) + V(A ∩ B) = V(A) + V(B) und V(A − B) = V(A) − V(A ∩ B). Damit werden Klassifikation und Zusammenbau des Booleans ohne Sollwert geprüft.

Die Toleranz folgt aus der Oberfläche: |V₁ − V₂| ≤ A · `SHAPE_DISTANCE` + 2 · `MASS_TARGET`.

**Ruft auf:** [Part::regenerate!](#partregenerate), [BodyRef::mass\_properties](#bodyrefmass_properties)

### ShapeCheck::distance

```
def distance(State a, Name body_a, State b, Name body_b) -> f64
```

**Eingabe:**

- `a` ([State](#state)): Zustand mit dem ersten Body.
- `body_a` ([Name](#name)): Name des ersten Bodys in `a`.
- `b` ([State](#state)): Zustand mit dem zweiten Body.
- `body_b` ([Name](#name)): Name des zweiten Bodys in `b`.

**Ausgabe:** f64: Geschätzter Hausdorff-Abstand der beiden Oberflächen.

Schätzt den Hausdorff-Abstand der Oberflächen über Stichproben in beide Richtungen: die Punkte der Tessellierung beider Bodies mit `SHAPE_SAMPLE_QUALITY` und die Schwerpunkte ihrer Dreiecke, jeweils auf den anderen Body projiziert (Abstand eines Punkts von einem Body aus der Auswertung). Der größte Abstand zählt.

Eine Abweichung, die schmaler ist als der Abstand der Stichproben, wird nicht gefunden; mit `chord` gleich `SHAPE_DISTANCE` verfälscht das Netz den Vergleich nicht.

**Ruft auf:** [Tessellation::new](#tessellationnew)

### ShapeCheck::rigid\_motion

```
def rigid_motion(Fn(Transform) -> Part build, Transform motion, Name body) -> Result<(), TestFailure>
```

**Eingabe:**

- `build` (Fn([Transform](#transform)) -&gt; [Part](#part)): Liefert das Bauteil, dessen Sketches und Ebenen mit der übergebenen Transformation im Raum liegen.
- `motion` ([Transform](#transform)): Starre Bewegung ohne Sonderlage, z. B. Drehung um eine schiefe Achse mit einem Winkel, der kein Vielfaches von π / 2 ist.
- `body` ([Name](#name)): Name des verglichenen Bodys.

**Ausgabe:** Result&lt;(), [TestFailure](#testfailure)&gt;: Erfolg, wenn der bewegte Body die Form des ersten nach `motion` hat.

Baut `build(Identität)` und `build(motion)` und prüft, dass der zweite Body die Form des ersten nach `motion` hat. So wird geprüft, dass keine Operation von der Lage im Raum abhängt und es keine versteckten Sonderfälle für achsparallele Geometrie gibt.

Vorbedingung: `motion` ist starr und ohne Sonderlage, damit achsparallele Abkürzungen im Code nicht greifen.

**Ruft auf:** [Part::regenerate!](#partregenerate)

### ShapeCheck::same\_shape

```
def same_shape(State a, Name body_a, State b, Name body_b) -> Result<(), TestFailure>
```

**Eingabe:**

- `a` ([State](#state)): Zustand mit dem ersten Body.
- `body_a` ([Name](#name)): Name des ersten Bodys in `a`.
- `b` ([State](#state)): Zustand mit dem zweiten Body.
- `body_b` ([Name](#name)): Name des zweiten Bodys in `b`.

**Ausgabe:** Result&lt;(), [TestFailure](#testfailure)&gt;: Erfolg, wenn beide Bodies dieselbe Form haben; sonst die verletzte Prüfung mit den Zahlen.

Prüft, dass zwei Bodies dieselbe Form haben: geschätzter Hausdorff-Abstand (`distance`) höchstens `SHAPE_DISTANCE`, gleiche Kennzahlen, die nicht von der Zerlegung abhängen (Anzahl der Bodies und Shells, Genus, Solid oder Sheet), dazu Volumen, Oberfläche und Schwerpunkt innerhalb ihrer aus der Oberfläche abgeleiteten Toleranzen bzw. `AREA_TOLERANCE`. Massen und Fläche werden mit der Genauigkeit `MASS_TARGET` berechnet.

Scheitert mit einem [`TestFailure`](#testfailure), der die verletzte Prüfung mit den Zahlen nennt und für den Abstand die Stelle der größten Abweichung trägt.

**Ruft auf:** [ShapeCheck::distance](#shapecheckdistance), [Shell::genus](#shellgenus), [BodyRef::mass\_properties](#bodyrefmass_properties), [BodyRef::area](#bodyrefarea)

## Snapshot

*class* `Snapshot` · Modul `Testing` · Quelle: testen.md

Das freigegebene Ergebnis eines Part-Tests oder eines Teils der Library im Repository: Hash der Bits, Ergebnis, Kennzahlen der Bodies, Zeiten und Zähler pro Feature. Ein Lauf vergleicht sich damit in drei Stufen (`Unchanged`, `Changed`, `Failed`). Invarianten: `hash` wird über den Zustand nach [`World::compact`](#worldcompact) im eigenen Dateiformat gebildet und hängt deshalb nicht von verbrauchten IDs ab; `bodies` steht in der Reihenfolge des Zustands; Zahlen werden als Text mit allen Stellen geschrieben, die eine `f64` zum bitgenauen Zurücklesen braucht. Hergestellt von [`TestRunner::run`](#testrunnerrun) (als Teil von [`TestResult`](#testresult)) und geschrieben von [`TestRunner::approve!`](#testrunnerapprove).

**Größe:** mindestens 144 B (mit [`TestOutcome`](#testoutcome) von 40 B) + Heap: 168 B pro Body und 8 B pro Face-Name, 8 B pro Feature für `times`, `COUNTER_COUNT` · 8 B pro Feature für `counters`

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `test` | String | 24 B + 1 B pro Byte Text (Heap) | `PartTest.name` bzw. die ID des Teils in der Library, Schlüssel des Snapshots. |
| `outcome` | [TestOutcome](#testoutcome) | wie [`TestOutcome`](#testoutcome), mindestens 40 B | Ob und wie das Teil gebaut wurde. |
| `hash` | u64 | 8 B | Hash über den Zustand nach `compact` im eigenen Dateiformat; zeigt jede Änderung an, entscheidet aber nicht über Bestanden. |
| `bodies` | [BodySnapshot](#bodysnapshot)[] | 24 B + 168 B pro Element (Heap); Länge unbegrenzt | Kennzahlen jedes Bodys in der Reihenfolge des Zustands, damit eine Änderung beschrieben werden kann. |
| `times` | u64[] | 24 B + 8 B pro Element (Heap); ein Element pro Feature | Median der Zeit pro Feature in ns, auf der Referenzmaschine gemessen. |
| `counters` | [CounterSet](#counterset)[] | 24 B + `COUNTER_COUNT` · 8 B pro Element (Heap); ein Element pro Feature | Zähler des Traces pro Feature, um eine Änderung der Zeit zu erklären und Zuwachs über `COUNTER_TOLERANCE` zu erkennen. |

## SweepResult

*class* `SweepResult` · Modul `Testing` · Quelle: testen.md

Das Ergebnis eines [`ParameterSweep`](#parametersweep): pro Wert des Parameters, ob das Teil gebaut wurde, und dann sein Volumen und die Anzahl seiner Faces. Invariante: alle Arrays haben denselben Index, `values[i]` gehört zu `built[i]`, `volumes[i]` und `faces[i]`; hergestellt von [`ParameterSweep::run`](#parametersweeprun).

**Größe:** 96 B + 25 B pro Wert (Heap); typisch `SWEEP_STEPS` = 20 Werte, also etwa 596 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `values` | f64[] | 24 B + 8 B pro Element (Heap); Länge `steps`, typisch `SWEEP_STEPS` = 20 | Die Werte des Parameters in aufsteigender Folge. |
| `built` | bool[] | 24 B + 1 B pro Element (Heap); Länge `steps` | Ob das Teil für `values[i]` gebaut wurde. |
| `volumes` | f64[] | 24 B + 8 B pro Element (Heap); Länge `steps` | Volumen des verfolgten Bodys, leer, wo nicht gebaut. |
| `faces` | usize[] | 24 B + 8 B pro Element (Heap); Länge `steps` | Anzahl der Faces des verfolgten Bodys, leer, wo nicht gebaut. |

## TestFailure

*class* `TestFailure` · Modul `Testing` · Quelle: testen.md

Eine verletzte Prüfung eines Tests, für den Entwickler: welcher Test, welche Prüfung mit den Zahlen und, wo es eine gibt, die Stelle der größten Abweichung für den Diff im Visualizer. Entsteht in [`ShapeCheck`](#shapecheck), [`ParameterSweep::run`](#parametersweeprun) und [`TestRunner::run`](#testrunnerrun); keine Invarianten über die Typen hinaus.

**Größe:** 80 B + Text (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `test` | String | 24 B + 1 B pro Byte Text (Heap) | Name des Tests, zu dem die Verletzung gehört. |
| `reason` | String | 24 B + 1 B pro Byte Text (Heap) | Für den Entwickler: welche Prüfung verletzt ist, mit den Zahlen. |
| `position` | [Vec3](#vec3)? | 32 B | Stelle der größten Abweichung, damit der Visualizer sie zeigen kann; leer, wenn die Prüfung keine Stelle hat. |

## TestOutcome

*enum* `TestOutcome` · Modul `Testing` · Quelle: testen.md

Wie der Bau eines Part-Tests ausgegangen ist, im [`Snapshot`](#snapshot) und im [`TestResult`](#testresult). Die Library hat eigene Ergebnisse eines Teils, ohne Snapshot. Die Fehler stehen als Text bzw. als [`BugKind`](#bugkind), damit der Diff im Repository lesbar bleibt.

**Größe:** max(32 B, 8 B + Größe von [`BugKind`](#bugkind)) + 8 B Tag, also mindestens 40 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Built` | – | 0 B | Gebaut und gültig. |
| `FeatureFailed` | usize feature, String error | 32 B + Text (Heap) | Ein Feature schlug fehl, der [`FeatureError`](#featureerror) als Text für den Diff im Repository. |
| `Bug` | usize feature, [BugKind](#bugkind) kind | 8 B + Größe von [`BugKind`](#bugkind) | Ein Bug im Kernel an dem Feature, mit Reproduktionsdatei. |
| `Timeout` | usize feature | 8 B | Das Feature brauchte länger als `FEATURE_TIMEOUT`. |
| `Crash` | – | 0 B | Der Prozess endete ohne Ergebnis, z. B. durch einen Stack Overflow. |

## TestResult

*class* `TestResult` · Modul `Testing` · Quelle: testen.md

Das Ergebnis eines Laufs von [`TestRunner::run`](#testrunnerrun): Ausgang, das neue Ergebnis in der Form eines Snapshots, alle verletzten Prüfungen und die Traces pro Feature. Invarianten: `failures` ist leer genau dann, wenn alle Prüfungen bestanden sind; `traces` hat die Stufe `Spans`, bei `Failed` die Stufe `Full`; hergestellt von [`TestRunner::run`](#testrunnerrun).

**Größe:** mindestens 256 B + Heap: der des Snapshots, 80 B pro [`TestFailure`](#testfailure), Traces

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `test` | String | 24 B + 1 B pro Byte Text (Heap) | Name des Tests bzw. ID des Teils. |
| `outcome` | [TestOutcome](#testoutcome) | wie [`TestOutcome`](#testoutcome), mindestens 40 B | Wie der Bau ausgegangen ist. |
| `snapshot` | [Snapshot](#snapshot) | wie [`Snapshot`](#snapshot), mindestens 144 B | Das neue Ergebnis in der Form eines Snapshots, das `approve!` schreibt. |
| `failures` | [TestFailure](#testfailure)[] | 24 B + 80 B pro Element (Heap) | Verletzte Prüfungen, leer, wenn alle bestanden sind. |
| `traces` | [TraceRecord](#tracerecord_1)[] | 24 B + Größe von [`TraceRecord`](#tracerecord_1) pro Element (Heap); ein Element pro Feature | Trace pro Feature, damit eine Verletzung im Visualizer und an den Zählern erklärt werden kann. |

## TestRunner

*class* `TestRunner` · Modul `Testing` · Quelle: testen.md

Führt Part-Tests aus, vergleicht ihre Ergebnisse mit den Snapshots und gibt Änderungen frei. Er prüft bei jedem Teil, was immer gilt (Gültigkeit und Determinismus), dazu die Erwartungen des Tests, und misst Zeiten und Zähler. Ohne Zustand und ohne Invarianten; liegt im Modul `Testing`.

**Größe:** 0 B

Keine Attribute.

**Methoden:** [approve!](#testrunnerapprove) · [compare](#testrunnercompare) · [run](#testrunnerrun)

### TestRunner::approve!

```
def approve!(TestResult results[])
```

**Eingabe:**

- `results` ([TestResult](#testresult)[]): Die Ergebnisse eines Laufs.

**Ausgabe:** nichts: Keine Rückgabe; die Snapshots im Repository sind geschrieben.

Schreibt die Snapshots aller Ergebnisse mit dem Urteil `Changed`. Die Freigabe wird mit der Änderung am Kernel committet, sodass der Diff zeigt, was sich an welchen Teilen geändert hat. Das `!` steht für das Schreiben der Snapshot-Dateien.

`Failed` wird nie freigegeben: Ist eine harte Erwartung falsch, wird der Test geändert, nicht der Snapshot.

**Ruft auf:** [TestRunner::compare](#testrunnercompare)

### TestRunner::compare

```
def compare(TestResult result, Snapshot? snapshot) -> Verdict
```

**Eingabe:**

- `result` ([TestResult](#testresult)): Das Ergebnis des Laufs.
- `snapshot` ([Snapshot](#snapshot)?): Der freigegebene Snapshot des Tests; leer bei einem neuen Test.

**Ausgabe:** [Verdict](#verdict): Das Urteil nach den Stufen von Snapshot und Freigabe.

Vergleicht das Ergebnis mit dem Snapshot in drei Stufen: Hash gleich ergibt `Unchanged`; Hash anders bei bestandenen Prüfungen ergibt `Changed`; eine verletzte Prüfung (Gültigkeit, Eigenschaft, Referenzform, harte Erwartung, Determinismus, eine Zeit über `PERF_TOLERANCE` oder ein Zähler über `COUNTER_TOLERANCE` über dem Snapshot) ergibt `Failed`.

Ohne Snapshot (neuer Test) ist das Urteil `Changed`, wenn alle Prüfungen bestanden sind, damit der erste Snapshot über die Freigabe entsteht.

**Ruft auf:** nichts, was die Architektur nennt

### TestRunner::run

```
def run(PartTest test) -> TestResult
```

**Eingabe:**

- `test` ([PartTest](#parttest)): Der auszuführende Test mit Quelle und Erwartungen.

**Ausgabe:** [TestResult](#testresult): Ergebnis mit Ausgang, neuem Snapshot, verletzten Prüfungen und Traces.

Baut das Teil aus seiner Quelle und prüft die Gültigkeit (kein `FeatureError.Internal`, `deep_check` jedes Bodys leer), den Determinismus (derselbe Hash mit einem und allen Threads und mit dem Trace auf `Off` und `Full`) und die Erwartungen des Tests. Dann bildet es den Snapshot: den Hash über den Zustand nach `compact`, die Kennzahlen jedes Bodys mit Massen und Genus, den Median der Zeit pro Feature über `PERF_RUNS` Läufe auf der Referenzmaschine und die Zähler.

Scheitert nicht, sondern sammelt jede verletzte Prüfung als [`TestFailure`](#testfailure); die Traces werden auf der Stufe `Spans` aufgezeichnet, bei einer Verletzung auf `Full`.

**Ruft auf:** [Part::regenerate!](#partregenerate), [World::deep\_check](#worlddeep_check), [World::compact](#worldcompact), [Shell::genus](#shellgenus), [BodyRef::mass\_properties](#bodyrefmass_properties), [BodyRef::area](#bodyrefarea), [ShapeCheck::distance](#shapecheckdistance)

## Translation

*class* `Translation` · Modul `Testing` · Quelle: testen.md

Ein Bauteil, übersetzt aus einem Programm: die Features bis zum ersten, das scheiterte, und wie die letzte Regenerierung endete. Hergestellt von [`FeatureScriptTranslator::translate`](#featurescripttranslatortranslate).

**Größe:** Größe von [`Part`](#part) + Größe von [`FeatureFailure`](#featurefailure) + 8 B Tag

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `part` | [Part](#part) | Größe von [`Part`](#part) | Das Bauteil. |
| `result` | Result&lt;(), [FeatureFailure](#featurefailure)&gt; | Größe von [`FeatureFailure`](#featurefailure) + 8 B Tag | Wie die letzte Regenerierung endete. |

## TranslationError

*enum* `TranslationError` · Modul `Testing` · Quelle: testen.md

Warum [`FeatureScriptTranslator::translate`](#featurescripttranslatortranslate) ein Programm nicht übersetzen kann. `Unsupported` wird zum Ergebnis `Unsupported` eines Teils und zählt nicht in die Quote, `Query` und `Syntax` zu `TranslationFailed`, einem Fehler des Übersetzers oder des Naming.

**Größe:** 32 B (24 B + 8 B Tag) + Text (Heap)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Unsupported` | String what | 24 B + Text (Heap) | Operation, Option oder Entity, die der Kernel noch nicht hat, z. B. fillet; für die Rangliste der fehlenden Features im Bericht. |
| `Query` | String detail | 24 B + Text (Heap) | Eine Abfrage lässt sich nicht auf eine Referenz abbilden. |
| `Syntax` | String detail | 24 B + Text (Heap) | Das Programm ist nicht lesbar. |

## Verdict

*enum* `Verdict` · Modul `Testing` · Quelle: testen.md

Das Urteil des Vergleichs eines Laufs mit seinem Snapshot. Der Hash zeigt jede Änderung an, entscheidet aber nicht über Bestanden: `Changed` ist bestanden und wird gesammelt freigegeben, `Failed` wird nie freigegeben.

**Größe:** 32 B (`Failed` mit 24 B + 8 B Tag) + 80 B pro [`TestFailure`](#testfailure) (Heap)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Unchanged` | – | 0 B | Hash gleich: bestanden, still. |
| `Changed` | – | 0 B | Hash anders, alle Prüfungen bestanden: wird gemeldet und mit einem Befehl freigegeben. |
| `Failed` | [TestFailure](#testfailure) failures[] | 24 B + 80 B pro Element (Heap) | Gültigkeit, Eigenschaft, Referenzvergleich, harte Erwartung, Determinismus oder Performance verletzt, mit allen Verletzungen. |

# Features

Bauteil, Feature-Historie, Features, Referenzen, Regenerierung, Benennen am Ende jedes Features. Öffentlich.

[BasePlane](#baseplane) · [BooleanFeature](#booleanfeature) · [BooleanSpec](#booleanspec) · [BugFile](#bugfile) · [BugSink](#bugsink) · [CheckFailure](#checkfailure) · [EndCondition](#endcondition) · [EntityKind](#entitykind) · [ExtrudeExtent](#extrudeextent) · [ExtrudeFeature](#extrudefeature) · [ExtrudeOperation](#extrudeoperation) · [Feature](#feature) · [FeatureError](#featureerror) · [FeatureFailure](#featurefailure) · [FilletFeature](#filletfeature) · [FilletSet](#filletset) · [IndexEntry](#indexentry) · [Located](#located) · [NameIndex](#nameindex) · [Namer](#namer) · [Need](#need) · [OperationFailure](#operationfailure) · [ParameterError](#parametererror) · [Part](#part) · [Reference](#reference) · [ReferenceError](#referenceerror) · [Regeneration](#regeneration) · [ReorderError](#reordererror) · [Resolution](#resolution) · [SketchEntry](#sketchentry) · [SketchFeature](#sketchfeature) · [SketchPlacement](#sketchplacement) · [State](#state)

## BasePlane

*enum* `BasePlane` · Quelle: features.md

Die drei Grundebenen durch den Weltursprung, auf die ein Sketch gelegt werden kann. Sie ändern sich nie und sind deshalb Werte statt Objekte des Modells. Ihre Frames folgen aus derselben Regel wie die eines Face (Ursprung als Projektion des Weltursprungs, x-Achse Z × n bzw. Projektion von X); die Achsen der Varianten sind das Ergebnis dieser Regel, kein eigener Fall.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Top` | – | 0 B | Ebene mit der Normale Z, x = X, y = Y. |
| `Front` | – | 0 B | Ebene mit der Normale −Y, x = X, y = Z. |
| `Right` | – | 0 B | Ebene mit der Normale X, x = Y, y = Z. |

## BooleanFeature

*class* `BooleanFeature` · Quelle: features.md

Das Feature, das vorhandene Bodies vereinigt, voneinander abzieht oder schneidet. Es erzeugt keine neuen Faces, nur Stücke vorhandener, und vergibt deshalb nur über [`Regeneration::finish!`](#regenerationfinish) Namen. Die Formen in [`BooleanSpec`](#booleanspec) folgen dem, was der Anwender meint: Bei Unite und Intersect sind alle Bodies gleichberechtigt, bei Subtract nicht. Invarianten (beim Regenerieren geprüft): genug Bodies je Liste, nur Solids, bei Subtract kein Body in beiden Rollen. Die Methoden `name`, `suppressed?` und `references_mut!` kommen aus dem Trait [`Feature`](#feature).

**Größe:** 80 B + 16 B pro Referenz in `spec` (Heap)

**Implementiert:** [Feature](#feature)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name des Features, z. B. Boolean 1. |
| `suppressed` | bool | 1 B | Unterdrückt wirkt das Feature beim Regenerieren wie eines, das nichts tut. |
| `spec` | [BooleanSpec](#booleanspec) | 64 B + 16 B pro Referenz (Heap) | Art des Booleans und die Referenzen auf seine Bodies. |

**Methoden:** [references](#booleanfeaturereferences) · [regenerate](#booleanfeatureregenerate)

### BooleanFeature::references

```
def references -> &Reference[]
```

**Eingabe:** keine

**Ausgabe:** &[Reference](#reference)[]: Bei `Unite` und `Intersect` die `bodies`, bei `Subtract` erst `targets`, dann `tools`.

Liefert die Referenzen des Features in fester Reihenfolge: bei `Unite` und `Intersect` die Liste `bodies`, bei `Subtract` erst `targets`, dann `tools`. Der Index bestimmt `FeatureError.Reference(index, …)` und die Zuordnung beim Nachführen.

**Ruft auf:** nichts, was die Architektur nennt

### BooleanFeature::regenerate

```
def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
```

**Eingabe:**

- `ctx` (mut [Regeneration](#regeneration)): Kontext der Regenerierung; `ctx.state.world` wird verändert.

**Ausgabe:** Result&lt;(), [FeatureError](#featureerror)&gt;: Erfolg, wenn der Boolean gewirkt hat und das Ergebnis benannt ist; sonst der Fehler des Features.

Löst jede Liste für sich nach den gemeinsamen Regeln auf (`Many`, Art [`Body`](#body), doppelte entfernt, nach der Ordnung der Namen sortiert, nur Solids, sonst `Reference(index, WrongKind)` bzw. `Parameter(NotSolid)`). `Unite` und `Intersect` brauchen mindestens zwei Bodies, `Subtract` mindestens ein Ziel und ein Werkzeug, sonst `Parameter(TooFewBodies)`; ein Body als Ziel und Werkzeug ergibt `Parameter(BodyInBothRoles)`.

Dann [`World::boolean!`](#worldboolean): `Unite` mit dem ersten Body als Ziel und den übrigen als Werkzeugen; hat das Ergebnis gleich viele Bodies wie die Eingabe, ist nichts verschmolzen (`Parameter(NothingMerged)`). `Subtract` pro Ziel mit allen Werkzeugen, wobei jedes Ziel außer dem letzten und mit `keep_tools` jedes Ziel Kopien aus [`World::copy_body!`](#worldcopy_body) bekommt; ohne jedes `BooleanResult.overlaps` scheitert es mit `Parameter(NothingRemoved)`. `Intersect` mit allen Bodies nacheinander, A ∩ B ∩ C; leeres Ergebnis ergibt `Parameter(NoOverlap)`. Zum Schluss [`Regeneration::finish!`](#regenerationfinish), das Twins aus Kopien unterscheidet.

Alle Fehler von `boolean!`, auch `OpenOperand`, kann ein gültiges Feature auslösen; sie werden zu `FeatureError.Operation`. Kosten: die Booleans, dazu bei `keep_tools` oder mehreren Zielen die Kopien der Werkzeuge, etwa 6 µs und 1,08 KB pro Face eines Werkzeugs und Ziel.

**Ruft auf:** [Regeneration::resolve!](#regenerationresolve), [Name::cmp](#namecmp), [World::boolean!](#worldboolean), [World::copy\_body!](#worldcopy_body), [Regeneration::finish!](#regenerationfinish)

## BooleanSpec

*enum* `BooleanSpec` · Quelle: features.md

Die drei Formen eines [`BooleanFeature`](#booleanfeature), wie sie z. B. auch Onshape anbietet. Invarianten (beim Regenerieren geprüft): `Unite` und `Intersect` mit mindestens zwei Bodies, `Subtract` mit mindestens einem Ziel und einem Werkzeug und ohne Body in beiden Listen.

**Größe:** 64 B (größte Variante `Subtract` mit 56 B + 8 B Tag) + 16 B pro Referenz (Heap)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Unite` | [Reference](#reference) bodies[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Alle Bodies vereinigt, mindestens zwei; der verschmolzene Body behält den Namen des ersten darin. |
| `Subtract` | [Reference](#reference) targets[], [Reference](#reference) tools[], bool keep_tools | 56 B (2 × 24 B + 1 B, gepolstert) + 16 B pro Element (Heap) | Die Werkzeuge werden von jedem Ziel abgezogen; mit `keep_tools` bleiben die Werkzeuge als Bodies erhalten. |
| `Intersect` | [Reference](#reference) bodies[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Was in allen Bodies liegt, mindestens zwei. |

## BugFile

*class* `BugFile` · Quelle: fehler.md

**Schicht:** Enthält die Feature-Liste ([`Feature`](#feature)) und den Zustand vor dem Feature ([`State`](#state)), also Typen der Feature-Schicht, und kann deshalb nicht im Modul `Errors` ganz unten liegen.

Der Inhalt einer Reproduktionsdatei: alles, was ein Entwickler braucht, um einen Bug bitgenau nachzustellen, weil der Kernel deterministisch rechnet und ein Zustand ein unveränderlicher Wert ist. Einen Trace enthält sie nicht, er entsteht beim Nachstellen. Hergestellt an der Grenze in [`Part::regenerate!`](#partregenerate) bzw. [`Part::preview`](#partpreview) und an [`BugSink::write!`](#bugsinkwrite) übergeben; nach dem Beheben wird die Datei zum Regressionstest.

**Größe:** 192 B + wie [`State`](#state) inline (24 + 24 + 8 B, [`State`](#state), 136 B [`BugPayload`](#bugpayload)); Heap: Text, Features und Zustand (geteilt mit dem Bauteil)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `version` | String | 24 B + 1 B pro Byte Text (Heap) | Version des Kernels, damit derselbe Build genommen wird. |
| `features` | [Feature](#feature) features[] | 24 B + Größe von [`Feature`](#feature) pro Element (Heap); Länge unbegrenzt | `Part.features` mit Parametern und Referenzen, um das Modell von vorn aufzubauen. |
| `feature` | usize | 8 B | Index des fehlgeschlagenen Features. |
| `input` | [State](#state) | wie [`State`](#state) | Zustand vor dem Feature, um nur dieses Feature laufen zu lassen, ohne dass ein Bug davor den gesuchten verdeckt. |
| `payload` | [BugPayload](#bugpayload) | 136 B | Stelle des Abbruchs, Stack und Meldung. |

## BugSink

*trait* `BugSink` · Quelle: fehler.md

**Schicht:** Der Trait nimmt ein [`BugFile`](#bugfile) an, das [`Feature`](#feature) und [`State`](#state) der Feature-Schicht enthält, und wird von der Anwendung am Bauteil gesetzt (`Part.sink`).

Wohin eine Reproduktionsdatei geht, entscheidet die Anwendung, dass sie geschrieben wird, der Kernel: Ein Trait statt eines Pfads, weil der Kernel nicht weiß, ob er auf einem Desktop, einem Server oder im Browser läuft. Von der Anwendung beim Anlegen des Bauteils gesetzt (`Part.sink`); der Kernel liefert eine Implementierung, die in ein Verzeichnis schreibt, eine Datei pro Bug, benannt nach Nummer und Zeit.

**Methoden:** [write!](#bugsinkwrite)

### BugSink::write!

```
def write!(BugFile file) -> BugId
```

**Eingabe:**

- `file` ([BugFile](#bugfile)): Der Inhalt der Reproduktionsdatei.

**Ausgabe:** [BugId](#bugid): Die Nummer, unter der die Datei abgelegt ist.

Schreibt die Reproduktionsdatei (oder lädt sie hoch, sammelt sie) und gibt ihre Nummer zurück; braucht exklusiven Zugriff auf self. Wird an der Grenze als erstes nach einem gefangenen Bug gerufen, bevor irgendetwas anderes schiefgehen kann. Gespeichert wird im eigenen Dateiformat, Namen als Knotentabelle.

**Ruft auf:** nichts, was die Architektur nennt

## CheckFailure

*class* `CheckFailure` · Quelle: fehler.md

Die Verstöße eines Bodys gegen die Prüfung, Ergebnis von [`World::deep_check`](#worlddeep_check) und als `FeatureError.Check` ein Scheitern des Features, wenn das Ergebnis die Mindestgröße verletzt. Enthält alle Verstöße, nicht nur den ersten, damit die UI alle Stellen markieren kann. Invariante: errors ist nicht leer. Hergestellt von [`World::deep_check`](#worlddeep_check). Gehört laut Doku zur Schicht Features.

**Größe:** 32 B + 48 B pro [`CheckError`](#checkerror) (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `body` | [Name](#name) | 8 B | Welcher Body des Ergebnisses die Verstöße hat. |
| `errors` | [CheckError](#checkerror) errors[] | 24 B + 48 B pro Element (Heap); Länge unbegrenzt | Alle Verstöße des Bodys. |

## EndCondition

*enum* `EndCondition` · Quelle: features.md

Wo eine Seite einer Extrusion endet. L(`Blind(length)`) ist `length`, L(`UpToVertex(vertex)`) der Abstand des Points des Vertex von der Ebene des Sketches in Richtung der Seite. Invarianten (beim Regenerieren geprüft): `length` größer als 0, sonst `Parameter(LengthNotPositive)`; der Vertex liegt auf der Seite, in die extrudiert wird, sonst `Parameter(EndOnWrongSide)`. Weitere End Conditions wie „Up to Face“ oder „Through All“ sind offen.

**Größe:** 24 B (größte Variante `UpToVertex` mit 16 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Blind` | f64 length | 8 B | Fester Abstand vom Sketch, größer als 0. |
| `UpToVertex` | [Reference](#reference) vertex | 16 B | Bis zur Ebene durch den Vertex parallel zum Sketch, mit `Need.One` aufgelöst, damit das Ende einem Modellpunkt folgt. |

## EntityKind

*enum* `EntityKind` · Quelle: naming.md

Art eines benennbaren Objekts, auf das eine Referenz zeigen kann. Bestimmt, unter welchen Objekten [`State::candidates`](#statecandidates) sucht.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Body` | – | 0 B | Ein Body. |
| `Face` | – | 0 B | Ein Face. |
| `Edge` | – | 0 B | Eine Edge. |
| `Vertex` | – | 0 B | Ein Vertex. |
| `Sketch` | – | 0 B | Ein Sketch. |
| `SketchEntity` | – | 0 B | Eine Entity in einem Sketch. |
| `Region` | – | 0 B | Eine Region eines Sketches. |

## ExtrudeExtent

*enum* `ExtrudeExtent` · Quelle: features.md

Wie weit ein [`ExtrudeFeature`](#extrudefeature) vom Sketch aus extrudiert: auf einer Seite, auf beiden Seiten mit je eigener End Condition oder symmetrisch. Daraus berechnet das Feature die Abstände a < b des Anfangs und des Endes entlang der Richtung n: `OneSide(end)` ergibt 0 und L(end), `TwoSides(first, second)` −L(second) und L(first), `Symmetric(length)` −length / 2 und length / 2. Invariante (beim Regenerieren geprüft): Längen sind größer als 0.

**Größe:** 56 B (größte Variante `TwoSides` mit 48 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `OneSide` | [EndCondition](#endcondition) end | 24 B | Vom Sketch in Richtung der Normale, mit `flip` dagegen, bis zur End Condition. |
| `TwoSides` | [EndCondition](#endcondition) first, [EndCondition](#endcondition) second | 48 B | `first` in Richtung, `second` in die Gegenrichtung, für eine Extrusion auf beiden Seiten mit verschiedenen Enden. |
| `Symmetric` | f64 length | 8 B | Gesamtlänge, je zur Hälfte auf beiden Seiten des Sketches. |

## ExtrudeFeature

*class* `ExtrudeFeature` · Quelle: features.md

Das Feature, das gewählte Regions eines ebenen Sketches senkrecht zu seiner Ebene extrudiert und pro Profil einen Werkzeug-Body baut, der je nach `operation` ein neuer Body wird oder mit Bodies aus einem ausdrücklichen Scope vereinigt, von ihnen abgezogen oder mit ihnen geschnitten wird. Es gibt bewusst kein eigenes Cut-Feature: Die Art des Features steckt im Namen jedes erzeugten Face, und mit `operation` bleiben Feature- und Face-Namen beim Umschalten zwischen den Ergebnisarten gleich. Invarianten (beim Regenerieren geprüft, nicht im Objekt): Längen sind fertige Zahlen größer als 0, die die Anwendung aus Ausdrücken ausgewertet hat; alle Regions stammen aus demselben ebenen Sketch. Die Methoden `name`, `suppressed?` und `references_mut!` kommen aus dem Trait [`Feature`](#feature).

**Größe:** 136 B + 16 B pro Element von `regions` und von `scope` (Heap); Länge unbegrenzt

**Implementiert:** [Feature](#feature)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name des Features, z. B. Extrude 1, Präfix der Namen aller erzeugten Faces. |
| `suppressed` | bool | 1 B | Unterdrückt wirkt das Feature beim Regenerieren wie eines, das nichts tut. |
| `regions` | [Reference](#reference)[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Die zu extrudierenden Regions eines ebenen Sketches, je mit `Need.Many` aufgelöst. |
| `extent` | [ExtrudeExtent](#extrudeextent) | 56 B | Wie weit in welche Richtung extrudiert wird: eine Seite, zwei Seiten oder symmetrisch. |
| `flip` | bool | 1 B | Kehrt die Richtung um: entgegen der Normale des Sketches statt in ihrer Richtung. |
| `operation` | [ExtrudeOperation](#extrudeoperation) | 32 B + 16 B pro Element von `scope` (Heap) | Was mit den Werkzeug-Bodies geschieht: neuer Body, vereinigen, abziehen oder schneiden. |

**Methoden:** [references](#extrudefeaturereferences) · [regenerate](#extrudefeatureregenerate)

### ExtrudeFeature::references

```
def references -> &Reference[]
```

**Eingabe:** keine

**Ausgabe:** &[Reference](#reference)[]: Alle Referenzen in fester Reihenfolge: `regions`, die Vertices der End Conditions, der Scope.

Liefert die Referenzen des Features in dieser Reihenfolge: zuerst `regions`, dann die Vertices der End Conditions vom Typ `UpToVertex` (erst `first` bzw. `end`, dann `second`), zuletzt der Scope von `operation`. Die Position bestimmt den Index in `FeatureError.Reference(index, …)` und die Zuordnung beim Nachführen.

**Ruft auf:** nichts, was die Architektur nennt

### ExtrudeFeature::regenerate

```
def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
```

**Eingabe:**

- `ctx` (mut [Regeneration](#regeneration)): Kontext der Regenerierung; `ctx.state.world` wird verändert.

**Ausgabe:** Result&lt;(), [FeatureError](#featureerror)&gt;: Erfolg, wenn die Werkzeuge nach `operation` in den Zustand eingearbeitet und benannt sind; sonst der Fehler des Features.

Löst jede Referenz in `regions` mit `Many` auf (Treffer aus verschiedenen Sketches: `Parameter(RegionsFromDifferentSketches)`), bei `Add`, `Remove` und `Intersect` den Scope nach den gemeinsamen Regeln: jede Referenz mit `Many`, Art [`Body`](#body) (sonst `Reference(index, WrongKind)`), doppelte Treffer entfernt, nach der Ordnung der Namen sortiert, nur Solids (sonst `Parameter(NotSolid)`); leerer Scope ergibt `Parameter(EmptyScope)`. Dann fasst [`Sketch::profiles`](#sketchprofiles) benachbarte Regions zu Profilen zusammen (Scheitern: `FeatureError.Sketch`). Die Richtung n ist die z-Achse des Sketches, mit `flip` umgekehrt; aus `extent` folgen die Abstände a < b entlang n (L von `UpToVertex` ist der Abstand des Vertex von der Ebene in Richtung der Seite; nicht positiv: `Parameter(EndOnWrongSide)`; Länge ≤ 0: `Parameter(LengthNotPositive)`).

Pro Profil werden die Curves und Ecken der [`SketchLoop`](#sketchloop)s in den Raum gebracht und um a · n verschoben, zu [`ProfileLoop`](#profileloop)s mit dem Namen der Entity je Segment; [`World::planar_sheet!`](#worldplanar_sheet) baut daraus ein Sheet in der verschobenen Ebene, [`World::extrude!`](#worldextrude) mit dem Vektor (b − a) · n und einem Callback für die Namen (Side nach der Entity, Cap Start/End nach den Regions des Profils, Rails und Kopien implizit) das Werkzeug, und [`World::remove_body!`](#worldremove_body) entfernt das Sheet. Danach das Ergebnis nach `operation`: `NewBody` lässt die Werkzeuge stehen; `Add` macht einen Unite mit dem ersten Body des Scope als Ziel (bleibt ein Werkzeug getrennt: `Parameter(NoContact)`); `Remove` macht pro Ziel einen Subtract mit Kopien der Werkzeuge außer beim letzten Ziel (kein `BooleanResult.overlaps`: `Parameter(NothingRemoved)`); `Intersect` schneidet jedes Ziel einzeln mit jedem Werkzeug, mit Kopien (bleibt von einem Ziel nichts: `Parameter(NoOverlap)`). Zum Schluss [`Regeneration::finish!`](#regenerationfinish), das gleichnamige Bodies und Faces als Twins unterscheidet.

Fehler der Operationen werden zu `FeatureError.Operation`; `NotPlanarSheet`, `GapAtCorner` und `Unnamed` kann ein gültiges Feature nicht auslösen und sind Bugs (`ImpossibleFailure`), `OpenOperand` dagegen schon. Kosten: die Booleans, dazu die Kopien mit etwa 6 µs und 1,08 KB pro Face; teuer nur bei `Intersect` mit m Profilen an einem großen Body, (m − 1) · F Kopien von Faces, bei F = 20.000 und m = 2 etwa 0,1 s und 22 MB.

**Ruft auf:** [Regeneration::resolve!](#regenerationresolve), [Name::cmp](#namecmp), [Sketch::profiles](#sketchprofiles), [World::planar\_sheet!](#worldplanar_sheet), [World::extrude!](#worldextrude), [World::remove\_body!](#worldremove_body), [World::edge](#worldedge), [Regeneration::created](#regenerationcreated), [World::boolean!](#worldboolean), [World::copy\_body!](#worldcopy_body), [World::body](#worldbody), [Bug::raise](#bugraise), [Regeneration::finish!](#regenerationfinish)

## ExtrudeOperation

*enum* `ExtrudeOperation` · Quelle: features.md

Die Ergebnisart eines [`ExtrudeFeature`](#extrudefeature): was mit den Werkzeug-Bodies geschieht. Der Scope ist immer ausdrücklich, es wird nie automatisch vereinigt; bietet die Anwendung „mit allen Bodies“ an, füllt sie `scope` mit Referenzen auf alle Bodies beim Anlegen. Invariante (beim Regenerieren geprüft): Bei `Add`, `Remove` und `Intersect` enthält `scope` mindestens eine Referenz, sonst `Parameter(EmptyScope)`. Die Namen der Faces hängen nicht von der Variante ab.

**Größe:** 32 B (Varianten mit Scope 24 B + 8 B Tag) + 16 B pro Referenz im Scope (Heap)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `NewBody` | – | 0 B | Jedes Werkzeug wird ein eigener Body. |
| `Add` | [Reference](#reference) scope[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Die Werkzeuge werden mit den Bodies aus `scope` vereinigt; ein Werkzeug ohne Kontakt ist der Fehler `NoContact`. |
| `Remove` | [Reference](#reference) scope[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Die Werkzeuge werden von den Bodies aus `scope` abgezogen; ohne jede Überlappung `NothingRemoved`. |
| `Intersect` | [Reference](#reference) scope[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Von jedem Body aus `scope` bleibt, was in der Vereinigung der Werkzeuge liegt; bleibt nichts, `NoOverlap`. |

## Feature

*trait* `Feature` · Quelle: naming.md

Interface jedes Features: eine Beschreibung aus Parametern und Referenzen ohne Geometrie, die beim Regenerieren in Aufrufe von Operationen übersetzt wird. Ein Feature hat genau eine Eingabe, den Zustand nach seinem Vorgänger, und muss ganz oder gar nicht gelingen. Implementiert von den konkreten Features (z. B. Sketch, Extrude, Fillet).

**Implementiert von:** [BooleanFeature](#booleanfeature), [ExtrudeFeature](#extrudefeature), [FilletFeature](#filletfeature), [SketchFeature](#sketchfeature)

**Methoden:** [name](#featurename) · [references](#featurereferences) · [references\_mut!](#featurereferences_mut) · [regenerate](#featureregenerate) · [suppressed?](#featuresuppressed)

### Feature::name

```
def name -> Name
```

**Eingabe:** keine

**Ausgabe:** [Name](#name): Name des Features, z. B. Extrude 1.

Gibt den Namen des Features zurück, vergeben beim Anlegen über [`Part::new_feature_name!`](#partnew_feature_name). Er ändert sich nie, auch nicht beim Einfügen oder Verschieben.

**Ruft auf:** nichts, was die Architektur nennt

### Feature::references

```
def references -> &Reference[]
```

**Eingabe:** keine

**Ausgabe:** &[Reference](#reference)[]: Alle Referenzen des Features, in fester Reihenfolge.

Gibt alle Referenzen des Features in fester Reihenfolge zurück, als Reference in das Feature. Gebraucht für das Umsortieren ([`Part::move!`](#partmove)) und das Nachführen; die Reihenfolge ist dieselbe wie in `Regeneration.resolutions`.

**Ruft auf:** nichts, was die Architektur nennt

### Feature::references\_mut!

```
def references_mut! -> &mut Reference[]
```

**Eingabe:** keine

**Ausgabe:** &mut [Reference](#reference)[]: Schreibende Reference auf die Referenzen, gleiche Reihenfolge wie `references`.

Gibt die Referenzen zum Schreiben zurück, damit [`Part::regenerate!`](#partregenerate) sie nachführen kann; braucht exklusiven Zugriff auf das Feature.

**Ruft auf:** nichts, was die Architektur nennt

### Feature::regenerate

```
def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
```

**Eingabe:**

- `ctx` (mut [Regeneration](#regeneration)): Kontext der Regenerierung mit Eingangszustand und dem Zustand, den das Feature aufbaut.

**Ausgabe:** Result&lt;(), [FeatureError](#featureerror)&gt;: Nichts bei Erfolg, sonst der Fehler des Features.

Löst seine Referenzen über `ctx` auf ([`Regeneration::resolve!`](#regenerationresolve)), ruft Operationen auf `ctx.state.world` auf und trägt das Ergebnis in `ctx.state` ein. Jedes neue Face bekommt seinen Namen nach den Regeln der Vergabe durch die Features ([`Regeneration::created`](#regenerationcreated)), nie einen, der von der Umsetzung abhängt.

Am Ende bringt [`Regeneration::finish!`](#regenerationfinish) die Namen in Ordnung. Scheitert eine Referenz, eine Operation oder eine Prüfung, scheitert das ganze Feature; `ctx.input` bleibt unversehrt.

**Ruft auf:** [Regeneration::resolve!](#regenerationresolve), [Regeneration::created](#regenerationcreated), [Regeneration::finish!](#regenerationfinish)

### Feature::suppressed?

```
def suppressed? -> bool
```

**Eingabe:** keine

**Ausgabe:** bool: Wahr, wenn das Feature unterdrückt ist.

Sagt, ob das Feature unterdrückt ist und beim Regenerieren wie ein Feature wirkt, das nichts tut.

**Ruft auf:** nichts, was die Architektur nennt

## FeatureError

*enum* `FeatureError` · Quelle: fehler.md

Die Art, wie ein Feature fehlschlagen kann, mit den Daten, die die UI zum Markieren und Erklären braucht; keine Texte. Jede Variante steht mit ihrer Bedeutung im Verzeichnis der Fehler. Hergestellt von den Features bzw. an der Grenze (`Internal`). Gehört zur Schicht Features.

**Größe:** 168 B (größte Variante `Internal` mit [`BugReport`](#bugreport) 160 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Parameter` | [ParameterError](#parametererror) error | 40 B | Die Parameter des Features passen nicht zusammen oder zum Modell. |
| `Reference` | usize index, [ReferenceError](#referenceerror) error | 40 B | Die Referenz Nummer index in [`Feature.references`](#featurereferences) ließ sich nicht auflösen. |
| `Operation` | [OperationFailure](#operationfailure) failure | 136 B | Eine Operation des Features ist gescheitert. |
| `Sketch` | [SketchError](#sketcherror) error | 32 B | Das Sketch-Feature konnte seinen Sketch nicht lösen oder seine Regions nicht bilden, oder ein Feature konnte aus den gewählten Regions keine Profile bilden. |
| `Check` | [CheckFailure](#checkfailure) failure | 32 B | Das Ergebnis hält die Mindestgröße nicht ein. |
| `Internal` | [BugReport](#bugreport) report | 160 B | Ein Bug im Kernel, an der Grenze gefangen, mit Bericht und Nummer der Reproduktionsdatei. |

## FeatureFailure

*class* `FeatureFailure` · Quelle: fehler.md

Was die Anwendung zurückbekommt, wenn ein Feature fehlschlägt, ob durch ein Scheitern oder einen an der Grenze gefangenen Bug: welches Feature (Wann) und warum ([`FeatureError`](#featureerror)). Ein Feature schlägt ganz oder gar nicht fehl; der Zustand davor bleibt erhalten. Hergestellt von [`Part::regenerate!`](#partregenerate) und [`Part::preview`](#partpreview) an der Grenze um jedes Feature. Gehört zur Schicht Features.

**Größe:** 184 B (8 B + 8 B + 168 B [`FeatureError`](#featureerror)); Heap je nach Variante

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `feature` | usize | 8 B | Index des fehlgeschlagenen Features in `Part.features`. |
| `feature_name` | [Name](#name) | 8 B | Name des Features, z. B. Extrude 3, für die Anzeige. |
| `error` | [FeatureError](#featureerror) | 168 B | Was fehlgeschlagen ist, mit den Daten der Variante. |

## FilletFeature

*class* `FilletFeature` · Quelle: features.md

Das Feature, das Edges eines oder mehrerer Bodies mit konstantem Radius verrundet. Die Operation ist [`World::blend!`](#worldblend); das Feature sammelt die Edges aus Edge-Referenzen (ausdrücklich) und Face-Referenzen (mitgenommen), teilt sie auf die Bodies auf, übergibt eine Kette pro Edge und vergibt die Namen. Welche Edges eine Kette bilden und ob eine Edge glatt ist, entscheidet der Blend, damit keine Frage zweimal gestellt wird. Invarianten: mindestens ein Set; Radien größer als 0 und keine Edge in zwei Sets mit verschiedenem Radius (beim Regenerieren geprüft). Die Methoden `name`, `suppressed?` und `references_mut!` kommen aus dem Trait [`Feature`](#feature).

**Größe:** 48 B + 32 B pro Set + 16 B pro Referenz (Heap)

**Implementiert:** [Feature](#feature)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name des Features, z. B. Fillet 1, Präfix der Namen der Blend- und Eckflächen. |
| `suppressed` | bool | 1 B | Unterdrückt wirkt das Feature beim Regenerieren wie eines, das nichts tut. |
| `sets` | [FilletSet](#filletset)[] | 24 B + 32 B pro Element (Heap); Länge unbegrenzt, mindestens 1 | Gruppen von Referenzen mit je einem Radius. |
| `propagate` | bool | 1 B | Tangential anschließende Edges mitnehmen, wird als `BlendOptions.propagate` weitergegeben; Vorgabe ja. |

**Methoden:** [references](#filletfeaturereferences) · [regenerate](#filletfeatureregenerate)

### FilletFeature::references

```
def references -> &Reference[]
```

**Eingabe:** keine

**Ausgabe:** &[Reference](#reference)[]: Die `targets` aller Sets, Set für Set.

Liefert die Referenzen des Features: die `targets` aller Sets hintereinander, Set für Set. Der Index bestimmt `FeatureError.Reference(index, …)` und die Zuordnung beim Nachführen.

**Ruft auf:** nichts, was die Architektur nennt

### FilletFeature::regenerate

```
def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
```

**Eingabe:**

- `ctx` (mut [Regeneration](#regeneration)): Kontext der Regenerierung; `ctx.state.world` wird verändert, die Namen kommen aus `ctx.input`.

**Ausgabe:** Result&lt;(), [FeatureError](#featureerror)&gt;: Erfolg, wenn mindestens ein Face entstanden ist und alles benannt ist; sonst der Fehler des Features.

Prüft die Radien (≤ 0: `Parameter(LengthNotPositive)`) und löst jede Referenz mit `Many` auf: Art [`Edge`](#edge) liefert ausdrückliche Edges, Art [`Face`](#face) die Edges aller Loops jedes getroffenen Face als mitgenommene, jede andere Art `Reference(index, WrongKind)`. Pro Edge werden Radius und Ausdrücklichkeit zusammengeführt; dieselbe Edge mit verschiedenen Radien in zwei Sets ergibt `Parameter(EdgeInTwoSets)`. Der Body jeder Edge folgt über eine ihrer Lanes (Lane → Loop → Face → Shell → Body); Bodies und Edges werden nach der Ordnung ihrer Namen sortiert, damit die Reihenfolge nicht von IDs abhängt.

Pro Body ein Aufruf von [`World::blend!`](#worldblend) mit einer [`BlendChainSpec`](#blendchainspec) pro Edge (Querschnitt `Circular(Constant(radius))`, `skip_unblendable` für mitgenommene Edges), [`BlendOptions`](#blendoptions) mit `propagate` und den Vorgaben (Ecken nach Vorgabe, `MinorityFirst`, Klippe und Kerbe erlaubt, keine Setbacks und Klippenkanten) und einem Callback, der Blend-Faces nach der Edge und Eckflächen nach dem Vertex benennt, beide mit den Namen aus `ctx.input.world`, weil `blend!` den Callback nach dem Löschen der Edges ruft. Scheitert ein Body, scheitert das ganze Feature. Liefern alle Aufrufe kein Face, ist das `Parameter(NothingToBlend)`. Zum Schluss [`Regeneration::finish!`](#regenerationfinish).

Eine ausdrücklich gewählte, nicht verrundbare Edge ergibt den Fehler des Blends (`SmoothEdge`, `LaminarEdge`, `SlitEdge`); `Unnamed` kann ein gültiges Feature nicht auslösen und ist ein Bug (`ImpossibleFailure`). Kosten: Sammeln O(Lanes der getroffenen Faces + ausdrückliche Edges), ein Weg zum Body pro Edge mit vier `get` (etwa 0,2 µs); vernachlässigbar gegen den Blend.

**Ruft auf:** [Regeneration::resolve!](#regenerationresolve), [World::face](#worldface), [World::lane](#worldlane), [LaneRef::loop](#lanerefloop), [ShellRef::body](#shellrefbody), [Name::cmp](#namecmp), `BlendChainSpec::new`, `BlendOptions::new`, `OverflowPolicy::new`, [World::blend!](#worldblend), [Regeneration::created](#regenerationcreated), [World::edge](#worldedge), [World::vertex](#worldvertex), [Bug::raise](#bugraise), [Regeneration::finish!](#regenerationfinish)

## FilletSet

*class* `FilletSet` · Quelle: features.md

Eine Gruppe von Referenzen eines [`FilletFeature`](#filletfeature) mit gemeinsamem konstantem Radius. Eine Edge-Referenz verrundet alle Edges, die ihr beim Regenerieren entsprechen, nach einer Teilung also alle Stücke; eine Face-Referenz alle Edges, die das Face beim Regenerieren hat, auch neu entstandene. Invariante (vom Feature beim Regenerieren geprüft): `radius` größer als 0.

**Größe:** 32 B + 16 B pro Referenz (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `targets` | [Reference](#reference)[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Edges oder Faces, je mit `Need.Many` aufgelöst. |
| `radius` | f64 | 8 B | Konstanter Radius der Verrundung für alle Edges des Sets, größer als 0. |

## IndexEntry

*enum* `IndexEntry` · Quelle: naming.md

Ein Objekt der World im [`NameIndex`](#nameindex); nur Faces, Edges und Vertices, weil Bodies wenige sind und durchlaufen werden.

**Größe:** 8 B (ID 4 B + Tag 4 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Face` | [FaceId](#faceid) face | 4 B | Ein Face, das die Wurzel trägt. |
| `Edge` | [EdgeId](#edgeid) edge | 4 B | Eine Edge, die die Wurzel trägt. |
| `Vertex` | [VertexId](#vertexid) vertex | 4 B | Ein Vertex, der die Wurzel trägt. |

## Located

*enum* `Located` · Quelle: naming.md

Ein Objekt eines Zustands, über ID bzw. Index adressiert. Nur intern für Index, Auflösen und Unterscheiden; nach außen gehen Namen, weil IDs den Kernel nicht verlassen. Gültig nur für den Zustand, aus dem es stammt.

**Größe:** 12 B (größte Variante 8 B, Tag auf 4 B gepolstert)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Body` | [BodyId](#bodyid) body | 4 B | Ein Body der World; IDs sind in der World eindeutig, ein Body-Index ist nicht nötig. |
| `Face` | [FaceId](#faceid) face | 4 B | Ein Face der World. |
| `Edge` | [EdgeId](#edgeid) edge | 4 B | Eine Edge der World. |
| `Vertex` | [VertexId](#vertexid) vertex | 4 B | Ein Vertex der World. |
| `Sketch` | u32 sketch | 4 B | Ein Sketch, als Index in `State.sketches`. |
| `SketchEntity` | u32 sketch, [EntityId](#entityid) entity | 8 B | Eine Entity eines Sketches, adressiert über Index des Sketches und ID der Entity. |
| `Region` | u32 sketch, u32 region | 8 B | Eine Region, adressiert über Index des Sketches und Index in `SketchEntry.regions`. |

## NameIndex

*class* `NameIndex` · Quelle: naming.md

Index des Zustands über alle Faces, Edges und Vertices seiner World: bildet jede Wurzel ([`Name::roots`](#nameroots)) auf die Objekte ab, die sie tragen. Alle Stücke eines Face stehen unter derselben Wurzel, ein verschmolzenes Objekt auch unter den Wurzeln seiner Teile; Bodies stehen nicht darin. Invariante: Jedes Objekt der World steht unter genau seinen Wurzeln; hergestellt von [`Namer::finish!`](#namerfinish) über `insert!` und `remove!`. Teilt seine unveränderten Teile mit den Indizes aller anderen Zustände.

**Größe:** 8 B (wie [`PersistentMap`](#persistentmap)) + Heap ≈ 56 B pro Eintrag (laut Kosten), bei 20.000 Faces etwa 5,1 Wurzeln pro Face, also ≈ 290 B pro Face

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `entries` | [PersistentMap](#persistentmap)&lt;[Name](#name), [IndexEntry](#indexentry)[]&gt; | 8 B (wie [`PersistentMap`](#persistentmap)) + Heap: pro Eintrag Schlüssel 8 B, Liste 24 B + 8 B pro Objekt, Anteil am Knoten | Wurzel → Objekte der World mit dieser Wurzel. |

**Methoden:** [candidates](#nameindexcandidates) · [insert!](#nameindexinsert) · [remove!](#nameindexremove)

### NameIndex::candidates

```
def candidates(World world, Name name, EntityKind kind) -> Located[]
```

**Eingabe:**

- `world` ([World](#world_2)): World des Zustands.
- `name` ([Name](#name)): Name, dessen Wurzeln nachgeschlagen werden.
- `kind` ([EntityKind](#entitykind)): Art der gesuchten Objekte (Face, Edge oder Vertex).

**Ausgabe:** [Located](#located)[]: Objekte der Art `kind`, die eine der Wurzeln von `name` tragen.

Schlägt jede Wurzel von `name` ([`Name::roots`](#nameroots)) in `entries` nach und gibt die Objekte der gesuchten Art zurück. Kosten: ein Nachschlagen pro Wurzel, höchstens `NAME_ROOT_LIMIT`.

**Ruft auf:** [Name::roots](#nameroots), [PersistentMap::get](#persistentmapget)

### NameIndex::insert!

```
def insert!(Name name, IndexEntry entry)
```

**Eingabe:**

- `name` ([Name](#name)): Name des Objekts.
- `entry` ([IndexEntry](#indexentry)): Das Objekt.

**Ausgabe:** nichts

Trägt `entry` unter allen Wurzeln von `name` ein; braucht exklusiven Zugriff auf den Index. Kopiert pro Wurzel O(log n) Knoten der HAMT.

**Ruft auf:** [Name::roots](#nameroots), [PersistentMap::get](#persistentmapget), [PersistentMap::set!](#persistentmapset)

### NameIndex::remove!

```
def remove!(Name name, IndexEntry entry)
```

**Eingabe:**

- `name` ([Name](#name)): Name, unter dem das Objekt stand.
- `entry` ([IndexEntry](#indexentry)): Das Objekt.

**Ausgabe:** nichts

Entfernt `entry` unter allen Wurzeln von `name`; braucht exklusiven Zugriff auf den Index. Kopiert pro Wurzel O(log n) Knoten der HAMT.

**Ruft auf:** [Name::roots](#nameroots), [PersistentMap::get](#persistentmapget), [PersistentMap::set!](#persistentmapset)

## Namer

*class* `Namer` · Quelle: naming.md

Bringt am Ende jedes Features die Namen in Ordnung: findet die Änderungen gegenüber dem Eingangszustand, unterscheidet gleichnamige Objekte, benennt neue Edges und Vertices, trägt den Index nach und prüft die Eindeutigkeit. Ohne eigenen Zustand; bearbeitet nur Objekte, die das Feature verändert oder angelegt hat, damit die Kosten nicht von der Größe der Bodies abhängen. Stellt die Invariante der Eindeutigkeit von [`State`](#state) her.

**Größe:** 0 B (keine Attribute)

Keine Attribute.

**Methoden:** [around\_of](#nameraround_of) · [distinguish](#namerdistinguish) · [finish!](#namerfinish)

### Namer::around\_of

```
def around_of(State state, Located member) -> Name[]
```

**Eingabe:**

- `state` ([State](#state)): Zustand zu Beginn des Schritts.
- `member` ([Located](#located)): Mitglied einer Gruppe.

**Ausgabe:** [Name](#name)[]: Die Namen der Umgebung des Mitglieds, als Menge.

Gibt die Umgebung nach der Tabelle zurück: bei einem Face die Faces jenseits seiner Edges, bei einer Edge die Faces an ihren Vertices ohne ihre eigenen Faces (leer bei einer Ring-Edge), bei einem Vertex seine Edges, bei einem Body seine Faces. Es gelten die Namen, wie sie zu Beginn des Schritts sind.

**Ruft auf:** [State::name\_of](#statename_of)

### Namer::distinguish

```
def distinguish(Regeneration ctx, Name base, Located members[], bool kept[]) -> Name[]
```

**Eingabe:**

- `ctx` ([Regeneration](#regeneration)): Kontext des Features, liefert Zustand, Eingang und Namen des Features.
- `base` ([Name](#name)): Gemeinsamer Name der Gruppe.
- `members` ([Located](#located)[]): Alle lebenden Objekte einer Art mit dem Namen `base`.
- `kept` (bool[]): `kept[i]`: `members[i]` ist ein Original, das seinen Namen behält.

**Ausgabe:** [Name](#name)[]: Die neuen Namen in der Reihenfolge von `members`; für behaltene Originale `base`.

Berechnet für jedes Mitglied die Umgebung (`around_of`), entfernt, was alle gemeinsam haben, und bildet aus den `NAME_AROUND_LIMIT` kleinsten übrigen Namen nach [`Name::cmp`](#namecmp) die `Evidence::Around`; Namen, die `ambiguous?` sind, gehen nicht ein. Unterscheidet die Umgebung ein Mitglied, ist `rank` = `NO_RANK`.

Mitglieder mit gleicher Umgebung werden nach ihrer Bounding Box im Koordinatensystem der Lage ([`State::frame_of`](#stateframe_of)) lexikographisch geordnet, `rank` zählt ab `FIRST_NUMBER`; stimmen zwei Boxes in allen sechs Zahlen innerhalb der linearen Auflösung überein, bekommen beide `ambiguous`. Die Schlüssel und Boxes kommen in eine gemeinsame [`SplitGroup`](#splitgroup).

Jedes nicht behaltene Mitglied bekommt [`Name::linked`](#namelinked) mit einem Glied der Art `Piece`, wenn `ctx.input` ein Objekt mit dem Namen `base` hat, sonst `Twin`. Behaltene Originale gehen in die Schlüssel der anderen ein, bekommen aber selbst kein Glied.

**Ruft auf:** [Namer::around\_of](#nameraround_of), [Name::ambiguous?](#nameambiguous), [Name::cmp](#namecmp), [State::frame\_of](#stateframe_of), [FaceRef::box](#facerefbox), [EdgeRef::box](#edgerefbox), [VertexRef::box](#vertexrefbox), [BodyRef::box](#bodyrefbox), [Name::linked](#namelinked)

### Namer::finish!

```
def finish!(mut Regeneration ctx)
```

**Eingabe:**

- `ctx` (mut [Regeneration](#regeneration)): Kontext des gerade fertigen Features; `ctx.state` wird benannt, `ctx.input` dient als Vergleich.

**Ausgabe:** nichts

Führt die Schritte des Ablaufs in fester Reihenfolge aus: (1) Änderungen über [`Arena::diff`](#arenadiff) Arena für Arena gegen die World von `ctx.input` finden, in O(Änderungen); (2) Gruppen gleichnamiger neuer und geänderter Faces unterscheiden (`distinguish`); (3) neuen Edges ohne Namen [`Name::edge`](#nameedge) aus den Namen ihrer Faces geben und Gruppen unterscheiden; (4) ebenso Vertices mit [`Name::vertex`](#namevertex) aus Faces und Rand-Edges; (5) Bodies unterscheiden; (6) den Index für die geänderten Objekte nachtragen und die Eindeutigkeit über den Index prüfen.

Die Reihenfolge ist fest, damit unterschiedene Faces in die Namen neuer Edges eingehen und diese in die der Vertices. Ein Face ohne Namen oder zwei Objekte mit demselben Namen sind Bugs: [`Bug::raise`](#bugraise) mit `Unnamed` bzw. `DuplicateName`.

Kosten: O(k · Grad) mit k geänderten Objekten und Grad Nachbarn pro Objekt; Gruppen sind klein.

**Ruft auf:** [Arena::diff](#arenadiff), [Namer::distinguish](#namerdistinguish), [Name::edge](#nameedge), [Name::vertex](#namevertex), [NameIndex::insert!](#nameindexinsert), [NameIndex::remove!](#nameindexremove), [Bug::raise](#bugraise)

## Need

*enum* `Need` · Quelle: naming.md

Wie viele Objekte ein Feature an einer Referenz braucht; bestimmt die Prüfung am Ende von [`Reference::resolve`](#referenceresolve).

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `One` | – | 0 B | Genau ein Objekt; mehrere Treffer sind erlaubt, wenn sie dieselbe Geometrie haben ([`State::same_geometry?`](#statesame_geometry)), z. B. für die Ebene eines Sketches. |
| `Many` | – | 0 B | Mindestens ein Objekt, z. B. für die Edges eines Fillets nach einer Teilung. |

## OperationFailure

*class* `OperationFailure` · Quelle: fehler.md

Das Scheitern einer Operation innerhalb eines Features: welche Operation, ihr Fehler, die beteiligten Objekte als Namen und die Stelle im Raum. Eine Operation liefert ihren Fehler mit IDs ihrer Eingabe; das Feature übersetzt sie in Namen, weil nur es weiß, woraus es die Eingabe gebaut hat. Hergestellt vom Feature. Gehört zur Schicht Features.

**Größe:** 136 B (1 B + 7 B Polster + 72 B + 24 B + 32 B) + 8 B pro Objekt (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `operation` | [OperationKind](#operationkind) | 1 B (auf 8 B gepolstert) | Welche Operation des Features gescheitert ist. |
| `error` | [OperationError](#operationerror) | 72 B | Der Fehler der Operation mit seinen Daten. |
| `objects` | [Name](#name) objects[] | 24 B + 8 B pro Element (Heap); Länge unbegrenzt, leer, wenn die Operation keine nennt | Beteiligte Objekte, vom Feature aus den IDs der Operation übersetzt. |
| `position` | [Vec3](#vec3)? | 32 B (24 B + 8 B) | Stelle im Raum, wenn das Scheitern eine hat, z. B. der Punkt, an dem ein Schnitt scheitert. |

## ParameterError

*enum* `ParameterError` · Quelle: fehler.md · *nur im Text beschrieben*

Die Fehler, mit denen ein Feature seine Parameter zurückweist, weil sie nicht zusammen oder nicht zum Modell passen (Extrude, Boolean, Fillet, Sketch auf einem Face). Nur im Verzeichnis der Fehler als Tabelle beschrieben, die Varianten sind daraus abgeleitet. Kommt als `FeatureError.Parameter` an. Gehört zur Schicht Features.

**Größe:** 40 B (größte Variante `EdgeInTwoSets` 32 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `RegionsFromDifferentSketches` | [Name](#name) sketches[] | 24 B | Extrude: Die aufgelösten Regions liegen in mehr als einem Sketch; die UI nennt die Sketches. |
| `EndOnWrongSide` | [Name](#name) vertex, f64 distance | 16 B | Extrude mit `UpToVertex`: Der Vertex liegt nicht auf der Seite, in die extrudiert wird, oder in der Ebene; distance mit Vorzeichen in Richtung der Seite. |
| `LengthNotPositive` | f64 length | 8 B | Extrude mit `Blind` bzw. `Symmetric` und length ≤ 0, oder Fillet mit radius ≤ 0 in einem Set. |
| `NotPlanarFace` | [Name](#name) face | 8 B | Sketch mit `OnFace`: Die Surface des Face ist keine Plane. |
| `EmptyScope` | – | 0 B | Extrude mit `Add`, `Remove` oder `Intersect` ohne Referenz im Scope. |
| `NotSolid` | [Name](#name) body | 8 B | Extrude mit Scope oder Boolean: Ein aufgelöster Body ist ein Sheet. |
| `NoContact` | [Name](#name) regions[] | 24 B | Extrude mit `Add`: Ein Werkzeug berührt keinen Body des Scope oder nur in einer Kante oder einem Punkt; regions sind die Regions der getrennten Werkzeuge. |
| `NothingRemoved` | – | 0 B | Extrude mit `Remove` oder Boolean `Subtract`: Kein Werkzeug teilt Volumen mit einem Ziel. |
| `NoOverlap` | [Name](#name) bodies[] | 24 B | Extrude bzw. Boolean mit `Intersect`: Bodies ohne gemeinsames Volumen. |
| `TooFewBodies` | usize count | 8 B | Boolean: `Unite` oder `Intersect` mit weniger als zwei Bodies, `Subtract` ohne Ziel oder Werkzeug; count ist die Anzahl der zu kurzen Liste. |
| `BodyInBothRoles` | [Name](#name) body | 8 B | Boolean `Subtract`: Ein Body ist Ziel und Werkzeug. |
| `NothingMerged` | [Name](#name) bodies[] | 24 B | Boolean `Unite`: Kein Body berührt einen anderen. |
| `EdgeInTwoSets` | [Name](#name) edge, usize sets[] | 32 B | Fillet: Eine Edge kommt in zwei Sets mit verschiedenen Radien vor; sets sind die Indizes der Sets. |
| `NothingToBlend` | – | 0 B | Fillet: Keine Edge wurde verrundet, weil alle aus Face-Referenzen stammen und glatt oder Rand-Edges sind. |

## Part

*class* `Part` · Quelle: naming.md

Das Bauteil: eine lineare Liste von Features, die die Wahrheit ist, dazu die Rollback-Marke, die Zähler für die Namen der Features und der Cache der Zustände nach jedem Feature. Invarianten: `rollback` ≤ Länge von `features`; `states[i]` ist, wenn vorhanden, der Zustand nach `features[i]` und hängt nur von `features[0..=i]` ab; Namen von Features werden nie wiederverwendet. Die Methoden des Bauteils stellen sie her, `revision` zählt jede Änderung an `features`. Die Zustände sind ein Cache und lassen sich jederzeit neu berechnen; gespeichert werden die Features und optional der letzte Zustand.

**Größe:** 128 B + Heap: 16 B pro Feature (Annahme: Pointer und vtable des Traits [`Feature`](#feature)) und Größe von [`State`](#state) (336 B) pro Eintrag in `states`; Länge unbegrenzt, typisch 300 Features (realistische World)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `features` | [Feature](#feature)[] | 24 B + 16 B pro Feature (Heap, Annahme: Pointer und vtable) + Daten des Features; Länge unbegrenzt, typisch 300 (realistische World) | Die Features in der Reihenfolge der Regenerierung, die einzige Wahrheit des Bauteils. |
| `rollback` | usize | 8 B | Anzahl der Features vor der Rollback-Marke; dahinter wird nichts berechnet, neue Features werden hier eingefügt. |
| `counters` | [NameCounters](#namecounters) | 24 B + 4 B pro Token (Heap) | Nächste freie Nummer pro Art von Feature, damit Namen von Features nie wiederverwendet werden. |
| `states` | [State](#state)?[] | 24 B + 336 B pro Element (Heap, `State?` so groß wie [`State`](#state)); Länge wie `features` | Cache: `states[i]` ist der Zustand nach `features[i]`, leer, wenn noch nicht berechnet. |
| `sink` | [BugSink](#bugsink) | 16 B (Annahme: Pointer und vtable des Traits) | Von der Anwendung gesetzter Empfänger, der bei einem Bug im Kernel die Reproduktionsdatei schreibt. |
| `trace_level` | [TraceLevel](#tracelevel_1) | 1 B | Stufe des Traces, mit der jedes Feature aufgezeichnet wird, anfangs `Off`. |
| `trace_sink` | [TraceSink](#tracesink)? | 16 B (Annahme: Pointer und vtable, leer als Null) | Empfänger des Traces jedes Features; leer heißt, es wird nicht aufgezeichnet. |
| `revision` | u64 | 8 B | Zählt jede Änderung an `features`, damit der Tausch nach einem Neubau der Familie erkennt, ob sich inzwischen etwas geändert hat. |

**Methoden:** [insert!](#partinsert) · [move!](#partmove) · [new\_feature\_name!](#partnew_feature_name) · [preview](#partpreview) · [rebuild!](#partrebuild) · [regenerate!](#partregenerate) · [remove!](#partremove) · [suppress!](#partsuppress)

### Part::insert!

```
def insert!(usize at, move Feature feature)
```

**Eingabe:**

- `at` (usize): Position in `features`, höchstens `rollback`.
- `feature` (move [Feature](#feature)): Das neue Feature; geht in den Besitz des Bauteils über.

**Ausgabe:** nichts

Fügt das Feature an der Stelle `at` ein und schiebt die Rollback-Marke dahinter. Vorbedingung: `at` ≤ `rollback`. Erhöht `revision`; kein Name eines Features ändert sich.

**Ruft auf:** nichts, was die Architektur nennt

### Part::move!

```
def move!(usize from, usize to) -> Result<(), ReorderError>
```

**Eingabe:**

- `from` (usize): Bisherige Position des Features.
- `to` (usize): Neue Position des Features.

**Ausgabe:** Result&lt;(), [ReorderError](#reordererror)&gt;: Nichts bei Erfolg, sonst `DependsOn` mit dem Feature, das die Reihenfolge verletzen würde.

Verschiebt ein Feature in der Liste. Scheitert, wenn das Feature danach vor einem Feature stünde, dessen Name in einer seiner Referenzen vorkommt ([`Name::features`](#namefeatures)), oder wenn ein Feature hinter `to` danach vor einem Feature stünde, auf das es verweist.

Die Prüfung ist rein kombinatorisch über die Namen in den Referenzen, ohne etwas auszuwerten.

**Ruft auf:** [Feature::references](#featurereferences), [Feature::name](#featurename), [Name::features](#namefeatures)

### Part::new\_feature\_name!

```
def new_feature_name!(Token kind) -> Name
```

**Eingabe:**

- `kind` ([Token](#token)): Art des Features, z. B. `Extrude`.

**Ausgabe:** [Name](#name): Der neue Name des Features, z. B. Extrude 4.

Zieht über `counters` die nächste Nummer für die Art und gibt [`Name::numbered`](#namenumbered) ohne owner mit dieser Nummer zurück. Nummern beginnen bei `FIRST_NUMBER` und werden nie wiederverwendet, auch nicht nach dem Löschen eines Features.

**Ruft auf:** [NameCounters::next!](#namecountersnext), [Name::numbered](#namenumbered)

### Part::preview

```
def preview(usize from) -> Result<State, FeatureFailure>
```

**Eingabe:**

- `from` (usize): Index des ersten Features, das neu berechnet wird.

**Ausgabe:** Result&lt;[State](#state), [FeatureFailure](#featurefailure)&gt;: Der letzte berechnete Zustand oder der Fehlschlag des ersten scheiternden Features.

Rechnet wie `regenerate!` neu (z. B. beim Ziehen an einem Punkt), ändert aber weder den Cache `states` noch eine Referenz; liest das Bauteil nur. Übernommen wird erst mit `regenerate!` beim Bestätigen.

Grenze, Trace und Bug-Behandlung wie bei `regenerate!`. Auch eine Vorschau verbraucht IDs, deshalb prüft sie danach ebenso `id_count` gegen `ID_REBUILD_THRESHOLD`. Eine verworfene Vorschau gibt ihren Speicher über die Arena automatisch frei.

**Ruft auf:** [Feature::regenerate](#featureregenerate), [Trace::record](#tracerecord), [Trace::span](#tracespan), [Bug::guard](#bugguard), [BugSink::write!](#bugsinkwrite), [TraceSink::write!](#tracesinkwrite), [Arena::id\_count](#arenaid_count), [Part::rebuild!](#partrebuild)

### Part::rebuild!

```
def rebuild!
```

**Eingabe:** keine

**Ausgabe:** nichts

Baut alle Zustände von vorn in eine neue World-Familie ([`World::new`](#worldnew)), auf demselben Weg wie beim Öffnen einer Datei, in einem eigenen Thread und mit dem Trace auf `Off`. Liest nur `features` und die Sketches, schreibt in keine lebende World; dank Determinismus entstehen dieselben Namen.

Im nächsten ruhigen Moment ersetzen die neuen Zustände `states`, wenn `revision` seit dem Start unverändert ist; sonst wird der Neubau verworfen und später wiederholt. Kosten: eine vollständige Regenerierung im Hintergrund (Sekunden), währenddessen doppelter Speicher für die Zustände.

**Ruft auf:** [World::new](#worldnew), [Feature::regenerate](#featureregenerate)

### Part::regenerate!

```
def regenerate!(usize from) -> Result<(), FeatureFailure>
```

**Eingabe:**

- `from` (usize): Index des ersten Features, das neu berechnet wird.

**Ausgabe:** Result&lt;(), [FeatureFailure](#featurefailure)&gt;: Nichts bei Erfolg, sonst der Fehlschlag des ersten Features, das scheiterte.

Berechnet `features[from]` bis vor die Rollback-Marke neu, ersetzt die Einträge in `states` und führt danach die Referenzen nach ([`Reference::refreshed`](#referencerefreshed) je Referenz mit ihrer [`Resolution`](#resolution)). Braucht exklusiven Zugriff auf das Bauteil, weil es Cache und Referenzen schreibt. Jedes Feature arbeitet auf einer [`Regeneration`](#regeneration), deren `state` ein Klon des Zustands davor ist.

Jedes Feature läuft in [`Trace::record`](#tracerecord) mit `trace_level`, darin in [`Trace::span`](#tracespan) und [`Bug::guard`](#bugguard). Ein Bug wird gefangen, zuerst über `sink` als Reproduktionsdatei geschrieben, dann als `FeatureError.Internal` gemeldet; die Zustände ab dem Feature werden geleert. Ist `trace_sink` gesetzt, bekommt er die Aufzeichnung bei Erfolg, Scheitern und Bug. Die Regenerierung hält beim ersten Fehlschlag an.

Nach dem Lauf prüft es `id_count` aller Arenas des letzten Zustands gegen `ID_REBUILD_THRESHOLD` und stößt bei Überschreitung `rebuild!` an. Kosten: eine Regenerierung jedes Features ab `from`, kein Feature wird als unberührt übersprungen.

**Ruft auf:** [Feature::regenerate](#featureregenerate), [Feature::references\_mut!](#featurereferences_mut), [Regeneration::finish!](#regenerationfinish), [Reference::refreshed](#referencerefreshed), [Trace::record](#tracerecord), [Trace::span](#tracespan), [Bug::guard](#bugguard), [BugSink::write!](#bugsinkwrite), [TraceSink::write!](#tracesinkwrite), [Arena::id\_count](#arenaid_count), [Part::rebuild!](#partrebuild)

### Part::remove!

```
def remove!(usize at)
```

**Eingabe:**

- `at` (usize): Position des zu löschenden Features.

**Ausgabe:** nichts

Löscht das Feature aus der Liste. Referenzen späterer Features auf seine Objekte werden beim nächsten Regenerieren zu Fehlschlägen, die der Anwender reparieren muss; der Name des Features wird nicht wiederverwendet.

**Ruft auf:** nichts, was die Architektur nennt

### Part::suppress!

```
def suppress!(usize at, bool suppressed)
```

**Eingabe:**

- `at` (usize): Position des Features.
- `suppressed` (bool): Wahr: unterdrücken, falsch: wieder aktivieren.

**Ausgabe:** nichts

Setzt, ob das Feature unterdrückt ist. Ein unterdrücktes Feature wirkt beim Regenerieren und für die Referenzen dahinter wie ein Feature, das nichts erzeugt.

**Ruft auf:** nichts, was die Architektur nennt

## Reference

*class* `Reference` · Quelle: naming.md

Verweis eines Features auf ein Objekt im Zustand vor ihm, z. B. die Edge eines Fillets oder das Face, auf dem ein Sketch liegt. Gespeichert wird die Art und der Name, den das Objekt beim Anlegen bzw. beim letzten Nachführen hatte, nie eine ID. Invariante: `name` enthält keinen Schlüssel mit `ambiguous` (hergestellt von `new`). Angelegt von der Anwendung, wenn der Anwender ein Objekt auswählt, und dem Feature als Parameter übergeben; nachgeführt nur über `refreshed` nach einer erfolgreichen Regenerierung.

**Größe:** 16 B (EntityKind 1 B, gepolstert auf 8 B, + Name 8 B)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `kind` | [EntityKind](#entitykind) | 1 B (gepolstert auf 8 B) | Art des referenzierten Objekts, damit nur Objekte dieser Art Kandidaten sind. |
| `name` | [Name](#name) | 8 B | Name des Objekts beim Anlegen, danach beim letzten Nachführen; enthält die Belege für den Abgleich. |

**Methoden:** [new](#referencenew) · [refreshed](#referencerefreshed) · [resolve](#referenceresolve)

### Reference::new

```
def new(State state, Name name) -> Result<Reference, ReferenceError>
```

**Eingabe:**

- `state` ([State](#state)): Zustand, in dem das Objekt ausgewählt wurde.
- `name` ([Name](#name)): Name des ausgewählten Objekts.

**Ausgabe:** Result&lt;[Reference](#reference), [ReferenceError](#referenceerror)&gt;: Die Referenz oder `Lost` bzw. `Ambiguous`.

Legt eine Referenz auf das Objekt an, das in `state` den Namen `name` trägt. Scheitert mit `Lost`, wenn es keines gibt, und mit `Ambiguous`, wenn `name` irgendwo einen Schlüssel mit `ambiguous` enthält ([`Name::ambiguous?`](#nameambiguous)): Dann lässt sich das Objekt nicht verlässlich wiederfinden.

**Ruft auf:** [State::candidates](#statecandidates), [State::name\_of](#statename_of), [Name::==](#name_2), [Name::ambiguous?](#nameambiguous)

### Reference::refreshed

```
def refreshed(State state, Resolution resolution) -> Reference?
```

**Eingabe:**

- `state` ([State](#state)): Zustand, in dem aufgelöst wurde.
- `resolution` ([Resolution](#resolution)): Ergebnis des Auflösens dieser Referenz.

**Ausgabe:** [Reference](#reference)?: Die nachgeführte Referenz oder leer, wenn nichts nachzuführen ist.

Gibt eine Referenz mit dem aktuellen Namen `state.name_of(hit)` zurück, wenn `resolution` genau einen Treffer mit `Same` hat, dessen Name dieselben Glieder (Feature und Art) hat wie `name`, und der Name nicht derselbe Knoten ist. Sonst leer, insbesondere bei `Inside`, `Contains` und `Overlaps`.

So vergleicht jede Regenerierung mit der vorigen, und die Belege für den Abgleich entfernen sich nicht schrittweise vom Modell. Nur [`Part::regenerate!`](#partregenerate) führt nach, die Vorschau nie.

**Ruft auf:** [State::name\_of](#statename_of), [Name::links](#namelinks)

### Reference::resolve

```
def resolve(State state, Need need) -> Result<Resolution, ReferenceError>
```

**Eingabe:**

- `state` ([State](#state)): Zustand, gegen den aufgelöst wird (Eingang des Features).
- `need` ([Need](#need)): Ob genau ein Objekt oder mindestens eines gebraucht wird.

**Ausgabe:** Result&lt;[Resolution](#resolution), [ReferenceError](#referenceerror)&gt;: Die Treffer mit ihren Relationen, nach der Ordnung ihrer Namen sortiert, oder der Fehler.

Holt alle Kandidaten derselben Wurzel ([`State::candidates`](#statecandidates)) und vergleicht für jeden den Namen der Referenz mit seinem Namen ([`Name::relate`](#namerelate), mit `state` als [`Locator`](#locator)). `Disjoint` fällt weg, `Unclear` wird gesammelt, alles andere ist ein Treffer. Gibt es einen Treffer mit `Same`, bleiben nur diese, weil gleichnamige Neulinge dann keine Stücke des referenzierten sind.

Scheitern: `Unclear` mit den Namen aller Treffer und unklaren Kandidaten, sobald einer unklar ist; `Lost` ohne Treffer; `NotSingle` bei `Need.One` mit mehreren Treffern verschiedener Geometrie ([`State::same_geometry?`](#statesame_geometry)). Sonst werden die Treffer nach der Ordnung ihrer Namen sortiert, damit ein Feature sie unabhängig von IDs immer gleich bekommt.

Kosten: O(1) Nachschlagen pro Wurzel, dann `relate` für jedes Objekt derselben Wurzel.

**Ruft auf:** [State::candidates](#statecandidates), [State::name\_of](#statename_of), [Name::relate](#namerelate), [State::same\_geometry?](#statesame_geometry), [Name::cmp](#namecmp)

## ReferenceError

*enum* `ReferenceError` · Quelle: naming.md

Arten, auf die das Anlegen oder Auflösen einer Referenz scheitert. Fehler am Feature, nicht Bugs: Das Feature schlägt fehl, die übrigen Referenzen bleiben, und der Anwender wählt die betroffene neu. Kandidaten werden als Namen geliefert, damit die Anwendung sie anzeigen kann.

**Größe:** 32 B (größte Variante Array 24 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Ambiguous` | – | 0 B | Nur bei [`Reference::new`](#referencenew): Das Objekt lässt sich nicht verlässlich wiederfinden, weil sein Name einen Schlüssel mit `ambiguous` trägt. |
| `WrongKind` | – | 0 B | Die Referenz hat eine andere Art, als das Feature an dieser Stelle braucht. |
| `Lost` | – | 0 B | Kein Objekt entspricht der Referenz, bei [`Reference::new`](#referencenew) gibt es kein Objekt dieses Namens. |
| `Unclear` | [Name](#name) candidates[] | 24 B + 8 B pro Element (Heap) | Mindestens ein Objekt lässt sich nicht verlässlich zuordnen; `candidates` sind alle Treffer und alle unklaren. |
| `NotSingle` | [Name](#name) hits[] | 24 B + 8 B pro Element (Heap) | `Need.One`, aber die Treffer haben verschiedene Geometrie. |

## Regeneration

*class* `Regeneration` · Quelle: naming.md

Kontext, in dem ein einzelnes Feature regeneriert: der unveränderte Eingangszustand, der Zustand, den das Feature aufbaut, und die Ergebnisse des Auflösens seiner Referenzen für das Nachführen. Invarianten: `input` wird nie verändert; `state` beginnt als Klon von `input` (O(1) dank Arena); `resolutions` hat die Reihenfolge von [`Feature::references`](#featurereferences). Angelegt von [`Part::regenerate!`](#partregenerate) bzw. [`Part::preview`](#partpreview) für jedes Feature.

**Größe:** 712 B + 56 B pro Element von `resolutions` (Heap) + Heap der beiden Zustände

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `part` | &[Part](#part) | 8 B | Geborgter Zugriff auf das Bauteil, z. B. für die Features und ihre Referenzen. |
| `feature` | [Name](#name) | 8 B | Name des Features, das gerade regeneriert wird, Erzeuger aller neuen Namen. |
| `input` | [State](#state) | 336 B | Zustand vor dem Feature, gegen den Referenzen aufgelöst werden; wird nicht verändert. |
| `state` | [State](#state) | 336 B | Zustand, den das Feature aufbaut, anfangs ein Klon von `input`. |
| `resolutions` | [Resolution](#resolution)?[] | 24 B + 56 B pro Element (Heap, `Resolution?` so groß wie [`Resolution`](#resolution)); Länge = Anzahl der Referenzen des Features | Ergebnis je Referenz des Features, für das Nachführen nach einer erfolgreichen Regenerierung. |

**Methoden:** [created](#regenerationcreated) · [finish!](#regenerationfinish) · [resolve!](#regenerationresolve)

### Regeneration::created

```
def created(Token role, Name sources[]) -> Name
```

**Eingabe:**

- `role` ([Token](#token)): Rolle des neuen Objekts, z. B. [`Side`](#side).
- `sources` ([Name](#name)[]): Namen der Quellen, z. B. die Sketch-Entity einer Seitenfläche.

**Ausgabe:** [Name](#name): Name eines Objekts, das dieses Feature in der Rolle `role` aus `sources` erzeugt.

Kurzform für [`Name::created`](#namecreated) mit `feature` als Erzeuger, damit jedes Feature seine neuen Faces und Bodies einheitlich benennt.

**Ruft auf:** [Name::created](#namecreated)

### Regeneration::finish!

```
def finish!
```

**Eingabe:** keine

**Ausgabe:** nichts

Ruft [`Namer::finish!`](#namerfinish) auf, nachdem das Feature fertig ist: benennt neue Edges und Vertices, unterscheidet gleichnamige Objekte, trägt den Index nach und prüft die Eindeutigkeit. Kein `Result`: Ein Verstoß gegen die Eindeutigkeit ist ein Bug.

**Ruft auf:** [Namer::finish!](#namerfinish)

### Regeneration::resolve!

```
def resolve!(usize index, Need need) -> Result<Resolution, ReferenceError>
```

**Eingabe:**

- `index` (usize): Nummer der Referenz in [`Feature::references`](#featurereferences).
- `need` ([Need](#need)): Ob genau ein Objekt oder mindestens eines gebraucht wird.

**Ausgabe:** Result&lt;[Resolution](#resolution), [ReferenceError](#referenceerror)&gt;: Die Treffer der Referenz in `input` oder der Fehler beim Auflösen.

Löst die Referenz Nummer `index` des Features gegen `input` auf ([`Reference::resolve`](#referenceresolve)) und merkt sich das Ergebnis in `resolutions[index]`; braucht dafür exklusiven Zugriff auf `self`. Vorbedingung: `index` ist kleiner als die Zahl der Referenzen.

**Ruft auf:** [Feature::references](#featurereferences), [Reference::resolve](#referenceresolve)

## ReorderError

*enum* `ReorderError` · Quelle: naming.md

Fehler beim Verschieben eines Features mit [`Part::move!`](#partmove).

**Größe:** 16 B (Name 8 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `DependsOn` | [Name](#name) feature | 8 B | Das verschobene Feature verweist auf `feature`, das danach hinter ihm stünde, bzw. umgekehrt. |

## Resolution

*class* `Resolution` · Quelle: naming.md

Ergebnis des Auflösens einer Referenz: die Treffer im Zustand mit ihrer Relation zum referenzierten Objekt. Invarianten: `hits` und `relations` sind gleich lang und nach der Ordnung der Namen der Treffer sortiert, `hits` ist nicht leer; hergestellt von [`Reference::resolve`](#referenceresolve).

**Größe:** 56 B (2 Arrays zu 24 B + bool, gepolstert) + 12 B pro Treffer und 1 B pro Relation (Heap); Länge unbegrenzt, meist 1 bis 2

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `hits` | [Located](#located)[] | 24 B + 12 B pro Element (Heap); Länge unbegrenzt | Die getroffenen Objekte, nach der Ordnung ihrer Namen. |
| `relations` | [Relation](#relation)[] | 24 B + 1 B pro Element (Heap); so lang wie `hits` | Relation je Treffer, z. B. `Inside` für die Stücke eines geteilten Face. |
| `matched` | bool | 1 B (gepolstert auf 8 B) | Mindestens ein Glied wurde über den Abgleich zugeordnet statt über gleiche Schlüssel; die Anwendung kann das anzeigen. |

## SketchEntry

*class* `SketchEntry` · Quelle: naming.md

Ein gelöster Sketch im Zustand: Name des Sketch-Features, der gelöste Sketch und seine Regions mit Namen. Angelegt vom Sketch-Feature in Schritt 5 seines Ablaufs; danach unveränderlich. Invariante: `regions` sind die Regions des gelösten `sketch`.

**Größe:** 32 B + Größe von [`Sketch`](#sketch_1) inline (wie [`Sketch`](#sketch_1)) + Heap der Regions

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name des Sketch-Features, z. B. Sketch 1, über den Referenzen den Sketch finden. |
| `sketch` | [Sketch](#sketch_1) | wie [`Sketch`](#sketch_1) | Der gelöste Sketch mit seinem Frame, der das Koordinatensystem der Lage bestimmt. |
| `regions` | [Region](#region)[] | 24 B + Größe von [`Region`](#region) pro Element (Heap); Länge unbegrenzt | Die beim Lösen berechneten und benannten Regions, gegen die Referenzen auf Regions aufgelöst werden. |

## SketchFeature

*class* `SketchFeature` · Quelle: features.md

Das Feature, das einen [`Sketch`](#sketch_1) in eine Ebene legt, ihn beim Regenerieren löst und ihn mit seinen Regions als [`SketchEntry`](#sketchentry) in den Zustand stellt; die World ändert es nicht. Es ist reine Beschreibung: `sketch` hält Punkte, Entities und Constraints in Koordinaten des Sketches, wie die Anwendung sie bearbeitet hat, und wird beim Regenerieren nicht verändert; den Startwert für das nächste Lösen hält die Anwendung aktuell. Invarianten: `name` wird beim Anlegen über [`Part::new_feature_name!`](#partnew_feature_name) vergeben und ist zugleich `Sketch.name`; bei `OnFace` bezeichnet die Referenz ein ebenes Face. Die Methoden `name`, `suppressed?` und `references_mut!` kommen aus dem Trait [`Feature`](#feature).

**Größe:** 48 B + Größe von [`Sketch`](#sketch_1) inline (wie [`Sketch`](#sketch_1)); auf dem Heap nur, was der Sketch selbst belegt

**Implementiert:** [Feature](#feature)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name des Features, z. B. Sketch 1, zugleich der Name des Sketches und Wurzel der Namen seiner Objekte. |
| `suppressed` | bool | 1 B | Unterdrückt wirkt das Feature beim Regenerieren wie eines, das nichts tut. |
| `placement` | [SketchPlacement](#sketchplacement) | 24 B | Legt fest, in welcher Ebene der Sketch liegt: eine Grundebene oder ein ebenes Face. |
| `flip` | bool | 1 B | Kehrt die Normale um, sodass der Sketch von der anderen Seite auf seine Ebene schaut. |
| `sketch` | [Sketch](#sketch_1) | wie [`Sketch`](#sketch_1) | Punkte, Entities und Constraints in Koordinaten des Sketches; `frame` wird erst beim Regenerieren aus der Ebene bestimmt. |

**Methoden:** [references](#sketchfeaturereferences) · [regenerate](#sketchfeatureregenerate)

### SketchFeature::references

```
def references -> &Reference[]
```

**Eingabe:** keine

**Ausgabe:** &[Reference](#reference)[]: Die Referenzen des Features in fester Reihenfolge: bei `OnFace` das Face, sonst keine.

Liefert die Referenzen des Features für das Umsortieren, das Nachführen und die Indizes in `FeatureError.Reference(index, …)`. Bei `SketchPlacement.OnFace` ist das genau die Referenz auf das Face, bei `Base` die leere Liste, weil die Grundebenen Werte sind und weder Referenz noch Namen brauchen.

**Ruft auf:** nichts, was die Architektur nennt

### SketchFeature::regenerate

```
def regenerate(mut Regeneration ctx) -> Result<(), FeatureError>
```

**Eingabe:**

- `ctx` (mut [Regeneration](#regeneration)): Kontext der Regenerierung mit Eingangszustand, Arbeitszustand und den Auflösungen der Referenzen.

**Ausgabe:** Result&lt;(), [FeatureError](#featureerror)&gt;: Erfolg, wenn der gelöste Sketch mit seinen Regions im Zustand steht; sonst der Fehler des Features.

Bestimmt die Ebene: bei `OnFace` wird die Referenz mit `Need.One` aufgelöst (Stücke eines geteilten Face mit derselben Surface gelten als dieselbe Ebene); ist die Surface keine Plane, scheitert es mit `Parameter(NotPlanarFace)`. Daraus der Frame: n ist die Normale aus der Tabelle von [`BasePlane`](#baseplane) bzw. [`FaceRef::normal`](#facerefnormal) aus dem Material heraus, mit `flip` umgekehrt; Ursprung ist die Projektion des Weltursprungs (q · n) · n, die x-Achse bei n parallel zu Z die Projektion von X, sonst Z × n; parallel heißt |Z × n| · L höchstens die lineare Auflösung, mit L der Diagonale der Box des Face (bei Grundebenen exakt). Der Frame ist `Frame::new(Ursprung, n, x)`, rechtshändig, und hängt nur von der Ebene ab, nicht von der Lage des Face oder der Parametrisierung seiner Surface.

Mit diesem Frame wird der Sketch über [`Sketch::solve`](#sketchsolve) vom gespeicherten Zustand aus gelöst (Scheitern: `FeatureError.Sketch` mit `NotConverged` oder `Overconstrained`), dann werden mit [`Sketch::regions`](#sketchregions) die Regions berechnet (Scheitern: `FeatureError.Sketch` mit dem Fehler). Der [`SketchEntry`](#sketchentry) mit Name, gelöstem Sketch und Regions kommt in `ctx.state.sketches`; zum Schluss [`Regeneration::finish!`](#regenerationfinish), das in der World nichts Neues findet, weil der Sketch seine Namen selbst vergibt. Das Feature selbst wird nicht verändert.

Kosten: das Lösen des Sketches, dazu die Box des Face für die Schwelle der x-Achse, O(Lanes des Face).

**Ruft auf:** [Regeneration::resolve!](#regenerationresolve), [World::face](#worldface), [FaceRef::normal](#facerefnormal), [FaceRef::box](#facerefbox), [Vec3::dot](#vec3dot), [Vec3::cross](#vec3cross), [Vec3::length](#vec3length), [Frame::new](#framenew), [Sketch::solve](#sketchsolve), [Sketch::regions](#sketchregions), [Regeneration::finish!](#regenerationfinish)

## SketchPlacement

*enum* `SketchPlacement` · Quelle: features.md

Wo ein [`SketchFeature`](#sketchfeature) seinen Sketch hinlegt: auf eine der drei Grundebenen durch den Weltursprung oder auf ein ebenes Face des Modells. Ebenen aus Referenzen (versetzt, durch drei Punkte) wären weitere Varianten. Invariante: Die Referenz von `OnFace` bezeichnet beim Regenerieren ein Face mit einer Plane, sonst scheitert das Feature mit `Parameter(NotPlanarFace)`.

**Größe:** 24 B (größte Variante `OnFace` mit 16 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Base` | [BasePlane](#baseplane) plane | 1 B | Eine der drei Grundebenen, ein Wert ohne Referenz und ohne Namen. |
| `OnFace` | [Reference](#reference) face | 16 B | Ein ebenes Face, mit `Need.One` aufgelöst; Stücke mit derselben Surface gelten als dieselbe Ebene. |

## State

*class* `State` · Quelle: naming.md

Der Zustand nach einem Feature: eine World mit allen Bodies in einer Familie von IDs, die geordnete Liste ihrer Bodies, der Index der Namen und alle bisher gelösten Sketches. Invarianten: Keine zwei Faces, Edges, Vertices oder Bodies tragen denselben Namen, über alle Bodies hinweg (hergestellt und geprüft von [`Namer::finish!`](#namerfinish)); `index` enthält genau die Wurzeln aller Faces, Edges und Vertices der World; `bodies` ist nach der Ordnung der Namen geordnet, Nachfolger treten an die Stelle ihres Bodys. Ein Zustand ist ein unveränderlicher Wert, sobald das Feature fertig ist, und lässt sich in O(1) klonen.

**Größe:** 336 B + Heap der World, 4 B pro Body, Heap des Index (≈ 56 B pro Eintrag) und Größe von [`SketchEntry`](#sketchentry) pro Sketch

**Implementiert:** [Locator](#locator)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | [World](#world_2) | 280 B (7 Arenas zu je 40 B) + Heap der Arenas | Alle Bodies des Zustands mit ihrer Topologie. |
| `bodies` | [BodyId](#bodyid)[] | 24 B + 4 B pro Element (Heap); Länge unbegrenzt, typisch wenige | Die Bodies der World, nach der Ordnung ihrer Namen geordnet. |
| `index` | [NameIndex](#nameindex) | 8 B (wie [`NameIndex`](#nameindex)) + Heap ≈ 56 B pro Eintrag | Bildet jede Wurzel auf die Faces, Edges und Vertices ab, die sie tragen, für das Auflösen in O(1). |
| `sketches` | [SketchEntry](#sketchentry)[] | 24 B + Größe von [`SketchEntry`](#sketchentry) pro Element (Heap); Länge unbegrenzt | Alle bisher gelösten Sketches in der Reihenfolge ihrer Features. |

**Methoden:** [box](#statebox) · [candidates](#statecandidates) · [frame\_of](#stateframe_of) · [name\_of](#statename_of) · [same\_geometry?](#statesame_geometry) · [sketch](#statesketch)

### State::box

```
def box(Name name, Name base) -> Box3?
```

**Eingabe:**

- `name` ([Name](#name)): Genauer Name des Objekts.
- `base` ([Name](#name)): Name, dessen Koordinatensystem der Lage gilt.

**Ausgabe:** [Box3](#box3)?: Bounding Box des Objekts oder leer, wenn es kein lebendes Objekt mit genau diesem Namen gibt.

Implementiert [`Locator::box`](#locatorbox) für den Abgleich: sucht das lebende Objekt mit genau dem Namen `name` und gibt seine Bounding Box im Koordinatensystem der Lage von `base` (`frame_of`) zurück.

Die Box kommt aus der Auswertung ([`FaceRef::box`](#facerefbox), [`EdgeRef::box`](#edgerefbox), [`VertexRef::box`](#vertexrefbox), [`BodyRef::box`](#bodyrefbox)); sie muss nicht eng, aber bitgenau reproduzierbar sein.

**Ruft auf:** [State::candidates](#statecandidates), [State::name\_of](#statename_of), [Name::==](#name_2), [State::frame\_of](#stateframe_of), [FaceRef::box](#facerefbox), [EdgeRef::box](#edgerefbox), [VertexRef::box](#vertexrefbox), [BodyRef::box](#bodyrefbox)

### State::candidates

```
def candidates(Name name, EntityKind kind) -> Located[]
```

**Eingabe:**

- `name` ([Name](#name)): Name, dessen Wurzeln gesucht werden.
- `kind` ([EntityKind](#entitykind)): Art der gesuchten Objekte.

**Ausgabe:** [Located](#located)[]: Alle Objekte der Art `kind`, die eine Wurzel mit `name` teilen.

Faces, Edges und Vertices kommen aus dem Index ([`NameIndex::candidates`](#nameindexcandidates)), ein Nachschlagen pro Wurzel. Bodies, Sketches, Sketch-Entities und Regions werden durchlaufen: die wenigen Bodies bzw. der Sketch, dessen Name in `name` vorkommt.

Die Reihenfolge der Kandidaten hängt von IDs ab und ist nicht festgelegt; erst [`Reference::resolve`](#referenceresolve) ordnet die Treffer.

**Ruft auf:** [NameIndex::candidates](#nameindexcandidates), [State::sketch](#statesketch)

### State::frame\_of

```
def frame_of(Name base) -> Transform
```

**Eingabe:**

- `base` ([Name](#name)): Name, aus dem die Objekte der Gruppe hervorgehen.

**Ausgabe:** [Transform](#transform): Koordinatensystem der Lage.

Gibt das Koordinatensystem der Lage zurück: den Frame des Sketches mit dem kleinsten Namen unter allen Sketches, die in `base` vorkommen ([`Name::smallest_sketch`](#namesmallest_sketch)), sonst das Weltkoordinatensystem (z. B. bei importierten Faces). So dreht sich eine Gruppe mit der Ebene ihres Sketches.

**Ruft auf:** [Name::smallest\_sketch](#namesmallest_sketch), [State::sketch](#statesketch)

### State::name\_of

```
def name_of(Located object) -> Name
```

**Eingabe:**

- `object` ([Located](#located)): Ein Objekt dieses Zustands.

**Ausgabe:** [Name](#name): Name des Objekts.

Gibt den Namen des Objekts zurück: bei Bodies, Faces, Edges und Vertices den an der Topologie, bei Sketches, Entities und Regions den aus `sketches`. Vorbedingung: Das Objekt lebt in diesem Zustand.

**Ruft auf:** nichts, was die Architektur nennt

### State::same\_geometry?

```
def same_geometry?(Located objects[]) -> bool
```

**Eingabe:**

- `objects` ([Located](#located)[]): Objekte derselben Art.

**Ausgabe:** bool: Wahr, wenn alle dieselbe Geometrie haben.

Wahr, wenn alle Objekte dieselbe Surface (Faces), Curve (Edges) bzw. denselben Point (Vertices) haben: dasselbe geteilte Objekt oder bitgleiche analytische Daten. Rein kombinatorisch, ohne Toleranz. Gebraucht für `Need.One`, damit Stücke eines geteilten Face als ein Treffer gelten.

**Ruft auf:** nichts, was die Architektur nennt

### State::sketch

```
def sketch(Name name) -> &SketchEntry?
```

**Eingabe:**

- `name` ([Name](#name)): Name eines Sketch-Features.

**Ausgabe:** &[SketchEntry](#sketchentry)?: Der gelöste Sketch mit diesem Namen, leer, wenn es keinen gibt.

Sucht in `sketches` den Eintrag mit dem Namen `name` und gibt eine Reference darauf zurück.

**Ruft auf:** [Name::==](#name_2)

# Austausch

Lesen der Dateien anderer Systeme als Beschreibung des Randes, gebaut von [`World::import_solids!`](#worldimport_solids). Bisher STEP.

[read\_step](#read_step) · [StepError](#steperror)

## read\_step

*function* `read_step` · Modul `Exchange` · Quelle: austausch.md

```
def read_step(u8 text[], World world) -> Result<BodyId[], StepError>
```

**Eingabe:**

- `text` (u8[]): Der Inhalt einer STEP-Datei (Part 21).
- `world` ([World](#world_2)): Die World, in die die Solids gebaut werden.

**Ausgabe:** Result&lt;[BodyId](#bodyid)[], [StepError](#steperror)&gt;: Die Solids in der Reihenfolge der Datei, oder das Scheitern; die World kann dann Objekte enthalten, die vor dem Scheitern angelegt wurden.

Liest Struktur, Einheiten, Solids (`MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`), analytische Surfaces und Curves samt B-Spline-Kurven, rechnet in mm und rad um und baut die Solids über [`World::import_solids!`](#worldimport_solids). Kosten: linear in der Größe der Datei, dazu der Import.

**Ruft auf:** [World::import\_solids!](#worldimport_solids)

## StepError

*enum* `StepError` · Modul `Exchange` · Quelle: austausch.md

Warum [`read_step`](#read_step) eine Datei nicht lesen kann.

**Größe:** Größe von [`ImportError`](#importerror) + 8 B Tag

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Syntax` | SyntaxError | 16 B + Text | Die Datei folgt nicht der Syntax von Part 21. |
| `Missing` | u64 | 8 B | Ein Verweis auf eine Instanz, die es nicht gibt. |
| `Malformed` | u64 number, String expected | 24 B | Eine Instanz hat nicht die Entity oder die Parameter, die ihr Platz braucht. |
| `Unsupported` | u64 number, String entity | 32 B + Text (Heap) | Eine Entity, die der Leser nicht kennt, z. B. eine B-Spline-Fläche. |
| `Units` | String expected | 16 B | Die Einheiten sind keine bekannte Länge und kein bekannter Winkel. |
| `NoSolid` | – | 0 B | Die Datei enthält kein Solid. |
| `Nurbs` | u64 number, [NurbsError](#nurbserror) error | 8 B + Größe von [`NurbsError`](#nurbserror) | Eine B-Spline-Kurve verletzt die Regeln des Kernels für Knoten und Gewichte. |
| `Import` | [ImportError](#importerror) | Größe von [`ImportError`](#importerror) | Der Import der Solids scheitert. |

# Operationen

Erzeugen und Verändern von Bodies in der World (`!`-Methoden der World), dazu das Modul `Imprint` mit Bausteinen, die mehrere Operationen teilen.

[BlendCell](#blendcell) · [BlendChainSpec](#blendchainspec) · [BlendError](#blenderror) · [BlendOptions](#blendoptions) · [BlendResult](#blendresult) · [BooleanError](#booleanerror) · [BooleanResult](#booleanresult) · [BoolEvent](#boolevent) · [BoolOp](#boolop) · [BoundaryEdge](#boundaryedge) · [BoundaryFace](#boundaryface) · [BoundarySolid](#boundarysolid) · [BoundarySpec](#boundaryspec) · [CandidatePair](#candidatepair) · [Carrier](#carrier) · [CoincidentFaces](#coincidentfaces) · [CoincidentSection](#coincidentsection) · [CornerOn](#corneron) · [CornerStyle](#cornerstyle) · [CutPiece](#cutpiece) · [EdgePieces](#edgepieces) · [EdgeSplit](#edgesplit) · [ExtendTarget](#extendtarget) · [FaceSpec](#facespec) · [GroupError](#grouperror) · [GroupMember](#groupmember) · [ImportCell](#importcell) · [ImportError](#importerror) · [ImprintEdge](#imprintedge) · [ImprintTarget](#imprinttarget) · [IntersectionTable](#intersectiontable) · [MixedOrder](#mixedorder) · [OperationError](#operationerror) · [OperationKind](#operationkind) · [OverflowPolicy](#overflowpolicy) · [PieceEnds](#pieceends) · [PointGroup](#pointgroup) · [PointGroups](#pointgroups) · [ProfileError](#profileerror) · [ProfileLoop](#profileloop) · [ProfileSegment](#profilesegment) · [SectionPartner](#sectionpartner) · [Setback](#setback) · [SewCarrier](#sewcarrier) · [SewCut](#sewcut) · [SewOther](#sewother) · [SewPartner](#sewpartner) · [SewPoint](#sewpoint) · [SewTable](#sewtable) · [Sheet](#sheet) · [SheetCorner](#sheetcorner) · [SheetCurve](#sheetcurve) · [SheetCurveKind](#sheetcurvekind) · [SheetLoop](#sheetloop) · [SheetPiece](#sheetpiece) · [SheetUse](#sheetuse) · [SweepCell](#sweepcell) · [SweepEnd](#sweepend) · [SweepError](#sweeperror) · [World](#world)

## BlendCell

*enum* `BlendCell` · Modul `Blend` · Quelle: blend.md

Woraus ein neues Face des Blends stammt: aus der Blend-Fläche einer Edge oder aus der Eckfläche an einem Vertex. Dient dem Callback `name` von [`World::blend!`](#worldblend) als Schlüssel für die Namen und den Fehlern als Stelle. Invariante: Die IDs sind Objekte des Bodys vor der Operation (auch in der zweiten Runde, über die Abbildung der Runden), damit das Feature die Namen im Eingangszustand nachschlagen kann; Phase B stellt das her, wenn sie die [`SheetPiece`](#sheetpiece) anlegt. Liegt im Modul Blend der Operationen.

**Größe:** 8 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Blend` | [EdgeId](#edgeid) edge | 4 B | Blend-Fläche einer Edge, auch jedes Stück davon nach Trägerwechsel, Überlauf oder Teilung durch ein Loch; Name `Blend [Edge]`. |
| `Corner` | [VertexId](#vertexid) vertex | 4 B | Eckfläche an einem Vertex; Name `Corner [Vertex]`. |

## BlendChainSpec

*class* `BlendChainSpec` · Modul `Blend` · Quelle: blend.md

Eingabe von [`World::blend!`](#worldblend) für eine Kette: welche Edges verrundet bzw. gefast werden, mit welchem Querschnitt und ob unverrundbare Edges still übergangen werden. Der Aufrufer (das Feature) stellt her, dass die Edges zum Body gehören; ob sie eine zusammenhängende, tangential fortgesetzte Kette bilden, prüft und ergänzt Phase A, die übergebene Ketten, die sich an einem Vertex ineinander fortsetzen, vereinigt. Liegt im Modul Blend der Operationen.

**Größe:** 40 B + 4 B pro Edge (Heap) + Heap des geteilten [`BlendSection`](#blendsection); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `edges` | [EdgeId](#edgeid)[] | 24 B + 4 B pro Element (Heap); Länge unbegrenzt | Die Edges der Kette, offen oder geschlossen, die mit `propagate` um tangential anschließende Edges ergänzt werden. |
| `section` | Shared&lt;[BlendSection](#blendsection)&gt; | 8 B + Heap: 16 B + Größe von [`BlendSection`](#blendsection) je geteiltem Objekt | Der Querschnitt mit Verläufen über die ganze Kette, Stützstellen als Anteil der Länge der Kette, den die Operation mit [`BlendSection::restricted`](#blendsectionrestricted) auf die Edges aufteilt. |
| `skip_unblendable` | bool | 1 B | Edges, die Phase A mit `LaminarEdge`, `SlitEdge` oder `SmoothEdge` ablehnt, still aus der Kette entfernen statt zu scheitern (Vorgabe: nein), z. B. für alle Edges eines gewählten Face. |

## BlendError

*enum* `BlendError` · Modul `Blend` · Quelle: blend.md

Die Arten, auf die [`World::blend!`](#worldblend) scheitert, nach Phasen geordnet, jede mit Ursache und Stelle. Alle außer `Unnamed` sind Scheitern, die vom Modell abhängen, keine Bugs; das Feature übersetzt die IDs in Namen und markiert die Stelle. `BlendSurfaceError.NoSection` des Konstruktors der [`BlendSurface`](#blendsurface) wird zu `TooBig`, jenseits des Kettenendes zu `CannotExtend`. Liegt im Modul Blend der Operationen.

**Größe:** 64 B (größte Variante `IntersectionFailed` mit 56 B + Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `LaminarEdge` | [EdgeId](#edgeid) edge | 4 B | Phase A: Die Edge hat nur eine Lane, sie liegt am Rand eines Sheets. |
| `SlitEdge` | [EdgeId](#edgeid) edge | 4 B | Phase A: Beide Lanes gehören zum selben Face, es gibt keine zwei Träger. |
| `SmoothEdge` | [EdgeId](#edgeid) edge | 4 B | Phase A: Die Faces sind entlang der ganzen Edge tangential, es gibt nichts zu verrunden. |
| `CannotRunOut` | [EdgeId](#edgeid) edge, f64 t | 16 B | Phase A: Chamfer oder Conic an einer Stelle t, an der die Öffnung `Smooth` wird; die Fase hätte keine Tiefe bzw. der Kegelschnitt einen Pol. |
| `TooSmall` | [EdgeId](#edgeid) edge | 4 B | Phase A: Das Minimum eines Verlaufs liegt unter der Mindestgröße. |
| `ChainConflict` | [VertexId](#vertexid) vertex | 4 B | Phase A: Zwei Ketten setzen sich am Vertex tangential ineinander fort, mit verschiedenen Querschnitten. |
| `Consumed` | [EdgeId](#edgeid) edge | 4 B | Zweite Runde: Die Edge der Spezifikation ist in der ersten Runde vollständig verschwunden. |
| `TooBig` | [EdgeId](#edgeid) edge, f64 t | 16 B | Phase B: Bei t gibt es keinen Querschnitt, oder eine Kontaktkurve läuft rückwärts (Selbstschnitt des Sheets). |
| `Overflow` | [EdgeId](#edgeid) edge, [EdgeId](#edgeid) crossed | 8 B | Phase B: Überlauf über `crossed` ohne erlaubte Auflösung nach [`OverflowPolicy`](#overflowpolicy). |
| `CannotExtend` | [ExtendTarget](#extendtarget) what, [DomainLimit](#domainlimit) why | 12 B | Eine Fläche oder Kurve müsste über das Ende ihres Bereichs hinaus wachsen; `why` sagt, warum der Bereich dort endet. |
| `NoCap` | [VertexId](#vertexid) vertex | 4 B | Phase B: Die Kontaktkurve kreuzt innerhalb von `BLEND_EXTENSION_LIMIT` Streifenbreiten keinen Loop des Trägers, die Kappe stünde fast parallel zum Sheet. |
| `CornerFailed` | [VertexId](#vertexid) vertex | 4 B | Phase B: Ein Setback übersteigt die Länge seiner Edge, oder [`CornerPatch::new`](#cornerpatchnew) scheitert. |
| `IntersectionFailed` | [BlendCell](#blendcell) sheet, [SewPartner](#sewpartner) other, [IntersectionError](#intersectionerror) why | 56 B | C2: Ein Schnitt konvergiert nicht, oder eine Edge des Bodys liegt im Inneren eines Sheet-Stücks auf ihm. |
| `ToleranceExceeded` | [Vec3](#vec3) position, f64 needed | 32 B | C3: Eine Gruppe bräuchte eine Toleranz über `MAX_LOCAL_TOL`. |
| `BelowMinimumSize` | [VertexId](#vertexid) a, [VertexId](#vertexid) b | 8 B | C3: Zwei Vertices des Bodys fallen in eine Gruppe, der Body hat ein Detail unter der Mindestgröße. |
| `Unclosed` | [FaceId](#faceid) face | 4 B | C5: Für eine Lücke der kreuzenden Fläche gibt es keinen oder mehr als einen Weg, oder das Face wäre zugleich verloren und neu berandet. |
| `Breakthrough` | [FaceId](#faceid) face | 4 B | C5, C6: Der Blend bricht in einen Teil des Rands von `face` ein, der nicht am Streifen liegt. |
| `NotManifold` | [Vec3](#vec3) at[] | 24 B + 24 B pro Element (Heap); Länge unbegrenzt | C6: Nach der Auswahl hätten Edges eine oder drei Lanes; `at` nennt die Mitten dieser Edges, weil sie meist noch keinen Namen haben. |
| `Touching` | [FaceId](#faceid) face, [BlendCell](#blendcell) sheet | 12 B | C6: Ein bleibendes Sheet-Stück berührt ein bleibendes Face ohne gemeinsame Edge. |
| `Unnamed` | [BlendCell](#blendcell) cell | 8 B | C7: Der Callback `name` hat für ein Face keinen Namen geliefert. |

## BlendOptions

*class* `BlendOptions` · Modul `Blend` · Quelle: blend.md

Optionen von [`World::blend!`](#worldblend), die für alle Ketten eines Aufrufs gelten: Fortsetzung der Ketten, Behandlung von Ecken, Reihenfolge der Runden bei gemischter Konvexität, erlaubte Auflösungen eines Überlaufs, vorgegebene Setbacks und zu erhaltende Kanten. Keine eigenen Invarianten; der Aufrufer stellt die Werte, leere Felder bedeuten die dokumentierten Vorgaben. Liegt im Modul Blend der Operationen.

**Größe:** 56 B + 16 B pro Setback + 4 B pro Klippenkante (Heap); Längen unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `propagate` | bool | 1 B | Ketten entlang tangential anschließender Edges fortsetzen (Vorgabe: ja). |
| `corner` | [CornerStyle](#cornerstyle)? | 1 B | Behandlung einer Ecke, an der alle Edges verrundet werden; leer heißt `Smooth` bei Circular und Conic, `Mitre` bei Chamfer. |
| `order` | [MixedOrder](#mixedorder) | 1 B | Reihenfolge der Runden, wenn Ketten verschiedener Konvexität zusammentreffen (Vorgabe: `MinorityFirst`). |
| `overflow` | [OverflowPolicy](#overflowpolicy) | 2 B | Welche Auflösungen eines Überlaufs über scharfe Kanten erlaubt sind. |
| `setbacks` | [Setback](#setback)[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Vom Aufrufer vorgegebene Setbacks je Ecke und Edge; leer heißt, B5 berechnet sie. |
| `cliff_edges` | [EdgeId](#edgeid)[] | 24 B + 4 B pro Element (Heap); Länge unbegrenzt | Kanten, die bei einem Überlauf als Klippenkante erhalten bleiben müssen, unabhängig von der Vorgabe in `overflow`. |

## BlendResult

*class* `BlendResult` · Modul `Blend` · Quelle: blend.md

Ergebnis eines erfolgreichen [`World::blend!`](#worldblend): die neuen Faces. Invariante: Die Reihenfolge ist fest (Ketten, dann Edges, dann Stücke), damit das Ergebnis reproduzierbar ist; leer genau dann, wenn alle Edges mit `skip_unblendable` übergangen wurden und der Body unverändert ist. Hergestellt von [`World::blend!`](#worldblend) in C7. Liegt im Modul Blend der Operationen.

**Größe:** 24 B + 4 B pro Face (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `faces` | [FaceId](#faceid)[] | 24 B + 4 B pro Element (Heap); Länge unbegrenzt | Alle neuen Faces, Blend-Stücke und Eckflächen, in fester Reihenfolge. |

## BooleanError

*enum* `BooleanError` · Quelle: boolean.md

Scheitern von [`World::boolean!`](#worldboolean). Alle Varianten hängen vom Modell ab und sind keine Bugs; das Feature übersetzt die IDs in Namen. `ToleranceExceeded` und `BelowMinimumSize` entsprechen den gleichnamigen Varianten von [`GroupError`](#grouperror) aus Phase 4. Ein leeres Ergebnis ist kein Fehler.

**Größe:** 56 B (größte Variante `IntersectionFailed` 48 B, Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `OpenOperand` | [BodyId](#bodyid) body | 4 B | Ein Operand ist ein Solid mit offener Shell, z. B. nach Delete Face. |
| `ToleranceExceeded` | [Vec3](#vec3) position, f64 needed | 32 B | Eine Gruppe in Phase 4 bräuchte an `position` die Toleranz `needed` über `MAX_LOCAL_TOL`. |
| `BelowMinimumSize` | [VertexId](#vertexid) a, [VertexId](#vertexid) b | 8 B | Zwei Vertices desselben Operanden fallen in eine Gruppe; der Operand hat ein Detail unter der Mindestgröße. |
| `NotManifold` | [EdgeId](#edgeid) edges[] | 24 B + 4 B pro Edge (Heap) | Das Ergebnis hätte diese Edges mit mehr als zwei Lanes im selben Body. |
| `Touching` | [FaceId](#faceid) a, [FaceId](#faceid) b | 8 B | Zwei Faces desselben Bodys im Ergebnis berühren sich ohne gemeinsame Edge. |
| `IntersectionFailed` | [CandidatePair](#candidatepair) pair, [IntersectionError](#intersectionerror) why | 48 B | Ein Schnitt des Paars konvergiert nicht, zwei Surfaces liegen ohne Edges am Rand aufeinander oder berühren sich entlang einer unbekannten Kurve. |

## BooleanResult

*class* `BooleanResult` · Quelle: boolean.md

Das Ergebnis von [`World::boolean!`](#worldboolean): die Bodies, die übrig bleiben, und je Werkzeug, ob es Volumen mit den Bodies teilt, gegen die es verarbeitet wurde. `overlaps` sagt dem Feature, ob ein Werkzeug gewirkt hat, ohne dass es selbst eine geometrische Frage stellt (z. B. ein `Subtract`, das nichts entfernt, ist ein Fehler des Features). Invariante: `overlaps` hat denselben Index und dieselbe Länge wie `tools`; hergestellt von [`World::boolean!`](#worldboolean).

**Größe:** 48 B + Heap: 4 B pro Body und 1 B pro Werkzeug

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `bodies` | [BodyId](#bodyid)[] | 24 B + 4 B pro Element (Heap); Länge unbegrenzt, meist 1, leer, wenn alles weggeschnitten ist | Die Bodies, die nach dem Boolean übrig bleiben. |
| `overlaps` | bool[] | 24 B + 1 B pro Element (Heap); so viele wie Werkzeuge | Je Werkzeug, ob es mit den Bodies, gegen die es verarbeitet wurde, Volumen teilt (aus der Klassifikation in Phase 6). |

## BoolEvent

*class* `BoolEvent` · Quelle: boolean.md

Ein Punkt, an dem sich die Operanden eines Booleans treffen, mit seiner Lage auf beiden. Ereignisse entstehen in Phase 2 (Vertex–Vertex bis Edge–Face, auch die Enden aufliegender Abschnitte) und in Phase 3 (Enden von Ästen und Berührpunkte im Inneren beider Faces) und sind die ersten Mitglieder der Gruppen in Phase 4. Stücke von Schnittkurven und Abschnitte enden auf einem Ereignis-Index, nicht auf einer Koordinate. Invariante: `tol` ist mindestens die lineare Auflösung; hergestellt von [`World::boolean!`](#worldboolean).

**Größe:** 104 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `position` | [Vec3](#vec3) | 24 B | Die Lage des Punkts im Raum. |
| `tol` | f64 | 8 B | Die größte Toleranz der Träger, mindestens die lineare Auflösung, für das Gruppieren. |
| `on_target` | [Carrier](#carrier) | 32 B | Wo der Punkt auf dem Ziel liegt. |
| `on_tool` | [Carrier](#carrier) | 32 B | Wo der Punkt auf dem Werkzeug liegt. |
| `pair` | usize | 8 B | Index des Kandidatenpaars, das den Punkt geliefert hat, für Fehler und Trace. |

## BoolOp

*enum* `BoolOp` · Quelle: boolean.md

Die Art des Booleans, den [`World::boolean!`](#worldboolean) ausführt. Bestimmt in Phase 7, welche Face-Stücke von Ziel und Werkzeug nach ihrer Klassifikation (`Inside`, `Outside`, aufliegend gleich- oder gegenläufig) übrig bleiben und ob die Shell der Werkzeug-Stücke umgedreht wird.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Unite` | – | 0 B | Vereinigung: Ziel ∪ Werkzeuge, behalten werden die äußeren Stücke beider. |
| `Subtract` | – | 0 B | Differenz: Ziel ∖ Werkzeuge, behalten werden die äußeren Stücke des Ziels und die inneren des Werkzeugs, umgedreht. |
| `Intersect` | – | 0 B | Schnitt: Ziel ∩ Werkzeuge, behalten werden die inneren Stücke beider. |

## BoundaryEdge

*class* `BoundaryEdge` · Modul `Operations` · Quelle: austausch.md

Eine Edge in der Beschreibung des Randes, die [`World::import_solids!`](#worldimport_solids) baut: eine Curve und die Indizes ihrer Vertices. Invariante: Die Edge läuft auf der Curve mit steigendem Parameter von `start` nach `end`; `start` gleich `end` nur auf einer periodischen Curve (eine ganze Periode). Hergestellt vom Leser des Formats.

**Größe:** Größe von [`Curve`](#curve) + 16 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve) | Größe von [`Curve`](#curve) | Die Curve der Edge. |
| `start` | usize | 8 B | Index des Start-Vertex in `BoundarySpec.vertices`. |
| `end` | usize | 8 B | Index des End-Vertex. |

## BoundaryFace

*class* `BoundaryFace` · Modul `Operations` · Quelle: austausch.md

Ein Face in der Beschreibung des Randes: Surface, Seite und Loops aus orientierten Edges. Invariante: Jeder Loop ist geschlossen, keine Edge kommt in den Loops eines Face zweimal vor (sonst `Seam`). Hergestellt vom Leser des Formats.

**Größe:** Größe von [`Surface`](#surface) + 32 B + Heap: 24 B pro Loop, 16 B pro Edge eines Loops

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `surface` | [Surface](#surface) | Größe von [`Surface`](#surface) | Die Surface des Face. |
| `facing` | [Facing](#facing) | 1 B, auf 8 B gepolstert | Ob das Face mit der Normale der Surface nach außen zeigt. |
| `loops` | (usize, [Direction](#direction))[][] | 24 B + Heap | Pro Loop die Indizes der Edges mit der Richtung, in der der Loop sie durchläuft. |

## BoundarySolid

*class* `BoundarySolid` · Modul `Operations` · Quelle: austausch.md

Ein Solid in der Beschreibung des Randes. Invariante: Die erste Shell ist die äußere, die weiteren sind Hohlräume; jede ist geschlossen. Hergestellt vom Leser des Formats.

**Größe:** 24 B + Heap: 24 B pro Shell, Größe von [`BoundaryFace`](#boundaryface) pro Face

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `shells` | [BoundaryFace](#boundaryface)[][] | 24 B + Heap | Die Shells mit ihren Faces. |

## BoundarySpec

*class* `BoundarySpec` · Modul `Operations` · Quelle: austausch.md

Solids, wie eine Datei sie beschreibt: Vertices als Punkte, Edges auf Curves, Faces auf Surfaces, über Indizes geteilt. Die Eingabe von [`World::import_solids!`](#worldimport_solids). Invariante: Jeder Index zeigt in seine Liste. Hergestellt vom Leser des Formats, z. B. [`read_step`](#read_step).

**Größe:** 72 B + Heap: 24 B pro Vertex, Größe von [`BoundaryEdge`](#boundaryedge) pro Edge, 24 B pro Solid

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `vertices` | [Vec3](#vec3)[] | 24 B + 24 B pro Element (Heap) | Die Punkte der Vertices. |
| `edges` | [BoundaryEdge](#boundaryedge)[] | 24 B + Heap | Die Edges. |
| `solids` | [BoundarySolid](#boundarysolid)[] | 24 B + Heap | Die Solids. |

## CandidatePair

*enum* `CandidatePair` · Quelle: boolean.md

Ein Kandidatenpaar aus Phase 1 des Booleans: je ein Objekt beider Operanden, deren Boxen, jede um die Toleranz ihres Objekts erweitert (ein Face mit der linearen Auflösung), sich überlappen. Die Varianten stehen in der Reihenfolge der Dimensionen, in der verglichen wird. Hergestellt von Phase 1 von [`World::boolean!`](#worldboolean); nennt in `BooleanError.IntersectionFailed` das Paar, an dem ein Schnitt gescheitert ist.

**Größe:** 12 B (größte Variante 8 B, Tag auf 4 B gepolstert)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `VertexVertex` | [VertexId](#vertexid) target, [VertexId](#vertexid) tool | 8 B | Ein Vertex des Ziels und einer des Werkzeugs. |
| `VertexEdge` | [VertexId](#vertexid) vertex, [EdgeId](#edgeid) edge | 8 B | Ein Vertex des einen und eine Edge des anderen Operanden, in beiden Richtungen. |
| `EdgeEdge` | [EdgeId](#edgeid) target, [EdgeId](#edgeid) tool | 8 B | Eine Edge des Ziels und eine des Werkzeugs. |
| `VertexFace` | [VertexId](#vertexid) vertex, [FaceId](#faceid) face | 8 B | Ein Vertex des einen und ein Face des anderen Operanden, in beiden Richtungen. |
| `EdgeFace` | [EdgeId](#edgeid) edge, [FaceId](#faceid) face | 8 B | Eine Edge des einen und ein Face des anderen Operanden, in beiden Richtungen. |
| `FaceFace` | [FaceId](#faceid) target, [FaceId](#faceid) tool | 8 B | Ein Face des Ziels und eines des Werkzeugs, beantwortet erst in Phase 3. |

## Carrier

*enum* `Carrier` · Quelle: boolean.md

Wo ein Ereignis des Booleans auf einem Operanden liegt: auf einem Vertex, im Inneren einer Edge oder im Inneren eines Face. Ein Ereignis trägt je einen [`Carrier`](#carrier) für Ziel und Werkzeug; Phase 4 verbindet Ereignisse mit `OnVertex` kombinatorisch mit ihrem Vertex, Phase 5 teilt Edges an Gruppen mit `OnEdge`.

**Größe:** 32 B (größte Variante 24 B, Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `OnVertex` | [VertexId](#vertexid) vertex | 4 B | Der Punkt liegt auf diesem Vertex. |
| `OnEdge` | [EdgeId](#edgeid) edge, f64 t | 16 B | Der Punkt liegt im Inneren der Edge, bei `t` in ihrem Parameter. |
| `OnFace` | [FaceId](#faceid) face, [Vec2](#vec2) uv | 24 B | Der Punkt liegt im Inneren des Face, bei `uv`. |

## CoincidentFaces

*class* `CoincidentFaces` · Quelle: boolean.md

Ein Face des Ziels und eines des Werkzeugs, die in einem Gebiet aufeinanderliegen, aus Phase 3 des Booleans. Ein aufliegendes Gebiet gibt es nur, wo sein Rand aus Edges besteht: Die Abschnitte aus Phase 2 bilden einen geschlossenen Ring, und [`FaceRef::coincidence`](#facerefcoincidence) bestätigt das Innere. Das Gebiet bekommt in Phase 6 die Klasse `On` mit `orientation` und wird in Phase 7 nach `op` einmal (als Stück des Ziels) behalten oder verworfen. Invariante: `sections` beranden das Gebiet und sind Indizes in `IntersectionTable.sections`; hergestellt von Phase 3 von [`World::boolean!`](#worldboolean).

**Größe:** 40 B + 8 B pro Abschnitt (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `target_face` | [FaceId](#faceid) | 4 B | Das aufliegende Face des Ziels. |
| `tool_face` | [FaceId](#faceid) | 4 B | Das aufliegende Face des Werkzeugs. |
| `sections` | usize[] | 24 B + 8 B pro Element (Heap); Länge unbegrenzt | Die Abschnitte, die das Gebiet beranden, Indizes in `sections`. |
| `orientation` | [Orientation](#orientation) | 1 B (gepolstert auf 8 B) | Ob die Normalen der beiden Faces gleichläufig (`Same`) oder gegenläufig (`Opposite`) sind. |

## CoincidentSection

*class* `CoincidentSection` · Quelle: boolean.md

Ein Stück einer Edge, das auf einer Edge oder im Inneren eines Face des anderen Operanden liegt, aus Edge–Edge oder Edge–Face in Phase 2 des Booleans. Abschnitte beranden aufliegende Gebiete, gehen in Phase 3 als bekannte Äste in den Schnitt ein und werden in Phase 5 zu Edges bzw. in Phase 7 mit ihrem Gegenstück zusammengefügt. Invarianten: Bei einem Partner `OnEdge` ist `edge` immer die Edge des Ziels; `start` und `end` sind Indizes in `IntersectionTable.events`, die Enden sind immer Ereignisse; `t0 < t1`. Hergestellt von Phase 2 von [`World::boolean!`](#worldboolean).

**Größe:** 136 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `edge` | [EdgeId](#edgeid) | 4 B (gepolstert auf 8 B) | Die Edge, deren Stück aufliegt; bei `OnEdge` die des Ziels. |
| `t0` | f64 | 8 B | Anfang des Abschnitts im Parameter von `edge`. |
| `t1` | f64 | 8 B | Ende des Abschnitts im Parameter von `edge`. |
| `partner` | [SectionPartner](#sectionpartner) | 88 B | Worauf der Abschnitt liegt: Edge oder Face des anderen Operanden, mit den PCurves dafür. |
| `start` | usize | 8 B | Das Ereignis am Anfang, Index in `events`. |
| `end` | usize | 8 B | Das Ereignis am Ende, Index in `events`. |
| `deviation` | f64 | 8 B | Der größte Abstand im Abschnitt, mit dem bestätigt wurde, dass er aufliegt. |

## CornerOn

*enum* `CornerOn` · Modul `Blend` · Quelle: blend.md

Worauf im Body eine Ecke des Sheets liegt. Phase B bestimmt es beim Verfolgen der Kontaktkurven, damit C1 ohne neue geometrische Frage Vertices anlegen und Edges teilen kann. Liegt im Modul Blend der Operationen.

**Größe:** 24 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Nothing` | – | 0 B | Auf keinem Objekt des Bodys: Ecke am Rand der Verlängerung, Kreuzung zweier Kontaktkurven im Inneren eines Face (B6), Berührpunkt einer Kugelecke (B5). |
| `Vertex` | [VertexId](#vertexid) vertex | 4 B | Ein vorhandener Vertex: Auslauf an einem Vertex oder Kreuzung einer Kontaktkurve durch einen Vertex ihres Trägers. |
| `Edge` | [EdgeId](#edgeid) edge, f64 t | 16 B | Im Inneren einer Edge bei t: ein Hinweispunkt (B2, B4) oder ein Auslaufpunkt auf der verrundeten Edge (A); C1 teilt die Edge dort. |

## CornerStyle

*enum* `CornerStyle` · Modul `Blend` · Quelle: blend.md

Wie [`World::blend!`](#worldblend) eine Ecke behandelt, an der alle scharfen Edges verrundet werden: glatt mit Eckfläche oder kantig als Gehrung. Steht in `BlendOptions.corner`; eine Eckfläche entsteht nur bei Circular und Conic, bei Chamfer und bei unverrundeten scharfen Edges wird auch `Smooth` zur Gehrung. Liegt im Modul Blend der Operationen.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Smooth` | – | 0 B | Eckfläche: eine Kugel, wenn eine passt, sonst ein Setback-Patch, G1 zu allen Nachbarn. |
| `Mitre` | – | 0 B | Die Blends schneiden sich paarweise, die Ecke bleibt kantig. |

## CutPiece

*class* `CutPiece` · Quelle: boolean.md

Ein Stück einer Schnittkurve aus Phase 3 des Booleans, das in beiden Faces liegt, übernommen aus einem [`FacePiece`](#facepiece) der Face-Algorithmen. Hat alles, was eine Edge mit zwei Lanes braucht; in Phase 5 wird es in beiden Operanden zu einer Edge, die sich die Curve teilen. Stücke mit `Tangential` werden nur eingeprägt, wenn ein Stück mit `Transversal` an ihnen endet. Invarianten: Curve und beide PCurves haben denselben Parameter, `t0 < t1`, offene Enden sind Indizes in `IntersectionTable.events`; hergestellt von Phase 3 von [`World::boolean!`](#worldboolean).

**Größe:** 336 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `target_face` | [FaceId](#faceid) | 4 B | Das Face des Ziels, in dem das Stück liegt. |
| `tool_face` | [FaceId](#faceid) | 4 B | Das Face des Werkzeugs, in dem das Stück liegt. |
| `curve` | [Curve](#curve_1) | 128 B | Die Schnittkurve im Raum, die beide Operanden für ihre Edges teilen. |
| `pcurve_target` | [PCurve](#pcurve_1) | 72 B | Die Kurve auf der Surface von `target_face`, im Parameter von `curve`. |
| `pcurve_tool` | [PCurve](#pcurve_1) | 72 B | Die Kurve auf der Surface von `tool_face`, im Parameter von `curve`. |
| `t0` | f64 | 8 B | Anfang des Stücks im Parameter von `curve`. |
| `t1` | f64 | 8 B | Ende des Stücks im Parameter von `curve`. |
| `ends` | [PieceEnds](#pieceends) | 24 B | Ob das Stück geschlossen ist oder auf welchen Ereignissen es endet. |
| `contact` | [Contact](#contact) | 1 B (gepolstert auf 8 B) | Ob sich die Surfaces entlang des Stücks schneiden (`Transversal`) oder berühren (`Tangential`), aus dem Ast. |
| `deviation` | f64 | 8 B | Die größte Abweichung der drei Darstellungen aus dem Verfolgen; wird die Toleranz der Edge, mindestens die lineare Auflösung. |

## EdgePieces

*class* `EdgePieces` · Modul `Imprint` · Quelle: einpraegen.md

Die Stücke einer Edge nach [`World::split_edges!`](#worldsplit_edges), damit der Aufrufer Faces, die erst nach dem Teilen angelegt werden, mit [`FaceSpec::with_pieces`](#facespecwith_pieces) nachführen kann. Invarianten: `pieces` liegt in Richtung der Curve, das erste Stück ist `edge`, die ihre ID behält; hergestellt von [`World::split_edges!`](#worldsplit_edges). Liegt im Modul `Imprint`.

**Größe:** 32 B + 4 B pro Stück (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `edge` | [EdgeId](#edgeid) | 4 B (gepolstert auf 8 B) | Die Edge vor dem Teilen; sie behält ihre ID für das erste Stück. |
| `pieces` | [EdgeId](#edgeid)[] | 24 B + 4 B pro Element (Heap); Zahl der Stellen plus 1 | Alle Stücke in Richtung der Curve, das erste ist `edge`. |

## EdgeSplit

*value class* `EdgeSplit` · Modul `Imprint` · Quelle: einpraegen.md

Eine Stelle, an der [`World::split_edges!`](#worldsplit_edges) eine Edge teilt: Edge, Parameter und der Vertex der Gruppe dort. Die Topologie wertet dabei keine Geometrie aus, Parameter und Vertex kommen vom Aufrufer. Invarianten: `t` liegt im Bereich der Edge (bei einer Ring-Edge irgendwo), zwei Stellen derselben Edge mit verschiedenen Vertices haben verschiedene `t`; hergestellt vom Aufrufer. Liegt im Modul `Imprint`.

**Größe:** 24 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `edge` | [EdgeId](#edgeid) | 4 B (gepolstert auf 8 B) | Die Edge, die geteilt wird. |
| `t` | f64 | 8 B | Der Parameter der Stelle auf der Curve der Edge. |
| `vertex` | [VertexId](#vertexid) | 4 B (gepolstert auf 8 B) | Der Vertex der Gruppe an dieser Stelle, an dem die Stücke aneinanderstoßen. |

## ExtendTarget

*enum* `ExtendTarget` · Modul `Blend` · Quelle: blend.md

Was in `BlendError.CannotExtend` über das Ende seines Bereichs hinaus wachsen müsste: die Surface eines Face oder die Curve einer Edge. Liegt im Modul Blend der Operationen.

**Größe:** 8 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Face` | [FaceId](#faceid) face | 4 B | Die Surface des Face, z. B. einer kreuzenden Fläche, die bis zum Sheet wachsen soll. |
| `Edge` | [EdgeId](#edgeid) edge | 4 B | Die Curve der Edge, z. B. einer Kante, die über ihren Vertex hinaus bis zum Sheet verlängert wird. |

## FaceSpec

*extension* `FaceSpec` · Modul `Imprint` · Quelle: einpraegen.md

Extension von [FaceSpec](#facespec_1) in der Schicht Operationen.

Ergänzt das geplante Face der Topologie um das Nachführen geteilter Edges: Ein [`FaceSpec`](#facespec_1) verweist auf Edges, steht aber nicht in ihren Lanes, deshalb kann [`World::split_edge!`](#worldsplit_edge) es nicht selbst nachführen. Liegt im Modul `Imprint`.

**Methoden:** [with\_pieces](#facespecwith_pieces)

### FaceSpec::with\_pieces

```
def with_pieces(EdgePieces pieces[]) -> FaceSpec
```

**Eingabe:**

- `pieces` ([EdgePieces](#edgepieces)[]): Die Stücke der geteilten Edges aus [`World::split_edges!`](#worldsplit_edges).

**Ausgabe:** [FaceSpec](#facespec_1): Ein neues geplantes Face, dessen Lanes auf den Stücken liegen.

Liest `self` und liefert ein neues [`FaceSpec`](#facespec_1), in dem jede Lane auf einer geteilten Edge durch je eine Lane auf jedem ihrer Stücke ersetzt ist, mit derselben PCurve und `direction`, bei `Against` in umgekehrter Reihenfolge der Stücke. Für Faces, die erst nach dem Teilen angelegt werden.

Kosten: O(Lanes des FaceSpec + Stücke) mit einer Allokation für die neuen Loops.

**Ruft auf:** nichts, was die Architektur nennt

## GroupError

*enum* `GroupError` · Modul `Imprint` · Quelle: einpraegen.md

Scheitern von [`PointGroups::new`](#pointgroupsnew). Der Aufrufer übersetzt es in sein eigenes Scheitern, z. B. der Boolean in die gleichnamigen Varianten von [`BooleanError`](#booleanerror). Liegt im Modul `Imprint`.

**Größe:** 40 B (größte Variante 32 B, Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `ToleranceExceeded` | [Vec3](#vec3) position, f64 needed | 32 B | Die Gruppe an `position` bräuchte die Toleranz `needed` über `MAX_LOCAL_TOL`. |
| `BelowMinimumSize` | [VertexId](#vertexid) a, [VertexId](#vertexid) b | 8 B | Zwei verschiedene Vertices mit demselben `owner` fallen in eine Gruppe; nennt die beiden kleinsten IDs, der Body hat ein Detail unter der Mindestgröße. |

## GroupMember

*value class* `GroupMember` · Modul `Imprint` · Quelle: einpraegen.md

Ein Punkt als Eingabe für [`PointGroups::new`](#pointgroupsnew): Lage, Toleranz, gegebenenfalls der vorhandene Vertex, der das Mitglied ist oder auf dem es liegt, und zu welchem Body dieser gehört, als Nummer des Aufrufers. Das Modul weiß nicht, was die Punkte bedeuten (Ereignisse eines Booleans, Ecken eines Sheets). Invariante: `tol` ist mindestens die lineare Auflösung; hergestellt vom Aufrufer. Liegt im Modul `Imprint`.

**Größe:** 56 B (Vec3, f64, VertexId? auf 8 B gepolstert, usize? 16 B)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `position` | [Vec3](#vec3) | 24 B | Die Lage des Punkts. |
| `tol` | f64 | 8 B | Die Toleranz des Punkts, mindestens die lineare Auflösung; zwei Mitglieder gehören zusammen, wenn ihr Abstand höchstens die Summe ihrer Toleranzen ist. |
| `vertex` | [VertexId](#vertexid)? | 4 B (gepolstert auf 8 B) | Der vorhandene Vertex, der das Mitglied ist oder auf dem es liegt; leer bei einem neuen Punkt. |
| `owner` | usize? | 16 B | Zu welchem Body `vertex` gehört, als Nummer des Aufrufers (z. B. 0 für das Ziel, 1 für das Werkzeug); leer heißt, der Vertex darf mit jedem anderen zusammenfallen. |

## ImportCell

*enum* `ImportCell` · Modul `Operations` · Quelle: austausch.md

Welches Objekt der Beschreibung des Randes ein Objekt des Imports ist: Schlüssel für den Namens-Callback von [`World::import_solids!`](#worldimport_solids) und Stelle in `ImportError`. Invariante: Der Index zeigt in die Beschreibung; Faces werden über alle Solids und Shells in ihrer Reihenfolge gezählt.

**Größe:** 16 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Body` | usize | 8 B | Das Solid mit diesem Index. |
| `Face` | usize | 8 B | Das Face mit diesem Index. |
| `Edge` | usize | 8 B | Die Edge mit diesem Index. |
| `Vertex` | usize | 8 B | Der Vertex mit diesem Index. |

## ImportError

*enum* `ImportError` · Modul `Operations` · Quelle: austausch.md

Warum [`World::import_solids!`](#worldimport_solids) scheitert. Jeder Fall ist eine Eigenschaft der Datei, kein Bug des Kernels.

**Größe:** Größe von [`IntersectionError`](#intersectionerror) + 16 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `VertexOffCurve` | usize edge, f64 distance | 16 B | Ein Vertex liegt weiter als `MAX_LOCAL_TOL` von der Curve einer Edge an ihm. |
| `EmptyEdge` | usize | 8 B | Eine Edge hat auf ihrer Curve keine Länge. |
| `UnsupportedCurve` | usize | 8 B | Die Curve einer Edge hat eine Art, die eine Datei nicht liefert (Schnittkurve, Curve auf einer Surface). |
| `UnsupportedSurface` | usize | 8 B | Die Surface eines Face ist nicht analytisch; ihre PCurves lassen sich noch nicht anpassen. |
| `Seam` | usize | 8 B | Ein Face läuft zweimal durch dieselbe Edge. |
| `Fit` | usize face, [IntersectionError](#intersectionerror) error | 8 B + Größe von [`IntersectionError`](#intersectionerror) | Eine PCurve lässt sich nicht anpassen. |
| `OutOfTolerance` | [ImportCell](#importcell) cell, f64 deviation | 24 B | Eine Edge oder ein Vertex weicht weiter als `MAX_LOCAL_TOL` von seinen Faces ab. |

## ImprintEdge

*value class* `ImprintEdge` · Modul `Imprint` · Quelle: einpraegen.md

Eine neue Edge, die mit [`World::imprint_face!`](#worldimprint_face) bzw. [`World::imprint_spec`](#worldimprint_spec) in ein Face eingefügt wird, mit ihrer PCurve auf der Surface dieses Face. Invarianten: Die Edge ist angelegt und hat in diesem Face noch keine Lane; die PCurve hat den Parameter der Curve. Hergestellt vom Aufrufer. Liegt im Modul `Imprint`.

**Größe:** 80 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `edge` | [EdgeId](#edgeid) | 4 B (gepolstert auf 8 B) | Die angelegte Edge, noch ohne Lane in diesem Face. |
| `pcurve` | [PCurve](#pcurve_1) | 72 B | Die Curve der Edge auf der Surface des Face, im Parameter der Curve; wird die PCurve ihrer Lanes. |

## ImprintTarget

*trait* `ImprintTarget<P: FaceSource>` · Modul `Imprint` · Quelle: einpraegen.md

Das Ziel des Einfügens von Ketten: ein angelegtes Face (P = [`FaceRef`](#faceref_3), mit den Methoden der World) oder ein [`FaceSpec`](#facespec_1) (P = [`FaceSpecRef`](#facespecref_2), mit dessen Methoden). So gibt es den Ablauf von [`World::imprint_face!`](#worldimprint_face) und [`World::imprint_spec`](#worldimprint_spec) nur einmal, generisch übergeben, ohne dynamischen Aufruf. Die Stücke sind nach ihrer Entstehung nummeriert, das ursprüngliche Face ist 0; Lanes werden über ihre Stelle ([`LanePos`](#lanepos)) angesprochen, weil ein FaceSpec keine LaneIds hat. Liegt im Modul `Imprint`.

**Methoden:** [cut\_ring!](#imprinttargetcut_ring) · [join!](#imprinttargetjoin) · [piece](#imprinttargetpiece) · [piece\_count](#imprinttargetpiece_count) · [split!](#imprinttargetsplit)

### ImprintTarget::cut\_ring!

```
def cut_ring!(usize i, LoopSpec ring, usize loops_to_new[]) -> usize?
```

**Eingabe:**

- `i` (usize): Das Stück, in das der Ring eingefügt wird.
- `ring` ([LoopSpec](#loopspec)): Die geschlossene Kette, die keinen Loop des Stücks berührt.
- `loops_to_new` (usize[]): Die Loops, die ins neue Stück links von `ring` fallen.

**Ausgabe:** usize?: Die Nummer des neuen Stücks, leer, wenn der Ring nicht trennt.

Fügt den Ring in das Stück `i` ein, verändert das Ziel (`!`). Trennt er, entsteht ein neues Stück links von `ring` mit den Loops `loops_to_new`; trennt er nicht (doppelt periodische Surface, kein Loop windet, der Ring windet), bekommt das Stück den Ring in beiden Richtungen, und die Rückgabe ist leer. Für ein angelegtes Face über [`World::cut_ring!`](#worldcut_ring), für ein [`FaceSpec`](#facespec_1) über [`FaceSpec::cut_ring`](#facespeccut_ring).

**Ruft auf:** [World::cut\_ring!](#worldcut_ring), [FaceSpec::cut\_ring](#facespeccut_ring)

### ImprintTarget::join!

```
def join!(usize i, LanePos at_start, LanePos at_end, LaneSpec path[])
```

**Eingabe:**

- `i` (usize): Das Stück, in das die Kette eingefügt wird.
- `at_start` ([LanePos](#lanepos)): Die Lane des ersten Loops, die am Anfang von `path` beginnt.
- `at_end` ([LanePos](#lanepos)): Die Lane des zweiten Loops, die am Ende von `path` beginnt.
- `path` ([LaneSpec](#lanespec)[]): Die Kette als Lanes in Durchlaufrichtung.

**Ausgabe:** nichts: Keine Rückgabe; das Stück bleibt eines.

Verbindet zwei verschiedene Loops des Stücks `i` mit der Kette `path` in beiden Richtungen zu einem Loop (ein Schlitz), verändert das Ziel (`!`). Für ein angelegtes Face über [`World::join_loops!`](#worldjoin_loops), für ein [`FaceSpec`](#facespec_1) über [`FaceSpec::join_loops`](#facespecjoin_loops).

**Ruft auf:** [World::join\_loops!](#worldjoin_loops), [FaceSpec::join\_loops](#facespecjoin_loops)

### ImprintTarget::piece

```
def piece(usize i) -> P
```

**Eingabe:**

- `i` (usize): Die Nummer des Stücks, kleiner als `piece_count`.

**Ausgabe:** P: Ein lesender Zugriff auf das Stück als [`FaceSource`](#facesource).

Liefert das Stück `i` lesend als [`FaceSource`](#facesource), für die Klassifikation mit `classify_against` und die Tangenten in (u, v) bei der Wahl der Ansatzstelle.

**Ruft auf:** nichts, was die Architektur nennt

### ImprintTarget::piece\_count

```
def piece_count -> usize
```

**Eingabe:** keine

**Ausgabe:** usize: Die Zahl der Stücke bisher.

Liefert, wie viele Stücke das Face bisher hat: anfangs 1, nach jedem trennenden `split!` bzw. `cut_ring!` eines mehr.

**Ruft auf:** nichts, was die Architektur nennt

### ImprintTarget::split!

```
def split!(usize i, LanePos at_start, LanePos at_end, LaneSpec path[], usize inner_to_new[]) -> usize
```

**Eingabe:**

- `i` (usize): Das Stück, das geteilt wird.
- `at_start` ([LanePos](#lanepos)): Die Lane des Loops, die am Anfang von `path` beginnt.
- `at_end` ([LanePos](#lanepos)): Die Lane desselben Loops, die am Ende von `path` beginnt.
- `path` ([LaneSpec](#lanespec)[]): Die Kette, die beide Stellen verbindet.
- `inner_to_new` (usize[]): Die übrigen Loops, die ins neue Stück fallen, als Indizes in den Loops des Stücks.

**Ausgabe:** usize: Die Nummer des neuen Stücks.

Teilt das Stück `i` entlang `path`, die an zwei Stellen desselben Loops ansetzt; das neue Stück liegt links von `path` und bekommt die Loops `inner_to_new`, verändert das Ziel (`!`). Für ein angelegtes Face über [`World::split_face!`](#worldsplit_face), für ein [`FaceSpec`](#facespec_1) über [`FaceSpec::split`](#facespecsplit).

**Ruft auf:** [World::split\_face!](#worldsplit_face), [FaceSpec::split](#facespecsplit)

## IntersectionTable

*class* `IntersectionTable` · Quelle: boolean.md

Alle geometrischen Antworten eines Booleans aus den Phasen 1 bis 4, jede Frage genau einmal: die Kandidatenpaare, die Ereignisse, die aufliegenden Abschnitte, die Stücke der Schnittkurven, die aufliegenden Face-Paare und die Gruppen der Punkte. Danach wird einmal für alle entschieden, statt nach jeder Stufe neu zu vergleichen. Invarianten: Parallele Phasen schreiben pro Paar in einen eigenen Platz, die Plätze werden in der Reihenfolge der Paare aneinandergehängt, sodass kein Index von Threads abhängt; `pairs` ist nach Art (in der Reihenfolge der Dimensionen) und dann nach IDs sortiert; die Mitglieder von `groups` sind erst die Ereignisse (gleicher Index wie `events`), dann die Vertices. Hergestellt von [`World::boolean!`](#worldboolean), eine Tabelle pro Werkzeug; sie wird zwischen Vorschau-Bildern nicht wiederverwendet.

**Größe:** 168 B + Heap: 12 B pro Paar, 104 B pro Ereignis, 136 B pro Abschnitt, 336 B pro Stück, 40 B pro aufliegendem Paar, dazu die Gruppen; beim Schnitt 20.000 gegen 20.000 Faces (etwa 7.000 Paare in Phase 2 und 3, etwa 10.000 Mitglieder) grob 2 MB

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `pairs` | [CandidatePair](#candidatepair)[] | 24 B + 12 B pro Element (Heap); Länge unbegrenzt, etwa 7.000 beim Schnitt 20.000 gegen 20.000 Faces | Die Kandidatenpaare aus Phase 1, sortiert, damit die Phasen 2 und 3 deterministisch parallel laufen. |
| `events` | [BoolEvent](#boolevent)[] | 24 B + 104 B pro Element (Heap); Länge unbegrenzt | Alle Punkte, an denen sich die Operanden treffen, aus Phase 2 und 3. |
| `sections` | [CoincidentSection](#coincidentsection)[] | 24 B + 136 B pro Element (Heap); Länge unbegrenzt | Die aufliegenden Stücke von Edges aus Phase 2. |
| `pieces` | [CutPiece](#cutpiece)[] | 24 B + 336 B pro Element (Heap); Länge unbegrenzt | Die Stücke von Schnittkurven aus Phase 3, die in beiden Faces liegen. |
| `coincident` | [CoincidentFaces](#coincidentfaces)[] | 24 B + 40 B pro Element (Heap) + 8 B pro Abschnitt; Länge unbegrenzt | Die aufliegenden Face-Paare aus Phase 3. |
| `groups` | [PointGroups](#pointgroups) | 48 B + Heap wie [`PointGroups`](#pointgroups); etwa 10.000 Mitglieder beim Schnitt 20.000 gegen 20.000 Faces | Die Gruppen aus Phase 4 über die Ereignisse und die nahen vorhandenen Vertices. |

## MixedOrder

*enum* `MixedOrder` · Modul `Blend` · Quelle: blend.md

Reihenfolge der beiden Runden, wenn Ketten verschiedener Konvexität an einem Vertex zusammentreffen oder sich ihre Streifen überlappen. Phase A von [`World::blend!`](#worldblend) wertet sie aus; widersprechen sich bei `MinorityFirst` die Knoten oder gibt es keine Minderheit, gilt `ConvexFirst`. Liegt im Modul Blend der Operationen.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `MinorityFirst` | – | 0 B | An einer Ecke mit drei verrundeten Edges zuerst die Kette mit der abweichenden Konvexität, sonst wie `ConvexFirst`. |
| `ConvexFirst` | – | 0 B | Erst alle konvexen Ketten, dann die konkaven auf dem Ergebnis. |
| `ConcaveFirst` | – | 0 B | Erst alle konkaven Ketten, dann die konvexen auf dem Ergebnis. |

## OperationError

*enum* `OperationError` · Quelle: fehler.md

Der Fehler einer Operation, je Operation eine Variante mit deren eigenem Fehler-Enum. Wächst mit den Operationen. Gehört zu den Operationen.

**Größe:** 72 B (größte Variante `Blend` mit [`BlendError`](#blenderror) 64 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Profile` | [ProfileError](#profileerror) error | 24 B | Fehler von [`World::planar_sheet!`](#worldplanar_sheet). |
| `Sweep` | [SweepError](#sweeperror) error | 24 B | Fehler von [`World::extrude!`](#worldextrude). |
| `Offset` | [OffsetError](#offseterror) error | 24 B | Fehler eines Offsets von Surface oder Curve. |
| `Blend` | [BlendError](#blenderror) error | 64 B | Fehler von [`World::blend!`](#worldblend). |
| `Boolean` | [BooleanError](#booleanerror) error | 56 B | Fehler von [`World::boolean!`](#worldboolean). |

## OperationKind

*enum* `OperationKind` · Quelle: fehler.md

Welche Operation lief, als ein Feature fehlschlug, für `OperationFailure.operation` und `BugReport.operation`. Wächst mit den Operationen; jede neue Variante kommt zuerst ins Verzeichnis der Fehler. Gehört zu den Operationen.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `PlanarSheet` | – | 0 B | [`World::planar_sheet!`](#worldplanar_sheet). |
| `Extrude` | – | 0 B | [`World::extrude!`](#worldextrude). |
| `Boolean` | – | 0 B | [`World::boolean!`](#worldboolean). |
| `Blend` | – | 0 B | [`World::blend!`](#worldblend). |

## OverflowPolicy

*class* `OverflowPolicy` · Modul `Blend` · Quelle: blend.md

Erlaubte Auflösungen eines Überlaufs, also wenn eine Kontaktkurve ihren Träger über eine scharfe Kante verlässt, bevor die Kette endet. B2 von [`World::blend!`](#worldblend) wählt danach und nach der Konvexität der überlaufenen Kante zwischen Klippenkante und Kerbe; ist keine erlaubte Auflösung möglich, scheitert der Blend mit `Overflow`. Chamfer kennt nur die Kerbe. Liegt im Modul Blend der Operationen.

**Größe:** 2 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `cliff` | bool | 1 B | Klippenkante erlauben: Die Kugel rollt entlang der überlaufenen Kante, die Kante bleibt (Vorgabe: ja). |
| `notch` | bool | 1 B | Kerbe erlauben: Der Blend läuft auf der Fortsetzung der Trägerfläche weiter, die Nachbarfläche wächst oder schrumpft bis zum Blend (Vorgabe: ja). |

## PieceEnds

*enum* `PieceEnds` · Quelle: boolean.md

Die Enden eines [`CutPiece`](#cutpiece): entweder geschlossen im Inneren beider Faces oder offen mit zwei Ereignissen, auf denen das Stück endet. Die Enden sind Indizes, keine Koordinaten, damit niemand Ereignisse auf den Ästen suchen muss.

**Größe:** 24 B (größte Variante 16 B, Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Closed` | – | 0 B | Geschlossene Schnittkurve im Inneren beider Faces, z. B. das Loch in einem Deckel. |
| `Open` | usize start, usize end | 16 B | Das Stück endet auf diesen beiden Ereignissen, Indizes in `events`. |

## PointGroup

*class* `PointGroup` · Modul `Imprint` · Quelle: einpraegen.md

Eine Gruppe von Punkten, die innerhalb ihrer Toleranzen zusammenfallen und ein Vertex werden. Invarianten: `members` ist aufsteigend; `position` ist der Point des verbleibenden Vertex, sonst der Mittelwert der Mitglieder in ihrer Reihenfolge; `tol` ist das Maximum über die Mitglieder von Abstand zur Lage plus Toleranz, mindestens die lineare Auflösung und höchstens `MAX_LOCAL_TOL`. Hergestellt von [`PointGroups::new`](#pointgroupsnew). Liegt im Modul `Imprint`.

**Größe:** 64 B + 8 B pro Mitglied (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `members` | usize[] | 24 B + 8 B pro Element (Heap); Länge unbegrenzt | Die Indizes der Mitglieder in der Eingabe, aufsteigend. |
| `position` | [Vec3](#vec3) | 24 B | Die Lage der Gruppe, an der ein neuer Vertex angelegt wird. |
| `tol` | f64 | 8 B | Die Toleranz, die alle Mitglieder umfasst. |
| `vertex` | [VertexId](#vertexid)? | 4 B (gepolstert auf 8 B) | Der Vertex, der für die Gruppe bleibt (kleinster `owner`, dann kleinste ID), wenn ein Mitglied einen hat. |

## PointGroups

*class* `PointGroups` · Modul `Imprint` · Quelle: einpraegen.md

Die Gruppen aller Punkte einer Operation, einmal für alle und unabhängig von der Reihenfolge entschieden, und zu jedem Mitglied seine Gruppe. Verwendet vom Boolean (Phase 4) und vom Blend (C3); was mit den Gruppen geschieht (verwerfen, Vertices mit [`World::merge_vertices!`](#worldmerge_vertices) vereinigen), entscheidet der Aufrufer. Invarianten: Jedes Mitglied ist in genau einer Gruppe, `group_of` hat denselben Index wie die Eingabe; die Gruppen sind nach dem kleinsten Index ihrer Mitglieder nummeriert. Hergestellt von [`PointGroups::new`](#pointgroupsnew). Liegt im Modul `Imprint`.

**Größe:** 48 B + Heap: 64 B pro Gruppe, 16 B pro Mitglied (8 B in `group_of`, 8 B in `PointGroup.members`); bei etwa 10.000 Mitgliedern höchstens etwa 800 KB

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `groups` | [PointGroup](#pointgroup)[] | 24 B + 64 B pro Element (Heap); höchstens so viele wie Mitglieder | Die Gruppen, nach dem kleinsten Index ihrer Mitglieder nummeriert. |
| `group_of` | usize[] | 24 B + 8 B pro Element (Heap); so viele wie Mitglieder | Die Gruppe jedes Mitglieds, gleicher Index wie die Eingabe. |

**Methoden:** [new](#pointgroupsnew)

### PointGroups::new

```
def new(GroupMember members[], (usize, usize) links[]) -> Result<PointGroups, GroupError>
```

**Eingabe:**

- `members` ([GroupMember](#groupmember)[]): Die Punkte; ihre Reihenfolge bestimmt nur die Nummerierung, kein Ergebnis.
- `links` ((usize, usize)[]): Paare von Mitgliedern (Indizes in `members`), die schon als derselbe Punkt feststehen und nicht gemessen werden, z. B. das Ende eines Schnittstücks und das Ereignis, auf dem es endet.

**Ausgabe:** Result&lt;[PointGroups](#pointgroups), [GroupError](#grouperror)&gt;: Die Gruppen mit Lage und Toleranz oder das Scheitern.

Fasst die Mitglieder zu Gruppen zusammen. Schritte: verbunden ohne Abstand sind Mitglieder mit demselben `vertex` und die Paare aus `links`; verbunden über den Abstand sind zwei Mitglieder, deren Abstand höchstens die Summe ihrer Toleranzen ist, mit Paaren aus einem [`BoxTree`](#boxtree) über die um ihre Toleranz erweiterten Boxen; die Gruppen sind die Zusammenhangskomponenten (Union-Find), nach dem kleinsten Index nummeriert. Lage: der Vertex mit dem kleinsten `owner` (leer zählt nach allen gesetzten), bei Gleichstand der mit der kleinsten ID, sonst der Mittelwert in der Reihenfolge der Mitglieder; so bleibt vorhandene Geometrie, wo sie ist. Toleranz: das Maximum von Abstand zur Lage plus Toleranz des Mitglieds, mindestens die lineare Auflösung.

Vorbedingung: Jeder Index in `links` ist kleiner als die Zahl der Mitglieder. Scheitern: `ToleranceExceeded`, wenn eine Toleranz über `MAX_LOCAL_TOL` läge; `BelowMinimumSize`, wenn eine Gruppe zwei verschiedene Vertices mit demselben `owner` enthält.

Kosten: O(n log n) für den [`BoxTree`](#boxtree) und die Abfragen, O(n α(n)) für Union-Find; eine Allokation je für den Baum, das Feld für Union-Find und die Gruppen, die Schleife über die Paare allokiert nicht. Bei etwa 10.000 Mitgliedern etwa 3 ms.

**Ruft auf:** [BoxTree::new](#boxtreenew), [BoxTree::query](#boxtreequery), [Vec3::dist](#vec3dist)

## ProfileError

*enum* `ProfileError` · Modul `Operations` · Quelle: operationen.md

Scheitern von [`World::planar_sheet!`](#worldplanar_sheet). Es tritt nur bei einer Verletzung des Vertrags durch den Aufrufer auf: Ein gelöster Sketch erfüllt die Prüfung immer, weil die Sketch-Auflösung ein Zehntel der linearen Auflösung ist; ein Feature behandelt es deshalb als Bug. Liegt im Modul `Operations`.

**Größe:** 24 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `GapAtCorner` | usize loop, usize corner | 16 B | Ende oder Anfang eines Segments liegt weiter als die lineare Auflösung von seiner Ecke; nennt den Index des Loops und der Ecke. |

## ProfileLoop

*class* `ProfileLoop` · Modul `Operations` · Quelle: operationen.md

Ein geschlossener Loop eines ebenen Profils als Eingabe für [`World::planar_sheet!`](#worldplanar_sheet): die Segmente in Durchlaufrichtung (die Fläche liegt links, von der Seite der Normale der Ebene gesehen) und die Ecken zwischen ihnen. Die Ecken werden übergeben statt berechnet, damit zwei aufeinanderfolgende Segmente sich einen Vertex teilen (gespeicherte Gleichheit statt Entscheidung mit Toleranz). Invarianten: `corners[i]` ist der Punkt am Anfang von `segments[i]`, also gleich viele Ecken wie Segmente, außer bei einem Loop aus einem einzigen Segment auf einer geschlossenen Curve (Ring-Edge), dann ist `corners` leer; die Loops eines Profils schneiden sich nicht und sind richtig verschachtelt. Hergestellt vom Aufrufer, z. B. aus dem Rand einer Region eines Sketches; [`World::planar_sheet!`](#worldplanar_sheet) prüft nur die Abstände an den Ecken. Liegt im Modul `Operations`.

**Größe:** 48 B + Heap: 160 B pro Segment und 24 B pro Ecke; Länge unbegrenzt, z. B. 4 Segmente beim Rechteck, also 784 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `segments` | [ProfileSegment](#profilesegment)[] | 24 B + 160 B pro Element (Heap); Länge unbegrenzt | Die Stücke des Loops in Durchlaufrichtung, sodass die Fläche links liegt. |
| `corners` | [Vec3](#vec3)[] | 24 B + 24 B pro Element (Heap); so viele wie Segmente, leer bei einer Ring-Edge | Die Ecken am Anfang jedes Segments, aus denen die gemeinsamen Vertices aufeinanderfolgender Segmente werden. |

## ProfileSegment

*class* `ProfileSegment` · Modul `Operations` · Quelle: operationen.md

Ein Stück des Rands eines ebenen Profils als Eingabe für [`World::planar_sheet!`](#worldplanar_sheet): ein Bereich einer Curve in der Ebene des Profils, die Richtung, in der der Loop ihn durchläuft, und der Name, den die entstehende Edge trägt. Invarianten: Die Curve liegt in der Ebene des Profils, und es gilt `t0 < t1`; hergestellt vom Aufrufer (z. B. dem Feature Extrude aus den Segmenten eines Sketch-Profils). Das Gegenstück im Sketch ist [`SketchSegment`](#sketchsegment), das keine Topologie kennt, während [`ProfileSegment`](#profilesegment) keinen Sketch kennt. Liegt im Modul `Operations`.

**Größe:** 160 B (Curve 128 B, zwei f64, Direction gepolstert auf 8 B, Name 8 B)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve_1) | 128 B | Die Curve des Stücks, die in der Ebene des Profils liegt und zur Curve der Edge wird. |
| `t0` | f64 | 8 B | Anfang des verwendeten Bereichs der Curve, kleiner als `t1`. |
| `t1` | f64 | 8 B | Ende des verwendeten Bereichs der Curve. |
| `direction` | [Direction](#direction) | 1 B (gepolstert auf 8 B) | Ob der Loop die Curve von `t0` nach `t1` durchläuft (`Along`) oder umgekehrt (`Against`). |
| `name` | [Name](#name) | 8 B | Der Name der entstehenden Edge, z. B. der Name der Sketch-Entity, aus der das Stück stammt. |

## SectionPartner

*enum* `SectionPartner` · Quelle: boolean.md

Worauf ein [`CoincidentSection`](#coincidentsection) liegt: auf einer Edge des Werkzeugs oder im Inneren eines Face des anderen Operanden. Trägt die PCurves, die Phase 5 für die neue Edge bzw. Phase 7 zum Umhängen der Lanes des Werkzeugs braucht, damit Curve × Surface nicht zweimal gefragt wird.

**Größe:** 88 B (größte Variante 80 B, Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `OnEdge` | [EdgeId](#edgeid) edge, bool same_direction, [PCurve](#pcurve_1) pcurves[] | 32 B + 72 B pro PCurve (Heap); höchstens 2, eine pro Lane der Edge | Die Edge des Werkzeugs, ob sie gleichläufig ist, und die Curve der Edge des Ziels auf den Surfaces ihrer Faces in der Reihenfolge ihrer Lanes, aus den Abschnitten von Edge gegen Face mit `along`. |
| `OnFace` | [FaceId](#faceid) face, [PCurve](#pcurve_1) pcurve | 80 B | Das Face, in dessen Innerem der Abschnitt liegt, und die Curve der Edge auf seiner Surface im Parameter der Curve. |

## Setback

*value class* `Setback` · Modul `Blend` · Quelle: blend.md

Vom Aufrufer vorgegebener Setback an einer Ecke: der Abstand vom Vertex entlang einer Edge, an dem deren Blend mit einer Querkurve endet und die Eckfläche beginnt. Steht in `BlendOptions.setbacks`; B5 nimmt ihn statt des berechneten Werts, und übersteigt er die Länge seiner Edge, scheitert der Blend mit `CornerFailed`. Liegt im Modul Blend der Operationen.

**Größe:** 16 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `vertex` | [VertexId](#vertexid) | 4 B | Der Vertex der Ecke. |
| `edge` | [EdgeId](#edgeid) | 4 B | Die Edge an diesem Vertex, deren Blend zurückgesetzt wird. |
| `distance` | f64 | 8 B | Abstand vom Vertex entlang der Edge, an dem der Blend endet und die Eckfläche beginnt. |

## SewCarrier

*enum* `SewCarrier` · Modul `Blend` · Quelle: blend.md

Ein Träger eines [`SewPoint`](#sewpoint): das Objekt, auf dem er liegt, mit seinem Parameter darauf. C3 liest daraus `vertex` des Gruppenmitglieds, C4 teilt Edges an `OnEdge`, C5 sucht Anker über `Beyond` und das Sheet. Liegt im Modul Blend der Operationen.

**Größe:** 32 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `OnVertex` | [VertexId](#vertexid) vertex | 4 B | Auf einem Vertex des Bodys oder einer Ecke des Sheets aus C1. |
| `OnEdge` | [EdgeId](#edgeid) edge, f64 t | 16 B | Im Inneren einer Edge des Bodys oder einer Randkurve des Sheets bei t. |
| `Beyond` | [VertexId](#vertexid) vertex, [EdgeId](#edgeid) edge, f64 t | 16 B | Auf der Fortsetzung von `edge` über ihren Vertex `vertex` hinaus bei t; Anker einer wachsenden Kante in C5. |
| `OnPiece` | usize piece, [Vec2](#vec2) uv | 24 B | Im Inneren eines Sheet-Stücks, Index in `Sheet.pieces`, bei uv. |
| `OnFace` | [FaceId](#faceid) face, [Vec2](#vec2) uv | 24 B | Auf der Surface eines Face des Bodys, im Face oder in ihrer Fortsetzung, bei uv. |

## SewCut

*class* `SewCut` · Modul `Blend` · Quelle: blend.md

Eine Schnittkurve aus C2: ein Ast des Schnitts eines Sheet-Stücks mit einem Face des Bodys oder einem anderen Stück, mit Curve, beiden PCurves, Enden als Punkte der Tabelle und Abweichung. C5 baut aus ihnen die Wege kreuzender Flächen, C6 teilt die Stücke an ihnen. Invarianten: `on_piece` und `on_other` haben den Parameter von `curve`; `ends` verweist auf `SewTable.points`; `limit` ist genau dann gesetzt, wenn der Ast am Rand des Bereichs einer Surface endet. Hergestellt von C2. Liegt im Modul Blend der Operationen.

**Größe:** 360 B (Heap der Curve und PCurves wie bei [`Curve`](#curve_1) bzw. [`PCurve`](#pcurve_1))

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `piece` | usize | 8 B | Das Sheet-Stück, auf dem der Schnitt liegt, Index in `Sheet.pieces`. |
| `other` | [SewOther](#sewother) | 16 B | Womit das Stück geschnitten ist. |
| `curve` | [Curve](#curve_1) | 128 B | Die Schnittkurve im Raum, in C5 und C6 von den Edges geteilt, nicht kopiert. |
| `on_piece` | [PCurve](#pcurve_1) | 72 B | Die Kurve auf der Surface des Stücks, im Parameter von `curve`; PCurve beim Teilen des Stücks in C6. |
| `on_other` | [PCurve](#pcurve_1) | 72 B | Die Kurve auf der Surface von `other`; PCurve der kreuzenden Fläche in C5. |
| `t0` | f64 | 8 B | Anfang des Parameterbereichs des Asts. |
| `t1` | f64 | 8 B | Ende des Parameterbereichs des Asts. |
| `ends` | [BranchEnds](#branchends) | 24 B | Enden des Asts als Indizes in `SewTable.points`, oder geschlossen. |
| `contact` | [Contact](#contact) | 1 B | Ob sich die Flächen entlang des Asts schneiden oder berühren; ein tangentialer Schnitt ohne gemeinsame Edge führt in C6 zu `Touching`. |
| `deviation` | f64 | 8 B | Abweichung aus dem Ast, wird die Toleranz der Edge (mindestens die lineare Auflösung). |
| `limit` | [DomainLimit](#domainlimit)? | 1 B | Gesetzt, wenn der Ast an einem Ende des Bereichs einer Surface endet; braucht C5 den Schnitt, scheitert der Blend mit `CannotExtend`. |

## SewOther

*enum* `SewOther` · Modul `Blend` · Quelle: blend.md

Der Partner eines Sheet-Stücks in einer [`SewCut`](#sewcut): ein Face des Bodys, das für das Stück nicht Träger ist, oder ein anderes Sheet-Stück. Liegt im Modul Blend der Operationen.

**Größe:** 16 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Face` | [FaceId](#faceid) face | 4 B | Ein Face des Bodys, das für das Stück nicht Träger ist (kreuzende Fläche). |
| `Piece` | usize piece | 8 B | Ein Sheet-Stück einer anderen Kette oder einer anderen Edge, Index in `Sheet.pieces` (Gehrung oder Kerbe zwischen Blends). |

## SewPartner

*enum* `SewPartner` · Modul `Blend` · Quelle: blend.md

Womit ein Sheet-Stück in C2 geschnitten wurde, als Teil von `BlendError.IntersectionFailed` für die Meldung. Liegt im Modul Blend der Operationen.

**Größe:** 12 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Face` | [FaceId](#faceid) face | 4 B | Ein Face des Bodys. |
| `Edge` | [EdgeId](#edgeid) edge | 4 B | Eine Edge des Bodys oder ihre Fortsetzung. |
| `Vertex` | [VertexId](#vertexid) vertex | 4 B | Ein Vertex des Bodys. |
| `Sheet` | [BlendCell](#blendcell) cell | 8 B | Ein Stück eines anderen Sheets bzw. einer anderen Edge. |

## SewPoint

*class* `SewPoint` · Modul `Blend` · Quelle: blend.md

Ein Punkt der [`SewTable`](#sewtable): eine Ecke des Sheets oder ein Ereignis bzw. Ende eines Schnitts aus C2, mit Lage, Toleranz und den Objekten, auf denen er liegt. Wird in C3 Mitglied einer Gruppe. Invariante: `on` ist nicht leer, `tol` mindestens die lineare Auflösung. Hergestellt von C2 bzw. aus den Ecken des Sheets. Liegt im Modul Blend der Operationen.

**Größe:** 56 B + 32 B pro Träger (Heap); typisch 2 Träger

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `position` | [Vec3](#vec3) | 24 B | Lage des Punkts. |
| `tol` | f64 | 8 B | Toleranz des Punkts für die Gruppierung. |
| `on` | [SewCarrier](#sewcarrier)[] | 24 B + 32 B pro Element (Heap); typisch 2 Elemente | Wo der Punkt liegt, meist zwei Träger, z. B. eine Edge des Bodys und das Innere eines Sheet-Stücks. |

## SewTable

*class* `SewTable` · Modul `Blend` · Quelle: blend.md

Alle geometrischen Antworten der Phase C von [`World::blend!`](#worldblend) in einer Tabelle, damit jede Frage genau einmal gestellt wird. Invarianten: Die ersten Einträge von `points` sind die Ecken des Sheets mit demselben Index wie `Sheet.corners`, danach folgen die Punkte aus C2; Indizes in `cuts` verweisen auf `points`. `points` und `cuts` füllt C2, `groups` C3. Liegt im Modul Blend der Operationen.

**Größe:** 96 B + 56 B pro Punkt + 360 B pro Schnitt (Heap) + Heap der Gruppen und Geometrie; Längen unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `points` | [SewPoint](#sewpoint)[] | 24 B + 56 B pro Element (Heap); Länge unbegrenzt | Alle Punkte: die Ecken des Sheets (gleicher Index wie `Sheet.corners`), dann die Punkte aus C2. |
| `cuts` | [SewCut](#sewcut)[] | 24 B + 360 B pro Element (Heap); Länge unbegrenzt | Die Schnittkurven aus C2. |
| `groups` | [PointGroups](#pointgroups) | 48 B + Heap wie bei [`PointGroups`](#pointgroups) | Die Gruppen aus C3 über `points` und die vorhandenen Vertices in ihrer Nähe, die bestimmen, welche Punkte ein Vertex werden. |

## Sheet

*class* `Sheet` · Modul `Blend` · Quelle: blend.md

Was Phase B von [`World::blend!`](#worldblend) für eine Runde liefert und Phase C einnäht: alle Stücke aller Ketten mit ihren Randkurven und deren Enden, noch ohne Topologie; bis dahin ist der Body unverändert. Invarianten: Jede Randkurve steht genau einmal in `curves` und wird von benachbarten Stücken geteilt, jede Ecke steht genau einmal in `corners`, die Stücke sind nach Ketten, Edges und Stücken geordnet. Hergestellt von Phase B (B3 bis B6). Liegt im Modul Blend der Operationen.

**Größe:** 72 B + 184 B pro Stück + 272 B pro Kurve + 56 B pro Ecke (Heap), dazu der Heap der Loops und Geometrie; Längen unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `pieces` | [SheetPiece](#sheetpiece)[] | 24 B + 184 B pro Element (Heap); Länge unbegrenzt | Die Stücke jeder Edge (B3) und die Eckflächen (B5), nach Ketten, dann Edges, dann Stücken geordnet. |
| `curves` | [SheetCurve](#sheetcurve)[] | 24 B + 272 B pro Element (Heap); Länge unbegrenzt | Die Randkurven aller Stücke, jede einmal, damit benachbarte Stücke dieselbe Edge bekommen. |
| `corners` | [SheetCorner](#sheetcorner)[] | 24 B + 56 B pro Element (Heap); Länge unbegrenzt | Die Enden der Randkurven, jede Stelle einmal; C1 macht aus jeder einen Vertex. |

## SheetCorner

*class* `SheetCorner` · Modul `Blend` · Quelle: blend.md

Ein Ende von Randkurven des Sheets: Lage, Toleranz und worauf im Body es liegt. C1 macht daraus einen Vertex, bei `CornerOn.Vertex` den vorhandenen, bei `CornerOn.Edge` teilt es die Edge dort. Invarianten: Jede Stelle steht einmal im Sheet; `tol` ist mindestens die lineare Auflösung und deckt die Abweichung der Kurven, die hier enden. Hergestellt von Phase B (B2, B4, B5, B6). Liegt im Modul Blend der Operationen.

**Größe:** 56 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `position` | [Vec3](#vec3) | 24 B | Lage der Ecke im Raum. |
| `tol` | f64 | 8 B | Abweichung der Kurven, die hier enden, mindestens die lineare Auflösung; wird die Toleranz des Vertex. |
| `on` | [CornerOn](#corneron) | 24 B | Worauf im Body die Ecke liegt, damit C1 den vorhandenen Vertex nimmt oder die Edge teilt. |

## SheetCurve

*class* `SheetCurve` · Modul `Blend` · Quelle: blend.md

Eine Randkurve des Sheets mit ihrem Parameterbereich, ihren Ecken, ihrer Toleranz und ihrer Art; wird in C1 eine Edge oder ein Stück einer vorhandenen Edge. Invarianten: Jede Kurve steht einmal im Sheet; `start` und `end` sind beide gesetzt oder bei einer geschlossenen Kurve ohne Ecke beide leer; `tol` ist die größte Abweichung zu ihren PCurves, mindestens die lineare Auflösung. Hergestellt von Phase B beim Teilen der Kontaktkurven an Hinweispunkten, Trägerwechseln und Kreuzungen. Liegt im Modul Blend der Operationen.

**Größe:** 272 B (Heap der Curve und PCurve wie bei [`Curve`](#curve_1) bzw. [`PCurve`](#pcurve_1))

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve_1) | 128 B | Die Kurve im Raum. |
| `t0` | f64 | 8 B | Anfang des Parameterbereichs. |
| `t1` | f64 | 8 B | Ende des Parameterbereichs. |
| `start` | usize? | 16 B | Ecke am Anfang als Index in `Sheet.corners`, leer bei einer geschlossenen Kurve ohne Ecke. |
| `end` | usize? | 16 B | Ecke am Ende als Index in `Sheet.corners`, leer bei einer geschlossenen Kurve ohne Ecke. |
| `tol` | f64 | 8 B | Größte Abweichung zwischen `curve` und ihren PCurves aus den Fits, mindestens die lineare Auflösung; wird die Toleranz der Edge. |
| `kind` | [SheetCurveKind](#sheetcurvekind) | 88 B | Woran die Kurve grenzt; bestimmt, ob sie eine neue Edge, eine vorhandene Edge oder ein Rand ohne Partner wird. |

## SheetCurveKind

*enum* `SheetCurveKind` · Modul `Blend` · Quelle: blend.md

Art einer Randkurve des Sheets: woran sie im Body grenzt. Die Art entscheidet C1 (neue Edge oder vorhandene Edge), C4 (welche Kurven in den Träger eingeprägt werden), C6 (ein Stück an `Free` bleibt nie) und C7 (welche Edges glatt werden). Die Entscheidung, ob eine Kontaktkurve auf einer Kante liegt, fällt einmal in B2. Liegt im Modul Blend der Operationen.

**Größe:** 88 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Contact` | [FaceId](#faceid) support, [PCurve](#pcurve_1) on_support | 80 B | Der Blend berührt das Face `support` tangential entlang der Kurve (Kontaktkurve oder Verbindungskurve einer Eckfläche), `on_support` im Parameter der Curve. |
| `OnEdge` | [EdgeId](#edgeid) edge | 4 B | Die Kurve ist ein Stück einer vorhandenen Edge, an einer Klippenkante oder wo eine Kontaktkurve innerhalb der Toleranz auf einer Kante ihres Trägers liegt. |
| `Cross` | – | 0 B | Querkurve, ein Querschnitt des Blends zwischen zwei Stücken derselben Kette oder zwischen Blend und Eckfläche. |
| `Free` | – | 0 B | Rand ohne Face des Bodys: Ende jenseits einer Kappe oder Gehrung oder Kontaktkurve abseits ihres Trägers; ein Stück daran bleibt nie. |

## SheetLoop

*class* `SheetLoop` · Modul `Blend` · Quelle: blend.md

Ein Rand eines [`SheetPiece`](#sheetpiece) als geschlossene Folge von Durchläufen durch Randkurven, das Gegenstück eines Loops vor der Topologie. Invariante: Die Uses schließen sich in Durchlaufrichtung, das Stück liegt links. C1 macht daraus einen [`LoopSpec`](#loopspec). Hergestellt von Phase B. Liegt im Modul Blend der Operationen.

**Größe:** 24 B + 88 B pro Use (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `uses` | [SheetUse](#sheetuse)[] | 24 B + 88 B pro Element (Heap); Länge unbegrenzt | Die Durchläufe durch die Randkurven in Reihenfolge des Loops. |

## SheetPiece

*class* `SheetPiece` · Modul `Blend` · Quelle: blend.md

Ein Stück des Sheets mit festen Trägern: ein Stück der Blend-Fläche einer Edge zwischen Trägerwechseln bzw. Klippenkanten oder eine Eckfläche. C1 macht daraus ein [`FaceSpec`](#facespec_1), C7 bei Auswahl ein Face. Invarianten: Die Loops laufen so, dass das Stück links liegt, von der Seite seiner Normale gesehen; es hat einen Loop, an einer geschlossenen Kette zwei; `facing` folgt aus der Konvexität (konvex `Outward`, konkav `Inward`, umgeschaltet bei `Blended.normal_reversed`, Eckfläche `Outward`). Hergestellt von B3 und B5. Liegt im Modul Blend der Operationen.

**Größe:** 184 B + 24 B je Loop (Heap) + 88 B je Lane darin; höchstens 2 Loops

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `cell` | [BlendCell](#blendcell) | 8 B | Woraus das Stück stammt, für den Namen im Callback und für Fehler. |
| `surface` | [Surface](#surface_1) | 128 B | Die Fläche: [`BlendSurface`](#blendsurface), ein gefalteter analytischer Typ oder das [`CornerPatch`](#cornerpatch) einer Eckfläche. |
| `facing` | [Facing](#facing) | 1 B | Auf welcher Seite der Normale das Material liegt, aus der Konvexität der Kette. |
| `blend` | [BlendKind](#blendkind) | 16 B | `Section` mit dem Anteil des Querschnitts dieser Edge bzw. `Corner`, wird in C7 an [`World::add_face!`](#worldadd_face) übergeben. |
| `loops` | [SheetLoop](#sheetloop)[] | 24 B + 24 B pro Element (Heap); höchstens 2 Elemente (zwei Ringe an einer geschlossenen Kette) | Der Rand in Durchlaufrichtung als Folge von Randkurven. |

## SheetUse

*value class* `SheetUse` · Modul `Blend` · Quelle: blend.md

Ein Durchlauf eines [`SheetLoop`](#sheetloop) durch eine Randkurve des Sheets, das Gegenstück einer Lane: welche Kurve, in welcher Richtung und mit welcher PCurve auf der Fläche des Stücks. Invariante: `curve` ist ein gültiger Index in `Sheet.curves`, und `pcurve` hat denselben Parameter wie die Curve. Hergestellt von Phase B. Liegt im Modul Blend der Operationen.

**Größe:** 88 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | usize | 8 B | Index der Randkurve in `Sheet.curves`. |
| `direction` | [Direction](#direction) | 1 B | `Along`, wenn der Loop die Curve in Richtung steigender Parameter durchläuft. |
| `pcurve` | [PCurve](#pcurve_1) | 72 B | Die Curve auf der Surface dieses Stücks, im Parameter der Curve; wird in C1 die PCurve der Lane. |

## SweepCell

*enum* `SweepCell` · Modul `Operations` · Quelle: operationen.md

Woraus ein Objekt des Ergebnisses eines Sweeps entsteht: eine Zelle des Produkts aus einem Objekt des Profils und einem Objekt der Leitkurve. [`World::extrude!`](#worldextrude) übergibt sie dem Namens-Callback des Features, damit das Feature den Namen bildet, ohne die Reihenfolge des Anlegens zu kennen. Invariante: Die IDs sind die des Profils, das in derselben World liegt wie das Ergebnis; hergestellt von [`World::extrude!`](#worldextrude). Liegt im Modul `Operations`.

**Größe:** 12 B (größte Variante 8 B, Tag auf 4 B gepolstert)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Side` | [EdgeId](#edgeid) edge | 4 B | Edge des Profils × Edge der Leitkurve: die Seitenfläche der Edge. |
| `Cap` | [FaceId](#faceid) face, [SweepEnd](#sweepend) end | 8 B | Face des Profils × Vertex der Leitkurve: der untere bzw. obere Deckel. |
| `Rail` | [VertexId](#vertexid) vertex | 4 B | Vertex des Profils × Edge der Leitkurve: die Seitenkante des Vertex. |
| `EdgeCopy` | [EdgeId](#edgeid) edge, [SweepEnd](#sweepend) end | 8 B | Edge des Profils × Vertex der Leitkurve: die untere bzw. obere Kopie der Edge. |
| `VertexCopy` | [VertexId](#vertexid) vertex, [SweepEnd](#sweepend) end | 8 B | Vertex des Profils × Vertex der Leitkurve: die untere bzw. obere Kopie des Vertex. |

## SweepEnd

*enum* `SweepEnd` · Modul `Operations` · Quelle: operationen.md

Eines der beiden Enden der Leitkurve eines Sweeps, bei Extrude der zwei Vertices der Strecke. Bezeichnet in [`SweepCell`](#sweepcell) die untere bzw. obere Kopie eines Objekts des Profils und in [`World::add_cap!`](#worldadd_cap) den Deckel. Liegt im Modul `Operations`.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Start` | – | 0 B | Anfang der Leitkurve, bei Extrude das Profil an seiner Stelle. |
| `End` | – | 0 B | Ende der Leitkurve, bei Extrude das Profil um `vector` verschoben. |

## SweepError

*enum* `SweepError` · Modul `Operations` · Quelle: operationen.md

Scheitern von [`World::extrude!`](#worldextrude) und seinen Hilfsmethoden [`World::add_cap!`](#worldadd_cap) und [`World::add_side!`](#worldadd_side). Ein gültiges Feature kann nur `TooShort` auslösen; die übrigen Varianten sind Verletzungen des Vertrags durch den Aufrufer, die ein Feature als Bug behandelt. Liegt im Modul `Operations`.

**Größe:** 24 B (größte Variante 12 B, Tag auf 8 B gepolstert, auf 8 B gerundet)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `NotPlanarSheet` | – | 0 B | Das Profil ist kein Sheet aus genau einem Face auf einer Plane. |
| `TooShort` | f64 height | 8 B | Die Höhe von `vector` über der Ebene liegt unter der Mindestgröße; trägt die gemessene Höhe mit Vorzeichen. |
| `Unnamed` | [SweepCell](#sweepcell) cell | 12 B | Der Namens-Callback hat für ein Face (Seitenfläche oder Deckel) keinen Namen geliefert; trägt die Zelle des Face. |

## World

*extension* `World` · Modul `Blend`, `Imprint`, `Operations` · Quelle: operationen.md, boolean.md, einpraegen.md, blend.md, austausch.md

Extension von [World](#world_2) in der Schicht Operationen.

Die Operationen, die das Feature Extrude braucht, als `!`-Methoden der [`World`](#world_2): `planar_sheet!` baut aus einem Profil ein ebenes Sheet, `extrude!` macht daraus einen Solid, `add_cap!` und `add_side!` sind seine Hilfsmethoden für Deckel und Seitenflächen. Sie bekommen alles als fertige Parameter, kennen weder Feature-Historie noch Referenzen, erfinden keine Namen (die kommen als Parameter oder über einen Callback vom Feature) und schreiben in die Arbeitskopie der World des Features. Liegt im Modul `Operations`.

Der Boolean als `!`-Methode der [`World`](#world_2): Vereinigung, Differenz und Schnitt von Solids, die in derselben World liegen. Faces der Werkzeuge wandern durch Umhängen ins Ergebnis, nichts wird kopiert. Die Bausteine für Gruppieren und Einprägen kommen aus dem Modul `Imprint`.

Die Bausteine des Einprägens als Methoden der [`World`](#world_2), gemeinsam für Boolean und Blend: Edges an den Vertices von Gruppen teilen und Ketten neuer Edges in ein angelegtes oder geplantes Face einfügen. Sie bekommen Edges und Ketten als Daten und wissen nicht, welche Operation sie aufruft. Liegt im Modul `Imprint`.

Extension der [`World`](#world_2) aus der Topologie um die Operation Blend, Verrundung und Fase von Kanten in einem Aufruf. Liegt im Modul Blend der Operationen, damit die Topologie nichts von Blends weiß.

**Methoden:** [add\_cap!](#worldadd_cap) · [add\_side!](#worldadd_side) · [blend!](#worldblend) · [boolean!](#worldboolean) · [extrude!](#worldextrude) · [import\_solids!](#worldimport_solids) · [imprint\_face!](#worldimprint_face) · [imprint\_spec](#worldimprint_spec) · [planar\_sheet!](#worldplanar_sheet) · [split\_edges!](#worldsplit_edges)

### World::add\_cap!

```
def add_cap!(ShellId shell, FaceId face, SweepEnd end, bool reversed) -> Result<(), SweepError>
```

**Eingabe:**

- `shell` ([ShellId](#shellid)): Die Shell des neuen Solids, in die der Deckel kommt.
- `face` ([FaceId](#faceid)): Das Face des Profils, das kopiert wird.
- `end` ([SweepEnd](#sweepend)): Welcher Deckel: unten (`Start`) oder oben (`End`).
- `reversed` (bool): Ob der Deckel gegenüber dem Profil umgedreht wird.

**Ausgabe:** Result&lt;(), [SweepError](#sweeperror)&gt;: Nichts oder `Unnamed`, wenn der Callback keinen Namen liefert.

Hilfsmethode von [`World::extrude!`](#worldextrude) (schreibend, `!`): legt die Kopie des Face des Profils unten bzw. oben in `shell` an, mit dem Namen, den der Callback für `Cap(face, end)` liefert, sonst `Unnamed`. Surface ist die Plane des Profils bzw. die um `vector` verschobene Plane; die Loops bestehen aus den kopierten Edges, die PCurves sind die der Lanes des Profils, weil eine Verschiebung die Parametrisierung einer Plane nicht ändert.

Bei `reversed` wird wie bei `reverse_shell!` `facing` umgeschaltet, die Reihenfolge jedes Loops umgedreht und die `direction` jeder Lane umgeschaltet. [`World::extrude!`](#worldextrude) dreht den Deckel um, der gegenüber von `vector` liegt (`Start` bei `up`, sonst `End`), weil das Material zwischen den Deckeln liegt.

**Ruft auf:** [SurfaceEval::transformed](#surfaceevaltransformed), [World::add\_face!](#worldadd_face)

### World::add\_side!

```
def add_side!(ShellId shell, LaneId lane, bool up, Vec3 vector) -> Result<(), SweepError>
```

**Eingabe:**

- `shell` ([ShellId](#shellid)): Die Shell des neuen Solids.
- `lane` ([LaneId](#laneid)): Die Lane des Profils, deren Edge die Seitenfläche erzeugt.
- `up` (bool): Ob `vector` zur Seite der Normale des Profils zeigt.
- `vector` ([Vec3](#vec3)): Der Vektor der Extrusion.

**Ausgabe:** Result&lt;(), [SweepError](#sweeperror)&gt;: Nichts oder `Unnamed`, wenn der Callback keinen Namen liefert.

Hilfsmethode von [`World::extrude!`](#worldextrude) (schreibend, `!`): legt die Seitenfläche der Edge e der Lane an, mit dem Namen, den der Callback für `Side(e)` liefert, sonst `Unnamed`. Die Surface und die PCurves ihrer Ränder liefert `e.curve.extrude(vector, tol der Edge)` als [`Extruded`](#extruded). Die untere Kopie läuft in Richtung der Lane, wenn `up`, sonst umgekehrt, die obere gegen die untere.

Der Loop besteht aus vier Lanes: untere Kopie mit `extruded.start`, Seitenkante am Ende der unteren Kopie `Along` mit `extruded.side(t_b)`, obere Kopie mit `extruded.end`, Seitenkante am Anfang `Against` mit `extruded.side(t_a)`. Bei einer Ring-Edge sind es zwei Loops aus unterer und oberer Kopie. `facing` ist `Outward`, wenn `(lane.direction == Along) == up`, sonst `Inward`, umgeschaltet bei `extruded.normal_reversed`. Vor dem Anlegen werden die PCurves mit `align_loop` ausgerichtet; bei einer Plane ohne Wirkung, bei einem Cylinder aus einem Bogen normiert es den Anfang.

**Ruft auf:** [Curve::extrude](#curveextrude), [Extruded::side](#extrudedside), [Surface::align\_loop](#surfacealign_loop), [World::add\_face!](#worldadd_face)

### World::blend!

```
def blend!(BodyId body, BlendChainSpec chains[], BlendOptions options, Fn(BlendCell) -> Name? name) -> Result<BlendResult, BlendError>
```

**Eingabe:**

- `body` ([BodyId](#bodyid)): Der Body, dessen Edges verrundet bzw. gefast werden; er bleibt derselbe Body mit derselben ID und demselben Namen.
- `chains` ([BlendChainSpec](#blendchainspec)[]): Die Ketten mit ihren Edges und Querschnitten; Ketten, die sich tangential ineinander fortsetzen, werden vereinigt.
- `options` ([BlendOptions](#blendoptions)): Fortsetzung der Ketten, Eckbehandlung, Reihenfolge der Runden, Auflösung von Überläufen, Setbacks und Klippenkanten.
- `name` (Fn([BlendCell](#blendcell)) -&gt; [Name](#name)?): Callback, der in C7 für jedes neue Face den Namen zu seiner [`BlendCell`](#blendcell) liefert; leer führt zu `Unnamed`.

**Ausgabe:** Result&lt;[BlendResult](#blendresult), [BlendError](#blenderror)&gt;: Die neuen Faces in fester Reihenfolge, oder die Ursache und Stelle des Scheiterns.

Verrundet bzw. fast alle Ketten gemeinsam: Für jede Kette wird ein Sheet gebaut und direkt in den Body eingenäht, mit denselben Bausteinen wie der Boolean, aber ohne ihn. Braucht exklusiven Zugriff auf die World (`!`), schreibt in eine Arbeitskopie und ändert den Body ganz oder gar nicht. Phase A (lesend) prüft jede Edge auf zwei Lanes verschiedener Faces, misst die Öffnung mit [`EdgeRef::convexity`](#edgerefconvexity) an `CONVEXITY_SAMPLES` Stützstellen, findet Auslaufpunkte, prüft das Minimum jedes Verlaufs gegen die Mindestgröße, bildet und vereinigt die Ketten (mit `propagate` tangential fortgesetzt), klassifiziert die Vertices als Auslauf, Ende, Ecke, Gehrung oder gemischt und legt bei gemischter Konvexität nach `order` zwei Runden fest; die zweite Runde bildet ihre Ketten aus den überlebenden Stücken der Edges der Spezifikation neu.

Phase B (lesend, je Kette unabhängig) baut je Edge mit [`Surface::blend`](#surfaceblend) die Blend-Fläche mit Kontakt- und Querkurven, setzt die Seite der Mitte jedes Trägers aus Öffnung und `facing`, verfolgt die Kontaktkurven mit [`FaceRef::crossings`](#facerefcrossings) gegen die Loops der Träger, löst Trägerwechsel, Überläufe (Klippenkante oder Kerbe nach `overflow`), Enden (bis `BLEND_EXTENSION_LIMIT` Streifenbreiten über das Kettenende) und Eckflächen (Kugel oder [`CornerPatch::new`](#cornerpatchnew) mit Setbacks plus `SETBACK_MARGIN`) auf und gleicht zuletzt die Kontaktkurven aller Ketten je Träger ab; Ergebnis ist das [`Sheet`](#sheet). Phase C näht es ein: C1 legt Ecken und Randkurven als Vertices und Edges an und die Stücke als [`FaceSpec`](#facespec_1), C2 stellt alle Schnitte (Ereignisse, Sheet × Face, Kreuzungen, Sheet × Sheet) genau einmal in die [`SewTable`](#sewtable), C3 gruppiert die Punkte mit [`PointGroups::new`](#pointgroupsnew), C4 teilt Edges, prägt die Träger mit [`World::imprint_face!`](#worldimprint_face) ein und bestimmt die Streifen, C5 kürzt oder verlängert kreuzende Flächen mit [`World::reroute_loop!`](#worldreroute_loop) bis zum Sheet, C6 teilt die Stücke mit [`World::imprint_spec`](#worldimprint_spec) und wählt die bleibenden kombinatorisch (jede Edge genau zwei Lanes), C7 löscht die verlorenen Faces, legt die Stücke mit [`World::add_face!`](#worldadd_face) an, entfernt übrige Edges und setzt Kontaktkurven glatt. Phase D prüft jede Runde mit `check_topology`, in der Entwicklung mit `deep_check`.

Vorbedingung: `body` lebt in der World, und die Edges der Ketten gehören zu ihm. Scheitert als Ganzes mit einer Variante von [`BlendError`](#blenderror), die Ursache und Stelle nennt, z. B. `SmoothEdge` oder `CannotRunOut` in A, `TooBig`, `Overflow` oder `NoCap` in B, `Unclosed`, `Breakthrough` oder `NotManifold` in C und `Unnamed`, wenn `name` für eine [`BlendCell`](#blendcell) keinen Namen liefert. Kosten laut Doku: C1 O(Kurven + Ecken), C5 je kreuzende Fläche O(Lanes) mit einem [`FaceRef::classify_against`](#facerefclassify_against) je Weg und einem [`World::reroute_loop!`](#worldreroute_loop) je Lücke, C6 O(Stücke + Edges).

**Ruft auf:** [EdgeRef::convexity](#edgerefconvexity), [Law::min](#lawmin), [BlendSection::restricted](#blendsectionrestricted), [Surface::blend](#surfaceblend), [Blended::contact](#blendedcontact), [Blended::cross](#blendedcross), [FaceRef::crossings](#facerefcrossings), [CornerPatch::new](#cornerpatchnew), [World::add\_vertex!](#worldadd_vertex), [World::split\_edges!](#worldsplit_edges), [World::add\_edge!](#worldadd_edge), [Surface::align\_loop](#surfacealign_loop), [FaceSpecRef::uv\_box](#facespecrefuv_box), [SurfaceEval::box](#surfaceevalbox), [FaceRef::box](#facerefbox), [EdgeRef::box](#edgerefbox), [VertexRef::box](#vertexrefbox), [CurveEval::box](#curveevalbox), [BoxTree::new](#boxtreenew), [VertexRef::on\_face](#vertexrefon_face), [EdgeRef::intersect\_face](#edgerefintersect_face), [Curve::intersect\_surface](#curveintersect_surface), [FaceRef::classify](#facerefclassify), [FaceRef::uv\_box](#facerefuv_box), [Surface::intersect](#surfaceintersect), [Curve::intersect\_curve](#curveintersect_curve), [FaceRef::intersect](#facerefintersect), [PointGroups::new](#pointgroupsnew), [World::merge\_vertices!](#worldmerge_vertices), [VertexMut::set\_tol!](#vertexmutset_tol), [FaceSpec::with\_pieces](#facespecwith_pieces), [World::imprint\_face!](#worldimprint_face), [FaceRef::classify\_against](#facerefclassify_against), [World::reroute\_loop!](#worldreroute_loop), [World::imprint\_spec](#worldimprint_spec), [World::remove\_face!](#worldremove_face), [World::add\_face!](#worldadd_face), [World::remove\_edge!](#worldremove_edge), [EdgeMut::set\_smooth!](#edgemutset_smooth), [World::regroup\_shells!](#worldregroup_shells), [World::check\_topology](#worldcheck_topology), [World::deep\_check](#worlddeep_check)

### World::boolean!

```
def boolean!(BodyId target, BodyId tools[], BoolOp op) -> Result<BooleanResult, BooleanError>
```

**Eingabe:**

- `target` ([BodyId](#bodyid)): Das Ziel, ein Solid in dieser World; behält seine ID und seinen Namen, wenn ein Stück von ihm übrig bleibt.
- `tools` ([BodyId](#bodyid)[]): Die Werkzeuge, Solids in derselben World; sie werden verbraucht und nacheinander in dieser Reihenfolge verarbeitet.
- `op` ([BoolOp](#boolop)): Vereinigung, Differenz oder Schnitt.

**Ausgabe:** Result&lt;[BooleanResult](#booleanresult), [BooleanError](#booleanerror)&gt;: Die übrigen Bodies (keiner, einer oder mehrere) und je Werkzeug die Überlappung, oder das Scheitern.

Führt den Boolean in der World aus (schreibend, `!`), Werkzeug für Werkzeug gegen alle Bodies, die das vorige übrig gelassen hat, in acht Phasen: 1 Vorsortieren (Boxen aller Vertices, Edges und Faces, die des kleineren Operanden in einen [`BoxTree`](#boxtree), Kandidatenpaare nach Art und IDs sortiert); 2 Ereignisse (Vertex–Vertex bis Edge–Face, parallel, jede Stelle mit genau einer Quelle, dazu aufliegende Abschnitte); 3 Schnittkurven (Face–Face, erst Test auf aufliegende Faces, dann Schnitt mit den Ereignissen als Hinweispunkten und den Abschnitten als bekannten Ästen); 4 Gruppieren aller Punkte mit [`PointGroups::new`](#pointgroupsnew) (Ziel `owner` 0, Werkzeug 1); 5 Einprägen jedes Operanden für sich (Vertices, `split_edges!`, Schnitt-Edges, Abschnitte, `imprint_face!`); 6 Klassifizieren der Gebiete lokal an den Schnitt-Edges mit `inward` und Konvexität, sonst mit Punkt im Body am inneren Punkt, und Weitergabe über die alten Edges; 7 Zusammenbauen (Auswahl nach `op`, Werkzeug-Stücke bei `Subtract` umdrehen, Vertices und Edges der Gegenstücke vereinigen, Faces umhängen, Shells neu gruppieren, äußere Shells und Hohlräume geometrisch zuordnen, glatte Schnitt-Edges markieren, Berührungen prüfen); 8 `check_topology`. Alle geometrischen Antworten der Phasen 1 bis 4 stehen in einer [`IntersectionTable`](#intersectiontable), jede Frage wird nur einmal gestellt, und die Ergebnisse hängen nicht von Threads ab.

Vorbedingungen: Alle Operanden sind Solids in dieser World. Ergebnis: Das Ziel behält ID und Namen, wenn ein Stück mit Faces des Ziels übrig bleibt; weitere Stücke heißen nach dem ersten Operanden (Ziel, dann `tools`), von dem sie Faces enthalten. Alle Face-Stücke tragen den Namen ihres Originals, neue Edges und Vertices bekommen ihre Namen am Ende des Features; der Boolean braucht keinen Namens-Callback. Benachbarte Faces auf derselben Surface werden nicht vereinigt.

Scheitern ([`BooleanError`](#booleanerror), abhängig vom Modell, keine Bugs): offener Operand, zu große Toleranz oder zwei Vertices desselben Operanden in einer Gruppe (aus [`GroupError`](#grouperror)), Edges mit mehr als zwei Lanes oder Berührungen ohne gemeinsame Edge im selben Body, ein Schnitt, der nicht konvergiert oder aufliegende Surfaces ohne Edges am Rand findet. Ein leeres Ergebnis ist kein Fehler. Kosten (geschätzt, 16 Kerne): ein kleines Werkzeug gegen 20.000 Faces etwa 5 ms, 20.000 gegen 20.000 Faces etwa 60 ms, davon die verfolgten Schnitte in Phase 3 der teuerste Teil.

**Ruft auf:** [VertexRef::box](#vertexrefbox), [EdgeRef::box](#edgerefbox), [FaceRef::box](#facerefbox), [BoxTree::new](#boxtreenew), [BoxTree::query](#boxtreequery), [VertexRef::on\_edge](#vertexrefon_edge), [EdgeRef::intersect\_edge](#edgerefintersect_edge), [VertexRef::on\_face](#vertexrefon_face), [EdgeRef::intersect\_face](#edgerefintersect_face), [FaceRef::coincidence](#facerefcoincidence), [FaceRef::intersect](#facerefintersect), [PointGroups::new](#pointgroupsnew), [World::add\_vertex!](#worldadd_vertex), [World::split\_edges!](#worldsplit_edges), [World::add\_edge!](#worldadd_edge), [World::imprint\_face!](#worldimprint_face), [LaneRef::inward](#lanerefinward), [EdgeRef::convexity](#edgerefconvexity), [FaceIndex::new](#faceindexnew), [FaceRef::inner\_point](#facerefinner_point), [BodyRef::classify](#bodyrefclassify), [World::remove\_face!](#worldremove_face), [World::reverse\_shell!](#worldreverse_shell), [World::merge\_vertices!](#worldmerge_vertices), [World::merge\_edges!](#worldmerge_edges), [World::move\_face!](#worldmove_face), [World::regroup\_shells!](#worldregroup_shells), [World::add\_body!](#worldadd_body), [World::move\_shell!](#worldmove_shell), [World::set\_outer\_shell!](#worldset_outer_shell), [World::remove\_body!](#worldremove_body), [VertexMut::set\_tol!](#vertexmutset_tol), [EdgeMut::set\_tol!](#edgemutset_tol), [EdgeMut::set\_smooth!](#edgemutset_smooth), [World::check\_topology](#worldcheck_topology)

### World::extrude!

```
def extrude!(BodyId profile, Vec3 vector, Name body, Fn(SweepCell) -> Name? name) -> Result<BodyId, SweepError>
```

**Eingabe:**

- `profile` ([BodyId](#bodyid)): Ein Sheet aus genau einem Face auf einer Plane, z. B. aus [`World::planar_sheet!`](#worldplanar_sheet); bleibt unverändert.
- `vector` ([Vec3](#vec3)): Der Vektor, um den das Profil gesweept wird; darf nicht in der Ebene des Profils liegen.
- `body` ([Name](#name)): Der Name des neuen Solids.
- `name` (Fn([SweepCell](#sweepcell)) -&gt; [Name](#name)?): Callback des Features, der zu jeder Zelle des Produkts den Namen liefert; für Faces muss er einen liefern, für Edges und Vertices heißt leer: implizit.

**Ausgabe:** Result&lt;[BodyId](#bodyid), [SweepError](#sweeperror)&gt;: Die ID des neuen Solids in derselben World oder das Scheitern.

Sweept das ebene Profil entlang `vector` zu einem neuen Solid in derselben World (schreibend, `!`). Jedes Objekt des Ergebnisses ist eine Zelle des Produkts aus Profil und Leitkurve ([`SweepCell`](#sweepcell)) und wird direkt mit den Verbindungen angelegt, die daraus folgen, ohne zu suchen. Schritte: das eine Face des Profils bestimmen (sonst `NotPlanarSheet`), Edges, Vertices und Lanes über seine Loops sammeln; die Höhe als `vector` · Normale des Face messen (unter der Mindestgröße `TooShort`), `up` ist ihr Vorzeichen; Body und Shell anlegen; für jeden Vertex eine untere und eine um `vector` verschobene obere Kopie, für jede Edge eine untere Kopie mit derselben Curve und eine obere mit der verschobenen; für jeden Vertex eine Seitenkante als Line in Richtung `vector` mit der Toleranz des Vertex, die mit `set_smooth!` als glatt markiert wird, wenn die beiden Edges des Profils dort tangential anschließen (Winkel mal Länge der kürzeren höchstens die Toleranz des Vertex); dann die beiden Deckel mit `add_cap!` (der gegenüber von `vector` umgedreht) und eine Seitenfläche pro Lane mit `add_side!`.

Entscheidungen mit Toleranz gibt es nur zwei: auf welcher Seite des Profils `vector` liegt und je Vertex, ob seine Seitenkante glatt ist. Alles Weitere, die Orientierung der Deckel, der Lanes und das `facing` der Seitenflächen, folgt kombinatorisch. Der untere Deckel teilt alle Geometrie mit dem Profil, beide Deckel verwenden dieselben PCurves. Das Ergebnis ist ohne weitere Prüfung gültig, wenn das Profil gültig ist; `check_topology` am Ende des Features prüft trotzdem.

Scheitern: `NotPlanarSheet` und `Unnamed` sind Verletzungen des Vertrags durch den Aufrufer, `TooShort` kann ein gültiges Feature auslösen. Kosten proportional zur Größe des Profils.

**Ruft auf:** [World::face](#worldface), [FaceRef::normal](#facerefnormal), [Vec3::dot](#vec3dot), [World::add\_body!](#worldadd_body), [World::add\_shell!](#worldadd_shell), [World::add\_vertex!](#worldadd_vertex), [Transform::apply\_point](#transformapply_point), [World::add\_edge!](#worldadd_edge), [CurveEval::transformed](#curveevaltransformed), [Vec3::length](#vec3length), [World::edge\_mut!](#worldedge_mut), [EdgeMut::set\_smooth!](#edgemutset_smooth), [World::add\_cap!](#worldadd_cap), [World::add\_side!](#worldadd_side)

### World::import\_solids!

```
def import_solids!(BoundarySpec spec, Fn(ImportCell) -> Name? name) -> Result<BodyId[], ImportError>
```

**Eingabe:**

- `spec` ([BoundarySpec](#boundaryspec)): Die Solids, wie eine Datei sie beschreibt.
- `name` (Fn([ImportCell](#importcell)) -&gt; [Name](#name)?): Callback, der zu jedem Objekt der Beschreibung den Namen liefert; für Bodies und Faces muss er einen liefern.

**Ausgabe:** Result&lt;[BodyId](#bodyid)[], [ImportError](#importerror)&gt;: Die neuen Solids in der Reihenfolge der Beschreibung, oder das Scheitern.

Baut die Solids und ergänzt, was eine Datei nicht mitbringt: die Bereiche der Edges aus der Projektion ihrer Vertices auf die Curve, die PCurves (exakt in einer Plane, sonst angepasst), die Orientierung der Shells (eine Shell, die falsch herum zeigt, wird als Ganzes umgedreht) und die Toleranzen von Edges und Vertices aus ihrer gemessenen Abweichung. Über `MAX_LOCAL_TOL` scheitert der Import. Kosten: eine Projektion pro Vertex einer Edge und eine Anpassung pro Lane auf einer gekrümmten Surface.

**Ruft auf:** [World::add\_body!](#worldadd_body), [World::add\_shell!](#worldadd_shell), [World::add\_vertex!](#worldadd_vertex), [World::add\_edge!](#worldadd_edge), ShellRef::points\_outward

### World::imprint\_face!

```
def imprint_face!(FaceId face, ImprintEdge edges[]) -> FaceId[]
```

**Eingabe:**

- `face` ([FaceId](#faceid)): Das angelegte Face, in das eingefügt wird.
- `edges` ([ImprintEdge](#imprintedge)[]): Die neuen Edges mit ihren PCurves auf diesem Face.

**Ausgabe:** [FaceId](#faceid)[]: Die Stücke des Face, `face` zuerst, die übrigen in der Reihenfolge ihrer Entstehung.

Fügt alle `edges` in das Face ein (schreibend, `!`), über [`ImprintTarget`](#imprinttarget) mit den Methoden der World. Schritte: Ketten bilden (Knoten sind Vertices auf einem Loop des Face oder mit nicht genau zwei der edges; eine Kette ist ein Weg zwischen zwei Knoten oder ein Kreis ohne Knoten, nummeriert nach der kleinsten Edge-ID); einfügen, solange Ketten übrig sind, zuerst Ketten zwischen zwei verschiedenen Loops mit `join!`, dann Ketten mit beiden Enden auf demselben Loop mit `split!`, dann geschlossene Ketten mit `cut_ring!`, und bei einem Netz ohne Kontakt zum Loop zuerst ein Ring aus den am stärksten links abbiegenden Ketten; die Ansatzstelle an einem mehrfach vorkommenden Vertex über den Winkel der Tangente in (u, v) zwischen beginnender und umgekehrter endender Lane (bei Gleichstand die Krümmung); welche Loops ins neue Stück fallen und in welchem Stück eine übrige Kette liegt, mit `classify_against` an der Mitte der ersten Lane bzw. Edge.

Vorbedingungen: Die edges treffen einander und die Lanes des Face nur in Vertices und liegen im Face; ihre PCurves schließen an den Vertices stetig an, auf periodischen Surfaces um Vielfache der Periode verschoben. Danach hat jede Edge so viele Lanes im Face, wie sie Seiten im Face hat. Scheitern gibt es nicht: Eine Kette, die einen Loop ohne Vertex kreuzt, oder ein `Boundary` im Test ist ein Bug des Aufrufers.

Kosten: bei k Ketten und L Lanes O(k · (k + Loops) · L) für die Tests, meist eine bis drei Ketten; das Bilden der Ketten ist O(Edges). Allokationen: der Graph der Ketten einmal, dazu die neuen Loops und Lanes der Topologie.

**Ruft auf:** [ImprintTarget::piece\_count](#imprinttargetpiece_count), [ImprintTarget::piece](#imprinttargetpiece), [ImprintTarget::join!](#imprinttargetjoin), [ImprintTarget::split!](#imprinttargetsplit), [ImprintTarget::cut\_ring!](#imprinttargetcut_ring), [World::join\_loops!](#worldjoin_loops), [World::split\_face!](#worldsplit_face), [World::cut\_ring!](#worldcut_ring), [FaceRef::spec\_uv\_tangent](#facerefspec_uv_tangent), [FaceSource::uv\_tangent](#facesourceuv_tangent), [FaceRef::classify\_against](#facerefclassify_against)

### World::imprint\_spec

```
def imprint_spec(FaceSpec face, ImprintEdge edges[]) -> FaceSpec[]
```

**Eingabe:**

- `face` ([FaceSpec](#facespec_1)): Das geplante Face, das noch nicht angelegt ist.
- `edges` ([ImprintEdge](#imprintedge)[]): Die neuen Edges mit ihren PCurves auf der Surface des geplanten Face.

**Ausgabe:** [FaceSpec](#facespec_1)[]: Die Stücke als geplante Faces, das ursprüngliche zuerst, die übrigen in der Reihenfolge ihrer Entstehung.

Derselbe Ablauf wie [`World::imprint_face!`](#worldimprint_face) für ein Face, das noch nicht angelegt ist, über [`ImprintTarget`](#imprinttarget) mit den Methoden von [`FaceSpec`](#facespec_1) statt denen der World. Die World wird nur gelesen, für die Edges, auf die die Lanes verweisen. Gebraucht vom Blend für die Sheet-Stücke, die erst nach der Auswahl angelegt werden.

Vorbedingungen, Kosten und das Fehlen von Scheitern wie bei [`World::imprint_face!`](#worldimprint_face); statt neuer Loops und Lanes in der Arena allokiert es die neuen FaceSpecs.

**Ruft auf:** [ImprintTarget::piece\_count](#imprinttargetpiece_count), [ImprintTarget::piece](#imprinttargetpiece), [ImprintTarget::join!](#imprinttargetjoin), [ImprintTarget::split!](#imprinttargetsplit), [ImprintTarget::cut\_ring!](#imprinttargetcut_ring), [FaceSpec::join\_loops](#facespecjoin_loops), [FaceSpec::split](#facespecsplit), [FaceSpec::cut\_ring](#facespeccut_ring), [FaceSpecRef::spec\_uv\_tangent](#facespecrefspec_uv_tangent), [FaceSource::uv\_tangent](#facesourceuv_tangent), [FaceRef::classify\_against](#facerefclassify_against)

### World::planar\_sheet!

```
def planar_sheet!(Plane plane, ProfileLoop loops[], Name face, Name body) -> Result<BodyId, ProfileError>
```

**Eingabe:**

- `plane` ([Plane](#plane)): Die Ebene des Profils; wird die Surface des Face.
- `loops` ([ProfileLoop](#profileloop)[]): Die Loops des Profils mit Segmenten und Ecken, sich nicht schneidend und richtig verschachtelt.
- `face` ([Name](#name)): Der Name des einen Face des Sheets.
- `body` ([Name](#name)): Der Name des Sheet-Bodys.

**Ausgabe:** Result&lt;[BodyId](#bodyid), [ProfileError](#profileerror)&gt;: Die ID des neuen Sheet-Bodys oder `GapAtCorner`.

Legt in der World (schreibend, `!`) einen Sheet-Body aus einem einzigen Face auf `plane` mit den gegebenen Loops an. Schritte: Zuerst wird jede Ecke geprüft, ob die angrenzenden Enden der Segmente (je nach `direction` `curve(t1)` bzw. `curve(t0)`) höchstens die lineare Auflösung von `corners[i]` entfernt liegen, sonst `GapAtCorner`. Dann entstehen ein Body (Sheet, Name `body`), eine Shell, ein Vertex pro Ecke mit dem Point aus `corners` und eine Edge pro Segment mit dessen Curve, Bereich und Name, deren `start` und `end` je nach `direction` vertauscht sind; ein Loop ohne Ecken ergibt eine Ring-Edge. Zuletzt das Face mit Surface `plane`, `facing` `Outward` und Name `face`; jede Lane hat die `direction` ihres Segments und als PCurve `curve.on_plane(plane)`.

Vorbedingung: Die Loops schneiden sich nicht und sind richtig verschachtelt; das wird nicht geprüft, sondern vom Aufrufer garantiert, z. B. weil die Loops der Rand einer Region eines Sketches sind. Aufeinanderfolgende Segmente teilen sich ihren Vertex durch die übergebene Ecke, ohne Entscheidung mit Toleranz.

Das Sheet ist ein Zwischenergebnis, das nie in einen Zustand gelangt: Es transportiert die Namen der Sketch-Entities an seinen Edges bis zu [`World::extrude!`](#worldextrude) und wird danach vom Feature mit [`World::remove_body!`](#worldremove_body) gelöscht. Deshalb dürfen mehrere Edges denselben Namen tragen.

**Ruft auf:** [CurveEval::eval](#curveevaleval), [Vec3::dist](#vec3dist), [World::add\_body!](#worldadd_body), [World::add\_shell!](#worldadd_shell), [World::add\_vertex!](#worldadd_vertex), [World::add\_edge!](#worldadd_edge), [Curve::on\_plane](#curveon_plane), [World::add\_face!](#worldadd_face)

### World::split\_edges!

```
def split_edges!(EdgeSplit splits[]) -> EdgePieces[]
```

**Eingabe:**

- `splits` ([EdgeSplit](#edgesplit)[]): Die Stellen, an denen geteilt wird, beliebig vieler Edges.

**Ausgabe:** [EdgePieces](#edgepieces)[]: Je geteilte Edge ihre Stücke, nach der ID der Edge sortiert.

Teilt in der World (schreibend, `!`) jede Edge an allen ihren Stellen. Für jede Edge: Stellen, deren Vertex schon `start` oder `end` ist, fallen weg, Stellen mit demselben Vertex zählen einmal mit dem kleinsten t; die übrigen werden nach t sortiert. Eine Ring-Edge wird an der ersten Stelle mit `split_edge!` zu einer geschlossenen Edge über [t, t + (t1 − t0)], die übrigen Parameter werden in diesen Bereich verschoben und neu sortiert. Dann `split_edge!` von hinten nach vorn an jeder Stelle, damit die Edge mit ihrer ID das Stück am Anfang bleibt und jede Stelle im Bereich der gerade geteilten Edge liegt. Die Lanes angelegter Faces führt `split_edge!` selbst nach.

Vorbedingungen: Jede Stelle liegt im Bereich ihrer Edge (t0 < t < t1, bei einer Ring-Edge irgendwo); zwei Stellen derselben Edge mit verschiedenen Vertices haben verschiedene t. Kein Scheitern. Kosten: O(s log s) für das Sortieren der s Stellen und ein `split_edge!` pro Stelle mit etwa zehn Schreibvorgängen in der Arena (etwa 5 µs).

**Ruft auf:** [World::split\_edge!](#worldsplit_edge)

# Auswertung

Lesende Auswertungen von Bodies: Tessellierung, Boxen, Massen, Prüfung. Öffentlich.

[BodyRef](#bodyref) · [EdgeRef](#edgeref) · [FaceMesh](#facemesh) · [FaceRef](#faceref) · [MassProperties](#massproperties) · [MeshEdge](#meshedge) · [MeshQuality](#meshquality) · [MeshVertex](#meshvertex) · [Tessellation](#tessellation) · [TracedWorld](#tracedworld) · [VertexRef](#vertexref) · [World](#world_1)

## BodyRef

*extension* `BodyRef` · Modul `Analysis` · Quelle: auswertung.md

Extension von [BodyRef](#bodyref_2) in der Schicht Auswertung.

Methoden der Auswertung am lesenden Handle [`BodyRef`](#bodyref_2): Bounding Box, Massen und Oberfläche eines Bodys. Sie lesen nur; Summen über Faces werden pro Face parallel in einen Platz geschrieben und in fester Reihenfolge der FaceIds summiert. Liegt im Modul `Analysis`.

**Methoden:** [area](#bodyrefarea) · [box](#bodyrefbox) · [mass\_properties](#bodyrefmass_properties)

### BodyRef::area

```
def area(f64 target) -> Result<f64, SolveError>
```

**Eingabe:**

- `target` (f64): Angefragte Genauigkeit der Oberfläche.

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Die Oberfläche in mm², oder das Scheitern der Quadratur.

Oberfläche des Bodys, für Sheets und Solids. Ebenso wie [`BodyRef::mass_properties`](#bodyrefmass_properties): Gauß-Quadratur über die exakte Surface auf den Dreiecken der Triangulierung im (u, v)-Raum, geteilt bis zum Anteil an target, summiert in fester Reihenfolge der FaceIds.

Scheitert mit [`SolveError`](#solveerror), wenn die Quadratur nicht konvergiert.

**Ruft auf:** [Quadrature::integrate\_triangle](#quadratureintegrate_triangle)

### BodyRef::box

```
def box(Transform frame) -> Box3
```

**Eingabe:**

- `frame` ([Transform](#transform)): Koordinatensystem der Box.

**Ausgabe:** [Box3](#box3): Konservative Box des Bodys in frame.

Vereinigung der Boxen aller Faces des Bodys ([`FaceRef::box`](#facerefbox)). Kosten O(Faces × Lanes pro Face).

**Ruft auf:** [FaceRef::box](#facerefbox), [Box3::union](#box3union)

### BodyRef::mass\_properties

```
def mass_properties(f64 target) -> Result<MassProperties, SolveError>
```

**Eingabe:**

- `target` (f64): Angefragte Genauigkeit des Ergebnisses, auf die Faces nach ihrem Anteil verteilt.

**Ausgabe:** Result&lt;[MassProperties](#massproperties), [SolveError](#solveerror)&gt;: Volumen, Schwerpunkt und Trägheitstensor, oder das Scheitern der Quadratur.

Vorbedingung: Der Body ist ein Solid (ein Sheet ist ein Bug).

Oberflächenintegrale über den Divergenzsatz, Face für Face: Auf den Dreiecken der Triangulierung des Face im (u, v)-Raum (Schritt 3 der Tessellierung, ohne Verfeinerung nach chord) wird mit Gauß-Quadratur über die exakte Surface integriert ([`Quadrature::integrate_triangle`](#quadratureintegrate_triangle)), nicht über die flachen Dreiecke; Dreiecke werden geteilt, bis ihr Fehlerbeitrag unter ihrem Anteil an target liegt. Die Summe läuft über die Faces in fester Reihenfolge der FaceIds, pro Face parallel gerechnet.

Scheitert mit [`SolveError`](#solveerror), wenn die Quadratur nicht konvergiert. Ebene Faces exakt zu integrieren ist eine spätere Abkürzung, die das Ergebnis innerhalb von target nicht ändert.

**Ruft auf:** [Quadrature::integrate\_triangle](#quadratureintegrate_triangle)

## EdgeRef

*extension* `EdgeRef` · Modul `Analysis` · Quelle: auswertung.md

Extension von [EdgeRef](#edgeref_3) in der Schicht Auswertung.

Methoden der Auswertung am lesenden Handle [`EdgeRef`](#edgeref_3): die konservative Bounding Box einer Edge für Naming, Boolean und Suchbereiche. Liegt im Modul `Analysis`.

**Methoden:** [box](#edgerefbox)

### EdgeRef::box

```
def box(Transform frame) -> Box3
```

**Eingabe:**

- `frame` ([Transform](#transform)): Koordinatensystem, in dem die Box achsenparallel ist.

**Ausgabe:** [Box3](#box3): Konservative Box der Edge in frame.

Wie [`FaceRef::box`](#facerefbox): [`CurveEval::box`](#curveevalbox) der Curve der Edge über [t0, t1], deren acht Ecken mit frame transformiert und umschlossen. Deterministisch, weil die Box nur von den gespeicherten Daten abhängt; nicht eng.

**Ruft auf:** [CurveEval::box](#curveevalbox), [Transform::apply\_point](#transformapply_point), [Box3::union](#box3union)

## FaceMesh

*class* `FaceMesh` · Modul `Analysis` · Quelle: auswertung.md

Das Dreiecksnetz eines Face mit seinem Rand und seinen Ecken, so dass die Anwendung pickt und ohne Kenntnis der Geometrie-Typen selbst verfeinern kann. Ein Netz pro Face statt pro Body, damit [`Tessellation::updated`](#tessellationupdated) ein Face austauschen kann und eine scharfe Kante auf jeder Seite ihre eigene Normale hat. Invarianten: `points`, `normals` und `uvs` sind gleich lang; `triangles` hat eine durch drei teilbare Länge mit Indizes in `points`, gegen den Uhrzeigersinn von außen gesehen; die Indizes sind lokal zum Netz. Hergestellt von [`Tessellation::new`](#tessellationnew) bzw. [`Tessellation::updated`](#tessellationupdated). Liegt im Modul `Analysis`.

**Größe:** 152 B + Heap: 24 B pro Punkt (points) + 24 B (normals) + 16 B (uvs), 4 B pro Index, 80 B pro [`MeshEdge`](#meshedge), 16 B pro [`MeshVertex`](#meshvertex); Länge unbegrenzt, typisch je etwa 5 Lanes und Ecken pro Face (realistische World)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `face` | [Name](#name) | 8 B | Name des Face, damit die Anwendung ein gepicktes Dreieck dem Face zuordnet. |
| `points` | [Vec3](#vec3) points[] | 24 B + 24 B pro Element (Heap); Länge unbegrenzt | Eckpunkte aller Dreiecke, jeder einmal (Vertex-Buffer). |
| `normals` | [Vec3](#vec3) normals[] | 24 B + 24 B pro Element (Heap); Länge wie points | Normale der Fläche je Punkt aus [`FaceRef::normal`](#facerefnormal), zeigt aus dem Material. |
| `uvs` | [Vec2](#vec2) uvs[] | 24 B + 16 B pro Element (Heap); Länge wie points | (u, v) je Punkt, entrollt, für Picken und Rückfragen an den Kernel als `(Name face, Vec2 uv)`. |
| `triangles` | u32 triangles[] | 24 B + 4 B pro Element (Heap); Länge unbegrenzt, drei je Dreieck | Indizes in points, je drei ein Dreieck, gegen den Uhrzeigersinn von außen gesehen (Index-Buffer). |
| `edges` | [MeshEdge](#meshedge) edges[] | 24 B + 80 B pro Element (Heap); eine pro Lane, typisch 5 (realistische World) | Der Rand des Face, eine Polylinie pro Lane. |
| `vertices` | [MeshVertex](#meshvertex) vertices[] | 24 B + 16 B pro Element (Heap); typisch 5 (realistische World) | Die Ecken des Face mit ihren Namen. |

## FaceRef

*extension* `FaceRef` · Modul `Analysis` · Quelle: auswertung.md

Extension von [FaceRef](#faceref_3) in der Schicht Auswertung.

Methoden der Auswertung am lesenden Handle [`FaceRef`](#faceref_3) der Topologie: die konservative Bounding Box eines Face, die das Naming (bitgenau reproduzierbar, im Koordinatensystem der Lage), der Boolean und `SearchRegion.space` brauchen. Liegt im Modul `Analysis`.

**Methoden:** [box](#facerefbox)

### FaceRef::box

```
def box(Transform frame) -> Box3
```

**Eingabe:**

- `frame` ([Transform](#transform)): Koordinatensystem, in dem die Box achsenparallel ist, z. B. das der Lage im Naming.

**Ausgabe:** [Box3](#box3): Konservative Box des Face in frame.

Berechnet [`SurfaceEval::box`](#surfaceevalbox) über [`FaceRef::uv_box`](#facerefuv_box) des Face, transformiert die acht Ecken dieser Box mit frame und umschließt sie.

Die Box umfasst das Stück der Surface über dem ganzen (u, v)-Rechteck, also mehr als das Face; das ist erlaubt, weil sie nicht eng sein muss. Deterministisch und bitgenau reproduzierbar, weil [`SurfaceEval::box`](#surfaceevalbox) nur aus gespeicherten Daten rechnet, ohne Abtastung und ohne Konstante. Kosten: ein `uv_box` (O(Lanes des Face)) und ein `box` der Surface.

**Ruft auf:** [FaceRef::uv\_box](#facerefuv_box), [SurfaceEval::box](#surfaceevalbox), [Transform::apply\_point](#transformapply_point), [Box3::union](#box3union)

## MassProperties

*class* `MassProperties` · Modul `Analysis` · Quelle: auswertung.md

Volumen, Schwerpunkt und Trägheitstensor eines Solids bei Dichte 1, Ergebnis von [`BodyRef::mass_properties`](#bodyrefmass_properties). Invariante: die Werte sind bis auf die angefragte Genauigkeit `target` integriert; hergestellt von [`BodyRef::mass_properties`](#bodyrefmass_properties). Liegt im Modul `Analysis`.

**Größe:** 104 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `volume` | f64 | 8 B | Volumen des Solids in mm³. |
| `centroid` | [Vec3](#vec3) | 24 B | Schwerpunkt des Solids. |
| `inertia` | [Mat3](#mat3) | 72 B | Trägheitstensor um den Schwerpunkt bei Dichte 1. |

## MeshEdge

*class* `MeshEdge` · Modul `Analysis` · Quelle: auswertung.md

Die Polylinie einer Lane im Netz eines Face, mit Tangente und Krümmungsvektor je Punkt, damit der Renderer Kanten nach einer festen Regel (quintisches Hermite-Stück je Segment) selbst verfeinert und beide Faces einer Edge dasselbe tun. Invariante: `indices`, `tangents` und `curvatures` sind gleich lang und in Laufrichtung der Lane; beide Faces einer Edge haben dieselben Tangenten und Krümmungen, weil sie aus derselben Curve stammen. Hergestellt von der Tessellierung. Liegt im Modul `Analysis`.

**Größe:** 80 B + Heap: 4 B + 24 B + 24 B pro Punkt; Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `edge` | [Name](#name) | 8 B | Name der Edge, damit die Anwendung eine Kante nur einmal zeichnet und eine gepickte Polylinie zuordnet. |
| `indices` | u32 indices[] | 24 B + 4 B pro Element (Heap); Länge unbegrenzt | Punkte des Netzes auf der Lane in Laufrichtung; aufeinanderfolgende bilden die Segmente. |
| `tangents` | [Vec3](#vec3) tangents[] | 24 B + 24 B pro Element (Heap); Länge wie indices | Einheitstangente der Curve je Punkt in Laufrichtung der Lane, T = c′/\|c′\|, bei `Against` negiert. |
| `curvatures` | [Vec3](#vec3) curvatures[] | 24 B + 24 B pro Element (Heap); Länge wie indices | Krümmungsvektor je Punkt, zeigt zum Krümmungsmittelpunkt mit Länge 1/r, null auf einer Geraden. |

## MeshQuality

*value class* `MeshQuality` · Modul `Analysis` · Quelle: auswertung.md

Die Qualität eines Netzes als Parameter der Anwendung (Anzeige, Export), keine Konstante des Kernels: Die Anwendung rechnet `chord` aus der Ansicht, etwa ein halbes Pixel in Modell-Einheiten. Keine Invarianten außer positiven Werten, hergestellt von der Anwendung. Liegt im Modul `Analysis`.

**Größe:** 16 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `chord` | f64 | 8 B | Größte Abweichung des Netzes von der Fläche und der Polylinien von den Kurven, in mm. |
| `angle` | f64 | 8 B | Größter Winkel zwischen den Normalen benachbarter Punkte, in rad. |

## MeshVertex

*class* `MeshVertex` · Modul `Analysis` · Quelle: auswertung.md

Eine Ecke eines Face im Netz: der Name des Vertex und sein Punkt im Netz, damit die Anwendung Vertices picken und markieren kann. Invariante: `index` ist ein gültiger Index in `FaceMesh.points`; hergestellt von der Tessellierung. Liegt im Modul `Analysis`.

**Größe:** 16 B (8 B + 4 B, auf 8 B gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `vertex` | [Name](#name) | 8 B | Name des Vertex. |
| `index` | u32 | 4 B | Der Punkt des Netzes an der Stelle des Vertex. |

## Tessellation

*class* `Tessellation` · Modul `Analysis` · Quelle: auswertung.md

Die Netze aller lebenden Faces einer World für eine Qualitätsstufe, damit die Anzeige nach jedem Feature und bei der Vorschau nur die geänderten Faces neu tesselliert. Invariante: `faces` enthält genau ein Netz pro lebendem Face der World, zu der die [`Tessellation`](#tessellation) gehört, jedes mit `quality` gerechnet; hergestellt von [`Tessellation::new`](#tessellationnew) und [`Tessellation::updated`](#tessellationupdated). Die Anwendung hält eine [`Tessellation`](#tessellation) pro Stufe neben dem Zustand, nicht in ihm. Liegt im Modul `Analysis`.

**Größe:** wie [`PersistentMap`](#persistentmap) + 16 B inline; Heap: Knoten der [`PersistentMap`](#persistentmap) und je Face ein `Shared<FaceMesh>` (16 B Zähler + 152 B + Arrays); Länge unbegrenzt, typisch 100 bis 2.000 Faces (realistische World)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `faces` | [PersistentMap](#persistentmap)&lt;[FaceId](#faceid), Shared&lt;[FaceMesh](#facemesh)&gt;&gt; | wie [`PersistentMap`](#persistentmap); je Eintrag ein `Shared<FaceMesh>` von 8 B, auf dem Heap 16 B + 152 B + Arrays je Netz | Ein Netz pro lebendem Face; unveränderte Netze werden zwischen Versionen geteilt. |
| `quality` | [MeshQuality](#meshquality) | 16 B | Die Qualität, mit der alle Netze dieser Stufe gerechnet sind. |

**Methoden:** [new](#tessellationnew) · [updated](#tessellationupdated)

### Tessellation::new

```
def new(World world, MeshQuality quality) -> Tessellation
```

**Eingabe:**

- `world` ([World](#world_2)): Die World, deren Faces tesselliert werden.
- `quality` ([MeshQuality](#meshquality)): Größte Sehnenabweichung und größter Winkel des Netzes.

**Ausgabe:** [Tessellation](#tessellation): Die Netze aller Faces der World.

Tesselliert jedes Face der World, parallel pro Face, und trägt die Netze in fester Reihenfolge ein, damit das Ergebnis unabhängig von Threads ist.

Je Face: Die PCurves der Lanes werden im entrollten (u, v)-Bereich ([`FaceRef::uv_box`](#facerefuv_box)) so dicht abgetastet, dass Sehnen höchstens `chord` und benachbarte Tangenten höchstens `angle` abweichen; Vertices sind immer Punkte. Die Loops ergeben Polygone (ein Loop mit Windungszahl ≠ 0 wird nur im Netz an einer Periodengrenze geschlossen, die Punkte dort doppelt), die Fläche wird im Parameterraum mit Zwangskanten trianguliert (Delaunay) und in fester Reihenfolge verfeinert (längstes Dreieck zuerst, bei Gleichstand kleinerer Index). Jeder Punkt bekommt [`FaceRef::point`](#facerefpoint) und [`FaceRef::normal`](#facerefnormal), jede Lane eine [`MeshEdge`](#meshedge) mit Tangente und Krümmungsvektor aus den Ableitungen der Curve in Laufrichtung der Lane.

Kosten: O(Faces × Punkte pro Netz); alle Faces neu zu tessellieren kostet bei 20.000 Faces Sekunden, deshalb gibt es [`Tessellation::updated`](#tessellationupdated).

**Ruft auf:** [FaceRef::uv\_box](#facerefuv_box), [PCurveEval::eval](#pcurveevaleval), [FaceRef::point](#facerefpoint), [FaceRef::normal](#facerefnormal), [CurveEval::derivatives](#curveevalderivatives), [PersistentMap::set!](#persistentmapset)

### Tessellation::updated

```
def updated(World old, World new, MeshQuality quality) -> Tessellation
```

**Eingabe:**

- `old` ([World](#world_2)): Die World, zu der self gehört.
- `new` ([World](#world_2)): Die neue Version der World, für die die Netze gebraucht werden.
- `quality` ([MeshQuality](#meshquality)): Die Qualität der neuen Netze.

**Ausgabe:** [Tessellation](#tessellation): Die Netze aller Faces von new; unveränderte teilen ihr Netz mit self.

Vorbedingung: self gehört zu old. Liest self, verändert es nicht.

Über [`Arena::diff`](#arenadiff) der Faces von new gegen old werden nur die neuen und geänderten Faces tesselliert (wie in [`Tessellation::new`](#tessellationnew)), gelöschte fallen weg, alle anderen teilen ihr `Shared<FaceMesh>` mit self. Die neue Map entsteht durch Klonen in O(1) und Path Copying.

Kosten: O(Änderungen), wie das Benennen.

**Ruft auf:** [Arena::diff](#arenadiff), [PersistentMap::clone](#persistentmapclone), [PersistentMap::set!](#persistentmapset), [PersistentMap::remove!](#persistentmapremove), [FaceRef::uv\_box](#facerefuv_box), [FaceRef::point](#facerefpoint), [FaceRef::normal](#facerefnormal), [CurveEval::derivatives](#curveevalderivatives)

## TracedWorld

*class* `TracedWorld` · Quelle: trace.md · *nur im Text beschrieben*

**Schicht:** Steht nur im Trace, gehört laut dessen Tabelle in das Modul der Auswertung, weil sie die World tesselliert.

Wert eines Ereignisses: ein Klon der World, gezeichnet als Tessellierung aller Bodies oder ausgewählter Faces, dazu die Edges als Linienzüge. Der Klon kostet O(1); Speicher erst, wenn die World danach verändert wird (Path Copying). Jede Phase, die die World verändert, zeichnet an ihrem Ende eine [`TracedWorld`](#tracedworld) auf. Implementiert [`TraceValue`](#tracevalue); im Text nur in der Tabelle der Werte.

**Größe:** wie [`World`](#world_2) + 24 B (+ 4 B pro ausgewähltem Face auf dem Heap)

**Implementiert:** [TraceValue](#tracevalue)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | [World](#world_2) | wie [`World`](#world_2) (Klon, teilt die Arenen) | Abgeleitet: der Klon der World. |
| `faces` | [FaceId](#faceid)[] | 24 B + 4 B pro Element (Heap); leer heißt alle Bodies | Abgeleitet: die ausgewählten Faces. |

**Methoden:** [new](#tracedworldnew) · [render](#tracedworldrender)

### TracedWorld::new

*nur im Text beschrieben*

```
def new(World world, FaceId faces[]) -> TracedWorld
```

**Eingabe:**

- `world` ([World](#world_2)): Klon der World
- `faces` ([FaceId](#faceid)[]): Ausgewählte Faces, leer für alle Bodies

**Ausgabe:** [TracedWorld](#tracedworld): Der Wert

Konstruktor; abgeleitet. Steht im Callback von [`Trace::event`](#traceevent), damit der Klon nur auf `Full` entsteht.

**Ruft auf:** nichts, was die Architektur nennt

### TracedWorld::render

*nur im Text beschrieben*

```
def render(mut TraceCanvas canvas)
```

**Eingabe:**

- `canvas` (mut [TraceCanvas](#tracecanvas)): Leinwand

**Ausgabe:** nichts

Tesselliert die World bzw. die ausgewählten Faces mit der Genauigkeit der Leinwand und zeichnet Netze und Edges.

**Ruft auf:** [Tessellation::new](#tessellationnew), [TraceCanvas::triangles!](#tracecanvastriangles), [TraceCanvas::polyline!](#tracecanvaspolyline)

## VertexRef

*extension* `VertexRef` · Modul `Analysis` · Quelle: auswertung.md

Extension von [VertexRef](#vertexref_3) in der Schicht Auswertung.

Methoden der Auswertung am lesenden Handle [`VertexRef`](#vertexref_3): die Bounding Box eines Vertex für Naming und Boolean. Liegt im Modul `Analysis`.

**Methoden:** [box](#vertexrefbox)

### VertexRef::box

```
def box(Transform frame) -> Box3
```

**Eingabe:**

- `frame` ([Transform](#transform)): Koordinatensystem der Box.

**Ausgabe:** [Box3](#box3): Box ohne Ausdehnung am transformierten Point.

Transformiert den Point des Vertex mit frame und liefert ihn als Box ohne Ausdehnung (min = max). O(1).

**Ruft auf:** [VertexRef::point](#vertexrefpoint), [Transform::apply\_point](#transformapply_point)

## World

*extension* `World` · Modul `Analysis` · Quelle: auswertung.md

Extension von [World](#world_2) in der Schicht Auswertung.

Die beiden Funktionen der Auswertung, die eine ganze World lesen: die Polylinie einer Edge auf Anfrage und die vollständige Prüfung `deep_check`. Die Doku deklariert sie als freie Funktionen des Moduls `Analysis` mit der World als erstem Parameter; nach der Regel „Methoden statt freier Funktionen“ hängen sie hier an [`World`](#world_2). Liegt im Modul `Analysis`.

**Methoden:** [deep\_check](#worlddeep_check) · [edge\_polyline](#worldedge_polyline)

### World::deep\_check

```
def deep_check(World world, BodyId? body) -> CheckFailure?
```

**Eingabe:**

- `world` ([World](#world_2)): Die geprüfte World.
- `body` ([BodyId](#bodyid)?): Der zu prüfende Body; leer prüft die ganze World.

**Ausgabe:** [CheckFailure](#checkfailure)?: Alle Verstöße, leer wenn es keine gibt.

Die vollständige Prüfung eines Bodys oder der ganzen World: [`World::check_topology`](#worldcheck_topology) (Topologie), `check_geometry` der geometrischen Algorithmen mit den aus der Topologie zusammengesuchten Daten (Curves, Surfaces, PCurves, Points, Toleranzen, die Kette der PCurves jedes Loops), die Mindestgröße von Edges und Faces (Toleranzmodell), die Kontakt-Edges der Blend-Faces und die vollständige Euler-Poincaré-Formel jeder Shell über [`Shell::genus`](#shellgenus). Meldet alle Verstöße, nicht nur den ersten.

Die Mindestgröße eines Face wird an zwei Maßen im Raum geprüft: der Breite (größte einbeschriebene Breite, `FaceTooNarrow`; ein Face, das an einem Vertex spitz zuläuft, fällt nicht durch) und der Taille (zwei Edges ohne gemeinsamen Vertex kommen sich näher als die Mindestgröße, `Waist`). Wie beide berechnet werden, ist offen.

Scheitert nicht über `Result`: Verstöße gegen die Mindestgröße sind ein Scheitern des Features, die übrigen [`CheckError`](#checkerror) sind Bugs. Läuft in der Entwicklung und für Tests, ist O(World) und pro Face parallel.

**Ruft auf:** [World::check\_topology](#worldcheck_topology), `Curve::check_geometry`, [Shell::genus](#shellgenus)

### World::edge\_polyline

```
def edge_polyline(World world, Name edge, f64 chord) -> Vec3[]
```

**Eingabe:**

- `world` ([World](#world_2)): Die World, in der die Edge liegt.
- `edge` ([Name](#name)): Name der Edge.
- `chord` (f64): Größte Abweichung der Sehnen von der Curve, in mm.

**Ausgabe:** [Vec3](#vec3)[]: Punkte auf der Curve der Edge von t0 bis t1.

Tastet die Curve der Edge zwischen t0 und t1 so dicht ab, dass die Sehnen höchstens chord abweichen. Deterministisch.

Rückfall für Anwendungen, die bei extremem Zoom lieber den Kernel fragen, als mit den Differentialdaten der [`MeshEdge`](#meshedge) selbst zu verfeinern.

**Ruft auf:** [CurveEval::eval](#curveevaleval)

# Face-Algorithmen

Schnitte und Klassifikation unter Berücksichtigung der Topologie, für angelegte und geplante Faces.

[BodyRef](#bodyref_1) · [Containment](#containment) · [Containment3](#containment3) · [Convexity](#convexity) · [Crossing](#crossing) · [EdgeFaceIntersection](#edgefaceintersection) · [EdgeFacePoint](#edgefacepoint) · [EdgeFaceSection](#edgefacesection) · [EdgeRef](#edgeref_1) · [FaceIndex](#faceindex) · [FaceIntersection](#faceintersection) · [FacePiece](#facepiece) · [FaceRef](#faceref_1) · [FaceSource](#facesource) · [FaceSpecRef](#facespecref) · [LaneSpan](#lanespan) · [Transition](#transition) · [VertexRef](#vertexref_1)

## BodyRef

*extension* `BodyRef` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Extension von [BodyRef](#bodyref_2) in der Schicht Face-Algorithmen.

Der Punkt im Body am lesenden Handle [`BodyRef`](#bodyref_2): ob ein Punkt im Material eines Solids liegt, entschieden über den nächsten Treffer eines Strahls statt über Parität. Liegt im Modul `FaceAlgorithms`.

**Methoden:** [classify](#bodyrefclassify)

### BodyRef::classify

```
def classify(Vec3 p, FaceIndex? index) -> Containment3
```

**Eingabe:**

- `p` ([Vec3](#vec3)): Der zu klassifizierende Punkt im Raum.
- `index` ([FaceIndex](#faceindex)?): Vorher gebauter Index über die Faces des Bodys; leer, dann baut classify ihn selbst.

**Ausgabe:** [Containment3](#containment3): `Inside`, `Outside` oder `OnFace` mit Face und (u, v).

Vorbedingung: Der Body ist ein Solid; für einen Sheet ist der Aufruf ein Bug. Wer viele Punkte gegen denselben Body prüft, baut den [`FaceIndex`](#faceindex) einmal.

Liegt p außerhalb der Hülle aller Boxen des Index (erweitert um `MAX_LOCAL_TOL`), `Outside`. Sonst werden Ziel-Faces nach Abstand von p zu ihrer Box (bei Gleichstand nach ID) versucht: q = `surface(inner_point)`, die Strecke von p nach q als Line, Kandidaten über [`BoxTree::query_segment`](#boxtreequery_segment), für jeden [`Curve::intersect_surface`](#curveintersect_surface) und [`FaceRef::classify`](#facerefclassify) der Treffer (`Inside` und `Boundary` bleiben). Der nächste Treffer h entscheidet: innerhalb der Toleranz der Stelle `OnFace`; entartet (auf dem Rand, tangential oder unter der Winkelauflösung, zwei gleich weite Treffer), nächstes Ziel-Face; sonst das Vorzeichen von (q − p) · [`FaceRef::normal`](#facerefnormal) an h, positiv `Inside`, negativ `Outside`.

Ist jedes Ziel-Face entartet, ist das ein Bug. Kosten: meist entscheidet das erste Ziel-Face, also ein `inner_point` und die Schnitte der Strecke mit den Faces, die der Index liefert.

**Ruft auf:** [FaceIndex::new](#faceindexnew), [FaceRef::inner\_point](#facerefinner_point), [SurfaceEval::eval](#surfaceevaleval), [BoxTree::query\_segment](#boxtreequery_segment), [Curve::intersect\_surface](#curveintersect_surface), [FaceRef::classify](#facerefclassify), [FaceRef::normal](#facerefnormal), [Vec3::-](#vec3-), [Vec3::dot](#vec3dot), [Bug::raise](#bugraise)

## Containment

*enum* `Containment` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Ergebnis des Punkts im Face ([`FaceRef::classify`](#facerefclassify), [`FaceRef::classify_against`](#facerefclassify_against)): innen, außen oder auf dem Rand innerhalb der Toleranz einer Edge. Die Lane wird über [`LanePos`](#lanepos) genannt, weil ein geplantes Face keine LaneIds hat. Hergestellt von den Face-Algorithmen. Liegt im Modul `FaceAlgorithms`.

**Größe:** 32 B (größte Variante `Boundary` 24 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Inside` | – | 0 B | Der Punkt liegt im Face. |
| `Outside` | – | 0 B | Der Punkt liegt außerhalb des Face. |
| `Boundary` | [LanePos](#lanepos) lane, f64 t | 24 B | Der Punkt liegt innerhalb der Toleranz der Edge auf dem Rand, an der Lane lane beim Parameter t. |

## Containment3

*enum* `Containment3` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Ergebnis des Punkts im Body ([`BodyRef::classify`](#bodyrefclassify)): im Material, außerhalb oder innerhalb der Toleranz auf dem Rand an einer Stelle eines Face. Hergestellt von [`BodyRef::classify`](#bodyrefclassify). Liegt im Modul `FaceAlgorithms`.

**Größe:** 32 B (größte Variante `OnFace` 4 B + 4 B Polster + 16 B = 24 B, + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Inside` | – | 0 B | p liegt im Material des Solids. |
| `Outside` | – | 0 B | p liegt außerhalb des Solids. |
| `OnFace` | [FaceId](#faceid) face, [Vec2](#vec2) uv | 24 B | p liegt innerhalb der Toleranz auf dem Rand des Bodys, an dieser Stelle dieses Face. |

## Convexity

*enum* `Convexity` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Die Öffnung einer Edge an einer Stelle, Ergebnis von [`EdgeRef::convexity`](#edgerefconvexity): konvex, konkav oder glatt. Invariante: angle liegt in (0, π]; hergestellt von [`EdgeRef::convexity`](#edgerefconvexity). Liegt im Modul `FaceAlgorithms`.

**Größe:** 16 B (8 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Convex` | f64 angle | 8 B | Die Faces knicken nach außen; angle ist der Winkel zwischen den Normalen, 0 < angle ≤ π. |
| `Concave` | f64 angle | 8 B | Die Faces knicken nach innen (Hohlkante), mit dem Winkel zwischen den Normalen. |
| `Smooth` | – | 0 B | Die Edge ist als glatt gespeichert (`Edge.smooth`), oder die Normalen stimmen innerhalb der Winkelauflösung überein. |

## Crossing

*value class* `Crossing` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Eine Stelle, an der eine PCurve den Rand eines Face trifft oder ein Stück weit auf ihm liegt, mit den getroffenen Lanes und der Richtung des Übergangs; Ergebnis von [`FaceRef::crossings`](#facerefcrossings). Invarianten: t0 ≤ t1 (gleich bei einem Treffer in einem Punkt); lanes ist nicht leer und in der Reihenfolge entlang der PCurve. Hergestellt von [`FaceRef::crossings`](#facerefcrossings). Liegt im Modul `FaceAlgorithms`.

**Größe:** 48 B (8 + 8 + 24 + 1 B, auf 8 B gepolstert) + 32 B pro [`LaneSpan`](#lanespan) (Heap); typisch 1, an einem Vertex 2, bei aufliegenden Ketten unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `t0` | f64 | 8 B | Parameter der PCurve, an dem die Stelle beginnt. |
| `t1` | f64 | 8 B | Parameter, an dem sie endet: gleich t0 bei einem Treffer in einem Punkt, größer, wenn die PCurve dazwischen auf dem Rand liegt. |
| `lanes` | [LaneSpan](#lanespan) lanes[] | 24 B + 32 B pro Element (Heap); typisch 1 oder 2 | Die getroffenen Lanes entlang der PCurve: eine im Inneren einer Lane, zwei an einem Vertex, eine Kette, wenn die PCurve über einen Vertex hinweg auf dem Rand liegt. |
| `kind` | [Transition](#transition) | 1 B | Übergang von der Seite vor t0 zur Seite nach t1. |

## EdgeFaceIntersection

*class* `EdgeFaceIntersection` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Ergebnis von [`EdgeRef::intersect_face`](#edgerefintersect_face): die Punkte, an denen die Edge das Face durchstößt oder berührt, und die Stücke, auf denen sie auf dem Face liegt, jeweils nur im Inneren von Edge und Face. Invarianten: points nach t aufsteigend, sections nach t0 aufsteigend; hergestellt von [`EdgeRef::intersect_face`](#edgerefintersect_face). Liegt im Modul `FaceAlgorithms`.

**Größe:** 48 B + 56 B pro Punkt + 120 B pro Abschnitt (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `points` | [EdgeFacePoint](#edgefacepoint) points[] | 24 B + 56 B pro Element (Heap); Länge unbegrenzt | Treffer in einem Punkt im Inneren von Edge und Face, nach t aufsteigend. |
| `sections` | [EdgeFaceSection](#edgefacesection) sections[] | 24 B + 120 B pro Element (Heap); Länge unbegrenzt | Stücke der Edge, die auf der Surface und im Face liegen, nach t0 aufsteigend. |

## EdgeFacePoint

*class* `EdgeFacePoint` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Ein Punkt, an dem eine Edge ein Face im Inneren trifft, mit Parameter, (u, v), Lage und Art des Kontakts. Hergestellt von [`EdgeRef::intersect_face`](#edgerefintersect_face). Liegt im Modul `FaceAlgorithms`.

**Größe:** 56 B (8 + 16 + 24 + 1 B, auf 8 B gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `t` | f64 | 8 B | Parameter der Edge am Treffer. |
| `uv` | [Vec2](#vec2) | 16 B | (u, v) des Treffers auf der Surface des Face. |
| `position` | [Vec3](#vec3) | 24 B | Lage des Treffers im Raum. |
| `contact` | [Contact](#contact) | 1 B | `Transversal`, wenn die Edge das Face durchstößt, `Tangential`, wenn sie es berührt. |

## EdgeFaceSection

*class* `EdgeFaceSection` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Ein Stück einer Edge, das auf der Surface eines Face und in ihm liegt, mit seiner PCurve auf dem Face. Liegt es auf einer Edge des Face, nennt `along` deren Lane, und der Boolean braucht nur die PCurve. Invariante: t0 < t1, pcurve im Parameter der Curve der Edge; hergestellt von [`EdgeRef::intersect_face`](#edgerefintersect_face). Liegt im Modul `FaceAlgorithms`.

**Größe:** 120 B (16 B + 72 B PCurve + 8 B + 24 B `LanePos?`)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `t0` | f64 | 8 B | Parameter der Edge am Anfang des Abschnitts. |
| `t1` | f64 | 8 B | Parameter der Edge am Ende des Abschnitts. |
| `pcurve` | [PCurve](#pcurve_1) | 72 B | Die Curve der Edge auf der Surface des Face, im Parameter der Curve. |
| `deviation` | f64 | 8 B | Größte Abweichung zwischen Curve und Surface ∘ PCurve, Toleranz für das Beschneiden mit [`FaceRef::crossings`](#facerefcrossings). |
| `along` | [LanePos](#lanepos)? | 24 B (16 B + 8 B, [`LanePos`](#lanepos) hat keinen Wert ohne Bedeutung) | Die Lane des Face, auf deren Edge der Abschnitt liegt; leer im Inneren des Face. |

## EdgeRef

*extension* `EdgeRef` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Extension von [EdgeRef](#edgeref_3) in der Schicht Face-Algorithmen.

Face-Algorithmen am lesenden Handle [`EdgeRef`](#edgeref_3): die Konvexität einer Edge (eine Entscheidung mit Toleranz, die die orientierte Geometrie hierher weist) und die Schnitte einer Edge mit einer anderen Edge und mit einem Face, jeweils nur im Inneren beider Objekte. Liegt im Modul `FaceAlgorithms`.

**Methoden:** [convexity](#edgerefconvexity) · [intersect\_edge](#edgerefintersect_edge) · [intersect\_face](#edgerefintersect_face)

### EdgeRef::convexity

```
def convexity(f64 t) -> Convexity
```

**Eingabe:**

- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** [Convexity](#convexity): Öffnung der Edge bei t.

Vorbedingung: Die Edge hat zwei Lanes in verschiedenen Faces; Rand-Edges eines Sheets und Schlitze schließt der Aufrufer vorher aus (der Blend mit `LaminarEdge` und `SlitEdge`).

Ist die Edge als glatt gespeichert (`Edge.smooth`), `Smooth` ohne Auswertung. Sonst sind n_a und n_b die Normalen der Faces beider Lanes a und b bei `pcurve(t)` ([`FaceRef::normal`](#facerefnormal)); der Winkel aus dem Skalarprodukt unter der Winkelauflösung ergibt `Smooth`. Das Vorzeichen kommt aus [`LaneRef::inward`](#lanerefinward) der Lane a: zeigt sie gegen n_b, `Convex(angle)`, sonst `Concave(angle)`.

Ob ein kleiner Winkel entlang der Edge als null gilt und an wie vielen Stellen geprüft wird, entscheidet der Aufrufer (z. B. `CONVEXITY_SAMPLES` im Blend). Kosten: zwei Normalen und eine `inward`, O(1).

**Ruft auf:** [PCurveEval::eval](#pcurveevaleval), [FaceRef::normal](#facerefnormal), [Vec3::dot](#vec3dot), [LaneRef::inward](#lanerefinward)

### EdgeRef::intersect\_edge

```
def intersect_edge(EdgeRef other) -> Result<CurveIntersection, IntersectionError>
```

**Eingabe:**

- `other` ([EdgeRef](#edgeref_3)): Die zweite Edge.

**Ausgabe:** Result&lt;[CurveIntersection](#curveintersection), [IntersectionError](#intersectionerror)&gt;: Schnittpunkte und aufliegende Abschnitte beider Edges.

[`Curve::intersect_curve`](#curveintersect_curve) über den Bereichen beider Edges mit der Summe ihrer Toleranzen. Punkte an einem Ende einer der Edges fallen weg (die liefern [`VertexRef::on_edge`](#vertexrefon_edge) bzw. der Vergleich der Vertices); aufliegende Abschnitte bleiben vollständig, auch wenn sie an einem Vertex enden.

Scheitert mit dem Fehler von [`Curve::intersect_curve`](#curveintersect_curve) (`NotConverged`, `Coincident`).

**Ruft auf:** [Curve::intersect\_curve](#curveintersect_curve)

### EdgeRef::intersect\_face

```
def intersect_face(FaceRef face) -> Result<EdgeFaceIntersection, IntersectionError>
```

**Eingabe:**

- `face` ([FaceRef](#faceref_3)): Das Face, mit dem die Edge geschnitten wird; laut Doku auch ein [`FaceSpecRef`](#facespecref_2).

**Ausgabe:** Result&lt;[EdgeFaceIntersection](#edgefaceintersection), [IntersectionError](#intersectionerror)&gt;: Durchstoßpunkte und aufliegende Abschnitte im Inneren von Edge und Face.

[`Curve::intersect_surface`](#curveintersect_surface) über [t0, t1] der Edge und `uv_box` des Face, mit der Toleranz der Edge plus der linearen Auflösung. Punkte: [`FaceRef::classify`](#facerefclassify) an uv; `Inside` und nicht am Ende der Edge bleibt, `Boundary` und `Outside` werden verworfen.

Abschnitte werden mit [`FaceRef::crossings`](#facerefcrossings) ihrer PCurve (mit ihrer deviation als Toleranz) beschnitten: Ein Treffer mit t1 > t0 ergibt je [`LaneSpan`](#lanespan) einen Abschnitt mit `along` (die Edge liegt auf einer Edge des Face); zwischen den Treffern entscheidet `classify` an der Mitte, ob ein Abschnitt im Inneren liegt.

Scheitert mit den Fehlern von [`Curve::intersect_surface`](#curveintersect_surface) und [`FaceRef::crossings`](#facerefcrossings).

**Ruft auf:** [FaceRef::uv\_box](#facerefuv_box), [Curve::intersect\_surface](#curveintersect_surface), [FaceRef::classify](#facerefclassify), [FaceRef::crossings](#facerefcrossings)

## FaceIndex

*class* `FaceIndex` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Räumlicher Index über die Faces eines Bodys, damit [`BodyRef::classify`](#bodyrefclassify) für viele Punkte nur die Faces schneidet, deren Box eine Strecke trifft. Invarianten: faces ist nach ID aufsteigend, tree hat denselben Index wie faces; hergestellt von [`FaceIndex::new`](#faceindexnew). Gilt, solange der Body unverändert ist. Liegt im Modul `FaceAlgorithms`.

**Größe:** 24 B + wie [`BoxTree`](#boxtree); Heap: 4 B pro Face + Knoten des Baums; typisch 100 bis 2.000 Faces (realistische World)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `faces` | [FaceId](#faceid) faces[] | 24 B + 4 B pro Element (Heap); typisch 100 bis 2.000 | Die Faces des Bodys, nach ID aufsteigend. |
| `tree` | [BoxTree](#boxtree) | wie [`BoxTree`](#boxtree) | Baum über die Boxen der Faces, mit demselben Index wie faces. |

**Methoden:** [new](#faceindexnew)

### FaceIndex::new

```
def new(BodyRef body) -> FaceIndex
```

**Eingabe:**

- `body` ([BodyRef](#bodyref_2)): Der Body, über dessen Faces der Index gebaut wird.

**Ausgabe:** [FaceIndex](#faceindex): Der Index über alle Faces des Bodys.

Berechnet die Box jedes Face aus [`SurfaceEval::box`](#surfaceevalbox) über seine `uv_box`, wie die Boxen der Auswertung, sortiert die Faces nach ID und baut daraus den [`BoxTree`](#boxtree) der Numerik.

Kosten: O(Faces × Lanes pro Face) für die Boxen und O(n log n) für den Baum.

**Ruft auf:** [FaceRef::uv\_box](#facerefuv_box), [SurfaceEval::box](#surfaceevalbox), [BoxTree::new](#boxtreenew)

## FaceIntersection

*class* `FaceIntersection` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Ergebnis von [`FaceRef::intersect`](#facerefintersect): die Stücke der Schnittkurven zweier Surfaces, die in beiden Faces liegen, und ihre Endpunkte. Invariante: jedes `FacePiece.ends` verweist auf Indizes in points; Punkte aus through tragen `hint`. Hergestellt von [`FaceRef::intersect`](#facerefintersect). Liegt im Modul `FaceAlgorithms`.

**Größe:** 48 B + 328 B pro Stück + 80 B pro Punkt (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `pieces` | [FacePiece](#facepiece) pieces[] | 24 B + 328 B pro Element (Heap); Länge unbegrenzt | Die Stücke der Schnittkurven in beiden Faces. |
| `points` | [IntersectionPoint](#intersectionpoint) points[] | 24 B + 80 B pro Element (Heap); Länge unbegrenzt | Die Enden der Stücke; hint gesetzt, wenn der Punkt aus through kommt. |

## FacePiece

*class* `FacePiece` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Ein Stück einer Schnittkurve zweier Faces mit Curve und beiden PCurves im selben Parameter, damit daraus direkt eine Edge mit zwei Lanes werden kann. Invarianten: t0 < t1, pcurve_a auf der Surface von self, pcurve_b auf der von other, ends verweist in `FaceIntersection.points`; hergestellt von [`FaceRef::intersect`](#facerefintersect). Liegt im Modul `FaceAlgorithms`.

**Größe:** 328 B (128 B Curve + 2 × 72 B PCurve + 16 B + 24 B [`BranchEnds`](#branchends) + 1 B, gepolstert, + 8 B)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve_1) | 128 B | Die Schnittkurve im Raum. |
| `pcurve_a` | [PCurve](#pcurve_1) | 72 B | Die Kurve auf der Surface von self, im Parameter von curve. |
| `pcurve_b` | [PCurve](#pcurve_1) | 72 B | Die Kurve auf der Surface von other, im Parameter von curve. |
| `t0` | f64 | 8 B | Parameter von curve am Anfang des Stücks. |
| `t1` | f64 | 8 B | Parameter von curve am Ende des Stücks. |
| `ends` | [BranchEnds](#branchends) | 24 B | Indizes der Endpunkte in `FaceIntersection.points`, oder geschlossen. |
| `contact` | [Contact](#contact) | 1 B | Ob sich die Surfaces entlang des Stücks schneiden oder berühren. |
| `deviation` | f64 | 8 B | Größte Abweichung zwischen curve und den Surfaces über den PCurves, für die Toleranz der Edge. |

## FaceRef

*extension* `FaceRef` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Extension von [FaceRef](#faceref_3) in der Schicht Face-Algorithmen.

Die Face-Algorithmen am lesenden Handle [`FaceRef`](#faceref_3): Punkt im Face, Klassifikation gegen noch nicht angelegte Loops, innerer Punkt, Schnitt einer PCurve mit den Loops, Schnitt zweier Faces und Prüfung auf Aufeinanderliegen. Alle sind über [`FaceSource`](#facesource) geschrieben und stehen ebenso an [`FaceSpecRef`](#facespecref_2); Toleranzen kommen von den Objekten (`tol` an Edge und Vertex) oder als Parameter, Entscheidungen werden nicht gespeichert. Liegt im Modul `FaceAlgorithms`.

**Methoden:** [classify](#facerefclassify) · [classify\_against](#facerefclassify_against) · [coincidence](#facerefcoincidence) · [crossings](#facerefcrossings) · [inner\_point](#facerefinner_point) · [intersect](#facerefintersect)

### FaceRef::classify

```
def classify(Vec2 uv) -> Containment
```

**Eingabe:**

- `uv` ([Vec2](#vec2)): Punkt im (u, v)-Raum der Surface des Face.

**Ausgabe:** [Containment](#containment): `Inside`, `Outside` oder `Boundary` mit Stelle der Lane und Parameter.

Entscheidet, ob der Punkt im Face liegt. Ohne Loop ist jeder Punkt `Inside`. Sonst wird zuerst im Raum geprüft, ob x = [`SurfaceEval::eval`](#surfaceevaleval)(uv) innerhalb der Toleranz einer Edge liegt: Lanes, deren Curve-Box (erweitert um die Toleranz der Edge) x nicht enthält, fallen weg, für die übrigen [`Curve::project`](#curveproject); der nächste Treffer innerhalb der Toleranz ergibt `Boundary` (bei Gleichstand die erste Lane in der Reihenfolge der Loops und Lanes).

Sonst zählt es vom Bezugspunkt m (Mitte der ersten Lane des ersten Loops, links davon liegt das Face) entlang der Strecke nach uv die Kreuzungen mit allen Lanes und ihren Verschiebungen um Vielfache der Perioden, mit Vorzeichen (aus dem Face heraus −1, hinein +1). Summe 0 ist `Inside`, −1 `Outside`, jede andere Summe ein Bug ([`Bug::raise`](#bugraise)). Ist eine Kreuzung nicht entscheidbar (Vertex auf dem Weg, Berührung, Strecke auf einer Lane), wird m um `CLASSIFY_RETRY_FRACTION` der Lane abwechselnd zu beiden Seiten verschoben, höchstens `CLASSIFY_MAX_RETRIES` Mal, danach ist es ein Bug.

Kosten: O(Lanes × Verschiebungen um Perioden), keine Allokation. `classify` ist [`FaceRef::classify_against`](#facerefclassify_against) mit den Loops des Face.

**Ruft auf:** [FaceSource::loop\_count](#facesourceloop_count), [FaceSource::lane\_count](#facesourcelane_count), [FaceSource::lane\_edge](#facesourcelane_edge), [FaceSource::lane\_pcurve](#facesourcelane_pcurve), [FaceSource::uv\_tangent](#facesourceuv_tangent), [SurfaceEval::eval](#surfaceevaleval), [SurfaceEval::periods](#surfaceevalperiods), [PCurveEval::eval](#pcurveevaleval), [PCurveEval::box](#pcurveevalbox), [CurveEval::box](#curveevalbox), [Box3::expanded](#box3expanded), [Box3::contains?](#box3contains), [Curve::project](#curveproject), [Bug::raise](#bugraise)

### FaceRef::classify\_against

```
def classify_against(LoopSpec loops[], Vec2 uv) -> Containment
```

**Eingabe:**

- `loops` ([LoopSpec](#loopspec)[]): Die Loops, gegen deren Region geprüft wird; darf leer sein.
- `uv` ([Vec2](#vec2)): Punkt im (u, v)-Raum der Surface des Face.

**Ausgabe:** [Containment](#containment): Lage des Punkts gegenüber der Region, die loops auf dieser Surface mit diesem facing beranden würden.

Wie [`FaceRef::classify`](#facerefclassify), aber gegen die Region, die loops auf der Surface dieses Face und mit seinem facing beranden würden, statt gegen die Loops des Face. Gebraucht vor dem Teilen eines Face ([`World::cut_ring!`](#worldcut_ring), [`World::split_face!`](#worldsplit_face)): Für einen Punkt jedes vorhandenen Loops (Mitte seiner ersten Lane) heißt `Inside`, dass der Loop ins neue Face fällt. Leere loops: jeder Punkt `Inside`.

Derselbe Algorithmus über ein [`FaceSource`](#facesource), das Surface und facing von diesem Face nimmt und die Lanes aus loops, ohne sie zu kopieren: Edge und Toleranz aus `LaneSpec.edge`, PCurve aus `LaneSpec.pcurve`, Richtung in (u, v) aus [`FaceRef::spec_uv_tangent`](#facerefspec_uv_tangent).

Vorbedingungen: Die Edges von loops sind angelegt; jeder Loop ist eine Kette, die PCurves sind mit [`Surface::align_loop`](#surfacealign_loop) ausgerichtet. Kosten wie `classify`: O(Lanes × Verschiebungen um Perioden), keine Allokation.

**Ruft auf:** [FaceRef::spec\_uv\_tangent](#facerefspec_uv_tangent), [SurfaceEval::eval](#surfaceevaleval), [SurfaceEval::periods](#surfaceevalperiods), [PCurveEval::eval](#pcurveevaleval), [CurveEval::box](#curveevalbox), [Curve::project](#curveproject), [Bug::raise](#bugraise)

### FaceRef::coincidence

```
def coincidence(FaceRef other) -> Result<Orientation?, IntersectionError>
```

**Eingabe:**

- `other` ([FaceRef](#faceref_3)): Das zweite Face; laut Doku auch ein [`FaceSpecRef`](#facespecref_2).

**Ausgabe:** Result&lt;[Orientation](#orientation)?, [IntersectionError](#intersectionerror)&gt;: `Same` oder `Opposite`, wenn beide im gemeinsamen Gebiet aufeinanderliegen, sonst leer.

[`Surface::max_distance`](#surfacemax_distance) der Surface von self zur Surface von other über `uv_box` von self, mit `inside(uv)`: self klassifiziert uv als `Inside` und die Projektion von `surface(uv)` auf other liegt in other; Toleranz wie bei [`FaceRef::intersect`](#facerefintersect). `Within` ergibt `Same`, wenn [`FaceRef::normal`](#facerefnormal) beider Faces am ersten Startwert im Gebiet gleich zeigen (Skalarprodukt positiv), sonst `Opposite`; `Exceeds` ergibt leer.

Vorbedingung: Der Aufrufer weiß schon, dass das gemeinsame Gebiet von aufliegenden Edges berandet ist. Scheitert mit dem Fehler der Abstandsprüfung.

**Ruft auf:** [FaceRef::uv\_box](#facerefuv_box), [Surface::max\_distance](#surfacemax_distance), [FaceRef::classify](#facerefclassify), [SurfaceEval::eval](#surfaceevaleval), [Surface::project](#surfaceproject), [FaceRef::normal](#facerefnormal), [Vec3::dot](#vec3dot)

### FaceRef::crossings

```
def crossings(PCurve pcurve, f64 t0, f64 t1, f64 tol) -> Result<Crossing[], IntersectionError>
```

**Eingabe:**

- `pcurve` ([PCurve](#pcurve_1)): Kurve im Parameterraum des Face.
- `t0` (f64): Anfang des Bereichs der PCurve.
- `t1` (f64): Ende des Bereichs der PCurve.
- `tol` (f64): Toleranz der Kurve, die pcurve beschreibt, z. B. die deviation eines Abschnitts; dazu kommt die der getroffenen Edge.

**Ausgabe:** Result&lt;[Crossing](#crossing)[], [IntersectionError](#intersectionerror)&gt;: Alle Stellen in [t0, t1], an denen pcurve den Rand trifft oder auf ihm liegt, nach t0 aufsteigend, mit Richtung des Übergangs.

Schneidet im Raum, nicht in (u, v), weil die Toleranz einer Edge eine Länge im Raum ist: x ist `surface ∘ pcurve` als [`SurfaceCurve`](#surfacecurve) (auf einer Plane wird in (u, v) gerechnet, weil ihre Parametrisierung isometrisch ist). Kandidaten sind die Lanes, deren Curve-Box (erweitert um die Summe der Toleranzen) die Box von x trifft; für jeden [`Curve::intersect_curve`](#curveintersect_curve) mit der Summe aus tol und der Toleranz der Edge. Der Parameter der Edge ist auch der der Lane; Verschiebungen um Perioden braucht es nicht.

Treffer an einem Vertex werden ein Treffer mit beiden Lanes, aufliegende Treffer über einen Vertex eine Kette. Die Richtung ergibt sich bei einem Punkt im Inneren einer Lane aus dem Vorzeichen des Kreuzprodukts von [`LaneRef::uv_tangent`](#lanerefuv_tangent) und der Tangente der PCurve (von rechts nach links ist `Entering`), sonst aus [`FaceRef::classify`](#facerefclassify) an den Mitten zum vorigen und nächsten Treffer.

Scheitert mit dem Fehler von [`Curve::intersect_curve`](#curveintersect_curve), und mit `NotConverged` an einer Mitte, an der `classify` `Boundary` liefert, weil sich dann zwei Antworten widersprechen.

**Ruft auf:** [CurveEval::box](#curveevalbox), [Box3::expanded](#box3expanded), [Box3::intersects?](#box3intersects), [Curve::intersect\_curve](#curveintersect_curve), [FaceSource::uv\_tangent](#facesourceuv_tangent), [PCurveEval::derivatives](#pcurveevalderivatives), [Vec2::cross](#vec2cross), [FaceRef::classify](#facerefclassify)

### FaceRef::inner\_point

```
def inner_point -> Vec2
```

**Eingabe:** keine

**Ausgabe:** [Vec2](#vec2): Ein Punkt (u, v) sicher im Inneren des Face.

Liefert deterministisch einen Punkt im Inneren, als Ziel der Strahlen in [`BodyRef::classify`](#bodyrefclassify) und als Prüfpunkt im Boolean. Ohne Loop die Mitte von `uv_box`.

Sonst eine Linie v = c als [`Line2`](#line2) über den u-Bereich von `uv_box`, mit Kandidaten für c der Reihe nach: Mitte des v-Bereichs, dann das v der Mitte jeder Lane. [`FaceRef::crossings`](#facerefcrossings) der Linie mit der linearen Auflösung teilt sie in Stücke (liegt sie ein Stück weit auf einer Lane, nächster Kandidat), [`FaceRef::classify`](#facerefclassify) an der Mitte jedes Stücks; Ergebnis ist die Mitte des längsten `Inside`-Stücks (gemessen in u, bei Gleichstand das mit dem kleinsten u).

Hat kein Kandidat ein `Inside`-Stück, ist das ein Bug: Das Face wäre schmaler als die Mindestgröße. Kein Abstand vom Rand als Konstante.

**Ruft auf:** [FaceRef::uv\_box](#facerefuv_box), [FaceRef::crossings](#facerefcrossings), [FaceRef::classify](#facerefclassify), [PCurveEval::eval](#pcurveevaleval), [Bug::raise](#bugraise)

### FaceRef::intersect

```
def intersect(FaceRef other, Vec3 through[], IntersectionBranch known[]) -> Result<FaceIntersection, IntersectionError>
```

**Eingabe:**

- `other` ([FaceRef](#faceref_3)): Das zweite Face (b); laut Doku auch ein [`FaceSpecRef`](#facespecref_2).
- `through` ([Vec3](#vec3)[]): Punkte, an denen Stücke enden, im Boolean die Ereignisse des Paars.
- `known` ([IntersectionBranch](#intersectionbranch)[]): Schon bekannte Äste, im Boolean die aufliegenden Abschnitte.

**Ausgabe:** Result&lt;[FaceIntersection](#faceintersection), [IntersectionError](#intersectionerror)&gt;: Die Stücke der Schnittkurven, die in beiden Faces liegen, und ihre Endpunkte.

[`Surface::intersect`](#surfaceintersect) mit einer [`SearchRegion`](#searchregion) aus den entrollten (u, v)-Bereichen beider Faces und ihren Boxen, `Hints.through` = through und `Hints.known` = known; Toleranz ist das Maximum der Toleranzen der Edges beider Faces und der linearen Auflösung. Die Äste sind an jedem Hinweispunkt geteilt und werden zusätzlich dort geteilt, wo sie den Parameterbereich eines Face verlassen.

Beschneiden: [`FaceRef::classify`](#facerefclassify) in beiden Faces an der Mitte jedes Teilstücks; `Inside` in beiden ergibt ein [`FacePiece`](#facepiece), `Outside` in einem wird verworfen. Bekannte Äste kommen unverändert zurück. Weil die Stücke an den Hinweispunkten enden, enden die Schnittkurven zweier Faces, die eine Edge teilen, an derselben Stelle.

Scheitert mit dem Fehler von [`Surface::intersect`](#surfaceintersect), und mit `NotConverged`, wenn ein Stück, das kein bekannter Ast ist, an seiner Mitte `Boundary` liefert (Widerspruch zur Frage niedrigerer Dimension).

**Ruft auf:** [FaceRef::uv\_box](#facerefuv_box), [SurfaceEval::box](#surfaceevalbox), [Surface::intersect](#surfaceintersect), [PCurveEval::eval](#pcurveevaleval), [FaceRef::classify](#facerefclassify)

## FaceSource

*trait* `FaceSource` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Das Interface, über das die Face-Algorithmen ein Face lesen, damit es jeden Algorithmus nur einmal gibt, für angelegte Faces ([`FaceRef`](#faceref_3)) wie für geplante ([`FaceSpecRef`](#facespecref_2), ein [`FaceSpec`](#facespec_1) mit seiner World). Implementiert von [`FaceRef`](#faceref_3) (liest über die Arena) und [`FaceSpecRef`](#facespecref_2) (liest direkt aus den [`LaneSpec`](#lanespec)); generisch übergeben, also ohne dynamischen Aufruf in den Schleifen über die Lanes. Eine Lane wird über ihre Stelle [`LanePos`](#lanepos) angesprochen, weil ein geplantes Face keine LaneIds hat. Liegt im Modul `FaceAlgorithms`.

**Implementiert von:** [FaceRef](#faceref_3), [FaceSpecRef](#facespecref_2)

**Methoden:** [facing](#facesourcefacing) · [lane\_count](#facesourcelane_count) · [lane\_direction](#facesourcelane_direction) · [lane\_edge](#facesourcelane_edge) · [lane\_pcurve](#facesourcelane_pcurve) · [loop\_count](#facesourceloop_count) · [surface](#facesourcesurface) · [uv\_box](#facesourceuv_box) · [uv\_tangent](#facesourceuv_tangent) · [world](#facesourceworld)

### FaceSource::facing

```
def facing -> Facing
```

**Eingabe:** keine

**Ausgabe:** [Facing](#facing): Ob die Normale der Surface aus dem Material zeigt (`Outward`) oder hinein (`Inward`).

Liefert das `facing` des Face. Die Algorithmen brauchen es selten selbst, weil [`FaceSource::uv_tangent`](#facesourceuv_tangent) es schon anwendet.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSource::lane\_count

```
def lane_count(usize loop) -> usize
```

**Eingabe:**

- `loop` (usize): Index des Loops, kleiner als `loop_count`.

**Ausgabe:** usize: Anzahl der Lanes dieses Loops.

Anzahl der Lanes im Loop loop. Vorbedingung: loop < `loop_count`.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSource::lane\_direction

```
def lane_direction(LanePos lane) -> Direction
```

**Eingabe:**

- `lane` ([LanePos](#lanepos)): Stelle der Lane im Face.

**Ausgabe:** [Direction](#direction): `Along` oder `Against` relativ zur Curve der Edge.

Die Laufrichtung der Lane gegenüber ihrer Edge.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSource::lane\_edge

```
def lane_edge(LanePos lane) -> EdgeRef
```

**Eingabe:**

- `lane` ([LanePos](#lanepos)): Stelle der Lane im Face.

**Ausgabe:** [EdgeRef](#edgeref_3): Die Edge der Lane, mit Curve, Bereich und Toleranz.

Die Edge, die die Lane durchläuft; bei einem [`FaceSpecRef`](#facespecref_2) aus `LaneSpec.edge`. Liefert Curve und Toleranz für den Rand im Raum.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSource::lane\_pcurve

```
def lane_pcurve(LanePos lane) -> &PCurve
```

**Eingabe:**

- `lane` ([LanePos](#lanepos)): Stelle der Lane im Face.

**Ausgabe:** &[PCurve](#pcurve_1): Die PCurve der Lane auf der Surface, im Parameter der Curve der Edge.

Die PCurve der Lane; bei einem [`FaceSpecRef`](#facespecref_2) aus `LaneSpec.pcurve`.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSource::loop\_count

```
def loop_count -> usize
```

**Eingabe:** keine

**Ausgabe:** usize: Anzahl der Loops, 0 z. B. bei einer ganzen Kugel.

Anzahl der Loops des Face; zusammen mit [`FaceSource::lane_count`](#facesourcelane_count) lassen sich alle [`LanePos`](#lanepos) in fester Reihenfolge durchlaufen.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSource::surface

```
def surface -> &Surface
```

**Eingabe:** keine

**Ausgabe:** &[Surface](#surface_1): Die Surface des Face.

Liefert die Surface des Face bzw. des [`FaceSpec`](#facespec_1), ohne Orientierung.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSource::uv\_box

```
def uv_box -> Box2
```

**Eingabe:** keine

**Ausgabe:** [Box2](#box2): Entrollter (u, v)-Bereich des Face.

Wie [`FaceRef::uv_box`](#facerefuv_box) der orientierten Geometrie: Vereinigung der Boxen der PCurves aller Lanes, ohne Loop der Definitionsbereich der Surface. Kostet O(Lanes); der Aufrufer hält das Ergebnis selbst.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSource::uv\_tangent

```
def uv_tangent(LanePos lane, f64 t) -> Vec2
```

**Eingabe:**

- `lane` ([LanePos](#lanepos)): Stelle der Lane im Face.
- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** [Vec2](#vec2): Tangente in (u, v), so dass das Face links liegt.

Wie [`LaneRef::uv_tangent`](#lanerefuv_tangent) der orientierten Geometrie: Tangente der PCurve, bei `Against` negiert, bei `Inward` noch einmal, so dass das Face in (u, v) links liegt. Bei einem [`FaceSpecRef`](#facespecref_2) über [`FaceSpecRef::spec_uv_tangent`](#facespecrefspec_uv_tangent), damit die Vorzeichenregel an einer Stelle bleibt.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSource::world

```
def world -> &World
```

**Eingabe:** keine

**Ausgabe:** &[World](#world_2): Die World, auf deren Edges die Lanes verweisen.

Liefert die World des Face, z. B. um Curve und Toleranz einer Edge zu lesen.

**Ruft auf:** nichts, was die Architektur nennt

## FaceSpecRef

*extension* `FaceSpecRef` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md · *nur im Text beschrieben*

Extension von [FaceSpecRef](#facespecref_2) in der Schicht Face-Algorithmen.

Dieselben Face-Algorithmen wie an [`FaceRef`](#faceref_3) für ein geplantes Face ([`FaceSpec`](#facespec_1) mit seiner World), damit der Blend seine Sheet-Stücke teilen und klassifizieren kann, bevor er sie anlegt, ohne dass es zwei Implementierungen gibt, die sich widersprechen könnten. Die Doku nennt sie nur im Text; es ist jeweils dieselbe generische Implementierung über [`FaceSource`](#facesource), die ihre Lanes direkt aus den [`LaneSpec`](#lanespec) liest. Liegt im Modul `FaceAlgorithms`.

**Methoden:** [classify](#facespecrefclassify) · [classify\_against](#facespecrefclassify_against) · [coincidence](#facespecrefcoincidence) · [crossings](#facespecrefcrossings) · [inner\_point](#facespecrefinner_point) · [intersect](#facespecrefintersect)

### FaceSpecRef::classify

*nur im Text beschrieben*

```
def classify(Vec2 uv) -> Containment
```

**Eingabe:**

- `uv` ([Vec2](#vec2)): Punkt im (u, v)-Raum der Surface des [`FaceSpec`](#facespec_1).

**Ausgabe:** [Containment](#containment): Lage des Punkts gegenüber dem geplanten Face.

Wie [`FaceRef::classify`](#facerefclassify), über [`FaceSource`](#facesource) auf dem [`FaceSpec`](#facespec_1). Kosten O(Lanes × Verschiebungen um Perioden), keine Allokation.

**Ruft auf:** [FaceSource::lane\_edge](#facesourcelane_edge), [FaceSource::lane\_pcurve](#facesourcelane_pcurve), [FaceSource::uv\_tangent](#facesourceuv_tangent), [SurfaceEval::eval](#surfaceevaleval), [CurveEval::box](#curveevalbox), [Curve::project](#curveproject), [Bug::raise](#bugraise)

### FaceSpecRef::classify\_against

*nur im Text beschrieben*

```
def classify_against(LoopSpec loops[], Vec2 uv) -> Containment
```

**Eingabe:**

- `loops` ([LoopSpec](#loopspec)[]): Die Loops, gegen deren Region geprüft wird; darf leer sein.
- `uv` ([Vec2](#vec2)): Punkt im (u, v)-Raum.

**Ausgabe:** [Containment](#containment): Lage des Punkts gegenüber der Region, die loops auf Surface und facing des [`FaceSpec`](#facespec_1) beranden würden.

Wie [`FaceRef::classify_against`](#facerefclassify_against), mit Surface und facing des [`FaceSpec`](#facespec_1) und der Richtung aus [`FaceSpecRef::spec_uv_tangent`](#facespecrefspec_uv_tangent). Gleiche Vorbedingungen.

**Ruft auf:** [FaceSpecRef::spec\_uv\_tangent](#facespecrefspec_uv_tangent), [SurfaceEval::eval](#surfaceevaleval), [CurveEval::box](#curveevalbox), [Curve::project](#curveproject)

### FaceSpecRef::coincidence

*nur im Text beschrieben*

```
def coincidence(FaceSource other) -> Result<Orientation?, IntersectionError>
```

**Eingabe:**

- `other` ([FaceSource](#facesource)): Das zweite Face, ein [`FaceRef`](#faceref_3) oder [`FaceSpecRef`](#facespecref_2).

**Ausgabe:** Result&lt;[Orientation](#orientation)?, [IntersectionError](#intersectionerror)&gt;: `Same` oder `Opposite`, wenn beide aufeinanderliegen, sonst leer.

Wie [`FaceRef::coincidence`](#facerefcoincidence), für jede Kombination aus [`FaceRef`](#faceref_3) und [`FaceSpecRef`](#facespecref_2).

**Ruft auf:** [Surface::max\_distance](#surfacemax_distance), [FaceSpecRef::classify](#facespecrefclassify), [FaceSpecRef::normal](#facespecrefnormal), [Vec3::dot](#vec3dot)

### FaceSpecRef::crossings

*nur im Text beschrieben*

```
def crossings(PCurve pcurve, f64 t0, f64 t1, f64 tol) -> Result<Crossing[], IntersectionError>
```

**Eingabe:**

- `pcurve` ([PCurve](#pcurve_1)): Kurve im Parameterraum des [`FaceSpec`](#facespec_1).
- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.
- `tol` (f64): Toleranz der Kurve, die pcurve beschreibt.

**Ausgabe:** Result&lt;[Crossing](#crossing)[], [IntersectionError](#intersectionerror)&gt;: Die Stellen, an denen pcurve den Rand trifft, nach t0 aufsteigend.

Wie [`FaceRef::crossings`](#facerefcrossings); der Blend verfolgt damit Kontaktkurven auf seinen Sheet-Stücken.

**Ruft auf:** [CurveEval::box](#curveevalbox), [Curve::intersect\_curve](#curveintersect_curve), [FaceSource::uv\_tangent](#facesourceuv_tangent), [FaceSpecRef::classify](#facespecrefclassify)

### FaceSpecRef::inner\_point

*nur im Text beschrieben*

```
def inner_point -> Vec2
```

**Eingabe:** keine

**Ausgabe:** [Vec2](#vec2): Ein Punkt sicher im Inneren des geplanten Face.

Wie [`FaceRef::inner_point`](#facerefinner_point); ein Bug, wenn kein Kandidat ein Stück `Inside` hat.

**Ruft auf:** [FaceSpecRef::uv\_box](#facespecrefuv_box), [FaceSpecRef::crossings](#facespecrefcrossings), [FaceSpecRef::classify](#facespecrefclassify), [Bug::raise](#bugraise)

### FaceSpecRef::intersect

*nur im Text beschrieben*

```
def intersect(FaceSource other, Vec3 through[], IntersectionBranch known[]) -> Result<FaceIntersection, IntersectionError>
```

**Eingabe:**

- `other` ([FaceSource](#facesource)): Das zweite Face, ein [`FaceRef`](#faceref_3) oder [`FaceSpecRef`](#facespecref_2), generisch übergeben.
- `through` ([Vec3](#vec3)[]): Punkte, an denen Stücke enden.
- `known` ([IntersectionBranch](#intersectionbranch)[]): Schon bekannte Äste.

**Ausgabe:** Result&lt;[FaceIntersection](#faceintersection), [IntersectionError](#intersectionerror)&gt;: Die Stücke der Schnittkurven in beiden Faces.

Wie [`FaceRef::intersect`](#facerefintersect), für jede Kombination aus [`FaceRef`](#faceref_3) und [`FaceSpecRef`](#facespecref_2); im Blend für den Schnitt eines Sheet-Stücks mit einem Face des Bodys oder einem anderen Sheet-Stück.

**Ruft auf:** [Surface::intersect](#surfaceintersect), [FaceSpecRef::classify](#facespecrefclassify), [FaceRef::classify](#facerefclassify)

## LaneSpan

*value class* `LaneSpan` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Der Abschnitt einer Lane, den eine PCurve trifft oder entlangläuft, Teil eines [`Crossing`](#crossing). Invariante: lane_t0 ≤ lane_t1 im Bereich der Edge; hergestellt von [`FaceRef::crossings`](#facerefcrossings). Liegt im Modul `FaceAlgorithms`.

**Größe:** 32 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `lane` | [LanePos](#lanepos) | 16 B | Stelle der getroffenen Lane im Face. |
| `lane_t0` | f64 | 8 B | Parameter der Edge, wo die PCurve auf diese Lane trifft. |
| `lane_t1` | f64 | 8 B | Parameter, wo sie die Lane verlässt; gleich lane_t0 bei einem Treffer in einem Punkt. |

## Transition

*enum* `Transition` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Die Richtung, in der eine PCurve an einem [`Crossing`](#crossing) den Rand eines Face überquert; für eine Verfolgung (z. B. im Blend) zählen nur `Entering` und `Leaving`. Liegt im Modul `FaceAlgorithms`.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Entering` | – | 0 B | Die PCurve läuft von außen ins Face. |
| `Leaving` | – | 0 B | Die PCurve läuft aus dem Face hinaus. |
| `Touching` | – | 0 B | Kein Seitenwechsel: Die PCurve berührt den Rand oder läuft ein Stück entlang und zurück; für eine Verfolgung kein Ereignis. |

## VertexRef

*extension* `VertexRef` · Modul `FaceAlgorithms` · Quelle: face-algorithmen.md

Extension von [VertexRef](#vertexref_3) in der Schicht Face-Algorithmen.

Die Fragen niedriger Dimension an einem Vertex, die Boolean und Blend vor dem Schnitt zweier Faces stellen: liegt er im Inneren einer Edge oder eines Face. Jede verwendet die Summe der Toleranzen beider Objekte und liefert nur, was im Inneren liegt, damit jede Stelle genau eine Quelle hat. Liegt im Modul `FaceAlgorithms`.

**Methoden:** [on\_edge](#vertexrefon_edge) · [on\_face](#vertexrefon_face)

### VertexRef::on\_edge

```
def on_edge(EdgeRef edge) -> f64?
```

**Eingabe:**

- `edge` ([EdgeRef](#edgeref_3)): Die Edge, gegen die der Vertex geprüft wird.

**Ausgabe:** f64?: Parameter des nächsten Punkts der Edge, oder leer.

Projiziert den Point des Vertex mit [`Curve::project`](#curveproject) auf die Curve der Edge über [t0, t1]. Liefert den Parameter, wenn der nächste Punkt im Inneren der Edge liegt (nicht innerhalb der Toleranz eines ihrer Vertices am Ende) und höchstens die Summe der Toleranzen von Vertex und Edge entfernt ist, sonst leer.

**Ruft auf:** [VertexRef::point](#vertexrefpoint), [Curve::project](#curveproject)

### VertexRef::on\_face

```
def on_face(FaceRef face) -> Vec2?
```

**Eingabe:**

- `face` ([FaceRef](#faceref_3)): Das Face, gegen das der Vertex geprüft wird; laut Doku auch ein [`FaceSpecRef`](#facespecref_2).

**Ausgabe:** [Vec2](#vec2)?: (u, v) des nächsten Punkts der Surface, oder leer.

Projiziert den Point mit [`Surface::project`](#surfaceproject) über `uv_box` des Face auf die Surface. Liefert (u, v), wenn der Abstand höchstens die Summe der Toleranz des Vertex und der linearen Auflösung ist und [`FaceRef::classify`](#facerefclassify) dort `Inside` liefert; `Boundary` gehört der Frage niedrigerer Dimension ([`VertexRef::on_edge`](#vertexrefon_edge)).

**Ruft auf:** [VertexRef::point](#vertexrefpoint), [FaceRef::uv\_box](#facerefuv_box), [Surface::project](#surfaceproject), [FaceRef::classify](#facerefclassify)

# Orientierte Geometrie

Geometrie in der Orientierung der Topologie: die einzige Stelle, die `facing` und `direction` anwendet.

[EdgeRef](#edgeref_2) · [FaceRef](#faceref_2) · [FaceSpecRef](#facespecref_1) · [LaneRef](#laneref) · [VertexRef](#vertexref_2)

## EdgeRef

*extension* `EdgeRef` · Modul `OrientedGeometry` · Quelle: orientierte-geometrie.md

Extension von [EdgeRef](#edgeref_3) in der Schicht Orientierte Geometrie.

Punkt und Tangente einer Edge am lesenden Handle [`EdgeRef`](#edgeref_3), in Richtung der Edge (steigender Parameter), ohne Orientierung einer Lane. Liegt im Modul `OrientedGeometry`.

**Methoden:** [point](#edgerefpoint) · [tangent](#edgereftangent)

### EdgeRef::point

```
def point(f64 t) -> Point
```

**Eingabe:**

- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** Point: Der Punkt der Curve bei t.

curve(t), über [`CurveEval::eval`](#curveevaleval). O(1).

**Ruft auf:** [CurveEval::eval](#curveevaleval)

### EdgeRef::tangent

```
def tangent(f64 t) -> Vec3
```

**Eingabe:**

- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** [Vec3](#vec3): Tangente in Richtung steigenden Parameters.

Erste Ableitung der Curve ([`CurveEval::derivatives`](#curveevalderivatives), `at(1)`), in Richtung der Edge, ohne Orientierung. O(1).

**Ruft auf:** [CurveEval::derivatives](#curveevalderivatives), [CurveDerivatives::at](#curvederivativesat)

## FaceRef

*extension* `FaceRef` · Modul `OrientedGeometry` · Quelle: orientierte-geometrie.md

Extension von [FaceRef](#faceref_3) in der Schicht Orientierte Geometrie.

Die orientierte Geometrie am lesenden Handle [`FaceRef`](#faceref_3): Normale, Punkt und (u, v)-Bereich eines Face sowie die (u, v)-Tangente einer Lane, die erst noch eingefügt wird. Die Schicht ist die einzige Stelle, die `facing` auf Geometrie anwendet; sie liefert Werte, entscheidet nie mit Toleranz und speichert nichts. Liegt im Modul `OrientedGeometry`.

**Methoden:** [normal](#facerefnormal) · [point](#facerefpoint) · [spec\_uv\_tangent](#facerefspec_uv_tangent) · [uv\_box](#facerefuv_box)

### FaceRef::normal

```
def normal(Vec2 uv) -> Vec3
```

**Eingabe:**

- `uv` ([Vec2](#vec2)): Punkt im (u, v)-Raum der Surface.

**Ausgabe:** [Vec3](#vec3): Normale des Face, aus dem Material heraus bzw. bei Sheets zur Vorderseite.

Die Normale der Surface ([`SurfaceEval::normal`](#surfaceevalnormal), an Polen als Grenzwert), bei `facing` = `Inward` negiert. O(1).

**Ruft auf:** [SurfaceEval::normal](#surfaceevalnormal)

### FaceRef::point

```
def point(Vec2 uv) -> Vec3
```

**Eingabe:**

- `uv` ([Vec2](#vec2)): Punkt im (u, v)-Raum der Surface.

**Ausgabe:** [Vec3](#vec3): Der Punkt der Surface im Raum.

[`SurfaceEval::eval`](#surfaceevaleval) an uv, ohne Orientierung. O(1).

**Ruft auf:** [SurfaceEval::eval](#surfaceevaleval)

### FaceRef::spec\_uv\_tangent

```
def spec_uv_tangent(LaneSpec lane, f64 t) -> Vec2
```

**Eingabe:**

- `lane` ([LaneSpec](#lanespec)): Eine Lane, die erst noch in dieses Face eingefügt wird.
- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** [Vec2](#vec2): Tangente in (u, v), so dass das Face links liegt.

Wie [`LaneRef::uv_tangent`](#lanerefuv_tangent), aber mit lane.direction, lane.pcurve und dem facing dieses Face: Ableitung der PCurve, bei `Against` negiert, bei `Inward` noch einmal. Für [`FaceRef::classify_against`](#facerefclassify_against) gegen Loops, die es noch nicht gibt. O(1).

**Ruft auf:** [PCurveEval::derivatives](#pcurveevalderivatives), [PCurveDerivatives::at](#pcurvederivativesat)

### FaceRef::uv\_box

```
def uv_box -> Box2
```

**Eingabe:** keine

**Ausgabe:** [Box2](#box2): Entrollter (u, v)-Bereich des Face.

Vereinigung der Boxen der PCurves aller Lanes über ihre Bereiche [t0, t1] ([`PCurveEval::box`](#pcurveevalbox)), entrollt; ohne Loop der Definitionsbereich der Surface. Für [`SearchRegion`](#searchregion) und Tessellierung.

Kosten: O(Lanes des Face); der Aufrufer berechnet es einmal und hält es selbst, weil die Schicht keinen Zustand hat.

**Ruft auf:** [PCurveEval::box](#pcurveevalbox), [Box2::union](#box2union), [SurfaceEval::domain](#surfaceevaldomain)

## FaceSpecRef

*extension* `FaceSpecRef` · Modul `OrientedGeometry` · Quelle: orientierte-geometrie.md

Extension von [FaceSpecRef](#facespecref_2) in der Schicht Orientierte Geometrie.

Dieselben Methoden der orientierten Geometrie wie an [`FaceRef`](#faceref_3) für ein geplantes Face, mit surface und facing des [`FaceSpec`](#facespec_1); `spec_uv_tangent` gilt hier auch für die eigenen Lanes des [`FaceSpec`](#facespec_1). Liegt im Modul `OrientedGeometry`.

**Methoden:** [normal](#facespecrefnormal) · [point](#facespecrefpoint) · [spec\_uv\_tangent](#facespecrefspec_uv_tangent) · [uv\_box](#facespecrefuv_box)

### FaceSpecRef::normal

```
def normal(Vec2 uv) -> Vec3
```

**Eingabe:**

- `uv` ([Vec2](#vec2)): Punkt im (u, v)-Raum der Surface des [`FaceSpec`](#facespec_1).

**Ausgabe:** [Vec3](#vec3): Normale des geplanten Face aus dem Material heraus.

Wie [`FaceRef::normal`](#facerefnormal): [`SurfaceEval::normal`](#surfaceevalnormal), bei `Inward` negiert.

**Ruft auf:** [SurfaceEval::normal](#surfaceevalnormal)

### FaceSpecRef::point

```
def point(Vec2 uv) -> Vec3
```

**Eingabe:**

- `uv` ([Vec2](#vec2)): Punkt im (u, v)-Raum.

**Ausgabe:** [Vec3](#vec3): Der Punkt der Surface im Raum.

Wie [`FaceRef::point`](#facerefpoint): [`SurfaceEval::eval`](#surfaceevaleval), ohne Orientierung.

**Ruft auf:** [SurfaceEval::eval](#surfaceevaleval)

### FaceSpecRef::spec\_uv\_tangent

```
def spec_uv_tangent(LaneSpec lane, f64 t) -> Vec2
```

**Eingabe:**

- `lane` ([LaneSpec](#lanespec)): Eine Lane des [`FaceSpec`](#facespec_1) oder eine, die eingefügt werden soll.
- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** [Vec2](#vec2): Tangente in (u, v), so dass das Face links liegt.

Wie [`FaceRef::spec_uv_tangent`](#facerefspec_uv_tangent), mit dem facing des [`FaceSpec`](#facespec_1); liefert auch [`FaceSource::uv_tangent`](#facesourceuv_tangent) der eigenen Lanes eines [`FaceSpecRef`](#facespecref_2).

**Ruft auf:** [PCurveEval::derivatives](#pcurveevalderivatives), [PCurveDerivatives::at](#pcurvederivativesat)

### FaceSpecRef::uv\_box

```
def uv_box -> Box2
```

**Eingabe:** keine

**Ausgabe:** [Box2](#box2): Entrollter (u, v)-Bereich des geplanten Face.

Wie [`FaceRef::uv_box`](#facerefuv_box), über die PCurves seiner [`LaneSpec`](#lanespec). Kosten O(Lanes).

**Ruft auf:** [PCurveEval::box](#pcurveevalbox), [Box2::union](#box2union), [SurfaceEval::domain](#surfaceevaldomain)

## LaneRef

*extension* `LaneRef` · Modul `OrientedGeometry` · Quelle: orientierte-geometrie.md

Extension von [LaneRef](#laneref_1) in der Schicht Orientierte Geometrie.

Die orientierte Geometrie am lesenden Handle [`LaneRef`](#laneref_1): Tangente im Raum und in (u, v), Richtung ins Face, Normalkrümmung und Anfang und Ende in Laufrichtung, jeweils nach der Vorzeichentabelle mit `facing` des Face und `direction` der Lane. t ist überall der Parameter der Curve der Edge, der auch für die PCurve gilt. Liegt im Modul `OrientedGeometry`.

**Methoden:** [end\_point](#lanerefend_point) · [inward](#lanerefinward) · [normal\_curvature](#lanerefnormal_curvature) · [start\_point](#lanerefstart_point) · [tangent](#lanereftangent) · [uv\_tangent](#lanerefuv_tangent)

### LaneRef::end\_point

```
def end_point -> Point
```

**Eingabe:** keine

**Ausgabe:** Point: Ende der Lane in Laufrichtung.

Bei `Along` curve(t1), bei `Against` curve(t0). O(1).

**Ruft auf:** [CurveEval::eval](#curveevaleval)

### LaneRef::inward

```
def inward(f64 t) -> Vec3
```

**Eingabe:**

- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** [Vec3](#vec3): Richtung ins Face hinein, in der Fläche senkrecht zur Lane.

Normale × Tangente, mit [`FaceRef::normal`](#facerefnormal) des Face an `pcurve(t)` und [`LaneRef::tangent`](#lanereftangent): Links der Tangente, aus Richtung der Normale gesehen, liegt das Face. Gebraucht für das Vorzeichen in [`EdgeRef::convexity`](#edgerefconvexity). O(1).

**Ruft auf:** [PCurveEval::eval](#pcurveevaleval), [FaceRef::normal](#facerefnormal), [LaneRef::tangent](#lanereftangent), [Vec3::cross](#vec3cross)

### LaneRef::normal\_curvature

```
def normal_curvature(f64 t) -> f64?
```

**Eingabe:**

- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** f64?: Normalkrümmung der Surface in Richtung der Lane, bezogen auf die Normale des Face; leer an einem Pol.

[`SurfaceEval::derivatives`](#surfaceevalderivatives) bis Ordnung 2 an `pcurve(t)`, daraus [`SurfaceDerivatives::fundamental_forms`](#surfacederivativesfundamental_forms) und [`FundamentalForms::normal_curvature`](#fundamentalformsnormal_curvature) in Richtung pcurve′(t), bei `Inward` negiert. Positiv, wo sich die Fläche zur Normale des Face hin krümmt (eine Kugel mit Radius r und Normale nach außen hat −1/r).

Unabhängig von direction, weil die Normalkrümmung quadratisch in der Richtung ist. Leer, wo die Fundamentalformen leer sind (an einem Pol). Für Verrundungen. O(1).

**Ruft auf:** [PCurveEval::eval](#pcurveevaleval), [PCurveEval::derivatives](#pcurveevalderivatives), [SurfaceEval::derivatives](#surfaceevalderivatives), [SurfaceDerivatives::fundamental\_forms](#surfacederivativesfundamental_forms), [FundamentalForms::normal\_curvature](#fundamentalformsnormal_curvature)

### LaneRef::start\_point

```
def start_point -> Point
```

**Eingabe:** keine

**Ausgabe:** Point: Anfang der Lane in Laufrichtung.

Bei `Along` curve(t0), bei `Against` curve(t1). O(1).

**Ruft auf:** [CurveEval::eval](#curveevaleval)

### LaneRef::tangent

```
def tangent(f64 t) -> Vec3
```

**Eingabe:**

- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** [Vec3](#vec3): Tangente der Curve in Laufrichtung der Lane.

Erste Ableitung der Curve ([`CurveEval::derivatives`](#curveevalderivatives) bis Ordnung 1, `at(1)`), bei `Against` negiert; nicht normiert. O(1).

**Ruft auf:** [CurveEval::derivatives](#curveevalderivatives), [CurveDerivatives::at](#curvederivativesat)

### LaneRef::uv\_tangent

```
def uv_tangent(f64 t) -> Vec2
```

**Eingabe:**

- `t` (f64): Parameter der Curve der Edge.

**Ausgabe:** [Vec2](#vec2): Tangente der PCurve so, dass das Face in (u, v) links liegt.

Erste Ableitung der PCurve ([`PCurveEval::derivatives`](#pcurveevalderivatives), `at(1)`), bei `Against` negiert und bei `Inward` noch einmal, weil man bei `Inward` von der anderen Seite auf die Fläche schaut und links und rechts in (u, v) tauschen. Der Punkt-im-Face-Test verlässt sich darauf und braucht facing nicht zu kennen. O(1).

**Ruft auf:** [PCurveEval::derivatives](#pcurveevalderivatives), [PCurveDerivatives::at](#pcurvederivativesat)

## VertexRef

*extension* `VertexRef` · Modul `OrientedGeometry` · Quelle: orientierte-geometrie.md

Extension von [VertexRef](#vertexref_3) in der Schicht Orientierte Geometrie.

Der Punkt eines Vertex am lesenden Handle [`VertexRef`](#vertexref_3). Liegt im Modul `OrientedGeometry`.

**Methoden:** [point](#vertexrefpoint)

### VertexRef::point

```
def point -> Point
```

**Eingabe:** keine

**Ausgabe:** Point: Der Point des Vertex.

Liefert den gespeicherten Point des Vertex. Nur deklariert; ohne Auswertung, O(1).

**Ruft auf:** nichts, was die Architektur nennt

# Topologie

World, Bodies bis Vertices, Handles, IDs und alle Änderungen der Topologie. Kombinatorisch, wertet keine Geometrie aus.

[BlendKind](#blendkind) · [Body](#body) · [BodyId](#bodyid) · [BodyKind](#bodykind) · [BodyMut](#bodymut) · [BodyRef](#bodyref_2) · [Closedness](#closedness) · [Direction](#direction) · [Edge](#edge) · [EdgeId](#edgeid) · [EdgeMut](#edgemut) · [EdgeRef](#edgeref_3) · [Face](#face) · [FaceId](#faceid) · [FaceMut](#facemut) · [FaceRef](#faceref_3) · [FaceSpec](#facespec_1) · [FaceSpecRef](#facespecref_2) · [Facing](#facing) · [Lane](#lane) · [LaneId](#laneid) · [LaneMut](#lanemut) · [LanePos](#lanepos) · [LaneRef](#laneref_1) · [LaneSpec](#lanespec) · [Loop](#loop) · [LoopId](#loopid) · [LoopMut](#loopmut) · [LoopRef](#loopref) · [LoopSpec](#loopspec) · [Shell](#shell) · [ShellId](#shellid) · [ShellMut](#shellmut) · [ShellRef](#shellref) · [Vertex](#vertex) · [VertexId](#vertexid) · [VertexMut](#vertexmut) · [VertexRef](#vertexref_3) · [World](#world_2)

## BlendKind

*enum* `BlendKind` · Modul `Topology` · Quelle: topologie.md

Attribut eines Blend-Face: hält fest, dass ein Face eine Verrundung, Fase oder Eckfläche ist, weil das aus der Geometrie nur mit Toleranz zu erkennen wäre (analytische Fälle bleiben analytische Typen). Gesetzt von der Operation, die den Blend baut, beim Anlegen ([`World::add_face!`](#worldadd_face)) oder später mit [`FaceMut::set_blend!`](#facemutset_blend), bei Importen durch ein geometrisches Erkennen; geerbt beim Teilen. `deep_check` prüft, dass ein Face mit `Section` genau zwei tangentiale Kontakt-Edges hat. Verworfen: nur der Name, nur Erkennen auf Anfrage. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Pointer + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Section` | Shared&lt;[BlendSection](#blendsection)&gt; section | 8 B + Heap: 16 B + Größe von [`BlendSection`](#blendsection) je geteiltem Objekt | Verrundung oder Fase entlang einer Kante mit Querschnitt und Verläufen; bei einem prozeduralen Blend dasselbe Objekt wie in `BlendSurface.section`. |
| `Corner` | – | nur Tag | Eckfläche, an der drei oder mehr Blends zusammenlaufen. |

## Body

*class* `Body` · Modul `Topology` · Quelle: topologie.md

Das Objekt, mit dem der Anwender arbeitet: ein zusammenhängendes Stück, Solid oder Sheet, mit genau einer äußeren Shell (der ersten) und beliebig vielen inneren Shells (Hohlräume); ein Sheet hat genau eine Shell und keine inneren. Zerlegt eine Operation einen Body, legt sie weitere Bodies in derselben World an und hängt Shells um; mehrere Stücke als Einheit sind Sache der Features. Kein Verweis auf seine World. Invarianten: Die Rolle der Shells steht in der Reihenfolge, hergestellt von [`World::add_shell!`](#worldadd_shell), [`World::move_shell!`](#worldmove_shell) und [`World::set_outer_shell!`](#worldset_outer_shell); der Body hat immer einen Namen, gesetzt von [`World::add_body!`](#worldadd_body). Attribute werden überall über Getter gelesen und nur im Topologie-Modul geschrieben. Liegt im Modul der Topologie.

**Größe:** 32 B; bei mehr als `BODY_SHELLS_INLINE` = 2 Shells zusätzlich 4 B pro Shell (Heap); typisch 1 Shell

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `kind` | [BodyKind](#bodykind) | 1 B (+ 7 B Polster) | Ob der Body Material begrenzt (Solid) oder ein Sheet ist. |
| `name` | [Name](#name) | 8 B | Name für das Topological Naming, beim Anlegen vergeben. |
| `shells` | [ShellId](#shellid) shells[BODY_SHELLS_INLINE+] | 16 B (2 × 4 B + 8 B); mehr als 2 Elemente: alle auf dem Heap, 4 B pro Element; typisch 1 | Die Shells, die erste ist die äußere, alle weiteren begrenzen Hohlräume. |

## BodyId

*value class* `BodyId` · Modul `Topology` · Quelle: topologie.md

ID eines [`Body`](#body) in seiner Arena der [`World`](#world_2): ein eigener Typ pro Objektart, damit z. B. eine [`FaceId`](#faceid) nicht als [`ShellId`](#shellid) verwendet werden kann. Gilt nur innerhalb ihrer World, dort aber über alle Bodies hinweg, und in allen Versionen der Familie; neue Objekte bekommen bei jeder Regenerierung andere IDs. Gespeichert wird `index + 1` in einem Typ ohne Null (z. B. `NonZeroU32` in Rust), damit `BodyId?` kein Tag braucht und die Arena leere Plätze ohne Tag darstellt; [`Id::from_index`](#idfrom_index) und [`Id::index`](#idindex) rechnen die 1 um. IDs verlassen den Kernel nie, die öffentliche Schnittstelle verwendet Namen. Liegt im Modul der Topologie.

**Größe:** 4 B; `BodyId?` ebenfalls 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Der gespeicherte Wert, `index + 1` des Platzes in der Arena, nie 0. |

## BodyKind

*enum* `BodyKind` · Modul `Topology` · Quelle: topologie.md

Art eines Bodys: Solid oder Sheet. Bestimmt, welche Invarianten `check_topology` verlangt (Shells eines Solids geschlossen, ein Sheet hat genau eine Shell). Ein geschlossenes Sheet kann dieselbe Topologie haben wie ein Solid, der Unterschied liegt nur hier. Liegt im Modul der Topologie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Solid` | – | nur Tag | Die Shells begrenzen Material, alle sind geschlossen, jede Edge hat genau zwei Lanes. |
| `Sheet` | – | nur Tag | Kein Material; die eine Shell ist offen oder geschlossen, Rand-Edges haben eine Lane. |

## BodyMut

*class* `BodyMut` · Modul `Topology` · Quelle: topologie.md · *nur im Text beschrieben*

Schreibender Handle auf einen [`Body`](#body), geliefert von [`World::body_mut!`](#worldbody_mut). Exklusiv: Solange er existiert, gibt es keinen anderen Handle auf diese World. Seine Setter gehören zum Topologie-Modul und halten die World konsistent; Beziehungen ändern nur die Methoden der World, neue Objekte werden nie über einen Handle angelegt. Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Setter sind für diese Objektart nicht beschrieben. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &mut [World](#world_2) | 8 B | Die World, in die geschrieben wird, exklusiv geborgt. |
| `id` | [BodyId](#bodyid) | 4 B (+ 4 B Polster) | Die ID des [`Body`](#body). |

## BodyRef

*class* `BodyRef` · Modul `Topology` · Quelle: topologie.md · *nur im Text beschrieben*

Lesender Handle auf einen [`Body`](#body), geliefert von [`World::body`](#worldbody). Speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach, und beantwortet kombinatorische Fragen (Verweisen folgen). Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Was Geometrie in der Orientierung auswertet oder Algorithmen höherer Schichten, hängt als Extension an diesem Handle. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &[World](#world_2) | 8 B | Die World, in der nachgeschlagen wird. |
| `id` | [BodyId](#bodyid) | 4 B (+ 4 B Polster) | Die ID des [`Body`](#body). |

**Methoden:** [kind](#bodyrefkind) · [name](#bodyrefname) · [shells](#bodyrefshells)

### BodyRef::kind

*nur im Text beschrieben*

```
def kind -> BodyKind
```

**Eingabe:** keine

**Ausgabe:** [BodyKind](#bodykind): Die Art des Bodys, Solid oder Sheet

Die Art des Bodys, Solid oder Sheet. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### BodyRef::name

*nur im Text beschrieben*

```
def name -> &Name
```

**Eingabe:** keine

**Ausgabe:** &[Name](#name): Der Name des Bodys

Der Name des Bodys. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### BodyRef::shells

*nur im Text beschrieben*

```
def shells -> ShellRef[]
```

**Eingabe:** keine

**Ausgabe:** [ShellRef](#shellref)[]: Handles auf die Shells, die erste ist die äußere

Handles auf die Shells, die erste ist die äußere. Liest bei jedem Aufruf in der World nach; als Iterator ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

## Closedness

*enum* `Closedness` · Modul `Topology` · Quelle: topologie.md

Ob eine Shell geschlossen ist, berechnet von [`Shell::closedness`](#shellclosedness) aus der Anzahl der Lanes pro Edge, nie aus der Geometrie. Liegt im Modul der Topologie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Closed` | – | nur Tag | Jede Edge der Shell hat genau zwei Lanes. |
| `Open` | – | nur Tag | Mindestens eine Edge hat nur eine Lane (Rand eines Sheets). |

## Direction

*enum* `Direction` · Modul `Topology` · Quelle: topologie.md

Richtung einer Lane relativ zu ihrer Edge. Die Richtung der Edge ist die steigender Parameter ihrer Curve, wie Kilometerangaben an einer Straße. Benachbarte Faces durchlaufen ihre gemeinsame Edge gegenläufig, deshalb ist an einer Edge mit zwei Lanes eine `Along` und eine `Against`. Angewendet nur in der orientierten Geometrie. Liegt im Modul der Topologie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Along` | – | nur Tag | Die Lane läuft in Richtung der Edge, mit steigendem Parameter. |
| `Against` | – | nur Tag | Die Lane läuft gegen die Richtung der Edge, mit fallendem Parameter. |

## Edge

*class* `Edge` · Modul `Topology` · Quelle: topologie.md

Eine Kante mit ihrer Curve über [t0, t1], verwendet von einer Lane (Rand eines Sheets) oder zwei; nie mehr, weil der Kernel nur mannigfaltige Topologie kennt. Sie läuft immer in Richtung steigender Parameter. Eine Ring-Edge hat keine Vertices (z. B. die Kreise eines Zylinders, weil periodische Flächen keine Naht-Edges haben). `smooth` ist eine gespeicherte Gleichheit der Tangentialebenen, gesetzt von der Operation, die den tangentialen Anschluss gebaut hat. Invarianten: `start` und `end` beide leer oder beide gesetzt; t0 < t1; jede Lane in `lanes` verweist auf diese Edge, und die Edge steht in `edges` ihrer Vertices; am Ende eines Features hat sie einen Namen. Hergestellt von [`World::add_edge!`](#worldadd_edge) und den Methoden zum Teilen und Vereinigen. Liegt im Modul der Topologie.

**Größe:** 192 B; NURBS und prozedurale Curves liegen geteilt auf dem Heap

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `lanes` | [LaneId](#laneid)? lanes[2] | 8 B (2 × 4 B); max. 2 Elemente | Die eine oder zwei Lanes, festes Array, weil mannigfaltig. |
| `start` | [VertexId](#vertexid)? | 4 B | Vertex am Anfang, leer bei einer Ring-Edge. |
| `end` | [VertexId](#vertexid)? | 4 B | Vertex am Ende, leer bei einer Ring-Edge. |
| `curve` | [Curve](#curve_1) | 128 B; NURBS und prozedurale Typen 8 B Pointer + geteiltes Objekt auf dem Heap | Die Kurve der Edge. |
| `t0` | f64 | 8 B | Parameter von curve am Anfang der Edge. |
| `t1` | f64 | 8 B | Parameter von curve am Ende der Edge, größer als t0. |
| `tol` | f64? | 16 B | Lokale Toleranz, leer heißt lineare Auflösung. |
| `smooth` | bool | 1 B (+ 7 B Polster) | Die beiden Faces schließen entlang der ganzen Edge tangential an (G1), damit die Konvexität ohne Auswertung `Smooth` liefert. |
| `name` | [Name](#name)? | 8 B | Name für das Topological Naming, leer nur innerhalb des Features, das die Edge anlegt. |

## EdgeId

*value class* `EdgeId` · Modul `Topology` · Quelle: topologie.md

ID eines [`Edge`](#edge) in seiner Arena der [`World`](#world_2): ein eigener Typ pro Objektart, damit z. B. eine [`FaceId`](#faceid) nicht als [`ShellId`](#shellid) verwendet werden kann. Gilt nur innerhalb ihrer World, dort aber über alle Bodies hinweg, und in allen Versionen der Familie; neue Objekte bekommen bei jeder Regenerierung andere IDs. Gespeichert wird `index + 1` in einem Typ ohne Null (z. B. `NonZeroU32` in Rust), damit `EdgeId?` kein Tag braucht und die Arena leere Plätze ohne Tag darstellt; [`Id::from_index`](#idfrom_index) und [`Id::index`](#idindex) rechnen die 1 um. IDs verlassen den Kernel nie, die öffentliche Schnittstelle verwendet Namen. Liegt im Modul der Topologie.

**Größe:** 4 B; `EdgeId?` ebenfalls 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Der gespeicherte Wert, `index + 1` des Platzes in der Arena, nie 0. |

## EdgeMut

*class* `EdgeMut` · Modul `Topology` · Quelle: topologie.md

Schreibender Handle auf einen [`Edge`](#edge), geliefert von [`World::edge_mut!`](#worldedge_mut). Exklusiv: Solange er existiert, gibt es keinen anderen Handle auf diese World. Seine Setter gehören zum Topologie-Modul und halten die World konsistent; Beziehungen ändern nur die Methoden der World, neue Objekte werden nie über einen Handle angelegt. Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &mut [World](#world_2) | 8 B | Die World, in die geschrieben wird, exklusiv geborgt. |
| `id` | [EdgeId](#edgeid) | 4 B (+ 4 B Polster) | Die ID des [`Edge`](#edge). |

**Methoden:** [set\_smooth!](#edgemutset_smooth) · [set\_tol!](#edgemutset_tol)

### EdgeMut::set\_smooth!

```
def set_smooth!(bool smooth)
```

**Eingabe:**

- `smooth` (bool): Ob die Faces tangential anschließen

**Ausgabe:** nichts

Hält fest, dass die beiden Faces entlang der ganzen Edge tangential anschließen, gesetzt von der Operation, die den Anschluss gebaut hat (Kontaktkurven und Eckflächen im Blend, Seitenkanten tangentialer Profilstücke in Extrude, Schnitt-Edges tangentialer Stücke im Boolean). Danach liefert [`EdgeRef::convexity`](#edgerefconvexity) `Smooth`, ohne Geometrie auszuwerten.

Kosten: ein [`Arena::get_mut!`](#arenaget_mut).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut)

### EdgeMut::set\_tol!

```
def set_tol!(f64 tol)
```

**Eingabe:**

- `tol` (f64): Neue lokale Toleranz

**Ausgabe:** nichts

Setzt die lokale Toleranz der Edge, wie [`VertexMut::set_tol!`](#vertexmutset_tol); nur deklariert.

Über `MAX_LOCAL_TOL` ist das ein Bug; Operationen prüfen vorher und scheitern. Kosten: ein [`Arena::get_mut!`](#arenaget_mut).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut)

## EdgeRef

*class* `EdgeRef` · Modul `Topology` · Quelle: topologie.md · *nur im Text beschrieben*

Lesender Handle auf einen [`Edge`](#edge), geliefert von [`World::edge`](#worldedge). Speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach, und beantwortet kombinatorische Fragen (Verweisen folgen). Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Was Geometrie in der Orientierung auswertet oder Algorithmen höherer Schichten, hängt als Extension an diesem Handle. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &[World](#world_2) | 8 B | Die World, in der nachgeschlagen wird. |
| `id` | [EdgeId](#edgeid) | 4 B (+ 4 B Polster) | Die ID des [`Edge`](#edge). |

**Methoden:** [curve](#edgerefcurve) · [end](#edgerefend) · [lanes](#edgereflanes) · [name](#edgerefname) · [smooth](#edgerefsmooth) · [start](#edgerefstart) · [t0](#edgereft0) · [t1](#edgereft1) · [tol](#edgereftol)

### EdgeRef::curve

*nur im Text beschrieben*

```
def curve -> &Curve
```

**Eingabe:** keine

**Ausgabe:** &[Curve](#curve_1): Reference auf die Curve der Edge

Reference auf die Curve der Edge. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### EdgeRef::end

*nur im Text beschrieben*

```
def end -> VertexRef?
```

**Eingabe:** keine

**Ausgabe:** [VertexRef](#vertexref_3)?: Handle auf den Vertex am Ende, leer bei einer Ring-Edge

Handle auf den Vertex am Ende, leer bei einer Ring-Edge. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### EdgeRef::lanes

*nur im Text beschrieben*

```
def lanes -> LaneRef[]
```

**Eingabe:** keine

**Ausgabe:** [LaneRef](#laneref_1)[]: Handles auf die eine oder zwei Lanes der Edge

Handles auf die eine oder zwei Lanes der Edge. Liest bei jedem Aufruf in der World nach; als Iterator ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### EdgeRef::name

*nur im Text beschrieben*

```
def name -> &Name?
```

**Eingabe:** keine

**Ausgabe:** &[Name](#name)?: Der Name der Edge, leer nur innerhalb des Features, das sie anlegt

Der Name der Edge, leer nur innerhalb des Features, das sie anlegt. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### EdgeRef::smooth

*nur im Text beschrieben*

```
def smooth -> bool
```

**Eingabe:** keine

**Ausgabe:** bool: Ob die beiden Faces entlang der Edge tangential anschließen

Ob die beiden Faces entlang der Edge tangential anschließen. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### EdgeRef::start

*nur im Text beschrieben*

```
def start -> VertexRef?
```

**Eingabe:** keine

**Ausgabe:** [VertexRef](#vertexref_3)?: Handle auf den Vertex am Anfang, leer bei einer Ring-Edge

Handle auf den Vertex am Anfang, leer bei einer Ring-Edge. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### EdgeRef::t0

*nur im Text beschrieben*

```
def t0 -> f64
```

**Eingabe:** keine

**Ausgabe:** f64: Parameter der Curve am Anfang

Parameter der Curve am Anfang. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### EdgeRef::t1

*nur im Text beschrieben*

```
def t1 -> f64
```

**Eingabe:** keine

**Ausgabe:** f64: Parameter der Curve am Ende

Parameter der Curve am Ende. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### EdgeRef::tol

*nur im Text beschrieben*

```
def tol -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Lokale Toleranz, leer heißt lineare Auflösung

Lokale Toleranz, leer heißt lineare Auflösung. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

## Face

*class* `Face` · Modul `Topology` · Quelle: topologie.md

Ein begrenztes Stück einer Surface, begrenzt von null oder mehr Loops; welcher Teil der Fläche dazugehört, ergibt sich allein aus der Richtung der Loops (das Face liegt links von jedem Loop, von der Seite der Normale des Face gesehen), weil periodische Flächen ohne Naht-Edges nicht immer einen äußeren Loop haben. `facing` verbindet die Normale der Surface mit der Normale des Face, die immer aus dem Material zeigt. Invarianten: `facing` wird nie allein geändert, nur mit der ganzen Shell durch [`World::reverse_shell!`](#worldreverse_shell); jedes Face hat einen Namen (beim Anlegen); `blend` erben die Stücke beim Teilen, gesetzt von der Operation, die den Blend baut. Angelegt mit Loops und Lanes in einem Schritt von [`World::add_face!`](#worldadd_face). Attribute werden überall über Getter gelesen und nur im Topologie-Modul geschrieben. Liegt im Modul der Topologie.

**Größe:** 184 B; bei mehr als `FACE_LOOPS_INLINE` = 2 Loops zusätzlich 4 B pro Loop (Heap); NURBS und prozedurale Surfaces und [`BlendSection`](#blendsection) liegen geteilt auf dem Heap

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `shell` | [ShellId](#shellid) | 4 B (+ 4 B Polster) | Die Shell, zu der das Face gehört, einzige Speicherung dieser Beziehung. |
| `loops` | [LoopId](#loopid) loops[FACE_LOOPS_INLINE+] | 16 B (2 × 4 B + 8 B); mehr als 2 Elemente: alle auf dem Heap, 4 B pro Element; typisch 1,2 | Die Loops des Face, ohne festgelegte Reihenfolge. |
| `surface` | [Surface](#surface_1) | 128 B; NURBS und prozedurale Typen 8 B Pointer + geteiltes Objekt auf dem Heap | Die Fläche, die das Face begrenzt. |
| `facing` | [Facing](#facing) | 1 B (+ 7 B Polster) | In welche Richtung die Normale der Surface relativ zum Material zeigt. |
| `name` | [Name](#name) | 8 B | Name für das Topological Naming, beim Anlegen vergeben. |
| `blend` | [BlendKind](#blendkind)? | 16 B + Heap: geteilte [`BlendSection`](#blendsection) bei `Section` | Ob das Face eine Verrundung, Fase oder Eckfläche ist, leer sonst; für Direct Editing. |

## FaceId

*value class* `FaceId` · Modul `Topology` · Quelle: topologie.md

ID eines [`Face`](#face) in seiner Arena der [`World`](#world_2): ein eigener Typ pro Objektart, damit z. B. eine [`FaceId`](#faceid) nicht als [`ShellId`](#shellid) verwendet werden kann. Gilt nur innerhalb ihrer World, dort aber über alle Bodies hinweg, und in allen Versionen der Familie; neue Objekte bekommen bei jeder Regenerierung andere IDs. Gespeichert wird `index + 1` in einem Typ ohne Null (z. B. `NonZeroU32` in Rust), damit `FaceId?` kein Tag braucht und die Arena leere Plätze ohne Tag darstellt; [`Id::from_index`](#idfrom_index) und [`Id::index`](#idindex) rechnen die 1 um. IDs verlassen den Kernel nie, die öffentliche Schnittstelle verwendet Namen. Liegt im Modul der Topologie.

**Größe:** 4 B; `FaceId?` ebenfalls 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Der gespeicherte Wert, `index + 1` des Platzes in der Arena, nie 0. |

## FaceMut

*class* `FaceMut` · Modul `Topology` · Quelle: topologie.md

Schreibender Handle auf einen [`Face`](#face), geliefert von [`World::face_mut!`](#worldface_mut). Exklusiv: Solange er existiert, gibt es keinen anderen Handle auf diese World. Seine Setter gehören zum Topologie-Modul und halten die World konsistent; Beziehungen ändern nur die Methoden der World, neue Objekte werden nie über einen Handle angelegt. Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &mut [World](#world_2) | 8 B | Die World, in die geschrieben wird, exklusiv geborgt. |
| `id` | [FaceId](#faceid) | 4 B (+ 4 B Polster) | Die ID des [`Face`](#face). |

**Methoden:** [set\_blend!](#facemutset_blend) · [set\_surface!](#facemutset_surface)

### FaceMut::set\_blend!

```
def set_blend!(BlendKind? blend)
```

**Eingabe:**

- `blend` ([BlendKind](#blendkind)?): Das neue Attribut, leer zum Löschen

**Ausgabe:** nichts

Setzt oder löscht das Attribut `blend`, z. B. ein neues `Section` mit um den Offset verschobenem Verlauf, weil `Shared<BlendSection>` unveränderlich ist.

Kosten: ein [`Arena::get_mut!`](#arenaget_mut).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut)

### FaceMut::set\_surface!

```
def set_surface!(move Surface surface)
```

**Eingabe:**

- `surface` (move [Surface](#surface_1)): Die neue Surface, geht in den Besitz des Face über

**Ausgabe:** nichts

Tauscht die Surface des Face aus, z. B. gegen ihren Offset beim Aushöhlen oder Aufdicken. Ein Face, das wächst, braucht das nicht, es bekommt einen größeren Ausschnitt derselben Surface. Die PCurves der Lanes bleiben.

Dass die PCurves auf der neuen Surface gelten, verantwortet der Aufrufer, `check_geometry` prüft es. Wer die Surface durch etwas ersetzt, das kein Blend mehr ist, löscht `blend` mit `set_blend!`. Kosten: ein [`Arena::get_mut!`](#arenaget_mut).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut)

## FaceRef

*class* `FaceRef` · Modul `Topology` · Quelle: topologie.md · *nur im Text beschrieben*

Lesender Handle auf einen [`Face`](#face), geliefert von [`World::face`](#worldface). Speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach, und beantwortet kombinatorische Fragen (Verweisen folgen). Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Was Geometrie in der Orientierung auswertet oder Algorithmen höherer Schichten, hängt als Extension an diesem Handle. Implementiert [`FaceSource`](#facesource) der Face-Algorithmen, damit dieselben Algorithmen auch für ein geplantes Face ([`FaceSpecRef`](#facespecref_2)) gelten; eine Lane nennt dort ihre Stelle ([`LanePos`](#lanepos)), bei einem [`FaceRef`](#faceref_3) die Lane `lanes[index]` im Loop `loops[loop]`. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

**Implementiert:** [FaceSource](#facesource)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &[World](#world_2) | 8 B | Die World, in der nachgeschlagen wird. |
| `id` | [FaceId](#faceid) | 4 B (+ 4 B Polster) | Die ID des [`Face`](#face). |

**Methoden:** [blend](#facerefblend) · [facing](#facereffacing) · [loops](#facerefloops) · [name](#facerefname) · [shell](#facerefshell) · [surface](#facerefsurface)

### FaceRef::blend

*nur im Text beschrieben*

```
def blend -> &BlendKind?
```

**Eingabe:** keine

**Ausgabe:** &[BlendKind](#blendkind)?: Das Attribut eines Blend-Face, leer bei anderen Faces

Das Attribut eines Blend-Face, leer bei anderen Faces. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### FaceRef::facing

*nur im Text beschrieben*

```
def facing -> Facing
```

**Eingabe:** keine

**Ausgabe:** [Facing](#facing): Ob die Normale der Surface aus dem Material zeigt

Ob die Normale der Surface aus dem Material zeigt. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### FaceRef::loops

*nur im Text beschrieben*

```
def loops -> LoopRef[]
```

**Eingabe:** keine

**Ausgabe:** [LoopRef](#loopref)[]: Handles auf die Loops des Face, ohne festgelegte Reihenfolge

Handles auf die Loops des Face, ohne festgelegte Reihenfolge. Liest bei jedem Aufruf in der World nach; als Iterator ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### FaceRef::name

*nur im Text beschrieben*

```
def name -> &Name
```

**Eingabe:** keine

**Ausgabe:** &[Name](#name): Der Name des Face

Der Name des Face. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### FaceRef::shell

*nur im Text beschrieben*

```
def shell -> ShellRef
```

**Eingabe:** keine

**Ausgabe:** [ShellRef](#shellref): Handle auf die Shell des Face

Handle auf die Shell des Face. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### FaceRef::surface

*nur im Text beschrieben*

```
def surface -> &Surface
```

**Eingabe:** keine

**Ausgabe:** &[Surface](#surface_1): Reference auf die Surface des Face

Reference auf die Surface des Face. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

## FaceSpec

*class* `FaceSpec` · Modul `Topology` · Quelle: topologie.md

Ein Face als Wert, bevor es angelegt ist: die Daten, die [`World::add_face!`](#worldadd_face) außer Shell, Name und `blend` bekommt. Gebraucht vom Blend, der seine Sheet-Stücke erst nach dem Teilen an allen Schnittkurven auswählt; lägen sie vorher als Faces in der World, hätte eine Edge zwischendurch drei Lanes. Invariante wie bei einem angelegten Face: In jedem Loop endet jede Lane an dem Vertex, an dem die nächste beginnt; ein Loop aus einer Lane ist nur mit einer Ring-Edge erlaubt. Hergestellt vom Aufrufer beim Bauen und erhalten von den Methoden, die dieselben Vorbedingungen und Ergebnisse haben wie die gleichnamigen Methoden der World, nur ohne IDs und ohne eine Edge zu verändern; beide teilen eine Implementierung der Bögen und Loops über eine generische Quelle für die Lanes. Für die Klassifikation gibt es den Handle [`FaceSpecRef`](#facespecref_2). Verworfen: die Stücke als Faces anlegen und überzählige später löschen. Liegt im Modul der Topologie.

**Größe:** 160 B + Heap: 24 B pro Loop + 80 B pro Lane; typisch 1 bis 2 Loops zu 4 bis 5 Lanes

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `surface` | [Surface](#surface_1) | 128 B | Die Surface des geplanten Face. |
| `facing` | [Facing](#facing) | 1 B (+ 7 B Polster) | Ob die Normale der Surface aus dem Material zeigt. |
| `loops` | [LoopSpec](#loopspec) loops[] | 24 B + 24 B pro Loop (Heap) + 80 B pro Lane; Länge unbegrenzt, typisch 1 bis 2 | Die Loops des geplanten Face. |

**Methoden:** [cut\_ring](#facespeccut_ring) · [join\_loops](#facespecjoin_loops) · [split](#facespecsplit)

### FaceSpec::cut\_ring

```
def cut_ring(LoopSpec ring, usize loops_to_new[]) -> (FaceSpec, FaceSpec?)
```

**Eingabe:**

- `ring` ([LoopSpec](#loopspec)): Geschlossene Kette, die keinen Loop berührt
- `loops_to_new` (usize[]): Indizes der Loops, die links vom Ring liegen

**Ausgabe:** ([FaceSpec](#facespec_1), [FaceSpec](#facespec_1)?): Der Rest und das Stück links vom Ring, oder nur der Rest, wenn der Ring nicht trennt

Wie [`World::cut_ring!`](#worldcut_ring), mit derselben Regel, wann der Ring nicht trennt (aus den Perioden der Surface und den Windungszahlen aus den Endpunkten der PCurves). Trennt er, ist das zweite Ergebnis das Stück links von `ring` mit den Loops `loops_to_new`; sonst ist es leer, und das erste Ergebnis hat `ring` in beiden Richtungen als zwei Loops.

Vorbedingungen wie bei [`World::cut_ring!`](#worldcut_ring). Kosten: O(Lanes) für die Windungszahlen und das Umhängen, ohne Schreiben in eine Arena.

**Ruft auf:** [SurfaceEval::periods](#surfaceevalperiods), [PCurveEval::eval](#pcurveevaleval)

### FaceSpec::join\_loops

```
def join_loops(LanePos at_start, LanePos at_end, LaneSpec path[]) -> FaceSpec
```

**Eingabe:**

- `at_start` ([LanePos](#lanepos)): Lane des ersten Loops am Anfang von path
- `at_end` ([LanePos](#lanepos)): Lane des zweiten Loops am Ende von path
- `path` ([LaneSpec](#lanespec)[]): Kette zwischen den beiden Loops

**Ausgabe:** [FaceSpec](#facespec_1): Das Face mit den beiden Loops zu einem verbunden

Wie [`World::join_loops!`](#worldjoin_loops): Die beiden Loops werden mit path in beiden Richtungen zu einem Loop (ein Schlitz).

Vorbedingung: `at_start` und `at_end` liegen in zwei verschiedenen Loops. Kosten wie `split`, ohne Schreiben in eine Arena.

**Ruft auf:** nichts, was die Architektur nennt

### FaceSpec::split

```
def split(LanePos at_start, LanePos at_end, LaneSpec path[], usize inner_to_new[]) -> (FaceSpec, FaceSpec)
```

**Eingabe:**

- `at_start` ([LanePos](#lanepos)): Lane des Loops K, an deren Anfang path beginnt
- `at_end` ([LanePos](#lanepos)): Lane desselben Loops, an deren Anfang path endet
- `path` ([LaneSpec](#lanespec)[]): Kette, die das Face teilt
- `inner_to_new` (usize[]): Indizes in loops der Loops, die ins zweite Stück fallen

**Ausgabe:** ([FaceSpec](#facespec_1), [FaceSpec](#facespec_1)): Die beiden Stücke

Wie [`World::split_face!`](#worldsplit_face): Das erste Ergebnis bekommt den Bogen von `at_start` bis vor `at_end` mit path rückwärts und die übrigen Loops außer `inner_to_new`, das zweite den Bogen von `at_end` bis vor `at_start` mit path und die Loops `inner_to_new`.

Vorbedingungen wie bei [`World::split_face!`](#worldsplit_face): beide Stellen im selben Loop, path eine Kette von deren Anfang zu deren Ende. Kosten: O(Lanes des Loops + Länge von path + Anzahl der umgehängten Loops), ohne Schreibvorgänge in einer Arena; Allokationen für die zwei neuen Werte und ihre Loops.

**Ruft auf:** nichts, was die Architektur nennt

## FaceSpecRef

*class* `FaceSpecRef` · Modul `Topology` · Quelle: topologie.md · *nur im Text beschrieben*

Lesender Handle auf ein geplantes Face ([`FaceSpec`](#facespec_1)), geliefert von [`World::face_spec`](#worldface_spec): hält die World und eine Reference auf den [`FaceSpec`](#facespec_1), damit die Face-Algorithmen ein geplantes Face behandeln können wie ein angelegtes, z. B. im Blend beim Klassifizieren von Sheet-Stücken. Die World braucht er für die Edges, auf die die [`LaneSpec`](#lanespec) verweisen. Implementiert [`FaceSource`](#facesource); seine Lanes liest er direkt aus den [`LaneSpec`](#lanespec). Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Liegt im Modul der Topologie.

**Größe:** 16 B (2 × 8 B Reference)

**Implementiert:** [FaceSource](#facesource)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &[World](#world_2) | 8 B | Die World mit den Edges, auf die die Lanes verweisen. |
| `spec` | &[FaceSpec](#facespec_1) | 8 B | Das geplante Face. |

## Facing

*enum* `Facing` · Modul `Topology` · Quelle: topologie.md

Verbindet die Normale der Surface, die durch ihre Parametrisierung fest ist, mit der Normale des Face, die immer aus dem Material heraus zeigt (bei Sheets zur Vorderseite). Dieselbe Kugelfläche begrenzt so eine Vollkugel (`Outward`) oder einen Hohlraum (`Inward`). Geändert nur durch [`World::reverse_shell!`](#worldreverse_shell); angewendet nur in der orientierten Geometrie. Liegt im Modul der Topologie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Outward` | – | nur Tag | Die Normale der Surface zeigt aus dem Material heraus, die Normale des Face ist ihr gleich. |
| `Inward` | – | nur Tag | Die Normale der Surface zeigt ins Material hinein, die Normale des Face ist ihr entgegengesetzt. |

## Lane

*class* `Lane` · Modul `Topology` · Quelle: topologie.md

Eine Edge, wie sie in einem bestimmten Loop durchlaufen wird, mit Richtung und PCurve; wie eine Fahrspur einer Straße, bei Linksverkehr: Das Face liegt links von der Lane. Jede Lane hat eine PCurve, ohne Ausnahme, weil Punkt-im-Face-Test, Tessellierung, Schnitte und Massen im Parameterraum arbeiten. Die Partner-Lane wird nicht gespeichert, sondern über `edge.lanes` ermittelt. Invarianten: Hat die Edge zwei Lanes, ist genau eine `Along` und eine `Against`; die Lane steht in `loop.lanes` und `edge.lanes`. Hergestellt von [`World::add_face!`](#worldadd_face) und den Methoden zum Teilen, geprüft von `check_topology`. Liegt im Modul der Topologie.

**Größe:** 88 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `loop` | [LoopId](#loopid) | 4 B | Der Loop, in dem die Lane liegt. |
| `edge` | [EdgeId](#edgeid) | 4 B | Die Edge, die die Lane durchläuft. |
| `direction` | [Direction](#direction) | 1 B (+ 7 B Polster) | Ob die Lane in Richtung der Edge läuft oder entgegen. |
| `pcurve` | [PCurve](#pcurve_1) | 72 B; NURBS und prozedurale Typen 8 B Pointer + geteiltes Objekt auf dem Heap | Die Edge im Parameterraum der Surface des Face, in Richtung der Edge und mit dem Parameter ihrer Curve. |

## LaneId

*value class* `LaneId` · Modul `Topology` · Quelle: topologie.md

ID eines [`Lane`](#lane) in seiner Arena der [`World`](#world_2): ein eigener Typ pro Objektart, damit z. B. eine [`FaceId`](#faceid) nicht als [`ShellId`](#shellid) verwendet werden kann. Gilt nur innerhalb ihrer World, dort aber über alle Bodies hinweg, und in allen Versionen der Familie; neue Objekte bekommen bei jeder Regenerierung andere IDs. Gespeichert wird `index + 1` in einem Typ ohne Null (z. B. `NonZeroU32` in Rust), damit `LaneId?` kein Tag braucht und die Arena leere Plätze ohne Tag darstellt; [`Id::from_index`](#idfrom_index) und [`Id::index`](#idindex) rechnen die 1 um. IDs verlassen den Kernel nie, die öffentliche Schnittstelle verwendet Namen. Liegt im Modul der Topologie.

**Größe:** 4 B; `LaneId?` ebenfalls 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Der gespeicherte Wert, `index + 1` des Platzes in der Arena, nie 0. |

## LaneMut

*class* `LaneMut` · Modul `Topology` · Quelle: topologie.md

Schreibender Handle auf einen [`Lane`](#lane), geliefert von [`World::lane_mut!`](#worldlane_mut). Exklusiv: Solange er existiert, gibt es keinen anderen Handle auf diese World. Seine Setter gehören zum Topologie-Modul und halten die World konsistent; Beziehungen ändern nur die Methoden der World, neue Objekte werden nie über einen Handle angelegt. Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &mut [World](#world_2) | 8 B | Die World, in die geschrieben wird, exklusiv geborgt. |
| `id` | [LaneId](#laneid) | 4 B (+ 4 B Polster) | Die ID des [`Lane`](#lane). |

**Methoden:** [set\_pcurve!](#lanemutset_pcurve)

### LaneMut::set\_pcurve!

```
def set_pcurve!(move PCurve pcurve)
```

**Eingabe:**

- `pcurve` (move [PCurve](#pcurve_1)): Die neue PCurve, geht in den Besitz der Lane über

**Ausgabe:** nichts

Tauscht die PCurve der Lane aus. Dass sie zur Curve der Edge und zur Surface des Face passt, verantwortet der Aufrufer; `check_geometry` prüft es.

Kosten: ein [`Arena::get_mut!`](#arenaget_mut).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut)

## LanePos

*value class* `LanePos` · Modul `Topology` · Quelle: topologie.md

Die Stelle einer Lane in den Loops eines Face oder [`FaceSpec`](#facespec_1): `loops[loop].lanes[index]`. Damit nennen Ergebnisse der Face-Algorithmen eine Lane auch bei einem geplanten Face, das keine [`LaneId`](#laneid) hat. Gilt nur, solange das Face unverändert ist; wer sie herstellt, verantwortet, dass beide Indizes gültig sind. Liegt im Modul der Topologie.

**Größe:** 16 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `loop` | usize | 8 B | Index des Loops in den Loops des Face. |
| `index` | usize | 8 B | Index der Lane in diesem Loop. |

## LaneRef

*class* `LaneRef` · Modul `Topology` · Quelle: topologie.md

Lesender Handle auf eine [`Lane`](#lane), geliefert von [`World::lane`](#worldlane), z. B. `world.lane(l).edge.curve` statt `world.edges.get(world.lanes.get(l).edge).curve`. Speichert keine Daten der Lane, sondern schlägt bei jedem Zugriff in der World nach, und beantwortet kombinatorische Fragen: Verweisen folgen, `direction` lesen. Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Was Geometrie in Laufrichtung der Lane auswertet (z. B. Tangenten), steht in der orientierten Geometrie als Extension dieses Handles. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &[World](#world_2) | 8 B | Die World, in der nachgeschlagen wird. |
| `id` | [LaneId](#laneid) | 4 B (+ 4 B Polster) | Die ID der Lane. |

**Methoden:** [direction](#lanerefdirection) · [edge](#lanerefedge) · [end\_vertex](#lanerefend_vertex) · [loop](#lanerefloop) · [next](#lanerefnext) · [partner](#lanerefpartner) · [pcurve](#lanerefpcurve) · [previous](#lanerefprevious) · [start\_vertex](#lanerefstart_vertex)

### LaneRef::direction

```
def direction -> Direction
```

**Eingabe:** keine

**Ausgabe:** [Direction](#direction): Richtung relativ zur Edge

Liest `lane.direction`. Kosten O(1).

**Ruft auf:** [Arena::get](#arenaget)

### LaneRef::edge

```
def edge -> EdgeRef
```

**Eingabe:** keine

**Ausgabe:** [EdgeRef](#edgeref_3): Handle auf die Edge der Lane

Folgt `lane.edge`. Kosten O(1).

**Ruft auf:** [Arena::get](#arenaget)

### LaneRef::end\_vertex

```
def end_vertex -> VertexRef?
```

**Eingabe:** keine

**Ausgabe:** [VertexRef](#vertexref_3)?: Vertex am Ende in Laufrichtung, leer bei einer Ring-Edge

Ebenso am Ende: bei `Along` `edge.end`, bei `Against` `edge.start`. Kosten O(1).

**Ruft auf:** [Arena::get](#arenaget)

### LaneRef::loop

```
def loop -> LoopRef
```

**Eingabe:** keine

**Ausgabe:** [LoopRef](#loopref): Handle auf den Loop der Lane

Folgt `lane.loop`. Kosten O(1).

**Ruft auf:** [Arena::get](#arenaget)

### LaneRef::next

```
def next -> LaneRef
```

**Eingabe:** keine

**Ausgabe:** [LaneRef](#laneref_1): Die folgende Lane im Loop

Die folgende Lane im Loop, nach der letzten die erste. Die Position im Loop wird gesucht, nicht gespeichert.

Kosten: O(Länge des Loops).

**Ruft auf:** [Arena::get](#arenaget), [World::position](#worldposition)

### LaneRef::partner

```
def partner -> LaneRef?
```

**Eingabe:** keine

**Ausgabe:** [LaneRef](#laneref_1)?: Die andere Lane derselben Edge, leer am Rand eines Sheets

Sucht die andere Lane in `edge.lanes`, weil die Partner-Lane nicht gespeichert wird. Kosten O(1), weil eine Edge höchstens zwei Lanes hat.

**Ruft auf:** [Arena::get](#arenaget)

### LaneRef::pcurve

```
def pcurve -> &PCurve
```

**Eingabe:** keine

**Ausgabe:** &[PCurve](#pcurve_1): Reference auf die PCurve der Lane

Liefert die PCurve, in Richtung der Edge und mit dem Parameter ihrer Curve. Kosten O(1).

**Ruft auf:** [Arena::get](#arenaget)

### LaneRef::previous

```
def previous -> LaneRef
```

**Eingabe:** keine

**Ausgabe:** [LaneRef](#laneref_1): Die vorige Lane im Loop

Die vorige Lane im Loop, vor der ersten die letzte; nur deklariert, Gegenstück zu `next`.

Kosten: O(Länge des Loops).

**Ruft auf:** [Arena::get](#arenaget), [World::position](#worldposition)

### LaneRef::start\_vertex

```
def start_vertex -> VertexRef?
```

**Eingabe:** keine

**Ausgabe:** [VertexRef](#vertexref_3)?: Vertex am Anfang in Laufrichtung, leer bei einer Ring-Edge

Vertex am Anfang in Laufrichtung der Lane: bei `Along` `edge.start`, bei `Against` `edge.end`. Kombinatorisch, ohne Geometrie. Kosten O(1).

**Ruft auf:** [Arena::get](#arenaget)

## LaneSpec

*class* `LaneSpec` · Modul `Topology` · Quelle: topologie.md

Beschreibt eine Lane, bevor sie angelegt ist: Edge, Richtung und PCurve. Wird an [`World::add_face!`](#worldadd_face), die Methoden zum Teilen von Faces und an [`FaceSpec`](#facespec_1) übergeben. Die Edge muss angelegt sein; ob sie noch Platz für die Lane hat, prüft die Methode, die die Lane anlegt. Liegt im Modul der Topologie.

**Größe:** 80 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `edge` | [EdgeId](#edgeid) | 4 B | Die Edge, die die Lane durchläuft. |
| `direction` | [Direction](#direction) | 1 B (+ 3 B Polster bis zur PCurve) | Ob die Lane in Richtung der Edge läuft oder entgegen. |
| `pcurve` | [PCurve](#pcurve_1) | 72 B | Die Edge im Parameterraum der Surface des Face, in Richtung der Edge und mit dem Parameter ihrer Curve. |

## Loop

*class* `Loop` · Modul `Topology` · Quelle: topologie.md

Ein geschlossener Rand eines Face aus einer Folge von Lanes in Durchlaufrichtung; die letzte schließt an die erste an. Die Richtung ist so gewählt, dass das Face links liegt, von der Seite der Normale des Face gesehen (positiv orientierter Rand). Vorgänger und Nachfolger einer Lane ergeben sich aus ihrer Position, die nicht gespeichert, sondern gesucht wird. Invarianten: Jede Lane endet an dem Vertex, an dem die nächste beginnt; ein Loop aus einer Lane nur mit einer Ring-Edge; `face` und `face.loops` stimmen überein. Hergestellt von [`World::add_face!`](#worldadd_face) und den Methoden zum Teilen und Umbauen. Liegt im Modul der Topologie.

**Größe:** 48 B; bei mehr als `LOOP_LANES_INLINE` = 8 Lanes zusätzlich 4 B pro Lane (Heap); typisch 4 bis 5 Lanes

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `face` | [FaceId](#faceid) | 4 B (+ 4 B Polster) | Das Face, das der Loop begrenzt. |
| `lanes` | [LaneId](#laneid) lanes[LOOP_LANES_INLINE+] | 40 B (8 × 4 B + 8 B); mehr als 8 Elemente: alle auf dem Heap, 4 B pro Element; typisch 4 bis 5 | Die Lanes in Durchlaufrichtung. |

**Methoden:** [winding](#loopwinding)

### Loop::winding

```
def winding(World world) -> (i32, i32)
```

**Eingabe:**

- `world` ([World](#world_2)): Die World, in der der Loop liegt

**Ausgabe:** (i32, i32): Windungszahl in u und in v

Windungszahl je periodischer Richtung der Surface: Ende der Kette der PCurves minus Anfang, geteilt durch die Periode, ganzzahlig. 0 bei einem in (u, v) geschlossenen Loop, ±1 bei den Kreisen eines Zylindermantels, 0 in nicht periodischen Richtungen. Nicht gespeichert.

Vorbedingung: Die PCurves des Loops bilden eine Kette (mit `align_loop` ausgerichtet). Kosten: O(Lanes des Loops), liest nur Endpunkte der PCurves.

**Ruft auf:** [SurfaceEval::periods](#surfaceevalperiods), [PCurveEval::eval](#pcurveevaleval)

## LoopId

*value class* `LoopId` · Modul `Topology` · Quelle: topologie.md

ID eines [`Loop`](#loop) in seiner Arena der [`World`](#world_2): ein eigener Typ pro Objektart, damit z. B. eine [`FaceId`](#faceid) nicht als [`ShellId`](#shellid) verwendet werden kann. Gilt nur innerhalb ihrer World, dort aber über alle Bodies hinweg, und in allen Versionen der Familie; neue Objekte bekommen bei jeder Regenerierung andere IDs. Gespeichert wird `index + 1` in einem Typ ohne Null (z. B. `NonZeroU32` in Rust), damit `LoopId?` kein Tag braucht und die Arena leere Plätze ohne Tag darstellt; [`Id::from_index`](#idfrom_index) und [`Id::index`](#idindex) rechnen die 1 um. IDs verlassen den Kernel nie, die öffentliche Schnittstelle verwendet Namen. Liegt im Modul der Topologie.

**Größe:** 4 B; `LoopId?` ebenfalls 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Der gespeicherte Wert, `index + 1` des Platzes in der Arena, nie 0. |

## LoopMut

*class* `LoopMut` · Modul `Topology` · Quelle: topologie.md · *nur im Text beschrieben*

Schreibender Handle auf einen [`Loop`](#loop), geliefert von [`World::loop_mut!`](#worldloop_mut). Exklusiv: Solange er existiert, gibt es keinen anderen Handle auf diese World. Seine Setter gehören zum Topologie-Modul und halten die World konsistent; Beziehungen ändern nur die Methoden der World, neue Objekte werden nie über einen Handle angelegt. Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Setter sind für diese Objektart nicht beschrieben. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &mut [World](#world_2) | 8 B | Die World, in die geschrieben wird, exklusiv geborgt. |
| `id` | [LoopId](#loopid) | 4 B (+ 4 B Polster) | Die ID des [`Loop`](#loop). |

## LoopRef

*class* `LoopRef` · Modul `Topology` · Quelle: topologie.md · *nur im Text beschrieben*

Lesender Handle auf einen [`Loop`](#loop), geliefert von [`World::loop`](#worldloop). Speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach, und beantwortet kombinatorische Fragen (Verweisen folgen). Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Was Geometrie in der Orientierung auswertet oder Algorithmen höherer Schichten, hängt als Extension an diesem Handle. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &[World](#world_2) | 8 B | Die World, in der nachgeschlagen wird. |
| `id` | [LoopId](#loopid) | 4 B (+ 4 B Polster) | Die ID des [`Loop`](#loop). |

**Methoden:** [face](#looprefface) · [lanes](#loopreflanes) · [winding](#looprefwinding)

### LoopRef::face

*nur im Text beschrieben*

```
def face -> FaceRef
```

**Eingabe:** keine

**Ausgabe:** [FaceRef](#faceref_3): Handle auf das Face des Loops

Handle auf das Face des Loops. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### LoopRef::lanes

*nur im Text beschrieben*

```
def lanes -> LaneRef[]
```

**Eingabe:** keine

**Ausgabe:** [LaneRef](#laneref_1)[]: Handles auf die Lanes in Durchlaufrichtung

Handles auf die Lanes in Durchlaufrichtung. Liest bei jedem Aufruf in der World nach; als Iterator ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### LoopRef::winding

*nur im Text beschrieben*

```
def winding -> (i32, i32)
```

**Eingabe:** keine

**Ausgabe:** (i32, i32): Windungszahl in u und in v

Wie [`Loop::winding`](#loopwinding) mit der World des Handles: Windungszahl je periodischer Richtung der Surface aus den Endpunkten der PCurves.

Kosten: O(Lanes des Loops).

**Ruft auf:** [Loop::winding](#loopwinding)

## LoopSpec

*class* `LoopSpec` · Modul `Topology` · Quelle: topologie.md

Beschreibt einen Loop, bevor er angelegt ist: die Folge seiner Lanes als [`LaneSpec`](#lanespec), in Durchlaufrichtung wie `Loop.lanes`. Enthält keine IDs von Loops und Lanes, weil es diese erst nach [`World::add_face!`](#worldadd_face) gibt. Invariante wie bei einem angelegten Loop (jede Lane endet, wo die nächste beginnt), hergestellt vom Aufrufer, geprüft von [`World::add_face!`](#worldadd_face). Liegt im Modul der Topologie.

**Größe:** 24 B + 80 B pro Lane (Heap); Länge unbegrenzt, typisch 4 bis 5

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `lanes` | [LaneSpec](#lanespec) lanes[] | 24 B + 80 B pro Element (Heap); Länge unbegrenzt, typisch 4 bis 5 | Die Lanes des Loops in Durchlaufrichtung. |

## Shell

*class* `Shell` · Modul `Topology` · Quelle: topologie.md

Eine zusammenhängende Menge von Faces, geschlossen, wenn jede Edge genau zwei Lanes hat. Die Shell speichert keine Liste ihrer Faces: Die Zugehörigkeit steht an jedem Face (`face.shell`), die Faces einer Shell sind eine Abfrage über `world.faces` ([`ShellRef::faces`](#shellreffaces)), weil die Liste als einzige mit dem Body wüchse und in der Arena bei jeder Version kopiert und beim Austragen durchsucht werden müsste (O(F) pro gelöschtem Face); das ist die eine Ausnahme von der Regel, dass jede Beziehung in beide Richtungen gespeichert ist. Ob sie geschlossen ist und ihr Genus werden nicht gespeichert, sondern bei Bedarf berechnet, damit sie nicht inkonsistent werden können. Invariante: `body` zeigt auf den Body, in dessen `shells` sie steht, hergestellt von [`World::add_shell!`](#worldadd_shell) und [`World::move_shell!`](#worldmove_shell). Liegt im Modul der Topologie.

**Größe:** 4 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `body` | [BodyId](#bodyid) | 4 B | Der Body, zu dem die Shell gehört. |

**Methoden:** [closedness](#shellclosedness) · [genus](#shellgenus)

### Shell::closedness

```
def closedness(World world) -> Closedness
```

**Eingabe:**

- `world` ([World](#world_2)): Die World, in der die Shell liegt

**Ausgabe:** [Closedness](#closedness): `Closed`, wenn jede Edge genau zwei Lanes hat, sonst `Open`

Prüft alle Edges der Faces dieser Shell und zählt ihre Lanes; rein kombinatorisch. Bekommt die World als Parameter, weil die Shell keinen Verweis auf sie hat.

Kosten: O(Faces der World) für das Finden der Faces und O(Lanes der Shell) für die Edges. Wird es zum Engpass, kann das Ergebnis später gespeichert werden.

**Ruft auf:** [Arena::iter](#arenaiter), [Arena::get](#arenaget)

### Shell::genus

```
def genus(World world) -> Result<usize, i64>
```

**Eingabe:**

- `world` ([World](#world_2)): Die World, in der die Shell liegt

**Ausgabe:** Result&lt;usize, i64&gt;: Der Genus G der Shell, oder als Fehler die linke Seite der Formel

Berechnet G aus der allgemeinen Euler-Poincaré-Formel V − E + Σ_f (2 − L_f − 2 g_f) = 2 − 2 G − B, mit dem Genus jedes Face aus [`Loop::winding`](#loopwinding) (g_f = 1 nur auf einer in beiden Richtungen periodischen Surface ohne windenden Loop) und B den Rändern eines Sheets. Ring-Edges zählen in E nicht.

Scheitert mit der linken Seite der Formel, wenn sie kein ganzzahliges G ≥ 0 ergibt; `deep_check` meldet das als `EulerPoincare`. Liefert auch den Genus für die Tests. Liest die PCurves, ist also nicht rein kombinatorisch. Kosten: O(Faces der World + Lanes der Shell).

**Ruft auf:** [Arena::iter](#arenaiter), [Loop::winding](#loopwinding), [SurfaceEval::periods](#surfaceevalperiods)

## ShellId

*value class* `ShellId` · Modul `Topology` · Quelle: topologie.md

ID eines [`Shell`](#shell) in seiner Arena der [`World`](#world_2): ein eigener Typ pro Objektart, damit z. B. eine [`FaceId`](#faceid) nicht als [`ShellId`](#shellid) verwendet werden kann. Gilt nur innerhalb ihrer World, dort aber über alle Bodies hinweg, und in allen Versionen der Familie; neue Objekte bekommen bei jeder Regenerierung andere IDs. Gespeichert wird `index + 1` in einem Typ ohne Null (z. B. `NonZeroU32` in Rust), damit `ShellId?` kein Tag braucht und die Arena leere Plätze ohne Tag darstellt; [`Id::from_index`](#idfrom_index) und [`Id::index`](#idindex) rechnen die 1 um. IDs verlassen den Kernel nie, die öffentliche Schnittstelle verwendet Namen. Liegt im Modul der Topologie.

**Größe:** 4 B; `ShellId?` ebenfalls 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Der gespeicherte Wert, `index + 1` des Platzes in der Arena, nie 0. |

## ShellMut

*class* `ShellMut` · Modul `Topology` · Quelle: topologie.md · *nur im Text beschrieben*

Schreibender Handle auf einen [`Shell`](#shell), geliefert von [`World::shell_mut!`](#worldshell_mut). Exklusiv: Solange er existiert, gibt es keinen anderen Handle auf diese World. Seine Setter gehören zum Topologie-Modul und halten die World konsistent; Beziehungen ändern nur die Methoden der World, neue Objekte werden nie über einen Handle angelegt. Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Setter sind für diese Objektart nicht beschrieben. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &mut [World](#world_2) | 8 B | Die World, in die geschrieben wird, exklusiv geborgt. |
| `id` | [ShellId](#shellid) | 4 B (+ 4 B Polster) | Die ID des [`Shell`](#shell). |

## ShellRef

*class* `ShellRef` · Modul `Topology` · Quelle: topologie.md

Lesender Handle auf einen [`Shell`](#shell), geliefert von [`World::shell`](#worldshell). Speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach, und beantwortet kombinatorische Fragen (Verweisen folgen). Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Was Geometrie in der Orientierung auswertet oder Algorithmen höherer Schichten, hängt als Extension an diesem Handle. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &[World](#world_2) | 8 B | Die World, in der nachgeschlagen wird. |
| `id` | [ShellId](#shellid) | 4 B (+ 4 B Polster) | Die ID des [`Shell`](#shell). |

**Methoden:** [body](#shellrefbody) · [faces](#shellreffaces)

### ShellRef::body

```
def body -> BodyRef
```

**Eingabe:** keine

**Ausgabe:** [BodyRef](#bodyref_2): Handle auf den Body der Shell

Folgt `shell.body` und liefert den Handle auf den Body. Kosten O(1).

**Ruft auf:** [Arena::get](#arenaget)

### ShellRef::faces

```
def faces -> FaceRef[]
```

**Eingabe:** keine

**Ausgabe:** [FaceRef](#faceref_3)[]: Iterator über die Faces der Shell

Alle Faces mit `face.shell == id`, als Iterator über `world.faces.iter`, weil die Shell keine Liste ihrer Faces speichert.

Kosten: O(Faces der World), gemessen 147 µs bei 20.000 Faces, auch wenn nur ein Body von vielen gesucht wird; ohne Allokation. Stellt sich der Filter als zu langsam heraus, kommt ein Index Shell → Faces als Cache dazu, ohne die Schnittstelle zu ändern.

**Ruft auf:** [Arena::iter](#arenaiter)

## Vertex

*class* `Vertex` · Modul `Topology` · Quelle: topologie.md

Ein Endpunkt einer oder mehrerer Edges mit seinem Point. Ein gemeinsamer Vertex ist eine gespeicherte Gleichheit von Punkten; `tol` hält fest, wie weit die Geometrie davon abweichen darf. Invarianten: Jede Edge in `edges` beginnt oder endet hier, eine geschlossene Edge steht einmal darin; am Ende einer Operation hat er mindestens eine Edge, am Ende eines Features einen Namen. Hergestellt von [`World::add_vertex!`](#worldadd_vertex), [`World::add_edge!`](#worldadd_edge) und den Methoden zum Teilen und Vereinigen. Liegt im Modul der Topologie.

**Größe:** 72 B; bei mehr als `VERTEX_EDGES_INLINE` = 4 Edges zusätzlich 4 B pro Edge (Heap); typisch 3 Edges

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `edges` | [EdgeId](#edgeid) edges[VERTEX_EDGES_INLINE+] | 24 B (4 × 4 B + 8 B); mehr als 4 Elemente: alle auf dem Heap, 4 B pro Element; typisch 3 | Alle Edges, die hier beginnen oder enden, ohne Reihenfolge. |
| `point` | Point | 24 B | Die Lage des Vertex. |
| `tol` | f64? | 16 B | Lokale Toleranz, leer heißt lineare Auflösung. |
| `name` | [Name](#name)? | 8 B | Name für das Topological Naming, leer nur innerhalb des Features, das den Vertex anlegt. |

## VertexId

*value class* `VertexId` · Modul `Topology` · Quelle: topologie.md

ID eines [`Vertex`](#vertex) in seiner Arena der [`World`](#world_2): ein eigener Typ pro Objektart, damit z. B. eine [`FaceId`](#faceid) nicht als [`ShellId`](#shellid) verwendet werden kann. Gilt nur innerhalb ihrer World, dort aber über alle Bodies hinweg, und in allen Versionen der Familie; neue Objekte bekommen bei jeder Regenerierung andere IDs. Gespeichert wird `index + 1` in einem Typ ohne Null (z. B. `NonZeroU32` in Rust), damit `VertexId?` kein Tag braucht und die Arena leere Plätze ohne Tag darstellt; [`Id::from_index`](#idfrom_index) und [`Id::index`](#idindex) rechnen die 1 um. IDs verlassen den Kernel nie, die öffentliche Schnittstelle verwendet Namen. Liegt im Modul der Topologie.

**Größe:** 4 B; `VertexId?` ebenfalls 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Der gespeicherte Wert, `index + 1` des Platzes in der Arena, nie 0. |

## VertexMut

*class* `VertexMut` · Modul `Topology` · Quelle: topologie.md

Schreibender Handle auf einen [`Vertex`](#vertex), geliefert von [`World::vertex_mut!`](#worldvertex_mut). Exklusiv: Solange er existiert, gibt es keinen anderen Handle auf diese World. Seine Setter gehören zum Topologie-Modul und halten die World konsistent; Beziehungen ändern nur die Methoden der World, neue Objekte werden nie über einen Handle angelegt. Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &mut [World](#world_2) | 8 B | Die World, in die geschrieben wird, exklusiv geborgt. |
| `id` | [VertexId](#vertexid) | 4 B (+ 4 B Polster) | Die ID des [`Vertex`](#vertex). |

**Methoden:** [set\_tol!](#vertexmutset_tol)

### VertexMut::set\_tol!

```
def set_tol!(f64 tol)
```

**Eingabe:**

- `tol` (f64): Neue lokale Toleranz

**Ausgabe:** nichts

Setzt die lokale Toleranz des Vertex.

Vorbedingung: `tol` ≤ `MAX_LOCAL_TOL`; darüber ist das ein Bug, Operationen prüfen vorher und scheitern. Kosten: ein [`Arena::get_mut!`](#arenaget_mut).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut), [Bug::raise](#bugraise)

## VertexRef

*class* `VertexRef` · Modul `Topology` · Quelle: topologie.md · *nur im Text beschrieben*

Lesender Handle auf einen [`Vertex`](#vertex), geliefert von [`World::vertex`](#worldvertex). Speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach, und beantwortet kombinatorische Fragen (Verweisen folgen). Ein Handle fasst World und ID für die Dauer eines Ausdrucks zusammen; gespeichert werden nur IDs, Handles nie. Er lebt nicht über eine Änderung der World hinweg; Verstöße erkennt der Compiler (z. B. der Borrow Checker in Rust) oder ein Versionszähler an der World. Was Geometrie in der Orientierung auswertet oder Algorithmen höherer Schichten, hängt als Extension an diesem Handle. Den Point liefert [`VertexRef::point`](#vertexrefpoint) der orientierten Geometrie. Liegt im Modul der Topologie.

**Größe:** 16 B (8 B Reference + 4 B ID, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `world` | &[World](#world_2) | 8 B | Die World, in der nachgeschlagen wird. |
| `id` | [VertexId](#vertexid) | 4 B (+ 4 B Polster) | Die ID des [`Vertex`](#vertex). |

**Methoden:** [edges](#vertexrefedges) · [name](#vertexrefname) · [tol](#vertexreftol)

### VertexRef::edges

*nur im Text beschrieben*

```
def edges -> EdgeRef[]
```

**Eingabe:** keine

**Ausgabe:** [EdgeRef](#edgeref_3)[]: Handles auf alle Edges, die hier beginnen oder enden

Handles auf alle Edges, die hier beginnen oder enden. Liest bei jedem Aufruf in der World nach; als Iterator ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### VertexRef::name

*nur im Text beschrieben*

```
def name -> &Name?
```

**Eingabe:** keine

**Ausgabe:** &[Name](#name)?: Der Name des Vertex, leer nur innerhalb des Features, das ihn anlegt

Der Name des Vertex, leer nur innerhalb des Features, das ihn anlegt. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

### VertexRef::tol

*nur im Text beschrieben*

```
def tol -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Lokale Toleranz, leer heißt lineare Auflösung

Lokale Toleranz, leer heißt lineare Auflösung. Liest bei jedem Aufruf in der World nach; Kosten O(1) pro Nachschlagen in einer Arena, ohne Allokation.

**Ruft auf:** [Arena::get](#arenaget)

## World

*class* `World` · Modul `Topology` · Quelle: topologie.md

Alle Topologie eines Zustands: je eine Arena pro Objektart, eine Familie von IDs für alle Bodies. Die World ist der Wert, auf dem Operationen arbeiten und von dem jedes Feature eine Version hinterlässt; eine World, die ein Zustand ist, wird nie mehr geändert, ein Feature klont sie (O(1)) und lässt seine Operationen in den Klon schreiben. Alle Arenas liegen zentral in der World statt bei den Eltern, weil Edges und Vertices keinen eindeutigen Elternteil haben, eine ID beim Umhängen gleich bleibt und Cut und Boolean so nichts kopieren müssen. Invarianten: Die lokalen (jede Beziehung in beide Richtungen eingetragen, kein Verweis auf ein gelöschtes Objekt, höchstens zwei Lanes pro Edge, in jedem Loop schließen die Lanes aneinander an) stellt jede Methode der World selbst her, ein Verstoß ist ein Bug (`LocalInvariant`); die globalen gelten am Ende jeder Operation und werden mit `check_topology` geprüft. Geändert wird die Topologie nur über die Methoden der World, die beide Richtungen jeder Beziehung pflegen und kaskadierend löschen; Operationen höherer Schichten hängen als Extensions an ihr. Alle Reihenfolgen sind fest, damit dieselbe Folge von Aufrufen dieselben IDs vergibt. Liegt im Modul der Topologie.

**Größe:** 280 B inline (7 Arenas zu 40 B); Heap: die Bäume der Arenas, geteilt mit anderen Versionen, bei der realistischen World etwa 1,08 KB pro Face (geschätzt), gemessen 21,7 MB für 20.000 Faces und 292 KB pro Feature

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `bodies` | [Arena](#arena_1)&lt;[BodyId](#bodyid), [Body](#body)&gt; | 40 B + Heap: Bäume der Arena | Alle Bodies des Zustands. |
| `shells` | [Arena](#arena_1)&lt;[ShellId](#shellid), [Shell](#shell)&gt; | 40 B + Heap: Bäume der Arena | Alle Shells. |
| `faces` | [Arena](#arena_1)&lt;[FaceId](#faceid), [Face](#face)&gt; | 40 B + Heap: Bäume der Arena, typisch 100 bis 2.000 Faces, komplexe Teile 10.000 bis 50.000 | Alle Faces, auch der Weg zu den Faces einer Shell (Filter über `face.shell`). |
| `loops` | [Arena](#arena_1)&lt;[LoopId](#loopid), [Loop](#loop)&gt; | 40 B + Heap: Bäume der Arena, etwa 1,2 Loops pro Face | Alle Loops. |
| `lanes` | [Arena](#arena_1)&lt;[LaneId](#laneid), [Lane](#lane)&gt; | 40 B + Heap: Bäume der Arena, etwa 5 Lanes pro Face | Alle Lanes. |
| `edges` | [Arena](#arena_1)&lt;[EdgeId](#edgeid), [Edge](#edge)&gt; | 40 B + Heap: Bäume der Arena, etwa 2,5 Edges pro Face | Alle Edges. |
| `vertices` | [Arena](#arena_1)&lt;[VertexId](#vertexid), [Vertex](#vertex)&gt; | 40 B + Heap: Bäume der Arena, etwa 1,6 Vertices pro Face | Alle Vertices. |

**Methoden:** [add\_body!](#worldadd_body) · [add\_edge!](#worldadd_edge) · [add\_face!](#worldadd_face) · [add\_shell!](#worldadd_shell) · [add\_vertex!](#worldadd_vertex) · [body](#worldbody) · [body\_mut!](#worldbody_mut) · [check\_topology](#worldcheck_topology) · [compact](#worldcompact) · [copy\_body!](#worldcopy_body) · [cut\_ring!](#worldcut_ring) · [drop\_lane](#worlddrop_lane) · [edge](#worldedge) · [edge\_mut!](#worldedge_mut) · [face](#worldface) · [face\_mut!](#worldface_mut) · [face\_spec](#worldface_spec) · [join\_loops!](#worldjoin_loops) · [lane](#worldlane) · [lane\_mut!](#worldlane_mut) · [loop](#worldloop) · [loop\_mut!](#worldloop_mut) · [merge\_edges!](#worldmerge_edges) · [merge\_vertices!](#worldmerge_vertices) · [move\_face!](#worldmove_face) · [move\_shell!](#worldmove_shell) · [new](#worldnew) · [new\_lane](#worldnew_lane) · [position](#worldposition) · [regroup\_shells!](#worldregroup_shells) · [remove\_body!](#worldremove_body) · [remove\_edge!](#worldremove_edge) · [remove\_face!](#worldremove_face) · [reroute\_loop!](#worldreroute_loop) · [reverse\_shell!](#worldreverse_shell) · [set\_outer\_shell!](#worldset_outer_shell) · [shell](#worldshell) · [shell\_mut!](#worldshell_mut) · [split\_edge!](#worldsplit_edge) · [split\_face!](#worldsplit_face) · [vertex](#worldvertex) · [vertex\_mut!](#worldvertex_mut)

### World::add\_body!

```
def add_body!(BodyKind kind, Name name) -> BodyId
```

**Eingabe:**

- `kind` ([BodyKind](#bodykind)): Solid oder Sheet
- `name` ([Name](#name)): Name des Bodys; ohne Namen kann kein Body angelegt werden

**Ausgabe:** [BodyId](#bodyid): Der neue Body

Legt einen neuen Body ohne Shells an. Objekte werden von oben nach unten angelegt: erst Bodies und Shells, dann Vertices, Edges, zuletzt Faces.

Schreibt in die World (`!`). Ein Body ohne Shells ist ein erlaubter Zwischenzustand; am Ende der Operation verlangt `check_topology`, dass jede Shell Faces hat. Kosten: ein [`Arena::insert!`](#arenainsert).

**Ruft auf:** [Arena::insert!](#arenainsert)

### World::add\_edge!

```
def add_edge!(Curve curve, f64 t0, f64 t1, VertexId? start, VertexId? end, f64? tol, Name? name) -> EdgeId
```

**Eingabe:**

- `curve` ([Curve](#curve_1)): Die Curve der Edge, geteilt
- `t0` (f64): Parameter am Anfang
- `t1` (f64): Parameter am Ende, t0 < t1
- `start` ([VertexId](#vertexid)?): Vertex am Anfang, leer bei einer Ring-Edge
- `end` ([VertexId](#vertexid)?): Vertex am Ende, leer bei einer Ring-Edge
- `tol` (f64?): Lokale Toleranz, leer = lineare Auflösung
- `name` ([Name](#name)?): Name, leer wie bei add_vertex!

**Ausgabe:** [EdgeId](#edgeid): Die neue Edge

Legt eine neue Edge ohne Lanes an und trägt sie bei `start` und `end` in `vertex.edges` ein; `smooth` ist zunächst falsch. Eine Edge ohne Lanes ist ein erlaubter Zwischenzustand, bis `add_face!` oder eine Methode zum Teilen ihre Lanes anlegt.

Vorbedingung: `start` und `end` sind beide leer (Ring-Edge) oder beide gesetzt. Kosten: ein [`Arena::insert!`](#arenainsert) und O(Edges der Vertices).

**Ruft auf:** [Arena::insert!](#arenainsert), [Arena::get\_mut!](#arenaget_mut)

### World::add\_face!

```
def add_face!(ShellId shell, Surface surface, Facing facing, Name name, BlendKind? blend, LoopSpec loops[]) -> FaceId
```

**Eingabe:**

- `shell` ([ShellId](#shellid)): Shell, zu der das Face gehört
- `surface` ([Surface](#surface_1)): Die Surface, geteilt
- `facing` ([Facing](#facing)): Ob die Normale der Surface aus dem Material zeigt
- `name` ([Name](#name)): Name des Face, Pflicht
- `blend` ([BlendKind](#blendkind)?): Leer, außer die Operation legt ein Blend-Face an
- `loops` ([LoopSpec](#loopspec)[]): Die Loops mit ihren Lanes in Durchlaufrichtung

**Ausgabe:** [FaceId](#faceid): Das neue Face

Legt ein Face mit seinen Loops und Lanes in einem Schritt an, weil ein Face ohne Loops die ganze Surface bedeutet und eine Lane ohne Loop nicht existieren kann. Jede Lane wird in `edge.lanes` ihrer Edge eingetragen, `face.shell` auf `shell` gesetzt.

Prüft die lokalen Invarianten: Keine Edge bekommt eine dritte Lane, in jedem Loop endet jede Lane an dem Vertex, an dem die nächste beginnt (je nach `direction` `start` bzw. `end` der Edge), und ein Loop aus einer Lane ist nur mit einer Ring-Edge erlaubt; ein Verstoß ist ein Bug (`LocalInvariant`). Dass die PCurves mit `align_loop` ausgerichtet sind, prüft die Methode nicht, das tut `check_geometry`.

Kosten: O(Lanes) Einfügungen in die Arenas.

**Ruft auf:** [Arena::insert!](#arenainsert), [Arena::get\_mut!](#arenaget_mut), [Bug::raise](#bugraise)

### World::add\_shell!

```
def add_shell!(BodyId body) -> ShellId
```

**Eingabe:**

- `body` ([BodyId](#bodyid)): Body, in den die Shell kommt

**Ausgabe:** [ShellId](#shellid): Die neue Shell

Legt eine neue Shell ohne Faces an und trägt sie hinten in `body.shells` ein. Die erste Shell eines Bodys ist die äußere, jede weitere ein Hohlraum; wer anlegt, entscheidet damit die Rolle, die Topologie rechnet dafür nichts aus.

Schreibt in die World. Kosten O(Shells des Bodys).

**Ruft auf:** [Arena::insert!](#arenainsert), [Arena::get\_mut!](#arenaget_mut)

### World::add\_vertex!

```
def add_vertex!(Point point, f64? tol, Name? name) -> VertexId
```

**Eingabe:**

- `point` (Point): Lage des Vertex
- `tol` (f64?): Lokale Toleranz, leer = lineare Auflösung
- `name` ([Name](#name)?): Name, leer, wenn der Feature-Layer ihn am Ende des Features vergibt

**Ausgabe:** [VertexId](#vertexid): Der neue Vertex

Legt einen neuen Vertex ohne Edges an. Ein Vertex ohne Edges ist ein erlaubter Zwischenzustand, bis eine Edge an ihm angelegt wird. Kosten: ein [`Arena::insert!`](#arenainsert).

**Ruft auf:** [Arena::insert!](#arenainsert)

### World::body

*nur im Text beschrieben*

```
def body(BodyId id) -> BodyRef
```

**Eingabe:**

- `id` ([BodyId](#bodyid)): ID des Objekts

**Ausgabe:** [BodyRef](#bodyref_2): Lesender Handle

Liefert den lesenden Handle [`BodyRef`](#bodyref_2) auf das Objekt, der World und ID für die Dauer eines Ausdrucks zusammenfasst, z. B. `world.body(id).name`. Der Handle speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach; er lebt nicht über eine Änderung der World hinweg.

Vorbedingung: `id` ist in dieser World belegt; ein Zugriff über eine gelöschte ID ist ein Bug (`InvalidId`) beim ersten Nachschlagen. Kosten O(1), keine Allokation.

**Ruft auf:** nichts, was die Architektur nennt

### World::body\_mut!

*nur im Text beschrieben*

```
def body_mut!(BodyId id) -> BodyMut
```

**Eingabe:**

- `id` ([BodyId](#bodyid)): ID des Objekts

**Ausgabe:** [BodyMut](#bodymut): Schreibender Handle

Liefert den schreibenden Handle [`BodyMut`](#bodymut), über dessen Setter das Objekt verändert wird. Braucht exklusiven Zugriff auf die World: Solange der Handle existiert, gibt es keinen anderen Handle auf diese World.

Die Setter gehören zum Topologie-Modul und halten die World konsistent; neue Objekte werden nie über einen Handle angelegt. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### World::check\_topology

*nur im Text beschrieben*

```
def check_topology -> CheckError[]
```

**Eingabe:** keine

**Ausgabe:** [CheckError](#checkerror)[]: Alle Verstöße gegen die globalen Invarianten, leer, wenn die World gültig ist

Prüft die globalen Invarianten rein kombinatorisch: Jede Edge hat eine oder zwei Lanes (`EdgeLanes`), bei zwei ist eine `Along` und eine `Against` (`SameDirection`), jeder Vertex hat eine Edge (`VertexWithoutEdges`), jede Shell hat Faces, die Shells eines Solids sind geschlossen (`OpenShell`), jedes Objekt ist von den Bodies aus erreichbar (`Unreachable`), beide Richtungen jeder Beziehung sind eingetragen, und am Ende eines Features hat jedes Face, jede Edge und jeder Vertex einen Namen (`Unnamed`). Für jede Shell prüft es Euler-Poincaré ohne den Genus der Faces über χ′ = V − E + Σ_f (2 − L_f) + B: χ′ ist gerade und χ′ ≤ 2 + 2 T, mit T der Anzahl der Faces auf Surfaces, die in beiden Richtungen periodisch sind (`EulerPoincare`); dafür liest es nur `periods` der Surface, ohne Auswertung.

Läuft während der Entwicklung vollständig nach jeder Operation; ein Verstoß am Ende eines Features wird zum Bug `Check(CheckError)`. Später wird ohne Änderung der Schnittstelle auf eine Prüfung über [`Arena::diff`](#arenadiff) in O(Änderungen) gelockert; die vollständige bleibt für Debug-Build, Import und `deep_check`.

Kosten: O(World), bei 20.000 Faces etwa 5 bis 20 ms.

**Ruft auf:** [Arena::iter](#arenaiter), [Shell::closedness](#shellclosedness), [SurfaceEval::periods](#surfaceevalperiods)

### World::compact

```
def move compact -> World
```

**Eingabe:** keine

**Ausgabe:** [World](#world_2): Verdichtete World mit neuen IDs

Verbraucht `self`, verdichtet alle Arenas mit [`Arena::compact`](#arenacompact) und schreibt alle Verweise mit den zurückgegebenen Zuordnungen auf die neuen IDs um. Alle IDs ändern sich, und die neue World teilt nichts mehr mit anderen Versionen; deshalb nur sinnvoll, wenn keine alten Versionen mehr gebraucht werden, z. B. beim Speichern. Wer die World behalten will, klont sie vorher.

Kosten: O(Objekte der World), eine vollständige Kopie aller Arenas.

**Ruft auf:** [Arena::compact](#arenacompact)

### World::copy\_body!

```
def copy_body!(BodyId body) -> BodyId
```

**Eingabe:**

- `body` ([BodyId](#bodyid)): Der zu kopierende Body, bleibt unverändert

**Ausgabe:** [BodyId](#bodyid): Der neue Body

Legt einen neuen Body derselben Art mit einer Kopie jeder Shell, jedes Face, Loops, jeder Lane, Edge und jedes Vertex von `body` an, in derselben Reihenfolge und mit denselben Verbindungen. Die Kopie teilt alle Geometrie und übernimmt Namen, `facing`, `direction`, `blend`, `smooth` und Toleranzen. Die einzige Methode, die Topologie vervielfältigt; für Features, die ein Werkzeug für mehrere Ziele brauchen, weil `boolean!` seine Werkzeuge verbraucht.

Ablauf: die Faces des Bodys in der Reihenfolge ihrer IDs, daraus Edges und Vertices in der Reihenfolge, in der sie beim Durchlaufen der Loops zuerst vorkommen; dann werden Body, Shells, Vertices, Edges (mit den neuen Vertices) und Faces mit `add_face!` angelegt, jede [`LaneSpec`](#lanespec) mit der neuen Edge, derselben `direction` und derselben PCurve. Eine Tabelle alte → neue ID pro Objektart schreibt die Verweise um. Bleiben Original und Kopie unverändert im Zustand, ist das ein Bug (`DuplicateName`).

Kosten: O(Objekte des Bodys), bei der realistischen World etwa 11 Objekte und 1,08 KB neuer Speicher pro Face, etwa 6 µs pro Face, für 20.000 Faces etwa 0,1 s; dazu eine Allokation pro Objektart für die Tabellen, nach der Methode freigegeben.

**Ruft auf:** [Arena::iter](#arenaiter), [World::add\_body!](#worldadd_body), [World::add\_shell!](#worldadd_shell), [World::add\_vertex!](#worldadd_vertex), [World::add\_edge!](#worldadd_edge), [World::add\_face!](#worldadd_face)

### World::cut\_ring!

```
def cut_ring!(FaceId face, LoopSpec ring, LoopId loops_to_new[]) -> FaceId?
```

**Eingabe:**

- `face` ([FaceId](#faceid)): Das Face, in das der Ring eingefügt wird
- `ring` ([LoopSpec](#loopspec)): Geschlossene Kette angelegter Edges ohne Lanes in diesem Face, die keinen Vertex eines Loops berührt
- `loops_to_new` ([LoopId](#loopid)[]): Loops von face, die links vom Ring liegen und ins neue Face fallen

**Ausgabe:** [FaceId](#faceid)?: Das neue Face links vom Ring, leer, wenn der Ring nicht trennt

Fügt eine geschlossene Kette (auch eine einzelne Ring-Edge) mit beliebiger Windungszahl in das Face ein. Zuerst stellt die Methode fest, ob der Ring trennt: Er trennt genau dann nicht, wenn die Surface in beiden Richtungen periodisch ist, kein Loop von `face` windet und `ring` windet (Windungszahlen aus den Endpunkten der PCurves, wie [`Loop::winding`](#loopwinding)). Trennt er, entsteht ein neues Face links von `ring` (in Laufrichtung, von der Seite der Normale des Face gesehen) mit `ring` und den Loops `loops_to_new`, und `face` behält die ID, `ring` in Gegenrichtung und die übrigen Loops. Trennt er nicht, bekommt `face` den Ring in beiden Richtungen als zwei Loops.

Vorbedingungen: In `ring` endet jede Lane, wo die nächste beginnt; die PCurves sind mit `align_loop` ausgerichtet; `loops_to_new` ist eine Teilmenge der Loops von `face` und leer, wenn der Ring nicht trennt (lokale Invariante). Welche Loops ins neue Face fallen, entscheidet der Aufrufer geometrisch (z. B. mit [`FaceRef::classify_against`](#facerefclassify_against)). Beide Stücke tragen Name und `blend` des Originals.

Kosten: O(Lanes des Face) für die Windungszahlen, ohne Auswertung einer Surface, und O(Lanes von `ring` + Lanes der Loops in `loops_to_new`) für Anlegen und Umhängen; Allokationen nur für die neuen Loops und Lanes.

**Ruft auf:** [SurfaceEval::periods](#surfaceevalperiods), [PCurveEval::eval](#pcurveevaleval), [World::new\_lane](#worldnew_lane), [Arena::insert!](#arenainsert), [Arena::get\_mut!](#arenaget_mut), [Bug::raise](#bugraise)

### World::drop\_lane

*nur im Text beschrieben*

```
def drop_lane(LaneId lane, bool cascade)
```

**Eingabe:**

- `lane` ([LaneId](#laneid)): Die zu löschende Lane
- `cascade` (bool): Edge ohne Lanes und Vertex ohne Edges mitlöschen

**Ausgabe:** nichts

Privater Baustein des Topologie-Moduls: trägt die Lane aus `edge.lanes` und `loop.lanes` aus und löscht sie. Mit `cascade` wird eine Edge, die danach keine Lane hat, gelöscht und aus `vertex.edges` ihrer Vertices ausgetragen, und ein Vertex ohne Edges ebenso. Schreibt in die World.

Kosten: O(Länge des Loops).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut), [Arena::remove!](#arenaremove)

### World::edge

*nur im Text beschrieben*

```
def edge(EdgeId id) -> EdgeRef
```

**Eingabe:**

- `id` ([EdgeId](#edgeid)): ID des Objekts

**Ausgabe:** [EdgeRef](#edgeref_3): Lesender Handle

Liefert den lesenden Handle [`EdgeRef`](#edgeref_3) auf das Objekt, der World und ID für die Dauer eines Ausdrucks zusammenfasst, z. B. `world.edge(id).name`. Der Handle speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach; er lebt nicht über eine Änderung der World hinweg.

Vorbedingung: `id` ist in dieser World belegt; ein Zugriff über eine gelöschte ID ist ein Bug (`InvalidId`) beim ersten Nachschlagen. Kosten O(1), keine Allokation.

**Ruft auf:** nichts, was die Architektur nennt

### World::edge\_mut!

*nur im Text beschrieben*

```
def edge_mut!(EdgeId id) -> EdgeMut
```

**Eingabe:**

- `id` ([EdgeId](#edgeid)): ID des Objekts

**Ausgabe:** [EdgeMut](#edgemut): Schreibender Handle

Liefert den schreibenden Handle [`EdgeMut`](#edgemut), über dessen Setter das Objekt verändert wird. Braucht exklusiven Zugriff auf die World: Solange der Handle existiert, gibt es keinen anderen Handle auf diese World.

Die Setter gehören zum Topologie-Modul und halten die World konsistent; neue Objekte werden nie über einen Handle angelegt. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### World::face

*nur im Text beschrieben*

```
def face(FaceId id) -> FaceRef
```

**Eingabe:**

- `id` ([FaceId](#faceid)): ID des Objekts

**Ausgabe:** [FaceRef](#faceref_3): Lesender Handle

Liefert den lesenden Handle [`FaceRef`](#faceref_3) auf das Objekt, der World und ID für die Dauer eines Ausdrucks zusammenfasst, z. B. `world.face(id).name`. Der Handle speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach; er lebt nicht über eine Änderung der World hinweg.

Vorbedingung: `id` ist in dieser World belegt; ein Zugriff über eine gelöschte ID ist ein Bug (`InvalidId`) beim ersten Nachschlagen. Kosten O(1), keine Allokation.

**Ruft auf:** nichts, was die Architektur nennt

### World::face\_mut!

*nur im Text beschrieben*

```
def face_mut!(FaceId id) -> FaceMut
```

**Eingabe:**

- `id` ([FaceId](#faceid)): ID des Objekts

**Ausgabe:** [FaceMut](#facemut): Schreibender Handle

Liefert den schreibenden Handle [`FaceMut`](#facemut), über dessen Setter das Objekt verändert wird. Braucht exklusiven Zugriff auf die World: Solange der Handle existiert, gibt es keinen anderen Handle auf diese World.

Die Setter gehören zum Topologie-Modul und halten die World konsistent; neue Objekte werden nie über einen Handle angelegt. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### World::face\_spec

*nur im Text beschrieben*

```
def face_spec(FaceSpec spec) -> FaceSpecRef
```

**Eingabe:**

- `spec` ([FaceSpec](#facespec_1)): Das geplante Face, dessen Lanes auf Edges dieser World verweisen

**Ausgabe:** [FaceSpecRef](#facespecref_2): Lesender Handle auf das geplante Face

Liefert den Handle [`FaceSpecRef`](#facespecref_2), der die World und eine Reference auf `spec` hält, damit die Face-Algorithmen ein geplantes Face behandeln können wie ein angelegtes (z. B. im Blend, der seine Sheet-Stücke teilt und klassifiziert, bevor er sie anlegt).

Vorbedingung: Alle Edges, auf die die [`LaneSpec`](#lanespec) von `spec` verweisen, sind in dieser World belegt. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### World::join\_loops!

```
def join_loops!(FaceId face, LaneId at_start, LaneId at_end, LaneSpec path[])
```

**Eingabe:**

- `face` ([FaceId](#faceid)): Das Face, dessen zwei Loops verbunden werden
- `at_start` ([LaneId](#laneid)): Lane des ersten Loops, die am Anfang von path beginnt
- `at_end` ([LaneId](#laneid)): Lane des zweiten Loops, die am Ende von path beginnt
- `path` ([LaneSpec](#lanespec)[]): Kette angelegter Edges ohne Lanes vom ersten zum zweiten Loop

**Ausgabe:** nichts

Verbindet zwei Loops K1 und K2 desselben Face mit einer Kette in beiden Richtungen zu einem Loop (ein Schlitz, beide Lanes jeder neuen Edge im selben Face); das Face bleibt eines. K1 wird: K1 ab `at_start` ganz herum, path, K2 ab `at_end` ganz herum, path rückwärts. Die Lanes von K2 wechseln zu K1, die Lanes von path werden neu angelegt, K2 wird aus `face.loops` ausgetragen und gelöscht.

Vorbedingungen: K1 ≠ K2, beide in `face`; `at_start` beginnt am Anfang, `at_end` am Ende von path; path ist eine Kette aus Edges ohne Lanes. Die Endpunkte kommen danach zweimal in K1 vor, spätere Ketten brauchen deshalb `at_start` bzw. `at_end`.

Kosten: O(Länge von K1 + K2 + path).

**Ruft auf:** [World::position](#worldposition), [World::new\_lane](#worldnew_lane), [Arena::get\_mut!](#arenaget_mut), [Arena::remove!](#arenaremove)

### World::lane

```
def lane(LaneId id) -> LaneRef
```

**Eingabe:**

- `id` ([LaneId](#laneid)): ID des Objekts

**Ausgabe:** [LaneRef](#laneref_1): Lesender Handle

Liefert den lesenden Handle [`LaneRef`](#laneref_1) auf das Objekt, der World und ID für die Dauer eines Ausdrucks zusammenfasst, z. B. `world.lane(id).name`. Der Handle speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach; er lebt nicht über eine Änderung der World hinweg.

Vorbedingung: `id` ist in dieser World belegt; ein Zugriff über eine gelöschte ID ist ein Bug (`InvalidId`) beim ersten Nachschlagen. Kosten O(1), keine Allokation.

**Ruft auf:** nichts, was die Architektur nennt

### World::lane\_mut!

```
def lane_mut!(LaneId id) -> LaneMut
```

**Eingabe:**

- `id` ([LaneId](#laneid)): ID des Objekts

**Ausgabe:** [LaneMut](#lanemut): Schreibender Handle

Liefert den schreibenden Handle [`LaneMut`](#lanemut), über dessen Setter das Objekt verändert wird. Braucht exklusiven Zugriff auf die World: Solange der Handle existiert, gibt es keinen anderen Handle auf diese World.

Die Setter gehören zum Topologie-Modul und halten die World konsistent; neue Objekte werden nie über einen Handle angelegt. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### World::loop

*nur im Text beschrieben*

```
def loop(LoopId id) -> LoopRef
```

**Eingabe:**

- `id` ([LoopId](#loopid)): ID des Objekts

**Ausgabe:** [LoopRef](#loopref): Lesender Handle

Liefert den lesenden Handle [`LoopRef`](#loopref) auf das Objekt, der World und ID für die Dauer eines Ausdrucks zusammenfasst, z. B. `world.loop(id).name`. Der Handle speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach; er lebt nicht über eine Änderung der World hinweg.

Vorbedingung: `id` ist in dieser World belegt; ein Zugriff über eine gelöschte ID ist ein Bug (`InvalidId`) beim ersten Nachschlagen. Kosten O(1), keine Allokation.

**Ruft auf:** nichts, was die Architektur nennt

### World::loop\_mut!

*nur im Text beschrieben*

```
def loop_mut!(LoopId id) -> LoopMut
```

**Eingabe:**

- `id` ([LoopId](#loopid)): ID des Objekts

**Ausgabe:** [LoopMut](#loopmut): Schreibender Handle

Liefert den schreibenden Handle [`LoopMut`](#loopmut), über dessen Setter das Objekt verändert wird. Braucht exklusiven Zugriff auf die World: Solange der Handle existiert, gibt es keinen anderen Handle auf diese World.

Die Setter gehören zum Topologie-Modul und halten die World konsistent; neue Objekte werden nie über einen Handle angelegt. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### World::merge\_edges!

```
def merge_edges!(EdgeId keep, EdgeId remove, bool opposite, PCurve pcurves[], f64 tol)
```

**Eingabe:**

- `keep` ([EdgeId](#edgeid)): Die Edge, die bleibt
- `remove` ([EdgeId](#edgeid)): Die Edge, die gelöscht wird
- `opposite` (bool): Die Edges laufen gegeneinander; direction der umgehängten Lanes wird umgeschaltet
- `pcurves` ([PCurve](#pcurve_1)[]): Neue PCurves der Lanes von remove im Parameter der Curve von keep, in der Reihenfolge von remove.lanes; leer, wenn beide dieselbe Curve im selben Parameter haben
- `tol` (f64): Neue Toleranz von keep (rechnet der Aufrufer)

**Ausgabe:** nichts

Vereinigt zwei Edges, die dieselbe Kurve beschreiben, z. B. eine Schnitt-Edge des Ziels mit ihrem Gegenstück im Werkzeug beim Boolean. Jede Lane von `remove` wird Lane von `keep` an derselben Stelle ihres Loops, bei `opposite` mit umgeschalteter `direction`, bei nicht leerem `pcurves` mit ersetzter PCurve. Dann wird `remove` aus `vertex.edges` ausgetragen und gelöscht; `keep` bekommt `tol` wie bei `merge_vertices!` und behält `smooth`. Die Richtung kommt als Parameter, weil Ring-Edges und geschlossene Edges keine Richtung aus ihren Vertices haben.

Vorbedingungen: Beide Edges haben dieselben Vertices (bei `opposite` vertauscht, vorher mit `merge_vertices!` vereinigt) oder sind beide Ring-Edges; zusammen höchstens zwei Lanes; `pcurves` ist leer oder hat so viele Einträge wie `remove.lanes`, leer nur bei derselben Curve und demselben Bereich ohne `opposite`.

Kosten: O(1) bis auf das Austragen aus `vertex.edges`.

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut), [Arena::remove!](#arenaremove)

### World::merge\_vertices!

```
def merge_vertices!(VertexId keep, VertexId remove, f64 tol)
```

**Eingabe:**

- `keep` ([VertexId](#vertexid)): Der Vertex, der bleibt
- `remove` ([VertexId](#vertexid)): Der Vertex, der gelöscht wird
- `tol` (f64): Neue Toleranz von keep, die beide Points umfasst (rechnet der Aufrufer)

**Ausgabe:** nichts

Ersetzt `remove` in allen Edges durch `keep`: Für jede Edge in `remove.edges` wird `start` bzw. `end` zu `keep`, und die Edge kommt in `keep.edges`, wenn sie dort noch nicht steht; eine Edge zwischen beiden wird so eine geschlossene Edge an `keep`. Dann wird `remove` gelöscht; `keep` bekommt `tol` (leer, wenn `tol` die lineare Auflösung nicht übersteigt) und behält seinen Namen. Lanes ändern sich nicht.

Vorbedingung: `keep` ≠ `remove`. Dass die Kurve einer so entstehenden geschlossenen Edge geschlossen ist, verantwortet der Aufrufer. Kosten: O(Edges von remove · Edges von keep).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut), [Arena::remove!](#arenaremove)

### World::move\_face!

```
def move_face!(FaceId face, ShellId to)
```

**Eingabe:**

- `face` ([FaceId](#faceid)): Das umzuhängende Face
- `to` ([ShellId](#shellid)): Die neue Shell

**Ausgabe:** nichts

Hängt das Face in eine andere Shell um, indem `face.shell` = `to` gesetzt wird; die Zugehörigkeit steht nur am Face. Für das Zusammenbauen im Boolean.

Dass danach Edges zwei Shells verbinden, ist ein erlaubter Zwischenzustand, den `regroup_shells!` auflöst. Kosten O(1).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut)

### World::move\_shell!

```
def move_shell!(ShellId shell, BodyId to)
```

**Eingabe:**

- `shell` ([ShellId](#shellid)): Die umzuhängende Shell
- `to` ([BodyId](#bodyid)): Der neue Body

**Ausgabe:** nichts

Hängt die Shell in einen anderen Body um: aus `shells` des alten Bodys ausgetragen, hinten in `to.shells` eingetragen, `shell.body` = `to`. Die äußere Shell eines neuen Bodys wird deshalb zuerst umgehängt. Für Operationen, die einen Body zerlegen oder Stücke zusammenführen (z. B. Boolean, Cut); kopiert wird nichts, alle Objekte behalten ihre IDs.

Ein Body ohne Shells bleibt stehen, ihn löscht der Aufrufer mit `remove_body!`. Kosten O(Shells des Bodys).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut)

### World::new

```
def new -> World
```

**Eingabe:** keine

**Ausgabe:** [World](#world_2): Leere World

Legt eine World ohne Objekte an. Jede Arena gründet dabei eine neue Familie von IDs.

Kosten: eine Allokation pro Arena für den Zähler der Familie.

**Ruft auf:** [Arena::new](#arenanew)

### World::new\_lane

*nur im Text beschrieben*

```
def new_lane(LoopId loop, usize at, LaneSpec spec) -> LaneId
```

**Eingabe:**

- `loop` ([LoopId](#loopid)): Loop, in den die Lane kommt
- `at` (usize): Stelle in loop.lanes
- `spec` ([LaneSpec](#lanespec)): Edge, direction und PCurve der Lane

**Ausgabe:** [LaneId](#laneid): Die neue Lane

Privater Baustein des Topologie-Moduls: legt eine Lane an, trägt sie in `edge.lanes` ein und an der Stelle `at` in `loop.lanes`. Schreibt in die World.

Eine dritte Lane an einer Edge ist ein Bug (`LocalInvariant`). Kosten: O(Länge des Loops) für das Einfügen.

**Ruft auf:** [Arena::insert!](#arenainsert), [Arena::get\_mut!](#arenaget_mut), [Bug::raise](#bugraise)

### World::position

*nur im Text beschrieben*

```
def position(LoopId loop, LaneId lane) -> usize
```

**Eingabe:**

- `loop` ([LoopId](#loopid)): Der Loop
- `lane` ([LaneId](#laneid)): Eine Lane dieses Loops

**Ausgabe:** usize: Stelle der Lane in loop.lanes

Privater Baustein des Topologie-Moduls: sucht die Stelle der Lane in ihrem Loop, weil die Position nicht gespeichert wird. Ein Bogen von Lane a bis vor Lane b ist `loop.lanes` ab `position(a)` zyklisch bis vor `position(b)`.

Kosten: O(Länge des Loops).

**Ruft auf:** [Arena::get](#arenaget)

### World::regroup\_shells!

```
def regroup_shells!(BodyId body) -> ShellId[]
```

**Eingabe:**

- `body` ([BodyId](#bodyid)): Body, dessen Shells neu zusammengesetzt werden

**Ausgabe:** [ShellId](#shellid)[]: Die Shells in der Reihenfolge der Komponenten

Setzt die Shells des Bodys aus dem Zusammenhang seiner Faces neu zusammen: (1) die Faces aller Shells des Bodys in einem Durchlauf über `world.faces`, in der Reihenfolge ihrer IDs; (2) Zusammenhangskomponenten über Edges mit Union-Find, für jede Lane wird das Face der Partner-Lane vereinigt, eine Edge mit einer Lane verbindet nichts; (3) Komponenten nach ihrem kleinsten [`FaceId`](#faceid) geordnet; (4) jede bisherige Shell geht in der Reihenfolge von `body.shells` an die Komponente mit ihrem kleinsten Face, wenn diese noch keine hat, Komponenten ohne Shell bekommen eine neue, bisherige Shells ohne Komponente werden gelöscht; (5) jedes Face bekommt die Shell seiner Komponente.

Welche Shell die äußere ist und welche Hohlräume sind, entscheidet der Aufrufer geometrisch und ordnet mit `move_shell!` und `set_outer_shell!`. Shells werden wiederverwendet, damit [`Arena::diff`](#arenadiff) sie als geändert statt als gelöscht und neu meldet.

Kosten: O(Faces der World) für den Durchlauf und O(Lanes des Bodys · α) für Union-Find; eine Allokation für die Liste der Faces und eine für Union-Find.

**Ruft auf:** [Arena::iter](#arenaiter), [LaneRef::partner](#lanerefpartner), [World::add\_shell!](#worldadd_shell), [Arena::get\_mut!](#arenaget_mut), [Arena::remove!](#arenaremove)

### World::remove\_body!

```
def remove_body!(BodyId body)
```

**Eingabe:**

- `body` ([BodyId](#bodyid)): Der zu löschende Body

**Ausgabe:** nichts

Löscht den Body kaskadierend: die Faces aller seiner Shells (gefunden in einem Durchlauf über `world.faces`) mit `remove_face!` in der Reihenfolge ihrer IDs, also mit Loops, Lanes, Edges ohne Lanes und Vertices ohne Edges, dann die Shells, dann den Body.

Danach ist kein gelöschtes Objekt von der World aus erreichbar. Kosten: O(Faces der World + Lanes des Bodys).

**Ruft auf:** [Arena::iter](#arenaiter), [World::remove\_face!](#worldremove_face), [Arena::remove!](#arenaremove)

### World::remove\_edge!

```
def remove_edge!(EdgeId edge)
```

**Eingabe:**

- `edge` ([EdgeId](#edgeid)): Eine Edge ohne Lanes

**Ausgabe:** nichts

Löscht eine Edge, die keine Lane hat, trägt sie aus `vertex.edges` aus und löscht danach ihre Vertices, wenn sie keine Edges mehr haben. Für Edges, die eine Operation angelegt und nicht gebraucht hat, z. B. Randkurven eines Sheet-Stücks im Blend, das nicht angelegt wird.

Vorbedingung: `edge` hat keine Lanes, sonst Bug (`LocalInvariant`). Kosten: O(Edges ihrer Vertices).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut), [Arena::remove!](#arenaremove), [Bug::raise](#bugraise)

### World::remove\_face!

```
def remove_face!(FaceId face)
```

**Eingabe:**

- `face` ([FaceId](#faceid)): Das zu löschende Face

**Ausgabe:** nichts

Löscht das Face kaskadierend: Für jeden Loop und jede seiner Lanes in Reihenfolge `drop_lane` ohne Kaskade, wobei sich die Methode jede Edge merkt, die danach keine Lane mehr hat; dann werden Loops und Face gelöscht, zuletzt die gemerkten Edges in der Reihenfolge, in der sie anfielen, und die Vertices, die dadurch keine Edge mehr haben. Erst die Lanes, dann die Edges, damit eine Edge mit beiden Lanes im selben Face (Schlitz) einmal gelöscht wird.

Die Shell bleibt, auch wenn sie leer wird; leere Shells räumt `regroup_shells!` bzw. der Aufrufer mit `remove_body!` auf. Kosten: O(Lanes des Face · Länge des Loops).

**Ruft auf:** [World::drop\_lane](#worlddrop_lane), [Arena::remove!](#arenaremove)

### World::reroute\_loop!

```
def reroute_loop!(FaceId face, LaneId from, LaneId to, LaneSpec path[])
```

**Eingabe:**

- `face` ([FaceId](#faceid)): Das Face des Loops
- `from` ([LaneId](#laneid)): Erste ersetzte Lane
- `to` ([LaneId](#laneid)): Letzte ersetzte Lane, im selben Loop
- `path` ([LaneSpec](#lanespec)[]): Ersatz aus angelegten Edges, vom Start-Vertex von from zum End-Vertex von to

**Ausgabe:** nichts

Ersetzt im Loop K von `face` die zusammenhängende Folge der Lanes von `from` bis `to` (beide einschließlich, in Durchlaufrichtung) durch path: Die ersetzten Lanes werden in Reihenfolge mit `drop_lane` und Kaskade gelöscht, ihre Edges bleiben nur, solange sie eine Lane haben; an ihrer Stelle werden die Lanes von path eingefügt. Ist die Folge der ganze Loop, ist path eine geschlossene Kette (auch eine Ring-Edge), die K ersetzt und keinen Vertex eines anderen Loops von `face` berührt. Kombinatorisch: Ob das Face wächst oder schrumpft, weiß der Aufrufer. Für das Neuberanden kreuzender Flächen im Blend.

Vorbedingungen: `to` liegt in K, K gehört zu `face`; jede Edge von path hat höchstens eine Lane. Die lokalen Invarianten hält die Methode ein; Euler-Poincaré gilt erst wieder, wenn die Operation auch die Faces auf der anderen Seite umgebaut hat.

Kosten: O(Länge von K + Länge von path).

**Ruft auf:** [World::position](#worldposition), [World::drop\_lane](#worlddrop_lane), [World::new\_lane](#worldnew_lane)

### World::reverse\_shell!

```
def reverse_shell!(ShellId shell)
```

**Eingabe:**

- `shell` ([ShellId](#shellid)): Die umzudrehende Shell

**Ausgabe:** nichts

Dreht alle Faces der Shell um, ohne ihre Fläche zu ändern: Für jedes Face wird `facing` umgeschaltet, jeder Loop umgekehrt (Reihenfolge von `loop.lanes`) und `direction` jeder Lane umgeschaltet. Surface, Curve, PCurve, Point, t0 und t1 bleiben. Danach umfasst jedes Face denselben Teil seiner Fläche, an jeder Edge ist weiterhin eine Lane `Along` und eine `Against`, und alle Normalen zeigen in die andere Richtung. Die einzige Stelle, an der `facing` geändert wird; ein einzelnes Face umzudrehen würde die Invariante an seinen Edges verletzen.

Ob die Shell danach in einen anderen Body gehört oder ihre Rolle wechselt, regelt der Aufrufer mit `move_shell!`. Anwendungen: Boolean Subtract, Vorderseite eines Sheets, Import. Kosten: O(Faces der World) für das Finden der Faces, O(Lanes der Shell) für das Umdrehen.

**Ruft auf:** [Arena::iter](#arenaiter), [Arena::get\_mut!](#arenaget_mut)

### World::set\_outer\_shell!

```
def set_outer_shell!(ShellId shell)
```

**Eingabe:**

- `shell` ([ShellId](#shellid)): Die künftige äußere Shell

**Ausgabe:** nichts

Rückt `shell` an die erste Stelle von `shells` ihres Bodys und macht sie so zur äußeren; die übrigen behalten ihre Reihenfolge. Kosten O(Shells des Bodys).

**Ruft auf:** [Arena::get\_mut!](#arenaget_mut)

### World::shell

*nur im Text beschrieben*

```
def shell(ShellId id) -> ShellRef
```

**Eingabe:**

- `id` ([ShellId](#shellid)): ID des Objekts

**Ausgabe:** [ShellRef](#shellref): Lesender Handle

Liefert den lesenden Handle [`ShellRef`](#shellref) auf das Objekt, der World und ID für die Dauer eines Ausdrucks zusammenfasst, z. B. `world.shell(id).name`. Der Handle speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach; er lebt nicht über eine Änderung der World hinweg.

Vorbedingung: `id` ist in dieser World belegt; ein Zugriff über eine gelöschte ID ist ein Bug (`InvalidId`) beim ersten Nachschlagen. Kosten O(1), keine Allokation.

**Ruft auf:** nichts, was die Architektur nennt

### World::shell\_mut!

*nur im Text beschrieben*

```
def shell_mut!(ShellId id) -> ShellMut
```

**Eingabe:**

- `id` ([ShellId](#shellid)): ID des Objekts

**Ausgabe:** [ShellMut](#shellmut): Schreibender Handle

Liefert den schreibenden Handle [`ShellMut`](#shellmut), über dessen Setter das Objekt verändert wird. Braucht exklusiven Zugriff auf die World: Solange der Handle existiert, gibt es keinen anderen Handle auf diese World.

Die Setter gehören zum Topologie-Modul und halten die World konsistent; neue Objekte werden nie über einen Handle angelegt. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### World::split\_edge!

```
def split_edge!(EdgeId edge, f64 t, VertexId vertex) -> EdgeId?
```

**Eingabe:**

- `edge` ([EdgeId](#edgeid)): Die zu teilende Edge
- `t` (f64): Parameter der Curve, an dem geteilt wird
- `vertex` ([VertexId](#vertexid)): Der Vertex an der Teilungsstelle, vom Aufrufer angelegt oder gewählt

**Ausgabe:** [EdgeId](#edgeid)?: Die neue Edge von t bis zum alten Ende, leer bei einer Ring-Edge

Teilt die Edge bei `t` am Vertex `vertex`; die Topologie wertet die Curve nicht aus. Bei einer Edge mit Vertices legt sie eine neue Edge über [t, t1] mit derselben Curve, Toleranz, `smooth` und demselben Namen an, die alte endet bei t an `vertex`; jede Lane bekommt eine Partner-Lane auf der neuen Edge mit derselben `direction` und demselben PCurve-Objekt, bei `Along` im Loop direkt danach, bei `Against` direkt davor. Eine Ring-Edge wird stattdessen eine geschlossene Edge über [t, t + (t1 − t0)], die bei `vertex` beginnt und endet, ohne neue Edge und ohne neue Lane.

Vorbedingungen: t0 < t < t1 nach der Parameterauflösung (bei einer Ring-Edge t in [t0, t1), der Aufrufer holt t vorher in den Bereich), `vertex` ist kein Vertex der Edge. Beide Stücke tragen den Namen des Originals.

Kosten: O(Länge der beiden Loops), eine neue Edge und zwei Lanes.

**Ruft auf:** [World::add\_edge!](#worldadd_edge), [World::new\_lane](#worldnew_lane), [World::position](#worldposition), [Arena::get\_mut!](#arenaget_mut)

### World::split\_face!

```
def split_face!(FaceId face, LaneId at_start, LaneId at_end, LaneSpec path[], LoopId inner_to_new[]) -> FaceId
```

**Eingabe:**

- `face` ([FaceId](#faceid)): Das zu teilende Face
- `at_start` ([LaneId](#laneid)): Lane des Loops K, die am Anfang von path beginnt
- `at_end` ([LaneId](#laneid)): Lane desselben Loops, die am Ende von path beginnt
- `path` ([LaneSpec](#lanespec)[]): Kette angelegter Edges ohne Lanes, in Richtung der Kette
- `inner_to_new` ([LoopId](#loopid)[]): Andere Loops von face, die ins neue Face fallen (geometrisch vom Aufrufer entschieden)

**Ausgabe:** [FaceId](#faceid): Das neue Face

Teilt das Face entlang einer Kette, die an zwei Vertices desselben Loops K beginnt und endet. Bogen₁ ist K von `at_start` bis vor `at_end`, Bogen₂ von `at_end` bis vor `at_start`. Ein neues Face F2 mit Shell, Surface, `facing`, Name und `blend` von `face` bekommt einen Loop aus path (neue Lanes) und Bogen₂; K wird Bogen₁ plus path rückwärts (neue Lanes mit umgeschalteter `direction` und derselben PCurve). Die Loops aus `inner_to_new` wechseln zu F2. So liegt F2 links von path, und jede Edge von path hat danach eine `Along`- und eine `Against`-Lane.

Vorbedingungen: `at_end` liegt im Loop von `at_start`, der zu `face` gehört; `at_start` beginnt am Anfang S, `at_end` am Ende T von path; path ist eine Kette aus Edges ohne Lanes; S = T ist erlaubt. Der Aufrufer wählt die Lanes, weil ein Vertex mehrmals im Loop vorkommen kann. Verstöße sind Bugs (`LocalInvariant`).

Kosten: O(Länge von K + Länge von path + Anzahl in `inner_to_new`), Allokationen für F2, seinen Loop und 2 · Länge von path Lanes. Euler-Poincaré bleibt erfüllt.

**Ruft auf:** [World::position](#worldposition), [World::new\_lane](#worldnew_lane), [Arena::insert!](#arenainsert), [Arena::get\_mut!](#arenaget_mut)

### World::vertex

*nur im Text beschrieben*

```
def vertex(VertexId id) -> VertexRef
```

**Eingabe:**

- `id` ([VertexId](#vertexid)): ID des Objekts

**Ausgabe:** [VertexRef](#vertexref_3): Lesender Handle

Liefert den lesenden Handle [`VertexRef`](#vertexref_3) auf das Objekt, der World und ID für die Dauer eines Ausdrucks zusammenfasst, z. B. `world.vertex(id).name`. Der Handle speichert keine Daten des Objekts, sondern schlägt bei jedem Zugriff in der World nach; er lebt nicht über eine Änderung der World hinweg.

Vorbedingung: `id` ist in dieser World belegt; ein Zugriff über eine gelöschte ID ist ein Bug (`InvalidId`) beim ersten Nachschlagen. Kosten O(1), keine Allokation.

**Ruft auf:** nichts, was die Architektur nennt

### World::vertex\_mut!

*nur im Text beschrieben*

```
def vertex_mut!(VertexId id) -> VertexMut
```

**Eingabe:**

- `id` ([VertexId](#vertexid)): ID des Objekts

**Ausgabe:** [VertexMut](#vertexmut): Schreibender Handle

Liefert den schreibenden Handle [`VertexMut`](#vertexmut), über dessen Setter das Objekt verändert wird. Braucht exklusiven Zugriff auf die World: Solange der Handle existiert, gibt es keinen anderen Handle auf diese World.

Die Setter gehören zum Topologie-Modul und halten die World konsistent; neue Objekte werden nie über einen Handle angelegt. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

# Sketch

Eigenes Modul: Sketches, ihr Solver, Regions und Profile.

[ArcEntity](#arcentity) · [CircleEntity](#circleentity) · [Constraint](#constraint) · [ConstraintId](#constraintid) · [ControlPointSplineEntity](#controlpointsplineentity) · [EllipseEntity](#ellipseentity) · [EllipticalArcEntity](#ellipticalarcentity) · [Entity](#entity) · [EntityCurve](#entitycurve) · [EntityGeometry](#entitygeometry) · [EntityId](#entityid) · [GeometricConstraint](#geometricconstraint) · [InterpolatingSplineEntity](#interpolatingsplineentity) · [LineEntity](#lineentity) · [PointEntity](#pointentity) · [Region](#region) · [Sketch](#sketch_1) · [SketchAnalysis](#sketchanalysis) · [SketchConstraint](#sketchconstraint) · [SketchError](#sketcherror) · [SketchHistory](#sketchhistory) · [SketchLoop](#sketchloop) · [SketchObject](#sketchobject) · [SketchPoint](#sketchpoint) · [SketchPointId](#sketchpointid) · [SketchProfile](#sketchprofile) · [SketchSegment](#sketchsegment) · [Trim](#trim) · [ValueConstraint](#valueconstraint)

## ArcEntity

*class* `ArcEntity<P>` · Modul `Sketch` · Quelle: sketch.md

Ein Kreisbogen, der von `start` über `mid` nach `end` läuft. Statt einer Normale trägt er `mid`, damit Ebene und Richtung immer eindeutig sind und der Solver den Bogen nicht in sein Gegenstück umkehren kann; `start`, `mid` und `end` liegen nie auf einer Geraden. Implizite Gleichungen, die der Solver erzwingt: alle drei Punkte gleich weit von `center`, `mid` gleich weit von `start` und `end`, räumlich alle vier Punkte in einer Ebene. Liegt im Modul Sketch.

**Größe:** 16 B (P = [`SketchPointId`](#sketchpointid)) bzw. 32 B (P = [`Name`](#name))

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `center` | P | 4 B bzw. 8 B | Mittelpunkt. |
| `start` | P | 4 B bzw. 8 B | Anfang des Bogens. |
| `mid` | P | 4 B bzw. 8 B | Punkt auf dem Bogen, gleich weit von `start` und `end`; legt Ebene und Drehsinn fest. |
| `end` | P | 4 B bzw. 8 B | Ende des Bogens. |

## CircleEntity

*class* `CircleEntity<P>` · Modul `Sketch` · Quelle: sketch.md

Ein Vollkreis um `center` mit `radius`. Radius und, bei räumlichen Sketches, die Normale sind Unbekannte des Solvers; räumlich erzwingt er die implizite Gleichung |`normal`| = 1. Invariante: `normal` ist bei ebenen Sketches leer, dort gilt die z-Achse des Koordinatensystems. Übersetzt wird er immer gegen den Uhrzeigersinn, sodass das Innere links liegt. Liegt im Modul Sketch.

**Größe:** 48 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `center` | P | 4 B bzw. 8 B (auf 8 B gepolstert) | Mittelpunkt. |
| `radius` | f64 | 8 B | Radius, eine Unbekannte des Solvers. |
| `normal` | [Vec3](#vec3)? | 32 B | Normale der Kreisebene in räumlichen Sketches, ein Einheitsvektor als Unbekannte. |

## Constraint

*enum* `Constraint<P, E>` · Modul `Sketch` · Quelle: sketch.md

Ein Constraint des Sketches, entweder geometrisch oder eine Bemaßung mit Wert, generisch über den Verweis auf Punkte (`P`) und Entities (`E`): innen [`SketchPointId`](#sketchpointid) und [`EntityId`](#entityid), an der Schnittstelle jeweils [`Name`](#name). Beide Arten liegen in derselben Arena, damit der Solver sie einheitlich melden kann. Jeder Constraint ergibt eine oder mehrere Gleichungen r(x) = 0. Liegt im Modul Sketch.

**Größe:** 32 B (IDs) bzw. 40 B (Name)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Geometric` | [GeometricConstraint](#geometricconstraint)&lt;P, E&gt; | 16 B (IDs) bzw. 32 B (Name) | Geometrische Bedingung ohne Wert, z. B. parallel oder tangential. |
| `Value` | [ValueConstraint](#valueconstraint)&lt;P, E&gt; | 24 B (IDs) bzw. 32 B (Name) | Bemaßung mit einem Wert in mm oder rad, z. B. Abstand oder Radius. |

## ConstraintId

*value class* `ConstraintId` · Modul `Sketch` · Quelle: sketch.md

Interne ID eines [`SketchConstraint`](#sketchconstraint) in der Arena `Sketch.constraints`, in der geometrische Constraints und Bemaßungen gemeinsam liegen, damit der Solver sie einheitlich melden kann. Nach außen hat jeder Constraint einen [`Name`](#name). Liegt im Modul Sketch.

**Größe:** 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Platz des Constraints in der Arena `Sketch.constraints`. |

## ControlPointSplineEntity

*class* `ControlPointSplineEntity<P>` · Modul `Sketch` · Quelle: sketch.md

Eine NURBS-Spline über gewöhnliche Sketch-Punkte als Kontrollpunkte; Knoten und Gewichte sind feste Daten, nur die Kontrollpunkte bewegen sich. Invarianten: Grad, Knoten und Gewichte erfüllen die Invarianten der NURBS, insbesondere C2 (innere Knoten höchstens mit Vielfachheit `degree` − 2), bei `closed` ist der Grad mindestens 3; geprüft von [`Sketch::add_entity`](#sketchadd_entity) mit [`KnotVector::new`](#knotvectornew) und [`KnotVector::check_weights`](#knotvectorcheck_weights). Die Regularität hängt von der Lösung ab und wird erst bei der Übersetzung geprüft (`Degenerate`). Eine Spline mit Knick sind zwei Splines an einem gemeinsamen Punkt. Liegt im Modul Sketch.

**Größe:** 88 B + Heap: 4 B (IDs) bzw. 8 B (Name) je Kontrollpunkt, 8 B je Knoten, 8 B je Gewicht

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `control_points` | P[] | 24 B + 4 B bzw. 8 B pro Element (Heap); Länge unbegrenzt | Die Kontrollpunkte, bei `closed` umlaufend (auf den letzten folgt der erste). |
| `degree` | u32 | 4 B (auf 8 B gepolstert) | Grad der Spline, 1 bis `MAX_NURBS_DEGREE`, bei `closed` mindestens 3. |
| `knots` | f64[] | 24 B + 8 B pro Element (Heap); Länge unbegrenzt | Knotenvektor, offen vollständig und geklemmt, bei `closed` eine Periode. |
| `weights` | f64[] | 24 B + 8 B pro Element (Heap); leer oder so viele wie Kontrollpunkte | Gewichte der Kontrollpunkte; leer bei einer nicht rationalen Spline. |
| `closed` | bool | 1 B (auf 8 B gepolstert) | Periodische Spline ohne Endpunkte. |

## EllipseEntity

*class* `EllipseEntity<P>` · Modul `Sketch` · Quelle: sketch.md

Eine Vollellipse aus Mittelpunkt und den Endpunkten beider Halbachsen als Punkte, damit Constraints beide gleich behandeln können (z. B. `PointPointDistance(center, axis2, …)`). Welche Halbachse länger ist, ist nicht festgelegt. Implizite Gleichung: `axis1 − center` senkrecht zu `axis2 − center`; räumlich legen die drei Punkte die Ebene fest. Liegt im Modul Sketch.

**Größe:** 12 B (P = [`SketchPointId`](#sketchpointid)) bzw. 24 B (P = [`Name`](#name))

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `center` | P | 4 B bzw. 8 B | Mittelpunkt. |
| `axis1` | P | 4 B bzw. 8 B | Endpunkt der ersten Halbachse. |
| `axis2` | P | 4 B bzw. 8 B | Endpunkt der zweiten Halbachse, senkrecht zur ersten. |

## EllipticalArcEntity

*class* `EllipticalArcEntity<P>` · Modul `Sketch` · Quelle: sketch.md

Ein Ellipsenbogen, der gegen den Uhrzeigersinn von `start` nach `end` läuft, gesehen aus Richtung (axis1 − center) × (axis2 − center). Implizite Gleichungen wie bei [`EllipseEntity`](#ellipseentity), dazu liegen `start` und `end` auf der Ellipse und räumlich in ihrer Ebene. Liegt im Modul Sketch.

**Größe:** 20 B (P = [`SketchPointId`](#sketchpointid)) bzw. 40 B (P = [`Name`](#name))

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `center` | P | 4 B bzw. 8 B | Mittelpunkt. |
| `axis1` | P | 4 B bzw. 8 B | Endpunkt der ersten Halbachse. |
| `axis2` | P | 4 B bzw. 8 B | Endpunkt der zweiten Halbachse; mit `axis1` legt er den Drehsinn fest. |
| `start` | P | 4 B bzw. 8 B | Anfang des Bogens auf der Ellipse. |
| `end` | P | 4 B bzw. 8 B | Ende des Bogens auf der Ellipse. |

## Entity

*class* `Entity` · Modul `Sketch` · Quelle: sketch.md

Eine Entity des Sketches (Linie, Kreis, Bogen, Ellipse, Spline oder einzelner Punkt) mit Verweisen auf ihre Punkte. Sie ist ein Solver-Objekt, keine Curve der Geometrie; in eine Curve übersetzt sie erst [`Sketch::entity_curve`](#sketchentity_curve). Invarianten: Alle Punkte der Geometrie sind lebende Punkte des Sketches, bei Splines erfüllen Grad, Knoten und Gewichte die Invarianten der NURBS; hergestellt von [`Sketch::add_entity`](#sketchadd_entity). Die impliziten Gleichungen ihrer Art erzwingt der Solver. Liegt im Modul Sketch.

**Größe:** 112 B + Heap der Spline-Arrays

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name nach außen, z. B. Sketch 1 / Line 3, beim Anlegen vergeben. |
| `geometry` | [EntityGeometry](#entitygeometry)&lt;[SketchPointId](#sketchpointid)&gt; | 96 B + Heap der Spline-Arrays | Art der Entity mit ihren Punkten als interne IDs. |
| `construction` | bool | 1 B (auf 8 B gepolstert) | Konstruktionsgeometrie wird gelöst, gehört aber zu keiner Region, z. B. eine Centerline für Revolve. |

## EntityCurve

*class* `EntityCurve` · Modul `Sketch` · Quelle: sketch.md

Eine Entity, übersetzt in eine unveränderliche Curve der Geometrie in Koordinaten des Sketches (z = 0), mit ihrem Bereich und ihren Endpunkten; Eingabe von Schnitten und Graph in [`Sketch::regions`](#sketchregions). Invarianten: t0 < t1; bei einer geschlossenen Entity ist t1 − t0 die Periode und `start`, `end` sind leer; die Curve läuft in Richtung der Entity. Hergestellt von [`Sketch::entity_curve`](#sketchentity_curve). Liegt im Modul Sketch.

**Größe:** 160 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve_1) | 128 B | Die Curve der Entity in Koordinaten des Sketches. |
| `t0` | f64 | 8 B | Anfang des Bereichs. |
| `t1` | f64 | 8 B | Ende des Bereichs. |
| `closed` | bool | 1 B (auf 4 B gepolstert) | Kreis, Ellipse oder geschlossene Spline ohne Endpunkte. |
| `start` | [SketchPointId](#sketchpointid)? | 4 B | Der Punkt der Entity bei t0, damit Endpunkte zu Knoten des Graphen werden. |
| `end` | [SketchPointId](#sketchpointid)? | 4 B (auf 8 B gepolstert) | Der Punkt der Entity bei t1. |

## EntityGeometry

*enum* `EntityGeometry<P>` · Modul `Sketch` · Quelle: sketch.md

Die Arten von Entities, generisch über die Art des Verweises auf einen Punkt: innen [`SketchPointId`](#sketchpointid) (in [`Entity`](#entity)), an der Schnittstelle [`Name`](#name) (in [`Sketch::add_entity`](#sketchadd_entity)). Jede Variante trägt genau die Punkte und Werte, die ihre Art braucht; Rechteck, Polygon und Langloch sind keine Arten, sondern Werkzeuge aus mehreren Entities. Liegt im Modul Sketch.

**Größe:** 96 B für P = [`SketchPointId`](#sketchpointid) und für P = [`Name`](#name) (größte Variante [`ControlPointSplineEntity`](#controlpointsplineentity) 88 B + Tag 8 B), Splines zusätzlich ihre Arrays auf dem Heap

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Point` | [PointEntity](#pointentity)&lt;P&gt; | 4 B (IDs) bzw. 8 B (Name) | Ein einzelner Punkt, der für sich etwas bedeutet, z. B. der Mittelpunkt einer Bohrung. |
| `Line` | [LineEntity](#lineentity)&lt;P&gt; | 8 B (IDs) bzw. 16 B (Name) | Eine Strecke zwischen zwei Punkten. |
| `Circle` | [CircleEntity](#circleentity)&lt;P&gt; | 48 B | Ein Vollkreis mit Mittelpunkt und Radius. |
| `Arc` | [ArcEntity](#arcentity)&lt;P&gt; | 16 B (IDs) bzw. 32 B (Name) | Ein Kreisbogen, der durch drei Punkte auf ihm und den Mittelpunkt bestimmt ist. |
| `Ellipse` | [EllipseEntity](#ellipseentity)&lt;P&gt; | 12 B (IDs) bzw. 24 B (Name) | Eine Vollellipse aus Mittelpunkt und den Endpunkten beider Halbachsen. |
| `EllipticalArc` | [EllipticalArcEntity](#ellipticalarcentity)&lt;P&gt; | 20 B (IDs) bzw. 40 B (Name) | Ein Ellipsenbogen zwischen zwei Punkten auf der Ellipse. |
| `InterpolatingSpline` | [InterpolatingSplineEntity](#interpolatingsplineentity)&lt;P&gt; | 32 B + 4 B (IDs) bzw. 8 B (Name) je Punkt (Heap) | Eine Spline, die durch gegebene Punkte läuft. |
| `ControlPointSpline` | [ControlPointSplineEntity](#controlpointsplineentity)&lt;P&gt; | 88 B + Heap der Arrays | Eine NURBS-Spline über Kontrollpunkte mit festen Knoten und Gewichten. |

## EntityId

*value class* `EntityId` · Modul `Sketch` · Quelle: sketch.md

Interne ID einer [`Entity`](#entity) in der Arena `Sketch.entities`. Constraints verweisen innen über sie auf Entities, an der Schnittstelle über den [`Name`](#name). Die Arena stellt beim Einfügen sicher, dass sie in der Familie neu ist. Liegt im Modul Sketch.

**Größe:** 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Platz der Entity in der Arena `Sketch.entities`. |

## GeometricConstraint

*enum* `GeometricConstraint<P, E>` · Modul `Sketch` · Quelle: sketch.md

Geometrische Bedingungen ohne Wert. Jede Variante trägt genau die Punkte und Entities, die sie braucht; ob die Entities die passende Art haben, prüft [`Sketch::add_constraint`](#sketchadd_constraint). `Tangent`, `CurvatureContinuous` und `G3` gibt es für jedes Paar von Kurvenarten, was die zweistufigen Ableitungen möglich machen. Einen Constraint „Punkt auf Punkt“ gibt es nicht, dafür werden Punkte geteilt. Liegt im Modul Sketch.

**Größe:** 16 B (IDs: größte Variante 12 B + Tag 4 B) bzw. 32 B (Name: 24 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `HorizontalLine` | E line | 4 B (IDs) bzw. 8 B (Name) | Die Linie ist parallel zur x-Achse des Koordinatensystems. |
| `HorizontalPoints` | P a, P b | 8 B (IDs) bzw. 16 B (Name) | Zwei Punkte haben dasselbe y. |
| `VerticalLine` | E line | 4 B (IDs) bzw. 8 B (Name) | Die Linie ist parallel zur y-Achse. |
| `VerticalPoints` | P a, P b | 8 B (IDs) bzw. 16 B (Name) | Zwei Punkte haben dasselbe x. |
| `AlongZLine` | E line | 4 B (IDs) bzw. 8 B (Name) | Die Linie ist parallel zur z-Achse, nur räumlich. |
| `AlongZPoints` | P a, P b | 8 B (IDs) bzw. 16 B (Name) | Zwei Punkte liegen auf einer Parallelen zur z-Achse, nur räumlich. |
| `Parallel` | E line_a, E line_b | 8 B (IDs) bzw. 16 B (Name) | Zwei Linien sind parallel. |
| `Perpendicular` | E line_a, E line_b | 8 B (IDs) bzw. 16 B (Name) | Zwei Linien stehen senkrecht. |
| `Collinear` | E line_a, E line_b | 8 B (IDs) bzw. 16 B (Name) | Zwei Linien liegen auf derselben Geraden. |
| `Tangent` | E curve_a, E curve_b | 8 B (IDs) bzw. 16 B (Name) | G1 zwischen zwei Kurven, am gemeinsamen Punkt oder irgendwo. |
| `CurvatureContinuous` | E curve_a, E curve_b | 8 B (IDs) bzw. 16 B (Name) | G2 am gemeinsamen Punkt. |
| `G3` | E curve_a, E curve_b | 8 B (IDs) bzw. 16 B (Name) | G3 am gemeinsamen Punkt. |
| `Concentric` | E a, E b | 8 B (IDs) bzw. 16 B (Name) | Kreise, Bögen oder Ellipsen haben denselben Mittelpunkt. |
| `EqualLength` | E line_a, E line_b | 8 B (IDs) bzw. 16 B (Name) | Zwei Linien sind gleich lang. |
| `EqualRadius` | E a, E b | 8 B (IDs) bzw. 16 B (Name) | Kreise und Bögen haben denselben Radius. |
| `Midpoint` | P point, E line | 8 B (IDs) bzw. 16 B (Name) | Der Punkt liegt in der Mitte der Linie. |
| `Symmetric` | P a, P b, E line | 12 B (IDs) bzw. 24 B (Name) | Zwei Punkte liegen spiegelbildlich zur Linie. |
| `PointOnCurve` | P point, E curve | 8 B (IDs) bzw. 16 B (Name) | Der Punkt liegt auf der Kurve; so hängen z. B. die Enden nach `trim` und `extend` an der schneidenden Entity. |
| `Fix` | P point | 4 B (IDs) bzw. 8 B (Name) | Der Punkt bleibt, wo er ist. |

## InterpolatingSplineEntity

*class* `InterpolatingSplineEntity<P>` · Modul `Sketch` · Quelle: sketch.md

Eine Spline, die durch die gegebenen Punkte läuft. Ihre Kontrollpunkte folgen aus einer Interpolation; wie sie parametrisiert ist (feste Knoten oder Sehnenlänge) und damit ihre Ableitungen nach den Punkten, ist offen. Keine impliziten Gleichungen. Übersetzt wird sie in eine [`NurbsCurve`](#nurbscurve) aus den Kontrollpunkten der Interpolation. Liegt im Modul Sketch.

**Größe:** 32 B + 4 B (P = [`SketchPointId`](#sketchpointid)) bzw. 8 B (P = [`Name`](#name)) je Punkt (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `points` | P[] | 24 B + 4 B bzw. 8 B pro Element (Heap); Länge unbegrenzt | Die Punkte, durch die die Spline läuft. |
| `closed` | bool | 1 B (auf 8 B gepolstert) | Geschlossene Spline ohne Endpunkte. |

## LineEntity

*class* `LineEntity<P>` · Modul `Sketch` · Quelle: sketch.md

Eine Strecke von `start` nach `end`. Keine impliziten Gleichungen; in Stufe 1 der Ableitungen ist sie linear in ihren Punkten. Übersetzt wird sie in eine [`Line`](#line) von `start` mit normierter Richtung über [0, |end − start|]. Liegt im Modul Sketch.

**Größe:** 8 B (P = [`SketchPointId`](#sketchpointid)) bzw. 16 B (P = [`Name`](#name))

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `start` | P | 4 B bzw. 8 B | Anfangspunkt; legt mit `end` die Richtung der Entity fest. |
| `end` | P | 4 B bzw. 8 B | Endpunkt. |

## PointEntity

*class* `PointEntity<P>` · Modul `Sketch` · Quelle: sketch.md

Ein einzelner Punkt als Entity, wenn er für sich etwas bedeutet (z. B. Mittelpunkt einer Bohrung). Punkte, die nur Enden oder Mittelpunkte anderer Entities sind, brauchen keine [`PointEntity`](#pointentity). Keine impliziten Gleichungen; [`Sketch::entity_curve`](#sketchentity_curve) liefert für sie keine Curve, sie gehört zu keiner Region. Liegt im Modul Sketch.

**Größe:** 4 B (P = [`SketchPointId`](#sketchpointid)) bzw. 8 B (P = [`Name`](#name))

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `point` | P | 4 B bzw. 8 B | Der Punkt, den die Entity darstellt. |

## Region

*class* `Region` · Modul `Sketch` · Quelle: sketch.md

Ein zusammenhängendes Gebiet der Ebene, das die Entities eines ebenen Sketches begrenzen, ohne dass eine hindurchläuft, z. B. jede Hälfte eines Kreises mit einer Linie hindurch oder der Ring zwischen zwei Kreisen. Regions werden nicht gespeichert, sondern von [`Sketch::regions`](#sketchregions) aus dem gelösten Sketch berechnet und benannt, im Feature und in der UI mit demselben Code und deshalb mit denselben Namen. Invarianten: Die äußere Kontur läuft gegen den Uhrzeigersinn, Löcher im Uhrzeigersinn, die Fläche liegt links; `bounds` ist sortiert und ohne Doppelte. Liegt im Modul Sketch.

**Größe:** 104 B + Heap: 16 B je Bound, 48 B je Loop mit 160 B je Segment und 24 B je Ecke

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name mit Glied `Twin` und Schlüssel `Evidence::Bounded`, unabhängig von der Lage, damit er an der Region bleibt, wohin sie auch wandert. |
| `bounds` | [Bound](#bound)[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Begrenzende Entities mit der Seite, auf der die Region liegt, auch die der Löcher, sortiert wie `Evidence::Bounded`; Grundlage des Namens. |
| `loops` | [SketchLoop](#sketchloop)[] | 24 B + 48 B pro Element (Heap); Länge unbegrenzt | Der Rand: zuerst die äußere Kontur, dann die Löcher, ein Segment je Kante des Graphen. |
| `box` | [Box3](#box3) | 48 B | Box der äußeren Kontur in Koordinaten des Sketches, für den Rang bei gleichen Bounds und die [`SplitGroup`](#splitgroup). |

## Sketch

*class* `Sketch` · Modul `Sketch` · Quelle: sketch.md

Ein ebener oder räumlicher Sketch mit Punkten, Entities und Constraints in einem Koordinatensystem, das das Sketch-Feature fertig übergibt. Er ist unveränderlich: Jede Methode unter Bearbeiten ändert und löst in einem Schritt und gibt einen neuen Sketch oder einen Fehler zurück, einen halb geänderten Sketch gibt es nicht. Invarianten: In einem ebenen Sketch (`planar`) ist z jedes Punkts genau 0; Entities, die sich treffen, teilen denselben [`SketchPointId`](#sketchpointid); jeder Name in `index` bezeichnet ein lebendes Objekt; die gespeicherten Koordinaten, Radien und Normalen sind das Ergebnis des letzten Lösens und die Startwerte für das nächste; `analysis` gehört zur letzten strukturellen Änderung. Hergestellt werden sie von den Methoden unter Bearbeiten, die nach jeder Änderung lösen und, außer `drag`, analysieren. Das Modul Sketch hängt nur von Teilen der geometrischen Algorithmen, Geometrie, Numerik und Namen ab, nicht von der Topologie, und läuft deshalb auch für sich allein, z. B. als WebAssembly im Frontend. Der Solver ist deterministisch: gleiche Eingabe und Version ergeben auf jeder Plattform bitgleich dasselbe.

**Größe:** 304 B (mit [`PersistentMap`](#persistentmap) als 8 B Shared-Wurzel angenommen) + Heap: 32 B je Punkt, 112 B je Entity (plus Arrays der Splines), 40 B je Constraint, je Name im Index 16 B, dazu die Knoten von Arenas und Index, die zwischen Versionen geteilt werden; typisch etwa 50 Entities

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name des Sketch-Features, z. B. Sketch 1, Basis aller Namen im Sketch. |
| `counters` | [NameCounters](#namecounters) | 24 B + 4 B je Art von Token (Heap) | Nächste Nummer pro Art von Entity, für Punkte, Constraints und für Stücke nach `split` und `trim`, damit Nummern nie wiederverwendet werden. |
| `frame` | [Frame](#frame) | 104 B | Rechtshändiges Koordinatensystem des Sketches: z ist die Normale der Ebene, x und y die Achsen; alle Koordinaten beziehen sich darauf. |
| `planar` | bool | 1 B (auf 8 B gepolstert) | Speichert, ob der Sketch eben ist, statt es mit Toleranz zu messen; nur ebene Sketches haben Regions. |
| `points` | [Arena](#arena_1)&lt;[SketchPointId](#sketchpointid), [SketchPoint](#sketchpoint)&gt; | 40 B + 32 B je Punkt (Heap, in geteilten Blättern) | Alle Punkte des Sketches mit ihren gelösten Koordinaten. |
| `entities` | [Arena](#arena_1)&lt;[EntityId](#entityid), [Entity](#entity)&gt; | 40 B + 112 B je Entity (Heap, in geteilten Blättern), Splines zusätzlich ihre Arrays | Alle Entities (Linien, Kreise, Bögen, Ellipsen, Splines, einzelne Punkte). |
| `constraints` | [Arena](#arena_1)&lt;[ConstraintId](#constraintid), [SketchConstraint](#sketchconstraint)&gt; | 40 B + 40 B je Constraint (Heap, in geteilten Blättern) | Geometrische Constraints und Bemaßungen in einer Arena, damit sie einheitlich gemeldet werden können. |
| `index` | [PersistentMap](#persistentmap)&lt;[Name](#name), [SketchObject](#sketchobject)&gt; | wie [`PersistentMap`](#persistentmap) (Größe dort nicht festgelegt, hier 8 B angenommen) + 16 B je Eintrag (Heap) | Übersetzt die Namen der Schnittstelle in interne IDs, ein Nachschlagen pro Verweis. |
| `analysis` | [SketchAnalysis](#sketchanalysis) | 32 B + 8 B je bestimmtem Objekt (Heap) | Ergebnis der letzten Analyse (Freiheitsgrade, bestimmte Objekte), das beim Ziehen unverändert angezeigt wird. |

**Methoden:** [add\_constraint](#sketchadd_constraint) · [add\_entity](#sketchadd_entity) · [add\_point](#sketchadd_point) · [drag](#sketchdrag) · [entity\_curve](#sketchentity_curve) · [extend](#sketchextend) · [merge\_points](#sketchmerge_points) · [profiles](#sketchprofiles) · [regions](#sketchregions) · [remove\_constraint](#sketchremove_constraint) · [remove\_entity](#sketchremove_entity) · [solve](#sketchsolve) · [split](#sketchsplit) · [trim](#sketchtrim)

### Sketch::add\_constraint

```
def add_constraint(Constraint<Name, Name> constraint) -> Result<(Sketch, Name), SketchError>
```

**Eingabe:**

- `constraint` ([Constraint](#constraint)&lt;[Name](#name), [Name](#name)&gt;): Der Constraint mit Punkten und Entities als Namen.

**Ausgabe:** Result&lt;([Sketch](#sketch_1), [Name](#name)), [SketchError](#sketcherror)&gt;: Der neue Sketch und der Name des Constraints, z. B. Sketch 1 / Constraint 12.

Übersetzt die Namen in IDs, prüft, ob die Entities die passende Art haben (z. B. Linien bei `Parallel`) und ob der Constraint zum Sketch passt (`AlongZLine`, `AlongZPoints` und `ZDistance` nur räumlich), legt ihn mit der nächsten Nummer an, löst und analysiert. Erst die Analyse erkennt redundante Constraints mit nicht verschwindendem Residuum. `self` bleibt unverändert.

Scheitern: `Unknown`, `WrongEntityKind`, `SpatialOnly`, `Overconstrained` mit den widersprüchlichen Constraints, `NotConverged`.

**Ruft auf:** [PersistentMap::get](#persistentmapget), [Arena::get](#arenaget), [NameCounters::next!](#namecountersnext), [Name::numbered](#namenumbered), [Arena::insert!](#arenainsert), [PersistentMap::set!](#persistentmapset), [Sketch::solve](#sketchsolve), [Matrix::qr](#matrixqr), [QR::rank](#qrrank), [QR::null\_space](#qrnull_space), [QR::dependent\_rows](#qrdependent_rows)

### Sketch::add\_entity

```
def add_entity(EntityGeometry<Name> geometry, bool construction) -> Result<(Sketch, Name), SketchError>
```

**Eingabe:**

- `geometry` ([EntityGeometry](#entitygeometry)&lt;[Name](#name)&gt;): Art und Punkte der Entity, die Punkte als Namen bestehender Punkte.
- `construction` (bool): Ob die Entity Konstruktionsgeometrie ist, die gelöst wird, aber zu keiner Region gehört.

**Ausgabe:** Result&lt;([Sketch](#sketch_1), [Name](#name)), [SketchError](#sketcherror)&gt;: Der neue Sketch und der Name der Entity, z. B. Sketch 1 / Line 4.

Legt eine Entity auf bestehenden Punkten an: übersetzt die Namen der Punkte über den Index in IDs, prüft bei einer [`ControlPointSplineEntity`](#controlpointsplineentity) Grad, Knoten und Gewichte gegen die Invarianten der NURBS (mit [`KnotVector::new`](#knotvectornew) und [`KnotVector::check_weights`](#knotvectorcheck_weights), insbesondere innere Knoten höchstens mit Vielfachheit `degree` − 2), benennt die Entity nach Sketch, Art und der nächsten Nummer ihrer Art, löst und analysiert. `self` bleibt unverändert.

Scheitern: `Unknown` für einen Namen, der keinen Punkt dieses Sketches bezeichnet, `InvalidSpline` mit dem [`NurbsError`](#nurbserror), und die Fehler von Lösen und Analyse (`NotConverged`, `Overconstrained`).

**Ruft auf:** [PersistentMap::get](#persistentmapget), [KnotVector::new](#knotvectornew), [KnotVector::check\_weights](#knotvectorcheck_weights), [NameCounters::next!](#namecountersnext), [Name::numbered](#namenumbered), [Arena::insert!](#arenainsert), [PersistentMap::set!](#persistentmapset), [Sketch::solve](#sketchsolve), [Matrix::qr](#matrixqr), [QR::rank](#qrrank), [QR::null\_space](#qrnull_space), [QR::dependent\_rows](#qrdependent_rows)

### Sketch::add\_point

```
def add_point(Vec3 position) -> Result<(Sketch, Name), SketchError>
```

**Eingabe:**

- `position` ([Vec3](#vec3)): Startkoordinaten des Punkts im Koordinatensystem des Sketches.

**Ausgabe:** Result&lt;([Sketch](#sketch_1), [Name](#name)), [SketchError](#sketcherror)&gt;: Der neue Sketch und der Name des Punkts, z. B. Sketch 1 / Point 7.

Legt einen Punkt an, benennt ihn mit `Name::numbered(Sketch, SketchPoint, n)` und der nächsten Nummer aus `counters`, trägt ihn in den Index ein, löst und analysiert. `self` bleibt unverändert.

Scheitern: die Fehler des Lösens (`NotConverged`). Kosten der Analyse: dichte QR mit O(m·n²).

**Ruft auf:** [NameCounters::next!](#namecountersnext), [Name::numbered](#namenumbered), [Arena::insert!](#arenainsert), [PersistentMap::set!](#persistentmapset), [Sketch::solve](#sketchsolve), [Matrix::qr](#matrixqr), [QR::rank](#qrrank), [QR::null\_space](#qrnull_space), [QR::dependent\_rows](#qrdependent_rows)

### Sketch::drag

```
def drag(Name point, Vec3 target) -> Result<Sketch, SketchError>
```

**Eingabe:**

- `point` ([Name](#name)): Der gezogene Punkt.
- `target` ([Vec3](#vec3)): Die Lage, zu der der Punkt gezogen wird, in Koordinaten des Sketches.

**Ausgabe:** Result&lt;[Sketch](#sketch_1), [SketchError](#sketcherror)&gt;: Der neue Sketch in der gezogenen Lage.

Setzt den Punkt auf `target`, gibt ihm im Gauß-Newton-Verfahren das hohe Gewicht eines gezogenen Punkts (Konstante, 10⁴) und löst; der Rest folgt ihm mit minimaler Bewegung. Ohne Analyse: `analysis` bleibt die der letzten strukturellen Änderung, weil sich die Struktur nicht ändert und die dichte QR bei 2.000 Unbekannten Sekunden kostet. `self` bleibt unverändert.

Wird viele Male pro Sekunde aufgerufen (etwa dreißigmal); die Ergebnisse dienen nur der Anzeige und kommen erst beim Loslassen mit [`SketchHistory::push!`](#sketchhistorypush) in die History. Scheitern: `Unknown`, `NotConverged`.

**Ruft auf:** [PersistentMap::get](#persistentmapget), [GaussNewton::solve](#gaussnewtonsolve)

### Sketch::entity\_curve

```
def entity_curve(EntityId entity) -> Result<EntityCurve?, SketchError>
```

**Eingabe:**

- `entity` ([EntityId](#entityid)): Die Entity, die übersetzt wird.

**Ausgabe:** Result&lt;[EntityCurve](#entitycurve)?, [SketchError](#sketcherror)&gt;: Die Entity als Curve der Geometrie mit Bereich und Endpunkten; leer bei einer [`PointEntity`](#pointentity).

Übersetzt eine Entity in der gelösten Lage in eine unveränderliche Curve in Koordinaten des Sketches, die in Richtung der Entity läuft: [`LineEntity`](#lineentity) als [`Line`](#line) über [0, Länge], [`CircleEntity`](#circleentity) als [`Circle`](#circle) gegen den Uhrzeigersinn über [0, 2π], [`ArcEntity`](#arcentity) als [`Circle`](#circle) mit x zu start und z = ±z je nach Drehsinn von start → mid → end, Ellipse und Ellipsenbogen als [`Ellipse`](#ellipse) mit der längeren Halbachse als `major`, Splines als [`NurbsCurve`](#nurbscurve) (die interpolierende über die Kontrollpunkte der Interpolation). Auf diese Richtung bezieht sich die Seite einer Region ([`RegionSide`](#regionside)).

Scheitern: `Degenerate`, wenn die Entity keine gültige Curve ergibt, z. B. eine Linie oder ein Radius unter der linearen Auflösung oder eine Spline mit Spitze (ein [`NurbsError`](#nurbserror) wird `Degenerate`).

**Ruft auf:** [Arena::get](#arenaget), [Frame::new](#framenew), [Vec3::cross](#vec3cross), [KnotVector::new](#knotvectornew), [NurbsCurve::new](#nurbscurvenew)

### Sketch::extend

```
def extend(Name entity, Name end, Name target) -> Result<Sketch, SketchError>
```

**Eingabe:**

- `entity` ([Name](#name)): Die Entity, die verlängert wird.
- `end` ([Name](#name)): Der Endpunkt der Entity, an dem verlängert wird.
- `target` ([Name](#name)): Die Entity, bis zu deren Schnitt verlängert wird.

**Ausgabe:** Result&lt;[Sketch](#sketch_1), [SketchError](#sketcherror)&gt;: Der neue Sketch mit der verlängerten Entity.

Verlängert die Entity an `end` bis zum Schnitt mit `target` (mit [`Curve::intersect_curve`](#curveintersect_curve)) und gibt dem neuen Ende `PointOnCurve` auf `target`. Danach wird gelöst und analysiert. `self` bleibt unverändert.

Scheitern: `Unknown`, `NoIntersection`, wenn die Entity `target` nicht schneidet, und die Fehler von Lösen und Analyse.

**Ruft auf:** [PersistentMap::get](#persistentmapget), [Sketch::entity\_curve](#sketchentity_curve), [Curve::intersect\_curve](#curveintersect_curve), [Sketch::solve](#sketchsolve), [Matrix::qr](#matrixqr), [QR::rank](#qrrank), [QR::null\_space](#qrnull_space), [QR::dependent\_rows](#qrdependent_rows)

### Sketch::merge\_points

```
def merge_points(Name keep, Name remove) -> Result<Sketch, SketchError>
```

**Eingabe:**

- `keep` ([Name](#name)): Der Punkt, der bleibt.
- `remove` ([Name](#name)): Der Punkt, der überall durch keep ersetzt und gelöscht wird.

**Ausgabe:** Result&lt;[Sketch](#sketch_1), [SketchError](#sketcherror)&gt;: Der neue Sketch mit einem geteilten Punkt statt zweien.

Ersetzt in allen Entities und Constraints `remove` durch `keep`, löscht `remove`, löst und analysiert. So entsteht ein geteilter Punkt; einen Constraint „Punkt auf Punkt“ gibt es nicht. `self` bleibt unverändert.

Scheitern: `Unknown`, `Degenerate`, wenn eine Entity dadurch entartet (z. B. beide Enden einer Linie), und die Fehler von Lösen und Analyse.

**Ruft auf:** [PersistentMap::get](#persistentmapget), [Arena::iter](#arenaiter), [Arena::get\_mut!](#arenaget_mut), [Arena::remove!](#arenaremove), [PersistentMap::remove!](#persistentmapremove), [Sketch::solve](#sketchsolve), [Matrix::qr](#matrixqr), [QR::rank](#qrrank), [QR::null\_space](#qrnull_space), [QR::dependent\_rows](#qrdependent_rows)

### Sketch::profiles

```
def profiles(Name regions[]) -> Result<SketchProfile[], SketchError>
```

**Eingabe:**

- `regions` ([Name](#name)[]): Die Namen der gewählten Regions dieses Sketches.

**Ausgabe:** Result&lt;[SketchProfile](#sketchprofile)[], [SketchError](#sketcherror)&gt;: Die Profile, nach dem kleinsten Namen ihrer Regions sortiert.

Liefert Features wie Extrude, Revolve, Sweep und Loft den Rand gewählter Regions als Loops: berechnet `regions`, fasst gewählte Regions, die eine Kante teilen (gegenläufiges Segment derselben Entity mit demselben Bereich, exakt verglichen), zu Profilen als Zusammenhangskomponenten zusammen, streicht den gemeinsamen Rand, verfolgt die übrigen Segmente zu neuen Loops (an mehrdeutigen Ecken das am stärksten nach links abbiegende), fasst aneinanderschließende Segmente derselben Entity wieder zusammen und ordnet: äußere Kontur zuerst, Löcher nach ihrer ersten Ecke, jedes Loop beginnt an der lexikographisch kleinsten Ecke.

Die Loops eines Profils schneiden sich nicht und sind richtig geschachtelt, das ist die Vorbedingung von [`World::planar_sheet!`](#worldplanar_sheet), die es selbst nicht prüft. Scheitern: `Unknown`, wenn ein Name keine Region dieses Sketches ist, `PlanarOnly` bei räumlichen Sketches, die Fehler von `regions`, und `BelowMinimumSize` mit den Entities aller Segmente, die nach [`CurveEval::length`](#curveevallength) kürzer als die Mindestgröße zur linearen Auflösung sind (nur hier geprüft, nicht in `regions`).

Kosten: O(s log s) bei s Segmenten der gewählten Regions für das Finden der Gegenstücke, O(s) für Verfolgen und Zusammenfassen, je Segment eine Länge.

**Ruft auf:** [Sketch::regions](#sketchregions), [Name::cmp](#namecmp), [CurveEval::length](#curveevallength)

### Sketch::regions

```
def regions -> Result<Region[], SketchError>
```

**Eingabe:** keine

**Ausgabe:** Result&lt;[Region](#region)[], [SketchError](#sketcherror)&gt;: Die benannten Regions des gelösten Sketches, nach [`Name::cmp`](#namecmp) sortiert.

Berechnet die geschlossenen Gebiete, die die Entities eines ebenen Sketches begrenzen, als Arrangement von Kurven: `entity_curve` jeder Entity außer Konstruktionsgeometrie und [`PointEntity`](#pointentity); Schnitte der Paare, deren um die lineare Auflösung erweiterte Boxes sich in einem [`BoxTree`](#boxtree) überlappen, mit [`Curve::intersect_curve`](#curveintersect_curve) (Splines werden an Spans geteilt und halbiert, bis ihr Tangentenkegel schmal genug ist, um Selbstschnitte zu finden); Knoten aus Endpunkten und Schnittpunkten, die innerhalb der linearen Auflösung zusammenfallen; Kanten zwischen aufeinanderfolgenden Knoten, aufliegende Stücke als eine Kante mit der Entity mit dem kleinsten Namen; Brücken nach Tarjan entfernen; Kanten an jedem Knoten nach Winkel und bei Gleichstand nach Krümmung ordnen; Zyklen so verfolgen, dass das Gebiet links liegt; Orientierung über die Fläche mit Vorzeichen (geschlossen oder mit Quadratur); negative Zyklen per Strahl mit Vorzeichen als Löcher dem kleinsten enthaltenden positiven Zyklus zuordnen.

Zu jedem positiven Zyklus mit seinen Löchern entsteht eine [`Region`](#region) mit Loops, Bounds (Entity mit Seite, nach [`Name::cmp`](#namecmp) und Seite sortiert) und Box. Der Name ist [`Name::linked`](#namelinked) auf `Name::created(sketch.name, Region, [])` mit einem Glied `Twin`, Schlüssel `Evidence::Bounded(bounds)`, bei gleichen Bounds mit Rang nach Box ab `FIRST_NUMBER` (sonst `NO_RANK`), und einer gemeinsamen [`SplitGroup`](#splitgroup) aller Regions. Alle Entscheidungen über Lage fallen mit der linearen Auflösung.

Vorbedingung: der Sketch ist gelöst. Scheitern: `PlanarOnly` bei räumlichen Sketches, `Degenerate` für eine Entity ohne gültige Curve oder eine Spline mit Spitze, `IntersectionFailed` bei einem gescheiterten Schnitt oder Kurven, die sich an einem Knoten bis zur zweiten Ordnung berühren, `Crowded` bei Ketten dicht liegender Punkte. Kosten bei n Entities und e Kanten: O(n log n) für die Kandidaten, je Kandidatenpaar ein Schnitt (geschlossen etwa 1 µs, für Splines verfolgt), O(e log e) für das Ordnen, O(e) für das Verfolgen; ein typischer Sketch mit 50 Entities deutlich unter 1 ms. Allokiert die Listen der Kurven, Schnitte, Knoten und Kanten je Aufruf; wird nach jedem Lösen aufgerufen, nicht bei `drag`.

**Ruft auf:** [Sketch::entity\_curve](#sketchentity_curve), [CurveEval::box](#curveevalbox), [Box3::expanded](#box3expanded), [BoxTree::new](#boxtreenew), [BoxTree::query](#boxtreequery), [Curve::intersect\_curve](#curveintersect_curve), [CurveEval::spans](#curveevalspans), [CurveEval::tangent\_cone](#curveevaltangent_cone), [Quadrature::integrate](#quadratureintegrate), [Box3::contains?](#box3contains), [Name::cmp](#namecmp), [Name::created](#namecreated), [Name::linked](#namelinked)

### Sketch::remove\_constraint

```
def remove_constraint(Name constraint) -> Result<Sketch, SketchError>
```

**Eingabe:**

- `constraint` ([Name](#name)): Name des Constraints, der gelöscht wird.

**Ausgabe:** Result&lt;[Sketch](#sketch_1), [SketchError](#sketcherror)&gt;: Der neue Sketch ohne den Constraint.

Löscht den Constraint aus Arena und Index, löst und analysiert. `self` bleibt unverändert.

Scheitern: `Unknown`, wenn der Name keinen Constraint dieses Sketches bezeichnet, und die Fehler des Lösens.

**Ruft auf:** [PersistentMap::get](#persistentmapget), [Arena::remove!](#arenaremove), [PersistentMap::remove!](#persistentmapremove), [Sketch::solve](#sketchsolve), [Matrix::qr](#matrixqr), [QR::rank](#qrrank), [QR::null\_space](#qrnull_space), [QR::dependent\_rows](#qrdependent_rows)

### Sketch::remove\_entity

```
def remove_entity(Name entity) -> Result<Sketch, SketchError>
```

**Eingabe:**

- `entity` ([Name](#name)): Name der Entity, die gelöscht wird.

**Ausgabe:** Result&lt;[Sketch](#sketch_1), [SketchError](#sketcherror)&gt;: Der neue Sketch ohne die Entity und ihre Constraints.

Löscht die Entity und alle Constraints, die sie verwenden, löst und analysiert. Ob Punkte gelöscht werden, die danach von nichts mehr verwendet werden, ist offen. `self` bleibt unverändert.

Scheitern: `Unknown` und die Fehler des Lösens.

**Ruft auf:** [PersistentMap::get](#persistentmapget), [Arena::iter](#arenaiter), [Arena::remove!](#arenaremove), [PersistentMap::remove!](#persistentmapremove), [Sketch::solve](#sketchsolve), [Matrix::qr](#matrixqr), [QR::rank](#qrrank), [QR::null\_space](#qrnull_space), [QR::dependent\_rows](#qrdependent_rows)

### Sketch::solve

```
def solve -> Result<Sketch, SketchError>
```

**Eingabe:** keine

**Ausgabe:** Result&lt;[Sketch](#sketch_1), [SketchError](#sketcherror)&gt;: Neuer Sketch mit den gelösten Koordinaten, Radien und Normalen, oder der Fehler des Solvers.

Löst alle Constraints und impliziten Gleichungen der Entities, ausgehend vom gespeicherten Zustand als Startwert, und gibt einen neuen Sketch zurück; `self` wird nur gelesen. Unbekannte sind die Koordinaten jedes Punkts (eben x und y, räumlich x, y, z), der Radius jedes Kreises und räumlich die Normale jedes Kreises. Jeder Constraint und jede implizite Gleichung ergibt Residuen r(x) = 0; die Zeilen der Jacobi-Matrix entstehen in zwei Stufen über die Kettenregel: Stufe 1 liefert je Art von Entity C(t) bis C‴(t) mit den Ableitungen nach den eigenen Unbekannten und nach t (bei [`ControlPointSplineEntity`](#controlpointsplineentity) über [`KnotVector::basis`](#knotvectorbasis)), Stufe 2 je Constraint das Residuum und seine Ableitungen nach diesen Werten.

Gelöst wird mit [`GaussNewton::solve`](#gaussnewtonsolve) (gedämpftes Gauß-Newton mit minimaler Norm, Gewichte 1, Cholesky dicht oder dünn besetzt) über einen Callback, der Residuen und Jacobi-Matrix liefert. Ziel ist die Sketch-Zielgenauigkeit, akzeptiert wird bis zur Sketch-Auflösung. Von mehreren Lösungen kommt die heraus, die den Startwerten am nächsten liegt, und weil die Startwerte gespeichert sind und der Solver deterministisch ist, ergibt ein erneutes Lösen bitgleich dasselbe.

Scheitern: `NotConverged` mit dem Constraint mit dem größten Residuum, wenn der Solver nach der Höchstzahl der Schritte oder ohne weitere Verbesserung über der Sketch-Auflösung endet. Unterbestimmt ist kein Fehler.

**Ruft auf:** [GaussNewton::solve](#gaussnewtonsolve), [KnotVector::basis](#knotvectorbasis)

### Sketch::split

```
def split(Name entity, Name at) -> Result<(Sketch, Name[]), SketchError>
```

**Eingabe:**

- `entity` ([Name](#name)): Die Entity, die geteilt wird.
- `at` ([Name](#name)): Der Punkt, an dem geteilt wird; er muss auf der Entity liegen.

**Ausgabe:** Result&lt;([Sketch](#sketch_1), [Name](#name)[]), [SketchError](#sketcherror)&gt;: Der neue Sketch und die Namen der beiden Stücke.

Teilt die Entity am Punkt `at` in zwei Stücke. Die Stücke heißen nach dem Original mit einem Glied `Piece` (Feature ist der Sketch, Schlüssel `Stored` mit einer neuen Nummer aus dem Zähler für Stücke), das Original ist danach gelöscht. Danach wird gelöst und analysiert. Wie die Constraints des Originals auf die Stücke übergehen, ist offen. `self` bleibt unverändert.

Scheitern: `Unknown`, `NotOnEntity`, wenn `at` nicht auf der Entity liegt, `WrongEntityKind`, und die Fehler von Lösen und Analyse.

**Ruft auf:** [PersistentMap::get](#persistentmapget), [NameCounters::next!](#namecountersnext), [Name::linked](#namelinked), [Arena::insert!](#arenainsert), [Arena::remove!](#arenaremove), [PersistentMap::set!](#persistentmapset), [PersistentMap::remove!](#persistentmapremove), [Sketch::solve](#sketchsolve), [Matrix::qr](#matrixqr), [QR::rank](#qrrank), [QR::null\_space](#qrnull_space), [QR::dependent\_rows](#qrdependent_rows)

### Sketch::trim

```
def trim(Name entity, Vec3 pick) -> Result<Sketch, SketchError>
```

**Eingabe:**

- `entity` ([Name](#name)): Die Entity, die getrimmt wird.
- `pick` ([Vec3](#vec3)): Die Stelle, an der der Anwender geklickt hat; das Stück, das ihr am nächsten liegt, fällt weg.

**Ausgabe:** Result&lt;[Sketch](#sketch_1), [SketchError](#sketcherror)&gt;: Der neue Sketch mit den verbleibenden Stücken.

Teilt die Entity an allen Schnittpunkten mit anderen Entities (mit [`Curve::intersect_curve`](#curveintersect_curve)), löscht das Stück, das `pick` am nächsten liegt, gibt den neuen Enden `PointOnCurve` auf die schneidende Entity und benennt die Stücke wie bei `split`. Danach wird gelöst und analysiert. Wie Constraints übertragen werden, ist offen (Ansätze A bis E). `self` bleibt unverändert.

Scheitern: `Unknown`, `NoIntersection`, wenn es keinen Schnittpunkt mit einer anderen Entity gibt, und die Fehler von Lösen und Analyse.

**Ruft auf:** [PersistentMap::get](#persistentmapget), [Sketch::entity\_curve](#sketchentity_curve), [Curve::intersect\_curve](#curveintersect_curve), [NameCounters::next!](#namecountersnext), [Name::linked](#namelinked), [Arena::insert!](#arenainsert), [Arena::remove!](#arenaremove), [PersistentMap::set!](#persistentmapset), [PersistentMap::remove!](#persistentmapremove), [Sketch::solve](#sketchsolve), [Matrix::qr](#matrixqr), [QR::rank](#qrrank), [QR::null\_space](#qrnull_space), [QR::dependent\_rows](#qrdependent_rows)

## SketchAnalysis

*class* `SketchAnalysis` · Modul `Sketch` · Quelle: sketch.md

Ergebnis der Analyse der Jacobi-Matrix an der Lösung (QR mit Spaltenpivotisierung): Freiheitsgrade aus dem Rang und die voll bestimmten Objekte aus dem Nullraum, z. B. für die Farbe in der UI. Hergestellt nach jeder strukturellen Änderung (Entity oder Constraint hinzu oder weg, `split`, `trim`, `extend`, `merge_points`), nicht nach `drag`, weil Rang und Nullraum nur von der Struktur abhängen und die dichte QR O(m·n²) kostet. Invariante: gehört zur Struktur des Sketches, in dem sie steht. Liegt im Modul Sketch.

**Größe:** 32 B + 8 B je bestimmtem Objekt (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `degrees_of_freedom` | usize | 8 B | Anzahl der Unbekannten minus Rang der Jacobi-Matrix. |
| `determined` | [Name](#name)[] | 24 B + 8 B pro Element (Heap); höchstens so viele wie Punkte und Entities | Punkte und Entities, deren Unbekannte alle bestimmt sind. |

## SketchConstraint

*class* `SketchConstraint` · Modul `Sketch` · Quelle: sketch.md

Ein Constraint des Sketches mit seinem Namen, wie er in der Arena `Sketch.constraints` liegt. Invarianten: Die Punkte und Entities, auf die er verweist, leben und haben die passende Art; räumlich gültige Constraints kommen nur in räumlichen Sketches vor. Hergestellt von [`Sketch::add_constraint`](#sketchadd_constraint), das sonst `WrongEntityKind` bzw. `SpatialOnly` meldet. Liegt im Modul Sketch.

**Größe:** 40 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name nach außen, z. B. Sketch 1 / Constraint 12, beim Anlegen vergeben. |
| `constraint` | [Constraint](#constraint)&lt;[SketchPointId](#sketchpointid), [EntityId](#entityid)&gt; | 32 B | Die Bedingung mit internen IDs. |

## SketchError

*enum* `SketchError` · Modul `Sketch` · Quelle: sketch.md

Die Arten des Scheiterns aller Methoden unter Bearbeiten und von [`Sketch::regions`](#sketchregions) und [`Sketch::profiles`](#sketchprofiles). Alle Varianten tragen Namen, nie IDs, damit die UI die betroffenen Objekte markieren kann; über das Sketch-Feature und Features mit Profilen kommen sie als `FeatureError.Sketch` an. Unterbestimmt ist kein Fehler. Liegt im Modul Sketch.

**Größe:** 32 B (größte Varianten 24 B + Tag 8 B) + Heap der Namenslisten

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Overconstrained` | [Name](#name) conflicting[] | 24 B + 8 B pro Name (Heap) | Redundante Constraints, deren Residuum nicht verschwindet, widersprechen den anderen. |
| `NotConverged` | [Name](#name)? worst | 8 B | Der Solver hat keine Lösung gefunden; `worst` ist der Constraint mit dem größten Residuum am Ende. |
| `Unknown` | [Name](#name) name | 8 B | Der Name bezeichnet kein Objekt dieses Sketches. |
| `WrongEntityKind` | [Name](#name) entity | 8 B | Die Entity hat nicht die Art, die der Constraint bzw. die Operation braucht. |
| `Degenerate` | [Name](#name) entity | 8 B | Die Entity ist entartet oder ergibt in der gelösten Lage keine gültige Curve. |
| `NotOnEntity` | [Name](#name) point, [Name](#name) entity | 16 B | `split`: Der Punkt liegt nicht auf der Entity. |
| `NoIntersection` | [Name](#name) entity | 8 B | `trim` bzw. `extend`: Es gibt keinen Schnittpunkt. |
| `PlanarOnly` | – | 0 B | `regions` bzw. `profiles` auf einem räumlichen Sketch. |
| `IntersectionFailed` | [Name](#name) a, [Name](#name) b | 16 B | `regions`: Der Schnitt zweier Entities konvergiert nicht, oder sie berühren sich an einem Knoten bis zur zweiten Ordnung, ohne als aufliegend erkannt zu sein. |
| `Crowded` | [Name](#name) entities[] | 24 B + 8 B pro Name (Heap) | `regions`: End- und Schnittpunkte liegen so dicht, dass sie weder ein Punkt noch getrennt sind. |
| `BelowMinimumSize` | [Name](#name) entities[] | 24 B + 8 B pro Name (Heap) | `profiles`: Ein Stück des Rands ist kürzer als die Mindestgröße. |
| `SpatialOnly` | [Name](#name) constraint | 8 B | Ein Constraint, der nur räumlich gilt, in einem ebenen Sketch. |
| `InvalidSpline` | [NurbsError](#nurbserror) error | 24 B (wie [`NurbsError`](#nurbserror)) | `add_entity`: Grad, Knoten oder Gewichte einer Spline verletzen die Invarianten der NURBS. |

## SketchHistory

*class* `SketchHistory` · Modul `Sketch` · Quelle: sketch.md

Undo und Redo beim Bearbeiten eines Sketches als Liste von Snapshots, jeder Zwischenstand als ganzer Sketch; das Kopieren kostet wenig, weil Sketches klein sind und ihre Arenas Knoten teilen. Liegt im Sketch-Modul, damit sie auch im Frontend läuft; der Kernel bekommt nur den aktuellen Sketch. Invariante: `current` ist ein gültiger Index in `states`; hergestellt von `push!`, `undo!`, `redo!` und `compact!`. Ergebnisse von `drag` kommen nicht hinein, erst der letzte Sketch beim Loslassen.

**Größe:** 32 B + 304 B je Sketch (Heap), Arenas der Sketches teilen ihre Knoten; Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `states` | [Sketch](#sketch_1)[] | 24 B + 304 B pro Element (Heap); Länge unbegrenzt | Alle Zwischenstände in der Reihenfolge des Bearbeitens. |
| `current` | usize | 8 B | Index des aktuellen Sketches in `states`. |

**Methoden:** [compact!](#sketchhistorycompact) · [current](#sketchhistorycurrent) · [push!](#sketchhistorypush) · [redo!](#sketchhistoryredo) · [undo!](#sketchhistoryundo)

### SketchHistory::compact!

```
def compact!
```

**Eingabe:** keine

**Ausgabe:** nichts: Keine Rückgabe.

Behält nur den aktuellen Sketch und verwirft alle anderen Zwischenstände, z. B. beim Verlassen des Sketches. Braucht exklusiven Zugriff auf `self`.

**Ruft auf:** nichts, was die Architektur nennt

### SketchHistory::current

```
def current -> &Sketch
```

**Eingabe:** keine

**Ausgabe:** &[Sketch](#sketch_1): Reference auf den aktuellen Sketch in `states`.

Gibt den aktuellen Sketch zurück, also `states` am Index `current`. Liest `self`; die Reference gilt, solange die History nicht verändert wird.

**Ruft auf:** nichts, was die Architektur nennt

### SketchHistory::push!

```
def push!(move Sketch sketch)
```

**Eingabe:**

- `sketch` (move [Sketch](#sketch_1)): Der neue Zwischenstand, der in die History übergeht.

**Ausgabe:** nichts: Keine Rückgabe.

Verwirft alle Sketches nach `current`, hängt `sketch` an und macht ihn zum aktuellen. Braucht exklusiven Zugriff auf `self` und verbraucht `sketch`. Beim Ziehen eines Punkts wird erst beim Loslassen der letzte Sketch eingetragen.

**Ruft auf:** nichts, was die Architektur nennt

### SketchHistory::redo!

```
def redo! -> &Sketch?
```

**Eingabe:** keine

**Ausgabe:** &[Sketch](#sketch_1)?: Der nächste Sketch, leer, wenn es keinen gibt.

Geht einen Schritt vor, indem `current` erhöht wird, und gibt den neuen aktuellen Sketch zurück. Leer, wenn `current` schon der letzte ist. Braucht exklusiven Zugriff auf `self`.

**Ruft auf:** nichts, was die Architektur nennt

### SketchHistory::undo!

```
def undo! -> &Sketch?
```

**Eingabe:** keine

**Ausgabe:** &[Sketch](#sketch_1)?: Der vorige Sketch, leer, wenn es keinen gibt.

Geht einen Schritt zurück, indem `current` verringert wird, und gibt den neuen aktuellen Sketch zurück. Leer, wenn `current` schon der erste ist. Braucht exklusiven Zugriff auf `self`.

**Ruft auf:** nichts, was die Architektur nennt

## SketchLoop

*class* `SketchLoop` · Modul `Sketch` · Quelle: sketch.md

Ein geschlossener Rand aus Stücken von Entities mit ihren Ecken, in Durchlaufrichtung, die Fläche liegt links. Invarianten: `corners[i]` ist der Punkt am Anfang von `segments[i]`, bitgleich mit dem Knoten des Graphen; `corners` ist leer genau bei einem Loop aus einem Segment auf einer geschlossenen Curve. Hergestellt von [`Sketch::regions`](#sketchregions) und [`Sketch::profiles`](#sketchprofiles). Liegt im Modul Sketch.

**Größe:** 48 B + 160 B je Segment + 24 B je Ecke (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `segments` | [SketchSegment](#sketchsegment)[] | 24 B + 160 B pro Element (Heap); Länge unbegrenzt | Die Stücke des Rands in Durchlaufrichtung. |
| `corners` | [Vec3](#vec3)[] | 24 B + 24 B pro Element (Heap); so viele wie Segmente oder leer | Die Ecken am Anfang jedes Segments. |

## SketchObject

*enum* `SketchObject` · Modul `Sketch` · Quelle: sketch.md

Was ein Name im Sketch bezeichnet: Wert des Index `Sketch.index`, der die Namen der Schnittstelle in interne IDs übersetzt. Regions kommen nicht vor, weil sie nicht gespeichert, sondern berechnet werden. Die Methoden unter Bearbeiten halten den Index mit den Arenas gleich. Liegt im Modul Sketch.

**Größe:** 8 B (größte Variante 4 B + Tag, auf 4 B gepolstert)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Point` | [SketchPointId](#sketchpointid) | 4 B | Der Name bezeichnet einen Punkt. |
| `Entity` | [EntityId](#entityid) | 4 B | Der Name bezeichnet eine Entity. |
| `Constraint` | [ConstraintId](#constraintid) | 4 B | Der Name bezeichnet einen Constraint. |

## SketchPoint

*class* `SketchPoint` · Modul `Sketch` · Quelle: sketch.md

Ein Punkt des Sketches als eigenes Objekt, auf das Entities und Constraints verweisen, sodass sich Entities an einer Ecke einen Punkt teilen und Profile garantiert geschlossen sind. Invariante: Bei ebenen Sketches ist z von `position` immer genau 0, weil der Solver z dort nicht als Unbekannte führt. Hergestellt von den Methoden unter Bearbeiten. Liegt im Modul Sketch.

**Größe:** 32 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `name` | [Name](#name) | 8 B | Name nach außen, z. B. Sketch 1 / Point 7, beim Anlegen vergeben. |
| `position` | [Vec3](#vec3) | 24 B | Gelöste Koordinaten im Koordinatensystem des Sketches, zugleich Startwert für das nächste Lösen. |

## SketchPointId

*value class* `SketchPointId` · Modul `Sketch` · Quelle: sketch.md

Interne ID eines [`SketchPoint`](#sketchpoint) in der Arena `Sketch.points`. Entities und Constraints verweisen über sie auf Punkte, statt Koordinaten zu speichern, sodass zwei Entities an einer Ecke denselben Punkt teilen. Nach außen bezeichnet der Sketch Punkte nur mit ihrem [`Name`](#name); der Index `Sketch.index` übersetzt. Die Invariante, dass die ID einen belegten Platz bezeichnet, stellt die [`Arena`](#arena_1) beim Einfügen her. Liegt im Modul Sketch.

**Größe:** 4 B; `SketchPointId?` ebenfalls 4 B

**Implementiert:** [Id](#id)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `index` | u32 | 4 B | Platz des Punkts in der Arena `Sketch.points`. |

## SketchProfile

*class* `SketchProfile` · Modul `Sketch` · Quelle: sketch.md

Ein Profil für Features wie Extrude: der Rand einer Zusammenhangskomponente gewählter, benachbarter Regions, ohne ihren gemeinsamen Rand. Invarianten: genau eine äußere Kontur, zuerst; die Loops schneiden sich nicht und sind richtig geschachtelt, weil sie Ränder von Gebieten des Arrangements sind (Vorbedingung von [`World::planar_sheet!`](#worldplanar_sheet)). Hergestellt von [`Sketch::profiles`](#sketchprofiles). Das Feature bringt es mit dem Koordinatensystem des Sketches in den Raum und baut daraus [`ProfileLoop`](#profileloop)s. Liegt im Modul Sketch.

**Größe:** 48 B + Heap: 48 B je Loop (mit Segmenten und Ecken), 8 B je Region

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `loops` | [SketchLoop](#sketchloop)[] | 24 B + 48 B pro Element (Heap); Länge unbegrenzt | Zuerst die äußere Kontur gegen den Uhrzeigersinn, dann die Löcher im Uhrzeigersinn. |
| `regions` | [Name](#name)[] | 24 B + 8 B pro Element (Heap); Länge unbegrenzt | Die Regions des Profils nach [`Name::cmp`](#namecmp), als Quellen für die Namen der Deckel. |

## SketchSegment

*class* `SketchSegment` · Modul `Sketch` · Quelle: sketch.md

Ein Stück einer Entity im Rand einer Region oder eines Profils: Curve mit Bereich und Durchlaufrichtung und dem Namen der Entity, der später der Name der Edge wird. Es spiegelt absichtlich [`ProfileSegment`](#profilesegment) der Operationen: Das eine liegt im Sketch und kennt keine Topologie, das andere kennt keinen Sketch. Invariante: t0 < t1. Hergestellt von [`Sketch::regions`](#sketchregions) und [`Sketch::profiles`](#sketchprofiles). Liegt im Modul Sketch.

**Größe:** 160 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve_1) | 128 B | Die Curve der Entity in Koordinaten des Sketches (z = 0). |
| `t0` | f64 | 8 B | Anfang des Bereichs der Curve. |
| `t1` | f64 | 8 B | Ende des Bereichs der Curve. |
| `reversed` | bool | 1 B (auf 8 B gepolstert) | Der Loop durchläuft die Curve von t1 nach t0. |
| `entity` | [Name](#name) | 8 B | Name der Entity, aus der das Stück stammt; wird der Name der Edge. |

## Trim

*class* `Trim` · Modul `Sketch` · Quelle: sketch.md

Optionale Trim-Daten einer Kurven-Entity aus Ansatz D der offenen Frage zu Trim, Split und Extend: geordnete Schnittpunkte auf der Kurve und pro Abschnitt, ob er echt oder herausgetrimmt ist, während die Entity selbst ganz bleibt. Noch nicht entschieden und an keiner Entity eingehängt. Invariante wäre: `kept` hat einen Eintrag mehr als `cuts`, und die Reihenfolge der Schnittpunkte bleibt beim Lösen erhalten. Liegt im Modul Sketch.

**Größe:** 48 B + 4 B je Schnittpunkt + 1 B je Abschnitt (Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `cuts` | [SketchPointId](#sketchpointid)[] | 24 B + 4 B pro Element (Heap); Länge unbegrenzt | Schnittpunkte, geordnet entlang der Kurve. |
| `kept` | bool[] | 24 B + 1 B pro Element (Heap); einer mehr als Schnittpunkte | Pro Abschnitt, ob er echt oder herausgetrimmt ist. |

## ValueConstraint

*enum* `ValueConstraint<P, E>` · Modul `Sketch` · Quelle: sketch.md

Bemaßungen mit Wert. Längen in mm, Winkel in rad; der Wert ist eine fertige Zahl, Ausdrücke mit Variablen des Bauteils wertet das Feature vorher aus. `ArcAngle` ist eine eigene Bemaßung, weil ein Bogen über 180° gehen kann, der Winkel zwischen zwei Linien nicht. Liegt im Modul Sketch.

**Größe:** 24 B (IDs: größte Variante 16 B + Tag 8 B) bzw. 32 B (Name: 24 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `PointPointDistance` | P a, P b, f64 value | 16 B (IDs) bzw. 24 B (Name) | Abstand zweier Punkte. |
| `PointLineDistance` | P point, E line, f64 value | 16 B (IDs) bzw. 24 B (Name) | Abstand eines Punkts von einer Linie. |
| `LineLineDistance` | E line_a, E line_b, f64 value | 16 B (IDs) bzw. 24 B (Name) | Abstand zweier paralleler Linien. |
| `HorizontalDistance` | P a, P b, f64 value | 16 B (IDs) bzw. 24 B (Name) | Abstand zweier Punkte in x. |
| `VerticalDistance` | P a, P b, f64 value | 16 B (IDs) bzw. 24 B (Name) | Abstand zweier Punkte in y. |
| `ZDistance` | P a, P b, f64 value | 16 B (IDs) bzw. 24 B (Name) | Abstand zweier Punkte in z, nur räumlich. |
| `Angle` | E line_a, E line_b, f64 value | 16 B (IDs) bzw. 24 B (Name) | Winkel zwischen zwei Linien. |
| `Radius` | E circle, f64 value | 16 B | Radius eines Kreises oder Bogens. |
| `Diameter` | E circle, f64 value | 16 B | Durchmesser eines Kreises oder Bogens. |
| `ArcAngle` | E arc, f64 value | 16 B | Öffnungswinkel eines Bogens, 0 bis 2π. |

# Geometrische Algorithmen

Schnitte, Projektionen und Abstände unbeschnittener Curves und Surfaces, Erzeugen von Geometrie mit Toleranz.

[BranchEnds](#branchends) · [BranchLoop](#branchloop) · [BranchUse](#branchuse) · [CoincidentRegion](#coincidentregion) · [Contact](#contact) · [CornerError](#cornererror) · [CornerPatch](#cornerpatch) · [CornerSide](#cornerside) · [Curve](#curve) · [CurveIntersection](#curveintersection) · [CurveOverlap](#curveoverlap) · [CurvePoint](#curvepoint) · [CurveSurfaceIntersection](#curvesurfaceintersection) · [CurveSurfacePoint](#curvesurfacepoint) · [CurveSurfaceSection](#curvesurfacesection) · [DistanceCheck](#distancecheck) · [Extruded](#extruded) · [Hints](#hints) · [IntersectionBranch](#intersectionbranch) · [IntersectionError](#intersectionerror) · [IntersectionPoint](#intersectionpoint) · [LoopPiece](#looppiece) · [Orientation](#orientation) · [PCurve](#pcurve) · [PointKind](#pointkind) · [SearchRegion](#searchregion) · [Surface](#surface) · [SurfaceIntersection](#surfaceintersection)

## BranchEnds

*enum* `BranchEnds` · Quelle: geometrische-algorithmen.md

Enden eines Asts. Ob ein Ast geschlossen ist, entscheidet das Verfolgen, nicht der Abstand seiner Enden.

**Größe:** 24 B (größte Variante 16 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Closed` | – | 0 B | Geschlossener Ast ohne Enden. |
| `Open` | usize start, usize end | 16 B | Indizes von Anfangs- und Endpunkt in `SurfaceIntersection.points`. |

## BranchLoop

*class* `BranchLoop` · Quelle: geometrische-algorithmen.md

Eine geschlossene Folge von Ästen, die ein aufliegendes Gebiet berandet.

**Größe:** 24 B + 16 B pro Element (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `uses` | [BranchUse](#branchuse)[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Die Äste in Durchlaufreihenfolge mit ihrer Richtung. |

## BranchUse

*class* `BranchUse` · Quelle: geometrische-algorithmen.md

Verwendung eines Asts in einem [`BranchLoop`](#branchloop).

**Größe:** 16 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `branch` | usize | 8 B | Index in `SurfaceIntersection.branches`. |
| `reversed` | bool | 1 B (gepolstert auf 8 B) | Ob der Ring den Ast gegen seine Richtung durchläuft. |

## CoincidentRegion

*class* `CoincidentRegion` · Quelle: geometrische-algorithmen.md

Gebiet, in dem zwei Surfaces aufeinanderliegen. Keine Abbildung zwischen den Parameterräumen: Jeder Ast des Rands hat PCurves auf beiden Surfaces, und was innerhalb liegt, entscheidet der Aufrufer in seinem Parameterraum. Entsteht nur, wo der Rand bekannt ist (Äste aus `known` oder exakt erkennbar); hergestellt von [`Surface::intersect`](#surfaceintersect).

**Größe:** 32 B + 24 B pro Ring (Heap) + 16 B pro Verwendung eines Asts; Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `boundary` | [BranchLoop](#branchloop)[] | 24 B + 24 B pro Element (Heap); Länge unbegrenzt | Geschlossene Folgen von Ästen, die das Gebiet beranden; leer, wenn die Surfaces im ganzen Suchbereich aufeinanderliegen. |
| `orientation` | [Orientation](#orientation) | 1 B (gepolstert auf 8 B) | Ob die Normalen beider Surfaces im Gebiet gleich- oder gegenläufig sind. |

## Contact

*enum* `Contact` · Quelle: geometrische-algorithmen.md

Ob sich zwei Objekte schneiden bzw. durchstoßen oder nur berühren; gemeinsam für Surface × Surface, Curve × Surface und Curve × Curve.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Transversal` | – | 0 B | Die Objekte schneiden sich bzw. die Curve durchstößt die Surface. |
| `Tangential` | – | 0 B | Die Objekte berühren sich nur. |

## CornerError

*enum* `CornerError` · Quelle: geometrische-algorithmen.md

Scheitern von [`CornerPatch::new`](#cornerpatchnew).

**Größe:** 32 B (größte Variante 24 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Tilted` | [Vec3](#vec3) at | 24 B | Eine Normale der Definition oder eines Nachbarn am Rand ist bei `at` um mehr als `CORNER_MAX_TILT` gegen die Ebene der Ecke geneigt; die Ecke ist kein Höhenfeld über ihr. |
| `RingNotSimple` | – | 0 B | Der in die Ebene projizierte Ring schneidet sich selbst. |
| `NotConverged` | – | 0 B | Der Fit erreicht die Genauigkeit nicht innerhalb von `FIT_MAX_SPANS`. |

## CornerPatch

*class* `CornerPatch` · Quelle: geometrische-algorithmen.md

Eckfläche eines Blends: füllt den Ring aus höchstens 2k Seiten an einer Ecke mit einer kubischen NurbsSurface, die an jeder Seite G1 an ihren Nachbarn anschließt. Exakte Definition ist das Patch von Kato über einem regelmäßigen n-Eck, gespeichert als Höhenfeld über der Ebene der Ecke. Invarianten, hergestellt von `new`: Die Fläche ist regulär und eindeutig über der Ebene (Normale mit positiver Komponente entlang n), jede PCurve hat den Parameter ihrer Seite, die Normale zeigt aus dem Material heraus (`Outward`), `deviation` ist die größte gemessene Abweichung des Rands.

**Größe:** 208 B + Heap der NurbsSurface (bei m Spans je Richtung etwa (m + 3)² Kontrollpunkte zu 24 B) + 72 B pro PCurve

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `surface` | [NurbsSurface](#nurbssurface) | 176 B + Heap wie [`NurbsSurface`](#nurbssurface) | Die kubische Fläche, ein Höhenfeld über der Ebene der Ecke. |
| `pcurves` | [PCurve](#pcurve_1)[] | 24 B + 72 B pro Element (Heap); eine je Seite, höchstens 2k | Je Seite die Kurve auf surface, im Parameter der Kurve. |
| `deviation` | f64 | 8 B | Größte gemessene Abweichung des Rands von surface, für die Toleranz der Edges. |

**Methoden:** [new](#cornerpatchnew)

### CornerPatch::new

```
def new(CornerSide sides[]) -> Result<CornerPatch, CornerError>
```

**Eingabe:**

- `sides` ([CornerSide](#cornerside)[]): Die Seiten des Rings in Durchlaufreihenfolge

**Ausgabe:** Result&lt;[CornerPatch](#cornerpatch), [CornerError](#cornererror)&gt;: Die Eckfläche oder das benannte Scheitern

Baut die Eckfläche in acht Schritten: Bänder R_i(s, d) je Seite aus Kurve und Richtung in die Ecke in der Tangentialebene des Nachbarn; exakte Definition als Patch von Kato mit den Mischfunktionen B_i; Ebene der Ecke aus der normierten Summe der Normalen an den Anfängen der Seiten ([`Frame::new`](#framenew)); Höhenfeld h(u, v) als kubischer Spline über dem Rechteck der projizierten Seiten mit Kontrollpunkten an den Greville-Abszissen, Daten aus einem Dreiecksgitter im Inneren und je Seite Lage und Steigung (G1, mit der Diagonale L gewichtet); Lösen mit [`LeastSquares`](#leastsquares), Kontrollpunkte ohne Daten mit verschwindenden zweiten Differenzen; Prüfen und Verfeinern wie beim Fit ab `CORNER_START_SPANS` Spans; Kappe prüfen (Neigung und einfacher Ring, vor dem Fit und am letzten Gitter); PCurves als Projektion in die Ebene, exakt für Line und NurbsCurve, sonst gefittet.

Vorbedingungen: mindestens drei Seiten; jede endet höchstens die Toleranz ihrer Ecke vom Anfang der nächsten entfernt; die Ecke liegt links des Rings, von der Seite der Normalen der Nachbarn aus gesehen; an jedem Stoß haben die Nachbarn dieselbe Tangentialebene. Scheitern: `Tilted`, wenn eine Normale um mehr als `CORNER_MAX_TILT` gegen die Ebene geneigt ist; `RingNotSimple`, wenn sich der projizierte Ring selbst schneidet; `NotConverged`, wenn der Fit `FIT_ACCURACY` nicht innerhalb von `FIT_MAX_SPANS` erreicht.

Kosten: bei n Seiten und m Spans je Richtung etwa (`FIT_SAMPLES_PER_SPAN` · m)² Gitterpunkte zu je n Bändern und O(n²) für die Mischfunktionen, dazu ein Problem kleinster Quadrate mit (m + 3)² Unbekannten; bei m = 8 und n = 6 etwa 4.000 Punkte, 24.000 Bänder und 121 Unbekannte, einige ms, einmal je Ecke. Allokationen: Gitter und System, einmal je Fit.

**Ruft auf:** [CurveEval::derivatives](#curveevalderivatives), [PCurveEval::eval](#pcurveevaleval), [SurfaceEval::normal](#surfaceevalnormal), [Frame::new](#framenew), [CurveEval::box](#curveevalbox), [LeastSquares::solve](#leastsquaressolve), [Curve::intersect\_curve](#curveintersect_curve), [KnotVector::new](#knotvectornew), [NurbsSurface::new](#nurbssurfacenew), [NurbsCurve2::new](#nurbscurve2new)

## CornerSide

*class* `CornerSide` · Quelle: geometrische-algorithmen.md

Eine Seite des Rings an einer Ecke, an der Blends mit Setback enden: eine Querkurve eines Blends oder eine Verbindungskurve auf einem Face, mit der Fläche jenseits der Seite, an die G1 angeschlossen wird. Eingabe von [`CornerPatch::new`](#cornerpatchnew); die Invarianten (benachbarte Seiten stoßen innerhalb der Toleranz ihrer Ecke zusammen und ihre Nachbarn haben dort dieselbe Tangentialebene) stellt der Blend her.

**Größe:** 360 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve_1) | 128 B | Die Querkurve bzw. Verbindungskurve. |
| `t0` | f64 | 8 B | Anfang ihres Bereichs im Ring. |
| `t1` | f64 | 8 B | Ende ihres Bereichs im Ring. |
| `reversed` | bool | 1 B (gepolstert auf 8 B) | Der Ring durchläuft die Kurve von t1 nach t0. |
| `neighbor` | [Surface](#surface_1) | 128 B | Die Fläche jenseits der Seite: der Blend bzw. das Face, an das G1 angeschlossen wird. |
| `facing` | [Facing](#facing) | 1 B (gepolstert auf 8 B) | Wie die Normale von neighbor zum Material liegt; in die Konstruktion geht die Normale aus dem Material heraus ein. |
| `on_neighbor` | [PCurve](#pcurve_1) | 72 B | curve auf neighbor im Parameter von curve: bei einer Querkurve die Parameterlinie, bei einer Verbindungskurve die PCurve ihrer Kurve auf Fläche. |

## Curve

*extension* `Curve` · Quelle: geometrische-algorithmen.md

Extension von [Curve](#curve_1) in der Schicht Geometrische Algorithmen.

Extension der geometrischen Algorithmen am Enum [`Curve`](#curve_1) der Geometrie: Schnitt mit einer Surface und mit einer anderen Curve, Projektion, größter Abstand und das Erzeugen von Geometrie, das eine Entscheidung mit Toleranz braucht (Extrusion, Revolution, PCurve auf einer Plane). Wie bei [`Surface`](#surface_1) unterscheidet jede Methode die Typen mit einem `match` ohne Platzhalter.

**Methoden:** [extrude](#curveextrude) · [intersect\_curve](#curveintersect_curve) · [intersect\_surface](#curveintersect_surface) · [max\_distance](#curvemax_distance) · [max\_distance\_to\_curve](#curvemax_distance_to_curve) · [on\_plane](#curveon_plane) · [project](#curveproject) · [revolve](#curverevolve)

### Curve::extrude

```
def extrude(Vec3 vector, f64 tol) -> Extruded
```

**Eingabe:**

- `vector` ([Vec3](#vec3)): Richtung und Länge der Extrusion
- `tol` (f64): Toleranz, mit der eine analytische Form erkannt wird

**Ausgabe:** [Extruded](#extruded): Die überstrichene Surface mit den exakten PCurves ihrer Ränder

Surface, die die Curve entlang `vector` überstreicht, mit den PCurves der Curve selbst und der verschobenen Curve. Plane oder Cylinder, wenn die Form innerhalb von `tol` eine ist (Richtungen gelten als gleich, wenn sie über die Ausdehnung der Form höchstens `tol` abweichen), sonst [`ExtrusionSurface`](#extrusionsurface).

Liegt hier und nicht in der Geometrie, weil die Entscheidung eine Toleranz braucht. Wer die Surface baut, kennt ihre Parametrisierung und damit die PCurves exakt; späteres Projizieren wäre langsamer und nur genähert.

**Ruft auf:** [ExtrusionSurface::new](#extrusionsurfacenew)

### Curve::intersect\_curve

```
def intersect_curve(Curve other, f64 t0, f64 t1, f64 s0, f64 s1, f64 tol) -> Result<CurveIntersection, IntersectionError>
```

**Eingabe:**

- `other` ([Curve](#curve_1)): Die zweite Curve
- `t0` (f64): Anfang des Bereichs von self
- `t1` (f64): Ende des Bereichs von self
- `s0` (f64): Anfang des Bereichs von other
- `s1` (f64): Ende des Bereichs von other
- `tol` (f64): Toleranz für kreuzend, berührend und aufliegend

**Ausgabe:** Result&lt;[CurveIntersection](#curveintersection), [IntersectionError](#intersectionerror)&gt;: Kreuzungs- und Berührpunkte nach t aufsteigend und aufliegende Abschnitte

Schneidet self über [t0, t1] mit other über [s0, s1], nach demselben Muster wie `intersect_surface`: exakte Fälle zuerst (zwei Lines, zwei Circles, Line × Circle; aufliegend, wenn die Daten übereinstimmen), allgemein die Minima des Abstands mit Startwerten aus `DISTANCE_SAMPLES` Punkten pro Span von self, aufliegende Abschnitte bestätigt mit `max_distance_to_curve`. Abstände werden im Raum gemessen.

Scheitern: `NotConverged` oder `Coincident`.

**Ruft auf:** [CurveEval::spans](#curveevalspans), [Newton::solve](#newtonsolve), [Curve::max\_distance\_to\_curve](#curvemax_distance_to_curve)

### Curve::intersect\_surface

```
def intersect_surface(Surface surface, f64 t0, f64 t1, Box2 uv, f64 tol) -> Result<CurveSurfaceIntersection, IntersectionError>
```

**Eingabe:**

- `surface` ([Surface](#surface_1)): Die unbeschnittene Surface
- `t0` (f64): Anfang des Bereichs der Curve
- `t1` (f64): Ende des Bereichs der Curve
- `uv` ([Box2](#box2)): Parameterbereich der Surface
- `tol` (f64): Toleranz für durchstoßend, berührend und aufliegend

**Ausgabe:** Result&lt;[CurveSurfaceIntersection](#curvesurfaceintersection), [IntersectionError](#intersectionerror)&gt;: Punkte nach t aufsteigend und aufliegende Abschnitte nach t0 aufsteigend

Schneidet die Curve über [t0, t1] mit der Surface über `uv`, jedes Paar von Typen einmal. Erst die exakten Fälle ohne Abtasten: Paare mit geschlossener Form (Line × Plane, Circle × Plane, Line × Cylinder usw.) und aufliegende Fälle, die sich an den Daten erkennen lassen (Line oder Circle in einer Plane, Circle als Parameterlinie, Kurve auf Fläche auf demselben geteilten Objekt); deren PCurve ist exakt, `deviation` die lineare Auflösung.

Allgemein die Nullstellen des Abstands mit Vorzeichen in Richtung der Normale, mit Startwerten aus `DISTANCE_SAMPLES` Punkten pro Span und Newton: Ein Vorzeichenwechsel ist ein Durchstoßpunkt (`Transversal`), ein Minimum des Betrags unter `tol` ohne Wechsel eine Berührung (`Tangential`). Bleibt der Betrag zwischen zwei Startwerten unter `tol`, ist das Intervall ein Kandidat für einen Abschnitt, dessen Enden verfeinert und der mit `max_distance` bestätigt wird; seine PCurve wird aus den Projektionen mit `FIT_ACCURACY` gefittet.

Scheitern: `NotConverged` bzw. `Coincident` wie bei Surface × Surface, ohne `Tangential`.

**Ruft auf:** [CurveEval::spans](#curveevalspans), [CurveEval::eval](#curveevaleval), [Newton::solve](#newtonsolve), [Curve::max\_distance](#curvemax_distance), [Surface::project](#surfaceproject)

### Curve::max\_distance

```
def max_distance(Surface surface, f64 t0, f64 t1, f64 tol) -> DistanceCheck
```

**Eingabe:**

- `surface` ([Surface](#surface_1)): Die Surface, zu der gemessen wird
- `t0` (f64): Anfang des Bereichs
- `t1` (f64): Ende des Bereichs
- `tol` (f64): Schwelle für den Abbruch

**Ausgabe:** [DistanceCheck](#distancecheck): `Within` mit dem größten Abstand oder `Exceeds` mit dem ersten Punkt über tol

Größter Abstand der Curve über [t0, t1] von der Surface, gemessen über die Projektion jedes Punkts: dieselben Startwerte wie `project`, von jedem aus lokal maximiert, das größte Maximum. Bricht beim ersten Punkt über `tol` ab. Prüft z. B., ob eine Curve auf einer Surface liegt.

**Ruft auf:** [CurveEval::spans](#curveevalspans), [Surface::project](#surfaceproject), [Newton::solve](#newtonsolve)

### Curve::max\_distance\_to\_curve

```
def max_distance_to_curve(Curve other, f64 t0, f64 t1, f64 tol) -> DistanceCheck
```

**Eingabe:**

- `other` ([Curve](#curve_1)): Die Curve, zu der gemessen wird
- `t0` (f64): Anfang des Bereichs von self
- `t1` (f64): Ende des Bereichs von self
- `tol` (f64): Schwelle für den Abbruch

**Ausgabe:** [DistanceCheck](#distancecheck): `Within` oder `Exceeds`

Wie `max_distance`, gemessen über die Projektion jedes Punkts von self auf `other`. Bestätigt aufliegende Abschnitte in `intersect_curve`.

**Ruft auf:** [CurveEval::spans](#curveevalspans), [Curve::project](#curveproject), [Newton::solve](#newtonsolve)

### Curve::on\_plane

```
def on_plane(Plane plane) -> PCurve
```

**Eingabe:**

- `plane` ([Plane](#plane)): Die Plane, in der die Curve liegt

**Ausgabe:** [PCurve](#pcurve_1): Die PCurve der Curve in den Koordinaten der Plane, mit demselben Parameter

PCurve der Curve, die in `plane` liegt: [`Line2`](#line2), [`Circle2`](#circle2), [`Ellipse2`](#ellipse2) bzw. [`NurbsCurve2`](#nurbscurve2) aus den Kontrollpunkten in den Koordinaten der Plane. Exakt, weil die Abbildung in die Ebene affin ist.

Vorbedingung: Die Curve liegt in der Plane. Für prozedurale Curves (IntersectionCurve, SurfaceCurve, OffsetCurve) ist offen, was entsteht, weil es außer der IntersectionPCurve keinen prozeduralen Typ von PCurve gibt.

**Ruft auf:** [NurbsCurve2::new](#nurbscurve2new)

### Curve::project

```
def project(Vec3 point, f64 t0, f64 t1) -> (f64 t, f64 distance)
```

**Eingabe:**

- `point` ([Vec3](#vec3)): Der Punkt im Raum
- `t0` (f64): Anfang des Bereichs
- `t1` (f64): Ende des Bereichs

**Ausgabe:** (f64 t, f64 distance): Parameter des nächsten Punkts und sein Abstand

Der nächste Punkt der Curve über [t0, t1] zu `point`. Analytische Typen in geschlossener Form; allgemein `DISTANCE_SAMPLES` Startwerte pro Span und Newton auf der Ableitung des quadrierten Abstands von jedem aus, die Ränder als Kandidaten. Ergebnis ist das kleinste Minimum, bei Gleichstand das mit dem kleinsten Parameter.

**Ruft auf:** [CurveEval::spans](#curveevalspans), [CurveEval::derivatives](#curveevalderivatives), [Newton::solve](#newtonsolve)

### Curve::revolve

```
def revolve(Vec3 axis_origin, Vec3 axis_direction, f64 tol) -> Surface
```

**Eingabe:**

- `axis_origin` ([Vec3](#vec3)): Ein Punkt der Drehachse
- `axis_direction` ([Vec3](#vec3)): Richtung der Drehachse
- `tol` (f64): Toleranz, mit der eine analytische Form erkannt wird

**Ausgabe:** [Surface](#surface_1): Die Rotationsfläche der Curve um die Achse

Plane, Cylinder, Cone, Sphere oder Torus, wenn die Form innerhalb von `tol` eine ist, sonst [`RevolutionSurface`](#revolutionsurface) mit einem Frame, dessen x in die Halbebene des Profils zeigt.

Vorbedingung: Die Curve liegt innerhalb von `tol` in einer Ebene durch die Achse, oder sie ist eine Line. Eine zur Achse windschiefe Line wird durch ihren Meridian ersetzt, eine Hyperbel als rationale NURBS vom Grad 2.

**Ruft auf:** nichts, was die Architektur nennt

## CurveIntersection

*class* `CurveIntersection` · Quelle: geometrische-algorithmen.md

Ergebnis von [`Curve::intersect_curve`](#curveintersect_curve). Invariante: Punkte nach t aufsteigend, Abschnitte nach t0 aufsteigend.

**Größe:** 48 B + 48 B pro Punkt + 48 B pro Abschnitt (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `points` | [CurvePoint](#curvepoint)[] | 24 B + 48 B pro Element (Heap); Länge unbegrenzt | Kreuzungs- und Berührpunkte, nach t aufsteigend. |
| `overlaps` | [CurveOverlap](#curveoverlap)[] | 24 B + 48 B pro Element (Heap); Länge unbegrenzt | Aufliegende Abschnitte, nach t0 aufsteigend. |

## CurveOverlap

*class* `CurveOverlap` · Quelle: geometrische-algorithmen.md

Abschnitt, auf dem self über [t0, t1] und other über [s0, s1] innerhalb von `tol` aufeinanderliegen, bestätigt mit [`Curve::max_distance_to_curve`](#curvemax_distance_to_curve).

**Größe:** 48 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `t0` | f64 | 8 B | Anfang des Abschnitts auf self. |
| `t1` | f64 | 8 B | Ende des Abschnitts auf self. |
| `s0` | f64 | 8 B | Parameter von other am Anfang des Abschnitts von self. |
| `s1` | f64 | 8 B | Parameter von other am Ende des Abschnitts von self. |
| `same_direction` | bool | 1 B (gepolstert auf 8 B) | Ob beide Curves den Abschnitt in derselben Richtung durchlaufen. |
| `deviation` | f64 | 8 B | Größter Abstand der beiden Curves im Abschnitt, aus `max_distance_to_curve`. |

## CurvePoint

*class* `CurvePoint` · Quelle: geometrische-algorithmen.md

Ein Punkt, an dem sich zwei Curves kreuzen oder berühren, mit den Parametern auf beiden.

**Größe:** 48 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `t` | f64 | 8 B | Parameter auf self. |
| `s` | f64 | 8 B | Parameter auf other. |
| `position` | [Vec3](#vec3) | 24 B | Lage im Raum. |
| `contact` | [Contact](#contact) | 1 B (gepolstert auf 8 B) | `Transversal`, wenn sich die Curves kreuzen, `Tangential`, wenn sie sich berühren. |

## CurveSurfaceIntersection

*class* `CurveSurfaceIntersection` · Quelle: geometrische-algorithmen.md

Ergebnis von [`Curve::intersect_surface`](#curveintersect_surface). Invariante, hergestellt von dort: Punkte nach t aufsteigend, Abschnitte nach t0 aufsteigend, kein Punkt liegt im Inneren eines Abschnitts.

**Größe:** 48 B + 56 B pro Punkt + 96 B pro Abschnitt (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `points` | [CurveSurfacePoint](#curvesurfacepoint)[] | 24 B + 56 B pro Element (Heap); Länge unbegrenzt | Durchstoß- und Berührpunkte, nach t aufsteigend. |
| `sections` | [CurveSurfaceSection](#curvesurfacesection)[] | 24 B + 96 B pro Element (Heap); Länge unbegrenzt | Abschnitte, auf denen die Curve auf der Surface liegt, nach t0 aufsteigend. |

## CurveSurfacePoint

*class* `CurveSurfacePoint` · Quelle: geometrische-algorithmen.md

Ein Punkt, an dem eine Curve eine Surface durchstößt oder berührt, mit beiden Parametern.

**Größe:** 56 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `t` | f64 | 8 B | Parameter auf der Curve. |
| `uv` | [Vec2](#vec2) | 16 B | Parameter auf der Surface. |
| `position` | [Vec3](#vec3) | 24 B | Lage im Raum. |
| `contact` | [Contact](#contact) | 1 B (gepolstert auf 8 B) | `Transversal`, wenn die Curve die Surface durchstößt, `Tangential`, wenn sie sie nur berührt. |

## CurveSurfaceSection

*class* `CurveSurfaceSection` · Quelle: geometrische-algorithmen.md

Ein Abschnitt, auf dem eine Curve über [t0, t1] innerhalb von `tol` auf einer Surface liegt, bestätigt mit [`Curve::max_distance`](#curvemax_distance).

**Größe:** 96 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `t0` | f64 | 8 B | Anfang des Abschnitts auf der Curve. |
| `t1` | f64 | 8 B | Ende des Abschnitts auf der Curve. |
| `pcurve` | [PCurve](#pcurve_1) | 72 B | Die Curve auf der Surface im Parameter der Curve, exakt oder mit `FIT_ACCURACY` gefittet. |
| `deviation` | f64 | 8 B | Größter Abstand der Curve von der Surface im Abschnitt, aus `max_distance`. |

## DistanceCheck

*enum* `DistanceCheck` · Quelle: geometrische-algorithmen.md

Ergebnis der Prüfung des größten Abstands ([`Curve::max_distance`](#curvemax_distance), [`Curve::max_distance_to_curve`](#curvemax_distance_to_curve), [`Surface::max_distance`](#surfacemax_distance)).

**Größe:** 40 B (größte Variante 32 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Within` | f64 max | 8 B | Der größte gefundene Abstand ist höchstens `tol`; `max` ist dieser Abstand. |
| `Exceeds` | [Vec3](#vec3) at, f64 distance | 32 B | Mindestens ein Punkt liegt weiter als `tol`; die Suche bricht beim ersten ab und meldet ihn mit seinem Abstand. |

## Extruded

*class* `Extruded` · Quelle: geometrische-algorithmen.md

Ergebnis von [`Curve::extrude`](#curveextrude): alles, was Extrude für eine Seitenfläche braucht, die Surface und die exakten PCurves ihrer Ränder. Invariante, hergestellt von `extrude`: Die PCurves haben den Parameter der Curve, `normal_reversed` gibt die Lage der Normale zu curve′ × vector an (bei einer [`ExtrusionSurface`](#extrusionsurface) immer false).

**Größe:** 280 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `surface` | [Surface](#surface_1) | 128 B | Plane, Cylinder oder ExtrusionSurface. |
| `start` | [PCurve](#pcurve_1) | 72 B | PCurve der Curve selbst auf der Surface, mit ihrem Parameter. |
| `end` | [PCurve](#pcurve_1) | 72 B | PCurve der um vector verschobenen Curve, mit ihrem Parameter. |
| `normal_reversed` | bool | 1 B (gepolstert auf 8 B) | Die Normale von surface ist −(curve′ × vector) statt curve′ × vector. |

**Methoden:** [side](#extrudedside)

### Extruded::side

```
def side(f64 t) -> PCurve
```

**Eingabe:**

- `t` (f64): Parameter der Curve, an dem die Seitenlinie beginnt

**Ausgabe:** [PCurve](#pcurve_1): Die PCurve der Line vom Punkt curve(t) in Richtung vector

PCurve der Line vom Punkt curve(t) in Richtung `vector` auf der Surface, mit dem Parameter von 0 bis |vector| (Bogenlänge). Für die seitlichen Edges einer Extrusion.

**Ruft auf:** nichts, was die Architektur nennt

## Hints

*class* `Hints` · Quelle: geometrische-algorithmen.md

Was der Aufrufer schon über einen Schnitt zweier Surfaces weiß. `known` gibt es, weil ein Ast entlang einer Edge, die auf beiden Surfaces liegt, oft fast tangential und damit instabil ist; der Aufrufer kennt ihn aus einer Frage niedrigerer Dimension, und gesucht wird nur nach weiteren Ästen. Invariante, vom Aufrufer hergestellt: Jeder Punkt aus `through` liegt innerhalb von `tol` auf beiden Surfaces, sonst Bug.

**Größe:** 72 B + 24 B pro Punkt in `through` und `near` + 328 B pro Ast in `known` (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `through` | [Vec3](#vec3)[] | 24 B + 24 B pro Element (Heap); Länge unbegrenzt | Punkte, durch die ein Ast sicher läuft, z. B. Anschlusspunkte einer Verrundung oder Ereignisse eines Booleans; jeder erscheint im Ergebnis als Punkt mit `hint`. |
| `near` | [Vec3](#vec3)[] | 24 B + 24 B pro Element (Heap); Länge unbegrenzt | Punkte, in deren Nähe ein Ast liegen kann, z. B. kurze Äste, die die Suche nach Startpunkten verfehlen würde. |
| `known` | [IntersectionBranch](#intersectionbranch)[] | 24 B + 328 B pro Element (Heap); Länge unbegrenzt | Äste, die schon bekannt sind und übernommen statt verfolgt werden, z. B. eine Edge auf beiden Surfaces. |

## IntersectionBranch

*class* `IntersectionBranch` · Quelle: geometrische-algorithmen.md

Ein Ast eines Schnitts zweier Surfaces: alles, was eine Edge mit zwei Lanes braucht. Invarianten, hergestellt von [`Surface::intersect`](#surfaceintersect): `curve`, `pcurve_a` und `pcurve_b` haben denselben Parameter; `contact` gilt auf dem ganzen Ast; schlecht konditionierte Stellen liegen nur an seinen Enden.

**Größe:** 328 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve_1) | 128 B | Line, Circle, Ellipse oder IntersectionCurve im Raum. |
| `pcurve_a` | [PCurve](#pcurve_1) | 72 B | Der Ast auf a, mit demselben Parameter wie `curve`. |
| `pcurve_b` | [PCurve](#pcurve_1) | 72 B | Der Ast auf b, mit demselben Parameter wie `curve`. |
| `t0` | f64 | 8 B | Anfang des Asts im Parameter der Curve. |
| `t1` | f64 | 8 B | Ende des Asts im Parameter der Curve. |
| `ends` | [BranchEnds](#branchends) | 24 B | Geschlossen oder die Indizes der Endpunkte in `points`. |
| `contact` | [Contact](#contact) | 1 B (gepolstert auf 8 B) | Ob sich die Surfaces entlang des Asts schneiden oder berühren. |
| `deviation` | f64 | 8 B | Größte Abweichung zwischen curve, a ∘ pcurve_a und b ∘ pcurve_b, für die Toleranz der Edge. |

## IntersectionError

*enum* `IntersectionError` · Quelle: geometrische-algorithmen.md

Scheitern der Schnitte der geometrischen Algorithmen. Alle Varianten sind Scheitern, keine Bugs; der Aufrufer meldet das Paar. Curve × Surface und Curve × Curve liefern dieselben Varianten bis auf `Tangential`.

**Größe:** 32 B (größte Variante 24 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `NotConverged` | [Vec3](#vec3) near | 24 B | Das Verfolgen bzw. der Solver findet bei `near` keinen Punkt. |
| `Coincident` | [Vec3](#vec3) near | 24 B | Die Objekte liegen bei `near` aufeinander, ohne dass ein bekannter Rand das Gebiet begrenzt. |
| `Tangential` | [Vec3](#vec3) near | 24 B | Nur Surface × Surface: Die Surfaces berühren sich bei `near` entlang einer Kurve, die weder aus einer geschlossenen Form noch aus `known` kommt. |

## IntersectionPoint

*class* `IntersectionPoint` · Quelle: geometrische-algorithmen.md

Ein Knoten im Graphen eines Schnitts zweier Surfaces, mit Lage im Raum und Parametern auf beiden Surfaces, damit die Face-Algorithmen nicht projizieren müssen. Hergestellt von [`Surface::intersect`](#surfaceintersect).

**Größe:** 80 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `position` | [Vec3](#vec3) | 24 B | Lage im Raum. |
| `uv_a` | [Vec2](#vec2) | 16 B | Parameter auf der ersten Surface. |
| `uv_b` | [Vec2](#vec2) | 16 B | Parameter auf der zweiten Surface. |
| `kind` | [PointKind](#pointkind) | 2 B (gepolstert auf 8 B) | Art des Punkts: Berührpunkt, Kreuzung oder Rand des Suchbereichs. |
| `hint` | usize? | 16 B | Index in `Hints.through`, wenn der Punkt ein Hinweispunkt ist, damit der Aufrufer seinen Punkt wiederfindet. |

## LoopPiece

*class* `LoopPiece` · Quelle: geometrische-algorithmen.md

Eine Lane, bevor es sie gibt: ohne Topologie, nur was [`Surface::align_loop`](#surfacealign_loop) braucht.

**Größe:** 96 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `pcurve` | [PCurve](#pcurve_1) | 72 B | Die PCurve des Stücks. |
| `t0` | f64 | 8 B | Anfang des Bereichs. |
| `t1` | f64 | 8 B | Ende des Bereichs. |
| `reversed` | bool | 1 B (gepolstert auf 8 B) | Der Loop durchläuft die PCurve von t1 nach t0. |

## Orientation

*enum* `Orientation` · Quelle: geometrische-algorithmen.md

Lage der Normalen zweier aufeinanderliegender Surfaces zueinander.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Same` | – | 0 B | Die Normalen von a und b sind gleichläufig. |
| `Opposite` | – | 0 B | Die Normalen von a und b sind gegenläufig. |

## PCurve

*extension* `PCurve` · Quelle: geometrische-algorithmen.md

Extension von [PCurve](#pcurve_1) in der Schicht Geometrische Algorithmen.

Extension der geometrischen Algorithmen am Enum [`PCurve`](#pcurve_1) der Geometrie: die Curve, die eine PCurve auf einer Surface beschreibt, analytisch wenn möglich, und der Schnitt zweier PCurves in der Ebene (u, v).

**Methoden:** [intersect\_curve](#pcurveintersect_curve) · [on](#pcurveon)

### PCurve::intersect\_curve

*nur im Text beschrieben*

```
def intersect_curve(PCurve other, f64 t0, f64 t1, f64 s0, f64 s1, f64 tol) -> Result<CurveIntersection, IntersectionError>
```

**Eingabe:**

- `other` ([PCurve](#pcurve_1)): Die zweite PCurve in derselben Ebene (u, v)
- `t0` (f64): Anfang des Bereichs von self
- `t1` (f64): Ende des Bereichs von self
- `s0` (f64): Anfang des Bereichs von other
- `s1` (f64): Ende des Bereichs von other
- `tol` (f64): Toleranz in (u, v), vom Aufrufer aus der Toleranz im Raum umgerechnet

**Ausgabe:** Result&lt;[CurveIntersection](#curveintersection), [IntersectionError](#intersectionerror)&gt;: Kreuzungen, Berührungen und aufliegende Abschnitte in der Ebene

Schnitt zweier PCurves nach demselben Muster wie [`Curve::intersect_curve`](#curveintersect_curve), aber mit Abständen in der Ebene (u, v), z. B. für `crossings` auf einer Plane, deren Parametrisierung isometrisch ist. Im Text nur als „PCurve × PCurve gilt dasselbe in der Ebene“ beschrieben; Signatur abgeleitet.

**Ruft auf:** [PCurveEval::spans](#pcurveevalspans), [Newton::solve](#newtonsolve)

### PCurve::on

```
def on(Surface surface, f64 tol) -> Curve
```

**Eingabe:**

- `surface` ([Surface](#surface_1)): Die Surface, auf der die PCurve liegt
- `tol` (f64): Toleranz der Entscheidung, ob gefaltet wird

**Ausgabe:** [Curve](#curve_1): Die Curve surface ∘ pcurve mit demselben Parameter

Spiegel von [`Curve::on_plane`](#curveon_plane): Auf einer Plane wird aus Line2, Circle2, Ellipse2, Nurbs2 exakt Line, Circle, Ellipse, NurbsCurve; eine [`Line2`](#line2) mit konstantem v auf Cylinder, Cone, Sphere oder Torus wird ein Circle, mit konstantem u auf Cylinder oder Cone eine Line, auf Sphere oder Torus ein Circle. Alles andere wird eine [`SurfaceCurve`](#surfacecurve).

Gefaltet wird nur, wenn auch der Parameter passt (Steigung 1, wo v die Bogenlänge bzw. u der Winkel ist); eine Helix wird nie gefaltet.

**Ruft auf:** nichts, was die Architektur nennt

## PointKind

*enum* `PointKind` · Quelle: geometrische-algorithmen.md

Art eines Punkts im Schnitt zweier Surfaces.

**Größe:** 2 B (größte Variante 1 B + Tag 1 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Touching` | – | 0 B | Isolierter Berührpunkt ohne Ast. |
| `Junction` | – | 0 B | Äste laufen zusammen oder kreuzen sich, ein Ast wechselt zwischen schneidend und berührend, oder ein Gebiet beginnt. |
| `Boundary` | [DomainLimit](#domainlimit)? limit | 1 B | Ein Ast verlässt den Suchbereich; `limit` gesetzt heißt, dort endet der Bereich einer Surface aus diesem Grund. |

## SearchRegion

*class* `SearchRegion` · Quelle: geometrische-algorithmen.md

Wo [`Surface::intersect`](#surfaceintersect) sucht. Nötig, weil der Schnitt zweier unbeschnittener Surfaces unendlich sein kann; der Bereich darf über die Faces und über den Knotenbereich eines NURBS hinausgehen. Die Face-Algorithmen geben die Ausdehnung der Faces mit, eine Verrundung einen größeren Bereich. Keine Invarianten außer dass die Boxen nicht leer sind; hergestellt vom Aufrufer.

**Größe:** 112 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `uv_a` | [Box2](#box2) | 32 B | Parameterbereich auf der ersten Surface (a). |
| `uv_b` | [Box2](#box2) | 32 B | Parameterbereich auf der zweiten Surface (b). |
| `space` | [Box3](#box3) | 48 B | Bereich im Raum; seine Diagonale ist das Maß, mit dem Lagen entschieden werden. |

**Methoden:** [swapped](#searchregionswapped)

### SearchRegion::swapped

```
def swapped -> SearchRegion
```

**Eingabe:** keine

**Ausgabe:** [SearchRegion](#searchregion): Derselbe Bereich mit vertauschten Rollen von a und b

Vertauscht `uv_a` und `uv_b`, `space` bleibt. Für die umgekehrte Reihenfolge eines Paars im `match` von [`Surface::intersect`](#surfaceintersect).

**Ruft auf:** nichts, was die Architektur nennt

## Surface

*extension* `Surface` · Quelle: geometrische-algorithmen.md

Extension von [Surface](#surface_1) in der Schicht Geometrische Algorithmen.

Extension der geometrischen Algorithmen am Enum [`Surface`](#surface_1) der Geometrie: Schnitt zweier unbeschnittener Surfaces, Projektion eines Punkts, größter Abstand zu einer anderen Surface und das Ausrichten der PCurves eines Loops. Jede Methode unterscheidet die Typen mit einem `match` ohne Platzhalter, jedes ungeordnete Paar ist einmal implementiert, die umgekehrte Reihenfolge vertauscht nur Argumente und Ergebnis (`swapped`). Toleranzen kommen als Parameter, die Algorithmen merken sich nichts; die Geometrie weiß von der Extension nichts.

**Methoden:** [align\_loop](#surfacealign_loop) · [intersect](#surfaceintersect) · [max\_distance](#surfacemax_distance) · [plane\_cylinder](#surfaceplane_cylinder) · [plane\_plane](#surfaceplane_plane) · [project](#surfaceproject) · [traced](#surfacetraced)

### Surface::align\_loop

```
def align_loop(LoopPiece pieces[]) -> PCurve[]
```

**Eingabe:**

- `pieces` ([LoopPiece](#looppiece)[]): Die Stücke eines Loops in Durchlaufreihenfolge, je PCurve, Bereich und Richtung

**Ausgabe:** [PCurve](#pcurve_1)[]: Die PCurves der Stücke, um Vielfache der Periode verschoben, so dass sie in (u, v) eine Kette bilden

Richtet die PCurves eines Loops auf einer periodischen Surface aneinander aus, bevor eine Operation ein Face anlegt: Für jedes Stück ab dem zweiten wird aus dem Abstand zwischen seinem Anfang (in Durchlaufrichtung) und dem Ende des vorigen je periodischer Richtung das Vielfache n der Periode gerundet und die PCurve mit `shifted` um −n·P verschoben. Zum Schluss wird der ganze Loop so verschoben, dass der Anfang des ersten Stücks in [0, P) liegt; ohne periodische Richtung kommt die Eingabe unverändert zurück.

Die Normierung macht die Darstellung eindeutig, so dass [`Arena::diff`](#arenadiff) keine Änderung meldet, wo keine ist. Die Rundung ist eindeutig, weil der Abstand bis auf die Toleranz der Vertices ein Vielfaches von P ist; ein größerer Rest ist ein Fehler des Aufrufers, der an `check_geometry` scheitert.

**Ruft auf:** [SurfaceEval::periods](#surfaceevalperiods), [PCurveEval::eval](#pcurveevaleval), [PCurveEval::shifted](#pcurveevalshifted)

### Surface::intersect

```
def intersect(Surface other, SearchRegion region, Hints hints, f64 tol) -> Result<SurfaceIntersection, IntersectionError>
```

**Eingabe:**

- `other` ([Surface](#surface_1)): Die zweite Surface (b), unbeschnitten
- `region` ([SearchRegion](#searchregion)): Suchbereich in (u, v) auf beiden Surfaces und im Raum
- `hints` ([Hints](#hints)): Was der Aufrufer schon über den Schnitt weiß: Punkte, durch die ein Ast läuft, Punkte in der Nähe kurzer Äste, bekannte Äste
- `tol` (f64): Toleranz, die über schneidend, berührend und aufeinanderliegend entscheidet

**Ausgabe:** Result&lt;[SurfaceIntersection](#surfaceintersection), [IntersectionError](#intersectionerror)&gt;: Graph aus Punkten, Ästen und aufliegenden Gebieten im Suchbereich, oder das benannte Scheitern

Schneidet die unbeschnittenen Surfaces self (a) und other (b) innerhalb von `region`. Ein `match` über das Paar der Varianten wählt den Algorithmus: Paare mit geschlossener Form (gleiche Drehachse, parallele Richtung, Sonderfälle wie Plane × Cylinder schräg zur Achse oder Cone × Cone mit gemeinsamer Spitze) werden in dieser Reihenfolge geprüft und liefern Line, Circle oder Ellipse als Curve; passt keine Lage oder ist eine Surface eine NurbsSurface, OffsetSurface oder BlendSurface, ruft der Arm `traced`. Die umgekehrte Reihenfolge eines Paars ruft denselben Arm mit `region.swapped` und vertauscht das Ergebnis mit `swapped`.

Regeln für jedes Ergebnis: Äste werden an jedem Sonderpunkt und jedem Punkt aus `hints.through` geteilt, jeder Hinweispunkt erscheint als Punkt mit gesetztem `hint`, jeder Punkt hat (u, v) auf beiden Surfaces und jeder Ast Curve und beide PCurves mit demselben Parameter; Gebiete entstehen nur, wo ihr Rand bekannt ist. Lagen (parallel, senkrecht, dieselbe Achse, gleicher Radius) werden mit `tol` über die Diagonale von `region.space` entschieden; die PCurves geschlossener Formen sind exakt, wo die Curve eine Parameterlinie ist oder auf einer Plane liegt, sonst ein Fit mit `FIT_ACCURACY`.

Vorbedingung: Jeder Hinweispunkt aus `through` liegt innerhalb von `tol` auf beiden Surfaces, sonst Bug. Scheitern (kein Bug): `NotConverged` mit der Stelle, wenn das Verfolgen nicht konvergiert; `Coincident`, wenn die Surfaces ohne bekannten Rand aufeinanderliegen; `Tangential`, wenn sie sich entlang einer Kurve berühren, die weder aus einer geschlossenen Form noch aus `known` kommt.

**Ruft auf:** [Surface::traced](#surfacetraced), [SearchRegion::swapped](#searchregionswapped), [SurfaceIntersection::swapped](#surfaceintersectionswapped), [Surface::plane\_plane](#surfaceplane_plane), [Surface::plane\_cylinder](#surfaceplane_cylinder), [Curve::intersect\_curve](#curveintersect_curve), [Curve::on\_plane](#curveon_plane), [CurveEval::transformed](#curveevaltransformed), [Surface::max\_distance](#surfacemax_distance), [Box3::diagonal](#box3diagonal)

### Surface::max\_distance

```
def max_distance(Surface other, Box2 uv, Fn(Vec2) -> bool inside, f64 tol) -> DistanceCheck
```

**Eingabe:**

- `other` ([Surface](#surface_1)): Die Surface, zu der gemessen wird
- `uv` ([Box2](#box2)): Parameterbereich auf self
- `inside` (Fn([Vec2](#vec2)) -&gt; bool): Callback des Aufrufers, der entscheidet, welche Punkte (u, v) zählen, z. B. `classify` eines Face
- `tol` (f64): Schwelle, ab der abgebrochen wird

**Ausgabe:** [DistanceCheck](#distancecheck): `Within` mit dem größten gefundenen Abstand oder `Exceeds` mit dem ersten Punkt über tol

Größter Abstand von self über den Punkten in `uv`, für die `inside` wahr ist, zu `other`. Dieselben Startwerte wie `project`, von jedem aus lokal maximiert (Newton auf der Ableitung des Abstands, an jedem Punkt mit `project` gemessen); das Ergebnis ist das größte Maximum, die Suche bricht beim ersten Punkt über `tol` ab.

Kein Beweis: Eine Abweichung, die schmaler ist als der Abstand der Startwerte und deren Einzugsgebiet keinen trifft, bleibt unentdeckt; dafür deterministisch. Die geometrischen Algorithmen kennen keine Faces, deshalb kommt `inside` vom Aufrufer.

**Ruft auf:** [SurfaceEval::spans](#surfaceevalspans), [Surface::project](#surfaceproject), [Newton::solve](#newtonsolve)

### Surface::plane\_cylinder

*nur im Text beschrieben*

```
def plane_cylinder(Plane a, Cylinder b, SearchRegion region, f64 tol) -> Result<SurfaceIntersection, IntersectionError>
```

**Eingabe:**

- `a` ([Plane](#plane)): Die Plane
- `b` ([Cylinder](#cylinder)): Der Cylinder
- `region` ([SearchRegion](#searchregion)): Suchbereich
- `tol` (f64): Toleranz der Lage

**Ausgabe:** Result&lt;[SurfaceIntersection](#surfaceintersection), [IntersectionError](#intersectionerror)&gt;: Circle, Lines, Ellipse oder aufliegendes Gebiet

Arm des `match` in `intersect` für Plane × Cylinder, im Text als Hilfsfunktion ohne Empfänger aufgerufen; die umgekehrte Reihenfolge ruft sie mit `region.swapped` und vertauscht das Ergebnis. Prüft gleiche Drehachse (Plane senkrecht zur Achse: ein Circle), parallele Richtung (Achse in der Plane: Mantellinien als Lines, bei Berührung eine Line mit `Tangential`) und den Sonderfall schräg zur Achse (eine Ellipse mit dem Schnittpunkt von Achse und Plane als Mittelpunkt).

**Ruft auf:** [SearchRegion::swapped](#searchregionswapped), [SurfaceIntersection::swapped](#surfaceintersectionswapped)

### Surface::plane\_plane

*nur im Text beschrieben*

```
def plane_plane(Plane a, Plane b, SearchRegion region, f64 tol) -> Result<SurfaceIntersection, IntersectionError>
```

**Eingabe:**

- `a` ([Plane](#plane)): Erste Plane
- `b` ([Plane](#plane)): Zweite Plane
- `region` ([SearchRegion](#searchregion)): Suchbereich
- `tol` (f64): Toleranz der Lage

**Ausgabe:** Result&lt;[SurfaceIntersection](#surfaceintersection), [IntersectionError](#intersectionerror)&gt;: Eine Line, kein Schnitt oder ein aufliegendes Gebiet

Arm des `match` in `intersect` für zwei Planes, im Text als Hilfsfunktion ohne Empfänger aufgerufen. Nicht parallel: eine Line in Richtung n_a × n_b, auf den Suchbereich zugeschnitten; parallel: kein Schnitt, oder bei einem Abstand bis `tol` ein aufliegendes Gebiet ohne Rand, das der Aufrufer mit seinen Edges begrenzt.

**Ruft auf:** nichts, was die Architektur nennt

### Surface::project

```
def project(Vec3 point, Box2 uv) -> (Vec2 uv, f64 distance)
```

**Eingabe:**

- `point` ([Vec3](#vec3)): Der Punkt im Raum
- `uv` ([Box2](#box2)): Parameterbereich, in dem gesucht wird

**Ausgabe:** ([Vec2](#vec2) uv, f64 distance): Parameter des nächsten Punkts der Surface über uv und sein Abstand zu point

Sucht den nächsten Punkt der Surface über `uv` zu `point`. Analytische Typen in geschlossener Form; allgemein mit `DISTANCE_SAMPLES`² Startwerten pro Span-Fläche und Newton auf der Ableitung des quadrierten Abstands von jedem Startwert aus, die Ränder des Bereichs als Kandidaten.

Ergebnis ist das kleinste Minimum, bei gleichen Abständen das mit dem kleinsten Parameter, damit es nicht von der Reihenfolge abhängt.

**Ruft auf:** [SurfaceEval::spans](#surfaceevalspans), [SurfaceEval::derivatives](#surfaceevalderivatives), [Newton::solve](#newtonsolve)

### Surface::traced

```
def traced(Surface other, SearchRegion region, Hints hints, f64 tol) -> Result<SurfaceIntersection, IntersectionError>
```

**Eingabe:**

- `other` ([Surface](#surface_1)): Die zweite Surface (b)
- `region` ([SearchRegion](#searchregion)): Suchbereich
- `hints` ([Hints](#hints)): Hinweise des Aufrufers
- `tol` (f64): Toleranz der Entscheidungen

**Ausgabe:** Result&lt;[SurfaceIntersection](#surfaceintersection), [IntersectionError](#intersectionerror)&gt;: Alle Äste im Suchbereich als IntersectionCurves mit ihren IntersectionPCurves, Sonderpunkte und Gebiete aus bekannten Rändern

Schnitt zweier Surfaces ohne geschlossene Form in sechs Schritten: Suchbereich auf `domain` beider Surfaces beschneiden (eine beschnittene Seite trägt den [`DomainLimit`](#domainlimit) der Surface); Form wählen (eine analytische Surface geht über ihren Abstand ein, sonst das volle System); Startpunkte mit Garantie nach Sederberg und Meyers durch Unterteilen, bis sich die Normalenkegel trennen, Schnitt der Iso-Kurven der Ränder jedes Blatts mit der anderen Surface, Hinweise und Newton auf dem Abstand in Blättern mit Verdacht; Verfolgen jedes Startpunkts, der noch auf keinem Ast liegt, als IntersectionCurve; Sonderpunkte über die zweite Fundamentalform klassifizieren (`Touching`, `Junction`, `Coincident`, `Tangential`) und an Kreuzungen neue Seeds setzen; Zusammensetzen zu Punkten, Ästen ([`Contact`](#contact) immer `Transversal`, `deviation` aus `JointFit.error`) und Gebieten.

Verfolgt wird nacheinander, nicht parallel; die Startpunkte werden lexikographisch nach (u_a, v_a, u_b, v_b) sortiert, damit das Ergebnis nur von a, b, `region`, `hints` und `tol` abhängt. Tangentiale Äste erzeugt `traced` nie; eine selbst gefundene Berührung entlang einer Kurve scheitert mit `Tangential`.

Scheitern: `NotConverged`, wenn mehr als `SUBDIVISION_MAX_PAIRS` Paare entstehen, ein Kandidat weiter als `tol` auseinanderliegt oder ein Ast in einem isolierten Berührpunkt endet; `Coincident` und `Tangential` aus der Klassifikation der Sonderpunkte. Kosten: Ein gewöhnlicher Schnitt ist nach dem ersten Paar ein Blatt und kostet acht Schnitte von Iso-Kurven; die Liste der Paare (etwa 80 Byte je Paar, bis 1,3 MB) wird einmal je Aufruf angelegt.

**Ruft auf:** [SurfaceEval::domain](#surfaceevaldomain), [SurfaceEval::box](#surfaceevalbox), [Box3::expanded](#box3expanded), [Box3::intersects?](#box3intersects), [SurfaceEval::normal\_cone](#surfaceevalnormal_cone), [NormalCone::separated?](#normalconeseparated), [Curve::intersect\_surface](#curveintersect_surface), [IntersectionCurve::correct](#intersectioncurvecorrect), [IntersectionCurve::new](#intersectioncurvenew), [Newton::solve](#newtonsolve), [Curve::project](#curveproject), [SurfaceEval::derivatives](#surfaceevalderivatives), [SurfaceDerivatives::fundamental\_forms](#surfacederivativesfundamental_forms), [Box3::diagonal](#box3diagonal), [Surface::max\_distance](#surfacemax_distance)

## SurfaceIntersection

*class* `SurfaceIntersection` · Quelle: geometrische-algorithmen.md

Ergebnis von [`Surface::intersect`](#surfaceintersect): ein Graph, dessen Knoten die Punkte sind, Äste verbinden sie, Gebiete sind von Ästen berandet. Invarianten, hergestellt von `intersect` bzw. `traced`: Äste sind an jedem Sonderpunkt und jedem Hinweispunkt geteilt und haben überall denselben [`Contact`](#contact); jeder Hinweispunkt erscheint als Punkt mit `hint`; jeder Punkt hat (u, v) auf beiden Surfaces; die Reihenfolge hängt nur von der Eingabe ab.

**Größe:** 72 B + 80 B pro Punkt + 328 B pro Ast + 32 B pro Gebiet (Heap, Gebiete mit ihren Rändern); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `points` | [IntersectionPoint](#intersectionpoint)[] | 24 B + 80 B pro Element (Heap); Länge unbegrenzt | Knoten des Graphen: Austrittspunkte, Sonderpunkte und Hinweispunkte. |
| `branches` | [IntersectionBranch](#intersectionbranch)[] | 24 B + 328 B pro Element (Heap); Länge unbegrenzt | Äste mit Curve, beiden PCurves, Bereich und Abweichung. |
| `regions` | [CoincidentRegion](#coincidentregion)[] | 24 B + 32 B pro Element (Heap); Länge unbegrenzt | Gebiete, in denen die Surfaces aufeinanderliegen. |

**Methoden:** [swapped](#surfaceintersectionswapped)

### SurfaceIntersection::swapped

```
def swapped -> SurfaceIntersection
```

**Eingabe:** keine

**Ausgabe:** [SurfaceIntersection](#surfaceintersection): Dasselbe Ergebnis mit vertauschten Rollen von a und b

Vertauscht `uv_a` und `uv_b` der Punkte und `pcurve_a` und `pcurve_b` der Äste und vertauscht die Curves mit [`IntersectionCurve::swapped`](#intersectioncurveswapped); die Orientierung der Gebiete bleibt.

**Ruft auf:** [IntersectionCurve::swapped](#intersectioncurveswapped)

# Geometrie

Curve, Surface, PCurve und ihre Auswertung in eigener Parametrisierung, einschließlich NURBS.

[AnalyticSurface](#analyticsurface) · [Basis](#basis) · [Blended](#blended) · [BlendFits](#blendfits) · [BlendSection](#blendsection) · [BlendSupport](#blendsupport) · [BlendSurface](#blendsurface) · [BlendSurfaceError](#blendsurfaceerror) · [Circle](#circle) · [Circle2](#circle2) · [Cone](#cone) · [ContactCurve](#contactcurve) · [ContactPoint](#contactpoint) · [Curve](#curve_1) · [CurveDerivatives](#curvederivatives) · [CurveDomain](#curvedomain) · [CurveEval](#curveeval) · [Cylinder](#cylinder) · [Domain](#domain) · [DomainLimit](#domainlimit) · [Ellipse](#ellipse) · [Ellipse2](#ellipse2) · [ExtrusionSurface](#extrusionsurface) · [Frame](#frame) · [Frame2](#frame2) · [FundamentalForms](#fundamentalforms) · [Guide](#guide) · [GuideChunk](#guidechunk) · [GuideNode](#guidenode) · [GuidePoint](#guidepoint) · [IntersectionCurve](#intersectioncurve) · [IntersectionPCurve](#intersectionpcurve) · [JointFit](#jointfit) · [KnotVector](#knotvector) · [Law](#law) · [Line](#line) · [Line2](#line2) · [NormalBuffer](#normalbuffer) · [NormalCone](#normalcone) · [NormalSide](#normalside) · [NurbsCurve](#nurbscurve) · [NurbsCurve2](#nurbscurve2) · [NurbsError](#nurbserror) · [NurbsSurface](#nurbssurface) · [OffsetCurve](#offsetcurve) · [OffsetError](#offseterror) · [OffsetSurface](#offsetsurface) · [PatchBuffer](#patchbuffer) · [PCurve](#pcurve_1) · [PCurveDerivatives](#pcurvederivatives) · [PCurveEval](#pcurveeval) · [Plane](#plane) · [RegularRange](#regularrange) · [RevolutionSurface](#revolutionsurface) · [Sample](#sample) · [SectionFit](#sectionfit) · [SegmentBuffer](#segmentbuffer) · [Side](#side) · [Sphere](#sphere) · [SupportSide](#supportside) · [Surface](#surface_1) · [SurfaceCurve](#surfacecurve) · [SurfaceDerivatives](#surfacederivatives) · [SurfaceEval](#surfaceeval) · [SurfaceSide](#surfaceside) · [Symmetry](#symmetry) · [Torus](#torus) · [TracedBranch](#tracedbranch) · [TracedCurve](#tracedcurve) · [TracedPCurve](#tracedpcurve) · [TracedSurface](#tracedsurface) · [Turn](#turn)

## AnalyticSurface

*trait* `AnalyticSurface` · Modul `Geometrie` · Quelle: geometrie.md

Abstand mit Vorzeichen und Umkehrung (u, v) in geschlossener Form für analytische Flächen: Plane, Cylinder, Sphere, Cone (eine Hälfte bis zur Spitze) und Torus mit R > r. Gebraucht für die Reduktion beim Verfolgen einer IntersectionCurve (die Fläche geht implizit über ihren Abstand ein, zwei statt vier Unbekannte) und für Projektionen in geschlossener Form. Apple, Lemon und Spindeltorus implementieren ihn nicht. Modul Geometrie.

**Implementiert von:** [Cone](#cone), [Cylinder](#cylinder), [Plane](#plane), [Sphere](#sphere), [Torus](#torus)

**Methoden:** [signed\_distance](#analyticsurfacesigned_distance) · [uv\_of](#analyticsurfaceuv_of)

### AnalyticSurface::signed\_distance

```
def signed_distance(Vec3 p) -> (f64, Vec3)
```

**Eingabe:**

- `p` ([Vec3](#vec3)): Punkt im Raum.

**Ausgabe:** (f64, [Vec3](#vec3)): Abstand mit Vorzeichen und sein Gradient, ein Einheitsvektor.

Liefert den Abstand von p zur Fläche mit Vorzeichen (positiv auf der Seite der Normale) und seinen Gradienten, einen Einheitsvektor, der auf der Fläche die Normale ist. Gerechnet aus (a, b, h) = `frame.local(p)` und ρ_p = √(a² + b²), z. B. σ · (ρ_p − radius) beim Cylinder.

Glatt in der Nähe der Fläche; nicht glatt z. B. auf der Achse eines Cylinder, im Mittelpunkt einer Sphere, auf dem Mittelkreis des Rohrs eines Torus. Beim Cone gilt er nur für Punkte, deren Fußpunkt auf der Hälfte bis zur Spitze liegt.

**Ruft auf:** [Frame::local](#framelocal)

### AnalyticSurface::uv\_of

```
def uv_of(Vec3 p, Vec2 near) -> Vec2
```

**Eingabe:**

- `p` ([Vec3](#vec3)): Punkt im Raum.
- `near` ([Vec2](#vec2)): Bezugsparameter, zu dem entrollt wird.

**Ausgabe:** [Vec2](#vec2): (u, v) des Fußpunkts von p, entrollt zu near.

Liefert (u, v) des Fußpunkts von p in geschlossener Form (z. B. (atan2(b, a), h) beim Cylinder), mit periodischen Richtungen um Vielfache der Periode so verschoben, dass sie `near` am nächsten liegen. Verwendet beim Verfolgen für die implizite Fläche und beim Falten eines Blends für die Kontaktpunkte.

**Ruft auf:** [Frame::local](#framelocal)

## Basis

*value class* `Basis` · Modul `Geometrie` · Quelle: nurbs.md

Die nicht verschwindenden Basisfunktionen einer NURBS an einer Stelle mit ihren Ableitungen, ohne Heap, Ergebnis von [`KnotVector::basis`](#knotvectorbasis). Invariante, hergestellt von `basis`: belegt sind die Ableitungen 0 bis `order` von degree + 1 Funktionen ab `first`.

**Größe:** 400 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `first` | usize | 8 B | Index des ersten Kontrollpunkts mit N ≠ 0; periodisch modulo count zu nehmen. |
| `order` | usize | 8 B | Höchste berechnete Ableitung. |
| `values` | f64[BASIS_SLOTS] | 384 B (BASIS_SLOTS = 48) | values[k · (MAX_NURBS_DEGREE + 1) + r] ist die k-te Ableitung von N_{first + r} bei t. |

**Methoden:** [at](#basisat)

### Basis::at

```
def at(usize k, usize r) -> f64
```

**Eingabe:**

- `k` (usize): Ordnung der Ableitung, ≤ order
- `r` (usize): Index relativ zu first, ≤ degree

**Ausgabe:** f64: Die k-te Ableitung der Basisfunktion first + r

Liest die k-te Ableitung der Basisfunktion first + r. Vorbedingung: k ≤ order und r ≤ degree, sonst Bug.

**Ruft auf:** nichts, was die Architektur nennt

## Blended

*class* `Blended` · Modul `Geometrie` · Quelle: geometrie.md

Die Fläche eines Blend-Stücks mit allem, was die Operation für ein Stück braucht, gefaltet oder nicht, Ergebnis von [`Surface::blend`](#surfaceblend) (wie [`Extruded`](#extruded) für Extrude): Wer die Fläche baut, kennt die Kurven auf ihr exakt, ein späteres Projizieren wäre langsamer und nur genähert. Invarianten: gefaltet ist `surface` ein Cylinder, Torus, Sphere, Plane oder Cone und `symmetry` gesetzt; nicht gefaltet ist `surface` eine BlendSurface, `symmetry` leer und `normal_reversed` false. Hergestellt von [`Surface::blend`](#surfaceblend) bzw. `new`. Die Geometrie weiß nach dem Falten nicht mehr, dass die Fläche eine Verrundung ist; das steht am Face. Modul Geometrie.

**Größe:** 352 B (128 B + 1 B, gepolstert auf 8 B, + 112 B + 8 B + 2 × 48 B)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `surface` | [Surface](#surface_1) | 128 B | Gefaltet: Cylinder, Torus, Sphere, Plane oder Cone; sonst eine BlendSurface. |
| `normal_reversed` | bool | 1 B | Die Normale von `surface` zeigt gegen die Normale des Blends (von der Mitte des Querschnitts weg). |
| `symmetry` | [Symmetry](#symmetry)? | 112 B | Gefaltet: die Symmetrie; leer bei einer BlendSurface. |
| `t_ref` | f64 | 8 B | Gefaltet: Parameter der Kante des Querschnitts, aus dem gefaltet wurde (t0). |
| `contact_ref` | [ContactPoint](#contactpoint)[2] | 96 B (2 × 48 B) | Gefaltet: die Kontaktpunkte links und rechts bei `t_ref`, indiziert mit [`SupportSide`](#supportside). |

**Methoden:** [contact](#blendedcontact) · [cross](#blendedcross) · [new](#blendednew)

### Blended::contact

```
def contact(SupportSide side, f64 u0, f64 u1) -> ContactCurve
```

**Eingabe:**

- `side` ([SupportSide](#supportside)): Welcher Träger.
- `u0` (f64): Anfang des Bereichs im Parameter der Kante.
- `u1` (f64): Ende des Bereichs.

**Ausgabe:** [ContactCurve](#contactcurve): Kontaktkurve im Raum, auf dem Blend und auf dem Träger.

Gefaltet: die Bahn von `contact_ref[side]` unter `symmetry.motion(t − t_ref)`, eine Line bzw. ein Circle um die Achse; auf `surface` die Isolinie, auf die das v des Kontaktpunkts nach der Tabelle fällt; auf dem Träger die Isolinie durch sein (u, v), auf einer Plane die Line2 bzw. der Circle2 in den Koordinaten ihres Frames. Alle exakt und über [u0, u1] hinaus definiert, `deviation` 0.

Sonst: eine SurfaceCurve auf der BlendSurface mit `contact_pcurve(side, u0, u1)` und auf dem Träger ein Fit mit `FIT_ACCURACY` durch die (u, v) aus `contact`, mit demselben Parameter.

**Ruft auf:** [Symmetry::motion](#symmetrymotion), [BlendSurface::contact\_pcurve](#blendsurfacecontact_pcurve), [BlendSurface::contact](#blendsurfacecontact), [LeastSquares::solve](#leastsquaressolve)

### Blended::cross

```
def cross(f64 u) -> PCurve
```

**Eingabe:**

- `u` (f64): Parameter der Kante.

**Ausgabe:** [PCurve](#pcurve_1): Querkurve bei u auf `surface`, mit v des Blends als Parameter.

Liefert die Querkurve bei u als PCurve auf `surface` mit v des Blends als Parameter: gefaltet die Isolinie nach der Tabelle des Ergebnisses, sonst die Line2 u = const der BlendSurface. Die Curve dazu liefert [`PCurve.on`](#pcurveon). Eine Querkurve zwischen gefaltetem und ungefaltetem Nachbarn hat so auf beiden Seiten denselben Parameter.

**Ruft auf:** nichts, was die Architektur nennt

### Blended::new

```
def new(BlendSurface surface) -> Blended
```

**Eingabe:**

- `surface` ([BlendSurface](#blendsurface)): Die nicht gefaltete Fläche.

**Ausgabe:** [Blended](#blended): Nicht gefaltetes Ergebnis.

Verpackt eine nicht gefaltete BlendSurface: `normal_reversed` false, `symmetry` leer.

**Ruft auf:** nichts, was die Architektur nennt

## BlendFits

*class* `BlendFits` · Modul `Geometrie` · Quelle: geometrie.md

Die Stücke des Fits einer BlendSurface im Raum ihrer Definition, in zwei Ketten ab [t0, t1], geteilt mit transformierten Kopien. Für gefaltete Blends nie gebaut. Invarianten: das erste Stück von `ahead` überdeckt [t0, t1], jedes weitere die Länge t1 − t0, jedes C2 an seinen Vorgänger, das erste von `behind` C2 an das erste von `ahead`; jedes Stück hängt nur von der Definition und seinem Vorgänger ab. Hergestellt von [`BlendSurface::build_fit`](#blendsurfacebuild_fit) über [`ChainCache`](#chaincache). Modul Geometrie.

**Größe:** 2 × Größe von `ChainCache<SectionFit>`; Heap: einige KB je Stück

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `ahead` | [ChainCache](#chaincache)&lt;[SectionFit](#sectionfit)&gt; | wie [`ChainCache`](#chaincache); Heap: Stücke | Stücke in Richtung wachsender u. |
| `behind` | [ChainCache](#chaincache)&lt;[SectionFit](#sectionfit)&gt; | wie [`ChainCache`](#chaincache); Heap: Stücke | Stücke in Richtung fallender u. |

## BlendSection

*enum* `BlendSection` · Modul `Geometrie` · Quelle: geometrie.md

Art und Verläufe des Querschnitts eines Blends, geteilt mit `Face.blend` in der Topologie. Ein Querschnitt gilt für eine Kette von Kanten; jede Kante bekommt mit `restricted` ihren Anteil. Variabler Radius ist kein Sonderfall: Nur [`Law`](#law) unterscheidet konstant und variabel. Modul Geometrie.

**Größe:** 72 B (größte Variante 64 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Circular` | [Law](#law) radius | 32 B | Rolling Ball: Kreisbogen, tangential an beide Träger. |
| `Chamfer` | [Law](#law) left, [Law](#law) right | 64 B | Gerade zwischen den Kontaktpunkten in den Abständen left und right von der Kante, eine Regelfläche. |
| `Conic` | [Law](#law) radius, [Law](#law) rho | 64 B | Kegelschnitt durch dieselben Kontaktpunkte wie Circular; rho steuert die Fülle. |
| `Curvature` | – | 0 B (nur Tag) | G2 zu beiden Trägern, offen. |

**Methoden:** [restricted](#blendsectionrestricted)

### BlendSection::restricted

```
def restricted(f64 f0, f64 f1) -> Shared<BlendSection>
```

**Eingabe:**

- `f0` (f64): Anfang des Anteils an der Länge der Kette.
- `f1` (f64): Ende des Anteils.

**Ausgabe:** Shared&lt;[BlendSection](#blendsection)&gt;: Querschnitt für den Anteil [f0, f1].

Liefert den Anteil [f0, f1] der Kette als eigenen Querschnitt derselben Art, jeder Verlauf mit [`Law::restricted`](#lawrestricted) auf den Anteil beschränkt.

**Ruft auf:** [Law::restricted](#lawrestricted)

## BlendSupport

*enum* `BlendSupport` · Modul `Geometrie` · Quelle: geometrie.md

Ein Träger einer BlendSurface: meist eine Nachbarfläche der Kante, an einer Klippenkante eine Kante. Trägt die Seite der Mitte des Querschnitts in der Surface selbst, weil `exact`, Fit und `check_geometry` ohne Topologie auswerten; kostet ein Byte pro Träger. Invariante: `center` ist über den ganzen Bereich der BlendSurface konstant, auch über [t0, t1] hinaus; hergestellt von der Operation, die jede Edge an ihren Auslaufpunkten teilt und bei jedem Trägerwechsel ein neues Stück anlegt. Modul Geometrie.

**Größe:** 144 B (größte Variante 136 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Surface` | [Surface](#surface_1) surface, [NormalSide](#normalside) center | 136 B | Der Querschnitt berührt die Fläche tangential; `center` ist die Seite relativ zur Normale von surface, auf der die Mitte liegt. |
| `Curve` | [Curve](#curve_1) curve, [Turn](#turn) center | 136 B | Klippenkante: Der Querschnitt berührt die Kurve, die Kugel rollt an ihr entlang; `center` ist der Drehsinn von der Normale n des anderen Trägers zur Richtung vom Fußpunkt P zur Mitte M um die Tangente T, `Positive` bei (n × (M − P)) · T > 0. |

## BlendSurface

*class* `BlendSurface` · Modul `Geometrie` · Quelle: geometrie.md

Prozedurale, exakte Fläche einer Verrundung oder Fase zwischen zwei Trägern ([`BlendSupport`](#blendsupport)), definiert durch die verrundete Kante: Zu jedem Parameter t der Kante gehört ein Querschnitt in der Ebene senkrecht zur Kante, dessen Größe der Verlauf ([`Law`](#law)) vorgibt; beim kreisförmigen Querschnitt die Einhüllende der Kugeln mit Radius r(t), die beide Träger berühren, mit der Mitte auf den Seiten `center` beider Träger (Kanalfläche). u ist der Parameter der Kante, v die Lage auf dem Querschnitt unabhängig von den Kontaktpunkten (v = 0 am Schulterpunkt; Kreis: Winkel, Chamfer: Abstand, Conic: Bézier-Parameter minus ½), die Fläche reicht deshalb über die Kontaktkurven hinaus und bleibt am Auslauf regulär. v wächst in Richtung e × T, `right` ist der Träger auf dieser Seite, die Normale zeigt von der Mitte weg zur Kante hin. Ausgewertet wird über einen Fit der Kurven des Querschnitts über u ([`BlendFits`](#blendfits)), in v in geschlossener Form; Fehler höchstens `FIT_ACCURACY`. Invarianten: unveränderlich, für jedes t in [t0, t1] gibt es einen Querschnitt (außer am Auslauf), `center` beider Träger ist über den ganzen Bereich konstant; hergestellt von `new` und von der Operation, die an Auslaufpunkten und Trägerwechseln teilt. Analytische Fälle faltet [`Surface::blend`](#surfaceblend). Modul Geometrie.

**Größe:** 544 B (2 × 144 B + 8 B + 128 B + 2 × 8 B + 8 B + 96 B); Heap: [`BlendSection`](#blendsection) geteilt, [`BlendFits`](#blendfits) geteilt, einige KB je Stück des Fits

**Implementiert:** [SurfaceEval](#surfaceeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `left` | [BlendSupport](#blendsupport) | 144 B | Linker Träger, geteilt; der Träger auf der Seite fallender v. |
| `right` | [BlendSupport](#blendsupport) | 144 B | Rechter Träger, auf der Seite wachsender v (Richtung e × T). |
| `section` | Shared&lt;[BlendSection](#blendsection)&gt; | 8 B + Heap: 16 B + 72 B | Art und Verläufe des Querschnitts, geteilt mit `Face.blend`. |
| `edge` | [Curve](#curve_1) | 128 B | Die verrundete Kante, geteilt; legt fest, welcher Querschnitt zu welchem t gehört. |
| `t0` | f64 | 8 B | Anfang der verrundeten Edge auf `edge`, Bezug für den Anteil der Bogenlänge der Verläufe. |
| `t1` | f64 | 8 B | Ende der verrundeten Edge; die Fläche reicht darüber hinaus, so weit `domain`. |
| `fits` | Shared&lt;[BlendFits](#blendfits)&gt; | 8 B + Heap: 16 B + Größe von [`BlendFits`](#blendfits) | NURBS-Näherung der Kurven des Querschnitts in Stücken, geteilt mit transformierten Kopien. |
| `placement` | [Transform](#transform) | 96 B | Starre Bewegung vom Raum der Definition (left, right, edge) in die World; Identität, außer nach `transformed`. |

**Methoden:** [box](#blendsurfacebox) · [build\_fit](#blendsurfacebuild_fit) · [contact](#blendsurfacecontact) · [contact\_pcurve](#blendsurfacecontact_pcurve) · [derivatives](#blendsurfacederivatives) · [eval](#blendsurfaceeval) · [exact](#blendsurfaceexact) · [new](#blendsurfacenew) · [normal](#blendsurfacenormal) · [normal\_cone](#blendsurfacenormal_cone) · [periods](#blendsurfaceperiods) · [spans](#blendsurfacespans) · [transformed](#blendsurfacetransformed)

### BlendSurface::box

*nur im Text beschrieben*

```
def box(Box2 region) -> Box3
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** [Box3](#box3): Harte Box der gefitteten Fläche.

Vereinigt die Boxen der Bernstein-Stücke über `region` je Span in u und Stück in v (`Circular` rational vom Grad (3, 2) mit an den Vierteln der Periode geteiltem v, `Chamfer` Grad (3, 1), `Conic` homogen Grad (3, 2)), berechnet mit den Funktionen der NURBS auf vorab angelegten Puffern ohne Allokation, mit `placement` wie bei der IntersectionCurve. Ein unbeschränkter Bereich ergibt eine unbeschränkte Box.

**Ruft auf:** [Box3::union](#box3union), [Transform::apply\_point](#transformapply_point)

### BlendSurface::build\_fit

```
def build_fit(SectionFit? previous) -> SectionFit?
```

**Eingabe:**

- `previous` ([SectionFit](#sectionfit)?): Vorgänger in der Kette; leer beim ersten Stück.

**Ausgabe:** [SectionFit](#sectionfit)?: Das nächste Stück des Fits, leer wo `domain` in u endet.

Baut das nächste Stück der Kette `fits`: die Kurven des Querschnitts in u (Circular M, X, Y; Chamfer M, X; Conic L, H, R und das Gewicht w) durch die exakten Querschnitte, adaptiv wie der Fit einer Kurve (Startknoten, kleinste Quadrate, Fehler an `FIT_SAMPLES_PER_SPAN` Stellen je Span, Halbieren über `FIT_ACCURACY`, Abbruch über `FIT_MAX_SPANS`), mit Lage, erster und zweiter Ableitung am Anfang gleich denen von `previous` (C2). Ein nicht positiver Kontrollwert von w gilt wie ein zu großer Fehler.

Das erste Stück überdeckt [t0, t1], jedes weitere die Länge t1 − t0. Leer, wo `domain` in u endet. Wird als Callback an [`ChainCache::get`](#chaincacheget) übergeben.

**Ruft auf:** [BlendSurface::exact](#blendsurfaceexact), [LeastSquares::solve](#leastsquaressolve), [NurbsCurve::new](#nurbscurvenew)

### BlendSurface::contact

```
def contact(f64 u, SupportSide side) -> ContactPoint
```

**Eingabe:**

- `u` (f64): Parameter der Kante.
- `side` ([SupportSide](#supportside)): Welcher Träger.

**Ausgabe:** [ContactPoint](#contactpoint): Kontaktpunkt im Raum, auf dem Träger und auf dem Blend.

Liefert den Kontaktpunkt mit `left` bzw. `right` bei u: im Raum, als (u, v) auf dem Träger und als v auf dem Blend; im Raum der Definition gerechnet, das Ergebnis mit `placement`. Grundlage der PCurves der Kontaktkurve.

**Ruft auf:** [BlendSurface::exact](#blendsurfaceexact), [Transform::apply\_point](#transformapply_point)

### BlendSurface::contact\_pcurve

```
def contact_pcurve(SupportSide side, f64 u0, f64 u1) -> PCurve
```

**Eingabe:**

- `side` ([SupportSide](#supportside)): Welcher Träger.
- `u0` (f64): Anfang des Bereichs in u.
- `u1` (f64): Ende des Bereichs in u.

**Ausgabe:** [PCurve](#pcurve_1): Die Kontaktkurve v_side(u) als Nurbs2 im Parameterraum des Blends.

Fittet v_side(u) über [u0, u1] als `Nurbs2` mit dem Parameter u durch die v aus `contact`. Der Bereich ist ein Parameter, weil die Fortsetzung eines Nurbs2 außerhalb seines Fits nicht mehr die Kontaktkurve ist. Das Face der Verrundung ist der Ausschnitt zwischen beiden Kontaktkurven.

**Ruft auf:** [BlendSurface::contact](#blendsurfacecontact), [LeastSquares::solve](#leastsquaressolve), [NurbsCurve2::new](#nurbscurve2new)

### BlendSurface::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 u, f64 v, usize order) -> SurfaceDerivatives
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.
- `order` (usize): Höchste Ordnung.

**Ausgabe:** [SurfaceDerivatives](#surfacederivatives): Ableitungen der gefitteten Fläche.

Nach u aus den Ableitungen der Kurven des Stücks (und von w), nach v in geschlossener Form (bei `Circular` die von cos und sin, bei `Conic` die einer rationalen Funktion in s), mit `placement` wie bei der IntersectionCurve.

**Ruft auf:** [ChainCache::get](#chaincacheget), [CurveEval::derivatives](#curveevalderivatives), [Transform::apply\_point](#transformapply_point), [Transform::apply\_vector](#transformapply_vector)

### BlendSurface::eval

```
def eval(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): Punkt der gefitteten Fläche.

Wertet die Kurven des Stücks des Fits, das u enthält (auf der Grenze das näher an [t0, t1]), bei u aus und den Querschnitt in v in geschlossener Form: `Circular` S = M + cos v · X + sin v · Y, `Chamfer` S = M + v · X, `Conic` als rationaler quadratischer Bézier in s = v + ½. Das Ergebnis mit `placement` in die World. Fehlende Stücke werden mit `build_fit` gebaut.

Kosten: nach dem ersten Zugriff so viel wie ein NURBS.

**Ruft auf:** [ChainCache::get](#chaincacheget), [BlendSurface::build\_fit](#blendsurfacebuild_fit), [CurveEval::eval](#curveevaleval), [Transform::apply\_point](#transformapply_point)

### BlendSurface::exact

```
def exact(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): Exakter Punkt der Blend-Fläche.

Löst mit dem Solver der Numerik vier Unbekannte, (u, v) auf `left` und auf `right`, aus vier Gleichungen: Kontaktpunkt plus σ · Radius · Normale ergibt auf beiden Seiten dieselbe Mitte (σ = 1 bei `center` `Positive`, −1 bei `Negative`), und die Mitte liegt in der Ebene senkrecht zur Kante bei u. Die Vorzeichen wählen eine der vier Lösungen unabhängig vom Startwert. Bei einem Träger Curve eine Unbekannte weniger, die Lösung mit dem Drehsinn aus [`Turn`](#turn).

Die Ableitung der Mitte nach u folgt nach dem Satz über implizite Funktionen aus dx/du = −F_x⁻¹ · F_u und legt die Ebene des Querschnitts fest; dann der Punkt bei v. Am Auslauf, wo das System singulär ist, gilt die geschlossene Form der Mitte. Gerechnet im Raum der Definition, Ergebnis mit `placement`.

Für Prüfungen (z. B. `check_geometry`) und zum Bauen des Fits; je exaktem Punkt eine Quadratur für die Bogenlänge der Kante.

**Ruft auf:** [Newton::solve](#newtonsolve), [SurfaceEval::derivatives](#surfaceevalderivatives), [SurfaceEval::normal](#surfaceevalnormal), [CurveEval::derivatives](#curveevalderivatives), [CurveEval::length](#curveevallength), [Law::at](#lawat), [Transform::apply\_point](#transformapply_point)

### BlendSurface::new

```
def new(BlendSupport left, BlendSupport right, Shared<BlendSection> section, Curve edge, f64 t0, f64 t1) -> Result<BlendSurface, BlendSurfaceError>
```

**Eingabe:**

- `left` ([BlendSupport](#blendsupport)): Linker Träger.
- `right` ([BlendSupport](#blendsupport)): Rechter Träger.
- `section` (Shared&lt;[BlendSection](#blendsection)&gt;): Querschnitt.
- `edge` ([Curve](#curve_1)): Verrundete Kante.
- `t0` (f64): Anfang der Edge auf `edge`.
- `t1` (f64): Ende der Edge auf `edge`.

**Ausgabe:** Result&lt;[BlendSurface](#blendsurface), [BlendSurfaceError](#blendsurfaceerror)&gt;: Die BlendSurface oder die Stelle ohne Querschnitt.

Prüft, dass es für jedes t in [t0, t1] einen Querschnitt gibt, der beide Träger berührt, mit der Mitte auf den Seiten `center` beider Träger. Ausnahme ist ein Auslauf: An t0 oder t1 dürfen die Träger tangential sein, der Querschnitt ist dort der Grenzwert mit der Mitte S + r · n in geschlossener Form, nur bei `Circular`.

Vorbedingung: höchstens einer von `left` und `right` ist ein Träger [`Curve`](#curve_1). Scheitert mit `BlendSurfaceError::NoSection`, wenn sich der Radius schneller ändert, als die Mitte wandert, die Kante stärker gekrümmt ist als der Radius oder bei einem Träger Curve die beiden Lösungen zusammenfallen; ungültige Blends werden nicht gebaut. Außerhalb von [t0, t1] endet `domain` in u bei `NoSection`, am Ende der Kante oder wo ein Kontaktpunkt den Bereich seines Trägers verlässt.

**Ruft auf:** [BlendSurface::exact](#blendsurfaceexact), [Law::at](#lawat)

### BlendSurface::normal

*nur im Text beschrieben*

```
def normal(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): Einheitsnormale der gefitteten Fläche.

Normiert S_u × S_v aus diesen Ableitungen, mit `placement.apply_normal`, bei `placement.mirror?` negiert.

**Ruft auf:** [BlendSurface::derivatives](#blendsurfacederivatives), [Vec3::cross](#vec3cross), [Vec3::normalized](#vec3normalized), [Transform::apply\_normal](#transformapply_normal), [Transform::mirror?](#transformmirror)

### BlendSurface::normal\_cone

*nur im Text beschrieben*

```
def normal_cone(Box2 region) -> NormalCone
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** [NormalCone](#normalcone): Harter Kegel der gefitteten Fläche.

Vereinigt die Kegel der Bernstein-Stücke über `region` in fester Reihenfolge, Achse mit `placement.apply_normal`, bei Spiegelung negiert. Verworfen ist der Kegel aus den exakten Normalen, weil er für eine Fläche gälte, die niemand auswertet.

**Ruft auf:** [NormalBuffer::cone](#normalbuffercone), [NormalCone::merged](#normalconemerged), [Transform::apply\_normal](#transformapply_normal)

### BlendSurface::periods

*nur im Text beschrieben*

```
def periods -> (f64?, f64?)
```

**Eingabe:** keine

**Ausgabe:** (f64?, f64?): Perioden in u und v.

In u die Periode der Kante, wenn sie geschlossen ist und [t0, t1] eine Periode umfasst, sonst leer; in v 2π bei `Circular`, sonst leer.

**Ruft auf:** [CurveEval::period](#curveevalperiod)

### BlendSurface::spans

*nur im Text beschrieben*

```
def spans(Box2 region) -> (f64[], f64[])
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** (f64[], f64[]): Spans in u und v.

In u die Knoten der Stücke in `region` mit ihren Grenzen; in v bei `Circular` die Viertel der Periode, sonst der ganze Bereich.

**Ruft auf:** nichts, was die Architektur nennt

### BlendSurface::transformed

*nur im Text beschrieben*

```
def transformed(Transform t) -> Surface
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung.

**Ausgabe:** [Surface](#surface_1): Dieselbe BlendSurface mit erweiterter `placement`.

Behält left, right, section, edge, t0, t1 und `fits` und setzt `placement.then(t)`; die Seiten `center` ändern sich nicht. Wer Träger oder Kante im Raum der World braucht, nimmt sie mit `transformed(placement)`.

**Ruft auf:** [Transform::then](#transformthen)

## BlendSurfaceError

*enum* `BlendSurfaceError` · Modul `Geometrie` · Quelle: geometrie.md

Scheitern von [`BlendSurface::new`](#blendsurfacenew) und [`Surface::blend`](#surfaceblend). Die Operation macht daraus `BlendError.TooBig`. Modul Geometrie.

**Größe:** 16 B (8 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `NoSection` | f64 t | 8 B | Bei t gibt es keinen Querschnitt, der beide Träger berührt. |

## Circle

*value class* `Circle` · Modul `Geometrie` · Quelle: geometrie.md

Analytischer Kreis im Raum: C(t) = o + radius · r(t), C′ = radius · r′(t), Periode 2π, Länge radius · (t1 − t0). Box exakt aus den Extremen je Achse, Tangentenkegel mit Achse r′(t_m) und halbem Winkel (t1 − t0) / 2, ab π/2 die Achse z mit π/2, jeweils um die Winkelauflösung vergrößert; Spans die Viertel der Periode. Invariante: `radius` > 0. Modul Geometrie.

**Größe:** 112 B

**Implementiert:** [CurveEval](#curveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `frame` | [Frame](#frame) | 104 B | Lage: Mittelpunkt, Ebene (x, y) und Achse z; t ist der Winkel von x nach y. |
| `radius` | f64 | 8 B | Radius, > 0. |

## Circle2

*value class* `Circle2` · Modul `Geometrie` · Quelle: geometrie.md

Analytischer Kreis in (u, v): c(t) = o + radius · (cos t · x + sin t · y) mit dem Frame2, Periode 2π, Spans die Viertel der Periode. Über ein linkshändiges [`Frame2`](#frame2) läuft er auch im Uhrzeigersinn. Modul Geometrie.

**Größe:** 56 B

**Implementiert:** [PCurveEval](#pcurveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `frame` | [Frame2](#frame2) | 48 B | Mittelpunkt und Achsen in (u, v), auch linkshändig. |
| `radius` | f64 | 8 B | Radius in (u, v). |

## Cone

*value class* `Cone` · Modul `Geometrie` · Quelle: geometrie.md

Analytischer Kreiskegel: S(u, v) = o + ρ(v) · r(u) + v · cos α · z mit ρ(v) = `radius` + v · sin α, Normale σ · (cos α · r(u) − sin α · z). u ist der Winkel, v die Bogenlänge entlang der Mantellinie; Perioden (2π, leer), Bereich v > −radius / sin α, an der Spitze `Pole`, wo die Normale der Mantellinie als Grenzwert gilt. Box aus den Bögen an v0 und v1, Normalenkegel um die Normale bei u_m, ab u1 − u0 ≥ π Achse −σ · z mit π/2 − α. Abstand σ · ((ρ_p − radius) · cos α − h · sin α), nur gültig für Punkte, deren Fußpunkt auf der Hälfte bis zur Spitze liegt. Invarianten: `radius` ≥ 0 bei v = 0, 0 < α < π/2, hergestellt vom Erzeuger. Modul Geometrie.

**Größe:** 120 B

**Implementiert:** [SurfaceEval](#surfaceeval), [AnalyticSurface](#analyticsurface)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `frame` | [Frame](#frame) | 104 B | Lage im Raum; u und v hängen am Frame, deshalb behält die Fläche unter `transformed` ihre Parametrisierung. |
| `radius` | f64 | 8 B | Radius des Breitenkreises bei v = 0, ≥ 0. |
| `half_angle` | f64 | 8 B | Halber Öffnungswinkel α, 0 < α < π/2. |

## ContactCurve

*class* `ContactCurve` · Modul `Geometrie` · Quelle: geometrie.md

Eine Kontaktkurve eines Blend-Stücks mit einem Träger in drei Darstellungen mit demselben Parameter (dem der Kante), Ergebnis von [`Blended::contact`](#blendedcontact). Invariante: `curve`, `on_blend` auf `Blended.surface` und `on_support` auf dem Träger weichen höchstens um `deviation` voneinander ab, gefaltet 0; hergestellt von [`Blended::contact`](#blendedcontact). Die Abweichung geht in die Toleranz der Kontakt-Edge ein. Modul Geometrie.

**Größe:** 280 B (128 B + 2 × 72 B + 8 B)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve_1) | 128 B | Im Raum, im Parameter der Kante: gefaltet Line bzw. Circle, sonst SurfaceCurve auf der BlendSurface. |
| `on_blend` | [PCurve](#pcurve_1) | 72 B | PCurve auf `Blended.surface`. |
| `on_support` | [PCurve](#pcurve_1) | 72 B | PCurve auf dem Träger. |
| `deviation` | f64 | 8 B | Größte Abweichung zwischen `curve` und den beiden PCurves: gefaltet 0, sonst die Fehler der Fits. |

## ContactPoint

*value class* `ContactPoint` · Modul `Geometrie` · Quelle: geometrie.md

Ein Kontaktpunkt einer BlendSurface mit einem Träger an einer Stelle u, in drei Darstellungen; Ergebnis von [`BlendSurface::contact`](#blendsurfacecontact) und Teil von [`Blended`](#blended). Invariante: alle drei Darstellungen bezeichnen denselben Punkt; hergestellt von `contact` bzw. vom Falten. Modul Geometrie.

**Größe:** 48 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `position` | [Vec3](#vec3) | 24 B | Punkt im Raum. |
| `uv` | [Vec2](#vec2) | 16 B | Parameter auf dem Träger; bei einem Träger Curve ist u der Parameter der Kurve und v = 0. |
| `v` | f64 | 8 B | Lage auf dem Querschnitt des Blends. |

## Curve

*enum* `Curve` · Modul `Geometrie` · Quelle: geometrie.md

Kurve im Raum, t → (x, y, z), als geschlossenes Enum mit Daten, gehört in der Topologie zur Edge. Jede Variante implementiert [`CurveEval`](#curveeval), das Enum gibt mit einem `match` an sie weiter. Invarianten wie bei [`Surface`](#surface_1): unendlich auf ihrem natürlichen Bereich (begrenzt erst durch `t0` und `t1` der Edge), unveränderlich, geteilt, G1, analytische Varianten kopiert, alle anderen als `Shared<T>`. Es gibt bewusst keine Parabel, Hyperbel, Helix, Trimmed oder Composite Curve: Sie sind IntersectionCurve, SurfaceCurve bzw. Ketten von Edges. Modul Geometrie.

**Größe:** 128 B (größte inline Variante Ellipse: 120 B, + 8 B Tag); Heap nur bei geteilten Varianten

**Implementiert:** [CurveEval](#curveeval)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Line` | [Line](#line) | 48 B | Gerade, analytisch, kopiert. |
| `Circle` | [Circle](#circle) | 112 B | Kreis, analytisch, kopiert. |
| `Ellipse` | [Ellipse](#ellipse) | 120 B | Ellipse, analytisch, kopiert. |
| `Nurbs` | Shared&lt;[NurbsCurve](#nurbscurve)&gt; | 8 B + Heap: 16 B + 88 B ([`NurbsCurve`](#nurbscurve)) plus Knoten und Kontrollpunkte je geteiltem Objekt | Rationale B-Spline-Kurve, geteilt. |
| `Intersection` | Shared&lt;[IntersectionCurve](#intersectioncurve)&gt; | 8 B + Heap: 16 B + 368 B je geteiltem Objekt | Prozedurale Schnittkurve zweier Surfaces, exakt, auch für Parabel und Hyperbel. |
| `OnSurface` | Shared&lt;[SurfaceCurve](#surfacecurve)&gt; | 8 B + Heap: 16 B + 200 B je geteiltem Objekt | Kurve auf Fläche, Surface ∘ PCurve, z. B. Helix oder Projektion. |
| `Offset` | Shared&lt;[OffsetCurve](#offsetcurve)&gt; | 8 B + Heap: 16 B + 160 B je geteiltem Objekt | Prozeduraler Offset einer ebenen Kurve in ihrer Ebene. |

## CurveDerivatives

*value class* `CurveDerivatives` · Modul `Geometrie` · Quelle: geometrie.md

Punkt und Ableitungen einer Curve an einer Stelle, Ergebnis von [`CurveEval::derivatives`](#curveevalderivatives), feste Größe ohne Allokation. Invariante: `values[k]` ist für k ≤ `order` die k-te Ableitung; hergestellt von der Implementierung von `derivatives`. Modul Geometrie.

**Größe:** 104 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `order` | usize | 8 B | Höchste enthaltene Ordnung. |
| `values` | [Vec3](#vec3)[MAX_DERIVATIVE_ORDER + 1] | 96 B (`MAX_DERIVATIVE_ORDER` + 1 = 4 × 24 B) | C, C′, C″, C‴ bis `order`. |

**Methoden:** [at](#curvederivativesat) · [curvature](#curvederivativescurvature)

### CurveDerivatives::at

```
def at(usize k) -> Vec3
```

**Eingabe:**

- `k` (usize): Ordnung der Ableitung.

**Ausgabe:** [Vec3](#vec3): Die k-te Ableitung.

Liest die k-te Ableitung. Vorbedingung: k ≤ `order`, sonst Bug.

**Ruft auf:** nichts, was die Architektur nennt

### CurveDerivatives::curvature

```
def curvature -> Vec3?
```

**Eingabe:** keine

**Ausgabe:** [Vec3](#vec3)?: Krümmungsvektor, leer wo C′ verschwindet.

Berechnet ab `order` 2 den Krümmungsvektor (C″ − (C″ · T) T) / |C′|² mit T = C′ / |C′|; leer, wo C′ verschwindet.

**Ruft auf:** [CurveDerivatives::at](#curvederivativesat), [Vec3::dot](#vec3dot), [Vec3::length](#vec3length)

## CurveDomain

*value class* `CurveDomain` · Modul `Geometrie` · Quelle: geometrie.md

Ergebnis von [`CurveEval::domain`](#curveevaldomain) und [`PCurveEval::domain`](#pcurveevaldomain): der Teil eines angefragten Parameterbereichs, in dem eine Kurve definiert und regulär ist, mit dem Grund an jedem Ende. Invarianten wie bei [`Domain`](#domain) (kanonisch, konservativ), hergestellt von den Implementierungen von `domain`. Modul Geometrie.

**Größe:** 24 B (2 × 8 B + 2 × 1 B, auf 8 B gerundet)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `t0` | f64 | 8 B | Anfang des definierten Bereichs. |
| `t1` | f64 | 8 B | Ende des definierten Bereichs. |
| `start` | [DomainLimit](#domainlimit)? | 1 B | Warum der Bereich bei `t0` endet; leer, wenn dort der angefragte Bereich endet. |
| `end` | [DomainLimit](#domainlimit)? | 1 B | Warum der Bereich bei `t1` endet; leer, wenn dort der angefragte Bereich endet. |

## CurveEval

*trait* `CurveEval` · Modul `Geometrie` · Quelle: geometrie.md

Gemeinsames Interface der Geometrie für alle Curve-Typen: Auswertung einer einzelnen Kurve im Raum in ihrem Parameter t. Implementiert von allen Varianten von [`Curve`](#curve_1) und vom Enum selbst. Versprochen wird wie bei [`SurfaceEval`](#surfaceeval): Ableitungen bis `MAX_DERIVATIVE_ORDER`, konservative und deterministische Box und Tangentenkegel, Spans, Bogenlänge und `transformed` mit derselben Parametrisierung. Vorbedingung jeder Methode mit Bereich: Er liegt in `domain`. Modul Geometrie.

**Implementiert von:** [Circle](#circle), [Curve](#curve_1), [Ellipse](#ellipse), [IntersectionCurve](#intersectioncurve), [Line](#line), [NurbsCurve](#nurbscurve), [OffsetCurve](#offsetcurve), [SurfaceCurve](#surfacecurve)

**Methoden:** [box](#curveevalbox) · [derivatives](#curveevalderivatives) · [domain](#curveevaldomain) · [eval](#curveevaleval) · [length](#curveevallength) · [period](#curveevalperiod) · [spans](#curveevalspans) · [tangent\_cone](#curveevaltangent_cone) · [transformed](#curveevaltransformed)

### CurveEval::box

```
def box(f64 t0, f64 t1) -> Box3
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [Box3](#box3): Box, die das Bild von [t0, t1] sicher enthält.

Box, die das Bild von [t0, t1] sicher enthält, konservativ und deterministisch wie bei [`SurfaceEval::box`](#surfaceevalbox).

**Ruft auf:** nichts, was die Architektur nennt

### CurveEval::derivatives

```
def derivatives(f64 t, usize order) -> CurveDerivatives
```

**Eingabe:**

- `t` (f64): Parameter der Kurve.
- `order` (usize): Höchste Ordnung der gewünschten Ableitungen.

**Ausgabe:** [CurveDerivatives](#curvederivatives): Punkt und Ableitungen bis `order`.

Liefert Punkt und Ableitungen bis `order` in einem Aufruf, mit den eigenen Formeln jedes Typs.

Vorbedingung: `order` ≤ `MAX_DERIVATIVE_ORDER`, bei [`OffsetCurve`](#offsetcurve) ≤ `MAX_DERIVATIVE_ORDER` − 1, bei [`SurfaceCurve`](#surfacecurve) höchstens so viel wie ihre Surface; sonst Bug.

**Ruft auf:** nichts, was die Architektur nennt

### CurveEval::domain

```
def domain(f64 t0, f64 t1) -> CurveDomain
```

**Eingabe:**

- `t0` (f64): Anfang des angefragten Bereichs.
- `t1` (f64): Ende des angefragten Bereichs.

**Ausgabe:** [CurveDomain](#curvedomain): Teil von [t0, t1], in dem die Kurve definiert und regulär ist, mit dem Grund an jedem Ende.

Liefert den Teil von [t0, t1], in dem die Kurve definiert und regulär ist, mit dem Grund an jedem Ende, an dem sie endet. Kanonisch und konservativ wie [`SurfaceEval::domain`](#surfaceevaldomain).

**Ruft auf:** nichts, was die Architektur nennt

### CurveEval::eval

```
def eval(f64 t) -> Vec3
```

**Eingabe:**

- `t` (f64): Parameter der Kurve.

**Ausgabe:** [Vec3](#vec3): Punkt C(t).

Wertet die Kurve bei t aus; definiert für alle t in `domain`.

**Ruft auf:** nichts, was die Architektur nennt

### CurveEval::length

```
def length(f64 t0, f64 t1) -> Result<f64, SolveError>
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Bogenlänge über [t0, t1].

Bogenlänge über [t0, t1]: in geschlossener Form, wo es eine gibt (Line, Circle), sonst mit der Quadratur der Numerik je Span, mit dem Ziel Parameterauflösung mal Länge der Sehnen. Deterministisch. Liefert z. B. den Anteil der Bogenlänge für die Verläufe eines Blends.

Scheitert mit [`SolveError`](#solveerror), wenn die Quadratur ihr Ziel nicht erreicht.

**Ruft auf:** [Quadrature::integrate](#quadratureintegrate), [CurveEval::spans](#curveevalspans)

### CurveEval::period

```
def period -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Periode einer geschlossenen Kurve, sonst leer.

Periode einer geschlossenen Kurve (Circle, Ellipse, periodische NURBS, geschlossene IntersectionCurve), sonst leer. Eine Ring-Edge hat `t1 = t0 + period`.

**Ruft auf:** nichts, was die Architektur nennt

### CurveEval::spans

```
def spans(f64 t0, f64 t1) -> f64[]
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** f64[]: Grenzen der Spans in [t0, t1], aufsteigend, mit t0 und t1.

Liefert die Grenzen der Spans in [t0, t1], aufsteigend, mit t0 und t1.

**Ruft auf:** nichts, was die Architektur nennt

### CurveEval::tangent\_cone

```
def tangent_cone(f64 t0, f64 t1) -> NormalCone
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [NormalCone](#normalcone): Kegel, der alle Richtungen von C′ über [t0, t1] sicher enthält.

Kegel, der alle Richtungen von C′ über [t0, t1] sicher enthält, konservativ und deterministisch. Gebraucht für die Normalenkegel von Extrusion und Revolution, deren Normalen aus den Tangenten ihres Profils folgen.

**Ruft auf:** nichts, was die Architektur nennt

### CurveEval::transformed

```
def transformed(Transform t) -> Curve
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung, auch mit Spiegelung.

**Ausgabe:** [Curve](#curve_1): Das Bild unter `t` mit derselben Parametrisierung.

Liefert das Bild unter `t` mit derselben Parametrisierung, wie [`SurfaceEval::transformed`](#surfaceevaltransformed). Vorbedingung: nur starre Bewegungen.

**Ruft auf:** [Transform::apply\_point](#transformapply_point)

## Cylinder

*value class* `Cylinder` · Modul `Geometrie` · Quelle: geometrie.md

Analytischer Kreiszylinder: S(u, v) = o + ρ · r(u) + v · z mit ρ = `radius` und r(u) = cos u · x + sin u · y, S_u = ρ · r′(u), S_v = z, Normale σ · r(u) (nach außen bei rechtshändigem Frame). u ist der Winkel, v die Bogenlänge entlang der Achse; Perioden (2π, leer), v unbeschränkt. Box aus den Bögen an v0 und v1, Normalenkegel um σ · r(u_m) mit halbem Winkel (u1 − u0) / 2, ab u1 − u0 ≥ π Achse z mit π/2; Spans in u die Viertel der Periode. Abstand σ · (ρ_p − radius), (u, v) = (atan2(b, a), h), nicht glatt auf der Achse. Invariante: `radius` > 0, hergestellt vom Erzeuger. Modul Geometrie.

**Größe:** 112 B

**Implementiert:** [SurfaceEval](#surfaceeval), [AnalyticSurface](#analyticsurface)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `frame` | [Frame](#frame) | 104 B | Lage im Raum; u und v hängen am Frame, deshalb behält die Fläche unter `transformed` ihre Parametrisierung. |
| `radius` | f64 | 8 B | Radius des Zylinders, > 0. |

## Domain

*value class* `Domain` · Modul `Geometrie` · Quelle: geometrie.md

Ergebnis von [`SurfaceEval::domain`](#surfaceevaldomain): der Bereich in (u, v), in dem eine Surface innerhalb des angefragten `within` definiert und regulär ist, mit dem Grund an jeder Seite, an der sie endet. Invarianten: kanonisch (Schnitt eines nur von der Definition abhängigen Bereichs mit `within`) und konservativ (nie größer als der wahre reguläre Bereich); ein leeres Limit heißt, dass dort `within` endet oder die Richtung periodisch ist. Hergestellt von den Implementierungen von `domain`. Modul Geometrie.

**Größe:** 40 B (32 B + 4 × 1 B, auf 8 B gerundet)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `box` | [Box2](#box2) | 32 B | Bereich, in dem die Surface definiert und regulär ist, innerhalb von `within`; Grenzen dürfen ±∞ sein. |
| `limits` | [DomainLimit](#domainlimit)?[4] | 4 B (4 × 1 B) | Je Seite in der Reihenfolge von [`SurfaceSide`](#surfaceside) der Grund, warum `box` dort endet; leer, wo `within` endet oder die Richtung periodisch ist. |

## DomainLimit

*enum* `DomainLimit` · Modul `Geometrie` · Quelle: geometrie.md

Der Grund, warum der Bereich einer Surface oder Curve an einer Seite endet; Grenzen gibt es nur, wo die Fläche selbst endet, sonst ist jede Geometrie unendlich. Zusammengesetzte Typen melden den Grund ihres Bestandteils, z. B. endet eine Extrusion eines NURBS-Profils mit dessen `Folds`. Ein endender Ast einer IntersectionCurve trägt ihn in `GuideChunk.limit`. Modul Geometrie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Pole` | – | 0 B (nur Tag) | Die Fläche läuft in einen Punkt zusammen: Spitze eines Cone, Pole einer Sphere, Achse einer Revolution, eines Apple oder Lemon, zu einem Punkt zusammengezogene Reihe von Kontrollpunkten eines NURBS. |
| `Folds` | – | 0 B (nur Tag) | Die Fortsetzung eines NURBS ist dahinter nicht mehr sicher regulär (regulärer Bereich). |
| `Focal` | – | 0 B (nur Tag) | Offset: Eine Hauptkrümmung der Basis erreicht 1 / distance. |
| `NoSection` | – | 0 B (nur Tag) | BlendSurface: Es gibt keinen Querschnitt mehr, der beide Träger auf den Seiten `center` berührt, die beiden Lösungen an einem Träger Curve fallen zusammen oder der Verlauf wird ≤ 0; beim Kegelschnitt in v jenseits der Kontaktpunkte. |
| `Singular` | – | 0 B (nur Tag) | IntersectionCurve: Der Ast läuft in einen Punkt, an dem die Normalen beider Surfaces parallel werden. |

## Ellipse

*value class* `Ellipse` · Modul `Geometrie` · Quelle: geometrie.md

Analytische Ellipse im Raum: C(t) = o + a cos t · x + b sin t · y, C′ = −a sin t · x + b cos t · y, Periode 2π, Länge per Quadratur. Box exakt aus den Extremen bei t = atan2(b · y_k, a · x_k) und t + π, Tangentenkegel aus dem monoton wachsenden Tangentenwinkel ψ(t), ab π/2 die Achse z mit π/2; Spans die Viertel der Periode. Analytisch, weil Skizzen sie liefern. Invariante: a ≥ b > 0. Modul Geometrie.

**Größe:** 120 B

**Implementiert:** [CurveEval](#curveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `frame` | [Frame](#frame) | 104 B | Lage: Mittelpunkt, große Achse x, kleine Achse y. |
| `major` | f64 | 8 B | Große Halbachse a. |
| `minor` | f64 | 8 B | Kleine Halbachse b, 0 < b ≤ a. |

## Ellipse2

*value class* `Ellipse2` · Modul `Geometrie` · Quelle: geometrie.md

Analytische Ellipse in (u, v): c(t) = o + a cos t · x + b sin t · y mit dem Frame2, Periode 2π, Spans die Viertel der Periode. Modul Geometrie.

**Größe:** 64 B

**Implementiert:** [PCurveEval](#pcurveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `frame` | [Frame2](#frame2) | 48 B | Mittelpunkt und Achsen in (u, v). |
| `major` | f64 | 8 B | Große Halbachse a. |
| `minor` | f64 | 8 B | Kleine Halbachse b. |

## ExtrusionSurface

*class* `ExtrusionSurface` · Modul `Geometrie` · Quelle: geometrie.md

Prozedurale Extrusion S(u, v) = profile(u) + v · direction eines beliebigen Profils mit Tangentenkegel, auch prozedural (IntersectionCurve, OffsetCurve), aber keiner SurfaceCurve. Ein eigener Typ, weil Profile, die keine NURBS sind, sonst nur angenähert wären, und weil Algorithmen zu 2D-Problemen werden (Schnitt mit einer Ebene ist das verschobene Profil). Extrusion einer Linie bzw. eines senkrechten Kreises wird stattdessen Plane bzw. Cylinder. Bereich: in u der des Profils, in v unbeschränkt. Invarianten: `direction` ist ein Einheitsvektor, profile′ × direction ≠ 0 überall in `domain` des Profils; hergestellt vom Erzeuger (Vorbedingung von `new`). Modul Geometrie.

**Größe:** 152 B (128 B + 24 B)

**Implementiert:** [SurfaceEval](#surfaceeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `profile` | [Curve](#curve_1) | 128 B | Das Profil, geteilt; keine SurfaceCurve. |
| `direction` | [Vec3](#vec3) | 24 B | Richtung der Extrusion, Einheitsvektor; v ist die Bogenlänge entlang ihr. |

**Methoden:** [box](#extrusionsurfacebox) · [derivatives](#extrusionsurfacederivatives) · [eval](#extrusionsurfaceeval) · [new](#extrusionsurfacenew) · [normal](#extrusionsurfacenormal) · [normal\_cone](#extrusionsurfacenormal_cone) · [periods](#extrusionsurfaceperiods) · [spans](#extrusionsurfacespans) · [transformed](#extrusionsurfacetransformed)

### ExtrusionSurface::box

*nur im Text beschrieben*

```
def box(Box2 region) -> Box3
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich [u0, u1] × [v0, v1].

**Ausgabe:** [Box3](#box3): Minkowski-Summe der Profilbox mit der Strecke.

Mit B = `profile.box(u0, u1)` je Koordinate k [B.min_k + min(v0 d_k, v1 d_k), B.max_k + max(v0 d_k, v1 d_k)]: die Minkowski-Summe der Box mit der Strecke von v0 · d bis v1 · d, exakt für die Box des Profils. Kosten: die des Profils plus O(1).

**Ruft auf:** [CurveEval::box](#curveevalbox)

### ExtrusionSurface::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 u, f64 v, usize order) -> SurfaceDerivatives
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.
- `order` (usize): Höchste Ordnung.

**Ausgabe:** [SurfaceDerivatives](#surfacederivatives): Ableitungen der Extrusion.

Die i-te Ableitung nach u ist C^(i)(u) für i ≥ 1, die erste nach v ist d, alle gemischten und höheren nach v sind null; ein Aufruf `profile.derivatives(u, order)`.

**Ruft auf:** [CurveEval::derivatives](#curveevalderivatives)

### ExtrusionSurface::eval

```
def eval(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): profile(u) + v · direction.

Wertet das Profil bei u aus und addiert v · direction.

**Ruft auf:** [CurveEval::eval](#curveevaleval)

### ExtrusionSurface::new

```
def new(Curve profile, Vec3 direction) -> ExtrusionSurface
```

**Eingabe:**

- `profile` ([Curve](#curve_1)): Profil.
- `direction` ([Vec3](#vec3)): Einheitsrichtung.

**Ausgabe:** [ExtrusionSurface](#extrusionsurface): Die Extrusion.

Baut die Extrusion ohne Prüfung. Vorbedingung: profile′ × direction ≠ 0 überall in `domain` des Profils, die Fläche ist also regulär; die Erzeuger erfüllen sie, weil sie ebene Profile entlang einer Richtung außerhalb ihrer Ebene extrudieren (Extrude scheitert sonst mit `TooShort`).

**Ruft auf:** nichts, was die Architektur nennt

### ExtrusionSurface::normal

*nur im Text beschrieben*

```
def normal(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): (C′ × d) / |C′ × d|.

Normiert C′ × d.

**Ruft auf:** [CurveEval::derivatives](#curveevalderivatives), [Vec3::cross](#vec3cross), [Vec3::normalized](#vec3normalized)

### ExtrusionSurface::normal\_cone

*nur im Text beschrieben*

```
def normal_cone(Box2 region) -> NormalCone
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** [NormalCone](#normalcone): Kegel der Normalen.

Die Normale C′ × d hängt nur von der Komponente von C′ senkrecht zu d ab und ist diese um 90° um d gedreht: c = `profile.tangent_cone(u0, u1).projected(d)`, Achse c.axis × d, halber Winkel der von c. Enthält ein großer Bereich d, ist der Kegel π, und die Unterteilung der Startpunkte halbiert ihn.

**Ruft auf:** [CurveEval::tangent\_cone](#curveevaltangent_cone), [NormalCone::projected](#normalconeprojected), [Vec3::cross](#vec3cross)

### ExtrusionSurface::periods

*nur im Text beschrieben*

```
def periods -> (f64?, f64?)
```

**Eingabe:** keine

**Ausgabe:** (f64?, f64?): (`profile.period`, leer).

Liefert (`profile.period`, leer).

**Ruft auf:** [CurveEval::period](#curveevalperiod)

### ExtrusionSurface::spans

*nur im Text beschrieben*

```
def spans(Box2 region) -> (f64[], f64[])
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** (f64[], f64[]): Spans des Profils in u, ein Span in v.

Liefert (`profile.spans(u0, u1)`, [v0, v1]): in v ein Span wie bei einer Plane.

**Ruft auf:** [CurveEval::spans](#curveevalspans)

### ExtrusionSurface::transformed

*nur im Text beschrieben*

```
def transformed(Transform t) -> Surface
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung.

**Ausgabe:** [Surface](#surface_1): Extrusion des transformierten Profils.

Liefert die Extrusion von `profile.transformed(t)` entlang `t.apply_vector(d)`.

**Ruft auf:** [CurveEval::transformed](#curveevaltransformed), [Transform::apply\_vector](#transformapply_vector)

## Frame

*value class* `Frame` · Modul `Geometrie` · Quelle: geometrie.md

Koordinatensystem, das die Lage der analytischen Typen und der RevolutionSurface im Raum trägt. Alle drei Achsen werden gespeichert, nicht aus zweien berechnet: So hat ein transformiertes Frame genau die Bits der Transformation, und eine gespiegelte Fläche behält ihre Parametrisierung; dafür darf ein Frame linkshändig sein. In den Formeln der Flächen ist σ = 1, bei `mirrored` σ = −1. Invarianten: x, y, z sind paarweise senkrechte Einheitsvektoren, und `mirrored` gilt genau dann, wenn z = −(x × y); hergestellt von `new` (rechtshändig) und `transformed` (schaltet `mirrored` bei Spiegelung um). Modul Geometrie.

**Größe:** 104 B (4 × 24 B + 1 B, auf 8 B gerundet)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `origin` | [Vec3](#vec3) | 24 B | Ursprung des Koordinatensystems, z. B. Mittelpunkt oder Punkt auf der Achse. |
| `x` | [Vec3](#vec3) | 24 B | Erste Achse, Einheitsvektor, Bezugsrichtung des Winkels u bzw. t. |
| `y` | [Vec3](#vec3) | 24 B | Zweite Achse, Einheitsvektor senkrecht zu x. |
| `z` | [Vec3](#vec3) | 24 B | Dritte Achse, Einheitsvektor, bei Rotationsflächen die Achse. |
| `mirrored` | bool | 1 B | Linkshändig nach einer Spiegelung, z = −(x × y); kehrt über σ die Normale um. |

**Methoden:** [local](#framelocal) · [new](#framenew) · [transformed](#frametransformed)

### Frame::local

```
def local(Vec3 p) -> Vec3
```

**Eingabe:**

- `p` ([Vec3](#vec3)): Punkt im Raum.

**Ausgabe:** [Vec3](#vec3): Koordinaten von p in diesem Frame.

Liefert die Koordinaten ((p − origin) · x, (p − origin) · y, (p − origin) · z), z. B. als (a, b, h) für Abstand und Umkehrung der analytischen Flächen.

**Ruft auf:** [Vec3::-](#vec3-), [Vec3::dot](#vec3dot)

### Frame::new

```
def new(Vec3 origin, Vec3 z, Vec3 x_hint) -> Frame?
```

**Eingabe:**

- `origin` ([Vec3](#vec3)): Ursprung.
- `z` ([Vec3](#vec3)): Richtung der z-Achse, nicht notwendig normiert.
- `x_hint` ([Vec3](#vec3)): Ungefähre Richtung der x-Achse.

**Ausgabe:** [Frame](#frame)?: Rechtshändiges Frame, leer wenn `x_hint` parallel zu z ist.

Baut ein rechtshändiges Frame: z normiert, x = `x_hint` ohne seinen Anteil entlang z, normiert, y = z × x.

Leer, wenn `x_hint` innerhalb der Winkelauflösung parallel zu z ist.

**Ruft auf:** [Vec3::normalized](#vec3normalized), [Vec3::dot](#vec3dot), [Vec3::cross](#vec3cross)

### Frame::transformed

```
def transformed(Transform t) -> Frame
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung, auch mit Spiegelung.

**Ausgabe:** [Frame](#frame): Das Bild des Frames unter t.

Wendet `apply_point` auf `origin` und `apply_vector` auf die drei Achsen an und schaltet `mirrored` um, wenn `t.mirror?`. Vorbedingung: nur starre Bewegungen.

**Ruft auf:** [Transform::apply\_point](#transformapply_point), [Transform::apply\_vector](#transformapply_vector), [Transform::mirror?](#transformmirror)

## Frame2

*value class* `Frame2` · Modul `Geometrie` · Quelle: geometrie.md

Koordinatensystem in der Ebene (u, v) für [`Circle2`](#circle2) und [`Ellipse2`](#ellipse2). Invarianten: x und y sind senkrechte Einheitsvektoren, y ist x um +90° oder −90° gedreht; linkshändig ist erlaubt, damit ein Kreis, dessen Achse gegen die Normale der Plane zeigt, in (u, v) im Uhrzeigersinn läuft und trotzdem den Parameter des Kreises im Raum behält. Hergestellt von dem, der die PCurve erzeugt. Modul Geometrie.

**Größe:** 48 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `origin` | [Vec2](#vec2) | 16 B | Ursprung in (u, v), Mittelpunkt des Kreises bzw. der Ellipse. |
| `x` | [Vec2](#vec2) | 16 B | Erste Achse, Einheitsvektor, Bezugsrichtung von t. |
| `y` | [Vec2](#vec2) | 16 B | Zweite Achse, x um +90° oder −90° gedreht; bestimmt den Umlaufsinn. |

## FundamentalForms

*value class* `FundamentalForms` · Modul `Geometrie` · Quelle: geometrie.md

Erste und zweite Fundamentalform einer Surface an einer Stelle, Ergebnis von [`SurfaceDerivatives::fundamental_forms`](#surfacederivativesfundamental_forms). Liefert Normalkrümmungen in einer Richtung, z. B. für den Krümmungsvektor einer Schnittkurve beim Verfolgen. Invariante: l, m, n beziehen sich auf die Einheitsnormale S_u × S_v; hergestellt von `fundamental_forms`. Modul Geometrie.

**Größe:** 48 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `e` | f64 | 8 B | S_u · S_u, erster Koeffizient der ersten Fundamentalform. |
| `f` | f64 | 8 B | S_u · S_v. |
| `g` | f64 | 8 B | S_v · S_v. |
| `l` | f64 | 8 B | S_uu · n, erster Koeffizient der zweiten Fundamentalform. |
| `m` | f64 | 8 B | S_uv · n. |
| `n` | f64 | 8 B | S_vv · n. |

**Methoden:** [normal\_curvature](#fundamentalformsnormal_curvature)

### FundamentalForms::normal\_curvature

```
def normal_curvature(Vec2 direction) -> f64
```

**Eingabe:**

- `direction` ([Vec2](#vec2)): Richtung (du, dv) im Parameterraum.

**Ausgabe:** f64: Normalkrümmung in dieser Richtung.

Berechnet die Normalkrümmung in Richtung (du, dv) als (l du² + 2 m du dv + n dv²) / (e du² + 2 f du dv + g dv²).

**Ruft auf:** nichts, was die Architektur nennt

## Guide

*class* `Guide` · Modul `Geometrie` · Quelle: geometrie.md

Die Führung einer IntersectionCurve: die Punkte des Asts, wie das Verfolgen sie findet, in zwei Ketten von Stücken ab `seed`. Ein Stück entsteht aus dem letzten Knoten seines Vorgängers mit bis zu `GUIDE_CHUNK_STEPS` Schritten aus Tangente und Krümmung, Prädiktor zweiter Ordnung, Korrektor ([`IntersectionCurve::correct`](#intersectioncurvecorrect)) und Halbieren der Schrittweite (`MARCH_MAX_ANGLE`, `MARCH_STEPS_PER_SPAN`, `MARCH_MIN_STEP`); es endet am Rand von `domain` einer Surface, an einem Sonderpunkt (`Singular`) oder bei `closed` exakt auf `seed`. Invariante: deterministisch, jeder Schritt hängt nur vom vorigen Knoten und den Surfaces ab; hergestellt von der Kette selbst. Modul Geometrie.

**Größe:** 2 × Größe von `ChainCache<GuideChunk>`; Heap: je Stück 32 B + 112 B pro Knoten, ein bis zwei Stücke für einen Schnitt von der Größe eines Face

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `ahead` | [ChainCache](#chaincache)&lt;[GuideChunk](#guidechunk)&gt; | wie [`ChainCache`](#chaincache); Heap: Stücke | Stücke in Richtung wachsender t, entlang n_a × n_b. |
| `behind` | [ChainCache](#chaincache)&lt;[GuideChunk](#guidechunk)&gt; | wie [`ChainCache`](#chaincache); Heap: Stücke | Stücke in Richtung fallender t; bei geschlossenem Ast nicht verwendet, t wird modulo `period` genommen. |

**Methoden:** [at](#guideat)

### Guide::at

```
def at(f64 t) -> GuideNode
```

**Eingabe:**

- `t` (f64): Parameter auf dem Ast.

**Ausgabe:** [GuideNode](#guidenode): Interpolierter Punkt der Führung bei t.

Interpoliert zwischen den beiden Knoten um t: die Lage quintisch nach Hermite aus Lage, Tangente und Krümmungsvektor (stetig bis zur zweiten Ableitung, lokal, unabhängig davon, wie weit schon verfolgt ist), `uv_a` und `uv_b` kubisch nach Hermite aus ihren Ableitungen, die sich aus der Tangente über die Ableitungen der Surfaces ergeben.

Baut dabei die fehlenden Stücke bis t. Das Ergebnis ist nur ein Startwert für den Korrektor.

**Ruft auf:** [ChainCache::get](#chaincacheget), [IntersectionCurve::correct](#intersectioncurvecorrect), [SurfaceEval::derivatives](#surfaceevalderivatives), [SurfaceDerivatives::fundamental\_forms](#surfacederivativesfundamental_forms), [FundamentalForms::normal\_curvature](#fundamentalformsnormal_curvature), [Newton::solve](#newtonsolve)

## GuideChunk

*class* `GuideChunk` · Modul `Geometrie` · Quelle: geometrie.md

Ein Stück der Führung einer IntersectionCurve, Glied einer [`ChainCache`](#chaincache). Invarianten: Der erste Knoten ist der letzte des Vorgängers bzw. `seed`; ein Stück mit `limit` oder `closes` ist das letzte der Kette; höchstens `GUIDE_CHUNK_STEPS` Schritte. Hergestellt vom Verfolgen in [`Guide::at`](#guideat). Modul Geometrie.

**Größe:** 32 B + 112 B pro Knoten (Heap); max. `GUIDE_CHUNK_STEPS` + 1 = 65 Knoten, also höchstens 32 B + 7.280 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `nodes` | [GuideNode](#guidenode)[] | 24 B + 112 B pro Element (Heap); max. `GUIDE_CHUNK_STEPS` + 1 = 65 | Die Knoten in Richtung des Verfolgens. |
| `limit` | [DomainLimit](#domainlimit)? | 1 B | Der Ast endet in diesem Stück aus diesem Grund. |
| `closes` | bool | 1 B | Nur bei `closed`: Der letzte Knoten ist `seed` bei t = `period`. |

## GuideNode

*value class* `GuideNode` · Modul `Geometrie` · Quelle: geometrie.md

Ein Knoten der Führung einer IntersectionCurve mit allem, was die Hermite-Interpolation in [`Guide::at`](#guideat) braucht. Invarianten: `tangent` ist ein Einheitsvektor in Richtung wachsender t; `uv_a` und `uv_b` sind entrollt; hergestellt vom Verfolgen. Modul Geometrie.

**Größe:** 112 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `t` | f64 | 8 B | Länge des Polygons der Knoten ab `seed`, in Richtung fallender t negativ; der Parameter der Kurve. |
| `position` | [Vec3](#vec3) | 24 B | Lage des Knotens, exakt auf beiden Surfaces. |
| `tangent` | [Vec3](#vec3) | 24 B | Einheitstangente in Richtung wachsender t. |
| `curvature` | [Vec3](#vec3) | 24 B | Krümmungsvektor des Schnitts, aus den Normalkrümmungen beider Surfaces. |
| `uv_a` | [Vec2](#vec2) | 16 B | Parameter auf a, entrollt. |
| `uv_b` | [Vec2](#vec2) | 16 B | Parameter auf b, entrollt. |

## GuidePoint

*value class* `GuidePoint` · Modul `Geometrie` · Quelle: geometrie.md

Ein Punkt auf dem Schnitt zweier Surfaces mit seinen Parametern auf beiden, z. B. `seed` einer IntersectionCurve oder das Ergebnis von [`IntersectionCurve::correct`](#intersectioncurvecorrect) und `exact`. Invariante: `position` liegt bis auf `CORRECTOR_TARGET` auf beiden Surfaces bei `uv_a` bzw. `uv_b`, wenn er vom Korrektor kommt. Modul Geometrie.

**Größe:** 56 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `position` | [Vec3](#vec3) | 24 B | Punkt im Raum. |
| `uv_a` | [Vec2](#vec2) | 16 B | Parameter auf a. |
| `uv_b` | [Vec2](#vec2) | 16 B | Parameter auf b. |

## IntersectionCurve

*class* `IntersectionCurve` · Modul `Geometrie` · Quelle: geometrie.md

Prozedurale, exakte Schnittkurve zweier Surfaces: der Ast des Schnitts durch einen Startpunkt `seed`, so weit er reicht. Seine Punkte findet das Verfolgen, das zur Definition gehört; welche Äste es gibt und wo sie beginnen, entscheiden die geometrischen Algorithmen. Führung und Fit wachsen bei Bedarf in Stücken einer Kette ([`ChainCache`](#chaincache)), jedes nur aus seinem Vorgänger, sodass dieselbe Stelle immer dieselben Bits hat und die Kurve ohne Verlängern so weit fortgesetzt ist, wie ihr Ast reicht. Ausgewertet wird über einen gemeinsamen Fit von Curve und beiden PCurves mit demselben Parameter, der die Parametrisierung der PCurve von selbst erfüllt und vom exakten Schnitt höchstens um `FIT_ACCURACY` abweicht. Gespeichert wird nur die Definition (a, b, seed, closed, implicit, Zonen) in `branch`, geteilt mit `swapped` und transformierten Kopien. Invariante: unveränderlich, `branch` gilt im Raum vor `placement`; hergestellt von `new`, `swapped` und `transformed`. Modul Geometrie.

**Größe:** 368 B (2 × 128 B + 8 B + 1 B, gepolstert auf 8 B, + 96 B); Heap: [`TracedBranch`](#tracedbranch) geteilt (16 B + Größe von [`TracedBranch`](#tracedbranch) mit seinen Ketten)

**Implementiert:** [CurveEval](#curveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `a` | [Surface](#surface_1) | 128 B | Erste Surface im Raum der World, geteilt; die Surface aus `branch` mit `placement` transformiert. |
| `b` | [Surface](#surface_1) | 128 B | Zweite Surface im Raum der World, ebenso. |
| `branch` | Shared&lt;[TracedBranch](#tracedbranch)&gt; | 8 B + Heap: 16 B + Größe von [`TracedBranch`](#tracedbranch) | Definition und Caches des Asts in der Reihenfolge (a, b), in der er gebaut wurde; geteilt mit `swapped` und transformierten Kopien. |
| `swapped` | bool | 1 B | a und b sind gegenüber `branch` vertauscht; `uv_a` und `uv_b` werden beim Lesen getauscht. |
| `placement` | [Transform](#transform) | 96 B | Starre Bewegung vom Raum, in dem `branch` verfolgt wurde, in die World; Identität, außer nach `transformed`. |

**Methoden:** [box](#intersectioncurvebox) · [correct](#intersectioncurvecorrect) · [derivatives](#intersectioncurvederivatives) · [domain](#intersectioncurvedomain) · [eval](#intersectioncurveeval) · [exact](#intersectioncurveexact) · [length](#intersectioncurvelength) · [new](#intersectioncurvenew) · [period](#intersectioncurveperiod) · [spans](#intersectioncurvespans) · [swapped](#intersectioncurveswapped) · [tangent\_cone](#intersectioncurvetangent_cone) · [transformed](#intersectioncurvetransformed) · [uv\_a](#intersectioncurveuv_a) · [uv\_b](#intersectioncurveuv_b)

### IntersectionCurve::box

*nur im Text beschrieben*

```
def box(f64 t0, f64 t1) -> Box3
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [Box3](#box3): Box des Fits über [t0, t1].

Vereinigt die `box` der Kurven der Stücke über [t0, t1]; ist `placement` nicht die Identität, die Box der acht Ecken nach `placement.apply_point`. Unbeschränkter Bereich: unbeschränkte Box, ohne zu verfolgen.

Kosten: die NURBS der berührten Stücke, plus acht `apply_point` je Box bei einer Transformation.

**Ruft auf:** [CurveEval::box](#curveevalbox), [Box3::union](#box3union), [Transform::apply\_point](#transformapply_point)

### IntersectionCurve::correct

```
def correct(Vec3 near, Vec3 tangent, Vec2 uv_a, Vec2 uv_b) -> Result<GuidePoint, SolveError>
```

**Eingabe:**

- `near` ([Vec3](#vec3)): Punkt nahe dem Schnitt, z. B. der Prädiktor.
- `tangent` ([Vec3](#vec3)): Normale der Ebene, in der korrigiert wird.
- `uv_a` ([Vec2](#vec2)): Startwert auf a.
- `uv_b` ([Vec2](#vec2)): Startwert auf b.

**Ausgabe:** Result&lt;[GuidePoint](#guidepoint), [SolveError](#solveerror)&gt;: Der Punkt auf beiden Surfaces in der Ebene durch near senkrecht zu tangent.

Der Korrektor: zieht `near` mit [`Newton`](#newton) der Numerik auf beide Surfaces, in der Ebene durch `near` senkrecht zu `tangent`. Vier Unbekannte (u_a, v_a, u_b, v_b) mit den Gleichungen a − b = 0 und (a − near) · tangent = 0, Ziel `CORRECTOR_TARGET`, Schranken aus `domain` beider Surfaces; mit Reduktion (`implicit`) nur zwei Unbekannte auf der parametrischen Surface und (u, v) der impliziten aus `uv_of`.

Verwendet von `exact`, vom Verfolgen und von den geometrischen Algorithmen für Startpunkte, damit alle denselben Punkt bitgleich rechnen. Scheitert mit [`SolveError`](#solveerror), wenn Newton nicht konvergiert (z. B. bei fast parallelen Normalen).

**Ruft auf:** [Newton::solve](#newtonsolve), [SurfaceEval::derivatives](#surfaceevalderivatives), [SurfaceEval::domain](#surfaceevaldomain), [AnalyticSurface::signed\_distance](#analyticsurfacesigned_distance), [AnalyticSurface::uv\_of](#analyticsurfaceuv_of), [Transform::inverse](#transforminverse)

### IntersectionCurve::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 t, usize order) -> CurveDerivatives
```

**Eingabe:**

- `t` (f64): Parameter.
- `order` (usize): Höchste Ordnung.

**Ausgabe:** [CurveDerivatives](#curvederivatives): Punkt und Ableitungen aus dem Fit.

`derivatives` der `curve` des Stücks zu t; Punkt mit `placement.apply_point`, Ableitungen mit `apply_vector`.

**Ruft auf:** [ChainCache::get](#chaincacheget), [CurveEval::derivatives](#curveevalderivatives), [Transform::apply\_point](#transformapply_point), [Transform::apply\_vector](#transformapply_vector)

### IntersectionCurve::domain

```
def domain(f64 t0, f64 t1) -> CurveDomain
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [CurveDomain](#curvedomain): Teil von [t0, t1], über den der Ast reicht.

Liefert den Teil von [t0, t1], über den der Ast reicht, und verfolgt dafür höchstens bis t0 bzw. t1. Endet der Ast vorher, ist der Grund `Singular` oder der Grund der Surface, deren Bereich er verlässt; bei geschlossenem Ast periodisch.

**Ruft auf:** [ChainCache::get](#chaincacheget)

### IntersectionCurve::eval

```
def eval(f64 t) -> Vec3
```

**Eingabe:**

- `t` (f64): Parameter, Länge des Polygons der Führung ab `seed`.

**Ausgabe:** [Vec3](#vec3): Punkt der Curve bei t.

Wertet das Stück des Fits ([`JointFit`](#jointfit)) aus, das t enthält (auf der Grenze das näher an `seed`, bei geschlossenem Ast t modulo `period`), und bildet den Punkt mit `placement` in die World ab. Fehlende Stücke von Führung und Fit werden dabei gebaut.

Kosten: nach dem ersten Zugriff so viel wie ein NURBS.

**Ruft auf:** [ChainCache::get](#chaincacheget), [Guide::at](#guideat), [CurveEval::eval](#curveevaleval), [Transform::apply\_point](#transformapply_point)

### IntersectionCurve::exact

```
def exact(f64 t) -> GuidePoint
```

**Eingabe:**

- `t` (f64): Parameter.

**Ausgabe:** [GuidePoint](#guidepoint): Exakter Punkt des Schnitts bei t mit (u, v) auf beiden Surfaces.

Zieht den Punkt der Führung bei t ([`Guide::at`](#guideat)) mit `correct` auf beide Surfaces, in der Ebene senkrecht zur Tangente der Führung. In einer Berührzone nimmt sie stattdessen den Fußpunkt der Führung auf a, weil der Schnitt dort nicht genauer als die Toleranz definiert ist.

Gerechnet im Raum von `branch` (Lage und Tangente mit `placement.inverse` dorthin, Ergebnis mit `placement` zurück; (u, v) bleiben). Für Prüfungen (z. B. `check_geometry`) und zum Bauen des Fits.

**Ruft auf:** [Guide::at](#guideat), [IntersectionCurve::correct](#intersectioncurvecorrect), [Transform::inverse](#transforminverse), [Transform::apply\_point](#transformapply_point), [Transform::apply\_vector](#transformapply_vector)

### IntersectionCurve::length

*nur im Text beschrieben*

```
def length(f64 t0, f64 t1) -> Result<f64, SolveError>
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Bogenlänge des Fits.

Summiert `length` der Kurven der Stücke in der Reihenfolge der Stücke.

**Ruft auf:** [CurveEval::length](#curveevallength)

### IntersectionCurve::new

```
def new(Surface a, Surface b, GuidePoint seed, bool closed, Side? implicit, f64? touch_zone_start, f64? touch_zone_end) -> IntersectionCurve
```

**Eingabe:**

- `a` ([Surface](#surface_1)): Erste Surface, geteilt.
- `b` ([Surface](#surface_1)): Zweite Surface, geteilt.
- `seed` ([GuidePoint](#guidepoint)): Startpunkt bei t = 0, mit `correct` exakt auf beiden Surfaces.
- `closed` (bool): Der Erzeuger hat beim Verfolgen festgestellt, dass der Ast zu `seed` zurückkehrt.
- `implicit` ([Side](#side)?): Welche Surface über ihren Abstand mit Vorzeichen eingeht (Reduktion); leer: beide parametrisch.
- `touch_zone_start` (f64?): Länge der Berührzone am Anfang; leer, wenn sich a und b dort schneiden.
- `touch_zone_end` (f64?): Länge der Berührzone am Ende.

**Ausgabe:** [IntersectionCurve](#intersectioncurve): Die Schnittkurve, noch ohne gebaute Führung und Fit.

Legt die Definition des Asts in einem neuen [`TracedBranch`](#tracedbranch) an, mit `swapped` false und `placement` gleich der Identität. Führung und Fit werden erst beim Auswerten gebaut.

Vorbedingung: `seed` liegt mit `correct` auf beiden Surfaces; die implizite Surface implementiert [`AnalyticSurface`](#analyticsurface). Ob der Ast geschlossen ist und wie lang die Berührzonen sind, sind Entscheidungen mit Toleranz des Erzeugers und stehen danach fest in der Definition.

**Ruft auf:** nichts, was die Architektur nennt

### IntersectionCurve::period

```
def period -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Länge des Asts, wenn er geschlossen ist.

Liefert die Länge des Asts, wenn er geschlossen ist (`closed`), sonst leer. Der Wert ist das t des letzten Knotens im Stück, das `closes`.

**Ruft auf:** nichts, was die Architektur nennt

### IntersectionCurve::spans

*nur im Text beschrieben*

```
def spans(f64 t0, f64 t1) -> f64[]
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** f64[]: Knoten und Stückgrenzen in [t0, t1].

Liefert die Knoten der Stücke in [t0, t1] mit den Grenzen der Stücke und den Rändern.

**Ruft auf:** [CurveEval::spans](#curveevalspans)

### IntersectionCurve::swapped

```
def swapped -> IntersectionCurve
```

**Eingabe:** keine

**Ausgabe:** [IntersectionCurve](#intersectioncurve): Dieselbe Kurve mit vertauschten Rollen von a und b.

Liefert dieselbe Kurve mit vertauschten Rollen von a und b: dasselbe `branch`, `swapped` umgeschaltet. Parameter, Führung, Fit und Zonen bleiben bitgleich, weil sie geteilt sind und nicht neu gerechnet werden. O(1).

**Ruft auf:** nichts, was die Architektur nennt

### IntersectionCurve::tangent\_cone

*nur im Text beschrieben*

```
def tangent_cone(f64 t0, f64 t1) -> NormalCone
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [NormalCone](#normalcone): Tangentenkegel des Fits über [t0, t1].

Vereinigt die `tangent_cone` der Kurven der Stücke über [t0, t1] in der Reihenfolge der Stücke, Achse mit `placement.apply_vector`. Ist der Bereich unbeschränkt, π, ohne zu verfolgen.

**Ruft auf:** [CurveEval::tangent\_cone](#curveevaltangent_cone), [NormalCone::merged](#normalconemerged), [Transform::apply\_vector](#transformapply_vector)

### IntersectionCurve::transformed

*nur im Text beschrieben*

```
def transformed(Transform t) -> Curve
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung.

**Ausgabe:** [Curve](#curve_1): Dieselbe Kurve im Bild von t.

Behält dasselbe `branch` und `swapped`, setzt `placement.then(t)` und transformiert a und b mit `transformed(t)`. Verfolgt nicht neu, damit der Parameter t und damit die Parameter der Edges und PCurves bitgleich bleiben.

**Ruft auf:** [Transform::then](#transformthen), [SurfaceEval::transformed](#surfaceevaltransformed)

### IntersectionCurve::uv\_a

```
def uv_a(f64 t) -> Vec2
```

**Eingabe:**

- `t` (f64): Parameter.

**Ausgabe:** [Vec2](#vec2): (u, v) auf a bei t, entrollt.

Liest (u, v) auf a bei t aus `pcurve_a` des Fits (bei `swapped` aus `pcurve_b`). Grundlage der PCurve auf a.

**Ruft auf:** [ChainCache::get](#chaincacheget), [PCurveEval::eval](#pcurveevaleval)

### IntersectionCurve::uv\_b

```
def uv_b(f64 t) -> Vec2
```

**Eingabe:**

- `t` (f64): Parameter.

**Ausgabe:** [Vec2](#vec2): (u, v) auf b bei t, entrollt.

Wie `uv_a`, für b.

**Ruft auf:** [ChainCache::get](#chaincacheget), [PCurveEval::eval](#pcurveevaleval)

## IntersectionPCurve

*class* `IntersectionPCurve` · Modul `Geometrie` · Quelle: geometrie.md

Eine Seite einer IntersectionCurve als PCurve auf der Surface dieser Seite; die einzige PCurve, die ihre Curve kennt. Sie liest aus demselben Stück des Fits wie die Curve und hat damit von selbst denselben Parameter. Invariante: `shift` ist ein Vielfaches der Perioden der Surface; hergestellt vom Ausrichten des Loops. `placement` der Kurve geht nicht ein, weil (u, v) unter einer Transformation gleich bleiben. Modul Geometrie.

**Größe:** 32 B (8 B + 1 B, gepolstert auf 16 B, + 16 B); Heap geteilt mit der IntersectionCurve

**Implementiert:** [PCurveEval](#pcurveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | Shared&lt;[IntersectionCurve](#intersectioncurve)&gt; | 8 B (geteilt mit der Curve der Edge) | Dieselbe Kurve wie in der Curve, geteilt. |
| `side` | [Side](#side) | 1 B | Welche Seite des Schnitts diese PCurve ist. |
| `shift` | [Vec2](#vec2) | 16 B | Verschiebung um Vielfache der Perioden vom Ausrichten; hier und nicht in der Kurve, weil zwei Lanes derselben Schnittkurve auf derselben Surface verschieden ausgerichtet sein können. |

**Methoden:** [box](#intersectionpcurvebox) · [derivatives](#intersectionpcurvederivatives) · [domain](#intersectionpcurvedomain) · [eval](#intersectionpcurveeval) · [period](#intersectionpcurveperiod) · [shifted](#intersectionpcurveshifted) · [spans](#intersectionpcurvespans)

### IntersectionPCurve::box

*nur im Text beschrieben*

```
def box(f64 t0, f64 t1) -> Box2
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [Box2](#box2): Box in (u, v) über [t0, t1].

Vereinigt die Boxen der PCurves der Stücke über [t0, t1] und verschiebt um `shift`.

**Ruft auf:** [PCurveEval::box](#pcurveevalbox), [Box2::union](#box2union)

### IntersectionPCurve::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 t, usize order) -> PCurveDerivatives
```

**Eingabe:**

- `t` (f64): Parameter.
- `order` (usize): Höchste Ordnung.

**Ausgabe:** [PCurveDerivatives](#pcurvederivatives): Ableitungen aus `pcurve_a` bzw. `pcurve_b` des Stücks.

Liest `derivatives` von `pcurve_a` bzw. `pcurve_b` des Stücks zu t; in Ordnung 0 plus `shift`.

**Ruft auf:** [ChainCache::get](#chaincacheget), [PCurveEval::derivatives](#pcurveevalderivatives)

### IntersectionPCurve::domain

*nur im Text beschrieben*

```
def domain(f64 t0, f64 t1) -> CurveDomain
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [CurveDomain](#curvedomain): Bereich der Kurve.

Wie [`IntersectionCurve::domain`](#intersectioncurvedomain).

**Ruft auf:** [IntersectionCurve::domain](#intersectioncurvedomain)

### IntersectionPCurve::eval

```
def eval(f64 t) -> Vec2
```

**Eingabe:**

- `t` (f64): Parameter der Kurve.

**Ausgabe:** [Vec2](#vec2): (u, v) auf der Surface von `side`, verschoben um `shift`.

Wählt nach `side` `curve.uv_a(t)` oder `curve.uv_b(t)` und addiert `shift`.

**Ruft auf:** [IntersectionCurve::uv\_a](#intersectioncurveuv_a), [IntersectionCurve::uv\_b](#intersectioncurveuv_b), [Vec2::+](#vec2_2)

### IntersectionPCurve::period

*nur im Text beschrieben*

```
def period -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Periode der Kurve.

Wie [`IntersectionCurve::period`](#intersectioncurveperiod).

**Ruft auf:** [IntersectionCurve::period](#intersectioncurveperiod)

### IntersectionPCurve::shifted

*nur im Text beschrieben*

```
def shifted(Vec2 d) -> PCurve
```

**Eingabe:**

- `d` ([Vec2](#vec2)): Zusätzliche Verschiebung.

**Ausgabe:** [PCurve](#pcurve_1): Dieselbe Seite mit `shift + d`.

Liefert eine IntersectionPCurve mit demselben `curve` und `side` und `shift + d`; O(1), nichts wird neu gerechnet.

**Ruft auf:** [Vec2::+](#vec2_2)

### IntersectionPCurve::spans

*nur im Text beschrieben*

```
def spans(f64 t0, f64 t1) -> f64[]
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** f64[]: Spans der Kurve.

Wie `spans` der IntersectionCurve: die Knoten der Stücke mit ihren Grenzen und den Rändern.

**Ruft auf:** [CurveEval::spans](#curveevalspans)

## JointFit

*class* `JointFit` · Modul `Geometrie` · Quelle: geometrie.md

Ein Stück des gemeinsamen Fits einer IntersectionCurve: Curve und beide PCurves als kubische NURBS (`FIT_DEGREE`) mit gleichem Knotenvektor und Parameter, gebaut adaptiv aus den exakten Punkten (Startknoten an den Punkten der Führung, kleinste Quadrate, Fehler an `FIT_SAMPLES_PER_SPAN` Stellen je Span, Halbieren der Spans über `FIT_ACCURACY`, Abbruch über `FIT_MAX_SPANS`). Invarianten: Lage, erste und zweite Ableitung am Anfang gleich denen des Vorgängers am Ende (C2 über die Stücke), `error` ≤ `FIT_ACCURACY`; hergestellt beim Bauen des Glieds der Kette. Modul Geometrie.

**Größe:** 272 B (3 × 88 B + 8 B); Heap: etwa 80 B je Span (je Kurve ein Knoten und ein Kontrollpunkt); max. `FIT_MAX_SPANS` = 4.096 Spans

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [NurbsCurve](#nurbscurve) | 88 B + Heap: Knoten und Kontrollpunkte | Die Kurve im Raum von `branch`. |
| `pcurve_a` | [NurbsCurve2](#nurbscurve2) | 88 B + Heap: Knoten und Kontrollpunkte | (u, v) auf a, gleicher Knotenvektor und Parameter wie `curve`. |
| `pcurve_b` | [NurbsCurve2](#nurbscurve2) | 88 B + Heap: Knoten und Kontrollpunkte | (u, v) auf b. |
| `error` | f64 | 8 B | Größte gemessene Abweichung dieses Stücks vom exakten Schnitt; geht in die Toleranz der Edge ein. |

## KnotVector

*class* `KnotVector` · Modul `Geometrie` · Quelle: nurbs.md

Knoten einer Richtung einer NURBS mit ihrem Grad. Unveränderlich, laut Doku von Kurven mit gleichen Knoten geteilt (z. B. [`JointFit`](#jointfit)). Invarianten, hergestellt von `new`: 1 ≤ degree ≤ `MAX_NURBS_DEGREE`; Knoten nicht fallend; offen geklemmt (Endknoten mit Vielfachheit degree + 1), periodisch eine Periode k_0 … k_N mit k_0 < k_N; jeder innere Knoten (periodisch jeder, auch k_0 = k_N) hat höchstens die Vielfachheit degree − 2 (C2); verschiedene Knoten liegen weiter als die Parameterauflösung auseinander; mindestens degree + 1 Kontrollpunkte.

**Größe:** 40 B + 8 B pro Knoten (Heap); Länge unbegrenzt, z. B. 14 Knoten bei kubisch mit 10 Kontrollpunkten, also 152 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `degree` | usize | 8 B | Grad p der Richtung. |
| `knots` | f64[] | 24 B + 8 B pro Element (Heap); Länge unbegrenzt | Offen: vollständig und geklemmt; periodisch: eine Periode k_0 … k_N. |
| `periodic` | bool | 1 B (gepolstert auf 8 B) | Ob die Richtung periodisch ist und die Kontrollpunkte umlaufen. |

**Methoden:** [basis](#knotvectorbasis) · [check\_weights](#knotvectorcheck_weights) · [count](#knotvectorcount) · [knot](#knotvectorknot) · [new](#knotvectornew) · [period](#knotvectorperiod) · [range](#knotvectorrange) · [reduce](#knotvectorreduce) · [span](#knotvectorspan)

### KnotVector::basis

```
def basis(f64 t, usize order) -> Basis
```

**Eingabe:**

- `t` (f64): Parameter wie bei span
- `order` (usize): Höchste Ableitung, höchstens MAX_DERIVATIVE_ORDER

**Ausgabe:** [Basis](#basis): Die nicht verschwindenden Basisfunktionen mit ihren Ableitungen

Die degree + 1 Basisfunktionen, die bei t nicht verschwinden, mit ihren Ableitungen nach t bis `order`, z. B. nach Piegl–Tiller A2.3, ohne Allokation. Auch für die Ableitungen einer Spline nach ihren Kontrollpunkten im Sketch (∂C/∂P_i = N_i(t)).

Vorbedingung wie bei `span`, order ≤ `MAX_DERIVATIVE_ORDER`. Kosten O(p² + k · p²), bikubisch 50 bis 100 Operationen.

**Ruft auf:** [KnotVector::span](#knotvectorspan)

### KnotVector::check\_weights

```
def check_weights(f64 weights[]) -> Result<(), NurbsError>
```

**Eingabe:**

- `weights` (f64[]): Gewichte, leer oder eines je Kontrollpunkt

**Ausgabe:** Result&lt;(), [NurbsError](#nurbserror)&gt;: Erfolg oder `WeightCount` bzw. `Weight`

Prüft Invariante 5: `weights` ist leer oder hat `count` Werte, alle größer als null. Darauf beruhen die Boxen aus der konvexen Hülle und der positive Nenner der Fortsetzung.

**Ruft auf:** [KnotVector::count](#knotvectorcount)

### KnotVector::count

```
def count -> usize
```

**Eingabe:** keine

**Ausgabe:** usize: Anzahl der Kontrollpunkte

Anzahl der Kontrollpunkte: offen len(knots) − degree − 1, periodisch len(knots) − 1.

**Ruft auf:** nichts, was die Architektur nennt

### KnotVector::knot

```
def knot(isize i) -> f64
```

**Eingabe:**

- `i` (isize): Index des Knotens, periodisch beliebig

**Ausgabe:** f64: Der Knoten

Knoten mit Index i. Offen nur für 0 ≤ i < len(knots), sonst Bug; periodisch für jedes i, fortgesetzt mit knot(i + N) = knot(i) + period.

**Ruft auf:** [KnotVector::period](#knotvectorperiod)

### KnotVector::new

```
def new(usize degree, f64 knots[], bool periodic) -> Result<KnotVector, NurbsError>
```

**Eingabe:**

- `degree` (usize): Grad
- `knots` (f64[]): Knoten, offen vollständig, periodisch eine Periode
- `periodic` (bool): Ob die Richtung periodisch ist

**Ausgabe:** Result&lt;[KnotVector](#knotvector), [NurbsError](#nurbserror)&gt;: Der Knotenvektor oder der erste Verstoß

Prüft die Invarianten 1 bis 3 (Grad, Reihenfolge, Klemmung bzw. Periode, Vielfachheiten, Abstände) und die Mindestzahl der Kontrollpunkte aus Invariante 4, in dieser Reihenfolge, und liefert den ersten Verstoß als [`NurbsError`](#nurbserror) (`Degree`, `KnotOrder`, `NotClamped`, `EmptyRange`, `Multiplicity`, `KnotsTooClose`, `TooFewPoints`).

**Ruft auf:** [KnotVector::count](#knotvectorcount)

### KnotVector::period

```
def period -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Periode oder leer

k_N − k_0, wenn die Richtung periodisch ist, sonst leer.

**Ruft auf:** nichts, was die Architektur nennt

### KnotVector::range

```
def range -> (f64, f64)
```

**Eingabe:** keine

**Ausgabe:** (f64, f64): Anfang und Ende des Knotenbereichs

Knotenbereich: offen (knots[degree], knots[count]), periodisch (k_0, k_N).

**Ruft auf:** [KnotVector::count](#knotvectorcount)

### KnotVector::reduce

```
def reduce(f64 t) -> f64
```

**Eingabe:**

- `t` (f64): Parameter

**Ausgabe:** f64: Der Parameter in [k_0, k_N) bzw. unverändert

Periodisch: t − period · floor((t − k_0) / period), also in [k_0, k_N). Offen: t unverändert. Erster Schritt jeder Auswertung in einer periodischen Richtung.

**Ruft auf:** [KnotVector::period](#knotvectorperiod)

### KnotVector::span

```
def span(f64 t) -> usize
```

**Eingabe:**

- `t` (f64): Parameter im Knotenbereich, periodisch schon reduziert

**Ausgabe:** usize: Index i des Knotenintervalls

Index i des Knotenintervalls [knot(i), knot(i + 1)) mit positiver Breite, das t enthält; am Ende einer offenen Richtung das letzte Intervall. Ein Knoten gehört zum Intervall rechts von ihm, damit dieselbe Stelle immer dieselben Bits liefert.

Vorbedingung: t im Knotenbereich. Binäre Suche, z. B. nach Piegl–Tiller A2.1, O(log n).

**Ruft auf:** [KnotVector::knot](#knotvectorknot)

## Law

*enum* `Law` · Modul `Geometrie` · Quelle: geometrie.md

Verlauf eines Parameters eines Querschnitts entlang der Kante, über dem Anteil der Bogenlänge von 0 bis 1, damit derselbe Verlauf auf eine anders lange Kante abgebildet werden kann. Eine geschlossene Menge von Verläufen statt einer Ausdruckssprache. Außerhalb von [0, 1] so glatt fortgesetzt wie innen, damit der Blend über seine Kante hinaus reicht. Modul Geometrie.

**Größe:** 32 B (größte Variante 24 B + 8 B Tag); Heap bei Linear und Smooth 24 B Array + 16 B je Stützstelle, bei Part das geteilte Ganze

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Constant` | f64 value | 8 B | Konstanter Wert. |
| `Linear` | [Sample](#sample) samples[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Stückweise linear zwischen den Stützstellen. |
| `Smooth` | [Sample](#sample) samples[] | 24 B + 16 B pro Element (Heap); Länge unbegrenzt | Kubischer Spline durch die Stützstellen, C². |
| `Part` | Shared&lt;[Law](#law)&gt; whole, f64 f0, f64 f1 | 24 B + Heap: 16 B + 32 B je geteiltem Ganzen | Der Anteil [f0, f1] eines Verlaufs über eine Kette; verweist auf das Ganze, statt neu zu fitten. |

**Methoden:** [at](#lawat) · [min](#lawmin) · [restricted](#lawrestricted)

### Law::at

```
def at(f64 fraction) -> f64
```

**Eingabe:**

- `fraction` (f64): Anteil der Bogenlänge der Kante, innen von 0 bis 1.

**Ausgabe:** f64: Wert des Verlaufs.

Wert an der Stelle `fraction`; bei Part `whole.at(f0 + fraction · (f1 − f0))`.

Außerhalb von [0, 1] fortgesetzt: Constant bleibt konstant, Linear setzt das erste bzw. letzte Stück als Gerade fort, Smooth wie eine NURBS-Kurve mit abklingender Krümmung, Part über whole. Wird der Wert ≤ 0, endet `domain` des Blends dort (`NoSection`).

**Ruft auf:** [Law::at](#lawat)

### Law::min

```
def min -> f64
```

**Eingabe:** keine

**Ausgabe:** f64: Untere Schranke des Verlaufs.

Untere Schranke, nie über dem wahren Minimum: Constant der Wert, Linear die kleinste Stützstelle, Smooth die Schranke aus dem Kontrollpolygon des Splines (der zwischen den Stützstellen unterschwingen kann), Part die Schranke des Ganzen über dem Anteil.

**Ruft auf:** nichts, was die Architektur nennt

### Law::restricted

```
def restricted(f64 f0, f64 f1) -> Law
```

**Eingabe:**

- `f0` (f64): Anfang des Anteils.
- `f1` (f64): Ende des Anteils.

**Ausgabe:** [Law](#law): Derselbe Verlauf auf [f0, f1], mit fraction neu von 0 bis 1.

Constant bleibt Constant, alles andere wird [`Part`](#part) mit Verweis auf das Ganze, damit der Verlauf exakt derselbe bleibt.

**Ruft auf:** nichts, was die Architektur nennt

## Line

*value class* `Line` · Modul `Geometrie` · Quelle: geometrie.md

Analytische Gerade im Raum, unbeschränkt: C(t) = origin + t · direction, C′ = direction, t ist die Bogenlänge, Länge über [t0, t1] ist t1 − t0. Keine Periode, ein Span, Tangentenkegel mit Achse `direction` und halbem Winkel 0. Invariante: `direction` ist ein Einheitsvektor, weil der Parameter einer Line im Raum frei und damit die Bogenlänge ist; hergestellt vom Erzeuger. Modul Geometrie.

**Größe:** 48 B

**Implementiert:** [CurveEval](#curveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `origin` | [Vec3](#vec3) | 24 B | Punkt bei t = 0. |
| `direction` | [Vec3](#vec3) | 24 B | Richtung, Einheitsvektor. |

## Line2

*value class* `Line2` · Modul `Geometrie` · Quelle: geometrie.md

Analytische Gerade in (u, v): c(t) = origin + t · direction, unbeschränkt, keine Periode, ein Span. Anders als [`Line`](#line) hat die Richtung beliebige Länge, weil eine PCurve den Parameter ihrer Edge übernehmen muss, z. B. die Line2 einer Helix auf einem Cylinder. Invariante: `direction` ≠ 0. Modul Geometrie.

**Größe:** 32 B

**Implementiert:** [PCurveEval](#pcurveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `origin` | [Vec2](#vec2) | 16 B | Punkt bei t = 0 in (u, v). |
| `direction` | [Vec2](#vec2) | 16 B | Geschwindigkeit in (u, v), ≠ 0, beliebige Länge. |

## NormalBuffer

*value class* `NormalBuffer` · Modul `Geometrie` · Quelle: nurbs.md

Bernstein-Koeffizienten des Zählers der Normale eines Flächenstücks (bzw. der Ableitung eines Kurvenstücks), in einem Puffer fester Größe auf dem Stack. Ñ liegt an jeder Stelle im konvexen Kegel seiner Koeffizienten; darauf beruht `cone`.

**Größe:** 26.152 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `degree_u` | usize | 8 B | Grad des Zählers in u. |
| `degree_v` | usize | 8 B | Grad des Zählers in v. |
| `coefficients` | [Vec3](#vec3)[NORMAL_CAPACITY] | 26.136 B (NORMAL_CAPACITY = 1.089) | Die Koeffizienten; (degree_u + 1) · (degree_v + 1) belegt. |

**Methoden:** [cone](#normalbuffercone)

### NormalBuffer::cone

```
def cone -> NormalCone
```

**Eingabe:** keine

**Ausgabe:** [NormalCone](#normalcone): Kegel um alle Koeffizienten

Koeffizienten der Länge null fallen weg. Achse ist die normierte Summe der normierten Koeffizienten in der Reihenfolge ihrer Indizes, der halbe Winkel der größte Winkel zwischen Achse und einem Koeffizienten, vergrößert um die Winkelauflösung. Ist er mindestens π/2 oder sind alle Koeffizienten null, ist der halbe Winkel π (keine Aussage).

**Ruft auf:** [Vec3::normalized](#vec3normalized), [Vec3::+](#vec3_2)

## NormalCone

*value class* `NormalCone` · Modul `Geometrie` · Quelle: geometrie.md

Kegel von Richtungen, meist der Normalen einer Surface über einem Bereich, bei [`CurveEval::tangent_cone`](#curveevaltangent_cone) der Tangenten einer Curve. Grundlage der Startpunkte der geometrischen Algorithmen und der Normalenkegel von Extrusion und Revolution. Invarianten: `axis` ist ein Einheitsvektor, `half_angle` liegt in [0, π], und π heißt „keine Aussage“; hergestellt von den Implementierungen von `normal_cone` und `tangent_cone` und von `merged` und `projected`. Modul Geometrie.

**Größe:** 32 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `axis` | [Vec3](#vec3) | 24 B | Achse des Kegels, ein Einheitsvektor. |
| `half_angle` | f64 | 8 B | Halber Öffnungswinkel von 0 bis π; π bedeutet keine Aussage. |

**Methoden:** [merged](#normalconemerged) · [projected](#normalconeprojected) · [separated?](#normalconeseparated)

### NormalCone::merged

```
def merged(NormalCone other) -> NormalCone
```

**Eingabe:**

- `other` ([NormalCone](#normalcone)): Der andere Kegel.

**Ausgabe:** [NormalCone](#normalcone): Der kleinste Kegel, der beide enthält.

Liefert den kleinsten Kegel, der beide enthält. Mit γ dem Winkel zwischen den Achsen: Liegt `other` in `self` (γ + `other.half_angle` ≤ `half_angle`), `self`; umgekehrt `other`. Sonst ist der halbe Winkel h = (γ + `half_angle` + `other.half_angle`) / 2, und die Achse wird von `axis` um h − `half_angle` in der Ebene beider Achsen zu `other.axis` gedreht.

Ist h mindestens π, ist eine der Aussagen π oder liegen die Achsen entgegengesetzt (γ = π bis auf die Winkelauflösung), ist das Ergebnis π. Für Typen, deren Kegel aus Stücken entsteht (z. B. NURBS, Typen mit Fit), in der festen Reihenfolge der Stücke.

**Ruft auf:** [Vec3::dot](#vec3dot), [Vec3::cross](#vec3cross)

### NormalCone::projected

```
def projected(Vec3 d) -> NormalCone
```

**Eingabe:**

- `d` ([Vec3](#vec3)): Einheitsvektor, senkrecht zu dessen Ebene projiziert wird.

**Ausgabe:** [NormalCone](#normalcone): Kegel der projizierten Richtungen.

Liefert den Kegel der Richtungen, die die Richtungen von `self` bei der Projektion auf die Ebene senkrecht zu d annehmen. Mit γ dem Winkel zwischen `axis` und d: Enthält `self` d oder −d (`half_angle` ≥ γ oder ≥ π − γ), π. Sonst ist die Achse die normierte Projektion von `axis` und der halbe Winkel δ mit sin δ = sin(`half_angle`) / sin γ (rechtwinkliges sphärisches Dreieck), vergrößert um die Winkelauflösung.

Für die Normalenkegel von Extrusion (Projektion entlang der Richtung) und Revolution (Projektion in die Meridianebene).

**Ruft auf:** [Vec3::dot](#vec3dot), [Vec3::normalized](#vec3normalized)

### NormalCone::separated?

```
def separated?(NormalCone other) -> bool
```

**Eingabe:**

- `other` ([NormalCone](#normalcone)): Der andere Kegel.

**Ausgabe:** bool: Ob weder eine Richtung von self noch ihr Gegenteil in other liegt.

Prüft, ob weder eine Richtung von `self` noch ihr Gegenteil in `other` liegt: Der Winkel zwischen `axis` und `other.axis` und der zwischen `axis` und −`other.axis` sind beide größer als `half_angle` + `other.half_angle`. Für die Startpunkte der geometrischen Algorithmen.

**Ruft auf:** [Vec3::dot](#vec3dot)

## NormalSide

*enum* `NormalSide` · Modul `Geometrie` · Quelle: geometrie.md

Seite einer Surface relativ zu ihrer Normale, auf der die Mitte des Querschnitts eines Blends liegt (`BlendSupport::Surface`). Gesetzt von der Operation aus Konvexität und `facing`. Modul Geometrie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Positive` | – | 0 B (nur Tag) | Die Mitte liegt auf der Seite, zu der die Normale der Surface zeigt. |
| `Negative` | – | 0 B (nur Tag) | Die Mitte liegt auf der Gegenseite. |

## NurbsCurve

*class* `NurbsCurve` · Modul `Geometrie` · Quelle: nurbs.md

Rationale oder nicht rationale B-Spline-Kurve im Raum, eine Variante von [`Curve`](#curve_1) (geteilt über `Shared<NurbsCurve>`). Erzeugt von den Fits (z. B. [`JointFit`](#jointfit)), vom Sketch und vom Import. Invarianten 1 bis 6 der NURBS (Grad, Knoten, C2, Anzahl, positive Gewichte, regulär), hergestellt von `new`, der jede Invariante prüft; danach unveränderlich.

**Größe:** 88 B + 8 B pro Knoten + 24 B pro Kontrollpunkt + 8 B pro Gewicht (Heap); z. B. 20 Kontrollpunkte etwa 0,7 KB

**Implementiert:** [CurveEval](#curveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `knots` | [KnotVector](#knotvector) | 40 B + 8 B pro Knoten (Heap) | Knotenvektor mit Grad und Periodizität. |
| `points` | [Vec3](#vec3)[] | 24 B + 24 B pro Element (Heap); knots.count Elemente | Die Kontrollpunkte, periodisch umlaufend. |
| `weights` | f64[] | 24 B + 8 B pro Element (Heap); leer oder knots.count | Gewichte; leer heißt nicht rational. |

**Methoden:** [box](#nurbscurvebox) · [derivatives](#nurbscurvederivatives) · [domain](#nurbscurvedomain) · [eval](#nurbscurveeval) · [length](#nurbscurvelength) · [new](#nurbscurvenew) · [period](#nurbscurveperiod) · [rational?](#nurbscurverational) · [spans](#nurbscurvespans) · [tangent\_cone](#nurbscurvetangent_cone) · [transformed](#nurbscurvetransformed)

### NurbsCurve::box

*nur im Text beschrieben*

```
def box(f64 t0, f64 t1) -> Box3
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs
- `t1` (f64): Ende des Bereichs

**Ausgabe:** [Box3](#box3): Konservative Box des Bilds von [t0, t1]

Bereich zerlegen (periodisch: mindestens eine Periode wird die ganze Periode, sonst Anfang mit `reduce` holen und an k_N teilen; dann mit den Stücken schneiden), je Stück die Bernstein-Form mit `subdivided` auf den Teil zuschneiden und die Hülle der Kontrollpunkte nehmen (rational die projizierten Punkte), reicht der Teil in einen Strahl, unbeschränkt; zusammensetzen in der Reihenfolge der Stücke und erweitern um die lineare Auflösung.

Die Boxen schrumpfen mit dem Bereich und sind geschachtelt; darauf beruht die Unterteilung bei der Suche nach Startpunkten. Ohne Cache, ohne Allokation.

**Ruft auf:** [KnotVector::reduce](#knotvectorreduce), [SegmentBuffer::subdivided](#segmentbuffersubdivided), [Box3::union](#box3union), [Box3::expanded](#box3expanded)

### NurbsCurve::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 t, usize order) -> CurveDerivatives
```

**Eingabe:**

- `t` (f64): Parameter in domain
- `order` (usize): Höchste Ableitung, höchstens MAX_DERIVATIVE_ORDER

**Ausgabe:** [CurveDerivatives](#curvederivatives): Punkt und Ableitungen bis order

Mit den Basisfunktionen N_r und den Kontrollpunkten P_r, r = 0 … p: nicht rational C^(k) = Σ_r N_r^(k) · P_r; rational erst homogen A^(k) und w^(k), dann C^(k) = (A^(k) − Σ_{i=1..k} binom(k, i) · w^(i) · C^(k−i)) / w^(0), aufsteigend in k (z. B. Piegl–Tiller A4.2). Summiert wird in fester Reihenfolge, damit das Ergebnis bitgenau reproduzierbar ist.

Periodisch wird t zuerst mit `reduce` geholt; außerhalb des Knotenbereichs einer offenen Richtung gilt die Fortsetzung B + s · D + φ(s) · E aus den Randdaten am Ende des Knotenbereichs, mit den Ableitungen von φ im Übergang bzw. auf dem Strahl. An Knoten gilt das Intervall rechts, an der Grenze zwischen Knotenbereich, Übergang und Strahl das Stück näher am Knotenbereich. Wegen C2 sind Punkt, erste und zweite Ableitung an jedem Knoten beidseitig gleich; die Regel entscheidet nur über die dritte.

**Ruft auf:** [KnotVector::reduce](#knotvectorreduce), [KnotVector::span](#knotvectorspan), [KnotVector::basis](#knotvectorbasis), [Basis::at](#basisat)

### NurbsCurve::domain

*nur im Text beschrieben*

```
def domain(f64 t0, f64 t1) -> CurveDomain
```

**Eingabe:**

- `t0` (f64): Anfang des angefragten Bereichs
- `t1` (f64): Ende des angefragten Bereichs

**Ausgabe:** [CurveDomain](#curvedomain): Der reguläre Teil von [t0, t1] mit dem Grund an jedem Ende

Knotenbereich und Fortsetzung, soweit sie regulär ist: im Übergang regulär, wenn |D|² + ℓ/2 · min(E · D, 0) > 0, auf dem Strahl mit der festen Richtung D + ℓ/2 · E; sonst endet der Bereich mit `Folds`. Periodisch ist der Bereich periodisch und unbegrenzt.

**Ruft auf:** nichts, was die Architektur nennt

### NurbsCurve::eval

*nur im Text beschrieben*

```
def eval(f64 t) -> Vec3
```

**Eingabe:**

- `t` (f64): Parameter in domain

**Ausgabe:** [Vec3](#vec3): Punkt der Kurve

Punkt der Kurve bei t. Periodisch wird t zuerst mit `reduce` geholt; außerhalb des Knotenbereichs einer offenen Richtung gilt die Fortsetzung B + s · D + φ(s) · E aus den Randdaten am Ende des Knotenbereichs, mit den Ableitungen von φ im Übergang bzw. auf dem Strahl. An Knoten gilt das Intervall rechts, an der Grenze zwischen Knotenbereich, Übergang und Strahl das Stück näher am Knotenbereich.

Kosten: `basis` plus O(p · k), bikubisch 0,05 bis 0,1 µs, ohne Allokation.

**Ruft auf:** [KnotVector::reduce](#knotvectorreduce), [KnotVector::span](#knotvectorspan), [KnotVector::basis](#knotvectorbasis), [Basis::at](#basisat)

### NurbsCurve::length

*nur im Text beschrieben*

```
def length(f64 t0, f64 t1) -> Result<f64, SolveError>
```

**Eingabe:**

- `t0` (f64): Anfang
- `t1` (f64): Ende

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Bogenlänge oder Scheitern der Quadratur

Bogenlänge über [t0, t1] wie im Trait, mit der Quadratur der Numerik je Span.

**Ruft auf:** [CurveEval::spans](#curveevalspans), [Quadrature::integrate](#quadratureintegrate)

### NurbsCurve::new

```
def new(KnotVector knots, Vec3 points[], f64 weights[]) -> Result<NurbsCurve, NurbsError>
```

**Eingabe:**

- `knots` ([KnotVector](#knotvector)): Knotenvektor, schon geprüft
- `points` ([Vec3](#vec3)[]): knots.count Kontrollpunkte
- `weights` (f64[]): Leer oder ein Gewicht je Kontrollpunkt

**Ausgabe:** Result&lt;[NurbsCurve](#nurbscurve), [NurbsError](#nurbserror)&gt;: Die Kurve oder der erste Verstoß

Prüft die Anzahl der Kontrollpunkte gegen die Knoten (`PointCount`), die Gewichte mit `check_weights` und die Regularität: je Knotenintervall die Bernstein-Form und die Koeffizienten des Zählers der Ableitung (P_{k+1} − P_k, rational w · H′ − w′ · H vom Grad 2a − 1); liegen sie in einem Kegel mit halbem Winkel unter π/2, ist das Stück regulär, sonst wird halbiert bis zur Tiefe `REGULARITY_MAX_DEPTH`. Bleibt ein Stück unbewiesen, `Singular` bei (t, 0) in seiner Mitte.

Eine NURBS entsteht nur über diesen Konstruktor; weil Geometrie unveränderlich ist, gelten die Invarianten danach für immer.

**Ruft auf:** [KnotVector::count](#knotvectorcount), [KnotVector::check\_weights](#knotvectorcheck_weights), [SegmentBuffer::subdivided](#segmentbuffersubdivided)

### NurbsCurve::period

*nur im Text beschrieben*

```
def period -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Periode oder leer

[`KnotVector::period`](#knotvectorperiod) der Knoten.

**Ruft auf:** [KnotVector::period](#knotvectorperiod)

### NurbsCurve::rational?

```
def rational? -> bool
```

**Eingabe:** keine

**Ausgabe:** bool: Ob die Kurve Gewichte hat

Wahr, wenn `weights` nicht leer ist. Rational ist ein Merkmal mit schnellem Pfad, kein eigener Typ.

**Ruft auf:** nichts, was die Architektur nennt

### NurbsCurve::spans

*nur im Text beschrieben*

```
def spans(f64 t0, f64 t1) -> f64[]
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs
- `t1` (f64): Ende des Bereichs

**Ausgabe:** f64[]: Grenzen der Spans, aufsteigend, mit t0 und t1

Grenzen der Stücke, die den Bereich schneiden: ein Knotenintervall wird in m = max(1, ⌈(p − 1) / (`SPAN_REFERENCE_DEGREE` − 1)⌉) gleiche Teile geteilt, ein Übergang ist ein Span, ein Strahl ein Span bis zum Rand. So hat ein Span im Mittel nicht mehr Extrema als ein kubischer, und die Konstanten pro Span gelten für jeden Grad.

**Ruft auf:** [KnotVector::knot](#knotvectorknot)

### NurbsCurve::tangent\_cone

*nur im Text beschrieben*

```
def tangent_cone(f64 t0, f64 t1) -> NormalCone
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs
- `t1` (f64): Ende des Bereichs

**Ausgabe:** [NormalCone](#normalcone): Kegel, der alle Richtungen von C′ über [t0, t1] enthält

Stücke wie bei der Box, zugeschnitten; je Stück die Koeffizienten der Ableitung ohne konstante positive Faktoren (nicht rational P_{k+1} − P_k, rational der Zähler w H′ − w′ H vom Grad 2a − 1, im Übergang D und D + ℓ/2 · E, auf dem Strahl die feste Richtung, mit Vorzeichen nach Seite); Kegel aus den Koeffizienten mit [`NormalBuffer::cone`](#normalbuffercone), zusammengesetzt mit [`NormalCone::merged`](#normalconemerged).

Für die Normalenkegel von Extrusion und Revolution. Kosten wie die Box plus O(Grad²) für den rationalen Zähler, ohne Allokation.

**Ruft auf:** [SegmentBuffer::subdivided](#segmentbuffersubdivided), [NormalBuffer::cone](#normalbuffercone), [NormalCone::merged](#normalconemerged)

### NurbsCurve::transformed

*nur im Text beschrieben*

```
def transformed(Transform t) -> Curve
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung

**Ausgabe:** [Curve](#curve_1): Die bewegte NURBS

Eine neue NURBS mit `apply_point` auf jedem Kontrollpunkt, Knoten und Gewichte unverändert. Rationale B-Splines sind invariant unter affinen Abbildungen, und eine starre Bewegung erhält alle Invarianten; der Konstruktor prüft deshalb nicht neu.

**Ruft auf:** [Transform::apply\_point](#transformapply_point)

## NurbsCurve2

*class* `NurbsCurve2` · Modul `Geometrie` · Quelle: nurbs.md

Wie [`NurbsCurve`](#nurbscurve), mit Vec2 statt Vec3 und Box2 statt Box3: eine B-Spline-Kurve im Parameterraum einer Surface, Variante `Nurbs2` von [`PCurve`](#pcurve_1). Die Implementierung wird mit [`NurbsCurve`](#nurbscurve) geteilt, z. B. über Generics. Invarianten und wer sie herstellt wie bei [`NurbsCurve`](#nurbscurve).

**Größe:** 88 B + 8 B pro Knoten + 16 B pro Kontrollpunkt + 8 B pro Gewicht (Heap); z. B. 20 Kontrollpunkte etwa 0,5 KB

**Implementiert:** [PCurveEval](#pcurveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `knots` | [KnotVector](#knotvector) | 40 B + 8 B pro Knoten (Heap) | Knotenvektor mit Grad und Periodizität. |
| `points` | [Vec2](#vec2)[] | 24 B + 16 B pro Element (Heap); knots.count Elemente | Die Kontrollpunkte in (u, v). |
| `weights` | f64[] | 24 B + 8 B pro Element (Heap); leer oder knots.count | Gewichte; leer heißt nicht rational. |

**Methoden:** [box](#nurbscurve2box) · [derivatives](#nurbscurve2derivatives) · [domain](#nurbscurve2domain) · [eval](#nurbscurve2eval) · [new](#nurbscurve2new) · [period](#nurbscurve2period) · [rational?](#nurbscurve2rational) · [shifted](#nurbscurve2shifted) · [spans](#nurbscurve2spans)

### NurbsCurve2::box

*nur im Text beschrieben*

```
def box(f64 t0, f64 t1) -> Box2
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs
- `t1` (f64): Ende des Bereichs

**Ausgabe:** [Box2](#box2): Konservative Box des Bilds von [t0, t1]

Bereich zerlegen (periodisch: mindestens eine Periode wird die ganze Periode, sonst Anfang mit `reduce` holen und an k_N teilen; dann mit den Stücken schneiden), je Stück die Bernstein-Form mit `subdivided` auf den Teil zuschneiden und die Hülle der Kontrollpunkte nehmen (rational die projizierten Punkte), reicht der Teil in einen Strahl, unbeschränkt; zusammensetzen in der Reihenfolge der Stücke und erweitern um die Parameterauflösung an der größten Koordinate der Box.

Die Boxen schrumpfen mit dem Bereich und sind geschachtelt; darauf beruht die Unterteilung bei der Suche nach Startpunkten. Ohne Cache, ohne Allokation.

**Ruft auf:** [KnotVector::reduce](#knotvectorreduce), [SegmentBuffer::subdivided](#segmentbuffersubdivided), [Box2::union](#box2union), [Box2::expanded](#box2expanded)

### NurbsCurve2::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 t, usize order) -> PCurveDerivatives
```

**Eingabe:**

- `t` (f64): Parameter in domain
- `order` (usize): Höchste Ableitung, höchstens MAX_DERIVATIVE_ORDER

**Ausgabe:** [PCurveDerivatives](#pcurvederivatives): Punkt und Ableitungen bis order

Mit den Basisfunktionen N_r und den Kontrollpunkten P_r, r = 0 … p: nicht rational C^(k) = Σ_r N_r^(k) · P_r; rational erst homogen A^(k) und w^(k), dann C^(k) = (A^(k) − Σ_{i=1..k} binom(k, i) · w^(i) · C^(k−i)) / w^(0), aufsteigend in k (z. B. Piegl–Tiller A4.2). Summiert wird in fester Reihenfolge, damit das Ergebnis bitgenau reproduzierbar ist.

Periodisch wird t zuerst mit `reduce` geholt; außerhalb des Knotenbereichs einer offenen Richtung gilt die Fortsetzung B + s · D + φ(s) · E aus den Randdaten am Ende des Knotenbereichs, mit den Ableitungen von φ im Übergang bzw. auf dem Strahl. An Knoten gilt das Intervall rechts, an der Grenze zwischen Knotenbereich, Übergang und Strahl das Stück näher am Knotenbereich. Wegen C2 sind Punkt, erste und zweite Ableitung an jedem Knoten beidseitig gleich; die Regel entscheidet nur über die dritte.

**Ruft auf:** [KnotVector::reduce](#knotvectorreduce), [KnotVector::span](#knotvectorspan), [KnotVector::basis](#knotvectorbasis), [Basis::at](#basisat)

### NurbsCurve2::domain

*nur im Text beschrieben*

```
def domain(f64 t0, f64 t1) -> CurveDomain
```

**Eingabe:**

- `t0` (f64): Anfang des angefragten Bereichs
- `t1` (f64): Ende des angefragten Bereichs

**Ausgabe:** [CurveDomain](#curvedomain): Der reguläre Teil von [t0, t1] mit dem Grund an jedem Ende

Knotenbereich und Fortsetzung, soweit sie regulär ist: im Übergang regulär, wenn |D|² + ℓ/2 · min(E · D, 0) > 0, auf dem Strahl mit der festen Richtung D + ℓ/2 · E; sonst endet der Bereich mit `Folds`. Periodisch ist der Bereich periodisch und unbegrenzt.

**Ruft auf:** nichts, was die Architektur nennt

### NurbsCurve2::eval

*nur im Text beschrieben*

```
def eval(f64 t) -> Vec2
```

**Eingabe:**

- `t` (f64): Parameter in domain

**Ausgabe:** [Vec2](#vec2): Punkt der Kurve

Punkt der Kurve bei t. Periodisch wird t zuerst mit `reduce` geholt; außerhalb des Knotenbereichs einer offenen Richtung gilt die Fortsetzung B + s · D + φ(s) · E aus den Randdaten am Ende des Knotenbereichs, mit den Ableitungen von φ im Übergang bzw. auf dem Strahl. An Knoten gilt das Intervall rechts, an der Grenze zwischen Knotenbereich, Übergang und Strahl das Stück näher am Knotenbereich.

Kosten: `basis` plus O(p · k), bikubisch 0,05 bis 0,1 µs, ohne Allokation.

**Ruft auf:** [KnotVector::reduce](#knotvectorreduce), [KnotVector::span](#knotvectorspan), [KnotVector::basis](#knotvectorbasis), [Basis::at](#basisat)

### NurbsCurve2::new

```
def new(KnotVector knots, Vec2 points[], f64 weights[]) -> Result<NurbsCurve2, NurbsError>
```

**Eingabe:**

- `knots` ([KnotVector](#knotvector)): Knotenvektor, schon geprüft
- `points` ([Vec2](#vec2)[]): knots.count Kontrollpunkte
- `weights` (f64[]): Leer oder ein Gewicht je Kontrollpunkt

**Ausgabe:** Result&lt;[NurbsCurve2](#nurbscurve2), [NurbsError](#nurbserror)&gt;: Die Kurve oder der erste Verstoß

Prüft die Anzahl der Kontrollpunkte gegen die Knoten (`PointCount`), die Gewichte mit `check_weights` und die Regularität: je Knotenintervall die Bernstein-Form und die Koeffizienten des Zählers der Ableitung (P_{k+1} − P_k, rational w · H′ − w′ · H vom Grad 2a − 1); liegen sie in einem Kegel mit halbem Winkel unter π/2, ist das Stück regulär, sonst wird halbiert bis zur Tiefe `REGULARITY_MAX_DEPTH`. Bleibt ein Stück unbewiesen, `Singular` bei (t, 0) in seiner Mitte.

Eine NURBS entsteht nur über diesen Konstruktor; weil Geometrie unveränderlich ist, gelten die Invarianten danach für immer. Die Implementierung wird mit [`NurbsCurve`](#nurbscurve) geteilt, z. B. über Generics.

**Ruft auf:** [KnotVector::count](#knotvectorcount), [KnotVector::check\_weights](#knotvectorcheck_weights), [SegmentBuffer::subdivided](#segmentbuffersubdivided)

### NurbsCurve2::period

*nur im Text beschrieben*

```
def period -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Periode oder leer

[`KnotVector::period`](#knotvectorperiod) der Knoten.

**Ruft auf:** [KnotVector::period](#knotvectorperiod)

### NurbsCurve2::rational?

```
def rational? -> bool
```

**Eingabe:** keine

**Ausgabe:** bool: Ob die Kurve Gewichte hat

Wahr, wenn `weights` nicht leer ist. Rational ist ein Merkmal mit schnellem Pfad, kein eigener Typ.

**Ruft auf:** nichts, was die Architektur nennt

### NurbsCurve2::shifted

*nur im Text beschrieben*

```
def shifted(Vec2 d) -> PCurve
```

**Eingabe:**

- `d` ([Vec2](#vec2)): Verschiebung in (u, v)

**Ausgabe:** [PCurve](#pcurve_1): Dieselbe Kurve, um d verschoben

Addiert d auf jeden Kontrollpunkt; Knoten und Gewichte bleiben. Für das Ausrichten auf periodischen Surfaces.

**Ruft auf:** [Vec2::+](#vec2_2)

### NurbsCurve2::spans

*nur im Text beschrieben*

```
def spans(f64 t0, f64 t1) -> f64[]
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs
- `t1` (f64): Ende des Bereichs

**Ausgabe:** f64[]: Grenzen der Spans, aufsteigend, mit t0 und t1

Grenzen der Stücke, die den Bereich schneiden: ein Knotenintervall wird in m = max(1, ⌈(p − 1) / (`SPAN_REFERENCE_DEGREE` − 1)⌉) gleiche Teile geteilt, ein Übergang ist ein Span, ein Strahl ein Span bis zum Rand. So hat ein Span im Mittel nicht mehr Extrema als ein kubischer, und die Konstanten pro Span gelten für jeden Grad.

**Ruft auf:** [KnotVector::knot](#knotvectorknot)

## NurbsError

*enum* `NurbsError` · Modul `Geometrie` · Quelle: nurbs.md

Verstöße gegen die Invarianten einer NURBS, geliefert von den Konstruktoren und von [`KnotVector::new`](#knotvectornew), jeweils der erste in der Reihenfolge der Prüfung.

**Größe:** 24 B (größte Variante 16 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Degree` | usize degree | 8 B | Grad 0 oder über `MAX_NURBS_DEGREE`. |
| `KnotOrder` | usize index | 8 B | knots[index] < knots[index − 1]. |
| `NotClamped` | – | 0 B | Offen: Ein Endknoten hat nicht die Vielfachheit degree + 1. |
| `EmptyRange` | – | 0 B | Der Knotenbereich hat die Länge 0. |
| `Multiplicity` | f64 knot, usize multiplicity | 16 B | Knoten mit Vielfachheit über degree − 2: Krümmungssprung oder Knick. |
| `KnotsTooClose` | usize index | 8 B | knots[index] und knots[index + 1] verschieden, aber innerhalb der Parameterauflösung. |
| `TooFewPoints` | usize count | 8 B | Weniger als degree + 1 Kontrollpunkte. |
| `PointCount` | usize expected, usize actual | 16 B | Anzahl der Kontrollpunkte passt nicht zu den Knoten. |
| `WeightCount` | usize expected, usize actual | 16 B | Anzahl der Gewichte ist weder 0 noch die der Kontrollpunkte. |
| `Weight` | usize index | 8 B | Gewicht ≤ 0. |
| `Singular` | [Vec2](#vec2) at | 16 B | Regularität nicht nachweisbar bei (u, v), bei Kurven (t, 0). |

## NurbsSurface

*class* `NurbsSurface` · Modul `Geometrie` · Quelle: nurbs.md

Rationale oder nicht rationale B-Spline-Fläche, Variante `Nurbs` von [`Surface`](#surface_1) (geteilt über `Shared<NurbsSurface>`). Erzeugt von den Fits (z. B. [`BlendSurface`](#blendsurface)), von [`CornerPatch`](#cornerpatch) und vom Import. Invarianten 1 bis 7 der NURBS je Richtung, dazu Pole nur als bitgleiche Reihe von Kontrollpunkten an einer Seite einer offenen Richtung; hergestellt von `new`, das auch `poles` setzt. Der Cache `regular` ändert kein Ergebnis und ist deterministisch.

**Größe:** 176 B + 8 B pro Knoten + 24 B pro Kontrollpunkt + 8 B pro Gewicht (Heap); bikubisch 10 × 10 etwa 2,7 KB, rational 3,5 KB

**Implementiert:** [SurfaceEval](#surfaceeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `u_knots` | [KnotVector](#knotvector) | 40 B + 8 B pro Knoten (Heap) | Knoten in u. |
| `v_knots` | [KnotVector](#knotvector) | 40 B + 8 B pro Knoten (Heap) | Knoten in v. |
| `points` | [Vec3](#vec3)[] | 24 B + 24 B pro Element (Heap); u_knots.count · v_knots.count Elemente | Kontrollpunkte zeilenweise, P(i, j) = points[i · v_knots.count + j], i in u. |
| `weights` | f64[] | 24 B + 8 B pro Element (Heap); leer oder wie points | Gewichte, gleich indiziert; leer heißt nicht rational. |
| `poles` | bool[4] | 4 B (gepolstert auf 8 B) | Je Seite in der Reihenfolge von [`SurfaceSide`](#surfaceside), ob die Reihe der Kontrollpunkte dort ein Pol ist. |
| `regular` | [Cache](#cache_1)&lt;[RegularRange](#regularrange)&gt; | etwa 40 B (32 B Wert + Zustand des Cache, gepolstert) | Regulärer Bereich der Fortsetzung je Seite, beim ersten Zugriff gebaut. |

**Methoden:** [box](#nurbssurfacebox) · [derivatives](#nurbssurfacederivatives) · [domain](#nurbssurfacedomain) · [eval](#nurbssurfaceeval) · [new](#nurbssurfacenew) · [normal](#nurbssurfacenormal) · [normal\_cone](#nurbssurfacenormal_cone) · [periods](#nurbssurfaceperiods) · [rational?](#nurbssurfacerational) · [spans](#nurbssurfacespans) · [transformed](#nurbssurfacetransformed)

### NurbsSurface::box

*nur im Text beschrieben*

```
def box(Box2 region) -> Box3
```

**Eingabe:**

- `region` ([Box2](#box2)): Bereich in (u, v)

**Ausgabe:** [Box3](#box3): Konservative Box des Bilds von region

Bereich in Stücke zerlegen (Knotenintervalle, Übergänge, Strahlen, Ecken), je Stück die Bernstein-Form in einen [`PatchBuffer`](#patchbuffer) bauen und mit `subdivided` auf den Teil zuschneiden, die Hülle der Kontrollpunkte nehmen (rational projiziert), bei einem unbeschränkten Strahl unbeschränkt; Vereinigung in der Reihenfolge der Stücke, erweitert um die lineare Auflösung.

Kosten über einem Teil eines Knotenintervalls: Extraktion und Unterteilen je O((p + 1)(q + 1)(p + q)), bikubisch etwa 1 µs, ohne Allokation und ohne Cache.

**Ruft auf:** [KnotVector::reduce](#knotvectorreduce), [PatchBuffer::subdivided](#patchbuffersubdivided), [Box3::union](#box3union), [Box3::expanded](#box3expanded)

### NurbsSurface::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 u, f64 v, usize order) -> SurfaceDerivatives
```

**Eingabe:**

- `u` (f64): Parameter in u
- `v` (f64): Parameter in v
- `order` (usize): Höchste Ordnung, höchstens MAX_DERIVATIVE_ORDER

**Ausgabe:** [SurfaceDerivatives](#surfacederivatives): Punkt und partielle Ableitungen bis order

Nicht rational S^(k,l) = Σ_r N_r^(k)(u) · (Σ_c N_c^(l)(v) · P_rc); rational erst homogen, dann die Rekursion nach Piegl–Tiller A4.4 in der Reihenfolge von [`SurfaceDerivatives`](#surfacederivatives). In der Fortsetzung mit den Ableitungen von φ, an der Seite UMin mit Vorzeichen (−1)^k; Ableitungen entlang des Rands brauchen die Randdaten bis Ordnung 2 quer und bis order entlang.

Kosten bis Ordnung 2: zweimal `basis` plus O((p + 1)(q + 1) · 6) Operationen auf Punkten, bikubisch etwa 0,2 µs.

**Ruft auf:** [KnotVector::reduce](#knotvectorreduce), [KnotVector::span](#knotvectorspan), [KnotVector::basis](#knotvectorbasis), [Basis::at](#basisat)

### NurbsSurface::domain

*nur im Text beschrieben*

```
def domain(Box2 within) -> Domain
```

**Eingabe:**

- `within` ([Box2](#box2)): Angefragter Bereich, darf unbeschränkt sein

**Ausgabe:** [Domain](#domain): Der reguläre Teil von within mit dem Grund an jeder Seite

Knotenbereich und Fortsetzung bis zum regulären Bereich (`Folds`), periodische Richtungen periodisch; an einer Seite mit Pol endet der Bereich mit `Pole`. Den regulären Bereich je Seite berechnet `regular` einmal über den Cache.

**Ruft auf:** [Cache::get\_or\_build](#cacheget_or_build)

### NurbsSurface::eval

*nur im Text beschrieben*

```
def eval(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Parameter in u
- `v` (f64): Parameter in v

**Ausgabe:** [Vec3](#vec3): Punkt der Fläche

Punkt bei (u, v), über die Basisfunktionen beider Richtungen, innen über v, außen über u summiert. Periodisch wird jeder Parameter zuerst mit `reduce` geholt; außerhalb des Knotenbereichs einer offenen Richtung gilt die Fortsetzung B + s · D + φ(s) · E aus den Randdaten am Ende des Knotenbereichs, mit den Ableitungen von φ im Übergang bzw. auf dem Strahl. An Knoten gilt das Intervall rechts, an der Grenze zwischen Knotenbereich, Übergang und Strahl das Stück näher am Knotenbereich. An einer Ecke gilt die Fortsetzung in u, dann in v.

**Ruft auf:** [KnotVector::reduce](#knotvectorreduce), [KnotVector::span](#knotvectorspan), [KnotVector::basis](#knotvectorbasis), [Basis::at](#basisat)

### NurbsSurface::new

```
def new(KnotVector u_knots, KnotVector v_knots, Vec3 points[], f64 weights[]) -> Result<NurbsSurface, NurbsError>
```

**Eingabe:**

- `u_knots` ([KnotVector](#knotvector)): Knoten in u
- `v_knots` ([KnotVector](#knotvector)): Knoten in v
- `points` ([Vec3](#vec3)[]): Kontrollpunkte zeilenweise
- `weights` (f64[]): Leer oder ein Gewicht je Kontrollpunkt

**Ausgabe:** Result&lt;[NurbsSurface](#nurbssurface), [NurbsError](#nurbserror)&gt;: Die Fläche oder der erste Verstoß

Prüft in dieser Reihenfolge und liefert den ersten Verstoß: Anzahl der Kontrollpunkte und Gewichte (`check_weights`); Pole (für jede Seite einer offenen Richtung, ob die Reihe bitgleich ein Punkt ist, dann wird `poles` gesetzt); Regularität je Paar von Knotenintervallen über die Koeffizienten des Zählers der Normale wie beim Normalenkegel, an einem Pol mit herausgeteiltem Faktor, mit Halbieren bis `REGULARITY_MAX_DEPTH`, sonst `Singular` bei der Mitte des Stücks.

Konservativ: Eine Fläche, die auf engem Raum fast singulär ist, kann abgelehnt werden. Kosten: bikubisch je Paar von Intervallen 36 Koeffizienten aus etwa 144 Kreuzprodukten, bei 7 × 7 Intervallen etwa 7.000 Kreuzprodukte, einige µs, einmal pro Objekt.

**Ruft auf:** [KnotVector::count](#knotvectorcount), [KnotVector::check\_weights](#knotvectorcheck_weights), [PatchBuffer::normal\_coefficients](#patchbuffernormal_coefficients), [NormalBuffer::cone](#normalbuffercone), [PatchBuffer::subdivided](#patchbuffersubdivided)

### NurbsSurface::normal

*nur im Text beschrieben*

```
def normal(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Parameter in u
- `v` (f64): Parameter in v

**Ausgabe:** [Vec3](#vec3): Einheitsnormale

S_u × S_v normiert. An einem Pol der Grenzwert entlang der Parameterlinie in den Pol: an VMin S_uv × S_v, an VMax −(S_uv × S_v), an UMin S_u × S_uv, an UMax −(S_u × S_uv), jeweils normiert; dass er nicht null ist, sichert die Regularität.

**Ruft auf:** [NurbsSurface::derivatives](#nurbssurfacederivatives), [Vec3::cross](#vec3cross), [Vec3::normalized](#vec3normalized)

### NurbsSurface::normal\_cone

*nur im Text beschrieben*

```
def normal_cone(Box2 region) -> NormalCone
```

**Eingabe:**

- `region` ([Box2](#box2)): Bereich in (u, v)

**Ausgabe:** [NormalCone](#normalcone): Kegel, der alle Normalen über region enthält

Stücke wie bei der Box, zugeschnitten; je Stück die Koeffizienten des Zählers der Normale (`normal_coefficients`: nicht rational S_u × S_v vom Grad (2a − 1, 2b − 1), rational w · (H_u × H_v) − w_v · (H_u × H) − w_u · (H × H_v) vom Grad (3a − 1, 3b − 1), auf dem Strahl A + σ · C, an einem Pol mit herausgeteiltem Faktor); Kegel daraus mit [`NormalBuffer::cone`](#normalbuffercone); zusammensetzen mit [`NormalCone::merged`](#normalconemerged).

Kosten: O(p² q²) Kreuzprodukte, bikubisch 1 bis 3 µs, rational etwa das Dreifache; der [`NormalBuffer`](#normalbuffer) liegt mit 26 KB auf dem Stack.

**Ruft auf:** [PatchBuffer::subdivided](#patchbuffersubdivided), [PatchBuffer::normal\_coefficients](#patchbuffernormal_coefficients), [NormalBuffer::cone](#normalbuffercone), [NormalCone::merged](#normalconemerged)

### NurbsSurface::periods

*nur im Text beschrieben*

```
def periods -> (f64?, f64?)
```

**Eingabe:** keine

**Ausgabe:** (f64?, f64?): Periode in u und in v

[`KnotVector::period`](#knotvectorperiod) je Richtung.

**Ruft auf:** [KnotVector::period](#knotvectorperiod)

### NurbsSurface::rational?

```
def rational? -> bool
```

**Eingabe:** keine

**Ausgabe:** bool: Ob die Fläche Gewichte hat

Wahr, wenn `weights` nicht leer ist.

**Ruft auf:** nichts, was die Architektur nennt

### NurbsSurface::spans

*nur im Text beschrieben*

```
def spans(Box2 region) -> (f64[], f64[])
```

**Eingabe:**

- `region` ([Box2](#box2)): Bereich in (u, v)

**Ausgabe:** (f64[], f64[]): Grenzen der Spans in u und in v

Je Richtung wie bei [`NurbsCurve::spans`](#nurbscurvespans) mit dem Grad dieser Richtung: Knotenintervalle in m gleiche Teile geteilt, Übergang ein Span, Strahl ein Span bis zum Rand.

**Ruft auf:** [KnotVector::knot](#knotvectorknot)

### NurbsSurface::transformed

*nur im Text beschrieben*

```
def transformed(Transform t) -> Surface
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung

**Ausgabe:** [Surface](#surface_1): Die bewegte NURBS

Eine neue NURBS mit `apply_point` auf jedem Kontrollpunkt, Knoten und Gewichte unverändert; ohne neue Prüfung. `regular` wird übernommen, wenn er schon gebaut ist, damit die bewegte Fläche dieselben Bits für ihren Bereich hat.

**Ruft auf:** [Transform::apply\_point](#transformapply_point)

## OffsetCurve

*class* `OffsetCurve` · Modul `Geometrie` · Quelle: geometrie.md

Prozeduraler, exakter Offset C(t) = B(t) + d · m(t) einer ebenen Kurve in ihrer Ebene, mit m = (p × B′) / |p × B′| der Richtung nach links von der Seite von `plane_normal` p aus gesehen. Weil B in der Ebene liegt, ist C′ = (1 − d κ) · B′, ein positives Vielfaches von B′. Gefaltet zu Line bzw. Circle, wo möglich; Profile von Extrusionen dürfen OffsetCurves sein. Invarianten: `base` liegt innerhalb der linearen Auflösung in einer Ebene senkrecht zu `plane_normal`; 1 − distance · κ > 0 im geprüften Bereich; hergestellt von `new`. Modul Geometrie.

**Größe:** 160 B (128 B + 24 B + 8 B)

**Implementiert:** [CurveEval](#curveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `base` | [Curve](#curve_1) | 128 B | Die versetzte Kurve, geteilt; liegt in einer Ebene senkrecht zu `plane_normal`. |
| `plane_normal` | [Vec3](#vec3) | 24 B | Einheitsnormale der Ebene, in der versetzt wird, z. B. die Richtung einer Extrusion. |
| `distance` | f64 | 8 B | Abstand; positiv nach links, wie die Region links eines Loops. |

**Methoden:** [box](#offsetcurvebox) · [derivatives](#offsetcurvederivatives) · [eval](#offsetcurveeval) · [length](#offsetcurvelength) · [new](#offsetcurvenew) · [period](#offsetcurveperiod) · [spans](#offsetcurvespans) · [tangent\_cone](#offsetcurvetangent_cone) · [transformed](#offsetcurvetransformed)

### OffsetCurve::box

*nur im Text beschrieben*

```
def box(f64 t0, f64 t1) -> Box3
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [Box3](#box3): Box der Basis, je Achse vergrößert.

Vergrößert `base.box(t0, t1)` je Achse e_k um |d| · √(1 − (p · e_k)²), weil m ein Einheitsvektor senkrecht zu p ist.

**Ruft auf:** [CurveEval::box](#curveevalbox)

### OffsetCurve::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 t, usize order) -> CurveDerivatives
```

**Eingabe:**

- `t` (f64): Parameter.
- `order` (usize): Höchste Ordnung, höchstens `MAX_DERIVATIVE_ORDER` − 1.

**Ausgabe:** [CurveDerivatives](#curvederivatives): Ableitungen des Offsets.

C^(k) = B^(k) + d · m^(k) mit M^(k) = p × B^(k+1) und den Formeln der Normierung wie bei der OffsetSurface in einer Variablen, aus einem Aufruf `base.derivatives(t, order + 1)`. Vorbedingung: `order` ≤ `MAX_DERIVATIVE_ORDER` − 1.

**Ruft auf:** [CurveEval::derivatives](#curveevalderivatives), [Vec3::cross](#vec3cross)

### OffsetCurve::eval

```
def eval(f64 t) -> Vec3
```

**Eingabe:**

- `t` (f64): Parameter der Basis.

**Ausgabe:** [Vec3](#vec3): base(t) + distance · m(t).

Berechnet base(t) + distance · m(t) mit m = (plane_normal × base′(t)) / |plane_normal × base′(t)|.

**Ruft auf:** [CurveEval::derivatives](#curveevalderivatives), [Vec3::cross](#vec3cross), [Vec3::normalized](#vec3normalized)

### OffsetCurve::length

*nur im Text beschrieben*

```
def length(f64 t0, f64 t1) -> Result<f64, SolveError>
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Bogenlänge.

Quadratur wie im Trait.

**Ruft auf:** [Quadrature::integrate](#quadratureintegrate)

### OffsetCurve::new

```
def new(Curve base, Vec3 plane_normal, f64 distance, f64 t0, f64 t1) -> Result<OffsetCurve, OffsetError>
```

**Eingabe:**

- `base` ([Curve](#curve_1)): Ebene Basis.
- `plane_normal` ([Vec3](#vec3)): Normale der Ebene.
- `distance` (f64): Abstand nach links.
- `t0` (f64): Anfang des Bereichs, in dem der Offset gebraucht wird.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** Result&lt;[OffsetCurve](#offsetcurve), [OffsetError](#offseterror)&gt;: Der Offset oder der Fehler mit der Stelle.

Prüft wie [`OffsetSurface::new`](#offsetsurfacenew) die Krümmung mit Vorzeichen κ von `base` in der Ebene über [t0, t1] (positiv, wo `base` nach links dreht): 1 − distance · κ > 0.

Vorbedingung: `base` liegt in einer Ebene senkrecht zu `plane_normal`. Scheitert mit `OffsetError::TooCurved` mit u = t.

**Ruft auf:** nichts, was die Architektur nennt

### OffsetCurve::period

*nur im Text beschrieben*

```
def period -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Periode der Basis.

Liefert `base.period`.

**Ruft auf:** [CurveEval::period](#curveevalperiod)

### OffsetCurve::spans

*nur im Text beschrieben*

```
def spans(f64 t0, f64 t1) -> f64[]
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** f64[]: Spans der Basis.

Liefert `base.spans(t0, t1)`.

**Ruft auf:** [CurveEval::spans](#curveevalspans)

### OffsetCurve::tangent\_cone

*nur im Text beschrieben*

```
def tangent_cone(f64 t0, f64 t1) -> NormalCone
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [NormalCone](#normalcone): Tangentenkegel der Basis.

Liefert `base.tangent_cone(t0, t1)`, weil C′ die Richtung von B′ hat.

**Ruft auf:** [CurveEval::tangent\_cone](#curveevaltangent_cone)

### OffsetCurve::transformed

*nur im Text beschrieben*

```
def transformed(Transform t) -> Curve
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung.

**Ausgabe:** [Curve](#curve_1): Offset der transformierten Basis.

Liefert den Offset von `base.transformed(t)` mit `t.apply_vector(p)` und −d bei `t.mirror?`, sonst d, aus demselben Grund wie bei der OffsetSurface.

**Ruft auf:** [CurveEval::transformed](#curveevaltransformed), [Transform::apply\_vector](#transformapply_vector), [Transform::mirror?](#transformmirror)

## OffsetError

*enum* `OffsetError` · Modul `Geometrie` · Quelle: geometrie.md

Scheitern der Konstruktoren [`OffsetSurface::new`](#offsetsurfacenew), [`OffsetCurve::new`](#offsetcurvenew) und von [`Surface::offset`](#surfaceoffset): ein lokal ungültiger Offset, bei dem |distance| den Krümmungsradius auf der konkaven Seite erreicht. Ungültige Offsets werden nicht gebaut. Modul Geometrie.

**Größe:** 24 B (16 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `TooCurved` | [Vec2](#vec2) uv | 16 B | 1 − distance · κ ≤ 0 bei uv (bei Kurven u = t); bei Cylinder, Sphere, Torus und Blend auch ein Radius ≤ 0. |

## OffsetSurface

*class* `OffsetSurface` · Modul `Geometrie` · Quelle: geometrie.md

Prozeduraler, exakter Offset O(u, v) = B(u, v) + d · n(u, v) einer Basis, deren Offset nicht im eigenen Typ darstellbar ist (NURBS, Blend mit Chamfer-Querschnitt, später Sweep entlang eines gekrümmten Pfads); alle anderen Typen faltet [`Surface::offset`](#surfaceoffset). Offsets werden nie angenähert, weil ein Fit nahe hoher Krümmung schwingt. Gleiche Parametrisierung wie die Basis, Normale gleich der Basis, `domain` der Bereich der Basis, gekürzt bei `Focal`. Invariante: 1 − distance · κ > 0 für beide Hauptkrümmungen κ in der beim Bau geprüften Region; hergestellt von `new`. Globale Selbstschnitte behandelt die Operation. Modul Geometrie.

**Größe:** 136 B (128 B + 8 B)

**Implementiert:** [SurfaceEval](#surfaceeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `base` | [Surface](#surface_1) | 128 B | Die Basis, geteilt; nur Typen ohne eigenen Offset-Typ. |
| `distance` | f64 | 8 B | Abstand entlang der Normale der Basis; negativ: gegen die Normale. |

**Methoden:** [box](#offsetsurfacebox) · [derivatives](#offsetsurfacederivatives) · [eval](#offsetsurfaceeval) · [new](#offsetsurfacenew) · [normal](#offsetsurfacenormal) · [normal\_cone](#offsetsurfacenormal_cone) · [periods](#offsetsurfaceperiods) · [spans](#offsetsurfacespans) · [transformed](#offsetsurfacetransformed)

### OffsetSurface::box

*nur im Text beschrieben*

```
def box(Box2 region) -> Box3
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** [Box3](#box3): Box der Basis, vergrößert um d mal die Box der Normalenrichtungen.

Vergrößert `base.box(region)` um d mal die Box der Richtungen im Kegel c = `base.normal_cone(region)`: je Achse e_k mit γ_k = ∠(c.axis, e_k) liegt n · e_k in [cos(min(π, γ_k + α)), cos(max(0, γ_k − α))], α = c.half_angle, bei d < 0 vertauscht. Schmaler als die Vergrößerung um |d|, wo die Basis flach ist.

**Ruft auf:** [SurfaceEval::box](#surfaceevalbox), [SurfaceEval::normal\_cone](#surfaceevalnormal_cone)

### OffsetSurface::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 u, f64 v, usize order) -> SurfaceDerivatives
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.
- `order` (usize): Höchste Ordnung, höchstens `MAX_DERIVATIVE_ORDER` − 1.

**Ausgabe:** [SurfaceDerivatives](#surfacederivatives): Ableitungen des Offsets.

O_(i,j) = B_(i,j) + d · n_(i,j) aus einem Aufruf `base.derivatives(u, v, order + 1)`. Die Ableitungen von n aus N = B_u × B_v nach der Produktregel mit L = |N|: L_x = n · N_x, n_x = (N_x − L_x · n) / L, L_xy = n_y · N_x + n · N_xy, n_xy = (N_xy − L_xy · n − L_x · n_y − L_y · n_x) / L.

Vorbedingung: `order` ≤ `MAX_DERIVATIVE_ORDER` − 1, sonst Bug. Kosten: die der Basis mit einer Ordnung mehr plus O(Ordnung²) Kreuzprodukte.

**Ruft auf:** [SurfaceEval::derivatives](#surfaceevalderivatives), [Vec3::cross](#vec3cross), [Vec3::dot](#vec3dot)

### OffsetSurface::eval

```
def eval(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): base(u, v) + distance · normal(u, v).

Wertet die Basis und ihre Normale aus: base(u, v) + distance · normal(u, v), mit der Parametrisierung der Basis.

**Ruft auf:** [SurfaceEval::eval](#surfaceevaleval), [SurfaceEval::normal](#surfaceevalnormal)

### OffsetSurface::new

```
def new(Surface base, f64 distance, Box2 region) -> Result<OffsetSurface, OffsetError>
```

**Eingabe:**

- `base` ([Surface](#surface_1)): Basis.
- `distance` (f64): Abstand entlang der Normale.
- `region` ([Box2](#box2)): Parameterbereich, in dem der Offset gebraucht wird.

**Ausgabe:** Result&lt;[OffsetSurface](#offsetsurface), [OffsetError](#offseterror)&gt;: Der Offset oder der Fehler mit der Stelle.

Prüft exakt die Krümmung von `base` in `region`: Ist 1 − distance · κ für eine Hauptkrümmung κ irgendwo ≤ 0, wird kein Offset gebaut. Ob ein Ergebnis fast null ist, entscheidet vorher die Operation mit Toleranz.

Scheitert mit `OffsetError::TooCurved` an der Stelle uv. Wie die Krümmungsschranken berechnet werden, ist offen.

**Ruft auf:** nichts, was die Architektur nennt

### OffsetSurface::normal

*nur im Text beschrieben*

```
def normal(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): Die Normale der Basis.

Liefert `base.normal(u, v)`: O_u × O_v = (1 − d κ₁)(1 − d κ₂) · N, und beide Faktoren sind im Bereich positiv. An einem Pol der Basis deren Grenzwert.

**Ruft auf:** [SurfaceEval::normal](#surfaceevalnormal)

### OffsetSurface::normal\_cone

*nur im Text beschrieben*

```
def normal_cone(Box2 region) -> NormalCone
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** [NormalCone](#normalcone): Kegel der Basis.

Liefert `base.normal_cone(region)`: dieselben Normalen.

**Ruft auf:** [SurfaceEval::normal\_cone](#surfaceevalnormal_cone)

### OffsetSurface::periods

*nur im Text beschrieben*

```
def periods -> (f64?, f64?)
```

**Eingabe:** keine

**Ausgabe:** (f64?, f64?): Perioden der Basis.

Liefert `base.periods`.

**Ruft auf:** [SurfaceEval::periods](#surfaceevalperiods)

### OffsetSurface::spans

*nur im Text beschrieben*

```
def spans(Box2 region) -> (f64[], f64[])
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** (f64[], f64[]): Spans der Basis.

Liefert `base.spans(region)`.

**Ruft auf:** [SurfaceEval::spans](#surfaceevalspans)

### OffsetSurface::transformed

*nur im Text beschrieben*

```
def transformed(Transform t) -> Surface
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung.

**Ausgabe:** [Surface](#surface_1): Offset der transformierten Basis.

Liefert den Offset von `base.transformed(t)` mit −d bei `t.mirror?`, sonst d: Unter einer Spiegelung zeigt die Normale der gespiegelten Basis gegen das Bild der alten Normale.

**Ruft auf:** [SurfaceEval::transformed](#surfaceevaltransformed), [Transform::mirror?](#transformmirror)

## PatchBuffer

*value class* `PatchBuffer` · Modul `Geometrie` · Quelle: nurbs.md

Ein Stück einer Fläche in Bernstein-Form über einem Rechteck, in einem Puffer fester Größe auf dem Stack, für Boxen, Normalenkegel und die Prüfung im Konstruktor. Kein Cache. Invariante: (degree_u + 1) · (degree_v + 1) Plätze belegt, zeilenweise wie `NurbsSurface.points`, bei rationalen homogen, alle Gewichte positiv.

**Größe:** 4.664 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `degree_u` | usize | 8 B | Grad in u. |
| `degree_v` | usize | 8 B | Grad in v. |
| `region` | [Box2](#box2) | 32 B | Rechteck in (u, v), über dem das Stück gilt. |
| `points` | [Vec3](#vec3)[PATCH_CAPACITY] | 3.456 B (PATCH_CAPACITY = 144) | Bernstein-Koeffizienten; (degree_u + 1) · (degree_v + 1) belegt. |
| `weights` | f64[PATCH_CAPACITY] | 1.152 B | Gewichte, gleich indiziert. |
| `rational` | bool | 1 B (gepolstert auf 8 B) | Ob das Stück rational ist. |

**Methoden:** [normal\_coefficients](#patchbuffernormal_coefficients) · [subdivided](#patchbuffersubdivided)

### PatchBuffer::normal\_coefficients

```
def normal_coefficients(SurfaceSide? pole) -> NormalBuffer
```

**Eingabe:**

- `pole` ([SurfaceSide](#surfaceside)?): Seite mit Pol, an der der Faktor herausgeteilt wird, oder leer

**Ausgabe:** [NormalBuffer](#normalbuffer): Bernstein-Koeffizienten des Zählers der Normale

Koeffizienten des Zählers der Normale ohne konstante positive Faktoren: nicht rational S_u × S_v über das Produkt der Bernstein-Polynome, rational Ñ = w · (H_u × H_v) − w_v · (H_u × H) − w_u · (H × H_v). An einer Seite mit Pol wird die dort mathematisch verschwindende Reihe auf null gesetzt und der Faktor t bzw. 1 − t herausgeteilt (z. B. an VMin m_{k,l−1} = n / l · c_{k,l}).

**Ruft auf:** [Vec3::cross](#vec3cross)

### PatchBuffer::subdivided

```
def subdivided(Box2 part) -> PatchBuffer
```

**Eingabe:**

- `part` ([Box2](#box2)): Teilrechteck von region

**Ausgabe:** [PatchBuffer](#patchbuffer): Dasselbe Stück über part

Dasselbe Stück über part ⊆ region, mit de Casteljau erst in u, dann in v. Ohne Allokation.

**Ruft auf:** nichts, was die Architektur nennt

## PCurve

*enum* `PCurve` · Modul `Geometrie` · Quelle: geometrie.md

Kurve im Parameterraum einer Surface, t → (u, v), gehört in der Topologie zur Lane. Sie kennt weder Surface noch Curve; welche dazugehören, ergibt sich aus der Lane (Ausnahme: [`IntersectionPCurve`](#intersectionpcurve)). Invariante (Parametrisierung der PCurve): Sie läuft in Richtung der Edge, nicht der Lane, und hat denselben Parameter wie die Curve der Edge, d. h. Surface(PCurve(t)) liegt für jedes t in [`t0`, `t1`] höchstens die Toleranz der Edge von Curve(t) entfernt; hergestellt von dem, der die Edge erzeugt. Auf periodischen Surfaces ist sie entrollt und springt nicht. Jede Variante implementiert `PCurveEval`, das Enum gibt mit einem `match` weiter. Modul Geometrie.

**Größe:** 72 B (größte inline Variante Ellipse2: 64 B, + 8 B Tag)

**Implementiert:** [PCurveEval](#pcurveeval)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Line2` | [Line2](#line2) | 32 B | Gerade in (u, v) mit wählbarer Geschwindigkeit, z. B. Helix auf einem Cylinder. |
| `Circle2` | [Circle2](#circle2) | 56 B | Kreis in (u, v), auch im Uhrzeigersinn. |
| `Ellipse2` | [Ellipse2](#ellipse2) | 64 B | Ellipse in (u, v). |
| `Nurbs2` | Shared&lt;[NurbsCurve2](#nurbscurve2)&gt; | 8 B + Heap: 16 B + 88 B ([`NurbsCurve2`](#nurbscurve2)) plus Knoten und Kontrollpunkte je geteiltem Objekt | B-Spline in (u, v), z. B. der Fit einer PCurve mit demselben Parameter. |
| `Intersection` | [IntersectionPCurve](#intersectionpcurve) | 32 B | Eine Seite einer Schnittkurve; verweist selbst geteilt auf ihre IntersectionCurve und braucht deshalb kein `Shared`. |

## PCurveDerivatives

*value class* `PCurveDerivatives` · Modul `Geometrie` · Quelle: geometrie.md

Punkt und Ableitungen einer PCurve in (u, v) an einer Stelle, Ergebnis von [`PCurveEval::derivatives`](#pcurveevalderivatives), feste Größe ohne Allokation. Invariante wie bei [`CurveDerivatives`](#curvederivatives). Modul Geometrie.

**Größe:** 72 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `order` | usize | 8 B | Höchste enthaltene Ordnung. |
| `values` | [Vec2](#vec2)[MAX_DERIVATIVE_ORDER + 1] | 64 B (`MAX_DERIVATIVE_ORDER` + 1 = 4 × 16 B) | c, c′, c″, c‴ in (u, v) bis `order`. |

**Methoden:** [at](#pcurvederivativesat)

### PCurveDerivatives::at

```
def at(usize k) -> Vec2
```

**Eingabe:**

- `k` (usize): Ordnung der Ableitung, k ≤ `order`.

**Ausgabe:** [Vec2](#vec2): Die k-te Ableitung in (u, v).

Liest die k-te Ableitung in (u, v). Vorbedingung: k ≤ `order`, sonst Bug (wie [`CurveDerivatives::at`](#curvederivativesat)).

**Ruft auf:** nichts, was die Architektur nennt

## PCurveEval

*trait* `PCurveEval` · Modul `Geometrie` · Quelle: geometrie.md

Gemeinsames Interface der Geometrie für alle PCurve-Typen: Auswertung einer Kurve in der Ebene (u, v). Implementiert von allen Varianten von [`PCurve`](#pcurve_1) und vom Enum selbst. Anders als [`CurveEval`](#curveeval) ohne Tangentenkegel und Länge, dafür mit `shifted` für das Ausrichten auf periodischen Surfaces. Modul Geometrie.

**Implementiert von:** [Circle2](#circle2), [Ellipse2](#ellipse2), [IntersectionPCurve](#intersectionpcurve), [Line2](#line2), [NurbsCurve2](#nurbscurve2), [PCurve](#pcurve_1)

**Methoden:** [box](#pcurveevalbox) · [derivatives](#pcurveevalderivatives) · [domain](#pcurveevaldomain) · [eval](#pcurveevaleval) · [period](#pcurveevalperiod) · [shifted](#pcurveevalshifted) · [spans](#pcurveevalspans)

### PCurveEval::box

```
def box(f64 t0, f64 t1) -> Box2
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [Box2](#box2): Rechteck in (u, v), das das Bild von [t0, t1] sicher enthält.

Rechteck in (u, v), das das Bild von [t0, t1] sicher enthält, konservativ und deterministisch; z. B. für [`SurfaceCurve::box`](#surfacecurvebox).

**Ruft auf:** nichts, was die Architektur nennt

### PCurveEval::derivatives

```
def derivatives(f64 t, usize order) -> PCurveDerivatives
```

**Eingabe:**

- `t` (f64): Parameter.
- `order` (usize): Höchste Ordnung, höchstens `MAX_DERIVATIVE_ORDER`.

**Ausgabe:** [PCurveDerivatives](#pcurvederivatives): Punkt und Ableitungen in (u, v) bis `order`.

Liefert Punkt und Ableitungen in (u, v) bis `order` in einem Aufruf; Grundlage der Kettenregel einer [`SurfaceCurve`](#surfacecurve) und der Tangenten in (u, v) der orientierten Geometrie.

**Ruft auf:** nichts, was die Architektur nennt

### PCurveEval::domain

```
def domain(f64 t0, f64 t1) -> CurveDomain
```

**Eingabe:**

- `t0` (f64): Anfang des angefragten Bereichs.
- `t1` (f64): Ende des angefragten Bereichs.

**Ausgabe:** [CurveDomain](#curvedomain): Definierter und regulärer Teil von [t0, t1] mit dem Grund an jedem Ende.

Wie [`CurveEval::domain`](#curveevaldomain): der Teil von [t0, t1], in dem die PCurve definiert und regulär ist.

**Ruft auf:** nichts, was die Architektur nennt

### PCurveEval::eval

```
def eval(f64 t) -> Vec2
```

**Eingabe:**

- `t` (f64): Parameter, derselbe wie der der Curve der Edge.

**Ausgabe:** [Vec2](#vec2): Punkt (u, v) bei t.

Wertet die PCurve bei t aus; in periodischen Richtungen entrollt, ohne Sprung an der Naht.

**Ruft auf:** nichts, was die Architektur nennt

### PCurveEval::period

```
def period -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Periode, wenn die PCurve geschlossen ist, sonst leer.

Periode einer geschlossenen PCurve (Circle2, Ellipse2, periodische Nurbs2, geschlossene IntersectionPCurve), sonst leer.

**Ruft auf:** nichts, was die Architektur nennt

### PCurveEval::shifted

```
def shifted(Vec2 d) -> PCurve
```

**Eingabe:**

- `d` ([Vec2](#vec2)): Verschiebung in (u, v), meist ein Vielfaches der Perioden der Surface.

**Ausgabe:** [PCurve](#pcurve_1): Dieselbe Kurve um d verschoben.

Liefert dieselbe Kurve um d verschoben, für das Ausrichten eines Loops auf periodischen Surfaces (jede PCurve wird als Ganzes um ein Vielfaches der Periode verschoben, das sie an die vorige anschließt).

**Ruft auf:** nichts, was die Architektur nennt

### PCurveEval::spans

```
def spans(f64 t0, f64 t1) -> f64[]
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** f64[]: Grenzen der Spans in [t0, t1], aufsteigend, mit t0 und t1.

Liefert die Grenzen der Spans in [t0, t1] aufsteigend mit den Rändern, wie [`CurveEval::spans`](#curveevalspans).

**Ruft auf:** nichts, was die Architektur nennt

## Plane

*value class* `Plane` · Modul `Geometrie` · Quelle: geometrie.md

Analytische Ebene, die ganze unbeschränkte Ebene: S(u, v) = o + u · x + v · y, S_u = x, S_v = y, Normale σ · z, u und v sind Bogenlängen. Keine Perioden, `domain` unbeschränkt, ein Span, Box aus den vier Ecken, Normalenkegel mit Achse σ · z und Öffnung 0. Abstand mit Vorzeichen σ · h und (u, v) = (a, b) mit (a, b, h) = `frame.local(p)`, überall glatt. `transformed` wendet die Transformation auf das Frame an. Klein und kopiert; eine Kurve auf Fläche hat nie eine Plane als Surface, weil [`PCurve.on`](#pcurveon) dort faltet. Modul Geometrie.

**Größe:** 104 B

**Implementiert:** [SurfaceEval](#surfaceeval), [AnalyticSurface](#analyticsurface)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `frame` | [Frame](#frame) | 104 B | Lage im Raum; u und v hängen am Frame, deshalb behält die Fläche unter `transformed` ihre Parametrisierung. |

## RegularRange

*value class* `RegularRange` · Modul `Geometrie` · Quelle: nurbs.md

Regulärer Bereich der Fortsetzung einer NurbsSurface je Seite, im Cache `NurbsSurface.regular` einmal berechnet, deterministisch und konservativ.

**Größe:** 32 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `length` | f64[4] | 32 B | Je Seite in der Reihenfolge von [`SurfaceSide`](#surfaceside) die Länge in s, bis zu der die Fortsetzung sicher regulär ist; ∞ für einen Strahl ohne Grenze, 0 an einem Pol und in einer periodischen Richtung. |

## RevolutionSurface

*class* `RevolutionSurface` · Modul `Geometrie` · Quelle: geometrie.md

Prozedurale Revolution S(u, v) = o + ρ(v) · r(u) + h(v) · z eines Profils um die Achse (frame.origin, frame.z), mit ρ(v) = (C(v) − o) · x dem Abstand von der Achse und h(v) = (C(v) − o) · z der Höhe; die Formeln sind die des Torus mit allgemeinem Meridian. Ein eigener Typ, weil nicht-NURBS-Profile sonst angenähert wären und die Projektion zum 2D-Problem in der Meridianebene wird. Bereich: u periodisch, v der Bereich des Profils, bis es die Achse erreicht (`Pole`). Invarianten: Das Profil liegt in der Halbebene von frame.x und frame.z (allgemeine Profile sind verworfen, [`Curve.revolve`](#curverevolve) ersetzt sie durch ihren Meridian), es ist keine SurfaceCurve, und der Frame trägt alle drei Achsen, damit die Parametrisierung unter Spiegelung bleibt; hergestellt vom Erzeuger. Modul Geometrie.

**Größe:** 232 B (128 B + 104 B)

**Implementiert:** [SurfaceEval](#surfaceeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `profile` | [Curve](#curve_1) | 128 B | Das Profil in der Halbebene von frame.x und frame.z, geteilt. |
| `frame` | [Frame](#frame) | 104 B | origin auf der Achse, z die Achse, x zeigt in die Halbebene des Profils. |

**Methoden:** [box](#revolutionsurfacebox) · [derivatives](#revolutionsurfacederivatives) · [eval](#revolutionsurfaceeval) · [normal](#revolutionsurfacenormal) · [normal\_cone](#revolutionsurfacenormal_cone) · [periods](#revolutionsurfaceperiods) · [spans](#revolutionsurfacespans) · [transformed](#revolutionsurfacetransformed)

### RevolutionSurface::box

*nur im Text beschrieben*

```
def box(Box2 region) -> Box3
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** [Box3](#box3): Box aus vier Bögen.

Bringt die acht Ecken von `profile.box(v0, v1)` mit `frame.local` in Koordinaten des Frames und erhält [ρ_min, ρ_max] (unten bei 0 abgeschnitten) und [h_min, h_max]. Weil S bei festem u linear in ρ und h ist, liegen die Extreme auf den vier Bögen mit Radius ρ_min bzw. ρ_max in Höhe h_min bzw. h_max über [u0, u1]; ihre Boxen werden vereinigt. Kosten: die des Profils plus vier Bögen.

**Ruft auf:** [CurveEval::box](#curveevalbox), [Frame::local](#framelocal), [Box3::union](#box3union)

### RevolutionSurface::derivatives

*nur im Text beschrieben*

```
def derivatives(f64 u, f64 v, usize order) -> SurfaceDerivatives
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.
- `order` (usize): Höchste Ordnung.

**Ausgabe:** [SurfaceDerivatives](#surfacederivatives): Ableitungen der Revolution.

S mit i Ableitungen nach u und j nach v: ρ^(j) · r^(i)(u) für i ≥ 1, ρ^(j) · r(u) + h^(j) · z für i = 0 (bei j = 0 plus o), mit ρ^(j) = C^(j) · x, h^(j) = C^(j) · z und r″ = −r; ein Aufruf `profile.derivatives(v, order)`.

**Ruft auf:** [CurveEval::derivatives](#curveevalderivatives), [Vec3::dot](#vec3dot)

### RevolutionSurface::eval

```
def eval(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): profile(v), um den Winkel u um die Achse gedreht.

Wertet das Profil bei v aus, bestimmt ρ(v) und h(v) im Frame und dreht um u: o + ρ(v) · r(u) + h(v) · z. Abweichungen des Profils aus der Ebene bis zur linearen Auflösung gehen nicht ein.

**Ruft auf:** [CurveEval::eval](#curveevaleval), [Vec3::-](#vec3-), [Vec3::dot](#vec3dot)

### RevolutionSurface::normal

*nur im Text beschrieben*

```
def normal(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): σ · (h′ · r(u) − ρ′ · z) / |(ρ′, h′)|.

Aus S_u × S_v = ρ · σ · (h′ · r(u) − ρ′ · z), also σ · (h′ · r(u) − ρ′ · z) / |(ρ′, h′)|; die Formel gilt auch auf der Achse (ρ = 0) als Grenzwert und hängt dort von u ab.

**Ruft auf:** [CurveEval::derivatives](#curveevalderivatives)

### RevolutionSurface::normal\_cone

*nur im Text beschrieben*

```
def normal_cone(Box2 region) -> NormalCone
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** [NormalCone](#normalcone): Kegel der Normalen.

Meridian: τ = `profile.tangent_cone(v0, v1).projected(y)`, ν mit Achse y × τ.axis und gleichem halben Winkel β. Drehung: Für u1 − u0 < π ist die Achse ν.axis um die Mitte u_m gedreht und der halbe Winkel β + (u1 − u0) / 2 · s (s = 1, wenn ν eine Richtung senkrecht zu z enthält, sonst der größere Sinus der Winkel seines Rands zu z).

Für u1 − u0 ≥ π: liegt ν ganz auf einer Seite der Ebene senkrecht zu z, die Achse ±z dieser Seite mit dem größten Winkel von ν zu ihr, sonst π; ab einem halben Winkel von π ebenfalls π.

**Ruft auf:** [CurveEval::tangent\_cone](#curveevaltangent_cone), [NormalCone::projected](#normalconeprojected), [Vec3::cross](#vec3cross)

### RevolutionSurface::periods

*nur im Text beschrieben*

```
def periods -> (f64?, f64?)
```

**Eingabe:** keine

**Ausgabe:** (f64?, f64?): (2π, `profile.period`).

Liefert (2π, `profile.period`).

**Ruft auf:** [CurveEval::period](#curveevalperiod)

### RevolutionSurface::spans

*nur im Text beschrieben*

```
def spans(Box2 region) -> (f64[], f64[])
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich.

**Ausgabe:** (f64[], f64[]): Viertel der Periode in u, Spans des Profils in v.

Liefert die Viertel der Periode in [u0, u1] mit den Rändern und `profile.spans(v0, v1)`.

**Ruft auf:** [CurveEval::spans](#curveevalspans)

### RevolutionSurface::transformed

*nur im Text beschrieben*

```
def transformed(Transform t) -> Surface
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung.

**Ausgabe:** [Surface](#surface_1): Revolution des transformierten Profils um den transformierten Frame.

Liefert die Revolution von `profile.transformed(t)` mit `frame.transformed(t)`; ρ und h bleiben unter einer starren Bewegung gleich, also auch die Parametrisierung.

**Ruft auf:** [CurveEval::transformed](#curveevaltransformed), [Frame::transformed](#frametransformed)

## Sample

*value class* `Sample` · Modul `Geometrie` · Quelle: geometrie.md

Eine Stützstelle eines Verlaufs (`Law::Linear`, `Law::Smooth`), vom Anwender angegeben. Invariante: `at` in [0, 1]. Modul Geometrie.

**Größe:** 16 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `at` | f64 | 8 B | Anteil der Bogenlänge der Kante, von 0 bis 1. |
| `value` | f64 | 8 B | Wert des Verlaufs an dieser Stelle. |

## SectionFit

*class* `SectionFit` · Modul `Geometrie` · Quelle: geometrie.md

Ein Stück des Fits einer BlendSurface: die kubischen Kurven auf einem gemeinsamen Knotenvektor, die den Querschnitt über u beschreiben; in v wird in geschlossener Form ausgewertet. Billiger als ein Flächenfit über (u, v): pro Stelle in u ein exakter Querschnitt, drei Kurven statt eines Netzes, und kein Bereich in v zu wählen. Invarianten: `error` ≤ `FIT_ACCURACY`, bei Conic alle Gewichte positiv, C2 an den Vorgänger; hergestellt von [`BlendSurface::build_fit`](#blendsurfacebuild_fit). Modul Geometrie.

**Größe:** 56 B (24 B + 24 B + 8 B) + Heap: 88 B je Kurve plus Knoten und Kontrollpunkte; max. 3 Kurven

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curves` | [NurbsCurve](#nurbscurve)[] | 24 B + 88 B pro Element (Heap); max. 3 Elemente | `Circular`: (M, X, Y), `Chamfer`: (M, X), `Conic`: (L, H, R). |
| `weight` | f64[] | 24 B + 8 B pro Element (Heap); Länge gleich der Zahl der Kontrollpunkte, nur bei Conic | Nur Conic: Kontrollwerte des Gewichts w(u) als kubischer Spline auf demselben Knotenvektor, alle positiv. |
| `error` | f64 | 8 B | Größte gemessene Abweichung der Fläche des Fits von der exakten Fläche. |

## SegmentBuffer

*value class* `SegmentBuffer<P>` · Modul `Geometrie` · Quelle: nurbs.md

Ein Stück einer Kurve in Bernstein-Form über [t0, t1], in einem Puffer fester Größe auf dem Stack, für Boxen, Tangentenkegel und die Prüfung im Konstruktor. P ist Vec3 oder Vec2. Kein Cache: wird bei Bedarf gebaut. Invariante: degree + 1 Plätze belegt, bei rationalen homogene Punkte w · P, alle Gewichte positiv.

**Größe:** 736 B mit P = Vec3, 560 B mit P = Vec2

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `degree` | usize | 8 B | Grad des Stücks. |
| `t0` | f64 | 8 B | Anfang des Parameterbereichs. |
| `t1` | f64 | 8 B | Ende des Parameterbereichs. |
| `points` | P[SEGMENT_CAPACITY] | 22 × Größe(P): 528 B mit Vec3, 352 B mit Vec2 (SEGMENT_CAPACITY = 22) | Bernstein-Koeffizienten; degree + 1 belegt, bei rationalen homogen. |
| `weights` | f64[SEGMENT_CAPACITY] | 176 B | Gewichte, alle 1 bei nicht rationalen. |
| `rational` | bool | 1 B (gepolstert auf 8 B) | Ob das Stück rational ist. |

**Methoden:** [subdivided](#segmentbuffersubdivided)

### SegmentBuffer::subdivided

```
def subdivided(f64 a, f64 b) -> SegmentBuffer<P>
```

**Eingabe:**

- `a` (f64): Anfang des Teilbereichs
- `b` (f64): Ende des Teilbereichs

**Ausgabe:** [SegmentBuffer](#segmentbuffer)&lt;P&gt;: Dasselbe Stück über [a, b]

Dasselbe Stück über [a, b] ⊆ [t0, t1], mit de Casteljau. Vorbedingung: [a, b] liegt in [t0, t1]. Ohne Allokation.

**Ruft auf:** nichts, was die Architektur nennt

## Side

*enum* `Side` · Modul `Geometrie` · Quelle: geometrie.md

Welche der beiden Surfaces einer IntersectionCurve gemeint ist, z. B. in `IntersectionPCurve.side` und in `implicit`. Nur eine Reihenfolge ohne geometrische Bedeutung; deshalb hat die BlendSurface mit [`SupportSide`](#supportside) einen eigenen Typ. Modul Geometrie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `A` | – | 0 B (nur Tag) | Die Surface a. |
| `B` | – | 0 B (nur Tag) | Die Surface b. |

## Sphere

*value class* `Sphere` · Modul `Geometrie` · Quelle: geometrie.md

Analytische Kugel: S(u, v) = o + ρ · (cos v · r(u) + sin v · z) mit ρ = `radius`, Normale σ · (cos v · r(u) + sin v · z). u ist die Länge, v die Breite; Perioden (2π, leer), v ∈ [−π/2, π/2] mit `Pole` an beiden Enden, an denen die Normale ±σ · z als Grenzwert gilt. Box aus Ecken, Randbögen und den sechs Punkten o ± radius · e_k in `region`, Normalenkegel mit halbem Winkel (v1 − v0) / 2 + (u1 − u0) / 2 · max cos v. Abstand σ · (|p − o| − radius), (u, v) = (atan2(b, a), atan2(h, ρ_p)), nicht glatt im Mittelpunkt. Invariante: `radius` > 0. Modul Geometrie.

**Größe:** 112 B

**Implementiert:** [SurfaceEval](#surfaceeval), [AnalyticSurface](#analyticsurface)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `frame` | [Frame](#frame) | 104 B | Lage im Raum; u und v hängen am Frame, deshalb behält die Fläche unter `transformed` ihre Parametrisierung. |
| `radius` | f64 | 8 B | Radius der Kugel, > 0. |

## SupportSide

*enum* `SupportSide` · Modul `Geometrie` · Quelle: geometrie.md

Welcher Träger einer BlendSurface gemeint ist. Ein eigener Typ statt [`Side`](#side), weil left und right eine Bedeutung haben (die Richtung von v), A und B nur eine Reihenfolge. Modul Geometrie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Left` | – | 0 B (nur Tag) | Der Träger `left`, auf der Seite fallender v. |
| `Right` | – | 0 B (nur Tag) | Der Träger `right`, auf der Seite wachsender v. |

## Surface

*enum* `Surface` · Modul `Geometrie` · Quelle: geometrie.md

Fläche im Raum, (u, v) → (x, y, z), als geschlossenes Enum mit Daten: Jede Variante ist eine eigene Klasse, die [`SurfaceEval`](#surfaceeval) implementiert, und das Enum implementiert den Trait selbst, indem es mit einem einzigen `match` an die Variante weitergibt. Gespeichert, von der Topologie (Face) referenziert und an die oberen Schichten weitergegeben wird immer das Enum; obere Schichten fügen Operationen als Extension mit `match` hinzu, nie neue Typen. Invarianten: Jede Surface ist unendlich (auf ihrem ganzen natürlichen Bereich definiert, begrenzt erst durch die Topologie), unveränderlich und geteilt, G1 ohne Knick, NURBS darunter C2, und sie kennt ihre Pole. Analytische Varianten werden kopiert, NURBS und prozedurale Varianten liegen als `Shared<T>` auf dem Heap, ein Klon ist deshalb immer billig. Hergestellt werden die Invarianten von den Konstruktoren der Varianten und von der Regel „Analytisch, wenn möglich“ in den Erzeugern. Modul Geometrie.

**Größe:** 128 B (größte inline Variante Cone bzw. Torus: 120 B, + 8 B Tag); Heap nur bei geteilten Varianten

**Implementiert:** [SurfaceEval](#surfaceeval)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Plane` | [Plane](#plane) | 104 B | Ebene, analytisch, kopiert. |
| `Cylinder` | [Cylinder](#cylinder) | 112 B | Kreiszylinder, analytisch, kopiert. |
| `Cone` | [Cone](#cone) | 120 B | Kreiskegel, analytisch, kopiert. |
| `Sphere` | [Sphere](#sphere) | 112 B | Kugel, analytisch, kopiert. |
| `Torus` | [Torus](#torus) | 120 B | Torus einschließlich Apple und Lemon, analytisch, kopiert. |
| `Nurbs` | Shared&lt;[NurbsSurface](#nurbssurface)&gt; | 8 B + Heap: 16 B + Größe von [`NurbsSurface`](#nurbssurface) je geteiltem Objekt | Rationale B-Spline-Fläche, geteilt. |
| `Extrusion` | Shared&lt;[ExtrusionSurface](#extrusionsurface)&gt; | 8 B + Heap: 16 B + 152 B je geteiltem Objekt | Prozedurale Extrusion eines Profils entlang einer Richtung, geteilt. |
| `Revolution` | Shared&lt;[RevolutionSurface](#revolutionsurface)&gt; | 8 B + Heap: 16 B + 232 B je geteiltem Objekt | Prozedurale Revolution eines Profils um eine Achse, geteilt. |
| `Blend` | Shared&lt;[BlendSurface](#blendsurface)&gt; | 8 B + Heap: 16 B + 544 B je geteiltem Objekt | Prozedurale Fläche einer Verrundung oder Fase zwischen zwei Trägern, geteilt. |
| `Offset` | Shared&lt;[OffsetSurface](#offsetsurface)&gt; | 8 B + Heap: 16 B + 136 B je geteiltem Objekt | Prozeduraler Offset einer Basis, deren Offset nicht im eigenen Typ darstellbar ist, geteilt. |

**Methoden:** [blend](#surfaceblend) · [invariant\_under?](#surfaceinvariant_under) · [offset](#surfaceoffset)

### Surface::blend

```
def blend(BlendSupport left, BlendSupport right, Shared<BlendSection> section, Curve edge, f64 t0, f64 t1, bool on_supports) -> Result<Blended, BlendSurfaceError>
```

**Eingabe:**

- `left` ([BlendSupport](#blendsupport)): Linker Träger.
- `right` ([BlendSupport](#blendsupport)): Rechter Träger.
- `section` (Shared&lt;[BlendSection](#blendsection)&gt;): Querschnitt.
- `edge` ([Curve](#curve_1)): Verrundete Kante.
- `t0` (f64): Anfang der Edge auf `edge`.
- `t1` (f64): Ende der Edge auf `edge`.
- `on_supports` (bool): `edge` liegt auf beiden Trägern; das weiß nur der Aufrufer aus der Topologie.

**Ausgabe:** Result&lt;[Blended](#blended), [BlendSurfaceError](#blendsurfaceerror)&gt;: Fläche des Blend-Stücks mit ihren Kontakt- und Querkurven.

Baut die Fläche eines Blend-Stücks, gefaltet, wenn möglich. 1. `Symmetry::of(edge)`; gefaltet wird nur bei `on_supports`, vorhandener Symmetrie, zwei Trägern `BlendSupport::Surface`, die beide `invariant_under?` sind, und Circular oder Chamfer mit nur `Law::Constant`; sonst `Blended::new(BlendSurface::new(…)?)`. 2. Querschnitt bei t0 in der Ebene senkrecht zur Kante in geschlossener Form (Schnitt der um r versetzten Trägerkurven, Kontaktpunkte als Fußpunkte, ihr (u, v) aus `uv_of`), bei einer ExtrusionSurface ein Newton wie in `exact`. 3. Fläche nach der Tabelle: Translation ergibt Cylinder oder Plane, Rotation Torus, Sphere, Cone, Cylinder oder Plane; bei R < 0 oder Kontaktpunkten nicht echt auf der Seite der Achse nicht gefaltet. 4. `normal_reversed` aus dem Vorzeichen des Skalarprodukts der Normalen im Schulterpunkt.

Vorbedingung bei `on_supports`: Eine Line auf einer ExtrusionSurface ist eine ihrer Mantellinien. Scheitert mit [`BlendSurfaceError`](#blendsurfaceerror) aus [`BlendSurface::new`](#blendsurfacenew). Faltet ohne Toleranz; die Vergleiche mit 0 sind exakt. Getestet gegen den allgemeinen Fall (`exact`, `contact`).

Kosten in geschlossener Form O(1), einige Dutzend Gleitkommaoperationen, keine Allokation außer dem Ergebnis; mit ExtrusionSurface ein Newton. Der Fit ([`BlendFits`](#blendfits), einige KB je Stück) wird für gefaltete Stücke nie gebaut.

**Ruft auf:** [Symmetry::of](#symmetryof), [Surface::invariant\_under?](#surfaceinvariant_under), [BlendSurface::new](#blendsurfacenew), [Blended::new](#blendednew), [AnalyticSurface::uv\_of](#analyticsurfaceuv_of), [Frame::new](#framenew), [Newton::solve](#newtonsolve), [SurfaceEval::normal](#surfaceevalnormal), [Law::at](#lawat)

### Surface::invariant\_under?

```
def invariant_under?(Symmetry symmetry) -> bool
```

**Eingabe:**

- `symmetry` ([Symmetry](#symmetry)): Bewegung, aus der Kante abgeleitet.

**Ausgabe:** bool: Ob die Fläche unter der Bewegung gleich bleibt.

Entscheidet nach dem Typ ohne Toleranz: Plane und Cylinder bei Translation und Rotation ja, Cone nur bei Rotation, Sphere bei Rotation, Torus bei Rotation, wenn der Abstand δ der Kreismitte von der Achse näher an 0 liegt als an min(r, |R|) (Breitenkreis statt Meridian oder Villarceau-Kreis), ExtrusionSurface nur bei Translation, alle anderen (RevolutionSurface, NURBS, Offset, Blend) nein.

Vorbedingung: Die Kante, aus der `symmetry` stammt, liegt auf der Fläche; sie legt fest, wie die Kante auf der Fläche liegt, deshalb braucht die Entscheidung keine Toleranz.

**Ruft auf:** nichts, was die Architektur nennt

### Surface::offset

```
def offset(f64 distance, Box2 region) -> Result<Surface, OffsetError>
```

**Eingabe:**

- `distance` (f64): Abstand entlang der Normale; negativ dagegen.
- `region` ([Box2](#box2)): Parameterbereich, in dem der Offset gebraucht wird.

**Ausgabe:** Result&lt;[Surface](#surface_1), [OffsetError](#offseterror)&gt;: Der Offset, gefaltet wenn möglich.

Faltet, wenn möglich: analytische Typen bleiben ihr Typ (versetzt bzw. mit geändertem Radius), Extrusion und Revolution werden Extrusion bzw. Revolution des versetzten Profils, ein Blend mit kreisförmigem Querschnitt der Blend zwischen den um d von der Mitte weg versetzten Trägern mit um d vergrößertem Radius und denselben Seiten `center`, ein Offset der Offset der Basis um die Summe. Sonst eine [`OffsetSurface`](#offsetsurface). Liest `self` und klont es, wo das Ergebnis darauf verweist.

Scheitert mit [`OffsetError`](#offseterror): bei Cylinder, Sphere, Torus und Blend, wenn ein Radius ≤ 0 würde, sonst wie [`OffsetSurface::new`](#offsetsurfacenew). Die Prüfung ist exakt; ob ein Wert fast null ist, entscheidet die Operation vorher.

**Ruft auf:** [OffsetSurface::new](#offsetsurfacenew), [ExtrusionSurface::new](#extrusionsurfacenew), [BlendSurface::new](#blendsurfacenew)

## SurfaceCurve

*class* `SurfaceCurve` · Modul `Geometrie` · Quelle: geometrie.md

Kurve auf Fläche: eine Curve, die durch eine PCurve auf einer Surface definiert ist, C(t) = surface(pcurve(t)), und deshalb exakt auf ihrer Surface liegt. Dient als Helix ([`Line2`](#line2) auf Cylinder), konische Spirale, Feder auf Torus, Projektion auf ein Face, Kontaktkurve eines Blends und beim Import zum Herstellen der Parametrisierung der PCurve. Die Lane auf der definierenden Surface trägt die PCurve selbst mit Fehler null. Invarianten: `pcurve` ist in (u, v) von `surface` entrollt; `surface` ist nie eine Plane, weil [`PCurve.on`](#pcurveon) dort faltet; eine SurfaceCurve ist kein Profil einer Extrusion oder Revolution, weil ihr Tangentenkegel keine Aussage ist. Hergestellt vom Erzeuger. Modul Geometrie.

**Größe:** 200 B (128 B + 72 B)

**Implementiert:** [CurveEval](#curveeval)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `surface` | [Surface](#surface_1) | 128 B | Die Surface, auf der die Kurve liegt, geteilt. |
| `pcurve` | [PCurve](#pcurve_1) | 72 B | Die Kurve in (u, v) von `surface`, entrollt. |

**Methoden:** [box](#surfacecurvebox) · [derivatives](#surfacecurvederivatives) · [eval](#surfacecurveeval) · [length](#surfacecurvelength) · [period](#surfacecurveperiod) · [spans](#surfacecurvespans) · [tangent\_cone](#surfacecurvetangent_cone) · [transformed](#surfacecurvetransformed)

### SurfaceCurve::box

```
def box(f64 t0, f64 t1) -> Box3
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [Box3](#box3): Konservative Box.

Liefert `surface.box(pcurve.box(t0, t1))`, konservativ.

**Ruft auf:** [PCurveEval::box](#pcurveevalbox), [SurfaceEval::box](#surfaceevalbox)

### SurfaceCurve::derivatives

```
def derivatives(f64 t, usize order) -> CurveDerivatives
```

**Eingabe:**

- `t` (f64): Parameter.
- `order` (usize): Höchste Ordnung, höchstens die der Surface.

**Ausgabe:** [CurveDerivatives](#curvederivatives): Ableitungen nach der Kettenregel.

Kettenregel (Faà di Bruno) bis zur Ordnung 3 aus `pcurve.derivatives(t, order)` und `surface.derivatives(c(t), order)`: C′ = S_u u′ + S_v v′, C″ = S_uu u′² + 2 S_uv u′ v′ + S_vv v′² + S_u u″ + S_v v″, C‴ entsprechend.

Vorbedingung: `order` höchstens so viel, wie die Surface liefert.

**Ruft auf:** [PCurveEval::derivatives](#pcurveevalderivatives), [SurfaceEval::derivatives](#surfaceevalderivatives)

### SurfaceCurve::eval

```
def eval(f64 t) -> Vec3
```

**Eingabe:**

- `t` (f64): Parameter der PCurve.

**Ausgabe:** [Vec3](#vec3): surface(pcurve(t)).

Wertet die PCurve bei t aus und die Surface an diesem (u, v).

**Ruft auf:** [PCurveEval::eval](#pcurveevaleval), [SurfaceEval::eval](#surfaceevaleval)

### SurfaceCurve::length

*nur im Text beschrieben*

```
def length(f64 t0, f64 t1) -> Result<f64, SolveError>
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Bogenlänge.

Quadratur wie im Trait.

**Ruft auf:** [Quadrature::integrate](#quadratureintegrate)

### SurfaceCurve::period

```
def period -> f64?
```

**Eingabe:** keine

**Ausgabe:** f64?: Periode der PCurve, wenn sie geschlossen ist.

Liefert die Periode der PCurve, wenn sie geschlossen ist, sonst leer.

**Ruft auf:** [PCurveEval::period](#pcurveevalperiod)

### SurfaceCurve::spans

*nur im Text beschrieben*

```
def spans(f64 t0, f64 t1) -> f64[]
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** f64[]: Spans der PCurve, verfeinert nach den Spans der Surface.

Teilt jeden Span der PCurve in so viele gleiche Teile, wie die Box der PCurve über ihm Spans der Surface schneidet (Maximum über u und v), damit die Annahmen pro Span (z. B. `DISTANCE_SAMPLES`) auch für eine [`Line2`](#line2) über viele Spans einer NURBS-Fläche gelten.

**Ruft auf:** [PCurveEval::spans](#pcurveevalspans), [PCurveEval::box](#pcurveevalbox), [SurfaceEval::spans](#surfaceevalspans)

### SurfaceCurve::tangent\_cone

*nur im Text beschrieben*

```
def tangent_cone(f64 t0, f64 t1) -> NormalCone
```

**Eingabe:**

- `t0` (f64): Anfang des Bereichs.
- `t1` (f64): Ende des Bereichs.

**Ausgabe:** [NormalCone](#normalcone): Keine Aussage (halber Winkel π).

Liefert keine Aussage (π): C′ mischt die Richtungen der Surface mit denen der PCurve, und die Traits liefern keine Schranken für die Ableitungen einer Surface über einem Bereich.

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceCurve::transformed

*nur im Text beschrieben*

```
def transformed(Transform t) -> Curve
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung.

**Ausgabe:** [Curve](#curve_1): SurfaceCurve auf der transformierten Surface.

Liefert eine SurfaceCurve aus `surface.transformed(t)` und derselben `pcurve`; die Parametrisierung der Surface bleibt, also gilt die PCurve weiter.

**Ruft auf:** [SurfaceEval::transformed](#surfaceevaltransformed)

## SurfaceDerivatives

*value class* `SurfaceDerivatives` · Modul `Geometrie` · Quelle: geometrie.md

Punkt und partielle Ableitungen einer Surface an einer Stelle bis zu einer Ordnung, Ergebnis von [`SurfaceEval::derivatives`](#surfaceevalderivatives). Feste Größe ohne Allokation, damit innere Schleifen (Newton, Verfolgen, Fits) nicht allokieren. Invariante: `values` enthält gültige Einträge für alle i + j ≤ `order`, nach i + j und dann nach fallendem i geordnet: (0,0), (1,0), (0,1), (2,0), (1,1), (0,2), (3,0), (2,1), (1,2), (0,3); hergestellt von der Implementierung von `derivatives`. Modul Geometrie.

**Größe:** 248 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `order` | usize | 8 B | Höchste enthaltene Ordnung, höchstens `MAX_DERIVATIVE_ORDER`. |
| `values` | [Vec3](#vec3)[DERIVATIVE_SLOTS] | 240 B (`DERIVATIVE_SLOTS` = 10 × 24 B) | Die partiellen Ableitungen ∂^(i+j)S / ∂u^i ∂v^j in der festen Reihenfolge der Invariante. |

**Methoden:** [at](#surfacederivativesat) · [fundamental\_forms](#surfacederivativesfundamental_forms) · [normal](#surfacederivativesnormal)

### SurfaceDerivatives::at

```
def at(usize i, usize j) -> Vec3
```

**Eingabe:**

- `i` (usize): Anzahl der Ableitungen nach u.
- `j` (usize): Anzahl der Ableitungen nach v.

**Ausgabe:** [Vec3](#vec3): Die Ableitung i-mal nach u und j-mal nach v.

Liest die Ableitung i-mal nach u, j-mal nach v aus `values`. Vorbedingung: i + j ≤ `order`, sonst Bug.

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceDerivatives::fundamental\_forms

```
def fundamental_forms -> FundamentalForms?
```

**Eingabe:** keine

**Ausgabe:** [FundamentalForms](#fundamentalforms)?: Erste und zweite Fundamentalform, leer, wo die Normale leer ist.

Berechnet ab `order` 2 die erste (S_u · S_u, S_u · S_v, S_v · S_v) und die zweite Fundamentalform (S_uu, S_uv, S_vv jeweils mal Normale) zur Normale aus `normal`; leer, wo die Normale leer ist. Grundlage der Normalkrümmungen beim Verfolgen eines Asts.

**Ruft auf:** [SurfaceDerivatives::normal](#surfacederivativesnormal), [SurfaceDerivatives::at](#surfacederivativesat), [Vec3::dot](#vec3dot)

### SurfaceDerivatives::normal

```
def normal -> Vec3?
```

**Eingabe:** keine

**Ausgabe:** [Vec3](#vec3)?: S_u × S_v normiert, leer wo das Produkt verschwindet.

Normiert das Kreuzprodukt S_u × S_v; leer, wo es verschwindet. An einem Pol liefert dagegen [`SurfaceEval::normal`](#surfaceevalnormal) den Grenzwert.

**Ruft auf:** [SurfaceDerivatives::at](#surfacederivativesat), [Vec3::cross](#vec3cross), [Vec3::normalized](#vec3normalized)

## SurfaceEval

*trait* `SurfaceEval` · Modul `Geometrie` · Quelle: geometrie.md

Gemeinsames Interface der Geometrie für alle Surface-Typen: Auswertung einer einzelnen Fläche in ihrer eigenen Parametrisierung. Implementiert von allen Varianten von [`Surface`](#surface_1) und vom Enum selbst (Weitergabe per `match`). Der Trait vereinheitlicht nur Methoden, die ein einzelnes Objekt betreffen; Operationen auf zwei Objekten (Schnitte) liegen in den geometrischen Algorithmen. Versprochen wird für jeden Typ: Ableitungen bis `MAX_DERIVATIVE_ORDER`, konservative und deterministische Boxen und Normalenkegel, Spans, auf die sich die Konstanten pro Span beziehen, und `transformed` mit derselben Parametrisierung. Vorbedingung jeder Methode mit Bereich: Der Bereich liegt in `domain`. Modul Geometrie.

**Implementiert von:** [BlendSurface](#blendsurface), [Cone](#cone), [Cylinder](#cylinder), [ExtrusionSurface](#extrusionsurface), [NurbsSurface](#nurbssurface), [OffsetSurface](#offsetsurface), [Plane](#plane), [RevolutionSurface](#revolutionsurface), [Sphere](#sphere), [Surface](#surface_1), [Torus](#torus)

**Methoden:** [box](#surfaceevalbox) · [derivatives](#surfaceevalderivatives) · [domain](#surfaceevaldomain) · [eval](#surfaceevaleval) · [normal](#surfaceevalnormal) · [normal\_cone](#surfaceevalnormal_cone) · [periods](#surfaceevalperiods) · [spans](#surfaceevalspans) · [transformed](#surfaceevaltransformed)

### SurfaceEval::box

```
def box(Box2 region) -> Box3
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich, in `domain`.

**Ausgabe:** [Box3](#box3): Box im Raum, die das Bild von `region` sicher enthält.

Box im Raum, die das Bild von `region` sicher enthält, konservativ und deterministisch. Analytische Typen in geschlossener Form aus den Extremen, NURBS aus dem Kontrollnetz, zusammengesetzte Typen aus den Boxen ihrer Bestandteile, Typen mit Fit aus dem Fit; Stücke werden in der Reihenfolge ihrer Parameter vereinigt. Reicht `region` in einer verfolgten Richtung ins Unendliche, ist die Box unbeschränkt.

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceEval::derivatives

```
def derivatives(f64 u, f64 v, usize order) -> SurfaceDerivatives
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.
- `order` (usize): Höchste Ordnung der gewünschten partiellen Ableitungen.

**Ausgabe:** [SurfaceDerivatives](#surfacederivatives): Punkt und alle partiellen Ableitungen bis `order`.

Liefert Punkt und alle partiellen Ableitungen bis `order` in einem Aufruf. Jeder Typ rechnet mit eigenen Formeln: analytische Typen in geschlossener Form, NURBS über de Boor, zusammengesetzte mit der Kettenregel, IntersectionCurve und BlendSurface aus ihrem Fit; keine Automatic Differentiation, jede Ableitung wird gegen Differenzenquotienten getestet.

Vorbedingung: `order` ≤ `MAX_DERIVATIVE_ORDER`, bei [`OffsetSurface`](#offsetsurface) ≤ `MAX_DERIVATIVE_ORDER` − 1; eine höhere Anfrage ist ein Bug.

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceEval::domain

```
def domain(Box2 within) -> Domain
```

**Eingabe:**

- `within` ([Box2](#box2)): Angefragter Parameterbereich; unbeschränkt für den ganzen Bereich.

**Ausgabe:** [Domain](#domain): Teil von `within`, in dem die Fläche definiert und regulär ist, mit dem Grund an jeder Seite, an der sie endet.

Liefert den Teil von `within`, in dem die Fläche definiert und regulär ist, mit einem [`DomainLimit`](#domainlimit) an jeder Seite, an der sie endet (z. B. für die `uv_box` eines Face ohne Loop mit unbeschränktem `within`).

Kanonisch: das Ergebnis ist der Schnitt eines festen, nur von der Definition abhängigen Bereichs mit `within`; verfolgte Typen verfolgen höchstens bis zum Rand von `within`. Konservativ: nie größer als der wahre reguläre Bereich. Zusammengesetzte Typen melden die Grenze ihres Bestandteils.

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceEval::eval

```
def eval(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): Punkt S(u, v) im Raum.

Wertet die Fläche bei (u, v) aus. Definiert für alle (u, v) in `domain`; in einer periodischen Richtung mit Periode P wird u modulo P genommen, (u, v) und (u + P, v) sind derselbe Punkt.

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceEval::normal

```
def normal(f64 u, f64 v) -> Vec3
```

**Eingabe:**

- `u` (f64): Erster Parameter der Fläche.
- `v` (f64): Zweiter Parameter der Fläche.

**Ausgabe:** [Vec3](#vec3): Einheitsnormale in Richtung S_u × S_v.

Einheitsnormale in Richtung S_u × S_v. An einem Pol (Spitze eines Cone, Pole einer Sphere, Achse einer Revolution, zusammengezogene Reihe eines NURBS) liefert sie den Grenzwert, statt aus einer Ableitung der Länge null zu rechnen.

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceEval::normal\_cone

```
def normal_cone(Box2 region) -> NormalCone
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich, in `domain`.

**Ausgabe:** [NormalCone](#normalcone): Kegel, der alle Normalen über `region` sicher enthält.

Kegel, der alle Normalen über `region` sicher enthält, konservativ und deterministisch. Grundlage der Startpunkte der geometrischen Algorithmen ([`NormalCone::separated?`](#normalconeseparated)).

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceEval::periods

```
def periods -> (f64?, f64?)
```

**Eingabe:** keine

**Ausgabe:** (f64?, f64?): Periode in u und in v, jeweils leer, wenn die Richtung nicht periodisch ist.

Liefert die Perioden der Fläche, z. B. Cylinder (2π, leer), Torus (2π, 2π), Spindeltorus (2π, leer), Plane (leer, leer).

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceEval::spans

```
def spans(Box2 region) -> (f64[], f64[])
```

**Eingabe:**

- `region` ([Box2](#box2)): Parameterbereich, in `domain`.

**Ausgabe:** (f64[], f64[]): Grenzen der Spans in u und in v, die `region` schneiden, aufsteigend, mit den Rändern von `region`.

Liefert die Grenzen der Spans in u und in v, die `region` schneiden, aufsteigend und mit den Rändern von `region`. Auf Spans beziehen sich die Konstanten pro Span, z. B. die Abtastung der Abstände und die Schrittweite beim Verfolgen. Bei Winkeln sind Spans Viertel der Periode, bei Bogenlängen der ganze Bereich.

**Ruft auf:** nichts, was die Architektur nennt

### SurfaceEval::transformed

```
def transformed(Transform t) -> Surface
```

**Eingabe:**

- `t` ([Transform](#transform)): Starre Bewegung, auch mit Spiegelung.

**Ausgabe:** [Surface](#surface_1): Das Bild unter `t` mit derselben Parametrisierung.

Liefert das Bild unter `t` mit derselben Parametrisierung: `eval(u, v)` des Ergebnisses ist `t.apply_point(eval(u, v))`. Die Normale bleibt S_u × S_v der transformierten Fläche und kehrt sich deshalb unter einer Spiegelung um. Typen mit Fit verfolgen nicht neu, sondern bekommen eine `placement` dazu.

Vorbedingung: nur starre Bewegungen (`t.scale` gleich 1 bis auf die Parameterauflösung); Skalierung ist offen.

**Ruft auf:** [Transform::apply\_point](#transformapply_point), [Transform::scale](#transformscale)

## SurfaceSide

*enum* `SurfaceSide` · Modul `Geometrie` · Quelle: geometrie.md

Die vier Seiten eines Parameterbereichs (u, v); legt die Reihenfolge fest, in der `Domain.limits` und z. B. die Pole und regulären Bereiche einer NURBS je Seite gespeichert sind. Modul Geometrie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `UMin` | – | 0 B (nur Tag) | Seite des kleinsten u. |
| `UMax` | – | 0 B (nur Tag) | Seite des größten u. |
| `VMin` | – | 0 B (nur Tag) | Seite des kleinsten v. |
| `VMax` | – | 0 B (nur Tag) | Seite des größten v. |

## Symmetry

*enum* `Symmetry` · Modul `Geometrie` · Quelle: geometrie.md

Eine Bewegung, unter der die Kante eines Blends gleich bleibt und die den Querschnitt bei t in den bei t + dt bringt; Grundlage des Faltens in [`Surface::blend`](#surfaceblend). Die Symmetrie wächst linear mit den Typen (eine Zeile je Typ in `invariant_under?`) statt quadratisch wie eine Tabelle der Typpaare. Modul Geometrie.

**Größe:** 112 B (größte Variante 104 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Translation` | [Vec3](#vec3) direction | 24 B | Kante Line: ihre Richtung als Einheitsvektor; der Parameter der Line ist die Bogenlänge. |
| `Rotation` | [Frame](#frame) frame | 104 B | Kante Circle: `Frame.new(o, x × y, x)` aus ihrem Frame, rechtshändig; ihr Parameter ist der Winkel um frame.z von frame.x nach frame.y. |

**Methoden:** [motion](#symmetrymotion) · [of](#symmetryof)

### Symmetry::motion

```
def motion(f64 dt) -> Transform
```

**Eingabe:**

- `dt` (f64): Differenz des Parameters der Kante.

**Ausgabe:** [Transform](#transform): Die Bewegung um dt.

Liefert die Verschiebung um dt · direction bzw. die Drehung um die Achse (frame.origin, frame.z) um den Winkel dt.

**Ruft auf:** nichts, was die Architektur nennt

### Symmetry::of

```
def of(Curve edge) -> Symmetry?
```

**Eingabe:**

- `edge` ([Curve](#curve_1)): Die verrundete Kante.

**Ausgabe:** [Symmetry](#symmetry)?: Die Symmetrie der Kante oder leer.

Liefert Translation bei einer Line, Rotation bei einem Circle (mit rechtshändigem Frame aus o, x × y, x), sonst leer.

**Ruft auf:** [Frame::new](#framenew), [Vec3::cross](#vec3cross)

## Torus

*value class* `Torus` · Modul `Geometrie` · Quelle: geometrie.md

Analytischer Torus, der Ring, Apple und Lemon in einer Klasse darstellt: S(u, v) = o + (R + r cos v) · r(u) + r sin v · z, Normale σ · (cos v · r(u) + sin v · z). R > r: Ring, Perioden (2π, 2π); R = r: Pol bei v = π; 0 < R < r Apple, R < 0 Lemon: nur u periodisch, v ∈ (−v_a, v_a) mit cos v_a = −R / r und `Pole` an beiden Enden, im Bereich ist R + r cos v > 0. Box konservativ aus den Bögen mit min und max von R + r cos v, erweitert um r sin v entlang z. Nur mit R > r gilt der Abstand σ · (√((ρ_p − R)² + h²) − r) von [`AnalyticSurface`](#analyticsurface); bei |R| ≤ r ist der Abstand auch auf dem nicht gültigen Teil des Torus null, dort implementiert er [`AnalyticSurface`](#analyticsurface) nicht und geht beim Verfolgen nie implizit ein. Invarianten: r > 0, R > −r, R ≠ 0 (das wäre eine Sphere), hergestellt vom Erzeuger. Modul Geometrie.

**Größe:** 120 B

**Implementiert:** [SurfaceEval](#surfaceeval), [AnalyticSurface](#analyticsurface)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `frame` | [Frame](#frame) | 104 B | Lage im Raum; u und v hängen am Frame, deshalb behält die Fläche unter `transformed` ihre Parametrisierung. |
| `major` | f64 | 8 B | Abstand R der Mitte des Rohrkreises von der Achse; negativ beim Lemon. |
| `minor` | f64 | 8 B | Radius r des Rohrkreises, > 0. |

## TracedBranch

*class* `TracedBranch` · Modul `Geometrie` · Quelle: geometrie.md

Definition und Caches eines Asts einer IntersectionCurve in der Reihenfolge (a, b), in der er gebaut wurde, im Raum, in dem er verfolgt wurde. Geteilt von [`IntersectionCurve`](#intersectioncurve), ihrem `swapped` und transformierten Kopien, damit Parameter, Führung und Fit bitgleich bleiben. Invarianten: `seed` liegt exakt auf a und b; die Ketten wachsen nur ([`ChainCache`](#chaincache)), jedes Glied hängt nur von der Definition und seinem Vorgänger ab; Führung und Fit lassen sich beim Laden bitgleich neu bauen. Hergestellt von [`IntersectionCurve::new`](#intersectioncurvenew). Modul Geometrie.

**Größe:** 352 B + Größe von [`Guide`](#guide) + 2 × Größe von `ChainCache<JointFit>` inline; Heap: die gebauten Stücke der Ketten

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `a` | [Surface](#surface_1) | 128 B | Erste Surface, auf der verfolgt wird; geteilt mit der IntersectionCurve, solange `placement` die Identität ist. |
| `b` | [Surface](#surface_1) | 128 B | Zweite Surface. |
| `seed` | [GuidePoint](#guidepoint) | 56 B | Startpunkt bei t = 0, exakt auf beiden Surfaces. |
| `closed` | bool | 1 B | Der Ast ist geschlossen; nur dann wird an `seed` geschlossen. |
| `implicit` | [Side](#side)? | 1 B | Welche Surface über ihren Abstand mit Vorzeichen eingeht (Reduktion); steht in der Definition, damit `swapped` dieselbe Rechnung behält. |
| `touch_zone_start` | f64? | 16 B | Länge der Berührzone am Anfang des Bereichs, in der nur der Fußpunkt der Führung gilt; leer: Die Surfaces schneiden sich dort. |
| `touch_zone_end` | f64? | 16 B | Ebenso am Ende. |
| `guide` | [Guide](#guide) | wie [`Guide`](#guide) | Die Punkte des Asts in zwei Ketten ab `seed`. |
| `fit_ahead` | [ChainCache](#chaincache)&lt;[JointFit](#jointfit)&gt; | wie [`ChainCache`](#chaincache); Heap: 272 B + Spans je Glied | Je Stück von `guide.ahead` ein Fit, jedes C2 an seinen Vorgänger. |
| `fit_behind` | [ChainCache](#chaincache)&lt;[JointFit](#jointfit)&gt; | wie [`ChainCache`](#chaincache); Heap: 272 B + Spans je Glied | Ebenso für `guide.behind`, das erste C2 an das erste von `fit_ahead`. |

## TracedCurve

*class* `TracedCurve` · Quelle: trace.md · *nur im Text beschrieben*

**Schicht:** Steht nur im Trace, gehört laut dessen Tabelle in das Modul der Geometrie, die den Trait [`TraceValue`](#tracevalue) implementiert.

Wert eines Ereignisses: eine Curve mit Parameterbereich, gezeichnet als Linienzug durch Auswertung. Hält nur einen Verweis auf die geteilte, unveränderliche Geometrie. Implementiert [`TraceValue`](#tracevalue); im Text nur in der Tabelle der Werte und im Beispiel des Booleans.

**Größe:** 144 B

**Implementiert:** [TraceValue](#tracevalue)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `curve` | [Curve](#curve_1) | 128 B | Abgeleitet: die gezeichnete Curve. |
| `t0` | f64 | 8 B | Abgeleitet: Anfang des Bereichs. |
| `t1` | f64 | 8 B | Abgeleitet: Ende des Bereichs. |

**Methoden:** [new](#tracedcurvenew) · [render](#tracedcurverender)

### TracedCurve::new

*nur im Text beschrieben*

```
def new(Curve curve, f64 t0, f64 t1) -> TracedCurve
```

**Eingabe:**

- `curve` ([Curve](#curve_1)): Die Curve
- `t0` (f64): Anfang
- `t1` (f64): Ende

**Ausgabe:** [TracedCurve](#tracedcurve): Der Wert

Konstruktor, im Beispiel des Booleans mit Curve und Bereich eines Schnitts aufgerufen.

**Ruft auf:** nichts, was die Architektur nennt

### TracedCurve::render

*nur im Text beschrieben*

```
def render(mut TraceCanvas canvas)
```

**Eingabe:**

- `canvas` (mut [TraceCanvas](#tracecanvas)): Leinwand

**Ausgabe:** nichts

Wertet die Curve über [t0, t1] mit der Genauigkeit der Leinwand aus und zeichnet einen Linienzug.

**Ruft auf:** [CurveEval::eval](#curveevaleval), [TraceCanvas::polyline!](#tracecanvaspolyline)

## TracedPCurve

*class* `TracedPCurve` · Quelle: trace.md · *nur im Text beschrieben*

**Schicht:** Steht nur im Trace, gehört laut dessen Tabelle in das Modul der Geometrie, die den Trait [`TraceValue`](#tracevalue) implementiert.

Wert eines Ereignisses: eine PCurve auf ihrer Surface, gezeichnet als Linienzug von Surface ∘ PCurve. Implementiert [`TraceValue`](#tracevalue); im Text nur in der Tabelle der Werte.

**Größe:** 216 B

**Implementiert:** [TraceValue](#tracevalue)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `pcurve` | [PCurve](#pcurve_1) | 72 B | Abgeleitet: die gezeichnete PCurve. |
| `surface` | [Surface](#surface_1) | 128 B | Abgeleitet: die Surface, auf der sie liegt. |
| `t0` | f64 | 8 B | Abgeleitet: Anfang des Bereichs. |
| `t1` | f64 | 8 B | Abgeleitet: Ende des Bereichs. |

**Methoden:** [new](#tracedpcurvenew) · [render](#tracedpcurverender)

### TracedPCurve::new

*nur im Text beschrieben*

```
def new(PCurve pcurve, Surface surface, f64 t0, f64 t1) -> TracedPCurve
```

**Eingabe:**

- `pcurve` ([PCurve](#pcurve_1)): Die PCurve
- `surface` ([Surface](#surface_1)): Ihre Surface
- `t0` (f64): Anfang
- `t1` (f64): Ende

**Ausgabe:** [TracedPCurve](#tracedpcurve): Der Wert

Konstruktor; abgeleitet.

**Ruft auf:** nichts, was die Architektur nennt

### TracedPCurve::render

*nur im Text beschrieben*

```
def render(mut TraceCanvas canvas)
```

**Eingabe:**

- `canvas` (mut [TraceCanvas](#tracecanvas)): Leinwand

**Ausgabe:** nichts

Wertet surface(pcurve(t)) über [t0, t1] aus und zeichnet einen Linienzug.

**Ruft auf:** [PCurveEval::eval](#pcurveevaleval), [SurfaceEval::eval](#surfaceevaleval), [TraceCanvas::polyline!](#tracecanvaspolyline)

## TracedSurface

*class* `TracedSurface` · Quelle: trace.md · *nur im Text beschrieben*

**Schicht:** Steht nur im Trace, gehört laut dessen Tabelle in das Modul der Geometrie, die den Trait [`TraceValue`](#tracevalue) implementiert.

Wert eines Ereignisses: eine Surface mit Bereich in (u, v), gezeichnet als Netz über ein Gitter durch Auswertung. Unbeschränkte Surfaces (z. B. eine Plane) brauchen den Bereich vom Aufrufer, z. B. die Box des Face in (u, v). Implementiert [`TraceValue`](#tracevalue); im Text nur in der Tabelle der Werte.

**Größe:** 160 B

**Implementiert:** [TraceValue](#tracevalue)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `surface` | [Surface](#surface_1) | 128 B | Abgeleitet: die gezeichnete Surface. |
| `region` | [Box2](#box2) | 32 B | Abgeleitet: Bereich in (u, v), beschränkt. |

**Methoden:** [new](#tracedsurfacenew) · [render](#tracedsurfacerender)

### TracedSurface::new

*nur im Text beschrieben*

```
def new(Surface surface, Box2 region) -> TracedSurface
```

**Eingabe:**

- `surface` ([Surface](#surface_1)): Die Surface
- `region` ([Box2](#box2)): Beschränkter Bereich in (u, v)

**Ausgabe:** [TracedSurface](#tracedsurface): Der Wert

Konstruktor; abgeleitet. Vorbedingung: region ist beschränkt.

**Ruft auf:** nichts, was die Architektur nennt

### TracedSurface::render

*nur im Text beschrieben*

```
def render(mut TraceCanvas canvas)
```

**Eingabe:**

- `canvas` (mut [TraceCanvas](#tracecanvas)): Leinwand

**Ausgabe:** nichts

Wertet die Surface auf einem Gitter über region aus und zeichnet ein Dreiecksnetz mit Normalen.

**Ruft auf:** [SurfaceEval::eval](#surfaceevaleval), [SurfaceEval::normal](#surfaceevalnormal), [TraceCanvas::triangles!](#tracecanvastriangles)

## Turn

*enum* `Turn` · Modul `Geometrie` · Quelle: geometrie.md

Drehsinn um die Tangente der Kante, mit dem ein Träger [`Curve`](#curve_1) eines Blends eine der beiden spiegelbildlichen Mitten wählt. Modul Geometrie.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Positive` | – | 0 B (nur Tag) | Rechte-Hand-Regel um die Tangente der Kante. |
| `Negative` | – | 0 B (nur Tag) | Gegen die Rechte-Hand-Regel. |

# Numerik

Vektoren, Matrizen, Transformationen, Boxen, Solver, Quadratur. Ohne Bezug zu CAD.

[Box2](#box2) · [Box3](#box3) · [BoxTree](#boxtree) · [Cholesky](#cholesky) · [GaussNewton](#gaussnewton) · [GaussNewtonResult](#gaussnewtonresult) · [LeastSquares](#leastsquares) · [Mat3](#mat3) · [Matrix](#matrix) · [Newton](#newton) · [Polynomial](#polynomial) · [QR](#qr) · [Quadrature](#quadrature) · [Roots](#roots) · [SolveError](#solveerror) · [SparseMatrix](#sparsematrix) · [TracedPoints](#tracedpoints) · [Transform](#transform) · [Vec2](#vec2) · [Vec3](#vec3) · [Vector](#vector)

## Box2

*value class* `Box2` · Modul `Numerics` · Quelle: numerik.md

Achsenparalleles Rechteck, z. B. ein Parameterbereich (u, v). min und max dürfen ±∞ sein, z. B. der Bereich einer Plane. Die leere Box (`empty`) ist neutral für `union`.

**Größe:** 32 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `min` | [Vec2](#vec2) | 16 B | Untere linke Ecke, Koordinaten dürfen −∞ sein. |
| `max` | [Vec2](#vec2) | 16 B | Obere rechte Ecke, Koordinaten dürfen +∞ sein. |

**Methoden:** [contains?](#box2contains) · [empty](#box2empty) · [expanded](#box2expanded) · [intersects?](#box2intersects) · [union](#box2union)

### Box2::contains?

```
def contains?(Vec2 p) -> bool
```

**Eingabe:**

- `p` ([Vec2](#vec2)): Punkt

**Ausgabe:** bool: Ob p in der Box liegt

Wahr, wenn p innerhalb der Box liegt.

**Ruft auf:** nichts, was die Architektur nennt

### Box2::empty

```
def empty -> Box2
```

**Eingabe:** keine

**Ausgabe:** [Box2](#box2): Die leere Box

Leere Box, neutral für `union`.

**Ruft auf:** nichts, was die Architektur nennt

### Box2::expanded

```
def expanded(f64 d) -> Box2
```

**Eingabe:**

- `d` (f64): Abstand

**Ausgabe:** [Box2](#box2): Die vergrößerte Box

Um d in jede Richtung vergrößert, z. B. um eine Toleranz.

**Ruft auf:** nichts, was die Architektur nennt

### Box2::intersects?

```
def intersects?(Box2 other) -> bool
```

**Eingabe:**

- `other` ([Box2](#box2)): Zweite Box

**Ausgabe:** bool: Ob sich die Boxen überlappen

Wahr, wenn die Boxen einen gemeinsamen Punkt haben.

**Ruft auf:** nichts, was die Architektur nennt

### Box2::union

```
def union(Box2 other) -> Box2
```

**Eingabe:**

- `other` ([Box2](#box2)): Zweite Box

**Ausgabe:** [Box2](#box2): Die kleinste Box um beide

Vereinigung zweier Boxen.

**Ruft auf:** nichts, was die Architektur nennt

## Box3

*value class* `Box3` · Modul `Numerics` · Quelle: numerik.md

Achsenparalleler Quader im Raum, z. B. eine Bounding Box. Hat laut Doku dieselben Methoden wie [`Box2`](#box2), dazu `diagonal`; die Methoden von Box2 stehen hier einzeln mit Vec3 und Box3. Die leere Box ist neutral für `union`.

**Größe:** 48 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `min` | [Vec3](#vec3) | 24 B | Ecke mit den kleinsten Koordinaten. |
| `max` | [Vec3](#vec3) | 24 B | Ecke mit den größten Koordinaten. |

**Methoden:** [contains?](#box3contains) · [diagonal](#box3diagonal) · [empty](#box3empty) · [expanded](#box3expanded) · [intersects?](#box3intersects) · [union](#box3union)

### Box3::contains?

*nur im Text beschrieben*

```
def contains?(Vec3 p) -> bool
```

**Eingabe:**

- `p` ([Vec3](#vec3)): Punkt

**Ausgabe:** bool: Ob p in der Box liegt

Wahr, wenn p innerhalb der Box liegt.

**Ruft auf:** nichts, was die Architektur nennt

### Box3::diagonal

```
def diagonal -> f64
```

**Eingabe:** keine

**Ausgabe:** f64: Länge der Raumdiagonale

Länge der Raumdiagonale, Maß für die Größe, z. B. um Winkel in Abstände über die Ausdehnung des Suchbereichs umzurechnen.

**Ruft auf:** nichts, was die Architektur nennt

### Box3::empty

*nur im Text beschrieben*

```
def empty -> Box3
```

**Eingabe:** keine

**Ausgabe:** [Box3](#box3): Die leere Box

Leere Box, neutral für `union`.

**Ruft auf:** nichts, was die Architektur nennt

### Box3::expanded

*nur im Text beschrieben*

```
def expanded(f64 d) -> Box3
```

**Eingabe:**

- `d` (f64): Abstand

**Ausgabe:** [Box3](#box3): Die vergrößerte Box

Um d in jede Richtung vergrößert, z. B. um `tol` oder die lineare Auflösung.

**Ruft auf:** nichts, was die Architektur nennt

### Box3::intersects?

*nur im Text beschrieben*

```
def intersects?(Box3 other) -> bool
```

**Eingabe:**

- `other` ([Box3](#box3)): Zweite Box

**Ausgabe:** bool: Ob sich die Boxen überlappen

Wahr, wenn die Boxen einen gemeinsamen Punkt haben, z. B. beim Unterteilen der Suche nach Startpunkten.

**Ruft auf:** nichts, was die Architektur nennt

### Box3::union

*nur im Text beschrieben*

```
def union(Box3 other) -> Box3
```

**Eingabe:**

- `other` ([Box3](#box3)): Zweite Box

**Ausgabe:** [Box3](#box3): Die kleinste Box um beide

Vereinigung zweier Boxen, z. B. beim Zusammensetzen der Box einer NURBS aus ihren Stücken.

**Ruft auf:** nichts, was die Architektur nennt

## BoxTree

*class* `BoxTree` · Modul `Numerics` · Quelle: numerik.md

Räumlicher Index über Box3 (Bounding Volume Hierarchy), z. B. über die Faces eines Bodys oder die Kurven eines Sketches. Deterministisch: Der Aufbau hängt nur von den Boxen und ihrer Reihenfolge ab, und jede Abfrage liefert Indizes aufsteigend, unabhängig vom Weg durch den Baum. Die Doku deklariert keine Attribute; Knoten und Indizes liegen auf dem Heap.

**Größe:** nicht festgelegt; O(n) Knoten mit je einer Box3 (48 B) bei n Boxen, Blätter mit höchstens BOX_TREE_LEAF = 4 Boxen

Keine Attribute.

**Methoden:** [new](#boxtreenew) · [query](#boxtreequery) · [query\_segment](#boxtreequery_segment)

### BoxTree::new

```
def new(Box3 boxes[]) -> BoxTree
```

**Eingabe:**

- `boxes` ([Box3](#box3)[]): Die Boxen; ihr Index ist ihre Kennung in den Abfragen

**Ausgabe:** [BoxTree](#boxtree): Der Baum

Teilt rekursiv entlang der längsten Achse der Hülle am Median der Mittelpunkte (bei gleichen Mittelpunkten nach Index), bis ein Knoten höchstens `BOX_TREE_LEAF` Boxen hat. O(n log n).

**Ruft auf:** nichts, was die Architektur nennt

### BoxTree::query

```
def query(Box3 box) -> usize[]
```

**Eingabe:**

- `box` ([Box3](#box3)): Abfragebox

**Ausgabe:** usize[]: Indizes aller Boxen, die box schneiden, aufsteigend

Läuft durch den Baum und sammelt alle Boxen, die `box` schneiden; das Ergebnis ist aufsteigend sortiert.

**Ruft auf:** [Box3::intersects?](#box3intersects)

### BoxTree::query\_segment

```
def query_segment(Vec3 a, Vec3 b) -> usize[]
```

**Eingabe:**

- `a` ([Vec3](#vec3)): Anfang der Strecke
- `b` ([Vec3](#vec3)): Ende der Strecke

**Ausgabe:** usize[]: Indizes aller Boxen, die die Strecke trifft, aufsteigend

Wie `query`, für die Strecke von a nach b.

**Ruft auf:** nichts, was die Architektur nennt

## Cholesky

*class* `Cholesky` · Modul `Numerics` · Quelle: numerik.md

Ergebnis einer Cholesky-Zerlegung, dicht oder dünn besetzt. Die Doku deklariert keine Attribute; es hält den Faktor L der Zerlegung.

**Größe:** nicht festgelegt; der Faktor L braucht dicht 8 B · n² bzw. dünn 16 B je Eintrag ungleich null

Keine Attribute.

**Methoden:** [solve](#choleskysolve)

### Cholesky::solve

```
def solve(Vector b) -> Vector
```

**Eingabe:**

- `b` ([Vector](#vector)): Rechte Seite

**Ausgabe:** [Vector](#vector): x mit A · x = b

Löst das zerlegte System für die rechte Seite b durch Vorwärts- und Rückwärtseinsetzen.

**Ruft auf:** nichts, was die Architektur nennt

## GaussNewton

*class* `GaussNewton` · Modul `Numerics` · Quelle: numerik.md

Solver für über- und unterbestimmte Systeme vieler Gleichungen mit minimaler Norm, z. B. für den Sketch. Ohne Zustand; was gelöst wird, kommt über den Callback. Rechnet bitgenau reproduzierbar, ohne Threads und mit fester Reihenfolge der Unbekannten.

**Größe:** 0 B (keine Attribute)

Keine Attribute.

**Methoden:** [solve](#gaussnewtonsolve)

### GaussNewton::solve

```
def solve(Fn(Vector) -> (Vector, Matrix) residuals, Vector start, Vector weights, f64 target, f64 accepted) -> Result<GaussNewtonResult, SolveError>
```

**Eingabe:**

- `residuals` (Fn([Vector](#vector)) -&gt; ([Vector](#vector), [Matrix](#matrix))): Liefert zu x die Residuen r und die Jacobi-Matrix J
- `start` ([Vector](#vector)): Startwert der Unbekannten
- `weights` ([Vector](#vector)): Gewichte der Unbekannten, W = diag(weights)
- `target` (f64): Größtes Residuum, unter dem die Iteration aufhört
- `accepted` (f64): Größtes Residuum, bis zu dem das Ergebnis als gelöst gilt

**Ausgabe:** Result&lt;[GaussNewtonResult](#gaussnewtonresult), [SolveError](#solveerror)&gt;: Lösung mit der Jacobi-Matrix an der Lösung, oder `NotConverged`

Iteriert dx = −W⁻¹ Jᵀ (J W⁻¹ Jᵀ + λI)⁻¹ r mit λ = `GN_DAMPING` · größte Diagonale; die symmetrische, positiv definite Matrix wird mit Cholesky gelöst, ab `SPARSE_THRESHOLD` Unbekannten dünn besetzt. Ein Schritt, der das größte Residuum nicht verkleinert, wird bis zu `GN_MAX_SHRINKS` Mal um `GN_SHRINK` verkleinert.

Hört auf, wenn das größte Residuum unter `target` liegt, nach `GN_MAX_STEPS` Schritten oder wenn kein Schritt mehr verbessert. Gelöst, wenn das größte Residuum dann höchstens `accepted` beträgt, sonst `SolveError::NotConverged`. Zählt die Schritte im Trace (`GaussNewtonSteps`).

**Ruft auf:** [Matrix::cholesky](#matrixcholesky), [SparseMatrix::cholesky](#sparsematrixcholesky), [Cholesky::solve](#choleskysolve), [Trace::count](#tracecount)

## GaussNewtonResult

*class* `GaussNewtonResult` · Modul `Numerics` · Quelle: numerik.md

Ergebnis von [`GaussNewton::solve`](#gaussnewtonsolve): die Lösung und die Jacobi-Matrix an ihr, für die Analyse (Rang, Nullraum, abhängige Zeilen) im Sketch.

**Größe:** 64 B + 8 B pro Unbekannte + 8 B pro Eintrag der Jacobi-Matrix (m · n, Heap)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `x` | [Vector](#vector) | 24 B + 8 B pro Element (Heap); n Unbekannte | Die Lösung. |
| `jacobian` | [Matrix](#matrix) | 40 B + 8 B · rows · columns (Heap) | J an der Lösung, für die Analyse mit QR. |

## LeastSquares

*class* `LeastSquares` · Modul `Numerics` · Quelle: numerik.md

Lösung im Sinne kleinster Quadrate, für Fits der Geometrie und die Eckfläche eines Blends. Ohne Zustand.

**Größe:** 0 B (keine Attribute)

Keine Attribute.

**Methoden:** [solve](#leastsquaressolve)

### LeastSquares::solve

```
def solve(Matrix a, Vector b) -> Result<Vector, SolveError>
```

**Eingabe:**

- `a` ([Matrix](#matrix)): Systemmatrix
- `b` ([Vector](#vector)): Rechte Seite

**Ausgabe:** Result&lt;[Vector](#vector), [SolveError](#solveerror)&gt;: x mit minimalem |a·x − b|

x mit minimalem |a·x − b|, über die QR-Zerlegung. Scheitern: [`SolveError`](#solveerror), wenn das System singulär ist.

**Ruft auf:** [Matrix::qr](#matrixqr), [QR::solve](#qrsolve)

## Mat3

*value class* `Mat3` · Modul `Numerics` · Quelle: numerik.md

Dichte 3×3-Matrix fester Größe, für Transformationen.

**Größe:** 72 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `values` | f64[9] | 72 B | Die Einträge zeilenweise. |

**Methoden:** [\*](#mat3_2) · [\*](#mat3_2) · [determinant](#mat3determinant) · [inverse](#mat3inverse) · [transposed](#mat3transposed)

### Mat3::\*

```
def *(Vec3 v) -> Vec3
```

**Eingabe:**

- `v` ([Vec3](#vec3)): Vektor

**Ausgabe:** [Vec3](#vec3): Das Produkt self · v

Matrix mal Vektor.

**Ruft auf:** nichts, was die Architektur nennt

### Mat3::\*

```
def *(Mat3 other) -> Mat3
```

**Eingabe:**

- `other` ([Mat3](#mat3)): Rechter Faktor

**Ausgabe:** [Mat3](#mat3): Das Produkt self · other

Matrix mal Matrix.

**Ruft auf:** nichts, was die Architektur nennt

### Mat3::determinant

```
def determinant -> f64
```

**Eingabe:** keine

**Ausgabe:** f64: Die Determinante

Determinante der Matrix; negativ bei einer Spiegelung.

**Ruft auf:** nichts, was die Architektur nennt

### Mat3::inverse

```
def inverse -> Mat3?
```

**Eingabe:** keine

**Ausgabe:** [Mat3](#mat3)?: Die inverse Matrix oder leer

Inverse Matrix; leer, wenn die Determinante 0 ist.

**Ruft auf:** [Mat3::determinant](#mat3determinant)

### Mat3::transposed

```
def transposed -> Mat3
```

**Eingabe:** keine

**Ausgabe:** [Mat3](#mat3): Die transponierte Matrix

Vertauscht Zeilen und Spalten.

**Ruft auf:** nichts, was die Architektur nennt

## Matrix

*class* `Matrix` · Modul `Numerics` · Quelle: numerik.md

Dicht besetzte Matrix beliebiger Größe, zeilenweise gespeichert. Invariante: len(values) = rows · columns.

**Größe:** 40 B + 8 B · rows · columns (Heap); z. B. 2.000 × 2.000 sind 32 MB

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `rows` | usize | 8 B | Anzahl der Zeilen. |
| `columns` | usize | 8 B | Anzahl der Spalten. |
| `values` | f64[] | 24 B + 8 B · rows · columns (Heap) | Die Einträge zeilenweise. |

**Methoden:** [cholesky](#matrixcholesky) · [qr](#matrixqr)

### Matrix::cholesky

```
def cholesky -> Result<Cholesky, SolveError>
```

**Eingabe:** keine

**Ausgabe:** Result&lt;[Cholesky](#cholesky), [SolveError](#solveerror)&gt;: Die Zerlegung oder `Singular`

Cholesky-Zerlegung einer symmetrischen, positiv definiten Matrix. Vorbedingung: symmetrisch. Scheitert mit [`SolveError`](#solveerror), wenn die Matrix nicht positiv definit ist.

**Ruft auf:** nichts, was die Architektur nennt

### Matrix::qr

```
def qr -> QR
```

**Eingabe:** keine

**Ausgabe:** [QR](#qr): Die QR-Zerlegung

QR-Zerlegung mit Spaltenpivotisierung (Householder). Kosten O(m · n²), bei 2.000 Unbekannten Sekunden.

**Ruft auf:** nichts, was die Architektur nennt

## Newton

*class* `Newton` · Modul `Numerics` · Quelle: numerik.md

Newton-Verfahren für quadratische Systeme mit wenigen Unbekannten, die sehr oft gelöst werden: Projektion auf eine Curve (1) oder Surface (2), Schnitt von Curve und Surface (3), Punkt einer IntersectionCurve (4). Ohne Zustand. Systeme mit bis zu `SMALL_SYSTEM` Unbekannten werden laut Doku ohne Heap gerechnet, weil sie in inneren Schleifen liegen.

**Größe:** 0 B (keine Attribute)

Keine Attribute.

**Methoden:** [solve](#newtonsolve)

### Newton::solve

```
def solve(Fn(Vector) -> (Vector, Matrix) f, Vector start, Vector lower, Vector upper, f64 target) -> Result<Vector, SolveError>
```

**Eingabe:**

- `f` (Fn([Vector](#vector)) -&gt; ([Vector](#vector), [Matrix](#matrix))): Liefert zu x den Wert und die Jacobi-Matrix
- `start` ([Vector](#vector)): Startwert
- `lower` ([Vector](#vector)): Untere Grenze des zulässigen Bereichs, z. B. des Parameterbereichs einer Surface
- `upper` ([Vector](#vector)): Obere Grenze des zulässigen Bereichs
- `target` (f64): Betrag von f, unter dem x als Lösung gilt

**Ausgabe:** Result&lt;[Vector](#vector), [SolveError](#solveerror)&gt;: x mit |f(x)| < target

Sucht x mit f(x) = 0. Ein Schritt, der [lower, upper] verlässt, wird auf den Rand gekürzt; ein Schritt, der |f| nicht verkleinert, wird wie bei [`GaussNewton`](#gaussnewton) verkleinert.

Fertig, wenn |f| unter `target` liegt, sonst nach `NEWTON_MAX_STEPS` Schritten `SolveError::NotConverged`; singuläre Jacobi-Matrix: `SolveError::Singular`. Zählt Aufrufe und Schritte im Trace (`NewtonSolves`, `NewtonSteps`, `NotConverged`).

**Ruft auf:** [Trace::count](#tracecount)

## Polynomial

*class* `Polynomial` · Modul `Numerics` · Quelle: numerik.md

Polynom in Bernstein-Basis über [a, b], für Schnitte in geschlossener Form (z. B. Linie mit Torus ergibt Grad 4). Bernstein statt Cardano oder Ferrari, weil die geschlossenen Formeln bei nahen Nullstellen Stellen auslöschen und Nullstellen verlieren oder erfinden; die Unterteilung findet alle Nullstellen im Intervall stabil. Invariante, hergestellt von `new`: Koeffizienten in Bernstein-Basis über [a, b].

**Größe:** 40 B + 8 B pro Koeffizient (Heap); Länge unbegrenzt, z. B. 5 beim Grad 4

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `coefficients` | f64[] | 24 B + 8 B pro Element (Heap); Grad + 1 Elemente | Koeffizienten in Bernstein-Basis über [a, b]. |
| `a` | f64 | 8 B | Linkes Ende des Intervalls. |
| `b` | f64 | 8 B | Rechtes Ende des Intervalls. |

**Methoden:** [new](#polynomialnew) · [real\_roots](#polynomialreal_roots)

### Polynomial::new

```
def new(f64 power_coefficients[], f64 a, f64 b) -> Polynomial
```

**Eingabe:**

- `power_coefficients` (f64[]): Koeffizienten in Potenzbasis
- `a` (f64): Linkes Ende
- `b` (f64): Rechtes Ende

**Ausgabe:** [Polynomial](#polynomial): Das Polynom in Bernstein-Basis

Wandelt Koeffizienten in Potenzbasis in die Bernstein-Basis über [a, b] um.

**Ruft auf:** nichts, was die Architektur nennt

### Polynomial::real\_roots

```
def real_roots -> f64[]
```

**Eingabe:** keine

**Ausgabe:** f64[]: Alle reellen Nullstellen in [a, b], aufsteigend

Unterteilt rekursiv, solange die Bernstein-Koeffizienten das Vorzeichen wechseln, und poliert mit [`Roots::find_in`](#rootsfind_in). Mehrfache Nullstellen werden einmal geliefert. Nur der Grad 2 wird direkt gelöst, mit der stabilen Form der Mitternachtsformel.

**Ruft auf:** [Roots::find\_in](#rootsfind_in)

## QR

*class* `QR` · Modul `Numerics` · Quelle: numerik.md

Ergebnis einer QR-Zerlegung mit Spaltenpivotisierung (Householder), für kleinste Quadrate und die Analyse der Jacobi-Matrix im Sketch (Rang, Nullraum, redundante Constraints). Die Doku deklariert keine Attribute.

**Größe:** nicht festgelegt; Householder-Vektoren und R brauchen 8 B · m · n, dazu die Permutation

Keine Attribute.

**Methoden:** [dependent\_rows](#qrdependent_rows) · [null\_space](#qrnull_space) · [rank](#qrrank) · [solve](#qrsolve)

### QR::dependent\_rows

```
def dependent_rows -> usize[]
```

**Eingabe:** keine

**Ausgabe:** usize[]: Indizes abhängiger Zeilen

Zeilen, die von früheren Zeilen linear abhängen, in der Reihenfolge der Zeilen, z. B. redundante Constraints.

**Ruft auf:** nichts, was die Architektur nennt

### QR::null\_space

```
def null_space -> Matrix
```

**Eingabe:** keine

**Ausgabe:** [Matrix](#matrix): Basis des Nullraums

Basis des Nullraums der zerlegten Matrix, z. B. die Freiheitsgrade eines Sketches.

**Ruft auf:** nichts, was die Architektur nennt

### QR::rank

```
def rank(f64 threshold) -> usize
```

**Eingabe:**

- `threshold` (f64): Schwelle für die Diagonalelemente von R

**Ausgabe:** usize: Der numerische Rang

Anzahl der Diagonalelemente von R über `threshold`.

**Ruft auf:** nichts, was die Architektur nennt

### QR::solve

```
def solve(Vector b) -> Vector
```

**Eingabe:**

- `b` ([Vector](#vector)): Rechte Seite

**Ausgabe:** [Vector](#vector): Lösung im Sinne kleinster Quadrate

Lösung im Sinne kleinster Quadrate, x mit minimalem |A·x − b|.

**Ruft auf:** nichts, was die Architektur nennt

## Quadrature

*class* `Quadrature` · Modul `Numerics` · Quelle: numerik.md

Adaptive numerische Integration über ein Intervall, ein Rechteck oder ein Dreieck, z. B. für Bogenlängen und Massenberechnung. Ohne Zustand. Die Ordnung der Gauß-Kronrod-Regel und der Gauß-Regel für Dreiecke ist offen.

**Größe:** 0 B (keine Attribute)

Keine Attribute.

**Methoden:** [integrate](#quadratureintegrate) · [integrate\_2d](#quadratureintegrate_2d) · [integrate\_triangle](#quadratureintegrate_triangle)

### Quadrature::integrate

```
def integrate(Fn(f64) -> f64 f, f64 a, f64 b, f64 target) -> Result<f64, SolveError>
```

**Eingabe:**

- `f` (Fn(f64) -&gt; f64): Integrand
- `a` (f64): Untere Grenze
- `b` (f64): Obere Grenze
- `target` (f64): Zielgenauigkeit des Integrals

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Das Integral

Integral von f über [a, b], adaptiv mit Gauß-Kronrod: Teilintervalle, deren Fehlerschätzung über ihrem Anteil an `target` liegt, werden halbiert. Höchstens `QUADRATURE_MAX_INTERVALS` Teilintervalle, sonst `NotConverged`. Zählt die Teilintervalle im Trace (`QuadratureIntervals`).

**Ruft auf:** [Trace::count](#tracecount)

### Quadrature::integrate\_2d

```
def integrate_2d(Fn(f64, f64) -> f64 f, Box2 region, f64 target) -> Result<f64, SolveError>
```

**Eingabe:**

- `f` (Fn(f64, f64) -&gt; f64): Integrand
- `region` ([Box2](#box2)): Rechteck
- `target` (f64): Zielgenauigkeit

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Das Integral über das Rechteck

Wie `integrate`, über ein Rechteck.

**Ruft auf:** [Trace::count](#tracecount)

### Quadrature::integrate\_triangle

```
def integrate_triangle(Fn(f64, f64) -> f64 f, Vec2 a, Vec2 b, Vec2 c, f64 target) -> Result<f64, SolveError>
```

**Eingabe:**

- `f` (Fn(f64, f64) -&gt; f64): Integrand
- `a` ([Vec2](#vec2)): Erste Ecke
- `b` ([Vec2](#vec2)): Zweite Ecke
- `c` ([Vec2](#vec2)): Dritte Ecke
- `target` (f64): Zielgenauigkeit

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Das Integral über das Dreieck

Wie `integrate`, über ein Dreieck, mit einer Gauß-Regel für Dreiecke und Teilung in vier, z. B. für die Massenberechnung auf der Triangulierung eines Face im Parameterraum.

**Ruft auf:** [Trace::count](#tracecount)

## Roots

*class* `Roots` · Modul `Numerics` · Quelle: numerik.md

Nullstelle einer Funktion einer Variablen in einem Intervall mit Vorzeichenwechsel. Ohne Zustand.

**Größe:** 0 B (keine Attribute)

Keine Attribute.

**Methoden:** [find\_in](#rootsfind_in)

### Roots::find\_in

```
def find_in(Fn(f64) -> (f64, f64) f, f64 a, f64 b, f64 target) -> Result<f64, SolveError>
```

**Eingabe:**

- `f` (Fn(f64) -&gt; (f64, f64)): Liefert Wert und Ableitung
- `a` (f64): Linkes Ende des Intervalls
- `b` (f64): Rechtes Ende des Intervalls
- `target` (f64): Genauigkeit der Nullstelle

**Ausgabe:** Result&lt;f64, [SolveError](#solveerror)&gt;: Die Nullstelle in [a, b]

Nullstelle von f in [a, b], wenn f(a) und f(b) verschiedene Vorzeichen haben. Newton, abgesichert durch Bisektion: Ein Newton-Schritt, der das Intervall verlässt, wird durch Halbieren ersetzt; konvergiert damit immer.

Vorbedingung: f(a) und f(b) haben verschiedene Vorzeichen. Zählt die Schritte im Trace (`RootSteps`).

**Ruft auf:** [Trace::count](#tracecount)

## SolveError

*enum* `SolveError` · Modul `Numerics` · Quelle: numerik.md

Scheitern der Solver der Numerik.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `NotConverged` | – | 0 B | Höchstzahl der Schritte erreicht oder kein Schritt verbessert mehr. |
| `Singular` | – | 0 B | Jacobi-Matrix bzw. Gleichungssystem singulär. |

## SparseMatrix

*class* `SparseMatrix` · Modul `Numerics` · Quelle: numerik.md

Dünn besetzte Matrix mit Einträgen in fester Reihenfolge, für Gauß-Newton ab `SPARSE_THRESHOLD` Unbekannten. Die Doku deklariert keine Attribute und kein Format; die Attribute unten sind als zeilenweise komprimiertes Format (CSR) abgeleitet. Invariante: Einträge je Zeile nach Spalte aufsteigend, damit die Zerlegung deterministisch ist.

**Größe:** 88 B + 8 B · (rows + 1) + 16 B · nnz (Heap) bei nnz Einträgen ungleich null

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `rows` | usize | 8 B | Abgeleitet: Anzahl der Zeilen. |
| `columns` | usize | 8 B | Abgeleitet: Anzahl der Spalten. |
| `row_starts` | usize[] | 24 B + 8 B · (rows + 1) (Heap) | Abgeleitet: Beginn jeder Zeile in `column_indices` und `values`. |
| `column_indices` | usize[] | 24 B + 8 B · nnz (Heap) | Abgeleitet: Spalte jedes gespeicherten Eintrags, je Zeile aufsteigend. |
| `values` | f64[] | 24 B + 8 B · nnz (Heap) | Abgeleitet: Werte der gespeicherten Einträge. |

**Methoden:** [cholesky](#sparsematrixcholesky)

### SparseMatrix::cholesky

```
def cholesky -> Result<Cholesky, SolveError>
```

**Eingabe:** keine

**Ausgabe:** Result&lt;[Cholesky](#cholesky), [SolveError](#solveerror)&gt;: Die Zerlegung oder ein Scheitern

Cholesky-Zerlegung mit einer festen Reihenfolge der Unbekannten, damit das Ergebnis bitgenau reproduzierbar ist. Vorbedingung: symmetrisch.

**Ruft auf:** nichts, was die Architektur nennt

## TracedPoints

*class* `TracedPoints` · Modul `Numerics` · Quelle: trace.md · *nur im Text beschrieben*

**Schicht:** Steht nur im Trace, gehört laut dessen Tabelle aber in das Modul der Numerik, die den Trait [`TraceValue`](#tracevalue) der tieferen Schicht Trace implementiert.

Wert eines Ereignisses: Punkte, gezeichnet als Punkte. Implementiert [`TraceValue`](#tracevalue); im Text nur in der Tabelle der Werte genannt, Attribute abgeleitet.

**Größe:** 24 B + 24 B pro Punkt (Heap); Länge unbegrenzt

**Implementiert:** [TraceValue](#tracevalue)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `points` | [Vec3](#vec3)[] | 24 B + 24 B pro Element (Heap); Länge unbegrenzt | Abgeleitet: die gezeichneten Punkte. |

**Methoden:** [new](#tracedpointsnew) · [render](#tracedpointsrender)

### TracedPoints::new

*nur im Text beschrieben*

```
def new(Vec3 points[]) -> TracedPoints
```

**Eingabe:**

- `points` ([Vec3](#vec3)[]): Die Punkte

**Ausgabe:** [TracedPoints](#tracedpoints): Der Wert

Konstruktor aus den Punkten; abgeleitet.

**Ruft auf:** nichts, was die Architektur nennt

### TracedPoints::render

*nur im Text beschrieben*

```
def render(mut TraceCanvas canvas)
```

**Eingabe:**

- `canvas` (mut [TraceCanvas](#tracecanvas)): Leinwand

**Ausgabe:** nichts

Zeichnet die Punkte mit `points!`.

**Ruft auf:** [TraceCanvas::points!](#tracecanvaspoints)

## Transform

*value class* `Transform` · Modul `Numerics` · Quelle: numerik.md

Ähnlichkeitsabbildung: Drehung, Spiegelung, gleichmäßige Skalierung, Verschiebung. Nur Ähnlichkeitsabbildungen, weil unter ihnen jeder analytische Typ derselbe Typ bleibt; eine ungleichmäßige Skalierung ist eine Operation, die Geometrie neu aufbaut. Invariante (vom Erzeuger hergestellt): `linear` ist eine orthogonale Matrix mal einem Skalierungsfaktor.

**Größe:** 96 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `linear` | [Mat3](#mat3) | 72 B | Drehung bzw. Spiegelung, mal Skalierung. |
| `translation` | [Vec3](#vec3) | 24 B | Verschiebung. |

**Methoden:** [apply\_normal](#transformapply_normal) · [apply\_point](#transformapply_point) · [apply\_vector](#transformapply_vector) · [inverse](#transforminverse) · [mirror?](#transformmirror) · [scale](#transformscale) · [then](#transformthen)

### Transform::apply\_normal

```
def apply_normal(Vec3 n) -> Vec3
```

**Eingabe:**

- `n` ([Vec3](#vec3)): Normale

**Ausgabe:** [Vec3](#vec3): Die abgebildete Normale, normiert

Bei einer Ähnlichkeitsabbildung gleich `apply_vector`, normiert.

**Ruft auf:** [Transform::apply\_vector](#transformapply_vector), [Vec3::normalized](#vec3normalized)

### Transform::apply\_point

```
def apply_point(Vec3 p) -> Vec3
```

**Eingabe:**

- `p` ([Vec3](#vec3)): Punkt

**Ausgabe:** [Vec3](#vec3): Der abgebildete Punkt

linear · p + translation.

**Ruft auf:** [Mat3::\*](#mat3_2), [Vec3::+](#vec3_2)

### Transform::apply\_vector

```
def apply_vector(Vec3 v) -> Vec3
```

**Eingabe:**

- `v` ([Vec3](#vec3)): Richtung

**Ausgabe:** [Vec3](#vec3): Die abgebildete Richtung

linear · v, ohne Verschiebung.

**Ruft auf:** [Mat3::\*](#mat3_2)

### Transform::inverse

```
def inverse -> Transform
```

**Eingabe:** keine

**Ausgabe:** [Transform](#transform): Die Umkehrabbildung

Die inverse Ähnlichkeitsabbildung.

**Ruft auf:** nichts, was die Architektur nennt

### Transform::mirror?

```
def mirror? -> bool
```

**Eingabe:** keine

**Ausgabe:** bool: Ob die Abbildung spiegelt

Wahr, wenn die Determinante von `linear` negativ ist; dann dreht sich die Orientierung um, z. B. die Normale einer Surface.

**Ruft auf:** [Mat3::determinant](#mat3determinant)

### Transform::scale

```
def scale -> f64
```

**Eingabe:** keine

**Ausgabe:** f64: Der Skalierungsfaktor

Skalierungsfaktor der Ähnlichkeitsabbildung; starre Bewegungen haben 1.

**Ruft auf:** nichts, was die Architektur nennt

### Transform::then

```
def then(Transform next) -> Transform
```

**Eingabe:**

- `next` ([Transform](#transform)): Die danach angewandte Abbildung

**Ausgabe:** [Transform](#transform): Die Verkettung

Erst self, dann next.

**Ruft auf:** nichts, was die Architektur nennt

## Vec2

*value class* `Vec2` · Modul `Numerics` · Quelle: numerik.md

Vektor in der Ebene, Punkt oder Richtung in (u, v).

**Größe:** 16 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `x` | f64 | 8 B | Erste Koordinate. |
| `y` | f64 | 8 B | Zweite Koordinate. |

**Methoden:** [\*](#vec2_1) · [+](#vec2_2) · [-](#vec2-) · [cross](#vec2cross) · [dot](#vec2dot) · [length](#vec2length) · [normalized](#vec2normalized)

### Vec2::\*

```
def *(f64 factor) -> Vec2
```

**Eingabe:**

- `factor` (f64): Faktor

**Ausgabe:** [Vec2](#vec2): Der skalierte Vektor

Multiplikation mit einem Skalar.

**Ruft auf:** nichts, was die Architektur nennt

### Vec2::+

```
def +(Vec2 other) -> Vec2
```

**Eingabe:**

- `other` ([Vec2](#vec2)): Summand

**Ausgabe:** [Vec2](#vec2): Die Summe

Komponentenweise Summe.

**Ruft auf:** nichts, was die Architektur nennt

### Vec2::-

```
def -(Vec2 other) -> Vec2
```

**Eingabe:**

- `other` ([Vec2](#vec2)): Subtrahend

**Ausgabe:** [Vec2](#vec2): Die Differenz

Komponentenweise Differenz.

**Ruft auf:** nichts, was die Architektur nennt

### Vec2::cross

```
def cross(Vec2 other) -> f64
```

**Eingabe:**

- `other` ([Vec2](#vec2)): Zweiter Vektor

**Ausgabe:** f64: z-Komponente des Kreuzprodukts

z-Komponente des Kreuzprodukts, positiv, wenn other links von self liegt.

**Ruft auf:** nichts, was die Architektur nennt

### Vec2::dot

```
def dot(Vec2 other) -> f64
```

**Eingabe:**

- `other` ([Vec2](#vec2)): Zweiter Vektor

**Ausgabe:** f64: Das Skalarprodukt

Skalarprodukt.

**Ruft auf:** nichts, was die Architektur nennt

### Vec2::length

```
def length -> f64
```

**Eingabe:** keine

**Ausgabe:** f64: Die euklidische Länge

Euklidische Länge.

**Ruft auf:** nichts, was die Architektur nennt

### Vec2::normalized

```
def normalized -> Vec2?
```

**Eingabe:** keine

**Ausgabe:** [Vec2](#vec2)?: Der Einheitsvektor oder leer

Auf Länge 1 normiert; leer, wenn die Länge 0 ist.

**Ruft auf:** [Vec2::length](#vec2length)

## Vec3

*value class* `Vec3` · Modul `Numerics` · Quelle: numerik.md

Vektor im Raum. Punkte und Richtungen haben denselben Typ; ob ein Vec3 ein Punkt oder eine Richtung ist, entscheidet die Verwendung, z. B. [`Transform::apply_point`](#transformapply_point) bzw. `apply_vector`.

**Größe:** 24 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `x` | f64 | 8 B | x-Koordinate. |
| `y` | f64 | 8 B | y-Koordinate. |
| `z` | f64 | 8 B | z-Koordinate. |

**Methoden:** [\*](#vec3_1) · [+](#vec3_2) · [-](#vec3-) · [cross](#vec3cross) · [dist](#vec3dist) · [dot](#vec3dot) · [length](#vec3length) · [normalized](#vec3normalized)

### Vec3::\*

```
def *(f64 factor) -> Vec3
```

**Eingabe:**

- `factor` (f64): Faktor

**Ausgabe:** [Vec3](#vec3): Der skalierte Vektor

Multiplikation mit einem Skalar.

**Ruft auf:** nichts, was die Architektur nennt

### Vec3::+

```
def +(Vec3 other) -> Vec3
```

**Eingabe:**

- `other` ([Vec3](#vec3)): Summand

**Ausgabe:** [Vec3](#vec3): Die Summe

Komponentenweise Summe.

**Ruft auf:** nichts, was die Architektur nennt

### Vec3::-

```
def -(Vec3 other) -> Vec3
```

**Eingabe:**

- `other` ([Vec3](#vec3)): Subtrahend

**Ausgabe:** [Vec3](#vec3): Die Differenz

Komponentenweise Differenz.

**Ruft auf:** nichts, was die Architektur nennt

### Vec3::cross

```
def cross(Vec3 other) -> Vec3
```

**Eingabe:**

- `other` ([Vec3](#vec3)): Zweiter Vektor

**Ausgabe:** [Vec3](#vec3): Das Kreuzprodukt

Kreuzprodukt self × other.

**Ruft auf:** nichts, was die Architektur nennt

### Vec3::dist

```
def dist(Vec3 other) -> f64
```

**Eingabe:**

- `other` ([Vec3](#vec3)): Zweiter Punkt

**Ausgabe:** f64: Der Abstand

Abstand der Punkte self und other.

**Ruft auf:** nichts, was die Architektur nennt

### Vec3::dot

```
def dot(Vec3 other) -> f64
```

**Eingabe:**

- `other` ([Vec3](#vec3)): Zweiter Vektor

**Ausgabe:** f64: Das Skalarprodukt

Skalarprodukt.

**Ruft auf:** nichts, was die Architektur nennt

### Vec3::length

```
def length -> f64
```

**Eingabe:** keine

**Ausgabe:** f64: Die euklidische Länge

Euklidische Länge.

**Ruft auf:** nichts, was die Architektur nennt

### Vec3::normalized

```
def normalized -> Vec3?
```

**Eingabe:** keine

**Ausgabe:** [Vec3](#vec3)?: Der Einheitsvektor oder leer

Auf Länge 1 normiert; leer, wenn die Länge 0 ist.

**Ruft auf:** [Vec3::length](#vec3length)

## Vector

*class* `Vector` · Modul `Numerics` · Quelle: numerik.md

Vektor beliebiger Länge für die lineare Algebra und die Solver. Keine Invarianten außer der Länge.

**Größe:** 24 B + 8 B · n (Heap) bei n Elementen; Länge unbegrenzt, z. B. bis SMALL_SYSTEM = 4 bei Newton, etwa 2.000 Unbekannte in einem großen Sketch (16 KB)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `values` | f64[] | 24 B + 8 B · n (Heap) | Die Komponenten. |

# Trace

Aufzeichnung von Spans, Zählern und Ereignissen, in jeder Schicht verwendet.

[Counter](#counter) · [CounterSet](#counterset) · [RenderedTrace](#renderedtrace) · [Span](#span) · [Trace](#trace_1) · [TraceBuffer](#tracebuffer) · [TraceCanvas](#tracecanvas) · [TraceEntry](#traceentry) · [TraceEvent](#traceevent_1) · [TraceFork](#tracefork_1) · [TraceItem](#traceitem) · [TraceLevel](#tracelevel_1) · [TraceObject](#traceobject) · [TraceRecord](#tracerecord_1) · [TraceSink](#tracesink) · [TraceValue](#tracevalue)

## Counter

*enum* `Counter` · Modul `Trace` · Quelle: trace.md

Zähler für Arbeit in inneren Schleifen. Weil der Kernel deterministisch rechnet, sind sie auf jeder Maschine gleich und werden in den Tests mit dem Snapshot verglichen. Die Varianten stehen in der Doku nur als Tabelle; ihre Anzahl ist `COUNTER_COUNT` (18).

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `CandidatePairs` | – | 0 B | Kandidatenpaare nach dem Vorsortieren (Operationen). |
| `FaceIntersections` | – | 0 B | Schnitte zweier Faces (Face-Algorithmen). |
| `Classifications` | – | 0 B | Klassifikationen eines Punkts bezüglich eines Face oder Bodys (Face-Algorithmen). |
| `ClassifyRetries` | – | 0 B | Verschiebungen des Punkts in `classify`, weil die Strecke nicht entscheidbar war (Face-Algorithmen). |
| `SurfaceIntersections` | – | 0 B | Schnitte zweier Surfaces (Geometrische Algorithmen). |
| `CurveSurfaceIntersections` | – | 0 B | Schnitte von Curve und Surface (Geometrische Algorithmen). |
| `Projections` | – | 0 B | Projektionen eines Punkts auf eine Curve oder Surface (Geometrische Algorithmen). |
| `MarchingSteps` | – | 0 B | Schritte beim Verfolgen einer Schnittkurve (Geometrische Algorithmen). |
| `SurfaceEvaluations` | – | 0 B | Auswertungen einer Surface (Geometrie). |
| `CurveEvaluations` | – | 0 B | Auswertungen einer Curve (Geometrie). |
| `Fits` | – | 0 B | Gebaute Fits prozeduraler Geometrie (Geometrie). |
| `NewtonSolves` | – | 0 B | Aufrufe von Newton (Numerik). |
| `NewtonSteps` | – | 0 B | Schritte von Newton über alle Aufrufe (Numerik). |
| `NotConverged` | – | 0 B | Solver, die mit `NotConverged` endeten (Numerik). |
| `GaussNewtonSteps` | – | 0 B | Schritte von Gauß-Newton, z. B. im Sketch (Numerik). |
| `RootSteps` | – | 0 B | Schritte der Nullstellensuche einer Funktion (Numerik). |
| `QuadratureIntervals` | – | 0 B | Teilintervalle bzw. Dreiecke der adaptiven Quadratur (Numerik). |
| `LeafCopies` | – | 0 B | Kopierte Blätter beim Schreiben in der Arena, ein Maß für den neu belegten Speicher (Arena). |

## CounterSet

*class* `CounterSet` · Modul `Trace` · Quelle: trace.md

Ein Wert pro Variante von [`Counter`](#counter), indiziert durch die Variante. Addition ganzer Zahlen hängt nicht von der Reihenfolge ab, die Summen sind also auch bei parallelen Phasen deterministisch.

**Größe:** 144 B (COUNTER_COUNT = 18 × 8 B)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `values` | u64[COUNTER_COUNT] | 144 B (COUNTER_COUNT = 18) | Ein Wert pro Variante von Counter. |

**Methoden:** [+](#counterset_1) · [get](#countersetget)

### CounterSet::+

```
def +(CounterSet other) -> CounterSet
```

**Eingabe:**

- `other` ([CounterSet](#counterset)): Zweiter Satz

**Ausgabe:** [CounterSet](#counterset): Die komponentenweise Summe

Summiert die Zähler komponentenweise, z. B. beim Schließen eines Spans und in `join!`.

**Ruft auf:** nichts, was die Architektur nennt

### CounterSet::get

```
def get(Counter counter) -> u64
```

**Eingabe:**

- `counter` ([Counter](#counter)): Welcher Zähler

**Ausgabe:** u64: Der Wert des Zählers

Liest den Wert eines Zählers.

**Ruft auf:** nichts, was die Architektur nennt

## RenderedTrace

*class* `RenderedTrace` · Modul `Trace` · Quelle: trace.md · *nur im Text beschrieben*

Ein gezeichneter Trace ohne Verweise auf Objekte des Kernels, Ergebnis von [`TraceRecord::render`](#tracerecordrender), für Dateien und die UI (Visualizer). Im Text nur benannt; Attribute und Format sind offen.

**Größe:** nicht festgelegt

Keine Attribute.

## Span

*enum* `Span` · Modul `Trace` · Quelle: trace.md

Verzeichnis aller Spans, von oben nach unten nach Schichten; eine neue Variante kommt zuerst hierher. Spans klammern Phasen, nicht einzelne Aufrufe eines Solvers. Wächst mit den Operationen.

**Größe:** 16 B (größte Variante 8 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Feature` | [Name](#name) feature | 8 B | Das ganze Feature. |
| `Naming` | – | 0 B | Benennen am Ende des Features ([`Namer.finish!`](#namerfinish)). |
| `PlanarSheet` | – | 0 B | Operation PlanarSheet. |
| `Extrude` | – | 0 B | Operation Extrude. |
| `Boolean` | – | 0 B | Operation Boolean. |
| `BooleanPresort` | – | 0 B | Phase Vorsortieren des Booleans. |
| `BooleanEvents` | – | 0 B | Phase Ereignisse des Booleans. |
| `BooleanCurves` | – | 0 B | Phase Schnittkurven des Booleans. |
| `BooleanGroup` | – | 0 B | Phase Gruppieren des Booleans. |
| `BooleanImprint` | – | 0 B | Phase Einprägen des Booleans. |
| `BooleanClassify` | – | 0 B | Phase Klassifizieren des Booleans. |
| `BooleanAssemble` | – | 0 B | Phase Zusammensetzen des Booleans. |
| `BooleanCheck` | – | 0 B | Phase Prüfen des Booleans. |
| `Blend` | – | 0 B | Operation Blend. |
| `BlendDefinition` | – | 0 B | Phase A des Blends. |
| `BlendGeometry` | – | 0 B | Phase B des Blends. |
| `BlendSew` | – | 0 B | Phase C des Blends. |
| `BlendCheck` | – | 0 B | Phase D des Blends. |
| `Tessellation` | – | 0 B | Tessellierung in der Auswertung. |
| `MassProperties` | – | 0 B | Massenberechnung in der Auswertung. |
| `DeepCheck` | – | 0 B | Gründliche Prüfung in der Auswertung. |
| `SketchSolve` | – | 0 B | Lösen eines Sketches. |
| `Slot` | u32 index | 4 B | Ein Platz einer parallelen Phase. |

## Trace

*class* `Trace` · Modul `Trace` · Quelle: trace.md

Einstieg des Kernels in die Aufzeichnung: Spans, Zähler und Ereignisse. Ohne Zustand, den der Aufrufer übergeben muss: Die Aufzeichnung des laufenden Features hängt am Thread (Thread Local) und existiert nur innerhalb von `record`. Der Kernel liest den Trace nie, um etwas zu entscheiden; ein Ergebnis ist mit und ohne Trace bitgleich. Auf `Off` kostet jede Aufrufstelle einen Vergleich.

**Größe:** 0 B (keine Attribute; der Zustand liegt im Thread Local)

Keine Attribute.

**Methoden:** [count](#tracecount) · [event](#traceevent) · [fork](#tracefork) · [level](#tracelevel) · [record](#tracerecord) · [span](#tracespan)

### Trace::count

```
def count(Counter counter, u64 n)
```

**Eingabe:**

- `counter` ([Counter](#counter)): Welcher Zähler
- `n` (u64): Wie viel gezählt wird

**Ausgabe:** nichts

Zählt n zum Zähler im innersten offenen Span. Auf `Off` nichts. Für innere Schleifen gedacht: auf `Spans` eine Addition in den Puffer des Threads, keine atomare Operation.

**Ruft auf:** nichts, was die Architektur nennt

### Trace::event

```
def event(Module module, Fn() -> TraceEvent build)
```

**Eingabe:**

- `module` ([Module](#module)): Schicht, die aufzeichnet
- `build` (Fn() -&gt; [TraceEvent](#traceevent_1)): Baut das Ereignis; wird nur auf Full aufgerufen

**Ausgabe:** nichts

Auf `Full` ruft es build auf und hängt das Ereignis an. Sonst wird build nicht aufgerufen, also nichts berechnet oder kopiert; was nur der Trace braucht (ein Text, ein Klon der World), steht deshalb in build.

**Ruft auf:** nichts, was die Architektur nennt

### Trace::fork

```
def fork(usize slots) -> TraceFork
```

**Eingabe:**

- `slots` (usize): Anzahl der Plätze der parallelen Phase

**Ausgabe:** [TraceFork](#tracefork_1): Vorbereitung der parallelen Phase

Bereitet eine parallele Phase nach dem Muster der Nebenläufigkeit vor, mit `slots` Plätzen im innersten offenen Span. Aufgerufen von der Stelle, die das Muster umsetzt, nicht von den einzelnen Algorithmen.

**Ruft auf:** nichts, was die Architektur nennt

### Trace::level

```
def level -> TraceLevel
```

**Eingabe:** keine

**Ausgabe:** [TraceLevel](#tracelevel_1): Stufe des laufenden Features

Stufe des laufenden Features, `Off` ohne laufende Aufzeichnung (z. B. in einem Unit Test). Darf nur entscheiden, ob aufgezeichnet wird, nie ein Ergebnis.

**Ruft auf:** nichts, was die Architektur nennt

### Trace::record

```
def record(TraceLevel level, Fn() -> T body) -> (T, TraceRecord?)
```

**Eingabe:**

- `level` ([TraceLevel](#tracelevel_1)): Stufe der Aufzeichnung
- `body` (Fn() -&gt; T): Die Arbeit, die aufgezeichnet wird, an der Grenze das Feature

**Ausgabe:** (T, [TraceRecord](#tracerecord_1)?): Ergebnis von body und die Aufzeichnung, leer bei Off

Legt die Aufzeichnung für body auf diesem Thread an, mit Zeit 0 beim Aufruf, und gibt sie danach zurück; leer bei `Off`. Nur für die Grenze am Feature ([`Part.regenerate!`](#partregenerate), [`Part.preview`](#partpreview)) und für Tests.

Weil [`Bug.guard`](#bugguard) innerhalb von body liegt, endet `record` immer normal; Spans, die ein Abbruch offen gelassen hat, schließt es mit der Zeit des Abbruchs und setzt `aborted`.

**Ruft auf:** nichts, was die Architektur nennt

### Trace::span

```
def span(Span span, Module module, Fn() -> T body) -> T
```

**Eingabe:**

- `span` ([Span](#span)): Welcher Abschnitt der Arbeit geklammert wird
- `module` ([Module](#module)): Schicht, die aufzeichnet
- `body` (Fn() -&gt; T): Die Arbeit des Abschnitts

**Ausgabe:** T: Das Ergebnis von body

Führt body aus und klammert es auf den Stufen `Spans` und `Full` mit `Begin` und `End`; `End` trägt die Dauer und die Summe der Zähler im Span einschließlich der inneren Spans. Auf `Off` nur der Aufruf von body.

Bricht body mit einem Bug ab, schließt `record` an der Grenze den offenen Span. Spans gehören nicht in innere Schleifen: Ein Span kostet zwei Abfragen der Uhr.

**Ruft auf:** nichts, was die Architektur nennt

## TraceBuffer

*class* `TraceBuffer` · Modul `Trace` · Quelle: trace.md

Einträge und Zähler eines Platzes einer parallelen Phase, bis [`TraceFork::join!`](#traceforkjoin) sie übernimmt.

**Größe:** 168 B + 184 B pro Eintrag (Heap); Länge unbegrenzt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `entries` | [TraceEntry](#traceentry)[] | 24 B + 184 B pro Element (Heap); Länge unbegrenzt | Die Einträge des Platzes in ihrer Reihenfolge. |
| `counters` | [CounterSet](#counterset) | 144 B | Die Zähler, die im Platz angefallen sind. |

## TraceCanvas

*class* `TraceCanvas` · Modul `Trace` · Quelle: trace.md

Leinwand, auf die sich Werte von Ereignissen zeichnen: Punkte, Linienzüge, Dreiecksnetze und Koordinatensysteme als flache Arrays von Koordinaten, ohne Typen der Geometrie. Die Genauigkeit wählt, wer zeichnet.

**Größe:** 16 B (deklarierte Attribute; wohin gezeichnet wird, ist nicht deklariert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `chord` | f64 | 8 B | Größte Abweichung der Zeichnung von der Geometrie, in mm. |
| `angle` | f64 | 8 B | Größter Winkel zwischen benachbarten Normalen bzw. Tangenten, in rad. |

**Methoden:** [frame!](#tracecanvasframe) · [points!](#tracecanvaspoints) · [polyline!](#tracecanvaspolyline) · [triangles!](#tracecanvastriangles)

### TraceCanvas::frame!

```
def frame!(f64 axes[])
```

**Eingabe:**

- `axes` (f64[]): Ursprung, x-, y- und z-Achse, je drei Koordinaten

**Ausgabe:** nichts

Zeichnet ein Koordinatensystem, z. B. das eines Sketches.

**Ruft auf:** nichts, was die Architektur nennt

### TraceCanvas::points!

```
def points!(f64 xyz[])
```

**Eingabe:**

- `xyz` (f64[]): Punkte, je drei Koordinaten

**Ausgabe:** nichts

Zeichnet Punkte.

**Ruft auf:** nichts, was die Architektur nennt

### TraceCanvas::polyline!

```
def polyline!(f64 xyz[])
```

**Eingabe:**

- `xyz` (f64[]): Punkte des Linienzugs, je drei Koordinaten

**Ausgabe:** nichts

Zeichnet einen Linienzug.

**Ruft auf:** nichts, was die Architektur nennt

### TraceCanvas::triangles!

```
def triangles!(f64 xyz[], f64 normals[], u32 indices[])
```

**Eingabe:**

- `xyz` (f64[]): Punkte, je drei Koordinaten
- `normals` (f64[]): Normale pro Punkt, je drei Koordinaten
- `indices` (u32[]): Je drei Indizes ein Dreieck

**Ausgabe:** nichts

Zeichnet ein Dreiecksnetz mit Normalen pro Punkt.

**Ruft auf:** nichts, was die Architektur nennt

## TraceEntry

*class* `TraceEntry` · Modul `Trace` · Quelle: trace.md

Ein Eintrag eines Traces: Beginn oder Ende eines Spans oder ein Ereignis, mit Zeit, Thread und Modul. `time` und `thread` sind nicht deterministisch und werden beim Vergleich übergangen.

**Größe:** 184 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `time` | u64 | 8 B | ns seit Beginn des Features auf der monotonen Uhr, angezeigt in ms. |
| `thread` | u32 | 4 B | Nummer des Threads, 0 für den Thread des Features. |
| `module` | [Module](#module) | 1 B (gepolstert auf 4 B) | Schicht, die aufgezeichnet hat. |
| `item` | [TraceItem](#traceitem) | 168 B | Was aufgezeichnet wurde. |

## TraceEvent

*class* `TraceEvent` · Modul `Trace` · Quelle: trace.md

Ein Ereignis: was der Kernel gerade berechnet hat, mit Text für Entwickler, betroffenen Objekten und Werten zum Zeichnen. Nur auf der Stufe `Full`, gebaut im Callback von [`Trace::event`](#traceevent). Werte halten nur Verweise auf unveränderliche Geometrie, kopieren nichts.

**Größe:** 72 B + 1 B pro Byte Text + 8 B pro Objekt + 8 B pro Wert (Heap) + Heap der Werte (16 B + Größe des Werts je geteiltem Wert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `text` | String | 24 B + 1 B pro Byte (Heap) | Text für Entwickler, z. B. "Schnitt Face 12 × Face 88: 2 Kurven"; nie für die UI des Anwenders. |
| `objects` | [TraceObject](#traceobject)[] | 24 B + 8 B pro Element (Heap); Länge unbegrenzt | Objekte der World, die das Ereignis betrifft, für die Auswahl im Visualizer. |
| `values` | Shared&lt;[TraceValue](#tracevalue)&gt;[] | 24 B + 8 B pro Element (Heap, als Trait-Objekt in z. B. Rust 16 B); Länge unbegrenzt | Was gezeichnet wird. |

**Methoden:** [new](#traceeventnew)

### TraceEvent::new

*nur im Text beschrieben*

```
def new(String text, TraceObject objects[], Shared<TraceValue> values[]) -> TraceEvent
```

**Eingabe:**

- `text` (String): Text für Entwickler
- `objects` ([TraceObject](#traceobject)[]): Betroffene Objekte
- `values` (Shared&lt;[TraceValue](#tracevalue)&gt;[]): Zu zeichnende Werte

**Ausgabe:** [TraceEvent](#traceevent_1): Das Ereignis

Konstruktor aus Text, Objekten und Werten, im Beispiel des Booleans im Callback von [`Trace::event`](#traceevent) aufgerufen.

**Ruft auf:** nichts, was die Architektur nennt

## TraceFork

*class* `TraceFork` · Modul `Trace` · Quelle: trace.md

Vorbereitung einer parallelen Phase im Trace: Jeder Platz zeichnet in einen eigenen Puffer ohne Sperre auf, danach werden die Puffer in der Reihenfolge der Plätze angehängt. So ist die Reihenfolge der Einträge eine Funktion der Eingabe, egal welcher Thread welchen Platz bearbeitet hat. Erzeugt von [`Trace::fork`](#tracefork); die Doku deklariert keine Attribute.

**Größe:** nicht festgelegt (keine Attribute deklariert)

Keine Attribute.

**Methoden:** [join!](#traceforkjoin) · [run\_slot](#traceforkrun_slot)

### TraceFork::join!

```
def move join!(move TraceBuffer buffers[])
```

**Eingabe:**

- `buffers` (move [TraceBuffer](#tracebuffer)[]): Die Puffer aller Plätze; buffers[i] gehört zum Platz i

**Ausgabe:** nichts

Auf dem Thread, der die parallele Phase gestartet hat, nach dem Join: hängt die Puffer in der Reihenfolge der Plätze an die Aufzeichnung an und zählt ihre Zähler zum offenen Span. Verbraucht self und die Puffer.

**Ruft auf:** [CounterSet::+](#counterset_1)

### TraceFork::run\_slot

```
def run_slot(usize index, Fn() -> T body) -> (T, TraceBuffer)
```

**Eingabe:**

- `index` (usize): Index des Platzes
- `body` (Fn() -&gt; T): Die Arbeit des Platzes

**Ausgabe:** (T, [TraceBuffer](#tracebuffer)): Ergebnis von body und der Puffer des Platzes

Auf dem Thread, der den Platz `index` bearbeitet: zeichnet body in einen eigenen Puffer auf, geklammert vom Span `Slot(index)`. Einträge paralleler Phasen entstehen nur hier; ein Thread, der ohne Platz aufzeichnet, gehört zu keiner Reihenfolge.

**Ruft auf:** [Trace::span](#tracespan)

## TraceItem

*enum* `TraceItem` · Modul `Trace` · Quelle: trace.md

Art eines Eintrags im Trace.

**Größe:** 168 B (größte Variante End 160 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Begin` | [Span](#span) span | 16 B | Beginn eines Spans. |
| `End` | [Span](#span) span, [CounterSet](#counterset) counters | 160 B | Ende eines Spans mit den Zählern, die in ihm angefallen sind, einschließlich der inneren Spans. |
| `Event` | [TraceEvent](#traceevent_1) event | 72 B | Ein Ereignis mit Geometrie und Text. |

## TraceLevel

*enum* `TraceLevel` · Modul `Trace` · Quelle: trace.md

Stufe der Aufzeichnung, gesetzt für ein ganzes Feature am Bauteil (`Part.trace_level`).

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Off` | – | 0 B | Nichts wird aufgezeichnet; ein Vergleich pro Aufrufstelle. Standard. |
| `Spans` | – | 0 B | Beginn und Ende jedes Spans mit Zeit, dazu die Zähler; für Performance-Tests und Messungen im Release-Build. |
| `Full` | – | 0 B | Zusätzlich Ereignisse mit Geometrie und Text; für Debug-Log und Visualizer. |

## TraceObject

*value class* `TraceObject` · Modul `Trace` · Quelle: trace.md

Verweis auf ein Objekt der World in einem Ereignis, über Art und Index der ID, ohne Typ der Topologie.

**Größe:** 8 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `kind` | [TopologyKind](#topologykind) | 1 B (gepolstert auf 4 B) | Art des Objekts, z. B. Face. |
| `index` | u32 | 4 B | Index der ID, z. B. [`FaceId.index`](#idindex); gilt in der World des Features. |

**Methoden:** [new](#traceobjectnew)

### TraceObject::new

*nur im Text beschrieben*

```
def new(TopologyKind kind, u32 index) -> TraceObject
```

**Eingabe:**

- `kind` ([TopologyKind](#topologykind)): Art des Objekts
- `index` (u32): Index der ID

**Ausgabe:** [TraceObject](#traceobject): Der Verweis

Konstruktor aus Art und Index, im Beispiel des Booleans aufgerufen.

**Ruft auf:** nichts, was die Architektur nennt

## TraceRecord

*class* `TraceRecord` · Modul `Trace` · Quelle: trace.md

Die Aufzeichnung eines Features, Ergebnis von [`Trace::record`](#tracerecord), an den [`TraceSink`](#tracesink) übergeben. Invariante, hergestellt von `record` und `join!`: Die Einträge stehen in deterministischer Reihenfolge (parallele Phasen nach Plätzen), die Spans sind geschachtelt und geschlossen; ohne `time` und `thread` ist die Aufzeichnung zweier Läufe derselben Eingabe gleich. Sie hält Verweise auf Geometrie und World, keine Kopien.

**Größe:** 192 B + 184 B pro Eintrag (Heap) + Heap der Ereignisse

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `feature` | [Name](#name) | 8 B | Name des Features, z. B. Blend 1. |
| `level` | [TraceLevel](#tracelevel_1) | 1 B (gepolstert auf 8 B) | Stufe, mit der aufgezeichnet wurde. |
| `entries` | [TraceEntry](#traceentry)[] | 24 B + 184 B pro Element (Heap); Länge unbegrenzt | Die Einträge in deterministischer Reihenfolge. |
| `counters` | [CounterSet](#counterset) | 144 B | Summe der Zähler des ganzen Features. |
| `aborted` | bool | 1 B (gepolstert auf 8 B) | Das Feature brach mit einem Bug ab, offene Spans wurden an der Grenze geschlossen. |

**Methoden:** [first\_difference](#tracerecordfirst_difference) · [log](#tracerecordlog) · [render](#tracerecordrender)

### TraceRecord::first\_difference

```
def first_difference(TraceRecord other) -> usize?
```

**Eingabe:**

- `other` ([TraceRecord](#tracerecord_1)): Die zweite Aufzeichnung

**Ausgabe:** usize?: Index des ersten Unterschieds oder leer

Index des ersten Eintrags, in dem sich self und other unterscheiden, ohne `time` und `thread`. Werte von Ereignissen werden über ihre Zeichnung verglichen. Leer, wenn beide gleich sind; zeigt z. B., wo zwei Versionen des Kernels auseinanderlaufen.

**Ruft auf:** [TraceValue::render](#tracevaluerender)

### TraceRecord::log

```
def log -> String
```

**Eingabe:** keine

**Ausgabe:** String: Das Debug-Log

Die Textform, eine Zeile pro Eintrag: Zeit seit Beginn des Features in ms, Thread, Modul, Einrückung nach Span, Text; am Ende eines Spans seine Dauer und die Zähler, die nicht null sind.

**Ruft auf:** [TraceValue::describe](#tracevaluedescribe)

### TraceRecord::render

```
def render(f64 chord, f64 angle) -> RenderedTrace
```

**Eingabe:**

- `chord` (f64): Größte Abweichung der Zeichnung von der Geometrie, in mm
- `angle` (f64): Größter Winkel zwischen benachbarten Normalen bzw. Tangenten, in rad

**Ausgabe:** [RenderedTrace](#renderedtrace): Der Trace ohne Verweise auf Objekte des Kernels

Zeichnet alle Werte aller Ereignisse mit dieser Genauigkeit und gibt den Trace ohne Verweise auf Objekte des Kernels zurück, z. B. um ihn in eine Datei zu schreiben oder an die UI zu schicken. Gezeichnet wird erst hier, nicht beim Aufzeichnen, damit die Zeiten des Features nicht verfälscht werden.

**Ruft auf:** [TraceValue::render](#tracevaluerender)

## TraceSink

*trait* `TraceSink` · Modul `Trace` · Quelle: trace.md

Interface, über das die Anwendung bestimmt, wohin der Trace geht; am Bauteil gesetzt (`Part.trace_sink`). Bekommt die Aufzeichnung jedes Features, sobald es fertig ist, bei Erfolg, Scheitern und Bug. Der Kernel liefert eine Implementierung, die Log und gezeichneten Trace in ein Verzeichnis schreibt, die UI eine, die an den Visualizer gibt.

**Methoden:** [write!](#tracesinkwrite)

### TraceSink::write!

```
def write!(move TraceRecord record)
```

**Eingabe:**

- `record` (move [TraceRecord](#tracerecord_1)): Die Aufzeichnung des Features

**Ausgabe:** nichts

Übernimmt die Aufzeichnung eines Features. Will der Sink sie speichern oder über eine Prozessgrenze schicken, zeichnet er sie vorher mit [`TraceRecord::render`](#tracerecordrender). Braucht exklusiven Zugriff auf self.

**Ruft auf:** nichts, was die Architektur nennt

## TraceValue

*trait* `TraceValue` · Modul `Trace` · Quelle: trace.md

Interface für Werte, die ein Ereignis zeichnet. Der Trace liegt ganz unten und kennt keine Kurven, Flächen oder Topologie; jede Schicht implementiert den Trait für ihre Werte und zeichnet sie mit den Grundformen der [`TraceCanvas`](#tracecanvas). Werte werden erst beim Ansehen oder Schreiben gezeichnet.

**Implementiert von:** [TracedCurve](#tracedcurve), [TracedPCurve](#tracedpcurve), [TracedPoints](#tracedpoints), [TracedSurface](#tracedsurface), [TracedWorld](#tracedworld)

**Methoden:** [describe](#tracevaluedescribe) · [render](#tracevaluerender)

### TraceValue::describe

```
def describe -> String
```

**Eingabe:** keine

**Ausgabe:** String: Kurze Beschreibung

Kurze Beschreibung für das Log, z. B. "Torus R=20 r=2".

**Ruft auf:** nichts, was die Architektur nennt

### TraceValue::render

```
def render(mut TraceCanvas canvas)
```

**Eingabe:**

- `canvas` (mut [TraceCanvas](#tracecanvas)): Die Leinwand, auf die gezeichnet wird

**Ausgabe:** nichts

Zeichnet sich mit den Grundformen der Leinwand, mit der Genauigkeit `canvas.chord` und `canvas.angle`.

**Ruft auf:** nichts, was die Architektur nennt

# Fehler

Modul `Errors`: Bugs, ihre Nutzlast und ihre Meldung.

[Bug](#bug) · [BugId](#bugid) · [BugKind](#bugkind) · [BugPayload](#bugpayload) · [BugReport](#bugreport) · [CheckError](#checkerror) · [Module](#module) · [TopologyKind](#topologykind)

## Bug

*class* `Bug` · Modul `Errors` · Quelle: fehler.md

Die Grenze für Kernel-Bugs: [`Bug::raise`](#bugraise) bricht an der Stelle einer verletzten Invariante ab, [`Bug::guard`](#bugguard) fängt den Abbruch, und nur die Grenze am Feature ruft `guard`. Innerhalb des Kernels fängt niemand einen Bug. Ohne Attribute und ohne Zustand; es gibt keinen globalen Zustand, der nach einem Abbruch inkonsistent zurückbleiben könnte. Liegt im Modul `Errors`, ganz unten, weil jede Schicht abbrechen kann.

**Größe:** 0 B (keine Attribute)

Keine Attribute.

**Methoden:** [guard](#bugguard) · [raise](#bugraise)

### Bug::guard

```
def guard(Fn() -> T call) -> Result<T, BugPayload>
```

**Eingabe:**

- `call` (Fn() -&gt; T): Die geschützte Berechnung, an der Grenze ein ganzes Feature.

**Ausgabe:** Result&lt;T, [BugPayload](#bugpayload)&gt;: Das Ergebnis von call, oder die Nutzlast des Abbruchs.

Führt call aus. Bricht call ab, durch [`Bug::raise`](#bugraise) oder einen Abbruch der Sprache (z. B. Index außerhalb eines Arrays), fängt guard ihn und gibt die Nutzlast zurück; ein Abbruch ohne [`BugPayload`](#bugpayload) wird zu `BugKind.Unspecified` mit dem, was die Sprache liefert (Meldung, Stack). In Rust catch_unwind; Threads einer parallelen Phase geben den Abbruch beim Join weiter.

Vorbedingung: Nur die Grenze am Feature ([`Part::regenerate!`](#partregenerate), [`Part::preview`](#partpreview)) ruft guard. Im Debug-Build kann die Grenze so eingestellt werden, dass sie nicht fängt.

**Ruft auf:** nichts, was die Architektur nennt

### Bug::raise

```
def raise(BugKind kind, Module module, Name objects[], String detail)
```

**Eingabe:**

- `kind` ([BugKind](#bugkind)): Was für ein Bug es ist.
- `module` ([Module](#module)): Das Modul, das abbricht.
- `objects` ([Name](#name)[]): Beteiligte Objekte, soweit sie Namen haben; oft leer.
- `detail` (String): Stelle, Stack und Meldung für die Reproduktionsdatei, nie für die UI.

**Ausgabe:** nichts: Kehrt nicht zurück.

Bricht ab und kehrt nicht zurück; die Nutzlast ist ein [`BugPayload`](#bugpayload) aus den Parametern (in Rust ein panic! mit [`BugPayload`](#bugpayload), in C++ eine Exception). Nur [`Bug::guard`](#bugguard) fängt den Abbruch.

Wird gerufen, wenn eine Invariante verletzt ist oder ein Scheitern auftritt, das die aufrufende Schicht nach ihren eigenen Invarianten ausschließt (`ImpossibleFailure`).

**Ruft auf:** nichts, was die Architektur nennt

## BugId

*value class* `BugId` · Modul `Errors` · Quelle: fehler.md

Die Nummer einer Reproduktionsdatei, vergeben vom [`BugSink`](#bugsink) bei [`BugSink::write!`](#bugsinkwrite), damit UI und Entwickler über denselben Bug sprechen. Liegt im Modul `Errors`.

**Größe:** 8 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `number` | u64 | 8 B | Die Nummer der Reproduktionsdatei. |

## BugKind

*enum* `BugKind` · Modul `Errors` · Quelle: fehler.md · *nur im Text beschrieben*

Die Art eines Kernel-Bugs in `BugPayload.kind` und `BugReport.kind`; jeder Bug kommt als `FeatureError.Internal` an. Nur im Verzeichnis der Fehler als Tabelle beschrieben, die Varianten sind daraus abgeleitet; die Objekte von `LocalInvariant`, `Unnamed` und `DuplicateName` reisen in `BugPayload.objects`, nicht als Daten der Variante. Liegt im Modul `Errors`.

**Größe:** 80 B (größte Variante `ImpossibleFailure` mit [`OperationError`](#operationerror) 72 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `InvalidId` | – | 0 B | `get`, `get_mut!` oder `remove!` auf einen leeren Platz einer Arena; ausgelöst von der Arena. |
| `LocalInvariant` | – | 0 B | Eine Methode des Bodys trifft eine verletzte lokale Invariante an, z. B. eine Edge mit einer dritten Lane; ausgelöst von der Topologie. |
| `Check` | [CheckError](#checkerror) | 48 B | `check_topology` oder `check_geometry` findet am Ende eines Features einen Verstoß. |
| `Unnamed` | – | 0 B | Ein Face, eine Edge oder ein Vertex ohne Namen am Ende eines Features; ausgelöst von den Features. |
| `DuplicateName` | – | 0 B | Zwei Objekte eines Zustands tragen denselben Namen; ausgelöst von den Features. |
| `ImpossibleFailure` | [OperationError](#operationerror) | 72 B | Eine Operation meldet ein Scheitern, das das aufrufende Feature nach seinen Invarianten ausschließt (im Verzeichnis „über Feature: nein“). |
| `Unspecified` | – | 0 B | Abbruch ohne [`BugPayload`](#bugpayload), z. B. Index außerhalb eines Arrays oder Division durch 0; aus jedem Modul. |

## BugPayload

*class* `BugPayload` · Modul `Errors` · Quelle: fehler.md

Die Nutzlast eines Abbruchs durch [`Bug::raise`](#bugraise), die [`Bug::guard`](#bugguard) zurückgibt: Art, Modul, Objekte und ein Text nur für Entwickler. Hergestellt von [`Bug::raise`](#bugraise) bzw. von [`Bug::guard`](#bugguard) für einen Abbruch der Sprache (`Unspecified`). Liegt im Modul `Errors`.

**Größe:** 136 B (80 + 1 + 7 Polster + 24 + 24 B) + Heap: 8 B pro Objekt und 1 B pro Byte von detail

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `kind` | [BugKind](#bugkind) | 80 B | Was für ein Bug es ist. |
| `module` | [Module](#module) | 1 B | Das Modul, das abgebrochen hat. |
| `objects` | [Name](#name) objects[] | 24 B + 8 B pro Element (Heap); oft leer | Beteiligte Objekte, soweit sie Namen haben. |
| `detail` | String | 24 B + 1 B pro Byte Text (Heap) | Modul, Stelle und Stack, nur für Entwickler in der Reproduktionsdatei. |

## BugReport

*class* `BugReport` · Modul `Errors` · Quelle: fehler.md

Was die Anwendung über einen Kernel-Bug erfährt (`FeatureError.Internal`): Nummer der Reproduktionsdatei, Version, Art, Modul, Feature, laufende Operation und beteiligte Objekte, ohne Text für den Anwender. Hergestellt an der Grenze in [`Part::regenerate!`](#partregenerate) bzw. [`Part::preview`](#partpreview) aus dem [`BugPayload`](#bugpayload) und der [`BugId`](#bugid), die der [`BugSink`](#bugsink) liefert. Liegt im Modul `Errors`.

**Größe:** 160 B (8 + 24 + 80 + 1 + 7 Polster + 8 + 1 + 7 Polster + 24 B) + Heap: Text der Version und 8 B pro Objekt

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `id` | [BugId](#bugid) | 8 B | Nummer, unter der der [`BugSink`](#bugsink) die Reproduktionsdatei abgelegt hat. |
| `version` | String | 24 B + 1 B pro Byte Text (Heap) | Version des Kernels, z. B. der Git-Hash des Builds. |
| `kind` | [BugKind](#bugkind) | 80 B | Was für ein Bug es ist. |
| `module` | [Module](#module) | 1 B | Wo im Kernel der Abbruch war. |
| `feature` | usize | 8 B | Index des Features, in dem der Bug auftrat. |
| `operation` | [OperationKind](#operationkind)? | 1 B | Die Operation, die gerade lief, falls eine lief. |
| `objects` | [Name](#name) objects[] | 24 B + 8 B pro Element (Heap); oft leer | Objekte, die die Stelle des Abbruchs mitgegeben hat. |

## CheckError

*enum* `CheckError` · Modul `Errors` · Quelle: fehler.md · *nur im Text beschrieben*

Ein Verstoß, den [`World::check_topology`](#worldcheck_topology), `check_geometry` oder [`World::deep_check`](#worlddeep_check) findet. `EdgeTooShort`, `FaceTooNarrow` und `Waist` sind Scheitern des Features (über [`CheckFailure`](#checkfailure)), weil die Mindestgröße vom Modell abhängt; alle anderen sind Bugs und kommen als `BugKind.Check` an. Nur im Verzeichnis der Fehler als Tabelle beschrieben, die Varianten sind daraus abgeleitet. Wächst mit den Prüfungen. Im Modul `Errors`, weil [`BugKind`](#bugkind) ihn enthält.

**Größe:** 48 B (größte Variante `Waist` 40 B + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `EdgeTooShort` | [Name](#name) edge, f64 length | 16 B | Eine Edge des Ergebnisses ist kürzer als die Mindestgröße; Scheitern. |
| `FaceTooNarrow` | [Name](#name) face, f64 width | 16 B | Ein Face ist schmaler als die Mindestgröße, gemessen an der größten einbeschriebenen Breite; Scheitern. |
| `Waist` | [Name](#name) face, [Name](#name) edges[], f64 distance | 40 B | Zwei Edges eines Face ohne gemeinsamen Vertex kommen sich näher als die Mindestgröße (Taille); Scheitern. |
| `EdgeLanes` | [Name](#name) edge, usize count | 16 B | Eine Edge hat 0 oder mehr als 2 Lanes; Bug. |
| `SameDirection` | [Name](#name) edge | 8 B | Beide Lanes einer Edge sind `Along` oder beide `Against`; Bug. |
| `VertexWithoutEdges` | [Name](#name) vertex | 8 B | Ein Vertex ohne Edge; Bug. |
| `OpenShell` | [Name](#name) faces[] | 24 B | Eine Shell eines Solids ist offen; faces sind die Faces mit Rand-Edges; Bug. |
| `EulerPoincare` | [Name](#name) body, i64 characteristic, usize doubly_periodic | 24 B | `check_topology`: χ′ ungerade oder größer als 2 + 2 T; `deep_check`: [`Shell::genus`](#shellgenus) ergibt kein G ≥ 0; Bug. |
| `Unreachable` | [TopologyKind](#topologykind) kind, u32 index | 8 B | Ein Objekt in einer Arena ist von keinem Body aus erreichbar (Fehler in einer Löschkaskade); Bug. |
| `Unnamed` | [TopologyKind](#topologykind) kind, u32 index | 8 B | Ein Face, eine Edge oder ein Vertex ohne Namen; Bug. |
| `BlendContact` | [Name](#name) face | 8 B | Ein Face mit `blend = Section` hat nicht genau zwei Kontakt-Edges mit tangentialem Anschluss; Bug. |
| `EdgeOffTolerance` | [Name](#name) edge, f64 deviation, f64 tol | 24 B | `check_geometry`: Surface ∘ PCurve einer Lane weicht beim selben Parameter weiter als tol von der Curve ab; Bug. |
| `VertexOffTolerance` | [Name](#name) vertex, f64 deviation, f64 tol | 24 B | `check_geometry`: Der Point eines Vertex liegt weiter als tol vom Ende einer seiner Curves; Bug. |

## Module

*enum* `Module` · Modul `Errors` · Quelle: fehler.md

Das Modul des Kernels, in dem ein Bug ausgelöst wurde, von oben nach unten wie im Schichtenmodell; für `BugReport.module` und `BugPayload.module`, auch vom Trace benutzt. Liegt im Modul `Errors`.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Features` | – | 0 B | Die Feature-Schicht. |
| `Operations` | – | 0 B | Die Operationen. |
| `Analysis` | – | 0 B | Die Auswertung. |
| `FaceAlgorithms` | – | 0 B | Die Face-Algorithmen. |
| `OrientedGeometry` | – | 0 B | Die orientierte Geometrie. |
| `Topology` | – | 0 B | Die Topologie. |
| `Sketch` | – | 0 B | Der Sketch. |
| `GeometricAlgorithms` | – | 0 B | Die geometrischen Algorithmen. |
| `Geometry` | – | 0 B | Die Geometrie. |
| `Numerics` | – | 0 B | Die Numerik. |
| `Naming` | – | 0 B | Das Naming. |
| `Arena` | – | 0 B | Die Arena. |

## TopologyKind

*enum* `TopologyKind` · Modul `Errors` · Quelle: fehler.md

Die Art eines Topologie-Objekts als Wert ohne Abhängigkeit von der Topologie, damit `CheckError.Unreachable` und `CheckError.Unnamed` ein Objekt ohne Namen über Art und Index nennen können. Liegt im Modul `Errors`.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Body` | – | 0 B | Ein Body. |
| `Shell` | – | 0 B | Eine Shell. |
| `Face` | – | 0 B | Ein Face. |
| `Loop` | – | 0 B | Ein Loop. |
| `Lane` | – | 0 B | Eine Lane. |
| `Edge` | – | 0 B | Eine Edge. |
| `Vertex` | – | 0 B | Ein Vertex. |

# Namen

Modul `naming`: Namen, Glieder, Relation und Abgleich, die nur auf Namen arbeiten.

[Bound](#bound) · [Choice](#choice) · [Correspondence](#correspondence) · [Evidence](#evidence) · [Key](#key) · [Link](#link) · [LinkKind](#linkkind) · [Locator](#locator) · [Name](#name) · [NameBody](#namebody) · [NameCounters](#namecounters) · [NameNode](#namenode) · [Ordering](#ordering) · [RegionSide](#regionside) · [Relation](#relation) · [SplitGroup](#splitgroup) · [Token](#token) · [TokenNames](#tokennames)

## Bound

*value class* `Bound` · Modul `naming` · Quelle: naming.md

Eine begrenzende Entity einer Region mit der Seite, auf der die Region liegt. Element von `Evidence::Bounded` und `Region.bounds`.

**Größe:** 16 B (Name 8 B + RegionSide 1 B, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `entity` | [Name](#name) | 8 B | Name der begrenzenden Entity im Sketch. |
| `side` | [RegionSide](#regionside) | 1 B (gepolstert auf 8 B) | Seite der Entity, auf der die Region liegt, nötig, weil zwei Regions dieselben Entities als Rand haben können. |

## Choice

*enum* `Choice` · Modul `naming` · Quelle: naming.md

Ergebnis von [`SplitGroup::choose`](#splitgroupchoose): welches Mitglied der Gruppe von damals einem Mitglied von heute entspricht.

**Größe:** 32 B (größte Variante Array 24 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Member` | u32 index | 4 B | Das Mitglied mit diesem Index entspricht eindeutig. |
| `Unclear` | u32 candidates[] | 24 B + 4 B pro Kandidat (Heap) | Mehrere Mitglieder kommen in Frage, keines ist mit Sicherheitsabstand besser. |
| `None` | – | 0 B | Bei `Stored`: kein Mitglied mit gleicher Nummer. |

## Correspondence

*enum* `Correspondence` · Modul `naming` · Quelle: naming.md

Antwort von [`SplitGroup::correspond`](#splitgroupcorrespond), ob zwei Mitglieder einander entsprechen; [`Name::as_relation`](#nameas_relation) übersetzt sie in eine [`Relation`](#relation).

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Yes` | – | 0 B | Die Mitglieder entsprechen einander. |
| `No` | – | 0 B | Die Mitglieder sind verschiedene Objekte. |
| `Unclear` | – | 0 B | Nicht verlässlich zuzuordnen. |

## Evidence

*enum* `Evidence` · Modul `naming` · Quelle: naming.md

Belege eines Schlüssels, die ein Mitglied einer Gruppe unterscheiden. Feste Werte `Stored` 1, `Bounded` 2, `Around` 3 für Ordnung und Datei. Invariante: Die Arrays sind sortiert (nach [`Name::cmp`](#namecmp) bzw. nach Entity, dann Seite).

**Größe:** 32 B (größte Variante Array 24 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Stored` | u32 numbers[] | 24 B + 4 B pro Nummer (Heap); typisch 1 bis 2 | Wert 1: gespeicherte Nummer(n), z. B. Stück im Sketch, Instanz eines Patterns, Index in einer Datei. |
| `Bounded` | [Bound](#bound) bounds[] | 24 B + 16 B pro Bound (Heap); Länge unbegrenzt | Wert 2: Region, durch ihre begrenzenden Entities mit Seite unterschieden. |
| `Around` | [Name](#name) names[] | 24 B + 8 B pro Name (Heap); höchstens `NAME_AROUND_LIMIT` = 8, also höchstens 88 B | Wert 3: Umgebung ohne das Gemeinsame der Gruppe, die kleinsten Namen nach [`Name::cmp`](#namecmp). |

## Key

*class* `Key` · Modul `naming` · Quelle: naming.md

Schlüssel eines Glieds: die Belege, die ein Mitglied einer Gruppe unterscheiden, und gegebenenfalls sein Rang nach Lage. Invarianten: `rank` ist `NO_RANK`, wenn `evidence` die Gruppe unterscheidet, sonst ab `FIRST_NUMBER`; Schlüssel sind in einer Gruppe eindeutig. Hergestellt von [`Namer::distinguish`](#namerdistinguish).

**Größe:** 40 B (Evidence 32 B, u32 4 B, bool 1 B, gepolstert)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `evidence` | [Evidence](#evidence) | 32 B + Heap der Elemente | Belege: gespeicherte Nummern, begrenzende Entities oder Umgebung. |
| `rank` | u32 | 4 B | `NO_RANK`, wenn `evidence` unterscheidet, sonst Rang nach Lage ab `FIRST_NUMBER`. |
| `ambiguous` | bool | 1 B | Auch die Lage unterscheidet nicht; Referenzen auf solche Objekte gibt es nicht. |

**Methoden:** [similarity](#keysimilarity) · [trusted?](#keytrusted)

### Key::similarity

```
def similarity(Key other) -> f64
```

**Eingabe:**

- `other` ([Key](#key)): Schlüssel aus der anderen Gruppe.

**Ausgabe:** f64: Jaccard-Ähnlichkeit zwischen 0 und 1.

Berechnet |A ∩ B| / |A ∪ B| der Elemente von `evidence`. Zwei Elemente gelten als gleich, wenn ihre Wurzeln mit `==` gleich sind (bei `Around` die Namen, bei `Bounded` Entity und Seite, bei `Stored` die Nummern als Ganzes). 0, wenn beide leer sind oder die Arten verschieden.

**Ruft auf:** [Name::root](#nameroot), [Name::==](#name_2)

### Key::trusted?

```
def trusted? -> bool
```

**Eingabe:** keine

**Ausgabe:** bool: Wahr, wenn `rank` `NO_RANK` ist.

Sagt, ob gleiche Schlüssel ohne Abgleich dasselbe Stück bedeuten: nur dann, wenn kein Rang nach Lage nötig war, weil ein Rang bei kleinen Änderungen kippen kann.

**Ruft auf:** nichts, was die Architektur nennt

## Link

*class* `Link` · Modul `naming` · Quelle: naming.md

Ein Glied eines Namens: sagt, welches von mehreren gleichnamigen Objekten gemeint ist, mit dem Feature, in dem die Gruppe entstand, der Art und einem Schlüssel. Invariante: `group` ist genau bei `Evidence::Stored` leer; `group` gehört nicht zur Identität und wird weder verglichen noch gehasht. Angelegt von [`Namer::distinguish`](#namerdistinguish) bzw. vom Sketch für Stücke nach Split und Trim.

**Größe:** 64 B (LinkKind 1 B gepolstert auf 8 B, Name 8 B, Key 40 B, Shared 8 B) + Heap der SplitGroup (geteilt von allen Mitgliedern)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `kind` | [LinkKind](#linkkind) | 1 B (gepolstert auf 8 B) | Ob das Objekt ein Stück eines früheren Ganzen oder einer von mehreren Zwillingen ist. |
| `feature` | [Name](#name) | 8 B | Das Feature bzw. der Sketch, in dem die Gruppe entstand, um Glieder verschiedener Teilungen einander zuzuordnen. |
| `key` | [Key](#key) | 40 B | Schlüssel, der das Mitglied von den anderen der Gruppe unterscheidet. |
| `group` | Shared&lt;[SplitGroup](#splitgroup)&gt;? | 8 B + Heap: 16 B + 48 B + 88 B pro Mitglied je geteilter Gruppe | Belege für den Abgleich (Schlüssel und Boxes aller Mitglieder); leer bei `Evidence::Stored`. |

## LinkKind

*enum* `LinkKind` · Modul `naming` · Quelle: naming.md

Art eines Glieds; entscheidet, was ein fehlendes Glied im anderen Namen bedeutet. Feste Werte `Piece` 1, `Twin` 2 für Ordnung und Datei.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Piece` | – | 0 B | Wert 1: Stück eines Objekts, das es vor dem Feature mit dem Namen base gab; ohne Glied ist das ungeteilte Ganze gemeint. |
| `Twin` | – | 0 B | Wert 2: eines von mehreren Objekten, die im Feature mit dem Namen base entstanden; ein Ganzes gab es nie. |

## Locator

*trait* `Locator` · Modul `naming` · Quelle: naming.md

Interface, über das der Abgleich in [`Name::relate`](#namerelate) die Bounding Box eines Objekts im Zustand erfragt, ohne dass das Modul Namen Topologie oder Geometrie kennt. Implementiert von [`State`](#state).

**Implementiert von:** [State](#state)

**Methoden:** [box](#locatorbox)

### Locator::box

```
def box(Name name, Name base) -> Box3?
```

**Eingabe:**

- `name` ([Name](#name)): Genauer Name des Objekts.
- `base` ([Name](#name)): Name, dessen Koordinatensystem der Lage gilt.

**Ausgabe:** [Box3](#box3)?: Bounding Box oder leer, wenn es kein lebendes Objekt mit genau diesem Namen gibt.

Gibt die Bounding Box des lebenden Objekts mit genau dem Namen `name` im Koordinatensystem der Lage von `base` zurück, leer, wenn es keines gibt.

**Ruft auf:** nichts, was die Architektur nennt

## Name

*value class* `Name` · Modul `naming` · Quelle: naming.md

Identität eines Objekts (Body, Face, Edge, Vertex, Feature, Sketch-Objekt, Region), abgeleitet aus seiner Entstehung, nie aus Maßen, IDs oder der Reihenfolge eines Algorithmus. Ein Name ist ein Pointer auf einen unveränderlichen [`NameNode`](#namenode); Knoten bilden einen gerichteten azyklischen Graphen, sodass eingebettete Namen nur einmal gespeichert sind. Invarianten: Mengen in Namen sind nach `cmp` sortiert und ohne Duplikate (hergestellt von den Konstruktoren `created`, `edge`, `vertex`, `merged`); gleiche Namen haben gleiche Hashes. Liegt im Modul `naming`, das nichts kennt und von Topologie, Sketch und Features verwendet wird.

**Größe:** 8 B + Heap: 16 B Zähler + 136 B je geteiltem [`NameNode`](#namenode) (plus Arrays der Variante)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `node` | Shared&lt;[NameNode](#namenode)&gt; | 8 B + Heap: 16 B + 136 B je geteiltem Knoten | Der unveränderliche, geteilte Knoten mit Inhalt, Hash und Caches. |

**Methoden:** [&lt;](#name_1) · [==](#name_2) · [ambiguous?](#nameambiguous) · [as\_relation](#nameas_relation) · [cmp](#namecmp) · [created](#namecreated) · [edge](#nameedge) · [features](#namefeatures) · [hash](#namehash) · [link\_pair](#namelink_pair) · [linked](#namelinked) · [links](#namelinks) · [merged](#namemerged) · [numbered](#namenumbered) · [relate](#namerelate) · [relate\_links](#namerelate_links) · [relate\_stems](#namerelate_stems) · [root](#nameroot) · [roots](#nameroots) · [smallest\_sketch](#namesmallest_sketch) · [stem](#namestem) · [to\_text](#nameto_text) · [vertex](#namevertex)

### Name::&lt;

```
def <(Name other) -> bool
```

**Eingabe:**

- `other` ([Name](#name)): Verglichener Name.

**Ausgabe:** bool: Wahr, wenn `self` vor `other` kommt.

Wahr, wenn `cmp(other)` `Less` ergibt.

**Ruft auf:** [Name::cmp](#namecmp)

### Name::==

```
def ==(Name other) -> bool
```

**Eingabe:**

- `other` ([Name](#name)): Verglichener Name.

**Ausgabe:** bool: Wahr bei gleicher Identität.

Gleich, wenn `cmp(other)` `Equal` ergibt. Derselbe Knoten ist sofort gleich, verschiedene Hashes sind sofort ungleich (O(1)); sonst vergleicht `cmp` die Struktur. SplitGroups gehören nicht zur Identität.

**Ruft auf:** [Name::hash](#namehash), [Name::cmp](#namecmp)

### Name::ambiguous?

```
def ambiguous? -> bool
```

**Eingabe:** keine

**Ausgabe:** bool: Wahr, wenn irgendwo im Namen ein Schlüssel mit `ambiguous` steht.

Durchsucht den Namen einschließlich eingebetteter Namen nach einem Schlüssel mit `ambiguous`. Solche Namen dürfen nicht referenziert werden und gehen in kein `Evidence::Around` ein.

**Ruft auf:** nichts, was die Architektur nennt

### Name::as\_relation

```
def as_relation(Correspondence c) -> Relation
```

**Eingabe:**

- `c` ([Correspondence](#correspondence)): Antwort des Abgleichs.

**Ausgabe:** [Relation](#relation): `Same`, `Disjoint` oder `Unclear`.

Übersetzt `Yes` in `Same`, `No` in `Disjoint` und `Unclear` in `Unclear`.

**Ruft auf:** nichts, was die Architektur nennt

### Name::cmp

```
def cmp(Name other) -> Ordering
```

**Eingabe:**

- `other` ([Name](#name)): Verglichener Name.

**Ausgabe:** [Ordering](#ordering): `Less`, `Equal` oder `Greater`.

Strukturelle Ordnung, lexikographisch mit Abbruch beim ersten Unterschied: derselbe Knoten ist `Equal`; dann der feste Wert der Variante von [`NameBody`](#namebody); dann die Attribute in Deklarationsreihenfolge (Zahlen und Tokens nach Wert, `false` vor `true`, leeres `Name?` zuerst, eingebettete Namen mit `cmp`, Arrays elementweise, kürzeres zuerst); bei `Linked` die Attribute des [`Link`](#link) ohne SplitGroup.

Hängt nur vom Aufbau ab, nicht von Hash, Pointern oder IDs. Merkt sich die schon als gleich erkannten Knotenpaare, damit jedes Paar höchstens einmal verglichen wird; sonst wüchse der Aufwand exponentiell mit der Tiefe der Historie. Kosten: höchstens O(Knoten beider Namen).

**Ruft auf:** [Name::cmp](#namecmp)

### Name::created

```
def created(Name creator, Token role, Name sources[]) -> Name
```

**Eingabe:**

- `creator` ([Name](#name)): Das erzeugende Feature.
- `role` ([Token](#token)): Rolle, z. B. [`Side`](#side).
- `sources` ([Name](#name)[]): Quellen, z. B. die Sketch-Entity.

**Ausgabe:** [Name](#name): Neuer Name der Variante `Created`.

Konstruktor für ein Objekt, das `creator` in der Rolle `role` aus `sources` erzeugt, z. B. Extrude 1 · Side(Sketch 1 / Line 1). `sources` wird als Menge behandelt: nach `cmp` sortiert, ohne Duplikate.

**Ruft auf:** [Name::cmp](#namecmp)

### Name::edge

```
def edge(Name faces[]) -> Name
```

**Eingabe:**

- `faces` ([Name](#name)[]): Namen der Faces an der Edge.

**Ausgabe:** [Name](#name): Neuer Name der Variante [`Edge`](#edge).

Konstruktor für eine Edge zwischen Faces: ein Face am Rand eines Sheets, sonst zwei, zweimal dasselbe, wenn beide Lanes im selben Face liegen. Nach `cmp` sortiert.

**Ruft auf:** [Name::cmp](#namecmp)

### Name::features

```
def features -> Name[]
```

**Eingabe:** keine

**Ausgabe:** [Name](#name)[]: Alle Namen von Features, die im Namen vorkommen.

Sammelt alle `Numbered`-Namen ohne owner, die im Namen vorkommen, z. B. für das Umsortieren in [`Part::move!`](#partmove).

**Ruft auf:** nichts, was die Architektur nennt

### Name::hash

```
def hash -> u64
```

**Eingabe:** keine

**Ausgabe:** u64: Hash des Knotens mit `NAME_HASH_BITS` Bit.

Gibt den beim Anlegen einmal berechneten Hash zurück: über Variante, Zahlen, Tokens und Hashes eingebetteter Namen in der Reihenfolge der Attribute, ohne SplitGroup. Nur für `==` und [`PersistentMap`](#persistentmap); bestimmt kein Ergebnis und ist nicht Teil des Dateiformats.

**Ruft auf:** nichts, was die Architektur nennt

### Name::link\_pair

```
def link_pair(Link a, Link b) -> Relation
```

**Eingabe:**

- `a` ([Link](#link)): Glied aus der Referenz.
- `b` ([Link](#link)): Glied aus dem Zustand mit demselben Feature und derselben Position.

**Ausgabe:** [Relation](#relation): Relation der beiden Glieder.

Ohne SplitGroup (`Stored`) sind gleiche Schlüssel `Same`, sonst `Disjoint`. Mit SplitGroups fragt es die Gruppe der Referenz, ob das Mitglied von `b` in der Gruppe von heute dem Mitglied von `a` entspricht ([`SplitGroup::correspond`](#splitgroupcorrespond)), und übersetzt die Antwort mit `as_relation`.

**Ruft auf:** [SplitGroup::member](#splitgroupmember), [SplitGroup::correspond](#splitgroupcorrespond), [Name::as\_relation](#nameas_relation)

### Name::linked

```
def linked(Name base, Link link) -> Name
```

**Eingabe:**

- `base` ([Name](#name)): Name ohne das neue Glied.
- `link` ([Link](#link)): Das neue Glied.

**Ausgabe:** [Name](#name): `base` mit einem weiteren Glied.

Konstruktor für einen Namen mit einem weiteren äußeren Glied, mit dem [`Namer::distinguish`](#namerdistinguish) gleichnamige Objekte unterscheidet.

**Ruft auf:** nichts, was die Architektur nennt

### Name::links

```
def links -> Link[]
```

**Eingabe:** keine

**Ausgabe:** [Link](#link)[]: Die äußeren Glieder, das älteste zuerst.

Sammelt die Glieder der äußeren `Linked`-Schichten in der Reihenfolge ihrer Entstehung.

**Ruft auf:** nichts, was die Architektur nennt

### Name::merged

```
def merged(Name parts[]) -> Name
```

**Eingabe:**

- `parts` ([Name](#name)[]): Namen aller verschmolzenen Objekte.

**Ausgabe:** [Name](#name): Neuer Name der Variante `Merged`.

Konstruktor für ein verschmolzenes Objekt. Ein Teil, das selbst `Merged` ist, trägt seine Teile bei; nach `cmp` sortiert, ohne Duplikate. Vorbedingung: mindestens zwei Teile. Gebildet von der Topologie beim Verschmelzen.

**Ruft auf:** [Name::cmp](#namecmp)

### Name::numbered

```
def numbered(Name? owner, Token kind, u32 number) -> Name
```

**Eingabe:**

- `owner` ([Name](#name)?): Leer bei einem Feature, sonst der Sketch, zu dem das Objekt gehört.
- `kind` ([Token](#token)): Art, z. B. `Extrude` oder [`Line`](#line).
- `number` (u32): Laufende Nummer pro Art ab `FIRST_NUMBER`.

**Ausgabe:** [Name](#name): Neuer Name der Variante `Numbered`.

Konstruktor für Features (owner leer), z. B. Extrude 3, und für Objekte eines Sketches (owner ist der Sketch), z. B. Sketch 1 / Line 3. Berechnet den Hash des neuen Knotens einmal aus den Hashes der Kinder.

**Ruft auf:** nichts, was die Architektur nennt

### Name::relate

```
def relate(Name other, Locator locator) -> Relation
```

**Eingabe:**

- `other` ([Name](#name)): Name eines Objekts im Zustand.
- `locator` ([Locator](#locator)): Liefert Bounding Boxes für den Abgleich, implementiert vom Zustand.

**Ausgabe:** [Relation](#relation): Wie das Objekt `other` zu dem steht, das `self` bezeichnet.

`self` kommt aus einer Referenz, `other` aus dem Zustand. Derselbe Knoten ist `Same`. Sonst werden die Stämme rekursiv verglichen (`relate_stems`); ist das `Disjoint` oder `Unclear`, ist das das Ergebnis, sonst wird es mit dem Vergleich der Glieder (`relate_links`) kombiniert.

Merkt sich wie `cmp` die schon verglichenen Knotenpaare, damit der Aufwand nicht exponentiell mit der Tiefe der Historie wächst.

**Ruft auf:** [Name::stem](#namestem), [Name::relate\_stems](#namerelate_stems), [Name::links](#namelinks), [Name::relate\_links](#namerelate_links), [Relation::combine](#relationcombine)

### Name::relate\_links

```
def relate_links(Link a[], Name other, Locator locator) -> Relation
```

**Eingabe:**

- `a` ([Link](#link)[]): Glieder von `self`.
- `other` ([Name](#name)): Name aus dem Zustand, dessen Glieder verglichen werden.
- `locator` ([Locator](#locator)): Liefert die Box von `other`, wenn ihm ein Glied fehlt.

**Ausgabe:** [Relation](#relation): Kombinierte Relation aller Glieder.

Vergleicht für jedes Feature, das in den Gliedern von `self` oder `other` vorkommt, die Glieder mit diesem Feature paarweise in ihrer Reihenfolge (`link_pair`). Fehlt `other` ein `Piece`-Glied, ist es das ungeteilte Ganze (`Contains`); fehlt ein `Stored`-Glied, ist es ein anderes Objekt (`Disjoint`); hat `other` ein Glied mehr, ist es ein Stück (`Inside`).

Fehlt `other` ein `Twin`-Glied, holt es die Box von `other` über [`Locator::box`](#locatorbox) und gleicht sie über [`SplitGroup::single`](#splitgroupsingle) und [`SplitGroup::correspond`](#splitgroupcorrespond) mit der Gruppe der Referenz ab; ohne Box ist es `Unclear`. Alle Ergebnisse werden mit [`Relation::combine`](#relationcombine) verknüpft, beginnend mit `Same`.

**Ruft auf:** [Name::links](#namelinks), [Name::link\_pair](#namelink_pair), [Relation::combine](#relationcombine), [Locator::box](#locatorbox), [Name::stem](#namestem), [SplitGroup::member](#splitgroupmember), [SplitGroup::single](#splitgroupsingle), [SplitGroup::correspond](#splitgroupcorrespond), [Name::as\_relation](#nameas_relation)

### Name::relate\_stems

*nur im Text beschrieben*

```
def relate_stems(Name a, Name b, Locator locator) -> Relation
```

**Eingabe:**

- `a` ([Name](#name)): Stamm aus der Referenz.
- `b` ([Name](#name)): Stamm aus dem Zustand.
- `locator` ([Locator](#locator)): Für eingebettete Namen, die wieder mit `relate` verglichen werden.

**Ausgabe:** [Relation](#relation): Relation der beiden Stämme.

Vergleicht die Stämme nach ihrem Aufbau: `Numbered` mit `Numbered` ist `Same` bei gleichem owner, kind und number; `Created` mit `Created` ist `Disjoint` bei verschiedenem creator oder role, sonst der Vergleich der Mengen der Quellen; [`Edge`](#edge) und [`Vertex`](#vertex) vergleichen die Mengen ihrer Teile (bei [`Vertex`](#vertex) mit `Merged` durch seine Teile ersetzt); `Merged` erlaubt Teile ohne Partner (`Inside` bzw. `Contains`); `Merged` gegen anderes ergibt `Inside` bzw. `Contains` kombiniert mit der besten Relation eines Teils; sonst `Disjoint`.

Mengen: Jedes Element sucht im anderen Satz den Partner mit der besten Relation (`Same` vor `Inside`, `Contains`, `Overlaps`, `Unclear`); ein Element ohne Partner, der nicht `Disjoint` ist, macht das Ergebnis `Disjoint`, außer bei `Merged`. Die Mengen sind klein, der Vergleich jedes Elements mit jedem ist billig.

**Ruft auf:** [Name::relate](#namerelate), [Relation::combine](#relationcombine)

### Name::root

```
def root -> Name
```

**Eingabe:** keine

**Ausgabe:** [Name](#name): Die Wurzel des Namens.

Gibt den Namen ohne alle Glieder zurück, auch ohne die Glieder eingebetteter Namen. Alle Stücke eines Face haben dieselbe Wurzel. Gecacht im Knoten (`NameNode.root`).

**Ruft auf:** [Cache::get\_or\_build](#cacheget_or_build)

### Name::roots

```
def roots -> Name[]
```

**Eingabe:** keine

**Ausgabe:** [Name](#name)[]: Die Wurzel und ihre Varianten.

Gibt die Wurzel und ihre Varianten für den Index zurück: bei `Merged` die Wurzeln der Teile, bei [`Vertex`](#vertex) mit `Merged` darin die Menge mit jedem `Merged` durch seine Teile ersetzt, bei [`Edge`](#edge) und `Created` mit `Merged` darin jedes `Merged` einzeln durch eines seiner Teile ersetzt, in allen Kombinationen.

Höchstens `NAME_ROOT_LIMIT`; ergeben sich mehr, bleibt es bei der Wurzel selbst. Gecacht im Knoten (`NameNode.roots`).

**Ruft auf:** [Name::root](#nameroot), [Cache::get\_or\_build](#cacheget_or_build)

### Name::smallest\_sketch

```
def smallest_sketch -> Name?
```

**Eingabe:** keine

**Ausgabe:** [Name](#name)?: Der kleinste Sketch im Namen oder leer, wenn keiner vorkommt.

Gibt unter allen Sketches, die im Namen vorkommen, den kleinsten nach `cmp` zurück, also den mit der kleinsten Nummer. Bestimmt das Koordinatensystem der Lage; bleibt gleich, wenn Teile neue Glieder bekommen.

**Ruft auf:** [Name::cmp](#namecmp)

### Name::stem

```
def stem -> Name
```

**Eingabe:** keine

**Ausgabe:** [Name](#name): Der Name ohne seine äußeren Glieder.

Entfernt alle äußeren `Linked`-Schichten und gibt den Stamm zurück, der sagt, wer das Objekt in welcher Rolle woraus erzeugt hat.

**Ruft auf:** nichts, was die Architektur nennt

### Name::to\_text

```
def to_text(TokenNames names) -> String
```

**Eingabe:**

- `names` ([TokenNames](#tokennames)): Texte der Tokens, ggf. übersetzt.

**Ausgabe:** String: Lesbare Form des Namens.

Bildet die lesbare Form, z. B. Edge(Extrude 1 · Side(Sketch 1 / Circle 1), Extrude 1 · End(…)) ‹Extrude 2: Piece, Rank 1›: `Numbered` als Art und Nummer, mit owner davor; `Created` als Erzeuger · Rolle(Quellen); ein Glied als ‹Feature: Art, Evidence, Rank r›, wobei leeres `Around` und `NO_RANK` weggelassen werden und `ambiguous` als Ambiguous angehängt wird. Nur für die Anzeige, nicht Teil der Identität.

**Ruft auf:** [TokenNames::text](#tokennamestext)

### Name::vertex

```
def vertex(Name around[]) -> Name
```

**Eingabe:**

- `around` ([Name](#name)[]): Faces und, am Rand eines Sheets, Rand-Edges um den Vertex.

**Ausgabe:** [Name](#name): Neuer Name der Variante [`Vertex`](#vertex).

Konstruktor für einen Vertex aus den Namen um ihn herum, nach `cmp` sortiert, ohne Duplikate. Getrennt von `edge`, damit ein Vertex mit zwei Faces nicht wie die Edge zwischen ihnen heißt.

**Ruft auf:** [Name::cmp](#namecmp)

## NameBody

*enum* `NameBody` · Modul `naming` · Quelle: naming.md

Inhalt eines Namensknotens. Jede Variante hat einen festen Wert (`Numbered` 1 bis `Linked` 6), der in die Ordnung und in die Datei eingeht und nie geändert wird. Mengen in den Varianten sind nach [`Name::cmp`](#namecmp) sortiert.

**Größe:** 80 B (größte Variante `Linked` 72 B + Tag 8 B)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Numbered` | [Name](#name)? owner, [Token](#token) kind, u32 number | 16 B | Wert 1: Feature oder Objekt eines Sketches mit Art und laufender Nummer. |
| `Created` | [Name](#name) creator, [Token](#token) role, [Name](#name) sources[] | 40 B + 8 B pro Quelle (Heap); typisch 1 Quelle | Wert 2: Objekt, das ein Feature in einer Rolle aus Quellen erzeugt. |
| `Edge` | [Name](#name) faces[] | 24 B + 8 B pro Face (Heap); 1 oder 2 Faces | Wert 3: Edge, benannt nach ihren Faces. |
| `Vertex` | [Name](#name) around[] | 24 B + 8 B pro Name (Heap); typisch 3 | Wert 4: Vertex, benannt nach den Faces und Rand-Edges um ihn. |
| `Merged` | [Name](#name) parts[] | 24 B + 8 B pro Teil (Heap); mindestens 2, typisch 2 bis 3 | Wert 5: verschmolzenes Objekt aus mehreren Teilen. |
| `Linked` | [Name](#name) base, [Link](#link) link | 72 B | Wert 6: `base` mit einem weiteren Glied, das gleichnamige Objekte unterscheidet. |

## NameCounters

*class* `NameCounters` · Quelle: naming.md

**Schicht:** Der Sketch benutzt [`NameCounters`](#namecounters) (`Sketch.counters`) und kennt die Features nicht, und die Klasse arbeitet nur auf [`Token`](#token) und Zahlen, gehört also zum Modul Namen statt zum Bauteil.

Zähler für die nächste freie Nummer pro Art ([`Token`](#token)), damit Nummern von Features, Entities, Punkten, Constraints und Stücken nie wiederverwendet werden. Invariante: Jeder Zähler ist mindestens `FIRST_NUMBER` und wächst nur; hergestellt von `next!`. Verwendet vom Bauteil für die Namen der Features und vom Sketch für die Namen seiner Objekte.

**Größe:** 24 B + 4 B pro Element (Heap); ein Element je Wert von [`Token`](#token), also 53 (Werte 0 bis 52), höchstens 236 B

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `next` | u32[] | 24 B + 4 B pro Element (Heap); 53 Elemente (Token-Werte 0 bis 52) | Index ist der Wert des Tokens, Inhalt die nächste freie Nummer, anfangs `FIRST_NUMBER`. |

**Methoden:** [next!](#namecountersnext)

### NameCounters::next!

```
def next!(Token kind) -> u32
```

**Eingabe:**

- `kind` ([Token](#token)): Art, für die eine Nummer gezogen wird.

**Ausgabe:** u32: Die nächste freie Nummer der Art.

Gibt die nächste Nummer für die Art zurück und zählt den Zähler hoch; braucht dafür exklusiven Zugriff auf `self`. O(1).

**Ruft auf:** nichts, was die Architektur nennt

## NameNode

*class* `NameNode` · Modul `naming` · Quelle: naming.md

Der unveränderliche, geteilte Knoten hinter einem [`Name`](#name): Inhalt, Hash und die gecachten Wurzeln. Invariante: `hash` ist der Hash von `body` nach der Regel im Abschnitt Hash und wird beim Anlegen einmal aus den Hashes der Kinder berechnet; die Caches ändern kein Ergebnis. Angelegt von den Konstruktoren von [`Name`](#name).

**Größe:** 136 B (Hash 8 B, `Cache<Name>` angenommen 16 B, `Cache<Name[]>` angenommen 32 B, [`NameBody`](#namebody) 80 B) + 16 B Zähler von `Shared` + Arrays der Variante auf dem Heap

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `hash` | u64 | 8 B | Hash des Inhalts, beschleunigt `==` und die [`PersistentMap`](#persistentmap), bestimmt aber kein Ergebnis. |
| `root` | [Cache](#cache_1)&lt;[Name](#name)&gt; | angenommen 16 B (Zustand 4 B + Name 8 B, gepolstert) | Gecachte Wurzel für [`Name::root`](#nameroot). |
| `roots` | [Cache](#cache_1)&lt;[Name](#name)[]&gt; | angenommen 32 B (Zustand 4 B + Array 24 B, gepolstert) + 8 B pro Wurzel (Heap); höchstens `NAME_ROOT_LIMIT` = 16, also höchstens 128 B Heap | Gecachte Wurzeln für [`Name::roots`](#nameroots) und den Index. |
| `body` | [NameBody](#namebody) | 80 B | Der Inhalt des Knotens, eine der Varianten von [`NameBody`](#namebody). |

## Ordering

*enum* `Ordering` · Modul `naming` · Quelle: naming.md

Ergebnis eines Vergleichs in der strukturellen Ordnung von [`Name::cmp`](#namecmp).

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Less` | – | 0 B | `self` kommt vor `other`. |
| `Equal` | – | 0 B | Beide Namen sind gleich. |
| `Greater` | – | 0 B | `self` kommt nach `other`. |

## RegionSide

*enum* `RegionSide` · Modul `naming` · Quelle: naming.md

Seite einer Entity, in ihrer Richtung gesehen, bei Kreisen gegen den Uhrzeigersinn (das Innere liegt links). Feste Werte `Left` 1, `Right` 2 für Ordnung und Datei.

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Left` | – | 0 B | Wert 1: Die Region liegt links der Entity. |
| `Right` | – | 0 B | Wert 2: Die Region liegt rechts der Entity. |

## Relation

*enum* `Relation` · Modul `naming` · Quelle: naming.md

Wie ein Objekt im Zustand zum referenzierten Objekt steht; Ergebnis von [`Name::relate`](#namerelate). Bestimmt, ob es getroffen wird (`Same`, `Inside`, `Contains`, `Overlaps`), das Feature fehlschlägt (`Unclear`) oder es nicht gemeint ist (`Disjoint`).

**Größe:** 1 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Same` | – | 0 B | Dasselbe Objekt. |
| `Inside` | – | 0 B | Das Objekt ist ein Stück des referenzierten und wird mit allen anderen Stücken getroffen. |
| `Contains` | – | 0 B | Das Objekt enthält das referenzierte, weil die Teilung wegfiel oder es verschmolzen wurde. |
| `Overlaps` | – | 0 B | An einer Stelle des Namens Stück, an einer anderen Ganzes. |
| `Unclear` | – | 0 B | Nicht verlässlich zuzuordnen; das Feature schlägt fehl. |
| `Disjoint` | – | 0 B | Ein anderes Objekt. |

**Methoden:** [combine](#relationcombine)

### Relation::combine

```
def combine(Relation other) -> Relation
```

**Eingabe:**

- `other` ([Relation](#relation)): Zweite Relation.

**Ausgabe:** [Relation](#relation): Die kombinierte Relation.

Verknüpft zwei Teilergebnisse: `Disjoint`, wenn eines `Disjoint` ist, sonst `Unclear`, wenn eines `Unclear` ist. `Same` mit x ergibt x, `Inside` mit `Inside` ergibt `Inside`, `Contains` mit `Contains` ergibt `Contains`, `Inside` mit `Contains` und alles mit `Overlaps` ergibt `Overlaps`.

**Ruft auf:** nichts, was die Architektur nennt

## SplitGroup

*class* `SplitGroup` · Modul `naming` · Quelle: naming.md

Die Belege einer Gruppe gleichnamiger Objekte für den Abgleich: die Schlüssel aller Mitglieder und ihre Bounding Boxes im Koordinatensystem der Lage. Geteilt (`Shared`) von den Gliedern aller Mitglieder, gehört nicht zur Identität. Invarianten: `keys` und `boxes` sind gleich lang, Schlüssel sind eindeutig; hergestellt von [`Namer::distinguish`](#namerdistinguish). Der Abgleich nutzt nur diese Daten und kennt weder Topologie noch Geometrie.

**Größe:** 48 B + 40 B pro Schlüssel und 48 B pro Box (Heap), also 88 B pro Mitglied; Gruppen sind klein, typisch 2 Mitglieder

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `keys` | [Key](#key)[] | 24 B + 40 B pro Element (Heap); typisch 2 | Schlüssel aller Mitglieder der Gruppe. |
| `boxes` | [Box3](#box3)[] | 24 B + 48 B pro Element (Heap); so lang wie `keys` | Bounding Box je Mitglied im Koordinatensystem der Lage, für den Abgleich nach Lage. |

**Methoden:** [choose](#splitgroupchoose) · [correspond](#splitgroupcorrespond) · [distance](#splitgroupdistance) · [member](#splitgroupmember) · [single](#splitgroupsingle)

### SplitGroup::choose

```
def choose(SplitGroup now, u32 j) -> Choice
```

**Eingabe:**

- `now` ([SplitGroup](#splitgroup)): Gruppe aus dem Zustand.
- `j` (u32): Index des Mitglieds in `now`.

**Ausgabe:** [Choice](#choice): Das entsprechende Mitglied von `self`, die unklaren Kandidaten oder `None`.

`self` ist die Gruppe aus der Referenz. Bei `Stored` entspricht das Mitglied mit gleichem Schlüssel, sonst `None`. Sonst zuerst die Umgebung: Ähnlichkeit jedes Schlüssels mit dem von `j` ([`Key::similarity`](#keysimilarity)); liegt genau ein Mitglied mit Ähnlichkeit über 0 mehr als `NAME_MATCH_MARGIN` vor allen anderen, ist es das.

Sonst die Lage unter den gleichauf liegenden (bei Ähnlichkeit 0 unter allen): normierter Abstand der Boxes (`distance`). Das nächste Mitglied gilt, wenn sein Abstand höchstens `NAME_ANCHOR_MAX` und höchstens `NAME_ANCHOR_RATIO` mal der zweitkleinste ist; sonst `Unclear` mit den gleichauf liegenden. Mehrere heutige Mitglieder dürfen demselben von damals entsprechen.

**Ruft auf:** [Key::similarity](#keysimilarity), [SplitGroup::distance](#splitgroupdistance)

### SplitGroup::correspond

```
def correspond(u32 i, SplitGroup now, u32 j) -> Correspondence
```

**Eingabe:**

- `i` (u32): Index des Mitglieds in `self`.
- `now` ([SplitGroup](#splitgroup)): Gruppe aus dem Zustand.
- `j` (u32): Index des Mitglieds in `now`.

**Ausgabe:** [Correspondence](#correspondence): Ob das Mitglied `j` von `now` dem Mitglied `i` von `self` entspricht.

`Yes`, wenn die Schlüssel gleich und vertrauenswürdig sind ([`Key::trusted?`](#keytrusted)). Sonst nach `choose(now, j)`: `Member(i)` ist `Yes`, ein anderes Mitglied `No`, `Unclear` mit `i` unter den Kandidaten `Unclear`, sonst `No`.

**Ruft auf:** [Key::trusted?](#keytrusted), [SplitGroup::choose](#splitgroupchoose)

### SplitGroup::distance

```
def distance(u32 i, SplitGroup now, u32 j) -> f64
```

**Eingabe:**

- `i` (u32): Index des Mitglieds in `self`.
- `now` ([SplitGroup](#splitgroup)): Gruppe aus dem Zustand.
- `j` (u32): Index des Mitglieds in `now`.

**Ausgabe:** f64: Normierter Abstand der beiden Boxes.

Größter Unterschied der sechs Zahlen der Boxes, normiert: Jede Gruppe wird auf die Bounding Box ihrer Mitglieder bezogen (Ursprung in deren min, geteilt durch deren Diagonale). Hat `now` nur ein Mitglied, werden beide auf die Box von `self` bezogen. So wird eine Gruppe, die als Ganzes wandert oder wächst, gleich zugeordnet.

**Ruft auf:** nichts, was die Architektur nennt

### SplitGroup::member

```
def member(Key key) -> u32
```

**Eingabe:**

- `key` ([Key](#key)): Schlüssel eines Mitglieds.

**Ausgabe:** u32: Index des Mitglieds mit diesem Schlüssel.

Sucht das Mitglied mit dem Schlüssel. Vorbedingung: Der Schlüssel gehört zur Gruppe; Schlüssel sind in einer Gruppe eindeutig.

**Ruft auf:** nichts, was die Architektur nennt

### SplitGroup::single

```
def single(Box3 box) -> SplitGroup
```

**Eingabe:**

- `box` ([Box3](#box3)): Bounding Box des Objekts im Koordinatensystem der Lage.

**Ausgabe:** [SplitGroup](#splitgroup): Gruppe mit einem Mitglied ohne Schlüssel.

Konstruktor einer Gruppe aus einem Mitglied mit leerem `Around`, für ein Objekt, dem an einer Stelle ein `Twin`-Glied fehlt; damit kann [`Name::relate_links`](#namerelate_links) es über die Lage mit der Gruppe der Referenz abgleichen.

**Ruft auf:** nichts, was die Architektur nennt

## Token

*enum* `Token` · Modul `naming` · Quelle: naming.md · *nur im Text beschrieben*

Benennt die Arten von Features, Entities und Ableitungen im Sketch und die Rollen in Namen; gespeichert als u16. Invarianten: Jeder Wert ist Teil des Dateiformats, wird nie geändert und nie wiederverwendet, neue Tokens kommen hinten dazu; kein Token hat den Wert `TOKEN_INVALID` (0). Ein Test prüft, dass kein Wert verändert oder doppelt vergeben wurde. Die lesbare Form liefert [`TokenNames`](#tokennames).

**Größe:** 2 B (als u16 gespeichert)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Sketch` | – | 0 B | Wert 1: Art von Feature: Sketch. |
| `Extrude` | – | 0 B | Wert 2: Art von Feature: Extrude. |
| `Cut` | – | 0 B | Wert 3: Art von Feature, reserviert und nicht vergeben: Material entfernt ein Extrude mit `Remove`. |
| `Revolve` | – | 0 B | Wert 4: Art von Feature: Revolve. |
| `Sweep` | – | 0 B | Wert 5: Art von Feature: Sweep. |
| `Loft` | – | 0 B | Wert 6: Art von Feature: Loft. |
| `Fillet` | – | 0 B | Wert 7: Art von Feature: Fillet. |
| `Chamfer` | – | 0 B | Wert 8: Art von Feature: Chamfer. |
| `Hollow` | – | 0 B | Wert 9: Art von Feature: Hollow. |
| `Thicken` | – | 0 B | Wert 10: Art von Feature: Thicken. |
| `Fill` | – | 0 B | Wert 11: Art von Feature: Fill. |
| `Pattern` | – | 0 B | Wert 12: Art von Feature: Pattern. |
| `Mirror` | – | 0 B | Wert 13: Art von Feature: Mirror. |
| `Boolean` | – | 0 B | Wert 14: Art von Feature: Boolean. |
| `SplitBody` | – | 0 B | Wert 15: Art von Feature: Split Body. |
| `SplitFace` | – | 0 B | Wert 16: Art von Feature: Split Face. |
| `Draft` | – | 0 B | Wert 17: Art von Feature: Draft. |
| `OffsetFace` | – | 0 B | Wert 18: Art von Feature: Offset Face. |
| `MoveFace` | – | 0 B | Wert 19: Art von Feature: Move Face. |
| `DeleteFace` | – | 0 B | Wert 20: Art von Feature: Delete Face. |
| `Knit` | – | 0 B | Wert 21: Art von Feature: Knit. |
| `MergeFaces` | – | 0 B | Wert 22: Art von Feature: Merge Faces. |
| `Import` | – | 0 B | Wert 23: Art von Feature: Import. |
| `Point` | – | 0 B | Wert 24: Art von Entity im Sketch: Point. |
| `Line` | – | 0 B | Wert 25: Art von Entity im Sketch: Line. |
| `Circle` | – | 0 B | Wert 26: Art von Entity im Sketch: Circle. |
| `Arc` | – | 0 B | Wert 27: Art von Entity im Sketch: Arc. |
| `Ellipse` | – | 0 B | Wert 28: Art von Entity im Sketch: Ellipse. |
| `EllipticalArc` | – | 0 B | Wert 29: Art von Entity im Sketch: Elliptical Arc. |
| `InterpolatingSpline` | – | 0 B | Wert 30: Art von Entity im Sketch: interpolierender Spline. |
| `ControlPointSpline` | – | 0 B | Wert 31: Art von Entity im Sketch: Spline aus Kontrollpunkten. |
| `Convert` | – | 0 B | Wert 32: Ableitung im Sketch: Convert Entities aus dem Modell. |
| `Offset` | – | 0 B | Wert 33: Ableitung im Sketch: Offset von Edges. |
| `Projected` | – | 0 B | Wert 34: Rolle: Entity einer Ableitung im Sketch. |
| `Corner` | – | 0 B | Wert 35: Rolle: Ecke eines Offsets im Sketch bzw. Eckfläche einer Verrundung. |
| `Region` | – | 0 B | Wert 36: Rolle: Region eines Sketches. |
| `Side` | – | 0 B | Wert 37: Rolle: Seitenfläche, z. B. eines Extrude. |
| `Start` | – | 0 B | Wert 38: Rolle: Deckel am Anfang, z. B. eines Extrude. |
| `End` | – | 0 B | Wert 39: Rolle: Deckel am Ende, z. B. eines Extrude. |
| `StartEdge` | – | 0 B | Wert 40: Rolle: Rand-Edge eines Sheets am Anfang. |
| `EndEdge` | – | 0 B | Wert 41: Rolle: Rand-Edge eines Sheets am Ende. |
| `SideEdge` | – | 0 B | Wert 42: Rolle: Rand-Edge eines Sheets an der Seite. |
| `Blend` | – | 0 B | Wert 43: Rolle: Verrundungsfläche eines Fillet oder Chamfer. |
| `Inner` | – | 0 B | Wert 44: Rolle: innere Fläche eines Hollow. |
| `Front` | – | 0 B | Wert 45: Rolle: Vorderseite, z. B. bei Thicken oder Split Body. |
| `Back` | – | 0 B | Wert 46: Rolle: Rückseite, z. B. bei Thicken oder Split Body. |
| `Patch` | – | 0 B | Wert 47: Rolle: Fläche eines Fill oder einer Boundary Surface. |
| `Copy` | – | 0 B | Wert 48: Rolle: Kopie bei Pattern oder Mirror. |
| `Face` | – | 0 B | Wert 49: Rolle: importiertes Face. |
| `Body` | – | 0 B | Wert 50: Rolle: Body. |
| `SketchPoint` | – | 0 B | Wert 51: Punkt im Sketch (die Koordinaten, nicht die Entity `Point`). |
| `Constraint` | – | 0 B | Wert 52: Constraint im Sketch. |

## TokenNames

*class* `TokenNames` · Modul `naming` · Quelle: naming.md · *nur im Text beschrieben*

Texte der Tokens für die lesbare Form eines Namens ([`Name::to_text`](#nameto_text)). Darf übersetzt werden, weil der Text nicht zum Namen gehört. Nur in der Doku erwähnt; Attribut und Methode sind aus dem Text abgeleitet.

**Größe:** 24 B + 24 B pro Token und die Bytes der Texte (Heap); 53 Einträge (Werte 0 bis 52)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `texts` | String[] | 24 B + 24 B pro Element + Bytes der Texte (Heap); 53 Elemente | Index ist der Wert des Tokens, Inhalt sein anzuzeigender Text. |

**Methoden:** [text](#tokennamestext)

### TokenNames::text

*nur im Text beschrieben*

```
def text(Token token) -> &String
```

**Eingabe:**

- `token` ([Token](#token)): Token, dessen Text gebraucht wird.

**Ausgabe:** &String: Der Text des Tokens, z. B. Extrude.

Gibt den anzuzeigenden, gegebenenfalls übersetzten Text des Tokens zurück.

**Ruft auf:** nichts, was die Architektur nennt

# Cache

Einmal gebaute, danach unveränderliche Werte.

[Cache](#cache_1) · [ChainCache](#chaincache)

## Cache

*class* `Cache<T>` · Quelle: cache.md

Hält einen abgeleiteten Wert, der beim ersten Zugriff gebaut und danach behalten wird, z. B. den Fit einer [`IntersectionCurve`](#intersectioncurve). Er ist auch an unveränderlichen, geteilten Objekten erlaubt, wenn er zwei Bedingungen erfüllt, die der Aufrufer mit seiner Funktion zum Bauen herstellt: Er ändert kein Ergebnis, nur die Geschwindigkeit, und er ist deterministisch, liefert also bitgenau dasselbe, egal wann und von welchem Thread er gebaut wird. Thread-sicher: Gebaut wird höchstens einmal, danach wird nur gelesen (z. B. `OnceLock` in Rust). Das Modul ist offen; es muss in der Numerik oder darunter liegen, weil schon die Geometrie ihn braucht.

**Größe:** Größe(T) + Zustand des einmaligen Bauens, auf die Ausrichtung von T gepolstert (z. B. `OnceLock` in Rust: Größe(T) + 8 B bei einem T mit Ausrichtung 8); der Wert liegt im Cache selbst

Keine Attribute.

**Methoden:** [get\_or\_build](#cacheget_or_build)

### Cache::get\_or\_build

```
def get_or_build(Fn() -> T build) -> &T
```

**Eingabe:**

- `build` (Fn() -&gt; T): Baut den Wert; muss deterministisch sein

**Ausgabe:** &T: Reference auf den Wert, gültig, solange der Cache lebt

Gibt den Wert zurück und baut ihn beim ersten Aufruf mit `build`. Rufen mehrere Threads gleichzeitig zum ersten Mal, baut nur einer, die anderen warten und lesen dasselbe Ergebnis.

Vorbedingung: `build` liefert bei jedem Aufruf bitgenau denselben Wert und ändert kein Ergebnis des Objekts, nur die Geschwindigkeit. Kosten nach dem ersten Aufruf: ein atomares Lesen.

**Ruft auf:** nichts, was die Architektur nennt

## ChainCache

*class* `ChainCache<T>` · Quelle: cache.md

Cache für einen abgeleiteten Wert ohne Ende, der als Kette von Gliedern gebaut wird, z. B. die Führung einer [`IntersectionCurve`](#intersectioncurve), deren Ast so weit verfolgt wird, wie jemand die Kurve auswertet. Das erste Glied wird aus dem Objekt gebaut, jedes weitere nur aus seinem Vorgänger; damit hängt jedes Glied nur von der Definition ab, nicht davon, wer wann wie weit gefragt hat, und die Bedingungen des [`Cache`](#cache_1) gelten für jedes Glied. Invariante, hergestellt von `get`: Jedes Glied wird höchstens einmal gebaut, Glieder werden nur angehängt, nie geändert; thread-sicher. Verworfen wurde ein [`Cache`](#cache_1), der beim Wachsen neu gebaut wird, weil ein Fit über die längere Führung auch im alten Bereich andere Bits hätte. Das Modul ist offen wie beim [`Cache`](#cache_1).

**Größe:** Nicht festgelegt; etwa ein nur wachsendes Array der Glieder: 24 B inline + Größe(T) pro gebautem Glied (Heap) plus Zustand der Synchronisation; Länge unbegrenzt (so weit ausgewertet wird)

Keine Attribute.

**Methoden:** [get](#chaincacheget)

### ChainCache::get

```
def get(usize k, Fn(&T?) -> T? build) -> &T?
```

**Eingabe:**

- `k` (usize): Nummer des gesuchten Glieds, ab 0
- `build` (Fn(&T?) -&gt; T?): Baut aus dem Vorgänger (leer beim ersten Glied) das nächste Glied, oder nichts, wenn die Kette dort endet

**Ausgabe:** &T?: Reference auf Glied k, leer, wenn die Kette vor k endet

Liefert Glied `k` und baut dabei alle fehlenden Glieder davor der Reihe nach mit `build`, jedes aus seinem Vorgänger. Liefert `build` nichts, endet die Kette dort, und alle späteren Glieder sind leer.

Vorbedingung: `build` ist deterministisch und hängt nur von seinem Argument ab. Kosten: O(k − Anzahl gebauter Glieder) Aufrufe von `build` beim ersten Zugriff, danach ein Lesen.

**Ruft auf:** nichts, was die Architektur nennt

# Arena

Persistente Container mit Klonen in O(1).

[Arena](#arena_1) · [ArenaBranch](#arenabranch) · [ArenaChange](#arenachange) · [ArenaLeaf](#arenaleaf) · [ArenaRoot](#arenaroot) · [Id](#id) · [PersistentMap](#persistentmap)

## Arena

*class* `Arena<I: Id, T>` · Modul `Arena` · Quelle: arena.md

Speichert alle Objekte einer Art (z. B. alle Faces einer World) und vergibt für jedes eine ID; nach außen ein Array mit IDs als Index, in dem Plätze leer sein können. Intern ein persistenter Vektor: ein Baum aus kleinen Blättern (`ARENA_LEAF_WIDTH` Objekte am Stück) und breiten inneren Knoten (`ARENA_BRANCH_WIDTH` Kinder), deren Knoten über `Shared` geteilt werden, sodass eine neue Version in O(1) entsteht und Änderungen nur Blatt und Pfad kopieren (Path Copying). Invarianten, hergestellt von den eigenen Methoden: Alle Blätter liegen auf derselben Tiefe; ein geteilter Knoten wird nie verändert, nur kopiert; eine ID wird in ihrer Familie (allen Versionen, die durch Klonen aus derselben Arena entstehen) nie zweimal vergeben, weil alle Versionen einen atomaren Zähler teilen und IDs in Blöcken von einem Blatt holen; `live` ist die Anzahl belegter Plätze. Verworfene Versionen werden ohne Garbage Collector über die Referenzzähler freigegeben. Methoden mit `!` und `compact` verlangen, dass `T` geklont werden kann, `diff`, dass `T` mit `==` vergleichbar ist. In Sprachen ohne Generics gibt es eine Klasse pro ID-Typ (z. B. `VertexArena`). Liegt im Modul der Arena.

**Größe:** 40 B inline; Heap: Knoten des Baums, geteilt mit anderen Versionen (Blatt 16 B + 8 × Größe(T?), innerer Knoten 16 B + 264 B), und der Zähler der Familie (16 B + 8 B, geteilt von allen Versionen); bei der realistischen World mit 20.000 Faces alle Arenas zusammen 21,7 MB Basis und 292 KB pro Feature (gemessen)

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `root` | [ArenaRoot](#arenaroot)&lt;T&gt;? | 16 B; Heap: der Baum (siehe [`ArenaLeaf`](#arenaleaf), [`ArenaBranch`](#arenabranch)), geteilt mit anderen Versionen | Wurzel des Baums, leer bei einer Arena ohne belegte Plätze. |
| `shift` | u32 | 4 B | Anzahl Bits des Index unterhalb der Wurzel; 0 heißt, die Wurzel ist ein Blatt. |
| `live` | u32 | 4 B | Anzahl belegter Plätze dieser Version. |
| `next_id` | Shared&lt;Atomic&lt;u64&gt;&gt; | 8 B + Heap: 16 B + 8 B je Familie, geteilt von allen Versionen | Erste ID des nächsten freien Blocks, geteilt von allen Versionen der Familie und als einziges veränderlich, deshalb atomar. |
| `block_next` | u32 | 4 B | Nächste ID im Block dieser Version. |
| `block_left` | u32 | 4 B | Wie viele IDs im Block dieser Version noch frei sind, 0 nach einem Klon. |

**Methoden:** [clone](#arenaclone) · [compact](#arenacompact) · [diff](#arenadiff) · [get](#arenaget) · [get\_mut!](#arenaget_mut) · [id\_count](#arenaid_count) · [insert!](#arenainsert) · [iter](#arenaiter) · [live](#arenalive) · [new](#arenanew) · [remove!](#arenaremove) · [same\_family?](#arenasame_family) · [same\_version?](#arenasame_version) · [try\_get](#arenatry_get)

### Arena::clone

```
def clone -> Arena<I, T>
```

**Eingabe:** keine

**Ausgabe:** [Arena](#arena_1)&lt;I, T&gt;: Neue Version derselben Familie, die den Baum teilt

Erzeugt eine neue Version: kopiert nur den Verweis auf die Wurzel und den auf den Zähler der Familie und zählt beide hoch. Der Block wird nicht übernommen, der Klon beginnt mit einem leeren (`block_left` = 0), damit Original und Klon nie dieselbe ID vergeben.

Kosten: O(1) unabhängig von der Größe, gemessen 20 ns gegenüber 220 µs für die Kopie eines Arrays mit 100.000 Objekten.

**Ruft auf:** nichts, was die Architektur nennt

### Arena::compact

```
def move compact -> (Arena<I, T>, I?[])
```

**Eingabe:** keine

**Ausgabe:** ([Arena](#arena_1)&lt;I, T&gt;, I?[]): Die verdichtete Arena und die Zuordnung alte ID → neue ID (leer für IDs ohne Objekt)

Verbraucht `self` und baut eine neue Arena ohne leere Plätze, die eine neue Familie gründet: Die Objekte werden in aufsteigender Reihenfolge der alten ID angehängt und bekommen lückenlose IDs ab 0. Objekte in Knoten, die keine andere Version teilt, werden verschoben, geteilte geklont. Die Zuordnung hat einen Eintrag für jede alte ID bis zur letzten belegten.

Das Ergebnis teilt keinen Knoten mehr mit anderen Versionen, und IDs der alten Familie gelten in der neuen nicht. Deshalb nur sinnvoll, wenn keine alten Versionen mehr gebraucht werden, z. B. beim Speichern oder Exportieren.

Kosten: O(Plätze); eine vollständige neue Arena und das Array der Zuordnung. Gemessen: Die letzte Version einer Historie mit Löschungen schrumpft von 28,8 auf 25,2 MB.

**Ruft auf:** [Arena::new](#arenanew), [Arena::insert!](#arenainsert)

### Arena::diff

```
def diff(Arena<I, T> older) -> ArenaChange<I>[]
```

**Eingabe:**

- `older` ([Arena](#arena_1)&lt;I, T&gt;): Ältere Version derselben Familie

**Ausgabe:** [ArenaChange](#arenachange)&lt;I&gt;[]: Iterator über alle geänderten Plätze, aufsteigend nach ID

Geht beide Bäume gleichzeitig von der Wurzel ab. Zeigen beide auf denselben Knoten, wird der Teilbaum übersprungen; sonst werden die Kinder verglichen und im Blatt jeder Platz: leer in `older` und belegt in `self` ist `Added`, umgekehrt `Removed`, belegt in beiden und mit `==` verschieden ist `Changed`. Hat `self` mehr Ebenen, wird `older` behandelt, als wäre seine Wurzel das erste Kind. `T` muss mit `==` vergleichbar sein, weil ein kopiertes Blatt auch unveränderte Objekte enthält.

Vorbedingung: `older` gehört zur selben Familie. Gebraucht z. B. vom Naming am Ende eines Features und später von der Prüfung der Topologie in O(Änderungen).

Kosten: O(geänderte Blätter · (`ARENA_LEAF_WIDTH` + Höhe)), unabhängig von der Größe der Arena.

**Ruft auf:** nichts, was die Architektur nennt

### Arena::get

```
def get(I id) -> &T
```

**Eingabe:**

- `id` (I): ID eines Objekts dieser Familie

**Ausgabe:** &T: Reference auf das Objekt, gültig, solange die Arena nicht verändert wird

Geht von der Wurzel zum Blatt: In jedem inneren Knoten schneiden `shift` und `ARENA_BRANCH_MASK` das Kind aus dem Index, im Blatt `ARENA_LEAF_MASK` den Platz. Ein Index, der nicht in den Baum passt, und ein fehlendes Kind auf dem Weg ergeben einen leeren Platz.

Vorbedingung: Der Platz ist in dieser Version belegt. Ist er leer (gelöscht, in einer anderen Version der Familie vergeben oder nie vergeben), ist das ein Bug (`InvalidId`).

Kosten: ein Sprung pro Ebene, bei 20.000 Faces 4 Ebenen; gemessen 8,6 ns für ein zufälliges `get` gegenüber 3,3 ns in einem Array. Lesen berührt keine Referenzzähler und skaliert über Threads. Wer alle Objekte braucht, nimmt `iter`.

**Ruft auf:** [Arena::try\_get](#arenatry_get), [Id::index](#idindex), [Bug::raise](#bugraise)

### Arena::get\_mut!

```
def get_mut!(I id) -> &mut T
```

**Eingabe:**

- `id` (I): ID eines belegten Platzes

**Ausgabe:** &mut T: Exklusive Reference zum Schreiben

Schreibender Zugriff: prüft zuerst, ob der Platz belegt ist, damit eine falsche ID keinen Knoten kopiert, und geht dann von der Wurzel zum Blatt. Jeder Knoten auf dem Weg, der mit einer anderen Version geteilt ist (Zähler > 1), wird kopiert und der Verweis im Elternknoten auf die Kopie umgebogen; ein Knoten, der nur dieser Version gehört, wird direkt verändert.

Braucht exklusiven Zugriff auf `self`. Vorbedingung: Der Platz ist belegt, sonst Bug (`InvalidId`).

Kosten: O(Höhe) mit einer atomaren Prüfung pro Ebene, gemessen 23 ns bei ungeteilter Version (etwa 7-mal ein Array); beim ersten Schreiben nach einem Klon zusätzlich die Kopie von Blatt und Pfad. Weitere Änderungen im selben Blatt kopieren nichts mehr.

**Ruft auf:** [Arena::try\_get](#arenatry_get), [Bug::raise](#bugraise)

### Arena::id\_count

```
def id_count -> u32
```

**Eingabe:** keine

**Ausgabe:** u32: Anzahl der IDs, die die Familie bisher vergeben hat

Liest den Zähler der Familie: Alle IDs der Familie sind kleiner, einschließlich der Blöcke aller Versionen. Der Wert kann zwischen zwei Aufrufen wachsen, wenn andere Versionen Blöcke holen.

Wer Daten pro ID in einem eigenen Array ablegt, braucht `id_count` Plätze, nicht `live`, weil IDs Lücken haben. Das Bauteil baut die Familie neu, sobald `id_count` `ID_REBUILD_THRESHOLD` überschreitet. Kosten O(1), ein atomares Lesen.

**Ruft auf:** nichts, was die Architektur nennt

### Arena::insert!

```
def insert!(move T item) -> I
```

**Eingabe:**

- `item` (move T): Das neue Objekt, geht in den Besitz der Arena über

**Ausgabe:** I: Die ID des neuen Objekts, neu in der ganzen Familie

Nimmt die nächste ID aus dem Block dieser Version. Ist der Block leer, holt es mit einer atomaren Operation den nächsten Block von `ARENA_LEAF_WIDTH` IDs vom Zähler der Familie; Blöcke beginnen an der Grenze eines Blatts und füllen genau eines. Passt die ID nicht in den Baum, setzt es so oft eine neue Wurzel darüber, deren erstes Kind die alte ist, bis sie passt. Dann läuft es wie eine Änderung zum Platz: geteilte Knoten auf dem Weg werden kopiert (Path Copying), fehlende leer angelegt.

Braucht exklusiven Zugriff auf `self` und verbraucht `item`; `T` muss geklont werden können, weil ein geteiltes Blatt kopiert wird. Sind 2^32 IDs vergeben, ist das ein Bug; dazu kommt es nicht, weil das Bauteil die Familie vorher neu baut (`ID_REBUILD_THRESHOLD`).

Kosten: O(Höhe) plus beim ersten Schreiben in ein geteiltes Blatt die Kopie des Blatts und des Pfads; gemessen 73 ns mit einem Thread, 145 ns, wenn 8 Threads gleichzeitig in eigene Versionen derselben Basis anhängen.

**Ruft auf:** [Id::from\_index](#idfrom_index), [Bug::raise](#bugraise)

### Arena::iter

```
def iter -> (I, &T)[]
```

**Eingabe:** keine

**Ausgabe:** (I, &T)[]: Iterator über alle belegten Plätze mit ihrer ID, aufsteigend nach ID

Durchläuft den Baum der Reihe nach, liefert jedes vorhandene Blatt mit dem Index seines ersten Platzes und läuft dann über die Plätze des Blatts am Stück, wobei leere übersprungen werden. Fehlende Teilbäume kosten nur den Blick auf den leeren Verweis. Ohne Kopie der Objekte.

Kosten: O(belegte Blätter · `ARENA_LEAF_WIDTH`), der Weg durch den Baum einmal pro Blatt; fast so schnell wie ein Array (gemessen 89 µs gegenüber 69 µs für 100.000 Objekte, 147 µs für alle Edges und Lanes der realistischen World mit 20.000 Faces). Der Stack des Iterators hat höchstens einen Eintrag pro Ebene.

**Ruft auf:** [Id::from\_index](#idfrom_index)

### Arena::live

```
def live -> u32
```

**Eingabe:** keine

**Ausgabe:** u32: Anzahl belegter Plätze dieser Version

Liefert das Attribut `live`, die Anzahl der Objekte in dieser Version. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### Arena::new

```
def new -> Arena<I, T>
```

**Eingabe:** keine

**Ausgabe:** [Arena](#arena_1)&lt;I, T&gt;: Leere Arena in einer neuen Familie

Legt eine leere Arena ohne Baum an, die eine neue Familie gründet: Sie bekommt einen eigenen Zähler `next_id`, der bei 0 beginnt, und einen leeren Block.

Kosten: eine Allokation für den geteilten Zähler der Familie.

**Ruft auf:** nichts, was die Architektur nennt

### Arena::remove!

```
def remove!(I id) -> T
```

**Eingabe:**

- `id` (I): ID eines belegten Platzes

**Ausgabe:** T: Das entfernte Objekt

Leert den Platz wie eine Änderung (geteilte Knoten auf dem Weg werden kopiert, die andere Version behält ihr Objekt) und gibt das Objekt zurück. Die ID bleibt verbraucht und wird nie wieder vergeben. Auf dem Rückweg meldet jede Ebene, ob sie leer ist: Ein leeres Blatt und ein innerer Knoten ohne Kinder werden aus dem Elternknoten entfernt, eine leere Wurzel lässt die Version ohne Baum; `shift` bleibt.

Braucht exklusiven Zugriff auf `self`. Vorbedingung: Der Platz ist belegt, sonst Bug (`InvalidId`).

Kosten: O(Höhe) plus ein Blick auf `ARENA_LEAF_WIDTH` Plätze bzw. `ARENA_BRANCH_WIDTH` Kinder pro Ebene. Ein Platz, der nicht mit seinem Blatt verschwindet, kostet weiter den Speicher eines Objekts, bis `compact` aufgerufen wird.

**Ruft auf:** [Arena::try\_get](#arenatry_get), [Id::index](#idindex), [Bug::raise](#bugraise)

### Arena::same\_family?

```
def same_family?(Arena<I, T> other) -> bool
```

**Eingabe:**

- `other` ([Arena](#arena_1)&lt;I, T&gt;): Die zu vergleichende Arena

**Ausgabe:** bool: Wahr, wenn beide zur selben Familie gehören

Wahr, wenn beide denselben Zähler `next_id` teilen, also durch Klonen aus derselben Arena entstanden sind. IDs sind nur innerhalb einer Familie vergleichbar. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### Arena::same\_version?

```
def same_version?(Arena<I, T> other) -> bool
```

**Eingabe:**

- `other` ([Arena](#arena_1)&lt;I, T&gt;): Die zu vergleichende Arena

**Ausgabe:** bool: Wahr, wenn beide dieselbe Version sind

Wahr, wenn beide zur selben Familie gehören (derselbe Zähler `next_id`) und auf denselben Baum zeigen, also die eine ein unveränderter Klon der anderen ist. Ohne den Vergleich der Familie wären zwei unabhängige leere Arenas gleich.

Kosten O(1), zwei Vergleiche von Pointern.

**Ruft auf:** nichts, was die Architektur nennt

### Arena::try\_get

```
def try_get(I id) -> &T?
```

**Eingabe:**

- `id` (I): ID, deren Platz auch leer sein darf

**Ausgabe:** &T?: Reference auf das Objekt oder leer, wenn der Platz leer ist

Wie `get`, aber ein leerer Platz ergibt ein leeres Ergebnis statt eines Bugs. Prüft zuerst, ob der Index in den Baum passt, weil die Masken sonst die oberen Bits abschneiden und ein falsches Objekt fänden.

Kosten wie `get`, ohne Allokation und ohne atomare Operation.

**Ruft auf:** [Id::index](#idindex)

## ArenaBranch

*enum* `ArenaBranch<T>` · Modul `Arena` · Quelle: arena.md

Innerer Knoten des Baums einer [`Arena`](#arena_1) mit `ARENA_BRANCH_WIDTH` Verweisen auf Kinder; ein leerer Verweis heißt, der ganze Teilbaum fehlt und alle Plätze darin sind leer. Ob die Kinder Blätter oder innere Knoten sind, steht einmal im Knoten (die Variante), nicht in jedem Kind, weil alle Blätter auf derselben Tiefe liegen; ein Kind ist deshalb nur ein Pointer (verworfen: Tag in jedem Kind, kostet 16 bis 21 % Speicher pro Feature und ein Drittel der Lesegeschwindigkeit). Nur die Arena selbst kennt und verändert Knoten. Liegt im Modul der Arena.

**Größe:** 264 B inline (256 B Kinder + 8 B Tag); im `Shared` auf dem Heap 280 B

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Inner` | Shared&lt;[ArenaBranch](#arenabranch)&lt;T&gt;&gt;? children[ARENA_BRANCH_WIDTH] | 256 B (`ARENA_BRANCH_WIDTH` = 32 × 8 B) + Heap: die Kinder | Knoten oberhalb der untersten Ebene, seine Kinder sind innere Knoten. |
| `Bottom` | Shared&lt;[ArenaLeaf](#arenaleaf)&lt;T&gt;&gt;? children[ARENA_BRANCH_WIDTH] | 256 B (`ARENA_BRANCH_WIDTH` = 32 × 8 B) + Heap: die Blätter | Knoten direkt über den Blättern, seine Kinder sind Blätter. |

## ArenaChange

*enum* `ArenaChange<I>` · Modul `Arena` · Quelle: arena.md

Ein Platz, in dem sich eine Version einer Arena von einer älteren derselben Familie unterscheidet, geliefert von [`Arena::diff`](#arenadiff). Trägt nur die ID, nicht das Objekt, damit der Aufrufer selbst entscheidet, was er nachschlägt. Liegt im Modul der Arena.

**Größe:** 8 B bei IDs zu 4 B (4 B ID + Tag, auf die Ausrichtung der ID gepolstert)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Added` | I id | 4 B | Der Platz ist in der älteren Version leer und in der neuen belegt. |
| `Removed` | I id | 4 B | Der Platz ist in der älteren Version belegt und in der neuen leer. |
| `Changed` | I id | 4 B | Der Platz ist in beiden belegt, die Objekte sind mit `==` verschieden. |

## ArenaLeaf

*class* `ArenaLeaf<T>` · Modul `Arena` · Quelle: arena.md

Blatt des Baums einer [`Arena`](#arena_1): `ARENA_LEAF_WIDTH` Plätze am Stück, jeder ein Objekt oder leer (gelöscht, in einer anderen Version der Familie vergeben oder noch nicht vergeben). Liegt in einem eigenen `Shared` und wird beim Schreiben als Ganzes kopiert, wenn es geteilt ist; weil die kurzen Listen der Topologie im Objekt liegen, ist diese Kopie meist ein `memcpy`. Nur die Arena selbst kennt und verändert Blätter. Liegt im Modul der Arena.

**Größe:** 8 × Größe(T?) inline, z. B. 1.536 B für Edges (8 × 192 B); im `Shared` auf dem Heap zusätzlich 16 B Zähler

| Attribut | Typ | Größe | Wozu |
|---|---|---|---|
| `slots` | T? slots[ARENA_LEAF_WIDTH] | `ARENA_LEAF_WIDTH` = 8 × Größe(T?) inline; Größe(T?) = Größe(T) für die Objekte der Topologie, weil jedes eine ID oder einen Name trägt | Die Plätze des Blatts, die zusammen mit den Plätzen im Index des Blatts die IDs ergeben. |

## ArenaRoot

*enum* `ArenaRoot<T>` · Modul `Arena` · Quelle: arena.md

Wurzel des Baums einer [`Arena`](#arena_1): ein Blatt, solange alle IDs der Version in ein Blatt passen, sonst ein innerer Knoten. Die Höhe wächst nur, wenn eine neue ID nicht mehr in den Baum passt ([`Arena::insert!`](#arenainsert) setzt dann eine neue Wurzel über die alte). Liegt im Modul der Arena.

**Größe:** 16 B (8 B Pointer + 8 B Tag)

| Variante | Daten | Größe | Bedeutung |
|---|---|---|---|
| `Leaf` | Shared&lt;[ArenaLeaf](#arenaleaf)&lt;T&gt;&gt; | 8 B + Heap: 16 B + 8 × Größe(T?) | Wurzel einer Arena mit höchstens `ARENA_LEAF_WIDTH` IDs. |
| `Branch` | Shared&lt;[ArenaBranch](#arenabranch)&lt;T&gt;&gt; | 8 B + Heap: 280 B je Knoten | Wurzel einer Arena mit mehr IDs, als in ein Blatt passen. |

## Id

*trait* `Id` · Modul `Arena` · Quelle: arena.md

Interface aller ID-Klassen ([`FaceId`](#faceid), [`EdgeId`](#edgeid), …, [`SketchPointId`](#sketchpointid), …), über das die [`Arena`](#arena_1) generisch ist: Es rechnet zwischen einer ID und ihrem Index im Baum um. Eine ID speichert intern `index + 1` in einem Typ ohne Null (z. B. `NonZeroU32` in Rust), damit `Id?` kein eigenes Tag braucht und jedes Objekt, das eine ID trägt, einen Wert hat, der nie vorkommt. Weil die Arena über den ID-Typ generisch ist, nimmt `Arena<FaceId, Face>` nur [`FaceId`](#faceid) an; eine [`EdgeId`](#edgeid) dort zu verwenden ist ein Compile-Fehler. Liegt im Modul der Arena.

**Implementiert von:** [BodyId](#bodyid), [ConstraintId](#constraintid), [EdgeId](#edgeid), [EntityId](#entityid), [FaceId](#faceid), [LaneId](#laneid), [LoopId](#loopid), [ShellId](#shellid), [SketchPointId](#sketchpointid), [VertexId](#vertexid)

**Methoden:** [from\_index](#idfrom_index) · [index](#idindex)

### Id::from\_index

```
def from_index(u32 index) -> Self
```

**Eingabe:**

- `index` (u32): Index des Platzes in der Arena, ab 0

**Ausgabe:** Self: Die ID zu diesem Index

Baut die ID zum Index `index` und rechnet dabei die 1 um, die die ID intern zusätzlich speichert.

Wird von der Arena beim Vergeben neuer IDs ([`Arena::insert!`](#arenainsert)) und beim Durchlaufen ([`Arena::iter`](#arenaiter)) benutzt. Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

### Id::index

```
def index -> u32
```

**Eingabe:** keine

**Ausgabe:** u32: Der Index des Platzes, ab 0

Liefert den Index, den die ID in ihrer Arena bezeichnet, also den gespeicherten Wert minus 1.

Die Arena zerlegt diesen Index in die Bits für den Platz im Blatt (`ARENA_LEAF_BITS`) und für das Kind auf jeder Ebene (`ARENA_BRANCH_BITS`). Kosten O(1).

**Ruft auf:** nichts, was die Architektur nennt

## PersistentMap

*class* `PersistentMap<K, V>` · Quelle: naming.md

**Schicht:** Ein generischer, persistenter Container ohne Abhängigkeiten, den Sketch (`Sketch.index`), Auswertung (`Tessellation.faces`) und Features ([`NameIndex`](#nameindex)) verwenden, gehört wie die Arena ganz nach unten statt zu den Features.

Persistente Hash-Map als Hash Array Mapped Trie (HAMT) nach den Prinzipien der Arena: Knoten in `Shared`, Ändern durch Path Copying, Klonen in O(1). Der Hash des Schlüssels wird in Gruppen von `NAME_INDEX_BITS` Bits zerlegt und wählt den Weg; ein Knoten speichert nur seine belegten Kinder mit einer Bitmaske über die 32 Positionen. Im Blatt stehen die Schlüssel selbst, gefunden ist ein Eintrag nur bei Gleichheit mit `==`; Schlüssel mit gleichem Hash teilen ein Blatt. Invariante: Ein geteilter Knoten wird nie verändert, nur kopiert. `K` braucht `hash` und `==`, gleiche Schlüssel haben gleiche Hashes.

**Größe:** Attribute nicht deklariert; angenommen 8 B (Shared auf den Wurzelknoten) + Heap: je Knoten 16 B Zähler, Bitmaske und 8 B pro belegtem Kind; ein Eintrag mit Anteil am Knoten ≈ 56 B im [`NameIndex`](#nameindex)

Keine Attribute.

**Methoden:** [clone](#persistentmapclone) · [get](#persistentmapget) · [remove!](#persistentmapremove) · [set!](#persistentmapset)

### PersistentMap::clone

```
def clone -> PersistentMap<V>
```

**Eingabe:** keine

**Ausgabe:** [PersistentMap](#persistentmap)&lt;V&gt;: Eine Kopie, die alle Knoten teilt.

Klont die Map in O(1): Die Kopie teilt alle Knoten, erst Änderungen kopieren Pfade.

**Ruft auf:** nichts, was die Architektur nennt

### PersistentMap::get

```
def get(K key) -> &V?
```

**Eingabe:**

- `key` (K): Gesuchter Schlüssel.

**Ausgabe:** &V?: Reference auf den Wert oder leer, wenn der Schlüssel fehlt.

Folgt dem Hash des Schlüssels in Gruppen von `NAME_INDEX_BITS` Bits durch den Baum und vergleicht im Blatt mit `==`. Kosten: O(log n) Knoten, ohne Allokation.

**Ruft auf:** nichts, was die Architektur nennt

### PersistentMap::remove!

```
def remove!(K key)
```

**Eingabe:**

- `key` (K): Zu entfernender Schlüssel.

**Ausgabe:** nichts

Entfernt den Eintrag zum Schlüssel durch Path Copying. Kosten: O(log n) kopierte Knoten.

**Ruft auf:** nichts, was die Architektur nennt

### PersistentMap::set!

```
def set!(move K key, move V value)
```

**Eingabe:**

- `key` (move K): Schlüssel; geht in die Map über.
- `value` (move V): Wert; geht in die Map über.

**Ausgabe:** nichts

Setzt den Wert zum Schlüssel, ersetzt einen vorhandenen. Kopiert den Pfad zum Blatt (Path Copying), geteilte Knoten bleiben unverändert. Kosten: O(log n) kopierte Knoten.

**Ruft auf:** nichts, was die Architektur nennt

# Auffälligkeiten

Was beim Erstellen dieser Referenz in der Architektur aufgefallen ist: Widersprüche, fehlende Deklarationen, Abhängigkeiten gegen die Schichten und Lücken, die eine Implementierung schließen müsste. Je Dokument der Architektur, in dem die Stelle liegt; betrifft eine Stelle mehrere Dokumente, steht sie beim ersten.

## Tests (testen.md)

- testen.md, Snapshot und Freigabe gegen Performance und `COUNTER_TOLERANCE`: `Unchanged` ist als „Hash gleich“ definiert, eine Zeit, die um mehr als `PERF_TOLERANCE` kleiner ist, und ein Zuwachs eines Zählers unter `COUNTER_TOLERANCE` sollen aber `Changed` ergeben, obwohl der Hash dabei gleich bleiben kann.
- testen.md, Zähler: Der Text sagt, Zähler werden „pro Feature und pro Span im Snapshot gespeichert“, `Snapshot.counters` hält aber nur ein [`CounterSet`](#counterset) pro Feature.
- testen.md, [`SweepResult`](#sweepresult): `volumes` und `faces` sollen „leer, wo nicht gebaut“ sein, haben aber die Elementtypen `f64` und `usize` ohne `?`.
- testen.md, `TestOutcome.Built` bedeutet in Part-Tests „gebaut und gültig“, in der Tabelle „Ergebnis eines Teils“ der Library zugleich „zu weit von der Referenzform entfernt“; eine eigene Variante wäre eindeutiger.
- testen.md, [`TestResult`](#testresult): `test` und `outcome` stehen doppelt, einmal direkt und einmal in `snapshot`.
- testen.md, [`ShapeCheck.rigid_motion`](#shapecheckrigid_motion): Wie die Form des ersten Bodys „nach motion“ mit dem zweiten verglichen wird, ist offen, es gibt weder eine Operation zum Transformieren eines Bodys noch eine Variante von `distance` mit Transformation.
- testen.md: Der Bericht der Library und der Kalibrierlauf mit dem Umrechnungsfaktor k haben keine Klasse und keine Methode; sie sind deshalb nicht im Verzeichnis.

## Features (features.md)

- features.md, alle vier Feature-Klassen: `references -> &Reference[]` gibt eine Reference in `self` zurück, aber keine Klasse hält ihre Referenzen in einem zusammenhängenden Array (bei [`SketchFeature`](#sketchfeature) steckt sie in `SketchPlacement.OnFace`, bei [`ExtrudeFeature`](#extrudefeature) in `regions`, [`EndCondition`](#endcondition) und [`ExtrudeOperation`](#extrudeoperation), bei [`FilletFeature`](#filletfeature) in mehreren [`FilletSet`](#filletset)); dasselbe gilt für `references_mut!`, entweder brauchen die Features ein gemeinsames Array mit Indizes oder der Rückgabetyp muss ein Iterator bzw. ein eigenes Array sein.
- features.md, [`SketchFeature`](#sketchfeature): Der Kommentar „frame setzt regenerate“ und Ablauf Schritt 2 („der Sketch bekommt ihn als frame“) widersprechen dem nur lesenden `self` von `regenerate`, und [`Sketch`](#sketch_1) hat keine Methode, die einen Sketch mit neuem `frame` liefert.
- features.md, Ablauf Extrude Schritt 6.1 und Sketch Schritt 1: Wie Curves und Ecken in den Raum gebracht werden (vermutlich [`CurveEval::transformed`](#curveevaltransformed) und [`Transform::apply_point`](#transformapply_point)) und woran die Plane erkannt wird, nennt die Doku nicht; diese Aufrufe fehlen deshalb unter „Ruft auf“.
- features.md, Gemeinsame Regeln: Das Auflösen von Bodies als Referenzen (Art prüfen, Duplikate entfernen, nach Namen ordnen, Solid prüfen) wird von Extrude und Boolean geteilt, hat aber keine benannte Methode.

## Historie und Topological Naming (naming.md)

- naming.md, Index: [`PersistentMap::clone`](#persistentmapclone) gibt `PersistentMap<V>` zurück statt `PersistentMap<K, V>`.
- naming.md, Index: [`PersistentMap`](#persistentmap) hat keine deklarierten Attribute, und die Anforderung „K braucht hash und ==“ ist kein Trait (anders als [`Id`](#id) bei der Arena); die Größe ist deshalb nur angenommen.
- naming.md, Index: [`PersistentMap`](#persistentmap) liegt im Dokument der Features, wird aber von Sketch (`Sketch.index`) und Auswertung (`Tessellation.faces`) verwendet; als [`Arena`](#arena_1) eingeordnet, die Offenen Fragen fordern schon ein eigenes Dokument.
- naming.md, Bauteil: [`NameCounters`](#namecounters) steht beim Bauteil, wird aber auch vom Sketch (`Sketch.counters`) verwendet, der die Features nicht kennt; als `Namen` eingeordnet.
- naming.md, Relation: `class Name` wird erneut als `class` geöffnet, obwohl [`Name`](#name) als `value class` deklariert ist.
- naming.md, Relation: `relate_stems` wird in [`Name::relate`](#namerelate) aufgerufen, aber nirgends deklariert; als „nur im Text beschrieben“ aufgenommen.
- naming.md, Auflösen: Der Pseudocode von [`Reference::resolve`](#referenceresolve) gibt `matched` zurück, berechnet es aber nirgends, und [`Name::relate`](#namerelate) liefert nur eine [`Relation`](#relation), also keine Auskunft, ob der Abgleich benutzt wurde.
- naming.md, Kosten: Ein Knoten wird mit ≈ 80 Byte angesetzt, nach dem Größenmodell ist aber schon [`NameBody`](#namebody) 80 B (die Variante `Linked` trägt [`Link`](#link) mit 64 B inline), [`NameNode`](#namenode) 136 B plus 16 B Zähler von `Shared`; die Speicherschätzung pro Face ist damit zu niedrig.
- naming.md, Kosten: Ein Eintrag im Index hat „eine Liste mit Platz für 2 Objekte“, deklariert ist aber `IndexEntry[]` statt `IndexEntry[2+]`.
- naming.md, Token: [`Token`](#token) ist nur als Tabelle beschrieben, ohne `enum Token`-Deklaration, und [`TokenNames`](#tokennames) ist gar nicht deklariert; beide als „nur im Text beschrieben“ aufgenommen.
- naming.md, Ablauf (Schritte 3 bis 5): [`Namer::finish!`](#namerfinish) trägt Namen an Edges, Vertices und Bodies ein, aber in der Topologie gibt es keine dokumentierte Methode bzw. keinen Setter dafür (nur `add_edge!`/`add_vertex!` mit `Name? name`).
- naming.md, Bauteil: [`Regeneration`](#regeneration) hat das Attribut `&Part part`, obwohl geborgte Attribute laut pseudocode.md nur für Handles vorgesehen sind.
- naming.md, Glieder/Abgleich: [`Key`](#key) wird mit `==` verglichen (`keys[i] == now.keys[j]`, `a.key == b.key`), hat aber kein deklariertes `==`; offen ist auch, ob dabei `ambiguous` mitzählt.
- naming.md, Aufbau: Die Konstruktoren [`Name::numbered`](#namenumbered), `created`, `edge`, `vertex`, `merged`, `linked` sind wie Instanzmethoden deklariert, werden aber ohne `self` als `Name.numbered(…)` gerufen; die Pseudocode-Konventionen kennen keine statischen Methoden außer `new`.
- naming.md, Token: [`Token`](#token) wird als u16 gespeichert (2 B), abweichend von der Standardgröße 1 B für Enums ohne Daten.
- naming.md, Kosten: Die Größen für `Cache<Name>` (16 B) und `Cache<Name[]>` (32 B) sind angenommen, weil [`Cache`](#cache_1) in cache.md keine Attribute deklariert.
- naming.md: [`PersistentMap`](#persistentmap) liegt in naming.md, wird aber von Sketch und Auswertung (`auswertung.md`, `PersistentMap<FaceId, …>`) benutzt und gehört als generischer Container eher zu Numerik oder Arena; ihre Größe ist nicht festgelegt, [`Sketch`](#sketch_1) wurde mit 8 B dafür gerechnet. [`PersistentMap::clone`](#persistentmapclone) gibt `PersistentMap<V>` statt `PersistentMap<K, V>` zurück.

## Operationen (operationen.md)

- operationen.md, `add_cap!` und `add_side!`: Die Rümpfe verwenden den Namens-Callback `name`, die Verschiebung `shift` und die Zuordnungen `bottom_edge`, `top_edge` und `rail` aus `extrude!`, die Signaturen bekommen sie aber nicht; sie müssten als Parameter oder als Kontextobjekt übergeben werden.
- operationen.md, Abschnitt Orientierung: „Daraus folgt die Regel in `add_side`“ ohne das `!` des Methodennamens.
- operationen.md, `extrude!`: `self.face(face)` und `Line von v.point in Richtung vector` setzen einen Getter [`World::face`](#worldface) bzw. einen Konstruktor für [`Line`](#line) voraus, die nirgends mit `def` deklariert sind; als Aufruf eingetragen ist nur [`World::face`](#worldface).

## Boolean (boolean.md)

- boolean.md, Phase 5 Schritt 1: Für eine Gruppe wird der vorhandene Vertex des Operanden genommen, ohne seine Toleranz auf die der Gruppe anzuheben; die Tabelle Topologie-Methoden nennt [`VertexMut.set_tol!`](#vertexmutset_tol) und [`EdgeMut.set_tol!`](#edgemutset_tol) nur für Phase 7, wo kein Schritt sie verwendet (der Blend tut das in C3 ausdrücklich).
- boolean.md: Keine Phase prüft auf `BooleanError.OpenOperand`; es fehlt der Schritt (z. B. mit [`Shell.closedness`](#shellclosedness)), der offene Shells der Operanden vor Phase 1 erkennt.
- boolean.md, Phase 7 Schritt 4: „ob eine Shell nach innen zeigt (Volumen mit Vorzeichen aus der Auswertung)“ – die Auswertung bietet nur [`BodyRef.mass_properties`](#bodyrefmass_properties) für einen Body, keine Methode für das Volumen einer einzelnen Shell.
- boolean.md, Phase 8 und operationen.md: `check_topology` ist in der Topologie nur im Text beschrieben, nicht als Methode deklariert; als Aufruf eingetragen als [`World::check_topology`](#worldcheck_topology).

## Blend (blend.md)

- blend.md, Abschnitt B4 und Verlängern: `CannotExtend(what, why)` soll auch gelten, wenn der Bereich der Blend-Fläche selbst vor den Hinweispunkten endet (Kante endet, kein Querschnitt mehr), aber [`ExtendTarget`](#extendtarget) kennt nur [`Face`](#face) und [`Edge`](#edge), keine Variante für das Sheet bzw. eine [`BlendCell`](#blendcell).
- blend.md, Fehler: `Unnamed` ist laut Text kein Scheitern, sondern ein Bug ("Alle außer `Unnamed` sind Scheitern"), steht aber als Variante im `Result`-Fehler [`BlendError`](#blenderror); nach den Verträgen in CLAUDE.md wäre ein Bug eine verletzte Vorbedingung des Callbacks, kein `Result`.
- blend.md, Phase D: `check_topology` ist nirgends deklariert (weder in topologie.md noch als Methode), und `deep_check` ist in auswertung.md eine freie Funktion `deep_check(World, BodyId?)`; unter „Ruft auf“ daher als [`World::check_topology`](#worldcheck_topology) und `deep_check` ohne Klasse eingetragen.
- blend.md, `BlendOptions.setbacks` und `cliff_edges`: Es ist kein Scheitern dafür festgelegt, dass ein [`Setback`](#setback) einen Vertex bzw. eine Edge nennt, der keine Ecke des Blends ist, oder dass eine Klippenkante nie überlaufen wird (still ignorieren oder Fehler).
- blend.md, `BlendResult.faces`: Die feste Reihenfolge lautet "Ketten, dann Edges, dann Stücke"; wo die Eckflächen (`BlendCell.Corner`) einsortiert werden, ist offen, `Sheet.pieces` nennt sie dagegen ausdrücklich.
- blend.md, C1 Schritt 2 und Phase A: Der Text sagt "C1 führt `split_edge!` aus", C1 verwendet aber `split_edges!` des Einprägens; unter „Ruft auf“ steht nur [`World::split_edges!`](#worldsplit_edges).
- blend.md, [`SewTable`](#sewtable): `groups` wird erst in C3 gefüllt, die Tabelle entsteht aber in C2; wie `groups` vorher aussieht (leer, `PointGroups?`), ist nicht festgelegt.
- blend.md, `BlendError.IntersectionFailed`: Der Text sagt "mit dem Sheet-Stück", die Variante trägt aber nur die [`BlendCell`](#blendcell), die mehrere Stücke derselben Edge nicht unterscheidet.
- blend.md, `BlendChainSpec.skip_unblendable` und [`BlendOptions`](#blendoptions): Vorgaben ("Vorgabe: ja/nein") stehen nur im Kommentar; die Pseudocode-Notation hat für Klassenattribute keine Vorgabewerte und es gibt keinen Konstruktor oder Default, der sie setzt.

## Einprägen (einpraegen.md)

- einpraegen.md, `class EdgePieces`: Es fehlt das `end` vor `extension World`.
- einpraegen.md, [`ImprintTarget`](#imprinttarget): Die beiden Implementierungen (für ein angelegtes Face mit P = [`FaceRef`](#faceref_3) und für [`FaceSpec`](#facespec_1) mit P = [`FaceSpecRef`](#facespecref_2)) sind nicht als Klassen benannt; für ein angelegtes Face braucht sie die World schreibend und die Liste der FaceIds der Stücke, und sie muss [`LanePos`](#lanepos) in [`LaneId`](#laneid) bzw. die Loop-Indizes in [`LoopId`](#loopid) für [`World::split_face!`](#worldsplit_face) übersetzen.
- einpraegen.md, Ablauf Schritt 3: „Bei Gleichstand innerhalb der Winkelauflösung entscheidet die Krümmung der Kurven in (u, v)“ – dafür ist keine Methode der orientierten Geometrie oder von [`FaceSource`](#facesource) genannt ([`LaneRef.normal_curvature`](#lanerefnormal_curvature) ist die Krümmung im Raum, nicht in (u, v)).

## Auswertung (auswertung.md)

- auswertung.md, Polylinie auf Anfrage und Prüfung: `edge_polyline` und `deep_check` sind als freie Funktionen mit `World world` als erstem Parameter deklariert, entgegen der Regel „Methoden statt freier Funktionen“; im Verzeichnis unter `extension World` der Auswertung geführt, Signatur unverändert.
- auswertung.md, `edge_polyline`: bekommt den [`Name`](#name) einer Edge, aber die Auswertung hat keinen Weg beschrieben, einen Namen in der World aufzulösen (der [`NameIndex`](#nameindex) liegt in [`State`](#state) der Feature-Schicht).
- auswertung.md, `Tessellation.faces`: benutzt [`PersistentMap`](#persistentmap), das in naming.md (Feature-/Namen-Schicht) definiert ist, also über der Auswertung; als generischer Container gehört [`PersistentMap`](#persistentmap) in eine untere Schicht neben Arena und Cache, und seine Attribute (Größe inline) sind nirgends angegeben.
- auswertung.md, Tessellierung Schritt 3: Die Delaunay-Triangulierung mit Zwangskanten (auch von `mass_properties` benutzt) ist nirgends als Klasse oder Methode deklariert, auch nicht in der Numerik.
- auswertung.md, `deep_check`: Rückgabe `CheckFailure?` trägt nur einen `Name body`, bei leerem `body` prüft `deep_check` aber die ganze World mit mehreren Bodies; es fehlt `CheckFailure[]` oder der Body je [`CheckError`](#checkerror).
- auswertung.md/fehler.md: `deep_check` (Auswertung) liefert [`CheckFailure`](#checkfailure), das fehler.md der Feature-Schicht zuordnet, also einen Typ einer höheren Schicht; [`CheckFailure`](#checkfailure) gehört eigentlich in die Auswertung (hier in der Schicht Features geführt).
- auswertung.md/schichtenmodell.md: `check_topology` und `check_geometry` haben nirgends Signatur oder Klasse; unter „Ruft auf“ als [`World::check_topology`](#worldcheck_topology) und `Curve::check_geometry` angenommen.

## Face-Algorithmen (face-algorithmen.md)

- face-algorithmen.md, [`FaceIndex.new`](#faceindexnew): rechnet die Boxen „wie die Boxen der Auswertung“, darf [`FaceRef::box`](#facerefbox) aber nicht rufen, weil die Auswertung darüber liegt; die Box eines Face sollte in den Face-Algorithmen oder tiefer liegen, damit Auswertung, Boolean und [`FaceIndex`](#faceindex) dieselbe Implementierung nutzen.
- face-algorithmen.md, Angelegte und geplante Faces: `intersect`, `coincidence`, [`VertexRef.on_face`](#vertexrefon_face) und [`EdgeRef.intersect_face`](#edgerefintersect_face) sollen jede Kombination aus [`FaceRef`](#faceref_3) und [`FaceSpecRef`](#facespecref_2) annehmen, ihre Signaturen nennen aber nur [`FaceRef`](#faceref_3); pseudocode.md hat keine Notation für einen generischen Parameter einer Methode (für [`FaceSpecRef`](#facespecref_2) als `FaceSource other` abgeleitet).
- face-algorithmen.md, [`Crossing`](#crossing): als `value class` deklariert, enthält aber das Array `LaneSpan lanes[]` auf dem Heap, entgegen der Definition einer Value Class in pseudocode.md.
- face-algorithmen.md, `classify_against`: Der [`FaceSource`](#facesource)-Adapter aus Surface und facing des Face und den [`LoopSpec`](#loopspec) ist beschrieben, aber nicht als Klasse benannt.
- face-algorithmen.md: [`FaceRef`](#faceref_3) und [`FaceSpecRef`](#facespecref_2) (Topologie) implementieren [`FaceSource`](#facesource), einen Trait der höheren Schicht Face-Algorithmen; die Implementierung muss dort liegen (als Extension), was topologie.md nicht sagt. Außerdem liefert [`VertexRef.point`](#vertexrefpoint) die orientierte Geometrie, obwohl `point` ein reines Attribut des Vertex ist und ohne Orientierung gelesen wird.

## Orientierte Geometrie (orientierte-geometrie.md)

- orientierte-geometrie.md, Methoden: [`FaceRef.point`](#facerefpoint) und [`FaceSpecRef.point`](#facespecrefpoint) liefern [`Vec3`](#vec3), [`EdgeRef.point`](#edgerefpoint), [`VertexRef.point`](#vertexrefpoint), [`LaneRef.start_point`](#lanerefstart_point) und `end_point` liefern `Point`; uneinheitlich.

## Topologie (topologie.md)

- topologie.md, Konstanten: Eine Liste `[n+]` kostet dort 8 B + max(4n, 16 B) (z. B. `FACE_LOOPS_INLINE` = 2 „24 Byte“), das Größenmodell dieses Dokuments rechnet n × 4 B + 8 B (16 B); die Größen hier folgen dem Größenmodell, die Doku-Angabe ist für einen Small Vector mit Pointer und Länge im Heap-Zweig realistischer.
- topologie.md, Edge: „`smooth` kostet ein Byte im Verschnitt der Edge, die Größe ändert sich nicht“ gilt nur mit Umordnung; in der deklarierten Reihenfolge liegt `smooth` zwischen `tol` (16 B) und `name` und vergrößert die Edge von 184 auf 192 B.
- topologie.md, IDs: Das Attribut `index` der ID-Klassen speichert `index + 1`, während [`Id.index`](#idindex) den Index ohne die 1 liefert; derselbe Name für zwei verschiedene Werte.
- topologie.md, World: `lane`/`lane_mut!` gelten „analog für alle Objektarten“, aber [`BodyMut`](#bodymut), [`ShellMut`](#shellmut) und [`LoopMut`](#loopmut) haben keine Setter; ob es sie geben soll, ist offen. Die Getter der lesenden Handles (außer [`LaneRef`](#laneref_1), [`ShellRef`](#shellref)) sind nirgends deklariert und hier aus den Attributen abgeleitet.
- topologie.md: `check_topology` hat keine Signatur; abgeleitet als `World.check_topology -> CheckError[]` (alle Verstöße, wie `deep_check`). Auch `world.face_spec(spec)` und die Bausteine `new_lane`, `drop_lane`, `position` haben keine Signatur im Pseudocode; `new_lane` und `drop_lane` schreiben in die World, tragen aber kein `!`.
- topologie.md, Namen: Die Topologie bildet laut Text [`Name.merged`](#namemerged) beim Verschmelzen, aber keine Methode der World verschmilzt Faces; `merge_vertices!` behält den Namen von keep, `merge_edges!` sagt nichts über den Namen.

## Sketch (sketch.md)

- sketch.md, Klasse Sketch: wird fünfmal geöffnet, `regions` ist zweimal deklariert (Abschnitte Sketch und Algorithmus) mit leicht verschiedenen Kommentaren; im Verzeichnis zu einem Eintrag zusammengeführt.
- sketch.md, Konstanten des Solvers: Gewicht eines gezogenen Punkts (10⁴) und Zuschlag für Längen in Divisoren (10⁻⁴ × Sketch-Zielgenauigkeit) haben keine Namen, entgegen der Regel für Konstanten in CLAUDE.md; auch die Schwelle für den Rang in [`QR::rank`](#qrrank) bei der Analyse ist nicht genannt.
- sketch.md, Analyse vs. features.md Schritt 3: sketch.md sagt, `Overconstrained` entstehe nur beim Hinzufügen und `solve` analysiert nicht, features.md lässt `sketch.solve` aber mit `Overconstrained` scheitern.
- sketch.md, Ableitungen und Wo was liegt: Stufe 1 (Werte und Ableitungen je Art von Entity), Stufe 2 (Residuen je Constraint), die Zuordnung der Unbekannten und die Analyse haben keine Klassen oder Methoden; für eine implementierbare Doku fehlen Trait bzw. Signaturen dafür.
- sketch.md, Bearbeiten: Es gibt kein `remove_point`; Punkte verschwinden nur über `merge_points`, ob `remove_entity` verwaiste Punkte löscht, ist offen.
- sketch.md, SketchHistory: Attribut `current` und Methode `current` haben denselben Namen; außerdem steht im Text `push` statt `push!`.
- sketch.md, Einleitung: nennt als Abhängigkeiten nur geometrische Algorithmen, Geometrie und Numerik, verwendet aber [`Name`](#name), [`NameCounters`](#namecounters), [`PersistentMap`](#persistentmap), [`Bound`](#bound), [`Evidence`](#evidence), [`SplitGroup`](#splitgroup) und [`Link`](#link) aus den Namen (schichtenmodell.md nennt die Namen korrekt).
- sketch.md, ControlPointSplineEntity: `degree` ist `u32`, [`KnotVector::new`](#knotvectornew) erwartet `usize`.
- sketch.md, Trim: Die Klasse gehört zu Ansatz D einer offenen Frage und ist keine entschiedene Struktur; trotzdem aufgenommen.
- sketch.md, regions Schritt 12: [`SplitGroup`](#splitgroup) und [`Link`](#link) werden als Literal gebaut (`Link(Twin, …)`), ohne dass ein Konstruktor deklariert ist; unter „Ruft auf“ daher nicht aufgeführt.

## Geometrische Algorithmen (geometrische-algorithmen.md)

- geometrische-algorithmen.md, Aufrufform: Der Text nennt `curve.intersect(surface, …)`, deklariert ist aber [`Curve.intersect_surface`](#curveintersect_surface).
- geometrische-algorithmen.md, Schnitt zweier Surfaces: `plane_plane` und `plane_cylinder` werden im `match` als freie Funktionen ohne Empfänger aufgerufen, gegen die Regel „Methoden statt freier Funktionen“; im Verzeichnis als „nur im Text beschrieben“ an der Extension [`Surface`](#surface_1) geführt.
- geometrische-algorithmen.md, Schnitt zweier Curves: PCurve × PCurve (z. B. für `crossings` auf einer Plane) ist nur als „gilt dasselbe in der Ebene“ beschrieben, ohne Methode; als „nur im Text beschrieben“ [`PCurve.intersect_curve`](#pcurveintersect_curve) aufgenommen, aber `CurvePoint.position` ist ein [`Vec3`](#vec3), für (u, v) fehlt ein Ergebnistyp.
- geometrische-algorithmen.md, CornerSide: Das Attribut `facing` hat den Typ [`Facing`](#facing) aus topologie.md, obwohl die geometrischen Algorithmen keine Topologie kennen; [`Facing`](#facing) sollte tiefer liegen (z. B. in der Geometrie) oder durch ein `bool` ersetzt werden.
- geometrische-algorithmen.md, Eckfläche (Kosten): Der Fit wird als dünn besetztes Problem kleinster Quadrate beschrieben, [`LeastSquares.solve`](#leastsquaressolve) in numerik.md nimmt aber nur eine dichte [`Matrix`](#matrix).
- geometrische-algorithmen.md, Erzeugen von Geometrie: [`Curve.revolve`](#curverevolve) liefert nur eine [`Surface`](#surface_1), während [`Curve.extrude`](#curveextrude) ein [`Extruded`](#extruded) mit exakten PCurves der Ränder liefert; die Begründung (exakte PCurves statt Projektion) gälte für Revolve genauso.

## Geometrie (geometrie.md)

- geometrie.md (Periodische Flächen) verwendet [`LoopRef.winding`](#looprefwinding), topologie.md definiert nur `Loop.winding(World world)`; ebenso nehmen [`Shell.closedness`](#shellclosedness) und [`Shell.genus`](#shellgenus) die World als Parameter statt über [`ShellRef`](#shellref). Hier ist [`LoopRef.winding`](#looprefwinding) als abgeleitete Methode aufgenommen.
- geometrie.md, IntersectionCurve: Die Klasse ist als `class IntersectionCurve` ohne `implements CurveEval` deklariert, obwohl sie als `Curve::Intersection` alle Methoden des Traits braucht und die Tabelle in „Methoden der prozeduralen Typen“ sie beschreibt; im Verzeichnis ist `implements CurveEval` gesetzt.
- geometrie.md, Kurve auf Fläche: [`SurfaceCurve.eval`](#surfacecurveeval) ruft `surface.eval(pcurve.eval(t))` mit einem [`Vec2`](#vec2), [`SurfaceEval.eval`](#surfaceevaleval) nimmt aber `(f64 u, f64 v)`; ebenso `surface.derivatives(c(t), order)` in der Tabelle der SurfaceCurve.
- geometrie.md, Torus und Cone: [`AnalyticSurface`](#analyticsurface) gilt nur für den Torus mit R > r und für eine Hälfte des Cone; als `implements` auf Klassenebene ist diese Einschränkung nicht ausdrückbar (der Typ entscheidet zur Laufzeit), es fehlt eine Abfrage wie `implicit?` oder eine Vorbedingung in den Methoden.
- geometrie.md, RevolutionSurface: Anders als [`ExtrusionSurface`](#extrusionsurface) hat sie keinen Konstruktor `new`, obwohl die Vorbedingung (Profil in der Halbebene von frame.x und frame.z, keine SurfaceCurve) irgendwo genannt werden muss; `transformed` schreibt `RevolutionSurface(…)` wie einen Konstruktor.
- geometrie.md, Guide.at: Die Methode baut die Stücke bis t, aber [`Guide`](#guide) hält weder die Surfaces noch `seed`, `closed` oder `implicit`; ohne Parameter (z. B. den [`TracedBranch`](#tracedbranch) oder einen Callback) kann sie nicht verfolgen.
- geometrie.md, BlendSurface.build_fit: Die Signatur `build_fit(SectionFit? previous)` unterscheidet nicht zwischen den Ketten `ahead` und `behind`; das erste Stück von `behind` soll an das erste von `ahead` anschließen, bekommt von [`ChainCache::get`](#chaincacheget) aber leer als Vorgänger.
- geometrie.md, Blend: Die Reihenfolge der Parameter ist uneinheitlich: `BlendSurface.contact(f64 u, SupportSide side)` gegenüber `contact_pcurve(SupportSide side, f64 u0, f64 u1)` und `Blended.contact(SupportSide side, f64 u0, f64 u1)`.
- geometrie.md, Parametrisierung der PCurve: verweist auf `lane_tangent(LaneId, f64 t)` der orientierten Geometrie; dort heißt die Methode `LaneRef::tangent(f64 t)`.
- geometrie.md, Periodische Flächen: nennt [`LoopRef.winding`](#looprefwinding), in topologie.md ist es `Loop::winding(World world)`.
- geometrie.md, BlendSurface.periods: In u periodisch, wenn die Kante geschlossen ist und [t0, t1] eine Periode umfasst; wie [`BlendFits`](#blendfits) dann die Ketten `ahead`/`behind` modulo der Periode schließt (wie `closes` bei der Führung), ist nicht beschrieben.
- geometrie.md und cache.md: `ChainCache<T>` hat keine Attribute, die Größe von [`Guide`](#guide), [`TracedBranch`](#tracedbranch) und [`BlendFits`](#blendfits) lässt sich deshalb nicht beziffern.
- geometrie.md, Kurven: Für [`Circle2`](#circle2) und [`Ellipse2`](#ellipse2) fehlen die Invarianten der Attribute (radius > 0, major ≥ minor > 0), die bei [`Circle`](#circle) und [`Ellipse`](#ellipse) stehen.
- geometrie.md, Surface.offset: Der Offset eines Blends mit kreisförmigem Querschnitt braucht versetzte Träger und einen um d vergrößerten Verlauf; [`Law`](#law) hat dafür keine Methode (z. B. `offset(f64 d)`), und wie der versetzte Träger entsteht ([`Surface.offset`](#surfaceoffset) der Träger), ist nicht gesagt.

## NURBS (nurbs.md)

- nurbs.md, KnotVector: Laut Kommentar „geteilt von Kurven mit gleichen Knoten (z. B. JointFit)“, die Attribute von NurbsCurve, NurbsCurve2 und NurbsSurface sind aber [`KnotVector`](#knotvector) ohne `Shared`, also Kopien.
- nurbs.md, Stücke: Keine Methode baut die Bernstein-Form eines Stücks (Bézier-Extraktion, Übergang, Strahl) in einen [`SegmentBuffer`](#segmentbuffer) bzw. [`PatchBuffer`](#patchbuffer); Box, Kegel und Konstruktor verwenden sie, aber sie hat keinen Namen.
- nurbs.md, Weitere Methoden: `transformed` soll `regular` übernehmen, „wenn er schon gebaut ist“; [`Cache`](#cache_1) in cache.md hat nur `get_or_build`, keine Methode, um zu prüfen oder zu übertragen, ob der Wert gebaut ist.

## Numerik (numerik.md)

- numerik.md, Newton: Die Signatur arbeitet mit [`Vector`](#vector) und [`Matrix`](#matrix) (Heap), der Text verlangt aber, dass Systeme bis `SMALL_SYSTEM` Unbekannte ohne Heap gerechnet werden; es fehlt ein Typ fester Größe (oder Generics über die Dimension).
- numerik.md, GaussNewton: Der Callback liefert immer eine dichte [`Matrix`](#matrix), und `GaussNewtonResult.jacobian` ist dicht, auch ab `SPARSE_THRESHOLD`; bei 2.000 Unbekannten sind das etwa 32 MB, und [`SparseMatrix`](#sparsematrix) hat keinen Weg, aus dem Callback befüllt zu werden.
- numerik.md, Lineare Algebra: [`SparseMatrix`](#sparsematrix), [`Cholesky`](#cholesky), [`QR`](#qr) und [`BoxTree`](#boxtree) haben keine Attribute, [`Vector`](#vector), [`Matrix`](#matrix) und [`SparseMatrix`](#sparsematrix) keine Konstruktoren und keinen Zugriff auf Einträge; die Attribute von [`SparseMatrix`](#sparsematrix) sind im Verzeichnis als CSR abgeleitet.
- numerik.md, Konstanten: `NEWTON_MAX_STEPS` und `QUADRATURE_MAX_INTERVALS` haben den Wert „offen“.
- numerik.md, Boxen: Box3 hat nur „Methoden wie Box2“; die Methoden sind im Verzeichnis einzeln als „nur im Text beschrieben“ aufgenommen (`empty`, `union`, `contains?`, `intersects?`, `expanded`).

## Trace (trace.md)

- trace.md, Aufzeichnen: `Trace.record(level, body)` hat keinen Parameter für den Namen des Features, `TraceRecord.feature` muss also aus dem ersten `Span::Feature` kommen; das ist nicht beschrieben.
- trace.md, TraceFork: keine Attribute; `def move join!` ist zugleich `move` (verbraucht self) und `!` (exklusiver Zugriff), was pseudocode.md als Alternativen beschreibt.
- trace.md: Methoden mit Typparameter ([`Trace.span`](#tracespan), [`Trace.record`](#tracerecord), [`TraceFork.run_slot`](#traceforkrun_slot)) verwenden `T`, ohne ihn zu deklarieren; pseudocode.md kennt Typparameter nur an Klassen.
- trace.md, Ereignisse: [`TracedPoints`](#tracedpoints), [`TracedCurve`](#tracedcurve), [`TracedSurface`](#tracedsurface), [`TracedPCurve`](#tracedpcurve), [`TracedWorld`](#tracedworld) und [`RenderedTrace`](#renderedtrace) sind nur in Text bzw. Tabelle genannt, ohne Klassendefinition; Attribute und Konstruktoren im Verzeichnis abgeleitet, und sie gehören in Numerik, Geometrie bzw. Auswertung, nicht in den Trace.
- trace.md, Kosten: `TraceItem.End` trägt ein ganzes [`CounterSet`](#counterset) (144 B), daher ist jeder [`TraceEntry`](#traceentry) 184 B groß, auch `Begin` und `Event`; die Doku nennt keine Kosten pro Eintrag.
- trace.md, Zähler: `COUNTER_COUNT` ist nur als „Anzahl der Varianten“ beschrieben, die Varianten von [`Counter`](#counter) stehen nur in der Tabelle (18).
- trace.md, TraceEvent: `Shared<TraceValue>` ist ein Trait-Objekt; in z. B. Rust ist ein solcher Pointer 16 B statt der 8 B des Größenmodells.

## Fehler (fehler.md)

- fehler.md, Verzeichnis: [`ParameterError`](#parametererror), [`CheckError`](#checkerror) und [`BugKind`](#bugkind) sind nur als Tabellen beschrieben, nirgends als `enum` deklariert; bei [`BugKind`](#bugkind) ist offen, ob `LocalInvariant`, `Unnamed` und `DuplicateName` ihre Namen als Daten tragen oder über `BugPayload.objects` (hier: über `objects` angenommen).
- fehler.md, Satz nach dem ersten Codeblock: nennt [`ReferenceError`](#referenceerror), [`ProfileError`](#profileerror), [`SweepError`](#sweeperror), [`OffsetError`](#offseterror) und [`BlendError`](#blenderror) als „im Verzeichnis“, deklariert sind sie in naming.md, operationen.md, geometrie.md und blend.md (ebenso [`BooleanError`](#booleanerror), [`SketchError`](#sketcherror), [`SolveError`](#solveerror), [`NurbsError`](#nurbserror), [`BlendSurfaceError`](#blendsurfaceerror), [`ReorderError`](#reordererror)); sie sind hier nicht doppelt aufgenommen.
- fehler.md, Tabelle Kernel-Bugs: Für `BugKind.Check` ist `Analysis` als auslösendes Modul angegeben, `check_topology` liegt aber in der Topologie und `check_geometry` in den geometrischen Algorithmen.
- fehler.md, `enum Module`: Es fehlen `Errors`, [`Cache`](#cache_1) und [`Trace`](#trace_1), obwohl das Schichtenmodell diese Module kennt und der Trace [`Module`](#module) benutzt.
- fehler.md: `BugKind.ImpossibleFailure(OperationError)` und `BugReport.operation` ([`OperationKind`](#operationkind)) liegen im Modul `Errors` ganz unten, enthalten aber Typen der Operationen; das widerspricht „die Grenze muss nichts von Features wissen“ und der Regel, dass ein Modul keinen Typ einer höheren Schicht benennt (hier im Modul Fehler geführt).
- fehler.md, Reproduktionsdatei: [`BugFile`](#bugfile) enthält `Feature[]` und [`State`](#state), [`BugSink`](#bugsink) nimmt [`BugFile`](#bugfile); beide gehören deshalb zur Feature-Schicht, nicht zum Modul `Errors` (im Verzeichnis so eingeordnet).
- fehler.md, [`Bug.raise`](#bugraise): kehrt nie zurück, die Signatur hat aber keinen Rückgabetyp dafür (in Rust `!`); [`Bug.guard`](#bugguard) ist generisch in `T`, ohne dass die Methode das deklariert.

## Cache (cache.md)

- cache.md: [`Cache`](#cache_1) und [`ChainCache`](#chaincache) haben keine Attribute, die Größen sind deshalb nur abgeschätzt (z. B. wie `OnceLock` in Rust); das Modul ist offen.

## Arena (arena.md)

- arena.md, Größe der Objekte: Die Schätzungen (Surface und Curve 96 B, PCurve 56 B, Face 144, Lane 72, Edge 152, Vertex 64 B) passen nicht zum Größenmodell (Surface und Curve 128 B, PCurve 72 B, `f64?` 16 B); nachgerechnet sind Face 184, Loop 48, Lane 88, Edge 192, Vertex 72 B, also etwa 1,28 statt 1,08 KB pro Face.
- arena.md, Verworfene Alternativen: „6,4 GB statt 110 MB“ widerspricht „88 MB statt 6,4 GB“ im Abschnitt Realistische World.
- arena.md/fehler.md: Die Arena meldet einen Zugriff auf einen leeren Platz als Bug `InvalidId` mit `Module.Arena`, [`Bug`](#bug) liegt aber im Modul `Errors` über der Arena; die Rust-Implementierung bricht stattdessen mit `expect` ab (laut fehler.md `Unspecified`).
