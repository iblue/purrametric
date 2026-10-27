# Schichtenmodell

Der Kernel ist in Schichten aufgeteilt. Jede Schicht darf nur Schichten unter sich verwenden, nie Schichten über sich. Dadurch gibt es keine gegenseitigen Abhängigkeiten, und jede Schicht kann für sich verstanden und getestet werden.

Abhängigkeiten gehen nur nach unten, Informationen fließen aber in beide Richtungen:

| Richtung | Wie | Beispiel |
|---|---|---|
| Aufruf nach unten | Direkt | Ein geometrischer Algorithmus ruft einen Newton-Solver der Numerik auf. |
| Daten nach oben | Über Rückgabewerte | Der Newton-Solver gibt die gefundene Nullstelle zurück. |
| Aufruf nach oben | Über Callbacks bzw. Interfaces, die die untere Schicht definiert und die obere Schicht übergibt | Der Newton-Solver bekommt die Funktion f(t) übergeben, deren Nullstelle er sucht. Dass f der Abstand eines Punkts zu einem NURBS ist, weiß er nicht. |

Verboten ist, dass eine untere Schicht eine konkrete Klasse einer oberen Schicht verwendet, z. B. die Topologie die Massenberechnung. Neben den Zyklen schützt das auch die Regeln der einzelnen Schichten: Würde die Topologie die Massenberechnung aufrufen, wären ihre Entscheidungen nicht mehr kombinatorisch.

### Extensions

Eine obere Schicht darf Typen unterer Schichten um Methoden erweitern, ohne dass die untere Schicht davon weiß. So schreibt man `world.boolean!(a, tools, op)`, obwohl `World` zur Topologie gehört und Boolean zu den Operationen. Die API bevorzugt solche Methoden gegenüber freien Funktionen, siehe [Extensions](pseudocode.md#extensions).

### Kosten von Callbacks

Callbacks liegen oft in inneren Schleifen, z. B. ruft ein Newton-Solver seine Funktion in jedem Schritt auf. Was das kostet, hängt von der Programmiersprache ab, die noch nicht festgelegt ist. Am Beispiel von Rust, falls wir es wählen:

| Variante | Wie der Compiler sie umsetzt | Kosten |
|---|---|---|
| Generisch, z. B. `fn newton(f: impl Fn(f64) -> (f64, f64), …)` | Für jede übergebene Closure wird eine eigene Kopie von `newton` erzeugt (Monomorphization). Darin ist die Closure bekannt, und der Compiler setzt sie per Inlining direkt ein. | Keine. Der Code ist praktisch derselbe wie ohne Callback. Dafür etwas mehr Maschinencode, eine Kopie pro Closure. |
| Dynamisch, z. B. `fn newton(f: &dyn Fn(f64) -> (f64, f64), …)` | Eine einzige Kopie von `newton`. Die Closure wird über einen Function Pointer aufgerufen (vtable), Inlining ist nicht möglich. | Ein indirekter Aufruf pro Auswertung, wenige Nanosekunden. |

Gemessen an einem Newton-Verfahren für die Projektion eines Punkts auf eine kubische Bézier-Kurve (Rust 1.98, Release-Build): Die generische Variante war genauso schnell wie von Hand ausgeschriebener Code ohne Callback (ca. 196 ns pro Projektion), die dynamische etwa 7 % langsamer (ca. 210 ns). Im Assembler war bei der generischen Variante kein Aufruf der Closure mehr zu sehen, nur noch der Aufruf der Kurvenauswertung. Den größten Teil der Zeit kostet die Auswertung der Kurve, nicht der Callback.

Folgerung: Callbacks nach oben sind kein Leistungsproblem. Wo es auf Leistung ankommt (z. B. Solver der Numerik), wird die generische Variante verwendet. In anderen Sprachen gibt es Entsprechungen, z. B. Templates in C++.

## Schichten

```
Features                          Bauteil, Feature-Historie, Referenzen
      ↓
Austausch                         Dateien anderer Systeme lesen (STEP)
      ↓
Operationen  →  Auswertung
      ↓              ↓
Face-Algorithmen                  Schnitte von Faces, Klassifikation (innen/außen)
      ↓
Orientierte Geometrie             Geometrie in der Orientierung der Topologie
      ↓
Topologie  Geometrische Algorithmen  ←  Sketch      Sketches und ihr Solver
      ↘          ↙
       Geometrie                  Curve, Surface, PCurve, Point
           ↓
        Numerik                   Vektoren, Matrizen, Newton-Verfahren, Nullstellen, Quadratur

Namen                             Name, Glieder, Relation und Abgleich, verwendet von Topologie, Sketch und Features
```

Operationen und Auswertung liegen nebeneinander, ebenso Topologie und geometrische Algorithmen. Operationen dürfen die Auswertung verwenden, umgekehrt nicht. Topologie und geometrische Algorithmen kennen sich gegenseitig nicht. Der [Sketch](#sketch) ist ein eigenes Modul, das weder Topologie noch die Schichten darüber kennt. Die [Namen](naming.md#namen) sind ein eigenes Modul ohne Abhängigkeiten, nur Daten, das Topologie, Sketch und Features verwenden.

**Öffentlich** sind die Feature-Schicht, die Auswertung und das Bearbeiten von Sketches. Sie bezeichnen Objekte mit Namen, nie mit IDs; Operationen und Topologie sind intern (siehe [IDs bleiben im Kernel](topologie.md#zugriff)).

| Schicht | Inhalt | Kennt |
|---|---|---|
| [Features](features.md) | Bauteil mit Feature-Historie, Features (z. B. Extrude mit End Conditions, Planes aus Referenzen), Referenzen auf Bodies, Faces, Edges, Vertices und Regions, Regenerierung, Benennen am Ende jedes Features, Index der Namen | alles darunter, auch den Sketch |
| [Austausch](austausch.md) | Lesen der Dateien anderer Systeme (STEP) als Beschreibung des Randes, gebaut von der Operation `import_solids!` | Operationen und alles darunter |
| [Operationen](operationen.md) | Erzeugen und Verändern von Bodies in der World | Auswertung und alles darunter |
| [Auswertung](auswertung.md) | Lesende Auswertungen von Bodies, verändert nichts | Face-Algorithmen und alles darunter |
| [Face-Algorithmen](face-algorithmen.md) | Schnitte von Faces, Klassifikation von Punkten bezüglich Faces und Bodies | Orientierte Geometrie und alles darunter |
| [Orientierte Geometrie](orientierte-geometrie.md) | Orientierte Auswertung von Geometrie über Topologie-Objekte | Topologie, Geometrie, Numerik |
| [Topologie](topologie.md) | Datenstruktur, Navigation, Änderungen, kombinatorische Prüfung. Speichert Verweise auf Geometrie, wertet sie aber nicht aus. | Geometrie nur als Daten, Namen |
| [Sketch](sketch.md) | Sketches und ihr Solver | Nur, was er braucht: Teile der geometrischen Algorithmen, Geometrie, Numerik, Namen |
| [Geometrische Algorithmen](geometrische-algorithmen.md) | Schnitte und Projektionen auf unbeschnittenen Kurven und Flächen | Geometrie, Numerik |
| [Geometrie](geometrie.md) | Kurven und Flächen und ihre Auswertung (Punkt, Tangente, Normale) in ihrer eigenen Parametrisierung | Numerik |
| [Numerik](numerik.md) | Allgemeine numerische Grundlagen ohne Bezug zu CAD | nichts |
| [Namen](naming.md#namen) | `Name`, `Token`, Glieder und Gruppen für das Topological Naming, dazu Relation und Abgleich, die nur auf Namen arbeiten | nichts |

Namen im Code: `GeometricAlgorithms` und `FaceAlgorithms`.

## Features

Ein Feature übersetzt seine Parameter in Aufrufe von Operationen. Dafür löst es Referenzen auf das Modell auf, z. B. bei einer End Condition „up to vertex“ den Vertex, aus dem die Länge der Extrusion berechnet wird, oder bei einer Plane aus drei Vertices die drei Vertices. Dem Sketch gibt es seine Ebene als fertiges Koordinatensystem.

Die einzelnen Features: siehe [Features](features.md). Bauteil, Feature-Historie, Regenerierung und Referenzen, die Änderungen überdauern (Topological Naming): siehe [Historie und Topological Naming](naming.md).

## Austausch

Name im Code: `Exchange`. Siehe [Austausch](austausch.md).

## Operationen

Name im Code: `Operations`. Siehe [Operationen](operationen.md).

Alles, was Bodies erzeugt oder verändert, z. B. Boolean, Verrundung, Aushöhlen, Extrusion, Aufdicken, Import. Bausteine, die mehrere Operationen brauchen (Punkte zu Vertices gruppieren, Edges teilen, Ketten in ein Face einfügen), liegen im Modul `Imprint` derselben Schicht ([Einprägen](einpraegen.md)); es kennt keine Operation, die Operationen kennen es. Aushöhlen heißt im Code nicht `Shell`, sondern z. B. `Hollow`, damit es nicht mit dem Topologie-Objekt Shell verwechselt wird. Operationen dürfen die Auswertung als Werkzeug verwenden. Operationen kennen weder Feature-Historie noch Referenzen: Sie bekommen alles als fertige Parameter, z. B. Extrude ein ebenes Sheet und einen Vektor. Sie sind `!`-Methoden der [World](topologie.md#world), die IDs bekommen und die IDs der neuen Objekte zurückgeben (siehe [Zugriff](topologie.md#zugriff)).

## Auswertung

Name im Code: `Analysis`. Siehe [Auswertung](auswertung.md).

Alles, was Bodies nur liest und nichts verändert, z. B. Massenberechnung, Tessellierung, Abstände und die vollständige Prüfung eines Bodys mit `deep_check` (siehe [Prüfung](#prufung)).

Die Massenberechnung gehört bewusst nicht in die Topologie. Muss eine Operation geometrisch herausfinden, ob eine Shell eine Außenhülle oder ein Hohlraum ist (z. B. beim Import über das Volumen mit Vorzeichen), verwendet sie die Massenberechnung als Werkzeug und trägt das Ergebnis selbst in die Topologie ein.

## Face-Algorithmen

Name im Code: `FaceAlgorithms`. Siehe [Face-Algorithmen](face-algorithmen.md).

Schnitte und Klassifikation unter Berücksichtigung der Topologie, z. B. der Schnitt zweier Faces (nur die Stücke der Schnittkurve, die innerhalb beider Faces liegen) oder die Frage, ob ein Punkt innerhalb, außerhalb oder auf dem Rand eines Faces oder Bodys liegt. Verwendet die geometrischen Algorithmen für den unbeschnittenen Schnitt und beschneidet das Ergebnis mit den Loops der Faces.

## Orientierte Geometrie

Name im Code: `OrientedGeometry`. Siehe [Orientierte Geometrie](orientierte-geometrie.md).

Diese Schicht wertet Geometrie in der Orientierung der Topologie aus. Sie ist die einzige Stelle, die `facing` und `direction` auf Geometrie anwendet. Alle Schichten darüber fragen nach der orientierten Größe und bekommen das richtige Vorzeichen, ohne die Orientierung selbst auswerten zu müssen.

Die Methoden und die Vorzeichenregel stehen in [Orientierte Geometrie](orientierte-geometrie.md), z. B. `LaneRef.tangent` (wendet `direction` an), `FaceRef.normal` (wendet `facing` an) und `LaneRef.uv_tangent` (beides).

Die Methoden hängen als [Extensions](pseudocode.md#extensions) an den [Handles](topologie.md#handles) der Topologie, z. B. `world.lane(l).tangent(t)`. Über den Handle haben sie die World, ohne dass sie übergeben werden muss.

Begründung: Würde jede Operation und jede Auswertung die Orientierung selbst anwenden, wäre ein vergessenes Vorzeichen ein Fehler, der erst bei bestimmten Körpern auffällt. Kernel trennen ebenfalls reine Topologie (`TopoDS`) von der Verbindung zur Geometrie (`BRep_Tool`, `BRepAdaptor` usw.), wenden die Orientierung dort aber nicht überall an.

## Sketch

Sketches und ihr Solver, als eigenes Modul, das nur Teile der geometrischen Algorithmen, die Geometrie und die Numerik kennt. Siehe [Sketch](sketch.md).

## Topologie

Die Topologie speichert, welche Geometrie zu welchem Objekt gehört (Face → Surface, Edge → Curve, Lane → PCurve, Vertex → Point), und wie ein Objekt relativ zu seiner Geometrie orientiert ist (`facing` am Face, `direction` an der Lane). Sie wertet die Geometrie aber nicht aus. Topologische Entscheidungen sind kombinatorisch, nie numerisch (siehe [Topologie](topologie.md#topologische-entscheidungen-sind-kombinatorisch)).

## Geometrische Algorithmen

Siehe [Geometrische Algorithmen](geometrische-algorithmen.md).

Schnitte und Projektionen auf unbeschnittenen Kurven und Flächen, z. B. Kurve mit Kurve, Kurve mit Fläche, Fläche mit Fläche, Projektion eines Punkts auf eine Kurve oder Fläche. Das Ergebnis bezieht sich auf die ganzen, ggf. unendlich ausgedehnten Kurven und Flächen.

Diese Schicht braucht keine Topologie und liegt deshalb neben ihr. Sie enthält den numerisch schwierigen Kern, auf dem die Face-Algorithmen und die Operationen aufbauen.

Auch die Projektion eines Punkts auf eine einzelne Kurve oder Fläche liegt hier, also die Umkehrung der Auswertung: Zu einem Punkt wird der Parameter des nächstgelegenen Punkts auf der Kurve oder Fläche bestimmt. Die Fallunterscheidung nach dem Typ der Kurve bzw. Fläche (z. B. Punkt auf Linie, Punkt auf Kreis, Punkt auf NURBS) liegt in dieser Schicht, ebenso wie bei Schnitten (z. B. Ebene mit Zylinder). Die Solver dafür (z. B. Newton-Verfahren) kommen aus der Numerik. Projektion und Schnitt folgen so demselben Muster.

Auch `check_geometry` liegt hier (siehe [Prüfung](#prufung)).

## Geometrie

Eine Kurve oder Fläche weiß nichts von Topologie. Sie kennt nur ihre eigene Parametrisierung: Eine Kurve läuft in Richtung steigender Parameter, eine Fläche hat die Normale, die sich aus ihrer Parametrisierung ergibt.

Die Geometrie wertet nur aus: Zu einem Parameter liefert sie Punkt, Tangente oder Normale. Den umgekehrten Weg, zu einem Punkt den Parameter zu bestimmen, geht sie nicht. Das ist eine Projektion und gehört zu den [geometrischen Algorithmen](#geometrische-algorithmen).

Prozedurale Geometrie (z. B. eine Schnittkurve) darf zum Auswerten ihrer eigenen Definition die Solver der Numerik verwenden. Das ist ihr eigenes Auswerten, keine Projektion. Die numerischen Verfahren selbst liegen nur in der Numerik, damit kein Solver und keine Auswertung doppelt gebaut wird. Siehe [Prozedurale Geometrie](geometrie.md#prozedurale-geometrie).

## Numerik

Name im Code: `Numerics`. Siehe [Numerik](numerik.md).

Allgemeine numerische Grundlagen, die schon die Geometrie und die geometrischen Algorithmen brauchen (z. B. einen Solver für die Projektion eines Punkts auf eine Kurve): Vektoren, Matrizen, Transformationen, lineare Gleichungssysteme, Newton-Verfahren, Nullstellensuche, Quadratur. Außerdem die Konstanten der [globalen Genauigkeit](toleranzen.md#globale-genauigkeit) (Einheit, Modellraum, Auflösungen). Die Numerik weiß nichts von Kurven, Flächen oder Topologie.

## Toleranzen in den Schichten

Toleranzen spielen in den Schichten drei Rollen:

| Art | Was | Schichten |
|---|---|---|
| Entscheidung | Gleich oder ungleich, Schnitt oder kein Schnitt, berührend oder schneidend | Operationen, Face-Algorithmen, geometrische Algorithmen |
| Gespeicherte Daten | Lokale Toleranz an Vertex und Edge, Ergebnisse von Entscheidungen als Verbindungen | Topologie |
| Rechengenauigkeit | Abbruchkriterium (z. B. Konvergenz eines Newton-Verfahrens), maximaler Fehler einer Näherung (z. B. einer Schnittkurve als NURBS) | Geometrie, Numerik |

Die geometrischen Algorithmen entscheiden mit Toleranz, z. B. ob sich zwei Kurven schneiden, berühren oder aufeinander liegen. Sie kennen aber keine Topologie und merken sich nichts: Sie bekommen die Toleranz als Parameter und geben ihr Ergebnis zurück. Die Operationen halten das Ergebnis in der Topologie fest (z. B. als gemeinsamen Vertex), danach wird nur noch über IDs verglichen. Die Topologie selbst entscheidet nie mit Toleranz. Siehe [Toleranzen in den Schichten](toleranzen.md#toleranzen-in-den-schichten) im Toleranzmodell.

## Prüfung

Die Prüfung eines Bodys ist auf drei Funktionen in drei Schichten verteilt:

| Funktion | Schicht | Prüft |
|---|---|---|
| [`deep_check`](auswertung.md#prufung) | Auswertung | Die ganze World oder einen Body darin. Ruft `check_topology` und `check_geometry` auf, ggf. weitere Prüfungen (z. B. Mindestgröße von Edges und Faces, siehe [Toleranzmodell](toleranzen.md#mindestgrosse-fur-features)). |
| `check_geometry` | Geometrische Algorithmen | Ob Geometrie, die laut Topologie zusammenpasst, die Toleranz einhält, z. B. ob der Point eines Vertex nah genug an der Curve liegt, ob Surface ∘ PCurve beim selben Parameter nah genug an der Curve der Edge liegt und ob die PCurves eines Loops in (u, v) eine Kette bilden (siehe [Periodische Flächen](geometrie.md#periodische-flachen)). |
| `check_topology` | Topologie | Die kombinatorischen Invarianten, z. B. Erreichbarkeit aller Objekte, beide Richtungen jeder Beziehung, eine Lane `Along` und eine `Against` pro Edge, die [Euler-Poincaré-Formel](topologie.md#euler-poincare) jeder Shell. Rein kombinatorisch, ohne Geometrie. Während der Entwicklung vollständig nach jeder Operation (siehe [Invarianten](topologie.md#invarianten)). |

`check_geometry` kennt keine Topologie. Es bekommt nur Geometrie und Toleranzen als Parameter, z. B. die Curve einer Edge mit `t0` und `t1`, die Surfaces und PCurves ihrer Lanes, die Points ihrer Vertices und die zugehörigen Toleranzen. Diese Daten aus der Topologie zusammenzusuchen ist Aufgabe von `deep_check`.

## Nebenläufigkeit

Der Kernel nutzt Threads intern, aber nach einem einzigen Muster, das jedes Ergebnis unabhängig von Threads hält (siehe [Determinismus](numerik.md#determinismus)):

1. **Eine World hat zu jeder Zeit höchstens einen schreibenden Thread, und der schreibt in fester Reihenfolge.** Parallel läuft nur, was nicht schreibt. Das Muster ist immer dasselbe: eine Liste fester Länge (Face-Paare, Faces), parallel abgearbeitet, jedes Ergebnis landet in seinem Platz, danach verarbeitet ein Thread die Plätze in Index-Reihenfolge und ruft die Methoden der World auf. Die Reihenfolge, in der die [Arena](arena.md#anhangen) IDs vergibt, ist damit eine Funktion der Eingabe.
2. **Eine Familie pro World.** Alle Bodies eines Bauteils liegen in einer World und holen ihre IDs vom selben Zähler. Innerhalb eines Bauteils gibt es deshalb keine zwei Schreiber, auch nicht für verschiedene Bodies; parallel geschrieben hinge die Vergabe vom Zeitpunkt ab. Verschiedene Worlds (z. B. die Bauteile eines Assemblys) dürfen parallel geschrieben werden. Verworfen: Blöcke vor dem Start in fester Reihenfolge an Threads zu verteilen, weil die Anzahl neuer Objekte vorher nicht bekannt ist.
3. **Reduktionen in fester Reihenfolge.** Eine Summe über Faces (z. B. das Volumen) wird pro Face in einen Platz geschrieben und dann sequentiell summiert. Kein Ergebnis hängt von einer Hash-Reihenfolge ab, und es gibt kein „der erste Thread gewinnt“. Der [Cache](cache.md) erfüllt das schon: Sein Inhalt ist deterministisch, egal welcher Thread ihn baut.

Wo Threads vorkommen:

| Wo | Was parallel läuft | Schreibt in |
|---|---|---|
| Innerhalb einer Operation | Face-Paare schneiden (Boolean), Punkte klassifizieren, pro Face tessellieren, integrieren, prüfen | nichts, nur Ergebnisse pro Paar bzw. Face |
| Über Bauteile | verschiedene Worlds, z. B. in einem Assembly | je eine eigene World |
| Über Features | nichts, die Liste ist linear | – |
| Vorschau neben Regenerierung | nichts, eine pro Bauteil zur Zeit | – |

Lesen ist überall frei: Versionen der Arena werden ohne Sperre zwischen Threads geteilt (siehe [Parallelität](arena.md#parallelitat)), Geometrie ist unveränderlich und geteilt. Was die Regeln kosten, ist die sequentielle Schreibphase. Beim Boolean ist das Zusammenbauen des Ergebnisses ein kleiner Teil der Laufzeit gegenüber den Schnitten, bei Tessellierung und Massenberechnung wird gar nicht geschrieben.

Verworfen: Parallelität der Anwendung überlassen (ein Bauteil pro Thread). Ein Boolean auf 20.000 Faces und die Tessellierung sind genau die Stellen, an denen Kerne etwas bringen, und ein Bauteil hat eine lineare Feature-Liste, die sich nicht auf Threads verteilen lässt.

## Fehler

Zwei Arten, eine Grenze. Ein *Scheitern* (die Geometrie kann es nicht, die Eingabe passt nicht, eine Referenz ist verloren) ist ein `Result` und Teil jeder Signatur. Ein *Bug* (verletzte Invariante, ungültige ID, Face ohne Namen) ist nie Teil einer Signatur: Er bricht ab, und die Grenze am Feature fängt den Abbruch, schreibt eine Reproduktionsdatei und meldet `FeatureError.Internal`. In beiden Fällen ist der Zustand vor dem Feature unversehrt, weil ein Feature auf einem Klon der World arbeitet und der Eingangszustand nie geschrieben wird. Fehler sind Werte mit Daten, keine Texte; alle Fehler mit ihrer Bedeutung stehen im [Verzeichnis](fehler.md#verzeichnis). Siehe [Fehler](fehler.md). Das Modul `Errors` liegt ganz unten neben Arena, Cache und Trace.

## Trace

Jede Schicht zeichnet auf, was sie tut: Spans für Phasen mit ihrer Dauer, Zähler für Arbeit in inneren Schleifen (z. B. Schritte von Newton) und auf der höchsten Stufe Ereignisse mit Geometrie (z. B. eine Schnittkurve). Daraus entstehen das Debug-Log, der Visualizer und die Zeiten und Zähler der [Tests](testen.md#performance). Der Kernel liest den Trace nie, um etwas zu entscheiden, also ändert er kein Ergebnis. Parallele Phasen zeichnen pro Platz auf und werden in Index-Reihenfolge zusammengesetzt wie ihre Ergebnisse. Das Modul `Trace` liegt ganz unten; Werte, die gezeichnet werden, implementiert die Schicht, zu der sie gehören. Siehe [Trace](trace.md).

## Offene Fragen

- Soll die Topologie einen allgemeinen Platz für abgeleitete Daten pro Face bereitstellen (z. B. zwischengespeicherte Integrale der Massenberechnung oder ein Netz der Tessellierung), der bei Änderungen ungültig wird? Die Topologie müsste dafür nicht wissen, was darin liegt.
- Reparatur: Sie verändert Bodies und gehört vermutlich zu den Operationen.
- Persistenz und Austausch: Der Import von STEP liegt im [Austausch](austausch.md) zwischen Features und Operationen, das Bauen der Bodies in der Operation `import_solids!`. Offen ist, wo das eigene Dateiformat und der Export liegen.
- Neben dem Prüfen braucht man das Messen: Operationen müssen die tatsächliche Abweichung kennen, um `tol` an Vertex und Edge zu setzen. Teilweise entschieden: Wer Geometrie erzeugt oder vergleicht, liefert die Abweichung mit (`IntersectionBranch.deviation` und `max_distance` der [geometrischen Algorithmen](geometrische-algorithmen.md#abstande)). Offen ist, ob `check_geometry` sie zusätzlich liefert.
