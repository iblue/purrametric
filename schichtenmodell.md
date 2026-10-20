# Schichtenmodell

Der Kernel ist in Schichten aufgeteilt. Jede Schicht darf nur Schichten unter sich verwenden, nie Schichten über sich. Dadurch gibt es keine gegenseitigen Abhängigkeiten, und jede Schicht kann für sich verstanden und getestet werden.

## Schichten

```
Operationen  →  Auswertung
      ↓              ↓
Face-Algorithmen                  Schnitte von Faces, Klassifikation (innen/außen)
      ↓
Orientierte Geometrie             Geometrie in der Orientierung der Topologie
      ↓
Topologie  Geometrische Algorithmen
      ↘          ↙
       Geometrie                  Curve, Surface, PCurve, Point
           ↓
        Numerik                   Vektoren, Matrizen, Newton-Verfahren, Nullstellen, Quadratur
```

Operationen und Auswertung liegen nebeneinander, ebenso Topologie und geometrische Algorithmen. Operationen dürfen die Auswertung verwenden, umgekehrt nicht. Topologie und geometrische Algorithmen kennen sich gegenseitig nicht.

| Schicht | Inhalt | Kennt |
|---|---|---|
| Operationen | Erzeugen und Verändern von Bodies | Auswertung und alles darunter |
| Auswertung | Lesende Auswertungen von Bodies, verändert nichts | Face-Algorithmen und alles darunter |
| Face-Algorithmen | Schnitte von Faces, Klassifikation von Punkten bezüglich Faces und Bodies | Orientierte Geometrie und alles darunter |
| Orientierte Geometrie | Orientierte Auswertung von Geometrie über Topologie-Objekte | Topologie, Geometrie, Numerik |
| [Topologie](topologie.md) | Datenstruktur, Navigation, Änderungen, kombinatorische Prüfung. Speichert Verweise auf Geometrie, wertet sie aber nicht aus. | Geometrie nur als Daten |
| Geometrische Algorithmen | Schnitte und Projektionen auf unbeschnittenen Kurven und Flächen | Geometrie, Numerik |
| Geometrie | Kurven und Flächen und ihre Auswertung (Punkt, Tangente, Normale) in ihrer eigenen Parametrisierung | Numerik |
| Numerik | Allgemeine numerische Grundlagen ohne Bezug zu CAD | nichts |

Die Namen im Code für geometrische Algorithmen und Face-Algorithmen sind noch nicht festgelegt.

## Operationen

Name im Code: `Operations`.

Alles, was Bodies erzeugt oder verändert, z. B. Boolean, Verrundung, Aushöhlen, Extrusion, Aufdicken, Import. Aushöhlen heißt im Code nicht `Shell`, sondern z. B. `Hollow`, damit es nicht mit dem Topologie-Objekt Shell verwechselt wird. Operationen dürfen die Auswertung als Werkzeug verwenden.

## Auswertung

Name im Code: `Analysis`.

Alles, was Bodies nur liest und nichts verändert, z. B. Massenberechnung, Tessellierung, Abstände.

Die Massenberechnung gehört bewusst nicht in die Topologie. Muss eine Operation geometrisch herausfinden, ob eine Shell eine Außenhülle oder ein Hohlraum ist (z. B. beim Import über das Volumen mit Vorzeichen), verwendet sie die Massenberechnung als Werkzeug und trägt das Ergebnis selbst in die Topologie ein.

## Face-Algorithmen

Schnitte und Klassifikation unter Berücksichtigung der Topologie, z. B. der Schnitt zweier Faces (nur die Stücke der Schnittkurve, die innerhalb beider Faces liegen) oder die Frage, ob ein Punkt innerhalb, außerhalb oder auf dem Rand eines Faces oder Bodys liegt. Verwendet die geometrischen Algorithmen für den unbeschnittenen Schnitt und beschneidet das Ergebnis mit den Loops der Faces.

## Orientierte Geometrie

Name im Code: `OrientedGeometry`.

Diese Schicht wertet Geometrie in der Orientierung der Topologie aus. Sie ist die einzige Stelle, die `facing` und `direction` auf Geometrie anwendet. Alle Schichten darüber fragen nach der orientierten Größe und bekommen das richtige Vorzeichen, ohne die Orientierung selbst auswerten zu müssen.

Beispiele:

| Methode | Ergebnis | Wendet an |
|---|---|---|
| `lane_tangent(LaneId, f64 t) -> Vec3` | Tangente in Laufrichtung der Lane | `direction` |
| `lane_start_point`, `lane_end_point(LaneId) -> Point` | Anfangs- und Endpunkt in Laufrichtung der Lane | `direction` |
| `face_normal(FaceId, Vec2 uv) -> Vec3` | Normale des Faces, zeigt aus dem Material heraus | `facing` |
| `edge_point(EdgeId, f64 t) -> Point` | Punkt auf der Edge | – |

Begründung: Würde jede Operation und jede Auswertung die Orientierung selbst anwenden, wäre ein vergessenes Vorzeichen ein Fehler, der erst bei bestimmten Körpern auffällt. Kernel trennen ebenfalls reine Topologie (`TopoDS`) von der Verbindung zur Geometrie (`BRep_Tool`, `BRepAdaptor` usw.), wenden die Orientierung dort aber nicht überall an.

## Topologie

Die Topologie speichert, welche Geometrie zu welchem Objekt gehört (Face → Surface, Edge → Curve, Lane → PCurve, Vertex → Point), und wie ein Objekt relativ zu seiner Geometrie orientiert ist (`facing` am Face, `direction` an der Lane). Sie wertet die Geometrie aber nicht aus. Topologische Entscheidungen sind kombinatorisch, nie numerisch (siehe [Topologie](topologie.md#topologische-entscheidungen-sind-kombinatorisch)).

## Geometrische Algorithmen

Schnitte und Projektionen auf unbeschnittenen Kurven und Flächen, z. B. Kurve mit Kurve, Kurve mit Fläche, Fläche mit Fläche, Projektion eines Punkts auf eine Kurve oder Fläche. Das Ergebnis bezieht sich auf die ganzen, ggf. unendlich ausgedehnten Kurven und Flächen.

Diese Schicht braucht keine Topologie und liegt deshalb neben ihr. Sie enthält den numerisch schwierigen Kern, auf dem die Face-Algorithmen und die Operationen aufbauen.

## Geometrie

Eine Kurve oder Fläche weiß nichts von Topologie. Sie kennt nur ihre eigene Parametrisierung: Eine Kurve läuft in Richtung steigender Parameter, eine Fläche hat die Normale, die sich aus ihrer Parametrisierung ergibt.

## Numerik

Name im Code: `Numerics`.

Allgemeine numerische Grundlagen, die schon die Geometrie braucht (z. B. für die Projektion eines Punkts auf eine Kurve): Vektoren, Matrizen, Transformationen, lineare Gleichungssysteme, Newton-Verfahren, Nullstellensuche, Quadratur. Die Numerik weiß nichts von Kurven, Flächen oder Topologie.

## Toleranzen in den Schichten

Toleranzen spielen in den Schichten drei Rollen:

| Art | Was | Schichten |
|---|---|---|
| Entscheidung | Gleich oder ungleich, Schnitt oder kein Schnitt, berührend oder schneidend | Operationen, Face-Algorithmen, geometrische Algorithmen |
| Gespeicherte Daten | Lokale Toleranz an Vertex und Edge, Ergebnisse von Entscheidungen als Verbindungen | Topologie |
| Rechengenauigkeit | Abbruchkriterium (z. B. Konvergenz eines Newton-Verfahrens), maximaler Fehler einer Näherung (z. B. einer Schnittkurve als NURBS) | Geometrie, Numerik |

Die geometrischen Algorithmen entscheiden mit Toleranz, z. B. ob sich zwei Kurven schneiden, berühren oder aufeinander liegen. Sie kennen aber keine Topologie und merken sich nichts: Sie bekommen die Toleranz als Parameter und geben ihr Ergebnis zurück. Die Operationen halten das Ergebnis in der Topologie fest (z. B. als gemeinsamen Vertex), danach wird nur noch über IDs verglichen. Die Topologie selbst entscheidet nie mit Toleranz. Siehe [Toleranzen in den Schichten](toleranzen.md#toleranzen-in-den-schichten) im Toleranzmodell.

## Offene Fragen

- Soll die Topologie einen allgemeinen Platz für abgeleitete Daten pro Face bereitstellen (z. B. zwischengespeicherte Integrale der Massenberechnung oder ein Netz der Tessellierung), der bei Änderungen ungültig wird? Die Topologie müsste dafür nicht wissen, was darin liegt.
- Prüfung und Reparatur: Die Prüfung liest nur und gehört vermutlich zur Auswertung, die Reparatur verändert Bodies und gehört vermutlich zu den Operationen.
- Persistenz und Austausch: Wo liegen das eigene Dateiformat und Import und Export (z. B. STEP, STL)?
- Querschnittsthemen, die in keine einzelne Schicht passen: Toleranzmodell, Fehlerbehandlung, Topological Naming, Nebenläufigkeit.
- Wo liegt `check_geometry` (Passen Curve, PCurves und Points einer Edge zusammen)? Vermutlich in der orientierten Geometrie, das hängt vom Toleranzmodell ab.
