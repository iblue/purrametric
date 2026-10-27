# Austausch

Name im Code: `Exchange`. Dieses Dokument beschreibt, wie der Kernel Dateien anderer Systeme liest. Bisher gibt es das Lesen der Solids einer STEP-Datei. Der erste Anwender sind die Tests: Die [Library](testen.md#library) vergleicht jedes Teil mit dem STEP, das ein Kernel aus demselben Programm gebaut hat. Später kommen der Import als Feature und der Export hinzu.

## Einordnung

```
Features
      ↓
Austausch                         STEP lesen: Part 21, Entities → Geometrie und Beschreibung des Randes
      ↓
Operationen                       import_solids!: Beschreibung des Randes → Bodies
```

Der Austausch liegt zwischen Features und Operationen. Eine Datei liefert Bodies, keine Historie, also gehört das Lesen unter die Features. Die Bodies baut eine Operation, die das Format nicht kennt: [`import_solids!`](#die-operation-import_solids). So kann ein späteres Format (z. B. das eigene Dateiformat oder IGES) dieselbe Operation verwenden, und der Import als Feature ruft nur noch den Leser auf.

Verworfen:

- **Der ganze Import in den Operationen.** Dann läge die Syntax von STEP in der Schicht, die Bodies baut. Ein zweites Format bekäme eine zweite Kopie des Aufbaus.
- **Der ganze Import im Test-Werkzeug.** Der Kernel braucht den Import ohnehin, und der Test der Library prüft ihn an 380.000 Teilen mit.

## Die Operation `import_solids!`

```
class BoundarySpec               # Solids, wie eine Datei sie beschreibt; Edges und Vertices über Indizes geteilt
  Vec3 vertices[]
  BoundaryEdge edges[]
  BoundarySolid solids[]
end

class BoundaryEdge
  Curve curve                    # Die Edge läuft auf ihr mit steigendem Parameter von start nach end
  usize start
  usize end                      # Gleich start bei einer geschlossenen Edge auf einer periodischen Curve
end

class BoundarySolid
  BoundaryFace shells[][]        # Die erste Shell ist die äußere, die weiteren sind Hohlräume
end

class BoundaryFace
  Surface surface
  Facing facing
  (usize, Direction) loops[][]   # Pro Loop die Edges mit der Richtung, in der der Loop sie durchläuft

def World.import_solids!(BoundarySpec spec, Fn(ImportCell) -> Name? name) -> Result<BodyId[], ImportError>
```

Was eine Datei nicht mitbringt, ergänzt die Operation:

1. **Bereiche.** Jeder Vertex einer Edge wird auf ihre Curve projiziert, sein Parameter begrenzt die Edge. Auf einer periodischen Curve ist das Ende der erste Parameter nach dem Start, bei einer geschlossenen Edge eine ganze Periode.
2. **PCurves.** Exakt, wo die Curve in einer Plane liegt (`in_plane`), sonst angepasst auf der analytischen Surface (`pcurve_on`). Danach wird jeder Loop ausgerichtet, damit seine PCurves eine Kette bilden. NURBS- und Extrusionsflächen werden abgelehnt (`UnsupportedSurface`): Für sie gibt es noch keine Anpassung der PCurves.
3. **Orientierung.** Facing und Loops werden übernommen. Zeigt eine Shell danach falsch herum (die äußere nach innen, ein Hohlraum nach außen), wird sie als Ganzes umgedreht (`points_outward`). Eine Datei kann nur als Ganzes falsch sein.
4. **Toleranzen.** Die Abweichung jeder Edge (ihre PCurves von ihrer Curve) und jedes Vertex (von den Enden der Curves an ihm) wird gemessen. Sie wird zur Toleranz, wo sie die lineare Auflösung übersteigt. Über `MAX_LOCAL_TOL` ist das `OutOfTolerance`. Die Datei entscheidet, wie genau ihre Geometrie ist; der Import misst nur. Messen und Prüfen verwenden dieselben Methoden der [Auswertung](auswertung.md) (`deviation` von Edge und Vertex).

Seam-Edges gibt es in der [Topologie](topologie.md) nicht. Läuft ein Face zweimal durch dieselbe Edge, ist das `Seam`. Kernel schreiben keine Seams: Ein ganzer Cylinder hat zwei Loops aus geschlossenen Kreis-Edges.

## STEP lesen

```
def read_step(u8 text[], World world) -> Result<BodyId[], StepError>
```

| Teil | Was gelesen wird |
|---|---|
| Struktur | Die Datensektionen von Part 21: einfache und zusammengesetzte Instanzen (z. B. rationale B-Splines, Einheiten) mit ihren Parametern |
| Solids | Jedes `MANIFOLD_SOLID_BREP` (eine geschlossene Shell) und `BREP_WITH_VOIDS` (äußere Shell und orientierte Hohlräume), in der Reihenfolge ihrer Nummern |
| Surfaces | `PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `DEGENERATE_TOROIDAL_SURFACE`. B-Spline-Flächen und Flächen aus Extrusion oder Rotation sind `Unsupported`. |
| Curves | `LINE`, `CIRCLE`, `ELLIPSE`, `B_SPLINE_CURVE_WITH_KNOTS` (auch rational) |
| Einheiten | Länge und ebener Winkel aus dem Kontext der Darstellung: SI mit Präfix oder eine umgerechnete Einheit auf einer SI-Einheit (z. B. Zoll, Grad). Längen werden zu mm, Winkel zu rad. Ohne Kontext gelten mm und rad. |
| Orientierung | `EDGE_CURVE.same_sense` falsch: Die Edge läuft gegen ihre Curve, Start und Ende tauschen. Eine Oriented Edge läuft entlang ihrer Edge, wenn ihre Orientierung gleich `same_sense` ist. `FACE_BOUND` mit Orientierung falsch: Der Loop wird umgekehrt. `ADVANCED_FACE.same_sense` falsch: `Inward`. `ORIENTED_CLOSED_SHELL` falsch: Die ganze Shell wird umgekehrt. |
| Namen | wie beim [Import](naming.md#vergabe-durch-die-features): die Faces `Import 1 · Face()` mit Glied `Twin` und `Stored` (Index des Face über alle Solids), die Bodies ebenso mit `Body`, Edges und Vertices aus den Faces um sie herum |

Abbildung der Geometrie auf die Typen der [Geometrie](geometrie.md):

- **Frames:** `AXIS2_PLACEMENT_3D` wird zum Frame, mit z als Achse (ohne Angabe +z) und x als Referenzrichtung senkrecht zur Achse (ohne Angabe +x).
- **Line:** Die Richtung wird normiert. Der Parameter ist dann die Bogenlänge; die Bereiche der Edges kommen ohnehin aus der Projektion der Vertices.
- **Ellipse:** Ist die zweite Halbachse die längere, wird der Frame um eine Viertelumdrehung gedreht. Die Ellipse des Kernels hat ihre große Achse in x.
- **Cone:** Radius und halber Öffnungswinkel werden übernommen; ein Winkel außerhalb von (0, 90°) ist `Malformed`. Die Parameter der Surfaces von STEP werden nirgends gebraucht: Die PCurves passt der Import selbst an.
- **Degenerierter Torus:** Ohne `select_outer` ist er die Zitrone, die der Kernel mit negativem großem Radius schreibt.
- **B-Spline-Kurven:** Die Knoten werden mit ihren Vielfachheiten ausgeschrieben, dann gelten die Regeln der [NURBS](nurbs.md). Eine geschlossene Kurve in der ungeklemmten Form von STEP (n Kontrollpunkte, n + p + 1 Knoten, die letzten p Punkte wiederholen die ersten) wird periodisch: eine Periode der Knoten von k_p bis k_n und die n − p verschiedenen Punkte. Auf dem ersten Intervall liest der Kernel die Punkte −p bis 0, STEP die Punkte 0 bis p; der Punkt i des Kernels ist also der Punkt i + p von STEP. Geprüft wird, dass sich Punkte, Gewichte und Abstände der Knoten wirklich wiederholen; sonst `Unsupported`.

Nicht angewendet werden Platzierungen zwischen Darstellungen (Baugruppen). Eine Datei eines Teils hat ihre Solids in den Koordinaten des Teils. Eine Baugruppe kommt mit dem Import als Feature.

```
enum StepError
  Syntax(SyntaxError)              # Stelle in der Datei und was erwartet war
  Missing(u64 number)              # Verweis auf eine Instanz, die es nicht gibt
  Malformed(u64 number, String expected)
  Unsupported(u64 number, String entity)
  Units(String expected)
  NoSolid
  Nurbs(u64 number, NurbsError error)
  Import(ImportError error)
end
```

## Gemessen an der Library

Gelesen wurden die STEP-Dateien von 200 zufälligen Teilen der Library, die Onshape aus Sketch und Extrude gebaut hat. Davon sind 195 gültige Solids mit Volumen. Die übrigen fünf:

- **Vier B-Spline-Kurven, die nur angenähert auf ihren Flächen liegen.** Onshape schreibt Schnittkurven als B-Splines. Sie liegen 1–2 · 10⁻³ mm neben dem Cylinder, mehr als `MAX_LOCAL_TOL` (`OutOfTolerance`). Die [Geometrie](geometrie.md) sieht für solche Edges vor, die Kurve als Curve auf einer der beiden Surfaces neu zu definieren. Das ist Reparatur und noch nicht umgesetzt.
- **Ein Face mit einem gestuften, umlaufenden Loop auf einem Cylinder.** Es besteht die volle Prüfung, die Tessellierung meldet aber sich kreuzende Loops. Das ist ein Fehler der Tessellierung, kein Fehler des Imports.

Beim Lesen fiel außerdem auf, dass die Aufteilung eines Winkelbereichs in Viertel (die Spans von Circle, Ellipse und den periodischen Surfaces) einen Span ohne Länge erzeugte, wenn ein Ende des Bereichs um einige Rundungen neben einem Viertel lag. Daran scheiterte die Anpassung der PCurves. Behoben in der Geometrie: Ein Viertel, das innerhalb der Parameterauflösung auf einem Ende liegt, ist kein Span mehr.

## Offene Fragen

- Reparatur beim Import: Edges, deren Curve nicht auf ihren Surfaces liegt, als Curve auf einer Surface neu definieren ([Geometrie](geometrie.md)). Dazu kommen Knoten mit zu hoher Vielfachheit teilen oder entfernen ([NURBS](nurbs.md)) und Lücken zwischen Faces nähen ([Toleranzen](toleranzen.md)).
- PCurves auf NURBS-Flächen: Anpassung über die Projektion auf die Fläche, wie `pcurve_on` sie für analytische Flächen macht.
- Der Import als Feature mit Platzierungen von Baugruppen, und der Export.
