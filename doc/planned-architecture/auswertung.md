# Auswertung

Name im Code: `Analysis`. Alles, was eine World nur liest und nichts verändert: Tessellierung, Bounding Boxes, Massen, Abstände und die vollständige Prüfung `deep_check`. Die Schicht kennt die [Face-Algorithmen](face-algorithmen.md) und alles darunter; zur Einordnung siehe [Schichtenmodell](schichtenmodell.md#auswertung). Threads nach dem Muster der [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit): pro Face parallel, Ergebnisse in fester Reihenfolge zusammengesetzt.

Die Auswertung ist mit der Feature-Schicht die öffentliche Schnittstelle des Kernels. Sie nimmt Namen und gibt Namen und Zahlen zurück, nie IDs und nie Geometrie-Typen (siehe [IDs bleiben im Kernel](topologie.md#zugriff) und [Differentialdaten statt Typen](#differentialdaten-statt-typen)).

## Tessellierung

### Inkrementell

Nach jedem Feature und bei der Vorschau pro Bild braucht die Anzeige neue Netze. Alle Faces neu zu tessellieren kostet bei 20.000 Faces Sekunden. [`Arena.diff`](arena.md#vergleichen) sagt aber, welche Faces sich geändert haben, und ein unverändertes Face hat ein unverändertes Netz.

```
class Tessellation
  PersistentMap<FaceId, Shared<FaceMesh>> faces   # Ein Netz pro lebendem Face der World
  MeshQuality quality

  def new(World world, MeshQuality quality) -> Tessellation
    # Alle Faces der World, parallel pro Face, in fester Reihenfolge eingetragen
  end

  def updated(World old, World new, MeshQuality quality) -> Tessellation
    # self gehört zu old. Nur die Faces, die diff als neu oder geändert meldet, werden tesselliert, gelöschte fallen weg,
    # alle anderen teilen ihr Netz mit self. O(Änderungen), wie das Benennen.
  end
end

value class MeshQuality
  f64 chord       # Größte Abweichung des Netzes von der Fläche und der Polylinien von den Kurven, in mm
  f64 angle       # Größter Winkel zwischen den Normalen benachbarter Punkte, in rad
end
```

Die Qualität ist ein Parameter der Anwendung (Anzeige, Export), keine Konstante des Kernels: Die Anwendung rechnet `chord` aus der Ansicht, etwa ein halbes Pixel in Modell-Einheiten, und hält eine `Tessellation` pro Stufe, die sie braucht (Übersicht, Detail). Wer eine `Tessellation` hält, entscheidet die Anwendung; sie liegt neben dem Zustand, nicht in ihm, weil der Zustand zur Feature-Schicht gehört und die Auswertung darunter.

### Das Netz

```
class FaceMesh
  Name face
  Vec3 points[]           # Eckpunkte aller Dreiecke, jeder einmal (Vertex-Buffer)
  Vec3 normals[]          # Normale der Fläche je Punkt, aus FaceRef.normal, zeigt aus dem Material
  Vec2 uvs[]              # (u, v) je Punkt, entrollt, für Picken und Rückfragen an den Kernel
  u32 triangles[]         # Indizes in points, je drei ein Dreieck, gegen den Uhrzeigersinn von außen gesehen (Index-Buffer)
  MeshEdge edges[]        # Der Rand des Face, eine Polylinie pro Lane
  MeshVertex vertices[]   # Die Ecken des Face
end

class MeshEdge
  Name edge
  u32 indices[]           # Punkte des Netzes auf der Lane, in Laufrichtung der Lane; aufeinanderfolgende bilden die Segmente
  Vec3 tangents[]         # Einheitstangente der Curve je Punkt, in Laufrichtung der Lane
  Vec3 curvatures[]       # Krümmungsvektor je Punkt: zeigt zum Krümmungsmittelpunkt, Länge 1/r. Null auf einer Geraden.
end

class MeshVertex
  Name vertex
  u32 index               # Der Punkt des Netzes an seiner Stelle
end
```

Die Indizes sind lokal zum Netz eines Face. Zwei Faces an einer Edge haben beide eine `MeshEdge` für sie, mit eigenen Punkten an denselben Stellen im Raum (innerhalb der Toleranz der Edge) und in entgegengesetzter Richtung; die Anwendung zeichnet eine Kante über ihren Namen nur einmal. Ein Netz pro Face statt eines Netzes pro Body, damit `updated` ein Face für sich austauschen kann und eine scharfe Kante auf jeder Seite ihre eigene Normale hat.

Das Netz trägt die Namen von Face, Edges und Vertices direkt; sie sind Attribute der Topologie (siehe [Namen an den Objekten](naming.md#namen-an-den-objekten)). Die Anwendung pickt ein Dreieck und hat den Namen des Face und über `uvs` den Punkt auf der Fläche; sie pickt eine Polylinie und hat die Edge. Zurück zum Kernel geht `(Name face, Vec2 uv)`, der Kernel rechnet damit exakt.

### Tessellierung eines Face

1. Die PCurves der Lanes werden im entrollten (u, v)-Bereich des Face (`uv_box`) zu Polylinien abgetastet: Punkte so dicht, dass die Sehne der Curve im Raum höchstens `chord` von ihr abweicht und die Tangenten benachbarter Punkte höchstens `angle` auseinander liegen. Vertices sind immer Punkte.
2. Die Kette jedes Loops ergibt ein Polygon, die Polygone eine Fläche mit Löchern (siehe [Periodische Flächen](geometrie.md#periodische-flachen)). Ein Loop mit Windungszahl ≠ 0 (die Kreise eines Zylindermantels) ist in der Ebene offen; die Tessellierung schließt ihn nur im Netz durch Segmente an einer Periodengrenze. Die Punkte dort kommen zweimal vor, einmal je Seite, an derselben Stelle im Raum. Der Topologie bleibt die Naht erspart.
3. Triangulierung der Fläche im Parameterraum (Delaunay mit den Polygonen als Zwang), dann Verfeinerung: Dreiecke, deren Abbildung auf die Surface mehr als `chord` abweicht oder deren Normalen mehr als `angle` auseinander liegen, werden geteilt, in fester Reihenfolge (das längste zuerst, bei Gleichstand das mit dem kleineren Index), damit das Netz deterministisch ist.
4. Jeder Punkt bekommt `FaceRef.point(uv)` und `FaceRef.normal(uv)`, jede Lane ihre `MeshEdge` mit Tangente und Krümmung aus den Ableitungen der Curve, in Laufrichtung der Lane: T = c′/|c′|, κN = (c″ − (c″·T) T)/|c′|², bei `Against` die Tangente negiert.

### Differentialdaten statt Typen

Beim Hineinzoomen zeigt ein Netz seine Segmente: Eine Kreis-Edge ist ein Polygon, die Silhouette eines Zylinders eckig. Normalen helfen dagegen nicht, sie glätten die Beleuchtung, nicht die Form. Zwei Wege wären, die exakten Kurven und Flächen der UI zu geben oder bei jedem Zoom den Kernel zu fragen. Der erste scheidet aus: Eine UI, die `Curve` und `Surface` kennt, muss jeden Typ des Kernels kennen, und über eine Prozessgrenze (JSON) wird daraus ein eigenes Format. Der zweite bleibt als Rückfall (`edge_polyline`).

Stattdessen trägt das Netz an jedem Punkt Zahlen, die für jeden Typ dasselbe bedeuten, und der Renderer verfeinert damit selbst, nach einer Regel, die Teil der Schnittstelle ist, damit beide Seiten einer Edge dasselbe tun:

1. **Kante.** Ein Segment zwischen den Punkten i und i + 1 mit Positionen P₀, P₁, Tangenten T₀, T₁ und Krümmungen K₀, K₁ ist ein quintisches Hermite-Stück mit den Ableitungen T₀·L, T₁·L und den zweiten Ableitungen K₀·L², K₁·L², L = |P₁ − P₀|. Es trifft an beiden Enden Lage, Tangente und Krümmung. Ein Kreis aus acht Segmenten weicht so um weniger als 10⁻⁴ r vom Kreis ab, bei jedem Zoom unsichtbar; das Grundnetz war ohnehin nur auf `chord` genau. Beide Faces einer Edge haben dieselben Tangenten und Krümmungen, denn sie stammen aus derselben Curve.
2. **Rand nachziehen.** Ein neuer Punkt auf einem Rand-Segment (i, i + 1) teilt das eine Dreieck, das dieses Segment als Seite hat, in zwei: neuer Punkt und gegenüberliegende Ecke. Normale des neuen Punkts: zwischen den Endnormalen interpoliert und normiert (bei einem Kreis auf einem Zylinder genau die radiale Richtung), (u, v) linear. Kein Riss, weil das Segment innerhalb des Face zu genau einem Dreieck gehört und das Nachbar-Face dieselbe Teilung macht.
3. **Inneres.** Für Silhouetten reichen Positionen und Normalen für PN-Dreiecke (ein gekrümmtes Dreieck aus drei Punkten und drei Normalen, im Tessellation-Shader der Grafikkarte). Oder die Anwendung hält eine `Tessellation` mit feinerer Qualität für die Faces nahe der Kamera.

Verworfen:

- **`Curve` und `Surface` im Netz**, damit der Renderer exakt verfeinert: zwingt die UI, jeden Geometrie-Typ zu kennen, und macht aus der Schnittstelle ein Geometrie-Dateiformat.
- **Normalen zum Biegen der Kanten:** Eine Normale ändert die Helligkeit eines Dreiecks, nicht seine Lage; eine Linie hat keine.
- **Nur die Krümmung als Zahl:** Für einen Kreis braucht man auch die Ebene und die Richtung zum Mittelpunkt; der Krümmungsvektor trägt beides.

### Polylinie auf Anfrage

```
def edge_polyline(World world, Name edge, f64 chord) -> Vec3[]
  # Punkte auf der Curve der Edge zwischen t0 und t1, so dicht, dass die Sehnen höchstens chord abweichen. Deterministisch.
  # Für Anwendungen, die bei extremem Zoom lieber den Kernel fragen als selbst zu verfeinern.
end
```

## Bounding Boxes

Das [Naming](naming.md#koordinatensystem-der-lage) braucht eine Box pro Face, Edge und Vertex, die bitgenau reproduzierbar und billig ist und nicht eng sein muss, im Koordinatensystem der Lage. Auch `SearchRegion.space` der [geometrischen Algorithmen](geometrische-algorithmen.md#suchbereich-und-hinweise) braucht Boxen.

```
extension FaceRef
  def box(Transform frame) -> Box3
    # Konservative Box des Face in frame: Surface.box über uv_box des Face, deren acht Ecken mit frame transformiert und umschlossen.
    # Die Box umfasst das Stück der Surface über dem ganzen (u, v)-Rechteck, also mehr als das Face. Das ist erlaubt (nicht eng),
    # und deterministisch, weil Surface.box aus festen Daten rechnet.
  end
end

extension EdgeRef
  def box(Transform frame) -> Box3
    # Ebenso aus Curve.box über [t0, t1]
  end
end

extension VertexRef
  def box(Transform frame) -> Box3
    # Der transformierte Point, als Box ohne Ausdehnung
  end
end

extension BodyRef
  def box(Transform frame) -> Box3
    # Vereinigung der Boxen seiner Faces
  end
end
```

`Surface.box(Box2 region)` und `Curve.box(f64 t0, f64 t1)` liefert die [Geometrie](geometrie.md#offene-fragen): bei analytischen Typen aus den Extremen (die Pole und Scheitel einer Kugel innerhalb des Bereichs), bei NURBS aus den Kontrollpunkten der Bernstein-Form der Stücke, die der Bereich berührt (konvexe Hülle, siehe [Box der NURBS](nurbs.md#box)), bei prozeduralen Typen aus dem Fit bzw. der Basis. Keine Abtastung, keine Konstante: Die Box hängt nur von den gespeicherten Daten ab.

## Massen

```
class MassProperties
  f64 volume
  Vec3 centroid
  Mat3 inertia            # Trägheitstensor um den Schwerpunkt, Dichte 1
end

extension BodyRef
  def mass_properties(f64 target) -> Result<MassProperties, SolveError>
    # Nur für Solids. Oberflächenintegrale über den Divergenzsatz, Face für Face: Auf den Dreiecken der Triangulierung des Face
    # im (u, v)-Raum (Schritt 3 der Tessellierung, ohne die Verfeinerung nach chord) wird mit Gauß-Quadratur über die exakte Surface
    # integriert (Quadrature.integrate_triangle der Numerik), nicht über die flachen Dreiecke; Dreiecke werden geteilt, bis ihr
    # Fehlerbeitrag unter ihrem Anteil an target liegt. Die Summe über die Faces in fester Reihenfolge der FaceIds.
  end

  def area(f64 target) -> Result<f64, SolveError>
    # Oberfläche, für Sheets und Solids, ebenso
  end
end
```

Ebene Faces lassen sich exakt integrieren; das ist eine spätere Abkürzung, die das Ergebnis innerhalb von `target` nicht ändert.

## Abstände

Skizze, noch nicht ausgearbeitet: kürzester Abstand zwischen zwei Bodies, einem Punkt und einem Body, und ob zwei Bodies sich durchdringen. Über Bounding Boxes der Faces vorsortiert, dann Projektionen und Schnitte der geometrischen Algorithmen auf den Kandidatenpaaren, beschnitten mit `classify` der Face-Algorithmen.

## Prüfung

```
def deep_check(World world, BodyId? body) -> CheckFailure?
  # Die vollständige Prüfung eines Bodys oder der ganzen World: check_topology (Topologie), check_geometry (geometrische Algorithmen,
  # mit der Kette der PCurves jedes Loops), die Mindestgröße von Edges und Faces (Toleranzmodell), die Kontakt-Edges der Blend-Faces
  # (Topologie) und die vollständige Euler-Poincaré-Formel jeder Shell über Shell.genus (Topologie). Alle Verstöße, nicht nur der erste.
  # Siehe Prüfung im Schichtenmodell und CheckError im Verzeichnis der Fehler.
end
```

Die Mindestgröße eines Face ([Toleranzmodell](toleranzen.md#mindestgrosse-fur-features)) wird an zwei Maßen geprüft, beide im Raum gemessen:

- **Breite** (`FaceTooNarrow`): die größte einbeschriebene Breite, also der doppelte größte Abstand, den ein Punkt des Face von seinem Rand hat. Ein Streifen, der schmaler ist als die Mindestgröße, fällt durch; ein Face, das an einem Vertex spitz zuläuft (ein Dreieck, das Ende eines Blends an einer Kugel-Ecke oder an einem Auslauf), nicht, denn jedes Face ist an einem Vertex schmal.
- **Taille** (`Waist`): zwei Edges desselben Face, die keinen Vertex teilen, kommen sich näher als die Mindestgröße. Das fängt Faces, die in der Mitte eingeschnürt sind, aber an beiden Enden breit, z. B. den Blend über den Grat zweier Rohre mit fast gleichen Radien (siehe [D im Blend](blend.md#d-prufen)).

## Offene Fragen

- Abstände sind nur skizziert.
- Wie die einbeschriebene Breite und die Taille berechnet werden: z. B. über die Tessellierung (größter Abstand eines Netzpunkts vom Rand) bzw. über die paarweisen Abstände der Edges eines Face, mit Bounding Boxes vorsortiert.
- Wie ein `Name` über eine Prozessgrenze reist (JSON): als lesbarer Text aus `to_text` oder als Index in eine Knotentabelle je Zustand. Gehört zur Schnittstelle, nicht zur Auswertung.
- Ob die Anwendung Punkte zweier Faces an einer gemeinsamen Edge verschweißt (ein Punkt statt zwei) oder getrennt lässt; das Netz lässt beides zu.
- Die Ordnung der Gauß-Regel auf Dreiecken (siehe [Offene Fragen der Numerik](numerik.md#offene-fragen)).
