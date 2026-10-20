# Topologie

Die Topologie beschreibt, wie die Teile eines Modells zusammenhängen. Sie beschreibt nicht die Form. Die Form drückt sich durch die Geometrie aus.

## Hierarchie

```
Body
 └─ Lump
     └─ Shell
         └─ Face
             └─ Loop
                 └─ Coedge
                     └─ Edge
                         └─ Vertex
```

| Objekt | Bedeutung |
|---|---|
| Body | Das Objekt, mit dem der Anwender arbeitet. Besteht aus einem oder mehreren Lumps. |
| Lump | Ein zusammenhängendes Stück des Bodys. Hat genau eine äußere Shell und beliebig viele innere Shells (Hohlräume). |
| Shell | Eine zusammenhängende Menge von Faces. Geschlossen, wenn jede Edge genau zwei Coedges hat, sonst offen. |
| Face | Ein begrenztes Stück einer Fläche. Hat eine äußere und beliebig viele innere Loops (Löcher). |
| Loop | Ein geschlossener Rand eines Faces, gebildet aus einer Folge von Coedges. |
| Coedge | Eine Edge, wie sie in einem bestimmten Loop durchlaufen wird, inklusive Richtung. |
| Edge | Eine Kante. Wird von einer oder zwei Coedges verwendet. |
| Vertex | Ein Endpunkt einer Edge. |

## Zuordnung zur Geometrie

| Topologie | Geometrie |
|---|---|
| Face | Surface |
| Edge | Curve |
| Coedge | PCurve (Kurve im Parameterraum der Surface, optional) |
| Vertex | Point |

## Nur mannigfaltige Solids und Sheets

Der Kernel unterstützt nur mannigfaltige Topologie, das heißt keine Wire Bodies o.ä. Eine Edge wird von höchstens zwei Coedges verwendet. Es können nicht drei oder mehr Faces an eine Edge grenzen. Nicht-mannigfaltige Fälle (z. B. drei Faces an einer Edge), Wire Bodies und gemischte Bodies werden nicht unterstützt.

Body-Typen:

- Solid: alle Shells sind geschlossen, jede Edge hat genau zwei Coedges.
- Sheet: Shells sind offen, Rand-Edges haben genau eine Coedge.

Konvention für Sheets: Ein Sheet-Body hat einen Lump pro zusammenhängender Fläche. Jeder Lump hat genau eine offene Shell und keine inneren Shells.

## Beide Coedges einer Edge im selben Face

Die zwei Coedges einer Edge dürfen zum selben Face und sogar zum selben Loop gehören. Das passiert zum Beispiel, wenn eine Kurve in ein Face eingeprägt wird (Imprint) und mitten im Face endet. Die Edge liegt dann als Schlitz im Face, und der Loop läuft auf der einen Seite hin und auf der anderen zurück. Die Topologie bleibt mannigfaltig, weil die Edge genau zwei Coedges hat.

## Projektion ohne Imprint

Wird eine Kurve auf Faces projiziert, ohne sie einzuprägen, ist das Ergebnis ein `Curve`-Objekt und kein Body. Dadurch kommt der Kernel ohne Wire Bodies aus.

## Beispiele

Zum besseren Verständnis einige Beispiele verschiedener Topologien mit diversen Grundkörpern.

Periodische Flächen (Zylinder, Kegel, Kugel, Torus) werden ohne Naht-Edges modelliert (siehe [Keine Naht-Edges bei periodischen Flächen](#keine-naht-edges-bei-periodischen-flachen)).

Zur Kontrolle der Gültigkeit einer dient die Euler-Formel V − E + F = 2 − 2g. Dabei ist V die Anzahl der Vertices, E die Anzahl der Edges, F die Anzahl der Faces und g die Anzahl der Löcher, die durch den Körper hindurchgehen (Genus, z. B. 0 für Würfel und Zylinder, 1 für Torus). Die Formel gilt für eine geschlossene Shell, deren Faces jeweils genau einen Loop haben und keine Löcher besitzen. Das trifft auf den Würfel zu, nicht auf Körper mit Ring-Edges oder Faces ohne Loop.

### Würfel

```
1 Body
1 Lump
1 Shell
6 Faces    (je eine Plane)
6 Loops    (je Face einer, aus 4 Coedges)
24 Coedges (jede Edge hat 2)
12 Edges   (je eine Line)
8 Vertices
```

Keine Sonderfälle: Jede Edge trennt zwei verschiedene Faces und hat zwei Vertices. V − E + F = 8 − 12 + 6 = 2.

### Zylinder

```
1 Body
1 Lump
1 Shell
3 Faces    (Mantel: Cylinder, 2 Deckel: Plane)
4 Loops    (Mantel: 2, Deckel: je 1, jeder aus 1 Coedge)
4 Coedges
2 Edges    (2 Kreise, geschlossen, ohne Vertex)
0 Vertices
```

Keine künstliche Edge, dafür braucht man Edges ohne Vertex (Ring-Edges) und ein Face mit mehreren Loops, die nicht „äußerer Rand + Loch“ sind.

### Torus

```
1 Body
1 Lump
1 Shell
1 Face     (Torus)
0 Loops
0 Coedges
0 Edges
0 Vertices
```

Das Face hat keinen Rand.

### Kugel

```
1 Body
1 Lump
1 Shell
1 Face     (Sphere)
0 Loops
0 Coedges
0 Edges
0 Vertices
```

### Hohler Würfel

Ein Würfel mit einem würfelförmigen Hohlraum in der Mitte.

```
1 Body
1 Lump
2 Shells   (außen + innen, die innere begrenzt den Hohlraum)
12 Faces   (je Shell 6, jeweils eine Plane)
12 Loops   (je Face einer, aus 4 Coedges)
48 Coedges
24 Edges   (je Shell 12, jeweils eine Line)
16 Vertices
```

Der Hohlraum ist kein eigener Lump, sondern eine innere Shell desselben Lumps.

### Zylinder, von einem Zylinder zerteilt

Ein Zylinder mit Radius r wird von einem quer dazu liegenden, dickeren Zylinder mit Radius R > r abgezogen. Der dicke Zylinder trennt den dünnen in der Mitte vollständig durch. Es bleiben zwei Hälften übrig, deren Enden die hohle Form des dicken Zylinders haben.

```
1 Body
2 Lumps    (linke + rechte Hälfte)
2 Shells   (je Lump 1)
6 Faces    (je Hälfte: 1 Deckel als Plane, 1 Mantel als Cylinder, 1 Schnittfläche als Cylinder des dicken Zylinders)
8 Loops    (je Hälfte: Deckel 1, Mantel 2, Schnittfläche 1, jeder aus 1 Coedge)
8 Coedges
4 Edges    (je Hälfte: 1 Kreis am Deckel, 1 geschlossene Schnittkurve der beiden Zylinder, beide ohne Vertex)
0 Vertices
```

Ein Body kann also aus mehreren getrennten Lumps bestehen. Die Schnittkurve ist eine geschlossene Raumkurve ohne Ecken und daher eine Ring-Edge ohne Vertex.

## Keine Naht-Edges bei periodischen Flächen

Periodische Flächen werden ohne Naht-Edges modelliert. Die gespeicherte Topologie enthält nur echte Kanten. Daraus folgt:

- Edges ohne Vertex (Ring-Edges) sind erlaubt, z. B. die Kreise eines Zylinders.
- Faces ohne Loop sind erlaubt, z. B. bei Kugel und Torus.
- Ein Face kann mehrere Loops haben, die nicht „äußerer Rand + Loch“ sind, z. B. der Mantel eines Zylinders.


Begründung: Mit Naht sind die einfachen Algorithmen (Tessellierung, Punkt-im-Face-Test) leichter zu bauen, die schwierigen (Booleans, Verrundungen, Faces vereinfachen, Topological Naming) aber deutlich aufwendiger, weil sie Nähte überall erkennen und behandeln müssen. Beide Varianten können dieselben Körper darstellen, aber nur ohne Naht ist die Topologie eindeutig: Dieselbe Form ergibt immer dieselbe Topologie, unabhängig von der Parametrisierung. Die Sonderfälle periodischer Flächen werden einmal zentral gekapselt statt über alle Modellierungsoperationen verstreut.
