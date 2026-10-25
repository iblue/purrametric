# Boolean

Vereinigung, Differenz und Schnitt von Bodies. Der Boolean ist die Operation, auf der die meisten Features aufbauen (Extrude „mit Body vereinigen“, Cut, Split Body, später Trim mit Sheets), und das numerisch anspruchsvollste Stück des Kernels. Dieses Dokument beschreibt das Gerüst: Phasen, Datenfluss, die Methoden der Topologie, die er braucht, Namen und Fehler. Die einzelnen Phasen werden nacheinander ausgearbeitet (siehe [Offene Fragen](#offene-fragen)).

```
enum BoolOp
  Unite       # Ziel ∪ Werkzeuge
  Subtract    # Ziel ∖ Werkzeuge
  Intersect   # Ziel ∩ Werkzeuge
end

extension World
  def boolean!(BodyId target, BodyId tools[], BoolOp op) -> Result<BodyId[], BooleanError>
    # Operanden sind Solids in derselben World. Ergebnis sind die Bodies, die übrig bleiben: einer, mehrere (ein Subtract kann ein
    # Teil in Stücke schneiden) oder keiner (alles weggeschnitten). Das Ziel behält seine ID und seinen Namen, wenn ein Stück übrig
    # bleibt; die Werkzeuge werden verbraucht. Phasen siehe unten.
  end
end
```

Operanden sind zunächst Solids. Sheets als Werkzeug (Trim, Split Body, End Condition „Up to Face“) folgen auf demselben Gerüst; die Phasen ändern sich dafür nicht, nur die Auswahl in Phase 6. Der erste Verwender mit einem Sheet als Werkzeug ist der [Blend](blend.md#c-anheften), der seine Blend-Flächen mit den Phasen 1 bis 7 und einer eigenen, kombinatorischen Auswahl anheftet.

## Phasen

Das Gerüst ist das klassische. Weil beide Operanden in derselben [World](topologie.md#world) liegen, wird nichts kopiert: Schnittkurven werden einmal als Edges angelegt und tragen Lanes beider Seiten, und Faces des Werkzeugs wandern durch Umhängen ins Ergebnis.

| Phase | Was | Schicht | Parallel |
|---|---|---|---|
| 1 Vorsortieren | Kandidatenpaare von Faces über Bounding Boxes und einen räumlichen Index | Auswertung | lesend |
| 2 Schneiden | jedes Kandidatenpaar genau einmal schneiden, Ergebnis in die Tabelle der Operation | Face-Algorithmen | lesend, Ergebnisse in fester Reihenfolge |
| 3 Vertices gruppieren | zusammenfallende Punkte als Gruppen entscheiden, Toleranzen wachsen lassen | Operation | sequentiell |
| 4 Einprägen | Edges und Faces beider Operanden entlang der Schnitte teilen | Topologie-Methoden | sequentiell, ein Schreiber |
| 5 Klassifizieren | jedes Face-Stück innen, außen oder aufliegend bezüglich des anderen Bodys | Face-Algorithmen, Operation | lesend, dann Weitergabe |
| 6 Zusammenbauen | Stücke nach `op` auswählen, Shells und Bodies neu zusammensetzen, Rest löschen | Topologie-Methoden | sequentiell |
| 7 Prüfen | `check_topology` | Topologie | |

### 1 Vorsortieren

Für jedes Face beider Operanden die Bounding Box aus der [Auswertung](auswertung.md#bounding-boxes), die Boxen des kleineren Operanden in einen räumlichen Index (BVH), die des größeren dagegen angefragt. Kandidat ist jedes Paar (Face des Ziels, Face eines Werkzeugs), dessen Boxen, um die größere der beiden Toleranzen erweitert, sich überlappen. O(n log n) statt n². Die Paare werden in fester Reihenfolge (nach IDs) in eine Liste geschrieben, damit Phase 2 deterministisch parallel laufen kann.

### 2 Schneiden

```
class IntersectionTable
  # Alle Schnitte dieser Operation, jedes Face-Paar genau einmal: die Antwort auf "Jede Frage nur einmal stellen" (Toleranzmodell)
  (FaceId, FaceId) pairs[]
  FaceIntersection results[]     # Ein Eintrag pro Paar, in derselben Reihenfolge; leer, wenn die Faces sich nicht treffen

  def get(FaceId a, FaceId b) -> &FaceIntersection?
end
```

Für jedes Kandidatenpaar `FaceRef.intersect` der [Face-Algorithmen](face-algorithmen.md#schnitt-zweier-faces): die Stücke der Schnittkurve, die in beiden Faces liegen, mit Curve und beiden PCurves im gleichen Parameter, dazu isolierte Berührpunkte und aufliegende Gebiete. Die Paare werden parallel abgearbeitet, jedes Ergebnis landet in seinem Platz (siehe [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit)). Alle folgenden Phasen lesen nur aus der Tabelle; kein Schnitt wird zweimal gerechnet, also widersprechen sich zwei Teile des Algorithmus nie.

### 3 Vertices gruppieren

Die Enden der Schnittstücke sind Kandidaten für Vertices. Viele fallen zusammen: Das Ende eines Stücks auf Face A liegt auf einer Edge von A und zugleich auf dem Ende eines Stücks auf dem Nachbarface, oder auf einem vorhandenen Vertex. Entschieden wird nicht paarweise, sondern in Gruppen ([Gruppen gemeinsam entscheiden](toleranzen.md#gruppen-gemeinsam-entscheiden)): Alle Kandidaten und vorhandenen Vertices, die paarweise näher als ihre Toleranzen liegen, bilden Zusammenhangskomponenten; jede Komponente wird ein Vertex, dessen Toleranz alle Mitglieder umfasst. Überschreitet sie die Obergrenze, schlägt der Boolean mit `ToleranceExceeded` fehl, statt das Modell aufzuweichen. Ebenso werden Schnittstücke, die innerhalb der Toleranz auf vorhandenen Edges liegen, diesen zugeordnet statt neue Edges zu werden. Ausgearbeitet wird diese Phase zuerst (siehe Offene Fragen), weil hier die Toleranzentscheidungen liegen.

### 4 Einprägen

Mit den Gruppen aus Phase 3 werden beide Operanden geteilt:

1. Vorhandene Edges an den Gruppen, die auf ihnen liegen, mit `split_edge!` teilen.
2. Die Schnittstücke als Edges anlegen (`add_edge!`), mit den Vertices der Gruppen und der Toleranz aus Phase 3; jede bekommt in Phase 6 Lanes von beiden Seiten.
3. Jedes Face, durch das Schnittstücke laufen, entlang der Ketten teilen: eine Kette von Rand zu Rand mit `split_face!`, eine geschlossene Kette im Inneren mit `cut_hole!`, eine Kette von einem Loop zu einem anderen mit `join_loops!`. Welche inneren Loops in welches Stück fallen, entscheidet der Boolean mit `classify` der Face-Algorithmen und gibt es den Methoden mit.

Danach liegt jedes Face-Stück ganz innerhalb oder ganz außerhalb des anderen Bodys oder ganz auf ihm. Alle Stücke tragen den Namen des Originals (siehe [Namen an den Objekten](naming.md#namen-an-den-objekten)); unterschieden werden sie am Ende des Features.

### 5 Klassifizieren

Jedes Face-Stück des Ziels wird gegen das Werkzeug klassifiziert und umgekehrt: `Inside`, `Outside` oder `On` (aufliegend, mit `Same` oder `Opposite` Orientierung). Nicht jedes Stück einzeln: Die eingeprägten Shells zerfallen entlang der Schnitt-Edges in Gebiete, innerhalb eines Gebiets haben alle Stücke dieselbe Klasse. Pro Gebiet wird ein Stück an einem inneren Punkt mit `BodyRef.classify` ([Punkt im Body](face-algorithmen.md#punkt-im-body)) geprüft, die Klasse über die alten Edges an die Nachbarn weitergegeben, und an einer Schnitt-Edge wechselt sie zum Nachbarn auf der anderen Seite. Aufliegende Gebiete werden an ihrem Rand erkannt (die Tabelle aus Phase 2 kennt sie) und nach Orientierung behandelt.

### 6 Zusammenbauen

| `op` | Vom Ziel | Vom Werkzeug | Aufliegend, gleichläufig | Aufliegend, gegenläufig |
|---|---|---|---|---|
| `Unite` | `Outside` | `Outside` | einmal behalten | weg |
| `Subtract` | `Outside` | `Inside`, Shell umgedreht | weg | einmal behalten (Ziel) |
| `Intersect` | `Inside` | `Inside` | einmal behalten | weg |

Die gewählten Faces des Werkzeugs wandern mit `move_face!` in Shells des Ziels, Werkzeug-Stücke für `Subtract` werden vorher mit `reverse_shell!` umgedreht (sie begrenzen danach Leerraum statt Material). Dann `regroup_shells!`: Die Shells des Ergebnisses ergeben sich aus dem Zusammenhang der Faces über ihre Edges, die Schnitt-Edges haben jetzt je eine Lane von beiden Seiten. Welche Shell äußere Shell welches Bodys ist und welche ein Hohlraum, entscheidet der Boolean geometrisch (Punkt im Body, Volumen mit Vorzeichen aus der Auswertung) und ordnet die Shells mit `add_body!` und `move_shell!`; die nicht gewählten Faces werden mit `remove_face!` gelöscht, leere Bodies mit `remove_body!`. Das Ziel behält seine ID, wenn es ein Stück gibt, das Faces des Ziels enthält; weitere Stücke sind neue Bodies.

### 7 Prüfen

`check_topology` nach der Operation (während der Entwicklung vollständig, siehe [Invarianten](topologie.md#invarianten)). Ein Ergebnis mit einer Edge mit drei Lanes ist kein Bug der Prüfung, sondern wird in Phase 6 erkannt und als `NotManifold` gemeldet.

## Topologie-Methoden

Der Boolean braucht Methoden der World, die es bisher nicht gibt. Sie sind in der [Topologie](topologie.md#world) definiert und kombinatorisch: Was eine geometrische Entscheidung braucht (welche inneren Loops in welches Stück fallen, welche Shell die äußere ist, welche Toleranz ein verschmolzener Vertex braucht), gibt der Boolean als Parameter mit.

| Methode | Phase |
|---|---|
| `split_edge!`, `split_face!`, `cut_hole!`, `join_loops!` | 4 |
| `merge_vertices!`, `VertexMut.set_tol!`, `EdgeMut.set_tol!` | 3 |
| `move_face!`, `regroup_shells!`, `remove_face!`, `reverse_shell!`, `move_shell!`, `add_body!`, `remove_body!` | 6 |

## Namen

Der Boolean erzeugt keine Faces, nur Stücke; alle Stücke tragen den Namen ihres Originals (siehe [Vergabe durch die Features](naming.md#vergabe-durch-die-features)). Neu sind Edges (die Schnittkurven) und Vertices; sie bekommen ihre Namen am Ende des Features aus den Faces, an denen sie liegen. Der Boolean braucht deshalb keinen Namens-Callback.

## Fehler

```
enum BooleanError
  OpenOperand(BodyId body)                    # Ein Operand ist ein Solid mit offener Shell
  ToleranceExceeded(VertexId vertices[], f64 needed)   # Eine Gruppe in Phase 3 bräuchte eine Toleranz über der Obergrenze
  NotManifold(EdgeId edges[])                 # Das Ergebnis hätte Edges mit drei Lanes, z. B. aufliegende Faces, die sich nicht auflösen lassen
  IntersectionFailed(FaceId a, FaceId b)      # Der Schnitt eines Face-Paars konvergiert nicht
end
```

Alle vier sind Scheitern, keine Bugs: Sie hängen vom Modell ab. Das Feature übersetzt die IDs in Namen (siehe [Fehler](fehler.md#ungultige-operationen)). Ein leeres Ergebnis ist kein Fehler.

## Offene Fragen

- **Phase 3 und 4** zuerst: die Regeln für Gruppen (welche Abstände zählen, wie Edges und Vertices beider Operanden einbezogen werden, wie die Toleranz der Gruppe berechnet wird), die Zuordnung eines Schnittstücks zu einer vorhandenen Edge, auf der es innerhalb der Toleranz liegt (eine Entscheidung über Kurven, nicht über Punkte; der [Blend](blend.md#c-anheften) braucht sie in C3 für Kontaktkurven, die auf vorhandenen Kanten liegen), das Einprägen mit den Sonderfällen (Kette endet auf einem Vertex, auf einer Edge, im Inneren eines Face bei einem Berührpunkt).
- **Aufliegende Faces** (Phase 2, 5, 6): Erkennen über die Gebiete der `SurfaceIntersection`, Abbildung zwischen den Parameterräumen, Auflösen zu einem Face.
- **Phase 5**: Wahl des Prüfpunkts je Gebiet, Behandlung von Gebieten ohne Schnitt-Edge (ein Werkzeug ganz im Ziel: alle Faces des Werkzeugs sind ein Gebiet).
- **Sheets als Werkzeug** und als Ziel (Trim, Split).
- **Leistung**: Kosten pro Phase an der realistischen World, insbesondere Phase 1 und 2 bei 20.000 × 20.000 Faces; ob die Tabelle aus Phase 2 zwischen Vorschau-Bildern wiederverwendet werden kann, wenn sich nur ein Operand bewegt.
- **Mehrere Werkzeuge**: nacheinander oder gemeinsam in einer Tabelle.
