# Orientierte Geometrie

Name im Code: `OrientedGeometry`. Diese Schicht wertet Geometrie in der Orientierung der Topologie aus. Sie ist die einzige Stelle, die `facing` und `direction` auf Geometrie anwendet. Alle Schichten darüber fragen nach der orientierten Größe und bekommen das richtige Vorzeichen, ohne die Orientierung selbst anzuwenden. Sie kennt Topologie, Geometrie und Numerik; zur Einordnung siehe [Schichtenmodell](schichtenmodell.md#orientierte-geometrie).

## Regeln

1. **Keine Entscheidung mit Toleranz.** Die Schicht liefert Werte: Punkte, Tangenten, Normalen, Bereiche. Nie „gleich“, „konvex“ oder „innen“. Solche Entscheidungen gehören in die [Face-Algorithmen](face-algorithmen.md).
2. **Kein Zustand.** Die Methoden hängen als [Extensions](pseudocode.md#extensions) an den [Handles](topologie.md#handles) der Topologie, die nichts speichern. Was teuer ist (`uv_box` läuft über alle Lanes eines Face), berechnet der Aufrufer einmal und hält es selbst.
3. **Die Vorzeichenregel steht einmal hier**, in der Tabelle unten, und nirgends sonst.

## Methoden

`t` ist überall der Parameter der Curve der Edge, der auch für die PCurve gilt (siehe [Parametrisierung der PCurve](geometrie.md#parametrisierung-der-pcurve)).

```
extension FaceRef
  def normal(Vec2 uv) -> Vec3
    # Normale des Face, zeigt aus dem Material heraus, bei Sheets zur Vorderseite: die Normale der Surface, bei Inward negiert
  end

  def point(Vec2 uv) -> Vec3
    # surface.eval(uv), ohne Orientierung
  end

  def uv_box -> Box2
    # (u, v)-Bereich des Face: Vereinigung der Boxen der PCurves seiner Lanes über ihre Bereiche [t0, t1], entrollt
    # (siehe Periodische Flächen in der Geometrie). Ohne Loop der Definitionsbereich der Surface. Für SearchRegion und Tessellierung.
  end

  def spec_uv_tangent(LaneSpec lane, f64 t) -> Vec2
    # Wie LaneRef.uv_tangent für eine Lane, die erst noch in dieses Face eingefügt wird: mit lane.direction, lane.pcurve und dem
    # facing dieses Face. Für den Punkt-im-Face-Test gegen Loops, die es noch nicht gibt (classify_against der Face-Algorithmen).
  end
end

extension FaceSpecRef
  # Dieselben Methoden für ein geplantes Face (siehe Geplante Faces in der Topologie), mit surface und facing des FaceSpec:
  # normal, point, uv_box (über die PCurves seiner LaneSpecs) und spec_uv_tangent, das hier auch für die eigenen Lanes gilt.
  def normal(Vec2 uv) -> Vec3
  def point(Vec2 uv) -> Vec3
  def uv_box -> Box2
  def spec_uv_tangent(LaneSpec lane, f64 t) -> Vec2
end

extension LaneRef
  def tangent(f64 t) -> Vec3
    # Tangente der Curve in Laufrichtung der Lane: curve.derivatives(t, 1).at(1), bei Against negiert
  end

  def uv_tangent(f64 t) -> Vec2
    # Tangente der PCurve so, dass das Face in (u, v) links liegt: pcurve.derivatives(t, 1).at(1), bei Against negiert, bei Inward noch einmal
  end

  def inward(f64 t) -> Vec3
    # Richtung ins Face hinein, in der Fläche senkrecht zur Lane: normal × tangent, mit der Normale des Face bei pcurve(t).
    # Links der Tangente, gesehen aus Richtung der Normale, ist Normale × Tangente, und links liegt das Face.
  end

  def normal_curvature(f64 t) -> f64?
    # Normalkrümmung der Surface des Face bei pcurve(t) in Richtung der Lane, bezogen auf die Normale des Face:
    # surface.derivatives(uv, 2).fundamental_forms.normal_curvature(pcurve′(t)), bei Inward negiert. Positiv, wo sich die Fläche
    # zur Normale des Face hin krümmt; eine Kugel mit Radius r und nach außen gerichteter Normale hat −1/r. Unabhängig von direction,
    # weil die Normalkrümmung quadratisch in der Richtung ist. Leer, wo die Fundamentalformen leer sind (an einem Pol). Für Verrundungen.
  end

  def start_point -> Point
    # Anfang in Laufrichtung: bei Along curve(t0), bei Against curve(t1)
  end

  def end_point -> Point
    # Ende in Laufrichtung: bei Along curve(t1), bei Against curve(t0)
  end
end

extension EdgeRef
  def point(f64 t) -> Point
    # curve(t)
  end

  def tangent(f64 t) -> Vec3
    # curve.derivatives(t, 1).at(1), in Richtung der Edge, also steigender Parameter, ohne Orientierung
  end
end

extension VertexRef
  def point -> Point
end
```

## Vorzeichen

`spec_uv_tangent` folgt der Spalte `uv_tangent`, mit dem `facing` des Face und der `direction` der `LaneSpec`.

| `facing` | `direction` | `tangent` | `normal` | `uv_tangent` | `normal_curvature` |
|---|---|---|---|---|---|
| `Outward` | `Along` | +curve′ | +Normale der Surface | +pcurve′ | +κ_n der Surface |
| `Outward` | `Against` | −curve′ | +Normale der Surface | −pcurve′ | +κ_n der Surface |
| `Inward` | `Along` | +curve′ | −Normale der Surface | −pcurve′ | −κ_n der Surface |
| `Inward` | `Against` | −curve′ | −Normale der Surface | +pcurve′ | −κ_n der Surface |

κ_n ist die Normalkrümmung bezogen auf die Normale der Surface, S_u × S_v. Sie folgt der Normale: Wird die Normale umgedreht, wechselt sie das Vorzeichen, die Laufrichtung ändert sie nicht.

Warum `uv_tangent` bei `Inward` noch einmal negiert wird: Die Normale der Surface ist ∂u × ∂v. Schaut man aus ihrer Richtung auf die Fläche, erscheint die (u, v)-Ebene in gewöhnlicher Orientierung, und links auf der Fläche ist links in (u, v). Bei `Inward` ist die Normale des Face die Gegenrichtung, man schaut von der anderen Seite, und links und rechts tauschen (siehe [Umdrehen einer Shell](topologie.md#umdrehen-einer-shell)). Damit „das Face liegt links der Lane“ auch in (u, v) gilt, wird die Laufrichtung dort umgekehrt. Der [Punkt-im-Face-Test](face-algorithmen.md#punkt-im-face) verlässt sich darauf und braucht `facing` nicht zu kennen.

## Was nicht hierher gehört

| Was | Wohin | Warum |
|---|---|---|
| `LaneRef.start_vertex`, `end_vertex`, `partner`, `next`, `previous` | [Topologie](topologie.md#handles) | kombinatorisch: Verweisen folgen und `direction` lesen, ohne Geometrie auszuwerten |
| Konvexität einer Edge (konvex, konkav, tangential aus den Normalen beider Faces und `inward`) | Face-Algorithmen | entscheidet mit der Winkelauflösung, wenn die Edge nicht als glatt gespeichert ist |
| Bounding Box im Raum, Massen, Tessellierung | Auswertung | zusammengesetzte Auswertungen, nicht ein Vorzeichen |

## Bedarf an die Geometrie

Alles, was die orientierte Geometrie von der [Geometrie](geometrie.md#darstellung) braucht, steht in deren Traits: `Surface.normal` (an Polen als Grenzwert) für `FaceRef.normal` und `LaneRef.inward`, `Curve.derivatives` für `tangent`, `PCurve.derivatives` für `uv_tangent`, `PCurve.box` für `uv_box` und `Surface.derivatives` bis zur Ordnung 2 mit `SurfaceDerivatives.fundamental_forms` für `normal_curvature`.

## Offene Fragen

- Ob `uv_box` an einem Face gecacht wird; das ist die offene Frage zu abgeleiteten Daten pro Face im [Schichtenmodell](schichtenmodell.md#offene-fragen).
