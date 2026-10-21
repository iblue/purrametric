# Pseudocode

Die Architektur legt sich nicht auf eine Programmiersprache fest. Klassen und Algorithmen werden in Pseudocode beschrieben. Die Typen lehnen sich an Rust an.

## Klassen und Methoden

```
class Something
  # Definition der Attribute
  # Großbuchstabe am Anfang: Klasse, Kleinbuchstabe am Anfang: intrinsischer Datentyp (wie in Rust, z. B. f64, u32, bool, usize)
  Vec3 normal
  f64 x[] # Array beliebiger Länge

  # Methoden
  def normal(bool flipped = false) -> Vec3
    if flipped
      normal.flip
    else
      normal
    end
  end

  def below?(Vec3 a) -> bool
    # Prüft, ob der Punkt `a` unterhalb der Ebene liegt, die durch `normal` definiert ist
    Plane.new(a).below?(a)
  end
end
```

## Enums

Ein Enum ist wie eine Reihe von Konstanten (z. B. `CLOSEDNESS_CLOSED = 0`, `CLOSEDNESS_OPEN = 1`), aber mit Typprüfung:

```
enum Closedness
  Closed
  Open
end
```

Ein Enum mit Daten (Summentyp) hat Varianten, die je einen Wert einer Klasse tragen. Ein Wert des Enums ist genau eine der Varianten (in Rust ein `enum` mit Daten):

```
enum Constraint
  Geometric(GeometricConstraint)
  Value(ValueConstraint)
end
```

Eine Variante kann auch mehrere benannte Werte tragen, z. B. `Midpoint(SketchPointId point, EntityId line)`.

`match` unterscheidet die Varianten eines Enums, ein Arm pro Variante bzw. pro Kombination. `(a, b)` prüft zwei Werte zusammen:

```
match (self, other)
  (Plane(a), Plane(b))    -> plane_plane(a, b)
  (Plane(a), Cylinder(b)) -> plane_cylinder(a, b)
end
```

## Traits und Extensions

`trait Name … end` ist ein Interface: nur Signaturen von Methoden. `class Plane implements SurfaceEval` implementiert es.

`extension Name … end` fügt einer Klasse oder einem Enum aus einer unteren Schicht Methoden hinzu, ohne dass die untere Schicht davon weiß (siehe [Extensions](schichtenmodell.md#extensions)).

## Typen

| Notation | Bedeutung | Beispiel |
|---|---|---|
| `T?` | Optionaler Wert vom Typ `T`, der leer sein kann. Nicht zu verwechseln mit Methodennamen wie `below?`, die ein `bool` zurückgeben. | `VertexId? start` |
| `T x[]` | Array beliebiger Länge | `f64 x[]` |
| `Name<A, B>` | Generische Klasse mit den Typparametern `A` und `B` | `class Arena<I, T>`, Verwendung: `Arena<FaceId, Face> faces` |
| `Result<T, E>` | Entweder ein Wert vom Typ `T` oder ein Fehler vom Typ `E` | `Result<OffsetSurface, OffsetError>` |
