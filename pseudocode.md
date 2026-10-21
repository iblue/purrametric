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

- **Rückgabewert** ist der Wert des letzten Ausdrucks einer Methode, ein `return` ist nicht nötig.
- **Methoden ohne Parameter** werden ohne Klammern definiert und aufgerufen, z. B. `def swapped -> SearchRegion` und `region.swapped`.
- **`self`** ist das Objekt, auf dem die Methode aufgerufen wird.
- **`new`** ist der Konstruktor: `def new(…) -> Something` in der Klasse, Aufruf als `Something.new(…)`. Kann der Konstruktor scheitern, gibt er ein `Result` zurück.
- **`#`** leitet einen Kommentar ein. Eine Methode, deren Rumpf nur aus Kommentaren besteht, ist beschrieben, aber ihr Algorithmus noch nicht ausgeschrieben.
- **Operatoren** sind Methoden mit dem Operator als Namen, z. B. `def +(Vec3 other) -> Vec3`, Aufruf als `a + b`.
- **Überladen:** Operatoren dürfen nach dem Typ des Arguments überladen werden, z. B. `def *(Vec3 v) -> Vec3` und `def *(Mat3 other) -> Mat3` in `Mat3`. Methoden nicht: Methoden mit verschiedenen Parametertypen bekommen verschiedene Namen, z. B. `apply_point` und `apply_vector`. Das lässt sich in jeder gängigen Sprache umsetzen (in Rust z. B. über mehrere Implementierungen von `Mul`, gewöhnliche Methoden lassen sich dort nicht überladen).
- **Nur Signatur:** Eine Methode ohne Rumpf und ohne `end` ist nur deklariert, ihre Bedeutung ergibt sich aus Name und Typen.
- **`...`** steht für ausgelassene Zeilen, z. B. weitere Arme eines `match`.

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

## Traits

`trait Name … end` ist ein Interface: nur Signaturen von Methoden. `class Plane implements SurfaceEval` implementiert es.

## Extensions

`extension Name … end` fügt einer Klasse oder einem Enum aus einer unteren Schicht Methoden hinzu, ohne dass die untere Schicht davon weiß.

```
# Im Modul der Operationen
extension Body
  def boolean(Body other, BoolOp op) -> Body
  end
end
```

Die [Schichten](schichtenmodell.md) beschreiben Abhängigkeiten, nicht die Aufrufsyntax. So schreibt man `a.boolean(b, op)` oder `body.lane(l).tangent(t)`, obwohl `Body` und `LaneRef` zur Topologie gehören und Boolean bzw. Tangente zu den Operationen bzw. zur orientierten Geometrie.

Umgesetzt wird das über Extensions der gewählten Sprache (z. B. Traits in Rust, Extension Methods in C#). Hat sie keine Extensions, bietet eine Facade ganz oben die Methoden aller Schichten an.

**Regel für die API:** Methoden statt freier Funktionen, also `body_a.intersection(body_b)` statt `intersect_body(body_a, body_b)`. Methoden aus höheren Schichten werden überwiegend als Extensions geschrieben. So liest sich der Aufruf wie eine Methode des Objekts, und der Code liegt trotzdem in der Schicht, zu der er gehört.

## Callbacks

Ein Callback ist eine Funktion, die als Parameter übergeben wird, z. B. die Funktion, deren Nullstelle ein Solver der Numerik sucht. Der Typ wird wie in Rust geschrieben, `Fn(A, B) -> R` für eine Funktion mit den Parametern `A` und `B` und dem Rückgabewert `R`. Eine Closure, also eine Funktion, die an Ort und Stelle definiert wird und Variablen ihrer Umgebung verwenden kann, wird als `|a, b| ausdruck` geschrieben.

```
class Newton
  def solve(Fn(f64) -> (f64, f64) f, f64 start) -> f64
    # Sucht eine Nullstelle von f ab start. f liefert den Funktionswert und die Ableitung.
  end
end

# Aufruf: Nullstelle des Abstands eines Punkts p zur Kurve c entlang einer Richtung d
Newton.solve(|t| ((c.eval(t) - p).dot(d), c.derivative(t).dot(d)), t0)
```

Eine Methode kann auch direkt mit ihrem Namen übergeben werden, z. B. `fit.get_or_build(build_fit)`.

Ob ein Callback generisch oder dynamisch übergeben wird, unterscheidet der Pseudocode nicht. Siehe dazu [Kosten von Callbacks](schichtenmodell.md#kosten-von-callbacks).

## Typen

| Notation | Bedeutung | Beispiel |
|---|---|---|
| `T?` | Optionaler Wert vom Typ `T`, der leer sein kann. Nicht zu verwechseln mit Methodennamen wie `below?`, die ein `bool` zurückgeben. | `VertexId? start` |
| `T x[]` | Attribut oder Parameter: Array beliebiger Länge | `f64 x[]` |
| `T[]` | Rückgabetyp: Array beliebiger Länge | `def regions -> Region[]` |
| `(A, B)` | Tupel aus einem Wert vom Typ `A` und einem vom Typ `B` | `Fn(f64) -> (f64, f64)` |
| `Fn(A) -> R` | Callback, siehe [Callbacks](#callbacks) | `Fn() -> T build` |
| `Name<A, B>` | Generische Klasse mit den Typparametern `A` und `B` | `class Arena<I, T>`, Verwendung: `Arena<FaceId, Face> faces` |
| `Name<N: Trait>` | Typparameter, der den Trait implementieren muss | `Vec3<N: Number>` |
| `Name<N = f64>` | Typparameter mit Vorgabe. `Vec3` ohne Typparameter heißt dann `Vec3<f64>`. | `class Vec3<N: Number = f64>` |
| `Self` | In einem Trait: der Typ, der ihn implementiert | `def +(Self other) -> Self` |
| `Result<T, E>` | Entweder ein Wert vom Typ `T` oder ein Fehler vom Typ `E` | `Result<OffsetSurface, OffsetError>` |
