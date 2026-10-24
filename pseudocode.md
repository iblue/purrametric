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
- **`?` nach einem Ausdruck** vom Typ `Result` reicht einen Fehler weiter: Ist das Ergebnis ein Fehler, gibt die Methode ihn sofort zurück, sonst ist der Wert des Ausdrucks der Wert ohne `Result`, z. B. `add_cap(…)?` (wie in Rust). Nicht zu verwechseln mit `T?` für optionale Werte und mit Methodennamen wie `below?`.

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
extension World
  def boolean!(BodyId target, BodyId tools[], BoolOp op) -> Result<BodyId[], BooleanError>
  end
end
```

Die [Schichten](schichtenmodell.md) beschreiben Abhängigkeiten, nicht die Aufrufsyntax. So schreibt man `world.boolean!(a, tools, op)` oder `world.lane(l).tangent(t)`, obwohl `World` und `LaneRef` zur Topologie gehören und Boolean bzw. Tangente zu den Operationen bzw. zur orientierten Geometrie.

Umgesetzt wird das über Extensions der gewählten Sprache (z. B. Traits in Rust, Extension Methods in C#). Hat sie keine Extensions, bietet eine Facade ganz oben die Methoden aller Schichten an.

**Regel für die API:** Methoden statt freier Funktionen, also `world.boolean!(a, tools, op)` statt `boolean(world, a, tools, op)`. Methoden aus höheren Schichten werden überwiegend als Extensions geschrieben. So liest sich der Aufruf wie eine Methode des Objekts, und der Code liegt trotzdem in der Schicht, zu der er gehört.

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

## Übergabe von Werten

Die Signatur legt fest, ob eine Methode einen Wert liest, verändert oder verbraucht. Ohne Markierung wird nur gelesen, weil das der häufigste Fall ist. Markiert werden nur die Ausnahmen.

### Parameter

| Notation | Bedeutung | Aufrufer danach | z. B. in Rust |
|---|---|---|---|
| `Body other` | nur lesen | `other` ist unverändert | `&Body` |
| `mut Body other` | lesen und verändern, exklusiv: Solange die Methode läuft, greift niemand sonst auf `other` zu | sieht die Änderung | `&mut Body` |
| `move Body other` | verbrauchen: `other` geht in den Besitz der Methode über | darf `other` nicht mehr verwenden | `Body` |

### self

| Notation | Bedeutung | z. B. in Rust |
|---|---|---|
| `def faces -> …` | liest `self` | `&self` |
| `def reverse_shell!(ShellId shell)` | braucht exklusiven Zugriff auf `self`, meist um es zu verändern (z. B. auch `lane_mut!`, das einen schreibenden Handle liefert). Das `!` gehört wie das `?` zum Namen. | `&mut self` |
| `def move compact -> World` | verbraucht `self` | `self` |

### Wann verbraucht wird

Eine Methode verbraucht einen Wert, wenn sie ihn nur umbaut (z. B. `compact`) oder ihn speichert (z. B. `Arena.insert!(move T item)`). Methoden, die aus `self` etwas Neues ableiten (z. B. `offset` einer Surface), lesen nur. Operationen auf der World schreiben in sie und tragen das `!`, siehe [Zugriff](topologie.md#zugriff).

Begründung: Klont eine lesende Methode `self` und baut die Kopie um, wird die Kopie immer ausgeführt, auch wenn der Aufrufer das Original danach nicht mehr verwendet. Der Compiler spart sie nicht ein (in Rust nachgemessen: Faktor 25 bei einem `compact`). Nur die Signatur vermeidet die Kopie. Wer das Original behalten will, klont es selbst, und die Kosten stehen sichtbar an der Aufrufstelle:

```
small = world.compact          # world ist danach nicht mehr verwendbar
small = world.clone.compact    # world bleibt erhalten
```

### Value Classes

```
value class Vec3
  f64 x
  f64 y
  f64 z
end
```

Eine Value Class ist klein und liegt nicht auf dem Heap. Ihre Werte werden bei jeder Übergabe und Zuweisung kopiert, `mut` und `move` kommen bei ihnen nicht vor. Dasselbe gilt für die intrinsischen Datentypen (`f64`, `u32`, `bool`, …). In Rust entspricht das einem Typ mit `Copy`. Eine generische Value Class ist nur dann ein Wert, wenn ihre Typparameter es sind: `Vec3<f64>` wird kopiert, `Vec3<Dual>` nicht, weil `Dual` ein Array beliebiger Länge enthält.

### Rückgabewerte

Ohne Markierung gibt eine Methode einen eigenen Wert zurück, der dem Aufrufer gehört. `-> &T` gibt eine Reference in `self` zurück. Sie ist nur gültig, solange `self` existiert und nicht verändert wird (in Rust über eine Lifetime, die an `self` gebunden ist). `-> &mut T` gibt eine exklusive Reference zum Schreiben zurück und kommt nur bei Methoden mit `!` vor, z. B. `Arena.get_mut!`.

### Attribute

Ein Attribut besitzt seinen Wert. Davon gibt es zwei Ausnahmen:

| Notation | Bedeutung | z. B. in Rust |
|---|---|---|
| `Shared<T> x` | Geteilter Besitz: Mehrere Objekte verweisen auf denselben unveränderlichen Wert, freigegeben wird er mit dem letzten Verweis (Reference Counting). Weil der Wert unveränderlich ist, darf er auch zwischen Threads geteilt werden. | `Arc<T>` |
| `&T x`, `&mut T x` | Geborgt: Das Objekt verweist nur für kurze Zeit auf einen Wert, der jemand anderem gehört, lesend bzw. exklusiv schreibend. Es darf nicht länger leben als der Wert. Nur für Handles, z. B. `&World world` in `LaneRef`. | `&'a T`, `&'a mut T` |

Geometrie wird über `Shared<T>` in den Varianten ihrer Enums geteilt (siehe [Unveränderlich und geteilt](geometrie.md#unveranderlich-und-geteilt)), deshalb steht an Attributen vom Typ `Surface`, `Curve` oder `PCurve` kein `Shared`.

## Typen

| Notation | Bedeutung | Beispiel |
|---|---|---|
| `T?` | Optionaler Wert vom Typ `T`, der leer sein kann. Nicht zu verwechseln mit Methodennamen wie `below?`, die ein `bool` zurückgeben. | `VertexId? start` |
| `T x[]` | Attribut oder Parameter: Array beliebiger Länge | `f64 x[]` |
| `T x[n]` | Attribut: Array fester Länge `n`, liegt nicht auf dem Heap | `f64 values[9]` in `Mat3` |
| `T x[n+]` | Attribut: Array beliebiger Länge mit Platz für `n` Elemente im Objekt; längere liegen auf dem Heap (Small Vector, in Rust z. B. `SmallVec<[T; n]>`) | `LaneId lanes[LOOP_LANES_INLINE+]` in `Loop` |
| `T[]` | Rückgabetyp: Array beliebiger Länge | `def regions -> Region[]` |
| `(A, B)` | Tupel aus einem Wert vom Typ `A` und einem vom Typ `B` | `Fn(f64) -> (f64, f64)` |
| `Fn(A) -> R` | Callback, siehe [Callbacks](#callbacks) | `Fn() -> T build` |
| `Name<A, B>` | Generische Klasse mit den Typparametern `A` und `B` | `class Arena<I, T>`, Verwendung: `Arena<FaceId, Face> faces` |
| `Name<N: Trait>` | Typparameter, der den Trait implementieren muss | `Vec3<N: Number>` |
| `Name<N = f64>` | Typparameter mit Vorgabe. `Vec3` ohne Typparameter heißt dann `Vec3<f64>`. | `value class Vec3<N: Number = f64>` |
| `Self` | In einem Trait: der Typ, der ihn implementiert | `def +(Self other) -> Self` |
| `Result<T, E>` | Entweder ein Wert vom Typ `T` oder ein Fehler vom Typ `E` | `Result<OffsetSurface, OffsetError>` |
| `&T` | Rückgabetyp: Reference in `self`, siehe [Rückgabewerte](#ruckgabewerte). Attribut: geborgt, siehe [Attribute](#attribute). | `def get(I id) -> &T` |
| `Shared<T>` | Geteilter Besitz eines unveränderlichen Werts, siehe [Attribute](#attribute) | `Nurbs(Shared<NurbsSurface>)` in `Surface` |
