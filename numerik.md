# Numerik

Name im Code: `Numerics`.

Allgemeine numerische Grundlagen ohne Bezug zu CAD: Solver, lineare Algebra, Vektoren, Transformationen, Boxen und der Zahlentyp. Die Numerik weiß nichts von Kurven, Flächen, Topologie oder Sketches. Was sie rechnen soll, bekommt sie über [Callbacks](pseudocode.md#callbacks). Zur Einordnung in die Schichten siehe [Schichtenmodell](schichtenmodell.md#numerik).

Die Abschnitte stehen von oben nach unten: Die Solver verwenden die lineare Algebra, diese die Vektoren, alles den Zahlentyp.

## Determinismus

**Der ganze Kernel rechnet bitgenau reproduzierbar, auch über Plattformen hinweg.** Gleiche Eingaben liefern auf jeder Plattform (z. B. nativ im Backend und als WebAssembly im Frontend) dieselben Bits. Die Regeln stehen hier, weil die Numerik sie umsetzt. Sie gelten aber für alle Schichten, nicht nur für Numerik und Sketch.

Warum für den ganzen Kernel: Jede Entscheidung mit Toleranz kann kippen, wenn ein Abstand im letzten Bit anders herauskommt und genau an der Schwelle liegt. Dann entsteht auf der einen Plattform ein Vertex, auf der anderen nicht, die Topologie ist anders, die [Namen](naming.md) sind anders, und gespeicherte Referenzen brechen beim Öffnen auf einem anderen Rechner. Dazu kommt der [Sketch](sketch.md#ubergabe-an-den-kernel), der im Frontend und im Kernel gelöst wird und dasselbe ergeben muss. Eine Abweichung ist ein Fehler, und weil die Ergebnisse bitgleich sind, zeigt sie einen Versionsunterschied an.

### Was IEEE 754 schon garantiert

Die Grundoperationen `+ − × ÷`, Vergleiche, Konvertierungen und `sqrt` sind exakt gerundet vorgeschrieben. Auf den üblichen Plattformen (x86-64 mit SSE2, ARM64, WebAssembly) liefern sie deshalb dieselben Bits, solange der Compiler weder umordnet (fast-math) noch Multiplikation und Addition zusammenfasst (FMA). Rust tut beides nicht; C++ bräuchte z. B. `-ffp-contract=off`, weil Clang innerhalb eines Ausdrucks standardmäßig fusioniert und GCC darüber hinaus. Der größte Teil des Kernels ist damit ohne Zusatzaufwand deterministisch. Die Regeln unten betreffen nur das, was IEEE 754 nicht festlegt oder nicht jede Plattform einhält.

### Regeln

- **Kein FMA**, weder automatisch durch den Compiler noch ausdrücklich im Code. Ein FMA rechnet a·b + c mit einer Rundung statt zwei und liefert deshalb andere Bits. ARM64 hat es immer, x86 seit 2013, WebAssembly gar nicht (`relaxed_madd` darf fusionieren oder nicht, je nach Engine). Für Bitgleichheit mit WebAssembly darf also auch nativ keines verwendet werden. Das ist der einzige echte Preis des Determinismus: Polynom- und Matrixkerne (de Boor, Horner, Skalarprodukte, Cholesky) werden geschätzt um den Faktor 1,3 bis 2 langsamer und runden einmal mehr pro Schritt, fehlerfreie Transformationen (TwoProduct für exakte Prädikate) brauchen 17 Operationen statt 2. Auf den Kernel insgesamt eher 10 bis 20 %, weil Speicherzugriffe und Verzweigungen den Rest bestimmen. Die Regel ist bewusst konservativ. Sie lässt sich später lockern, wenn Messungen es rechtfertigen; der umgekehrte Weg wäre schwerer.
- **Transzendente Funktionen aus einer Quelle.** `sin`, `cos`, `atan2`, `exp`, `ln`, `pow` sind in IEEE 754 nicht exakt gerundet vorgeschrieben, und die Mathematik-Bibliotheken der Plattformen liefern verschiedene letzte Bits. Sie kommen deshalb aus einer eigenen, portablen Implementierung, die auf allen Plattformen dieselbe ist. Das kostet nichts extra, weil diese Funktionen überall Software sind. Alternative mit demselben Ergebnis: korrekt gerundete Implementierungen (z. B. CORE-MATH), denn korrekt gerundete Funktionen sind bitgleich, egal wer sie geschrieben hat.
- **`sqrt` ebenfalls aus der eigenen Implementierung**, obwohl IEEE 754 sie exakt gerundet vorschreibt und die Hardware der üblichen Plattformen das einhält: Nicht jede Plattform garantiert es, und so liegen alle Funktionen an einer Stelle. Der Startwert der Iteration muss portabel sein (Bit-Trick oder Tabelle), kein Hardware-Schätzer wie `rsqrt14`, dessen Näherung je Hersteller verschieden ist; die Iteration erbte den Unterschied. Gemessen (Xeon mit AVX-512, Release-Build): skalar Hardware 2,1 ns, Newton-Raphson 3,3 ns; vektorisiert Hardware 1,06 ns, Newton-Raphson 0,51 ns. Auf Plattformen, deren Hardware exakt rundet, kann später ohne Änderung eines Ergebnisses auf sie gewechselt werden.
- **Keine Compiler-Intrinsics mit zielabhängiger Expansion**, z. B. `powi`, das der Compiler je Ziel in verschiedene Multiplikationsfolgen übersetzen darf.
- **Keine Reihenfolgen, die nicht festliegen:** keine Threads innerhalb eines Solvers, kein Durchlaufen einer `HashMap`, feste Reihenfolge der Unbekannten bei der Sparse-Zerlegung, feste Reihenfolge bei Reduktionen (z. B. einer Summe über Faces). Was das für Threads im Kernel bedeutet, steht unter [Nebenläufigkeit](schichtenmodell.md#nebenlaufigkeit).

SIMD kostet nichts: Pro Lane gilt IEEE 754. Nur Reduktionen über Lanes brauchen eine feste Reihenfolge.

## Solver

### Gauß-Newton mit minimaler Norm

Für über- und unterbestimmte Systeme vieler Gleichungen, z. B. den [Sketch](sketch.md#iteration). Das Verfahren ist dort beschrieben.

```
class GaussNewton
  def solve(Fn(Vector) -> (Vector, Matrix) residuals, Vector start, Vector weights, f64 target, f64 accepted) -> Result<GaussNewtonResult, SolveError>
    # residuals liefert zu x die Residuen r und die Jacobi-Matrix J.
    # Iteriert dx = −W⁻¹ Jᵀ (J W⁻¹ Jᵀ + λI)⁻¹ r mit W = diag(weights), λ = GN_DAMPING · größte Diagonale.
    # Ein Schritt, der das größte Residuum nicht verkleinert, wird bis zu GN_MAX_SHRINKS Mal um GN_SHRINK verkleinert.
    # Hört auf, wenn das größte Residuum unter target liegt, nach GN_MAX_STEPS Schritten oder wenn kein Schritt mehr verbessert.
    # Gelöst, wenn das größte Residuum dann höchstens accepted beträgt, sonst SolveError::NotConverged.
    # Ab SPARSE_THRESHOLD Unbekannten wird dünn besetzt gerechnet.
  end
end

class GaussNewtonResult
  Vector x
  Matrix jacobian               # J an der Lösung, für die Analyse (Rang, Nullraum, abhängige Zeilen)
end
```

### Newton für kleine Systeme

Für quadratische Systeme mit wenigen Unbekannten, die sehr oft gelöst werden: Projektion eines Punkts auf eine Curve (1 Unbekannte) oder Surface (2), Punkt einer [IntersectionCurve](geometrie.md#intersectioncurve) (4), Schnitt von Curve und Surface (3).

```
class Newton
  def solve(Fn(Vector) -> (Vector, Matrix) f, Vector start, Vector lower, Vector upper, f64 target) -> Result<Vector, SolveError>
    # Sucht x mit f(x) = 0. f liefert den Wert und die Jacobi-Matrix.
    # Ein Schritt, der den Bereich [lower, upper] verlässt, wird auf den Rand gekürzt (z. B. Parameterbereich einer Surface).
    # Ein Schritt, der |f| nicht verkleinert, wird wie bei GaussNewton verkleinert.
    # Fertig, wenn |f| unter target liegt, sonst nach NEWTON_MAX_STEPS Schritten SolveError::NotConverged.
    # Singuläre Jacobi-Matrix: SolveError::Singular.
  end
end
```

Systeme mit bis zu `SMALL_SYSTEM` Unbekannten werden ohne Heap gerechnet, weil sie in inneren Schleifen liegen.

### Nullstellen einer Funktion

```
class Roots
  def find_in(Fn(f64) -> (f64, f64) f, f64 a, f64 b, f64 target) -> Result<f64, SolveError>
    # Nullstelle von f in [a, b], wenn f(a) und f(b) verschiedene Vorzeichen haben. f liefert Wert und Ableitung.
    # Newton, abgesichert durch Bisektion: Ein Newton-Schritt, der das Intervall verlässt, wird durch Halbieren ersetzt.
    # Konvergiert damit immer.
  end
end
```

### Polynome

Für Schnitte in geschlossener Form (z. B. Linie mit Torus ergibt ein Polynom vom Grad 4).

```
class Polynomial
  f64 coefficients[]            # In Bernstein-Basis über [a, b]
  f64 a
  f64 b

  def new(f64 power_coefficients[], f64 a, f64 b) -> Polynomial
    # Wandelt Koeffizienten in Potenzbasis in die Bernstein-Basis über [a, b] um
  end

  def real_roots -> f64[]
    # Alle reellen Nullstellen in [a, b], aufsteigend. Unterteilt rekursiv, solange die Bernstein-Koeffizienten das
    # Vorzeichen wechseln, und poliert mit Roots.find_in. Mehrfache Nullstellen werden einmal geliefert.
  end
end
```

Warum Bernstein-Basis statt geschlossener Formeln (Cardano, Ferrari): Die geschlossenen Formeln löschen bei nahe beieinanderliegenden Nullstellen Stellen aus und verlieren Nullstellen oder erfinden welche. Die Unterteilung in Bernstein-Basis findet alle Nullstellen im Intervall und ist numerisch stabil. Nur der Grad 2 wird direkt gelöst, mit der stabilen Form der Mitternachtsformel.

### Kleinste Quadrate

```
class LeastSquares
  def solve(Matrix a, Vector b) -> Result<Vector, SolveError>
    # x mit minimalem |a·x − b|, über QR. Für Fits (siehe Geometrie).
  end
end
```

### Quadratur

```
class Quadrature
  def integrate(Fn(f64) -> f64 f, f64 a, f64 b, f64 target) -> Result<f64, SolveError>
    # Integral von f über [a, b], adaptiv mit Gauß-Kronrod: Teilintervalle, deren Fehlerschätzung über ihrem Anteil
    # an target liegt, werden halbiert. Höchstens QUADRATURE_MAX_INTERVALS Teilintervalle.
  end

  def integrate_2d(Fn(f64, f64) -> f64 f, Box2 region, f64 target) -> Result<f64, SolveError>
    # Ebenso über ein Rechteck
  end

  def integrate_triangle(Fn(f64, f64) -> f64 f, Vec2 a, Vec2 b, Vec2 c, f64 target) -> Result<f64, SolveError>
    # Ebenso über ein Dreieck, mit einer Gauß-Regel für Dreiecke und Teilung in vier, z. B. für die Massenberechnung auf der
    # Triangulierung eines Face im Parameterraum (siehe Auswertung)
  end
end
```

### Fehler

```
enum SolveError
  NotConverged                  # Höchstzahl der Schritte erreicht oder kein Schritt verbessert mehr
  Singular                      # Jacobi-Matrix bzw. Gleichungssystem singulär
end
```

## Lineare Algebra

```
class Vector
  # Vektor beliebiger Länge
  f64 values[]
end

class Matrix
  # Dicht besetzte Matrix beliebiger Größe
  usize rows
  usize columns
  f64 values[]                  # Zeilenweise

  def cholesky -> Result<Cholesky, SolveError>
    # Zerlegung einer symmetrischen, positiv definiten Matrix
  end

  def qr -> QR
    # QR-Zerlegung mit Spaltenpivotisierung (Householder)
  end
end

class SparseMatrix
  # Dünn besetzte Matrix, Einträge in fester Reihenfolge

  def cholesky -> Result<Cholesky, SolveError>
    # Mit einer festen Reihenfolge der Unbekannten, siehe Determinismus
  end
end

class Cholesky
  def solve(Vector b) -> Vector
end

class QR
  def solve(Vector b) -> Vector
    # Lösung im Sinne kleinster Quadrate
  end

  def rank(f64 threshold) -> usize
    # Anzahl der Diagonalelemente von R über threshold
  end

  def null_space -> Matrix
    # Basis des Nullraums
  end

  def dependent_rows -> usize[]
    # Zeilen, die von früheren Zeilen linear abhängen, in der Reihenfolge der Zeilen (z. B. redundante Constraints)
  end
end
```

```
value class Mat3
  # Dichte 3×3-Matrix fester Größe, für Transformationen
  f64 values[9]                 # Zeilenweise

  def *(Vec3 v) -> Vec3
  def *(Mat3 other) -> Mat3
  def transposed -> Mat3
  def inverse -> Mat3?
    # Leer, wenn die Determinante 0 ist
  end
  def determinant -> f64
end
```

## Transformationen

```
value class Transform
  # Ähnlichkeitsabbildung: Drehung, Spiegelung, gleichmäßige Skalierung, Verschiebung
  Mat3 linear                   # Drehung bzw. Spiegelung, mal Skalierung
  Vec3 translation

  def apply_point(Vec3 p) -> Vec3
    # linear · p + translation
  end

  def apply_vector(Vec3 v) -> Vec3
    # linear · v, ohne Verschiebung
  end

  def apply_normal(Vec3 n) -> Vec3
    # Normale, normiert. Bei einer Ähnlichkeitsabbildung gleich apply_vector, normiert.
  end

  def mirror? -> bool
    # Determinante von linear negativ. Dann dreht sich die Orientierung um (z. B. die Normale einer Surface).
  end

  def scale -> f64
    # Skalierungsfaktor
  end

  def inverse -> Transform

  def then(Transform next) -> Transform
    # Erst self, dann next
  end
end
```

Warum nur Ähnlichkeitsabbildungen: Unter ihnen bleibt jeder analytische Typ derselbe Typ (ein Kreis bleibt ein Kreis, ein Zylinder ein Zylinder). Eine ungleichmäßige Skalierung macht z. B. aus einem Kreis eine Ellipse und aus einer Sphere eine Fläche, die wir nicht analytisch darstellen. Sie ist deshalb keine Transformation, sondern eine Operation, die Geometrie neu aufbaut.

## Boxen

```
value class Box2
  # Achsenparalleles Rechteck, z. B. ein Parameterbereich (u, v). min und max dürfen ±∞ sein, z. B. der Bereich einer Plane.
  Vec2 min
  Vec2 max

  def empty -> Box2
    # Leere Box, neutral für union
  end

  def union(Box2 other) -> Box2
  def contains?(Vec2 p) -> bool
  def intersects?(Box2 other) -> bool
  def expanded(f64 d) -> Box2
    # Um d in jede Richtung vergrößert
  end
end

value class Box3
  # Achsenparalleler Quader im Raum, z. B. eine Bounding Box
  Vec3 min
  Vec3 max

  # Methoden wie Box2, zusätzlich:
  def diagonal -> f64
    # Länge der Raumdiagonale, Maß für die Größe
  end
end
```

### Räumlicher Index

```
class BoxTree
  # Räumlicher Index über Box3 (Bounding Volume Hierarchy), z. B. über die Faces eines Bodys. Deterministisch: Der Aufbau hängt
  # nur von den Boxen und ihrer Reihenfolge ab, und jede Abfrage liefert Indizes aufsteigend, unabhängig vom Weg durch den Baum.

  def new(Box3 boxes[]) -> BoxTree
    # Teilt rekursiv entlang der längsten Achse der Hülle am Median der Mittelpunkte (bei gleichen Mittelpunkten nach Index),
    # bis ein Knoten höchstens BOX_TREE_LEAF Boxen hat. O(n log n).
  end

  def query(Box3 box) -> usize[]
    # Indizes aller Boxen, die box schneiden, aufsteigend
  end

  def query_segment(Vec3 a, Vec3 b) -> usize[]
    # Indizes aller Boxen, die die Strecke von a nach b trifft, aufsteigend
  end
end
```

## Vektoren

```
value class Vec2<N: Number = f64>
  N x
  N y

  def +(Vec2 other) -> Vec2
  def -(Vec2 other) -> Vec2
  def *(N factor) -> Vec2
  def dot(Vec2 other) -> N
  def cross(Vec2 other) -> N
    # z-Komponente des Kreuzprodukts, positiv, wenn other links von self liegt
  end
  def length -> N
  def normalized -> Vec2?
    # Leer, wenn die Länge 0 ist
  end
end

value class Vec3<N: Number = f64>
  N x
  N y
  N z

  def +(Vec3 other) -> Vec3
  def -(Vec3 other) -> Vec3
  def *(N factor) -> Vec3
  def dot(Vec3 other) -> N
  def cross(Vec3 other) -> Vec3
  def length -> N
  def dist(Vec3 other) -> N
  def normalized -> Vec3?
    # Leer, wenn die Länge 0 ist
  end
end
```

Punkte und Richtungen haben denselben Typ. Ob ein `Vec3` ein Punkt oder eine Richtung ist, entscheidet die Verwendung, z. B. `Transform.apply_point` bzw. `apply_vector`.

Die Vektoren sind generisch über den Zahlentyp, damit dieselbe Auswertung mit `f64` und mit `Dual` läuft (siehe [Exakte Ableitungen](sketch.md#exakte-ableitungen)). `Vec3` ohne Typparameter heißt `Vec3<f64>`.

## Zahlentyp

```
trait Number
  # Was eine Zahl können muss, damit Auswertungen generisch geschrieben werden können
  def +(Self other) -> Self
  def -(Self other) -> Self
  def *(Self other) -> Self
  def /(Self other) -> Self
  def sqrt -> Self
  def sin -> Self
  def cos -> Self
  def atan2(Self x) -> Self
  def value -> f64
    # Der Wert ohne Ableitungen
  end
end

class Dual implements Number
  # Zahl mit Ableitungen nach den Unbekannten der Gleichung, die gerade ausgewertet wird (Forward-Mode Automatic Differentiation)
  f64 value
  f64 derivatives[]             # Eine Ableitung pro lokaler Unbekannter. Bis DUAL_INLINE Stück im Objekt ohne Heap, siehe Lokale Unbekannte.

  def variable(f64 value, usize index, usize count) -> Dual
    # Lokale Unbekannte Nummer index von count: Ableitung 1 an Stelle index, sonst 0
  end
end
```

`f64` implementiert `Number` ebenfalls. Die Rechenregeln von `Dual` sind die der Ableitung, z. B. (a, a') · (b, b') = (a·b, a'·b + a·b').

### Lokale Unbekannte

Ein `Dual` trägt nicht eine Ableitung pro Unbekannter des ganzen Systems, sondern pro Unbekannter der Gleichung, die gerade ausgewertet wird. Der Aufrufer (z. B. der [Sketch](sketch.md#exakte-ableitungen)) sammelt vor der Auswertung die Unbekannten der Gleichung, nummeriert sie lokal von 0 an, baut daraus die Variablen mit `Dual.variable` und trägt die Ableitungen danach in die Zeile der dünn besetzten Jacobi-Matrix ein. Eine Gleichung hängt von wenigen Unbekannten ab: `Parallel` zweier Linien von 8 Koordinaten, `PointOnCurve` auf einer kubischen Spline von 16 (4 Kontrollpunkte × 3 Koordinaten, der Punkt, der Parameter). Bis `DUAL_INLINE` Ableitungen liegen im `Dual` selbst, ohne Heap; mehr (z. B. eine Interpolationsspline, deren Kurve von allen ihren Punkten abhängt) liegen auf dem Heap. Die Jacobi-Matrix kostet so O(Gleichungen × lokale Unbekannte) statt O(Gleichungen × Unbekannte), bei 1.000 Gleichungen und 500 Unbekannten etwa 60-mal weniger, und keine Rechenoperation alloziert.

Verworfen: ein `Dual` mit einer Ableitung pro Unbekannter des Systems. Jede Rechenoperation kostete O(Unbekannte) und eine Allokation, die Jacobi-Matrix O(Gleichungen × Unbekannte): bei 500 Unbekannten und 1.000 Gleichungen à 20 Operationen 10⁷ Flops und 20.000 Allokationen pro Aufbau, zehnmal pro Lösen, dreißigmal pro Sekunde beim Ziehen.

## Konstanten

Modul: Numerik. Die Konstanten der [globalen Genauigkeit](toleranzen.md#globale-genauigkeit) und der [lokalen Toleranzen](toleranzen.md#lokale-toleranzen) (`MAX_LOCAL_TOL`, `MIN_FEATURE_FACTOR`) liegen ebenfalls hier, sind aber im Toleranzmodell beschrieben.

| Konstante | Wert | Bedeutung |
|---|---|---|
| `GN_MAX_STEPS` | 60 | Höchstzahl der Schritte von Gauß-Newton |
| `GN_DAMPING` | 10⁻¹⁰ | Dämpfung λ relativ zur größten Diagonale. Ohne sie wäre die Matrix bei redundanten, aber widerspruchsfreien Gleichungen singulär. Klein, damit sie die Lösung nicht merklich verschiebt. |
| `GN_SHRINK` | 0,5 | Faktor, um den ein Schritt verkleinert wird, wenn er das Residuum nicht kleiner macht |
| `GN_MAX_SHRINKS` | 30 | Höchstzahl der Verkleinerungen eines Schritts. Danach (0,5³⁰ ≈ 10⁻⁹) ändert der Schritt praktisch nichts mehr. |
| `SPARSE_THRESHOLD` | 200 | Anzahl der Unbekannten, ab der dünn besetzt gerechnet wird |
| `NEWTON_MAX_STEPS` | offen | Höchstzahl der Schritte von Newton. Newton verdoppelt nahe der Lösung die Zahl der richtigen Stellen pro Schritt, von einem guten Startwert reichen also wenige Schritte. Die Grenze fängt schlechte Startwerte ab. |
| `SMALL_SYSTEM` | 4 | Größte Zahl von Unbekannten, die ohne Heap gerechnet wird. 4 ist der Punkt einer IntersectionCurve und der Querschnitt eines Blends (je zwei Unbekannte auf zwei Surfaces), die größten häufigen Systeme. |
| `QUADRATURE_MAX_INTERVALS` | offen | Höchstzahl der Teilintervalle der adaptiven Quadratur |
| `BOX_TREE_LEAF` | 4 | Höchstzahl der Boxen in einem Blatt des `BoxTree`. Eine Box im Blatt direkt zu prüfen kostet etwa so viel wie einen Knoten zu besuchen; größere Blätter sparen Knoten, prüfen aber mehr Boxen umsonst. Ein üblicher Wert, an echten Bodies nachzumessen. |
| `DUAL_INLINE` | 16 | Ableitungen, die ein `Dual` ohne Heap trägt | Die größte häufige Gleichung ist `PointOnCurve` auf einer kubischen Spline mit 16 lokalen Unbekannten (4 Kontrollpunkte × 3 Koordinaten, Punkt, Parameter). Hängt vom Grad der Splines und von der größten Zahl der Unbekannten einer Gleichung ab. |

## Offene Fragen

- Wo exakt gerechnet wird (exakte oder adaptive Prädikate), siehe [Offene Fragen im Toleranzmodell](toleranzen.md#offene-fragen).
- Ob eine Intervallarithmetik gebraucht wird, z. B. für sichere Schranken der Krümmung beim Bau einer [OffsetSurface](geometrie.md#offset).
- Die Ordnung der Gauß-Kronrod-Regel der Quadratur und der Gauß-Regel für Dreiecke.
- Ob der [Cache](cache.md) in der Numerik liegt oder in einem eigenen Modul darunter.
