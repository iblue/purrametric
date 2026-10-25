# NURBS

Die rationalen B-Splines der [Geometrie](geometrie.md): `NurbsCurve`, `NurbsCurve2` und `NurbsSurface`. Dieses Dokument legt ihre Invarianten fest, ihre Klassen, die Auswertung mit Ableitungen, Boxen, Normalenkegel und Spans, die Prüfung im Konstruktor und was das alles kostet. Wie eine NURBS über ihren Knotenbereich hinaus fortgesetzt wird und wie weit sie dort regulär ist, steht in der [Geometrie](geometrie.md#fortsetzung-eines-nurbs); hier steht, wie die Fortsetzung ausgewertet wird. Modul: Geometrie.

Wer NURBS erzeugt und mit welchem Grad:

| Erzeuger | Grad |
|---|---|
| [Fits](geometrie.md#fit): `IntersectionCurve` (`JointFit`), `BlendSurface` (`SectionFit`), PCurves wie `contact_pcurve` oder die Ellipse auf einem Cylinder | `FIT_DEGREE` (3) |
| `fill_patch` für Eckflächen des [Blends](blend.md#offene-fragen) | noch offen, voraussichtlich ein Fit mit `FIT_DEGREE` |
| [`Curve.on_plane`](geometrische-algorithmen.md#erzeugen-von-geometrie) | Grad der Eingabe |
| Splines im [Sketch](sketch.md#entity) | 1 bis `MAX_NURBS_DEGREE` |
| Import (noch nicht spezifiziert, siehe [Schichtenmodell](schichtenmodell.md#offene-fragen)) | bis `MAX_NURBS_DEGREE`; höhere Grade nähert der Import innerhalb seiner Toleranz mit kubischen NURBS |

Fast alles, was der Kernel auswertet, ist also kubisch. Höhere Grade kommen aus dem Sketch und aus dem Import.

## Invarianten

Jede NURBS erfüllt in jeder Richtung:

1. **Grad** p mit 1 ≤ p ≤ `MAX_NURBS_DEGREE`.
2. **Knotenvektor** nicht fallend. Eine offene Richtung ist geklemmt: Die Endknoten haben die Vielfachheit p + 1. Eine periodische Richtung hat einen Knotenvektor über eine Periode k_0 … k_N mit k_0 < k_N, der periodisch fortgesetzt wird (k_{i+N} = k_i + k_N − k_0), und die Kontrollpunkte laufen um: Auf den letzten folgt wieder der erste. Zwei verschiedene Knoten unterscheiden sich um mehr als die [Parameterauflösung](toleranzen.md#globale-genauigkeit); näher beieinander wären sie numerisch ein mehrfacher Knoten.
3. **C2:** Jeder innere Knoten hat die Vielfachheit höchstens p − 2, in einer periodischen Richtung jeder Knoten, auch k_0, der mit k_N zusammenfällt (seine Vielfachheit ist die Zahl der Knoten gleich k_0 am Anfang plus die Zahl der Knoten gleich k_N am Ende, minus eins). An einem Knoten der Vielfachheit m ist ein B-Spline C^(p−m), die NURBS ist also überall C2 in ihrer Parametrisierung, auch an der Naht ([Keine Krümmungssprünge](geometrie.md#keine-krummungssprunge)). Folgen: NURBS vom Grad 1 und 2 haben nur einen Span, und periodisch geht es erst ab Grad 3.
4. **Anzahl der Kontrollpunkte:** offen len(knots) − p − 1, periodisch N = len(knots) − 1, in beiden Fällen mindestens p + 1.
5. **Gewichte:** keine (nicht rational) oder eines je Kontrollpunkt, alle größer als null. Darauf beruhen die Boxen aus der konvexen Hülle und der positive Nenner der Fortsetzung.
6. **Regulär:** Im Knotenbereich verschwindet die Ableitung einer Kurve nirgends, ebenso S_u × S_v einer Fläche, außer an einem Pol.
7. **Pole** (nur Flächen): An einer Seite einer offenen Richtung darf die ganze Reihe der Kontrollpunkte ein Punkt sein, bitgleich. Die Seite ist dann ein Pol: Die Fläche wird dort nicht fortgesetzt, und `domain` meldet `Pole`. Eine Reihe, die nur fast oder nur teilweise zusammenfällt, ist kein Pol und verletzt Invariante 6.

**Wer sie herstellt:** Der Konstruktor prüft alle Invarianten und liefert sonst einen `NurbsError` (siehe [Prüfung im Konstruktor](#prufung-im-konstruktor)). Eine NURBS entsteht nur über ihn, und weil Geometrie unveränderlich ist, gilt danach jede Invariante für immer. Daten herzurichten ist Sache des Erzeugers: Der Import rastet Pole auf einen Punkt ein, entfernt Knoten oder teilt an ihnen, wo die Daten nicht C2 sind, und nähert zu hohe Grade; die Fits erfüllen 1 bis 5 durch ihre Bauart (einfache Knoten, Grad 3, keine Gewichte).

## Klassen

```
class KnotVector
  # Knoten einer Richtung einer NURBS mit Grad. Unveränderlich, geteilt von Kurven mit gleichen Knoten (z. B. JointFit).
  usize degree
  f64 knots[]                     # Offen: vollständig und geklemmt; periodisch: eine Periode k_0 … k_N
  bool periodic

  def new(usize degree, f64 knots[], bool periodic) -> Result<KnotVector, NurbsError>
    # Prüft die Invarianten 1 bis 3 und die Mindestzahl aus 4
  end

  def count -> usize
    # Anzahl der Kontrollpunkte: offen len(knots) − degree − 1, periodisch len(knots) − 1
  end

  def range -> (f64, f64)
    # Knotenbereich: offen (knots[degree], knots[count]), periodisch (k_0, k_N)
  end

  def period -> f64?
    # k_N − k_0, wenn periodisch, sonst leer
  end

  def knot(isize i) -> f64
    # Knoten mit Index i. Offen nur für 0 ≤ i < len(knots), sonst Bug; periodisch für jedes i, fortgesetzt mit knot(i + N) = knot(i) + period.
  end

  def reduce(f64 t) -> f64
    # Periodisch: t − period · floor((t − k_0) / period), also in [k_0, k_N). Offen: t unverändert.
  end

  def span(f64 t) -> usize
    # Index i des Knotenintervalls [knot(i), knot(i + 1)) mit positiver Breite, das t enthält. Vorbedingung: t im Knotenbereich
    # (periodisch schon reduziert). Am Ende des Knotenbereichs einer offenen Richtung das letzte Intervall. Binäre Suche,
    # z. B. nach Piegl–Tiller, The NURBS Book, A2.1.
  end

  def basis(f64 t, usize order) -> Basis
    # Die degree + 1 Basisfunktionen, die bei t nicht verschwinden, mit ihren Ableitungen nach t bis order (≤ MAX_DERIVATIVE_ORDER),
    # z. B. nach Piegl–Tiller A2.3, ohne Allokation. Vorbedingung wie bei span. Auch für die Ableitungen einer Spline nach ihren
    # Kontrollpunkten im Sketch (∂C/∂P_i = N_i(t)).
  end

  def check_weights(f64 weights[]) -> Result<(), NurbsError>
    # Invariante 5: weights leer oder count Werte, alle > 0
  end
end

value class Basis
  usize first                     # Index des ersten Kontrollpunkts mit N ≠ 0; periodisch modulo count zu nehmen
  usize order
  f64 values[BASIS_SLOTS]         # values[k · (MAX_NURBS_DEGREE + 1) + r]: k-te Ableitung von N_{first + r} bei t

  def at(usize k, usize r) -> f64
    # Die k-te Ableitung der Basisfunktion first + r; k ≤ order und r ≤ degree, sonst Bug
  end
end

class NurbsCurve implements CurveEval
  KnotVector knots
  Vec3 points[]                   # knots.count Kontrollpunkte
  f64 weights[]                   # Leer: nicht rational

  def new(KnotVector knots, Vec3 points[], f64 weights[]) -> Result<NurbsCurve, NurbsError>
    # Prüft die Anzahl der Punkte, die Gewichte und die Regularität (siehe Prüfung im Konstruktor)
  end

  def rational? -> bool
    # weights nicht leer
  end

  # Methoden von CurveEval: siehe Auswertung, Box, Spans und Weitere Methoden
end

class NurbsCurve2 implements PCurveEval
  # Wie NurbsCurve, mit Vec2 statt Vec3 und Box2 statt Box3. Die Implementierung wird geteilt, z. B. über Generics.
  KnotVector knots
  Vec2 points[]
  f64 weights[]

  def new(KnotVector knots, Vec2 points[], f64 weights[]) -> Result<NurbsCurve2, NurbsError>
  def rational? -> bool
end

class NurbsSurface implements SurfaceEval
  KnotVector u_knots
  KnotVector v_knots
  Vec3 points[]                   # u_knots.count · v_knots.count Kontrollpunkte, zeilenweise: P(i, j) = points[i · v_knots.count + j], i in u
  f64 weights[]                   # Gleich indiziert; leer: nicht rational
  bool poles[4]                   # Je Seite in der Reihenfolge von SurfaceSide: Die Reihe der Kontrollpunkte dort ist ein Punkt (Pol)
  Cache<RegularRange> regular     # Regulärer Bereich der Fortsetzung, beim ersten Zugriff gebaut (siehe Regulärer Bereich in der Geometrie)

  def new(KnotVector u_knots, KnotVector v_knots, Vec3 points[], f64 weights[]) -> Result<NurbsSurface, NurbsError>
    # Prüft Anzahl, Gewichte, Pole und Regularität (siehe Prüfung im Konstruktor) und setzt poles
  end

  def rational? -> bool

  # Methoden von SurfaceEval: siehe Auswertung, Box, Normalenkegel, Spans und Weitere Methoden
end

value class RegularRange
  f64 length[4]                   # Je Seite in der Reihenfolge von SurfaceSide: Länge in s, bis zu der die Fortsetzung sicher regulär
                                  # ist; ∞ für einen Strahl ohne Grenze, 0 an einem Pol und in einer periodischen Richtung
end

enum NurbsError
  Degree(usize degree)                        # Grad 0 oder über MAX_NURBS_DEGREE
  KnotOrder(usize index)                      # knots[index] < knots[index − 1]
  NotClamped                                  # Offen: Ein Endknoten hat nicht die Vielfachheit degree + 1
  EmptyRange                                  # Der Knotenbereich hat die Länge 0
  Multiplicity(f64 knot, usize multiplicity)  # Knoten mit Vielfachheit über degree − 2: Krümmungssprung oder Knick
  KnotsTooClose(usize index)                  # knots[index] und knots[index + 1] verschieden, aber innerhalb der Parameterauflösung
  TooFewPoints(usize count)                   # Weniger als degree + 1 Kontrollpunkte
  PointCount(usize expected, usize actual)    # Anzahl der Kontrollpunkte passt nicht zu den Knoten
  WeightCount(usize expected, usize actual)
  Weight(usize index)                         # Gewicht ≤ 0
  Singular(Vec2 at)                           # Regularität nicht nachweisbar, bei (u, v); bei Kurven (t, 0)
end
```

Die Kontrollpunkte einer periodischen Richtung laufen um: Der Kontrollpunkt mit Index i ist `points[i mod count]`. `Basis.first` ist deshalb modulo `count` zu nehmen.

Für Boxen, Normalenkegel und die Prüfung im Konstruktor arbeitet die NURBS mit Stücken in Bernstein-Form (siehe [Stücke](#stucke)), in Puffern fester Größe auf dem Stack:

```
value class SegmentBuffer<P>
  # Ein Stück einer Kurve in Bernstein-Form über [t0, t1]; P ist Vec3 oder Vec2
  usize degree
  f64 t0
  f64 t1
  P points[SEGMENT_CAPACITY]      # degree + 1 belegt; bei rationalen die homogenen Punkte w · P
  f64 weights[SEGMENT_CAPACITY]   # Alle 1 bei nicht rationalen
  bool rational

  def subdivided(f64 a, f64 b) -> SegmentBuffer<P>
    # Dasselbe Stück über [a, b] ⊆ [t0, t1], mit de Casteljau
  end
end

value class PatchBuffer
  # Ein Stück einer Fläche in Bernstein-Form über einem Rechteck
  usize degree_u
  usize degree_v
  Box2 region
  Vec3 points[PATCH_CAPACITY]     # (degree_u + 1) · (degree_v + 1) belegt, zeilenweise wie NurbsSurface.points; bei rationalen homogen
  f64 weights[PATCH_CAPACITY]
  bool rational

  def subdivided(Box2 part) -> PatchBuffer
    # Dasselbe Stück über part ⊆ region, mit de Casteljau erst in u, dann in v
  end

  def normal_coefficients(SurfaceSide? pole) -> NormalBuffer
    # Bernstein-Koeffizienten des Zählers der Normale, bei einem Pol an der Seite pole mit herausgeteiltem Faktor (siehe Normalenkegel)
  end
end

value class NormalBuffer
  usize degree_u
  usize degree_v
  Vec3 coefficients[NORMAL_CAPACITY]

  def cone -> NormalCone
    # Kegel um alle Koeffizienten (siehe Normalenkegel)
  end
end
```

## Auswertung

### Span und Basisfunktionen

Ein Parameter t wird in einer periodischen Richtung erst mit `reduce` in [k_0, k_N) geholt. Liegt er in einer offenen Richtung außerhalb des Knotenbereichs, gilt die [Fortsetzung](#fortsetzung). Sonst bestimmt `span` das Knotenintervall und `basis` die Basisfunktionen mit ihren Ableitungen.

**Ableitungen an einem Knoten:** Ein Knoten gehört zum Intervall rechts von ihm, das Ende einer offenen Richtung zum letzten Intervall. Wegen C2 sind Punkt, erste und zweite Ableitung auf beiden Seiten gleich; die Regel entscheidet nur über die dritte, die bei kubischen NURBS an jedem Knoten springt (`MAX_DERIVATIVE_ORDER` ist 3). An der Grenze zwischen Knotenbereich, Übergang und Strahl der Fortsetzung gilt das Stück, das näher am Knotenbereich liegt. So liefert dieselbe Stelle immer dieselben Bits.

### Kurven

Mit den Basisfunktionen N_r = N_{first+r} und den Kontrollpunkten P_r = P_{first+r}, r = 0 … p:

- **Nicht rational:** C^(k)(t) = Σ_r N_r^(k)(t) · P_r.
- **Rational:** erst homogen A^(k) = Σ_r N_r^(k) · w_r · P_r und w^(k) = Σ_r N_r^(k) · w_r, dann C^(k) = (A^(k) − Σ_{i=1..k} binom(k, i) · w^(i) · C^(k−i)) / w^(0), aufsteigend in k (z. B. Piegl–Tiller A4.2).

Summiert wird in der Reihenfolge von r bzw. i, damit das Ergebnis bitgenau reproduzierbar ist ([Determinismus](numerik.md#determinismus)).

### Flächen

Mit den Basisfunktionen in u (Index r, Grad p) und in v (Index c, Grad q):

- **Nicht rational:** S^(k,l) = Σ_r N_r^(k)(u) · (Σ_c N_c^(l)(v) · P_rc), innen über c, außen über r.
- **Rational:** A^(k,l) und w^(k,l) ebenso homogen, dann S^(k,l) = (A^(k,l) − Σ_{i=1..k} binom(k, i) w^(i,0) S^(k−i,l) − Σ_{j=1..l} binom(l, j) w^(0,j) S^(k,l−j) − Σ_{i=1..k} binom(k, i) Σ_{j=1..l} binom(l, j) w^(i,j) S^(k−i,l−j)) / w^(0,0), in der Reihenfolge von `SurfaceDerivatives` (z. B. Piegl–Tiller A4.4).

### Normale und Pole

`normal` ist S_u × S_v normiert. An einem Pol verschwindet eine der beiden Ableitungen, und die Normale ist der Grenzwert entlang der Parameterlinie, die in den Pol läuft. Liegt der Pol an der Seite VMin, ist S_u dort null, und nahe dem Pol gilt S_u(u, v) ≈ (v − v_min) · S_uv(u, v_min). Daraus folgt:

| Pol an der Seite | Normale am Pol, normiert |
|---|---|
| VMin | S_uv × S_v |
| VMax | −(S_uv × S_v) |
| UMin | S_u × S_uv |
| UMax | −(S_u × S_uv) |

Dass dieser Grenzwert nicht null ist, sichert die Regularität (Invariante 6, geprüft mit herausgeteiltem Polfaktor, siehe [Normalenkegel](#normalenkegel)).

### Fortsetzung

Außerhalb des Knotenbereichs einer offenen Richtung gilt die Vorschrift aus der [Geometrie](geometrie.md#fortsetzung-eines-nurbs): S = B + s · D + φ(s) · E mit den Randdaten B, D und E aus der Auswertung am Ende des Knotenbereichs (D = −S_u an der Seite UMin). Ihre Ableitungen nach s folgen aus der Vorschrift mit φ′(s) = s − s²/(2ℓ), φ″(s) = 1 − s/ℓ und φ‴(s) = −1/ℓ im Übergang, φ′ = ℓ/2 und φ″ = φ‴ = 0 auf dem Strahl; an der Seite UMin wechselt die k-te Ableitung nach u das Vorzeichen mit (−1)^k. Ableitungen entlang des Rands brauchen die Randdaten mit ihren Ableitungen nach v, also die Auswertung am Rand bis zur Ordnung 2 in u und bis zur verlangten Ordnung in v. An einer Ecke gilt die Fortsetzung in u, dann die in v (sie vertauschen, siehe Geometrie), mit Ableitungen bis zur Ordnung (2, 2) an der Ecke. Kurven werden entsprechend in einer Variablen fortgesetzt.

## Stücke

Boxen, Normalenkegel und die Prüfung im Konstruktor brauchen die NURBS in Bernstein-Form. Dafür zerfällt jede Richtung in Stücke:

- **offen:** Strahl an der Seite Min, Übergang an der Seite Min, die Knotenintervalle, Übergang an der Seite Max, Strahl an der Seite Max. An einem Pol entfallen Übergang und Strahl.
- **periodisch:** die Knotenintervalle einer Periode.

Die Stücke einer Fläche sind die Produkte der Stücke beider Richtungen. Jedes beschränkte Stück hat eine Darstellung in Bernstein-Form mit positiven Gewichten:

| Stück | Bernstein-Form | Grad |
|---|---|---|
| Knotenintervall | Bézier-Extraktion: die p + 1 bzw. (p + 1)(q + 1) Kontrollpunkte des Intervalls, beide Enden durch Einfügen von Knoten (Boehm, z. B. Piegl–Tiller A5.1) auf die Vielfachheit p gebracht, bei rationalen homogen | (p, q) |
| Übergang, nicht rational | Q_0 = B, Q_1 = B + ℓ/3 · D, Q_2 = B + 2ℓ/3 · D + ℓ²/6 · E, Q_3 = B + ℓ · D + ℓ²/3 · E: die Bernstein-Koeffizienten von s und φ(s) über [0, ℓ]. Bei Flächen sind B, D und E B-Splines in v mit den Kontrollpunkten B_c = Σ_r N_r(u_end) P_rc, D_c = ±Σ_r N_r′(u_end) P_rc, E_c = Σ_r N_r″(u_end) P_rc, je Knotenintervall in v extrahiert | (3, q) |
| Übergang, rational | Dieselben Q_k mit den Zählern über dem gemeinsamen Nenner w³: H · w² für B, ±(w H_u − w_u H) · w für D, w² H_uu − w w_uu H − 2 w w_u H_u + 2 w_u² H für E, mit H und w homogen am Rand als Funktionen von v; die Gewichte sind die Bernstein-Koeffizienten von w³, positiv als Produkt positiver | (3, 3q) |
| Strahl über [ℓ, s_1] | linear: Q_3 und Q_3 + (s_1 − ℓ) · R mit R = D + ℓ/2 · E, die Richtung des Strahls; s_1 aus der Anfrage | (1, q) bzw. (1, 3q) |
| Ecke | die Vorschrift in u, dann in v, mit den Ableitungen bis (2, 2) an der Ecke; nicht rational, weil die Randdaten an der Ecke feste Vektoren sind | höchstens (3, 3) |

Das Vorzeichen ± gilt für die Seite Max bzw. Min. Bei Kurven sind B, D und E feste Vektoren, alle Stücke der Fortsetzung also nicht rational.

**Kein Cache.** Jedes Stück wird bei Bedarf in einen `PatchBuffer` bzw. `SegmentBuffer` gebaut. Ein bikubisches Knotenintervall kostet dafür etwa 150 Operationen auf Punkten (Einfügen in u für jede der q + 1 Spalten, dann in v für jede der p + 1 Zeilen). Ein Cache je Span hielte (p + 1)(q + 1) Punkte je Span statt etwa einen je Span im Kontrollnetz, bei bikubischen also das Sechzehnfache (siehe [Verworfene Alternativen](#verworfene-alternativen)).

## Box

`box(region)` einer Fläche, `box(t0, t1)` einer Kurve:

1. **Bereich zerlegen:** In einer periodischen Richtung wird ein Bereich, der mindestens eine Periode breit ist, durch die ganze Periode ersetzt; sonst wird sein Anfang mit `reduce` geholt und er an k_N in höchstens zwei Teile geteilt. Dann die Teile mit den Stücken schneiden.
2. **Je Stück:** die Bernstein-Form auf den Teil zuschneiden (`subdivided`) und die Hülle der Kontrollpunkte nehmen, bei rationalen der projizierten Punkte H_i / w_i. Weil alle Gewichte positiv sind, liegt das Stück in der konvexen Hülle dieser Punkte. Reicht der Teil unbeschränkt in einen Strahl, ist die Box in allen Koordinaten unbeschränkt.
3. **Zusammensetzen:** Vereinigung in der Reihenfolge der Stücke, um die Auflösung des Raums erweitert (lineare Auflösung; bei `NurbsCurve2` die Parameterauflösung an der größten Koordinate der Box). Die Erweiterung deckt die Rundung beim Einfügen von Knoten und Unterteilen, die bei Koordinaten im [Modellraum](toleranzen.md#globale-genauigkeit) um Größenordnungen darunter liegt.

Die Hüllen beim Unterteilen sind ineinander geschachtelt: Die Box eines Teilbereichs liegt bis auf die Erweiterung in der Box des Bereichs und schrumpft mit ihm. Darauf beruht die Unterteilung bei der Suche nach [Startpunkten](geometrische-algorithmen.md#startpunkte).

## Normalenkegel

`normal_cone(region)`:

1. **Stücke** wie bei der Box, jede Bernstein-Form auf ihren Teil zugeschnitten.
2. **Koeffizienten des Zählers der Normale** je Stück (`normal_coefficients`). Konstante positive Faktoren (Grad durch Breite des Intervalls) fallen weg, weil nur die Richtung zählt:
   - **nicht rational:** Ñ = S_u × S_v. S_u hat den Grad (a − 1, b) mit den Koeffizienten P_{k+1,l} − P_{k,l}, S_v den Grad (a, b − 1) mit P_{k,l+1} − P_{k,l}. Das Produkt zweier Bernstein-Polynome der Grade m und n hat den Grad m + n mit den Koeffizienten (f · g)_k = Σ_{i+j=k} binom(m, i) · binom(n, j) / binom(m + n, k) · f_i · g_j, hier je Richtung und mit dem Kreuzprodukt als Produkt. Ñ hat den Grad (2a − 1, 2b − 1).
   - **rational:** Mit H den homogenen Punkten ist S_u × S_v = Ñ / w³ mit Ñ = w · (H_u × H_v) − w_v · (H_u × H) − w_u · (H × H_v). Das folgt aus S_u = (w H_u − w_u H) / w² und S_v entsprechend; das Glied mit H × H verschwindet, und ein Faktor w kürzt sich. Ñ hat den Grad (3a − 1, 3b − 1) und dieselbe Richtung wie die Normale, weil w positiv ist.
   - **Strahl, unbeschränkt:** Der Zähler ist linear in σ = s − ℓ, also A + σ · C (siehe [Regulärer Bereich](geometrie.md#regularer-bereich)); für σ ≥ 0 liegt seine Richtung im Kegel um die Koeffizienten von A und C.
   - **Pol:** An einer Seite mit Pol ist die Reihe der Koeffizienten von Ñ dort mathematisch null; sie wird auf null gesetzt und der Faktor herausgeteilt. An der Seite VMin, mit n dem Grad von Ñ in v, sind die neuen Koeffizienten m_{k,l−1} = n / l · c_{k,l} für l = 1 … n, weil b_l^n(t) = n / l · t · b_{l−1}^{n−1}(t). An der Seite VMax m_{k,l} = n / (n − l) · c_{k,l} für l = 0 … n − 1, weil b_l^n(t) = n / (n − l) · (1 − t) · b_l^{n−1}(t). In u entsprechend. Der Faktor t bzw. 1 − t ist im Stück positiv und ändert die Richtung nicht.
3. **Kegel aus den Koeffizienten** (`NormalBuffer.cone`): Koeffizienten der Länge null fallen weg. Die Achse ist die normierte Summe der normierten Koeffizienten in der Reihenfolge ihrer Indizes, der halbe Winkel der größte Winkel zwischen Achse und einem Koeffizienten, vergrößert um die [Winkelauflösung](toleranzen.md#globale-genauigkeit) für die Rundung. Ist er mindestens π/2 oder sind alle Koeffizienten null, ist der halbe Winkel π (keine Aussage). Warum das stimmt: Ñ ist an jeder Stelle eine Summe der Koeffizienten mit nicht negativen Gewichten (die Bernstein-Polynome), liegt also in ihrem konvexen Kegel. Liegen alle Koeffizienten weniger als π/2 von der Achse entfernt, hat diese Summe ein positives Skalarprodukt mit der Achse, ist also nicht null, und ihre Richtung liegt im Kegel.
4. **Zusammensetzen** der Kegel der Stücke in ihrer Reihenfolge mit [`NormalCone.merged`](geometrie.md#darstellung).

Wie die Box schrumpft der Kegel mit dem Bereich: Auf einem kleinen Stück einer regulären Fläche liegen die Koeffizienten nahe beieinander.

## Tangentenkegel

`tangent_cone(t0, t1)` einer `NurbsCurve` (für die Normalenkegel von [Extrusion und Revolution](geometrie.md#methoden-der-prozeduralen-typen), auch über den Fit einer IntersectionCurve), nach demselben Muster wie der Normalenkegel:

1. **Stücke** wie bei der Box, jede Bernstein-Form auf ihren Teil zugeschnitten.
2. **Koeffizienten der Ableitung** je Stück, ohne konstante positive Faktoren:
   - **nicht rational:** C′ hat den Grad a − 1 mit den Koeffizienten P_{k+1} − P_k.
   - **rational:** C′ = (w H′ − w′ H) / w² mit H den homogenen Punkten. Der Zähler hat den Grad 2a − 1, seine Koeffizienten aus dem Produkt der Bernstein-Polynome wie beim Normalenkegel, und dieselbe Richtung wie C′, weil w² positiv ist.
   - **Übergang der Fortsetzung:** C′ = ±(D + φ′(s) · E) mit φ′ von 0 bis ℓ/2 monoton, also eine konvexe Kombination von D und D + ℓ/2 · E: diese beiden als Koeffizienten.
   - **Strahl:** die feste Richtung ±(D + ℓ/2 · E).
   
   Das Vorzeichen ist an der Seite Max positiv, an der Seite Min negativ, weil s dort gegen t läuft.
3. **Kegel aus den Koeffizienten** und **Zusammensetzen** wie beim Normalenkegel (`NormalBuffer.cone`, `NormalCone.merged`). Warum das stimmt: C′ ist an jeder Stelle eine Summe der Koeffizienten mit nicht negativen Gewichten.

Kosten: wie die Box, eine Bernstein-Form je Stück im Puffer und O(Grad²) für die Koeffizienten des rationalen Zählers, ohne Allokation.

## Spans

`spans` liefert die Grenzen der Stücke, die den Bereich schneiden, mit den Rändern des Bereichs. Ein Knotenintervall wird dabei in m = max(1, ⌈(p − 1) / (`SPAN_REFERENCE_DEGREE` − 1)⌉) gleiche Teile geteilt, ein Übergang ist ein Span, ein Strahl ein Span bis zum Rand des Bereichs. Bei Flächen gilt das je Richtung mit dem Grad dieser Richtung.

Warum geteilt: Spans sind die Einheit, auf die sich die Konstanten pro Span beziehen ([`DISTANCE_SAMPLES`](geometrische-algorithmen.md#konstanten), [`MARCH_STEPS_PER_SPAN`](geometrie.md#konstanten), [`FIT_SAMPLES_PER_SPAN`](geometrie.md#konstanten)), und die sind für kubische Spans bemessen. Ein Polynom vom Grad p hat je Koordinate höchstens p − 1 Extrema in einem Intervall, ein kubisches höchstens zwei. Nach der Teilung hat ein Span im Mittel nicht mehr Extrema als ein kubischer, und die Konstanten gelten unverändert. Ein Grad 11 ergibt fünf Teile.

## Weitere Methoden

- **`period`, `periods`:** `KnotVector.period` je Richtung.
- **`domain`:** wie in der [Geometrie](geometrie.md#fortsetzung) beschrieben: Knotenbereich und Fortsetzung bis zum regulären Bereich (`Folds`), periodische Richtungen periodisch; an einer Seite mit Pol endet der Bereich mit `Pole`. Den regulären Bereich berechnet `regular` einmal.
- **`length`:** wie im Trait, mit der Quadratur je Span.
- **`transformed`:** eine neue NURBS mit `t.apply_point` auf jedem Kontrollpunkt, Knoten und Gewichte unverändert. Rationale B-Splines sind invariant unter affinen Abbildungen, und eine starre Bewegung erhält alle Invarianten; der Konstruktor prüft deshalb nicht neu, und `regular` wird übernommen, wenn er schon gebaut ist, damit die bewegte Fläche dieselben Bits für ihren Bereich hat.
- **`shifted`** (`NurbsCurve2`): d auf jeden Kontrollpunkt addiert.

## Prüfung im Konstruktor

Der Konstruktor prüft in dieser Reihenfolge und liefert den ersten Verstoß:

1. **Knoten** (in `KnotVector.new`): Grad, Reihenfolge, Klemmung bzw. Periode, Vielfachheiten, Abstände, Mindestzahl der Kontrollpunkte.
2. **Anzahlen und Gewichte:** Kontrollpunkte passend zu den Knoten, `check_weights`.
3. **Pole** (Flächen): Für jede Seite einer offenen Richtung, ob die Reihe der Kontrollpunkte dort bitgleich ein Punkt ist; dann wird `poles` für diese Seite gesetzt.
4. **Regularität** je Knotenintervall bzw. Paar von Intervallen: die Bernstein-Form, dazu die Koeffizienten des Zählers der Ableitung (Kurven: P_{k+1} − P_k, rational w · H′ − w′ · H vom Grad 2a − 1) bzw. der Normale (Flächen, wie beim [Normalenkegel](#normalenkegel), an einem Pol mit herausgeteiltem Faktor). Liegen alle Koeffizienten in einem Kegel mit halbem Winkel unter π/2, ist das Stück regulär. Sonst wird es in jeder Richtung halbiert und jede Hälfte ebenso geprüft, bis zur Tiefe [`REGULARITY_MAX_DEPTH`](geometrie.md#konstanten), dieselbe Grenze wie für die Fortsetzung. Bleibt ein Stück unbewiesen, `Singular` mit der Mitte dieses Stücks.

Die Prüfung ist konservativ: Eine Fläche, die regulär, aber auf engem Raum fast singulär ist, kann abgelehnt werden. Das ist richtig so, denn Normalen, Projektionen und der Tracer wären dort ohnehin schlecht konditioniert.

Kosten: Eine bikubische, nicht rationale Fläche braucht je Paar von Intervallen 36 Koeffizienten aus etwa 144 Kreuzprodukten, ohne Halbieren. Bei 7 × 7 Intervallen (10 × 10 Kontrollpunkte) sind das etwa 7.000 Kreuzprodukte, einige µs, einmal pro Objekt. Geteilt wird nur, wo sich die Normale innerhalb eines Intervalls um fast π/2 dreht.

## Kosten

**Speicher pro Objekt:**

| Objekt | Speicher | Beispiel |
|---|---|---|
| `KnotVector` | 8 Byte je Knoten, dazu Grad und Kennung | 14 Knoten (kubisch, 10 Kontrollpunkte): etwa 130 Byte |
| `NurbsCurve` | 24 Byte je Kontrollpunkt, 8 je Gewicht, dazu der Knotenvektor | Stück eines Fits mit 20 Kontrollpunkten: etwa 0,7 KB |
| `NurbsCurve2` | 16 Byte je Kontrollpunkt, 8 je Gewicht | 20 Kontrollpunkte: etwa 0,5 KB |
| `NurbsSurface` | 24 Byte je Kontrollpunkt, 8 je Gewicht, zwei Knotenvektoren, `poles`, der Cache von `regular` | bikubisch, 10 × 10, nicht rational: etwa 2,7 KB; rational 3,5 KB |

**In der [realistischen World](arena.md#realistische-world)** mit 20.000 Faces und etwa 50.000 Edges (Verhältnis aus der Arena), geschätzt mit 10 % nicht analytischer Geometrie: 2.000 Flächen mit im Mittel 8 × 8 Kontrollpunkten, etwa 3,5 MB; 5.000 Schnittkurven, deren Fit je Stück eine `NurbsCurve` und zwei `NurbsCurve2` mit etwa 20 Kontrollpunkten hat, etwa 1,7 KB je Stück, zusammen etwa 8,5 MB bei einem Stück je Kurve. Geometrie ist unveränderlich und wird zwischen Versionen geteilt; das fällt also einmal an, nicht pro Feature, und liegt in der Größenordnung der Topologie derselben World (21,7 MB).

**Zeit** (Operationen auf `f64`, ohne Allokation):

| Aufruf | Aufwand | Bikubisch, etwa |
|---|---|---|
| `span` | O(log n) | wenige Vergleiche |
| `basis` mit Ordnung k | O(p² + k · p²) | 50 bis 100 Operationen |
| `eval` bzw. `derivatives` einer Kurve | `basis` plus O(p · k) | 0,05 bis 0,1 µs |
| `derivatives` einer Fläche bis Ordnung 2 | zweimal `basis` plus O((p + 1)(q + 1) · 6) Operationen auf Punkten | 0,2 µs |
| `box` über einem Teil eines Knotenintervalls | Extraktion O((p + 1)(q + 1)(p + q)) plus Unterteilen O((p + 1)(q + 1)(p + q)) | 1 µs |
| `normal_cone` dazu | O(p² q²) Kreuzprodukte, rational etwa das Dreifache mit höherem Grad | 1 bis 3 µs |

**Puffer auf dem Stack:** `PatchBuffer` 144 × 32 Byte = 4,6 KB, `NormalBuffer` 1.089 × 24 Byte = 26 KB, für den rationalen Zähler der Normale dazu die Ableitungen des Stücks und ein Zwischenprodukt. Im ungünstigsten Fall (rational, Grad 11) unter 80 KB, auch im WebAssembly unbedenklich. Für den Grad 3 gibt es einen schnellen Pfad mit Puffern der kubischen Größe und ausgerollten Schleifen. Er ist ein Spezialfall im Sinn einer Optimierung: Er liefert dieselben Ergebnisse wie der allgemeine Pfad und wird gegen ihn getestet.

## Tests

Zusätzlich zu den [Unit Tests der Geometrie](testen.md#unit-tests):

- **Auswertung** gegen eine unabhängige Rechnung: nicht rationale NURBS gegen ihre Bernstein-Form je Knotenintervall; ein rationaler Kreisbogen vom Grad 2 mit einem Span gegen `Circle`.
- **Ableitungen** bis zur dritten gegen zentrale Differenzenquotienten, auch beiderseits von Knoten: Punkt, erste und zweite Ableitung stimmen an jedem Knoten überein, die dritte folgt der Regel „rechts“.
- **Periodisch:** `eval(t + period)` gleich `eval(t)` innerhalb der Parameterauflösung; erste und zweite Ableitung an k_0 und k_N gleich.
- **Box** enthält eine dichte Abtastung jedes Stücks, auch in der Fortsetzung; die Box eines Teilbereichs liegt bis auf die Erweiterung in der des Bereichs.
- **Normalenkegel** enthält die Normalen einer dichten Abtastung, auch nahe Polen; für eine Ebene als NURBS ist der halbe Winkel die Winkelauflösung, bis auf Rundung.
- **Konstruktor:** jede Variante von `NurbsError` an einer Eingabe, die genau diese Invariante verletzt; eine Fläche mit einer Spitze im Inneren ergibt `Singular`.
- **Spans:** Ein Knotenintervall vom Grad 11 ergibt fünf Spans.
- **Determinismus:** dieselben Bits für dieselbe Stelle, unabhängig vom Thread und von vorherigen Aufrufen.

## Konstanten

Modul: Geometrie.

| Konstante | Wert | Bedeutung | Warum dieser Wert |
|---|---|---|---|
| `MAX_NURBS_DEGREE` | 11 | Höchster Grad einer NURBS je Richtung | So hoch erzeugen verbreitete Werkzeuge, z. B. Class-A-Flächen, z. B. Darüber nähert der Import. |
| `SPAN_REFERENCE_DEGREE` | 3 | Grad, für den die Konstanten pro Span bemessen sind (`DISTANCE_SAMPLES`, `MARCH_STEPS_PER_SPAN`, `FIT_SAMPLES_PER_SPAN`) | Fast alles, was der Kernel auswertet, ist kubisch. Gleich `FIT_DEGREE`, aber eine eigene Konstante, weil sie etwas anderes bedeutet: Ändert sich der Grad der Fits, bleiben die Konstanten pro Span gültig. |
| `BASIS_SLOTS` | (`MAX_DERIVATIVE_ORDER` + 1) · (`MAX_NURBS_DEGREE` + 1) = 48 | Plätze in `Basis` | Folgt aus den beiden Konstanten |
| `SEGMENT_CAPACITY` | 2 · `MAX_NURBS_DEGREE` = 22 | Plätze in `SegmentBuffer` | Das größte Stück einer Kurve ist der Zähler der Ableitung einer rationalen Kurve vom Grad 2p − 1 mit 2p Koeffizienten; ein Knotenintervall hat p + 1, die Fortsetzung 4. Folgt aus `MAX_NURBS_DEGREE`. |
| `PATCH_CAPACITY` | max((p_max + 1)², 4 · (3 p_max + 1)) = 144 mit p_max = `MAX_NURBS_DEGREE` | Plätze in `PatchBuffer` | Ein Knotenintervall hat (p + 1)(q + 1) Kontrollpunkte, der Übergang einer rationalen Fläche (3 + 1)(3q + 1). Folgt aus `MAX_NURBS_DEGREE`. |
| `NORMAL_CAPACITY` | max((3 p_max)², 9 · 9 p_max) = 1.089 | Plätze in `NormalBuffer` | Der Zähler der Normale eines rationalen Knotenintervalls hat den Grad (3p − 1, 3q − 1), also (3p)(3q) Koeffizienten; der eines rationalen Übergangs vom Grad (3, 3q) hat (9)(9q). Folgt aus `MAX_NURBS_DEGREE`. |

Weitere Konstanten, die NURBS betreffen, stehen bei ihrem Verfahren: `EXTENSION_TRANSITION_SPANS` und `REGULARITY_MAX_DEPTH` bei der [Fortsetzung](geometrie.md#konstanten), `FIT_DEGREE`, `FIT_SAMPLES_PER_SPAN` und `FIT_MAX_SPANS` beim [Fit](geometrie.md#konstanten), `FIT_ACCURACY` im [Toleranzmodell](toleranzen.md#genauigkeit-von-naherungen).

## Verworfene Alternativen

| Alternative | Warum verworfen |
|---|---|
| **C1** (innere Vielfachheit bis p − 1), wie die Invariante [Keine Knicke](geometrie.md#keine-knicke) allein zuließe | Die Krümmung spränge an Knoten und an der Naht. Gründe in [Keine Krümmungssprünge](geometrie.md#keine-krummungssprunge): An der Naht ließe sich der Sprung nicht in die Topologie verschieben, und Fits über Offsets und Blends konvergierten schlecht. |
| **Periodisch als geklemmte NURBS mit Markierung** (die vorläufige Festlegung) | Die Stetigkeit an der Naht hinge an der Lage der Kontrollpunkte und wäre nur bis auf eine Toleranz prüfbar; mit umlaufenden Kontrollpunkten ist sie C2 durch die Bauart. Die Splines im Sketch bräuchten die Kettenregel durch die Umrechnung, um die Ableitungen nach ihren Kontrollpunkten zu bekommen. Die Ersparnis wäre nur ein Index modulo `count`. Ungeklemmte periodische Daten aus dem Import passen ohne Umrechnung. |
| **Keine Gradgrenze**, Puffer je Thread auf dem Heap, die auf den größten Grad wachsen | Ein Grad über etwa 11 hat für die Form keinen Nutzen, kostet aber quadratisch. Feste Puffer auf dem Stack sind einfacher und kommen ohne Zustand je Thread aus. |
| **Homogene Punkte als Speicherform** (x · w, y · w, z · w, w) | Auch eine nicht rationale NURBS zahlte dann für das Gewicht und die Division. |
| **Eigene Typen für rationale NURBS** | Rational ist ein Merkmal mit schnellem Pfad, kein anderes Verhalten; ein eigener Typ verdoppelte jedes `match` über die Geometrie. |
| **Cache der Bernstein-Stücke je Knotenintervall** | (p + 1)(q + 1) Punkte je Intervall statt etwa einem: bei bikubischen das Sechzehnfache des Kontrollnetzes, wenn alle Intervalle angefragt werden. Die Extraktion eines Intervalls kostet weniger als eine µs. Ob sich ein Cache lohnt, zeigt eine Messung (siehe Offene Fragen). |
| **Box aus den p + 1 Kontrollpunkten eines Intervalls** ohne Extraktion (starke konvexe Hülle) | Billig und konservativ, schrumpft aber nicht mit einem Teilbereich des Intervalls; die Unterteilung bei der Suche nach Startpunkten käme nicht voran. |
| **Normalenkegel aus den Kegeln von S_u und S_v** (z. B. nach Sederberg–Meyers) | Billiger, aber lockerer: Der Tracer unterteilte tiefer, bis die Kegel sich trennen. |
| **Box oder Kegel durch Abtasten** | Nicht konservativ; ein Ausschlag zwischen zwei Stellen bliebe unbemerkt. |

## Offene Fragen

- **`REGULARITY_MAX_DEPTH`** hat noch keinen Wert (siehe [Konstanten der Geometrie](geometrie.md#konstanten)); die Prüfung im Konstruktor verwendet dieselbe Grenze.
- **Cache der Bernstein-Stücke:** ob der Tracer dieselben Intervalle so oft anfragt, dass ein Cache sich trotz des Speichers lohnt. Zu messen, sobald es Code gibt.
- **Import:** Pole einrasten, Knoten entfernen oder an ihnen teilen, wo Daten nicht C2 sind, Grade über `MAX_NURBS_DEGREE` nähern, Revolutionen erkennen, die als rationale NURBS vom Grad 2 mit doppelten Knoten kommen (sie sind geometrisch glatt, aber nicht C2 parametrisiert, und werden zur `RevolutionSurface`). Das gehört zum Import, der noch keinen Platz hat ([Schichtenmodell](schichtenmodell.md#offene-fragen)).

## Bedarf an die Schichten darunter

| Schicht bzw. Dokument | Was | Wo |
|---|---|---|
| [Geometrie](geometrie.md) (gleiches Modul) | `NormalCone.merged`; die Vorschrift der Fortsetzung, ihr regulärer Bereich und `REGULARITY_MAX_DEPTH`; `MAX_DERIVATIVE_ORDER`, `SurfaceDerivatives` | [Darstellung](geometrie.md#darstellung), [Fortsetzung](geometrie.md#fortsetzung), [Konstanten](geometrie.md#konstanten) |
| [Numerik](numerik.md) | `Vec2`, `Vec3`, `Box2`, `Box3` mit `union` und `expanded`; Regeln des Determinismus | [Vektoren](numerik.md#vektoren), [Boxen](numerik.md#boxen), [Determinismus](numerik.md#determinismus) |
| [Toleranzmodell](toleranzen.md) | lineare Auflösung, Parameterauflösung, Winkelauflösung | [Globale Genauigkeit](toleranzen.md#globale-genauigkeit) |
| [Cache](cache.md) | `Cache<T>` für `regular` | [Cache](cache.md) |
