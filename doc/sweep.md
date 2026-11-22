# Sweep: das Profil entlang eines Pfads

Dieses Dokument legt fest, wie der Sweep ein Profil entlang eines Pfads führt: welcher Rahmen das Profil trägt, wo der Pfad beginnt, was an einer Ecke des Pfads geschieht und woran der Sweep scheitert. Vorbild ist das Default von CADFS ([library-goal.md](library-goal.md)): Das Profil dreht sich mit dem Pfad und behält die Lage zum Pfad, in der es gezeichnet ist. Die Surfaces aus einem Sweep stehen in [surface-features.md](surface-features.md); wie der Code dokumentiert wird, in [doku-schreiben.md](doku-schreiben.md).

## Ziel

Der Sweep baut, was CADFS mit demselben Profil und demselben Pfad baut: ein Profil in jeder Lage zum Pfad (berührend, schräg oder abseits), entlang eines Pfads mit tangentialen Gelenken und mit Ecken. Beim Start scheiterten in der Library zuerst 31 Teile an einer Ecke (`Operation.Sweep.PathCorner`), 14 an einer Achse außerhalb der Ebene des Profils (`AxisNotInPlane`, 9 Sweeps und 5 Revolves), 3 an einem Pfad abseits des Profils (`PathOffProfile`), 4 an einem Pfad aus mehreren Sketches und 10 an einem Pfad aus Edges eines Bodies.

## Prinzip

### 1. Ein Rahmen trägt das Profil

Das Profil ist starr an einen Rahmen gebunden, der vom Start des Pfads an entlang des Pfads läuft und sich dabei nicht um die Tangente dreht. Auf einem ebenen Stück ist das der Rahmen (N = B × T, B, T) mit T der Tangente und B der Normalen der Ebene des Stücks; ein gerades Stück hat keine Ebene, jede Normale gibt dieselbe Bewegung, eine Translation. Jedes Stück bewegt, was an seinem Anfang liegt, mit seinem eigenen Rahmen weiter: M(v) = F(v) · F(v₀)⁻¹.

Das Profil behält seine Lage zum Rahmen, in der es gezeichnet ist. Es muss den Pfad weder berühren noch senkrecht auf ihm stehen. Der Twist dreht es zusätzlich um die Tangente, proportional zur Bogenlänge.

Ein Stück bewegt das Profil auf eine von drei Arten, die dasselbe Produkt geben: eine Translation (gerades Stück ohne Twist), eine Drehung um die Achse eines Kreisbogens ohne Twist und jede andere Bewegung entlang der Kurve (Sweep Surface). Die Fläche, die eine Edge des Profils überstreicht, ist analytisch, wo sie es ist (Ebene, Zylinder, Kegel, Kugel, Torus), sonst die exakte Sweep Surface. Bei einer Drehung ist sie die Rotationsfläche der Edge: analytisch, wo die Edge in einer Ebene durch die Achse liegt oder eine Line quer zur Achse ist (die ihre Ebene überstreicht), sonst die Sweep Surface entlang eines Kreises um die Achse, dieselbe Drehung; das gilt auch für eine Ellipse, die sich um eine Achse in ihrer Ebene dreht. So dreht der Revolve auch um eine Achse außerhalb der Ebene des Profils.

Die Stücke eines Pfads dürfen in verschiedenen Ebenen liegen: Jedes Stück hat die Normale seiner Ebene (`SweepPath::normals`), ein Pfad aus Kurven mehrerer Sketches die Normale des Sketches jeder Kurve. Über ein tangentiales Gelenk zwischen zwei Ebenen läuft der Rahmen ohne Sprung weiter, an einer Ecke dreht er sich um t₁ × t₂ wie in einer Ebene.

### 2. Eine Ecke ist eine Gehrung

An einem Gelenk, an dem die Tangenten t₁ (Ende des Stücks davor) und t₂ (Anfang des Stücks danach) nicht tangential ineinander übergehen (Winkel mal Länge des kürzeren Stücks über der linearen Auflösung, die Regel von `CurveChain::joint`), dreht sich der Rahmen um die Achse b = t₁ × t₂ durch den Eckpunkt c um den Winkel θ zwischen t₁ und t₂. Jedes der beiden Stücke wird bis zur Gehrungsebene fortgesetzt oder vor ihr abgeschnitten: der Ebene durch c mit der Normalen t₁ + t₂, die den Winkel halbiert. CADFS baut genau das; seine STEP-Dateien haben an den Ecken nur Ebenen und die Zylinder des Profils, und es benennt die Kanten auf der Gehrung (`MID_CAP_EDGE`).

Die Spiegelung an der Gehrungsebene bildet t₁ auf −t₂ ab, und die Drehung um b ist die Spiegelung an der Ebene senkrecht zu t₁ gefolgt von der Spiegelung an der Gehrungsebene. Deshalb trifft die Seitenlinie eines Punkts p des Profils entlang t₁ die Gehrungsebene im selben Punkt wie die Seitenlinie seines gedrehten Bildes entlang t₂, für jedes Profil, auch ein schräges oder eines abseits des Pfads. Die Kopie des Profils auf der Gehrungsebene ist von beiden Seiten dieselbe Kurve: das Profil, entlang der Tangente auf die Ebene projiziert (eine affine Abbildung: Line → Line, Kreis und Ellipse → Ellipse, Spline → Spline mit denselben Knoten; `Curve::projected_along`), mit ihrer Kurve im Parameterraum beider Side Faces in geschlossener Form (`Extruded::section`).

Fortgesetzt wird ein Stück über sein Ende hinaus durch die Translation entlang seiner Tangente am Ende. Für ein gerades Stück ohne Twist ist das dieselbe Bewegung: Seine Side Faces liegen auf denselben Flächen, ihre Side Edges reichen von Gehrung zu Gehrung. Für ein gebogenes oder getwistetes Stück wäre die Fortsetzung eine weitere Face auf der Außenseite der Ecke und der Schnitt auf der Innenseite eine Schnittkurve der Side Surface mit der Gehrungsebene; das ist nicht gebaut (Fehler `PathCorner`). Ebenso nicht, dass eine Gehrung in ein Stück vor dem geraden zurückschneidet: Jeder Punkt des Profils muss auf dem geraden Stück von Gehrung zu Gehrung mehr als die Mindestgröße zurücklegen (sonst `TooShort`).

### 3. Das Profil läuft vorwärts

Jeder Punkt des Profils, der sich bewegt, bewegt sich durch die Ebene des Profils, alle zur selben Seite: Die Komponente J seiner Geschwindigkeit entlang der mitbewegten Normalen des Profils hat überall dasselbe Vorzeichen und liegt außerhalb der Toleranz (`SweepMotion::normal_speed`). Pro Bogenlänge des Pfads, mit den Koordinaten (x, y, z) eines Punkts und (n_x, n_y, n_z) der Normalen im Rahmen am Anfang des Stücks (x entlang N, y entlang B, z entlang T), κ der Krümmung des Pfads um B, ω der Rate des Twists und den um den Twist θ gedrehten x′ = x cos θ − y sin θ, n′_x = n_x cos θ − n_y sin θ:

J = n_z · (1 − κ · x′) + κ · z · n′_x + ω · (n_y · x − n_x · y)

Die Toleranz ist die des Profils mal (max |κ| + |ω|): J geteilt durch diese Rate ist ein Abstand, für ein senkrechtes Profil der Abstand vom Krümmungsmittelpunkt, für eine Drehung der Abstand von der Achse. J wird über Zellen aus einem Stück einer Edge des Profils und einem Stück des Pfads mit Intervallarithmetik eingeschlossen und geteilt, bis jede Zelle klar ist. Diese eine Regel ersetzt die drei früheren Prüfungen (Krümmungsmittelpunkt, Schraubenlinie eines schrägen Profils, „nicht senkrecht zum Pfad“) und gilt für jedes Profil, auch schräg und abseits des Pfads.

J ist für festes v affin im Punkt; das Volumen eines Stücks ist darum die Fläche des Profils mal das Integral von J im Schwerpunkt über den Pfad. Liegt der Schwerpunkt auf dem Pfad, ist es Fläche mal Länge mal cos φ; für eine Drehung um eine Achse außerhalb der Ebene ist es Winkel mal Fläche mal |n · (a × (c − o))|, Pappus für eine windschiefe Achse. Die Tests prüfen das.

Zwei Punkte sind entartet und nehmen keine Seite: ein Punkt auf der Achse einer Drehung, deren Achse in der Ebene des Profils liegt, bewegt sich nicht (kein Side Edge, keine Side Face, ein Vertex, wie bisher); ein Punkt, dessen J innerhalb der Toleranz liegt, der sich aber bewegt (seine Geschwindigkeit außerhalb der Toleranz, `SweepMotion::velocity`), bewegt sich entlang der Ebene. Das ist der Rand eines Profils auf einer Seite, z. B. eine Edge auf der Linie, entlang der eine Drehung um eine zur Ebene parallele Achse die Punkte in der Ebene bewegt. Es ist nur zulässig, wo die Fläche der Edge dort regulär bleibt, eine analytische Rotationsfläche; eine Sweep Surface ist nur regulär, wo sich ihre Punkte durch die Ebene bewegen.

### 4. Wo der Pfad beginnt

Der Rahmen beginnt dort, wo das Profil auf dem Pfad liegt:

1. an einem Ende eines offenen Pfads (an einem Gelenk eines geschlossenen) in der Ebene des Profils, dem nächsten zum Profil,
2. an der Kreuzung des Pfads mit der Ebene des Profils, die dem Profil am nächsten liegt, wenn sie um mehr als die lineare Auflösung näher liegt als ein solches Ende oder es keines gibt: Dann läuft der Sweep über den ganzen Pfad zu beiden Seiten des Profils,
3. sonst, wenn der Pfad die Ebene nicht erreicht, am Ende des Pfads, das dem Profil am nächsten liegt (bei einem geschlossenen Pfad an seinem Gelenk, das ihm am nächsten liegt); das Profil behält seinen Abstand.

### 5. Der Pfad

Der Pfad ist eine Kette aus Kurven eines oder mehrerer Sketches. Die Kurven eines Sketches verbinden sich, wo ihre Enden zusammenfallen (`Sketch::paths`); die Ketten mehrerer Sketches verbinden sich im Raum, wo ihre Enden innerhalb der linearen Auflösung liegen, der Genauigkeit, mit der Sketches gelöst werden (`SketchPath::joined`). Jedes Stück liegt in der Ebene seines Sketches: Line, Kreisbogen, Ellipsenbogen, Spline, der nicht rational ist und dessen Tangente sich um höchstens einen rechten Winkel dreht.

## Fälle

| Fall | Ergebnis | Fehler |
|---|---|---|
| tangentiales Gelenk | die Side Faces der Stücke stoßen glatt aneinander | |
| Ecke zwischen zwei geraden Stücken ohne Twist | Gehrung: die Kopien der Edges auf der Gehrungsebene, die Side Edges von Gehrung zu Gehrung; Side Faces beider Stücke auf derselben Ebene werden eine Face | |
| Ecke neben einem gebogenen oder getwisteten Stück | nicht gebaut | `PathCorner` |
| Ecke, an der der Pfad umkehrt ((π − θ) mal Länge des kürzeren Stücks innerhalb der Toleranz) | keine Gehrungsebene | `PathCorner` |
| die Gehrungen eines Stücks treffen sich im Profil oder berühren es (ein Punkt legt höchstens die Mindestgröße zurück) | | `TooShort` |
| Edge, deren Kopie auf der Gehrung keine exakte Form hat (Kurve auf einer Fläche, rationaler oder periodischer Spline) | | `Unsupported` |
| Profil schräg zum Pfad | der Rahmen trägt es | `Folds`, wo J null wird oder sein Vorzeichen wechselt |
| Profil abseits des Pfads | der Rahmen trägt es | wie schräg |
| Drehung mit der Achse in der Ebene des Profils, Profil auf beiden Seiten | | `CrossesAxis` |
| Drehung mit der Achse außerhalb der Ebene (Revolve, Kreisbogen ohne Twist) | Rotationsflächen, wo analytisch, sonst Sweep Surfaces entlang eines Kreises um die Achse | `CrossesAxis`, wo J sein Vorzeichen wechselt |
| Edge auf der Linie, entlang der eine Drehung um eine Achse außerhalb der Ebene die Punkte in der Ebene bewegt | gültig, ihre Fläche berührt die Ebene des Profils | `CrossesAxis`, wenn ihre Fläche eine Sweep Surface wäre |
| ein Stück trägt das Profil zur anderen Seite als die Stücke davor | | `Reverses` |
| Pfad erreicht die Ebene des Profils nicht | Start am nächsten Ende | |
| Spline-Stück, dessen Tangente sich um mehr als einen rechten Winkel dreht | offen | `UnsupportedPath` |
| Pfad aus Kurven mehrerer Sketches | die Ketten der Sketches im Raum verbunden, jedes Stück mit der Normalen seines Sketches | Sketch `NotAChain`, wo sie keine Kette bilden |
| Ellipse (oder eine andere Edge ohne analytische Rotationsfläche), die sich um eine Achse in ihrer Ebene dreht | Sweep Surface entlang eines Kreises um die Achse | `Unsupported`, wo sie die Achse erreicht (dort wäre die Fläche nicht regulär) |
| Pfad aus Edges eines Bodies | offen | im Translator nicht übersetzt |
| `keepProfileOrientation` (das Profil behält seine Richtung im Raum) | offen | im Translator nicht übersetzt |

## Benennung

Die Zellen bleiben, was sie sind (`SweepCell`): Die Kopie einer Edge an einer Gehrung ist `EdgeCopy(edge, joint)` und bekommt ihren Namen am Ende des Features aus den beiden Side Faces um sie, wie jede Kopie an einem inneren Gelenk. CADFS nennt sie `MID_CAP_EDGE` mit der Edge des Profils und dem Vertex des Pfads an der Ecke; der Translator übersetzt das in die Edge zwischen den Side Faces der Edge entlang der beiden Kurven des Pfads, die an diesem Vertex enden.

## Offen

- **Gehrung neben gebogenen Stücken und zurück in frühere Stücke:** die Fortsetzung eines Stücks durch Translation auf der Außenseite und der Schnitt seiner Side Surfaces mit der Gehrungsebene auf der Innenseite. Das verlangt Faces, deren Rand die Schnittkurve einer Sweep Surface mit einer Ebene ist; der allgemeine Weg wäre die Union der Stücke zwischen den Ecken, jedes mit seiner Fortsetzung, geschnitten an den Gehrungsebenen.
- **Gehrung, die das Profil genau berührt:** Ein Punkt des Profils mit dem Weg null zwischen zwei Gehrungen (z. B. ein Kreis, dessen Radius gleich der Länge des Stücks bis zur Ecke ist) gibt eine Side Face, deren Ränder sich in einem Punkt berühren. CADFS baut sie; der Kernel scheitert mit `TooShort`.
- **Pfade aus Edges:** Der Rahmen nach Prinzip 1 läuft über Stücke in verschiedenen Ebenen; offen sind Referenzen des Pfads auf Edges von Bodies (`CAP_EDGE` im Translator), ihre Kette und die Benennung ihrer Side Faces.
- **Splines, deren Tangente sich weit dreht:** geteilt in Stücke, deren Tangenten sich weniger drehen, mit der Prüfung auf Selbstdurchdringung des Features.
- **`keepProfileOrientation`:** eine Translation entlang der Kurve, deren Fläche (Translationsfläche) die Geometrie noch nicht hat.

## Verlauf

- 22.11.: Gehrung zwischen geraden Stücken, `MID_CAP_EDGE` im Translator, die Regel J für schräge Profile und Drehungen um Achsen außerhalb der Ebene, Start am nächsten Ende eines Pfads abseits des Profils. Danach Pfade aus mehreren Sketches mit einer Normalen je Stück und Sweep Surfaces für Edges ohne analytische Rotationsfläche. Messung auf den 70 Teilen, deren erster Grund ein Sweep oder sein Pfad war: siehe Commit-Messages.
