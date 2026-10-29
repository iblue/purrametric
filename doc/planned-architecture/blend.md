# Blend

Verrundung (Fillet) und Fase (Chamfer) von Kanten, als eine Operation. Blends sind die Operation, an der Kernel am häufigsten scheitern: Blends, die nicht bauen, die falsch bauen, die Geometrie verschwinden lassen, Ecken, die nicht schließen, Kappen, die ins Leere laufen. Dieses Dokument legt ein Verfahren fest, das in jedem Fall entweder ein gültiges Ergebnis liefert oder mit einer benannten Ursache an einer benannten Stelle scheitert, und es zählt die Fälle auf, die ohne Fehler bauen müssen ([Fälle](#falle)). Die Geometrie der Blend-Fläche steht in der [Geometrie](geometrie.md#blend), das Attribut am Face in der [Topologie](topologie.md#blend-faces).

**Grundsatz:** Ein Blend ist ein Sheet, das in den Body eingenäht wird. Vier Regeln tragen das Verfahren:

1. **Erst das Sheet, der Body bleibt unberührt.** Für jede Kette von Kanten wird die Blend-Fläche gebaut, mit ihren Kontaktkurven auf den Nachbarflächen, ohne den Body zu ändern.
2. **Alles, was das Sheet berührt, wird gegen es geschnitten.** Die Träger entlang der Kontaktkurven (ohne numerischen Schnitt), die Flächen an den Enden, Löcher und andere Features, die durch den Streifen laufen, und andere Sheets derselben Operation. Gehrungen, Kappen, Löcher unter dem Blend, Blends über Blends und Ecken mit nur teilweise verrundeten Kanten sind keine Sonderfälle, sondern Schnitte.
3. **Flächen wachsen oder schrumpfen bis zum Sheet.** Eine Fläche, die ein Streifen anschneidet, verliert dessen Kante und bekommt den Schnitt mit dem Sheet als neuen Rand. Sie wächst dabei in die Fortsetzung ihrer Surface, nur so weit wie nötig und nie über deren regulären Bereich hinaus.
4. **Die Auswahl ist kombinatorisch.** Welche Stücke bleiben, folgt aus der Forderung, dass jede Edge genau zwei Lanes hat, ausgehend von dem, was sicher ist.

Manche Kernel dokumentieren dieselbe Struktur in drei Stufen (Blend-Sheet, Schnittdraht mit dem Body, Anheften), andere liefern das Blend-Sheet als Teilergebnis, wenn das Anheften scheitert. Hier wird das Sheet direkt in den Body eingenäht ([C Einnähen](#c-einnahen)); dafür verwendet der Blend dieselben Bausteine wie der Boolean ([Einprägen](einpraegen.md)), aber nicht den Boolean. Ein Blend ändert den Body ganz oder gar nicht ([Fehlschläge](naming.md#fehlschlage)).

## Aufruf

```
class BlendChainSpec
  EdgeId edges[]                 # Eine zusammenhängende Kette von Edges des Bodys, offen oder geschlossen. Wird mit propagate um tangential anschließende Edges ergänzt.
  Shared<BlendSection> section   # Querschnitt mit Verläufen über die ganze Kette, Stützstellen als Anteil der Länge der Kette (siehe Geometrie)
  bool skip_unblendable          # Edges, die Phase A mit LaminarEdge, SlitEdge oder SmoothEdge ablehnt, still übergehen statt zu scheitern.
                                 # Für Edges, die nicht ausdrücklich gewählt sind, z. B. alle Edges eines gewählten Face. Vorgabe: nein
end

class BlendOptions
  bool propagate                 # Ketten entlang tangential anschließender Edges fortsetzen. Vorgabe: ja
  CornerStyle? corner            # Behandlung einer Ecke, an der alle Edges verrundet werden. Leer: Smooth bei Circular und Conic, Mitre bei Chamfer
  MixedOrder order               # Reihenfolge, wenn Ketten verschiedener Konvexität zusammentreffen. Vorgabe: MinorityFirst
  OverflowPolicy overflow        # Erlaubte Auflösungen eines Überlaufs über scharfe Kanten
  Setback setbacks[]             # Setbacks je Ecke, leer: berechnet (siehe Eckflächen)
  EdgeId cliff_edges[]           # Kanten, die beim Überlauf erhalten bleiben müssen, unabhängig von der Vorgabe
end

enum CornerStyle
  Smooth                         # Eckfläche: Kugel, wenn eine passt, sonst Setback-Patch, G1 zu allen Nachbarn
  Mitre                          # Die Blends schneiden sich paarweise, die Ecke bleibt kantig
end

enum MixedOrder
  MinorityFirst                  # An einer Ecke mit drei verrundeten Edges zuerst die Edge mit der abweichenden Konvexität; sonst wie ConvexFirst
  ConvexFirst
  ConcaveFirst
end

class OverflowPolicy
  bool cliff                     # Klippenkante erlaubt: Die Kugel rollt entlang der überlaufenen Kante, die Kante bleibt. Vorgabe: ja
  bool notch                     # Kerbe erlaubt: Der Blend läuft auf der Fortsetzung der Fläche weiter, die Nachbarfläche wächst oder schrumpft bis zum Blend. Vorgabe: ja
end

value class Setback
  VertexId vertex
  EdgeId edge
  f64 distance                   # Abstand vom Vertex entlang der Edge, an dem der Blend endet und die Eckfläche beginnt
end

enum BlendCell
  Blend(EdgeId edge)             # Blend-Fläche einer Edge, auch jedes Stück davon nach Trägerwechsel, Überlauf oder Teilung durch ein Loch
  Corner(VertexId vertex)        # Eckfläche
  End(EdgeId edge, VertexId vertex) # End-Face am Querschnitt, wo keine Fläche den Blend kappt (B4)
end

class BlendResult
  FaceId faces[]                 # Alle neuen Faces: Blend-Stücke und Eckflächen, in fester Reihenfolge (Ketten, dann Edges, dann Stücke).
                                 # Leer, wenn alle Edges mit skip_unblendable übergangen wurden; dann ist body unverändert.
end

extension World
  def blend!(BodyId body, BlendChainSpec chains[], BlendOptions options, Fn(BlendCell) -> Name? name) -> Result<BlendResult, BlendError>
    # Verrundet bzw. fast alle Ketten gemeinsam. body bleibt derselbe Body (ID und Name). Scheitert als Ganzes mit der Ursache und der Stelle.
    # name liefert die Namen der neuen Faces (siehe Namen). Phasen siehe unten.
  end
end
```

Der Querschnitt gilt je Kette. Die Operation teilt seine Verläufe auf die Edges der Kette auf, als Anteil der Bogenlänge ([`BlendSection.restricted`](geometrie.md#blend)), und jedes Face trägt seinen Anteil in [`Face.blend`](topologie.md#blend-faces).

## Begriffe

| Begriff | Bedeutung |
|---|---|
| Kette | Folge von Edges, die der Blend als Einheit behandelt: die angegebenen Edges plus die tangential anschließenden, wenn `propagate` gilt. Offen oder geschlossen. |
| Öffnung | Der Winkel zwischen den Normalen der beiden Faces einer Edge an einer Stelle t, mit Vorzeichen: positiv konvex, negativ konkav, `Smooth`, wenn die Edge als glatt gespeichert ist (`Edge.smooth`) oder der Winkel unter der Winkelauflösung liegt. Liefert [`EdgeRef.convexity`](face-algorithmen.md#konvexitat-einer-edge) der Face-Algorithmen. |
| Träger (Support) | Die Fläche oder Kante, an der der Querschnitt anliegt. Zu Beginn die zwei Faces der Edge; wechselt, wenn die Kontaktkurve eine glatte Kante überquert oder bei einer Klippenkante. |
| Kontaktkurve (Spring Curve) | Kurve, entlang der der Blend seinen Träger berührt. Auf dem Blend und auf dem Träger je eine PCurve mit demselben Parameter, beide aus `Blended.contact` (siehe [Falten](geometrie.md#falten)): gefaltet exakte Isolinien, sonst `contact_pcurve` und ein Fit durch `contact`. |
| Streifen | Das Stück eines Trägers zwischen der verrundeten Edge und der Kontaktkurve. Wird entfernt und durch den Blend ersetzt. |
| Keil | Das Gebiet zwischen Streifen und Sheet: bei einem konvexen Blend Material, das wegfällt, bei einem konkaven Luft, die Material wird. Was von einer Fläche im Keil liegt, geht verloren. |
| Streifenbreite | Abstand von der verrundeten Edge zur Kontaktkurve entlang des Trägers, an einer Stelle t die größere der beiden Seiten, für eine Kette das Maximum über die Kette. Alles, was ein Sheet trifft, liegt innerhalb einer Streifenbreite vom Streifen; sie ist das Maß für jede Verlängerung. Nicht die Sehne zwischen den Kontaktpunkten: Die bleibt bei einer spitzen Kante unter dem doppelten Radius, während die Streifenbreite beliebig groß wird. |
| Sheet | Die Stücke der Blend-Flächen aller Ketten einer Runde mit ihren Randkurven, bevor sie im Body sind: Ergebnis von Phase B, ohne Topologie (siehe [Das Sheet](#das-sheet)). Phase C legt die Randkurven als Edges an, die Stücke erst ganz am Ende als Faces. |
| Querkurve | Querschnitt an einer Stelle t, die Parameterlinie u = t des Blends. Trennt Stücke einer Kette und begrenzt Blends an Eckflächen. |
| Überlauf | Die Kontaktkurve verlässt den Träger über eine seiner scharfen Kanten, bevor die Kette endet. |
| Klippenkante (Cliff) | Auflösung eines Überlaufs, bei der die überlaufene Kante bleibt: Die Kugel rollt an ihr entlang, die Kante wird Träger. |
| Kerbe (Notch) | Auflösung eines Überlaufs, bei der der Blend auf der Fortsetzung der Trägerfläche weiterläuft und die Nachbarfläche bis zum Blend wächst oder schrumpft. |
| Kappe | Das Ende eines Blends an einem Vertex mit scharfer Öffnung, an dem keine weitere Kette ansetzt: Die Flächen am Vertex schneiden den Blend ab. |
| Auslauf (Runout) | Das Ende eines Blends an einer Stelle, an der die Öffnung der Edge `Smooth` wird: Die Kontaktpunkte fallen zusammen, der Blend endet mit Breite null in diesem Punkt. Keine Kappe, keine Ecke, keine Gehrung. |
| Gehrung (Mitre) | Zwei oder mehr Blends gleicher Konvexität, die an einem Vertex nicht tangential zusammentreffen, schneiden sich paarweise in Kurven. Auch an Vertices, an denen scharfe Kanten unverrundet bleiben. |
| Eckfläche | Fläche an einem Vertex, an dem alle Kanten verrundet werden, mindestens drei, und die Ecke glatt sein soll. |
| Setback | Abstand vom Vertex, an dem ein Blend mit einer Querkurve endet, damit die Eckfläche Platz hat. |
| Kreuzende Fläche | Jede Fläche, die kein Streifen ist und an einen Streifen grenzt: die Flächen an einem Ende, die Wand eines Lochs, eines Schlitzes, einer Nut oder eines Vorsprungs, ein anderer Blend. Sie wird bis zum Sheet gekürzt oder wächst bis zu ihm ([C5](#c5-neu-beranden)). Eine Fläche kann für ein Sheet Träger und für ein anderes kreuzende Fläche sein. |
| Hinweispunkt | Punkt, an dem eine Kontaktkurve den Loop ihres Trägers kreuzt, also eine Kante einer kreuzenden Fläche. Dort beginnt oder endet der Schnitt dieser Fläche mit dem Sheet. Phase B findet ihn beim Verfolgen der Kontaktkurve, er wird eine Ecke des Sheets, und der Schnitt in Phase C bekommt ihn als `Hints.through`. |

## Phasen

| Phase | Was | Schicht | Parallel |
|---|---|---|---|
| A Definition | Edges prüfen, Öffnung, Auslaufpunkte, Ketten bilden, Graph der Ketten und Vertices, Vertices klassifizieren, Runden festlegen | Operation, Face-Algorithmen | lesend |
| B Geometrie | je Kette die Blend-Flächen bauen, Kontaktkurven auf den Trägern verfolgen, Trägerwechsel und Überläufe auflösen, Enden, Eckflächen; dann Abgleich der Ketten | Geometrie, geometrische Algorithmen | lesend, je Kette unabhängig, Abgleich danach |
| C Einnähen | Rand des Sheets anlegen, Sheets gegen den Body und gegeneinander schneiden, Gruppen bilden, Träger einprägen, kreuzende Flächen neu beranden, Sheet-Stücke auswählen, zusammenbauen | Operation, [Einprägen](einpraegen.md), Face-Algorithmen | C2 lesend parallel, Rest sequentiell |
| D Prüfen | `check_topology`, in der Entwicklung `deep_check` | Topologie, Auswertung | |

**Runden.** Treffen Ketten verschiedener Konvexität an einem Vertex zusammen, ohne dort auszulaufen, oder überlappen sich ihre Streifen, läuft die Operation in zwei Runden: erst alle Ketten der einen Konvexität durch B, C und D, dann die der anderen auf dem Ergebnis. Die zweite Runde sieht die Blend-Flächen der ersten als gewöhnliche Faces mit glatten Kanten und rollt über sie, wie über jede glatte Kante. Welche Konvexität zuerst kommt, sagt `order`. Das ist nötig, weil eine Ecke gemischter Konvexität kein eindeutiges Ergebnis hat: Manche Kernel verweigern sie in einem Schritt und verlangen die Reihenfolge vom Aufrufer, andere bieten die Reihenfolge als Option an. Ohne gemischte Konvexität gibt es eine Runde, und alle Ketten werden gemeinsam angeheftet.

Die erste Runde verändert die Edges der zweiten: Die Kappe eines Blends der ersten Runde läuft über den Fuß der Edges, die die zweite verrunden soll; das Stück im Streifen verschwindet, der Rest wird mit `split_edge!` abgetrennt und behält nicht immer die ID. Die Operation führt deshalb über die Runden eine Abbildung von jeder Edge der Spezifikation auf ihre überlebenden Stücke (aus den Rückgaben von `split_edge!` und den gelöschten Edges). Die Ketten der zweiten Runde werden aus diesen Stücken neu gebildet und mit `propagate` ergänzt; dabei kommen die neuen Kappenkanten der ersten Runde hinzu, die tangential anschließen (am Fuß eines Steges: der Bogen, in dem die Grundfläche den konvexen Blend kappt, schließt tangential an die beiden konkaven Edges an). Ist eine Edge der Spezifikation in der ersten Runde vollständig verschwunden, scheitert die Operation mit `Consumed(edge)`: Der Aufrufer verlangt einen Blend an einer Kante, die nach den Blends der ersten Runde nicht mehr existiert.

### A Definition

Für jede angegebene Edge:

1. **Zwei Lanes mit verschiedenen Faces.** Eine Edge am Rand eines Sheets hat eine Lane: `LaminarEdge`. Eine Edge, deren beide Lanes zum selben Face gehören (ein Schlitz), hat keine zwei Träger: `SlitEdge`. Gehört die Edge zu einer Kette mit `skip_unblendable`, wird sie stattdessen aus der Kette entfernt, ebenso bei `SmoothEdge` in Schritt 2; eine Kette ohne Edges entfällt. Das ist dieselbe Prüfung wie für ausdrücklich gewählte Edges, nur mit anderer Folge, damit das Feature nicht selbst entscheiden muss, ob eine Edge glatt ist.
2. **Öffnung entlang der Edge.** Ist die Edge als glatt gespeichert (`Edge.smooth`), `SmoothEdge`, ohne zu messen. Sonst `EdgeRef.convexity(t)` an `CONVEXITY_SAMPLES` gleichverteilten Stützstellen über [t0, t1], bei einer NURBS-Kurve zusätzlich an ihren Knoten. **Als null gilt die Öffnung**, wo ihr Winkel mal r höchstens die Toleranz der Edge ist, mit r der Größe des Querschnitts an dieser Stelle (Radius bzw. größerer Abstand): Dort liegen die Kontaktpunkte näher als die Toleranz beieinander, der Blend hat keine Breite. Die Winkelauflösung allein reichte nicht, weil gefittete Träger nur bis auf ihren Fit tangential werden (siehe [Konvexität einer Edge](face-algorithmen.md#konvexitat-einer-edge)). Die Öffnung ist entlang einer G1-Kante zwischen G1-Flächen eine glatte Funktion von t; zwischen Stützstellen mit verschiedenem Vorzeichen und bei einem lokalen Minimum des Betrags verfeinert der Solver der Numerik die Nullstelle bzw. das Minimum. Drei Ergebnisse: Überall `Smooth`: Es gibt nichts zu verrunden, `SmoothEdge`. Eine Nullstelle im Inneren, ob mit Vorzeichenwechsel (die Edge wechselt von konvex zu konkav) oder als Berührung (die Faces werden in einem Punkt tangential und öffnen sich wieder): ein **Auslaufpunkt**. Die Edge wird dort geteilt (Phase A merkt sich t, C1 führt `split_edge!` aus), beide Teile sind eigene Edges der Kette mit je einheitlicher Konvexität, und beide enden dort mit Auslauf. `Smooth` genau an einem Ende: Auslauf an diesem Vertex. Kernel verlangen einheitliche Konvexität („uniform convexity“) und lehnen den Wechsel ab; bei uns ist er ein Auslauf wie jeder andere. Auslaufen kann nur `Circular`: Bei `Chamfer` halten die Kontaktkurven ihren Abstand, die Fase hätte am Auslauf keine Tiefe und läge auf den Trägern; bei `Conic` zieht sich der Kegelschnitt mit seinen Kontaktpunkten auf einen Punkt zusammen, die Fläche hätte einen Pol ([Geometrie](geometrie.md#blend)). Für beide ist eine Nullstelle der Öffnung `CannotRunOut(edge, t)`; Kernel melden dort für jeden Querschnitt „edge ending at a point tangency“.
3. **Querschnitt passt zur Edge.** Das Minimum jedes Verlaufs über die Kette liegt über der [Mindestgröße](toleranzen.md#mindestgrosse-fur-features), sonst `TooSmall`. Das Minimum eines `Smooth`-Verlaufs liegt nicht an einer Stützstelle, der Spline kann dazwischen unterschwingen; geprüft wird die Schranke aus seinem Kontrollpolygon. Ein Radius 0 am Ende einer Kette, wie ihn Kernel erlauben, ist ausgeschlossen: Er erzeugt einen Pol in der Blend-Fläche. Ein Auslauf ist etwas anderes: Dort bleibt der Radius, nur die Breite geht gegen null, und die Fläche bleibt regulär (siehe B).

**Ketten.** Übergebene Ketten, die sich an einem Vertex ineinander fortsetzen (dieselben Bedingungen wie unten für eine weitere Edge: Tangente, Faces, Konvexität), werden vereinigt, mit oder ohne `propagate`. So kann der Aufrufer jede Edge als eigene Kette übergeben, und die Operation stellt die Frage „tangential?“ als einzige ([Jede Frage nur einmal stellen](toleranzen.md#jede-frage-nur-einmal-stellen)). Mit `propagate` wird jede Kette außerdem an beiden Enden fortgesetzt, solange am Vertex genau eine weitere Edge ansetzt, die nicht zur Kette gehört und die folgende Bedingungen erfüllt: Ihre Tangente setzt die der Kette fort (siehe unten), ihre beiden Faces sind die Faces der Kette oder setzen sie tangential fort, und ihre Konvexität ist dieselbe. Alle übrigen Edges am Vertex müssen `Smooth` sein; sie sind dann Trägerwechsel, kein Ende. Ohne diese Bedingungen endet die Kette am Vertex. **Am Auslauf endet die Kette immer**, auch wenn eine Edge tangential weiterführt: Ein Blend, der durch einen Auslaufpunkt hindurchliefe, wäre ein Face, das sich in einem Punkt auf Breite null zusammenzieht, und das ist kein Face, sondern zwei (im Kreuzgewölbe sind die beiden Hälften einer Gratellipse tangential, und trotzdem zwei Ketten). Setzt eine Kette sich in eine Edge einer anderen Kette fort, werden die Ketten vereinigt, wenn ihre Querschnitte am Vertex übereinstimmen, sonst `ChainConflict`. **Tangential** heißt nach der Regel für Richtungen im [Toleranzmodell](toleranzen.md#entscheidungen): Der Winkel zwischen den beiden Tangenten am Vertex mal L ist höchstens die Toleranz des Vertex, mit L = r / cos(φ/2) dem Abstand der Mitte des Querschnitts von der Kante, r der Größe des Querschnitts am Vertex (Radius bzw. der größere Abstand des Chamfers) und φ der Öffnung dort. Um diesen Hebel versetzen sich die Querschnitte der beiden Blends gegeneinander, wenn die Tangenten um den Winkel abweichen; innerhalb der Toleranz passen sie also aufeinander. Untergrenze ist die Winkelauflösung. Eine feste Winkelschwelle entschiede bei großen Radien zu grob und bei kleinen zu fein, und die Winkelauflösung allein (10⁻¹¹ rad) verwürfe Übergänge, die im Sketch tangential gelöst sind, aber nur bis auf die Sketch-Auflösung. Eine Edge, die nur fast tangential anschließt, wird nicht fortgesetzt, weil die beiden Blends an ihr nicht aufeinanderpassen. Was der Anwender als Kette meint, wählt das Feature, nicht die Operation.

**Graph.** Knoten sind die Vertices, an denen Ketten enden, Kanten sind die Ketten. Jeder Knoten wird klassifiziert, mit n der Zahl der Edges am Vertex, k der Zahl der dort endenden Ketten und „scharf“ für eine Edge, deren Öffnung am Vertex nicht `Smooth` ist:

| Fall | Behandlung |
|---|---|
| Ketten mit Auslauf am Vertex | **Auslauf.** Jede dieser Ketten endet im Vertex mit Breite null (Phase B). Sie zählen für die übrigen Zeilen nicht mit, weil sie dort nichts berühren. Der Vertex bleibt. |
| k = 1 | **Ende.** Die Flächen am Vertex außer den Trägern schneiden den Blend ab (Kappe). Phase C. |
| k = 2, gleiche Konvexität, tangential | Kein Knoten: Die Ketten wurden vereinigt, der Vertex liegt im Inneren einer Kette (Querkurve). |
| k ≥ 3, gleiche Konvexität, alle scharfen Edges verrundet, `corner` ist `Smooth` oder leer bei Circular bzw. Conic | **Ecke.** Eckfläche aus Phase B. |
| k ≥ 2, gleiche Konvexität, sonst | **Gehrung.** Die Sheets schneiden sich paarweise; die Flächen am Vertex, die für ein Sheet nicht Träger sind, schneiden mit, auch wenn sie Träger eines anderen Sheets sind. Phase C. Das schließt den Vertex mit vier und mehr Edges ein, von denen nur ein Teil verrundet wird: Die Streifen laufen am Vertex über die unverrundeten Kanten (Überlauf, Phase B), die Sheets der Nachbarn schneiden einander und die Reste der Flächen, und die scharfe Kante endet, wo die Blends sie abschneiden. Kernel lehnen diese Konfiguration ab („too complex to be blended“); bei uns ist sie ein Schnitt wie jede Gehrung. |
| Ketten verschiedener Konvexität ohne Auslauf | **Gemischt.** Zwei Runden nach `order`. In jeder Runde ist der Vertex dann ein Ende, eine Gehrung oder eine Ecke. |

Eine Eckfläche braucht alle scharfen Edges verrundet, weil ihr Rand aus Querkurven der Blends und Verbindungskurven auf den Faces besteht; eine unverrundete scharfe Kante unterbräche ihn. `corner = Smooth` an einem Vertex mit unverrundeten scharfen Edges ergibt deshalb eine Gehrung, kein Fehler. Chamfer-Ecken sind immer Gehrungen, ebenso Ecken, an denen die Ketten verschiedene Querschnittsarten haben.

**Runden.** Ohne gemischten Knoten und ohne überlappende Streifen verschiedener Konvexität eine Runde. Sonst: `MinorityFirst` nimmt an jedem gemischten Knoten mit drei verrundeten scharfen Edges die Kette mit der abweichenden Konvexität in die erste Runde; widersprechen sich die Knoten oder gibt es keine Minderheit, gilt `ConvexFirst`. Ob sich Streifen überlappen, ergibt sich erst in Phase B; stellt deren Abgleich eine Überlappung verschiedener Konvexität fest, wird neu in zwei Runden aufgeteilt und B wiederholt.

### B Geometrie

**B1 Blend-Flächen**, je Kette, unabhängig von den anderen, lesend. Je Edge der Kette [`Surface.blend`](geometrie.md#falten) mit den beiden Faces der Edge als Träger, der Edge als `edge`, dem Anteil des Querschnitts dieser Edge und `on_supports` = true, weil die Edge auf beiden Faces liegt. Das Ergebnis ist ein `Blended`: die Fläche, gefaltet zu einem analytischen Typ oder als [`BlendSurface`](geometrie.md#blend), mit ihren Kontaktkurven und Querkurven. Die **Seite der Mitte** (`BlendSupport.center`) jedes Trägers folgt aus der Öffnung der Edge aus Phase A, die nach der Teilung an den Auslaufpunkten einheitlich ist, und dem `facing` seines Face:

| Öffnung | Mitte liegt | `center` bei `facing = Outward` | bei `Inward` |
|---|---|---|---|
| konvex | im Material | `Negative` | `Positive` |
| konkav | in der Luft | `Positive` | `Negative` |

Keine neue Frage an die Geometrie: Die Öffnung ist schon gemessen, `facing` steht am Face. Nach [Analytisch, wenn möglich](geometrie.md#typen) faltet `Surface.blend` zu Cylinder, Torus, Sphere, Plane oder Cone, wenn Kante und Träger dieselbe Symmetrie haben und der Verlauf konstant ist ([Falten](geometrie.md#falten)); die Typen entscheiden, keine Toleranz. Sonst prüft der Konstruktor der BlendSurface, dass es für jedes t einen Querschnitt gibt; scheitert er ([`BlendSurfaceError.NoSection`](geometrie.md#blend)), scheitert die Operation mit `TooBig(edge, t)`: Die Kante ist dort stärker gekrümmt als der Radius, oder der Radius ändert sich schneller, als die Mitte wandert. Zusätzlich prüft die Operation die Kontaktkurven (`Blended.contact`): Läuft eine rückwärts (ihre Ableitung nach t wechselt das Vorzeichen), schlingt sie sich, weil der Träger auf der Seite der Kugel enger gekrümmt ist als der Radius, etwa die Innenseite eines engen Rohrbogens, dessen Krümmungsradius am Boden kleiner ist als der des Blends. Das ist der zweite Selbstschnitt, den Kernel unterscheiden („the ball gets stuck“), ebenfalls `TooBig`. Gefaltete Kontaktkurven laufen nie rückwärts (siehe [Falten](geometrie.md#falten)). Beide Fälle werden hier erkannt, bevor irgendetwas geschnitten wird; ein selbstschneidendes Sheet gelangt nie in Phase C.

**Auslauf.** Endet die Edge mit Auslauf, konvergieren die beiden Kontaktpunkte gegen den Auslaufpunkt S, und die Mitte des Querschnitts gegen S + r·n mit der dort gemeinsamen Normale n beider Träger. Die Blend-Fläche bleibt dabei regulär: Sie ist die Einhüllende der Kugeln entlang des Spines, und der Spine hat in S + r·n eine Tangente wie überall. Degeneriert ist nur der *Ausschnitt* zwischen den Kontaktkurven, der sich in S zu einem Punkt zusammenzieht, wie jedes Face an einem Vertex. Dafür muss die Geometrie die Blend-Fläche über die Kontaktpunkte hinaus definieren (den vollen Querkreis bzw. die verlängerte Querkurve) und die Kontaktkurven als PCurves auf ihr führen, statt sie als Parameterlinien zu haben (siehe [Geometrie](geometrie.md#blend)). Numerisch ist das System für den Kontaktpunkt in S singulär, weil die Träger dort tangential sind; die Mitte in S ist aber in geschlossener Form bekannt, und der Fit läuft mit der Führung des vorigen Querschnitts auf sie zu, wie die [IntersectionCurve](geometrie.md#intersectioncurve) mit ihrer Führung. Im Kreuzgewölbe gleicher Radien treffen so vier Blends mit Breite null im Scheitel zusammen, mit acht Kontaktkurven und acht Faces an einem Vertex, alle dort tangential zur selben Ebene; keine Kappe, keine Eckfläche, kein Schnitt zwischen den Sheets.

**B2 Kontaktkurven verfolgen.** Für beide Seiten wird die PCurve der Kontaktkurve auf dem Träger (`on_support` aus `Blended.contact`, mit dem Parameter der Edge; gefaltet exakt, sonst ein `Nurbs2`) gegen die Loops des Trägers geschnitten ([`crossings`](face-algorithmen.md#pcurve-gegen-die-loops) der Face-Algorithmen: die Kontaktkurve auf dem Träger gegen die Curves der Edges, im Raum, mit der Toleranz der Edges). Ein Rand, den die Kurve nur streift (`Touching`, kein Seitenwechsel), ist kein Ereignis; Kernel behandeln „merely grazed“ ebenso. Jeder echte Übergang ist ein Ereignis bei einem t, in aufsteigender Reihenfolge:

| Ereignis | Bedeutung | Auflösung |
|---|---|---|
| Kontaktkurve überquert eine Kante des Trägers mit `Smooth` | Der Träger wechselt zum Face jenseits der Kante | **Trägerwechsel.** Das Sheet wird bei t geteilt; das nächste Stück hat das neue Face als Träger, mit der Seite der Mitte nach der Tabelle in B1, der Kontaktpunkt läuft weiter. Die beiden Stücke schließen G1 aneinander, weil die Träger G1 anschließen. Kernel nennen das „smooth overflow“; bei uns ist es die Regel, keine Option. |
| Kontaktkurve überquert den Loop des Trägers in einem Vertex | Der Träger wechselt zur Fläche am Vertex, in die ihre Fortsetzung eintritt, wenn alle Kanten am Vertex auf dem Weg dorthin glatt sind | **Trägerwechsel durch den Vertex**, wie über eine Kante; die Flächen am Vertex setzen einander tangential fort und berühren das Sheet nur in dieser Ecke. Ist eine Kante auf dem Weg scharf: Überlauf über die erste scharfe. Die Fläche findet ein Punkt der Kontaktkurve `VERTEX_PROBE_SHARE` Streifenbreiten jenseits des Vertex. Beispiel: die Kontaktkurve eines Rounds auf der Deckfläche läuft durch den Vertex, in dem der Eckbogen einer verrundeten Kante in ihre Gerade übergeht. |
| Kontaktkurve überquert eine scharfe Kante e′ des Trägers vor dem Ende der Kette | **Überlauf** | Nach Konvexität von e′ relativ zum Blend und `overflow`, siehe Tabelle unten. |
| Kontaktkurve erreicht das Ende der Kette an einem Vertex mit scharfer Öffnung | Ende, Gehrung oder Ecke | Phase C; bei einer Ecke mit `Smooth` endet das Sheet an der Querkurve des Setbacks, sonst wird es bei Bedarf über das Ende hinaus verfolgt (siehe Enden). |
| Kontaktkurve erreicht einen Auslaufpunkt | Auslauf | Das Sheet endet dort. Keine Verlängerung, kein Schnitt. |
| Kontaktkurve überquert eine Kante des Trägers, die zu einem Blend derselben Runde gehört | Überlappende Streifen | Gleiche Konvexität: Phase C schneidet die Sheets (eine Kerbe zwischen Blends). Verschiedene: neue Rundenaufteilung, siehe A. |

Ein Trägerwechsel läuft auch über ein Face, das in einer früheren Runde als Blend entstanden ist, und über jede Verrundung, die schon im Modell war: Ihre Kontaktkanten sind glatt. Damit laufen Blends über Blends, ohne dass es dafür eine Regel bräuchte.

**Überlauf über eine scharfe Kante e′** zwischen dem Träger L und dem Face C dahinter. Die Vorgaben folgen Kernel, die sie über Jahrzehnte an Anwendern geprüft haben:

| Konvexität von e′ relativ zur Kette | Mitten in der Kette | Am Ende der Kette |
|---|---|---|
| entgegengesetzt (z. B. ein konvexer Blend erreicht die konkave Kante am Fuß einer Wand, ein konkaver Blend den konvexen Rand einer Endkappe) | **Klippenkante**, wenn `cliff`; sonst Kerbe | Kerbe; Klippenkante nur, wenn e′ in `cliff_edges` steht |
| gleich (z. B. ein konvexer Blend erreicht die andere konvexe Kante einer schmalen Fläche oder die unverrundete Kante an einer Pyramidenspitze) | **Kerbe**, wenn `notch`; Klippenkante nur, wenn e′ in `cliff_edges` steht | Kerbe |

Ist keine erlaubte Auflösung möglich, scheitert die Operation mit `Overflow(edge, e′)`. Chamfer kennt nur die Kerbe; Kernel erlauben Klippenkanten ebenfalls nur für Rolling-Ball-Querschnitte.

- **Kerbe:** Das Sheet läuft auf der Surface von L weiter, über e′ hinaus. Der Streifen auf L endet an e′. C ist von jetzt an eine kreuzende Fläche und wächst oder schrumpft in Phase C bis zum Sheet: Sie schrumpft, wenn das Sheet die Fläche hinter einer Kante gleicher Konvexität trifft (die Rückwand einer schmalen Fläche verliert ihren oberen Rand), und wächst, wenn es hinter einer Kante entgegengesetzter Konvexität liegt (der Boden am Fuß einer zu niedrigen Wand wächst unter den Blend). Hinter e′ liegt die Kontaktkurve auf der Fortsetzung der Surface von L (siehe [Verlängern](#verlangern)). Das ist die Auflösung, die auch andere Systeme verwenden.
- **Klippenkante:** Das Sheet wird bei t geteilt; das nächste Stück hat als Träger die Kante e′ (`BlendSupport.Curve`), der Querschnitt berührt die Kurve statt einer Fläche, die andere Seite bleibt. Der Drehsinn `center` des neuen Trägers wird bei t aus der Mitte M des vorigen Stücks abgelesen, dem Fußpunkt P auf e′ und der Normale des anderen Trägers ([BlendSupport](geometrie.md#blend)): Die Mitte läuft stetig weiter, und ein Face, aus dessen `facing` die Seite folgen könnte, gibt es für eine Kurve nicht. Die Kugel rollt entlang e′, solange die Richtung von ihrem Fußpunkt auf e′ zu ihrer Mitte zwischen den Normalen von L und C liegt, also im Luftkeil der Kante. Erreicht sie die Normale von C, berührt die Kugel C, und der Träger wechselt zu C. Das ist auch die Regel anderer Kernel: Ein Blend darf einer Kante nicht folgen, wenn er auf die Fläche dahinter rollen könnte, sonst würde ein konvexer Blend Material hinzufügen.

**B3 Stücke.** Nach den Ereignissen besteht die Blend-Fläche einer Edge aus Stücken mit je festen Trägern. Jedes Stück wird ein `SheetPiece` des Sheets (siehe [Das Sheet](#das-sheet)), auf der Fläche seines eigenen `Blended`. Das erste Stück einer Edge hat es aus B1; jedes Stück nach einem Trägerwechsel oder an einer Klippenkante bekommt `Surface.blend` mit seinen Trägern und `on_supports` = false, weil die Edge nicht auf dem neuen Träger liegt. Es wird deshalb nicht gefaltet; nach einem Trägerwechsel wäre das ohnehin nur selten möglich ([Nach einem Trägerwechsel](geometrie.md#falten)). Querkurven und Kontaktkurven der Stücke kommen aus `Blended.cross` und `Blended.contact`. Benachbarte Stücke teilen eine Querkurve als Edge. Alle Stücke einer Edge heißen `Blend [Edge]` (siehe Namen).

**B4 Enden.** Endet eine Kette an einem Vertex v mit scharfer Öffnung, muss das Sheet so weit reichen, dass die Flächen am Vertex es in Phase C schneiden können. Die Blend-Fläche reicht ohnehin über das Ende hinaus, weil Kante, Träger und Verlauf fortgesetzt sind ([Verlängern](#verlangern)); zu bestimmen ist nur, wo die Flächen am Vertex sie schneiden. Die Kappe ist die Fläche, die das Band des Sheets zwischen beiden Kontaktkurven vollständig durchquert: Ihr Schnitt endet auf jeder Kontaktkurve dort, wo diese ihren Träger über eine Kante x des Trägers an v verlässt, oder dort, wo die Fortsetzung von x über v hinaus sie beendet (die Kappe wächst dort). **Reichweite aus der Geometrie am Vertex** (`cap_reach`): In der Tangentialebene eines Trägers läuft die Kontaktkurve parallel zur Verlängerung d der Kette im Abstand w (Streifenbreite dieser Seite). Die Halbgerade von x bzw. seiner Fortsetzung, die zur Seite der Kontaktkurve zeigt, trifft sie im Abstand w / sin γ von v, also w · cot γ jenseits des Kettenendes, mit γ ihrem Winkel zu d; für γ ≥ 90° trifft sie sie am Kettenende oder davor (eine Kappe quer zur Kante, oder der Fuß der Seite eines D-förmigen Vorsprungs, der am Knick hinter den Bogen zurückweicht: Dort trifft die Fortsetzung die Kontaktkurve vor dem Kettenende, und die Seite wächst bis zum Blend hinunter). Ein verrundeter Bogen, der mit 25° Knick in eine Gerade übergeht, hat seinen Kappen-Punkt bei w / sin 25° ≈ 2,4 Breiten entlang der Geraden. Endet x vor der Seite der Kontaktkurve, läuft die Kappe über mehrere Flächen: Der Gang geht entlang des Loops des Trägers weiter, Sehne für Sehne, bis der Loop die Kontaktkurve erreicht, und hält an einer Fläche, die Träger ist oder auf der Surface eines Trägers liegt. Glatte Kanten zählen nicht: Dort wechselt der Träger (B2). Das Sheet reicht über die fernste dieser Stellen eine Streifenbreite hinaus (an einer Gehrung die breiteste der Blends am Vertex), damit der Schnitt im Inneren des Sheets liegt, mindestens `BLEND_EXTENSION_LIMIT` Breiten. Die Abschätzung ist die der Ebenen; ein Träger oder eine Kante, die sich von der Kontaktkurve wegkrümmt, erreicht sie vielleicht nie (der Zylinder des Bogens eines D-förmigen Vorsprungs reicht nur R · (1 − cos κ) unter die Ebene der Seite, bei einem Knick κ). **Obergrenzen:** der reguläre Bereich der Blend-Fläche, und nie weiter, als bis jede Kontaktkurve ihren Träger verlassen hat oder von der Fortsetzung einer Kante beendet wurde: Endet der Bereich vorher, reicht das Sheet so weit, wie er reicht, und erst wenn eine Kontaktkurve dort noch nicht beendet ist, scheitert der Blend mit `CannotExtend(what, why)`. **End-Face als Rückfall:** Durchquert keine Fläche des Vertex-Sterns das Band innerhalb des regulären Bereichs (eine Kontaktkurve bleibt innerhalb der Reichweite auf ihrem Träger und wird von keiner Fortsetzung beendet, oder die nächste Kante steht fast tangential zur Kette, der Sinus von γ unter `CAP_MIN_SINE`), endet das Stück am Querschnitt am Vertex, geschlossen von einem ebenen End-Face (`BlendCell.End`, `BlendKind.End`) in der Ebene dieses Querschnitts. Sein Rand ist die Querkurve und je Träger der Rand vom Vertex zum Kontaktpunkt: auf einem Träger, auf dem die Kontaktkurve bleibt, der Schnitt der Ebene mit dem Träger (eine Gerade auf einer Ebene, sonst ein Ast ihres Schnitts), der den Streifen dort beendet; sonst die Kante des Trägers durch den Vertex, über die die Kontaktkurve ihn genau am Kettenende verlässt. Liegt die Fläche hinter dieser Kante in der Ebene des Querschnitts (eine Wand, die bündig mit ihm aufsteigt), wächst sie über das End-Face und behält ihren Namen. Die Kappe hat Vorrang: Das End-Face entsteht nur, wo die Suche nach einer Kappe scheitert. Erst wenn auch das End-Face den Blend nicht schließt (der Vertex liegt nicht in der Ebene des Querschnitts, die andere Kontaktkurve verlässt ihren Träger nicht genau dort), scheitert der Blend mit `NoCap(vertex)`. Das ist das Ende eines Bogens, der mit einem Knick in eine Gerade übergeht (die Kontaktkurve auf der Deckfläche, der um den Radius nach innen versetzte Bogen, wendet sich von der Seitenfläche der Geraden ab), und das einer Kante, die auf den Rand eines Lochs läuft, das enger ist als der Radius. Kernel verlängern den Blend dort linear und kappen ihn mit der Seitenfläche; das geht hier nicht, weil die lineare Verlängerung einen gekrümmten Träger verlässt, ihre Ränder keine Kontaktkurven sind und sie am engen Loch vorbeiläuft. Das End-Face ist die Topologie der Kugel, die am Vertex stehen bleibt. Dasselbe gilt für Gehrungen. Kernel verlängern an dieser Stelle Blend und kappende Flächen ebenso.

**B5 Eckflächen** (Ecke nach der Tabelle in A, Querschnitte Circular oder Conic):

1. **Kugel, wenn eine passt.** Sind alle Querschnitte an der Ecke `Circular` mit konstantem, gleichem Radius und gibt es einen Punkt im Abstand r von allen Faces der Ecke, dann ist die Eckfläche ein Stück Sphere um diesen Punkt. Bei drei Faces ist das ein System aus drei Gleichungen in drei Unbekannten über die Offsets der Faces (Solver der Numerik); bei mehr Faces ist es überbestimmt, der Punkt wird aus drei Faces berechnet, und ob er von den übrigen innerhalb der linearen Auflösung den Abstand r hat, ist eine Toleranzentscheidung, die hier einmal getroffen und im Ergebnis festgehalten wird ([Einmal entscheiden](toleranzen.md#einmal-entscheiden-topologisch-festhalten)). Jeder Blend endet an der Querkurve bei dem t, an dem seine Mitte diesen Punkt erreicht; diese Querkurve ist ein Großkreisbogen der Sphere, als `Circle` exakt. Ihre Enden sind die Berührpunkte der Kugel mit den Faces, dort treffen sich auch die Kontaktkurven benachbarter Blends: Die Verbindungskurve entfällt, das Face endet in einer Spitze. Das ist die Ecke eines Quaders mit drei gleichen Radien oder die Spitze einer regelmäßigen Pyramide, die Kernel „a piece of sphere at the vertex“ nennen. Weil am Vertex kein Auslauf vorliegt (sonst wäre er oben ein Auslauf), sind die Querkurven nicht entartet.
2. **Sonst Setback-Patch.** Für jeden Blend i an der Ecke ein Setback s_i: aus `setbacks`, sonst berechnet als der größere Abstand vom Vertex, in dem die beiden Kontaktkurven von i die Kontaktkurven der benachbarten Blends auf dem gemeinsamen Face schneiden, plus `SETBACK_MARGIN` Streifenbreiten; schneiden sie sich auf einer Seite nicht (die Edges treffen sich in einem Winkel über π), zählt die andere Seite; auf keiner Seite: eine Streifenbreite. Das ist auch die Regel anderer Kernel für den kleinsten praktikablen Setback. Der Blend endet an der Querkurve bei dem t, dessen Bogenlänge vom Vertex s_i ist. Die Enden benachbarter Querkurven auf einem Face werden durch eine Kurve auf diesem Face verbunden, eine [Kurve auf Fläche](geometrie.md#kurve-auf-flache) mit `Line2` in (u, v); fallen die Enden zusammen, entfällt sie. Die Eckfläche füllt den Ring aus höchstens 2k Kurven, die an jeder Querkurve G1 an den Blend und an jeder Verbindungskurve G1 an das Face anschließt: [`CornerPatch.new`](geometrische-algorithmen.md#eckflache-eines-blends) der geometrischen Algorithmen, mit je Seite der Kurve, dem Nachbarn (Blend bzw. Face) und der Kurve auf ihm (die Querkurve aus `Blended.cross` bzw. die `Line2`). Sie ist ein getrimmtes Höhenfeld über der gemittelten Tangentialebene der Ecke, Fit eines n-seitigen Patches von Kato über die Tangentenbänder der Nachbarn, ein Face mit `facing = Outward`. Übersteigt ein Setback die Länge seiner Edge oder scheitert `CornerPatch.new` (`Tilted`, `RingNotSimple`, `NotConverged`): `CornerFailed(vertex)`. Die Edges am Rand der Eckfläche bekommen `deviation` als Toleranz, mindestens die lineare Auflösung.

Eckflächen heißen `Corner [Vertex]` und tragen `BlendKind.Corner`. Bei einer Gehrung entsteht keine Eckfläche; die Sheets schneiden sich paarweise in Phase C. Bei einer regelmäßigen Pyramide mit gleichen Radien treffen sich die Gehrungen aller Seitenkanten in einem Punkt auf der Achse; bei einer unregelmäßigen tun sie das nicht, und zwischen zwei Dreifachpunkten bleibt ein kurzer First aus dem Schnitt zweier nicht benachbarter Sheets. Beides ergibt sich aus den Schnitten, ohne Regel. Bei verschiedenen Radien endet die Gehrung auf der Kontaktkurve des kleineren Blends, der Rest ist Kappe am größeren.

**B6 Abgleich der Ketten.** Nach B1 bis B5 werden die Kontaktkurven aller Ketten je Träger gegeneinander geschnitten, in (u, v). Kreuzen sich zwei Kontaktkurven verschiedener Ketten auf demselben Face, überlappen sich ihre Streifen, auch wenn keine die verrundete Edge der anderen überquert (zwei Edges einer schmalen Fläche, beide verrundet, mit Radien zwischen der halben und der ganzen Breite; die beiden Grate zweier Rohre über dem Scheitel des größeren, wenn die Radien nahe beieinander liegen). Jede Kreuzung wird eine Ecke beider Kontaktkurven ([Das Sheet](#das-sheet)); an ihr beginnt der Schnitt der beiden Sheets. Gleiche Konvexität: Phase C schneidet die Sheets, Kerbe zwischen Blends. Verschiedene: Rundenaufteilung, zurück zu A. Dieser Schritt ist der einzige in B, der die Ketten gemeinsam sieht.

### Das Sheet

Was Phase B für eine Runde liefert und Phase C einnäht: alle Stücke aller Ketten mit ihren Randkurven, noch ohne Topologie. Bis hierhin ist der Body unverändert.

```
class Sheet
  SheetPiece pieces[]           # Die Stücke jeder Edge (B3) und die Eckflächen (B5), nach Ketten, dann Edges, dann Stücken geordnet
  SheetCurve curves[]           # Die Randkurven aller Stücke, jede einmal; benachbarte Stücke teilen sie
  SheetCorner corners[]         # Die Enden der Randkurven, jede Stelle einmal
end

class SheetPiece
  BlendCell cell                # Woraus das Stück stammt, für Namen und Fehler
  Surface surface               # BlendSurface, ein gefalteter analytischer Typ oder das CornerPatch einer Eckfläche
  Facing facing                 # Aus der Konvexität, siehe unten
  BlendKind blend               # Section mit dem Anteil des Querschnitts dieser Edge, bzw. Corner
  SheetLoop loops[]             # Der Rand in Durchlaufrichtung, das Stück liegt links, von der Seite seiner Normale gesehen, wie bei
                                # einem Loop. Ein Loop, außer an einer geschlossenen Kette: dort zwei, je Seite ein Ring.
end

class SheetLoop
  SheetUse uses[]
end

value class SheetUse
  usize curve                   # Index in curves
  Direction direction           # Along: Der Loop durchläuft die Curve in Richtung steigender Parameter
  PCurve pcurve                 # Die Curve auf surface dieses Stücks, im Parameter der Curve
end

class SheetCurve
  Curve curve
  f64 t0
  f64 t1
  usize? start                  # Ecke am Anfang, Index in corners; beide leer bei einer geschlossenen Kurve ohne Ecke
  usize? end
  f64 tol                       # Größte Abweichung zwischen curve und ihren PCurves, aus den Fits, mindestens die lineare Auflösung
  SheetCurveKind kind
end

enum SheetCurveKind
  Contact(FaceId support, PCurve on_support)
    # Der Blend berührt das Face support entlang der Kurve tangential: eine Kontaktkurve (B2) oder die Verbindungskurve einer
    # Eckfläche (B5). on_support im Parameter der Curve. Die Kurve liegt im Face support, ihre Enden auf seinem Rand oder im Inneren.
  OnEdge(EdgeId edge)
    # Die Kurve ist ein Stück einer vorhandenen Edge, im Parameter von deren Curve: an einer Klippenkante (B2) und dort, wo eine
    # Kontaktkurve innerhalb der Toleranz auf einer Kante ihres Trägers liegt (crossings meldet dann einen Treffer mit t1 > t0).
  Cross
    # Querkurve, ein Querschnitt des Blends (Blended.cross, ungefaltet die Parameterlinie u = const): zwischen zwei Stücken derselben Kette und zwischen Blend und Eckfläche
  Free
    # Rand, der an kein Face des Bodys grenzt: das Ende eines Sheets jenseits einer Kappe oder Gehrung (B4) und das Stück einer
    # Kontaktkurve, auf dem sie ihren Träger verlassen hat (über einem Loch, jenseits einer Kerbe, jenseits eines Kettenendes).
    # Ein Stück, das an einer solchen Kurve liegt, bleibt nie (C6).
end

class SheetCorner
  Vec3 position
  f64 tol                       # Abweichung der Kurven, die hier enden, mindestens die lineare Auflösung
  CornerOn on
end

enum CornerOn
  Nothing                       # Liegt auf keinem Objekt des Bodys: Ecke am Rand der Verlängerung, Kreuzung zweier Kontaktkurven
                                # verschiedener Ketten im Inneren eines Face (B6), Berührpunkt einer Kugelecke (B5)
  Vertex(VertexId vertex)       # Ein Vertex des Bodys: Auslauf an einem Vertex, Kreuzung einer Kontaktkurve durch einen Vertex ihres Trägers
  Edge(EdgeId edge, f64 t)      # Im Inneren einer Edge des Bodys: ein Hinweispunkt (B2, B4) oder ein Auslaufpunkt auf der verrundeten Edge (A)
end
```

**So entstehen die Randkurven.** Die Kontaktkurven aus B2 werden an jeder ihrer Kreuzungen mit dem Loop des Trägers geteilt (an Hinweispunkten, an Trägerwechseln, wo sie ihren Träger verlassen oder auf eine Kante aufliegen) und an jeder Kreuzung mit der Kontaktkurve einer anderen Kette (B6). Jedes Stück bekommt seine Art: `Contact` im Träger, `OnEdge` auf einer Kante, `Free` außerhalb. Liegt eine Kontaktkurve über einen Vertex hinweg auf dem Rand, wird sie auch dort geteilt, damit jedes Stück `OnEdge` auf genau einer Edge liegt. Eine Kontaktkurve, die auf einer vorhandenen Kante liegt, wird diese Kante, statt eine neue zu werden: So verschwindet ein Face, dessen Breite genau dem Radius entspricht, sauber, statt ein Face der Breite null zu hinterlassen. Kernel scheitern an genau diesem Fall (Radius 10 am Würfel der Kante 10). Das ist eine Entscheidung über Kurven, nicht über Punkte, und sie fällt einmal, in B2.

**Orientierung.** Die Normale einer `BlendSurface` zeigt von der Mitte des Querschnitts weg, zur verrundeten Kante hin ([Normale und Sinn von v](geometrie.md#blend)). Bei einem konvexen Blend liegt das Material auf der Seite der Mitte, also `facing = Outward`; bei einem konkaven auf der Seite der Kante, also `Inward`. Bei einem gefalteten Typ wird das Facing umgeschaltet, wenn `Blended.normal_reversed`; eine Eckfläche hat `Outward` (B5). Die Richtungen der Loops folgen aus dem Facing.

**Der Keil** eines Stücks ist das Gebiet zwischen dem Streifen und dem Stück: bei einem konvexen Blend das Material, das wegfällt, bei einem konkaven die Luft, die Material wird. Die **Seite der Kante** eines Stücks ist die Seite, auf der sein Keil liegt: die Richtung seiner orientierten Normale bei einem konvexen Blend, die Gegenrichtung bei einem konkaven. Ketten einer Runde haben dieselbe Konvexität, also gilt für alle Stücke einer Runde dieselbe Regel.

### C Einnähen

Phase C näht das Sheet in den Body ein. Was sich am Body ändert, folgt aus den vier Regeln am Anfang:

- Jeder Träger verliert seinen **Streifen** und hat danach die Kontaktkurve als Rand.
- Jede **kreuzende Fläche** verliert, was von ihr im Keil liegt, und wächst, wo ihr bis zum Sheet etwas fehlt. In beiden Fällen ersetzt der Schnitt mit dem Sheet den Teil ihres Rands, der am Streifen lag. Kanten zwischen zwei kreuzenden Flächen enden danach am Sheet: gekürzt, wo sie das Sheet durchstoßen, verlängert, wo sie vorher im Streifen endeten.
- Was danach nur noch über verlorene Faces mit dem Body verbunden ist, ist **verbraucht**.
- Vom Sheet bleiben die Stücke, die die entstandenen Ränder schließen.

Die Sheet-Stücke werden erst in C7 Faces. Bis dahin sind sie [geplante Faces](topologie.md#geplante-faces) (`FaceSpec`). Ihre Randkurven sind dagegen ab C1 Edges der World: So teilen Body und Sheet dieselben Edges, und die [Face-Algorithmen](face-algorithmen.md#angelegte-und-geplante-faces) klassifizieren an einem Sheet-Stück wie an einem Face. Geschrieben wird in die Arbeitskopie der World; scheitert der Blend, wird sie verworfen ([Fehlschläge](naming.md#fehlschlage)).

| Schritt | Was | Bausteine | Parallel |
|---|---|---|---|
| C1 Rand anlegen | Ecken und Randkurven des Sheets als Vertices und Edges, Edges des Bodys an den Ecken teilen, Sheet-Stücke als FaceSpec | `add_vertex!`, `add_edge!`, [`split_edges!`](einpraegen.md#edges-teilen) | sequentiell |
| C2 Schnitte | erst Ereignisse niedriger Dimension, dann Schnittkurven Sheet × Face, ihre Kreuzungen, Sheet × Sheet | Face-Algorithmen, [geometrische Algorithmen](geometrische-algorithmen.md) | lesend, Ergebnisse in fester Reihenfolge |
| C3 Gruppen | alle Punkte zu Vertices | [Punkte gruppieren](einpraegen.md#punkte-gruppieren) | sequentiell |
| C4 Einprägen | Edges an den Gruppen teilen, Träger an ihren Kontaktkurven teilen, Streifen bestimmen | `split_edges!`, [`imprint_face!`](einpraegen.md#ketten-in-ein-face-einfugen) | sequentiell |
| C5 Neu beranden | kreuzende Flächen bis zum Sheet kürzen oder wachsen lassen, verlorene Faces bestimmen | `reroute_loop!` | sequentiell |
| C6 Sheet-Stücke auswählen | Sheet-Stücke an ihren Schnitten teilen, die bleibenden kombinatorisch wählen | `imprint_spec` | sequentiell |
| C7 Zusammenbauen | verlorene Faces löschen, Sheet-Stücke anlegen, Reste löschen, glatte Edges | `remove_face!`, `add_face!`, `remove_edge!` | sequentiell |

Alle Ketten einer Runde werden gemeinsam eingenäht. Alle geometrischen Antworten der Phase stehen in einer Tabelle, jede Frage genau einmal ([Jede Frage nur einmal stellen](toleranzen.md#jede-frage-nur-einmal-stellen)):

```
class SewTable
  SewPoint points[]             # Alle Punkte: die Ecken des Sheets (gleicher Index wie Sheet.corners), dann die Punkte aus C2
  SewCut cuts[]                 # Die Schnittkurven aus C2
  PointGroups groups            # C3, über points und die vorhandenen Vertices in ihrer Nähe
end

class SewPoint
  Vec3 position
  f64 tol
  SewCarrier on[]               # Wo der Punkt liegt; meist zwei Träger, z. B. eine Edge des Bodys und das Innere eines Sheet-Stücks
end

enum SewCarrier
  OnVertex(VertexId vertex)                      # Ein Vertex: des Bodys oder einer Ecke des Sheets (C1)
  OnEdge(EdgeId edge, f64 t)                     # Im Inneren einer Edge: des Bodys oder einer Randkurve des Sheets
  Beyond(VertexId vertex, EdgeId edge, f64 t)    # Auf der Fortsetzung von edge über ihren Vertex vertex hinaus, bei t
  OnPiece(usize piece, Vec2 uv)                  # Im Inneren eines Sheet-Stücks, Index in Sheet.pieces
  OnFace(FaceId face, Vec2 uv)                   # Auf der Surface eines Face des Bodys, im Face oder in ihrer Fortsetzung
end

class SewCut
  usize piece                   # Das Sheet-Stück, auf dem der Schnitt liegt
  SewOther other                # Womit es geschnitten ist
  Curve curve
  PCurve on_piece               # Auf der Surface des Stücks, im Parameter von curve
  PCurve on_other               # Auf der Surface von other
  f64 t0
  f64 t1
  BranchEnds ends               # Index in points
  Contact contact
  f64 deviation                 # Aus dem Ast, siehe Ergebnis in den geometrischen Algorithmen
  DomainLimit? limit            # Gesetzt, wenn der Ast hier an einem Ende des Bereichs einer Surface endet (Boundary(limit))
end

enum SewOther
  Face(FaceId face)             # Ein Face des Bodys, das für das Stück nicht Träger ist
  Piece(usize piece)            # Ein Sheet-Stück einer anderen Kette oder einer anderen Edge
end
```

#### C1 Rand anlegen

1. **Ecken:** Für jede Ecke des Sheets ein Vertex, bei `CornerOn.Vertex` der vorhandene, sonst `add_vertex!` an ihrer Lage mit ihrer Toleranz.
2. **Edges des Bodys teilen:** [`split_edges!`](einpraegen.md#edges-teilen) an jeder Ecke mit `CornerOn.Edge`, mit ihrem Vertex: die Kanten der Träger an den Hinweispunkten, die verrundeten Edges an den Auslaufpunkten aus A, die Enden der Stücke `OnEdge`. Das stellt keine neue geometrische Frage: Die Stellen hat B2 bestimmt, und die Edges des Bodys und die Randkurven des Sheets teilen sich danach die Vertices.
3. **Randkurven:** Für jede Kurve `OnEdge` das Stück der vorhandenen Edge zwischen ihren Ecken, nach Schritt 2 eine ganze Edge. Für jede andere `add_edge!(curve, t0, t1, start, end, tol)` mit den Vertices ihrer Ecken; ohne Ecken eine Ring-Edge.
4. **Sheet-Stücke:** je Stück ein `FaceSpec` mit seiner Surface, seinem Facing und je `SheetLoop` einem `LoopSpec` aus den Edges der Kurven, mit `direction` und `pcurve` aus `SheetUse`, ausgerichtet mit [`align_loop`](geometrische-algorithmen.md#ausrichten-eines-loops).

Kosten: O(Kurven + Ecken), je Kurve eine Edge, je Ecke ein Vertex oder ein Teilen.

#### C2 Schnitte

**Kandidaten.** Die Boxen der Sheet-Stücke aus ihrer Surface über die `uv_box` ihres FaceSpec, um die Streifenbreite ihrer Kette erweitert, weil kreuzende Flächen bis zum Sheet wachsen. Die Boxen der Faces, Edges und Vertices des Bodys aus der [Auswertung](auswertung.md#bounding-boxes), die der Randkurven des Sheets aus `Curve.box`, alle in einem [`BoxTree`](numerik.md#raumlicher-index). Kandidaten sind die Paare mit überlappenden Boxen, nach Art und dann nach Index sortiert, und immer die Faces an den Vertices, an denen Ketten mit Kappe oder Gehrung enden. Nie gefragt werden die Träger eines Stücks und ihre Edges und Vertices: Sie berühren das Stück nur entlang der Kontaktkurve, tangential, und wo ihre Kanten die Kontaktkurve kreuzen, liegen schon die Ecken aus B2. Ebenso wenig die verrundeten Edges.

**Ereignisse**, jedes Paar einmal, parallel, jedes Ergebnis in seinem Platz:

| Paar | Frage | Punkt mit den Trägern |
|---|---|---|
| Vertex des Bodys × Sheet-Stück | [`VertexRef.on_face`](face-algorithmen.md#vertices-und-edges-gegen-ein-face) mit dem `FaceSpecRef` des Stücks | `OnVertex`, `OnPiece` |
| Edge des Bodys × Sheet-Stück | `EdgeRef.intersect_face` mit dem `FaceSpecRef` des Stücks | `OnEdge`, `OnPiece` an jedem Durchstoß- und Berührpunkt. Ein Abschnitt (die Edge liegt im Inneren des Stücks auf ihm) ist nicht unterstützt: `IntersectionFailed` mit `Coincident` |
| Fortsetzung einer Edge des Bodys × Sheet-Stück | [`Curve.intersect_surface`](geometrische-algorithmen.md#schnitt-von-curve-und-surface) der Curve der Edge jenseits ihres Vertex v, bis `BLEND_EXTENSION_LIMIT` Streifenbreiten weit, über die `uv_box` des Stücks; Punkte mit `classify` im Stück, `Inside` bleibt | `Beyond(v, edge, t)`, `OnPiece`. Gefragt nur für Edges, deren Vertex v auf einem Träger des Stücks liegt und die selbst nicht im Loop dieses Trägers liegen: die Kanten, die vom Träger weg führen und wachsen müssen, wenn v im Streifen liegt |
| Randkurve des Sheets (`Cross`, `Free`) × Face des Bodys | `Curve.intersect_surface` mit der Surface des Face über ihre `uv_box`, erweitert wie der Suchbereich in [Verlängern](#verlangern); nicht im Face beschnitten, weil das Face bis dorthin wachsen kann | `OnEdge`, `OnFace` |
| Randkurve des Sheets × Sheet-Stück einer anderen Kette oder Edge | `EdgeRef.intersect_face` mit dem `FaceSpecRef` des Stücks. Für eine Kontaktkurve auf einem Face F nur, wenn F nicht auch Träger des anderen Stücks ist; sonst ist die Stelle die Kreuzung der beiden Kontaktkurven aus B6, schon eine Ecke | `OnEdge`, `OnPiece` |

Jede Frage liefert nur, was im Inneren beider Objekte liegt ([Vertices und Edges gegen ein Face](face-algorithmen.md#vertices-und-edges-gegen-ein-face)); ein Treffer am Ende einer Edge oder auf dem Rand des Stücks gehört der Frage niedrigerer Dimension oder ist schon eine Ecke. So hat jede Stelle genau eine Quelle. Eine Kontaktkurve trifft ein Face, das nicht ihr Träger ist, nur auf dem Rand des Trägers; dort liegen die Ecken aus B2, und sie wird nicht gegen Faces gefragt.

**Schnittkurven**, in dieser Reihenfolge, jede Stufe parallel über ihre Paare:

1. **Sheet-Stück × Face des Bodys,** für jedes Kandidatenpaar, bei dem das Face nicht Träger des Stücks ist: [`Surface.intersect`](geometrische-algorithmen.md#schnitt-zweier-surfaces) der beiden Surfaces mit der `SearchRegion` aus der `uv_box` des Stücks und der des Face, erweitert nach [Verlängern](#verlangern). `Hints.through` sind alle Punkte, die auf beiden liegen: die Ecken des Sheets auf Edges oder Vertices dieses Face, die Ereignisse auf seinen Edges und deren Fortsetzungen und die Ereignisse der Randkurven des Stücks auf diesem Face. Die Äste sind an ihnen geteilt; ein Teilstück bleibt, wenn `classify` des Stücks an seiner Mitte `Inside` liefert. Im Face wird nicht beschnitten, weil das Face bis zum Sheet wachsen kann. Enden ohne Hinweis (`Junction`, `Touching`, `Boundary`) werden neue Punkte mit `OnPiece` und `OnFace`. Ein Ende `Boundary(limit)` wird im Schnitt vermerkt; der Blend scheitert daran erst, wenn er diesen Schnitt in C5 braucht, mit `CannotExtend`. Zwischen Sheet und Träger gibt es keinen numerischen Schnitt: Blend und Träger berühren sich tangential, der Tracer wäre dort schlecht konditioniert, und die Kontaktkurve ist der Schnitt.
2. **Kreuzungen auf einem Face:** Für jedes Face des Bodys und jedes Paar seiner Schnitte aus Stufe 1 von verschiedenen Ketten oder Edges [`Curve.intersect_curve`](geometrische-algorithmen.md#schnitt-zweier-curves) der beiden Kurven. Jede Kreuzung ist ein Punkt auf drei Flächen (zwei Sheet-Stücken und dem Face), z. B. dort, wo eine Gehrung auf eine Kappe trifft; beide Schnitte werden dort geteilt. **Im Keil des anderen:** Von den vier Teilen an einer Kreuzung T der Schnitte von S_i und S_j fällt jedes Teil von S_i weg, das von T aus auf die Seite der Kante von S_j läuft (Tangente in T mal Normale von S_j, nach der Regel in [Das Sheet](#das-sheet), positiv), und ebenso umgekehrt. Es liegt im Keil von S_j, also in Material, das wegfällt, bzw. in Luft, die Material wird. Die Entscheidung ist lokal und braucht keine neue geometrische Frage, nur eine Tangente und eine Normale.
3. **Sheet-Stück × Sheet-Stück,** für Stücke verschiedener Ketten oder verschiedener Edges mit überlappenden Boxen, die keine Querkurve teilen: [`intersect`](face-algorithmen.md#schnitt-zweier-faces) der beiden `FaceSpecRef`, beschnitten in beiden Stücken. `through` sind die Kreuzungen der Kontaktkurven aus B6, die Ereignisse der Randkurven des einen auf dem anderen und die Kreuzungen aus Stufe 2. Das sind Gehrungen, auch zwischen nicht benachbarten Blends an einer Ecke, und Kerben zwischen überlappenden Streifen.

Liefert ein Schnitt einen Fehler: `IntersectionFailed` mit dem Sheet-Stück, dem Partner und dem Grund.

#### C3 Gruppen

[`PointGroups.new`](einpraegen.md#punkte-gruppieren) über alle Punkte der Tabelle, dazu die vorhandenen Vertices des Bodys, deren Box (um ihre Toleranz erweitert) die Box eines Punkts trifft. `vertex` eines Mitglieds ist sein Träger `OnVertex`, falls es einen hat. `owner` ist 0 für die Vertices des Bodys vor der Operation und leer für die Vertices, die der Blend in C1 angelegt hat: Zwei Vertices des Bodys in einer Gruppe heißen, dass der Body ein Detail unter der Mindestgröße hat; zwei Ecken des Sheets dürfen zusammenfallen. `links` braucht es nicht: Die Enden der Schnitte sind schon Punkte der Tabelle, und Punkte auf demselben Vertex verbindet `vertex`.

Danach je Gruppe: Hat sie mehrere Vertices, werden die übrigen mit `merge_vertices!` in den, der bleibt, vereinigt, mit der Toleranz der Gruppe; hat sie einen, bekommt er die Toleranz der Gruppe (`VertexMut.set_tol!`). Hat sie keinen und endet an ihr ein Schnitt, liegt sie mit `OnEdge` auf einer Edge oder mit `Beyond` auf der Fortsetzung einer Edge, bekommt sie einen mit `add_vertex!`. Eine Gruppe nur aus Berührpunkten bekommt keinen; sie wird in C6 geprüft.

Scheitern: `ToleranceExceeded`, `BelowMinimumSize` aus der Gruppierung.

#### C4 Einprägen

1. **Edges teilen:** [`split_edges!`](einpraegen.md#edges-teilen) an jeder Gruppe, die mit `OnEdge` auf einer Edge liegt, Edges des Bodys wie Randkurven des Sheets. Die Loops der Sheet-Stücke werden mit `FaceSpec.with_pieces` nachgeführt. `Beyond` teilt nichts; der Punkt liegt jenseits der Edge.
2. **Träger einprägen:** Für jedes Face, das Träger ist, [`imprint_face!`](einpraegen.md#ketten-in-ein-face-einfugen) mit den Edges der Kurven `Contact` auf diesem Face, mit `on_support` als PCurve. Die Reihenfolge der Ketten, die Ansatzstellen und welche Löcher in welches Stück fallen, entscheidet das Einprägen; ein Loch, das die Kontaktkurve unterbricht, wird so zuerst mit dem Rand verbunden, dann wird geteilt.
3. **Streifen:** Die Streifen einer Kette sind die Stücke ihrer Träger, die von einer verrundeten Edge der Kette aus erreichbar sind, ohne eine Kontaktkurve dieser Kette zu überqueren und ohne ein Face zu betreten, das kein Träger der Kette ist. Ein Stück kann Streifen zweier Ketten sein, wo sich ihre Streifen überlappen. Nach einem Trägerwechsel reicht der Streifen über die glatte Kante in den nächsten Träger.

#### C5 Neu beranden

Eine **Streifen-Lane** ist eine Lane eines Face, das kein Streifen ist, auf einer Edge, deren andere Lane zu einem Streifen gehört; ausgenommen sind die Randkurven des Sheets (`Contact`, `OnEdge`), denn die werden der neue Rand. Eine **kreuzende Fläche** ist ein Face mit mindestens einer Streifen-Lane. Eine **Lücke** ist eine zusammenhängende Folge von Streifen-Lanes in einem Loop einer kreuzenden Fläche, die sich nicht verlängern lässt; besteht der ganze Loop aus Streifen-Lanes, ist er eine Lücke ohne Enden.

Für jede kreuzende Fläche C, nach ID, und jede ihrer Lücken, nach der Stelle im Face:

1. **Anker** an jedem Ende p der Lücke, in dieser Reihenfolge:
   1. Liegt p auf dem Sheet (seine Gruppe hat eine Ecke des Sheets oder einen Träger auf einem Sheet-Stück oder einer Randkurve), ist p der Anker. Das ist der Hinweispunkt, an dem die Kontaktkurve den Rand von C erreicht.
   2. Sonst wird von p aus im Loop von der Lücke weg gegangen, Lane für Lane, bis zum ersten Vertex auf dem Sheet; er ist der Anker, und die Lanes bis zu ihm gehören zur Lücke. C wird dort gekürzt, wo eine ihrer Kanten das Sheet durchstößt (die Wand einer Tasche, die tiefer ist als der Blend). Der Weg endet erfolglos, wenn er das andere Ende der Lücke erreicht.
   3. Sonst, wenn es für die Edge e der ersten Lane hinter der Lücke einen Punkt `Beyond(p, e, t)` gibt, ist dieser Punkt der Anker: C wächst. Die Kante e wird über p hinaus verlängert, mit einer Edge auf der Curve von e von p bis zum Anker, die C und das Face auf der anderen Seite von e teilen (die Wand eines Vorsprungs im Streifen eines konvexen Blends wächst bis zum Sheet hinunter).
   4. Sonst ist C **verbraucht**: Der Blend überdeckt die Fläche vollständig (die Wand eines Sacklochs, das flacher ist als der Blend).

   Eine Lücke ohne Enden hat keine Anker; ihr Weg ist geschlossen (Schritt 2).
2. **Weg:** die Schnitte auf C (aus C2, Stufe 1, nach dem Wegfall in Stufe 2), als Graph über ihre Gruppen. Gesucht ist der Weg von Anker zu Anker, bei einer Lücke ohne Enden ein geschlossener Weg, der keinen Vertex der übrigen Loops berührt. Gibt es keinen oder mehr als einen: `Unclosed(C)`. Endet ein Schnitt auf dem Weg mit `limit`: `CannotExtend(Face(C), limit)`. Ob C dabei kleiner wird (ein Loch unter einem konvexen Blend endet tiefer, der Deckel eines Quaders verliert seine Ecke) oder größer (ein Loch im Boden unter einem konkaven Blend wächst durch den Blend hindurch, der Deckel eines Winkelstücks bekommt die ausgefüllte Ecke dazu), entscheidet die Lage des Wegs, nicht eine Fallunterscheidung.
3. **Gültig:** Berührt der Weg einen Vertex von C, der nicht zur Lücke gehört, bricht der Blend in einen anderen Teil des Rands von C ein: `Breakthrough(C)`. Liegt die Mitte seiner ersten Edge bezüglich der übrigen Loops von C nicht `Inside` ([`classify_against`](face-algorithmen.md#gegen-loops-die-es-noch-nicht-gibt)), liegt der Schnitt jenseits eines anderen Rands, z. B. unter dem Boden eines Sacklochs: C ist verbraucht.
4. **Ersetzen:** Die Schnitte des Wegs werden Edges (`add_edge!` zwischen den Vertices ihrer Gruppen, die Curve geteilt, nicht kopiert, mit `deviation` als Toleranz, mindestens der linearen Auflösung), ebenso die Verlängerungen aus Schritt 1.3, jede nur einmal, auch wenn zwei Faces sie brauchen. Dann [`reroute_loop!`](topologie.md#world) von der ersten bis zur letzten Lane der Lücke mit dem Weg, bei einer Lücke ohne Enden über den ganzen Loop. Die PCurves auf C sind `on_other` der Schnitte; die Verlängerung einer Edge bekommt die PCurve der Lane von e in C, die über den ganzen Parameter der Curve definiert ist.

Kernel löschen Topologie, die der Blend vollständig überdeckt; bei uns bleibt ein Loch, das den Blend erreicht, immer erhalten und öffnet sich auf der Blend-Fläche.

**Verlorene Faces** sind die Streifen, die verbrauchten Faces und jedes Face, das danach an einer Edge an ein verlorenes Face grenzt, wo diese Edge weder eine Randkurve des Sheets noch eine Edge eines Wegs ist, wiederholt, bis keines mehr dazukommt: so der Boden eines Sacklochs, das nur an seinen verbrauchten Wänden hing. Erreicht das ein Face, das an einer Randkurve des Sheets oder einem Weg liegt, widersprechen sich zwei Entscheidungen: `Unclosed` für dieses Face.

Kosten: je kreuzende Fläche O(Lanes) für die Lücken und die Gänge entlang des Loops, ein `classify_against` je Weg und ein `reroute_loop!` je Lücke.

#### C6 Sheet-Stücke auswählen

1. **Teilen:** Die Schnitte zwischen Sheet-Stücken (C2, Stufe 3) werden Edges wie in C5. Jedes Sheet-Stück wird mit [`imprint_spec`](einpraegen.md#ketten-in-ein-face-einfugen) an den Edges der Wege, die auf ihm liegen, und an seinen Schnitten mit anderen Stücken geteilt, mit `on_piece` als PCurve. Schnitte, die in keinem Weg vorkommen, teilen nichts.
2. **Auswählen.** Am Ende hat jede Edge genau zwei Lanes entgegengesetzter Laufrichtung. Die Lanes einer Edge sind die der Faces des Bodys, die nicht verloren sind, und die geplanten der Stücke aus Schritt 1, die noch nicht entfernt sind. Zwei Stücke derselben Surface auf beiden Seiten einer Kurve durchlaufen sie gegenläufig, deshalb passt an einer Edge immer nur eines von beiden. Entschieden wird so:
   - Ein Stück an einer Kurve `Free` wird entfernt: Dort grenzt es an nichts.
   - **Im Keil eines anderen Blends,** als erste Entscheidung für jedes Teil eines Stücks S_i und jeden anderen Blend S_j der Runde: Ein Punkt im Inneren des Teils (die Mitte seines Loops in (u, v) der Blend-Fläche) liegt im Querschnitt von S_j durch diesen Punkt, innerhalb des Bereichs von S_j, zwischen den beiden Kontaktpunkten von der Mitte aus gesehen und auf der Seite der Mitte der Tangentialebenen beider Träger an ihren Kontaktpunkten, und bei einem konvexen S_j außerhalb seiner Kugel (weiter als r plus die lineare Auflösung von der Mitte), bei einem konkaven innerhalb (näher als r abzüglich der linearen Auflösung). Der Keil eines konvexen Blends ist das Material zwischen Streifen und Sheet, das wegfällt; der eines konkaven die Luft seiner Ecke, die seine Kugel überstreicht und die Luft bleibt. Ein Teil dort berandet das Ergebnis nicht und wird entfernt. Die frühere Regel „innerhalb der Kugel des anderen → weg“ hatte für konvexe Blends das falsche Vorzeichen: Wo sich die Keile addieren, liegt das bleibende Teil innerhalb der Kugel des anderen und das wegfallende außerhalb (zwei Verrundungen r = 68, die sich auf der Deckfläche eines Prismas überlappen: 66,18 bzw. 68,05 von der fremden Mitte).
   - An jedem Schnitt von S_i mit S_j außer an einer Gehrung innerhalb eines gemeinsamen Trägers (die Kontaktkurven treffen sich dort jenseits der Enden beider Ketten, B6) wird von den beiden Teilen von S_i, die der Keil noch offen lässt, das entfernt, das von der Edge aus auf der Seite der Kante von S_j liegt (die Richtung ins Stück hinein, senkrecht zur Edge in seiner Tangentialebene, an der Mitte der Edge, mal Normale von S_j, positiv): Es liegt im Keil von S_j. Dieselbe lokale Regel wie in C2, Stufe 2. Dort addieren sich die Keile, und das bleibende Stück liegt nahe am Schnitt selbst innerhalb der Kugel des anderen (zwei Verrundungen auf einer Fläche, die für beide zu schmal ist; die vier Deckelkanten eines Würfels mit großem Radius); die Klassifikation allein gegen die Kugel entschiede dort falsch. An einer Gehrung innerhalb eines gemeinsamen Trägers entschiede die Seitenregel falsch: Dort liegt das bleibende Stück auf der Seite der Kante des anderen; dort entscheidet allein der Keil.
   - Eine Edge mit genau einer Lane des Bodys verlangt genau ein Stück mit entgegengesetzter Laufrichtung. Gibt es unter den übrigen Stücken an ihr genau eines, bleibt es. Am Rest eines Trägers ist das das Stück an der Kontaktkurve, an einer neu berandeten Fläche das Stück auf der Seite, auf der die Richtungen passen, an einer Gehrung das Stück des anderen Sheets.
   - Ein Stück, das bleibt, verlangt dasselbe an jeder seiner Edges. Ein Stück, an dessen Edge kein Partner mehr möglich ist (keine Lane des Bodys, alle übrigen Stücke dort entfernt oder gleich gerichtet), wird entfernt. So gehen weg: das Stück über einem Loch (seine Kontaktkurve dort ist `Free`), das Stück unter einem Vorsprung, dessen Wände bis zum Sheet gewachsen sind (die Wände haben das Stück daneben als Partner), die Stücke jenseits einer Gehrung und die Verlängerung jenseits einer Kappe.
   - Wiederholt, bis sich nichts mehr ändert. Bleibt ein Stück unentschieden oder eine Edge mit einer oder drei Lanes, ist das Ergebnis nicht mannigfaltig: `NotManifold` mit den Stellen.
3. **Prüfen:** Ein Berührpunkt oder ein tangentialer Schnitt zwischen einem bleibenden Stück und einem Face des Bodys, das nicht verloren ist, ohne gemeinsame Edge: `Touching`. Ein Schnitt, der in keinem Weg vorkommt und dessen Mitte im bleibenden Rest seines Face (`classify` nach C5) und in einem bleibenden Stück liegt: Die Flächen des Ergebnisses durchdringen sich, der Blend bricht in ein Feature ein, das nicht an den Streifen grenzt (z. B. eine Bohrung dicht unter der Kante, parallel zu ihr): `Breakthrough` für das Face.

Kosten: O(Stücke + Edges) für die Weitergabe, jede Lane einmal betrachtet; die Tests an den Schnitten zwischen Stücken kosten je eine Auswertung der Normale, die Klassifikation gegen den Keil je Teil und anderem Blend einen Querschnitt durch einen Punkt. Verworfen: der Punkt-im-Body-Test gegen den Body vor der Operation für Stücke, die nur an unentschiedene Stücke grenzen. Ein Stück im Keil eines anderen Blends liegt bei einem konvexen Blend auf beiden Seiten im alten Material, ebenso wie ein Stück, das bleibt; der Test kann die beiden nicht unterscheiden. Die Klassifikation gegen den Keil unterscheidet sie, weil Kugel und Träger eines Blends genau das Gebiet begrenzen, an das seine Fläche grenzt; der Test gegen den alten Body sieht nur Material und Luft. Verworfen ebenso: die Klassifikation allein gegen die Kugeln aller Blends der Runde. Wo sich die Keile konvexer Blends addieren, liegt das bleibende Stück nahe am Schnitt innerhalb der Kugel des anderen, und die Mitte eines Teils liegt bei großem Radius dort; der Keil liegt außerhalb der Kugel und entscheidet richtig.

#### C7 Zusammenbauen

1. **Löschen:** `remove_face!` für jedes verlorene Face. Die verrundeten Edges verlieren damit ihre letzten Lanes und werden gelöscht, kaskadierend die Vertices ohne Edges ([Löschen](topologie.md#loschen)); ein Auslauf-Vertex behält seine Kontaktkurven und bleibt. Erst löschen, dann anlegen: Sonst hätte eine Kontaktkurve zwischendurch drei Lanes (Streifen, Rest des Trägers, Sheet-Stück).
2. **Anlegen:** jedes bleibende Stück mit `add_face!` in die Shell eines Face, an dessen Edge es liegt (Träger beider Seiten liegen in derselben Shell, weil sie eine Edge teilen), mit `blend` aus seinem `SheetPiece` und seinen Loops; ein Stück, das nur an andere Stücke grenzt (eine Eckfläche), in die Shell eines Nachbarn. Den Namen liefert der Callback (siehe [Namen](#namen)).
3. **Reste:** `remove_edge!` für jede Edge, die der Blend angelegt hat (Randkurven, Schnitte, Verlängerungen) und die keine Lane bekommen hat.
4. **Glatte Edges:** Mit `EdgeMut.set_smooth!` werden als glatt festgehalten: jede Kurve `Contact` (an einer Klippenkante berührt der Blend eine Kurve, und die Edge bleibt scharf), jede Querkurve zwischen zwei Stücken desselben Blends oder zwischen den Blends tangential anschließender Edges einer Kette, jede Edge zwischen einer Eckfläche und ihren Nachbarn (Kugel oder [Eckfläche](geometrische-algorithmen.md#eckflache-eines-blends)) und jede Verlängerung einer Edge, die selbst glatt ist. Gehrungen, Kappen und die Schnitte mit kreuzenden Flächen bleiben scharf.
5. **Shells:** `regroup_shells!`, falls eine Shell zerfallen ist, was nur mit verbrauchten Faces geht.

Dann die Namen ([Namen](#namen)).

### D Prüfen

`check_topology` nach jeder Runde ([Invarianten](topologie.md#invarianten)). Während der Entwicklung `deep_check` ([Prüfung](auswertung.md#prufung)): Es meldet insbesondere Faces unter der Mindestgröße, etwa den Rest eines Trägers, wenn der Radius knapp unter der Breite des Face liegt, als `FaceTooNarrow`, und zwei Edges eines Face, die sich näher kommen als die Mindestgröße, ohne einen Vertex zu teilen, als Taille (`Waist`): der Blend über den Grat zweier Rohre, deren Radien fast gleich sind, wird am Scheitel schmaler als die Mindestgröße, ohne auszulaufen. Ein Face, das an einem Vertex spitz zuläuft, ist dagegen nicht schmal; das Maß ist die größte einbeschriebene Breite, nicht die kleinste ([Prüfung](auswertung.md#prufung)). Jedes davon ist ein Scheitern des Features mit Stelle, kein stilles Ergebnis mit einem Splitter.

## Verlängern

Verlängert wird nichts. Jede Surface und jede Curve ist über ihr Face bzw. ihre Edge hinaus definiert, auch ein NURBS über seinen Knotenbereich hinaus ([Fortsetzung](geometrie.md#fortsetzung)). Ein Face, das wächst, bekommt in C5 mit `reroute_loop!` einen größeren Ausschnitt derselben Surface; ein Sheet, das über das Ende der Kette hinausreicht, ist ein größerer Ausschnitt derselben BlendSurface, deren Kante, Träger und Verlauf ebenso fortgesetzt sind. Es entsteht kein neues Objekt, nichts wird ausgetauscht, die PCurves auf der Fläche gelten weiter, und Faces, die dieselbe Surface teilen, sehen dieselbe Fläche.

Festzulegen bleibt, wie weit der Blend sucht:

| Wo | Was wächst | Wie weit gesucht wird |
|---|---|---|
| Sheet über das Ende der Kette hinaus (B4), Kappe oder Gehrung | das Sheet, mit Kante und Trägern als Bestandteilen | aus der Geometrie am Vertex: eine Streifenbreite über den fernsten Kappen-Punkt w · cot γ hinaus, mindestens `BLEND_EXTENSION_LIMIT` Streifenbreiten, höchstens bis zum Ende des regulären Bereichs (siehe [B4](#b-geometrie)) |
| Kerbe (B2) | der Träger L über e′ hinaus | bis zur Kontaktkurve, höchstens eine Streifenbreite senkrecht zu e′ |
| Kreuzende Fläche, die wächst (C2, C5): Deckel unter einem konkaven Blend, Lochwand unter einem konkaven Blend, Wand eines Vorsprungs unter einem konvexen Blend, Fläche hinter einer Kerbe | ihr Face über die verlorene Kante hinaus | bis der Schnitt die Anker verbindet ([C5](#c5-neu-beranden)), höchstens `BLEND_EXTENSION_LIMIT` Streifenbreiten |
| Kante zwischen zwei kreuzenden Flächen, die an einem Vertex im Streifen endet (C2, C5): die Kante zwischen zwei Wänden eines Vorsprungs | ihre Curve über den Vertex hinaus | bis zum Sheet, höchstens `BLEND_EXTENSION_LIMIT` Streifenbreiten |

Eine kreuzende Fläche, die schrumpft (jede Kappe eines konvexen Blends, jede Lochwand unter einem konvexen Blend), wächst nie: Der Schnitt liegt in ihrem alten Face.

**Suchbereich.** Für eine kreuzende Fläche die `uv_box` ihres Face, auf jeder Seite um die Parameterlänge erweitert, die dort `BLEND_EXTENSION_LIMIT` Streifenbreiten im Raum entspricht (die Streifenbreite geteilt durch die kleinste Länge der Ableitung quer zum Rand, konservativ); für das Sheet an einem Kettenende in u bis dorthin, wo die Bogenlänge der Kante jenseits des Endes die Reichweite aus B4 erreicht. Im Raum begrenzt die Box des Streifens, um dieselbe Länge erweitert. Die geometrischen Algorithmen beschneiden den Suchbereich auf `domain` und melden, wo das einen Ast beendet ([Ohne geschlossene Form](geometrische-algorithmen.md#ohne-geschlossene-form)).

**Scheitern.** Endet der Bereich einer Fläche oder Kurve, bevor der Blend hat, was er braucht (eine NURBS-Fortsetzung faltet sich, ein Pol, die Kante endet in einem Sonderpunkt, kein Querschnitt mehr), scheitert er mit `CannotExtend(what, why)`, mit dem Grund aus `DomainLimit`. Das geschieht nur, wenn ein Ast oder eine Kontaktkurve, die der Blend braucht, dort endet: Eine Fläche, die sich weit draußen faltet, stört nicht, solange der Schnitt vorher liegt.

Die Form der Fortsetzung legt die Geometrie fest: C2 mit abklingender Krümmung. Die Fortsetzung ist nie die vom Anwender entworfene Form, sondern Material, das der Blend hinzufügt oder freilegt, und kurz.

## Beispiel: Innenkante eines Winkelstücks

L-Profil in der xy-Ebene, Dicke t, extrudiert in z von 0 bis d. Die Innenkante E = W ∩ F zwischen der Innenseite des Steges W (Ebene x = t) und der Innenseite des Bodens F (Ebene y = t) ist konkav; ihre Vertices V0 und V1 liegen auf den Deckeln Cap0 (z = 0) und Cap1 (z = d), je mit drei Edges: E und die beiden konvexen Kanten W ∩ Cap bzw. F ∩ Cap. Aufruf mit `Circular(Constant(r))`, r kleiner als beide Schenkel.

- **A:** E hat zwei Lanes in W und F; Öffnung konkav, konstant; r über der Mindestgröße. Keine tangentiale Fortsetzung an V0, V1 → Kette [E], beide Vertices k = 1 mit scharfer Öffnung → Ende. Eine Runde.
- **B:** `Surface.blend(W, F, Circular(r), E, 0, d, on_supports = true)`, beide Seiten der Mitte nach B1 in der Luft (konkav). E ist eine Line, W und F sind Planes, also Translation entlang z: Die Mitte ist der Schnitt der um r versetzten Ebenen x = t+r und y = t+r, die Fläche ein Cylinder mit Achse (t+r, t+r, z) und Radius r, ohne Newton und ohne Fit. Die Kontaktkurven sind die Linien y = t+r auf W und x = t+r auf F; gegen die Loops verfolgt treffen sie nur W ∩ Cap0, W ∩ Cap1 bzw. F ∩ Cap0, F ∩ Cap1, bei z = 0 und z = d, also am Kettenende. Die Hinweispunkte sind P_W0 = (t, t+r, 0), P_F0 = (t+r, t, 0), P_W1, P_F1. Das Sheet ist ein Stück B über z ∈ [−2r, d + 2r] (Streifenbreite r, `BLEND_EXTENSION_LIMIT` = 2), mit acht Randkurven: K_W von P_W0 nach P_W1 (`Contact(W)`), K_F (`Contact(F)`), die vier Fortsetzungen der Kontaktkurven jenseits der Hinweispunkte und die beiden Querkurven bei z = −2r und z = d + 2r (alle `Free`). Acht Ecken: die vier Hinweispunkte (`CornerOn.Edge` auf den Deckelkanten) und die vier Ecken der Verlängerung (`Nothing`). `facing` von B ist `Inward` (konkav).
- **C1:** Vier neue Vertices an den Hinweispunkten, `split_edges!` der vier Deckelkanten dort, vier Vertices an den Ecken der Verlängerung; Edges für K_W, K_F und die sechs Kurven `Free`; B als FaceSpec mit einem Loop aus acht Lanes.
- **C2:** Kandidaten sind Cap0 und Cap1; W und F sind Träger und werden nicht gefragt. Ereignisse gibt es keine: Die Deckelkanten kreuzen den Rand von B an seinen Ecken, und die Kurven `Free` treffen die Deckel nur in ihren Endpunkten. B × Cap0 ist Plane × Cylinder in geschlossener Form, der Kreis bei z = 0, an P_W0 und P_F0 geteilt (`Hints.through`); der Viertelbogen A0 um (t+r, t+r, 0) liegt in B, der Rest des Kreises außerhalb und fällt weg. Ebenso A1.
- **C3:** Die Enden der Bögen gehören zu den Gruppen der Hinweispunkte; neue Vertices gibt es keine. V0, V1 bleiben vorerst.
- **C4:** `imprint_face!(W, [K_W])`: K_W beginnt und endet auf dem Loop von W, also `split_face!`, W zerfällt in den Streifen S_W (t ≤ y ≤ t+r, an E) und den Rest W′. Ebenso F in S_F und F′.
- **C5:** Cap0 hat zwei Streifen-Lanes, die Stücke P_W0 → V0 und V0 → P_F0 der Deckelkanten, deren andere Seite S_W bzw. S_F ist: eine Lücke von P_W0 nach P_F0. Beide Enden liegen auf dem Sheet, sie sind die Anker. Der Weg ist A0. `add_edge!` für A0, `reroute_loop!` ersetzt im Loop von Cap0 die Lanes P_W0 → V0 → P_F0 durch A0; Cap0 wird größer, der konkave Blend füllt die Innenecke des Deckels. Ebenso Cap1 mit A1. Verloren sind S_W und S_F.
- **C6:** `imprint_spec(B, [A0, A1])` teilt B in das Mittelstück B_m und die beiden Verlängerungen. Die Verlängerungen liegen an Kurven `Free` und werden entfernt. W′ verlangt an K_W ein Stück mit entgegengesetzter Richtung, das ist B_m; ebenso F′ an K_F, Cap0 an A0 und Cap1 an A1. Alle Edges haben zwei Lanes.
- **C7:** `remove_face!` für S_W und S_F löscht E, die Stücke der Deckelkanten an V0 und V1 und kaskadierend V0, V1. `add_face!` für B_m mit den Lanes K_W, A1, K_F, A0 und `blend = Section(Circular(r))`, Name `Blend [E]`. `remove_edge!` für die sechs Kurven `Free` und mit ihnen die vier Ecken der Verlängerung. K_W und K_F werden glatt. Die neuen Edges und Vertices bekommen ihre Namen am Ende des Features aus den Faces.
- **D:** W′ hat die Breite b − t − r, F′ a − t − r; liegt eine unter der Mindestgröße: `FaceTooNarrow`.

Acht Faces werden neun: W′, F′, B_m, zwei größere Deckel, vier unveränderte. Stünde Cap0 schräg zu E, lägen die Hinweispunkte jenseits von z = 0, und der Bogen A0 wäre ein Stück einer Ellipse; sonst ändert sich nichts. Wäre Cap0 ein ungetrimmtes Patch, dessen Bereich an den Kanten zu W und F endet, läge die ausgefüllte Ecke jenseits von zwei Seiten seines Knotenvektors, in der Fortsetzung seiner Surface an der Ecke beider Seiten. C2 fände A0 dort ohne weiteren Schritt, und Cap0 wüchse in C5 hinein; nur wenn sich die Fortsetzung vorher faltete, endete A0 mit `Boundary(limit)`, und der Blend schlüge in C5 mit `CannotExtend` fehl.

## Topologie-Methoden

| Methode | Schritt |
|---|---|
| `add_vertex!`, `add_edge!`, `split_edge!` (über `split_edges!` des [Einprägens](einpraegen.md#edges-teilen)) | C1, C3, C4 |
| `merge_vertices!`, `VertexMut.set_tol!` | C3 |
| `split_face!`, `cut_ring!`, `join_loops!` (über `imprint_face!` des [Einprägens](einpraegen.md#ketten-in-ein-face-einfugen)) | C4 |
| `reroute_loop!` | C5 |
| `FaceSpec.split`, `join_loops`, `cut_ring` (über `imprint_spec`) | C6 |
| `remove_face!`, `add_face!` mit `blend`, `remove_edge!`, `EdgeMut.set_smooth!`, `regroup_shells!` | C7 |

`reroute_loop!` (auch über einen ganzen Loop), `remove_edge!`, `FaceSpec` und `blend` an `add_face!` sind für den Blend hinzugekommen ([World](topologie.md#world), [Geplante Faces](topologie.md#geplante-faces), [Handles](topologie.md#handles)).

## Namen

Neue Faces: `Blend [Edge]` für jedes Stück der Blend-Fläche einer Edge, auch nach Trägerwechsel, Klippenkante oder Teilung durch ein Loch (Stücke mit demselben Namen unterscheidet das Feature am Ende als Twins, siehe [Vergabe durch die Features](naming.md#vergabe-durch-die-features)), `Corner [Vertex]` für Eckflächen, `End [Edge, Vertex]` für End-Faces (B4). Die beiden Teile einer am Auslaufpunkt geteilten Edge zählen als eine Edge der Spezifikation; ihre Blend-Stücke heißen gleich. Alle Stücke von Trägern und kreuzenden Flächen tragen den Namen ihres Originals ([Namen an den Objekten](naming.md#namen-an-den-objekten)). Neue Edges (Kontaktkurven, Querkurven, Gehrungen, Kappen, Schnitte mit kreuzenden Flächen) und Vertices bekommen ihre Namen am Ende des Features aus den Faces, an denen sie liegen; ein Auslauf-Vertex behält seinen. Der Callback liefert nur Namen für `BlendCell`; fehlt einer: `Unnamed`.

**Die IDs in `BlendCell` sind Objekte des Bodys vor der Operation.** Der Callback läuft in C7, nachdem die verrundeten Edges gelöscht sind; das Feature schlägt die Namen deshalb im Eingangszustand nach, und das geht nur mit IDs, die es dort gibt. Für die beiden Fälle, in denen ein Blend-Face an einem Objekt entsteht, das die Operation selbst angelegt hat, gilt:

- **Eckfläche der zweiten Runde:** Der gemischte Knoten wurde in Phase A am ursprünglichen Vertex klassifiziert, auch wenn die erste Runde ihn gelöscht und an seiner Stelle neue Vertices angelegt hat. `Corner` nennt diesen ursprünglichen Vertex.
- **Abgetrenntes Stück einer Edge der Spezifikation:** Trennt die erste Runde mit `split_edge!` ein Stück ab, das eine neue ID bekommt, meldet sein Blend-Stück die Edge der Spezifikation, aus der es stammt, über die Abbildung der Runden (siehe [Phasen](#phasen)).
- **Mitgenommene Kappenkante der ersten Runde:** Eine Edge, die die erste Runde angelegt hat und die zweite über `propagate` in eine Kette aufnimmt, hat im Eingangszustand keinen Namen. Ihr Blend-Stück meldet die Edge der Spezifikation, an die sie in der Kette anschließt: die vorangehende in Richtung der Kette, am Anfang der Kette die folgende. Die Stücke heißen dann gleich und werden als Twins unterschieden, wie Stücke nach einem Trägerwechsel.

## Fälle

Was ein Blend können muss, und wo das Verfahren es erledigt. Alle Fälle ohne Fehlernamen in der Spalte „Behandlung“ bauen; die mit Fehlernamen scheitern benannt an einer benannten Stelle, weil das Modell den Blend nicht zulässt. Die Spalte „Woher“ nennt die Quelle des Falls: dokumentierte Fehler anderer Kernel oder deren dokumentierte Behandlung.

| Fall | Behandlung | Phase | Woher |
|---|---|---|---|
| Eine Edge zwischen zwei Faces, zwei Enden an Dreikant-Vertices (Innenkante eines Winkelstücks) | Kappe durch den Deckel, siehe [Beispiel](#beispiel-innenkante-eines-winkelstucks) | B4, C5 | Grundfall |
| Ring-Edge (Deckel eines Zylinders), geschlossene Kette | Keine Enden, Sheet periodisch, Kontaktkurven geschlossen mit Windungszahl, mit `cut_ring!` in die Träger eingeprägt, keine Naht ([Periodische Flächen](geometrie.md#periodische-flachen)) | B, C4 | Kernel scheitern an der Nahtkante der geschlossenen Edge |
| Kette tangential anschließender Edges | Ketten in A, Querkurven an den Vertices, Stücke schließen G1 an | A, B | Standard in allen Kerneln |
| Grat zweier Rohrbögen (Halbkreise, entlang Teilkreisen gesweept, verschiedene Radien) auf einer Bodenebene | Träger sind Tori, die Kante eine IntersectionCurve, Öffnung variabel aber nie `Smooth` (innere Tangentialität zweier Rohre mit Achsen in der Bodenebene ist nur auf dem Boden möglich); Kontaktkurven periodisch verfolgt; der Grat kommt am Boden senkrecht an, Kappe durch den Boden ohne Verlängerung; Boden wächst | A, B2, C4 | Testfall dieser Architektur |
| Grat endet an der schrägen Endkappe des durchstoßenden Rohrs | Hinweispunkte jenseits des Kettenendes, Sheet bis dorthin gebaut, Kappe eine Plane | B4, C2 | Testfall dieser Architektur |
| Grat zweier Rohre mit fast gleichen Radien | Blend wird am Scheitel schmaler als die Mindestgröße, ohne auszulaufen: Taille, `deep_check` | D | Testfall dieser Architektur |
| Loch unterbricht die Kontaktkurve | `join_loops!` vom Rand zum Loch, dann `split_face!` ([Ketten in ein Face einfügen](einpraegen.md#ketten-in-ein-face-einfugen)) | C4 | Architektur |
| Radius knapp unter der Breite | Restface unter der Mindestgröße: `FaceTooNarrow` | D | Onshape „small faces that shrink“ |
| Edge der zweiten Runde verschwindet in der ersten vollständig | `Consumed(edge)` | Runden | Architektur |
| Ende, dessen nächste Kante fast tangential zur Kette steht | Der Sinus des Winkels zwischen Kette und nächster Kante liegt unter `CAP_MIN_SINE`: keine Kappe; End-Face als Rückfall, sonst `NoCap(vertex)`; die Kante gehört in die Kette, das wählt das Feature | B4 | |
| Chamfer an einer Ecke | Gehrung, drei Ebenen treffen sich in einem Punkt | C | |
| Bohrung dicht unter der Kante, die nicht an den Streifen grenzt (z. B. parallel zur Kante) und in die der Blend einbricht | `Breakthrough(face)` | C5, C6 | Architektur: Die Lochwand ist keine kreuzende Fläche; ihren Einbruch aufzulösen bräuchte eine Klassifikation nach innen und außen statt des Neuberandens |

## Verworfene Alternativen

- **Blend als Boolean mit einem Keil-Körper.** Der Keil zwischen Streifen und Sheet als Solid, konvex abgezogen, konkav vereinigt. Scheitert am Loch unter einem konkaven Blend: Die Vereinigung füllt das Loch. Das Neuberanden kreuzender Flächen ist die Regel, die Kernel („notch“) tatsächlich anwenden, und sie ist für beide Konvexitäten dieselbe.
- **Das Sheet mit dem Boolean anheften.** Der Boolean wählt nach innen und außen bezüglich eines Werkzeugs, ein Sheet hat kein Innen, und die Auswahl wäre ohnehin eine eigene. Er prägt jeden Operanden für sich ein und vereinigt die Edges erst nach der Auswahl; die Sheet-Stücke bräuchten dafür eigene Kopien der Kontaktkurven, die danach wieder zu vereinigen wären. Und das Neuberanden kreuzender Flächen (ein Loch wächst durch den Blend, eine Kante wird bis zum Sheet verlängert) ist keine Frage von innen und außen. Gemeinsam haben beide Operationen nur die Bausteine im [Einprägen](einpraegen.md).
- **Edges nacheinander verrunden.** Jeder Blend ein eigener Schnitt. Dann hängt das Ergebnis an jeder Ecke von der Reihenfolge ab, und Gehrungen gleicher Konvexität wären Sonderfälle. Gemeinsames Anheften je Runde macht die Reihenfolge nur dort sichtbar, wo sie es sein muss: bei gemischter Konvexität.
- **Teilergebnisse.** Verletzt [Fehlschläge](naming.md#fehlschlage) und hinterließe ein Modell, in dem eine Referenz auf eine Edge stillschweigend ins Leere geht.
- **Vertices mit vier und mehr Kanten und teilweiser Verrundung ablehnen.** Die Regel schützt eine Eckflächen-Konstruktion, die wir dort gar nicht anwenden; mit Gehrungssemantik ist der Vertex ein Schnitt wie jeder andere, und das Ergebnis entspricht dem, was der Anwender erwartet: Die scharfe Kante läuft hoch, bis die Blends der Nachbarn sie abschneiden.
- **Auslauf als Fehler.** Ein Blend, der auf Breite null ausläuft, ist die exakte Verrundung an einer Stelle, an der die Faces tangential werden; die Fläche bleibt regulär, nur ihr Ausschnitt endet spitz, wie jedes Face an einem Vertex. Ein Fehler zwänge den Anwender, ein Kreuzgewölbe gleicher Radien künstlich zu verstimmen.
- **Immer Gehrung an Ecken.** Einfacher, aber jede Verrundung mit drei Kanten an einer Ecke hätte Knicke. Die Kugel ist exakt und billig, der Setback-Patch ist der Preis für ungleiche Radien.
- **Verlängern als neues Objekt**, das das Face mit `set_surface!` bekommt, mit Verlängerung in Schritten, bis der Schnitt reicht. Faces und Kurven, die die alte Surface teilen, sähen danach eine andere Fläche als das gewachsene Face; die exakten Fälle, die am geteilten Objekt erkennen, dass eine Kurve auf einer Fläche liegt, griffen nicht mehr; jede Operation müsste die Ersetzungen einsammeln und eintragen; und eine Blend-Fläche, deren Kante eine Schnittkurve auf einem NURBS-Träger ist, bräuchte eine Kette von Verlängerungen über ihre Bestandteile. Mit der [Fortsetzung](geometrie.md#fortsetzung) als Teil jeder Fläche fällt das alles weg.
- **Polynomiale Fortsetzung.** Siehe [Fortsetzung](geometrie.md#fortsetzung-eines-nurbs): Ein Polynom vom Grad p wächst wie s^p und faltet oder schlingt sich schnell.
- **Verlängerung als eigenes Face** mit glatter Edge zur alten Fläche. Hält die Originalgeometrie unberührt, erzeugt aber an jedem Deckel ein Face und eine Edge, die der Anwender nicht angefordert hat, und das wandert in alle Namen.
- **Fast tangentiale Ketten fortsetzen** (Winkel bis etwa 5°). Die Blends passen am Vertex nicht aufeinander, der Fehler wandert in die Toleranz der Edge. Bei uns wählt das Feature die Kette, und die Operation verrundet, was tangential ist.
- **Spring Curves abtasten und als Punkte gegen Faces testen** statt sie in (u, v) gegen die Loops zu schneiden. Übersieht kurze Überläufe zwischen zwei Stützstellen.
- **Punkt-im-Body-Test für jedes Sheet-Stück** statt der kombinatorischen Auswahl. Der Test gegen den alten Body kann die Regel „ein Loch bleibt offen“ nicht ausdrücken: Über einem Loch ist auf beiden Seiten des Sheets Luft, und trotzdem geht das Stück weg, weil die Lochwand durch den Blend hindurch wächst. Die Weitergabe über die Lanes trägt diese Entscheidung von der Lochwand zum Sheet. Auch für die Stücke zwischen zwei Gehrungen taugt er nicht: Ein Stück im Keil eines anderen Blends liegt auf beiden Seiten im alten Material, genau wie ein Stück, das bleibt. Dort entscheiden die Klassifikation gegen den Keil und die Regel am Schnitt der beiden Sheets ([C6](#c6-sheet-stucke-auswahlen)).

## Konstanten

Modul: Blend (Operationen).

| Konstante | Wert | Bedeutung | Begründung |
|---|---|---|---|
| `BLEND_EXTENSION_LIMIT` | 2 | Untergrenze der Reichweite eines Sheets über das Ende seiner Kette hinaus (die Reichweite selbst folgt aus der Geometrie am Vertex, B4) und Reichweite einer kreuzenden Fläche über ihr Face hinaus, als Vielfaches der Streifenbreite (siehe [Verlängern](#verlangern)) | Alles, was ein Sheet trifft, liegt innerhalb einer Streifenbreite vom Streifen; eine Kappe quer zur Kante kreuzt die Kontaktkurven am Kettenende, und eine Breite darüber hinaus hält ihren Schnitt im Inneren des Sheets. |
| `CAP_MIN_SINE` | `LINEAR_RESOLUTION` / `MAX_LOCAL_TOL` = 0,01 | Kleinster Sinus des Winkels zwischen der Verlängerung der Kette und der Kante eines Trägers am Vertex (bzw. ihrer Fortsetzung), unter dem keine Fläche den Blend kappt (`NoCap`) | Die Fläche durch die Kante schneidet das Sheet etwa unter diesem Winkel; ein Fehler der linearen Auflösung verschiebt den Schnitt um ihn geteilt durch den Sinus, und ein Vertex dort trüge höchstens `MAX_LOCAL_TOL`. Das sind etwa 0,57°. |
| `VERTEX_PROBE_SHARE` | 0,01 | Wie weit jenseits eines Vertex des Trägers eine Kontaktkurve verfolgt wird, um die Fläche zu finden, in die sie dort eintritt (B2), als Anteil der Streifenbreite | Die Flächen eines Trägerwechsels schließen G1 an; die Fortsetzung des Trägers weicht von der Fläche, in die sie eintritt, um das Quadrat dieses Abstands mal der Krümmung ab. Ein Hundertstel liegt weit jenseits der Toleranz des Vertex und so nah, dass keine andere Fläche dazwischen liegt, solange jede Fläche am Vertex mindestens ein Hundertstel der Breite breit ist. |
| `SETBACK_MARGIN` | 0,1 | Zuschlag auf den berechneten Setback, als Anteil der Streifenbreite | Ohne Zuschlag läge die Querkurve genau durch den Schnittpunkt der Kontaktkurven, und die Verbindungskurve der Eckfläche hätte die Länge null; ein Zehntel ist unauffällig und gibt dem Fit einen Rand. |
| `CONVEXITY_SAMPLES` | 8 | Stützstellen je Edge für die Öffnung, zusätzlich zu den Knoten einer NURBS-Kurve | Die Öffnung ist zwischen G1-Flächen glatt; zwei Nullstellen zwischen benachbarten Stützstellen hießen, dass die Faces innerhalb eines Achtels der Kante zweimal tangential werden, und ein Blend dazwischen läge unter der Mindestgröße. Der Solver verfeinert zwischen den Stützstellen. |

Die Winkelauflösung für „tangential“ und die Mindestgröße stehen im [Toleranzmodell](toleranzen.md#globale-genauigkeit).

## Fehler

```
enum BlendError
  # Phase A
  LaminarEdge(EdgeId edge)                # Edge mit einer Lane
  SlitEdge(EdgeId edge)                   # Beide Lanes im selben Face
  SmoothEdge(EdgeId edge)                 # Faces tangential entlang der ganzen Edge, nichts zu verrunden
  CannotRunOut(EdgeId edge, f64 t)        # Chamfer oder Conic an einer Stelle, an der die Öffnung Smooth wird: keine Tiefe bzw. ein Pol
  TooSmall(EdgeId edge)                   # Das Minimum eines Verlaufs liegt unter der Mindestgröße
  ChainConflict(VertexId vertex)          # Zwei Ketten setzen sich tangential ineinander fort, mit verschiedenen Querschnitten
  Consumed(EdgeId edge)                   # Zweite Runde: Die Edge ist in der ersten Runde vollständig verschwunden
  # Phase B
  TooBig(EdgeId edge, f64 t)              # Kein Querschnitt bei t oder Kontaktkurve läuft rückwärts
  Overflow(EdgeId edge, EdgeId crossed)   # Überlauf über crossed ohne erlaubte Auflösung
  CannotExtend(ExtendTarget what, DomainLimit why) # Eine Fläche oder Kurve müsste über das Ende ihres Bereichs hinaus wachsen; why: warum er dort endet
  NoCap(VertexId vertex)                  # Keine Fläche am Vertex durchquert das Band des Sheets innerhalb der Reichweite aus B4, und das End-Face schließt den Blend nicht
  CornerFailed(VertexId vertex)           # Setback über der Länge einer Edge, oder CornerPatch.new scheitert (Ecke zu steil, Ring schneidet sich, Fit konvergiert nicht)
  # Phase C
  IntersectionFailed(BlendCell sheet, SewPartner other, IntersectionError why)
                                          # C2: Ein Schnitt konvergiert nicht, oder eine Edge des Bodys liegt im Inneren eines Sheet-Stücks auf ihm
  ToleranceExceeded(Vec3 position, f64 needed)   # C3: Eine Gruppe bräuchte eine Toleranz über MAX_LOCAL_TOL
  BelowMinimumSize(VertexId a, VertexId b)       # C3: Zwei Vertices des Bodys fallen in eine Gruppe
  Unclosed(FaceId face)                   # C5: Für eine Lücke im Rand der kreuzenden Fläche gibt es keinen oder mehr als einen Weg
                                          # über die Schnitte mit dem Sheet, oder das Face wäre zugleich verloren und neu berandet
  Breakthrough(FaceId face)               # C5, C6: Der Blend bricht in einen Teil des Rands von face ein, der nicht am Streifen liegt
  NotManifold(Vec3 at[])                  # C6: Nach der Auswahl hätten Edges eine oder drei Lanes; at: die Mitten dieser Edges
  Touching(FaceId face, BlendCell sheet)  # C6: Ein bleibendes Sheet-Stück berührt ein bleibendes Face ohne gemeinsame Edge
  Unnamed(BlendCell cell)                 # C7: Der Callback hat für ein Face keinen Namen geliefert
end

enum SewPartner
  # Womit ein Sheet-Stück in C2 geschnitten wurde, für die Meldung
  Face(FaceId face)
  Edge(EdgeId edge)
  Vertex(VertexId vertex)
  Sheet(BlendCell cell)                   # Ein Stück eines anderen Sheets bzw. einer anderen Edge
end

enum ExtendTarget
  Face(FaceId face)                       # Die Surface des Face
  Edge(EdgeId edge)                       # Die Curve der Edge
end
```

Alle außer `Unnamed` sind Scheitern, keine Bugs: Sie hängen vom Modell ab. Das Feature übersetzt IDs in Namen und markiert die Stelle; die Faces in `Unclosed`, `Breakthrough` und `Touching` können Stücke sein, die der Blend in C4 geteilt hat, und tragen den Namen ihres Originals. `NotManifold` nennt Lagen statt Edges, weil die betroffenen Edges meist neu sind und noch keinen Namen haben (siehe [Verzeichnis der Fehler](fehler.md#ungultige-operationen)). `BlendSurfaceError.NoSection` des Konstruktors wird zu `TooBig`. Den Grund in `CannotExtend` liefert `Boundary(limit)` eines Schnitts bzw. `domain` der Fläche oder Kurve ([Fortsetzung](geometrie.md#fortsetzung)); jenseits des Kettenendes wird so auch ein fehlender Querschnitt (`NoSection`) zu `CannotExtend` statt `TooBig`.

## Bedarf an die Schichten darunter

Was `blend!` von den anderen Schichten braucht und wo es steht.

| Schicht bzw. Dokument | Was | Wo |
|---|---|---|
| [Einprägen](einpraegen.md) (gleiche Schicht) | `PointGroups` (C3); `split_edges!` und `FaceSpec.with_pieces` (C1, C4); `imprint_face!` (C4); `imprint_spec` (C6) | [Punkte gruppieren](einpraegen.md#punkte-gruppieren), [Edges teilen](einpraegen.md#edges-teilen), [Ketten in ein Face einfügen](einpraegen.md#ketten-in-ein-face-einfugen) |
| [Auswertung](auswertung.md) | Breite eines Face als größte einbeschriebene Breite; Taille als eigene Prüfung | [Prüfung](auswertung.md#prufung) |
| [Face-Algorithmen](face-algorithmen.md) | `EdgeRef.convexity`: die Öffnung, `Smooth` aus `Edge.smooth`, sonst gemessen; `FaceRef.crossings`: PCurve gegen die Loops, mit Richtung des Übergangs, periodisch; `FaceSource` mit `FaceSpecRef`, damit `classify`, `classify_against`, `VertexRef.on_face`, `EdgeRef.intersect_face` und `intersect` auch für Sheet-Stücke gelten (C2, C5, C6) | [Konvexität einer Edge](face-algorithmen.md#konvexitat-einer-edge), [PCurve gegen die Loops](face-algorithmen.md#pcurve-gegen-die-loops), [Angelegte und geplante Faces](face-algorithmen.md#angelegte-und-geplante-faces) |
| [Topologie](topologie.md) | `reroute_loop!`, auch über einen ganzen Loop; `remove_edge!`; `FaceSpec` mit `split`, `join_loops`, `cut_ring` und der Handle `FaceSpecRef`; `add_face!` mit `blend`; `Edge.smooth` mit `EdgeMut.set_smooth!` | [World](topologie.md#world), [Geplante Faces](topologie.md#geplante-faces), [Handles](topologie.md#handles) |
| [Geometrische Algorithmen](geometrische-algorithmen.md) | `CornerPatch.new(CornerSide sides[]) -> Result<CornerPatch, CornerError>` für Eckflächen, je Seite die Kurve, der Nachbar und die Kurve auf ihm; `Surface.intersect` meldet einen Ast, der am Rand des Bereichs einer Surface endet, als `Boundary(limit)`; `Curve.intersect_surface` für die Fortsetzungen von Edges und die Randkurven des Sheets; `Curve.intersect_curve` für die Kreuzungen zweier Schnitte auf einem Face (C2) | [Eckfläche eines Blends](geometrische-algorithmen.md#eckflache-eines-blends), [Ohne geschlossene Form](geometrische-algorithmen.md#ohne-geschlossene-form), [Curve und Surface](geometrische-algorithmen.md#schnitt-von-curve-und-surface), [zwei Curves](geometrische-algorithmen.md#schnitt-zweier-curves) |
| [Geometrie](geometrie.md) | `Surface.blend` mit `Blended`, `ContactCurve` und `Symmetry`: Falten nach der Symmetrie von Kante und Trägern, Kontaktkurven mit ihren PCurves auf Blend und Träger, Querkurven (B1, B2, B3); `BlendSurface` über die Kontaktpunkte hinaus definiert, v als Lage auf dem Querschnitt, Kontaktkurven als PCurves (`contact_pcurve`), Auslauf im Konstruktor, Normale von der Mitte weg, `BlendSupport.Curve`, die Seite der Mitte je Träger (`NormalSide`, `Turn`), `BlendSection.restricted` mit `Law.Part` und `Law.min`, `BlendSurfaceError` statt `BlendError`; Fortsetzung jeder Surface und Curve mit `domain` und `DomainLimit`, `Law` über [0, 1] hinaus, `contact_pcurve` über einen Bereich | [Falten](geometrie.md#falten), [Blend](geometrie.md#blend), [Fortsetzung](geometrie.md#fortsetzung) |
| [Fehler](fehler.md) | `OperationKind.Blend`; alle Varianten von `BlendError` im Verzeichnis; `BlendSurfaceError` als interner Fehler | [Verzeichnis](fehler.md#ungultige-operationen), [Intern](fehler.md#intern) |

## Offene Fragen

- **Ecken gemischter Konvexität:** was in der zweiten Runde übrig bleibt, wenn der Vertex nach der ersten Runde kein Dreikant mehr ist.
- **Stop mitten in der Edge** (Limits): Der Blend endet an einer Ebene senkrecht zur Edge in gegebenem Abstand, mit einer ebenen Kappe als neuem Face. Kernel bieten das an. Braucht eine Rolle für den Namen der Kappe. Wäre auch der Weg, einen Blend vor einer Taille zu beenden.
- **Blends auf Sheets**, deren Kette am Rand des Sheets endet: Kernel schließen das Ende mit einer Kurve im Parameterraum des Blends zwischen den Enden der Kontaktkurven, tangential zu den Randkanten.
- **Haltelinie:** Der Radius folgt einer Kurve auf einem Träger, die zur Kontaktkurve wird. Ein weiterer Verlauf, implizit definiert.
- **Konstante Sehnenbreite** als eigener Querschnitt (siehe [Geometrie](geometrie.md#offene-fragen)).
- **Reparatur statt Scheitern** bei einem Spine, der enger gekrümmt ist als der Radius: Kernel flicken den Selbstschnitt mit Pflastern. Zunächst `TooBig`.
- **Leistung:** Kosten der Verfolgung in (u, v) bei Trägern mit vielen Loops. Die `SewTable` wird beim Ziehen des Radius nicht wiederverwendet: Alle Blend-Flächen sind neu, und ein [Cache](cache.md) dürfte nur bei bitgleichen Eingaben treffen.
- **Dreiflächen-Verrundung (Full Round):** Der Radius ergibt sich aus drei Flächen, die mittlere wird ersetzt. Ein eigener Weg in Phase B, Phase C unverändert.
- **Sweep entlang eines Pfads** als Flächentyp (offen in der [Geometrie](geometrie.md#typen)): Ein Kreis entlang eines Pfads ist dieselbe Kanalfläche wie der Blend mit konstantem Verlauf und könnte dessen Maschinerie teilen.
- **Toleranzen am Auslauf-Vertex:** acht und mehr Kontaktkurven enden in einem Punkt, alle tangential zur selben Ebene; ob die Toleranz des Vertex aus den Fits der Kontaktkurven dort wächst.
