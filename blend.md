# Blend

Verrundung (Fillet) und Fase (Chamfer) von Kanten, als eine Operation. Blends sind neben dem Boolean die Operation, an der Kernel scheitern: Blends, die nicht bauen, die falsch bauen, die Geometrie verschwinden lassen, Ecken, die nicht schließen, Kappen, die ins Leere laufen. Dieses Dokument legt ein Verfahren fest, das in jedem Fall entweder ein gültiges Ergebnis liefert oder mit einer benannten Ursache an einer benannten Stelle scheitert, und es zählt die Fälle auf, die ohne Fehler bauen müssen ([Fälle](#falle)). Die Geometrie der Blend-Fläche steht in der [Geometrie](geometrie.md#blend), das Attribut am Face in der [Topologie](topologie.md#blend-faces).

**Grundsatz:** Ein Blend ist ein Sheet, das in den Body eingenäht wird. Vier Regeln tragen das Verfahren:

1. **Erst das Sheet, der Body bleibt unberührt.** Für jede Kette von Kanten wird die Blend-Fläche gebaut, mit ihren Kontaktkurven auf den Nachbarflächen, ohne den Body zu ändern.
2. **Alles, was das Sheet berührt, wird gegen es geschnitten.** Die Träger entlang der Kontaktkurven (ohne numerischen Schnitt), die Flächen an den Enden, Löcher und andere Features, die durch den Streifen laufen, und andere Sheets derselben Operation. Gehrungen, Kappen, Löcher unter dem Blend, Blends über Blends und Ecken mit nur teilweise verrundeten Kanten sind keine Sonderfälle, sondern Schnitte.
3. **Flächen wachsen oder schrumpfen bis zum Sheet.** Eine Fläche, die ein Streifen anschneidet, verliert dessen Kante und bekommt den Schnitt mit dem Sheet als neuen Rand. Sie wächst dabei in die Fortsetzung ihrer Surface, nur so weit wie nötig und nie über deren regulären Bereich hinaus.
4. **Die Auswahl ist kombinatorisch.** Welche Stücke bleiben, folgt aus der Forderung, dass jede Edge genau zwei Lanes hat, ausgehend von dem, was sicher ist.

Manche Kernel dokumentieren dieselbe Struktur in drei Stufen (Blend-Sheet, Schnittdraht mit dem Body, Anheften mit dem Boolean), andere liefern das Blend-Sheet als Teilergebnis, wenn das Anheften scheitert. Ein Blend ändert den Body ganz oder gar nicht ([Fehlschläge](naming.md#fehlschlage)).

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
| Kontaktkurve (Spring Curve) | Kurve, entlang der der Blend seinen Träger berührt. Auf dem Blend eine PCurve (`contact_pcurve`, siehe [Geometrie](geometrie.md#blend)), auf dem Träger eine PCurve mit demselben Parameter aus `contact`. |
| Streifen | Das Stück eines Trägers zwischen der verrundeten Edge und der Kontaktkurve. Wird entfernt und durch den Blend ersetzt. |
| Streifenbreite | Abstand von der verrundeten Edge zur Kontaktkurve entlang des Trägers, an einer Stelle t die größere der beiden Seiten, für eine Kette das Maximum über die Kette. Alles, was ein Sheet trifft, liegt innerhalb einer Streifenbreite vom Streifen; sie ist das Maß für jede Verlängerung. Nicht die Sehne zwischen den Kontaktpunkten: Die bleibt bei einer spitzen Kante unter dem doppelten Radius, während die Streifenbreite beliebig groß wird. |
| Sheet | Die Blend-Flächen einer Kette mit ihren Kontaktkurven, bevor sie im Body sind. Geometrie und geplante Loops, noch keine Topologie. |
| Querkurve | Querschnitt an einer Stelle t, die Parameterlinie u = t des Blends. Trennt Stücke einer Kette und begrenzt Blends an Eckflächen. |
| Überlauf | Die Kontaktkurve verlässt den Träger über eine seiner scharfen Kanten, bevor die Kette endet. |
| Klippenkante (Cliff) | Auflösung eines Überlaufs, bei der die überlaufene Kante bleibt: Die Kugel rollt an ihr entlang, die Kante wird Träger. |
| Kerbe (Notch) | Auflösung eines Überlaufs, bei der der Blend auf der Fortsetzung der Trägerfläche weiterläuft und die Nachbarfläche bis zum Blend wächst oder schrumpft. |
| Kappe | Das Ende eines Blends an einem Vertex mit scharfer Öffnung, an dem keine weitere Kette ansetzt: Die Flächen am Vertex schneiden den Blend ab. |
| Auslauf (Runout) | Das Ende eines Blends an einer Stelle, an der die Öffnung der Edge `Smooth` wird: Die Kontaktpunkte fallen zusammen, der Blend endet mit Breite null in diesem Punkt. Keine Kappe, keine Ecke, keine Gehrung. |
| Gehrung (Mitre) | Zwei oder mehr Blends gleicher Konvexität, die an einem Vertex nicht tangential zusammentreffen, schneiden sich paarweise in Kurven. Auch an Vertices, an denen scharfe Kanten unverrundet bleiben. |
| Eckfläche | Fläche an einem Vertex, an dem alle Kanten verrundet werden, mindestens drei, und die Ecke glatt sein soll. |
| Setback | Abstand vom Vertex, an dem ein Blend mit einer Querkurve endet, damit die Eckfläche Platz hat. |
| Kreuzende Fläche | Jede Fläche, die für ein Sheet nicht Träger ist und den Streifen oder das Sheet trifft: die Flächen an einem Ende, ein Loch, ein Schlitz, eine Nut, ein Vorsprung, ein anderer Blend. Eine Fläche kann für ein Sheet Träger und für ein anderes kreuzende Fläche sein. |
| Hinweispunkt | Punkt, an dem eine Kante einer kreuzenden Fläche eine Kontaktkurve kreuzt. Dort beginnt oder endet der Schnitt der Fläche mit dem Sheet; die Verfolgung in Phase B kennt ihn, der Schnitt in Phase C bekommt ihn als `Hints.through`. |

## Phasen

| Phase | Was | Schicht | Parallel |
|---|---|---|---|
| A Definition | Edges prüfen, Öffnung, Auslaufpunkte, Ketten bilden, Graph der Ketten und Vertices, Vertices klassifizieren, Runden festlegen | Operation, Face-Algorithmen | lesend |
| B Geometrie | je Kette die Blend-Flächen bauen, Kontaktkurven auf den Trägern verfolgen, Trägerwechsel und Überläufe auflösen, Enden, Eckflächen; dann Abgleich der Ketten | Geometrie, geometrische Algorithmen | lesend, je Kette unabhängig, Abgleich danach |
| C Anheften | Sheets gegen den Body und gegeneinander schneiden, Gruppen bilden, einprägen, Stücke auswählen, zusammenbauen | wie der Boolean | C2 lesend parallel, Rest sequentiell |
| D Prüfen | `check_topology`, in der Entwicklung `deep_check` | Topologie, Auswertung | |

**Runden.** Treffen Ketten verschiedener Konvexität an einem Vertex zusammen, ohne dort auszulaufen, oder überlappen sich ihre Streifen, läuft die Operation in zwei Runden: erst alle Ketten der einen Konvexität durch B, C und D, dann die der anderen auf dem Ergebnis. Die zweite Runde sieht die Blend-Flächen der ersten als gewöhnliche Faces mit glatten Kanten und rollt über sie, wie über jede glatte Kante. Welche Konvexität zuerst kommt, sagt `order`. Das ist nötig, weil eine Ecke gemischter Konvexität kein eindeutiges Ergebnis hat: Manche Kernel verweigern sie in einem Schritt und verlangen die Reihenfolge vom Aufrufer, andere bieten die Reihenfolge als Option an. Ohne gemischte Konvexität gibt es eine Runde, und alle Ketten werden gemeinsam angeheftet.

Die erste Runde verändert die Edges der zweiten: Die Kappe eines Blends der ersten Runde läuft über den Fuß der Edges, die die zweite verrunden soll; das Stück im Streifen verschwindet, der Rest wird mit `split_edge!` abgetrennt und behält nicht immer die ID. Die Operation führt deshalb über die Runden eine Abbildung von jeder Edge der Spezifikation auf ihre überlebenden Stücke (aus den Rückgaben von `split_edge!` und den gelöschten Edges). Die Ketten der zweiten Runde werden aus diesen Stücken neu gebildet und mit `propagate` ergänzt; dabei kommen die neuen Kappenkanten der ersten Runde hinzu, die tangential anschließen (am Fuß eines Steges: der Bogen, in dem die Grundfläche den konvexen Blend kappt, schließt tangential an die beiden konkaven Edges an). Ist eine Edge der Spezifikation in der ersten Runde vollständig verschwunden, scheitert die Operation mit `Consumed(edge)`: Der Aufrufer verlangt einen Blend an einer Kante, die nach den Blends der ersten Runde nicht mehr existiert.

### A Definition

Für jede angegebene Edge:

1. **Zwei Lanes mit verschiedenen Faces.** Eine Edge am Rand eines Sheets hat eine Lane: `LaminarEdge`. Eine Edge, deren beide Lanes zum selben Face gehören (ein Schlitz), hat keine zwei Träger: `SlitEdge`. Gehört die Edge zu einer Kette mit `skip_unblendable`, wird sie stattdessen aus der Kette entfernt, ebenso bei `SmoothEdge` in Schritt 2; eine Kette ohne Edges entfällt. Das ist dieselbe Prüfung wie für ausdrücklich gewählte Edges, nur mit anderer Folge, damit das Feature nicht selbst entscheiden muss, ob eine Edge glatt ist.
2. **Öffnung entlang der Edge.** Ist die Edge als glatt gespeichert (`Edge.smooth`), `SmoothEdge`, ohne zu messen. Sonst `EdgeRef.convexity(t)` an `CONVEXITY_SAMPLES` gleichverteilten Stützstellen über [t0, t1], bei einer NURBS-Kurve zusätzlich an ihren Knoten. **Als null gilt die Öffnung**, wo ihr Winkel mal r höchstens die Toleranz der Edge ist, mit r der Größe des Querschnitts an dieser Stelle (Radius bzw. größerer Abstand): Dort liegen die Kontaktpunkte näher als die Toleranz beieinander, der Blend hat keine Breite. Die Winkelauflösung allein reichte nicht, weil gefittete Träger nur bis auf ihren Fit tangential werden (siehe [Konvexität einer Edge](face-algorithmen.md#konvexitat-einer-edge)). Die Öffnung ist entlang einer G1-Kante zwischen G1-Flächen eine glatte Funktion von t; zwischen Stützstellen mit verschiedenem Vorzeichen und bei einem lokalen Minimum des Betrags verfeinert der Solver der Numerik die Nullstelle bzw. das Minimum. Drei Ergebnisse: Überall `Smooth`: Es gibt nichts zu verrunden, `SmoothEdge`. Eine Nullstelle im Inneren, ob mit Vorzeichenwechsel (die Edge wechselt von konvex zu konkav) oder als Berührung (die Faces werden in einem Punkt tangential und öffnen sich wieder): ein **Auslaufpunkt**. Die Edge wird dort geteilt (Phase A merkt sich t, Phase C4 führt `split_edge!` aus), beide Teile sind eigene Edges der Kette mit je einheitlicher Konvexität, und beide enden dort mit Auslauf. `Smooth` genau an einem Ende: Auslauf an diesem Vertex. Kernel verlangen einheitliche Konvexität („uniform convexity“) und lehnen den Wechsel ab; bei uns ist er ein Auslauf wie jeder andere. Auslaufen kann nur `Circular`: Bei `Chamfer` halten die Kontaktkurven ihren Abstand, die Fase hätte am Auslauf keine Tiefe und läge auf den Trägern; bei `Conic` zieht sich der Kegelschnitt mit seinen Kontaktpunkten auf einen Punkt zusammen, die Fläche hätte einen Pol ([Geometrie](geometrie.md#blend)). Für beide ist eine Nullstelle der Öffnung `CannotRunOut(edge, t)`; Kernel melden dort für jeden Querschnitt „edge ending at a point tangency“.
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

**B1 Blend-Flächen**, je Kette, unabhängig von den anderen, lesend. Je Edge der Kette eine [`BlendSurface`](geometrie.md#blend) mit den beiden Faces der Edge als Träger, der Edge als `edge` und dem Anteil des Querschnitts dieser Edge. Die **Seite der Mitte** (`BlendSupport.center`) jedes Trägers folgt aus der Öffnung der Edge aus Phase A, die nach der Teilung an den Auslaufpunkten einheitlich ist, und dem `facing` seines Face:

| Öffnung | Mitte liegt | `center` bei `facing = Outward` | bei `Inward` |
|---|---|---|---|
| konvex | im Material | `Negative` | `Positive` |
| konkav | in der Luft | `Positive` | `Negative` |

Keine neue Frage an die Geometrie: Die Öffnung ist schon gemessen, `facing` steht am Face. Nach [Analytisch, wenn möglich](geometrie.md#typen) faltet die BlendSurface zu Cylinder, Torus, Sphere, Plane oder Cone, wenn Träger und Verlauf das zulassen. Der Konstruktor prüft, dass es für jedes t einen Querschnitt gibt; scheitert er ([`BlendSurfaceError.NoSection`](geometrie.md#blend)), scheitert die Operation mit `TooBig(edge, t)`: Die Kante ist dort stärker gekrümmt als der Radius, oder der Radius ändert sich schneller, als die Mitte wandert. Zusätzlich prüft die Operation die Kontaktkurven: Läuft eine rückwärts (ihre Ableitung nach t wechselt das Vorzeichen), schlingt sie sich, weil der Träger auf der Seite der Kugel enger gekrümmt ist als der Radius, etwa die Innenseite eines engen Rohrbogens, dessen Krümmungsradius am Boden kleiner ist als der des Blends. Das ist der zweite Selbstschnitt, den Kernel unterscheiden („the ball gets stuck“), ebenfalls `TooBig`. Beide Fälle werden hier erkannt, bevor irgendetwas geschnitten wird; ein selbstschneidendes Sheet gelangt nie in Phase C.

**Auslauf.** Endet die Edge mit Auslauf, konvergieren die beiden Kontaktpunkte gegen den Auslaufpunkt S, und die Mitte des Querschnitts gegen S + r·n mit der dort gemeinsamen Normale n beider Träger. Die Blend-Fläche bleibt dabei regulär: Sie ist die Einhüllende der Kugeln entlang des Spines, und der Spine hat in S + r·n eine Tangente wie überall. Degeneriert ist nur der *Ausschnitt* zwischen den Kontaktkurven, der sich in S zu einem Punkt zusammenzieht, wie jedes Face an einem Vertex. Dafür muss die Geometrie die Blend-Fläche über die Kontaktpunkte hinaus definieren (den vollen Querkreis bzw. die verlängerte Querkurve) und die Kontaktkurven als PCurves auf ihr führen, statt sie als Parameterlinien zu haben (siehe [Geometrie](geometrie.md#blend)). Numerisch ist das System für den Kontaktpunkt in S singulär, weil die Träger dort tangential sind; die Mitte in S ist aber in geschlossener Form bekannt, und der Fit läuft mit der Führung des vorigen Querschnitts auf sie zu, wie die [IntersectionCurve](geometrie.md#intersectioncurve) mit ihrer Führung. Im Kreuzgewölbe gleicher Radien treffen so vier Blends mit Breite null im Scheitel zusammen, mit acht Kontaktkurven und acht Faces an einem Vertex, alle dort tangential zur selben Ebene; keine Kappe, keine Eckfläche, kein Schnitt zwischen den Sheets.

**B2 Kontaktkurven verfolgen.** Für beide Seiten wird die PCurve der Kontaktkurve auf dem Träger (aus `contact`, als `Nurbs2` mit dem Parameter der Edge) gegen die Loops des Trägers geschnitten ([`crossings`](face-algorithmen.md#pcurve-gegen-die-loops) der Face-Algorithmen: die Kontaktkurve auf dem Träger gegen die Curves der Edges, im Raum, mit der Toleranz der Edges). Ein Rand, den die Kurve nur streift (`Touching`, kein Seitenwechsel), ist kein Ereignis; Kernel behandeln „merely grazed“ ebenso. Jeder echte Übergang ist ein Ereignis bei einem t, in aufsteigender Reihenfolge:

| Ereignis | Bedeutung | Auflösung |
|---|---|---|
| Kontaktkurve überquert eine Kante des Trägers mit `Smooth` | Der Träger wechselt zum Face jenseits der Kante | **Trägerwechsel.** Das Sheet wird bei t geteilt; das nächste Stück hat das neue Face als Träger, mit der Seite der Mitte nach der Tabelle in B1, der Kontaktpunkt läuft weiter. Die beiden Stücke schließen G1 aneinander, weil die Träger G1 anschließen. Kernel nennen das „smooth overflow“; bei uns ist es die Regel, keine Option. |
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

**B3 Stücke.** Nach den Ereignissen besteht die Blend-Fläche einer Edge aus Stücken mit je festen Trägern. Jedes Stück ist ein Face des Sheets, auf einer eigenen `BlendSurface` oder einem gefalteten analytischen Typ. Benachbarte Stücke teilen eine Querkurve als Edge. Alle Stücke einer Edge heißen `Blend [Edge]` (siehe Namen).

**B4 Enden.** Endet eine Kette an einem Vertex mit scharfer Öffnung, muss das Sheet so weit reichen, dass die Flächen am Vertex es in Phase C schneiden können. Wie weit, hängt von der Lage der Kappe ab: Steht sie senkrecht zur Kante (die Innenkante eines Winkelstücks, der Grat zweier Rohre auf dem Boden), ist der Kappen-Schnitt der Querschnitt am Ende, und das Sheet braucht nichts darüber hinaus; steht sie schräg (die Endkappe eines Rohrs, das ein anderes durchstößt), liegen die Hinweispunkte jenseits des Kettenendes. Die Blend-Fläche reicht ohnehin über das Ende hinaus, weil Kante, Träger und Verlauf fortgesetzt sind ([Verlängern](#verlangern)); zu bestimmen ist nur, wo die Kappe sie schneidet. Dafür werden die Kontaktkurven über das Ende hinaus verfolgt, bis sie den Loop des Trägers kreuzen, höchstens `BLEND_EXTENSION_LIMIT` Streifenbreiten weit; diese Kreuzungen sind die Hinweispunkte der Kappe. Kreuzt die Kontaktkurve innerhalb dieser Grenze keinen Loop (die nächste Kante am Vertex ist fast tangential zur Kette, die Kappe stünde fast parallel zum Sheet): `NoCap(vertex)`. Endet der Bereich der Blend-Fläche vorher, weil die Kante endet, ein Träger sich faltet oder es keinen Querschnitt mehr gibt: `CannotExtend(what, why)`. Dasselbe gilt für Gehrungen. Kernel verlängern an dieser Stelle Blend und kappende Flächen ebenso.

**B5 Eckflächen** (Ecke nach der Tabelle in A, Querschnitte Circular oder Conic):

1. **Kugel, wenn eine passt.** Sind alle Querschnitte an der Ecke `Circular` mit konstantem, gleichem Radius und gibt es einen Punkt im Abstand r von allen Faces der Ecke, dann ist die Eckfläche ein Stück Sphere um diesen Punkt. Bei drei Faces ist das ein System aus drei Gleichungen in drei Unbekannten über die Offsets der Faces (Solver der Numerik); bei mehr Faces ist es überbestimmt, der Punkt wird aus drei Faces berechnet, und ob er von den übrigen innerhalb der linearen Auflösung den Abstand r hat, ist eine Toleranzentscheidung, die hier einmal getroffen und im Ergebnis festgehalten wird ([Einmal entscheiden](toleranzen.md#einmal-entscheiden-topologisch-festhalten)). Jeder Blend endet an der Querkurve bei dem t, an dem seine Mitte diesen Punkt erreicht; diese Querkurve ist ein Großkreisbogen der Sphere, als `Circle` exakt. Ihre Enden sind die Berührpunkte der Kugel mit den Faces, dort treffen sich auch die Kontaktkurven benachbarter Blends: Die Verbindungskurve entfällt, das Face endet in einer Spitze. Das ist die Ecke eines Quaders mit drei gleichen Radien oder die Spitze einer regelmäßigen Pyramide, die Kernel „a piece of sphere at the vertex“ nennen. Weil am Vertex kein Auslauf vorliegt (sonst wäre er oben ein Auslauf), sind die Querkurven nicht entartet.
2. **Sonst Setback-Patch.** Für jeden Blend i an der Ecke ein Setback s_i: aus `setbacks`, sonst berechnet als der größere Abstand vom Vertex, in dem die beiden Kontaktkurven von i die Kontaktkurven der benachbarten Blends auf dem gemeinsamen Face schneiden, plus `SETBACK_MARGIN` Streifenbreiten; schneiden sie sich auf einer Seite nicht (die Edges treffen sich in einem Winkel über π), zählt die andere Seite; auf keiner Seite: eine Streifenbreite. Das ist auch die Regel anderer Kernel für den kleinsten praktikablen Setback. Der Blend endet an der Querkurve bei dem t, dessen Bogenlänge vom Vertex s_i ist. Die Enden benachbarter Querkurven auf einem Face werden durch eine Kurve auf diesem Face verbunden, eine [Kurve auf Fläche](geometrie.md#kurve-auf-flache) mit `Line2` in (u, v); fallen die Enden zusammen, entfällt sie. Die Eckfläche füllt den Ring aus höchstens 2k Kurven, die an jeder Querkurve G1 an den Blend und an jeder Verbindungskurve G1 an das Face anschließt: [`CornerPatch.new`](geometrische-algorithmen.md#eckflache-eines-blends) der geometrischen Algorithmen, mit je Seite der Kurve, dem Nachbarn (Blend bzw. Face) und der Kurve auf ihm (die Parameterlinie u = const bzw. die `Line2`). Sie ist ein getrimmtes Höhenfeld über der gemittelten Tangentialebene der Ecke, Fit eines n-seitigen Patches von Kato über die Tangentenbänder der Nachbarn, ein Face mit `facing = Outward`. Übersteigt ein Setback die Länge seiner Edge oder scheitert `CornerPatch.new` (`Tilted`, `RingNotSimple`, `NotConverged`): `CornerFailed(vertex)`. Die Edges am Rand der Eckfläche bekommen `deviation` als Toleranz, mindestens die lineare Auflösung.

Eckflächen heißen `Corner [Vertex]` und tragen `BlendKind.Corner`. Bei einer Gehrung entsteht keine Eckfläche; die Sheets schneiden sich paarweise in Phase C. Bei einer regelmäßigen Pyramide mit gleichen Radien treffen sich die Gehrungen aller Seitenkanten in einem Punkt auf der Achse; bei einer unregelmäßigen tun sie das nicht, und zwischen zwei Dreifachpunkten bleibt ein kurzer First aus dem Schnitt zweier nicht benachbarter Sheets. Beides ergibt sich aus den Schnitten, ohne Regel. Bei verschiedenen Radien endet die Gehrung auf der Kontaktkurve des kleineren Blends, der Rest ist Kappe am größeren.

**B6 Abgleich der Ketten.** Nach B1 bis B5 werden die Kontaktkurven aller Ketten je Träger gegeneinander geschnitten, in (u, v). Kreuzen sich zwei Kontaktkurven verschiedener Ketten auf demselben Face, überlappen sich ihre Streifen, auch wenn keine die verrundete Edge der anderen überquert (zwei Edges einer schmalen Fläche, beide verrundet, mit Radien zwischen der halben und der ganzen Breite; die beiden Grate zweier Rohre über dem Scheitel des größeren, wenn die Radien nahe beieinander liegen). Gleiche Konvexität: Phase C schneidet die Sheets, Kerbe zwischen Blends. Verschiedene: Rundenaufteilung, zurück zu A. Dieser Schritt ist der einzige in B, der die Ketten gemeinsam sieht.

### C Anheften

Das ist der [Boolean](boolean.md) mit den Sheets als Werkzeug und einer anderen Auswahl. Alle Sheets einer Runde werden gemeinsam angeheftet.

**C1 Kandidaten.** Für jedes Sheet-Face die Bounding Box aus Surface und Parameterbereich, für jedes Face des Bodys die Box aus der [Auswertung](auswertung.md#bounding-boxes), räumlicher Index wie in [Phase 1 des Booleans](boolean.md#1-vorsortieren). Kandidaten sind alle Paare (Sheet-Face, Face des Bodys) mit überlappenden Boxen, alle Paare von Sheet-Faces verschiedener Ketten oder verschiedener Edges mit überlappenden Boxen, und immer: die Träger jedes Stücks und alle Faces an den Vertices, an denen Ketten mit Kappe oder Gehrung enden.

**C2 Schnitte**, in eine `IntersectionTable` wie in den Phasen [2](boolean.md#2-ereignisse) und [3](boolean.md#3-schnittkurven) des Booleans, jedes Paar einmal, parallel:

- **Sheet gegen Träger:** kein numerischer Schnitt. Blend und Träger berühren sich tangential, der Tracer wäre dort schlecht konditioniert. Die Kontaktkurve aus Phase B ist der Schnitt, mit Curve und beiden PCurves im selben Parameter.
- **Sheet gegen kreuzende Fläche:** `Surface.intersect` der [geometrischen Algorithmen](geometrische-algorithmen.md#schnitt-zweier-surfaces) zwischen der Blend-Surface und der Surface der kreuzenden Fläche, mit dem Suchbereich aus [Verlängern](#verlangern): das Sheet-Stück, an einem Kettenende bis `BLEND_EXTENSION_LIMIT` Streifenbreiten über das Ende hinaus, und die kreuzende Fläche bis `BLEND_EXTENSION_LIMIT` Streifenbreiten über ihr Face hinaus, denn genau dorthin wächst sie. Als `Hints.through` bekommt der Schnitt die Hinweispunkte aus B, denn dort muss der Ast beginnen und enden. Endet ein Ast, den der Blend braucht, in einem Punkt `Boundary(limit)` mit Grund (ein ungetrimmtes NURBS-Patch, dessen Fortsetzung sich vor dem Sheet faltet): `CannotExtend(what, why)`. Ein Ende auf dem Rand des Sheet-Stücks selbst ist kein solches: Beim Kegelschnitt endet der Bereich der Blend-Fläche in v an den Kontaktkurven (`NoSection`, siehe [Blend in der Geometrie](geometrie.md#blend)), und ein Ast, der dort ankommt, verlässt das Sheet-Stück, wie er es an einer Kontaktkurve eines Kreises auch täte. Endet er am Rand des Suchbereichs, bevor er die Hinweispunkte verbindet: `NoCap(vertex)` an einem Kettenende, sonst `Attach(IntersectionFailed)`. Konvergiert der Schnitt nicht: `IntersectionFailed`.
- **Sheet gegen Sheet:** ebenso, zwischen Stücken verschiedener Ketten oder verschiedener Edges, deren Boxen sich überlappen. Das sind Gehrungen, auch zwischen nicht benachbarten Blends an einer Ecke, und überlappende Streifen.

**C3 Gruppen.** Wie [Phase 4 des Booleans](boolean.md#4-gruppieren): Kandidaten sind die Enden aller Schnittstücke, die Hinweispunkte, die Kreuzungen von Schnittkurven auf derselben Fläche (der Punkt, an dem eine Gehrung eine kreuzende Fläche trifft), die Vertices des Bodys im Bereich, die Auslaufpunkte und die Ecken der Eckflächen; was innerhalb der Toleranzen zusammenfällt, wird ein Vertex, dessen Toleranz alle Mitglieder umfasst, über der Obergrenze `ToleranceExceeded`. Eine Kontaktkurve, die innerhalb der Toleranz auf einer vorhandenen Kante liegt, wird dieser Kante zugeordnet statt eine neue zu werden: So verschwindet ein Face, dessen Breite genau dem Radius entspricht, sauber, statt ein Face der Breite null zu hinterlassen. Kernel scheitern an genau diesem Fall (Radius 10 am Würfel der Kante 10). Das ist eine Entscheidung über Kurven, nicht über Punkte, dieselbe wie die aufliegenden Abschnitte des Booleans ([Aufliegende Gebiete](boolean.md#aufliegende-gebiete)).

**C4 Einprägen.** Das allgemeine Einprägen des Booleans ([Phase 5](boolean.md#5-einpragen)), nicht nur „Streifen und Rest“, denn Streifen überlappen sich, Löcher unterbrechen Kontaktkurven, und eine Fläche kann zugleich Träger und kreuzende Fläche sein:

1. **Edges teilen.** Vorhandene Edges an den Gruppen, die auf ihnen liegen, mit `split_edge!` am Vertex der Gruppe: die Kanten der Loops an den Hinweispunkten, die Edges an den Auslaufpunkten aus A.
2. **Neue Edges anlegen** mit `add_edge!`: Kontaktkurven, Schnitte mit kreuzenden Flächen, Gehrungen, Querkurven, Verbindungskurven der Eckflächen, mit den Vertices der Gruppen.
3. **Faces des Bodys teilen** entlang aller Ketten neuer Edges, die durch sie laufen, in der Reihenfolge von [Phase 5 des Booleans](boolean.md#5-einpragen): eine Kette von einem Loop zu einem anderen mit `join_loops!` (ein Loch, das die Kontaktkurve unterbricht: erst die Verbindung vom Rand zum Loch, dann die Teilung), eine Kette von Rand zu Rand mit `split_face!`, eine geschlossene Kette, die keinen Loop berührt, mit `cut_ring!`, ob mit Windungszahl 0 oder nicht (die Kontaktkurve eines Rings auf einem Zylinder, siehe [Faces teilen](topologie.md#faces-teilen)). Welche Loops in welches Stück fallen und an welcher Stelle eines Loops eine Kette ansetzt, entscheidet der Blend wie der Boolean (`classify_against` der Face-Algorithmen, die Tangenten in (u, v) an einem mehrfach besuchten Vertex). Ein Träger zerfällt so in Streifen (ein Stück je Blend, der ihn berührt, und Stücke, die zu zwei Streifen gehören, wo diese sich überlappen) und Rest; eine kreuzende Fläche in die Stücke, die der Schnitt mit dem Sheet trennt.
4. **Kreuzende Flächen neu beranden.** Jede Kante eines Streifens, die nicht die verrundete Edge und nicht eine Kontaktkurve ist, gehört auf ihrer anderen Seite entweder zu einem anderen Streifen (dann verschwindet sie mit beiden, und die Lücke schließt in Schritt 6 eine Gehrung) oder zu einer kreuzenden Fläche C: der Bogen eines Lochs, die Kante einer Nut, die Kante zur Fläche am Ende der Kette, die überlaufene Kante e′ bei einer Kerbe. Diese Kante geht mit dem Streifen verloren und hinterlässt im Loop von C eine Lücke zwischen zwei Hinweispunkten. Geschlossen wird sie mit `reroute_loop!` durch die Kette von Schnittstücken aus C2, die auf C zwischen denselben Punkten läuft: der Schnitt von C mit dem Sheet, an einer Gehrung der Schnitt mit dem einen Sheet bis zum Gehrungspunkt und dann der mit dem anderen. Ob C dabei kleiner wird (ein Loch unter einem konvexen Blend endet tiefer, der Deckel eines Quaders verliert seine Ecke) oder größer (ein Loch im Boden unter einem konkaven Blend wächst durch den Blend hindurch, der Deckel eines Winkelstücks bekommt die ausgefüllte Ecke dazu), entscheidet die Lage der Schnittkurve, nicht eine Fallunterscheidung. Ergibt das Neuberanden eine leere oder umgestülpte Region (die Schnittkurve liegt jenseits des gegenüberliegenden Rands von C, z. B. der Boden eines Sacklochs, das flacher ist als der Blend), ist C **verbraucht** und wird gelöscht, mit allen Faces, die nur noch über verbrauchte Faces mit dem Body verbunden sind. Das ist auch die Regel anderer Kernel, Topologie zu löschen, die der Blend vollständig überdeckt, mit dem Unterschied, dass bei uns ein Loch, das den Blend erreicht, immer erhalten bleibt und sich auf der Blend-Fläche öffnet.
5. **Sheets teilen** entlang aller Schnittkurven aus C2, die durch sie laufen, mit denselben Regeln in (u, v) des Sheets, noch auf den geplanten Loops.
6. Die Lücken aus Schritt 4, deren andere Seite ein Streifen war, haben nach Schritt 5 ihre Gehrungskurven; sie entstehen beim Zusammenbau als Edges zwischen Sheet-Stücken.

**C5 Auswahl.** Welche Stücke bleiben, ergibt sich kombinatorisch aus der Forderung, dass jede Edge am Ende genau zwei Lanes entgegengesetzter Laufrichtung hat. Sicher ist:

- Die **Streifen** der Träger gehen weg (sie enthalten die verrundete Edge).
- Der **Rest jedes Trägers** und jede **neu berandete kreuzende Fläche** bleiben.

Von dort wird über die Edges weitergegeben, bis nichts mehr zu entscheiden ist, wie in [Phase 6 des Booleans](boolean.md#6-klassifizieren):

- Ein bleibendes Stück verlangt an jeder seiner Edges genau eine Partner-Lane mit entgegengesetzter Laufrichtung. Gibt es unter den noch offenen Lanes der Edge genau eine solche, bleibt deren Stück. Am Rest eines Trägers ist das das Sheet-Stück an der Kontaktkurve; an einer neu berandeten Fläche das Sheet-Stück auf der Seite, auf der die Richtungen passen; an einer Gehrung das Stück des anderen Sheets. Zwei Stücke derselben Surface auf beiden Seiten einer Kurve durchlaufen sie gegenläufig, deshalb passt immer nur eines von beiden.
- Ein Stück, an dessen Edge alle anderen Lanes zu entfernten Stücken gehören, wird entfernt. So gehen weg: das Sheet-Stück innerhalb eines Lochs (Luft auf beiden Seiten), das Stück unter einem Vorsprung, der bis zum Blend verlängert wurde (Material auf beiden Seiten), die Stücke jenseits einer Gehrung, die in den Keil des anderen Blends ragen, und die Verlängerung eines Sheets jenseits seiner Kappe.
- Bleibt ein Sheet-Stück unentschieden, weil es nur an unentschiedene Stücke grenzt, entscheidet ein Punkt-im-Body-Test gegen den Body **vor** der Operation an einem inneren Punkt beider Seiten: Ein Stück eines konvexen Blends bleibt, wenn beide Seiten im Material lagen (es trennt bleibendes von entferntem Material), eines konkaven, wenn beide in der Luft lagen. Löcher und Vorsprünge entscheidet immer die Weitergabe, weil sie an kreuzenden Flächen liegen; der Test ist nur für Inseln aus Sheet-Stücken zwischen Gehrungen.
- Bleibt eine Kante mit einer oder drei Lanes, ist das Ergebnis nicht mannigfaltig: `NotManifold`.

Die **Orientierung der Sheet-Stücke** steht vorher fest, aus der Konvexität: Die Normale einer `BlendSurface` zeigt von der Mitte des Querschnitts weg, zur verrundeten Kante hin ([Normale und Sinn von v](geometrie.md#blend)). Bei einem konvexen Blend liegt das Material auf der Seite der Mitte, also `facing = Outward`; bei einem konkaven auf der Seite der Kante, also `Inward`. Bei einem gefalteten Cylinder oder Torus folgt das Facing aus demselben Vergleich mit dessen Normale. Die Laufrichtungen der Lanes ergeben sich dann aus dem Facing und der Richtung der Edges ([Invarianten](topologie.md#invarianten)).

**C6 Zusammenbauen.** Die bleibenden Sheet-Stücke werden mit `add_face!` in die Shell des Trägers gelegt (Träger beider Seiten liegen immer in derselben Shell, weil sie eine Edge teilen), mit `blend = Section` und dem Anteil des Querschnitts ihrer Edge, Eckflächen mit `Corner` ([`add_face!`](topologie.md#world)); die PCurves der Lanes hat `align_loop` der [geometrischen Algorithmen](geometrische-algorithmen.md#ausrichten-eines-loops) ausgerichtet. Streifen, verworfene Sheet-Stücke und verbrauchte Faces werden mit `remove_face!` gelöscht, die verrundeten Edges damit und kaskadierend die Vertices ohne Edges ([Löschen](topologie.md#loschen)); ein Auslauf-Vertex behält seine Kontaktkurven und bleibt. `regroup_shells!` ordnet, falls eine Shell zerfallen ist, was nur bei verbrauchten Faces geht. **Glatte Edges:** Mit `EdgeMut.set_smooth!` werden als glatt festgehalten: jede Kontaktkurve an einem Träger, der eine Fläche ist (an einer Klippenkante berührt der Blend eine Kurve, und die Edge bleibt scharf), jede Querkurve zwischen zwei Stücken desselben Blends oder zwischen den Blends tangential anschließender Edges einer Kette, und jede Edge zwischen einer Eckfläche und ihren Nachbarn (Kugel oder [Eckfläche](geometrische-algorithmen.md#eckflache-eines-blends)). Gehrungen, Kappen und die Schnitte mit kreuzenden Flächen bleiben scharf. Dann die Namen (unten).

### D Prüfen

`check_topology` nach jeder Runde ([Invarianten](topologie.md#invarianten)). Während der Entwicklung `deep_check` ([Prüfung](auswertung.md#prufung)): Es meldet insbesondere Faces unter der Mindestgröße, etwa den Rest eines Trägers, wenn der Radius knapp unter der Breite des Face liegt, als `FaceTooNarrow`, und zwei Edges eines Face, die sich näher kommen als die Mindestgröße, ohne einen Vertex zu teilen, als Taille (`Waist`): der Blend über den Grat zweier Rohre, deren Radien fast gleich sind, wird am Scheitel schmaler als die Mindestgröße, ohne auszulaufen. Ein Face, das an einem Vertex spitz zuläuft, ist dagegen nicht schmal; das Maß ist die größte einbeschriebene Breite, nicht die kleinste ([Prüfung](auswertung.md#prufung)). Jedes davon ist ein Scheitern des Features mit Stelle, kein stilles Ergebnis mit einem Splitter.

## Verlängern

Verlängert wird nichts. Jede Surface und jede Curve ist über ihr Face bzw. ihre Edge hinaus definiert, auch ein NURBS über seinen Knotenbereich hinaus ([Fortsetzung](geometrie.md#fortsetzung)). Ein Face, das wächst, bekommt in C4 mit `reroute_loop!` einen größeren Ausschnitt derselben Surface; ein Sheet, das über das Ende der Kette hinausreicht, ist ein größerer Ausschnitt derselben BlendSurface, deren Kante, Träger und Verlauf ebenso fortgesetzt sind. Es entsteht kein neues Objekt, nichts wird ausgetauscht, die PCurves auf der Fläche gelten weiter, und Faces, die dieselbe Surface teilen, sehen dieselbe Fläche.

Festzulegen bleibt, wie weit der Blend sucht:

| Wo | Was wächst | Wie weit gesucht wird |
|---|---|---|
| Sheet über das Ende der Kette hinaus (B4), schräge Kappe oder Gehrung | das Sheet, mit Kante und Trägern als Bestandteilen | bis zu den Hinweispunkten der Kappe, höchstens `BLEND_EXTENSION_LIMIT` Streifenbreiten |
| Kerbe (B2) | der Träger L über e′ hinaus | bis zur Kontaktkurve, höchstens eine Streifenbreite senkrecht zu e′ |
| Kreuzende Fläche, die wächst (C2, C4): Deckel unter einem konkaven Blend, Lochwand unter einem konkaven Blend, Wand eines Vorsprungs unter einem konvexen Blend, Fläche hinter einer Kerbe | ihr Face über die verlorene Kante hinaus | bis der Schnitt die Hinweispunkte verbindet, höchstens `BLEND_EXTENSION_LIMIT` Streifenbreiten |

Eine kreuzende Fläche, die schrumpft (jede Kappe eines konvexen Blends, jede Lochwand unter einem konvexen Blend), wächst nie: Der Schnitt liegt in ihrem alten Face.

**Suchbereich.** Für eine kreuzende Fläche die `uv_box` ihres Face, auf jeder Seite um die Parameterlänge erweitert, die dort `BLEND_EXTENSION_LIMIT` Streifenbreiten im Raum entspricht (die Streifenbreite geteilt durch die kleinste Länge der Ableitung quer zum Rand, konservativ); für das Sheet an einem Kettenende in u bis dorthin, wo die Bogenlänge der Kante jenseits des Endes `BLEND_EXTENSION_LIMIT` Streifenbreiten erreicht. Im Raum begrenzt die Box des Streifens, um dieselbe Länge erweitert. Die geometrischen Algorithmen beschneiden den Suchbereich auf `domain` und melden, wo das einen Ast beendet ([Ohne geschlossene Form](geometrische-algorithmen.md#ohne-geschlossene-form)).

**Scheitern.** Endet der Bereich einer Fläche oder Kurve, bevor der Blend hat, was er braucht (eine NURBS-Fortsetzung faltet sich, ein Pol, die Kante endet in einem Sonderpunkt, kein Querschnitt mehr), scheitert er mit `CannotExtend(what, why)`, mit dem Grund aus `DomainLimit`. Das geschieht nur, wenn ein Ast oder eine Kontaktkurve, die der Blend braucht, dort endet: Eine Fläche, die sich weit draußen faltet, stört nicht, solange der Schnitt vorher liegt.

Die Form der Fortsetzung legt die Geometrie fest: C2 mit abklingender Krümmung. Die Fortsetzung ist nie die vom Anwender entworfene Form, sondern Material, das der Blend hinzufügt oder freilegt, und kurz.

## Beispiel: Innenkante eines Winkelstücks

L-Profil in der xy-Ebene, Dicke t, extrudiert in z von 0 bis d. Die Innenkante E = W ∩ F zwischen der Innenseite des Steges W (Ebene x = t) und der Innenseite des Bodens F (Ebene y = t) ist konkav; ihre Vertices V0 und V1 liegen auf den Deckeln Cap0 (z = 0) und Cap1 (z = d), je mit drei Edges: E und die beiden konvexen Kanten W ∩ Cap bzw. F ∩ Cap. Aufruf mit `Circular(Constant(r))`, r kleiner als beide Schenkel.

- **A:** E hat zwei Lanes in W und F; Öffnung konkav, konstant; r über der Mindestgröße. Keine tangentiale Fortsetzung an V0, V1 → Kette [E], beide Vertices k = 1 mit scharfer Öffnung → Ende. Eine Runde.
- **B:** `BlendSurface(W, F, Circular(r), E, 0, d)`, beide Seiten der Mitte nach B1 in der Luft (konkav), faltet zum Cylinder mit Achse (t+r, t+r, z). Die Kontaktkurven sind die Linien y = t+r auf W und x = t+r auf F; gegen die Loops verfolgt treffen sie nur W ∩ Cap0, W ∩ Cap1 bzw. F ∩ Cap0, F ∩ Cap1, bei z = 0 und z = d, also am Kettenende. Die Deckel stehen senkrecht zu E: Die Hinweispunkte P_W0 = (t, t+r, 0), P_F0 = (t+r, t, 0), P_W1, P_F1 liegen bei den Parametern der Enden, das Sheet wird nicht verlängert.
- **C1, C2:** Kandidaten W, F, Cap0, Cap1. Sheet × W und Sheet × F sind die Kontaktkurven. Sheet × Cap0 ist Plane × Cylinder in geschlossener Form, der Viertelbogen A0 um (t+r, t+r, 0) von P_W0 nach P_F0, mit beiden Punkten als `Hints.through`; ebenso A1.
- **C3:** Die Enden der Bögen fallen mit den Hinweispunkten zusammen: vier neue Vertices. V0, V1 bleiben vorerst.
- **C4:** `split_edge!` der vier Deckelkanten an den Hinweispunkten; `add_edge!` für K_W (P_W0 → P_W1), K_F, A0, A1; `split_face!` teilt W in den Streifen S_W (t ≤ y ≤ t+r) und den Rest W′, F in S_F und F′. S_W verliert die Stücke V0–P_W0 und V1–P_W1 der Deckelkanten, deren andere Seite Cap0 bzw. Cap1 ist: `reroute_loop!` ersetzt im Loop von Cap0 die Lanes P_W0 → V0 → P_F0 durch A0; Cap0 wird größer, der konkave Blend füllt die Innenecke des Deckels. Das Sheet wird entlang A0 und A1 in das Mittelstück B und, falls es verlängert worden wäre, Reststücke geteilt; hier gibt es keine.
- **C5:** S_W, S_F weg; W′, F′, Cap0, Cap1 bleiben. W′ verlangt an K_W den Partner B, F′ an K_F ebenso; Cap0 verlangt an A0 ein Stück mit entgegengesetzter Richtung, das ist B. Alle Edges haben zwei Lanes. `facing` von B ist `Inward` (konkav).
- **C6:** `add_face!` für B mit den Lanes K_W, A1, K_F, A0 und `blend = Section(Circular(r))`, Name `Blend [E]`; `remove_face!` für S_W und S_F löscht E und kaskadierend V0, V1. Die neuen Edges und Vertices bekommen ihre Namen am Ende des Features aus den Faces.
- **D:** W′ hat die Breite b − t − r, F′ a − t − r; liegt eine unter der Mindestgröße: `FaceTooNarrow`.

Acht Faces werden neun: W′, F′, B, zwei größere Deckel, vier unveränderte. Stünde Cap0 schräg zu E, lägen die Hinweispunkte jenseits von z = 0, das Sheet würde bis dorthin gebaut und das Reststück jenseits von A0 in C5 entfernt, weil es an A0 keinen Partner findet. Wäre Cap0 ein ungetrimmtes Patch, dessen Bereich an den Kanten zu W und F endet, läge die ausgefüllte Ecke jenseits von zwei Seiten seines Knotenvektors, in der Fortsetzung seiner Surface an der Ecke beider Seiten. C2 fände A0 dort ohne weiteren Schritt, und Cap0 wüchse in C4 hinein; nur wenn sich die Fortsetzung vorher faltete, schlüge der Blend mit `CannotExtend` fehl.

## Topologie-Methoden

| Methode | Phase |
|---|---|
| `split_edge!`, `add_vertex!`, `add_edge!`, `split_face!`, `cut_ring!`, `join_loops!` | C4 |
| `reroute_loop!` | C4, kreuzende Flächen neu beranden |
| `merge_vertices!`, `VertexMut.set_tol!`, `EdgeMut.set_tol!` | C3 |
| `add_face!` mit `blend`, `remove_face!`, `regroup_shells!` | C6 |

`reroute_loop!` und `blend` an `add_face!` sind für den Blend hinzugekommen ([World](topologie.md#world), [Handles](topologie.md#handles)). Alles andere braucht auch der Boolean.

## Namen

Neue Faces: `Blend [Edge]` für jedes Stück der Blend-Fläche einer Edge, auch nach Trägerwechsel, Klippenkante oder Teilung durch ein Loch (Stücke mit demselben Namen unterscheidet das Feature am Ende als Twins, siehe [Vergabe durch die Features](naming.md#vergabe-durch-die-features)), `Corner [Vertex]` für Eckflächen. Die beiden Teile einer am Auslaufpunkt geteilten Edge zählen als eine Edge der Spezifikation; ihre Blend-Stücke heißen gleich. Alle Stücke von Trägern und kreuzenden Flächen tragen den Namen ihres Originals ([Namen an den Objekten](naming.md#namen-an-den-objekten)). Neue Edges (Kontaktkurven, Querkurven, Gehrungen, Kappen, Schnitte mit kreuzenden Flächen) und Vertices bekommen ihre Namen am Ende des Features aus den Faces, an denen sie liegen; ein Auslauf-Vertex behält seinen. Der Callback liefert nur Namen für `BlendCell`; fehlt einer: `Unnamed`.

**Die IDs in `BlendCell` sind Objekte des Bodys vor der Operation.** Der Callback läuft in C6, nachdem die verrundeten Edges gelöscht sind; das Feature schlägt die Namen deshalb im Eingangszustand nach, und das geht nur mit IDs, die es dort gibt. Für die beiden Fälle, in denen ein Blend-Face an einem Objekt entsteht, das die Operation selbst angelegt hat, gilt:

- **Eckfläche der zweiten Runde:** Der gemischte Knoten wurde in Phase A am ursprünglichen Vertex klassifiziert, auch wenn die erste Runde ihn gelöscht und an seiner Stelle neue Vertices angelegt hat. `Corner` nennt diesen ursprünglichen Vertex.
- **Abgetrenntes Stück einer Edge der Spezifikation:** Trennt die erste Runde mit `split_edge!` ein Stück ab, das eine neue ID bekommt, meldet sein Blend-Stück die Edge der Spezifikation, aus der es stammt, über die Abbildung der Runden (siehe [Phasen](#phasen)).
- **Mitgenommene Kappenkante der ersten Runde:** Eine Edge, die die erste Runde angelegt hat und die zweite über `propagate` in eine Kette aufnimmt, hat im Eingangszustand keinen Namen. Ihr Blend-Stück meldet die Edge der Spezifikation, an die sie in der Kette anschließt: die vorangehende in Richtung der Kette, am Anfang der Kette die folgende. Die Stücke heißen dann gleich und werden als Twins unterschieden, wie Stücke nach einem Trägerwechsel.

## Fälle

Was ein Blend können muss, und wo das Verfahren es erledigt. Alle Fälle ohne Fehlernamen in der Spalte „Behandlung“ bauen; die mit Fehlernamen scheitern benannt an einer benannten Stelle, weil das Modell den Blend nicht zulässt. Die Spalte „Woher“ nennt die Quelle des Falls: dokumentierte Fehler anderer Kernel oder deren dokumentierte Behandlung.

| Fall | Behandlung | Phase | Woher |
|---|---|---|---|
| Eine Edge zwischen zwei Faces, zwei Enden an Dreikant-Vertices (Innenkante eines Winkelstücks) | Kappe durch den Deckel, siehe [Beispiel](#beispiel-innenkante-eines-winkelstucks) | B4, C4 | Grundfall |
| Ring-Edge (Deckel eines Zylinders), geschlossene Kette | Keine Enden, Sheet periodisch, Kontaktkurven geschlossen mit Windungszahl, mit `cut_ring!` in die Träger eingeprägt, keine Naht ([Periodische Flächen](geometrie.md#periodische-flachen)) | B, C4 | Kernel scheitern an der Nahtkante der geschlossenen Edge |
| Kette tangential anschließender Edges | Ketten in A, Querkurven an den Vertices, Stücke schließen G1 an | A, B | Standard in allen Kerneln |
| Grat zweier Rohrbögen (Halbkreise, entlang Teilkreisen gesweept, verschiedene Radien) auf einer Bodenebene | Träger sind Tori, die Kante eine IntersectionCurve, Öffnung variabel aber nie `Smooth` (innere Tangentialität zweier Rohre mit Achsen in der Bodenebene ist nur auf dem Boden möglich); Kontaktkurven periodisch verfolgt; der Grat kommt am Boden senkrecht an, Kappe durch den Boden ohne Verlängerung; Boden wächst | A, B2, C4 | Testfall dieser Architektur |
| Grat endet an der schrägen Endkappe des durchstoßenden Rohrs | Hinweispunkte jenseits des Kettenendes, Sheet bis dorthin gebaut, Kappe eine Plane | B4, C2 | Testfall dieser Architektur |
| Grat zweier Rohre mit fast gleichen Radien | Blend wird am Scheitel schmaler als die Mindestgröße, ohne auszulaufen: Taille, `deep_check` | D | Testfall dieser Architektur |
| Loch unterbricht die Kontaktkurve | `join_loops!` vom Rand zum Loch, dann `split_face!` | C4 | Boolean, Phase 5 |
| Radius knapp unter der Breite | Restface unter der Mindestgröße: `FaceTooNarrow` | D | Onshape „small faces that shrink“ |
| Edge der zweiten Runde verschwindet in der ersten vollständig | `Consumed(edge)` | Runden | Architektur |
| Ende, dessen nächste Kante fast tangential zur Kette steht | Die Kontaktkurve kreuzt den Loop erst jenseits der Suchschranke: `NoCap(vertex)`; die Kante gehört in die Kette, das wählt das Feature | B4 | |
| Chamfer an einer Ecke | Gehrung, drei Ebenen treffen sich in einem Punkt | C | |

## Verworfene Alternativen

- **Blend als Boolean mit einem Keil-Körper.** Der Keil zwischen Streifen und Sheet als Solid, konvex abgezogen, konkav vereinigt. Scheitert am Loch unter einem konkaven Blend: Die Vereinigung füllt das Loch. Das Neuberanden kreuzender Flächen ist die Regel, die Kernel („notch“) tatsächlich anwenden, und sie ist für beide Konvexitäten dieselbe.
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
- **Punkt-im-Body-Test für jedes Sheet-Stück** statt der kombinatorischen Auswahl. Der Test gegen den alten Body kann die Regel „ein Loch bleibt offen“ nicht ausdrücken: Über einem Loch ist auf beiden Seiten des Sheets Luft, und trotzdem geht das Stück weg, weil die Lochwand durch den Blend hindurch wächst. Die Weitergabe über die Lanes trägt diese Entscheidung von der Lochwand zum Sheet.

## Konstanten

Modul: Blend (Operationen).

| Konstante | Wert | Bedeutung | Begründung |
|---|---|---|---|
| `BLEND_EXTENSION_LIMIT` | 2 | Wie weit ein Sheet über das Ende seiner Kette und eine kreuzende Fläche über ihr Face hinaus gesucht werden, als Vielfaches der Streifenbreite (siehe [Verlängern](#verlangern)) | Alles, was ein Sheet trifft, liegt innerhalb einer Streifenbreite vom Streifen; das deckt jede senkrechte und mäßig schräge Kappe ab. Für schräge: Eine Kappe, deren Ebene um 60° von der Querschnittsebene abweicht (also 30° zur Kante), braucht tan 60° ≈ 1,7 Breiten; eine noch schrägere Kappe steht fast parallel zum Sheet, ihr Schnitt ist schlecht konditioniert, und die nächste Kante gehört dann in die Kette. |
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
  NoCap(VertexId vertex)                  # Die Kontaktkurve kreuzt innerhalb der Suchschranke keinen Loop des Trägers
  CornerFailed(VertexId vertex)           # Setback über der Länge einer Edge, oder CornerPatch.new scheitert (Ecke zu steil, Ring schneidet sich, Fit konvergiert nicht)
  # Phase C
  Attach(BooleanError error)              # Wie beim Boolean; OpenOperand kommt nicht vor
  Unnamed(BlendCell cell)                 # Der Callback hat für ein Face keinen Namen geliefert
end

enum ExtendTarget
  Face(FaceId face)                       # Die Surface des Face
  Edge(EdgeId edge)                       # Die Curve der Edge
end
```

Alle außer `Unnamed` sind Scheitern, keine Bugs: Sie hängen vom Modell ab. Das Feature übersetzt IDs in Namen und markiert die Stelle (siehe [Verzeichnis der Fehler](fehler.md#ungultige-operationen)). `BlendSurfaceError.NoSection` des Konstruktors wird zu `TooBig`. Den Grund in `CannotExtend` liefert `Boundary(limit)` eines Schnitts bzw. `domain` der Fläche oder Kurve ([Fortsetzung](geometrie.md#fortsetzung)); jenseits des Kettenendes wird so auch ein fehlender Querschnitt (`NoSection`) zu `CannotExtend` statt `TooBig`.

## Bedarf an die Schichten darunter

Was `blend!` von den anderen Schichten braucht und wo es steht.

| Schicht bzw. Dokument | Was | Wo |
|---|---|---|
| [Boolean](boolean.md) (gleiche Schicht) | Phasen 1 bis 8 für das Anheften; Zuordnung einer neuen Kurve zu einer vorhandenen Edge, auf der sie innerhalb der Toleranz liegt (C3) | [Phasen](boolean.md#phasen), [Aufliegende Gebiete](boolean.md#aufliegende-gebiete) |
| [Auswertung](auswertung.md) | Breite eines Face als größte einbeschriebene Breite; Taille als eigene Prüfung | [Prüfung](auswertung.md#prufung) |
| [Face-Algorithmen](face-algorithmen.md) | `EdgeRef.convexity`: die Öffnung, `Smooth` aus `Edge.smooth`, sonst gemessen; `FaceRef.crossings`: PCurve gegen die Loops, mit Richtung des Übergangs, periodisch; `FaceRef.classify_against` für das Teilen in C4 | [Konvexität einer Edge](face-algorithmen.md#konvexitat-einer-edge), [PCurve gegen die Loops](face-algorithmen.md#pcurve-gegen-die-loops) |
| [Topologie](topologie.md) | `reroute_loop!`; `add_face!` mit `blend`; `Edge.smooth` mit `EdgeMut.set_smooth!` | [World](topologie.md#world), [Handles](topologie.md#handles) |
| [Geometrische Algorithmen](geometrische-algorithmen.md) | `CornerPatch.new(CornerSide sides[]) -> Result<CornerPatch, CornerError>` für Eckflächen, je Seite die Kurve, der Nachbar und die Kurve auf ihm; `Surface.intersect` meldet einen Ast, der am Rand des Bereichs einer Surface endet, als `Boundary(limit)` | [Eckfläche eines Blends](geometrische-algorithmen.md#eckflache-eines-blends), [Ohne geschlossene Form](geometrische-algorithmen.md#ohne-geschlossene-form) |
| [Geometrie](geometrie.md) | `BlendSurface` über die Kontaktpunkte hinaus definiert, v als Lage auf dem Querschnitt, Kontaktkurven als PCurves (`contact_pcurve`), Auslauf im Konstruktor, Normale von der Mitte weg, `BlendSupport.Curve`, die Seite der Mitte je Träger (`NormalSide`, `Turn`), `BlendSection.restricted` mit `Law.Part` und `Law.min`, `BlendSurfaceError` statt `BlendError`; Fortsetzung jeder Surface und Curve mit `domain` und `DomainLimit`, `Law` über [0, 1] hinaus, `contact_pcurve` über einen Bereich | [Blend](geometrie.md#blend), [Fortsetzung](geometrie.md#fortsetzung) |
| [Fehler](fehler.md) | `OperationKind.Blend`; alle Varianten von `BlendError` im Verzeichnis; `BlendSurfaceError` als interner Fehler | [Verzeichnis](fehler.md#ungultige-operationen), [Intern](fehler.md#intern) |

## Offene Fragen

- **Ecken gemischter Konvexität:** was in der zweiten Runde übrig bleibt, wenn der Vertex nach der ersten Runde kein Dreikant mehr ist.
- **Stop mitten in der Edge** (Limits): Der Blend endet an einer Ebene senkrecht zur Edge in gegebenem Abstand, mit einer ebenen Kappe als neuem Face. Kernel bieten das an. Braucht eine Rolle für den Namen der Kappe. Wäre auch der Weg, einen Blend vor einer Taille zu beenden.
- **Blends auf Sheets**, deren Kette am Rand des Sheets endet: Kernel schließen das Ende mit einer Kurve im Parameterraum des Blends zwischen den Enden der Kontaktkurven, tangential zu den Randkanten.
- **Haltelinie:** Der Radius folgt einer Kurve auf einem Träger, die zur Kontaktkurve wird. Ein weiterer Verlauf, implizit definiert.
- **Konstante Sehnenbreite** als eigener Querschnitt (siehe [Geometrie](geometrie.md#offene-fragen)).
- **Reparatur statt Scheitern** bei einem Spine, der enger gekrümmt ist als der Radius: Kernel flicken den Selbstschnitt mit Pflastern. Zunächst `TooBig`.
- **Leistung:** Kosten der Verfolgung in (u, v) bei Trägern mit vielen Loops. Die `IntersectionTable` wird beim Ziehen des Radius nicht wiederverwendet, weil alle Blend-Flächen neu sind (siehe [Leistung im Boolean](boolean.md#leistung)).
- **Dreiflächen-Verrundung (Full Round):** Der Radius ergibt sich aus drei Flächen, die mittlere wird ersetzt. Ein eigener Weg in Phase B, Phase C unverändert.
- **Sweep entlang eines Pfads** als Flächentyp (offen in der [Geometrie](geometrie.md#typen)): Ein Kreis entlang eines Pfads ist dieselbe Kanalfläche wie der Blend mit konstantem Verlauf und könnte dessen Maschinerie teilen.
- **Toleranzen am Auslauf-Vertex:** acht und mehr Kontaktkurven enden in einem Punkt, alle tangential zur selben Ebene; ob die Toleranz des Vertex aus den Fits der Kontaktkurven dort wächst.
