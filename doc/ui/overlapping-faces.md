# Aufeinanderliegende Faces

Liegen Faces zweier Bodies an derselben Stelle, entscheidet der Tiefenpuffer Pixel für Pixel zufällig, welche zu sehen ist: Die Netze beider Faces weichen um Rundung voneinander ab und auf gekrümmten Flächen um ihren Sehnenfehler. Das Bild zeigt dann Rauschen oder Flecken einer Face in der anderen. Beispiele: das Ende eines Zylinders auf dem Sheet, bis zu dem er extrudiert wurde; ein Sheet, das auf der Face eines Solids liegt; ein Body, der an seinen eigenen Ort kopiert wurde.

Dieses Dokument legt fest, was der Viewer an solchen Stellen zeigt und woran er sie erkennt. Es gilt für die schattierten Faces der aktiven Ansicht, in ihren Looks und in einer Analyse.

## Regel

**Von den Faces, die an einem Pixel aufeinanderliegen, zeigt das Bild genau einen Body: in Streifen abwechselnd den ersten und den letzten, die Streifen des letzten abgedunkelt.**

Die Begriffe der Regel:

- **Tiefe einer Fläche:** Verglichen werden die Flächen, nicht ihre Netze. Die Tiefe eines Fragments ist die seines Punkts auf dem Dreieck, korrigiert um den Stich der Fläche über dem Dreieck entlang des Sehstrahls (siehe „Erkennung“). Zwei Netze derselben Fläche haben so an jedem Pixel fast dieselbe Tiefe, wie grob sie auch sind.
- **Aufeinander:** Ein Fragment liegt auf der vordersten Fläche des Pixels, wenn seine Tiefe von deren Tiefe um nicht mehr abweicht, als beide Tiefen unsicher sind: um die Rundung der Tiefen und um den Fehler der Korrektur beider Fragmente. Ein ebenes Dreieck hat keinen Stich und keinen Fehler der Korrektur; für ebene Faces bleibt die Rundung. Der Vergleich gilt in beide Richtungen: Auch was weiter vor der vordersten Fläche liegt, liegt nicht auf ihr (das kommt nur am Rand eines Dreiecks vor, das die Mitte des Pixels nicht trifft).
- **Teilnehmer:** die Fragmente, die der Pass der undurchsichtigen Faces zeichnet: nicht weggeschnitten, kein Glas.
- **Erster und letzter Body:** Die Bodies sind in der Reihenfolge der Ansicht nummeriert. Der erste ist der mit der kleinsten Nummer unter denen, die am Pixel aufeinanderliegen, der letzte der mit der größten. Ein Cap (die Rückseite eines Solids, durch den Schnitt gesehen) hat die Nummer 0: Er steht für das Material vor dieser Rückseite und liegt damit vor allem, was auf ihr liegt.
- **Streifen:** unter 45° im Bild, fest am Fenster, `OVERLAP_STRIPE_PIXELS` breit. Jeder Body erscheint in seinem Look mit seiner Hervorhebung. Die Streifen des letzten sind um `OVERLAP_SHADE` dunkler, damit die Schraffur auch zu sehen ist, wenn beide Bodies denselben Look haben.

## Fälle

Alle Fälle folgen aus der Regel; keiner hat eine eigene Entscheidung im Code.

| Was am Pixel aufeinanderliegt | Erster / letzter | Bild |
|---|---|---|
| Faces eines Bodies (auch Vorder- und Rückseite einer dünnen Wand) | derselbe | wie ohne die Regel: der Tiefentest entscheidet |
| Faces zweier Bodies mit verschiedenen Looks | die beiden | Streifen in beiden Looks, die des letzten dunkler |
| Faces zweier Bodies mit demselben Look | die beiden | Streifen desselben Looks, hell und dunkel |
| Faces von drei oder mehr Bodies | der mit der kleinsten und der mit der größten Nummer | Streifen dieser beiden; die dazwischen sind nicht zu sehen |
| Cap und Faces anderer Bodies | Cap (0) / ein Body | nur der Cap: Er ist der erste und wird in keinem Streifen abgelöst |
| Caps zweier Bodies | beide 0 | Cap, wie ohne die Regel |
| Glas auf einer undurchsichtigen Face oder auf Glas | nimmt nicht teil | wie ohne die Regel: Glas liegt über dem Bild dahinter |
| Zwei Flächen, die sich schneiden | entlang der Schnittkurve dünner als ein Pixel aufeinander | nichts zu sehen: Wer an einem solchen Pixel gezeigt wird, ändert das Bild nicht |

Der Cap wird in keinem Streifen abgelöst, weil er nicht „ein Body unter zweien“ ist, sondern davor liegt: Die Regel zeigt den ersten und den letzten nur, wenn der erste kein Cap ist. Das ist die einzige Unterscheidung, und sie folgt aus der Nummer 0.

## Erkennung

Der Viewer rechnet nur im Bildschirm; welche Faces dieselbe Fläche haben, weiß er nicht und fragt er nicht. Er erkennt die Stellen in zwei Pässen vor dem Schattieren, beide über die Faces der Ansicht, in voller Auflösung:

1. **Vorderste Fläche:** Für jedes Pixel die kleinste Tiefe einer Fläche unter den Teilnehmern und der Fehler ihrer Korrektur.
2. **Nummern:** Für jedes Pixel die kleinste und die größte Nummer unter den Teilnehmern, die auf der vordersten Fläche liegen.

Der Pass der Faces liest beides: Ein Fragment, das auf der vordersten Fläche liegt, wird nur gezeichnet, wenn sein Body der ist, den der Streifen zeigt.

**Stich und Korrektur:** Die Eckpunkte eines Dreiecks liegen auf der Fläche, seine Seiten sind Sehnen. Der Stich einer Seite von Ecke i nach j folgt aus ihren Enden und den Normalen dort: s = e · (n_j − n_i) / 8 mit e = p_j − p_i, positiv, wo die Fläche über der Sehne zur Normalen hin liegt (für einen Kreisbogen bis auf einen Fehler dritter Ordnung im Winkel der Seite genau). Über dem Dreieck liegt die Fläche in baryzentrischen Koordinaten um h = 4 · (s₀₁ b₀ b₁ + s₁₂ b₁ b₂ + s₂₀ b₂ b₀) über der Ebene; das ist für jede quadratische Fläche durch die Ecken genau. Entlang des Sehstrahls sind das h / (n · w) mit der Normalen n am Fragment und der Richtung w zum Betrachter. Der Viewer rechnet die drei Stiche einmal je Dreieck aus dem Netz, das der Kernel liefert, und legt sie in die Eckdaten.

**Tiefe aus der Position:** Die Tiefe des Punkts wird aus seiner Position gerechnet, nicht aus dem Fragment gelesen. Die Tiefe des Fragments enthält den Polygon-Offset seines Passes, und der wächst mit der Neigung des Dreiecks: Zwei Netze derselben Fläche bekämen verschiedene Offsets, mehr als die Korrektur ausgleicht.

**Fehler der Korrektur:** `SAG_MODEL_ERROR` mal der größte Stich des Dreiecks, entlang des Strahls. Gemessen stimmen zwei verschiedene Netze einer Regelfläche nach der Korrektur auf 3 bis 9 % ihres Abstands ohne Korrektur überein (Seiten bis 18° Winkel).

**Flach gesehen:** Wo die Fläche fast in Blickrichtung liegt, wächst h / (n · w) über alle Grenzen und trifft der Strahl die Fläche nicht mehr dort, wo das Modell erster Ordnung sie erwartet. Die Korrektur rechnet mit mindestens `SAG_MIN_FACING` für |n · w|.

## Grenzen

- **Dünner als die Unsicherheit:** Zwei verschiedene Flächen, die enger beieinanderliegen als die Unsicherheit ihrer Tiefen, gelten als aufeinanderliegend. Für ebene Faces sind das etwa 30 Stufen des Tiefenpuffers (bei einem Modell von 300 mm rund ein Mikrometer), für gekrümmte ein Achtel des Stichs beider Netze, also ein Bruchteil eines Pixels, solange die Netze zur Ansicht passen.
- **Am Umriss:** Innerhalb der letzten Grade vor dem Umriss einer gekrümmten Fläche (|n · w| < `SAG_MIN_FACING`) können sich zwei Netze derselben Fläche weiter unterscheiden, als die Korrektur ausgleicht. Dort kann ein schmaler Rand ohne Streifen bleiben.
- **Mehr als 2047 Bodies:** Die Nummern laufen von 1 bis 2047 und beginnen dann von vorn (die Pässe halten sie in halber Genauigkeit). Zwei Bodies mit derselben Nummer werden wie einer behandelt.
- **Einfache Schattierung:** Solange die Programme übersetzt werden, zeichnet der Viewer die Faces ohne die Regel.
- **Geist der Vorschau:** Der durchscheinende Geist einer Änderung liegt über dem Bild und nimmt nicht teil.

## Wo es im Code steht

- `scene/face-corners.ts`: die Stiche je Seite eines Dreiecks in den Eckdaten (`expandFaceCorners`).
- `scene/view-geometry.ts`: die Nummer des Bodies je Face (`bodyNumber`) im Zustand ihres Slots.
- `render/shaders/overlap.ts`: die Tiefe einer Fläche (`SURFACE_DEPTH`), wann zwei aufeinanderliegen (`ON_NEAREST`) und was ein Pass davon zeigt (`FACE_OVERLAP`).
- `render/shaders/overlap-passes.ts` und `render/face-overlap.ts`: die beiden Pässe (`FaceOverlap.prepare`).
- `render/shaders/surface.ts`, `render/shaders/analysis.ts`: die Pässe, die die Faces schattieren, wenden `FACE_OVERLAP` an.

## Kosten

Nur für Ansichten mit Faces von mindestens zwei Bodies: zwei weitere Durchläufe der Faces je Bild (ohne Schattierung) und zwei Texturen in der Größe des Zeichenpuffers (zwei 32-Bit-Floats und zwei 16-Bit-Floats je Pixel, dazu der Tiefenpuffer des ersten Passes). Eine Ansicht mit einem Body zeichnet wie bisher. Die Stiche kosten jede Ansicht 12 Bytes je Ecke eines Dreiecks (76 statt 64).

## Konstanten

| Name | Wert | Bedeutung |
|---|---|---|
| `OVERLAP_STRIPE_PIXELS` | 4 | Breite eines Streifens in CSS-Pixeln: breit genug, dass der Look in einem Streifen zu erkennen ist, schmal genug, dass auch eine kleine Stelle mehrere Streifen zeigt |
| `OVERLAP_SHADE` | 0,7 | Faktor auf das Licht der Streifen des letzten Bodies: dunkel genug, dass die Streifen bei gleichem Look zu sehen sind, hell genug, dass der Look des letzten Bodies zu erkennen bleibt |
| `SAG_MODEL_ERROR` | 1/8 | Fehler der Korrektur als Anteil des größten Stichs eines Dreiecks: über den gemessenen 9 % |
| `SAG_MIN_FACING` | 1/8 | kleinstes \|n · w\| der Korrektur, etwa 83° zur Blickrichtung |
| `OVERLAP_DEPTH_STEPS` | 32 Stufen des Tiefenpuffers | Rundung der Tiefen zweier Netze aus einfach genauen Punkten und ihrer Interpolation |
| `BODY_NUMBERS` | 2047 | Nummern, die ein 16-Bit-Float genau hält, ohne die 0 des Caps |
