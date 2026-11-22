# Konische Verrundung

## Ziel

Der Fillet bekommt neben dem Kreisquerschnitt den konischen Querschnitt von CADFS (`FilletCrossSection.CONIC` mit `rho`), als Feature des Kernels mit Datei, Protokoll und UI, nicht als Nachbildung im Translator. In der Library scheitern 26 Teile allein daran (Stand `01705077`, [library-goal.md](library-goal.md)).

## Prinzip

Ein konischer Querschnitt ist der Kreisquerschnitt mit anderem Bogen: Ball, Kontaktpunkte und Kontaktkurven sind die der Verrundung mit demselben Radius r, nur die Kurve zwischen den Kontaktpunkten ist ein Kegelschnitt statt des Kreisbogens.

- **Kontakte:** Der Ball vom Radius r rollt wie beim Kreis; seine Fußpunkte L und R auf den Supports sind die Kontaktpunkte.
- **Kurve:** die rationale quadratische Bézier-Kurve mit den Kontrollpunkten L, P1, R und den Gewichten 1, w, 1. P1 ist der Schnittpunkt der Tangenten der Supports in der Ebene des Querschnitts, das sind die Tangenten des Kreises in L und R: P1 = C + (L + R − 2C) / (1 + cos 2α) mit cos 2α = (L − C) · (R − C) / r² und C der Mitte des Balls. Damit ist der Kegelschnitt in L und R tangential an die Supports (G1, glatte Kanten wie beim Kreis).
- **rho:** Der Schulterpunkt (der Punkt bei t = 1/2, auf der Symmetrieachse des gleichschenkligen Dreiecks L, P1, R) liegt bei M + rho · (P1 − M), M die Mitte von L und R. Das ergibt w = rho / (1 − rho): rho < 1/2 eine Ellipse, rho = 1/2 eine Parabel, rho > 1/2 eine Hyperbel. Der Kreisbogen selbst ist der Fall w = cos α; an einer rechtwinkligen Kante rho = √2 − 1 ≈ 0,414.
- **Beleg:** Teil 00115252 (U-Profil, 2500 mm lang, konkave Kanten, r = 10, rho = 0,5): Der Kernel mit Kreisquerschnitt baut 23 967 mm³ mehr als die Referenz, je Querschnitt 4,79 mm². Kreis minus Parabel zwischen denselben Kontaktpunkten: r²(1 − π/4) − r²/6 = 21,46 − 16,67 = 4,79 mm².
- **Parameter quer:** Der Platz v auf dem Querschnitt ist linear im Parameter t der Bézier-Kurve, v = (t − 1/2) · |R − L|: die Kontaktpunkte bei ±|R − L| / 2, wie beim Querschnitt einer Fase. Über die Kontaktpunkte hinaus läuft die Fläche als derselbe Kegelschnitt weiter, je Seite um höchstens die Hälfte des Parameters des Bandes (eine Breite des Bandes bei der Parabel), als eine rationale quadratische Kurve über die ganze Reichweite (eine Kurve vom Grad 2 hat keine inneren Knoten, der Kernel verlangt C2): nur so weit, wie jedes ihrer Gewichte die Hälfte seines Wertes auf dem Band behält. Bei der Hyperbel fallen die Endgewichte (gegen die Asymptote), bei der Ellipse das mittlere (gegen die halbe Umdrehung, ab der es negativ würde); eine flache Ellipse (rho = 0,15) reicht so nur etwa 5 % ihres Parameters über die Kontaktpunkte hinaus.

## Fälle

| Fall | Was der Kernel tut | Folgt aus |
|---|---|---|
| Kante und Supports behalten ihre Form entlang einer Geraden | Extrusion des Kegelschnitts entlang der Kante, exakt | dem Falten wie beim Kreis (Zylinder) |
| ... um eine Achse | Sweep des Kegelschnitts entlang des Kreises der Kante, exakt (Drehfläche) | dem Falten wie beim Kreis (Torus) |
| Reichweite über die Kontaktpunkte hinaus käme der Achse nahe | die Reichweite endet vorher (jeder Kontrollpunkt der Kurve weiter als `ON_AXIS` von der Achse) | die Drehfläche des Kegelschnitts ist an der Achse nicht regulär |
| das Band selbst (Kontaktpunkte und Apex) liegt an der Achse oder jenseits | nicht gefaltet; ohne prozedurale Fläche `Unsupported.Surface` | ebenso |
| Wechsel des Supports über eine glatte Kante, ältere Rundung neu gebaut | der Blend dort ist prozedural: `Unsupported.Surface` | die Kante liegt nicht auf dem neuen Support, das Falten kennt nur Kanten auf ihren Supports |
| Kante oder Support ohne Symmetrie (prozedural) | `Unsupported.Surface` | die prozedurale Fläche kennt nur Kreis und Sehne |
| Tangenten fast parallel (Kante fast ohne Öffnung) | `TooBig` (kein Querschnitt) | P1 nicht entschieden: eine Drehung eines Supports um die Winkelauflösung verschiebt P1 um mehr als die lineare Auflösung |
| Ecke aus drei oder mehr konischen Verrundungen | `Unsupported.Vertex` | eine Kugel gibt es nur für den Kreis, das Eckenpatch fehlt |
| Ecke aus zwei Verrundungen, Ende einer Kette, Kappe | wie beim Kreis und bei der Fase: die Flächen schneiden einander bzw. die Kappe | dem Einnähen, das die Art des Querschnitts nicht kennt |
| Klippenkante (Ball rollt an einer Kante entlang), Auslauf (Supports werden tangential) | wie bei der Fase: Kerbe statt Klippe, `CannotRunOut` | ohne Tangente an einer Kante hat der Kegelschnitt dort keine Kontrollpunkte; am Auslauf fallen L, P1, R zusammen |

Was die Operation über den Querschnitt fragt, beantwortet er selbst: `rolls_a_ball` ist falsch (keine Klippe, kein Auslauf, keine Kugel an der Ecke), `is_chord` ist falsch (keine Ecke der Fase), `contacts_tangential` ist wahr (glatte Kanten, die Berührung zweiter Ordnung mit dem Krümmungsradius des Kegelschnitts am Kontakt).

Wo die Operation einen Bereich der Fläche fragt, rechnet sie ihn über die Abbildung der Plätze in die Parameter der Fläche um (`Blended::surface_region`, `Blended::ends_within`): bei Extrusion und Sweep des Kegelschnitts läuft u der Fläche quer, v längs der Kante, anders als bei der prozeduralen Fläche. Der Bereich eines Bandes bleibt innerhalb des Bereichs, den der Querschnitt hält (`Blended::section_range`), beim Kegelschnitt also innerhalb seiner Reichweite.

## Offen

- Die prozedurale Fläche für konische Querschnitte (Kanten ohne Symmetrie, Freiformflächen als Supports, Wechsel des Supports): 00263318, 00542344, 00703026.
- Das Eckenpatch für drei konische Verrundungen an einer Ecke: 00291226, 00980192.
- Der STEP-Leser liest die konischen Flächen der Referenz jetzt als Ringe von Streifen ([spline-knicke.md](spline-knicke.md)): 00119756, 00264719, 00388616, 00576130 sind korrekt; 00545102 und 00829924 sind gebaut, ihr Volumen weicht um 3,5 % und 5 % ab.

## Verlauf

- 22.11.: konischer Querschnitt gefaltet (Extrusion und Sweep); von den 26 Teilen der Library sind 10 korrekt (00023477, 00113712, 00115252, 00185661, 00297012, 00403316, 00609305, 00653597, 00682162, 00785149). Die Reichweite war zuerst zusätzlich auf eine Breite des Bandes begrenzt; das hielt die Hyperbel von 00403316 vor ihrem Schnitt an, die Grenze ist entfallen.
