# purrametric

purrametric ist ein parametrischer B-Rep-CAD-Kernel mit eigener Oberfläche im Browser. Ziel ist ein Kernel auf dem Niveau kommerzieller Kernel: Features mit Historie und stabilen Namen der Topologie (Topological Naming), exakte Geometrie, ein durchgehendes Toleranzmodell und dieselben Ergebnisse auf jeder Plattform, nativ wie in WebAssembly.

Der Kernel ist in Rust geschrieben (`kernel/`), die UI in TypeScript mit React (`app/`).

## Stand

Implementiert ist der erste durchgehende Weg:

- **Sketch:** Punkte, Linien, Kreise, Bögen und Ellipsen in einer Ebene, jeder Sketch mit seinem Ursprung als festem Punkt, geometrische und bemaßende Constraints, ein deterministischer Solver, Trimmen, Teilen und Verlängern, Regionen und Profile.
- **Extrude:** Regionen eines Sketches zu einem neuen Body extrudieren oder mit den Bodies eines Scope vereinigen (`Add`), von ihnen abziehen (`Remove`) oder mit ihnen schneiden (`Intersect`), mit Vorschau beim Ändern der Parameter. Das Extrude beginnt in der Ebene des Sketches oder in einer parallelen Ebene im Abstand des Versatzes (From: Offset), von der aus jede Länge und jedes Ende gemessen wird. Jede Seite eines Solids kann eine Formschräge haben (Draft, nach außen oder nach innen): Lines werden zu geneigten Ebenen, Bögen und Kreise zu Kegeln, Ecken bleiben Ecken. Ein Ende an einem Objekt (Vertex, Face, nächster Body, Body) kann um einen Offset davor oder dahinter liegen: Das Objekt wird entlang der Seite verschoben. Statt entlang der Normale des Sketches kann das Extrude entlang der Richtung einer Kante, einer Linie, einer Face oder einer Ebene gehen, schräg zum Sketch; jede Länge wird dann entlang dieser Richtung gemessen. Prinzip und Fälle: [doc/extrude-start-draft.md](doc/extrude-start-draft.md).
- **Surfaces:** Extrude, Revolve, Sweep und Loft bauen mit demselben Feature wahlweise Sheet Bodies: Die Liste „Volumenkörper/Fläche“ auf der Seite des Features wählt, ob die Flächen der Regionen zu Solids oder die Konturen des Profils zu Sheets werden. Der Tab „Flächen“ des Command Toolbars listet die Features, die mit Sheets arbeiten (dazu Sketch und Plane); ein dort gestartetes Feature baut Sheets und zeigt seine Vorschau vollständig statt als Ghost, auf „Features“ baut es Solids. Als Fläche nimmt das Profil Regionen (ihre Randkonturen, ohne Caps) und Kurven eines Sketches, die sich an gemeinsamen Endpunkten zu offenen oder geschlossenen Ketten verbinden; jedes zusammenhängende Stück ist ein eigener Sheet Body. Die Side Faces heißen wie beim Solid (`Side(…)`), die Randkanten `StartEdge`, `EndEdge` und `SideEdge`. Ein Sheet endet an einer Länge; Enden, die es beschneiden müssten (Up To Next, Up To Body, geneigte Ebene, gekrümmte Fläche), lehnt der Kernel mit `EndTrimsSurface` ab. Ein Solid dagegen endet mit Up To Next, Up To Body und Up To Face auch an einem Sheet, sofern es quer durch das ganze Profil reicht. Der Loft nimmt je Sketch eine Section aus Regionen oder aus einer Kette von Kurven, alle geschlossen oder alle offen; durch offene Ketten läuft er von Ende zu Ende, die Side Edges an den Enden sind Randkanten und erscheinen in der Vorschau als feste Connectors. Prinzip und Falltabellen stehen in [doc/surface-features.md](doc/surface-features.md).
- **Delete Face, Delete Body:** Delete Face entfernt Faces aus ihren Bodies; was von einem Body bleibt, ist ein Sheet (je zusammenhängendem Stück eines), unter den Namen, die alles hatte. Delete Body entfernt ganze Bodies, Solids oder Sheets. Varianten, die das Loch wieder schließen, gibt es noch nicht.
- **Trim Surface:** trimmt Flächenkörper an Bodies (Flächen oder Volumenkörpern) oder an einer Ebene und behält die Stücke vor oder hinter dem Werkzeug; das Werkzeug bleibt. Im Kernel ist das der Boolean eines Sheets mit einem Sheet. Regel und Fälle: [doc/surface-features.md](doc/surface-features.md).
- **Extend Surface:** schiebt Randkanten von Flächenkörpern um einen Abstand nach außen, gemessen entlang der Fläche; die Face wächst auf ihrer eigenen Fläche, es entsteht keine neue. Was an den Enden einer Kante anschließt, läuft auf seiner Kurve weiter, zwei gewählte Kanten treffen sich auf Gehrung. Regel und Fälle: [doc/surface-features.md](doc/surface-features.md).
- **Planar Surface:** baut ebene Flächen aus Kurven, die sich in einer Ebene schließen: Regionen und Kurven von Skizzen und Kanten von Körpern, auch gemischt. Ketten ineinander geben Löcher, Ketten nebeneinander je einen Flächenkörper. Regel und Fälle: [doc/surface-features.md](doc/surface-features.md).
- **Knit:** fügt Flächenkörper entlang ihrer gemeinsamen Randkanten zu einem Flächenkörper zusammen, oder zu einem Volumenkörper, wenn sie sich schließen. Keine Face geht verloren, keine entsteht. Regel und Fälle: [doc/surface-features.md](doc/surface-features.md).
- **Offset Surface:** kopiert Flächen in einem Abstand entlang ihrer Normalen als neuen Flächenkörper mit derselben Topologie; wo sich die versetzten Flächen treffen, liegen ihre Kanten. Regel und Fälle: [doc/surface-features.md](doc/surface-features.md).
- **Thicken:** macht aus einem Flächenkörper einen Volumenkörper einer Dicke, vorn, hinten oder auf beiden Seiten: der Körper zwischen zwei versetzten Kopien der Flächen, am Rand durch Seitenflächen geschlossen. Regel und Fälle: [doc/surface-features.md](doc/surface-features.md).
- **Aufeinanderliegende Faces:** Wo Faces zweier Bodies an derselben Stelle liegen (das Ende eines Zylinders auf dem Sheet, bis zu dem er reicht), zeigt der Viewer beide Bodies in Streifen statt des Rauschens des Tiefenpuffers; die Streifen des zweiten sind dunkler, damit sie auch bei gleichem Material zu sehen sind. Regel und Fälle: [doc/ui/overlapping-faces.md](doc/ui/overlapping-faces.md).
- **Revolve:** Regionen eines Sketches um eine Achse drehen (eine Linie eines Sketches oder eine gerade Kante), zu einer Seite, symmetrisch oder in zwei Richtungen, bis zur vollen Umdrehung; Profile aus Linien, Kreisen und Kreisbögen ergeben Ebenen, Zylinder, Kegel, Kugeln und Tori (auch Zitronen- und Apfelform), Profile, die die Achse berühren, Pole und Spitzen. Ellipsen und Splines im Profil lehnt der Kernel mit `Unsupported` ab, ein Profil, das die Achse kreuzt, mit `CrossesAxis`.
- **Sweep:** Regionen eines Sketches entlang eines Pfads aus Linien, Bögen, Ellipsen und Splines eines oder mehrerer Sketches austragen; der Pfad ist eine Kette, offen oder geschlossen, auch über Ebenen hinweg, und an Ecken zwischen geraden Stücken läuft das Profil auf Gehrung. Das Profil wird starr mitgeführt, in der Lage zum Pfad, in der es gezeichnet ist, auch schräg oder abseits des Pfads; der Revolve dreht auch um eine Achse außerhalb der Ebene des Profils. Revolve und Sweep haben dieselben Ergebnisse wie Extrude (neuer Body, `Add`, `Remove`, `Intersect`). Regel und Fälle: [doc/sweep.md](doc/sweep.md).
- **Boolean:** Vereinigung, Differenz und Schnitt von Solids und Sheets nach dem Ablauf der Architektur (Kandidaten, Ereignisse, Schnittkurven, Gruppen, Einprägen, Klassifizieren, Zusammenbauen), mit aufliegenden Flächen, Hohlräumen, mehreren Werkzeugen und Berührungen in Kanten und Punkten; was keine Mannigfaltigkeit ergibt (z. B. eine Wand der Dicke 0), scheitert mit `NotManifold`. Ein Sheet als Werkzeug beschneidet einen Solid (der Teil vor bzw. hinter dem Sheet bleibt), ein Solid beschneidet ein Sheet; die Vereinigung mit einem Sheet und Booleans zweier Sheets lehnt der Kernel ab (`SheetOperands`). Schnitte von Flächen in geschlossener Form: Ebenen und gerade Flächen gleicher Richtung, Flächen mit gemeinsamer Achse (Kreise), schräge Ebenen durch Zylinder und Kegel (Ellipsen bzw. Parabeln und Hyperbeln), Ebenen durch die Achse eines Torus, Kegel mit gemeinsamer Spitze und gleich große Zylinder mit sich kreuzenden Achsen. Alle übrigen Paare werden verfolgt: Startpunkte mit Garantie über Normalenkegel, Schnittkurven (`IntersectionCurve`) mit einem gemeinsamen Fit von Kurve und PCurves als B-Splines; kreuzen sich Äste (z. B. die Acht eines Zylinders, der die Wand eines anderen innen berührt), endet jeder Ast im Kreuzungspunkt, und in seiner Berührzone folgt die Kurve der Führung statt des Korrektors.
- **Boolean-Feature:** Bodies vereinigen, voneinander abziehen (auch mit behaltenen Werkzeugen) oder schneiden.
- **Mirror:** Bodies (Solids und Sheets) an einer Basisebene, einer planaren Face oder einer Konstruktionsebene spiegeln, als eigene Bodies oder mit ihrem Original vereinigt; dabei verschmelzen Faces, die über die Spiegelebene hinweg auf derselben Fläche liegen. Die Faces eines Spiegelbilds heißen `Copy` ihres Originals, Edges und Vertices nach den Faces um sie. Das Spiegelbild behält die Parametrisierung jeder Fläche; Rotationsflächen bekommen dabei ein linkshändiges Frame und jede Face blickt auf die andere Seite ihrer Fläche (`Facing`), Ebenen, Kreise und Ellipsen bleiben rechtshändig. Dass kein Ergebnis von der Händigkeit abhängt, prüfen Gegenproben: jeder SSI-Test, jeder Test des Booleans und jeder Test des Blends läuft zusätzlich mit gespiegelten Operanden. Features werden gespiegelt, indem sie im Spiegelbild neu regeneriert werden: Ihre Sketches liegen gespiegelt, und was ein Feature relativ zur Normalen des Sketches oder als Drehsinn angibt, wird umgekehrt ([doc/pattern.md](doc/pattern.md), Abschnitt 17).
- **Transform:** Bodies (Solids und Sheets) verschieben oder drehen, an ihrem Platz oder als Kopie: um einen Vektor, entlang einer Richtung um einen Abstand, von einem Punkt zu einem anderen oder um eine Achse. Ein verschobener Body behält jeden Namen, spätere Referenzen finden ihn an seinem neuen Ort; eine Kopie heißt `Copy` ihres Originals wie das Bild eines Mirror und trägt seine Looks und Gewinde. Skalieren fehlt noch. Regeln und Fälle: [doc/transform.md](doc/transform.md).
- **Linear Pattern und Circular Pattern:** Bodies (Solids und Sheets) entlang einer oder zweier Richtungen bzw. um eine Achse kopieren, jede Kopie ein eigener Body; Richtung und Achse aus einer Base Axis, einer Edge, einer Kurve eines Sketches, einer Face oder einer Konstruktionsebene, Equal spacing, ein zweiter Arm (symmetrisch oder eigen), Pattern seed only, Instances to Skip (Marker an jeder Instanz in der Vorschau, ein Klick überspringt sie oder holt sie zurück). Die Kopie einer Face heißt `Copy` ihres Originals mit der Instanz `(i, j)` als zweiter Quelle, unabhängig von der Anzahl. Features werden an jeder Instanz neu regeneriert: Die Sketches, die sie verwenden, bewegen sich mit; ein Objekt eines früheren Seed-Features (z. B. die Edge, die ein Fillet verrundet) wird durch dessen Kopie ersetzt; Enden an Faces, Through All und der Scope werden je Instanz neu gelöst. Features wählt man auf der Seite per Klick im Feature-Baum. Regeln und Fälle: [doc/pattern.md](doc/pattern.md).
- **Fillet:** Edges und die Edges gewählter Faces mit konstantem Radius pro Set verrunden, tangential anschließende Edges mitgenommen. Gerade und kreisförmige Edges zwischen Flächen, die entlang der Edge ihre Form behalten (Ebenen, Zylinder, Kegel, Kugeln, Tori aus Extrude, Revolve, Sweep und Booleans), werden zu Zylindern, Tori oder Kugeln; an den Enden Kappen (die Endfläche wird gekürzt oder wächst), Gehrungen zweier Blends und Kugelecken dreier Blends gleichen Radius. Was darüber hinausgeht (andere Edges, Ausläufe, Überläufe, gemischte Ecken, Streifen mit Löchern oder sich überlappende Streifen), scheitert mit `Operation.Blend.Unsupported.<Grund>`.
- **Chamfer:** Edges und die Edges gewählter Faces entlang einer geraden Sehne abschrägen, je Set mit gleichen Abständen, zwei Abständen oder Abstand und Winkel, und auf derselben Blend-Operation wie der Fillet. Ein Abstand ist der Versatz von der Fläche, nicht eine Länge auf ihr: An einer rechtwinkligen Edge liegt die Kontaktkurve auf der einen Fläche im Abstand der anderen. „Seite tauschen“ tauscht die zwei Abstände; links und rechts gelten entlang der Kette, die aus der ersten Edge eines Sets entsteht, von außerhalb des Materials gesehen. Eine Fase überläuft nur mit einer Kerbe.
- **Hole:** Bohrungen an Punkten von Sketches, entlang der Normale ihres Sketches: einfach, mit Counterbore oder Countersink, blind mit Bohrspitze (118°) oder durch alles, ab dem Eintritt ins Bauteil (wo die Achse zuerst in einen Body des Scope eintritt) oder ab der Sketch-Ebene; viele Instanzen in einem Boolean, ihre Faces nach Rolle (`Bore`, `Counterbore`, `Shoulder`, `Countersink`, `Entry`, `Tip`) und Punkt benannt. Die Seite der Bohrung füllt die Maße aus Presets der Normbohrungen metrischer Schrauben: Gewindebohrung (ISO-Regelgewinde mit Kernloch nach ISO 2306), Durchgangsbohrung (ISO 273, fein, mittel, grob), Senkung für Zylinderschrauben (ISO 4762, DIN 974-1) und für Senkschrauben (ISO 10642, DIN 74 F), M1.6 bis M24. Ein kosmetisches Gewinde (Nenndurchmesser, Steigung, ganze Länge oder Tiefe) ist Information, keine Geometrie; die Model Views melden jedes Gewinde mit den Faces, die es tragen, und je Bohrung ihre Achse; der Viewer schattiert auf diesen Faces die Gänge des Gewindes (eine Schraubenlinie mit seiner Steigung) im Modell und im Ghost, die Seite der Bohrung listet die Faces in der Vorschau.
- **Shell (Hollow):** macht aus Volumenkörpern Wände einer Dicke, innen oder außen, offen an den gewählten Faces oder geschlossen um einen Hohlraum. Die Wände sind die Differenz des Körpers und seines Offsets (jede geschlossene Face um die Dicke versetzt, jede geöffnete an ihrem Ort); der Boolean entscheidet Öffnung und Rand. Wo der Offset seine Topologie ändern müsste (Rundungen kleiner als die Dicke, Bereiche dünner als zwei Dicken, Stufen an tangentialen Öffnungen), scheitert das Feature mit dem Objekt, das es zeigt. Regel und Fälle: [doc/hollow.md](doc/hollow.md).
- **Part:** Liste der Features mit Regeneration, Rollback, Unterdrücken, Undo und Redo, stabile Namen für Faces, Edges und Vertices, Speichern und Öffnen im eigenen Dateiformat, im Browser oder als Datei.
- **STEP-Export:** Der Befehl „STEP exportieren“ in der Titelleiste schreibt die Volumenkörper des Bauteils als STEP-Datei (AP214, Millimeter) mit dem Namen des Bauteils, jeden Körper mit dem Namen, den die UI zeigt. Ebenen, Zylinder, Kegel, Kugeln, Tori, Linien, Kreise, Ellipsen und die NURBS des Kernels stehen exakt in der Datei, die Extrusion einer NURBS-Kurve als die B-Spline-Fläche, die sie ist; Blend-, Sweep- und Loft-Flächen, die Extrusion eines Kegelschnitts und Kurven auf Flächen nähert der Kernel als B-Splines auf 10⁻⁶ mm an (Fit der geometrischen Algorithmen), jede Face wird beim Schreiben geprüft (ihre Edges liegen im geschriebenen Patch, die Lücke zwischen geschriebenen Edges und Flächen ist gemessen), und die Unsicherheit der Datei nennt die größte gemessene Lücke; eine Face, die durch eine ihrer Edges zweimal läuft, ohne dass ihre Fläche dort schließt (der verdrehte Sweep eines Rings), wird abgelehnt. Der eigene Leser des Kernels liest die Datei zurück; Sheets werden nicht geschrieben, Farben auch nicht.
- **Geometrie:** Ebene, Zylinder, Kegel, Kugel, Torus, Extrusionsfläche und NURBS-Fläche; Linie, Kreis, Ellipse und NURBS-Kurve (rational, offen oder periodisch). NURBS entstehen bisher nur als Fits von Schnittkurven und PCurves, noch durch kein Feature.
- **UI:** Feature-Baum, Feature Settings, Sketcher, 3D-Ansicht in WebGL 2, Deutsch und Englisch.
  - Bauteile als Dokumente: Der Name des Bauteils steht in der Titelleiste und an der Wurzel des Feature-Baums; ein Klick auf ihn benennt das Bauteil um. „Speichern“ (Strg+S) legt das Bauteil unter seinem Namen im Browser ab (IndexedDB), ein unbenanntes Bauteil bekommt dabei zuerst einen Namen (vorgeschlagen „Bauteil 1“, „Bauteil 2“, …); liegt dort schon ein anderes Bauteil gleichen Namens, fragt die App, ob es ersetzt wird. „Öffnen…“ (Strg+O) zeigt die gespeicherten Bauteile, das zuletzt gespeicherte zuerst, öffnet oder entfernt eines oder öffnet eine Datei; ein Bauteil aus einer Datei heißt wie die Datei. „Herunterladen“ speichert das Bauteil als `<Name>.purr`. Ein umbenanntes gespeichertes Bauteil wird im Browser mit umbenannt. Name und Speicherstand liegen im Autosave mit dem Inhalt in einem Schreibvorgang, sodass ein Reload nie einen Namen an einen fremden Inhalt hängt.
  - Ursprung (im Modell und im offenen Sketch, im HUD ein- und ausblendbar) und ein Achsenkreuz X/Y/Z unten links.
  - Leertaste oder der Button im HUD zeigt den View Selector um das Modell: einen transparenten Würfel mit abgeschnittenen Kanten und Ecken, dessen 26 Flächen die Standardansichten wählen (die sechs Seiten Front, Back, Left, Right, Top und Bottom, die zwölf Ansichten zwischen zwei Seiten und die acht Isometrien). Der Würfel hat eine eigene Perspektive, und Seiten, die von innen zu sehen sind, stehen nach außen abgesetzt neben ihm, sodass jede Fläche aus jeder Blickrichtung erreichbar ist; Alt greift durch die vordere Fläche auf die dahinter. Die Fläche unter dem Zeiger leuchtet auf und nennt ihre Ansicht, ein Klick dreht das Modell dorthin. Die mittlere Maustaste dreht Würfel und Modell gemeinsam. Leertaste, Escape, ein Klick neben die Flächen oder außerhalb der Ansicht schließen ihn; die Kamera kehrt dann zurück, wenn sie nicht bewegt wurde. In Eingabefeldern bleibt die Leertaste eine normale Texteingabe.
  - Ein Feature konsumiert die Sketches seiner Eingabe: Extrude und Revolve die Sketches ihrer Regionen, Sweep die von Profil und Pfad, Loft die seiner Sections und Guides, Hole die seiner Punkte; ein Sketch konsumiert die Construction Plane, auf der er liegt. Der Feature-Baum zeigt das Konsumierte eingeklappt im ersten Feature, das es konsumiert (`consumedBy`). Beim Konsumieren blendet der Kernel Sketch bzw. Plane aus, im selben Schritt der Historie; konsumiert nach einer Änderung kein Feature mehr, z. B. weil es gelöscht wurde, blendet er es wieder ein. Über das Kontextmenü lässt sich ein konsumierter Sketch wieder einblenden, um mit ihm weiterzuarbeiten. Während ein Feature bearbeitet wird, zeigen Vorschau und Eingabe seine konsumierten Sketches und Planes auch dann, wenn sie ausgeblendet sind. Die Rollback-Leiste liegt zwischen den Features der obersten Ebene; vor einem Feature abgelegt, rollt sie auch das zurück, was es konsumiert.
  - Hover verbindet 3D-Ansicht und Feature-Baum: Ein Objekt unter dem Zeiger leuchtet auch im Baum auf (die Features, die es erzeugt haben, und sein Body), eine Zeile im Baum lässt ihre Faces bzw. die Kurven und Regionen ihres Sketches aufleuchten. Ein Rechtsklick auf eine Basisebene oder eine planare Face bietet einen Sketch darauf an.
  - Die Seite eines Features mit Ergebnis bietet während der Bearbeitung die Vorschau-Modi „Keine“, „Transparent“ und „Vollständig“ (`None`, `Ghost`, `Full`), die Seite eines Sketch nicht. Standard ist „Transparent“: Das Modell bleibt, wie es vor dem Feature war, und nur die neuen Flächen liegen als nicht auswählbarer Ghost darüber, bei einer Verrundung also die Blends, nicht die beschnittenen Faces; auch was im Material liegt (eine Tasche) ist sichtbar. „Vollständig“ zeigt das vorgeschlagene Teil, „Keine“ sendet keine Preview-Anfragen und verwirft wartende Anfragen lokal. Was die Auswahlfelder halten, ist in allen Modi als ausgewählt zu sehen und anklickbar, auch wenn das gezeigte Ergebnis es nicht mehr enthält (z. B. eine verrundete Edge). Mouseover auf Einträgen der Auswahlfelder hebt ihre Ausgangsgeometrie auch verdeckt oder nach Verbrauch durch das Feature hervor, einschließlich Regionen ausgeblendeter Sketches. Die Preview-Einstellung gehört nur zum offenen Entwurf.
  - Im Sketcher rasten Punkte am Ursprung ein; Coincident, Midpoint und Concentric verbinden Objekte (z. B. einen Kreismittelpunkt mit dem Ursprung), Symmetric macht zwei Punkte zu Spiegelbildern an einer Linie, Collinear legt Linien auf eine gemeinsame Gerade.
  - Vertices und Edges des Modells und Punkte und Kurven früherer Sketches lassen sich im Sketch fangen, bemaßen und in Relationen nennen; das Ende einer Kurve eines früheren Sketches, auch einer Spline, ist dabei ein Punkt, mit dem z. B. die Mitte eines Profils zusammenfällt. Pierce legt einen Punkt dorthin, wo eine Kante oder eine Kurve eines früheren Sketches die Ebene durchstößt. Regel und Fälle: [doc/sketch-outside.md](doc/sketch-outside.md).
  - Polygon zeichnet ein regelmäßiges Vieleck aus Mittelpunkt und Ecke mit der Zahl der Seiten auf der Seite des Werkzeugs (3 bis 100); seine Ecken liegen auf einem Hilfskreis, seine Seiten sind gleich lang.
  - Entf löscht auch Punkte: gezeichnete Punkte und Fit-Punkte einer Spline, die durch die übrigen weiterläuft. Ein Punkt, den eine andere Entity braucht (z. B. das Ende einer Linie), geht nur mit ihr.
  - Text setzt ein Klick; danach wird getippt, und der Kernel zeigt den Text dabei. Die App bringt Schriften mit (Open Sans, Roboto Slab, Noto Serif, Droid Sans Mono), eigene TrueType-Dateien lassen sich laden (siehe [doc/sketch-text.md](doc/sketch-text.md)); ein Doppelklick auf einen Text ändert ihn.
  - Split teilt eine Linie oder einen Bogen an der geklickten Stelle (auch an einem Schnittpunkt oder in der Mitte), an einem Punkt alles, worauf er liegt. Extend verlängert das Ende, das dem ersten Klick am nächsten liegt, bis zur Kurve des zweiten Klicks, auch bis zu einer Kante des Modells; der Kernel zeigt die Verlängerung als Vorschau.
  - Smart Dimension (Taste D): ein oder zwei Objekte wählen; der Kernel bietet die möglichen Bemaßungen an, der Zeiger wählt horizontal, vertikal oder ausgerichtet bzw. den Winkelsektor; ein Klick setzt die Bemaßung, der Editor nimmt Ausdrücke mit Einheiten (`2*(10+5)`, `1in`, `90-30deg`).
  - Beschriftungen von Bemaßungen und ganze Entities lassen sich ziehen (eine Linie verschiebt sich, ein Kreis oder Bogen ändert den Radius).
- **Entwicklung:** Eine geänderte Komponente tauscht Vite ohne Neuladen aus (React Fast Refresh). Lädt die Seite doch neu (Store, Viewer, ein neuer Kernel, F5), macht sie dort weiter, wo sie war: Kamera, eingeblendete Ebenen und Ursprung, Tabs, ein offener Sketch, eine offene Feature-Seite mit ihrem Entwurf und die Auswahl; das Teil kommt aus dem Autosave. Startet der Kernel neu, öffnet die App das Teil wieder und stellt Sketch, Seite und Auswahl ebenso wieder her. Die UI hält dafür die Namen selbst (ihre Knoten), die neue Session gibt ihnen ihre Nummern (`Resync`).
- **Masseeigenschaften:** Im Tab `Evaluate` misst das Werkzeug Oberfläche und bei Solids Volumen, Masse, Schwerpunkt, Hauptmomente und Hauptachsen sowie Trägheitsmomente und Produkte am Schwerpunkt und am Weltursprung. Ohne Auswahl werden alle Körper gemessen; ausgewählte Faces, Edges und Vertices bestimmen ihre Körper. Die gemeinsame Dichte wird in g/cm³ eingegeben, Ergebnisse in mm, g und g·mm² angezeigt. Sheets tragen nur zur Oberfläche bei; überlappende Körper zählen einzeln.
- **Auswerten:** Im Tab `Evaluate` stehen neben den Masseeigenschaften die Werkzeuge zur Prüfung von Form und Aussehen; die Geometrie rechnet der Kernel, die UI zeigt sie. Die Einstellungen der Werkzeuge bleiben über einen Reload erhalten.
  - **Messen:** Eine oder zwei ausgewählte Faces, Edges oder Vertices: Art, Fläche bzw. Länge, Radius, Mittelpunkt, Achse, Normale bzw. Richtung, Punkt; für zwei der kleinste Abstand mit Fußpunkten und Komponenten, den eine Branch-and-Bound-Suche zertifiziert (wo die nächsten Punkte eine Kurve oder Fläche bilden, meldet sie die bewiesene Untergrenze), dazu Winkel, Normalabstand paralleler Ebenen und Abstand von Mitten bzw. Achsen. Die Strecke steht beschriftet in der Ansicht.
  - **Schnittansicht:** Das Modell an einer Basisebene mit Abstand aufgeschnitten, die Schnittfläche der Solids als Kappe gefüllt; was abgeschnitten ist, ist nicht wählbar. Der Schnitt bleibt, bis er ausgeschaltet wird.
  - **Zebrastreifen, Formschräge, Krümmung:** Färben die Faces, eine Analyse zur Zeit, auch während eine Feature-Seite offen ist: Spiegelung von Streifen oder Isophoten zu einem Licht; Formschräge gegen eine Entformungsrichtung (Achse, umgekehrt, oder die Richtung einer gewählten Ebene, planaren Face oder geraden Edge); Gaußsche, mittlere, größte, kleinste Krümmung oder kleinster Radius an den Punkten der gezeigten Meshes, über den automatischen Bereich des Kernels (5. bis 95. Perzentil nach Fläche) oder einen festen, mit Hauptkrümmungen und -richtungen unter dem Zeiger.
  - **Krümmungskamm:** Zähne entlang ausgewählter Edges, Sketch-Kurven und Isolinien von Faces, die Hüllkurve durch ihre Spitzen und der kleinste Radius beschriftet.
  - **Stetigkeit:** G0 bis G3 an den glatten Edges des Modells oder an gewählten Edges, gegen Toleranzen beurteilt (G3 analytisch aus dritten Ableitungen); die Edges in der Ansicht nach ihrem Zustand gefärbt, auf Wunsch mit den Abweichungen aufgetragen, und als sortierbare Tabelle, die sich kopieren lässt.
  - **Material und Licht:** Looks aus einer Bibliothek (Druck, Metall, bearbeitetes Metall, Kunststoff, Glas, Sonstige) für das Teil, Features oder Faces, mit Farbe, Rauheit und den Einstellungen des Looks (Schichthöhe und Aufbaurichtung, Achse, Werkzeugdurchmesser, Texturgröße); die Ansicht zeigt sie vor dem Anwenden. Das Teil speichert sie (ein Schritt der Historie, in der Datei), Faces über ihre Namen, sodass ein Look die Regeneration übersteht. Nur Optik, kein physikalisches Material. Dort wird auch das Licht der Ansicht eingestellt (Helligkeit, Richtung und Stärke des Hauptlichts, Studio, Schatten, Umgebungsverdeckung); im Menü der Darstellungsarten schaltet „Material-Darstellung“ die Materialien aus und an, sobald ein Look gesetzt ist. Beides bleibt über einen Reload erhalten.
  - Die Shader des Viewers werden im Hintergrund kompiliert (`KHR_parallel_shader_compile`, ohne die Extension um einen Frame verschoben); bis ein Programm bereit ist, zeichnet die Ansicht eine einfachere Fassung.
- **X-Ray:** Im Tab `Evaluate` zeigt ein Klick auf eine Face, Edge oder einen Vertex, was der Kernel davon hält: Name, Geometrie mit Parametern, Topologie und die Tessellierung (Punkte, Dreiecke, Qualität), dazu in der 3D-Ansicht die Dreiecke mit ihren Seiten und Punkten bzw. die Abtastung einer Edge.
- **Debugger:** Ein Tab `Debug`, mit dem man den nativen Kernel im Browser unter gdb anhält, durch den Rust-Code steppt, Variablen mit ihren Typen ansieht (auch per Mouseover im Quelltext) und Geometrie aus Variablen in der 3D-Ansicht zeichnet.
- **Docs:** Der Befehl `Docs` im Tab `Debug` öffnet die gebaute Doku des Kernels in einem neuen Tab: eine Seite pro Funktion mit Parametern, Beispiel, Aufrufern und Walkthrough. `npm run docs` in `app/` baut sie nach `kernel/target/walkthroughs` (von Grund auf etwa drei Minuten, ohne Änderung etwa zehn Sekunden, braucht `rust-analyzer`); von dort liefert sie der Entwicklungsserver aus, ohne Build antwortet er mit 404. `index.html` öffnet auch ohne Server aus dem Dateisystem.
- **Part-Tests:** Teile mit Erwartungen in `kernel/parts`, geordnet nach Feature, solche, die bauen, und solche, die berechtigt scheitern. Jeder Test prüft Gültigkeit, dass der Trace das Ergebnis nicht ändert (aus und voll), Anzahlen, Volumen, Fläche und Schwerpunkt und vergleicht sich mit seinem freigegebenen Snapshot, alles Gemessene innerhalb einer Toleranz. Im Tab `Debug` zeigt der Befehl Part-Tests alle Tests mit Urteil und Laufzeit, öffnet das Teil eines Tests, gibt geänderte Tests frei und legt das offene Teil mit „Als Test speichern“ als neuen Test an (die Erwartungen schlägt der Runner aus dem Ergebnis vor). `kernel/parts/perf` enthält große Teile (z. B. 900 Bohrungen in einer Platte) für die Laufzeit.

- **Bug-Reports:** Der Knopf „Bug melden“ in der Titelleiste (Strg+Umschalt+B) speichert jederzeit das Teil, das, was gerade versucht wird (der offene Sketch in seinem jetzigen Stand oder der Entwurf der offenen Feature-Seite), eine Notiz und die letzten Anfragen und Meldungen in `bug-reports/<Zeitpunkt>/` (von git ignoriert), dazu die Reproduktionsdatei eines Bugs des nativen Kernels.

Noch nicht implementiert sind unter anderem variable Radien, Verrundungen mit prozeduralen Flächen und Features, die NURBS-Flächen erzeugen.

## Aufbau

```text
kernel/                 Rust-Workspace, ein Crate pro Schicht (kernel/crates/<name>, Paket pm-<name>)
  layers.toml           erlaubte Abhängigkeiten zwischen den Crates, von einem Test geprüft
  lints/                eigene Lints des Kernels für Dylint (float_comparison), mit eigener nightly-Toolchain
  parts/                Part-Tests: <name>.part.json, <name>.test.toml (Erwartungen), <name>.snap.json (Snapshot)
app/                    npm-Workspace der UI
  packages/ui           React: Rahmen, Panels, Modi, Features, Sketcher, Debug-Tab
  packages/store        Zustand der App und die Abläufe zwischen UI und Kernel, Zustand des Debuggers
  packages/viewer       3D-Ansicht in WebGL 2, ohne React
  packages/kernel-client Warteschlange und Transporte zum Kernel, DAP-Client des Debuggers
  packages/protocol     aus Rust erzeugte Typen der Nachrichten und ihr Umschlag
  apps/web              die Web-App, die alles zusammensetzt; server/ enthält die Debug-Bridge, die Part-Tests und die Doku für Vite
  e2e                   End-to-End-Tests mit Playwright
doc/doku-schreiben.md   wie der Code dokumentiert wird (Deutsch)
doc/ui                  Doku der UI (Deutsch), z. B. die Regeln der Icons
tools/walkthroughs      baut die Doku des Kernels aus Code, Katalogen und Aufzeichnungen
tools/float_comparisons.py zählt die Meldungen des Lints float_comparison pro Crate
```

Die Schichten des Kernels von oben nach unten: `features`, `exchange` (STEP lesen und schreiben), `operations`, `analysis`, `face-algorithms`, `oriented-geometry`, `topology`, `sketch`, `font` (TrueType-Schriften für Texte im Sketch), `geometric-algorithms`, `geometry`, `arena`, `errors`, `naming`, `numerics`, `cache`, `trace`. Darüber liegen `protocol` (die Nachrichten an die UI), `api` (Session und Abbildung auf das Protokoll), die Transporte `wasm` und `server` und die Tests `testing` (Part-Tests und Library).

Der Kernel läuft entweder als WebAssembly in einem Web Worker oder nativ hinter einem lokalen HTTP-Server (`pm-server`). Die UI spricht mit beiden dasselbe Protokoll.

## Voraussetzungen

- **Rust** über [rustup](https://rustup.rs). `rust-toolchain.toml` legt die Version fest; rustup installiert sie samt Clippy, rustfmt und dem Target `wasm32-unknown-unknown` beim ersten Aufruf von `cargo`.
- **Node** 26.12.1 (`.tool-versions`) mit **npm** 12.2.1 (`packageManager` in `app/package.json`).
- **gdb** ab Version 14 (mit Unterstützung für das Debug Adapter Protocol), für den Debug-Tab und für den Test der Pretty Printer des Kernels (im Testlauf des Kernels).
- **Python 3** für `npm run docs` und `tools/float_comparisons.py`.
- **cargo-nextest** für den Testlauf des Kernels: `cargo install cargo-nextest@0.9.146 --locked`.
- **Dylint** für die eigenen Lints des Kernels: `cargo install cargo-dylint@6.3.1 dylint-link@6.3.1 --locked`. Die Toolchain der Lints (`kernel/lints/*/rust-toolchain.toml`, nightly) installiert rustup beim ersten Aufruf.
- **hf** 2.3.0, das Kommandozeilenwerkzeug von Hugging Face aus dem Python-Paket `huggingface_hub` (`pip install huggingface_hub==2.3.0`), nur zum Herunterladen der Library (`pm-testing library fetch`).

Einmal die Abhängigkeiten der UI installieren:

```sh
cd app
npm ci
```

## Starten

Alle Befehle im Verzeichnis `app/`.

**Mit dem Kernel als WebAssembly** (wie im fertigen Produkt):

```sh
npm run dev
```

Das baut den Kernel nach `apps/web/public/kernel/pm_wasm.wasm` und startet Vite. Die App läuft dann unter der Adresse, die Vite ausgibt (normalerweise http://localhost:5173).

**Mit dem nativen Kernel**, z. B. um ihn im Terminal zu beobachten:

```sh
npm run dev:native
```

Das startet `pm-server` (Port 7001) und Vite zusammen; die Seiten dieses Vite sprechen ohne weiteres mit dem nativen Kernel. Eine Seite kann den Kernel auch selbst wählen: `?kernel=worker` nimmt den WebAssembly-Kernel, `?kernel=http` den nativen. Port 7001 muss frei sein; sonst beendet sich der Kernel mit einer Meldung, und der Entwicklungsserver bricht mit ab, auch unter `--debug`. Der Server protokolliert jede Anfrage im Terminal. Fängt die Grenze eines Features einen Bug des Kernels, schreibt er eine Reproduktionsdatei nach `/tmp/purrametric-bugs`, statt die Session zu beenden.

**Mit dem Debugger:**

```sh
npm run dev:native -- --debug
```

Das baut den Kernel ohne Optimierung (Cargo-Profil `debugging`) und lässt Vite den `pm-server` unter gdb starten. In der App zeigt der Tab `Debug` den Kernel: Er läuft zunächst. Um ihn anzuhalten, öffnet man über das Pfadfeld unter der 3D-Ansicht eine Datei (relativ zu `kernel/`, z. B. `crates/api/src/session.rs`, Enter), klickt auf eine Zeilennummer, um einen Breakpoint zu setzen, und löst in der App eine Aktion aus, die diese Zeile ausführt; die erste Zeile von `Session::handle` in dieser Datei läuft bei jeder Anfrage. Dann gibt es Fortsetzen (F5), Anhalten (F6), Überspringen (F10), Hineinspringen (F11), Herausspringen (Shift+F11), Call Stack und Variablen. Anhalten (F6) hält den Kernel dort an, wo er gerade wartet.

Breakpoints überleben ein Neuladen der Seite und einen Neustart des Entwicklungsservers: Die Debug-Bridge speichert sie in `app/apps/web/.debug/breakpoints.json` (von git ignoriert) und setzt sie beim Start, bevor der Kernel läuft. Während der Kernel nach einem Schritt läuft, bleibt der letzte Halt in der linken Spalte stehen (abgeblendet), bis der nächste fertig geladen ist; aufgeklappte Variablen bleiben über die Halte hinweg aufgeklappt, solange ihre Namen zu ihnen führen.

Der Debug-Tab hat einen Inspector, auch ohne laufenden Debugger: Für die gewählte Face, Edge oder Vertex des Modells zeigt er, was der Kernel darüber weiß (IDs, Name, Geometrie mit ihren Daten, Loops und Lanes, Toleranzen), und die 3D-Ansicht zeigt das Objekt mit seiner Tessellierung (die Dreiecke einer Face, die Punkte einer Edge).

Gängige Typen des Kernels zeigt gdb schon vor dem Aufklappen lesbar, mit Pretty Printern, die der Debug-Server in sein Binary einbettet (`kernel/crates/server/gdb/printers.py`): ein Name als sein Text (vom Kernel formatiert, wie im Log), eine Arena als Zahl ihrer Objekte und die Objekte nach ID (`VertexId(3) = …`), eine `PersistentMap` als ihre Einträge, eine ID als `FaceId(3)` und `Vec2`/`Vec3` als Koordinaten.

Variablen der Typen, die der Kernel zeichnen kann (Vektor, Curve, PCurve, Surface, World, State, die Handles von Body, Face, Edge und Vertex und die IDs aller Objekte der Topologie), haben in der Liste der Variablen ein Auge: Ein Klick zeichnet sie in der 3D-Ansicht, jede in ihrer Farbe, auch eine World mitten in einer Operation. Ein `Vec3` ist im Kernel Punkt und Vektor zugleich und wird deshalb als Pfeil vom Ursprung gezeichnet, die Spitze als Punkt markiert. Eine `PCurve` ohne ihre Fläche liegt in ihrer Parameterebene (u entlang x, v entlang y, z = 0). Eine ID (z. B. `EdgeId(16)`, auch als Schlüssel einer Map) wird in der ersten World unter den Variablen des gewählten Frames gezeichnet, beschrieben mit ID und Name. Ruht der Mauszeiger auf etwas Gezeichnetem, zeigt eine Karte, welche Variable es ist und welches Objekt (ID und Name) die Form darstellt. Der Command Toolbar des Debug-Tabs blendet das Modell auf Wunsch aus, damit die gezeichneten Variablen allein zu sehen sind. Gezeichnete Variablen werden bei jedem Halt und bei jedem gewählten Frame neu gezeichnet. Dafür ruft gdb im angehaltenen Kernel Funktionen des Debug-Servers auf (`pm_server::debug`).

Der Quelltext ist als Rust eingefärbt. Ruht der Mauszeiger im Quelltext des gewählten Frames auf einer Variablen oder einem Feld (z. B. `self.curve`), zeigt eine Karte ihren Typ, ihren Wert mit ihren Membern und, für eine Variable, wo sie deklariert ist; ein Klick auf die Deklaration springt zu ihrer Zeile. Variablen aus Bytes (`Vec<u8>`, `&[u8]`, `[u8; N]`) haben in der Liste ein `T`: Ein Klick zeigt ihren Inhalt als Text (UTF-8, ungültige Bytes als `\xNN`, höchstens die ersten 4096 Bytes), bei jedem Halt neu gelesen. Beides liefern zwei gdb-Kommandos, die die Debug-Bridge in gdb lädt (`app/apps/web/server/gdb-commands.py`). Die linke Spalte und der Quelltext lassen sich an ihren Rändern in der Größe ziehen (oder mit den Pfeiltasten, wenn der Rand fokussiert ist); die Größen bleiben über ein Neuladen erhalten.

**Produktions-Build:**

```sh
npm run build
```

Das Ergebnis liegt in `apps/web/dist`.

## Prüfen

Kernel, im Verzeichnis `kernel/`:

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo nextest run --workspace
cargo test --workspace --doc
cargo dylint --all -- --all-targets
cargo dylint --all -- -p pm-wasm --target wasm32-unknown-unknown
```

`cargo dylint --all -- --all-targets` lässt die eigenen Lints aus `kernel/lints/` laufen, auch über Binaries, Benches und Beispiele (Builds von Tests bleiben ausgenommen). `float_comparison` meldet Vergleiche von Gleitkommazahlen außerhalb von `pm-numerics`; es warnt, bis ein Crate keine Meldung mehr hat und es dort verbietet. `python3 tools/float_comparisons.py` zählt die Meldungen pro Crate (`--places` listet sie auf). Die UI-Tests eines Lints laufen in seinem Verzeichnis mit `cargo test` (z. B. in `kernel/lints/float_comparison/`).

`cargo nextest run --workspace` lässt alle Tests des Kernels laufen, jeden in einem eigenen Prozess und so viele nebeneinander, wie die Maschine Prozessoren hat. Die Beispiele der Doc-Kommentare kennt nextest nicht; sie laufen mit `cargo test --workspace --doc`. `cargo test --workspace` prüft beides zusammen und bleibt gültig, lässt aber eine Test-Binary nach der anderen laufen, und jede wartet auf ihren längsten Test: Auf 16 Prozessoren brauchen die Tests so etwa 4,5 Minuten statt 2.

Der Testlauf lässt auch alle Part-Tests laufen, verteilt auf alle Prozessoren; keiner darf scheitern. Geänderte Tests bestehen und werden aufgelistet. Einzeln und mit Freigabe:

```sh
cargo run -p pm-testing                     # alle Part-Tests: Urteil, Laufzeit, Fehlschläge und Änderungen
cargo run -p pm-testing -- extrude/blind    # nur die Tests in extrude/blind/ (oder der Test dieses Namens)
cargo run -p pm-testing -- approve          # schreibt die Snapshots der geänderten Tests (nie die gescheiterten)
cargo run -p pm-testing -- approve <name>…  # auch die genannten, die nur an Zählern über der Toleranz scheitern
cargo run -p pm-testing -- --jobs 1         # ein Test nach dem anderen statt einer je Prozessor
```

`run`, `approve` und `step` lassen so viele Tests nebeneinander laufen, wie die Maschine Prozessoren hat (`--jobs <n>` wählt eine andere Zahl). Die Urteile hängen davon nicht ab, die Zeiten schon: Tests, die nebeneinander laufen, teilen sich die Maschine. Die Summe der Zeiten in der letzten Zeile ist deshalb nur zwischen Läufen mit `--jobs 1` vergleichbar, und `--perf` lässt immer einen Test nach dem anderen laufen.

Neben den Teilen laufen die Tests des Schnitts zweier Faces (SSI-Tests) unter `kernel/parts/ssi/`: Jede `<name>.ssi.toml` beschreibt zwei Sheets aus je einer Face (Fläche, Polygon in (u, v), Facing) und optional Punkte `through`; der Runner schneidet die Faces einzeln und hält Ergebnis und Zähler in `<name>.snap.json` fest. Neben seinen Erwartungen prüft jeder SSI-Test, was für jedes Paar gilt: die Symmetrie (b mit a ergibt dasselbe wie a mit b), die Spiegelung (die Spiegelbilder beider Faces an der Ebene x = 0 ergeben das Spiegelbild des Ergebnisses) und die Teilbarkeit (die Hälften der Region ergeben zusammen das Ganze). Das Format steht im Modulkommentar von `crates/testing/src/intersection.rs`. `run`, `approve` und die Filter gelten für beide Arten.

Ein Filter ist der ganze Name eines Tests oder ein Verzeichnis von Tests (`extrude` oder `extrude/` für alle darunter), nie nur der Anfang eines Namens: `extrude/blind/b` trifft `extrude/blind/box` nicht. Trifft ein Filter keinen Test, den der Befehl nimmt, endet der Befehl mit Status 2 und nennt den Filter, statt einen leeren Lauf zu melden.

Ein Test kann ein Budget haben: `[budget]` mit Obergrenzen für Zähler (`surface_evaluations = 20000`, Name des Zählers in snake_case, Summe über den Test) und Zeiten (`[budget.time_ms]` mit `"Fillet 1" = 30` je Feature eines Part-Tests, `time_ms = 12.0` für den Schnitt eines SSI-Tests). Ein Zähler über seiner Grenze lässt den Test überall scheitern. Eine Zeit wird nur auf Wunsch geprüft, mit `--perf` im Release-Build (`cargo run --release -p pm-testing -- run --perf`, auf einer Maschine, auf der sonst nichts läuft), als Median von 5 Läufen ohne Trace, und scheitert erst 15 % über dem Budget; Zeiten unter 10 ms werden nicht geprüft. Ohne `--perf` wird jede Zeit einmal gemessen und gegen ihr Budget gemeldet (`over budget`), ohne dass der Test scheitert: Das Urteil vor einem Commit hängt nicht von der Last der Maschine ab. `run` nennt je Test Zeit und Budget. Ein Budget wird nie freigegeben, sondern in der Datei des Tests geändert.

Die letzte Zeile von `run` nennt die Summe der Feature-Zeiten aller Part-Tests des Laufs (ohne Trace, einmal gemessen), das Maß eines ganzen Laufs.

Die Zeit und die Zähler jedes einzelnen Schnitts misst `calls`: Es baut das Teil jedes Part-Tests einmal mit dem Trace auf der Stufe `Calls`, auf der jeder Aufruf eines Schnitts zweier Flächen und einer Kurve mit einer Fläche ein Span mit den Arten beider Objekte und dem Weg der Suche ist, und misst ihn auf der monotonen Uhr des Trace (die Last anderer Prozesse geht ein; Zeiten mit der Last berichten). Je Art nennt es Anzahl, Summe, Median, p95 und Maximum, die Aufrufe über dem Ziel eines Aufrufs (20 ms für zwei Flächen, 5 ms für Kurve × Fläche) nach Arten und Weg gruppiert und die langsamsten Aufrufe mit Test, Feature und Zählern. Es urteilt nicht; alle Part-Tests dauern etwa 20 s. SSI-Tests nimmt `calls` nicht; ein Filter, der nur solche trifft, trifft für `calls` keinen Test.

```sh
cargo run --release -p pm-testing -- calls                 # alle Part-Tests, die 10 langsamsten Aufrufe je Art
cargo run --release -p pm-testing -- calls --worst 30 bugs # die Tests unter bugs/, die 30 langsamsten
cargo run --release -p pm-testing -- calls --json > a.json # jeder Aufruf als JSON, um zwei Läufe zu vergleichen
```

Wohin die Zeit eines Features geht, zeigt `phases`: Es baut das Teil jedes Part-Tests einmal mit dem Trace auf der Stufe `Spans`, auf der jede Phase des Kernels ein Span ist (der Boolean mit der Tabelle des Arrangements, den Events eines Paars, dem Schnitt zweier Faces, dem Prägen, Klassifizieren und Zusammensetzen; Phase B des Blends mit dem Blend einer Edge, einem Stück, dem Wechsel der Stützen und dem Weg darüber hinaus; Kreuzungen, Schnitt und Deckung zweier Faces, Fits, PCurves, das Mergen der Faces und die Prüfung am Ende eines Features). Über alle Features und je Art des Features (der Name ohne Nummer, z. B. `Fillet`) schreibt es die Phasen als Baum der Pfade ihrer Spans: je Pfad, wie oft er betreten wurde, die inklusive Zeit, die exklusive Zeit (die inklusive ohne die Spans direkt darin) und deren Anteil an der Zeit der Features. Die exklusiven Zeiten summieren sich zur Zeit der Features; wo Slots einer parallelen Phase nebeneinander liefen, ist die exklusive Zeit des Spans um sie negativ, um die Zeit, die das gespart hat. Die Zeiten sind die der Stufe `Spans`, mit der Last der Maschine. Es urteilt nicht; alle Part-Tests dauern etwa 40 s. SSI-Tests nimmt `phases` nicht.

```sh
cargo run --release -p pm-testing -- phases                 # alle Part-Tests, die Tabellen über alle Features und je Art
cargo run --release -p pm-testing -- phases fillet          # nur die Tests unter fillet/
cargo run --release -p pm-testing -- phases --json > p.json # jeder Pfad je Art als JSON
```

Der Vergleichslauf der Spezialfälle läuft ebenfalls nicht im Gate, sondern als eigener Befehl nach Änderungen an der Schnittberechnung oder am Einnähen der Blends. Ein Spezialfall ist eine Optimierung und muss dasselbe liefern wie der allgemeine Fall. Mit dem Cargo-Feature `verify-special-cases` rechnet der Kernel dort, wo er eine solche Abkürzung nimmt, zusätzlich den allgemeinen Weg und meldet einen Bug (`Internal.Inconsistent`), wenn beide sich widersprechen oder der allgemeine Weg scheitert. Bisher prüft das den Ausschluss eng verbundener Stücke einer Blend-Kette (`joined_closely`), in beiden Teilen: Ihr Schnitt wird trotzdem gerechnet und darf keinen Zweig in beiden Stücken haben, und jede Kreuzung eines Face-Schnitts des einen Stücks mit dem anderen muss zu einem Ende dieses Schnitts gehören. Das Modell bleibt das des Spezialfalls, und die Prüfung zählt nicht in die Zähler des Features; ein Zähler kann niedriger ausfallen, wo die Prüfung einen Cache gefüllt hat. Erwartet wird: kein Test scheitert, kein Hash ändert sich. Der Lauf braucht etwa 46 s statt 28,5 s für die Features der Part-Tests; 16 s davon entfallen auf `fillet/round-over-a-hole-near-its-axis-keeping-its-rim`, die bekannte Grenze des allgemeinen Wegs (beschrieben am Ausschluss in `stitch.rs`). Die Tests von `pm-operations` machen dieselbe Prüfung bei jedem Lauf.

```sh
cargo run --release -p pm-testing --features verify-special-cases   # alle Part-Tests mit der Prüfung der Spezialfälle
```

Der Robustheitslauf des Schnitts zweier Faces (`robust`, Gruppe R des SSI-Plans) läuft nicht im Gate, sondern als eigener Befehl, z. B. nächtlich: Er zieht aus einem Seed zufällige Paare aus sieben Familien (Ebene, Zylinder, Kegel, Kugel, Torus, bikubische NURBS mit zufälligen Kontrollpunkten, Blend-Band) in zufälliger starrer Lage, schreibt jedes im Format der SSI-Tests und prüft, was für jedes Paar gilt: kein Bug, kein Fehler, wo eine unentschiedene Region hingehört (R1, mit dem Anteil der Paare mit Region je Grund und je Familie), Symmetrie, Spiegelung und Teilbarkeit wie in jedem SSI-Test (S13, die Spiegelung, S14), das Vorzeichen des Abstands auf einem Gitter von 512 × 512 gegen das Ergebnis in beiden Richtungen (R2), 8 starre Bewegungen (R3), Störungen der Punkte um ±1 ulp und ±τ/2 (R4, nur berichtet), die Ecke des Modellraums (R5) und die Zeit je Paar gegen das Dreifache des Ziels seiner Klasse (R6). Paar `k` hängt nur vom Seed und von `k` ab: `--pair k` rechnet es allein, `--pair k --toml` schreibt seine Datei, die als SSI-Test unter `kernel/parts/ssi/` unverändert läuft. Der Lauf endet mit Status 1, wenn ein Paar einen Befund hat; die Zeiten hängen von der Last ab. 10.000 Paare brauchen auf 6 Threads etwa eine halbe Stunde.

```sh
cargo run --release -p pm-testing -- robust                          # 10.000 Paare, Seed 1, ein Thread je Prozessor
cargo run --release -p pm-testing -- robust --seed 7 --pairs 500 --threads 6
cargo run --release -p pm-testing -- robust --json > r.json          # jedes Paar als JSON
cargo run --release -p pm-testing -- robust --report r.json          # der Text eines gespeicherten Laufs
cargo run --release -p pm-testing -- robust --pair 257 --toml > ssi/p257.ssi.toml   # ein Befund als SSI-Test
cargo run --release -p pm-testing -- robust --pair 3883 --toml --motion 0 > ssi/p3883m0.ssi.toml   # ein Befund von R3
```

Der Rundlauf durch STEP (`step`) läuft ebenfalls nicht im Gate, sondern vor einem Push oder nach einer Änderung am Schreiber, am Leser oder am Import: Er baut jeden Part-Test, der baut, schreibt seine Volumenkörper als STEP-Datei, liest sie mit dem Leser des Kernels zurück und vergleicht Körper für Körper Anzahlen (Shells, Faces, Edges, Vertices und einen Vertex mehr je Ring-Edge), Volumen, Fläche und Schwerpunkt mit den Toleranzen, die die Unsicherheit der Datei und die Messung lassen, und Face für Face Loops, Lanes und Fläche. Er endet mit Status 1, solange ein Körper nicht zurückkommt, und nennt jeden mit seinen Abweichungen und den Arten seiner Flächen; über alle Part-Tests dauert er im Release-Build etwa 12 Minuten. Im Gate läuft er an fünf Part-Tests (`crates/testing/tests/step.rs`), über alle als ignorierter Test.

```sh
cargo run --release -p pm-testing -- step                         # alle Part-Tests
cargo run --release -p pm-testing -- step --out <verzeichnis> loft  # die Tests unter loft/, die Dateien behalten
cargo test --release -p pm-testing --test step -- --ignored        # derselbe Lauf als Test
```

Die Tests vergleichen nichts Ziffer für Ziffer. Anzahlen, Namen und der Ausgang eines Tests sind exakt; alles Gemessene hat eine Toleranz, gegen die Erwartungen wie gegen den Snapshot:

| Größe | Toleranz |
|---|---|
| Volumen | 1 % |
| Fläche | 1 % |
| Schwerpunkt, Ecken der Box | 1 % der Diagonale der Box |
| Zähler eines Features | ±60 % des Snapshots, mindestens 20 Zählungen |
| zwei Läufe desselben Teils (Trace aus, an, voll) | jeder Vertex innerhalb des Abstands zweier gleicher Formen (zweimal die größte lokale Toleranz) |
| Ergebnis eines SSI-Tests | jeder Punkt und jede Stützstelle innerhalb desselben Abstands |

Was innerhalb der Toleranz liegt, ist unverändert und braucht keine Freigabe. Ein Zähler außerhalb seiner Toleranz, nach oben wie nach unten, lässt den Test scheitern. Ist die andere Arbeit gewollt (z. B. ein billiger Schritt öfter statt eines teuren), gibt `approve` mit den Namen der Tests sie frei; jeder andere Fehlschlag bleibt einer.

Ein neuer Part-Test entsteht im Tab `Debug` mit „Als Test speichern“ oder mit `cargo run -p pm-testing -- new <feature>/<name> --description "…" < teil.part.json`. Beides schreibt das Teil und eine `<name>.test.toml` mit den aus dem Ergebnis vorgeschlagenen Erwartungen (`[fails]` mit `feature` und `error` für ein Teil, das scheitern muss; `[[bodies]]` mit `name`, Anzahlen, `volume`, `area`, `centroid`). Die Werte von Hand prüfen, am besten gegen ausgerechnete, dann freigeben. Ein Teil aus einem von Hand geschriebenen FeatureScript-Programm (in der Form der Library) liefert `cargo run -p pm-testing -- translate < programm.fs > teil.part.json`. Der Dev-Server lädt geänderte Dateien unter `apps/web/server` nicht neu; nach einer Änderung dort ihn neu starten.

Aus einem Bug-Report wird ein Regressionstest, sobald der Bug behoben ist: `cargo run -p pm-testing -- new bugs/<name> --description "…" < ../bug-reports/<Zeitpunkt>/attempted.part.json` (oder `part.part.json`, wenn nichts versucht wurde), die vorgeschlagenen Erwartungen prüfen, freigeben. Ein Teil, das noch mit einem Bug abbricht, lehnt `new` ab: Ein Bug ist nie das erwartete Ergebnis.

Die Library baut die Teile des Datensatzes CADFS und vergleicht sie mit den STEP, die Onshape aus denselben Programmen gebaut hat. Einmal herunterladen (die drei Dateien aus `kernel/library/manifest.toml`, 8,2 GB; braucht `hf`), dann im Verzeichnis `kernel/`:

```sh
cargo run --release -p pm-testing -- library fetch --data <daten>           # herunterladen und Prüfsummen prüfen
cargo run --release -p pm-testing -- library verify --data <daten>          # nur die Prüfsummen
cargo run --release -p pm-testing -- library run --data <daten>             # 5000 Teile gleichmäßig verteilt, etwa 20 s
cargo run --release -p pm-testing -- library run --data <daten> --limit 500 # weniger Teile
cargo run --release -p pm-testing -- library run --data <daten> --unlimited # alle 382.609 Teile, weit über eine Stunde
cargo run --release -p pm-testing -- library run --data <daten> <id>…       # einzelne Teile
cargo run --release -p pm-testing -- library audit --data <daten> --out <verzeichnis> --ids <datei>  # die Form gegen die Referenz prüfen, schreibt audit.json
```

Der Lauf schreibt die Ergebnisse pro Chunk nach `kernel/library/results/` und den Bericht nach `kernel/library/report.md`; beides wird mit dem Code committet. Die Schriften der Texte (`skText`) liest er aus dem Verzeichnis `fonts` neben `<daten>` oder aus `--fonts <verzeichnis>`; welche Schriften das sind und woher sie kommen, steht in [doc/sketch-text.md](doc/sketch-text.md).

Die aufbereiteten Programme können sich von den ursprünglichen Modellen unterscheiden: Beispielsweise fehlt bei gespiegelten Kreisen die ursprüngliche Laufrichtung, obwohl deren Queries den alten Sense behalten. Für den Vergleich mit den ursprünglichen Modellen gibt es deshalb ein getrenntes Manifest. Es ergänzt die Sketch-Metadaten, stellt Kreisrichtungen für Queries wieder her und verwendet die ursprünglichen STEP-Referenzen. Fehlende oder mehrdeutige Richtungen werden bei ihrer Verwendung als `Unsupported` abgelehnt. Die Geometrie primitiver Sketch-Elemente dient zur Zuordnung; generierte Namen und Suffixe bestimmen keine Richtung.

```sh
cargo run --release -p pm-testing -- library fetch --data <daten> --manifest library/original/manifest.toml
cargo run --release -p pm-testing -- library verify --data <daten> --manifest library/original/manifest.toml
cargo run --release -p pm-testing -- library run --data <daten> --manifest library/original/manifest.toml --limit 10000
```

Dieser Lauf schreibt neben sein Manifest nach `kernel/library/original/`, unabhängig vom bisherigen Vergleich aufbereiteter Programme. Beide verwenden dieselbe feste Dataset-Revision und dieselbe ID-Auswahl. Der ursprüngliche Vergleich benötigt vier Dateien (etwa 13,4 GB, teilweise gemeinsam mit dem aufbereiteten Vergleich). Seine Kennzahlen sind wegen der anderen Eingangsdaten und Referenzen nicht direkt mit denen des aufbereiteten Vergleichs vergleichbar. `--out <verzeichnis>` überschreibt für beide das Ausgabeziel. Ein einzelnes Programm mit ursprünglichen Sketch-Daten lässt sich mit `cargo run --release -p pm-testing -- translate --sketches sketch-info.json < programm.fs > teil.purr` exportieren.

Für externe Kernelvergleiche misst `target/release/reference_metrics <teil.step>` eine Referenzdatei unabhängig und gibt Anzahl der Bodies und Faces sowie Volumen in mm³ und Oberfläche in mm² als JSON aus.

`cargo test -p pm-protocol` schreibt dabei die TypeScript-Typen des Protokolls nach `app/packages/protocol/src/generated`; `npm run generate` in `app/` erzeugt sie samt Index neu.

UI, im Verzeichnis `app/`:

```sh
npm run check   # TypeScript, oxlint, Prettier, Vitest
npm run e2e     # End-to-End-Tests in Chromium, gegen beide Kernel
```

Die End-to-End-Tests gegen den Kernel als WebAssembly laufen auf einem Viertel der Prozessoren nebeneinander, jede Seite mit ihrem eigenen Kernel. Die gegen den nativen Kernel laufen nacheinander: Der Debug-Server bearbeitet eine Anfrage nach der anderen.

Für die End-to-End-Tests braucht Playwright einmal seinen Browser: `npx playwright install chromium`.

## Doku

Die Doku des Kernels entsteht aus dem Code: `npm run docs` in `app/` baut sie nach `kernel/target/walkthroughs`, der Befehl `Docs` im Tab `Debug` öffnet sie (siehe oben). Wie sie geschrieben wird, steht in [doc/doku-schreiben.md](doc/doku-schreiben.md). Wie die Icons der UI gezeichnet werden und wie ein neues entsteht, steht in [doc/ui/icons.md](doc/ui/icons.md).

## Mitarbeit

Die Regeln für Code, Architektur, Sprache und Doku stehen in [AGENTS.md](AGENTS.md) (`CLAUDE.md` verweist darauf). Kurz: Alles im Code ist Englisch, die Doku ist Deutsch; jede öffentliche Funktion nennt ihre Verträge; jede Zahl ist eine benannte und erklärte Konstante; der Kernel rechnet deterministisch; Text für den Anwender kommt immer aus der i18n.
