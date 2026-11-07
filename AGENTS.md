# Projekt

**purrametric** – Architektur für einen CAD-Kernel auf dem Niveau kommerzieller Kernel.

# Aktuelle Phase

Wir implementieren. Die Architektur-Doku (`doc/planned-architecture/`) ist die Spezifikation: Der Code folgt ihr, wo immer möglich, in Namen, Schichten, Verträgen und Algorithmen. Füllt der Code eine Lücke der Doku (z. B. einen fehlenden Konstruktor) oder weicht er begründet ab, steht die Begründung als Doc-Kommentar am Code; die Doku wird dafür nicht nachgezogen. Sie wird später aus dem Code erzeugt.

Der Kernel ist in Rust geschrieben (`kernel/`), die UI in TypeScript mit React (`app/`). Pseudocode in der Doku folgt weiter [pseudocode.md](doc/planned-architecture/pseudocode.md).

**Alles im Code ist Englisch:** Bezeichner, Klassen, Attribute, Varianten von Enums, Rollen (z. B. `Start`/`End`, nie `Anfang`/`Ende`), Kommentare, Doc-Kommentare, Meldungen von Lints und Tests, Commit-Messages. Die Architektur-Doku (die Markdowns außerhalb des Codes in docs/) bleibt Deutsch, die Inline-Doku ist Englisch. Der Code verweist nicht auf die Architektur-Doku (keine Dateinamen, keine deutschen Abschnittstitel): Jeder Kommentar ist für sich verständlich, weil die Architektur-Doku momentan zur die Inline-Doku ersetzt wird, die aus dem Code entsteht. Deutsch im Code gibt es nur in den Wörterbüchern der i18n. Text, den der Anwender sieht, kommt immer aus der i18n, ohne Ausnahme. Auch in der Doku sind Bezeichner und die Kurzschreibweise von Namen in Tabellen englisch, z. B. (E1, Side, L1).

# Code

**Sauber oder gar nicht.** Kein Hack, kein Quickfix, kein Workaround, kein auskommentierter Code, kein `TODO` als Ersatz für eine Entscheidung. Was noch nicht implementiert ist, fehlt sichtbar (die Methode gibt es nicht, oder die Schnittstelle meldet `Unsupported`), statt halb zu existieren.

**DRY:** Bevor eine Funktion geschrieben wird, wird die gesucht, die es schon tut. Reicht sie nicht, wird sie an ihrem Ort erweitert. Zwei Implementierungen desselben Algorithmus sind ein Fehler der Architektur. Eine Umwandlung findet an genau einer Stelle statt. Um schnell zu prüfen, welche Funktionen schon existieren und wie sie funktionieren, kannst du die Inline-Doku verwenden, sie sollte üblicherweise bereits gebaut sein. Siehe [doc/doku-schreiben.md](doc/doku-schreiben.md).

**Ort einer Funktion:** Eine Operation auf einem Typ ist eine Methode dieses Typs (bzw. seiner Extension) in dessen Crate, auch wenn die Doku sie nicht aufzählt: Die Methodenlisten der Doku sind ein Minimum, keine abschließende Aufzählung. Ein freier oder privater Helper ist nur richtig, wenn er ein Konzept seines eigenen Moduls betrifft. Rechnet er nur mit Typen tieferer Crates (z. B. `Vec3` → `f64` für den Winkel zwischen zwei Richtungen), gehört er öffentlich in das tiefste Crate, das diese Typen kennt; vorher wird dort und im ganzen Kernel nach einer bestehenden Fassung gesucht.

**Verträge im Code:** Jede öffentliche Funktion hat einen Doc-Kommentar mit dem, was sie tut, ihren Vorbedingungen (`# Preconditions`, verletzt = Bug), ihren Fehlern (`# Errors`) und, wo die Doku sie nennt, ihren Kosten (`# Cost`). Jeder Typ nennt seine Invarianten und wer sie herstellt. Jedes Modul beginnt mit einem Kommentar, wozu es da ist. Siehe auch [doc/doku-schreiben.md](doc/doku-schreiben.md).

**Tests:** Jede öffentliche Funktion hat Unit Tests für den Normalfall und die Sonderfälle, die ihre Beschreibung nennt. Ein Spezialfall wird gegen den allgemeinen Fall getestet.

## Kernel (Rust)

- **Ein Crate pro Schicht bzw. Modul der Doku**, `kernel/crates/<name>`, Paketname `pm-<name>`: `features`, `exchange`, `operations`, `analysis`, `face-algorithms`, `oriented-geometry`, `topology`, `sketch`, `geometric-algorithms`, `geometry`, `numerics`, `trace`, `errors`, `naming`, `cache`, `arena`; darüber `protocol` (die Nachrichten an die UI), `api` (Session und Abbildung auf das Protokoll), `wasm` und `server` (die Transporte). Ein Crate hängt nur von Crates unter ihm ab; `kernel/layers.toml` legt die Reihenfolge fest, ein Test prüft sie.
- **Scheitern und Bugs:** Scheitern ist ein `Result` mit einem Fehler-Enum der Doku. Eine verletzte Vorbedingung bricht mit `assert!` und einer Erklärung ab; `pm_errors::Bug::raise` verwendet, wer dem Bug Art, Modul und Objekte mitgeben kann (ab der Topologie). Die Grenze am Feature fängt beides. Kein `unwrap` außerhalb von Tests; `expect` nur mit der Invariante, die es garantiert.
- **Vergleiche von Gleitkommazahlen** nach [toleranzen.md](doc/planned-architecture/toleranzen.md#vergleiche-sind-dreiwertig): Außerhalb von `pm-numerics` gibt es auf `f64` und `f32` keine Vergleichsoperatoren (`<`, `>`, `<=`, `>=`, `==`, `!=`) und keine vergleichenden Methoden (`partial_cmp`, `total_cmp`, `min`, `max`, `clamp`, `signum`, `is_sign_negative`, `is_sign_positive`). Es gibt genau zwei Funktionen in `pm-numerics`: `compare_exact(a, b, reason)` für exakt vergleichbare Größen (Knoten derselben Kurve, Werte derselben Herkunft mit garantierter Ordnung), mit der Begründung als nichtleerem String-Literal am Aufruf; und `compare_with_tolerance(a, b, tol)` → `Less | Within | Greater` (dazu `classify(value, tol)` gegen null) für gemessene Größen (Abstände, Winkel, Parameter aus Projektionen und Schnitten, Vorzeichen von Skalarprodukten gemessener Richtungen) mit einer benannten, abgeleiteten Toleranz der richtigen Ordnung (linear, Winkel mal Hebel, Parameterauflösung, zweite Ordnung), nie mit einem Literal. `Within` wird ausdrücklich behandelt (`match` ohne Default-Arm): mit Wissen der Konstruktion oder als sauberes Scheitern, nie als Seite des Rauschens. Integer, `usize` und `Ordering` vergleichen mit Operatoren. `#[cfg(test)]`-Module sind ausgenommen (Prüfungen, keine Entscheidungen). Ein eigener Lint (`kernel/lints/`, `cargo dylint --all -- --all-targets`) prüft das im Gate; eine Ausnahme ist `#[cfg_attr(dylint_lib = "float_comparison", allow(float_comparison, reason = "…"))]` am Item (so kompiliert es auch ohne Dylint).
  Die Toleranz richtet sich nach der Art der Größe, und für jede Art gibt es die Hilfsfunktion in `pm-numerics` (alle dreiwertig, wo `Within` nicht dasselbe wie eine Seite ist):
  - **Längen, Punkte:** lineare Auflösung oder lokale `tol`; zwei Objekte die **Summe** ihrer Toleranzen. `coincides(p, q, tol)` für |p − q| ≤ tol; `compare_with_tolerance(d, r, tol)` für einen Abstand gegen einen Radius oder eine Reichweite.
  - **Richtungen** (Einheitsvektoren): Winkel mal Hebel ≤ tol, Untergrenze `ANGULAR_RESOLUTION`. `is_parallel_within(a, b, size, tol)` (|a × b|·size ≤ tol), `is_perpendicular_within` (|a · b|·size ≤ tol), `side_within(a, b, size, tol)` für das Vorzeichen von a · b mit `Within`, `is_same_direction_within` (parallel und a · b > 0); für `Vec3` und `Vec2`. Winkel gegen Krümmungen: `is_tangent_within(angle, Δκ, tol)`.
  - **Berührungen** (zweite Ordnung): `second_order_reach(Δκ, tol)` = √(2·tol/|Δκ|) als Breite der Zone, `touch_zone(gap, Δκ, tol)` für eine Lücke gegen sie.
  - **Parameter:** relative Auflösung `parameter_resolution_at`. `same_parameter(a, b)`, `compare_parameters(a, b)`, `Range::holds(t)` → `Before | Within | Beyond`; Stützstellen über einen Bereich mit `part_bounds` (Enden exakt), Splitter mit `is_sliver`.
  - **Flächen, Orientierung, Determinanten:** `classify(signed_area, tol · size)`; Pivots gegen `SINGULAR_PIVOT` in `linalg`.
  - **Exakt:** `compare_exact`, `smaller_exact`, `larger_exact`, `smallest_exact`, `largest_exact`, `clamp_exact`, `equal_exact` mit `reason`; Schlüssel für geordnete Maps `total_order_key`; gespeicherte Toleranzen ohne `reason` mit `larger_tolerance`, `floored_tolerance`, `largest_tolerance`. Dies ist die Ausnahme, üblicherweise in der Numerik. Du musst bei jedem f32 und f64 damit rechnen, dass eine Toleranz erforderlich ist. Prüfe das jeweils genau, bevor du exakte Funktionen verwendest.
- **Determinismus** nach [numerik.md](doc/planned-architecture/numerik.md#determinismus): keine Methoden von `f64` für `sqrt` und transzendente Funktionen (die kommen aus `pm-numerics`), kein `mul_add`, kein Durchlaufen einer `HashMap`. `clippy.toml` verbietet sie.
- **Abhängigkeiten von außen** nur, wo sie eine Aufgabe besser lösen als eigener Code und keine Regel verletzen (z. B. `serde` für das Protokoll). Die Kern-Crates bis `features` kommen ohne aus, außer einer portablen Mathematik-Bibliothek für die transzendenten Funktionen. Wir versuchen Abhängigkeiten von außen, außer den vorhandenen, soweit wie möglich zu verhindern.
- `cargo fmt`, `cargo clippy --workspace --all-targets -- -D warnings` und `cargo test --workspace` sind vor dem Abschluss einer Aufgabe grün. Im Zweifelsfall macht es durchaus Sinn, das vor jedem Commit laufen zu lassen, bei vielen Commits kostet es aber Zeit. Der branch main ist auf jeden Fall immer grün zu halten, heißt vor dem Merge in main oder einem Commit in main muss sichergestellt sein, dass die Tests grün sind.

## UI (TypeScript, React)

- **Pakete** in `app/packages/*`, oben nach unten: `ui` (React: Rahmen, Panels, Modi, Features, Sketcher), `store` (Zustand der App und die Abläufe zwischen UI und Kernel), `viewer` (Renderer, imperativ, ohne React), `kernel-client` (Warteschlange und Transporte), `protocol` (aus Rust erzeugte Typen und der Umschlag). Einstiege in `app/apps/*`. Ein Paket importiert nur Pakete unter sich; oxlint prüft das mit `no-restricted-imports` pro Paket. Das Bauteil hält der Kernel (`Part` in einer Session), die UI zeigt, was er meldet.
- **Strikt:** `strict` in TypeScript, kein `any`, keine Non-Null-Assertion ohne Invariante. `npm run check` (TypeScript, oxlint mit typisierten Regeln, Prettier, Vitest) ist vor jedem Commit grün.
- **Ein Feature ist ein Modul** (Definition, Seite des Feature Settings, Auswahl, Vorschau); der Rahmen kennt kein einzelnes Feature, nur die Registry. Ebenso Commands und Modi.
- **Die UI rechnet keine Geometrie.** Was das Modell entscheidet, kommt vom Kernel; die UI rechnet nur im Bildschirm (Fangen in Pixeln, Hover).
- Jeder Text, den der Anwender sieht, kommt aus der i18n: Labels, Tooltips, Meldungen, Fehlertexte, Einheiten. Der Kernel liefert nie Text für den Anwender, nur Codes mit Daten.
- **Debug-Werkzeuge** stehen in einem eigenen Tab `Debug` des Command Toolbars neben `Features` und `Sketch`. Sie sind für Entwickler, nicht für den Anwender. Ihr Rahmen (Titel, Buttons, Tooltips) kommt aus der i18n. Was der Kernel oder der Debugger liefert, zeigen sie roh: Quellcode, Typ- und Feldnamen, Werte von Variablen, Beschreibungen gezeichneter Werte (z. B. `torus R=20 r=2`) und Objekte als Art und Index ihrer ID statt als Name.

# Arbeitsweise

Eine Aufgabe vollständig bearbeiten, auch wenn sie mehrere Dokumente berührt, und erst am Ende berichten. Vorher nur fragen, wenn eine Entscheidung die Architektur prägt und mehrere gleichwertige Lösungen hat. Nichts umsetzen, was nicht zur Aufgabe gehört; was dabei auffällt, am Ende melden. Entscheidungen mit Begründung und verworfenen Alternativen festhalten. Wo etwas unklar ist, eine begründete Entscheidung treffen statt eine offene Frage zu notieren.

**Vorschläge sind sauber.** Ein Vorschlag, eine Empfehlung oder eine Aufwandsschätzung beschreibt die saubere Lösung nach den Regeln dieser Datei, nie eine kleinere, die sie verletzt. Aufwand, Größe des Diffs und gesperrte Bereiche (z. B. „dort arbeitet jemand“) bestimmen, wann etwas gebaut wird, nicht wie. Ein neues Konzept des Fachgebiets (Ebene, Achse, Punkt, …) ist ein eigener Typ bzw. ein eigenes Feature, nie ein Feld oder eine Variante eines anderen Konzepts. Im Zweifelsfall ist abzuwägen ob DRY oder diese Vorgabe relevanter für die Sauberkeit und Performance des Codes ist. Was unter „Offene Fragen“ in der Architektur-Doku steht, ist keine Entscheidung und keine Begründung.

Kommunikation auf Deutsch. Englische Fachausdrücke werden nicht eingedeutscht, sondern englisch verwendet, auch in der Architektur-Doku (siehe Fachbegriffe).

Keine Memories anlegen, außer ich bitte ausdrücklich darum. Regeln für das Projekt gehören in diese Datei.

`pgrep -f` immer mit einer eckigen Klammer im Muster aufrufen, z. B. `pgrep -f "[h]f download"` statt `pgrep -f "hf download"`. Ohne Klammer findet das Muster auch die eigene Befehlszeile (etwa die einer Warteschleife), und das Warten endet nie.

# Architektur

**Kohäsion und Kopplung:** Jedes Modul hat genau eine Aufgabe und enthält keinen Typ, der ein Konzept einer höheren Schicht benennt. Gekoppelt wird über Daten, IDs, unveränderliche Werte und Interfaces, die die untere Schicht definiert.

**Verträge:** Jede Methode nennt ihre Vorbedingungen (verletzt = Bug), Nachbedingungen und die Arten ihres Scheiterns (`Result`). Jede Klasse nennt ihre Invarianten und wer sie herstellt.

**Kosten:** Jede Entscheidung über Datenlayout oder Algorithmus nennt ihre Kosten (Komplexität, Speicher pro Objekt, Allokationen) für eine [realistische World](doc/planned-architecture/arena.md#realistische-world). Innere Schleifen kommen ohne Allokation und ohne dynamischen Aufruf aus.

**Spezialfälle:** Ein Spezialfall ist eine Optimierung: Er liefert innerhalb der Toleranz dasselbe wie der allgemeine Fall und wird dagegen getestet.

**DRY** Dies ist ein großes Projekt. Um keine Dinge mehrfach zu machen, ist immer zu überprüfen, ob die Funktionalität schon vorhanden ist.

# Fachbegriffe

Diese Begriffe werden englisch verwendet, nie übersetzt (also z. B. nicht „Griff“, „Sicht“, „Fassade“, „Erweiterung“):

- Softwarearchitektur: Handle, View, Facade, Extension, Extension Method, Trait, Interface, Callback, Closure, Builder, Getter, Setter, Prelude, Pattern, Cache
- Speicher und Besitz: Arena, Borrow, Borrow Checker, Lifetime, Move, Clone, Reference, Pointer, Heap, Stack, Garbage Collector
- Compiler: Generics, Monomorphization, Inlining, Dead Code Elimination, vtable, Lint, Debug-Build, Release-Build
- Sonstiges: Iterator, Thread, Solver, Hash, Envelope
- Topologie und Geometrie: die Klassennamen (World, Body, Shell, Face, Loop, Lane, Edge, Vertex, Surface, Curve, PCurve, Point)

Etablierte deutsche Fachbegriffe bleiben deutsch, z. B. Toleranz, Invariante, Verrundung, Tessellierung, Schnittkurve.

# Konstanten

Jede Zahl, die im Code vorkommt, ist als benannte Konstante definiert und erklärt: was sie bedeutet, warum sie diesen Wert hat und wovon sie abhängt (z. B. „ein Zehntel der linearen Auflösung“). Ausgenommen sind nur Zahlen, die sich aus der Mathematik ergeben, z. B. die 0 und die 1 als neutrale Elemente, die 2 in x² oder π. Toleranzen und Genauigkeiten stehen im Toleranzmodell, alle anderen Konstanten in dem Dokument, zu dem sie gehören, jeweils mit dem Modul, in dem sie definiert sind.

Die Architektur-Doku zieht das konsequent durch: Eine Zahl in der Beschreibung eines Algorithmus verweist auf ihre Konstante, statt einfach dazustehen.

# Versionen

Wir verwenden überall die neueste stabile Version, unabhängig davon, was auf dem System installiert ist: Rust (`rust-toolchain.toml`), Node (`.tool-versions`), npm (`packageManager`), jedes Crate und jedes npm-Paket. Versionen werden exakt festgelegt. Vor dem Hinzufügen oder Aktualisieren wird die neueste Version nachgesehen (`cargo search`, `npm view <paket> dist-tags`). Passt die neueste Version eines Pakets nicht zu den übrigen, wird das Werkzeug gewechselt, statt eine ältere Version zu nehmen.

# Doku

Wie der Code dokumentiert wird (Doc-Kommentare, Beispiele, Testfälle, Schritte eines Algorithmus, die gebaute Doku), steht in [doc/doku-schreiben.md](doc/doku-schreiben.md).

Die Architektur-Doku liegt in `doc/planned-architecture/`, ihr Einstiegspunkt ist dort die README.md. Die README.md im Wurzelverzeichnis beschreibt das Projekt, seinen Aufbau und wie man es startet, prüft und die Doku liest; sie wird nachgezogen, wenn sich daran etwas ändert. Die Markdowns werden mit einem Befehl zu übersichtlichem HTML gerendert (`tools/serve.py`) und sind untereinander verlinkt.

# Format

Markdown für Architektur-Doku: Zeilen werden nicht umgebrochen, nur am Ende eines Absatzes oder in Code. Code hat eine Zeilenlänge von höchstens 120 Zeichen.

Schichten werden immer von oben nach unten dargestellt: Die oberste Schicht (das große Ganze, z. B. Operationen) steht oben bzw. zuerst, die unterste Schicht (z. B. Numerik) unten bzw. zuletzt. Das gilt für Diagramme, Tabellen und die Reihenfolge von Abschnitten in Dokumenten.

# Markennamen

Vor einem Markennamen muss z.B. stehen. Alternative Formulierungen sind "zum Beispiel", "beispielsweise" oder "manche Kernel machen XYZ, andere ABC". Im Code sollten gar keine Markennamen vorkommen, nur in der Architektur-Doku, um Verfleiche zu ziehen.

# Wichtiger Hinweis

Alles was du startest MUSS mit einem Speicherlimit von 8 GB gestartet werden. Wenn der Kernel so viel RAM frisst, ist was kaputt. Wenn wir zu viel RAM verbrauchen, reißt das die ganze VM in den Abgrund. Das wollen wir nicht.
