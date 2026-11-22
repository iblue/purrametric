# Projekt

**purrametric** – Architektur für einen CAD-Kernel auf dem Niveau kommerzieller Kernel.

# Aktuelle Phase

Wir implementieren und verbessern. Wir prüfen Performance und Robustheit und verbessern diese, ggf. indem wir ganze Teile ersetzen oder zusammenführen (Refactoring). Neue Features folgen erst, wenn die bestehenden stabil sind.

# Sprache

**Code ist Englisch:** Bezeichner, Klassen, Attribute, Varianten von Enums, Rollen, Kommentare, Doc-Kommentare, Meldungen von Lints und Tests, Commit-Messages. Die Markdowns unter `doc/` bleiben Deutsch, die Inline-Doku ist Englisch. Der Code verweist nicht auf die Markdowns (keine Dateinamen, keine deutschen Abschnittstitel): Jeder Kommentar ist für sich verständlich. Deutsch im Code gibt es nur in den Wörterbüchern der i18n. Text, den der Anwender sieht, kommt immer aus der i18n, ohne Ausnahme. Auch in der Doku sind Bezeichner und die Kurzschreibweise von Namen in Tabellen englisch, z. B. (E1, Side, L1).

# Code

**Sauber oder gar nicht.** Kein Hack, kein Quickfix, kein Workaround. Wir sind in einer Phase in der es darauf ankommt, dass jeder Code exakt tut, was er soll und mit allen Fällen robust umgeht. Triff Entscheidungen, die lange tragen, um das Ziel gleichauf mit einem kommerziellen Kernel zu sein, zu erreichen.

**Sei mutig.** Wenn klar ist, dass die Architektur oder die Idee schwach ist, sich herauskristallisiert, dass etwas nicht trägt oder eine Sammlung von Sonderlösungen wird, refactore. Reiß es ggf. raus und bau es komplett neu. Das benötigt im Einzelfall Fingerspitzengefühl und eine gute Abwägung. Wenn du dir nicht sicher bist, was richtig wäre, berichte deine Bedenken und stoppe.

**Keine weitere Sonderregel.** Prüfe vor jedem Fix, was er dem Code hinzufügen würde. Wäre es eine weitere Fallunterscheidung in einer bestehenden Entscheidung, eine weitere Regel in einer Kette von Regeln, deren Vorrang aus der Reihenfolge im Code kommt, oder ein Schwellwert oder eine Konstante, die mit einem einzelnen Teil, Test oder Bug Report begründet ist, dann fehlt das Prinzip. Bau den Fix nicht. Halte an und berichte: welche Entscheidung betroffen ist, welche Regeln es dort schon gibt, welche eine Regel sie ersetzen würde und was der Umbau kostet. Dieses Anhalten ist die erwartete Arbeit, kein Abbruch; es geht jeder Anweisung vor, weiterzumachen, auch einem Wakeup. Ein grüner Test ist kein Ziel: Ein Fix ist fertig, wenn er aus einer Regel folgt, die auch die Fälle erklärt, die es schon gab.

**DRY:** Bevor eine Funktion geschrieben wird, wird die gesucht, die es schon tut. Reicht sie nicht, wird sie an ihrem Ort erweitert. Zwei Implementierungen desselben Algorithmus sind ein Fehler der Architektur. Eine Umwandlung findet an genau einer Stelle statt. Um schnell zu prüfen, welche Funktionen schon existieren und wie sie funktionieren, kannst du die Inline-Doku verwenden, sie sollte üblicherweise bereits gebaut sein. Siehe [doc/doku-schreiben.md](doc/doku-schreiben.md).

**Ort einer Funktion:** Eine Operation auf einem Typ ist eine Methode dieses Typs (bzw. seiner Extension) in dessen Crate. Ein freier oder privater Helper ist nur zulässig, wenn er ein Konzept seines eigenen Moduls betrifft. Rechnet er nur mit Typen tieferer Crates (z. B. `Vec3` → `f64` für den Winkel zwischen zwei Richtungen), gehört er öffentlich in das tiefste Crate, das diese Typen kennt; vorher wird dort und im ganzen Kernel nach einer bestehenden Fassung gesucht.

**Verträge im Code:** Jede öffentliche Funktion hat einen Doc-Kommentar mit dem, was sie tut, ihren Vorbedingungen (`# Preconditions`, verletzt = Bug), ihren Fehlern (`# Errors`) und, wo sie für die Wahl des Aufrufers zählen, ihren Kosten (`# Cost`). Jeder Typ nennt seine Invarianten und wer sie herstellt. Jedes Modul beginnt mit einem Kommentar, wozu es da ist.

**Keine Designentscheidungen im Code:** Kommentare sagen, was der Code tut, unter welchen Bedingungen und mit welchen Grenzen. Entscheidungen, verworfene Alternativen, Abweichungen von einem Plan, Messprotokolle und die Geschichte eines Falls (`Decision:`, `Deviation:`, `Rejected:`, `Why:`, Bug-Reports, Suite-Zahlen, Daten) gehören in die Commit-Message oder in ein Markdown unter `doc/`, nie in einen Kommentar.

**Dokumentation**: Siehe [doc/doku-schreiben.md](doc/doku-schreiben.md). Doku für neue Funktionen ist Pflicht.

**Tests:** Jede öffentliche Funktion hat Unit Tests für den Normalfall und die Sonderfälle, die ihre Beschreibung nennt. Ein Spezialfall wird gegen den allgemeinen Fall getestet.

## Kernel (Rust)

- **Ein Crate pro Schicht bzw. Modul**, `kernel/crates/<name>`, Paketname `pm-<name>`: `features`, `exchange`, `operations`, `analysis`, `face-algorithms`, `oriented-geometry`, `topology`, `sketch`, `font`, `geometric-algorithms`, `geometry`, `numerics`, `trace`, `errors`, `naming`, `cache`, `arena`; darüber `protocol` (die Nachrichten an die UI), `api` (Session und Abbildung auf das Protokoll), `wasm` und `server` (die Transporte). Ein Crate hängt nur von Crates unter ihm ab; `kernel/layers.toml` legt die Reihenfolge fest, ein Test prüft sie.
- **Scheitern und Bugs:** Scheitern ist ein `Result` mit dem Fehler-Enum seiner Schicht. Eine verletzte Vorbedingung bricht mit `assert!` und einer Erklärung ab; `pm_errors::Bug::raise` verwendet, wer dem Bug Art, Modul und Objekte mitgeben kann (ab der Topologie). Die Grenze am Feature fängt beides. Kein `unwrap` außerhalb von Tests; `expect` nur mit der Invariante, die es garantiert.
- **Vergleiche von Gleitkommazahlen** sind dreiwertig: Außerhalb von `pm-numerics` gibt es auf `f64` und `f32` keine Vergleichsoperatoren (`<`, `>`, `<=`, `>=`, `==`, `!=`) und keine vergleichenden Methoden (`partial_cmp`, `total_cmp`, `min`, `max`, `clamp`, `signum`, `is_sign_negative`, `is_sign_positive`). Es gibt genau zwei Funktionen in `pm-numerics`: `compare_exact(a, b, reason)` für exakt vergleichbare Größen (Knoten derselben Kurve, Werte derselben Herkunft mit garantierter Ordnung), mit der Begründung als nichtleerem String-Literal am Aufruf; und `compare_with_tolerance(a, b, tol)` → `Less | Within | Greater` (dazu `classify(value, tol)` gegen null) für gemessene Größen (Abstände, Winkel, Parameter aus Projektionen und Schnitten, Vorzeichen von Skalarprodukten gemessener Richtungen) mit einer benannten, abgeleiteten Toleranz der richtigen Ordnung (linear, Winkel mal Hebel, Parameterauflösung, zweite Ordnung), nie mit einem Literal. `Within` wird ausdrücklich behandelt (`match` ohne Default-Arm): mit Wissen der Konstruktion oder als sauberes Scheitern, nie als Seite des Rauschens. Integer, `usize` und `Ordering` vergleichen mit Operatoren. `#[cfg(test)]`-Module sind ausgenommen. Ein eigener Lint (`kernel/lints/`, `cargo dylint --all -- --all-targets`) prüft das im Gate; eine Ausnahme ist `#[cfg_attr(dylint_lib = "float_comparison", allow(float_comparison, reason = "…"))]` am Item
  Die Toleranz richtet sich nach der Art der Größe, und für jede Art gibt es die Hilfsfunktion in `pm-numerics` (alle dreiwertig, wo `Within` nicht dasselbe wie eine Seite ist):
  - **Längen, Punkte:** lineare Auflösung oder lokale `tol`; zwei Objekte die **Summe** ihrer Toleranzen. `coincides(p, q, tol)` für |p − q| ≤ tol; `compare_with_tolerance(d, r, tol)` für einen Abstand gegen einen Radius oder eine Reichweite.
  - **Richtungen** (Einheitsvektoren): Winkel mal Hebel ≤ tol, Untergrenze `ANGULAR_RESOLUTION`. `is_parallel_within(a, b, size, tol)` (|a × b|·size ≤ tol), `is_perpendicular_within` (|a · b|·size ≤ tol), `side_within(a, b, size, tol)` für das Vorzeichen von a · b mit `Within`, `is_same_direction_within` (parallel und a · b > 0); für `Vec3` und `Vec2`. Winkel gegen Krümmungen: `is_tangent_within(angle, Δκ, tol)`.
  - **Berührungen** (zweite Ordnung): `second_order_reach(Δκ, tol)` = √(2·tol/|Δκ|) als Breite der Zone, `touch_zone(gap, Δκ, tol)` für eine Lücke gegen sie.
  - **Parameter:** relative Auflösung `parameter_resolution_at`. `same_parameter(a, b)`, `compare_parameters(a, b)`, `Range::holds(t)` → `Before | Within | Beyond`; Stützstellen über einen Bereich mit `part_bounds` (Enden exakt), Splitter mit `is_sliver`.
  - **Flächen, Orientierung, Determinanten:** `classify(signed_area, tol · size)`; Pivots gegen `SINGULAR_PIVOT` in `linalg`.
  - **Exakt:** `compare_exact`, `smaller_exact`, `larger_exact`, `smallest_exact`, `largest_exact`, `clamp_exact`, `equal_exact` mit `reason`; Schlüssel für geordnete Maps `total_order_key`; gespeicherte Toleranzen ohne `reason` mit `larger_tolerance`, `floored_tolerance`, `largest_tolerance`. Dies ist die Ausnahme, üblicherweise in der Numerik. Du musst bei jedem f32 und f64 damit rechnen, dass eine Toleranz erforderlich ist. Prüfe das jeweils genau, bevor du exakte Funktionen verwendest.
- **Determinismus:** Methoden wie ̀`sin`, `sqrt`, `sincos` werden aus `pm-numerics` genommen, kein `mul_add`, kein Durchlaufen einer `HashMap`. `clippy.toml` verbietet sie.
- **Abhängigkeiten von außen** Wir versuchen Abhängigkeiten von außen, außer den vorhandenen, soweit wie möglich zu verhindern.
- `cargo fmt`, `cargo clippy --workspace --all-targets -- -D warnings` und die Tests des Kernels (`cargo nextest run --workspace` und `cargo test --workspace --doc`; zusammen dasselbe wie `cargo test --workspace`, nur schneller) sind vor dem Abschluss einer Aufgabe grün. Im Zweifelsfall macht es durchaus Sinn, das vor jedem Commit laufen zu lassen, bei vielen Commits kostet es aber Zeit. Der branch main ist auf jeden Fall immer grün zu halten, heißt vor dem Merge in main oder einem Commit in main muss sichergestellt sein, dass die Tests grün sind.

## UI (TypeScript, React)

- **Pakete** in `app/packages/*`, oben nach unten: `ui` (React: Rahmen, Panels, Modi, Features, Sketcher), `store` (Zustand der App und die Abläufe zwischen UI und Kernel), `viewer` (Renderer, imperativ, ohne React), `kernel-client` (Warteschlange und Transporte), `protocol` (aus Rust erzeugte Typen und der Umschlag). Einstiege in `app/apps/*`. Ein Paket importiert nur Pakete unter sich; oxlint prüft das mit `no-restricted-imports` pro Paket. Das Bauteil hält der Kernel (`Part` in einer Session), die UI zeigt, was er meldet.
- **Strikt:** `strict` in TypeScript, kein `any`, keine Non-Null-Assertion ohne Invariante. `npm run check` (TypeScript, oxlint mit typisierten Regeln, Prettier, Vitest) ist vor jedem Commit grün.
- **Ein Feature ist ein Modul** (Definition, Seite des Feature Settings, Auswahl, Vorschau); der Rahmen kennt kein einzelnes Feature, nur die Registry. Ebenso Commands und Modi.
- **Die UI rechnet keine Geometrie.** Was das Modell entscheidet, kommt vom Kernel; die UI rechnet nur im Bildschirm (Fangen in Pixeln, Hover).
- Jeder Text, den der Anwender sieht, kommt aus der i18n: Labels, Tooltips, Meldungen, Fehlertexte, Einheiten. Der Kernel liefert nie Text für den Anwender, nur Codes mit Daten.
- **Debug-Werkzeuge** sind die Ausnahme dazu. Was der Kernel für die Debugger liefert, zeigen sie roh: Quellcode, Typ- und Feldnamen, Werte von Variablen, Beschreibungen gezeichneter Werte (z. B. `torus R=20 r=2`) und Objekte als Art und Index ihrer ID statt als Name.

# Arbeitsweise

Kommunikation auf Deutsch. Englische Fachausdrücke werden nicht eingedeutscht, sondern englisch verwendet, auch in der Doku (siehe Fachbegriffe).

Keine Memories anlegen, außer ich bitte ausdrücklich darum. Regeln für das Projekt gehören in diese Datei.

**Pläne:** Ein Plan beginnt mit dem Ziel und dem Prinzip, nach dem gebaut wird; darunter stehen die offenen Punkte. Messungen und Verlauf stehen am Ende oder in der Commit-Message. Fortschritt wird am Prinzip gemessen, nicht an der Zahl der Tests, die noch scheitern.

**Weitermachen:** Wer nach einer Unterbrechung, einer Zusammenfassung des Kontexts oder einem Wakeup weitermacht, liest zuerst Ziel und Prinzip im Plan und prüft den nächsten offenen Punkt dagegen. Folgt er aus dem Prinzip, geht es weiter. Wäre er eine weitere Sonderregel, gilt „Keine weitere Sonderregel“. Hat der Anwender zuletzt gesagt, dass gewartet wird, wird gewartet.

`pgrep -f` immer mit einer eckigen Klammer im Muster aufrufen, z. B. `pgrep -f "[h]f download"` statt `pgrep -f "hf download"`. Ohne Klammer findet das Muster auch die eigene Befehlszeile (etwa die einer Warteschleife), und das Warten endet nie.

# Architektur

**Kohäsion und Kopplung:** Jedes Modul hat genau eine Aufgabe und enthält keinen Typ, der ein Konzept einer höheren Schicht benennt. Gekoppelt wird über Daten, IDs, unveränderliche Werte und Interfaces, die die untere Schicht definiert.

**Verträge:** Jede Methode nennt ihre Vorbedingungen (verletzt = Bug), Nachbedingungen und die Arten ihres Scheiterns (`Result`). Jede Klasse nennt ihre Invarianten und wer sie herstellt.

**Kosten:** Jede Entscheidung über Datenlayout oder Algorithmus nennt ihre Kosten (Komplexität, Speicher pro Objekt, Allokationen) für eine realistische World (wie sie das Modul `arena` in `pm-arena` beschreibt). Innere Schleifen kommen ohne Allokation und ohne dynamischen Aufruf aus.

**Prinzip vor Fällen:** Eine Entscheidung mit mehr als zwei Fällen (z. B. wo eine Kontaktkurve endet und was einen Blend kappt) hat eine allgemeine Regel, aus der die Fälle folgen, und eine vollständige Tabelle der Fälle. Beides steht in einem Markdown unter `doc/`, bevor Code dazu entsteht oder erweitert wird, und der Anwender nimmt es ab. Der Code setzt die Regel um: Er sammelt die Kandidaten und entscheidet nach der einen Regel. Der Vorrang zwischen Fällen ergibt sich nie aus der Reihenfolge im Code.

**Spezialfälle:** Ein Spezialfall ist eine Optimierung: Er liefert innerhalb der Toleranz dasselbe wie der allgemeine Fall und wird dagegen getestet. Fälle ohne allgemeinen Fall sind keine Spezialfälle, sondern ein fehlendes Prinzip.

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

Jede Zahl, die im Code vorkommt, ist als benannte Konstante definiert und erklärt: was sie bedeutet, warum sie diesen Wert hat und wovon sie abhängt (z. B. „ein Zehntel der linearen Auflösung“). Ausgenommen sind nur Zahlen, die sich aus der Mathematik ergeben, z. B. die 0 und die 1 als neutrale Elemente, die 2 in x² oder π. Toleranzen und Genauigkeiten stehen in `pm-numerics`, alle anderen Konstanten in dem Modul, zu dem sie gehören. Das gilt auch für Kommentare.

# Doku

Wie der Code dokumentiert wird (Doc-Kommentare, Beispiele, Testfälle, Schritte eines Algorithmus, die gebaute Doku), steht in [doc/doku-schreiben.md](doc/doku-schreiben.md).

Die README.md im Wurzelverzeichnis beschreibt das Projekt, seinen Aufbau und wie man es startet, prüft und die Doku liest; sie wird nachgezogen, wenn sich daran etwas ändert. Die Markdowns sind untereinander verlinkt.

# Format

Markdown: Zeilen werden nicht umgebrochen, nur am Ende eines Absatzes oder in Code. Code hat eine Zeilenlänge von höchstens 120 Zeichen.

# Markennamen

Im Code sollten gar keine Markennamen vorkommen, nur in den Markdowns unter `doc/`, um Vergleiche zu ziehen.

# Legal

Reverse Engineering wird nicht angewendet. Das Beobachten von existierender Software und die Verwendung der davon erzeugten Ergebnisse um die Funktionsweise nachzuvollziehen und unseren Code anzupassen ist ausdrücklich erlaubt. Das gilt auch für das CADFS-Dataset. Das Dekompilieren, Disassemblieren oder sonstiges Reverse Engineering das nicht von geltenden **DEUTSCHEN** Gesetzen gedeckt ist, ist nicht erlaubt. Im Zweifelsfall ist der Anwender um Erlaubnis zu bitten, wenn irgendetwas als Grauzone erscheint.

Code aus anderen Projekten, an denen Anwender das Urheberrecht nicht besitzt, darf in keinem Fall in irgendeiner Art verwendet werden.

# Speicherlimit

**RAM** Alles was du startest MUSS mit einem Speicherlimit von 6 GB gestartet werden. Wenn der Kernel so viel RAM frisst, ist was kaputt. Wenn wir zu viel RAM verbrauchen, reißt das die ganze WSL in den Abgrund. Das wollen wir nicht. Befehl: systemd-run --user --scope -p MemoryMax=6G {command}

**HDD/SSD** Temporäre Dateien (alte Builds, Worktrees die gemerged sind) werden nach Beendigung gelöscht. Es müssen immer mindestens 100 GB frei bleiben.

# Git

Wir arbeiten auf main. Subagents arbeiten in Worktrees.

# Subagents

Fable 5.2 Subagents sind extrem teuer und dürfen nur auf explizite Anweisung des Anwenders gestartet werden. Opus 5.5 sollte der Standard für Subagents sein, entweder auf medium oder high. Starte nicht mehr als 3 Subagents, außer der Anwender fordert das explizit an. Idealerweise starte keine Subagents, wenn es nicht sinnvoll ist.

# userEmail

Don't use my email adress at all. It may be wrong.
