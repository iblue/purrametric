# Doku schreiben

Diese Datei beschreibt, wie der Code des Kernels dokumentiert wird: was in einen Doc-Kommentar gehört, wie Testfälle für die Doku vorgegeben werden, wie ein Algorithmus seine Schritte aufzeichnet und was vor einem Commit geprüft wird.

Der Grundsatz: **Die Doku hat keinen eigenen Inhalt, den man vergessen könnte.** Texte stehen als Doc-Kommentare am Code. Bilder, Zahlen, Schritte, Zeiten und Aufrufer entstehen beim Bau aus dem Kernel und werden nie von Hand gepflegt.

## Was wo steht

| Inhalt | Ort | Sprache |
|---|---|---|
| Regeln für Code und Arbeitsweise | `AGENTS.md` | Deutsch |
| Projekt, Aufbau, Start | `README.md` | Deutsch |
| Vertrag und Verhalten einer Funktion | Doc-Kommentar am Code | Englisch |
| Testfälle der Doku | `kernel/walkthroughs/blend.toml`, `surface_intersect.toml` | Englisch |
| Erklärtext und Code-Ausschnitt eines Schritts | `kernel/walkthroughs/steps.toml` | Englisch |
| Welche Seite welches Instrument zeigt | `kernel/walkthroughs/pages.toml` | Englisch |
| Text und Werte eines Laufs | `Trace::step` im Code | Englisch |
| Generator der Seiten | `tools/walkthroughs/` | Englisch |
| Gebaute Doku | `kernel/target/walkthroughs` | Englisch, von git ignoriert |

Die gebaute Doku ist vollständig Englisch, weil sie aus dem Code entsteht. Der Code verweist nicht auf die Markdowns.

## Stand

Alles unten ist im Repository, mit zwei Ausnahmen:

| Baustein | Stand |
|---|---|
| Lint, der `# Parameters` und `# Examples` an jeder öffentlichen Funktion verlangt | geplant |
| Konstante `Step` im Code, damit jeder Schritt in einem Fall feuern muss | geplant |

`# Parameters`, `# Returns` und `# Examples` sind bisher an 9 Funktionen vollständig. Neuer Code hält sich daran, vorhandener wird Crate für Crate von unten nach oben nachgezogen.

## Der Doc-Kommentar

Ein Doc-Kommentar beginnt mit dem, was die Funktion tut, und zwar so, dass man sie ohne den Code benutzen kann. Danach folgen die Abschnitte in dieser Reihenfolge.

Designentscheidungen stehen nicht im Code: keine Kommentare mit `Decision:`, `Deviation:`, `Rejected:` oder `Why:`, keine verworfenen Alternativen, keine Abweichungen von einem Plan, keine Messprotokolle und keine Geschichte eines Falls (Bug-Reports, Suite-Läufe, Datumsangaben). Ein Kommentar sagt, was der Code tut, unter welchen Bedingungen und mit welchen Grenzen. Warum er es so tut und was verworfen wurde, steht in der Commit-Message, bei größeren Entwürfen in einem Markdown unter `doc/`.

| Abschnitt | Inhalt | Pflicht |
|---|---|---|
| `# Parameters` | jeder Parameter der Signatur | wenn es Parameter gibt |
| `# Returns` | was das Ergebnis bedeutet, nicht nur sein Typ | wenn es ein Ergebnis gibt |
| `# Preconditions` | was der Aufrufer garantiert; verletzt = Bug | wenn es welche gibt |
| `# Errors` | jede Art des Scheiterns und wann sie eintritt | wenn es ein `Result` ist |
| `# Cost` | Komplexität, Auswertungen, Allokationen | wo die Doku Kosten nennt |
| `# Examples` | ein Aufruf als Doctest | jede öffentliche Funktion |

Ein vollständiges Beispiel:

````rust
/// A root of `f` in [a, b], where f(a) and f(b) have different signs.
///
/// Newton, safeguarded by bisection: a Newton step that leaves the bracket is replaced by halving.
///
/// # Parameters
/// - `f`: the function; returns f(t) and f'(t) at t. The derivative only proposes Newton steps, so a rough one
///   costs steps, not correctness.
/// - `a`: the lower end of the bracket.
/// - `b`: the upper end of the bracket, with a sign of f opposite to that at `a`.
/// - `target`: the size of |f| that counts as zero, in the unit of f.
///
/// # Returns
/// The root, with |f(root)| < `target` or inside a bracket no wider than the parameter resolution.
///
/// # Preconditions
/// a < b, both finite; f(a) and f(b) are not NaN and have different signs, or one of them is 0; `target` ≥ 0.
///
/// # Errors
/// [`SolveError::NotConverged`] only if `f` returns NaN.
///
/// # Cost
/// One evaluation of `f` per step, no allocation.
///
/// # Examples
/// ```
/// use pm_numerics::Roots;
///
/// // t² − 2 changes sign on [0, 2]: the root is √2.
/// let f = |t: f64| (t * t - 2.0, 2.0 * t);
/// let root = Roots::find_in(f, 0.0, 2.0, 1e-12).expect("f is finite");
/// assert!((root - 1.414_213_562_373).abs() < 1e-9);
/// ```
pub fn find_in(mut f: impl FnMut(f64) -> (f64, f64), a: f64, b: f64, target: f64) -> Result<f64, SolveError> {
````

### Parameter

Jede Zeile hat die Form ``- `name`: meaning``, Folgezeilen sind eingerückt. Der Seitengenerator hält an, wenn die Liste nicht zur Signatur passt, in beide Richtungen. `self` wird nicht aufgeführt.

Die Beschreibung sagt, was der Parameter im Algorithmus bewirkt, und nennt die Einheit. `tol: the tolerance` sagt nichts, was nicht schon im Namen steht. `tol: the distance within which the surfaces count as meeting, in model units` erklärt ihn. Bei einer Closure steht, womit sie aufgerufen wird und was sie liefert. Wo ein Wert eine Abwägung ist, steht auch sie da, z. B. `A larger L costs evaluations, a smaller one can lose zeros.`

### Beispiele

Ein Beispiel ist ein Doctest und läuft mit `cargo test --doc`, kann also nicht veralten.

- Es zeigt den typischen Aufruf mit realistischen Werten und prüft das Ergebnis mit `assert`.
- Es erklärt in einem Kommentar, warum das Ergebnis richtig ist, z. B. warum genau zwei Schnittpunkte herauskommen.
- Aufbau, der vom Aufruf ablenkt, wird mit `# ` versteckt, wie in rustdoc. Der Aufruf selbst und alles, was man für ihn braucht, bleibt sichtbar.
- Eine private Funktion lässt sich nicht als Doctest aufrufen. Ihre Seite zeigt stattdessen automatisch ihren ersten echten Aufruf.

### Wie viel eine Funktion braucht

| Stufe | Beispiele | Doku |
|---|---|---|
| Operation | `OperationsWorld::blend` | alle Abschnitte, Katalog mit Leiter und jedem Fehler, Walkthrough |
| Algorithmus | `GeometricAlgorithmsSurface::intersect`, `Lipschitz::isolate` | alle Abschnitte, Walkthrough bis in die Numerik |
| Funktion | `Surface::foot` | alle Abschnitte, Doctest |
| Privater Helfer | `Search::seed` | Beschreibung und Parameter |
| Getter und Setter | ein Feld lesen oder setzen | nichts, sie bekommen keine eigene Seite |

## Testfälle vorgeben

Pro Funktion mit Walkthrough gibt es eine Katalogdatei in `kernel/walkthroughs/`. Ein Fall ist kein zweites Testsystem: Er zeigt auf einen vorhandenen Part-Test (`part`), einen Intersection-Test (`test`) oder ein kleines Modell (`model`) und nennt die Stopps seines Parameters mit dem Ergebnis, das jeder Stopp liefern muss.

```toml
function = "OperationsWorld::blend"

[[case]]
id = "cube-with-a-hole"
title = "Block with a hole"
group = "ladder"
why = "From r = 5 the contact curve runs across the hole: a third cut, the blend against the wall of the hole."
part = "fillet/hole-crossing-the-contact-curve"
stops = [[3.0, "Built"], [5.5, "Built"], [10.0, "Built"], [20.0, "Built"]]

[[uncovered]]
error = "Operation.Blend.ConsumesBody"
reason = "The second defence behind the check of the contact curves: no test reaches it."
```

- **`group`:** `ladder` für die Leiter, `error` für einen Fehlerfall, `bug` für einen Fehler des Kernels, den ein Scan gefunden hat.
- **`why`:** ein Satz, was dieser Fall Neues zeigt. Fällt dieser Satz schwer, zeigt der Fall nichts Neues.
- **Leiter:** Sie beginnt beim einfachsten Fall und steigert sich in der Reihenfolge, in der man den Algorithmus verstehen soll, z. B. Würfel, Würfel mit Loch, Mitre, Eckkappe, Freiform, Freiform mit Mitre und Kappe.
- **Fehlerfall:** Er enthält den letzten guten Stopp vor dem Fehler, denn das zeigt die Grenze.
- **Jeder Fehler braucht ein Beispiel:** Ein `match` ohne Default-Arm im Code des Katalogs lässt eine neue Variante nicht kompilieren, bis sie einen Fall oder einen begründeten Eintrag `[[uncovered]]` hat.
- **`[[uncovered]]`:** Der Grund nennt, warum es kein Beispiel gibt. „Noch nicht gemacht“ ist kein Grund.

Kandidaten für Fehlerfälle liefert der Fehler-Scan, der alle Parts mit Fillet über eine Reihe von Radien laufen lässt. Bricht er mit `Internal.*` ab, ist das ein Bug des Kernels und kein Fehlerfall für den Anwender.

## Schritte aufzeichnen

Ein Walkthrough ist ein aufgezeichneter Lauf des echten Kernels. Jede Phase eines Algorithmus zeichnet sich mit `Trace::step` auf:

```rust
Trace::step(Module::GeometricAlgorithms, "ssi.seed", || {
    (
        format!("start at {position:?}, corrected in {steps} steps"),
        vec![Tagged::new("seed", TracedPoints::new(vec![position]))],
    )
});
```

- **Schlüssel:** `<Bereich>.<Schritt>`, z. B. `blend.B1`, `ssi.seed`, `num.isolate`. Er ist stabil, denn Snapshots und Links hängen an ihm.
- **Closure:** Alles, was nur die Doku braucht (Text, Klon einer World), wird in der Closure berechnet. Sie läuft nur auf der Stufe `Full`, deshalb kostet ein Schritt sonst nur eine Abfrage.
- **Ergebnis unverändert:** Ein Schritt ändert nie das Ergebnis. Der Test-Runner vergleicht die Ergebnisse der Trace-Stufen innerhalb der Toleranz zweier gleicher Formen.
- **Rollen:** `Tagged::new` gibt einem Wert seine Rolle und damit Farbe und Darstellung. `uv.*` zeichnet in die Parameterebene, `plot.*` in den Plot, alles andere in die 3D-Ansicht.
- **Erklärtext:** Jeder Schlüssel hat einen Eintrag in `kernel/walkthroughs/steps.toml` mit Titel, Text und dem Code, der den Schritt tut. Fehlt die Zeile `anchor` im Code, hält der Bau an.
- **Zeitpunkt:** Ein Schritt steht am Ende seiner Arbeit, dann ist sein Δ ihre Dauer. Wird er erst nachträglich aufgezeichnet, nimmt er mit `Trace::step_at` die Zeit, zu der die Arbeit endete. Ohne das stünden z. B. alle Ebenen einer Unterteilung auf demselben Zeitpunkt.
- **Seite einer Funktion:** Läuft eine Funktion innerhalb einer Operation, zeigt `steps` in `pages.toml` auf ihrer Seite nur die Schritte, deren Schlüssel so beginnen, und die Kamera folgt dem, was der Schritt zeichnet. Schritte in tieferen Crates (z. B. `fold.*` in `pm-geometry`) zeichnen mit den Werten aus `pm-numerics`, weil die Tessellierung darüber liegt.
- **Solver:** Sie laufen zu oft, um immer aufzuzeichnen. Wer einen Solver erklären will, legt `Trace::detail` um genau den einen Aufruf.
- **Kein Mehraufwand ohne Aufzeichnung:** Was außerhalb einer Closure nur für die Doku gesammelt wird, steht hinter `Trace::records_steps()`.

Geometrie, die der Kernel nicht ohnehin hat, gehört in einen eigenen `TraceValue`, der erst beim Zeichnen rechnet. So ist `TracedSideField` gebaut, und deshalb entsteht das Vorzeichenfeld für jede Suche an einer Stelle, statt im Generator nachgebaut zu werden.

## Zeiten

Die Zeiten eines Schritts kommen aus einem eigenen Lauf auf der Stufe `TraceLevel::Steps`, die nur Schlüssel und Uhrzeit festhält. Ein Lauf auf `Full` wäre falsch, weil er auch die Kopien für die Bilder misst. Pro Stopp zählt der Median aus `TIMING_RUNS` Läufen, und die Reihenfolge der Schlüssel muss der des Laufs auf `Full` gleichen.

Zeiten hängen von der Maschine ab. Deshalb stehen sie in der gebauten Doku, aber nie in einem Snapshot. Ein Stopp, der beim Bau nicht neu läuft (siehe [Bauen und lesen](#bauen-und-lesen)), behält die Zeiten seines letzten Laufs.

## Prüfen

| Was abweichen kann | Was es abfängt |
|---|---|
| Bilder und Zahlen | nichts nötig, sie werden beim Bau erzeugt |
| Aufrufer | nichts nötig, sie kommen beim Bau aus `rust-analyzer` |
| Code-Beispiele | `cargo test --doc` |
| Parameter gegen Signatur | Seitengenerator, später ein Lint |
| Links | Prüfung am Ende des Baus |
| Ergebnis eines Falls | `expect` im Katalog |
| Ablauf eines Algorithmus | `.steps`-Snapshot in `kernel/walkthroughs/steps`, rot bis `approve`; verglichen wird, was ein Schritt sagt: derselbe Text, Zählungen gleich, gemessene Zahlen innerhalb 1 % |
| Neuer Fehler | `match` ohne Default-Arm |
| Trace ändert das Ergebnis | Vergleich der Läufe im Test-Runner, innerhalb der Toleranz |
| Prosa, die falsch wird | niemand, siehe unten |

Kataloge und Snapshots laufen in `cargo test --workspace` mit (`kernel/crates/testing/tests/walkthroughs.rs`, etwa eine Minute). Geänderte Snapshots schreibt `walkthrough <kernel> <output> approve`, Binary aus `pm-testing`.

**Die eine Lücke:** Ob Prosa noch stimmt, prüft keine Maschine. Deshalb ist `approve` keine Formsache. Wer einen geänderten Snapshot freigibt, liest den geänderten Schritt neben seinem Text und dem Doc-Kommentar der Funktion und zieht beides nach, wenn es nicht mehr stimmt.

## Bauen und lesen

Die Doku wird lokal gebaut und bleibt lokal. Sie liegt in `kernel/target/walkthroughs` und wird nicht veröffentlicht. Geöffnet wird sie über `Docs` im Tab `Debug` der App oder direkt über `index.html` aus dem Dateisystem. Sie lädt nichts von außen, auch keine Bibliotheken und keine Schriften.

Gebaut wird mit `npm run docs` in `app/`. Das braucht `rust-analyzer` und läuft nicht bei `cargo build` oder `npm run dev` mit:

1. Die Kataloge laufen: Stopps auf `Full`, Zeiten auf `Steps`, Prüfung gegen Erwartung und Snapshot. Ein Stopp, der nicht liefert, was der Katalog sagt (oder dessen Schritte nicht freigegeben sind), hält den Bau nicht an: Seine Seite zeigt ihn mit ✗ und der Erwartung, und der Bau meldet es am Ende. Der Bau hält nur an, wenn die Aufzeichnung selbst abbricht.
2. `rust-analyzer lsif` liefert alle Referenzen.
3. Der Generator schreibt eine Seite pro Funktion, eine pro Quelldatei und den Index.
4. Vite bündelt three.js in ein klassisches Skript, weil ein Browser von der Platte keine Module lädt.
5. Eine Prüfung stellt sicher, dass kein interner Link ins Leere geht.

Ohne Build antwortet der Entwicklungsserver unter `Docs` mit 404. Die Doku ist ein Build-Ergebnis, `cargo clean` löscht sie.

Eine Stufe, deren Eingaben sich nicht geändert haben, läuft nicht noch einmal. Entschieden wird nach dem Inhalt der Eingaben, die Schlüssel liegen in `kernel/target/walkthroughs-work`:

| Stufe | Läuft neu, wenn sich das ändert | Dauer |
|---|---|---|
| Binary | Code ohne Kommentare, den der Compiler für das Binary gelesen hat; Manifest, Lockfile, Toolchain; Parts | etwa 1 Minute nach einer Änderung tief im Kernel |
| Stopp eines Falls | wie Binary, dazu seine eigenen Zeilen im Katalog (Part, Modell, Test, Parameter, Erwartung) und sein Snapshot | alle Stopps etwa 50 Sekunden |
| Semantischer Index | der genaue Text des Quellcodes, denn er nennt Zeilen | etwa 75 Sekunden |
| Paket eines Falls | seine Aufzeichnung, `pack.py` | alle Fälle etwa 15 Sekunden |
| Seiten, Link-Prüfung | laufen immer | etwa 7 Sekunden |

| Geändert | Dauer |
|---|---|
| nichts, oder nur `title` und `why` eines Falls | etwa 10 Sekunden |
| ein Kommentar im Kernel | etwa 1,5 Minuten |
| ein Stopp im Katalog | Zeit dieses Stopps dazu |
| Code | etwa 3 Minuten, wie ein Bau von Grund auf |

Ein Stopp wird nur übernommen, wenn er zuletzt bestanden hat. Ein Fehler bleibt also ein Fehler und läuft bei jedem Bau wieder, bis er besteht. `cargo test --workspace` kennt den Schlüssel nicht und rechnet immer alle Stopps; das Gate hängt also nicht an diesem Cache.

Ein Stopp, der mit `Internal.*` endet, nennt in `detail` eine Zeile des Codes. Nach einer reinen Änderung an Kommentaren kann sie verrutscht sein, bis sich der Code ändert. Wer sie braucht oder von Grund auf bauen will, löscht `kernel/target/walkthroughs-work`.

## Checkliste

**Neue öffentliche Funktion:** Doc-Kommentar mit allen Pflichtabschnitten, Doctest, Unit Tests.

**Neuer Fehler:** Doc-Kommentar an der Variante, dazu ein Fall im Katalog oder ein begründeter Eintrag `[[uncovered]]`.

**Neue Phase eines Algorithmus:** `Trace::step` am Ende der Phase, Eintrag in `steps.toml`, und mindestens ein Fall, in dem der Schritt vorkommt.

**Geänderter Algorithmus:** Snapshot-Diff lesen, Prosa prüfen, dann `approve`.

**Neuer Spezialfall oder Grenzfall:** Stopp in einem Fall ergänzen, wenn er im Walkthrough etwas Neues zeigt.

## Entscheidungen

- **Ein eigener Generator in Python statt rustdoc:** rustdoc gibt einer Methode keine eigene Seite und kennt keine Aufrufer. Es bleibt für die Suche in der API. Verworfen: Walkthroughs per `--html-in-header` in rustdoc einzubetten.
- **`rust-analyzer lsif` für den Aufrufindex:** Es löst Methoden auf ihren Typ auf und läuft auf stable. Verworfen: rustdoc-JSON, das nightly braucht und keine Aufrufe kennt, und eine Textsuche, die z. B. `face.blend()` für einen Aufruf von `OperationsWorld::blend` hält.
- **Doctests für Code-Beispiele, Aufzeichnungen für Bilder:** Doctests prüfen einen Aufruf, zeigen aber nicht, was im Algorithmus geschieht. Verworfen: Walkthroughs als Doctests, weil sie nichts zeichnen können, und Bilder im Repository, weil sie veralten.
- **Testfälle zeigen auf vorhandene Tests:** So gibt es nur ein Testsystem. Verworfen: eigene Szenarien nur für die Doku.
- **Die Instrumentierung bleibt im Kernel:** Sie läuft im echten Code, nicht in einer Kopie. Mit Trace `Off` ist kein Mehraufwand messbar. Im WebAssembly-Kernel zeichnet `Trace::step` nichts auf, weil Texte und Closures die Datei sonst um 3,4 % statt um 0,5 % vergrößern; Walkthroughs laufen auf dem nativen Kernel. Verworfen: ein Cargo-Feature, das jedes Crate durchreichen müsste.
- **Lokal statt veröffentlicht:** Die Doku gehört zum Stand des Codes im Arbeitsverzeichnis und enthält den Quelltext des Kernels.
- **Wiederverwendung nach dem Inhalt ohne Kommentare:** Doku schreiben ist der häufigste Grund für einen Bau, und ein Kommentar ändert keinen Lauf. Die Aufzeichnung enthält deshalb keine Zeilen des Codes mehr. Verworfen: das Binary zu hashen, weil Kommentare über verschobene Zeilen auch das Binary ändern; Zeitstempel der Dateien, die jeder Checkout ändert; pro Fall zu ermitteln, welchen Code er durchläuft, weil eine vergessene Abhängigkeit still veraltete Seiten erzeugt.
- **Der semantische Index wird bei jeder Textänderung neu gerechnet:** Seine Bereiche ließen sich über unveränderte Codezeilen auf den neuen Stand umrechnen, das spart bei einem Kommentar etwa eine Minute. Verworfen, solange der Bau nicht täglich daran hängt: Eine falsche Umrechnung erzeugt Aufrufer an falschen Stellen, und das prüft niemand.
