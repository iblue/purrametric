# Projekt

**purrametric** – Architektur für einen CAD-Kernel auf dem Niveau kommerzieller Kernel.

# Aktuelle Phase

Wir entwickeln derzeit die Architektur. Schreib noch keinen Code. Lege dich nicht auf eine Programmiersprache fest. Wir werden eine objektorientierte Sprache verwenden. Wenn du irgendwas als Code schreibst, dann als Pseudocode nach [pseudocode.md](pseudocode.md).

Alle Bezeichner im Code sind englisch: Klassennamen, Varianten von Enums, Rollen (z. B. `Start`/`End`, nie `Anfang`/`Ende`), Platzhalter und die Kurzschreibweise von Namen in Tabellen der Doku, z. B. (E1, Side, L1). Kommentare im Code sind deutsch, wie der Fließtext.

# Arbeitsweise

Eine Aufgabe vollständig bearbeiten, auch wenn sie mehrere Dokumente berührt, und erst am Ende berichten. Vorher nur fragen, wenn eine Entscheidung die Architektur prägt und mehrere gleichwertige Lösungen hat. Nichts umsetzen, was nicht zur Aufgabe gehört; was dabei auffällt, am Ende melden. Entscheidungen mit Begründung und verworfenen Alternativen festhalten. Wo etwas unklar ist, eine begründete Entscheidung treffen statt eine offene Frage zu notieren.

Kommunikation auf Deutsch. Englische Fachausdrücke werden nicht eingedeutscht, sondern englisch verwendet, auch in der Doku (siehe Fachbegriffe).

Keine Memories anlegen, außer ich bitte ausdrücklich darum. Regeln für das Projekt gehören in diese Datei.

# Architektur

**Kohäsion und Kopplung:** Jedes Modul hat genau eine Aufgabe und enthält keinen Typ, der ein Konzept einer höheren Schicht benennt. Gekoppelt wird über Daten, IDs, unveränderliche Werte und Interfaces, die die untere Schicht definiert.

**Verträge:** Jede Methode nennt ihre Vorbedingungen (verletzt = Bug), Nachbedingungen und die Arten ihres Scheiterns (`Result`). Jede Klasse nennt ihre Invarianten und wer sie herstellt.

**Kosten:** Jede Entscheidung über Datenlayout oder Algorithmus nennt ihre Kosten (Komplexität, Speicher pro Objekt, Allokationen) für eine [realistische World](arena.md#realistische-world). Innere Schleifen kommen ohne Allokation und ohne dynamischen Aufruf aus.

**Spezialfälle:** Ein Spezialfall ist eine Optimierung: Er liefert innerhalb der Toleranz dasselbe wie der allgemeine Fall und wird dagegen getestet.

# Fachbegriffe

Diese Begriffe werden englisch verwendet, nie übersetzt (also z. B. nicht „Griff“, „Sicht“, „Fassade“, „Erweiterung“):

- Softwarearchitektur: Handle, View, Facade, Extension, Extension Method, Trait, Interface, Callback, Closure, Builder, Getter, Setter, Prelude, Pattern, Cache
- Speicher und Besitz: Arena, Borrow, Borrow Checker, Lifetime, Move, Clone, Reference, Pointer, Heap, Stack, Garbage Collector
- Compiler: Generics, Monomorphization, Inlining, Dead Code Elimination, vtable, Lint, Debug-Build, Release-Build
- Sonstiges: Iterator, Thread, Solver, Hash
- Topologie und Geometrie: die Klassennamen (World, Body, Shell, Face, Loop, Lane, Edge, Vertex, Surface, Curve, PCurve, Point)

Etablierte deutsche Fachbegriffe bleiben deutsch, z. B. Toleranz, Invariante, Verrundung, Tessellierung, Schnittkurve.

# Konstanten

Jede Zahl, die im Code vorkommt, ist als benannte Konstante definiert und erklärt: was sie bedeutet, warum sie diesen Wert hat und wovon sie abhängt (z. B. „ein Zehntel der linearen Auflösung“). Ausgenommen sind nur Zahlen, die sich aus der Mathematik ergeben, z. B. die 0 und die 1 als neutrale Elemente, die 2 in x² oder π. Toleranzen und Genauigkeiten stehen im Toleranzmodell, alle anderen Konstanten in dem Dokument, zu dem sie gehören, jeweils mit dem Modul, in dem sie definiert sind.

Die Architektur-Doku zieht das konsequent durch: Eine Zahl in der Beschreibung eines Algorithmus verweist auf ihre Konstante, statt einfach dazustehen.

# Erwartetes Resultat

Resultat soll eine Architektur-Doku sein, die implementierbar ist. Das heißt: Es sind alle Klassen definiert mit ihren Attributen und Methoden. Alle Methoden sollen erklärt sein. Die Markdowns sollen mit einem Befehl zu übersichtlichem HTML gerendert sein und untereinander verlinkt sein. Einstiegspunkt ist README.md

# Format

Markdown. Zeilen werden nicht umgebrochen, nur am Ende eines Absatzes oder in Code.

Schichten werden immer von oben nach unten dargestellt: Die oberste Schicht (das große Ganze, z. B. Operationen) steht oben bzw. zuerst, die unterste Schicht (z. B. Numerik) unten bzw. zuletzt. Das gilt für Diagramme, Tabellen und die Reihenfolge von Abschnitten in Dokumenten.

# Markennamen

Vor einem Markennamen muss z.B. stehen. Alternative Formulierungen sind "zum Beispiel", "beispielsweise" oder "manche Kernel machen XYZ, andere ABC".