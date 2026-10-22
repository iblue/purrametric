# Projekt

**purrametric** – Architektur für einen CAD-Kernel auf dem Niveau kommerzieller Kernel.

# Aktuelle Phase

Wir entwickeln derzeit die Architektur. Schreib noch keinen Code. Lege dich nicht auf eine Programmiersprache fest. Wir werden eine objektorientierte Sprache verwenden. Wenn du irgendwas als Code schreibst, dann als Pseudocode nach [pseudocode.md](pseudocode.md).

Alle Bezeichner im Code sind englisch: Klassennamen, Varianten von Enums, Rollen (z. B. `Start`/`End`, nie `Anfang`/`Ende`), Platzhalter und die Kurzschreibweise von Namen in Tabellen der Doku, z. B. (E1, Side, L1). Kommentare im Code sind deutsch, wie der Fließtext.

# Arbeitsweise

Interaktiv und in kleinen Schritten arbeiten; nach jedem Schritt Rückmeldung abwarten. Keine großen Vorgriffe: nur das umsetzen, was im aktuellen Schritt besprochen wurde. Entscheidungen und offene Fragen explizit festhalten. Kommunikation auf Deutsch. Englische Fachausdrücke werden nicht eingedeutscht, sondern englisch verwendet, auch in der Doku (siehe Fachbegriffe).

Keine Memories anlegen, außer ich bitte ausdrücklich darum. Regeln für das Projekt gehören in diese Datei.

# Fachbegriffe

Diese Begriffe werden englisch verwendet, nie übersetzt (also z. B. nicht „Griff“, „Sicht“, „Fassade“, „Erweiterung“):

- Softwarearchitektur: Handle, View, Facade, Extension, Extension Method, Trait, Interface, Callback, Closure, Builder, Getter, Setter, Prelude, Pattern, Cache
- Speicher und Besitz: Arena, Borrow, Borrow Checker, Lifetime, Move, Clone, Reference, Pointer, Heap, Stack, Garbage Collector
- Compiler: Generics, Monomorphization, Inlining, Dead Code Elimination, vtable, Lint, Debug-Build, Release-Build
- Sonstiges: Iterator, Thread, Solver, Hash
- Topologie und Geometrie: die Klassennamen (Body, Island, Shell, Face, Loop, Lane, Edge, Vertex, Surface, Curve, PCurve, Point)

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