# Projekt

**purrametric** – Architektur für einen CAD-Kernel auf dem Niveau kommerzieller Kernel.

# Aktuelle Phase

Wir entwickeln derzeit die Architektur. Schreib noch keinen Code. Lege dich nicht auf eine Programmiersprache fest. Wir werden eine objektorientierte Sprache verwenden. Wenn du irgendwas als Code schreibst, sollte es Pseudocode folgender Struktur sein:

    class Something
      # Definition der Attribute
      # Großbuchstabe am Anfang: Klasse, Kleinbuchstabe am Anfang: intrinsicher Datentyp. Bitte an Rust anlehnen
      Vec3 normal
      f64 x[] # Array beliebiger Länge

      # Methoden
      def normal(bool flipped = false) -> Vec3
        if flipped
          normal.flip
        else
          normal
        end
      end

      def below?(Vec3 a) -> bool
        # Prüft ob der Punkt ̀`a` oberhalb oder unterhalb des Planes liegt, dass durch `normal` definiert ist
        Plane.new(a).below?(a)
      end
    end

    # Ein enum (quasi wie CLOSEDNESS_CLOSED = 0, CLOSEDNESS_OPEN = 1, aber mit Typprüfung)
    enum Closedness
      Closed
      Open
    end

Weitere Notation:

- `T?` ist ein optionaler Wert vom Typ `T`, der leer sein kann, z. B. `VertexId? start`. Nicht zu verwechseln mit Methodennamen wie `below?`, die ein `bool` zurückgeben.
- `Name<A, B>` ist eine generische Klasse mit den Typparametern `A` und `B`, z. B. `class Arena<I, T>`. Verwendung: `Arena<FaceId, Face> faces`.

# Arbeitsweise

Interaktiv und in kleinen Schritten arbeiten; nach jedem Schritt Rückmeldung abwarten. Keine großen Vorgriffe: nur das umsetzen, was im aktuellen Schritt besprochen wurde. Entscheidungen und offene Fragen explizit festhalten. Kommunikation auf Deutsch. Englische Fachausdrücke werden nicht eingedeutscht, sondern englisch verwendet, auch in der Doku (siehe Fachbegriffe).

# Fachbegriffe

Diese Begriffe werden englisch verwendet, nie übersetzt (also z. B. nicht „Griff“, „Sicht“, „Fassade“, „Erweiterung“):

- Softwarearchitektur: Handle, View, Facade, Extension, Extension Method, Trait, Interface, Callback, Closure, Builder, Getter, Setter, Prelude, Pattern, Cache
- Speicher und Besitz: Arena, Borrow, Borrow Checker, Lifetime, Move, Clone, Reference, Pointer, Heap, Stack, Garbage Collector
- Compiler: Generics, Monomorphization, Inlining, Dead Code Elimination, vtable, Lint, Debug-Build, Release-Build
- Sonstiges: Iterator, Thread, Solver, Hash
- Topologie und Geometrie: die Klassennamen (Body, Island, Shell, Face, Loop, Lane, Edge, Vertex, Surface, Curve, PCurve, Point)

Etablierte deutsche Fachbegriffe bleiben deutsch, z. B. Toleranz, Invariante, Verrundung, Tessellierung, Schnittkurve.

# Erwartetes Resultat

Resultat soll eine Architektur-Doku sein, die implementierbar ist. Das heißt: Es sind alle Klassen definiert mit ihren Attributen und Methoden. Alle Methoden sollen erklärt sein. Die Markdowns sollen mit einem Befehl zu übersichtlichem HTML gerendert sein und untereinander verlinkt sein. Einstiegspunkt ist README.md

# Format

Markdown. Zeilen werden nicht umgebrochen, nur am Ende eines Absatzes oder in Code.

Schichten werden immer von oben nach unten dargestellt: Die oberste Schicht (das große Ganze, z. B. Operationen) steht oben bzw. zuerst, die unterste Schicht (z. B. Numerik) unten bzw. zuletzt. Das gilt für Diagramme, Tabellen und die Reihenfolge von Abschnitten in Dokumenten.

# Markennamen

Vor einem Markennamen muss z.B. stehen. Alternative Formulierungen sind "zum Beispiel", "beispielsweise" oder "manche Kernel machen XYZ, andere ABC".