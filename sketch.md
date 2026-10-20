# Sketch

Sketches und ihr Solver gehören zum Kernel, als eigenes Modul (z. B. eigener Crate in Rust). Der Sketch hängt nur von dem ab, was er braucht (Teile der [geometrischen Algorithmen](schichtenmodell.md#geometrische-algorithmen), [Geometrie](geometrie.md), Numerik), nicht von Topologie und den Schichten darüber (siehe [Schichtenmodell](schichtenmodell.md#sketch)).

Damit lässt er sich für sich allein kompilieren und z. B. als WebAssembly im Frontend ausführen, während der übrige Kernel im Backend läuft. Wo er läuft, wird beim Ausliefern entschieden, nicht in der Architektur.

Anforderung: Der Solver ist deterministisch. Gleiche Eingabe (einschließlich der Startwerte) und gleiche Version ergeben auf jeder Plattform bitgleich dasselbe Ergebnis. Nur so kommen Frontend und Backend mit demselben Code zum selben Ergebnis.

## Offene Fragen

- Woraus ein Sketch besteht (Entities, Constraints, Bemaßungen) und wie der Solver arbeitet.
- 3D-Sketches und Bezüge auf das Modell (z. B. Bridge Curves zwischen Edges, Convert Entities): wie Referenzen aufgelöst und an den Solver übergeben werden.
- Was Operationen wie Extrude und Revolve vom Sketch bekommen (z. B. Profile).
- Welche Teile des Kernels geschützt sind und nie ins Frontend dürfen, und wie das geprüft wird.
- Ob die Anforderung an den Determinismus für den ganzen Kernel gilt.
