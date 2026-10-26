# Cache

Ein Cache hält einen abgeleiteten Wert, der beim ersten Zugriff gebaut und danach behalten wird, z. B. den Fit einer [IntersectionCurve](geometrie.md#intersectioncurve). Er ist auch an unveränderlichen Objekten erlaubt (siehe [Unveränderlich und geteilt](geometrie.md#unveranderlich-und-geteilt)), wenn er zwei Bedingungen erfüllt:

- **Er ändert kein Ergebnis, nur die Geschwindigkeit.** Das Objekt bleibt damit logisch unveränderlich.
- **Er ist deterministisch.** Er liefert bitgenau dasselbe, egal wann und von welchem Thread er gebaut wird. Sonst hinge ein Ergebnis davon ab, wer zuerst ausgewertet hat.

```
class Cache<T>
  # Wert, der beim ersten Zugriff gebaut und danach behalten wird. Thread-sicher: Gebaut wird höchstens einmal,
  # danach wird nur gelesen (z. B. OnceLock in Rust).

  def get_or_build(Fn() -> T build) -> &T
    # Gibt den Wert zurück und baut ihn beim ersten Aufruf mit build
  end
end
```

## Kette

Manche abgeleiteten Werte haben kein Ende, das man auf einmal bauen könnte, z. B. die Führung einer [IntersectionCurve](geometrie.md#intersectioncurve), deren Ast so weit verfolgt wird, wie jemand die Kurve auswertet (siehe [Fortsetzung](geometrie.md#fortsetzung)). Ein solcher Wert ist eine Kette von Gliedern: Das erste wird aus dem Objekt gebaut, jedes weitere nur aus seinem Vorgänger. Damit hängt jedes Glied nur von der Definition ab, nicht davon, wer wann wie weit gefragt hat, und beide Bedingungen oben gelten für jedes Glied.

```
class ChainCache<T>
  # Thread-sicher: Jedes Glied wird höchstens einmal gebaut, Glieder werden nur angehängt, nie geändert.

  def get(usize k, Fn(&T?) -> T? build) -> &T?
    # Glied k, mit allen fehlenden Gliedern davor. build bekommt den Vorgänger (leer beim ersten Glied) und liefert das nächste,
    # oder nichts, wenn die Kette dort endet. Leer, wenn die Kette vor k endet.
  end
end
```

Verworfen: **ein `Cache`, der beim Wachsen neu gebaut wird.** Ein Fit über die längere Führung hätte auch im alten Bereich andere Bits, und was ein Punkt ist, hinge davon ab, wie weit jemand vorher ausgewertet hat.

## Offene Fragen

- In welchem Modul `Cache` liegt. Er wird schon von der Geometrie gebraucht, muss also in der Numerik oder darunter liegen, hat aber nichts mit Numerik zu tun.
- Ob Caches gespeichert oder beim Laden neu gebaut werden. Dank Determinismus geht beides.
