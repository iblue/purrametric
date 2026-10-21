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

## Offene Fragen

- In welchem Modul `Cache` liegt. Er wird schon von der Geometrie gebraucht, muss also in der Numerik oder darunter liegen, hat aber nichts mit Numerik zu tun.
- Ob Caches gespeichert oder beim Laden neu gebaut werden. Dank Determinismus geht beides.
