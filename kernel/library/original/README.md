# CADFS: ursprüngliche Modelle

Dieses Audit verwendet die ursprünglichen Kreisrichtungen aus den Sketch-Metadaten und die ursprünglichen STEP-Dateien. Es ist ein eigener Vergleich neben dem aufbereiteten Audit im übergeordneten Verzeichnis. Beide verwenden dieselbe Dataset-Revision und dieselben 10.000 IDs. Die verschiedenen Referenzen werden nicht gegeneinander ausgetauscht, um einen Treffer zu erhalten.

```sh
# Im Verzeichnis kernel/:
target/release/pm-testing library verify --data /home/user/data/cadfs --manifest library/original/manifest.toml
target/release/pm-testing library run --data /home/user/data/cadfs --manifest library/original/manifest.toml --limit 10000 --jobs 16
```

Die Aufbereitung hat teilweise die Bedeutung von Queries verändert: Ein Kreis wird ohne ursprüngliche Richtung rekonstruiert, sein alter Query-Sense aber beibehalten. Bei `00693364` hat die aufbereitete STEP-Datei nur ein Loch; das ursprüngliche Modell hat zwei. Die Wiederherstellung der Richtungen baut die ursprüngliche Geometrie korrekt. Fehlende und widersprüchliche Richtungen werden nicht anhand von Entity-Namen, Suffixen oder der gewünschten Boolean-Operation geraten; die betroffene Query wird sauber abgelehnt.

Auch bei übereinanderliegenden Sketch-Entities haben die aufbereiteten Referenzen teilweise eine andere Region-Auswahl. Jede Quelle einer gemeinsamen Boundary kann diese benennen; die repräsentative Kurve des Arrangements ist keine Auswahlinformation. Die allgemeine Korrektur dieser Zuordnung macht 58 zusätzliche Modelle im ursprünglichen Audit korrekt, darunter die geschlossene Platte von `00036976`. Drei bisher korrekte Modelle werden jetzt wegen mehrdeutiger Imprint-Queries abgelehnt. Der Rückgang von 64 korrekten Modellen im aufbereiteten Audit wird gesondert ausgewiesen: Bei 52 bestätigt die ursprüngliche Referenz die korrigierte Geometrie, die übrigen bleiben offen oder werden abgelehnt. Einzelheiten stehen in der [Analyse](../analysis-2026-11-04.md).

Andere Unterschiede bleiben sichtbar: Die ursprünglichen STEP-Dateien enthalten zusätzliche vom Import nicht unterstützte Darstellungen; außerdem entsprechen aufbereitete Programme nicht durchgehend den ursprünglichen Modellen. Auch die Fillet-Corner-Ergänzung kann eine andere Geometrie als eine historische Referenz erzeugen: Die acht sphärischen Ecken des vollständig verrundeten Würfels sind unabhängig von der Referenz analytisch und über alle 924 Aufteilungen in zwei Gruppen zu sechs Kanten geprüft. Beispielsweise enthält die ursprüngliche Referenz von `00277926` noch die scharfen Mitres, während die aufbereitete Referenz mit den acht runden Ecken übereinstimmt.

[report.md](report.md) und [results/](results/) dokumentieren die Ergebnisse dieses Audits. Die Zahl der `Correct` ist wegen anderer Eingangsdaten und Referenzen nicht direkt mit dem aufbereiteten Audit vergleichbar.
