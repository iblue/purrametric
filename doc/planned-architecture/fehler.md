# Fehler

Dieses Dokument legt fest, wie der Kernel scheitert: welche zwei Arten von Fehlern es gibt, was die Anwendung zurückbekommt, wo ein Bug im Kernel gefangen wird und was dabei aufgezeichnet wird. Am Ende steht das Verzeichnis aller Fehler, die der Kernel zurückgeben kann. Name im Code: Modul `Errors`, ganz unten neben [Cache](cache.md) und [Arena](arena.md), weil jede Schicht abbrechen kann und die Grenze nichts von Features wissen muss.

Anforderungen:

- **Ein Feature schlägt ganz oder gar nicht fehl**, auch bei einem Bug im Kernel. Der Zustand vor dem Feature bleibt erhalten, die Anwendung läuft weiter und kann speichern.
- **Alles, was die UI braucht, kommt zurück:** was fehlgeschlagen ist, in welchem Feature und welcher Operation, an welchen Objekten und an welcher Stelle im Raum, und warum, mit den beteiligten Zahlen. Das darf über das hinausgehen, was Kernel liefern.
- **Keine Texte.** Ein Fehler ist ein Wert mit Daten. Welcher Text dem Anwender gezeigt wird, entscheidet die UI. Dafür steht jeder Fehler mit seiner Bedeutung im [Verzeichnis](#verzeichnis). Nur die Reproduktionsdatei für Entwickler enthält Text.
- **Ein Bug wird reproduzierbar aufgezeichnet**, mit allem, was ein Entwickler braucht, um ihn an seinem Rechner nachzustellen.

## Zwei Arten

| | Ungültige Operation (Scheitern) | Kernel-Bug |
|---|---|---|
| Ursache | Die Geometrie kann es nicht (Offset zu stark gekrümmt, Sketch nicht lösbar), die Eingabe passt nicht (Regions aus zwei Sketches), eine Referenz ist verloren, eine Toleranz überschritte die Obergrenze, ein Aufruf der API verletzt ihren Vertrag | Eine Invariante ist verletzt, eine ID zeigt auf einen leeren Platz, ein Face hat keinen Namen, zwei Objekte haben denselben Namen |
| Wer kann sie beheben | der Anwender (Maß ändern, Referenz neu wählen) oder der Entwickler der Anwendung (Aufruf korrigieren) | nur der Entwickler des Kernels |
| Form im Code | `Result<T, E>`, Teil der Signatur und des Vertrags | nie Teil einer Signatur. `Bug.raise` bricht ab, und nur die [Grenze](#die-grenze) fängt den Abbruch. |
| Was die Anwendung sieht | `FeatureError` mit der Variante des Scheiterns und ihren Daten | `FeatureError.Internal` mit einem `BugReport`, dazu eine [Reproduktionsdatei](#die-reproduktionsdatei) |

Zwei Regeln an der Trennlinie:

- **Ein Scheitern, das die aufrufende Schicht nach ihren eigenen Invarianten ausschließt, ist dort ein Bug.** `extrude!` meldet `Unnamed`, wenn der Callback für ein Face keinen Namen liefert. Für die Operation ist das ein Scheitern ihres Aufrufs; sie weiß nicht, wer sie ruft. Für das Feature Extrude, dessen eigener Callback das war, ist es ein Bug, und es ruft `Bug.raise(ImpossibleFailure)`. Im [Verzeichnis](#verzeichnis) steht bei jedem Scheitern, ob es über ein Feature erreichbar ist.
- **Innerhalb des Kernels fängt niemand einen Bug.** Eine Operation, die einen Abbruch „behandelt“ und weiterrechnet, versteckt ihn. Gefangen wird nur an der Grenze.

## Was zurückkommt

Ein Fehler beantwortet vier Fragen:

| Frage | Antwort | Wo im Wert |
|---|---|---|
| Was | die Variante des Fehlers | `FeatureError` und die Enums darin |
| Wann | welches Feature, welche Operation darin | `FeatureFailure.feature`, `OperationFailure.operation` |
| Wo | die beteiligten Objekte als Namen, die Stelle im Raum | `objects[]`, `position` |
| Warum | die Zahlen, aus denen die Entscheidung fiel, z. B. Höhe und Mindestgröße, Krümmung und Abstand | die Daten der Variante |

Objekte werden als [Namen](naming.md#namen) zurückgegeben, nicht als IDs (siehe [IDs bleiben im Kernel](topologie.md#zugriff)). Namen überdauern das Feature, und die UI löst sie im Zustand vor dem Feature auf (`State.candidates`), um die Objekte zu markieren. Eine Operation kennt keine Namen ihrer Eingabe im Sinne des Features; sie liefert ihren Fehler mit IDs bzw. Indizes ihrer Eingabe, und das Feature übersetzt sie, weil nur es weiß, woraus es die Eingabe gebaut hat. Objekte in Zwischenergebnissen, die in keinem Zustand liegen (z. B. das Sheet in Extrude), werden über ihre Namen übersetzt, soweit sie welche tragen (die Edges des Sheets heißen nach den Sketch-Entities).

```
class FeatureFailure
  usize feature                # Wann: Index des fehlgeschlagenen Features in Part.features
  Name feature_name            # z. B. Extrude 3
  FeatureError error
end

enum FeatureError
  Parameter(ParameterError error)                # Die Parameter des Features passen nicht zusammen oder zum Modell
  Reference(usize index, ReferenceError error)   # Referenz Nummer index ließ sich nicht auflösen
  Operation(OperationFailure failure)            # Eine Operation ist gescheitert
  Sketch(SketchError error)                      # Das Sketch-Feature konnte seinen Sketch nicht lösen oder seine Regions nicht bilden,
                                                 # oder ein Feature konnte aus den gewählten Regions keine Profile bilden
  Check(CheckFailure failure)                    # Das Ergebnis hat die Mindestgröße nicht eingehalten
  Internal(BugReport report)                     # Ein Bug im Kernel, an der Grenze gefangen
end

class OperationFailure
  OperationKind operation      # Wann: welche Operation des Features
  OperationError error         # Warum: der Fehler der Operation mit seinen Daten
  Name objects[]               # Wo: beteiligte Objekte, vom Feature aus den IDs der Operation übersetzt. Leer, wenn die Operation keine nennt.
  Vec3? position               # Wo im Raum, wenn das Scheitern eine Stelle hat, z. B. der Punkt, an dem ein Schnitt scheitert
end

enum OperationKind
  PlanarSheet
  Extrude
  Boolean
  Blend
  # Wächst mit den Operationen
end

enum OperationError
  Profile(ProfileError error)
  Sweep(SweepError error)
  Offset(OffsetError error)
  Blend(BlendError error)
  Boolean(BooleanError error)
  # Wächst mit den Operationen
end

class CheckFailure
  Name body                    # Welcher Body des Ergebnisses
  CheckError errors[]          # Alle Verstöße, nicht nur der erste, damit die UI alle Stellen markieren kann
end

class BugReport
  BugId id                     # Nummer, unter der der BugSink die Reproduktionsdatei abgelegt hat
  String version               # Version des Kernels, z. B. der Git-Hash des Builds
  BugKind kind                 # Was
  Module module                # Wo im Kernel
  usize feature                # Wann: Index des Features
  OperationKind? operation     # Wann: die Operation, die gerade lief, falls eine lief
  Name objects[]               # Wo: Objekte, die die Stelle des Abbruchs mitgegeben hat, oft leer
end

value class BugId
  u64 number
end
```

`ParameterError`, `ReferenceError`, `ProfileError`, `SweepError`, `OffsetError`, `BlendError`, `CheckError`, `BugKind` und `Module` stehen im [Verzeichnis](#verzeichnis). `FeatureFailure`, `FeatureError`, `OperationFailure` und `CheckFailure` gehören zur Schicht Features, `BugReport`, `BugKind`, `Module` und `BugId` zum Modul `Errors`, `OperationKind` und `OperationError` zu den Operationen.

## Die Grenze

```
class Bug
  def raise(BugKind kind, Module module, Name objects[], String detail)
    # Bricht ab und kehrt nicht zurück. Nur guard fängt den Abbruch. detail ist für die Reproduktionsdatei, nie für die UI.
    # In Rust ein panic! mit BugPayload als Nutzlast; in C++ eine Exception.
  end

  def guard(Fn() -> T call) -> Result<T, BugPayload>
    # Führt call aus. Bricht call ab (Bug.raise oder ein Abbruch der Sprache wie ein Index außerhalb eines Arrays),
    # fängt guard ihn und gibt die Nutzlast zurück; ein Abbruch ohne BugPayload wird zu BugKind.Unspecified mit dem,
    # was die Sprache liefert (Meldung, Stack). In Rust catch_unwind; Threads einer parallelen Phase geben den Abbruch beim Join weiter.
  end
end

class BugPayload
  BugKind kind
  Module module
  Name objects[]
  String detail                # Modul, Stelle, Stack. Nur für Entwickler.
end
```

Die Grenze liegt am Feature. `Part.regenerate!` und `Part.preview` legen `Bug.guard` um jedes Feature. Kommt ein `BugPayload` zurück, passiert in dieser Reihenfolge:

1. **Reproduktionsdatei schreiben**, zuerst, bevor irgendetwas anderes schiefgehen kann (siehe unten). Der `BugSink` gibt die `BugId` zurück.
2. **Verwerfen.** Die halb gebaute Version wird freigegeben. Zurückzurollen gibt es nichts: Das Feature hat auf einem Klon der World gearbeitet, und der Eingangszustand wurde nie geschrieben (siehe [Zugriff](topologie.md#zugriff)), also ist er unversehrt, egal wo der Abbruch war. Es gibt keinen globalen Zustand, der inkonsistent zurückbleiben könnte. Der Zähler der Familie ist weitergezählt, das ist harmlos. Ein [Cache](cache.md), dessen Bau abbrach, ist leer und wird beim nächsten Zugriff neu gebaut.
3. **Cache der Zustände:** `states[from .. feature]` sind neu und gültig, `states[feature ..]` werden geleert, weil sie von einer früheren Regenerierung stammen. `Part.features` bleibt unverändert, die Anwendung kann speichern.
4. **Melden:** `FeatureFailure(feature, name, Internal(report))`. Die UI zeigt das Feature, die Operation und die Objekte wie bei jedem Scheitern, dazu die `BugId`.

Ein Scheitern läuft genauso, nur ohne Schritt 1, und das Feature liefert die Variante selbst zurück.

**Operationen von außen** gibt es nicht: Operationen und Topologie sind intern (siehe [IDs bleiben im Kernel](topologie.md#zugriff)), die Grenze am Feature ist die einzige im Kernel. Den Sketch bearbeitet die Anwendung direkt, siehe unten.

**Der Sketch im Frontend.** WebAssembly kennt kein Unwinding, ein Abbruch beendet das Modul (Trap). Dort fängt die Anwendung den Trap außerhalb des Moduls, legt das Modul neu an und schreibt Sketch und Aufruf als Reproduktionsdatei. Der letzte Sketch ist unversehrt, weil jede Operation einen neuen Sketch liefert und den alten nicht anfasst (siehe [Bearbeiten](sketch.md#bearbeiten)).

**Debug-Build.** Für die Fehlersuche kann die Grenze so eingestellt werden, dass sie nicht fängt, sondern der Abbruch an seiner Stelle stehen bleibt, z. B. im Debugger. Standard ist überall fangen und melden.

## Die Reproduktionsdatei

Weil der Kernel deterministisch rechnet (siehe [Determinismus](numerik.md#determinismus)) und ein Zustand ein unveränderlicher Wert ist, genügen wenige Dinge, um einen Bug auf jedem Rechner bitgenau nachzustellen:

| Inhalt | Wozu |
|---|---|
| Version des Kernels | denselben Build nehmen |
| Das Bauteil: die Feature-Liste mit Parametern und Referenzen | das Modell von vorn aufbauen |
| Der Zustand vor dem fehlgeschlagenen Feature | nur dieses Feature laufen lassen, ohne alles davor; und ein Bug in einem früheren Feature verdeckt den gesuchten nicht |
| Index des Features | wissen, welches |
| `BugPayload` mit `detail` | Stelle des Abbruchs, Stack, Meldung |

Gespeichert wird im eigenen Dateiformat (offen, siehe [Offene Fragen im Schichtenmodell](schichtenmodell.md#offene-fragen)), Namen als Knotentabelle wie unter [Speicherung in der Datei](naming.md#speicherung-in-der-datei).

Einen [Trace](trace.md) enthält die Datei nicht: Weil der Kernel deterministisch rechnet, entsteht er beim Nachstellen mit der Stufe `Full` genau so, wie er beim Anwender entstanden wäre. Nach dem Beheben wird die Datei zum Regressionstest (siehe [Part-Tests](testen.md#part-tests)).

```
trait BugSink
  # Von der Anwendung beim Anlegen des Bauteils gesetzt (Part.sink). Schreibt eine Reproduktionsdatei und gibt ihre Nummer zurück.
  # Der Kernel liefert eine Implementierung, die in ein Verzeichnis schreibt, eine Datei pro Bug, benannt nach Nummer und Zeit.
  # Eine Anwendung kann stattdessen hochladen oder sammeln.
  def write!(BugFile file) -> BugId
end

class BugFile
  String version
  Feature features[]           # Part.features
  usize feature
  State input                  # Zustand vor dem Feature
  BugPayload payload
end
```

Warum ein Trait statt eines Pfads: Der Kernel ist eine Bibliothek und weiß nicht, ob er auf einem Desktop, einem Server oder im Browser läuft. Wohin die Datei geht, entscheidet die Anwendung. Dass sie geschrieben wird, entscheidet der Kernel.

## Verzeichnis

Alle Fehler, die der Kernel zurückgeben kann, mit ihrer Bedeutung. Jeder Eintrag ist Teil des Vertrags: Eine neue Variante wird hier eingetragen, bevor sie im Code steht. „Über Feature“ sagt, ob ein gültiges Feature den Fehler auslösen kann; wo nein, verletzt der Aufrufer den Vertrag der Operation, und das Feature behandelt ihn als Bug (`ImpossibleFailure`).

### Ungültige Operationen

Am Feature (Schicht Features):

| Fehler | Wann | Trägt | Was die UI damit tut |
|---|---|---|---|
| `ParameterError.RegionsFromDifferentSketches` | Extrude: Die aufgelösten Regions liegen in mehr als einem Sketch | `Name sketches[]` | Sketches nennen, Regions neu wählen lassen |
| `ParameterError.EndOnWrongSide` | Extrude mit `UpToVertex`: Der Vertex liegt nicht auf der Seite, in die extrudiert wird, oder in der Ebene | `Name vertex`, `f64 distance` (mit Vorzeichen, in Richtung der Seite) | Vertex markieren, Richtung umkehren anbieten |
| `ParameterError.LengthNotPositive` | Extrude: `Blind(length)` bzw. `Symmetric(length)` mit `length` ≤ 0; Fillet: `radius` ≤ 0 in einem Set | `f64 length` | Eingabe zurückweisen |
| `ParameterError.NotPlanarFace` | Sketch mit `OnFace`: Die Surface des Face ist keine Plane | `Name face` | Face markieren, ein ebenes wählen lassen |
| `ParameterError.EmptyScope` | Extrude mit `Add`, `Remove` oder `Intersect` ohne Referenz im Scope | – | Scope wählen lassen |
| `ParameterError.NotSolid` | Extrude mit Scope, Boolean: Ein aufgelöster Body ist ein Sheet, der Boolean verarbeitet nur Solids | `Name body` | Body markieren, abwählen lassen |
| `ParameterError.NoContact` | Extrude mit `Add`: Ein Werkzeug berührt keinen Body des Scope oder nur in einer Kante oder einem Punkt und bliebe ein eigener Body | `Name regions[]`: die Regions der Profile, deren Werkzeug getrennt bleibt | Regions markieren, Scope erweitern oder „neuer Body“ anbieten |
| `ParameterError.NothingRemoved` | Extrude mit `Remove`, Boolean `Subtract`: Kein Werkzeug teilt Volumen mit einem Ziel (`BooleanResult.overlaps`), z. B. weil die Richtung vom Teil weg zeigt | – | Hinweis zeigen, Richtung umkehren anbieten |
| `ParameterError.NoOverlap` | Extrude mit `Intersect`: Ein Body des Scope hat kein gemeinsames Volumen mit der Extrusion und würde gelöscht; Boolean `Intersect`: Die Bodies haben kein gemeinsames Volumen | `Name bodies[]` | Bodies markieren |
| `ParameterError.TooFewBodies` | Boolean: `Unite` oder `Intersect` mit weniger als zwei Bodies, `Subtract` ohne Ziel oder ohne Werkzeug | `usize count`: Anzahl der aufgelösten Bodies der zu kurzen Liste | Weitere Bodies wählen lassen |
| `ParameterError.BodyInBothRoles` | Boolean `Subtract`: Ein Body ist Ziel und Werkzeug | `Name body` | Body markieren, aus einer Liste entfernen lassen |
| `ParameterError.NothingMerged` | Boolean `Unite`: Kein Body berührt einen anderen, es wurde nichts vereinigt | `Name bodies[]` | Bodies markieren |
| `ParameterError.EdgeInTwoSets` | Fillet: Eine Edge kommt in zwei Sets mit verschiedenen Radien vor, ausdrücklich oder über ein Face | `Name edge`, `usize sets[]`: die Indizes der Sets | Edge markieren, ein Set korrigieren lassen |
| `ParameterError.NothingToBlend` | Fillet: Keine Edge wurde verrundet, weil alle aus Face-Referenzen stammen und glatt oder Rand-Edges sind | – | Auswahl zurückweisen |
| `ReferenceError.Ambiguous` | `Reference.new`: Das gewählte Objekt trägt irgendwo im Namen einen Schlüssel mit `ambiguous`, es ließe sich nicht verlässlich wiederfinden | – | Auswahl zurückweisen, ein anderes Objekt wählen lassen |
| `ReferenceError.WrongKind` | Die Referenz hat eine andere Art, als das Feature an dieser Stelle braucht (Face statt Edge) | – | Objekt der richtigen Art wählen lassen |
| `ReferenceError.Lost` | Kein Objekt des Zustands entspricht der Referenz | – | Referenz als verloren zeigen, neu wählen lassen |
| `ReferenceError.Unclear` | Mindestens ein Kandidat ließ sich nicht verlässlich zuordnen (siehe [Abgleich](naming.md#abgleich)) | `Name candidates[]`: alle Treffer und alle unklaren | Kandidaten markieren, den gemeinten wählen lassen |
| `ReferenceError.NotSingle` | `Need One`, aber die Treffer haben verschiedene Geometrie | `Name hits[]` | Treffer markieren, einen wählen lassen |
| `ReorderError.DependsOn` | `Part.move!`: Das Feature stünde vor einem Feature, auf das es verweist | `Name feature` | Verschieben ablehnen, das Feature nennen |
| `CheckFailure` mit `CheckError.EdgeTooShort` | `deep_check`: Eine Edge des Ergebnisses ist kürzer als die [Mindestgröße](toleranzen.md#mindestgrosse-fur-features) | `Name edge`, `f64 length` | Edge markieren, Maß zeigen |
| `CheckFailure` mit `CheckError.FaceTooNarrow` | `deep_check`: Ein Face des Ergebnisses ist schmaler als die Mindestgröße. Die Breite ist die größte einbeschriebene Breite; ein Face, das an einem Vertex spitz zuläuft, ist nicht schmal (siehe [Prüfung](auswertung.md#prufung)) | `Name face`, `f64 width` | Face markieren |
| `CheckFailure` mit `CheckError.Waist` | `deep_check`: Zwei Edges eines Face, die keinen Vertex teilen, kommen sich näher als die Mindestgröße (Taille), z. B. der Blend über den Grat zweier Rohre mit fast gleichen Radien | `Name face`, `Name edges[]`, `f64 distance` | Face und Edges markieren, Maß zeigen |

`Reference`-Fehler gehören zu `FeatureError.Reference(index, …)`, `index` ist die Nummer der Referenz in `Feature.references`. Die Mindestgröße ist ein Scheitern und kein Bug, weil sie vom Modell abhängt: Ein Maß, das ein Face zu einem Streifen macht, muss der Anwender ändern.

Operationen (`FeatureError.Operation`, Fehler der Operation in `OperationFailure.error`):

| Fehler | Wann | Trägt | Über Feature | Was die UI damit tut |
|---|---|---|---|---|
| `ProfileError.GapAtCorner` | `planar_sheet!`: Ende oder Anfang eines Segments liegt weiter als die lineare Auflösung von seiner Ecke | `usize loop`, `usize corner` | nein, ein gelöster Sketch erfüllt die Bedingung | – |
| `SweepError.NotPlanarSheet` | `extrude!`: Das Profil ist kein Sheet aus genau einem Face auf einer Plane | – | nein | – |
| `SweepError.TooShort` | `extrude!`: Die Höhe von `vector` über der Ebene liegt unter der Mindestgröße, weil die Länge zu klein ist oder `vector` fast in der Ebene liegt | `f64 height` | ja | Länge bzw. Richtung ändern lassen |
| `SweepError.Unnamed` | `extrude!`: Der Callback hat für ein Face keinen Namen geliefert | `SweepCell cell` | nein | – |
| `OffsetError.TooCurved` | Konstruktor von `OffsetSurface` bzw. `OffsetCurve`: 1 − distance·κ ≤ 0 an einer Stelle | `Vec2 uv` (bei Kurven u = t) | ja, sobald Thicken, Offset Face o. Ä. da sind | Stelle im Raum markieren (`position` aus `uv`), Abstand verkleinern lassen |
| `BlendError.LaminarEdge` | `blend!`: Die Edge hat nur eine Lane (Rand eines Sheets); nicht bei einer Kette mit `skip_unblendable`, dort wird die Edge übergangen | `EdgeId edge` | ja | Edge markieren, abwählen lassen |
| `BlendError.SlitEdge` | `blend!`: Beide Lanes der Edge liegen im selben Face (Schlitz), es gibt keine zwei Träger; nicht bei `skip_unblendable` | `EdgeId edge` | ja | Edge markieren, abwählen lassen |
| `BlendError.SmoothEdge` | `blend!`: Die Faces sind entlang der ganzen Edge tangential, nichts zu verrunden; nicht bei `skip_unblendable` | `EdgeId edge` | ja | Edge markieren, abwählen lassen |
| `BlendError.CannotRunOut` | `blend!`: Chamfer oder Conic an einer Edge, deren Öffnung bei t `Smooth` wird; die Fase hätte dort keine Tiefe, der Kegelschnitt einen Pol (siehe [Blend in der Geometrie](geometrie.md#blend)) | `EdgeId edge`, `f64 t` | ja | Stelle markieren, Circular anbieten |
| `BlendError.TooSmall` | `blend!`: Das Minimum eines Verlaufs liegt unter der Mindestgröße | `EdgeId edge` | ja | Radius bzw. Abstand vergrößern lassen |
| `BlendError.ChainConflict` | `blend!`: Zwei Ketten setzen sich am Vertex tangential ineinander fort, mit verschiedenen Querschnitten | `VertexId vertex` | ja | Vertex markieren, Querschnitte angleichen lassen |
| `BlendError.Consumed` | `blend!`, zweite Runde: Die Edge ist in der ersten Runde vollständig verschwunden | `EdgeId edge` | ja | Edge markieren, Reihenfolge oder Radien ändern lassen |
| `BlendError.TooBig` | `blend!`: Bei t gibt es keinen Querschnitt, weil die Kante enger gekrümmt ist als der Radius oder der Radius sich schneller ändert, als die Mitte wandert (`BlendSurfaceError.NoSection`), oder eine Kontaktkurve läuft rückwärts, weil ein Träger enger gekrümmt ist als der Radius | `EdgeId edge`, `f64 t` | ja | Stelle auf der Kante markieren, Radius verkleinern lassen |
| `BlendError.Overflow` | `blend!`: Die Kontaktkurve überquert die scharfe Kante `crossed`, und `overflow` erlaubt keine Auflösung | `EdgeId edge`, `EdgeId crossed` | ja | Beide Kanten markieren, Klippenkante oder Kerbe erlauben lassen |
| `BlendError.CannotExtend` | `blend!`: Eine Fläche oder Kurve müsste über das Ende ihres Bereichs hinaus wachsen, z. B. weil sich die Fortsetzung eines NURBS vorher faltet (siehe [Fortsetzung](geometrie.md#fortsetzung)) | `ExtendTarget what`, `DomainLimit why` | ja | Face bzw. Edge markieren, Radius verkleinern lassen |
| `BlendError.NoCap` | `blend!`: Am Ende der Kette kreuzt die Kontaktkurve innerhalb der Suchschranke keinen Loop des Trägers, die nächste Kante ist fast tangential | `VertexId vertex` | ja | Vertex markieren, Kante in die Kette aufnehmen lassen |
| `BlendError.CornerFailed` | `blend!`: Eckfläche mit Setback über der Länge einer Edge, oder [`CornerPatch.new`](geometrische-algorithmen.md#eckflache-eines-blends) scheitert: eine Normale mehr als `CORNER_MAX_TILT` gegen die Ebene der Ecke geneigt, Ring schneidet sich in der Projektion oder Fit konvergiert nicht | `VertexId vertex` | ja | Vertex markieren, Gehrung oder kleinere Radien anbieten |
| `BlendError.IntersectionFailed` | `blend!`, [C2](blend.md#c2-schnitte): Ein Schnitt eines Sheet-Stücks konvergiert nicht (`NotConverged`), eine Edge des Bodys liegt im Inneren eines Sheet-Stücks auf ihm (`Coincident`), oder zwei Flächen berühren sich entlang einer Kurve, die niemand kennt (`Tangential`) | `BlendCell sheet`, `SewPartner other`, `IntersectionError why` | ja | Blend-Fläche, Partner und Stelle markieren |
| `BlendError.ToleranceExceeded` | `blend!`, [C3](blend.md#c3-gruppen): Eine Gruppe zusammenfallender Punkte bräuchte eine Toleranz über der Obergrenze | `Vec3 position`, `f64 needed` | ja | Stelle markieren, Radius ändern lassen |
| `BlendError.BelowMinimumSize` | `blend!`, C3: Zwei Vertices des Bodys fallen in eine Gruppe, der Body hat ein Detail unter der Mindestgröße | `VertexId a`, `VertexId b` | ja | beide Vertices markieren |
| `BlendError.Unclosed` | `blend!`, [C5](blend.md#c5-neu-beranden): Für eine Lücke im Rand einer kreuzenden Fläche gibt es keinen oder mehr als einen Weg über die Schnitte mit dem Sheet, oder das Face wäre zugleich verloren und neu berandet | `FaceId face` | ja | Face markieren, Radius ändern lassen |
| `BlendError.Breakthrough` | `blend!`, C5 und [C6](blend.md#c6-sheet-stucke-auswahlen): Der Blend bricht in einen Teil des Rands eines Face ein, der nicht am Streifen liegt, z. B. in eine Bohrung dicht unter der Kante | `FaceId face` | ja | Face markieren, Radius verkleinern lassen |
| `BlendError.NotManifold` | `blend!`, C6: Nach der Auswahl der Sheet-Stücke hätten Edges eine oder drei Lanes | `Vec3 at[]` | ja | Stellen markieren |
| `BlendError.Touching` | `blend!`, C6: Ein bleibendes Sheet-Stück berührt ein bleibendes Face ohne gemeinsame Edge | `FaceId face`, `BlendCell sheet` | ja | Face und Blend-Fläche markieren |
| `BlendError.Unnamed` | `blend!`: Der Callback hat für ein Face keinen Namen geliefert | `BlendCell cell` | nein | – |
| `BooleanError.OpenOperand` | `boolean!`: Ein Operand ist ein Solid mit offener Shell | `BodyId body` | ja, z. B. nach Delete Face | Body markieren |
| `BooleanError.ToleranceExceeded` | Phase 4 des [Booleans](boolean.md#4-gruppieren): Eine Gruppe zusammenfallender Punkte bräuchte eine Toleranz über der Obergrenze | `Vec3 position`, `f64 needed` | ja | Stelle markieren, Geometrie ändern lassen |
| `BooleanError.BelowMinimumSize` | Phase 4 des [Booleans](boolean.md#4-gruppieren): Zwei Vertices desselben Operanden fallen in eine Gruppe, der Operand hat ein Detail unter der Mindestgröße | `VertexId a`, `VertexId b` | ja | beide Vertices markieren |
| `BooleanError.NotManifold` | Phase 7 des [Booleans](boolean.md#7-zusammenbauen): Das Ergebnis hätte Edges mit mehr als zwei Lanes im selben Body, z. B. zwei Teile, die sich in einer Kante berühren und auch anderswo verbunden sind | `EdgeId edges[]` | ja | Stellen markieren |
| `BooleanError.Touching` | Phase 7 des [Booleans](boolean.md#7-zusammenbauen): Zwei Faces desselben Bodys berühren sich im Ergebnis ohne gemeinsame Edge, z. B. ein Hohlraum, der die Außenhaut tangential berührt | `FaceId a`, `FaceId b` | ja | beide Faces markieren |
| `BooleanError.IntersectionFailed` | Ein Schnitt eines Kandidatenpaars konvergiert nicht (`NotConverged`), zwei Surfaces liegen ohne Edges am Rand aufeinander (`Coincident`), oder sie berühren sich entlang einer Kurve, die niemand kennt (`Tangential`) | `CandidatePair pair`, `IntersectionError why` | ja | beide Objekte und die Stelle markieren |

Sketch (`SketchError`, zurückgegeben von jeder Methode unter [Bearbeiten](sketch.md#bearbeiten) und von `regions` und `profiles`; als `FeatureError.Sketch` kommen über das Sketch-Feature `NotConverged`, `Overconstrained` und die Fehler von `regions` an, über Extrude und die anderen Features mit Profilen die von `profiles`, der Rest beim Bearbeiten in der UI):

| Fehler | Wann | Trägt | Was die UI damit tut |
|---|---|---|---|
| `Overconstrained` | Redundante Constraints, deren Residuum nicht verschwindet, widersprechen den anderen (siehe [Analyse](sketch.md#analyse)) | `Name conflicting[]` | Constraints markieren, einen entfernen lassen |
| `NotConverged` | Der Solver hat keine Lösung gefunden | `Name? worst`: der Constraint mit dem größten Residuum am Ende | Constraint markieren |
| `Unknown` | Ein Name bezeichnet kein Objekt dieses Sketches | `Name name` | Eingabe zurückweisen; ein Fehler der Anwendung |
| `WrongEntityKind` | Die Entity hat nicht die Art, die der Constraint bzw. die Operation braucht, z. B. ein Kreis bei `Parallel` | `Name entity` | Eingabe zurückweisen |
| `Degenerate` | Die Operation machte eine Entity entartet, z. B. `merge_points` mit beiden Enden einer Linie; bei `regions` ergibt eine Entity in der gelösten Lage keine gültige Curve (Länge oder Radius unter der linearen Auflösung, Spline mit Spitze) | `Name entity` | Operation ablehnen bzw. Entity markieren |
| `NotOnEntity` | `split`: Der Punkt liegt nicht auf der Entity | `Name point`, `Name entity` | Punkt zurückweisen |
| `NoIntersection` | `trim` bzw. `extend`: kein Schnittpunkt mit einer anderen Entity bzw. mit `target` | `Name entity` | Operation ablehnen |
| `PlanarOnly` | `regions` bzw. `profiles` auf einem räumlichen Sketch | – | Funktion nicht anbieten |
| `IntersectionFailed` | `regions`: Der Schnitt zweier Entities konvergiert nicht, oder sie berühren sich an einem Knoten bis zur zweiten Ordnung, ohne als aufliegend erkannt zu sein (siehe [Regions](sketch.md#regions)) | `Name a`, `Name b` | beide Entities markieren |
| `Crowded` | `regions`: End- und Schnittpunkte liegen so dicht beieinander, dass sie weder ein Punkt noch getrennt sind | `Name entities[]` | Entities markieren, Punkte zusammenlegen oder trennen lassen |
| `BelowMinimumSize` | `profiles`: Ein Stück des Rands eines Profils ist kürzer als die [Mindestgröße](toleranzen.md#mindestgrosse-fur-features), z. B. weil sich zwei Linien knapp neben einem Endpunkt schneiden | `Name entities[]` | Entities markieren |
| `SpatialOnly` | Ein Constraint, der nur räumlich gilt (`AlongZLine`, `AlongZPoints`, `ZDistance`), in einem ebenen Sketch | `Name constraint` | Constraint nicht anbieten |
| `InvalidSpline` | `add_entity`: Grad, Knoten oder Gewichte einer Spline verletzen die [Invarianten der NURBS](nurbs.md#invarianten), z. B. ein Knoten mit Krümmungssprung | `NurbsError error` | Eingabe zurückweisen; die UI bietet nur gültige Knoten an |

### Kernel-Bugs

Alle kommen als `FeatureError.Internal(BugReport)` mit `BugReport.kind`:

| `BugKind` | Wann | Trägt | Modul, das ihn auslöst |
|---|---|---|---|
| `InvalidId` | `get`, `get_mut!` oder `remove!` auf einen leeren Platz: gelöscht, in einer anderen Version vergeben oder nie vergeben (siehe [Arena](arena.md#klasse)) | – | Arena |
| `LocalInvariant` | Eine Methode des Bodys trifft eine verletzte lokale Invariante an, z. B. eine Edge, die eine dritte Lane bekäme, oder ein Loop, dessen Lanes nicht aneinander anschließen (siehe [Invarianten](topologie.md#invarianten)) | `Name objects[]` der beteiligten Objekte, soweit sie Namen haben | Topology |
| `Check(CheckError)` | `check_topology` oder `check_geometry` am Ende eines Features findet einen Verstoß, siehe Tabelle unten | der `CheckError` | Analysis |
| `Unnamed` | Ein Face, eine Edge oder ein Vertex ohne Namen am Ende eines Features (siehe [Benennen](naming.md#prufung)) | `Name objects[]`: die Faces daran, falls hilfreich | Features |
| `DuplicateName` | Zwei Objekte eines Zustands tragen denselben Namen | `Name objects[]`: der Name | Features |
| `ImpossibleFailure(OperationError)` | Eine Operation meldet ein Scheitern, das das aufrufende Feature nach seinen Invarianten ausschließt (im Verzeichnis „über Feature: nein“) | das Scheitern | Features |
| `Unspecified` | Abbruch ohne `BugPayload`: Index außerhalb eines Arrays, Division durch 0, `expect` in einer unteren Schicht | – | jedes |

`CheckError`, die Bugs sind (alle außer `EdgeTooShort`, `FaceTooNarrow` und `Waist`):

| `CheckError` | Was verletzt ist | Trägt |
|---|---|---|
| `EdgeLanes` | Eine Edge hat 0 oder mehr als 2 Lanes | `Name edge`, `usize count` |
| `SameDirection` | Beide Lanes einer Edge sind `Along` oder beide `Against` | `Name edge` |
| `VertexWithoutEdges` | Ein Vertex ohne Edge | `Name vertex` |
| `OpenShell` | Eine Shell eines Solids ist offen | `Name faces[]` der Faces mit Rand-Edges |
| `EulerPoincare` | `check_topology`: Für eine Shell ist χ′ ungerade oder größer als 2 + 2 T; `deep_check`: `Shell.genus` ergibt kein G ≥ 0 (siehe [Euler-Poincaré](topologie.md#euler-poincare)) | `Name body`, `i64 characteristic` (χ′ bzw. die linke Seite der Formel), `usize doubly_periodic` (T) |
| `Unreachable` | Ein Objekt in einer Arena, das von keinem Body aus erreichbar ist (Fehler in einer Löschkaskade) | `TopologyKind kind`, `u32 index` |
| `Unnamed` | Ein Face, eine Edge oder ein Vertex ohne Namen | `TopologyKind kind`, `u32 index` |
| `BlendContact` | Ein Face mit `blend = Section` hat nicht genau zwei Kontakt-Edges, an denen die Nachbarn tangential anschließen (siehe [Blend-Faces](topologie.md#blend-faces)) | `Name face` |
| `EdgeOffTolerance` | `check_geometry`: Surface ∘ PCurve einer Lane weicht beim selben Parameter weiter als `tol` von der Curve ab | `Name edge`, `f64 deviation`, `f64 tol` |
| `VertexOffTolerance` | `check_geometry`: Der Point eines Vertex liegt weiter als `tol` vom Ende einer seiner Curves | `Name vertex`, `f64 deviation`, `f64 tol` |

Eine offene Shell nach einem Boolean auf schwieriger Geometrie ist ein Bug und kein Scheitern: Der Kernel hat einen gültigen Solid versprochen. Eine Operation, die geometrisch nicht weiterkommt, muss das selbst erkennen und mit einem eigenen Scheitern zurückkehren; `check_topology` ist das Sicherheitsnetz dahinter. Welche Prüfungen wann laufen, steht unter [Prüfung](schichtenmodell.md#prufung).

```
enum Module
  # Von oben nach unten wie im Schichtenmodell
  Features
  Operations
  Analysis
  FaceAlgorithms
  OrientedGeometry
  Topology
  Sketch
  GeometricAlgorithms
  Geometry
  Numerics
  Naming
  Arena
end

enum TopologyKind
  Body
  Shell
  Face
  Loop
  Lane
  Edge
  Vertex
end
```

### Intern

Fehler, die nie an die Grenze kommen, weil die aufrufende Schicht sie behandelt oder in ihr eigenes Scheitern übersetzt:

| Fehler | Wann | Wird zu |
|---|---|---|
| `SolveError.NotConverged` | Newton, Gauß-Newton, Quadratur: Höchstzahl der Schritte erreicht oder kein Schritt verbessert mehr | beim Sketch `SketchError.NotConverged`; bei geometrischen Algorithmen ein neuer Startwert oder das Scheitern der Operation |
| `SolveError.Singular` | Jacobi-Matrix bzw. Gleichungssystem singulär | ebenso |
| `BlendSurfaceError.NoSection` | Konstruktor von `BlendSurface`: Bei t gibt es keinen Querschnitt, der beide Träger berührt (siehe [Blend in der Geometrie](geometrie.md#blend)) | `BlendError.TooBig(edge, t)` |
| `NurbsError` | Konstruktor von `KnotVector`, `NurbsCurve`, `NurbsCurve2` oder `NurbsSurface`: eine [Invariante der NURBS](nurbs.md#invarianten) verletzt | beim Sketch `SketchError.InvalidSpline` bzw. `Degenerate` (`Singular` nach dem Lösen); bei einem Fit nur `Singular` möglich, das Scheitern des Fits und damit des prozeduralen Typs, der ihn baut; alle anderen Varianten schließt die Bauart der Fits aus und sind dort ein Bug |

## Verworfene Alternativen

- **Abbruch des Prozesses bei einem Bug** („bricht sofort ab“): richtig im Instinkt, weil ein Bug nicht still weiterrechnen darf, aber in einer Bibliothek verliert der Anwender seine Arbeit seit dem letzten Speichern. Der Abbruch bleibt, nur wird er an der Grenze gefangen.
- **Alles als `Result`, auch Bugs:** Jedes `get` lieferte ein `Result`, jede Zeile trüge ein `?`, und ein ignoriertes `Result` liefe still weiter, genau das, was der Abbruch verhindert.
- **Texte im Fehler:** Die UI entscheidet über Sprache und Wortwahl, und derselbe Fehler soll in jeder Anwendung gleich erkennbar sein. Text nur in der Reproduktionsdatei.
- **Ein Pfad statt eines `BugSink`:** Der Kernel weiß nicht, wo er läuft.

## Offene Fragen

- Das Dateiformat der Reproduktionsdatei ist das eigene Dateiformat, das noch nicht festgelegt ist.
- Ob die übrigen Threads einer parallelen Phase abgebrochen werden, wenn einer abbricht, oder ihre Plätze zu Ende rechnen. Für die Richtigkeit ist es egal, weil das Ergebnis verworfen wird.
- Ob das Sketch-Modul die Grenze für die Anwendung selbst anbietet (jede Methode unter Bearbeiten in `Bug.guard`), oder ob das die Anwendung tut.
- `OperationKind`, `OperationError` und `CheckError` wachsen mit den Operationen und Prüfungen. Jede neue Variante kommt zuerst ins Verzeichnis.
