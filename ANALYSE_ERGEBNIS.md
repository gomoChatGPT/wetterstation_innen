# Analyse des Datenverlusts (Trend/Min-Max/Grafik startet neu)

## Kurzfazit
Das Verhalten passt sehr stark zu **sporadischen Neustarts + unvollständiger Persistenz**. Der kritischste Punkt ist die aktuelle `safeWrite`-Strategie: Die Zieldatei wird vor dem Rename gelöscht. Wenn in diesem Fenster etwas schiefgeht (Rename-Fehler, Brownout, Reset), ist die Historie/Stats-Datei weg und das System startet bei `0`.

## 1) Hauptursache: `safeWrite` ist nicht wirklich atomar
Aktuell ist die Reihenfolge:
1. Temp-Datei schreiben
2. **Alte Zieldatei löschen**
3. Temp nach Ziel `rename`

Problem: Zwischen (2) und (3) gibt es ein Verlustfenster. Fällt das Gerät dort aus, existiert die Ziel-Datei nicht mehr. Beim nächsten Boot laden `loadHistoryFromFS()`/`loadStatsFromFS()` dann nichts -> Graph startet von vorne, Min/Max neu.

### Robuste Variante
- `target -> .bak` umbenennen
- `temp -> target` umbenennen
- bei Erfolg `.bak` löschen
- bei Fehler `bak -> target` zurückrollen

Damit existiert immer mindestens eine gültige Kopie.

## 2) Zweite relevante Ursache: seltenes Persistieren von Min/Max
`updateStatsFromCurrent()` läuft alle 2s, aber `saveStatsToFS()` nur im 15-Minuten-Takt in `saveHistoryTick()`.

Folge: Bei einem Neustart gehen bis zu 15 Minuten Min/Max-Entwicklung verloren. Das wirkt oft wie „Min/Max springt zurück“.

### Empfehlung
- Stats häufiger speichern (z. B. jede Minute) **oder**
- Save sofort triggern, wenn ein neues Min/Max erkannt wurde (mit Debounce/Rate-Limit).

## 3) Dritte Ursache: viele `String`-Allokationen (Heap-Fragmentierung -> Reboots)
Der Sketch nutzt intensiv dynamische `String`-Objekte:
- globale `String timeHistory[96]`
- große HTML/JS-Concats pro Request
- wiederholte String-Builds bei Save/JSON

Auf ESP32 kann das über lange Laufzeit Heap fragmentieren. Das führt nicht immer sofort zum Crash, aber typischerweise genau zu „läuft erst, startet später neu“.

### Empfehlung
- Wo möglich feste C-Buffer (`char[]`, `snprintf`) nutzen.
- `timeHistory` als `char[96][6]` (`HH:MM\0`) statt `String`.
- HTML als `PROGMEM`-Blöcke + kleine Platzhalter.

## 4) Warum Forecast/Tendenz ebenfalls „neu sammelt"
Die Prognose benötigt `dataCount >= 12` (3h bei 15-min Punkten). Wenn History nach Neustart leer ist (Datei weg/korrupt/nicht ladbar), fällt `dataCount` wieder auf 0, daher erneut „Sammle Daten…“.

## 5) Konkrete Maßnahmen (priorisiert)
1. **`safeWrite` auf Backup-Transaktion umbauen** (höchste Priorität).
2. **Boot-Grund loggen** (ESP Reset Reason) und Boot-Counter persistent speichern.
3. **Stats häufiger persistieren** (oder eventbasiert bei neuem Min/Max).
4. Optional: String-Last reduzieren, um Reboots langfristig zu minimieren.

## 6) Minimaler Fix für `safeWrite` (Schema)
```cpp
// Pseudocode
write(temp)
if exists(target): rename(target, bak)
if rename(temp, target) == false:
    if exists(bak): rename(bak, target)
    remove(temp)
    return false
remove(bak)
return true
```

## 7) Prüfpunkte zur Verifikation nach Fix
- 24h Laufzeit mit aktivem Webzugriff: keine Reboots/kein Datenverlust.
- Erzwungener Reset während Save: nach Neustart sind History/Stats weiterhin vorhanden.
- Mehrere Save-Zyklen: Dateigröße plausibel, Parsing beim Boot stabil.
