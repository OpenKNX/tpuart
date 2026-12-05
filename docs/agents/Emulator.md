# Emulator.md - Chip-Emulator: gemeinsamer Kern

Teil von `AGENTS.md`. Die chipspezifischen Tabellen stehen in `docs/agents/EmulatorNCN.md`
(NCN5120/5121/5130) und `docs/agents/EmulatorTPUart2.md` (Siemens TPUART2 und TP-UART 2+).

Diese Datei ist das Ergebnis von Schritt 1 des Emulator-Auftrags: die Auswertung der fünf
Herstellerdokumente in `docs/datasheets/` (nicht im Repository, siehe `AGENTS.md`). Zitiert wird
mit Seitenangabe; Auszüge aus den Dokumenten gibt es hier bewusst nicht.

## Einschalten

Der Emulator ist **opt-in**: ohne `-D TPUART_EMULATOR` bauen alle seine `.cpp` (auch `Interface/Emulator.cpp`) zu nichts
und jede `.h` bricht mit `#error` ab, ein Firmware-Build bleibt also frei davon. Die Test-Envs dieses Repositories setzen
den Schalter im gemeinsamen `[env]` von `platformio.ini`. Ein Verbraucher mit eigener Testumgebung trägt ihn dort ein:

```ini
build_flags = -D TPUART_EMULATOR
```

Die Einstellungen `TPUART_EMULATOR_*` (Puffergrößen, Plätze, `TPUART_EMULATOR_TCP`) bleiben unverändert. Vorgabe von
`TPUART_EMULATOR_TCP` ist nur bei gesetztem `TPUART_EMULATOR` 1 (und nur auf dem Host).

## Wozu

Ein Emulator der TP-UART-Chips, der als UART-Gegenseite unter dem `DataLinkLayer` hängt - einmal als
Testchip für die Testsuite (Quittung, NAK/BUSY, Wiederholung, Arbitrierung, Busspannung,
Chipbestimmung ohne Hardware), einmal als Host-Chip für ein KNX-Gerät, das als Prozess auf dem PC
läuft und per TCP an einer TP-Linie von OpenKNX Virtual hängt (`Bus::Tcp`, Schritt 6).

**Er hat keine Uhr.** Weder `millis()` noch `micros()`, kein Takt, kein Timer. Er reagiert
ausschließlich auf Ereignisse: der Host schreibt ein Byte, der Host liest ein Byte, vom Bus kommt
ein Telegramm, eine Quittung oder eine Änderung der Busspannung. Zeit misst allein die TPUart, wie
bisher. Was daraus folgt, steht unten unter "Was ohne Uhr nicht nachgebildet werden kann".

**Er ist nicht unterbrechungsfest und hat genau einen Kontext.** Weder der Emulator noch `Bus::Local` oder `Bus::Tcp`
sperren etwas. Am echten Chip tickt der Standard-Timer den Treiber aus einem Interrupt (RP2040) bzw. dem Timer-Task
(ESP32, `docs/agents/Timer.md`), während Test-Hooks, die Linie und `DataLinkLayer::loop()` im Hauptkontext laufen. Wer
den Emulator auf der Hardware nutzt, hält deshalb den Timer mit `Timer::instance().setInterval(0)` an und treibt alles -
`tick()` und `loop()` jedes Treibers, die Linie, die Test-Hooks - aus einem Kontext, so wie die Test-Rigs.

## Der Modus, in dem diese Library die Chips fährt - und was daraus folgt

**Alle Interfaces dieser Library konfigurieren 8E1** (`RP2040.cpp` `uart_set_format(_uart, 8, 1,
UART_PARITY_EVEN)`, `ESP32.cpp` `UART_PARITY_EVEN`, `ArduinoSerial.h` `SERIAL_8E1`). Beim OnSemi
heißt dieses Format **9-bit UART-Mode** (NCN5130 S. 27, Tabelle 9 und Bild 23: Start, 8 Datenbits,
gerades Paritätsbit, Stop). Der dort "8-bit UART-Mode" genannte Modus ist 8N1 und wird von dieser
Library nirgends eingestellt. Siemens kennt gar nichts anderes als 8E1 (TP-UART 2 S. 20, TP-UART 2+
S. 21).

Daraus folgt der wichtigste Einzelbefund dieser Auswertung:

> **`U_FrameState.ind` gibt es im Betrieb dieser Library nicht.** NCN5130 S. 27 wörtlich: *"In 8-bit
> mode one extra service is available (U_FrameState.ind)"*. Die Bilder für den 9-Bit-Modus zeigen
> ihn entsprechend nicht: Bild 45 (Senden, S. 44) geht vom Echo direkt auf `L_Data.con`, Bild 51
> (Empfangen, S. 50) endet mit dem Prüfsummenoktett. Nur die 8-Bit-Bilder 44 und 50 haben ihn. Beim
> Siemens-Chip steht er in der Liste der Dienste an den Host überhaupt nicht (TP-UART 2 Bild 25,
> S. 31).

Der Emulator sendet ihn deshalb **nicht**. `Receiver`/`Transmitter` vertragen ihn zwar (in
`RxState::FrameAck` wird er verworfen), aber ihn zu senden hieße, einen Modus nachzubilden, den
keine Plattform dieser Library benutzt - und im Empfangsfall (Bild 50) stünde er nach *jedem*
Telegramm und träte als "`U_FrameState.ind` außerhalb einer Übertragung" durch die Meldungen
(`docs/agents/Control.md`). Ob der 8-Bit-Modus als Variante dazukommen soll, ist eine offene Frage
(unten).

Dasselbe gilt für die beiden anderen Zusatzformate: **CRC-CCITT und MARKER sind aus** (NCN5130
S. 40: *"Activate additional features (which are disabled after reset)"*; Siemens: *"After Reset
CRC calculation is disabled"*, S. 28). Diese Library sendet weder `U_Configure.req` noch
`U_ActivateCRC`, der Vorgabezustand nach Reset ist also genau das, was ihr Parser erwartet
(`docs/agents/Connection.md`). Der Emulator startet entsprechend und schaltet beides nur um, wenn
der Host es anfordert.

## Gemeinsamer Ablauf

Was hier steht, gilt für beide Chipfamilien. Die Unterschiede - Opcodes, Sequenzlängen,
Bitbelegungen, Register - stehen in den beiden Teildateien.

### Telegramm vom Host zum Bus

1. `U_L_DataStart.req` (`0x80`) + Steuerbyte setzt Position 0. Der Start setzt den internen Offset
   auf 0 zurück (NCN5130 S. 49: *"the device automatically resets the internal offset of the data
   index to zero"*).
2. `U_L_DataCont.req` (`0x80 | index`) + Datenbyte setzt ein Oktett an eine Position. **Die Position
   ist auszuwerten** - der Chip erlaubt ausdrücklich beliebige Reihenfolge und mehrfaches
   Überschreiben derselben Position (NCN5130 S. 41). Dom's Vorlage wertet sie nicht aus, das ist
   eine ihrer bekannten Schwächen.
3. `U_L_DataOffset.req` (`0x08 | iii`, nur NCN) liefert die oberen 3 Bits des Index; die Position
   ist `offset * 64 + (code & 0x3F)`. Der Offset bleibt gespeichert, bis er geändert wird.
4. `U_L_DataEnd.req` (`0x40 | l`) + Prüfsumme schließt ab und **startet erst damit die Übertragung
   auf dem Bus**. `l` ist "letzter Index + 1" und damit genau die Position des Prüfsummenoktetts;
   der Sendeweg dieser Library schreibt dort `_bufferPos` des letzten Bytes (`Transmitter.cpp`), was
   dasselbe ist.
5. Der Chip prüft die Prüfsumme. Stimmt sie nicht, sendet er **keine** Bytes auf den Bus, sondern
   ein `U_State.ind` mit gesetztem Receive-Error-Bit (`0x47`); NCN5130 S. 41/42, Siemens S. 28.
6. Stimmt sie, geht das Telegramm auf den Bus, und **jedes gesendete Oktett kommt zum Host zurück**
   (NCN5130 S. 42: *"Each transmitted data octet on the KNX bus will also be transmitted back to the
   host controller"*).
7. Danach wartet der Chip auf die Quittung des Busses und meldet das Ergebnis mit `L_Data.con`
   (`0x8B` positiv, `0x0B` negativ). Im 9-Bit-Modus steht nichts dazwischen (Bild 45, S. 44).

**Der Index-Bereich der Datenblätter gilt ohne Offset.** `U_L_DataEnd.req` ist mit `47-7F`
angegeben, also `l` von 7 bis 63 - ein maximales erweitertes Telegramm (263 Oktetts,
Prüfsumme an Index 262) ergibt aber `offset = 4` und `l = 262 & 0x3F = 6`, also das Byte `0x46`.
Das ist kein Protokollfehler, sondern der dokumentierte Weg über `U_L_DataOffset.req` (NCN5130
S. 42: *"Because an extended frame can consist out of 263 bytes, an index of 9 bits long is
needed"*). **Der Emulator darf `0x46` also nicht als unbekannt verwerfen**, sondern muss Offset und
Positionsbits zusammensetzen, bevor er den Bereich prüft.

### Telegramm vom Bus zum Host

Steuerbyte prüfen, als `L_Data_Standard.ind` / `L_Data_Extended.ind` zurückgeben, alle weiteren
Oktetts transparent durchreichen (NCN5130 S. 50). Die Quittung des Chips geht unmittelbar hinter dem
Prüfsummenoktett auf den Bus ("Immediate Ackn" in den Bildern 50-55).

**Ein Byte je Lesezugriff.** Solange ein Telegramm läuft, liefert `available()` höchstens 1. Sonst
greift die Quittungsunterdrückung in `Receiver::sendAcknowledge()` (`available() >= _frameSize -
_bufferPos`, siehe `docs/agents/Receiver.md`) und es käme nie eine Quittung zustande. Ein Telegramm
endet über die Länge aus dem Kopf, nicht über eine Pause.

### Quittung

Vier Werte gehen an den Bus, und `FFh` ist der vierte:

| Wert | Bedeutung | Quelle |
|---|---|---|
| `CCh` | ACK | Siemens Bild 28 S. 32; NCN `L_Ackn.ind`-Muster `x x 0 0 x x 0 0` |
| `0Ch` | NAK | dieselbe |
| `C0h` | BUSY | dieselbe |
| `FFh` | **keine Quittung** | kein Datenblattwert - Festlegung aus Issue #92 |

`FFh` ist eine Erfindung des Busprotokolls dieses Projekts, keine Chipeigenschaft: auf dem echten
Bus *schweigt* ein Gerät, das nicht quittiert, und der rezessive Bus bleibt 1. `FFh` ist genau das
neutrale Element der UND-Verknüpfung und trägt damit dieselbe Bedeutung. Es darf nie als Byte zum
Host durchgereicht werden - auch im Busmonitor nicht, wo echte Quittungen durchgehen.

**Wer quittiert, entscheidet sich so** (Siemens Bild 13, S. 25 - die einzige Stelle in allen fünf
Dokumenten, die den vollständigen Entscheidungsbaum zeichnet; NCN5130 S. 36 beschreibt dasselbe in
Worten):

```
adressiert?  (U_Ackn.req mit a=1  ODER  interne Adressprüfung des Chips)
  nein -> keine Quittung (FFh)
  ja   -> Rahmenfehler erkannt?        ja -> NAK
          BUSY-Modus oder b-Bit?       ja -> BUSY
          sonst                           -> ACK
```

Dabei:
- Die **interne Adressprüfung** (Auto-Quittung) gibt es erst, nachdem der Host eine physikalische
  Adresse gesetzt hat; sie deckt die eigene PA und - sobald eine Adresse gesetzt ist - alle
  Gruppentelegramme ab (NCN5130 S. 36, Siemens S. 23). Abschalten lässt sie sich nur durch einen
  Reset (NCN5130 S. 37).
- Der Host kann die Entscheidung des Chips **überstimmen**, auch bei aktiver Adressprüfung (Siemens
  S. 23, Anmerkung unter Bild 10).
- Ein `U_Ackn.req` zählt nur, wenn es rechtzeitig kommt. Strukturell heißt das hier: **vor dem Lesen
  des letzten Telegrammbytes**. Danach geht genau eine Antwort an den Bus, und das ist dann `FFh`
  oder die Auto-Quittung.
- Der eigene Versand wird nie selbst quittiert (Siemens S. 23: *"The TP-UART does not evaluate the
  received EIB telegrams which were sent itself"*).

Die Fristen der Datenblätter (TP-UART 2: **1,7 ms**, S. 24; TP-UART 2+: **2,8 ms**, S. 25; jeweils
ab dem Adresstyp-Oktett) sind der Grund, warum die Struktur die Zeit ersetzt - der Emulator kann
sie ohne Uhr nicht messen, und das Lesen des letzten Bytes ist der Punkt, an dem sie in jedem Fall
abgelaufen sind.

### Wiederholungen

Beide Familien zählen **getrennt für NACK und BUSY**, Vorgabe nach Reset ist 3/3 (NCN5130 S. 38,
Siemens S. 28). Der Weg ist in beiden Dokumenten derselbe:

- **BUSY** -> Wiederholung nach mindestens 150 Bitzeiten Busruhe, BUSY-Zähler herunter.
- **NACK, verstümmelte Quittung oder gar keine Quittung** (Zeitüberschreitung nach 30 Bitzeiten) ->
  Wiederholung nach 50 Bitzeiten Busruhe, NACK-Zähler herunter. Siemens sagt es knapper: *"No
  acknowledge will be handled as INACK"* (S. 28). **`FFh` verbraucht also den NACK-Zähler**, es gibt
  keinen dritten.
- Erschöpft sich ein Zähler, geht ein negatives `L_Data.con` an den Host. Im schlechtesten Fall
  wird dasselbe Telegramm `(NACK + BUSY + 1)`-mal gesendet (NCN5130 S. 38) - die beiden Zähler
  laufen nacheinander ab, nicht gegeneinander.
- Das **Wiederholungsbit** im Steuerbyte: auf dem Bus heißt `1` "nicht wiederholt". Der erste
  Versuch geht mit `R=1` hinaus, jede Wiederholung mit `R=0` (Siemens S. 27 wörtlich: *"send first
  time with repeatflag = 1 and repeat with repeatflag = 0"*). Die Prüfsumme ändert sich dadurch
  mit.
- Schickt der Host das Steuerbyte mit `R=0`, sendet der Chip **genau einmal** und wiederholt nie,
  unabhängig von den Zählern (NCN5130 S. 49, Siemens S. 27/28).

Der Emulator wiederholt **sofort und ohne Wartezeit** - er hat keine Uhr, und die 50 bzw. 150
Bitzeiten sind nicht nachbildbar. Jede Wiederholung erzeugt ein vollständiges Echo zum Host; das
deckt sich mit dem, was `docs/agents/Receiver.md` am echten Gerät gemessen hat (exakt 3
Wiederholungsechos je eigenem Telegramm auf einer Linie ohne Quittierer).

### Arbitrierung verloren

Kommt vor der eigenen Quittung ein Telegramm vom Bus, gilt die Arbitrierung als verloren; danach
sendet der Chip sein Telegramm neu. **Was der Host dabei genau sieht, steht in keinem der fünf
Dokumente** - siehe die offenen Fragen unten. Die Fehlerbits, die man dafür halten könnte, sind es
nicht: `te` (transmit/transceiver error) ist *"sending '0' but receiving '1'"* (NCN5130 S. 35,
Siemens S. 33), also der umgekehrte Fall - ein Senderdefekt, nicht ein verlorener Wettstreit um den
Bus, bei dem der Chip eine 1 sendet und eine 0 liest. `sc` (slave collision) gilt ausdrücklich nur
für Polling-Slots.

### Busmonitor

`U_Busmon.req` / `U_ActivateBusmon` (`0x05`, beide Familien): alles vom Bus geht ungefiltert zum
Host, **einschließlich der Quittungsbytes**, und der Chip ist auf dem Bus vollständig still - er
quittiert nichts, sendet nichts (NCN5130 S. 36, Siemens S. 21/32). Verlassen wird der Modus nur
über `U_Reset.req`. Welche Dienste im Modus noch wirken, steht für den NCN in Tabelle 11 (S. 32)
und in `docs/agents/Control.md`; der Emulator setzt die Spalte "Bus Monitor" dieser Tabelle um. Wie die Quittungen
der Linie zum Busmonitor kommen, steht unter "Busseite und Linie im Prozess".

### Busspannung

Fällt die Busspannung aus, verstummt die Strecke zum Host vollständig - der Chip wird aus dem Bus
versorgt. Kommt sie zurück, durchläuft der NCN POWER-UP -> SYNC -> NORMAL und sendet beim Eintritt
in NORMAL ein `U_Reset.ind` (`0x03`) an den Host (NCN5130 Bild 29, S. 31); der Siemens-Chip sendet
seine `Reset.indication` nach jedem Reset, sobald er 40 Bitzeiten Ruhe auf dem Bus gesehen hat
(S. 20). Für die TPUart ist das genau derselbe Einstieg wie bei jedem anderen Reset: die
Konfigurationsepoche läuft, Adresse und Zähler gehen neu hinaus (`docs/agents/Connection.md`).

**Hier weicht der Emulator bewusst von Tabelle 11 ab**: dort ist `U_State.req` auch im Zustand
POWER-UP noch `E`, der Chip antwortete also. Das gilt für einen POWER-UP aus anderer Ursache (XTAL,
VFILT). "Busspannung aus" bildet der Emulator als *stromloser Chip* ab, und ein stromloser Chip
antwortet nicht. Das ist die Lesart, die Testfall F28 verlangt (Stille am UART, die TPUart meldet
den Verbindungsverlust).

**Umsetzung (Schritt 5): `Emulator::Abstract::busVoltage(bool)`**, Abfrage `busVoltage()`, Vorgabe an. Nur ein
Wechsel wirkt.

- **Aus**: kein Byte mehr zum Host, **auch die schon wartende Ausgabe ist fort** (der TxD-Treiber hängt an der
  Busspannung) samt Überlaufmerker; Host-Bytes gehen verloren; ein laufendes Senden endet **ohne** `L_Data.con`; ein
  offenes Quittungsfenster verfällt - zum Host geht **keine** Antwort, die Linie bekommt `FFh` (der stromlose Chip
  treibt den Bus nicht, "niemand quittiert"; sonst wartete sie auf ihn, Review Task 6, I1); der ganze Chipzustand (Adresse, Auto-Quittung, Wiederholungen,
  Busmonitor, Stop-Modus, Register) ist weg; die Linie gilt ihm nicht als belegt. Telegramme und Quittungen der
  Linie erreichen ihn nicht (`Bus::Local` nimmt ihn aus); bekommt er doch ein Telegramm, antwortet er `FFh` und hat
  davon nichts gesehen. `restart()` wirkt nicht - ein stromloser Chip startet nicht.
- **An**: Reset wie bei `U_Reset.req`, `U_Reset.ind` samt der Nullbytes aus `setResetNullBytes()`. Was während der
  stromlosen Zeit auf der Linie lief, hat er nicht gesehen: auch ein Telegramm, dessen Quittung nie kam, hält die
  Linie für ihn nicht belegt.
- **ASR0 VBUS und `U_SystemStat.ind` folgen der Spannung nur scheinbar.** Antwortet der Chip, hat er Spannung - im
  Modell des stromlosen Chips gibt es keinen Augenblick, in dem er "VBUS fehlt" melden könnte. Beide melden also
  immer Spannung und `NORMAL`; die Zwischenzustände POWER-UP und SYNC sieht kein Treiber (Tests prüfen nur VBUS
  nach der Rückkehr).

### Ungültiges vom Host

| Fall | Antwort | Quelle |
|---|---|---|
| Falsche Prüfsumme bei `U_L_DataEnd` | `U_State.ind` mit RE (`0x47`), nichts geht auf den Bus | NCN5130 S. 41/42, Siemens S. 28 |
| Zweites Telegramm, während das erste noch läuft | `U_State.ind` mit PE (`0x17`) | Siemens S. 26 |
| Unbekannter/unzulässiger Opcode | `U_State.ind` mit PE (`0x17`) | Siemens S. 33 (*"PE = Protocol Error e.g. illegal controlbyte"*), NCN5130 S. 35 (*"incorrect sequence of commands"*) |
| Dienst im falschen Zustand | je Tabelle 11: ignoriert (`I`) oder abgelehnt mit PE (`R`) | NCN5130 S. 32 |

Beim NCN ist die Zuordnung der Fehlerbits in Tabelle 13 (S. 34) und in der Beschreibung des State
Service (S. 35) gegeneinander verschoben dargestellt - die Beschreibungstexte stehen eine Zeile
versetzt zu den Kürzeln. Maßgeblich ist die Siemens-Fassung (Bild 31, S. 33), die dieselben fünf
Bits in derselben Reihenfolge eindeutig benennt und mit `Types.h` übereinstimmt: `sc`=0x80,
`re`=0x40, `te`=0x20, `pe`=0x10, `tw`=0x08, untere drei Bits `111`.

## Busseite und Linie im Prozess (Schritt 3)

Klassen: `Bus::Abstract` (`src/TPUart/Emulator/Bus/Abstract.h`), `Bus::Local` (`Bus/Local.h/.cpp`), dazu
`attach()`, `busTelegram()` und `busAcknowledge()` in `Emulator::Abstract`.

### Vertrag zwischen Emulator und Linie

- `Bus::Abstract` hat zwei Einstiege, beide vom Emulator gerufen: `telegram(from, data, length)` für ein eigenes
  Telegramm und `acknowledge(from, value)` für die Antwort auf ein fremdes. Die Werte stehen als
  `Bus::Abstract::ACKNOWLEDGE_ACK` (`CCh`), `_NACK` (`0Ch`), `_BUSY` (`C0h`) und `_NONE` (`FFh`) bereit.
- **Auf jedes `busTelegram()` kommt genau ein `acknowledge()`**, auch `FFh` - die Linie wartet ereignisgetrieben, bis
  alle geantwortet haben. Das gilt ausnahmslos: stumm, Stop-Modus, Busmonitor, Länge 0, Host hört nicht zu.
- `busAcknowledge(value)` heißt "diese Quittung war auf der Linie". Wartet der Chip auf die Quittung seines eigenen
  Telegramms, ist sie das (siehe "Senden"); sonst schließt sie ein fremdes Telegramm ab - **die Linie ist wieder frei**
  - und geht im Busmonitor als `L_Ackn.ind`-Byte zum Host (**nie `FFh`**), außerhalb des Busmonitors nirgends hin
  (Siemens S. 32: Quittungen gehen nur im Busmonitor zum Host).
- `busAcknowledge()` darf schon **im Aufruf von `telegram()`** kommen: `Bus::Tcp` quittiert jedes eigene Telegramm
  sofort und lokal mit `CCh` (Entscheid zu Task 7), eine `Local` ohne weitere Teilnehmer mit dem UND aus nichts.
- `attach(bus)` setzt nur den Zeiger. Bei `Bus::Local` ruft `Local::attach(chip)` das selbst; ein Chip, der die
  Linie nur über `chip.attach(&local)` kennt, steht auf keinem Platz und bekommt keine Telegramme (seine eigenen
  verteilt die Linie trotzdem, Herkunft `ORIGIN_UNKNOWN`).

### Empfang im Emulator

1. Das Telegramm geht transparent und byteweise in den Ausgabepuffer (NCN5130 S. 50); `hostAvailable()` bleibt
   höchstens 1.
2. Beim Empfang wird festgehalten, ob die **interne Adressprüfung** trifft (Auto-Quittung an und eigene PA bzw.
   Gruppen-/Rundruftelegramm, Standard- und erweitertes Format: Adresstyp in Oktett 5 bzw. 1, Ziel in 3/4 bzw. 4/5,
   Siemens S. 23/24) und ob ein **Rahmenfehler** vorliegt (kein L_Data-Steuerbyte, Länge nicht `8 + LG` bzw.
   `9 + LG`, Prüfsumme falsch). Beides gilt mit dem Stand beim Empfang - eine neue Adresse wirkt erst auf ruhigem
   Bus (NCN5130 S. 37, Siemens S. 23).
3. **Quittungsfenster strukturell**: ein `U_Ackn.req` zählt nur, solange das Fenster offen ist, also bevor der Host
   das letzte Telegrammbyte gelesen hat. Ohne offenes Fenster (zu spät, kein Empfang, eigenes Senden) wird es
   verworfen; den Busy-Modus beendet es trotzdem.
4. Mit dem Lesen des letzten Telegrammbytes geht **genau eine** Antwort an die Linie, als Letztes in `hostRead()` -
   die Linie darf darauf schon das nächste Telegramm liefern.
5. Der Host liest das letzte Byte nie, und der Chip entscheidet **sofort** (ohne Möglichkeit eines `U_Ackn.req`, also
   Auto-Quittung oder `FFh`), wenn
   - der Host nicht zuhört (vor `hostBegin()`, nach `hostEnd()`, falsche Baudrate) oder
   - das Telegramm nicht ganz in den Ausgabepuffer passt (Überlauf).
6. Wechselt die Linie (`attach()` mit einem anderen Zeiger, auch `Local::detach()` und erneutes Anhängen), verfällt
   ein offenes Fenster **ohne Antwort**: die alte Linie hat das Telegramm abgeschrieben (`detach()` zählt als `FFh`),
   die neue kennt es nicht - eine später nachgereichte Antwort zählte dort für deren nächstes Telegramm.
7. Ein offenes Fenster schließt außerdem - mit dem, was bis dahin eintraf - bei `hostFlush()`, `hostEnd()`,
   `hostBegin()` und beim nächsten `busTelegram()`. Ein **Reset** im Fenster (`U_Reset.req`, `restart()`) antwortet
   `FFh`: der Chip hat Adresse und `U_Ackn.req` vergessen. Die Antwort geht dann nach dem `U_Reset.ind`; die
   ungelesenen Telegrammbytes bleiben davor im Puffer.
8. **Stumm** (`setMute(true)`): sofort `FFh`, nichts zum Host; wird der Chip im Fenster stumm, ebenfalls `FFh`.
   **NCN im Stop-Modus**: empfängt nichts (*"temporarily interrupting reception from the KNX bus"*, NCN5130 S. 30),
   sofort `FFh`. **Dass die Linie belegt ist, merkt er sich trotzdem**, und die Quittung der Linie gibt sie wieder
   frei: nach `U_ExitStopMode.req` wartet der NCN in SYNC auf 40 Bitzeiten Ruhe (NCN5130 S. 30/31), ein Telegramm,
   das der Host direkt danach schreibt, geht also erst nach der ausstehenden Quittung hinaus. Sonst verwürfe die Linie
   es, und der Chip nähme die fremde Quittung als seine eigene (Abschlussreview, I1). Der Siemens kennt keinen
   Stop-Modus.
9. **Busmonitor**: das Telegramm geht vollständig zum Host, der Chip antwortet sofort `FFh` (er ist auf dem Bus
   still, muss der Linie aber antworten, damit ihr UND schließt). Die Quittung der Linie folgt über
   `busAcknowledge()`.

Die Entscheidung (`decideAcknowledge()`, Siemens Bild 13):

```
stumm, Busmonitor oder Stop                         -> FFh
adressiert = (U_Ackn a=1) ODER interne Adressprüfung
  nein                                               -> FFh
  Rahmenfehler oder n-Bit                            -> NAK  0Ch
  Busy-Modus greift (siehe unten) oder b-Bit         -> BUSY C0h
  sonst                                              -> ACK  CCh

Busy-Modus greift = Busy-Modus an UND interne Adressprüfung trifft
                    UND (Einzeltelegramm ODER Familie deckt Gruppen ab: Siemens ja, NCN nein)
```

- **ODER, nicht Überstimmen**: ein `U_Ackn.req` ohne a-Bit hebt die interne Adressprüfung nicht auf (Bild 13:
  *"U_Ackinfo Service or TPUART internal addresscheck"*); mit n- oder b-Bit "manipuliert" der Host die Quittung
  (Siemens S. 23, Anmerkung unter Bild 10).
- Der **Busy-Modus** wirkt nur zusammen mit der internen Adressprüfung. Damit ist abgedeckt: beim NCN wirkt er nur
  mit Auto-Quittung (S. 35), und ein einzeladressiertes Telegramm an eine fremde PA bekommt nie BUSY (Siemens S. 22) -
  auch dann nicht, wenn der Host es adressiert und den Modus danach im Fenster wieder einschaltet.
- **Gruppentelegramme im Busy-Modus unterscheiden die Familien** (die Chipklasse sagt es über
  `busyModeCoversGroupTelegrams()`): der Siemens antwortet BUSY, weil *"all addressed telegrams"* betroffen sind
  (S. 22); der NCN weist nur *"the frames whose destination address corresponds to the stored physical address"* mit
  BUSY ab (NCN5130 S. 35) und quittiert Gruppen- und Rundruftelegramme normal mit ACK. Das b-Bit eines
  `U_Ackn.req` gilt bei beiden für jedes Telegramm.
- **Rahmenfehler -> NAK** steht so in Bild 13 und NCN5130 S. 36 (*"In case of an error detected during such frame
  reception, NCN5130 sends NACK instead of IACK"*). Gemeldet wird er dem Host nicht: im 9-Bit-Modus gibt es kein
  `U_FrameState.ind`, und das RE-Bit des `U_State.ind` meint beim NCN Fehler in den Bytes vom Host (S. 35).
- Der eigene Versand wird nie quittiert - die Linie gibt dem Sender sein Telegramm nicht zurück.

### `Bus::Local`

Feste Plätze `TPUART_EMULATOR_BUS_SLOTS` (Vorgabe 4, per `#ifndef`, mindestens 3 - `static_assert`), kein Heap, keine STL, keine Uhr. Dieselbe
Liniensemantik wie das ursprüngliche Busprotokoll aus Issue #92 (über TCP quittiert seit dem Auto-Ack-Entscheid
`Bus::Tcp` selbst, siehe "Linie von Virtual über TCP"):

1. Ein Teilnehmer legt ein Telegramm auf die Linie. Die Linie gibt es jedem **anderen** angehängten Emulator und
   wartet, bis jeder genau einmal geantwortet hat. Wer antworten muss, steht vor dem Verteilen fest, und Antworten
   während des Verteilens werden nur gesammelt - zugestellt wird erst danach (keine Zustellung, keine spätere
   Neusendung mitten in der Verteilschleife).
2. Die Antworten werden **per UND** verknüpft, `FFh` ist neutral. `NAK & BUSY` ergibt `00h` - wie zwei dominante
   Quittungen auf dem echten Bus; die Linie reicht das unverändert weiter.
3. Die verknüpfte Quittung geht zuerst an alle übrigen Emulatoren (ein Busmonitor sieht sie wie auf dem echten Bus),
   **zuletzt an den Sender**.
4. **Ein Telegramm, das während dieser Zustellung gesendet wird** (Wiederholung des Senders, Neusendung nach verlorener
   Arbitrierung, ein Telegramm, das auf die freie Linie wartete), **wird vorgemerkt und erst verteilt, wenn alle die
   Quittung haben.** Sonst sähe ein Busmonitor die alte Quittung mitten im nächsten Telegramm, und der Sender bekäme
   das nächste Telegramm vor seiner eigenen Quittung - er hielte die Arbitrierung für verloren. Wer zuerst kommt,
   gewinnt; wegen Schritt 3 ist das ein wartender übriger Teilnehmer (in Platzreihenfolge) vor der Wiederholung des
   Senders. Ein zweites Telegramm während derselben Zustellung wird verworfen (Arbitrierung verloren).
5. **Arbitrierungsregel der Linie**: ein Telegramm, das ankommt, während die Linie wartet, wird verworfen und steht
   nicht im Mitschnitt. Der Sender erfährt es dadurch, dass er vor seiner Quittung ein fremdes Telegramm bekommt.
6. **Nachzügler**: ein Emulator, der angehängt wird, während die Linie auf Quittungen wartet - auch ein abgehängter
   Sender, der gleich wieder angehängt wird -, gehört nicht zum laufenden Telegramm: er schuldet keine Antwort und
   bekommt dessen Quittung nicht. Sendet er, bevor die Linie frei ist, wird sein Telegramm **nicht verworfen, sondern
   zurückgestellt** (derselbe Platz wie in Regel 4) und nach der Zustellung verteilt - so wartet ein Chip am echten Bus
   auf Busruhe. Ist der Platz schon belegt, wird es verworfen, und er verliert gegen das zurückgestellte (Regel 5).
   Sonst nähme er die Quittung des laufenden Telegramms als seine eigene (Review Task 5). Mit dem Ende des laufenden
   Telegramms ist er ein gewöhnlicher Teilnehmer. Wird er abgehängt, solange sein Telegramm zurückgestellt ist,
   verfällt es, ebenso wenn er es vergisst (Regel 10). In beiden Fällen kann ein dritter Chip, dessen eigenes
   Telegramm gegen das zurückgestellte verworfen worden war (etwa ein zweiter Nachzügler), im Zustand "gesendet"
   stehen bleiben, bis wieder Verkehr kommt - am Treiber greift dessen Wachhund (`TPUART_TX_CONFIRM_TIMEOUT_MS`).
7. Eine Quittung ohne offenes Telegramm, von einem Nichtempfänger oder eine zweite desselben Teilnehmers wird
   verworfen. Wer abgehängt wird, solange seine Antwort aussteht, zählt als `FFh`; wird der Sender abgehängt, geht
   die Quittung an niemanden.
8. Lebensdauer: ein Emulator wird vor seiner Zerstörung abgehängt, oder die `Local` endet zuerst (ihr Destruktor hängt
   alle ab). In den Testvorrichtungen ist die Linie deshalb zuletzt deklariert.
9. **Busspannung** (`setBusVoltage()`, Schritt 5) gilt für die ganze Linie. Aus bricht ein offenes Telegramm ohne
   Quittung ab (nichts im Mitschnitt), ein vorgemerktes verfällt, und jeder Teilnehmer wird stromlos; ohne Spannung
   liefert `injectTelegram()` `false`, und ein Telegramm eines Emulators kommt nicht auf die Linie. An gibt allen die
   Spannung zurück, jeder meldet sich mit `U_Reset.ind`. **Wer angehängt wird, bekommt die Spannung der Linie**: an
   einer stromlosen startet er stromlos, an einer versorgten läuft ein stromloser hoch. Ein **einzeln** stromloser
   Chip (`Emulator::Abstract::busVoltage(false)` an einer versorgten Linie) wird beim Verteilen ausgenommen und
   schuldet keine Antwort; wird er stromlos, während die Linie auf ihn wartet, antwortet er **sofort** `FFh` (sein
   Fenster verfällt). In beiden Fällen gehört er nicht mehr zum laufenden Telegramm und wird **wie ein Nachzügler**
   behandelt (Regel 6): bekommt er die Spannung zurück, solange die Linie wartet, wird sein Telegramm zurückgestellt,
   und die Quittung des laufenden erreicht ihn nicht - sonst hielte er sie für seine eigene. Ein zurückgestelltes
   Telegramm, dessen Sender inzwischen stromlos ist, kommt nicht mehr auf die Linie. Für den Sender des laufenden
   Telegramms und einen Chip mit zurückgestelltem Telegramm, die einzeln aus- und wieder eingeschaltet werden, gilt
   Regel 10.
10. **Vergessene Telegramme** (Abschlussreview, I2): ein Chip beginnt ein zweites Telegramm erst, wenn das erste
    bestätigt ist - es sei denn, er hat es vergessen, weil er einzeln aus- und wieder eingeschaltet wurde. Daraus
    schließt die Linie ohne eigenen Spannungseinstieg in `Bus::Abstract`:
    - Sendet **der Sender des laufenden Telegramms**, während die Linie noch wartet, gehört er nicht mehr dazu (wie ein
      Nachzügler): sein neues wird zurückgestellt, und die Quittung des alten erreicht ihn nicht - sie bestätigte
      sonst das neue, das nie auf der Linie war.
    - Sendet **der Sender eines zurückgestellten Telegramms** noch einmal, tritt das neue an die Stelle des vergessenen;
      das vergessene kommt nie auf die Linie.
    - Hat der Sender eines zurückgestellten Telegramms beim Ende des laufenden **gar keines mehr** (stromlos, aus- und
      wieder eingeschaltet oder zurückgesetzt, ohne seither ein neues zu schreiben; abgefragt über
      `pendingTelegram()`), verfällt das zurückgestellte, und er bekommt die Quittung als fremde: sie gibt ihm die Linie
      frei, auch nach einem Reset, nach dem `resetCommon()` sie bis zur Quittung für belegt hält.
    - Bleibt: ein Nachzügler, der zurückgesetzt wird und noch vor dem Ende des laufenden Telegramms ein neues schreibt,
      wartet damit auf die freie Linie (`resetCommon()`), sendet also nicht noch einmal - sein vergessenes
      zurückgestelltes kommt dann doch auf die Linie. Es bestätigt nichts: seine Quittung gilt ihm als fremde, danach
      geht das neue hinaus.

**Über TCP sieht ein Busmonitor keine Quittungen.** In v1 geht über TCP gar keine Quittung (`02h` ist reserviert und
wird ignoriert), ein Busmonitor-Gerät hinter `Bus::Tcp` bekommt also nur die Telegramme. `Bus::Local` stellt die
verknüpfte Quittung allen zu.

Test-Hooks:

| Hook | Zweck |
|---|---|
| `injectTelegram(data, length)` | Telegramm als Testteilnehmer einspeisen; `false`, wenn die Linie wartet (verworfen) oder die Länge nicht 1...263 ist |
| `setTestAcknowledge(value)` | Antwort des Testteilnehmers auf Telegramme eines Emulators, geht ins UND ein; Vorgabe `FFh`; zählt nicht, wenn der Test selbst sendet |
| `records()`, `record(i)`, `recordsSeen()`, `clearRecords()` | Mithören: fester Mitschnitt (`TPUART_EMULATOR_BUS_RECORDS`, Vorgabe 8) aus Telegrammen und verknüpften Quittungen |
| `awaitingAcknowledge()` | die Linie wartet auf Antworten |
| `setBusVoltage(on)`, `busVoltage()` | Busspannung der ganzen Linie (Regel 9) |
| `replay(data, length)`, `replayIgnored()` | eine Nachricht eines Mitschnitts abspielen (siehe "Mitschnittformat"), ignorierte zählen |

Ein `Record` trägt `_kind` (`Telegram` / `Acknowledge`), `_origin` (Platz des Senders, `ORIGIN_TEST` oder
`ORIGIN_UNKNOWN`; bei einer Quittung der Sender des quittierten Telegramms), `_length` und `_data` (bei einer
Quittung `_data[0]`). Überlaufregel: ein Ring, **der neueste Eintrag überschreibt den ältesten**; `record(0)` ist der
älteste gehaltene, `recordsSeen()` zählt alle seit `clearRecords()`. Jeder Eintrag fasst ein maximales Telegramm,
der Mitschnitt kostet also rund 270 Byte je Eintrag.

### Mehrere `DataLinkLayer` in einem Test

**Prüfpunkt aus dem Auftrag, Ergebnis: `TPUART_TIMER_MAX_CLIENTS = 1` reicht.** Mit `Timer::instance().setInterval(0)`
läuft der Timer nie an; `Timer::add()` trägt den ersten `DataLinkLayer` ein und weist die übrigen ab, ohne dass das
etwas ändert - getickt wird allein aus der Testvorrichtung (`tick()` + `loop()` je Gerät und Schritt), und
`checkTickRate()` zählt die Takte über die Statistik, nicht über den Timer. Belegt durch
`test_receive_line_drives_several_drivers_without_timer` (drei Treiber an einer Linie). `platformio.ini` bleibt
unverändert.

### Mitschnittformat

Ein Mitschnitt ist eine Folge von Nachrichten im **Nachrichtenformat des TCP-Protokolls aus Issue #92**, ohne
weiteren Rahmen: `[Länge, 2 Byte big-endian][Typ][Nutzdaten]`, die Länge zählt Typ und Nutzdaten. `Local::replay()`
spielt je Aufruf die erste Nachricht ab und liefert ihre Größe (`2 + Länge`); der Aufrufer rückt um so viele Bytes
vor und treibt zwischen zwei Nachrichten die Geräte, damit sie lesen und quittieren.

| Typ | Bedeutung | Wirkung |
|---|---|---|
| `00h` | Hallo | ignoriert, gezählt |
| `01h` | Telegramm (1...263 Oktette) | `injectTelegram()` als Testteilnehmer; wartet die Linie noch, wird es verworfen |
| `02h` | Quittung | ignoriert, gezählt - die Linie bildet Quittungen selbst aus den Antworten |
| `03h` | Busspannung, ein Byte `00h` aus / `01h` an | `setBusVoltage()` |
| andere | unbekannt | ignoriert, gezählt |

Nutzdaten in falscher Länge (Telegramm leer oder über 263, Busspannung nicht genau ein Byte `00h`/`01h`) zählen
ebenfalls als ignoriert. **Eine kaputte Länge** (weniger als 3 Bytes, Länge 0 oder größer als der Rest) liefert 0 und
spielt nichts ab: dahinter ist der Strom nicht mehr zu zerlegen, der Aufrufer hört sauber auf. `replayIgnored()` zählt
seit dem Anlegen der Linie.

## Senden, Wiederholungen und Arbitrierung (Schritt 4)

Umgesetzt in `Emulator::Abstract` (`transmit()`, `transmitAcknowledged()`, `confirm()`, Zustand `TransmitState`) und
`Bus::Local` (Vormerken während der Zustellung). Die Chipklassen sind unverändert.

### Ablauf

1. Ein gültiges `U_L_DataEnd.req` macht das Telegramm fertig (`pendingTelegram()`). Die Zähler werden **mit dem Stand
   in diesem Moment** übernommen; ein späteres `U_SetRepetition`/`U_MxRstCnt` gilt erst für das nächste Telegramm (die
   Datenblätter sagen dazu nichts).
2. Es geht auf die Linie, **sobald sie aus Sicht des Chips frei ist**. Belegt ist sie, solange der Chip ein fremdes
   Telegramm bekommen hat (`busTelegram()`) und die Quittung der Linie darauf (`busAcknowledge()`) noch aussteht - dann
   wartet er. Das ist das Warten auf Busruhe des echten Chips (50 Bitzeiten), ohne Uhr. Ohne Linie bleibt das
   Telegramm stehen, ohne Echo und ohne `L_Data.con`; kommt eine Linie dazu (`attach()`), geht es hinaus.
3. Beim Senden geht zuerst **jedes Oktett als Echo** in den Ausgabepuffer (NCN5130 S. 42), byteweise lesbar wie alles
   andere, dann `Bus::Abstract::telegram()`. In dieser Reihenfolge, weil die Linie schon im Aufruf quittieren darf -
   das `L_Data.con` oder die nächste Wiederholung steht dann hinter dem Echo. Im 9-Bit-Modus steht zwischen Echo und
   `L_Data.con` nichts (Bild 45, S. 44).
4. Die Quittung der Linie auf das eigene Telegramm entscheidet:
   - `CCh` -> `L_Data.con` positiv (`8Bh`);
   - `C0h` -> BUSY-Zähler;
   - **alles andere** - `0Ch`, `FFh` (keine Quittung), `00h` (NAK und BUSY zugleich) und jede verstümmelte Quittung
     -> NACK-Zähler (NCN5130 S. 38: *"NACK acknowledgment received, invalid/corrupted acknowledge received or
     time-out"*; Siemens S. 28: *"No acknowledge will be handled as INACK"*).

   Ist der zuständige Zähler 0, geht `L_Data.con` negativ (`0Bh`) hinaus; sonst wird er heruntergezählt und **sofort**
   wiederholt. Höchstens `NACK + BUSY + 1` Sendungen (NCN5130 S. 38).
5. **Wiederholungsbit**: der erste Versuch geht mit `R = 1`, jede Wiederholung und jede Neusendung nach verlorener
   Arbitrierung mit `R = 0`, die Prüfsumme wird jeweils neu gerechnet. Schickt der Host das Steuerbyte mit `R = 0`,
   gibt es **genau einen Versuch** (beide Zähler 0 für dieses Telegramm), und der geht **mit `R = 1`** hinaus
   (Siemens S. 27: *"send only one time with repeatflag = 1"*; NCN5130 S. 49 sagt nur "one attempt", der Emulator
   folgt für beide Familien dem Siemens-Handbuch). `pendingTelegram()` zeigt nach dem ersten Senden das Telegramm,
   wie es zuletzt auf die Linie ging.
6. Mit `L_Data.con` ist das Telegramm fort; erst danach nimmt der Chip ein neues an (ein `U_L_DataStart.req`
   vorher ist PE, Siemens S. 26).

### Arbitrierung verloren - Lesart

Kommt **vor der eigenen Quittung** ein fremdes Telegramm (`busTelegram()` im Zustand "gesendet"), hat der Chip die
Arbitrierung verloren. Nach dem Entscheid des Anwenders (offene Punkte, 1) sieht der Host: das volle Echo (es ist
schon im Puffer), das fremde Telegramm - **normal empfangen, mit eigenem Quittungsfenster**, ein `U_Ackn.req` darin
zählt -, dann, sobald die Linie das fremde quittiert hat, die Neusendung mit `R = 0` samt zweitem Echo, dann
`L_Data.con`.

**Die Neusendung zählt nicht als Wiederholung.** Keines der fünf Dokumente beschreibt den Arbitrierungsverlust; die
Zähler sind in beiden ausdrücklich Wiederholungen nach einer Quittung, die kein IACK war (*"when not acknowledged with
IACK"*, NCN5130 S. 38; Siemens S. 28 ebenso) - ein Telegramm, das die Arbitrierung verloren hat, bekam gar keine
Quittung, es kam nicht zu Ende. Die Neusendung kommt deshalb auch bei einem Telegramm, das der Host mit `R = 0`
geschickt hat (der eine Versuch kam nicht zustande). Wer erneut verliert, sendet erneut.

`Bus::Local` erzeugt diesen Fall auf natürliche Weise, wenn zwei Chips in derselben Zustellung senden (Regel 4 unter
"`Bus::Local`"): der zweite wird verworfen und bekommt das Telegramm des ersten vor seiner Quittung.

### Entscheide und Festlegungen

- **`U_Ackn.req` während des eigenen Sendens** (offene Punkte, 5): ohne offenes Quittungsfenster hat es auf dem Bus
  keine Wirkung, und das nächste fremde Telegramm löscht es beim Empfang. Den Busy-Modus beendet es weiterhin (die
  Regel dafür, NCN5130 S. 35, kennt keine Ausnahme).
- **Stumm** (`setMute()`) betrifft beim Senden nur die Hostseite: Host-Bytes gehen verloren, Echo und `L_Data.con`
  auch; ein Telegramm, das schon auf der Linie ist, läuft dort samt Wiederholungen zu Ende. Als Empfänger antwortet ein
  stummer Chip weiterhin `FFh` (Schritt 3).
- **Linienwechsel** (`attach()` mit anderem Zeiger, auch `Local::detach()`): was auf der alten Linie lief, ist dort
  abgeschrieben - die neue gilt als frei, und ein eigenes Telegramm, das auf Quittung oder Neusendung wartete, geht auf
  ihr gleich wieder hinaus. Gezählt wird dabei nichts.
- **Reset** während des Sendens: das Telegramm ist fort, es kommt kein `L_Data.con`, auch wenn die Quittung der Linie
  danach noch eintrifft. Ob die Linie belegt ist, bleibt (das ist keine Chipeigenschaft) - mit einer Ausnahme: war
  das eigene Telegramm schon auf der Linie und seine Quittung steht noch aus, gilt die Linie als belegt, bis sie kommt.
  Die Quittung zählt dann als fremde, bestätigt nichts und gibt die Linie frei; ein Telegramm, das der Host nach dem
  Reset schreibt, geht erst danach hinaus (Review Task 5). Sonst ginge es sofort hinaus, eine `Local` verwürfe es,
  und die Quittung des alten bestätigte das neue. Erreichbar über den Wachhund-Reset des Treibers an einer Linie mit
  einem hängenden Teilnehmer.
- **Stop-Modus und Busmonitor** während eines laufenden Telegramms sind nicht eigens nachgebildet: der Treiber setzt
  beides nicht ab, solange er sendet, und ein `U_L_DataStart.req` wird in beiden Zuständen gar nicht erst angenommen.

### Grenzen

- **Über TCP erfährt ein Chip nicht von selbst, wann die Linie wieder frei ist**: die Linie von Virtual schickt die
  Quittung nur an den Sender, ein Chip, der ein fremdes Telegramm empfangen hat, wartet aber auf eine Quittung, bevor
  er sendet. **Festgelegter Weg für Task 7: `Bus::Tcp` liefert `busAcknowledge(FFh)`, sobald der Emulator das fremde
  Telegramm beantwortet hat** (nach seinem `acknowledge()`). Danach gilt die Linie für ihn als frei.
  Zwei Risiken, die Task 7 dabei beachten muss:
  - **Verworfen, aber bestätigt.** Weil `Bus::Tcp` jedes eigene Telegramm sofort und lokal mit `CCh` quittiert,
    bekommt ein Chip, der sendet, während Virtual noch auf die Antworten anderer wartet (nach dem `FFh` oben kann das
    passieren), ein positives `L_Data.con` für ein Telegramm, das Virtual verwirft. `Bus::Tcp` muss dann entweder
    erst quittieren, wenn das Telegramm angenommen ist, oder den Verlust erkennen und als fremdes Telegramm bzw.
    Arbitrierungsverlust melden.
  - **Rekursion bei nicht gezählten Neusendungen.** Ein Bus, der `busTelegram()` und `busAcknowledge()` synchron im
    Aufruf von `telegram()` liefert, kann eine Neusendung nach verlorener Arbitrierung im selben Aufruf auslösen, die
    wieder verliert - und weil die Neusendung nicht zählt, endet das nicht. `Bus::Local` vermeidet es nur durch das
    Vormerken während der Zustellung (Regel 4); `Bus::Tcp` braucht dieselbe Entkopplung (Telegramme erst nach dem
    Rücksprung zustellen).

  **Beides ist in Schritt 6 umgesetzt bzw. abgefangen**, siehe "Linie von Virtual über TCP" ("Die zwei Risiken").

### Was der Treiber dabei tut (festgehalten in `test_emulator_line.cpp`)

- Er meldet **jedes Echo** als eigenes Telegramm (`TX`): bei Wiederholungen die ersten ohne Bestätigung - das nächste
  Echo beendet das Warten in `FrameAck` -, das letzte mit `DATA_CON` und dem Ergebnis.
- Nach verlorener Arbitrierung meldet er das erste Echo ohne Bestätigung, das fremde Telegramm normal und das
  Wiederholungsecho mit Bestätigung (`isEcho()` nimmt das Wiederholungsbit aus).
- Am Emulator kann er nie zu spät quittieren (I51): sein `U_Ackn.req` geht bei Byte 6 hinaus, und weil der Emulator ein
  Byte je Lesezugriff liefert, greift auch die Quittungsunterdrückung nie. I51 nutzt deshalb einen Chip ohne Treiber.

## Busspannung, Mitschnitte und übrige Linienfälle (Schritt 5)

Tests in `test_emulator_voltage.cpp` (Busspannung, Stop-Modus) und `test_emulator_scenarios.cpp` (Statistik, Zufall,
Überlauf, Mitschnitt); die Rigs mit mehreren Treibern an einer `Bus::Local` teilen sich `test/test_tpuart/EmulatorRig.h`.
Fälle, die auf Fristen des Treibers warten, pumpen nur bis zum beobachtbaren Zustand. Auf der Hardware kostet jede Frist
echte Zeit, dort läuft **je Frist ein Fall**: der Verbindungsverlust (rund 5 s) mit I49, der Wachhund (rund 1 s) mit
F30. F28 und I55 warten auf dieselbe Frist wie I49 und laufen nur nativ (I55 dort für alle Varianten). F28 und F30 prüfen
den Treiber, nicht die Variante, und laufen mit dem NCN5130. I54 (Zufallslauf gegen ein Referenzmodell, fester
Startwert) läuft nur nativ.

### Was der Treiber dabei tut

- **Verbindungsverlust und Rückkehr (F28/F29)**: der stromlose Chip schweigt, der Treiber meldet nach
  `TPUART_CONNECTION_TIMEOUT_MS` `Disconnected`, versucht im Abstand von 1 s neu und ist mit dem `U_Reset.ind` der
  Rückkehr wieder `Connected`, mit seiner Konfiguration im Chip. Ein Senden ohne Spannung (F30) hängt nicht: der
  Wachhund (`TPUART_TX_CONFIRM_TIMEOUT_MS`) schickt `U_Reset.req` ins Leere, und das `U_Reset.ind` der Rückkehr startet
  das Telegramm von vorn - es steht genau einmal auf der Linie und wird positiv bestätigt.
- **Spannungsausfall während des Sendens (I49)**: der Treiber startet sein Telegramm nach dem Neuverbinden von vorn,
  **wieder mit R = 1** (nicht als Wiederholung gekennzeichnet) - ein Empfänger, der den ersten Versuch schon gelesen
  hatte, bekommt es zweimal, sein Wiederholungsfilter greift nicht. KNX-gerecht (der Sender hat keine Bestätigung
  bekommen); festgehalten, nicht geändert.
- **Eigene Echos zählen in `getRxRepeatedFrames()`** mit, wenn sie als Wiederholung gekennzeichnet sind (R = 0, I52) -
  der Wiederholungsfilter prüft auch Echos.
- **Überlauf (L62)**: hält die Hauptschleife lange genug an, läuft der Ausgabering des Chips über; der Treiber findet
  das abgeschnittene Telegramm ungültig (`getRxInvalidFrames()`), synchronisiert neu und empfängt das nächste richtig;
  die Taktstatistik misst die Pause.
- **Stummer Chip (I55)**: `setMute(true)` wirkt am Treiber wie ein Spannungsausfall - Verbindungsverlust nach der
  Frist.

## Linie von Virtual über TCP: `Bus::Tcp` (Schritt 6)

Klasse `Bus::Tcp` (`src/TPUart/Emulator/Bus/Tcp.h/.cpp`), Tests in `test/test_tpuart/test_emulator_tcp.cpp`. Grundlage sind die Entscheide in Issue #92 vom 2026-12-05 (TCP als Transport, `Bus::Tcp` quittiert alles selbst, externer Zugang je Linie, nur IP und Port, mehrere Emulatoren an einem `Bus::Tcp`).

### Nur auf dem Host

Windows (Winsock) und POSIX (Linux, macOS). Unter `ARDUINO_ARCH_RP2040`, `ARDUINO_ARCH_ESP32` und `ESP_PLATFORM` ist die
Datei leer (`TPUART_EMULATOR_TCP` = 0, von außen überschreibbar) - `pico_test` und `esp32_test` übersetzen unverändert.
Unter Windows mit MinGW/gcc muss `ws2_32` gelinkt werden: in `native_test` hängt `scripts/native_winsock.py` (als
`extra_scripts`) es nur unter Windows an, weil `#pragma comment(lib, ...)` nur MSVC kennt (für MSVC steht es trotzdem in
`Tcp.cpp`) und ein festes `-lws2_32` unter Linux scheiterte. **Ein Host-Projekt, das `Bus::Tcp` mit MinGW unter Windows
nutzt, muss `ws2_32` selbst linken.** Unter POSIX braucht es nichts.

### Einstellungen und Plätze

- Konstruktor `Tcp(port, ip = "127.0.0.1")`: **Port ist Pflicht**, die IP numerisch (v4 oder v6, `AI_NUMERICHOST` - eine
  Namensauflösung könnte blockieren). Keine Kennung.
- `attach(chip, name = nullptr)`: feste Plätze `TPUART_EMULATOR_BUS_SLOTS` (derselbe Schalter wie bei `Local`, Vorgabe 4),
  kein Heap. **Jeder Platz hat seine eigene TCP-Verbindung** und ist für Virtual ein eigener Teilnehmer; `Bus::Tcp` liefert
  zwischen seinen Plätzen nichts quer, die Verteilung macht Virtual (jede Verbindung bekommt alles außer dem eigenen). Der
  Name (UTF-8, 1-32 Byte, länger -> `attach()` liefert `false`) ist je Platz optional; mit Namen geht `00h` Hallo als
  **allererste Nachricht** hinaus, nach jedem Neuaufbau erneut, ohne Namen gibt es kein Hallo. `attach()` schaltet den
  Chip stromlos (ein wartendes Telegramm verfällt damit) und gibt ihm dann die Linie.
- `detach(chip)` schließt die Verbindung und hängt ab, die Busspannung des Chips bleibt, wie sie ist. Der Destruktor
  schließt alle Verbindungen und hängt alle ab - die Tcp also **vor** den Emulatoren zerstören oder diese vorher abhängen.
- Abfragen: `state(chip)` (`Detached`, `Waiting`, `Connecting`, `Connected`), `counters(chip)` (siehe unten),
  `queued(chip)` (Bytes im Sendepuffer, noch nicht an den Socket übergeben).
- Puffer je Platz, fest: Empfang `TPUART_EMULATOR_TCP_RX_BUFFER` (Vorgabe 1024, mindestens eine längste Nachricht),
  Senden `TPUART_EMULATOR_TCP_TX_BUFFER` (Vorgabe 2048, mindestens Hallo und eine längste Nachricht).

### Antrieb: `loop()`

Der Emulator hat keine Uhr und keine Threads; `Bus::Tcp` hat `loop()`, das der Host regelmäßig ruft (neben `tick()`/`loop()`
seines `DataLinkLayer`). Darin, je Platz: Verbindungsaufbau (nicht blockierend; Abschluss ohne Wartezeit über `poll()`
unter POSIX - `select()` wäre dort für Deskriptoren ab `FD_SETSIZE` undefiniert - und `select()` unter Windows, dessen
`fd_set` diese Grenze nicht hat und das einen abgewiesenen Aufbau verlässlich als Ausnahme meldet; ob er gelang, sagt
`SO_ERROR`), Schreiben, Lesen, Zerlegen, Zustellen, Schreiben. **Nichts blockiert**, alle Sockets sind nicht blockierend;
eine Teilsendung bleibt im festen Sendepuffer und geht im nächsten Durchlauf weiter. `TCP_NODELAY` ist an; SIGPIPE wird
mit `MSG_NOSIGNAL` (Linux) bzw. `SO_NOSIGPIPE` (macOS) vermieden.

**Wartezeit vor dem Neuaufbau**: `TPUART_EMULATOR_TCP_RECONNECT_MS` (Vorgabe 1000) aus `millis()` - die einzige Uhr im
Emulator. Der erste Versuch nach `attach()` läuft ohne Wartezeit, ein gescheiterter Versuch wartet ebenso. Eine eigene
Frist für den Verbindungsaufbau gibt es nicht (das wäre eine zweite Uhr); ein Aufbau, der nicht antwortet, endet mit der
Frist des Betriebssystems.

### Nachrichten

`[Länge, 2 Byte big-endian][Typ][Nutzdaten]`, die Länge zählt Typ und Nutzdaten; zerlegt wird über Stückgrenzen hinweg und
mehrere Nachrichten in einem Stück.

| Typ | Richtung | Wirkung |
|---|---|---|
| `00h` Hallo | hinaus, nur mit Namen | herein: ignoriert, gezählt (`_ignored`) |
| `01h` Telegramm | beide | herein (1...263 Oktette): `busTelegram()`; hinaus: jedes eigene Telegramm des Emulators |
| `02h` Quittung | nie hinaus | herein: ignoriert, eigens gezählt (`_acknowledgesIgnored`), erreicht den Chip nicht |
| `03h` Busspannung | herein | genau ein Byte `00h`/`01h` -> `busVoltage()` des Chips dieses Platzes |
| andere | - | ignoriert, gezählt (`_ignored`) |

Falsche Längen zählen ebenfalls als `_ignored`: Länge 0 (überlesen werden die zwei Längenbytes), Länge über 1 + 263 (die
ganze Nachricht wird überlesen, auch über Stückgrenzen, damit die Zerlegung dahinter wieder stimmt), `01h` ohne Nutzdaten,
`03h` nicht genau ein Byte `00h`/`01h`. Anders als Virtual (das bei Länge 0 oder Überlänge schließt) bleibt `Bus::Tcp`
dabei verbunden. Hinaus gehen nie mehr als 263 Byte Nutzdaten.

### Quittungen: Auto-Ack

- **Eigenes Telegramm**: geht als `01h` in den Sendepuffer und wird **noch im Aufruf von `telegram()` mit `CCh`
  quittiert** - eine Antwort von Virtual gibt es nicht. Das gilt für **jedes** Telegramm, das hinausgeht ("der virtuell
  BUS:TCP muss automatisch alles acken", AUTOACK: "`L_Data.con` ist immer positiv"), auch für einen ungültigen Rahmen. Über TCP gibt es damit weder Wiederholungen noch Arbitrierung;
  der Emulator gibt trotzdem erst das ganze Echo aus und dann `L_Data.con` (Schritt 4). Gesendet wird erst in `loop()`:
  im Rückruf kein Socketaufruf, also auch kein Verbindungsabbruch mitten im Senden des Emulators.
- **`FFh` statt `CCh`** ("niemand quittiert", der Emulator wiederholt sofort über seinen NACK-Zähler und meldet zuletzt ein
  negatives `L_Data.con`) nur, wenn das Telegramm gar nicht hinauskommt - keine Verbindung (dann auch keine Spannung),
  Abbruch erkannt, Sendepuffer voll. Gezählt in `_unconfirmed`.
- **Grenze: ein ungültiger Rahmen wird positiv bestätigt.** Einen Rahmen, den Virtual nicht als TP1-L_Data-Rahmen annimmt
  (`tp1ToCemi` in `bus/tp1-frame.mjs`: 8...263 Oktette, L_Data-Steuerbyte, Länge wie laut Kopf, Prüfsumme), verwirft und
  zählt Virtual; der Host sieht trotzdem ein positives `L_Data.con`, und es gibt keine Wiederholung. Am echten Bus nähme
  ihn kein Empfänger an, der Chip wiederholte und meldete zuletzt ein negatives `L_Data.con`. Bewusst so (Entscheid des
  Anwenders, Review Task 7, I1); der Treiber schickt nur Rahmen, die er selbst zusammensetzt.
- **Antwort des Emulators auf ein Telegramm von Virtual**: geht nicht hinaus, wird gezählt (`_acknowledgesDiscarded`).

### "Linie frei"

Weil Virtual Quittungen nur an den Sender schickt (in v1 gar keine), erfährt ein Chip über TCP nicht, wann die Linie nach
einem fremden Telegramm wieder frei ist. **`Bus::Tcp` liefert ihm `busAcknowledge(FFh)`, sobald er auf das fremde
Telegramm geantwortet hat** (sein `acknowledge()`): ein Telegramm, das der Host im Quittungsfenster geschrieben hat, geht
dann hinaus und kommt über `telegram()` sofort bestätigt zurück. `FFh` erscheint nie als Byte am Host (auch nicht im
Busmonitor). Zugestellt wird das in `loop()`, nicht im Rückruf `acknowledge()` (der kommt meist aus `hostRead()` des
Treibers). Eine Antwort ohne offenes Telegramm hat nichts abzuschließen und wird nur gezählt.

**Ein Telegramm von Virtual wird erst zugestellt, wenn der Chip auf das vorige geantwortet hat und "Linie frei" bei ihm
ist** - bis dahin wartet es samt allem dahinter im Empfangspuffer (die Reihenfolge bleibt; ist der Puffer voll, bleibt der
Rest im Socket). So läuft nie ein Telegramm in ein offenes Quittungsfenster, und der Ausgabepuffer des Chips fasst immer
ein ganzes Telegramm. Antwortet der Chip sofort (Host hört nicht zu, Busmonitor), gehen mehrere in einem Durchlauf. Liest
der Host gar nicht mehr (Hauptschleife steht, Host aber "hört zu"), staut sich der Strom bis in den Socket und Virtual -
anders als am echten Chip, dessen Ausgabe überliefe.

### Busspannung und Verbindungsabbruch

- Je Verbindung: **aus, bis Virtual `03h 01h` schickt** - erwartet direkt nach dem Verbindungsaufbau, nicht erst nach dem
  Hallo. Danach folgt jeder Wechsel (`03h 00h` z. B., wenn das Gerät in Virtual abgeklemmt oder der Zugang abgeschaltet
  ist; dann bleibt der Chip stromlos und still).
- **Abbruch** (Virtual schließt, Fehler beim Lesen oder Schreiben): Socket zu, beide Puffer leer, **nur der Chip dieses
  Platzes wird stromlos** (`busVoltage(false)` - ein offenes Fenster verfällt mit `FFh`, das verworfen wird), dann die
  Wartezeit, dann der Neuaufbau samt Hallo. Die Busspannung bleibt aus bis zum nächsten `03h`. Am Treiber wirkt das wie
  ein Spannungsausfall (Verbindungsverlust nach seiner Frist, `U_Reset.ind` bei der Rückkehr). Was vor dem Abbruch schon
  empfangen war, wird zwar noch im selben `loop()` zerlegt und zugestellt, soweit es das Warten auf die Antwort
  erlaubt - das anschließende Stromlosschalten löscht es aber aus dem Ausgabepuffer des Chips, bevor der Host es lesen
  kann. Am Host kommt davon also nichts an.

### Die zwei Risiken aus Schritt 4 - wie sie behandelt sind

- **Rekursion bei nicht gezählten Neusendungen: strukturell ausgeschlossen.** `busTelegram()` und "Linie frei" kommen
  ausschließlich aus `loop()`, nie aus `telegram()` oder `acknowledge()` heraus; `telegram()` gibt nur die eigene Quittung
  zurück. Weil die Quittung synchron kommt, steht ein Chip an `Bus::Tcp` nie über einen Aufruf hinaus im Zustand
  "gesendet" - eine verlorene Arbitrierung (fremdes Telegramm vor der eigenen Quittung) kann gar nicht entstehen. Die
  synchrone Kette `FFh` -> Wiederholung -> `telegram()` ist durch den NACK-Zähler begrenzt.
- **Verworfen, aber bestätigt: der beschriebene Fall kommt mit v1 nicht vor, zwei Reste bleiben.** Der Fall (Virtual
  wartet noch auf die Antworten anderer und verwirft das Telegramm) entfällt: seit dem Auto-Ack-Entscheid wartet die
  Linie von Virtual auf niemanden und verteilt synchron - es gibt keinen Zustand, in dem sie ein Telegramm wegen
  Arbitrierung verwirft. Es bleiben:
  - **ungültige TP1-Rahmen**: Virtual verwirft und zählt sie, der Host sieht ein positives `L_Data.con` (Grenze unter
    "Quittungen: Auto-Ack" - bewusst, weil das Auto-Ack ausdrücklich alles bestätigt);
  - **Abbruch**: ein Telegramm, das im Sendepuffer oder im Socket liegt, wenn die Verbindung abbricht, ist positiv
    bestätigt und doch verloren. Am Treiber folgt der Abbruch als Spannungsausfall; das Telegramm kommt nicht nach.

### Zähler (`counters(chip)`, seit dem Anhängen)

`_connects` (gelungene Aufbauten), `_telegramsIn` (zugestellte `01h`), `_telegramsOut` (`01h` in den Sendepuffer gelegt),
`_unconfirmed` (eigene Telegramme mit `FFh`), `_acknowledgesDiscarded` (verworfene Antworten des Emulators),
`_acknowledgesIgnored` (`02h` von Virtual), `_ignored` (Hallo von der Linie, unbekannte Typen, falsche Längen).

### Tests (nur nativ)

Das Gegenüber ist ein Loopback-Server im Testprozess (Port 0 -> `getsockname`), nicht blockierend, und verhält sich wie
Virtual: `03h` direkt nach dem Annehmen, jedes `01h` an alle Verbindungen außer dem Absender; es kann die Spannung schalten,
eine Verbindung schließen, das Lesen anhalten und Müll oder Stücke schicken. Alles läuft in einer Schleife (Treiber,
`tcp.loop()`, Gegenüber), nichts schläft. Gewartet wird mindestens eine kleine Schrittzahl **und** mindestens 300 ms echte
Zeit, bevor ein Fall scheitert - im Erfolgsfall endet die Schleife sofort; die echte Zeit als Untergrenze macht die Fälle
unabhängig davon, wie schnell ein System Loopback-Bytes zustellt (unter WSL mit gespiegeltem Netz dauerte ein abgewiesener
Aufbau mitunter länger als die reine Schrittgrenze). Die Wartezeit vor dem Neuaufbau überspringt der Fall, indem er die
gestellte Uhr weiterdreht. Welche Verbindung zu welchem Emulator gehört, erkennt das Gegenüber am Namen im
Hallo - die Reihenfolge des Annehmens muss nicht die des Anhängens sein (unter Linux beobachtet). Zusammen kosten die
Fälle nativ unter 0,1 s.

| Fall | Inhalt |
|---|---|
| G31 | ohne Namen: kein Hallo, verbunden, Spannung erst mit `03h 01h` (`U_Reset.ind`); mit Namen: Hallo als Erstes, das Telegramm danach; Name über 32 Byte abgewiesen |
| G32 | `01h` herein, byteweise zum Host; die Antwort (ACK über `U_Ackn.req`) geht nicht hinaus, es geht gar nichts zurück, sie wird gezählt |
| G33 | eigenes Telegramm als `01h` hinaus, Echo und positives `L_Data.con` schon vor `loop()`; auch ein Rahmen mit falscher Länge laut Kopf: ein Echo, positives `L_Data.con`, genau einmal und unverändert bei Virtual |
| Linie frei | eigenes Telegramm aus dem Quittungsfenster wartet, geht nach der Antwort im nächsten `loop()` hinaus; ein zweites Telegramm von Virtual aus demselben Stück wird erst danach zugestellt |
| G34 | sieben ungültige Nachrichten in einem Stück (Länge 0, überlang, `01h` leer, `03h` mit zwei Bytes, `03h 02h`, Hallo, Typ 7) ignoriert und gezählt, das Telegramm dahinter unversehrt; eines Byte für Byte |
| G35 | `03h` aus/an; Abbruch = aus, kein Versuch vor der Wartezeit, Neuaufbau mit Hallo, aus bis zum nächsten `03h`; abgeklemmt (`03h 00h` nach dem Aufbau): stromlos und still |
| G36 | `02h` ignoriert und eigens gezählt, erreicht den Chip auch im Busmonitor nicht |
| Gescheiterter Aufbau | nur POSIX (unter Windows dauert ein abgewiesener Aufbau auf Loopback rund 2 s, der Fall ist dort übersprungen): niemand lauscht, der Aufbau scheitert (`poll()`/`SO_ERROR`), kein Versuch vor der Wartezeit, obwohl wieder jemand lauscht, danach verbunden und mit Spannung |
| Teilsendung | das Gegenüber nimmt mit kleinem `SO_RCVBUF` an und liest nicht: der Socket nimmt irgendwann nichts mehr, der Rest bleibt im Sendepuffer, ist der voll, gibt es `FFh` (gesendet wird bis dahin, nicht eine feste Zahl); danach kommt jedes angenommene Telegramm genau einmal, in Reihenfolge und unversehrt an |
| Mehrere Emulatoren | zwei Treiber + NCN5130 an einem `Bus::Tcp`, je eigene Verbindung: A -> B und B -> A, jeweils nicht beim Absender, sofort positiv bestätigt; Abbruch von A macht nur A stromlos |
| Durchstich | `test_tcp_against_virtual`: übersprungen, außer `TPUART_EMULATOR_VIRTUAL=host:port[:name]` ist gesetzt (IPv4); dann hängen sich zwei Geräte an einem `Bus::Tcp` an den externen Zugang (A: Treiber + NCN5130 als 1.1.201, B: Treiber + TPUART2 als 1.1.202), A schickt ein GroupValueWrite an 7/7/7, B eines an 7/7/6: je positives `L_Data.con`, genau ein Empfang beim anderen, keiner beim Absender. Danach Mithören bis `TPUART_EMULATOR_VIRTUAL_SECONDS` (Vorgabe 7) und Bericht. Der optionale Name geht mit `-A`/`-B` als Hallo hinaus |

Unter Linux (WSL, g++ 13) läuft die ganze Sammlung samt dieser Fälle ebenfalls grün; macOS ist nur dem Code nach
berücksichtigt (`SO_NOSIGPIPE`), nicht geprüft.

## Was ohne Uhr nicht nachgebildet werden kann

Die Entscheidung "keine Uhr" ist richtig und steht fest. Sie kostet aber Nachbildbarkeit, und das
gehört aufgeschrieben, damit niemand später einen Testfall dafür sucht:

- **Die Quittungsfristen** (1,7 ms / 2,8 ms) - ersetzt durch das strukturelle Fenster "vor dem
  letzten Telegrammbyte".
- **Die Wartezeiten vor einer Wiederholung** (50 / 150 Bitzeiten Busruhe) und die
  Quittungs-Zeitüberschreitung (30 Bitzeiten) - der Emulator wiederholt sofort.
- **Der Busy-Modus des Siemens-Chips endet von selbst nach 700 ms** (TP-UART 2 S. 22, TP-UART 2+
  S. 23 - *"for a fix period of 700 ms (+/- 10ms)"*). Der Emulator kann das nicht; sein Busy-Modus
  endet nur durch `U_ResetBusyMode`, ein `U_Ackn.req` oder einen Reset. Die Library hat dafür ihren
  eigenen Zeitgeber (`TPUART_BUSY_MODE_MS`, 700) - die Zahl stammt genau von hier -, Testfall 10
  prüft also die Library-Seite, nicht die Chip-Seite. **Der NCN kennt diese Selbstrücknahme nicht**:
  dort endet BUSY nur über `U_QuitBusy.req`, ein `U_Ackn.req` oder einen Reset (S. 35).
- **Der 40-Bitzeiten-Hochlauf nach einem Reset** (NCN: SYNC bis 40 Tbit Busruhe, S. 31; Siemens:
  5,42 ms mit `TxD = 0`, S. 20). Der Emulator antwortet sofort mit `U_Reset.ind`. Die Nullbytes, die
  dabei auf der echten Strecke entstehen und die `searchBaudRate()` ausdrücklich überspringt
  (`docs/agents/Connection.md`), erzeugt er nicht von selbst - siehe die offenen Fragen.
- **Die 2,6-ms-Pause am Telegrammende.** Der Emulator liefert ein Byte je Lesezugriff und hört
  danach auf; die Pause entsteht dadurch von selbst, dass die TPUart weiter tickt und nichts mehr
  findet. Gemessen wird sie also weiterhin von der TPUart - nur eben gegen eine Stille, die kein
  Zeitverhalten hat.

## Bewusste Vereinfachungen der Umsetzung

Was die Klassen in `src/TPUart/Emulator/` (Kern `Abstract`, Chips `Ncn5120` und `Tpuart2`, Linien `Bus::Local` und
`Bus::Tcp`) über
die Datenblätter hinaus festlegen oder bewusst weglassen:

- **CRC-CCITT und MARKER werden gemerkt, aber nicht ausgegeben.** `U_Configure.req` setzt die Bits,
  `U_Configure.ind` meldet sie; die zwei CRC-Bytes hinter einem Telegramm und das `U_FrameEnd.ind`
  samt verdoppeltem `CBh` bildet der Emulator nicht nach. Die Library schaltet beides nie ein.
- **Falsche Baudrate = Schweigen.** Passt die Baudrate von `hostBegin()` nicht zur gestrappten
  Hostbaudrate, verwirft der Chip die Host-Bytes und liefert nichts. Ein echter Chip lieferte Müll;
  Schweigen ist die einfachere Nachbildung und für die Baudratensuche gleichwertig (kein `U_Reset.ind`).
  Vor `hostBegin()` und nach `hostEnd()` gilt dasselbe; `hostBegin()` verwirft außerdem einen halb
  empfangenen Dienst.
- **Stummschalten** (`setMute(true)`, Testhaken) verwirft auch schon wartende Ausgabe; solange der Chip
  stumm ist, ist nichts lesbar.
- **Fehlerbits bleiben nicht stehen.** Ein Fehler erzeugt sofort ein ungefragtes `U_State.ind` (PE
  `17h`, RE `47h`); `U_State.req` antwortet immer `07h`.
- **Ein Dienst wird erst vollständig gelesen, dann angenommen oder abgelehnt.** Die Länge folgt allein
  aus dem ersten Byte; ein nach Tabelle 11 ignorierter oder abgelehnter Dienst verschluckt also seine
  Folgebytes, statt sie als neue Befehle zu lesen. Ein unbekannter Opcode endet sofort mit PE - außer im
  Busmonitor, wo der Chip auch ihn still ignoriert (die Busmonitor-Spalte führt nur bekannte Dienste).
- **`80h` mit Offset ist `U_L_DataCont.req` - abgeleitete Festlegung, NICHT an der Hardware bestätigt.**
  Läuft ein Telegramm und ist der Offset nicht 0, schreibt `80h` + Datenbyte die Position `offset * 64`.
  Mit Offset 0 oder ohne laufendes Telegramm bleibt `80h` `U_L_DataStart.req`. Grund: sonst wären die
  Positionen 64, 128, 192 und 256 unerreichbar und die 263 Oktette, die NCN5130 S. 42 verspricht, nicht zu
  senden; der Bereich `81h`-`BFh` der Tabelle 12 beschreibt den Offset 0. Genau so schreibt auch der
  Treiber diese Positionen (`Transmitter.cpp`). Der Anwender misst das Verhalten am NCN5130 nach.
- **`U_L_DataStart.req` leert den Telegrammpuffer.** Nicht beschriebene Positionen sind damit `00h` statt
  undefiniert.
- **Ein abgelehntes `U_L_DataEnd.req`** (`l < 7` ohne Offset, Prüfsumme jenseits der Grenze) verwirft das
  laufende Telegramm, wie eine falsche Prüfsumme.
- **Nullbytes nur nach einem echten Reset.** `setResetNullBytes()` stellt sie vor das `U_Reset.ind` von
  `U_Reset.req`, `restart()` und später der Rückkehr der Busspannung. Das `U_Reset.ind`, mit dem
  `U_ExitStopMode.req` die Rückkehr nach NORMAL bestätigt, kommt ohne sie - das ist kein Reset, Adresse
  und Zähler bleiben.
- **`U_SetBusy.req` setzt den Busy-Modus auch ohne Auto-Quittung** (er erscheint dann im
  `U_Configure.ind`); wirken kann er erst mit ihr. **Register-Schreiben** wird gespeichert, seine
  Wirkung (Watchdog, Regler, Sleep beim 5120) nicht nachgebildet.
- **Siemens (`Tpuart2`): `U_ActivateCRC` (`25h`) wird nur gemerkt**, die CRC-Ausgabe nicht nachgebildet; der
  BUSY-Modus endet nicht nach 700 ms. Ein `U_L_DataStart.req` mit Rahmenformat `01` im Steuerbyte ist PE
  und beginnt kein Telegramm (Bild 26, S. 31); ein laufendes bleibt dabei unberührt (das Datenblatt sagt
  dazu nichts). Im Busmonitor wirkt allein `U_Reset.req`, auch unbekannte Opcodes bleiben still. `U_L_DataEnd.req`
  mit `l < 7` (`40h`-`46h`) ist wie beim NCN PE und verwirft das Telegramm. Die Variante (2 / 2+) wird nur
  gemerkt und ist über `variant()` abfragbar.
- **Empfang: das Steuerbyte vom Bus wird nicht geprüft.** NCN5130 S. 50 sagt, der Chip prüfe es und gebe es nur
  weiter, wenn es stimmt; der Emulator reicht jedes Telegramm transparent durch. Ein falsches Steuerbyte zählt nur
  als Rahmenfehler (NAK, wenn adressiert - adressiert ist es dann allerdings nur über ein `U_Ackn.req`). Die Linie
  liefert ohnehin nur, was ein Emulator oder der Test hineinlegt.
- **Empfang: der Busmonitor reicht jeden Quittungswert außer `FFh` weiter**, ohne gegen das Muster `x x 0 0 x x 0 0`
  zu prüfen. Die Linie erzeugt nur `CCh`, `0Ch`, `C0h`, `00h` (UND) und `FFh`.
- **Empfang: Fenster schließen strukturell, nicht zeitlich.** Siehe "Empfang im Emulator" oben: `hostFlush()`,
  `hostEnd()`, `hostBegin()`, das nächste Telegramm und ein Reset schließen ein offenes Quittungsfenster; ein Reset
  antwortet `FFh`.

## Abgleich mit dem, was der Treiber tatsächlich sendet

Vollständige Liste (aus `DataLinkLayer.cpp`, `Transmitter.cpp`): `U_Reset.req`, `U_State.req`,
`U_SystemState.req` (nur NCN), `U_StopMode.req`/`U_ExitStopMode.req` (nur NCN),
`U_IntRegRd.req` mit Registernummer 0-7 und `U_IntRegWr.req` mit 0-3 (nur NCN), `U_SetAddress`,
`U_SetRepetition`/`U_MxRstCnt`, `U_SetBusy`/`U_QuitBusy`, `U_Busmon.req`, `U_Ackn.req`,
`U_L_DataOffset.req` (nur NCN), `U_L_DataStart/Cont/End.req`.

**Nie gesendet werden `U_Configure.req` und `U_PollingState.req`** (`docs/agents/Connection.md`,
`docs/agents/Receiver.md`). Der Emulator muss beide trotzdem kennen: `U_Configure.req` ist der
Dienst, den Dom's Vorlage verschluckt, und ohne ihn ließe sich Testfall A2 (`U_Configure.ind` beim
NCN) nicht gegen den Fall "der Chip meldet ungefragt" abgrenzen; `U_PollingState.req` gehört zur
Servicetabelle und muss wenigstens in der richtigen Länge überlesen werden, sonst wären die drei
Folgebytes neue Befehle.

**Die Register liest der Treiber außerhalb des dokumentierten Bereichs.** Tabelle 12 gibt
`U_IntRegRd.req` als `38-3B` an (zwei Adressbits), die Library maskiert mit drei Bits und liest
RevID auf `0x3D` - am NCN5130 bestätigt (`docs/agents/Connection.md`). Der Emulator dekodiert
deshalb drei Bits.

## Was die Datenblätter nicht entscheiden - und wie entschieden wurde

Diese Punkte sind aus den fünf Dokumenten **nicht** herzuleiten. Geraten wird hier nichts; jede
Festlegung trägt ihren Ursprung.

1. **Arbitrierungsverlust: was sieht der Host genau?** Keines der fünf Dokumente beschreibt die
   Bytefolge an den Host, wenn der Chip den Buszugriff verliert.
   **Entschieden (Anwender, 2026-12-05): volles Echo, dann das fremde Telegramm, dann die
   Neusendung.** Der Host sieht also der Reihe nach: das vollständige Echo des eigenen Telegramms,
   die vollständigen Oktetts des fremden Telegramms, das zweite Echo des eigenen Telegramms mit
   gelöschtem Wiederholungsbit, und schließlich `L_Data.con`. **Kein Teil-Echo**, keine
   Statusmeldung dazwischen.
   Das passt zur Bauart des Emulators (er arbeitet telegrammweise, das Echo ist beim Eintreffen des
   fremden Telegramms längst draußen) und zu `RxState::FrameAck`, das den Anfang eines neuen
   Telegramms als Ende des Wartens kennt und das Byte danach neu verarbeitet
   (`docs/agents/Transmitter.md`): das eigene Telegramm wird ohne Bestätigung gemeldet, das fremde
   normal empfangen, und das Wiederholungsecho erkennt `isEcho()` erneut als eigenes, weil es das
   Wiederholungsbit beim Vergleich ausnimmt.
   **Umgesetzt in Schritt 4** (Abschnitt "Arbitrierung verloren - Lesart"): das fremde Telegramm bekommt sein eigenes
   Quittungsfenster, die Neusendung kommt nach der Quittung der Linie darauf und zählt nicht als Wiederholung.
2. **Was liefert ein NCN5120 bei `U_IntRegRd.req` auf `0x3D`?** Der 5120 hat kein RevID-Register
   (seine Liste führt nur WD, ACR0, ACR1, ASR0 - S. 51). Dasselbe gilt für die nicht vergebenen
   Adressen 4, 6 und 7 auf allen drei NCN.
   **Bleibt offen (Anwender, 2026-12-05): wird bei Gelegenheit an der Testhardware nachgemessen.**
   Bis dahin antwortet der Emulator dort `00h` - ausdrücklich **provisorisch**, damit der Treiber
   nicht in `_awaitRegisterValue` hängt und das nächste Byte frisst. **Kein Testfall darf diesen
   Wert festnageln**, solange die Messung aussteht; er beschreibt keine bekannte Chipeigenschaft.
3. **8-Bit-UART-Modus (8N1, mit `U_FrameState.ind`).** **Entschieden (Anwender, 2026-12-05): nein.**
   Der Emulator bildet nur den Modus ab, in dem diese Library die Chips fährt (8E1 = 9-bit
   UART-Mode). `U_FrameState.ind` wird nie gesendet.
4. **Nullbytes vor `U_Reset.ind`.** Auf der echten Strecke liegt `TxD` nach einem Reset auf 0, bis
   der Bus 40 Bitzeiten ruht (Siemens S. 20); am Host entstehen dabei Nullbytes, die
   `searchBaudRate()` ausdrücklich überspringt (`docs/agents/Connection.md`).
   **Entschieden in dieser Sitzung: als abschaltbarer Testhaken, Vorgabe aus.** Der Pfad "`0x00`
   überspringen" wird sonst von nichts geprüft, und ein Zähler am Emulator kostet fast nichts. Im
   Normalbetrieb und im Host-Lauf bleibt er aus, weil er dort nur Bytes erzeugte, die niemand will.
5. **`U_Ackn.req` während des eigenen Sendens.** `docs/agents/Transmitter.md` hält fest, dass der
   Chip es verwirft; in den Datenblättern steht das nicht.
   **Entschieden in dieser Sitzung: verwerfen**, wie dort beschrieben. Die Library setzt seit
   `isEchoPrefix()` ohnehin keines mehr für das eigene Echo ab, der Fall ist also nur über einen
   Testfall erreichbar - und dort soll er das dokumentierte Verhalten zeigen
   (`test_send_acknowledge_request_and_second_start_during_own_send`).
6. **Baudraten der Siemens-Chips.** Der TP-UART 2 läuft laut Tabelle 1 (S. 5) mit **19,2 kBd
   (BDS = 0) oder 9,6 kBd (BDS = 1)**, der TP-UART 2+ mit 19,2 oder 115,2 kBd. `begin(BcuType::
   Tpuart2)` probiert nur 19200, erreicht also nur die jeweils eine Strapping-Variante. Das ist eine
   Eigenschaft der Library, keine des Emulators; **ob daran etwas geändert wird, ist offen** und
   gehört dem Anwender. Der Emulator bildet beide Varianten ab und ist davon unabhängig.
7. **TPUART2 und TP-UART 2+ sind nicht unterscheidbar.** Beide Dokumente geben als
   `U_ProductID.response` nur "Release a: 0100 0001" an (S. 21 bzw. 22), und `bcuChip()` leitet den
   Siemens-Chip ohnehin allein aus dem `BcuType` ab (`docs/agents/Connection.md`).
   **Entschieden (Anwender, 2026-12-05): Testfall A1 prüft für beide Varianten nur, dass die
   Verbindung zustande kommt und `bcuChip()` `Tpuart2` meldet.** Die Variante wird im Emulator nur
   gemerkt (`variant()`) und steuert nichts; die Baudrate ist ein eigenes Konstruktorargument. Eine
   abweichende ProductID zu erfinden wäre ein Verlassen des echten Chipverhaltens und ist
   ausgeschlossen.
