# History.md - Zurückgestellt, frühere Fehler, offene Punkte

Teil von `AGENTS.md`.

Ausdrücklich zurückgestellt (Entscheidung des Anwenders, nicht vergessen):
- **Auf eine negative Bestätigung zu reagieren.** Sie ist sichtbar (kein `DATA_CON`-Flag), löst aber
  nichts aus. Beachte, dass der Chip von sich aus bereits bis zu (NACK + BUSY + 1) mal wiederholt; eine
  negative Bestätigung heißt, dass *diese* erschöpft sind, ein weiterer Versuch ist also eine
  Entscheidung der Anwendungsebene, nicht des Datalink Layers.
- Die Deutung der Steuerbytes ist nur teilweise fertig. `handleControlEntry()` wertet
  `U_SystemStat.ind` und die Fehlerbits von `U_State.ind` aus; es fehlen noch `U_Configure.ind` (die
  Modusflags des Chips) und `L_Data.con`. Beachte, dass der Haken die Flags des Eintrags nicht
  übergeben bekommt, ein von einer Pause abgeschnittenes `U_SystemStat.ind` (das *sehr wohl* als
  `INVALID` markiert ist) lässt sich dort also noch nicht unterscheiden.
- Paritäts-/Framingfehler werden nirgends sichtbar. Die DMA liest nur das untere Byte des `DR` und
  verwirft damit die Fehlerbits des PL011, und `overflow()` schaut nur auf `OE` - während `rsr = 0`
  `PE`/`FE`/`BE` als Nebenwirkung löscht. Auf dem ESP32 gibt es ohne Ereigniswarteschlange keinen Weg
  an `UART_PARITY_ERR`/`UART_FRAME_ERR`. KNX läuft mit gerader Parität, ein Paritätsfehler zeigt sich
  derzeit also nur als CRC8-Fehler (~1/256 Restrisiko, dass er durchrutscht).
- Unterstützung für erweiterte CRC16 (NCN5120 CRC-16/CCITT oder TPUART2 CRC-16/SPI) - die Schicht geht
  ausschließlich von einfacher CRC8 aus, und **das ist eine Entscheidung, keine Lücke**. Sie sichert
  **den UART zwischen Chip und Host, nicht den Bus** - das Datenblatt ist da deutlich ("Optional CRC on
  UART to the Host", S. 1; "when active, NCN5130 accompanies every received frame with a 2-byte
  CRC-CCITT value", S. 40). Auf dieser Strecke gibt 8E1 bereits Parität je Byte, und was das überlebt,
  müsste immer noch die KNX-Prüfsumme passieren, die diese Schicht selbst prüft, ein verfälschtes
  Telegramm wird also als `INVALID` gemeldet statt verarbeitet. Dagegen stehen: zwei zusätzliche Bytes
  je Telegramm auf der Host-Strecke - genau der Engpass, der beim Tick-Intervall gemessen wurde - plus
  CRC16-Arbeit im Tick und zwei zusätzliche Bytes beim Empfangen.
  Das ist zugleich der Grund, warum der Reset im Verbindungsaufbau (`U_Reset.req`, `0x01`, siehe
  "Verbindungsaufbau" oben) über die Bestätigung der Baudrate hinaus zählt: eine frühere Sitzung oder
  ein ETS-Lauf kann den NCN5130 im Modus für erweiterte CRC hinterlassen, und ohne den Reset scheint
  jedes Telegramm zwei Bytes am Ende zu haben, die nicht dazugehören (genau dieses Bild trat während
  der Entwicklung auf und wurde so aufgeklärt).
- Das **Ergebnis** des `L_Data.con` auszuwerten. Es gibt den Sendeweg frei, aber sein MSB
  (positive/negative Bestätigung) wird nur protokolliert, nicht verarbeitet - eine negative Bestätigung
  sollte irgendwann eine Wiederholung auslösen.

## Fehler, die hier schon einmal gemacht wurden

Keiner davon steht noch im Code. Sie stehen hier, weil jeder von ihnen beim Lesen plausibel aussah
und erst am laufenden Bus auffiel - wer an denselben Stellen arbeitet, läuft in dieselbe Falle.

- `_busMonitorPending` wurde geschrieben, *nachdem* `queueControl()` den Versand veröffentlicht hatte,
  ein Tick in diesem Fenster rastete also den alten Wert - Chip-Zustand und `_busMonitor` liefen danach
  dauerhaft auseinander (Quittungen in eine passive Spur, oder nach einem Reset gar keine mehr).
  Behoben, indem der Modus aus dem tatsächlich gesendeten Code abgeleitet wird.
- Ringüberläufe im `RP2040` wurden nie gemeldet: die Selbstkorrektur in `read()` löschte die
  Zählerdifferenz, die `overflow()` danach prüfte, der Zweig war also tot und ein stehengebliebener
  Hauptloop verlor Telegramme unsichtbar. Behoben mit einer Rastung.
- Dieselbe Korrektur sprang zum *neuesten* Byte und verwarf damit einen vollen Ring noch gültiger
  Daten, was den Verlust um die Puffergröße vervielfachte.
- `sendAcknowledge()` benutzte `>`, wo der Grenzfall ("Telegramm bereits vollständig gepuffert") `>=`
  braucht.
- `L_Poll_Data.ind` wurde als 1-Byte-Steuerbyte zerlegt, was ein Phantomtelegramm und eine fremde
  Quittung auf dem Bus erzeugen konnte.
- **IRAM wurde einmal verworfen, weil nur der Höchstwert verglichen wurde.** Am Router brachten 85
  markierte Funktionen bei Max run nichts (344µs gegen 353µs), und die Begründung lautete, ein Pfad,
  der 2000-mal je Sekunde läuft, falle nicht aus dem Cache. Beides war falsch gelesen: der Höchstwert
  hängt an Treiberaufrufen und Quittungs-Callback, die ohnehin im Flash liegen, und zwischen zwei Ticks
  verdrängt anderer Code den Tick sehr wohl. Erst eine Messung von Mittelwert und Verteilung je Tick zeigte
  es - 38% der Leerlauf-Ticks bei 50-100µs, mit IRAM keiner (heutige Lösung: `DataLinkLayer.md`, Punkt
  "Leerlaufpfad liegt im RAM"). Die Lehre: für die Frage "wie teuer ist der Normalfall" ist ein Maximum
  das falsche Maß.
  **Und Tick-Werte nur im Release-Build vergleichen.** Die `develop`-Umgebungen erben aus OGM-Common
  `build_type = debug` und damit `-O0`: dort lagen Max run 1203µs (ack 793µs) und Deferred bei rund
  140 je Stunde - der vermeintliche Rückschritt der Library war ausschließlich der Build-Typ.
- **Eine Korrektur in genau diesem Review brach den Empfang und musste ihrerseits korrigiert werden**:
  `end()` wurde von `dma_channel_abort()` auf `dma_channel_cleanup()` umgestellt, um einen
  liegengebliebenen Fertig-IRQ-Status zu löschen. `cleanup()` fasst zusätzlich das CTRL-Register des
  Kanals an, und die Kanalkonfiguration lebte *nur* im Konstruktor - ab dem zweiten
  Baudratenkandidaten schrieb die DMA also nie wieder, und `isConnected()` blieb für immer falsch.
  Jetzt: `abort()` + `dma_channel_acknowledge_irq0()`, und `begin()` wendet die vollständige
  Kanalkonfiguration erneut an, der Empfang hängt also nicht mehr davon ab, was `end()` in Ruhe lässt.
  Die Lehre verallgemeinert sich: eine SDK-Hilfsfunktion, deren Name zur Absicht passt, hat nicht
  automatisch den richtigen Wirkungsbereich, und eine Änderung im RX-Datenpfad, die nur übersetzt, ist
  nicht getestet.

- **Eine Steuersequenz zwischen Echo und `L_Data.con` beendete das Warten.** `FrameAck` nahm an, nach
  dem Echo komme nur die Bestätigung oder ein Wiederholungsecho, und schloss bei jedem anderen Byte ab.
  Die Antwort auf die sekündliche Zustandsabfrage landet aber regelmäßig genau dort (gemeldet in
  OpenKNX/tpuart PR 2, am RP2040 mit NCN5130 gemessen: ~480µs vor dem `L_Data.con`). Das Telegramm
  ging ohne `DATA_CON` hinaus - für den knx-Stack ein Sendefehler -, und das positive `L_Data.con`
  dahinter landete als loses Steuerbyte. Derselbe Fehler steckte schon in 1.x
  (`processSearchBufferAcknowledge()` nahm das erste Byte nach dem Echo unbesehen als Quittung).
  Behoben, indem nur Bestätigung, Frist, Telegrammanfang und `U_Reset.ind` das Warten beenden und alles
  andere durch den Steuerdecoder läuft (`Transmitter.md`, "Das Warten in `FrameAck` endet nur auf vier
  Wegen").

## Offene Punkte / mögliche nächste Schritte

- Echte Adressfilterung hinter `registerCheckAcknowledge()`. Ohne registrierten Callback wird nichts
  quittiert; welche Ziele das Gerät als seine ansieht, muss der Aufrufer entscheiden.
- `TPUART_FRAME_WAIT_US`: 3000 gegen die 30-Bitzeiten-Toleranz der Quittung abwägen - eine
  Entscheidung, die am echten Bus zu treffen ist.
- RX-Puffer-Asymmetrie: RP2040 standardmäßig 256 Byte (`TPUART_RP2040_RX_BUFFER_EXP`), ESP32 512
  Treiberring plus 128 Byte FIFO. Der ESP32 meldet den Überlauf am vollen Ring, der RP2040 am überholten
  Leser.
- **`ArduinoSerial` ist weiterhin nur kompiliert, nie an echter Hardware gelaufen.** Es ist ein
  Kandidat für genau den Fehler, den der ESP32-Treiber hatte: ob der eingepackte Arduino-Kern
  Empfangenes stapelt, ist nicht geprüft, und die Pausenerkennung hängt daran.
- **`ESP32` ist am echten Bus verifiziert**: empfangen (31 Telegramme ohne Verlust), gesendet (263 Byte
  samt Echo, drei Wiederholungen, NACK), quittiert, Chip-Zustand gelesen. Nicht geprüft sind dort
  Busmonitor, Stop-Modus und die Umschaltung der Spannungsregler. Tick auf dem ESP32: Median 5µs,
  Maximum 44µs (RP2040: Median 1µs, Maximum 2µs) - der Abstand ist deutlich, aber weit innerhalb des
  500µs-Intervalls.
- Die Testsammlung läuft auf beiden Plattformen auf echter Hardware, prüft dort aber gegen den `Dummy`:
  verifiziert sind damit Protokoll und Zeitverhalten der Library, nicht die Interface-Klassen.
- **Der Busmonitor ist nie an einem echten Chip gelaufen.** Die neun Testfälle laufen gegen den `Dummy`,
  und die Wächter selbst sind aus Tabelle 11 des NCN5130-Datenblatts (S. 32) abgeleitet - gelesen, nicht
  gemessen. Offen ist damit vor allem, ob der Chip die dort als `I` geführten Dienste tatsächlich
  folgenlos verwirft, und ob `stopMode()`/`powerControl()` im Modus wirklich durchgreifen.
  **Der Stop-Modus selbst ist inzwischen belegt** - allerdings außerhalb des Busmonitors: der
  Registerzugriff beim Verbinden fährt den Chip hinein, liest dort seine Register und kommt über den Reset
  sauber heraus (am NCN5130 gelaufen). Was das nicht abdeckt, ist der Stop-Modus *im* Busmonitor.
  **`powerControl()` ist am Chip verifiziert**, über den SAVEB-Pfad der Anwendung: im `U_SystemStat.ind`
  verschwinden `V20V` und `VDD2`, während `VBUS` und `VFILT` gesetzt bleiben. Genau diese Kombination
  trennt die beiden Deutungen - die Busspannung war in Ordnung, die zwei Schienen wurden also abgeschaltet
  und sind nicht eingebrochen. Nach `powerControl(true)` stehen beide wieder.
- Poll-Slave-Betrieb (`U_PollingState.req`, beim NCN zusätzlich Auto-Polling über `U_Configure.req`)
  bewusst nicht umgesetzt - nur damit könnte das Gerät an einem Poll überhaupt teilnehmen.
  Empfangsseitig ist der Fall abgedeckt, und kein Verbraucher der Library kennt Polldaten.
- Kein Umgang mit dem NCN5130-Merkmal "FrameEnd mit Marker" (Verdopplung von `0xCB`-Bytes) - belegbar
  nicht erreichbar, solange `U_Configure.req` nie gesendet wird, aber nicht ausdrücklich abgesichert.
- Tote Codestellen, bewusst stehengelassen: beide Überladungen von `Frame::setAcknowledge()` (dieselbe
  Abbildung wie `acknowledgeFlags()` in der Schicht, aber mit abweichender Bedeutung - die eine löscht
  Bits vorher, die andere ODERt nur), `addFlags()`/`resetFlags()` sowie mehrere unbenutzte Konstanten
  in `Types.h`.

## Befunde aus dem Chip-Emulator (2.1.0)

Beim Testen des Treibers gegen den Emulator (`docs/agents/Emulator.md`) aufgefallen. **Es sind Befunde, keine Korrekturen:**
der Treiber wurde in diesem Vorhaben bewusst nicht geändert, die betroffenen Tests halten das heutige Verhalten fest
(`test_emulator_connection.cpp` L56/L57, `test_emulator_send.cpp`, `test_emulator_line.cpp`). Ob etwas davon behoben wird,
entscheidet der Anwender; wer es tut, ändert den jeweiligen Test mit.

- **Ein falscher `BcuType` bleibt unentdeckt.** Ein NCN-Chip mit `begin(BcuType::Tpuart2)` verbindet sich, `bcuChip()`
  meldet `Tpuart2` und `isAutoAcknowledge()` ist im Treiber wahr - im Chip ist die Auto-Quittung aber aus, der Chip bleibt im
  Reset-Zustand. Ein Siemens-Chip mit `begin(BcuType::Ncn5120)` bleibt verbunden, `bcuChip()` meldet `Unknown`, und es kommt
  etwa einmal je Sekunde ein Protokollfehler. Der Treiber prüft nirgends, ob die Antworten zum angegebenen Typ passen.
- **Jedes Echo wird als TX-Frame gemeldet, auch jede Wiederholung.** Wiederholt der Chip ein eigenes Telegramm
  (NACK/BUSY), sieht der Aufrufer jede Wiederholung als eigenen TX-Frame, nicht ein Telegramm mit Wiederholungen.
- **Eine verspätete Quittung ist über den Treiber gegen den Emulator nicht erreichbar.** Das Fenster schließt
  strukturell mit dem Lesen des letzten Telegrammbytes (`Emulator.md`, I51), der Treiber kann dahinter nichts mehr
  nachreichen; der Fall ist nur auf Ebene 0 (ohne Treiber) prüfbar.
- **Nach einem Neuaufbau sendet der Treiber ein abgebrochenes Telegramm mit R=1 erneut.** Hat der Empfänger es schon
  bekommen, kommt es doppelt an, und der Wiederholungsfilter des Empfängers fängt es nicht ab (Ursache nicht weiter untersucht).
- **Eigene Echos mit R=0 zählen in `getRxRepeatedFrames()`.** Der Zähler führt damit Echos mit, die keine
  Wiederholungen eines fremden Telegramms sind.
- **`begin(BcuType::Tpuart2)` probiert nur 19200** (L57, bekannte Lücke): ein TP-UART 2+, dessen BDS-Pin auf 115200
  gestrappt ist, wird nie erkannt. Dasselbe gilt für einen TPUART2 mit BDS = 1 (9600).
- **Offene Datenblattpunkte**, nicht an der Hardware bestätigt: Das Verhalten des NCN bei `80h` nach einem
  `U_L_DataOffset` jenseits von 64 Oktetten (`U_L_DataCont` an Position Offset*64) ist **abgeleitet** - nur so sind die
  263 Oktette erreichbar, die das Datenblatt zusagt (S. 42), Tabelle 12 nennt `81-BF` aber nur für Offset 0. Am NCN5130
  nachzumessen. Die Antwort des NCN5120 auf `U_IntRegRd.req` `3Dh` (kein RevID-Register) ist **provisorisch `00h`**.
- **Die Hardwareläufe der Emulator-Sammlung (`pico_test`, `esp32_test`) sind nur gebaut, nicht gefahren**; ihre Laufzeit
  ist ungemessen (`pump()` ist dort Echtzeit). Vor der Freigabe nachholen (`docs/agents/Build.md`).
- **`Bus::Tcp`: bekannte Grenzen.** Ein ungültiger Rahmen wird positiv bestätigt (Auto-Ack), und ein Telegramm im
  Sendepuffer oder Socket beim Verbindungsabbruch geht trotz positivem `L_Data.con` verloren (`Emulator.md`).
  Unter macOS nicht geprüft.
