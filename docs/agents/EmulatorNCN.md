# EmulatorNCN.md - NCN5120 / NCN5121 / NCN5130

Teil von `AGENTS.md`, gehört zu `docs/agents/Emulator.md`. Seitenangaben beziehen sich auf
`docs/datasheets/Onsemi_NCN5130.pdf`, sofern nichts anderes dabeisteht; die Seitenzahlen der beiden
anderen Dokumente weichen ab, die Tabellennummern nicht.

**Die drei Varianten sprechen dasselbe Protokoll.** Tabelle 12 und Tabelle 13 sind in allen drei
Dokumenten zeichengleich (nachgeprüft). Unterschiede gibt es nur bei den internen Registern - das
ist der Grund für eine Klasse mit `Variant { NCN5120, NCN5121, NCN5130 }` statt dreier Klassen.

## Zustände (Tabelle 10 / Bild 29, S. 30/31)

| Zustand | Code | KNX Rx | KNX Tx | Eintritt |
|---|---|---|---|---|
| RESET | - | aus | aus | POR oder `U_Reset.req`; alle Merkmale aus, Dienste werden ignoriert |
| POWER-UP | `00` | aus | aus | aus RESET, oder wenn VBUS/VFILT/XTAL ausfallen |
| POWER-UP STOP | `00` | aus | aus | `U_StopMode.req` aus POWER-UP |
| SYNC | `01` | an | aus | aus POWER-UP, wenn VBUS, VFILT und XTAL in Ordnung sind |
| STOP | `10` | aus | aus | `U_StopMode.req` **und** 30 Bitzeiten ohne Aktivität |
| NORMAL | `11` | an | an | aus SYNC nach 40 Bitzeiten Busruhe - **dabei geht `U_Reset.ind` an den Host** |

`U_ExitStopMode.req` führt von STOP nach SYNC, von POWER-UP STOP nach POWER-UP; den Weg zurück nach
NORMAL bestätigt wieder ein `U_Reset.ind` (Bild 40, S. 40). Der Emulator ohne Uhr springt die
Wartestufen (30 bzw. 40 Bitzeiten) über und meldet sofort.

Die Zustandscodes sind die unteren zwei Bits des zweiten Bytes von `U_SystemStat.ind`.

## Dienste vom Host (Tabelle 12, S. 33)

| Hex | Dienst | Gesamt | Folgebytes |
|---|---|---|---|
| `01` | `U_Reset.req` | 1 | - |
| `02` | `U_State.req` | 1 | - |
| `03` | `U_SetBusy.req` | 1 | - |
| `04` | `U_QuitBusy.req` | 1 | - |
| `05` | `U_Busmon.req` | 1 | - |
| `08`-`0C` | `U_L_DataOffset.req` | 1 | `iii` = obere 3 Indexbits, **0...4; 5, 6 und 7 sind verboten** (S. 49) |
| `0D` | `U_SystemState.req` | 1 | - |
| `0E` | `U_StopMode.req` | 1 | - |
| `0F` | `U_ExitStopMode.req` | 1 | - |
| `10`-`17` | `U_Ackn.req` | 1 | `n` = nack, `b` = busy, `a` = addressed |
| `18`-`1F` | `U_Configure.req` | 1 | `p` = auto-polling, `c` = CRC-CCITT, `m` = marker |
| `28`-`2B` | `U_IntRegWr.req` | 2 | Datenbyte |
| `38`-`3B` | `U_IntRegRd.req` | 1 | (Antwort: **ein nacktes Datenbyte ohne Kennung**, S. 41) |
| `40`-`7F` | `U_L_DataEnd.req` (`47`-`7F` ohne Offset) | 2 | Prüfsumme; `l` = letzter Index + 1 |
| `80` | `U_L_DataStart.req` | 2 | Steuerbyte; setzt den Offset auf 0 zurück |
| `81`-`BF` | `U_L_DataCont.req` | 2 | Datenbyte; `i` = Index 1...63 |
| `E0`-`EE` | `U_PollingState.req` | 4 | PollAddrHigh, PollAddrLow, PollState |

## Dienste an den Host (Tabelle 13, S. 34)

| Muster | Dienst | Gesamt |
|---|---|---|
| `1 0 r 1 p1 p0 0 0` | `L_Data_Standard.ind` | n |
| `0 0 r 1 p1 p0 0 0` | `L_Data_Extended.ind` | n |
| `1 1 1 1 0 0 0 0` | `L_Poll_Data.ind` | n |
| `x x 0 0 x x 0 0` | `L_Ackn.ind` | 1 (**nur im Busmonitor**) |
| `z 0 0 0 1 0 1 1` | `L_Data.con` | 1 (`z` = positiv) |
| `0 0 0 0 0 0 1 1` | `U_Reset.ind` | 1 |
| `sc re te pe tw 1 1 1` | `U_State.ind` | 1 |
| `re ce te 1 res 0 1 1` | `U_FrameState.ind` | 1 (**nur im 8-Bit-Modus**, siehe `Emulator.md`) |
| `0 b aa ap c m 0 1` | `U_Configure.ind` | 1 |
| `1 1 0 0 1 0 1 1` | `U_FrameEnd.ind` | 1 (nur bei MARKER) |
| `0 0 1 0 1 0 1 1` | `U_StopMode.ind` | 1 |
| `0 1 0 0 1 0 1 1` | `U_SystemStat.ind` | **2** |

`U_SystemStat.ind` ist die einzige mehrbytige Steuerantwort; das Folgebyte ist
`V20V VDD2 VBUS VFILT XTAL TW Mode1 Mode0` (Bild 38, S. 39). Im Normalbetrieb mit allem in Ordnung
ist das `FBh`, im Stop-Modus `FAh`.

`U_Configure.ind` kommt in zwei Lagen: als Antwort auf `U_Configure.req` (Bild 41, S. 40) und
**ungefragt, wenn `U_SetAddress.req` die Auto-Quittung einschaltet** (Bild 36, S. 36/37). Mit
gesetzter Auto-Quittung und sonst nichts ist der Wert `21h`.

## Annahme der Dienste je Zustand (Tabelle 11, S. 32)

`E` ausgeführt, `I` ignoriert (ohne Rückmeldung), `R` abgelehnt (Protokollfehler über `U_State.ind`).

| Dienst | Normal | Stop | Sync | Power-Up | Busmonitor |
|---|---|---|---|---|---|
| `U_Reset.req` | E | E | E | E | E |
| `U_State.req` | E | E | E | E | I |
| `U_SetBusy.req` / `U_QuitBusy.req` | E | E | E | E | I |
| `U_Busmon.req` | E | E | E | E | I |
| `U_SetAddress.req` | E | E | E | E | I |
| `U_SetRepetition.req` | E | E | E | E | I |
| `U_L_DataOffset.req` | E | E | E | E | I |
| `U_SystemStat.req` | E | E | E | E | I |
| `U_StopMode.req` | E | I | E | E | E |
| `U_ExitStopMode.req` | I | E | E | I | E |
| `U_Ackn.req` | E | R | E | R | I |
| `U_Configure.req` | E | E | I | E | I |
| `U_IntRegWr.req` | E | E | R | E | E |
| `U_IntRegRd.req` | E | E | E | E | E |
| `U_L_DataStart.req` / `U_L_DataCont.req` | E | R | E | R | I |
| `U_L_DataEnd.req` | E | R | R | R | I |
| `U_PollingState.req` | E | E | R | E | I |

Fußnote der Tabelle: *"Bus Monitor state is not a separate state. It is applied on top of Normal,
Stop, Sync or Power-Up State."* Die Spalten sind in der PDF-Textfassung nach rechts verrutscht und
hier von Hand gegen die Spaltenüberschriften zurückgelegt; die Busmonitor-Spalte deckt sich mit der
Aufzählung in `docs/agents/Control.md`, die unabhängig davon entstanden ist.

## Interne Register

Gelesen wird mit `38 | aa`, geschrieben mit `28 | aa` + Datenbyte. Die Antwort auf ein Lesen ist
**ein Byte ohne jede Kennung** (S. 41: *"The next byte returns the data of the addressed
register"*) - anders als `U_SystemStat.ind`, das seinen Opcode trägt. Beide Dienste sind *"not
synchronized with other services"* und laut Dokument nur im Stop-, Power-Up-Stop- oder
Power-Up-Zustand verlässlich (S. 41); genau deshalb fährt `processRegisterRead()` den Chip vorher in
den Stop-Modus (`docs/agents/Connection.md`).

| Adr | Register | 5130 | 5121 | 5120 |
|---|---|---|---|---|
| `0x00` | WD (Watchdog) | `0Fh` | `0Fh` | `0Fh` |
| `0x01` | ACR0 | `74h` | `74h` | `70h` |
| `0x02` | ACR1 | `60h` | `60h` | `00h` |
| `0x03` | ASR0 (nur lesbar) | Spannungs-/Temperaturbits | dito | dito, plus SLPMODE |
| `0x05` | RevID | `0Ch` + Revision | `0Dh` + Revision | **gibt es nicht** |

Die Werte sind die Resetwerte aus den Tabellen 14-23 (S. 56-59 im 5130-Dokument, S. 51-52 im
5120-Dokument), Bit für Bit nachgerechnet:

- **WD** `0x00`: `WDEN=0`, Bits 6-4 reserviert, `WDT=1111` -> `0000 1111` = `0Fh`. Der Anker der
  Chipbestimmung.
- **ACR0** `0x01`, 5130/5121: Bit 7 reserviert, `V20VEN=1`, `DC2EN=1`, `XCLKEN=1`, `TRIGEN=0`,
  `V20VCLIMIT=100` -> `0111 0100` = `74h`. Auf dem **5120 ist das Register anders belegt**:
  `SLPEN=0`, `V20VEN=1`, `DC2EN=1`, `XCLKEN=1`, `XCLKFREQ=0`, Bits 2-0 reserviert -> `0111 0000` =
  `70h`. Bit 2 heißt dort nicht `V20VCLIMIT`, sondern ist reserviert - das ist der Grund für die
  Fallunterscheidung in `powerControl()`.
- **ACR1** `0x02`, 5130/5121: `V20V_OK_M=1`, `VDD2_OK_M=1`, `VFILT_OK_M=0`, `ANAOUTCTRL=000` ->
  `0110 0000` = `60h`. Auf dem **5120 ist ACR1 das Sleep-Register**: nur `SLP` in Bit 7, Resetwert
  `00h`. **Das ist das Unterscheidungsmerkmal** zwischen 5120 und 5121/5130.
- **ASR0** `0x03`: 5130/5121 `- V20V VDD2 VBUS VFILT XTAL TW TSD`, 5120 `SLPMODE V20V VDD2 VBUS
  VFILT XTAL TW TSD`. Nur lesbar. Für den Emulator interessant, weil hier die **Busspannung**
  steht (`VBUS`, Bit 4) - das ist neben `U_SystemStat.ind` der zweite Weg, sie sichtbar zu machen.
- **RevID** `0x05`: `[7:5]` Siliziumrevision, `[4:0]` Teilenummer. `01100` = `0Ch` = NCN5130,
  `01101` = `0Dh` = NCN5121 (Tabelle 23 der jeweiligen Dokumente). **Der NCN5120 führt dieses
  Register nicht**; seine Liste nennt vier Register (S. 51), die anderen beiden fünf.

Die Adressen 4, 6 und 7 sind in keinem der drei Dokumente vergeben. Der Treiber maskiert beim Lesen
drei Bits (`U_INT_REG_RD_ADDRESS_MASK` = 0x07), fragt sie aber nie ab.

**Was ein echter 5120 auf `3Dh` antwortet, steht nirgends, und die Antwort steht noch aus** (Punkt 2
unter "Was die Datenblätter nicht entscheiden" in `Emulator.md`): der Anwender misst es bei
Gelegenheit an der Testhardware nach. Bis dahin liefert der Emulator für `3Dh` auf dem 5120 und für
die Adressen 4, 6 und 7 auf allen drei Varianten **provisorisch `00h`** - genug, damit der Treiber
nicht in `_awaitRegisterValue` hängt und das nächste Byte frisst. **Kein Testfall darf diesen Wert
festnageln.** Er beschreibt keine bekannte Chipeigenschaft, sondern füllt eine Lücke; ein Fall, der
auf ihm besteht, würde beim Nachtragen des gemessenen Werts falsch rot.

## Einzelheiten, die beim Nachbauen zählen

- **`U_SetAddress.req` ist vier Byte** (`F1` + AddrHigh + AddrLow + Dummy). Das Dummy-Byte wird
  vollständig ignoriert (S. 37). Die Adresse und die Auto-Quittung werden erst wirksam, wenn der Bus
  ruhig wird; wiederholte Aufrufe setzen nur noch die Adresse, die Auto-Quittung bleibt an und ist
  **nur durch einen Reset** wieder loszuwerden (S. 37).
- **`U_SetRepetition.req` ist vier Byte** (`F2` + Zähler + 2 Dummies). Zählerbyte `0bbb0nnn`, also
  BUSY in den Bits 6-4 und NACK in den Bits 2-0; **Bit 3 und Bit 7 müssen 0 sein** (S. 38).
- **Steuerbyte mit `R = 0` vom Host**: *"the device will only perform one attempt"* (S. 49). Welches
  Wiederholungsbit dieser eine Versuch auf dem Bus trägt, sagt das NCN-Datenblatt nicht; der Emulator folgt dem
  Siemens-Handbuch (`R = 1`, *"send only one time with repeatflag = 1"*) - der eine Versuch ist keine Wiederholung.
- **`U_Configure.req` setzt nur, löscht nie.** Ein Bit auf 0 schaltet das Merkmal nicht ab; dafür
  gibt es nur den Reset. Alle drei Bits auf 0 ist die Abfrage des aktuellen Zustands (S. 40).
- **BUSY-Modus**: wirkt nur bei aktiver Auto-Quittung (S. 35) und nur auf Telegramme an die eigene PA
  (*"rejects the frames whose destination address corresponds to the stored physical address"*, S. 35) -
  Gruppen- und Rundruftelegramme quittiert der Chip auch im Busy-Modus normal mit ACK. Anders der Siemens, der alle
  adressierten Telegramme mit BUSY abweist (`EmulatorTPUart2.md`). Er endet über `U_QuitBusy.req`, über
  ein `U_Ackn.req` vom Host oder über einen Reset - **anders als beim Siemens-Chip nicht von
  selbst**.
- **`U_FrameEnd.ind` (`CBh`) im Markermodus**: ein Datenoktett mit dem Wert `CBh` wird zum Host
  **verdoppelt** weitergereicht, damit es vom Dienst unterscheidbar bleibt (S. 49/55). Nur im
  Markermodus, den diese Library nie einschaltet.
- **CRC-CCITT**: 2 Byte hinter jedem empfangenen Telegramm, Highbyte zuerst (S. 56). Nie
  eingeschaltet.
