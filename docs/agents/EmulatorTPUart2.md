# EmulatorTPUart2.md - Siemens TP-UART 2 und TP-UART 2+

Teil von `AGENTS.md`, gehört zu `docs/agents/Emulator.md`. Seitenangaben "S. x / y" meinen
`docs/datasheets/Siemens_TPUART.pdf` (TP-UART 2, Technisches Handbuch, Februar 2012) beziehungsweise
`docs/datasheets/Siemens_TPUART2.pdf` (TP-UART 2+, August 2013).

**Die Servicetabellen der beiden Dokumente sind zeichengleich** (Bild 3, S. 20 / 21; Bild 25,
S. 30 / 31). Nachgeprüft über einen vollständigen Textvergleich der Protokollabschnitte: im ganzen
Kapitel 3.2.3 unterscheiden sich die beiden Dokumente in genau zwei Aussagen, und beide stehen
unten. Eine Klasse mit `Variant { TPUART2, TPUART2Plus }` genügt also.

## Die zwei echten Unterschiede

| | TP-UART 2 | TP-UART 2+ |
|---|---|---|
| Frist für `U_AckInformation` ab dem Adresstyp-Oktett | **1,7 ms** (S. 24) | **2,8 ms** (S. 25) |
| Host-Baudrate über den BDS-Pin | 19,2 kBd (BDS = 0) oder **9,6 kBd** (BDS = 1), Tabelle 1 S. 5 | 19,2 kBd (BDS = 0) oder **115,2 kBd** (BDS = 1), Tabelle 1 S. 5 |

Alles andere - Dienste, Opcodes, Längen, Bitbelegungen, Zustände, Fehlerbits, Zeitangaben - ist
identisch. Insbesondere gibt es **keinen `U_L_DataOffset`**, **kein `U_Configure`**, **keine
internen Register**, **keinen Stop-Modus** und **kein `U_SystemStat`** - weder beim 2 noch beim 2+.

`begin(BcuType::Tpuart2)` probiert nur 19200 und erreicht damit von beiden Chips nur die eine
Strapping-Variante (siehe offene Frage 6 in `docs/agents/Emulator.md`).

## Dienste vom Host (Bild 3, S. 20 / 21)

| Hex | Dienst | Gesamt | Folgebytes |
|---|---|---|---|
| `01` | `U_Reset.request` | 1 | - |
| `02` | `U_State.request` | 1 | - |
| `05` | `U_ActivateBusmon` | 1 | - |
| `10`-`17` | `U_AckInformation` | 1 | `n` = nack, `b` = busy, `a` = addressed |
| `20` | `U_ProductID.request` | 1 | - |
| `21` | `U_ActivateBusyMode` | 1 | - |
| `22` | `U_ResetBusyMode` | 1 | - |
| `24` | `U_MxRstCnt` | 2 | Zählerbyte |
| `25` | `U_ActivateCRC` | 1 | - |
| `28` | `U_SetAddress` | 3 | PhysAddressHigh, PhysAddressLow |
| `40`-`7F` (`47`-`7F`) | `U_L_DataEnd` | 2 | Prüfsumme; `l` = Länge 7...63 |
| `80` | `U_L_DataStart` | 2 | EIB-Steuerbyte |
| `81`-`BE` | `U_L_DataContinue` | 2 | Datenbyte; `i` = Index **1...62** |
| `E0`-`EE` | `U_PollingState` | 4 | PollAddrHigh, PollAddrLow, Pollingstate |

**`28h` ist hier `U_SetAddress`, beim NCN `U_IntRegWr.req`** - dieselbe Zahl, völlig anderer Dienst,
und noch dazu mit anderer Sequenzlänge (3 statt 2). Das ist die Stelle, an der ein Emulator ohne
Chipvariante stillschweigend falsch läuft.

**Die Grenze ist 64 Oktetts je Telegramm, einschließlich Prüfsumme.** `U_L_DataContinue` reicht bis
Index 62, `U_L_DataEnd` bis `l = 63`, und `l` ist die Position des Prüfsummenoktetts. Es gibt keinen
Offset-Dienst, der darüber hinausführte - der Opcode `08h` ist in der Siemens-Tabelle gar nicht
vergeben (siehe auch `docs/agents/Transmitter.md`). Dazu passt der Blockschaltplan mit seinem
64-Byte-Sendepuffer.

## Dienste an den Host (Bild 25, S. 30 / 31)

| Muster | Dienst |
|---|---|
| `1 0 r 1 c1 c0 0 0` | `L_DATA.req` (Standard) |
| `0 0 r 1 c1 c0 0 0` | `L_EXT_DATA.req` (erweitert) |
| `1 1 1 1 0 0 0 0` | `L_POLLDATA.req` |
| `1 1 0 0 1 1 0 0` / `0 0 0 0 1 1 0 0` / `1 1 0 0 0 0 0 0` | ACK / NAK / BUSY (**nur im Busmonitor**) |
| `0 0 0 0 0 0 1 1` | `Reset-Indication` |
| `x x x x x x x x` | `ProductID.response` |
| `x x x x x 1 1 1` | `State.response/indication` |
| `x 0 0 0 1 0 1 1` | `L_DATA.confirm` (`x` = 1 positiv) |

**Das ist die vollständige Liste.** Kein `U_Configure.ind`, kein `U_StopMode.ind`, kein
`U_SystemStat.ind`, kein `U_FrameState.ind`, kein `U_FrameEnd.ind`. Genau deshalb kann
`applyConfiguration()` auf diesem Chip nicht auf eine Bestätigung der Auto-Quittung warten und setzt
`_autoAcknowledge` selbst (`docs/agents/Connection.md`).

- **`Reset.indication`** geht nach *jedem* Reset hinaus, sobald 40 Bitzeiten Busruhe gesehen wurden
  (S. 20 / 21). Davor liegt `TxD` auf 0; am Host entstehen daraus Nullbytes (40 + 12 Bitzeiten,
  5,42 ms).
- **`ProductID.response`** ist ein nacktes Byte `iiirrrrr`. Beide Dokumente nennen nur "Release a:
  `0100 0001`" (`41h`), TP-UART 2 und 2+ sind daraus **nicht unterscheidbar** (S. 21 / 22). Diese
  Library fragt den Dienst nie an.
- **`State.indication`** kommt auch **ungefragt**, bei Slave Collision, Receive Error, Checksum
  Error, Protocol Error und beim Eintritt in oder Verlassen der Übertemperatur (S. 33). Bits:
  `SC RE TE PE TW 1 1 1`, fehlerfrei also `07h`. Wichtig für den Emulator und für den Parser:
  *"Attention: A received L-Data-Frame can follow the State indication without any delay."* - es gibt
  keine Pause, auf die man sich verlassen dürfte.
- **`L_DATA.confirm`** geht hinaus, *"if an acknowledge was received or if the last repetition is
  transmitted and no acknowledge was received"* (S. 33) - es kommt also in jedem Fall, nur eben
  negativ, wenn die Wiederholungen erschöpft sind.

## Einzelheiten, die beim Nachbauen zählen

- **`U_SetAddress` ist drei Byte** (`28h` + High + Low), ohne Dummy - der NCN hat vier. Die neue
  Adresse wird wirksam, sobald die Sequenz vollständig ist und gerade kein Layer-2-Rahmen vom Bus
  einläuft. Eine gesetzte Adresse schaltet die vollständige Adressauswertung ein
  (gruppenadressierte Telegramme werden dann generell quittiert); nach einem Reset ist sie wieder
  aus (S. 23 / 24).
- **`U_MxRstCnt` ist zwei Byte** (`24h` + Zähler), Zählerbyte `ccc0 0ccc`: **BUSY in den Bits 7-5**,
  NACK in den Bits 2-0 (Bild 20, S. 28 / 29). Der NCN hat BUSY in den Bits 6-4 - dieselbe Idee,
  andere Verschiebung. Werte 0...7, nach Reset 3/3. Fehlende Quittung zählt als INACK.
- **Der BUSY-Modus endet nach 700 ms von selbst** (S. 22 / 23), außerdem durch `U_ResetBusyMode`,
  durch ein `U_AckInformation` vom Host und durch einen Reset. Die 700 ms kann der Emulator ohne
  Uhr nicht nachbilden (`docs/agents/Emulator.md`); sie sind die Herkunft von
  `TPUART_BUSY_MODE_MS`.
  Dazu die Einschränkung aus S. 22: *"physical addressed frames which do not correspond with the
  TP-UART address will never be acknowledged with BUSY"*. Gruppentelegramme dagegen sind "adressiert" und bekommen
  BUSY - anders als beim NCN, der nur die eigene PA mit BUSY abweist (`EmulatorNCN.md`).
- **Das eigene Echo wird nie selbst quittiert**: *"The TP-UART does not evaluate the received EIB
  telegrams which were sent itself"* (S. 23).
- **Steuerbyte beim `U_L_DataStart`** (Bild 16/17, S. 27 / 28): `FF R 1 cc 0 0` mit `FF` = `10`
  Standard, `00` erweitert, `11` Polldata. `R` ist das Wiederholungsbit: `1` heißt "wiederholen
  erlaubt - erster Versuch mit Flag 1, Wiederholungen mit Flag 0", `0` heißt "genau einmal senden" - und zwar
  mit Flag 1 auf dem Bus (*"send only one time with repeatflag = 1"*, S. 27). Der Emulator setzt das Bit beim ersten
  Versuch deshalb immer und rechnet die Prüfsumme neu.
  Bild 26 (S. 31) zählt die gültigen Steuerbytes auf; **Rahmenformat `01` wird nicht unterstützt**
  und ist damit ein Protokollfehler.
- **Zweites Telegramm, während das erste noch im Puffer liegt**: wird abgelehnt und mit einer
  `State.indication` mit gesetztem PE-Bit gemeldet (S. 26 / 27).
- **`U_ActivateCRC` (`25h`)** schaltet eine CRC16-CCITT über jedes empfangene Telegramm ein
  (Polynom `1021h`, Startwert `FFFFh`, nicht gespiegelt, kein Ausgangs-XOR; Highbyte zuerst), und
  zwar **nur bei 19200 Baud Hostgeschwindigkeit** (S. 28 / 29). Nach einem Reset ist sie aus, und
  diese Library schaltet sie nie ein.
- **Polling**: vom `L_PollData`-Request geht zum Host nur das Steuerbyte, wenn der Chip Polling
  Slave ist; als Polling Master geht der ganze Rahmen hinaus, wenn eine Kollision erkannt wurde
  (S. 31 / 32). Was ein Chip weiterreicht, der weder Master noch Slave ist, steht nirgends - dieselbe
  Lücke ist in `docs/agents/Receiver.md` festgehalten.
