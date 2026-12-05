#pragma once
#ifndef TPUART_EMULATOR
    #error "TPUart-Emulator: nur mit -D TPUART_EMULATOR (Testbau)"
#endif
#include <stddef.h>
#include <stdint.h>

#include "TPUart/Types.h"

// Ausgabepuffer des Emulators zum Host in Bytes. Läuft er über, wird das Byte verworfen und der Überlauf
// gemerkt (hostOverflow()). 300 fasst ein maximales Telegramm (263) samt Steuerantworten.
#ifndef TPUART_EMULATOR_HOST_BUFFER
    #define TPUART_EMULATOR_HOST_BUFFER 300
#endif

namespace TPUart
{
namespace Emulator
{

namespace Bus
{
class Abstract;
}

// CHIPUNABHÄNGIGER KERN EINES TP-UART-EMULATORS - die Gegenseite des UART, wie sie ein echter Chip spielt.
// Gebaut nach dem Datenblatt, nicht nach dem Verhalten des Treibers (docs/agents/Emulator.md).
//
// ER HAT KEINE UHR. Alles geschieht als Reaktion auf ein Ereignis: der Host schreibt ein Byte, der Host
// liest ein Byte, die Linie liefert ein Telegramm oder eine Quittung, ein Testhaken wird gerufen. Weder millis()
// noch micros().
//
// Empfang (Busseite): ein Telegramm von der Linie geht byteweise in den Ausgabepuffer. Das Quittungsfenster ist
// strukturell - ein U_Ackn.req zählt nur, wenn es eintrifft, bevor der Host das letzte Telegrammbyte gelesen hat;
// mit dem Lesen dieses Bytes geht genau eine Antwort an die Linie (Entscheidungsbaum nach Siemens Bild 13, siehe
// decideAcknowledge()). Hört der Host nicht zu oder passt das Telegramm nicht ganz in den Ausgabepuffer, entscheidet
// der Chip sofort beim Empfang.
//
// Senden (Busseite): ein fertiges Telegramm geht auf die Linie, sobald sie aus Sicht des Chips frei ist (kein fremdes
// Telegramm, dessen Quittung noch aussteht). Jedes gesendete Oktett kommt als Echo zum Host zurück, L_Data.con erst
// nach der Quittung der Linie. NAK, FFh und jede andere Quittung außer ACK und BUSY verbrauchen den NACK-Zähler, BUSY
// den BUSY-Zähler; wiederholt wird sofort, mit R = 0. Kommt vor der eigenen Quittung ein fremdes Telegramm, ist die
// Arbitrierung verloren: der Chip empfängt es normal und sendet danach neu (docs/agents/Emulator.md, "Senden").
//
// Aufteilung zwischen Kern und Chipklasse:
//   - Der Kern sammelt die Host-Bytes zu einem Dienst. Wie lang ein Dienst ist, sagt die Chipklasse
//     (serviceLength(), 0 = unbekannt -> unknownService()); ist die Folge vollständig, führt die Chipklasse sie
//     aus (executeService()). Welcher Dienst in welchem Zustand gilt, entscheidet allein die Chipklasse.
//   - Gemeinsame Teile liegen als geschützte Helfer hier: Telegramm zusammensetzen samt Prüfsumme, Reset,
//     Ausgabe, U_State.ind, Reset samt U_Reset.ind mit den vorangestellten Nullbytes.
//   - Die Telegrammgrenze (telegramLimit()) und der chipeigene Teil des Resets (resetChip()) gehören der
//     Chipklasse.
class Abstract
{
  public:
    // hostBaud ist die über BDS bzw. Pins gestrappte Hostbaudrate des Chips.
    explicit Abstract(uint32_t hostBaud);
    virtual ~Abstract();

    // ---- Host-Seite, aufgerufen von Interface::Emulator ----

    // Verwirft wartende Ausgabe - der UART hörte bis hierher nicht zu. Passt baud nicht zur gestrappten
    // Hostbaudrate, schweigt der Chip in beide Richtungen (Vereinfachung: ein echter Chip lieferte Müll).
    void hostBegin(uint32_t baud);
    void hostEnd();
    void hostWrite(uint8_t value);

    // Immer 0 oder 1: der Chip gibt ein Byte je Lesezugriff frei, wie es am UART byteweise eintrifft.
    size_t hostAvailable() const;
    int hostRead(); // -1, wenn nichts da ist

    // Verwirft ungelesene Ausgabe.
    void hostFlush();

    // Liefert den Überlauf des Ausgabepuffers und setzt ihn zurück.
    bool hostOverflow();

    // ---- Abfragefunktionen (Chipzustand für Tests) ----

    uint16_t ownAddress() const;
    bool autoAcknowledge() const; // durch U_SetAddress eingeschaltet, nur ein Reset schaltet sie ab
    uint8_t nackRepetitions() const;
    uint8_t busyRepetitions() const;
    bool busyMode() const;
    bool busMonitor() const;
    virtual bool stopMode() const; // Siemens: immer false

    // Fertig zusammengesetztes Telegramm samt Prüfsumme, das aufs Senden oder seine Bestätigung wartet; nullptr, wenn
    // keines wartet. Vor dem ersten Senden sind es die Bytes des Hosts, danach das Telegramm, wie es zuletzt auf die
    // Linie ging (Wiederholungsbit und Prüfsumme angepasst). Mit L_Data.con ist es fort.
    const uint8_t *pendingTelegram(uint16_t &length) const;

    // ---- Test-Hooks ----

    // Chip verstummt: Host-Bytes werden verworfen, es entsteht keine Ausgabe, und schon wartende Ausgabe
    // wird beim Verstummen verworfen. Solange er stumm ist, ist nichts lesbar.
    void setMute(bool mute);

    // Nullbytes vor dem U_Reset.ind eines echten Resets (U_Reset.req, restart(), später die Rückkehr der
    // Busspannung), Vorgabe 0 - nicht vor dem U_Reset.ind, das U_ExitStopMode.req bestätigt. Bildet TxD = 0
    // während des Hochlaufs nach, das am Host als 00h ankommt und das searchBaudRate() überspringt.
    void setResetNullBytes(uint8_t count);

    // Chip startet von selbst neu (Watchdog, Power-on-Reset): Reset und U_Reset.ind. Ohne Busspannung wirkungslos -
    // ein stromloser Chip startet nicht.
    void restart();

    // ---- Busseite ----

    // Die Linie, an der der Chip hängt; nullptr = abgehängt. Bus::Local::attach() ruft das selbst. Wechselt die
    // Linie, verfällt ein offenes Quittungsfenster ohne Antwort - die alte Linie hat das Telegramm abgeschrieben, die
    // neue kennt es nicht. Ein eigenes Telegramm, das auf der alten Linie auf seine Quittung wartete, gilt als nicht
    // gesendet und geht auf der neuen Linie gleich wieder hinaus (ohne Linie wartet es weiter).
    void attach(Bus::Abstract *bus);

    // Ein fremdes Telegramm samt Prüfsumme von der Linie. Darauf geht genau eine Antwort an die Linie
    // (Bus::Abstract::acknowledge()), sofort oder beim Lesen des letzten Telegrammbytes - auch FFh, wenn der Chip
    // nicht adressiert ist, stumm, im Stop-Modus oder im Busmonitor.
    void busTelegram(const uint8_t *data, uint16_t length);

    // Die Quittung, die die Linie gesehen hat. Wartet der Chip auf die Quittung seines eigenen Telegramms, ist sie das:
    // L_Data.con oder Wiederholung. Sonst schließt sie ein fremdes Telegramm ab - die Linie ist wieder frei, und ein
    // wartendes eigenes Telegramm geht hinaus; im Busmonitor geht sie außerdem als Byte zum Host (nie FFh).
    void busAcknowledge(uint8_t value);

    // Die Busspannung der Linie hat gewechselt; nur ein Wechsel wirkt. Der Chip wird aus dem Bus versorgt, ohne
    // Spannung ist er STROMLOS (docs/agents/Emulator.md, "Busspannung"): keine Ausgabe mehr, auch die schon wartende
    // ist fort (sein TxD ist tot), Host-Bytes gehen verloren, ein laufendes Senden endet ohne L_Data.con, ein offenes
    // Quittungsfenster verfällt (zum Host keine Antwort, die Linie bekommt FFh - er treibt den Bus nicht mehr), und
    // der ganze Chipzustand ist weg. Telegramme und Quittungen der Linie
    // erreichen ihn nicht; ein Telegramm, das ihm trotzdem gegeben wird, beantwortet er mit FFh (der rezessive Bus).
    // Kommt die Spannung zurück: Reset und U_Reset.ind (samt setResetNullBytes()), wie nach jedem Reset.
    // Vorgabe beim Einschalten: an. Bus::Local::setBusVoltage() schaltet alle Teilnehmer einer Linie.
    void busVoltage(bool on);
    bool busVoltage() const;

  protected:
    // Höchste Länge eines Dienstes vom Host über alle Chipfamilien (Opcode und bis zu drei Folgebytes).
    static constexpr uint8_t SERVICE_MAX = 4;

    // ---- von der Chipklasse ----

    // Gesamtlänge des Dienstes, den dieses erste Byte einleitet, 1...SERVICE_MAX. 0 = unbekannt, dann
    // entscheidet unknownService().
    virtual uint8_t serviceLength(uint8_t code) const = 0;

    // Ein unbekannter Opcode. Vorgabe: Protokollfehler. Die Chipklasse kann ihn je Zustand still ignorieren
    // (etwa im Busmonitor).
    virtual void unknownService(uint8_t code);

    // Ein vollständig empfangener Dienst. Die Annahme je Zustand (ausführen, ignorieren, ablehnen) entscheidet
    // die Chipklasse.
    virtual void executeService(const uint8_t *service, uint8_t length) = 0;

    // Chipeigener Teil des Resets (Register, Stop-Modus, Konfigurationsbits). Der gemeinsame Teil ist schon
    // erledigt, wenn er gerufen wird.
    virtual void resetChip() = 0;

    // Größte Telegrammlänge samt Prüfsumme (NCN 263, Siemens 64). Höchstens TPUART_BUFFER_SIZE.
    virtual uint16_t telegramLimit() const = 0;

    // Antwortet der Busy-Modus auch Gruppentelegrammen mit BUSY? Siemens ja ("all addressed telegrams", S. 22), NCN
    // nein (nur "frames whose destination address corresponds to the stored physical address", NCN5130 S. 35).
    virtual bool busyModeCoversGroupTelegrams() const = 0;

    // ---- gemeinsame Helfer ----

    // Ein Byte zum Host. Geht verloren, solange niemand zuhört (vor hostBegin(), nach hostEnd(), falsche
    // Baudrate, stumm geschaltet); läuft der Puffer über, wird es verworfen und der Überlauf gemerkt.
    void output(uint8_t value);

    // Ungefragtes U_State.ind mit den gegebenen Fehlerbits. Die Bits bleiben nicht stehen.
    void stateIndication(uint8_t errors);
    void protocolError(); // U_State.ind mit PE (17h)

    // Vollständiger Reset: gemeinsamer Teil, resetChip(), danach die Nullbytes aus setResetNullBytes() und
    // U_Reset.ind (03h). Ein U_Reset.ind ohne Reset (etwa nach dem Stop-Modus) gibt die Chipklasse selbst aus.
    void reset();

    // U_Ackn.req: beendet den Busy-Modus und zählt für das Telegramm, dessen Quittungsfenster gerade offen ist.
    // Ohne offenes Fenster (zu spät, kein Empfang, eigenes Senden) wird es verworfen - auf dem Bus hat es dann keine
    // Wirkung (docs/agents/Emulator.md, offene Punkte, 5).
    void acknowledgeRequest(uint8_t code);

    // Telegramm vom Host. Die Fehlerfälle melden sich selbst (PE bzw. RE). Die Position eines Oktetts ist
    // offset * 64 + index; ohne telegramOffset() bleibt der Offset 0, und es gelten allein die Indexbits.
    void telegramStart(uint8_t control);
    void telegramContinue(uint8_t index, uint8_t value); // index = Positionsbits 0...63
    void telegramOffset(uint8_t offset);                 // obere Bits der Position, sofern die Familie sie kennt
    void telegramEnd(uint8_t index, uint8_t checksum);   // index = Positionsbits der Prüfsumme

    // Ein Telegramm wird zusammengesetzt und der Offset ist nicht 0. Dann ist Index 0 eine Datenposition
    // (offset * 64) und kein Telegrammanfang - siehe die Chipklasse.
    bool telegramOffsetActive() const;

    // KNX-TP1-Prüfsumme: ~(b0 ^ b1 ^ ... ^ bn-1).
    static uint8_t checksum(const uint8_t *data, uint16_t length);

    // Gemeinsamer Chipzustand. Die Chipklasse setzt ihn über ihre Dienste.
    uint16_t _ownAddress = 0;
    bool _autoAcknowledge = false;
    uint8_t _nackRepetitions = 3;
    uint8_t _busyRepetitions = 3;
    bool _busyMode = false;
    bool _busMonitor = false;

    // U_Ackn.req (10h...17h), das im offenen Quittungsfenster eintraf; 0 = keines.
    uint8_t _acknowledgeRequest = 0;

  private:
    uint32_t _hostBaud;
    bool _running = false;   // zwischen hostBegin() und hostEnd()
    bool _baudMatch = false; // hostBegin() kam mit der gestrappten Baudrate
    bool _mute = false;
    bool _busVoltage = true; // stromlos, solange false
    uint8_t _resetNullBytes = 0;

    // Ausgabe zum Host, fester Ring.
    uint8_t _output[TPUART_EMULATOR_HOST_BUFFER] = {};
    size_t _outputHead = 0;  // ältestes ungelesenes Byte
    size_t _outputCount = 0;
    bool _outputOverflow = false;

    // Dienst, der gerade vom Host hereinkommt.
    uint8_t _service[SERVICE_MAX] = {};
    uint8_t _serviceLength = 0;   // schon empfangen
    uint8_t _serviceExpected = 0; // Gesamtlänge laut Chipklasse

    // Telegramm vom Host.
    uint8_t _telegram[TPUART_BUFFER_SIZE] = {};
    bool _assembling = false;     // zwischen U_L_DataStart und U_L_DataEnd
    bool _pending = false;        // fertig, wartet aufs Senden oder auf seine Bestätigung
    uint16_t _pendingLength = 0;  // samt Prüfsumme
    uint8_t _offset = 0;

    // Senden des wartenden Telegramms.
    enum class TransmitState : uint8_t
    {
        Idle,    // kein Telegramm
        Waiting, // fertig, die Linie ist belegt oder fehlt
        Sent,    // auf der Linie, die Quittung steht aus
        Lost,    // Arbitrierung verloren: ein fremdes Telegramm kam vor der Quittung; Neusendung, sobald die Linie frei ist
    };
    TransmitState _transmitState = TransmitState::Idle;
    bool _transmitRepeated = false; // der nächste Versuch ist eine Wiederholung oder Neusendung (R = 0)
    uint8_t _transmitNackLeft = 0;  // verbleibende Wiederholungen nach NAK, FFh oder verstümmelter Quittung
    uint8_t _transmitBusyLeft = 0;  // verbleibende Wiederholungen nach BUSY
    bool _lineBusy = false;         // ein fremdes Telegramm ist auf der Linie, seine Quittung steht noch aus

    // Busseite.
    Bus::Abstract *_bus = nullptr;
    bool _receiving = false;         // Quittungsfenster offen: die Antwort auf das letzte Telegramm steht aus
    size_t _receiveUnread = 0;       // Bytes im Ausgabepuffer bis einschließlich des letzten Telegrammbytes
    bool _receiveAddressed = false;  // die interne Adressprüfung (Auto-Quittung) trifft das Telegramm
    bool _receiveGroup = false;      // Gruppen- oder Rundruftelegramm (Adresstyp-Bit gesetzt)
    bool _receiveFrameError = false; // Länge passt nicht zum Kopf oder Prüfsumme falsch

    // Der Host hört zu und der Chip spricht (Busspannung an, nicht stumm): Voraussetzung für Ein- und Ausgabe.
    bool listening() const;

    // Schließt das Quittungsfenster und gibt die Antwort an die Linie.
    void finishReceive();

    // Entscheidungsbaum nach Siemens Bild 13 (S. 25), NCN5130 S. 35/36 in Worten.
    uint8_t decideAcknowledge() const;

    // Antwort an die Linie, sofern eine angehängt ist.
    void answer(uint8_t value);

    // Legt das wartende Telegramm auf die Linie, sofern eine da und frei ist: erst das Echo zum Host, dann
    // Bus::Abstract::telegram() - die Linie kann darin schon quittieren.
    void transmit();

    // Die Quittung der Linie auf das eigene Telegramm: L_Data.con oder Wiederholung.
    void transmitAcknowledged(uint8_t value);

    // L_Data.con (8Bh positiv, 0Bh negativ); das Telegramm ist danach fort.
    void confirm(bool positive);

    // Interne Adressprüfung: eigene PA oder Gruppentelegramm, beides nur mit gesetzter Adresse (Auto-Quittung).
    // Standard- und erweitertes Format haben Adresstyp und Ziel an verschiedenen Stellen (Siemens S. 23/24).
    bool autoAddressed(const uint8_t *data, uint16_t length) const;

    // L_Data-Telegramm mit gesetztem Adresstyp-Bit (Oktett 5 bzw. beim erweiterten Format Oktett 1).
    static bool groupTelegram(const uint8_t *data, uint16_t length);

    // Rahmenfehler: kein L_Data-Steuerbyte, Länge nicht wie laut Kopf, Prüfsumme falsch.
    static bool frameError(const uint8_t *data, uint16_t length);

    // Die Nullbytes aus setResetNullBytes() und U_Reset.ind (03h) - nur nach einem echten Reset.
    void resetIndication();

    // Das laufende Zusammensetzen verwerfen (abgelehntes oder fehlerhaftes U_L_DataEnd.req).
    void discardAssembly();

    // Gemeinsamer Teil des Resets.
    void resetCommon();
};

} // namespace Emulator
} // namespace TPUart
