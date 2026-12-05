#pragma once
#ifndef TPUART_EMULATOR
    #error "TPUart-Emulator: nur mit -D TPUART_EMULATOR (Testbau)"
#endif
#include <stddef.h>
#include <stdint.h>

#include "TPUart/Emulator/Bus/Abstract.h"
#include "TPUart/Types.h"

// Plätze einer Linie im Prozess - so viele Emulatoren lassen sich anhängen. Mindestens drei (Auftrag, Testfälle I).
#ifndef TPUART_EMULATOR_BUS_SLOTS
    #define TPUART_EMULATOR_BUS_SLOTS 4
#endif

// Einträge im Mitschnitt der Linie (Telegramme und Quittungen). Jeder Eintrag fasst ein maximales Telegramm.
#ifndef TPUART_EMULATOR_BUS_RECORDS
    #define TPUART_EMULATOR_BUS_RECORDS 8
#endif

namespace TPUart
{
namespace Emulator
{
namespace Bus
{

// TP-LINIE IM PROZESS. Mehrere Emulatoren hängen an einer Local und sprechen miteinander - der Zweck ist, die
// Kommunikation zwischen zwei und mehr Geräten in einem Prozess zu simulieren. Feste Plätze, kein Heap, keine STL,
// keine Uhr.
//
// Ablauf eines Telegramms (die Liniensemantik des ursprünglichen Busprotokolls aus Issue #92; über TCP quittiert seit
// dem Auto-Ack-Entscheid Bus::Tcp selbst, siehe dort):
//   1. Ein Teilnehmer legt ein Telegramm auf die Linie (Emulator über telegram(), der Test über injectTelegram()).
//   2. Die Linie gibt es jedem ANDEREN angehängten Emulator (busTelegram()) und wartet, bis jeder genau einmal
//      geantwortet hat - ereignisgetrieben, ohne Frist. Der Testteilnehmer antwortet sofort mit seiner Vorgabe
//      (setTestAcknowledge(), Vorgabe FFh), wenn er nicht selbst der Sender ist.
//   3. Die Antworten werden per UND verknüpft, FFh ist neutral.
//   4. Die verknüpfte Quittung geht zuerst an alle übrigen Emulatoren (ein Busmonitor sieht sie so wie auf dem
//      echten Bus), zuletzt an den Sender.
//   5. Ein Telegramm, das ein Emulator während dieser Zustellung sendet (Wiederholung, Neusendung oder eines, das auf
//      die freie Linie wartete), wird vorgemerkt und erst verteilt, wenn alle die Quittung haben - so sieht niemand
//      eine Quittung mitten im nächsten Telegramm und kein Sender das nächste Telegramm vor seiner Quittung. Wer zuerst
//      kommt, gewinnt: dank Schritt 4 ein wartender übriger Teilnehmer vor der Wiederholung des Senders.
//
// Arbitrierungsregel der Linie: ein Telegramm, das ankommt, während die Linie noch auf Quittungen wartet, wird
// verworfen; ebenso ein zweites während der Zustellung, wenn schon eines vorgemerkt ist. Der Sender erfährt es dadurch,
// dass er vor seiner Quittung das fremde Telegramm bekommt - er hat die Arbitrierung verloren und sendet neu (Sache
// des Emulators).
// Eine Quittung ohne offenes Telegramm, von einem Nichtempfänger oder eine zweite desselben Teilnehmers wird
// verworfen.
//
// Nachzügler: ein Emulator, der angehängt wird, während die Linie auf Quittungen wartet (auch einer, der abgehängt und
// gleich wieder angehängt wird), gehört nicht zum laufenden Telegramm - er schuldet keine Antwort und bekommt die
// Quittung nicht. Sendet er, bevor die Linie frei ist, wird sein Telegramm nicht verworfen, sondern zurückgestellt und
// nach der Zustellung verteilt (wie Schritt 5; ist dort schon eines vorgemerkt, wird es verworfen). Sonst nähme er die
// Quittung des laufenden Telegramms als seine eigene.
//
// Vergessene Telegramme: ein Chip beginnt ein zweites Telegramm erst, wenn das erste bestätigt ist - es sei denn, er
// hat es vergessen (einzeln aus- und wieder eingeschaltet). Sendet der Sender des laufenden Telegramms, solange die
// Linie wartet, gehört er nicht mehr dazu (wie ein Nachzügler): sein neues wird zurückgestellt, die Quittung des alten
// erreicht ihn nicht. Sendet der Sender eines zurückgestellten Telegramms noch einmal, ersetzt das neue das vergessene.
// Hat er beim Ende des laufenden Telegramms gar keines mehr (stromlos, aus- und wieder eingeschaltet oder
// zurückgesetzt, ohne seither ein neues zu schreiben), verfällt das zurückgestellte, und er bekommt die Quittung als
// fremde - sie gibt ihm die Linie frei.
//
// Verfällt ein zurückgestelltes Telegramm (Abhängen seines Senders, oder der Sender hat es vergessen), kann ein dritter
// Chip, dessen eigenes Telegramm gegen das zurückgestellte verworfen wurde, im Zustand "gesendet" stehen bleiben, bis
// wieder Verkehr kommt - am Treiber greift dann dessen Wachhund.
//
// Busspannung (setBusVoltage()): gilt für die ganze Linie. Aus bricht ein offenes Telegramm ohne Quittung ab und macht
// alle Teilnehmer stromlos; ohne Spannung liegt nichts auf der Linie. An gibt allen die Spannung zurück, jeder Chip
// meldet sich mit U_Reset.ind. Wer angehängt wird, bekommt den Zustand der Linie. Ein Chip, der einzeln stromlos ist
// (Emulator::Abstract::busVoltage(false) ohne die Linie), wird beim Verteilen ausgenommen - er schuldet keine Antwort;
// wird er stromlos, während die Linie auf ihn wartet, antwortet er sofort FFh. In beiden Fällen gehört er nicht mehr zum
// laufenden Telegramm (wie ein Nachzügler): bekommt er die Spannung zurück, solange die Linie wartet, wird sein
// Telegramm zurückgestellt und die laufende Quittung erreicht ihn nicht. Dasselbe gilt für den Sender des laufenden
// Telegramms und für einen Chip mit zurückgestelltem Telegramm, wenn sie einzeln aus- und wieder eingeschaltet werden
// (siehe "Vergessene Telegramme"); das zurückgestellte Telegramm eines stromlosen Senders verfällt.
//
// Mitschnitte nachspielen (replay()): Nachrichten im Format des TCP-Protokolls aus Issue #92, je eine je Aufruf
// (docs/agents/Emulator.md, "Mitschnittformat").
//
// Lebensdauer: ein Emulator wird vor seiner Zerstörung abgehängt (detach()), oder die Local endet zuerst - ihr
// Destruktor hängt alle ab.
class Local : public Abstract
{
  public:
    // Herkunft eines Mitschnitteintrags, sonst der Platz des Senders (0 ... TPUART_EMULATOR_BUS_SLOTS - 1).
    static constexpr uint8_t ORIGIN_TEST = 0xFF;    // der Testteilnehmer (injectTelegram())
    static constexpr uint8_t ORIGIN_UNKNOWN = 0xFE; // ein Emulator, der die Linie kennt, aber nicht eingetragen ist

    enum class RecordKind : uint8_t
    {
        Telegram,    // _data/_length: das Telegramm samt Prüfsumme
        Acknowledge, // _data[0]: die verknüpfte Quittung, _length 1; _origin ist der Sender des quittierten Telegramms
    };

    struct Record
    {
        RecordKind _kind;
        uint8_t _origin;
        uint16_t _length;
        uint8_t _data[TPUART_BUFFER_SIZE];
    };

    Local();
    ~Local() override;

    Local(const Local &) = delete;
    Local &operator=(const Local &) = delete;

    // Trägt den Emulator auf einem freien Platz ein und gibt ihm die Linie (Emulator::Abstract::attach()). false,
    // wenn alle Plätze belegt sind. Ein schon eingetragener bleibt auf seinem Platz (true).
    bool attach(Emulator::Abstract &chip);

    // Hängt ab. Wartet die Linie noch auf seine Antwort, zählt sie als FFh.
    void detach(Emulator::Abstract &chip);

    // Busspannung der Linie, Vorgabe an. Schaltet jeden angehängten Emulator (Emulator::Abstract::busVoltage());
    // nur ein Wechsel wirkt. Aus: ein offenes Telegramm endet ohne Quittung (nichts im Mitschnitt), ein vorgemerktes
    // verfällt, injectTelegram() liefert false.
    void setBusVoltage(bool on);
    bool busVoltage() const;

    // Die Linie wartet auf Antworten; ein neues Telegramm würde jetzt verworfen.
    bool awaitingAcknowledge() const;

    // ---- Bus::Abstract, vom Emulator ----

    void telegram(Emulator::Abstract &from, const uint8_t *data, uint16_t length) override;
    void acknowledge(Emulator::Abstract &from, uint8_t value) override;

    // ---- Test-Hooks ----

    // Legt ein Telegramm als Testteilnehmer auf die Linie. false, wenn die Linie noch auf Antworten wartet (das
    // Telegramm ist dann verworfen) oder die Länge nicht 1 ... TPUART_BUFFER_SIZE ist. Die verknüpfte Quittung steht
    // danach im Mitschnitt - sofort, wenn alle Empfänger schon geantwortet haben, sonst sobald der letzte antwortet.
    bool injectTelegram(const uint8_t *data, uint16_t length);

    // Antwort des Testteilnehmers auf das Telegramm eines Emulators; geht in die UND-Verknüpfung ein. Vorgabe FFh.
    void setTestAcknowledge(uint8_t value);

    // Mithören: fester Mitschnitt der Telegramme und verknüpften Quittungen auf der Linie, in Reihenfolge.
    // Verworfene Telegramme (Arbitrierung) stehen nicht darin - sie waren nie auf der Linie. Läuft der Mitschnitt
    // voll, überschreibt der neueste Eintrag den ältesten; recordsSeen() zählt alle seit clearRecords().
    size_t records() const;                   // gehaltene Einträge, höchstens TPUART_EMULATOR_BUS_RECORDS
    const Record *record(size_t index) const; // 0 = ältester gehaltener; nullptr außerhalb
    uint32_t recordsSeen() const;
    void clearRecords();

    // ---- Mitschnitte nachspielen ----

    // Typen einer Mitschnittnachricht (Nachrichtenformat des TCP-Protokolls).
    static constexpr uint8_t REPLAY_HELLO = 0x00;
    static constexpr uint8_t REPLAY_TELEGRAM = 0x01;
    static constexpr uint8_t REPLAY_ACKNOWLEDGE = 0x02;
    static constexpr uint8_t REPLAY_BUS_VOLTAGE = 0x03;

    // Spielt die erste Nachricht aus data ab: [Länge, 2 Byte big-endian][Typ][Nutzdaten], die Länge zählt Typ und
    // Nutzdaten (docs/agents/Emulator.md, "Mitschnittformat").
    //   01h Telegramm   -> als Testteilnehmer eingespeist (injectTelegram(); wartet die Linie noch, verworfen)
    //   03h Busspannung -> setBusVoltage(), 00h aus, 01h an
    //   00h Hallo, 02h Quittung, jeder andere Typ und Nutzdaten in falscher Länge -> ignoriert, gezählt (replayIgnored())
    // Liefert die Länge der abgespielten Nachricht in Bytes (2 + Länge), danach beginnt die nächste. 0, wenn keine
    // vollständige Nachricht vorliegt (weniger als 3 Bytes, Länge 0 oder größer als der Rest) - dann ist nichts
    // abgespielt, und der Aufrufer hört auf: hinter einer kaputten Länge ist der Strom nicht mehr zu zerlegen.
    // Zwischen zwei Nachrichten treibt der Aufrufer die Geräte, damit sie lesen und quittieren.
    size_t replay(const uint8_t *data, size_t length);
    uint32_t replayIgnored() const; // seit dem Anlegen der Linie

  private:
    Emulator::Abstract *_slots[TPUART_EMULATOR_BUS_SLOTS] = {};

    // Offenes Telegramm: wer noch antworten muss, was bisher verknüpft ist, wer gesendet hat.
    bool _awaiting = false;
    bool _distributing = false; // die Linie verteilt gerade - Antworten werden nur gesammelt
    bool _delivering = false;   // die Linie stellt gerade die Quittung zu - ein Telegramm wird nur vorgemerkt
    bool _pending[TPUART_EMULATOR_BUS_SLOTS] = {};
    bool _late[TPUART_EMULATOR_BUS_SLOTS] = {}; // Nachzügler: erst während des offenen Telegramms angehängt
    uint8_t _combined = ACKNOWLEDGE_NONE;
    uint8_t _origin = ORIGIN_TEST;
    Emulator::Abstract *_sender = nullptr; // nullptr: Testteilnehmer oder abgehängt

    uint8_t _testAcknowledge = ACKNOWLEDGE_NONE;
    bool _busVoltage = true;
    uint32_t _replayIgnored = 0;

    // Das Telegramm, das während der Zustellung einer Quittung kam (oder von einem Nachzügler, während die Linie
    // wartete); verteilt wird es nach der Zustellung.
    bool _next = false;
    Emulator::Abstract *_nextSender = nullptr;
    uint8_t _nextOrigin = ORIGIN_TEST;
    uint16_t _nextLength = 0;
    uint8_t _nextData[TPUART_BUFFER_SIZE] = {};

    Record _records[TPUART_EMULATOR_BUS_RECORDS] = {};
    size_t _recordHead = 0; // ältester gehaltener Eintrag
    size_t _recordCount = 0;
    uint32_t _recordsSeen = 0;

    int slotOf(const Emulator::Abstract &chip) const;

    // Gemeinsamer Weg für telegram() und injectTelegram(). sender ist nullptr für den Testteilnehmer.
    bool distribute(Emulator::Abstract *sender, uint8_t origin, const uint8_t *data, uint16_t length);

    // Haben alle geantwortet, wird die Quittung zugestellt, danach ein vorgemerktes Telegramm verteilt.
    void complete();

    void addRecord(RecordKind kind, uint8_t origin, const uint8_t *data, uint16_t length);
};

} // namespace Bus
} // namespace Emulator
} // namespace TPUart
