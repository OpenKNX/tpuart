// TESTS DES EMPFANGSWEGS DER CHIP-EMULATOREN UND DER LINIE IM PROZESS (Schritt 3).
//
// Ebene 0: der Emulator allein an einer aufzeichnenden Busattrappe bzw. an Bus::Local, Byte für Byte - Quittungsfenster
// (H42), Entscheidungsbaum (Siemens Bild 13), Busmonitor (H45), UND-Verknüpfung der Linie (E26).
// Ebene 1: DataLinkLayer -> Interface::Emulator -> Emulator -> Bus::Local (B6-B14) und mehrere DataLinkLayer an
// einer Linie (Vorbereitung für E25 und die Fälle I; Senden kommt erst mit Task 5).
//
// Maßstab ist das Datenblatt (docs/agents/Emulator.md), nicht der Treiber; er ist hier nur Gegenstelle.
//
// MEHRERE DATALINKLAYER UND DER TIMER: der Timer hat nur einen Platz (TPUART_TIMER_MAX_CLIENTS = 1). Mit
// setInterval(0) läuft er nie an, getickt wird allein aus pump() - der zweite und dritte DataLinkLayer bekommen keinen
// Platz, brauchen aber auch keinen (siehe test_receive_line_drives_several_drivers_without_timer).
//
// Die Linie lebt auf dem Heap und wird in tearDown() freigegeben (releaseEmulatorReceiveRig()): schlägt eine Prüfung
// fehl, springt Unity per longjmp aus dem Fall und überspringt jeden Destruktor.

#include <Arduino.h>
#include <unity.h>

#include <initializer_list>
#include <memory>
#include <stdio.h>
#include <string>
#include <vector>

#include "TPUart/DataLinkLayer.h"
#include "TPUart/Emulator/Bus/Local.h"
#include "TPUart/Emulator/Ncn5120.h"
#include "TPUart/Emulator/Tpuart2.h"
#include "TPUart/Interface/Emulator.h"

using namespace TPUart;

namespace
{

using EmulatorChip = TPUart::Emulator::Abstract;
using Ncn = TPUart::Emulator::Ncn5120;
using Siemens = TPUart::Emulator::Tpuart2;
using Line = TPUart::Emulator::Bus::Local;
using BusBase = TPUart::Emulator::Bus::Abstract;
using Bytes = std::vector<uint8_t>;

constexpr uint8_t ACK = BusBase::ACKNOWLEDGE_ACK;
constexpr uint8_t NACK = BusBase::ACKNOWLEDGE_NACK;
constexpr uint8_t BUSY = BusBase::ACKNOWLEDGE_BUSY;
constexpr uint8_t NONE = BusBase::ACKNOWLEDGE_NONE;

constexpr uint16_t OWN_ADDRESS = 0x1105;     // 1.1.5
constexpr uint16_t FOREIGN_ADDRESS = 0x1106; // 1.1.6
constexpr uint16_t SOURCE_ADDRESS = 0x1101;  // 1.1.1
constexpr uint16_t GROUP_ADDRESS = 0x0901;   // 1/1/1
constexpr uint16_t OTHER_GROUP = 0x0902;     // 1/1/2

// ---------------------------------------------------------------------------------------------------
// Chipvarianten
// ---------------------------------------------------------------------------------------------------

struct Kind
{
    const char *_name;
    bool _siemens;
    Ncn::Variant _ncn;
    Siemens::Variant _siemensVariant;
    BcuType _type;
};

const Kind KINDS[] = {
    {"NCN5120", false, Ncn::Variant::Ncn5120, Siemens::Variant::Tpuart2, BcuType::Ncn5120},
    {"NCN5121", false, Ncn::Variant::Ncn5121, Siemens::Variant::Tpuart2, BcuType::Ncn5120},
    {"NCN5130", false, Ncn::Variant::Ncn5130, Siemens::Variant::Tpuart2, BcuType::Ncn5120},
    {"TPUART2", true, Ncn::Variant::Ncn5120, Siemens::Variant::Tpuart2, BcuType::Tpuart2},
    {"TPUART2Plus", true, Ncn::Variant::Ncn5120, Siemens::Variant::Tpuart2Plus, BcuType::Tpuart2},
};

const Kind &NCN5130_KIND = KINDS[2];
const Kind &TPUART2_KIND = KINDS[3];

std::unique_ptr<EmulatorChip> makeChip(const Kind &kind)
{
    if (kind._siemens) return std::unique_ptr<EmulatorChip>(new Siemens(kind._siemensVariant));
    return std::unique_ptr<EmulatorChip>(new Ncn(kind._ncn));
}

// ---------------------------------------------------------------------------------------------------
// Telegramme
// ---------------------------------------------------------------------------------------------------

void appendChecksum(Bytes &data)
{
    uint8_t value = 0;
    for (uint8_t byte : data)
        value ^= byte;
    data.push_back((uint8_t)~value);
}

// Standardtelegramm: 10R1cc00, Quelle, Ziel, Adresstyp/Routing/LG, TPCI, LG Oktette, Prüfsumme. Länge 8 + LG.
Bytes standardTelegram(uint16_t destination, bool group, uint8_t lg = 1, bool repeated = false)
{
    Bytes data = {(uint8_t)(repeated ? 0x9C : 0xBC),
                  (uint8_t)(SOURCE_ADDRESS >> 8),
                  (uint8_t)SOURCE_ADDRESS,
                  (uint8_t)(destination >> 8),
                  (uint8_t)destination,
                  (uint8_t)((group ? 0x80 : 0x00) | 0x60 | (lg & 0x0F)),
                  0x00};
    for (uint8_t i = 0; i < lg; i++)
        data.push_back((uint8_t)(i == 0 ? 0x80 : i));
    appendChecksum(data);
    return data;
}

// Erweitertes Telegramm: 00R1cc00, Adresstyp in Oktett 1, Quelle, Ziel, LG, TPCI, LG Oktette, Prüfsumme. Länge 9 + LG.
Bytes extendedTelegram(uint16_t destination, bool group, uint8_t lg)
{
    Bytes data = {0x3C,
                  (uint8_t)((group ? 0x80 : 0x00) | 0x60),
                  (uint8_t)(SOURCE_ADDRESS >> 8),
                  (uint8_t)SOURCE_ADDRESS,
                  (uint8_t)(destination >> 8),
                  (uint8_t)destination,
                  lg,
                  0x00};
    for (uint16_t i = 0; i < lg; i++)
        data.push_back((uint8_t)(i * 7 + 1));
    appendChecksum(data);
    return data;
}

// ---------------------------------------------------------------------------------------------------
// Ebene 0: Emulator an einer aufzeichnenden Busattrappe
// ---------------------------------------------------------------------------------------------------

// Zeichnet jede Antwort des Chips auf. Damit ist zählbar, dass auf jedes Telegramm genau eine kommt.
struct RecordingBus : BusBase
{
    Bytes _acknowledges;

    void telegram(EmulatorChip &, const uint8_t *, uint16_t) override {}
    void acknowledge(EmulatorChip &, uint8_t value) override { _acknowledges.push_back(value); }
};

// Chip samt Attrappe, auf dem Heap (siehe Kopf: longjmp).
struct Bench
{
    const Kind &_kind;
    std::unique_ptr<EmulatorChip> _chip;
    RecordingBus _bus;

    explicit Bench(const Kind &kind, bool begin = true)
        : _kind(kind), _chip(makeChip(kind))
    {
        _chip->attach(&_bus);
        if (begin) _chip->hostBegin(19200);
    }

    ~Bench() { _chip->attach(nullptr); }

    void send(std::initializer_list<uint8_t> bytes)
    {
        for (uint8_t value : bytes)
            _chip->hostWrite(value);
    }

    // Liest höchstens count Bytes, je Zugriff genau eines (H38).
    Bytes read(size_t count = (size_t)-1)
    {
        Bytes bytes;
        while (bytes.size() < count && _chip->hostAvailable() > 0)
        {
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, _chip->hostAvailable(), _kind._name);
            bytes.push_back((uint8_t)_chip->hostRead());
        }
        return bytes;
    }

    void drain() { read(); }

    void receive(const Bytes &telegram) { _chip->busTelegram(telegram.data(), (uint16_t)telegram.size()); }

    // Adresse setzen schaltet die Auto-Quittung ein (NCN F1h + 3, Siemens 28h + 2); das U_Configure.ind des NCN
    // wird gleich gelesen.
    void setAddress(uint16_t address)
    {
        if (_kind._siemens) send({0x28, (uint8_t)(address >> 8), (uint8_t)address});
        else send({0xF1, (uint8_t)(address >> 8), (uint8_t)address, 0x00});
        drain();
        TEST_ASSERT_TRUE_MESSAGE(_chip->autoAcknowledge(), _kind._name);
    }

    void setBusyMode()
    {
        send({(uint8_t)(_kind._siemens ? 0x21 : 0x03)});
        TEST_ASSERT_TRUE_MESSAGE(_chip->busyMode(), _kind._name);
    }

    // Empfängt das Telegramm, liest es ganz und sendet unterwegs - vor dem letzten Byte - das gegebene U_Ackn.req
    // (0 = keines). Liefert die eine Antwort an die Linie.
    uint8_t receiveAndRead(const Bytes &telegram, uint8_t acknowledgeRequest = 0)
    {
        size_t before = _bus._acknowledges.size();
        receive(telegram);

        Bytes head = read(telegram.size() - 1);
        if (acknowledgeRequest != 0) send({acknowledgeRequest});
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(before, _bus._acknowledges.size(), _kind._name); // vor dem letzten Byte: nichts

        Bytes tail = read(1);
        head.insert(head.end(), tail.begin(), tail.end());
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(telegram.size(), head.size(), _kind._name);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(telegram.data(), head.data(), telegram.size(), _kind._name);

        TEST_ASSERT_EQUAL_UINT32_MESSAGE(before + 1, _bus._acknowledges.size(), _kind._name);
        return _bus._acknowledges.back();
    }
};

std::unique_ptr<Bench> g_bench;

Bench &startBench(const Kind &kind, bool begin = true)
{
    g_bench.reset();
    g_bench.reset(new Bench(kind, begin));
    return *g_bench;
}

void expectAcknowledge(uint8_t expected, uint8_t actual, const char *kind, const char *what)
{
    char message[96];
    snprintf(message, sizeof(message), "%s: %s", kind, what);
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(expected, actual, message);
}

// ---------------------------------------------------------------------------------------------------
// H42 / B11 - Quittungsfenster
// ---------------------------------------------------------------------------------------------------

// Das Telegramm kommt byteweise beim Host an; die Antwort an die Linie geht genau mit dem Lesen des letzten Bytes.
void test_receive_answer_follows_the_read_of_the_last_byte()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        Bytes telegram = standardTelegram(GROUP_ADDRESS, true);
        bench.receive(telegram);

        Bytes head = bench.read(telegram.size() - 1);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(telegram.size() - 1, head.size(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(bench._bus._acknowledges.empty(), kind._name);

        bench.read(1);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(NONE, bench._bus._acknowledges[0], kind._name, "ohne Adresse und ohne U_Ackn");

        // Danach kommt nichts mehr - weder ein Byte noch eine zweite Antwort.
        TEST_ASSERT_EQUAL_INT_MESSAGE(-1, bench._chip->hostRead(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._acknowledges.size(), kind._name);
    }
}

// Ein U_Ackn.req vor dem letzten Byte zählt - auch unmittelbar davor -, eines danach nicht mehr, und es gilt auch
// nicht für das nächste Telegramm.
void test_receive_acknowledge_request_counts_only_before_the_last_byte()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        Bytes telegram = standardTelegram(GROUP_ADDRESS, true);

        // Nach dem sechsten Byte, wie der Treiber es tut.
        bench.receive(telegram);
        bench.read(6);
        bench.send({0x11});
        bench.read();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(ACK, bench._bus._acknowledges[0], kind._name, "U_Ackn nach Byte 6");

        // Unmittelbar vor dem letzten Byte.
        expectAcknowledge(ACK, bench.receiveAndRead(telegram, 0x11), kind._name, "U_Ackn vor dem letzten Byte");

        // Nach dem letzten Byte: zu spät, FFh ist schon draußen, und es wirkt nicht nach.
        expectAcknowledge(NONE, bench.receiveAndRead(telegram), kind._name, "kein U_Ackn");
        bench.send({0x11});
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(3, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(NONE, bench.receiveAndRead(telegram), kind._name, "U_Ackn des vorigen Telegramms");
    }
}

// ---------------------------------------------------------------------------------------------------
// Entscheidungsbaum (Siemens Bild 13) - B8, B9, B10 auf Ebene 0
// ---------------------------------------------------------------------------------------------------

// U_Ackn.req ohne Auto-Quittung: a entscheidet über adressiert, n vor b.
void test_receive_acknowledge_request_bits()
{
    struct Case
    {
        uint8_t _request;
        uint8_t _expected;
        const char *_what;
    };
    const Case CASES[] = {
        {0x11, ACK, "a"},       {0x13, BUSY, "a+b"},    {0x15, NACK, "a+n"},
        {0x17, NACK, "a+b+n"},  {0x10, NONE, "keine Bits"}, {0x16, NONE, "b+n ohne a"},
    };

    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        for (const Case &c : CASES)
            expectAcknowledge(c._expected, bench.receiveAndRead(standardTelegram(OTHER_GROUP, true), c._request), kind._name,
                              c._what);
    }
}

// Auto-Quittung nach gesetzter Adresse: eigene PA und jedes Gruppentelegramm, in beiden Rahmenformaten; fremde PA nicht.
// U_Ackn.req ohne a-Bit hebt die interne Adressprüfung nicht auf (Bild 13: "U_Ackinfo Service or internal addresscheck").
void test_receive_auto_acknowledge_in_both_frame_formats()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);

        // Vor dem Setzen der Adresse quittiert der Chip nichts von selbst.
        expectAcknowledge(NONE, bench.receiveAndRead(standardTelegram(OWN_ADDRESS, false)), kind._name, "ohne Adresse");

        bench.setAddress(OWN_ADDRESS);
        expectAcknowledge(ACK, bench.receiveAndRead(standardTelegram(OWN_ADDRESS, false)), kind._name, "Standard, eigene PA");
        expectAcknowledge(NONE, bench.receiveAndRead(standardTelegram(FOREIGN_ADDRESS, false)), kind._name, "Standard, fremde PA");
        expectAcknowledge(ACK, bench.receiveAndRead(standardTelegram(OTHER_GROUP, true)), kind._name, "Standard, Gruppe");
        expectAcknowledge(ACK, bench.receiveAndRead(standardTelegram(0x0000, true)), kind._name, "Standard, Rundruf");
        expectAcknowledge(ACK, bench.receiveAndRead(extendedTelegram(OWN_ADDRESS, false, 20)), kind._name, "erweitert, eigene PA");
        expectAcknowledge(NONE, bench.receiveAndRead(extendedTelegram(FOREIGN_ADDRESS, false, 20)), kind._name,
                          "erweitert, fremde PA");
        expectAcknowledge(ACK, bench.receiveAndRead(extendedTelegram(OTHER_GROUP, true, 20)), kind._name, "erweitert, Gruppe");

        // Die Ziel-PA liegt im erweiterten Format eine Stelle weiter: Oktett 3/4 trägt dort Quelle-Low/Ziel-High.
        Bytes shifted = extendedTelegram((uint16_t)((OWN_ADDRESS & 0xFF) << 8), false, 20);
        shifted[3] = (uint8_t)(OWN_ADDRESS >> 8);
        shifted.pop_back();
        appendChecksum(shifted);
        expectAcknowledge(NONE, bench.receiveAndRead(shifted), kind._name, "erweitert, PA an Standardposition");

        expectAcknowledge(ACK, bench.receiveAndRead(standardTelegram(OWN_ADDRESS, false), 0x10), kind._name,
                          "U_Ackn ohne a, eigene PA");
        expectAcknowledge(NACK, bench.receiveAndRead(standardTelegram(OWN_ADDRESS, false), 0x14), kind._name,
                          "U_Ackn nur n, eigene PA");
    }
}

// Rahmenfehler (Prüfsumme, Länge) an ein adressiertes Gerät: NAK. Nicht adressiert: FFh.
void test_receive_frame_error_is_nack_when_addressed()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        bench.setAddress(OWN_ADDRESS);

        Bytes badChecksum = standardTelegram(OWN_ADDRESS, false);
        badChecksum.back() ^= 0x01;
        expectAcknowledge(NACK, bench.receiveAndRead(badChecksum), kind._name, "Prüfsumme, eigene PA");

        Bytes badLength = standardTelegram(OWN_ADDRESS, false, 2);
        badLength[5] = (uint8_t)((badLength[5] & 0xF0) | 3); // Kopf verspricht ein Oktett mehr
        badLength.pop_back();
        appendChecksum(badLength);
        expectAcknowledge(NACK, bench.receiveAndRead(badLength), kind._name, "Länge, eigene PA");

        Bytes foreign = standardTelegram(FOREIGN_ADDRESS, false);
        foreign.back() ^= 0x01;
        expectAcknowledge(NONE, bench.receiveAndRead(foreign), kind._name, "Prüfsumme, fremde PA");

        Bytes extended = extendedTelegram(OTHER_GROUP, true, 30);
        extended.back() ^= 0x01;
        expectAcknowledge(NACK, bench.receiveAndRead(extended), kind._name, "Prüfsumme, erweitert, Gruppe");
    }
}

// BUSY-Modus wirkt nur mit Auto-Quittung (NCN5130 S. 35) und nie auf eine fremde PA (Siemens S. 22). Gruppentelegramme
// deckt er nur beim Siemens ab ("all addressed telegrams", S. 22); der NCN weist nur Telegramme an die eigene PA mit
// BUSY ab (S. 35) und quittiert Gruppen normal. Ein U_Ackn.req beendet ihn und entscheidet selbst - sein b-Bit gilt bei
// beiden Familien auch für Gruppen.
void test_receive_busy_mode()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);

        // Ohne Adresse: kein Gerät adressiert, kein BUSY.
        bench.setBusyMode();
        expectAcknowledge(NONE, bench.receiveAndRead(standardTelegram(OWN_ADDRESS, false)), kind._name, "Busy ohne Adresse");

        bench.setAddress(OWN_ADDRESS);
        expectAcknowledge(BUSY, bench.receiveAndRead(standardTelegram(OWN_ADDRESS, false)), kind._name, "Busy, eigene PA");
        uint8_t group = kind._siemens ? BUSY : ACK;
        expectAcknowledge(group, bench.receiveAndRead(standardTelegram(OTHER_GROUP, true)), kind._name, "Busy, Gruppe");
        expectAcknowledge(group, bench.receiveAndRead(standardTelegram(0x0000, true)), kind._name, "Busy, Rundruf");
        expectAcknowledge(group, bench.receiveAndRead(extendedTelegram(OTHER_GROUP, true, 20)), kind._name,
                          "Busy, erweitert, Gruppe");
        expectAcknowledge(BUSY, bench.receiveAndRead(extendedTelegram(OWN_ADDRESS, false, 20)), kind._name,
                          "Busy, erweitert, eigene PA");
        expectAcknowledge(NONE, bench.receiveAndRead(standardTelegram(FOREIGN_ADDRESS, false)), kind._name, "Busy, fremde PA");
        TEST_ASSERT_TRUE_MESSAGE(bench._chip->busyMode(), kind._name);

        // Der Host übernimmt eine fremde PA: das U_Ackn.req beendet den Modus, BUSY gibt es dafür nicht.
        expectAcknowledge(ACK, bench.receiveAndRead(standardTelegram(FOREIGN_ADDRESS, false), 0x11), kind._name,
                          "Busy, fremde PA, U_Ackn a");
        TEST_ASSERT_FALSE_MESSAGE(bench._chip->busyMode(), kind._name);
        expectAcknowledge(ACK, bench.receiveAndRead(standardTelegram(OWN_ADDRESS, false)), kind._name, "nach Busy");

        // Busy-Modus erst NACH dem U_Ackn.req, noch im Fenster eingeschaltet: er wirkt auf die eigene PA, auf eine
        // fremde PA, die nur der Host adressiert, aber nie.
        Bytes own = standardTelegram(OWN_ADDRESS, false);
        bench.receive(own);
        bench.read(6);
        bench.send({0x11});
        bench.setBusyMode();
        bench.read();
        expectAcknowledge(BUSY, bench._bus._acknowledges.back(), kind._name, "U_Ackn, dann Busy, eigene PA");

        bench.receive(standardTelegram(FOREIGN_ADDRESS, false));
        bench.read(6);
        bench.send({0x11});
        bench.setBusyMode();
        bench.read();
        expectAcknowledge(ACK, bench._bus._acknowledges.back(), kind._name, "U_Ackn, dann Busy, fremde PA");

        // Das b-Bit des Hosts gilt für Gruppen in beiden Familien.
        expectAcknowledge(BUSY, bench.receiveAndRead(standardTelegram(OTHER_GROUP, true), 0x13), kind._name,
                          "Busy, Gruppe, U_Ackn a+b");
    }
}

// ---------------------------------------------------------------------------------------------------
// Sofortige Entscheidung: der Host liest das letzte Byte nie
// ---------------------------------------------------------------------------------------------------

// Hört der Host nicht zu (vor begin(), falsche Baudrate), entscheidet der Chip beim Empfang - mit Auto-Quittung.
void test_receive_without_listening_host_decides_at_once()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        bench.setAddress(OWN_ADDRESS);

        bench._chip->hostEnd();
        bench.receive(standardTelegram(OWN_ADDRESS, false));
        bench.receive(standardTelegram(FOREIGN_ADDRESS, false));
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(ACK, bench._bus._acknowledges[0], kind._name, "nach end(), eigene PA");
        expectAcknowledge(NONE, bench._bus._acknowledges[1], kind._name, "nach end(), fremde PA");

        bench._chip->hostBegin(9600); // falsche Baudrate: der Chip schweigt
        bench.receive(standardTelegram(OTHER_GROUP, true));
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(3, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(ACK, bench._bus._acknowledges[2], kind._name, "falsche Baudrate, Gruppe");
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._chip->hostAvailable(), kind._name);
    }
}

// Ein verstummter Chip antwortet sofort FFh - auch wenn er adressiert wäre - und gibt nichts an den Host.
void test_receive_muted_chip_answers_none_at_once()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        bench.setAddress(OWN_ADDRESS);
        bench._chip->setMute(true);

        bench.receive(standardTelegram(OWN_ADDRESS, false));
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(NONE, bench._bus._acknowledges[0], kind._name, "stumm");

        bench._chip->setMute(false);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._chip->hostAvailable(), kind._name);

        // Verstummt mitten im Fenster: auch dann FFh, trotz rechtzeitigem U_Ackn.
        bench.receive(standardTelegram(OWN_ADDRESS, false));
        bench.read(3);
        bench.send({0x11});
        bench._chip->setMute(true);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(NONE, bench._bus._acknowledges[1], kind._name, "im Fenster verstummt");
    }
}

// Passt das Telegramm nicht ganz in den Ausgabepuffer, entscheidet der Chip sofort; das noch offene Fenster des
// vorigen Telegramms schließt, wenn das nächste kommt.
void test_receive_overflow_and_next_telegram_close_the_window()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        bench.setAddress(OWN_ADDRESS);

        Bytes longTelegram = extendedTelegram(OWN_ADDRESS, false, 254); // 263 Byte
        bench.receive(longTelegram);
        bench.read(6);
        bench.send({0x15}); // NAK, rechtzeitig
        TEST_ASSERT_TRUE_MESSAGE(bench._bus._acknowledges.empty(), kind._name);

        // Das zweite passt nicht mehr (257 + 263 > 300): das erste schließt mit dem U_Ackn, das zweite sofort.
        bench.receive(longTelegram);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(NACK, bench._bus._acknowledges[0], kind._name, "erstes, vom nächsten geschlossen");
        expectAcknowledge(ACK, bench._bus._acknowledges[1], kind._name, "zweites, übergelaufen");
        TEST_ASSERT_TRUE_MESSAGE(bench._chip->hostOverflow(), kind._name);

        // Lesen löst danach nichts mehr aus.
        bench.drain();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, bench._bus._acknowledges.size(), kind._name);
    }
}

// flush(), end() und ein Reset schließen das Fenster. Reset: FFh trotz U_Ackn - der Chip hat beides vergessen; die
// ungelesenen Telegrammbytes bleiben vor dem U_Reset.ind im Puffer.
void test_receive_flush_end_and_reset_close_the_window()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        bench.setAddress(OWN_ADDRESS);
        Bytes telegram = standardTelegram(FOREIGN_ADDRESS, false);

        bench.receive(telegram);
        bench.read(2);
        bench.send({0x11});
        bench._chip->hostFlush();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(ACK, bench._bus._acknowledges[0], kind._name, "flush");

        bench.receive(telegram);
        bench.read(2);
        bench.send({0x13});
        bench._chip->hostEnd();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(BUSY, bench._bus._acknowledges[1], kind._name, "end");

        bench._chip->hostBegin(19200);
        bench.setAddress(OWN_ADDRESS);
        bench.receive(standardTelegram(OWN_ADDRESS, false));
        bench.read(2);
        bench.send({0x11});
        bench.send({0x01}); // U_Reset.req
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(3, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(NONE, bench._bus._acknowledges[2], kind._name, "Reset");

        Bytes rest = bench.read();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(telegram.size() - 2 + 1, rest.size(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(0x03, rest.back(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(3, bench._bus._acknowledges.size(), kind._name);
    }
}

// NCN im Stop-Modus empfängt nichts ("temporarily interrupting reception from the KNX bus", S. 30) und antwortet FFh.
void test_receive_ncn_stop_mode_receives_nothing()
{
    Bench &bench = startBench(NCN5130_KIND);
    bench.setAddress(OWN_ADDRESS);
    bench.send({0x0E}); // U_StopMode.req
    bench.drain();
    TEST_ASSERT_TRUE(bench._chip->stopMode());

    bench.receive(standardTelegram(OWN_ADDRESS, false));
    TEST_ASSERT_EQUAL_UINT32(1, bench._bus._acknowledges.size());
    TEST_ASSERT_EQUAL_HEX8(NONE, bench._bus._acknowledges[0]);
    TEST_ASSERT_EQUAL_UINT32(0, bench._chip->hostAvailable());

    bench.send({0x0F}); // U_ExitStopMode.req
    bench.drain();
    TEST_ASSERT_EQUAL_HEX8(ACK, bench.receiveAndRead(standardTelegram(OWN_ADDRESS, false)));
}

// ---------------------------------------------------------------------------------------------------
// H45 / B14 - Busmonitor auf Ebene 0
// ---------------------------------------------------------------------------------------------------

// Alles von der Linie zum Host, Quittungen eingeschlossen (nie FFh); der Chip selbst antwortet sofort FFh, auch
// adressiert und auch mit U_Ackn.req.
void test_receive_bus_monitor_passes_everything_and_stays_silent()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);

        // Außerhalb des Busmonitors reicht der Chip keine Quittung der Linie weiter.
        bench._chip->busAcknowledge(ACK);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._chip->hostAvailable(), kind._name);

        bench.setAddress(OWN_ADDRESS);
        bench.send({0x05}); // U_Busmon.req
        TEST_ASSERT_TRUE_MESSAGE(bench._chip->busMonitor(), kind._name);

        Bytes telegram = standardTelegram(OWN_ADDRESS, false);
        bench.receive(telegram);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(NONE, bench._bus._acknowledges[0], kind._name, "Busmonitor, eigene PA");

        bench.send({0x11}); // wird im Busmonitor ignoriert
        bench._chip->busAcknowledge(NONE);
        bench._chip->busAcknowledge(BUSY);

        Bytes expected = telegram;
        expected.push_back(BUSY);
        Bytes actual = bench.read();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected.size(), actual.size(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expected.data(), actual.data(), expected.size(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._acknowledges.size(), kind._name);
    }
}

// ---------------------------------------------------------------------------------------------------
// Bus::Local auf Ebene 0 - E26 und die Liniensemantik
// ---------------------------------------------------------------------------------------------------

// Mehrere Emulatoren an einer Linie, ohne DataLinkLayer. Die Linie ist zuletzt deklariert und endet damit zuerst - ihr
// Destruktor hängt die Chips ab.
struct LineBench
{
    std::vector<std::unique_ptr<EmulatorChip>> _chips;
    Line _line;

    EmulatorChip &add(const Kind &kind)
    {
        _chips.push_back(makeChip(kind));
        EmulatorChip &chip = *_chips.back();
        chip.hostBegin(19200);
        TEST_ASSERT_TRUE(_line.attach(chip));
        return chip;
    }

    bool inject(const Bytes &telegram)
    {
        return _line.injectTelegram(telegram.data(), (uint16_t)telegram.size());
    }

    // Die verknüpfte Quittung im Mitschnitt hinter dem letzten Telegramm; -1, wenn sie noch aussteht.
    int lastAcknowledge() const
    {
        for (size_t i = _line.records(); i > 0; i--)
        {
            const Line::Record *record = _line.record(i - 1);
            if (record->_kind == Line::RecordKind::Telegram) return -1;
            return record->_data[0];
        }
        return -1;
    }
};

std::unique_ptr<LineBench> g_lineBench;

LineBench &startLineBench()
{
    g_lineBench.reset();
    g_lineBench.reset(new LineBench());
    return *g_lineBench;
}

void readAll(EmulatorChip &chip)
{
    while (chip.hostAvailable() > 0)
        chip.hostRead();
}

void sendTo(EmulatorChip &chip, std::initializer_list<uint8_t> bytes)
{
    for (uint8_t value : bytes)
        chip.hostWrite(value);
}

// Liest das Telegramm bis vor das letzte Byte, sendet das U_Ackn.req (0 = keines) und liest den Rest.
void answerWith(EmulatorChip &chip, size_t length, uint8_t request)
{
    for (size_t i = 0; i + 1 < length; i++)
        chip.hostRead();
    if (request != 0) sendTo(chip, {request});
    readAll(chip);
}

// E26: UND-Verknüpfung auf der Linie - ACK+NAK=NAK, ACK+BUSY=BUSY, ACK+FFh=ACK. Der Testteilnehmer sendet.
void test_receive_line_combines_acknowledges_with_and()
{
    struct Case
    {
        uint8_t _second;
        uint8_t _expected;
        const char *_what;
    };
    const Case CASES[] = {{0x15, NACK, "ACK+NAK"}, {0x13, BUSY, "ACK+BUSY"}, {0x00, ACK, "ACK+FFh"}, {0x17, NACK, "ACK+NAK(b)"}};

    for (const Case &c : CASES)
    {
        LineBench &bench = startLineBench();
        EmulatorChip &first = bench.add(NCN5130_KIND);
        EmulatorChip &second = bench.add(TPUART2_KIND);

        Bytes telegram = standardTelegram(GROUP_ADDRESS, true);
        TEST_ASSERT_TRUE(bench.inject(telegram));

        answerWith(first, telegram.size(), 0x11);
        TEST_ASSERT_EQUAL_INT_MESSAGE(-1, bench.lastAcknowledge(), c._what); // der zweite hat noch nicht geantwortet
        TEST_ASSERT_TRUE_MESSAGE(bench._line.awaitingAcknowledge(), c._what);

        answerWith(second, telegram.size(), c._second);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(c._expected, bench.lastAcknowledge(), c._what);
        TEST_ASSERT_FALSE_MESSAGE(bench._line.awaitingAcknowledge(), c._what);
    }
}

// Linie: ein Telegramm, während die Linie wartet, wird verworfen (Arbitrierungsregel) und steht nicht im Mitschnitt;
// eine Quittung ohne offenes Telegramm oder eine zweite desselben Teilnehmers wird verworfen; wer abgehängt wird,
// zählt als FFh.
void test_receive_line_rules()
{
    LineBench &bench = startLineBench();
    EmulatorChip &first = bench.add(NCN5130_KIND);
    EmulatorChip &second = bench.add(NCN5130_KIND);
    Bytes telegram = standardTelegram(GROUP_ADDRESS, true);

    // Eine Quittung ohne offenes Telegramm.
    bench._line.acknowledge(first, NACK);
    TEST_ASSERT_EQUAL_UINT32(0, bench._line.records());

    TEST_ASSERT_TRUE(bench.inject(telegram));
    TEST_ASSERT_FALSE(bench.inject(standardTelegram(OTHER_GROUP, true)));
    TEST_ASSERT_EQUAL_UINT32(1, bench._line.records());
    TEST_ASSERT_EQUAL_UINT32(1, first.hostAvailable());

    answerWith(first, telegram.size(), 0x11);
    bench._line.acknowledge(first, NACK); // zweite Antwort desselben Teilnehmers
    TEST_ASSERT_EQUAL_INT(-1, bench.lastAcknowledge());

    bench._line.detach(second); // seine Antwort steht aus: zählt als FFh
    TEST_ASSERT_EQUAL_HEX8(ACK, bench.lastAcknowledge());
    TEST_ASSERT_EQUAL_UINT32(2, bench._line.records());

    // Der erste hat nur das eine Telegramm bekommen - das verworfene nicht.
    TEST_ASSERT_EQUAL_UINT32(0, first.hostAvailable());

    // Ungültige Längen nimmt die Linie nicht an.
    TEST_ASSERT_FALSE(bench._line.injectTelegram(telegram.data(), 0));
    TEST_ASSERT_FALSE(bench._line.injectTelegram(telegram.data(), TPUART_BUFFER_SIZE + 1));
}

// Ein Emulator sendet (hier über die Busschnittstelle direkt, Senden selbst kommt mit Task 5): er bekommt sein
// Telegramm nicht zurück, die Vorgabe des Testteilnehmers geht in die UND-Verknüpfung ein, und ein Busmonitor unter den
// übrigen Teilnehmern bekommt die verknüpfte Quittung. In welcher Reihenfolge Sender und übrige sie bekommen, ist erst
// mit dem Senden (Task 5) beobachtbar und wird hier nicht geprüft.
void test_receive_line_test_participant_joins_the_and()
{
    LineBench &bench = startLineBench();
    EmulatorChip &sender = bench.add(NCN5130_KIND);
    EmulatorChip &receiver = bench.add(TPUART2_KIND);
    EmulatorChip &monitor = bench.add(NCN5130_KIND);
    sendTo(monitor, {0x05});

    Bytes telegram = standardTelegram(GROUP_ADDRESS, true);
    bench._line.setTestAcknowledge(BUSY);
    bench._line.telegram(sender, telegram.data(), (uint16_t)telegram.size());
    TEST_ASSERT_EQUAL_UINT32(0, sender.hostAvailable());

    answerWith(receiver, telegram.size(), 0x11);
    TEST_ASSERT_EQUAL_HEX8(BUSY, bench.lastAcknowledge());

    const Line::Record *record = bench._line.record(0);
    TEST_ASSERT_EQUAL_INT((int)Line::RecordKind::Telegram, (int)record->_kind);
    TEST_ASSERT_EQUAL_UINT8(0, record->_origin); // Platz des Senders
    TEST_ASSERT_EQUAL_UINT8(0, bench._line.record(1)->_origin);

    // Der Busmonitor sah Telegramm und Quittung.
    Bytes seen;
    while (monitor.hostAvailable() > 0)
        seen.push_back((uint8_t)monitor.hostRead());
    Bytes expected = telegram;
    expected.push_back(BUSY);
    TEST_ASSERT_EQUAL_UINT32(expected.size(), seen.size());
    TEST_ASSERT_EQUAL_HEX8_ARRAY(expected.data(), seen.data(), expected.size());

    // Testteilnehmer als Sender: seine Vorgabe zählt dann nicht.
    TEST_ASSERT_TRUE(bench.inject(telegram));
    answerWith(sender, telegram.size(), 0);
    answerWith(receiver, telegram.size(), 0x11);
    TEST_ASSERT_EQUAL_HEX8(ACK, bench.lastAcknowledge());
    TEST_ASSERT_EQUAL_UINT8(Line::ORIGIN_TEST, bench._line.record(bench._line.records() - 1)->_origin);
}

// Plätze und Mitschnitt: höchstens TPUART_EMULATOR_BUS_SLOTS Teilnehmer; ein voller Mitschnitt überschreibt den
// ältesten Eintrag.
void test_receive_line_slots_and_records()
{
    LineBench &bench = startLineBench();
    for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
        bench.add(NCN5130_KIND);

    std::unique_ptr<EmulatorChip> extra = makeChip(NCN5130_KIND);
    TEST_ASSERT_FALSE(bench._line.attach(*extra));
    TEST_ASSERT_TRUE(bench._line.attach(*bench._chips[0])); // schon eingetragen

    for (auto &chip : bench._chips)
        bench._line.detach(*chip);

    // Ohne Empfänger quittiert die Linie sofort mit FFh: je Telegramm zwei Einträge.
    const uint8_t injected = TPUART_EMULATOR_BUS_RECORDS / 2 + 1;
    for (uint8_t i = 0; i < injected; i++)
        TEST_ASSERT_TRUE(bench.inject(standardTelegram((uint16_t)(0x0900 + i), true)));

    TEST_ASSERT_EQUAL_UINT32(TPUART_EMULATOR_BUS_RECORDS, bench._line.records());
    TEST_ASSERT_EQUAL_UINT32(2u * injected, bench._line.recordsSeen());

    // Der älteste gehaltene Eintrag ist das zweite Telegramm (bei gerader Größe), der neueste die letzte Quittung.
    const Line::Record *oldest = bench._line.record(0);
    TEST_ASSERT_EQUAL_INT((int)Line::RecordKind::Telegram, (int)oldest->_kind);
    TEST_ASSERT_EQUAL_HEX8(0x01, oldest->_data[4]);
    const Line::Record *newest = bench._line.record(TPUART_EMULATOR_BUS_RECORDS - 1);
    TEST_ASSERT_EQUAL_INT((int)Line::RecordKind::Acknowledge, (int)newest->_kind);
    TEST_ASSERT_EQUAL_HEX8(NONE, newest->_data[0]);
    TEST_ASSERT_NULL(bench._line.record(TPUART_EMULATOR_BUS_RECORDS));

    bench._line.clearRecords();
    TEST_ASSERT_EQUAL_UINT32(0, bench._line.records());
    TEST_ASSERT_EQUAL_UINT32(0, bench._line.recordsSeen());
}

// Wechselt die Linie mitten im Quittungsfenster (umhängen, abhängen und wieder anhängen), verfällt das Fenster ohne
// Antwort: weder das Lesen der restlichen Bytes noch das nächste Telegramm darf die alte Antwort nachreichen.
void test_receive_bus_change_drops_the_open_window()
{
    for (const Kind &kind : KINDS)
    {
        // Umhängen auf eine andere Linie: die neue bekommt nur die Antwort auf ihr eigenes Telegramm.
        Bench &bench = startBench(kind);
        RecordingBus other;
        Bytes telegram = standardTelegram(GROUP_ADDRESS, true);

        // Dieselbe Linie noch einmal gesetzt ist kein Wechsel: das Fenster bleibt offen, die Antwort kommt.
        bench.receive(telegram);
        bench.read(3);
        bench._chip->attach(&bench._bus);
        bench.send({0x11});
        bench.drain();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._acknowledges.size(), kind._name);
        expectAcknowledge(ACK, bench._bus._acknowledges[0], kind._name, "dieselbe Linie erneut");
        bench._bus._acknowledges.clear();

        bench.receive(telegram);
        bench.read(3);
        bench.send({0x15}); // NAK im Fenster
        bench._chip->attach(&other);
        bench.drain();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._bus._acknowledges.size(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, other._acknowledges.size(), kind._name);

        bench.receive(telegram);
        bench.read(6);
        bench.send({0x11});
        bench.drain();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, other._acknowledges.size(), kind._name);
        expectAcknowledge(ACK, other._acknowledges[0], kind._name, "nach dem Umhängen");
        bench._chip->attach(&bench._bus);

        // An einer Local: abhängen mitten im Fenster und wieder anhängen. Ohne Verfall zählte die alte NAK-Antwort beim
        // nächsten Telegramm sofort als die des Chips.
        LineBench &line = startLineBench();
        EmulatorChip &chip = line.add(kind);
        TEST_ASSERT_TRUE_MESSAGE(line.inject(telegram), kind._name);
        for (int i = 0; i < 3; i++)
            chip.hostRead();
        sendTo(chip, {0x15});
        line._line.detach(chip);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(NONE, line.lastAcknowledge(), kind._name); // abgehängt zählt als FFh
        TEST_ASSERT_TRUE_MESSAGE(line._line.attach(chip), kind._name);

        TEST_ASSERT_TRUE_MESSAGE(line.inject(telegram), kind._name);
        TEST_ASSERT_EQUAL_INT_MESSAGE(-1, line.lastAcknowledge(), kind._name); // keine nachgereichte Antwort

        // Rest des alten Telegramms: kein Fenster mehr, keine Antwort. Dann das neue mit rechtzeitigem U_Ackn.
        for (size_t i = 3; i < telegram.size(); i++)
            chip.hostRead();
        TEST_ASSERT_EQUAL_INT_MESSAGE(-1, line.lastAcknowledge(), kind._name);
        answerWith(chip, telegram.size(), 0x11);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(ACK, line.lastAcknowledge(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(4, line._line.records(), kind._name); // je Telegramm genau eine Quittung
    }
}

// ---------------------------------------------------------------------------------------------------
// Ebene 1: DataLinkLayer an einer Linie
// ---------------------------------------------------------------------------------------------------

struct ReceivedFrame
{
    Bytes _data;
    uint8_t _flags;
    bool _valid;
};

// Ein Gerät: Chip, Interface und Treiber, dazu was beim Treiber ankam und seine Quittungsentscheidung.
struct Node
{
    const Kind &_kind;
    std::unique_ptr<EmulatorChip> _chip;
    Interface::Emulator _interface;
    DataLinkLayer _dll;
    std::vector<ReceivedFrame> _frames;
    std::vector<std::string> _errors;
    uint16_t _group = 0; // diese Gruppe quittiert der Treiber mit _answer
    AckType _answer = AckType::Addressed;

    explicit Node(const Kind &kind)
        : _kind(kind), _chip(makeChip(kind)), _interface(*_chip), _dll(_interface)
    {
        _frames.reserve(8);
        _errors.reserve(8);
        _dll.registerFrameCallback([this](Frame &frame) {
            ReceivedFrame received;
            for (size_t i = 0; i < frame.length(); i++)
                received._data.push_back(frame.data(i));
            received._flags = frame.flags();
            received._valid = frame.isValid();
            _frames.push_back(received);
        });
        _dll.registerCheckAcknowledge([this](uint16_t destination, bool isGroupAddress) {
            return isGroupAddress && _group != 0 && destination == _group ? _answer : AckType::None;
        });
        _dll.registerMessage([this](const char *message, bool error) {
            if (error) _errors.push_back(message);
        });
    }

    ~Node() { _dll.end(); }
};

// Eine Linie mit mehreren Geräten. Die Linie ist zuletzt deklariert und endet zuerst (hängt alle Chips ab), danach
// enden die Geräte samt Treiber.
struct LineRig
{
    std::vector<std::unique_ptr<Node>> _nodes;
    Line _line;

    LineRig() { Timer::instance().setInterval(0); }

    Node &add(const Kind &kind)
    {
        _nodes.emplace_back(new Node(kind));
        Node &node = *_nodes.back();
        TEST_ASSERT_TRUE(_line.attach(*node._chip));
        return node;
    }

    // Ein Takt für alle Treiber, die Zeit läuft dabei einmal weiter.
    void pump(uint32_t ms)
    {
#ifdef ARDUINO
        uint32_t until = millis() + ms;
        while ((int32_t)(millis() - until) < 0)
            step();
#else
        constexpr uint32_t STEP_US = 50;
        for (uint32_t elapsed = 0; elapsed < ms * 1000; elapsed += STEP_US)
        {
            tpuartNativeClockUs() += STEP_US;
            step();
        }
#endif
    }

    void step()
    {
        for (auto &node : _nodes)
        {
            node->_dll.tick();
            node->_dll.loop();
        }
    }

    template <typename Condition> bool pumpUntil(Condition condition, uint32_t limitMs)
    {
        for (uint32_t elapsed = 0; elapsed < limitMs; elapsed++)
        {
            if (condition()) return true;
            pump(1);
        }
        return condition();
    }

    template <typename Condition> void waitFor(Condition condition, const char *message, uint32_t limitMs = 100)
    {
        TEST_ASSERT_TRUE_MESSAGE(pumpUntil(condition, limitMs), message);
    }

    // Alle verbunden und bestimmt; mit Adresse auch konfiguriert (Auto-Quittung im Chip an).
    void connectAll()
    {
        for (auto &node : _nodes)
            node->_dll.begin(node->_kind._type);

        waitFor(
            [this]() {
                for (auto &node : _nodes)
                {
                    if (!node->_dll.isConnected() || node->_dll.bcuChip() == BcuChip::Unknown) return false;
                    if (node->_dll.ownAddress() != 0 && node->_chip->ownAddress() != node->_dll.ownAddress()) return false;
                }
                return true;
            },
            "connect", 600);
    }

    bool inject(const Bytes &telegram)
    {
        _line.clearRecords();
        return _line.injectTelegram(telegram.data(), (uint16_t)telegram.size());
    }

    // Die verknüpfte Quittung zum zuletzt eingespeisten Telegramm; -1, solange sie aussteht.
    int acknowledge() const
    {
        const Line::Record *record = _line.record(1);
        return record == nullptr ? -1 : record->_data[0];
    }

    // Wartet, bis die Linie quittiert hat und jedes Gerät count Telegramme hat. Ein Busmonitor hält das Telegramm
    // noch eine Antwortfrist lang zurück (FrameAck), deshalb großzügig.
    void waitDelivered(size_t count, const char *message)
    {
        waitFor(
            [this, count]() {
                if (acknowledge() < 0) return false;
                for (auto &node : _nodes)
                    if (node->_frames.size() < count) return false;
                return true;
            },
            message);
    }
};

std::unique_ptr<LineRig> g_lineRig;

LineRig &startLineRig()
{
    g_lineRig.reset();
    g_lineRig.reset(new LineRig());
    return *g_lineRig;
}

void stopLineRig()
{
    g_lineRig.reset();
}

void expectNoErrors(const Node &node)
{
    if (!node._errors.empty()) TEST_FAIL_MESSAGE(node._errors.front().c_str());
}

void expectFrame(const ReceivedFrame &frame, const Bytes &telegram, const char *message)
{
    TEST_ASSERT_TRUE_MESSAGE(frame._valid, message);
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(telegram.size(), frame._data.size(), message);
    TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(telegram.data(), frame._data.data(), telegram.size(), message);
}

// B6 - Gruppentelegramm in der Tabelle: der Treiber sendet U_Ackn.req, die Linie sieht CCh, das Telegramm kommt
// vollständig an (alle fünf Varianten, L66).
// B7 - nicht adressiert: kein U_Ackn.req, FFh, das Telegramm kommt trotzdem an.
void test_receive_driver_group_telegram_addressed_and_not()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startLineRig();
        Node &node = rig.add(kind);
        node._group = GROUP_ADDRESS;
        rig.connectAll();

        Bytes addressed = standardTelegram(GROUP_ADDRESS, true);
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(addressed), kind._name);
        rig.waitDelivered(1, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(ACK, rig.acknowledge(), kind._name);
        expectFrame(node._frames[0], addressed, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(node._frames[0]._flags & TP_FRAME_FLAG_ADDRESSED, kind._name);

        Bytes other = standardTelegram(OTHER_GROUP, true);
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(other), kind._name);
        rig.waitDelivered(2, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(NONE, rig.acknowledge(), kind._name);
        expectFrame(node._frames[1], other, kind._name);
        TEST_ASSERT_FALSE_MESSAGE(node._frames[1]._flags & TP_FRAME_FLAG_ADDRESSED, kind._name);

        expectNoErrors(node);
        stopLineRig();
    }
}

// B8 - Einzeltelegramm an die eigene PA: Auto-Quittung des Chips, ohne dass der Treiber quittiert. Fremde PA: FFh.
void test_receive_driver_own_address_is_auto_acknowledged()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startLineRig();
        Node &node = rig.add(kind);
        node._dll.setOwnAddress(OWN_ADDRESS);
        rig.connectAll();

        Bytes own = standardTelegram(OWN_ADDRESS, false);
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(own), kind._name);
        rig.waitDelivered(1, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(ACK, rig.acknowledge(), kind._name);
        expectFrame(node._frames[0], own, kind._name);

        TEST_ASSERT_TRUE_MESSAGE(rig.inject(standardTelegram(FOREIGN_ADDRESS, false)), kind._name);
        rig.waitDelivered(2, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(NONE, rig.acknowledge(), kind._name);

        expectNoErrors(node);
        stopLineRig();
    }
}

// B9 - NAK bzw. BUSY aus checkAcknowledge: 0Ch bzw. C0h auf der Linie.
// B10 - Busy-Modus mit Auto-Quittung: C0h ohne U_Ackn.req des Treibers.
void test_receive_driver_nack_busy_and_busy_mode()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startLineRig();
        Node &node = rig.add(kind);
        node._group = GROUP_ADDRESS;
        node._dll.setOwnAddress(OWN_ADDRESS);
        rig.connectAll();

        node._answer = AckType::Nack;
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(standardTelegram(GROUP_ADDRESS, true)), kind._name);
        rig.waitDelivered(1, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(NACK, rig.acknowledge(), kind._name);

        node._answer = AckType::Busy;
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(standardTelegram(GROUP_ADDRESS, true)), kind._name);
        rig.waitDelivered(2, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(BUSY, rig.acknowledge(), kind._name);

        TEST_ASSERT_TRUE_MESSAGE(node._dll.busyMode(true), kind._name);
        rig.waitFor([&node]() { return node._chip->busyMode(); }, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(standardTelegram(OWN_ADDRESS, false)), kind._name);
        rig.waitDelivered(3, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(BUSY, rig.acknowledge(), kind._name);

        expectNoErrors(node);
        stopLineRig();
    }
}

// B12 - erweitertes Telegramm mit 263 Byte und Standardtelegramm mit Mindestlänge (8 Byte) kommen vollständig an und
// werden quittiert - auch beim Siemens-Chip, der zwar nur 64 Oktette senden kann, empfangen aber transparent.
void test_receive_driver_longest_and_shortest_telegram()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startLineRig();
        Node &node = rig.add(kind);
        node._group = GROUP_ADDRESS;
        rig.connectAll();

        Bytes longest = extendedTelegram(GROUP_ADDRESS, true, 254);
        TEST_ASSERT_EQUAL_UINT32(263, longest.size());
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(longest), kind._name);
        rig.waitDelivered(1, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(ACK, rig.acknowledge(), kind._name);
        expectFrame(node._frames[0], longest, kind._name);

        Bytes shortest = standardTelegram(GROUP_ADDRESS, true, 0);
        TEST_ASSERT_EQUAL_UINT32(8, shortest.size());
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(shortest), kind._name);
        rig.waitDelivered(2, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(ACK, rig.acknowledge(), kind._name);
        expectFrame(node._frames[1], shortest, kind._name);

        expectNoErrors(node);
        stopLineRig();
    }
}

// B13 - dasselbe Telegramm noch einmal mit gelöschtem Wiederholungsbit: der Wiederholungsfilter markiert es. Jede
// Chipvariante (L66).
void test_receive_driver_repetition_is_filtered()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startLineRig();
        Node &node = rig.add(kind);
        node._group = GROUP_ADDRESS;
        rig.connectAll();

        Bytes original = standardTelegram(GROUP_ADDRESS, true, 1, false);
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(original), kind._name);
        rig.waitDelivered(1, kind._name);
        TEST_ASSERT_FALSE_MESSAGE(node._frames[0]._flags & TP_FRAME_FLAG_FILTERED, kind._name);

        Bytes repetition = standardTelegram(GROUP_ADDRESS, true, 1, true);
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(repetition), kind._name);
        rig.waitDelivered(2, kind._name);
        expectFrame(node._frames[1], repetition, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(node._frames[1]._flags & TP_FRAME_FLAG_FILTERED, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(ACK, rig.acknowledge(), kind._name); // quittiert wird die Wiederholung trotzdem

        expectNoErrors(node);
        stopLineRig();
    }
}

// B14 - Busmonitor: das Telegramm samt der Quittung eines anderen Geräts kommt an, der Monitor quittiert selbst nicht.
// Ohne anderes Gerät bleibt die Linie bei FFh, und der Monitor meldet das Telegramm ohne Quittung.
void test_receive_driver_bus_monitor()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startLineRig();
        Node &monitor = rig.add(kind);
        Node &other = rig.add(NCN5130_KIND);
        monitor._dll.setOwnAddress(OWN_ADDRESS);
        other._group = GROUP_ADDRESS;
        rig.connectAll();

        TEST_ASSERT_TRUE_MESSAGE(monitor._dll.startMonitoring(), kind._name);
        rig.waitFor([&monitor]() { return monitor._dll.isBusMonitor() && monitor._chip->busMonitor(); }, kind._name);

        other._answer = AckType::Busy;
        Bytes telegram = standardTelegram(GROUP_ADDRESS, true);
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(telegram), kind._name);
        rig.waitDelivered(1, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(BUSY, rig.acknowledge(), kind._name);
        expectFrame(monitor._frames[0], telegram, kind._name);
        uint8_t flags = monitor._frames[0]._flags;
        TEST_ASSERT_TRUE_MESSAGE(flags & TP_FRAME_FLAG_ACK, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(flags & TP_FRAME_FLAG_ACK_BUSY, kind._name);
        TEST_ASSERT_FALSE_MESSAGE(flags & TP_FRAME_FLAG_ADDRESSED, kind._name); // beobachtet, nicht selbst quittiert

        // Telegramm an die eigene PA des Monitors, das sonst niemand quittiert: FFh, keine Quittung beim Monitor.
        Bytes own = standardTelegram(OWN_ADDRESS, false);
        TEST_ASSERT_TRUE_MESSAGE(rig.inject(own), kind._name);
        rig.waitDelivered(2, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(NONE, rig.acknowledge(), kind._name);
        expectFrame(monitor._frames[1], own, kind._name);
        TEST_ASSERT_FALSE_MESSAGE(monitor._frames[1]._flags & TP_FRAME_FLAG_ACK, kind._name);

        expectNoErrors(monitor);
        stopLineRig();
    }
}

// E25 (Vorbereitung, ohne Senden) und Prüfpunkt Timer: drei DataLinkLayer an einer Linie, getickt allein aus pump().
// Alle verbinden sich, jeder bekommt das Telegramm, und die Linie verknüpft die Antworten ihrer Treiber per UND.
// Der Timer trägt nur den ersten ein (ein Platz) und läuft nicht - die übrigen brauchen ihn nicht.
void test_receive_line_drives_several_drivers_without_timer()
{
    LineRig &rig = startLineRig();
    Node &first = rig.add(NCN5130_KIND);
    Node &second = rig.add(TPUART2_KIND);
    Node &third = rig.add(KINDS[0]);
    first._group = GROUP_ADDRESS;
    second._group = GROUP_ADDRESS;
    third._group = GROUP_ADDRESS;
    rig.connectAll();

    TEST_ASSERT_FALSE(Timer::instance().running());

    Bytes telegram = standardTelegram(GROUP_ADDRESS, true);
    TEST_ASSERT_TRUE(rig.inject(telegram));
    rig.waitDelivered(1, "alle Addressed");
    TEST_ASSERT_EQUAL_HEX8(ACK, rig.acknowledge());

    second._answer = AckType::Nack;
    TEST_ASSERT_TRUE(rig.inject(telegram));
    rig.waitDelivered(2, "einer Nack");
    TEST_ASSERT_EQUAL_HEX8(NACK, rig.acknowledge());

    for (auto &node : rig._nodes)
    {
        expectFrame(node->_frames[0], telegram, node->_kind._name);
        expectFrame(node->_frames[1], telegram, node->_kind._name);
        expectNoErrors(*node);
    }
    stopLineRig();
}

} // namespace

// Für tearDown() in test_main.cpp.
void releaseEmulatorReceiveRig()
{
    g_lineRig.reset();
    g_lineBench.reset();
    g_bench.reset();
}

void runEmulatorReceiveTests()
{
    RUN_TEST(test_receive_answer_follows_the_read_of_the_last_byte);
    RUN_TEST(test_receive_acknowledge_request_counts_only_before_the_last_byte);
    RUN_TEST(test_receive_acknowledge_request_bits);
    RUN_TEST(test_receive_auto_acknowledge_in_both_frame_formats);
    RUN_TEST(test_receive_frame_error_is_nack_when_addressed);
    RUN_TEST(test_receive_busy_mode);
    RUN_TEST(test_receive_without_listening_host_decides_at_once);
    RUN_TEST(test_receive_muted_chip_answers_none_at_once);
    RUN_TEST(test_receive_overflow_and_next_telegram_close_the_window);
    RUN_TEST(test_receive_flush_end_and_reset_close_the_window);
    RUN_TEST(test_receive_ncn_stop_mode_receives_nothing);
    RUN_TEST(test_receive_bus_monitor_passes_everything_and_stays_silent);
    RUN_TEST(test_receive_line_combines_acknowledges_with_and);
    RUN_TEST(test_receive_line_rules);
    RUN_TEST(test_receive_line_test_participant_joins_the_and);
    RUN_TEST(test_receive_line_slots_and_records);
    RUN_TEST(test_receive_bus_change_drops_the_open_window);
    RUN_TEST(test_receive_driver_group_telegram_addressed_and_not);
    RUN_TEST(test_receive_driver_own_address_is_auto_acknowledged);
    RUN_TEST(test_receive_driver_nack_busy_and_busy_mode);
    RUN_TEST(test_receive_driver_longest_and_shortest_telegram);
    RUN_TEST(test_receive_driver_repetition_is_filtered);
    RUN_TEST(test_receive_driver_bus_monitor);
    RUN_TEST(test_receive_line_drives_several_drivers_without_timer);
}
