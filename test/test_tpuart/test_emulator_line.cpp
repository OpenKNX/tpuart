// TESTS DES SENDEWEGS MIT ECHTEN DATALINKLAYERN, EBENE 1 (Schritt 4).
//
// DataLinkLayer -> Interface::Emulator -> Emulator -> Bus::Local, mehrere Geräte an einer Linie: Senden mit Echo und
// L_Data.con (C15, E25), Wiederholungen (C16-C20, E27), lange Telegramme (C21, I53, L68), Prioritäten (C22),
// Arbitrierung (D23, D24) und die Fälle I47, I48, I50, I51, L60, L61, L63, L64.
//
// Maßstab ist das Datenblatt (docs/agents/Emulator.md), nicht der Treiber; er ist hier nur Gegenstelle. Wo der Treiber
// etwas anders macht, als man erwarten könnte, hält der Fall sein tatsächliches Verhalten fest und sagt es dazu.
//
// Der Timer hat nur einen Platz; mit setInterval(0) läuft er nie an, getickt wird allein aus pump() (siehe
// test_emulator_receive.cpp). Die Vorrichtung lebt auf dem Heap und wird in tearDown() freigegeben
// (releaseEmulatorLineRig()), weil Unity bei einem Fehlschlag per longjmp aus dem Fall springt.

#include <Arduino.h>
#include <unity.h>

#include <initializer_list>
#include <memory>
#include <stdio.h>
#include <string.h>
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

constexpr uint16_t ADDRESS_A = 0x1101; // 1.1.1
constexpr uint16_t ADDRESS_B = 0x1102;
constexpr uint16_t ADDRESS_C = 0x1103;
constexpr uint16_t ADDRESS_D = 0x1104;
constexpr uint16_t ADDRESS_NOBODY = 0x11FE;
constexpr uint16_t ADDRESS_TEST = 0x1109;
constexpr uint16_t GROUP_ADDRESS = 0x0901; // 1/1/1

constexpr uint8_t CONFIRMED = TP_FRAME_FLAG_TX | TP_FRAME_FLAG_DATA_CON | TP_FRAME_FLAG_ACK;
constexpr uint8_t ACK_FLAGS = TP_FRAME_FLAG_TX | TP_FRAME_FLAG_DATA_CON | TP_FRAME_FLAG_ACK | TP_FRAME_FLAG_ACK_NACK |
                              TP_FRAME_FLAG_ACK_BUSY;

// ---------------------------------------------------------------------------------------------------
// Chipvarianten und Telegramme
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

const Kind &NCN5120_KIND = KINDS[0];
const Kind &NCN5130_KIND = KINDS[2];
const Kind &TPUART2_KIND = KINDS[3];

std::unique_ptr<EmulatorChip> makeChip(const Kind &kind)
{
    if (kind._siemens) return std::unique_ptr<EmulatorChip>(new Siemens(kind._siemensVariant));
    return std::unique_ptr<EmulatorChip>(new Ncn(kind._ncn));
}

uint8_t checksumOf(const Bytes &data, size_t length)
{
    uint8_t value = 0;
    for (size_t i = 0; i < length; i++)
        value ^= data[i];
    return (uint8_t)~value;
}

// Standardtelegramm, Steuerbyte control (Priorität in Bit 3-2, R in Bit 5), lg Nutzoktette.
Bytes standardTelegram(uint16_t source, uint16_t destination, bool group, uint8_t lg = 1, uint8_t control = 0xBC)
{
    Bytes data = {control,
                  (uint8_t)(source >> 8),
                  (uint8_t)source,
                  (uint8_t)(destination >> 8),
                  (uint8_t)destination,
                  (uint8_t)((group ? 0x80 : 0x00) | 0x60 | (lg & 0x0F)),
                  0x00};
    for (uint8_t i = 0; i < lg; i++)
        data.push_back((uint8_t)(i == 0 ? 0x80 : i + source));
    data.push_back(checksumOf(data, data.size()));
    return data;
}

// Erweitertes Gruppentelegramm, Länge 9 + lg.
Bytes extendedTelegram(uint16_t source, uint16_t lg, uint8_t control = 0x3C)
{
    Bytes data = {control,
                  0xE0,
                  (uint8_t)(source >> 8),
                  (uint8_t)source,
                  (uint8_t)(GROUP_ADDRESS >> 8),
                  (uint8_t)GROUP_ADDRESS,
                  (uint8_t)lg,
                  0x00};
    for (uint16_t i = 0; i < lg; i++)
        data.push_back((uint8_t)(i * 5 + source));
    data.push_back(checksumOf(data, data.size()));
    return data;
}

Bytes repeated(const Bytes &telegram)
{
    Bytes data = telegram;
    data[0] = (uint8_t)(data[0] & ~0x20);
    data.back() = checksumOf(data, data.size() - 1);
    return data;
}

Bytes concat(std::initializer_list<Bytes> parts)
{
    Bytes all;
    for (const Bytes &part : parts)
        all.insert(all.end(), part.begin(), part.end());
    return all;
}

void expectBytes(const Bytes &expected, const Bytes &actual, const char *message)
{
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected.size(), actual.size(), message);
    if (!expected.empty()) TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expected.data(), actual.data(), expected.size(), message);
}

// ---------------------------------------------------------------------------------------------------
// Vorrichtung
// ---------------------------------------------------------------------------------------------------

struct ReceivedFrame
{
    Bytes _data;
    uint8_t _flags;
    bool _valid;
};

// Ein Gerät: Chip, Interface, Treiber, was beim Treiber ankam, und seine Quittungsentscheidung für _group.
struct Node
{
    const Kind &_kind;
    std::unique_ptr<EmulatorChip> _chip;
    Interface::Emulator _interface;
    DataLinkLayer _dll;
    std::vector<ReceivedFrame> _frames;
    std::vector<std::string> _errors;
    uint16_t _group = 0;
    AckType _answer = AckType::Addressed;
    std::vector<AckType> _answers; // vor _answer der Reihe nach verbraucht
    bool _held = false;            // die Hauptschleife steht: weder tick() noch loop()

    explicit Node(const Kind &kind)
        : _kind(kind), _chip(makeChip(kind)), _interface(*_chip), _dll(_interface)
    {
        _frames.reserve(64);
        _errors.reserve(16);
        _dll.registerFrameCallback([this](Frame &frame) {
            ReceivedFrame received;
            for (size_t i = 0; i < frame.length(); i++)
                received._data.push_back(frame.data(i));
            received._flags = frame.flags();
            received._valid = frame.isValid();
            _frames.push_back(received);
        });
        _dll.registerCheckAcknowledge([this](uint16_t destination, bool isGroupAddress) {
            if (!isGroupAddress || _group == 0 || destination != _group) return AckType::None;
            if (_answers.empty()) return _answer;
            AckType answer = _answers.front();
            _answers.erase(_answers.begin());
            return answer;
        });
        _dll.registerMessage([this](const char *message, bool error) {
            if (error) _errors.push_back(message);
        });
    }

    ~Node() { _dll.end(); }

    bool send(const Bytes &telegram) { return _dll.pushTransmitQueue(telegram.data(), telegram.size()); }

    // Die eigenen Telegramme, wie der Treiber sie meldet (Echo mit TX).
    std::vector<ReceivedFrame> own() const
    {
        std::vector<ReceivedFrame> result;
        for (const ReceivedFrame &frame : _frames)
            if (frame._flags & TP_FRAME_FLAG_TX) result.push_back(frame);
        return result;
    }

    std::vector<ReceivedFrame> foreign() const
    {
        std::vector<ReceivedFrame> result;
        for (const ReceivedFrame &frame : _frames)
            if (!(frame._flags & TP_FRAME_FLAG_TX)) result.push_back(frame);
        return result;
    }

    size_t confirmations() const
    {
        size_t count = 0;
        for (const ReceivedFrame &frame : _frames)
            if (frame._flags & TP_FRAME_FLAG_DATA_CON) count++;
        return count;
    }

    // Bestätigungsflags des letzten bestätigten eigenen Telegramms.
    uint8_t lastConfirmation() const
    {
        for (size_t i = _frames.size(); i > 0; i--)
            if (_frames[i - 1]._flags & TP_FRAME_FLAG_DATA_CON) return (uint8_t)(_frames[i - 1]._flags & ACK_FLAGS);
        return 0;
    }

    void clear()
    {
        _frames.clear();
        _errors.clear();
    }
};

struct LineRig
{
    std::vector<std::unique_ptr<Node>> _nodes;
    Line _line;

    LineRig() { Timer::instance().setInterval(0); }

    Node &add(const Kind &kind, uint16_t address = 0)
    {
        _nodes.emplace_back(new Node(kind));
        Node &node = *_nodes.back();
        if (address != 0) node._dll.setOwnAddress(address);
        TEST_ASSERT_TRUE(_line.attach(*node._chip));
        return node;
    }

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
            if (node->_held) continue;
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

    template <typename Condition> void waitFor(Condition condition, const char *message, uint32_t limitMs = 200)
    {
        TEST_ASSERT_TRUE_MESSAGE(pumpUntil(condition, limitMs), message);
    }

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
        _line.clearRecords();
    }

    // Zähler im Treiber setzen und warten, bis sie im Chip stehen.
    void setRepetitions(Node &node, uint8_t nack, uint8_t busy)
    {
        TEST_ASSERT_TRUE(node._dll.setRepetitions(nack, busy));
        waitFor([&node, nack, busy]() { return node._chip->nackRepetitions() == nack && node._chip->busyRepetitions() == busy; },
                "repetitions");
    }

    // Sendet und wartet, bis der Sender count Bestätigungen insgesamt hat und die Linie ruht.
    void sendAndConfirm(Node &sender, const Bytes &telegram, const char *message, uint32_t limitMs = 300)
    {
        size_t before = sender.confirmations();
        TEST_ASSERT_TRUE_MESSAGE(sender.send(telegram), message);
        waitFor([&sender, before, this]() { return sender.confirmations() > before && !_line.awaitingAcknowledge(); }, message,
                limitMs);
        pump(2); // Empfänger lesen zu Ende
    }

    std::vector<Bytes> telegrams() const
    {
        std::vector<Bytes> result;
        for (size_t i = 0; i < _line.records(); i++)
        {
            const Line::Record *record = _line.record(i);
            if (record->_kind == Line::RecordKind::Telegram) result.push_back(Bytes(record->_data, record->_data + record->_length));
        }
        return result;
    }

    Bytes acknowledges() const
    {
        Bytes result;
        for (size_t i = 0; i < _line.records(); i++)
        {
            const Line::Record *record = _line.record(i);
            if (record->_kind == Line::RecordKind::Acknowledge) result.push_back(record->_data[0]);
        }
        return result;
    }

    Bytes trace() const
    {
        Bytes result;
        for (size_t i = 0; i < _line.records(); i++)
        {
            const Line::Record *record = _line.record(i);
            result.insert(result.end(), record->_data, record->_data + record->_length);
        }
        return result;
    }
};

std::unique_ptr<LineRig> g_rig;

LineRig &startRig()
{
    g_rig.reset();
    g_rig.reset(new LineRig());
    return *g_rig;
}

void stopRig()
{
    g_rig.reset();
}

void expectNoErrors(const Node &node)
{
    if (!node._errors.empty())
    {
        std::string message = std::string(node._kind._name) + ": " + node._errors.front();
        TEST_FAIL_MESSAGE(message.c_str());
    }
}

void expectFrame(const ReceivedFrame &frame, const Bytes &telegram, const char *message)
{
    TEST_ASSERT_TRUE_MESSAGE(frame._valid, message);
    expectBytes(telegram, frame._data, message);
}

// Die Telegramme im Mitschnitt: der erste Versuch wie gegeben, jede weitere Sendung mit R = 0.
void expectSends(const LineRig &rig, const Bytes &telegram, size_t count, const char *message)
{
    std::vector<Bytes> sends = rig.telegrams();
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(count, sends.size(), message);
    for (size_t i = 0; i < sends.size(); i++)
        expectBytes(i == 0 ? telegram : repeated(telegram), sends[i], message);
}

// ---------------------------------------------------------------------------------------------------
// C15, E25 - Senden mit Quittung
// ---------------------------------------------------------------------------------------------------

// C15 / E25: zwei Treiber tauschen ein Gruppen- und ein Einzeltelegramm aus, je mit Quittung. Der Sender meldet sein
// Telegramm einmal, mit TX und positiver Bestätigung; der Empfänger bekommt es vollständig. Jede Chipvariante sendet.
void test_line_driver_exchange_with_acknowledge()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startRig();
        Node &a = rig.add(kind, ADDRESS_A);
        Node &b = rig.add(NCN5130_KIND, ADDRESS_B);
        b._group = GROUP_ADDRESS;
        rig.connectAll();

        Bytes group = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
        rig.sendAndConfirm(a, group, kind._name);
        expectSends(rig, group, 1, kind._name);
        expectBytes({ACK}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, a.own().size(), kind._name);
        expectFrame(a.own()[0], group, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, a.lastConfirmation(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, b._frames.size(), kind._name);
        expectFrame(b._frames[0], group, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(b._frames[0]._flags & TP_FRAME_FLAG_ADDRESSED, kind._name);

        // Einzeltelegramm von B an A: die Auto-Quittung von As Chip quittiert.
        rig._line.clearRecords();
        Bytes single = standardTelegram(ADDRESS_B, ADDRESS_A, false);
        rig.sendAndConfirm(b, single, kind._name);
        expectBytes({ACK}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, b.lastConfirmation(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, a.foreign().size(), kind._name);
        expectFrame(a.foreign()[0], single, kind._name);

        expectNoErrors(a);
        expectNoErrors(b);
        stopRig();
    }
}

// ---------------------------------------------------------------------------------------------------
// C16-C20, E27 - Wiederholungen
// ---------------------------------------------------------------------------------------------------

// C16: NAK -> drei Wiederholungen mit R = 0 -> negativ. C18 / E27: Einzeltelegramm an eine PA, die es nicht gibt ->
// FFh -> Wiederholungen -> negativ. C17: BUSY mit eigenem Zähler (NACK 1, BUSY 2 -> drei Sendungen). C19: erst NAK,
// dann ACK -> zwei Sendungen, positiv. C20: Zähler 0 -> eine Sendung. Jede Chipvariante sendet.
void test_line_driver_repetitions()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startRig();
        Node &sender = rig.add(kind, ADDRESS_A);
        Node &receiver = rig.add(NCN5130_KIND, ADDRESS_B);
        receiver._group = GROUP_ADDRESS;
        rig.connectAll();
        Bytes group = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
        const uint8_t NEGATIVE = CONFIRMED | TP_FRAME_FLAG_ACK_NACK;

        // C16
        receiver._answer = AckType::Nack;
        rig.sendAndConfirm(sender, group, kind._name);
        expectSends(rig, group, 4, kind._name);
        expectBytes({NACK, NACK, NACK, NACK}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(NEGATIVE, sender.lastConfirmation(), kind._name);
        // Der Treiber meldet jedes Echo: die ersten drei ohne Bestätigung (das nächste Echo beendet das Warten,
        // docs/agents/Transmitter.md), das letzte mit der negativen.
        std::vector<ReceivedFrame> echoes = sender.own();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(4, echoes.size(), kind._name);
        for (size_t i = 0; i < echoes.size(); i++)
        {
            expectFrame(echoes[i], i == 0 ? group : repeated(group), kind._name);
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(i < 3 ? TP_FRAME_FLAG_TX : NEGATIVE, echoes[i]._flags & ACK_FLAGS, kind._name);
        }

        // C18 / E27
        rig._line.clearRecords();
        Bytes nobody = standardTelegram(ADDRESS_A, ADDRESS_NOBODY, false);
        rig.sendAndConfirm(sender, nobody, kind._name);
        expectSends(rig, nobody, 4, kind._name);
        expectBytes({NONE, NONE, NONE, NONE}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(NEGATIVE, sender.lastConfirmation(), kind._name);

        // C17
        rig.setRepetitions(sender, 1, 2);
        rig._line.clearRecords();
        receiver._answer = AckType::Busy;
        rig.sendAndConfirm(sender, group, kind._name);
        expectSends(rig, group, 3, kind._name);
        expectBytes({BUSY, BUSY, BUSY}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(NEGATIVE, sender.lastConfirmation(), kind._name);

        // C19
        rig._line.clearRecords();
        receiver._answers = {AckType::Nack};
        receiver._answer = AckType::Addressed;
        rig.sendAndConfirm(sender, group, kind._name);
        expectSends(rig, group, 2, kind._name);
        expectBytes({NACK, ACK}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, sender.lastConfirmation(), kind._name);

        // C20
        rig.setRepetitions(sender, 0, 0);
        rig._line.clearRecords();
        receiver._answer = AckType::Nack;
        rig.sendAndConfirm(sender, group, kind._name);
        expectSends(rig, group, 1, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(NEGATIVE, sender.lastConfirmation(), kind._name);

        expectNoErrors(sender);
        expectNoErrors(receiver);
        stopRig();
    }
}

// ---------------------------------------------------------------------------------------------------
// C21, I53, L68 - lange Telegramme und Grenzlängen
// ---------------------------------------------------------------------------------------------------

// C21 / I53: ein NCN sendet über 64 Oktette (U_L_DataOffset.req) bis 263 an einen NCN- und einen Siemens-Empfänger -
// sie kommen dort vollständig an. ACHTUNG: Positionen 64, 128, 192 und 256 schreibt der Treiber mit 80h bei Offset != 0,
// und der Emulator deutet das als U_L_DataCont.req - abgeleitete Festlegung, NICHT an der Hardware bestätigt
// (docs/agents/Emulator.md, Vereinfachungen). Ein Siemens-Sender: 64 Oktette gehen, 65 lehnt der Treiber ab
// (Servicetabelle, Siemens S. 21).
void test_line_driver_long_telegrams()
{
    LineRig &rig = startRig();
    Node &ncn = rig.add(NCN5130_KIND, ADDRESS_A);
    Node &siemens = rig.add(TPUART2_KIND, ADDRESS_B);
    Node &other = rig.add(NCN5120_KIND, ADDRESS_C);
    siemens._group = GROUP_ADDRESS;
    other._group = GROUP_ADDRESS;
    ncn._group = GROUP_ADDRESS;
    rig.connectAll();

    const uint16_t LENGTHS[] = {56, 100, 191, 254}; // 65, 109, 200, 263 Oktette
    for (uint16_t lg : LENGTHS)
    {
        rig._line.clearRecords();
        Bytes telegram = extendedTelegram(ADDRESS_A, lg);
        rig.sendAndConfirm(ncn, telegram, "NCN lang");
        expectSends(rig, telegram, 1, "NCN lang");
        TEST_ASSERT_EQUAL_HEX8(CONFIRMED, ncn.lastConfirmation());
        expectFrame(siemens._frames.back(), telegram, "Siemens empfängt");
        expectFrame(other._frames.back(), telegram, "NCN5120 empfängt");
    }

    rig._line.clearRecords();
    Bytes limit = extendedTelegram(ADDRESS_B, 55); // 64 Oktette
    rig.sendAndConfirm(siemens, limit, "Siemens 64");
    expectSends(rig, limit, 1, "Siemens 64");
    expectFrame(ncn._frames.back(), limit, "Siemens 64 beim NCN");

    TEST_ASSERT_FALSE(siemens.send(extendedTelegram(ADDRESS_B, 56))); // 65 Oktette
    TEST_ASSERT_EQUAL_UINT32(1, siemens._errors.size());
    TEST_ASSERT_NOT_NULL(strstr(siemens._errors[0].c_str(), "at most"));

    expectNoErrors(ncn);
    expectNoErrors(other);
    stopRig();
}

// L68: Standard- und erweiterte Telegramme in Grenzlängen gemischt auf einer Linie, von NCN- und Siemens-Sendern, an
// Empfänger mit beiden Chipfamilien. Jeder Empfänger bekommt alles in Reihenfolge.
void test_line_driver_mixed_lengths()
{
    LineRig &rig = startRig();
    Node &ncn = rig.add(NCN5130_KIND, ADDRESS_A);
    Node &siemens = rig.add(TPUART2_KIND, ADDRESS_B);
    Node &plus = rig.add(KINDS[4], ADDRESS_C);
    Node &old = rig.add(NCN5120_KIND, ADDRESS_D);
    for (auto &node : rig._nodes)
        node->_group = GROUP_ADDRESS;
    rig.connectAll();

    struct Step
    {
        Node *_sender;
        Bytes _telegram;
    };
    std::vector<Step> steps = {
        {&ncn, standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 0)},      // 8, kürzestes
        {&ncn, extendedTelegram(ADDRESS_A, 254)},                         // 263, längstes
        {&siemens, standardTelegram(ADDRESS_B, GROUP_ADDRESS, true, 15)}, // 23, längstes Standardtelegramm
        {&ncn, extendedTelegram(ADDRESS_A, 0)},                           // 9, kürzestes erweitertes
        {&siemens, extendedTelegram(ADDRESS_B, 55)},                      // 64, Siemens-Grenze
        {&plus, standardTelegram(ADDRESS_C, ADDRESS_D, false, 3)},        // Einzeltelegramm, Auto-Quittung
        {&old, extendedTelegram(ADDRESS_D, 120)},
    };

    for (Step &step : steps)
    {
        rig._line.clearRecords();
        rig.sendAndConfirm(*step._sender, step._telegram, step._sender->_kind._name);
        expectBytes({ACK}, rig.acknowledges(), step._sender->_kind._name);
        TEST_ASSERT_EQUAL_HEX8(CONFIRMED, step._sender->lastConfirmation());
    }

    for (auto &node : rig._nodes)
    {
        std::vector<ReceivedFrame> received = node->foreign();
        std::vector<Bytes> expected;
        for (Step &step : steps)
            if (step._sender != node.get()) expected.push_back(step._telegram);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected.size(), received.size(), node->_kind._name);
        for (size_t i = 0; i < expected.size(); i++)
            expectFrame(received[i], expected[i], node->_kind._name);
        expectNoErrors(*node);
    }
    stopRig();
}

// ---------------------------------------------------------------------------------------------------
// C22 - Prioritäten
// ---------------------------------------------------------------------------------------------------

// C22: vier Telegramme in der Sendewarteschlange. Das erste ist sofort vorgelegt und lässt sich nicht zurückholen
// (docs/agents/Transmitter.md, Inversion um genau ein Telegramm); danach System > Urgent > Normal (Rohwerte des
// Steuerbytes 0, 2, 1). Jede Chipvariante sendet (L66).
void test_line_driver_priorities()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startRig();
        Node &sender = rig.add(kind, ADDRESS_A);
        Node &receiver = rig.add(TPUART2_KIND, ADDRESS_B);
        receiver._group = GROUP_ADDRESS;
        rig.connectAll();

        Bytes low = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 1, 0xBC);
        Bytes normal = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 2, 0xB4);
        Bytes urgent = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 3, 0xB8);
        Bytes system = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 4, 0xB0);
        TEST_ASSERT_TRUE(sender.send(low));
        TEST_ASSERT_TRUE(sender.send(normal));
        TEST_ASSERT_TRUE(sender.send(urgent));
        TEST_ASSERT_TRUE(sender.send(system));

        rig.waitFor([&sender, &rig]() { return sender.confirmations() == 4 && !rig._line.awaitingAcknowledge(); },
                    kind._name);
        expectBytes(concat({low, {ACK}, system, {ACK}, urgent, {ACK}, normal, {ACK}}), rig.trace(), kind._name);

        std::vector<ReceivedFrame> received = receiver.foreign();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(4, received.size(), kind._name);
        expectFrame(received[1], system, kind._name);

        expectNoErrors(sender);
        expectNoErrors(receiver);
        stopRig();
    }
}

// ---------------------------------------------------------------------------------------------------
// D23, D24 - Arbitrierung
// ---------------------------------------------------------------------------------------------------

// D24 / D23: zwei Treiber werden fertig, während ein fremdes Telegramm auf der Linie ist (ein dritter Teilnehmer
// steht mit seiner Hauptschleife und hat noch nicht geantwortet). Beide senden, sobald es quittiert ist: A (Platz 0)
// gewinnt, C verliert, sieht laut Entscheid sein volles Echo, As Telegramm, sein zweites Echo mit R = 0 und dann
// L_Data.con. Beide Telegramme stehen genau einmal auf der Linie, beide werden positiv bestätigt, und B bekommt jedes
// genau einmal.
void test_line_driver_arbitration()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startRig();
        Node &a = rig.add(NCN5130_KIND, ADDRESS_A);
        Node &c = rig.add(kind, ADDRESS_C);
        Node &b = rig.add(TPUART2_KIND, ADDRESS_B);
        b._group = GROUP_ADDRESS;
        rig.connectAll();

        Bytes first = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true);
        Bytes fromA = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 2);
        Bytes fromC = standardTelegram(ADDRESS_C, GROUP_ADDRESS, true, 3);

        b._held = true;
        TEST_ASSERT_TRUE(rig._line.injectTelegram(first.data(), (uint16_t)first.size()));
        TEST_ASSERT_TRUE(a.send(fromA));
        TEST_ASSERT_TRUE(c.send(fromC));
        uint16_t length = 0;
        rig.waitFor([&]() { return a._chip->pendingTelegram(length) != nullptr && c._chip->pendingTelegram(length) != nullptr; },
                    kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._line.awaitingAcknowledge(), kind._name); // B hat noch nicht geantwortet
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, rig.telegrams().size(), kind._name);

        b._held = false;
        rig.waitFor([&]() { return a.confirmations() == 1 && c.confirmations() == 1 && !rig._line.awaitingAcknowledge(); },
                    kind._name);
        rig.pump(2);

        expectBytes(concat({first, {ACK}, fromA, {ACK}, repeated(fromC), {ACK}}), rig.trace(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, a.lastConfirmation(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, c.lastConfirmation(), kind._name);

        // C, wie der Treiber es meldet: das erste Echo ohne Bestätigung (das fremde Telegramm beendet das Warten,
        // docs/agents/Transmitter.md), As Telegramm, das Wiederholungsecho mit Bestätigung.
        std::vector<ReceivedFrame> fromChip = c._frames;
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(4, fromChip.size(), kind._name);
        expectFrame(fromChip[0], first, kind._name);
        expectFrame(fromChip[1], fromC, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(TP_FRAME_FLAG_TX, fromChip[1]._flags & ACK_FLAGS, kind._name);
        expectFrame(fromChip[2], fromA, kind._name);
        expectFrame(fromChip[3], repeated(fromC), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, fromChip[3]._flags & ACK_FLAGS, kind._name);

        TEST_ASSERT_EQUAL_UINT32_MESSAGE(3, b._frames.size(), kind._name);
        expectFrame(b._frames[1], fromA, kind._name);
        expectFrame(b._frames[2], repeated(fromC), kind._name);

        expectNoErrors(a);
        expectNoErrors(b);
        expectNoErrors(c);
        stopRig();
    }
}

// ---------------------------------------------------------------------------------------------------
// I47, I48, I50, I51
// ---------------------------------------------------------------------------------------------------

// I47: Gruppentelegramm an drei Teilnehmer, einer quittiert zuerst mit NAK. Der Sender wiederholt (UND: NAK), und wer
// das Telegramm schon hat, verwirft die Wiederholung über den Wiederholungsfilter. Jede Chipvariante sendet (L66), die
// Empfänger sind gemischt.
void test_line_driver_repetition_filter_end_to_end()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startRig();
        Node &sender = rig.add(kind, ADDRESS_A);
        Node &first = rig.add(TPUART2_KIND, ADDRESS_B);
        Node &second = rig.add(NCN5120_KIND, ADDRESS_C);
        Node &picky = rig.add(KINDS[4], ADDRESS_D);
        first._group = GROUP_ADDRESS;
        second._group = GROUP_ADDRESS;
        picky._group = GROUP_ADDRESS;
        picky._answers = {AckType::Nack};
        rig.connectAll();

        Bytes telegram = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
        rig.sendAndConfirm(sender, telegram, kind._name);
        expectSends(rig, telegram, 2, kind._name);
        expectBytes({NACK, ACK}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, sender.lastConfirmation(), kind._name);

        for (Node *node : {&first, &second, &picky})
        {
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, node->_frames.size(), node->_kind._name);
            expectFrame(node->_frames[0], telegram, node->_kind._name);
            TEST_ASSERT_FALSE_MESSAGE(node->_frames[0]._flags & TP_FRAME_FLAG_FILTERED, node->_kind._name);
            expectFrame(node->_frames[1], repeated(telegram), node->_kind._name);
            TEST_ASSERT_TRUE_MESSAGE(node->_frames[1]._flags & TP_FRAME_FLAG_FILTERED, node->_kind._name);
            expectNoErrors(*node);
        }
        stopRig();
    }
}

// I48: ein Teilnehmer im Busy-Modus. Der BUSY-Zähler des Senders läuft ab, negatives L_Data.con; nach dem Beenden des
// Busy-Modus kommt das nächste Telegramm durch. Jede Chipvariante im Busy-Modus (L66).
void test_line_driver_busy_participant()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startRig();
        Node &sender = rig.add(NCN5130_KIND, ADDRESS_A);
        Node &busy = rig.add(kind, ADDRESS_B);
        rig.connectAll();
        rig.setRepetitions(sender, 1, 2);

        TEST_ASSERT_TRUE(busy._dll.busyMode(true));
        rig.waitFor([&busy]() { return busy._chip->busyMode(); }, kind._name);

        Bytes telegram = standardTelegram(ADDRESS_A, ADDRESS_B, false);
        rig._line.clearRecords();
        rig.sendAndConfirm(sender, telegram, kind._name);
        expectSends(rig, telegram, 3, kind._name);
        expectBytes({BUSY, BUSY, BUSY}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED | TP_FRAME_FLAG_ACK_NACK, sender.lastConfirmation(), kind._name);

        TEST_ASSERT_TRUE(busy._dll.busyMode(false));
        rig.waitFor([&busy]() { return !busy._chip->busyMode(); }, kind._name);
        rig._line.clearRecords();
        rig.sendAndConfirm(sender, telegram, kind._name);
        expectSends(rig, telegram, 1, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, sender.lastConfirmation(), kind._name);

        expectNoErrors(sender);
        expectNoErrors(busy);
        stopRig();
    }
}

// I50: setOwnAddress im Betrieb - die alte Adresse wird nicht mehr quittiert, die neue schon. Jede Chipvariante (L66).
void test_line_driver_address_change()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startRig();
        Node &sender = rig.add(NCN5130_KIND, ADDRESS_A);
        Node &target = rig.add(kind, ADDRESS_B);
        rig.connectAll();
        rig.setRepetitions(sender, 0, 0);

        Bytes toOld = standardTelegram(ADDRESS_A, ADDRESS_B, false);
        Bytes toNew = standardTelegram(ADDRESS_A, ADDRESS_C, false);
        rig._line.clearRecords();
        rig.sendAndConfirm(sender, toOld, kind._name);
        expectBytes({ACK}, rig.acknowledges(), kind._name);

        TEST_ASSERT_TRUE(target._dll.setOwnAddress(ADDRESS_C));
        rig.waitFor([&target]() { return target._chip->ownAddress() == ADDRESS_C; }, kind._name);

        rig._line.clearRecords();
        rig.sendAndConfirm(sender, toOld, kind._name);
        expectBytes({NONE}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED | TP_FRAME_FLAG_ACK_NACK, sender.lastConfirmation(), kind._name);

        rig._line.clearRecords();
        rig.sendAndConfirm(sender, toNew, kind._name);
        expectBytes({ACK}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, sender.lastConfirmation(), kind._name);

        expectNoErrors(sender);
        expectNoErrors(target);
        stopRig();
    }
}

// I51: ein Empfänger antwortet zu spät - sein U_Ackn.req kommt erst nach dem letzten Telegrammbyte, das Fenster ist zu.
// Der Sender sieht FFh und wiederholt. Der Empfänger ist hier ein Chip ohne Treiber, dessen Host erst alles liest und
// dann quittiert: ein echter DataLinkLayer kann am Emulator nicht zu spät kommen, weil er sein U_Ackn.req bei Byte 6
// schreibt und der Emulator ein Byte je Lesezugriff liefert - das Fenster wartet auf ihn, wie langsam er auch liest.
void test_line_late_acknowledge_is_dropped()
{
    LineRig &rig = startRig();
    Node &sender = rig.add(NCN5130_KIND, ADDRESS_A);
    std::unique_ptr<EmulatorChip> late = makeChip(TPUART2_KIND);
    late->hostBegin(19200);
    TEST_ASSERT_TRUE(rig._line.attach(*late));
    rig.connectAll();
    rig.setRepetitions(sender, 1, 0);

    Bytes telegram = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
    Bytes seen;
    rig._line.clearRecords();
    TEST_ASSERT_TRUE(sender.send(telegram));
    bool done = rig.pumpUntil(
        [&]() {
            bool read = false;
            while (late->hostAvailable() > 0)
            {
                seen.push_back((uint8_t)late->hostRead());
                read = true;
            }
            if (read) late->hostWrite(0x11); // zu spät
            return sender.confirmations() == 1;
        },
        200);
    rig._line.detach(*late); // vor jeder Prüfung: die Linie darf nicht auf einen Chip zeigen, der gleich endet
    TEST_ASSERT_TRUE(done);

    expectSends(rig, telegram, 2, "I51");
    expectBytes({NONE, NONE}, rig.acknowledges(), "I51");
    expectBytes(concat({telegram, repeated(telegram)}), seen, "I51");
    TEST_ASSERT_EQUAL_HEX8(CONFIRMED | TP_FRAME_FLAG_ACK_NACK, sender.lastConfirmation());

    expectNoErrors(sender);
    stopRig();
}

// ---------------------------------------------------------------------------------------------------
// L60, L61, L63, L64
// ---------------------------------------------------------------------------------------------------

// L60: ein fremdes Telegramm trifft ein, während der Treiber sein eigenes byteweise in den Chip schreibt. Der Treiber
// empfängt und quittiert es; sein eigenes geht danach auf die Linie (der Chip wartet die Quittung des fremden ab) und
// wird positiv bestätigt.
void test_line_driver_receives_while_writing()
{
    for (const Kind &kind : KINDS)
    {
        LineRig &rig = startRig();
        Node &writer = rig.add(kind, ADDRESS_A);
        Node &receiver = rig.add(NCN5130_KIND, ADDRESS_B);
        writer._group = GROUP_ADDRESS;
        receiver._group = GROUP_ADDRESS;
        rig.connectAll();

        Bytes own = extendedTelegram(ADDRESS_A, 40);
        Bytes foreign = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 2);
        uint32_t before = writer._dll.getStatistics().getTxBytes();
        TEST_ASSERT_TRUE(writer.send(own));
        uint16_t length = 0;
        rig.waitFor([&]() { return writer._dll.getStatistics().getTxBytes() >= before + 10; }, kind._name);
        TEST_ASSERT_NULL_MESSAGE(writer._chip->pendingTelegram(length), kind._name); // noch mitten im Schreiben

        TEST_ASSERT_TRUE_MESSAGE(rig._line.injectTelegram(foreign.data(), (uint16_t)foreign.size()), kind._name);
        rig.waitFor([&]() { return writer.confirmations() == 1 && !rig._line.awaitingAcknowledge(); }, kind._name);
        rig.pump(2);

        expectBytes(concat({foreign, {ACK}, own, {ACK}}), rig.trace(), kind._name);
        std::vector<ReceivedFrame> received = writer.foreign();
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, received.size(), kind._name);
        expectFrame(received[0], foreign, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(received[0]._flags & TP_FRAME_FLAG_ADDRESSED, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, writer.lastConfirmation(), kind._name);
        expectFrame(receiver._frames.back(), own, kind._name);

        expectNoErrors(writer);
        expectNoErrors(receiver);
        stopRig();
    }
}

// L61: Siemens, ungefragtes U_State.ind unmittelbar vor einem Telegramm ohne Pause ("A received L-Data-Frame can follow
// the State indication without any delay", Siemens S. 33). Erzeugt über einen echten Fehlerweg des Emulators: ein
// Telegramm mit falscher Prüfsumme direkt an den Chip (47h, RE), sofort danach ein fremdes Telegramm von der Linie. Der
// Treiber wertet beides aus: den Empfangsfehler und das vollständige Telegramm.
void test_line_driver_state_indication_right_before_a_telegram()
{
    for (const Kind &kind : {TPUART2_KIND, KINDS[4]})
    {
        LineRig &rig = startRig();
        Node &node = rig.add(kind, ADDRESS_A);
        node._group = GROUP_ADDRESS;
        rig.connectAll();

        // Am Treiber vorbei: Start, Ende an Position 7 mit falscher Prüfsumme.
        const uint8_t BAD[] = {0x80, 0xBC, 0x47, 0x00};
        for (uint8_t value : BAD)
            node._chip->hostWrite(value);
        Bytes foreign = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true);
        TEST_ASSERT_TRUE(rig._line.injectTelegram(foreign.data(), (uint16_t)foreign.size()));
        TEST_ASSERT_EQUAL_UINT32(1, node._chip->hostAvailable());

        rig.waitFor([&]() { return !node._frames.empty() && !rig._line.awaitingAcknowledge(); }, kind._name);
        expectFrame(node._frames[0], foreign, kind._name);
        expectBytes({ACK}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, node._dll.getStatistics().getChipReceiveErrors(), kind._name);
        stopRig();
    }
}

// L63: NAK-Sturm mit voller Sendewarteschlange. Die Warteschlange nimmt an, bis sie voll ist, und lehnt dann ab
// (Zähler und Meldung); die Reserve lässt ein System-Telegramm trotzdem herein. Alle laufen mit drei Wiederholungen
// in ein negatives L_Data.con, nichts hängt, und danach kommt ein Telegramm positiv durch.
void test_line_driver_nack_storm_with_full_queue()
{
    LineRig &rig = startRig();
    Node &sender = rig.add(NCN5130_KIND, ADDRESS_A);
    Node &receiver = rig.add(TPUART2_KIND, ADDRESS_B);
    receiver._group = GROUP_ADDRESS;
    receiver._answer = AckType::Nack;
    rig.connectAll();

    Bytes low = extendedTelegram(ADDRESS_A, 200, 0x3C); // 209 Oktette, Low
    size_t accepted = 0;
    while (sender.send(low))
        accepted++;
    TEST_ASSERT_TRUE(accepted >= 5);
    TEST_ASSERT_EQUAL_UINT32(1, sender._dll.getStatistics().getTxQueueOverflows());
    TEST_ASSERT_EQUAL_UINT32(1, sender._errors.size());
    Bytes system = extendedTelegram(ADDRESS_A, 200, 0x30);
    TEST_ASSERT_TRUE(sender.send(system));

    rig.waitFor([&]() { return sender.confirmations() == accepted + 1 && !rig._line.awaitingAcknowledge(); }, "Sturm",
                3000);
    TEST_ASSERT_EQUAL_UINT32(4 * (accepted + 1), rig._line.recordsSeen() / 2);
    TEST_ASSERT_EQUAL_HEX8(CONFIRMED | TP_FRAME_FLAG_ACK_NACK, sender.lastConfirmation());
    TEST_ASSERT_EQUAL_UINT32(0, sender._dll.getStatistics().getTxConfirmTimeouts());

    receiver._answer = AckType::Addressed;
    rig._line.clearRecords();
    rig.sendAndConfirm(sender, standardTelegram(ADDRESS_A, GROUP_ADDRESS, true), "danach");
    TEST_ASSERT_EQUAL_HEX8(CONFIRMED, sender.lastConfirmation());
    expectNoErrors(receiver);
    stopRig();
}

// L64: der Chip verstummt mitten im Senden (Testhaken, während der Treiber die Oktette schreibt). Sein U_L_DataEnd.req
// geht verloren, es kommt weder Echo noch L_Data.con. Nach TPUART_TX_CONFIRM_TIMEOUT_MS (im Test 1 s) schickt der
// Wachhund U_Reset.req, der Chip setzt zurück, der Treiber konfiguriert neu und sendet das Telegramm von vorn - es steht
// genau einmal auf der Linie und wird positiv bestätigt. Einziger Fall mit Echtzeitwartezeit auf der Hardware.
void test_line_driver_chip_mute_while_sending()
{
    LineRig &rig = startRig();
    Node &sender = rig.add(NCN5130_KIND, ADDRESS_A);
    Node &receiver = rig.add(TPUART2_KIND, ADDRESS_B);
    receiver._group = GROUP_ADDRESS;
    rig.connectAll();

    Bytes telegram = extendedTelegram(ADDRESS_A, 30);
    uint32_t before = sender._dll.getStatistics().getTxBytes();
    TEST_ASSERT_TRUE(sender.send(telegram));
    rig.waitFor([&]() { return sender._dll.getStatistics().getTxBytes() >= before + 10; }, "schreibt");
    sender._chip->setMute(true);
    rig.pump(20);
    sender._chip->setMute(false);
    TEST_ASSERT_TRUE(rig.telegrams().empty());

    rig.waitFor([&]() { return sender.confirmations() == 1 && !rig._line.awaitingAcknowledge(); }, "Wachhund", 1500);
    TEST_ASSERT_EQUAL_UINT32(1, sender._dll.getStatistics().getTxConfirmTimeouts());
    expectSends(rig, telegram, 1, "L64");
    TEST_ASSERT_EQUAL_HEX8(CONFIRMED, sender.lastConfirmation());
    expectFrame(receiver._frames.back(), telegram, "L64");
    stopRig();
}

} // namespace

// Für tearDown() in test_main.cpp.
void releaseEmulatorLineRig()
{
    g_rig.reset();
}

void runEmulatorLineTests()
{
    RUN_TEST(test_line_driver_exchange_with_acknowledge);
    RUN_TEST(test_line_driver_repetitions);
    RUN_TEST(test_line_driver_long_telegrams);
    RUN_TEST(test_line_driver_mixed_lengths);
    RUN_TEST(test_line_driver_priorities);
    RUN_TEST(test_line_driver_arbitration);
    RUN_TEST(test_line_driver_repetition_filter_end_to_end);
    RUN_TEST(test_line_driver_busy_participant);
    RUN_TEST(test_line_driver_address_change);
    RUN_TEST(test_line_late_acknowledge_is_dropped);
    RUN_TEST(test_line_driver_receives_while_writing);
    RUN_TEST(test_line_driver_state_indication_right_before_a_telegram);
    RUN_TEST(test_line_driver_nack_storm_with_full_queue);
    RUN_TEST(test_line_driver_chip_mute_while_sending);
}
