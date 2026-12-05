#pragma once

// GEMEINSAME TESTVORRICHTUNG FÜR DIE EMULATORFÄLLE MIT ECHTEN DATALINKLAYERN (Ebene 1) - für die Dateien ab Schritt 5
// (test_emulator_voltage.cpp, test_emulator_scenarios.cpp). Die älteren Dateien tragen ihre eigene Fassung.
//
// DataLinkLayer -> Interface::Emulator -> Emulator -> Bus::Local, mehrere Geräte an einer Linie. Der Timer hat nur
// einen Platz; mit setInterval(0) läuft er nie an, getickt wird allein aus pump(). Nativ ist die Zeit gestellt (50 µs
// je Schritt), auf der Hardware echt - Fälle, die auf eine Frist des Treibers warten (Verbindungsverlust 5 s, Wachhund
// 1 s), pumpen deshalb nur bis zum beobachtbaren Zustand (pumpUntil mit Grenze), und auf der Hardware läuft je Frist nur
// ein Fall.
//
// Alles steht in einem namenlosen Namensraum: jede einbindende Datei hat ihre eigene Vorrichtung und gibt sie in
// tearDown() frei (Unity springt bei einem Fehlschlag per longjmp aus dem Fall und überspringt jeden Destruktor).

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

namespace
{

using namespace TPUart;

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
constexpr uint8_t NEGATIVE = CONFIRMED | TP_FRAME_FLAG_ACK_NACK;
constexpr uint8_t ACK_FLAGS = TP_FRAME_FLAG_TX | TP_FRAME_FLAG_DATA_CON | TP_FRAME_FLAG_ACK | TP_FRAME_FLAG_ACK_NACK |
                              TP_FRAME_FLAG_ACK_BUSY;

// Wartegrenzen für die Fristen des Treibers: Verbindungsverlust nach TPUART_CONNECTION_TIMEOUT_MS ohne Byte, danach
// ein Wiederverbinden mit TPUART_DETECT_RETRY_INTERVAL_MS Pause.
constexpr uint32_t LOSS_LIMIT_MS = TPUART_CONNECTION_TIMEOUT_MS + TPUART_STATE_INTERVAL_MS + 500;
constexpr uint32_t RECONNECT_LIMIT_MS = TPUART_DETECT_RETRY_INTERVAL_MS + 1500;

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
const Kind &NCN5121_KIND = KINDS[1];
const Kind &NCN5130_KIND = KINDS[2];
const Kind &TPUART2_KIND = KINDS[3];
const Kind &TPUART2PLUS_KIND = KINDS[4];

// Varianten für Fälle, die auf eine Frist des Treibers warten: nativ alle (die Zeit ist gestellt), auf der Hardware nur
// der NCN5130 - die Fristen sind die des Treibers und hängen nicht an der Variante, und jeder Fall kostet dort Sekunden
// je Variante.
#ifdef ARDUINO
const Kind *const SLOW_KINDS[] = {&KINDS[2]};
#else
const Kind *const SLOW_KINDS[] = {&KINDS[0], &KINDS[1], &KINDS[2], &KINDS[3], &KINDS[4]};
#endif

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

// Standardtelegramm, Steuerbyte control (Priorität in Bit 3-2, R in Bit 5), lg Nutzoktette; tag unterscheidet
// sonst gleiche Telegramme (zweites Nutzoktett).
Bytes standardTelegram(uint16_t source, uint16_t destination, bool group, uint8_t lg = 1, uint8_t control = 0xBC,
                       uint8_t tag = 0)
{
    Bytes data = {control,
                  (uint8_t)(source >> 8),
                  (uint8_t)source,
                  (uint8_t)(destination >> 8),
                  (uint8_t)destination,
                  (uint8_t)((group ? 0x80 : 0x00) | 0x60 | (lg & 0x0F)),
                  0x00};
    for (uint8_t i = 0; i < lg; i++)
        data.push_back((uint8_t)(i == 0 ? 0x80 : (i == 1 ? tag : i + source)));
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

// Wiederholungsbit gelöscht, Prüfsumme neu - so geht jede Wiederholung hinaus.
Bytes repeated(const Bytes &telegram)
{
    Bytes data = telegram;
    data[0] = (uint8_t)(data[0] & ~0x20);
    data.back() = checksumOf(data, data.size() - 1);
    return data;
}

// Gleich bis auf das Wiederholungsbit und die davon abhängige Prüfsumme.
bool sameTelegram(const Bytes &a, const Bytes &b)
{
    if (a.size() != b.size() || a.size() < 2) return false;
    if ((a[0] | 0x20) != (b[0] | 0x20)) return false;
    for (size_t i = 1; i + 1 < a.size(); i++)
        if (a[i] != b[i]) return false;
    return true;
}

bool isRepeated(const Bytes &telegram)
{
    return !telegram.empty() && (telegram[0] & 0x20) == 0;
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
    std::vector<BcuState> _states; // jeder beobachtete Wechsel von bcuState(), ab dem Anlegen
    uint16_t _group = 0;
    AckType _answer = AckType::Addressed;
    std::vector<AckType> _answers; // vor _answer der Reihe nach verbraucht
    bool _held = false;            // die Hauptschleife steht: weder tick() noch loop()

    explicit Node(const Kind &kind)
        : _kind(kind), _chip(makeChip(kind)), _interface(*_chip), _dll(_interface)
    {
        _frames.reserve(64);
        _errors.reserve(16);
        _states.push_back(_dll.bcuState());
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

    uint8_t lastConfirmation() const
    {
        for (size_t i = _frames.size(); i > 0; i--)
            if (_frames[i - 1]._flags & TP_FRAME_FLAG_DATA_CON) return (uint8_t)(_frames[i - 1]._flags & ACK_FLAGS);
        return 0;
    }

    bool hasError(const char *prefix) const
    {
        for (const std::string &error : _errors)
            if (error.compare(0, strlen(prefix), prefix) == 0) return true;
        return false;
    }
};

// Ein Eintrag des Mithörers: Telegramm oder Quittung, wie die Linie sie in ihren Mitschnitt schrieb.
struct Heard
{
    bool _telegram;
    uint8_t _origin;
    Bytes _data;
};

struct LineRig
{
    std::vector<std::unique_ptr<Node>> _nodes;
    Line _line;

    // Mithören ohne Grenze: nach jedem Schritt wandert der Mitschnitt der Linie hierher und wird geleert. Läuft er
    // innerhalb eines Schritts über, schlägt der Fall fehl, statt still Einträge zu verlieren.
    bool _listen = false;
    std::vector<Heard> _heard;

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
            if (node->_dll.bcuState() != node->_states.back()) node->_states.push_back(node->_dll.bcuState());
        }
        if (_listen) listen();
    }

    void listen()
    {
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(_line.records(), _line.recordsSeen(), "Mitschnitt in einem Schritt übergelaufen");
        for (size_t i = 0; i < _line.records(); i++)
        {
            const Line::Record *record = _line.record(i);
            Heard heard;
            heard._telegram = record->_kind == Line::RecordKind::Telegram;
            heard._origin = record->_origin;
            heard._data = Bytes(record->_data, record->_data + record->_length);
            _heard.push_back(heard);
        }
        _line.clearRecords();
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
        _heard.clear();
    }

    void setRepetitions(Node &node, uint8_t nack, uint8_t busy)
    {
        TEST_ASSERT_TRUE(node._dll.setRepetitions(nack, busy));
        waitFor([&node, nack, busy]() { return node._chip->nackRepetitions() == nack && node._chip->busyRepetitions() == busy; },
                "repetitions");
    }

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

    // Alle verbunden (nicht im Suchen), mit der Adresse des Treibers im Chip.
    bool allConnected() const
    {
        for (const auto &node : _nodes)
        {
            if (node->_dll.bcuState() != BcuState::Connected) return false;
            if (node->_dll.ownAddress() != 0 && node->_chip->ownAddress() != node->_dll.ownAddress()) return false;
        }
        return true;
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

void expectSends(const LineRig &rig, const Bytes &telegram, size_t count, const char *message)
{
    std::vector<Bytes> sends = rig.telegrams();
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(count, sends.size(), message);
    for (size_t i = 0; i < sends.size(); i++)
        expectBytes(i == 0 ? telegram : repeated(telegram), sends[i], message);
}

} // namespace
