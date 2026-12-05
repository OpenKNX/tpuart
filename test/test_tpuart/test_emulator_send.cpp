// TESTS DES SENDEWEGS DER CHIP-EMULATOREN, EBENE 0 (Schritt 4).
//
// Der Emulator allein, Byte für Byte: an einer aufzeichnenden Busattrappe (der Test spielt die Linie und gibt die
// Quittung selbst) und an Bus::Local mit mehreren Emulatoren ohne DataLinkLayer. Geprüft werden Echo und L_Data.con
// (C15), Wiederholungen mit eigenem NACK- und BUSY-Zähler (H43, C16-C20), das Warten auf die freie Linie (L60 auf
// Ebene 0), die verlorene Arbitrierung in der Reihenfolge laut Entscheid (D23), zwei gleichzeitige Sender (D24) und
// die Zustellregeln der Linie (Quittung vor dem nächsten Telegramm, erst nach dem Verteilen abschließen, übrige vor dem
// Sender).
//
// Maßstab ist das Datenblatt (docs/agents/Emulator.md, "Senden"), nicht der Treiber.
//
// Vorrichtungen leben auf dem Heap und werden in tearDown() freigegeben (releaseEmulatorSendRig()): schlägt eine
// Prüfung fehl, springt Unity per longjmp aus dem Fall und überspringt jeden Destruktor.

#include <Arduino.h>
#include <unity.h>

#include <initializer_list>
#include <memory>
#include <stdio.h>
#include <vector>

#include "TPUart/Emulator/Bus/Local.h"
#include "TPUart/Emulator/Ncn5120.h"
#include "TPUart/Emulator/Tpuart2.h"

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

constexpr uint8_t CON_POSITIVE = 0x8B;
constexpr uint8_t CON_NEGATIVE = 0x0B;

constexpr uint16_t SOURCE_A = 0x1101;    // 1.1.1
constexpr uint16_t SOURCE_C = 0x1103;    // 1.1.3
constexpr uint16_t SOURCE_TEST = 0x1109; // 1.1.9
constexpr uint16_t GROUP_ADDRESS = 0x0901;

// ---------------------------------------------------------------------------------------------------
// Chipvarianten
// ---------------------------------------------------------------------------------------------------

struct Kind
{
    const char *_name;
    bool _siemens;
    Ncn::Variant _ncn;
    Siemens::Variant _siemensVariant;
};

const Kind KINDS[] = {
    {"NCN5120", false, Ncn::Variant::Ncn5120, Siemens::Variant::Tpuart2},
    {"NCN5121", false, Ncn::Variant::Ncn5121, Siemens::Variant::Tpuart2},
    {"NCN5130", false, Ncn::Variant::Ncn5130, Siemens::Variant::Tpuart2},
    {"TPUART2", true, Ncn::Variant::Ncn5120, Siemens::Variant::Tpuart2},
    {"TPUART2Plus", true, Ncn::Variant::Ncn5120, Siemens::Variant::Tpuart2Plus},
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

uint8_t checksumOf(const Bytes &data, size_t length)
{
    uint8_t value = 0;
    for (size_t i = 0; i < length; i++)
        value ^= data[i];
    return (uint8_t)~value;
}

// Standard-Gruppentelegramm von source an GROUP_ADDRESS mit lg Nutzoktetten, Steuerbyte control (R in Bit 5).
Bytes groupTelegram(uint16_t source, uint8_t lg = 1, uint8_t control = 0xBC)
{
    Bytes data = {control,
                  (uint8_t)(source >> 8),
                  (uint8_t)source,
                  (uint8_t)(GROUP_ADDRESS >> 8),
                  (uint8_t)GROUP_ADDRESS,
                  (uint8_t)(0xE0 | (lg & 0x0F)),
                  0x00};
    for (uint8_t i = 0; i < lg; i++)
        data.push_back((uint8_t)(i == 0 ? 0x80 : i));
    data.push_back(checksumOf(data, data.size()));
    return data;
}

// Dasselbe Telegramm mit gelöschtem Wiederholungsbit und neu gerechneter Prüfsumme - so geht jede Wiederholung hinaus.
Bytes repeated(const Bytes &telegram)
{
    Bytes data = telegram;
    data[0] = (uint8_t)(data[0] & ~0x20);
    data.back() = checksumOf(data, data.size() - 1);
    return data;
}

Bytes notRepeated(const Bytes &telegram)
{
    Bytes data = telegram;
    data[0] = (uint8_t)(data[0] | 0x20);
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

// ---------------------------------------------------------------------------------------------------
// Host-Seite
// ---------------------------------------------------------------------------------------------------

void hostSend(EmulatorChip &chip, std::initializer_list<uint8_t> bytes)
{
    for (uint8_t value : bytes)
        chip.hostWrite(value);
}

// Schreibt das Telegramm so, wie der Treiber es tut: jedes Oktett mit seinem Positionsbyte, die Prüfsumme mit
// U_L_DataEnd.req; beim NCN vor jedem neuen 64er-Block U_L_DataOffset.req.
void hostWriteTelegram(EmulatorChip &chip, const Kind &kind, const Bytes &telegram)
{
    uint8_t offset = 0;
    for (size_t position = 0; position < telegram.size(); position++)
    {
        bool last = position + 1 == telegram.size();
        if (!kind._siemens && (position >> 6) != offset)
        {
            offset = (uint8_t)(position >> 6);
            chip.hostWrite((uint8_t)(0x08 | offset));
        }
        chip.hostWrite((uint8_t)((last ? 0x40 : 0x80) | (position & 0x3F)));
        chip.hostWrite(telegram[position]);
    }
}

// Liest alles, je Zugriff genau ein Byte (H38).
Bytes hostRead(EmulatorChip &chip, size_t count = (size_t)-1)
{
    Bytes bytes;
    while (bytes.size() < count && chip.hostAvailable() > 0)
    {
        TEST_ASSERT_EQUAL_UINT32(1, chip.hostAvailable());
        bytes.push_back((uint8_t)chip.hostRead());
    }
    return bytes;
}

// Wiederholungszähler setzen: NCN F2h + 0bbb0nnn + 2 Dummy, Siemens 24h + bbb00nnn.
void setRepetitions(EmulatorChip &chip, const Kind &kind, uint8_t nack, uint8_t busy)
{
    if (kind._siemens) hostSend(chip, {0x24, (uint8_t)((busy << 5) | nack)});
    else hostSend(chip, {0xF2, (uint8_t)((busy << 4) | nack), 0x00, 0x00});
    TEST_ASSERT_EQUAL_UINT8(nack, chip.nackRepetitions());
    TEST_ASSERT_EQUAL_UINT8(busy, chip.busyRepetitions());
}

void expectBytes(const Bytes &expected, const Bytes &actual, const char *message)
{
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected.size(), actual.size(), message);
    if (!expected.empty()) TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expected.data(), actual.data(), expected.size(), message);
}

// ---------------------------------------------------------------------------------------------------
// Ebene 0: Emulator an einer Busattrappe
// ---------------------------------------------------------------------------------------------------

// Zeichnet auf, was der Chip auf die Linie legt. Mit _acknowledgeInside quittiert sie noch im Aufruf von telegram()
// - so wie Bus::Tcp (Entscheid zu Task 7) und eine Local ohne weitere Teilnehmer.
struct RecordingBus : BusBase
{
    std::vector<Bytes> _telegrams;
    Bytes _acknowledges;
    Bytes _acknowledgeInside; // je Telegramm der Reihe nach; leer = der Test quittiert selbst

    void telegram(EmulatorChip &from, const uint8_t *data, uint16_t length) override
    {
        _telegrams.push_back(Bytes(data, data + length));
        if (_telegrams.size() <= _acknowledgeInside.size()) from.busAcknowledge(_acknowledgeInside[_telegrams.size() - 1]);
    }

    void acknowledge(EmulatorChip &, uint8_t value) override { _acknowledges.push_back(value); }
};

struct Bench
{
    const Kind &_kind;
    std::unique_ptr<EmulatorChip> _chip;
    RecordingBus _bus;

    explicit Bench(const Kind &kind, bool attach = true)
        : _kind(kind), _chip(makeChip(kind))
    {
        if (attach) _chip->attach(&_bus);
        _chip->hostBegin(19200);
    }

    ~Bench() { _chip->attach(nullptr); }

    void write(const Bytes &telegram) { hostWriteTelegram(*_chip, _kind, telegram); }
    Bytes read(size_t count = (size_t)-1) { return hostRead(*_chip, count); }
    void acknowledge(uint8_t value) { _chip->busAcknowledge(value); }
    void receive(const Bytes &telegram) { _chip->busTelegram(telegram.data(), (uint16_t)telegram.size()); }
};

std::unique_ptr<Bench> g_bench;

Bench &startBench(const Kind &kind, bool attach = true)
{
    g_bench.reset();
    g_bench.reset(new Bench(kind, attach));
    return *g_bench;
}

// C15 Ebene 0: das Telegramm geht mit U_L_DataEnd.req auf die Linie, das Echo kommt byteweise zum Host, und erst nach
// der Quittung der Linie folgt L_Data.con - im 9-Bit-Modus nichts dazwischen (Bild 45, S. 44).
void test_send_echo_then_confirm_after_line_acknowledge()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        Bytes telegram = groupTelegram(SOURCE_A);

        bench.write(telegram);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._telegrams.size(), kind._name);
        expectBytes(telegram, bench._bus._telegrams[0], kind._name);
        expectBytes(telegram, bench.read(), kind._name); // Echo, und noch kein L_Data.con

        uint16_t length = 0;
        TEST_ASSERT_NOT_NULL_MESSAGE(bench._chip->pendingTelegram(length), kind._name);

        bench.acknowledge(ACK);
        expectBytes({CON_POSITIVE}, bench.read(), kind._name);
        TEST_ASSERT_NULL_MESSAGE(bench._chip->pendingTelegram(length), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._telegrams.size(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(bench._bus._acknowledges.empty(), kind._name); // den eigenen Versand quittiert er nie

        // Eine weitere Quittung der Linie gehört zu keinem eigenen Telegramm mehr: kein zweites L_Data.con.
        bench.acknowledge(ACK);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._chip->hostAvailable(), kind._name);
    }
}

// Die Linie quittiert noch im Aufruf von telegram() (Bus::Tcp antwortet sofort lokal mit CCh; eine Local ohne weitere
// Teilnehmer ebenso). Die Quittung darf nicht verloren gehen und das L_Data.con nicht vor das Echo rutschen: der Host
// liest das vollständige Echo, dann L_Data.con. Auch Wiederholungen, die so im Aufruf entstehen, kommen in Reihenfolge.
void test_send_acknowledge_inside_the_telegram_call()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        Bytes telegram = groupTelegram(SOURCE_A);

        bench._bus._acknowledgeInside = {ACK};
        bench.write(telegram);
        expectBytes(concat({telegram, {CON_POSITIVE}}), bench.read(), kind._name);

        // NAK, BUSY, dann ACK - alles im Aufruf: drei Echos, dann positiv.
        bench._bus._telegrams.clear();
        bench._bus._acknowledgeInside = {NACK, BUSY, ACK};
        bench.write(telegram);
        expectBytes(concat({telegram, repeated(telegram), repeated(telegram), {CON_POSITIVE}}), bench.read(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(3, bench._bus._telegrams.size(), kind._name);

        uint16_t length = 0;
        TEST_ASSERT_NULL_MESSAGE(bench._chip->pendingTelegram(length), kind._name);
    }
}

// H43, C16, C18: NAK, FFh, 00h (NAK und BUSY zugleich) und jede andere verstümmelte Quittung verbrauchen den
// NACK-Zähler. n Wiederholungen ergeben n + 1 Sendungen; die erste mit R = 1, jede weitere mit R = 0 und neuer
// Prüfsumme; dann negatives L_Data.con. Der BUSY-Zähler bleibt dabei unberührt (er steht auf 0).
void test_send_nack_and_no_acknowledge_use_the_nack_counter()
{
    const uint8_t ANSWERS[] = {NACK, NONE, 0x00, 0x55};

    for (const Kind &kind : KINDS)
    {
        for (uint8_t answer : ANSWERS)
        {
            char message[64];
            snprintf(message, sizeof(message), "%s, Quittung %02X", kind._name, answer);

            Bench &bench = startBench(kind);
            setRepetitions(*bench._chip, kind, 2, 0);
            Bytes telegram = groupTelegram(SOURCE_A);
            bench.write(telegram);

            for (int attempt = 0; attempt < 3; attempt++)
            {
                expectBytes(attempt == 0 ? telegram : repeated(telegram), bench.read(), message);
                bench.acknowledge(answer);
            }
            expectBytes({CON_NEGATIVE}, bench.read(), message);
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(3, bench._bus._telegrams.size(), message);
            expectBytes(telegram, bench._bus._telegrams[0], message);
            expectBytes(repeated(telegram), bench._bus._telegrams[2], message);
        }
    }
}

// C17, H43: BUSY läuft auf dem eigenen Zähler. Schlimmster Fall laut NCN5130 S. 38: NACK + BUSY + 1 Sendungen, die
// beiden Zähler laufen nacheinander ab, nicht gegeneinander.
void test_send_busy_uses_its_own_counter()
{
    for (const Kind &kind : KINDS)
    {
        // Nur BUSY: NACK-Zähler 1 bleibt ungenutzt, nach 2 BUSY-Wiederholungen ist Schluss.
        Bench &bench = startBench(kind);
        setRepetitions(*bench._chip, kind, 1, 2);
        Bytes telegram = groupTelegram(SOURCE_A);
        bench.write(telegram);
        for (int attempt = 0; attempt < 3; attempt++)
        {
            bench.read();
            bench.acknowledge(BUSY);
        }
        expectBytes({CON_NEGATIVE}, bench.read(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(3, bench._bus._telegrams.size(), kind._name);

        // Gemischt, NACK 2 und BUSY 2: N B N B, dann das fünfte - ein NAK findet den NACK-Zähler leer.
        Bench &mixed = startBench(kind);
        setRepetitions(*mixed._chip, kind, 2, 2);
        mixed.write(telegram);
        const uint8_t SEQUENCE[] = {NACK, BUSY, NACK, BUSY, NACK};
        for (uint8_t answer : SEQUENCE)
        {
            TEST_ASSERT_FALSE_MESSAGE(mixed.read().empty(), kind._name);
            mixed.acknowledge(answer);
        }
        expectBytes({CON_NEGATIVE}, mixed.read(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(5, mixed._bus._telegrams.size(), kind._name);
    }
}

// C19: erst NAK, dann ACK - eine Wiederholung, dann positiv.
void test_send_nack_then_ack()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        Bytes telegram = groupTelegram(SOURCE_A);
        bench.write(telegram);
        expectBytes(telegram, bench.read(), kind._name);
        bench.acknowledge(NACK);
        expectBytes(repeated(telegram), bench.read(), kind._name);
        bench.acknowledge(ACK);
        expectBytes({CON_POSITIVE}, bench.read(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, bench._bus._telegrams.size(), kind._name);
    }
}

// C20: Wiederholungszähler 0 -> genau eine Sendung. Steuerbyte mit R = 0 vom Host -> genau eine Sendung, auch bei
// Zählern 3/3, und zwar mit R = 1 auf der Linie (Siemens S. 27: "send only one time with repeatflag = 1").
void test_send_single_attempt()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        setRepetitions(*bench._chip, kind, 0, 0);
        Bytes telegram = groupTelegram(SOURCE_A);
        bench.write(telegram);
        bench.read();
        bench.acknowledge(NACK);
        expectBytes({CON_NEGATIVE}, bench.read(), kind._name);

        bench.write(telegram);
        bench.read();
        bench.acknowledge(BUSY);
        expectBytes({CON_NEGATIVE}, bench.read(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, bench._bus._telegrams.size(), kind._name);

        const uint8_t ANSWERS[] = {NACK, BUSY, NONE};
        for (uint8_t answer : ANSWERS)
        {
            Bench &single = startBench(kind);
            Bytes host = groupTelegram(SOURCE_A, 1, 0x9C); // R = 0 vom Host
            single.write(host);
            expectBytes(notRepeated(host), single.read(), kind._name);
            single.acknowledge(answer);
            expectBytes({CON_NEGATIVE}, single.read(), kind._name);
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, single._bus._telegrams.size(), kind._name);
            expectBytes(notRepeated(host), single._bus._telegrams[0], kind._name);
        }
    }
}

// Ohne Linie bleibt das Telegramm stehen: kein Echo, kein L_Data.con. Kommt eine Linie dazu, geht es hinaus. Wechselt
// die Linie, während es auf seine Quittung wartet, gilt es als nicht gesendet: es geht auf der neuen Linie gleich
// wieder hinaus, ohne einen Zähler zu verbrauchen; die alte Linie und ihre Quittung sind vergessen.
void test_send_without_line_and_on_line_change()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind, false);
        Bytes telegram = groupTelegram(SOURCE_A);
        bench.write(telegram);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._chip->hostAvailable(), kind._name);
        uint16_t length = 0;
        TEST_ASSERT_NOT_NULL_MESSAGE(bench._chip->pendingTelegram(length), kind._name);
        bench.acknowledge(ACK); // eine Quittung ohne Senden zählt nicht
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._chip->hostAvailable(), kind._name);

        bench._chip->attach(&bench._bus);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._telegrams.size(), kind._name);
        expectBytes(telegram, bench.read(), kind._name);

        // Umhängen mitten im Warten auf die Quittung, NACK-Zähler 0: auf der neuen Linie zählt ein NAK dann sofort.
        setRepetitions(*bench._chip, kind, 0, 0); // gilt erst fürs nächste Telegramm
        RecordingBus other;
        bench._chip->attach(&other);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, other._telegrams.size(), kind._name);
        expectBytes(telegram, other._telegrams[0], kind._name); // erster Versuch, R = 1
        expectBytes(telegram, bench.read(), kind._name);
        bench.acknowledge(NACK); // Zähler vom Abschluss (3) gelten: eine Wiederholung
        expectBytes(repeated(telegram), bench.read(), kind._name);
        bench.acknowledge(ACK);
        expectBytes({CON_POSITIVE}, bench.read(), kind._name);

        // Abhängen, während es wartet: es bleibt stehen.
        bench.write(telegram);
        bench.read();
        bench._chip->attach(nullptr);
        bench.acknowledge(ACK);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._chip->hostAvailable(), kind._name);
        TEST_ASSERT_NOT_NULL_MESSAGE(bench._chip->pendingTelegram(length), kind._name);
    }
}

// L60 Ebene 0: ein Telegramm, das fertig wird, während ein fremdes auf der Linie ist (Quittungsfenster offen oder die
// Quittung der Linie noch nicht da), wartet auf die freie Linie - der echte Chip wartet auf Busruhe. Mit der Quittung
// der Linie auf das fremde geht es hinaus.
void test_send_waits_for_the_free_line()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        Bytes foreign = groupTelegram(SOURCE_TEST);
        Bytes telegram = groupTelegram(SOURCE_A);

        bench.receive(foreign);
        Bytes head = bench.read(3);
        bench.write(telegram); // mitten im Empfang
        TEST_ASSERT_TRUE_MESSAGE(bench._bus._telegrams.empty(), kind._name);

        Bytes tail = bench.read();
        expectBytes(foreign, concat({head, tail}), kind._name); // kein Echo dazwischen
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._acknowledges.size(), kind._name); // eigene Antwort ist raus
        TEST_ASSERT_TRUE_MESSAGE(bench._bus._telegrams.empty(), kind._name); // die Linie hat noch nicht quittiert

        bench.acknowledge(NONE); // die Quittung der Linie auf das fremde: frei
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._telegrams.size(), kind._name);
        expectBytes(telegram, bench.read(), kind._name);
        bench.acknowledge(ACK);
        expectBytes({CON_POSITIVE}, bench.read(), kind._name);
    }
}

// D23 Ebene 0, Entscheid des Anwenders: kommt vor der eigenen Quittung ein fremdes Telegramm, sieht der Host das volle
// Echo, dann das fremde Telegramm (mit eigenem Quittungsfenster, ein U_Ackn.req darin zählt), dann das zweite Echo mit
// R = 0, dann L_Data.con. Die Neusendung kommt, sobald die Linie das fremde quittiert hat, und zählt nicht als
// Wiederholung: mit NACK-Zähler 0 gibt es nach der Neusendung trotzdem genau einen gezählten Versuch.
void test_send_lost_arbitration_order()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        setRepetitions(*bench._chip, kind, 0, 0);
        Bytes telegram = groupTelegram(SOURCE_A);
        Bytes foreign = groupTelegram(SOURCE_TEST, 2);

        bench.write(telegram);
        bench.receive(foreign); // vor der eigenen Quittung: verloren
        Bytes stream = bench.read(telegram.size() + foreign.size() - 1);
        hostSend(*bench._chip, {0x11}); // U_Ackn.req im Fenster des fremden
        Bytes rest = bench.read();
        stream.insert(stream.end(), rest.begin(), rest.end());
        expectBytes(concat({telegram, foreign}), stream, kind._name);
        expectBytes({ACK}, bench._bus._acknowledges, kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._telegrams.size(), kind._name); // noch keine Neusendung

        bench.acknowledge(ACK); // Quittung der Linie auf das fremde -> Neusendung
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, bench._bus._telegrams.size(), kind._name);
        expectBytes(repeated(telegram), bench._bus._telegrams[1], kind._name);
        expectBytes(repeated(telegram), bench.read(), kind._name);

        bench.acknowledge(ACK);
        expectBytes({CON_POSITIVE}, bench.read(), kind._name);

        // Mit NACK-Zähler 0: nach der Neusendung bringt ein NAK sofort negativ, keine weitere Sendung.
        bench.write(telegram);
        bench.read();
        bench.receive(foreign);
        bench.read();
        bench.acknowledge(NONE);
        expectBytes(repeated(telegram), bench.read(), kind._name);
        bench.acknowledge(NACK);
        expectBytes({CON_NEGATIVE}, bench.read(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(4, bench._bus._telegrams.size(), kind._name);

        // Mit NACK-Zähler 1: die Neusendung lässt die eine Wiederholung übrig - zwei NAK danach, dann negativ.
        setRepetitions(*bench._chip, kind, 1, 0);
        bench.write(telegram);
        bench.read();
        bench.receive(foreign);
        bench.read();
        bench.acknowledge(NONE);
        expectBytes(repeated(telegram), bench.read(), kind._name); // Neusendung
        bench.acknowledge(NACK);
        expectBytes(repeated(telegram), bench.read(), kind._name); // die eine Wiederholung
        bench.acknowledge(NACK);
        expectBytes({CON_NEGATIVE}, bench.read(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(7, bench._bus._telegrams.size(), kind._name);
    }
}

// Entscheid (docs/agents/Emulator.md, offene Punkte, 5): ein U_Ackn.req während des eigenen Sendens wird verworfen - es
// zählt weder für das eigene Telegramm noch für das nächste fremde. Ein zweites U_L_DataStart.req, solange das eigene
// auf seine Quittung wartet, ist PE und lässt das laufende unberührt.
void test_send_acknowledge_request_and_second_start_during_own_send()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        Bytes telegram = groupTelegram(SOURCE_A);
        bench.write(telegram);
        bench.read(6);
        hostSend(*bench._chip, {0x11});
        bench.read();
        bench.acknowledge(ACK);
        expectBytes({CON_POSITIVE}, bench.read(), kind._name);

        Bytes foreign = groupTelegram(SOURCE_TEST);
        bench.receive(foreign);
        bench.read();
        expectBytes({NONE}, bench._bus._acknowledges, kind._name);
        bench.acknowledge(NONE);

        bench.write(telegram);
        bench.read();
        hostSend(*bench._chip, {0x80, 0xBC});
        expectBytes({0x17}, bench.read(), kind._name);
        uint16_t length = 0;
        const uint8_t *pending = bench._chip->pendingTelegram(length);
        TEST_ASSERT_NOT_NULL_MESSAGE(pending, kind._name);
        expectBytes(telegram, Bytes(pending, pending + length), kind._name);
        bench.acknowledge(ACK);
        expectBytes({CON_POSITIVE}, bench.read(), kind._name);
    }
}

// Ein Reset während des Sendens (U_Reset.req, restart()) verwirft das Telegramm: kein L_Data.con, auch nicht, wenn die
// Quittung der Linie danach noch kommt - weder ein ACK (es bestätigte ein Telegramm, das es nicht mehr gibt) noch ein
// NAK (es löste eine Wiederholung aus). Das ACK kommt zuerst: so wird ein Chip, der nach dem Reset noch auf die
// Quittung wartet, an einem L_Data.con sichtbar und nicht erst an einer Wiederholung ohne Telegramm.
void test_send_reset_drops_the_telegram()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        Bytes telegram = groupTelegram(SOURCE_A);
        bench.write(telegram);
        bench.read();
        bench._chip->restart();
        expectBytes({0x03}, bench.read(), kind._name);
        bench.acknowledge(ACK);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._chip->hostAvailable(), kind._name);
        bench.acknowledge(NACK);
        bench.acknowledge(ACK);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._chip->hostAvailable(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._telegrams.size(), kind._name);
        uint16_t length = 0;
        TEST_ASSERT_NULL_MESSAGE(bench._chip->pendingTelegram(length), kind._name);
    }
}

// C21 und H40 Ebene 0: NCN sendet 263 Oktette (über U_L_DataOffset.req und die abgeleitete 80h-Regel bei Offset != 0,
// NICHT an der Hardware bestätigt), Siemens 64. Beide kommen vollständig auf die Linie und als Echo zurück.
void test_send_longest_telegram()
{
    for (const Kind &kind : KINDS)
    {
        uint16_t lg = kind._siemens ? 55 : 254; // 9 + lg = 64 bzw. 263
        Bytes telegram = {0x3C, 0xE0, 0x11, 0x01, 0x09, 0x01, (uint8_t)lg, 0x00};
        for (uint16_t i = 0; i < lg; i++)
            telegram.push_back((uint8_t)(i * 3 + 1));
        telegram.push_back(checksumOf(telegram, telegram.size()));

        Bench &bench = startBench(kind);
        bench.write(telegram);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._telegrams.size(), kind._name);
        expectBytes(telegram, bench._bus._telegrams[0], kind._name);
        expectBytes(telegram, bench.read(), kind._name);
        bench.acknowledge(ACK);
        expectBytes({CON_POSITIVE}, bench.read(), kind._name);
    }
}

// ---------------------------------------------------------------------------------------------------
// Ebene 0: mehrere Emulatoren an Bus::Local
// ---------------------------------------------------------------------------------------------------

// Die Linie ist zuletzt deklariert und endet damit zuerst - ihr Destruktor hängt die Chips ab.
struct LineBench
{
    std::vector<std::unique_ptr<EmulatorChip>> _chips;
    std::vector<const Kind *> _kinds;
    std::vector<Bytes> _streams; // was jeder Host bisher gelesen hat
    Line _line;

    EmulatorChip &add(const Kind &kind)
    {
        _chips.push_back(makeChip(kind));
        _kinds.push_back(&kind);
        _streams.push_back(Bytes());
        EmulatorChip &chip = *_chips.back();
        chip.hostBegin(19200);
        TEST_ASSERT_TRUE(_line.attach(chip));
        return chip;
    }

    // Liest bei allen Hosts, bis nichts mehr kommt - jedes gelesene letzte Telegrammbyte kann die Linie weitertreiben.
    void drain()
    {
        bool any = true;
        while (any)
        {
            any = false;
            for (size_t i = 0; i < _chips.size(); i++)
            {
                if (_chips[i]->hostAvailable() == 0) continue;
                _streams[i].push_back((uint8_t)_chips[i]->hostRead());
                any = true;
            }
        }
    }

    // Die Telegramme im Mitschnitt, ohne die Quittungen; je Eintrag Herkunft und Bytes.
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

    // Der ganze Mitschnitt als Folge: Telegramme ausgeschrieben, Quittungen als ein Byte.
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

std::unique_ptr<LineBench> g_lineBench;

LineBench &startLineBench()
{
    g_lineBench.reset();
    g_lineBench.reset(new LineBench());
    return *g_lineBench;
}

// D24 und D23 an der Linie, dazu die Zustellregel (Übergabe aus Task 4, a): zwei Chips werden fertig, während ein
// fremdes Telegramm auf der Linie ist, und senden beide, sobald dessen Quittung kommt. Der erste (Platz 0) gewinnt,
// sein Telegramm wird erst verteilt, wenn alle die Quittung haben; der zweite wird verworfen, bekommt das Telegramm des
// ersten vor seiner Quittung, hat damit verloren und sendet danach neu. Jedes Telegramm steht genau einmal auf der
// Linie, ein Busmonitor sieht nie eine Quittung mitten im nächsten Telegramm, und kein Sender bekommt das nächste
// Telegramm vor seiner eigenen Quittung.
//
// Der Busmonitor hängt hinter beiden Sendern (Plätze A, C, Monitor), bekommt die Quittung des fremden Telegramms also
// als Letzter der übrigen - erst nachdem A gesendet hat. Und die Quittung ist CCh (A quittiert per U_Ackn.req), nicht
// FFh, damit sie in seinem Strom überhaupt steht: ohne Vormerken stünde das Telegramm von A vor ihr.
void test_line_two_chips_send_at_once()
{
    LineBench &bench = startLineBench();
    EmulatorChip &a = bench.add(NCN5130_KIND);
    EmulatorChip &c = bench.add(TPUART2_KIND);
    EmulatorChip &monitor = bench.add(NCN5130_KIND);
    hostSend(monitor, {0x05});
    bench._line.setTestAcknowledge(ACK); // der Testteilnehmer quittiert die Telegramme der Emulatoren

    Bytes first = groupTelegram(SOURCE_TEST);
    Bytes fromA = groupTelegram(SOURCE_A);
    Bytes fromC = groupTelegram(SOURCE_C, 2);

    TEST_ASSERT_TRUE(bench._line.injectTelegram(first.data(), (uint16_t)first.size()));
    hostSend(a, {0x11}); // U_Ackn.req: A quittiert das fremde Telegramm mit CCh
    hostWriteTelegram(a, NCN5130_KIND, fromA);
    hostWriteTelegram(c, TPUART2_KIND, fromC);
    TEST_ASSERT_EQUAL_UINT32(1, bench.telegrams().size()); // beide warten auf die freie Linie

    bench.drain();

    // Busmonitor (zuerst geprüft, er ist der Zweck der Anordnung): jedes Telegramm gefolgt von seiner Quittung - die
    // des fremden vor dem Telegramm von A, nicht mitten darin oder danach.
    expectBytes(concat({first, {ACK}, fromA, {ACK}, repeated(fromC), {ACK}}), bench._streams[2], "Monitor");

    // Die Linie: das fremde, das von A, die Neusendung von C - je mit seiner Quittung, das verworfene steht nicht darin.
    // Das eingespeiste quittiert A (die Testquittung zählt nicht, wenn der Test selbst sendet).
    Bytes trace = concat({first, {ACK}, fromA, {ACK}, repeated(fromC), {ACK}});
    expectBytes(trace, bench.trace(), "Linie");

    // A: das fremde, sein Echo, sein L_Data.con, dann erst das Telegramm von C.
    expectBytes(concat({first, fromA, {CON_POSITIVE}, repeated(fromC)}), bench._streams[0], "A");

    // C: volles Echo, das Telegramm von A, das zweite Echo mit R = 0, dann L_Data.con.
    expectBytes(concat({first, fromC, fromA, repeated(fromC), {CON_POSITIVE}}), bench._streams[1], "C");

    TEST_ASSERT_FALSE(bench._line.awaitingAcknowledge());
    uint16_t length = 0;
    TEST_ASSERT_NULL(a.pendingTelegram(length));
    TEST_ASSERT_NULL(c.pendingTelegram(length));
}

// Übergabe aus Task 4, b und c. Die Linie schließt erst nach dem Verteilen ab, auch wenn der letzte Empfänger sofort
// antwortet; und die Quittung erreicht die übrigen vor dem Sender, ein wartender übriger Teilnehmer schlägt also die
// Wiederholung des Senders.
//
// Ablauf: C (Platz 0) sendet P, A (Platz 1) wird währenddessen fertig und wartet. Cs Host hört danach nicht mehr zu,
// C antwortet also sofort. Niemand quittiert P (FFh): A bekommt die Quittung zuerst und sendet X, Cs Wiederholung P'
// wird verworfen. X erreicht C vor seiner Quittung - C hat verloren, antwortet sofort und sendet P'' (R = 0), sobald X
// quittiert ist. A (NACK-Zähler 0) bekommt negativ, dann P''. Würde die Linie schon während des Verteilens von X
// abschließen, bekäme A das Telegramm P'' im selben Durchlauf ein zweites Mal.
void test_line_completes_after_distribution_and_delivers_to_the_sender_last()
{
    LineBench &bench = startLineBench();
    EmulatorChip &c = bench.add(NCN5130_KIND);
    EmulatorChip &a = bench.add(TPUART2_KIND);
    setRepetitions(c, NCN5130_KIND, 1, 0);
    setRepetitions(a, TPUART2_KIND, 0, 0);

    Bytes p = groupTelegram(SOURCE_C);
    Bytes x = groupTelegram(SOURCE_A, 2);

    hostWriteTelegram(c, NCN5130_KIND, p);
    hostWriteTelegram(a, TPUART2_KIND, x); // A empfängt gerade P: wartet
    c.hostEnd();

    bench.drain();

    expectBytes(concat({p, {NONE}, x, {NONE}, repeated(p), {NONE}}), bench.trace(), "Linie");
    expectBytes(concat({p, x, {CON_NEGATIVE}, repeated(p)}), bench._streams[1], "A");

    uint16_t length = 0;
    TEST_ASSERT_NULL(c.pendingTelegram(length)); // C: P'' bekam FFh, Zähler erschöpft -> negativ (nicht lesbar)
    TEST_ASSERT_NULL(a.pendingTelegram(length));
    TEST_ASSERT_FALSE(bench._line.awaitingAcknowledge());
}

// Eine Local ohne weitere Teilnehmer quittiert noch im Aufruf mit dem UND aus nichts (FFh, mit Testquittung deren
// Wert): Echo, Wiederholungen und L_Data.con kommen trotzdem in Reihenfolge.
void test_line_alone_acknowledges_inside_the_call()
{
    for (const Kind &kind : {NCN5130_KIND, TPUART2_KIND})
    {
        LineBench &bench = startLineBench();
        EmulatorChip &chip = bench.add(kind);
        setRepetitions(chip, kind, 1, 0);
        Bytes telegram = groupTelegram(SOURCE_A);

        hostWriteTelegram(chip, kind, telegram);
        bench.drain();
        expectBytes(concat({telegram, repeated(telegram), {CON_NEGATIVE}}), bench._streams[0], kind._name);

        bench._line.setTestAcknowledge(ACK);
        hostWriteTelegram(chip, kind, telegram);
        bench.drain();
        expectBytes(concat({telegram, repeated(telegram), {CON_NEGATIVE}, telegram, {CON_POSITIVE}}), bench._streams[0],
                    kind._name);
    }
}

// Reset des Senders, während sein Telegramm auf der Linie auf Quittung wartet (Review Task 5): der Empfänger B hat das
// letzte Byte noch nicht gelesen. Das neue Telegramm T2 wartet, bis die Quittung des alten kommt - sie gibt die Linie
// frei und bestätigt nichts. Ohne das ginge T2 sofort hinaus, die Linie verwürfe es, und die Quittung von T1 bestätigte
// T2 mit 8Bh, obwohl es nie auf der Linie war. Das ist über den Wachhund-Reset des Treibers erreichbar.
void test_line_reset_while_own_telegram_awaits_acknowledge()
{
    for (const Kind &kind : {NCN5130_KIND, TPUART2_KIND})
    {
        LineBench &bench = startLineBench();
        EmulatorChip &a = bench.add(kind);
        EmulatorChip &b = bench.add(TPUART2_KIND);
        bench._line.setTestAcknowledge(ACK);
        Bytes t1 = groupTelegram(SOURCE_A);
        Bytes t2 = groupTelegram(SOURCE_A, 2);

        hostWriteTelegram(a, kind, t1);
        expectBytes(t1, hostRead(a), kind._name);
        if (kind._siemens) hostSend(a, {0x01}); // U_Reset.req
        else a.restart();
        expectBytes({0x03}, hostRead(a), kind._name);

        hostWriteTelegram(a, kind, t2);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, a.hostAvailable(), kind._name); // kein Echo: die Linie ist belegt
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench.telegrams().size(), kind._name);

        hostSend(b, {0x11}); // B quittiert T1 mit CCh
        bench.drain();

        expectBytes(concat({t1, {ACK}, t2, {ACK}}), bench.trace(), kind._name);
        expectBytes(concat({t2, {CON_POSITIVE}}), bench._streams[0], kind._name);
        expectBytes(concat({t1, t2}), bench._streams[1], kind._name);
        TEST_ASSERT_FALSE_MESSAGE(bench._line.awaitingAcknowledge(), kind._name);
    }
}

// Abhängen und Wiederanhängen des Senders, bevor sein Telegramm quittiert ist (Review Task 5): als Nachzügler gehört er
// nicht zum laufenden Telegramm. Seine Neusendung wird zurückgestellt statt verworfen, die Quittung des laufenden
// (hier NACK von B) bekommt er nicht, und sein Telegramm geht hinaus, sobald die Linie frei ist. Ohne das nähme er die
// Quittung des laufenden als seine eigene - hier eine Wiederholung für ein Telegramm, das nie auf der Linie war.
// Danach ist er wieder ein gewöhnlicher Teilnehmer: er bekommt die Quittung des nächsten Telegramms (sonst hielte er
// die Linie für belegt und sendete nie wieder).
void test_line_detach_and_reattach_while_own_telegram_awaits_acknowledge()
{
    for (const Kind &kind : {NCN5130_KIND, TPUART2_KIND})
    {
        LineBench &bench = startLineBench();
        EmulatorChip &a = bench.add(kind);
        EmulatorChip &b = bench.add(TPUART2_KIND);
        bench._line.setTestAcknowledge(ACK);
        Bytes t1 = groupTelegram(SOURCE_A);

        hostWriteTelegram(a, kind, t1);
        expectBytes(t1, hostRead(a), kind._name);

        bench._line.detach(a);
        TEST_ASSERT_TRUE(bench._line.attach(a));
        expectBytes(t1, hostRead(a), kind._name); // auf der neuen Linie gleich wieder gesendet (erster Versuch, R = 1)
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench.telegrams().size(), kind._name); // zurückgestellt
        TEST_ASSERT_TRUE_MESSAGE(bench._line.awaitingAcknowledge(), kind._name);

        hostSend(b, {0x15}); // B quittiert T1 mit NACK
        bench.drain();

        expectBytes(concat({t1, {NACK}, t1, {ACK}}), bench.trace(), kind._name);
        expectBytes({CON_POSITIVE}, bench._streams[0], kind._name);
        expectBytes(concat({t1, t1}), bench._streams[1], kind._name);
        TEST_ASSERT_FALSE_MESSAGE(bench._line.awaitingAcknowledge(), kind._name);

        Bytes t3 = groupTelegram(SOURCE_C);
        Bytes t4 = groupTelegram(SOURCE_A, 2);
        hostWriteTelegram(b, TPUART2_KIND, t3);
        bench.drain();
        hostWriteTelegram(a, kind, t4);
        bench.drain();

        expectBytes(concat({t1, {NACK}, t1, {ACK}, t3, {ACK}, t4, {ACK}}), bench.trace(), kind._name);
        expectBytes(concat({{CON_POSITIVE}, t3, t4, {CON_POSITIVE}}), bench._streams[0], kind._name);
        expectBytes(concat({t1, t1, t3, {CON_POSITIVE}, t4}), bench._streams[1], kind._name);
    }
}

// Übergabe aus Task 5, b: wird ein Nachzügler abgehängt, solange sein Telegramm zurückgestellt ist, verfällt es - es kommt
// nach der Zustellung nicht mehr auf die Linie. Der abgehängte Chip lebt weiter, ein vergessener Zeiger auf ihn wäre
// also kein Absturz, sondern stünde als zweites T1 im Mitschnitt.
void test_line_detach_drops_the_deferred_telegram()
{
    for (const Kind &kind : {NCN5130_KIND, TPUART2_KIND})
    {
        LineBench &bench = startLineBench();
        EmulatorChip &a = bench.add(kind);
        EmulatorChip &b = bench.add(TPUART2_KIND);
        bench._line.setTestAcknowledge(ACK);
        Bytes t1 = groupTelegram(SOURCE_A);

        hostWriteTelegram(a, kind, t1);
        expectBytes(t1, hostRead(a), kind._name);
        bench._line.detach(a);
        TEST_ASSERT_TRUE(bench._line.attach(a)); // Nachzügler: T1 geht noch einmal hinaus und wird zurückgestellt
        expectBytes(t1, hostRead(a), kind._name);
        bench._line.detach(a); // das zurückgestellte verfällt

        hostSend(b, {0x11}); // B quittiert das laufende T1
        bench.drain();

        expectBytes(concat({t1, {ACK}}), bench.trace(), kind._name);
        expectBytes(t1, bench._streams[1], kind._name);
        TEST_ASSERT_FALSE_MESSAGE(bench._line.awaitingAcknowledge(), kind._name);
        uint16_t length = 0;
        TEST_ASSERT_NOT_NULL_MESSAGE(a.pendingTelegram(length), kind._name); // ohne Linie wartet es weiter
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, a.hostAvailable(), kind._name);
    }
}

} // namespace

// Für tearDown() in test_main.cpp.
void releaseEmulatorSendRig()
{
    g_lineBench.reset();
    g_bench.reset();
}

void runEmulatorSendTests()
{
    RUN_TEST(test_send_echo_then_confirm_after_line_acknowledge);
    RUN_TEST(test_send_acknowledge_inside_the_telegram_call);
    RUN_TEST(test_send_nack_and_no_acknowledge_use_the_nack_counter);
    RUN_TEST(test_send_busy_uses_its_own_counter);
    RUN_TEST(test_send_nack_then_ack);
    RUN_TEST(test_send_single_attempt);
    RUN_TEST(test_send_without_line_and_on_line_change);
    RUN_TEST(test_send_waits_for_the_free_line);
    RUN_TEST(test_send_lost_arbitration_order);
    RUN_TEST(test_send_acknowledge_request_and_second_start_during_own_send);
    RUN_TEST(test_send_reset_drops_the_telegram);
    RUN_TEST(test_send_longest_telegram);
    RUN_TEST(test_line_two_chips_send_at_once);
    RUN_TEST(test_line_completes_after_distribution_and_delivers_to_the_sender_last);
    RUN_TEST(test_line_alone_acknowledges_inside_the_call);
    RUN_TEST(test_line_reset_while_own_telegram_awaits_acknowledge);
    RUN_TEST(test_line_detach_and_reattach_while_own_telegram_awaits_acknowledge);
    RUN_TEST(test_line_detach_drops_the_deferred_telegram);
}
