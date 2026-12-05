// LINIENSZENARIEN MIT ECHTEN DATALINKLAYERN (Schritt 5): I52 (Statistik gegen den Mithörer), I54 (Zufallslauf gegen
// ein Referenzmodell), L62 (Überlauf bei stehender Hauptschleife) und L67 (Mitschnitte nachspielen), dazu das
// Mitschnittformat auf Ebene 0.
//
// Maßstab ist das Datenblatt, nicht der Treiber; wo der Treiber etwas tut, was man nicht erwarten könnte, hält der Fall
// sein tatsächliches Verhalten fest und sagt es dazu. Der Mithörer (LineRig::_listen) übernimmt den Mitschnitt der
// Linie nach jedem Schritt, so dass auch lange Abläufe vollständig vorliegen.

#include "EmulatorRig.h"

namespace
{

// ---------------------------------------------------------------------------------------------------
// I52 - Statistik gegen den Mithörer
// ---------------------------------------------------------------------------------------------------

struct Counters
{
    uint32_t _rxFrames;
    uint32_t _rxFrameBytes;
    uint32_t _rxRepeated;
    uint32_t _txFrames;
    uint32_t _txAcknowledges;
    uint32_t _rxInvalid;
};

Counters countersOf(const Node &node)
{
    const Statistics &statistics = const_cast<Node &>(node)._dll.getStatistics();
    return {statistics.getRxFrames(),       statistics.getRxFrameBytes(), statistics.getRxRepeatedFrames(),
            statistics.getTxFrames(),       statistics.getTxAcknowledges(), statistics.getRxInvalidFrames()};
}

// I52: drei Treiber, gemischter Verkehr (Gruppe mit einer NAK-Wiederholung, Einzeltelegramm mit Auto-Quittung, eines an
// eine PA, die es nicht gibt, mit allen Wiederholungen, eines vom Testteilnehmer). Danach stimmen die Zähler jedes
// Treibers mit dem überein, was der Mithörer auf der Linie gesehen hat:
//   - getRxFrames() und getRxFrameBytes(): jedes Telegramm auf der Linie genau einmal - ein fremdes als Empfang, ein
//     eigenes (jeder Versuch) als Echo;
//   - getRxRepeatedFrames(): jede Sendung mit R = 0 (das Original hatte jeder schon) - auch die eigenen Echos, der
//     Wiederholungsfilter des Treibers prüft sie mit (festgehaltenes Treiberverhalten);
//   - getTxFrames(): die Telegramme, die der Treiber dem Chip gab, nicht die Wiederholungen des Chips;
//   - getTxAcknowledges(): je fremdes Gruppentelegramm (jeder Versuch) ein U_Ackn.req.
void test_scenario_statistics_match_the_listener()
{
    LineRig &rig = startRig();
    Node &a = rig.add(NCN5130_KIND, ADDRESS_A);
    Node &b = rig.add(TPUART2_KIND, ADDRESS_B);
    Node &c = rig.add(NCN5121_KIND, ADDRESS_C);
    for (Node *node : {&a, &b, &c})
        node->_group = GROUP_ADDRESS;
    rig.connectAll();
    rig.setRepetitions(c, 2, 2);
    rig._listen = true;

    Counters before[3] = {countersOf(a), countersOf(b), countersOf(c)};
    uint32_t sent[3] = {0, 0, 0};

    b._answers = {AckType::Nack};
    rig.sendAndConfirm(a, standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 2, 0xBC, 1), "A Gruppe");
    sent[0]++;
    rig.sendAndConfirm(b, standardTelegram(ADDRESS_B, GROUP_ADDRESS, true, 3, 0xB4, 2), "B Gruppe");
    sent[1]++;
    rig.sendAndConfirm(c, standardTelegram(ADDRESS_C, ADDRESS_A, false, 2, 0xBC, 3), "C an A");
    sent[2]++;
    rig.sendAndConfirm(c, standardTelegram(ADDRESS_C, ADDRESS_NOBODY, false, 2, 0xBC, 4), "C an niemanden");
    sent[2]++;
    Bytes injected = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 4, 0xBC, 5);
    TEST_ASSERT_TRUE(rig._line.injectTelegram(injected.data(), (uint16_t)injected.size()));
    rig.waitFor([&rig]() { return !rig._line.awaitingAcknowledge(); }, "Testteilnehmer");
    rig.pump(3);

    uint32_t telegrams = 0, bytes = 0, repetitions = 0;
    uint32_t groupFrom[4] = {0, 0, 0, 0}; // Index 3: Testteilnehmer
    for (const Heard &heard : rig._heard)
    {
        if (!heard._telegram) continue;
        telegrams++;
        bytes += (uint32_t)heard._data.size();
        if (isRepeated(heard._data)) repetitions++;
        if (heard._data[5] & 0x80) groupFrom[heard._origin == Line::ORIGIN_TEST ? 3 : heard._origin]++;
    }
    TEST_ASSERT_EQUAL_UINT32(2 + 1 + 1 + 3 + 1, telegrams); // A mit einer Wiederholung, C an niemanden 1 + 2

    Node *nodes[3] = {&a, &b, &c};
    for (int i = 0; i < 3; i++)
    {
        const char *name = nodes[i]->_kind._name;
        Counters now = countersOf(*nodes[i]);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(telegrams, now._rxFrames - before[i]._rxFrames, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(bytes, now._rxFrameBytes - before[i]._rxFrameBytes, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(repetitions, now._rxRepeated - before[i]._rxRepeated, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(sent[i], now._txFrames - before[i]._txFrames, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(groupFrom[0] + groupFrom[1] + groupFrom[2] + groupFrom[3] - groupFrom[i],
                                         now._txAcknowledges - before[i]._txAcknowledges, name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, now._rxInvalid - before[i]._rxInvalid, name);
        expectNoErrors(*nodes[i]);
    }
    stopRig();
}

// ---------------------------------------------------------------------------------------------------
// I54 - Zufallslauf gegen ein Referenzmodell
// ---------------------------------------------------------------------------------------------------

// Fester Zufall: lineare Kongruenz, plattformunabhängig (kein rand()).
struct Random
{
    uint32_t _state;

    uint32_t next()
    {
        _state = _state * 1664525u + 1013904223u;
        return _state >> 16;
    }

    uint32_t below(uint32_t limit) { return next() % limit; }
};

struct Submitted
{
    size_t _sender;
    Bytes _telegram;
};

// I54: Zufallslauf mit festem Startwert. Drei Treiber an einer Linie; je Runde senden ein oder zwei zugleich (Gruppe,
// Einzeltelegramm an einen anderen oder an niemanden), und jeder Empfänger antwortet zufällig ACK, NAK oder BUSY. Das
// Referenzmodell prüft für jedes Telegramm:
//   - auf der Linie: jede Sendung von einer Quittung gefolgt, jede nach der ersten mit R = 0, keine nach einem ACK;
//     endet es ohne ACK, ist der zuständige Zähler erschöpft (NACK-Zähler für NAK, FFh und 00h, BUSY-Zähler für BUSY);
//   - beim Sender genau ein L_Data.con, positiv genau dann, wenn die letzte Quittung ACK war;
//   - bei jedem anderen genau einmal angekommen, nachdem der Wiederholungsfilter gegriffen hat, und nie kaputt.
// Klein gehalten (wenige Dutzend Telegramme), damit der Fall schnell bleibt; nur nativ, weil er nichts prüft, was die
// Hardware anders machte, und dort Sekunden kostete.
void test_scenario_random_run_against_a_reference_model()
{
#ifdef ARDUINO
    TEST_IGNORE_MESSAGE("nur nativ");
#else
    constexpr int ROUNDS = 16;
    constexpr uint8_t REPETITIONS = 3;
    Random random = {0x5EED1234u};

    LineRig &rig = startRig();
    Node &a = rig.add(NCN5130_KIND, ADDRESS_A);
    Node &b = rig.add(TPUART2_KIND, ADDRESS_B);
    Node &c = rig.add(NCN5120_KIND, ADDRESS_C);
    Node *nodes[3] = {&a, &b, &c};
    const uint16_t addresses[3] = {ADDRESS_A, ADDRESS_B, ADDRESS_C};
    for (Node *node : nodes)
        node->_group = GROUP_ADDRESS;
    rig.connectAll();
    rig._listen = true;

    std::vector<Submitted> submitted;
    uint8_t tag = 0;
    for (int round = 0; round < ROUNDS; round++)
    {
        for (Node *node : nodes)
        {
            uint32_t pick = random.below(20);
            node->_answer = pick < 11 ? AckType::Addressed : (pick < 15 ? AckType::Nack : AckType::Busy);
        }

        size_t first = random.below(3);
        size_t count = 1 + random.below(2);
        size_t expected[3] = {nodes[0]->confirmations(), nodes[1]->confirmations(), nodes[2]->confirmations()};
        for (size_t k = 0; k < count; k++)
        {
            size_t sender = (first + k) % 3;
            uint32_t target = random.below(4); // 0: Gruppe, 1: der nächste, 2: niemand, 3: Gruppe
            Bytes telegram;
            if (target == 1)
                telegram = standardTelegram(addresses[sender], addresses[(sender + 1) % 3], false, 2, 0xBC, ++tag);
            else if (target == 2)
                telegram = standardTelegram(addresses[sender], ADDRESS_NOBODY, false, 2, 0xBC, ++tag);
            else
                telegram = standardTelegram(addresses[sender], GROUP_ADDRESS, true, 2, 0xBC, ++tag);
            TEST_ASSERT_TRUE(nodes[sender]->send(telegram));
            submitted.push_back({sender, telegram});
            expected[sender]++;
        }

        rig.waitFor(
            [&]() {
                for (size_t i = 0; i < 3; i++)
                    if (nodes[i]->confirmations() != expected[i]) return false;
                return !rig._line.awaitingAcknowledge();
            },
            "Runde", 1000);
        rig.pump(3);
    }

    // Die Linie als Folge von Paaren: Telegramm, dann seine Quittung.
    std::vector<std::pair<Bytes, uint8_t>> pairs;
    for (size_t i = 0; i < rig._heard.size(); i++)
    {
        TEST_ASSERT_TRUE_MESSAGE(rig._heard[i]._telegram, "Telegramm erwartet");
        TEST_ASSERT_TRUE_MESSAGE(i + 1 < rig._heard.size() && !rig._heard[i + 1]._telegram, "Quittung erwartet");
        pairs.push_back({rig._heard[i]._data, rig._heard[i + 1]._data[0]});
        i++;
    }

    size_t matched = 0;
    for (const Submitted &entry : submitted)
    {
        const Bytes &telegram = entry._telegram;
        char name[32];
        snprintf(name, sizeof(name), "Telegramm %02X", telegram[7]);

        std::vector<std::pair<Bytes, uint8_t>> attempts;
        for (const auto &pair : pairs)
            if (sameTelegram(pair.first, telegram)) attempts.push_back(pair);
        TEST_ASSERT_TRUE_MESSAGE(!attempts.empty(), name);
        matched += attempts.size();

        uint8_t nackish = 0, busy = 0;
        for (size_t i = 0; i < attempts.size(); i++)
        {
            if (i > 0) TEST_ASSERT_TRUE_MESSAGE(isRepeated(attempts[i].first), name);
            uint8_t acknowledge = attempts[i].second;
            if (i + 1 < attempts.size()) TEST_ASSERT_NOT_EQUAL_MESSAGE(ACK, acknowledge, name);
            if (acknowledge == BUSY) busy++;
            else if (acknowledge != ACK) nackish++;
        }
        TEST_ASSERT_TRUE_MESSAGE(nackish <= REPETITIONS + 1 && busy <= REPETITIONS + 1, name);
        uint8_t last = attempts.back().second;
        bool positive = last == ACK;
        if (!positive) TEST_ASSERT_EQUAL_UINT8_MESSAGE(REPETITIONS + 1, last == BUSY ? busy : nackish, name);

        // Sender: genau ein L_Data.con für dieses Telegramm, passend zur letzten Quittung.
        size_t confirmations = 0;
        for (const ReceivedFrame &frame : nodes[entry._sender]->_frames)
        {
            if (!(frame._flags & TP_FRAME_FLAG_DATA_CON) || !sameTelegram(frame._data, telegram)) continue;
            confirmations++;
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(positive ? CONFIRMED : NEGATIVE, frame._flags & ACK_FLAGS, name);
        }
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, confirmations, name);

        // Jeder andere: genau einmal nach dem Wiederholungsfilter.
        for (size_t i = 0; i < 3; i++)
        {
            if (i == entry._sender) continue;
            size_t delivered = 0;
            for (const ReceivedFrame &frame : nodes[i]->_frames)
                if (!(frame._flags & TP_FRAME_FLAG_TX) && !(frame._flags & TP_FRAME_FLAG_FILTERED) &&
                    sameTelegram(frame._data, telegram))
                    delivered++;
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, delivered, name);
        }
    }
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(pairs.size(), matched, "nichts Fremdes auf der Linie");
    TEST_ASSERT_TRUE(submitted.size() >= 20);

    for (Node *node : nodes)
    {
        for (const ReceivedFrame &frame : node->_frames)
            TEST_ASSERT_TRUE_MESSAGE(frame._valid, node->_kind._name);
        expectNoErrors(*node);
    }
    stopRig();
#endif
}

// ---------------------------------------------------------------------------------------------------
// L62 - Überlauf bei stehender Hauptschleife
// ---------------------------------------------------------------------------------------------------

uint32_t nowUs()
{
    return micros();
}

// L62: die Hauptschleife eines Geräts steht (weder tick() noch loop(), wie bei einem Flash-Schreibvorgang), die Linie
// liefert weiter. Der Ausgabepuffer seines Chips läuft über: das Echo seines eigenen, gerade gesendeten Telegramms
// liegt noch darin, ein 263-Oktett-Telegramm passt nicht mehr ganz hinein, und alles danach geht verloren. Weil das
// Telegramm nicht ganz in den Puffer passt, entscheidet der Chip sofort (Auto-Quittung) - die Linie bleibt also nicht
// an dem stehenden Gerät hängen. Läuft die Schleife wieder:
//   - Interface::overflow() meldet den Überlauf, der Treiber zählt ihn (getRxInterfaceOverflows());
//   - Echo und L_Data.con des eigenen Telegramms kommen an, das abgeschnittene Telegramm als kaputt;
//   - der Treiber synchronisiert sich über die Pause neu und empfängt das nächste Telegramm richtig;
//   - die Taktstatistik zum Flash-Stillstand hält den Stillstand fest (getTickDeferrals(), getTickLastDeferredUs()).
// Der stehende Chip ist ein NCN (Echo 200 Oktette) bzw. ein Siemens (Echo 64 Oktette, seine Grenze).
void test_scenario_stalled_main_loop_overflows_and_resyncs()
{
    for (const Kind &kind : {NCN5130_KIND, TPUART2_KIND})
    {
        LineRig &rig = startRig();
        Node &sender = rig.add(NCN5130_KIND, ADDRESS_A);
        Node &stalled = rig.add(kind, ADDRESS_B);
        sender._group = GROUP_ADDRESS;
        stalled._group = GROUP_ADDRESS;
        rig.connectAll();

        Bytes own = extendedTelegram(ADDRESS_B, kind._siemens ? 55 : 191); // 64 bzw. 200 Oktette
        TEST_ASSERT_TRUE_MESSAGE(stalled.send(own), kind._name);
        uint16_t length = 0;
        rig.waitFor([&]() { return stalled._chip->pendingTelegram(length) != nullptr; }, kind._name);
        stalled._held = true;
        uint32_t stalledAt = nowUs();
        uint32_t deferrals = stalled._dll.getStatistics().getTickDeferrals();

        Bytes longest = extendedTelegram(ADDRESS_A, 254); // 263 Oktette
        Bytes lost = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 2);
        rig._line.clearRecords();
        rig.sendAndConfirm(sender, longest, kind._name, 1000);
        rig.sendAndConfirm(sender, lost, kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, sender.confirmations(), kind._name); // die Linie hing nicht
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(ACK, rig.acknowledges()[0], kind._name); // Auto-Quittung des stehenden Chips

        stalled._held = false;
        uint32_t stallUs = nowUs() - stalledAt;
        rig.waitFor([&]() { return stalled.confirmations() == 1 && stalled._dll.getStatistics().getRxInterfaceOverflows() == 1; },
                    kind._name, 500);
        // Der Rest im Puffer wird gelesen, dann schließt die Pause das abgeschnittene Telegramm ab.
        rig.waitFor([&]() { return stalled._dll.getStatistics().getRxInvalidFrames() == 1; }, kind._name, 500);
        rig.pump(3);

        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, stalled.lastConfirmation(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(stalled.foreign().size() == 1 && !stalled.foreign()[0]._valid, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(stalled._dll.getStatistics().getTickDeferrals() > deferrals, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(stalled._dll.getStatistics().getTickLastDeferredUs() >= stallUs * 9 / 10, kind._name);

        Bytes next = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 3);
        rig.sendAndConfirm(sender, next, kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, stalled.foreign().size(), kind._name);
        expectFrame(stalled.foreign()[1], next, kind._name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, sender.lastConfirmation(), kind._name);
        stopRig();
    }
}

// ---------------------------------------------------------------------------------------------------
// L67 - Mitschnitte nachspielen
// ---------------------------------------------------------------------------------------------------

// Eine Nachricht im Mitschnittformat: [Länge big-endian][Typ][Nutzdaten], die Länge zählt Typ und Nutzdaten.
void appendMessage(Bytes &recording, uint8_t type, const Bytes &payload)
{
    size_t length = payload.size() + 1;
    recording.push_back((uint8_t)(length >> 8));
    recording.push_back((uint8_t)length);
    recording.push_back(type);
    recording.insert(recording.end(), payload.begin(), payload.end());
}

// Zwei Emulatoren ohne Treiber an einer Linie, die Linie zuletzt deklariert.
struct ReplayBench
{
    std::unique_ptr<EmulatorChip> _a;
    std::unique_ptr<EmulatorChip> _b;
    Bytes _streamA;
    Bytes _streamB;
    Line _line;

    ReplayBench()
        : _a(makeChip(NCN5130_KIND)), _b(makeChip(TPUART2_KIND))
    {
        _a->hostBegin(19200);
        _b->hostBegin(19200);
        _line.attach(*_a);
        _line.attach(*_b);
    }

    void drain()
    {
        while (_a->hostAvailable() > 0 || _b->hostAvailable() > 0)
        {
            if (_a->hostAvailable() > 0) _streamA.push_back((uint8_t)_a->hostRead());
            if (_b->hostAvailable() > 0) _streamB.push_back((uint8_t)_b->hostRead());
        }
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

std::unique_ptr<ReplayBench> g_replayBench;

// L67, Ebene 0 - das Mitschnittformat: 01h wird eingespeist, 03h schaltet die Busspannung (nur ein Wechsel wirkt, ohne
// Spannung kommt kein Telegramm an), 00h Hallo, 02h Quittung, unbekannte Typen und Nutzdaten in falscher Länge werden
// übersprungen und gezählt. Eine Nachricht, deren Länge nicht passt (0, größer als der Rest, kein vollständiger Kopf),
// liefert 0 und spielt nichts ab - dahinter ist der Strom nicht zu zerlegen.
void test_scenario_replay_format()
{
    g_replayBench.reset(new ReplayBench());
    ReplayBench &bench = *g_replayBench;
    Bytes t1 = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true);
    Bytes t2 = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 2);
    Bytes t3 = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 3);

    Bytes recording;
    appendMessage(recording, 0x00, {'d', 'e', 'v'});
    appendMessage(recording, 0x03, {0x01});
    appendMessage(recording, 0x01, t1);
    appendMessage(recording, 0x02, {ACK});
    appendMessage(recording, 0x7F, {0x00});
    appendMessage(recording, 0x03, {0x01, 0x01}); // falsche Länge
    appendMessage(recording, 0x03, {0x02});       // unbekannter Wert
    appendMessage(recording, 0x01, {});           // leeres Telegramm
    appendMessage(recording, 0x01, Bytes(264, 0xBC)); // ein Oktett zu lang
    appendMessage(recording, 0x03, {0x00});
    appendMessage(recording, 0x01, t2); // ohne Busspannung: kommt nicht an
    appendMessage(recording, 0x03, {0x01});
    appendMessage(recording, 0x01, t3);
    size_t played = 0;
    size_t messages = 0;
    while (played < recording.size())
    {
        size_t length = bench._line.replay(recording.data() + played, recording.size() - played);
        TEST_ASSERT_TRUE(length > 0);
        played += length;
        messages++;
        bench.drain();
    }
    TEST_ASSERT_EQUAL_UINT32(13, messages);
    TEST_ASSERT_EQUAL_UINT32(7, bench._line.replayIgnored());
    expectBytes(concat({t1, {NONE}, t3, {NONE}}), bench.trace(), "Linie");
    expectBytes(concat({t1, {U_RESET_IND}, t3}), bench._streamA, "A");
    expectBytes(concat({t1, {U_RESET_IND}, t3}), bench._streamB, "B");

    // Kaputte Längen: nichts abgespielt, nichts gezählt.
    const uint8_t zero[] = {0x00, 0x00, 0x01, 0xAA};
    const uint8_t tooLong[] = {0x00, 0x05, 0x01, 0xBC};
    const uint8_t oneShort[] = {0x00, 0x03, 0x01, 0xBC}; // Länge 3, nur 2 Bytes dahinter
    const uint8_t header[] = {0x00, 0x02};
    TEST_ASSERT_EQUAL_UINT32(0, bench._line.replay(zero, sizeof(zero)));
    TEST_ASSERT_EQUAL_UINT32(0, bench._line.replay(tooLong, sizeof(tooLong)));
    TEST_ASSERT_EQUAL_UINT32(0, bench._line.replay(oneShort, sizeof(oneShort)));
    TEST_ASSERT_EQUAL_UINT32(0, bench._line.replay(header, sizeof(header)));
    TEST_ASSERT_EQUAL_UINT32(0, bench._line.replay(nullptr, 10));
    TEST_ASSERT_EQUAL_UINT32(7, bench._line.replayIgnored());
    TEST_ASSERT_EQUAL_UINT32(4, bench._line.records());
    g_replayBench.reset();
}

// L67: ein kurzer Mitschnitt (wie ihn Virtual oder die Testhardware liefert) wird über Bus::Local durch zwei Emulatoren
// mit echten DataLinkLayern nachgespielt und dient als Regressionstest. Der Mitschnitt enthält Hallo und die
// Busspannung zu Beginn (wie das TCP-Protokoll), ein Gruppentelegramm samt seiner Wiederholung, ein Einzeltelegramm an
// A, die Quittungen der aufzeichnenden Linie (die Local bildet ihre eigenen), einen kurzen Spannungsausfall und ein
// letztes Gruppentelegramm. Zwischen den Nachrichten laufen die Geräte, bis die Linie ruht und alle verbunden sind.
void test_scenario_replay_through_drivers()
{
    Bytes t1 = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 2, 0xBC, 1);
    Bytes t2 = standardTelegram(ADDRESS_TEST, ADDRESS_A, false, 2, 0xB4, 2);
    Bytes t3 = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 3, 0xBC, 3);
    Bytes recording;
    appendMessage(recording, 0x00, {'v', 'i', 'r', 't'});
    appendMessage(recording, 0x03, {0x01});
    appendMessage(recording, 0x01, t1);
    appendMessage(recording, 0x02, {NACK});
    appendMessage(recording, 0x01, repeated(t1));
    appendMessage(recording, 0x02, {ACK});
    appendMessage(recording, 0x01, t2);
    appendMessage(recording, 0x02, {ACK});
    appendMessage(recording, 0x03, {0x00});
    appendMessage(recording, 0x03, {0x01});
    appendMessage(recording, 0x01, t3);
    appendMessage(recording, 0x02, {ACK});

    LineRig &rig = startRig();
    Node &a = rig.add(NCN5130_KIND, ADDRESS_A);
    Node &b = rig.add(TPUART2_KIND, ADDRESS_B);
    a._group = GROUP_ADDRESS;
    b._group = GROUP_ADDRESS;
    rig.connectAll();
    rig._listen = true;

    size_t played = 0;
    while (played < recording.size())
    {
        size_t length = rig._line.replay(recording.data() + played, recording.size() - played);
        TEST_ASSERT_TRUE(length > 0);
        played += length;
        rig.waitFor([&rig]() { return !rig._line.awaitingAcknowledge() && (!rig._line.busVoltage() || rig.allConnected()); },
                    "Mitschnitt", 500);
        rig.pump(3);
    }
    TEST_ASSERT_EQUAL_UINT32(4 + 1, rig._line.replayIgnored()); // vier Quittungen, ein Hallo

    Bytes heard;
    for (const Heard &entry : rig._heard)
        heard.insert(heard.end(), entry._data.begin(), entry._data.end());
    expectBytes(concat({t1, {ACK}, repeated(t1), {ACK}, t2, {ACK}, t3, {ACK}}), heard, "Linie");

    for (Node *node : {&a, &b})
    {
        const char *name = node->_kind._name;
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(4, node->_frames.size(), name);
        expectFrame(node->_frames[0], t1, name);
        TEST_ASSERT_FALSE_MESSAGE(node->_frames[0]._flags & TP_FRAME_FLAG_FILTERED, name);
        expectFrame(node->_frames[1], repeated(t1), name);
        TEST_ASSERT_TRUE_MESSAGE(node->_frames[1]._flags & TP_FRAME_FLAG_FILTERED, name);
        expectFrame(node->_frames[2], t2, name);
        expectFrame(node->_frames[3], t3, name);
        expectNoErrors(*node);
    }
    stopRig();
}

} // namespace

// Für tearDown() in test_main.cpp.
void releaseEmulatorScenarioRig()
{
    g_rig.reset();
    g_replayBench.reset();
}

void runEmulatorScenarioTests()
{
    RUN_TEST(test_scenario_statistics_match_the_listener);
    RUN_TEST(test_scenario_random_run_against_a_reference_model);
    RUN_TEST(test_scenario_stalled_main_loop_overflows_and_resyncs);
    RUN_TEST(test_scenario_replay_format);
    RUN_TEST(test_scenario_replay_through_drivers);
}
