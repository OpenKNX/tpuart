// TESTS DER BUSSPANNUNG (Schritt 5): H46 auf Ebene 0, die Linie, und F28-F30, I49, I55, L59 mit echten DataLinkLayern.
//
// Busspannung aus heißt im Emulator STROMLOSER CHIP (docs/agents/Emulator.md, "Busspannung"): er wird aus dem Bus
// versorgt, ohne Spannung ist sein UART tot. Keine Ausgabe - auch die schon wartende ist fort -, Host-Bytes gehen
// verloren, ein laufendes Senden endet ohne L_Data.con, ein offenes Quittungsfenster verfällt ohne Antwort, der
// Chipzustand ist weg. Kommt die Spannung zurück: Reset und U_Reset.ind. Bewusste Abweichung von Tabelle 11 (dort
// antwortet ein NCN in POWER-UP noch auf U_State.req) - die gilt für ein POWER-UP aus anderer Ursache.
//
// Maßstab ist das Datenblatt, nicht der Treiber; wo der Treiber etwas tut, was man nicht erwarten könnte, hält der Fall
// sein tatsächliches Verhalten fest und sagt es dazu.
//
// Fälle, die auf eine Frist des Treibers warten, pumpen nur bis zum beobachtbaren Zustand. Auf der Hardware kostet jede
// Frist echte Zeit, dort läuft je Frist nur ein Fall: der Verbindungsverlust (5 s ohne Byte) mit I49, der Wachhund mit
// F30; F28 und I55 warten auf dieselbe Frist wie I49 und laufen nur nativ. F28 und F30 prüfen den Treiber, nicht die
// Variante, und laufen mit dem NCN5130; I55 nativ für alle Varianten (SLOW_KINDS).

#include "EmulatorRig.h"

namespace
{

constexpr uint8_t CON_POSITIVE = 0x8B;
constexpr uint8_t CON_NEGATIVE = 0x0B;
constexpr uint8_t STATE_OK = 0x07; // U_State.ind ohne Fehlerbits

// ---------------------------------------------------------------------------------------------------
// Ebene 0: Emulator allein
// ---------------------------------------------------------------------------------------------------

void hostSend(EmulatorChip &chip, std::initializer_list<uint8_t> bytes)
{
    for (uint8_t value : bytes)
        chip.hostWrite(value);
}

// Wie der Treiber: jedes Oktett mit Positionsbyte, die Prüfsumme mit U_L_DataEnd.req (nur Standardlängen).
void hostWriteTelegram(EmulatorChip &chip, const Bytes &telegram)
{
    for (size_t position = 0; position < telegram.size(); position++)
    {
        bool last = position + 1 == telegram.size();
        chip.hostWrite((uint8_t)((last ? 0x40 : 0x80) | (position & 0x3F)));
        chip.hostWrite(telegram[position]);
    }
}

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

// Adresse und Wiederholungszähler je Familie.
void configure(EmulatorChip &chip, const Kind &kind, uint16_t address, uint8_t nack, uint8_t busy)
{
    if (kind._siemens)
    {
        hostSend(chip, {0x28, (uint8_t)(address >> 8), (uint8_t)address});
        hostSend(chip, {0x24, (uint8_t)((busy << 5) | nack)});
    }
    else
    {
        hostSend(chip, {0xF1, (uint8_t)(address >> 8), (uint8_t)address, 0x00});
        hostSend(chip, {0xF2, (uint8_t)((busy << 4) | nack), 0x00, 0x00});
    }
    hostRead(chip); // U_Configure.ind beim NCN
    TEST_ASSERT_EQUAL_HEX16(address, chip.ownAddress());
}

// Zeichnet auf, was der Chip auf die Linie legt und wie er antwortet.
struct RecordingBus : BusBase
{
    std::vector<Bytes> _telegrams;
    Bytes _acknowledges;

    void telegram(EmulatorChip &, const uint8_t *data, uint16_t length) override { _telegrams.push_back(Bytes(data, data + length)); }
    void acknowledge(EmulatorChip &, uint8_t value) override { _acknowledges.push_back(value); }
};

struct Bench
{
    const Kind &_kind;
    std::unique_ptr<EmulatorChip> _chip;
    RecordingBus _bus;

    explicit Bench(const Kind &kind)
        : _kind(kind), _chip(makeChip(kind))
    {
        _chip->attach(&_bus);
        _chip->hostBegin(19200);
    }

    ~Bench() { _chip->attach(nullptr); }

    Bytes read(size_t count = (size_t)-1) { return hostRead(*_chip, count); }
    void receive(const Bytes &telegram) { _chip->busTelegram(telegram.data(), (uint16_t)telegram.size()); }
};

std::unique_ptr<Bench> g_bench;

Bench &startBench(const Kind &kind)
{
    g_bench.reset();
    g_bench.reset(new Bench(kind));
    return *g_bench;
}

// Mehrere Emulatoren an einer Local, ohne Treiber. Die Linie ist zuletzt deklariert und endet zuerst.
struct LineBench
{
    std::vector<std::unique_ptr<EmulatorChip>> _chips;
    std::vector<Bytes> _streams;
    Line _line;

    EmulatorChip &add(const Kind &kind, bool attach = true)
    {
        _chips.push_back(makeChip(kind));
        _streams.push_back(Bytes());
        EmulatorChip &chip = *_chips.back();
        chip.hostBegin(19200);
        if (attach) TEST_ASSERT_TRUE(_line.attach(chip));
        return chip;
    }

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

    void clearStreams()
    {
        for (Bytes &stream : _streams)
            stream.clear();
    }
};

std::unique_ptr<LineBench> g_lineBench;

LineBench &startLineBench()
{
    g_lineBench.reset();
    g_lineBench.reset(new LineBench());
    return *g_lineBench;
}

// H46: Busspannung aus -> keine Antworten mehr, auch die schon wartende Ausgabe ist fort; Host-Bytes gehen verloren,
// Telegramme vom Bus kommen nicht an (Antwort FFh, der rezessive Bus), restart() wirkt nicht. Rückkehr -> Nullbytes
// (Testhaken) und U_Reset.ind, danach antwortet der Chip wieder. Nur ein Wechsel wirkt. Beim NCN zeigen U_SystemStat.ind
// und ASR0 danach VBUS - solange er antwortet, hat er Spannung (ohne kann er nichts melden).
void test_voltage_unpowered_chip_is_silent()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        EmulatorChip &chip = *bench._chip;
        TEST_ASSERT_TRUE_MESSAGE(chip.busVoltage(), kind._name);

        hostSend(chip, {U_STATE_REQ});
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, chip.hostAvailable(), kind._name);
        chip.busVoltage(false);
        TEST_ASSERT_FALSE_MESSAGE(chip.busVoltage(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, chip.hostAvailable(), kind._name);

        hostSend(chip, {U_STATE_REQ});
        hostWriteTelegram(chip, standardTelegram(ADDRESS_A, GROUP_ADDRESS, true));
        chip.restart();
        bench.receive(standardTelegram(ADDRESS_B, GROUP_ADDRESS, true));
        chip.busAcknowledge(ACK);
        chip.busVoltage(false);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, chip.hostAvailable(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(bench._bus._telegrams.empty(), kind._name);
        expectBytes({NONE}, bench._bus._acknowledges, kind._name);

        chip.setResetNullBytes(2);
        chip.busVoltage(true);
        expectBytes({0x00, 0x00, U_RESET_IND}, bench.read(), kind._name); // nicht das alte U_State.ind davor
        chip.busVoltage(true);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, chip.hostAvailable(), kind._name);

        hostSend(chip, {U_STATE_REQ});
        expectBytes({STATE_OK}, bench.read(), kind._name);

        if (!kind._siemens)
        {
            hostSend(chip, {U_SYSTEM_STATE_REQ});
            Bytes stat = bench.read();
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, stat.size(), kind._name);
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(U_SYSTEM_STAT_IND, stat[0], kind._name);
            TEST_ASSERT_TRUE_MESSAGE(stat[1] & SYSTEM_STAT_VBUS, kind._name);
            hostSend(chip, {(uint8_t)(U_INT_REG_RD_REQ | NCN_REG_ASR0)});
            Bytes asr0 = bench.read();
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, asr0.size(), kind._name);
            TEST_ASSERT_TRUE_MESSAGE(asr0[0] & 0x10, kind._name); // VBUS, Bit 4
        }
    }
}

// H46: was beim Ausfall läuft, ist fort. Ein eigenes Telegramm, das auf seine Quittung wartet, endet ohne L_Data.con -
// auch wenn die Quittung danach noch kommt, vor oder nach der Rückkehr. Ein offenes Quittungsfenster verfällt: zum Host
// geht nichts, die Linie bekommt FFh (der stromlose Chip treibt den Bus nicht - "niemand quittiert"), und das gelesene
// U_Ackn.req zählt nicht mehr. Adresse, Zähler und Stop-Modus sind nach der Rückkehr auf den Resetwerten.
void test_voltage_loss_aborts_send_and_window()
{
    for (const Kind &kind : KINDS)
    {
        Bench &bench = startBench(kind);
        EmulatorChip &chip = *bench._chip;
        configure(chip, kind, ADDRESS_A, 1, 2);

        Bytes own = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
        hostWriteTelegram(chip, own);
        expectBytes(own, bench.read(), kind._name);
        chip.busVoltage(false);
        uint16_t length = 0;
        TEST_ASSERT_NULL_MESSAGE(chip.pendingTelegram(length), kind._name);
        chip.busAcknowledge(ACK);
        chip.busVoltage(true);
        expectBytes({U_RESET_IND}, bench.read(), kind._name);
        chip.busAcknowledge(ACK);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, chip.hostAvailable(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, bench._bus._telegrams.size(), kind._name);

        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, chip.ownAddress(), kind._name);
        TEST_ASSERT_FALSE_MESSAGE(chip.autoAcknowledge(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.nackRepetitions(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.busyRepetitions(), kind._name);

        // Offenes Fenster: das Telegramm bis auf sein letztes Byte gelesen, U_Ackn.req schon da.
        Bytes foreign = standardTelegram(ADDRESS_B, GROUP_ADDRESS, true);
        bench.receive(foreign);
        bench.read(foreign.size() - 1);
        hostSend(chip, {0x11});
        chip.busVoltage(false);
        expectBytes({NONE}, bench._bus._acknowledges, kind._name); // FFh, nicht das angeforderte ACK
        chip.busVoltage(true);
        expectBytes({U_RESET_IND}, bench.read(), kind._name); // das letzte Telegrammbyte ist fort
        expectBytes({NONE}, bench._bus._acknowledges, kind._name);

        // Das fremde Telegramm, dessen Quittung nie kam, hält die Linie für den zurückgekehrten Chip nicht belegt: sein
        // nächstes Telegramm geht sofort hinaus.
        hostWriteTelegram(chip, own);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(2, bench._bus._telegrams.size(), kind._name);
        expectBytes(own, bench.read(), kind._name);
        chip.busAcknowledge(ACK);
        expectBytes({CON_POSITIVE}, bench.read(), kind._name);

        // Danach empfängt er wieder ganz normal.
        bench.receive(foreign);
        expectBytes(foreign, bench.read(), kind._name);
        expectBytes({NONE, NONE}, bench._bus._acknowledges, kind._name);
    }
}

// NCN: der Stop-Modus ist nach der Rückkehr fort (Reset), der Chip empfängt wieder.
void test_voltage_return_leaves_stop_mode()
{
    for (const Kind &kind : {NCN5120_KIND, NCN5121_KIND, NCN5130_KIND})
    {
        Bench &bench = startBench(kind);
        EmulatorChip &chip = *bench._chip;
        hostSend(chip, {U_STOP_MODE_REQ});
        TEST_ASSERT_TRUE_MESSAGE(chip.stopMode(), kind._name);
        expectBytes({U_STOP_MODE_IND}, bench.read(), kind._name);
        chip.busVoltage(false);
        chip.busVoltage(true);
        TEST_ASSERT_FALSE_MESSAGE(chip.stopMode(), kind._name);
        expectBytes({U_RESET_IND}, bench.read(), kind._name);
        Bytes telegram = standardTelegram(ADDRESS_B, GROUP_ADDRESS, true);
        bench.receive(telegram);
        expectBytes(telegram, bench.read(), kind._name);
    }
}

// Die Linie schaltet alle: ein offenes Telegramm endet ohne Quittung (die Linie hängt nicht an stromlosen Chips), ohne
// Spannung kommt kein eingespeistes Telegramm an, ein Chip, der an der stromlosen Linie angehängt wird, startet
// stromlos. Zurück: jeder meldet U_Reset.ind, und die Linie arbeitet normal weiter. Ein stromloser Chip, der an eine
// versorgte Linie kommt, läuft hoch.
void test_voltage_line_switches_all_participants()
{
    LineBench &bench = startLineBench();
    EmulatorChip &a = bench.add(NCN5130_KIND);
    EmulatorChip &b = bench.add(TPUART2_KIND);
    Bytes first = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true);
    Bytes second = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 2);

    TEST_ASSERT_TRUE(bench._line.injectTelegram(first.data(), (uint16_t)first.size()));
    TEST_ASSERT_TRUE(bench._line.awaitingAcknowledge());
    bench._line.setBusVoltage(false);
    TEST_ASSERT_FALSE(bench._line.busVoltage());
    TEST_ASSERT_FALSE(bench._line.awaitingAcknowledge());
    TEST_ASSERT_FALSE(a.busVoltage());
    TEST_ASSERT_FALSE(b.busVoltage());
    TEST_ASSERT_FALSE(bench._line.injectTelegram(second.data(), (uint16_t)second.size()));

    EmulatorChip &late = bench.add(NCN5121_KIND);
    TEST_ASSERT_FALSE(late.busVoltage());
    bench.drain();
    for (const Bytes &stream : bench._streams)
        TEST_ASSERT_TRUE(stream.empty());
    expectBytes(first, bench.trace(), "kein Quittungseintrag");

    bench._line.setBusVoltage(true);
    bench.drain();
    for (const Bytes &stream : bench._streams)
        expectBytes({U_RESET_IND}, stream, "U_Reset.ind");

    bench.clearStreams();
    bench._line.clearRecords();
    TEST_ASSERT_TRUE(bench._line.injectTelegram(second.data(), (uint16_t)second.size()));
    bench.drain();
    expectBytes(concat({second, {NONE}}), bench.trace(), "danach");
    for (const Bytes &stream : bench._streams)
        expectBytes(second, stream, "danach");

    // Ein einzeln stromloser Chip läuft hoch, sobald er an die versorgte Linie kommt.
    EmulatorChip &unplugged = bench.add(TPUART2_KIND, false);
    unplugged.busVoltage(false);
    TEST_ASSERT_TRUE(bench._line.attach(unplugged));
    TEST_ASSERT_TRUE(unplugged.busVoltage());
    bench.drain();
    expectBytes({U_RESET_IND}, bench._streams.back(), "angehängt");
}

// Ein zurückgestelltes Telegramm (eines Nachzüglers) verfällt mit der Busspannung: es kommt auch nach der Rückkehr
// nicht mehr auf die Linie, sein Chip hat es mit dem Reset ohnehin vergessen.
void test_voltage_line_drops_the_deferred_telegram()
{
    LineBench &bench = startLineBench();
    bench.add(NCN5130_KIND);
    bench.add(TPUART2_KIND);
    Bytes first = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true);
    Bytes second = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 2);
    Bytes own = standardTelegram(ADDRESS_B, GROUP_ADDRESS, true, 4);

    TEST_ASSERT_TRUE(bench._line.injectTelegram(first.data(), (uint16_t)first.size()));
    EmulatorChip &late = bench.add(NCN5121_KIND); // Nachzügler: sein Telegramm wird zurückgestellt
    hostWriteTelegram(late, own);
    expectBytes(first, bench.trace(), "zurückgestellt");

    bench._line.setBusVoltage(false);
    bench._line.setBusVoltage(true);
    bench.drain();
    bench.clearStreams();
    bench._line.clearRecords();

    TEST_ASSERT_TRUE(bench._line.injectTelegram(second.data(), (uint16_t)second.size()));
    bench.drain();
    expectBytes(concat({second, {NONE}}), bench.trace(), "danach");
    for (const Bytes &stream : bench._streams)
        expectBytes(second, stream, "danach");
}

// Ein Chip, der einzeln stromlos ist, hält die Linie nicht auf: beim Verteilen ausgenommen, und wird er stromlos,
// während die Linie auf ihn wartet, antwortet er sofort FFh.
void test_voltage_single_unpowered_chip_does_not_hold_the_line()
{
    LineBench &bench = startLineBench();
    EmulatorChip &a = bench.add(NCN5130_KIND);
    EmulatorChip &b = bench.add(TPUART2_KIND);
    Bytes first = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true);
    Bytes second = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 2);
    Bytes third = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 3);

    b.busVoltage(false);
    TEST_ASSERT_TRUE(bench._line.injectTelegram(first.data(), (uint16_t)first.size()));
    hostSend(a, {0x11});
    bench.drain();
    TEST_ASSERT_FALSE(bench._line.awaitingAcknowledge());
    expectBytes(concat({first, {ACK}}), bench.trace(), "ausgenommen");

    b.busVoltage(true);
    bench.drain();
    bench._line.clearRecords();
    TEST_ASSERT_TRUE(bench._line.injectTelegram(second.data(), (uint16_t)second.size()));
    hostRead(a); // A antwortet FFh
    TEST_ASSERT_TRUE(bench._line.awaitingAcknowledge()); // B hat noch nicht gelesen
    b.busVoltage(false);
    TEST_ASSERT_FALSE(bench._line.awaitingAcknowledge());
    expectBytes(concat({second, {NONE}}), bench.trace(), "sofort");
    TEST_ASSERT_TRUE(bench._line.injectTelegram(third.data(), (uint16_t)third.size()));
    bench.drain();
    expectBytes(concat({second, {NONE}, third, {NONE}}), bench.trace(), "danach");
    TEST_ASSERT_FALSE(bench._line.awaitingAcknowledge());
}

// Review Task 6, I1: zwei Emulatoren, A sendet, B wird zwischen Empfang und Lesen einzeln stromlos. Seine Antwort ist
// FFh, die Linie schließt sofort ab, A wiederholt (keiner quittiert, B ist ausgenommen) und bekommt ein negatives
// L_Data.con - kein Warten auf den Wachhund des Treibers. Bekommt B die Spannung zurück, bevor ein neues Telegramm
// kam, ist die Linie frei: der Testteilnehmer speist ein, und B sendet normal.
void test_voltage_unpowered_while_awaited_frees_the_line()
{
    LineBench &bench = startLineBench();
    EmulatorChip &a = bench.add(NCN5130_KIND);
    EmulatorChip &b = bench.add(TPUART2_KIND);
    Bytes t1 = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
    Bytes t2 = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true, 2);
    Bytes t3 = standardTelegram(ADDRESS_B, GROUP_ADDRESS, true, 3);

    hostWriteTelegram(a, t1);
    expectBytes(t1, hostRead(a), "Echo");
    TEST_ASSERT_TRUE(bench._line.awaitingAcknowledge()); // B hat nicht gelesen

    b.busVoltage(false);
    TEST_ASSERT_FALSE(bench._line.awaitingAcknowledge());
    expectBytes(concat({repeated(t1), repeated(t1), repeated(t1), {CON_NEGATIVE}}), hostRead(a), "A");
    expectBytes(concat({t1, {NONE}, repeated(t1), {NONE}, repeated(t1), {NONE}, repeated(t1), {NONE}}), bench.trace(),
                "Linie");

    b.busVoltage(true);
    expectBytes({U_RESET_IND}, hostRead(b), "B zurück");
    TEST_ASSERT_FALSE(bench._line.awaitingAcknowledge());
    bench._line.clearRecords();
    TEST_ASSERT_TRUE(bench._line.injectTelegram(t2.data(), (uint16_t)t2.size()));
    bench.drain();
    expectBytes(concat({t2, {NONE}}), bench.trace(), "eingespeist");

    bench.clearStreams();
    bench._line.clearRecords();
    bench._line.setTestAcknowledge(ACK);
    hostWriteTelegram(b, t3);
    bench.drain();
    expectBytes(concat({t3, {ACK}}), bench.trace(), "B sendet");
    expectBytes(concat({t3, {CON_POSITIVE}}), bench._streams[1], "B");
}

// Review Task 6, I2: ein Chip, der während eines laufenden Telegramms die Spannung zurückbekommt, gehört nicht dazu -
// wie ein Nachzügler. Sein Telegramm wird zurückgestellt und nach der Quittung verteilt, die fremde Quittung erreicht
// ihn nicht; sein L_Data.con ist das seines eigenen Telegramms. Zwei Wege: (1) beim Verteilen stromlos, (2) erst
// ausstehend, dann stromlos (Antwort FFh), dann zurück.
void test_voltage_repowered_chip_does_not_take_the_foreign_acknowledge()
{
    for (int path = 1; path <= 2; path++)
    {
        const char *name = path == 1 ? "beim Verteilen stromlos" : "erst ausstehend";
        LineBench &bench = startLineBench();
        EmulatorChip &a = bench.add(NCN5130_KIND);
        EmulatorChip &b = bench.add(TPUART2_KIND);
        Bytes t1 = standardTelegram(ADDRESS_TEST, ADDRESS_NOBODY, false);
        Bytes own = standardTelegram(ADDRESS_B, GROUP_ADDRESS, true, 4);
        bench._line.setTestAcknowledge(ACK);

        if (path == 1) b.busVoltage(false);
        TEST_ASSERT_TRUE_MESSAGE(bench._line.injectTelegram(t1.data(), (uint16_t)t1.size()), name);
        hostSend(a, {0x11}); // A quittiert t1
        if (path == 2) b.busVoltage(false);
        TEST_ASSERT_TRUE_MESSAGE(bench._line.awaitingAcknowledge(), name); // A hat noch nicht gelesen

        b.busVoltage(true);
        expectBytes({U_RESET_IND}, hostRead(b), name);
        hostWriteTelegram(b, own);
        expectBytes(own, hostRead(b), name); // Echo; zurückgestellt, die Linie wartet weiter auf A
        expectBytes(t1, bench.trace(), name);

        bench.drain(); // A liest t1 zu Ende und quittiert, danach kommt Bs Telegramm
        expectBytes({CON_POSITIVE}, bench._streams[1], name);
        expectBytes(concat({t1, {ACK}, own, {ACK}}), bench.trace(), name);
        expectBytes(concat({t1, own}), bench._streams[0], name);
    }
}

// Review Task 6, M1: das zurückgestellte Telegramm eines Nachzüglers, der danach stromlos wird, kommt nicht mehr auf die
// Linie - ein stromloser Chip legt nichts auf den Bus.
void test_voltage_unpowered_sender_loses_its_deferred_telegram()
{
    LineBench &bench = startLineBench();
    bench.add(NCN5130_KIND);
    bench.add(TPUART2_KIND);
    Bytes first = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true);
    Bytes own = standardTelegram(ADDRESS_C, GROUP_ADDRESS, true, 4);

    TEST_ASSERT_TRUE(bench._line.injectTelegram(first.data(), (uint16_t)first.size()));
    EmulatorChip &late = bench.add(NCN5121_KIND);
    hostWriteTelegram(late, own); // zurückgestellt
    late.busVoltage(false);
    bench.drain();
    TEST_ASSERT_FALSE(bench._line.awaitingAcknowledge());
    expectBytes(concat({first, {NONE}}), bench.trace(), "Linie");
    expectBytes(first, bench._streams[0], "A");
    expectBytes(first, bench._streams[1], "B");
}

// Abschlussreview, I1: ein NCN im Stop-Modus empfängt nichts, merkt sich aber, dass die Linie belegt ist (SYNC wartet
// nach U_ExitStopMode.req auf 40 Bitzeiten Ruhe, NCN5130 S. 30/31). A hat das eingespeiste Telegramm noch nicht
// gelesen, B verlässt den Stop-Modus und schreibt ein eigenes: es geht erst nach der Quittung der Linie hinaus. B
// bekommt die Quittung von A nicht als seine eigene - sein L_Data.con kommt erst, nachdem sein Telegramm auf der Linie
// war.
void test_voltage_stop_mode_keeps_the_line_busy()
{
    LineBench &bench = startLineBench();
    EmulatorChip &a = bench.add(NCN5130_KIND);
    EmulatorChip &b = bench.add(NCN5130_KIND);
    Bytes first = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true);
    Bytes own = standardTelegram(ADDRESS_B, GROUP_ADDRESS, true, 4);
    bench._line.setTestAcknowledge(ACK);

    hostSend(b, {U_STOP_MODE_REQ});
    expectBytes({U_STOP_MODE_IND}, hostRead(b), "Stop");
    TEST_ASSERT_TRUE(bench._line.injectTelegram(first.data(), (uint16_t)first.size()));
    hostSend(a, {0x11}); // A quittiert, hat aber noch nicht gelesen
    TEST_ASSERT_TRUE(bench._line.awaitingAcknowledge());
    TEST_ASSERT_EQUAL_UINT32(0, b.hostAvailable()); // B hat im Stop-Modus nichts empfangen

    hostSend(b, {U_EXIT_STOP_MODE_REQ});
    expectBytes({U_RESET_IND}, hostRead(b), "Stop verlassen");
    hostWriteTelegram(b, own);
    TEST_ASSERT_EQUAL_UINT32(0, b.hostAvailable()); // kein Echo: die Linie ist belegt, B wartet
    expectBytes(first, bench.trace(), "wartet");

    hostRead(a, first.size()); // A liest zu Ende und quittiert, danach geht Bs Telegramm hinaus
    expectBytes(concat({first, {ACK}, own}), bench.trace(), "danach");
    expectBytes(own, hostRead(b), "Echo"); // noch kein L_Data.con - A hat das eigene noch nicht gelesen

    expectBytes(own, hostRead(a), "A");
    expectBytes({CON_POSITIVE}, hostRead(b), "B");
    expectBytes(concat({first, {ACK}, own, {ACK}}), bench.trace(), "Linie");
}

// Abschlussreview, I2 (Sender): A sendet, B hat noch nicht gelesen. A wird einzeln aus- und wieder eingeschaltet und
// hat sein Telegramm damit vergessen; sein nächstes kommt, während die Linie noch auf B wartet. Die Quittung des alten
// darf das neue nicht bestätigen: das neue wird zurückgestellt und nach der Zustellung verteilt, sein L_Data.con kommt
// erst mit seiner eigenen Quittung.
void test_voltage_power_cycled_sender_does_not_take_the_old_acknowledge()
{
    LineBench &bench = startLineBench();
    EmulatorChip &a = bench.add(NCN5130_KIND);
    EmulatorChip &b = bench.add(TPUART2_KIND);
    Bytes first = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
    Bytes second = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 2);
    bench._line.setTestAcknowledge(ACK);

    hostWriteTelegram(a, first);
    expectBytes(first, hostRead(a), "Echo");
    TEST_ASSERT_TRUE(bench._line.awaitingAcknowledge()); // B hat nicht gelesen

    a.busVoltage(false);
    a.busVoltage(true);
    expectBytes({U_RESET_IND}, hostRead(a), "A zurück");
    hostWriteTelegram(a, second);
    expectBytes(second, hostRead(a), "Echo neu"); // zurückgestellt, die Linie wartet weiter auf B
    expectBytes(first, bench.trace(), "wartet");

    hostRead(b, first.size()); // B liest das alte zu Ende: seine Quittung erreicht A nicht, das neue geht hinaus
    TEST_ASSERT_EQUAL_UINT32(0, a.hostAvailable());
    expectBytes(concat({first, {ACK}, second}), bench.trace(), "danach");

    expectBytes(second, hostRead(b), "B");
    expectBytes({CON_POSITIVE}, hostRead(a), "A");
    expectBytes(concat({first, {ACK}, second, {ACK}}), bench.trace(), "Linie");
}

// Abschlussreview, I2 (Nachzügler, die frühere "Restkante"): das Telegramm eines Nachzüglers ist zurückgestellt, er
// vergisst es vor dem Ende des laufenden Telegramms. Das vergessene kommt nicht auf die Linie, und keine Quittung
// bestätigt etwas, das nicht auf der Linie war. Drei Wege: (1) aus- und wieder eingeschaltet, schreibt ein neues - es
// tritt an die Stelle des vergessenen, sein L_Data.con ist das des neuen; (2) aus- und wieder eingeschaltet, schreibt
// nichts; (3) U_Reset.req, schreibt nichts. In (2) und (3) ist die Linie für ihn danach frei, ein neues geht sofort
// hinaus.
void test_voltage_late_joiner_forgets_its_deferred_telegram()
{
    for (int path = 1; path <= 3; path++)
    {
        const char *name = path == 1 ? "neues Telegramm" : (path == 2 ? "ausgeschaltet" : "Reset");
        LineBench &bench = startLineBench();
        EmulatorChip &a = bench.add(NCN5130_KIND);
        bench.add(TPUART2_KIND);
        Bytes running = standardTelegram(ADDRESS_TEST, GROUP_ADDRESS, true);
        Bytes forgotten = standardTelegram(ADDRESS_C, GROUP_ADDRESS, true, 3);
        Bytes fresh = standardTelegram(ADDRESS_C, GROUP_ADDRESS, true, 4);
        bench._line.setTestAcknowledge(ACK);

        TEST_ASSERT_TRUE_MESSAGE(bench._line.injectTelegram(running.data(), (uint16_t)running.size()), name);
        hostSend(a, {0x11}); // A quittiert das laufende
        EmulatorChip &late = bench.add(NCN5121_KIND);
        hostWriteTelegram(late, forgotten);
        expectBytes(forgotten, hostRead(late), name); // Echo, zurückgestellt

        if (path == 3)
        {
            hostSend(late, {U_RESET_REQ});
        }
        else
        {
            late.busVoltage(false);
            late.busVoltage(true);
        }
        expectBytes({U_RESET_IND}, hostRead(late), name);

        if (path == 1)
        {
            hostWriteTelegram(late, fresh);
            expectBytes(fresh, hostRead(late), name); // Echo, an der Stelle des vergessenen zurückgestellt
            expectBytes(running, bench.trace(), name);
            bench.drain();
        }
        else
        {
            bench.drain();
            expectBytes(concat({running, {ACK}}), bench.trace(), name);
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, bench._streams[2].size(), name);

            hostWriteTelegram(late, fresh); // die Linie ist für ihn frei
            expectBytes(fresh, hostRead(late), name); // Echo
            expectBytes(concat({running, {ACK}, fresh}), bench.trace(), name);
            bench.drain();
        }

        expectBytes({CON_POSITIVE}, bench._streams[2], name);
        expectBytes(concat({running, {ACK}, fresh, {ACK}}), bench.trace(), name);
        expectBytes(concat({running, fresh}), bench._streams[0], name);
        expectBytes(concat({running, fresh}), bench._streams[1], name);
    }
}

// ---------------------------------------------------------------------------------------------------
// Ebene 1: echte DataLinkLayer
// ---------------------------------------------------------------------------------------------------

// F28 / F29: Busspannung aus -> am UART Stille (der Treiber liest kein Byte mehr), nach TPUART_CONNECTION_TIMEOUT_MS
// meldet er den Verbindungsverlust (Disconnected, Zähler, Meldung). Spannung an -> U_Reset.ind -> er verbindet sich neu
// und setzt die Konfiguration wieder ab: Adresse und Wiederholungszähler stehen im Chip, und ein Telegramm geht durch.
void test_voltage_driver_loses_and_regains_the_connection()
{
#ifdef ARDUINO
    TEST_IGNORE_MESSAGE("auf Hardware deckt I49 dieselbe Frist ab");
#endif
    for (const Kind *kind : {&NCN5130_KIND})
    {
        LineRig &rig = startRig();
        Node &node = rig.add(*kind, ADDRESS_A);
        rig.connectAll();
        rig.setRepetitions(node, 2, 1);
        rig._line.setTestAcknowledge(ACK);

        rig._line.setBusVoltage(false);
        uint32_t rxBytes = node._dll.getStatistics().getRxBytes();
        rig.waitFor([&node]() { return node._dll.bcuState() == BcuState::Disconnected; }, kind->_name, LOSS_LIMIT_MS);
        rig.waitFor([&node]() { return node._dll.getStatistics().getConnectionLosses() == 1; }, kind->_name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(rxBytes, node._dll.getStatistics().getRxBytes(), kind->_name);
        TEST_ASSERT_TRUE_MESSAGE(node.hasError("BCU disconnected"), kind->_name);
        node._errors.clear();

        rig._line.setBusVoltage(true);
        rig.waitFor(
            [&node]() {
                return node._dll.bcuState() == BcuState::Connected && node._chip->ownAddress() == ADDRESS_A &&
                       node._chip->nackRepetitions() == 2 && node._chip->busyRepetitions() == 1;
            },
            kind->_name, RECONNECT_LIMIT_MS);
        std::vector<BcuState> states = {BcuState::Uninitialized, BcuState::Searching};
        if (!kind->_siemens) states.push_back(BcuState::Identifying);
        states.insert(states.end(), {BcuState::Connected, BcuState::Disconnected, BcuState::Connected});
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(states.size(), node._states.size(), kind->_name);
        for (size_t i = 0; i < states.size(); i++)
            TEST_ASSERT_EQUAL_INT_MESSAGE((int)states[i], (int)node._states[i], kind->_name);

        rig.sendAndConfirm(node, standardTelegram(ADDRESS_A, GROUP_ADDRESS, true), kind->_name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, node.lastConfirmation(), kind->_name);
        expectNoErrors(node);
        stopRig();
    }
}

// F30: Senden ohne Busspannung. Der stromlose Chip verwirft die Bytes des Treibers - kein Echo, kein L_Data.con, nichts
// auf der Linie. Die Warteschlange hängt nicht: der Wachhund des Treibers (TPUART_TX_CONFIRM_TIMEOUT_MS) schickt
// U_Reset.req ins Leere, und mit der Rückkehr der Spannung startet das U_Reset.ind des Chips das Telegramm von vorn - es
// steht genau einmal auf der Linie, wird positiv bestätigt, und das nächste geht normal hinaus.
void test_voltage_driver_send_without_voltage_does_not_hang()
{
    for (const Kind *kind : {&NCN5130_KIND})
    {
        LineRig &rig = startRig();
        Node &sender = rig.add(*kind, ADDRESS_A);
        Node &receiver = rig.add(TPUART2_KIND, ADDRESS_B);
        receiver._group = GROUP_ADDRESS;
        rig.connectAll();

        rig._line.setBusVoltage(false);
        Bytes telegram = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
        TEST_ASSERT_TRUE_MESSAGE(sender.send(telegram), kind->_name);
        rig.waitFor([&sender]() { return sender._dll.getStatistics().getTxConfirmTimeouts() == 1; }, kind->_name,
                    TPUART_TX_CONFIRM_TIMEOUT_MS + 500);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, sender._dll.getStatistics().getTxFrames(), kind->_name); // geschrieben
        TEST_ASSERT_TRUE_MESSAGE(rig.telegrams().empty(), kind->_name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(0, sender.confirmations(), kind->_name);
        TEST_ASSERT_TRUE_MESSAGE(sender._dll.isConnected(), kind->_name); // die Frist für den Verlust ist noch nicht um

        rig._line.setBusVoltage(true);
        rig.waitFor([&]() { return sender.confirmations() == 1 && !rig._line.awaitingAcknowledge(); }, kind->_name, 500);
        rig.pump(2);
        expectSends(rig, telegram, 1, kind->_name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, sender.lastConfirmation(), kind->_name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, receiver._frames.size(), kind->_name);
        expectFrame(receiver._frames[0], telegram, kind->_name);

        rig._line.clearRecords();
        rig.sendAndConfirm(sender, standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 2), kind->_name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(CONFIRMED, sender.lastConfirmation(), kind->_name);
        stopRig();
    }
}

// I49: die Busspannung fällt, während einer sendet (sein Telegramm ist auf der Linie, ein Empfänger hat es noch nicht
// gelesen). Alle Treiber verlieren die Verbindung und verbinden sich neu, jeder mit der Folge Connected -> Disconnected
// -> Connected und seiner Konfiguration im Chip. Der Systemzustand (U_SystemStat.ind der NCN) zeigt dabei nie POWER-UP
// oder SYNC: ein stromloser Chip antwortet nicht, und der zurückgekehrte meldet sofort NORMAL (bewusste Abweichung von
// Tabelle 11, docs/agents/Emulator.md) - die Übergänge, die ein Treiber sieht, sind die von bcuState().
// Das abgebrochene Telegramm sendet der Treiber nach dem Reset von vorn, wieder mit R = 1 - wer den ersten Versuch schon
// gelesen hatte, bekommt es also zweimal, und der Wiederholungsfilter greift nicht (KNX-gerecht: der Sender hat keine
// Bestätigung bekommen; festgehaltenes Treiberverhalten).
void test_voltage_drops_while_sending_all_reconnect()
{
    LineRig &rig = startRig();
    Node &sender = rig.add(NCN5130_KIND, ADDRESS_A);
    Node &held = rig.add(TPUART2_KIND, ADDRESS_B);
    Node &reader = rig.add(NCN5120_KIND, ADDRESS_C);
    Node &other = rig.add(TPUART2PLUS_KIND, ADDRESS_D);
    for (Node *node : {&held, &reader, &other})
        node->_group = GROUP_ADDRESS;
    rig.connectAll();

    Bytes telegram = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
    held._held = true;
    TEST_ASSERT_TRUE(sender.send(telegram));
    rig.waitFor([&]() { return rig.telegrams().size() == 1 && reader._frames.size() == 1; }, "auf der Linie");
    TEST_ASSERT_TRUE(rig._line.awaitingAcknowledge());

    rig._line.setBusVoltage(false);
    held._held = false;
    rig.waitFor(
        [&rig]() {
            for (auto &node : rig._nodes)
                if (node->_dll.bcuState() != BcuState::Disconnected) return false;
            return true;
        },
        "alle Disconnected", LOSS_LIMIT_MS);
    TEST_ASSERT_EQUAL_UINT32(0, sender.confirmations());

    rig._line.setBusVoltage(true);
    rig.waitFor([&rig]() { return rig.allConnected(); }, "alle wieder verbunden", RECONNECT_LIMIT_MS);
    rig.waitFor([&]() { return sender.confirmations() == 1 && !rig._line.awaitingAcknowledge(); }, "neu gesendet", 500);
    rig.pump(2);
    TEST_ASSERT_EQUAL_HEX8(CONFIRMED, sender.lastConfirmation());

    for (auto &node : rig._nodes)
    {
        const char *name = node->_kind._name;
        std::vector<BcuState> tail(node->_states.end() - 3, node->_states.end());
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)BcuState::Connected, (int)tail[0], name);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)BcuState::Disconnected, (int)tail[1], name);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)BcuState::Connected, (int)tail[2], name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, node->_dll.getStatistics().getConnectionLosses(), name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(node->_dll.ownAddress(), node->_chip->ownAddress(), name);
        node->_errors.clear();
    }

    TEST_ASSERT_EQUAL_UINT32(1, held._frames.size()); // seine ungelesenen Bytes gingen mit der Spannung
    expectFrame(held._frames[0], telegram, "held");
    TEST_ASSERT_EQUAL_UINT32(2, reader._frames.size());
    for (const ReceivedFrame &frame : reader._frames)
    {
        expectFrame(frame, telegram, "reader");
        TEST_ASSERT_FALSE(frame._flags & TP_FRAME_FLAG_FILTERED);
    }
    stopRig();
}

// Review Task 6, I1 mit zwei Treibern: A sendet, B liest nicht (Hauptschleife steht) und wird dabei einzeln stromlos.
// Die Linie wartet nicht auf ihn: A bekommt sein negatives L_Data.con aus den Wiederholungen, nicht über den Wachhund
// (kein TX-Timeout). B meldet sich nach der Rückkehr mit U_Reset.ind, sein Treiber verbindet sich neu, und das nächste
// Telegramm geht normal durch.
void test_voltage_driver_unpowered_receiver_does_not_stall_the_sender()
{
    LineRig &rig = startRig();
    Node &sender = rig.add(NCN5130_KIND, ADDRESS_A);
    Node &receiver = rig.add(TPUART2_KIND, ADDRESS_B);
    receiver._group = GROUP_ADDRESS;
    rig.connectAll();

    Bytes telegram = standardTelegram(ADDRESS_A, GROUP_ADDRESS, true);
    receiver._held = true;
    TEST_ASSERT_TRUE(sender.send(telegram));
    rig.waitFor([&rig]() { return rig.telegrams().size() == 1; }, "auf der Linie");
    TEST_ASSERT_TRUE(rig._line.awaitingAcknowledge());

    receiver._chip->busVoltage(false);
    TEST_ASSERT_FALSE(rig._line.awaitingAcknowledge());
    receiver._chip->busVoltage(true);
    receiver._held = false;
    rig.waitFor([&sender]() { return sender.confirmations() == 1; }, "bestätigt", TPUART_TX_CONFIRM_TIMEOUT_MS / 2);
    TEST_ASSERT_EQUAL_HEX8(NEGATIVE, sender.lastConfirmation());
    TEST_ASSERT_EQUAL_UINT32(0, sender._dll.getStatistics().getTxConfirmTimeouts());
    expectNoErrors(sender);

    rig.waitFor([&rig]() { return rig.allConnected(); }, "B verbunden", RECONNECT_LIMIT_MS);
    receiver._errors.clear();
    rig._line.clearRecords();
    rig.sendAndConfirm(sender, standardTelegram(ADDRESS_A, GROUP_ADDRESS, true, 2), "danach");
    TEST_ASSERT_EQUAL_HEX8(CONFIRMED, sender.lastConfirmation());
    stopRig();
}

// I55: der Chip verstummt (Testhaken): der Treiber bekommt keine Antwort mehr auf seine Statusabfrage und meldet nach
// TPUART_CONNECTION_TIMEOUT_MS den Verbindungsverlust. Spricht der Chip wieder, verbindet er sich neu (sein U_Reset.req
// setzt den Chip zurück) und setzt die Adresse wieder.
void test_voltage_muted_chip_reports_connection_loss()
{
#ifdef ARDUINO
    TEST_IGNORE_MESSAGE("auf Hardware deckt I49 dieselbe Frist ab");
#endif
    for (const Kind *kind : SLOW_KINDS)
    {
        LineRig &rig = startRig();
        Node &node = rig.add(*kind, ADDRESS_A);
        rig.connectAll();

        node._chip->setMute(true);
        rig.waitFor([&node]() { return node._dll.bcuState() == BcuState::Disconnected; }, kind->_name, LOSS_LIMIT_MS);
        rig.waitFor([&node]() { return node._dll.getStatistics().getConnectionLosses() == 1; }, kind->_name);
        TEST_ASSERT_TRUE_MESSAGE(node.hasError("BCU disconnected"), kind->_name);
        node._errors.clear();

        node._chip->setMute(false);
        rig.waitFor([&rig]() { return rig.allConnected(); }, kind->_name, RECONNECT_LIMIT_MS);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(ADDRESS_A, node._chip->ownAddress(), kind->_name);
        expectNoErrors(node);
        stopRig();
    }
}

// L59: NCN im Stop-Modus, auf der Linie läuft Verkehr - beim Host kommt nichts an (Tabelle 10: KNX Rx aus), der Chip
// antwortet der Linie FFh. Nach dem Verlassen kommt U_Reset.ind, und der Treiber setzt die Konfiguration neu ab: die
// Wiederholungszähler, die der Test im Stop-Modus hinter seinem Rücken auf 0/0 gestellt hat, stehen danach wieder auf
// seinen Werten. Danach empfängt der Chip wieder.
void test_voltage_ncn_stop_mode_with_traffic()
{
    for (const Kind &kind : {NCN5120_KIND, NCN5121_KIND, NCN5130_KIND})
    {
        LineRig &rig = startRig();
        Node &ncn = rig.add(kind, ADDRESS_A);
        Node &sender = rig.add(TPUART2_KIND, ADDRESS_B);
        ncn._group = GROUP_ADDRESS;
        rig.connectAll();
        rig.setRepetitions(ncn, 2, 1);
        rig.setRepetitions(sender, 0, 0);

        // Der Treiber schickt U_StopMode.req und U_State.req; fertig ist er, wenn beide Antworten da sind.
        const Statistics &stats = ncn._dll.getStatistics();
        uint32_t txControl = stats.getTxControlBytes();
        uint32_t rxControl = stats.getRxControlBytes();
        TEST_ASSERT_TRUE_MESSAGE(ncn._dll.stopMode(true), kind._name);
        rig.waitFor(
            [&]() {
                return ncn._chip->stopMode() && stats.getTxControlBytes() >= txControl + 2 &&
                       stats.getRxControlBytes() >= rxControl + 2;
            },
            kind._name);

        uint32_t frameBytes = ncn._dll.getStatistics().getRxFrameBytes();
        rig._line.clearRecords();
        rig.sendAndConfirm(sender, standardTelegram(ADDRESS_B, GROUP_ADDRESS, true), kind._name);
        rig.sendAndConfirm(sender, standardTelegram(ADDRESS_B, ADDRESS_A, false, 2), kind._name);
        expectBytes({NONE, NONE}, rig.acknowledges(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(ncn._frames.empty(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(frameBytes, ncn._dll.getStatistics().getRxFrameBytes(), kind._name);

        hostSend(*ncn._chip, {0xF2, 0x00, 0x00, 0x00}); // im Stop angenommen (Tabelle 11)
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, ncn._chip->nackRepetitions(), kind._name);

        TEST_ASSERT_TRUE_MESSAGE(ncn._dll.stopMode(false), kind._name);
        rig.waitFor([&ncn]() { return !ncn._chip->stopMode() && ncn._chip->nackRepetitions() == 2 && ncn._chip->busyRepetitions() == 1; },
                    kind._name);

        rig._line.clearRecords();
        Bytes telegram = standardTelegram(ADDRESS_B, GROUP_ADDRESS, true, 3);
        rig.sendAndConfirm(sender, telegram, kind._name);
        expectBytes({ACK}, rig.acknowledges(), kind._name);
        TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, ncn._frames.size(), kind._name);
        expectFrame(ncn._frames[0], telegram, kind._name);
        expectNoErrors(ncn);
        stopRig();
    }
}

} // namespace

// Für tearDown() in test_main.cpp.
void releaseEmulatorVoltageRig()
{
    g_rig.reset();
    g_lineBench.reset();
    g_bench.reset();
}

void runEmulatorVoltageTests()
{
    RUN_TEST(test_voltage_unpowered_chip_is_silent);
    RUN_TEST(test_voltage_loss_aborts_send_and_window);
    RUN_TEST(test_voltage_return_leaves_stop_mode);
    RUN_TEST(test_voltage_line_switches_all_participants);
    RUN_TEST(test_voltage_line_drops_the_deferred_telegram);
    RUN_TEST(test_voltage_single_unpowered_chip_does_not_hold_the_line);
    RUN_TEST(test_voltage_unpowered_while_awaited_frees_the_line);
    RUN_TEST(test_voltage_repowered_chip_does_not_take_the_foreign_acknowledge);
    RUN_TEST(test_voltage_unpowered_sender_loses_its_deferred_telegram);
    RUN_TEST(test_voltage_stop_mode_keeps_the_line_busy);
    RUN_TEST(test_voltage_power_cycled_sender_does_not_take_the_old_acknowledge);
    RUN_TEST(test_voltage_late_joiner_forgets_its_deferred_telegram);
    RUN_TEST(test_voltage_driver_loses_and_regains_the_connection);
    RUN_TEST(test_voltage_driver_send_without_voltage_does_not_hang);
    RUN_TEST(test_voltage_drops_while_sending_all_reconnect);
    RUN_TEST(test_voltage_driver_unpowered_receiver_does_not_stall_the_sender);
    RUN_TEST(test_voltage_muted_chip_reports_connection_loss);
    RUN_TEST(test_voltage_ncn_stop_mode_with_traffic);
}
