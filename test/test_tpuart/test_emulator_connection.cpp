// TESTS DES DATALINKLAYER GEGEN DIE CHIP-EMULATOREN - Verbindungsaufbau und Konfiguration (Ebene 1, Teil A).
// Der Treiber ist hier die Gegenstelle des Emulators, nicht sein Maßstab: gebaut ist der Emulator nach dem
// Datenblatt (docs/agents/Emulator.md). Stimmen beide nicht überein, hält der Fall das tatsächliche Verhalten
// fest und sagt es im Kommentar. Geprüft wird über die Abfragefunktionen des Emulators, nicht über Interna des
// Treibers.
//
// Die Fälle laufen auch auf der Hardware (HW): ohne native-only-Aufrufe, die Zeit läuft dort in Echtzeit. Den
// provisorischen Wert 00h (NCN5120 Register 5, Adressen 4/6/7) nagelt kein Fall fest.
//
// Pro Fall genau ein DataLinkLayer, am Ende end(): der Timer hat nur einen Platz (TPUART_TIMER_MAX_CLIENTS = 1),
// und setUp() hält schon ein nicht begonnenes Fixture, das sich nicht einträgt.

#include <Arduino.h>
#include <unity.h>

#include <initializer_list>
#include <memory>
#include <stdio.h>
#include <string>
#include <vector>

#include "TPUart/DataLinkLayer.h"
#include "TPUart/Emulator/Ncn5120.h"
#include "TPUart/Emulator/Tpuart2.h"
#include "TPUart/Interface/Emulator.h"

using namespace TPUart;

namespace
{

using EmulatorChip = TPUart::Emulator::Abstract;
using Ncn = TPUart::Emulator::Ncn5120;
using Siemens = TPUart::Emulator::Tpuart2;

// Die fünf Chipvarianten, gegen die jede Schleife läuft.
struct Kind
{
    const char *_name;
    bool _siemens;
    Ncn::Variant _ncn;
    Siemens::Variant _siemensVariant;
    BcuType _type;     // womit begin() ihn richtig anspricht
    BcuChip _expected; // was bcuChip() meldet - TPUART2 und 2+ sind am Draht gleich (Emulator.md, Punkt 7)
};

const Kind KINDS[] = {
    {"NCN5120", false, Ncn::Variant::Ncn5120, Siemens::Variant::Tpuart2, BcuType::Ncn5120, BcuChip::Ncn5120},
    {"NCN5121", false, Ncn::Variant::Ncn5121, Siemens::Variant::Tpuart2, BcuType::Ncn5120, BcuChip::Ncn5121},
    {"NCN5130", false, Ncn::Variant::Ncn5130, Siemens::Variant::Tpuart2, BcuType::Ncn5120, BcuChip::Ncn5130},
    {"TPUART2", true, Ncn::Variant::Ncn5120, Siemens::Variant::Tpuart2, BcuType::Tpuart2, BcuChip::Tpuart2},
    {"TPUART2Plus", true, Ncn::Variant::Ncn5120, Siemens::Variant::Tpuart2Plus, BcuType::Tpuart2, BcuChip::Tpuart2},
};

std::unique_ptr<EmulatorChip> makeChip(const Kind &kind, uint32_t hostBaud)
{
    if (kind._siemens) return std::unique_ptr<EmulatorChip>(new Siemens(kind._siemensVariant, hostBaud));
    return std::unique_ptr<EmulatorChip>(new Ncn(kind._ncn, hostBaud));
}

// Chip, Interface und Treiber eines Falls. Jeder Fall ruft am Ende selbst end(); der Destruktor sichert es ab.
struct Rig
{
    const Kind &_kind;
    std::unique_ptr<EmulatorChip> _chip;
    Interface::Emulator _interface;
    DataLinkLayer _dll;
    std::vector<std::string> _errors;

    explicit Rig(const Kind &kind, uint32_t hostBaud = 19200)
        : _kind(kind), _chip(makeChip(kind, hostBaud)), _interface(*_chip), _dll(_interface)
    {
        // Kein laufender Timer, getickt wird nur aus pump() - wie in der Vorrichtung in test_main.cpp.
        Timer::instance().setInterval(0);
        _errors.reserve(16);
        _dll.registerMessage([this](const char *message, bool error) {
            if (error) _errors.push_back(message);
        });
    }

    ~Rig() { _dll.end(); }

    void pump(uint32_t ms)
    {
#ifdef ARDUINO
        uint32_t until = millis() + ms;
        while ((int32_t)(millis() - until) < 0)
        {
            _dll.tick();
            _dll.loop();
        }
#else
        constexpr uint32_t STEP_US = 50;

        for (uint32_t elapsed = 0; elapsed < ms * 1000; elapsed += STEP_US)
        {
            tpuartNativeClockUs() += STEP_US;
            _dll.tick();
            _dll.loop();
        }
#endif
    }

    // Pumpt Millisekunde für Millisekunde, bis die Bedingung gilt, höchstens limitMs. So bleibt jeder Fall so
    // kurz, wie der Vorgang eben dauert.
    template <typename Condition> bool pumpUntil(Condition condition, uint32_t limitMs)
    {
        for (uint32_t elapsed = 0; elapsed < limitMs; elapsed++)
        {
            if (condition()) return true;
            pump(1);
        }
        return condition();
    }

    // Verbunden und, bei den NCN, der Chip bestimmt (die Registerabfrage läuft erst nach dem Verbinden).
    bool connect(BcuType type, uint32_t limitMs = 400)
    {
        _dll.begin(type);
        return pumpUntil([this]() { return _dll.isConnected() && _dll.bcuChip() != BcuChip::Unknown; }, limitMs);
    }

    bool connect() { return connect(_kind._type); }

    // Wartet höchstens limitMs auf einen Zustand, der eintreten muss (Konfiguration, Stop-Modus ...). Scheitert
    // laut, wenn er ausbleibt. Das Limit ist großzügig gegen die Wirklichkeit (wenige ms), kostet aber nur im Fehlerfall.
    template <typename Condition> void waitFor(Condition condition, const char *message, uint32_t limitMs = 100)
    {
        TEST_ASSERT_TRUE_MESSAGE(pumpUntil(condition, limitMs), message);
    }

    // Die Konfiguration steht im Chip (Adresse, Zähler, Auto-Quittung).
    void waitConfigured(uint16_t address, uint8_t nack, uint8_t busy)
    {
        waitFor(
            [this, address, nack, busy]() {
                return _chip->ownAddress() == address && _chip->nackRepetitions() == nack &&
                       _chip->busyRepetitions() == busy && _chip->autoAcknowledge();
            },
            _kind._name);
    }

    // NUR dort, wo es nichts zu beobachten gibt (der Chip antwortet nicht oder lehnt ab): ein paar Takte, damit eine
    // abgesetzte Steuersequenz sicher beim Chip angekommen und ausgewertet ist. Mehr als ein Byte je Takt wandert
    // nie, die längste Sequenz hat vier.
    void settle() { pump(8); }
};

// Direkt am Treiber vorbei an den Chip geschrieben - verstellt dessen Zustand, ohne dass der Treiber es weiß.
// Der Rig lebt auf dem Heap, nicht auf dem Stack: schlägt eine Prüfung fehl, springt Unity per longjmp aus dem
// Fall und überspringt jeden Destruktor. Der Rig bliebe im Timer eingetragen und risse die folgenden Fälle mit
// (der Timer hat nur einen Platz). tearDown() in test_main.cpp ruft deshalb
// releaseEmulatorConnectionRig() auf.
std::unique_ptr<Rig> g_rig;

Rig &startRig(const Kind &kind, uint32_t hostBaud = 19200)
{
    g_rig.reset();
    g_rig.reset(new Rig(kind, hostBaud));
    return *g_rig;
}

void stopRig()
{
    g_rig.reset();
}

void chipSend(EmulatorChip &chip, std::initializer_list<uint8_t> bytes)
{
    for (uint8_t value : bytes)
        chip.hostWrite(value);
}

void expectNoErrors(const Rig &rig)
{
    if (!rig._errors.empty()) TEST_FAIL_MESSAGE(rig._errors.front().c_str());
}

// Ein Chip, an dem nichts verstellt ist: Reset-Zustand.
void expectResetState(const Rig &rig, const char *name)
{
    TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, rig._chip->ownAddress(), name);
    TEST_ASSERT_FALSE_MESSAGE(rig._chip->autoAcknowledge(), name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, rig._chip->nackRepetitions(), name);
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, rig._chip->busyRepetitions(), name);
    TEST_ASSERT_FALSE_MESSAGE(rig._chip->busyMode(), name);
    TEST_ASSERT_FALSE_MESSAGE(rig._chip->busMonitor(), name);
    TEST_ASSERT_FALSE_MESSAGE(rig._chip->stopMode(), name);
}

// ---------------------------------------------------------------------------------------------------
// A1 - begin() erkennt alle fünf Varianten (L66: Schleife über die Varianten)
// ---------------------------------------------------------------------------------------------------

// TPUART2 und 2+ sind am Draht nicht zu unterscheiden (ProductID gleich) - hier zählt nur, dass die Verbindung
// steht und bcuChip() Tpuart2 meldet.
void test_connection_detects_every_variant()
{
    for (const Kind &kind : KINDS)
    {
        Rig &rig = startRig(kind);
        TEST_ASSERT_TRUE_MESSAGE(rig.connect(), kind._name);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)kind._expected, (int)rig._dll.bcuChip(), kind._name);
        expectNoErrors(rig);
        stopRig();
    }
}

// Ein NCN auf 38400 gestrappt: die Suche probiert 19200, scheitert (der Chip schweigt) und findet ihn danach.
void test_connection_finds_ncn_strapped_to_38400()
{
    Rig &rig = startRig(KINDS[2], 38400);
    TEST_ASSERT_TRUE(rig.connect(BcuType::Ncn5120, 600));
    TEST_ASSERT_EQUAL_INT((int)BcuChip::Ncn5130, (int)rig._dll.bcuChip());
    expectNoErrors(rig);
    stopRig();
}

// ---------------------------------------------------------------------------------------------------
// A2 - die Konfiguration kommt im Chip an (L66)
// ---------------------------------------------------------------------------------------------------

void test_connection_configuration_reaches_the_chip()
{
    for (const Kind &kind : KINDS)
    {
        Rig &rig = startRig(kind);
        TEST_ASSERT_TRUE_MESSAGE(rig.connect(), kind._name);
        expectResetState(rig, kind._name);

        TEST_ASSERT_TRUE_MESSAGE(rig._dll.setOwnAddress(0x1234), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.setRepetitions(2, 5), kind._name);
        rig.waitConfigured(0x1234, 2, 5);

        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1234, rig._chip->ownAddress(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(2, rig._chip->nackRepetitions(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(5, rig._chip->busyRepetitions(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._chip->autoAcknowledge(), kind._name);

        // Beim NCN meldet der Chip die Auto-Quittung mit U_Configure.ind zurück, beim Siemens nimmt der Treiber
        // sie nach dem Absetzen der Adresse an. Beide Wege enden gleich.
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.isAutoAcknowledge(), kind._name);
        expectNoErrors(rig);
        stopRig();
    }
}

// Die Adresse vor begin() gesetzt: sie geht ab, sobald die Verbindung steht.
void test_connection_configuration_before_begin_is_applied_on_connect()
{
    for (const Kind &kind : KINDS)
    {
        Rig &rig = startRig(kind);
        rig._dll.setOwnAddress(0x1101);
        rig._dll.setRepetitions(1, 4);
        TEST_ASSERT_TRUE_MESSAGE(rig.connect(), kind._name);
        rig.waitConfigured(0x1101, 1, 4);

        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1101, rig._chip->ownAddress(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(1, rig._chip->nackRepetitions(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(4, rig._chip->busyRepetitions(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._chip->autoAcknowledge(), kind._name);
        expectNoErrors(rig);
        stopRig();
    }
}

// ---------------------------------------------------------------------------------------------------
// A3 - NCN5120: ACR1 und RevID gibt es nicht
// ---------------------------------------------------------------------------------------------------

// Der 5120 hat kein RevID-Register; was er auf die Abfrage liefert, steht nicht fest (Emulator.md, Punkt 2) und
// wird hier nicht festgenagelt. Festgehalten ist nur: der Treiber kommt damit zurecht - Verbindung steht, der
// Chip ist als 5120 erkannt, die Revision bleibt leer, und das nächste Byte geht nicht verloren (die
// Konfiguration kommt danach an).
void test_connection_ncn5120_without_revision_register()
{
    Rig &rig = startRig(KINDS[0]);
    rig._dll.setOwnAddress(0x1234);
    TEST_ASSERT_TRUE(rig.connect());
    rig.waitFor([&rig]() { return rig._chip->ownAddress() == 0x1234; }, "Adresse");

    TEST_ASSERT_TRUE(rig._dll.isConnected());
    TEST_ASSERT_EQUAL_INT((int)BcuChip::Ncn5120, (int)rig._dll.bcuChip());
    TEST_ASSERT_EQUAL_UINT8(0, rig._dll.ncnRevision());
    TEST_ASSERT_EQUAL_HEX16(0x1234, rig._chip->ownAddress());
    expectNoErrors(rig);
    stopRig();
}

// ---------------------------------------------------------------------------------------------------
// A4 - requestState(), Systemzustand, stopMode()
// ---------------------------------------------------------------------------------------------------

void test_connection_request_state_and_system_state()
{
    for (const Kind &kind : KINDS)
    {
        Rig &rig = startRig(kind);
        TEST_ASSERT_TRUE_MESSAGE(rig.connect(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.requestState(), kind._name);
        if (kind._siemens)
            rig.settle(); // der Siemens kennt kein U_SystemStat und antwortet nur mit U_State.ind: nichts zu beobachten
        else
            rig.waitFor(
                [&rig]() { return rig._dll.getSystemState().isValid() && rig._dll.getSystemState().normalMode(); }, kind._name);

        // Nur die NCN kennen U_SystemStat; beim Siemens bleibt der Systemzustand ungültig.
        if (kind._siemens)
        {
            TEST_ASSERT_FALSE_MESSAGE(rig._dll.getSystemState().isValid(), kind._name);
        }
        else
        {
            TEST_ASSERT_TRUE_MESSAGE(rig._dll.getSystemState().isValid(), kind._name);
            TEST_ASSERT_TRUE_MESSAGE(rig._dll.getSystemState().normalMode(), kind._name);
        }

        TEST_ASSERT_TRUE_MESSAGE(rig._dll.isConnected(), kind._name);
        expectNoErrors(rig); // U_State.ind ohne Fehlerbits ist keine Fehlermeldung
        stopRig();
    }
}

void test_connection_stop_mode_on_ncn()
{
    for (const Kind &kind : KINDS)
    {
        if (kind._siemens) continue;

        Rig &rig = startRig(kind);
        rig._dll.setOwnAddress(0x1234);
        TEST_ASSERT_TRUE_MESSAGE(rig.connect(), kind._name);
        rig.waitFor([&rig]() { return rig._chip->ownAddress() == 0x1234; }, kind._name);

        TEST_ASSERT_TRUE_MESSAGE(rig._dll.stopMode(true), kind._name);
        rig.waitFor([&rig]() { return rig._chip->stopMode() && rig._dll.getSystemState().stopMode(); }, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._chip->stopMode(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.getSystemState().stopMode(), kind._name);

        // Heraus: der Chip meldet U_Reset.ind, der Treiber konfiguriert neu.
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.stopMode(false), kind._name);
        rig.waitFor(
            [&rig]() {
                return !rig._chip->stopMode() && rig._dll.getSystemState().normalMode() && rig._chip->ownAddress() == 0x1234;
            },
            kind._name);
        TEST_ASSERT_FALSE_MESSAGE(rig._chip->stopMode(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.getSystemState().normalMode(), kind._name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1234, rig._chip->ownAddress(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.isConnected(), kind._name);
        expectNoErrors(rig);
        stopRig();
    }
}

// Der Siemens kennt keinen Stop-Modus: der Treiber lehnt ab, am Chip ändert sich nichts.
void test_connection_stop_mode_is_refused_on_siemens()
{
    for (const Kind &kind : KINDS)
    {
        if (!kind._siemens) continue;

        Rig &rig = startRig(kind);
        TEST_ASSERT_TRUE_MESSAGE(rig.connect(), kind._name);
        TEST_ASSERT_FALSE_MESSAGE(rig._dll.stopMode(true), kind._name);
        TEST_ASSERT_FALSE_MESSAGE(rig._dll.stopMode(false), kind._name);
        rig.settle(); // der Treiber hat nichts abgesetzt, es gibt nichts zu beobachten - nur sicherstellen, dass nichts nachkommt
        TEST_ASSERT_FALSE_MESSAGE(rig._chip->stopMode(), kind._name);
        expectResetState(rig, kind._name);
        expectNoErrors(rig);
        stopRig();
    }
}

// ---------------------------------------------------------------------------------------------------
// A5 - reset() (L66)
// ---------------------------------------------------------------------------------------------------

// Zwei Teile. Erst ein Chip, den der Treiber nicht kennt (am Treiber vorbei verstellt): der Reset muss ihn in
// den Ausgangszustand bringen, und der Treiber setzt davon nichts neu ab, weil bei ihm alles Vorgabe ist.
// Dann ein konfigurierter Chip: der Treiber sieht U_Reset.ind und konfiguriert neu.
void test_connection_reset_clears_chip_and_driver_reconfigures()
{
    for (const Kind &kind : KINDS)
    {
        Rig &rig = startRig(kind);
        TEST_ASSERT_TRUE_MESSAGE(rig.connect(), kind._name);

        if (kind._siemens)
        {
            chipSend(*rig._chip, {U_TPUART2_SET_ADDRESS_REQ, 0x43, 0x21});
            chipSend(*rig._chip, {U_TPUART2_SET_REPETITION_REQ, (uint8_t)((1 << U_TPUART2_REPETITION_BUSY_SHIFT) | 1)});
            chipSend(*rig._chip, {U_TPUART2_SET_BUSY_REQ});
        }
        else
        {
            chipSend(*rig._chip, {U_NCN5120_SET_ADDRESS_REQ, 0x43, 0x21, 0xFF});
            chipSend(*rig._chip, {U_NCN5120_SET_REPETITION_REQ, (uint8_t)((1 << U_NCN5120_REPETITION_BUSY_SHIFT) | 1), 0, 0});
            chipSend(*rig._chip, {U_NCN5120_SET_BUSY_REQ});
        }
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x4321, rig._chip->ownAddress(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(1, rig._chip->nackRepetitions(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(1, rig._chip->busyRepetitions(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._chip->busyMode(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._chip->autoAcknowledge(), kind._name);

        // Die Antworten des Chips auf die direkt geschriebenen Bytes (U_Configure.ind, U_State.ind) landen im
        // Empfangsweg des Treibers; expectNoErrors() am Ende deckt ab, dass er sie ohne Fehler verarbeitet.
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.reset(), kind._name);
        rig.waitFor([&rig]() { return rig._chip->ownAddress() == 0 && !rig._dll.isAutoAcknowledge(); }, kind._name);
        expectResetState(rig, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.isConnected(), kind._name);
        TEST_ASSERT_FALSE_MESSAGE(rig._dll.isAutoAcknowledge(), kind._name);

        // Teil zwei: jetzt mit Konfiguration.
        rig._dll.setOwnAddress(0x1234);
        rig._dll.setRepetitions(2, 5);
        rig.waitConfigured(0x1234, 2, 5);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.busyMode(true), kind._name);
        rig.waitFor([&rig]() { return rig._chip->busyMode(); }, kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._chip->busyMode(), kind._name);

        TEST_ASSERT_TRUE_MESSAGE(rig._dll.reset(), kind._name);
        rig.waitFor([&rig]() { return !rig._chip->busyMode() && rig._chip->ownAddress() == 0x1234 && rig._chip->autoAcknowledge(); }, kind._name);
        TEST_ASSERT_FALSE_MESSAGE(rig._chip->busyMode(), kind._name); // Busy gehört nicht zur Konfiguration
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1234, rig._chip->ownAddress(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(2, rig._chip->nackRepetitions(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(5, rig._chip->busyRepetitions(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._chip->autoAcknowledge(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.isAutoAcknowledge(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.isConnected(), kind._name);
        expectNoErrors(rig);
        stopRig();
    }
}

// ---------------------------------------------------------------------------------------------------
// L58 - restart() im Betrieb
// ---------------------------------------------------------------------------------------------------

// Der Chip startet von selbst neu (Watchdog, Power-on): er ist sofort im Ausgangszustand, der Treiber sieht
// U_Reset.ind und setzt die Konfiguration neu ab.
void test_connection_restart_is_reconfigured()
{
    for (const Kind &kind : KINDS)
    {
        Rig &rig = startRig(kind);
        rig._dll.setOwnAddress(0x1234);
        rig._dll.setRepetitions(2, 5);
        TEST_ASSERT_TRUE_MESSAGE(rig.connect(), kind._name);
        rig.waitConfigured(0x1234, 2, 5);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1234, rig._chip->ownAddress(), kind._name);

        rig._chip->restart();
        expectResetState(rig, kind._name); // sofort, vor jedem Takt des Treibers

        rig.waitConfigured(0x1234, 2, 5); // erst der Reset (sofort), dann die Neukonfiguration
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1234, rig._chip->ownAddress(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(2, rig._chip->nackRepetitions(), kind._name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(5, rig._chip->busyRepetitions(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._chip->autoAcknowledge(), kind._name);
        TEST_ASSERT_TRUE_MESSAGE(rig._dll.isConnected(), kind._name);
        expectNoErrors(rig);
        stopRig();
    }
}

// ---------------------------------------------------------------------------------------------------
// L57 - TP-UART 2+ auf 115200
// ---------------------------------------------------------------------------------------------------

// BEKANNTE LÜCKE, hier festgehalten statt behoben: begin(Tpuart2) probiert nur 19200. Ein 2+, dessen BDS-Pin auf
// 115200 steht, schweigt dort (der Emulator verwirft beide Richtungen), die Verbindung kommt nie zustande. Der
// Fall hält das gegenwärtige Verhalten fest; wird die Library je um 115200 erweitert, muss er sich ändern.
void test_connection_tpuart2plus_at_115200_is_not_found()
{
    Rig &rig = startRig(KINDS[4], 115200);
    rig._dll.begin(BcuType::Tpuart2);
    // Über die Wiederholfrist hinaus: der Treiber probiert es erneut und scheitert erneut.
    rig.pump(TPUART_DETECT_RETRY_INTERVAL_MS + 200);

    TEST_ASSERT_FALSE(rig._dll.isConnected());
    TEST_ASSERT_EQUAL_INT((int)BcuChip::Unknown, (int)rig._dll.bcuChip());
    expectResetState(rig, "unberührt");
    stopRig();
}

// ---------------------------------------------------------------------------------------------------
// L56 - falscher BcuType gegen jede Chipfamilie
// ---------------------------------------------------------------------------------------------------

// Der Treiber spricht eine andere Chipfamilie an, als dranhängt. Festgehalten ist das gegenwärtige Verhalten, es
// gibt keine Erkennung der falschen Wahl:
//   - NCN-Chip, begin(Tpuart2): der Reset antwortet gleich (03h), die Verbindung steht, bcuChip() meldet
//     Tpuart2 - der Treiber leitet den Siemens allein aus dem BcuType ab und liest nichts nach. Seine
//     Siemens-Adresse 28h ist beim NCN U_IntRegWr (schreibt WD), das dritte Byte ein unbekannter Dienst:
//     PE. Die Adresse kommt nicht an (der Chip bleibt im Ausgangszustand). Der Treiber hält die Auto-Quittung
//     trotzdem für eingeschaltet - die Meinungen gehen auseinander, das ist hier nicht festgenagelt.
//   - Siemens-Chip, begin(Ncn5120): der Reset antwortet, die Verbindung steht, aber die Registerabfrage
//     scheitert (U_StopMode.req kennt der Siemens nicht -> PE): bcuChip() bleibt Unknown. Die Erkennung
//     scheitert damit ehrlich. Auch hier kommt keine Konfiguration an.
// In beiden Fällen ist der Chip kein halb konfigurierter: alle Abfragefunktionen zeigen den Ausgangszustand,
// und der Treiber hat Protokollfehler des Chips gezählt.
void test_connection_wrong_bcu_type_leaves_the_chip_unconfigured()
{
    for (const Kind &kind : KINDS)
    {
        BcuType wrong = kind._siemens ? BcuType::Ncn5120 : BcuType::Tpuart2;
        BcuChip expected = kind._siemens ? BcuChip::Unknown : BcuChip::Tpuart2;

        Rig &rig = startRig(kind);
        rig._dll.setOwnAddress(0x1234);
        rig._dll.setRepetitions(2, 5);
        rig._dll.begin(wrong);
        if (kind._siemens)
        {
            // Siemens-Chip, begin(Ncn5120): die Registerabfrage läuft (sie scheitert), und erst danach setzt der
            // Treiber die Konfiguration ab - isAutoAcknowledge() wird beim Absetzen gesetzt und ist damit das
            // Ende der Erkennung. Der erste PE (U_StopMode.req) kommt schon zu Beginn, taugt dafür nicht.
            rig.waitFor([&rig]() { return rig._dll.isConnected() && rig._dll.isAutoAcknowledge(); }, kind._name, 600);
        }
        else
        {
            // NCN-Chip, begin(Tpuart2): keine Registerabfrage (nur bei Ncn5120), die Konfiguration geht gleich
            // beim Verbinden ab - isAutoAcknowledge() wäre sofort wahr. Beobachtbar ist erst der PE des Chips auf
            // die Siemens-Bytes (das Adressbyte 34h ist beim NCN ein unbekannter Dienst), den der Treiber meldet.
            rig.waitFor([&rig]() { return rig._dll.isConnected() && !rig._errors.empty(); }, kind._name, 600);
        }
        rig.settle(); // der Rest der Konfigurationssequenz (Wiederholungszähler) ist noch unterwegs

        TEST_ASSERT_TRUE_MESSAGE(rig._dll.isConnected(), kind._name);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)expected, (int)rig._dll.bcuChip(), kind._name);
        expectResetState(rig, kind._name);
        TEST_ASSERT_FALSE_MESSAGE(rig._errors.empty(), kind._name); // der Chip meldete Protokollfehler
        stopRig();
    }
}

} // namespace

// Für tearDown() in test_main.cpp.
void releaseEmulatorConnectionRig()
{
    stopRig();
}

void runEmulatorConnectionTests()
{
    RUN_TEST(test_connection_detects_every_variant);
    RUN_TEST(test_connection_finds_ncn_strapped_to_38400);
    RUN_TEST(test_connection_configuration_reaches_the_chip);
    RUN_TEST(test_connection_configuration_before_begin_is_applied_on_connect);
    RUN_TEST(test_connection_ncn5120_without_revision_register);
    RUN_TEST(test_connection_request_state_and_system_state);
    RUN_TEST(test_connection_stop_mode_on_ncn);
    RUN_TEST(test_connection_stop_mode_is_refused_on_siemens);
    RUN_TEST(test_connection_reset_clears_chip_and_driver_reconfigures);
    RUN_TEST(test_connection_restart_is_reconfigured);
    RUN_TEST(test_connection_tpuart2plus_at_115200_is_not_found);
    RUN_TEST(test_connection_wrong_bcu_type_leaves_the_chip_unconfigured);
}
