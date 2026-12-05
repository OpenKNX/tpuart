// TESTS DES NCN-EMULATORS (Klasse Ncn5120) ALLEIN (Ebene 0) - Byte für Byte gegen die Host-Seite, ohne DataLinkLayer und
// ohne Zeit. Maßstab ist das Datenblatt (docs/agents/Emulator.md, docs/agents/EmulatorNCN.md), nicht der
// Treiber. Wo es geht, läuft ein Fall für alle drei Varianten.
//
// Den provisorischen Wert 00h (NCN5120 Register 5, Adressen 4/6/7 auf allen) nagelt hier KEIN Fall fest:
// geprüft wird dort nur, dass genau ein Byte zurückkommt.

#include <unity.h>

#include <initializer_list>
#include <stdio.h>
#include <vector>

#include "TPUart/Emulator/Ncn5120.h"
#include "TPUart/Interface/Emulator.h"

using namespace TPUart;

using Ncn = TPUart::Emulator::Ncn5120;
using Variant = TPUart::Emulator::Ncn5120::Variant;
using Bytes = std::vector<uint8_t>;

// ---------------------------------------------------------------------------------------------------
// Helfer
// ---------------------------------------------------------------------------------------------------

static const Variant VARIANTS[] = {Variant::Ncn5120, Variant::Ncn5121, Variant::Ncn5130};

static const char *variantName(Variant variant)
{
    switch (variant)
    {
        case Variant::Ncn5120: return "NCN5120";
        case Variant::Ncn5121: return "NCN5121";
        case Variant::Ncn5130: return "NCN5130";
    }
    return "?";
}

static void send(TPUart::Emulator::Abstract &chip, std::initializer_list<uint8_t> bytes)
{
    for (uint8_t value : bytes)
        chip.hostWrite(value);
}

static void send(TPUart::Emulator::Abstract &chip, const Bytes &bytes)
{
    for (uint8_t value : bytes)
        chip.hostWrite(value);
}

// Liest alles Lesbare. Prüft dabei nebenher H38: nie mehr als ein Byte auf einmal verfügbar.
static Bytes receive(TPUart::Emulator::Abstract &chip)
{
    Bytes bytes;
    while (chip.hostAvailable() > 0)
    {
        TEST_ASSERT_EQUAL_UINT32(1, chip.hostAvailable());
        int value = chip.hostRead();
        TEST_ASSERT_TRUE(value >= 0);
        bytes.push_back((uint8_t)value);
    }

    TEST_ASSERT_EQUAL_INT(-1, chip.hostRead());
    return bytes;
}

static void assertBytes(const Bytes &expected, const Bytes &actual, const char *message)
{
    char text[160];
    snprintf(text, sizeof(text), "%s: %u Bytes erwartet, %u erhalten", message, (unsigned)expected.size(),
             (unsigned)actual.size());
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected.size(), actual.size(), text);
    if (!expected.empty()) TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expected.data(), actual.data(), expected.size(), message);
}

static void expectOutput(TPUart::Emulator::Abstract &chip, const Bytes &expected, const char *message)
{
    assertBytes(expected, receive(chip), message);
}

static uint8_t tp1Checksum(const Bytes &data)
{
    uint8_t value = 0;
    for (uint8_t b : data)
        value ^= b;
    return (uint8_t)~value;
}

// Ein Standard-Gruppentelegramm 1.1.1 -> 1/0/1 ohne Prüfsumme.
static Bytes standardFrame()
{
    return {0xBC, 0x11, 0x01, 0x08, 0x01, 0xE1, 0x00, 0x81};
}

// Kurzes Telegramm (unter 64 Oktetten) in Reihenfolge: Start, Cont 1...n-1, End n + Prüfsumme.
static void sendFrame(TPUart::Emulator::Abstract &chip, const Bytes &frame, uint8_t checksum)
{
    chip.hostWrite(U_L_DATA_START_REQ);
    chip.hostWrite(frame[0]);
    for (size_t i = 1; i < frame.size(); i++)
    {
        chip.hostWrite((uint8_t)(U_L_DATA_START_REQ | i));
        chip.hostWrite(frame[i]);
    }
    chip.hostWrite((uint8_t)(U_L_DATA_END_REQ | frame.size()));
    chip.hostWrite(checksum);
}

static void sendFrame(TPUart::Emulator::Abstract &chip, const Bytes &frame)
{
    sendFrame(chip, frame, tp1Checksum(frame));
}

static void assertPending(TPUart::Emulator::Abstract &chip, const Bytes &frameWithChecksum, const char *message)
{
    uint16_t length = 0;
    const uint8_t *data = chip.pendingTelegram(length);
    TEST_ASSERT_NOT_NULL_MESSAGE(data, message);
    assertBytes(frameWithChecksum, Bytes(data, data + length), message);
}

static void assertNothingPending(TPUart::Emulator::Abstract &chip, const char *message)
{
    uint16_t length = 1;
    TEST_ASSERT_NULL_MESSAGE(chip.pendingTelegram(length), message);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(0, length, message);
}

static Bytes withChecksum(Bytes frame)
{
    frame.push_back(tp1Checksum(frame));
    return frame;
}

// Gesamtlänge laut Tabelle 12 plus U_SetAddress/U_SetRepetition, unabhängig vom Emulator aufgeschrieben.
static uint8_t expectedServiceLength(uint8_t code)
{
    if (code >= 0x01 && code <= 0x05) return 1;
    if (code >= 0x08 && code <= 0x1F) return 1;
    if (code >= 0x28 && code <= 0x2B) return 2;
    if (code >= 0x38 && code <= 0x3F) return 1;
    if (code >= 0x40 && code <= 0xBF) return 2;
    if (code >= 0xE0 && code <= 0xEE) return 4;
    if (code == 0xF1 || code == 0xF2) return 4;
    return 0;
}

// ---------------------------------------------------------------------------------------------------
// H37: ungültige Folgen vom Host
// ---------------------------------------------------------------------------------------------------

// Jeder der 256 Opcodes an einem frischen Chip: unbekannte -> genau ein U_State.ind mit PE. Mehrbytige
// Dienste werden in genau ihrer Länge gelesen: die Folgebytes sind U_State.req (02h) - zu kurz gelesen,
// käme ein 07h dazwischen; zu lang gelesen, verschluckte der Chip das abschließende 02h.
static void test_emulator_ncn_unknown_opcodes_are_protocol_errors()
{
    for (Variant variant : VARIANTS)
    {
        for (unsigned code = 0; code < 256; code++)
        {
            char message[64];
            snprintf(message, sizeof(message), "%s Opcode %02Xh", variantName(variant), code);

            Ncn chip(variant);
            chip.hostBegin(19200);

            uint8_t length = expectedServiceLength((uint8_t)code);
            chip.hostWrite((uint8_t)code);

            if (length == 0)
            {
                expectOutput(chip, {0x17}, message);
                continue;
            }

            if (length == 1) continue; // die Wirkung prüfen die Dienstfälle

            for (uint8_t i = 1; i < length; i++)
                chip.hostWrite(U_STATE_REQ);

            Bytes during = receive(chip);
            for (uint8_t value : during)
                TEST_ASSERT_NOT_EQUAL_MESSAGE(0x07, value, message);

            chip.hostWrite(U_STATE_REQ);
            expectOutput(chip, {0x07}, message);
        }
    }
}

// Tabelle 11, Spalte Stop: U_Ackn.req und die drei Telegrammdienste werden abgelehnt (R -> PE),
// U_StopMode.req ignoriert (I), alles andere ausgeführt. Ein abgelehnter Dienst wird trotzdem in voller
// Länge gelesen - das Steuerbyte 02h darf kein U_State.req werden.
static void test_emulator_ncn_stop_state_follows_table_11()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_STOP_MODE_REQ});
        expectOutput(chip, {U_STOP_MODE_IND}, name);
        TEST_ASSERT_TRUE_MESSAGE(chip.stopMode(), name);

        // abgelehnt
        send(chip, {U_NCN5120_SET_BUSY_REQ});
        send(chip, {0x11});
        expectOutput(chip, {0x17}, name);
        TEST_ASSERT_TRUE_MESSAGE(chip.busyMode(), name); // ein abgelehntes U_Ackn.req beendet Busy nicht
        send(chip, {U_NCN5120_QUIT_BUSY_REQ});

        send(chip, {U_L_DATA_START_REQ, U_STATE_REQ});
        expectOutput(chip, {0x17}, name);
        send(chip, {0x81, U_STATE_REQ});
        expectOutput(chip, {0x17}, name);
        send(chip, {0x47, U_STATE_REQ});
        expectOutput(chip, {0x17}, name);
        assertNothingPending(chip, name);

        // ignoriert
        send(chip, {U_STOP_MODE_REQ});
        expectOutput(chip, {}, name);

        // ausgeführt
        send(chip, {U_STATE_REQ});
        expectOutput(chip, {0x07}, name);
        send(chip, {U_SYSTEM_STATE_REQ});
        expectOutput(chip, {0x4B, 0xFA}, name);
        send(chip, {0x18});
        expectOutput(chip, {0x01}, name);
        send(chip, {0xF2, 0x52, 0x00, 0x00});
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(5, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(2, chip.nackRepetitions(), name);
        send(chip, {0xF1, 0x11, 0x05, 0x00});
        expectOutput(chip, {0x21}, name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1105, chip.ownAddress(), name);
        send(chip, {0x28, 0x05, 0x38});
        expectOutput(chip, {0x05}, name);
        send(chip, {0xE0, 0x00, 0x00, 0x00, 0x09});
        expectOutput(chip, {}, name);

        // zurück nach NORMAL
        send(chip, {U_EXIT_STOP_MODE_REQ});
        expectOutput(chip, {U_RESET_IND}, name);
        TEST_ASSERT_FALSE_MESSAGE(chip.stopMode(), name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1105, chip.ownAddress(), name); // kein Reset

        // Spalte Normal: U_ExitStopMode.req wird ignoriert
        send(chip, {U_EXIT_STOP_MODE_REQ});
        expectOutput(chip, {}, name);
        TEST_ASSERT_FALSE_MESSAGE(chip.stopMode(), name);
    }
}

static void test_emulator_ncn_cont_and_end_without_start()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {0x85, 0xAA});
        expectOutput(chip, {0x17}, name);
        send(chip, {0x47, 0xFF});
        expectOutput(chip, {0x17}, name);
        assertNothingPending(chip, name);

        // Nach einem verworfenen Telegramm (falsche Prüfsumme) gibt es wieder kein Start.
        Bytes frame = standardFrame();
        sendFrame(chip, frame, (uint8_t)(tp1Checksum(frame) ^ 0x01));
        expectOutput(chip, {0x47}, name);
        send(chip, {0x81, 0x11});
        expectOutput(chip, {0x17}, name);
        send(chip, {0x48, 0x00});
        expectOutput(chip, {0x17}, name);
        assertNothingPending(chip, name);
    }
}

// Die Offsets 5-7 sind verboten (S. 49) - und lassen sich gar nicht kodieren: 0Dh-0Fh sind
// U_SystemState.req, U_StopMode.req und U_ExitStopMode.req. Ein 0Dh mitten im Telegramm verschiebt deshalb
// keine Position.
static void test_emulator_ncn_offset_codes_beyond_four_are_other_services()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        Bytes frame = standardFrame();
        send(chip, {U_L_DATA_START_REQ, frame[0]});
        send(chip, {U_SYSTEM_STATE_REQ}); // als Offset wäre das 5
        expectOutput(chip, {0x4B, 0xFB}, name);
        for (size_t i = 1; i < frame.size(); i++)
            send(chip, {(uint8_t)(0x80 | i), frame[i]});
        send(chip, {(uint8_t)(0x40 | frame.size()), tp1Checksum(frame)});

        expectOutput(chip, {}, name);
        assertPending(chip, withChecksum(frame), name);

        send(chip, {U_STOP_MODE_REQ});
        expectOutput(chip, {U_STOP_MODE_IND}, name);
        send(chip, {U_EXIT_STOP_MODE_REQ});
        expectOutput(chip, {U_RESET_IND}, name);
    }
}

// Ein fertiges Telegramm wartet aufs Senden (ohne Bus bleibt es stehen): ein zweites Start ist ein
// Protokollfehler, und auch ein Cont schreibt nicht in das wartende Telegramm.
static void test_emulator_ncn_second_start_while_pending()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        Bytes frame = standardFrame();
        sendFrame(chip, frame);
        expectOutput(chip, {}, name);
        assertPending(chip, withChecksum(frame), name);

        send(chip, {U_L_DATA_START_REQ, 0xB0});
        expectOutput(chip, {0x17}, name);
        send(chip, {0x81, 0x77});
        expectOutput(chip, {0x17}, name);
        send(chip, {0x49, 0x00});
        expectOutput(chip, {0x17}, name);

        assertPending(chip, withChecksum(frame), name);
    }
}

// Start während des Zusammensetzens beginnt neu.
static void test_emulator_ncn_start_while_assembling_starts_over()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_L_DATA_START_REQ, 0xB0, 0x81, 0x99, 0x82, 0x98});

        Bytes frame = standardFrame();
        sendFrame(chip, frame);
        expectOutput(chip, {}, name);
        assertPending(chip, withChecksum(frame), name);
    }
}

// ---------------------------------------------------------------------------------------------------
// H38: höchstens ein Byte verfügbar
// ---------------------------------------------------------------------------------------------------

static void test_emulator_ncn_available_never_exceeds_one()
{
    Ncn chip(Variant::Ncn5130);
    TPUart::Interface::Emulator interface(chip);
    interface.begin(19200);

    // Fünf Bytes warten: 4B FB, 07, 4B FB.
    interface.write((char)U_SYSTEM_STATE_REQ);
    interface.write((char)U_STATE_REQ);
    interface.write((char)U_SYSTEM_STATE_REQ);

    Bytes bytes;
    for (int i = 0; i < 5; i++)
    {
        TEST_ASSERT_EQUAL_UINT32(1, interface.available());
        TEST_ASSERT_EQUAL_UINT32(1, chip.hostAvailable());
        bytes.push_back((uint8_t)interface.read());
    }

    TEST_ASSERT_EQUAL_UINT32(0, interface.available());
    TEST_ASSERT_EQUAL_INT(-1, interface.read());
    assertBytes({0x4B, 0xFB, 0x07, 0x4B, 0xFB}, bytes, "Reihenfolge");
}

// ---------------------------------------------------------------------------------------------------
// H39: Dienste mit Antwort, Register, U_Configure, U_SetAddress
// ---------------------------------------------------------------------------------------------------

static void test_emulator_ncn_services_with_answer()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_STATE_REQ});
        expectOutput(chip, {0x07}, name);
        send(chip, {U_SYSTEM_STATE_REQ});
        expectOutput(chip, {0x4B, 0xFB}, name);
        send(chip, {U_STOP_MODE_REQ});
        expectOutput(chip, {0x2B}, name);
        send(chip, {U_SYSTEM_STATE_REQ});
        expectOutput(chip, {0x4B, 0xFA}, name);
        send(chip, {U_EXIT_STOP_MODE_REQ});
        expectOutput(chip, {0x03}, name);
        send(chip, {U_SYSTEM_STATE_REQ});
        expectOutput(chip, {0x4B, 0xFB}, name);
        send(chip, {0x18});
        expectOutput(chip, {0x01}, name);
        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x03}, name);

        // Ohne Antwort
        send(chip, {U_NCN5120_SET_BUSY_REQ, U_NCN5120_QUIT_BUSY_REQ, 0x08, 0x10, 0xF2, 0x33, 0x00, 0x00});
        expectOutput(chip, {}, name);
    }
}

static void test_emulator_ncn_registers_per_variant()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        bool ncn5120 = variant == Variant::Ncn5120;
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {0x38});
        expectOutput(chip, {0x0F}, name);
        send(chip, {0x39});
        expectOutput(chip, {(uint8_t)(ncn5120 ? 0x70 : 0x74)}, name);
        send(chip, {0x3A});
        expectOutput(chip, {(uint8_t)(ncn5120 ? 0x00 : 0x60)}, name);
        send(chip, {0x3B});
        expectOutput(chip, {0x7C}, name);

        // RevID nur 5121/5130; beim 5120 und auf 4, 6, 7 nur "genau ein Byte" (Wert provisorisch).
        send(chip, {0x3D});
        if (variant == Variant::Ncn5130) expectOutput(chip, {0x0C}, name);
        else if (variant == Variant::Ncn5121) expectOutput(chip, {0x0D}, name);
        else TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, receive(chip).size(), name);

        for (uint8_t code : {0x3C, 0x3E, 0x3F})
        {
            send(chip, {code});
            TEST_ASSERT_EQUAL_UINT32_MESSAGE(1, receive(chip).size(), name);
        }

        // So wie der Treiber liest: im Stop-Modus.
        send(chip, {U_STOP_MODE_REQ, 0x3A, U_EXIT_STOP_MODE_REQ});
        expectOutput(chip, {0x2B, (uint8_t)(ncn5120 ? 0x00 : 0x60), 0x03}, name);
    }
}

static void test_emulator_ncn_register_write()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        bool ncn5120 = variant == Variant::Ncn5120;
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {0x28, 0x05, 0x29, 0x12, 0x2A, 0x34, 0x2B, 0x00});
        expectOutput(chip, {}, name);

        send(chip, {0x38, 0x39, 0x3A, 0x3B});
        expectOutput(chip, {0x05, 0x12, 0x34, 0x7C}, name); // ASR0 ist nicht beschreibbar

        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x03}, name);
        send(chip, {0x38, 0x39, 0x3A});
        expectOutput(chip, {0x0F, (uint8_t)(ncn5120 ? 0x70 : 0x74), (uint8_t)(ncn5120 ? 0x00 : 0x60)}, name);
    }
}

// U_Configure.req setzt nur, löscht nie; Antwort 0 b aa ap c m 0 1.
static void test_emulator_ncn_configure_sets_never_clears()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {0x18});
        expectOutput(chip, {0x01}, name);
        send(chip, {0x1C}); // p
        expectOutput(chip, {0x11}, name);
        send(chip, {0x1A}); // c
        expectOutput(chip, {0x19}, name);
        send(chip, {0x19}); // m
        expectOutput(chip, {0x1D}, name);
        send(chip, {0x18});
        expectOutput(chip, {0x1D}, name);

        send(chip, {U_NCN5120_SET_BUSY_REQ, 0x18});
        expectOutput(chip, {0x5D}, name);
        send(chip, {U_NCN5120_QUIT_BUSY_REQ});

        send(chip, {0xF1, 0x11, 0x05, 0x00}); // ungefragtes .ind mit allen aktuellen Bits
        expectOutput(chip, {0x3D}, name);
        send(chip, {0x18});
        expectOutput(chip, {0x3D}, name);
    }
}

// Das erste U_SetAddress.req schaltet die Auto-Quittung ein und meldet U_Configure.ind (21h), jedes weitere
// setzt nur die Adresse. Das Dummy-Byte 38h würde als Befehl ein Register lesen.
static void test_emulator_ncn_set_address_indication_only_first_time()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        TEST_ASSERT_FALSE_MESSAGE(chip.autoAcknowledge(), name);
        send(chip, {0xF1, 0x11, 0x05, 0x38});
        expectOutput(chip, {0x21}, name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1105, chip.ownAddress(), name);
        TEST_ASSERT_TRUE_MESSAGE(chip.autoAcknowledge(), name);

        send(chip, {0xF1, 0x12, 0x06, 0xFF});
        expectOutput(chip, {}, name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1206, chip.ownAddress(), name);
        TEST_ASSERT_TRUE_MESSAGE(chip.autoAcknowledge(), name);
    }
}

// Zählerbyte 0bbb0nnn; Bit 3 und 7 werden ignoriert. Die Dummies 02h würden als Befehl antworten.
static void test_emulator_ncn_set_repetition()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.nackRepetitions(), name);

        send(chip, {0xF2, 0x52, 0x02, 0x02});
        expectOutput(chip, {}, name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(5, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(2, chip.nackRepetitions(), name);

        send(chip, {0xF2, 0xFF, 0x00, 0x00});
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(7, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(7, chip.nackRepetitions(), name);

        send(chip, {0xF2, 0x88, 0x00, 0x00});
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, chip.nackRepetitions(), name);
    }
}

// U_SetBusy/U_QuitBusy setzen und löschen Busy; jedes U_Ackn.req beendet ihn.
static void test_emulator_ncn_busy_mode_and_ackn()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), name);
        send(chip, {U_NCN5120_SET_BUSY_REQ});
        TEST_ASSERT_TRUE_MESSAGE(chip.busyMode(), name);
        send(chip, {U_NCN5120_QUIT_BUSY_REQ});
        TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), name);

        for (uint8_t ackn = 0x10; ackn <= 0x17; ackn++)
        {
            send(chip, {U_NCN5120_SET_BUSY_REQ});
            TEST_ASSERT_TRUE_MESSAGE(chip.busyMode(), name);
            send(chip, {ackn});
            TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), name);
        }
        expectOutput(chip, {}, name);
    }
}

// U_PollingState.req wird in voller Länge überlesen und hat keine Wirkung.
static void test_emulator_ncn_polling_state_is_swallowed()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {0xE7, 0x38, 0x02, 0x0D});
        expectOutput(chip, {}, name);
        send(chip, {U_STATE_REQ});
        expectOutput(chip, {0x07}, name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, chip.ownAddress(), name);
        assertNothingPending(chip, name);
    }
}

// ---------------------------------------------------------------------------------------------------
// H40: Telegramm zusammensetzen
// ---------------------------------------------------------------------------------------------------

static void test_emulator_ncn_assemble_out_of_order_and_overwritten()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        Bytes frame = standardFrame();
        send(chip, {U_L_DATA_START_REQ, frame[0]});
        send(chip, {0x86, frame[6], 0x83, frame[3], 0x81, frame[1]});
        send(chip, {0x85, 0x55}); // falsch, wird überschrieben
        send(chip, {0x87, frame[7], 0x82, frame[2], 0x84, frame[4]});
        send(chip, {0x85, frame[5]});
        send(chip, {0x48, tp1Checksum(frame)});

        expectOutput(chip, {}, name);
        assertPending(chip, withChecksum(frame), name);
    }
}

// Das größte Telegramm: 263 Oktette, Prüfsumme an Position 262 = Offset 4 und U_L_DataEnd.req 46h.
//
// Die Positionen 64, 128, 192 und 256 gehen über Offset k und 80h: während eines laufenden Telegramms mit
// Offset ungleich 0 ist 80h U_L_DataCont.req an Position k * 64 (abgeleitete Festlegung, nicht an der
// Hardware bestätigt - docs/agents/Emulator.md).
static void test_emulator_ncn_assemble_263_octets_with_offset()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        Bytes frame(262, 0x00);
        frame[0] = 0x34;
        frame[5] = 0xFE;
        frame[6] = 254;
        for (size_t i = 7; i < frame.size(); i++)
            frame[i] = (uint8_t)(i * 7 + 3);
        for (size_t i = 64; i < frame.size(); i += 64)
            TEST_ASSERT_NOT_EQUAL(0, frame[i]); // sonst sähe ein unbeschriebener Platz genauso aus

        send(chip, {U_L_DATA_START_REQ, frame[0]});
        uint8_t offset = 0;
        for (size_t i = 1; i < frame.size(); i++)
        {
            if (i / 64 != offset)
            {
                offset = (uint8_t)(i / 64);
                send(chip, {(uint8_t)(U_L_DATA_OFFSET_REQ | offset)});
            }
            send(chip, {(uint8_t)(0x80 | (i & 0x3F)), frame[i]});
        }
        TEST_ASSERT_EQUAL_UINT8(4, offset);
        send(chip, {0x46, tp1Checksum(frame)});

        expectOutput(chip, {}, name);
        Bytes expected = withChecksum(frame);
        TEST_ASSERT_EQUAL_UINT32(263, expected.size());
        assertPending(chip, expected, name);
    }
}

// 80h hängt am Zustand: läuft ein Telegramm und ist der Offset nicht 0, ist es U_L_DataCont.req an Position
// offset * 64; mit Offset 0 oder ohne laufendes Telegramm ist es U_L_DataStart.req.
static void test_emulator_ncn_start_code_depends_on_offset()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        // Offset 1 während des Zusammensetzens: 80h schreibt Position 64.
        Bytes frame(65, 0x00);
        frame[0] = 0x34;
        for (size_t i = 1; i < 64; i++)
            frame[i] = (uint8_t)(i + 1);
        frame[64] = 0xAA;
        send(chip, {U_L_DATA_START_REQ, frame[0]});
        for (size_t i = 1; i < 64; i++)
            send(chip, {(uint8_t)(0x80 | i), frame[i]});
        send(chip, {0x09, U_L_DATA_START_REQ, frame[64]});
        send(chip, {0x41, tp1Checksum(frame)}); // Prüfsumme an 65
        expectOutput(chip, {}, name);
        assertPending(chip, withChecksum(frame), name);

        // Offset 0 während des Zusammensetzens: 80h beginnt neu und leert den Puffer - die 99h an Position 3
        // aus dem ersten Anlauf ist danach weg.
        chip.restart();
        expectOutput(chip, {0x03}, name);
        Bytes standard = {0xBC, 0x11, 0x01, 0x00, 0x01, 0xE1, 0x00, 0x81};
        send(chip, {U_L_DATA_START_REQ, 0xB0, 0x83, 0x99, 0x09, 0x08});
        send(chip, {U_L_DATA_START_REQ, standard[0]});
        for (size_t i = 1; i < standard.size(); i++)
            if (i != 3) send(chip, {(uint8_t)(0x80 | i), standard[i]});
        send(chip, {0x48, tp1Checksum(standard)});
        expectOutput(chip, {}, name);
        assertPending(chip, withChecksum(standard), name);

        // Offset gesetzt, aber kein Telegramm läuft: 80h ist Start und setzt den Offset zurück.
        chip.restart();
        expectOutput(chip, {0x03}, name);
        send(chip, {0x0A});
        sendFrame(chip, standard);
        expectOutput(chip, {}, name);
        assertPending(chip, withChecksum(standard), name);
    }
}

// Jenseits der Grenze: Daten höchstens bis Position 261, Prüfsumme höchstens an 262; ohne Offset muss
// U_L_DataEnd.req mindestens 47h sein.
static void test_emulator_ncn_positions_beyond_limit()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_L_DATA_START_REQ, 0x34, 0x0C}); // Offset 4
        send(chip, {0x85, 0x00});                    // Position 261: geht
        expectOutput(chip, {}, name);
        send(chip, {0x86, 0x00}); // 262
        expectOutput(chip, {0x17}, name);
        send(chip, {0xBF, 0x00}); // 319
        expectOutput(chip, {0x17}, name);
        send(chip, {0x47, 0x00}); // Prüfsumme an 263
        expectOutput(chip, {0x17}, name);
        assertNothingPending(chip, name);
        send(chip, {0x85, 0x00}); // das abgelehnte U_L_DataEnd.req hat das Telegramm verworfen
        expectOutput(chip, {0x17}, name);

        // Ein neues Start setzt den Offset auf 0 zurück: das kurze Telegramm landet ab Position 0.
        Bytes standard = standardFrame();
        sendFrame(chip, standard);
        expectOutput(chip, {}, name);
        assertPending(chip, withChecksum(standard), name);

        // Derselbe Chip nach einem Neustart - ein zweiter läge zusätzlich auf dem Stack, und der ist auf dem
        // RP2040 knapp.
        Ncn &shortChip = chip;
        shortChip.restart();
        expectOutput(shortChip, {0x03}, name);
        Bytes frame = {0xBC, 0x11, 0x01, 0x08, 0x01, 0xE0};
        send(shortChip, {U_L_DATA_START_REQ, frame[0]});
        for (size_t i = 1; i < frame.size(); i++)
            send(shortChip, {(uint8_t)(0x80 | i), frame[i]});
        send(shortChip, {0x46, tp1Checksum(frame)});
        expectOutput(shortChip, {0x17}, name);
        send(shortChip, {0x81, 0x11}); // verworfen wie bei falscher Prüfsumme
        expectOutput(shortChip, {0x17}, name);
        send(shortChip, {0x40, tp1Checksum({})});
        expectOutput(shortChip, {0x17}, name);
        assertNothingPending(shortChip, name);
    }
}

// ---------------------------------------------------------------------------------------------------
// H41: falsche Prüfsumme
// ---------------------------------------------------------------------------------------------------

static void test_emulator_ncn_wrong_checksum_is_receive_error()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        Bytes frame = standardFrame();
        sendFrame(chip, frame, (uint8_t)(tp1Checksum(frame) ^ 0x80));
        expectOutput(chip, {0x47}, name);
        assertNothingPending(chip, name);

        // verworfen, nicht wartend: das nächste Telegramm geht ohne Protokollfehler
        sendFrame(chip, frame);
        expectOutput(chip, {}, name);
        assertPending(chip, withChecksum(frame), name);
    }
}

// ---------------------------------------------------------------------------------------------------
// H44: Reset
// ---------------------------------------------------------------------------------------------------

static void test_emulator_ncn_reset_restores_everything()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {0xF1, 0x11, 0x05, 0x00, 0xF2, 0x52, 0x00, 0x00, U_NCN5120_SET_BUSY_REQ, 0x1F, 0x28, 0x05});
        sendFrame(chip, standardFrame());
        send(chip, {U_STOP_MODE_REQ, U_BUSMON_REQ});
        receive(chip);

        TEST_ASSERT_TRUE_MESSAGE(chip.busMonitor(), name);
        TEST_ASSERT_TRUE_MESSAGE(chip.stopMode(), name);

        // Ein schon ausgegebenes, ungelesenes Byte bleibt vor dem U_Reset.ind stehen.
        send(chip, {0x3B});
        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x7C, 0x03}, name);

        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, chip.ownAddress(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.autoAcknowledge(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.nackRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.busyRepetitions(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.busMonitor(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.stopMode(), name);
        assertNothingPending(chip, name);

        send(chip, {0x18, 0x38});
        expectOutput(chip, {0x01, 0x0F}, name);

        // Kein Telegramm wartet mehr: Start geht ohne Protokollfehler.
        sendFrame(chip, standardFrame());
        expectOutput(chip, {}, name);
    }
}

static void test_emulator_ncn_reset_null_bytes()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x03}, name); // Vorgabe: keine Nullbytes

        chip.setResetNullBytes(2);
        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x00, 0x00, 0x03}, name);
        chip.restart();
        expectOutput(chip, {0x00, 0x00, 0x03}, name);
        send(chip, {U_STOP_MODE_REQ, U_EXIT_STOP_MODE_REQ}); // kein Reset: keine Nullbytes
        expectOutput(chip, {0x2B, 0x03}, name);

        chip.setResetNullBytes(0);
        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x03}, name);
    }
}

// ---------------------------------------------------------------------------------------------------
// Tabelle 11, Spalte Busmonitor
// ---------------------------------------------------------------------------------------------------

static void test_emulator_ncn_busmonitor_column()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {0xF1, 0x11, 0x05, 0x00, 0xF2, 0x52, 0x00, 0x00, U_NCN5120_SET_BUSY_REQ});
        expectOutput(chip, {0x21}, name);

        send(chip, {U_BUSMON_REQ});
        TEST_ASSERT_TRUE_MESSAGE(chip.busMonitor(), name);

        // ignoriert - auch die Folgebytes mehrbytiger Dienste werden still überlesen
        send(chip, {U_STATE_REQ, U_NCN5120_QUIT_BUSY_REQ, U_BUSMON_REQ, U_SYSTEM_STATE_REQ, 0x09, 0x18, 0x11});
        send(chip, {0xF1, 0x22, 0x22, 0x38});
        send(chip, {0xF2, 0x11, 0x02, 0x02});
        send(chip, {U_L_DATA_START_REQ, 0x02, 0x81, 0x38, 0x47, 0x02});
        send(chip, {0xE0, 0x02, 0x02, 0x02});
        send(chip, {0x06, 0x20, 0xC0, 0xFF}); // unbekannte Opcodes: im Busmonitor still ignoriert
        expectOutput(chip, {}, name);
        TEST_ASSERT_TRUE_MESSAGE(chip.busyMode(), name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1105, chip.ownAddress(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(5, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(2, chip.nackRepetitions(), name);
        assertNothingPending(chip, name);

        // ausgeführt
        send(chip, {0x28, 0x05, 0x38});
        expectOutput(chip, {0x05}, name);
        send(chip, {U_EXIT_STOP_MODE_REQ}); // Grundzustand NORMAL: ignoriert
        expectOutput(chip, {}, name);
        send(chip, {U_STOP_MODE_REQ});
        expectOutput(chip, {0x2B}, name);
        TEST_ASSERT_TRUE_MESSAGE(chip.stopMode(), name);
        send(chip, {U_STOP_MODE_REQ}); // Grundzustand STOP: ignoriert
        expectOutput(chip, {}, name);
        send(chip, {0x80, 0x02}); // im Busmonitor ignoriert, nicht abgelehnt
        expectOutput(chip, {}, name);
        send(chip, {U_EXIT_STOP_MODE_REQ});
        expectOutput(chip, {0x03}, name);
        TEST_ASSERT_FALSE_MESSAGE(chip.stopMode(), name);
        TEST_ASSERT_TRUE_MESSAGE(chip.busMonitor(), name);

        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x03}, name);
        TEST_ASSERT_FALSE_MESSAGE(chip.busMonitor(), name);
    }
}

// ---------------------------------------------------------------------------------------------------
// Host-Seite: Baudrate, Beginn/Ende, Stummschalten, Neustart, Überlauf, Interface
// ---------------------------------------------------------------------------------------------------

static void test_emulator_ncn_baud_rate_must_match()
{
    Ncn chip(Variant::Ncn5130, 38400);

    chip.hostBegin(19200);
    send(chip, {U_STATE_REQ, 0xF2, 0x52, 0x00, 0x00});
    TEST_ASSERT_EQUAL_UINT32(0, chip.hostAvailable());
    TEST_ASSERT_EQUAL_INT(-1, chip.hostRead());
    TEST_ASSERT_EQUAL_UINT8(3, chip.busyRepetitions()); // nichts kam an

    chip.hostBegin(38400);
    send(chip, {U_STATE_REQ});
    expectOutput(chip, {0x07}, "38400");

    Ncn standard(Variant::Ncn5120);
    standard.hostBegin(38400);
    send(standard, {U_STATE_REQ});
    expectOutput(standard, {}, "Vorgabe 19200 gegen 38400");
    standard.hostBegin(19200);
    send(standard, {U_STATE_REQ});
    expectOutput(standard, {0x07}, "Vorgabe 19200");
}

static void test_emulator_ncn_host_begin_and_end()
{
    Ncn chip(Variant::Ncn5121);

    // vor hostBegin(): Host-Bytes verworfen, Ausgabe verloren
    send(chip, {U_STATE_REQ, 0xF2, 0x52, 0x00, 0x00});
    chip.restart();
    chip.hostBegin(19200);
    expectOutput(chip, {}, "vor begin");
    TEST_ASSERT_EQUAL_UINT8(3, chip.busyRepetitions());

    // hostBegin() verwirft wartende Ausgabe
    send(chip, {U_STATE_REQ});
    chip.hostBegin(19200);
    expectOutput(chip, {}, "erneutes begin");

    // nach hostEnd(): nichts lesbar, Host-Bytes verworfen, Ausgabe verloren
    send(chip, {U_STATE_REQ});
    chip.hostEnd();
    TEST_ASSERT_EQUAL_UINT32(0, chip.hostAvailable());
    TEST_ASSERT_EQUAL_INT(-1, chip.hostRead());
    send(chip, {0xF2, 0x52, 0x00, 0x00});
    chip.restart();
    chip.hostBegin(19200);
    expectOutput(chip, {}, "nach end");
    TEST_ASSERT_EQUAL_UINT8(3, chip.busyRepetitions());

    // hostBegin() verwirft einen halb empfangenen Dienst: das 02h ist danach ein neuer Befehl und nicht das
    // dritte Byte von U_SetAddress.req.
    send(chip, {0xF1, 0x11});
    chip.hostBegin(19200);
    send(chip, {U_STATE_REQ});
    expectOutput(chip, {0x07}, "halber Dienst");
    TEST_ASSERT_EQUAL_HEX16(0, chip.ownAddress());

    // hostFlush() verwirft Ungelesenes
    send(chip, {U_STATE_REQ, U_SYSTEM_STATE_REQ});
    chip.hostFlush();
    expectOutput(chip, {}, "flush");
    send(chip, {U_STATE_REQ});
    expectOutput(chip, {0x07}, "nach flush");
}

static void test_emulator_ncn_mute()
{
    Ncn chip(Variant::Ncn5130);
    chip.hostBegin(19200);
    send(chip, {0xF1, 0x11, 0x05, 0x00});
    expectOutput(chip, {0x21}, "Adresse");

    chip.setMute(true);
    send(chip, {U_STATE_REQ, 0xF2, 0x52, 0x00, 0x00});
    expectOutput(chip, {}, "stumm");
    TEST_ASSERT_EQUAL_UINT8(3, chip.busyRepetitions());

    chip.restart(); // der Neustart wirkt, nur das U_Reset.ind geht verloren
    expectOutput(chip, {}, "Neustart stumm");
    TEST_ASSERT_EQUAL_HEX16(0, chip.ownAddress());

    chip.setMute(false);
    send(chip, {U_STATE_REQ});
    expectOutput(chip, {0x07}, "wieder laut");

    // Verstummen verwirft auch schon wartende Ausgabe; solange stumm, ist nichts lesbar.
    send(chip, {U_STATE_REQ, U_SYSTEM_STATE_REQ});
    chip.setMute(true);
    TEST_ASSERT_EQUAL_UINT32(0, chip.hostAvailable());
    TEST_ASSERT_EQUAL_INT(-1, chip.hostRead());
    chip.setMute(false);
    expectOutput(chip, {}, "wartende Ausgabe verworfen");
}

static void test_emulator_ncn_restart()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Ncn chip(variant);
        chip.hostBegin(19200);

        send(chip, {0xF1, 0x11, 0x05, 0x00, U_NCN5120_SET_BUSY_REQ, U_STOP_MODE_REQ, 0x28, 0x05});
        expectOutput(chip, {0x21, 0x2B}, name);

        chip.restart();
        expectOutput(chip, {0x03}, name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, chip.ownAddress(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.autoAcknowledge(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.stopMode(), name);
        send(chip, {0x38});
        expectOutput(chip, {0x0F}, name);
    }
}

// Ein Byte über den Ausgabepuffer hinaus: verworfen, Überlauf einmal gemeldet - auch über das Interface.
static void test_emulator_ncn_output_overflow()
{
    Ncn chip(Variant::Ncn5130);
    TPUart::Interface::Emulator interface(chip);
    interface.begin(19200);

    for (int i = 0; i < TPUART_EMULATOR_HOST_BUFFER + 1; i++)
        interface.write((char)U_STATE_REQ);

    TEST_ASSERT_TRUE(interface.overflow());
    TEST_ASSERT_FALSE(interface.overflow());

    Bytes bytes = receive(chip);
    TEST_ASSERT_EQUAL_UINT32(TPUART_EMULATOR_HOST_BUFFER, bytes.size());
    for (uint8_t value : bytes)
        TEST_ASSERT_EQUAL_HEX8(0x07, value);

    // ein einzelnes hostOverflow() ohne neuen Überlauf
    TEST_ASSERT_FALSE(chip.hostOverflow());
    for (int i = 0; i < TPUART_EMULATOR_HOST_BUFFER + 1; i++)
        chip.hostWrite(U_STATE_REQ);
    TEST_ASSERT_TRUE(chip.hostOverflow());
    TEST_ASSERT_FALSE(chip.hostOverflow());
}

static void test_emulator_interface_passes_through()
{
    Ncn chip(Variant::Ncn5130, 38400);
    TPUart::Interface::Emulator interface(chip);

    interface.begin(38400);
    TEST_ASSERT_EQUAL_UINT32(TPUART_TX_INTERFACE_BUFFER, interface.availableForWrite());
    TEST_ASSERT_TRUE(interface.write((char)U_STATE_REQ));
    TEST_ASSERT_EQUAL_UINT32(TPUART_TX_INTERFACE_BUFFER, interface.availableForWrite());
    TEST_ASSERT_EQUAL_UINT32(1, interface.available());
    TEST_ASSERT_EQUAL_INT(0x07, interface.read());
    TEST_ASSERT_EQUAL_INT(-1, interface.read());

    // write() nimmt auch Bytes über 7Fh richtig ab (char kann vorzeichenbehaftet sein)
    for (char value : {(char)0xF1, (char)0x11, (char)0x05, (char)0x00})
        TEST_ASSERT_TRUE(interface.write(value));
    TEST_ASSERT_EQUAL_HEX16(0x1105, chip.ownAddress());
    TEST_ASSERT_EQUAL_INT(0x21, interface.read());

    interface.write((char)U_STATE_REQ);
    interface.flush();
    TEST_ASSERT_EQUAL_UINT32(0, interface.available());

    interface.write((char)U_STATE_REQ);
    interface.end();
    TEST_ASSERT_EQUAL_UINT32(0, interface.available());
    TEST_ASSERT_FALSE(interface.overflow());
}

// ---------------------------------------------------------------------------------------------------

void runEmulatorNcnTests()
{
    RUN_TEST(test_emulator_ncn_unknown_opcodes_are_protocol_errors);
    RUN_TEST(test_emulator_ncn_stop_state_follows_table_11);
    RUN_TEST(test_emulator_ncn_cont_and_end_without_start);
    RUN_TEST(test_emulator_ncn_offset_codes_beyond_four_are_other_services);
    RUN_TEST(test_emulator_ncn_second_start_while_pending);
    RUN_TEST(test_emulator_ncn_start_while_assembling_starts_over);
    RUN_TEST(test_emulator_ncn_available_never_exceeds_one);
    RUN_TEST(test_emulator_ncn_services_with_answer);
    RUN_TEST(test_emulator_ncn_registers_per_variant);
    RUN_TEST(test_emulator_ncn_register_write);
    RUN_TEST(test_emulator_ncn_configure_sets_never_clears);
    RUN_TEST(test_emulator_ncn_set_address_indication_only_first_time);
    RUN_TEST(test_emulator_ncn_set_repetition);
    RUN_TEST(test_emulator_ncn_busy_mode_and_ackn);
    RUN_TEST(test_emulator_ncn_polling_state_is_swallowed);
    RUN_TEST(test_emulator_ncn_assemble_out_of_order_and_overwritten);
    RUN_TEST(test_emulator_ncn_assemble_263_octets_with_offset);
    RUN_TEST(test_emulator_ncn_start_code_depends_on_offset);
    RUN_TEST(test_emulator_ncn_positions_beyond_limit);
    RUN_TEST(test_emulator_ncn_wrong_checksum_is_receive_error);
    RUN_TEST(test_emulator_ncn_reset_restores_everything);
    RUN_TEST(test_emulator_ncn_reset_null_bytes);
    RUN_TEST(test_emulator_ncn_busmonitor_column);
    RUN_TEST(test_emulator_ncn_baud_rate_must_match);
    RUN_TEST(test_emulator_ncn_host_begin_and_end);
    RUN_TEST(test_emulator_ncn_mute);
    RUN_TEST(test_emulator_ncn_restart);
    RUN_TEST(test_emulator_ncn_output_overflow);
    RUN_TEST(test_emulator_interface_passes_through);
}
