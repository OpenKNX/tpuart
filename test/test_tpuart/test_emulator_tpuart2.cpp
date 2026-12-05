// TESTS DES SIEMENS-EMULATORS (TP-UART 2 und 2+) ALLEIN (Ebene 0) - Byte für Byte gegen die Host-Seite,
// ohne DataLinkLayer und ohne Zeit. Maßstab ist das Datenblatt (docs/agents/EmulatorTPUart2.md), nicht der
// Treiber. Jeder Fall läuft für beide Varianten.

#include <unity.h>

#include <initializer_list>
#include <stdio.h>
#include <vector>

#include "TPUart/Emulator/Tpuart2.h"

using namespace TPUart;

using Siemens = TPUart::Emulator::Tpuart2;
using Variant = TPUart::Emulator::Tpuart2::Variant;
using Bytes = std::vector<uint8_t>;

// ---------------------------------------------------------------------------------------------------
// Helfer
// ---------------------------------------------------------------------------------------------------

static const Variant VARIANTS[] = {Variant::Tpuart2, Variant::Tpuart2Plus};

static const char *variantName(Variant variant)
{
    return variant == Variant::Tpuart2 ? "TPUART2" : "TPUART2Plus";
}

static void send(Siemens &chip, std::initializer_list<uint8_t> bytes)
{
    for (uint8_t value : bytes)
        chip.hostWrite(value);
}

static Bytes receive(Siemens &chip)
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

static void expectOutput(Siemens &chip, const Bytes &expected, const char *message)
{
    Bytes actual = receive(chip);
    char text[160];
    snprintf(text, sizeof(text), "%s: %u Bytes erwartet, %u erhalten", message, (unsigned)expected.size(),
             (unsigned)actual.size());
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(expected.size(), actual.size(), text);
    if (!expected.empty()) TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(expected.data(), actual.data(), expected.size(), message);
}

static uint8_t tp1Checksum(const Bytes &data)
{
    uint8_t value = 0;
    for (uint8_t b : data)
        value ^= b;
    return (uint8_t)~value;
}

static void assertNothingPending(Siemens &chip, const char *message)
{
    uint16_t length = 1;
    TEST_ASSERT_NULL_MESSAGE(chip.pendingTelegram(length), message);
    TEST_ASSERT_EQUAL_UINT16_MESSAGE(0, length, message);
}

// Telegramm der Länge n (ohne Prüfsumme): Steuerbyte 0xBC, danach Füllwerte; Start, Cont 1...n-1, End.
static Bytes makeFrame(size_t length)
{
    Bytes frame(length, 0x00);
    frame[0] = 0xBC;
    for (size_t i = 1; i < length; i++)
        frame[i] = (uint8_t)(0x10 + i);
    return frame;
}

static void sendFrame(Siemens &chip, const Bytes &frame)
{
    chip.hostWrite(U_L_DATA_START_REQ);
    chip.hostWrite(frame[0]);
    for (size_t i = 1; i < frame.size(); i++)
    {
        chip.hostWrite((uint8_t)(U_L_DATA_START_REQ | i));
        chip.hostWrite(frame[i]);
    }
    chip.hostWrite((uint8_t)(U_L_DATA_END_REQ | frame.size()));
    chip.hostWrite(tp1Checksum(frame));
}

// Gesamtlänge laut Bild 3, unabhängig vom Emulator aufgeschrieben.
static uint8_t expectedServiceLength(uint8_t code)
{
    if (code == 0x01 || code == 0x02 || code == 0x05) return 1;
    if (code >= 0x10 && code <= 0x17) return 1;
    if (code == 0x20 || code == 0x21 || code == 0x22 || code == 0x25) return 1;
    if (code == 0x24) return 2;
    if (code == 0x28) return 3;
    if (code >= 0x40 && code <= 0xBE) return 2;
    if (code >= 0xE0 && code <= 0xEE) return 4;
    return 0;
}

// ---------------------------------------------------------------------------------------------------
// H37: ungültige Folgen vom Host
// ---------------------------------------------------------------------------------------------------

// Jeder der 256 Opcodes an einem frischen Chip: unbekannte -> genau ein U_State.ind mit PE. Mehrbytige
// Dienste werden in genau ihrer Länge gelesen: die Folgebytes sind U_State.req (02h).
static void test_emulator_tpuart2_unknown_opcodes_are_protocol_errors()
{
    for (Variant variant : VARIANTS)
    {
        for (unsigned code = 0; code < 256; code++)
        {
            char message[64];
            snprintf(message, sizeof(message), "%s Opcode %02Xh", variantName(variant), code);

            Siemens chip(variant);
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

            for (uint8_t value : receive(chip))
                TEST_ASSERT_NOT_EQUAL_MESSAGE(0x07, value, message);

            chip.hostWrite(U_STATE_REQ);
            expectOutput(chip, {0x07}, message);
        }
    }
}

// Die Opcodes, die nur beim NCN etwas bedeuten, sind hier Protokollfehler - nicht ihr NCN-Dienst.
static void test_emulator_tpuart2_ncn_opcodes_are_unknown()
{
    const uint8_t codes[] = {0x03, 0x04, 0x08, 0x0C, 0x0D, 0x0E, 0x0F, 0x18, 0x38, 0x3D, 0xBF, 0xF1, 0xF2};
    for (Variant variant : VARIANTS)
    {
        for (uint8_t code : codes)
        {
            char message[64];
            snprintf(message, sizeof(message), "%s Opcode %02Xh", variantName(variant), code);

            Siemens chip(variant);
            chip.hostBegin(19200);
            chip.hostWrite(code);
            expectOutput(chip, {0x17}, message);
            TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), message);
            TEST_ASSERT_FALSE_MESSAGE(chip.stopMode(), message);
        }
    }
}

// Es gibt keinen Offset-Dienst: 08h ist PE, und 80h bleibt U_L_DataStart, auch mitten im Telegramm.
static void test_emulator_tpuart2_no_offset_80_is_always_start()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_L_DATA_START_REQ, 0xBC, 0x81, 0x11});
        send(chip, {0x08});
        expectOutput(chip, {0x17}, name);

        // 80h beginnt neu: der alte Stand (Position 1 = 11h) ist weg, nicht Position 0 fortgesetzt.
        Bytes frame = makeFrame(7);
        sendFrame(chip, frame);
        expectOutput(chip, {}, name);
        uint16_t length = 0;
        const uint8_t *data = chip.pendingTelegram(length);
        TEST_ASSERT_NOT_NULL_MESSAGE(data, name);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(8, length, name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(0xBC, data[0], name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(0x11, data[1], name);
    }
}

// ---------------------------------------------------------------------------------------------------
// H39: Dienste mit Antwort und gemerkter Zustand
// ---------------------------------------------------------------------------------------------------

static void test_emulator_tpuart2_services_with_answer()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_STATE_REQ});
        expectOutput(chip, {0x07}, name);

        // ProductID: Release a, für beide Varianten dasselbe Byte
        send(chip, {0x20});
        expectOutput(chip, {0x41}, name);

        // nichts davon antwortet
        send(chip, {0x21, 0x22, 0x25, 0x11, 0xE0, 0x00, 0x00, 0x00});
        expectOutput(chip, {}, name);
    }
}

static void test_emulator_tpuart2_variant_is_queryable()
{
    Siemens a(Variant::Tpuart2);
    Siemens b(Variant::Tpuart2Plus);
    TEST_ASSERT_TRUE(a.variant() == Variant::Tpuart2);
    TEST_ASSERT_TRUE(b.variant() == Variant::Tpuart2Plus);
}

// 28h ist hier U_SetAddress mit drei Byte, kein U_IntRegWr.req mit zwei: kein .ind, weder beim ersten noch beim
// zweiten Mal, und das Byte hinter der Adresse ist ein neuer Befehl.
static void test_emulator_tpuart2_set_address()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        TEST_ASSERT_FALSE_MESSAGE(chip.autoAcknowledge(), name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x0000, chip.ownAddress(), name);

        send(chip, {0x28, 0x11, 0x05});
        expectOutput(chip, {}, name);
        TEST_ASSERT_TRUE_MESSAGE(chip.autoAcknowledge(), name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1105, chip.ownAddress(), name);

        send(chip, {0x28, 0x12, 0x34});
        expectOutput(chip, {}, name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x1234, chip.ownAddress(), name);

        // genau drei Byte: ein folgendes 02h ist U_State.req
        send(chip, {U_STATE_REQ});
        expectOutput(chip, {0x07}, name);

        // Folgebytes, die wie Opcodes aussehen, bleiben Adresse
        send(chip, {0x28, 0x01, 0x02});
        expectOutput(chip, {}, name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0x0102, chip.ownAddress(), name);
    }
}

// U_MxRstCnt: ccc00ccc, BUSY in den Bits 7-5, NACK in den Bits 2-0, Bits 4-3 ignoriert. Nach Reset 3/3.
static void test_emulator_tpuart2_max_repetition_count()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.nackRepetitions(), name);

        send(chip, {0x24, 0xA2}); // 101 00 010
        expectOutput(chip, {}, name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(5, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(2, chip.nackRepetitions(), name);

        send(chip, {0x24, 0xE7}); // 111 00 111
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(7, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(7, chip.nackRepetitions(), name);

        // Bits 4-3 wirken nicht: 000 11 000
        send(chip, {0x24, 0x18});
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, chip.nackRepetitions(), name);

        // Folgebyte wird als Zähler gelesen, nicht als Opcode: 01h wäre sonst ein Reset
        send(chip, {0x24, 0x01});
        expectOutput(chip, {}, name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(1, chip.nackRepetitions(), name);
    }
}

static void test_emulator_tpuart2_busy_mode_and_ackn()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        send(chip, {0x21});
        TEST_ASSERT_TRUE_MESSAGE(chip.busyMode(), name);
        send(chip, {0x22});
        TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), name);

        // U_AckInformation beendet den Busy-Modus; alle acht Codes 10h-17h gelten
        for (uint8_t code = 0x10; code <= 0x17; code++)
        {
            send(chip, {0x21});
            TEST_ASSERT_TRUE_MESSAGE(chip.busyMode(), name);
            send(chip, {code});
            TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), name);
        }
        expectOutput(chip, {}, name);
    }
}

// U_ActivateCRC und U_PollingState werden in voller Länge gelesen, ohne Antwort.
static void test_emulator_tpuart2_crc_and_polling_are_swallowed()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        send(chip, {0x25});
        expectOutput(chip, {}, name);

        for (uint8_t code = 0xE0; code <= 0xEE; code++)
        {
            // Folgebytes sehen wie Reset und Busmonitor aus - sie dürfen keine sein
            send(chip, {code, 0x01, 0x05, 0x01});
            expectOutput(chip, {}, name);
        }
        TEST_ASSERT_FALSE_MESSAGE(chip.busMonitor(), name);
        send(chip, {U_STATE_REQ});
        expectOutput(chip, {0x07}, name);
    }
}

// ---------------------------------------------------------------------------------------------------
// H40/H41: Telegramm zusammensetzen
// ---------------------------------------------------------------------------------------------------

static void test_emulator_tpuart2_assemble_frame()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        Bytes frame = makeFrame(9);
        sendFrame(chip, frame);
        expectOutput(chip, {}, name);

        uint16_t length = 0;
        const uint8_t *data = chip.pendingTelegram(length);
        TEST_ASSERT_NOT_NULL_MESSAGE(data, name);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(10, length, name);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(frame.data(), data, 9, name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(tp1Checksum(frame), data[9], name);
    }
}

// Rahmenformat 01 im Steuerbyte wird nicht unterstützt: PE, das Telegramm beginnt nicht. Die anderen
// Formate (Standard 10, erweitert 00, Polldata 11) beginnen.
static void test_emulator_tpuart2_control_byte_frame_format()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_L_DATA_START_REQ, 0x40});
        expectOutput(chip, {0x17}, name);
        send(chip, {U_L_DATA_START_REQ, 0x7C});
        expectOutput(chip, {0x17}, name);

        // nichts läuft: ein Cont dazu ist ein Fehler (PE), nicht Teil eines Telegramms
        send(chip, {0x81, 0x11});
        expectOutput(chip, {0x17}, name);

        const uint8_t good[] = {0xBC, 0x3C, 0xFC, 0x00};
        for (uint8_t control : good)
        {
            send(chip, {U_L_DATA_START_REQ, control});
            send(chip, {0x81, 0x11});
            expectOutput(chip, {}, name);
        }
    }
}

// Ein abgelehntes Start (Rahmenformat 01) lässt das laufende Telegramm unberührt: es lässt sich danach
// mit einem richtigen End fertigstellen, mit den ursprünglichen Bytes.
static void test_emulator_tpuart2_rejected_start_keeps_running_assembly()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        Bytes frame = makeFrame(9);
        send(chip, {U_L_DATA_START_REQ, frame[0]});
        for (size_t i = 1; i < 5; i++)
            send(chip, {(uint8_t)(0x80 | i), frame[i]});

        send(chip, {U_L_DATA_START_REQ, 0x40});
        expectOutput(chip, {0x17}, name);

        for (size_t i = 5; i < frame.size(); i++)
            send(chip, {(uint8_t)(0x80 | i), frame[i]});
        send(chip, {(uint8_t)(0x40 | frame.size()), tp1Checksum(frame)});
        expectOutput(chip, {}, name);

        uint16_t length = 0;
        const uint8_t *data = chip.pendingTelegram(length);
        TEST_ASSERT_NOT_NULL_MESSAGE(data, name);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(10, length, name);
        TEST_ASSERT_EQUAL_HEX8_ARRAY_MESSAGE(frame.data(), data, 9, name);
    }
}

// Grenze 64 Oktette samt Prüfsumme: Cont bis BEh (Index 62), End bis 7Fh (Prüfsumme an Position 63).
static void test_emulator_tpuart2_limit_64_octets()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        // 63 Oktette Daten + Prüfsumme = 64
        Bytes frame = makeFrame(63);
        sendFrame(chip, frame); // letzter Cont ist BEh, End ist 7Fh
        expectOutput(chip, {}, name);
        uint16_t length = 0;
        const uint8_t *data = chip.pendingTelegram(length);
        TEST_ASSERT_NOT_NULL_MESSAGE(data, name);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(64, length, name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(frame[62], data[62], name);
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(tp1Checksum(frame), data[63], name);
    }
}

static void test_emulator_tpuart2_positions_beyond_limit()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_L_DATA_START_REQ, 0xBC});

        // BEh = Index 62 geht
        send(chip, {0xBE, 0x55});
        expectOutput(chip, {}, name);

        // BFh = Index 63 ist kein Dienst: PE, und das Folgebyte ist ein eigener Befehl (hier U_State.req)
        send(chip, {0xBF, U_STATE_REQ});
        expectOutput(chip, {0x17, 0x07}, name);

        // 7Fh (Prüfsumme an Position 63) ist noch ein gültiges End: hier scheitert nur die Prüfsumme (RE), nicht die
        // Länge (PE). Der Index hat sechs Bit, eine Position 64 ist nicht adressierbar.
        send(chip, {0x7F, 0x00});
        expectOutput(chip, {0x47}, name);
        assertNothingPending(chip, name);
    }
}

// U_L_DataEnd.req mit l < 7 (40h-46h) ist PE und verwirft das Telegramm.
static void test_emulator_tpuart2_end_below_seven()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        send(chip, {U_L_DATA_START_REQ, 0xBC});
        send(chip, {0x46, 0x00});
        expectOutput(chip, {0x17}, name);
        assertNothingPending(chip, name);

        // das Telegramm ist verworfen: ein End dazu ohne neues Start ist wieder PE
        send(chip, {0x47, 0x00});
        expectOutput(chip, {0x17}, name);
    }
}

static void test_emulator_tpuart2_wrong_checksum_is_receive_error()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        Bytes frame = makeFrame(8);
        send(chip, {U_L_DATA_START_REQ, frame[0]});
        for (size_t i = 1; i < frame.size(); i++)
            send(chip, {(uint8_t)(0x80 | i), frame[i]});
        send(chip, {(uint8_t)(0x40 | frame.size()), (uint8_t)(tp1Checksum(frame) ^ 0x01)});
        expectOutput(chip, {0x47}, name);
        assertNothingPending(chip, name);
    }
}

static void test_emulator_tpuart2_second_start_while_pending()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        sendFrame(chip, makeFrame(8));
        uint16_t before = 0;
        TEST_ASSERT_NOT_NULL_MESSAGE(chip.pendingTelegram(before), name);

        send(chip, {U_L_DATA_START_REQ, 0xBC});
        expectOutput(chip, {0x17}, name);
        uint16_t after = 0;
        TEST_ASSERT_NOT_NULL_MESSAGE(chip.pendingTelegram(after), name);
        TEST_ASSERT_EQUAL_UINT16_MESSAGE(before, after, name);
    }
}

// ---------------------------------------------------------------------------------------------------
// H44: Reset
// ---------------------------------------------------------------------------------------------------

static void test_emulator_tpuart2_reset_restores_everything()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        send(chip, {0x28, 0x11, 0x05, 0x24, 0xA2, 0x21});
        sendFrame(chip, makeFrame(8));
        TEST_ASSERT_TRUE_MESSAGE(chip.autoAcknowledge(), name);

        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x03}, name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, chip.ownAddress(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.autoAcknowledge(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.busyRepetitions(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.nackRepetitions(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.busMonitor(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.stopMode(), name);
        assertNothingPending(chip, name);
    }
}

static void test_emulator_tpuart2_reset_null_bytes()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);
        chip.setResetNullBytes(2);

        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x00, 0x00, 0x03}, name);
    }
}

// ---------------------------------------------------------------------------------------------------
// Busmonitor
// ---------------------------------------------------------------------------------------------------

// Im Busmonitor wirkt nur U_Reset.req; alles andere - bekannt oder nicht - wird still ignoriert, mehrbytige
// Dienste in voller Länge.
static void test_emulator_tpuart2_busmonitor_only_reset()
{
    for (Variant variant : VARIANTS)
    {
        const char *name = variantName(variant);
        Siemens chip(variant);
        chip.hostBegin(19200);

        send(chip, {0x05});
        expectOutput(chip, {}, name);
        TEST_ASSERT_TRUE_MESSAGE(chip.busMonitor(), name);

        send(chip, {U_STATE_REQ, 0x20, 0x21, 0x22, 0x25, 0x11, 0x05});
        send(chip, {0x28, 0x11, 0x05});
        send(chip, {0x24, 0xA2});
        send(chip, {0xE0, 0x01, 0x01, 0x01});
        send(chip, {U_L_DATA_START_REQ, 0xBC});
        send(chip, {0x81, 0x01});
        send(chip, {0x47, 0x00});
        send(chip, {0x03, 0x08, 0xBF, 0xF1, 0x3D}); // unbekannte Opcodes: kein PE
        expectOutput(chip, {}, name);

        TEST_ASSERT_TRUE_MESSAGE(chip.busMonitor(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.autoAcknowledge(), name);
        TEST_ASSERT_EQUAL_HEX16_MESSAGE(0, chip.ownAddress(), name);
        TEST_ASSERT_FALSE_MESSAGE(chip.busyMode(), name);
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(3, chip.busyRepetitions(), name);
        assertNothingPending(chip, name);

        // nur Reset hilft heraus
        send(chip, {U_RESET_REQ});
        expectOutput(chip, {0x03}, name);
        TEST_ASSERT_FALSE_MESSAGE(chip.busMonitor(), name);
        send(chip, {U_STATE_REQ});
        expectOutput(chip, {0x07}, name);
    }
}

// ---------------------------------------------------------------------------------------------------

void runEmulatorTpuart2Tests()
{
    RUN_TEST(test_emulator_tpuart2_unknown_opcodes_are_protocol_errors);
    RUN_TEST(test_emulator_tpuart2_ncn_opcodes_are_unknown);
    RUN_TEST(test_emulator_tpuart2_no_offset_80_is_always_start);
    RUN_TEST(test_emulator_tpuart2_services_with_answer);
    RUN_TEST(test_emulator_tpuart2_variant_is_queryable);
    RUN_TEST(test_emulator_tpuart2_set_address);
    RUN_TEST(test_emulator_tpuart2_max_repetition_count);
    RUN_TEST(test_emulator_tpuart2_busy_mode_and_ackn);
    RUN_TEST(test_emulator_tpuart2_crc_and_polling_are_swallowed);
    RUN_TEST(test_emulator_tpuart2_assemble_frame);
    RUN_TEST(test_emulator_tpuart2_control_byte_frame_format);
    RUN_TEST(test_emulator_tpuart2_rejected_start_keeps_running_assembly);
    RUN_TEST(test_emulator_tpuart2_limit_64_octets);
    RUN_TEST(test_emulator_tpuart2_positions_beyond_limit);
    RUN_TEST(test_emulator_tpuart2_end_below_seven);
    RUN_TEST(test_emulator_tpuart2_wrong_checksum_is_receive_error);
    RUN_TEST(test_emulator_tpuart2_second_start_while_pending);
    RUN_TEST(test_emulator_tpuart2_reset_restores_everything);
    RUN_TEST(test_emulator_tpuart2_reset_null_bytes);
    RUN_TEST(test_emulator_tpuart2_busmonitor_only_reset);
}
