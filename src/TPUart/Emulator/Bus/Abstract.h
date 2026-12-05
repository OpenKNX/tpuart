#pragma once
#ifndef TPUART_EMULATOR
    #error "TPUart-Emulator: nur mit -D TPUART_EMULATOR (Testbau)"
#endif
#include <stdint.h>

namespace TPUart
{
namespace Emulator
{

class Abstract;

namespace Bus
{

// BUSSEITE EINES CHIP-EMULATORS - die TP-Linie, an der er hängt. Austauschbar: Local (im Prozess, für Tests und
// mehrere Geräte in einem Prozess) und Tcp (Linie von OpenKNX Virtual, nur auf dem Host).
//
// Vertrag mit dem Emulator (docs/agents/Emulator.md, "Busseite"):
//   - Der Emulator ruft telegram() für ein eigenes Telegramm und acknowledge() für seine Antwort auf
//     ein fremdes. Auf JEDES fremde Telegramm (Emulator::Abstract::busTelegram()) antwortet er mit genau einem
//     acknowledge(), auch mit ACKNOWLEDGE_NONE - die Linie wartet ereignisgetrieben, bis alle geantwortet haben.
//   - Die Linie meldet ihm mit Emulator::Abstract::busAcknowledge(), welche Quittung sie gesehen hat.
//   - Quittungen werden per UND verknüpft, ACKNOWLEDGE_NONE (FFh, der rezessive Bus) ist das neutrale Element.
class Abstract
{
  public:
    // Die vier Werte, die auf der Linie vorkommen. FFh ist kein Datenblattwert, sondern die Festlegung aus
    // Issue #92 für "niemand quittiert" - er geht nie als Byte zum Host. Die UND-Verknüpfung kann außerdem 00h
    // ergeben (NAK und BUSY zugleich), so wie zwei dominante Quittungen auf dem echten Bus.
    static constexpr uint8_t ACKNOWLEDGE_ACK = 0xCC;
    static constexpr uint8_t ACKNOWLEDGE_NACK = 0x0C;
    static constexpr uint8_t ACKNOWLEDGE_BUSY = 0xC0;
    static constexpr uint8_t ACKNOWLEDGE_NONE = 0xFF;

    virtual ~Abstract();

    // Vom Emulator: ein eigenes Telegramm samt Prüfsumme geht auf die Linie.
    virtual void telegram(Emulator::Abstract &from, const uint8_t *data, uint16_t length) = 0;

    // Vom Emulator: seine Antwort auf das fremde Telegramm, das die Linie ihm zuletzt gab. CCh, 0Ch, C0h oder FFh.
    virtual void acknowledge(Emulator::Abstract &from, uint8_t value) = 0;
};

} // namespace Bus
} // namespace Emulator
} // namespace TPUart
