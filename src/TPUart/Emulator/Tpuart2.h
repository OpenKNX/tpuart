#pragma once
#ifndef TPUART_EMULATOR
    #error "TPUart-Emulator: nur mit -D TPUART_EMULATOR (Testbau)"
#endif
#include <stddef.h>
#include <stdint.h>

#include "TPUart/Emulator/Abstract.h"

namespace TPUart
{
namespace Emulator
{

// EMULATOR DER SIEMENS-CHIPS TP-UART 2 UND TP-UART 2+. Die Servicetabellen beider Datenblätter sind
// zeichengleich (Bild 3 und Bild 25), deshalb eine Klasse mit Variante (docs/agents/EmulatorTPUart2.md).
//
// Anders als die OnSemi-Chips kennt der Siemens weder U_L_DataOffset noch Stop-Modus, U_Configure,
// interne Register oder U_SystemStat: 80h ist hier immer U_L_DataStart, und ein Telegramm hat höchstens
// 64 Oktette samt Prüfsumme. Der Busmonitor lässt außer U_Reset.req nichts zu.
//
// Die beiden Varianten unterscheiden sich in nichts, was ohne Uhr sichtbar ist (Frist der Quittung 1,7 ms
// gegen 2,8 ms, Host-Baudrate über BDS); die Variante wird nur gemerkt.
//
// Der BUSY-Modus endet beim echten Chip nach 700 ms von selbst - ohne Uhr nicht nachgebildet. Die CRC
// (U_ActivateCRC) wird gemerkt, ihre Ausgabe nicht nachgebildet - die Library schaltet sie nie ein.
class Tpuart2 : public Abstract
{
  public:
    enum class Variant : uint8_t
    {
        Tpuart2,
        Tpuart2Plus,
    };

    explicit Tpuart2(Variant variant, uint32_t hostBaud = 19200);

    Variant variant() const;
    bool stopMode() const override; // immer false

  protected:
    uint8_t serviceLength(uint8_t code) const override;
    void unknownService(uint8_t code) override;
    void executeService(const uint8_t *service, uint8_t length) override;
    void resetChip() override;
    uint16_t telegramLimit() const override;
    bool busyModeCoversGroupTelegrams() const override; // true: alle adressierten Telegramme (S. 22)

  private:
    // Dienste vom Host, gruppiert wie die Zeilen von Bild 3.
    enum class Service : uint8_t
    {
        Unknown,
        Reset,
        State,
        Busmon,
        Ackn,
        ProductId,
        SetBusy,
        QuitBusy,
        SetRepetition,
        ActivateCrc,
        SetAddress,
        DataStart,
        DataCont,
        DataEnd,
        PollingState,
    };

    Variant _variant;
    bool _crc = false; // U_ActivateCRC gemerkt

    static Service decode(uint8_t code);
};

} // namespace Emulator
} // namespace TPUart
