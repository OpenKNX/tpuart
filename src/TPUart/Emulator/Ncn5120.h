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

// EMULATOR DER ONSEMI-CHIPS NCN5120, NCN5121 UND NCN5130. Alle drei sprechen dasselbe Protokoll (Tabelle 12
// und 13 sind zeichengleich), sie unterscheiden sich nur in den internen Registern - deshalb eine Klasse
// mit Variante (docs/agents/EmulatorNCN.md).
//
// Nachgebildet sind die Zustände NORMAL und STOP, der Busmonitor als Auflage darauf (Tabelle 11, Fußnote).
// SYNC und POWER-UP sind ohne Uhr nicht beobachtbar: der Emulator springt die Wartestufen über.
//
// CRC-CCITT und MARKER (U_Configure.req) werden gemerkt und im U_Configure.ind gemeldet, ihre Ausgabe aber
// nicht nachgebildet - die Library schaltet sie nie ein.
class Ncn5120 : public Abstract
{
  public:
    enum class Variant : uint8_t
    {
        Ncn5120,
        Ncn5121,
        Ncn5130,
    };

    explicit Ncn5120(Variant variant, uint32_t hostBaud = 19200);

    bool stopMode() const override;

  protected:
    uint8_t serviceLength(uint8_t code) const override;
    void unknownService(uint8_t code) override;
    void executeService(const uint8_t *service, uint8_t length) override;
    void resetChip() override;
    uint16_t telegramLimit() const override;
    bool busyModeCoversGroupTelegrams() const override; // false: nur die eigene PA (S. 35)

  private:
    // Dienste vom Host, gruppiert wie die Zeilen von Tabelle 11.
    enum class Service : uint8_t
    {
        Unknown,
        Reset,
        State,
        SetBusy,
        QuitBusy,
        Busmon,
        SetAddress,
        SetRepetition,
        DataOffset,
        SystemState,
        StopMode,
        ExitStopMode,
        Ackn,
        Configure,
        IntRegWr,
        IntRegRd,
        DataStart,
        DataCont,
        DataEnd,
        PollingState,
    };

    // Beschreibbare Register: WD, ACR0, ACR1. ASR0 ist nur lesbar und wird beim Lesen gebildet.
    static constexpr uint8_t WRITABLE_REGISTERS = 3;

    Variant _variant;
    bool _stopMode = false;
    uint8_t _configuration = 0; // ap/c/m an ihren Stellen im U_Configure.ind (U_CONFIGURE_AUTO_POLLING ...)
    uint8_t _registers[WRITABLE_REGISTERS] = {};

    static Service decode(uint8_t code);

    // Tabelle 11: wird der Dienst im aktuellen Zustand ausgeführt? Ignorieren erledigt sich still, Ablehnen
    // meldet hier schon den Protokollfehler.
    bool accept(Service service);

    void resetRegisters();
    uint8_t configureIndication() const;
    uint8_t readRegister(uint8_t address) const;
};

} // namespace Emulator
} // namespace TPUart
