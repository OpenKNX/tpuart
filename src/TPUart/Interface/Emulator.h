#pragma once
#ifndef TPUART_EMULATOR
    #error "TPUart-Emulator: nur mit -D TPUART_EMULATOR (Testbau)"
#endif
#include <stddef.h>
#include <stdint.h>

#include "TPUart/Emulator/Abstract.h"
#include "TPUart/Interface/Abstract.h"
#include "TPUart/Transmitter.h" // nur für TPUART_TX_INTERFACE_BUFFER - die Anforderung gehört dem Transmitter

namespace TPUart
{
namespace Interface
{

// UART-INTERFACE ZU EINEM CHIP-EMULATOR. Reicht alles an die Host-Seite von Emulator::Abstract durch; der
// Emulator nimmt jedes Byte sofort ab, einen Sendepuffer gibt es also nicht.
//
// ACHTUNG beim Namen: innerhalb dieser Klasse ist "Emulator" der eingeschleuste Klassenname, nicht der
// Namensraum. Der Chip heißt deshalb überall ausdrücklich ::TPUart::Emulator::Abstract.
class Emulator : public Abstract
{
  private:
    ::TPUart::Emulator::Abstract &_chip;

  public:
    explicit Emulator(::TPUart::Emulator::Abstract &chip);

    void begin(uint32_t baud) override;
    void end() override;
    void flush() override;
    size_t available() override;
    int read() override;

    // Genau die Tiefe, die ein Interface haben darf - der Emulator nimmt jedes Byte sofort ab.
    size_t availableForWrite() override;
    bool write(char value) override;
    bool overflow() override;
};

} // namespace Interface
} // namespace TPUart
