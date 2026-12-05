#ifdef TPUART_EMULATOR

#include "TPUart/Interface/Emulator.h"

namespace TPUart
{
namespace Interface
{

Emulator::Emulator(::TPUart::Emulator::Abstract &chip)
    : _chip(chip)
{
}

void Emulator::begin(uint32_t baud)
{
    _chip.hostBegin(baud);
}

void Emulator::end()
{
    _chip.hostEnd();
}

void Emulator::flush()
{
    _chip.hostFlush();
}

size_t Emulator::available()
{
    return _chip.hostAvailable();
}

int Emulator::read()
{
    return _chip.hostRead();
}

size_t Emulator::availableForWrite()
{
    return TPUART_TX_INTERFACE_BUFFER;
}

bool Emulator::write(char value)
{
    _chip.hostWrite((uint8_t)value);
    return true;
}

bool Emulator::overflow()
{
    return _chip.hostOverflow();
}

} // namespace Interface
} // namespace TPUart

#endif // TPUART_EMULATOR
