#ifdef TPUART_EMULATOR

#include "TPUart/Emulator/Tpuart2.h"

namespace TPUart
{
namespace Emulator
{

namespace
{

// Längstes Telegramm samt Prüfsumme (Prüfsumme an Position 63).
constexpr uint16_t TPUART2_TELEGRAM_LIMIT = 64;

// ProductID.response iiirrrrr: "Release a" = 0100 0001 (Siemens TP-UART 2 S. 21, 2+ S. 22). Beide Chips
// melden dasselbe Byte.
constexpr uint8_t TPUART2_PRODUCT_ID = 0x41;

// Dienstcodes aus Bild 3, soweit Types.h sie nicht schon hat.
constexpr uint8_t TPUART2_PRODUCT_ID_REQ = 0x20;
constexpr uint8_t TPUART2_ACTIVATE_CRC_REQ = 0x25;

// U_PollingState.req: E0h-EEh.
constexpr uint8_t TPUART2_POLLING_STATE_FIRST = 0xE0;
constexpr uint8_t TPUART2_POLLING_STATE_LAST = 0xEE;

// Rahmenformat 01 in den Bits 7-6 des Steuerbytes wird nicht unterstützt (Bild 26, S. 31).
constexpr uint8_t TPUART2_CONTROL_FORMAT_MASK = 0xC0;
constexpr uint8_t TPUART2_CONTROL_FORMAT_UNSUPPORTED = 0x40;

} // namespace

Tpuart2::Tpuart2(Variant variant, uint32_t hostBaud)
    : Abstract(hostBaud), _variant(variant)
{
    // Chipeigener Teil des Einschalt-Resets - der Konstruktor des Kerns erreicht resetChip() noch nicht.
    resetChip();
}

Tpuart2::Variant Tpuart2::variant() const
{
    return _variant;
}

bool Tpuart2::stopMode() const
{
    return false;
}

// Bild 3 (S. 20 / 21). 03h, 04h, 08h-0Fh (kein U_L_DataOffset, kein Stop-Modus), 18h-1Fh, 38h-3Fh (keine
// internen Register), BFh, F1h und F2h sind nicht vergeben.
Tpuart2::Service Tpuart2::decode(uint8_t code)
{
    switch (code)
    {
        case U_RESET_REQ: return Service::Reset;
        case U_STATE_REQ: return Service::State;
        case U_BUSMON_REQ: return Service::Busmon;
        case TPUART2_PRODUCT_ID_REQ: return Service::ProductId;
        case U_TPUART2_SET_BUSY_REQ: return Service::SetBusy;
        case U_TPUART2_QUIT_BUSY_REQ: return Service::QuitBusy;
        case U_TPUART2_SET_REPETITION_REQ: return Service::SetRepetition;
        case TPUART2_ACTIVATE_CRC_REQ: return Service::ActivateCrc;
        case U_TPUART2_SET_ADDRESS_REQ: return Service::SetAddress;
        case U_L_DATA_START_REQ: return Service::DataStart; // ohne Offset-Dienst immer Start
        default: break;
    }

    if ((code & 0xF8) == U_ACKN_REQ) return Service::Ackn;
    if ((code & 0xC0) == U_L_DATA_END_REQ) return Service::DataEnd;
    if (code >= 0x81 && code <= 0xBE) return Service::DataCont; // Index 1...62
    if (code >= TPUART2_POLLING_STATE_FIRST && code <= TPUART2_POLLING_STATE_LAST) return Service::PollingState;

    return Service::Unknown;
}

uint8_t Tpuart2::serviceLength(uint8_t code) const
{
    switch (decode(code))
    {
        case Service::Unknown: return 0;
        case Service::SetRepetition:
        case Service::DataStart:
        case Service::DataCont:
        case Service::DataEnd: return 2;
        case Service::SetAddress: return 3;   // + AddrHigh + AddrLow, ohne Dummy
        case Service::PollingState: return 4; // + PollAddrHigh + PollAddrLow + PollState
        default: return 1;
    }
}

// Ein unbekannter Opcode ist ein Protokollfehler - nur im Busmonitor nicht: dort wirkt allein U_Reset.req,
// alles andere wird still ignoriert.
void Tpuart2::unknownService(uint8_t code)
{
    if (_busMonitor) return;

    Abstract::unknownService(code);
}

void Tpuart2::executeService(const uint8_t *service, uint8_t length)
{
    (void)length; // folgt aus dem ersten Byte, der Kern hat genau so viele gesammelt

    uint8_t code = service[0];
    Service kind = decode(code);

    // Im Busmonitor ist nur U_Reset.req wirksam. Ignorierte Dienste sind trotzdem in voller Länge gelesen,
    // ihre Folgebytes werden also nicht als neue Befehle gedeutet.
    if (_busMonitor && kind != Service::Reset) return;

    switch (kind)
    {
        case Service::Unknown: // kommt nicht an - serviceLength() lehnt es schon ab
            break;

        case Service::Reset:
            reset();
            break;

        // Die Fehlerbits bleiben nicht stehen, gemeldet werden sie sofort ungefragt: 07h.
        case Service::State:
            stateIndication(0);
            break;

        case Service::Busmon:
            _busMonitor = true;
            break;

        case Service::Ackn:
            acknowledgeRequest(code);
            break;

        case Service::ProductId:
            output(TPUART2_PRODUCT_ID);
            break;

        case Service::SetBusy:
            _busyMode = true;
            break;

        case Service::QuitBusy:
            _busyMode = false;
            break;

        // Zählerbyte ccc00ccc (Bild 20, S. 28 / 29): BUSY in den Bits 7-5, NACK in den Bits 2-0, die Bits 4-3
        // werden ignoriert.
        case Service::SetRepetition:
            _busyRepetitions = (uint8_t)((service[1] >> U_TPUART2_REPETITION_BUSY_SHIFT) & U_REPETITION_COUNTER_MASK);
            _nackRepetitions = (uint8_t)(service[1] & U_REPETITION_COUNTER_MASK);
            break;

        case Service::ActivateCrc:
            _crc = true;
            break;

        // Schaltet die Adressauswertung ein, bestätigt wird nichts: es gibt kein U_Configure.ind (S. 23 / 24).
        case Service::SetAddress:
            _ownAddress = (uint16_t)((service[1] << 8) | service[2]);
            _autoAcknowledge = true;
            break;

        // Rahmenformat 01 ist ein Protokollfehler (Bild 26, S. 31); das Telegramm beginnt nicht.
        case Service::DataStart:
            if ((service[1] & TPUART2_CONTROL_FORMAT_MASK) == TPUART2_CONTROL_FORMAT_UNSUPPORTED) protocolError();
            else telegramStart(service[1]);
            break;

        case Service::DataCont:
            telegramContinue((uint8_t)(code & U_L_DATA_POSITION_MASK), service[1]);
            break;

        case Service::DataEnd:
            telegramEnd((uint8_t)(code & U_L_DATA_POSITION_MASK), service[1]);
            break;

        // Gehört zur Servicetabelle und wird in voller Länge überlesen; Polling bildet der Emulator nicht nach.
        case Service::PollingState:
            break;
    }
}

void Tpuart2::resetChip()
{
    _crc = false;
}

uint16_t Tpuart2::telegramLimit() const
{
    return TPUART2_TELEGRAM_LIMIT;
}

// "all addressed telegrams (TP-UART has internally the "addressed" bit set) are acknowledged with Busy" (S. 22), also
// auch Gruppentelegramme; eine fremde PA ist nie adressiert.
bool Tpuart2::busyModeCoversGroupTelegrams() const
{
    return true;
}

} // namespace Emulator
} // namespace TPUart

#endif // TPUART_EMULATOR
