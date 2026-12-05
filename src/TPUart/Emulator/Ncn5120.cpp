#ifdef TPUART_EMULATOR

#include "TPUart/Emulator/Ncn5120.h"

namespace TPUart
{
namespace Emulator
{

namespace
{

// Längstes Telegramm samt Prüfsumme: Extended mit 254 APDU-Oktetten (Prüfsumme an Position 262).
constexpr uint16_t NCN_TELEGRAM_LIMIT = TPUART_BUFFER_SIZE;

// Resetwerte der Register (Tabellen 14-23, Bit für Bit in docs/agents/EmulatorNCN.md nachgerechnet).
constexpr uint8_t NCN_ACR0_RESET_5121_5130 = 0x74; // V20VEN, DC2EN, XCLKEN, V20VCLIMIT = 100
constexpr uint8_t NCN_ACR0_RESET_5120 = 0x70;      // V20VEN, DC2EN, XCLKEN; Bits 2-0 reserviert

// ASR0 bei anliegender Busspannung: V20V, VDD2, VBUS (Bit 4), VFILT, XTAL; keine Übertemperatur.
constexpr uint8_t NCN_ASR0_POWERED = 0x7C;

// Siliziumrevision in den Bits 7-5 der RevID.
constexpr uint8_t NCN_REVISION = 0;

// PROVISORISCH: was ein NCN5120 auf Adresse 5 und alle drei auf den Adressen 4, 6 und 7 liefern, steht in
// keinem Datenblatt und wird an der Testhardware nachgemessen (docs/agents/Emulator.md, Punkt 2). Der Wert
// füllt nur die Lücke, damit der Treiber nicht auf ein Byte wartet. Kein Testfall darf ihn festnageln.
constexpr uint8_t NCN_REGISTER_UNKNOWN = 0x00;

// Folgebyte des U_SystemStat.ind ohne Zustandsbits: V20V, VDD2, VBUS, VFILT, XTAL in Ordnung, kein TW.
constexpr uint8_t NCN_SYSTEM_STAT_POWERED =
    SYSTEM_STAT_V20V | SYSTEM_STAT_VDD2 | SYSTEM_STAT_VBUS | SYSTEM_STAT_VFILT | SYSTEM_STAT_XTAL;

// Bit b im U_Configure.ind: Busy-Modus aktiv (S. 37).
constexpr uint8_t NCN_CONFIGURE_BUSY = 0x40;

// U_Configure.req = 18h | p c m.
constexpr uint8_t NCN_CONFIGURE_REQ = 0x18;

// U_PollingState.req: E0h-EEh.
constexpr uint8_t NCN_POLLING_STATE_FIRST = 0xE0;
constexpr uint8_t NCN_POLLING_STATE_LAST = 0xEE;

} // namespace

Ncn5120::Ncn5120(Variant variant, uint32_t hostBaud)
    : Abstract(hostBaud), _variant(variant)
{
    // Chipeigener Teil des Einschalt-Resets - der Konstruktor des Kerns erreicht resetChip() noch nicht.
    resetChip();
}

bool Ncn5120::stopMode() const
{
    return _stopMode;
}

// Tabelle 12 (S. 33), dazu U_SetAddress.req und U_SetRepetition.req (S. 36-38). U_IntRegRd.req mit drei
// Adressbits (38h-3Fh) statt der dokumentierten zwei: der NCN5130 antwortet auf 3Dh mit der RevID
// (docs/agents/Connection.md).
Ncn5120::Service Ncn5120::decode(uint8_t code)
{
    switch (code)
    {
        case U_RESET_REQ: return Service::Reset;
        case U_STATE_REQ: return Service::State;
        case U_NCN5120_SET_BUSY_REQ: return Service::SetBusy;
        case U_NCN5120_QUIT_BUSY_REQ: return Service::QuitBusy;
        case U_BUSMON_REQ: return Service::Busmon;
        case U_SYSTEM_STATE_REQ: return Service::SystemState;
        case U_STOP_MODE_REQ: return Service::StopMode;
        case U_EXIT_STOP_MODE_REQ: return Service::ExitStopMode;
        case U_L_DATA_START_REQ: return Service::DataStart;
        case U_NCN5120_SET_ADDRESS_REQ: return Service::SetAddress;
        case U_NCN5120_SET_REPETITION_REQ: return Service::SetRepetition;
        default: break;
    }

    // 08h-0Ch: Offset 0...4. Die verbotenen Offsets 5-7 (S. 49) wären 0Dh-0Fh - das sind andere Dienste.
    if (code >= U_L_DATA_OFFSET_REQ && code <= (U_L_DATA_OFFSET_REQ | 4)) return Service::DataOffset;
    if ((code & 0xF8) == U_ACKN_REQ) return Service::Ackn;
    if ((code & 0xF8) == NCN_CONFIGURE_REQ) return Service::Configure;
    if ((code & (uint8_t)~U_INT_REG_WR_ADDRESS_MASK) == U_INT_REG_WR_REQ) return Service::IntRegWr;
    if ((code & (uint8_t)~U_INT_REG_RD_ADDRESS_MASK) == U_INT_REG_RD_REQ) return Service::IntRegRd;
    if ((code & 0xC0) == U_L_DATA_END_REQ) return Service::DataEnd;
    if ((code & 0xC0) == U_L_DATA_START_REQ) return Service::DataCont; // 80h selbst ist oben schon Start
    if (code >= NCN_POLLING_STATE_FIRST && code <= NCN_POLLING_STATE_LAST) return Service::PollingState;

    return Service::Unknown;
}

uint8_t Ncn5120::serviceLength(uint8_t code) const
{
    switch (decode(code))
    {
        case Service::Unknown: return 0;
        case Service::IntRegWr:
        case Service::DataStart:
        case Service::DataCont:
        case Service::DataEnd: return 2;
        case Service::SetAddress:    // + AddrHigh + AddrLow + Dummy
        case Service::SetRepetition: // + Zähler + 2 Dummy
        case Service::PollingState:  // + PollAddrHigh + PollAddrLow + PollState
            return 4;
        default: return 1;
    }
}

// Ein unbekannter Opcode ist ein Protokollfehler - nur im Busmonitor nicht: der Chip ist dort transparent und
// ignoriert alles außer den Diensten seiner Spalte in Tabelle 11 still (Festlegung des Controllers; die
// Tabelle führt unbekannte Opcodes nicht auf).
void Ncn5120::unknownService(uint8_t code)
{
    if (_busMonitor) return;

    Abstract::unknownService(code);
}

// Tabelle 11 (S. 32), Spalten Normal, Stop und Busmonitor. Der Busmonitor ist kein eigener Zustand, sondern
// liegt auf dem Grundzustand (Fußnote): was seine Spalte ignoriert, wird ignoriert, was sie ausführt, folgt
// der Spalte des Grundzustands.
//
// Auch ein ignorierter oder abgelehnter Dienst ist hier schon vollständig empfangen - seine Folgebytes
// werden also nicht als neue Befehle gelesen. Das Datenblatt sagt dazu nichts ausdrücklich; die Länge ergibt
// sich aber allein aus dem ersten Byte, und anders gelesen erzeugte ein abgelehntes U_L_DataStart.req über
// sein Steuerbyte einen zweiten, beliebigen Befehl.
bool Ncn5120::accept(Service service)
{
    if (_busMonitor)
    {
        switch (service)
        {
            case Service::Reset:
            case Service::StopMode:
            case Service::ExitStopMode:
            case Service::IntRegWr:
            case Service::IntRegRd: break;
            default: return false;
        }
    }

    if (_stopMode)
    {
        switch (service)
        {
            case Service::StopMode: return false; // I
            case Service::Ackn:
            case Service::DataStart:
            case Service::DataCont:
            case Service::DataEnd: // R
                protocolError();
                return false;
            default: return true;
        }
    }

    // NORMAL: nur U_ExitStopMode.req wird ignoriert.
    return service != Service::ExitStopMode;
}

void Ncn5120::executeService(const uint8_t *service, uint8_t length)
{
    (void)length; // folgt aus dem ersten Byte, der Kern hat genau so viele gesammelt

    uint8_t code = service[0];
    Service kind = decode(code);
    if (!accept(kind)) return;

    switch (kind)
    {
        case Service::Unknown: // kommt nicht an - serviceLength() lehnt es schon ab
            break;

        case Service::Reset:
            reset();
            break;

        // Die Fehlerbits bleiben nicht stehen, gemeldet werden sie sofort ungefragt.
        case Service::State:
            stateIndication(0);
            break;

        // Gesetzt wird immer; wirken kann der Busy-Modus nur bei aktiver Auto-Quittung (S. 35).
        case Service::SetBusy:
            _busyMode = true;
            break;

        case Service::QuitBusy:
            _busyMode = false;
            break;

        case Service::Busmon:
            _busMonitor = true;
            break;

        // Die erste Adresse schaltet die Auto-Quittung ein und meldet das mit U_Configure.ind, jede weitere
        // setzt nur noch die Adresse (S. 36). Das Dummy-Byte wird nicht beachtet.
        case Service::SetAddress:
            _ownAddress = (uint16_t)((service[1] << 8) | service[2]);
            if (!_autoAcknowledge)
            {
                _autoAcknowledge = true;
                output(configureIndication());
            }
            break;

        // Zählerbyte 0bbb0nnn (S. 38). Bit 3 und Bit 7 müssen 0 sein; sind sie es nicht, werden sie ignoriert.
        case Service::SetRepetition:
            _busyRepetitions = (uint8_t)((service[1] >> U_NCN5120_REPETITION_BUSY_SHIFT) & U_REPETITION_COUNTER_MASK);
            _nackRepetitions = (uint8_t)(service[1] & U_REPETITION_COUNTER_MASK);
            break;

        case Service::DataOffset:
            telegramOffset((uint8_t)(code & 0x07));
            break;

        case Service::SystemState:
            output(U_SYSTEM_STAT_IND);
            output((uint8_t)(NCN_SYSTEM_STAT_POWERED | (_stopMode ? SYSTEM_STAT_MODE_STOP : SYSTEM_STAT_MODE_NORMAL)));
            break;

        // Ohne Uhr gibt es die 30 Bitzeiten Ruhe nicht: der Emulator ist sofort im Stop.
        case Service::StopMode:
            _stopMode = true;
            output(U_STOP_MODE_IND);
            break;

        // STOP -> SYNC -> NORMAL, bestätigt mit U_Reset.ind (Bild 40, S. 40). Kein Reset - der Zustand
        // bleibt, und deshalb stehen auch keine Nullbytes davor (die gehören zum Hochlauf nach einem Reset).
        case Service::ExitStopMode:
            _stopMode = false;
            output(U_RESET_IND);
            break;

        case Service::Ackn:
            acknowledgeRequest(code);
            break;

        // Setzt nur, löscht nie; alle drei Bits 0 ist die Abfrage (S. 40). Geantwortet wird in jedem Fall.
        case Service::Configure:
            _configuration |= (uint8_t)((code & 0x07) << 2);
            output(configureIndication());
            break;

        // ASR0 ist nur lesbar - geschrieben wird nur WD, ACR0 und ACR1. Die Werte werden gespeichert, ihre
        // Wirkung (Watchdog, Regler, Sleep beim 5120) nicht nachgebildet.
        case Service::IntRegWr:
        {
            uint8_t address = (uint8_t)(code & U_INT_REG_WR_ADDRESS_MASK);
            if (address < WRITABLE_REGISTERS) _registers[address] = service[1];
            break;
        }

        // Ein nacktes Datenbyte ohne Kennung (S. 41).
        case Service::IntRegRd:
            output(readRegister((uint8_t)(code & U_INT_REG_RD_ADDRESS_MASK)));
            break;

        // ABGELEITETE FESTLEGUNG, NICHT AN DER HARDWARE BESTÄTIGT: läuft ein Telegramm und ist der Offset
        // nicht 0, ist 80h U_L_DataCont.req an Position offset * 64. Sonst wären die Positionen 64, 128, 192
        // und 256 - und damit die 263 Oktette, die das Datenblatt verspricht (S. 42) - unerreichbar; der Bereich
        // 81h-BFh der Tabelle 12 beschreibt den Offset 0. Ohne laufendes Telegramm oder mit Offset 0 bleibt 80h
        // U_L_DataStart.req. Nachmessen am NCN5130 steht aus (docs/agents/Emulator.md).
        case Service::DataStart:
            if (telegramOffsetActive()) telegramContinue(0, service[1]);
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

void Ncn5120::resetChip()
{
    _stopMode = false;
    _configuration = 0;
    resetRegisters();
}

uint16_t Ncn5120::telegramLimit() const
{
    return NCN_TELEGRAM_LIMIT;
}

// "rejects the frames whose destination address corresponds to the stored physical address by sending the BUSY
// acknowledge" (S. 35) - Gruppentelegramme bekommen im Busy-Modus die normale Auto-Quittung.
bool Ncn5120::busyModeCoversGroupTelegrams() const
{
    return false;
}

void Ncn5120::resetRegisters()
{
    bool ncn5120 = _variant == Variant::Ncn5120;

    _registers[NCN_REG_WD] = NCN_WD_RESET;
    _registers[NCN_REG_ACR0] = ncn5120 ? NCN_ACR0_RESET_5120 : NCN_ACR0_RESET_5121_5130;
    _registers[NCN_REG_ACR1] = ncn5120 ? NCN_ACR1_RESET_5120 : NCN_ACR1_RESET_5121_5130;
}

// 0 b aa ap c m 0 1 (Tabelle 13).
uint8_t Ncn5120::configureIndication() const
{
    uint8_t value = (uint8_t)(U_CONFIGURE_IND | _configuration);
    if (_busyMode) value |= NCN_CONFIGURE_BUSY;
    if (_autoAcknowledge) value |= U_CONFIGURE_AUTO_ACKNOWLEDGE;

    return value;
}

uint8_t Ncn5120::readRegister(uint8_t address) const
{
    if (address < WRITABLE_REGISTERS) return _registers[address];

    switch (address)
    {
        case NCN_REG_ASR0: return NCN_ASR0_POWERED;

        case NCN_REG_REVID:
            if (_variant == Variant::Ncn5130) return (uint8_t)((NCN_REVISION << NCN_REVID_REVISION_SHIFT) | NCN_PART_5130);
            if (_variant == Variant::Ncn5121) return (uint8_t)((NCN_REVISION << NCN_REVID_REVISION_SHIFT) | NCN_PART_5121);
            return NCN_REGISTER_UNKNOWN; // NCN5120 hat keine RevID

        default: return NCN_REGISTER_UNKNOWN; // Adressen 4, 6, 7
    }
}

} // namespace Emulator
} // namespace TPUart

#endif // TPUART_EMULATOR
