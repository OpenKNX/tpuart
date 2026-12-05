#ifdef TPUART_EMULATOR

#include "TPUart/Emulator/Abstract.h"

#include <string.h>

#include "TPUart/Emulator/Bus/Abstract.h"

namespace TPUart
{
namespace Emulator
{

namespace
{

// Wiederholungsbit im Steuerbyte (Standard 10R1cc00, erweitert 00R1cc00): auf dem Bus heißt 1 "nicht wiederholt".
constexpr uint8_t CONTROL_NOT_REPEATED = 0x20;

// L_Data.con: x0001011, das oberste Bit ist das Ergebnis (NCN5130 Tabelle 13, Siemens S. 33).
constexpr uint8_t L_DATA_CON_POSITIVE = 0x80;

} // namespace

// Einschalten ist ein Reset samt U_Reset.ind. Das Byte geht verloren, weil noch niemand zuhört (hostBegin()
// verwürfe es ohnehin) - wirksam ist also: frischer Chip nach Reset, nichts wartet. Den chipeigenen Teil
// des Resets erledigt der Konstruktor der Chipklasse, ein virtueller Aufruf erreichte sie hier noch nicht.
Abstract::Abstract(uint32_t hostBaud)
    : _hostBaud(hostBaud)
{
    resetCommon();
    resetIndication();
}

Abstract::~Abstract() = default;

void Abstract::hostBegin(uint32_t baud)
{
    // Die wartende Ausgabe fällt weg, ein offenes Quittungsfenster also mit: der Host liest das letzte Byte nie.
    if (_receiving) finishReceive();

    _running = true;
    _baudMatch = baud == _hostBaud;
    _outputHead = 0;
    _outputCount = 0;
    _outputOverflow = false;

    // Ein halb empfangener Dienst verfällt mit: was davor geschrieben wurde, hörte niemand vollständig.
    _serviceLength = 0;
    _serviceExpected = 0;
}

// Der Host hört nicht mehr zu - ein offenes Quittungsfenster schließt mit dem, was bis hier eintraf.
void Abstract::hostEnd()
{
    _running = false;

    if (_receiving) finishReceive();
}

void Abstract::hostWrite(uint8_t value)
{
    if (!listening()) return;

    if (_serviceLength == 0)
    {
        uint8_t expected = serviceLength(value);
        if (expected == 0)
        {
            unknownService(value);
            return;
        }

        if (expected > SERVICE_MAX)
        {
            protocolError();
            return;
        }

        _serviceExpected = expected;
    }

    _service[_serviceLength++] = value;
    if (_serviceLength < _serviceExpected) return;

    // Vor dem Ausführen zurücksetzen: ein Reset im Dienst setzt den Sammler ohnehin zurück, und ein Dienst
    // darf nicht doppelt zählen.
    uint8_t length = _serviceLength;
    _serviceLength = 0;
    _serviceExpected = 0;

    uint8_t service[SERVICE_MAX];
    memcpy(service, _service, length);
    executeService(service, length);
}

size_t Abstract::hostAvailable() const
{
    return listening() && _outputCount > 0 ? 1 : 0;
}

int Abstract::hostRead()
{
    if (hostAvailable() == 0) return -1;

    uint8_t value = _output[_outputHead];
    _outputHead = (_outputHead + 1) % TPUART_EMULATOR_HOST_BUFFER;
    _outputCount--;

    // Das letzte Byte des empfangenen Telegramms ist gelesen: das Quittungsfenster schließt, genau jetzt geht die
    // Antwort an die Linie. Zuletzt, denn die Linie kann darauf schon das nächste Telegramm liefern.
    if (_receiving && --_receiveUnread == 0) finishReceive();

    return value;
}

void Abstract::hostFlush()
{
    _outputHead = 0;
    _outputCount = 0;

    // Das letzte Telegrammbyte wird nie gelesen - das Fenster schließt hier.
    if (_receiving) finishReceive();
}

bool Abstract::hostOverflow()
{
    bool overflow = _outputOverflow;
    _outputOverflow = false;

    return overflow;
}

uint16_t Abstract::ownAddress() const
{
    return _ownAddress;
}

bool Abstract::autoAcknowledge() const
{
    return _autoAcknowledge;
}

uint8_t Abstract::nackRepetitions() const
{
    return _nackRepetitions;
}

uint8_t Abstract::busyRepetitions() const
{
    return _busyRepetitions;
}

bool Abstract::busyMode() const
{
    return _busyMode;
}

bool Abstract::busMonitor() const
{
    return _busMonitor;
}

bool Abstract::stopMode() const
{
    return false;
}

const uint8_t *Abstract::pendingTelegram(uint16_t &length) const
{
    if (!_pending)
    {
        length = 0;
        return nullptr;
    }

    length = _pendingLength;
    return _telegram;
}

void Abstract::setMute(bool mute)
{
    _mute = mute;

    // Ein verstummter Chip hat auch nichts mehr auf der Leitung.
    if (mute) hostFlush();
}

void Abstract::setResetNullBytes(uint8_t count)
{
    _resetNullBytes = count;
}

void Abstract::restart()
{
    if (!_busVoltage) return;

    reset();
}

void Abstract::output(uint8_t value)
{
    if (!listening()) return;

    if (_outputCount >= TPUART_EMULATOR_HOST_BUFFER)
    {
        _outputOverflow = true;
        return;
    }

    _output[(_outputHead + _outputCount) % TPUART_EMULATOR_HOST_BUFFER] = value;
    _outputCount++;
}

void Abstract::unknownService(uint8_t code)
{
    (void)code;
    protocolError();
}

void Abstract::stateIndication(uint8_t errors)
{
    output((uint8_t)(errors | U_STATE_IND));
}

void Abstract::protocolError()
{
    stateIndication(U_STATE_PROTOCOL_ERROR);
}

// Ein Reset mitten im Quittungsfenster: der Chip vergisst Adresse und U_Ackn.req, die Antwort ist FFh
// (resetCommon() löscht die Adressierung). Sie geht als Letztes hinaus, nach dem U_Reset.ind.
void Abstract::reset()
{
    resetCommon();
    resetChip();
    resetIndication();

    if (_receiving) finishReceive();
}

void Abstract::resetIndication()
{
    for (uint8_t i = 0; i < _resetNullBytes; i++)
        output(0x00);

    output(U_RESET_IND);
}

void Abstract::acknowledgeRequest(uint8_t code)
{
    // Gezählt wird es nur im offenen Fenster: busTelegram() löscht es beim Empfang, finishReceive() nach der
    // Entscheidung - eines außerhalb erreicht also nie eine Entscheidung.
    _acknowledgeRequest = code;
    _busyMode = false; // NCN5130 S. 35 Bemerkung zu Bild 33; beim Siemens ebenso (docs/agents/Emulator.md)
}

void Abstract::telegramStart(uint8_t control)
{
    // Ein fertiges Telegramm wartet noch aufs Senden: ein zweites hat keinen Platz.
    if (_pending)
    {
        protocolError();
        return;
    }

    // Neu beginnen, auch mitten im Zusammensetzen. Der Puffer wird geleert, damit nicht beschriebene
    // Positionen einen festen Wert haben - das Datenblatt überlässt sie dem Host ("It's up to the host
    // controller to correctly populate all data bytes", NCN5130 S. 41), der Emulator soll trotzdem
    // reproduzierbar sein.
    memset(_telegram, 0, sizeof(_telegram));
    _telegram[0] = control;
    _assembling = true;
    _offset = 0; // NCN5130 S. 49: Start setzt den Offset zurück
}

void Abstract::telegramContinue(uint8_t index, uint8_t value)
{
    if (!_assembling)
    {
        protocolError();
        return;
    }

    // Die Prüfsumme muss hinter der Position noch Platz haben: Daten höchstens bis telegramLimit() - 2.
    uint16_t position = (uint16_t)(_offset * 64 + (index & U_L_DATA_POSITION_MASK));
    if (position + 1 >= telegramLimit())
    {
        protocolError();
        return;
    }

    _telegram[position] = value;
}

void Abstract::telegramOffset(uint8_t offset)
{
    _offset = offset;
}

void Abstract::telegramEnd(uint8_t index, uint8_t value)
{
    if (!_assembling)
    {
        protocolError();
        return;
    }

    // Länge = Position der Prüfsumme. Ohne Offset gilt der Bereich des Datenblatts (47h-7Fh, also l >= 7),
    // mit Offset entscheidet erst die zusammengesetzte Position (263 Oktette enden auf 46h).
    // Ein abgelehntes U_L_DataEnd.req verwirft das Telegramm wie eine falsche Prüfsumme (Festlegung des
    // Controllers; das Datenblatt sagt dazu nichts).
    uint16_t length = (uint16_t)(_offset * 64 + (index & U_L_DATA_POSITION_MASK));
    if ((_offset == 0 && length < 7) || length >= telegramLimit())
    {
        discardAssembly();
        protocolError();
        return;
    }

    discardAssembly();

    // Falsche Prüfsumme: nichts geht auf den Bus, U_State.ind mit RE (NCN5130 S. 41/42, Siemens S. 28).
    if (checksum(_telegram, length) != value)
    {
        stateIndication(U_STATE_RECEIVE_ERROR);
        return;
    }

    _telegram[length] = value;
    _pendingLength = (uint16_t)(length + 1);
    _pending = true;

    // Die Zähler gelten mit dem Stand beim Abschluss des Telegramms. Steuerbyte mit R = 0 vom Host: genau ein Versuch,
    // unabhängig von den Zählern (NCN5130 S. 49, Siemens S. 27/28).
    bool repetitions = (_telegram[0] & CONTROL_NOT_REPEATED) != 0;
    _transmitNackLeft = repetitions ? _nackRepetitions : 0;
    _transmitBusyLeft = repetitions ? _busyRepetitions : 0;
    _transmitRepeated = false;
    _transmitState = TransmitState::Waiting;

    transmit();
}

bool Abstract::telegramOffsetActive() const
{
    return _assembling && _offset != 0;
}

uint8_t Abstract::checksum(const uint8_t *data, uint16_t length)
{
    uint8_t value = 0;
    for (uint16_t i = 0; i < length; i++)
        value ^= data[i];

    return (uint8_t)~value;
}

void Abstract::discardAssembly()
{
    _assembling = false;
}

bool Abstract::listening() const
{
    return _running && _baudMatch && !_mute && _busVoltage;
}

void Abstract::attach(Bus::Abstract *bus)
{
    // Dieselbe Linie noch einmal gesetzt ist kein Wechsel: das Fenster bleibt offen, das Senden läuft weiter.
    if (bus == _bus) return;

    // Eine Antwort, die erst später fiele, zählte sonst auf der neuen Linie für deren nächstes Telegramm. Ein schon
    // eingetroffenes U_Ackn.req braucht nicht gelöscht zu werden - das nächste busTelegram() löscht es ohnehin.
    _receiving = false;
    _receiveUnread = 0;

    // Was auf der alten Linie lief, ist dort abgeschrieben: die neue ist frei, und ein eigenes Telegramm, das auf seine
    // Quittung oder seine Neusendung wartete, geht auf ihr gleich wieder hinaus. Gezählt wird dabei nichts.
    _lineBusy = false;
    if (_transmitState == TransmitState::Sent || _transmitState == TransmitState::Lost)
        _transmitState = TransmitState::Waiting;

    _bus = bus;
    transmit();
}

void Abstract::busTelegram(const uint8_t *data, uint16_t length)
{
    // Die Antwort auf das vorige Telegramm steht noch aus: ihr Fenster ist spätestens jetzt zu (auf dem echten Bus
    // kommt das nächste Telegramm frühestens 50 Bitzeiten nach der Quittung).
    if (_receiving) finishReceive();

    // Ein stromloser Chip bekommt von einer Linie, die ihn kennt, gar nichts (Bus::Local nimmt ihn aus); kommt doch ein
    // Telegramm, ist seine Antwort der rezessive Bus (FFh) - und er hat davon nichts gesehen, auch die Linie gilt ihm
    // nicht als belegt.
    if (!_busVoltage || data == nullptr || length == 0)
    {
        answer(Bus::Abstract::ACKNOWLEDGE_NONE);
        return;
    }

    // Die Linie ist belegt, bis ihre Quittung auf dieses Telegramm kommt. Wartete der Chip auf die Quittung seines
    // eigenen, hat er die Arbitrierung verloren: er empfängt das fremde normal und sendet danach neu, mit R = 0
    // (Entscheid des Anwenders, docs/agents/Emulator.md, offene Punkte, 1). Das zählt nicht als Wiederholung.
    _lineBusy = true;
    if (_transmitState == TransmitState::Sent)
    {
        _transmitState = TransmitState::Lost;
        _transmitRepeated = true;
    }

    // Im Stop-Modus ("temporarily interrupting reception from the KNX bus", NCN5130 S. 30) empfängt der Chip nichts.
    // Er antwortet trotzdem - FFh, der rezessive Bus -, damit die Linie ihre UND-Verknüpfung abschließen kann. Dass die
    // Linie belegt ist, merkt er sich trotzdem (oben): nach U_ExitStopMode.req wartet der NCN in SYNC auf 40 Bitzeiten
    // Ruhe (NCN5130 S. 30/31), sendet also nicht in ein Telegramm, dessen Quittung noch aussteht - sonst verwürfe die
    // Linie sein Telegramm, und er nähme die fremde Quittung als seine eigene (Abschlussreview, I1). Die Quittung gibt
    // die Linie auch im Stop-Modus frei (busAcknowledge()). Ein stummer Chip landet über output() (nichts kommt an) und
    // decideAcknowledge() beim selben Ergebnis.
    if (stopMode())
    {
        answer(Bus::Abstract::ACKNOWLEDGE_NONE);
        return;
    }

    // Steuerbyte und alle weiteren Oktette gehen transparent zum Host (NCN5130 S. 50).
    size_t before = _outputCount;
    for (uint16_t i = 0; i < length; i++)
        output(data[i]);

    bool complete = _outputCount - before == length; // hört der Host nicht zu, kam nichts an

    // Busmonitor: alles geht zum Host, der Chip selbst bleibt auf dem Bus still (NCN5130 S. 36, Siemens S. 21/32).
    if (_busMonitor)
    {
        answer(Bus::Abstract::ACKNOWLEDGE_NONE);
        return;
    }

    // Die Adressprüfung gilt mit dem Stand beim Empfang - eine neue Adresse wird erst auf ruhigem Bus wirksam
    // (NCN5130 S. 37, Siemens S. 23).
    _receiveAddressed = autoAddressed(data, length);
    _receiveGroup = groupTelegram(data, length);
    _receiveFrameError = frameError(data, length);
    _acknowledgeRequest = 0;
    _receiving = true;
    _receiveUnread = _outputCount;

    // Hört der Host nicht zu oder hat das Telegramm nicht ganz in den Ausgabepuffer gepasst, liest er das letzte
    // Byte nie: der Chip entscheidet sofort, ein U_Ackn.req ist nicht mehr möglich.
    if (!complete) finishReceive();
}

void Abstract::busAcknowledge(uint8_t value)
{
    // Ein stromloser Chip sieht nichts von der Linie.
    if (!_busVoltage) return;

    // Die Quittung auf das eigene Telegramm.
    if (_transmitState == TransmitState::Sent)
    {
        transmitAcknowledged(value);
        return;
    }

    // Die Quittung auf ein fremdes Telegramm: die Linie ist wieder frei.
    _lineBusy = false;

    // Nur der Busmonitor reicht Quittungen der Linie weiter (Siemens S. 32: "Acknowledge services are only
    // transmitted to the host in busmonitormode"). Im Stop-Modus empfängt der Chip nichts. FFh heißt "niemand hat
    // quittiert" und ist kein Byte, das je auf der Leitung zum Host erscheint.
    if (_busMonitor && !stopMode() && value != Bus::Abstract::ACKNOWLEDGE_NONE) output(value);

    // Ein Telegramm, das auf die freie Linie wartete oder die Arbitrierung verloren hat, geht jetzt hinaus.
    transmit();
}

void Abstract::transmit()
{
    if (_transmitState != TransmitState::Waiting && _transmitState != TransmitState::Lost) return;

    // Schutz: ohne fertiges Telegramm gibt es nichts zu senden. Nach den Zustandsregeln unerreichbar (jeder Weg, der das
    // Telegramm verwirft, setzt auch den Zustand zurück); ohne diese Prüfung läse und schriebe _telegram[length - 1]
    // bei Länge 0 außerhalb des Puffers.
    if (!_pending || _pendingLength == 0)
    {
        _transmitState = TransmitState::Idle;
        return;
    }

    // Ohne Linie bleibt es stehen (kein Echo, kein L_Data.con), auf belegter Linie wartet es auf deren Quittung - der
    // echte Chip wartet auf Busruhe.
    if (_bus == nullptr || _lineBusy)
    {
        _transmitState = TransmitState::Waiting;
        return;
    }

    // Erster Versuch mit R = 1, jede Wiederholung und Neusendung mit R = 0, die Prüfsumme ändert sich mit (Siemens
    // S. 27: "send first time with repeatflag = 1 and repeat with repeatflag = 0"). Auch das Telegramm, das der Host
    // mit R = 0 schickt, geht als erster Versuch mit R = 1 hinaus ("send only one time with repeatflag = 1").
    uint16_t length = _pendingLength;
    if (_transmitRepeated) _telegram[0] = (uint8_t)(_telegram[0] & ~CONTROL_NOT_REPEATED);
    else _telegram[0] = (uint8_t)(_telegram[0] | CONTROL_NOT_REPEATED);
    _telegram[length - 1] = checksum(_telegram, (uint16_t)(length - 1));

    // Jedes gesendete Oktett kommt zum Host zurück (NCN5130 S. 42) - vor dem Übergeben, denn die Linie kann noch im
    // Aufruf quittieren, und dann folgen L_Data.con oder die nächste Wiederholung.
    for (uint16_t i = 0; i < length; i++)
        output(_telegram[i]);

    _transmitState = TransmitState::Sent;
    _bus->telegram(*this, _telegram, length);
}

// ACK -> positiv. BUSY -> BUSY-Zähler. Alles andere - NAK, FFh (keine Quittung), 00h und jede verstümmelte Quittung -
// läuft über den NACK-Zähler (NCN5130 S. 38, Siemens S. 28: "No acknowledge will be handled as INACK"). Ist der
// zuständige Zähler erschöpft, geht ein negatives L_Data.con an den Host; sonst wird sofort wiederholt.
void Abstract::transmitAcknowledged(uint8_t value)
{
    if (value == Bus::Abstract::ACKNOWLEDGE_ACK)
    {
        confirm(true);
        return;
    }

    uint8_t &left = value == Bus::Abstract::ACKNOWLEDGE_BUSY ? _transmitBusyLeft : _transmitNackLeft;
    if (left == 0)
    {
        confirm(false);
        return;
    }

    left--;
    _transmitRepeated = true;
    _transmitState = TransmitState::Waiting;
    transmit();
}

void Abstract::confirm(bool positive)
{
    _transmitState = TransmitState::Idle;
    _pending = false;
    _pendingLength = 0;

    output(positive ? (uint8_t)(L_DATA_CON | L_DATA_CON_POSITIVE) : L_DATA_CON);
}

void Abstract::finishReceive()
{
    _receiving = false;
    _receiveUnread = 0;

    uint8_t value = decideAcknowledge();
    _acknowledgeRequest = 0;

    answer(value);
}

// adressiert?  (U_Ackn.req mit a=1  ODER  interne Adressprüfung)
//   nein -> FFh
//   ja   -> Rahmenfehler oder n-Bit                    -> NAK
//           BUSY-Modus (mit Adressprüfung) oder b-Bit -> BUSY
//           sonst                                      -> ACK
// Der BUSY-Modus wirkt nur mit aktiver Auto-Quittung (NCN5130 S. 35) und nie auf ein einzeladressiertes Telegramm an
// eine fremde PA (Siemens S. 22) - beides deckt _receiveAddressed ab. Gruppentelegramme deckt er nur beim Siemens ab
// (busyModeCoversGroupTelegrams()); beim NCN bekommen sie im Busy-Modus die normale Auto-Quittung. Ein U_Ackn.req hat
// ihn ohnehin beendet; sein b-Bit gilt bei beiden Familien für jedes Telegramm.
uint8_t Abstract::decideAcknowledge() const
{
    if (_mute || _busMonitor || stopMode()) return Bus::Abstract::ACKNOWLEDGE_NONE;

    bool addressed = (_acknowledgeRequest & U_ACKN_REQ_ADDRESSED) != 0 || _receiveAddressed;
    if (!addressed) return Bus::Abstract::ACKNOWLEDGE_NONE;

    if (_receiveFrameError || (_acknowledgeRequest & U_ACKN_REQ_NACK) != 0) return Bus::Abstract::ACKNOWLEDGE_NACK;

    bool busyMode = _busyMode && _receiveAddressed && (!_receiveGroup || busyModeCoversGroupTelegrams());
    if (busyMode || (_acknowledgeRequest & U_ACKN_REQ_BUSY) != 0)
        return Bus::Abstract::ACKNOWLEDGE_BUSY;

    return Bus::Abstract::ACKNOWLEDGE_ACK;
}

void Abstract::answer(uint8_t value)
{
    if (_bus != nullptr) _bus->acknowledge(*this, value);
}

// Standard: Steuerbyte 10R1cc00, Ziel in Oktett 3/4, Adresstyp in Bit 7 von Oktett 5.
// Erweitert: Steuerbyte 00R1cc00, Adresstyp in Bit 7 von Oktett 1, Ziel in Oktett 4/5.
bool Abstract::autoAddressed(const uint8_t *data, uint16_t length) const
{
    if (!_autoAcknowledge || length < 6) return false;

    uint8_t kind = (uint8_t)(data[0] & L_DATA_MASK);
    bool extended;
    if (kind == L_DATA_STANDARD_IND) extended = false;
    else if (kind == L_DATA_EXTENDED_IND) extended = true;
    else return false;

    if (groupTelegram(data, length)) return true; // Gruppen- und Rundruftelegramme, sobald eine Adresse gesetzt ist

    uint16_t destination = extended ? (uint16_t)((data[4] << 8) | data[5]) : (uint16_t)((data[3] << 8) | data[4]);
    return destination == _ownAddress;
}

bool Abstract::groupTelegram(const uint8_t *data, uint16_t length)
{
    if (length < 6) return false;

    uint8_t kind = (uint8_t)(data[0] & L_DATA_MASK);
    if (kind == L_DATA_STANDARD_IND) return (data[5] & 0x80) != 0;
    if (kind == L_DATA_EXTENDED_IND) return (data[1] & 0x80) != 0;
    return false;
}

// Länge laut Kopf: Standard 8 + LG (untere 4 Bit von Oktett 5), erweitert 9 + LG (Oktett 6).
bool Abstract::frameError(const uint8_t *data, uint16_t length)
{
    uint8_t kind = (uint8_t)(data[0] & L_DATA_MASK);
    uint16_t expected;
    if (kind == L_DATA_STANDARD_IND && length >= 6) expected = (uint16_t)(8 + (data[5] & 0x0F));
    else if (kind == L_DATA_EXTENDED_IND && length >= 7) expected = (uint16_t)(9 + data[6]);
    else return true;

    if (length != expected) return true;

    return checksum(data, (uint16_t)(length - 1)) != data[length - 1];
}

bool Abstract::busVoltage() const
{
    return _busVoltage;
}

void Abstract::busVoltage(bool on)
{
    if (on == _busVoltage) return;

    if (!on)
    {
        // Stromlos: der UART-Ausgang ist tot, was noch auf die Leitung zum Host wartete, kommt nie an. Ein offenes
        // Quittungsfenster verfällt: zum Host geht keine Antwort, auf dem Bus treibt der Chip nichts mehr - die Linie
        // bekommt FFh (niemand quittiert, neutral im UND), sonst wartete sie auf ihn (Review Task 6, I1).
        bool window = _receiving;
        _receiving = false;
        _receiveUnread = 0;
        _outputHead = 0;
        _outputCount = 0;
        _outputOverflow = false;

        // Ein laufendes Senden endet ohne L_Data.con, und der ganze Chipzustand ist weg. Erst Idle, damit
        // resetCommon() die Linie nicht für belegt hält - ein stromloser Chip sieht keine Linie.
        _transmitState = TransmitState::Idle;
        resetCommon();
        resetChip();
        _lineBusy = false;

        _busVoltage = false;

        // Erst jetzt, stromlos: die Quittung, die die Linie daraufhin zustellt, erreicht ihn nicht mehr.
        if (window) answer(Bus::Abstract::ACKNOWLEDGE_NONE);
        return;
    }

    // Spannung zurück: der Chip läuft hoch wie nach jedem Reset (NCN POWER-UP -> SYNC -> NORMAL, Bild 29; Siemens nach
    // 40 Bitzeiten Ruhe) und meldet sich mit U_Reset.ind. Was vorher auf der Linie lief, hat er nicht gesehen.
    _busVoltage = true;
    _lineBusy = false;
    reset();
}

// Bereits ausgegebene, ungelesene Bytes bleiben im Ausgabepuffer - sie sind schon "auf der Leitung".
void Abstract::resetCommon()
{
    _ownAddress = 0;
    _autoAcknowledge = false;
    _receiveAddressed = false; // ein offenes Quittungsfenster endet damit mit FFh (siehe reset())
    _nackRepetitions = 3;
    _busyRepetitions = 3;
    _busyMode = false;
    _busMonitor = false;
    _acknowledgeRequest = 0;

    _serviceLength = 0;
    _serviceExpected = 0;

    _assembling = false;
    _pending = false;
    _pendingLength = 0;
    _offset = 0;

    // Ein laufendes Senden endet ohne L_Data.con. Ob die Linie belegt ist, ist keine Chipeigenschaft und bleibt - mit
    // einer Ausnahme: war das eigene Telegramm schon auf der Linie und seine Quittung steht noch aus, ist die Linie
    // belegt, bis sie kommt. Die Quittung zählt dann als fremde und gibt die Linie frei; sonst ginge ein neues
    // Telegramm sofort hinaus, die Linie verwürfe es, und die Quittung des alten bestätigte das neue.
    if (_transmitState == TransmitState::Sent) _lineBusy = true;
    _transmitState = TransmitState::Idle;
    _transmitRepeated = false;
}

} // namespace Emulator
} // namespace TPUart

#endif // TPUART_EMULATOR
