#ifdef TPUART_EMULATOR

#include "TPUart/Emulator/Bus/Local.h"

#include <string.h>

#include "TPUart/Emulator/Abstract.h"

namespace TPUart
{
namespace Emulator
{
namespace Bus
{

static_assert(TPUART_EMULATOR_BUS_SLOTS >= 3 && TPUART_EMULATOR_BUS_SLOTS < Local::ORIGIN_UNKNOWN,
              "TPUART_EMULATOR_BUS_SLOTS muss 3 ... 253 sein (mindestens drei laut Auftrag, die Herkunft im Mitschnitt "
              "ist ein Byte)");
static_assert(TPUART_EMULATOR_BUS_RECORDS >= 1, "TPUART_EMULATOR_BUS_RECORDS muss mindestens 1 sein");

Local::Local() = default;

Local::~Local()
{
    for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
    {
        if (_slots[i] == nullptr) continue;

        Emulator::Abstract *chip = _slots[i];
        _slots[i] = nullptr;
        chip->attach(nullptr);
    }
}

bool Local::attach(Emulator::Abstract &chip)
{
    if (slotOf(chip) >= 0) return true;

    for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
    {
        if (_slots[i] != nullptr) continue;

        _slots[i] = &chip;
        _pending[i] = false; // ein neuer Teilnehmer schuldet dem laufenden Telegramm nichts
        _late[i] = _awaiting; // und gehört nicht dazu (Nachzügler, siehe Local.h)
        chip.attach(this);

        // Er hängt jetzt an dieser Linie und hat ihre Spannung: an einer stromlosen startet er stromlos, an einer
        // versorgten läuft ein stromloser hoch (U_Reset.ind).
        if (chip.busVoltage() != _busVoltage) chip.busVoltage(_busVoltage);
        return true;
    }

    return false;
}

void Local::detach(Emulator::Abstract &chip)
{
    int slot = slotOf(chip);
    if (slot < 0) return;

    _slots[slot] = nullptr;
    _late[slot] = false;
    if (_sender == &chip) _sender = nullptr; // die Quittung geht dann an niemanden mehr
    if (_next && _nextSender == &chip) _next = false; // sein zurückgestelltes Telegramm kommt nicht mehr auf die Linie
    chip.attach(nullptr);

    // Eine ausstehende Antwort zählt als FFh - neutral, sie ändert die Verknüpfung nicht.
    if (_awaiting && _pending[slot])
    {
        _pending[slot] = false;
        if (!_distributing) complete();
    }
}

bool Local::awaitingAcknowledge() const
{
    return _awaiting;
}

void Local::setBusVoltage(bool on)
{
    if (on == _busVoltage) return;

    _busVoltage = on;

    // Ohne Spannung ist die Linie tot: das offene Telegramm bekommt keine Quittung mehr, ein vorgemerktes kommt nie
    // hinaus. Erst die Linie räumen, dann die Chips - das FFh, das ein Chip mit offenem Fenster dabei noch gibt, trifft
    // auf kein offenes Telegramm mehr und wird verworfen.
    if (!on)
    {
        _awaiting = false;
        _sender = nullptr;
        _next = false;
        _nextSender = nullptr;
        for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
        {
            _pending[i] = false;
            _late[i] = false;
        }
    }

    for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
        if (_slots[i] != nullptr) _slots[i]->busVoltage(on);
}

bool Local::busVoltage() const
{
    return _busVoltage;
}

void Local::telegram(Emulator::Abstract &from, const uint8_t *data, uint16_t length)
{
    int slot = slotOf(from);
    distribute(&from, slot < 0 ? ORIGIN_UNKNOWN : (uint8_t)slot, data, length);
}

void Local::acknowledge(Emulator::Abstract &from, uint8_t value)
{
    // Verworfen wird eine Quittung ohne offenes Telegramm, von einem Nichtempfänger oder eine zweite desselben
    // Teilnehmers - in allen drei Fällen schuldet der Platz keine Antwort (ohne offenes Telegramm schuldet keiner).
    int slot = slotOf(from);
    if (slot < 0 || !_pending[slot]) return;

    _pending[slot] = false;
    _combined &= value;

    // Antwortet ein Chip, der gerade stromlos wurde (sein Fenster verfiel, Emulator::Abstract::busVoltage()), gehört er
    // ab jetzt nicht mehr zum laufenden Telegramm: bekommt er die Spannung zurück, solange die Linie noch wartet, hat er
    // es vergessen wie ein Nachzügler (Review Task 6, I2).
    if (!from.busVoltage()) _late[slot] = true;

    if (!_distributing) complete();
}

bool Local::injectTelegram(const uint8_t *data, uint16_t length)
{
    return distribute(nullptr, ORIGIN_TEST, data, length);
}

void Local::setTestAcknowledge(uint8_t value)
{
    _testAcknowledge = value;
}

size_t Local::records() const
{
    return _recordCount;
}

const Local::Record *Local::record(size_t index) const
{
    if (index >= _recordCount) return nullptr;

    return &_records[(_recordHead + index) % TPUART_EMULATOR_BUS_RECORDS];
}

uint32_t Local::recordsSeen() const
{
    return _recordsSeen;
}

size_t Local::replay(const uint8_t *data, size_t length)
{
    if (data == nullptr || length < 3) return 0;

    size_t messageLength = (size_t)((data[0] << 8) | data[1]); // Typ und Nutzdaten
    if (messageLength == 0 || messageLength > length - 2) return 0;

    uint8_t type = data[2];
    const uint8_t *payload = data + 3;
    size_t payloadLength = messageLength - 1;

    switch (type)
    {
        case REPLAY_TELEGRAM:
            if (payloadLength >= 1 && payloadLength <= TPUART_BUFFER_SIZE)
            {
                injectTelegram(payload, (uint16_t)payloadLength);
                return messageLength + 2;
            }
            break;

        case REPLAY_BUS_VOLTAGE:
            if (payloadLength == 1 && payload[0] <= 1)
            {
                setBusVoltage(payload[0] == 1);
                return messageLength + 2;
            }
            break;

        default: // Hallo, Quittung (die Linie bildet ihre Quittungen selbst aus den Antworten), unbekannt
            break;
    }

    _replayIgnored++;
    return messageLength + 2;
}

uint32_t Local::replayIgnored() const
{
    return _replayIgnored;
}

void Local::clearRecords()
{
    _recordHead = 0;
    _recordCount = 0;
    _recordsSeen = 0;
}

int Local::slotOf(const Emulator::Abstract &chip) const
{
    for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
        if (_slots[i] == &chip) return i;

    return -1;
}

bool Local::distribute(Emulator::Abstract *sender, uint8_t origin, const uint8_t *data, uint16_t length)
{
    if (data == nullptr || length == 0 || length > TPUART_BUFFER_SIZE) return false;

    // Ohne Busspannung liegt nichts auf der Linie.
    if (!_busVoltage) return false;

    // Ein Chip beginnt ein zweites Telegramm erst, wenn das erste bestätigt ist - es sei denn, er hat es vergessen
    // (einzeln aus- und wieder eingeschaltet). Sendet also der Sender des laufenden oder der des zurückgestellten
    // Telegramms, gilt das frühere ihm nicht mehr: die Quittung des laufenden darf das neue nicht bestätigen, und das
    // vergessene zurückgestellte kommt nicht mehr auf die Linie, das neue tritt an seine Stelle (Abschlussreview, I2).
    // Nach einem Reset sendet er nicht so früh: resetCommon() hält die Linie dann bis zur Quittung für belegt. Während
    // der Zustellung kommt es nicht vor - dort ruft niemand den Host.
    bool forgotten = sender != nullptr && _next && _nextSender == sender;
    if (sender != nullptr && _awaiting && _sender == sender)
    {
        // Er gehört nicht mehr zum laufenden Telegramm, wie ein Nachzügler: sein neues wird zurückgestellt, und die
        // Quittung erreicht ihn nicht - weder als Sender noch als übriger Teilnehmer.
        _sender = nullptr;
        int slot = slotOf(*sender);
        if (slot >= 0) _late[slot] = true;
    }

    // Die Linie wartet auf Quittungen.
    if (_awaiting)
    {
        // Ein Nachzügler (erst während dieses Telegramms angehängt) hat es nicht bekommen und weiß nicht, dass die
        // Linie belegt ist. Sein Telegramm wartet, bis sie frei ist, wie es der Chip am echten Bus täte.
        int slot = sender != nullptr ? slotOf(*sender) : -1;
        if (slot >= 0 && _late[slot] && (!_next || forgotten))
        {
            _next = true;
            _nextSender = sender;
            _nextOrigin = origin;
            _nextLength = length;
            memcpy(_nextData, data, length);
            return true;
        }

        // Arbitrierungsregel der Linie: das laufende Telegramm haben alle bekommen, dieses kommt zu spät.
        return false;
    }

    // Die Quittung wird gerade zugestellt: das erste Telegramm wartet, bis alle sie haben; ein zweites hat die
    // Arbitrierung gegen das erste verloren.
    if (_delivering)
    {
        if (_next) return false;

        _next = true;
        _nextSender = sender;
        _nextOrigin = origin;
        _nextLength = length;
        memcpy(_nextData, data, length);
        return true;
    }

    addRecord(RecordKind::Telegram, origin, data, length);

    // Wer antworten muss, steht fest, bevor verteilt wird - eine sofortige Antwort des ersten Empfängers darf die
    // Linie nicht für abgeschlossen halten. Der Testteilnehmer antwortet sofort, sofern er nicht selbst sendet. Ein
    // einzeln stromloser Chip bekommt nichts und schuldet nichts.
    _awaiting = true;
    _sender = sender;
    _origin = origin;
    _combined = origin != ORIGIN_TEST ? _testAcknowledge : ACKNOWLEDGE_NONE;
    for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
    {
        _pending[i] = _slots[i] != nullptr && _slots[i] != sender && _slots[i]->busVoltage();

        // Ein stromloser Chip hat das Telegramm nicht gesehen und gehört nicht dazu, wie ein Nachzügler: bekommt er
        // die Spannung zurück, solange die Linie wartet, wird sein Telegramm zurückgestellt, und die Quittung des
        // laufenden erreicht ihn nicht - er hielte sie sonst für seine eigene (Review Task 6, I2).
        if (_slots[i] != nullptr && !_slots[i]->busVoltage()) _late[i] = true;
    }

    // Antworten während des Verteilens werden nur gesammelt, zugestellt wird erst danach. So läuft keine Zustellung
    // (und keine Neusendung, die sie auslösen könnte) mitten in der Schleife.
    _distributing = true;
    for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
    {
        Emulator::Abstract *chip = _slots[i];
        if (_pending[i] && chip != nullptr) chip->busTelegram(data, length);
    }
    _distributing = false;

    complete();
    return true;
}

void Local::complete()
{
    if (!_awaiting) return;

    for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
        if (_pending[i]) return;

    // Erst alles festhalten, dann zustellen: eine Zustellung darf schon das nächste Telegramm auslösen.
    _awaiting = false;
    uint8_t value = _combined;
    Emulator::Abstract *sender = _sender;
    _sender = nullptr;

    addRecord(RecordKind::Acknowledge, _origin, &value, 1);

    // Ein zurückgestelltes Telegramm, das sein Sender inzwischen vergessen hat, kommt nicht mehr auf die Linie: er hat
    // kein Telegramm mehr (stromlos, aus- und wieder eingeschaltet oder zurückgesetzt, ohne seither ein neues zu
    // schreiben - Review Task 6, M1, und Abschlussreview, I2). Ein Chip mit zurückgestelltem Telegramm wartet sonst
    // immer auf dessen Quittung, ein Telegramm hat er also genau dann nicht mehr, wenn er es vergessen hat. Er wird
    // dann auch nicht mehr als Nachzügler ausgenommen: die Quittung gilt ihm als fremde und gibt ihm die Linie frei
    // (nach einem Reset hält resetCommon() sie bis dahin für belegt). Schreibt er vorher ein neues, ersetzt es das
    // vergessene schon in distribute().
    if (_next && _nextSender != nullptr)
    {
        uint16_t pendingLength = 0;
        if (_nextSender->pendingTelegram(pendingLength) == nullptr)
        {
            _next = false;
            int slot = slotOf(*_nextSender);
            if (slot >= 0) _late[slot] = false;
        }
    }

    // Zuerst die übrigen Teilnehmer (ein Busmonitor gibt sie an seinen Host), zuletzt der Sender. Wer dabei sendet,
    // wird nur vorgemerkt (distribute()). Ein Nachzügler bekommt die Quittung nicht: er hat das Telegramm nicht gesehen
    // und hielte sie sonst für die seines eigenen.
    _delivering = true;
    for (uint8_t i = 0; i < TPUART_EMULATOR_BUS_SLOTS; i++)
    {
        Emulator::Abstract *chip = _slots[i];
        if (chip != nullptr && chip != sender && !_late[i]) chip->busAcknowledge(value);
        _late[i] = false;
    }

    if (sender != nullptr) sender->busAcknowledge(value);
    _delivering = false;

    // Erst jetzt, da alle die Quittung haben, das vorgemerkte Telegramm. _nextData wird erst wieder in dessen eigener
    // Zustellung beschrieben, also nach seinem Verteilen.
    if (!_next) return;

    _next = false;
    distribute(_nextSender, _nextOrigin, _nextData, _nextLength);
}

void Local::addRecord(RecordKind kind, uint8_t origin, const uint8_t *data, uint16_t length)
{
    size_t index;
    if (_recordCount < TPUART_EMULATOR_BUS_RECORDS)
    {
        index = (_recordHead + _recordCount) % TPUART_EMULATOR_BUS_RECORDS;
        _recordCount++;
    }
    else
    {
        // Voll: der älteste Eintrag weicht.
        index = _recordHead;
        _recordHead = (_recordHead + 1) % TPUART_EMULATOR_BUS_RECORDS;
    }

    Record &record = _records[index];
    record._kind = kind;
    record._origin = origin;
    record._length = length;
    memcpy(record._data, data, length);

    _recordsSeen++;
}

} // namespace Bus
} // namespace Emulator
} // namespace TPUart

#endif // TPUART_EMULATOR
